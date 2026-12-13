//! SuperMimic policy adapter.
//!
//! Supports both single-input (`obs = [history, gait_clock, goal]`) and dual-input
//! (`obs_history` + `goal`) SuperMimic graphs, configured entirely via `RunnerConfigV2`
//! and `robot_profile` without hardcoded iteration/SHA/scale constants.

use crate::backend::{load_graph, BackendOptions, InferenceGraph, TensorView};
use crate::config::{PolicyConfigV2, VerifiedPackage};
use crate::io::{
    math, ActionDecoder, ActionDecoderConfig, HistoryBuffer, HistoryConfig, HistoryInitFill,
    HistoryLayout, HistoryOrder, JointMapper, Normalizer,
};
use crate::policy::{
    ControlMode, InferenceAuditRecord, InputRequirements, PolicyAdapter, PolicyCapabilities,
    PolicyFactory, PolicyStepContext, PolicyStepOutput, ResetContext, TaskEvent, TaskInput,
    WarmupReport,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::time::Instant;

pub const FAMILY: &str = "supermimic";
pub const CONTRACT_V1: &str = "supermimic/v1";
pub const CONTRACT_DUAL_V1: &str = "supermimic-dual/v1";

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SuperMimicTensorNames {
    #[serde(default = "default_obs_input")]
    pub obs_input: String,
    /// When `Some(...)`, goal is passed as a separate named tensor (`supermimic-dual/v1`).
    /// When `None`, goal is concatenated onto `obs_input`.
    #[serde(default)]
    pub goal_input: Option<String>,
    #[serde(default = "default_action_output")]
    pub action_output: String,
}

fn default_obs_input() -> String {
    "obs".into()
}
fn default_action_output() -> String {
    "actions".into()
}

impl Default for SuperMimicTensorNames {
    fn default() -> Self {
        Self {
            obs_input: default_obs_input(),
            goal_input: None,
            action_output: default_action_output(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SuperMimicIoProfile {
    #[serde(default = "default_control_hz")]
    pub control_hz: u32,
    #[serde(default = "default_gait_hz")]
    pub gait_frequency_hz: f32,
    #[serde(default = "default_history_len")]
    pub history_length: usize,
    #[serde(default)]
    pub history_order: HistoryOrder,
    #[serde(default)]
    pub history_layout: HistoryLayout,
    #[serde(default)]
    pub history_init_fill: HistoryInitFill,
    /// Expected goal feature width (0 if velocity-only without separate goal vector).
    #[serde(default)]
    pub goal_dim: usize,
    #[serde(default = "default_true")]
    pub include_gait_clock: bool,
    #[serde(default)]
    pub action: ActionDecoderConfig,
    #[serde(default)]
    pub obs_normalizer: Option<Normalizer>,
    #[serde(default)]
    pub tensor_names: SuperMimicTensorNames,
}

fn default_control_hz() -> u32 {
    50
}
fn default_gait_hz() -> f32 {
    1.0
}
fn default_history_len() -> usize {
    10
}
fn default_true() -> bool {
    true
}

pub struct SuperMimicAdapter {
    capabilities: PolicyCapabilities,
    identity: Value,
    profile: SuperMimicIoProfile,
    mapper: JointMapper,
    decoder: ActionDecoder,
    history: HistoryBuffer,
    actor: Box<dyn InferenceGraph>,
    gait_phase_rad: f32,
    velocity_cmd: [f32; 3],
    last_raw_action: Vec<f32>,
}

impl SuperMimicAdapter {
    pub fn new(
        model_id: String,
        contract: String,
        profile: SuperMimicIoProfile,
        mapper: JointMapper,
        actor: Box<dyn InferenceGraph>,
        identity: Value,
    ) -> Result<Self, String> {
        mapper.validate()?;
        if profile.control_hz == 0
            || !profile.gait_frequency_hz.is_finite()
            || profile.gait_frequency_hz < 0.0
        {
            return Err("supermimic_invalid_io_profile".into());
        }
        if let Some(norm) = &profile.obs_normalizer {
            norm.validate()?;
        }
        let decoder = ActionDecoder::new(profile.action.clone())?;
        // Per-frame proprio: ang_vel(3) + gravity(3) + q_rel(S) + qd(S) + last_raw(S) + [clock(2)]
        let frame_dim = 6
            + 3 * mapper.slot_dim()
            + if profile.include_gait_clock { 2 } else { 0 };
        let history = HistoryBuffer::new(HistoryConfig {
            length: profile.history_length,
            frame_dim,
            order: profile.history_order,
            layout: profile.history_layout,
            init_fill: profile.history_init_fill,
        })?;

        let capabilities = PolicyCapabilities {
            model_id,
            family: FAMILY.into(),
            contract,
            control_hz: profile.control_hz,
            native_joint_names: mapper.native_joint_names.clone(),
            supported_modes: vec![
                ControlMode::Motion,
                ControlMode::Velocity,
                ControlMode::Standing,
            ],
            requirements: InputRequirements {
                world_odometry: false,
                pico_state: false,
                reference_catalog: profile.goal_dim > 0,
                latent_bank: false,
            },
        };
        let slot_dim = mapper.slot_dim();
        Ok(Self {
            capabilities,
            identity,
            profile,
            mapper,
            decoder,
            history,
            actor,
            gait_phase_rad: 0.0,
            velocity_cmd: [0.0; 3],
            last_raw_action: vec![0.0; slot_dim],
        })
    }

    fn build_proprio_frame(&self, ctx: &PolicyStepContext<'_>) -> Result<Vec<f32>, String> {
        let mut frame = Vec::with_capacity(self.history.config().frame_dim);
        frame.extend_from_slice(&ctx.robot.base_ang_vel);
        frame.extend_from_slice(&math::projected_gravity(ctx.robot.base_quat_wxyz)?);
        frame.extend_from_slice(&self.mapper.native_pos_to_slots(&ctx.robot.q, true)?);
        frame.extend_from_slice(&self.mapper.native_vel_to_slots(&ctx.robot.qd)?);
        frame.extend_from_slice(&self.last_raw_action);
        if self.profile.include_gait_clock {
            frame.extend_from_slice(&math::gait_clock(self.gait_phase_rad));
        }
        if let Some(norm) = &self.profile.obs_normalizer {
            norm.apply(&frame)
        } else {
            Ok(frame)
        }
    }

    fn build_goal_vector(&mut self, task: &TaskInput) -> Result<Vec<f32>, String> {
        if self.profile.goal_dim == 0 {
            return Ok(Vec::new());
        }
        match task {
            TaskInput::MotionGoal(g) => {
                if g.len() != self.profile.goal_dim || !g.iter().all(|v| v.is_finite()) {
                    return Err("supermimic_motion_goal_dim_mismatch".into());
                }
                Ok(g.clone())
            }
            TaskInput::Velocity { vx, vy, vyaw } => {
                self.velocity_cmd = [*vx, *vy, *vyaw];
                let mut g = vec![0.0; self.profile.goal_dim];
                for (dst, src) in g.iter_mut().zip(self.velocity_cmd) {
                    *dst = src;
                }
                Ok(g)
            }
            TaskInput::None => {
                let mut g = vec![0.0; self.profile.goal_dim];
                for (dst, src) in g.iter_mut().zip(self.velocity_cmd) {
                    *dst = src;
                }
                Ok(g)
            }
            _ => Err("supermimic_unsupported_task_input".into()),
        }
    }
}

impl PolicyAdapter for SuperMimicAdapter {
    fn capabilities(&self) -> &PolicyCapabilities {
        &self.capabilities
    }

    fn identity(&self) -> Value {
        self.identity.clone()
    }

    fn warmup(&mut self) -> Result<WarmupReport, String> {
        self.reset(&ResetContext::default())?;
        let hist_len = self.history.as_slice().len();
        let goal_zeros = vec![0.0f32; self.profile.goal_dim];
        let start = Instant::now();
        if let Some(goal_name) = &self.profile.tensor_names.goal_input {
            let hist_zeros = vec![0.0f32; hist_len];
            let _ = self.actor.run_tensors(&[
                (
                    self.profile.tensor_names.obs_input.as_str(),
                    TensorView::F32(&hist_zeros),
                ),
                (goal_name.as_str(), TensorView::F32(&goal_zeros)),
            ])?;
        } else {
            let combined = vec![0.0f32; hist_len + self.profile.goal_dim];
            let _ = self.actor.run_tensors(&[(
                self.profile.tensor_names.obs_input.as_str(),
                TensorView::F32(&combined),
            )])?;
        }
        let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
        self.reset(&ResetContext::default())?;
        Ok(WarmupReport {
            warmup_steps: 1,
            inference_ms: elapsed_ms,
            golden_checked: false,
            details: json!({
                "family": FAMILY,
                "engine": self.actor.engine().as_str(),
                "dual_input": self.profile.tensor_names.goal_input.is_some(),
            }),
        })
    }

    fn reset(&mut self, _ctx: &ResetContext) -> Result<(), String> {
        self.history.reset();
        self.gait_phase_rad = 0.0;
        self.velocity_cmd = [0.0; 3];
        self.last_raw_action.fill(0.0);
        Ok(())
    }

    fn on_task_event(&mut self, event: &TaskEvent) -> Result<(), String> {
        match event {
            TaskEvent::SetVelocity { vx, vy, vyaw } => {
                if !vx.is_finite() || !vy.is_finite() || !vyaw.is_finite() {
                    return Err("supermimic_invalid_velocity_cmd".into());
                }
                self.velocity_cmd = [*vx, *vy, *vyaw];
                Ok(())
            }
            TaskEvent::SelectMotion { .. } => Ok(()),
            _ => Err("supermimic_unsupported_task_event".into()),
        }
    }

    fn step(&mut self, ctx: &PolicyStepContext<'_>) -> Result<PolicyStepOutput, String> {
        let frame = self.build_proprio_frame(ctx)?;
        let hist_vec = self.history.push(&frame)?.to_vec();
        let goal_vec = self.build_goal_vector(ctx.task)?;

        let mut audit_inputs = BTreeMap::new();
        let start = Instant::now();
        let outputs = if let Some(goal_name) = &self.profile.tensor_names.goal_input {
            audit_inputs.insert(self.profile.tensor_names.obs_input.clone(), hist_vec.clone());
            audit_inputs.insert(goal_name.clone(), goal_vec.clone());
            self.actor.run_tensors(&[
                (
                    self.profile.tensor_names.obs_input.as_str(),
                    TensorView::F32(&hist_vec),
                ),
                (goal_name.as_str(), TensorView::F32(&goal_vec)),
            ])?
        } else {
            let mut combined = Vec::with_capacity(hist_vec.len() + goal_vec.len());
            combined.extend_from_slice(&hist_vec);
            combined.extend_from_slice(&goal_vec);
            audit_inputs.insert(
                self.profile.tensor_names.obs_input.clone(),
                combined.clone(),
            );
            self.actor.run_tensors(&[(
                self.profile.tensor_names.obs_input.as_str(),
                TensorView::F32(&combined),
            )])?
        };
        let inference_ms = start.elapsed().as_secs_f64() * 1000.0;

        let (_, action_buf) = outputs
            .iter()
            .find(|(n, _)| n == &self.profile.tensor_names.action_output)
            .ok_or("supermimic_action_output_missing")?;
        let raw = action_buf.as_f32()?.to_vec();
        let decoded = self.decoder.decode(&raw, &ctx.robot.q, &self.mapper)?;
        self.last_raw_action.copy_from_slice(&decoded.policy_raw);

        if ctx.dt_s.is_finite() && ctx.dt_s > 0.0 {
            self.gait_phase_rad = (self.gait_phase_rad
                + std::f32::consts::TAU * self.profile.gait_frequency_hz * ctx.dt_s)
                .rem_euclid(std::f32::consts::TAU);
        }

        let mut audit_outputs = BTreeMap::new();
        audit_outputs.insert(self.profile.tensor_names.action_output.clone(), raw);

        Ok(PolicyStepOutput {
            raw_action: decoded.policy_raw,
            target_q: decoded.target_q,
            kp_override: None,
            kd_override: None,
            aux_outputs: BTreeMap::new(),
            inference_ms,
            audit: InferenceAuditRecord {
                step_index: ctx.step_index,
                mode: Some(ctx.mode),
                inference_ms,
                inputs: audit_inputs,
                outputs: audit_outputs,
            },
        })
    }
}

pub struct SuperMimicFactory;

impl PolicyFactory for SuperMimicFactory {
    fn family(&self) -> &'static str {
        FAMILY
    }

    fn supported_contracts(&self) -> &'static [&'static str] {
        &[CONTRACT_V1, CONTRACT_DUAL_V1]
    }

    fn build(
        &self,
        policy: &PolicyConfigV2,
        backend: &BackendOptions,
    ) -> Result<Box<dyn PolicyAdapter>, String> {
        let package = VerifiedPackage::load(&policy.package)?;
        let mapper = policy.load_robot_profile(&package)?;
        let profile: SuperMimicIoProfile = serde_json::from_value(policy.io_profile.clone())
            .map_err(|e| format!("supermimic_invalid_io_profile:{e}"))?;
        let actor_binding = policy
            .graphs
            .get("actor")
            .ok_or("supermimic_actor_graph_binding_missing")?;
        let spec = actor_binding.resolve_spec("actor", &package, backend.engine)?;
        let actor = load_graph(&spec, backend)?;

        let identity = json!({
            "family": FAMILY,
            "contract": policy.contract,
            "model_id": package.manifest.model_id,
            "iteration": package.manifest.iteration,
            "backend": backend.engine.as_str(),
            "manifest_sha256": package.manifest_sha256,
        });

        Ok(Box::new(SuperMimicAdapter::new(
            package.manifest.model_id,
            policy.contract.clone(),
            profile,
            mapper,
            actor,
            identity,
        )?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::{EngineKind, GraphSpec, TensorBuf, TensorSpec};
    use crate::policy::{AuxFeedback, RobotObservation};
    use std::path::PathBuf;

    struct EchoGraph {
        spec: GraphSpec,
        out_dim: usize,
    }

    impl InferenceGraph for EchoGraph {
        fn engine(&self) -> EngineKind {
            EngineKind::OnnxCpu
        }
        fn spec(&self) -> &GraphSpec {
            &self.spec
        }
        fn run_tensors(
            &mut self,
            inputs: &[(&str, TensorView<'_>)],
        ) -> Result<Vec<(String, TensorBuf)>, String> {
            let goal = inputs
                .iter()
                .find(|(n, _)| *n == "goal")
                .map(|(_, v)| match v {
                    TensorView::F32(s) => s[0],
                    _ => 0.0,
                })
                .unwrap_or(0.5);
            Ok(vec![(
                "actions".into(),
                TensorBuf::F32(vec![goal; self.out_dim]),
            )])
        }
    }

    #[test]
    fn supermimic_adapter_supports_dual_input_and_advances_gait_phase() {
        let mapper = JointMapper::identity(
            vec!["j0".into(), "j1".into()],
            vec![0.0, 0.2],
            vec![0.25, 0.25],
        )
        .unwrap();
        let profile = SuperMimicIoProfile {
            control_hz: 50,
            gait_frequency_hz: 2.0,
            history_length: 2,
            history_order: HistoryOrder::OldestFirst,
            history_layout: HistoryLayout::Seq3d,
            history_init_fill: HistoryInitFill::RepeatFirst,
            goal_dim: 4,
            include_gait_clock: true,
            action: ActionDecoderConfig {
                decode: crate::io::ActionDecodeMode::RelativeDefault,
                raw_clip: Some(20.0),
                strict_missing_zero: false,
            },
            obs_normalizer: None,
            tensor_names: SuperMimicTensorNames {
                obs_input: "obs_history".into(),
                goal_input: Some("goal".into()),
                action_output: "actions".into(),
            },
        };
        let spec = GraphSpec {
            role: "actor".into(),
            artifact_path: PathBuf::from("mock"),
            inputs: vec![
                TensorSpec::f32("obs_history", vec![1, 2, 14]),
                TensorSpec::f32_1xn("goal", 4),
            ],
            outputs: vec![TensorSpec::f32_1xn("actions", 2)],
        };
        let mut adapter = SuperMimicAdapter::new(
            "sm-test".into(),
            CONTRACT_DUAL_V1.into(),
            profile,
            mapper,
            Box::new(EchoGraph { spec, out_dim: 2 }),
            json!({}),
        )
        .unwrap();
        adapter.warmup().unwrap();
        let robot = RobotObservation {
            q: vec![0.0, 0.2],
            qd: vec![0.0, 0.0],
            base_quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            base_ang_vel: [0.0; 3],
            base_lin_vel: None,
            world_pos: None,
            world_quat_wxyz: None,
            timestamp_ns: 1,
            sequence: 1,
        };
        let aux = AuxFeedback::default();
        let task = TaskInput::MotionGoal(vec![2.0, 0.0, 0.0, 0.0]);
        let ctx = PolicyStepContext {
            step_index: 0,
            timestamp_ns: 1,
            dt_s: 0.02,
            mode: ControlMode::Motion,
            robot: &robot,
            task: &task,
            aux: &aux,
        };
        let out = adapter.step(&ctx).unwrap();
        assert_eq!(out.raw_action, vec![2.0, 2.0]);
        assert!((out.target_q[0] - 0.5).abs() < 1e-6);
        assert!((out.target_q[1] - 0.7).abs() < 1e-6);
    }
}

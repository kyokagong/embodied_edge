//! MorphMimic cross-embodiment slotted policy adapter.
//!
//! Maps arbitrary native robot DOFs (e.g. Q1 22-DOF, Bumi 21-DOF, G1 29-DOF) into a unified
//! slot space via `JointMapper`, caches optional morphology conditioning features at load time,
//! routes across `motion` / `teleop` graphs by `ControlMode`, enforces explicit Rust-side
//! `ref_feedback` validity guards (never relying on NPU NaN propagation), and supports optional
//! recurrent hidden states.

use crate::backend::{load_graph, BackendOptions, InferenceGraph, TensorView};
use crate::config::{PolicyConfigV2, VerifiedPackage};
use crate::io::{
    math, ActionDecoder, ActionDecoderConfig, HistoryBuffer, HistoryConfig, HistoryInitFill,
    HistoryLayout, HistoryOrder, JointMapper, RecurrentStateBinding, RecurrentStateStore,
};
use crate::policy::{
    ControlMode, InferenceAuditRecord, InputRequirements, PolicyAdapter, PolicyCapabilities,
    PolicyFactory, PolicyStepContext, PolicyStepOutput, ResetContext, TaskInput, WarmupReport,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::time::Instant;

pub const FAMILY: &str = "morphmimic";
pub const CONTRACT_V1: &str = "morphmimic/v1";
pub const CONTRACT_COMPACT_V1: &str = "morphmimic-compact/v1";

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MorphMimicTensorNames {
    #[serde(default = "default_obs_history")]
    pub obs_history: String,
    #[serde(default = "default_goal_motion")]
    pub goal_motion: String,
    #[serde(default = "default_goal_human")]
    pub goal_human: String,
    #[serde(default = "default_human_heading")]
    pub human_heading: String,
    #[serde(default)]
    pub ref_feedback: Option<String>,
    #[serde(default)]
    pub joint_mask: Option<String>,
    #[serde(default)]
    pub morphology: Option<String>,
    #[serde(default = "default_action_motion")]
    pub action_motion: String,
    #[serde(default = "default_action_human")]
    pub action_human: String,
}

fn default_obs_history() -> String {
    "obs_history".into()
}
fn default_goal_motion() -> String {
    "goal_motion".into()
}
fn default_goal_human() -> String {
    "goal_human".into()
}
fn default_human_heading() -> String {
    "human_heading".into()
}
fn default_action_motion() -> String {
    "action_motion".into()
}
fn default_action_human() -> String {
    "action_human".into()
}

impl Default for MorphMimicTensorNames {
    fn default() -> Self {
        Self {
            obs_history: default_obs_history(),
            goal_motion: default_goal_motion(),
            goal_human: default_goal_human(),
            human_heading: default_human_heading(),
            ref_feedback: Some("ref_feedback".into()),
            joint_mask: None,
            morphology: None,
            action_motion: default_action_motion(),
            action_human: default_action_human(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MorphMimicIoProfile {
    #[serde(default = "default_control_hz")]
    pub control_hz: u32,
    #[serde(default = "default_history_len")]
    pub history_length: usize,
    #[serde(default)]
    pub history_order: HistoryOrder,
    #[serde(default)]
    pub history_layout: HistoryLayout,
    #[serde(default)]
    pub history_init_fill: HistoryInitFill,
    pub motion_goal_dim: usize,
    #[serde(default)]
    pub human_goal_dim: usize,
    #[serde(default)]
    pub human_heading_dim: usize,
    #[serde(default)]
    pub ref_feedback_dim: usize,
    /// Optional index range `[start, end)` inside `ref_feedback` that must all be `1.0`
    /// (current-frame effector validity guard enforced in Rust for NPU safety).
    #[serde(default)]
    pub ref_feedback_required_ones: Option<[usize; 2]>,
    /// Optional static morphology conditioning file inside package (`Vec<f32>` JSON).
    #[serde(default)]
    pub morphology_file: Option<String>,
    #[serde(default)]
    pub recurrent_states: Vec<RecurrentStateBinding>,
    #[serde(default)]
    pub action: ActionDecoderConfig,
    #[serde(default)]
    pub tensor_names: MorphMimicTensorNames,
}

fn default_control_hz() -> u32 {
    50
}
fn default_history_len() -> usize {
    10
}

pub struct MorphMimicAdapter {
    capabilities: PolicyCapabilities,
    identity: Value,
    profile: MorphMimicIoProfile,
    mapper: JointMapper,
    decoder: ActionDecoder,
    history: HistoryBuffer,
    recurrent: RecurrentStateStore,
    motion_graph: Box<dyn InferenceGraph>,
    teleop_graph: Option<Box<dyn InferenceGraph>>,
    joint_mask_f32: Vec<f32>,
    morphology_vec: Option<Vec<f32>>,
    last_raw_action: Vec<f32>,
}

impl MorphMimicAdapter {
    pub fn new(
        model_id: String,
        contract: String,
        profile: MorphMimicIoProfile,
        mapper: JointMapper,
        motion_graph: Box<dyn InferenceGraph>,
        teleop_graph: Option<Box<dyn InferenceGraph>>,
        morphology_vec: Option<Vec<f32>>,
        identity: Value,
    ) -> Result<Self, String> {
        mapper.validate()?;
        if profile.control_hz == 0 || profile.motion_goal_dim == 0 {
            return Err("morphmimic_invalid_io_profile".into());
        }
        if profile.tensor_names.morphology.is_some() && morphology_vec.is_none() {
            return Err("morphmimic_morphology_vector_missing".into());
        }
        let decoder = ActionDecoder::new(profile.action.clone())?;
        // Slot-space proprio frame: ang_vel(3) + projected_gravity(3) + q_slot(S) + qd_slot(S) + last_raw(S)
        let frame_dim = 6 + 3 * mapper.slot_dim();
        let history = HistoryBuffer::new(HistoryConfig {
            length: profile.history_length,
            frame_dim,
            order: profile.history_order,
            layout: profile.history_layout,
            init_fill: profile.history_init_fill,
        })?;
        let recurrent = RecurrentStateStore::new(profile.recurrent_states.clone())?;

        let mut supported_modes = vec![ControlMode::Motion, ControlMode::Standing];
        if teleop_graph.is_some() {
            supported_modes.push(ControlMode::Teleop);
        }

        let capabilities = PolicyCapabilities {
            model_id,
            family: FAMILY.into(),
            contract,
            control_hz: profile.control_hz,
            native_joint_names: mapper.native_joint_names.clone(),
            supported_modes,
            requirements: InputRequirements {
                world_odometry: profile.ref_feedback_dim > 0,
                pico_state: teleop_graph.is_some(),
                reference_catalog: true,
                latent_bank: false,
            },
        };

        let joint_mask_f32 = mapper.present_mask_f32();
        let slot_dim = mapper.slot_dim();
        Ok(Self {
            capabilities,
            identity,
            profile,
            mapper,
            decoder,
            history,
            recurrent,
            motion_graph,
            teleop_graph,
            joint_mask_f32,
            morphology_vec,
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
        Ok(frame)
    }

    fn validate_ref_feedback(&self, fb: &[f32]) -> Result<(), String> {
        if fb.len() != self.profile.ref_feedback_dim || !fb.iter().all(|v| v.is_finite()) {
            return Err("morphmimic_ref_feedback_invalid".into());
        }
        if let Some([start, end]) = self.profile.ref_feedback_required_ones {
            if end > fb.len() || start >= end {
                return Err("morphmimic_ref_feedback_guard_range_invalid".into());
            }
            if fb[start..end].iter().any(|v| *v != 1.0) {
                return Err("morphmimic_ref_feedback_current_effector_invalid".into());
            }
        }
        Ok(())
    }
}

impl PolicyAdapter for MorphMimicAdapter {
    fn capabilities(&self) -> &PolicyCapabilities {
        &self.capabilities
    }

    fn identity(&self) -> Value {
        self.identity.clone()
    }

    fn warmup(&mut self) -> Result<WarmupReport, String> {
        self.reset(&ResetContext::default())?;
        let obs_zeros = vec![0.0f32; self.history.as_slice().len()];
        let goal_zeros = vec![0.0f32; self.profile.motion_goal_dim];
        let mut fb_zeros = vec![0.0f32; self.profile.ref_feedback_dim];
        if let Some([start, end]) = self.profile.ref_feedback_required_ones {
            let clamped_end = end.min(fb_zeros.len());
            for v in &mut fb_zeros[start..clamped_end] {
                *v = 1.0;
            }
        }

        let mut inputs: Vec<(&str, TensorView<'_>)> = vec![
            (
                self.profile.tensor_names.obs_history.as_str(),
                TensorView::F32(&obs_zeros),
            ),
            (
                self.profile.tensor_names.goal_motion.as_str(),
                TensorView::F32(&goal_zeros),
            ),
        ];
        if let Some(ref_name) = &self.profile.tensor_names.ref_feedback {
            if self.profile.ref_feedback_dim > 0 {
                inputs.push((ref_name.as_str(), TensorView::F32(&fb_zeros)));
            }
        }
        if let Some(mask_name) = &self.profile.tensor_names.joint_mask {
            inputs.push((mask_name.as_str(), TensorView::F32(&self.joint_mask_f32)));
        }
        if let (Some(morph_name), Some(morph_vec)) =
            (&self.profile.tensor_names.morphology, &self.morphology_vec)
        {
            inputs.push((morph_name.as_str(), TensorView::F32(morph_vec)));
        }
        inputs.extend(self.recurrent.input_views());

        let start = Instant::now();
        let _ = self.motion_graph.run_tensors(&inputs)?;
        let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
        self.reset(&ResetContext::default())?;

        Ok(WarmupReport {
            warmup_steps: 1,
            inference_ms: elapsed_ms,
            golden_checked: false,
            details: json!({
                "family": FAMILY,
                "engine": self.motion_graph.engine().as_str(),
                "slot_dim": self.mapper.slot_dim(),
                "native_dof": self.mapper.native_dof(),
                "teleop_loaded": self.teleop_graph.is_some(),
            }),
        })
    }

    fn reset(&mut self, _ctx: &ResetContext) -> Result<(), String> {
        self.history.reset();
        self.recurrent.reset();
        self.last_raw_action.fill(0.0);
        Ok(())
    }

    fn step(&mut self, ctx: &PolicyStepContext<'_>) -> Result<PolicyStepOutput, String> {
        let frame = self.build_proprio_frame(ctx)?;
        let obs_vec = self.history.push(&frame)?.to_vec();

        let ref_fb = if self.profile.tensor_names.ref_feedback.is_some()
            && self.profile.ref_feedback_dim > 0
        {
            let fb = ctx
                .aux
                .ref_feedback
                .as_deref()
                .ok_or("morphmimic_requires_dynamic_ref_feedback")?;
            self.validate_ref_feedback(fb)?;
            Some(fb)
        } else {
            None
        };

        let mut audit_inputs = BTreeMap::new();
        audit_inputs.insert(self.profile.tensor_names.obs_history.clone(), obs_vec.clone());
        if let (Some(name), Some(fb)) = (&self.profile.tensor_names.ref_feedback, ref_fb) {
            audit_inputs.insert(name.clone(), fb.to_vec());
        }

        let start = Instant::now();
        let (outputs, action_name) = match ctx.mode {
            ControlMode::Teleop => {
                let graph = self
                    .teleop_graph
                    .as_mut()
                    .ok_or("morphmimic_teleop_graph_not_loaded")?;
                let (features, heading) = match ctx.task {
                    TaskInput::HumanGoal {
                        features, heading, ..
                    } => {
                        if features.len() != self.profile.human_goal_dim
                            || heading.len() != self.profile.human_heading_dim
                        {
                            return Err("morphmimic_human_goal_dim_mismatch".into());
                        }
                        (features.as_slice(), heading.as_slice())
                    }
                    _ => return Err("morphmimic_teleop_requires_human_goal".into()),
                };
                audit_inputs.insert(self.profile.tensor_names.goal_human.clone(), features.to_vec());
                audit_inputs.insert(
                    self.profile.tensor_names.human_heading.clone(),
                    heading.to_vec(),
                );
                let mut inputs: Vec<(&str, TensorView<'_>)> = vec![
                    (
                        self.profile.tensor_names.obs_history.as_str(),
                        TensorView::F32(&obs_vec),
                    ),
                    (
                        self.profile.tensor_names.goal_human.as_str(),
                        TensorView::F32(features),
                    ),
                    (
                        self.profile.tensor_names.human_heading.as_str(),
                        TensorView::F32(heading),
                    ),
                ];
                if let (Some(name), Some(fb)) = (&self.profile.tensor_names.ref_feedback, ref_fb) {
                    inputs.push((name.as_str(), TensorView::F32(fb)));
                }
                if let Some(mask_name) = &self.profile.tensor_names.joint_mask {
                    inputs.push((mask_name.as_str(), TensorView::F32(&self.joint_mask_f32)));
                }
                if let (Some(morph_name), Some(morph_vec)) =
                    (&self.profile.tensor_names.morphology, &self.morphology_vec)
                {
                    inputs.push((morph_name.as_str(), TensorView::F32(morph_vec)));
                }
                inputs.extend(self.recurrent.input_views());
                (
                    graph.run_tensors(&inputs)?,
                    self.profile.tensor_names.action_human.as_str(),
                )
            }
            ControlMode::Motion | ControlMode::Standing => {
                let goal = match ctx.task {
                    TaskInput::MotionGoal(g) => {
                        if g.len() != self.profile.motion_goal_dim {
                            return Err("morphmimic_motion_goal_dim_mismatch".into());
                        }
                        g.as_slice()
                    }
                    _ => return Err("morphmimic_motion_requires_motion_goal".into()),
                };
                audit_inputs.insert(self.profile.tensor_names.goal_motion.clone(), goal.to_vec());
                let mut inputs: Vec<(&str, TensorView<'_>)> = vec![
                    (
                        self.profile.tensor_names.obs_history.as_str(),
                        TensorView::F32(&obs_vec),
                    ),
                    (
                        self.profile.tensor_names.goal_motion.as_str(),
                        TensorView::F32(goal),
                    ),
                ];
                if let (Some(name), Some(fb)) = (&self.profile.tensor_names.ref_feedback, ref_fb) {
                    inputs.push((name.as_str(), TensorView::F32(fb)));
                }
                if let Some(mask_name) = &self.profile.tensor_names.joint_mask {
                    inputs.push((mask_name.as_str(), TensorView::F32(&self.joint_mask_f32)));
                }
                if let (Some(morph_name), Some(morph_vec)) =
                    (&self.profile.tensor_names.morphology, &self.morphology_vec)
                {
                    inputs.push((morph_name.as_str(), TensorView::F32(morph_vec)));
                }
                inputs.extend(self.recurrent.input_views());
                (
                    self.motion_graph.run_tensors(&inputs)?,
                    self.profile.tensor_names.action_motion.as_str(),
                )
            }
            _ => return Err("morphmimic_unsupported_control_mode".into()),
        };
        let inference_ms = start.elapsed().as_secs_f64() * 1000.0;

        if !self.recurrent.is_empty() {
            self.recurrent.update_from_outputs(&outputs)?;
        }

        let (_, action_buf) = outputs
            .iter()
            .find(|(n, _)| n == action_name)
            .ok_or("morphmimic_action_output_missing")?;
        let raw = action_buf.as_f32()?.to_vec();
        let decoded = self.decoder.decode(&raw, &ctx.robot.q, &self.mapper)?;
        self.last_raw_action.copy_from_slice(&decoded.policy_raw);

        let mut audit_outputs = BTreeMap::new();
        audit_outputs.insert(action_name.to_string(), raw);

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

pub struct MorphMimicFactory;

impl PolicyFactory for MorphMimicFactory {
    fn family(&self) -> &'static str {
        FAMILY
    }

    fn supported_contracts(&self) -> &'static [&'static str] {
        &[CONTRACT_V1, CONTRACT_COMPACT_V1]
    }

    fn build(
        &self,
        policy: &PolicyConfigV2,
        backend: &BackendOptions,
    ) -> Result<Box<dyn PolicyAdapter>, String> {
        let package = VerifiedPackage::load(&policy.package)?;
        let mapper = policy.load_robot_profile(&package)?;
        let profile: MorphMimicIoProfile = serde_json::from_value(policy.io_profile.clone())
            .map_err(|e| format!("morphmimic_invalid_io_profile:{e}"))?;

        let motion_binding = policy
            .graphs
            .get("motion")
            .ok_or("morphmimic_motion_graph_binding_missing")?;
        let motion_spec = motion_binding.resolve_spec("motion", &package, backend.engine)?;
        let motion_graph = load_graph(&motion_spec, backend)?;

        let teleop_graph = if let Some(teleop_binding) = policy.graphs.get("teleop") {
            let teleop_spec =
                teleop_binding.resolve_spec("teleop", &package, backend.engine)?;
            Some(load_graph(&teleop_spec, backend)?)
        } else {
            None
        };

        let morphology_vec = if let Some(morph_rel) = &profile.morphology_file {
            Some(package.read_json::<Vec<f32>>(morph_rel)?)
        } else {
            None
        };

        let identity = json!({
            "family": FAMILY,
            "contract": policy.contract,
            "model_id": package.manifest.model_id,
            "iteration": package.manifest.iteration,
            "backend": backend.engine.as_str(),
            "manifest_sha256": package.manifest_sha256,
            "slot_dim": mapper.slot_dim(),
            "native_dof": mapper.native_dof(),
            "teleop_loaded": teleop_graph.is_some(),
        });

        Ok(Box::new(MorphMimicAdapter::new(
            package.manifest.model_id,
            policy.contract.clone(),
            profile,
            mapper,
            motion_graph,
            teleop_graph,
            morphology_vec,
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

    struct MockMorphGraph {
        spec: GraphSpec,
        out_name: String,
        action: Vec<f32>,
    }

    impl InferenceGraph for MockMorphGraph {
        fn engine(&self) -> EngineKind {
            EngineKind::Rknn
        }
        fn spec(&self) -> &GraphSpec {
            &self.spec
        }
        fn run_tensors(
            &mut self,
            _inputs: &[(&str, TensorView<'_>)],
        ) -> Result<Vec<(String, TensorBuf)>, String> {
            Ok(vec![(self.out_name.clone(), TensorBuf::F32(self.action.clone()))])
        }
    }

    #[test]
    fn morphmimic_enforces_ref_feedback_guard_and_maps_slotted_actions() {
        // 3 slots mapped to 2 native joints; slot 1 is missing.
        let mapper = JointMapper {
            native_joint_names: vec!["hip".into(), "knee".into()],
            default_joint_pos: vec![0.1, -0.2],
            action_scale: vec![0.5, 0.5],
            perm: vec![0, -1, 1],
            sign: vec![1.0, 1.0, -1.0],
            offset: vec![0.0, 0.0, 0.0],
        };
        let profile = MorphMimicIoProfile {
            control_hz: 50,
            history_length: 1,
            history_order: HistoryOrder::OldestFirst,
            history_layout: HistoryLayout::Flat2d,
            history_init_fill: HistoryInitFill::RepeatFirst,
            motion_goal_dim: 4,
            human_goal_dim: 0,
            human_heading_dim: 0,
            ref_feedback_dim: 6,
            ref_feedback_required_ones: Some([4, 6]),
            morphology_file: None,
            recurrent_states: vec![],
            action: ActionDecoderConfig {
                decode: crate::io::ActionDecodeMode::RelativeDefault,
                raw_clip: None,
                strict_missing_zero: true,
            },
            tensor_names: MorphMimicTensorNames {
                joint_mask: Some("joint_mask".into()),
                ..MorphMimicTensorNames::default()
            },
        };
        let spec = GraphSpec {
            role: "motion".into(),
            artifact_path: PathBuf::from("mock.rknn"),
            inputs: vec![
                TensorSpec::f32_1xn("obs_history", 15),
                TensorSpec::f32_1xn("goal_motion", 4),
                TensorSpec::f32_1xn("ref_feedback", 6),
                TensorSpec::f32_1xn("joint_mask", 3),
            ],
            outputs: vec![TensorSpec::f32_1xn("action_motion", 3)],
        };
        let mut adapter = MorphMimicAdapter::new(
            "mm-test".into(),
            CONTRACT_V1.into(),
            profile,
            mapper,
            Box::new(MockMorphGraph {
                spec,
                out_name: "action_motion".into(),
                action: vec![1.0, 0.0, 2.0],
            }),
            None,
            None,
            json!({}),
        )
        .unwrap();
        adapter.warmup().unwrap();

        let robot = RobotObservation {
            q: vec![0.1, -0.2],
            qd: vec![0.0, 0.0],
            base_quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            base_ang_vel: [0.0; 3],
            base_lin_vel: None,
            world_pos: None,
            world_quat_wxyz: None,
            timestamp_ns: 1,
            sequence: 1,
        };
        let goal = TaskInput::MotionGoal(vec![0.0; 4]);

        // Missing required effector validity bits must fail closed in Rust.
        let bad_aux = AuxFeedback {
            ref_feedback: Some(vec![0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
            ..AuxFeedback::default()
        };
        let bad_ctx = PolicyStepContext {
            step_index: 0,
            timestamp_ns: 1,
            dt_s: 0.02,
            mode: ControlMode::Motion,
            robot: &robot,
            task: &goal,
            aux: &bad_aux,
        };
        assert!(adapter.step(&bad_ctx).is_err());

        // Valid effector bits pass and decode slot 0 (+1.0 -> +0.5) and slot 2 (-2.0 -> -1.0).
        let ok_aux = AuxFeedback {
            ref_feedback: Some(vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0]),
            ..AuxFeedback::default()
        };
        let ok_ctx = PolicyStepContext {
            step_index: 1,
            timestamp_ns: 2,
            dt_s: 0.02,
            mode: ControlMode::Motion,
            robot: &robot,
            task: &goal,
            aux: &ok_aux,
        };
        let out = adapter.step(&ok_ctx).unwrap();
        assert!((out.target_q[0] - 0.6).abs() < 1e-6);
        assert!((out.target_q[1] - (-1.2)).abs() < 1e-6);
    }
}

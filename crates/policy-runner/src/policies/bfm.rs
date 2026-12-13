//! BFM (Behavioral Foundation Model) policy adapter.
//!
//! Supports two-stage latent-conditioned architectures:
//! - Low-frequency / event-driven latent `z` from a verified `static_bank` and/or an optional
//!   `task_encoder` graph (`InferenceGraph`).
//! - High-frequency `actor(obs, z, [h_in, c_in]) -> (action, [h_out, c_out])` execution on
//!   any configured hardware backend (CPU / CUDA / RKNN).

use crate::backend::{load_graph, BackendOptions, InferenceGraph, TensorView};
use crate::config::{PolicyConfigV2, VerifiedPackage};
use crate::io::{
    math, ActionDecoder, ActionDecoderConfig, HistoryBuffer, HistoryConfig, HistoryInitFill,
    HistoryLayout, HistoryOrder, JointMapper, Normalizer, RecurrentStateBinding, RecurrentStateStore,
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

pub const FAMILY: &str = "bfm";
pub const CONTRACT_LATENT_ACTOR_V1: &str = "bfm-latent-actor/v1";

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LatentSourceMode {
    #[default]
    StaticBank,
    OnlineEncoder,
    Hybrid,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LatentConfig {
    pub dim: usize,
    #[serde(default)]
    pub source: LatentSourceMode,
    #[serde(default)]
    pub bank_file: Option<String>,
    #[serde(default)]
    pub default_skill: Option<String>,
    #[serde(default = "default_true")]
    pub normalize_l2: bool,
    /// Optional L2 target norm scale (e.g. `1.0` or `sqrt(dim)` for FB-style BFM).
    #[serde(default)]
    pub norm_scale: Option<f32>,
}

fn default_true() -> bool {
    true
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RecurrentConfig {
    #[serde(default)]
    pub enabled: bool,
    #[serde(default)]
    pub states: Vec<RecurrentStateBinding>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BfmTensorNames {
    #[serde(default = "default_obs_input")]
    pub obs_input: String,
    #[serde(default = "default_latent_input")]
    pub latent_input: String,
    #[serde(default = "default_action_output")]
    pub action_output: String,
    #[serde(default = "default_encoder_input")]
    pub encoder_input: String,
    #[serde(default = "default_encoder_output")]
    pub encoder_output: String,
}

fn default_obs_input() -> String {
    "obs".into()
}
fn default_latent_input() -> String {
    "z".into()
}
fn default_action_output() -> String {
    "action".into()
}
fn default_encoder_input() -> String {
    "goal".into()
}
fn default_encoder_output() -> String {
    "z".into()
}

impl Default for BfmTensorNames {
    fn default() -> Self {
        Self {
            obs_input: default_obs_input(),
            latent_input: default_latent_input(),
            action_output: default_action_output(),
            encoder_input: default_encoder_input(),
            encoder_output: default_encoder_output(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BfmIoProfile {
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
    #[serde(default)]
    pub include_base_lin_vel: bool,
    pub latent: LatentConfig,
    #[serde(default)]
    pub recurrent: RecurrentConfig,
    #[serde(default)]
    pub action: ActionDecoderConfig,
    #[serde(default)]
    pub obs_normalizer: Option<Normalizer>,
    #[serde(default)]
    pub tensor_names: BfmTensorNames,
}

fn default_control_hz() -> u32 {
    50
}
fn default_history_len() -> usize {
    1
}

/// BFM PolicyAdapter operating over `InferenceGraph` (`actor` + optional `task_encoder`).
pub struct BfmAdapter {
    capabilities: PolicyCapabilities,
    identity: Value,
    profile: BfmIoProfile,
    mapper: JointMapper,
    decoder: ActionDecoder,
    history: HistoryBuffer,
    recurrent: RecurrentStateStore,
    actor: Box<dyn InferenceGraph>,
    task_encoder: Option<Box<dyn InferenceGraph>>,
    latent_bank: BTreeMap<String, Vec<f32>>,
    active_skill: Option<String>,
    active_z: Vec<f32>,
    last_raw_action: Vec<f32>,
}

impl BfmAdapter {
    pub fn new(
        model_id: String,
        contract: String,
        profile: BfmIoProfile,
        mapper: JointMapper,
        actor: Box<dyn InferenceGraph>,
        task_encoder: Option<Box<dyn InferenceGraph>>,
        latent_bank: BTreeMap<String, Vec<f32>>,
        identity: Value,
    ) -> Result<Self, String> {
        mapper.validate()?;
        if profile.control_hz == 0 || profile.latent.dim == 0 {
            return Err("bfm_invalid_io_profile".into());
        }
        if let Some(norm) = &profile.obs_normalizer {
            norm.validate()?;
        }
        let decoder = ActionDecoder::new(profile.action.clone())?;
        let frame_dim = Self::compute_frame_dim(&mapper, profile.include_base_lin_vel);
        let history = HistoryBuffer::new(HistoryConfig {
            length: profile.history_length,
            frame_dim,
            order: profile.history_order,
            layout: profile.history_layout,
            init_fill: profile.history_init_fill,
        })?;
        let recurrent = if profile.recurrent.enabled {
            RecurrentStateStore::new(profile.recurrent.states.clone())?
        } else {
            RecurrentStateStore::new(Vec::new())?
        };

        if matches!(
            profile.latent.source,
            LatentSourceMode::OnlineEncoder | LatentSourceMode::Hybrid
        ) && task_encoder.is_none()
        {
            return Err("bfm_online_encoder_graph_missing".into());
        }
        if matches!(
            profile.latent.source,
            LatentSourceMode::StaticBank | LatentSourceMode::Hybrid
        ) && latent_bank.is_empty()
        {
            return Err("bfm_static_latent_bank_empty".into());
        }
        for (skill, vec) in &latent_bank {
            if vec.len() != profile.latent.dim || !vec.iter().all(|v| v.is_finite()) {
                return Err(format!("bfm_invalid_bank_latent:{skill}"));
            }
        }

        let (active_skill, active_z) = if let Some(default_skill) = &profile.latent.default_skill {
            let raw = latent_bank
                .get(default_skill)
                .ok_or_else(|| format!("bfm_default_skill_missing:{default_skill}"))?;
            (
                Some(default_skill.clone()),
                Self::prepare_latent(raw, &profile.latent)?,
            )
        } else if let Some((first_skill, raw)) = latent_bank.iter().next() {
            (
                Some(first_skill.clone()),
                Self::prepare_latent(raw, &profile.latent)?,
            )
        } else {
            // OnlineEncoder-only mode starts with a valid unit-norm default latent until updated.
            let mut z = vec![0.0; profile.latent.dim];
            z[0] = 1.0;
            (None, Self::prepare_latent(&z, &profile.latent)?)
        };

        let capabilities = PolicyCapabilities {
            model_id,
            family: FAMILY.into(),
            contract,
            control_hz: profile.control_hz,
            native_joint_names: mapper.native_joint_names.clone(),
            supported_modes: vec![ControlMode::Skill, ControlMode::Standing],
            requirements: InputRequirements {
                world_odometry: false,
                pico_state: false,
                reference_catalog: false,
                latent_bank: matches!(
                    profile.latent.source,
                    LatentSourceMode::StaticBank | LatentSourceMode::Hybrid
                ),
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
            recurrent,
            actor,
            task_encoder,
            latent_bank,
            active_skill,
            active_z,
            last_raw_action: vec![0.0; slot_dim],
        })
    }

    fn compute_frame_dim(mapper: &JointMapper, include_base_lin_vel: bool) -> usize {
        // [base_lin_vel(3)?] + base_ang_vel(3) + projected_gravity(3) + q_slot(S) + qd_slot(S) + last_action(S)
        (if include_base_lin_vel { 3 } else { 0 }) + 3 + 3 + 3 * mapper.slot_dim()
    }

    fn prepare_latent(raw: &[f32], cfg: &LatentConfig) -> Result<Vec<f32>, String> {
        if raw.len() != cfg.dim || !raw.iter().all(|v| v.is_finite()) {
            return Err("bfm_latent_dim_or_value_invalid".into());
        }
        if cfg.normalize_l2 {
            let scale = cfg.norm_scale.unwrap_or(1.0);
            math::l2_normalize(raw, scale)
        } else {
            Ok(raw.to_vec())
        }
    }

    fn build_obs_frame(&self, ctx: &PolicyStepContext<'_>) -> Result<Vec<f32>, String> {
        let mut frame = Vec::with_capacity(self.history.config().frame_dim);
        if self.profile.include_base_lin_vel {
            let lin = ctx
                .robot
                .base_lin_vel
                .ok_or("bfm_missing_required_base_lin_vel")?;
            frame.extend_from_slice(&lin);
        }
        frame.extend_from_slice(&ctx.robot.base_ang_vel);
        let gravity = math::projected_gravity(ctx.robot.base_quat_wxyz)?;
        frame.extend_from_slice(&gravity);
        let q_slots = self.mapper.native_pos_to_slots(&ctx.robot.q, true)?;
        let qd_slots = self.mapper.native_vel_to_slots(&ctx.robot.qd)?;
        frame.extend_from_slice(&q_slots);
        frame.extend_from_slice(&qd_slots);
        frame.extend_from_slice(&self.last_raw_action);
        if let Some(norm) = &self.profile.obs_normalizer {
            norm.apply(&frame)
        } else {
            Ok(frame)
        }
    }

    pub fn active_skill(&self) -> Option<&str> {
        self.active_skill.as_deref()
    }

    pub fn active_latent(&self) -> &[f32] {
        &self.active_z
    }
}

impl PolicyAdapter for BfmAdapter {
    fn capabilities(&self) -> &PolicyCapabilities {
        &self.capabilities
    }

    fn identity(&self) -> Value {
        self.identity.clone()
    }

    fn warmup(&mut self) -> Result<WarmupReport, String> {
        self.reset(&ResetContext::default())?;
        let obs_zeros = vec![0.0f32; self.history.as_slice().len()];
        let mut inputs: Vec<(&str, TensorView<'_>)> = vec![
            (
                self.profile.tensor_names.obs_input.as_str(),
                TensorView::F32(&obs_zeros),
            ),
            (
                self.profile.tensor_names.latent_input.as_str(),
                TensorView::F32(&self.active_z),
            ),
        ];
        inputs.extend(self.recurrent.input_views());
        let start = Instant::now();
        let _ = self.actor.run_tensors(&inputs)?;
        let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
        self.reset(&ResetContext::default())?;
        Ok(WarmupReport {
            warmup_steps: 1,
            inference_ms: elapsed_ms,
            golden_checked: false,
            details: json!({
                "family": FAMILY,
                "engine": self.actor.engine().as_str(),
                "latent_dim": self.profile.latent.dim,
                "recurrent": !self.recurrent.is_empty(),
            }),
        })
    }

    fn reset(&mut self, _ctx: &ResetContext) -> Result<(), String> {
        self.history.reset();
        self.recurrent.reset();
        self.last_raw_action.fill(0.0);
        Ok(())
    }

    fn on_task_event(&mut self, event: &TaskEvent) -> Result<(), String> {
        match event {
            TaskEvent::SelectSkill { skill_id } => {
                let raw = self
                    .latent_bank
                    .get(skill_id)
                    .ok_or_else(|| format!("bfm_unknown_skill:{skill_id}"))?;
                self.active_z = Self::prepare_latent(raw, &self.profile.latent)?;
                self.active_skill = Some(skill_id.clone());
                Ok(())
            }
            TaskEvent::SetLatent { latent } => {
                self.active_z = Self::prepare_latent(latent, &self.profile.latent)?;
                self.active_skill = None;
                Ok(())
            }
            TaskEvent::EncodeGoal { goal_features } => {
                let encoder = self
                    .task_encoder
                    .as_mut()
                    .ok_or("bfm_task_encoder_not_configured")?;
                let outputs = encoder.run_tensors(&[(
                    self.profile.tensor_names.encoder_input.as_str(),
                    TensorView::F32(goal_features),
                )])?;
                let (_, z_buf) = outputs
                    .iter()
                    .find(|(n, _)| n == &self.profile.tensor_names.encoder_output)
                    .ok_or("bfm_task_encoder_output_missing")?;
                self.active_z = Self::prepare_latent(z_buf.as_f32()?, &self.profile.latent)?;
                self.active_skill = Some("encoded_goal".into());
                Ok(())
            }
            _ => Err("bfm_unsupported_task_event".into()),
        }
    }

    fn step(&mut self, ctx: &PolicyStepContext<'_>) -> Result<PolicyStepOutput, String> {
        if let TaskInput::Skill { skill_id, .. } = ctx.task {
            if self.active_skill.as_deref() != Some(skill_id.as_str()) {
                self.on_task_event(&TaskEvent::SelectSkill {
                    skill_id: skill_id.clone(),
                })?;
            }
        }
        let frame = self.build_obs_frame(ctx)?;
        let obs_slice = self.history.push(&frame)?.to_vec();

        let mut inputs: Vec<(&str, TensorView<'_>)> = vec![
            (
                self.profile.tensor_names.obs_input.as_str(),
                TensorView::F32(&obs_slice),
            ),
            (
                self.profile.tensor_names.latent_input.as_str(),
                TensorView::F32(&self.active_z),
            ),
        ];
        inputs.extend(self.recurrent.input_views());

        let start = Instant::now();
        let outputs = self.actor.run_tensors(&inputs)?;
        let inference_ms = start.elapsed().as_secs_f64() * 1000.0;

        if !self.recurrent.is_empty() {
            self.recurrent.update_from_outputs(&outputs)?;
        }

        let (_, action_buf) = outputs
            .iter()
            .find(|(n, _)| n == &self.profile.tensor_names.action_output)
            .ok_or("bfm_action_output_missing")?;
        let raw_action_vec = action_buf.as_f32()?.to_vec();
        let decoded = self
            .decoder
            .decode(&raw_action_vec, &ctx.robot.q, &self.mapper)?;
        self.last_raw_action.copy_from_slice(&decoded.policy_raw);

        let mut aux_outputs = BTreeMap::new();
        let mut audit_outputs = BTreeMap::new();
        for (name, buf) in &outputs {
            if let Ok(slice) = buf.as_f32() {
                audit_outputs.insert(name.clone(), slice.to_vec());
                if name != &self.profile.tensor_names.action_output {
                    aux_outputs.insert(name.clone(), slice.to_vec());
                }
            }
        }

        let mut audit_inputs = BTreeMap::new();
        audit_inputs.insert(self.profile.tensor_names.obs_input.clone(), obs_slice);
        audit_inputs.insert(
            self.profile.tensor_names.latent_input.clone(),
            self.active_z.clone(),
        );

        Ok(PolicyStepOutput {
            raw_action: decoded.policy_raw,
            target_q: decoded.target_q,
            kp_override: None,
            kd_override: None,
            aux_outputs,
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

pub struct BfmFactory;

impl PolicyFactory for BfmFactory {
    fn family(&self) -> &'static str {
        FAMILY
    }

    fn supported_contracts(&self) -> &'static [&'static str] {
        &[CONTRACT_LATENT_ACTOR_V1]
    }

    fn build(
        &self,
        policy: &PolicyConfigV2,
        backend: &BackendOptions,
    ) -> Result<Box<dyn PolicyAdapter>, String> {
        let package = VerifiedPackage::load(&policy.package)?;
        let mapper = policy.load_robot_profile(&package)?;
        let profile: BfmIoProfile = serde_json::from_value(policy.io_profile.clone())
            .map_err(|e| format!("bfm_invalid_io_profile:{e}"))?;

        let actor_binding = policy
            .graphs
            .get("actor")
            .ok_or("bfm_actor_graph_binding_missing")?;
        let actor_spec = actor_binding.resolve_spec("actor", &package, backend.engine)?;
        let actor = load_graph(&actor_spec, backend)?;

        let task_encoder = if let Some(enc_binding) = policy.graphs.get("task_encoder") {
            let enc_spec =
                enc_binding.resolve_spec("task_encoder", &package, backend.engine)?;
            Some(load_graph(&enc_spec, backend)?)
        } else {
            None
        };

        let latent_bank = if let Some(bank_rel) = &profile.latent.bank_file {
            package.read_json::<BTreeMap<String, Vec<f32>>>(bank_rel)?
        } else {
            BTreeMap::new()
        };

        let identity = json!({
            "family": FAMILY,
            "contract": policy.contract,
            "model_id": package.manifest.model_id,
            "iteration": package.manifest.iteration,
            "backend": backend.engine.as_str(),
            "manifest_sha256": package.manifest_sha256,
            "skills": latent_bank.keys().cloned().collect::<Vec<_>>(),
            "online_encoder_loaded": task_encoder.is_some(),
        });

        Ok(Box::new(BfmAdapter::new(
            package.manifest.model_id,
            policy.contract.clone(),
            profile,
            mapper,
            actor,
            task_encoder,
            latent_bank,
            identity,
        )?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::{EngineKind, GraphSpec, TensorBuf, TensorDtype, TensorSpec};
    use crate::policy::{AuxFeedback, RobotObservation};
    use std::path::PathBuf;

    struct MockRecurrentBfmGraph {
        spec: GraphSpec,
    }

    impl InferenceGraph for MockRecurrentBfmGraph {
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
            let z = inputs
                .iter()
                .find(|(n, _)| *n == "z")
                .map(|(_, v)| match v {
                    TensorView::F32(s) => s[0],
                    _ => 0.0,
                })
                .unwrap();
            let h_prev = inputs
                .iter()
                .find(|(n, _)| *n == "h_in")
                .map(|(_, v)| match v {
                    TensorView::F32(s) => s[0],
                    _ => 0.0,
                })
                .unwrap();
            let h_next = h_prev + 1.0;
            Ok(vec![
                ("action".into(), TensorBuf::F32(vec![z, h_next])),
                ("h_out".into(), TensorBuf::F32(vec![h_next, h_next])),
            ])
        }
    }

    struct MockEncoderGraph {
        spec: GraphSpec,
    }

    impl InferenceGraph for MockEncoderGraph {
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
            let g = match inputs[0].1 {
                TensorView::F32(s) => s,
                _ => return Err("bad".into()),
            };
            Ok(vec![("z".into(), TensorBuf::F32(vec![g[0], g[1]]))])
        }
    }

    #[test]
    fn bfm_adapter_runs_recurrent_actor_and_switches_skills_and_online_encoder() {
        let mapper = JointMapper::identity(
            vec!["j0".into(), "j1".into()],
            vec![0.1, -0.1],
            vec![0.5, 0.5],
        )
        .unwrap();
        let profile = BfmIoProfile {
            control_hz: 50,
            history_length: 1,
            history_order: HistoryOrder::OldestFirst,
            history_layout: HistoryLayout::Flat2d,
            history_init_fill: HistoryInitFill::RepeatFirst,
            include_base_lin_vel: false,
            latent: LatentConfig {
                dim: 2,
                source: LatentSourceMode::Hybrid,
                bank_file: None,
                default_skill: Some("stand".into()),
                normalize_l2: true,
                norm_scale: Some(1.0),
            },
            recurrent: RecurrentConfig {
                enabled: true,
                states: vec![RecurrentStateBinding {
                    in_name: "h_in".into(),
                    out_name: "h_out".into(),
                    shape: vec![1, 1, 2],
                    dtype: TensorDtype::F32,
                }],
            },
            action: ActionDecoderConfig {
                decode: crate::io::ActionDecodeMode::RelativeDefault,
                raw_clip: Some(10.0),
                strict_missing_zero: false,
            },
            obs_normalizer: None,
            tensor_names: BfmTensorNames::default(),
        };

        let actor_spec = GraphSpec {
            role: "actor".into(),
            artifact_path: PathBuf::from("mock"),
            inputs: vec![
                TensorSpec::f32_1xn("obs", 12),
                TensorSpec::f32_1xn("z", 2),
                TensorSpec::f32("h_in", vec![1, 1, 2]),
            ],
            outputs: vec![
                TensorSpec::f32_1xn("action", 2),
                TensorSpec::f32("h_out", vec![1, 1, 2]),
            ],
        };
        let enc_spec = GraphSpec {
            role: "task_encoder".into(),
            artifact_path: PathBuf::from("mock_enc"),
            inputs: vec![TensorSpec::f32_1xn("goal", 2)],
            outputs: vec![TensorSpec::f32_1xn("z", 2)],
        };

        let mut bank = BTreeMap::new();
        bank.insert("stand".into(), vec![3.0, 4.0]); // normalized -> [0.6, 0.8]
        bank.insert("walk".into(), vec![0.0, 5.0]); // normalized -> [0.0, 1.0]

        let mut adapter = BfmAdapter::new(
            "test-bfm".into(),
            CONTRACT_LATENT_ACTOR_V1.into(),
            profile,
            mapper,
            Box::new(MockRecurrentBfmGraph { spec: actor_spec }),
            Some(Box::new(MockEncoderGraph { spec: enc_spec })),
            bank,
            json!({}),
        )
        .unwrap();

        let report = adapter.warmup().unwrap();
        assert_eq!(report.warmup_steps, 1);

        let robot = RobotObservation {
            q: vec![0.1, -0.1],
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
        let ctx1 = PolicyStepContext {
            step_index: 0,
            timestamp_ns: 1,
            dt_s: 0.02,
            mode: ControlMode::Skill,
            robot: &robot,
            task: &TaskInput::None,
            aux: &aux,
        };
        let out1 = adapter.step(&ctx1).unwrap();
        assert!((out1.raw_action[0] - 0.6).abs() < 1e-6);
        assert!((out1.raw_action[1] - 1.0).abs() < 1e-6);
        assert!((out1.target_q[0] - (0.1 + 0.5 * 0.6)).abs() < 1e-6);

        // Second step verifies recurrent hidden state incremented (h_prev=1 -> h_next=2).
        let out2 = adapter.step(&ctx1).unwrap();
        assert!((out2.raw_action[1] - 2.0).abs() < 1e-6);

        // Online goal encoding updates active_z.
        adapter
            .on_task_event(&TaskEvent::EncodeGoal {
                goal_features: vec![1.0, 0.0],
            })
            .unwrap();
        assert!((adapter.active_latent()[0] - 1.0).abs() < 1e-6);
        adapter.reset(&ResetContext::default()).unwrap();
        let out3 = adapter.step(&ctx1).unwrap();
        assert!((out3.raw_action[0] - 1.0).abs() < 1e-6);
        assert!((out3.raw_action[1] - 1.0).abs() < 1e-6);
    }
}

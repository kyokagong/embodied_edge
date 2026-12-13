//! Layer 2 (`PolicyAdapter` / `PolicyRegistry`) and Layer 3 (`RuntimeTransport`) core contracts.
//!
//! Algorithm families (BlinkMorph, SuperMimic, MorphMimic, BFM, ...) implement `PolicyAdapter`
//! over `backend::InferenceGraph` and register a `PolicyFactory` in `PolicyRegistry`.

use crate::backend::BackendOptions;
use crate::config::PolicyConfigV2;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;

/// High-level business/control modes supported across policy families.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ControlMode {
    Motion,
    Teleop,
    Velocity,
    Skill,
    Standing,
}

/// External input sources required by a policy adapter.
///
/// The unified runtime uses this declaration for fail-closed startup & mode-switch gating.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputRequirements {
    #[serde(default)]
    pub world_odometry: bool,
    #[serde(default)]
    pub pico_state: bool,
    #[serde(default)]
    pub reference_catalog: bool,
    #[serde(default)]
    pub latent_bank: bool,
}

/// Immutable capabilities reported by a loaded `PolicyAdapter`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PolicyCapabilities {
    pub model_id: String,
    pub family: String,
    pub contract: String,
    pub control_hz: u32,
    pub native_joint_names: Vec<String>,
    pub supported_modes: Vec<ControlMode>,
    pub requirements: InputRequirements,
}

/// Canonical robot observation frame independent of specific SDK wire formats.
#[derive(Clone, Debug)]
pub struct RobotObservation {
    pub q: Vec<f32>,
    pub qd: Vec<f32>,
    pub base_quat_wxyz: [f32; 4],
    pub base_ang_vel: [f32; 3],
    pub base_lin_vel: Option<[f32; 3]>,
    pub world_pos: Option<[f32; 3]>,
    pub world_quat_wxyz: Option<[f32; 4]>,
    pub timestamp_ns: u64,
    pub sequence: u64,
}

/// Canonical task / goal input passed to a `PolicyAdapter` on each step.
#[derive(Clone, Debug, Default)]
pub enum TaskInput {
    #[default]
    None,
    Velocity {
        vx: f32,
        vy: f32,
        vyaw: f32,
    },
    MotionGoal(Vec<f32>),
    HumanGoal {
        features: Vec<f32>,
        heading: Vec<f32>,
        point_mask: Vec<bool>,
        frame_mask: Vec<bool>,
        heading_mask: bool,
    },
    Skill {
        skill_id: String,
        goal_vec: Option<Vec<f32>>,
    },
}

/// Optional auxiliary feedback (e.g. 4-effector reference error, contact state).
#[derive(Clone, Debug, Default)]
pub struct AuxFeedback {
    pub ref_feedback: Option<Vec<f32>>,
    pub contact_forces: Option<Vec<f32>>,
    pub extra: BTreeMap<String, Vec<f32>>,
}

/// Single control-step context supplied by the runtime to `PolicyAdapter::step`.
pub struct PolicyStepContext<'a> {
    pub step_index: u64,
    pub timestamp_ns: u64,
    pub dt_s: f32,
    pub mode: ControlMode,
    pub robot: &'a RobotObservation,
    pub task: &'a TaskInput,
    pub aux: &'a AuxFeedback,
}

/// Complete tensor & timing snapshot recorded for non-blocking audit journals.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct InferenceAuditRecord {
    pub step_index: u64,
    pub mode: Option<ControlMode>,
    pub inference_ms: f64,
    pub inputs: BTreeMap<String, Vec<f32>>,
    pub outputs: BTreeMap<String, Vec<f32>>,
}

/// Canonical single-step output returned by `PolicyAdapter::step`.
///
/// Strictly separates `raw_action` (policy output space, fed back to policy history / audit)
/// from `target_q` (native robot joint space, forwarded to `robot-runtime` for mechanical safety).
#[derive(Clone, Debug)]
pub struct PolicyStepOutput {
    pub raw_action: Vec<f32>,
    pub target_q: Vec<f32>,
    pub kp_override: Option<Vec<f32>>,
    pub kd_override: Option<Vec<f32>>,
    pub aux_outputs: BTreeMap<String, Vec<f32>>,
    pub inference_ms: f64,
    pub audit: InferenceAuditRecord,
}

/// Context passed when resetting policy state (mode switch, new episode, recovery).
#[derive(Clone, Debug, Default)]
pub struct ResetContext {
    pub mode: Option<ControlMode>,
    pub initial_q: Option<Vec<f32>>,
}

/// Low-frequency task/goal event (e.g. switching BFM skill or updating latent target).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum TaskEvent {
    SelectSkill {
        skill_id: String,
    },
    SetLatent {
        latent: Vec<f32>,
    },
    EncodeGoal {
        goal_features: Vec<f32>,
    },
    SelectMotion {
        clip_id: String,
    },
    SetVelocity {
        vx: f32,
        vy: f32,
        vyaw: f32,
    },
}

/// Result of post-load warmup and optional golden parity validation (never sends motor commands).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WarmupReport {
    pub warmup_steps: usize,
    pub inference_ms: f64,
    pub golden_checked: bool,
    pub details: Value,
}

/// Unified algorithm / model adapter trait sitting above `backend::InferenceGraph`.
pub trait PolicyAdapter: Send {
    fn capabilities(&self) -> &PolicyCapabilities;
    fn identity(&self) -> Value;
    fn warmup(&mut self) -> Result<WarmupReport, String>;
    fn reset(&mut self, ctx: &ResetContext) -> Result<(), String>;

    fn on_task_event(&mut self, _event: &TaskEvent) -> Result<(), String> {
        Ok(())
    }

    fn step(&mut self, ctx: &PolicyStepContext<'_>) -> Result<PolicyStepOutput, String>;
}

/// Factory registered in `PolicyRegistry` to construct a `PolicyAdapter` from config.
pub trait PolicyFactory: Send + Sync {
    fn family(&self) -> &'static str;
    fn supported_contracts(&self) -> &'static [&'static str];
    fn build(
        &self,
        policy: &PolicyConfigV2,
        backend: &BackendOptions,
    ) -> Result<Box<dyn PolicyAdapter>, String>;
}

/// Central registry routing `(family, contract)` from deployment config to `PolicyAdapter`.
pub struct PolicyRegistry {
    factories: BTreeMap<String, Box<dyn PolicyFactory>>,
}

impl Default for PolicyRegistry {
    fn default() -> Self {
        Self::new()
    }
}

impl PolicyRegistry {
    pub fn new() -> Self {
        Self {
            factories: BTreeMap::new(),
        }
    }

    /// Build a registry pre-populated with all built-in algorithm families.
    pub fn default_builtin() -> Self {
        let mut reg = Self::new();
        reg.register(Box::new(crate::policies::bfm::BfmFactory));
        reg.register(Box::new(crate::policies::supermimic::SuperMimicFactory));
        reg.register(Box::new(crate::policies::morphmimic::MorphMimicFactory));
        reg
    }

    pub fn register(&mut self, factory: Box<dyn PolicyFactory>) {
        self.factories
            .insert(factory.family().to_string(), factory);
    }

    pub fn supported_families(&self) -> Vec<&str> {
        self.factories.keys().map(String::as_str).collect()
    }

    pub fn create(
        &self,
        policy: &PolicyConfigV2,
        backend: &BackendOptions,
    ) -> Result<Box<dyn PolicyAdapter>, String> {
        let factory = self
            .factories
            .get(&policy.family)
            .ok_or_else(|| format!("unsupported_policy_family:{}", policy.family))?;
        if !factory
            .supported_contracts()
            .contains(&policy.contract.as_str())
        {
            return Err(format!(
                "unsupported_policy_contract:{}:{}",
                policy.family, policy.contract
            ));
        }
        factory.build(policy, backend)
    }
}

/// Target command forwarded from Layer 3 runtime to a `RuntimeTransport`.
#[derive(Clone, Debug)]
pub struct RuntimeTarget {
    pub sequence: u64,
    pub target_q: Vec<f32>,
    pub kp_override: Option<Vec<f32>>,
    pub kd_override: Option<Vec<f32>>,
}

/// Software publish receipt returned by `RuntimeTransport` (not a hardware completion ACK).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PublishReceipt {
    pub sequence: u64,
    pub accepted: bool,
    pub reason: Option<String>,
}

/// Transport abstraction isolating `policy-runner` from Q1 v3 TCP / Bumi Unix socket / offline mock.
pub trait RuntimeTransport: Send {
    fn poll_observation(&mut self) -> Result<RobotObservation, String>;
    fn publish_target(&mut self, target: &RuntimeTarget) -> Result<PublishReceipt, String>;
    fn stop(&mut self, reason: &str) -> Result<(), String>;
    fn diagnostics(&self) -> Value;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::PackageSpecV2;
    use std::path::PathBuf;

    #[test]
    fn default_registry_registers_builtin_families_and_rejects_unknown() {
        let reg = PolicyRegistry::default_builtin();
        let families = reg.supported_families();
        assert!(families.contains(&"bfm"));
        assert!(families.contains(&"supermimic"));
        assert!(families.contains(&"morphmimic"));

        let bad_policy = PolicyConfigV2 {
            family: "unknown_algo".into(),
            contract: "v1".into(),
            package: PackageSpecV2 {
                root: PathBuf::from("/tmp/none"),
                manifest: "package_manifest.json".into(),
                manifest_sha256: "a".repeat(64),
            },
            robot_profile: "robot.json".into(),
            io_profile: Value::Null,
            graphs: BTreeMap::new(),
        };
        let err = reg
            .create(&bad_policy, &BackendOptions::onnx_cpu(2))
            .err()
            .unwrap();
        assert!(err.starts_with("unsupported_policy_family:"));

        let bad_contract = PolicyConfigV2 {
            family: "bfm".into(),
            contract: "bfm-nonexistent/v9".into(),
            ..bad_policy
        };
        let err = reg
            .create(&bad_contract, &BackendOptions::onnx_cpu(2))
            .err()
            .unwrap();
        assert!(err.starts_with("unsupported_policy_contract:bfm:"));
    }
}

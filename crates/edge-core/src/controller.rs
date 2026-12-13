//! Shared controller intent, catalog and state. None of these grant SDK authority.
pub use crate::execution::Mode;
use serde::{Deserialize, Serialize};
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ControlCommand {
    StartCollection {
        task_name: String,
    },
    StopCollection,
    Prepare {
        model_id: String,
        mode: Mode,
        config_id: String,
    },
    SelectMotion {
        clip_id: String,
    },
    Start,
    /// Advance a software task and infer without requesting motor authority.
    Preview,
    OperatorInput {
        held: bool,
        sequence: u64,
    },
    Stop,
    Cancel,
    PrepareStand {},
    StandUp {},
    StopAndStand {},
    SwitchMode {
        mode: Mode,
    },
    SelectModel {
        model_id: String,
    },
    SetVelocity {
        vx_mm_s: i32,
        wz_mrad_s: i32,
    },
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Model {
    pub id: String,
    pub available: bool,
    pub reason: Option<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct MotionClip {
    pub id: String,
    pub label: String,
    pub available: bool,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct VerifiedConfig {
    pub id: String,
    pub model_id: String,
    pub valid: bool,
    /// Backend-issued digest of an immutable verified artifact, never a draft flag.
    pub digest: String,
    pub reason: Option<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct SourceDiagnostics {
    pub kind: String,
    pub connected: bool,
    pub device_id: Option<String>,
    pub stream_id: Option<String>,
    pub receive_age_ms: Option<u64>,
    pub reasons: Vec<String>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct BackendSnapshot {
    #[serde(default)]
    pub latest_inference: Option<serde_json::Value>,
    #[serde(default)]
    pub log_status: serde_json::Value,
    #[serde(default)]
    pub metrics: serde_json::Value,
    #[serde(default)]
    pub standing: serde_json::Value,
    pub connected: bool,
    #[serde(default)]
    pub runtime_read_only: bool,
    #[serde(default)]
    pub runtime_diagnostics: Option<serde_json::Value>,
    /// Transport capability only; runtime checks still own execution qualification.
    #[serde(default = "default_execution_available")]
    pub execution_available: bool,
    pub phase: String,
    pub generation: u64,
    pub models: Vec<Model>,
    pub motion_clips: Vec<MotionClip>,
    pub verified_configs: Vec<VerifiedConfig>,
    pub selected_model: Option<String>,
    pub mode: Option<Mode>,
    pub config_id: Option<String>,
    pub task: Option<String>,
    pub source: SourceDiagnostics,
    pub blockers: Vec<String>,
}
fn default_execution_available() -> bool {
    true
}
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct BackendReceipt {
    pub generation: u64,
    pub phase: String,
    pub task: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", content = "parameters", rename_all = "snake_case")]
pub enum PolicyCommand {
    Prepare { mode: Mode },
    StartCollection { task_name: String },
    StopCollection,
    SelectMotion(String),
    Start,
    Preview,
    OperatorInput { held: bool },
    Stop,
    Cancel,
    PrepareStand,
    StandUp,
    StopAndStand,
    SwitchMode(Mode),
    SelectModel(String),
    SetVelocity {
        vx_mm_s: i32,
        wz_mrad_s: i32,
    },
    RpentExecute5pt {
        task_id: String,
        trajectory_id: String,
        fps: u32,
        robot_pos_w: Vec<[[f32; 3]; 5]>,
        robot_quat_w: Vec<[[f32; 4]; 5]>,
        return_to_neutral: bool,
    },
    RpentMotion {
        task_id: String,
        name: String,
        duration_ms: u32,
    },
    RpentStop {
        mode: String,
    },
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReferenceCatalog {
    pub schema: String,
    pub robot_id: String,
    pub model_id: String,
    pub config_id: String,
    pub modes: Vec<ModeEntry>,
    pub clips: Vec<ClipEntry>,
}
#[derive(Clone, Debug, Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub struct ModeEntry {
    pub id: String,
    pub available: bool,
    pub reason: Option<String>,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClipEntry {
    pub id: String,
    pub label: String,
    pub file: String,
    pub sha256: String,
    pub start: usize,
    pub end: usize,
    pub fps: u32,
}

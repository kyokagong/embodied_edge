//! Single-worker Q1 controller. HTTP owns operator intent; this worker owns model history.
use super::{
    journal::Journal,
    model::{Input, Mode as ModelMode, Model},
    package::{Package, PackageTrust},
    reference::{self, Clip},
    release,
    schedule::Episode,
    standing::{EntryKind, StandingPlan, StandingStatus, StandingTask},
};
use crate::blinkmorph_features::{
    align_h1_heading, human_h1_with_heading, human_h10_with_heading, motion_goal, HumanPose, HumanNeutralAlignment, ObservationHistory, RobotProfile,
};
use edge_core::{
    execution::{self, Binding, Deadlines, Mode, SourceBinding, SourceKind, Target},
    execution_wire::{monotonic_ns, HumanInput, Request, Response, V3Client},
};
use serde::{Deserialize, Serialize};
use std::{
    io::{Read, Write},
    net::{SocketAddr, TcpStream},
    path::PathBuf,
    sync::{mpsc, Arc, Mutex},
    thread,
    time::Duration,
};
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub package: PathBuf,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub backend_engine: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inference_threads: Option<usize>,
    #[serde(default)]
    pub intra_op_spinning: bool,
    #[serde(default)]
    pub cuda_device_id: i32,
    #[serde(default)]
    pub rknn_core_mask: u32,
    #[serde(default)]
    pub world_odometry_topics: Option<super::compact_live::Topics>,
    #[serde(default)]
    pub preview_from_validation: bool,
    #[serde(default)]
    pub split_models: Option<super::split::Config>,
    #[serde(default)]
    pub collection: Option<super::collection::Config>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub package_trust: Option<PackageTrust>,
    pub runtime: SocketAddr,
    pub key_file: PathBuf,
    pub principal: String,
    pub hardware_profile: String,
    pub environment: String,
    #[serde(default)]
    pub pico_state: Option<SocketAddr>,
    #[serde(default)]
    pub runtime_feedback_file: Option<PathBuf>,
    #[serde(default)]
    pub journal: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bfm_package: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bfm_threads: Option<usize>,
}
impl Config {
    pub fn validate(&self) -> Result<(), String> {
        if let Some(trust) = &self.package_trust {
            trust.validate()?;
        }
        self.backend_options()?.validate()?;
        if self.principal.is_empty()
            || self.inference_threads.is_some_and(|n| !(1..=8).contains(&n))
            || self.hardware_profile.is_empty()
            || !["mock", "hardware"].contains(&self.environment.as_str())
            || self.runtime.port() == 0
            || self
                .pico_state
                .is_some_and(|s| !s.ip().is_loopback() || s.port() == 0)
            || (!self.runtime.ip().is_loopback() && self.environment == "mock")
        {
            return Err("invalid_policy_service_configuration".into());
        }
        Ok(())
    }
    pub fn backend_options(&self) -> Result<crate::backend::BackendOptions, String> {
        let engine = match self.backend_engine.as_deref() {
            Some(name) => crate::backend::EngineKind::parse(name)?,
            None => crate::backend::EngineKind::OnnxCpu,
        };
        Ok(crate::backend::BackendOptions {
            engine,
            threads: self.inference_threads.unwrap_or(2),
            intra_op_spinning: self.intra_op_spinning,
            cuda_device_id: self.cuda_device_id,
            rknn_core_mask: self.rknn_core_mask,
        })
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct ModelOption {
    pub id: String,
    pub adapter: String,
    pub engine: String,
    pub contract: String,
    pub config_id: String,
    pub config_digest: String,
    pub available: bool,
    pub reason: Option<String>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ActiveAdapter {
    MorphMimic,
    BfmZeroV18,
}
#[derive(Clone, Debug, Serialize)]
pub struct Snapshot {
    #[serde(default)]
    pub active_adapter: String,
    #[serde(default)]
    pub available_models: Vec<ModelOption>,
    #[serde(default)]
    pub model_artifacts: serde_json::Value,
    #[serde(default)]
    pub collection: serde_json::Value,
    #[serde(default)]
    pub pico_trigger_state: Option<PicoTriggerState>,
    pub startup_validated: bool,
    pub preview: serde_json::Value,
    pub connected: bool,
    pub runtime_read_only: bool,
    pub runtime_diagnostics: Option<serde_json::Value>,
    pub phase: String,
    pub generation: u64,
    pub model_id: String,
    pub config_id: String,
    pub config_digest: String,
    pub mode: Mode,
    pub selected_clip: Option<String>,
    pub clips: Vec<String>,
    pub source_kind: String,
    pub reason: String,
    pub published: u64,
    pub inference_ms: f64,
    pub latest_inference: Option<serde_json::Value>,
    pub log_status: serde_json::Value,
    pub debug_trace: Option<String>,
    pub runtime_session: Option<String>,
    pub standing: StandingStatus,
    #[serde(default)]
    pub rpent_state: Option<super::rpent::FivePointState>,
    #[serde(default)]
    pub rpent_task: Option<super::rpent::RpentTaskSnapshot>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lift_guard: Option<serde_json::Value>,
}
#[derive(Clone, Copy, Debug, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ControlState {
    Disabled,
    Enabled,
    PlayingMotion,
    Teleoperating,
    TeleopHolding,
    Standing,
    Lying,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PicoTriggerState {
    AwaitingTrigger,
    Following,
    Holding,
}
impl Snapshot {
    /// Policy intent, not a claim that a mechanical pose or motor state was ACKed.
    pub fn control_state(&self) -> ControlState {
        match self.phase.as_str() {
            "ready" => ControlState::Enabled,
            "running" if self.standing.available && self.standing.stage != "idle" => {
                ControlState::Standing
            }
            "running" if self.mode == Mode::HumanH1 => ControlState::Teleoperating,
            "running" if self.pico_trigger_state == Some(PicoTriggerState::Holding) => {
                ControlState::TeleopHolding
            }
            "running" => ControlState::PlayingMotion,
            _ => ControlState::Disabled,
        }
    }
    /// Move complete tensors to the recorder; copy only the small UI metadata.
    /// The recorder still owns every original input and output before handoff.
    fn take_inference_audit_record(&mut self) -> Result<serde_json::Value, String> {
        let mut record = self
            .latest_inference
            .take()
            .ok_or("inference_record_missing")?;
        let inputs = record
            .as_object_mut()
            .ok_or("inference_record_invalid")?
            .remove("inputs");
        self.latest_inference = Some(record.clone());
        if let Some(inputs) = inputs {
            record["inputs"] = inputs;
        }
        Ok(record)
    }
    /// Called in place after tick/failure audit, before sharing or cloning state.
    /// Full tensors live in the flight recorder; repeated idle copies retain shapes only.
    fn compact_inference_for_publish(&mut self) {
        if let Some(serde_json::Value::Object(record)) = &mut self.latest_inference {
            record.remove("inputs");
        }
    }
    fn begin_inference(
        &mut self,
        binding: &Binding,
        target_sequence: u64,
        observation_sequence: u64,
        input: &Input,
        constants: &std::collections::BTreeMap<String, Vec<f32>>,
        started_ns: u64,
    ) -> Result<(), String> {
        self.begin_inference_with_options(
            binding,
            target_sequence,
            observation_sequence,
            input,
            constants,
            started_ns,
            true,
        )
    }
    fn begin_inference_with_options(
        &mut self,
        binding: &Binding,
        target_sequence: u64,
        observation_sequence: u64,
        input: &Input,
        constants: &std::collections::BTreeMap<String, Vec<f32>>,
        started_ns: u64,
        include_full_tensors: bool,
    ) -> Result<(), String> {
        input.validate()?;
        binding.validate()?;
        let mut input_shapes = serde_json::Map::new();
        for (name, len) in [
            ("obs_history", input.history.len()),
            ("goal_motion", input.motion.len()),
            ("goal_human", input.human.len()),
            ("human_heading", input.heading.len()),
        ] {
            input_shapes.insert(name.into(), serde_json::json!([1, len]));
        }
        for (name, values) in constants {
            input_shapes.insert(name.clone(), serde_json::json!([values.len()]));
        }
        input_shapes.insert("human_point_mask".into(), serde_json::json!([1, 24]));
        input_shapes.insert("human_frame_mask".into(), serde_json::json!([1, 10]));
        input_shapes.insert("human_heading_mask".into(), serde_json::json!([1]));

        let inputs = if include_full_tensors {
            let tensor = |values: serde_json::Value, shape: serde_json::Value, dtype: &str| {
                serde_json::json!({"shape":shape,"dtype":dtype,"values":values})
            };
            let mut map = serde_json::Map::new();
            for (name, values) in [
                ("obs_history", &input.history),
                ("goal_motion", &input.motion),
                ("goal_human", &input.human),
                ("human_heading", &input.heading),
            ] {
                map.insert(
                    name.into(),
                    tensor(
                        serde_json::json!(values),
                        serde_json::json!([1, values.len()]),
                        "float32",
                    ),
                );
            }
            for (name, values) in constants {
                map.insert(
                    name.clone(),
                    tensor(
                        serde_json::json!(values),
                        serde_json::json!([values.len()]),
                        "float32",
                    ),
                );
            }
            map.insert(
                "human_point_mask".into(),
                tensor(
                    serde_json::json!(input.points),
                    serde_json::json!([1, 24]),
                    "bool",
                ),
            );
            map.insert(
                "human_frame_mask".into(),
                tensor(
                    serde_json::json!(input.frames),
                    serde_json::json!([1, 10]),
                    "bool",
                ),
            );
            map.insert(
                "human_heading_mask".into(),
                tensor(
                    serde_json::json!([input.heading_valid]),
                    serde_json::json!([1]),
                    "bool",
                ),
            );
            Some(map)
        } else {
            None
        };
        let mut record = serde_json::json!({
            "schema":"embodied.policy.inference/v1","kind":"policy_inference","clock":"policy_monotonic_ns",
            "trace":{"runtime_session":binding.runtime_session,"control_epoch":binding.control_epoch,
                "task_id":binding.task_id,"task_generation":binding.task_generation,"model_generation":binding.model_generation,
                "target_sequence":target_sequence,"inference_sequence":target_sequence,
                "model_package":binding.model_package,"config_digest":self.config_digest,
                "source_binding":binding.source,"observation_sequence":observation_sequence},
            "mode":binding.mode,"status":"running","inference_ms":null,"observation_age_ms":null,
            "output_name":if binding.mode==Mode::Motion {"action_motion"} else {"action_human"},
            "input_shapes":input_shapes,"started_at_ns":started_ns,"completed_at_ns":null,
            "binding":binding,"model_id":self.model_id,"config_id":self.config_id,"config_digest":self.config_digest,
            "inference_started_at_ns":started_ns,"inference_finished_at_ns":null,
            "raw_action_29":null,"native_goal_22_rad":null,"native_goal22":null,"publication_receipt":null,
            "device_reported":false,"error":null
        });
        if let Some(inputs) = inputs {
            record["inputs"] = serde_json::Value::Object(inputs);
        }
        // The ordinary journal enforces its own record size in its writer.
        // The debug writer records the full payload independently.
        self.latest_inference = Some(record);
        Ok(())
    }
    fn record_inference_output(
        &mut self,
        raw: Option<&[f32; 29]>,
        native: Option<&[f32; 22]>,
        finished_ns: u64,
    ) {
        if let Some(record) = &mut self.latest_inference {
            if let Some(raw) = raw {
                record["raw_action_29"] = serde_json::json!(raw);
            }
            if let Some(native) = native {
                record["native_goal_22_rad"] = serde_json::json!(native);
                record["native_goal22"] = serde_json::json!(native);
            }
            record["inference_finished_at_ns"] = finished_ns.into();
            record["completed_at_ns"] = finished_ns.into();
            record["status"] = if record["native_goal_22_rad"].is_null() {
                "inferred"
            } else {
                "completed"
            }
            .into();
            if let Some(start) = record["started_at_ns"].as_u64() {
                self.inference_ms = finished_ns.saturating_sub(start) as f64 / 1e6;
                record["inference_ms"] = self.inference_ms.into();
            }
        }
    }
    fn record_native_application(
        &mut self,
        native: &[f32; 22],
        supervised: bool,
    ) -> Result<(), String> {
        let record = self
            .latest_inference
            .as_mut()
            .ok_or("inference_trace_missing_for_command")?;
        if record["native_goal_22_rad"].is_null() || native.iter().any(|v| !v.is_finite()) {
            return Err("inference_output_missing_or_command_invalid".into());
        }
        record["applied_native_target_22_rad"] = serde_json::json!(native);
        record["command_conversion"] = if supervised {
            serde_json::json!({"basis":"supervised_neutral_trajectory","raw_policy_output_applied":false,
                "first_command_basis":"current_authenticated_observation_q","planned_max_velocity_rad_s":0.06,
                "observation_sequence":record["trace"]["observation_sequence"],"raw_onnx_output_verified":false,
                "application_stage":"prepared_command"})
        } else {
            serde_json::json!({"basis":"raw_policy_native","raw_policy_output_applied":true,"application_stage":"prepared_command"})
        };
        Ok(())
    }
    fn record_inference_error(&mut self, error: &str, at_ns: u64) {
        let record=self.latest_inference.get_or_insert_with(||serde_json::json!({
            "schema":"embodied.policy.inference/v1","kind":"policy_inference_error",
            "inference_started_at_ns":null,"inputs":null,"raw_action_29":null,"native_goal_22_rad":null,
            "publication_receipt":null,"device_reported":false
        }));
        record["status"] = "error".into();
        if record["completed_at_ns"].is_null() && !record["started_at_ns"].is_null() {
            record["completed_at_ns"] = at_ns.into();
            record["inference_finished_at_ns"] = at_ns.into();
            if let Some(start) = record["started_at_ns"].as_u64() {
                self.inference_ms = at_ns.saturating_sub(start) as f64 / 1e6;
                record["inference_ms"] = self.inference_ms.into();
            }
        }
        record["error"] = error.chars().take(1024).collect::<String>().into();
        record["error_truncated"] = error.chars().count().gt(&1024).into();
        record["error_at_ns"] = at_ns.into();
    }
    fn record_publication_receipt(
        &mut self,
        receipt: &execution::Receipt,
        received_ns: u64,
    ) -> Result<(), String> {
        let record = self
            .latest_inference
            .as_mut()
            .ok_or("inference_trace_missing_for_receipt")?;
        if receipt.stage != execution::ReceiptStage::SdkPublished
            || receipt.version != execution::VERSION
            || record["trace"]["target_sequence"].as_u64() != Some(receipt.sequence)
            || record["binding"]
                != serde_json::to_value(&receipt.binding).map_err(|e| e.to_string())?
            || receipt
                .commanded_native
                .is_none_or(|q| q.iter().any(|v| !v.is_finite()))
        {
            return Err("inference_publication_receipt_mismatch".into());
        }
        // Only the authenticated runtime receipt supplies commanded values.
        // The model's native goal is retained separately and is never copied here.
        if record["command_conversion"].is_object() {
            record["command_conversion"]["application_stage"] = "sdk_published".into();
        }
        record["publication_receipt"] = serde_json::to_value(receipt).map_err(|e| e.to_string())?;
        record["publication_receipt_received_at_ns"] = received_ns.into();
        Ok(())
    }
    fn record_runtime_response(&mut self, response: &Response) {
        if self.phase == "fault" {
            self.phase = "disarmed".into();
        }
        self.connected = true;
        self.runtime_session = Some(response.runtime_session.clone());
        self.runtime_read_only = response.read_only;
        self.runtime_diagnostics = response.diagnostics.clone();
        if response.read_only {
            self.reason = "runtime_read_only".into();
        } else if let Some(error) = &response.error {
            self.reason = error.clone();
        } else if self.reason == "runtime_read_only" {
            self.reason.clear();
        }
    }
    fn supervised_scope(&self) -> bool {
        supervised_scope(self.runtime_diagnostics.as_ref())
    }
    fn standing_entry(&self, kind: EntryKind) -> Result<EntryKind, String> {
        if hoisted_scope(self.runtime_diagnostics.as_ref()) {
            return Ok(kind);
        }
        if self.supervised_scope() {
            if matches!(kind, EntryKind::HalfSquat) {
                return Err("supervised_standing_trial_only_neutral".into());
            }
            if !supervised_neutral_allowed(self.runtime_diagnostics.as_ref()) {
                return Err("supervised_standing_trial_task_not_allowed".into());
            }
            Ok(EntryKind::SupervisedNeutral)
        } else if matches!(kind, EntryKind::SupervisedNeutral) {
            Err("supervised_standing_trial_scope_lost".into())
        } else {
            Ok(kind)
        }
    }
    fn execution_allowed(&self, command: &Command) -> Result<(), String> {
        if self.runtime_read_only
            && matches!(
                command,
            Command::StartCollection { .. }
                | Command::Prepare { .. }
                | Command::Start
                | Command::PrepareStand
                | Command::StandUp
                | Command::StopAndStand
                | Command::SwitchMode(Mode::HumanH1)
                | Command::OperatorInput { held: true }
                | Command::RpentExecute5pt { .. }
                | Command::RpentMotion { .. }
        ) {
            return Err("runtime_read_only".into());
        }
        if self.supervised_scope() {
            if matches!(
                command,
                Command::StartCollection { .. }
                    | Command::Prepare { .. }
                    | Command::PrepareStand
                    | Command::StandUp
                    | Command::SelectMotion(_)
                    | Command::SwitchMode(_)
            ) || (matches!(command, Command::Start)
                && (self.selected_clip.as_deref() != Some("standing_neutral")
                    || !supervised_neutral_allowed(self.runtime_diagnostics.as_ref())))
            {
                return Err("supervised_standing_trial_only_neutral".into());
            }
            if matches!(command, Command::StopAndStand) {
                self.standing_entry(EntryKind::Neutral)?;
            }
        }
        Ok(())
    }
}

fn execution_scope_kind(diagnostics: Option<&serde_json::Value>) -> Option<&str> {
    diagnostics
        .and_then(|d| d.pointer("/execution_scope/kind"))
        .and_then(|v| v.as_str())
}
fn supervised_scope(diagnostics: Option<&serde_json::Value>) -> bool {
    execution_scope_kind(diagnostics) == Some("supervised_standing_trial")
}
fn hoisted_scope(diagnostics: Option<&serde_json::Value>) -> bool {
    matches!(execution_scope_kind(diagnostics), Some("hoisted_sdk" | "operational_sdk"))
}
fn supported_hoisted_entry(
    diagnostics: Option<&serde_json::Value>,
    config_hardware_profile: &str,
) -> bool {
    let expected = match execution_scope_kind(diagnostics) {
        Some("hoisted_sdk") => "q1-hoisted-sdk-historical-v1",
        Some("operational_sdk") => "q1-operational-sdk-historical-v1",
        _ => return false,
    };
    config_hardware_profile == expected
        && diagnostics.and_then(|d| d["hardware_profile"].as_str()) == Some(expected)
}

fn supervised_neutral_allowed(diagnostics: Option<&serde_json::Value>) -> bool {
    supervised_scope(diagnostics)
        && diagnostics
            .and_then(|d| d.pointer("/execution_scope/allowed_task_ids"))
            .and_then(|v| v.as_array())
            .is_some_and(|ids| ids.len() == 1 && ids[0].as_str() == Some("standing_neutral"))
}
pub use edge_core::controller::PolicyCommand as Command;

struct Call {
    generation: u64,
    command: Command,
    received_at: std::time::Instant,
    request_id: Option<String>,
    reply: mpsc::SyncSender<Result<Snapshot, String>>,
}
fn startup_audit_record(
    s: &Snapshot,
    model_sha: &str,
    source_manifest_sha: &str,
    at_ns: u64,
) -> serde_json::Value {
    serde_json::json!({"kind":"startup","at_ns":at_ns,"generation":s.generation,"phase":s.phase,
        "model_id":s.model_id,"model_sha256":model_sha,"source_manifest_sha256":source_manifest_sha,
        "config_id":s.config_id,"config_digest":s.config_digest,"runtime_session":s.runtime_session,"connected":s.connected,"warmup_completed":true,
        "warmup_only":true,"policy_inference_count":0,"sdk_publication_count":0,"motion_requested":false})
}
fn runtime_connection_audit_record(
    s: &Snapshot,
    r: &Response,
    at_ns: u64,
) -> Option<serde_json::Value> {
    (!s.connected || s.runtime_session.as_deref()!=Some(r.runtime_session.as_str())).then(||
        serde_json::json!({"kind":"runtime_connected","at_ns":at_ns,"generation":s.generation,
            "previous_runtime_session":s.runtime_session,"runtime_session":r.runtime_session,
            "runtime_read_only":r.read_only,"task_id":s.selected_clip,"model_id":s.model_id,"config_digest":s.config_digest}))
}
/// Used by the real worker and model-free tests. No command bypasses request/result audit.
trait OperatorDispatch {
    fn dispatch_snapshot(&self) -> &Snapshot;
    fn dispatch_audit(&self) -> &Journal;
    fn dispatch_binding(&self) -> Option<&Binding> {
        None
    }
    fn dispatch_execute(
        &mut self,
        command: Command,
        received_at: std::time::Instant,
    ) -> Result<(), String>;
    fn dispatch_log_fault(&mut self, error: &str);
}
fn audited_operator_dispatch<W: OperatorDispatch>(
    w: &mut W,
    generation: u64,
    command: Command,
    received_at: std::time::Instant,
    origin_request_id: Option<String>,
) -> Result<Snapshot, String> {
    let request_id = origin_request_id.unwrap_or_else(|| format!("operator-{:016x}", rand::random::<u64>()));
    let age = received_at.elapsed();
    let audit_command = match &command {
        Command::RpentExecute5pt {
            task_id,
            trajectory_id,
            fps,
            robot_pos_w,
            return_to_neutral,
            ..
        } => serde_json::json!({
            "kind": "rpent_execute_5pt",
            "task_id": task_id,
            "trajectory_id": trajectory_id,
            "fps": fps,
            "frames": robot_pos_w.len(),
            "return_to_neutral": return_to_neutral,
        }),
        _ => serde_json::json!(&command),
    };
    let event = |w: &W, kind: &str| {
        let s = w.dispatch_snapshot();
        let binding = w.dispatch_binding();
        serde_json::json!({"kind":kind,"request_id":request_id,"at_ns":monotonic_ns(),
            "generation":s.generation,"requested_generation":generation,"queue_age_ms":age.as_secs_f64()*1000.,"phase":s.phase,"mode":s.mode,
            "runtime_session":s.runtime_session,"task_id":binding.map(|b|b.task_id.as_str()).or(s.selected_clip.as_deref()),
            "task_generation":binding.map(|b|b.task_generation),"model_id":s.model_id,"config_digest":s.config_digest,
            "command":audit_command})
    };
    let requested = event(w, "operator_command_requested");
    if let Err(e) = w.dispatch_audit().record_critical(requested) {
        let error = format!("operator_request_audit_failed:{e}");
        w.dispatch_log_fault(&error);
        return Err(error);
    }
    let result = if received_at.elapsed() > Duration::from_millis(200) {
        Err("control_request_expired_in_queue".into())
    } else if generation != w.dispatch_snapshot().generation {
        Err("stale_control_generation".into())
    } else {
        w.dispatch_execute(command.clone(), received_at)
    };
    let mut completed = event(w, "operator_command_result");
    completed["binding"] = serde_json::json!(w.dispatch_binding());
    completed["trace_id"] = serde_json::json!(w.dispatch_snapshot().debug_trace);
    completed["result"] = if result.is_ok() {
        "accepted"
    } else {
        "rejected"
    }
    .into();
    completed["error"] = serde_json::json!(result.as_ref().err());
    if let Err(e) = w.dispatch_audit().record_critical(completed) {
        let error = format!("operator_result_audit_failed:{e}");
        w.dispatch_log_fault(&error);
        return Err(error);
    }
    result.map(|()| {
        let mut s = w.dispatch_snapshot().clone();
        s.log_status = w.dispatch_audit().status();
        s
    })
}
pub struct Controller {
    tx: mpsc::SyncSender<Option<Call>>,
    snapshot: Arc<Mutex<Snapshot>>,
    join: Option<thread::JoinHandle<()>>,
}
impl Controller {
    pub fn spawn(config: Config) -> Result<Self, String> {
        Self::spawn_with_debug(config, edge_core::debug_log::Paths::from_env())
    }

    pub fn spawn_with_debug(
        config: Config, debug_paths: Option<edge_core::debug_log::Paths>,
    ) -> Result<Self, String> {
        config.validate()?;
        let feedback = config
            .runtime_feedback_file
            .as_deref()
            .map(FeedbackCache::open)
            .transpose()?;
        let package_root = if config.package.join("release.json").exists() {
            match &config.package_trust {
                Some(trust) => {
                    release::open_pinned(&config.package, trust)?;
                }
                None => {
                    release::open(&config.package)?;
                }
            }
            config.package.join("bundle")
        } else {
            config.package.clone()
        };
        let journal_path = config
            .journal
            .clone()
            .unwrap_or_else(|| PathBuf::from("artifacts/policies/blinkmorph/policy-flight.jsonl"));
        let audit = open_policy_journal(&journal_path)?;
        let p = match &config.package_trust {
            Some(trust) => Package::load_pinned(&package_root, "q1", trust)?,
            None => Package::load(&package_root, "q1")?,
        };
        if p.is_compact() && config.preview_from_validation {return Err("compact_validation_preview_is_not_live_input".into());}
        let validation_inputs = if config.preview_from_validation {
            load_validation_preview(&p)?
        } else {
            Vec::new()
        };
        let backend_options = config.backend_options()?;
        let mut model = Model::load_with_backend(&p, &backend_options, config.split_models.as_ref())?;
        let compact_feedback=if model.requires_ref_feedback(){
            let (mut sample,feedback)=super::compact::warmup_sample(&p.compact_source()?)?;
            model.infer_with_ref_feedback(&sample,ModelMode::Motion,&feedback)?;
            if model.human_loaded() {
                sample.frames = std::array::from_fn(|i| i < model.human_horizon());
                model.infer_with_ref_feedback(&sample,ModelMode::HumanH1,&feedback)?;
            }
            Some(super::compact_live::Feedback::start(&p,config.world_odometry_topics.as_ref())?)
        }else{
        // Warm graph allocations offline; these tensors never enter an episode or a target.
        let warm = Input {
            history: vec![0.; 930],
            motion: vec![0.; 670],
            human: vec![0.; 2160],
            heading: vec![0.; 60],
            points: [false; 24],
            frames: [false; 10],
            heading_valid: false,
        };
        let _ = model.infer(&warm, ModelMode::Motion)?;
        let mut human_warm = warm.clone();
        human_warm.points = std::array::from_fn(|i| [0, 7, 8, 20, 21].contains(&i));
        human_warm.frames[0] = true;
        human_warm.heading_valid = true;
        let _ = model.infer(&human_warm, ModelMode::HumanH1)?;
            None
        };
        let profile = RobotProfile::from_json(&p.metadata)?;
        let clips = reference::load(&p)?;
        let standing_plan = reference::load_standing_windows(&p)?
            .map(|(half_squat, seated)| StandingPlan::with_seated(&profile, half_squat, seated))
            .transpose()?;
        let model_id = release::identity(&p);
        let digest = {
            use sha2::{Digest, Sha256};
            format!(
                "{:x}",
                Sha256::digest(serde_json::to_vec(&config).map_err(|e| e.to_string())?)
            )
        };
        let primary_engine = backend_options.engine.as_str().to_string();
        let primary_contract = if p.is_compact() {
            "mimic-compact-ref-feedback/v1"
        } else {
            "blinkmorph-v1"
        }
        .to_string();
        let primary_config_id = format!("{}-{}", config.environment, &digest[..12]);
        let primary_config_digest = digest.clone();
        let primary_model_id = model_id.clone();
        let primary_clips: Vec<String> = clips.iter().map(|c| c.name.clone()).collect();
        let primary_artifacts = model.identity();

        let bfm = match &config.bfm_package {
            Some(path) => {
                let mut bfm_opts = backend_options.clone();
                if let Some(t) = config.bfm_threads {
                    bfm_opts.threads = t.clamp(1, 8);
                }
                Some(crate::policies::bfm_zero_v18::BfmZeroV18::load_with_backend(
                    path, &bfm_opts,
                )?)
            }
            None => None,
        };
        let mut available_models = vec![ModelOption {
            id: primary_model_id.clone(),
            adapter: "morphmimic".into(),
            engine: primary_engine,
            contract: primary_contract,
            config_id: primary_config_id.clone(),
            config_digest: primary_config_digest.clone(),
            available: true,
            reason: None,
        }];
        if let Some(bfm_model) = &bfm {
            available_models.push(ModelOption {
                id: bfm_model.model_id.clone(),
                adapter: crate::policies::bfm_zero_v18::ADAPTER_NAME.into(),
                engine: bfm_model.engine_name().into(),
                contract: crate::policies::bfm_zero_v18::CONTRACT_SCHEMA.into(),
                config_id: format!("bfm-v18-{}", &bfm_model.config_digest[..12]),
                config_digest: bfm_model.config_digest.clone(),
                available: true,
                reason: None,
            });
        }

        let mut snap = Snapshot {
            active_adapter: "morphmimic".into(),
            available_models,
            model_artifacts: serde_json::Value::Null,
            collection: serde_json::Value::Null,
            pico_trigger_state: None,
            startup_validated: false,
            preview: serde_json::json!({"status":"waiting"}),
            connected: false,
            runtime_read_only: false,
            runtime_diagnostics: None,
            phase: "disarmed".into(),
            generation: 1,
            model_id,
            config_id: primary_config_id.clone(),
            config_digest: digest,
            mode: Mode::Motion,
            selected_clip: None,
            clips: primary_clips.clone(),
            source_kind: config.environment.clone(),
            reason: "runtime_not_connected".into(),
            published: 0,
            inference_ms: 0.,
            latest_inference: None,
            log_status: audit.status(),
            debug_trace: None,
            runtime_session: None,
            standing: StandingStatus {
                available: standing_plan.is_some(),
                stage: "idle".into(),
                ..StandingStatus::default()
            },
            rpent_state: None,
            rpent_task: None,
            lift_guard: None,
        };
        audit.record_critical(startup_audit_record(
            &snap,
            &p.model_sha,
            &p.source_manifest_sha,
            monotonic_ns(),
        ))?;
        snap.model_artifacts = model.identity();
        let audit = audit.with_debug(debug_paths.and_then(|paths| edge_core::debug_log::Recorder::start(
            paths, "policy-runner",
            serde_json::json!({"model":snap.model_artifacts,"model_id":snap.model_id,
                "config_digest":snap.config_digest,"source_manifest_sha256":p.source_manifest_sha,
                "native_joint_names":profile.native_joint_names,"translator":p.metadata.pointer("/robot/translator")}),
        ).map_err(|error| eprintln!("policy-runner debug recorder: {error}")).ok()));
        let teleop_neutral = reference::load_teleop_neutral(&p)?;
        let pico_neutral = if config.pico_state.is_some() {
            teleop_neutral.clone()
        } else {
            None
        };
        let rpent_fallback_z = standing_plan
            .as_ref()
            .map(StandingPlan::neutral_height)
            .unwrap_or(0.4205);
        let (rpent_neutral_local, rpent_mapper) = match (&compact_feedback, &profile.default_joint_pos) {
            (Some(fb), q_def) if q_def.len() == 22 => {
                let q_arr: [f32; 22] = q_def.clone().try_into().unwrap();
                match fb.five_point_from_root([0.0, 0.0, rpent_fallback_z], [1.0, 0.0, 0.0, 0.0], &q_arr) {
                    Ok((np, nq)) => {
                        let local = super::rpent::to_local_five_point(&np, &nq).ok();
                        let mapper = teleop_neutral
                            .clone()
                            .and_then(|hn| super::rpent::RobotToHumanMapper::new(np, nq, hn).ok());
                        (local, mapper)
                    }
                    Err(_) => (None, None),
                }
            }
            _ => (None, None),
        };
        let pico_receiver = config.pico_state.map(PicoReceiver::start).transpose()?;
        let snapshot = Arc::new(Mutex::new(snap));
        let (tx, rx) = mpsc::sync_channel(16);
        let shared = snapshot.clone();
        let key = read_key(&config.key_file)?;
        let join = thread::Builder::new()
            .name("blinkmorph-policy".into())
            .spawn(move || {
                #[cfg(target_os = "linux")]
                unsafe {
                    // Pin policy control/inference thread to dedicated big core CPU 7
                    // with SCHED_FIFO priority 50 (avoiding CPU 4 Agent, CPU 5 sdk-server, CPU 6 device_manager).
                    let target_cpu: usize = 7;
                    if libc::sysconf(libc::_SC_NPROCESSORS_ONLN) > target_cpu as libc::c_long {
                        let mut set: libc::cpu_set_t = std::mem::zeroed();
                        libc::CPU_ZERO(&mut set);
                        libc::CPU_SET(target_cpu, &mut set);
                        if libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set) == 0 {
                            eprintln!("blinkmorph-policy pinned control thread to CPU {target_cpu}");
                        }
                    }
                    let param = libc::sched_param { sched_priority: 50 };
                    if libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) == 0 {
                        eprintln!("blinkmorph-policy enabled SCHED_FIFO priority 50");
                    }
                }
                let mut w = Worker {
                    config,
                    key,
                    snap: shared.lock().unwrap().clone(),
                    client: None,
                    model,
                    compact_feedback,
                    capture: None,
                    inference_constants: p.constants.clone(),
                    profile,
                    clips,
                    preview_history: ObservationHistory::default(),
                    preview_previous: [0.;29],
                    preview_sequence: 0,
                    preview_window: std::collections::VecDeque::new(),
                    validation_inputs,
                    preview_frame: 0,
                    preview_observation: 0,
                    history: ObservationHistory::default(),
                    episode: None,
                    binding: None,
                    clip_frame: 0,
                    walk_hold: None,
                    pico: None,
                    pico_teleop: None,
                    pico_receiver,
                    pico_neutral,
                    last_h1_target: None,
                    h1_hold_reference: None,
                    audit,
                    feedback,
                    standing_plan,
                    standing_task: None,
                    standing_kind: None,
                    standing_entry: None,
                    standing_wait_started: None,
                    pending_standing: None,
                    hoisted_limits_cache: None,
                    rpent_mapper,
                    rpent_neutral_local,
                    rpent_fallback_z,
                    rpent_world_z_offset: 0.0,
                    rpent_trajectory: None,
                    rpent_motion: None,
                    rpent_estop_locked: false,
                    rpent_fallen: false,
                    rpent_fall_reason: None,
                    primary_model_id,
                    primary_config_id,
                    primary_config_digest,
                    primary_clips,
                    primary_artifacts,
                    bfm,
                    active_adapter: ActiveAdapter::MorphMimic,
                    bfm_command: crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { ema_alpha: 0.25 },
                    lift_guard: super::lift_guard::LiftGuard::default(),
                    pipelined_observation: None,
                };
                let mut reconnect_at = 0;
                let mut preview_at = 0;
                let mut pico_binding_at = 0;
                let mut stop_observe_at = 0;
                let mut snap_publish_at = 0;
                loop {
                    let mut dirty = false;
                    while let Ok(call) = rx.try_recv() {
                        dirty = true;
                        match call {
                            None => {
                                let _ = w.stop();
                                return;
                            }
                            Some(Call {
                                generation,
                                command,
                                received_at,
                                request_id,
                                reply,
                            }) => {
                                let result = audited_operator_dispatch(
                                    &mut w,
                                    generation,
                                    command,
                                    received_at,
                                    request_id,
                                );
                                let _ = reply.send(result);
                            }
                        }
                    }
                    let now = monotonic_ns();
                    if w.client.is_none() && now >= reconnect_at {
                        match V3Client::connect(w.config.runtime, &w.key, &w.config.principal) {
                            Ok(mut c) => match c.request(Request::Observe) {
                                Ok(r) => {
                                    if let Err(error) = w.record_runtime_response(&r) {
                                        w.fail(&error);
                                    } else {
                                        w.preview_history = ObservationHistory::default();
                                        w.preview_previous = [0.;29];
                                        w.preview_observation = 0;
                                        w.client = Some(c);
                                        if !w.snap.runtime_read_only {
                                            if let Err(error) = w.validate_startup_binding() {
                                                // Keep retrying cleanly instead of latching a permanent fault.
                                                w.snap.startup_validated = false;
                                                w.snap.connected = false;
                                                w.snap.phase = "disarmed".into();
                                                w.snap.reason = format!("startup_validation_pending:{error}");
                                                w.client = None;
                                            }
                                        }
                                    }
                                }
                                Err(e) => { w.snap.reason = e; },
                            },
                            Err(e) => { w.snap.reason = e; },
                        }
                        reconnect_at = now.saturating_add(1_000_000_000);
                    }
                    // Running ticks obtain authoritative state through Permit; an idle
                    // Observe RPC must not consume the next running policy deadline.
                    let due = w.episode.as_ref().is_some_and(|e| e.due(now));
                    if w.snap.phase == "running" && due {
                        dirty = true;
                        if let Err(e) = w.tick() {
                            w.fail(&e);
                        }
                    } else if w.snap.phase == "stopping"
                        && w.client.is_some()
                        && now >= stop_observe_at
                    {
                        dirty = true;
                        stop_observe_at = now.saturating_add(20_000_000);
                        if let Err(e) = w.observe() {
                            w.fail(&e);
                        }
                    }
                    if w.snap.phase != "running" && w.client.is_some() && now >= preview_at {
                        dirty = true;
                        preview_at = next_preview_deadline(preview_at, now);
                        if let Err(error) = w.preview_tick() {
                            w.snap.preview = serde_json::json!({"status":"blocked","error":error,"published":false});
                        }
                    }
                    if now >= pico_binding_at && w.client.is_some()
                        && !w.snap.runtime_read_only && w.snap.mode != Mode::HumanH1
                    {
                        dirty = true;
                        pico_binding_at = now.saturating_add(250_000_000);
                        // A collector refresh never starts or retires a task. A
                        // mismatched device/calibration remains visibly unbound.
                        let _ = w.refresh_pico_source();
                    }
                    if let Some(capture) = &w.capture {
                        w.snap.collection = capture.snapshot();
                        if capture.is_active() {
                            dirty = true;
                        }
                        if capture.is_active()
                            && w.snap.collection["status"] == "failed"
                            && w.snap.phase == "running"
                            && w.snap.mode == Mode::HumanH1
                        {
                            w.fail("teleop_recording_failed");
                        }
                    }
                    if dirty || now >= snap_publish_at {
                        w.snap.log_status = w.audit.status();
                        // tick() and fail() already queued their complete inference record.
                        // Strip before cloning, so idle loops never copy full tensors.
                        w.snap.compact_inference_for_publish();
                        *shared.lock().unwrap() = w.snap.clone();
                        snap_publish_at = now.saturating_add(50_000_000);
                    }
                    thread::sleep(Duration::from_millis(1));
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            tx,
            snapshot,
            join: Some(join),
        })
    }
    pub fn snapshot(&self) -> Snapshot {
        self.snapshot
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }
    pub fn command(&self, generation: u64, command: Command) -> Result<Snapshot, String> {
        self.command_received(generation, command, std::time::Instant::now())
    }
    pub fn command_received(
        &self,
        generation: u64,
        command: Command,
        received_at: std::time::Instant,
    ) -> Result<Snapshot, String> {
        self.command_with_request_id(generation, command, received_at, None)
    }
    pub fn command_with_request_id(
        &self, generation: u64, command: Command, received_at: std::time::Instant,
        request_id: Option<String>,
    ) -> Result<Snapshot, String> {
        let (tx, rx) = mpsc::sync_channel(1);
        self.tx
            .try_send(Some(Call {
                generation,
                command,
                received_at,
                request_id,
                reply: tx,
            }))
            .map_err(|_| "policy_command_queue_full_or_stopped")?;
        rx.recv_timeout(Duration::from_secs(3))
            .map_err(|_| "policy_command_timeout")?
    }
}
impl Drop for Controller {
    fn drop(&mut self) {
        let _ = self.tx.send(None);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}
fn open_policy_journal(path: &std::path::Path) -> Result<Journal, String> {
    Journal::open_operational_retained(path, 64 * 1024 * 1024)
}
fn read_key(path: &std::path::Path) -> Result<Vec<u8>, String> {
    use std::os::unix::fs::MetadataExt;
    let m = std::fs::symlink_metadata(path).map_err(|e| e.to_string())?;
    if !m.is_file() || m.mode() & 0o077 != 0 || !(32..=4096).contains(&m.len()) {
        return Err("execution_key_file_must_be_private_regular_32_to_4096_bytes".into());
    }
    std::fs::read(path).map_err(|e| e.to_string())
}
struct FeedbackCache {
    path: PathBuf,
    _lock: std::fs::File,
}
impl FeedbackCache {
    fn open(path: &std::path::Path) -> Result<Self, String> {
        use std::os::unix::{fs::OpenOptionsExt, io::AsRawFd};
        let path = std::path::absolute(path).map_err(|e| e.to_string())?;
        let parent = path.parent().ok_or("runtime_feedback_parent_missing")?;
        if parent.canonicalize().map_err(|e| e.to_string())? != parent {
            return Err("runtime_feedback_parent_must_not_use_symlinks".into());
        }
        Self::validate(&path)?;
        let lock_path = path.with_file_name(format!(
            "{}.lock",
            path.file_name()
                .ok_or("runtime_feedback_name_missing")?
                .to_string_lossy()
        ));
        let lock = std::fs::OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOFOLLOW)
            .mode(0o600)
            .open(lock_path)
            .map_err(|e| e.to_string())?;
        Self::private_metadata(&lock.metadata().map_err(|e| e.to_string())?)?;
        if unsafe { libc::flock(lock.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            return Err("runtime_feedback_writer_already_running".into());
        }
        let cache = Self { path, _lock: lock };
        cache.write(None, false, Some("awaiting_authenticated_runtime"))?;
        Ok(cache)
    }
    fn private_metadata(metadata: &std::fs::Metadata) -> Result<(), String> {
        use std::os::unix::fs::MetadataExt;
        if !metadata.is_file()
            || metadata.uid() != unsafe { libc::geteuid() }
            || metadata.mode() & 0o077 != 0
            || metadata.len() > 65536
        {
            return Err("runtime_feedback_requires_private_owned_bounded_regular_file".into());
        }
        Ok(())
    }
    fn validate(path: &std::path::Path) -> Result<(), String> {
        match std::fs::symlink_metadata(path) {
            Ok(metadata) => {
                Self::private_metadata(&metadata)?;
                let value: serde_json::Value =
                    serde_json::from_slice(&std::fs::read(path).map_err(|e| e.to_string())?)
                        .map_err(|e| e.to_string())?;
                if value["schema"] != "embodied.q1.sdk-readonly-state/v1"
                    || value["robot_id"] != "q1"
                    || value["read_only"] != true
                    || value["motor_permission"] != false
                {
                    return Err("runtime_feedback_refuses_unrelated_file".into());
                }
                Ok(())
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(error) => Err(error.to_string()),
        }
    }
    fn write(
        &self,
        diagnostics: Option<&serde_json::Value>,
        connected: bool,
        error: Option<&str>,
    ) -> Result<(), String> {
        use std::os::unix::fs::OpenOptionsExt;
        let received_unix_ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_err(|e| e.to_string())?
            .as_millis()
            .min(u64::MAX as u128) as u64;
        // This timestamp records this authenticated response's PC receipt only.
        // The remote generation and individual SDK receipt clocks remain unmodified.
        let value = serde_json::json!({"schema":"embodied.q1.sdk-readonly-state/v1","robot_id":"q1","connected":connected,"read_only":true,"motor_permission":false,"received_unix_ms":received_unix_ms,"diagnostics":diagnostics,"error":error});
        let bytes = serde_json::to_vec(&value).map_err(|e| e.to_string())?;
        if bytes.len() > 65536 {
            return Err("runtime_feedback_exceeds64KiB".into());
        }
        Self::validate(&self.path)?;
        let temporary = self.path.with_file_name(format!(
            "{}.{}.tmp",
            self.path.file_name().unwrap().to_string_lossy(),
            rand::random::<u64>()
        ));
        let result = (|| {
            let mut file = std::fs::OpenOptions::new()
                .create_new(true)
                .write(true)
                .mode(0o600)
                .open(&temporary)
                .map_err(|e| e.to_string())?;
            file.write_all(&bytes).map_err(|e| e.to_string())?;
            Self::validate(&self.path)?;
            std::fs::rename(&temporary, &self.path).map_err(|e| e.to_string())
        })();
        if result.is_err() {
            let _ = std::fs::remove_file(temporary);
        }
        result
    }
}
impl Drop for FeedbackCache {
    fn drop(&mut self) {
        let _ = self.write(None, false, Some("runtime_controller_stopped"));
    }
}
/// A continuation belongs to one authenticated runtime session. A reconnect or
/// an elapsed timeout cannot turn an unrelated disarmed state into a stop ACK.
struct PendingStanding {
    kind: EntryKind,
    runtime_session: String,
    expires_ns: u64,
}
impl PendingStanding {
    fn ready(&self, response: &Response, now: u64) -> Result<bool, String> {
        if now >= self.expires_ns {
            return Err("standing_stop_confirmation_timeout".into());
        }
        if response.runtime_session != self.runtime_session || response.read_only {
            return Err("standing_stop_session_changed".into());
        }
        if let Some(error) = &response.error {
            return Err(error.clone());
        }
        if response.state == "fault" {
            return Err("standing_stop_runtime_fault".into());
        }
        if !response.stopped || response.state != "disarmed" {
            return Ok(false);
        }
        let trial = matches!(self.kind, EntryKind::SupervisedNeutral);
        let current_trial = supervised_neutral_allowed(response.diagnostics.as_ref());
        let hoisted = hoisted_scope(response.diagnostics.as_ref())
            && matches!(self.kind, EntryKind::HoistedPreparation);
        match response.stop_confirmation_basis {
            Some(execution::StopConfirmationBasis::NoPublication) if hoisted => {}
            Some(execution::StopConfirmationBasis::NoPublication) => {
                return Err("standing_stop_no_publication_is_not_stop_confirmation".into())
            }
            Some(execution::StopConfirmationBasis::SdkPublicationCompatibility)
                if (trial && current_trial) || hoisted => {}
            Some(execution::StopConfirmationBasis::SdkPublicationCompatibility) => {
                return Err("standing_stop_compatibility_requires_trial_scope".into())
            }
            _ if trial || supervised_scope(response.diagnostics.as_ref()) => {
                return Err("standing_stop_trial_requires_compatibility_basis".into())
            }
            _ => {}
        }
        let observation = response
            .observation
            .as_ref()
            .ok_or("standing_stop_observation_missing")?;
        observation.validate()?;
        if observation.runtime_session != self.runtime_session {
            return Err("standing_stop_observation_session_changed".into());
        }
        Ok(true)
    }
}
struct Worker {
    config: Config,
    key: Vec<u8>,
    snap: Snapshot,
    client: Option<V3Client>,
    model: Model,
    compact_feedback: Option<super::compact_live::Feedback>,
    capture: Option<super::collection::Capture>,
    inference_constants: std::collections::BTreeMap<String, Vec<f32>>,
    profile: RobotProfile,
    clips: Vec<Clip>,
    preview_history: ObservationHistory,
    preview_previous: [f32; 29],
    preview_sequence: u64,
    preview_window: std::collections::VecDeque<(u64, f64)>,
    validation_inputs: Vec<Input>,
    preview_frame: usize,
    preview_observation: u64,
    history: ObservationHistory,
    episode: Option<Episode>,
    binding: Option<Binding>,
    clip_frame: usize,
    walk_hold: Option<WalkHoldState>,
    pico: Option<HumanSample>,
    pico_teleop: Option<PicoTeleop>,
    pico_receiver: Option<PicoReceiver>,
    pico_neutral: Option<HumanPose>,
    last_h1_target: Option<[f32; 22]>,
    h1_hold_reference: Option<FrozenHumanReference>,
    audit: Journal,
    feedback: Option<FeedbackCache>,
    standing_plan: Option<StandingPlan>,
    standing_task: Option<StandingTask>,
    standing_kind: Option<EntryKind>,
    standing_entry: Option<StandingEntry>,
    standing_wait_started: Option<u64>,
    pending_standing: Option<PendingStanding>,
    hoisted_limits_cache: Option<([f32; 22], [f32; 22])>,
    rpent_mapper: Option<super::rpent::RobotToHumanMapper>,
    rpent_neutral_local: Option<([[f32; 3]; 5], [[f32; 4]; 5])>,
    rpent_fallback_z: f32,
    rpent_world_z_offset: f32,
    rpent_trajectory: Option<super::rpent::ActiveFivePointTrajectory>,
    rpent_motion: Option<super::rpent::ActiveMotionHold>,
    rpent_estop_locked: bool,
    rpent_fallen: bool,
    rpent_fall_reason: Option<String>,
    primary_model_id: String,
    primary_config_id: String,
    primary_config_digest: String,
    primary_clips: Vec<String>,
    primary_artifacts: serde_json::Value,
    bfm: Option<crate::policies::bfm_zero_v18::BfmZeroV18>,
    active_adapter: ActiveAdapter,
    bfm_command: crate::policies::bfm_zero_v18::BfmZeroCommand,
    lift_guard: super::lift_guard::LiftGuard,
    pipelined_observation: Option<(edge_core::execution_wire::Observation, u64)>,
}
impl OperatorDispatch for Worker {
    fn dispatch_snapshot(&self) -> &Snapshot {
        &self.snap
    }
    fn dispatch_audit(&self) -> &Journal {
        &self.audit
    }
    fn dispatch_binding(&self) -> Option<&Binding> {
        self.binding.as_ref()
    }
    fn dispatch_execute(
        &mut self,
        c: Command,
        received_at: std::time::Instant,
    ) -> Result<(), String> {
        self.command(c, received_at)
    }
    fn dispatch_log_fault(&mut self, error: &str) {
        self.fail(error)
    }
}
fn prepare_allocated_binding(
    mut request: impl FnMut(Request) -> Result<Response, String>,
    mut proposed: Binding,
) -> Result<Binding, String> {
    // The runtime owns the counter. A client timer is not an execution identity.
    proposed.control_epoch = 1;
    let response = request(Request::PrepareNext {
        binding: proposed.clone(),
    })?;
    let allocated = response
        .prepared_binding
        .ok_or("runtime_epoch_allocation_reply_missing")?;
    allocated.validate()?;
    proposed.control_epoch = allocated.control_epoch;
    if proposed != allocated || allocated.runtime_session != response.runtime_session {
        return Err("runtime_epoch_allocation_identity_mismatch".into());
    }
    Ok(allocated)
}
fn fence_with_validated_rebind(
    mut request: impl FnMut(Request) -> Result<Response, String>,
    b: Binding,
) -> Result<Response, String> {
    let first = request(Request::Fence { binding: b.clone() });
    let result = if first
        .as_ref()
        .err()
        .is_some_and(|e| e == "fence_identity_mismatch")
    {
        // Never accept a mismatched fence as success. If the authenticated
        // runtime has fully disarmed, use normal validated Prepare then
        // require a new successful, identity-matching Fence. An active
        // owner or failed qualification still rejects this recovery.
        let observed = request(Request::Observe)?;
        if observed.state != "disarmed" || !observed.stopped {
            first
        } else {
            let binding = prepare_allocated_binding(&mut request, b)?;
            let mut response = request(Request::Fence {
                binding: binding.clone(),
            })?;
            response.prepared_binding = Some(binding);
            Ok(response)
        }
    } else {
        first
    };
    result
}
impl Worker {
    fn preview_tick(&mut self) -> Result<(), String> {
        if self.config.preview_from_validation && self.snap.runtime_read_only {
            // Validation inputs are independent of sensors, but SDK health must
            // still refresh. Otherwise an initial missing-joint report survives
            // forever after the real driver resumes. No execution RPC is used.
            if self.preview_sequence % 5 == 0 {
                self.observe()?;
            }
            return self.validation_preview_tick();
        }
        if self.snap.mode != Mode::Motion {
            return Err("human_preview_requires_live_five_point_input".into());
        }
        // This path only observes. No Prepare/Permit/Target or publication call.
        let cycle_started = monotonic_ns();
        let response = self.request(Request::Observe)?;
        let o = response
            .observation
            .ok_or("preview_robot_observation_missing")?;
        o.validate()?;
        let _ = self.update_rpent_state(&o);
        let (_, now) = self
            .client
            .as_ref()
            .ok_or("runtime_not_connected")?
            .runtime_now_bounds()?;
        if now.saturating_sub(o.observed_at_ns) >= 200_000_000 {
            return Err("preview_observation_expired".into());
        }
        if o.sequence == self.preview_observation {
            return Ok(());
        }
        self.preview_observation = o.sequence;
        if self.active_adapter == ActiveAdapter::BfmZeroV18 {
            return self.bfm_preview_tick(&o, cycle_started);
        }
        let clip = self.clips.iter().find(|c|Some(&c.name)==self.snap.selected_clip.as_ref())
            .or_else(||self.clips.first()).ok_or("preview_motion_reference_missing")?;
        self.preview_frame %= clip.frames.len();
        let dynamic_feedback=if let Some(feedback)=&mut self.compact_feedback {
            let (frames,remaining)=compact_clip_window(clip,self.preview_frame)?;
            Some(feedback.build(&format!("preview:{}:{}",clip.name,self.preview_sequence/clip.frames.len() as u64),&self.profile,&o.q,o.pelvis_quaternion,o.world_odometry.as_ref(),&frames,remaining)?)
        }else{None};
        let root=dynamic_feedback.as_ref().map(|v|v.2).unwrap_or(o.pelvis_quaternion);
        let obs=self.profile.observation(&o.q,&o.qd,o.gyro,root,self.preview_previous)?;
        let history=self.preview_history.push(o.sequence,obs)?.to_vec();
        let anchor=self.profile.anchor_quaternion(root,&o.q)?;
        let input = Input {
            history,
            motion: motion_goal(&clip.frames, self.preview_frame, anchor)?.to_vec(),
            human: vec![0.; 2160],
            heading: vec![0.; 60],
            points: [false; 24],
            frames: [false; 10],
            heading_valid: false,
        };
        self.preview_sequence = self
            .preview_sequence
            .checked_add(1)
            .ok_or("preview_sequence_exhausted")?;
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: self.config.hardware_profile.clone(),
            model_package: self.snap.model_id.clone(),
            runtime_session: o.runtime_session.clone(),
            control_epoch: monotonic_ns(),
            task_id: format!("preview:{}", clip.name),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        self.preview_frame = (self.preview_frame + 1) % clip.frames.len();
        let started = monotonic_ns();
        self.snap.begin_inference_with_options(
            &binding,
            self.preview_sequence,
            o.sequence,
            &input,
            &self.inference_constants,
            started,
            self.audit.debug().is_some(),
        )?;
        let model_started = monotonic_ns();
        if let Some(record) = &mut self.snap.latest_inference {
            record["started_at_ns"] = model_started.into();
            record["inference_started_at_ns"] = model_started.into();
            record["model_artifact"] = self.model.identity();
            record["model_role"] = "motion".into();
        }
        let action=if let Some((feedback,provenance,_))=&dynamic_feedback {
            record_compact_feedback(&mut self.snap,feedback,provenance)?;
            self.model.infer_with_ref_feedback(&input,ModelMode::Motion,feedback)?
        }else{self.model.infer(&input,ModelMode::Motion)?};
        let model_finished = monotonic_ns();
        let native: [f32; 22] = self
            .profile
            .action_to_native(&action)?
            .try_into()
            .map_err(|_| "preview_joint_count")?;
        let finished = monotonic_ns();
        self.preview_previous = action;
        self.snap.inference_ms = (model_finished - model_started) as f64 / 1e6;
        self.snap
            .record_inference_output(Some(&action), Some(&native), model_finished);
        if let Some(record) = &mut self.snap.latest_inference {
            record["preview_mode"] = true.into();
            record["published"] = false.into();
        }
        let preview_record = self.snap.take_inference_audit_record()?;
        // Sample idle preview records (1/50 frames) so continuous disarmed
        // preview cannot exhaust onboard storage and evict real flight logs.
        if self.preview_sequence == 1 || self.preview_sequence % 50 == 0 {
            self.audit.record(preview_record)?;
        }
        self.preview_window
            .push_back((cycle_started, self.snap.inference_ms));
        while self.preview_window.len() > 250 {
            self.preview_window.pop_front();
        }
        let samples = self.preview_window.len();
        let hz = if samples > 1 {
            (samples - 1) as f64 * 1e9
                / (cycle_started - self.preview_window.front().unwrap().0) as f64
        } else {
            0.
        };
        let mut times: Vec<f64> = self.preview_window.iter().map(|v| v.1).collect();
        times.sort_by(f64::total_cmp);
        self.snap.preview = serde_json::json!({"status":"running","sequence":self.preview_sequence.to_string(),"inference_ms":self.snap.inference_ms,"step_ms":(finished-cycle_started) as f64/1e6,"observed_hz":hz,"window_samples":samples,"p50_ms":times[(samples-1)/2],"p99_ms":times[(samples-1)*99/100],"max_ms":times[samples-1],"over_20ms":times.iter().filter(|v|**v>20.).count(),"published":false});
        Ok(())
    }
    fn bfm_preview_tick(
        &mut self,
        o: &edge_core::execution_wire::Observation,
        cycle_started: u64,
    ) -> Result<(), String> {
        let bfm = self.bfm.as_mut().ok_or("bfm_adapter_not_loaded")?;
        self.preview_sequence = self
            .preview_sequence
            .checked_add(1)
            .ok_or("preview_sequence_exhausted")?;
        let model_started = monotonic_ns();
        let out = bfm.step_preview(&o.q, &o.qd, o.pelvis_quaternion, o.gyro, self.bfm_command)?;
        let model_finished = monotonic_ns();
        let finished = monotonic_ns();
        self.snap.inference_ms = (model_finished - model_started) as f64 / 1e6;
        let mut raw29 = [0.0f32; 29];
        raw29[..22].copy_from_slice(&out.clipped_action);
        self.snap.latest_inference = Some(serde_json::json!({
            "schema": "embodied.policy.inference/v1",
            "kind": "policy_inference",
            "clock": "policy_monotonic_ns",
            "preview_mode": true,
            "published": false,
            "mode": out.mode,
            "status": "ok",
            "started_at_ns": model_started.to_string(),
            "completed_at_ns": model_finished.to_string(),
            "inference_ms": self.snap.inference_ms,
            "model_artifact": bfm.identity,
            "model_role": crate::policies::bfm_zero_v18::ADAPTER_NAME,
            "raw_action_29": raw29.to_vec(),
            "native_goal_22_rad": out.target_q.to_vec(),
            "trace": {
                "runtime_session": o.runtime_session,
                "inference_sequence": self.preview_sequence.to_string(),
                "observation_sequence": o.sequence.to_string(),
            }
        }));
        self.preview_window
            .push_back((cycle_started, self.snap.inference_ms));
        while self.preview_window.len() > 250 {
            self.preview_window.pop_front();
        }
        let samples = self.preview_window.len();
        let hz = if samples > 1 {
            (samples - 1) as f64 * 1e9
                / (cycle_started - self.preview_window.front().unwrap().0) as f64
        } else {
            0.
        };
        let mut times: Vec<f64> = self.preview_window.iter().map(|v| v.1).collect();
        times.sort_by(f64::total_cmp);
        self.snap.preview = serde_json::json!({
            "status": "running",
            "adapter": crate::policies::bfm_zero_v18::ADAPTER_NAME,
            "sequence": self.preview_sequence.to_string(),
            "inference_ms": self.snap.inference_ms,
            "step_ms": (finished - cycle_started) as f64 / 1e6,
            "observed_hz": hz,
            "window_samples": samples,
            "p50_ms": times[(samples - 1) / 2],
            "p99_ms": times[(samples - 1) * 99 / 100],
            "max_ms": times[samples - 1],
            "over_20ms": times.iter().filter(|v| **v > 20.).count(),
            "published": false
        });
        Ok(())
    }
    fn validation_preview_tick(&mut self) -> Result<(), String> {
        if self.snap.mode != Mode::Motion {
            return Err("validation_preview_motion_only".into());
        }
        let started = monotonic_ns();
        let input = self
            .validation_inputs
            .get(self.preview_sequence as usize % self.validation_inputs.len().max(1))
            .ok_or("validation_preview_inputs_missing")?
            .clone();
        self.preview_sequence = self
            .preview_sequence
            .checked_add(1)
            .ok_or("preview_sequence_exhausted")?;
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: self.config.hardware_profile.clone(),
            model_package: self.snap.model_id.clone(),
            runtime_session: "offline-validation-no-runtime".into(),
            control_epoch: 1,
            task_id: "preview:export-validation-replay".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        self.snap.begin_inference(
            &binding,
            self.preview_sequence,
            self.preview_sequence,
            &input,
            &self.inference_constants,
            started,
        )?;
        let model_started = monotonic_ns();
        if let Some(r) = &mut self.snap.latest_inference {
            r["started_at_ns"] = model_started.into();
            r["inference_started_at_ns"] = model_started.into();
            r["input_source"] = "export_validation_replay".into();
            r["model_artifact"] = self.model.identity();
        }
        let action = self.model.infer(&input, ModelMode::Motion)?;
        let finished = monotonic_ns();
        let native: [f32; 22] = self
            .profile
            .action_to_native(&action)?
            .try_into()
            .map_err(|_| "preview_joint_count")?;
        self.snap
            .record_inference_output(Some(&action), Some(&native), finished);
        if let Some(r) = &mut self.snap.latest_inference {
            r["preview_mode"] = true.into();
            r["published"] = false.into();
        }
        let preview_record = self.snap.take_inference_audit_record()?;
        // Sample idle preview records (1/50 frames) so continuous disarmed
        // preview cannot exhaust onboard storage and evict real flight logs.
        if self.preview_sequence == 1 || self.preview_sequence % 50 == 0 {
            self.audit.record(preview_record)?;
        }
        self.preview_window
            .push_back((started, self.snap.inference_ms));
        while self.preview_window.len() > 250 {
            self.preview_window.pop_front();
        }
        let n = self.preview_window.len();
        let hz = if n > 1 {
            (n - 1) as f64 * 1e9 / (started - self.preview_window.front().unwrap().0) as f64
        } else {
            0.
        };
        let mut times: Vec<f64> = self.preview_window.iter().map(|v| v.1).collect();
        times.sort_by(f64::total_cmp);
        self.snap.preview = serde_json::json!({"status":"running","input_source":"export_validation_replay","sequence":self.preview_sequence.to_string(),"inference_ms":self.snap.inference_ms,"step_ms":(finished-started) as f64/1e6,"observed_hz":hz,"window_samples":n,"p50_ms":times[(n-1)/2],"p99_ms":times[(n-1)*99/100],"max_ms":times[n-1],"over_20ms":times.iter().filter(|v|**v>20.).count(),"published":false});
        Ok(())
    }
    fn validate_startup_binding(&mut self) -> Result<(), String> {
        self.snap.startup_validated = false;
        if self.config.hardware_profile == "q1-operational-sdk-historical-v1" {
            // Service startup does not prepare a robot task. Every explicit
            // command still passes the normal binding/data/target guards.
            let response = self.client.as_mut().ok_or("runtime_disconnected")?.request(Request::Observe)?;
            self.record_runtime_response(&response)?;
            self.snap.startup_validated = true;
            return Ok(());
        }
        let observed = self.request(Request::Observe)?;
        if observed.state != "disarmed" || !observed.stopped {
            return Err("startup_runtime_not_disarmed".into());
        }
        let task = if self.standing_plan.is_some() {
            "standing_neutral".to_owned()
        } else {
            self.clips
                .first()
                .ok_or("startup_task_missing")?
                .name
                .clone()
        };
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: self.config.hardware_profile.clone(),
            model_package: self.snap.model_id.clone(),
            runtime_session: observed.runtime_session,
            control_epoch: monotonic_ns(),
            task_id: task,
            task_generation: self.snap.generation,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        let binding = prepare_allocated_binding(|r| self.request(r), binding)?;
        let stopped = fence_with_validated_rebind(|request| self.request(request), binding)?;
        if !stopped.stopped || stopped.state != "disarmed" {
            return Err("startup_fence_not_confirmed".into());
        }
        self.audit.record_critical(serde_json::json!({"kind":"startup_binding_validated","at_ns":monotonic_ns().to_string(),"model_id":self.snap.model_id,"targets_sent":0}))?;
        self.snap.startup_validated = true;
        Ok(())
    }
    fn record_runtime_response(&mut self, response: &Response) -> Result<(), String> {
        if let Some(event) = runtime_connection_audit_record(&self.snap, response, monotonic_ns()) {
            self.audit
                .record(event)
                .map_err(|e| format!("runtime_connection_audit_failed:{e}"))?;
        }
        let previous_session = self
            .snap
            .runtime_diagnostics
            .as_ref()
            .and_then(|d| d["execution_identity"]["runtime_session"].as_str())
            .map(str::to_owned);
        self.snap.record_runtime_response(response);
        let current_session = self
            .snap
            .runtime_diagnostics
            .as_ref()
            .and_then(|d| d["execution_identity"]["runtime_session"].as_str());
        if current_session != previous_session.as_deref() {
            self.hoisted_limits_cache = None;
        }
        if self.hoisted_limits_cache.is_none() {
            if let Some(scope) = self
                .snap
                .runtime_diagnostics
                .as_ref()
                .and_then(|d| d.get("execution_scope"))
            {
                if let (Ok(lower), Ok(upper)) = (
                    serde_json::from_value::<[f32; 22]>(scope["lower"].clone()),
                    serde_json::from_value::<[f32; 22]>(scope["upper"].clone()),
                ) {
                    if (0..22).all(|i| {
                        lower[i].is_finite() && upper[i].is_finite() && lower[i] < upper[i]
                    }) {
                        self.hoisted_limits_cache = Some((lower, upper));
                    }
                }
            }
        }
        if let Some(cache) = &self.feedback {
            let diagnostics = response.diagnostics.as_ref().filter(|_| response.read_only);
            if let Err(error) = cache.write(diagnostics, diagnostics.is_some(), None) {
                eprintln!("blinkmorph runtime feedback cache: {error}");
            }
        }
        Ok(())
    }
    fn disconnect_feedback(&self, error: &str) {
        if let Some(cache) = &self.feedback {
            if let Err(error) = cache.write(None, false, Some(error)) {
                eprintln!("blinkmorph runtime feedback disconnect: {error}");
            }
        }
    }
    fn request(&mut self, r: Request) -> Result<Response, String> {
        if self.snap.runtime_read_only && !matches!(&r, Request::Observe) {
            return Err("runtime_read_only".into());
        }
        let client = self.client.as_mut().ok_or("runtime_not_connected")?;
        let result = client.request(r);
        let r = match result {
            Ok(response) => response,
            Err(error) => {
                self.pending_standing = None;
                self.snap.connected = false;
                self.client = None;
                self.disconnect_feedback(&error);
                return Err(error);
            }
        };
        self.record_runtime_response(&r)?;
        if let Some(e) = &r.error {
            return Err(e.clone());
        }
        Ok(r)
    }
    fn observe(&mut self) -> Result<(), String> {
        let r = self.request(Request::Observe)?;
        if let Some(o) = r.observation.as_ref() {
            if o.validate().is_ok() {
                let _ = self.update_rpent_state(o);
            }
        }
        if r.observation
            .as_ref()
            .is_some_and(|o| self.config.environment == "mock" && o.source != SourceKind::Synthetic)
        {
            return Err("mock_service_refuses_native_runtime".into());
        }
        if ["stopping", "fault"].contains(&r.state.as_str()) && self.snap.phase == "running" {
            return Err(format!("runtime_{}", r.state));
        }
        if self.snap.phase == "stopping" && r.stopped {
            self.snap.phase = "disarmed".into();
            self.binding = None;
        }
        if let Some(pending) = &self.pending_standing {
            if pending.ready(&r, monotonic_ns())? {
                let pending = self.pending_standing.take().unwrap();
                self.prepare_standing(pending.kind)?;
            }
        }
        Ok(())
    }
    fn stop(&mut self) -> Result<Option<Response>, String> {
        self.clear_pico_teleop();
        let _=self.audit.record_critical(serde_json::json!({"kind":"stop_requested","at_ns":monotonic_ns().to_string(),"binding":self.binding,"generation":self.snap.generation}));
        if let Some(e) = &mut self.episode {
            e.retire()
        }
        self.episode = None;
        self.history.reset();
        self.pending_standing = None;
        self.standing_task = None;
        self.standing_kind = None;
        self.standing_entry = None;
        self.walk_hold = None;
        self.standing_wait_started = None;
        self.hoisted_limits_cache = None;
        self.lift_guard.reset();
        self.snap.lift_guard = Some(self.lift_guard.diagnostics());
        self.pipelined_observation = None;
        self.snap.standing = StandingStatus {
            available: self.standing_plan.is_some(),
            stage: "idle".into(),
            ..StandingStatus::default()
        };
        // Retire the local task before any blocking transport call. An RPC error
        // must never leave the worker labelled running with its old generation.
        self.snap.generation = self
            .snap
            .generation
            .checked_add(1)
            .ok_or("control_generation_overflow")?;
        self.snap.phase = if self.binding.is_some() {
            "stopping"
        } else {
            "disarmed"
        }
        .into();
        if let Some(b) = self.binding.clone() {
            let result = fence_with_validated_rebind(|request| self.request(request), b);
            let r = match result {
                Ok(response) => response,
                Err(error) => {
                    self.snap.phase = "disarmed".into();
                    self.binding = None;
                    self.end_collection(serde_json::json!({"stop_error":error}));
                    return Err(error);
                }
            };
            if let Some(binding) = &r.prepared_binding {
                self.binding = Some(binding.clone());
            }
            self.snap.phase = if r.stopped { "disarmed" } else { "stopping" }.into();
            if r.stopped {
                self.binding = None;
            }
            if let Some(debug) = self.audit.debug() {
                let row = serde_json::json!({"event":"policy_stop_result","trace_id":self.snap.debug_trace,
                    "stopped":r.stopped,"confirmation_basis":r.stop_confirmation_basis,"error":r.error});
                debug.record(move || std::sync::Arc::new(row));
            }
            self.end_collection(serde_json::json!({"runtime_stop":r}));
            return Ok(Some(r));
        } else {
            self.snap.phase = "disarmed".into()
        }
        self.end_collection(serde_json::json!({"runtime_stop":null}));
        Ok(None)
    }
    fn end_collection(&mut self, result: serde_json::Value) {
        if let Some(capture) = &mut self.capture {
            capture.stop(serde_json::json!({"binding":self.binding,"last_inference_trace":self.snap.latest_inference.as_ref().and_then(|r|r.get("trace")),"published":self.snap.published,"reason":self.snap.reason,"stop_result":result}));
        }
    }
    fn fresh_standing_observation(
        &mut self,
    ) -> Result<edge_core::execution_wire::Observation, String> {
        let response = self.request(Request::Observe)?;
        let observation = response
            .observation
            .as_ref()
            .ok_or("standing_requires_valid_robot_observation")?;
        observation.validate()?;
        let client = self.client.as_ref().ok_or("runtime_not_connected")?;
        let (_, newest_now) = client.runtime_now_bounds()?;
        if observation.runtime_session != client.runtime_session
            || observation.observed_at_ns > newest_now
            || newest_now.saturating_sub(observation.observed_at_ns) >= 80_000_000
            || (self.config.environment == "hardware" && observation.source != SourceKind::Native)
            || (self.config.environment == "mock" && observation.source != SourceKind::Synthetic)
        {
            return Err("standing_requires_fresh_native_observation".into());
        }
        Ok(observation.clone())
    }
    fn enter_standing(
        &self,
        observation: &edge_core::execution_wire::Observation,
        kind: EntryKind,
    ) -> Result<StandingTask, String> {
        let plan = self
            .standing_plan
            .as_ref()
            .ok_or("model_has_no_supported_standing_plan")?;
        if supported_hoisted_entry(
            self.snap.runtime_diagnostics.as_ref(),
            &self.config.hardware_profile,
        ) {
            plan.enter_hoisted(&self.profile, observation, kind)
        } else {
            plan.enter(&self.profile, observation, kind)
        }
    }
    fn prepare_standing(&mut self, kind: EntryKind) -> Result<(), String> {
        let observation = self.fresh_standing_observation()?;
        let kind = self.snap.standing_entry(kind)?;
        let task = self.enter_standing(&observation, kind)?;
        self.bind_standing(kind, Some(task))
    }
    fn validate_compact_odometry(&mut self) -> Result<(), String> {
        if self.compact_feedback.is_none() {
            return Ok(());
        }
        let response = self.request(Request::Observe)?;
        let obs = response
            .observation
            .ok_or("mimic_world_odometry_waiting_for_state")?;
        if let Some(feedback) = &self.compact_feedback {
            feedback.validate_odometry(obs.world_odometry.as_ref())?;
        }
        Ok(())
    }
    fn bind_bfm(&mut self, task_id: &str) -> Result<(), String> {
        let client = self.client.as_ref().ok_or("runtime_not_connected")?;
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: self.config.hardware_profile.clone(),
            model_package: self.primary_model_id.clone(),
            runtime_session: client.runtime_session.clone(),
            control_epoch: monotonic_ns(),
            task_id: task_id.into(),
            task_generation: self
                .snap
                .generation
                .checked_add(1)
                .ok_or("control_generation_overflow")?,
            model_generation: self.snap.generation,
            mode: Mode::Motion,
            source: None,
        };
        let binding = prepare_allocated_binding(|r| self.request(r), binding)?;
        self.binding = Some(binding);
        if let Some(bfm) = &mut self.bfm {
            bfm.reset_live();
        }
        self.standing_task = None;
        self.standing_kind = None;
        self.standing_entry = None;
        self.snap.debug_trace = None;
        self.snap.mode = Mode::Motion;
        self.snap.phase = "ready".into();
        self.snap.reason.clear();
        self.episode = None;
        self.clip_frame = 0;
        Ok(())
    }
    #[allow(clippy::too_many_arguments)]
    fn bfm_running_tick(
        &mut self,
        b: Binding,
        o: &edge_core::execution_wire::Observation,
        ticket: super::schedule::Ticket,
        begin: u64,
        permit_returned_at: u64,
        hoisted: bool,
        max_target_age: u64,
        max_operator_lease: u64,
        source_deadline: Option<u64>,
    ) -> Result<(), String> {
        let inference_at = monotonic_ns();
        let out = {
            let bfm = self.bfm.as_mut().ok_or("bfm_adapter_not_loaded")?;
            bfm.step_live(&o.q, &o.qd, o.pelvis_quaternion, o.gyro, self.bfm_command)?
        };
        let inference_finished = monotonic_ns();
        self.snap.inference_ms = (inference_finished - inference_at) as f64 / 1e6;
        if out.dance2_finished {
            self.bfm_command =
                crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { ema_alpha: 0.20 };
            self.snap.selected_clip = Some("bfm_stand".into());
            self.snap.standing = StandingStatus {
                available: true,
                stage: "holding".into(),
                ..StandingStatus::default()
            };
        }
        let mut applied_native = out.target_q;
        if hoisted {
            let (lower, upper) = if let Some(cached) = self.hoisted_limits_cache {
                cached
            } else {
                let scope = &self
                    .snap
                    .runtime_diagnostics
                    .as_ref()
                    .ok_or("runtime_scope_missing")?["execution_scope"];
                let lower: [f32; 22] = serde_json::from_value(scope["lower"].clone())
                    .map_err(|_| "sdk_limits_missing")?;
                let upper: [f32; 22] = serde_json::from_value(scope["upper"].clone())
                    .map_err(|_| "sdk_limits_missing")?;
                self.hoisted_limits_cache = Some((lower, upper));
                (lower, upper)
            };
            for i in 0..22 {
                applied_native[i] = applied_native[i].clamp(lower[i], upper[i]);
            }
        }
        let mut action29 = [0.0f32; 29];
        action29[..22].copy_from_slice(&out.clipped_action);
        let bfm_identity = self
            .bfm
            .as_ref()
            .map(|b| b.identity.clone())
            .unwrap_or(serde_json::Value::Null);
        self.snap.latest_inference = Some(serde_json::json!({
            "schema": "embodied.policy.inference/v1",
            "kind": "policy_inference",
            "clock": "policy_monotonic_ns",
            "binding": serde_json::to_value(&b).map_err(|e| e.to_string())?,
            "preview_mode": false,
            "mode": out.mode,
            "status": "ok",
            "started_at_ns": inference_at,
            "completed_at_ns": inference_finished,
            "inference_ms": self.snap.inference_ms,
            "model_artifact": bfm_identity,
            "model_role": crate::policies::bfm_zero_v18::ADAPTER_NAME,
            "raw_action_29": action29.to_vec(),
            "native_goal_22_rad": applied_native.to_vec(),
            "command_conversion": {
                "basis": "bfm_zero_v18_direct_target",
                "raw_policy_output_applied": true,
                "application_stage": "prepared_command"
            },
            "trace": {
                "runtime_session": b.runtime_session,
                "control_epoch": b.control_epoch,
                "task_id": b.task_id,
                "task_generation": b.task_generation,
                "model_generation": b.model_generation,
                "target_sequence": ticket.sequence,
                "inference_sequence": ticket.sequence,
                "observation_sequence": o.sequence,
            }
        }));
        let (now_rt, _) = self.client.as_ref().unwrap().runtime_now_bounds()?;
        let generated = now_rt.max(o.observed_at_ns);
        let operator_expires = generated.saturating_add(max_operator_lease);
        let t = Target {
            version: execution::VERSION,
            binding: b,
            sequence: ticket.sequence,
            observation_sequence: o.sequence,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: generated,
                target_expires_ns: generated.saturating_add(max_target_age),
                observation_expires_ns: operator_expires,
                operator_expires_ns: operator_expires,
                source_expires_ns: source_deadline,
            },
            native_target: applied_native,
            policy_action: action29,
            moving: true,
        };
        let reply = self.request(Request::Target { target: t.clone() })?;
        let receipt = reply.receipt.ok_or("published_receipt_missing")?;
        self.snap
            .record_publication_receipt(&receipt, monotonic_ns())?;
        let cycle_finished = monotonic_ns();
        let _ = self.audit.record(serde_json::json!({
            "kind": "sdk_publication",
            "adapter": crate::policies::bfm_zero_v18::ADAPTER_NAME,
            "bfm_mode": out.mode,
            "at_ns": cycle_finished.to_string(),
            "cycle_elapsed_ms": cycle_finished.saturating_sub(begin) as f64 / 1e6,
            "permit_ms": permit_returned_at.saturating_sub(begin) as f64 / 1e6,
            "inference_ms": self.snap.inference_ms,
            "raw_action": out.clipped_action.to_vec(),
            "requested_native": t.native_target.to_vec(),
            "receipt": receipt,
        }));
        let missing_none = [false; 29];
        self.episode.as_mut().unwrap().finish(
            &ticket,
            &t,
            &receipt,
            monotonic_ns(),
            &missing_none,
            None,
        )?;
        self.snap.published += 1;
        Ok(())
    }
    fn bind_standing(&mut self, kind: EntryKind, task: Option<StandingTask>) -> Result<(), String> {
        self.validate_compact_odometry()?;
        let client = self.client.as_ref().ok_or("runtime_not_connected")?;
        let task_id = kind.task_id();
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: self.config.hardware_profile.clone(),
            model_package: self.snap.model_id.clone(),
            runtime_session: client.runtime_session.clone(),
            control_epoch: monotonic_ns(),
            task_id: task_id.into(),
            task_generation: self
                .snap
                .generation
                .checked_add(1)
                .ok_or("control_generation_overflow")?,
            model_generation: self.snap.generation,
            mode: Mode::Motion,
            source: None,
        };
        let binding = prepare_allocated_binding(|r| self.request(r), binding)?;
        self.binding = Some(binding);
        self.snap.debug_trace = None;
        self.snap.standing = task.as_ref().map(StandingTask::status).unwrap_or_else(|| StandingStatus {
            available: true,
            stage: "awaiting_pose".into(),
            ..StandingStatus::default()
        });
        self.standing_task = task;
        self.standing_kind = Some(kind);
        self.standing_entry = None;
        self.snap.selected_clip = Some(task_id.into());
        self.snap.mode = Mode::Motion;
        self.snap.phase = "ready".into();
        self.snap.generation = self
            .snap
            .generation
            .checked_add(1)
            .ok_or("control_generation_overflow")?;
        self.snap.reason = "standing_prepared_ready".into();
        self.history.reset();
        self.episode = None;
        self.clip_frame = 0;
        Ok(())
    }
    fn transition_to_standing(
        &mut self,
        kind: EntryKind,
        observation: &edge_core::execution_wire::Observation,
    ) -> Result<(), String> {
        let task = self.enter_standing(observation, kind)?;
        let task_id = kind.task_id();
        self.transition_reference(task_id, Mode::Motion, None)?;
        if self.snap.mode == Mode::HumanH1 {
            self.end_collection(serde_json::json!({"returned_to_standing":true}));
            self.pico = None;
        }
        self.clear_pico_teleop();
        self.snap.mode = Mode::Motion;
        self.snap.selected_clip = Some(task_id.into());
        self.snap.standing = task.status();
        self.standing_task = Some(task);
        self.standing_kind = Some(kind);
        // Never inject an open-loop StandingEntry blend while transitioning from
        // an already-running closed-loop episode (e.g. dance -> standing_neutral):
        // attenuating live policy balance output for 25 frames causes immediate falls.
        self.standing_entry = None;
        self.clip_frame = 0;
        self.walk_hold = None;
        Ok(())
    }
    fn request_standing(&mut self, kind: EntryKind) -> Result<(), String> {
        let kind = self.snap.standing_entry(kind)?;
        if self.snap.phase == "ready"
            && matches!(kind, EntryKind::HalfSquat)
            && matches!(self.standing_kind, Some(EntryKind::HalfSquat))
            && self.standing_task.is_none()
        {
            let observation = self.fresh_standing_observation()?;
            let task = self.enter_standing(&observation, kind)?;
            self.snap.standing = task.status();
            self.standing_task = Some(task);
            return Ok(());
        }
        let can_return_from_human = self.snap.mode == Mode::HumanH1
            && matches!(kind, EntryKind::Neutral)
            && self.human_h1_transition_configured();
        if self.snap.phase == "running" && (self.snap.mode == Mode::Motion || can_return_from_human) {
            if self.standing_task.is_some() && matches!(kind, EntryKind::HalfSquat) {
                return Ok(());
            }
            let observation = self.fresh_standing_observation()?;
            return self.transition_to_standing(kind, &observation);
        }
        if let Some(pending) = &mut self.pending_standing {
            if matches!(kind, EntryKind::Neutral | EntryKind::SupervisedNeutral) {
                pending.kind = EntryKind::Neutral;
            }
            return Ok(());
        }
        if self.standing_task.is_some()
            && (matches!(kind, EntryKind::HalfSquat)
                || matches!(
                    self.standing_kind,
                    Some(EntryKind::Neutral | EntryKind::SupervisedNeutral)
                ))
        {
            // Repeated requests do not restart or extend a finite transition.
            return Ok(());
        }
        if self.standing_plan.is_none() {
            return Err("model_has_no_supported_standing_plan".into());
        }
        let session = self
            .client
            .as_ref()
            .ok_or("runtime_not_connected")?
            .runtime_session
            .clone();
        let stopped_response = self.stop()?;
        let pending = PendingStanding {
            kind,
            runtime_session: session,
            expires_ns: monotonic_ns().saturating_add(5_000_000_000),
        };
        // Even an immediate Fence ACK must establish the same stop basis
        // as a deferred continuation before a new task can be prepared.
        let confirmed = if let Some(response) = &stopped_response {
            pending.ready(response, monotonic_ns())?
        } else {
            true
        };
        if !confirmed || self.snap.phase == "stopping" {
            self.snap.phase = "stopping".into();
            self.pending_standing = Some(pending);
            self.snap.standing = StandingStatus {
                available: true,
                stage: if matches!(kind, EntryKind::SupervisedNeutral) {
                    "waiting_for_compatibility_stop"
                } else {
                    "waiting_for_measured_stop"
                }
                .into(),
                ..StandingStatus::default()
            };
        } else {
            self.prepare_standing(kind)?;
        }
        Ok(())
    }
    fn transition_task(&mut self, task_id: &str) -> Result<(), String> {
        let binding = self.binding.as_ref().ok_or("task_binding_missing")?;
        self.transition_reference(task_id, binding.mode, binding.source.clone())
    }
    fn human_h1_transition_configured(&self) -> bool {
        self.snap.runtime_diagnostics.as_ref()
            .is_some_and(|d| d["human_h1_transition_configured"] == true)
    }
    fn transition_reference(
        &mut self,
        task_id: &str,
        mode: Mode,
        source: Option<SourceBinding>,
    ) -> Result<(), String> {
        if self
            .snap
            .runtime_diagnostics
            .as_ref()
            .and_then(|d| d.get("task_transition_supported"))
            .and_then(|v| v.as_bool())
            != Some(true)
        {
            return Err("runtime_task_transition_unavailable_upgrade_sdk".into());
        }
        let old = self.binding.clone().ok_or("task_binding_missing")?;
        let mut next = old.clone();
        next.task_id = task_id.into();
        next.mode = mode;
        next.source = source;
        next.task_generation = next
            .task_generation
            .checked_add(1)
            .ok_or("task_generation_overflow")?;
        let response = self.request(Request::Transition {
            binding: old.clone(),
            next_binding: next.clone(),
        })?;
        if response.prepared_binding.as_ref() != Some(&next) {
            return Err("task_transition_receipt_mismatch".into());
        }
        self.binding = Some(next.clone());
        self.pipelined_observation = None;
        if let Err(error) = self.audit.record_critical(serde_json::json!({"kind":"reference_transition","at_ns":monotonic_ns(),"from":old,"to":next,"history_reset":false,"sdk_stop_requested":false})) {
            self.fail(&error);
            return Err(error);
        }
        if !matches!(next.task_id.as_str(), "standing_neutral" | "standing_half_squat") {
            self.snap.debug_trace = Some(edge_core::debug_log::trace_id(
                &next.runtime_session, next.control_epoch, next.task_generation));
        }
        self.snap.reason.clear();
        Ok(())
    }
    fn refresh_pico_source(&mut self) -> Result<(), String> {
        let Some(sample) = self.pico_receiver.as_ref()
            .and_then(|receiver| receiver.latest.lock().unwrap().clone()) else { return Ok(()); };
        if !sample.is_fresh() || !(sample.authorized || sample.released) { return Ok(()); }
        self.bind_pico_source(&sample.binding)
    }
    fn bind_pico_source(&mut self, source: &SourceBinding) -> Result<(), String> {
        let Some(value) = self.snap.runtime_diagnostics.as_ref()
            .and_then(|d| d.get("human_h1_source")).filter(|v| !v.is_null()) else { return Ok(()); };
        let mut value = value.clone();
        if let Some(epoch) = value["calibration_epoch"].as_str() {
            value["calibration_epoch"] = epoch.parse::<u64>().map_err(|e|e.to_string())?.into();
        }
        let previous: SourceBinding = serde_json::from_value(value).map_err(|e| e.to_string())?;
        if &previous == source { return Ok(()); }
        if !previous.accepts_reconnection(source) {
            return Err("human_h1_reconnect_identity_mismatch".into());
        }
        self.request(Request::RefreshHumanSource { source: source.clone() })?;
        Ok(())
    }
    fn hold_pico_target(&mut self) -> Result<(), String> {
        self.last_h1_target.ok_or("human_hold_requires_sdk_publication")?;
        let sample = self.pico.as_ref().ok_or("human_hold_reference_missing")?;
        let stream = self.pico_teleop.as_ref().ok_or("pico_teleop_missing")?;
        let held = FrozenHumanReference {
            pose: stream.neutral.as_ref().map(|n| n.apply(&sample.pose())).transpose()?
                .unwrap_or_else(|| sample.pose()),
            heading_offset: stream.heading_offset.unwrap_or([1.,0.,0.,0.]),
        };
        let task = execution::HUMAN_H1_HOLD_TASK;
        self.transition_reference(task, Mode::Motion, None)?;
        self.snap.mode = Mode::Motion;
        self.snap.selected_clip = Some(task.into());
        self.snap.pico_trigger_state = Some(PicoTriggerState::Holding);
        self.h1_hold_reference = Some(held);
        self.pico = None;
        if let Some(stream) = &mut self.pico_teleop {
            stream.entry = None;
            stream.h10_buffer.clear();
        }
        Ok(())
    }
    fn start_standing_teleop(&mut self) -> Result<(), String> {
        if self.snap.mode != Mode::Motion
            || self.standing_task.is_none()
            || !matches!(self.snap.standing.stage.as_str(), "holding" | "holding_neutral_observed")
        {
            return Err("pico_teleop_requires_standing_hold".into());
        }
        if !self.human_h1_transition_configured() {
            return Err("q1_human_h1_transition_not_configured".into());
        }
        if self.pico_teleop.is_some() {
            return Ok(());
        }
        let observation = self.fresh_standing_observation()?;
        if !super::standing::standing_envelope(&self.profile, &observation) {
            return Err("pico_teleop_requires_upright_standing".into());
        }
        let sample = self.pico_receiver.as_ref()
            .and_then(|receiver| receiver.latest.lock().unwrap().clone())
            .ok_or("pico_input_not_valid")?;
        if sample.binding.kind != SourceKind::Native || !sample.is_fresh()
            || !(sample.authorized || sample.released)
        {
            return Err("native_five_point_and_focused_trigger_required".into());
        }
        self.refresh_pico_source()?;
        let receiver = self.pico_receiver.as_ref().ok_or("pico_receiver_not_configured")?;
        self.pico_teleop = Some(PicoTeleop::start(receiver.latest.clone(), sample, self.pico_neutral.clone())?);
        self.snap.pico_trigger_state = Some(PicoTriggerState::AwaitingTrigger);
        Ok(())
    }
    fn clear_pico_teleop(&mut self) {
        self.pico_teleop = None;
        self.snap.pico_trigger_state = None;
        self.last_h1_target = None;
        self.h1_hold_reference = None;
    }
    fn update_pico_trigger(&mut self) -> Result<Option<HumanSample>, String> {
        let Some(stream) = &mut self.pico_teleop else {
            return Ok(None);
        };
        let sample = stream.latest.lock().unwrap().clone().filter(|sample| {
            (sample.binding == stream.source || stream.source.accepts_reconnection(&sample.binding))
                && sample.is_fresh() && (sample.authorized || sample.released)
        });
        let Some(sample) = sample else {
            stream.wait_for_release = true;
            if self.snap.mode == Mode::HumanH1 { self.hold_pico_target()?; }
            return Ok(None);
        };
        if sample.binding != stream.source {
            // The new callback counter and world yaw belong to a new stream.
            // Do not interpret its first pressed trigger as a continuation.
            if self.snap.mode == Mode::HumanH1 { self.hold_pico_target()?; }
            self.refresh_pico_source()?;
            let stream = self.pico_teleop.as_mut().ok_or("pico_teleop_missing")?;
            stream.source = sample.binding.clone();
            stream.observed_through = sample.sequence;
            stream.wait_for_release = !sample.released;
            stream.neutral = stream.neutral.as_ref().map(|n| n.rebase(sample.pose())).transpose()?;
            stream.heading_offset = None;
            stream.entry = None;
            self.pico = None;
            return Ok(None);
        }
        let release = sample.release_sequence().filter(|seq| *seq > stream.observed_through);
        stream.observed_through = stream.observed_through.max(sample.sequence);
        if sample.released || release.is_some() {
            stream.wait_for_release = false;
            if self.snap.mode == Mode::HumanH1 {
                let release_sequence = release.ok_or("pico_release_sample_not_new")?;
                if self.pico.as_ref().is_none_or(|last| release_sequence <= last.sequence) {
                    return Err("pico_release_sample_not_new".into());
                }
                self.hold_pico_target()?;
            }
            return Ok(None);
        }
        if self.snap.mode == Mode::Motion && !stream.wait_for_release {
            // Bind the exact chosen sample, not a newer concurrently polled one.
            self.bind_pico_source(&sample.binding)?;
            let origin = self.episode.as_ref().and_then(Episode::last_published_native)
                .ok_or("pico_handoff_requires_sdk_publication")?;
            self.transition_reference("human_h1", Mode::HumanH1, Some(sample.binding.clone()))?;
            self.pico_teleop.as_mut().ok_or("pico_teleop_missing")?.entry = Some(H1Entry::new(origin));
            self.pico = None;
            self.h1_hold_reference = None;
            self.last_h1_target = None;
            self.snap.mode = Mode::HumanH1;
            self.snap.selected_clip = Some("human_h1".into());
            self.snap.pico_trigger_state = Some(PicoTriggerState::Following);
            self.snap.standing = StandingStatus {
                available: self.standing_plan.is_some(),
                stage: "idle".into(),
                ..StandingStatus::default()
            };
            self.standing_task = None;
            self.standing_kind = None;
            self.clip_frame = 0;
        }
        Ok(Some(sample))
    }
    fn fail(&mut self, error: &str) {
        eprintln!("blinkmorph policy episode stopped (recoverable): {error}");
        self.snap.record_inference_error(error, monotonic_ns());
        if let Some(record) = &self.snap.latest_inference {
            let _ = self.audit.record(record.clone());
        }
        let binding = self.binding.clone();
        let stop_res = self.stop();
        self.binding = None;
        self.episode = None;
        self.snap.phase = "disarmed".into();
        self.snap.reason = error.into();
        self.snap.standing.reason = Some(error.into());
        let _ = self.audit.record_critical(serde_json::json!({"kind":"episode_recoverable_stop","at_ns":monotonic_ns().to_string(),"reason":error,"binding":binding,"trace_id":self.snap.debug_trace}));
        self.snap.generation = self.snap.generation.saturating_add(1);
        if stop_res.is_err()
            || error.contains("runtime_not_connected")
            || error.contains("connection")
            || error.contains("broken pipe")
            || error.contains("eof")
            || error.contains("timed out")
        {
            self.snap.startup_validated = false;
            self.client = None;
            self.snap.connected = false;
            self.disconnect_feedback(error);
        }
    }
    fn command(&mut self, c: Command, _received_at: std::time::Instant) -> Result<(), String> {
        self.snap.execution_allowed(&c)?;
        if self.active_adapter == ActiveAdapter::MorphMimic
            && matches!(&c, Command::Prepare { .. } | Command::Start)
        {
            self.validate_compact_odometry()?;
        }
        let generation_before = self.snap.generation;
        match c {
            Command::SelectModel(model_id) => {
                if ["running", "stopping"].contains(&self.snap.phase.as_str()) {
                    return Err("stop_before_switching_model".into());
                }
                if self.snap.phase == "ready" || self.binding.is_some() {
                    self.stop()?;
                }
                if model_id == self.primary_model_id {
                    self.active_adapter = ActiveAdapter::MorphMimic;
                    self.snap.active_adapter = "morphmimic".into();
                    self.snap.model_id = self.primary_model_id.clone();
                    self.snap.config_id = self.primary_config_id.clone();
                    self.snap.config_digest = self.primary_config_digest.clone();
                    self.snap.clips = self.primary_clips.clone();
                    self.snap.selected_clip = None;
                    self.snap.mode = Mode::Motion;
                    self.snap.model_artifacts = self.primary_artifacts.clone();
                    self.snap.standing = StandingStatus {
                        available: self.standing_plan.is_some(),
                        stage: "idle".into(),
                        ..StandingStatus::default()
                    };
                } else if let Some(bfm) = self.bfm.as_mut().filter(|b| b.model_id == model_id) {
                    bfm.reset_live();
                    bfm.reset_preview();
                    self.active_adapter = ActiveAdapter::BfmZeroV18;
                    self.bfm_command =
                        crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { ema_alpha: 0.25 };
                    self.snap.active_adapter = crate::policies::bfm_zero_v18::ADAPTER_NAME.into();
                    self.snap.model_id = bfm.model_id.clone();
                    self.snap.config_id = format!("bfm-v18-{}", &bfm.config_digest[..12]);
                    self.snap.config_digest = bfm.config_digest.clone();
                    self.snap.clips = crate::policies::bfm_zero_v18::BFM_CLIPS
                        .iter()
                        .map(|s| (*s).to_string())
                        .collect();
                    self.snap.selected_clip = Some("bfm_stand".into());
                    self.snap.mode = Mode::Motion;
                    self.snap.model_artifacts = bfm.identity.clone();
                    self.snap.standing = StandingStatus {
                        available: true,
                        stage: "idle".into(),
                        ..StandingStatus::default()
                    };
                } else {
                    return Err(format!("unknown_model_id:{model_id}"));
                }
                self.history.reset();
                self.preview_history.reset();
                self.preview_previous = [0.; 29];
                self.preview_window.clear();
                self.preview_observation = 0;
                self.snap.preview = serde_json::json!({"status":"waiting"});
                self.snap.latest_inference = None;
                self.snap.reason.clear();
            }
            Command::SetVelocity { vx_mm_s, wz_mrad_s } => {
                if self.active_adapter != ActiveAdapter::BfmZeroV18 {
                    return Err("set_velocity_requires_bfm_adapter".into());
                }
                if vx_mm_s == 0 && wz_mrad_s == 0 {
                    self.bfm_command =
                        crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { ema_alpha: 0.20 };
                    self.snap.selected_clip = Some("bfm_stand".into());
                    if self.snap.phase == "running" {
                        self.snap.standing.stage = "holding".into();
                    }
                } else {
                    let vx = (vx_mm_s as f32 / 1000.0).clamp(0.0, 0.50);
                    let wz = (wz_mrad_s as f32 / 1000.0).clamp(-0.45, 0.45);
                    self.bfm_command =
                        crate::policies::bfm_zero_v18::BfmZeroCommand::Walk { vx, wz };
                    self.snap.selected_clip = Some(format!("bfm_walk({vx:.2},{wz:+.2})"));
                    if self.snap.phase == "running" {
                        self.snap.standing.stage = "idle".into();
                    }
                }
            }
            Command::Preview => return Err("preview_task_not_supported_by_provider".into()),
            Command::StartCollection { task_name } => {
                if self.snap.phase != "ready" || self.snap.mode != Mode::HumanH1 {
                    return Err("prepare_human_h1_before_collection".into());
                }
                if self.capture.as_ref().is_some_and(|c| {
                    !["complete", "failed"].contains(&c.snapshot()["status"].as_str().unwrap_or(""))
                }) {
                    return Err("collection_already_active".into());
                }
                let config = self
                    .config
                    .collection
                    .clone()
                    .ok_or("teleop_collection_not_configured")?;
                self.capture = Some(super::collection::Capture::start(
                    config,
                    task_name,
                    serde_json::json!({"binding":self.binding,"model_artifacts":self.model.identity(),"config_digest":self.snap.config_digest,"policy_journal":self.config.journal}),
                )?);
            }
            Command::StopCollection => {
                self.stop()?;
            }
            Command::OperatorInput { .. } => {
                return Err("browser_operator_input_removed_use_start_or_stop".into());
            }
            Command::Stop | Command::Cancel => {
                self.stop()?;
            }
            Command::PrepareStand => {
                if self.active_adapter == ActiveAdapter::BfmZeroV18 {
                    if self.snap.phase != "disarmed" || self.binding.is_some() {
                        return Err("stop_before_prepare".into());
                    }
                    self.fresh_standing_observation()?;
                    self.bind_bfm("standing_neutral")?;
                    self.snap.standing = StandingStatus {
                        available: true,
                        stage: "prepared".into(),
                        ..StandingStatus::default()
                    };
                    self.snap.reason = "standing_prepared_ready".into();
                } else {
                    if self.snap.phase != "disarmed" || self.binding.is_some() {
                        return Err("stop_before_prepare".into());
                    }
                    if self.standing_plan.is_none() {
                        return Err("model_has_no_supported_standing_plan".into());
                    }
                    self.fresh_standing_observation()?;
                    let kind = self.snap.standing_entry(EntryKind::HalfSquat)?;
                    self.bind_standing(kind, None)?;
                }
            }
            Command::StandUp => {
                if self.active_adapter == ActiveAdapter::BfmZeroV18 {
                    self.bfm_command =
                        crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { ema_alpha: 0.25 };
                    self.snap.selected_clip = Some("bfm_stand".into());
                    if self.snap.phase == "running" {
                        self.snap.standing = StandingStatus {
                            available: true,
                            stage: "holding".into(),
                            ..StandingStatus::default()
                        };
                    } else {
                        if self.snap.phase != "ready" {
                            self.fresh_standing_observation()?;
                            self.bind_bfm("standing_neutral")?;
                        }
                        self.snap.standing = StandingStatus {
                            available: true,
                            stage: "prepared".into(),
                            ..StandingStatus::default()
                        };
                    }
                } else {
                    self.request_standing(EntryKind::HalfSquat)?
                }
            }
            Command::StopAndStand => {
                if self.active_adapter == ActiveAdapter::BfmZeroV18 {
                    self.bfm_command =
                        crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { ema_alpha: 0.20 };
                    self.snap.selected_clip = Some("bfm_stand".into());
                    if self.snap.phase == "running" {
                        self.snap.standing = StandingStatus {
                            available: true,
                            stage: "holding".into(),
                            ..StandingStatus::default()
                        };
                    } else {
                        if self.snap.phase != "ready" {
                            self.fresh_standing_observation()?;
                            self.bind_bfm("standing_neutral")?;
                        }
                        self.snap.standing = StandingStatus {
                            available: true,
                            stage: "prepared".into(),
                            ..StandingStatus::default()
                        };
                    }
                } else {
                    if self.snap.phase == "running"
                        && self.snap.mode == Mode::Motion
                        && self.standing_task.is_none()
                    {
                        if let Some(wh) = &mut self.walk_hold {
                            // Release during hold-to-walk: finish the current gait cycle
                            // and glide smoothly through [loop_end..frames] into neutral.
                            wh.held = false;
                            wh.exiting = true;
                            self.snap.generation += 1;
                            return Ok(());
                        }
                    }
                    self.request_standing(EntryKind::Neutral)?
                }
            }
            Command::RpentStop { mode } => self.rpent_stop(&mode)?,
            Command::RpentMotion {
                task_id,
                name,
                duration_ms,
            } => self.rpent_motion(task_id, &name, duration_ms)?,
            Command::RpentExecute5pt {
                task_id,
                trajectory_id,
                fps,
                robot_pos_w,
                robot_quat_w,
                return_to_neutral,
            } => self.rpent_execute_5pt(
                task_id,
                trajectory_id,
                fps,
                robot_pos_w,
                robot_quat_w,
                return_to_neutral,
            )?,
            Command::SwitchMode(Mode::HumanH1)
                if self.active_adapter == ActiveAdapter::BfmZeroV18 =>
            {
                return Err("bfm_zero_v18_does_not_support_pico_human_h1".into());
            }
            Command::SwitchMode(Mode::HumanH1) if self.snap.phase == "running" => {
                self.start_standing_teleop()?;
            }
            Command::SwitchMode(mode) => {
                self.stop()?;
                if self.snap.phase == "stopping" {
                    return Err("wait_for_measured_stop_before_switch".into());
                }
                self.snap.mode = mode;
                self.history.reset();
                self.preview_history.reset();
                self.preview_previous = [0.; 29];
                self.snap.latest_inference = None;
            }
            Command::SelectMotion(id) => {
                if self.active_adapter == ActiveAdapter::BfmZeroV18 {
                    let cmd = crate::policies::bfm_zero_v18::BfmZeroCommand::from_clip(&id)?;
                    self.bfm_command = cmd;
                    self.snap.selected_clip = Some(id);
                    if self.snap.phase == "running" {
                        let is_stand = matches!(
                            cmd,
                            crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { .. }
                                | crate::policies::bfm_zero_v18::BfmZeroCommand::Getup
                        );
                        self.snap.standing = StandingStatus {
                            available: true,
                            stage: if is_stand { "holding" } else { "idle" }.into(),
                            ..StandingStatus::default()
                        };
                        self.snap.generation += 1;
                        return Ok(());
                    }
                    self.snap.generation += 1;
                    return Ok(());
                }
                let selected_walk = self
                    .clips
                    .iter()
                    .find(|c| c.name == id)
                    .ok_or("unknown_motion_candidate")?
                    .walk_window
                    .clone();
                if self.snap.phase == "running" && self.snap.mode == Mode::Motion {
                    if let Some(ww) = &selected_walk {
                        if self
                            .walk_hold
                            .as_ref()
                            .is_some_and(|w| w.clip_name == id)
                            && self.standing_task.is_none()
                            && self.clip_frame < ww.loop_end
                        {
                            // Already walking in this direction (e.g. re-held before exit
                            // crossed loop_end): keep looping with zero discontinuity.
                            if let Some(w) = &mut self.walk_hold {
                                w.held = true;
                                w.exiting = false;
                            }
                            self.snap.generation += 1;
                            return Ok(());
                        }
                    }
                    self.transition_task(&id)?;
                    self.clear_pico_teleop();
                    self.standing_task = None;
                    self.standing_kind = None;
                    self.standing_entry = None;
                    self.snap.standing = StandingStatus {
                        available: self.standing_plan.is_some(),
                        stage: "idle".into(),
                        ..StandingStatus::default()
                    };
                    self.snap.selected_clip = Some(id.clone());
                    if let Some(ww) = selected_walk {
                        self.clip_frame = ww.entry_start;
                        self.walk_hold = Some(WalkHoldState {
                            clip_name: id,
                            held: true,
                            exiting: false,
                            acc_pos_xy: [0., 0.],
                            acc_yaw: [1., 0., 0., 0.],
                        });
                    } else {
                        self.clip_frame = 0;
                        self.walk_hold = None;
                    }
                    self.snap.generation += 1;
                    return Ok(());
                }
                self.stop()?;
                if self.snap.phase == "stopping" {
                    return Err("wait_for_measured_stop".into());
                }
                self.snap.selected_clip = Some(id);
                self.clip_frame = 0;
                self.walk_hold = None;
            }
            Command::Prepare { mode } => {
                if self.active_adapter == ActiveAdapter::BfmZeroV18 {
                    if mode != Mode::Motion {
                        return Err("bfm_zero_v18_requires_motion_mode".into());
                    }
                    if !["disarmed", "fault"].contains(&self.snap.phase.as_str()) {
                        return Err("stop_before_prepare".into());
                    }
                    self.bind_bfm("standing_neutral")?;
                } else {
                    if !["disarmed", "fault"].contains(&self.snap.phase.as_str()) {
                        return Err("stop_before_prepare".into());
                    }
                    let client = self.client.as_ref().ok_or("runtime_not_connected")?;
                    let session = client.runtime_session.clone();
                    let source = if mode == Mode::HumanH1 {
                        let sample = human_sample(
                            self.config
                                .pico_state
                                .ok_or("pico_receiver_not_configured")?,
                        )?;
                        if sample.kind != "native" || !sample.authorized {
                            return Err("native_five_point_and_deadman_required".into());
                        }
                        let s = sample.binding.clone();
                        Some(s)
                    } else {
                        None
                    };
                    if mode == Mode::Motion
                        && !self
                            .clips
                            .iter()
                            .any(|clip| Some(&clip.name) == self.snap.selected_clip.as_ref())
                    {
                        return Err("select_motion_before_prepare".into());
                    }
                    let b = Binding {
                        robot_id: "q1".into(),
                        hardware_profile: self.config.hardware_profile.clone(),
                        model_package: self.primary_model_id.clone(),
                        runtime_session: session,
                        control_epoch: monotonic_ns(),
                        task_id: if mode == Mode::Motion {
                            self.snap
                                .selected_clip
                                .clone()
                                .ok_or("motion_not_selected")?
                        } else {
                            "human_h1".into()
                        },
                        task_generation: self.snap.generation + 1,
                        model_generation: self.snap.generation,
                        mode,
                        source,
                    };
                    let b = prepare_allocated_binding(|r| self.request(r), b)?;
                    self.binding = Some(b);
                    self.snap.debug_trace = None;
                    self.snap.mode = mode;
                    self.history.reset();
                    self.preview_history.reset();
                    self.preview_previous = [0.; 29];
                    self.snap.latest_inference = None;
                    self.snap.phase = "ready".into();
                    self.snap.reason.clear();
                    self.clip_frame = 0;
                    self.history.reset();
                }
            }
            Command::Start => {
                if self.snap.phase != "ready" {
                    return Err("policy_not_ready".into());
                }
                if self.active_adapter == ActiveAdapter::BfmZeroV18 {
                    let response = self.request(Request::Observe)?;
                    if response.state == "disarmed" {
                        let binding = self.binding.clone().ok_or("task_binding_missing")?;
                        let binding = prepare_allocated_binding(|r| self.request(r), binding)?;
                        self.binding = Some(binding);
                    }
                    if let Some(bfm) = &mut self.bfm {
                        bfm.reset_live();
                    }
                    self.episode = Some(Episode::new(self.snap.generation + 1)?);
                    self.pico = None;
                    let is_stand = matches!(
                        self.bfm_command,
                        crate::policies::bfm_zero_v18::BfmZeroCommand::Stand { .. }
                            | crate::policies::bfm_zero_v18::BfmZeroCommand::Getup
                    );
                    self.snap.standing = StandingStatus {
                        available: true,
                        stage: if is_stand { "holding" } else { "idle" }.into(),
                        ..StandingStatus::default()
                    };
                    self.snap.phase = "running".into();
                    self.snap.reason.clear();
                } else {
                if self.snap.mode == Mode::HumanH1
                    && self.config.collection.is_some()
                    && !self
                        .capture
                        .as_ref()
                        .is_some_and(|c| c.snapshot()["status"] == "recording")
                {
                    return Err("teleop_collection_not_recording".into());
                }
                // Waiting for an operator can outlive the SDK connection that
                // prepared this task. Revalidate through normal Prepare; keep
                // all ownership, qualification and fence checks unchanged.
                let response = self.request(Request::Observe)?;
                if response.state == "disarmed" {
                    let binding = self.binding.clone().ok_or("task_binding_missing")?;
                    let binding = prepare_allocated_binding(|r| self.request(r), binding)?;
                    self.binding = Some(binding);
                }
                if let Some(kind) = self.standing_kind {
                    // Preparation may have waited for operator input. Match the
                    // actual pose again rather than starting a saved old entry.
                    let observation = self.fresh_standing_observation()?;
                    let current_kind = self.snap.standing_entry(kind)?;
                    if matches!(current_kind, EntryKind::SupervisedNeutral)
                        != matches!(kind, EntryKind::SupervisedNeutral)
                    {
                        return Err("standing_execution_scope_changed".into());
                    }
                    self.standing_task = Some(self.enter_standing(&observation, kind)?);
                    self.standing_entry = if !matches!(
                        kind,
                        EntryKind::SupervisedNeutral | EntryKind::HoistedPreparation
                    ) {
                        Some(StandingEntry::new(observation.q))
                    } else {
                        None
                    };
                    self.snap.standing = self.standing_task.as_ref().unwrap().status();
                }
                self.episode=Some(Episode::new(self.snap.generation+1)?);
                self.pico = None;
                if let Some(binding) = self.binding.as_ref().filter(|b| {
                    b.mode == Mode::Motion && self.standing_kind.is_none()
                }) {
                    self.snap.debug_trace = Some(edge_core::debug_log::trace_id(
                        &binding.runtime_session, binding.control_epoch, binding.task_generation,
                    ));
                }
                self.snap.phase = "running".into();
                }
            }
        }
        if self.snap.generation == generation_before {
            self.snap.generation = self
                .snap
                .generation
                .checked_add(1)
                .ok_or("control_generation_overflow")?;
        }
        Ok(())
    }
    fn tick(&mut self) -> Result<(), String> {
        self.audit.check()?;
        let begin = monotonic_ns();
        let trigger_sample = self.update_pico_trigger()?;
        let b = self.binding.clone().ok_or("task_binding_missing")?;
        if let Some(kind) = self.standing_kind {
            let current = self.snap.standing_entry(kind)?;
            if matches!(current, EntryKind::SupervisedNeutral)
                != matches!(kind, EntryKind::SupervisedNeutral)
            {
                return Err("standing_execution_scope_changed".into());
            }
        } else if self.snap.supervised_scope() {
            return Err("supervised_standing_trial_only_neutral".into());
        }
        let client = self.client.as_ref().ok_or("runtime_not_connected")?;
        let (lo, _) = client.runtime_now_bounds()?;
        let hoisted = hoisted_scope(self.snap.runtime_diagnostics.as_ref());
        let limits = self.snap.runtime_diagnostics.as_ref()
            .filter(|_| b.mode == Mode::HumanH1)
            .and_then(|d| d.get("human_h1_limits"));
        let age_limit = |metric: &str, fallback: u64| {
            limits.and_then(|d| d[metric].as_u64())
                .unwrap_or(fallback)
                .min(fallback)
        };
        let max_target_age = age_limit(
            "max_target_age_ns",
            if hoisted { 120_000_000 } else { 40_000_000 },
        );
        let max_source_age = age_limit("max_source_age_ns", 80_000_000);
        let mut source_deadline = None;
        // The running task belongs to the onboard service. Existing SDK
        // liveness is renewed locally, independently of any browser heartbeat.
        let max_operator_lease = age_limit("max_operator_lease_ns", 400_000_000);
        let operator_expires = lo.saturating_add(max_operator_lease);
        let human = if b.mode == Mode::HumanH1 {
            let sample = match trigger_sample {
                Some(sample) => sample,
                None => human_sample(
                    self.config.pico_state.ok_or("pico_receiver_not_configured")?,
                )?,
            };
            if Some(&sample.binding) != b.source.as_ref()
                || sample.kind != "native"
                || !sample.authorized
            {
                return Err("human_source_or_calibration_changed".into());
            }
            let now = client.runtime_now_bounds()?.0;
            let elapsed = monotonic_ns().saturating_sub(sample.read_at);
            let age = sample.age_ns.saturating_add(elapsed);
            if sample.binding.uses_packet_expiry()
                && (age >= max_source_age || elapsed >= sample.remaining_ns)
            {
                return Err("pico_sample_expired".into());
            }
            if let Some(previous) = &self.pico {
                if sample.sequence < previous.sequence {
                    return Err("pico_sample_sequence_regressed".into());
                }
                if sample.sequence == previous.sequence {
                    self.episode.as_mut()
                        .ok_or("episode_missing")?
                        .wait_for_input(monotonic_ns());
                    return Ok(());
                }
            }
            let oldest = now.checked_sub(age).ok_or("source_clock_age_invalid")?;
            if sample.binding.uses_packet_expiry() {
                source_deadline = Some(
                    oldest.saturating_add(max_source_age)
                        .min(now.saturating_add(sample.remaining_ns - elapsed)),
                );
            }
            let h = HumanInput {
                sample_sequence: sample.sequence,
                oldest_sample_at_ns: oldest,
                all_five_valid: true,
                deadman_pressed: true,
            };
            self.pico = Some(sample);
            Some(h)
        } else {
            None
        };
        // P2 single-RPC pipelining: reuse the fresh observation returned by the previous
        // Target/PermitAndTarget reply when it is < 40 ms old and strictly newer than
        // the last consumed observation, avoiding a separate Request::Permit round trip.
        let last_obs_seq = self
            .episode
            .as_ref()
            .map(Episode::last_observation)
            .unwrap_or(0);
        let pipelined_obs = if self.active_adapter == ActiveAdapter::MorphMimic {
            self.pipelined_observation.take().and_then(|(obs, rx_at)| {
                let fresh = begin.saturating_sub(rx_at) < 40_000_000
                    && obs.runtime_session == b.runtime_session
                    && obs.sequence > last_obs_seq
                    && obs.validate().is_ok()
                    && !self
                        .standing_task
                        .as_ref()
                        .is_some_and(|t| t.observation_timestamp_tied(&obs));
                fresh.then_some(obs)
            })
        } else {
            self.pipelined_observation = None;
            None
        };
        let (o, used_pipelined_obs, pipelined_human) = if let Some(obs) = pipelined_obs {
            (obs, true, human)
        } else {
            let permit = self.request(Request::Permit {
                binding: b.clone(),
                operator_expires_ns: operator_expires,
                human,
            })?;
            let obs = permit.observation.ok_or("robot_observation_missing")?;
            (obs, false, None)
        };
        let permit_returned_at = monotonic_ns();
        if let Some(kind) = self.standing_kind {
            let current_kind = self.snap.standing_entry(kind)?;
            if matches!(current_kind, EntryKind::SupervisedNeutral)
                != matches!(kind, EntryKind::SupervisedNeutral)
            {
                return Err("standing_execution_scope_changed".into());
            }
        } else if self.snap.supervised_scope() {
            return Err("supervised_standing_trial_only_neutral".into());
        }
        o.validate()?;
        if self.config.environment == "mock" && o.source != SourceKind::Synthetic {
            return Err("mock_controller_refuses_native_observation".into());
        }
        let episode = self.episode.as_mut().ok_or("episode_missing")?;
        if o.sequence > 0 && o.sequence == episode.last_observation() {
            // Brief ROS2/DDS jitter can return the same fresh observation sequence
            // when fast NPU ticks land right on the 20 ms boundary. Wait 2 ms for a
            // newer sample instead of aborting the active standing/motion episode;
            // true sensor stalls are still caught by SDK max_observation_age_ns.
            episode.wait_for_input(begin);
            return Ok(());
        }
        if self
            .standing_task
            .as_ref()
            .is_some_and(|t| t.observation_timestamp_tied(&o))
        {
            // Joint state updates (~250 Hz) can increment `sequence` while the
            // conservative min(joint, imu) timestamp remains pinned to the prior IMU
            // frame. Wait briefly (up to 6 ms) for a fresher IMU timestamp before
            // advancing into standing validation.
            let wait_started = *self.standing_wait_started.get_or_insert(begin);
            if begin.saturating_sub(wait_started) < 6_000_000 {
                episode.wait_for_input(begin);
                return Ok(());
            }
        }
        self.standing_wait_started = None;
        let ticket = episode.begin(begin, o.sequence)?;
        if self.active_adapter == ActiveAdapter::BfmZeroV18 {
            return self.bfm_running_tick(
                b,
                &o,
                ticket,
                begin,
                permit_returned_at,
                hoisted,
                max_target_age,
                max_operator_lease,
                source_deadline,
            );
        }
        // Update RPent 5-point telemetry without aborting on tilt/height so
        // policies with fall-recovery capability can recover autonomously.
        let _ = self.update_rpent_state(&o);
        let is_rpent_5pt = self.rpent_trajectory.is_some();
        let is_motion_tick = !is_rpent_5pt && b.mode == Mode::Motion && self.h1_hold_reference.is_none();
        let human_horizon = self.model.human_horizon();
        let human_window_for_tick: Option<([HumanPose; 10], [f32; 4])> = if is_rpent_5pt {
            let traj = self.rpent_trajectory.as_ref().unwrap();
            let mapper = self
                .rpent_mapper
                .as_ref()
                .ok_or("rpent_human_mapper_unavailable")?;
            Some((traj.human_window(mapper)?, [1., 0., 0., 0.]))
        } else if !is_motion_tick {
            if let Some(held) = &self.h1_hold_reference {
                let frames = std::array::from_fn(|_| held.pose.clone());
                Some((frames, held.heading_offset))
            } else {
                let sample = self.pico.as_ref().ok_or("human_sample_missing")?;
                let pose = self.pico_teleop.as_ref().and_then(|s| s.neutral.as_ref())
                    .map(|n| n.apply(&sample.pose())).transpose()?.unwrap_or_else(|| sample.pose());
                let frames = if human_horizon == 10 {
                    if let Some(stream) = self.pico_teleop.as_mut() {
                        stream.push_h10(pose)
                    } else {
                        std::array::from_fn(|_| pose.clone())
                    }
                } else {
                    std::array::from_fn(|_| pose.clone())
                };
                Some((frames, [1., 0., 0., 0.]))
            }
        } else {
            None
        };
        let dynamic_feedback = if is_rpent_5pt {
            let state = self.snap.rpent_state.as_ref().ok_or("rpent_state_missing")?;
            let traj = self.rpent_trajectory.as_ref().unwrap();
            let fb = traj.ref_feedback(&state.five_point_pos_w, &state.five_point_quat_w);
            let prov = serde_json::json!({
                "source": "rpent_5pt_world_trajectory",
                "trajectory_id": traj.trajectory_id,
                "step": traj.step,
                "requested_steps": traj.requested_steps(),
            });
            Some((fb, prov, o.pelvis_quaternion))
        } else if let Some(feedback) = &mut self.compact_feedback {
            let fb_key = format!("{}:{}:{}", b.runtime_session, b.control_epoch, b.task_generation);
            if is_motion_tick {
                let (frames, remaining) = if let Some(task) = &self.standing_task {
                    task.feedback_window()
                } else {
                    let clip = self.clips.iter().find(|c| Some(&c.name) == self.snap.selected_clip.as_ref()).ok_or("motion_not_selected")?;
                    if let (Some(wh), Some(ww)) = (&self.walk_hold, &clip.walk_window) {
                        let start = if self.clip_frame > ww.entry_start {
                            self.clip_frame - 1
                        } else {
                            self.clip_frame
                        };
                        let w = walk_lookahead_frames(clip, ww, start, wh, 4)?;
                        let rem = if wh.held && !wh.exiting {
                            3
                        } else {
                            clip.frames.len().saturating_sub(1).saturating_sub(start).min(3)
                        };
                        (std::array::from_fn(|i| w[i].clone()), rem)
                    } else {
                        compact_clip_window(clip, self.clip_frame)?
                    }
                };
                Some(feedback.build(&fb_key, &self.profile, &o.q, o.pelvis_quaternion, o.world_odometry.as_ref(), &frames, remaining)?)
            } else {
                let (frames, _) = human_window_for_tick.as_ref().ok_or("human_sample_missing")?;
                let fb_frames: [HumanPose; 4] = std::array::from_fn(|i| frames[i].clone());
                let remaining = if human_horizon == 10 { 3 } else { 0 };
                Some(feedback.build_live_human_window(&fb_key, &o.q, o.pelvis_quaternion, o.world_odometry.as_ref(), &fb_frames, remaining)?)
            }
        } else {
            None
        };
        let model_root=dynamic_feedback.as_ref().map(|v|v.2).unwrap_or(o.pelvis_quaternion);
        let previous = self.episode.as_ref().unwrap().previous();
        let obs = self
            .profile
            .observation(&o.q, &o.qd, o.gyro, model_root, previous)?;
        let history = self.history.push(o.sequence, obs)?;
        let anchor = self.profile.anchor_quaternion(model_root, &o.q)?;
        let mut input = Input {
            history: history.to_vec(),
            motion: vec![0.; 670],
            human: vec![0.; 2160],
            heading: vec![0.; 60],
            points: [false; 24],
            frames: [false; 10],
            heading_valid: false,
        };
        let mut reference_frame = self.clip_frame;
        let mode = if is_motion_tick {
            input.motion = if let Some(task) = &mut self.standing_task {
                if let Some(frame) = task.command_source_frame() {
                    reference_frame = frame;
                }
                task.goal_with_root(&self.profile, &o,model_root)?.to_vec()
            } else {
                let clip = self
                    .clips
                    .iter()
                    .find(|c| Some(&c.name) == self.snap.selected_clip.as_ref())
                    .ok_or("motion_not_selected")?;
                if self.clip_frame == clip.frames.len() {
                    // Compatible older packages can lack a standing reference.
                    // Keep inferring on their last pose with zero reference velocity.
                    let mut last = clip.frames.last().ok_or("motion_reference_empty")?.clone();
                    reference_frame = clip.frames.len() - 1;
                    last.qd = [0.; 29];
                    motion_goal(std::slice::from_ref(&last), 0, anchor)?.to_vec()
                } else if let (Some(wh), Some(ww)) = (&self.walk_hold, &clip.walk_window) {
                    let lookahead = walk_lookahead_frames(clip, ww, self.clip_frame, wh, 10)?;
                    motion_goal(&lookahead, 0, anchor)?.to_vec()
                } else {
                    motion_goal(&clip.frames, self.clip_frame, anchor)?.to_vec()
                }
            };
            ModelMode::Motion
        } else {
            let (frames, mut heading_offset) = human_window_for_tick.ok_or("human_sample_missing")?;
            if let Some(stream) = self.pico_teleop.as_mut().filter(|stream| {
                self.h1_hold_reference.is_none() &&
                stream.source.input_profile == edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME
            }) {
                // The headset and robot use independent world yaw origins.
                // Fix their relative yaw once, so operator turns remain visible.
                if stream.heading_offset.is_none() {
                    stream.heading_offset = Some(align_h1_heading(frames[0].rotations[0], anchor)?);
                }
                heading_offset = stream.heading_offset.unwrap();
            }
            let goal = if human_horizon == 10 {
                human_h10_with_heading(&frames, anchor, heading_offset)?
            } else {
                human_h1_with_heading(&frames[0].positions, &frames[0].rotations, anchor, heading_offset)?
            };
            input.human = goal.features.to_vec();
            input.heading = goal.heading.to_vec();
            input.points = goal.point_mask;
            input.frames = goal.frame_mask;
            input.heading_valid = goal.heading_mask;
            ModelMode::HumanH1
        };
        let features_finished_at = monotonic_ns();
        self.snap.begin_inference_with_options(
            &b,
            ticket.sequence,
            o.sequence,
            &input,
            &self.inference_constants,
            monotonic_ns(),
            self.audit.debug().is_some(),
        )?;
        let (_, latest_runtime_now) = self
            .client
            .as_ref()
            .ok_or("runtime_not_connected")?
            .runtime_now_bounds()?;
        let inference_at = monotonic_ns();
        if let Some(record) = &mut self.snap.latest_inference {
            record["inference_started_at_ns"] = inference_at.into();
            record["started_at_ns"] = inference_at.into();
            record["reference_frame"] = reference_frame.into();
            if let Some(task) = &self.standing_task {
                record["standing_reference"] = task.reference_provenance();
            }
            record["observation_age_ms"] =
                (latest_runtime_now.saturating_sub(o.observed_at_ns) as f64 / 1e6).into();
        }
        if let Some(record) = &mut self.snap.latest_inference {
            record["collection_id"] = self
                .capture
                .as_ref()
                .filter(|c| b.mode == Mode::HumanH1 && c.is_active() && c.snapshot()["status"] == "recording")
                .map(|c| c.id.clone())
                .into();
            record["model_artifact"] = self.model.identity();
            record["human_input_mapping"] = serde_json::json!({
                "neutral_alignment":self.pico_teleop.as_ref().is_some_and(|s|s.neutral.is_some()),
                "neutral_reference":"bundle_paired_human_natural_standing",
                "reference_frozen":self.h1_hold_reference.is_some(),
                "robot_feedback_live":true,
                "source":self.pico_teleop.as_ref().map(|s|&s.source),
            });
            record["model_role"] = serde_json::json!(if mode_is_human(&mode) {
                "human_h1"
            } else {
                "motion"
            });
        }
        let action=if let Some((feedback,provenance,_))=&dynamic_feedback {
            record_compact_feedback(&mut self.snap,feedback,provenance)?;
            self.model.infer_with_ref_feedback(&input,mode,feedback)?
        }else{self.model.infer(&input,mode)?};
        let inference_finished = monotonic_ns();
        self.snap.inference_ms = (inference_finished - inference_at) as f64 / 1e6;
        self.snap
            .record_inference_output(Some(&action), None, inference_finished);
        let native = self.profile.action_to_native(&action)?;
        let native: [f32; 22] = native.try_into().map_err(|_| "Q1 joint count mismatch")?;
        self.snap
            .record_inference_output(None, Some(&native), inference_finished);
        let mut applied_native = if let Some(task) = &mut self.standing_task {
            task.command_native(&self.profile, &o, &native)?
        } else {
            native
        };
        let hoisted_limits = if hoisted {
            let (lower, upper) = if let Some(cached) = self.hoisted_limits_cache {
                cached
            } else {
                let scope = &self
                    .snap
                    .runtime_diagnostics
                    .as_ref()
                    .ok_or("runtime_scope_missing")?["execution_scope"];
                let lower: [f32; 22] = serde_json::from_value(scope["lower"].clone())
                    .map_err(|_| "sdk_limits_missing")?;
                let upper: [f32; 22] = serde_json::from_value(scope["upper"].clone())
                    .map_err(|_| "sdk_limits_missing")?;
                for i in 0..22 {
                    if !lower[i].is_finite() || !upper[i].is_finite() || lower[i] >= upper[i] {
                        return Err("sdk_limits_invalid".into());
                    }
                }
                self.hoisted_limits_cache = Some((lower, upper));
                (lower, upper)
            };
            for i in 0..22 {
                applied_native[i] = applied_native[i].clamp(lower[i], upper[i]);
            }
            Some((lower, upper))
        } else {
            None
        };
        let h1_entry = self.pico_teleop.as_ref().and_then(|stream| stream.entry.as_ref());
        if let Some(entry) = h1_entry {
            applied_native = entry.blend(applied_native);
        } else if let Some(entry) = self.standing_entry.as_ref() {
            applied_native = entry.blend(applied_native);
        }
        let future_ctx = if self.standing_task.is_some() || self.h1_hold_reference.is_some() {
            super::lift_guard::FutureMotionContext::flat_ground()
        } else if self.snap.mode == Mode::Motion && self.rpent_trajectory.is_none() {
            let neutral_ankle_z = self
                .rpent_neutral_local
                .as_ref()
                .map(|(p, _)| p[1][2].min(p[2][2]))
                .unwrap_or(0.041053);
            self.clips
                .iter()
                .find(|c| Some(&c.name) == self.snap.selected_clip.as_ref())
                .or_else(|| self.clips.first())
                .map(|clip| {
                    super::lift_guard::FutureMotionContext::from_motion_clip(
                        &clip.frames,
                        self.clip_frame,
                        &self.profile,
                        self.compact_feedback.as_ref(),
                        neutral_ankle_z,
                    )
                })
                .unwrap_or_else(super::lift_guard::FutureMotionContext::flat_ground)
        } else {
            super::lift_guard::FutureMotionContext::flat_ground()
        };
        let lift_phase_before = self.lift_guard.phase();
        let lift_action = self.lift_guard.update(&o, future_ctx, begin);
        let lift_phase_after = self.lift_guard.phase();
        self.snap.lift_guard = Some(self.lift_guard.diagnostics());
        if lift_phase_after != lift_phase_before {
            let _ = self.audit.record_critical(serde_json::json!({
                "kind": "lift_guard_transition",
                "at_ns": monotonic_ns().to_string(),
                "task_id": b.task_id,
                "from": lift_phase_before.as_str(),
                "to": lift_phase_after.as_str(),
                "lift_guard": self.lift_guard.diagnostics(),
            }));
        }
        let mut lift_hold_active = false;
        let mut lift_landed_resume = false;
        match lift_action {
            super::lift_guard::LiftAction::PassThrough => {}
            super::lift_guard::LiftAction::HoldPose(hold) => {
                applied_native = hold;
                lift_hold_active = true;
            }
            super::lift_guard::LiftAction::LandedBeginResume(hold) => {
                applied_native = hold;
                lift_landed_resume = true;
            }
            super::lift_guard::LiftAction::BlendToPolicy { hold, alpha } => {
                for i in 0..22 {
                    applied_native[i] = hold[i] * (1.0 - alpha) + applied_native[i] * alpha;
                }
            }
        }
        if let Some((lower, upper)) = hoisted_limits {
            for i in 0..22 {
                applied_native[i] = applied_native[i].clamp(lower[i], upper[i]);
            }
        }
        self.snap.record_native_application(
            &applied_native,
            matches!(self.standing_kind, Some(EntryKind::SupervisedNeutral)),
        )?;
        if lift_hold_active {
            if let Some(record) = &mut self.snap.latest_inference {
                record["command_conversion"] = serde_json::json!({
                    "basis": "lift_guard_hold_pose",
                    "raw_policy_output_applied": false,
                    "application_stage": "prepared_command"
                });
            }
        }
        if let (Some(entry), Some(record)) = (h1_entry, &mut self.snap.latest_inference) {
            record["command_conversion"] = serde_json::json!({
                "basis":"h1_entry_blend_from_sdk_publication","raw_policy_output_applied":false,
                "entry_published_frames":entry.published_frames,"application_stage":"prepared_command"
            });
        }
        if self.h1_hold_reference.is_some() {
            if let Some(record) = &mut self.snap.latest_inference {
                record["command_conversion"] = serde_json::json!({
                    "basis": "frozen_human_reference_with_live_robot_feedback",
                    "raw_policy_output_applied": true,
                    "application_stage": "prepared_command"
                });
            }
        }
        if matches!(self.standing_kind, Some(EntryKind::HoistedPreparation)) {
            if let Some(record) = &mut self.snap.latest_inference {
                record["command_conversion"] = serde_json::json!({"basis":"historical_sdk_standing_preparation","raw_policy_output_applied":false,"planned_max_velocity_rad_s":0.08,"application_stage":"prepared_command"});
            }
        }
        if self.standing_task.is_some()
            && !matches!(
                self.standing_kind,
                Some(EntryKind::SupervisedNeutral | EntryKind::HoistedPreparation)
            )
        {
            if let Some(record) = &mut self.snap.latest_inference {
                record["command_conversion"] = if let Some(entry) = self.standing_entry.as_ref() {
                    serde_json::json!({
                        "basis":"trained_policy_standing_entry_blend",
                        "raw_policy_output_applied":false,
                        "entry_published_frames":entry.published_frames,
                        "entry_total_frames":StandingEntry::FRAMES,
                        "application_stage":"prepared_command"
                    })
                } else {
                    serde_json::json!({"basis":"trained_policy_standing_reference","raw_policy_output_applied":true,"application_stage":"prepared_command"})
                };
            }
        }
        let conversion_finished_at = monotonic_ns();
        if let Some(record) = &mut self.snap.latest_inference {
            record["performance"] = serde_json::json!({
                "timing_mode":"sequential",
                "nominal_period_ms":20.,
                "cycle_before_send_ms":conversion_finished_at.saturating_sub(begin) as f64/1e6,
                "overrun_before_send_ms":conversion_finished_at.saturating_sub(begin).saturating_sub(20_000_000) as f64/1e6,
                "overrun_stops_task":false
            });
            record["cycle_timing_ns"] = serde_json::json!({
                "cycle_started":begin,"permit_returned":permit_returned_at,
                "features_finished":features_finished_at,"inference_started":inference_at,
                "inference_finished":inference_finished,"conversion_finished":conversion_finished_at
            });
        }
        self.audit
            .record(self.snap.take_inference_audit_record()?)?;
        let inference_audit_queued_at = monotonic_ns();
        let (now_rt, _) = self.client.as_ref().unwrap().runtime_now_bounds()?;
        let generated = now_rt.max(o.observed_at_ns);
        let operator_expires=generated.saturating_add(max_operator_lease);
        let t = Target {
            version: execution::VERSION,
            binding: b,
            sequence: ticket.sequence,
            observation_sequence: o.sequence,
            source_sequence: if self.snap.mode == Mode::HumanH1 {
                self.pico.as_ref().map(|s| s.sequence)
            } else {
                None
            },
            deadlines: Deadlines {
                generated_at_ns: generated,
                target_expires_ns: generated.saturating_add(max_target_age),
                observation_expires_ns: operator_expires,
                operator_expires_ns: operator_expires,
                source_expires_ns: source_deadline,
            },
            native_target: applied_native,
            policy_action: action,
            moving: true,
        };
        self.audit.record(serde_json::json!({"reference_frame":reference_frame,"kind":"target_prepared","at_ns":monotonic_ns().to_string(),"target":t,"observation":o,"cycle_timing_ns":{"cycle_started":begin,"permit_returned":permit_returned_at,"features_finished":features_finished_at,"inference_started":inference_at,"inference_finished":inference_finished,"conversion_finished":conversion_finished_at,"inference_audit_queued":inference_audit_queued_at}}))?;
        let reply = if used_pipelined_obs {
            self.request(Request::PermitAndTarget {
                operator_expires_ns: operator_expires,
                human: pipelined_human,
                target: t.clone(),
            })?
        } else {
            self.request(Request::Target { target: t.clone() })?
        };
        if let Some(next_obs) = reply.observation.clone().filter(|obs| obs.validate().is_ok()) {
            self.pipelined_observation = Some((next_obs, monotonic_ns()));
        }
        let receipt = reply.receipt.ok_or("published_receipt_missing")?;
        self.snap
            .record_publication_receipt(&receipt, monotonic_ns())?;
        let applied_action = if self.pico_teleop.is_some()
            && (t.binding.mode == Mode::HumanH1 || self.h1_hold_reference.is_some())
        {
            Some(self.profile.native_to_action(&receipt.commanded_native.ok_or("publication_values_missing")?)?)
        } else {
            None
        };
        let cycle_finished = monotonic_ns();
        self.audit.record(serde_json::json!({"kind":"sdk_publication","at_ns":cycle_finished.to_string(),"cycle_elapsed_ms":cycle_finished.saturating_sub(begin) as f64/1e6,"period_overrun_ms":cycle_finished.saturating_sub(begin).saturating_sub(20_000_000) as f64/1e6,"timing_mode":"sequential","raw_action":t.policy_action.to_vec(),"raw_native_goal":native.to_vec(),"requested_native":t.native_target.to_vec(),"command_conversion":self.snap.latest_inference.as_ref().map(|r| &r["command_conversion"]),"receipt":receipt,"observation":o}))?;
        self.episode.as_mut().unwrap().finish(
            &ticket,
            &t,
            &receipt,
            monotonic_ns(),
            &std::array::from_fn(|i| self.profile.perm[i] < 0),
            applied_action,
        )?;
        self.snap.published += 1;
        if t.binding.mode == Mode::HumanH1 && self.pico_teleop.is_some() {
            self.last_h1_target = Some(receipt.commanded_native.ok_or("publication_values_missing")?);
            if let Some(stream) = &mut self.pico_teleop {
                if let Some(entry) = &mut stream.entry {
                    if entry.published() {
                        stream.entry = None;
                    }
                }
            }
        }
        if lift_landed_resume
            && self.standing_task.is_none()
            && self.standing_plan.is_some()
        {
            if let Ok(kind) = self.snap.standing_entry(EntryKind::Neutral) {
                let _ = self.transition_to_standing(kind, &o);
            }
        } else if let Some(traj) = &mut self.rpent_trajectory {
            if !lift_hold_active {
                if let Some(state) = &self.snap.rpent_state {
                    traj.record_step(&state.five_point_pos_w, &state.five_point_quat_w);
                }
                if traj.is_finished() {
                    let summary = traj.finalize_summary(true, None);
                    self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
                        task_id: traj.task_id.clone(),
                        kind: "execute_5pt".into(),
                        status: "completed".into(),
                        error: None,
                        summary: Some(summary),
                        terminated: false,
                        truncated: false,
                    });
                    self.rpent_trajectory = None;
                    if self.standing_plan.is_some() {
                        let kind = self.snap.standing_entry(EntryKind::Neutral)?;
                        self.transition_to_standing(kind, &o)?;
                    }
                }
            }
        } else if let Some(motion) = &mut self.rpent_motion {
            if let Some(task) = &mut self.standing_task {
                task.published(&self.profile, &o)?;
                self.snap.standing = task.status();
            }
            if let Some(entry) = &mut self.standing_entry {
                if entry.published() {
                    self.standing_entry = None;
                }
            }
            if !lift_hold_active {
                if let Some(state) = &self.snap.rpent_state {
                    motion
                        .trajectory
                        .record_step(&state.five_point_pos_w, &state.five_point_quat_w);
                }
                let standing_ready = motion.name != "getup"
                    || self
                        .standing_task
                        .as_ref()
                        .is_some_and(|t| matches!(t.status().stage.as_str(), "holding" | "holding_neutral_observed"));
                if motion.trajectory.step >= motion.target_steps && standing_ready {
                    let summary = motion.trajectory.finalize_summary(true, None);
                    self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
                        task_id: motion.task_id.clone(),
                        kind: "motion".into(),
                        status: "completed".into(),
                        error: None,
                        summary: Some(summary),
                        terminated: false,
                        truncated: false,
                    });
                    self.rpent_motion = None;
                }
            }
        } else if let Some(task) = &mut self.standing_task {
            task.published(&self.profile, &o)?;
            self.snap.standing = task.status();
            if let Some(entry) = &mut self.standing_entry {
                if entry.published() {
                    self.standing_entry = None;
                }
            }
        } else if !lift_hold_active
            && self.snap.mode == Mode::Motion
            && self.h1_hold_reference.is_none()
        {
            let clip_idx = self
                .clips
                .iter()
                .position(|c| Some(&c.name) == self.snap.selected_clip.as_ref())
                .unwrap();
            let clip_len = self.clips[clip_idx].frames.len();
            let ww = self.clips[clip_idx].walk_window.clone();
            let mut wrapped = false;
            if let (Some(wh), Some(ww)) = (&mut self.walk_hold, ww) {
                if ww.loopable && wh.held && !wh.exiting && self.clip_frame + 1 == ww.loop_end {
                    let (nx, ny) = walk_advance_wrap(
                        wh.acc_pos_xy,
                        wh.acc_yaw,
                        &self.clips[clip_idx].frames[ww.loop_start],
                        &self.clips[clip_idx].frames[ww.loop_end],
                    )?;
                    wh.acc_pos_xy = nx;
                    wh.acc_yaw = ny;
                    self.clip_frame = ww.loop_start;
                    wrapped = true;
                } else if !ww.loopable && wh.held && !wh.exiting && self.clip_frame + 1 >= clip_len {
                    let (nx, ny) = walk_advance_wrap(
                        wh.acc_pos_xy,
                        wh.acc_yaw,
                        &self.clips[clip_idx].frames[ww.entry_start],
                        self.clips[clip_idx].frames.last().ok_or("motion_reference_empty")?,
                    )?;
                    wh.acc_pos_xy = nx;
                    wh.acc_yaw = ny;
                    self.clip_frame = ww.entry_start;
                    wrapped = true;
                }
            }
            if !wrapped {
                self.clip_frame = self.clip_frame.saturating_add(1).min(clip_len);
                if self.clip_frame == clip_len && self.standing_plan.is_some() {
                    // The final clip target already has an SDK receipt. Reuse its
                    // observation for the neutral reference, retaining the epoch and history.
                    self.walk_hold = None;
                    let kind = self.snap.standing_entry(EntryKind::Neutral)?;
                    self.transition_to_standing(kind, &o)?;
                }
            }
        }
        Ok(())
    }

    fn update_rpent_state(
        &mut self,
        o: &edge_core::execution_wire::Observation,
    ) -> Result<super::rpent::FivePointState, String> {
        let fb = self
            .compact_feedback
            .as_mut()
            .ok_or("rpent_compact_feedback_unavailable")?;
        let (mut pos_w, quat_w, odom_valid) = fb.live_five_point(
            &o.q,
            o.pelvis_quaternion,
            o.world_odometry.as_ref(),
            self.rpent_fallback_z,
        )?;
        let neutral_ankle_z = self
            .rpent_neutral_local
            .as_ref()
            .map(|(p, _)| p[1][2].min(p[2][2]))
            .unwrap_or(0.041053);
        let z_locked = self.rpent_trajectory.is_some() || self.rpent_motion.is_some();
        super::rpent::calibrate_world_z_offset(
            &mut pos_w,
            odom_valid,
            z_locked,
            neutral_ankle_z,
            &mut self.rpent_world_z_offset,
        );
        let (local_pos, local_quat) = super::rpent::to_local_five_point(&pos_w, &quat_w)?;
        let (neutral_local_pos, neutral_local_quat) = self
            .rpent_neutral_local
            .unwrap_or((local_pos, local_quat));
        let pelvis_yaw_deg = super::rpent::quat_yaw_rad(quat_w[0]).to_degrees();
        let torso_tilt_deg = super::rpent::compute_torso_tilt_deg(&self.profile, quat_w[0], &o.q);
        let hardware_fault = self.snap.runtime_diagnostics.as_ref().is_some_and(|d| {
            matches!(d["runtime_state"].as_str(), Some("fault"))
                || !d["authority"]["fault"].is_null()
        });
        let fallen = self.rpent_fallen || self.rpent_estop_locked;
        let terminated = fallen || (self.snap.phase == "fault" && hardware_fault);
        let fall_reason = self.rpent_fall_reason.clone().or_else(|| {
            if hardware_fault {
                Some("estop".into())
            } else {
                None
            }
        });
        let state = super::rpent::FivePointState {
            embodiment: "q1".into(),
            backend: "real".into(),
            control_step: self.snap.published,
            sim_time_s: (self.snap.published as f64) / (super::rpent::CONTROL_HZ as f64),
            pelvis_z_m: pos_w[0][2],
            pelvis_yaw_deg,
            torso_tilt_deg,
            fallen,
            fall_reason,
            terminated,
            truncated: false,
            five_point_names: super::rpent::FIVE_POINT_NAMES.map(String::from),
            five_point_pos_w: pos_w,
            five_point_quat_w: quat_w,
            five_point_local_pos: local_pos,
            five_point_local_quat: local_quat,
            neutral_local_pos,
            neutral_local_quat,
        };
        self.snap.rpent_state = Some(state.clone());
        Ok(state)
    }

    fn rpent_stop(&mut self, mode: &str) -> Result<(), String> {
        match mode {
            "estop" => {
                if let Some(traj) = self.rpent_trajectory.take() {
                    let summary = traj.finalize_summary(false, Some("estop".into()));
                    self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
                        task_id: traj.task_id,
                        kind: "execute_5pt".into(),
                        status: "stopped".into(),
                        error: Some("estop".into()),
                        summary: Some(summary),
                        terminated: true,
                        truncated: true,
                    });
                }
                if let Some(motion) = self.rpent_motion.take() {
                    let summary = motion.trajectory.finalize_summary(false, Some("estop".into()));
                    self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
                        task_id: motion.task_id,
                        kind: "motion".into(),
                        status: "stopped".into(),
                        error: Some("estop".into()),
                        summary: Some(summary),
                        terminated: true,
                        truncated: true,
                    });
                }
                self.rpent_estop_locked = true;
                self.rpent_fallen = true;
                self.rpent_fall_reason = Some("estop".into());
                let _ = self.stop();
                if let Some(state) = &mut self.snap.rpent_state {
                    state.terminated = true;
                    state.fallen = true;
                    state.fall_reason = Some("estop".into());
                }
                Ok(())
            }
            "soft" => {
                if let Some(traj) = self.rpent_trajectory.take() {
                    let summary = traj.finalize_summary(true, None);
                    self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
                        task_id: traj.task_id,
                        kind: "execute_5pt".into(),
                        status: "stopped".into(),
                        error: None,
                        summary: Some(summary),
                        terminated: false,
                        truncated: true,
                    });
                }
                if let Some(motion) = self.rpent_motion.take() {
                    let summary = motion.trajectory.finalize_summary(true, None);
                    self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
                        task_id: motion.task_id,
                        kind: "motion".into(),
                        status: "stopped".into(),
                        error: None,
                        summary: Some(summary),
                        terminated: false,
                        truncated: true,
                    });
                }
                if self.snap.phase == "running" && self.standing_task.is_none() {
                    if let Ok(obs) = self.fresh_standing_observation() {
                        let kind = self.snap.standing_entry(EntryKind::Neutral)?;
                        self.transition_to_standing(kind, &obs)?;
                    }
                }
                Ok(())
            }
            other => Err(format!("invalid_stop_mode:{other}")),
        }
    }

    fn rpent_motion(&mut self, task_id: String, name: &str, duration_ms: u32) -> Result<(), String> {
        if self.rpent_trajectory.is_some() || self.rpent_motion.is_some() {
            return Err("trajectory already running".into());
        }
        let kind = match name {
            "neutral" => EntryKind::Neutral,
            "getup" => EntryKind::HalfSquat,
            other => return Err(format!("unsupported_motion:{other}")),
        };
        if self.standing_plan.is_none() {
            return Err("model_has_no_supported_standing_plan".into());
        }
        self.validate_compact_odometry()?;
        // Neutral reset clears software estop/fall latch if hardware itself is healthy.
        if name == "neutral" {
            self.rpent_estop_locked = false;
            self.rpent_fallen = false;
            self.rpent_fall_reason = None;
        }
        if self.snap.phase == "fault" {
            let _ = self.stop();
            self.snap.phase = "disarmed".into();
            self.snap.reason.clear();
        }
        if self.snap.phase == "running" {
            let obs = self.fresh_standing_observation()?;
            let _ = self.update_rpent_state(&obs)?;
            let entry_kind = self.snap.standing_entry(kind)?;
            self.transition_to_standing(entry_kind, &obs)?;
        } else {
            if self.snap.phase == "stopping" {
                return Err("wait_for_measured_stop".into());
            }
            if self.snap.phase == "ready" {
                let _ = self.stop();
            }
            self.prepare_standing(kind)?;
            let obs = self.fresh_standing_observation()?;
            let _ = self.update_rpent_state(&obs)?;
            self.episode = Some(Episode::new(self.snap.generation + 1)?);
            self.pico = None;
            self.snap.phase = "running".into();
        }
        let state = self
            .snap
            .rpent_state
            .as_ref()
            .ok_or("rpent_state_unavailable")?
            .clone();
        let motion = super::rpent::ActiveMotionHold::new(
            task_id.clone(),
            name.into(),
            duration_ms.max(20),
            state.five_point_pos_w,
            state.five_point_quat_w,
        );
        self.rpent_motion = Some(motion);
        self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
            task_id,
            kind: "motion".into(),
            status: "running".into(),
            error: None,
            summary: None,
            terminated: false,
            truncated: false,
        });
        Ok(())
    }

    fn rpent_execute_5pt(
        &mut self,
        task_id: String,
        trajectory_id: String,
        fps: u32,
        robot_pos_w: Vec<[[f32; 3]; 5]>,
        mut robot_quat_w: Vec<[[f32; 4]; 5]>,
        return_to_neutral: bool,
    ) -> Result<(), String> {
        if self.rpent_estop_locked || self.rpent_fallen {
            return Err("estop_or_fallen_reset_required".into());
        }
        if self.rpent_trajectory.is_some() || self.rpent_motion.is_some() {
            return Err("trajectory already running".into());
        }
        if !self.model.human_loaded() || self.rpent_mapper.is_none() {
            return Err("human_h10_model_or_mapper_unavailable".into());
        }
        self.validate_compact_odometry()?;
        let obs = self.fresh_standing_observation()?;
        let state = self.update_rpent_state(&obs)?;
        super::rpent::validate_five_point_trajectory(
            fps,
            &robot_pos_w,
            &mut robot_quat_w,
            Some(&state.five_point_pos_w),
        )
        .map_err(|e| format!("invalid_trajectory:{e}"))?;

        if self.snap.phase == "running" {
            self.transition_reference("rpent_5pt", Mode::Motion, None)?;
        } else {
            if self.snap.phase == "stopping" {
                return Err("wait_for_measured_stop".into());
            }
            if self.snap.phase == "ready" {
                let _ = self.stop();
            }
            let client = self.client.as_ref().ok_or("runtime_not_connected")?;
            let proposed = Binding {
                robot_id: "q1".into(),
                hardware_profile: self.config.hardware_profile.clone(),
                model_package: self.snap.model_id.clone(),
                runtime_session: client.runtime_session.clone(),
                control_epoch: monotonic_ns(),
                task_id: "rpent_5pt".into(),
                task_generation: self.snap.generation + 1,
                model_generation: self.snap.generation,
                mode: Mode::Motion,
                source: None,
            };
            let allocated = prepare_allocated_binding(|r| self.request(r), proposed)?;
            self.binding = Some(allocated);
            self.history.reset();
            self.episode = Some(Episode::new(self.snap.generation + 1)?);
            self.snap.phase = "running".into();
        }
        self.clear_pico_teleop();
        self.standing_task = None;
        self.standing_kind = None;
        self.standing_entry = None;
        self.walk_hold = None;
        self.standing_wait_started = None;
        self.hoisted_limits_cache = None;
        self.lift_guard.reset();
        self.snap.lift_guard = Some(self.lift_guard.diagnostics());
        self.pipelined_observation = None;
        self.snap.standing = StandingStatus {
            available: self.standing_plan.is_some(),
            stage: "idle".into(),
            ..StandingStatus::default()
        };
        self.snap.mode = Mode::Motion;
        self.snap.selected_clip = Some("rpent_5pt".into());
        self.snap.reason.clear();
        self.rpent_trajectory = Some(super::rpent::ActiveFivePointTrajectory::new(
            task_id.clone(),
            trajectory_id,
            robot_pos_w,
            robot_quat_w,
            return_to_neutral,
        ));
        self.snap.rpent_task = Some(super::rpent::RpentTaskSnapshot {
            task_id,
            kind: "execute_5pt".into(),
            status: "running".into(),
            error: None,
            summary: None,
            terminated: false,
            truncated: false,
        });
        Ok(())
    }
}
#[derive(Clone)]
struct FrozenHumanReference {
    pose: HumanPose,
    heading_offset: [f32; 4],
}

struct PicoTeleop {
    source: SourceBinding,
    latest: std::sync::Arc<std::sync::Mutex<Option<HumanSample>>>,
    wait_for_release: bool,
    observed_through: u64,
    heading_offset: Option<[f32; 4]>,
    entry: Option<H1Entry>,
    neutral: Option<HumanNeutralAlignment>,
    /// 10-frame (0.2 s @ 50 Hz) FIFO delay buffer for fixed-horizon H10 teleop.
    /// Holds `[t_delayed, t_delayed+20ms, ..., t_delayed+180ms]`.
    h10_buffer: std::collections::VecDeque<HumanPose>,
}
impl PicoTeleop {
    const H10_LEN: usize = 10;
    fn start(latest: std::sync::Arc<std::sync::Mutex<Option<HumanSample>>>, initial: HumanSample, reference: Option<HumanPose>) -> Result<Self, String> {
        let neutral = reference.map(|reference| HumanNeutralAlignment::new(initial.pose(), reference)).transpose()?;
        Ok(Self { source: initial.binding, latest, wait_for_release: !initial.released,
            observed_through: initial.sequence, heading_offset: None, entry: None, neutral,
            h10_buffer: std::collections::VecDeque::with_capacity(Self::H10_LEN) })
    }
    fn push_h10(&mut self, pose: HumanPose) -> [HumanPose; 10] {
        if self.h10_buffer.len() < Self::H10_LEN {
            self.h10_buffer.clear();
            for _ in 0..Self::H10_LEN {
                self.h10_buffer.push_back(pose.clone());
            }
        } else {
            self.h10_buffer.pop_front();
            self.h10_buffer.push_back(pose);
        }
        std::array::from_fn(|i| self.h10_buffer[i].clone())
    }
}
struct PicoReceiver {
    latest: std::sync::Arc<std::sync::Mutex<Option<HumanSample>>>,
    _quit: mpsc::Sender<()>,
}
impl PicoReceiver {
    fn start(addr: SocketAddr) -> Result<Self, String> {
        let latest = std::sync::Arc::new(std::sync::Mutex::new(None));
        let cache = latest.clone();
        let (quit, quit_rx) = mpsc::channel();
        thread::Builder::new().name("pico-trigger".into()).spawn(move || {
            while let Err(mpsc::RecvTimeoutError::Timeout) =
                quit_rx.recv_timeout(Duration::from_millis(10))
            {
                let sample = human_sample(addr).ok();
                *cache.lock().unwrap() = sample;
            }
        }).map_err(|e| e.to_string())?;
        Ok(Self { latest, _quit: quit })
    }
}

struct H1Entry {
    origin: [f32; 22],
    published_frames: u32,
}

impl H1Entry {
    // Thirty successful policy frames give roughly 600 ms at 50 Hz. Slow or
    // interrupted inference cannot advance the handoff without an SDK receipt.
    const FRAMES: u32 = 30;

    fn new(origin: [f32; 22]) -> Self {
        Self { origin, published_frames: 0 }
    }

    fn blend(&self, goal: [f32; 22]) -> [f32; 22] {
        let progress = self.published_frames as f32 / Self::FRAMES as f32;
        let weight = progress * progress * (3. - 2. * progress);
        std::array::from_fn(|i| self.origin[i] + weight * (goal[i] - self.origin[i]))
    }

    fn published(&mut self) -> bool {
        self.published_frames += 1;
        self.published_frames == Self::FRAMES
    }
}

/// Smoothstep entry blend for trained-policy standing start and stop_and_stand
/// transitions. Advances only on authenticated SDK publication receipts so a
/// stalled cycle never creates a position jump.
struct StandingEntry {
    origin: [f32; 22],
    published_frames: u32,
}

impl StandingEntry {
    // Twenty-five published frames (~500 ms at 50 Hz) eliminate frame-0 and
    // transition step shocks while keeping full PD weight support active.
    const FRAMES: u32 = 25;

    fn new(origin: [f32; 22]) -> Self {
        Self {
            origin,
            published_frames: 0,
        }
    }

    fn blend(&self, goal: [f32; 22]) -> [f32; 22] {
        let progress = (self.published_frames as f32 / Self::FRAMES as f32).clamp(0., 1.);
        let weight = progress * progress * (3. - 2. * progress);
        std::array::from_fn(|i| self.origin[i] + weight * (goal[i] - self.origin[i]))
    }

    fn published(&mut self) -> bool {
        self.published_frames += 1;
        self.published_frames >= Self::FRAMES
    }
}

#[derive(Clone)]
struct HumanSample {
    binding: SourceBinding,
    kind: String,
    authorized: bool,
    released: bool,
    recent_release: Option<(u64, u64)>,
    sequence: u64,
    positions: [[f32; 3]; 24],
    rotations: [[f32; 4]; 24],
    age_ns: u64,
    remaining_ns: u64,
    read_at: u64,
}
impl HumanSample {
    fn pose(&self) -> HumanPose { HumanPose { positions: self.positions, rotations: self.rotations } }
    fn is_fresh(&self) -> bool {
        // The PC receiver has already checked stream liveness before handing off the packet.
        if !self.binding.uses_packet_expiry() {
            return true;
        }
        let elapsed = monotonic_ns().saturating_sub(self.read_at);
        elapsed < self.remaining_ns && self.age_ns.saturating_add(elapsed) < 80_000_000
    }
    fn release_sequence(&self) -> Option<u64> {
        if self.released {
            return Some(self.sequence);
        }
        let elapsed = monotonic_ns().saturating_sub(self.read_at);
        self.recent_release
            .filter(|(_, remaining)| elapsed < *remaining)
            .map(|(sequence, _)| sequence)
    }
}
fn field_ns(v: &serde_json::Value, key: &str) -> Result<u64, String> {
    v[key]
        .as_str()
        .ok_or_else(|| format!("missing decimal {key}"))?
        .parse()
        .map_err(|_| format!("invalid decimal {key}"))
}
fn human_sample(addr: SocketAddr) -> Result<HumanSample, String> {
    let start = monotonic_ns();
    let v = read_pico_state(addr)?;
    let end = monotonic_ns();
    human_sample_from_state(v, start, end)
}
fn human_sample_from_state(
    v: serde_json::Value,
    start: u64,
    end: u64,
) -> Result<HumanSample, String> {
    if end < start {
        return Err("pico_clock_regression".into());
    }
    if v["schema"] != "embodied.mocap.state/v2" || v["input_valid"] != true {
        return Err("pico_input_not_valid".into());
    }
    let s = &v["latest"];
    let now = field_ns(&v, "receiver_monotonic_ns")?;
    let verified = field_ns(s, "verified_at_receiver_ns")?;
    let age = field_ns(s, "sample_age_upper_ns")?
        .saturating_add(now.checked_sub(verified).ok_or("pico_clock_regression")?)
        .saturating_add(end - start);
    let kind = s["source_kind"]
        .as_str()
        .ok_or("pico_source_missing")?
        .to_string();
    // Older receiver states imply only the original strict five-point profile.
    let input_profile = match s.get("input_profile") {
        None => edge_core::mocap_v2::PROFILE.to_string(),
        Some(serde_json::Value::String(profile)) => profile.clone(),
        _ => return Err("pico_input_profile_invalid".into()),
    };
    for key in ["input_profile", "profile"] {
        if let Some(top) = v.get(key) {
            if top.as_str() != Some(input_profile.as_str()) {
                return Err("pico_input_profile_conflict".into());
            }
        }
    }
    if input_profile == edge_core::mocap_v2::PROFILE
        && s["point_origins"]
            .as_array()
            .is_some_and(|origins| origins.iter().any(|origin| origin == "sdk_estimated"))
    {
        return Err("pico_estimated_pelvis_requires_explicit_profile".into());
    }
    if !edge_core::mocap_v2::supported_profile(&input_profile) {
        return Err("pico_input_profile_unknown".into());
    }
    let remaining = if input_profile == edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME {
        0
    } else {
        field_ns(s, "valid_until_receiver_ns")?
            .checked_sub(now)
            .and_then(|x| x.checked_sub(end - start))
            .ok_or("pico_sample_expired")?
    };
    if input_profile == edge_core::mocap_v2::PROFILE_FOUR_POINT {
        let expected = serde_json::json!([
            "sdk_estimated",
            "ankle_tracker",
            "ankle_tracker",
            "controller",
            "controller"
        ]);
        if s["point_origins"] != expected {
            return Err("pico_four_point_provenance_missing".into());
        }
    }
    if input_profile == edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME {
        let expected_four = serde_json::json!(["sdk_estimated", "sdk_body", "sdk_body", "sdk_body", "sdk_body"]);
        let expected_five = serde_json::json!(["sdk_body", "sdk_body", "sdk_body", "sdk_body", "sdk_body"]);
        if v["sample_time_origin"] != "pc_sdk_callback"
            || v["point_tracking_verified"] != false
            || (s["point_origins"] != expected_four && s["point_origins"] != expected_five)
        {
            return Err("pico_pc_receive_time_provenance_missing".into());
        }
        if v["calibration_status"] != "verified" {
            return Err("pico_pc_receive_time_calibration_required".into());
        }
    }
    let mut pos = [[0.; 3]; 24];
    let mut rot = [[1., 0., 0., 0.]; 24];
    let slots: Vec<u8> = serde_json::from_value(s["slots"].clone()).map_err(|e| e.to_string())?;
    if slots != [0, 7, 8, 20, 21] {
        return Err("pico_anatomical_slots_mismatch".into());
    }
    let pp: [[f64; 3]; 5] =
        serde_json::from_value(s["positions_m"].clone()).map_err(|e| e.to_string())?;
    let qq: [[f64; 4]; 5] =
        serde_json::from_value(s["quaternions_wxyz"].clone()).map_err(|e| e.to_string())?;
    for (i, slot) in slots.iter().enumerate() {
        pos[*slot as usize] = pp[i].map(|x| x as f32);
        rot[*slot as usize] = qq[i].map(|x| x as f32);
    }
    let text = |key: &str| {
        s[key]
            .as_str()
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .ok_or_else(|| format!("missing pico identity {key}"))
    };
    let sequence = field_ns(s, "packet_sequence")?;
    let recent_release = (|| {
        let release = v.get("last_native_deadman_release")?;
        let release_sequence = field_ns(release, "packet_sequence").ok()?;
        let remaining = field_ns(release, "valid_until_receiver_ns").ok()?
            .checked_sub(now)?.checked_sub(end - start)?;
        (kind == "native" && release_sequence < sequence && remaining > 0)
            .then_some((release_sequence, remaining))
    })();
    Ok(HumanSample {
        binding: SourceBinding {
            input_profile: input_profile.clone(),
            source_id: text("source_id")?,
            device_id: text("device_id")?,
            stream_id: text("stream_id")?,
            calibration_id: text("calibration_id")?,
            calibration_hash: text("calibration_hash")?,
            calibration_epoch: field_ns(s, "calibration_epoch")?,
            kind: match kind.as_str() {
                "native" => SourceKind::Native,
                "replay" => SourceKind::Replay,
                "synthetic" => SourceKind::Synthetic,
                _ => return Err("unknown pico source kind".into()),
            },
        },
        kind,
        authorized: v["native_deadman_authorized"] == true,
        released: s["source_kind"] == "native"
            && v["native_deadman_authorized"] == false
            && s["native_deadman_released"] == true,
        recent_release,
        sequence,
        positions: pos,
        rotations: rot,
        age_ns: age,
        remaining_ns: remaining,
        read_at: end,
    })
}
/// Fixed path/loopback only. Response body bounded; no URL or proxy supplied by HTTP callers.
pub fn read_pico_state(addr: SocketAddr) -> Result<serde_json::Value, String> {
    if !addr.ip().is_loopback() {
        return Err("pico_state_requires_loopback".into());
    }
    let mut s =
        TcpStream::connect_timeout(&addr, Duration::from_millis(100)).map_err(|e| e.to_string())?;
    s.set_read_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    write!(
        s,
        "GET /v2/mocap/state HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"
    )
    .map_err(|e| e.to_string())?;
    let mut bytes = vec![];
    s.take(65537)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() > 65536 {
        return Err("pico_state_too_large".into());
    }
    let split = bytes
        .windows(4)
        .position(|s| s == b"\r\n\r\n")
        .ok_or("pico_http_invalid")?;
    if !bytes.starts_with(b"HTTP/1.1 200 ") {
        return Err("pico_state_http_error".into());
    }
    serde_json::from_slice(&bytes[split + 4..]).map_err(|e| e.to_string())
}

#[cfg(test)]
mod pico_profile_tests {
    use super::*;
    #[test]
    fn h1_entry_starts_at_the_published_pose_and_advances_only_on_receipts() {
        let mut entry = H1Entry::new([0.2; 22]);
        let goal = [1.2; 22];
        assert_eq!(entry.blend(goal), [0.2; 22]);
        assert_eq!(entry.blend(goal), [0.2; 22]);
        for _ in 0..15 {
            assert!(!entry.published());
        }
        assert!((entry.blend(goal)[0] - 0.7).abs() < 1e-6);
        for _ in 15..29 {
            assert!(!entry.published());
        }
        assert!(entry.published());
        assert_eq!(entry.blend(goal), goal);
    }
    #[test]
    fn standing_entry_blends_smoothly_from_origin_and_advances_only_on_receipts() {
        let mut entry = StandingEntry::new([0.1; 22]);
        let goal = [1.1; 22];
        assert_eq!(entry.blend(goal), [0.1; 22]);
        assert_eq!(entry.blend(goal), [0.1; 22]);
        for _ in 0..12 {
            assert!(!entry.published());
        }
        let mid = entry.blend(goal)[0];
        assert!(mid > 0.5 && mid < 0.7, "mid={mid}");
        for _ in 12..24 {
            assert!(!entry.published());
        }
        assert!(entry.published());
        assert_eq!(entry.blend(goal), goal);
    }

    fn state() -> serde_json::Value {
        serde_json::json!({"schema":"embodied.mocap.state/v2","input_valid":true,"native_deadman_authorized":true,"receiver_monotonic_ns":"1000","latest":{"source_kind":"native","source_id":"pico","device_id":"d","stream_id":"s","calibration_id":"c","calibration_hash":"hash","calibration_epoch":"1","packet_sequence":"1","verified_at_receiver_ns":"999","valid_until_receiver_ns":"90000000","sample_age_upper_ns":"1","slots":[0,7,8,20,21],"positions_m":[[0.,0.,1.],[0.,0.,0.],[0.,0.,0.],[0.,0.,1.],[0.,0.,1.]],"quaternions_wxyz":[[1.,0.,0.,0.],[1.,0.,0.,0.],[1.,0.,0.,0.],[1.,0.,0.,0.],[1.,0.,0.,0.]]}})
    }
    #[test]
    fn estimated_pelvis_requires_declared_origins_and_changes_binding() {
        let original = human_sample_from_state(state(), 10, 20).unwrap();
        let mut four = state();
        four["latest"]["input_profile"] = edge_core::mocap_v2::PROFILE_FOUR_POINT.into();
        assert!(human_sample_from_state(four.clone(), 10, 20).is_err());
        four["latest"]["point_origins"] = serde_json::json!([
            "sdk_estimated",
            "ankle_tracker",
            "ankle_tracker",
            "controller",
            "controller"
        ]);
        let new = human_sample_from_state(four.clone(), 10, 20).unwrap();
        assert_ne!(new.binding, original.binding);
        assert_eq!(
            new.binding.input_profile,
            edge_core::mocap_v2::PROFILE_FOUR_POINT
        );
        four["input_valid"] = false.into();
        assert!(human_sample_from_state(four.clone(), 10, 20).is_err());
        four["input_valid"] = true.into();
        four["latest"]["input_profile"] = "unknown".into();
        assert!(human_sample_from_state(four, 10, 20).is_err());
    }
    #[test]
    fn profile_type_and_top_level_conflicts_never_default_to_five_point() {
        for malformed in [
            serde_json::Value::Null,
            serde_json::json!(5),
            serde_json::json!(false),
        ] {
            let mut s = state();
            s["latest"]["input_profile"] = malformed;
            assert!(human_sample_from_state(s, 10, 20).is_err());
        }
        let mut s = state();
        s["input_profile"] = edge_core::mocap_v2::PROFILE_FOUR_POINT.into();
        assert!(human_sample_from_state(s, 10, 20).is_err());
        let mut s = state();
        s["latest"]["point_origins"] = serde_json::json!([
            "sdk_estimated",
            "ankle_tracker",
            "ankle_tracker",
            "controller",
            "controller"
        ]);
        assert!(human_sample_from_state(s, 10, 20).is_err());
    }
    #[test]
    fn pc_receive_time_h1_requires_matching_provenance_and_calibration() {
        let mut s = state();
        s["latest"]["input_profile"] = edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME.into();
        s["latest"]["point_origins"] = serde_json::json!([
            "sdk_estimated", "sdk_body", "sdk_body", "sdk_body", "sdk_body"
        ]);
        s["point_tracking_verified"] = false.into();
        s["calibration_status"] = "verified".into();
        assert!(human_sample_from_state(s.clone(), 10, 20).is_err());
        s["sample_time_origin"] = "pc_sdk_callback".into();
        let sample = human_sample_from_state(s.clone(), 10, 20).unwrap();
        assert_eq!(sample.binding.input_profile, edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME);
        s["latest"].as_object_mut().unwrap().remove("valid_until_receiver_ns");
        let sample = human_sample_from_state(s.clone(), 10, 100_000_010).unwrap();
        assert!(sample.is_fresh());
        let mut disconnected = s.clone();
        disconnected["input_valid"] = false.into();
        assert!(human_sample_from_state(disconnected, 10, 100_000_010).is_err());
        s["calibration_status"] = "draft_only".into();
        assert!(human_sample_from_state(s, 10, 20).is_err());
    }
    #[test]
    fn stale_or_replay_state_never_acquires_native_identity() {
        let mut s = state();
        s["latest"]["valid_until_receiver_ns"] = "1001".into();
        assert!(human_sample_from_state(s, 10, 20).is_err());
        let mut s = state();
        s["latest"]["source_kind"] = "replay".into();
        s["native_deadman_authorized"] = false.into();
        s["latest"]["native_deadman_released"] = true.into();
        let replay = human_sample_from_state(s, 10, 20).unwrap();
        assert_eq!(replay.binding.kind, SourceKind::Replay);
        assert!(!replay.authorized);
        assert!(!replay.released);
    }
    #[test]
    fn a_newer_pressed_frame_preserves_a_fresh_release_sequence() {
        let mut s = state();
        s["latest"]["packet_sequence"] = "3".into();
        s["last_native_deadman_release"] =
            serde_json::json!({"packet_sequence":"2","valid_until_receiver_ns":"90000000"});
        let start = monotonic_ns();
        let sample = human_sample_from_state(s.clone(), start, monotonic_ns()).unwrap();
        assert!(sample.authorized);
        assert!(!sample.released);
        assert_eq!(sample.release_sequence(), Some(2));
        s["last_native_deadman_release"]["valid_until_receiver_ns"] = "1000".into();
        let sample = human_sample_from_state(s, start, monotonic_ns()).unwrap();
        assert_eq!(sample.release_sequence(), None);
    }
}

#[cfg(test)]
mod readonly_runtime_tests {
    use super::*;
    pub(super) fn snapshot() -> Snapshot {
        Snapshot {
            active_adapter: "morphmimic".into(),
            available_models: vec![],
            model_artifacts: serde_json::Value::Null,
            collection: serde_json::Value::Null,
            pico_trigger_state: None,
            startup_validated: false,
            preview: serde_json::json!({"status":"waiting"}),
            connected: false,
            runtime_read_only: false,
            runtime_diagnostics: None,
            phase: "disarmed".into(),
            generation: 1,
            model_id: "model".into(),
            config_id: "config".into(),
            config_digest: "digest".into(),
            mode: Mode::Motion,
            selected_clip: None,
            clips: vec![],
            source_kind: "hardware".into(),
            reason: "runtime_not_connected".into(),
            published: 0,
            inference_ms: 0.,
            latest_inference: None,
            log_status: serde_json::json!({"healthy":true}),
            debug_trace: None,
            runtime_session: None,
            standing: StandingStatus::default(),
            rpent_state: None,
            rpent_task: None,
            lift_guard: None,
        }
    }
    #[test]
    fn authenticated_readonly_response_retains_diagnostics_and_blocks_execution_commands() {
        let mut s = snapshot();
        let diagnostics = serde_json::json!({"generated_at_ns":12,"joint_received_at_ns":10,"blockers":["sample_time_unverified"],"native":{"position":[0.1]}});
        let r = Response {
            prepared_binding: None,
            runtime_session: "real-readonly".into(),
            runtime_received_ns: 15,
            stop_confirmation_basis: None,
            read_only: true,
            diagnostics: Some(diagnostics.clone()),
            state: "read_only".into(),
            observation: None,
            receipt: None,
            stopped: false,
            error: None,
        };
        s.record_runtime_response(&r);
        assert!(s.connected && s.runtime_read_only);
        assert_eq!(s.runtime_session.as_deref(), Some("real-readonly"));
        assert_eq!(s.runtime_diagnostics, Some(diagnostics));
        assert_eq!(s.reason, "runtime_read_only");
        for command in [
            Command::Prepare { mode: Mode::Motion },
            Command::Start,
            Command::OperatorInput { held: true },
        ] {
            assert_eq!(
                s.execution_allowed(&command).unwrap_err(),
                "runtime_read_only"
            );
        }
        for command in [
            Command::Stop,
            Command::Cancel,
            Command::OperatorInput { held: false },
        ] {
            assert!(s.execution_allowed(&command).is_ok());
        }
        assert_eq!(s.published, 0);
        assert_eq!(s.phase, "disarmed");
        assert!(!r.stopped, "read-only link does not assert measured stop");
    }
    #[test]
    fn runtime_response_always_clears_stale_fault_phase_to_disarmed() {
        let response = Response {
            prepared_binding: None,
            runtime_session: "new-readonly-session".into(),
            runtime_received_ns: 20,
            stop_confirmation_basis: None,
            read_only: true,
            diagnostics: Some(serde_json::json!({"generated_at_ns":20,"blockers":[]})),
            state: "read_only".into(),
            observation: None,
            receipt: None,
            stopped: false,
            error: None,
        };
        let mut s = snapshot();
        s.runtime_read_only = true;
        s.phase = "fault".into();
        s.reason = "connection_reset".into();
        s.record_runtime_response(&response);
        assert!(s.connected && s.runtime_read_only);
        assert_eq!(s.phase, "disarmed");
        assert_eq!(s.reason, "runtime_read_only");
        assert_eq!(s.published, 0);
        let mut writable = snapshot();
        writable.phase = "fault".into();
        writable.record_runtime_response(&response);
        assert_eq!(writable.phase, "disarmed");
    }
    #[test]
    fn runtime_feedback_cache_is_single_writer_private_and_preserves_sdk_clocks() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!(
            "readonly-feedback-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("feedback.json");
        let cache = FeedbackCache::open(&path).unwrap();
        assert!(FeedbackCache::open(&path).is_err());
        let diagnostics = serde_json::json!({"generated_at_ns":10000,"joint_received_at_ns":7000,"imu_received_at_ns":9000,"sample_time_verified":false,"native":{"position":[0.1]},"blockers":["sample_time_unverified"]});
        cache.write(Some(&diagnostics), true, None).unwrap();
        let value: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(value["diagnostics"], diagnostics);
        assert_eq!(value["connected"], true);
        assert_eq!(value["motor_permission"], false);
        assert_eq!(
            std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
            0o600
        );
        drop(cache);
        let value: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(value["connected"], false);
        assert_eq!(value["diagnostics"], serde_json::Value::Null);
        assert_eq!(value["error"], "runtime_controller_stopped");
        std::fs::remove_file(&path).unwrap();
        std::fs::write(&path, "{}").unwrap();
        assert!(
            FeedbackCache::open(&path).is_err(),
            "unrelated/public file must not be replaced"
        );
        std::fs::remove_file(&path).unwrap();
        std::os::unix::fs::symlink(dir.join("missing"), &path).unwrap();
        assert!(
            FeedbackCache::open(&path).is_err(),
            "symlink must not be followed"
        );
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn writable_response_clears_readonly_capability_and_diagnostics() {
        let mut s = snapshot();
        s.runtime_read_only = true;
        s.reason = "runtime_read_only".into();
        let r = Response {
            prepared_binding: None,
            runtime_session: "mock".into(),
            runtime_received_ns: 15,
            stop_confirmation_basis: None,
            read_only: false,
            diagnostics: None,
            state: "disarmed".into(),
            observation: None,
            receipt: None,
            stopped: false,
            error: None,
        };
        s.record_runtime_response(&r);
        assert!(!s.runtime_read_only);
        assert!(s.runtime_diagnostics.is_none());
        assert!(s.reason.is_empty());
        assert!(s.execution_allowed(&Command::Start).is_ok());
    }
}

#[cfg(test)]
mod standing_control_tests {
    use super::*;
    fn response() -> Response {
        Response {
            prepared_binding: None,
            stop_confirmation_basis: None,
            read_only: false,
            diagnostics: None,
            runtime_session: "same-session".into(),
            runtime_received_ns: 20,
            state: "disarmed".into(),
            stopped: true,
            error: None,
            receipt: None,
            observation: Some(edge_core::execution_wire::Observation {
                runtime_session: "same-session".into(),
                sequence: 1,
                observed_at_ns: 19,
                source: SourceKind::Native,
                valid: true,
                q: [0.; 22],
                qd: [0.; 22],
                gyro: [0.; 3],
                pelvis_quaternion: [1., 0., 0., 0.],
                linear_acceleration: None,
                motor_effort: None,
                world_odometry: None,
            }),
        }
    }
    #[test]
    fn standing_continuation_requires_same_session_measured_stop_and_new_observation() {
        let pending = PendingStanding {
            kind: EntryKind::Neutral,
            runtime_session: "same-session".into(),
            expires_ns: 100,
        };
        let mut r = response();
        r.stopped = false;
        assert!(!pending.ready(&r, 30).unwrap());
        r.stopped = true;
        r.state = "stopping".into();
        assert!(!pending.ready(&r, 30).unwrap());
        r.state = "disarmed".into();
        assert!(pending.ready(&r, 30).unwrap());
        r.runtime_session = "restarted".into();
        assert!(pending.ready(&r, 30).is_err());
        r = response();
        r.observation = None;
        assert!(pending.ready(&r, 30).is_err());
        r = response();
        r.read_only = true;
        assert!(pending.ready(&r, 30).is_err());
        assert!(pending.ready(&response(), 100).is_err());
        r = response();
        r.state = "fault".into();
        r.stopped = false;
        assert!(pending.ready(&r, 30).is_err());
    }
    #[test]
    fn compatibility_stop_requires_original_and_current_trial_scope() {
        let strict = PendingStanding {
            kind: EntryKind::Neutral,
            runtime_session: "same-session".into(),
            expires_ns: 100,
        };
        let trial = PendingStanding {
            kind: EntryKind::SupervisedNeutral,
            runtime_session: "same-session".into(),
            expires_ns: 100,
        };
        let mut r = response();
        r.stop_confirmation_basis =
            Some(execution::StopConfirmationBasis::SdkPublicationCompatibility);
        assert!(strict.ready(&r, 30).is_err());
        assert!(trial.ready(&r, 30).is_err());
        r.diagnostics = Some(
            serde_json::json!({"execution_scope":{"kind":"supervised_standing_trial","allowed_task_ids":["standing_neutral"]}}),
        );
        assert!(trial.ready(&r, 30).unwrap());
        assert!(strict.ready(&r, 30).is_err());
        r.stop_confirmation_basis = Some(execution::StopConfirmationBasis::NoPublication);
        assert!(trial.ready(&r, 30).is_err());
        assert!(strict.ready(&r, 30).is_err());
        r.stop_confirmation_basis = Some(execution::StopConfirmationBasis::VerifiedMeasurement);
        assert!(trial.ready(&r, 30).is_err());
        r.diagnostics = None;
        assert!(strict.ready(&r, 30).unwrap());
        assert!(trial.ready(&r, 30).is_err());
    }
    #[test]
    fn supervised_scope_rejects_ordinary_motion_and_half_squat_commands() {
        let mut s = super::readonly_runtime_tests::snapshot();
        s.runtime_diagnostics = Some(serde_json::json!({"execution_scope":{
            "kind":"supervised_standing_trial", "allowed_task_ids":["standing_neutral"]
        }}));
        for command in [
            Command::Prepare { mode: Mode::Motion },
            Command::Prepare {
                mode: Mode::HumanH1,
            },
            Command::StandUp,
            Command::SwitchMode(Mode::HumanH1),
        ] {
            assert!(s.execution_allowed(&command).is_err());
        }
        assert!(s.execution_allowed(&Command::StopAndStand).is_ok());
        assert!(s.execution_allowed(&Command::Start).is_err());
        s.selected_clip = Some("standing_neutral".into());
        assert!(s.execution_allowed(&Command::Start).is_ok());
        s.runtime_diagnostics = None;
        assert!(s.execution_allowed(&Command::StandUp).is_ok());
    }
    #[test]
    fn trial_entry_requires_exact_authenticated_allowlist_and_lost_scope_is_rejected() {
        let mut s = super::readonly_runtime_tests::snapshot();
        assert!(matches!(
            s.standing_entry(EntryKind::Neutral).unwrap(),
            EntryKind::Neutral
        ));
        assert!(s.standing_entry(EntryKind::SupervisedNeutral).is_err());
        for ids in [
            serde_json::json!([]),
            serde_json::json!(["standing_half_squat"]),
            serde_json::json!(["standing_neutral", "ordinary_motion"]),
        ] {
            s.runtime_diagnostics = Some(
                serde_json::json!({"execution_scope":{"kind":"supervised_standing_trial","allowed_task_ids":ids}}),
            );
            assert!(s.standing_entry(EntryKind::Neutral).is_err());
        }
        s.runtime_diagnostics = Some(
            serde_json::json!({"execution_scope":{"kind":"supervised_standing_trial","allowed_task_ids":["standing_neutral"]}}),
        );
        assert!(matches!(
            s.standing_entry(EntryKind::Neutral).unwrap(),
            EntryKind::SupervisedNeutral
        ));
        assert!(s.standing_entry(EntryKind::HalfSquat).is_err());
    }
    #[test]
    fn hoisted_scope_keeps_trained_policy_entries_instead_of_sdk_preparation() {
        let mut s = super::readonly_runtime_tests::snapshot();
        s.runtime_diagnostics = Some(serde_json::json!({"execution_scope":{"kind":"hoisted_sdk"}}));
        assert!(matches!(
            s.standing_entry(EntryKind::HalfSquat).unwrap(),
            EntryKind::HalfSquat
        ));
        assert!(matches!(
            s.standing_entry(EntryKind::Neutral).unwrap(),
            EntryKind::Neutral
        ));
    }
    #[test]
    fn operational_and_hoisted_exact_profiles_enable_supported_standing_entry() {
        let hoisted_diag = serde_json::json!({
            "hardware_profile": "q1-hoisted-sdk-historical-v1",
            "execution_scope": {"kind": "hoisted_sdk"}
        });
        let operational_diag = serde_json::json!({
            "hardware_profile": "q1-operational-sdk-historical-v1",
            "execution_scope": {"kind": "operational_sdk"}
        });
        let trial_diag = serde_json::json!({
            "hardware_profile": "q1-supervised-standing-trial-v1",
            "execution_scope": {"kind": "supervised_standing_trial"}
        });
        assert!(supported_hoisted_entry(Some(&hoisted_diag), "q1-hoisted-sdk-historical-v1"));
        assert!(supported_hoisted_entry(Some(&operational_diag), "q1-operational-sdk-historical-v1"));
        assert!(!supported_hoisted_entry(Some(&operational_diag), "q1-hoisted-sdk-historical-v1"));
        assert!(!supported_hoisted_entry(Some(&hoisted_diag), "q1-operational-sdk-historical-v1"));
        assert!(!supported_hoisted_entry(Some(&trial_diag), "q1-operational-sdk-historical-v1"));
        assert!(!supported_hoisted_entry(None, "q1-operational-sdk-historical-v1"));
    }
    #[test]
    fn standing_commands_are_mutations_and_never_bypass_readonly_runtime() {
        let mut s = super::readonly_runtime_tests::snapshot();
        s.runtime_read_only = true;
        for c in [Command::PrepareStand, Command::StandUp, Command::StopAndStand] {
            assert_eq!(s.execution_allowed(&c).unwrap_err(), "runtime_read_only");
        }
    }
}

#[cfg(test)]
mod inference_telemetry_tests {
    use super::*;
    fn binding() -> Binding {
        Binding {
            robot_id: "q1".into(),
            hardware_profile: "fixture".into(),
            model_package: "model-real-id".into(),
            runtime_session: "runtime-session".into(),
            control_epoch: 7,
            task_id: "standing_neutral".into(),
            task_generation: 3,
            model_generation: 2,
            mode: Mode::Motion,
            source: None,
        }
    }
    #[test]
    fn allocated_epoch_is_adopted_but_identity_changes_are_rejected() {
        let original = binding();
        for changed in [false, true] {
            let result = prepare_allocated_binding(
                |request| {
                    let Request::PrepareNext { mut binding } = request else {
                        panic!("only allocated prepare")
                    };
                    binding.control_epoch = 1234;
                    if changed {
                        binding.task_id = "someone-else".into();
                    }
                    let mut response = Response {
                        prepared_binding: None,
                        read_only: false,
                        diagnostics: None,
                        runtime_session: String::new(),
                        runtime_received_ns: 1,
                        state: "ready".into(),
                        observation: None,
                        receipt: None,
                        stopped: false,
                        stop_confirmation_basis: None,
                        error: None,
                    };
                    response.runtime_session = binding.runtime_session.clone();
                    response.prepared_binding = Some(binding);
                    Ok(response)
                },
                original.clone(),
            );
            if changed {
                assert_eq!(
                    result.unwrap_err(),
                    "runtime_epoch_allocation_identity_mismatch"
                );
            } else {
                assert_eq!(result.unwrap().control_epoch, 1234);
            }
        }
    }
    #[test]
    fn fence_recovery_rejects_active_owner_and_requires_matching_fence() {
        let response = |state: &str, stopped| Response {
            prepared_binding: None,
            read_only: false,
            diagnostics: None,
            runtime_session: "runtime-session".into(),
            runtime_received_ns: 1,
            state: state.into(),
            observation: None,
            receipt: None,
            stopped,
            stop_confirmation_basis: None,
            error: None,
        };
        for state in ["running", "stopping", "prepared"] {
            let mut calls = 0;
            let result = fence_with_validated_rebind(
                |request| {
                    calls += 1;
                    match request {
                        Request::Fence { .. } => Err("fence_identity_mismatch".into()),
                        Request::Observe => Ok(response(state, false)),
                        _ => panic!("must not prepare over active owner"),
                    }
                },
                binding(),
            );
            assert_eq!(result.unwrap_err(), "fence_identity_mismatch");
            assert_eq!(calls, 2);
        }
        let mut calls = 0;
        let result = fence_with_validated_rebind(
            |request| {
                calls += 1;
                match (calls, request) {
                    (1, Request::Fence { .. }) => Err("fence_identity_mismatch".into()),
                    (2, Request::Observe) => Ok(response("disarmed", true)),
                    (3, Request::PrepareNext { mut binding }) => {
                        assert_eq!(binding.control_epoch, 1);
                        binding.control_epoch = 8;
                        let mut r = response("ready", false);
                        r.prepared_binding = Some(binding);
                        Ok(r)
                    }
                    (4, Request::Fence { binding: b }) => {
                        assert_eq!(b.control_epoch, 8);
                        Err("fence_identity_mismatch".into())
                    }
                    _ => panic!("unexpected request"),
                }
            },
            binding(),
        );
        assert_eq!(
            result.unwrap_err(),
            "fence_identity_mismatch",
            "never call mismatched fence success"
        );
        assert_eq!(calls, 4);
    }
    fn input() -> Input {
        Input {
            history: vec![0.25; 930],
            motion: vec![0.5; 670],
            human: vec![0.75; 2160],
            heading: vec![1.; 60],
            points: [false; 24],
            frames: [false; 10],
            heading_valid: false,
        }
    }
    #[test]
    fn flight_recorder_receives_complete_tensors_while_shared_snapshot_keeps_metadata() {
        let mut s = super::readonly_runtime_tests::snapshot();
        s.begin_inference(&binding(), 9, 11, &input(), &Default::default(), 100)
            .unwrap();
        s.record_inference_output(Some(&[0.2; 29]), Some(&[0.3; 22]), 120);
        let before = s.latest_inference.as_ref().unwrap();
        let tensor_address = before["inputs"]["obs_history"]["values"]
            .as_array()
            .unwrap()
            .as_ptr();
        let record = s.take_inference_audit_record().unwrap();
        assert_eq!(
            record["inputs"]["obs_history"]["values"]
                .as_array()
                .unwrap()
                .as_ptr(),
            tensor_address
        );
        assert_eq!(record["inputs"]["goal_human"]["values"][2159], 0.75);
        let shared = s.latest_inference.as_ref().unwrap();
        assert!(shared.get("inputs").is_none());
        for key in [
            "trace",
            "binding",
            "input_shapes",
            "raw_action_29",
            "native_goal_22_rad",
        ] {
            assert_eq!(shared[key], record[key]);
        }
        s.record_inference_error("sdk_rejected", 130);
        assert_eq!(
            s.latest_inference.as_ref().unwrap()["error"],
            "sdk_rejected"
        );
        assert_eq!(
            record["inputs"]["goal_motion"]["values"]
                .as_array()
                .unwrap()
                .len(),
            670
        );
    }
    #[test]
    fn full_inference_tensors_are_bounded_and_a_goal_is_never_a_publication_command() {
        let mut s = super::readonly_runtime_tests::snapshot();
        let constants = super::super::package::CONSTANTS
            .into_iter()
            .map(|(n, len)| (n.to_owned(), vec![0.125; len]))
            .collect();
        s.begin_inference(&binding(), 9, 11, &input(), &constants, 100)
            .unwrap();
        s.record_inference_output(Some(&[0.2; 29]), Some(&[0.3; 22]), 120);
        let v = s.latest_inference.as_ref().unwrap();
        assert_eq!(v["inputs"].as_object().unwrap().len(), 16);
        assert_eq!(
            v["inputs"]["obs_history"]["values"]
                .as_array()
                .unwrap()
                .len(),
            930
        );
        assert_eq!(v["inputs"]["goal_human"]["values"][2159], 0.75);
        assert_eq!(
            v["inputs"]["human_point_mask"]["shape"],
            serde_json::json!([1, 24])
        );
        assert_eq!(
            v["inputs"]["morph"]["values"].as_array().unwrap().len(),
            154
        );
        assert_eq!(v["raw_action_29"].as_array().unwrap().len(), 29);
        assert_eq!(v["native_goal_22_rad"].as_array().unwrap().len(), 22);
        assert!(v["publication_receipt"].is_null());
        assert_eq!(v["trace"]["target_sequence"], 9);
        assert_eq!(v["binding"]["task_id"], "standing_neutral");
        assert_eq!(v["inference_finished_at_ns"], 120);
        assert_eq!(v["trace"]["inference_sequence"], 9);
        assert_eq!(v["trace"]["model_package"], "model-real-id");
        assert_eq!(v["started_at_ns"], 100);
        assert_eq!(v["completed_at_ns"], 120);
        assert_eq!(v["status"], "completed");
        assert_eq!(v["mode"], "motion");
        assert_eq!(v["output_name"], "action_motion");
        assert_eq!(
            v["input_shapes"]["obs_history"],
            serde_json::json!([1, 930])
        );
        assert_eq!(v["native_goal22"].as_array().unwrap().len(), 22);
        assert!(serde_json::to_vec(v).unwrap().len() < 512 * 1024);
        s.record_inference_error("sdk_rejected", 130);
        let v = s.latest_inference.as_ref().unwrap();
        assert_eq!(v["error"], "sdk_rejected");
        assert_eq!(
            v["inputs"]["goal_motion"]["values"]
                .as_array()
                .unwrap()
                .len(),
            670
        );
        assert!(v["publication_receipt"].is_null());
    }
    #[test]
    fn supervised_command_audit_preserves_nonzero_raw_outputs_and_distinguishes_prepared_from_published(
    ) {
        let mut s = super::readonly_runtime_tests::snapshot();
        s.begin_inference(&binding(), 9, 11, &input(), &Default::default(), 100)
            .unwrap();
        s.record_inference_output(Some(&[0.75; 29]), Some(&[1.75; 22]), 120);
        s.record_native_application(&[0.05; 22], true).unwrap();
        let record = s.latest_inference.as_ref().unwrap();
        assert_eq!(
            record["raw_action_29"],
            serde_json::json!(vec![0.75f32; 29])
        );
        assert_eq!(
            record["native_goal_22_rad"],
            serde_json::json!(vec![1.75f32; 22])
        );
        assert_eq!(
            record["applied_native_target_22_rad"],
            serde_json::json!(vec![0.05f32; 22])
        );
        assert_eq!(
            record["command_conversion"]["basis"],
            "supervised_neutral_trajectory"
        );
        assert_eq!(
            record["command_conversion"]["raw_policy_output_applied"],
            false
        );
        assert_eq!(
            record["command_conversion"]["raw_onnx_output_verified"],
            false
        );
        assert_eq!(
            record["command_conversion"]["application_stage"],
            "prepared_command"
        );
        assert!(record["publication_receipt"].is_null());
        let receipt = execution::Receipt {
            version: 3,
            binding: binding(),
            sequence: 9,
            stage: execution::ReceiptStage::SdkPublished,
            at_ns: 125,
            commanded_native: Some([0.05; 22]),
        };
        s.record_publication_receipt(&receipt, 130).unwrap();
        assert_eq!(
            s.latest_inference.as_ref().unwrap()["command_conversion"]["application_stage"],
            "sdk_published"
        );
    }
    #[test]
    fn inference_error_without_output_keeps_real_inputs_and_receipt_is_recorded_separately() {
        let mut s = super::readonly_runtime_tests::snapshot();
        s.begin_inference(&binding(), 9, 11, &input(), &Default::default(), 100)
            .unwrap();
        s.record_inference_error("infer_failed", 120);
        let v = s.latest_inference.as_ref().unwrap();
        assert_eq!(v["error"], "infer_failed");
        assert_eq!(v["status"], "error");
        assert_eq!(v["completed_at_ns"], 120);
        assert!(v["raw_action_29"].is_null());
        assert!(v["native_goal_22_rad"].is_null());
        let receipt = execution::Receipt {
            version: 3,
            binding: binding(),
            sequence: 9,
            stage: execution::ReceiptStage::SdkPublished,
            at_ns: 125,
            commanded_native: Some([0.4; 22]),
        };
        s.record_publication_receipt(&receipt, 130).unwrap();
        let v = s.latest_inference.as_ref().unwrap();
        assert_eq!(
            v["publication_receipt"]["commanded_native"][0],
            serde_json::json!(0.4f32)
        );
        assert!(v["native_goal_22_rad"].is_null());
        assert_eq!(v["device_reported"], false);
        let mut wrong = receipt;
        wrong.sequence = 10;
        assert!(s.record_publication_receipt(&wrong, 140).is_err());
    }
    #[test]
    fn complete_worst_case_float_inputs_are_written_without_the_old_64k_limit() {
        let mut s = super::readonly_runtime_tests::snapshot();
        let mut i = input();
        for values in [&mut i.history, &mut i.motion, &mut i.human, &mut i.heading] {
            values.fill(f32::MAX);
        }
        let constants = super::super::package::CONSTANTS
            .into_iter()
            .map(|(name, len)| (name.to_owned(), vec![f32::MAX; len]))
            .collect();
        s.begin_inference(&binding(), 9, 11, &i, &constants, 100)
            .unwrap();
        s.record_inference_output(Some(&[f32::MAX; 29]), Some(&[f32::MAX; 22]), 120);
        let record = s.latest_inference.as_ref().unwrap();
        let bytes = serde_json::to_vec(record).unwrap();
        assert!(bytes.len() > 65536);
        assert!(bytes.len() < 512 * 1024);
        let root =
            std::env::temp_dir().join(format!("policy-full-tensor-{:016x}", rand::random::<u64>()));
        std::fs::create_dir(&root).unwrap();
        {
            let j = open_policy_journal(&root.join("flight")).unwrap();
            j.record(record.clone()).unwrap();
        }
        let session = std::fs::read_dir(&root)
            .unwrap()
            .filter_map(Result::ok)
            .find(|p| p.file_type().unwrap().is_dir())
            .unwrap();
        let line = std::fs::read(session.path().join("part-00000000000000000000.jsonl")).unwrap();
        let saved: serde_json::Value = serde_json::from_slice(&line).unwrap();
        let saved_history: Vec<f32> =
            serde_json::from_value(saved["inputs"]["obs_history"]["values"].clone()).unwrap();
        assert_eq!(saved_history[929].to_bits(), f32::MAX.to_bits());
        assert_eq!(
            saved["inputs"]["morph"]["values"].as_array().unwrap().len(),
            154
        );
        assert_eq!(saved["raw_action_29"].as_array().unwrap().len(), 29);
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn policy_journal_uses_one_namespace_across_restarts_and_exposes_health() {
        let root =
            std::env::temp_dir().join(format!("policy-flight-{:016x}", rand::random::<u64>()));
        std::fs::create_dir(&root).unwrap();
        let path = root.join("fixed");
        {
            let j = open_policy_journal(&path).unwrap();
            j.record(serde_json::json!({"inference":"first"})).unwrap();
            assert_eq!(j.status()["healthy"], true);
            assert!(open_policy_journal(&path).is_err());
        }
        {
            let j = open_policy_journal(&path).unwrap();
            assert_eq!(j.status()["namespace_sessions"], 2);
        }
        let retained = std::fs::read_dir(&root)
            .unwrap()
            .filter_map(Result::ok)
            .filter(|p| p.file_type().unwrap().is_dir())
            .count();
        assert_eq!(retained, 2);
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn full_inputs_remain_in_journal_while_published_snapshot_is_compact_after_success_or_failure()
    {
        for failed in [false, true] {
            let mut snapshot = super::readonly_runtime_tests::snapshot();
            snapshot
                .begin_inference(&binding(), 9, 11, &input(), &Default::default(), 100)
                .unwrap();
            if failed {
                snapshot.record_inference_error("infer_failed", 120);
            } else {
                snapshot.record_inference_output(Some(&[0.2; 29]), Some(&[0.3; 22]), 120);
            }
            let root =
                std::env::temp_dir().join(format!("policy-compact-{:016x}", rand::random::<u64>()));
            std::fs::create_dir(&root).unwrap();
            {
                let journal = open_policy_journal(&root.join("flight")).unwrap();
                journal
                    .record(snapshot.latest_inference.as_ref().unwrap().clone())
                    .unwrap();
            }
            snapshot.compact_inference_for_publish();
            let public = snapshot.latest_inference.as_ref().unwrap();
            assert!(public.get("inputs").is_none());
            assert_eq!(
                public["input_shapes"]["obs_history"],
                serde_json::json!([1, 930])
            );
            assert_eq!(public["status"], if failed { "error" } else { "completed" });
            let session = std::fs::read_dir(&root)
                .unwrap()
                .filter_map(Result::ok)
                .find(|p| p.file_type().unwrap().is_dir())
                .unwrap();
            let bytes =
                std::fs::read(session.path().join("part-00000000000000000000.jsonl")).unwrap();
            let logged: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
            assert_eq!(
                logged["inputs"]["obs_history"]["values"]
                    .as_array()
                    .unwrap()
                    .len(),
                930
            );
            assert_eq!(logged["inputs"]["goal_human"]["values"][2159], 0.75);
            assert_eq!(
                logged["trace"]["inference_sequence"],
                public["trace"]["inference_sequence"]
            );
            snapshot.compact_inference_for_publish();
            assert!(snapshot.latest_inference.unwrap().get("inputs").is_none());
            std::fs::remove_dir_all(root).unwrap();
        }
    }
    #[test]
    fn snapshot_declares_inference_and_bounded_log_health_without_claiming_a_command() {
        let snapshot = super::readonly_runtime_tests::snapshot();
        let value = serde_json::to_value(snapshot).unwrap();
        assert!(
            value.get("latest_inference").is_some(),
            "latest inference field missing"
        );
        assert!(
            value.get("log_status").is_some(),
            "audit health field missing"
        );
        assert!(value["latest_inference"].is_null());
    }
}

#[cfg(test)]
mod operator_audit_tests {
    use super::*;
    struct DispatchFixture {
        snap: Snapshot,
        audit: Journal,
        executed: usize,
        stopped: usize,
        reject: bool,
        fail_during_execute: bool,
    }
    impl OperatorDispatch for DispatchFixture {
        fn dispatch_snapshot(&self) -> &Snapshot {
            &self.snap
        }
        fn dispatch_audit(&self) -> &Journal {
            &self.audit
        }
        fn dispatch_execute(&mut self, _: Command, _: std::time::Instant) -> Result<(), String> {
            self.executed += 1;
            if self.fail_during_execute {
                self.audit
                    .record(serde_json::json!({"too_large":"x".repeat(512*1024)}))
                    .unwrap();
                let until = std::time::Instant::now() + Duration::from_secs(1);
                while self.audit.check().is_ok() && std::time::Instant::now() < until {
                    std::thread::yield_now();
                }
                assert!(self.audit.check().is_err());
            }
            if self.reject {
                Err("runtime_read_only".into())
            } else {
                Ok(())
            }
        }
        fn dispatch_log_fault(&mut self, error: &str) {
            self.stopped += 1;
            self.snap.phase = "fault".into();
            self.snap.reason = error.into();
        }
    }
    fn fixture() -> (PathBuf, DispatchFixture) {
        let root = std::env::temp_dir().join(format!(
            "policy-operator-audit-{:016x}",
            rand::random::<u64>()
        ));
        std::fs::create_dir(&root).unwrap();
        let f = DispatchFixture {
            snap: super::readonly_runtime_tests::snapshot(),
            audit: Journal::open_rotating(&root.join("flight"), 64 * 1024 * 1024, 4).unwrap(),
            executed: 0,
            stopped: 0,
            reject: false,
            fail_during_execute: false,
        };
        (root, f)
    }
    fn records(root: &std::path::Path) -> Vec<serde_json::Value> {
        let session = std::fs::read_dir(root)
            .unwrap()
            .filter_map(Result::ok)
            .find(|e| e.file_type().unwrap().is_dir())
            .unwrap();
        let text = std::fs::read_to_string(session.path().join("part-00000000000000000000.jsonl"))
            .unwrap();
        text.lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect()
    }
    #[test]
    fn real_dispatch_records_startup_requests_and_actual_accept_or_reject_without_secrets() {
        let (root, mut f) = fixture();
        f.audit
            .record(startup_audit_record(
                &f.snap,
                "model-sha",
                "source-manifest",
                100,
            ))
            .unwrap();
        audited_operator_dispatch(&mut f, 1, Command::Start, std::time::Instant::now(), None).unwrap();
        f.reject = true;
        assert!(
            audited_operator_dispatch(&mut f, 1, Command::StandUp, std::time::Instant::now(), None)
                .is_err()
        );
        assert_eq!(f.executed, 2);
        drop(f);
        let rows = records(&root);
        assert_eq!(rows.len(), 5);
        assert_eq!(rows[0]["kind"], "startup");
        assert_eq!(rows[0]["warmup_completed"], true);
        assert_eq!(rows[0]["policy_inference_count"], 0);
        assert_eq!(rows[0]["sdk_publication_count"], 0);
        assert_eq!(rows[0]["model_sha256"], "model-sha");
        assert_eq!(rows[0]["source_manifest_sha256"], "source-manifest");
        assert_eq!(rows[1]["kind"], "operator_command_requested");
        assert_eq!(rows[1]["command"]["kind"], "start");
        assert_eq!(rows[2]["result"], "accepted");
        assert_eq!(rows[4]["result"], "rejected");
        assert_eq!(rows[4]["error"], "runtime_read_only");
        assert!(rows.iter().all(|r| r.get("config").is_none()
            && r.get("key").is_none()
            && r.get("token").is_none()));
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn queued_expired_and_stale_generation_are_audited_without_executing() {
        let (root, mut f) = fixture();
        assert!(
            audited_operator_dispatch(&mut f, 0, Command::Start, std::time::Instant::now(), None)
                .is_err()
        );
        assert!(audited_operator_dispatch(
            &mut f,
            1,
            Command::Start,
            std::time::Instant::now() - Duration::from_millis(201),
            None,
        )
        .is_err());
        assert_eq!(f.executed, 0);
        drop(f);
        let rows = records(&root);
        assert_eq!(rows.len(), 4);
        assert_eq!(rows[1]["error"], "stale_control_generation");
        assert_eq!(rows[3]["error"], "control_request_expired_in_queue");
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn failed_request_audit_never_executes_and_faults_the_worker() {
        let (root, mut f) = fixture();
        let tiny = Journal::open(&root.join("tiny"), 1).unwrap();
        tiny.record(serde_json::json!({"force_writer_failure":true}))
            .unwrap();
        let until = std::time::Instant::now() + Duration::from_secs(1);
        while tiny.check().is_ok() && std::time::Instant::now() < until {
            std::thread::yield_now();
        }
        assert!(tiny.check().is_err());
        f.audit = tiny;
        assert!(
            audited_operator_dispatch(&mut f, 1, Command::Start, std::time::Instant::now(), None)
                .is_err()
        );
        assert_eq!(f.executed, 0);
        assert_eq!(f.stopped, 1);
        assert_eq!(f.snap.phase, "fault");
        drop(f);
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn failed_result_audit_reports_fault_and_requests_stop_after_actual_execution() {
        let (root, mut f) = fixture();
        f.fail_during_execute = true;
        let error = audited_operator_dispatch(&mut f, 1, Command::Start, std::time::Instant::now(), None)
            .err()
            .unwrap();
        assert!(error.starts_with("operator_result_audit_failed:"));
        assert_eq!(f.executed, 1);
        assert_eq!(f.stopped, 1);
        assert_eq!(f.snap.phase, "fault");
        assert_eq!(f.audit.status()["healthy"], false);
        drop(f);
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn operational_log_failure_does_not_stop_operator_dispatch() {
        let (root, mut f) = fixture();
        f.audit = Journal::open_operational_rotating(&root.join("operational"), 1, 2).unwrap();
        f.audit
            .record(serde_json::json!({"force":"writer_failure"}))
            .unwrap();
        let until = std::time::Instant::now() + Duration::from_secs(1);
        while f.audit.status()["healthy"] != false && std::time::Instant::now() < until {
            std::thread::yield_now();
        }
        assert_eq!(f.audit.status()["healthy"], false);
        audited_operator_dispatch(&mut f, 1, Command::Start, std::time::Instant::now(), None).unwrap();
        assert_eq!(f.executed, 1);
        assert_eq!(f.stopped, 0);
        drop(f);
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn session_record_only_changes_when_connection_or_runtime_session_changes() {
        let mut s = super::readonly_runtime_tests::snapshot();
        let r = Response {
            prepared_binding: None,
            runtime_session: "r1".into(),
            runtime_received_ns: 10,
            stop_confirmation_basis: None,
            read_only: true,
            diagnostics: None,
            state: "read_only".into(),
            observation: None,
            receipt: None,
            stopped: false,
            error: None,
        };
        assert!(runtime_connection_audit_record(&s, &r, 100).is_some());
        s.record_runtime_response(&r);
        assert!(runtime_connection_audit_record(&s, &r, 101).is_none());
        let mut next = r;
        next.runtime_session = "r2".into();
        assert!(runtime_connection_audit_record(&s, &next, 102).is_some());
    }
}

fn mode_is_human(mode: &ModelMode) -> bool {
    matches!(mode, ModelMode::HumanH1)
}

fn next_preview_deadline(previous: u64, now: u64) -> u64 {
    if previous == 0 || now.saturating_sub(previous) >= 20_000_000 {
        now.saturating_add(20_000_000)
    } else {
        previous.saturating_add(20_000_000)
    }
}
#[cfg(test)]
mod preview_schedule_tests {
    #[test]
    fn holds_phase_without_catchup_bursts() {
        assert_eq!(
            super::next_preview_deadline(20_000_000, 21_000_000),
            40_000_000
        );
        assert_eq!(
            super::next_preview_deadline(20_000_000, 65_000_000),
            85_000_000
        );
    }
}

fn load_validation_preview(p: &Package) -> Result<Vec<Input>, String> {
    use ndarray::Array2;
    use ndarray_npy::NpzReader;
    let mut z = NpzReader::new(
        std::fs::File::open(p.verified_file("validation/q1-parity-inputs.npz")?)
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let h: Array2<f32> = z.by_name("obs_history").map_err(|e| e.to_string())?;
    let m: Array2<f32> = z.by_name("goal_motion").map_err(|e| e.to_string())?;
    if h.shape() != [4, 930] || m.shape() != [4, 670] {
        return Err("invalid_validation_preview_shape".into());
    }
    (0..4)
        .map(|i| {
            let input = Input {
                history: h.row(i).to_vec(),
                motion: m.row(i).to_vec(),
                human: vec![0.; 2160],
                heading: vec![0.; 60],
                points: [false; 24],
                frames: [false; 10],
                heading_valid: false,
            };
            input.validate()?;
            Ok(input)
        })
        .collect()
}

fn compact_clip_window(clip:&Clip,command_frame:usize)->Result<([super::features::MotionFrame;4],usize),String>{
 if clip.frames.is_empty(){return Err("motion_reference_empty".into());}
 let current=super::compact::feedback_frame(command_frame,0).min(clip.frames.len()-1);
 Ok((std::array::from_fn(|i|clip.frames[(current+i).min(clip.frames.len()-1)].clone()),clip.frames.len()-1-current))
}
fn record_compact_feedback(snap:&mut Snapshot,feedback:&[f32;160],provenance:&serde_json::Value)->Result<(),String>{
 let record=snap.latest_inference.as_mut().ok_or("compact_inference_audit_missing")?;
 let human=record["model_role"]=="human_h1";
 let keep=if human {vec!["obs_history","goal_human","human_heading","ref_feedback"]}else{vec!["obs_history","goal_motion","ref_feedback"]};
 if let Some(inputs) = record.get_mut("inputs").and_then(|v| v.as_object_mut()) {
  inputs.insert("ref_feedback".into(), serde_json::json!({"shape":[1,160],"dtype":"float32","values":feedback.to_vec()}));
  inputs.retain(|name,_|keep.contains(&name.as_str()));
 }
 if let Some(shapes) = record.get_mut("input_shapes").and_then(|v| v.as_object_mut()) {
  shapes.insert("ref_feedback".into(), serde_json::json!([1,160]));
  shapes.retain(|name,_|keep.contains(&name.as_str()));
 }
 record["ref_feedback_source"]=provenance.clone();
 record["input_contract"]="mimic-compact-ref-feedback/v1".into();
 record["normalization_and_masks"]="frozen_in_graph".into();Ok(())
}

#[derive(Clone, Debug)]
struct WalkHoldState {
    clip_name: String,
    held: bool,
    exiting: bool,
    acc_pos_xy: [f32; 2],
    acc_yaw: [f32; 4],
}

fn walk_transform_frame(
    f: &super::features::MotionFrame,
    acc_xy: [f32; 2],
    acc_yaw: [f32; 4],
) -> Result<super::features::MotionFrame, String> {
    use super::features::{mul, rotate, unit};
    let rp = rotate(acc_yaw, f.pelvis_position);
    let ra = rotate(acc_yaw, f.anchor_position);
    Ok(super::features::MotionFrame {
        q: f.q,
        qd: f.qd,
        pelvis_position: [acc_xy[0] + rp[0], acc_xy[1] + rp[1], f.pelvis_position[2]],
        pelvis_quaternion: unit(mul(acc_yaw, f.pelvis_quaternion))?,
        anchor_position: [acc_xy[0] + ra[0], acc_xy[1] + ra[1], f.anchor_position[2]],
        anchor_quaternion: unit(mul(acc_yaw, f.anchor_quaternion))?,
    })
}

fn walk_advance_wrap(
    acc_xy: [f32; 2],
    acc_yaw: [f32; 4],
    f_start: &super::features::MotionFrame,
    f_end: &super::features::MotionFrame,
) -> Result<([f32; 2], [f32; 4]), String> {
    use super::features::{inv, mul, rotate, unit, yaw};
    let q_cycle = unit(mul(
        yaw(f_end.pelvis_quaternion)?,
        inv(yaw(f_start.pelvis_quaternion)?),
    ))?;
    let end_rot = rotate(acc_yaw, f_end.pelvis_position);
    let end_world_x = acc_xy[0] + end_rot[0];
    let end_world_y = acc_xy[1] + end_rot[1];
    let new_yaw = unit(mul(acc_yaw, q_cycle))?;
    let start_rot = rotate(new_yaw, f_start.pelvis_position);
    Ok(([end_world_x - start_rot[0], end_world_y - start_rot[1]], new_yaw))
}

fn walk_lookahead_frames(
    clip: &Clip,
    ww: &super::reference::WalkWindow,
    start_frame: usize,
    state: &WalkHoldState,
    count: usize,
) -> Result<Vec<super::features::MotionFrame>, String> {
    if clip.frames.is_empty() {
        return Err("motion_reference_empty".into());
    }
    let last_idx = clip.frames.len() - 1;
    let mut idx = start_frame.min(last_idx);
    let mut xy = state.acc_pos_xy;
    let mut yq = state.acc_yaw;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(walk_transform_frame(&clip.frames[idx], xy, yq)?);
        if ww.loopable && state.held && !state.exiting && idx + 1 == ww.loop_end {
            let (nx, ny) = walk_advance_wrap(
                xy,
                yq,
                &clip.frames[ww.loop_start],
                &clip.frames[ww.loop_end],
            )?;
            xy = nx;
            yq = ny;
            idx = ww.loop_start;
        } else if !ww.loopable && state.held && !state.exiting && idx == last_idx {
            let (nx, ny) = walk_advance_wrap(
                xy,
                yq,
                &clip.frames[ww.entry_start],
                &clip.frames[last_idx],
            )?;
            xy = nx;
            yq = ny;
            idx = ww.entry_start;
        } else if idx < last_idx {
            idx += 1;
        }
    }
    Ok(out)
}

#[cfg(test)]
mod walk_hold_tests {
    use super::*;
    use super::super::features::MotionFrame;
    use super::super::reference::WalkWindow;

    #[test]
    fn walk_loop_wrap_accumulates_planar_pose_with_zero_seam_jump() {
        let mut frames = Vec::new();
        // 10 frames: linear forward walk +0.05 m/frame, slight yaw +0.02 rad/frame
        // Loop [2..6]: frame 2 and frame 6 share identical q/qd and z, differ by (0.20 m, +0.08 rad).
        for i in 0..10 {
            let x = i as f32 * 0.05;
            let yaw_rad = i as f32 * 0.02;
            let q = [(0.5 * yaw_rad).cos(), 0.0, 0.0, (0.5 * yaw_rad).sin()];
            let mut j = [0.0f32; 29];
            j[0] = ((i - 2) as f32 * std::f32::consts::PI * 0.5).sin();
            frames.push(MotionFrame {
                q: j,
                qd: [0.0; 29],
                pelvis_position: [x, 0.0, 0.42],
                pelvis_quaternion: q,
                anchor_position: [x, 0.0, 0.55],
                anchor_quaternion: q,
            });
        }
        let clip = Clip {
            name: "walk_forward".into(),
            frames,
            walk_window: Some(WalkWindow {
                entry_start: 1,
                loop_start: 2,
                loop_end: 6,
                loopable: true,
            }),
        };
        let ww = clip.walk_window.as_ref().unwrap();
        let st = WalkHoldState {
            clip_name: "walk_forward".into(),
            held: true,
            exiting: false,
            acc_pos_xy: [0.0, 0.0],
            acc_yaw: [1.0, 0.0, 0.0, 0.0],
        };
        // Starting at frame 4 (2 frames before loop_end=6):
        // step 0 -> frame 4, step 1 -> frame 5, step 2 -> wraps to frame 2 (must match frame 6 pos/quat!)
        let win = walk_lookahead_frames(&clip, ww, 4, &st, 6).unwrap();
        let ref_end = &clip.frames[6];
        assert!((win[2].pelvis_position[0] - ref_end.pelvis_position[0]).abs() < 1e-5);
        assert!((win[2].pelvis_position[1] - ref_end.pelvis_position[1]).abs() < 1e-5);
        assert!((win[2].pelvis_position[2] - ref_end.pelvis_position[2]).abs() < 1e-5);
        for k in 0..4 {
            assert!((win[2].pelvis_quaternion[k] - ref_end.pelvis_quaternion[k]).abs() < 1e-5);
        }
        // When exiting=true, it must NOT wrap and must continue cleanly to frame 9.
        let exiting = WalkHoldState {
            held: false,
            exiting: true,
            ..st
        };
        let exit_win = walk_lookahead_frames(&clip, ww, 4, &exiting, 6).unwrap();
        assert!((exit_win[5].pelvis_position[0] - clip.frames[9].pelvis_position[0]).abs() < 1e-5);
    }
}

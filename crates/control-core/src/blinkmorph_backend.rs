//! Adapter from the uniform operator API to the sole policy worker.
use crate::blinkmorph::*;
use edge_core::execution::Mode as ExecutionMode;
use policy_runner::adapters::blinkmorph::service::{self, Controller};
pub struct PolicyBackend {
    controller: Controller,
}
impl PolicyBackend {
    pub fn new(controller: Controller) -> Self {
        Self { controller }
    }
}
fn mode(m: Mode) -> ExecutionMode {
    match m {
        Mode::Motion => ExecutionMode::Motion,
        Mode::HumanH1 => ExecutionMode::HumanH1,
    }
}
fn public_mode(m: ExecutionMode) -> Mode {
    match m {
        ExecutionMode::Motion => Mode::Motion,
        ExecutionMode::HumanH1 => Mode::HumanH1,
    }
}
/// Tensor payloads stay in the bounded flight recorder, not the 5 Hz state API.
fn public_inference(value: serde_json::Value) -> serde_json::Value {
    let mut output = serde_json::Map::new();
    for key in [
        "trace",
        "model_artifact",
        "model_role",
        "collection_id",
        "mode",
        "status",
        "started_at_ns",
        "completed_at_ns",
        "inference_ms",
        "observation_age_ms",
        "queue_wait_ms",
        "input_shapes",
        "output_name",
        "raw_action_29",
        "native_goal_22_rad",
        "published",
        "error",
        "publication_receipt",
    ] {
        if let Some(field) = value.get(key) {
            output.insert(key.to_string(), field.clone());
        }
    }
    serde_json::Value::Object(output)
}
fn public_snapshot(s: service::Snapshot) -> BackendSnapshot {
    let mut blockers = Vec::new();
    if !s.reason.is_empty() {
        blockers.push(s.reason.clone());
    }
    if let Some(diagnostics) = &s.runtime_diagnostics {
        for field in ["blockers", "reasons"] {
            if let Some(reasons) = diagnostics[field].as_array() {
                for reason in reasons.iter().filter_map(serde_json::Value::as_str) {
                    if !blockers.iter().any(|existing| existing == reason) {
                        blockers.push(reason.to_string());
                    }
                }
            }
        }
    }
    if blockers.is_empty() {
        blockers.push("Candidate motions require matching runtime qualification; no physical completion asserted".into());
    }
    BackendSnapshot {
        latest_inference: s.latest_inference.map(public_inference),
        log_status: s.log_status,
        metrics: serde_json::json!({"published":s.published,"inference_ms":s.inference_ms,"model_artifacts":s.model_artifacts,"collection":s.collection,"pico_trigger_state":s.pico_trigger_state}),
        standing: serde_json::to_value(&s.standing).unwrap_or(serde_json::Value::Null),
        connected: s.connected,
        runtime_read_only: s.runtime_read_only,
        execution_available: s.connected && !s.runtime_read_only,
        runtime_diagnostics: s.runtime_diagnostics,
        phase: s.phase,
        generation: s.generation,
        models: vec![Model {
            id: s.model_id.clone(),
            available: true,
            reason: None,
        }],
        motion_clips: s
            .clips
            .iter()
            .map(|id| MotionClip {
                id: id.clone(),
                label: id.clone(),
                available: true,
            })
            .collect(),
        verified_configs: vec![VerifiedConfig {
            id: s.config_id.clone(),
            model_id: s.model_id.clone(),
            valid: true,
            digest: s.config_digest,
            reason: Some(
                "Validated software configuration; execution qualification is owned by runtime"
                    .into(),
            ),
        }],
        selected_model: Some(s.model_id),
        mode: Some(public_mode(s.mode)),
        config_id: Some(s.config_id),
        task: s.selected_clip,
        source: SourceDiagnostics {
            kind: s.source_kind,
            connected: s.connected,
            device_id: None,
            stream_id: s.runtime_session,
            receive_age_ms: None,
            reasons: vec![
                "Robot runtime diagnostics; PICO source quality is available at /v2/mocap/state"
                    .into(),
            ],
        },
        blockers,
    }
}
impl ControlBackend for PolicyBackend {
    fn snapshot(&mut self) -> BackendSnapshot {
        public_snapshot(self.controller.snapshot())
    }
    fn command(&mut self, generation: u64, c: ControlCommand) -> Result<BackendReceipt, String> {
        self.command_received(generation, c, std::time::Instant::now())
    }
    fn command_received(
        &mut self,
        generation: u64,
        c: ControlCommand,
        received: std::time::Instant,
    ) -> Result<BackendReceipt, String> {
        let s = self.controller.snapshot();
        let c = match c {
            ControlCommand::Prepare {
                model_id,
                mode: m,
                config_id,
            } => {
                if model_id != s.model_id || config_id != s.config_id {
                    return Err("model_or_configuration_mismatch".into());
                }
                service::Command::Prepare { mode: mode(m) }
            }
            ControlCommand::SelectMotion { clip_id } => service::Command::SelectMotion(clip_id),
            ControlCommand::StartCollection { task_name } => service::Command::StartCollection { task_name },
            ControlCommand::StopCollection => service::Command::StopCollection,
            ControlCommand::Start => service::Command::Start,
            ControlCommand::Preview => return Err("preview_task_not_supported_by_provider".into()),
            ControlCommand::OperatorInput { held, .. } => service::Command::OperatorInput { held },
            ControlCommand::Stop => service::Command::Stop,
            ControlCommand::Cancel => service::Command::Cancel,
            ControlCommand::PrepareStand { .. } => service::Command::PrepareStand,
            ControlCommand::StandUp { .. } => service::Command::StandUp,
            ControlCommand::StopAndStand { .. } => service::Command::StopAndStand,
            ControlCommand::SwitchMode { mode: m } => service::Command::SwitchMode(mode(m)),
            ControlCommand::SelectModel { model_id } => service::Command::SelectModel(model_id),
            ControlCommand::SetVelocity { vx_mm_s, wz_mrad_s } => {
                service::Command::SetVelocity { vx_mm_s, wz_mrad_s }
            }
        };
        let s = self.controller.command_received(generation, c, received)?;
        Ok(BackendReceipt {
            generation: s.generation,
            phase: s.phase,
            task: s.selected_clip,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn readonly_snapshot_keeps_actual_sdk_blockers_without_exposing_execution() {
        let s = service::Snapshot {
            model_artifacts: serde_json::Value::Null,
            collection: serde_json::Value::Null,
            pico_trigger_state: None,
            startup_validated: false,
            preview: serde_json::Value::Null,
            debug_trace: None,
            connected: true,
            runtime_read_only: true,
            runtime_diagnostics: Some(
                serde_json::json!({"blockers":["sample_time_unverified"],"generated_at_ns":12,"native":{"position":[0.1]}}),
            ),
            phase: "disarmed".into(),
            generation: 2,
            model_id: "model".into(),
            config_id: "config".into(),
            config_digest: "digest".into(),
            mode: ExecutionMode::Motion,
            selected_clip: None,
            clips: vec![],
            source_kind: "hardware".into(),
            reason: "runtime_read_only".into(),
            published: 0,
            inference_ms: 0.,
            latest_inference: Some(
                serde_json::json!({"trace":{"runtime_session":"readonly-session"},"input_shapes":{"obs_history":[1,930]},"raw_action_29":vec![0.2;29],"inputs":{"obs_history":[123.]},"previous_action":[123.]}),
            ),
            log_status: serde_json::Value::Null,
            runtime_session: Some("readonly-session".into()),
            standing: Default::default(),
        };
        let snapshot = public_snapshot(s);
        assert!(snapshot.connected && snapshot.runtime_read_only);
        let inference = snapshot.latest_inference.as_ref().unwrap();
        assert_eq!(inference["raw_action_29"][0], 0.2);
        assert_eq!(
            inference["input_shapes"]["obs_history"],
            serde_json::json!([1, 930])
        );
        assert!(inference.get("inputs").is_none());
        assert!(inference.get("previous_action").is_none());
        assert!(!snapshot.execution_available);
        assert_eq!(
            snapshot.runtime_diagnostics.as_ref().unwrap()["generated_at_ns"],
            12
        );
        assert_eq!(
            snapshot.blockers,
            ["runtime_read_only", "sample_time_unverified"]
        );
        let mut legacy = serde_json::to_value(&snapshot).unwrap();
        for key in [
            "runtime_read_only",
            "runtime_diagnostics",
            "execution_available",
        ] {
            legacy.as_object_mut().unwrap().remove(key);
        }
        let old: BackendSnapshot = serde_json::from_value(legacy).unwrap();
        assert!(!old.runtime_read_only);
        assert!(old.runtime_diagnostics.is_none());
        assert!(old.execution_available);
    }
}

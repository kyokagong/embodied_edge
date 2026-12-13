//! Layer 3 unified runtime core for `embodied.policy.runner/v2` configurations.
//!
//! Routes any `PolicyAdapter` instantiated from `PolicyRegistry` through the shared
//! Unix-socket RPC service without embedding algorithm-specific tensor logic.

use crate::config::RunnerConfigV2;
use crate::policy::{
    ControlMode, PolicyAdapter, PolicyRegistry, ResetContext, TaskEvent, WarmupReport,
};
use crate::service_rpc::{Handler, RpcServer};
use edge_core::policy_rpc::{clock_ns, ServiceInfo};
use serde_json::{json, Value};
use std::path::Path;
use std::sync::{
    atomic::AtomicBool,
    Arc, Mutex,
};
use std::time::Instant;

struct UnifiedState {
    adapter: Box<dyn PolicyAdapter>,
    phase: String,
    generation: u64,
    active_mode: ControlMode,
    warmup: WarmupReport,
    last_error: Option<String>,
}

/// Generic RPC handler wrapping any `PolicyAdapter` for `RunnerConfigV2`.
pub struct UnifiedPolicyHandler {
    backend_engine: String,
    transport_kind: String,
    state: Mutex<UnifiedState>,
}

impl UnifiedPolicyHandler {
    pub fn from_config(
        config: &RunnerConfigV2,
        registry: &PolicyRegistry,
    ) -> Result<(Self, ServiceInfo), String> {
        config.validate()?;
        let mut adapter = registry.create(&config.policy, &config.backend)?;
        let caps = adapter.capabilities().clone();

        // Fail-closed: verify required external inputs are configured before warmup.
        if caps.requirements.world_odometry && config.inputs.world_odometry.is_none() {
            return Err("policy_requires_world_odometry_input".into());
        }
        if caps.requirements.pico_state && config.inputs.pico_state.is_none() {
            return Err("policy_requires_pico_state_input".into());
        }

        let warmup = adapter.warmup()?;
        let active_mode = caps
            .supported_modes
            .first()
            .copied()
            .unwrap_or(ControlMode::Standing);

        let info = ServiceInfo {
            instance_id: format!(
                "{}-{}-{:016x}",
                std::process::id(),
                clock_ns()?,
                rand::random::<u64>()
            ),
            pid: std::process::id(),
            engine: config.backend.engine.as_str().into(),
            model_contract: caps.contract.clone(),
            model_loaded: true,
            warmup_completed: true,
            model_id: Some(caps.model_id.clone()),
        };

        let handler = Self {
            backend_engine: config.backend.engine.as_str().into(),
            transport_kind: config.runtime.transport.clone(),
            state: Mutex::new(UnifiedState {
                adapter,
                phase: "disarmed".into(),
                generation: 0,
                active_mode,
                warmup,
                last_error: None,
            }),
        };
        Ok((handler, info))
    }

    fn snapshot_locked(&self, st: &UnifiedState) -> Value {
        let caps = st.adapter.capabilities();
        json!({
            "schema": crate::config::SCHEMA_V2,
            "connected": true,
            "phase": st.phase,
            "generation": st.generation,
            "policy_family": caps.family,
            "model_contract": caps.contract,
            "model_id": caps.model_id,
            "backend_engine": self.backend_engine,
            "runtime_transport": self.transport_kind,
            "control_hz": caps.control_hz,
            "active_mode": st.active_mode,
            "supported_modes": caps.supported_modes,
            "requirements": caps.requirements,
            "identity": st.adapter.identity(),
            "warmup": st.warmup,
            "last_error": st.last_error,
        })
    }
}

impl Handler for UnifiedPolicyHandler {
    fn snapshot(&self) -> Result<Value, String> {
        let st = self
            .state
            .lock()
            .map_err(|_| "unified_policy_state_poisoned".to_string())?;
        Ok(self.snapshot_locked(&st))
    }

    fn command(
        &self,
        generation: u64,
        command: Value,
        _received_at: Instant,
    ) -> Result<Value, String> {
        let mut st = self
            .state
            .lock()
            .map_err(|_| "unified_policy_state_poisoned".to_string())?;
        if generation < st.generation {
            return Err("stale_policy_command_generation".into());
        }
        st.generation = generation;

        let kind = command["kind"]
            .as_str()
            .ok_or("missing_policy_command_kind")?;
        match kind {
            "stop" | "cancel" => {
                let mode = st.active_mode;
                st.adapter.reset(&ResetContext {
                    mode: Some(mode),
                    initial_q: None,
                })?;
                st.phase = "disarmed".into();
                st.last_error = None;
            }
            "reset" => {
                let mode = st.active_mode;
                st.adapter.reset(&ResetContext {
                    mode: Some(mode),
                    initial_q: None,
                })?;
                st.last_error = None;
            }
            "switch_mode" => {
                let target_mode: ControlMode =
                    serde_json::from_value(command["parameters"].clone())
                        .map_err(|e| format!("invalid_control_mode:{e}"))?;
                if !st
                    .adapter
                    .capabilities()
                    .supported_modes
                    .contains(&target_mode)
                {
                    return Err(format!("unsupported_control_mode:{target_mode:?}"));
                }
                st.adapter.reset(&ResetContext {
                    mode: Some(target_mode),
                    initial_q: None,
                })?;
                st.active_mode = target_mode;
            }
            "select_skill" | "set_latent" | "encode_goal" | "select_motion" | "set_velocity" => {
                let event: TaskEvent = serde_json::from_value(command)
                    .map_err(|e| format!("invalid_task_event:{e}"))?;
                if let Err(err) = st.adapter.on_task_event(&event) {
                    st.last_error = Some(err.clone());
                    return Err(err);
                }
                st.last_error = None;
            }
            other => {
                return Err(format!("unsupported_v2_policy_command:{other}"));
            }
        }
        Ok(self.snapshot_locked(&st))
    }
}

/// Start the unified `v2` policy service using the default built-in `PolicyRegistry`.
pub fn run_v2(config: RunnerConfigV2, socket: &Path, shutdown: &AtomicBool) -> Result<(), String> {
    let registry = PolicyRegistry::default_builtin();
    let (handler, info) = UnifiedPolicyHandler::from_config(&config, &registry)?;
    let server = RpcServer::bind(socket)?;
    server.serve(Arc::new(handler), info, shutdown)
}

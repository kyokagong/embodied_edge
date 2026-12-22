//! Model-free client for the independent, local policy runner.
//! Cached state is display evidence; the policy worker and runtime recheck authority.
use crate::blinkmorph::*;
use edge_core::policy_rpc::{
    clock_ns, read_frame, write_frame, Request, RequestKind, Response, ServiceInfo,
    MAX_REQUEST_AGE_NS, VERSION,
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    io::{Read, Write},
    os::unix::fs::{FileTypeExt, MetadataExt, PermissionsExt},
    os::unix::net::UnixStream,
    path::{Path, PathBuf},
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};
const POLL: Duration = Duration::from_millis(100);
const STALE: Duration = Duration::from_secs(1);
#[derive(Clone, Debug, Default)]
pub struct RpentSnapshot {
    pub connected: bool,
    pub runtime_read_only: bool,
    pub execution_available: bool,
    pub phase: String,
    pub generation: u64,
    pub clips: Vec<String>,
    pub selected_clip: Option<String>,
    pub model_artifacts: Value,
    pub rpent_state: Option<Value>,
    pub rpent_task: Option<Value>,
}

#[derive(Clone)]
pub struct RpentPolicyClient {
    cache: Arc<Mutex<Cached>>,
    commands: mpsc::SyncSender<Pending>,
}

impl RpentPolicyClient {
    pub fn cached_snapshot(&self) -> RpentSnapshot {
        let c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        if c.observed.is_some_and(|t| t.elapsed() <= STALE) {
            c.rpent.clone()
        } else {
            RpentSnapshot {
                connected: false,
                phase: "unavailable".into(),
                ..c.rpent.clone()
            }
        }
    }

    pub fn fresh_snapshot(&self) -> Result<RpentSnapshot, String> {
        let req = request(RequestKind::Snapshot, None)?;
        let remaining = req
            .expires_at_ns
            .checked_sub(clock_ns()?)
            .ok_or("policy_request_expired")?;
        let (reply, rx) = mpsc::sync_channel(1);
        self.commands
            .try_send(Pending { request: req, reply })
            .map_err(|_| "policy_command_queue_unavailable")?;
        rx.recv_timeout(Duration::from_nanos(remaining))
            .map_err(|_| "policy_snapshot_timeout")??;
        Ok(self.cache.lock().unwrap_or_else(|e| e.into_inner()).rpent.clone())
    }

    pub fn send_rpent_command(&self, generation: u64, command: Value) -> Result<RpentSnapshot, String> {
        let instance = {
            let c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if c.observed.is_none_or(|t| t.elapsed() > STALE) {
                return Err("policy_service_unavailable".into());
            }
            if c.snapshot.generation != generation {
                return Err("generation_conflict".into());
            }
            c.service
                .as_ref()
                .ok_or("policy_service_unavailable")?
                .instance_id
                .clone()
        };
        let issued = clock_ns()?;
        let mut req = request(
            RequestKind::Command {
                generation,
                received_at_ns: issued,
                command,
            },
            Some(instance),
        )?;
        req.issued_at_ns = issued;
        req.expires_at_ns = issued
            .checked_add(MAX_REQUEST_AGE_NS)
            .ok_or("clock_overflow")?;
        req.validate(clock_ns()?)?;
        let remaining = req
            .expires_at_ns
            .checked_sub(clock_ns()?)
            .ok_or("command_expired")?;
        let (reply, rx) = mpsc::sync_channel(1);
        self.commands
            .try_send(Pending { request: req, reply })
            .map_err(|_| "policy_command_queue_unavailable")?;
        rx.recv_timeout(Duration::from_nanos(remaining))
            .map_err(|_| "policy_command_response_timeout")??;
        Ok(self.cache.lock().unwrap_or_else(|e| e.into_inner()).rpent.clone())
    }
}

struct Cached {
    snapshot: BackendSnapshot,
    rpent: RpentSnapshot,
    x2: Option<edge_core::x2::X2PolicySnapshot>,
    service: Option<ServiceInfo>,
    observed: Option<Instant>,
}

#[derive(Clone)]
pub struct X2PolicyClient {
    cache: Arc<Mutex<Cached>>,
    commands: mpsc::SyncSender<Pending>,
}

impl X2PolicyClient {
    pub fn cached_snapshot(&self) -> (bool, Option<edge_core::x2::X2PolicySnapshot>) {
        let c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        let connected = c.observed.is_some_and(|t| t.elapsed() <= STALE);
        (connected, c.x2.clone())
    }

    pub fn send_command(
        &self,
        command: edge_core::x2::X2Command,
        request_id: String,
        urgent: bool,
    ) -> Result<edge_core::x2::X2PolicySnapshot, String> {
        let (instance, generation) = {
            let c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if c.observed.is_none_or(|t| t.elapsed() > STALE) {
                return Err("policy_service_unavailable".into());
            }
            let inst = c
                .service
                .as_ref()
                .ok_or("policy_service_unavailable")?
                .instance_id
                .clone();
            let gen = if urgent {
                0
            } else {
                c.x2.as_ref().map(|s| s.generation).unwrap_or(0)
            };
            (inst, gen)
        };
        let cmd_json = serde_json::to_value(command).map_err(|e| e.to_string())?;
        let issued = clock_ns()?;
        let mut req = request(
            RequestKind::Command {
                generation,
                received_at_ns: issued,
                command: cmd_json,
            },
            Some(instance),
        )?;
        if !request_id.is_empty() && request_id.len() <= 128 {
            req.request_id = request_id;
        }
        req.issued_at_ns = issued;
        req.expires_at_ns = issued
            .checked_add(MAX_REQUEST_AGE_NS)
            .ok_or("clock_overflow")?;
        req.validate(clock_ns()?)?;
        let remaining = req
            .expires_at_ns
            .checked_sub(clock_ns()?)
            .ok_or("command_expired")?;
        let (reply, rx) = mpsc::sync_channel(1);
        self.commands
            .try_send(Pending { request: req, reply })
            .map_err(|_| "policy_command_queue_unavailable")?;
        rx.recv_timeout(Duration::from_nanos(remaining))
            .map_err(|_| "policy_command_response_timeout")??;
        self.cache
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .x2
            .clone()
            .ok_or_else(|| "x2_policy_snapshot_missing".into())
    }
}
struct Pending {
    request: Request,
    reply: mpsc::SyncSender<Result<BackendReceipt, String>>,
}
pub struct RemotePolicyBackend {
    cache: Arc<Mutex<Cached>>,
    commands: mpsc::SyncSender<Pending>,
}
#[derive(Clone, Debug, Deserialize)]
struct AvailableModel {
    id: String,
    #[serde(default)]
    adapter: String,
    #[serde(default)]
    engine: String,
    #[serde(default)]
    contract: String,
    #[serde(default)]
    config_id: String,
    #[serde(default)]
    config_digest: String,
    #[serde(default)]
    available: bool,
    #[serde(default)]
    reason: Option<String>,
}
#[derive(Deserialize)]
struct PolicySnapshot {
    #[serde(default)]
    control_state: String,
    #[serde(default)]
    startup_validated: bool,
    #[serde(default)]
    active_adapter: Option<String>,
    #[serde(default)]
    available_models: Vec<AvailableModel>,
    #[serde(default)]
    model_artifacts: Value,
    #[serde(default)]
    collection: Value,
    #[serde(default)]
    pico_trigger_state: Value,
    #[serde(default)]
    debug_trace: Option<String>,
    #[serde(default)]
    preview: Value,
    connected: bool,
    runtime_read_only: bool,
    runtime_diagnostics: Option<Value>,
    phase: String,
    generation: u64,
    model_id: String,
    config_id: String,
    config_digest: String,
    mode: Mode,
    selected_clip: Option<String>,
    clips: Vec<String>,
    source_kind: String,
    reason: String,
    published: u64,
    latest_inference: Option<Value>,
    log_status: Value,
    runtime_session: Option<String>,
    standing: Value,
    #[serde(default)]
    rpent_state: Option<Value>,
    #[serde(default)]
    rpent_task: Option<Value>,
    #[serde(default)]
    lift_guard: Option<Value>,
}
fn public_inference(value: Value) -> Value {
    let mut output = serde_json::Map::new();
    for key in [
        "preview_mode",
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
            output.insert(key.into(), field.clone());
        }
    }
    Value::Object(output)
}
fn service_info(service: Option<&ServiceInfo>, connected: bool) -> Value {
    match service {
        Some(s) => {
            json!({"connected":connected,"instance_id":s.instance_id,"pid":s.pid,"engine":s.engine,"model_contract":s.model_contract,"model_loaded":s.model_loaded,"warmup_completed":s.warmup_completed,"model_id":s.model_id})
        }
        None => {
            json!({"connected":false,"instance_id":null,"pid":null,"engine":null,"model_contract":null,"model_loaded":false,"warmup_completed":false,"model_id":null})
        }
    }
}
fn offline(mut s: BackendSnapshot, service: Option<&ServiceInfo>) -> BackendSnapshot {
    s.connected = false;
    s.execution_available = false;
    s.phase = "unavailable".into();
    s.source.connected = false;
    s.latest_inference = None;
    s.metrics["inference_ms"] = json!(0);
    s.metrics["inference_service"] = service_info(service, false);
    for m in &mut s.models {
        m.available = false;
        m.reason = Some("policy_service_unavailable".into());
    }
    for c in &mut s.verified_configs {
        c.valid = false;
    }
    for clip in &mut s.motion_clips {
        clip.available = false;
    }
    s.standing = json!({"available":false,"stage":"unavailable","measured_neutral":false});
    if !s.blockers.iter().any(|b| b == "policy_service_unavailable") {
        s.blockers.insert(0, "policy_service_unavailable".into());
    }
    s
}
fn project(s: PolicySnapshot, service: &ServiceInfo) -> BackendSnapshot {
    let active_entry = s.available_models.iter().find(|m| m.id == s.model_id);
    let loaded = service.model_loaded
        && service.warmup_completed
        && if let Some(entry) = active_entry {
            entry.available
        } else {
            service.model_id.as_deref() == Some(s.model_id.as_str())
        };
    let latest = s.latest_inference.filter(|_| loaded).map(public_inference);
    let inference_ms = latest
        .as_ref()
        .and_then(|v| v["inference_ms"].as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(0.);
    let mut blockers = Vec::new();
    if !s.reason.is_empty() {
        blockers.push(s.reason);
    }
    if !loaded {
        blockers.push("policy_model_not_ready".into());
    }
    if let Some(diagnostics) = &s.runtime_diagnostics {
        for field in ["blockers", "reasons"] {
            if let Some(reasons) = diagnostics[field].as_array() {
                for reason in reasons.iter().filter_map(Value::as_str) {
                    if !blockers.iter().any(|b| b == reason) {
                        blockers.push(reason.into());
                    }
                }
            }
        }
    }
    let preview_ready = s.phase == "running" || s.mode != Mode::Motion || s.preview["status"] == "running";
    let sdk_allows_execution = s.runtime_diagnostics.as_ref()
        .and_then(|diagnostics| diagnostics.pointer("/authority/model_writable"))
        .and_then(Value::as_bool) != Some(false);
    let mut service_status = service_info(Some(service), true);
    service_status["sdk_binding_validated"] = s.startup_validated.into();
    service_status["preview_ready"] = preview_ready.into();
    if let Some(adapter) = &s.active_adapter {
        service_status["active_adapter"] = adapter.clone().into();
    }
    if let Some(entry) = active_entry {
        service_status["model_id"] = entry.id.clone().into();
        if !entry.engine.is_empty() {
            service_status["engine"] = entry.engine.clone().into();
        }
        if !entry.contract.is_empty() {
            service_status["model_contract"] = entry.contract.clone().into();
        }
    }
    if !s.runtime_read_only && !preview_ready { blockers.push(format!("preview_not_ready:{}",s.preview["error"].as_str().unwrap_or("waiting_for_first_prediction"))); }
    if !s.runtime_read_only && !s.startup_validated { blockers.push("policy_startup_not_ready".into()); }
    let (models, verified_configs) = if s.available_models.is_empty() {
        (
            vec![Model {
                id: s.model_id.clone(),
                available: loaded,
                reason: (!loaded).then(|| "policy_model_not_ready".into()),
            }],
            vec![VerifiedConfig {
                id: s.config_id.clone(),
                model_id: s.model_id.clone(),
                valid: loaded && !s.config_digest.is_empty(),
                digest: s.config_digest,
                reason: Some(
                    "Validated software configuration; execution qualification is owned by runtime"
                        .into(),
                ),
            }],
        )
    } else {
        let models = s
            .available_models
            .iter()
            .map(|m| Model {
                id: m.id.clone(),
                available: service.model_loaded && service.warmup_completed && m.available,
                reason: m.reason.clone().or_else(|| {
                    (!m.available).then(|| "policy_model_not_ready".into())
                }),
            })
            .collect();
        let configs = s
            .available_models
            .iter()
            .map(|m| VerifiedConfig {
                id: if m.config_id.is_empty() {
                    s.config_id.clone()
                } else {
                    m.config_id.clone()
                },
                model_id: m.id.clone(),
                valid: service.model_loaded
                    && service.warmup_completed
                    && m.available
                    && !m.config_digest.is_empty(),
                digest: m.config_digest.clone(),
                reason: Some(format!(
                    "adapter={} engine={} contract={}",
                    m.adapter, m.engine, m.contract
                )),
            })
            .collect();
        (models, configs)
    };
    BackendSnapshot {
        latest_inference: latest,
        log_status: s.log_status,
        metrics: json!({"control_state":s.control_state,"active_adapter":s.active_adapter,"published":s.published,"inference_ms":inference_ms,"inference_service":service_status,"preview":s.preview,"model_artifacts":s.model_artifacts,"collection":s.collection,"debug_trace":s.debug_trace,"pico_trigger_state":s.pico_trigger_state,"lift_guard":s.lift_guard}),
        standing: s.standing,
        connected: s.connected,
        runtime_read_only: s.runtime_read_only,
        execution_available: s.phase != "fault" && s.connected && !s.runtime_read_only && loaded && s.startup_validated && preview_ready && sdk_allows_execution,
        runtime_diagnostics: s.runtime_diagnostics,
        phase: s.phase,
        generation: s.generation,
        models,
        motion_clips: s
            .clips
            .into_iter()
            .map(|id| MotionClip {
                label: id.clone(),
                id,
                available: loaded,
            })
            .collect(),
        verified_configs,
        selected_model: Some(s.model_id),
        mode: Some(s.mode),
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
fn request(kind: RequestKind, instance: Option<String>) -> Result<Request, String> {
    let now = clock_ns()?;
    Ok(Request {
        version: VERSION,
        request_id: format!(
            "{:016x}{:016x}",
            rand::random::<u64>(),
            rand::random::<u64>()
        ),
        issued_at_ns: now,
        expires_at_ns: now
            .checked_add(MAX_REQUEST_AGE_NS)
            .ok_or("clock_overflow")?,
        expected_service_instance: instance,
        kind,
    })
}
/// Refresh the per-system-call timeout from a single absolute request deadline.
struct DeadlineStream {
    stream: UnixStream,
    deadline: u64,
}
impl DeadlineStream {
    fn remaining(&self) -> std::io::Result<Duration> {
        self.deadline
            .checked_sub(clock_ns().map_err(std::io::Error::other)?)
            .filter(|n| *n > 0)
            .map(Duration::from_nanos)
            .ok_or_else(|| {
                std::io::Error::new(std::io::ErrorKind::TimedOut, "policy_request_expired")
            })
    }
}
impl Read for DeadlineStream {
    fn read(&mut self, b: &mut [u8]) -> std::io::Result<usize> {
        self.stream.set_read_timeout(Some(self.remaining()?))?;
        self.stream.read(b)
    }
}
impl Write for DeadlineStream {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.stream.set_write_timeout(Some(self.remaining()?))?;
        self.stream.write(b)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.stream.flush()
    }
}
/// Reject aliases and mutable ancestor paths before connecting to the private endpoint.
fn validate_ancestors(path: &Path) -> Result<(), String> {
    use std::path::Component;
    let mut ancestor = PathBuf::new();
    let parent = path.parent().ok_or("policy_socket_parent_required")?;
    for component in parent.components() {
        match component {
            Component::RootDir | Component::Normal(_) => ancestor.push(component.as_os_str()),
            _ => return Err("policy_socket_ancestor_invalid".into()),
        }
        let metadata = std::fs::symlink_metadata(&ancestor).map_err(|e| e.to_string())?;
        let mode = metadata.permissions().mode();
        if !metadata.is_dir()
            || metadata.file_type().is_symlink()
            || (mode & 0o022 != 0 && mode & 0o1000 == 0)
        {
            return Err("policy_socket_ancestor_not_private".into());
        }
    }
    Ok(())
}
fn exchange(
    rt: &tokio::runtime::Runtime,
    path: &Path,
    request: &Request,
) -> Result<Response, String> {
    request.validate(clock_ns()?)?;
    validate_ancestors(path)?;
    let owner = std::fs::metadata("/proc/self")
        .map_err(|e| e.to_string())?
        .uid();
    let meta = std::fs::symlink_metadata(path).map_err(|e| e.to_string())?;
    let parent = std::fs::symlink_metadata(path.parent().ok_or("policy_socket_parent_required")?)
        .map_err(|e| e.to_string())?;
    if !meta.file_type().is_socket()
        || meta.uid() != owner
        || meta.permissions().mode() & 0o777 != 0o600
        || !parent.is_dir()
        || parent.uid() != owner
        || parent.permissions().mode() & 0o777 != 0o700
    {
        return Err("policy_socket_not_private".into());
    }
    let remaining = request
        .expires_at_ns
        .checked_sub(clock_ns()?)
        .filter(|n| *n > 0)
        .ok_or("policy_request_expired")?;
    let stream = rt
        .block_on(async {
            tokio::time::timeout(
                Duration::from_nanos(remaining),
                tokio::net::UnixStream::connect(path),
            )
            .await
        })
        .map_err(|_| "policy_connect_timeout")?
        .map_err(|e| e.to_string())?;
    if stream.peer_cred().map_err(|e| e.to_string())?.uid() != owner {
        return Err("policy_peer_uid_mismatch".into());
    }
    let stream = stream.into_std().map_err(|e| e.to_string())?;
    stream.set_nonblocking(false).map_err(|e| e.to_string())?;
    let mut stream = DeadlineStream {
        stream,
        deadline: request.expires_at_ns,
    };
    write_frame(&mut stream, request)?;
    let response: Response = read_frame(&mut stream)?;
    if clock_ns()? > request.expires_at_ns {
        return Err("policy_response_expired".into());
    }
    if response.version != VERSION
        || response.request_id != request.request_id
        || response.service.instance_id.is_empty()
    {
        return Err("invalid_policy_response".into());
    }
    if request
        .expected_service_instance
        .as_ref()
        .is_some_and(|id| id != &response.service.instance_id)
    {
        return Err("policy_service_instance_changed".into());
    }
    Ok(response)
}
fn apply(cache: &Arc<Mutex<Cached>>, response: Response) -> Result<BackendReceipt, String> {
    if let Some(error)=response.error {return Err(error);}
    let value=response.snapshot.ok_or("policy_snapshot_missing")?;
    let mut x2_snap: Option<edge_core::x2::X2PolicySnapshot> = None;
    let (snapshot, rpent_state, rpent_task, model_artifacts, clips, selected_clip) = if value["schema"] == edge_core::x2::POLICY_SNAPSHOT_SCHEMA {
        let parsed: edge_core::x2::X2PolicySnapshot = serde_json::from_value(value)
            .map_err(|e| format!("invalid_x2_policy_snapshot: {e}"))?;
        let mut svc_info = service_info(Some(&response.service), true);
        svc_info["mode"] = json!("passthrough");
        svc_info["sdk_binding_validated"] = json!(true);
        let rt_ref = parsed.runtime.as_ref();
        let sn = rt_ref.map(|r| r.robot_sn.as_str()).unwrap_or("unknown");
        let rt_state = rt_ref
            .map(|r| serde_json::to_value(r.state).unwrap_or(json!("unknown")))
            .unwrap_or(json!("disconnected"));
        let exec_epoch = rt_ref.map(|r| r.execution_epoch).unwrap_or(0);
        let published = rt_ref
            .map(|r| r.published_velocity_count + r.published_upper_body_count)
            .unwrap_or(0);
        let x2_json = serde_json::to_value(&parsed).unwrap_or(Value::Null);
        let backend = BackendSnapshot {
            latest_inference: None,
            log_status: parsed.log_status.clone(),
            metrics: json!({
                "robot": { "id": "x2", "label": format!("灵犀 X2 ({sn})"), "sn": sn, "joint_count": 33 },
                "policy_mode": "passthrough",
                "active_adapter": "x2_passthrough",
                "inference_service": svc_info,
                "published": published,
                "capabilities": {
                    "actuation": true,
                    "service_management": true,
                    "pico": false,
                    "recovery": false,
                    "motion": false,
                    "preview_tasks": false,
                    "q1_joint_stop": false,
                    "offline_tools": false,
                    "x2_sensors": true,
                    "x2_highlevel": true,
                    "agent": true
                },
                "x2": x2_json,
            }),
            standing: json!({
                "available": parsed.runtime_connected,
                "stage": rt_ref
                    .map(|r| serde_json::to_value(r.stop_state).unwrap_or(json!("idle")))
                    .unwrap_or(json!("unavailable")),
                "measured_neutral": rt_ref.is_some_and(|r| r.stop_state == edge_core::x2::StopState::StoodStable),
                "reason": rt_ref.and_then(|r| r.stop_error.clone()),
            }),
            connected: parsed.runtime_connected,
            runtime_read_only: parsed.runtime_read_only,
            runtime_diagnostics: Some(json!({
                "execution_scope": { "kind": "operational_sdk" },
                "authority": { "model_writable": !parsed.runtime_read_only },
                "robot_id": "x2",
                "runtime_state": rt_state,
                "execution_identity": {
                    "runtime_session": rt_ref.map(|r| r.runtime_session.as_str()).unwrap_or("—"),
                    "highest_control_epoch": exec_epoch,
                    "active_control_epoch": if parsed.runtime_read_only { Value::Null } else { json!(exec_epoch) }
                },
                "blockers": parsed.blockers,
            })),
            execution_available: parsed.execution_available,
            phase: parsed.phase.clone(),
            generation: parsed.generation,
            models: vec![],
            motion_clips: vec![],
            verified_configs: vec![],
            selected_model: None,
            mode: None,
            config_id: None,
            task: parsed.active_task.as_ref().map(|t| t.task_id.clone()),
            source: SourceDiagnostics {
                kind: "hardware".into(),
                connected: rt_ref.is_some_and(|r| r.ros2_connected),
                device_id: rt_ref.map(|r| r.robot_sn.clone()),
                stream_id: rt_ref.map(|r| r.runtime_session.clone()),
                receive_age_ms: rt_ref.and_then(|r| r.mc.age_ms),
                reasons: vec![],
            },
            blockers: parsed.blockers.clone(),
        };
        x2_snap = Some(parsed);
        (backend, None, None, Value::Null, vec![], None)
    } else if value["schema"]=="embodied.policy.backend/v1" {
        let mut backend: BackendSnapshot=serde_json::from_value(value["backend"].clone()).map_err(|_|"invalid_policy_backend_snapshot")?;
        backend.metrics["inference_service"]=service_info(Some(&response.service),true);
        let clips = backend.motion_clips.iter().map(|c| c.id.clone()).collect();
        let selected_clip = backend.task.clone();
        (backend, None, None, Value::Null, clips, selected_clip)
    } else {
        let mut s:PolicySnapshot=serde_json::from_value(value).map_err(|_|"invalid_policy_snapshot")?;
        let rs = s.rpent_state.take();
        let rt = s.rpent_task.take();
        let ma = s.model_artifacts.clone();
        let clips = s.clips.clone();
        let selected_clip = s.selected_clip.clone();
        (project(s,&response.service), rs, rt, ma, clips, selected_clip)
    };
    let receipt = BackendReceipt {
        generation: snapshot.generation,
        phase: snapshot.phase.clone(),
        task: snapshot.task.clone(),
    };
    let mut c = cache.lock().unwrap_or_else(|e| e.into_inner());
    // The policy worker publishes its shared snapshot after replying to a command.
    // A poll can briefly return the preceding snapshot. Never roll an accepted
    // command receipt back within the same process instance.
    if c.service.as_ref().is_some_and(|old| old.instance_id == response.service.instance_id)
        && snapshot.generation < c.snapshot.generation {
        return Ok(BackendReceipt {generation:c.snapshot.generation,phase:c.snapshot.phase.clone(),task:c.snapshot.task.clone()});
    }
    c.rpent = RpentSnapshot {
        connected: snapshot.connected,
        runtime_read_only: snapshot.runtime_read_only,
        execution_available: snapshot.execution_available,
        phase: snapshot.phase.clone(),
        generation: snapshot.generation,
        clips,
        selected_clip,
        model_artifacts,
        rpent_state,
        rpent_task,
    };
    if let Some(xs) = x2_snap {
        c.x2 = Some(xs);
    }
    c.snapshot = snapshot;
    c.service = Some(response.service);
    c.observed = Some(Instant::now());
    Ok(receipt)
}
impl RemotePolicyBackend {
    pub fn rpent_client(&self) -> RpentPolicyClient {
        RpentPolicyClient {
            cache: self.cache.clone(),
            commands: self.commands.clone(),
        }
    }

    pub fn x2_client(&self) -> X2PolicyClient {
        X2PolicyClient {
            cache: self.cache.clone(),
            commands: self.commands.clone(),
        }
    }

    /// Start polling even when the independent service is offline, so the UI stays available.
    pub fn connect(socket: PathBuf) -> Result<Self, String> {
        if !socket.is_absolute() {
            return Err("policy_socket_requires_absolute_path".into());
        }
        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .map_err(|e| e.to_string())?;
        let mut unavailable = UnavailableBackend;
        let cache = Arc::new(Mutex::new(Cached {
            snapshot: offline(unavailable.snapshot(), None),
            rpent: RpentSnapshot::default(),
            x2: None,
            service: None,
            observed: None,
        }));
        let (commands, rx) = mpsc::sync_channel::<Pending>(8);
        let shared = cache.clone();
        thread::Builder::new()
            .name("policy-remote".into())
            .spawn(move || {
                let mut next_poll = Instant::now();
                loop {
                    match rx.recv_timeout(next_poll.saturating_duration_since(Instant::now())) {
                        Ok(pending) => {
                            let exchange_result=exchange(&rt,&socket,&pending.request);
                            let transport_failed=exchange_result.is_err();
                            let result=exchange_result.and_then(|r|apply(&shared,r));
                            if transport_failed {
                                shared.lock().unwrap_or_else(|e| e.into_inner()).observed = None;
                            }
                            let _ = pending.reply.send(result);
                        }
                        Err(mpsc::RecvTimeoutError::Disconnected) => break,
                        Err(mpsc::RecvTimeoutError::Timeout) => {
                            if let Ok(r) = request(RequestKind::Snapshot, None)
                                .and_then(|r| exchange(&rt, &socket, &r))
                            {
                                let _ = apply(&shared, r);
                            }
                            next_poll = Instant::now() + POLL;
                        }
                    }
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self { cache, commands })
    }
}
impl ControlBackend for RemotePolicyBackend {
    fn snapshot(&mut self) -> BackendSnapshot {
        let c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        if c.observed.is_some_and(|t| t.elapsed() <= STALE) {
            c.snapshot.clone()
        } else {
            offline(c.snapshot.clone(), c.service.as_ref())
        }
    }
    fn command(
        &mut self,
        generation: u64,
        command: ControlCommand,
    ) -> Result<BackendReceipt, String> {
        self.command_received(generation, command, Instant::now())
    }
    fn command_received(
        &mut self,
        generation: u64,
        command: ControlCommand,
        received: Instant,
    ) -> Result<BackendReceipt, String> {
        self.send_command(generation, command, received, None)
    }
    fn command_with_request_id(&mut self, generation: u64, command: ControlCommand,
        received: Instant, request_id: &str) -> Result<BackendReceipt, String> {
        self.send_command(generation, command, received, Some(request_id))
    }
}
impl RemotePolicyBackend {
    fn send_command(&mut self, generation: u64, command: ControlCommand, received: Instant,
        request_id: Option<&str>) -> Result<BackendReceipt, String> {
        let age = Instant::now()
            .checked_duration_since(received)
            .ok_or("command_received_in_future")?;
        if age >= Duration::from_nanos(MAX_REQUEST_AGE_NS) {
            return Err("command_expired".into());
        }
        let instance = {
            let c = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if c.observed.is_none_or(|t| t.elapsed() > STALE) {
                return Err("policy_service_unavailable".into());
            }
            if c.snapshot.generation != generation {
                return Err("generation_conflict".into());
            }
            if let ControlCommand::Prepare {
                model_id,
                config_id,
                ..
            } = &command
            {
                if !c.snapshot.models.iter().any(|m|m.id==*model_id&&m.available)
                    || !c.snapshot.verified_configs.iter().any(|v|v.id==*config_id&&v.model_id==*model_id&&v.valid)
                {
                    return Err("model_or_configuration_mismatch".into());
                }
            }
            c.service
                .as_ref()
                .ok_or("policy_service_unavailable")?
                .instance_id
                .clone()
        };
        let command = match command {
            ControlCommand::Prepare { mode, model_id, config_id } => {
                json!({"kind":"prepare","parameters":{"mode":mode,"model_id":model_id,"config_id":config_id}})
            }
            ControlCommand::SelectMotion { clip_id } => {
                json!({"kind":"select_motion","parameters":clip_id})
            }
            ControlCommand::StartCollection { task_name } => json!({"kind":"start_collection","parameters":{"task_name":task_name}}),
            ControlCommand::StopCollection => json!({"kind":"stop_collection"}),
            ControlCommand::Start => json!({"kind":"start"}),
            ControlCommand::Preview => json!({"kind":"preview"}),
            ControlCommand::OperatorInput { held, .. } => {
                json!({"kind":"operator_input","parameters":{"held":held}})
            }
            ControlCommand::Stop => json!({"kind":"stop"}),
            ControlCommand::Cancel => json!({"kind":"cancel"}),
            ControlCommand::PrepareStand {} => json!({"kind":"prepare_stand"}),
            ControlCommand::StandUp {} => json!({"kind":"stand_up"}),
            ControlCommand::StopAndStand {} => json!({"kind":"stop_and_stand"}),
            ControlCommand::SwitchMode { mode } => json!({"kind":"switch_mode","parameters":mode}),
            ControlCommand::SelectModel { model_id } => json!({"kind":"select_model","parameters":model_id}),
            ControlCommand::SetVelocity { vx_mm_s, wz_mrad_s } => {
                json!({"kind":"set_velocity","parameters":{"vx_mm_s":vx_mm_s,"wz_mrad_s":wz_mrad_s}})
            }
        };
        let issued = clock_ns()?;
        let age = Instant::now()
            .checked_duration_since(received)
            .ok_or("command_received_in_future")?;
        let received_ns = issued
            .checked_sub(u64::try_from(age.as_nanos()).map_err(|_| "command_expired")?)
            .ok_or("command_expired")?;
        let mut request = request(
            RequestKind::Command {
                generation,
                received_at_ns: received_ns,
                command,
            },
            Some(instance),
        )?;
        if let Some(id) = request_id {
            request.request_id = id.into();
        }
        request.issued_at_ns = issued;
        request.expires_at_ns = received_ns
            .checked_add(MAX_REQUEST_AGE_NS)
            .ok_or("clock_overflow")?;
        request.validate(clock_ns()?)?;
        let remaining = request
            .expires_at_ns
            .checked_sub(clock_ns()?)
            .ok_or("command_expired")?;
        let (reply, rx) = mpsc::sync_channel(1);
        self.commands
            .try_send(Pending { request, reply })
            .map_err(|_| "policy_command_queue_unavailable")?;
        rx.recv_timeout(Duration::from_nanos(remaining))
            .map_err(|_| "policy_command_response_timeout")?
    }
}

#[cfg(test)]
mod cache_order_tests {
    use super::*;
    fn reply(instance:&str,generation:u64)->Response {
        Response { version:VERSION,request_id:"test".into(),error:None,
            service:ServiceInfo {instance_id:instance.into(),pid:1,engine:"onnx".into(),model_contract:"blinkmorph-v1".into(),model_loaded:true,warmup_completed:true,model_id:Some("m".into())},
            snapshot:Some(json!({"startup_validated":true,"preview":{"status":"running"},"connected":true,"runtime_read_only":false,"phase":"ready","generation":generation,"model_id":"m","config_id":"c","config_digest":"digest","mode":"motion","clips":[],"source_kind":"hardware","reason":"","published":0,"log_status":{},"standing":{}})) }
    }
    #[test]
    fn delayed_poll_cannot_undo_receipt_but_new_process_can_reset_generation(){
        let mut unavailable=UnavailableBackend;
        let cache=Arc::new(Mutex::new(Cached {snapshot:unavailable.snapshot(),rpent:RpentSnapshot::default(),x2:None,service:None,observed:None}));
        apply(&cache,reply("first",11)).unwrap();
        assert_eq!(apply(&cache,reply("first",9)).unwrap().generation,11);
        assert_eq!(cache.lock().unwrap().snapshot.generation,11);
        assert_eq!(apply(&cache,reply("second",1)).unwrap().generation,1);
    }
}

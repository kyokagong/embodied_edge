//! Authenticated operator API. Commands always go through an attached scheduler.
//! Browser drafts and source labels cannot grant motor authority.
use axum::{
    body::{to_bytes, Body},
    extract::{Request, State},
    http::{header, HeaderMap, Method, StatusCode},
    response::{IntoResponse, Response},
    routing::{get, post},
    Json, Router,
};
use rand::RngCore;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
pub mod processes;

pub use edge_core::controller::*;
/// Implementations MUST recheck generation, ownership, verified config, source trust,
/// deadlines and runtime conditions atomically at the scheduler boundary. A receipt
/// acknowledges a software transition; it does not prove physical completion.
pub trait ControlBackend: Send {
    fn snapshot(&mut self) -> BackendSnapshot;
    fn command(
        &mut self,
        expected_generation: u64,
        command: ControlCommand,
    ) -> Result<BackendReceipt, String>;
    fn command_received(
        &mut self,
        generation: u64,
        command: ControlCommand,
        _received: Instant,
    ) -> Result<BackendReceipt, String> {
        self.command(generation, command)
    }
    fn command_with_request_id(&mut self, generation: u64, command: ControlCommand,
        received: Instant, _request_id: &str) -> Result<BackendReceipt, String> {
        self.command_received(generation, command, received)
    }
}
/// Fail closed when launched without the scheduler. Never emulates preparation.
pub struct UnavailableBackend;
impl ControlBackend for UnavailableBackend {
    fn snapshot(&mut self) -> BackendSnapshot {
        BackendSnapshot {
            latest_inference: None,
            log_status: serde_json::Value::Null,
            metrics: serde_json::json!({}),
            standing: serde_json::json!({"available":false,"stage":"unavailable","measured_neutral":false}),
            connected: false,
            runtime_read_only: false,
            runtime_diagnostics: None,
            execution_available: false,
            phase: "unavailable".into(),
            generation: 0,
            models: vec![],
            motion_clips: vec![],
            verified_configs: vec![],
            selected_model: None,
            mode: None,
            config_id: None,
            task: None,
            source: SourceDiagnostics {
                kind: "unknown".into(),
                connected: false,
                device_id: None,
                stream_id: None,
                receive_age_ms: None,
                reasons: vec!["receiver_not_attached".into()],
            },
            blockers: vec!["scheduler_not_attached".into()],
        }
    }
    fn command(&mut self, _: u64, _: ControlCommand) -> Result<BackendReceipt, String> {
        Err("scheduler_not_attached".into())
    }
}
#[derive(Clone)]
pub struct ControlService {
    inner: Arc<Mutex<Inner>>,
    token: Arc<String>,
    authority: Arc<String>,
    forwarded_loopback: bool,
    allow_any_host: bool,
    robot_id: String,
    debug: Option<Arc<DebugControl>>,
}
struct DebugControl {
    paths: edge_core::debug_log::Paths,
    recorder: Option<edge_core::debug_log::Recorder>,
    settings_lock: Mutex<()>,
}
struct Inner {
    backend: Box<dyn ControlBackend>,
    cache: BTreeMap<(u8, String, String), (String, serde_json::Value)>,
    processes: processes::ProcessManager,
    motor_power: Value,
    motor_power_busy: bool,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SessionRequest {
    client_id: String,
    session_id: Option<String>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CommandRequest {
    client_id: String,
    #[serde(default)]
    session_id: String,
    request_id: String,
    expected_generation: u64,
    command: ControlCommand,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ProcessRequest {
    client_id: String,
    #[serde(default)]
    session_id: String,
    request_id: String,
    profile: processes::Profile,
    action: ProcessAction,
}
#[derive(Deserialize, Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
enum ProcessAction {
    Start,
    Stop,
}
fn random_id() -> String {
    let mut bytes = [0u8; 32];
    rand::thread_rng().fill_bytes(&mut bytes);
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}
fn valid_id(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 128
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"-_:.".contains(&b))
}
fn error(code: StatusCode, reason: impl AsRef<str>) -> Response {
    secure((code, Json(json!({"error":reason.as_ref()}))).into_response())
}
fn secure(mut r: Response) -> Response {
    let h = r.headers_mut();
    h.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    h.insert("x-content-type-options", "nosniff".parse().unwrap());
    h.insert("content-security-policy","default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data: blob:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'".parse().unwrap());
    r
}
impl ControlService {
    /// `authority` is the exact loopback Host:port, protecting against DNS rebinding.
    pub fn new(
        authority: String,
        backend: Box<dyn ControlBackend>,
        processes: processes::ProcessManager,
    ) -> Result<Self, String> {
        Self::new_with_remote(authority, backend, processes, false)
    }
    /// Explicit opt-in for the configured LAN browser authority.
    pub fn new_with_remote(
        authority: String,
        backend: Box<dyn ControlBackend>,
        processes: processes::ProcessManager,
        allow_remote: bool,
    ) -> Result<Self, String> {
        crate::console_access::ConsoleAccess::new(authority.clone(), allow_remote)?;
        Ok(Self {
            inner: Arc::new(Mutex::new(Inner {
                backend,
                cache: BTreeMap::new(),
                processes,
                motor_power: json!({"power_state":null,"confirmation_basis":"unobserved"}),
                motor_power_busy: false,
            })),
            token: Arc::new(random_id()),
            authority: Arc::new(authority),
            forwarded_loopback: false,
            allow_any_host: false,
            robot_id: "q1".into(),
            debug: None,
        })
    }
    pub fn with_debug(mut self, paths: Option<edge_core::debug_log::Paths>) -> Self {
        self.debug = paths.map(|paths| Arc::new(DebugControl {
            recorder: edge_core::debug_log::Recorder::start(paths.clone(), "control-core",
                json!({"console_pid":std::process::id()})).ok(),
            paths,
            settings_lock: Mutex::new(()),
        }));
        self
    }
    /// Token is a local bearer capability. Do not log it or persist it in URLs.
    pub fn token(&self) -> &str {
        &self.token
    }
    pub fn router(&self) -> Router {
        Router::new()
            .route("/blinkmorph", get(page))
            .route("/console", get(page))
            .route("/console.js", get(console_script))
            .route("/console/control.js", get(script))
            .route("/console/control.css", get(style))
            .route("/console/agent_workbench.js", get(agent_workbench_script))
            .route("/console/agent_workbench.css", get(agent_workbench_style))
            .route("/v1/control/state", get(state))
            .route("/health", get(health))
            .route("/v1/control/commands", post(command))
            .route("/blinkmorph/control.js", get(script))
            .route("/blinkmorph/control.css", get(style))
            .route("/v1/blinkmorph/state", get(state))
            .route("/v1/blinkmorph/debug", get(debug_state).post(debug_change))
            .route("/v1/blinkmorph/session", post(session))
            .route("/v1/blinkmorph/commands", post(command))
            .route("/v1/blinkmorph/motor-power", post(motor_disable))
            .route(
                "/v1/blinkmorph/services",
                get(managed_state).post(managed_action),
            )
            .route(
                "/v1/blinkmorph/recovery",
                get(recovery_state).post(recovery_action),
            )
            .route(
                "/v1/blinkmorph/processes",
                get(process_state).post(process_command),
            )
            .with_state(self.clone())
    }
    pub fn telemetry_snapshot(&self) -> BackendSnapshot {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .backend
            .snapshot()
    }
    pub fn maintain(&self) {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .processes
            .maintain();
    }
    pub fn shutdown(&self) {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let generation = inner.backend.snapshot().generation;
        let _ = inner.backend.command(generation, ControlCommand::Stop);
        inner.processes.stop_all();
    }
    pub fn with_loopback_forwarding(mut self)->Self {self.forwarded_loopback=true;self}
    pub fn with_any_host(mut self)->Self {self.allow_any_host=true;self}
    pub fn with_robot(mut self,id:&str)->Self {self.robot_id=id.into();self}
    pub(crate) fn host_ok(&self,h:&HeaderMap)->bool {
        crate::console_access::allows_authority_ex(&self.authority,h,self.forwarded_loopback,self.allow_any_host)
    }
    pub(crate) fn authorized(&self, h: &HeaderMap) -> bool {
        self.host_ok(h)
            && h.get("x-blinkmorph-token")
                .is_some_and(|v| constant_equal(v.as_bytes(), self.token.as_bytes()))
    }
}
fn constant_equal(a: &[u8], b: &[u8]) -> bool {
    let mut d = a.len() ^ b.len();
    for i in 0..a.len().max(b.len()) {
        d |= usize::from(a.get(i).copied().unwrap_or(0) ^ b.get(i).copied().unwrap_or(0));
    }
    d == 0
}
async fn page(State(s): State<ControlService>, h: HeaderMap) -> Response {
    if !s.host_ok(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    secure(
        (
            [(header::CONTENT_TYPE, "text/html; charset=utf-8")],
            include_str!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../console-web/src/blinkmorph.html"
            ))
            .replace("__CONTROL_TOKEN__", s.token()).replace("__CONSOLE_ROBOT__", &s.robot_id).replace("data-q1-telemetry", if s.robot_id=="q1" {"data-q1-telemetry"} else {"data-robot-telemetry"}),
        )
            .into_response(),
    )
}
async fn console_script(State(s): State<ControlService>, h: HeaderMap) -> Response {
    asset(s, h, include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../console-web/src/components/console.js")), "text/javascript; charset=utf-8")
}
async fn script(State(s): State<ControlService>, h: HeaderMap) -> Response {
    asset(
        s,
        h,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/components/blinkmorph.js"
        )),
        "text/javascript; charset=utf-8",
    )
}
async fn style(State(s): State<ControlService>, h: HeaderMap) -> Response {
    asset(
        s,
        h,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/styles/pico-setup.css"
        )),
        "text/css; charset=utf-8",
    )
}
async fn agent_workbench_script(State(s): State<ControlService>, h: HeaderMap) -> Response {
    asset(
        s,
        h,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/components/agent_workbench.js"
        )),
        "text/javascript; charset=utf-8",
    )
}
async fn agent_workbench_style(State(s): State<ControlService>, h: HeaderMap) -> Response {
    asset(
        s,
        h,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/styles/agent_workbench.css"
        )),
        "text/css; charset=utf-8",
    )
}
fn asset(s: ControlService, h: HeaderMap, text: &'static str, mime: &'static str) -> Response {
    if !s.host_ok(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    secure(([(header::CONTENT_TYPE, mime)], text).into_response())
}
async fn health(State(s):State<ControlService>)->Response {
    let b=s.telemetry_snapshot();let info=&b.metrics["inference_service"];
    if s.robot_id == "x2" {
        return secure(Json(json!({
            "robot_id": s.robot_id,
            "ready": b.connected && info["connected"] == true,
            "policy_connected": info["connected"] == true,
            "policy_mode": "passthrough",
            "model_loaded": false,
            "published": b.metrics["published"],
            "runtime_read_only": b.runtime_read_only,
            "phase": b.phase,
        })).into_response());
    }
    secure(Json(json!({"robot_id":s.robot_id,"ready":b.connected&&info["warmup_completed"]==true,
        "inference_count":b.metrics["inference_count"],"published":b.metrics["published"],"runtime_read_only":b.runtime_read_only})).into_response())
}
async fn state(State(s): State<ControlService>, h: HeaderMap) -> Response {
    if !s.authorized(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    let mut i = s.inner.lock().unwrap();
    let backend = i.backend.snapshot();
    secure(Json(json!({"schema":"embodied.blinkmorph.control/v1","backend":backend,"motor_power":i.motor_power,"hardware_authority_from_console":false,"physical_completion":"unobserved","pico_state_url":"/v2/mocap/state","draft_url":"/pico/setup","access":"shared_console"})).into_response())
}
async fn debug_state(State(s): State<ControlService>, h: HeaderMap) -> Response {
    if !s.authorized(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    debug_response(s.debug, None).await
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DebugChange {
    enabled: bool,
}
async fn debug_change(State(s): State<ControlService>, r: Request<Body>) -> Response {
    let change: DebugChange = match parse(&s, r).await {
        Ok(change) => change,
        Err(e) => return e,
    };
    debug_response(s.debug, Some(change.enabled)).await
}
async fn debug_response(debug: Option<Arc<DebugControl>>, change: Option<bool>) -> Response {
    let Some(debug) = debug else {
        return secure(Json(json!({"available":false,"enabled":false})).into_response());
    };
    match tokio::task::spawn_blocking(move || {
        let _guard = debug.settings_lock.lock().unwrap();
        if let Some(enabled) = change {
            edge_core::debug_log::set_enabled(&debug.paths, enabled)?;
        }
        edge_core::debug_log::status(&debug.paths)
    }).await {
        Ok(Ok(value)) => secure(Json(value).into_response()),
        Ok(Err(e)) => error(StatusCode::SERVICE_UNAVAILABLE, format!("debug_storage: {e}")),
        Err(e) => error(StatusCode::SERVICE_UNAVAILABLE, format!("debug_worker: {e}")),
    }
}
async fn parse<T: serde::de::DeserializeOwned>(
    s: &ControlService,
    r: Request<Body>,
) -> Result<T, Response> {
    if !s.authorized(r.headers()) {
        return Err(error(StatusCode::FORBIDDEN, "forbidden"));
    }
    if r.method() != Method::POST
        || r.headers()
            .get(header::CONTENT_TYPE)
            .and_then(|v| v.to_str().ok())
            .is_none_or(|v| v.split(';').next() != Some("application/json"))
    {
        return Err(error(
            StatusCode::UNSUPPORTED_MEDIA_TYPE,
            "application/json required",
        ));
    }
    let b = tokio::time::timeout(Duration::from_secs(2), to_bytes(r.into_body(), 8192))
        .await
        .map_err(|_| error(StatusCode::REQUEST_TIMEOUT, "request body deadline"))?
        .map_err(|_| error(StatusCode::PAYLOAD_TOO_LARGE, "body limit 8192"))?;
    serde_json::from_slice(&b).map_err(|_| error(StatusCode::BAD_REQUEST, "invalid request"))
}
async fn session(State(s): State<ControlService>, r: Request<Body>) -> Response {
    let v: SessionRequest = match parse(&s, r).await {
        Ok(v) => v,
        Err(e) => return e,
    };
    if !valid_id(&v.client_id) {
        return error(StatusCode::BAD_REQUEST, "invalid client_id");
    }
    secure(Json(json!({"session_id":random_id(),"access":"shared_console"})).into_response())
}
async fn command(State(s): State<ControlService>, r: Request<Body>) -> Response {
    let received = Instant::now();
    let v: CommandRequest = match parse(&s, r).await {
        Ok(v) => v,
        Err(e) => return e,
    };
    if !valid_id(&v.request_id) {
        return error(StatusCode::BAD_REQUEST, "invalid request_id");
    }
    let mut i = s.inner.lock().unwrap();
    if recovery_in_progress()
        && !matches!(
            &v.command,
            ControlCommand::Stop
                | ControlCommand::Cancel
                | ControlCommand::OperatorInput { held: false, .. }
        )
    {
        return error(StatusCode::CONFLICT, "recovery_in_progress");
    }
    if i.motor_power_busy
        && !matches!(
            &v.command,
            ControlCommand::Stop
                | ControlCommand::Cancel
                | ControlCommand::OperatorInput { held: false, .. }
        )
    {
        return error(StatusCode::CONFLICT, "motor_power_operation_in_progress");
    }
    if matches!(&v.command, ControlCommand::OperatorInput { .. }) {
        return error(
            StatusCode::BAD_REQUEST,
            "browser_operator_input_removed_use_start_or_stop",
        );
    }
    let key = (0, v.client_id.clone(), v.request_id.clone());
    let fingerprint = serde_json::to_string(&(v.expected_generation, &v.command)).unwrap();
    if let Some((old, receipt)) = i.cache.get(&key) {
        if old != &fingerprint {
            return error(StatusCode::CONFLICT, "request_id_reused");
        }
        return secure(Json(json!({"duplicate":true,"receipt":receipt})).into_response());
    }
    if i.cache.len() >= 256 {
        return error(
            StatusCode::TOO_MANY_REQUESTS,
            "receipt_capacity_restart_required",
        );
    }
    let before = i.backend.snapshot();
    if before.generation != v.expected_generation {
        return error(StatusCode::CONFLICT, "generation_conflict");
    }
    if matches!(
        &v.command,
        ControlCommand::PrepareStand { .. }
            | ControlCommand::StandUp { .. }
            | ControlCommand::StopAndStand { .. }
    ) {
        if !before.connected || before.runtime_read_only || !before.execution_available {
            return error(StatusCode::CONFLICT, "standing_execution_unavailable");
        }
        if before.standing["available"] != true {
            return error(StatusCode::CONFLICT, "standing_not_supported_by_model");
        }
    }
    if let ControlCommand::Prepare {
        model_id,
        config_id,
        ..
    } = &v.command
    {
        if !before
            .models
            .iter()
            .any(|m| &m.id == model_id && m.available)
            || !before.verified_configs.iter().any(|c| {
                &c.id == config_id && &c.model_id == model_id && c.valid && !c.digest.is_empty()
            })
        {
            return error(StatusCode::CONFLICT, "verified_model_config_required");
        }
    }
    let debug = s.debug.as_ref().and_then(|d| d.recorder.as_ref()).filter(|r| r.enabled());
    let detail = debug.map(|_| v.command.clone());
    let result = i.backend.command_with_request_id(v.expected_generation, v.command, received, &v.request_id);
    if let (Some(recorder), Some(command)) = (debug, detail) {
        let trace = i.backend.snapshot().metrics["debug_trace"].clone();
        let payload = json!({"event":"http_command_result","request_id":v.request_id,
            "trace_id":trace,"task_id":result.as_ref().ok().and_then(|r|r.task.as_deref()),
            "command":command,"result":result.as_ref().ok(),"error":result.as_ref().err(),
            "elapsed_ns":received.elapsed().as_nanos().to_string()});
        recorder.record(move || Arc::new(payload));
    }
    match result {
        Ok(receipt) => {
            let receipt = serde_json::to_value(receipt).unwrap();
            i.cache.insert(key, (fingerprint, receipt.clone()));
            secure((StatusCode::ACCEPTED,Json(json!({"duplicate":false,"receipt":receipt,"physical_completion":"unobserved"}))).into_response())
        }
        Err(e) => error(StatusCode::CONFLICT, e),
    }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MotorDisableRequest {
    client_id: String,
    #[serde(default)]
    session_id: String,
    request_id: String,
    support_confirmed: bool,
    #[serde(default)]
    mode: JointStopMode,
}
#[derive(Clone, Copy, Default, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case")]
enum JointStopMode {
    #[default]
    Passive,
    Damped,
}
impl JointStopMode {
    fn as_str(self) -> &'static str {
        match self {
            Self::Passive => "passive",
            Self::Damped => "damped",
        }
    }
}
fn run_joint_stop(mode: JointStopMode) -> Result<Value, String> {
    let active = std::path::Path::new("/home/user/embodied_edge/config/onboard-active.json");
    let value: Value = serde_json::from_slice(&std::fs::read(active).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    if value["robot_id"] == "bumi" {
        let sock = value["runtime_socket"]
            .as_str()
            .ok_or("bumi_runtime_socket_missing")?;
        let mut s = std::os::unix::net::UnixStream::connect(sock)
            .map_err(|e| format!("bumi_runtime_connect: {e}"))?;
        let _ = s.set_read_timeout(Some(std::time::Duration::from_millis(500)));
        let _ = s.set_write_timeout(Some(std::time::Duration::from_millis(500)));
        edge_core::policy_rpc::write_frame(&mut s, &json!({"kind":"stop","mode":mode.as_str()}))?;
        let reply: Value = edge_core::policy_rpc::read_frame(&mut s)?;
        if reply["ok"] != true {
            return Err(reply["error"]
                .as_str()
                .unwrap_or("bumi_joint_stop_failed")
                .into());
        }
        return Ok(json!({
            "operation": "joint_stop",
            "mode": mode.as_str(),
            "success": true,
            "command_sent": true,
            "axes": 21,
            "damping": reply["damping"]
        }));
    }
    let release = value["release"].as_str().ok_or("release_missing")?;
    let name = std::path::Path::new(release)
        .file_name()
        .and_then(|v| v.to_str())
        .ok_or("release_invalid")?;
    if name.len() != 64
        || !name.bytes().all(|c| c.is_ascii_hexdigit())
        || release != format!("/opt/embodied_edge/releases/{name}")
    {
        return Err("release_invalid".into());
    }
    let process = |action: &str| -> Result<(), String> {
        let output = managed_command("q1", action)?
            .output()
            .map_err(|e| e.to_string())?;
        if output.status.success() {
            Ok(())
        } else {
            Err(format!(
                "joint_stop_process_{action}_failed:{}",
                String::from_utf8_lossy(&output.stderr)
                    .chars()
                    .take(256)
                    .collect::<String>()
            ))
        }
    };
    // Withdraw the current policy and release its sole SDK writer. The vendor
    // driver keeps running. Restore the project services without restarting tasks.
    let writable = value["publisher_enabled"] == true;
    if writable {
        process("stop-policy")?;
        process("stop-sdk")?;
    }
    let result = (|| -> Result<Value, String> {
        let mut command = std::process::Command::new("/usr/bin/timeout");
        command.args([
            "--kill-after=2",
            "12",
            "/usr/bin/python3",
            &format!("{release}/tools/q1-joint-stop.py"),
            "--mode",
            mode.as_str(),
        ]);
        let output = command.output().map_err(|e| e.to_string())?;
        if output.stdout.len() > 65536 {
            return Err("joint_stop_response_too_large".into());
        }
        serde_json::from_slice(&output.stdout).map_err(|_| {
            format!(
                "joint_stop_adapter_failed:{}:{}",
                output.status,
                String::from_utf8_lossy(&output.stderr)
                    .chars()
                    .take(512)
                    .collect::<String>()
            )
        })
    })();
    if writable {
        process("start-sdk")?;
        process("start-policy")?;
    }
    result
}
async fn motor_disable(State(s): State<ControlService>, r: Request<Body>) -> Response {
    if !matches!(s.robot_id.as_str(), "q1" | "bumi") {
        return error(StatusCode::CONFLICT, "physical_motor_control_not_configured");
    }

    let v: MotorDisableRequest = match parse(&s, r).await {
        Ok(v) => v,
        Err(e) => return e,
    };
    let key = (3, v.client_id.clone(), v.request_id.clone());
    let trace = {
        let mut i = s.inner.lock().unwrap();
        if !valid_id(&v.request_id) || !v.support_confirmed {
            return error(
                StatusCode::BAD_REQUEST,
                "motor_disable_requires_support_confirmation",
            );
        }
        if let Some((fingerprint, result)) = i.cache.get(&key) {
            if fingerprint != v.mode.as_str() {
                return error(StatusCode::CONFLICT, "request_id_reused");
            }
            return secure(Json(result.clone()).into_response());
        }
        if i.motor_power_busy {
            return error(StatusCode::CONFLICT, "motor_power_operation_in_progress");
        }
        if i.cache.len() >= 256 {
            return error(
                StatusCode::TOO_MANY_REQUESTS,
                "receipt_capacity_restart_required",
            );
        }
        // Reserve before issuing the single frame: a retry never republishes it.
        i.cache.insert(
            key.clone(),
            (
                v.mode.as_str().into(),
                json!({"success":false,"error":"motor_power_operation_in_progress"}),
            ),
        );
        i.motor_power_busy = true;
        i.motor_power =
            json!({"power_state":null,"status":"disabling","confirmation_basis":"unobserved"});
        let before = i.backend.snapshot();
        let stop = i.backend.command_with_request_id(
            before.generation, ControlCommand::Stop, Instant::now(), &v.request_id);
        eprintln!(
            "motor_disable_requested {}",
            json!({"request_id":v.request_id,"policy_stop":stop.as_ref().map(|r|&r.phase).map_err(|e|e.as_str())})
        );
        before.metrics["debug_trace"].clone()
    };
    // The operation and its result recording survive a browser disconnect.
    let owner_service = s.clone();
    let job = tokio::spawn(async move {
        let result = tokio::task::spawn_blocking(move || run_joint_stop(v.mode)).await;
        let result = match result {
            Ok(Ok(v)) => v,
            Ok(Err(e)) => json!({"success":false,"error":e,"power_state":null}),
            Err(e) => json!({"success":false,"error":e.to_string(),"power_state":null}),
        };
        eprintln!("motor_disable_result {}", result);
        if let Some(debug) = owner_service.debug.as_ref().and_then(|d| d.recorder.as_ref()) {
            let payload = json!({"event":"motor_stop_result","request_id":v.request_id,
                "trace_id":trace,"mode":v.mode.as_str(),"result":result});
            debug.record(move || Arc::new(payload));
        }
        let mut i = owner_service.inner.lock().unwrap();
        i.motor_power = result.clone();
        i.motor_power_busy = false;
        i.cache
            .insert(key, (v.mode.as_str().into(), result.clone()));
        result
    });
    match job.await {
        Ok(result) => secure(Json(result).into_response()),
        Err(e) => error(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
    }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RecoveryRequest {
    client_id: String,
    request_id: String,
}
const RECOVERY_STATE: &str = "/home/user/embodied_edge/state/recovery/current.json";
fn recovery_public(value: &Value, worker_alive: bool) -> Value {
    let mut public = serde_json::Map::new();
    for key in [
        "schema",
        "request_id",
        "status",
        "stage",
        "message",
        "started_unix_ns",
        "updated_unix_ns",
        "finished_unix_ns",
        "error",
        "restored_writable",
        "no_actions_started",
        "before_faults",
    ] {
        if let Some(v) = value.get(key) {
            public.insert(key.into(), v.clone());
        }
    }
    if matches!(value["status"].as_str(), Some("queued" | "running")) && !worker_alive {
        public.insert("status".into(), json!("failed"));
        public.insert("stage".into(), json!("interrupted"));
        public.insert("error".into(), json!("recovery_worker_exited"));
        public.insert(
            "message".into(),
            json!("恢复进程已退出，可重新点击一键恢复"),
        );
    }
    Value::Object(public)
}
fn current_recovery() -> Value {
    let path = std::path::Path::new(RECOVERY_STATE);
    let read = (|| -> Option<Value> {
        let meta = std::fs::symlink_metadata(path).ok()?;
        if !meta.is_file() || meta.len() > 65536 {
            return None;
        }
        let value: Value = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
        let worker = &value["worker"];
        let alive = (|| -> Option<bool> {
            let pid = worker["pid"].as_u64()?;
            if pid <= 1 {
                return Some(false);
            }
            let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).ok()?;
            let fields = stat
                .rsplit_once(')')?
                .1
                .split_whitespace()
                .collect::<Vec<_>>();
            let exe = std::fs::read_link(format!("/proc/{pid}/exe")).ok()?;
            Some(
                fields.first() != Some(&"Z")
                    && fields.get(19).copied() == worker["start_ticks"].as_str()
                    && exe.to_str() == worker["exe"].as_str(),
            )
        })()
        .unwrap_or(false);
        Some(recovery_public(&value, alive))
    })();
    read.unwrap_or_else(||json!({"schema":"embodied.q1.recovery/v1","status":"idle","stage":"idle","message":"尚未请求恢复"}))
}
fn recovery_in_progress() -> bool {
    matches!(
        current_recovery()["status"].as_str(),
        Some("queued" | "running")
    )
}
async fn recovery_state(State(s): State<ControlService>, h: HeaderMap) -> Response {
    if !s.authorized(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    // No backend snapshot, SDK call or process-manager lock is needed here.
    secure(Json(current_recovery()).into_response())
}
async fn recovery_action(State(s): State<ControlService>, r: Request<Body>) -> Response {
    if s.telemetry_snapshot().metrics["capabilities"]["recovery"]==false {return error(StatusCode::CONFLICT,"provider_operation_not_configured");}

    let v: RecoveryRequest = match parse(&s, r).await {
        Ok(v) => v,
        Err(e) => return e,
    };
    if !valid_id(&v.client_id) || !valid_id(&v.request_id) {
        return error(StatusCode::BAD_REQUEST, "invalid_request_id");
    }
    let robot_id = s.robot_id.clone();
    let result = tokio::task::spawn_blocking(move || -> Result<Value, String> {
        let output = managed_command(&robot_id, "recover")?
            .args(["--request-id", &v.request_id])
            .output()
            .map_err(|e| e.to_string())?;
        if !output.status.success() {
            return Err(String::from_utf8_lossy(&output.stderr)
                .chars()
                .take(2048)
                .collect());
        }
        serde_json::from_slice(&output.stdout).map_err(|e| e.to_string())
    })
    .await;
    match result {
        Ok(Ok(value)) => secure((StatusCode::ACCEPTED, Json(value)).into_response()),
        Ok(Err(e)) => error(StatusCode::CONFLICT, e),
        Err(_) => error(StatusCode::SERVICE_UNAVAILABLE, "recovery_launch_failed"),
    }
}
#[derive(Deserialize, Serialize, Clone, Copy)]
#[serde(rename_all = "snake_case")]
enum ManagedRole {
    Sdk,
    Policy,
    Console,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ManagedRequest {
    client_id: String,
    session_id: String,
    request_id: String,
    role: ManagedRole,
    action: ProcessAction,
}
fn managed_command(robot_id: &str, action: &str) -> Result<std::process::Command, String> {
    if robot_id == "x2" {
        let active_str = std::env::var("EMBODIED_EDGE_X2_ACTIVE")
            .unwrap_or_else(|_| "/home/agi/embodied_edge/config/x2-active.json".into());
        let active = std::path::Path::new(&active_str);
        let value: Value = serde_json::from_slice(&std::fs::read(active).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
        let release = value["release"].as_str().ok_or("release_missing")?;
        let rel_path = std::path::Path::new(release);
        let name = rel_path
            .file_name()
            .and_then(|v| v.to_str())
            .ok_or("release_invalid")?;
        let parent_name = rel_path
            .parent()
            .and_then(|p| p.file_name())
            .and_then(|v| v.to_str());
        if !rel_path.is_absolute()
            || parent_name != Some("releases")
            || name.len() != 64
            || !name.bytes().all(|c| c.is_ascii_hexdigit())
        {
            return Err("release_invalid".into());
        }
        let mut command = std::process::Command::new("/usr/bin/python3");
        command.args([
            format!("{release}/tools/manage.py"),
            "--active".into(),
            active.display().to_string(),
            action.into(),
        ]);
        return Ok(command);
    }
    let active = std::path::Path::new("/home/user/embodied_edge/config/onboard-active.json");
    let value: Value = serde_json::from_slice(&std::fs::read(active).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let release = value["release"].as_str().ok_or("release_missing")?;
    let name = std::path::Path::new(release)
        .file_name()
        .and_then(|v| v.to_str())
        .ok_or("release_invalid")?;
    if !release.starts_with("/opt/embodied_edge/releases/")
        || name.len() != 64
        || !name.bytes().all(|c| c.is_ascii_hexdigit())
        || release != format!("/opt/embodied_edge/releases/{name}")
    {
        return Err("release_invalid".into());
    }
    let mut command = std::process::Command::new("/usr/bin/python3");
    command.args([
        format!("{release}/tools/processes.py"),
        "--active".into(),
        active.display().to_string(),
        action.into(),
    ]);
    Ok(command)
}
async fn managed_state(State(s): State<ControlService>, h: HeaderMap) -> Response {
    if !s.authorized(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    let robot_id = s.robot_id.clone();
    let result = tokio::task::spawn_blocking(move || -> Result<Value, String> {
        let output = managed_command(&robot_id, "status")?
            .output()
            .map_err(|e| e.to_string())?;
        if !output.status.success() && output.status.code() != Some(3) {
            return Err(String::from_utf8_lossy(&output.stderr).into());
        }
        serde_json::from_slice(&output.stdout).map_err(|e| e.to_string())
    })
    .await;
    match result {
        Ok(Ok(mut value)) => {
            let src = if value.get("processes").is_some() {
                value["processes"].clone()
            } else {
                value.clone()
            };
            if value.get("roles").is_none() && src["runtime"]["running"].is_boolean() {
                let mut roles = serde_json::Map::new();
                for (role, key) in [("sdk", "runtime"), ("policy", "policy"), ("console", "console")] {
                    roles.insert(
                        role.into(),
                        json!({"running": src[key]["running"], "process": src[key]["identity"]}),
                    );
                }
                value = json!({"roles": roles});
            }
            secure(Json(value).into_response())
        }
        _ => error(
            StatusCode::SERVICE_UNAVAILABLE,
            "project_process_status_unavailable",
        ),
    }
}
async fn managed_action(State(s): State<ControlService>, r: Request<Body>) -> Response {
    if s.telemetry_snapshot().metrics["capabilities"]["service_management"]==false {return error(StatusCode::CONFLICT,"provider_operation_not_configured");}

    let v: ManagedRequest = match parse(&s, r).await {
        Ok(v) => v,
        Err(e) => return e,
    };
    if recovery_in_progress() {
        return error(StatusCode::CONFLICT, "recovery_in_progress");
    }
    let mut i = s.inner.lock().unwrap();
    if !valid_id(&v.request_id) {
        return error(StatusCode::BAD_REQUEST, "invalid_request_id");
    }
    let role = match v.role {
        ManagedRole::Sdk => "sdk",
        ManagedRole::Policy => "policy",
        ManagedRole::Console => "console",
    };
    let action = format!(
        "{}-{role}",
        if v.action == ProcessAction::Start {
            "start"
        } else {
            "stop"
        }
    );
    let key = (2, v.client_id.clone(), v.request_id.clone());
    if let Some((old, receipt)) = i.cache.get(&key) {
        return if old == &action {
            secure(Json(receipt).into_response())
        } else {
            error(StatusCode::CONFLICT, "request_id_reused")
        };
    }
    if i.cache.len() >= 256 {
        return error(
            StatusCode::TOO_MANY_REQUESTS,
            "receipt_capacity_restart_required",
        );
    }
    if v.action == ProcessAction::Stop {
        let b = i.backend.snapshot();
        if s.robot_id == "x2" {
            let x2_safe = b.runtime_read_only
                || !b.connected
                || matches!(
                    b.phase.as_str(),
                    "idle_stand" | "read_only" | "disarmed" | "idle" | "fault" | "unavailable"
                );
            if !x2_safe {
                return error(
                    StatusCode::CONFLICT,
                    "stop_active_motion_before_stopping_service",
                );
            }
        } else {
            let read_only_disarmed = b.runtime_read_only
                && b.metrics["armed"] == false
                && (b.phase == "disarmed" || !b.connected)
                && matches!(
                    b.runtime_diagnostics
                        .as_ref()
                        .and_then(|d| d["runtime_state"].as_str()),
                    None | Some("disarmed") | Some("feedback_connected") | Some("waiting_feedback")
                );
            if !read_only_disarmed
                && (!b.connected
                    || b.phase != "disarmed"
                    || b.runtime_diagnostics
                        .as_ref()
                        .and_then(|d| d["runtime_state"].as_str())
                        != Some("disarmed"))
            {
                return error(
                    StatusCode::CONFLICT,
                    "disable_and_confirm_sdk_disarmed_before_stopping_service",
                );
            }
        }
    }
    let result = (|| -> Result<Value, String> {
        use std::os::unix::process::CommandExt;
        let mut command = managed_command(&s.robot_id, &action)?;
        let log_path = if s.robot_id == "x2" {
            let active_str = std::env::var("EMBODIED_EDGE_X2_ACTIVE")
                .unwrap_or_else(|_| "/home/agi/embodied_edge/config/x2-active.json".into());
            let dir = std::fs::read(&active_str)
                .ok()
                .and_then(|raw| serde_json::from_slice::<Value>(&raw).ok())
                .and_then(|v| v["log_dir"].as_str().map(std::path::PathBuf::from))
                .unwrap_or_else(|| std::path::PathBuf::from("/home/agi/embodied_edge/logs"));
            let _ = std::fs::create_dir_all(&dir);
            dir.join("service-actions.log")
        } else {
            std::path::PathBuf::from("/home/user/embodied_edge/state/service-actions.log")
        };
        let log = std::fs::OpenOptions::new()
            .append(true)
            .create(true)
            .open(log_path)
            .map_err(|e| e.to_string())?;
        command
            .stdin(std::process::Stdio::null())
            .stdout(log.try_clone().map_err(|e| e.to_string())?)
            .stderr(log)
            .process_group(0);
        // A self-stop responds first, then shuts down the HTTP process. Other
        // actions run independently; status/logs report actual completion.
        if role == "console" && v.action == ProcessAction::Stop {
            std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(750));
                if let Ok(mut child) = command.spawn() {
                    let _ = child.wait();
                }
            });
        } else {
            let mut child = command.spawn().map_err(|e| e.to_string())?;
            std::thread::spawn(move || {
                let _ = child.wait();
            });
        }
        Ok(json!({"accepted":true,"role":role,"action":action,"completion":"check_process_status"}))
    })();
    match result {
        Ok(receipt) => {
            i.cache.insert(key, (action, receipt.clone()));
            secure((StatusCode::ACCEPTED, Json(receipt)).into_response())
        }
        Err(e) => error(StatusCode::CONFLICT, e),
    }
}
async fn process_state(State(s): State<ControlService>, h: HeaderMap) -> Response {
    if !s.authorized(&h) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    let mut i = s.inner.lock().unwrap();
    secure(
        Json(json!({"profiles":i.processes.snapshot(),"real_capture_enabled":false}))
            .into_response(),
    )
}
async fn process_command(State(s): State<ControlService>, r: Request<Body>) -> Response {
    let v: ProcessRequest = match parse(&s, r).await {
        Ok(v) => v,
        Err(e) => return e,
    };
    let mut i = s.inner.lock().unwrap();
    if !valid_id(&v.request_id) {
        return error(StatusCode::BAD_REQUEST, "invalid request_id");
    }
    let key = (1, v.client_id.clone(), v.request_id.clone());
    let fp = serde_json::to_string(&(&v.profile, &v.action)).unwrap();
    if let Some((old, receipt)) = i.cache.get(&key) {
        return if old == &fp {
            secure(Json(json!({"duplicate":true,"receipt":receipt})).into_response())
        } else {
            error(StatusCode::CONFLICT, "request_id_reused")
        };
    }
    if i.cache.len() >= 256 {
        return error(
            StatusCode::TOO_MANY_REQUESTS,
            "receipt_capacity_restart_required",
        );
    }
    let result = if v.action == ProcessAction::Start {
        i.processes.start(v.profile)
    } else {
        i.processes.stop(v.profile)
    };
    match result {
        Ok(receipt) => {
            let receipt = serde_json::to_value(receipt).unwrap();
            i.cache.insert(key, (fp, receipt.clone()));
            secure(Json(json!({"duplicate":false,"receipt":receipt})).into_response())
        }
        Err(e) => error(StatusCode::CONFLICT, e),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tower::ServiceExt;
    struct MockController {
        snapshot: BackendSnapshot,
        calls: Arc<Mutex<usize>>,
    }
    impl ControlBackend for MockController {
        fn snapshot(&mut self) -> BackendSnapshot {
            self.snapshot.clone()
        }
        fn command(
            &mut self,
            generation: u64,
            command: ControlCommand,
        ) -> Result<BackendReceipt, String> {
            *self.calls.lock().unwrap() += 1;
            if generation != self.snapshot.generation {
                return Err("generation_conflict".into());
            }
            match command {
                ControlCommand::Prepare { .. } => self.snapshot.phase = "ready".into(),
                ControlCommand::Start => {
                    if self.snapshot.phase != "ready" {
                        return Err("not_ready".into());
                    }
                    self.snapshot.phase = "running".into();
                }
                ControlCommand::Stop | ControlCommand::Cancel => {
                    self.snapshot.phase = "stopped".into()
                }
                ControlCommand::SwitchMode { mode } => self.snapshot.mode = Some(mode),
                _ => {}
            }
            self.snapshot.generation += 1;
            Ok(BackendReceipt {
                generation: self.snapshot.generation,
                phase: self.snapshot.phase.clone(),
                task: Some("mock-task".into()),
            })
        }
    }
    fn service() -> (ControlService, Arc<Mutex<usize>>) {
        let mut snap = UnavailableBackend.snapshot();
        snap.connected = true;
        snap.phase = "idle".into();
        snap.models = vec![Model {
            id: "model".into(),
            available: true,
            reason: None,
        }];
        snap.verified_configs = vec![VerifiedConfig {
            id: "verified".into(),
            model_id: "model".into(),
            valid: true,
            digest: "abc".into(),
            reason: None,
        }];
        let calls = Arc::new(Mutex::new(0));
        (
            ControlService::new(
                "127.0.0.1:8774".into(),
                Box::new(MockController {
                    snapshot: snap,
                    calls: calls.clone(),
                }),
                processes::ProcessManager::default(),
            )
            .unwrap(),
            calls,
        )
    }
    async fn call(
        s: &ControlService,
        path: &str,
        value: serde_json::Value,
    ) -> (StatusCode, serde_json::Value) {
        let r = s
            .router()
            .oneshot(
                Request::builder()
                    .uri(path)
                    .method("POST")
                    .header("host", "127.0.0.1:8774")
                    .header("x-blinkmorph-token", s.token())
                    .header("content-type", "application/json")
                    .body(Body::from(value.to_string()))
                    .unwrap(),
            )
            .await
            .unwrap();
        let status = r.status();
        let b = to_bytes(r.into_body(), 65536).await.unwrap();
        (status, serde_json::from_slice(&b).unwrap())
    }
    #[tokio::test]
    async fn debug_toggle_persists_without_dispatching_robot_commands() {
        let (s, calls) = service();
        let root = std::env::temp_dir().join(format!("q1-debug-http-{}", random_id()));
        let paths = edge_core::debug_log::Paths { config:root.join("diagnostics.json"), root:root.join("debug") };
        let s = s.with_debug(Some(paths.clone()));
        let (code, first) = call(&s, "/v1/blinkmorph/debug", json!({"enabled":true})).await;
        assert_eq!(code, StatusCode::OK);
        assert_eq!(first["enabled"], true);
        let (_, again) = call(&s, "/v1/blinkmorph/debug", json!({"enabled":true})).await;
        assert_eq!(again["debug_session_id"], first["debug_session_id"]);
        let (_, disabled) = call(&s, "/v1/blinkmorph/debug", json!({"enabled":false})).await;
        assert_eq!(disabled["enabled"], false);
        assert_eq!(edge_core::debug_log::status(&paths).unwrap()["enabled"], false);
        let (_, next) = call(&s, "/v1/blinkmorph/debug", json!({"enabled":true})).await;
        assert_ne!(next["debug_session_id"], first["debug_session_id"]);
        assert_eq!(*calls.lock().unwrap(), 0);
        drop(s);
        std::thread::sleep(std::time::Duration::from_millis(300));
        std::fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn recovery_status_retains_errors_without_exposing_private_worker_data() {
        let raw = json!({"status":"running","stage":"rebuilding_session","worker":{"pid":1},"source_release":"private","desired_writable":true});
        let live = recovery_public(&raw, true);
        assert_eq!(live["status"], "running");
        assert!(live.get("worker").is_none());
        assert!(live.get("source_release").is_none());
        let dead = recovery_public(&raw, false);
        assert_eq!(dead["status"], "failed");
        assert_eq!(dead["error"], "recovery_worker_exited");
        assert_eq!(
            recovery_public(&json!({"status":"succeeded"}), false)["status"],
            "succeeded"
        );
    }
    #[tokio::test]
    async fn recovery_rejects_arbitrary_commands_and_has_no_operator_lease_requirement() {
        let (s, calls) = service();
        let mut request = json!({"client_id":"any-browser","request_id":"recover-1"});
        request["argv"] = json!(["anything"]);
        assert_eq!(
            call(&s, "/v1/blinkmorph/recovery", request).await.0,
            StatusCode::BAD_REQUEST
        );
        assert_eq!(*calls.lock().unwrap(), 0);
        let response = s
            .router()
            .oneshot(
                Request::builder()
                    .uri("/v1/blinkmorph/recovery")
                    .header("host", "127.0.0.1:8774")
                    .header("x-blinkmorph-token", s.token())
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::OK);
    }
    #[tokio::test]
    async fn managed_service_actions_require_owner_and_fixed_enums() {
        let (s, _) = service();
        let request = json!({"client_id":"alice","session_id":"wrong","request_id":"service-1","role":"policy","action":"stop"});

        let mut invalid = request.clone();
        invalid["role"] = "arbitrary-program".into();
        assert_eq!(
            call(&s, "/v1/blinkmorph/services", invalid).await.0,
            StatusCode::BAD_REQUEST
        );
        let mut invalid = request;
        invalid["argv"] = json!(["anything"]);
        assert_eq!(
            call(&s, "/v1/blinkmorph/services", invalid).await.0,
            StatusCode::BAD_REQUEST
        );
        let r = s
            .router()
            .oneshot(
                Request::builder()
                    .uri("/v1/blinkmorph/services")
                    .header("host", "127.0.0.1:8774")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(r.status(), StatusCode::FORBIDDEN);
    }
    async fn lease(s: &ControlService) -> String {
        call(s, "/v1/blinkmorph/session", json!({"client_id":"alice"}))
            .await
            .1["session_id"]
            .as_str()
            .unwrap()
            .into()
    }
    #[tokio::test]
    async fn motor_disable_requires_owner_support_and_no_arbitrary_command() {
        let (s, calls) = service();
        let request = json!({"client_id":"alice","session_id":"invalid","request_id":"off-1","support_confirmed":false});
        assert_eq!(
            call(&s, "/v1/blinkmorph/motor-power", request.clone())
                .await
                .0,
            StatusCode::BAD_REQUEST
        );
        let mut request = request;
        request["session_id"] = lease(&s).await.into();
        request["support_confirmed"] = false.into();
        assert_eq!(
            call(&s, "/v1/blinkmorph/motor-power", request.clone())
                .await
                .0,
            StatusCode::BAD_REQUEST
        );
        request["support_confirmed"] = true.into();
        request["command"] = "POWER_ON".into();
        assert_eq!(
            call(&s, "/v1/blinkmorph/motor-power", request).await.0,
            StatusCode::BAD_REQUEST
        );
        assert_eq!(*calls.lock().unwrap(), 0);
    }
    #[tokio::test]
    async fn motor_disable_duplicate_returns_recorded_result_without_hardware_call() {
        let (s, calls) = service();
        let session = lease(&s).await;
        let result = json!({"success":true,"power_state":2});
        s.inner.lock().unwrap().cache.insert(
            (3, "alice".into(), "off-1".into()),
            ("passive".into(), result.clone()),
        );
        let (status, body) = call(&s, "/v1/blinkmorph/motor-power", json!({"client_id":"alice","session_id":session,"request_id":"off-1","support_confirmed":true})).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(body, result);
        assert_eq!(*calls.lock().unwrap(), 0);
    }
    #[tokio::test]
    async fn motor_disable_blocks_concurrent_start() {
        let (s, calls) = service();
        let session = lease(&s).await;
        s.inner.lock().unwrap().motor_power_busy = true;
        let (status, body) = call(
            &s,
            "/v1/blinkmorph/commands",
            cmd("start", &session, 0, json!({"kind":"start"})),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(body["error"], "motor_power_operation_in_progress");
        assert_eq!(*calls.lock().unwrap(), 0);
    }
    fn cmd(id: &str, session: &str, g: u64, command: serde_json::Value) -> serde_json::Value {
        json!({"client_id":"alice","session_id":session,"request_id":id,"expected_generation":g,"command":command})
    }
    #[tokio::test]
    async fn real_callback_lifecycle_draft_conflict_idempotency() {
        let (s, calls) = service();
        let session = lease(&s).await;
        assert_eq!(
            call(&s, "/v1/blinkmorph/session", json!({"client_id":"bob"}))
                .await
                .0,
            StatusCode::OK
        );
        let draft = cmd(
            "draft",
            &session,
            0,
            json!({"kind":"prepare","model_id":"model","mode":"motion","config_id":"browser-draft"}),
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", draft).await.0,
            StatusCode::CONFLICT
        );
        assert_eq!(*calls.lock().unwrap(), 0);
        let prepare = cmd(
            "prepare",
            &session,
            0,
            json!({"kind":"prepare","model_id":"model","mode":"motion","config_id":"verified"}),
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", prepare.clone()).await.0,
            StatusCode::ACCEPTED
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", prepare).await.1["duplicate"],
            true
        );
        assert_eq!(*calls.lock().unwrap(), 1);
        assert_eq!(
            call(
                &s,
                "/v1/blinkmorph/commands",
                cmd("prepare", &session, 1, json!({"kind":"stop"}))
            )
            .await
            .0,
            StatusCode::CONFLICT
        );
        assert_eq!(
            call(
                &s,
                "/v1/blinkmorph/commands",
                cmd("stale", &session, 0, json!({"kind":"start"}))
            )
            .await
            .0,
            StatusCode::CONFLICT
        );
        for (id, g, command) in [
            ("start", 1, json!({"kind":"start"})),
            ("switch", 2, json!({"kind":"switch_mode","mode":"human_h1"})),
            ("cancel", 3, json!({"kind":"cancel"})),
            ("stop", 4, json!({"kind":"stop"})),
        ] {
            assert_eq!(
                call(&s, "/v1/blinkmorph/commands", cmd(id, &session, g, command))
                    .await
                    .0,
                StatusCode::ACCEPTED
            );
        }
        assert_eq!(*calls.lock().unwrap(), 5);
    }
    #[tokio::test]
    async fn auth_origin_body_and_schema() {
        let (s, _) = service();
        for (host, origin, token) in [
            ("evil.example", "http://evil.example", s.token()),
            ("127.0.0.1:8774", "http://localhost:8774", s.token()),
            ("127.0.0.1:8774", "http://127.0.0.1:8774", "wrong"),
        ] {
            let r = s
                .router()
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/v1/blinkmorph/session")
                        .header("host", host)
                        .header("origin", origin)
                        .header("x-blinkmorph-token", token)
                        .header("content-type", "application/json")
                        .body(Body::from("{}"))
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(r.status(), StatusCode::FORBIDDEN);
        }
        assert_eq!(
            call(
                &s,
                "/v1/blinkmorph/session",
                json!({"client_id":"a","shell":"ls"})
            )
            .await
            .0,
            StatusCode::BAD_REQUEST
        );
        assert_eq!(
            call(
                &s,
                "/v1/blinkmorph/session",
                json!({"client_id":"x".repeat(9000)})
            )
            .await
            .0,
            StatusCode::PAYLOAD_TOO_LARGE
        );
    }
    #[tokio::test]
    async fn browser_heartbeat_is_rejected_without_touching_robot() {
        let (s, calls) = service();
        let request = cmd(
            "input",
            "no-session",
            0,
            json!({"kind":"operator_input","held":false,"sequence":1}),
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", request).await.0,
            StatusCode::BAD_REQUEST
        );
        assert_eq!(*calls.lock().unwrap(), 0);
    }
    #[tokio::test]
    async fn unavailable_backend_never_pretends_ready_and_assets_secure() {
        let s = ControlService::new(
            "localhost:8774".into(),
            Box::new(UnavailableBackend),
            processes::ProcessManager::default(),
        )
        .unwrap();
        let r = s
            .router()
            .oneshot(
                Request::builder()
                    .uri("/blinkmorph")
                    .header("host", "localhost:8774")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(r.status(), StatusCode::OK);
        assert_eq!(r.headers()[header::CACHE_CONTROL], "no-store");
        let b = to_bytes(r.into_body(), 65536).await.unwrap();
        assert!(String::from_utf8(b.to_vec()).unwrap().contains(s.token()));
        assert!(ControlService::new(
            "remote.example".into(),
            Box::new(UnavailableBackend),
            processes::ProcessManager::default()
        )
        .is_err());
    }
    #[tokio::test]
    async fn another_browser_never_stops_previous_task() {
        let (s, calls) = service();
        let first = lease(&s).await;
        let p = cmd(
            "prepare",
            &first,
            0,
            json!({"kind":"prepare","model_id":"model","mode":"motion","config_id":"verified"}),
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", p).await.0,
            StatusCode::ACCEPTED
        );
        assert_eq!(
            call(
                &s,
                "/v1/blinkmorph/commands",
                cmd("start", &first, 1, json!({"kind":"start"}))
            )
            .await
            .0,
            StatusCode::ACCEPTED
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/session", json!({"client_id":"bob"}))
                .await
                .0,
            StatusCode::OK
        );
        assert_eq!(*calls.lock().unwrap(), 2);
        assert_eq!(s.inner.lock().unwrap().backend.snapshot().phase, "running");
        let mut stop = cmd("bob-stop", "no-session", 2, json!({"kind":"stop"}));
        stop["client_id"] = "bob".into();
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", stop).await.0,
            StatusCode::ACCEPTED
        );
    }
    #[test]
    fn standing_intents_are_distinct_uniform_control_commands() {
        for name in ["stand_up", "stop_and_stand"] {
            assert!(
                serde_json::from_value::<ControlCommand>(json!({"kind":name})).is_ok(),
                "{name} must be a supported typed intent"
            );
        }
        assert!(
            serde_json::from_value::<ControlCommand>(json!({"kind":"stand_up","force":true}))
                .is_err()
        );
    }

    #[tokio::test]
    async fn standing_route_enforces_capability_and_preserves_idempotent_receipts() {
        let (s, calls) = service();
        let session = lease(&s).await;
        let mut snapshot = UnavailableBackend.snapshot();
        snapshot.connected = true;
        snapshot.standing = json!({"available":true});
        snapshot.runtime_read_only = true;
        {
            s.inner.lock().unwrap().backend = Box::new(MockController {
                snapshot: snapshot.clone(),
                calls: calls.clone(),
            });
        }
        for kind in ["stand_up", "stop_and_stand"] {
            assert_eq!(
                call(
                    &s,
                    "/v1/blinkmorph/commands",
                    cmd(kind, &session, 0, json!({"kind":kind}))
                )
                .await
                .0,
                StatusCode::CONFLICT
            );
        }
        assert_eq!(*calls.lock().unwrap(), 0);
        snapshot.runtime_read_only = false;
        snapshot.execution_available = true;
        {
            s.inner.lock().unwrap().backend = Box::new(MockController {
                snapshot,
                calls: calls.clone(),
            });
        }
        let request = cmd("stand-request", &session, 0, json!({"kind":"stand_up"}));
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", request.clone()).await.0,
            StatusCode::ACCEPTED
        );
        assert_eq!(
            call(&s, "/v1/blinkmorph/commands", request).await.1["duplicate"],
            true
        );
        assert_eq!(*calls.lock().unwrap(), 1);
        assert_eq!(
            call(
                &s,
                "/v1/blinkmorph/commands",
                cmd(
                    "return-request",
                    &session,
                    1,
                    json!({"kind":"stop_and_stand"})
                )
            )
            .await
            .0,
            StatusCode::ACCEPTED
        );
        assert_eq!(*calls.lock().unwrap(), 2);
    }
}

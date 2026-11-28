//! Display-only telemetry endpoints. Cache files never establish motor authority.
use crate::blinkmorph::{BackendSnapshot, ControlService};
use axum::{
    extract::State,
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
    Json, Router,
};
use serde_json::{json, Value};
use std::{
    fs::OpenOptions,
    io::Read,
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};
const MAX_CACHE_BYTES: u64 = 65536;
#[derive(Clone)]
struct TelemetryState {
    service: ControlService,
    file: Option<PathBuf>,
}
fn secure(mut response: Response) -> Response {
    response
        .headers_mut()
        .insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    response
        .headers_mut()
        .insert("x-content-type-options", "nosniff".parse().unwrap());
    response.headers_mut().insert("content-security-policy","default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'".parse().unwrap());
    response
}
fn error(status: StatusCode, reason: &str) -> Response {
    secure((status, Json(json!({"error":reason}))).into_response())
}
fn unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_millis().min(u64::MAX as u128) as u64)
        .unwrap_or(0)
}
/// Open the one atomic cache inode, never follow its final symlink or block on a FIFO.
pub(crate) fn read_envelope(path: Option<&Path>) -> Result<Value, &'static str> {
    let path = path.ok_or("q1_feedback_not_configured")?;
    // Linux Q1/PC ABI: O_NOFOLLOW and O_NONBLOCK (also prevents a FIFO open race).
    let mut file = OpenOptions::new()
        .read(true)
        .custom_flags(0x20000 | 0x800)
        .open(path)
        .map_err(|_| "q1_feedback_unavailable")?;
    let metadata = file.metadata().map_err(|_| "q1_feedback_unavailable")?;
    let uid = std::fs::metadata("/proc/self")
        .map_err(|_| "q1_feedback_unavailable")?
        .uid();
    if !metadata.is_file()
        || metadata.len() > MAX_CACHE_BYTES
        || metadata.mode() & 0o077 != 0
        || (metadata.uid() != uid && metadata.uid() != 0)
    {
        return Err("q1_feedback_private_regular_file_required");
    }
    let mut bytes = Vec::with_capacity(metadata.len() as usize);
    file.by_ref()
        .take(MAX_CACHE_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|_| "q1_feedback_unavailable")?;
    if bytes.len() > MAX_CACHE_BYTES as usize {
        return Err("q1_feedback_size_limit");
    }
    let value: Value = serde_json::from_slice(&bytes).map_err(|_| "q1_feedback_invalid_json")?;
    if value["robot_id"] != "q1"
        || !matches!(
            value["schema"].as_str(),
            Some("embodied.q1.sdk-state/v1" | "embodied.q1.sdk-readonly-state/v1")
        )
        || !value.is_object()
    {
        return Err("q1_feedback_invalid_schema");
    }
    Ok(value)
}
fn authority(snapshot: &BackendSnapshot) -> Value {
    let diagnostics = snapshot
        .runtime_diagnostics
        .as_ref()
        .unwrap_or(&Value::Null);
    let actual = &diagnostics["authority"];
    let model = snapshot.connected
        && !snapshot.runtime_read_only
        && snapshot.execution_available
        && actual["model_writable"] == true;
    let mut blockers = snapshot.blockers.clone();
    if !model
        && !blockers
            .iter()
            .any(|blocker| blocker == "model_authority_unverified")
    {
        blockers.push("model_authority_unverified".into());
    }
    json!({"owner":actual["owner"].as_str().filter(|owner|owner.len()<=128),"factory_mc_writable":snapshot.connected&&actual["factory_mc_writable"]==true,"model_writable":model,"model_blockers":blockers,"fault":diagnostics["fault"].as_str().filter(|fault|fault.len()<=512)})
}
fn snapshot(state: &TelemetryState) -> Value {
    let backend = state.service.telemetry_snapshot();
    let mut envelope = match read_envelope(state.file.as_deref()) {
        Ok(value) => value,
        Err(reason) => {
            json!({"robot_id":"q1","connected":false,"diagnostics":{"blockers":[reason]}})
        }
    };
    // A live policy session can reject an explicitly older SDK cache. When policy is
    // offline, the private SDK cache keeps its own session and original sensor TTLs.
    let session = backend
        .connected
        .then_some(backend.source.stream_id.as_deref())
        .flatten();
    if session.is_some_and(|live| {
        envelope["runtime_session"]
            .as_str()
            .is_some_and(|cached| cached != live)
    }) {
        envelope["connected"] = false.into();
        envelope["last_publication"] = Value::Null;
    }
    if envelope["runtime_session"].is_null() {
        envelope["last_publication"] = Value::Null;
    }
    if let Some(session) = session {
        envelope["runtime_session"] = Value::from(session);
    }
    envelope["authority"] = authority(&backend);
    // This flag is only consumed with the separately verified authority booleans.
    envelope["read_only"] = json!(backend.runtime_read_only);
    // SDK journal health belongs to the SDK cache, independently of the policy journal.
    envelope["sdk_log_status"] = envelope["log_status"].clone();
    envelope["policy_log_status"] = backend.log_status;
    if let Some(diagnostics) = &backend.runtime_diagnostics {
        envelope["sdk_sink_status"] = diagnostics["telemetry_logging"].clone();
        envelope["sdk_sink_error"] = diagnostics["telemetry_error"].clone();
    }
    let mut projected = crate::telemetry::project_sdk_diagnostics(
        &envelope,
        backend
            .connected
            .then_some(backend.latest_inference.as_ref())
            .flatten(),
        unix_ms(),
    );
    projected["authority"] = envelope["authority"].clone();
    projected["execution_identity"] = if backend.connected { backend.runtime_diagnostics.as_ref().map(|d|d["execution_identity"].clone()).unwrap_or(Value::Null) } else { Value::Null };
    // Service identity is reported by policy RPC, never inferred from SDK caches.
    projected["inference_service"] = backend.metrics["inference_service"].clone();
    projected
}
async fn telemetry(State(state): State<TelemetryState>, headers: HeaderMap) -> Response {
    if !state.service.authorized(&headers) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    secure(Json(snapshot(&state)).into_response())
}
async fn logs(State(state): State<TelemetryState>, headers: HeaderMap) -> Response {
    if !state.service.authorized(&headers) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    let value = snapshot(&state);
    secure(Json(json!({"schema":"embodied.q1.logs.status/v1","robot_id":"q1","runtime_session":value["runtime_session"],"logging":value["logging"]})).into_response())
}
async fn events(State(state): State<TelemetryState>, headers: HeaderMap) -> Response {
    if !state.service.authorized(&headers) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    error(
        StatusCode::NOT_IMPLEMENTED,
        "bounded_event_index_unavailable",
    )
}
async fn script(State(state): State<TelemetryState>, headers: HeaderMap) -> Response {
    asset(
        &state,
        &headers,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/components/telemetry.js"
        )),
        "text/javascript; charset=utf-8",
    )
}
async fn style(State(state): State<TelemetryState>, headers: HeaderMap) -> Response {
    asset(
        &state,
        &headers,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/components/telemetry.css"
        )),
        "text/css; charset=utf-8",
    )
}
fn asset(
    state: &TelemetryState,
    headers: &HeaderMap,
    content: &'static str,
    mime: &'static str,
) -> Response {
    if !state.service.host_ok(headers) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    secure(([(header::CONTENT_TYPE, mime)], content).into_response())
}
async fn page(State(state): State<TelemetryState>, headers: HeaderMap) -> Response {
    if !state.service.host_ok(&headers) {
        return error(StatusCode::FORBIDDEN, "forbidden");
    }
    let html="<!doctype html><html lang=zh-CN><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><meta name=blinkmorph-token content='__TOKEN__'><title>Q1 共享遥测</title><link rel=stylesheet href=/telemetry.css><script defer src=/telemetry.js></script></head><body><main><section id=telemetry-panel data-q1-telemetry></section></main></body></html>".replace("__TOKEN__",state.service.token());
    secure(([(header::CONTENT_TYPE, "text/html; charset=utf-8")], html).into_response())
}
/// Merge into the console's ConsoleAccess-protected router. API data additionally
/// checks the same bearer token as BlinkMorph; page/assets use its Host/Origin guard.
pub fn router(service: ControlService, file: Option<PathBuf>) -> Router {
    Router::new()
        .route("/v1/robots/q1/telemetry", get(telemetry))
        .route("/v1/robots/q1/telemetry/events", get(events))
        .route("/v1/robots/q1/logs/status", get(logs))
        .route("/telemetry.js", get(script))
        .route("/telemetry.css", get(style))
        .route("/telemetry", get(page))
        .with_state(TelemetryState { service, file })
}

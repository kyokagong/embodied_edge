//! PrimeBot Q1 5-point Mimic v1 HTTP API adapter for RPent.
use crate::policy_remote::{RpentPolicyClient, RpentSnapshot};
use axum::{
    body::{to_bytes, Body},
    extract::{Request, State},
    http::{header, StatusCode},
    response::{IntoResponse, Response},
    routing::{get, post},
    Json, Router,
};
use edge_core::controller::PolicyCommand;
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};

const MAX_EXECUTE_BODY_BYTES: usize = 2 * 1024 * 1024;
const MAX_SMALL_BODY_BYTES: usize = 16 * 1024;

#[derive(Clone)]
pub struct RpentApiState {
    client: RpentPolicyClient,
    camera_url: Option<String>,
    running: Arc<AtomicBool>,
    dance_keepalive: Arc<AtomicBool>,
    dance_keepalive_spawned: Arc<AtomicBool>,
}

impl RpentApiState {
    pub fn new(client: RpentPolicyClient, camera_url: Option<String>) -> Self {
        Self {
            client,
            camera_url,
            running: Arc::new(AtomicBool::new(false)),
            dance_keepalive: Arc::new(AtomicBool::new(false)),
            dance_keepalive_spawned: Arc::new(AtomicBool::new(false)),
        }
    }

    pub fn router(&self) -> Router {
        Router::new()
            .route("/v1/meta", get(meta))
            .route("/v1/state", get(state))
            .route("/v1/camera/head", get(camera_head))
            .route("/v1/execute_5pt", post(execute_5pt))
            .route("/v1/motion", post(motion))
            .route("/v1/stop", post(stop))
            .route("/v1/dances", get(list_dances))
            .route("/v1/dance/play", post(dance_play))
            .route("/v1/dance/stop", post(dance_stop))
            .with_state(self.clone())
    }

    fn ensure_dance_keepalive(&self) {
        self.dance_keepalive.store(true, Ordering::Release);
        if self
            .dance_keepalive_spawned
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return;
        }
        let active = self.dance_keepalive.clone();
        let spawned = self.dance_keepalive_spawned.clone();
        let client = self.client.clone();
        tokio::spawn(async move {
            let mut interval = tokio::time::interval(Duration::from_millis(100));
            loop {
                interval.tick().await;
                if !active.load(Ordering::Acquire) {
                    break;
                }
                let snap = client.cached_snapshot();
                if snap.connected && snap.phase == "disarmed" {
                    active.store(false, Ordering::Release);
                    break;
                }
                let c = client.clone();
                let _ = tokio::task::spawn_blocking(move || {
                    if let Ok(cmd) = encode_command(&PolicyCommand::OperatorInput { held: true }) {
                        let _ = submit_command_with_retry(&c, cmd);
                    }
                })
                .await;
            }
            spawned.store(false, Ordering::Release);
        });
    }

    fn stop_dance_keepalive(&self) {
        self.dance_keepalive.store(false, Ordering::Release);
    }
}

struct RunningGuard(Arc<AtomicBool>);
impl Drop for RunningGuard {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

struct DisconnectSoftStopGuard {
    client: RpentPolicyClient,
    armed: bool,
}
impl Drop for DisconnectSoftStopGuard {
    fn drop(&mut self) {
        if !self.armed {
            return;
        }
        let client = self.client.clone();
        if let Ok(handle) = tokio::runtime::Handle::try_current() {
            handle.spawn_blocking(move || {
                let _ = send_stop_with_retry(&client, "soft");
            });
        }
    }
}

fn json_err(status: StatusCode, msg: impl AsRef<str>) -> Response {
    (status, Json(json!({ "error": msg.as_ref() }))).into_response()
}

async fn read_body_bytes(request: Request<Body>, limit: usize) -> Result<axum::body::Bytes, Response> {
    tokio::time::timeout(Duration::from_secs(5), to_bytes(request.into_body(), limit))
        .await
        .map_err(|_| json_err(StatusCode::REQUEST_TIMEOUT, "request body timeout"))?
        .map_err(|_| json_err(StatusCode::PAYLOAD_TOO_LARGE, "request body too large"))
}

async fn read_json_body<T: serde::de::DeserializeOwned>(
    request: Request<Body>,
    limit: usize,
) -> Result<T, Response> {
    let bytes = read_body_bytes(request, limit).await?;
    serde_json::from_slice(&bytes)
        .map_err(|e| json_err(StatusCode::BAD_REQUEST, format!("invalid json: {e}")))
}

async fn fetch_camera_head(url: &str) -> Result<Value, String> {
    use http_body_util::BodyExt;
    let uri: axum::http::Uri = url.parse().map_err(|e| format!("invalid camera url: {e}"))?;
    let host = uri.host().ok_or("camera host missing")?;
    let port = uri.port_u16().unwrap_or(80);
    let addr = format!("{host}:{port}");
    let path = uri
        .path_and_query()
        .map(|pq| pq.as_str())
        .unwrap_or("/v1/camera/head");
    let stream = tokio::time::timeout(Duration::from_millis(800), tokio::net::TcpStream::connect(&addr))
        .await
        .map_err(|_| "camera_connect_timeout".to_string())?
        .map_err(|e| format!("camera_connect: {e}"))?;
    let (mut sender, connection) =
        hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
            .await
            .map_err(|e| format!("camera_handshake: {e}"))?;
    let conn_task = tokio::spawn(async move {
        let _ = connection.await;
    });
    let req = axum::http::Request::builder()
        .uri(path)
        .header(header::HOST, &addr)
        .body(Body::empty())
        .map_err(|e| e.to_string())?;
    let resp = tokio::time::timeout(Duration::from_millis(1500), sender.send_request(req))
        .await
        .map_err(|_| "camera_request_timeout".to_string())?
        .map_err(|e| format!("camera_request: {e}"))?;
    let status = resp.status();
    let bytes = http_body_util::Limited::new(resp.into_body(), 4 * 1024 * 1024)
        .collect()
        .await
        .map_err(|e| format!("camera_body: {e}"))?
        .to_bytes();
    conn_task.abort();
    if status != StatusCode::OK {
        return Err(format!("camera_http_{status}"));
    }
    serde_json::from_slice(&bytes).map_err(|e| format!("camera_json: {e}"))
}

async fn sample_camera_b64(camera_url: Option<&str>) -> Option<String> {
    let url = camera_url?;
    let val = fetch_camera_head(url).await.ok()?;
    val["image_b64"].as_str().map(String::from)
}

async fn meta(State(s): State<RpentApiState>) -> Response {
    let client = s.client.clone();
    let snap = tokio::task::spawn_blocking(move || client.fresh_snapshot())
        .await
        .ok()
        .and_then(Result::ok)
        .unwrap_or_else(|| s.client.cached_snapshot());
    let sha = snap
        .model_artifacts
        .get("human_h1_sha256")
        .and_then(Value::as_str)
        .map(Value::from)
        .unwrap_or(Value::Null);
    Json(json!({
        "api_version": "1.0",
        "embodiment": "q1",
        "control_hz": 50,
        "max_duration_s": 15.0,
        "model_sha256": sha,
    }))
    .into_response()
}

async fn state(State(s): State<RpentApiState>) -> Response {
    let client = s.client.clone();
    let snap = match tokio::task::spawn_blocking(move || client.fresh_snapshot()).await {
        Ok(Ok(snap)) => snap,
        Ok(Err(e)) => return json_err(StatusCode::SERVICE_UNAVAILABLE, e),
        Err(e) => return json_err(StatusCode::SERVICE_UNAVAILABLE, e.to_string()),
    };
    let Some(rpent_state) = snap.rpent_state else {
        return json_err(
            StatusCode::SERVICE_UNAVAILABLE,
            "q1_five_point_state_unavailable",
        );
    };
    Json(rpent_state).into_response()
}

async fn camera_head(State(s): State<RpentApiState>) -> Response {
    let Some(url) = s.camera_url.as_deref() else {
        return json_err(StatusCode::SERVICE_UNAVAILABLE, "head_camera_not_configured");
    };
    match fetch_camera_head(url).await {
        Ok(val) => Json(val).into_response(),
        Err(e) => json_err(StatusCode::SERVICE_UNAVAILABLE, e),
    }
}

#[derive(Deserialize)]
struct Execute5ptBody {
    embodiment: String,
    trajectory_id: String,
    fps: u32,
    robot_pos_w: Vec<[[f32; 3]; 5]>,
    robot_quat_w: Vec<[[f32; 4]; 5]>,
    #[serde(default)]
    return_to_neutral: bool,
    #[serde(default)]
    capture_frames: usize,
}

#[derive(Deserialize)]
struct MotionBody {
    name: String,
    #[serde(default = "default_motion_duration")]
    duration_s: f64,
    #[serde(default)]
    capture_frames: usize,
}

fn default_motion_duration() -> f64 {
    1.0
}

#[derive(Deserialize)]
struct StopBody {
    #[serde(default = "default_stop_mode")]
    mode: String,
}

fn default_stop_mode() -> String {
    "soft".into()
}

fn new_task_id() -> String {
    format!("rpent-{:016x}", rand::random::<u64>())
}

fn encode_command(cmd: &PolicyCommand) -> Result<Value, String> {
    serde_json::to_value(cmd).map_err(|e| format!("serialize_policy_command: {e}"))
}

fn send_stop_with_retry(client: &RpentPolicyClient, mode: &str) -> Result<RpentSnapshot, String> {
    let cmd = encode_command(&PolicyCommand::RpentStop {
        mode: mode.to_owned(),
    })?;
    for _ in 0..3 {
        let snap = client.fresh_snapshot()?;
        match client.send_rpent_command(snap.generation, cmd.clone()) {
            Ok(next) => return Ok(next),
            Err(e) if e == "generation_conflict" || e == "stale_control_generation" => continue,
            Err(e) => return Err(e),
        }
    }
    Err("stop_generation_conflict".into())
}

fn submit_command_with_retry(
    client: &RpentPolicyClient,
    command: Value,
) -> Result<RpentSnapshot, (StatusCode, String)> {
    for _ in 0..2 {
        let snap = client
            .fresh_snapshot()
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, e))?;
        match client.send_rpent_command(snap.generation, command.clone()) {
            Ok(next) => return Ok(next),
            Err(e) if e == "generation_conflict" || e == "stale_control_generation" => continue,
            Err(e) if e.contains("trajectory already running") => {
                return Err((StatusCode::CONFLICT, "trajectory already running".into()));
            }
            Err(e) if e.starts_with("invalid_trajectory:") || e.starts_with("unsupported_motion:") => {
                return Err((StatusCode::BAD_REQUEST, e));
            }
            Err(e) => return Err((StatusCode::CONFLICT, e)),
        }
    }
    Err((StatusCode::CONFLICT, "generation_conflict".into()))
}

async fn wait_for_task_completion(
    s: &RpentApiState,
    task_id: &str,
    expected_duration_s: f64,
    capture_frames: usize,
    guard: &mut DisconnectSoftStopGuard,
) -> Result<Response, Response> {
    let deadline = Instant::now() + Duration::from_secs_f64((expected_duration_s + 10.0).max(5.0));
    let capture_frames = capture_frames.min(16);
    let mut next_sample_idx = 0usize;
    let started = Instant::now();
    let mut head_frames_b64 = Vec::with_capacity(capture_frames);
    let sample_span = expected_duration_s.max(0.1);

    loop {
        if capture_frames > 0 && next_sample_idx < capture_frames {
            let target_t =
                ((next_sample_idx as f64) + 0.5) / (capture_frames as f64) * sample_span;
            if started.elapsed().as_secs_f64() >= target_t {
                if let Some(frame) = sample_camera_b64(s.camera_url.as_deref()).await {
                    head_frames_b64.push(frame);
                }
                next_sample_idx += 1;
            }
        }

        let client = s.client.clone();
        let snap = tokio::task::spawn_blocking(move || client.fresh_snapshot())
            .await
            .map_err(|e| json_err(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()))?
            .map_err(|e| json_err(StatusCode::SERVICE_UNAVAILABLE, e))?;

        let done_task = snap
            .rpent_task
            .as_ref()
            .filter(|t| t["task_id"].as_str() == Some(task_id))
            .filter(|t| t["status"].as_str() != Some("running"))
            .cloned();

        if let Some(task) = done_task {
            guard.armed = false;
            while head_frames_b64.len() < capture_frames && next_sample_idx < capture_frames {
                if let Some(frame) = sample_camera_b64(s.camera_url.as_deref()).await {
                    head_frames_b64.push(frame);
                }
                next_sample_idx += 1;
            }
            let state = snap.rpent_state.unwrap_or(Value::Null);
            let terminated = task["terminated"].as_bool().unwrap_or(false)
                || state["terminated"].as_bool().unwrap_or(false);
            let truncated = task["truncated"].as_bool().unwrap_or(false);
            return Ok(Json(json!({
                "state": state,
                "summary": task["summary"],
                "head_frames_b64": head_frames_b64,
                "terminated": terminated,
                "truncated": truncated,
            }))
            .into_response());
        }

        if snap.phase == "fault" {
            guard.armed = false;
            let state = snap.rpent_state.unwrap_or(Value::Null);
            return Ok(Json(json!({
                "state": state,
                "summary": snap.rpent_task.as_ref().and_then(|t| t.get("summary")).cloned().unwrap_or(Value::Null),
                "head_frames_b64": head_frames_b64,
                "terminated": true,
                "truncated": false,
            }))
            .into_response());
        }

        if Instant::now() >= deadline {
            let client = s.client.clone();
            let _ = tokio::task::spawn_blocking(move || send_stop_with_retry(&client, "soft")).await;
            guard.armed = false;
            return Err(json_err(
                StatusCode::GATEWAY_TIMEOUT,
                "rpent_execution_timeout",
            ));
        }

        tokio::time::sleep(Duration::from_millis(25)).await;
    }
}

async fn execute_5pt(State(s): State<RpentApiState>, request: Request<Body>) -> Response {
    let body: Execute5ptBody = match read_json_body(request, MAX_EXECUTE_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if body.embodiment != "q1" {
        return json_err(StatusCode::BAD_REQUEST, "embodiment must be q1");
    }
    if s.running
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return json_err(StatusCode::CONFLICT, "trajectory already running");
    }
    let _running_guard = RunningGuard(s.running.clone());

    let task_id = new_task_id();
    let expected_duration_s = (body.robot_pos_w.len() as f64) / 50.0 + 0.25;
    let capture_frames = body.capture_frames;
    let cmd = match encode_command(&PolicyCommand::RpentExecute5pt {
        task_id: task_id.clone(),
        trajectory_id: body.trajectory_id,
        fps: body.fps,
        robot_pos_w: body.robot_pos_w,
        robot_quat_w: body.robot_quat_w,
        return_to_neutral: body.return_to_neutral,
    }) {
        Ok(c) => c,
        Err(e) => return json_err(StatusCode::INTERNAL_SERVER_ERROR, e),
    };
    let client = s.client.clone();
    if let Err((status, err)) =
        tokio::task::spawn_blocking(move || submit_command_with_retry(&client, cmd))
            .await
            .unwrap_or_else(|e| Err((StatusCode::INTERNAL_SERVER_ERROR, e.to_string())))
    {
        return json_err(status, err);
    }

    let mut disconnect_guard = DisconnectSoftStopGuard {
        client: s.client.clone(),
        armed: true,
    };
    match wait_for_task_completion(
        &s,
        &task_id,
        expected_duration_s,
        capture_frames,
        &mut disconnect_guard,
    )
    .await
    {
        Ok(resp) | Err(resp) => resp,
    }
}

async fn motion(State(s): State<RpentApiState>, request: Request<Body>) -> Response {
    let body: MotionBody = match read_json_body(request, MAX_SMALL_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if !body.duration_s.is_finite() || body.duration_s <= 0.0 || body.duration_s > 30.0 {
        return json_err(StatusCode::BAD_REQUEST, "invalid duration_s");
    }
    if s.running
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        return json_err(StatusCode::CONFLICT, "trajectory already running");
    }
    let _running_guard = RunningGuard(s.running.clone());

    let task_id = new_task_id();
    let duration_ms = (body.duration_s * 1000.0).round() as u32;
    let cmd = match encode_command(&PolicyCommand::RpentMotion {
        task_id: task_id.clone(),
        name: body.name.clone(),
        duration_ms,
    }) {
        Ok(c) => c,
        Err(e) => return json_err(StatusCode::INTERNAL_SERVER_ERROR, e),
    };
    let client = s.client.clone();
    if let Err((status, err)) =
        tokio::task::spawn_blocking(move || submit_command_with_retry(&client, cmd))
            .await
            .unwrap_or_else(|e| Err((StatusCode::INTERNAL_SERVER_ERROR, e.to_string())))
    {
        return json_err(status, err);
    }

    let mut disconnect_guard = DisconnectSoftStopGuard {
        client: s.client.clone(),
        armed: true,
    };
    let expected_s = if body.name == "getup" {
        body.duration_s.max(8.0)
    } else {
        body.duration_s
    };
    match wait_for_task_completion(
        &s,
        &task_id,
        expected_s,
        body.capture_frames,
        &mut disconnect_guard,
    )
    .await
    {
        Ok(resp) | Err(resp) => resp,
    }
}

async fn stop(State(s): State<RpentApiState>, request: Request<Body>) -> Response {
    let bytes = match read_body_bytes(request, MAX_SMALL_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    let body: StopBody = if bytes.iter().all(|b| b.is_ascii_whitespace()) {
        StopBody {
            mode: "soft".into(),
        }
    } else {
        match serde_json::from_slice(&bytes) {
            Ok(b) => b,
            Err(e) => return json_err(StatusCode::BAD_REQUEST, format!("invalid json: {e}")),
        }
    };
    if !matches!(body.mode.as_str(), "soft" | "estop") {
        return json_err(StatusCode::BAD_REQUEST, "mode must be soft or estop");
    }
    if body.mode == "estop" {
        s.stop_dance_keepalive();
    }
    let client = s.client.clone();
    let mode = body.mode.clone();
    match tokio::task::spawn_blocking(move || send_stop_with_retry(&client, &mode)).await {
        Ok(Ok(_)) => Json(json!({ "ok": true, "mode": body.mode })).into_response(),
        Ok(Err(e)) => json_err(StatusCode::CONFLICT, e),
        Err(e) => json_err(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
    }
}

#[derive(Deserialize)]
struct DancePlayBody {
    #[serde(alias = "clip")]
    name: String,
}

#[derive(Deserialize)]
struct DanceStopBody {
    #[serde(default = "default_dance_stop_mode")]
    mode: String,
}

fn default_dance_stop_mode() -> String {
    "stand".into()
}

async fn list_dances(State(s): State<RpentApiState>) -> Response {
    let client = s.client.clone();
    let snap = match tokio::task::spawn_blocking(move || client.fresh_snapshot()).await {
        Ok(Ok(snap)) => snap,
        Ok(Err(e)) => return json_err(StatusCode::SERVICE_UNAVAILABLE, e),
        Err(e) => return json_err(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
    };
    Json(json!({
        "ok": true,
        "connected": snap.connected,
        "execution_available": snap.execution_available,
        "phase": snap.phase,
        "selected_clip": snap.selected_clip,
        "dances": snap.clips,
    }))
    .into_response()
}

async fn dance_play(State(s): State<RpentApiState>, request: Request<Body>) -> Response {
    let body: DancePlayBody = match read_json_body(request, MAX_SMALL_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    let name = body.name.trim().to_string();
    if name.is_empty() || name.len() > 256 || name.chars().any(char::is_control) {
        return json_err(StatusCode::BAD_REQUEST, "invalid dance name");
    }
    let client = s.client.clone();
    let snap = match tokio::task::spawn_blocking(move || client.fresh_snapshot()).await {
        Ok(Ok(snap)) => snap,
        Ok(Err(e)) => return json_err(StatusCode::SERVICE_UNAVAILABLE, e),
        Err(e) => return json_err(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
    };
    if !snap.connected || snap.runtime_read_only || !snap.execution_available {
        return json_err(StatusCode::CONFLICT, "robot execution unavailable");
    }
    if !snap.clips.is_empty() && !snap.clips.iter().any(|c| c == &name) {
        return (
            StatusCode::BAD_REQUEST,
            Json(json!({
                "error": format!("unknown dance: {name}"),
                "available_dances": snap.clips,
            })),
        )
            .into_response();
    }

    let phase = snap.phase.clone();
    let already_selected = snap.selected_clip.as_deref() == Some(name.as_str());
    let client = s.client.clone();
    let dance_name = name.clone();
    let result = tokio::task::spawn_blocking(move || -> Result<RpentSnapshot, (StatusCode, String)> {
        let send = |cmd: PolicyCommand| -> Result<(), (StatusCode, String)> {
            let encoded = encode_command(&cmd)
                .map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, e))?;
            submit_command_with_retry(&client, encoded).map(|_| ())
        };
        if phase == "running" {
            send(PolicyCommand::SelectMotion(dance_name))?;
            send(PolicyCommand::OperatorInput { held: true })?;
        } else {
            if phase != "ready" || !already_selected {
                send(PolicyCommand::SelectMotion(dance_name))?;
                send(PolicyCommand::Prepare {
                    mode: edge_core::execution::Mode::Motion,
                })?;
            }
            send(PolicyCommand::Start)?;
            send(PolicyCommand::OperatorInput { held: true })?;
        }
        client
            .fresh_snapshot()
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, e))
    })
    .await
    .unwrap_or_else(|e| Err((StatusCode::INTERNAL_SERVER_ERROR, e.to_string())));

    match result {
        Ok(updated) => {
            s.ensure_dance_keepalive();
            Json(json!({
                "ok": true,
                "action": "play",
                "name": name,
                "phase": updated.phase,
                "selected_clip": updated.selected_clip,
            }))
            .into_response()
        }
        Err((status, err)) => json_err(status, err),
    }
}

async fn dance_stop(State(s): State<RpentApiState>, request: Request<Body>) -> Response {
    let bytes = match read_body_bytes(request, MAX_SMALL_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    let body: DanceStopBody = if bytes.iter().all(|b| b.is_ascii_whitespace()) {
        DanceStopBody {
            mode: default_dance_stop_mode(),
        }
    } else {
        match serde_json::from_slice(&bytes) {
            Ok(b) => b,
            Err(e) => return json_err(StatusCode::BAD_REQUEST, format!("invalid json: {e}")),
        }
    };
    if !matches!(body.mode.as_str(), "stand" | "disarm" | "stop") {
        return json_err(
            StatusCode::BAD_REQUEST,
            "mode must be stand, disarm, or stop",
        );
    }
    let keep_standing = body.mode == "stand";
    if !keep_standing {
        s.stop_dance_keepalive();
    }
    let client = s.client.clone();
    let result = tokio::task::spawn_blocking(move || -> Result<RpentSnapshot, (StatusCode, String)> {
        let cmd = if keep_standing {
            PolicyCommand::StopAndStand
        } else {
            PolicyCommand::Stop
        };
        let encoded = encode_command(&cmd).map_err(|e| (StatusCode::INTERNAL_SERVER_ERROR, e))?;
        submit_command_with_retry(&client, encoded)?;
        if keep_standing {
            if let Ok(held) = encode_command(&PolicyCommand::OperatorInput { held: true }) {
                let _ = submit_command_with_retry(&client, held);
            }
        }
        client
            .fresh_snapshot()
            .map_err(|e| (StatusCode::SERVICE_UNAVAILABLE, e))
    })
    .await
    .unwrap_or_else(|e| Err((StatusCode::INTERNAL_SERVER_ERROR, e.to_string())));

    match result {
        Ok(updated) => {
            if keep_standing && updated.phase == "running" {
                s.ensure_dance_keepalive();
            }
            Json(json!({
                "ok": true,
                "action": "stop",
                "mode": body.mode,
                "phase": updated.phase,
                "selected_clip": updated.selected_clip,
            }))
            .into_response()
        }
        Err((status, err)) => json_err(status, err),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::policy_remote::RemotePolicyBackend;
    use http_body_util::BodyExt;
    use std::path::PathBuf;
    use tower::ServiceExt;

    fn test_router() -> Router {
        let backend = RemotePolicyBackend::connect(PathBuf::from(
            "/tmp/embodied-edge-missing-rpent-test.sock",
        ))
        .expect("connect initializes handle");
        RpentApiState::new(backend.rpent_client(), None).router()
    }

    async fn json_body(response: axum::response::Response) -> Value {
        let bytes = response
            .into_body()
            .collect()
            .await
            .expect("body")
            .to_bytes();
        serde_json::from_slice(&bytes).expect("valid json")
    }

    #[tokio::test]
    async fn meta_returns_q1_spec() {
        let resp = test_router()
            .oneshot(
                Request::builder()
                    .uri("/v1/meta")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let body = json_body(resp).await;
        assert_eq!(body["api_version"], "1.0");
        assert_eq!(body["embodiment"], "q1");
        assert_eq!(body["control_hz"], 50);
        assert_eq!(body["max_duration_s"], 15.0);
    }

    #[tokio::test]
    async fn state_and_camera_return_503_when_unavailable() {
        let app = test_router();
        let state_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .uri("/v1/state")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(state_resp.status(), StatusCode::SERVICE_UNAVAILABLE);

        let cam_resp = app
            .oneshot(
                Request::builder()
                    .uri("/v1/camera/head")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(cam_resp.status(), StatusCode::SERVICE_UNAVAILABLE);
    }

    #[tokio::test]
    async fn execute_motion_and_stop_validate_inputs() {
        let app = test_router();
        let exec_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/execute_5pt")
                    .header(header::CONTENT_TYPE, "application/json")
                    .body(Body::from(
                        json!({
                            "embodiment": "g1",
                            "trajectory_id": "bad",
                            "fps": 50,
                            "robot_pos_w": [vec![[0.0, 0.0, 0.42]; 5]],
                            "robot_quat_w": [vec![[1.0, 0.0, 0.0, 0.0]; 5]],
                        })
                        .to_string(),
                    ))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(exec_resp.status(), StatusCode::BAD_REQUEST);

        let motion_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/motion")
                    .header(header::CONTENT_TYPE, "application/json")
                    .body(Body::from(r#"{"name":"neutral","duration_s":0.0}"#))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(motion_resp.status(), StatusCode::BAD_REQUEST);

        let stop_resp = app
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/stop")
                    .header(header::CONTENT_TYPE, "application/json")
                    .body(Body::from(r#"{"mode":"hard"}"#))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(stop_resp.status(), StatusCode::BAD_REQUEST);
    }

    #[test]
    fn policy_commands_roundtrip_with_edge_core() {
        let exec = encode_command(&PolicyCommand::RpentExecute5pt {
            task_id: "t1".into(),
            trajectory_id: "walk".into(),
            fps: 50,
            robot_pos_w: vec![[[0.0, 0.0, 0.42]; 5]],
            robot_quat_w: vec![[[1.0, 0.0, 0.0, 0.0]; 5]],
            return_to_neutral: false,
        })
        .unwrap();
        assert_eq!(exec["kind"], "rpent_execute5pt");
        assert!(matches!(
            serde_json::from_value::<PolicyCommand>(exec).unwrap(),
            PolicyCommand::RpentExecute5pt { .. }
        ));

        let motion = encode_command(&PolicyCommand::RpentMotion {
            task_id: "t2".into(),
            name: "neutral".into(),
            duration_ms: 1000,
        })
        .unwrap();
        assert_eq!(motion["kind"], "rpent_motion");
        assert!(matches!(
            serde_json::from_value::<PolicyCommand>(motion).unwrap(),
            PolicyCommand::RpentMotion { .. }
        ));

        let stop = encode_command(&PolicyCommand::RpentStop {
            mode: "soft".into(),
        })
        .unwrap();
        assert_eq!(stop["kind"], "rpent_stop");
        assert!(matches!(
            serde_json::from_value::<PolicyCommand>(stop).unwrap(),
            PolicyCommand::RpentStop { .. }
        ));
    }

    #[tokio::test]
    async fn dance_endpoints_validate_inputs() {
        let app = test_router();
        let bad_play = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/dance/play")
                    .header(header::CONTENT_TYPE, "application/json")
                    .body(Body::from(r#"{"name":"   "}"#))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(bad_play.status(), StatusCode::BAD_REQUEST);

        let bad_stop = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/dance/stop")
                    .header(header::CONTENT_TYPE, "application/json")
                    .body(Body::from(r#"{"mode":"invalid"}"#))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(bad_stop.status(), StatusCode::BAD_REQUEST);

        let dances_resp = app
            .oneshot(
                Request::builder()
                    .uri("/v1/dances")
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(dances_resp.status(), StatusCode::SERVICE_UNAVAILABLE);
    }
}

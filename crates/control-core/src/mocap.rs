//! Same-origin, read-only view of the independent mocap receiver.
use axum::{
    body::Body,
    extract::State,
    http::{header, HeaderMap, Request, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
    Json, Router,
};
use edge_core::mocap::{
    MocapCounters, MocapFrame, MocapState, PoseSample, SourceKind, FRAME_PROFILE, FRAME_SCHEMA,
    LEGACY_PRODUCER, STATE_SCHEMA,
};
use http_body_util::BodyExt;
use hyper_util::rt::TokioIo;
use std::{collections::HashSet, net::SocketAddr, time::Duration};

#[derive(Clone)]
struct View {
    hosts: HashSet<String>,
    receiver: Option<SocketAddr>,
}

/// Existing robot consoles may opt into a local/SSH-forwarded receiver.
pub fn router(allowed_hosts: Vec<String>) -> Router {
    let configured =
        std::env::var("EMBODIED_MOCAP_ADDR").unwrap_or_else(|_| "127.0.0.1:8770".into());
    let receiver = configured
        .parse::<SocketAddr>()
        .ok()
        .filter(|p| p.ip().is_loopback() && p.port() != 0);
    build_router(allowed_hosts, receiver)
}

pub fn router_with_receiver(
    allowed_hosts: Vec<String>,
    receiver: SocketAddr,
) -> Result<Router, String> {
    if !receiver.ip().is_loopback() || receiver.port() == 0 {
        return Err("mocap receiver must be a nonzero loopback endpoint; use an SSH tunnel for remote capture".into());
    }
    Ok(build_router(allowed_hosts, Some(receiver)))
}

fn build_router(hosts: Vec<String>, receiver: Option<SocketAddr>) -> Router {
    Router::new()
        .route("/mocap", get(page))
        .route("/mocap.js", get(js))
        .route("/mocap.css", get(css))
        .route("/v1/inputs/mocap/state", get(status))
        .with_state(View {
            hosts: hosts.into_iter().collect(),
            receiver,
        })
}

fn host_ok(view: &View, headers: &HeaderMap) -> bool {
    headers
        .get(header::HOST)
        .and_then(|h| h.to_str().ok())
        .and_then(|s| s.parse::<axum::http::uri::Authority>().ok())
        .is_some_and(|a| view.hosts.contains(a.host().trim_matches(['[', ']'])))
}
fn secured(mut response: Response) -> Response {
    let h = response.headers_mut();
    h.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    h.insert("X-Content-Type-Options", "nosniff".parse().unwrap());
    h.insert("Content-Security-Policy","default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'".parse().unwrap());
    response
}
fn asset(view: &View, headers: &HeaderMap, content: &'static str, mime: &'static str) -> Response {
    if !host_ok(view, headers) {
        return StatusCode::FORBIDDEN.into_response();
    }
    secured(([(header::CONTENT_TYPE, mime)], content).into_response())
}
async fn page(State(view): State<View>, headers: HeaderMap) -> Response {
    asset(
        &view,
        &headers,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/app/mocap.html"
        )),
        "text/html; charset=utf-8",
    )
}
async fn js(State(view): State<View>, headers: HeaderMap) -> Response {
    asset(
        &view,
        &headers,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/components/mocap.js"
        )),
        "text/javascript; charset=utf-8",
    )
}
async fn css(State(view): State<View>, headers: HeaderMap) -> Response {
    asset(
        &view,
        &headers,
        include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../console-web/src/app/mocap.css"
        )),
        "text/css; charset=utf-8",
    )
}
fn unavailable(reason: &str) -> MocapState {
    MocapState {
        schema: STATE_SCHEMA.into(),
        source_kind: None,
        connected: false,
        streaming: false,
        data_ready: false,
        native_data_ready: false,
        teleop_available: false,
        reasons: vec![reason.into()],
        receive_age_ms: None,
        frame: None,
        counters: MocapCounters {
            accepted: "0".into(),
            rejected: "0".into(),
            duplicates: "0".into(),
            sequence_gaps: "0".into(),
            callback_overflow: "0".into(),
            recording_errors: "0".into(),
        },
        recording: serde_json::Value::Null,
    }
}
struct AbortConnection(tokio::task::JoinHandle<()>);
fn decimal(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 20
        && value.bytes().all(|b| b.is_ascii_digit())
        && value.parse::<u64>().is_ok()
}
fn pose_valid(pose: &PoseSample) -> bool {
    let norm = pose
        .quaternion_xyzw
        .iter()
        .map(|v| v * v)
        .sum::<f64>()
        .sqrt();
    pose.position_m.iter().all(|v| v.is_finite())
        && norm.is_finite()
        && (norm - 1.).abs() <= 0.01
        && pose.source_timestamp_ns.as_deref().is_none_or(decimal)
}
fn frame_valid(frame: &MocapFrame) -> bool {
    let id = |s: &str| !s.is_empty() && s.len() <= 128 && !s.chars().any(char::is_control);
    frame.schema == FRAME_SCHEMA
        && frame.frame_profile_id == FRAME_PROFILE
        && frame.producer_schema == LEGACY_PRODUCER
        && id(&frame.source_id)
        && id(&frame.device_id)
        && id(&frame.stream_id)
        && decimal(&frame.packet_sequence)
        && decimal(&frame.capture_monotonic_ns)
        && frame.source_timestamp_ns.as_deref().is_none_or(decimal)
        && frame.head.as_ref().is_none_or(pose_valid)
        && [&frame.left_controller, &frame.right_controller]
            .iter()
            .all(|c| {
                c.as_ref().is_none_or(|c| {
                    pose_valid(&c.pose)
                        && c.grip
                            .is_none_or(|v| v.is_finite() && (0. ..=1.).contains(&v))
                        && c.trigger
                            .is_none_or(|v| v.is_finite() && (0. ..=1.).contains(&v))
                        && c.joystick.is_none_or(|v| {
                            v.iter().all(|v| v.is_finite() && (-1. ..=1.).contains(v))
                        })
                })
            })
        && frame.body.as_ref().is_none_or(|b| {
            b.joints.len() == 24
                && b.joints.iter().all(pose_valid)
                && b.source_timestamp_ns.as_deref().is_none_or(decimal)
        })
}
impl Drop for AbortConnection {
    fn drop(&mut self) {
        self.0.abort();
    }
}
async fn fetch(receiver: SocketAddr) -> Result<MocapState, String> {
    let stream = tokio::net::TcpStream::connect(receiver)
        .await
        .map_err(|_| "receiver_unavailable")?;
    let (mut sender, connection) = hyper::client::conn::http1::Builder::new()
        .max_buf_size(32768)
        .handshake(TokioIo::new(stream))
        .await
        .map_err(|_| "receiver_http_error")?;
    let _connection = AbortConnection(tokio::spawn(async move {
        let _ = connection.await;
    }));
    let request = Request::builder()
        .uri("/v1/mocap/state")
        .header(header::HOST, receiver.to_string())
        .body(Body::empty())
        .map_err(|_| "receiver_http_error")?;
    let response = sender
        .send_request(request)
        .await
        .map_err(|_| "receiver_http_error")?;
    if !response.status().is_success() {
        return Err("receiver_http_error".into());
    }
    let bytes = http_body_util::Limited::new(response.into_body(), 128 * 1024)
        .collect()
        .await
        .map_err(|_| "receiver_body_limit_or_error")?
        .to_bytes();
    let mut state: MocapState =
        serde_json::from_slice(&bytes).map_err(|_| "receiver_invalid_state")?;
    if state.schema != STATE_SCHEMA
        || state.teleop_available
        // This release implements only an unverified legacy producer profile.
        || state.data_ready || state.native_data_ready
        || state.frame.as_ref().is_some_and(|f|!frame_valid(f))
        || state
            .frame
            .as_ref()
            .is_some_and(|f| Some(f.source_kind) != state.source_kind)
    {
        return Err("receiver_invalid_state".into());
    }
    if !state.connected || !state.streaming {
        state.frame = None;
        state.data_ready = false;
        state.native_data_ready = false;
    }
    if state.source_kind != Some(SourceKind::Native) {
        state.native_data_ready = false;
    }
    Ok(state)
}
async fn status(State(view): State<View>, headers: HeaderMap) -> Response {
    if !host_ok(&view, &headers) {
        return StatusCode::FORBIDDEN.into_response();
    }
    let result = match view.receiver {
        Some(receiver) => tokio::time::timeout(Duration::from_millis(500), fetch(receiver))
            .await
            .unwrap_or_else(|_| Err("receiver_timeout".into())),
        None => Err("receiver_configuration_invalid".into()),
    };
    match result {
        Ok(state) => secured(Json(state).into_response()),
        Err(reason) => {
            secured((StatusCode::SERVICE_UNAVAILABLE, Json(unavailable(&reason))).into_response())
        }
    }
}

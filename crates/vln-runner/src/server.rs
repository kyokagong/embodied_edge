//! Axum HTTP control plane, binary-framed WebSocket inference stream (`WS /v1/vln/stream`),
//! optional Bearer authentication, and optional local Unix socket compatibility server.

use crate::diagnostics::InferLogger;
use crate::session_mgr::SessionManager;
use axum::{
    extract::{
        ws::{Message, WebSocket, WebSocketUpgrade},
        DefaultBodyLimit, Multipart, Path, State,
    },
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Response},
    routing::{delete, get, post},
    Json, Router,
};
use base64::Engine as _;
use edge_core::{
    policy_rpc::{read_frame, write_frame},
    vln::{
        decode_vln_binary_frame, VlnSessionCreateRequest, VlnStepHttpRequest, VlnStepMeta,
        VlnStepResponse,
    },
};
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use std::{
    fs,
    os::unix::net::{UnixListener, UnixStream},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::Duration,
};
use tokio::time::timeout;

pub struct VlnServerState {
    pub sessions: Arc<SessionManager>,
    pub logger: Arc<InferLogger>,
    pub auth_token: Option<String>,
    pub max_image_bytes: usize,
    pub step_watchdog: Duration,
}

impl VlnServerState {
    fn check_auth(&self, headers: &HeaderMap) -> Result<(), (StatusCode, Json<Value>)> {
        let Some(expected) = self.auth_token.as_deref() else {
            return Ok(());
        };
        let auth = headers
            .get(header::AUTHORIZATION)
            .and_then(|v| v.to_str().ok())
            .unwrap_or("");
        let expected_hdr = format!("Bearer {expected}");
        if auth == expected_hdr {
            Ok(())
        } else {
            Err((
                StatusCode::UNAUTHORIZED,
                Json(json!({
                    "ok": false,
                    "error_code": "unauthorized",
                    "error": "missing or invalid bearer token",
                })),
            ))
        }
    }
}

pub fn build_router(state: Arc<VlnServerState>) -> Router {
    // Allow generous body limit for JSON+base64 (~1.37x raw JPEG) or multipart envelope.
    let body_limit = (state.max_image_bytes * 2).max(1_048_576);
    Router::new()
        .route("/health", get(handle_health))
        .route("/v1/vln/health", get(handle_health))
        .route("/v1/vln/sessions", post(handle_create_session))
        .route("/v1/vln/sessions/{session_id}", delete(handle_delete_session))
        .route("/v1/vln/step", post(handle_http_step))
        .route("/v1/vln/stream", get(handle_ws_upgrade))
        .layer(DefaultBodyLimit::max(body_limit))
        .with_state(state)
}

async fn handle_health(State(state): State<Arc<VlnServerState>>) -> impl IntoResponse {
    let status = state.sessions.service_status();
    (StatusCode::OK, Json(status))
}

async fn handle_create_session(
    State(state): State<Arc<VlnServerState>>,
    headers: HeaderMap,
    Json(req): Json<VlnSessionCreateRequest>,
) -> Response {
    if let Err(resp) = state.check_auth(&headers) {
        return resp.into_response();
    }
    let sessions = Arc::clone(&state.sessions);
    let reply = tokio::task::spawn_blocking(move || sessions.create_session(req))
        .await
        .unwrap_or_else(|e| edge_core::vln::VlnSessionCreateResponse {
            ok: false,
            session_id: String::new(),
            generation: 0,
            idle_ttl_s: 0,
            model_id: String::new(),
            quant_mode: String::new(),
            error_code: Some("internal_error".into()),
            error: Some(format!("join error: {e}")),
        });
    let code = if reply.ok {
        StatusCode::OK
    } else if reply.error_code.as_deref() == Some("max_sessions_reached") {
        StatusCode::TOO_MANY_REQUESTS
    } else {
        StatusCode::BAD_REQUEST
    };
    (code, Json(reply)).into_response()
}

async fn handle_delete_session(
    State(state): State<Arc<VlnServerState>>,
    headers: HeaderMap,
    Path(session_id): Path<String>,
) -> Response {
    if let Err(resp) = state.check_auth(&headers) {
        return resp.into_response();
    }
    let sessions = Arc::clone(&state.sessions);
    let reply = tokio::task::spawn_blocking(move || sessions.delete_session(&session_id))
        .await
        .unwrap_or_else(|e| edge_core::vln::VlnSessionDeleteResponse {
            ok: false,
            session_id: String::new(),
            removed: false,
            error: Some(format!("join error: {e}")),
        });
    (StatusCode::OK, Json(reply)).into_response()
}

async fn run_step_with_watchdog(
    state: Arc<VlnServerState>,
    transport: &'static str,
    meta: VlnStepMeta,
    image_bytes: Vec<u8>,
) -> VlnStepResponse {
    if image_bytes.is_empty() {
        let resp = VlnStepResponse::error_from_meta(&meta, "empty_image", "empty image payload");
        state.logger.record(transport, &image_bytes, &resp);
        return resp;
    }
    if image_bytes.len() > state.max_image_bytes {
        let resp = VlnStepResponse::error_from_meta(
            &meta,
            "payload_too_large",
            format!(
                "image payload {} bytes exceeds limit {}",
                image_bytes.len(),
                state.max_image_bytes
            ),
        );
        state.logger.record(transport, &image_bytes, &resp);
        return resp;
    }

    let sessions = Arc::clone(&state.sessions);
    let meta_clone = meta.clone();
    let img_clone = image_bytes.clone();
    let fut = tokio::task::spawn_blocking(move || sessions.infer_step(&meta_clone, &img_clone));
    let resp = match timeout(state.step_watchdog, fut).await {
        Ok(Ok(r)) => r,
        Ok(Err(e)) => {
            VlnStepResponse::error_from_meta(&meta, "worker_panic", format!("join error: {e}"))
        }
        Err(_) => VlnStepResponse::error_from_meta(
            &meta,
            "infer_timeout",
            format!(
                "step exceeded server watchdog ({} ms)",
                state.step_watchdog.as_millis()
            ),
        ),
    };
    state.logger.record(transport, &image_bytes, &resp);
    resp
}

/// `POST /v1/vln/step` supporting both `application/json` (`VlnStepHttpRequest`)
/// and `multipart/form-data` (`meta` JSON field + `image` binary field).
async fn handle_http_step(
    State(state): State<Arc<VlnServerState>>,
    headers: HeaderMap,
    req: axum::extract::Request,
) -> Response {
    if let Err(resp) = state.check_auth(&headers) {
        return resp.into_response();
    }
    let content_type = headers
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .unwrap_or("")
        .to_ascii_lowercase();

    let (meta, image_bytes) = if content_type.starts_with("multipart/form-data") {
        let mut mp: Multipart =
            match <Multipart as axum::extract::FromRequest<_>>::from_request(req, &state).await {
            Ok(m) => m,
            Err(e) => {
                return (
                    StatusCode::BAD_REQUEST,
                    Json(json!({ "ok": false, "error_code": "invalid_multipart", "error": format!("{e}") })),
                )
                    .into_response();
            }
        };
        let parsed: Result<(VlnStepMeta, Vec<u8>), String> =
            parse_multipart_step(&mut mp, state.max_image_bytes).await;
        match parsed {
            Ok(pair) => pair,
            Err(e) => {
                let code = if e.contains("payload_too_large") {
                    StatusCode::PAYLOAD_TOO_LARGE
                } else {
                    StatusCode::BAD_REQUEST
                };
                return (
                    code,
                    Json(json!({ "ok": false, "error_code": "invalid_step_request", "error": e })),
                )
                    .into_response();
            }
        }
    } else {
        let body_bytes = match axum::body::to_bytes(req.into_body(), state.max_image_bytes * 2 + 65536).await {
            Ok(b) => b,
            Err(e) => {
                return (
                    StatusCode::PAYLOAD_TOO_LARGE,
                    Json(json!({ "ok": false, "error_code": "payload_too_large", "error": format!("{e}") })),
                )
                    .into_response();
            }
        };
        let step_req: VlnStepHttpRequest = match serde_json::from_slice(&body_bytes) {
            Ok(r) => r,
            Err(e) => {
                return (
                    StatusCode::BAD_REQUEST,
                    Json(json!({ "ok": false, "error_code": "invalid_json", "error": format!("{e}") })),
                )
                    .into_response();
            }
        };
        let decoded = match base64::engine::general_purpose::STANDARD.decode(&step_req.image_jpeg_b64) {
            Ok(b) => b,
            Err(e) => {
                return (
                    StatusCode::BAD_REQUEST,
                    Json(json!({ "ok": false, "error_code": "invalid_base64", "error": format!("{e}") })),
                )
                    .into_response();
            }
        };
        (step_req.meta, decoded)
    };

    let resp = run_step_with_watchdog(state, "http", meta, image_bytes).await;
    let status = match resp.error_code.as_deref() {
        None => StatusCode::OK,
        Some("payload_too_large") => StatusCode::PAYLOAD_TOO_LARGE,
        Some("session_expired") | Some("session_not_found") => StatusCode::GONE,
        Some("infer_timeout") => StatusCode::GATEWAY_TIMEOUT,
        _ => StatusCode::BAD_REQUEST,
    };
    (status, Json(resp)).into_response()
}

async fn parse_multipart_step(
    mp: &mut Multipart,
    max_image_bytes: usize,
) -> Result<(VlnStepMeta, Vec<u8>), String> {
    let mut meta: Option<VlnStepMeta> = None;
    let mut image: Option<Vec<u8>> = None;
    while let Some(field) = mp
        .next_field()
        .await
        .map_err(|e| format!("multipart field error: {e}"))?
    {
        let name = field.name().unwrap_or("").to_string();
        let data = field
            .bytes()
            .await
            .map_err(|e| format!("multipart read error: {e}"))?;
        if name == "meta" || name == "metadata" {
            let m: VlnStepMeta = serde_json::from_slice(&data)
                .map_err(|e| format!("invalid meta json in multipart: {e}"))?;
            meta = Some(m);
        } else if name == "image" || name == "frame" {
            if data.len() > max_image_bytes {
                return Err(format!(
                    "payload_too_large: {} > {max_image_bytes}",
                    data.len()
                ));
            }
            image = Some(data.to_vec());
        }
    }
    let meta = meta.ok_or("multipart missing 'meta' field")?;
    let image = image.ok_or("multipart missing 'image' field")?;
    Ok((meta, image))
}

async fn handle_ws_upgrade(
    ws: WebSocketUpgrade,
    State(state): State<Arc<VlnServerState>>,
    headers: HeaderMap,
) -> Response {
    if let Err(resp) = state.check_auth(&headers) {
        return resp.into_response();
    }
    // Cap incoming WS message frame size (header + raw image + small framing margin).
    let max_frame = state.max_image_bytes + 32_768;
    ws.max_frame_size(max_frame)
        .max_message_size(max_frame)
        .on_upgrade(move |socket| handle_ws_connection(socket, state))
}

async fn handle_ws_connection(socket: WebSocket, state: Arc<VlnServerState>) {
    let (mut tx, mut rx) = socket.split();
    while let Some(Ok(msg)) = rx.next().await {
        match msg {
            Message::Binary(bytes) => {
                let (meta, jpeg) = match decode_vln_binary_frame(&bytes, state.max_image_bytes) {
                    Ok((m, img)) => (m, img.to_vec()),
                    Err(e) => {
                        let code = if e.contains("image_payload_too_large") {
                            "payload_too_large"
                        } else {
                            "invalid_binary_frame"
                        };
                        let err_json = json!({
                            "ok": false,
                            "session_id": "",
                            "generation": 0,
                            "step_index": 0,
                            "client_frame_mono_ms": 0,
                            "client_send_mono_ms": 0,
                            "waypoints_local": [],
                            "should_stop": false,
                            "stop_confidence": 0.0,
                            "vit_ms": 0.0,
                            "llm_ms": 0.0,
                            "server_infer_ms": 0.0,
                            "cache_hit_frames": 0,
                            "error_code": code,
                            "error": e,
                        });
                        if tx.send(Message::Text(err_json.to_string().into())).await.is_err() {
                            break;
                        }
                        continue;
                    }
                };
                let resp = run_step_with_watchdog(Arc::clone(&state), "ws", meta, jpeg).await;
                let text = serde_json::to_string(&resp).unwrap_or_else(|_| {
                    r#"{"ok":false,"error_code":"serialize_error"}"#.to_string()
                });
                if tx.send(Message::Text(text.into())).await.is_err() {
                    break;
                }
            }
            Message::Text(text) => {
                // Allow lightweight JSON ping/health or JSON+base64 step over WS text frames too.
                if let Ok(v) = serde_json::from_str::<Value>(&text) {
                    if v.get("kind").and_then(|k| k.as_str()) == Some("health") {
                        let status = state.sessions.service_status();
                        let reply = json!({ "ok": true, "kind": "health", "status": status });
                        if tx.send(Message::Text(reply.to_string().into())).await.is_err() {
                            break;
                        }
                        continue;
                    }
                }
                if let Ok(step_req) = serde_json::from_str::<VlnStepHttpRequest>(&text) {
                    match base64::engine::general_purpose::STANDARD.decode(&step_req.image_jpeg_b64) {
                        Ok(jpeg) => {
                            let resp =
                                run_step_with_watchdog(Arc::clone(&state), "ws_json", step_req.meta, jpeg)
                                    .await;
                            let out = serde_json::to_string(&resp).unwrap_or_default();
                            if tx.send(Message::Text(out.into())).await.is_err() {
                                break;
                            }
                        }
                        Err(e) => {
                            let resp = VlnStepResponse::error_from_meta(
                                &step_req.meta,
                                "invalid_base64",
                                format!("{e}"),
                            );
                            let out = serde_json::to_string(&resp).unwrap_or_default();
                            if tx.send(Message::Text(out.into())).await.is_err() {
                                break;
                            }
                        }
                    }
                }
            }
            Message::Ping(p) => {
                if tx.send(Message::Pong(p)).await.is_err() {
                    break;
                }
            }
            Message::Close(_) => break,
            Message::Pong(_) => {}
        }
    }
}

/// Optional local Unix domain socket server (`--socket`) using `edge_core::policy_rpc`
/// length-prefixed JSON framing for single-host loopback testing.
pub fn spawn_unix_socket_server(
    socket_path: PathBuf,
    state: Arc<VlnServerState>,
    stop: Arc<AtomicBool>,
) -> Result<thread::JoinHandle<()>, String> {
    if let Some(parent) = socket_path.parent() {
        fs::create_dir_all(parent).map_err(|e| format!("create socket parent: {e}"))?;
    }
    let _ = fs::remove_file(&socket_path);
    let listener = UnixListener::bind(&socket_path)
        .map_err(|e| format!("bind unix socket {}: {e}", socket_path.display()))?;
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("unix socket set_nonblocking: {e}"))?;

    let handle = thread::Builder::new()
        .name("vln-unix-ipc".into())
        .spawn(move || {
            while !stop.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        let _ = stream.set_nonblocking(false);
                        let st = Arc::clone(&state);
                        let _ = thread::Builder::new()
                            .name("vln-unix-req".into())
                            .spawn(move || handle_unix_stream(stream, &st));
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(10));
                    }
                    Err(_) => thread::sleep(Duration::from_millis(25)),
                }
            }
            let _ = fs::remove_file(&socket_path);
        })
        .map_err(|e| format!("spawn unix socket thread: {e}"))?;
    Ok(handle)
}

fn handle_unix_stream(mut stream: UnixStream, state: &VlnServerState) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));
    let req: Value = match read_frame(&mut stream) {
        Ok(v) => v,
        Err(_) => return,
    };
    let kind = req["kind"].as_str().unwrap_or("");
    let reply = match kind {
        "health" | "status" => json!({
            "ok": true,
            "status": state.sessions.service_status(),
        }),
        "create_session" => match serde_json::from_value::<VlnSessionCreateRequest>(req["request"].clone()) {
            Ok(r) => {
                let resp = state.sessions.create_session(r);
                json!({ "ok": resp.ok, "response": resp })
            }
            Err(e) => json!({ "ok": false, "error": format!("invalid_create_session:{e}") }),
        },
        "delete_session" => {
            let sid = req["session_id"].as_str().unwrap_or("");
            let resp = state.sessions.delete_session(sid);
            json!({ "ok": resp.ok, "response": resp })
        }
        "step" => match serde_json::from_value::<VlnStepHttpRequest>(req["request"].clone()) {
            Ok(step_req) => match base64::engine::general_purpose::STANDARD.decode(&step_req.image_jpeg_b64) {
                Ok(img) if img.len() <= state.max_image_bytes => {
                    let resp = state.sessions.infer_step(&step_req.meta, &img);
                    state.logger.record("unix", &img, &resp);
                    json!({ "ok": resp.ok, "response": resp })
                }
                Ok(img) => {
                    let resp = VlnStepResponse::error_from_meta(
                        &step_req.meta,
                        "payload_too_large",
                        format!("{} > {}", img.len(), state.max_image_bytes),
                    );
                    json!({ "ok": false, "response": resp })
                }
                Err(e) => json!({ "ok": false, "error": format!("invalid_base64:{e}") }),
            },
            Err(e) => json!({ "ok": false, "error": format!("invalid_step_request:{e}") }),
        },
        _ => json!({ "ok": false, "error": format!("unknown_vln_ipc_kind:{kind}") }),
    };
    let _ = write_frame(&mut stream, &reply);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::mock::MockVlnEngine;
    use axum::body::Body;
    use axum::http::Request;
    use edge_core::vln::{encode_vln_binary_frame, VlnServiceStatus, VlnSessionCreateResponse};
    use http_body_util::BodyExt;
    use tower::ServiceExt;

    fn test_state(auth_token: Option<String>, max_image_bytes: usize) -> Arc<VlnServerState> {
        let engine = Arc::new(MockVlnEngine::new(0).with_stop_after(5));
        let sessions = Arc::new(SessionManager::new(
            engine,
            2,
            60,
            "http://127.0.0.1:0".into(),
            "ws".into(),
        ));
        Arc::new(VlnServerState {
            sessions,
            logger: Arc::new(InferLogger::disabled()),
            auth_token,
            max_image_bytes,
            step_watchdog: Duration::from_secs(5),
        })
    }

    #[tokio::test]
    async fn http_lifecycle_auth_and_session_expiry() {
        let state = test_state(Some("secret-tok".into()), 4096);
        let app = build_router(Arc::clone(&state));

        // Health is always readable
        let resp = app
            .clone()
            .oneshot(Request::builder().uri("/health").body(Body::empty()).unwrap())
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let body = resp.into_body().collect().await.unwrap().to_bytes();
        let st: VlnServiceStatus = serde_json::from_slice(&body).unwrap();
        assert!(st.model_loaded);
        assert_eq!(st.backend, "mock");

        // Unauthorized create session rejected
        let create_payload = serde_json::to_vec(&VlnSessionCreateRequest {
            request_id: "req-1".into(),
            session_id: "sess-a".into(),
            generation: 1,
            instruction: "Walk left to the table".into(),
            idle_ttl_s: 10,
            camera_id: "front".into(),
            embodiment: None,
        })
        .unwrap();
        let unauth = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/vln/sessions")
                    .header(header::CONTENT_TYPE, "application/json")
                    .body(Body::from(create_payload.clone()))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(unauth.status(), StatusCode::UNAUTHORIZED);

        // Authorized create session succeeds
        let ok = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/vln/sessions")
                    .header(header::CONTENT_TYPE, "application/json")
                    .header(header::AUTHORIZATION, "Bearer secret-tok")
                    .body(Body::from(create_payload))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(ok.status(), StatusCode::OK);
        let created: VlnSessionCreateResponse =
            serde_json::from_slice(&ok.into_body().collect().await.unwrap().to_bytes()).unwrap();
        assert!(created.ok);

        // HTTP JSON+b64 step echoes client monotonic timestamps
        let step_body = serde_json::to_vec(&VlnStepHttpRequest {
            meta: VlnStepMeta {
                session_id: "sess-a".into(),
                generation: 1,
                step_index: 1,
                client_frame_mono_ms: 9001,
                client_send_mono_ms: 9005,
                odom_pose: None,
                image_width: 448,
                image_height: 256,
            },
            image_jpeg_b64: base64::engine::general_purpose::STANDARD.encode(b"\xff\xd8\xff\xd9"),
        })
        .unwrap();
        let step_resp = app
            .clone()
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/vln/step")
                    .header(header::CONTENT_TYPE, "application/json")
                    .header(header::AUTHORIZATION, "Bearer secret-tok")
                    .body(Body::from(step_body))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(step_resp.status(), StatusCode::OK);
        let sr: VlnStepResponse =
            serde_json::from_slice(&step_resp.into_body().collect().await.unwrap().to_bytes())
                .unwrap();
        assert!(sr.ok);
        assert_eq!(sr.client_frame_mono_ms, 9001);
        assert_eq!(sr.client_send_mono_ms, 9005);
        assert_eq!(sr.waypoints_local.len(), 10);

        // Simulate idle TTL expiry -> explicit session_expired
        state
            .sessions
            .backdate_session_for_test("sess-a", Duration::from_secs(30));
        let exp_body = serde_json::to_vec(&VlnStepHttpRequest {
            meta: VlnStepMeta {
                session_id: "sess-a".into(),
                generation: 1,
                step_index: 2,
                client_frame_mono_ms: 9900,
                client_send_mono_ms: 9902,
                odom_pose: None,
                image_width: 448,
                image_height: 256,
            },
            image_jpeg_b64: base64::engine::general_purpose::STANDARD.encode(b"\xff\xd8\xff\xd9"),
        })
        .unwrap();
        let exp_resp = app
            .oneshot(
                Request::builder()
                    .method("POST")
                    .uri("/v1/vln/step")
                    .header(header::CONTENT_TYPE, "application/json")
                    .header(header::AUTHORIZATION, "Bearer secret-tok")
                    .body(Body::from(exp_body))
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(exp_resp.status(), StatusCode::GONE);
        let er: VlnStepResponse =
            serde_json::from_slice(&exp_resp.into_body().collect().await.unwrap().to_bytes())
                .unwrap();
        assert!(!er.ok);
        assert_eq!(er.error_code.as_deref(), Some("session_expired"));
    }

    #[tokio::test]
    async fn ws_binary_stream_echo_cache_and_oversized_rejection() {
        let state = test_state(None, 256);
        let app = build_router(Arc::clone(&state));
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server_task = tokio::spawn(async move {
            let _ = axum::serve(listener, app).await;
        });

        // Create session directly
        let created = state.sessions.create_session(VlnSessionCreateRequest {
            request_id: "ws-req".into(),
            session_id: "ws-sess".into(),
            generation: 3,
            instruction: "Go straight to the door".into(),
            idle_ttl_s: 60,
            camera_id: "front".into(),
            embodiment: None,
        });
        assert!(created.ok);

        // Connect using blocking tungstenite in spawn_blocking
        let url = format!("ws://{addr}/v1/vln/stream");
        let (r1, r2, r_big, r_stale) = tokio::task::spawn_blocking(move || {
            let (mut ws, _) = tungstenite::connect(url).expect("ws connect");
            let fake_jpeg = vec![0xFF, 0xD8, 0x01, 0x02, 0xFF, 0xD9];

            // Step 1
            let m1 = VlnStepMeta {
                session_id: "ws-sess".into(),
                generation: 3,
                step_index: 1,
                client_frame_mono_ms: 1000,
                client_send_mono_ms: 1003,
                odom_pose: None,
                image_width: 448,
                image_height: 256,
            };
            ws.send(tungstenite::Message::Binary(
                encode_vln_binary_frame(&m1, &fake_jpeg).unwrap().into(),
            ))
            .unwrap();
            let t1 = ws.read().unwrap().into_text().unwrap();
            let r1: VlnStepResponse = serde_json::from_str(&t1).unwrap();

            // Step 2 (verifies monotonic step & echo timestamp)
            let m2 = VlnStepMeta {
                step_index: 2,
                client_frame_mono_ms: 1200,
                client_send_mono_ms: 1202,
                ..m1.clone()
            };
            ws.send(tungstenite::Message::Binary(
                encode_vln_binary_frame(&m2, &fake_jpeg).unwrap().into(),
            ))
            .unwrap();
            let t2 = ws.read().unwrap().into_text().unwrap();
            let r2: VlnStepResponse = serde_json::from_str(&t2).unwrap();

            // Oversized payload (> 256 bytes configured for test)
            let big = vec![0xAA; 300];
            let m3 = VlnStepMeta {
                step_index: 3,
                ..m1.clone()
            };
            ws.send(tungstenite::Message::Binary(
                encode_vln_binary_frame(&m3, &big).unwrap().into(),
            ))
            .unwrap();
            let t3 = ws.read().unwrap().into_text().unwrap();
            let r_big: VlnStepResponse = serde_json::from_str(&t3).unwrap();

            // Stale generation rejected
            let m4 = VlnStepMeta {
                generation: 2,
                step_index: 4,
                ..m1
            };
            ws.send(tungstenite::Message::Binary(
                encode_vln_binary_frame(&m4, &fake_jpeg).unwrap().into(),
            ))
            .unwrap();
            let t4 = ws.read().unwrap().into_text().unwrap();
            let r_stale: VlnStepResponse = serde_json::from_str(&t4).unwrap();

            let _ = ws.close(None);
            (r1, r2, r_big, r_stale)
        })
        .await
        .unwrap();

        assert!(r1.ok);
        assert_eq!(r1.client_frame_mono_ms, 1000);
        assert_eq!(r1.client_send_mono_ms, 1003);
        assert_eq!(r1.waypoints_local.len(), 10);

        assert!(r2.ok);
        assert_eq!(r2.step_index, 2);

        assert!(!r_big.ok);
        assert_eq!(r_big.error_code.as_deref(), Some("payload_too_large"));

        assert!(!r_stale.ok);
        assert_eq!(r_stale.error_code.as_deref(), Some("stale_generation"));

        server_task.abort();
    }
}

use crate::core::Controller;
use axum::{
    body::to_bytes,
    extract::{Request, State},
    http::{header, HeaderMap, Method, StatusCode},
    response::{IntoResponse, Response},
    Router,
};
use edge_core::compat::q1::mc::monotonic;
use rand::RngCore;
use serde_json::{json, Value};
use std::{
    collections::HashSet,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant},
};

#[derive(Clone)]
pub struct App {
    pub(crate) controller: Arc<Mutex<Controller>>,
    pub(crate) token: String,
    pub(crate) robot_id: String,
    pub(crate) unified_requests:
        Arc<Mutex<std::collections::VecDeque<edge_core::control::CommandRequest>>>,
    hosts: HashSet<String>,
}

impl App {
    pub fn new(controller: Controller, host: &str, allowed: Vec<String>) -> Self {
        let mut bytes = [0; 32];
        rand::thread_rng().fill_bytes(&mut bytes);
        let token = bytes.iter().map(|byte| format!("{byte:02x}")).collect();
        let mut hosts: HashSet<String> = ["localhost", "127.0.0.1", "::1"]
            .into_iter()
            .map(String::from)
            .collect();
        hosts.extend(allowed);
        if host != "0.0.0.0" && host != "::" {
            hosts.insert(host.into());
        }
        Self {
            controller: Arc::new(Mutex::new(controller)),
            token,
            robot_id: "q1".into(),
            unified_requests: Arc::new(Mutex::new(std::collections::VecDeque::new())),
            hosts,
        }
    }

    /// Set the only instance served by this process before constructing its router.
    pub fn with_robot_id(mut self, robot_id: &str) -> Result<Self, String> {
        if !edge_core::control::valid_robot_id(robot_id) {
            return Err("Invalid robot instance id".into());
        }
        self.robot_id = robot_id.into();
        Ok(self)
    }

    pub fn router(&self) -> Router {
        Router::new()
            .fallback(handle)
            .with_state(self.clone())
            .merge(crate::mocap::router(self.hosts.iter().cloned().collect()))
    }

    fn state(&self) -> Value {
        self.controller
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .state(monotonic())
    }

    fn stop(&self) {
        let _ = self
            .controller
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .action("stop", None, monotonic());
    }

    fn host_ok(&self, headers: &HeaderMap) -> bool {
        headers
            .get(header::HOST)
            .and_then(|h| h.to_str().ok())
            .and_then(|h| h.parse::<axum::http::uri::Authority>().ok())
            .is_some_and(|a| self.hosts.contains(a.host().trim_matches(['[', ']'])))
    }
}

fn token_equal(supplied: &str, expected: &str) -> bool {
    if supplied.len() != expected.len() {
        return false;
    }
    supplied
        .bytes()
        .zip(expected.bytes())
        .fold(0u8, |difference, (a, b)| difference | (a ^ b))
        == 0
}

fn response(status: StatusCode, payload: impl Into<String>, mime: &str) -> Response {
    let mut result = (status, payload.into()).into_response();
    let headers = result.headers_mut();
    headers.insert(header::CONTENT_TYPE, mime.parse().unwrap());
    headers.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    headers.insert("X-Content-Type-Options", "nosniff".parse().unwrap());
    headers.insert("Referrer-Policy", "same-origin".parse().unwrap());
    headers.insert("Content-Security-Policy", "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'".parse().unwrap());
    if status.is_client_error() || status.is_server_error() {
        headers.insert(header::CONNECTION, "close".parse().unwrap());
    }
    result
}

fn json_response(status: StatusCode, value: Value) -> Response {
    response(status, value.to_string(), "application/json; charset=utf-8")
}

fn reject(status: StatusCode, message: &str) -> Response {
    json_response(status, json!({"ok":false,"error":message}))
}

async fn handle(State(app): State<App>, request: Request) -> Response {
    if !app.host_ok(request.headers()) {
        if request.uri().path().starts_with("/v1/") {
            return crate::unified::reject(
                StatusCode::FORBIDDEN,
                edge_core::control::ErrorCode::Forbidden,
                "Host not allowed",
            );
        }
        return reject(StatusCode::FORBIDDEN, "Host not allowed");
    }
    if request.uri().path().starts_with("/v1/") {
        return crate::unified::mc::handle(&app, request).await;
    }
    let path = request.uri().path().to_owned();
    if request.method() == Method::GET {
        return match path.as_str() {
            "/api/state" => json_response(StatusCode::OK, app.state()),
            "/" => response(
                StatusCode::OK,
                include_str!(concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../../console-web/src/app/native-mc/index.html"
                ))
                .replace("__Q1_API_TOKEN__", &app.token),
                "text/html; charset=utf-8",
            ),
            "/app.js" => response(
                StatusCode::OK,
                include_str!(concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../../console-web/src/app/native-mc/app.js"
                )),
                "text/javascript; charset=utf-8",
            ),
            "/style.css" => response(
                StatusCode::OK,
                include_str!(concat!(
                    env!("CARGO_MANIFEST_DIR"),
                    "/../../console-web/src/app/native-mc/style.css"
                )),
                "text/css; charset=utf-8",
            ),
            _ => reject(StatusCode::NOT_FOUND, "Not found"),
        };
    }
    if request.method() != Method::POST {
        return reject(StatusCode::METHOD_NOT_ALLOWED, "Method not allowed");
    }
    let headers = request.headers();
    let host = headers
        .get(header::HOST)
        .and_then(|v| v.to_str().ok())
        .unwrap_or("");
    if let Some(origin) = headers.get(header::ORIGIN) {
        let origin = origin.to_str().unwrap_or("");
        if origin != format!("http://{host}") && origin != format!("https://{host}") {
            return reject(StatusCode::FORBIDDEN, "Origin or Host not allowed");
        }
    }
    let token = headers
        .get("X-Q1-Token")
        .and_then(|v| v.to_str().ok())
        .unwrap_or("");
    if !token_equal(token, &app.token) {
        return reject(StatusCode::FORBIDDEN, "Missing or invalid operator token");
    }
    let mime = headers
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .unwrap_or("");
    if !mime
        .split(';')
        .next()
        .unwrap_or("")
        .trim()
        .eq_ignore_ascii_case("application/json")
    {
        return reject(StatusCode::UNSUPPORTED_MEDIA_TYPE, "JSON required");
    }
    let size = headers
        .get(header::CONTENT_LENGTH)
        .and_then(|v| v.to_str().ok())
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(0);
    if size == 0 || size > 32768 {
        return reject(
            if size > 32768 {
                StatusCode::PAYLOAD_TOO_LARGE
            } else {
                StatusCode::BAD_REQUEST
            },
            "Invalid request length",
        );
    }
    let compact = path == "/api/input" && headers.get("X-Q1-Compact").is_some_and(|v| v == "1");
    let body =
        match tokio::time::timeout(Duration::from_secs(3), to_bytes(request.into_body(), 32768))
            .await
        {
            Ok(Ok(body)) => body,
            _ => {
                return reject(
                    StatusCode::BAD_REQUEST,
                    "Request body timed out or exceeded limit",
                )
            }
        };
    let payload: Value = match serde_json::from_slice::<Value>(&body) {
        Ok(value) if value.is_object() => value,
        _ => {
            return reject(
                StatusCode::BAD_REQUEST,
                "Request must be a finite JSON object",
            )
        }
    };
    if !matches!(path.as_str(), "/api/input" | "/api/action" | "/api/pico") {
        return reject(StatusCode::NOT_FOUND, "Not found");
    }
    let mut core = app.controller.lock().unwrap_or_else(|e| e.into_inner());
    let now = monotonic();
    let result = match path.as_str() {
        "/api/input" => core.input(&payload, now),
        "/api/action" => {
            let name = payload["action"].as_str().unwrap_or("");
            let client = payload["client_id"].as_str();
            if !matches!(name, "stop" | "disable")
                && !client.is_some_and(|v| !v.is_empty() && v.chars().count() <= 80)
            {
                Err("Action requires a valid client_id".into())
            } else {
                core.action(name, client, now)
            }
        }
        _ => Err("Pico 上肢功能尚未迁移到 Rust；请使用 Python 控制服务".into()),
    };
    let state = core.state(now);
    match result {
        Ok(()) if compact => json_response(
            StatusCode::OK,
            json!({"ok":true,"ack":{"sequence":state["input"]["sequence"].as_u64().map_or(json!(-1),|s|json!(s))}}),
        ),
        Ok(()) => json_response(StatusCode::OK, json!({"ok":true,"state":state})),
        Err(error) => json_response(
            StatusCode::BAD_REQUEST,
            json!({"ok":false,"error":error,"state":state}),
        ),
    }
}

pub async fn run(
    controller: Controller,
    host: &str,
    port: u16,
    allowed: Vec<String>,
    trace_path: Option<String>,
) -> Result<(), String> {
    let app = App::new(controller, host, allowed)
        .with_robot_id(&std::env::var("EMBODIED_ROBOT_ID").unwrap_or_else(|_| "q1".into()))?;
    let listener = tokio::net::TcpListener::bind((host, port))
        .await
        .map_err(|e| e.to_string())?;
    let address = listener.local_addr().map_err(|e| e.to_string())?;
    let quit = Arc::new(AtomicBool::new(false));
    let trace = if let Some(path) = trace_path {
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .map_err(|e| e.to_string())?;
        let (sender, receiver) = std::sync::mpsc::sync_channel::<Value>(32);
        std::thread::spawn(move || {
            use std::io::Write;
            let mut file = file;
            while let Ok(value) = receiver.recv() {
                if writeln!(file, "{value}").is_err() {
                    break;
                }
            }
        });
        Some(sender)
    } else {
        None
    };
    let control = app.controller.clone();
    let worker_quit = quit.clone();
    let worker = std::thread::Builder::new()
        .name("q1-controller".into())
        .spawn(move || {
            let mut deadline = Instant::now();
            let mut next_trace = 0.;
            while !worker_quit.load(Ordering::Relaxed) {
                let mut core = control.lock().unwrap_or_else(|e| e.into_inner());
                let now = monotonic();
                core.tick(now);
                if now >= next_trace {
                    if let Some(sender) = &trace {
                        let _ = sender.try_send(core.state(now));
                    }
                    next_trace = now + 0.1;
                }
                drop(core);
                deadline += Duration::from_millis(10);
                let instant = Instant::now();
                if instant > deadline + Duration::from_millis(50) {
                    deadline = instant;
                }
                std::thread::sleep(deadline.saturating_duration_since(instant));
            }
        })
        .map_err(|e| e.to_string())?;
    println!("Q1 Edge Rust console: http://{address}/");
    let signal_quit = quit.clone();
    let signal_app = app.clone();
    let shutdown = async move {
        #[cfg(unix)]
        {
            let mut term =
                tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
                    .expect("SIGTERM handler");
            tokio::select! { _ = tokio::signal::ctrl_c() => {}, _ = term.recv() => {} }
        }
        #[cfg(not(unix))]
        let _ = tokio::signal::ctrl_c().await;
        signal_quit.store(true, Ordering::Relaxed);
        signal_app.stop();
    };
    let result = axum::serve(listener, app.router())
        .with_graceful_shutdown(shutdown)
        .await;
    quit.store(true, Ordering::Relaxed);
    let _ = worker.join();
    app.stop();
    result.map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::MockBackend;
    use axum::body::Body;
    use tower::ServiceExt;
    async fn unified_call(
        app: &App,
        method: &str,
        path: &str,
        payload: Value,
    ) -> (StatusCode, Value) {
        let body = payload.to_string();
        let req = Request::builder()
            .method(method)
            .uri(path)
            .header("Host", "localhost")
            .header("X-Q1-Token", &app.token)
            .header("Content-Type", "application/json")
            .header("Content-Length", body.len())
            .body(Body::from(body))
            .unwrap();
        let response = app.router().oneshot(req).await.unwrap();
        let status = response.status();
        let bytes = to_bytes(response.into_body(), 32768).await.unwrap();
        (status, serde_json::from_slice(&bytes).unwrap())
    }
    fn offline_app() -> App {
        App::new(
            Controller::new(
                Box::new(MockBackend::new()),
                crate::config::load(None).unwrap(),
            ),
            "127.0.0.1",
            vec![],
        )
    }
    fn sample(sequence: &str, client: &str) -> Value {
        json!({"client_id":client,"sequence":sequence,"input":{"source":"simulator","axes":[0.,0.,0.,0.],"buttons":[],"connected":true}})
    }
    #[tokio::test]
    async fn unified_identity_is_single_instance_and_state_is_observed() {
        let app = offline_app();
        let (status, identity) = unified_call(&app, "GET", "/v1/robots/q1", json!({})).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(identity["robot_id"], "q1");
        assert_eq!(identity["controller"], "q1.mc");
        let (status, error) =
            unified_call(&app, "GET", "/v1/robots/another/state", json!({})).await;
        assert_eq!(status, StatusCode::NOT_FOUND);
        assert_eq!(error["error"]["code"], "unknown_robot");
        let (_, state) = unified_call(&app, "GET", "/v1/robots/q1/state", json!({})).await;
        assert_eq!(state["platform_motion_authorized"], false);
        assert_eq!(state["phase"], "idle");
    }
    #[tokio::test]
    async fn unified_session_decodes_client_query_identity() {
        let app = offline_app();
        unified_call(
            &app,
            "POST",
            "/v1/robots/q1/control/inputs",
            sample("1", "alice+operator"),
        )
        .await;
        let (_, session) = unified_call(
            &app,
            "GET",
            "/v1/robots/q1/control/session?client_id=alice%2Boperator",
            json!({}),
        )
        .await;
        assert_eq!(session["authorized"], true);
    }
    #[tokio::test]
    async fn unified_custom_instance_id_does_not_leave_a_default_robot_alias() {
        let app = offline_app().with_robot_id("demo-q1").unwrap();
        assert_eq!(
            unified_call(&app, "GET", "/v1/robots/q1", json!({}))
                .await
                .0,
            StatusCode::NOT_FOUND
        );
        let (status, identity) = unified_call(&app, "GET", "/v1/robots/demo-q1", json!({})).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(identity["robot_id"], "demo-q1");
        for id in ["", "q1/other", "../q1", "本体"] {
            assert!(offline_app().with_robot_id(id).is_err());
        }
    }
    #[tokio::test]
    async fn unified_mc_reports_and_enforces_the_existing_configured_input_timeout() {
        let app = offline_app();
        let mut value = sample("1", "alice");
        value["sequence"] = json!(1);
        let input = value["input"].as_object().unwrap().clone();
        for (name, item) in input {
            value[name] = item;
        }
        app.controller
            .lock()
            .unwrap()
            .input(&value, monotonic() - 0.3)
            .unwrap();
        let (_, session) = unified_call(
            &app,
            "GET",
            "/v1/robots/q1/control/session?client_id=alice",
            json!({}),
        )
        .await;
        assert_eq!(session["timeout_ms"], 250);
        assert_eq!(session["active"], false);
        assert_eq!(session["authorized"], false);
        let (status,_) = unified_call(&app,"POST","/v1/robots/q1/commands",json!({"request_id":"expired-calibration","client_id":"alice","command":{"kind":"named_action","action_id":"q1.mc.calibrate"}})).await;
        assert_eq!(status, StatusCode::CONFLICT);
    }
    #[tokio::test]
    async fn unified_input_shares_legacy_owner_and_rejects_duplicate_without_refresh() {
        let app = offline_app();
        let (status, receipt) = unified_call(
            &app,
            "POST",
            "/v1/robots/q1/control/sessions",
            sample("9007199254740993", "alice"),
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(receipt["accepted_sequence"], "9007199254740993");
        assert_eq!(receipt["physical_completion"], "unobserved");
        let observed_at = monotonic() + 1.;
        let before = app.controller.lock().unwrap().state(observed_at);
        let (status, error) = unified_call(
            &app,
            "POST",
            "/v1/robots/q1/control/inputs",
            sample("9007199254740993", "alice"),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "stale_input");
        let after = app.controller.lock().unwrap().state(observed_at);
        assert_eq!(before["input"]["sequence"], after["input"]["sequence"]);
        assert_eq!(before["input"]["age_ms"], after["input"]["age_ms"]);
        let (status, _) = unified_call(&app,"POST","/api/input",json!({"client_id":"bob","sequence":1,"source":"simulator","axes":[0.,0.,0.,0.],"buttons":[],"connected":true})).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
        let (status, error) = unified_call(
            &app,
            "POST",
            "/v1/robots/q1/control/inputs",
            sample("2", "bob"),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "control_conflict");
    }
    #[tokio::test]
    async fn unified_disconnected_nonowner_is_not_acknowledged_as_an_accepted_sequence() {
        let app = offline_app();
        let mut input = sample("1", "observer");
        input["input"]["connected"] = json!(false);
        let (status, error) =
            unified_call(&app, "POST", "/v1/robots/q1/control/inputs", input).await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "precondition_failed");
        assert!(app.controller.lock().unwrap().state(monotonic())["input"]["sequence"].is_null());
    }
    #[tokio::test]
    async fn unified_routes_keep_token_origin_and_schema_validation() {
        let app = offline_app();
        for (host, origin, token) in [
            (
                "attacker.example",
                "http://attacker.example",
                app.token.as_str(),
            ),
            ("localhost", "http://attacker.example", app.token.as_str()),
            ("localhost", "http://localhost", "wrong"),
        ] {
            let payload = sample("1", "alice").to_string();
            let req = Request::builder()
                .method("POST")
                .uri("/v1/robots/q1/control/inputs")
                .header("Host", host)
                .header("Origin", origin)
                .header("X-Q1-Token", token)
                .header("Content-Type", "application/json")
                .header("Content-Length", payload.len())
                .body(Body::from(payload))
                .unwrap();
            let response = app.router().oneshot(req).await.unwrap();
            assert_eq!(response.status(), StatusCode::FORBIDDEN);
            let payload: Value =
                serde_json::from_slice(&to_bytes(response.into_body(), 32768).await.unwrap())
                    .unwrap();
            assert_eq!(payload["error"]["code"], "forbidden");
        }
        let mut short_axes = sample("1", "alice");
        short_axes["input"]["axes"] = json!([0., 0., 0.]);
        let mut too_many_buttons = sample("1", "alice");
        too_many_buttons["input"]["buttons"] = json!(vec![false; 18]);
        for payload in [
            sample("18446744073709551616", "alice"),
            sample("-1", "alice"),
            short_axes,
            too_many_buttons,
        ] {
            assert_eq!(
                unified_call(&app, "POST", "/v1/robots/q1/control/inputs", payload)
                    .await
                    .0,
                StatusCode::BAD_REQUEST
            );
        }
        let mut payload = sample("1", "alice");
        payload["untyped_vendor_command"] = json!({});
        assert_eq!(
            unified_call(&app, "POST", "/v1/robots/q1/control/inputs", payload)
                .await
                .0,
            StatusCode::BAD_REQUEST
        );
    }
    #[tokio::test]
    async fn unified_mc_exposes_input_timeout_fault_and_withdraws_availability() {
        let app = offline_app();
        unified_call(
            &app,
            "POST",
            "/v1/robots/q1/control/inputs",
            sample("1", "alice"),
        )
        .await;
        for (id, action) in [("cal", "q1.mc.calibrate"), ("enable", "q1.mc.enable")] {
            assert_eq!(unified_call(&app,"POST","/v1/robots/q1/commands",json!({"request_id":id,"client_id":"alice","command":{"kind":"named_action","action_id":action}})).await.0,StatusCode::ACCEPTED);
        }
        app.controller.lock().unwrap().tick(monotonic() + 1.);
        let (_, state) = unified_call(&app, "GET", "/v1/robots/q1/state", json!({})).await;
        assert_eq!(state["phase"], "fault");
        assert_eq!(state["platform_motion_authorized"], false);
        assert!(state["fault"].as_str().is_some());
        let (_, catalog) = unified_call(&app, "GET", "/v1/robots/q1/capabilities", json!({})).await;
        let named = catalog["capabilities"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c["id"] == "motion.named@1")
            .unwrap();
        assert_eq!(named["available"]["value"], false);
    }
    #[tokio::test]
    async fn unified_command_uses_real_admission_and_typed_contract() {
        let app = offline_app();
        let command = |id: &str, action: &str| json!({"request_id":id,"client_id":"alice","command":{"kind":"named_action","action_id":action}});
        let (status, error) = unified_call(
            &app,
            "POST",
            "/v1/robots/q1/commands",
            command("enable-1", "q1.mc.enable"),
        )
        .await;
        assert_eq!(status, StatusCode::CONFLICT);
        assert_eq!(error["error"]["code"], "precondition_failed");
        unified_call(
            &app,
            "POST",
            "/v1/robots/q1/control/inputs",
            sample("1", "alice"),
        )
        .await;
        assert_eq!(
            unified_call(
                &app,
                "POST",
                "/v1/robots/q1/commands",
                command("cal-1", "q1.mc.calibrate")
            )
            .await
            .0,
            StatusCode::ACCEPTED
        );
        assert_eq!(
            unified_call(
                &app,
                "POST",
                "/v1/robots/q1/commands",
                command("enable-2", "q1.mc.enable")
            )
            .await
            .0,
            StatusCode::ACCEPTED
        );
        let (_, legacy) = unified_call(&app, "GET", "/api/state", json!({})).await;
        assert_eq!(legacy["enabled"], true);
        let (_, receipt) = unified_call(
            &app,
            "POST",
            "/v1/robots/q1/commands",
            command("enable-2", "q1.mc.enable"),
        )
        .await;
        assert_eq!(receipt["duplicate"], true);
        let (status, error) = unified_call(
            &app,
            "POST",
            "/v1/robots/q1/commands",
            json!({"request_id":"unsafe","client_id":"alice","command":{"kind":"emergency_stop"}}),
        )
        .await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
        assert_eq!(error["error"]["code"], "unsupported_capability");
        let (status, _) = unified_call(&app,"POST","/v1/robots/q1/control/inputs",json!({"client_id":"alice","sequence":2,"input":{"source":"simulator","axes":[0.,0.,0.,0.],"buttons":[],"connected":true}})).await;
        assert_eq!(status, StatusCode::BAD_REQUEST);
    }
    #[test]
    fn token_comparison_rejects_different_lengths() {
        assert!(!token_equal("abc", "abcd"));
        assert!(token_equal("abc", "abc"));
        assert!(!token_equal("abc", "abx"));
    }
    #[tokio::test]
    async fn http_rejects_foreign_host_missing_token_and_cross_origin() {
        let app = App::new(
            Controller::new(
                Box::new(MockBackend::new()),
                crate::config::load(None).unwrap(),
            ),
            "127.0.0.1",
            vec![],
        );
        let request = Request::builder()
            .uri("/api/state")
            .header("Host", "attacker.example")
            .body(Body::empty())
            .unwrap();
        assert_eq!(
            app.router().oneshot(request).await.unwrap().status(),
            StatusCode::FORBIDDEN
        );
        for token in ["invalid", app.token.as_str()] {
            let request = Request::builder()
                .method("POST")
                .uri("/api/action")
                .header("Host", "localhost")
                .header("Origin", "http://attacker.example")
                .header("X-Q1-Token", token)
                .body(Body::from("{}"))
                .unwrap();
            assert_eq!(
                app.router().oneshot(request).await.unwrap().status(),
                StatusCode::FORBIDDEN
            );
        }
        let request = Request::builder()
            .method("POST")
            .uri("/api/action")
            .header("Host", "localhost")
            .header("Origin", "http://localhost")
            .body(Body::from("{}"))
            .unwrap();
        assert_eq!(
            app.router().oneshot(request).await.unwrap().status(),
            StatusCode::FORBIDDEN
        );
        let request = Request::builder()
            .method("POST")
            .uri("/api/input")
            .header("Host", "localhost")
            .header("X-Q1-Token", &app.token)
            .header("Content-Type", "application/json")
            .header("Content-Length", "32769")
            .body(Body::from("{}"))
            .unwrap();
        assert_eq!(
            app.router().oneshot(request).await.unwrap().status(),
            StatusCode::PAYLOAD_TOO_LARGE
        );
    }
    #[tokio::test]
    async fn http_embeds_token_and_ack_has_only_sequence() {
        use http_body_util::BodyExt;
        let app = App::new(
            Controller::new(
                Box::new(MockBackend::new()),
                crate::config::load(None).unwrap(),
            ),
            "127.0.0.1",
            vec![],
        );
        let request = Request::builder()
            .uri("/")
            .header("Host", "localhost")
            .body(Body::empty())
            .unwrap();
        let result = app
            .router()
            .oneshot(request)
            .await
            .unwrap()
            .into_body()
            .collect()
            .await
            .unwrap()
            .to_bytes();
        assert!(std::str::from_utf8(&result).unwrap().contains(&app.token));
        let payload = json!({"client_id":"http-test","source":"browser_gamepad","sequence":1,"axes":[0.,0.,0.,0.],"buttons":[],"connected":true}).to_string();
        let request = Request::builder()
            .method("POST")
            .uri("/api/input")
            .header("Host", "localhost")
            .header("X-Q1-Token", &app.token)
            .header("Content-Type", "application/json")
            .header("Content-Length", payload.len())
            .header("X-Q1-Compact", "1")
            .body(Body::from(payload))
            .unwrap();
        let result = app.router().oneshot(request).await.unwrap();
        assert_eq!(result.status(), StatusCode::OK);
        let bytes = result.into_body().collect().await.unwrap().to_bytes();
        assert_eq!(
            serde_json::from_slice::<Value>(&bytes).unwrap(),
            json!({"ok":true,"ack":{"sequence":1}})
        );
    }
}

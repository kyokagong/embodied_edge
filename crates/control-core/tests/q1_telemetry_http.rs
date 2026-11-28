use axum::{
    body::{to_bytes, Body},
    http::{Request, StatusCode},
};
use control_core::blinkmorph::{
    processes::ProcessManager, BackendReceipt, BackendSnapshot, ControlBackend, ControlCommand,
    ControlService, UnavailableBackend,
};
use serde_json::{json, Value};
use std::{
    os::unix::fs::PermissionsExt,
    path::PathBuf,
    time::{SystemTime, UNIX_EPOCH},
};
use tower::ServiceExt;
struct Backend(BackendSnapshot);
impl ControlBackend for Backend {
    fn snapshot(&mut self) -> BackendSnapshot {
        self.0.clone()
    }
    fn command(&mut self, _: u64, _: ControlCommand) -> Result<BackendReceipt, String> {
        panic!("telemetry must not command")
    }
}
fn service() -> ControlService {
    let mut snapshot = UnavailableBackend.snapshot();
    snapshot.connected = true;
    snapshot.runtime_read_only = false;
    snapshot.execution_available = true;
    snapshot.source.stream_id = Some("live-session".into());
    snapshot.latest_inference = Some(
        json!({"trace":{"runtime_session":"live-session","inference_sequence":"9"},"status":"complete","raw_action_29":vec![0.3;29]}),
    );
    snapshot.metrics = json!({"inference_service":{"connected":true,"instance_id":"policy-instance","pid":321,"engine":"onnx","model_contract":"blinkmorph-v1","model_loaded":true,"warmup_completed":true,"model_id":"model6000"}});
    snapshot.log_status = json!({"healthy":false,"error":"audit_unavailable"});
    ControlService::new(
        "127.0.0.1:8772".into(),
        Box::new(Backend(snapshot)),
        ProcessManager::new(vec![]).unwrap(),
    )
    .unwrap()
}
fn cache(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!(
        "q1-telemetry-http-{}-{name}.json",
        std::process::id()
    ))
}
fn write(path: &PathBuf, value: &Value) {
    std::fs::write(path, value.to_string()).unwrap();
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600)).unwrap();
}
fn envelope(age_ms: u64) -> Value {
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_millis() as u64;
    json!({"schema":"embodied.q1.sdk-state/v1","robot_id":"q1","runtime_session":"live-session","read_only":false,"connected":true,"received_unix_ms":now-age_ms,
 "authority":{"owner":"untrusted-cache","model_writable":true},"diagnostics":{"sequence":9,"generated_at_ns":10000000000u64,"joint_received_at_ns":9950000000u64,"imu_received_at_ns":9950000000u64,"native_joint_names":edge_core::compat::q1::hardware::NAMES,"native":{"position":vec![0.2;22]},"blockers":[]}})
}
async fn get(
    router: axum::Router,
    path: &str,
    host: &str,
    token: Option<&str>,
) -> (StatusCode, Value) {
    let mut req = Request::builder().uri(path).header("host", host);
    if let Some(token) = token {
        req = req.header("x-blinkmorph-token", token);
    }
    let response = router
        .oneshot(req.body(Body::empty()).unwrap())
        .await
        .unwrap();
    assert_eq!(response.headers()["cache-control"], "no-store");
    let status = response.status();
    let body = to_bytes(response.into_body(), 100000).await.unwrap();
    (status, serde_json::from_slice(&body).unwrap())
}
#[tokio::test]
async fn token_host_origin_and_unimplemented_events_are_explicit() {
    let service = service();
    let router = control_core::telemetry_http::router(service.clone(), None);
    for (host, token) in [
        ("127.0.0.1:8772", None),
        ("evil.test:8772", Some(service.token())),
    ] {
        assert_eq!(
            get(router.clone(), "/v1/robots/q1/telemetry", host, token)
                .await
                .0,
            StatusCode::FORBIDDEN
        );
    }
    let response = router
        .clone()
        .oneshot(
            Request::builder()
                .uri("/v1/robots/q1/telemetry")
                .header("host", "127.0.0.1:8772")
                .header("origin", "http://evil.test")
                .header("x-blinkmorph-token", service.token())
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::FORBIDDEN);
    let (status, value) = get(
        router.clone(),
        "/v1/robots/q1/telemetry/events?limit=100",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert_eq!(status, StatusCode::NOT_IMPLEMENTED);
    assert_eq!(value["error"], "bounded_event_index_unavailable");
    let (status, value) = get(
        router,
        "/v1/robots/q1/logs/status",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert_eq!(status, StatusCode::OK);
    assert_eq!(value["logging"]["policy"]["error"], "audit_unavailable");
}
#[tokio::test]
async fn cache_age_session_and_real_authority_never_follow_cache_claims() {
    let path = cache("fresh");
    write(&path, &envelope(0));
    let service = service();
    let router = control_core::telemetry_http::router(service.clone(), Some(path.clone()));
    let (_, fresh) = get(
        router.clone(),
        "/v1/robots/q1/telemetry",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert_eq!(fresh["joints"]["position_rad"][0], 0.2);
    assert_eq!(fresh["authority"]["model_writable"], false);
    assert_ne!(fresh["authority"]["owner"], "untrusted-cache");
    assert_eq!(fresh["inference"]["raw_action_29"][0], 0.3);
    write(&path, &envelope(5000));
    let (_, stale) = get(
        router.clone(),
        "/v1/robots/q1/telemetry",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert!(stale["joints"]["position_rad"].is_null());
    let mut wrong = envelope(0);
    wrong["runtime_session"] = "old-session".into();
    wrong["last_publication"] = json!({"trace":{"runtime_session":"old-session"},"stage":"sdk_published","native_command_22_rad":vec![2.;22]});
    write(&path, &wrong);
    let (_, reset) = get(
        router,
        "/v1/robots/q1/telemetry",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert!(reset["command"]["native_command_22_rad"].is_null());
    std::fs::remove_file(path).unwrap();
}
#[tokio::test]
async fn invalid_private_file_or_json_returns_bounded_unavailable_without_paths() {
    let path = cache("invalid");
    let service = service();
    let router = control_core::telemetry_http::router(service.clone(), Some(path.clone()));
    for contents in [
        "not-json".to_string(),
        "x".repeat(65537),
        json!({"schema":"unknown"}).to_string(),
    ] {
        std::fs::write(&path, contents).unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        let (_, value) = get(
            router.clone(),
            "/v1/robots/q1/telemetry",
            "127.0.0.1:8772",
            Some(service.token()),
        )
        .await;
        assert!(value["joints"]["position_rad"].is_null());
        assert!(!value.to_string().contains(path.to_str().unwrap()));
        assert!(!value.to_string().contains(service.token()));
    }
    write(&path, &envelope(0));
    std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o644)).unwrap();
    let (_, value) = get(
        router.clone(),
        "/v1/robots/q1/telemetry",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert!(value["joints"]["position_rad"].is_null());
    std::fs::remove_file(&path).unwrap();
    let target = cache("target");
    write(&target, &envelope(0));
    std::os::unix::fs::symlink(&target, &path).unwrap();
    let (_, value) = get(
        router,
        "/v1/robots/q1/telemetry",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert!(value["joints"]["position_rad"].is_null());
    std::fs::remove_file(path).unwrap();
    std::fs::remove_file(target).unwrap();
}

#[tokio::test]
async fn sdk_and_policy_journal_health_remain_distinct_and_sdk_cache_health_expires() {
    let path = cache("logging");
    let mut e = envelope(0);
    e["log_status"] = json!({"healthy":true,"written":17});
    write(&path, &e);
    let service = service();
    let router = control_core::telemetry_http::router(service.clone(), Some(path.clone()));
    let (_, fresh) = get(
        router.clone(),
        "/v1/robots/q1/logs/status",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert_eq!(fresh["logging"]["sdk"]["healthy"], true);
    assert_eq!(fresh["logging"]["sdk"]["written"], 17);
    assert_eq!(fresh["logging"]["policy"]["healthy"], false);
    assert_eq!(fresh["logging"]["policy"]["error"], "audit_unavailable");
    e["received_unix_ms"] = json!(1);
    write(&path, &e);
    let (_, stale) = get(
        router,
        "/v1/robots/q1/logs/status",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert_eq!(stale["logging"]["sdk"]["status"], "stale");
    assert_eq!(stale["logging"]["sdk"]["healthy"], false);
    assert_eq!(stale["logging"]["sdk"]["last_known"]["healthy"], true);
    std::fs::remove_file(path).unwrap();
}

#[tokio::test]
async fn policy_service_identity_is_independent_of_sdk_feedback_cache() {
    let service = service();
    let (_, value) = get(
        control_core::telemetry_http::router(service.clone(), None),
        "/v1/robots/q1/telemetry",
        "127.0.0.1:8772",
        Some(service.token()),
    )
    .await;
    assert_eq!(value["inference_service"]["instance_id"], "policy-instance");
    assert_eq!(value["inference_service"]["pid"], 321);
    assert_eq!(value["inference_service"]["connected"], true);
    assert_eq!(value["authority"]["factory_mc_writable"], false);
}

#[tokio::test]
async fn policy_offline_preserves_independent_fresh_sdk_sensors_and_publication_history() {
    for previous_session in [None, Some("previous-policy-session")] {
        let path = cache(if previous_session.is_none() {
            "offline-no-session"
        } else {
            "offline-old-session"
        });
        let mut e = envelope(0);
        e["diagnostics"]["imu"] =
            json!({"quaternion_wxyz":[1.0,0.0,0.0,0.0],"angular_velocity":[0.1,0.2,0.3]});
        e["last_publication"] = json!({"trace":{"runtime_session":"live-session","inference_sequence":"8"},"stage":"sdk_published","native_command_22_rad":vec![0.15;22]});
        write(&path, &e);
        let mut snapshot = UnavailableBackend.snapshot();
        snapshot.source.stream_id = previous_session.map(str::to_string);
        snapshot.metrics = json!({"inference_service":{"connected":false}});
        // Offline state cannot promote even a leftover inference record or cache authority.
        snapshot.latest_inference = Some(
            json!({"trace":{"runtime_session":"live-session"},"status":"completed","raw_action_29":vec![0.3;29]}),
        );
        let service = ControlService::new(
            "127.0.0.1:8772".into(),
            Box::new(Backend(snapshot)),
            ProcessManager::new(vec![]).unwrap(),
        )
        .unwrap();
        let router = control_core::telemetry_http::router(service.clone(), Some(path.clone()));
        let (_, fresh) = get(
            router.clone(),
            "/v1/robots/q1/telemetry",
            "127.0.0.1:8772",
            Some(service.token()),
        )
        .await;
        assert_eq!(fresh["runtime_session"], "live-session");
        assert_eq!(fresh["joints"]["position_rad"][0], 0.2);
        assert_eq!(
            fresh["imu"]["quaternion_wxyz_raw"],
            json!([1.0, 0.0, 0.0, 0.0])
        );
        assert_eq!(fresh["imu"]["quality"]["fresh"], true);
        assert_eq!(fresh["authority"]["model_writable"], false);
        assert_eq!(fresh["inference_service"]["connected"], false);
        assert!(fresh["inference"]["raw_action_29"].is_null());
        assert_eq!(fresh["inference"]["status"], "unavailable");
        assert_eq!(fresh["command"]["trace"]["runtime_session"], "live-session");
        assert_eq!(fresh["command"]["native_command_22_rad"][0], 0.15);
        e["received_unix_ms"] = json!(1);
        write(&path, &e);
        let (_, stale) = get(
            router,
            "/v1/robots/q1/telemetry",
            "127.0.0.1:8772",
            Some(service.token()),
        )
        .await;
        assert!(stale["joints"]["position_rad"].is_null());
        assert!(stale["imu"]["quaternion_wxyz_raw"].is_null());
        assert_eq!(stale["authority"]["model_writable"], false);
        std::fs::remove_file(path).unwrap();
    }
}

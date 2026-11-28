use axum::{
    body::Body,
    http::{Request, StatusCode},
};
use control_core::mocap::router_with_receiver;
use http_body_util::BodyExt;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tower::ServiceExt;

async fn upstream(body: String) -> (std::net::SocketAddr, tokio::task::JoinHandle<()>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let endpoint = listener.local_addr().unwrap();
    let handle = tokio::spawn(async move {
        let (mut socket, _) = listener.accept().await.unwrap();
        let mut request = [0; 4096];
        let count = socket.read(&mut request).await.unwrap();
        assert!(std::str::from_utf8(&request[..count])
            .unwrap()
            .starts_with("GET /v1/mocap/state HTTP/1.1"));
        let response = format!("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}", body.len(), body);
        let _ = socket.write_all(response.as_bytes()).await;
    });
    (endpoint, handle)
}

async fn snapshot(body: String) -> (StatusCode, serde_json::Value) {
    let (endpoint, handle) = upstream(body).await;
    let router = router_with_receiver(vec!["localhost".into()], endpoint).unwrap();
    let response = router
        .oneshot(
            Request::builder()
                .uri("/v1/inputs/mocap/state")
                .header("Host", "localhost")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    let code = response.status();
    let body = response.into_body().collect().await.unwrap().to_bytes();
    handle.await.unwrap();
    (code, serde_json::from_slice(&body).unwrap())
}

#[tokio::test]
async fn receiver_state_is_typed_bounded_and_read_only() {
    use edge_core::mocap::{MocapCounters, MocapState, SourceKind, STATE_SCHEMA};
    let state = MocapState {
        schema: STATE_SCHEMA.into(),
        source_kind: Some(SourceKind::Replay),
        connected: true,
        streaming: true,
        data_ready: false,
        native_data_ready: false,
        teleop_available: false,
        reasons: vec!["replay_source".into()],
        receive_age_ms: Some(12),
        frame: None,
        counters: MocapCounters::default(),
        recording: serde_json::Value::Null,
    };
    let (code, result) = snapshot(serde_json::to_string(&state).unwrap()).await;
    assert_eq!(code, StatusCode::OK);
    assert_eq!(result["source_kind"], "replay");
    assert_eq!(result["teleop_available"], false);
    let mut forged = state.clone();
    forged.teleop_available = true;
    let (code, result) = snapshot(serde_json::to_string(&forged).unwrap()).await;
    assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(result["connected"], false);
    assert!(result["frame"].is_null());
    let mut incoherent = state;
    incoherent.data_ready = true;
    let (code, result) = snapshot(serde_json::to_string(&incoherent).unwrap()).await;
    assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(result["data_ready"], false);
    let (code, result) = snapshot("x".repeat(128 * 1024 + 1)).await;
    assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(result["connected"], false);
}

#[tokio::test]
async fn legacy_preview_rejects_even_structurally_coherent_ready_claims() {
    use edge_core::mocap::*;
    let pose = PoseSample {
        position_m: [0., 1., 0.],
        quaternion_xyzw: [0., 0., 0., 1.],
        source_timestamp_ns: None,
        clock_kind: "unknown".into(),
        tracking_status: "unknown".into(),
    };
    let frame = MocapFrame {
        schema: FRAME_SCHEMA.into(),
        source_kind: SourceKind::Native,
        source_id: "pico".into(),
        device_id: "real-device".into(),
        stream_id: "stream-1".into(),
        packet_sequence: "1".into(),
        capture_monotonic_ns: "1".into(),
        source_timestamp_ns: None,
        producer_schema: LEGACY_PRODUCER.into(),
        frame_profile_id: FRAME_PROFILE.into(),
        head: Some(pose.clone()),
        left_controller: None,
        right_controller: None,
        body: Some(BodySample {
            joints: vec![pose; 24],
            source_timestamp_ns: None,
            clock_kind: "unknown".into(),
        }),
        reasons: vec![],
    };
    let mut state = MocapState {
        schema: STATE_SCHEMA.into(),
        source_kind: Some(SourceKind::Native),
        connected: true,
        streaming: true,
        data_ready: true,
        native_data_ready: true,
        teleop_available: false,
        reasons: vec![],
        receive_age_ms: Some(1),
        frame: Some(frame),
        counters: MocapCounters::default(),
        recording: serde_json::Value::Null,
    };
    let (code, result) = snapshot(serde_json::to_string(&state).unwrap()).await;
    assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE);
    assert_eq!(result["data_ready"], false);
    state.data_ready = false;
    state.native_data_ready = false;
    let (code, _) = snapshot(serde_json::to_string(&state).unwrap()).await;
    assert_eq!(code, StatusCode::OK);
    state.frame.as_mut().unwrap().schema = "unrecognized-frame".into();
    let (code, result) = snapshot(serde_json::to_string(&state).unwrap()).await;
    assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE);
    assert!(result["frame"].is_null());
    state.frame.as_mut().unwrap().schema = FRAME_SCHEMA.into();
    let valid = serde_json::to_value(&state).unwrap();
    for mutation in ["sequence", "body_size", "quaternion"] {
        let mut invalid = valid.clone();
        match mutation {
            "sequence" => {
                invalid["frame"]["packet_sequence"] = serde_json::json!("18446744073709551616")
            }
            "body_size" => {
                invalid["frame"]["body"]["joints"]
                    .as_array_mut()
                    .unwrap()
                    .pop();
            }
            _ => invalid["frame"]["head"]["quaternion_xyzw"] = serde_json::json!([0., 0., 0., 0.]),
        }
        let (code, result) = snapshot(invalid.to_string()).await;
        assert_eq!(code, StatusCode::SERVICE_UNAVAILABLE, "{mutation}");
        assert!(result["frame"].is_null());
    }
}

#[tokio::test]
async fn unavailable_receiver_clears_frame_and_never_authorizes_motion() {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let endpoint = listener.local_addr().unwrap();
    drop(listener);
    let router = router_with_receiver(vec!["localhost".into()], endpoint).unwrap();
    let response = router
        .oneshot(
            Request::builder()
                .uri("/v1/inputs/mocap/state")
                .header("Host", "localhost")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body = response.into_body().collect().await.unwrap().to_bytes();
    let state: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(state["connected"], false);
    assert_eq!(state["teleop_available"], false);
    assert!(state["frame"].is_null());
}

#[test]
fn receiver_endpoint_is_loopback_only() {
    assert!(router_with_receiver(vec![], "192.0.2.1:8770".parse().unwrap()).is_err());
    assert!(router_with_receiver(vec![], "127.0.0.1:0".parse().unwrap()).is_err());
}

#[tokio::test]
async fn preview_rejects_foreign_host_and_has_no_write_endpoint() {
    let router =
        router_with_receiver(vec!["localhost".into()], "127.0.0.1:8770".parse().unwrap()).unwrap();
    let bad = router
        .clone()
        .oneshot(
            Request::builder()
                .uri("/mocap")
                .header("Host", "attacker.example")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(bad.status(), StatusCode::FORBIDDEN);
    let post = router
        .oneshot(
            Request::builder()
                .method("POST")
                .uri("/v1/inputs/mocap/state")
                .header("Host", "localhost")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(post.status(), StatusCode::METHOD_NOT_ALLOWED);
}

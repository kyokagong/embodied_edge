use axum::{
    body::Body,
    http::{Request, StatusCode},
    routing::get,
    Router,
};
use control_core::{
    blinkmorph::{processes::ProcessManager, ControlService, UnavailableBackend},
    console_access::ConsoleAccess,
};
use tower::ServiceExt;

#[tokio::test]
async fn explicit_lan_host_and_origin_are_pinned_across_console_routes() {
    assert!(ConsoleAccess::new("192.168.54.49:8771".into(), false).is_err());
    let access = ConsoleAccess::new("192.168.54.49:8771".into(), true).unwrap();
    assert_eq!(
        access.peer_url(8772, "/blinkmorph"),
        "http://192.168.54.49:8772/blinkmorph"
    );
    let router = access.protect(Router::new().route("/pico/setup", get(|| async { "ok" })));
    for (host, origin, status) in [
        ("192.168.54.49:8771", None, StatusCode::OK),
        (
            "192.168.54.49:8771",
            Some("http://192.168.54.49:8771"),
            StatusCode::OK,
        ),
        ("evil.example:8771", None, StatusCode::FORBIDDEN),
        ("192.168.54.49:9999", None, StatusCode::FORBIDDEN),
        (
            "192.168.54.49:8771",
            Some("http://evil.example"),
            StatusCode::FORBIDDEN,
        ),
    ] {
        let mut req = Request::builder().uri("/pico/setup").header("host", host);
        if let Some(origin) = origin {
            req = req.header("origin", origin);
        }
        assert_eq!(
            router
                .clone()
                .oneshot(req.body(Body::empty()).unwrap())
                .await
                .unwrap()
                .status(),
            status
        );
    }
}

#[tokio::test]
async fn remote_control_and_q1_feedback_require_explicit_remote_configuration() {
    assert!(ControlService::new(
        "192.168.54.49:8772".into(),
        Box::new(UnavailableBackend),
        ProcessManager::new(vec![]).unwrap()
    )
    .is_err());
    let service = ControlService::new_with_remote(
        "192.168.54.49:8772".into(),
        Box::new(UnavailableBackend),
        ProcessManager::new(vec![]).unwrap(),
        true,
    )
    .unwrap();
    let r = service
        .router()
        .oneshot(
            Request::builder()
                .uri("/blinkmorph")
                .header("host", "192.168.54.49:8772")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(r.status(), StatusCode::OK);
    assert!(control_core::q1_feedback::router("192.168.54.49:8771".into(), None).is_err());
    let r = control_core::q1_feedback::router_with_remote("192.168.54.49:8771".into(), None, true)
        .unwrap()
        .oneshot(
            Request::builder()
                .uri("/v1/q1/feedback")
                .header("host", "192.168.54.49:8771")
                .body(Body::empty())
                .unwrap(),
        )
        .await
        .unwrap();
    assert_eq!(r.status(), StatusCode::OK);
}

#[test]
fn wildcard_and_nonliteral_remote_authorities_are_not_access_identities() {
    for authority in [
        "0.0.0.0:8771",
        "[::]:8771",
        "evil.example:8771",
        "224.0.0.1:8771",
        "127.0.0.1:0",
    ] {
        assert!(
            ConsoleAccess::new(authority.into(), true).is_err(),
            "{authority}"
        );
    }
    assert!(ConsoleAccess::new("127.0.0.1:8771".into(), false).is_ok());
}

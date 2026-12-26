//! Generic operator web process. Model loading belongs to policy-runner.
use axum::{http::StatusCode, response::Redirect, routing::get, Json, Router};
use clap::Parser;
use control_core::{
    blinkmorph::{processes::ProcessManager, ControlService},
    console_access::ConsoleAccess,
    policy_remote::RemotePolicyBackend,
};
use std::{net::SocketAddr, path::PathBuf, time::Duration};
#[derive(Parser)]
struct Args {
    #[arg(long, default_value = "q1", value_parser = ["q1", "bumi", "x2"])]
    robot: String,
    #[arg(long)]
    policy_socket: PathBuf,
    #[arg(long)]
    allow_loopback_forwarding: bool,
    #[arg(long, default_value = "127.0.0.1:8772")]
    listen: SocketAddr,
    #[arg(long)]
    allow_remote: bool,
    #[arg(long)]
    q1_feedback_file: Option<PathBuf>,
    /// Prepared trial contract for display only; never grants motor permission.
    #[arg(long)]
    trial_profile_file: Option<PathBuf>,
    #[arg(long, default_value = "127.0.0.1:8773")]
    pico_preview_receiver: SocketAddr,
    #[arg(long)]
    pico_control_receiver: Option<SocketAddr>,
    #[arg(long)]
    rpent_listen: Option<SocketAddr>,
    #[arg(long)]
    camera_url: Option<String>,
    #[arg(long, default_value = "http://127.0.0.1:9741")]
    x2_media_url: String,
    #[arg(long, default_value = "http://127.0.0.1:9745")]
    x2_stereo_url: String,
    #[arg(long)]
    x2_navi_socket: Option<PathBuf>,
    #[arg(long, default_value = "http://127.0.0.1:8780")]
    x2_agent_url: String,
    #[arg(long)]
    x2_log_dir: Option<PathBuf>,
}
async fn pico_state(address: SocketAddr) -> Result<serde_json::Value, String> {
    use axum::body::Body;
    use http_body_util::BodyExt;
    let stream = tokio::net::TcpStream::connect(address)
        .await
        .map_err(|e| e.to_string())?;
    let (mut sender, connection) =
        hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
            .await
            .map_err(|e| e.to_string())?;
    struct Connection(tokio::task::JoinHandle<()>);
    impl Drop for Connection {
        fn drop(&mut self) {
            self.0.abort();
        }
    }
    let _connection = Connection(tokio::spawn(async move {
        let _ = connection.await;
    }));
    let request = axum::http::Request::builder()
        .uri("/v2/mocap/state")
        .header("host", address.to_string())
        .body(Body::empty())
        .map_err(|e| e.to_string())?;
    let response = sender
        .send_request(request)
        .await
        .map_err(|e| e.to_string())?;
    if response.status() != StatusCode::OK {
        return Err("pico_state_http_error".into());
    }
    let bytes = http_body_util::Limited::new(response.into_body(), 65536)
        .collect()
        .await
        .map_err(|e| e.to_string())?
        .to_bytes();
    serde_json::from_slice(&bytes).map_err(|e| e.to_string())
}
fn router(
    service: ControlService,
    access: &ConsoleAccess,
    authority: String,
    feedback: Option<PathBuf>,
    trial_profile: Option<PathBuf>,
    pico_preview: SocketAddr,
    pico_control: SocketAddr,
    remote: bool,
) -> Result<Router, String> {
    if [pico_preview, pico_control].iter().any(|pico| !pico.ip().is_loopback() || pico.port() == 0) {
        return Err("PICO receiver requires a nonzero loopback endpoint".into());
    }
    Ok(service
        .router()
        .merge(control_core::telemetry_http::router(
            service.clone(),
            feedback.clone(),
        ))
        .merge(control_core::trial_http::router(
            service.clone(),
            trial_profile,
            feedback.clone(),
        ))
        .merge(control_core::mocap::router_with_receiver(
            access.allowed_hosts(),
            "127.0.0.1:8770".parse().unwrap(),
        )?)
        .merge(control_core::pico_setup::router_with_preview(
            access.allowed_hosts(),
            Some(pico_preview),
        )?)
        .merge(control_core::q1_feedback::router_with_remote(
            authority, feedback, remote,
        )?)
        .route("/", get(|| async { Redirect::temporary("/console") }))
        .route(
            "/v2/mocap/state",
            get(move || async move {
                match tokio::time::timeout(Duration::from_millis(200), pico_state(pico_control)).await {
                    Ok(Ok(value)) => (StatusCode::OK, Json(value)),
                    _ => (
                        StatusCode::SERVICE_UNAVAILABLE,
                        Json(serde_json::json!({"error":"pico_receiver_unavailable"})),
                    ),
                }
            }),
        ))
}
#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a = Args::parse();
    if !a.listen.ip().is_loopback() && !a.allow_remote {
        return Err("remote console requires --allow-remote".into());
    }
    let backend = RemotePolicyBackend::connect(a.policy_socket)?;
    let rpent_client = backend.rpent_client();
    let x2_client = backend.x2_client();
    let listener = tokio::net::TcpListener::bind(a.listen).await?;
    let address = listener.local_addr()?;
    let authority = if address.ip().is_unspecified() && a.allow_loopback_forwarding {format!("127.0.0.1:{}",address.port())}else{address.to_string()};
    let mut access = ConsoleAccess::new(authority.clone(), a.allow_remote)?;
    if a.allow_loopback_forwarding {access=access.with_loopback_forwarding();}
    if address.ip().is_unspecified() && a.allow_remote {access=access.with_any_host();}
    let mut service = ControlService::new_with_remote(
        authority.clone(),
        Box::new(backend),
        ProcessManager::new(vec![])?,
        a.allow_remote,
    )?.with_debug(edge_core::debug_log::Paths::from_env());
    service=service.with_robot(&a.robot);
    if a.allow_loopback_forwarding {service=service.with_loopback_forwarding();}
    if address.ip().is_unspecified() && a.allow_remote {service=service.with_any_host();}
    let base = router(
        service.clone(),
        &access,
        authority,
        a.q1_feedback_file,
        a.trial_profile_file,
        a.pico_preview_receiver,
        a.pico_control_receiver.unwrap_or(a.pico_preview_receiver),
        a.allow_remote,
    )?;
    let app = if a.robot == "bumi" {
        base.merge(control_core::bumi::router(service.clone()))
    } else if a.robot == "x2" {
        base.merge(
            control_core::x2::X2ApiState::new(
                service.clone(),
                x2_client,
                a.x2_media_url,
                a.x2_log_dir,
            )
            .with_agent_base(a.x2_agent_url)
            .with_stereo_base(a.x2_stereo_url)
            .with_navi_socket(a.x2_navi_socket)
            .router(),
        )
    } else {
        base
    };
    let maintain = service.clone();
    let job = tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(100));
        loop {
            interval.tick().await;
            maintain.maintain();
        }
    });
    let rpent_job = if let Some(rpent_addr) = a.rpent_listen {
        if a.robot != "q1" {
            return Err("--rpent-listen is only supported for --robot q1".into());
        }
        let rpent_listener = tokio::net::TcpListener::bind(rpent_addr).await?;
        let rpent_local = rpent_listener.local_addr()?;
        let rpent_app = control_core::rpent_api::RpentApiState::new(rpent_client, a.camera_url)
            .router();
        println!("RPent Q1 API: http://{rpent_local}/v1/meta");
        Some(tokio::spawn(async move {
            let _ = axum::serve(rpent_listener, rpent_app)
                .with_graceful_shutdown(async {
                    let _ = tokio::signal::ctrl_c().await;
                })
                .await;
        }))
    } else {
        None
    };
    println!("Control core: http://{address}/console (independent policy-runner; runtime owns qualification)");
    let result = axum::serve(listener, access.protect(app))
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await;
    if let Some(job) = rpent_job {
        job.abort();
    }
    job.abort();
    service.shutdown();
    result?;
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    use axum::{
        body::{to_bytes, Body},
        http::Request,
    };
    use tower::ServiceExt;
    #[tokio::test]
    async fn offline_policy_keeps_pages_and_authenticated_state_available() {
        let authority = "127.0.0.1:8772";
        let backend =
            RemotePolicyBackend::connect("/tmp/missing-control-core-unit.sock".into()).unwrap();
        let service = ControlService::new(
            authority.into(),
            Box::new(backend),
            ProcessManager::new(vec![]).unwrap(),
        )
        .unwrap();
        let access = ConsoleAccess::new(authority.into(), false).unwrap();
        let app = access.protect(
            router(
                service.clone(),
                &access,
                authority.into(),
                None,
                None,
                "127.0.0.1:8773".parse().unwrap(),
                "127.0.0.1:8770".parse().unwrap(),
                false,
            )
            .unwrap(),
        );
        for path in [
            "/console",
            "/blinkmorph",
            "/telemetry",
            "/trial",
            "/pico/setup",
            "/mocap",
        ] {
            let response = app
                .clone()
                .oneshot(
                    Request::builder()
                        .uri(path)
                        .header("host", authority)
                        .body(Body::empty())
                        .unwrap(),
                )
                .await
                .unwrap();
            assert_eq!(response.status(), StatusCode::OK, "{path}");
        }
        let response = app
            .clone()
            .oneshot(
                Request::builder()
                    .uri("/v1/blinkmorph/state")
                    .header("host", authority)
                    .header("x-blinkmorph-token", service.token())
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        let value: serde_json::Value =
            serde_json::from_slice(&to_bytes(response.into_body(), 131072).await.unwrap()).unwrap();
        assert_eq!(
            value["backend"]["metrics"]["inference_service"]["connected"],
            false
        );
        assert_eq!(value["backend"]["execution_available"], false);
        assert_eq!(
            app.clone()
                .oneshot(
                    Request::builder()
                        .uri("/v1/blinkmorph/state")
                        .header("host", authority)
                        .body(Body::empty())
                        .unwrap()
                )
                .await
                .unwrap()
                .status(),
            StatusCode::FORBIDDEN
        );
        assert_eq!(
            app.oneshot(
                Request::builder()
                    .uri("/blinkmorph")
                    .header("host", authority)
                    .header("origin", "http://evil.example")
                    .body(Body::empty())
                    .unwrap()
            )
            .await
            .unwrap()
            .status(),
            StatusCode::FORBIDDEN
        );
    }
    #[test]
    fn cli_has_no_model_or_policy_configuration_argument() {
        assert!(Args::try_parse_from([
            "control-core",
            "--policy-socket",
            "/tmp/policy.sock",
            "--listen",
            "127.0.0.1:8772",
            "--q1-feedback-file",
            "/tmp/feedback.json",
            "--trial-profile-file",
            "/tmp/prepared-trial.json",
            "--pico-preview-receiver",
            "127.0.0.1:8773"
        ])
        .is_ok());
        assert!(Args::try_parse_from([
            "control-core",
            "--policy-socket",
            "/tmp/policy.sock",
            "--config",
            "model.json"
        ])
        .is_err());
    }
}

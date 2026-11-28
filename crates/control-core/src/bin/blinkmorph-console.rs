use axum::{
    http::{HeaderMap, StatusCode},
    response::Redirect,
    routing::get,
    Json,
};
use clap::Parser;
use control_core::{
    blinkmorph::{
        processes::{ProcessManager, Profile, ProfileSpec},
        ControlService,
    },
    blinkmorph_backend::PolicyBackend,
};
use policy_runner::adapters::blinkmorph::service::{read_pico_state, Config, Controller};
use std::{net::SocketAddr, path::PathBuf, time::Duration};
#[derive(Parser)]
struct Args {
    #[arg(long)]
    config: PathBuf,
    #[arg(long)]
    q1_feedback_file: Option<PathBuf>,
    #[arg(long, default_value = "127.0.0.1:8772")]
    listen: SocketAddr,
    /// Allow the explicitly configured non-loopback browser address.
    #[arg(long)]
    allow_remote: bool,
    #[arg(long)]
    pico_config: Option<PathBuf>,
    #[arg(long)]
    pico_token_file: Option<PathBuf>,
    #[arg(long)]
    mocap_binary: Option<PathBuf>,
    #[arg(long)]
    record_dir: Option<PathBuf>,
    #[arg(long)]
    stop_file: Option<PathBuf>,
}
#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a = Args::parse();
    if !a.listen.ip().is_loopback() && !a.allow_remote {
        return Err("remote console requires --allow-remote".into());
    }
    let text = std::fs::read(&a.config)?;
    if text.len() > 65536 {
        return Err("policy config exceeds64KiB".into());
    }
    let config: Config = serde_json::from_slice(&text)?;
    config.validate()?;
    let pico_addr = config.pico_state;
    let mut specs = vec![];
    match (
        a.pico_config,
        a.pico_token_file,
        a.mocap_binary,
        a.record_dir,
        a.stop_file,
    ) {
        (Some(c), Some(t), Some(e), Some(r), Some(s)) => {
            for profile in [Profile::Receiver, Profile::Record, Profile::Replay] {
                specs.push(ProfileSpec::pico_v2(
                    profile,
                    e.clone(),
                    c.clone(),
                    t.clone(),
                    r.clone(),
                    s.clone(),
                    Duration::from_secs(120),
                )?);
            }
        }
        (None, None, None, None, None) => {}
        _ => return Err("all five PICO process arguments must be supplied together".into()),
    }
    let controller = Controller::spawn(config)?;
    let listener = tokio::net::TcpListener::bind(a.listen).await?;
    let address = listener.local_addr()?;
    let authority = address.to_string();
    let access =
        control_core::console_access::ConsoleAccess::new(authority.clone(), a.allow_remote)?;
    let service = ControlService::new_with_remote(
        authority.clone(),
        Box::new(PolicyBackend::new(controller)),
        ProcessManager::new(specs)?,
        a.allow_remote,
    )?;
    let legacy = control_core::mocap::router_with_receiver(
        access.allowed_hosts(),
        "127.0.0.1:8770".parse()?,
    )?;
    let expected_host = authority.clone();
    let telemetry_router =
        control_core::telemetry_http::router(service.clone(), a.q1_feedback_file.clone());
    let router = service
        .router()
        .merge(telemetry_router)
        .merge(legacy)
        .merge(control_core::pico_setup::router_with_preview(
            access.allowed_hosts(),
            pico_addr,
        )?)
        .merge(control_core::q1_feedback::router_with_remote(
            authority.clone(),
            a.q1_feedback_file,
            a.allow_remote,
        )?)
        .route("/", get(|| async { Redirect::temporary("/blinkmorph") }))
        .route(
            "/v2/mocap/state",
            get(move |headers: HeaderMap| {
                let host = expected_host.clone();
                async move {
                    if headers.get("host").and_then(|h| h.to_str().ok()) != Some(host.as_str()) {
                        return (
                            StatusCode::FORBIDDEN,
                            Json(serde_json::json!({"error":"forbidden"})),
                        );
                    }
                    let Some(addr) = pico_addr else {
                        return (
                            StatusCode::SERVICE_UNAVAILABLE,
                            Json(serde_json::json!({"error":"pico_receiver_not_configured"})),
                        );
                    };
                    match tokio::task::spawn_blocking(move || read_pico_state(addr)).await {
                        Ok(Ok(v)) => (StatusCode::OK, Json(v)),
                        _ => (
                            StatusCode::SERVICE_UNAVAILABLE,
                            Json(serde_json::json!({"error":"pico_receiver_unavailable"})),
                        ),
                    }
                }
            }),
        );
    let maintain = service.clone();
    let job = tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(100));
        loop {
            interval.tick().await;
            maintain.maintain();
        }
    });
    println!("BlinkMorph console: http://{address}/blinkmorph (runtime owns qualification; no PICO capture started)");
    let result = axum::serve(listener, access.protect(router))
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await;
    job.abort();
    service.shutdown();
    result?;
    Ok(())
}

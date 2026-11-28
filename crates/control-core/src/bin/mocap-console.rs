use axum::{response::Redirect, routing::get};
use clap::Parser;
use std::{net::SocketAddr, path::PathBuf};

#[derive(Parser)]
#[command(about = "PC read-only mocap console; never connects to robot SDK or sends motion")]
struct Options {
    #[arg(long, default_value = "127.0.0.1:8771")]
    listen: SocketAddr,
    #[arg(long, default_value = "127.0.0.1:8770")]
    receiver: SocketAddr,
    #[arg(long, default_value = "127.0.0.1:8773")]
    pico_preview_receiver: SocketAddr,
    #[arg(long)]
    q1_feedback_file: Option<PathBuf>,
    /// Allow the explicitly configured non-loopback browser address.
    #[arg(long)]
    allow_remote: bool,
}
#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let options = Options::parse();
    if !options.listen.ip().is_loopback() && !options.allow_remote {
        return Err("remote console requires --allow-remote".into());
    }
    let listener = tokio::net::TcpListener::bind(options.listen).await?;
    let authority = listener.local_addr()?.to_string();
    let access =
        control_core::console_access::ConsoleAccess::new(authority.clone(), options.allow_remote)?;
    let peer_url = access.peer_url(8772, "/blinkmorph");
    let router =
        control_core::mocap::router_with_receiver(access.allowed_hosts(), options.receiver)?
            .merge(control_core::pico_setup::router_with_preview(
                access.allowed_hosts(),
                Some(options.pico_preview_receiver),
            )?)
            .merge(control_core::q1_feedback::router_with_remote(
                authority,
                options.q1_feedback_file,
                options.allow_remote,
            )?)
            .route(
                "/blinkmorph",
                get(move || {
                    let target = peer_url.clone();
                    async move { Redirect::temporary(&target) }
                }),
            )
            .route("/", get(|| async { Redirect::temporary("/pico/setup") }));
    println!(
        "PICO setup (read-only): http://{}/pico/setup",
        listener.local_addr()?
    );
    axum::serve(listener, access.protect(router))
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await?;
    Ok(())
}

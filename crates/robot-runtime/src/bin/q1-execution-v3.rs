use clap::{Parser, Subcommand};
use edge_core::{execution::*, execution_wire::*};
use robot_runtime::{
    execution_v3::*,
    sdk_ownership::{SdkOwnership, Q1_SDK_LOCK},
};
use std::{
    net::TcpListener,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
};
#[derive(Parser)]
#[command(
    about = "Authenticated Q1 execution v3; only synthetic mock backend is enabled by this CLI"
)]
struct Args {
    #[command(subcommand)]
    command: Command,
}
#[derive(Subcommand)]
enum Command {
    MockServer {
        #[arg(long, default_value = "127.0.0.1:9733")]
        bind: String,
        #[arg(long)]
        key_file: PathBuf,
        #[arg(long, default_value = "policy")]
        principal: String,
        #[arg(long,default_value=Q1_SDK_LOCK)]
        ownership_lock: PathBuf,
        #[arg(long, default_value_t = 0)]
        run_for_ms: u64,
        #[arg(long, default_value = "mock-model")]
        model_package: String,
        #[arg(long, default_value = "mock-hardware")]
        hardware_profile: String,
        #[arg(long)]
        audit_file: Option<PathBuf>,
        #[arg(long, default_value_t = 67_108_864)]
        audit_max_bytes: u64,
    },
    MockCycle {
        #[arg(long, default_value = "127.0.0.1:9733")]
        server: String,
        #[arg(long)]
        key_file: PathBuf,
        #[arg(long, default_value = "policy")]
        principal: String,
    },
}
fn key(path: &std::path::Path) -> Result<Vec<u8>, String> {
    use std::os::unix::fs::MetadataExt;
    let meta = std::fs::symlink_metadata(path).map_err(|e| e.to_string())?;
    if !meta.is_file() || meta.mode() & 0o077 != 0 || meta.len() < 32 || meta.len() > 4096 {
        return Err("key_file_requires_regular_private_32_to_4096_bytes".into());
    }
    std::fs::read(path).map_err(|e| e.to_string())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
fn run() -> Result<(), String> {
    match Args::parse().command {
        Command::MockServer {
            bind,
            key_file,
            principal,
            ownership_lock,
            run_for_ms,
            model_package,
            hardware_profile,
            audit_file,
            audit_max_bytes,
        } => {
            let key = key(&key_file)?;
            let listener = TcpListener::bind(&bind).map_err(|e| e.to_string())?;
            if !listener
                .local_addr()
                .map_err(|e| e.to_string())?
                .ip()
                .is_loopback()
            {
                return Err("mock_server_requires_loopback".into());
            }
            let _ownership = SdkOwnership::acquire(&ownership_lock)?;
            let session = format!("mock-{:032x}", rand::random::<u128>());
            let mut runtime = ChannelRuntime::mock_configured(
                &session,
                monotonic_ns(),
                &hardware_profile,
                &model_package,
            )?;
            if let Some(path) = audit_file {
                runtime = runtime.with_audit(Arc::new(edge_core::audit::Journal::open(
                    &path,
                    audit_max_bytes,
                )?));
            }
            let quit = Arc::new(AtomicBool::new(false));
            install_shutdown(quit.clone())?;
            if run_for_ms > 0 {
                let quit = quit.clone();
                std::thread::spawn(move || {
                    std::thread::sleep(std::time::Duration::from_millis(run_for_ms));
                    quit.store(true, Ordering::Release);
                });
            }
            eprintln!("synthetic-only execution v3 listening on {bind}; session {session}");
            serve(
                listener,
                runtime,
                ServerConfig {
                    principal,
                    key,
                    allow_non_loopback: false,
                },
                quit,
            )
        }
        Command::MockCycle {
            server,
            key_file,
            principal,
        } => {
            let mut c = V3Client::connect(server, &key(&key_file)?, &principal)?;
            let o = c
                .request(Request::Observe)?
                .observation
                .ok_or("observation_missing")?;
            if o.source != SourceKind::Synthetic {
                return Err("mock_cycle_refuses_native_runtime".into());
            }
            let b = Binding {
                robot_id: "q1".into(),
                hardware_profile: "mock-hardware".into(),
                model_package: "mock-model".into(),
                runtime_session: c.runtime_session.clone(),
                control_epoch: monotonic_ns(),
                task_id: "mock-cycle".into(),
                task_generation: 1,
                model_generation: 1,
                mode: Mode::Motion,
                source: None,
            };
            let prepared = c.request(Request::Prepare { binding: b.clone() })?;
            if let Some(e) = prepared.error {
                return Err(e);
            }
            let (_, upper) = c.runtime_now_bounds()?;
            let permit = c.request(Request::Permit {
                binding: b.clone(),
                operator_expires_ns: upper + 100_000_000,
                human: None,
            })?;
            if let Some(e) = permit.error {
                return Err(e);
            }
            let o = permit.observation.ok_or("observation_missing")?;
            let (_, upper) = c.runtime_now_bounds()?;
            let t = Target {
                                version: VERSION,
                binding: b.clone(),
                sequence: 1,
                observation_sequence: o.sequence,
                source_sequence: None,
                deadlines: Deadlines {
                    generated_at_ns: upper.saturating_sub(1_000_000).max(o.observed_at_ns),
                    target_expires_ns: upper + 40_000_000,
                    observation_expires_ns: o.observed_at_ns + 80_000_000,
                    operator_expires_ns: permit.runtime_received_ns + 80_000_000,
                    source_expires_ns: None,
                },
                native_target: [0.; 22],
                policy_action: [0.; 29],
                moving: false,
            };
            let r = c.request(Request::Target { target: t })?;
            if let Some(e) = r.error {
                return Err(e);
            }
            if r.receipt
                .as_ref()
                .is_none_or(|r| r.stage != ReceiptStage::SdkPublished)
            {
                return Err("sdk_publication_receipt_missing".into());
            }
            println!("{}", serde_json::to_string(&r).map_err(|e| e.to_string())?);
            let stopped = c.request(Request::Fence { binding: b })?;
            if stopped.error.is_some() || !stopped.stopped {
                return Err("stop_not_confirmed".into());
            }
            println!(
                "{}",
                serde_json::to_string(&stopped).map_err(|e| e.to_string())?
            );
            Ok(())
        }
    }
}

fn install_shutdown(quit: Arc<AtomicBool>) -> Result<(), String> {
    let (tx, rx) = std::sync::mpsc::sync_channel(1);
    std::thread::spawn(move || {
        let result = (|| -> Result<(), String> {
            let runtime = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .map_err(|e| e.to_string())?;
            runtime.block_on(async {
                let mut interrupt =
                    tokio::signal::unix::signal(tokio::signal::unix::SignalKind::interrupt())
                        .map_err(|e| e.to_string())?;
                let mut terminate =
                    tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
                        .map_err(|e| e.to_string())?;
                tx.send(Ok(())).map_err(|e| e.to_string())?;
                tokio::select! {_=interrupt.recv()=>{},_=terminate.recv()=>{}}
                quit.store(true, Ordering::Release);
                Ok(())
            })
        })();
        if let Err(e) = result {
            let _ = tx.try_send(Err(e));
        }
    });
    rx.recv_timeout(std::time::Duration::from_secs(1))
        .map_err(|e| e.to_string())?
}

use clap::Parser;
use std::{
    fs,
    net::SocketAddr,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::Duration,
};
use vln_runner::{
    diagnostics::InferLogger,
    engine::{mock::MockVlnEngine, VlnEngine},
    server::{build_router, spawn_unix_socket_server, VlnServerState},
    session_mgr::SessionManager,
    VlnRunnerConfig,
};

#[derive(Parser, Debug)]
#[command(
    name = "vln-runner",
    about = "Independent Vision-Language Navigation (LightNav-0.5 / APXinf CUDA) HTTP+WS inference service"
)]
struct Args {
    /// Optional JSON configuration file (`embodied.vln_runner/v1`).
    #[arg(long)]
    config: Option<PathBuf>,
    /// Override HTTP/WS bind address (e.g. `0.0.0.0:9750` or `127.0.0.1:9750`).
    #[arg(long)]
    listen: Option<String>,
    /// Optional local Unix domain socket path for single-host loopback testing.
    #[arg(long)]
    socket: Option<PathBuf>,
    /// Override backend (`apxinf_cuda` or `mock`).
    #[arg(long)]
    backend: Option<String>,
    /// Override LightNav-0.5 checkpoint directory (e.g. `/home/kyoka/models/LightNav-0.5`).
    #[arg(long)]
    model_dir: Option<PathBuf>,
    /// Override quantization mode (`bf16` or `w8a8`).
    #[arg(long)]
    quant: Option<String>,
    /// Override LightNav task (`vlnce` or `trackvla`).
    #[arg(long)]
    task: Option<String>,
    /// Override CUDA device index.
    #[arg(long)]
    device: Option<usize>,
    /// Override directory for `vln_infer.jsonl`.
    #[arg(long)]
    log_dir: Option<PathBuf>,
}

fn build_engine(cfg: &VlnRunnerConfig) -> Result<Arc<dyn VlnEngine>, String> {
    match cfg.backend.as_str() {
        "mock" => Ok(Arc::new(MockVlnEngine::new(cfg.mock_infer_delay_ms))),
        "apxinf_cuda" => {
            #[cfg(feature = "apxinf-cuda")]
            {
                let model_dir = cfg
                    .model_dir
                    .as_deref()
                    .ok_or("backend 'apxinf_cuda' requires --model-dir or config.model_dir")?;
                // Enable APXinf stream-ordered CUDA buffer reuse by default unless the
                // operator explicitly overrides it.
                if std::env::var_os("APXINF_CUDA_ALLOC_CACHE").is_none() {
                    // SAFETY: invoked at process startup before CUDA worker thread spawns.
                    unsafe {
                        std::env::set_var("APXINF_CUDA_ALLOC_CACHE", "1");
                    }
                }
                let engine = vln_runner::engine::apxinf_lightnav::ApxinfLightNavEngine::load(
                    model_dir,
                    &cfg.task_name,
                    &cfg.quant_mode,
                    cfg.device_id,
                    cfg.max_seq_len,
                    cfg.max_new_tokens,
                    cfg.vit_cache_entries,
                )?;
                Ok(Arc::new(engine))
            }
            #[cfg(not(feature = "apxinf-cuda"))]
            {
                Err("vln-runner was compiled without feature 'apxinf-cuda'; rebuild with `--features apxinf-cuda` or pass `--backend mock`".into())
            }
        }
        other => Err(format!("unknown backend '{other}'")),
    }
}

#[tokio::main]
async fn main() {
    let args = Args::parse();
    let mut cfg = if let Some(path) = &args.config {
        let raw = fs::read_to_string(path).unwrap_or_else(|e| {
            eprintln!("vln-runner: failed to read config {}: {e}", path.display());
            std::process::exit(1);
        });
        serde_json::from_str::<VlnRunnerConfig>(&raw).unwrap_or_else(|e| {
            eprintln!("vln-runner: invalid config {}: {e}", path.display());
            std::process::exit(1);
        })
    } else {
        VlnRunnerConfig::default()
    };

    if let Some(listen) = args.listen {
        cfg.listen_addr = listen;
    }
    if let Some(socket) = args.socket {
        cfg.socket = Some(socket);
    }
    if let Some(backend) = args.backend {
        cfg.backend = backend;
    }
    if let Some(model_dir) = args.model_dir {
        cfg.model_dir = Some(model_dir);
    }
    if let Some(quant) = args.quant {
        cfg.quant_mode = quant;
    }
    if let Some(task) = args.task {
        cfg.task_name = task;
    }
    if let Some(device) = args.device {
        cfg.device_id = device;
    }
    if let Some(log_dir) = args.log_dir {
        cfg.log_dir = log_dir;
    }

    if let Err(e) = cfg.validate() {
        eprintln!("vln-runner: config error: {e}");
        std::process::exit(1);
    }

    let auth_token = cfg.resolve_auth_token().unwrap_or_else(|e| {
        eprintln!("vln-runner: auth config error: {e}");
        std::process::exit(1);
    });

    let logger = match InferLogger::open(&cfg.log_dir) {
        Ok(l) => Arc::new(l),
        Err(e) => {
            eprintln!("vln-runner: failed to open infer logger ({e}); continuing without file log");
            Arc::new(InferLogger::disabled())
        }
    };

    eprintln!(
        "vln-runner: loading backend={} quant={} model_dir={:?}...",
        cfg.backend, cfg.quant_mode, cfg.model_dir
    );
    let t_load = std::time::Instant::now();
    let engine = build_engine(&cfg).unwrap_or_else(|e| {
        eprintln!("vln-runner: engine init failed: {e}");
        std::process::exit(1);
    });
    let info = engine.info();
    eprintln!(
        "vln-runner: ready in {:.2}s (backend={}, model={}, quant={})",
        t_load.elapsed().as_secs_f64(),
        info.backend,
        info.model_id,
        info.quant_mode
    );

    let endpoint_label = format!("http://{}", cfg.listen_addr);
    let sessions = Arc::new(SessionManager::new(
        engine,
        cfg.max_sessions,
        cfg.idle_ttl_s,
        endpoint_label,
        "ws".into(),
    ));
    let status = sessions.service_status();
    if let Some(warn) = &status.power_mode_warning {
        eprintln!("vln-runner: WARNING: {warn}");
    }

    let state = Arc::new(VlnServerState {
        sessions: Arc::clone(&sessions),
        logger,
        auth_token,
        max_image_bytes: cfg.max_image_bytes,
        step_watchdog: Duration::from_millis(cfg.step_watchdog_ms),
    });

    let stop = Arc::new(AtomicBool::new(false));
    let unix_handle = if let Some(sock) = cfg.socket.clone() {
        match spawn_unix_socket_server(sock.clone(), Arc::clone(&state), Arc::clone(&stop)) {
            Ok(h) => {
                eprintln!("vln-runner: unix ipc listening on {}", sock.display());
                Some(h)
            }
            Err(e) => {
                eprintln!("vln-runner: failed to bind unix socket {}: {e}", sock.display());
                std::process::exit(1);
            }
        }
    } else {
        None
    };

    // Background idle session reaper (every 5s)
    let reaper_sessions = Arc::clone(&sessions);
    let reaper_stop = Arc::clone(&stop);
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_secs(5));
        while !reaper_stop.load(Ordering::Acquire) {
            interval.tick().await;
            let reaped = reaper_sessions.reap_expired();
            if reaped > 0 {
                eprintln!("vln-runner: reaped {reaped} expired idle session(s)");
            }
        }
    });

    let addr: SocketAddr = cfg.listen_addr.parse().unwrap_or_else(|e| {
        eprintln!("vln-runner: invalid listen_addr '{}': {e}", cfg.listen_addr);
        std::process::exit(1);
    });
    let listener = tokio::net::TcpListener::bind(addr).await.unwrap_or_else(|e| {
        eprintln!("vln-runner: failed to bind {addr}: {e}");
        std::process::exit(1);
    });
    eprintln!(
        "vln-runner: HTTP+WS listening on http://{addr} (WS /v1/vln/stream, log={})",
        state.logger.path().display()
    );

    let app = build_router(state);
    let stop_sig = Arc::clone(&stop);
    let shutdown = async move {
        let ctrl_c = async {
            let _ = tokio::signal::ctrl_c().await;
        };
        #[cfg(unix)]
        let terminate = async {
            if let Ok(mut sig) =
                tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
            {
                sig.recv().await;
            }
        };
        #[cfg(not(unix))]
        let terminate = std::future::pending::<()>();
        tokio::select! {
            _ = ctrl_c => {},
            _ = terminate => {},
        }
        eprintln!("vln-runner: shutting down...");
        stop_sig.store(true, Ordering::Release);
    };

    if let Err(e) = axum::serve(listener, app)
        .with_graceful_shutdown(shutdown)
        .await
    {
        eprintln!("vln-runner: server error: {e}");
    }
    stop.store(true, Ordering::Release);
    if let Some(h) = unix_handle {
        let _ = h.join();
    }
}

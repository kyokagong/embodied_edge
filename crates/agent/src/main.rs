use agent::{
    audit::recorder::AuditRecorder,
    config::AgentConfig,
    duplex::session_runner::{DuplexSessionRunner, DuplexStatusSnapshot},
    executor::{action_executor::ActionExecutor, control_core_client::ControlCoreClient},
    http_bridge::AgentHttpState,
    memory::{extractor::AsyncMemoryExtractor, store::ContextMemoryStore},
    perception,
    runtime::{
        agent_loop::AgentLoop,
        events::{TurnRuntimeStatus, UiEvent},
        judger::TaskJudger,
        llm_flash::FlashLlmClient,
        queues::DualQueueBus,
    },
    skills::registry::SkillRegistry,
};
use clap::Parser;
use serde_json::json;
use std::{
    net::SocketAddr,
    path::PathBuf,
    sync::{atomic::AtomicBool, Arc},
    time::Duration,
};
use tokio::sync::{broadcast, RwLock};

#[derive(Parser)]
#[command(about = "embodied_edge System 2 Agent runtime (never initiates hardware motion on startup)")]
struct Args {
    #[arg(long, default_value = "config/agent/agent-config.json")]
    config: PathBuf,
    #[arg(long)]
    listen: Option<SocketAddr>,
    #[arg(long)]
    control_core_url: Option<String>,
    #[arg(long)]
    skills_dir: Option<PathBuf>,
    #[arg(long)]
    memory_db: Option<PathBuf>,
    #[arg(long)]
    audit_dir: Option<PathBuf>,
    #[arg(long)]
    work_root: Option<PathBuf>,
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    let mut cfg = AgentConfig::load_or_create(&args.config)?;

    if let Some(cc) = args.control_core_url {
        cfg.control_core_url = cc;
    }
    if let Some(sd) = args.skills_dir {
        cfg.skills_dir = sd.to_string_lossy().into_owned();
    }
    if let Some(db) = args.memory_db {
        cfg.memory_db_path = db.to_string_lossy().into_owned();
    }
    if let Some(ad) = args.audit_dir {
        cfg.audit_log_dir = ad.to_string_lossy().into_owned();
    }

    let listen_addr: SocketAddr = match args.listen {
        Some(a) => a,
        None => cfg.listen.parse()?,
    };
    let work_root = args
        .work_root
        .unwrap_or_else(|| std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")));

    let cc = Arc::new(ControlCoreClient::new(cfg.control_core_url.clone()));
    // Read-only capability discovery on boot; NEVER executes any motion on startup.
    let caps = cc
        .get_capabilities()
        .await
        .unwrap_or_else(|_| json!({ "runtime_connected": false, "runtime_read_only": true }));

    let skills_path = {
        let p = PathBuf::from(&cfg.skills_dir);
        if p.is_absolute() {
            p
        } else {
            work_root.join(p)
        }
    };
    let skills = Arc::new(RwLock::new(SkillRegistry::load_from_dir(&skills_path, &caps)?));
    let memory = Arc::new(ContextMemoryStore::open(
        &cfg.memory_db_path,
        cfg.compact_token_threshold,
    )?);
    let audit = Arc::new(AuditRecorder::open(std::path::Path::new(&cfg.audit_log_dir)));
    let extract_interval = Duration::from_secs(cfg.memory_extract_interval_secs.max(15));
    let initial_max_steps = cfg.max_steps_per_turn.clamp(1, 500);
    let config = Arc::new(RwLock::new(cfg));
    let turn_status = Arc::new(RwLock::new(TurnRuntimeStatus::idle(initial_max_steps)));
    let duplex_status = Arc::new(RwLock::new(DuplexStatusSnapshot::idle()));
    let active_duplex = Arc::new(AtomicBool::new(false));

    let bus = Arc::new(DualQueueBus::new());
    let (ui_tx, _) = broadcast::channel::<UiEvent>(256);
    audit.attach_ui_tx(ui_tx.clone());
    let llm = Arc::new(FlashLlmClient::with_audit(audit.clone()));
    let executor = Arc::new(ActionExecutor::new(
        bus.clone(),
        cc.clone(),
        config.clone(),
        audit.clone(),
        ui_tx.clone(),
        work_root,
    ));
    let judger = Arc::new(TaskJudger::with_duplex_flag(
        bus.clone(),
        memory.clone(),
        executor.clone(),
        config.clone(),
        audit.clone(),
        ui_tx.clone(),
        active_duplex.clone(),
    ));
    let (extractor, post_rx) = AsyncMemoryExtractor::new();
    let extractor = Arc::new(extractor);
    let duplex_runner = Arc::new(DuplexSessionRunner {
        bus: bus.clone(),
        memory: memory.clone(),
        extractor: extractor.clone(),
        skills: skills.clone(),
        executor: executor.clone(),
        config: config.clone(),
        audit: audit.clone(),
        turn_status: turn_status.clone(),
        duplex_status: duplex_status.clone(),
        active_duplex: active_duplex.clone(),
        ui_tx: ui_tx.clone(),
    });
    let agent_loop = Arc::new(AgentLoop {
        bus: bus.clone(),
        memory: memory.clone(),
        extractor,
        skills: skills.clone(),
        executor: executor.clone(),
        llm: llm.clone(),
        config: config.clone(),
        audit: audit.clone(),
        turn_status: turn_status.clone(),
        ui_tx: ui_tx.clone(),
        duplex: Some(duplex_runner),
    });

    let http_state = AgentHttpState {
        config: config.clone(),
        config_path: args.config.clone(),
        cc: cc.clone(),
        bus,
        memory: memory.clone(),
        skills: skills.clone(),
        executor: executor.clone(),
        judger: judger.clone(),
        llm,
        audit: audit.clone(),
        turn_status,
        duplex_status,
        ui_tx: ui_tx.clone(),
    };

    let listener = tokio::net::TcpListener::bind(listen_addr).await?;
    let local_addr = listener.local_addr()?;
    println!("embodied_edge System 2 Agent listening on http://{local_addr} (startup read-only)");
    audit.log(
        "INFO",
        "system",
        "agent_started",
        None,
        format!("Agent 服务已启动 http://{local_addr}（只读探测完成，未自动执行动作）"),
        json!({
            "listen": local_addr.to_string(),
            "control_core_url": cc.base_url(),
            "skills": skills.read().await.loaded_summary(),
            "memory": memory.memory_stats(),
        }),
    );

    let loop_task = tokio::spawn(async move {
        agent_loop.run_forever().await;
    });
    let watcher_task = tokio::spawn(perception::visual_watcher::run(cc.clone(), judger.clone()));
    let slam_task = tokio::spawn(perception::slam_bridge::run(cc, memory.clone()));
    let mem_task = tokio::spawn(AsyncMemoryExtractor::run_workers(
        memory,
        ui_tx,
        post_rx,
        extract_interval,
    ));

    let res = axum::serve(listener, http_state.router())
        .with_graceful_shutdown(async {
            let _ = tokio::signal::ctrl_c().await;
        })
        .await;

    loop_task.abort();
    watcher_task.abort();
    slam_task.abort();
    mem_task.abort();
    res?;
    Ok(())
}

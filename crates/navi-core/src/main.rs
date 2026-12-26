use clap::Parser;
use navi_core::{service::run, NaviCoreConfig};
use std::{fs, path::PathBuf};

#[derive(Parser, Debug)]
#[command(
    name = "navi-core",
    about = "Independent SLAM/Navigation/Autonomous Exploration/Semantic Mapping service for Lingxi X2"
)]
struct Args {
    #[arg(long)]
    config: Option<PathBuf>,
    #[arg(long)]
    socket: Option<PathBuf>,
    #[arg(long)]
    runtime_socket: Option<PathBuf>,
    #[arg(long)]
    visual_socket: Option<PathBuf>,
    #[arg(long)]
    yolo_socket: Option<PathBuf>,
    #[arg(long)]
    media_url: Option<String>,
    #[arg(long)]
    log_dir: Option<PathBuf>,
}

fn main() {
    let args = Args::parse();
    let mut cfg = if let Some(p) = &args.config {
        let raw = fs::read_to_string(p).unwrap_or_else(|e| {
            eprintln!("navi-core: failed to read config {}: {e}", p.display());
            std::process::exit(1);
        });
        serde_json::from_str::<NaviCoreConfig>(&raw).unwrap_or_else(|e| {
            eprintln!("navi-core: invalid config {}: {e}", p.display());
            std::process::exit(1);
        })
    } else {
        NaviCoreConfig::default()
    };
    if let Some(s) = args.socket {
        cfg.socket = s;
    }
    if let Some(r) = args.runtime_socket {
        cfg.runtime_socket = r;
    }
    if let Some(v) = args.visual_socket {
        cfg.visual_socket = v;
    }
    if let Some(y) = args.yolo_socket {
        cfg.yolo_socket = y;
    }
    if let Some(m) = args.media_url {
        cfg.media_url = m;
    }
    if let Some(l) = args.log_dir {
        cfg.log_dir = l;
    }
    if let Err(e) = run(cfg) {
        eprintln!("navi-core fatal: {e}");
        std::process::exit(1);
    }
}

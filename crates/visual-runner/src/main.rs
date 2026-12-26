use clap::Parser;
use edge_core::{
    policy_rpc::{read_frame, write_frame},
    x2_nav::VisualProjectRequest,
};
use serde_json::{json, Value};
use std::{
    fs,
    os::unix::net::{UnixListener, UnixStream},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc, Mutex,
    },
    thread,
    time::Duration,
};
use visual_runner::{
    project3d::handle_project_request,
    trt_stereo::{spawn_http_server, TrtStereoState},
    VisualRunnerConfig,
};

#[derive(Parser, Debug)]
#[command(
    name = "visual-runner",
    about = "Independent geometric visual & TRT stereo disparity service for Lingxi X2"
)]
struct Args {
    #[arg(long)]
    config: Option<PathBuf>,
    #[arg(long)]
    socket: Option<PathBuf>,
    #[arg(long)]
    log_dir: Option<PathBuf>,
    #[arg(long)]
    media_url: Option<String>,
}

fn handle_ipc(
    mut stream: UnixStream,
    stereo: &Arc<Mutex<TrtStereoState>>,
    media_url: &str,
    project_count: &Arc<AtomicU64>,
) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(5)));
    let req: Value = match read_frame(&mut stream) {
        Ok(v) => v,
        Err(_) => return,
    };
    let kind = req["kind"].as_str().unwrap_or("");
    let reply = match kind {
        "health" | "status" => {
            let st = stereo.lock().unwrap();
            let status = st.service_status(project_count.load(Ordering::Relaxed));
            json!({
                "ok": true,
                "status": status,
            })
        }
        "project_3d" => match serde_json::from_value::<VisualProjectRequest>(req["request"].clone())
        {
            Ok(proj_req) => {
                project_count.fetch_add(1, Ordering::Relaxed);
                let resp = handle_project_request(media_url, &proj_req);
                json!({
                    "ok": resp.ok,
                    "response": resp,
                })
            }
            Err(e) => json!({
                "ok": false,
                "error": format!("invalid_project_request:{e}"),
            }),
        },
        _ => json!({
            "ok": false,
            "error": format!("unknown_visual_ipc_kind:{kind}"),
        }),
    };
    let _ = write_frame(&mut stream, &reply);
}

fn main() {
    let args = Args::parse();
    let mut cfg = if let Some(p) = &args.config {
        let raw = fs::read_to_string(p).unwrap_or_else(|e| {
            eprintln!("visual-runner: failed to read config {}: {e}", p.display());
            std::process::exit(1);
        });
        serde_json::from_str::<VisualRunnerConfig>(&raw).unwrap_or_else(|e| {
            eprintln!("visual-runner: invalid config {}: {e}", p.display());
            std::process::exit(1);
        })
    } else {
        VisualRunnerConfig::default()
    };
    if let Some(s) = args.socket {
        cfg.socket = s;
    }
    if let Some(l) = args.log_dir {
        cfg.log_dir = l;
    }
    if let Some(m) = args.media_url {
        cfg.media_url = m;
    }
    if let Err(e) = cfg.validate() {
        eprintln!("visual-runner: config error: {e}");
        std::process::exit(1);
    }

    if let Some(parent) = cfg.socket.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let _ = fs::remove_file(&cfg.socket);
    let listener = UnixListener::bind(&cfg.socket).unwrap_or_else(|e| {
        eprintln!("visual-runner: bind {} failed: {e}", cfg.socket.display());
        std::process::exit(1);
    });
    let _ = listener.set_nonblocking(true);

    let stop = Arc::new(AtomicBool::new(false));
    let stereo_state = Arc::new(Mutex::new(TrtStereoState::new(
        cfg.stereo_trt.clone(),
        &cfg.log_dir,
    )));
    let http_handle = match spawn_http_server(
        cfg.stereo_trt.clone(),
        Arc::clone(&stereo_state),
        Arc::clone(&stop),
    ) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("visual-runner: stereo HTTP disabled ({e})");
            None
        }
    };

    eprintln!(
        "visual-runner listening on ipc={} stereo_http={}",
        cfg.socket.display(),
        cfg.stereo_trt.listen
    );

    let project_count = Arc::new(AtomicU64::new(0));
    let media_url_shared = Arc::new(cfg.media_url.clone());
    while !stop.load(Ordering::Acquire) {
        match listener.accept() {
            Ok((stream, _)) => {
                let _ = stream.set_nonblocking(false);
                let st_c = Arc::clone(&stereo_state);
                let url_c = Arc::clone(&media_url_shared);
                let cnt_c = Arc::clone(&project_count);
                let _ = thread::Builder::new()
                    .name("visual-ipc-req".into())
                    .spawn(move || handle_ipc(stream, &st_c, &url_c, &cnt_c));
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(10));
            }
            Err(_) => {
                thread::sleep(Duration::from_millis(25));
            }
        }
    }
    if let Some(h) = http_handle {
        let _ = h.join();
    }
    let _ = fs::remove_file(&cfg.socket);
}

use clap::Parser;
use edge_core::{
    policy_rpc::{clock_ns, read_frame, write_frame},
    x2_nav::{YoloDetectRequest, YoloDetectResponse, YoloServiceStatus},
};
use serde_json::{json, Value};
use std::{
    fs::{self, File, OpenOptions},
    io::Write,
    os::unix::{
        fs::OpenOptionsExt,
        net::{UnixListener, UnixStream},
    },
    path::PathBuf,
    sync::{Arc, Mutex, RwLock},
    thread,
    time::{Duration, Instant},
};
use yolo_runner::{
    remote_vlm::{detect_via_remote_vlm, resolve_endpoint},
    trt_yolo::TrtYoloEngine,
    YoloRunnerConfig,
};

#[derive(Parser, Debug)]
#[command(
    name = "yolo-runner",
    about = "Independent 2D open-vocabulary object detection service for Lingxi X2"
)]
struct Args {
    #[arg(long)]
    config: Option<PathBuf>,
    #[arg(long)]
    socket: Option<PathBuf>,
    #[arg(long)]
    log_dir: Option<PathBuf>,
    #[arg(long)]
    backend: Option<String>,
}

/// Shared concurrent runtime: `status` reads `RwLock` in <1ms without EVER blocking on VLM/TRT calls.
struct YoloRuntime {
    cfg: YoloRunnerConfig,
    trt: Mutex<TrtYoloEngine>,
    status: RwLock<YoloServiceStatus>,
    journal: Mutex<Option<File>>,
}

impl YoloRuntime {
    fn new(cfg: YoloRunnerConfig) -> Arc<Self> {
        let _ = fs::create_dir_all(&cfg.log_dir);
        let journal = OpenOptions::new()
            .create(true)
            .append(true)
            .mode(0o600)
            .open(cfg.log_dir.join("yolo-detect.jsonl"))
            .ok();
        let trt = TrtYoloEngine::new(
            cfg.trt_shim_path.clone(),
            cfg.trt_engine_path.clone(),
            cfg.idle_unload_secs,
        );
        let remote_ok = resolve_endpoint(&cfg).is_some();
        let init_status = YoloServiceStatus {
            connected: true,
            backend: cfg.backend.clone(),
            engine_loaded: false,
            engine_path: Some(trt.engine_path_str()),
            remote_vlm_configured: remote_ok,
            detect_count: 0,
            last_infer_ms: None,
            last_error: None,
        };
        Arc::new(Self {
            cfg,
            trt: Mutex::new(trt),
            status: RwLock::new(init_status),
            journal: Mutex::new(journal),
        })
    }

    fn status(&self) -> YoloServiceStatus {
        let mut st = self.status.read().unwrap().clone();
        st.remote_vlm_configured = resolve_endpoint(&self.cfg).is_some();
        st
    }

    fn log_event(&self, entry: Value) {
        if let Ok(mut guard) = self.journal.lock() {
            if let Some(f) = guard.as_mut() {
                let _ = writeln!(f, "{entry}");
                let _ = f.flush();
            }
        }
    }

    fn handle_detect(&self, req: YoloDetectRequest) -> YoloDetectResponse {
        let t0 = Instant::now();
        let (used_backend, res) = match self.cfg.backend.as_str() {
            "trt_yoloworld_fp16" => {
                let mut trt = self.trt.lock().unwrap();
                let r = trt.detect(&req.image_jpeg_b64, req.prompt_hint.as_deref());
                let loaded = trt.is_loaded();
                if let Ok(mut st) = self.status.write() {
                    st.engine_loaded = loaded;
                }
                ("trt_yoloworld_fp16".to_string(), r)
            }
            "hybrid" => {
                let has_trt = self.trt.lock().unwrap().artifacts_present();
                if has_trt {
                    let mut trt = self.trt.lock().unwrap();
                    let r = trt.detect(&req.image_jpeg_b64, req.prompt_hint.as_deref());
                    let loaded = trt.is_loaded();
                    if let Ok(mut st) = self.status.write() {
                        st.engine_loaded = loaded;
                    }
                    ("trt_yoloworld_fp16".to_string(), r)
                } else if let Some(ep) = resolve_endpoint(&self.cfg) {
                    (
                        "remote_vlm_async".to_string(),
                        detect_via_remote_vlm(&ep, &req.image_jpeg_b64, req.prompt_hint.as_deref()),
                    )
                } else {
                    (
                        "hybrid".to_string(),
                        Err("no_trt_engine_and_no_remote_vlm_configured".into()),
                    )
                }
            }
            _ => {
                if let Some(ep) = resolve_endpoint(&self.cfg) {
                    (
                        "remote_vlm_async".to_string(),
                        detect_via_remote_vlm(&ep, &req.image_jpeg_b64, req.prompt_hint.as_deref()),
                    )
                } else {
                    (
                        "remote_vlm_async".to_string(),
                        Err("remote_vlm_not_configured".into()),
                    )
                }
            }
        };

        let infer_ms = (t0.elapsed().as_secs_f64() * 10000.0).round() / 10.0;
        let mono_ms = clock_ns().unwrap_or(0) / 1_000_000;
        match res {
            Ok(detections) => {
                if let Ok(mut st) = self.status.write() {
                    st.detect_count = st.detect_count.saturating_add(1);
                    st.last_infer_ms = Some(infer_ms);
                    st.last_error = None;
                }
                self.log_event(json!({
                    "event": "detect_ok",
                    "mono_ms": mono_ms,
                    "request_id": req.request_id,
                    "camera_id": req.camera_id,
                    "backend": used_backend,
                    "infer_ms": infer_ms,
                    "count": detections.len(),
                }));
                YoloDetectResponse {
                    ok: true,
                    backend: used_backend,
                    infer_ms,
                    detections,
                    error: None,
                }
            }
            Err(e) => {
                if let Ok(mut st) = self.status.write() {
                    st.last_infer_ms = Some(infer_ms);
                    st.last_error = Some(e.clone());
                }
                self.log_event(json!({
                    "event": "detect_error",
                    "mono_ms": mono_ms,
                    "request_id": req.request_id,
                    "camera_id": req.camera_id,
                    "backend": used_backend,
                    "infer_ms": infer_ms,
                    "error": e,
                }));
                YoloDetectResponse {
                    ok: false,
                    backend: used_backend,
                    infer_ms,
                    detections: Vec::new(),
                    error: Some(e),
                }
            }
        }
    }
}

fn handle_client(mut stream: UnixStream, rt: Arc<YoloRuntime>) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(30)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));
    let req: Value = match read_frame(&mut stream) {
        Ok(v) => v,
        Err(_) => return,
    };
    let kind = req["kind"].as_str().unwrap_or("");
    let reply = match kind {
        "health" | "status" => json!({
            "ok": true,
            "status": rt.status(),
        }),
        "detect" => match serde_json::from_value::<YoloDetectRequest>(req["request"].clone()) {
            Ok(dreq) => {
                let resp = rt.handle_detect(dreq);
                json!({
                    "ok": resp.ok,
                    "response": resp,
                })
            }
            Err(e) => json!({
                "ok": false,
                "error": format!("invalid_detect_request:{e}"),
            }),
        },
        _ => json!({
            "ok": false,
            "error": format!("unknown_yolo_ipc_kind:{kind}"),
        }),
    };
    let _ = write_frame(&mut stream, &reply);
}

fn main() {
    let args = Args::parse();
    let mut cfg = if let Some(p) = &args.config {
        let raw = fs::read_to_string(p).unwrap_or_else(|e| {
            eprintln!("yolo-runner: failed to read config {}: {e}", p.display());
            std::process::exit(1);
        });
        serde_json::from_str::<YoloRunnerConfig>(&raw).unwrap_or_else(|e| {
            eprintln!("yolo-runner: invalid config {}: {e}", p.display());
            std::process::exit(1);
        })
    } else {
        YoloRunnerConfig::default()
    };
    if let Some(s) = args.socket {
        cfg.socket = s;
    }
    if let Some(l) = args.log_dir {
        cfg.log_dir = l;
    }
    if let Some(b) = args.backend {
        cfg.backend = b;
    }
    if let Err(e) = cfg.validate() {
        eprintln!("yolo-runner: config error: {e}");
        std::process::exit(1);
    }

    if let Some(parent) = cfg.socket.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let _ = fs::remove_file(&cfg.socket);
    let listener = UnixListener::bind(&cfg.socket).unwrap_or_else(|e| {
        eprintln!("yolo-runner: bind {} failed: {e}", cfg.socket.display());
        std::process::exit(1);
    });
    let _ = listener.set_nonblocking(true);

    eprintln!(
        "yolo-runner listening on ipc={} backend={}",
        cfg.socket.display(),
        cfg.backend
    );

    let rt = YoloRuntime::new(cfg);
    // Periodic TRT idle VRAM unloader
    {
        let rt_idle = Arc::clone(&rt);
        let _ = thread::Builder::new()
            .name("yolo-trt-idle".into())
            .spawn(move || loop {
                thread::sleep(Duration::from_secs(5));
                if let Ok(mut trt) = rt_idle.trt.try_lock() {
                    trt.maybe_unload_if_idle();
                    let loaded = trt.is_loaded();
                    if let Ok(mut st) = rt_idle.status.write() {
                        st.engine_loaded = loaded;
                    }
                }
            });
    }

    loop {
        match listener.accept() {
            Ok((stream, _)) => {
                let _ = stream.set_nonblocking(false);
                let rt_c = Arc::clone(&rt);
                let _ = thread::Builder::new()
                    .name("yolo-ipc-req".into())
                    .spawn(move || handle_client(stream, rt_c));
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(10));
            }
            Err(_) => {
                thread::sleep(Duration::from_millis(25));
            }
        }
    }
}

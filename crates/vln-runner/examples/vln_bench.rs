//! End-to-end `vln-runner` WebSocket + HTTP performance benchmark client.
//!
//! Spawns a real `vln-runner` server (or connects to `--url`) and streams realistic
//! 448x256 JPEG frames over `WS /v1/vln/stream` binary framing, measuring:
//! - Model load time & process RSS / VRAM
//! - Cold step 0 vs steady-state ViT ms, LLM ms, server_infer_ms, net_rtt_ms, e2e ms
//! - P50 / P95 / P99 latencies, sustained FPS, and VitTubeletCache hit rate
//! - Decoded SE(2) waypoints, pointing coordinates, and stop detection.

use clap::Parser;
use edge_core::vln::{
    encode_vln_binary_frame, VlnServiceStatus, VlnSessionCreateRequest, VlnSessionCreateResponse,
    VlnStepMeta, VlnStepResponse,
};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};
use vln_runner::{
    diagnostics::InferLogger,
    engine::{mock::MockVlnEngine, VlnEngine},
    server::{build_router, VlnServerState},
    session_mgr::SessionManager,
};

#[derive(Parser, Debug)]
struct Args {
    /// Backend: `apxinf_cuda` or `mock`.
    #[arg(long, default_value = "apxinf_cuda")]
    backend: String,
    /// Path to LightNav-0.5 model directory.
    #[arg(long, default_value = "/home/kyoka/models/LightNav-0.5")]
    model_dir: PathBuf,
    /// Quantization mode: `bf16` or `w8a8`.
    #[arg(long, default_value = "bf16")]
    quant: String,
    /// Optional real JPEG image path; if omitted, uses a synthetic 448x256 RGB0 corridor scene.
    #[arg(long)]
    image: Option<PathBuf>,
    /// Number of warmup steps before measuring.
    #[arg(long, default_value_t = 3)]
    warmup: usize,
    /// Number of measured steps over WebSocket binary stream.
    #[arg(long, default_value_t = 20)]
    steps: usize,
    /// Navigation instruction.
    #[arg(long, default_value = "Walk forward down the hallway and stop near the door.")]
    instruction: String,
}

/// Generate a varied synthetic 448x256 corridor-like RGB0 frame so every step has distinct
/// visual content (testing real ViT encoding + SlowFast tubelet caching).
fn make_synthetic_frame(step: usize, width: u16, height: u16) -> Vec<u8> {
    let w = width as usize;
    let h = height as usize;
    let mut out = Vec::with_capacity(8 + w * h * 3);
    out.extend_from_slice(b"RGB0");
    out.extend_from_slice(&width.to_be_bytes());
    out.extend_from_slice(&height.to_be_bytes());
    let shift = (step * 7) % 64;
    for y in 0..h {
        for x in 0..w {
            let floor = y > h / 2;
            let wall_l = x < w / 4;
            let wall_r = x > (3 * w) / 4;
            let (r, g, b) = if floor {
                let d = ((y - h / 2) * 255 / (h / 2)) as u8;
                (100u8.saturating_add(d / 3), 95u8.saturating_add(d / 3), 90u8.saturating_add(d / 4))
            } else if wall_l || wall_r {
                (((x + shift) % 180) as u8, 170, 185)
            } else {
                // Distant hallway & door frame
                let door = x > (w * 3 / 8) && x < (w * 5 / 8) && y > h / 6;
                if door {
                    (120, 80, 50)
                } else {
                    (200, 205, 210)
                }
            };
            out.push(r);
            out.push(g);
            out.push(b);
        }
    }
    out
}

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

#[tokio::main]
async fn main() {
    let args = Args::parse();
    if std::env::var_os("APXINF_CUDA_ALLOC_CACHE").is_none() {
        unsafe {
            std::env::set_var("APXINF_CUDA_ALLOC_CACHE", "1");
        }
    }

    let t_load = Instant::now();
    let engine: Arc<dyn VlnEngine> = match args.backend.as_str() {
        "mock" => Arc::new(MockVlnEngine::new(0)),
        "apxinf_cuda" => {
            #[cfg(feature = "apxinf-cuda")]
            {
                let eng = vln_runner::engine::apxinf_lightnav::ApxinfLightNavEngine::load(
                    &args.model_dir,
                    "vlnce",
                    &args.quant,
                    0,
                    4096,
                    32,
                    96,
                )
                .expect("load ApxinfLightNavEngine");
                Arc::new(eng)
            }
            #[cfg(not(feature = "apxinf-cuda"))]
            {
                panic!("rebuild with --features apxinf-cuda");
            }
        }
        other => panic!("unknown backend {other}"),
    };
    let load_s = t_load.elapsed().as_secs_f64();

    let sessions = Arc::new(SessionManager::new(
        engine,
        2,
        120,
        "http://127.0.0.1:0".into(),
        "ws".into(),
    ));
    let state = Arc::new(VlnServerState {
        sessions: Arc::clone(&sessions),
        logger: Arc::new(InferLogger::disabled()),
        auth_token: None,
        max_image_bytes: 524_288,
        step_watchdog: Duration::from_secs(120),
    });

    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let app = build_router(Arc::clone(&state));
    let server_task = tokio::spawn(async move {
        let _ = axum::serve(listener, app).await;
    });

    let health: VlnServiceStatus = sessions.service_status();
    println!(
        "=== VLN-RUNNER BENCHMARK ===\nbackend={} model={} quant={} load_s={:.2} power_mode={:?} vram_rss_mb={:?}",
        health.backend, health.model_id, health.quant_mode, load_s, health.power_mode, health.vram_used_mb
    );
    if let Some(w) = &health.power_mode_warning {
        println!("WARNING: {w}");
    }

    let created: VlnSessionCreateResponse = sessions.create_session(VlnSessionCreateRequest {
        request_id: "bench-req".into(),
        session_id: "bench-sess".into(),
        generation: 1,
        instruction: args.instruction.clone(),
        idle_ttl_s: 120,
        camera_id: "front".into(),
        embodiment: None,
    });
    assert!(created.ok, "create session failed: {:?}", created.error);

    let real_img = args.image.as_ref().map(|p| std::fs::read(p).expect("read image"));
    let total_steps = args.warmup + args.steps;
    let url = format!("ws://{addr}/v1/vln/stream");

    let results = tokio::task::spawn_blocking(move || {
        let (mut ws, _) = tungstenite::connect(url).expect("connect ws");
        let epoch = Instant::now();
        let mut records = Vec::with_capacity(total_steps);

        for idx in 0..total_steps {
            let payload = match &real_img {
                Some(bytes) => bytes.clone(),
                None => make_synthetic_frame(idx, 448, 256),
            };
            let frame_mono = epoch.elapsed().as_millis() as u64;
            let send_mono = epoch.elapsed().as_millis() as u64;
            let meta = VlnStepMeta {
                session_id: "bench-sess".into(),
                generation: 1,
                step_index: (idx + 1) as u64,
                client_frame_mono_ms: frame_mono,
                client_send_mono_ms: send_mono,
                odom_pose: None,
                image_width: 448,
                image_height: 256,
            };
            let bin = encode_vln_binary_frame(&meta, &payload).expect("encode binary frame");
            let t0 = Instant::now();
            ws.send(tungstenite::Message::Binary(bin.into()))
                .expect("ws send");
            let txt = ws.read().expect("ws read").into_text().expect("ws text");
            let e2e_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let resp: VlnStepResponse = serde_json::from_str(&txt).expect("parse VlnStepResponse");
            assert!(resp.ok, "step {} failed: {:?} {:?}", idx + 1, resp.error_code, resp.error);
            let net_rtt_ms = (e2e_ms - resp.server_infer_ms).max(0.0);
            records.push((e2e_ms, net_rtt_ms, resp));
        }
        let _ = ws.close(None);
        records
    })
    .await
    .unwrap();

    for (i, (e2e, rtt, r)) in results.iter().enumerate() {
        let wp0 = r.waypoints_local.first().copied().unwrap_or_default();
        let wp9 = r.waypoints_local.last().copied().unwrap_or_default();
        let tag = if i < args.warmup { "WARM" } else { "MEAS" };
        println!(
            "[{tag} #{:02}] e2e={:6.1}ms srv={:6.1}ms vit={:5.1}ms llm={:6.1}ms rtt={:4.2}ms | tok={:4}+{:2} | cache={:2}h/{:2}m | stop={} wp0=({:+.3},{:+.3},{:+.2}) wp9=({:+.3},{:+.3},{:+.2}) raw={}",
            i + 1,
            e2e,
            r.server_infer_ms,
            r.vit_ms,
            r.llm_ms,
            rtt,
            r.prompt_tokens,
            r.generated_tokens,
            r.cache_hit_frames,
            r.cache_miss_frames,
            r.should_stop,
            wp0.x_m,
            wp0.y_m,
            wp0.yaw_rad,
            wp9.x_m,
            wp9.y_m,
            wp9.yaw_rad,
            r.raw_tokens.as_deref().unwrap_or("")
        );
    }

    let meas = &results[args.warmup..];
    let mut e2e_v: Vec<f64> = meas.iter().map(|x| x.0).collect();
    let mut srv_v: Vec<f64> = meas.iter().map(|x| x.2.server_infer_ms).collect();
    let mut vit_v: Vec<f64> = meas.iter().map(|x| x.2.vit_ms).collect();
    let mut llm_v: Vec<f64> = meas.iter().map(|x| x.2.llm_ms).collect();
    let mut rtt_v: Vec<f64> = meas.iter().map(|x| x.1).collect();
    e2e_v.sort_by(|a, b| a.total_cmp(b));
    srv_v.sort_by(|a, b| a.total_cmp(b));
    vit_v.sort_by(|a, b| a.total_cmp(b));
    llm_v.sort_by(|a, b| a.total_cmp(b));
    rtt_v.sort_by(|a, b| a.total_cmp(b));

    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let total_hits: u32 = meas.iter().map(|x| x.2.cache_hit_frames).sum();
    let total_miss: u32 = meas.iter().map(|x| x.2.cache_miss_frames).sum();
    let hit_rate = if total_hits + total_miss > 0 {
        100.0 * total_hits as f64 / (total_hits + total_miss) as f64
    } else {
        0.0
    };
    let final_status = sessions.service_status();
    let mean_e2e = mean(&e2e_v);

    println!("\n=== SUMMARY ({} measured steps, quant={}) ===", meas.len(), final_status.quant_mode);
    println!(
        "e2e_ms    : mean={:.2}  p50={:.2}  p95={:.2}  p99={:.2}  | sustained_fps={:.2}",
        mean_e2e,
        percentile(&e2e_v, 0.50),
        percentile(&e2e_v, 0.95),
        percentile(&e2e_v, 0.99),
        1000.0 / mean_e2e.max(1e-6)
    );
    println!(
        "server_ms : mean={:.2}  p50={:.2}  p95={:.2}",
        mean(&srv_v),
        percentile(&srv_v, 0.50),
        percentile(&srv_v, 0.95)
    );
    println!(
        "vit_ms    : mean={:.2}  p50={:.2}  p95={:.2}",
        mean(&vit_v),
        percentile(&vit_v, 0.50),
        percentile(&vit_v, 0.95)
    );
    println!(
        "llm_ms    : mean={:.2}  p50={:.2}  p95={:.2}",
        mean(&llm_v),
        percentile(&llm_v, 0.50),
        percentile(&llm_v, 0.95)
    );
    println!(
        "net_rtt_ms: mean={:.2}  p50={:.2}  p95={:.2}",
        mean(&rtt_v),
        percentile(&rtt_v, 0.50),
        percentile(&rtt_v, 0.95)
    );
    println!(
        "vit_cache : hits={} misses={} hit_rate={:.1}% | final_vram_rss_mb={:?}",
        total_hits, total_miss, hit_rate, final_status.vram_used_mb
    );

    sessions.delete_session("bench-sess");
    server_task.abort();
}

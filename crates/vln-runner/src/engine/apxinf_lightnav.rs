//! Pure Rust + CUDA `LightNav-0.5` inference engine backed by `APXinf`.
//!
//! Architecture:
//! - Single dedicated CUDA worker thread owns the `LightNavModel`, `LightNavRunState`,
//!   and per-session GPU `VitTubeletCache` (raw unpooled + pooled GPU BF16 tensors).
//! - Latest-frame-wins bounded slot per session (`drop_oldest`): network threads never
//!   pile up stale frames; if a newer frame arrives for the same session while one is
//!   queued waiting for the GPU, the older waiting frame is dropped and returned an
//!   explicit `dropped_newer_frame` error immediately.
//! - Pure-Rust JPEG decode (`zune-jpeg`) + bicubic resize + `[-1, 1]` normalization +
//!   `temporal_patch_size=2, patch_size=16, merge_size=2` patchification matching
//!   `vllm_lightnav/vision.py` bit-for-bit.
//! - Allowlist-masked greedy decoding (`action_token_ids` + EOS) + RVQ SE(2) waypoint
//!   decoding matching `vllm_lightnav/sampling.py` & `actions.py`.

use crate::engine::{EngineInfo, VlnEngine};
use crate::slowfast::{
    native_frame_size, pooled_tubelet_grid, render_expanded_prompt, segment_timestamps,
    slowfast_segments, LightNavTaskConfig, LruTubeletCache, TubeletKey,
};
use crate::waypoint::RvqActionBundle;
use apxinf_core::Tensor;
use apxinf_model::lightnav::{LightNavModel, LightNavQuantMode, LightNavRunState};
use apxinf_tokenizer::Tokenizer;
use edge_core::vln::{VlnEmbodimentSpec, VlnStepMeta, VlnStepResponse};
use std::collections::{HashMap, VecDeque};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Instant;

/// Normalized RGB frame stored in session history (`[3, h, w]` f32 in `[-1, 1]`).
struct StoredFrame {
    height: usize,
    width: usize,
    chw_f32: Vec<f32>,
}

struct SessionGpuState {
    instruction: String,
    embodiment: VlnEmbodimentSpec,
    /// Absolute frame index -> preprocessed CHW f32 frame (bounded retention).
    frames: HashMap<usize, StoredFrame>,
    frame_order: VecDeque<usize>,
    next_abs_idx: usize,
    /// Per-tubelet raw ViT output `[mh*mw, hidden]` on GPU BF16.
    raw_cache: LruTubeletCache<TubeletKey, Tensor>,
    /// Per-(tubelet, pool_spatial) pooled GPU BF16 `[ph*pw, hidden]`.
    pooled_cache: LruTubeletCache<(TubeletKey, usize), Tensor>,
}

impl SessionGpuState {
    fn new(
        instruction: String,
        embodiment: VlnEmbodimentSpec,
        vit_cache_entries: usize,
    ) -> Self {
        Self {
            instruction,
            embodiment,
            frames: HashMap::new(),
            frame_order: VecDeque::new(),
            next_abs_idx: 0,
            raw_cache: LruTubeletCache::new(vit_cache_entries),
            pooled_cache: LruTubeletCache::new(vit_cache_entries * 2),
        }
    }

    fn push_frame(&mut self, frame: StoredFrame) -> usize {
        let abs = self.next_abs_idx;
        self.next_abs_idx += 1;
        self.frames.insert(abs, frame);
        self.frame_order.push_back(abs);
        // Keep anchor frames (0, 1) forever + last 256 frames (bounds host RAM to ~90MB/session).
        const MAX_KEEP: usize = 256;
        while self.frame_order.len() > MAX_KEEP {
            if let Some(oldest) = self.frame_order.pop_front() {
                if oldest >= 2 {
                    self.frames.remove(&oldest);
                }
            }
        }
        abs
    }
}

enum WorkerMsg {
    CreateSession {
        session_id: String,
        instruction: String,
        embodiment: Option<VlnEmbodimentSpec>,
        reply: mpsc::SyncSender<Result<(), String>>,
    },
    DropSession {
        session_id: String,
        reply: mpsc::SyncSender<Result<(), String>>,
    },
    Shutdown,
}

struct PendingStep {
    meta: VlnStepMeta,
    image_bytes: Vec<u8>,
    reply: mpsc::SyncSender<VlnStepResponse>,
}

/// Shared latest-frame-wins queue + control command queue for the dedicated CUDA worker.
struct WorkerQueue {
    ctrl: VecDeque<WorkerMsg>,
    /// At most one waiting inference step per session (`drop_oldest` semantics).
    pending_steps: HashMap<String, PendingStep>,
    step_order: VecDeque<String>,
    shutdown: bool,
}

pub struct ApxinfLightNavEngine {
    info: EngineInfo,
    queue: Arc<(Mutex<WorkerQueue>, Condvar)>,
    dropped_frames: Arc<AtomicU64>,
    worker: Option<JoinHandle<()>>,
}

impl ApxinfLightNavEngine {
    pub fn load(
        model_dir: &Path,
        task_name: &str,
        quant_mode: &str,
        device_id: usize,
        max_seq_len: usize,
        max_new_tokens: usize,
        vit_cache_entries: usize,
    ) -> Result<Self, String> {
        let quant = LightNavQuantMode::parse(quant_mode).map_err(|e| format!("{e}"))?;
        let task_cfg = LightNavTaskConfig::from_eval_config(model_dir, task_name)?;
        let bundle_dir = model_dir.join(&task_cfg.action_bundle_rel);
        let rvq = RvqActionBundle::load(&bundle_dir)?;
        let tokenizer = Tokenizer::from_file(model_dir.join("tokenizer.json"))
            .map_err(|e| format!("load tokenizer.json: {e}"))?;
        let eos_token_id = tokenizer.eos_token_id().unwrap_or(248044);
        let allowed_token_ids = build_action_token_allowlist(&tokenizer, eos_token_id)?;

        let model_id = model_dir
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("LightNav-0.5")
            .to_string();

        let queue = Arc::new((
            Mutex::new(WorkerQueue {
                ctrl: VecDeque::new(),
                pending_steps: HashMap::new(),
                step_order: VecDeque::new(),
                shutdown: false,
            }),
            Condvar::new(),
        ));
        let dropped_frames = Arc::new(AtomicU64::new(0));

        // Load CUDA model inside the dedicated worker thread so the CUDA context and
        // stream-local buffers live on one OS thread for the entire process lifetime.
        let (init_tx, init_rx) = mpsc::sync_channel::<Result<(), String>>(1);
        let q_clone = Arc::clone(&queue);
        let model_dir_buf = model_dir.to_path_buf();
        let worker = thread::Builder::new()
            .name("vln-apxinf-cuda".into())
            .spawn(move || {
                let loaded = (|| -> Result<(LightNavModel, LightNavRunState), String> {
                    let model = LightNavModel::load(&model_dir_buf, device_id, quant)
                        .map_err(|e| format!("LightNavModel::load: {e}"))?;
                    let state = model
                        .new_run_state(max_seq_len)
                        .map_err(|e| format!("LightNavModel::new_run_state: {e}"))?;
                    Ok((model, state))
                })();
                let (model, mut run_state) = match loaded {
                    Ok(pair) => {
                        let _ = init_tx.send(Ok(()));
                        pair
                    }
                    Err(e) => {
                        let _ = init_tx.send(Err(e));
                        return;
                    }
                };

                let mut sessions: HashMap<String, SessionGpuState> = HashMap::new();
                let (lock, cvar) = &*q_clone;

                loop {
                    enum Work {
                        Ctrl(WorkerMsg),
                        Step(PendingStep),
                        Exit,
                    }
                    let work = {
                        let mut q = lock.lock().unwrap();
                        while q.ctrl.is_empty() && q.step_order.is_empty() && !q.shutdown {
                            q = cvar.wait(q).unwrap();
                        }
                        if let Some(msg) = q.ctrl.pop_front() {
                            Work::Ctrl(msg)
                        } else if let Some(sid) = q.step_order.pop_front() {
                            if let Some(step) = q.pending_steps.remove(&sid) {
                                Work::Step(step)
                            } else {
                                continue;
                            }
                        } else if q.shutdown {
                            Work::Exit
                        } else {
                            continue;
                        }
                    };

                    match work {
                        Work::Exit => break,
                        Work::Ctrl(WorkerMsg::Shutdown) => break,
                        Work::Ctrl(WorkerMsg::CreateSession {
                            session_id,
                            instruction,
                            embodiment,
                            reply,
                        }) => {
                            let emb = embodiment.unwrap_or_else(|| task_cfg.embodiment.clone());
                            sessions.insert(
                                session_id,
                                SessionGpuState::new(instruction, emb, vit_cache_entries),
                            );
                            let _ = reply.send(Ok(()));
                        }
                        Work::Ctrl(WorkerMsg::DropSession { session_id, reply }) => {
                            sessions.remove(&session_id);
                            let _ = reply.send(Ok(()));
                        }
                        Work::Step(step) => {
                            let resp = run_one_step(
                                &model,
                                &mut run_state,
                                &tokenizer,
                                &task_cfg,
                                &rvq,
                                &allowed_token_ids,
                                eos_token_id,
                                max_new_tokens,
                                &mut sessions,
                                &step.meta,
                                &step.image_bytes,
                            );
                            let _ = step.reply.send(resp);
                        }
                    }
                }
            })
            .map_err(|e| format!("spawn vln CUDA worker: {e}"))?;

        init_rx
            .recv()
            .map_err(|_| "CUDA worker exited during load".to_string())??;

        Ok(Self {
            info: EngineInfo {
                backend: "apxinf_cuda".into(),
                model_id,
                quant_mode: quant.as_str().into(),
                model_loaded: true,
            },
            queue,
            dropped_frames,
            worker: Some(worker),
        })
    }
}

impl Drop for ApxinfLightNavEngine {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.queue;
        {
            let mut q = lock.lock().unwrap();
            q.shutdown = true;
            q.ctrl.push_back(WorkerMsg::Shutdown);
        }
        cvar.notify_all();
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

impl VlnEngine for ApxinfLightNavEngine {
    fn info(&self) -> EngineInfo {
        self.info.clone()
    }

    fn create_session(
        &self,
        session_id: &str,
        _generation: u64,
        instruction: &str,
        embodiment: Option<&VlnEmbodimentSpec>,
    ) -> Result<(), String> {
        let (tx, rx) = mpsc::sync_channel(1);
        let (lock, cvar) = &*self.queue;
        {
            let mut q = lock.lock().unwrap();
            q.ctrl.push_back(WorkerMsg::CreateSession {
                session_id: session_id.to_string(),
                instruction: instruction.to_string(),
                embodiment: embodiment.cloned(),
                reply: tx,
            });
        }
        cvar.notify_one();
        rx.recv()
            .map_err(|_| "CUDA worker channel closed".to_string())?
    }

    fn drop_session(&self, session_id: &str) -> Result<(), String> {
        let (tx, rx) = mpsc::sync_channel(1);
        let (lock, cvar) = &*self.queue;
        {
            let mut q = lock.lock().unwrap();
            if let Some(old) = q.pending_steps.remove(session_id) {
                let _ = old.reply.send(VlnStepResponse::error_from_meta(
                    &old.meta,
                    "session_dropped",
                    "session was deleted before queued frame executed",
                ));
            }
            q.ctrl.push_back(WorkerMsg::DropSession {
                session_id: session_id.to_string(),
                reply: tx,
            });
        }
        cvar.notify_one();
        rx.recv()
            .map_err(|_| "CUDA worker channel closed".to_string())?
    }

    fn infer_step(&self, meta: &VlnStepMeta, image_bytes: &[u8]) -> VlnStepResponse {
        let (tx, rx) = mpsc::sync_channel(1);
        let (lock, cvar) = &*self.queue;
        {
            let mut q = lock.lock().unwrap();
            let sid = meta.session_id.clone();
            if let Some(old) = q.pending_steps.insert(
                sid.clone(),
                PendingStep {
                    meta: meta.clone(),
                    image_bytes: image_bytes.to_vec(),
                    reply: tx,
                },
            ) {
                // drop_oldest: supersede waiting frame so GPU always processes the newest frame.
                self.dropped_frames.fetch_add(1, Ordering::Relaxed);
                let _ = old.reply.send(VlnStepResponse::error_from_meta(
                    &old.meta,
                    "dropped_newer_frame",
                    "superseded by newer frame for same session",
                ));
            } else {
                q.step_order.push_back(sid);
            }
        }
        cvar.notify_one();
        rx.recv().unwrap_or_else(|_| {
            VlnStepResponse::error_from_meta(
                meta,
                "cuda_worker_disconnected",
                "CUDA worker stopped unexpectedly",
            )
        })
    }

    fn dropped_frames(&self) -> u64 {
        self.dropped_frames.load(Ordering::Relaxed)
    }
}

/// Build the exact LightNav-0.5 action + pointing token allowlist (+ EOS)
/// matching `vllm_lightnav/sampling.py::action_token_ids`.
fn build_action_token_allowlist(tokenizer: &Tokenizer, eos_token_id: u32) -> Result<Vec<u32>, String> {
    let mut ids = Vec::with_capacity(5000);
    let mut seen = std::collections::HashSet::with_capacity(5000);
    let mut push = |tid: u32| {
        if seen.insert(tid) {
            ids.push(tid);
        }
    };

    let probe = |fmt: &dyn Fn(usize) -> String, push_fn: &mut dyn FnMut(u32)| -> usize {
        let mut count = 0;
        for i in 0..65536 {
            let tok = fmt(i);
            let Some(tid) = tokenizer.token_to_id(&tok) else {
                break;
            };
            push_fn(tid);
            count += 1;
        }
        count
    };

    probe(&|i| format!("<traj_{i}>"), &mut push);
    probe(&|i| format!("<tpos_{i}>"), &mut push);
    let mut level = 0usize;
    loop {
        let lvl = level;
        let found = probe(&|code| format!("<act_l{lvl}_{code}>"), &mut push);
        if found == 0 {
            break;
        }
        level += 1;
    }
    if level == 0 {
        return Err("tokenizer has no <act_l*> tokens; is this a LightNav-0.5 checkpoint?".into());
    }
    probe(&|i| format!("<apos_{i}>"), &mut push);
    probe(&|i| format!("<opos_{i}>"), &mut push);
    for i in 0..1000 {
        if let Some(tid) = tokenizer.token_to_id(&format!("<pos_{i}>")) {
            push(tid);
        }
    }
    for tok in [
        "<apos>", "<opos>", "<rotl>", "<rotr>", "<stop>", "<pstop>", "<pwait>", "<novis>",
    ] {
        if let Some(tid) = tokenizer.token_to_id(tok) {
            push(tid);
        }
    }
    push(eos_token_id);
    Ok(ids)
}

/// Decode JPEG (or raw RGB if prefixed with `RGB0` magic in benchmarks) -> `(height, width, rgb_u8)`.
fn decode_image_rgb(bytes: &[u8]) -> Result<(usize, usize, Vec<u8>), String> {
    // Allow synthetic raw RGB frames (`b"RGB0" + u16 BE w + u16 BE h + raw rgb`) in offline bench tools.
    if bytes.len() >= 8 && &bytes[0..4] == b"RGB0" {
        let w = u16::from_be_bytes([bytes[4], bytes[5]]) as usize;
        let h = u16::from_be_bytes([bytes[6], bytes[7]]) as usize;
        if w > 0 && h > 0 && bytes.len() == 8 + w * h * 3 {
            return Ok((h, w, bytes[8..].to_vec()));
        }
    }
    let mut dec = zune_jpeg::JpegDecoder::new(bytes);
    let rgb = dec
        .decode()
        .map_err(|e| format!("jpeg decode failed: {e:?}"))?;
    let info = dec.info().ok_or("jpeg decoder missing image info")?;
    let w = info.width as usize;
    let h = info.height as usize;
    if rgb.len() == w * h * 3 {
        Ok((h, w, rgb))
    } else if rgb.len() == w * h {
        // Grayscale -> RGB
        let mut out = Vec::with_capacity(w * h * 3);
        for g in rgb {
            out.extend_from_slice(&[g, g, g]);
        }
        Ok((h, w, out))
    } else {
        Err(format!(
            "unexpected decoded jpeg buffer size {} for {}x{}",
            rgb.len(),
            w,
            h
        ))
    }
}

/// Keys-cubic filter kernel (a = -0.5, matching PyTorch bicubic interpolation).
#[inline]
fn cubic_weight(x: f32) -> f32 {
    let ax = x.abs();
    if ax < 1.0 {
        (1.5 * ax - 2.5) * ax * ax + 1.0
    } else if ax < 2.0 {
        ((-0.5 * ax + 2.5) * ax - 4.0) * ax + 2.0
    } else {
        0.0
    }
}

/// Separable antialias bicubic resize from `(src_h, src_w)` RGB u8 to `(dst_h, dst_w)` CHW f32 in `[-1, 1]`.
fn preprocess_frame_chw(
    src_h: usize,
    src_w: usize,
    rgb: &[u8],
    max_pixels_per_frame: usize,
) -> Result<StoredFrame, String> {
    let (dst_h, dst_w) = native_frame_size(src_h, src_w, max_pixels_per_frame)?;
    if src_h == dst_h && src_w == dst_w {
        let mut chw = vec![0.0f32; 3 * dst_h * dst_w];
        let plane = dst_h * dst_w;
        for i in 0..plane {
            chw[i] = (rgb[i * 3] as f32 / 255.0) * 2.0 - 1.0;
            chw[plane + i] = (rgb[i * 3 + 1] as f32 / 255.0) * 2.0 - 1.0;
            chw[2 * plane + i] = (rgb[i * 3 + 2] as f32 / 255.0) * 2.0 - 1.0;
        }
        return Ok(StoredFrame {
            height: dst_h,
            width: dst_w,
            chw_f32: chw,
        });
    }

    // Horizontal pass: [src_h, dst_w, 3]
    let scale_x = (src_w as f32) / (dst_w as f32);
    let support_x = if scale_x > 1.0 { 2.0 * scale_x } else { 2.0 };
    let inv_scale_x = if scale_x > 1.0 { 1.0 / scale_x } else { 1.0 };

    let mut x_taps: Vec<(usize, Vec<(usize, f32)>)> = Vec::with_capacity(dst_w);
    for dx in 0..dst_w {
        let center = (dx as f32 + 0.5) * scale_x - 0.5;
        let left = (center - support_x).floor() as isize;
        let right = (center + support_x).ceil() as isize;
        let mut weights = Vec::with_capacity((right - left + 1).max(1) as usize);
        let mut sum = 0.0f32;
        for sx in left..=right {
            let w = cubic_weight((sx as f32 - center) * inv_scale_x);
            if w != 0.0 {
                let idx = sx.clamp(0, (src_w - 1) as isize) as usize;
                weights.push((idx, w));
                sum += w;
            }
        }
        if sum != 0.0 {
            for (_, w) in &mut weights {
                *w /= sum;
            }
        }
        x_taps.push((dx, weights));
    }

    let mut tmp = vec![0.0f32; src_h * dst_w * 3];
    for y in 0..src_h {
        let row_src = &rgb[y * src_w * 3..(y + 1) * src_w * 3];
        let row_dst = &mut tmp[y * dst_w * 3..(y + 1) * dst_w * 3];
        for (dx, taps) in &x_taps {
            let (mut r, mut g, mut b) = (0.0f32, 0.0f32, 0.0f32);
            for &(sx, w) in taps {
                r += row_src[sx * 3] as f32 * w;
                g += row_src[sx * 3 + 1] as f32 * w;
                b += row_src[sx * 3 + 2] as f32 * w;
            }
            row_dst[dx * 3] = r;
            row_dst[dx * 3 + 1] = g;
            row_dst[dx * 3 + 2] = b;
        }
    }

    // Vertical pass: [3, dst_h, dst_w] in [-1, 1]
    let scale_y = (src_h as f32) / (dst_h as f32);
    let support_y = if scale_y > 1.0 { 2.0 * scale_y } else { 2.0 };
    let inv_scale_y = if scale_y > 1.0 { 1.0 / scale_y } else { 1.0 };

    let plane = dst_h * dst_w;
    let mut chw = vec![0.0f32; 3 * plane];
    for dy in 0..dst_h {
        let center = (dy as f32 + 0.5) * scale_y - 0.5;
        let top = (center - support_y).floor() as isize;
        let bot = (center + support_y).ceil() as isize;
        let mut taps = Vec::with_capacity((bot - top + 1).max(1) as usize);
        let mut sum = 0.0f32;
        for sy in top..=bot {
            let w = cubic_weight((sy as f32 - center) * inv_scale_y);
            if w != 0.0 {
                let idx = sy.clamp(0, (src_h - 1) as isize) as usize;
                taps.push((idx, w));
                sum += w;
            }
        }
        if sum != 0.0 {
            for (_, w) in &mut taps {
                *w /= sum;
            }
        }
        for dx in 0..dst_w {
            let (mut r, mut g, mut b) = (0.0f32, 0.0f32, 0.0f32);
            for &(sy, w) in &taps {
                let off = (sy * dst_w + dx) * 3;
                r += tmp[off] * w;
                g += tmp[off + 1] * w;
                b += tmp[off + 2] * w;
            }
            let out_idx = dy * dst_w + dx;
            chw[out_idx] = (r / 255.0) * 2.0 - 1.0;
            chw[plane + out_idx] = (g / 255.0) * 2.0 - 1.0;
            chw[2 * plane + out_idx] = (b / 255.0) * 2.0 - 1.0;
        }
    }

    Ok(StoredFrame {
        height: dst_h,
        width: dst_w,
        chw_f32: chw,
    })
}

/// Patchify one 2-frame tubelet `(f0, f1)` into merge-block-major BF16 rows
/// `[h_p * w_p, 3 * 2 * 16 * 16]`, matching `vllm_lightnav/vision.py::patchify` bit-for-bit.
fn patchify_tubelet_bf16(
    f0: &StoredFrame,
    f1: &StoredFrame,
    patch_size: usize,
    merge_size: usize,
    out: &mut Vec<half::bf16>,
) -> Result<(usize, usize), String> {
    if f0.height != f1.height || f0.width != f1.width {
        return Err(format!(
            "tubelet frame size mismatch: {}x{} vs {}x{}",
            f0.height, f0.width, f1.height, f1.width
        ));
    }
    let h = f0.height;
    let w = f0.width;
    let h_p = h / patch_size;
    let w_p = w / patch_size;
    let mh = h_p / merge_size;
    let mw = w_p / merge_size;
    let plane = h * w;
    let frames = [&f0.chw_f32, &f1.chw_f32];

    // Order: (mh_idx, mw_idx, ih, iw, c, tp, py, px)
    for mb_h in 0..mh {
        for mb_w in 0..mw {
            for ih in 0..merge_size {
                for iw in 0..merge_size {
                    let y0 = (mb_h * merge_size + ih) * patch_size;
                    let x0 = (mb_w * merge_size + iw) * patch_size;
                    for c in 0..3 {
                        let c_off = c * plane;
                        for tp in 0..2 {
                            let src = frames[tp];
                            for py in 0..patch_size {
                                let row_off = c_off + (y0 + py) * w + x0;
                                for px in 0..patch_size {
                                    out.push(half::bf16::from_f32(src[row_off + px]));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    Ok((h_p, w_p))
}

#[allow(clippy::too_many_arguments)]
fn run_one_step(
    model: &LightNavModel,
    run_state: &mut LightNavRunState,
    tokenizer: &Tokenizer,
    task_cfg: &LightNavTaskConfig,
    rvq: &RvqActionBundle,
    allowed_token_ids: &[u32],
    eos_token_id: u32,
    max_new_tokens: usize,
    sessions: &mut HashMap<String, SessionGpuState>,
    meta: &VlnStepMeta,
    image_bytes: &[u8],
) -> VlnStepResponse {
    let debug_timing = std::env::var_os("VLN_DEBUG_TIMING").is_some();
    let t_total = Instant::now();
    let vc = &model.config().vision;
    let patch_size = vc.patch_size;
    let merge_size = vc.spatial_merge_size;
    let patch_vec = vc.in_channels * vc.temporal_patch_size * patch_size * patch_size;

    let (src_h, src_w, rgb) = match decode_image_rgb(image_bytes) {
        Ok(v) => v,
        Err(e) => return VlnStepResponse::error_from_meta(meta, "invalid_image", e),
    };
    let stored = match preprocess_frame_chw(src_h, src_w, &rgb, task_cfg.max_pixels_per_frame) {
        Ok(f) => f,
        Err(e) => return VlnStepResponse::error_from_meta(meta, "image_preprocess_failed", e),
    };

    let Some(sess) = sessions.get_mut(&meta.session_id) else {
        return VlnStepResponse::error_from_meta(
            meta,
            "session_not_found",
            "GPU worker missing session",
        );
    };

    let current_abs = sess.push_frame(stored);
    let n_available = sess.next_abs_idx;
    let segments = match slowfast_segments(current_abs, n_available, &task_cfg.slowfast_tiers) {
        Ok(s) => s,
        Err(e) => return VlnStepResponse::error_from_meta(meta, "slowfast_error", e),
    };

    // Phase 1: Collect tubelet descriptors, check GPU VitTubeletCache, batch misses.
    struct UnitPlan {
        key: TubeletKey,
        pool_spatial: usize,
        mh: usize,
        mw: usize,
    }
    let mut unit_plans: Vec<UnitPlan> = Vec::new();
    let mut miss_keys: Vec<(TubeletKey, usize, usize)> = Vec::new();
    let mut miss_pixels: Vec<half::bf16> = Vec::new();
    let mut miss_grids: Vec<[u32; 3]> = Vec::new();
    let mut miss_seen = std::collections::HashSet::new();
    let mut segment_prompt_specs: Vec<Vec<(f64, usize)>> = Vec::with_capacity(segments.len());
    let mut frame_grids: Vec<(u32, u32)> = Vec::new();
    let mut cache_hits = 0u32;
    let mut cache_misses = 0u32;

    let reference = if task_cfg.timestamp_relative {
        Some(current_abs)
    } else {
        None
    };

    for seg in &segments {
        let timestamps = segment_timestamps(
            &seg.frame_ids,
            task_cfg.video_fps,
            reference,
            vc.temporal_patch_size,
        );
        let mut seg_specs = Vec::with_capacity(timestamps.len());
        for (u, pair) in seg.frame_ids.chunks_exact(2).enumerate() {
            let f0_id = pair[0];
            let f1_id = pair[1];
            // Fallback to newest frame if an ancient frame was evicted beyond anchor/retention.
            let f0 = sess
                .frames
                .get(&f0_id)
                .or_else(|| sess.frames.get(&current_abs))
                .unwrap();
            let f1 = sess
                .frames
                .get(&f1_id)
                .or_else(|| sess.frames.get(&current_abs))
                .unwrap();
            let h_p = f0.height / patch_size;
            let w_p = f0.width / patch_size;
            let mh = h_p / merge_size;
            let mw = w_p / merge_size;
            let key: TubeletKey = (f0_id, f1_id, h_p, w_p);

            if sess.raw_cache.get(&key).is_some() {
                cache_hits += 1;
            } else {
                cache_misses += 1;
                if miss_seen.insert(key) {
                    if let Err(e) = patchify_tubelet_bf16(f0, f1, patch_size, merge_size, &mut miss_pixels) {
                        return VlnStepResponse::error_from_meta(meta, "patchify_failed", e);
                    }
                    miss_grids.push([1, h_p as u32, w_p as u32]);
                    miss_keys.push((key, mh, mw));
                }
            }

            let (ph, pw) = pooled_tubelet_grid(h_p, w_p, seg.pool_spatial, merge_size);
            seg_specs.push((timestamps[u], ph * pw));
            frame_grids.push((ph as u32, pw as u32));
            unit_plans.push(UnitPlan {
                key,
                pool_spatial: seg.pool_spatial,
                mh,
                mw,
            });
        }
        segment_prompt_specs.push(seg_specs);
    }

    // Phase 2: Run 24-layer ViT on ONLY the uncached miss tubelets.
    let t_vit = Instant::now();
    if !miss_keys.is_empty() {
        let total_patch_rows = miss_pixels.len() / patch_vec;
        let pix_tensor = match Tensor::from_bf16(vec![total_patch_rows, patch_vec], &miss_pixels) {
            Ok(t) => t,
            Err(e) => {
                return VlnStepResponse::error_from_meta(meta, "vit_tensor_failed", format!("{e}"))
            }
        };
        let miss_out = match model.encode_tubelets(&pix_tensor, &miss_grids) {
            Ok(t) => t,
            Err(e) => {
                return VlnStepResponse::error_from_meta(meta, "vit_forward_failed", format!("{e}"))
            }
        };
        let mut row_off = 0usize;
        for &(key, mh, mw) in &miss_keys {
            let rows = mh * mw;
            match model.slice_rows_owned(&miss_out, row_off, rows) {
                Ok(owned) => {
                    sess.raw_cache.put(key, owned);
                }
                Err(e) => {
                    return VlnStepResponse::error_from_meta(
                        meta,
                        "vit_cache_slice_failed",
                        format!("{e}"),
                    );
                }
            }
            row_off += rows;
        }
    }

    // Phase 3: Assemble pooled GPU video embeddings (using pooled_cache for 0ms steady-state hits).
    let mut assembled_parts: Vec<Tensor> = Vec::with_capacity(unit_plans.len());
    for u in &unit_plans {
        if u.pool_spatial <= 1 {
            let Some(t) = sess.raw_cache.get(&u.key) else {
                return VlnStepResponse::error_from_meta(meta, "vit_cache_missing", "raw cache miss");
            };
            assembled_parts.push(t.clone());
        } else {
            let pkey = (u.key, u.pool_spatial);
            if let Some(pt) = sess.pooled_cache.get(&pkey) {
                assembled_parts.push(pt.clone());
            } else {
                let raw = match sess.raw_cache.get(&u.key) {
                    Some(t) => t.clone(),
                    None => {
                        return VlnStepResponse::error_from_meta(
                            meta,
                            "vit_cache_missing",
                            "raw cache miss for pooling",
                        )
                    }
                };
                match model.pool_tubelet_bf16(&raw, u.mh, u.mw, u.pool_spatial) {
                    Ok(pt) => {
                        sess.pooled_cache.put(pkey, pt.clone());
                        assembled_parts.push(pt);
                    }
                    Err(e) => {
                        return VlnStepResponse::error_from_meta(
                            meta,
                            "vit_pool_failed",
                            format!("{e}"),
                        )
                    }
                }
            }
        }
    }
    let part_refs: Vec<&Tensor> = assembled_parts.iter().collect();
    let video_embeds = match model.concat_rows_device_bf16(&part_refs) {
        Ok(t) => t,
        Err(e) => {
            return VlnStepResponse::error_from_meta(meta, "vit_concat_failed", format!("{e}"))
        }
    };
    let _ = model.synchronize();
    let vit_ms = t_vit.elapsed().as_secs_f64() * 1000.0;
    if debug_timing {
        eprintln!(
            "[vln-timing] step={} decode+preproc={:.1}ms vit={:.1}ms (hits={} misses={})",
            meta.step_index,
            t_vit.duration_since(t_total).as_secs_f64() * 1000.0,
            vit_ms,
            cache_hits,
            cache_misses
        );
    }

    // Phase 4: Build expanded prompt text & tokenize once.
    let t_tok = Instant::now();
    let prompt_text = render_expanded_prompt(
        task_cfg,
        &sess.instruction,
        Some(&sess.embodiment),
        &segment_prompt_specs,
    );
    let token_ids = match tokenizer.encode(&prompt_text) {
        Ok(ids) => ids,
        Err(e) => {
            return VlnStepResponse::error_from_meta(meta, "tokenize_failed", format!("{e}"))
        }
    };
    if debug_timing {
        eprintln!(
            "[vln-timing] step={} tokenize={:.1}ms prompt_tokens={} video_rows={}",
            meta.step_index,
            t_tok.elapsed().as_secs_f64() * 1000.0,
            token_ids.len(),
            video_embeds.shape().dims()[0]
        );
    }

    // Phase 5: LLM prefill + allowlist-masked greedy decode.
    let gen = match model.prefill_and_generate(
        run_state,
        &token_ids,
        &video_embeds,
        &frame_grids,
        allowed_token_ids,
        eos_token_id,
        max_new_tokens,
    ) {
        Ok(g) => g,
        Err(e) => return VlnStepResponse::error_from_meta(meta, "llm_infer_failed", format!("{e}")),
    };
    if debug_timing {
        eprintln!(
            "[vln-timing] step={} llm_prefill={:.1}ms llm_decode={:.1}ms gen_tokens={} ids={:?}",
            meta.step_index,
            gen.prefill_ms,
            gen.decode_ms,
            gen.generated_token_ids.len(),
            gen.generated_token_ids
        );
    }

    // Decode special action/pointing tokens verbatim (skip_special_tokens = false!).
    let raw_text = match decode_tokens_keep_special(tokenizer, &gen.generated_token_ids) {
        Ok(s) => s,
        Err(e) => return VlnStepResponse::error_from_meta(meta, "detokenize_failed", e),
    };

    // Phase 6: RVQ decode -> 10 SE(2) waypoints + stop detection + physical validation.
    let pred = match rvq.decode_text(&raw_text, &sess.embodiment, task_cfg.posxy_axis_bins) {
        Ok(p) => p,
        Err(e) => {
            return VlnStepResponse::error_from_meta(
                meta,
                "waypoint_decode_failed",
                format!("{e} (raw='{raw_text}')"),
            )
        }
    };

    let server_infer_ms = t_total.elapsed().as_secs_f64() * 1000.0;
    VlnStepResponse {
        ok: true,
        session_id: meta.session_id.clone(),
        generation: meta.generation,
        step_index: meta.step_index,
        client_frame_mono_ms: meta.client_frame_mono_ms,
        client_send_mono_ms: meta.client_send_mono_ms,
        waypoints_local: pred.waypoints,
        should_stop: pred.should_stop,
        stop_confidence: pred.stop_confidence,
        raw_tokens: Some(pred.raw_text),
        apos_xy: pred.apos_xy,
        opos_xy: pred.opos_xy,
        vit_ms,
        llm_ms: gen.total_llm_ms,
        server_infer_ms,
        cache_hit_frames: cache_hits,
        cache_miss_frames: cache_misses,
        prompt_tokens: gen.prompt_tokens as u32,
        generated_tokens: gen.generated_token_ids.len() as u32,
        error_code: None,
        error: None,
    }
}

/// Reconstruct generated token string preserving special tokens like `<pos_43>`, `<act_l0_233>`.
fn decode_tokens_keep_special(tokenizer: &Tokenizer, ids: &[u32]) -> Result<String, String> {
    let mut out = String::new();
    for &id in ids {
        if let Some(piece) = tokenizer.id_to_token(id) {
            out.push_str(&piece);
        } else if let Ok(s) = tokenizer.decode(&[id]) {
            out.push_str(&s);
        }
    }
    Ok(out)
}

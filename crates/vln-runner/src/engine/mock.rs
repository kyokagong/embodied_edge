//! Deterministic Mock VLN engine for offline unit/integration regression testing,
//! SlowFast cache accounting checks, and latency/stop/fault injection.

use crate::engine::{EngineInfo, VlnEngine};
use crate::slowfast::{default_vlnce_tiers, slowfast_segments, LruTubeletCache, TubeletKey};
use edge_core::vln::{VlnEmbodimentSpec, VlnStepMeta, VlnStepResponse, VlnWaypointSE2};
use std::collections::HashMap;
use std::sync::Mutex;
use std::thread;
use std::time::{Duration, Instant};

struct MockSession {
    instruction: String,
    frame_count: usize,
    tubelet_cache: LruTubeletCache<TubeletKey, ()>,
}

pub struct MockVlnEngine {
    infer_delay: Duration,
    stop_after_steps: Option<usize>,
    sessions: Mutex<HashMap<String, MockSession>>,
}

impl MockVlnEngine {
    pub fn new(infer_delay_ms: u64) -> Self {
        Self {
            infer_delay: Duration::from_millis(infer_delay_ms),
            stop_after_steps: None,
            sessions: Mutex::new(HashMap::new()),
        }
    }

    pub fn with_stop_after(mut self, steps: usize) -> Self {
        self.stop_after_steps = Some(steps);
        self
    }
}

impl VlnEngine for MockVlnEngine {
    fn info(&self) -> EngineInfo {
        EngineInfo {
            backend: "mock".into(),
            model_id: "LightNav-0.5-mock".into(),
            quant_mode: "mock".into(),
            model_loaded: true,
        }
    }

    fn create_session(
        &self,
        session_id: &str,
        _generation: u64,
        instruction: &str,
        _embodiment: Option<&VlnEmbodimentSpec>,
    ) -> Result<(), String> {
        let mut guard = self.sessions.lock().unwrap();
        guard.insert(
            session_id.to_string(),
            MockSession {
                instruction: instruction.to_string(),
                frame_count: 0,
                tubelet_cache: LruTubeletCache::new(64),
            },
        );
        Ok(())
    }

    fn drop_session(&self, session_id: &str) -> Result<(), String> {
        self.sessions.lock().unwrap().remove(session_id);
        Ok(())
    }

    fn infer_step(&self, meta: &VlnStepMeta, _image_bytes: &[u8]) -> VlnStepResponse {
        let t0 = Instant::now();
        if !self.infer_delay.is_zero() {
            thread::sleep(self.infer_delay);
        }

        let (hits, misses, should_stop, instr_lower) = {
            let mut guard = self.sessions.lock().unwrap();
            let Some(sess) = guard.get_mut(&meta.session_id) else {
                return VlnStepResponse::error_from_meta(
                    meta,
                    "session_not_found",
                    "mock engine missing session",
                );
            };
            let current_abs = sess.frame_count;
            sess.frame_count += 1;
            let tiers = default_vlnce_tiers();
            let segs = slowfast_segments(current_abs, sess.frame_count, &tiers).unwrap_or_default();
            let mut hits = 0u32;
            let mut misses = 0u32;
            for seg in &segs {
                for pair in seg.frame_ids.chunks_exact(2) {
                    let key = (pair[0], pair[1], 16, 28);
                    if sess.tubelet_cache.get(&key).is_some() {
                        hits += 1;
                    } else {
                        misses += 1;
                        sess.tubelet_cache.put(key, ());
                    }
                }
            }
            let stop = self
                .stop_after_steps
                .is_some_and(|n| sess.frame_count >= n)
                || sess.instruction.to_ascii_lowercase().contains("stop now");
            (hits, misses, stop, sess.instruction.to_ascii_lowercase())
        };

        let yaw_bias = if instr_lower.contains("left") {
            0.04
        } else if instr_lower.contains("right") {
            -0.04
        } else {
            0.0
        };

        let waypoints_local: Vec<VlnWaypointSE2> = if should_stop {
            vec![VlnWaypointSE2::default(); 10]
        } else {
            (1..=10)
                .map(|i| {
                    let s = i as f64 * 0.12;
                    let yaw = yaw_bias * i as f64;
                    VlnWaypointSE2 {
                        x_m: s * yaw.cos(),
                        y_m: s * yaw.sin(),
                        yaw_rad: yaw,
                    }
                })
                .collect()
        };

        let total_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let vit_ms = total_ms * 0.25;
        let llm_ms = total_ms * 0.75;
        VlnStepResponse {
            ok: true,
            session_id: meta.session_id.clone(),
            generation: meta.generation,
            step_index: meta.step_index,
            client_frame_mono_ms: meta.client_frame_mono_ms,
            client_send_mono_ms: meta.client_send_mono_ms,
            waypoints_local,
            should_stop,
            stop_confidence: if should_stop { 1.0 } else { 0.0 },
            raw_tokens: Some(if should_stop {
                "<pstop><novis><act_l0_69><act_l1_178><act_l2_56>".into()
            } else {
                "<pos_50><pos_60><novis><act_l0_233><act_l1_137><act_l2_207>".into()
            }),
            apos_xy: if should_stop { None } else { Some([505, 605]) },
            opos_xy: None,
            vit_ms,
            llm_ms,
            server_infer_ms: total_ms,
            cache_hit_frames: hits,
            cache_miss_frames: misses,
            prompt_tokens: 128 + (hits + misses) * 28,
            generated_tokens: if should_stop { 5 } else { 6 },
            error_code: None,
            error: None,
        }
    }
}

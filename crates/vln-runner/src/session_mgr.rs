//! Session lifecycle management, lease expiry (`idle_ttl_s`), generation & step
//! monotonicity guards, and rolling service telemetry.

use crate::diagnostics::{probe_jetson_power_mode, probe_vram_used_mb, JetsonPowerStatus};
use crate::engine::{EngineInfo, VlnEngine};
use edge_core::vln::{
    VlnEmbodimentSpec, VlnServiceStatus, VlnSessionCreateRequest, VlnSessionCreateResponse,
    VlnSessionDeleteResponse, VlnStepMeta, VlnStepResponse,
};
use std::collections::{HashMap, VecDeque};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Clone, Debug)]
struct SessionRecord {
    session_id: String,
    generation: u64,
    instruction: String,
    camera_id: String,
    idle_ttl: Duration,
    last_touch: Instant,
    last_step_index: Option<u64>,
    expired_once: bool,
}

#[derive(Default)]
struct Metrics {
    step_count: u64,
    dropped_frames: u64,
    last_server_infer_ms: Option<f64>,
    last_error: Option<String>,
    recent_step_instants: VecDeque<Instant>,
}

impl Metrics {
    fn record_step(&mut self, infer_ms: f64, ok: bool, err: Option<String>) {
        let now = Instant::now();
        self.step_count = self.step_count.saturating_add(1);
        self.last_server_infer_ms = Some(infer_ms);
        if ok {
            self.last_error = None;
        } else if let Some(e) = err {
            self.last_error = Some(e);
        }
        self.recent_step_instants.push_back(now);
        while self
            .recent_step_instants
            .front()
            .is_some_and(|t| now.duration_since(*t) > Duration::from_secs(10))
        {
            self.recent_step_instants.pop_front();
        }
    }

    fn avg_fps(&self) -> f64 {
        let n = self.recent_step_instants.len();
        if n < 2 {
            return self
                .last_server_infer_ms
                .filter(|&ms| ms > 0.0)
                .map(|ms| 1000.0 / ms)
                .unwrap_or(0.0);
        }
        let span = self
            .recent_step_instants
            .back()
            .unwrap()
            .duration_since(*self.recent_step_instants.front().unwrap())
            .as_secs_f64();
        if span <= 1e-6 {
            0.0
        } else {
            (n as f64 - 1.0) / span
        }
    }
}

pub struct SessionManager {
    engine: Arc<dyn VlnEngine>,
    max_sessions: usize,
    default_idle_ttl: Duration,
    endpoint_label: String,
    transport_label: String,
    power_status: JetsonPowerStatus,
    sessions: Mutex<HashMap<String, SessionRecord>>,
    /// Remember recently expired session IDs so reconnecting clients get explicit
    /// `session_expired` instead of generic `session_not_found`.
    expired_ids: Mutex<HashMap<String, Instant>>,
    metrics: Mutex<Metrics>,
}

impl SessionManager {
    pub fn new(
        engine: Arc<dyn VlnEngine>,
        max_sessions: usize,
        default_idle_ttl_s: u64,
        endpoint_label: String,
        transport_label: String,
    ) -> Self {
        Self {
            engine,
            max_sessions: max_sessions.max(1),
            default_idle_ttl: Duration::from_secs(default_idle_ttl_s.max(5)),
            endpoint_label,
            transport_label,
            power_status: probe_jetson_power_mode(),
            sessions: Mutex::new(HashMap::new()),
            expired_ids: Mutex::new(HashMap::new()),
            metrics: Mutex::new(Metrics::default()),
        }
    }

    pub fn engine_info(&self) -> EngineInfo {
        self.engine.info()
    }

    /// Reap sessions whose idle lease expired and release their GPU cache.
    pub fn reap_expired(&self) -> usize {
        let now = Instant::now();
        let mut to_drop = Vec::new();
        {
            let mut guard = self.sessions.lock().unwrap();
            guard.retain(|id, rec| {
                let expired = now.duration_since(rec.last_touch) > rec.idle_ttl;
                if expired {
                    to_drop.push(id.clone());
                }
                !expired
            });
        }
        if !to_drop.is_empty() {
            let mut exp = self.expired_ids.lock().unwrap();
            for id in &to_drop {
                exp.insert(id.clone(), now);
                let _ = self.engine.drop_session(id);
            }
            exp.retain(|_, ts| now.duration_since(*ts) < Duration::from_secs(600));
        }
        to_drop.len()
    }

    pub fn create_session(&self, req: VlnSessionCreateRequest) -> VlnSessionCreateResponse {
        let info = self.engine.info();
        if let Err(e) = req.validate() {
            return VlnSessionCreateResponse {
                ok: false,
                session_id: req.session_id,
                generation: req.generation,
                idle_ttl_s: req.idle_ttl_s,
                model_id: info.model_id,
                quant_mode: info.quant_mode,
                error_code: Some("invalid_request".into()),
                error: Some(e),
            };
        }
        self.reap_expired();

        let idle_ttl = if req.idle_ttl_s == 0 {
            self.default_idle_ttl
        } else {
            Duration::from_secs(req.idle_ttl_s)
        };

        {
            let mut guard = self.sessions.lock().unwrap();
            let replacing = guard.contains_key(&req.session_id);
            if !replacing && guard.len() >= self.max_sessions {
                return VlnSessionCreateResponse {
                    ok: false,
                    session_id: req.session_id,
                    generation: req.generation,
                    idle_ttl_s: idle_ttl.as_secs(),
                    model_id: info.model_id,
                    quant_mode: info.quant_mode,
                    error_code: Some("max_sessions_reached".into()),
                    error: Some(format!(
                        "active session limit ({}) reached; delete an existing session first",
                        self.max_sessions
                    )),
                };
            }
            if let Err(e) = self.engine.create_session(
                &req.session_id,
                req.generation,
                &req.instruction,
                req.embodiment.as_ref(),
            ) {
                return VlnSessionCreateResponse {
                    ok: false,
                    session_id: req.session_id,
                    generation: req.generation,
                    idle_ttl_s: idle_ttl.as_secs(),
                    model_id: info.model_id,
                    quant_mode: info.quant_mode,
                    error_code: Some("engine_session_init_failed".into()),
                    error: Some(e),
                };
            }
            guard.insert(
                req.session_id.clone(),
                SessionRecord {
                    session_id: req.session_id.clone(),
                    generation: req.generation,
                    instruction: req.instruction,
                    camera_id: req.camera_id,
                    idle_ttl,
                    last_touch: Instant::now(),
                    last_step_index: None,
                    expired_once: false,
                },
            );
        }
        self.expired_ids.lock().unwrap().remove(&req.session_id);

        VlnSessionCreateResponse {
            ok: true,
            session_id: req.session_id,
            generation: req.generation,
            idle_ttl_s: idle_ttl.as_secs(),
            model_id: info.model_id,
            quant_mode: info.quant_mode,
            error_code: None,
            error: None,
        }
    }

    pub fn delete_session(&self, session_id: &str) -> VlnSessionDeleteResponse {
        let removed = self.sessions.lock().unwrap().remove(session_id).is_some();
        self.expired_ids.lock().unwrap().remove(session_id);
        let err = self.engine.drop_session(session_id).err();
        VlnSessionDeleteResponse {
            ok: err.is_none(),
            session_id: session_id.to_string(),
            removed,
            error: err,
        }
    }

    /// Run one inference step on an active session, enforcing lease expiry,
    /// generation matching, and strictly monotonic `step_index`.
    pub fn infer_step(&self, meta: &VlnStepMeta, image_bytes: &[u8]) -> VlnStepResponse {
        if let Err(e) = meta.validate() {
            return VlnStepResponse::error_from_meta(meta, "invalid_meta", e);
        }
        self.reap_expired();

        {
            let mut guard = self.sessions.lock().unwrap();
            let Some(rec) = guard.get_mut(&meta.session_id) else {
                let was_expired = self.expired_ids.lock().unwrap().contains_key(&meta.session_id);
                let (code, msg) = if was_expired {
                    (
                        "session_expired",
                        format!("session '{}' expired after idle TTL; recreate session", meta.session_id),
                    )
                } else {
                    (
                        "session_not_found",
                        format!("session '{}' does not exist", meta.session_id),
                    )
                };
                return VlnStepResponse::error_from_meta(meta, code, msg);
            };
            let now = Instant::now();
            if now.duration_since(rec.last_touch) > rec.idle_ttl {
                rec.expired_once = true;
                let id = rec.session_id.clone();
                guard.remove(&id);
                drop(guard);
                let _ = self.engine.drop_session(&id);
                self.expired_ids.lock().unwrap().insert(id, now);
                return VlnStepResponse::error_from_meta(
                    meta,
                    "session_expired",
                    format!("session '{}' exceeded idle_ttl_s", meta.session_id),
                );
            }
            if meta.generation != rec.generation {
                return VlnStepResponse::error_from_meta(
                    meta,
                    "stale_generation",
                    format!(
                        "step generation {} != active session generation {}",
                        meta.generation, rec.generation
                    ),
                );
            }
            if let Some(prev) = rec.last_step_index {
                if meta.step_index <= prev {
                    return VlnStepResponse::error_from_meta(
                        meta,
                        "stale_step_index",
                        format!("step_index {} <= last_step_index {}", meta.step_index, prev),
                    );
                }
            }
            rec.last_touch = now;
            rec.last_step_index = Some(meta.step_index);
            let _ = (&rec.instruction, &rec.camera_id, rec.expired_once);
        }

        let resp = self.engine.infer_step(meta, image_bytes);
        if let Ok(mut m) = self.metrics.lock() {
            m.record_step(resp.server_infer_ms, resp.ok, resp.error.clone());
        }
        resp
    }

    pub fn record_dropped_frame(&self) {
        if let Ok(mut m) = self.metrics.lock() {
            m.dropped_frames = m.dropped_frames.saturating_add(1);
        }
    }

    pub fn service_status(&self) -> VlnServiceStatus {
        self.reap_expired();
        let info = self.engine.info();
        let (active_sessions, active_session_id) = {
            let guard = self.sessions.lock().unwrap();
            let first = guard.keys().next().cloned();
            (guard.len(), first)
        };
        let (step_count, avg_fps, last_server_infer_ms, dropped_frames, last_error) = {
            let m = self.metrics.lock().unwrap();
            (
                m.step_count,
                m.avg_fps(),
                m.last_server_infer_ms,
                m.dropped_frames + self.engine.dropped_frames(),
                m.last_error.clone(),
            )
        };
        VlnServiceStatus {
            endpoint: self.endpoint_label.clone(),
            transport: self.transport_label.clone(),
            connected: true,
            backend: info.backend,
            model_id: info.model_id,
            quant_mode: info.quant_mode,
            model_loaded: info.model_loaded,
            power_mode: self.power_status.power_mode.clone(),
            power_mode_warning: self.power_status.power_mode_warning.clone(),
            active_sessions,
            active_session_id,
            step_count,
            avg_fps,
            last_server_infer_ms,
            last_net_rtt_ms: None,
            last_frame_age_ms: None,
            dropped_frames,
            vram_used_mb: probe_vram_used_mb(),
            last_error,
        }
    }

    /// Test helper: force a session's `last_touch` back in time to simulate idle TTL expiry.
    #[cfg(test)]
    pub fn backdate_session_for_test(&self, session_id: &str, age: Duration) {
        if let Some(rec) = self.sessions.lock().unwrap().get_mut(session_id) {
            rec.last_touch = Instant::now() - age;
        }
    }
}

#[allow(dead_code)]
fn _use_embodiment_type(_: Option<&VlnEmbodimentSpec>) {}

use crate::audit::recorder::AuditRecorder;
use crate::config::{
    bedrock_openai_base_url, infer_aws_region_from_bedrock_url, AgentConfig, AgentInteractionMode,
    DuplexEndpointOptions, DuplexStreamPolicy, ModelProfile, ModelProvider, ThinkingLevel,
    VisionContextConfig,
};
use crate::duplex::session_runner::DuplexStatusSnapshot;
use crate::duplex::ws_client::{fetch_gateway_healthz, test_duplex_profile};
use crate::executor::action_executor::ActionExecutor;
use crate::executor::control_core_client::ControlCoreClient;
use crate::memory::store::ContextMemoryStore;
use crate::perception::listener_asr;
use crate::runtime::events::{now_unix_ms, PerceptionEvent, TurnRuntimeStatus, UiEvent};
use crate::runtime::judger::TaskJudger;
use crate::runtime::llm_flash::FlashLlmClient;
use crate::runtime::queues::DualQueueBus;
use crate::skills::registry::SkillRegistry;
use axum::{
    extract::{Query, State},
    http::StatusCode,
    response::{
        sse::{Event, KeepAlive, Sse},
        IntoResponse, Response,
    },
    routing::{get, post},
    Json, Router,
};
use futures::stream::{self, Stream};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    convert::Infallible,
    path::PathBuf,
    sync::Arc,
    time::Duration,
};
use tokio::sync::{broadcast, RwLock};

#[derive(Clone)]
pub struct AgentHttpState {
    pub config: Arc<RwLock<AgentConfig>>,
    pub config_path: PathBuf,
    pub cc: Arc<ControlCoreClient>,
    pub bus: Arc<DualQueueBus>,
    pub memory: Arc<ContextMemoryStore>,
    pub skills: Arc<RwLock<SkillRegistry>>,
    pub executor: Arc<ActionExecutor>,
    pub judger: Arc<TaskJudger>,
    pub llm: Arc<FlashLlmClient>,
    pub audit: Arc<AuditRecorder>,
    pub turn_status: Arc<RwLock<TurnRuntimeStatus>>,
    pub duplex_status: Arc<RwLock<DuplexStatusSnapshot>>,
    pub ui_tx: broadcast::Sender<UiEvent>,
}

impl AgentHttpState {
    pub fn router(self) -> Router {
        Router::new()
            .route("/health", get(health))
            .route("/v1/agent/state", get(get_state))
            .route("/v1/agent/skills", get(get_skills))
            .route("/v1/agent/calibration", get(get_calibration))
            .route("/v1/agent/calibration/status", get(get_calibration_status))
            .route("/v1/agent/calibration/run", post(post_calibration_run))
            .route("/v1/agent/config", get(get_config).post(update_config))
            .route("/v1/agent/config/test", post(test_model))
            .route("/v1/agent/mode", post(post_mode))
            .route("/v1/agent/steer", post(post_steer))
            .route("/v1/agent/duplex/healthz", get(get_duplex_healthz))
            .route("/v1/agent/logs", get(get_logs))
            .route("/v1/agent/chat", post(post_chat))
            .route("/v1/agent/voice", post(post_voice))
            .route("/v1/agent/interrupt", post(post_interrupt))
            .route("/v1/agent/session/reset", post(post_session_reset))
            .route("/v1/agent/events", get(sse_events))
            .with_state(self)
    }

    fn emit(&self, event: &str, data: Value) {
        let _ = self.ui_tx.send(UiEvent {
            event: event.to_string(),
            ts_ms: now_unix_ms(),
            data,
        });
    }
}

async fn health(State(s): State<AgentHttpState>) -> Response {
    let cfg = s.config.read().await;
    (
        StatusCode::OK,
        Json(json!({
            "ok": true,
            "service": "agent",
            "robot": cfg.robot,
            "models_count": cfg.models.len(),
            "action_only_mode": cfg.action_only_mode,
        })),
    )
        .into_response()
}

async fn get_state(State(s): State<AgentHttpState>) -> Response {
    let caps = s.cc.get_capabilities().await.ok();
    let backend_connected = caps.is_some();
    let backend_read_only = caps
        .as_ref()
        .and_then(|c| c["runtime_read_only"].as_bool())
        .unwrap_or(true);
    let execution_available = caps
        .as_ref()
        .and_then(|c| c["execution_available"].as_bool())
        .unwrap_or(false);

    // Refresh skills capabilities if we got fresh capabilities
    if let Some(ref c) = caps {
        let dir = s.skills.read().await.skills_dir().to_path_buf();
        if let Ok(reloaded) = SkillRegistry::load_from_dir(&dir, c) {
            *s.skills.write().await = reloaded;
        }
    }

    let cfg = s.config.read().await.clone();
    let active_task = s.memory.active_task_snapshot().await;
    let task_queue = s.bus.task_queue_snapshot().await;
    let loaded_skills = s.skills.read().await.loaded_summary();
    let slam = s.memory.slam_snapshot().await;
    let memory_stats = s.memory.memory_stats();
    let turn_status = s.turn_status.read().await.clone();
    let duplex_status = s.duplex_status.read().await.clone();
    let active_route = if s.judger.is_duplex_session_active() {
        "video_duplex"
    } else if active_task.is_some() {
        "classic"
    } else {
        "idle"
    };

    (
        StatusCode::OK,
        Json(json!({
            "connected": true,
            "backend_connected": backend_connected,
            "backend_read_only": backend_read_only,
            "execution_available": execution_available,
            "asr_ready": true,
            "asr_mode": "browser_web_speech_or_upload",
            "interaction_mode": cfg.interaction_mode,
            "active_route": active_route,
            "active_task": active_task,
            "turn_status": turn_status,
            "duplex_status": duplex_status,
            "duplex_policy": cfg.duplex_policy,
            "max_steps_per_turn": cfg.max_steps_per_turn,
            "max_consecutive_tool_fails": cfg.max_consecutive_tool_fails,
            "task_queue": task_queue,
            "task_queue_len": task_queue.len(),
            "loaded_skills": loaded_skills,
            "default_model_id": cfg.default_model_id,
            "default_duplex_model_id": cfg.default_duplex_model_id,
            "default_thinking_level": cfg.default_thinking_level,
            "action_only_mode": cfg.action_only_mode,
            "dry_run_default": cfg.dry_run_default,
            "models": cfg.models.iter().map(|m| m.masked_view()).collect::<Vec<_>>(),
            "slam_snapshot": slam,
            "memory_stats": memory_stats,
        })),
    )
        .into_response()
}

async fn get_config(State(s): State<AgentHttpState>) -> Response {
    let cfg = s.config.read().await;
    (StatusCode::OK, Json(cfg.masked_json())).into_response()
}

#[derive(Deserialize)]
struct SkillQuery {
    #[serde(default)]
    path: Option<String>,
}

async fn get_skills(
    State(s): State<AgentHttpState>,
    Query(q): Query<SkillQuery>,
) -> Response {
    let reg = s.skills.read().await;
    if let Some(p) = q.path.as_deref().map(str::trim).filter(|p| !p.is_empty()) {
        match reg.read_skill_json(p) {
            Ok(doc) => (StatusCode::OK, Json(doc)).into_response(),
            Err(err) => (
                StatusCode::BAD_REQUEST,
                Json(json!({ "ok": false, "error": err })),
            )
                .into_response(),
        }
    } else {
        (StatusCode::OK, Json(reg.list_skills_json())).into_response()
    }
}

async fn get_calibration(State(s): State<AgentHttpState>) -> Response {
    let args = json!({ "mode": "inspect" });
    match s.executor.run_calibration(&args, true).await {
        Ok(res) => (StatusCode::OK, Json(res)).into_response(),
        Err(err) => (
            StatusCode::OK,
            Json(json!({ "ok": false, "mode": "inspect", "error": err })),
        )
            .into_response(),
    }
}

async fn get_calibration_status(State(s): State<AgentHttpState>) -> Response {
    let args = json!({ "mode": "status" });
    match s.executor.run_calibration(&args, true).await {
        Ok(res) => (StatusCode::OK, Json(res)).into_response(),
        Err(err) => (
            StatusCode::OK,
            Json(json!({
                "ok": false,
                "mode": "status",
                "calibration_ready": false,
                "error": err,
            })),
        )
            .into_response(),
    }
}

#[derive(Deserialize)]
struct CalibrationRunRequest {
    mode: String,
    #[serde(default)]
    arm: Option<String>,
    #[serde(default)]
    tag_size_mm: Option<f64>,
    #[serde(default)]
    max_vel_rad_s: Option<f64>,
    #[serde(default)]
    max_reproj_px: Option<f64>,
    #[serde(default)]
    tcp_offset_z_mm: Option<f64>,
    #[serde(default)]
    tcp_offset_left_mm: Option<f64>,
    #[serde(default)]
    tcp_offset_right_mm: Option<f64>,
    #[serde(default)]
    surface_to_center_mm: Option<f64>,
    #[serde(default)]
    reset_samples: bool,
    #[serde(default)]
    dry_run: bool,
}

async fn post_calibration_run(
    State(s): State<AgentHttpState>,
    Json(req): Json<CalibrationRunRequest>,
) -> Response {
    let mode = req.mode.trim().to_string();
    if !matches!(
        mode.as_str(),
        "status"
            | "save_params"
            | "inspect"
            | "align_head"
            | "auto_8pt_hand_eye"
            | "auto_5pt_wrist_eye_in_hand"
            | "touch_hand_eye"
            | "wrist_eye_in_hand"
    ) {
        return (
            StatusCode::BAD_REQUEST,
            Json(json!({ "ok": false, "error": format!("invalid_calibration_mode:{mode}") })),
        )
            .into_response();
    }
    let args = json!({
        "mode": mode,
        "arm": req.arm.unwrap_or_else(|| "right".into()),
        "tag_size_mm": req.tag_size_mm,
        "max_vel_rad_s": req.max_vel_rad_s,
        "max_reproj_px": req.max_reproj_px,
        "tcp_offset_z_mm": req.tcp_offset_z_mm,
        "tcp_offset_left_mm": req.tcp_offset_left_mm,
        "tcp_offset_right_mm": req.tcp_offset_right_mm,
        "surface_to_center_mm": req.surface_to_center_mm,
        "reset_samples": req.reset_samples,
    });
    s.audit.log(
        "INFO",
        "calibration",
        "calibration_started",
        None,
        format!("控制台触发在线标定: mode={} dry_run={}", args["mode"], req.dry_run),
        json!({ "args": args, "dry_run": req.dry_run }),
    );
    match s.executor.run_calibration(&args, req.dry_run).await {
        Ok(res) => {
            s.audit.log(
                if res["ok"].as_bool().unwrap_or(false) { "INFO" } else { "WARN" },
                "calibration",
                "calibration_finished",
                None,
                format!(
                    "在线标定结束: mode={} ok={} saved={}",
                    args["mode"],
                    res["ok"],
                    res["saved"]
                ),
                res.clone(),
            );
            (StatusCode::OK, Json(res)).into_response()
        }
        Err(err) => {
            s.audit.log(
                "ERROR",
                "calibration",
                "calibration_failed",
                None,
                format!("在线标定失败: {err}"),
                json!({ "args": args, "error": err }),
            );
            (
                StatusCode::BAD_GATEWAY,
                Json(json!({ "ok": false, "error": err })),
            )
                .into_response()
        }
    }
}

#[derive(Deserialize)]
struct ModelPatch {
    id: String,
    name: String,
    #[serde(default)]
    provider: ModelProvider,
    #[serde(default)]
    aws_region: Option<String>,
    #[serde(default)]
    base_url: String,
    model: String,
    #[serde(default)]
    api_key: Option<String>,
    #[serde(default)]
    clear_api_key: bool,
    #[serde(default)]
    api_key_env: Option<String>,
    #[serde(default)]
    default_thinking_level: ThinkingLevel,
    #[serde(default)]
    max_output_tokens: Option<u32>,
    #[serde(default)]
    temperature: Option<f64>,
    #[serde(default)]
    supports_vision: Option<bool>,
    #[serde(default)]
    timeout_secs: Option<u64>,
    #[serde(default)]
    duplex_endpoint: Option<DuplexEndpointOptions>,
}

#[derive(Deserialize)]
struct ConfigUpdateRequest {
    #[serde(default)]
    action_only_mode: Option<bool>,
    #[serde(default)]
    dry_run_default: Option<bool>,
    #[serde(default)]
    max_steps_per_turn: Option<usize>,
    #[serde(default)]
    max_consecutive_tool_fails: Option<u32>,
    #[serde(default)]
    judger_mode: Option<String>,
    #[serde(default)]
    interaction_mode: Option<AgentInteractionMode>,
    #[serde(default)]
    default_thinking_level: Option<ThinkingLevel>,
    #[serde(default)]
    default_model_id: Option<String>,
    #[serde(default)]
    default_duplex_model_id: Option<String>,
    #[serde(default)]
    system_prompt: Option<String>,
    #[serde(default)]
    safety_keywords: Option<Vec<String>>,
    #[serde(default)]
    vision_context: Option<VisionContextConfig>,
    #[serde(default)]
    duplex_policy: Option<DuplexStreamPolicy>,
    #[serde(default)]
    upsert_model: Option<ModelPatch>,
    #[serde(default)]
    delete_model_id: Option<String>,
    #[serde(default)]
    models: Option<Vec<ModelPatch>>,
}

async fn update_config(
    State(s): State<AgentHttpState>,
    Json(req): Json<ConfigUpdateRequest>,
) -> Response {
    let mut cfg = s.config.write().await;

    if let Some(v) = req.action_only_mode {
        cfg.action_only_mode = v;
    }
    if let Some(v) = req.dry_run_default {
        cfg.dry_run_default = v;
    }
    if let Some(v) = req.max_steps_per_turn {
        cfg.max_steps_per_turn = v.clamp(1, 500);
    }
    if let Some(v) = req.max_consecutive_tool_fails {
        cfg.max_consecutive_tool_fails = v.clamp(1, 50);
    }
    if let Some(v) = req.judger_mode {
        if v == "fast_rule" || v == "llm_flash" {
            cfg.judger_mode = v;
        }
    }
    if let Some(mode) = req.interaction_mode {
        cfg.interaction_mode = mode;
    }
    if let Some(v) = req.default_thinking_level {
        cfg.default_thinking_level = v;
    }
    if let Some(v) = req.default_model_id {
        cfg.default_model_id = if v.trim().is_empty() { None } else { Some(v) };
    }
    if let Some(v) = req.default_duplex_model_id {
        cfg.default_duplex_model_id = if v.trim().is_empty() { None } else { Some(v) };
    }
    if let Some(dp) = req.duplex_policy {
        cfg.duplex_policy = dp.normalize();
    }
    if let Some(v) = req.system_prompt {
        if !v.trim().is_empty() {
            cfg.system_prompt = v;
        }
    }
    if let Some(kws) = req.safety_keywords {
        let cleaned: Vec<String> = kws
            .into_iter()
            .map(|k| k.trim().to_string())
            .filter(|k| !k.is_empty())
            .collect();
        if !cleaned.is_empty() {
            cfg.safety_keywords = cleaned;
        }
    }

    if let Some(mut vc) = req.vision_context {
        vc.history_window_frames = vc.history_window_frames.clamp(1, 6);
        vc.max_width = vc.max_width.clamp(240, 1280);
        vc.cameras = vc
            .cameras
            .into_iter()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .collect();
        if vc.cameras.is_empty() {
            vc.cameras = vec!["front_center".into(), "rgbd_rgb".into()];
        }
        cfg.vision_context = vc;
    }

    if let Some(patch) = req.upsert_model {
        let id = patch.id.trim().to_string();
        let (base_url, aws_region) =
            normalize_provider_endpoint(&patch.provider, &patch.base_url, patch.aws_region);
        let model_name = if patch.model.trim().is_empty() && patch.provider.is_duplex() {
            "Qwen/Qwen4-35B-A3B-FP8".to_string()
        } else {
            patch.model.trim().to_string()
        };
        if id.is_empty() || base_url.is_empty() || model_name.is_empty() {
            return (
                StatusCode::UNPROCESSABLE_ENTITY,
                Json(json!({ "error": "model id, model, and base_url (or aws_region for amazon_bedrock) are required" })),
            )
                .into_response();
        }
        let existing_key = cfg
            .models
            .iter()
            .find(|m| m.id == id)
            .and_then(|m| m.api_key.clone());
        let resolved_key = if patch.clear_api_key {
            None
        } else if let Some(k) = patch.api_key.filter(|k| !k.trim().is_empty()) {
            Some(k.trim().to_string())
        } else {
            existing_key
        };
        let is_duplex = patch.provider.is_duplex();
        let duplex_endpoint = if is_duplex {
            Some(patch.duplex_endpoint.unwrap_or_default())
        } else {
            None
        };
        let profile = ModelProfile {
            id: id.clone(),
            name: if patch.name.trim().is_empty() {
                id.clone()
            } else {
                patch.name.trim().to_string()
            },
            provider: patch.provider,
            aws_region,
            base_url,
            model: model_name,
            api_key: resolved_key,
            api_key_env: patch.api_key_env.filter(|e| !e.trim().is_empty()),
            default_thinking_level: patch.default_thinking_level,
            max_output_tokens: patch.max_output_tokens.unwrap_or(512).clamp(64, 4096),
            temperature: patch.temperature.unwrap_or(0.1).clamp(0.0, 2.0),
            supports_vision: if is_duplex {
                true
            } else {
                patch.supports_vision.unwrap_or(true)
            },
            timeout_secs: patch.timeout_secs.unwrap_or(45).clamp(5, 180),
            duplex_endpoint,
        };
        if let Some(slot) = cfg.models.iter_mut().find(|m| m.id == id) {
            *slot = profile;
        } else {
            cfg.models.push(profile);
        }
        if is_duplex {
            if cfg.default_duplex_model_id.is_none() {
                cfg.default_duplex_model_id = Some(id);
            }
        } else if cfg.default_model_id.is_none() {
            cfg.default_model_id = Some(id);
        }
    }

    if let Some(del_id) = req.delete_model_id {
        cfg.models.retain(|m| m.id != del_id);
        if cfg.default_model_id.as_deref() == Some(del_id.as_str()) {
            cfg.default_model_id = cfg
                .models
                .iter()
                .find(|m| !m.provider.is_duplex())
                .map(|m| m.id.clone());
        }
        if cfg.default_duplex_model_id.as_deref() == Some(del_id.as_str()) {
            cfg.default_duplex_model_id = cfg
                .models
                .iter()
                .find(|m| m.provider.is_duplex())
                .map(|m| m.id.clone());
        }
    }

    if let Some(list) = req.models {
        let old_models = cfg.models.clone();
        let mut next = Vec::new();
        for p in list {
            let id = p.id.trim().to_string();
            if id.is_empty() {
                continue;
            }
            let existing_key = old_models
                .iter()
                .find(|m| m.id == id)
                .and_then(|m| m.api_key.clone());
            let resolved_key = if p.clear_api_key {
                None
            } else if let Some(k) = p.api_key.filter(|k| !k.trim().is_empty()) {
                Some(k.trim().to_string())
            } else {
                existing_key
            };
            let (base_url, aws_region) =
                normalize_provider_endpoint(&p.provider, &p.base_url, p.aws_region);
            let is_duplex = p.provider.is_duplex();
            next.push(ModelProfile {
                id: id.clone(),
                name: if p.name.trim().is_empty() { id } else { p.name },
                provider: p.provider,
                aws_region,
                base_url,
                model: p.model.trim().to_string(),
                api_key: resolved_key,
                api_key_env: p.api_key_env.filter(|e| !e.trim().is_empty()),
                default_thinking_level: p.default_thinking_level,
                max_output_tokens: p.max_output_tokens.unwrap_or(512).clamp(64, 4096),
                temperature: p.temperature.unwrap_or(0.1).clamp(0.0, 2.0),
                supports_vision: if is_duplex {
                    true
                } else {
                    p.supports_vision.unwrap_or(true)
                },
                timeout_secs: p.timeout_secs.unwrap_or(45).clamp(5, 180),
                duplex_endpoint: if is_duplex {
                    Some(p.duplex_endpoint.unwrap_or_default())
                } else {
                    None
                },
            });
        }
        cfg.models = next;
    }

    if let Err(e) = cfg.save_atomic(&s.config_path) {
        return (
            StatusCode::INTERNAL_SERVER_ERROR,
            Json(json!({ "error": e })),
        )
            .into_response();
    }

    let masked = cfg.masked_json();
    drop(cfg);
    s.audit.log(
        "INFO",
        "config",
        "config_updated",
        None,
        format!(
            "已更新 Agent 配置 (default_model={}, action_only={}, models={})",
            masked["default_model_id"].as_str().unwrap_or("none"),
            masked["action_only_mode"].as_bool().unwrap_or(true),
            masked["models"].as_array().map(|a| a.len()).unwrap_or(0)
        ),
        json!({
            "default_model_id": masked["default_model_id"],
            "action_only_mode": masked["action_only_mode"],
            "default_thinking_level": masked["default_thinking_level"],
        }),
    );
    s.emit("config_updated", masked.clone());
    (StatusCode::OK, Json(masked)).into_response()
}

#[derive(Deserialize)]
struct LogsQuery {
    #[serde(default)]
    since_seq: u64,
    #[serde(default)]
    level: Option<String>,
    #[serde(default)]
    category: Option<String>,
    #[serde(default = "default_log_limit")]
    limit: usize,
}
fn default_log_limit() -> usize {
    200
}

async fn get_logs(State(s): State<AgentHttpState>, Query(q): Query<LogsQuery>) -> Response {
    let payload = s.audit.query(
        q.since_seq,
        q.level.as_deref(),
        q.category.as_deref(),
        q.limit,
    );
    (StatusCode::OK, Json(payload)).into_response()
}

#[derive(Deserialize)]
struct TestModelRequest {
    #[serde(default)]
    model_id: Option<String>,
}

async fn test_model(
    State(s): State<AgentHttpState>,
    Json(req): Json<TestModelRequest>,
) -> Response {
    let profile = {
        let cfg = s.config.read().await;
        cfg.resolve_model(req.model_id.as_deref())
    };
    let Some(profile) = profile else {
        s.audit.log(
            "WARN",
            "llm",
            "llm_test_not_found",
            None,
            format!("连通性测试失败：未找到模型 {:?}", req.model_id),
            json!({ "model_id": req.model_id }),
        );
        return (
            StatusCode::NOT_FOUND,
            Json(json!({ "ok": false, "error": "model_not_found" })),
        )
            .into_response();
    };
    let effective_base_url = profile.effective_base_url();
    s.audit.log(
        "INFO",
        "llm",
        "llm_test_start",
        None,
        format!(
            "开始测试模型连通性: id={} model={} base_url={}",
            profile.id, profile.model, effective_base_url
        ),
        json!({
            "model_id": profile.id,
            "model": profile.model,
            "provider": profile.provider,
            "aws_region": profile.aws_region,
            "base_url": effective_base_url,
            "has_api_key": profile.resolve_api_key().is_some(),
        }),
    );
    let test_res = if profile.provider == ModelProvider::VideoDuplex {
        test_duplex_profile(&profile).await
    } else {
        s.llm.test_connection(&profile).await
    };
    match test_res {
        Ok(res) => {
            s.audit.log(
                "INFO",
                "llm",
                "llm_test_ok",
                None,
                format!(
                    "模型 {} 连通性测试通过 ({}ms)",
                    profile.id,
                    res["latency_ms"].as_u64().unwrap_or(0)
                ),
                res.clone(),
            );
            (StatusCode::OK, Json(res)).into_response()
        }
        Err(err) => {
            s.audit.log(
                "ERROR",
                "llm",
                "llm_test_error",
                None,
                format!("模型 {} 连通性测试失败: {err}", profile.id),
                json!({
                    "model_id": profile.id,
                    "model": profile.model,
                    "base_url": profile.base_url,
                    "error": err,
                }),
            );
            (
                StatusCode::BAD_GATEWAY,
                Json(json!({ "ok": false, "model_id": profile.id, "error": err })),
            )
                .into_response()
        }
    }
}

#[derive(Deserialize)]
struct ModeSwitchRequest {
    interaction_mode: AgentInteractionMode,
    #[serde(default)]
    duplex_model_id: Option<String>,
    #[serde(default)]
    force_preempt: bool,
}

async fn post_mode(
    State(s): State<AgentHttpState>,
    Json(req): Json<ModeSwitchRequest>,
) -> Response {
    let has_active =
        s.memory.active_task_snapshot().await.is_some() || s.judger.is_duplex_session_active();
    if has_active && !req.force_preempt {
        return (
            StatusCode::CONFLICT,
            Json(json!({
                "ok": false,
                "code": "ACTIVE_TASK_RUNNING",
                "message": "当前有任务正在执行，切换运行模式需要先急停中止在途任务（传 force_preempt=true 确认）",
            })),
        )
            .into_response();
    }
    if has_active && req.force_preempt {
        s.judger.manual_interrupt("mode_switch").await;
    }

    let masked = {
        let mut cfg = s.config.write().await;
        cfg.interaction_mode = req.interaction_mode;
        if let Some(dm) = req
            .duplex_model_id
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            cfg.default_duplex_model_id = Some(dm.to_string());
        }
        if let Err(e) = cfg.save_atomic(&s.config_path) {
            return (
                StatusCode::INTERNAL_SERVER_ERROR,
                Json(json!({ "ok": false, "error": e })),
            )
                .into_response();
        }
        cfg.masked_json()
    };

    s.audit.log(
        "INFO",
        "config",
        "interaction_mode_changed",
        None,
        format!("切换 Agent 运行模式 -> {}", req.interaction_mode.as_str()),
        json!({
            "interaction_mode": req.interaction_mode,
            "default_duplex_model_id": masked["default_duplex_model_id"],
            "force_preempt": req.force_preempt,
        }),
    );
    s.emit(
        "mode_changed",
        json!({
            "interaction_mode": req.interaction_mode,
            "default_duplex_model_id": masked["default_duplex_model_id"],
        }),
    );
    (
        StatusCode::OK,
        Json(json!({
            "ok": true,
            "interaction_mode": req.interaction_mode,
            "config": masked,
        })),
    )
        .into_response()
}

#[derive(Deserialize)]
struct SteerRequest {
    text: String,
    #[serde(default = "default_true")]
    preempt: bool,
    #[serde(default)]
    reasoning_effort: Option<String>,
}

async fn post_steer(State(s): State<AgentHttpState>, Json(req): Json<SteerRequest>) -> Response {
    match s
        .judger
        .submit_steer(&req.text, req.preempt, req.reasoning_effort.as_deref())
        .await
    {
        Ok(task_id) => (
            StatusCode::ACCEPTED,
            Json(json!({
                "ok": true,
                "accepted": true,
                "task_id": task_id,
                "preempt": req.preempt,
            })),
        )
            .into_response(),
        Err(err) => (
            StatusCode::CONFLICT,
            Json(json!({ "ok": false, "error": err })),
        )
            .into_response(),
    }
}

#[derive(Deserialize)]
struct HealthzQuery {
    #[serde(default)]
    model_id: Option<String>,
}

async fn get_duplex_healthz(
    State(s): State<AgentHttpState>,
    Query(q): Query<HealthzQuery>,
) -> Response {
    let profile = {
        let cfg = s.config.read().await;
        cfg.resolve_duplex_model(q.model_id.as_deref())
    };
    let Some(profile) = profile else {
        return (
            StatusCode::NOT_FOUND,
            Json(json!({ "ok": false, "error": "no_duplex_model_configured" })),
        )
            .into_response();
    };
    let Some(hurl) = profile.effective_duplex_healthz_url() else {
        return (
            StatusCode::BAD_REQUEST,
            Json(json!({ "ok": false, "error": "invalid_duplex_healthz_url" })),
        )
            .into_response();
    };
    let token = profile.resolve_api_key();
    match fetch_gateway_healthz(&hurl, token.as_deref()).await {
        Ok((code, body)) => (
            StatusCode::OK,
            Json(json!({
                "ok": code == 200,
                "model_id": profile.id,
                "healthz_url": hurl,
                "http_status": code,
                "healthz": body,
            })),
        )
            .into_response(),
        Err(err) => (
            StatusCode::BAD_GATEWAY,
            Json(json!({
                "ok": false,
                "model_id": profile.id,
                "healthz_url": hurl,
                "error": err,
            })),
        )
            .into_response(),
    }
}

#[derive(Deserialize)]
struct ChatRequest {
    text: String,
    #[serde(default)]
    dry_run: Option<bool>,
    #[serde(default)]
    model_id: Option<String>,
    #[serde(default)]
    thinking_level: Option<String>,
    #[serde(default)]
    resolution_profile: Option<String>,
    #[serde(default)]
    watch_while_acting: Option<bool>,
}

async fn post_chat(State(s): State<AgentHttpState>, Json(req): Json<ChatRequest>) -> Response {
    let text = req.text.trim().to_string();
    if text.is_empty() {
        return (
            StatusCode::UNPROCESSABLE_ENTITY,
            Json(json!({ "error": "empty_text" })),
        )
            .into_response();
    }

    let ev_id = format!("chat_{:08x}", rand::random::<u32>());
    let payload = json!({
        "text": text,
        "dry_run": req.dry_run,
        "model_id": req.model_id,
        "thinking_level": req.thinking_level,
        "resolution_profile": req.resolution_profile,
        "watch_while_acting": req.watch_while_acting,
    });
    let ev = PerceptionEvent {
        event_id: ev_id.clone(),
        source: "console.chat".into(),
        timestamp_ms: now_unix_ms(),
        is_final: true,
        payload,
    };

    let (decision, task_id) = s.judger.handle_event(ev).await;
    s.audit.log(
        "INFO",
        "judger",
        "chat_received",
        task_id.as_deref(),
        format!(
            "收到对话输入: \"{}\" (model={:?}, CoT={:?}, dry_run={:?}) -> {:?}",
            text, req.model_id, req.thinking_level, req.dry_run, decision
        ),
        json!({
            "event_id": ev_id,
            "text": text,
            "model_id": req.model_id,
            "thinking_level": req.thinking_level,
            "dry_run": req.dry_run,
            "decision": decision,
        }),
    );
    (
        StatusCode::ACCEPTED,
        Json(json!({
            "accepted": true,
            "event_id": ev_id,
            "decision": decision,
            "task_id": task_id,
        })),
    )
        .into_response()
}

#[derive(Deserialize)]
struct VoiceRequest {
    text: String,
    #[serde(default = "default_conf")]
    confidence: f64,
    #[serde(default)]
    latency_ms: u64,
    #[serde(default = "default_true")]
    is_final: bool,
    #[serde(default)]
    dry_run: Option<bool>,
    #[serde(default)]
    model_id: Option<String>,
    #[serde(default)]
    thinking_level: Option<String>,
}
fn default_conf() -> f64 {
    0.95
}
fn default_true() -> bool {
    true
}

async fn post_voice(State(s): State<AgentHttpState>, Json(req): Json<VoiceRequest>) -> Response {
    let extra = json!({
        "dry_run": req.dry_run,
        "model_id": req.model_id,
        "thinking_level": req.thinking_level,
    });
    let (decision, task_id) = listener_asr::submit_asr_transcript(
        &s.judger,
        &s.ui_tx,
        req.text,
        req.confidence,
        req.latency_ms,
        req.is_final,
        extra,
    )
    .await;
    (
        StatusCode::ACCEPTED,
        Json(json!({
            "accepted": true,
            "decision": decision,
            "task_id": task_id,
        })),
    )
        .into_response()
}

#[derive(Default, Deserialize)]
struct InterruptRequest {
    #[serde(default)]
    reason: Option<String>,
}

async fn post_interrupt(
    State(s): State<AgentHttpState>,
    body: Option<Json<InterruptRequest>>,
) -> Response {
    let reason = body
        .and_then(|b| b.0.reason)
        .unwrap_or_else(|| "console_manual_interrupt".into());
    s.judger.manual_interrupt(&reason).await;
    (
        StatusCode::ACCEPTED,
        Json(json!({ "accepted": true, "interrupted": true, "reason": reason })),
    )
        .into_response()
}

async fn post_session_reset(State(s): State<AgentHttpState>) -> Response {
    // Also preempt any active AgentLoop turn / tool so resetting session cleanly stops everything
    s.judger.cancel_without_hardware_stop("session_reset").await;
    s.memory.reset_session_only().await;
    let max_steps = s.config.read().await.max_steps_per_turn.clamp(1, 500);
    let idle = TurnRuntimeStatus::idle(max_steps);
    *s.turn_status.write().await = idle.clone();
    s.emit("turn_status", serde_json::to_value(&idle).unwrap_or_else(|_| json!({})));
    s.emit("session_reset", json!({ "ok": true }));
    (StatusCode::OK, Json(json!({ "ok": true }))).into_response()
}

async fn sse_events(
    State(s): State<AgentHttpState>,
) -> Sse<impl Stream<Item = Result<Event, Infallible>>> {
    let rx = s.ui_tx.subscribe();
    let stream = stream::unfold(rx, |mut rx| async move {
        loop {
            match rx.recv().await {
                Ok(ev) => {
                    let payload = serde_json::to_string(&ev.data).unwrap_or_else(|_| "{}".into());
                    let sse_ev = Event::default().event(ev.event).data(payload);
                    return Some((Ok(sse_ev), rx));
                }
                Err(broadcast::error::RecvError::Lagged(_)) => continue,
                Err(broadcast::error::RecvError::Closed) => return None,
            }
        }
    });
    Sse::new(stream).keep_alive(KeepAlive::new().interval(Duration::from_secs(15)).text("keepalive"))
}

fn normalize_provider_endpoint(
    provider: &ModelProvider,
    raw_base_url: &str,
    raw_aws_region: Option<String>,
) -> (String, Option<String>) {
    let trimmed_base = raw_base_url.trim();
    let trimmed_region = raw_aws_region
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());

    if *provider == ModelProvider::AmazonBedrock {
        let region = trimmed_region.or_else(|| infer_aws_region_from_bedrock_url(trimmed_base));
        let base_url = if !trimmed_base.is_empty() {
            trimmed_base.to_string()
        } else if let Some(ref r) = region {
            bedrock_openai_base_url(r)
        } else {
            String::new()
        };
        (base_url, region)
    } else {
        (trimmed_base.to_string(), trimmed_region)
    }
}

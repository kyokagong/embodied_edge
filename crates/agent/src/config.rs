use serde::{Deserialize, Serialize};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
};

pub const DEFAULT_ACTION_ONLY_SYSTEM_PROMPT: &str = r#"你是灵犀 X2 Ultra 具身智能机器人的 System 2 多模态智能体（embodied_edge），具备实时看图对话与实体控制能力。

【环境感知与抓取规范】
- 每轮对话与工具返回都会自动附带最新第一人称正置画面：`front_center`（中眼，带 0..1000 网格）、`stereo_left` / `stereo_right`（左右双目，用于纯双目稠密深度定位）、以及腕部夹爪 D405 微距画面。画面左半为机器人左侧（base_link `+Y`），右半为右侧（`-Y`）。
- 抓取任务默认从「腰间后肘水平准备姿 (`ready_pick`)」起始（Harness 会自动切入该姿态并张开双爪，腕部 D405 正视前方桌面），采用**纯双目稠密定位 + 水平直进 (`front`) + 腕部准星闭环微调**，**禁止走 `top_down` 高空下压**。

【自主决策原则】
- 普通聊天或纯视觉问答直接自然回复，不触发无关动作。
- 涉及实体操作时，结合实时画面、用户要求与工具反馈自主探索环境并规划动作；需要了解具体操作方法、定位排错或恢复策略时，主动调用 `list_skills` / `read_skill` 查阅技能手册。
- 调用工具时保持文本精简（content 留空或极简一句话）；任务完成或确实受阻时调用 `finish_task` 结束。
- 所有手臂运动均通过 IK、手势、预设或夹爪工具生成，不手动编造 14 维关节角数组。
"#;

pub fn default_stop_keywords() -> Vec<String> {
    vec![
        "停下", "停止", "别动", "急停", "快停", "小心", "住手", "stop", "halt", "freeze",
        "abort", "emergency",
    ]
    .into_iter()
    .map(String::from)
    .collect()
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelProvider {
    OpenaiCompat,
    GeminiNative,
}

impl Default for ModelProvider {
    fn default() -> Self {
        Self::OpenaiCompat
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThinkingLevel {
    Off,
    Minimal,
    Low,
    Medium,
    High,
}

impl Default for ThinkingLevel {
    fn default() -> Self {
        Self::Low
    }
}

impl ThinkingLevel {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Minimal => "minimal",
            Self::Low => "low",
            Self::Medium => "medium",
            Self::High => "high",
        }
    }

    pub fn from_str_opt(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "off" | "none" | "0" => Some(Self::Off),
            "minimal" => Some(Self::Minimal),
            "low" => Some(Self::Low),
            "medium" => Some(Self::Medium),
            "high" => Some(Self::High),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModelProfile {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub provider: ModelProvider,
    pub base_url: String,
    pub model: String,
    #[serde(default)]
    pub api_key: Option<String>,
    #[serde(default)]
    pub api_key_env: Option<String>,
    #[serde(default)]
    pub default_thinking_level: ThinkingLevel,
    #[serde(default = "default_max_output_tokens")]
    pub max_output_tokens: u32,
    #[serde(default = "default_temperature")]
    pub temperature: f64,
    #[serde(default = "default_true")]
    pub supports_vision: bool,
    #[serde(default = "default_timeout_secs")]
    pub timeout_secs: u64,
}

fn default_max_output_tokens() -> u32 {
    512
}
fn default_temperature() -> f64 {
    0.1
}
fn default_true() -> bool {
    true
}
fn default_timeout_secs() -> u64 {
    75
}

impl ModelProfile {
    pub fn resolve_api_key(&self) -> Option<String> {
        if let Some(k) = self.api_key.as_ref().map(|s| s.trim()).filter(|s| !s.is_empty()) {
            return Some(k.to_string());
        }
        if let Some(env_name) = self
            .api_key_env
            .as_ref()
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
        {
            if let Ok(val) = std::env::var(env_name) {
                let v = val.trim();
                if !v.is_empty() {
                    return Some(v.to_string());
                }
            }
        }
        None
    }

    pub fn masked_view(&self) -> MaskedModelProfile {
        let env_set = self
            .api_key_env
            .as_ref()
            .is_some_and(|k| std::env::var(k).is_ok_and(|v| !v.trim().is_empty()));
        let direct_key = self
            .api_key
            .as_ref()
            .map(|s| s.trim())
            .filter(|s| !s.is_empty());
        let api_key_masked = match direct_key {
            Some(k) if k.len() > 8 => Some(format!("{}...{}", &k[..4], &k[k.len() - 4..])),
            Some(_) => Some("****".to_string()),
            None => None,
        };
        MaskedModelProfile {
            id: self.id.clone(),
            name: self.name.clone(),
            provider: self.provider.clone(),
            base_url: self.base_url.clone(),
            model: self.model.clone(),
            api_key_env: self.api_key_env.clone(),
            has_api_key: direct_key.is_some() || env_set,
            api_key_source: if direct_key.is_some() {
                "config".to_string()
            } else if env_set {
                "env".to_string()
            } else {
                "none".to_string()
            },
            api_key_masked,
            default_thinking_level: self.default_thinking_level.clone(),
            max_output_tokens: self.max_output_tokens,
            temperature: self.temperature,
            supports_vision: self.supports_vision,
            timeout_secs: self.timeout_secs,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MaskedModelProfile {
    pub id: String,
    pub name: String,
    pub provider: ModelProvider,
    pub base_url: String,
    pub model: String,
    pub api_key_env: Option<String>,
    pub has_api_key: bool,
    pub api_key_source: String,
    pub api_key_masked: Option<String>,
    pub default_thinking_level: ThinkingLevel,
    pub max_output_tokens: u32,
    pub temperature: f64,
    pub supports_vision: bool,
    pub timeout_secs: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VisionContextConfig {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default = "default_vision_cameras")]
    pub cameras: Vec<String>,
    #[serde(default = "default_true")]
    pub include_active_wrist: bool,
    #[serde(default = "default_vision_window_frames")]
    pub history_window_frames: usize,
    #[serde(default = "default_vision_max_width")]
    pub max_width: u32,
    #[serde(default = "default_true")]
    pub coord_grid_overlay: bool,
}

fn default_vision_cameras() -> Vec<String> {
    vec![
        "front_center".into(),
        "stereo_left".into(),
        "stereo_right".into(),
    ]
}
fn default_vision_window_frames() -> usize {
    2
}
fn default_vision_max_width() -> u32 {
    640
}

impl Default for VisionContextConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            cameras: default_vision_cameras(),
            include_active_wrist: true,
            history_window_frames: default_vision_window_frames(),
            max_width: default_vision_max_width(),
            coord_grid_overlay: true,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AgentConfig {
    #[serde(default = "default_robot")]
    pub robot: String,
    #[serde(default = "default_listen")]
    pub listen: String,
    #[serde(default = "default_control_core_url")]
    pub control_core_url: String,
    #[serde(default = "default_skills_dir")]
    pub skills_dir: String,
    #[serde(default = "default_memory_db")]
    pub memory_db_path: String,
    #[serde(default = "default_audit_dir")]
    pub audit_log_dir: String,
    #[serde(default = "default_compact_threshold")]
    pub compact_token_threshold: usize,
    #[serde(default = "default_extract_interval")]
    pub memory_extract_interval_secs: u64,
    #[serde(default = "default_max_steps_per_turn")]
    pub max_steps_per_turn: usize,
    #[serde(default = "default_max_consecutive_tool_fails")]
    pub max_consecutive_tool_fails: u32,
    #[serde(default)]
    pub dry_run_default: bool,
    #[serde(default = "default_true")]
    pub action_only_mode: bool,
    #[serde(default = "default_judger_mode")]
    pub judger_mode: String, // "fast_rule" | "llm_flash"
    #[serde(default)]
    pub default_thinking_level: ThinkingLevel,
    #[serde(default)]
    pub default_model_id: Option<String>,
    #[serde(default = "default_system_prompt")]
    pub system_prompt: String,
    #[serde(default = "default_stop_keywords")]
    pub safety_keywords: Vec<String>,
    #[serde(default)]
    pub vision_context: VisionContextConfig,
    #[serde(default)]
    pub models: Vec<ModelProfile>,
}

fn default_robot() -> String {
    "lingxi_x2".into()
}
fn default_listen() -> String {
    "127.0.0.1:8780".into()
}
fn default_control_core_url() -> String {
    "http://127.0.0.1:8772".into()
}
fn default_skills_dir() -> String {
    "skills".into()
}
fn default_memory_db() -> String {
    "/home/agi/embodied_edge/data/agent_memory.db".into()
}
fn default_audit_dir() -> String {
    "/home/agi/embodied_edge/logs/agent_audit".into()
}
fn default_compact_threshold() -> usize {
    28000
}
fn default_extract_interval() -> u64 {
    90
}
fn default_max_steps_per_turn() -> usize {
    100
}
fn default_max_consecutive_tool_fails() -> u32 {
    8
}
fn default_judger_mode() -> String {
    "fast_rule".into()
}
fn default_system_prompt() -> String {
    DEFAULT_ACTION_ONLY_SYSTEM_PROMPT.to_string()
}

impl Default for AgentConfig {
    fn default() -> Self {
        Self {
            robot: default_robot(),
            listen: default_listen(),
            control_core_url: default_control_core_url(),
            skills_dir: default_skills_dir(),
            memory_db_path: default_memory_db(),
            audit_log_dir: default_audit_dir(),
            compact_token_threshold: default_compact_threshold(),
            memory_extract_interval_secs: default_extract_interval(),
            max_steps_per_turn: default_max_steps_per_turn(),
            max_consecutive_tool_fails: default_max_consecutive_tool_fails(),
            dry_run_default: false,
            action_only_mode: true,
            judger_mode: default_judger_mode(),
            default_thinking_level: ThinkingLevel::Low,
            default_model_id: Some("gemini-2.5-flash".into()),
            system_prompt: default_system_prompt(),
            safety_keywords: default_stop_keywords(),
            vision_context: VisionContextConfig::default(),
            models: vec![
                ModelProfile {
                    id: "gemini-2.5-flash".into(),
                    name: "Gemini 2.5 Flash (OpenAI 兼容)".into(),
                    provider: ModelProvider::OpenaiCompat,
                    base_url: "https://generativelanguage.googleapis.com/v1beta/openai".into(),
                    model: "gemini-2.5-flash".into(),
                    api_key: None,
                    api_key_env: Some("GEMINI_API_KEY".into()),
                    default_thinking_level: ThinkingLevel::Low,
                    max_output_tokens: 512,
                    temperature: 0.1,
                    supports_vision: true,
                    timeout_secs: 45,
                },
                ModelProfile {
                    id: "qwen-plus".into(),
                    name: "Qwen Plus (DashScope 兼容)".into(),
                    provider: ModelProvider::OpenaiCompat,
                    base_url: "https://dashscope.aliyuncs.com/compatible-mode/v1".into(),
                    model: "qwen-plus".into(),
                    api_key: None,
                    api_key_env: Some("DASHSCOPE_API_KEY".into()),
                    default_thinking_level: ThinkingLevel::Off,
                    max_output_tokens: 512,
                    temperature: 0.1,
                    supports_vision: false,
                    timeout_secs: 45,
                },
            ],
        }
    }
}

impl AgentConfig {
    pub fn load_or_create(path: &Path) -> Result<Self, String> {
        if path.is_file() {
            let raw = fs::read_to_string(path).map_err(|e| format!("read_agent_config: {e}"))?;
            let mut cfg: Self =
                serde_json::from_str(&raw).map_err(|e| format!("parse_agent_config: {e}"))?;
            // Automatically migrate legacy 6000 default threshold that caused premature skill eviction
            if cfg.compact_token_threshold <= 6000 {
                cfg.compact_token_threshold = default_compact_threshold();
                let _ = cfg.save_atomic(path);
            }
            Ok(cfg)
        } else {
            let cfg = Self::default();
            cfg.save_atomic(path)?;
            Ok(cfg)
        }
    }

    pub fn save_atomic(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("mkdir_config_dir: {e}"))?;
        }
        let tmp = PathBuf::from(format!("{}.tmp", path.display()));
        let bytes =
            serde_json::to_vec_pretty(self).map_err(|e| format!("serialize_agent_config: {e}"))?;
        fs::write(&tmp, bytes).map_err(|e| format!("write_agent_config_tmp: {e}"))?;
        let _ = fs::set_permissions(&tmp, fs::Permissions::from_mode(0o600));
        fs::rename(&tmp, path).map_err(|e| format!("rename_agent_config: {e}"))?;
        let _ = fs::set_permissions(path, fs::Permissions::from_mode(0o600));
        Ok(())
    }

    pub fn resolve_model(&self, requested_id: Option<&str>) -> Option<ModelProfile> {
        if let Some(id) = requested_id.filter(|s| !s.trim().is_empty()) {
            if let Some(m) = self.models.iter().find(|m| m.id == id) {
                return Some(m.clone());
            }
        }
        if let Some(def_id) = self.default_model_id.as_deref() {
            if let Some(m) = self.models.iter().find(|m| m.id == def_id) {
                return Some(m.clone());
            }
        }
        self.models.first().cloned()
    }

    pub fn resolve_vision_model(&self, preferred_id: Option<&str>) -> Option<ModelProfile> {
        if let Some(m) = self.resolve_model(preferred_id) {
            if m.supports_vision && m.resolve_api_key().is_some() {
                return Some(m);
            }
        }
        self.models
            .iter()
            .find(|m| m.supports_vision && m.resolve_api_key().is_some())
            .cloned()
            .or_else(|| self.models.iter().find(|m| m.supports_vision).cloned())
    }

    pub fn masked_json(&self) -> serde_json::Value {
        serde_json::json!({
            "robot": self.robot,
            "listen": self.listen,
            "control_core_url": self.control_core_url,
            "skills_dir": self.skills_dir,
            "memory_db_path": self.memory_db_path,
            "audit_log_dir": self.audit_log_dir,
            "compact_token_threshold": self.compact_token_threshold,
            "memory_extract_interval_secs": self.memory_extract_interval_secs,
            "max_steps_per_turn": self.max_steps_per_turn,
            "max_consecutive_tool_fails": self.max_consecutive_tool_fails,
            "dry_run_default": self.dry_run_default,
            "action_only_mode": self.action_only_mode,
            "judger_mode": self.judger_mode,
            "default_thinking_level": self.default_thinking_level,
            "default_model_id": self.default_model_id,
            "system_prompt": self.system_prompt,
            "default_system_prompt": DEFAULT_ACTION_ONLY_SYSTEM_PROMPT,
            "safety_keywords": self.safety_keywords,
            "vision_context": self.vision_context,
            "models": self.models.iter().map(|m| m.masked_view()).collect::<Vec<_>>(),
        })
    }
}

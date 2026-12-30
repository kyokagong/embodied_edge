use serde::{Deserialize, Serialize};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
};

pub const DEFAULT_ACTION_ONLY_SYSTEM_PROMPT: &str = r#"你是灵犀 X2 Ultra 具身智能机器人的 System 2 多模态智能体（embodied_edge），具备实时看图对话与纯视觉闭环实体操控能力。

【多视角实时视觉与纯 GPT 闭环操控原则】
- 每轮对话与工具返回都会自动附带最新第一人称正置画面：
  1. `front_center`：头部平视全局视角（用于观察房间与远处目标）。
  2. `rgbd_rgb`（及抬臂时自动附带的 2.0× 放大图 `rgbd_rgb_zoom*`）：**头部 42° 下倾俯视主操作视角**，把近处纸箱/桌面、目标物体与左右双爪全貌清晰拍在画面中。**画面上方=`+X`（前）、下方=`-X`（后，底边是机器人胸口）、左=`+Y`（左）、右=`-Y`（右）**——最适合直接判断夹爪与目标的水平前后（`±X`）和左右（`±Y`）偏差！
  3. `wrist_left_rgb` / `wrist_right_rgb`：双腕部 D405 平视微距画面，画面正下方可直接看到真实伸出的两根黑色 OmniPicker 夹爪手指——最适合判断目标与两指的**高度差（`±Z`）以及是否居中落在两指开口之间**。
- **底层硬件已内置自动刹车与防撞护盾**：
  - **底盘闭环位移与 360° 全向硬防撞护盾**：底盘所有移动均使用基于腿部里程计的**闭环位移工具**（`x2_approach_target` / `x2_base_move_relative`），底层结合胸部 LiDAR 与头部 RGB-D 实施 360° 全向防撞（前 `0.45 m` / 后 `0.40 m` / 左右 `0.38 m` 硬停，近障自动线性减速至极低速爬行并限制转向角速度），杜绝开环猜时间撞箱子。
  - 机械臂所有移动均由 7-DOF IK + URDF 限位 + 连续重力前馈 + ACM 臂身防撞与桌面防扎穿兜底，实测落点精度约 `1~5 mm`。
- **OmniPicker 夹爪硬几何与“3D 占据空间→质心包络”决策原则（非常重要！）**：
  - **夹爪物理尺寸**：`left_tcp` / `right_tcp` 精确位于两根黑色手指的**指腹夹持中心**；有效可包络指深约 **7 cm**（指尖超出 TCP 前方约 **3.5 cm**），最大开口约 **10 cm**。
  - **严格区分实测边界与几何推断**：`x2_ik_locate_target` 会结合局部外圈支撑面 `support_surface_z_m` 与 `bbox` 内前景 3D 点云输出完整的 **3D 空间体检单**：
    - `visible_3d_bounds_m` 是**纯实测**可见表面的 X/Y/Z 范围（观测事实）；
    - `inferred_3d_box_m` 是锚定支撑底面 `z_min = support_surface_z_m`、顶面 `z_max` 并按宽度对称先验补全背面自遮挡后的 **3D 包围盒**（`center.z = 0.5*(z_min+z_max)` 根除 42° 俯视偏高；若 `back_face_inferred=true` 且物体为深长条形，请结合视觉画面修正 X 纵深）；
    - `grasp_hints` 给出 `side_grasp_z_band_m`（安全且包住腰部的推荐 Z 区间）、`width_fits_gripper_10cm` 与 `top_down_recommended`；`point_base_m` 已默认落在腰部中心（同时保留实测前沿 `surface_point_base_m`）。
- **三阶段分权定位与大模型主导终段包络流程**：
  1. **阶段 1（远距导航 > 0.60 m 或高层货架，手臂下垂）**：用 `x2_ik_locate_target(camera="front_center", norm1000_point=..., norm1000_bbox=...)` 测出目标 3D 坐标，调用闭环停靠工具 `x2_approach_target(target_base=..., standoff_x_m=0.46)`（或用 `x2_base_move_relative(dx_m=..., dy_m=..., dyaw_deg=...)` 精确调整站位）平稳走近至抓取工作带，绝不撞箱。
  2. **阶段 2（中近距桌面 0.35~0.58 m：先无遮挡 3D 空间定位 → 再双手准备姿 `ready_pick` → `pre_grasp`）**：
     - 先在手臂下垂态用 `x2_ik_locate_target(camera="rgbd_rgb", norm1000_point=..., norm1000_bbox=...)`（务必给紧密 `norm1000_bbox`）测出局部支撑面 `support_surface_z_m`、`visible_3d_bounds_m`、`inferred_3d_box_m`、`grasp_hints` 与腰部中心 `point_base_m`。
     - 确认在臂展内后，先让双手进入腰间高位准备姿 `x2_upper_body_preset(preset="ready_pick")`（双肘收在腰侧、双腕高于桌面 `z≈0.30m`、避免手臂被桌沿卡住或副手抬不起来），再调 `x2_ik_run_grasp(stage="pre_grasp", point_base=..., arm=...)`（底层会自动携带局部支撑面与物体 3D 尺寸，并确保先完成双手 `ready_pick` 抬升再停在物体前沿正前方）。**抬臂后严禁再用头部 `x2_ik_locate_target` 重测。**
  3. **阶段 3（最后 8~12 cm：对照 3D 空间体检单与实时双指完成质心包络）**：
     - 结合每轮自动计算的 `当前TCP_Z vs 推荐侧抓Z带`、`support_surface_z_m`、`visible_3d_bounds_m` / `inferred_3d_box_m`，以及俯视特写 `rgbd_rgb_zoom*` 和操作手腕图 `wrist_{arm}_rgb` 中的真实黑色双指，**由你精准计算并调用 `x2_arm_reach_pose(arm=..., delta_base=[dx,dy,dz], claw=1.0)` 一步（或 1~2 步）把物体腰部质心包进两指指腹中心**！
     - 若 `width_fits_gripper_10cm=false` 说明当前朝向过宽（>10 cm），请换窄边/朝向；若 `top_down_recommended=true` 说明物体极矮扁平，请格外留意支撑面高度避免蹭桌空抓。
     - 可按需调用 `x2_wrist_measure_gap(mode="active_self", active_arm=..., target_norm1000=[u,v])` 获取 D405 相机表面直距与指尖余量估算作标尺（注意：若返回 `wrist_extrinsics_calibrated=false`，仅信任其相机直距 `d405_surface_z_m` 与指尖余量，不要被未标定的世界系投影坐标带偏！）。
     - 仅当目标被遮挡、侧偏看不清或空抓 1 次时，才调 `x2_aim_observer_arm` 抬副手提供第三视角辅助观察（主手会原地保持重力前馈不下坠）。
  4. **视觉确认包络后再原地闭爪**：在腕部与俯视画面中亲眼确认**两根张开的黑色手指已伸过物体最宽处（从两侧包住主体）**后，调用 `x2_ik_run_grasp(stage="close_lift", arm=...)` 原地闭爪并校验 `claw_feedback` 再抬升 `+8 cm`。若空抓，系统原地张爪停在原位，你直接依据画面偏差自主决定下一步 `delta_base` 即可。
- 注意：处于 `upper_body_active` 抬臂状态时，胸部 LiDAR 前向 `<0.45 m` 多为自身前臂遮挡，前方真实空旷度请看 `floor_rgbd_corridor`；调用 `x2_base_move_relative` / `x2_approach_target` 会自动先收臂回 `stand` 再检测障碍。

【自主决策原则】
- 普通聊天或纯视觉问答直接自然回复，不触发无关动作。
- 涉及实体操作时，结合实时多视角画面与硬件反馈自主规划；调用工具时文本保持精简，任务完成或确实受阻时调用 `finish_task` 结束。
- 所有手臂运动均通过 IK、预设或夹爪工具生成，不手动编造 14 维关节角数组。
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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum AgentInteractionMode {
    #[default]
    Classic,
    VideoDuplex,
}

impl AgentInteractionMode {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Classic => "classic",
            Self::VideoDuplex => "video_duplex",
        }
    }

    pub fn from_str_opt(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "classic" | "traditional" | "http" => Some(Self::Classic),
            "video_duplex" | "duplex" | "full_duplex" | "ws" => Some(Self::VideoDuplex),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ModelProvider {
    OpenaiCompat,
    GeminiNative,
    AmazonBedrock,
    VideoDuplex,
}

impl ModelProvider {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::OpenaiCompat => "openai_compat",
            Self::GeminiNative => "gemini_native",
            Self::AmazonBedrock => "amazon_bedrock",
            Self::VideoDuplex => "video_duplex",
        }
    }

    pub fn is_duplex(&self) -> bool {
        matches!(self, Self::VideoDuplex)
    }
}

pub fn bedrock_openai_base_url(region: &str) -> String {
    let r = region.trim();
    format!("https://bedrock-runtime.{r}.amazonaws.com/openai/v1")
}

pub fn infer_aws_region_from_bedrock_url(url: &str) -> Option<String> {
    let trimmed = url.trim();
    let without_scheme = trimmed
        .strip_prefix("https://")
        .or_else(|| trimmed.strip_prefix("http://"))?;
    let host = without_scheme
        .split(['/', ':', '?'])
        .next()?
        .to_ascii_lowercase();
    let rest = host
        .strip_prefix("bedrock-runtime.")
        .or_else(|| host.strip_prefix("bedrock-mantle."))?;
    let region = rest.split('.').next()?.trim();
    if !region.is_empty()
        && region
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
    {
        Some(region.to_string())
    } else {
        None
    }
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
pub struct DuplexEndpointOptions {
    #[serde(default = "default_duplex_robot_id")]
    pub robot_id: String,
    #[serde(default = "default_true")]
    pub evict_previous: bool,
    #[serde(default)]
    pub healthz_url: Option<String>,
}

fn default_duplex_robot_id() -> String {
    "x2-01".into()
}

impl Default for DuplexEndpointOptions {
    fn default() -> Self {
        Self {
            robot_id: default_duplex_robot_id(),
            evict_previous: true,
            healthz_url: None,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct DuplexStreamPolicy {
    #[serde(default = "default_duplex_frame_layout")]
    pub frame_layout: String, // "t_mosaic_3cam" | "separate_3cam"
    #[serde(default = "default_duplex_resolution_profile")]
    pub resolution_profile: String, // "cruise" | "default" | "roi_hd"
    #[serde(default = "default_duplex_idle_fps")]
    pub idle_fps: f32,
    #[serde(default = "default_duplex_loco_fps")]
    pub locomotion_fps: f32,
    #[serde(default = "default_duplex_manip_fps")]
    pub manipulation_fps: f32,
    #[serde(default = "default_duplex_settle_delay_ms")]
    pub settle_delay_ms: u64,
    #[serde(default = "default_duplex_epoch_backoff")]
    pub epoch_backoff_frames: u32,
    #[serde(default = "default_true")]
    pub watch_while_acting: bool,
    #[serde(default = "default_duplex_reasoning_effort")]
    pub default_reasoning_effort: String, // "off" | "low" | "high" | "xhigh"
    #[serde(default = "default_duplex_ping_interval_secs")]
    pub ping_interval_secs: u64,
}

fn default_duplex_frame_layout() -> String {
    "t_mosaic_3cam".into()
}
fn default_duplex_resolution_profile() -> String {
    "default".into()
}
fn default_duplex_idle_fps() -> f32 {
    1.0
}
fn default_duplex_loco_fps() -> f32 {
    2.5
}
fn default_duplex_manip_fps() -> f32 {
    1.5
}
fn default_duplex_settle_delay_ms() -> u64 {
    100
}
fn default_duplex_epoch_backoff() -> u32 {
    32
}
fn default_duplex_reasoning_effort() -> String {
    "off".into()
}
fn default_duplex_ping_interval_secs() -> u64 {
    10
}

impl Default for DuplexStreamPolicy {
    fn default() -> Self {
        Self {
            frame_layout: default_duplex_frame_layout(),
            resolution_profile: default_duplex_resolution_profile(),
            idle_fps: default_duplex_idle_fps(),
            locomotion_fps: default_duplex_loco_fps(),
            manipulation_fps: default_duplex_manip_fps(),
            settle_delay_ms: default_duplex_settle_delay_ms(),
            epoch_backoff_frames: default_duplex_epoch_backoff(),
            watch_while_acting: true,
            default_reasoning_effort: default_duplex_reasoning_effort(),
            ping_interval_secs: default_duplex_ping_interval_secs(),
        }
    }
}

impl DuplexStreamPolicy {
    pub fn normalize(mut self) -> Self {
        self.frame_layout = match self.frame_layout.trim() {
            "separate_3cam" => "separate_3cam".into(),
            _ => "t_mosaic_3cam".into(),
        };
        self.resolution_profile = match self.resolution_profile.trim() {
            "cruise" => "cruise".into(),
            "roi_hd" => "roi_hd".into(),
            _ => "default".into(),
        };
        self.idle_fps = if self.idle_fps.is_finite() {
            self.idle_fps.clamp(0.5, 2.0)
        } else {
            default_duplex_idle_fps()
        };
        self.locomotion_fps = if self.locomotion_fps.is_finite() {
            self.locomotion_fps.clamp(1.0, 4.0)
        } else {
            default_duplex_loco_fps()
        };
        self.manipulation_fps = if self.manipulation_fps.is_finite() {
            self.manipulation_fps.clamp(1.0, 3.0)
        } else {
            default_duplex_manip_fps()
        };
        self.settle_delay_ms = self.settle_delay_ms.clamp(40, 400);
        self.epoch_backoff_frames = self.epoch_backoff_frames.clamp(15, 45);
        self.default_reasoning_effort = match self.default_reasoning_effort.trim().to_ascii_lowercase().as_str() {
            "low" => "low".into(),
            "high" => "high".into(),
            "xhigh" => "xhigh".into(),
            _ => "off".into(),
        };
        self.ping_interval_secs = self.ping_interval_secs.clamp(5, 60);
        self
    }

    pub fn profile_code(&self) -> u8 {
        match self.resolution_profile.as_str() {
            "cruise" => 0,
            "roi_hd" => 2,
            _ => 1,
        }
    }
}

pub fn derive_duplex_healthz_url(ws_url: &str) -> Option<String> {
    let trimmed = ws_url.trim();
    let (scheme, rest) = if let Some(r) = trimmed.strip_prefix("wss://") {
        ("https", r)
    } else if let Some(r) = trimmed.strip_prefix("ws://") {
        ("http", r)
    } else if let Some(r) = trimmed.strip_prefix("https://") {
        ("https", r)
    } else if let Some(r) = trimmed.strip_prefix("http://") {
        ("http", r)
    } else {
        return None;
    };
    let authority = rest.split('/').next()?.trim();
    if authority.is_empty() {
        return None;
    }
    Some(format!("{scheme}://{authority}/healthz"))
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModelProfile {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub provider: ModelProvider,
    #[serde(default)]
    pub aws_region: Option<String>,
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
    #[serde(default)]
    pub duplex_endpoint: Option<DuplexEndpointOptions>,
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
    pub fn resolved_aws_region(&self) -> Option<String> {
        self.aws_region
            .as_ref()
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .or_else(|| infer_aws_region_from_bedrock_url(&self.base_url))
            .or_else(|| {
                std::env::var("AWS_REGION")
                    .or_else(|_| std::env::var("AWS_DEFAULT_REGION"))
                    .ok()
                    .map(|s| s.trim().to_string())
                    .filter(|s| !s.is_empty())
            })
    }

    pub fn effective_base_url(&self) -> String {
        let base = self.base_url.trim();
        if !base.is_empty() {
            return base.to_string();
        }
        if self.provider == ModelProvider::AmazonBedrock {
            if let Some(region) = self.resolved_aws_region() {
                return bedrock_openai_base_url(&region);
            }
        }
        String::new()
    }

    pub fn effective_duplex_ws_url(&self) -> String {
        let base = self.base_url.trim().trim_end_matches('/');
        if base.is_empty() {
            return String::new();
        }
        let ws_base = if base.starts_with("ws://") || base.starts_with("wss://") {
            base.to_string()
        } else if let Some(rest) = base.strip_prefix("https://") {
            format!("wss://{rest}")
        } else if let Some(rest) = base.strip_prefix("http://") {
            format!("ws://{rest}")
        } else {
            format!("ws://{base}")
        };
        if ws_base.contains("/v1/video-agent/session") {
            ws_base
        } else {
            format!("{ws_base}/v1/video-agent/session")
        }
    }

    pub fn effective_duplex_healthz_url(&self) -> Option<String> {
        if let Some(custom) = self
            .duplex_endpoint
            .as_ref()
            .and_then(|d| d.healthz_url.as_deref())
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            return Some(custom.to_string());
        }
        derive_duplex_healthz_url(&self.effective_duplex_ws_url())
    }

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
        if self.provider == ModelProvider::AmazonBedrock {
            if let Ok(val) = std::env::var("AWS_BEARER_TOKEN_BEDROCK") {
                let v = val.trim();
                if !v.is_empty() {
                    return Some(v.to_string());
                }
            }
        }
        if self.provider == ModelProvider::VideoDuplex {
            if let Ok(val) = std::env::var("GATEWAY_BEARER_TOKEN") {
                let v = val.trim();
                if !v.is_empty() {
                    return Some(v.to_string());
                }
            }
        }
        None
    }

    pub fn masked_view(&self) -> MaskedModelProfile {
        let explicit_env = self
            .api_key_env
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty());
        let fallback_env = if explicit_env.is_none() && self.provider == ModelProvider::AmazonBedrock
        {
            Some("AWS_BEARER_TOKEN_BEDROCK")
        } else if explicit_env.is_none() && self.provider == ModelProvider::VideoDuplex {
            Some("GATEWAY_BEARER_TOKEN")
        } else {
            None
        };
        let effective_env = explicit_env.or(fallback_env);
        let env_set = effective_env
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
        let shown_env = self.api_key_env.clone().or_else(|| {
            if env_set {
                fallback_env.map(ToOwned::to_owned)
            } else {
                None
            }
        });
        MaskedModelProfile {
            id: self.id.clone(),
            name: self.name.clone(),
            provider: self.provider.clone(),
            aws_region: self
                .aws_region
                .clone()
                .or_else(|| {
                    (self.provider == ModelProvider::AmazonBedrock)
                        .then(|| infer_aws_region_from_bedrock_url(&self.base_url))
                        .flatten()
                }),
            base_url: self.effective_base_url(),
            model: self.model.clone(),
            api_key_env: shown_env,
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
            supports_vision: self.supports_vision || self.provider == ModelProvider::VideoDuplex,
            timeout_secs: self.timeout_secs,
            duplex_endpoint: self.duplex_endpoint.clone(),
            healthz_url: if self.provider == ModelProvider::VideoDuplex {
                self.effective_duplex_healthz_url()
            } else {
                None
            },
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MaskedModelProfile {
    pub id: String,
    pub name: String,
    pub provider: ModelProvider,
    pub aws_region: Option<String>,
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
    #[serde(default)]
    pub duplex_endpoint: Option<DuplexEndpointOptions>,
    #[serde(default)]
    pub healthz_url: Option<String>,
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
    vec!["front_center".into(), "rgbd_rgb".into()]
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
    pub interaction_mode: AgentInteractionMode,
    #[serde(default)]
    pub default_thinking_level: ThinkingLevel,
    #[serde(default)]
    pub default_model_id: Option<String>,
    #[serde(default)]
    pub default_duplex_model_id: Option<String>,
    #[serde(default = "default_system_prompt")]
    pub system_prompt: String,
    #[serde(default = "default_stop_keywords")]
    pub safety_keywords: Vec<String>,
    #[serde(default)]
    pub vision_context: VisionContextConfig,
    #[serde(default)]
    pub duplex_policy: DuplexStreamPolicy,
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
            interaction_mode: AgentInteractionMode::Classic,
            default_thinking_level: ThinkingLevel::Low,
            default_model_id: Some("gemini-2.5-flash".into()),
            default_duplex_model_id: None,
            system_prompt: default_system_prompt(),
            safety_keywords: default_stop_keywords(),
            vision_context: VisionContextConfig::default(),
            duplex_policy: DuplexStreamPolicy::default(),
            models: vec![
                ModelProfile {
                    id: "gemini-2.5-flash".into(),
                    name: "Gemini 2.5 Flash (OpenAI 兼容)".into(),
                    provider: ModelProvider::OpenaiCompat,
                    aws_region: None,
                    base_url: "https://generativelanguage.googleapis.com/v1beta/openai".into(),
                    model: "gemini-2.5-flash".into(),
                    api_key: None,
                    api_key_env: Some("GEMINI_API_KEY".into()),
                    default_thinking_level: ThinkingLevel::Low,
                    max_output_tokens: 512,
                    temperature: 0.1,
                    supports_vision: true,
                    timeout_secs: 45,
                    duplex_endpoint: None,
                },
                ModelProfile {
                    id: "qwen-plus".into(),
                    name: "Qwen Plus (DashScope 兼容)".into(),
                    provider: ModelProvider::OpenaiCompat,
                    aws_region: None,
                    base_url: "https://dashscope.aliyuncs.com/compatible-mode/v1".into(),
                    model: "qwen-plus".into(),
                    api_key: None,
                    api_key_env: Some("DASHSCOPE_API_KEY".into()),
                    default_thinking_level: ThinkingLevel::Off,
                    max_output_tokens: 512,
                    temperature: 0.1,
                    supports_vision: false,
                    timeout_secs: 45,
                    duplex_endpoint: None,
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
        if self.interaction_mode == AgentInteractionMode::VideoDuplex {
            if let Some(dm) = self.resolve_duplex_model(None) {
                return Some(dm);
            }
        }
        if let Some(def_id) = self.default_model_id.as_deref() {
            if let Some(m) = self
                .models
                .iter()
                .find(|m| m.id == def_id && !m.provider.is_duplex())
            {
                return Some(m.clone());
            }
        }
        self.models
            .iter()
            .find(|m| !m.provider.is_duplex())
            .cloned()
            .or_else(|| self.models.first().cloned())
    }

    pub fn resolve_duplex_model(&self, requested_id: Option<&str>) -> Option<ModelProfile> {
        if let Some(id) = requested_id.filter(|s| !s.trim().is_empty()) {
            if let Some(m) = self
                .models
                .iter()
                .find(|m| m.id == id && m.provider.is_duplex())
            {
                return Some(m.clone());
            }
        }
        if let Some(def_id) = self.default_duplex_model_id.as_deref() {
            if let Some(m) = self
                .models
                .iter()
                .find(|m| m.id == def_id && m.provider.is_duplex())
            {
                return Some(m.clone());
            }
        }
        self.models
            .iter()
            .find(|m| m.provider.is_duplex())
            .cloned()
    }

    pub fn resolve_vision_model(&self, preferred_id: Option<&str>) -> Option<ModelProfile> {
        if let Some(m) = self.resolve_model(preferred_id) {
            if !m.provider.is_duplex() && m.supports_vision && m.resolve_api_key().is_some() {
                return Some(m);
            }
        }
        self.models
            .iter()
            .find(|m| !m.provider.is_duplex() && m.supports_vision && m.resolve_api_key().is_some())
            .cloned()
            .or_else(|| {
                self.models
                    .iter()
                    .find(|m| !m.provider.is_duplex() && m.supports_vision)
                    .cloned()
            })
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
            "interaction_mode": self.interaction_mode,
            "default_thinking_level": self.default_thinking_level,
            "default_model_id": self.default_model_id,
            "default_duplex_model_id": self.default_duplex_model_id,
            "system_prompt": self.system_prompt,
            "default_system_prompt": DEFAULT_ACTION_ONLY_SYSTEM_PROMPT,
            "safety_keywords": self.safety_keywords,
            "vision_context": self.vision_context,
            "duplex_policy": self.duplex_policy,
            "models": self.models.iter().map(|m| m.masked_view()).collect::<Vec<_>>(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bedrock_provider_derives_openai_base_url_from_region() {
        let profile = ModelProfile {
            id: "bedrock-gpt".into(),
            name: "Bedrock GPT".into(),
            provider: ModelProvider::AmazonBedrock,
            aws_region: Some("us-west-2".into()),
            base_url: String::new(),
            model: "openai.gpt-oss-120b-1:0".into(),
            api_key: Some("ABSK-test-key-1234".into()),
            api_key_env: None,
            default_thinking_level: ThinkingLevel::Low,
            max_output_tokens: 512,
            temperature: 0.1,
            supports_vision: true,
            timeout_secs: 45,
            duplex_endpoint: None,
        };
        assert_eq!(
            profile.effective_base_url(),
            "https://bedrock-runtime.us-west-2.amazonaws.com/openai/v1"
        );
        let masked = profile.masked_view();
        assert_eq!(masked.provider, ModelProvider::AmazonBedrock);
        assert_eq!(masked.aws_region.as_deref(), Some("us-west-2"));
        assert_eq!(
            masked.base_url,
            "https://bedrock-runtime.us-west-2.amazonaws.com/openai/v1"
        );
        assert!(masked.has_api_key);
    }

    #[test]
    fn bedrock_region_inferred_from_runtime_and_mantle_urls() {
        assert_eq!(
            infer_aws_region_from_bedrock_url(
                "https://bedrock-runtime.us-east-1.amazonaws.com/openai/v1"
            )
            .as_deref(),
            Some("us-east-1")
        );
        assert_eq!(
            infer_aws_region_from_bedrock_url("https://bedrock-mantle.ap-northeast-1.api.aws/v1")
                .as_deref(),
            Some("ap-northeast-1")
        );
        assert_eq!(
            infer_aws_region_from_bedrock_url("https://api.openai.com/v1"),
            None
        );
    }

    #[test]
    fn bedrock_provider_serde_and_legacy_config_compat() {
        let json_str = r#"{
            "id": "br-1",
            "name": "Bedrock",
            "provider": "amazon_bedrock",
            "aws_region": "us-east-1",
            "base_url": "https://bedrock-runtime.us-east-1.amazonaws.com/openai/v1",
            "model": "openai.gpt-oss-20b-1:0"
        }"#;
        let p: ModelProfile = serde_json::from_str(json_str).expect("parse bedrock profile");
        assert_eq!(p.provider, ModelProvider::AmazonBedrock);
        assert_eq!(p.aws_region.as_deref(), Some("us-east-1"));

        let legacy_json = r#"{
            "id": "legacy",
            "name": "Legacy",
            "provider": "openai_compat",
            "base_url": "https://api.openai.com/v1",
            "model": "gpt-4o-mini"
        }"#;
        let legacy: ModelProfile = serde_json::from_str(legacy_json).expect("parse legacy profile");
        assert_eq!(legacy.provider, ModelProvider::OpenaiCompat);
        assert_eq!(legacy.aws_region, None);
        assert!(legacy.duplex_endpoint.is_none());
    }

    #[test]
    fn video_duplex_profile_derives_ws_and_healthz_urls_and_clamps_policy() {
        let p = ModelProfile {
            id: "4090-lan".into(),
            name: "4090 LAN Duplex".into(),
            provider: ModelProvider::VideoDuplex,
            aws_region: None,
            base_url: "http://192.168.3.239:31234".into(),
            model: "Qwen/Qwen4-35B-A3B-FP8".into(),
            api_key: Some("secret-token-9999".into()),
            api_key_env: None,
            default_thinking_level: ThinkingLevel::Off,
            max_output_tokens: 512,
            temperature: 0.1,
            supports_vision: true,
            timeout_secs: 45,
            duplex_endpoint: Some(DuplexEndpointOptions::default()),
        };
        assert_eq!(
            p.effective_duplex_ws_url(),
            "ws://192.168.3.239:31234/v1/video-agent/session"
        );
        assert_eq!(
            p.effective_duplex_healthz_url().as_deref(),
            Some("http://192.168.3.239:31234/healthz")
        );
        let pol = DuplexStreamPolicy {
            idle_fps: 9.0,
            locomotion_fps: 0.1,
            manipulation_fps: 10.0,
            settle_delay_ms: 5,
            epoch_backoff_frames: 99,
            ..DuplexStreamPolicy::default()
        }
        .normalize();
        assert_eq!(pol.idle_fps, 2.0);
        assert_eq!(pol.locomotion_fps, 1.0);
        assert_eq!(pol.manipulation_fps, 3.0);
        assert_eq!(pol.settle_delay_ms, 40);
        assert_eq!(pol.epoch_backoff_frames, 45);
    }
}

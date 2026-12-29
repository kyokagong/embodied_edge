//! Shared navigation, SLAM, autonomous exploration, 3D semantic object mapping,
//! and independent visual/YOLO runner contracts for Lingxi X2.
//!
//! Coordinate systems are strictly separated by distinct types:
//! - `MapPixelPose`: image pixel coordinates `(u, v)` used by `/relocalization_pose` and 2D map UI.
//! - `MapWorldPose`: metric global `map` coordinates `(x_m, y_m, z_m, yaw_rad)` used by PNC & semantic DB.
//! - `BaseLinkPose3D`: metric robot `base_link` coordinates produced by `visual-runner`.
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const NAVI_CONFIG_SCHEMA: &str = "embodied.x2.navi_core/v1";
pub const NAVI_SNAPSHOT_SCHEMA: &str = "embodied.x2.navi_snapshot/v1";
pub const VISUAL_CONFIG_SCHEMA: &str = "embodied.x2.visual_runner/v1";
pub const YOLO_CONFIG_SCHEMA: &str = "embodied.x2.yolo_runner/v1";

pub const TASK_MASTER_STALE_MS: u64 = 3000;
pub const LIDAR_ODOM_STALE_MS: u64 = 1000;
pub const MAPPING_ODOM_STALE_MS: u64 = 500;

pub const PNC_TASK_TYPE_NAVI_TO_POSE_2D: u8 = 2;
pub const PNC_TASK_REQ_NONE: u8 = 0;
pub const PNC_TASK_REQ_START: u8 = 1;
pub const PNC_TASK_REQ_STOP: u8 = 2;
pub const PNC_TASK_REQ_PAUSE: u8 = 3;
pub const PNC_TASK_REQ_RESUME: u8 = 4;
pub const PNC_TASK_REQ_STATUS_INQUIRY: u8 = 5;

pub const PNC_MODE_NORMAL: u8 = 0;
pub const PNC_MODE_NO_PERCEPTION: u8 = 1;

pub const PNC_STATUS_UNKNOWN: u8 = 0;
pub const PNC_STATUS_RUNNING: u8 = 1;
pub const PNC_STATUS_FAILED: u8 = 2;
pub const PNC_STATUS_PAUSED: u8 = 3;
pub const PNC_STATUS_FINISHED: u8 = 4;
pub const PNC_STATUS_RECOVERY_TIMEOUT: u8 = 22;

pub const SLAM_STATE_IDLE: u8 = 0;
pub const SLAM_STATE_RELOCALIZATION: u8 = 1;
pub const SLAM_STATE_MAPPING: u8 = 2;
pub const SLAM_STATE_LOCALIZATION: u8 = 3;

pub const TM_MAIN_STATE_IDLE: u8 = 0;
pub const TM_MAIN_STATE_RELOCALIZATION: u8 = 1;
pub const TM_MAIN_STATE_MAPPING: u8 = 2;
pub const TM_MAIN_STATE_FIX_LINE_INTRO: u8 = 3;
pub const TM_MAIN_STATE_RECORDING_PATH: u8 = 4;
pub const TM_MAIN_STATE_PILOT: u8 = 5;

pub const MIN_NAV_TARGET_RADIUS_M: f64 = 0.25;
pub const DEFAULT_NAV_MAX_SPEED_M_S: f64 = 0.6;
pub const MAX_ALLOWED_NAV_SPEED_M_S: f64 = 0.8;

pub fn slam_state_label(code: u8) -> &'static str {
    match code {
        SLAM_STATE_IDLE => "IDLE",
        SLAM_STATE_RELOCALIZATION => "RELOCALIZATION",
        SLAM_STATE_MAPPING => "MAPPING",
        SLAM_STATE_LOCALIZATION => "LOCALIZATION",
        _ => "UNKNOWN",
    }
}

pub fn tm_main_state_label(code: u8) -> &'static str {
    match code {
        TM_MAIN_STATE_IDLE => "IDLE",
        TM_MAIN_STATE_RELOCALIZATION => "RELOCALIZATION",
        TM_MAIN_STATE_MAPPING => "MAPPING",
        TM_MAIN_STATE_FIX_LINE_INTRO => "FIX_LINE_INTRO",
        TM_MAIN_STATE_RECORDING_PATH => "RECORDING_PATH",
        TM_MAIN_STATE_PILOT => "PILOT",
        _ => "UNKNOWN",
    }
}

pub fn pnc_status_label(code: u8) -> &'static str {
    match code {
        PNC_STATUS_UNKNOWN => "UNKNOWN",
        PNC_STATUS_RUNNING => "RUNNING",
        PNC_STATUS_FAILED => "FAILED",
        PNC_STATUS_PAUSED => "PAUSED",
        PNC_STATUS_FINISHED => "FINISHED",
        PNC_STATUS_RECOVERY_TIMEOUT => "RECOVERY_TIMEOUT",
        _ => "OTHER",
    }
}

pub fn valid_map_name(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 64
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"-_.".contains(&b))
        && !name.contains("..")
}

/// Exclusive runtime motion ownership between upstream orchestrators.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotionOwner {
    #[default]
    None,
    PolicyRunner,
    NaviCore,
}

/// Image pixel coordinate pose used by `/relocalization_pose` and 2D map UI clicks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MapPixelPose {
    pub u: f64,
    pub v: f64,
    #[serde(default)]
    pub yaw_rad: f64,
}

impl MapPixelPose {
    pub fn validate(&self) -> Result<(), String> {
        if !self.u.is_finite() || !self.v.is_finite() || !self.yaw_rad.is_finite() {
            return Err("non_finite_pixel_pose".into());
        }
        Ok(())
    }
}

/// Global metric `map` frame pose used by `/aima/te/pnc_task_request`, `/slam/lidar_odom`, and semantic DB.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MapWorldPose {
    pub x_m: f64,
    pub y_m: f64,
    #[serde(default)]
    pub z_m: f64,
    #[serde(default)]
    pub yaw_rad: f64,
}

impl MapWorldPose {
    pub fn validate(&self) -> Result<(), String> {
        if !self.x_m.is_finite()
            || !self.y_m.is_finite()
            || !self.z_m.is_finite()
            || !self.yaw_rad.is_finite()
        {
            return Err("non_finite_world_pose".into());
        }
        Ok(())
    }
}

/// Metric 3D object pose and extent in robot `base_link` frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BaseLinkPose3D {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub size_x_m: f64,
    pub size_y_m: f64,
    pub size_z_m: f64,
    #[serde(default)]
    pub yaw_rad: f64,
}

/// Official AgiBot X2 pixel <-> metric world coordinate conversion parameters.
/// `grid_map_info.txt` line 1 is `pixels_per_meter` (e.g. 20), whereas
/// `occupancy_map.yaml` / `MapMetaData.resolution` is `meters_per_pixel` (e.g. 0.05).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GridMapTransform {
    pub pixels_per_meter: f64,
    pub meters_per_pixel: f64,
    pub origin_u: f64,
    pub origin_v: f64,
    pub width: u32,
    pub height: u32,
}

impl GridMapTransform {
    pub fn from_ppm(pixels_per_meter: f64, origin_u: f64, origin_v: f64, width: u32, height: u32) -> Result<Self, String> {
        if !pixels_per_meter.is_finite() || pixels_per_meter <= 0.0 {
            return Err("invalid_pixels_per_meter".into());
        }
        let tf = Self {
            pixels_per_meter,
            meters_per_pixel: 1.0 / pixels_per_meter,
            origin_u,
            origin_v,
            width,
            height,
        };
        tf.validate()?;
        Ok(tf)
    }

    pub fn validate(&self) -> Result<(), String> {
        if !self.pixels_per_meter.is_finite()
            || self.pixels_per_meter <= 0.0
            || !self.meters_per_pixel.is_finite()
            || self.meters_per_pixel <= 0.0
            || !self.origin_u.is_finite()
            || !self.origin_v.is_finite()
            || self.width == 0
            || self.height == 0
        {
            return Err("invalid_grid_map_transform".into());
        }
        if (self.pixels_per_meter * self.meters_per_pixel - 1.0).abs() >= 1e-3 {
            return Err(format!(
                "grid_map_resolution_mismatch:ppm={},mpp={}",
                self.pixels_per_meter, self.meters_per_pixel
            ));
        }
        Ok(())
    }

    /// Official formula from AimDK 5.5.3:
    /// `x = (pixel_u - origin_u) / ppm`, `y = -(pixel_v - origin_v) / ppm`.
    pub fn pixel_to_world(&self, p: MapPixelPose) -> MapWorldPose {
        MapWorldPose {
            x_m: (p.u - self.origin_u) / self.pixels_per_meter,
            y_m: -(p.v - self.origin_v) / self.pixels_per_meter,
            z_m: 0.0,
            yaw_rad: p.yaw_rad,
        }
    }

    /// Inverse formula:
    /// `u = origin_u + x * ppm`, `v = origin_v - y * ppm`.
    pub fn world_to_pixel(&self, w: MapWorldPose) -> MapPixelPose {
        MapPixelPose {
            u: self.origin_u + w.x_m * self.pixels_per_meter,
            v: self.origin_v - w.y_m * self.pixels_per_meter,
            yaw_rad: w.yaw_rad,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum X2NavState {
    #[default]
    NavIdle,
    ManualMapping,
    AutoExploring,
    ReturningToOrigin,
    SavingMap,
    PostProcessing,
    Relocalizing,
    Localized,
    Navigating,
    VlnNavigating,
    NavPaused,
    NavFault,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2SlamTelemetry {
    pub main_state: u8,
    pub main_state_label: String,
    pub sub_state: u8,
    pub slam_state: u8,
    pub slam_state_label: String,
    pub loc_map_id: u64,
    pub loc_map_name: String,
    pub task_master_age_ms: Option<u64>,
    pub task_master_stale: bool,
    pub pose_map: Option<MapWorldPose>,
    pub lidar_odom_age_ms: Option<u64>,
    pub lidar_odom_stale: bool,
    pub mapping_pose: Option<MapWorldPose>,
    pub mapping_odom_age_ms: Option<u64>,
    pub mapping_odom_stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2NavRuntimeTelemetry {
    pub active_task_id: Option<u64>,
    pub active_map_id: Option<u64>,
    pub pnc_task_status: u8,
    pub pnc_status_label: String,
    pub pnc_response_task_id: Option<u64>,
    pub pnc_response_map_id: Option<u64>,
    pub pnc_response_age_ms: Option<u64>,
    pub requested_target: Option<MapWorldPose>,
    pub input_source_disabled_for_pnc: bool,
    pub last_error: Option<String>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExploreTaskStatus {
    #[default]
    Pending,
    Running,
    Paused,
    Completed,
    Failed,
    Skipped,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ExploreTaskItem {
    pub id: String,
    pub kind: String, // "initial_spin" | "explore_frontier" | "semantic_scan" | "return_origin" | "save_map"
    pub title: String,
    pub goal: String,
    pub doing: String,
    pub status: ExploreTaskStatus,
    #[serde(default)]
    pub target_xy: Option<[f64; 2]>,
    #[serde(default)]
    pub progress_pct: u8,
    #[serde(default)]
    pub updated_at_ms: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct ExploreLiveGridPreview {
    pub bounds_m: [f64; 4],
    pub width: u32,
    pub height: u32,
    pub resolution_m: f64,
    /// 2-bit packed cells (LSB first): 0=unknown, 1=free, 2=occupied, 3=visual_seen_free
    pub cells_b64: String,
    #[serde(default)]
    pub frontiers_xy: Vec<[f64; 2]>,
    #[serde(default)]
    pub path_xy: Vec<[f64; 2]>,
    #[serde(default)]
    pub target_xy: Option<[f64; 2]>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2ExploreProgress {
    pub active: bool,
    #[serde(default)]
    pub resumable: bool,
    pub phase: String,
    pub map_name: Option<String>,
    #[serde(default)]
    pub current_task_id: Option<String>,
    #[serde(default)]
    pub current_goal: Option<String>,
    #[serde(default)]
    pub current_action: Option<String>,
    #[serde(default)]
    pub tasks: Vec<ExploreTaskItem>,
    #[serde(default)]
    pub live_grid: Option<ExploreLiveGridPreview>,
    pub explored_free_cells: usize,
    pub occupied_cells: usize,
    pub frontier_count: usize,
    pub visual_unseen_count: usize,
    pub visited_stations: usize,
    pub detected_objects: usize,
    pub elapsed_s: f64,
    pub fence_bounds_m: [f64; 4], // [min_x, max_x, min_y, max_y]
    pub max_duration_s: u64,
    pub min_battery_pct: u8,
    pub last_event: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2ExploreResumeRequest {
    pub request_id: String,
    #[serde(default)]
    pub from_task_id: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LatestPerceptionOverlay {
    pub stamp_ms: u64,
    pub camera_id: String,
    pub yolo_backend: String,
    pub yolo_infer_ms: f64,
    pub visual_infer_ms: f64,
    pub image_width: u32,
    pub image_height: u32,
    pub objects: Vec<VisualProjectedObject>,
    pub error: Option<String>,
}

/// Low-level SLAM / PNC requests sent from `navi-core` to `x2-sdk-server`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "nav_op", rename_all = "snake_case")]
pub enum X2RuntimeNavCommand {
    StartMapping {
        request_id: String,
        #[serde(default)]
        autonomous: bool,
    },
    StopMapping {
        request_id: String,
        map_name: String,
    },
    Relocalize {
        request_id: String,
        map_id: u64,
        pixel_pose: MapPixelPose,
    },
    PncStart {
        request_id: String,
        task_id: u64,
        map_id: u64,
        target: MapWorldPose,
        radius_m: f64,
        max_forward_speed: f32,
        pnc_mode: u8,
    },
    PncPause {
        request_id: String,
        task_id: u64,
        map_id: u64,
    },
    PncResume {
        request_id: String,
        task_id: u64,
        map_id: u64,
    },
    PncStop {
        request_id: String,
        task_id: Option<u64>,
        map_id: Option<u64>,
    },
    QueryStoredMap {
        request_id: String,
        map_name: String,
    },
    ReleaseOwner {
        request_id: String,
    },
}

// ---------- High-level HTTP / IPC request DTOs for navi-core ----------

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2MappingStartRequest {
    pub request_id: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2MappingStopRequest {
    pub request_id: String,
    pub map_name: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2ExploreStartRequest {
    pub request_id: String,
    pub map_name: String,
    #[serde(default = "default_fence_bounds")]
    pub fence_bounds_m: [f64; 4], // [min_x, max_x, min_y, max_y]
    #[serde(default = "default_explore_duration_s")]
    pub max_duration_s: u64,
    #[serde(default = "default_min_battery_pct")]
    pub min_battery_pct: u8,
    #[serde(default = "default_true")]
    pub enable_object_mapping: bool,
}

fn default_fence_bounds() -> [f64; 4] {
    [-6.0, 6.0, -6.0, 6.0]
}
fn default_explore_duration_s() -> u64 {
    600
}
fn default_min_battery_pct() -> u8 {
    25
}
fn default_true() -> bool {
    true
}

impl X2ExploreStartRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !crate::x2::valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if !valid_map_name(&self.map_name) {
            return Err("invalid_map_name".into());
        }
        let [min_x, max_x, min_y, max_y] = self.fence_bounds_m;
        if !min_x.is_finite()
            || !max_x.is_finite()
            || !min_y.is_finite()
            || !max_y.is_finite()
            || min_x >= max_x
            || min_y >= max_y
            || (max_x - min_x) < 1.0
            || (max_y - min_y) < 1.0
            || (max_x - min_x) > 100.0
            || (max_y - min_y) > 100.0
        {
            return Err("invalid_fence_bounds_m".into());
        }
        if self.max_duration_s < 15 || self.max_duration_s > 3600 {
            return Err("max_duration_s must be in [15, 3600]".into());
        }
        if self.min_battery_pct < 10 || self.min_battery_pct > 95 {
            return Err("min_battery_pct must be in [10, 95]".into());
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2ExploreStopRequest {
    pub request_id: String,
    #[serde(default)]
    pub return_and_save: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2RelocalizeRequest {
    pub request_id: String,
    pub map_id: u64,
    #[serde(default = "default_true")]
    pub use_origin: bool,
    #[serde(default)]
    pub pixel_pose: Option<MapPixelPose>,
}

impl X2RelocalizeRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !crate::x2::valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if self.map_id == 0 {
            return Err("invalid_map_id".into());
        }
        if !self.use_origin {
            let p = self
                .pixel_pose
                .as_ref()
                .ok_or("pixel_pose_required_when_use_origin_false")?;
            p.validate()?;
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2NavigateRequest {
    pub request_id: String,
    pub map_id: u64,
    pub x_m: f64,
    pub y_m: f64,
    #[serde(default)]
    pub yaw_rad: f64,
    #[serde(default = "default_nav_radius")]
    pub radius_m: f64,
    #[serde(default = "default_nav_speed")]
    pub max_speed_m_s: f64,
    #[serde(default)]
    pub pnc_mode: u8,
}

fn default_nav_radius() -> f64 {
    0.35
}
fn default_nav_speed() -> f64 {
    DEFAULT_NAV_MAX_SPEED_M_S
}

impl X2NavigateRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !crate::x2::valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if self.map_id == 0 {
            return Err("invalid_map_id".into());
        }
        if !self.x_m.is_finite()
            || !self.y_m.is_finite()
            || !self.yaw_rad.is_finite()
            || !self.radius_m.is_finite()
            || !self.max_speed_m_s.is_finite()
        {
            return Err("non_finite_nav_target".into());
        }
        if self.radius_m < MIN_NAV_TARGET_RADIUS_M || self.radius_m > 5.0 {
            return Err(format!(
                "radius_m must be in [{MIN_NAV_TARGET_RADIUS_M}, 5.0], got {}",
                self.radius_m
            ));
        }
        if self.max_speed_m_s < 0.1 || self.max_speed_m_s > MAX_ALLOWED_NAV_SPEED_M_S {
            return Err(format!(
                "max_speed_m_s must be in [0.1, {MAX_ALLOWED_NAV_SPEED_M_S}], got {}",
                self.max_speed_m_s
            ));
        }
        if self.pnc_mode > PNC_MODE_NO_PERCEPTION {
            return Err(format!("invalid_pnc_mode:{}", self.pnc_mode));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2NavigateObjectRequest {
    pub request_id: String,
    pub map_id: u64,
    #[serde(default)]
    pub object_id: Option<String>,
    #[serde(default)]
    pub query: Option<String>,
    #[serde(default = "default_nav_radius")]
    pub radius_m: f64,
    #[serde(default = "default_nav_speed")]
    pub max_speed_m_s: f64,
}

impl X2NavigateObjectRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !crate::x2::valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if self.map_id == 0 {
            return Err("invalid_map_id".into());
        }
        if self.object_id.as_deref().unwrap_or("").trim().is_empty()
            && self.query.as_deref().unwrap_or("").trim().is_empty()
        {
            return Err("object_id_or_query_required".into());
        }
        if !self.radius_m.is_finite() || self.radius_m < MIN_NAV_TARGET_RADIUS_M || self.radius_m > 5.0 {
            return Err("invalid_radius_m".into());
        }
        if !self.max_speed_m_s.is_finite()
            || self.max_speed_m_s < 0.1
            || self.max_speed_m_s > MAX_ALLOWED_NAV_SPEED_M_S
        {
            return Err("invalid_max_speed_m_s".into());
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2NavControlRequest {
    pub request_id: String,
}

// ---------- Map & Semantic Object Store DTOs ----------

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MapSummary {
    pub map_id: u64,
    pub map_name: String,
    pub map_version: String,
    pub transform: Option<GridMapTransform>,
    pub has_png: bool,
    pub has_pcd: bool,
    pub has_frame_poses: bool,
    pub has_semantic_objects: bool,
    pub object_count: usize,
    pub is_current_map: bool,
    pub is_localized_map: bool,
    pub image_url: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MapDetail {
    pub summary: MapSummary,
    pub map_dir: String,
    pub pcd_path: Option<String>,
    pub topo: Value,
    pub semantic_manifest: Option<Value>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SemanticObjectObservation {
    pub stamp_sec: f64,
    pub camera_id: String,
    pub base_pose: BaseLinkPose3D,
    pub score: f64,
    pub crop_path: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SemanticObjectRecord {
    pub object_id: String,
    pub map_id: u64,
    pub label: String,
    pub category: String,
    pub attributes: Value,
    pub pos_map: MapWorldPose,
    pub size_m: [f64; 3],
    pub approach_pose: Option<MapWorldPose>,
    pub confidence: f64,
    pub obs_count: u32,
    pub reprojected: bool,
    pub best_crop_path: Option<String>,
    pub crop_url: String,
    pub updated_at_ms: u64,
}

// ---------- Visual-Runner & YOLO-Runner IPC DTOs ----------

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Detection2D {
    pub label: String,
    #[serde(default)]
    pub category: String,
    /// `[x1, y1, x2, y2]` either in image pixels (`normalized == false`) or `0..=1000` (`normalized == true`).
    pub bbox_xyxy: [f64; 4],
    #[serde(default)]
    pub normalized: bool,
    pub score: f64,
    #[serde(default)]
    pub attributes: Value,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct YoloDetectRequest {
    pub request_id: String,
    pub camera_id: String,
    pub image_jpeg_b64: String,
    #[serde(default)]
    pub prompt_hint: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct YoloDetectResponse {
    pub ok: bool,
    pub backend: String,
    pub infer_ms: f64,
    pub detections: Vec<Detection2D>,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct YoloServiceStatus {
    pub connected: bool,
    pub backend: String,
    pub engine_loaded: bool,
    pub engine_path: Option<String>,
    pub remote_vlm_configured: bool,
    pub detect_count: u64,
    pub last_infer_ms: Option<f64>,
    pub last_error: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VisualProjectRequest {
    pub request_id: String,
    pub camera_id: String,
    pub head_q: [f64; 2],
    pub detections: Vec<Detection2D>,
    #[serde(default)]
    pub image_width: Option<u32>,
    #[serde(default)]
    pub image_height: Option<u32>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VisualProjectedObject {
    pub detection: Detection2D,
    pub base_pose: BaseLinkPose3D,
    pub depth_m: f64,
    pub source: String, // "stereo_lidar_fused" | "lidar_ray_cone" | "rgbd_depth" | "stereo_only"
    pub confidence: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VisualProjectResponse {
    pub ok: bool,
    pub infer_ms: f64,
    pub objects: Vec<VisualProjectedObject>,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct VisualServiceStatus {
    pub connected: bool,
    pub backend: String,
    pub stereo_http_listen: Option<String>,
    pub shim_exists: bool,
    pub shim_loaded: bool,
    pub engine_exists: bool,
    pub engine_loaded: bool,
    pub engine_path: Option<String>,
    pub infer_count: u64,
    pub project_count: u64,
    pub last_infer_ms: Option<f64>,
    pub last_error: Option<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct X2NaviSnapshot {
    pub schema: String,
    pub connected: bool,
    pub state: X2NavState,
    pub slam: X2SlamTelemetry,
    pub nav: X2NavRuntimeTelemetry,
    pub explore: X2ExploreProgress,
    pub active_map_id: Option<u64>,
    pub active_map_name: Option<String>,
    pub stored_map_count: usize,
    pub current_semantic_object_count: usize,
    pub visual_service: VisualServiceStatus,
    pub yolo_service: YoloServiceStatus,
    #[serde(default)]
    pub vln_service: crate::vln::VlnServiceStatus,
    #[serde(default)]
    pub vln_progress: Option<crate::vln::VlnNavigationProgress>,
    #[serde(default)]
    pub latest_perception: Option<LatestPerceptionOverlay>,
    pub blockers: Vec<String>,
    pub faults: Vec<crate::x2::X2FaultEntry>,
    pub snapshot_mono_ms: u64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_map_transform_matches_real_x2_tmp1_map() {
        // Real on-device Tmp1 (1797853597084): ppm=20, origin=(200,200), size=400x400, yaml origin=[-10, 10]
        let tf = GridMapTransform::from_ppm(20.0, 200.0, 200.0, 400, 400).unwrap();
        let top_left = tf.pixel_to_world(MapPixelPose {
            u: 0.0,
            v: 0.0,
            yaw_rad: 0.0,
        });
        assert!((top_left.x_m - (-10.0)).abs() < 1e-9);
        assert!((top_left.y_m - 10.0).abs() < 1e-9);

        let origin_world = tf.pixel_to_world(MapPixelPose {
            u: 200.0,
            v: 200.0,
            yaw_rad: 0.5,
        });
        assert!(origin_world.x_m.abs() < 1e-9);
        assert!(origin_world.y_m.abs() < 1e-9);

        let roundtrip = tf.world_to_pixel(MapWorldPose {
            x_m: 1.5,
            y_m: -2.25,
            z_m: 0.0,
            yaw_rad: 1.0,
        });
        assert!((roundtrip.u - 230.0).abs() < 1e-9);
        assert!((roundtrip.v - 245.0).abs() < 1e-9);
    }

    #[test]
    fn grid_map_transform_rejects_resolution_mismatch() {
        let bad = GridMapTransform {
            pixels_per_meter: 20.0,
            meters_per_pixel: 0.10,
            origin_u: 100.0,
            origin_v: 100.0,
            width: 200,
            height: 200,
        };
        assert!(bad.validate().is_err());
    }

    #[test]
    fn nav_request_validation_enforces_radius_and_speed() {
        let bad_radius = X2NavigateRequest {
            request_id: "nav-1".into(),
            map_id: 1797853597084,
            x_m: 1.0,
            y_m: 0.0,
            yaw_rad: 0.0,
            radius_m: 0.1,
            max_speed_m_s: 0.5,
            pnc_mode: 0,
        };
        assert!(bad_radius.validate().is_err());

        let ok = X2NavigateRequest {
            radius_m: 0.3,
            ..bad_radius
        };
        assert!(ok.validate().is_ok());
    }
}

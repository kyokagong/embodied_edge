//! Shared contracts, safety limits, commands, and telemetry DTOs for Lingxi X2 Phase 1.
//! All receive timestamps and ages are measured against local host CLOCK_MONOTONIC.
use serde::{Deserialize, Serialize};

pub const CONTRACT: &str = "x2-passthrough-v1";
pub const RUNTIME_SCHEMA: &str = "embodied.x2.runtime/v1";
pub const RUNTIME_SNAPSHOT_SCHEMA: &str = "embodied.x2.runtime_snapshot/v1";
pub const POLICY_CONFIG_SCHEMA: &str = "embodied.x2.passthrough_policy/v1";
pub const POLICY_SNAPSHOT_SCHEMA: &str = "embodied.x2.policy_snapshot/v1";

pub const INPUT_SOURCE_NAME: &str = "embodied_edge.x2";
pub const INPUT_SOURCE_PRIORITY: u32 = 55;
pub const INPUT_SOURCE_TIMEOUT_MS: u32 = 1000;
pub const EXTERNAL_PREEMPT_SOURCES: [&str; 3] = ["rc", "app_proxy", "linkswarm"];

pub const JOINT_IMU_STALE_MS: u64 = 300;
pub const MC_STALE_MS: u64 = 500;
pub const SM_STALE_MS: u64 = 2000;
pub const PMU_HDS_STALE_MS: u64 = 3000;

pub const LOCOMOTION_DEADMAN_MS: u64 = 300;
pub const LOCOMOTION_TTL_DEFAULT_MS: u64 = 300;
pub const LOCOMOTION_TTL_MAX_MS: u64 = 500;
pub const DEFAULT_MAX_ARM_VEL_RAD_S: f64 = 0.5;
pub const MAX_ALLOWED_ARM_VEL_RAD_S: f64 = 1.5;
pub const DEFAULT_MAX_CLAW_VEL_PER_S: f64 = 1.5;
pub const MAX_SEQUENCE_FRAMES: usize = 1500;

pub const HAND_TYPE_NONE: u8 = 0;
pub const HAND_TYPE_NIMBLE: u8 = 1;
pub const HAND_TYPE_OMNIPICKER_CLAW: u8 = 2;

pub const MC_ACTION_STATUS_RUNNING: i32 = 100;
pub const MC_FSM_STABLE: u32 = 2;
pub const MC_FSM_SAFE: u32 = 4;
pub const MC_BODY_STAND: i32 = 1;
pub const MC_BODY_FALLING: i32 = 6;

pub const ARM_JOINT_NAMES: [&str; 14] = [
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_yaw_joint",
    "left_wrist_pitch_joint",
    "left_wrist_roll_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
];

/// Exact URDF limits extracted from X2_URDF-v1.3.0/x2_ultra.urdf (radians).
pub const ARM_URDF_LIMITS: [(f64, f64); 14] = [
    (-3.08, 2.04),   // left_shoulder_pitch_joint
    (-0.061, 2.993), // left_shoulder_roll_joint
    (-2.556, 2.556), // left_shoulder_yaw_joint
    (-2.3556, 0.0),  // left_elbow_joint
    (-2.556, 2.556), // left_wrist_yaw_joint
    (-0.558, 0.558), // left_wrist_pitch_joint
    (-1.571, 0.724), // left_wrist_roll_joint
    (-3.08, 2.04),   // right_shoulder_pitch_joint
    (-2.993, 0.061), // right_shoulder_roll_joint
    (-2.556, 2.556), // right_shoulder_yaw_joint
    (-2.3556, 0.0),  // right_elbow_joint
    (-2.556, 2.556), // right_wrist_yaw_joint
    (-0.558, 0.558), // right_wrist_pitch_joint
    (-0.724, 1.571), // right_wrist_roll_joint
];

pub const LEG_JOINT_NAMES: [&str; 12] = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
];

pub const WAIST_JOINT_NAMES: [&str; 3] = [
    "waist_yaw_joint",
    "waist_pitch_joint",
    "waist_roll_joint",
];

pub const HEAD_JOINT_NAMES: [&str; 2] = ["head_yaw_joint", "head_pitch_joint"];

pub const HEAD_URDF_LIMITS: [(f64, f64); 2] = [(-0.366, 0.366), (-0.3838, 0.3838)];

pub const CLAW_JOINT_NAMES: [&str; 2] = ["left_claw_joint", "right_claw_joint"];

/// Natural standing arm baseline observed on X220026C3Z0041 (v1.1.4).
pub const STOW_ARM_POSE: [f64; 14] = [
    0.40, 0.00, 0.00, -1.16, 0.00, 0.00, 0.00, 0.40, 0.00, 0.00, -1.16, 0.00, 0.00, 0.00,
];

/// Waist-to-chest retracted-elbow horizontal ready-pick neutral posture strictly inside URDF limits.
/// Elbows stay tucked at waist sides (x≈-0.01m), wrists sit above tabletop/box height (z≈0.30m),
/// and OmniPickers + wrist D405 point horizontally forward (TCP x≈0.34m, z≈0.32m) for direct front grasp.
pub const READY_PICK_ARM_POSE: [f64; 14] = [
    0.15, 0.22, 0.00, -2.22, 0.00, 0.35, 0.00, 0.15, -0.22, 0.00, -2.22, 0.00, 0.35, 0.00,
];

pub const VISION_STREAM_IDS: [&str; 8] = [
    "rgbd_rgb",
    "front_center",
    "rear",
    "stereo_left",
    "stereo_right",
    "wrist_left_rgb",
    "wrist_right_rgb",
    "rgbd_depth_color",
];

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpeedBound {
    pub min: f64,
    pub max: f64,
}

impl SpeedBound {
    pub fn intersect(self, other: Self) -> Self {
        let min = self.min.max(other.min);
        let max = self.max.min(other.max);
        if min > max {
            Self { min: 0.0, max: 0.0 }
        } else {
            Self { min, max }
        }
    }

    pub fn clamp(self, value: f64) -> f64 {
        if !value.is_finite() {
            return 0.0;
        }
        value.clamp(self.min, self.max)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpeedBounds {
    pub forward: SpeedBound,
    pub lateral: SpeedBound,
    pub angular: SpeedBound,
}

impl Default for SpeedBounds {
    fn default() -> Self {
        Self {
            forward: SpeedBound {
                min: -0.4,
                max: 0.4,
            },
            lateral: SpeedBound {
                min: -0.6,
                max: 0.6,
            },
            angular: SpeedBound {
                min: -0.9,
                max: 0.9,
            },
        }
    }
}

impl SpeedBounds {
    pub fn intersect(self, other: Self) -> Self {
        Self {
            forward: self.forward.intersect(other.forward),
            lateral: self.lateral.intersect(other.lateral),
            angular: self.angular.intersect(other.angular),
        }
    }

    pub fn clamp(self, vx: f64, vy: f64, wz: f64) -> (f64, f64, f64) {
        (
            self.forward.clamp(vx),
            self.lateral.clamp(vy),
            self.angular.clamp(wz),
        )
    }
}

pub fn clamp_arm_pos(pos: &[f64; 14], limits: &[(f64, f64); 14]) -> [f64; 14] {
    std::array::from_fn(|i| {
        let (lo, hi) = limits[i];
        let v = pos[i];
        if v.is_finite() {
            v.clamp(lo, hi)
        } else {
            0.0f64.clamp(lo, hi)
        }
    })
}

pub fn validate_arm_pos(pos: &[f64; 14], limits: &[(f64, f64); 14]) -> Result<(), String> {
    for (i, &v) in pos.iter().enumerate() {
        if !v.is_finite() {
            return Err(format!("arm_pos[{i}] ({}) is non-finite", ARM_JOINT_NAMES[i]));
        }
        let (lo, hi) = limits[i];
        if v < lo || v > hi {
            return Err(format!(
                "arm_pos[{i}] ({})={v:.4} out of URDF bounds [{lo:.4}, {hi:.4}]",
                ARM_JOINT_NAMES[i]
            ));
        }
    }
    Ok(())
}

pub fn validate_head_pos(pos: &[f64; 2]) -> Result<(), String> {
    for (i, &v) in pos.iter().enumerate() {
        if !v.is_finite() {
            return Err(format!("head_pos[{i}] is non-finite"));
        }
        let (lo, hi) = HEAD_URDF_LIMITS[i];
        if v < lo || v > hi {
            return Err(format!(
                "head_pos[{i}] ({})={v:.4} out of URDF bounds [{lo:.4}, {hi:.4}]",
                HEAD_JOINT_NAMES[i]
            ));
        }
    }
    Ok(())
}

pub fn validate_claw(name: &str, v: f64) -> Result<(), String> {
    if !v.is_finite() || !(0.0..=1.0).contains(&v) {
        return Err(format!("{name} must be finite in [0.0, 1.0], got {v}"));
    }
    Ok(())
}

pub fn valid_request_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 128
        && id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"-_:.".contains(&b))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum X2Mode {
    Stand,
    UpperBody,
    HeadOnly,
}

impl X2Mode {
    pub fn aimdk_action_desc(self) -> &'static str {
        match self {
            Self::Stand => "STAND_DEFAULT",
            Self::UpperBody => "UPPERBODY_REMOTE_SPLIT",
            Self::HeadOnly => "HEAD_ONLY",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum X2RuntimeState {
    ReadOnly,
    IdleStand,
    Locomotion,
    TransitionToUpper,
    UpperBodyActive,
    TransitionToHead,
    HeadOnly,
    StoppingToStand,
    FaultBlocked,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopState {
    Idle,
    Stopping,
    StoodStable,
    StopFailed,
    ReadOnly,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum X2UpperBodyPreset {
    Hold,
    Stow,
    ReadyPick,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2ModeRequest {
    pub request_id: String,
    pub mode: X2Mode,
}

impl X2ModeRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2LocomotionRequest {
    pub request_id: String,
    pub vx_m_s: f64,
    pub vy_m_s: f64,
    pub wz_rad_s: f64,
    #[serde(default = "default_locomotion_ttl")]
    pub ttl_ms: u64,
}

fn default_locomotion_ttl() -> u64 {
    LOCOMOTION_TTL_DEFAULT_MS
}

impl X2LocomotionRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if !self.vx_m_s.is_finite() || !self.vy_m_s.is_finite() || !self.wz_rad_s.is_finite() {
            return Err("non_finite_velocity".into());
        }
        if self.ttl_ms == 0 || self.ttl_ms > LOCOMOTION_TTL_MAX_MS {
            return Err(format!(
                "ttl_ms must be in 1..={LOCOMOTION_TTL_MAX_MS}, got {}",
                self.ttl_ms
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2UpperBodyTargetRequest {
    pub request_id: String,
    #[serde(default)]
    pub arm_pos: Option<[f64; 14]>,
    #[serde(default)]
    pub head_pos: Option<[f64; 2]>,
    #[serde(default)]
    pub left_claw: Option<f64>,
    #[serde(default)]
    pub right_claw: Option<f64>,
    #[serde(default)]
    pub preset: Option<X2UpperBodyPreset>,
    #[serde(default)]
    pub max_vel_rad_s: Option<f64>,
}

impl X2UpperBodyTargetRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if self.arm_pos.is_none()
            && self.head_pos.is_none()
            && self.left_claw.is_none()
            && self.right_claw.is_none()
            && self.preset.is_none()
        {
            return Err("empty_upper_body_target".into());
        }
        if let Some(arm) = &self.arm_pos {
            validate_arm_pos(arm, &ARM_URDF_LIMITS)?;
        }
        if let Some(head) = &self.head_pos {
            validate_head_pos(head)?;
        }
        if let Some(left) = self.left_claw {
            validate_claw("left_claw", left)?;
        }
        if let Some(right) = self.right_claw {
            validate_claw("right_claw", right)?;
        }
        if let Some(vel) = self.max_vel_rad_s {
            if !vel.is_finite() || vel <= 0.0 || vel > MAX_ALLOWED_ARM_VEL_RAD_S {
                return Err(format!(
                    "max_vel_rad_s must be in (0.0, {MAX_ALLOWED_ARM_VEL_RAD_S}], got {vel}"
                ));
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2ManipulationFrame {
    #[serde(default)]
    pub t_s: Option<f64>,
    #[serde(default)]
    pub arm_pos: Option<[f64; 14]>,
    #[serde(default)]
    pub left_claw: Option<f64>,
    #[serde(default)]
    pub right_claw: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2ManipulationSequenceRequest {
    pub request_id: String,
    pub task_id: String,
    pub fps: f64,
    pub frames: Vec<X2ManipulationFrame>,
    #[serde(default)]
    pub max_vel_rad_s: Option<f64>,
}

impl X2ManipulationSequenceRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !valid_request_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if !valid_request_id(&self.task_id) {
            return Err("invalid_task_id".into());
        }
        if !self.fps.is_finite() || !(1.0..=50.0).contains(&self.fps) {
            return Err(format!("fps must be in [1.0, 50.0], got {}", self.fps));
        }
        if self.frames.is_empty() || self.frames.len() > MAX_SEQUENCE_FRAMES {
            return Err(format!(
                "frames length must be in 1..={MAX_SEQUENCE_FRAMES}, got {}",
                self.frames.len()
            ));
        }
        if let Some(vel) = self.max_vel_rad_s {
            if !vel.is_finite() || vel <= 0.0 || vel > MAX_ALLOWED_ARM_VEL_RAD_S {
                return Err(format!(
                    "max_vel_rad_s must be in (0.0, {MAX_ALLOWED_ARM_VEL_RAD_S}], got {vel}"
                ));
            }
        }
        let mut prev_t: Option<f64> = None;
        for (idx, frame) in self.frames.iter().enumerate() {
            if let Some(t) = frame.t_s {
                if !t.is_finite() || t < 0.0 {
                    return Err(format!("frame[{idx}].t_s must be finite >= 0"));
                }
                if let Some(prev) = prev_t {
                    if t <= prev {
                        return Err(format!(
                            "frame[{idx}].t_s ({t}) must be strictly monotonic (> {prev})"
                        ));
                    }
                }
                prev_t = Some(t);
            }
            if frame.arm_pos.is_none() && frame.left_claw.is_none() && frame.right_claw.is_none() {
                return Err(format!("frame[{idx}] has no arm or claw targets"));
            }
            if let Some(arm) = &frame.arm_pos {
                validate_arm_pos(arm, &ARM_URDF_LIMITS)
                    .map_err(|e| format!("frame[{idx}]: {e}"))?;
            }
            if let Some(left) = frame.left_claw {
                validate_claw("left_claw", left).map_err(|e| format!("frame[{idx}]: {e}"))?;
            }
            if let Some(right) = frame.right_claw {
                validate_claw("right_claw", right).map_err(|e| format!("frame[{idx}]: {e}"))?;
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", content = "parameters", rename_all = "snake_case")]
pub enum X2Command {
    SetMode(X2ModeRequest),
    Locomotion(X2LocomotionRequest),
    UpperBodyTarget(X2UpperBodyTargetRequest),
    ManipulationSequence(X2ManipulationSequenceRequest),
    Nav(crate::x2_nav::X2RuntimeNavCommand),
    StopAndStand {
        request_id: String,
        #[serde(default)]
        reason: Option<String>,
    },
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2JointTelemetry {
    pub group: String,
    pub name: String,
    pub requested: Option<f64>,
    pub published: Option<f64>,
    pub feedback: Option<f64>,
    pub velocity: Option<f64>,
    pub effort: Option<f64>,
    #[serde(default)]
    pub motor_temp: Option<u8>,
    #[serde(default)]
    pub board_temp: Option<u8>,
    #[serde(default)]
    pub mcu_temp: Option<u8>,
    #[serde(default)]
    pub vbus: Option<u8>,
    pub error_code: i32,
    pub state: Option<i32>,
    pub age_ms: Option<u64>,
    pub stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2ImuTelemetry {
    pub name: String,
    pub topic: String,
    pub ori_xyzw: Option<[f64; 4]>,
    pub rpy_deg: Option<[f64; 3]>,
    pub angular_vel: Option<[f64; 3]>,
    pub linear_acc: Option<[f64; 3]>,
    pub age_ms: Option<u64>,
    pub stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2McTelemetry {
    pub action_desc: String,
    pub action_status: i32,
    pub fsm_state: u32,
    pub body_status: i32,
    pub input_source_name: String,
    pub input_source_priority: u32,
    pub input_source_timeout_ms: u32,
    pub left_hand_status: i32,
    pub right_hand_status: i32,
    pub left_hand_type: u8,
    pub right_hand_type: u8,
    pub speed_mode: i32,
    pub speed_bounds: Option<SpeedBounds>,
    pub age_ms: Option<u64>,
    pub stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2SystemTelemetry {
    pub cur_state: String,
    pub cur_status: i32,
    pub age_ms: Option<u64>,
    pub stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2PmuTelemetry {
    pub battery_pct: Option<u8>,
    pub battery_voltage: Option<f64>,
    pub battery_current: Option<f64>,
    pub battery_temp: Option<f64>,
    pub pmu_temp: Option<f64>,
    pub orin_voltage: Option<f64>,
    pub orin_current: Option<f64>,
    pub age_ms: Option<u64>,
    pub stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2HdsAlert {
    pub code: String,
    pub timestamp: u64,
    pub first_timestamp: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2HdsTelemetry {
    pub alerts: Vec<X2HdsAlert>,
    pub fatal_active: bool,
    pub age_ms: Option<u64>,
    pub stale: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2DepthStats {
    pub center_m: Option<f64>,
    pub min_valid_m: Option<f64>,
    pub valid_ratio: Option<f64>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2VisionStreamHealth {
    pub id: String,
    pub label: String,
    pub topic: String,
    pub fps: f64,
    pub age_ms: Option<u64>,
    pub stale: bool,
    pub seq: u64,
    pub width: Option<u32>,
    pub height: Option<u32>,
    pub bytes: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub depth_stats: Option<X2DepthStats>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2LidarNearest {
    pub front: Option<f64>,
    pub rear: Option<f64>,
    pub left: Option<f64>,
    pub right: Option<f64>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2LidarHealth {
    pub topic: String,
    pub fps: f64,
    pub age_ms: Option<u64>,
    pub stale: bool,
    pub seq: u64,
    pub raw_points: usize,
    pub bev_points: usize,
    pub nearest_m: X2LidarNearest,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct X2FaultEntry {
    pub source: String,
    pub code: String,
    pub message: String,
    pub hint: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct X2VelocityCommandState {
    pub requested: [f64; 3],
    pub published: [f64; 3],
    pub active: bool,
    pub deadman_remaining_ms: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct X2RuntimeSnapshot {
    pub schema: String,
    pub robot_family: String,
    pub robot_sn: String,
    pub sku: String,
    pub firmware_version: String,
    pub runtime_session: String,
    pub runtime_read_only: bool,
    pub writable: bool,
    pub state: X2RuntimeState,
    #[serde(default)]
    pub motion_owner: crate::x2_nav::MotionOwner,
    pub execution_epoch: u64,
    pub input_source_registered: bool,
    pub input_source_name: String,
    pub input_source_priority: u32,
    pub preempted_by_external_source: Option<String>,
    pub stop_state: StopState,
    pub stop_error: Option<String>,
    pub published_velocity_count: u64,
    pub published_upper_body_count: u64,
    pub velocity: X2VelocityCommandState,
    pub effective_speed_bounds: SpeedBounds,
    pub config_speed_bounds: SpeedBounds,
    pub ros2_connected: bool,
    pub media_connected: bool,
    pub mc: X2McTelemetry,
    pub system: X2SystemTelemetry,
    pub pmu: X2PmuTelemetry,
    pub hds: X2HdsTelemetry,
    pub joints: Vec<X2JointTelemetry>,
    pub imu: Vec<X2ImuTelemetry>,
    pub vision: Vec<X2VisionStreamHealth>,
    pub lidar: X2LidarHealth,
    #[serde(default)]
    pub slam: crate::x2_nav::X2SlamTelemetry,
    #[serde(default)]
    pub nav: crate::x2_nav::X2NavRuntimeTelemetry,
    pub blockers: Vec<String>,
    pub faults: Vec<X2FaultEntry>,
    pub error: Option<String>,
    pub snapshot_mono_ms: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct X2PolicyServiceStatus {
    pub connected: bool,
    pub mode: String,
    pub model_loaded: bool,
    pub warmup_completed: bool,
    pub loaded_policy: Option<String>,
    pub instance_id: Option<String>,
    pub pid: Option<u32>,
    pub engine: String,
    pub contract: String,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct X2ActiveTask {
    pub task_id: String,
    pub kind: String,
    pub status: String,
    pub frame: Option<usize>,
    pub total_frames: Option<usize>,
    pub generation: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct X2PolicySnapshot {
    pub schema: String,
    pub robot_family: String,
    pub generation: u64,
    pub phase: String,
    pub policy_service: X2PolicyServiceStatus,
    pub active_task: Option<X2ActiveTask>,
    pub runtime_connected: bool,
    pub runtime_read_only: bool,
    pub execution_available: bool,
    pub runtime: Option<X2RuntimeSnapshot>,
    pub blockers: Vec<String>,
    pub faults: Vec<X2FaultEntry>,
    pub log_status: serde_json::Value,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speed_bounds_intersection_respects_tighter_cap() {
        let cfg = SpeedBounds::default();
        let live = SpeedBounds {
            forward: SpeedBound {
                min: -1.0,
                max: 0.8,
            },
            lateral: SpeedBound {
                min: -0.3,
                max: 1.0,
            },
            angular: SpeedBound {
                min: -1.0,
                max: 0.25,
            },
        };
        let eff = cfg.intersect(live);
        assert_eq!(eff.forward, SpeedBound { min: -0.4, max: 0.4 });
        assert_eq!(eff.lateral, SpeedBound { min: -0.3, max: 0.6 });
        assert_eq!(eff.angular, SpeedBound { min: -0.9, max: 0.25 });
        assert_eq!(eff.clamp(0.9, -0.5, 0.9), (0.4, -0.3, 0.25));
    }

    #[test]
    fn stow_and_ready_pick_presets_are_within_urdf_limits() {
        assert!(validate_arm_pos(&STOW_ARM_POSE, &ARM_URDF_LIMITS).is_ok());
        assert!(validate_arm_pos(&READY_PICK_ARM_POSE, &ARM_URDF_LIMITS).is_ok());
    }

    #[test]
    fn sequence_validation_rejects_non_monotonic_and_out_of_bounds() {
        let bad_mono = X2ManipulationSequenceRequest {
            request_id: "req-1".into(),
            task_id: "task-1".into(),
            fps: 10.0,
            max_vel_rad_s: None,
            frames: vec![
                X2ManipulationFrame {
                    t_s: Some(0.2),
                    arm_pos: None,
                    left_claw: Some(0.5),
                    right_claw: None,
                },
                X2ManipulationFrame {
                    t_s: Some(0.2),
                    arm_pos: None,
                    left_claw: Some(0.6),
                    right_claw: None,
                },
            ],
        };
        assert!(bad_mono.validate().is_err());

        let mut bad_arm = STOW_ARM_POSE;
        bad_arm[3] = 0.5; // left_elbow_joint upper limit is 0.0
        let bad_bounds = X2ManipulationSequenceRequest {
            request_id: "req-2".into(),
            task_id: "task-2".into(),
            fps: 10.0,
            max_vel_rad_s: None,
            frames: vec![X2ManipulationFrame {
                t_s: Some(0.1),
                arm_pos: Some(bad_arm),
                left_claw: None,
                right_claw: None,
            }],
        };
        assert!(bad_bounds.validate().is_err());
    }

    #[test]
    fn locomotion_validation_enforces_ttl_and_finite() {
        let ok = X2LocomotionRequest {
            request_id: "loc-1".into(),
            vx_m_s: 0.2,
            vy_m_s: 0.0,
            wz_rad_s: 0.1,
            ttl_ms: 300,
        };
        assert!(ok.validate().is_ok());

        let too_long = X2LocomotionRequest {
            ttl_ms: 600,
            ..ok.clone()
        };
        assert!(too_long.validate().is_err());

        let nan_vel = X2LocomotionRequest {
            vx_m_s: f64::NAN,
            ..ok
        };
        assert!(nan_vel.validate().is_err());
    }
}

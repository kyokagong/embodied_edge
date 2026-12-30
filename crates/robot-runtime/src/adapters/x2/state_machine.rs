//! Deterministic state machine, fail-closed safety gates, bounds/URDF clamping,
//! bumpless transfer, dead-man switch, and 6-step StopAndStand convergence for Lingxi X2.
use edge_core::{x2::*, x2_nav::*};
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const CONTROL_DT_S: f64 = 0.02; // 50 Hz
pub const ZERO_VEL_TAIL_FRAMES: u32 = 10; // 200 ms at 50 Hz
pub const UPPER_STOP_SETTLE_MS: u64 = 1150; // > AimDK 1000ms input_source_timeout_ms so upper_body stream expires cleanly before STAND_DEFAULT
pub const STOP_CONVERGENCE_TIMEOUT_MS: u64 = 12000;
pub const STOP_RETRY_INTERVAL_MS: u64 = 300;
pub const MODE_TRANSITION_TIMEOUT_MS: u64 = 4000;
pub const IPC_LOCOMOTION_WATCHDOG_MS: u64 = 300;
pub const IPC_UPPER_WATCHDOG_MS: u64 = 1500;
/// Grace window for AimDK MC to switch from a sticky timed-out external source (`app_proxy`/`rc`)
/// to `embodied_edge.x2` after we register and publish non-zero velocity.
pub const SOURCE_TAKEOVER_GRACE_MS: u64 = 1200;
/// Cooldown duration after confirmed active external preemption before commands may retry takeover.
pub const ACTIVE_PREEMPT_COOLDOWN_MS: u64 = 1500;

/// AimDK SetMcAction transient busy codes that allow bounded retry during StopAndStand.
pub fn is_retryable_mc_busy(code: i64) -> bool {
    matches!(code, 8 | 9 | 102)
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawJoint {
    pub name: String,
    pub position: f64,
    #[serde(default)]
    pub velocity: f64,
    #[serde(default)]
    pub effort: f64,
    #[serde(default)]
    pub error_code: i32,
    #[serde(default)]
    pub state: Option<i32>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawJointGroup {
    pub received_mono_ms: u64,
    pub joints: Vec<RawJoint>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawHandGroup {
    pub received_mono_ms: u64,
    pub left_hand_type: u8,
    pub right_hand_type: u8,
    pub left_hands: Vec<RawJoint>,
    pub right_hands: Vec<RawJoint>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawImu {
    pub received_mono_ms: u64,
    pub ori_xyzw: [f64; 4],
    pub angular_vel: [f64; 3],
    pub linear_acc: [f64; 3],
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawMcState {
    pub received_mono_ms: u64,
    pub action_desc: String,
    pub action_status: i32,
    pub fsm_state: u32,
    pub body_status: i32,
    pub input_source_name: String,
    pub input_source_priority: u32,
    pub input_source_timeout_ms: u32,
    pub left_hand_status: i32,
    pub right_hand_status: i32,
    pub speed_mode: i32,
    pub speed_bounds: Option<SpeedBounds>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawSmState {
    pub received_mono_ms: u64,
    pub cur_state: String,
    pub cur_status: i32,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawPmuState {
    pub received_mono_ms: u64,
    pub battery_pct: Option<u8>,
    pub battery_voltage: Option<f64>,
    pub battery_current: Option<f64>,
    pub battery_temp: Option<f64>,
    pub pmu_temp: Option<f64>,
    pub orin_voltage: Option<f64>,
    pub orin_current: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawHdsState {
    pub received_mono_ms: u64,
    pub alerts: Vec<X2HdsAlert>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawJointTemp {
    pub name: String,
    pub motor_temp: u8,
    #[serde(default)]
    pub board_temp: u8,
    #[serde(default)]
    pub mcu_temp: u8,
    #[serde(default)]
    pub vbus: u8,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawJointTempGroup {
    pub received_mono_ms: u64,
    pub joints: Vec<RawJointTemp>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawTaskMasterState {
    pub received_mono_ms: u64,
    pub main_state: u8,
    pub sub_state: u8,
    pub slam_state: u8,
    pub loc_map_id: u64,
    pub loc_map_name: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawOdometry {
    pub received_mono_ms: u64,
    pub pose: MapWorldPose,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RawPncResponse {
    pub received_mono_ms: u64,
    pub task_type: u8,
    pub task_id: u64,
    pub map_id: u64,
    pub task_status: u8,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RosTelemetryFrame {
    #[serde(default)]
    pub arm: Option<RawJointGroup>,
    #[serde(default)]
    pub leg: Option<RawJointGroup>,
    #[serde(default)]
    pub waist: Option<RawJointGroup>,
    #[serde(default)]
    pub head: Option<RawJointGroup>,
    #[serde(default)]
    pub hand: Option<RawHandGroup>,
    #[serde(default)]
    pub temp_ddcu: Option<RawJointTempGroup>,
    #[serde(default)]
    pub temp_udcu: Option<RawJointTempGroup>,
    #[serde(default)]
    pub imu_torso: Option<RawImu>,
    #[serde(default)]
    pub imu_chest: Option<RawImu>,
    #[serde(default)]
    pub mc: Option<RawMcState>,
    #[serde(default)]
    pub sm: Option<RawSmState>,
    #[serde(default)]
    pub pmu: Option<RawPmuState>,
    #[serde(default)]
    pub hds: Option<RawHdsState>,
    #[serde(default)]
    pub task_master: Option<RawTaskMasterState>,
    #[serde(default)]
    pub lidar_odom: Option<RawOdometry>,
    #[serde(default)]
    pub mapping_odom: Option<RawOdometry>,
    #[serde(default)]
    pub pnc_response: Option<RawPncResponse>,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RosAction {
    RegisterInputSource {
        req_id: u64,
        name: String,
        priority: u32,
        timeout_ms: u32,
    },
    SetInputSourceEnabled {
        req_id: u64,
        name: String,
        priority: u32,
        timeout_ms: u32,
        enable: bool,
    },
    SetMcAction {
        req_id: u64,
        source: String,
        action_desc: String,
    },
    PubVelocity {
        source: String,
        forward_velocity: f64,
        lateral_velocity: f64,
        angular_velocity: f64,
    },
    PubUpperBody {
        source: String,
        hand_sub_mode: u8,
        head_pos: [f64; 2],
        arm_pos: [f64; 14],
        hand_pos: Vec<f64>,
    },
    PubIntegratedCommand {
        data: String,
    },
    PubRelocalizationPose {
        u: f64,
        v: f64,
        yaw_rad: f64,
    },
    PubPncTaskRequest {
        task_type: u8,
        task_request: u8,
        pnc_mode: u8,
        task_id: u64,
        map_id: u64,
        target: MapWorldPose,
        radius_m: f64,
        max_forward_speed: f32,
    },
    QueryStoredMap {
        req_id: u64,
        map_name: String,
    },
}

#[derive(Clone, Debug, Deserialize)]
pub struct ServiceResult {
    pub op: String,
    pub req_id: u64,
    pub ok: bool,
    pub code: i64,
    pub status: i32,
    #[serde(default)]
    pub message: String,
    #[serde(default)]
    pub payload: Option<Value>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StopPhase {
    ZeroTail { remaining_frames: u32 },
    WaitSettle { until_ms: u64 },
    RequestStand { next_retry_ms: u64, inflight_req_id: Option<u64> },
    WaitStable,
}

pub struct X2StateMachine {
    pub writable: bool,
    pub robot_sn: String,
    pub sku: String,
    pub firmware_version: String,
    pub runtime_session: String,
    pub config_speed_bounds: SpeedBounds,
    pub arm_limits: [(f64, f64); 14],
    pub default_max_arm_vel_rad_s: f64,
    pub default_max_claw_vel_per_s: f64,

    pub state: X2RuntimeState,
    pub motion_owner: MotionOwner,
    pub execution_epoch: u64,
    pub input_source_registered: bool,
    pub input_source_inflight: Option<u64>,
    pub input_source_disabled_for_pnc: bool,
    mc_source_acquired: bool,
    takeover_started_ms: Option<u64>,
    active_preempt_source: Option<String>,
    active_preempt_until_ms: u64,
    pub stop_state: StopState,
    pub stop_error: Option<String>,
    pub published_velocity_count: u64,
    pub published_upper_body_count: u64,

    // Latest sensor cache
    pub telemetry: RosTelemetryFrame,
    pub ros2_last_rx_ms: Option<u64>,
    pub media_connected: bool,
    pub vision_health: Vec<X2VisionStreamHealth>,
    pub lidar_health: X2LidarHealth,

    // Locomotion state
    vel_requested: [f64; 3],
    vel_published: [f64; 3],
    locomotion_deadline_ms: u64,
    zero_vel_tail_remaining: u32,
    last_ipc_activity_ms: u64,

    // Upper body & head state
    upper_requested_arm: [f64; 14],
    upper_published_arm: [f64; 14],
    upper_requested_claw: [f64; 2],
    upper_published_claw: [f64; 2],
    upper_requested_head: [f64; 2],
    upper_published_head: [f64; 2],
    upper_max_vel_rad_s: f64,
    upper_initialized: bool,
    head_initialized: bool,

    // Async transition tracking
    next_service_req_id: u64,
    mode_transition_req_id: Option<u64>,
    mode_transition_deadline_ms: u64,
    stop_phase: Option<StopPhase>,
    stop_deadline_ms: u64,
    last_stop_mc_error: Option<String>,
    last_fault_error: Option<String>,

    // Navigation & SLAM runtime tracking
    pub active_nav_task_id: Option<u64>,
    pub active_nav_map_id: Option<u64>,
    pub requested_nav_target: Option<MapWorldPose>,
    pending_reloc_pose: Option<(u64, MapPixelPose)>,
    pub last_nav_error: Option<String>,
    pub last_stored_map_query: Option<(u64, Value)>,
}

impl X2StateMachine {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        writable: bool,
        robot_sn: String,
        sku: String,
        firmware_version: String,
        runtime_session: String,
        config_speed_bounds: SpeedBounds,
        arm_limits: [(f64, f64); 14],
        default_max_arm_vel_rad_s: f64,
        default_max_claw_vel_per_s: f64,
        lidar_topic: String,
    ) -> Self {
        let initial_state = if writable {
            X2RuntimeState::IdleStand
        } else {
            X2RuntimeState::ReadOnly
        };
        let initial_stop = if writable {
            StopState::Idle
        } else {
            StopState::ReadOnly
        };
        Self {
            writable,
            robot_sn,
            sku,
            firmware_version,
            runtime_session,
            config_speed_bounds,
            arm_limits,
            default_max_arm_vel_rad_s,
            default_max_claw_vel_per_s,
            state: initial_state,
            motion_owner: MotionOwner::None,
            execution_epoch: 0,
            input_source_registered: false,
            input_source_inflight: None,
            input_source_disabled_for_pnc: false,
            mc_source_acquired: false,
            takeover_started_ms: None,
            active_preempt_source: None,
            active_preempt_until_ms: 0,
            stop_state: initial_stop,
            stop_error: None,
            published_velocity_count: 0,
            published_upper_body_count: 0,
            telemetry: RosTelemetryFrame::default(),
            ros2_last_rx_ms: None,
            media_connected: false,
            vision_health: default_vision_health(),
            lidar_health: X2LidarHealth {
                topic: lidar_topic,
                stale: true,
                ..Default::default()
            },
            vel_requested: [0.0; 3],
            vel_published: [0.0; 3],
            locomotion_deadline_ms: 0,
            zero_vel_tail_remaining: 0,
            last_ipc_activity_ms: 0,
            upper_requested_arm: STOW_ARM_POSE,
            upper_published_arm: STOW_ARM_POSE,
            upper_requested_claw: [0.0; 2],
            upper_published_claw: [0.0; 2],
            upper_requested_head: [0.0; 2],
            upper_published_head: [0.0; 2],
            upper_max_vel_rad_s: default_max_arm_vel_rad_s,
            upper_initialized: false,
            head_initialized: false,
            next_service_req_id: 1,
            mode_transition_req_id: None,
            mode_transition_deadline_ms: 0,
            stop_phase: None,
            stop_deadline_ms: 0,
            last_stop_mc_error: None,
            last_fault_error: None,
            active_nav_task_id: None,
            active_nav_map_id: None,
            requested_nav_target: None,
            pending_reloc_pose: None,
            last_nav_error: None,
            last_stored_map_query: None,
        }
    }

    pub fn update_telemetry(&mut self, frame: RosTelemetryFrame, now_ms: u64) {
        self.ros2_last_rx_ms = Some(now_ms);
        if frame.arm.is_some() {
            self.telemetry.arm = frame.arm;
        }
        if frame.leg.is_some() {
            self.telemetry.leg = frame.leg;
        }
        if frame.waist.is_some() {
            self.telemetry.waist = frame.waist;
        }
        if frame.head.is_some() {
            self.telemetry.head = frame.head;
        }
        if frame.hand.is_some() {
            self.telemetry.hand = frame.hand;
        }
        if frame.temp_ddcu.is_some() {
            self.telemetry.temp_ddcu = frame.temp_ddcu;
        }
        if frame.temp_udcu.is_some() {
            self.telemetry.temp_udcu = frame.temp_udcu;
        }
        if frame.imu_torso.is_some() {
            self.telemetry.imu_torso = frame.imu_torso;
        }
        if frame.imu_chest.is_some() {
            self.telemetry.imu_chest = frame.imu_chest;
        }
        if let Some(mc) = frame.mc {
            let src = mc.input_source_name.as_str();
            if src == INPUT_SOURCE_NAME {
                self.mc_source_acquired = true;
                self.takeover_started_ms = None;
                self.active_preempt_source = None;
                self.active_preempt_until_ms = 0;
            } else if src == "linkswarm" {
                self.mc_source_acquired = false;
                self.takeover_started_ms = None;
            } else if EXTERNAL_PREEMPT_SOURCES.contains(&src) {
                // AimDK MC retains the last input_source_name even after timeout (>1000ms).
                // Only treat as immediate live preemption when we ALREADY held MC ownership
                // and MC switched back to `rc` / `app_proxy` mid-motion.
                if self.mc_source_acquired {
                    self.mc_source_acquired = false;
                    self.takeover_started_ms = None;
                    self.active_preempt_source = Some(src.to_string());
                    self.active_preempt_until_ms = now_ms + ACTIVE_PREEMPT_COOLDOWN_MS;
                }
            } else {
                self.mc_source_acquired = false;
                self.takeover_started_ms = None;
            }
            self.telemetry.mc = Some(mc);
        }
        if frame.sm.is_some() {
            self.telemetry.sm = frame.sm;
        }
        if frame.pmu.is_some() {
            self.telemetry.pmu = frame.pmu;
        }
        if frame.hds.is_some() {
            self.telemetry.hds = frame.hds;
        }
        if frame.task_master.is_some() {
            self.telemetry.task_master = frame.task_master;
        }
        if frame.lidar_odom.is_some() {
            self.telemetry.lidar_odom = frame.lidar_odom;
        }
        if frame.mapping_odom.is_some() {
            self.telemetry.mapping_odom = frame.mapping_odom;
        }
        if let Some(pnc) = frame.pnc_response {
            if matches!(
                pnc.task_status,
                PNC_STATUS_FINISHED | PNC_STATUS_FAILED | PNC_STATUS_RECOVERY_TIMEOUT
            ) && self.active_nav_task_id == Some(pnc.task_id)
            {
                if pnc.task_status != PNC_STATUS_FINISHED {
                    self.last_nav_error = Some(format!(
                        "pnc_task_{}:task_id={}",
                        pnc_status_label(pnc.task_status).to_ascii_lowercase(),
                        pnc.task_id
                    ));
                }
                self.active_nav_task_id = None;
                if self.motion_owner == MotionOwner::NaviCore
                    && self.state != X2RuntimeState::Locomotion
                {
                    self.motion_owner = MotionOwner::None;
                }
            }
            self.telemetry.pnc_response = Some(pnc);
        }
    }

    pub fn touch_ipc_activity(&mut self, now_ms: u64) {
        self.last_ipc_activity_ms = now_ms;
    }

    fn alloc_req_id(&mut self) -> u64 {
        let id = self.next_service_req_id;
        self.next_service_req_id = self.next_service_req_id.saturating_add(1);
        id
    }

    pub fn effective_speed_bounds(&self) -> SpeedBounds {
        match self.telemetry.mc.as_ref().and_then(|mc| mc.speed_bounds) {
            Some(live) => self.config_speed_bounds.intersect(live),
            None => self.config_speed_bounds,
        }
    }

    pub fn preempted_external_source(&self, now_ms: u64) -> Option<String> {
        let mc = self.telemetry.mc.as_ref()?;
        if now_ms.saturating_sub(mc.received_mono_ms) > MC_STALE_MS {
            return None;
        }
        // `linkswarm` (priority 90) is exclusive per official AimDK spec and cannot be taken over.
        if mc.input_source_name == "linkswarm" {
            return Some("linkswarm".into());
        }
        // For `app_proxy` (60) and `rc` (80), MC keeps the name forever after timeout until
        // another registered source sends a non-zero command. Report preemption only when active
        // preemption was confirmed (either mid-motion switch-back or takeover grace timeout).
        if let Some(src) = &self.active_preempt_source {
            if now_ms < self.active_preempt_until_ms && mc.input_source_name == *src {
                return Some(src.clone());
            }
        }
        None
    }

    pub fn is_hds_fatal(&self) -> bool {
        self.telemetry.hds.as_ref().is_some_and(|h| {
            h.alerts.iter().any(|a| {
                let c = a.code.to_ascii_uppercase();
                c.contains("FATAL") || c.contains("ESTOP") || c.contains("CRITICAL")
            })
        })
    }

    /// Strict Fail-Closed gate required before every writable control action (Section 5.1).
    pub fn check_write_gates(&self, now_ms: u64) -> Result<(), String> {
        if !self.writable {
            return Err("runtime_read_only".into());
        }
        let sm = self
            .telemetry
            .sm
            .as_ref()
            .ok_or("sm_system_state_unavailable")?;
        if now_ms.saturating_sub(sm.received_mono_ms) >= SM_STALE_MS {
            return Err("sm_system_state_stale".into());
        }
        if sm.cur_state != "Business" {
            return Err(format!("system_state_not_business:{}", sm.cur_state));
        }
        let mc = self
            .telemetry
            .mc
            .as_ref()
            .ok_or("mc_common_state_unavailable")?;
        if now_ms.saturating_sub(mc.received_mono_ms) >= MC_STALE_MS {
            return Err("mc_common_state_stale".into());
        }
        if mc.body_status == MC_BODY_FALLING {
            return Err("robot_body_status_falling".into());
        }
        let arm = self
            .telemetry
            .arm
            .as_ref()
            .ok_or("arm_joint_feedback_unavailable")?;
        if now_ms.saturating_sub(arm.received_mono_ms) >= JOINT_IMU_STALE_MS {
            return Err("arm_joint_feedback_stale".into());
        }
        let leg = self
            .telemetry
            .leg
            .as_ref()
            .ok_or("leg_joint_feedback_unavailable")?;
        if now_ms.saturating_sub(leg.received_mono_ms) >= JOINT_IMU_STALE_MS {
            return Err("leg_joint_feedback_stale".into());
        }
        if self.is_hds_fatal() {
            return Err("hds_fatal_alert_active".into());
        }
        Ok(())
    }

    pub fn is_passive_or_damping(&self, now_ms: u64) -> bool {
        let Some(mc) = self.telemetry.mc.as_ref() else {
            return false;
        };
        if now_ms.saturating_sub(mc.received_mono_ms) >= MC_STALE_MS {
            return false;
        }
        matches!(mc.action_desc.as_str(), "PASSIVE_DEFAULT" | "DAMPING_DEFAULT")
    }

    pub fn is_stand_stable(&self, now_ms: u64) -> bool {
        let Some(mc) = self.telemetry.mc.as_ref() else {
            return false;
        };
        if now_ms.saturating_sub(mc.received_mono_ms) >= MC_STALE_MS {
            return false;
        }
        mc.action_desc == "STAND_DEFAULT"
            && mc.action_status == MC_ACTION_STATUS_RUNNING
            && (mc.fsm_state == MC_FSM_SAFE || mc.fsm_state == MC_FSM_STABLE)
            && mc.body_status == MC_BODY_STAND
    }

    pub fn is_locomotion_mc_ready(&self, now_ms: u64) -> bool {
        let Some(mc) = self.telemetry.mc.as_ref() else {
            return false;
        };
        if now_ms.saturating_sub(mc.received_mono_ms) >= MC_STALE_MS {
            return false;
        }
        let desc = mc.action_desc.as_str();
        let loco_mode = desc == "STAND_DEFAULT"
            || desc == "LOCOMOTION_DEFAULT"
            || desc == "LOCOMOTION_STEP"
            || desc.starts_with("RL_LOCOMOTION");
        // AimDK McActionStatus: 100=RUNNING, 200=TRANSITION (between STAND_DEFAULT and LOCOMOTION_DEFAULT)
        let active_status = mc.action_status == MC_ACTION_STATUS_RUNNING || mc.action_status == 200;
        // AimDK McFsmState: 2=START, 4=STABLE, 5=MOVING, 6=SAFE
        let active_fsm = mc.fsm_state == MC_FSM_SAFE
            || mc.fsm_state == MC_FSM_STABLE
            || mc.fsm_state == 5
            || mc.fsm_state == 6;
        loco_mode && active_status && active_fsm && mc.body_status == MC_BODY_STAND
    }

    pub fn is_upper_body_running(&self, now_ms: u64) -> bool {
        let Some(mc) = self.telemetry.mc.as_ref() else {
            return false;
        };
        if now_ms.saturating_sub(mc.received_mono_ms) >= MC_STALE_MS {
            return false;
        }
        mc.action_desc == X2Mode::UpperBody.aimdk_action_desc()
            && mc.action_status == MC_ACTION_STATUS_RUNNING
            && (mc.fsm_state == MC_FSM_SAFE || mc.fsm_state == MC_FSM_STABLE)
            && mc.body_status == MC_BODY_STAND
    }

    pub fn is_head_only_running(&self, now_ms: u64) -> bool {
        let Some(mc) = self.telemetry.mc.as_ref() else {
            return false;
        };
        if now_ms.saturating_sub(mc.received_mono_ms) >= MC_STALE_MS {
            return false;
        }
        mc.action_desc == X2Mode::HeadOnly.aimdk_action_desc()
            && mc.action_status == MC_ACTION_STATUS_RUNNING
            && (mc.fsm_state == MC_FSM_SAFE || mc.fsm_state == MC_FSM_STABLE)
            && mc.body_status == MC_BODY_STAND
    }

    fn attach_upper_body_bumpless(&mut self, actions: &mut Vec<RosAction>) -> Result<(), String> {
        let arm = self
            .measured_arm_positions()
            .ok_or("upper_body_bumpless_arm_feedback_missing")?;
        let claws = self.measured_claw_positions();
        if let Some(head) = self.measured_head_positions() {
            self.upper_published_head = head;
            self.upper_requested_head = head;
        }
        self.execution_epoch = self.execution_epoch.saturating_add(1);
        self.upper_published_arm = arm;
        self.upper_requested_arm = arm;
        self.upper_published_claw = claws;
        self.upper_requested_claw = claws;
        self.upper_initialized = true;
        self.mode_transition_req_id = None;
        self.stop_phase = None;
        self.stop_state = StopState::Idle;
        self.stop_error = None;
        self.last_fault_error = None;
        self.state = X2RuntimeState::UpperBodyActive;
        actions.push(self.build_upper_body_action(1));
        Ok(())
    }

    fn attach_head_only_bumpless(&mut self, actions: &mut Vec<RosAction>) -> Result<(), String> {
        let head = self
            .measured_head_positions()
            .ok_or("head_bumpless_feedback_missing")?;
        self.execution_epoch = self.execution_epoch.saturating_add(1);
        self.upper_published_head = head;
        self.upper_requested_head = head;
        self.head_initialized = true;
        self.mode_transition_req_id = None;
        self.stop_phase = None;
        self.stop_state = StopState::Idle;
        self.stop_error = None;
        self.last_fault_error = None;
        self.state = X2RuntimeState::HeadOnly;
        actions.push(self.build_upper_body_action(0));
        Ok(())
    }

    fn measured_arm_positions(&self) -> Option<[f64; 14]> {
        let arm = self.telemetry.arm.as_ref()?;
        if arm.joints.len() < 14 {
            return None;
        }
        let mut out = [0.0f64; 14];
        for (i, expected) in ARM_JOINT_NAMES.iter().enumerate() {
            let found = arm.joints.iter().find(|j| j.name == *expected)?;
            if !found.position.is_finite() {
                return None;
            }
            out[i] = found.position;
        }
        Some(clamp_arm_pos(&out, &self.arm_limits))
    }

    fn measured_head_positions(&self) -> Option<[f64; 2]> {
        let head = self.telemetry.head.as_ref()?;
        if head.joints.len() < 2 {
            return None;
        }
        let mut out = [0.0f64; 2];
        for (i, expected) in HEAD_JOINT_NAMES.iter().enumerate() {
            let found = head.joints.iter().find(|j| j.name == *expected)?;
            if !found.position.is_finite() {
                return None;
            }
            let (lo, hi) = HEAD_URDF_LIMITS[i];
            out[i] = found.position.clamp(lo, hi);
        }
        Some(out)
    }

    fn measured_claw_positions(&self) -> [f64; 2] {
        let left = self
            .telemetry
            .hand
            .as_ref()
            .and_then(|h| h.left_hands.first())
            .map(|j| j.position)
            .filter(|v| v.is_finite())
            .unwrap_or(0.0)
            .clamp(0.0, 1.0);
        let right = self
            .telemetry
            .hand
            .as_ref()
            .and_then(|h| h.right_hands.first())
            .map(|j| j.position)
            .filter(|v| v.is_finite())
            .unwrap_or(0.0)
            .clamp(0.0, 1.0);
        [left, right]
    }

    pub fn ensure_input_source(&mut self, actions: &mut Vec<RosAction>) {
        if !self.writable {
            return;
        }
        if self.input_source_disabled_for_pnc {
            self.input_source_disabled_for_pnc = false;
            let req_id = self.alloc_req_id();
            actions.push(RosAction::SetInputSourceEnabled {
                req_id,
                name: INPUT_SOURCE_NAME.into(),
                priority: INPUT_SOURCE_PRIORITY,
                timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
                enable: true,
            });
            return;
        }
        if self.input_source_registered || self.input_source_inflight.is_some() {
            return;
        }
        let req_id = self.alloc_req_id();
        self.input_source_inflight = Some(req_id);
        actions.push(RosAction::RegisterInputSource {
            req_id,
            name: INPUT_SOURCE_NAME.into(),
            priority: INPUT_SOURCE_PRIORITY,
            timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
        });
    }

    fn ensure_owner_allowed(&mut self, caller: MotionOwner) -> Result<(), String> {
        if self.motion_owner != MotionOwner::None && self.motion_owner != caller {
            return Err(match self.motion_owner {
                MotionOwner::NaviCore => "motion_owned_by_navi_core".into(),
                MotionOwner::PolicyRunner => "motion_owned_by_policy_runner".into(),
                MotionOwner::None => unreachable!(),
            });
        }
        Ok(())
    }

    /// Handle an incoming high-level command from `policy-runner` (default caller).
    pub fn handle_command(
        &mut self,
        cmd: X2Command,
        now_ms: u64,
    ) -> Result<Vec<RosAction>, String> {
        self.handle_command_from(MotionOwner::PolicyRunner, cmd, now_ms)
    }

    /// Handle an incoming high-level command with explicit multi-upstream `MotionOwner` arbitration.
    pub fn handle_command_from(
        &mut self,
        caller: MotionOwner,
        cmd: X2Command,
        now_ms: u64,
    ) -> Result<Vec<RosAction>, String> {
        self.touch_ipc_activity(now_ms);
        if let X2Command::Nav(X2RuntimeNavCommand::QueryStoredMap { map_name, .. }) = &cmd {
            if !valid_map_name(map_name) {
                return Err("invalid_map_name".into());
            }
            let req_id = self.alloc_req_id();
            return Ok(vec![RosAction::QueryStoredMap {
                req_id,
                map_name: map_name.clone(),
            }]);
        }
        if !self.writable {
            return Err("runtime_read_only".into());
        }
        let mut actions = Vec::new();
        match cmd {
            X2Command::StopAndStand { .. } => {
                self.begin_stop_and_stand(now_ms, &mut actions);
                Ok(actions)
            }
            X2Command::Nav(nav_cmd) => {
                self.handle_nav_command(caller, nav_cmd, now_ms, &mut actions)?;
                Ok(actions)
            }
            X2Command::SetMode(req) => {
                req.validate()?;
                self.check_write_gates(now_ms)?;
                if let Some(ext) = self.preempted_external_source(now_ms) {
                    return Err(format!("preempted_by_external_source:{ext}"));
                }
                match req.mode {
                    X2Mode::Stand => {
                        self.begin_stop_and_stand(now_ms, &mut actions);
                        Ok(actions)
                    }
                    X2Mode::UpperBody => {
                        self.ensure_owner_allowed(caller)?;
                        if self.state == X2RuntimeState::UpperBodyActive {
                            return Ok(actions);
                        }
                        if self.state == X2RuntimeState::Locomotion
                            || self.vel_published.iter().any(|v| v.abs() > 1e-4)
                        {
                            return Err("must_stop_locomotion_before_upper_body".into());
                        }
                        if self.is_upper_body_running(now_ms) {
                            self.motion_owner = caller;
                            self.attach_upper_body_bumpless(&mut actions)?;
                            return Ok(actions);
                        }
                        if !self.is_stand_stable(now_ms) {
                            return Err("robot_must_be_stand_stable_before_upper_body".into());
                        }
                        self.motion_owner = caller;
                        self.execution_epoch = self.execution_epoch.saturating_add(1);
                        self.upper_initialized = false;
                        let req_id = self.alloc_req_id();
                        self.mode_transition_req_id = Some(req_id);
                        self.mode_transition_deadline_ms = now_ms + MODE_TRANSITION_TIMEOUT_MS;
                        self.state = X2RuntimeState::TransitionToUpper;
                        self.stop_state = StopState::Idle;
                        self.stop_error = None;
                        actions.push(RosAction::SetMcAction {
                            req_id,
                            source: INPUT_SOURCE_NAME.into(),
                            action_desc: X2Mode::UpperBody.aimdk_action_desc().into(),
                        });
                        Ok(actions)
                    }
                    X2Mode::HeadOnly => {
                        self.ensure_owner_allowed(caller)?;
                        if self.state == X2RuntimeState::HeadOnly {
                            return Ok(actions);
                        }
                        if self.state == X2RuntimeState::Locomotion
                            || self.vel_published.iter().any(|v| v.abs() > 1e-4)
                        {
                            return Err("must_stop_locomotion_before_head_only".into());
                        }
                        if self.is_head_only_running(now_ms) {
                            self.motion_owner = caller;
                            self.attach_head_only_bumpless(&mut actions)?;
                            return Ok(actions);
                        }
                        self.motion_owner = caller;
                        self.execution_epoch = self.execution_epoch.saturating_add(1);
                        self.head_initialized = false;
                        let req_id = self.alloc_req_id();
                        self.mode_transition_req_id = Some(req_id);
                        self.mode_transition_deadline_ms = now_ms + MODE_TRANSITION_TIMEOUT_MS;
                        self.state = X2RuntimeState::TransitionToHead;
                        self.stop_state = StopState::Idle;
                        self.stop_error = None;
                        actions.push(RosAction::SetMcAction {
                            req_id,
                            source: INPUT_SOURCE_NAME.into(),
                            action_desc: X2Mode::HeadOnly.aimdk_action_desc().into(),
                        });
                        Ok(actions)
                    }
                }
            }
            X2Command::Locomotion(req) => {
                req.validate()?;
                self.check_write_gates(now_ms)?;
                if let Some(ext) = self.preempted_external_source(now_ms) {
                    return Err(format!("preempted_by_external_source:{ext}"));
                }
                self.ensure_owner_allowed(caller)?;
                let bounds = self.effective_speed_bounds();
                let (vx, vy, wz) = bounds.clamp(req.vx_m_s, req.vy_m_s, req.wz_rad_s);
                let is_zero = vx.abs() < 1e-6 && vy.abs() < 1e-6 && wz.abs() < 1e-6;
                if !is_zero {
                    if matches!(
                        self.state,
                        X2RuntimeState::UpperBodyActive
                            | X2RuntimeState::TransitionToUpper
                            | X2RuntimeState::HeadOnly
                            | X2RuntimeState::TransitionToHead
                            | X2RuntimeState::StoppingToStand
                            | X2RuntimeState::FaultBlocked
                    ) {
                        return Err(format!(
                            "locomotion_rejected_in_state:{:?}",
                            self.state
                        ));
                    }
                    if !self.is_locomotion_mc_ready(now_ms) {
                        let mc_desc = self
                            .telemetry
                            .mc
                            .as_ref()
                            .map(|m| m.action_desc.as_str())
                            .unwrap_or("unknown");
                        return Err(format!(
                            "locomotion_rejected_mc_action:{mc_desc} (需先切换至 STAND_DEFAULT 站立模式再行走)"
                        ));
                    }
                } else if matches!(
                    self.state,
                    X2RuntimeState::UpperBodyActive
                        | X2RuntimeState::TransitionToUpper
                        | X2RuntimeState::HeadOnly
                        | X2RuntimeState::TransitionToHead
                        | X2RuntimeState::StoppingToStand
                ) {
                    return Err(format!(
                        "locomotion_rejected_in_state:{:?}",
                        self.state
                    ));
                }
                self.ensure_input_source(&mut actions);
                self.vel_requested = [req.vx_m_s, req.vy_m_s, req.wz_rad_s];
                if is_zero {
                    self.vel_published = [0.0; 3];
                    self.locomotion_deadline_ms = 0;
                    self.takeover_started_ms = None;
                    self.mc_source_acquired = false;
                    if self.state == X2RuntimeState::Locomotion {
                        self.zero_vel_tail_remaining = ZERO_VEL_TAIL_FRAMES;
                    }
                    self.state = X2RuntimeState::IdleStand;
                    if self.motion_owner == caller && self.active_nav_task_id.is_none() {
                        self.motion_owner = MotionOwner::None;
                    }
                } else {
                    if self.state != X2RuntimeState::Locomotion {
                        self.execution_epoch = self.execution_epoch.saturating_add(1);
                    }
                    if let Some(mc) = &self.telemetry.mc {
                        if mc.input_source_name == INPUT_SOURCE_NAME {
                            self.mc_source_acquired = true;
                            self.takeover_started_ms = None;
                        } else if EXTERNAL_PREEMPT_SOURCES.contains(&mc.input_source_name.as_str())
                            && self.takeover_started_ms.is_none()
                        {
                            self.takeover_started_ms = Some(now_ms);
                            self.mc_source_acquired = false;
                        }
                    }
                    self.motion_owner = caller;
                    self.vel_published = [vx, vy, wz];
                    self.locomotion_deadline_ms =
                        now_ms + req.ttl_ms.min(LOCOMOTION_DEADMAN_MS.max(req.ttl_ms)).min(LOCOMOTION_TTL_MAX_MS);
                    self.zero_vel_tail_remaining = 0;
                    self.state = X2RuntimeState::Locomotion;
                    self.stop_state = StopState::Idle;
                    self.stop_error = None;
                }
                Ok(actions)
            }
            X2Command::UpperBodyTarget(req) => {
                req.validate()?;
                self.check_write_gates(now_ms)?;
                if let Some(ext) = self.preempted_external_source(now_ms) {
                    return Err(format!("preempted_by_external_source:{ext}"));
                }
                self.ensure_owner_allowed(caller)?;
                if matches!(
                    self.state,
                    X2RuntimeState::IdleStand | X2RuntimeState::FaultBlocked
                ) {
                    if self.is_upper_body_running(now_ms) {
                        self.attach_upper_body_bumpless(&mut actions)?;
                    } else if self.is_head_only_running(now_ms) && req.head_pos.is_some() {
                        self.attach_head_only_bumpless(&mut actions)?;
                    }
                }
                match self.state {
                    X2RuntimeState::UpperBodyActive => {
                        if !self.upper_initialized {
                            return Err("upper_body_bumpless_init_incomplete".into());
                        }
                        if let Some(vel) = req.max_vel_rad_s {
                            self.upper_max_vel_rad_s = vel.clamp(0.05, MAX_ALLOWED_ARM_VEL_RAD_S);
                        }
                        if let Some(preset) = req.preset {
                            match preset {
                                X2UpperBodyPreset::Hold => {
                                    self.upper_requested_arm = self.upper_published_arm;
                                    self.upper_requested_claw = self.upper_published_claw;
                                }
                                X2UpperBodyPreset::Stow => {
                                    self.upper_requested_arm =
                                        clamp_arm_pos(&STOW_ARM_POSE, &self.arm_limits);
                                }
                                X2UpperBodyPreset::ReadyPick => {
                                    self.upper_requested_arm =
                                        clamp_arm_pos(&READY_PICK_ARM_POSE, &self.arm_limits);
                                }
                            }
                        }
                        if let Some(arm) = req.arm_pos {
                            self.upper_requested_arm = clamp_arm_pos(&arm, &self.arm_limits);
                        }
                        if let Some(left) = req.left_claw {
                            self.check_claw_ready(true)?;
                            self.upper_requested_claw[0] = left.clamp(0.0, 1.0);
                        }
                        if let Some(right) = req.right_claw {
                            self.check_claw_ready(false)?;
                            self.upper_requested_claw[1] = right.clamp(0.0, 1.0);
                        }
                        if let Some(head) = req.head_pos {
                            self.upper_requested_head = [
                                head[0].clamp(HEAD_URDF_LIMITS[0].0, HEAD_URDF_LIMITS[0].1),
                                head[1].clamp(HEAD_URDF_LIMITS[1].0, HEAD_URDF_LIMITS[1].1),
                            ];
                        }
                        Ok(actions)
                    }
                    X2RuntimeState::HeadOnly => {
                        if !self.head_initialized {
                            return Err("head_bumpless_init_incomplete".into());
                        }
                        if let Some(head) = req.head_pos {
                            self.upper_requested_head = [
                                head[0].clamp(HEAD_URDF_LIMITS[0].0, HEAD_URDF_LIMITS[0].1),
                                head[1].clamp(HEAD_URDF_LIMITS[1].0, HEAD_URDF_LIMITS[1].1),
                            ];
                            Ok(actions)
                        } else {
                            Err("head_only_mode_requires_head_pos".into())
                        }
                    }
                    other => Err(format!(
                        "upper_body_target_requires_upper_body_mode:current={other:?}"
                    )),
                }
            }
            X2Command::ManipulationSequence(_) => {
                // Sequences are scheduled frame-by-frame inside policy-runner and sent as UpperBodyTarget frames.
                Err("sequences_must_be_scheduled_by_policy_runner".into())
            }
        }
    }

    fn check_claw_ready(&self, is_left: bool) -> Result<(), String> {
        let Some(hand) = self.telemetry.hand.as_ref() else {
            return Err("hand_feedback_unavailable".into());
        };
        let (htype, list, side) = if is_left {
            (hand.left_hand_type, &hand.left_hands, "left")
        } else {
            (hand.right_hand_type, &hand.right_hands, "right")
        };
        if htype != HAND_TYPE_OMNIPICKER_CLAW {
            return Err(format!("{side}_hand_type_not_claw:{htype}"));
        }
        if let Some(st) = list.first() {
            if st.error_code != 0 {
                return Err(format!("{side}_claw_faultcode:{}", st.error_code));
            }
        }
        Ok(())
    }

    fn handle_nav_command(
        &mut self,
        caller: MotionOwner,
        nav_cmd: X2RuntimeNavCommand,
        now_ms: u64,
        actions: &mut Vec<RosAction>,
    ) -> Result<(), String> {
        match nav_cmd {
            X2RuntimeNavCommand::ReleaseOwner { .. } => {
                if self.motion_owner == caller {
                    self.motion_owner = MotionOwner::None;
                }
                if self.input_source_disabled_for_pnc {
                    self.input_source_disabled_for_pnc = false;
                    let req_id = self.alloc_req_id();
                    actions.push(RosAction::SetInputSourceEnabled {
                        req_id,
                        name: INPUT_SOURCE_NAME.into(),
                        priority: INPUT_SOURCE_PRIORITY,
                        timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
                        enable: true,
                    });
                }
                Ok(())
            }
            X2RuntimeNavCommand::StartMapping { autonomous, .. } => {
                self.check_write_gates(now_ms)?;
                if matches!(
                    self.state,
                    X2RuntimeState::UpperBodyActive
                        | X2RuntimeState::TransitionToUpper
                        | X2RuntimeState::HeadOnly
                        | X2RuntimeState::TransitionToHead
                ) {
                    return Err(format!("mapping_rejected_in_state:{:?}", self.state));
                }
                if autonomous {
                    self.ensure_owner_allowed(caller)?;
                    self.motion_owner = caller;
                }
                self.last_nav_error = None;
                actions.push(RosAction::PubIntegratedCommand {
                    data: "start_mapping".into(),
                });
                Ok(())
            }
            X2RuntimeNavCommand::StopMapping { map_name, .. } => {
                if !valid_map_name(&map_name) {
                    return Err("invalid_map_name".into());
                }
                self.check_write_gates(now_ms)?;
                actions.push(RosAction::PubIntegratedCommand {
                    data: format!("stop_mapping:{map_name}"),
                });
                if self.motion_owner == caller && self.state != X2RuntimeState::Locomotion {
                    self.motion_owner = MotionOwner::None;
                }
                Ok(())
            }
            X2RuntimeNavCommand::Relocalize {
                map_id, pixel_pose, ..
            } => {
                if map_id == 0 {
                    return Err("invalid_map_id".into());
                }
                pixel_pose.validate()?;
                self.check_write_gates(now_ms)?;
                self.last_nav_error = None;
                actions.push(RosAction::PubIntegratedCommand {
                    data: format!("start_relocalization:{map_id}"),
                });
                // Official AimDK 5.5.2 requires ~1s delay before publishing pixel /relocalization_pose
                self.pending_reloc_pose = Some((now_ms + 1000, pixel_pose));
                Ok(())
            }
            X2RuntimeNavCommand::PncStart {
                task_id,
                map_id,
                target,
                radius_m,
                max_forward_speed,
                pnc_mode,
                ..
            } => {
                target.validate()?;
                if map_id == 0 || task_id == 0 {
                    return Err("invalid_pnc_task_or_map_id".into());
                }
                if !radius_m.is_finite() || radius_m < MIN_NAV_TARGET_RADIUS_M {
                    return Err("invalid_radius_m".into());
                }
                self.check_write_gates(now_ms)?;
                if let Some(ext) = self.preempted_external_source(now_ms) {
                    return Err(format!("preempted_by_external_source:{ext}"));
                }
                self.ensure_owner_allowed(caller)?;
                if matches!(
                    self.state,
                    X2RuntimeState::UpperBodyActive
                        | X2RuntimeState::TransitionToUpper
                        | X2RuntimeState::HeadOnly
                        | X2RuntimeState::TransitionToHead
                        | X2RuntimeState::StoppingToStand
                        | X2RuntimeState::FaultBlocked
                ) {
                    return Err(format!("pnc_rejected_in_state:{:?}", self.state));
                }
                if !self.is_locomotion_mc_ready(now_ms) {
                    return Err("pnc_requires_stand_or_locomotion_mode".into());
                }
                let tm = self
                    .telemetry
                    .task_master
                    .as_ref()
                    .ok_or("task_master_state_unavailable")?;
                if now_ms.saturating_sub(tm.received_mono_ms) >= TASK_MASTER_STALE_MS {
                    return Err("task_master_state_stale".into());
                }
                if tm.slam_state != SLAM_STATE_LOCALIZATION {
                    return Err(format!(
                        "pnc_requires_localization:slam_state={}",
                        slam_state_label(tm.slam_state)
                    ));
                }
                if tm.loc_map_id != map_id {
                    return Err(format!(
                        "pnc_map_id_mismatch:requested={map_id},localized={}",
                        tm.loc_map_id
                    ));
                }
                if let Some(odom) = &self.telemetry.lidar_odom {
                    if now_ms.saturating_sub(odom.received_mono_ms) >= LIDAR_ODOM_STALE_MS {
                        return Err("lidar_odom_stale".into());
                    }
                } else {
                    return Err("lidar_odom_unavailable".into());
                }

                // Yield MC input source embodied_edge.x2 (priority 55) so AimDK pnc (priority 40) can drive cleanly
                self.vel_requested = [0.0; 3];
                self.vel_published = [0.0; 3];
                self.locomotion_deadline_ms = 0;
                self.zero_vel_tail_remaining = 0;
                self.takeover_started_ms = None;
                self.mc_source_acquired = false;
                if self.state == X2RuntimeState::Locomotion {
                    self.state = X2RuntimeState::IdleStand;
                }
                if self.input_source_registered && !self.input_source_disabled_for_pnc {
                    self.input_source_disabled_for_pnc = true;
                    let req_id = self.alloc_req_id();
                    actions.push(RosAction::SetInputSourceEnabled {
                        req_id,
                        name: INPUT_SOURCE_NAME.into(),
                        priority: INPUT_SOURCE_PRIORITY,
                        timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
                        enable: false,
                    });
                }

                let clamped_speed = (max_forward_speed as f64)
                    .clamp(0.1, self.effective_speed_bounds().forward.max.min(MAX_ALLOWED_NAV_SPEED_M_S).max(0.1))
                    as f32;
                self.motion_owner = caller;
                self.execution_epoch = self.execution_epoch.saturating_add(1);
                self.active_nav_task_id = Some(task_id);
                self.active_nav_map_id = Some(map_id);
                self.requested_nav_target = Some(target);
                self.last_nav_error = None;
                actions.push(RosAction::PubPncTaskRequest {
                    task_type: PNC_TASK_TYPE_NAVI_TO_POSE_2D,
                    task_request: PNC_TASK_REQ_START,
                    pnc_mode,
                    task_id,
                    map_id,
                    target,
                    radius_m,
                    max_forward_speed: clamped_speed,
                });
                Ok(())
            }
            X2RuntimeNavCommand::PncPause {
                task_id, map_id, ..
            } => {
                self.check_write_gates(now_ms)?;
                let tid = if task_id != 0 {
                    task_id
                } else {
                    self.active_nav_task_id.unwrap_or(0)
                };
                let mid = if map_id != 0 {
                    map_id
                } else {
                    self.active_nav_map_id.unwrap_or(0)
                };
                actions.push(RosAction::PubPncTaskRequest {
                    task_type: PNC_TASK_TYPE_NAVI_TO_POSE_2D,
                    task_request: PNC_TASK_REQ_PAUSE,
                    pnc_mode: PNC_MODE_NORMAL,
                    task_id: tid,
                    map_id: mid,
                    target: MapWorldPose::default(),
                    radius_m: 0.0,
                    max_forward_speed: 0.5,
                });
                Ok(())
            }
            X2RuntimeNavCommand::PncResume {
                task_id, map_id, ..
            } => {
                self.check_write_gates(now_ms)?;
                let tid = if task_id != 0 {
                    task_id
                } else {
                    self.active_nav_task_id.unwrap_or(0)
                };
                let mid = if map_id != 0 {
                    map_id
                } else {
                    self.active_nav_map_id.unwrap_or(0)
                };
                actions.push(RosAction::PubPncTaskRequest {
                    task_type: PNC_TASK_TYPE_NAVI_TO_POSE_2D,
                    task_request: PNC_TASK_REQ_RESUME,
                    pnc_mode: PNC_MODE_NORMAL,
                    task_id: tid,
                    map_id: mid,
                    target: MapWorldPose::default(),
                    radius_m: 0.0,
                    max_forward_speed: 0.5,
                });
                Ok(())
            }
            X2RuntimeNavCommand::PncStop {
                task_id, map_id, ..
            } => {
                let tid = task_id.or(self.active_nav_task_id).unwrap_or(0);
                let mid = map_id.or(self.active_nav_map_id).unwrap_or(0);
                actions.push(RosAction::PubPncTaskRequest {
                    task_type: PNC_TASK_TYPE_NAVI_TO_POSE_2D,
                    task_request: PNC_TASK_REQ_STOP,
                    pnc_mode: PNC_MODE_NORMAL,
                    task_id: tid,
                    map_id: mid,
                    target: MapWorldPose::default(),
                    radius_m: 0.0,
                    max_forward_speed: 0.5,
                });
                self.active_nav_task_id = None;
                self.requested_nav_target = None;
                if self.motion_owner == caller {
                    self.motion_owner = MotionOwner::None;
                }
                if self.input_source_disabled_for_pnc {
                    self.input_source_disabled_for_pnc = false;
                    let req_id = self.alloc_req_id();
                    actions.push(RosAction::SetInputSourceEnabled {
                        req_id,
                        name: INPUT_SOURCE_NAME.into(),
                        priority: INPUT_SOURCE_PRIORITY,
                        timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
                        enable: true,
                    });
                }
                Ok(())
            }
            X2RuntimeNavCommand::QueryStoredMap { map_name, .. } => {
                if !valid_map_name(&map_name) {
                    return Err("invalid_map_name".into());
                }
                let req_id = self.alloc_req_id();
                actions.push(RosAction::QueryStoredMap { req_id, map_name });
                Ok(())
            }
        }
    }

    /// 6-step deterministic StopAndStand convergence (Section 5.3.3).
    pub fn begin_stop_and_stand(&mut self, now_ms: u64, actions: &mut Vec<RosAction>) {
        // Step 1: immediately increment execution_epoch to invalidate all in-flight commands and release owner
        self.execution_epoch = self.execution_epoch.saturating_add(1);
        self.motion_owner = MotionOwner::None;
        let was_moving = self.state == X2RuntimeState::Locomotion
            || self.vel_published.iter().any(|v| v.abs() > 1e-6);
        let was_upper_streaming =
            (matches!(self.state, X2RuntimeState::UpperBodyActive | X2RuntimeState::HeadOnly)
                && (self.upper_initialized || self.head_initialized))
                || self
                    .telemetry
                    .mc
                    .as_ref()
                    .is_some_and(|m| m.action_desc == "UPPERBODY_REMOTE_SPLIT");

        // Step 2: send PNC TASK_REQUEST_STOP carrying tracked task_type=2, active_nav_task_id, active_nav_map_id
        actions.push(RosAction::PubPncTaskRequest {
            task_type: PNC_TASK_TYPE_NAVI_TO_POSE_2D,
            task_request: PNC_TASK_REQ_STOP,
            pnc_mode: PNC_MODE_NORMAL,
            task_id: self.active_nav_task_id.unwrap_or(0),
            map_id: self
                .active_nav_map_id
                .or_else(|| self.telemetry.task_master.as_ref().map(|t| t.loc_map_id))
                .unwrap_or(0),
            target: MapWorldPose::default(),
            radius_m: 0.0,
            max_forward_speed: 0.5,
        });
        self.active_nav_task_id = None;
        self.requested_nav_target = None;
        if self.input_source_disabled_for_pnc {
            self.input_source_disabled_for_pnc = false;
            let req_id = self.alloc_req_id();
            actions.push(RosAction::SetInputSourceEnabled {
                req_id,
                name: INPUT_SOURCE_NAME.into(),
                priority: INPUT_SOURCE_PRIORITY,
                timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
                enable: true,
            });
        }

        // If a StopAndStand convergence is ALREADY in flight and hasn't timed out yet,
        // do NOT reset stop_deadline_ms or wipe last_stop_mc_error/stop_error.
        if self.state == X2RuntimeState::StoppingToStand
            && self.stop_phase.is_some()
            && now_ms < self.stop_deadline_ms
        {
            return;
        }

        // Step 3 & 4: clear velocity & halt upper-body command loop
        self.vel_requested = [0.0; 3];
        self.vel_published = [0.0; 3];
        self.locomotion_deadline_ms = 0;
        self.zero_vel_tail_remaining = 0;
        self.takeover_started_ms = None;
        self.mc_source_acquired = false;
        self.upper_initialized = false;
        self.head_initialized = false;
        self.mode_transition_req_id = None;
        self.last_stop_mc_error = None;

        // If hardware MC is already PASSIVE_DEFAULT or DAMPING_DEFAULT, halt all software tasks
        // cleanly without ever attempting to force-stand a passive/damped robot.
        if !was_moving && self.is_passive_or_damping(now_ms) {
            self.stop_phase = None;
            self.stop_state = StopState::Idle;
            self.stop_error = None;
            self.last_fault_error = None;
            self.state = X2RuntimeState::IdleStand;
            return;
        }
        // If hardware MC is already stable in STAND_DEFAULT and we weren't moving, succeed immediately.
        if !was_moving && self.is_stand_stable(now_ms) {
            self.stop_phase = None;
            self.stop_state = StopState::StoodStable;
            self.stop_error = None;
            self.last_fault_error = None;
            self.state = X2RuntimeState::IdleStand;
            return;
        }

        self.state = X2RuntimeState::StoppingToStand;
        self.stop_state = StopState::Stopping;
        self.stop_error = None;
        self.last_fault_error = None;
        self.stop_deadline_ms = now_ms + STOP_CONVERGENCE_TIMEOUT_MS;

        if was_moving {
            self.stop_phase = Some(StopPhase::ZeroTail {
                remaining_frames: ZERO_VEL_TAIL_FRAMES,
            });
        } else if was_upper_streaming {
            // Let AimDK's /mc/upper_body_command stream window (>1000ms timeout) expire cleanly before requesting STAND_DEFAULT.
            self.stop_phase = Some(StopPhase::WaitSettle {
                until_ms: now_ms + UPPER_STOP_SETTLE_MS,
            });
        } else {
            let req_id = self.alloc_req_id();
            self.stop_phase = Some(StopPhase::RequestStand {
                next_retry_ms: now_ms + STOP_RETRY_INTERVAL_MS,
                inflight_req_id: Some(req_id),
            });
            actions.push(RosAction::SetMcAction {
                req_id,
                source: INPUT_SOURCE_NAME.into(),
                action_desc: "STAND_DEFAULT".into(),
            });
        }
    }

    pub fn on_service_result(
        &mut self,
        res: ServiceResult,
        now_ms: u64,
    ) -> Vec<RosAction> {
        let mut actions = Vec::new();
        match res.op.as_str() {
            "register_input_source" => {
                if self.input_source_inflight == Some(res.req_id) {
                    self.input_source_inflight = None;
                    self.input_source_registered = res.ok && res.code == 0;
                    if !self.input_source_registered {
                        self.last_fault_error = Some(format!(
                            "set_mc_input_source_failed:code={} msg={}",
                            res.code, res.message
                        ));
                    }
                }
            }
            "set_mc_action" => {
                if self.state == X2RuntimeState::TransitionToUpper
                    && self.mode_transition_req_id == Some(res.req_id)
                {
                    self.mode_transition_req_id = None;
                    if res.ok && res.code == 0 && res.status == 1 {
                        // Bumpless transfer: seed targets from latest measured arm + claw positions!
                        if let Some(arm) = self.measured_arm_positions() {
                            let claws = self.measured_claw_positions();
                            if let Some(head) = self.measured_head_positions() {
                                self.upper_published_head = head;
                                self.upper_requested_head = head;
                            }
                            self.upper_published_arm = arm;
                            self.upper_requested_arm = arm;
                            self.upper_published_claw = claws;
                            self.upper_requested_claw = claws;
                            self.upper_initialized = true;
                            self.state = X2RuntimeState::UpperBodyActive;
                            self.last_fault_error = None;
                            // Immediately emit first bumpless frame
                            actions.push(self.build_upper_body_action(1));
                        } else {
                            self.state = X2RuntimeState::FaultBlocked;
                            self.last_fault_error =
                                Some("upper_body_bumpless_arm_feedback_missing".into());
                        }
                    } else {
                        self.state = X2RuntimeState::FaultBlocked;
                        self.last_fault_error = Some(format!(
                            "set_mc_action_upper_body_rejected:code={} status={} msg={}",
                            res.code, res.status, res.message
                        ));
                    }
                } else if self.state == X2RuntimeState::TransitionToHead
                    && self.mode_transition_req_id == Some(res.req_id)
                {
                    self.mode_transition_req_id = None;
                    if res.ok && res.code == 0 && res.status == 1 {
                        if let Some(head) = self.measured_head_positions() {
                            self.upper_published_head = head;
                            self.upper_requested_head = head;
                            self.head_initialized = true;
                            self.state = X2RuntimeState::HeadOnly;
                            self.last_fault_error = None;
                            actions.push(self.build_upper_body_action(0));
                        } else {
                            self.state = X2RuntimeState::FaultBlocked;
                            self.last_fault_error =
                                Some("head_bumpless_feedback_missing".into());
                        }
                    } else {
                        self.state = X2RuntimeState::FaultBlocked;
                        self.last_fault_error = Some(format!(
                            "set_mc_action_head_rejected:code={} status={} msg={}",
                            res.code, res.status, res.message
                        ));
                    }
                } else if self.state == X2RuntimeState::StoppingToStand {
                    if let Some(StopPhase::RequestStand { inflight_req_id, .. }) = self.stop_phase {
                        if inflight_req_id == Some(res.req_id) {
                            if res.ok && res.code == 0 && res.status == 1 {
                                self.stop_error = None;
                                self.last_stop_mc_error = None;
                                self.stop_phase = Some(StopPhase::WaitStable);
                            } else if is_retryable_mc_busy(res.code)
                                && now_ms < self.stop_deadline_ms
                            {
                                let mc_err = format!(
                                    "code={} status={} msg={}",
                                    res.code, res.status, res.message
                                );
                                self.last_stop_mc_error = Some(mc_err.clone());
                                self.stop_error = Some(format!("stop_and_stand_mc_busy:{mc_err}"));
                                self.stop_phase = Some(StopPhase::RequestStand {
                                    next_retry_ms: now_ms + STOP_RETRY_INTERVAL_MS,
                                    inflight_req_id: None,
                                });
                            } else {
                                self.stop_phase = None;
                                self.stop_state = StopState::StopFailed;
                                self.stop_error = Some(format!(
                                    "set_mc_action_stand_rejected:code={} status={} msg={}",
                                    res.code, res.status, res.message
                                ));
                                self.last_fault_error = self.stop_error.clone();
                                self.state = X2RuntimeState::FaultBlocked;
                            }
                        }
                    }
                }
            }
            "query_stored_map" => {
                if let Some(payload) = res.payload {
                    self.last_stored_map_query = Some((res.req_id, payload));
                }
            }
            "set_input_source_enabled" => {
                if !res.ok {
                    self.last_nav_error = Some(format!(
                        "set_input_source_enabled_failed:code={} msg={}",
                        res.code, res.message
                    ));
                }
            }
            _ => {}
        }
        actions
    }

    fn build_upper_body_action(&mut self, hand_sub_mode: u8) -> RosAction {
        self.published_upper_body_count = self.published_upper_body_count.saturating_add(1);
        let hand_pos = if hand_sub_mode == 1 {
            vec![self.upper_published_claw[0], self.upper_published_claw[1]]
        } else {
            vec![]
        };
        RosAction::PubUpperBody {
            source: INPUT_SOURCE_NAME.into(),
            hand_sub_mode,
            head_pos: self.upper_published_head,
            arm_pos: self.upper_published_arm,
            hand_pos,
        }
    }

    /// 50 Hz (20 ms) deterministic control tick.
    pub fn tick_50hz(&mut self, now_ms: u64) -> Vec<RosAction> {
        let mut actions = Vec::new();
        if !self.writable {
            return actions;
        }

        // Fire delayed /relocalization_pose (~1s after start_relocalization:<map_id>)
        if let Some((due_ms, pose)) = self.pending_reloc_pose {
            if now_ms >= due_ms {
                self.pending_reloc_pose = None;
                actions.push(RosAction::PubRelocalizationPose {
                    u: pose.u,
                    v: pose.v,
                    yaw_rad: pose.yaw_rad,
                });
            }
        }

        // Fail-closed watchdog if external source preempted or write gates broke during active motion
        if matches!(
            self.state,
            X2RuntimeState::Locomotion | X2RuntimeState::UpperBodyActive | X2RuntimeState::HeadOnly
        ) && self.check_write_gates(now_ms).is_err()
        {
            if self.state == X2RuntimeState::Locomotion {
                self.vel_requested = [0.0; 3];
                self.vel_published = [0.0; 3];
                self.zero_vel_tail_remaining = ZERO_VEL_TAIL_FRAMES;
            }
            self.upper_initialized = false;
            self.head_initialized = false;
            self.state = X2RuntimeState::FaultBlocked;
        }

        match self.state {
            X2RuntimeState::ReadOnly => {}
            X2RuntimeState::IdleStand | X2RuntimeState::FaultBlocked => {
                if self.active_preempt_source.is_some() && now_ms >= self.active_preempt_until_ms {
                    self.active_preempt_source = None;
                    self.active_preempt_until_ms = 0;
                }
                if self.state == X2RuntimeState::FaultBlocked
                    && self.stop_state == StopState::StopFailed
                {
                    if self.is_stand_stable(now_ms) {
                        self.stop_state = StopState::StoodStable;
                        self.stop_error = None;
                        self.last_fault_error = None;
                        self.state = X2RuntimeState::IdleStand;
                    } else if self.is_passive_or_damping(now_ms) {
                        self.stop_state = StopState::Idle;
                        self.stop_error = None;
                        self.last_fault_error = None;
                        self.state = X2RuntimeState::IdleStand;
                    }
                }
                if self.zero_vel_tail_remaining > 0 {
                    self.zero_vel_tail_remaining -= 1;
                    self.published_velocity_count =
                        self.published_velocity_count.saturating_add(1);
                    actions.push(RosAction::PubVelocity {
                        source: INPUT_SOURCE_NAME.into(),
                        forward_velocity: 0.0,
                        lateral_velocity: 0.0,
                        angular_velocity: 0.0,
                    });
                }
            }
            X2RuntimeState::Locomotion => {
                // Expire active preemption cooldown cleanly once elapsed
                if self.active_preempt_source.is_some() && now_ms >= self.active_preempt_until_ms {
                    self.active_preempt_source = None;
                    self.active_preempt_until_ms = 0;
                }
                // Check whether a takeover attempt from sticky `app_proxy`/`rc` failed to acquire MC
                // within SOURCE_TAKEOVER_GRACE_MS (meaning the higher-priority source is actively driven).
                if let Some(started_ms) = self.takeover_started_ms {
                    if now_ms.saturating_sub(started_ms) >= SOURCE_TAKEOVER_GRACE_MS {
                        if let Some(mc) = &self.telemetry.mc {
                            if now_ms.saturating_sub(mc.received_mono_ms) <= MC_STALE_MS
                                && EXTERNAL_PREEMPT_SOURCES.contains(&mc.input_source_name.as_str())
                            {
                                self.active_preempt_source = Some(mc.input_source_name.clone());
                                self.active_preempt_until_ms = now_ms + ACTIVE_PREEMPT_COOLDOWN_MS;
                                self.takeover_started_ms = None;
                                self.mc_source_acquired = false;
                            }
                        }
                    }
                }
                let ipc_silent = self.last_ipc_activity_ms > 0
                    && now_ms.saturating_sub(self.last_ipc_activity_ms)
                        > IPC_LOCOMOTION_WATCHDOG_MS;
                let deadman_expired = now_ms >= self.locomotion_deadline_ms;
                if deadman_expired || ipc_silent || self.preempted_external_source(now_ms).is_some()
                {
                    self.vel_requested = [0.0; 3];
                    self.vel_published = [0.0; 3];
                    self.zero_vel_tail_remaining = ZERO_VEL_TAIL_FRAMES;
                    self.takeover_started_ms = None;
                    self.mc_source_acquired = false;
                    self.state = X2RuntimeState::IdleStand;
                    if self.active_nav_task_id.is_none() {
                        self.motion_owner = MotionOwner::None;
                    }
                    self.published_velocity_count =
                        self.published_velocity_count.saturating_add(1);
                    actions.push(RosAction::PubVelocity {
                        source: INPUT_SOURCE_NAME.into(),
                        forward_velocity: 0.0,
                        lateral_velocity: 0.0,
                        angular_velocity: 0.0,
                    });
                } else {
                    let bounds = self.effective_speed_bounds();
                    let (vx, vy, wz) = bounds.clamp(
                        self.vel_published[0],
                        self.vel_published[1],
                        self.vel_published[2],
                    );
                    self.vel_published = [vx, vy, wz];
                    self.published_velocity_count =
                        self.published_velocity_count.saturating_add(1);
                    actions.push(RosAction::PubVelocity {
                        source: INPUT_SOURCE_NAME.into(),
                        forward_velocity: vx,
                        lateral_velocity: vy,
                        angular_velocity: wz,
                    });
                }
            }
            X2RuntimeState::TransitionToUpper | X2RuntimeState::TransitionToHead => {
                if now_ms >= self.mode_transition_deadline_ms {
                    self.mode_transition_req_id = None;
                    self.state = X2RuntimeState::FaultBlocked;
                    self.last_fault_error = Some("mode_transition_timeout".into());
                }
            }
            X2RuntimeState::UpperBodyActive => {
                if self.upper_initialized {
                    let ipc_silent = self.last_ipc_activity_ms > 0
                        && now_ms.saturating_sub(self.last_ipc_activity_ms)
                            > IPC_UPPER_WATCHDOG_MS;
                    if ipc_silent {
                        // Hold safe current posture on IPC disconnect (never jump)
                        self.upper_requested_arm = self.upper_published_arm;
                        self.upper_requested_claw = self.upper_published_claw;
                        self.upper_requested_head = self.upper_published_head;
                    }
                    let max_arm_step = self.upper_max_vel_rad_s * CONTROL_DT_S;
                    for i in 0..14 {
                        let (lo, hi) = self.arm_limits[i];
                        let target = self.upper_requested_arm[i].clamp(lo, hi);
                        let delta = (target - self.upper_published_arm[i])
                            .clamp(-max_arm_step, max_arm_step);
                        self.upper_published_arm[i] =
                            (self.upper_published_arm[i] + delta).clamp(lo, hi);
                    }
                    for i in 0..2 {
                        let (lo, hi) = HEAD_URDF_LIMITS[i];
                        let target = self.upper_requested_head[i].clamp(lo, hi);
                        let delta = (target - self.upper_published_head[i])
                            .clamp(-max_arm_step, max_arm_step);
                        self.upper_published_head[i] =
                            (self.upper_published_head[i] + delta).clamp(lo, hi);
                    }
                    let max_claw_step = self.default_max_claw_vel_per_s * CONTROL_DT_S;
                    for i in 0..2 {
                        let target = self.upper_requested_claw[i].clamp(0.0, 1.0);
                        let delta = (target - self.upper_published_claw[i])
                            .clamp(-max_claw_step, max_claw_step);
                        self.upper_published_claw[i] =
                            (self.upper_published_claw[i] + delta).clamp(0.0, 1.0);
                    }
                    actions.push(self.build_upper_body_action(1));
                }
            }
            X2RuntimeState::HeadOnly => {
                if self.head_initialized {
                    let max_step = self.default_max_arm_vel_rad_s * CONTROL_DT_S;
                    for i in 0..2 {
                        let (lo, hi) = HEAD_URDF_LIMITS[i];
                        let target = self.upper_requested_head[i].clamp(lo, hi);
                        let delta =
                            (target - self.upper_published_head[i]).clamp(-max_step, max_step);
                        self.upper_published_head[i] =
                            (self.upper_published_head[i] + delta).clamp(lo, hi);
                    }
                    actions.push(self.build_upper_body_action(0));
                }
            }
            X2RuntimeState::StoppingToStand => {
                if self.is_passive_or_damping(now_ms) {
                    self.stop_phase = None;
                    self.stop_state = StopState::Idle;
                    self.stop_error = None;
                    self.last_fault_error = None;
                    self.state = X2RuntimeState::IdleStand;
                } else if now_ms >= self.stop_deadline_ms {
                    self.stop_phase = None;
                    self.stop_state = StopState::StopFailed;
                    self.stop_error = Some(match &self.last_stop_mc_error {
                        Some(mc_err) => {
                            format!("stop_and_stand_mc_busy:{mc_err}")
                        }
                        None => "stop_and_stand_convergence_timeout".into(),
                    });
                    self.last_fault_error = self.stop_error.clone();
                    self.state = X2RuntimeState::FaultBlocked;
                } else {
                    match self.stop_phase {
                        Some(StopPhase::WaitSettle { until_ms }) => {
                            if self.is_stand_stable(now_ms) {
                                self.stop_phase = None;
                                self.stop_state = StopState::StoodStable;
                                self.stop_error = None;
                                self.last_fault_error = None;
                                self.state = X2RuntimeState::IdleStand;
                            } else if now_ms >= until_ms {
                                let req_id = self.alloc_req_id();
                                self.stop_phase = Some(StopPhase::RequestStand {
                                    next_retry_ms: now_ms + STOP_RETRY_INTERVAL_MS,
                                    inflight_req_id: Some(req_id),
                                });
                                actions.push(RosAction::SetMcAction {
                                    req_id,
                                    source: INPUT_SOURCE_NAME.into(),
                                    action_desc: "STAND_DEFAULT".into(),
                                });
                            }
                        }
                        Some(StopPhase::ZeroTail { remaining_frames }) => {
                            self.published_velocity_count =
                                self.published_velocity_count.saturating_add(1);
                            actions.push(RosAction::PubVelocity {
                                source: INPUT_SOURCE_NAME.into(),
                                forward_velocity: 0.0,
                                lateral_velocity: 0.0,
                                angular_velocity: 0.0,
                            });
                            if remaining_frames <= 1 {
                                let req_id = self.alloc_req_id();
                                self.stop_phase = Some(StopPhase::RequestStand {
                                    next_retry_ms: now_ms + STOP_RETRY_INTERVAL_MS,
                                    inflight_req_id: Some(req_id),
                                });
                                actions.push(RosAction::SetMcAction {
                                    req_id,
                                    source: INPUT_SOURCE_NAME.into(),
                                    action_desc: "STAND_DEFAULT".into(),
                                });
                            } else {
                                self.stop_phase = Some(StopPhase::ZeroTail {
                                    remaining_frames: remaining_frames - 1,
                                });
                            }
                        }
                        Some(StopPhase::RequestStand {
                            next_retry_ms,
                            inflight_req_id: None,
                        }) => {
                            if now_ms >= next_retry_ms {
                                let req_id = self.alloc_req_id();
                                self.stop_phase = Some(StopPhase::RequestStand {
                                    next_retry_ms: now_ms + STOP_RETRY_INTERVAL_MS,
                                    inflight_req_id: Some(req_id),
                                });
                                actions.push(RosAction::SetMcAction {
                                    req_id,
                                    source: INPUT_SOURCE_NAME.into(),
                                    action_desc: "STAND_DEFAULT".into(),
                                });
                            }
                        }
                        Some(StopPhase::RequestStand {
                            inflight_req_id: Some(_),
                            ..
                        }) => {}
                        Some(StopPhase::WaitStable) => {
                            if self.is_stand_stable(now_ms) {
                                self.stop_phase = None;
                                self.stop_state = StopState::StoodStable;
                                self.stop_error = None;
                                self.last_fault_error = None;
                                self.state = X2RuntimeState::IdleStand;
                            }
                        }
                        None => {}
                    }
                }
            }
        }
        actions
    }

    pub fn snapshot(&self, now_ms: u64) -> X2RuntimeSnapshot {
        let ros2_connected = self
            .ros2_last_rx_ms
            .is_some_and(|t| now_ms.saturating_sub(t) < 2000);
        let mut blockers = Vec::new();
        let mut faults = Vec::new();

        if !self.writable {
            blockers.push("runtime_read_only".into());
        }
        if !ros2_connected {
            blockers.push("ros2_bridge_disconnected".into());
            faults.push(X2FaultEntry {
                source: "ros2".into(),
                code: "ros2_bridge_disconnected".into(),
                message: "未收到 AimDK ROS 2 遥测数据".into(),
                hint: "检查 /home/agi/.aima/env/bashrc 与 FastDDS 10.0.1.41 通信".into(),
            });
        }

        // System state
        let system = match &self.telemetry.sm {
            Some(sm) => {
                let age = now_ms.saturating_sub(sm.received_mono_ms);
                let stale = age >= SM_STALE_MS;
                if stale {
                    blockers.push("sm_system_state_stale".into());
                } else if sm.cur_state != "Business" {
                    blockers.push(format!("system_state_not_business:{}", sm.cur_state));
                    faults.push(X2FaultEntry {
                        source: "system_manager".into(),
                        code: sm.cur_state.clone(),
                        message: format!("系统当前处于 {} 模式（高级控制需要 Business 模式）", sm.cur_state),
                        hint: "切回 Business 正常运行模式并确认急停释放".into(),
                    });
                }
                X2SystemTelemetry {
                    cur_state: sm.cur_state.clone(),
                    cur_status: sm.cur_status,
                    age_ms: Some(age),
                    stale,
                }
            }
            None => {
                blockers.push("sm_system_state_unavailable".into());
                X2SystemTelemetry {
                    stale: true,
                    ..Default::default()
                }
            }
        };

        // MC state
        let left_ht = self
            .telemetry
            .hand
            .as_ref()
            .map(|h| h.left_hand_type)
            .unwrap_or(0);
        let right_ht = self
            .telemetry
            .hand
            .as_ref()
            .map(|h| h.right_hand_type)
            .unwrap_or(0);
        let mc = match &self.telemetry.mc {
            Some(m) => {
                let age = now_ms.saturating_sub(m.received_mono_ms);
                let stale = age >= MC_STALE_MS;
                if stale {
                    blockers.push("mc_common_state_stale".into());
                }
                if m.body_status == MC_BODY_FALLING {
                    blockers.push("robot_body_status_falling".into());
                    faults.push(X2FaultEntry {
                        source: "mc".into(),
                        code: "body_status_falling".into(),
                        message: "运控报告本体处于跌倒状态".into(),
                        hint: "立即现场保护并确认机器人站立状态".into(),
                    });
                }
                X2McTelemetry {
                    action_desc: m.action_desc.clone(),
                    action_status: m.action_status,
                    fsm_state: m.fsm_state,
                    body_status: m.body_status,
                    input_source_name: m.input_source_name.clone(),
                    input_source_priority: m.input_source_priority,
                    input_source_timeout_ms: m.input_source_timeout_ms,
                    left_hand_status: m.left_hand_status,
                    right_hand_status: m.right_hand_status,
                    left_hand_type: left_ht,
                    right_hand_type: right_ht,
                    speed_mode: m.speed_mode,
                    speed_bounds: m.speed_bounds,
                    age_ms: Some(age),
                    stale,
                }
            }
            None => {
                blockers.push("mc_common_state_unavailable".into());
                X2McTelemetry {
                    stale: true,
                    ..Default::default()
                }
            }
        };

        let preempted = self.preempted_external_source(now_ms);
        if let Some(ext) = &preempted {
            blockers.push(format!("preempted_by_external_source:{ext}"));
            faults.push(X2FaultEntry {
                source: "input_source".into(),
                code: format!("preempted_by_{ext}"),
                message: format!("控制权当前被外部输入源 ({ext}) 占用"),
                hint: "松开物理遥控手柄或释放手机 APP 接管后再操作".into(),
            });
        }

        // PMU
        let pmu = match &self.telemetry.pmu {
            Some(p) => {
                let age = now_ms.saturating_sub(p.received_mono_ms);
                X2PmuTelemetry {
                    battery_pct: p.battery_pct,
                    battery_voltage: p.battery_voltage,
                    battery_current: p.battery_current,
                    battery_temp: p.battery_temp,
                    pmu_temp: p.pmu_temp,
                    orin_voltage: p.orin_voltage,
                    orin_current: p.orin_current,
                    age_ms: Some(age),
                    stale: age >= PMU_HDS_STALE_MS,
                }
            }
            None => X2PmuTelemetry {
                stale: true,
                ..Default::default()
            },
        };

        // HDS
        let fatal_active = self.is_hds_fatal();
        let hds = match &self.telemetry.hds {
            Some(h) => {
                let age = now_ms.saturating_sub(h.received_mono_ms);
                for a in &h.alerts {
                    faults.push(X2FaultEntry {
                        source: "hds".into(),
                        code: a.code.clone(),
                        message: format!("HDS 告警码: {}", a.code),
                        hint: "排查硬件诊断告警，确认是否允许执行动作".into(),
                    });
                }
                if fatal_active {
                    blockers.push("hds_fatal_alert_active".into());
                }
                X2HdsTelemetry {
                    alerts: h.alerts.clone(),
                    fatal_active,
                    age_ms: Some(age),
                    stale: age >= PMU_HDS_STALE_MS,
                }
            }
            None => X2HdsTelemetry {
                stale: true,
                ..Default::default()
            },
        };

        // Joints (31 body + 2 claw = 33)
        let mut joints = Vec::with_capacity(33);
        let upper_active = self.state == X2RuntimeState::UpperBodyActive && self.upper_initialized;
        let head_active = self.state == X2RuntimeState::HeadOnly && self.head_initialized;

        push_group_joints(
            &mut joints,
            "arm",
            &ARM_JOINT_NAMES,
            self.telemetry.arm.as_ref(),
            self.telemetry.temp_udcu.as_ref(),
            now_ms,
            if upper_active {
                Some(&self.upper_requested_arm[..])
            } else {
                None
            },
            if upper_active {
                Some(&self.upper_published_arm[..])
            } else {
                None
            },
        );
        push_group_joints(
            &mut joints,
            "leg",
            &LEG_JOINT_NAMES,
            self.telemetry.leg.as_ref(),
            self.telemetry.temp_ddcu.as_ref(),
            now_ms,
            None,
            None,
        );
        push_group_joints(
            &mut joints,
            "waist",
            &WAIST_JOINT_NAMES,
            self.telemetry.waist.as_ref(),
            self.telemetry.temp_ddcu.as_ref(),
            now_ms,
            None,
            None,
        );
        push_group_joints(
            &mut joints,
            "head",
            &HEAD_JOINT_NAMES,
            self.telemetry.head.as_ref(),
            self.telemetry.temp_udcu.as_ref(),
            now_ms,
            if head_active {
                Some(&self.upper_requested_head[..])
            } else {
                None
            },
            if head_active {
                Some(&self.upper_published_head[..])
            } else {
                None
            },
        );

        // Claws (2)
        let hand_age = self
            .telemetry
            .hand
            .as_ref()
            .map(|h| now_ms.saturating_sub(h.received_mono_ms));
        let hand_stale = hand_age.is_none_or(|a| a >= JOINT_IMU_STALE_MS);
        for (idx, side_name) in CLAW_JOINT_NAMES.iter().enumerate() {
            let raw = self.telemetry.hand.as_ref().and_then(|h| {
                if idx == 0 {
                    h.left_hands.first()
                } else {
                    h.right_hands.first()
                }
            });
            let htype = if idx == 0 { left_ht } else { right_ht };
            if self.telemetry.hand.is_some() && htype != HAND_TYPE_OMNIPICKER_CLAW {
                blockers.push(format!("{side_name}_hand_type_mismatch:{htype}"));
            }
            if let Some(r) = raw {
                if r.error_code != 0 {
                    blockers.push(format!("{side_name}_faultcode:{}", r.error_code));
                    faults.push(X2FaultEntry {
                        source: "hand".into(),
                        code: format!("claw_fault_{}", r.error_code),
                        message: format!("{side_name} 故障码 {}", r.error_code),
                        hint: "检查夹爪供电与通讯".into(),
                    });
                }
            }
            joints.push(X2JointTelemetry {
                group: "hand".into(),
                name: (*side_name).into(),
                requested: if upper_active {
                    Some(self.upper_requested_claw[idx])
                } else {
                    None
                },
                published: if upper_active {
                    Some(self.upper_published_claw[idx])
                } else {
                    None
                },
                feedback: raw.map(|r| r.position),
                velocity: raw.map(|r| r.velocity),
                effort: raw.map(|r| r.effort),
                motor_temp: None,
                board_temp: None,
                mcu_temp: None,
                vbus: None,
                error_code: raw.map(|r| r.error_code).unwrap_or(0),
                state: raw.and_then(|r| r.state),
                age_ms: hand_age,
                stale: hand_stale,
            });
        }

        if self
            .telemetry
            .arm
            .as_ref()
            .is_none_or(|g| now_ms.saturating_sub(g.received_mono_ms) >= JOINT_IMU_STALE_MS)
        {
            blockers.push("arm_joint_feedback_stale".into());
        }
        if self
            .telemetry
            .leg
            .as_ref()
            .is_none_or(|g| now_ms.saturating_sub(g.received_mono_ms) >= JOINT_IMU_STALE_MS)
        {
            blockers.push("leg_joint_feedback_stale".into());
        }

        // Dual IMU
        let imu = vec![
            build_imu(
                "torso",
                "/aima/hal/imu/torso/state",
                self.telemetry.imu_torso.as_ref(),
                now_ms,
            ),
            build_imu(
                "chest",
                "/aima/hal/imu/chest/state",
                self.telemetry.imu_chest.as_ref(),
                now_ms,
            ),
        ];

        if let Some(err) = &self.last_fault_error {
            faults.push(X2FaultEntry {
                source: "runtime".into(),
                code: err.clone(),
                message: format!("Runtime 控制状态异常: {err}"),
                hint: "检查 MC 模式、输入源或点击「停止并恢复站立」重置".into(),
            });
        }
        if let Some(err) = &self.stop_error {
            faults.push(X2FaultEntry {
                source: "stop_and_stand".into(),
                code: err.clone(),
                message: format!("恢复站立失败: {err}"),
                hint: "查看原始 SetMcAction 返回码并确认现场安全".into(),
            });
        }

        let deadman_remaining_ms = if self.state == X2RuntimeState::Locomotion {
            self.locomotion_deadline_ms.saturating_sub(now_ms)
        } else {
            0
        };

        let slam = {
            let tm = self.telemetry.task_master.as_ref();
            let tm_age = tm.map(|t| now_ms.saturating_sub(t.received_mono_ms));
            let tm_stale = tm_age.is_none_or(|a| a >= TASK_MASTER_STALE_MS);
            let lo = self.telemetry.lidar_odom.as_ref();
            let lo_age = lo.map(|o| now_ms.saturating_sub(o.received_mono_ms));
            let lo_stale = lo_age.is_none_or(|a| a >= LIDAR_ODOM_STALE_MS);
            let mo = self.telemetry.mapping_odom.as_ref();
            let mo_age = mo.map(|o| now_ms.saturating_sub(o.received_mono_ms));
            let mo_stale = mo_age.is_none_or(|a| a >= MAPPING_ODOM_STALE_MS);
            let main_state = tm.map(|t| t.main_state).unwrap_or(TM_MAIN_STATE_IDLE);
            let slam_state = tm.map(|t| t.slam_state).unwrap_or(SLAM_STATE_IDLE);
            X2SlamTelemetry {
                main_state,
                main_state_label: tm_main_state_label(main_state).into(),
                sub_state: tm.map(|t| t.sub_state).unwrap_or(0),
                slam_state,
                slam_state_label: slam_state_label(slam_state).into(),
                loc_map_id: tm.map(|t| t.loc_map_id).unwrap_or(0),
                loc_map_name: tm.map(|t| t.loc_map_name.clone()).unwrap_or_default(),
                task_master_age_ms: tm_age,
                task_master_stale: tm_stale,
                pose_map: lo.map(|o| o.pose),
                lidar_odom_age_ms: lo_age,
                lidar_odom_stale: lo_stale,
                mapping_pose: mo.map(|o| o.pose),
                mapping_odom_age_ms: mo_age,
                mapping_odom_stale: mo_stale,
            }
        };

        let nav = {
            let pnc = self.telemetry.pnc_response.as_ref();
            let status = pnc.map(|p| p.task_status).unwrap_or(PNC_STATUS_UNKNOWN);
            X2NavRuntimeTelemetry {
                active_task_id: self.active_nav_task_id,
                active_map_id: self.active_nav_map_id,
                pnc_task_status: status,
                pnc_status_label: pnc_status_label(status).into(),
                pnc_response_task_id: pnc.map(|p| p.task_id),
                pnc_response_map_id: pnc.map(|p| p.map_id),
                pnc_response_age_ms: pnc.map(|p| now_ms.saturating_sub(p.received_mono_ms)),
                requested_target: self.requested_nav_target,
                input_source_disabled_for_pnc: self.input_source_disabled_for_pnc,
                last_error: self.last_nav_error.clone(),
            }
        };

        X2RuntimeSnapshot {
            schema: RUNTIME_SNAPSHOT_SCHEMA.into(),
            robot_family: "x2".into(),
            robot_sn: self.robot_sn.clone(),
            sku: self.sku.clone(),
            firmware_version: self.firmware_version.clone(),
            runtime_session: self.runtime_session.clone(),
            runtime_read_only: !self.writable,
            writable: self.writable,
            state: self.state,
            motion_owner: self.motion_owner,
            execution_epoch: self.execution_epoch,
            input_source_registered: self.input_source_registered,
            input_source_name: INPUT_SOURCE_NAME.into(),
            input_source_priority: INPUT_SOURCE_PRIORITY,
            preempted_by_external_source: preempted,
            stop_state: self.stop_state,
            stop_error: self.stop_error.clone(),
            published_velocity_count: self.published_velocity_count,
            published_upper_body_count: self.published_upper_body_count,
            velocity: X2VelocityCommandState {
                requested: self.vel_requested,
                published: self.vel_published,
                active: self.state == X2RuntimeState::Locomotion,
                deadman_remaining_ms,
            },
            effective_speed_bounds: self.effective_speed_bounds(),
            config_speed_bounds: self.config_speed_bounds,
            ros2_connected,
            media_connected: self.media_connected,
            mc,
            system,
            pmu,
            hds,
            joints,
            imu,
            vision: self.vision_health.clone(),
            lidar: self.lidar_health.clone(),
            slam,
            nav,
            blockers,
            faults,
            error: self.last_fault_error.clone(),
            snapshot_mono_ms: now_ms,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn push_group_joints(
    out: &mut Vec<X2JointTelemetry>,
    group: &str,
    names: &[&str],
    raw_group: Option<&RawJointGroup>,
    temp_group: Option<&RawJointTempGroup>,
    now_ms: u64,
    requested: Option<&[f64]>,
    published: Option<&[f64]>,
) {
    let age = raw_group.map(|g| now_ms.saturating_sub(g.received_mono_ms));
    let stale = age.is_none_or(|a| a >= JOINT_IMU_STALE_MS);
    let temp_fresh = temp_group.filter(|tg| now_ms.saturating_sub(tg.received_mono_ms) < 5000);
    for (idx, name) in names.iter().enumerate() {
        let raw = raw_group.and_then(|g| g.joints.iter().find(|j| j.name == *name));
        let temp = temp_fresh.and_then(|tg| tg.joints.iter().find(|j| j.name == *name));
        out.push(X2JointTelemetry {
            group: group.into(),
            name: (*name).into(),
            requested: requested.and_then(|arr| arr.get(idx).copied()),
            published: published.and_then(|arr| arr.get(idx).copied()),
            feedback: raw.map(|r| r.position),
            velocity: raw.map(|r| r.velocity),
            effort: raw.map(|r| r.effort),
            motor_temp: temp.map(|t| t.motor_temp),
            board_temp: temp.map(|t| t.board_temp),
            mcu_temp: temp.map(|t| t.mcu_temp),
            vbus: temp.map(|t| t.vbus),
            error_code: raw.map(|r| r.error_code).unwrap_or(0),
            state: raw.and_then(|r| r.state),
            age_ms: age,
            stale,
        });
    }
}

fn quat_to_rpy_deg(q: [f64; 4]) -> [f64; 3] {
    let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll = sinr_cosp.atan2(cosr_cosp).to_degrees();
    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = sinp.asin().to_degrees();
    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    let yaw = siny_cosp.atan2(cosy_cosp).to_degrees();
    [roll, pitch, yaw]
}

fn build_imu(name: &str, topic: &str, raw: Option<&RawImu>, now_ms: u64) -> X2ImuTelemetry {
    match raw {
        Some(r) => {
            let age = now_ms.saturating_sub(r.received_mono_ms);
            X2ImuTelemetry {
                name: name.into(),
                topic: topic.into(),
                ori_xyzw: Some(r.ori_xyzw),
                rpy_deg: Some(quat_to_rpy_deg(r.ori_xyzw)),
                angular_vel: Some(r.angular_vel),
                linear_acc: Some(r.linear_acc),
                age_ms: Some(age),
                stale: age >= JOINT_IMU_STALE_MS,
            }
        }
        None => X2ImuTelemetry {
            name: name.into(),
            topic: topic.into(),
            stale: true,
            ..Default::default()
        },
    }
}

pub fn default_vision_health() -> Vec<X2VisionStreamHealth> {
    vec![
        X2VisionStreamHealth {
            id: "rgbd_rgb".into(),
            label: "前视 RGB-D 彩色".into(),
            topic: "/aima/hal/sensor/rgbd_head_front/rgb_image/compressed".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "front_center".into(),
            label: "头部前视居中 RGB".into(),
            topic: "/aima/hal/sensor/rgb_head_front_center/rgb_image/compressed".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "rear".into(),
            label: "头部后视 RGB".into(),
            topic: "/aima/hal/sensor/rgb_head_rear/rgb_image/compressed".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "stereo_left".into(),
            label: "前视双目左 RGB".into(),
            topic: "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "stereo_right".into(),
            label: "前视双目右 RGB".into(),
            topic: "/aima/hal/sensor/stereo_head_front_right/rgb_image/compressed".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "wrist_left_rgb".into(),
            label: "左夹爪 D405 RGB".into(),
            topic: "/aima/hal/sensor/rgbd_wrist_left/rgb_image/compressed (V4L2)".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "wrist_right_rgb".into(),
            label: "右夹爪 D405 RGB".into(),
            topic: "/aima/hal/sensor/rgbd_wrist_right/rgb_image/compressed (V4L2)".into(),
            stale: true,
            ..Default::default()
        },
        X2VisionStreamHealth {
            id: "rgbd_depth_color".into(),
            label: "前视 RGB-D 深度伪彩".into(),
            topic: "/aima/hal/sensor/rgbd_head_front/depth_image".into(),
            stale: true,
            depth_stats: Some(X2DepthStats::default()),
            ..Default::default()
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fresh_telemetry(now_ms: u64, arm_pos: [f64; 14], claw_pos: [f64; 2]) -> RosTelemetryFrame {
        RosTelemetryFrame {
            arm: Some(RawJointGroup {
                received_mono_ms: now_ms,
                joints: ARM_JOINT_NAMES
                    .iter()
                    .enumerate()
                    .map(|(i, n)| RawJoint {
                        name: (*n).into(),
                        position: arm_pos[i],
                        ..Default::default()
                    })
                    .collect(),
            }),
            leg: Some(RawJointGroup {
                received_mono_ms: now_ms,
                joints: LEG_JOINT_NAMES
                    .iter()
                    .map(|n| RawJoint {
                        name: (*n).into(),
                        ..Default::default()
                    })
                    .collect(),
            }),
            waist: Some(RawJointGroup {
                received_mono_ms: now_ms,
                joints: WAIST_JOINT_NAMES
                    .iter()
                    .map(|n| RawJoint {
                        name: (*n).into(),
                        ..Default::default()
                    })
                    .collect(),
            }),
            head: Some(RawJointGroup {
                received_mono_ms: now_ms,
                joints: HEAD_JOINT_NAMES
                    .iter()
                    .map(|n| RawJoint {
                        name: (*n).into(),
                        ..Default::default()
                    })
                    .collect(),
            }),
            hand: Some(RawHandGroup {
                received_mono_ms: now_ms,
                left_hand_type: HAND_TYPE_OMNIPICKER_CLAW,
                right_hand_type: HAND_TYPE_OMNIPICKER_CLAW,
                left_hands: vec![RawJoint {
                    name: "left_claw_joint".into(),
                    position: claw_pos[0],
                    ..Default::default()
                }],
                right_hands: vec![RawJoint {
                    name: "right_claw_joint".into(),
                    position: claw_pos[1],
                    ..Default::default()
                }],
            }),
            mc: Some(RawMcState {
                received_mono_ms: now_ms,
                action_desc: "STAND_DEFAULT".into(),
                action_status: MC_ACTION_STATUS_RUNNING,
                fsm_state: MC_FSM_SAFE,
                body_status: MC_BODY_STAND,
                input_source_name: INPUT_SOURCE_NAME.into(),
                input_source_priority: INPUT_SOURCE_PRIORITY,
                input_source_timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
                left_hand_status: 2,
                right_hand_status: 2,
                speed_mode: 1,
                speed_bounds: Some(SpeedBounds {
                    forward: SpeedBound { min: -1.0, max: 0.8 },
                    lateral: SpeedBound { min: -1.0, max: 1.0 },
                    angular: SpeedBound { min: -1.0, max: 1.0 },
                }),
            }),
            sm: Some(RawSmState {
                received_mono_ms: now_ms,
                cur_state: "Business".into(),
                cur_status: 1,
            }),
            hds: Some(RawHdsState {
                received_mono_ms: now_ms,
                alerts: vec![],
            }),
            ..Default::default()
        }
    }

    fn make_sm(writable: bool) -> X2StateMachine {
        X2StateMachine::new(
            writable,
            "X220026C3Z0041".into(),
            "X2 Ultra".into(),
            "v1.1.4".into(),
            "test-session".into(),
            SpeedBounds::default(),
            ARM_URDF_LIMITS,
            DEFAULT_MAX_ARM_VEL_RAD_S,
            DEFAULT_MAX_CLAW_VEL_PER_S,
            "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling".into(),
        )
    }

    #[test]
    fn readonly_mode_rejects_all_writes_and_emits_zero_actions() {
        let mut sm = make_sm(false);
        sm.update_telemetry(fresh_telemetry(1000, STOW_ARM_POSE, [0.2, 0.3]), 1000);
        assert!(sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "r1".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1000
            )
            .is_err());
        assert!(sm
            .handle_command(
                X2Command::StopAndStand {
                    request_id: "r2".into(),
                    reason: None,
                },
                1000
            )
            .is_err());
        assert!(sm.tick_50hz(1020).is_empty());
        assert_eq!(sm.published_velocity_count, 0);
    }

    #[test]
    fn locomotion_clamps_bounds_and_deadman_auto_zeros() {
        let mut sm = make_sm(true);
        sm.update_telemetry(fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]), 1000);
        let actions = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "loc1".into(),
                    vx_m_s: 0.9, // exceeds config cap 0.4
                    vy_m_s: -0.9, // exceeds config cap -0.6
                    wz_rad_s: 0.8, // exceeds config cap 0.5
                    ttl_ms: 300,
                }),
                1000,
            )
            .unwrap();
        // Registers input source on first locomotion
        assert!(matches!(
            actions.first(),
            Some(RosAction::RegisterInputSource { priority: 55, .. })
        ));
        let tick_actions = sm.tick_50hz(1020);
        assert_eq!(
            tick_actions,
            vec![RosAction::PubVelocity {
                source: INPUT_SOURCE_NAME.into(),
                forward_velocity: 0.4,
                lateral_velocity: -0.6,
                angular_velocity: 0.5,
            }]
        );
        // After 300 ms dead-man expires -> auto zero and transitions to IdleStand
        sm.update_telemetry(fresh_telemetry(1320, STOW_ARM_POSE, [0.0, 0.0]), 1320);
        let expired = sm.tick_50hz(1320);
        assert_eq!(sm.state, X2RuntimeState::IdleStand);
        assert_eq!(
            expired,
            vec![RosAction::PubVelocity {
                source: INPUT_SOURCE_NAME.into(),
                forward_velocity: 0.0,
                lateral_velocity: 0.0,
                angular_velocity: 0.0,
            }]
        );
    }

    #[test]
    fn upper_body_bumpless_transfer_and_ramp_and_decoupled_claw() {
        let mut sm = make_sm(true);
        let measured_arm = STOW_ARM_POSE;
        sm.update_telemetry(fresh_telemetry(1000, measured_arm, [0.25, 0.75]), 1000);
        let actions = sm
            .handle_command(
                X2Command::SetMode(X2ModeRequest {
                    request_id: "m1".into(),
                    mode: X2Mode::UpperBody,
                }),
                1000,
            )
            .unwrap();
        let req_id = match actions.first() {
            Some(RosAction::SetMcAction { req_id, action_desc, .. }) => {
                assert_eq!(action_desc, "UPPERBODY_REMOTE_SPLIT");
                *req_id
            }
            _ => panic!("expected SetMcAction"),
        };
        let init_actions = sm.on_service_result(
            ServiceResult {
                op: "set_mc_action".into(),
                req_id,
                ok: true,
                code: 0,
                status: 1,
                message: String::new(),
                payload: None,
            },
            1050,
        );
        // First published upper-body frame MUST equal measured pose (bumpless), NOT 0.0!
        match init_actions.first() {
            Some(RosAction::PubUpperBody {
                hand_sub_mode,
                arm_pos,
                hand_pos,
                ..
            }) => {
                assert_eq!(*hand_sub_mode, 1);
                assert_eq!(*arm_pos, measured_arm);
                assert_eq!(*hand_pos, vec![0.25, 0.75]);
            }
            _ => panic!("expected initial bumpless PubUpperBody"),
        }
        // Decoupled left claw update leaves arms & right claw untouched
        sm.handle_command(
            X2Command::UpperBodyTarget(X2UpperBodyTargetRequest {
                request_id: "c1".into(),
                arm_pos: None,
                head_pos: None,
                left_claw: Some(1.0),
                right_claw: None,
                preset: None,
                max_vel_rad_s: None,
            }),
            1060,
        )
        .unwrap();
        let next = sm.tick_50hz(1080);
        match next.first() {
            Some(RosAction::PubUpperBody {
                arm_pos, hand_pos, ..
            }) => {
                assert_eq!(*arm_pos, measured_arm);
                assert!((hand_pos[0] - 0.28).abs() < 1e-6); // 0.25 + 1.5*0.02
                assert!((hand_pos[1] - 0.75).abs() < 1e-6); // unchanged!
            }
            _ => panic!("expected ramped PubUpperBody"),
        }
    }

    #[test]
    fn stop_and_stand_converges_with_busy_retry_to_stood_stable() {
        let mut sm = make_sm(true);
        sm.update_telemetry(fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]), 1000);
        let _ = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "l1".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1000,
            )
            .unwrap();
        let epoch_before = sm.execution_epoch;
        let stop_actions = sm
            .handle_command(
                X2Command::StopAndStand {
                    request_id: "s1".into(),
                    reason: Some("operator".into()),
                },
                1020,
            )
            .unwrap();
        assert!(sm.execution_epoch > epoch_before);
        assert!(matches!(
            stop_actions.first(),
            Some(RosAction::PubPncTaskRequest {
                task_request: PNC_TASK_REQ_STOP,
                ..
            })
        ));
        assert_eq!(sm.stop_state, StopState::Stopping);

        // 10 zero-velocity tail frames -> then SetMcAction(STAND_DEFAULT)
        let mut stand_req_id = None;
        for step in 1..=10 {
            let t = 1020 + step * 20;
            sm.update_telemetry(fresh_telemetry(t, STOW_ARM_POSE, [0.0, 0.0]), t);
            let acts = sm.tick_50hz(t);
            for a in acts {
                if let RosAction::SetMcAction { req_id, action_desc, .. } = a {
                    assert_eq!(action_desc, "STAND_DEFAULT");
                    stand_req_id = Some(req_id);
                }
            }
        }
        let req1 = stand_req_id.expect("SetMcAction(STAND_DEFAULT) after 10 zero frames");
        // Simulate MovingBusy=8 retry
        sm.on_service_result(
            ServiceResult {
                op: "set_mc_action".into(),
                req_id: req1,
                ok: false,
                code: 8,
                status: 2,
                message: "MovingBusy".into(),
                payload: None,
            },
            1240,
        );
        assert_eq!(sm.stop_state, StopState::Stopping);
        // After STOP_RETRY_INTERVAL_MS backoff, retries SetMcAction
        let retry_t = 1240 + STOP_RETRY_INTERVAL_MS + 10;
        sm.update_telemetry(fresh_telemetry(retry_t, STOW_ARM_POSE, [0.0, 0.0]), retry_t);
        let retry_acts = sm.tick_50hz(retry_t);
        let req2 = match retry_acts.first() {
            Some(RosAction::SetMcAction { req_id, .. }) => *req_id,
            _ => panic!("expected retried SetMcAction"),
        };
        sm.on_service_result(
            ServiceResult {
                op: "set_mc_action".into(),
                req_id: req2,
                ok: true,
                code: 0,
                status: 1,
                message: String::new(),
                payload: None,
            },
            retry_t + 20,
        );
        sm.update_telemetry(fresh_telemetry(retry_t + 40, STOW_ARM_POSE, [0.0, 0.0]), retry_t + 40);
        let _ = sm.tick_50hz(retry_t + 40);
        assert_eq!(sm.stop_state, StopState::StoodStable);
        assert_eq!(sm.state, X2RuntimeState::IdleStand);
    }

    #[test]
    fn sticky_app_proxy_allows_takeover_and_succeeds_when_mc_switches() {
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]);
        frame.mc.as_mut().unwrap().input_source_name = "app_proxy".into();
        sm.update_telemetry(frame, 1000);
        // Sticky historical app_proxy must NOT deadlock idle state or reject initial command
        assert_eq!(sm.snapshot(1000).preempted_by_external_source, None);
        let acts = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "l-takeover".into(),
                    vx_m_s: 0.0,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.3,
                    ttl_ms: 400,
                }),
                1000,
            )
            .expect("sticky app_proxy should allow takeover attempt");
        assert!(acts
            .iter()
            .any(|a| matches!(a, RosAction::RegisterInputSource { .. })));
        assert_eq!(sm.state, X2RuntimeState::Locomotion);

        // Within grace window, MC switches to embodied_edge.x2 after receiving non-zero velocity
        let mut frame2 = fresh_telemetry(1150, STOW_ARM_POSE, [0.0, 0.0]);
        frame2.mc.as_mut().unwrap().input_source_name = INPUT_SOURCE_NAME.into();
        sm.update_telemetry(frame2, 1150);
        let tick_acts = sm.tick_50hz(1150);
        assert!(tick_acts.iter().any(|a| matches!(
            a,
            RosAction::PubVelocity {
                angular_velocity,
                ..
            } if (*angular_velocity - 0.3).abs() < 1e-6
        )));
        assert_eq!(sm.state, X2RuntimeState::Locomotion);
        assert_eq!(sm.snapshot(1150).preempted_by_external_source, None);
    }

    #[test]
    fn active_rc_blocks_after_takeover_grace_and_mid_motion_preempts_immediately() {
        // Part A: Active RC holding control rejects takeover after SOURCE_TAKEOVER_GRACE_MS
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]);
        frame.mc.as_mut().unwrap().input_source_name = "rc".into();
        sm.update_telemetry(frame, 1000);
        sm.handle_command(
            X2Command::Locomotion(X2LocomotionRequest {
                request_id: "l1".into(),
                vx_m_s: 0.2,
                vy_m_s: 0.0,
                wz_rad_s: 0.0,
                ttl_ms: 400,
            }),
            1000,
        )
        .expect("initial takeover attempt accepted");
        // Keep refreshing locomotion + RC telemetry past SOURCE_TAKEOVER_GRACE_MS
        for step in 1..=7 {
            let t = 1000 + step * 200;
            let mut f = fresh_telemetry(t, STOW_ARM_POSE, [0.0, 0.0]);
            f.mc.as_mut().unwrap().input_source_name = "rc".into();
            sm.update_telemetry(f, t);
            if t < 1000 + SOURCE_TAKEOVER_GRACE_MS {
                let _ = sm.handle_command(
                    X2Command::Locomotion(X2LocomotionRequest {
                        request_id: format!("l-{step}"),
                        vx_m_s: 0.2,
                        vy_m_s: 0.0,
                        wz_rad_s: 0.0,
                        ttl_ms: 400,
                    }),
                    t,
                );
            }
            let _ = sm.tick_50hz(t);
        }
        let t_after = 1000 + SOURCE_TAKEOVER_GRACE_MS + 200;
        assert_eq!(sm.state, X2RuntimeState::IdleStand);
        assert_eq!(
            sm.snapshot(t_after).preempted_by_external_source.as_deref(),
            Some("rc")
        );
        let err = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "l-blocked".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                t_after,
            )
            .unwrap_err();
        assert!(err.contains("preempted_by_external_source:rc"));

        // Part B: Mid-motion RC takeover after embodied_edge.x2 acquired preempts IMMEDIATELY (0ms grace)
        let mut sm2 = make_sm(true);
        let mut f0 = fresh_telemetry(2000, STOW_ARM_POSE, [0.0, 0.0]);
        f0.mc.as_mut().unwrap().input_source_name = INPUT_SOURCE_NAME.into();
        sm2.update_telemetry(f0, 2000);
        sm2.handle_command(
            X2Command::Locomotion(X2LocomotionRequest {
                request_id: "l-run".into(),
                vx_m_s: 0.2,
                vy_m_s: 0.0,
                wz_rad_s: 0.0,
                ttl_ms: 400,
            }),
            2000,
        )
        .unwrap();
        let mut f_rc = fresh_telemetry(2040, STOW_ARM_POSE, [0.0, 0.0]);
        f_rc.mc.as_mut().unwrap().input_source_name = "rc".into();
        sm2.update_telemetry(f_rc, 2040);
        let acts = sm2.tick_50hz(2040);
        assert_eq!(sm2.state, X2RuntimeState::IdleStand);
        assert_eq!(
            sm2.snapshot(2040).preempted_by_external_source.as_deref(),
            Some("rc")
        );
        assert!(acts.iter().any(|a| matches!(
            a,
            RosAction::PubVelocity {
                forward_velocity,
                ..
            } if forward_velocity.abs() < 1e-9
        )));
    }

    #[test]
    fn linkswarm_exclusive_always_blocks_immediately() {
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]);
        frame.mc.as_mut().unwrap().input_source_name = "linkswarm".into();
        sm.update_telemetry(frame, 1000);
        let err = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "l-ls".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1000,
            )
            .unwrap_err();
        assert!(err.contains("preempted_by_external_source:linkswarm"));
        assert_eq!(
            sm.snapshot(1000).preempted_by_external_source.as_deref(),
            Some("linkswarm")
        );
    }

    #[test]
    fn upper_body_already_running_attaches_bumplessly_on_mode_or_target() {
        // Case 1: SetMode(UpperBody) when hardware MC is already UPPERBODY_REMOTE_SPLIT
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.3, 0.7]);
        frame.mc.as_mut().unwrap().action_desc = "UPPERBODY_REMOTE_SPLIT".into();
        sm.update_telemetry(frame.clone(), 1000);
        let acts = sm
            .handle_command(
                X2Command::SetMode(X2ModeRequest {
                    request_id: "m-attach".into(),
                    mode: X2Mode::UpperBody,
                }),
                1000,
            )
            .expect("must bumpless-attach instead of failing with robot_must_be_stand_stable");
        assert_eq!(sm.state, X2RuntimeState::UpperBodyActive);
        assert!(matches!(acts.first(), Some(RosAction::PubUpperBody { .. })));

        // Case 2: Direct UpperBodyTarget (e.g., claw) from IdleStand when hardware MC is already UPPERBODY_REMOTE_SPLIT
        let mut sm2 = make_sm(true);
        sm2.update_telemetry(frame, 1000);
        let acts2 = sm2
            .handle_command(
                X2Command::UpperBodyTarget(X2UpperBodyTargetRequest {
                    request_id: "ub-attach".into(),
                    preset: None,
                    arm_pos: None,
                    left_claw: Some(1.0),
                    right_claw: None,
                    head_pos: None,
                    max_vel_rad_s: None,
                }),
                1000,
            )
            .expect("must auto bumpless-attach and apply claw target");
        assert_eq!(sm2.state, X2RuntimeState::UpperBodyActive);
        assert!(matches!(acts2.first(), Some(RosAction::PubUpperBody { .. })));
    }

    #[test]
    fn stop_and_stand_in_passive_mode_halts_without_forcing_stand() {
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]);
        frame.mc.as_mut().unwrap().action_desc = "PASSIVE_DEFAULT".into();
        frame.mc.as_mut().unwrap().fsm_state = MC_FSM_SAFE;
        sm.update_telemetry(frame, 1000);
        let acts = sm
            .handle_command(
                X2Command::StopAndStand {
                    request_id: "stop-passive".into(),
                    reason: Some("test".into()),
                },
                1000,
            )
            .unwrap();
        assert_eq!(sm.state, X2RuntimeState::IdleStand);
        assert_eq!(sm.stop_state, StopState::Idle);
        assert!(sm.stop_error.is_none());
        // Must NOT send SetMcAction(STAND_DEFAULT) to a passive robot
        assert!(!acts.iter().any(|a| matches!(a, RosAction::SetMcAction { .. })));
    }

    #[test]
    fn stop_and_stand_after_upper_body_waits_settle_and_preserves_mc_busy_error() {
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]);
        frame.mc.as_mut().unwrap().action_desc = "UPPERBODY_REMOTE_SPLIT".into();
        sm.update_telemetry(frame.clone(), 1000);
        sm.handle_command(
            X2Command::SetMode(X2ModeRequest {
                request_id: "m1".into(),
                mode: X2Mode::UpperBody,
            }),
            1000,
        )
        .unwrap();
        assert_eq!(sm.state, X2RuntimeState::UpperBodyActive);

        // StopAndStand must wait UPPER_STOP_SETTLE_MS settle window before calling SetMcAction(STAND_DEFAULT)
        let acts = sm
            .handle_command(
                X2Command::StopAndStand {
                    request_id: "s1".into(),
                    reason: None,
                },
                1100,
            )
            .unwrap();
        assert!(!acts.iter().any(|a| matches!(a, RosAction::SetMcAction { .. })));

        // After UPPER_STOP_SETTLE_MS settle, emits SetMcAction(STAND_DEFAULT)
        let settle_t = 1100 + UPPER_STOP_SETTLE_MS;
        frame.mc.as_mut().unwrap().received_mono_ms = settle_t;
        sm.update_telemetry(frame.clone(), settle_t);
        let acts2 = sm.tick_50hz(settle_t);
        let req_id = match acts2.first() {
            Some(RosAction::SetMcAction { req_id, action_desc, .. }) => {
                assert_eq!(action_desc, "STAND_DEFAULT");
                *req_id
            }
            _ => panic!("expected SetMcAction after settle window"),
        };

        // Simulate AimDK code=9 MotionBusy and timeout
        sm.on_service_result(
            ServiceResult {
                op: "set_mc_action".into(),
                req_id,
                ok: false,
                code: 9,
                status: 2,
                message: "MotionBusy".into(),
                payload: None,
            },
            settle_t + 20,
        );
        let _ = sm.tick_50hz(1100 + STOP_CONVERGENCE_TIMEOUT_MS + 10);
        assert_eq!(sm.stop_state, StopState::StopFailed);
        assert!(sm
            .stop_error
            .as_deref()
            .unwrap_or("")
            .contains("stop_and_stand_mc_busy:code=9"));

        // Auto-recovers when hardware MC reaches STAND_DEFAULT
        let rec_t = 1100 + STOP_CONVERGENCE_TIMEOUT_MS + 2000;
        let mut stand_frame = fresh_telemetry(rec_t, STOW_ARM_POSE, [0.0, 0.0]);
        stand_frame.mc.as_mut().unwrap().action_desc = "STAND_DEFAULT".into();
        sm.update_telemetry(stand_frame, rec_t);
        let _ = sm.tick_50hz(rec_t);
        assert_eq!(sm.state, X2RuntimeState::IdleStand);
        assert_eq!(sm.stop_state, StopState::StoodStable);
        assert!(sm.stop_error.is_none());
    }

    #[test]
    fn locomotion_rejected_when_mc_is_upper_body_or_fault_blocked() {
        let mut sm = make_sm(true);
        let mut frame = fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]);
        frame.mc.as_mut().unwrap().action_desc = "UPPERBODY_REMOTE_SPLIT".into();
        sm.update_telemetry(frame, 1000);

        // Even while local state is IdleStand, non-zero locomotion MUST be rejected when MC is UPPERBODY_REMOTE_SPLIT
        let err = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "loco-reject-mc".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1000,
            )
            .unwrap_err();
        assert!(
            err.contains("locomotion_rejected_mc_action:UPPERBODY_REMOTE_SPLIT"),
            "unexpected err: {err}"
        );

        // In FaultBlocked, non-zero locomotion MUST also be rejected
        sm.state = X2RuntimeState::FaultBlocked;
        let mut stand_frame = fresh_telemetry(1200, STOW_ARM_POSE, [0.0, 0.0]);
        stand_frame.mc.as_mut().unwrap().action_desc = "STAND_DEFAULT".into();
        sm.update_telemetry(stand_frame.clone(), 1200);
        let err2 = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "loco-reject-fault".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1200,
            )
            .unwrap_err();
        assert!(
            err2.contains("locomotion_rejected_in_state:FaultBlocked"),
            "unexpected err2: {err2}"
        );

        // Once IdleStand AND MC is STAND_DEFAULT, locomotion succeeds
        sm.state = X2RuntimeState::IdleStand;
        let acts = sm
            .handle_command(
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "loco-ok".into(),
                    vx_m_s: 0.2,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1200,
            )
            .expect("locomotion must succeed in IdleStand + STAND_DEFAULT");
        assert_eq!(sm.state, X2RuntimeState::Locomotion);
        let _ = acts;

        // Mid-walk renewal MUST continue succeeding when AimDK switches MC to LOCOMOTION_DEFAULT + MOVING(5) + TRANSITION(200)
        let mut walk_frame = fresh_telemetry(1320, STOW_ARM_POSE, [0.0, 0.0]);
        walk_frame.mc.as_mut().unwrap().action_desc = "LOCOMOTION_DEFAULT".into();
        walk_frame.mc.as_mut().unwrap().action_status = 200;
        walk_frame.mc.as_mut().unwrap().fsm_state = 5;
        sm.update_telemetry(walk_frame, 1320);
        sm.handle_command(
            X2Command::Locomotion(X2LocomotionRequest {
                request_id: "loco-renew".into(),
                vx_m_s: 0.25,
                vy_m_s: 0.0,
                wz_rad_s: 0.0,
                ttl_ms: 300,
            }),
            1320,
        )
        .expect("mid-walk locomotion renewal must succeed in LOCOMOTION_DEFAULT + MOVING");
        assert_eq!(sm.state, X2RuntimeState::Locomotion);
    }

    #[test]
    fn motion_owner_arbitration_and_nav_pnc_stop_semantics() {
        use edge_core::x2_nav::{MapPixelPose, MapWorldPose, MotionOwner, X2RuntimeNavCommand};

        let mut sm = make_sm(true);
        sm.input_source_registered = true;
        sm.update_telemetry(fresh_telemetry(1000, STOW_ARM_POSE, [0.0, 0.0]), 1000);

        // 1) PolicyRunner acquires ownership via Locomotion
        sm.handle_command_from(
            MotionOwner::PolicyRunner,
            X2Command::Locomotion(X2LocomotionRequest {
                request_id: "p1".into(),
                vx_m_s: 0.15,
                vy_m_s: 0.0,
                wz_rad_s: 0.0,
                ttl_ms: 300,
            }),
            1000,
        )
        .expect("policy runner acquires motion ownership");
        assert_eq!(sm.motion_owner, MotionOwner::PolicyRunner);

        // 2) NaviCore locomotion must be rejected while PolicyRunner holds ownership
        let err = sm
            .handle_command_from(
                MotionOwner::NaviCore,
                X2Command::Locomotion(X2LocomotionRequest {
                    request_id: "n1".into(),
                    vx_m_s: 0.1,
                    vy_m_s: 0.0,
                    wz_rad_s: 0.0,
                    ttl_ms: 300,
                }),
                1020,
            )
            .unwrap_err();
        assert!(err.contains("motion_owned_by_policy_runner"), "unexpected err: {err}");

        // 3) StopAndStand clears ownership and lets NaviCore start relocalize & PNC navigation
        let _ = sm
            .handle_command_from(
                MotionOwner::PolicyRunner,
                X2Command::StopAndStand {
                    request_id: "s1".into(),
                    reason: Some("release".into()),
                },
                1040,
            )
            .unwrap();
        sm.state = X2RuntimeState::IdleStand;
        sm.stop_state = StopState::StoodStable;
        assert_eq!(sm.motion_owner, MotionOwner::None);

        // Relocalize schedules delayed /relocalization_pose at t + 1000ms
        sm.update_telemetry(fresh_telemetry(2000, STOW_ARM_POSE, [0.0, 0.0]), 2000);
        let reloc_acts = sm
            .handle_command_from(
                MotionOwner::NaviCore,
                X2Command::Nav(X2RuntimeNavCommand::Relocalize {
                    request_id: "r1".into(),
                    map_id: 1797853597084,
                    pixel_pose: MapPixelPose {
                        u: 220.0,
                        v: 180.0,
                        yaw_rad: 0.5,
                    },
                }),
                2000,
            )
            .unwrap();
        assert!(reloc_acts
            .iter()
            .any(|a| matches!(a, RosAction::PubIntegratedCommand { .. })));
        let tick_early = sm.tick_50hz(2500);
        assert!(!tick_early
            .iter()
            .any(|a| matches!(a, RosAction::PubRelocalizationPose { .. })));
        let tick_ready = sm.tick_50hz(3050);
        assert!(tick_ready
            .iter()
            .any(|a| matches!(a, RosAction::PubRelocalizationPose { .. })));

        // PncStart yields input source priority & publishes PncTaskRequest (requires localized task_master)
        let mut loc_frame = fresh_telemetry(3100, STOW_ARM_POSE, [0.0, 0.0]);
        loc_frame.task_master = Some(RawTaskMasterState {
            received_mono_ms: 3100,
            main_state: 1,
            sub_state: 0,
            slam_state: 3,
            loc_map_id: 1797853597084,
            loc_map_name: "Tmp1".into(),
        });
        loc_frame.lidar_odom = Some(RawOdometry {
            received_mono_ms: 3100,
            pose: MapWorldPose {
                x_m: 1.0,
                y_m: 1.0,
                z_m: 0.0,
                yaw_rad: 0.0,
            },
        });
        sm.update_telemetry(loc_frame, 3100);
        let nav_acts = sm
            .handle_command_from(
                MotionOwner::NaviCore,
                X2Command::Nav(X2RuntimeNavCommand::PncStart {
                    request_id: "nav1".into(),
                    task_id: 777,
                    map_id: 1797853597084,
                    target: MapWorldPose {
                        x_m: 3.0,
                        y_m: 4.0,
                        z_m: 0.0,
                        yaw_rad: 0.0,
                    },
                    radius_m: 0.3,
                    max_forward_speed: 0.4,
                    pnc_mode: 0,
                }),
                3100,
            )
            .unwrap();
        assert_eq!(sm.motion_owner, MotionOwner::NaviCore);
        assert!(nav_acts.iter().any(|a| matches!(
            a,
            RosAction::SetInputSourceEnabled { enable: false, .. }
        )));
        assert!(nav_acts.iter().any(|a| matches!(
            a,
            RosAction::PubPncTaskRequest {
                task_request: PNC_TASK_REQ_START,
                task_id: 777,
                map_id: 1797853597084,
                ..
            }
        )));

        // StopAndStand emits STOP carrying task_id=777, map_id=1797853597084, task_type=2 & re-enables input source
        let stop_acts = sm
            .handle_command_from(
                MotionOwner::NaviCore,
                X2Command::StopAndStand {
                    request_id: "s2".into(),
                    reason: Some("estop".into()),
                },
                3200,
            )
            .unwrap();
        assert!(stop_acts.iter().any(|a| matches!(
            a,
            RosAction::PubPncTaskRequest {
                task_request: PNC_TASK_REQ_STOP,
                task_type: 2,
                task_id: 777,
                map_id: 1797853597084,
                ..
            }
        )));
        assert!(stop_acts.iter().any(|a| matches!(
            a,
            RosAction::SetInputSourceEnabled { enable: true, .. }
        )));
        assert_eq!(sm.motion_owner, MotionOwner::None);
    }
}

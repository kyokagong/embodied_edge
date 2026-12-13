//! Policy-side LiftGuard: combines future reference motion frames (expected vertical
//! acceleration and expected airborne state) with live IMU linear acceleration and
//! leg motor efforts to detect unintended off-ground lifting without false-tripping
//! on high-dynamic dances or intentional jumps.
use super::{
    compact_live::Feedback as CompactFeedback,
    features::{MotionFrame, RobotProfile},
};
use edge_core::execution_wire::Observation;
use serde_json::{json, Value};
use std::collections::VecDeque;

/// Expected vertical dynamics extracted from the upcoming reference motion window.
#[derive(Clone, Copy, Debug, Default)]
pub struct FutureMotionContext {
    /// True when the reference window intentionally has both feet off the ground (jump/hop).
    pub expected_airborne: bool,
    /// Maximum expected upward pelvis acceleration (m/s^2) in the reference window.
    pub expected_pelvis_az_max: f32,
    /// Maximum expected upward pelvis displacement (m) in the upcoming reference window.
    pub expected_pelvis_dz_up: f32,
}

impl FutureMotionContext {
    pub const fn flat_ground() -> Self {
        Self {
            expected_airborne: false,
            expected_pelvis_az_max: 0.0,
            expected_pelvis_dz_up: 0.0,
        }
    }

    /// Compute expected vertical motion over `[current - 2, current + 10]` (50 Hz frames).
    pub fn from_motion_clip(
        frames: &[MotionFrame],
        current_idx: usize,
        profile: &RobotProfile,
        compact_feedback: Option<&CompactFeedback>,
        neutral_ankle_z: f32,
    ) -> Self {
        if frames.is_empty() {
            return Self::flat_ground();
        }
        let len = frames.len();
        let cur = current_idx.min(len - 1);
        let start = cur.saturating_sub(2);
        let end = (cur + 10).min(len - 1);

        let cur_z = frames[cur].pelvis_position[2];
        let mut max_dz_up: f32 = 0.0;
        for f in &frames[cur..=end] {
            let dz = f.pelvis_position[2] - cur_z;
            if dz.is_finite() && dz > max_dz_up {
                max_dz_up = dz;
            }
        }

        // Compute smoothed second-order vertical acceleration (dt = 0.02s, 50 Hz)
        // using a 2-step finite difference (z[i+2] - 2*z[i] + z[i-2]) / (0.04^2)
        // to suppress single-frame mocap differentiation noise.
        let mut max_az: f32 = 0.0;
        const DT2: f32 = 0.04 * 0.04;
        for i in start..=end {
            let prev = i.saturating_sub(2);
            let next = (i + 2).min(len - 1);
            if next > i && i > prev {
                let az = (frames[next].pelvis_position[2]
                    - 2.0 * frames[i].pelvis_position[2]
                    + frames[prev].pelvis_position[2])
                    / DT2;
                if az.is_finite() && az > max_az {
                    max_az = az;
                }
            }
        }

        // Determine if both ankles leave the ground simultaneously in the window.
        let mut expected_airborne = false;
        if let Some(fb) = compact_feedback {
            const AIRBORNE_ANKLE_CLEARANCE_M: f32 = 0.04;
            for f in &frames[start..=end] {
                if let Ok(native) = profile.action_to_native(&f.q) {
                    if let Ok(q22) = <[f32; 22]>::try_from(native) {
                        if let Ok((pos_w, _)) =
                            fb.five_point_from_root(f.pelvis_position, f.pelvis_quaternion, &q22)
                        {
                            let min_ankle_z = pos_w[1][2].min(pos_w[2][2]);
                            if min_ankle_z.is_finite()
                                && (min_ankle_z - neutral_ankle_z) > AIRBORNE_ANKLE_CLEARANCE_M
                            {
                                expected_airborne = true;
                                break;
                            }
                        }
                    }
                }
            }
        } else if max_dz_up > 0.10 && max_az > 4.0 {
            expected_airborne = true;
        }

        Self {
            expected_airborne,
            expected_pelvis_az_max: max_az.clamp(0.0, 20.0),
            expected_pelvis_dz_up: max_dz_up.clamp(0.0, 2.0),
        }
    }

    /// Compute expected vertical motion for 5-point teleop / human reference frames.
    pub fn from_five_point_z(pelvis_z: f32, left_ankle_z: f32, right_ankle_z: f32, neutral_ankle_z: f32) -> Self {
        let min_ankle_z = left_ankle_z.min(right_ankle_z);
        let expected_airborne = min_ankle_z.is_finite()
            && pelvis_z.is_finite()
            && (min_ankle_z - neutral_ankle_z) > 0.04;
        Self {
            expected_airborne,
            expected_pelvis_az_max: 0.0,
            expected_pelvis_dz_up: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LiftPhase {
    Grounded,
    Lifted,
    Resuming,
}

impl LiftPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Grounded => "grounded",
            Self::Lifted => "lifted",
            Self::Resuming => "resuming",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LiftAction {
    /// Normal operation: apply policy output directly.
    PassThrough,
    /// Robot is lifted: hold the captured lift-onset joint pose and pause dance progression.
    HoldPose([f32; 22]),
    /// Robot just landed and began resuming: caller should transition to standing_neutral
    /// and apply the initial hold pose before blending over 400ms.
    LandedBeginResume([f32; 22]),
    /// Smoothly blend from lift-onset hold pose back to live policy output.
    BlendToPolicy { hold: [f32; 22], alpha: f32 },
}

#[derive(Clone, Debug)]
pub struct LiftGuard {
    phase: LiftPhase,
    upward_since_ns: Option<u64>,
    last_upward_impulse_ns: Option<u64>,
    unloaded_since_ns: Option<u64>,
    drop_unloaded_since_ns: Option<u64>,
    slow_unloaded_since_ns: Option<u64>,
    lifted_at_ns: u64,
    hold_native: [f32; 22],
    saw_downward_setdown: bool,
    loaded_stable_since_ns: Option<u64>,
    quiet_setdown_since_ns: Option<u64>,
    resume_started_ns: u64,
    effort_history: VecDeque<(u64, f32)>,
    last_az_net_m_s2: f32,
    last_az_excess_m_s2: f32,
    last_leg_effort_sum_nm: f32,
    last_gyro_norm_rad_s: f32,
    last_expected_airborne: bool,
    last_expected_az_max: f32,
}

impl Default for LiftGuard {
    fn default() -> Self {
        Self {
            phase: LiftPhase::Grounded,
            upward_since_ns: None,
            last_upward_impulse_ns: None,
            unloaded_since_ns: None,
            drop_unloaded_since_ns: None,
            slow_unloaded_since_ns: None,
            lifted_at_ns: 0,
            hold_native: [0.0; 22],
            saw_downward_setdown: false,
            loaded_stable_since_ns: None,
            quiet_setdown_since_ns: None,
            resume_started_ns: 0,
            effort_history: VecDeque::with_capacity(16),
            last_az_net_m_s2: 0.0,
            last_az_excess_m_s2: 0.0,
            last_leg_effort_sum_nm: 0.0,
            last_gyro_norm_rad_s: 0.0,
            last_expected_airborne: false,
            last_expected_az_max: 0.0,
        }
    }
}

impl LiftGuard {
    const GRAVITY_M_S2: f32 = 9.80665;
    /// Primary load-bearing leg joints: left/right hip pitch/roll, knee, ankle pitch.
    const LEG_EFFORT_INDICES: [usize; 8] = [0, 1, 3, 4, 6, 7, 9, 10];
    const EFFORT_BASELINE_WINDOW_NS: u64 = 250_000_000;

    /// Path A: excess upward IMU acceleration + leg unloading.
    const EXCESS_UPWARD_ACCEL_GROUNDED_M_S2: f32 = 1.2;
    /// Higher threshold while resuming from landing to prevent self-retriggering.
    const EXCESS_UPWARD_ACCEL_RESUMING_M_S2: f32 = 2.5;
    const EXCESS_UPWARD_HOLD_NS: u64 = 60_000_000;
    const UPWARD_IMPULSE_WINDOW_NS: u64 = 1_200_000_000;
    const UNLOADED_LEG_EFFORT_NM: f32 = 10.0;
    const UNLOADED_HOLD_NS: u64 = 80_000_000;
    const EFFORT_DROP_BASELINE_MIN_NM: f32 = 18.0;
    const EFFORT_DROP_RATIO: f32 = 0.35;
    const EFFORT_DROP_MAX_NM: f32 = 12.0;
    const EFFORT_DROP_HOLD_NS: u64 = 60_000_000;

    /// Path B: slow/hoist lift fallback (upright torso + sustained near-zero leg effort).
    const SLOW_UNLOADED_LEG_EFFORT_NM: f32 = 5.0;
    const SLOW_UNLOADED_HOLD_NS: u64 = 350_000_000;
    const SLOW_LIFT_MAX_TILT_RAD: f32 = 0.61; // ~35 deg (excludes fallen states)

    /// Landing / resume thresholds.
    const MIN_LIFT_HOLD_NS: u64 = 600_000_000;
    const DOWNWARD_SETDOWN_ACCEL_M_S2: f32 = -0.7;
    const LOADED_LEG_EFFORT_NM: f32 = 14.0;
    const LANDING_ACCEL_TOL_M_S2: f32 = 1.0;
    const LANDING_GYRO_MAX_RAD_S: f32 = 0.6;
    const LOADED_LANDING_STABLE_NS: u64 = 350_000_000;
    const QUIET_ACCEL_TOL_M_S2: f32 = 0.45;
    const QUIET_GYRO_MAX_RAD_S: f32 = 0.25;
    const QUIET_LANDING_EFFORT_NM: f32 = 6.0;
    const QUIET_LANDING_STABLE_NS: u64 = 700_000_000;
    const RESUME_BLEND_NS: u64 = 400_000_000;

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn phase(&self) -> LiftPhase {
        self.phase
    }

    pub fn diagnostics(&self) -> Value {
        json!({
            "phase": self.phase.as_str(),
            "suspended": self.phase == LiftPhase::Lifted,
            "resuming": self.phase == LiftPhase::Resuming,
            "az_net_m_s2": self.last_az_net_m_s2,
            "az_excess_m_s2": self.last_az_excess_m_s2,
            "leg_effort_sum_nm": self.last_leg_effort_sum_nm,
            "gyro_norm_rad_s": self.last_gyro_norm_rad_s,
            "expected_airborne": self.last_expected_airborne,
            "expected_pelvis_az_max_m_s2": self.last_expected_az_max,
        })
    }

    fn rotate_pelvis_to_world(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
        let [w, x, y, z] = q;
        let tx = 2.0 * (y * v[2] - z * v[1]);
        let ty = 2.0 * (z * v[0] - x * v[2]);
        let tz = 2.0 * (x * v[1] - y * v[0]);
        [
            v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx),
        ]
    }

    fn enter_lifted(&mut self, q: [f32; 22], now_ns: u64) {
        self.phase = LiftPhase::Lifted;
        self.lifted_at_ns = now_ns;
        self.hold_native = q;
        self.saw_downward_setdown = false;
        self.loaded_stable_since_ns = None;
        self.quiet_setdown_since_ns = None;
        self.upward_since_ns = None;
        self.unloaded_since_ns = None;
        self.drop_unloaded_since_ns = None;
        self.slow_unloaded_since_ns = None;
    }

    fn baseline_effort(&self) -> f32 {
        if self.effort_history.is_empty() {
            return 0.0;
        }
        let sum: f32 = self.effort_history.iter().map(|(_, e)| *e).sum();
        sum / (self.effort_history.len() as f32)
    }

    pub fn update(
        &mut self,
        obs: &Observation,
        ctx: FutureMotionContext,
        now_ns: u64,
    ) -> LiftAction {
        let (Some(accel), Some(efforts)) = (obs.linear_acceleration, obs.motor_effort) else {
            return LiftAction::PassThrough;
        };
        let accel_norm = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();
        if !accel_norm.is_finite() || accel_norm <= 1.0 {
            return LiftAction::PassThrough;
        }

        let a_world = Self::rotate_pelvis_to_world(obs.pelvis_quaternion, accel);
        let az_net = a_world[2] - Self::GRAVITY_M_S2;
        let az_excess = az_net - ctx.expected_pelvis_az_max.max(0.0);
        let leg_effort_sum: f32 = Self::LEG_EFFORT_INDICES
            .iter()
            .map(|&i| efforts[i].abs())
            .sum();
        let gyro_norm = (obs.gyro[0] * obs.gyro[0]
            + obs.gyro[1] * obs.gyro[1]
            + obs.gyro[2] * obs.gyro[2])
            .sqrt();

        self.last_az_net_m_s2 = az_net;
        self.last_az_excess_m_s2 = az_excess;
        self.last_leg_effort_sum_nm = leg_effort_sum;
        self.last_gyro_norm_rad_s = gyro_norm;
        self.last_expected_airborne = ctx.expected_airborne;
        self.last_expected_az_max = ctx.expected_pelvis_az_max;

        let baseline = self.baseline_effort();
        while self
            .effort_history
            .front()
            .is_some_and(|(t, _)| now_ns.saturating_sub(*t) > Self::EFFORT_BASELINE_WINDOW_NS)
        {
            self.effort_history.pop_front();
        }
        self.effort_history.push_back((now_ns, leg_effort_sum));

        // If the upcoming reference motion intentionally has both feet airborne (jump/hop),
        // never trip LiftGuard.
        if ctx.expected_airborne {
            self.upward_since_ns = None;
            self.last_upward_impulse_ns = None;
            self.unloaded_since_ns = None;
            self.drop_unloaded_since_ns = None;
            self.slow_unloaded_since_ns = None;
            if self.phase == LiftPhase::Lifted {
                self.phase = LiftPhase::Resuming;
                self.resume_started_ns = now_ns;
                return LiftAction::LandedBeginResume(self.hold_native);
            }
            if self.phase == LiftPhase::Resuming {
                let elapsed = now_ns.saturating_sub(self.resume_started_ns);
                if elapsed >= Self::RESUME_BLEND_NS {
                    self.phase = LiftPhase::Grounded;
                    return LiftAction::PassThrough;
                }
                let alpha = (elapsed as f32 / Self::RESUME_BLEND_NS as f32).clamp(0.0, 1.0);
                return LiftAction::BlendToPolicy {
                    hold: self.hold_native,
                    alpha,
                };
            }
            return LiftAction::PassThrough;
        }

        match self.phase {
            LiftPhase::Grounded | LiftPhase::Resuming => {
                let excess_threshold = if self.phase == LiftPhase::Resuming {
                    Self::EXCESS_UPWARD_ACCEL_RESUMING_M_S2
                } else {
                    Self::EXCESS_UPWARD_ACCEL_GROUNDED_M_S2
                };

                if az_excess >= excess_threshold {
                    let since = *self.upward_since_ns.get_or_insert(now_ns);
                    if now_ns.saturating_sub(since) >= Self::EXCESS_UPWARD_HOLD_NS {
                        self.last_upward_impulse_ns = Some(now_ns);
                    }
                } else {
                    self.upward_since_ns = None;
                }

                // Leg unloading confirmation (mandatory so high-effort ground dance pushes never false-trip).
                let unloaded_abs = if leg_effort_sum <= Self::UNLOADED_LEG_EFFORT_NM {
                    let since = *self.unloaded_since_ns.get_or_insert(now_ns);
                    now_ns.saturating_sub(since) >= Self::UNLOADED_HOLD_NS
                } else {
                    self.unloaded_since_ns = None;
                    false
                };

                let unloaded_drop = if baseline >= Self::EFFORT_DROP_BASELINE_MIN_NM
                    && leg_effort_sum <= baseline * Self::EFFORT_DROP_RATIO
                    && leg_effort_sum <= Self::EFFORT_DROP_MAX_NM
                {
                    let since = *self.drop_unloaded_since_ns.get_or_insert(now_ns);
                    now_ns.saturating_sub(since) >= Self::EFFORT_DROP_HOLD_NS
                } else {
                    self.drop_unloaded_since_ns = None;
                    false
                };

                let recent_upward = self
                    .last_upward_impulse_ns
                    .is_some_and(|at| now_ns.saturating_sub(at) <= Self::UPWARD_IMPULSE_WINDOW_NS);

                // Path B: slow hoist lift (only from Grounded, upright torso + sustained near-zero leg effort).
                let [_, qx, qy, _] = obs.pelvis_quaternion;
                let tilt_rad = (1.0 - 2.0 * (qx * qx + qy * qy)).clamp(-1.0, 1.0).acos();
                let slow_lifted = if self.phase == LiftPhase::Grounded
                    && tilt_rad <= Self::SLOW_LIFT_MAX_TILT_RAD
                    && leg_effort_sum <= Self::SLOW_UNLOADED_LEG_EFFORT_NM
                {
                    let since = *self.slow_unloaded_since_ns.get_or_insert(now_ns);
                    now_ns.saturating_sub(since) >= Self::SLOW_UNLOADED_HOLD_NS
                } else {
                    self.slow_unloaded_since_ns = None;
                    false
                };

                if (recent_upward && (unloaded_abs || unloaded_drop)) || slow_lifted {
                    self.enter_lifted(obs.q, now_ns);
                    return LiftAction::HoldPose(self.hold_native);
                }

                if self.phase == LiftPhase::Resuming {
                    let elapsed = now_ns.saturating_sub(self.resume_started_ns);
                    if elapsed >= Self::RESUME_BLEND_NS {
                        self.phase = LiftPhase::Grounded;
                        LiftAction::PassThrough
                    } else {
                        let alpha = (elapsed as f32 / Self::RESUME_BLEND_NS as f32).clamp(0.0, 1.0);
                        LiftAction::BlendToPolicy {
                            hold: self.hold_native,
                            alpha,
                        }
                    }
                } else {
                    LiftAction::PassThrough
                }
            }
            LiftPhase::Lifted => {
                if now_ns.saturating_sub(self.lifted_at_ns) >= Self::MIN_LIFT_HOLD_NS {
                    if az_net <= Self::DOWNWARD_SETDOWN_ACCEL_M_S2 {
                        self.saw_downward_setdown = true;
                    }
                    let loaded_stable = leg_effort_sum >= Self::LOADED_LEG_EFFORT_NM
                        && az_net.abs() <= Self::LANDING_ACCEL_TOL_M_S2
                        && gyro_norm <= Self::LANDING_GYRO_MAX_RAD_S;
                    if loaded_stable {
                        let since = *self.loaded_stable_since_ns.get_or_insert(now_ns);
                        if now_ns.saturating_sub(since) >= Self::LOADED_LANDING_STABLE_NS {
                            self.phase = LiftPhase::Resuming;
                            self.resume_started_ns = now_ns;
                            self.last_upward_impulse_ns = None;
                            return LiftAction::LandedBeginResume(self.hold_native);
                        }
                    } else {
                        self.loaded_stable_since_ns = None;
                    }

                    let quiet_setdown = self.saw_downward_setdown
                        && az_net.abs() <= Self::QUIET_ACCEL_TOL_M_S2
                        && gyro_norm <= Self::QUIET_GYRO_MAX_RAD_S
                        && leg_effort_sum >= Self::QUIET_LANDING_EFFORT_NM;
                    if quiet_setdown {
                        let since = *self.quiet_setdown_since_ns.get_or_insert(now_ns);
                        if now_ns.saturating_sub(since) >= Self::QUIET_LANDING_STABLE_NS {
                            self.phase = LiftPhase::Resuming;
                            self.resume_started_ns = now_ns;
                            self.last_upward_impulse_ns = None;
                            return LiftAction::LandedBeginResume(self.hold_native);
                        }
                    } else {
                        self.quiet_setdown_since_ns = None;
                    }
                }
                LiftAction::HoldPose(self.hold_native)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::execution::SourceKind;

    fn obs(az_world: f32, leg_effort_each: f32, q0: f32) -> Observation {
        Observation {
            runtime_session: "test".into(),
            sequence: 1,
            observed_at_ns: 1,
            source: SourceKind::Native,
            valid: true,
            q: [q0; 22],
            qd: [0.0; 22],
            gyro: [0.0; 3],
            pelvis_quaternion: [1.0, 0.0, 0.0, 0.0],
            linear_acceleration: Some([0.0, 0.0, az_world]),
            motor_effort: Some([leg_effort_each; 22]),
            world_odometry: None,
        }
    }

    #[test]
    fn high_dynamic_ground_dance_never_false_trips_lift_guard() {
        // Reproduces the Pendulum_Shake_2 log: az_net = +5.63 m/s^2, leg_effort = 75 Nm.
        let mut guard = LiftGuard::default();
        let dance_ctx = FutureMotionContext {
            expected_airborne: false,
            expected_pelvis_az_max: 4.5,
            expected_pelvis_dz_up: 0.08,
        };
        for step in 0..20 {
            let t = step * 20_000_000;
            let o = obs(9.80665 + 5.63, 9.375, 0.2); // 8 * 9.375 = 75 Nm
            assert_eq!(guard.update(&o, dance_ctx, t), LiftAction::PassThrough);
            assert_eq!(guard.phase(), LiftPhase::Grounded);
        }
    }

    #[test]
    fn future_airborne_jump_never_trips_lift_guard() {
        let mut guard = LiftGuard::default();
        let jump_ctx = FutureMotionContext {
            expected_airborne: true,
            expected_pelvis_az_max: 6.0,
            expected_pelvis_dz_up: 0.25,
        };
        for step in 0..15 {
            let t = step * 20_000_000;
            let o = obs(9.80665 + 4.0, 0.4, 0.2); // unloaded airborne jump
            assert_eq!(guard.update(&o, jump_ctx, t), LiftAction::PassThrough);
            assert_eq!(guard.phase(), LiftPhase::Grounded);
        }
    }

    #[test]
    fn flat_ground_lift_holds_pose_and_triggers_stand_resume_on_landing() {
        let mut guard = LiftGuard::default();
        let flat = FutureMotionContext::flat_ground();

        // Grounded baseline
        for step in 0..5 {
            let o = obs(9.80665, 3.0, 0.25); // 24 Nm
            assert_eq!(guard.update(&o, flat, step * 20_000_000), LiftAction::PassThrough);
        }

        // Lifted upward (+2.0 m/s^2) and legs unload (4 Nm)
        let mut entered = false;
        for step in 0..10 {
            let t = 200_000_000 + step * 20_000_000;
            let o = obs(9.80665 + 2.0, 0.5, 0.35);
            if matches!(guard.update(&o, flat, t), LiftAction::HoldPose(_)) {
                entered = true;
            }
        }
        assert!(entered);
        assert_eq!(guard.phase(), LiftPhase::Lifted);

        // Held steady in air: stays Lifted with captured 0.35 pose
        let air = obs(9.80665, 0.5, 0.42);
        assert_eq!(
            guard.update(&air, flat, 1_100_000_000),
            LiftAction::HoldPose([0.35; 22])
        );

        // Placed back on ground (24 Nm load + steady IMU for >= 350ms)
        let mut landed = false;
        for step in 0..22 {
            let t = 1_200_000_000 + step * 20_000_000;
            let o = obs(9.80665, 3.0, 0.36);
            if matches!(guard.update(&o, flat, t), LiftAction::LandedBeginResume(_)) {
                landed = true;
                break;
            }
        }
        assert!(landed);
        assert_eq!(guard.phase(), LiftPhase::Resuming);

        // During Resuming, moderate self-recovery push (+1.8 m/s^2) must NOT re-trip Lifted
        let push = obs(9.80665 + 1.8, 3.0, 0.36);
        assert!(matches!(
            guard.update(&push, flat, 1_750_000_000),
            LiftAction::BlendToPolicy { .. }
        ));

        // After 400ms blend completes, returns cleanly to Grounded
        let steady = obs(9.80665, 3.0, 0.36);
        assert_eq!(guard.update(&steady, flat, 2_100_000_000), LiftAction::PassThrough);
        assert_eq!(guard.phase(), LiftPhase::Grounded);
    }

    #[test]
    fn slow_hoist_lift_triggers_after_sustained_unloading_when_upright() {
        let mut guard = LiftGuard::default();
        let flat = FutureMotionContext::flat_ground();
        for step in 0..20 {
            let t = step * 20_000_000;
            let o = obs(9.80665, 0.3, 0.15); // 2.4 Nm upright
            let _ = guard.update(&o, flat, t);
        }
        assert_eq!(guard.phase(), LiftPhase::Lifted);
    }
}

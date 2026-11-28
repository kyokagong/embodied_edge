//! Bumi feedback and writable command contract. All timestamps are host receipt times, never device sample times.
use serde::{Deserialize, Serialize};
pub const SCHEMA: &str = "embodied.bumi.feedback/v1";
pub const CONTRACT: &str = "bumi-40000-v1";
/// Bumi SDK motor_data hardware order (motor_id 0..21).
pub const HW_JOINT_NAMES: [&str; 21] = [
    "l_arm_pitch_joint",
    "l_arm_roll_joint",
    "l_arm_yaw_joint",
    "l_elbow_pitch_joint",
    "l_leg_pitch_joint",
    "l_leg_roll_joint",
    "l_leg_yaw_joint",
    "l_knee_pitch_joint",
    "l_ankle_pitch_joint",
    "l_ankle_roll_joint",
    "r_arm_pitch_joint",
    "r_arm_roll_joint",
    "r_arm_yaw_joint",
    "r_elbow_pitch_joint",
    "r_leg_pitch_joint",
    "r_leg_roll_joint",
    "r_leg_yaw_joint",
    "r_knee_pitch_joint",
    "r_ankle_pitch_joint",
    "r_ankle_roll_joint",
    "waist_yaw_joint",
];
/// Bumi 40000 metadata native_joint_order -> SDK hardware index (0..21).
pub const NATIVE_TO_HARDWARE: [usize; 21] = [
    20, 0, 1, 2, 3, 10, 11, 12, 13, 4, 5, 6, 7, 8, 9, 14, 15, 16, 17, 18, 19,
];
/// Bumi 40000 metadata native_joint_order.
pub const NATIVE_JOINT_NAMES: [&str; 21] = [
    "waist_yaw_joint",
    "l_arm_pitch_joint",
    "l_arm_roll_joint",
    "l_arm_yaw_joint",
    "l_elbow_pitch_joint",
    "r_arm_pitch_joint",
    "r_arm_roll_joint",
    "r_arm_yaw_joint",
    "r_elbow_pitch_joint",
    "l_leg_pitch_joint",
    "l_leg_roll_joint",
    "l_leg_yaw_joint",
    "l_knee_pitch_joint",
    "l_ankle_pitch_joint",
    "l_ankle_roll_joint",
    "r_leg_pitch_joint",
    "r_leg_roll_joint",
    "r_leg_yaw_joint",
    "r_knee_pitch_joint",
    "r_ankle_pitch_joint",
    "r_ankle_roll_joint",
];
/// URDF joint lower/upper limits in NATIVE_JOINT_NAMES order (rad).
pub const NATIVE_LIMITS: [(f32, f32); 21] = [
    (-1.57, 1.57), // waist_yaw_joint
    (-3.14, 1.57), // l_arm_pitch_joint
    (-0.14, 1.94), // l_arm_roll_joint
    (-1.57, 1.57), // l_arm_yaw_joint
    (-2.26, 0.0),  // l_elbow_pitch_joint
    (-3.14, 1.57), // r_arm_pitch_joint
    (-1.94, 0.14), // r_arm_roll_joint
    (-1.57, 1.57), // r_arm_yaw_joint
    (-2.26, 0.0),  // r_elbow_pitch_joint
    (-2.09, 2.09), // l_leg_pitch_joint
    (-0.66, 1.57), // l_leg_roll_joint
    (-2.53, 2.53), // l_leg_yaw_joint
    (0.0, 2.24),   // l_knee_pitch_joint
    (-0.96, 0.44), // l_ankle_pitch_joint
    (-0.17, 0.17), // l_ankle_roll_joint
    (-2.09, 2.09), // r_leg_pitch_joint
    (-1.57, 0.66), // r_leg_roll_joint
    (-2.53, 2.53), // r_leg_yaw_joint
    (0.0, 2.24),   // r_knee_pitch_joint
    (-0.96, 0.44), // r_ankle_pitch_joint
    (-0.17, 0.17), // r_ankle_roll_joint
];
/// Low-stiffness ankle indices (kp=10) in NATIVE_JOINT_NAMES order.
pub const ANKLE_INDICES: [usize; 4] = [13, 14, 19, 20];
/// Extra outer PD setpoint headroom (rad) allowed only for soft ankles.
pub const ANKLE_PD_HEADROOM_RAD: f32 = 0.60;
/// Torque-equivalent relative band around measured ankle angle (0.9 rad * 10 Nm/rad = 9 Nm soft cap).
pub const ANKLE_REL_BAND_RAD: f32 = 0.90;

/// Clamp a native PD position setpoint safely:
/// - Hips, knees (including 0.0 hyperextension), waist, and arms keep strict URDF limits.
/// - Soft ankles (kp=10) allow bounded PD headroom (URDF ± 0.6 rad) and a relative torque band (q_meas ± 0.9 rad).
pub fn clamp_native_target(native_idx: usize, raw_target: f32, measured_pos: Option<f32>) -> f32 {
    let (lo, hi) = NATIVE_LIMITS[native_idx];
    if ANKLE_INDICES.contains(&native_idx) {
        let mut clamped = raw_target.clamp(lo - ANKLE_PD_HEADROOM_RAD, hi + ANKLE_PD_HEADROOM_RAD);
        if let Some(q_meas) = measured_pos.filter(|v| v.is_finite()) {
            clamped = clamped.clamp(q_meas - ANKLE_REL_BAND_RAD, q_meas + ANKLE_REL_BAND_RAD);
        }
        clamped
    } else {
        raw_target.clamp(lo, hi)
    }
}
/// Legacy dance policy order (kept for compatibility with existing tests/references).
pub const POLICY_TO_HARDWARE: [usize; 21] = [
    4, 14, 20, 5, 15, 0, 10, 6, 16, 1, 11, 7, 17, 2, 12, 8, 18, 3, 13, 9, 19,
];
pub const JOINT_NAMES: [&str; 21] = [
    "l_leg_pitch_joint",
    "r_leg_pitch_joint",
    "waist_yaw_joint",
    "l_leg_roll_joint",
    "r_leg_roll_joint",
    "l_arm_pitch_joint",
    "r_arm_pitch_joint",
    "l_leg_yaw_joint",
    "r_leg_yaw_joint",
    "l_arm_roll_joint",
    "r_arm_roll_joint",
    "l_knee_pitch_joint",
    "r_knee_pitch_joint",
    "l_arm_yaw_joint",
    "r_arm_yaw_joint",
    "l_ankle_pitch_joint",
    "r_ankle_pitch_joint",
    "l_elbow_pitch_joint",
    "r_elbow_pitch_joint",
    "l_ankle_roll_joint",
    "r_ankle_roll_joint",
];
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motor {
    pub motor_id: u16,
    pub pos: f64,
    pub vel: f64,
    pub tau: f64,
    pub temperature: i32,
    pub error: u8,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feedback {
    pub sequence: u64,
    pub received_at_ns: u64,
    pub motors: [Motor; 21],
    pub ori_xyzw: [f64; 4],
    pub angular_vel: [f64; 3],
    pub linear_acc: [f64; 3],
    pub workmode: i32,
    pub battery: serde_json::Value,
    #[serde(default)]
    pub mode_attempts_blocked: u32,
    #[serde(default)]
    pub dds_writes_blocked: u32,
}
impl Feedback {
    pub fn validate(&self, now: u64) -> Result<(), String> {
        if self.sequence == 0
            || self.received_at_ns == 0
            || self.received_at_ns > now
            || now - self.received_at_ns > 150_000_000
        {
            return Err("bumi_feedback_missing_future_or_stale".into());
        }
        if self
            .motors
            .iter()
            .any(|m| !m.pos.is_finite() || !m.vel.is_finite() || !m.tau.is_finite())
            || self
                .ori_xyzw
                .iter()
                .chain(&self.angular_vel)
                .chain(&self.linear_acc)
                .any(|x| !x.is_finite())
        {
            return Err("bumi_nonfinite_feedback".into());
        }
        let norm = self.ori_xyzw.iter().map(|x| x * x).sum::<f64>().sqrt();
        if !(0.5..=1.5).contains(&norm) {
            return Err("bumi_invalid_imu_quaternion".into());
        }
        Ok(())
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Snapshot {
    pub schema: String,
    pub robot_id: String,
    pub runtime_session: String,
    pub runtime_read_only: bool,
    pub execution_available: bool,
    pub published: u64,
    pub feedback: Option<Feedback>,
    pub error: Option<String>,
}
impl Snapshot {
    pub fn fresh_feedback(&self, now: u64) -> Result<&Feedback, String> {
        if self.schema != SCHEMA || self.robot_id != "bumi" || self.runtime_session.is_empty() {
            return Err("bumi_runtime_contract_mismatch".into());
        }
        if let Some(e) = &self.error {
            return Err(e.clone());
        }
        let f = self.feedback.as_ref().ok_or("bumi_feedback_unavailable")?;
        f.validate(now)?;
        Ok(f)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    pub fn frame() -> Feedback {
        Feedback {
            sequence: 1,
            received_at_ns: 1_000_000_000,
            motors: std::array::from_fn(|i| Motor {
                motor_id: i as u16,
                pos: i as f64,
                vel: 0.0,
                tau: 0.0,
                temperature: 25,
                error: 0,
            }),
            ori_xyzw: [0., 0., 0., 1.],
            angular_vel: [0.; 3],
            linear_acc: [0.; 3],
            workmode: 0,
            battery: serde_json::json!({}),
            mode_attempts_blocked: 0,
            dds_writes_blocked: 0,
        }
    }
    #[test]
    fn rejects_stale_future_and_nonfinite() {
        let mut f = frame();
        assert!(f.validate(1_000_000_001).is_ok());
        assert!(f.validate(1_151_000_000).is_err());
        assert!(f.validate(999).is_err());
        f.motors[0].pos = f64::NAN;
        assert!(f.validate(1_000_000_001).is_err());
    }
    #[test]
    fn native_mapping_is_a_valid_permutation() {
        let mut m = NATIVE_TO_HARDWARE;
        m.sort();
        assert_eq!(m, std::array::from_fn::<_, 21, _>(|i| i));
        for (i, &hw) in NATIVE_TO_HARDWARE.iter().enumerate() {
            assert_eq!(NATIVE_JOINT_NAMES[i], HW_JOINT_NAMES[hw]);
        }
    }
}

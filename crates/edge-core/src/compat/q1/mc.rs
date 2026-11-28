use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{sync::OnceLock, time::Instant};
pub fn monotonic() -> f64 {
    static ORIGIN: OnceLock<Instant> = OnceLock::new();
    ORIGIN.get_or_init(Instant::now).elapsed().as_secs_f64()
}

pub const WALK: &str = "BIPED_WALK_RUN";
pub const JOINT_NAMES: [&str; 10] = [
    "waist_roll_joint",
    "waist_yaw_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
];
pub const HOME: [f64; 10] = [
    -0.01982023485863345,
    -0.00021580613966982196,
    0.017233758101518008,
    0.22511493021261703,
    -0.003530979547924497,
    1.0186741542682025,
    0.017164215358473386,
    -0.22262401216020816,
    0.004204617106736518,
    1.0185279282650144,
];

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Velocity {
    pub forward: f64,
    pub lateral: f64,
    pub angular: f64,
}
impl Velocity {
    pub fn moving(self) -> bool {
        self != Self::default()
    }
    pub fn validate(self) -> Result<(), String> {
        for (v, limit) in [
            (self.forward, 0.3),
            (self.lateral, 0.2),
            (self.angular, 0.5),
        ] {
            if !v.is_finite() || v.abs() > limit {
                return Err("Velocity must be finite and within 0.3/0.2 m/s and 0.5 rad/s".into());
            }
        }
        Ok(())
    }
    pub fn acquisition_cap(self) -> Self {
        Self {
            forward: self.forward.clamp(-0.2, 0.2),
            lateral: self.lateral.clamp(-0.2, 0.2),
            angular: self.angular.clamp(-0.2, 0.2),
        }
    }
}

pub trait Backend: Send {
    fn kind(&self) -> &'static str;
    fn enable(&mut self, now: f64) -> Result<(), String>;
    fn request_mode(&mut self, mode: &str, now: f64) -> Result<(), String>;
    fn set_velocity(&mut self, velocity: Velocity, now: f64) -> Result<(), String>;
    fn stop(&mut self, now: f64) -> Result<(), String>;
    fn snapshot(&self, now: f64) -> Value;
}

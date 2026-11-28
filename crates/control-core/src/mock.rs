//! Offline backend for replay and API tests.
use edge_core::compat::q1::mc::*;
use serde_json::{json, Value};
use std::collections::BTreeMap;
pub struct MockBackend {
    enabled: bool,
    velocity: Velocity,
}
impl Default for MockBackend {
    fn default() -> Self {
        Self::new()
    }
}
impl MockBackend {
    pub fn new() -> Self {
        Self {
            enabled: false,
            velocity: Velocity::default(),
        }
    }
}
impl Backend for MockBackend {
    fn kind(&self) -> &'static str {
        "mock"
    }
    fn enable(&mut self, _: f64) -> Result<(), String> {
        self.enabled = true;
        Ok(())
    }
    fn request_mode(&mut self, mode: &str, _: f64) -> Result<(), String> {
        if !matches!(mode, "stand" | "walk") {
            return Err("Pico 上肢功能尚未迁移到 Rust".into());
        }
        if !self.enabled {
            return Err("Explicit enable required".into());
        }
        self.velocity = Velocity::default();
        Ok(())
    }
    fn set_velocity(&mut self, v: Velocity, _: f64) -> Result<(), String> {
        v.validate()?;
        if v.moving() && !self.enabled {
            return Err("Explicit enable required".into());
        }
        self.velocity = v;
        Ok(())
    }
    fn stop(&mut self, _: f64) -> Result<(), String> {
        self.enabled = false;
        self.velocity = Velocity::default();
        Ok(())
    }
    fn snapshot(&self, _: f64) -> Value {
        let joints: BTreeMap<_, _> = JOINT_NAMES.into_iter().zip(HOME).collect();
        json!({"connected":true,"action":WALK,"action_running":true,"joints":joints,"joints_age_s":0.0,"source_active":self.enabled,"fault":null,"velocity":self.velocity})
    }
}

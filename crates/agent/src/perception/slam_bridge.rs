use crate::executor::control_core_client::ControlCoreClient;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::events::now_unix_ms;
use serde_json::json;
use std::sync::Arc;
use std::time::Duration;

/// Periodically refreshes the always-injected SLAM / robot spatial slot from read-only telemetry.
pub async fn run(cc: Arc<ControlCoreClient>, memory: Arc<ContextMemoryStore>) {
    let mut ticker = tokio::time::interval(Duration::from_secs(2));
    loop {
        ticker.tick().await;
        if let Ok(tel) = cc.get_telemetry().await {
            let state = tel["runtime"]["state"].as_str().unwrap_or("unknown");
            let mc_action = tel["mc"]["action_desc"].as_str().unwrap_or("unknown");
            let nearest = &tel["lidar"]["nearest_m"];
            let snap = json!({
                "status": if tel["runtime"]["connected"].as_bool().unwrap_or(false) { "live_telemetry" } else { "offline" },
                "frame": "base_link",
                "runtime_state": state,
                "mc_action": mc_action,
                "lidar_nearest_m": nearest,
                "updated_ms": now_unix_ms(),
            });
            memory.update_slam_snapshot(snap).await;
        }
    }
}

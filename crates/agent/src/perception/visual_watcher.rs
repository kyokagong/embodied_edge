use crate::executor::control_core_client::ControlCoreClient;
use crate::runtime::events::{now_unix_ms, PerceptionEvent};
use crate::runtime::judger::TaskJudger;
use serde_json::json;
use std::sync::Arc;
use std::time::Duration;

/// Lightweight background watcher polling control-core /v1/x2/lidar/bev for L0 hazard awareness
/// (strictly read-only; never issues motion commands).
pub async fn run(cc: Arc<ControlCoreClient>, judger: Arc<TaskJudger>) {
    let mut ticker = tokio::time::interval(Duration::from_secs(2));
    loop {
        ticker.tick().await;
        if let Ok(bev) = cc.get_lidar_bev().await {
            let stale = bev["stale"].as_bool().unwrap_or(true);
            if stale {
                continue;
            }
            let front = bev["nearest_m"]["front"].as_f64();
            let ev = PerceptionEvent {
                event_id: format!("vis_{:08x}", rand::random::<u32>()),
                source: "visual.summary".into(),
                timestamp_ms: now_unix_ms(),
                is_final: true,
                payload: json!({
                    "lidar_nearest_m": bev["nearest_m"],
                    "front_m": front,
                    "hazard_flags": [],
                }),
            };
            let _ = judger.handle_event(ev).await;
        }
    }
}

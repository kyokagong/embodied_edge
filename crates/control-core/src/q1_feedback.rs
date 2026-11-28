//! PC display of a bounded, atomic SSH inspector cache. Never consumed for execution.
use axum::{
    http::{HeaderMap, StatusCode},
    routing::get,
    Json, Router,
};
use serde_json::{json, Value};
use std::{
    io::Read,
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};

pub const SCHEMA: &str = "embodied.q1.sdk-readonly-state/v1";

fn unavailable(reason: &str) -> Value {
    json!({"schema":SCHEMA,"robot_id":"q1","connected":false,"fresh":false,
        "read_only":true,"motor_permission":false,"publication_ready":false,
        "receive_age_ms":null,"diagnostics":null,"reason":reason})
}

pub fn read_feedback(path: Option<&Path>, now_unix_ms: u64) -> Value {
    let Some(path) = path else {
        return unavailable("q1_feedback_not_configured");
    };
    let load = || -> Result<Value, ()> {
        let meta = std::fs::symlink_metadata(path).map_err(|_| ())?;
        if !meta.is_file() || meta.len() > 65536 {
            return Err(());
        }
        let mut bytes = Vec::new();
        std::fs::File::open(path)
            .map_err(|_| ())?
            .take(65537)
            .read_to_end(&mut bytes)
            .map_err(|_| ())?;
        if bytes.len() > 65536 {
            return Err(());
        }
        serde_json::from_slice(&bytes).map_err(|_| ())
    };
    let Ok(mut value) = load() else {
        return unavailable("q1_feedback_unavailable");
    };
    let legacy = value["schema"] == SCHEMA && value["read_only"] == true;
    let sdk_cache = value["schema"] == "embodied.q1.sdk-state/v1";
    if (!legacy && !sdk_cache) || value["robot_id"] != "q1" {
        return unavailable("q1_feedback_invalid");
    }
    let age = value["received_unix_ms"]
        .as_u64()
        .and_then(|sample| now_unix_ms.checked_sub(sample));
    let fresh = age.is_some_and(|age| age <= 2000);
    let connected = fresh && value["connected"] == true;
    // A live SSH diagnostic heartbeat does not mean either ROS subscription advanced.
    let diag = &value["diagnostics"];
    let sensor_age = |key: &str| -> Option<u64> {
        let generated = diag["generated_at_ns"].as_u64()?;
        let received = diag[key].as_u64()?;
        generated
            .checked_sub(received)?
            .checked_add(age?.checked_mul(1_000_000)?)
    };
    let joint_age = sensor_age("joint_received_at_ns");
    let imu_age = sensor_age("imu_received_at_ns");
    let joint_fresh = fresh && joint_age.is_some_and(|age| age <= 2_000_000_000);
    let imu_fresh = fresh && imu_age.is_some_and(|age| age <= 2_000_000_000);
    value["sdk_joint_fresh"] = joint_fresh.into();
    value["sdk_imu_fresh"] = imu_fresh.into();
    value["sdk_joint_receive_age_ms"] = joint_age
        .map(|ns| Value::from(ns as f64 / 1e6))
        .unwrap_or(Value::Null);
    value["sdk_imu_receive_age_ms"] = imu_age
        .map(|ns| Value::from(ns as f64 / 1e6))
        .unwrap_or(Value::Null);
    if value["diagnostics"].is_object() {
        if !joint_fresh {
            value["diagnostics"]["native"] = Value::Null;
        }
        if !imu_fresh {
            value["diagnostics"]["imu"] = Value::Null;
        }
        if !joint_fresh || !imu_fresh {
            value["diagnostics"]["sample_time_verified"] = false.into();
            if let Some(blockers) = value["diagnostics"]["blockers"].as_array_mut() {
                if !joint_fresh {
                    blockers.push("joint_receipt_stale_or_unknown".into());
                }
                if !imu_fresh {
                    blockers.push("imu_receipt_stale_or_unknown".into());
                }
            }
        }
    }
    value["connected"] = connected.into();
    value["fresh"] = fresh.into();
    value["receive_age_ms"] = age.map(Value::from).unwrap_or(Value::Null);
    value["read_only"] = true.into();
    value["motor_permission"] = false.into();
    value["publication_ready"] = false.into();
    value["reason"] = if !fresh {
        "q1_feedback_stale_or_clock_invalid"
    } else if !connected {
        "q1_inspector_disconnected"
    } else {
        "readonly_sdk_feedback"
    }
    .into();
    value
}

pub fn router(authority: String, file: Option<PathBuf>) -> Result<Router, String> {
    router_with_remote(authority, file, false)
}
pub fn router_with_remote(
    authority: String,
    file: Option<PathBuf>,
    allow_remote: bool,
) -> Result<Router, String> {
    crate::console_access::ConsoleAccess::new(authority.clone(), allow_remote)?;
    Ok(Router::new().route(
        "/v1/q1/feedback",
        get(move |headers: HeaderMap| {
            let authority = authority.clone();
            let file = file.clone();
            async move {
                let allowed = headers.get("host").and_then(|v| v.to_str().ok())
                    == Some(authority.as_str())
                    && headers.get("origin").is_none_or(|v| {
                        v.to_str().ok() == Some(format!("http://{authority}").as_str())
                    });
                if !allowed {
                    return (
                        StatusCode::FORBIDDEN,
                        [("Cache-Control", "no-store")],
                        Json(unavailable("origin_or_host_rejected")),
                    );
                }
                let now = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_millis().min(u64::MAX as u128) as u64)
                    .unwrap_or(0);
                (
                    StatusCode::OK,
                    [("Cache-Control", "no-store")],
                    Json(read_feedback(file.as_deref(), now)),
                )
            }
        }),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn onboard_sdk_cache_remains_a_display_only_compatibility_endpoint() {
        let p = std::env::temp_dir().join(format!("q1-new-cache-{}.json", std::process::id()));
        let v = json!({"schema":"embodied.q1.sdk-state/v1","robot_id":"q1","connected":true,"received_unix_ms":1000,"diagnostics":{"generated_at_ns":10,"joint_received_at_ns":9,"imu_received_at_ns":9,"blockers":[]},"motor_permission":true});
        std::fs::write(&p, v.to_string()).unwrap();
        let result = read_feedback(Some(&p), 1001);
        assert_eq!(result["connected"], true);
        assert_eq!(result["motor_permission"], false);
        assert_eq!(result["read_only"], true);
        std::fs::remove_file(p).unwrap();
    }
    #[test]
    fn diagnostic_heartbeat_does_not_refresh_frozen_sdk_receipts() {
        let p = std::env::temp_dir().join(format!("q1-frozen-{}.json", std::process::id()));
        let value = json!({"schema":SCHEMA,"robot_id":"q1","read_only":true,"connected":true,"received_unix_ms":1000,"diagnostics":{"generated_at_ns":10000000000u64,"joint_received_at_ns":7000000000u64,"imu_received_at_ns":9900000000u64,"native":{"position":[0.1]},"imu":{"frame_id":"imu"},"blockers":[]}});
        std::fs::write(&p, value.to_string()).unwrap();
        let v = read_feedback(Some(&p), 1100);
        assert_eq!(v["fresh"], true);
        assert_eq!(v["sdk_joint_fresh"], false);
        assert_eq!(v["sdk_imu_fresh"], true);
        assert_eq!(v["diagnostics"]["native"], Value::Null);
        assert!(v["diagnostics"]["imu"].is_object());
        std::fs::remove_file(p).unwrap();
    }
    #[test]
    fn stale_future_and_disconnected_caches_cannot_claim_ready() {
        let dir = std::env::temp_dir().join(format!("q1-feedback-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("state.json");
        let mut value = json!({"schema":SCHEMA,"robot_id":"q1","read_only":true,"connected":true,"motor_permission":true,"publication_ready":true,"received_unix_ms":1000,"diagnostics":{"native":{"position":[0.1]},"sample_time_verified":false,"blockers":["missing_clock"]}});
        std::fs::write(&p, value.to_string()).unwrap();
        let good = read_feedback(Some(&p), 1100);
        assert_eq!(good["connected"], true);
        assert_eq!(good["motor_permission"], false);
        assert_eq!(good["publication_ready"], false);
        assert_eq!(good["diagnostics"]["blockers"][0], "missing_clock");
        assert_eq!(read_feedback(Some(&p), 4000)["connected"], false);
        assert_eq!(read_feedback(Some(&p), 900)["fresh"], false);
        value["connected"] = false.into();
        std::fs::write(&p, value.to_string()).unwrap();
        assert_eq!(read_feedback(Some(&p), 1100)["connected"], false);
        value["schema"] = "other".into();
        std::fs::write(&p, value.to_string()).unwrap();
        assert_eq!(read_feedback(Some(&p), 1100)["diagnostics"], Value::Null);
        assert_eq!(read_feedback(None, 1100)["connected"], false);
        std::fs::remove_dir_all(dir).unwrap();
    }
}

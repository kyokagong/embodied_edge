//! Observational trial preparation. Files never establish motor authority.
use edge_core::compat::q1::hardware::NAMES;
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    fs::OpenOptions,
    io::Read,
    os::unix::fs::{MetadataExt, OpenOptionsExt},
    path::Path,
};
const PROFILE_SCHEMA: &str = "embodied.q1.supervised-standing-template/v1";
const SOURCE: &str = "16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156";
const MODEL: &str = "d756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65";
const HISTORICAL: &str = "e33d406028847c3006779a26daf07c01ed70d3c70f957665526b116c07084057";
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PreparedProfile {
    schema: String,
    robot_id: String,
    model_package: String,
    source_manifest_sha256: String,
    model_sha256: String,
    historical_profile_sha256: String,
    neutral_position: [f64; 22],
    limits: Limits,
    assumptions: Assumptions,
    prepared: bool,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Limits {
    max_entry_error_rad: f64,
    max_target_velocity_rad_s: f64,
    max_measured_velocity_rad_s: f64,
    max_gyro_rad_s: f64,
    max_tilt_rad: f64,
    max_temperature_raw: f64,
    max_window_ns: String,
    max_session_ns: String,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Assumptions {
    measurement_time_verified: bool,
    imu_installation_verified: bool,
    hardware_watchdog_verified: bool,
}
fn validated(value: &Value) -> Option<PreparedProfile> {
    let p: PreparedProfile = serde_json::from_value(value.clone()).ok()?;
    let l = &p.limits;
    (p.schema == PROFILE_SCHEMA
        && p.robot_id == "q1"
        && p.model_package == "q1-blinkmorph-6000-16b375b0e98f3f80"
        && p.source_manifest_sha256 == SOURCE
        && p.model_sha256 == MODEL
        && p.historical_profile_sha256 == HISTORICAL
        && p.prepared
        && p.neutral_position.iter().all(|n| n.is_finite())
        && l.max_entry_error_rad == 0.2
        && l.max_target_velocity_rad_s == 0.08
        && l.max_measured_velocity_rad_s == 0.25
        && l.max_gyro_rad_s == 0.15
        && l.max_tilt_rad == 0.2
        && l.max_temperature_raw == 60.0
        && l.max_window_ns == "10000000000"
        && l.max_session_ns == "900000000000"
        && !p.assumptions.measurement_time_verified
        && !p.assumptions.imu_installation_verified
        && !p.assumptions.hardware_watchdog_verified)
        .then_some(p)
}
/// Only bounded regular files owned by root (0644/0600) or this process (0600).
/// O_NOFOLLOW + O_NONBLOCK prevents final symlink/FIFO races.
fn read_profile(path: Option<&Path>) -> Result<Value, &'static str> {
    let path = path.ok_or("trial_profile_not_configured")?;
    let mut f = OpenOptions::new()
        .read(true)
        .custom_flags(0x20000 | 0x800)
        .open(path)
        .map_err(|_| "trial_profile_unavailable")?;
    let m = f.metadata().map_err(|_| "trial_profile_unavailable")?;
    let uid = std::fs::metadata("/proc/self")
        .map_err(|_| "trial_profile_unavailable")?
        .uid();
    let mode = m.mode() & 0o777;
    if !m.is_file()
        || m.len() > 65536
        || !((m.uid() == 0 && (mode == 0o644 || mode == 0o600))
            || (m.uid() == uid && mode == 0o600))
    {
        return Err("trial_profile_private_regular_file_required");
    }
    let mut b = Vec::new();
    f.by_ref()
        .take(65537)
        .read_to_end(&mut b)
        .map_err(|_| "trial_profile_unavailable")?;
    if b.len() > 65536 {
        return Err("trial_profile_size_limit");
    }
    serde_json::from_slice(&b).map_err(|_| "trial_profile_invalid_json")
}
fn uint(v: &Value) -> Option<u64> {
    v.as_u64().or_else(|| v.as_str()?.parse().ok())
}
fn vector<const N: usize>(v: &Value) -> Option<[f64; N]> {
    let a = v.as_array()?;
    if a.len() != N {
        return None;
    }
    let mut out = [0.0; N];
    for (i, v) in a.iter().enumerate() {
        out[i] = v.as_f64().filter(|n| n.is_finite())?;
    }
    Some(out)
}
fn base() -> Value {
    json!({"schema":"embodied.q1.trial-readiness/v1","robot_id":"q1","scope":"supervised_standing_trial","profile_loaded":false,"software_ready":false,"pose_precheck_passed":false,"armed":false,"motor_permission":false,"read_only":true,"allowlist":["standing_neutral"],"status":"试运行准备不可用，未使能","display_ttl_ms":500,"observations":null,"blockers":[],"assumptions":{"measurement_time_verified":false,"imu_installation_verified":false,"hardware_watchdog_verified":false,"imu_transform":"legacy_assumed_identity"},"limitations":["SDK发布时间兼容观测；未确认采样时间，不能检测新发布时间重发旧测量","IMU安装与世界坐标沿用旧单位变换假设，未经物理标定","硬件watchdog未知，软件期限不证明设备停止","配置和姿态预检不授予电机权限；仍需显式现场会话"]})
}
/// Pure display projection with original topic receipt ages plus cache age.
/// The 500ms display threshold is independent of the SDK owner's 80ms gate.
pub fn project(profile: &Value, cache: &Value, now_ms: u64) -> Value {
    let mut out = base();
    let Some(p) = validated(profile) else {
        out["blockers"] = json!(["trial_profile_invalid_or_unknown"]);
        return out;
    };
    out["profile_loaded"] = json!(true);
    out["software_ready"] = json!(true);
    out["prepared_contract"] = profile.clone();
    let d = &cache["diagnostics"];
    let valid_cache = cache["robot_id"] == "q1"
        && matches!(
            cache["schema"].as_str(),
            Some("embodied.q1.sdk-state/v1" | "embodied.q1.sdk-readonly-state/v1")
        )
        && cache["connected"] == true;
    let age = uint(&cache["received_unix_ms"]).and_then(|t| now_ms.checked_sub(t));
    let receipt = |key: &str| {
        uint(&d["generated_at_ns"])?
            .checked_sub(uint(&d[key])?)?
            .checked_add(age?.checked_mul(1_000_000)?)
    };
    let joint_age = receipt("joint_received_at_ns");
    let imu_age = receipt("imu_received_at_ns");
    let jf = valid_cache && joint_age.is_some_and(|n| n <= 500_000_000);
    let imf = valid_cache && imu_age.is_some_and(|n| n <= 500_000_000);
    let mut blockers = Vec::<&str>::new();
    if !jf {
        blockers.push("joint_receipt_stale_or_unknown");
    }
    if !imf {
        blockers.push("imu_receipt_stale_or_unknown");
    }
    let names = d["native_joint_names"]
        .as_array()
        .is_some_and(|a| a.len() == 22 && a.iter().zip(NAMES).all(|(v, n)| v.as_str() == Some(n)));
    if !names {
        blockers.push("native_joint_order_unavailable_or_invalid");
    }
    let position = if jf && names {
        vector::<22>(&d["native"]["position"])
    } else {
        None
    };
    let velocity = if jf && names {
        vector::<22>(&d["native"]["velocity"])
    } else {
        None
    };
    let temperature = if jf && names {
        vector::<22>(&d["native"]["temperature"])
    } else {
        None
    };
    let effort = if jf && names {
        vector::<22>(&d["native"]["effort"])
    } else {
        None
    };
    let worst = position.as_ref().map(|a| {
        a.iter()
            .zip(p.neutral_position)
            .enumerate()
            .map(|(i, (a, b))| (i, (a - b).abs()))
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap()
    });
    if worst.is_none() {
        blockers.push("joint_position_unavailable");
    } else if worst.unwrap().1 > p.limits.max_entry_error_rad {
        blockers.push("entry_pose_outside_trial_envelope");
    }
    let speed = velocity.map(|v| v.into_iter().map(f64::abs).fold(0.0, f64::max));
    if speed.is_none() {
        blockers.push("joint_velocity_unavailable");
    } else if speed.unwrap() > p.limits.max_measured_velocity_rad_s {
        blockers.push("joint_speed_exceeds_limit");
    }
    let temp = temperature.map(|v| v.into_iter().fold(f64::NEG_INFINITY, f64::max));
    if temp.is_none() {
        blockers.push("raw_temperature_unavailable");
    } else if temp.unwrap() > p.limits.max_temperature_raw {
        blockers.push("raw_temperature_exceeds_limit");
    }
    let force = effort.map(|v| v.into_iter().map(f64::abs).fold(0.0, f64::max));
    if force.is_none() {
        blockers.push("joint_effort_unavailable");
    } else if force.unwrap() > 12.0 {
        blockers.push("joint_effort_exceeds_trial_ceiling");
    }
    let gyro = if imf {
        vector::<3>(&d["imu"]["angular_velocity"])
            .map(|v| v.into_iter().map(|x| x * x).sum::<f64>().sqrt())
    } else {
        None
    };
    if gyro.is_none() {
        blockers.push("imu_gyro_unavailable");
    } else if gyro.unwrap() > p.limits.max_gyro_rad_s {
        blockers.push("gyro_exceeds_limit");
    }
    let q = if imf {
        vector::<4>(&d["imu"]["quaternion_wxyz"])
    } else {
        None
    };
    let norm = q.map(|q| q.into_iter().map(|x| x * x).sum::<f64>().sqrt());
    let tilt = q
        .zip(norm)
        .filter(|(_, n)| (*n * *n - 1.0).abs() <= 0.01)
        .map(|(q, _)| {
            (1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]))
                .clamp(-1.0, 1.0)
                .acos()
        });
    if tilt.is_none() {
        blockers.push("imu_quaternion_invalid_or_unavailable");
    } else if tilt.unwrap() > p.limits.max_tilt_rad {
        blockers.push("legacy_assumed_tilt_exceeds_limit");
    }
    let pass = blockers.is_empty();
    out["pose_precheck_passed"] = json!(pass);
    out["status"] = json!(if pass {
        "姿态预检通过，仍需显式现场会话"
    } else {
        "姿态预检未通过，保持未使能"
    });
    out["observations"] = json!({"cache_age_ms":age,"joint_receive_age_ms":joint_age.map(|n|n as f64/1e6),"imu_receive_age_ms":imu_age.map(|n|n as f64/1e6),"joint_fresh":jf,"imu_fresh":imf,"joint_names":NAMES,"position_rad":position,"neutral_position_rad":p.neutral_position,"max_entry_error_rad":worst.map(|x|x.1),"worst_joint":worst.map(|x|NAMES[x.0]),"worst_joint_index":worst.map(|x|x.0),"max_measured_velocity_rad_s":speed,"max_temperature_raw":temp,"max_effort_raw":force,"gyro_norm_rad_s":gyro,"quaternion_norm":norm,"tilt_rad_legacy_assumed_identity":tilt});
    blockers.extend([
        "explicit_local_session_required",
        "measurement_time_unverified",
        "imu_installation_legacy_assumption",
        "hardware_watchdog_unverified",
    ]);
    out["blockers"] = json!(blockers);
    out
}
pub fn read(profile: Option<&Path>, cache: Option<&Path>, now_ms: u64) -> Value {
    let p = match read_profile(profile) {
        Ok(p) => p,
        Err(e) => {
            let mut v = base();
            v["blockers"] = json!([e]);
            return v;
        }
    };
    match crate::telemetry_http::read_envelope(cache) {
        Ok(c) => project(&p, &c, now_ms),
        Err(e) => {
            let mut v = project(&p, &Value::Null, now_ms);
            v["blockers"].as_array_mut().unwrap().push(json!(e));
            v
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};
    fn profile() -> Value {
        json!({"schema":"embodied.q1.supervised-standing-template/v1","robot_id":"q1","model_package":"q1-blinkmorph-6000-16b375b0e98f3f80","source_manifest_sha256":"16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156","model_sha256":"d756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65","historical_profile_sha256":"e33d406028847c3006779a26daf07c01ed70d3c70f957665526b116c07084057","neutral_position":vec![0.22;22],"limits":{"max_entry_error_rad":0.2,"max_target_velocity_rad_s":0.08,"max_measured_velocity_rad_s":0.25,"max_gyro_rad_s":0.15,"max_tilt_rad":0.2,"max_temperature_raw":60.0,"max_window_ns":"10000000000","max_session_ns":"900000000000"},"assumptions":{"measurement_time_verified":false,"imu_installation_verified":false,"hardware_watchdog_verified":false},"prepared":true})
    }
    fn cache() -> Value {
        json!({"schema":"embodied.q1.sdk-state/v1","robot_id":"q1","connected":true,"motor_permission":true,"received_unix_ms":1000,"diagnostics":{"generated_at_ns":"10000000000","joint_received_at_ns":"9950000000","imu_received_at_ns":"9950000000","native_joint_names":edge_core::compat::q1::hardware::NAMES,"native":{"position":vec![0.22;22],"velocity":vec![0.0;22],"temperature":vec![40.0;22],"effort":vec![0.0;22]},"imu":{"quaternion_wxyz":[1.0,0.0,0.0,0.0],"angular_velocity":[0.0,0.0,0.0]}}})
    }
    #[test]
    fn file_reads_are_bounded_private_and_never_follow_symlinks() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!("trial-private-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("profile.json");
        for content in [
            "not-json".to_string(),
            "x".repeat(65537),
            json!({"schema":"wrong"}).to_string(),
        ] {
            std::fs::write(&path, content).unwrap();
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
            let v = read(Some(&path), None, 1000);
            assert_eq!(v["profile_loaded"], false);
            assert_eq!(v["motor_permission"], false);
            assert!(!v.to_string().contains(path.to_str().unwrap()));
        }
        std::fs::write(&path, profile().to_string()).unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o666)).unwrap();
        assert!(read_profile(Some(&path)).is_err());
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        assert!(read_profile(Some(&path)).is_ok());
        let link = dir.join("link.json");
        std::os::unix::fs::symlink(&path, &link).unwrap();
        assert!(read_profile(Some(&link)).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[tokio::test]
    async fn http_requires_same_host_origin_token_and_offers_no_activation() {
        use crate::blinkmorph::{processes::ProcessManager, ControlService, UnavailableBackend};
        use axum::{
            body::{to_bytes, Body},
            http::{Request, StatusCode},
        };
        use tower::ServiceExt;
        let svc = ControlService::new(
            "127.0.0.1:8772".into(),
            Box::new(UnavailableBackend),
            ProcessManager::new(vec![]).unwrap(),
        )
        .unwrap();
        let router = crate::trial_http::router(svc.clone(), None, None);
        for (host, origin, token) in [
            ("127.0.0.1:8772", None, None),
            ("evil.test", None, Some(svc.token())),
            (
                "127.0.0.1:8772",
                Some("http://evil.test"),
                Some(svc.token()),
            ),
        ] {
            let mut req = Request::builder()
                .uri("/v1/robots/q1/trial")
                .header("host", host);
            if let Some(t) = token {
                req = req.header("x-blinkmorph-token", t);
            }
            if let Some(o) = origin {
                req = req.header("origin", o);
            }
            assert_eq!(
                router
                    .clone()
                    .oneshot(req.body(Body::empty()).unwrap())
                    .await
                    .unwrap()
                    .status(),
                StatusCode::FORBIDDEN
            );
        }
        let response = router
            .clone()
            .oneshot(
                Request::builder()
                    .uri("/v1/robots/q1/trial")
                    .header("host", "127.0.0.1:8772")
                    .header("x-blinkmorph-token", svc.token())
                    .body(Body::empty())
                    .unwrap(),
            )
            .await
            .unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(response.headers()["cache-control"], "no-store");
        let v: Value =
            serde_json::from_slice(&to_bytes(response.into_body(), 65536).await.unwrap()).unwrap();
        assert_eq!(v["armed"], false);
        assert_eq!(v["motor_permission"], false);
        assert_eq!(
            router
                .clone()
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/v1/robots/q1/trial")
                        .body(Body::empty())
                        .unwrap()
                )
                .await
                .unwrap()
                .status(),
            StatusCode::METHOD_NOT_ALLOWED
        );
        assert_eq!(
            router
                .oneshot(
                    Request::builder()
                        .method("POST")
                        .uri("/v1/robots/q1/trial/activate")
                        .body(Body::empty())
                        .unwrap()
                )
                .await
                .unwrap()
                .status(),
            StatusCode::NOT_FOUND
        );
    }
    #[test]
    fn prepared_pose_is_observational_and_never_armed() {
        let v = project(&profile(), &cache(), 1000);
        assert_eq!(v["profile_loaded"], true);
        assert_eq!(v["software_ready"], true);
        assert_eq!(v["pose_precheck_passed"], true);
        assert_eq!(v["motor_permission"], false);
        assert_eq!(v["armed"], false);
        assert_eq!(v["status"], "姿态预检通过，仍需显式现场会话");
    }
    #[test]
    fn squatting_and_tilt_reject_without_widening_limits() {
        let mut c = cache();
        c["diagnostics"]["native"]["position"][3] = json!(1.70);
        c["diagnostics"]["imu"]["quaternion_wxyz"] =
            json!([(0.336_f64 / 2.0).cos(), (0.336_f64 / 2.0).sin(), 0.0, 0.0]);
        let v = project(&profile(), &c, 1000);
        assert_eq!(v["pose_precheck_passed"], false);
        assert!((v["observations"]["max_entry_error_rad"].as_f64().unwrap() - 1.48).abs() < 1e-9);
        assert_eq!(
            v["observations"]["worst_joint"],
            edge_core::compat::q1::hardware::NAMES[3]
        );
        assert!(v["blockers"]
            .as_array()
            .unwrap()
            .contains(&json!("entry_pose_outside_trial_envelope")));
        assert!(v["blockers"]
            .as_array()
            .unwrap()
            .contains(&json!("legacy_assumed_tilt_exceeds_limit")));
    }
    #[test]
    fn cache_heartbeat_never_refreshes_original_receipts_and_boundary_is_500ms() {
        assert_eq!(
            project(&profile(), &cache(), 1450)["pose_precheck_passed"],
            true
        );
        assert_eq!(
            project(&profile(), &cache(), 1451)["pose_precheck_passed"],
            false
        );
        let mut c = cache();
        c["diagnostics"]["joint_received_at_ns"] = json!("9000000000");
        assert_eq!(
            project(&profile(), &c, 1000)["observations"]["joint_receive_age_ms"],
            1000.0
        );
        assert_eq!(project(&profile(), &c, 1000)["pose_precheck_passed"], false);
    }
    #[test]
    fn independent_envelope_limits_are_inclusive_and_never_promote_cache_authority() {
        for (field, limit) in [("velocity", 0.25), ("temperature", 60.0), ("effort", 12.0)] {
            let mut c = cache();
            c["diagnostics"]["native"][field][0] = json!(limit);
            assert_eq!(
                project(&profile(), &c, 1000)["pose_precheck_passed"],
                true,
                "{field} inclusive"
            );
            c["diagnostics"]["native"][field][0] = json!(limit + 0.00001);
            assert_eq!(
                project(&profile(), &c, 1000)["pose_precheck_passed"],
                false,
                "{field} outside"
            );
        }
        let mut c = cache();
        c["diagnostics"]["imu"]["angular_velocity"] = json!([0.15, 0.0, 0.0]);
        assert_eq!(project(&profile(), &c, 1000)["pose_precheck_passed"], true);
        c["diagnostics"]["imu"]["angular_velocity"] = json!([0.15001, 0.0, 0.0]);
        assert_eq!(project(&profile(), &c, 1000)["pose_precheck_passed"], false);
        c = cache();
        c["diagnostics"]["sample_time_verified"] = json!(true);
        c["armed"] = json!(true);
        c["read_only"] = json!(false);
        let v = project(&profile(), &c, 1000);
        assert_eq!(v["armed"], false);
        assert_eq!(v["motor_permission"], false);
        assert_eq!(v["assumptions"]["measurement_time_verified"], false);
        c["received_unix_ms"] = json!(1001);
        assert_eq!(project(&profile(), &c, 1000)["pose_precheck_passed"], false);
        for change in [
            json!({"source_manifest_sha256":"c".repeat(64)}),
            json!({"model_sha256":"d".repeat(64)}),
            json!({"limits":{"max_entry_error_rad":0.3}}),
        ] {
            let mut p = profile();
            for (k, v) in change.as_object().unwrap() {
                p[k] = v.clone();
            }
            assert_eq!(project(&p, &cache(), 1000)["profile_loaded"], false);
        }
    }
    #[test]
    fn malformed_unknown_and_false_evidence_profiles_fail_closed() {
        for change in [
            json!({"extra":true}),
            json!({"prepared":false}),
            json!({"schema":"other"}),
            json!({"neutral_position":[0.0]}),
            json!({"assumptions":{"measurement_time_verified":true,"imu_installation_verified":false,"hardware_watchdog_verified":false}}),
        ] {
            let mut p = profile();
            for (k, v) in change.as_object().unwrap() {
                p[k] = v.clone();
            }
            assert_eq!(project(&p, &cache(), 1000)["profile_loaded"], false);
        }
        let mut c = cache();
        c["diagnostics"]["native_joint_names"][0] = json!("wrong");
        assert_eq!(project(&profile(), &c, 1000)["pose_precheck_passed"], false);
        c = cache();
        c["diagnostics"]["imu"]["quaternion_wxyz"] = json!([0, 0, 0, 0]);
        assert_eq!(project(&profile(), &c, 1000)["pose_precheck_passed"], false);
    }
}

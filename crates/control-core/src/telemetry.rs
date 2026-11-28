//! Read-only projection of SDK source diagnostics and actual publication evidence.
use edge_core::compat::q1::hardware::NAMES;
use serde_json::{json, Value};
const DISPLAY_TTL_NS: u64 = 2_000_000_000;
fn integer(v: &Value) -> Option<u64> {
    v.as_u64().or_else(|| v.as_str()?.parse().ok())
}
fn sequence(v: &Value) -> Value {
    integer(v)
        .map(|n| json!(n.to_string()))
        .unwrap_or(Value::Null)
}
fn text(v: &Value) -> Value {
    v.as_str()
        .filter(|s| s.len() <= 512)
        .map(|s| json!(s))
        .unwrap_or(Value::Null)
}
fn finite(v: &Value) -> Value {
    v.as_f64()
        .filter(|f| f.is_finite())
        .map(|_| v.clone())
        .unwrap_or(Value::Null)
}
fn vector(v: &Value, n: usize) -> Value {
    v.as_array()
        .filter(|a| a.len() == n && a.iter().all(|x| x.as_f64().is_some_and(f64::is_finite)))
        .map(|_| v.clone())
        .unwrap_or(Value::Null)
}
fn strings(v: &Value) -> Value {
    json!(v
        .as_array()
        .into_iter()
        .flatten()
        .take(100)
        .filter_map(|s| s.as_str().filter(|s| s.len() <= 512))
        .collect::<Vec<_>>())
}
fn stamp(v: &Value) -> Value {
    match (v["sec"].as_i64(), v["nanosec"].as_u64()) {
        (Some(sec), Some(ns)) if i32::try_from(sec).is_ok() && ns < 1_000_000_000 => {
            json!({"sec":sec,"nanosec":ns})
        }
        _ => Value::Null,
    }
}
fn trace(v: &Value) -> Value {
    if !v.is_object() {
        return Value::Null;
    }
    let mut out = json!({});
    for key in [
        "runtime_session",
        "task_id",
        "model_package",
        "model_sha256",
        "config_digest",
    ] {
        out[key] = text(&v[key]);
    }
    for key in [
        "control_epoch",
        "task_generation",
        "model_generation",
        "inference_sequence",
        "observation_sequence",
        "source_sequence",
    ] {
        out[key] = sequence(&v[key]);
    }
    out["source_binding"] = if v["source_binding"].is_object() {
        let mut b = json!({});
        for key in [
            "source_id",
            "device_id",
            "stream_id",
            "calibration_id",
            "calibration_hash",
            "kind",
            "input_profile",
        ] {
            b[key] = text(&v["source_binding"][key]);
        }
        b["calibration_epoch"] = sequence(&v["source_binding"]["calibration_epoch"]);
        b
    } else {
        Value::Null
    };
    out
}
fn same_session(candidate: &Value, session: Option<&str>) -> bool {
    session.is_some_and(|s| candidate["trace"]["runtime_session"].as_str() == Some(s))
}
fn slots(v: &Value) -> Value {
    let Some(a) = v.as_array().filter(|a| a.len() == 22) else {
        return Value::Null;
    };
    let mut seen = [false; 22];
    let mut out = Vec::with_capacity(22);
    for s in a {
        let Some(i) = integer(&s["native_index"]).filter(|i| *i < 22) else {
            return Value::Null;
        };
        if seen[i as usize]
            || ["position", "stiffness", "damping"]
                .iter()
                .any(|k| !s[*k].as_f64().is_some_and(f64::is_finite))
        {
            return Value::Null;
        }
        seen[i as usize] = true;
        out.push(json!({"native_index":i,"position":s["position"],"stiffness":s["stiffness"],"damping":s["damping"]}));
    }
    json!(out)
}
fn raw_joints(d: &Value, key: &str) -> Value {
    let Some(a) = d["joint_header"]["joints"]
        .as_array()
        .filter(|a| a.len() == 22)
    else {
        return Value::Null;
    };
    let mut out = Vec::with_capacity(22);
    for name in NAMES {
        let mut matching = a.iter().filter(|j| j["name"].as_str() == Some(name));
        let Some(j) = matching.next() else {
            return Value::Null;
        };
        if matching.next().is_some() {
            return Value::Null;
        }
        let valid = match key {
            "motor_vol" => j[key].as_u64().is_some_and(|n| n <= 255),
            _ => j[key].as_i64().is_some_and(|n| i16::try_from(n).is_ok()),
        };
        out.push(if valid { j[key].clone() } else { Value::Null });
    }
    if out.iter().all(Value::is_null) {
        Value::Null
    } else {
        json!(out)
    }
}
fn receipt_age(d: &Value, key: &str, cache_age: Option<u64>) -> Option<u64> {
    integer(&d["generated_at_ns"])?
        .checked_sub(integer(&d[key])?)?
        .checked_add(cache_age?.checked_mul(1_000_000)?)
}
fn age_ms(v: Option<u64>) -> Value {
    v.map(|n| json!(n as f64 / 1e6)).unwrap_or(Value::Null)
}
fn measurement(d: &Value, key: &str, cache_age: Option<u64>) -> (Value, Value) {
    let Some(a) = d[key].as_array().filter(|a| a.len() == 2) else {
        return (Value::Null, Value::Null);
    };
    let Some((lo, hi)) = integer(&a[0])
        .zip(integer(&a[1]))
        .filter(|(lo, hi)| lo <= hi)
    else {
        return (Value::Null, Value::Null);
    };
    let age = integer(&d["generated_at_ns"])
        .and_then(|n| n.checked_sub(lo))
        .and_then(|n| n.checked_add(cache_age?.checked_mul(1_000_000)?));
    if age.is_none() {
        return (Value::Null, Value::Null);
    }
    (json!([lo.to_string(), hi.to_string()]), age_ms(age))
}
fn logger_fields(status: &Value) -> Value {
    let mut out = json!({"session_id":null,"healthy":false,"queue_capacity":256,"written":0,"dropped":0,"files":[],"bytes":0,"error":"not_initialized"});
    if !status.is_object() {
        return out;
    }
    for key in [
        "healthy",
        "degraded",
        "control_blocking",
        "critical_queue_capacity",
        "critical_dropped",
        "queue_capacity",
        "written",
        "dropped",
        "bytes",
        "archived_bytes",
        "namespace_bytes",
        "namespace_sessions",
        "namespace_capacity_bytes",
        "max_sessions",
    ] {
        if status[key].is_boolean() || status[key].as_u64().is_some() {
            out[key] = status[key].clone();
        }
    }
    out["error"] = text(&status["error"]);
    out["session_id"] = text(&status["session_id"]);
    if let Some(files) = status["files"].as_array() {
        out["files"] = json!(files
            .iter()
            .take(128)
            .map(|f| json!({"name":text(&f["name"]),"bytes":f["bytes"].as_u64()}))
            .collect::<Vec<_>>());
    }
    out
}
fn logging_projection(
    envelope: &Value,
    d: &Value,
    cache_age: Option<u64>,
    topics_fresh: bool,
) -> Value {
    let sdk_raw = envelope
        .get("sdk_log_status")
        .unwrap_or(&envelope["log_status"]);
    let mut sdk = logger_fields(sdk_raw);
    let last_known = if sdk_raw.is_object() {
        sdk.clone()
    } else {
        Value::Null
    };
    let sink = &envelope["sdk_sink_status"];
    let sink_error = envelope["sdk_sink_error"]
        .as_str()
        .or_else(|| sink["error"].as_str())
        .or_else(|| d["telemetry_error"].as_str())
        .or_else(|| d["telemetry_logging"]["error"].as_str());
    let sink_failed = sink["healthy"] == false
        || d["telemetry_logging"]["healthy"] == false
        || sink_error.is_some();
    let (status, error) = if sink_failed {
        (
            "failed",
            sink_error.unwrap_or("sdk_telemetry_writer_failed"),
        )
    } else if !d.is_object() || cache_age.is_none() || envelope["connected"] == false {
        ("unavailable", "sdk_logging_current_state_unavailable")
    } else if !topics_fresh || cache_age.is_some_and(|n| n > 2000) {
        ("stale", "sdk_logging_cache_or_source_stale")
    } else if sdk_raw["healthy"] == true {
        ("healthy", "")
    } else if sdk_raw["healthy"] == false {
        (
            "failed",
            sdk_raw["error"].as_str().unwrap_or("sdk_journal_failed"),
        )
    } else {
        ("unavailable", "sdk_logging_not_configured")
    };
    sdk["healthy"] = json!(status == "healthy");
    sdk["status"] = json!(status);
    sdk["error"] = if error.is_empty() {
        Value::Null
    } else {
        text(&json!(error))
    };
    sdk["last_known"] = last_known;
    sdk["cache_age_ms"] = json!(cache_age);
    let policy_raw = &envelope["policy_log_status"];
    let mut policy = logger_fields(policy_raw);
    let policy_status = if policy_raw["healthy"] == true {
        "healthy"
    } else if policy_raw["healthy"] == false {
        "failed"
    } else {
        "unavailable"
    };
    policy["status"] = json!(policy_status);
    let mut combined = sdk.clone();
    combined["sdk"] = sdk;
    combined["policy"] = policy;
    if policy_status == "failed" {
        combined["healthy"] = json!(false);
        if status == "healthy" || status == "unavailable" {
            combined["status"] = json!("failed");
            combined["error"] = text(&policy_raw["error"]);
        }
    }
    combined
}
/// Pure display projection. `received_unix_ms` is the cache/envelope receipt;
/// topic receipts stay in the source's clock. No timestamp grants permission.
/// `inference` is the canonical inference object, never command evidence.
pub fn project_sdk_diagnostics(
    envelope: &Value,
    inference: Option<&Value>,
    now_unix_ms: u64,
) -> Value {
    let d = &envelope["diagnostics"];
    let cache_age = integer(&envelope["received_unix_ms"]).and_then(|n| now_unix_ms.checked_sub(n));
    let joint_age = receipt_age(d, "joint_received_at_ns", cache_age);
    let imu_age = receipt_age(d, "imu_received_at_ns", cache_age);
    let transport_ok = envelope["connected"] != false;
    let jf = transport_ok && joint_age.is_some_and(|n| n <= DISPLAY_TTL_NS);
    let imf = transport_ok && imu_age.is_some_and(|n| n <= DISPLAY_TTL_NS);
    let names_ok = d["native_joint_names"]
        .as_array()
        .is_some_and(|a| a.len() == 22 && a.iter().zip(NAMES).all(|(v, n)| v.as_str() == Some(n)));
    let mut joint_fields = json!({"position_rad":null,"velocity_rad_s":null,"effort_raw":null,"coil_temperature_raw":null,"motor_temperature_raw":null,"temperature_max_raw":null,"motor_voltage_raw":null});
    if jf && names_ok {
        for (out, key) in [
            ("position_rad", "position"),
            ("velocity_rad_s", "velocity"),
            ("effort_raw", "effort"),
            ("temperature_max_raw", "temperature"),
            ("motor_voltage_raw", "motor_voltage_raw"),
        ] {
            joint_fields[out] = vector(&d["native"][key], 22);
        }
        if !d["native"]["motor_voltage_raw"]
            .as_array()
            .is_some_and(|a| {
                a.len() == 22 && a.iter().all(|n| n.as_u64().is_some_and(|n| n <= 255))
            })
        {
            joint_fields["motor_voltage_raw"] = Value::Null;
        }
        joint_fields["coil_temperature_raw"] = raw_joints(d, "coil_temp");
        joint_fields["motor_temperature_raw"] = raw_joints(d, "motor_temp");
        if joint_fields["motor_voltage_raw"].is_null() {
            joint_fields["motor_voltage_raw"] = raw_joints(d, "motor_vol");
        }
    }
    let available = joint_fields
        .as_object()
        .unwrap()
        .iter()
        .filter(|(_, v)| !v.is_null())
        .map(|(k, _)| k.clone())
        .collect::<Vec<_>>();
    let mut joint_blockers = strings(&d["blockers"]);
    if !jf {
        joint_blockers
            .as_array_mut()
            .unwrap()
            .push(json!("joint_receipt_stale_or_unknown"));
    }
    if !names_ok {
        joint_blockers
            .as_array_mut()
            .unwrap()
            .push(json!("native_joint_order_unavailable_or_invalid"));
    }
    let (jw, ja) = measurement(d, "joint_measurement_window_ns", cache_age);
    let (iw, ia) = measurement(d, "imu_measurement_window_ns", cache_age);
    let sample_verified = d["sample_time_verified"] == true && jf && imf;
    joint_fields["order"] = json!("q1_native_22");
    joint_fields["names"] = if names_ok { json!(NAMES) } else { Value::Null };
    joint_fields["quality"] = json!({"source":"q1_sdk_joint_state","source_sequence":sequence(&d["joint_header"]["sequence"]),"frame_id":text(&d["joint_header"]["frame_id"]),"received_at_ns":sequence(&d["joint_received_at_ns"]),"receive_age_ms":age_ms(joint_age),"source_stamp":stamp(&d["joint_header"]["stamp"]),"source_meas_stamp":stamp(&d["joint_header"]["meas_stamp"]),"measurement_window_ns":jw,"measurement_age_ms":ja,"fresh":jf,"measurement_time_verified":sample_verified && !jw.is_null(),"available_fields":available,"blockers":joint_blockers});
    let mut imu = json!({"quaternion_wxyz_raw":null,"angular_velocity_raw":null,"linear_acceleration_raw":null,"orientation_covariance":null,"angular_velocity_covariance":null,"linear_acceleration_covariance":null,"covariance_status":null,"pelvis_quaternion_wxyz":null,"gyro_pelvis_rad_s":null});
    if imf {
        for (out, key, n) in [
            ("quaternion_wxyz_raw", "quaternion_wxyz", 4),
            ("angular_velocity_raw", "angular_velocity", 3),
            ("linear_acceleration_raw", "linear_acceleration", 3),
            ("orientation_covariance", "orientation_covariance", 9),
            (
                "angular_velocity_covariance",
                "angular_velocity_covariance",
                9,
            ),
            (
                "linear_acceleration_covariance",
                "linear_acceleration_covariance",
                9,
            ),
        ] {
            imu[out] = vector(&d["imu"][key], n);
        }
        if d["imu_covariance"].is_object() {
            let mut c = json!({});
            for key in ["orientation", "angular_velocity", "linear_acceleration"] {
                let s = &d["imu_covariance"][key]["status"];
                c[key] = if matches!(
                    s.as_str(),
                    Some("unknown" | "missing_estimate" | "known_valid" | "invalid")
                ) {
                    s.clone()
                } else {
                    Value::Null
                };
            }
            imu["covariance_status"] = c;
        }
    }
    let imu_available = imu
        .as_object()
        .unwrap()
        .iter()
        .filter(|(_, v)| !v.is_null())
        .map(|(k, _)| k.clone())
        .collect::<Vec<_>>();
    let mut imu_blockers = strings(&d["blockers"]);
    if !imf {
        imu_blockers
            .as_array_mut()
            .unwrap()
            .push(json!("imu_receipt_stale_or_unknown"));
    }
    // Raw IMU has no verified pelvis basis. Transformed values are deliberately absent.
    imu["quality"] = json!({"source":"q1_sdk_imu","frame_id":text(&d["imu"]["frame_id"]),"received_at_ns":sequence(&d["imu_received_at_ns"]),"receive_age_ms":age_ms(imu_age),"source_stamp":stamp(&d["imu"]["stamp"]),"measurement_window_ns":iw,"measurement_age_ms":ia,"fresh":imf,"measurement_time_verified":sample_verified && !iw.is_null(),"installation_verified":sample_verified,"available_fields":imu_available,"blockers":imu_blockers});
    let session = envelope["runtime_session"].as_str();
    let mut inf = json!({"trace":null,"mode":null,"status":"unavailable","started_at_ns":null,"completed_at_ns":null,"inference_ms":null,"observation_age_ms":null,"queue_wait_ms":null,"input_shapes":null,"output_name":null,"raw_action_29":null,"native_goal_22_rad":null,"published":false,"error":null});
    if let Some(v) = inference.filter(|v| same_session(v, session)) {
        inf["trace"] = trace(&v["trace"]);
        inf["preview_mode"] = json!(v["preview_mode"].as_bool().unwrap_or(false));
        for k in ["mode", "status", "output_name", "error"] {
            if !v[k].is_null() {
                inf[k] = text(&v[k]);
            }
        }
        for k in ["started_at_ns", "completed_at_ns"] {
            inf[k] = sequence(&v[k]);
        }
        for k in ["inference_ms", "observation_age_ms", "queue_wait_ms"] {
            inf[k] = finite(&v[k]);
        }
        if let Some(shapes) = v["input_shapes"].as_object() {
            let mut shapes_out = json!({});
            for (name, shape) in shapes.iter().take(32) {
                if name.len() <= 100
                    && shape.as_array().is_some_and(|a| {
                        a.len() <= 8 && a.iter().all(|x| x.as_u64().is_some_and(|n| n <= 1_000_000))
                    })
                {
                    shapes_out[name] = shape.clone();
                }
            }
            inf["input_shapes"] = shapes_out;
        }
        inf["raw_action_29"] = vector(&v["raw_action_29"], 29);
        inf["native_goal_22_rad"] = vector(&v["native_goal_22_rad"], 22);
    }
    let p = &envelope["last_publication"];
    let mut command = json!({"trace":null,"target_sequence":null,"sdk_sequence":null,"stage":"none","published_at_ns":null,"native_command_22_rad":null,"motor_slots_22":null,"late":null,"sdk_error":null,"device_reported":false});
    if same_session(p, session) {
        command["trace"] = trace(&p["trace"]);
        for k in ["target_sequence", "sdk_sequence", "published_at_ns"] {
            command[k] = sequence(&p[k]);
        }
        if matches!(
            p["stage"].as_str(),
            Some("accepted" | "sdk_published" | "device_reported" | "rejected")
        ) {
            command["stage"] = p["stage"].clone();
        }
        command["sdk_error"] = text(&p["sdk_error"]);
        command["late"] = p["late"].as_bool().map(|b| json!(b)).unwrap_or(Value::Null);
        if matches!(
            p["stage"].as_str(),
            Some("sdk_published" | "device_reported")
        ) {
            command["native_command_22_rad"] = vector(&p["native_command_22_rad"], 22);
            command["motor_slots_22"] = slots(&p["motor_slots_22"]);
            command["device_reported"] = json!(p["stage"] == "device_reported");
            let seq = &command["trace"]["inference_sequence"];
            inf["published"] = json!(
                inf["preview_mode"] != true
                    && !seq.is_null()
                    && *seq == inf["trace"]["inference_sequence"]
                    && [
                        "control_epoch",
                        "task_id",
                        "task_generation",
                        "model_generation",
                        "model_package"
                    ]
                    .iter()
                    .all(|key| !inf["trace"][key].is_null()
                        && command["trace"][key] == inf["trace"][key])
            );
        }
    }
    let logging = logging_projection(envelope, d, cache_age, jf && imf);
    json!({"schema":"embodied.q1.telemetry/v1","robot_id":"q1","runtime_session":text(&envelope["runtime_session"]),"snapshot_seq":sequence(&d["sequence"]),"generated_at_ns":sequence(&d["generated_at_ns"]),"generated_unix_ms":now_unix_ms,
        "authority":{"owner":text(&envelope["authority"]["owner"]),"factory_mc_writable":envelope["authority"]["factory_mc_writable"]==true,"model_writable":envelope["read_only"]!=true && envelope["authority"]["model_writable"]==true,"model_blockers":strings(&envelope["authority"]["model_blockers"]),"fault":text(&envelope["authority"]["fault"])},
        "joints":joint_fields,"imu":imu,"inference":inf,"command":command,
        "diagnostics":{"source_sequence":sequence(&d["sequence"]),"sample_time_verified":sample_verified,"control_input_usable":d["control_input_usable"]==true && jf && imf,"timestamp_basis":{"joint":text(&d["timestamp_basis"]["joint"]),"imu":text(&d["timestamp_basis"]["imu"])},"warnings":strings(&d["warnings"]),"rejected_joint_messages":integer(&d["rejected_joint_messages"]).unwrap_or(0),"rejected_imu_messages":integer(&d["rejected_imu_messages"]).unwrap_or(0),"blockers":strings(&d["blockers"]),"shadow":null},"logging":logging})
}
#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::{json, Value};
    fn envelope() -> Value {
        let names = edge_core::compat::q1::hardware::NAMES;
        json!({"runtime_session":"r1","received_unix_ms":1000,"read_only":true,"diagnostics":{
            "generated_at_ns":10000000000u64,"sequence":15,"native_joint_names":names,
            "joint_received_at_ns":9900000000u64,"imu_received_at_ns":9950000000u64,
            "native":{"position":vec![0.2;22],"velocity":vec![0.3;22],"effort":vec![0.4;22],"temperature":vec![49.0;22],"motor_voltage_raw":vec![53;22]},
            "joint_header":{"sequence":12,"frame_id":"joints","stamp":{"sec":1,"nanosec":2},"meas_stamp":{"sec":0,"nanosec":0},"joints":names.iter().rev().map(|n|json!({"name":n,"position":0.2,"velocity":0.3,"effort":0.4,"coil_temp":45,"motor_temp":49,"motor_vol":53})).collect::<Vec<_>>()},
            "imu":{"frame_id":"imu","stamp":{"sec":1,"nanosec":3},"quaternion_wxyz":[1.0,0.0,0.0,0.0],"angular_velocity":[0.1,0.2,0.3],"linear_acceleration":[0.0,0.0,9.8],"orientation_covariance":vec![0.0;9],"angular_velocity_covariance":vec![0.0;9],"linear_acceleration_covariance":vec![0.0;9]},
            "sample_time_verified":false,"control_input_usable":true,"timestamp_basis":{"joint":"sdk_publication","imu":"sdk_publication"},"warnings":["publication_time"],"blockers":["imu_installation_basis_unknown"]}})
    }
    #[test]
    fn raw_fields_and_freshness_preserved_without_promoting_measurement_validity() {
        let v = project_sdk_diagnostics(&envelope(), None, 1100);
        assert_eq!(v["schema"], "embodied.q1.telemetry/v1");
        assert_eq!(v["joints"]["position_rad"][0], 0.2);
        assert_eq!(v["joints"]["coil_temperature_raw"][0], 45);
        assert_eq!(v["joints"]["motor_temperature_raw"][0], 49);
        assert_eq!(v["joints"]["motor_voltage_raw"][0], 53);
        assert_eq!(v["joints"]["quality"]["receive_age_ms"], 200.0);
        assert_eq!(v["imu"]["quality"]["receive_age_ms"], 150.0);
        assert_eq!(v["joints"]["quality"]["measurement_time_verified"], false);
        assert!(v["imu"]["pelvis_quaternion_wxyz"].is_null());
        assert_eq!(v["diagnostics"]["control_input_usable"], true);
        assert_eq!(v["authority"]["model_writable"], false);
    }
    #[test]
    fn fresh_envelope_does_not_refresh_frozen_topics_and_future_times_fail_closed() {
        let mut e = envelope();
        e["diagnostics"]["joint_received_at_ns"] = json!(7000000000u64);
        let v = project_sdk_diagnostics(&e, None, 1100);
        assert!(v["joints"]["position_rad"].is_null());
        assert_eq!(v["joints"]["quality"]["fresh"], false);
        assert!(v["imu"]["quaternion_wxyz_raw"].is_array());
        let v = project_sdk_diagnostics(&e, None, 999);
        assert!(v["imu"]["quaternion_wxyz_raw"].is_null());
        e["diagnostics"]["imu_received_at_ns"] = json!(10000000001u64);
        assert!(project_sdk_diagnostics(&e, None, 1100)["imu"]["angular_velocity_raw"].is_null());
    }
    #[test]
    fn inference_goal_never_claims_publication_and_actual_command_keeps_its_own_trace() {
        let inf = json!({"trace":{"runtime_session":"r1","inference_sequence":"8"},"raw_action_29":vec![0.1;29],"native_goal_22_rad":vec![0.2;22],"published":true,"status":"completed"});
        let mut e = envelope();
        let v = project_sdk_diagnostics(&e, Some(&inf), 1100);
        assert_eq!(
            v["inference"]["raw_action_29"].as_array().unwrap().len(),
            29
        );
        assert!(v["command"]["native_command_22_rad"].is_null());
        assert_eq!(v["inference"]["published"], false);
        e["last_publication"] = json!({"trace":{"runtime_session":"r1","inference_sequence":"7"},"stage":"sdk_published","target_sequence":"7","native_command_22_rad":vec![0.15;22]});
        let v = project_sdk_diagnostics(&e, Some(&inf), 1100);
        assert_eq!(v["command"]["native_command_22_rad"][0], 0.15);
        assert_eq!(v["command"]["trace"]["inference_sequence"], "7");
        assert_eq!(v["inference"]["trace"]["inference_sequence"], "8");
        assert_eq!(v["command"]["device_reported"], false);
    }
    #[test]
    fn preview_and_other_task_sequences_never_claim_publication() {
        let trace = json!({"runtime_session":"r1","inference_sequence":"8","control_epoch":"5","task_id":"motion","task_generation":"2","model_generation":"1","model_package":"model"});
        let mut inf = json!({"trace":trace,"status":"completed","preview_mode":false});
        let mut e = envelope();
        e["last_publication"] = json!({"trace":trace,"stage":"sdk_published"});
        assert_eq!(
            project_sdk_diagnostics(&e, Some(&inf), 1100)["inference"]["published"],
            true
        );
        inf["preview_mode"] = json!(true);
        assert_eq!(
            project_sdk_diagnostics(&e, Some(&inf), 1100)["inference"]["published"],
            false
        );
        inf["preview_mode"] = json!(false);
        inf["trace"]["control_epoch"] = json!("6");
        assert_eq!(
            project_sdk_diagnostics(&e, Some(&inf), 1100)["inference"]["published"],
            false
        );
    }
    #[test]
    fn malformed_unknown_and_previous_session_data_are_null_and_secrets_not_projected() {
        let mut e = envelope();
        e["runtime_key"] = json!("SECRET");
        e["diagnostics"]["native"]["position"] = json!([1, 2]);
        e["last_publication"] = json!({"trace":{"runtime_session":"old"},"stage":"sdk_published","native_command_22_rad":vec![1.0;22]});
        let inf = json!({"trace":{"runtime_session":"old"},"raw_action_29":vec![1.0;29],"bearer":"SECRET"});
        let v = project_sdk_diagnostics(&e, Some(&inf), 1100);
        assert!(v["joints"]["position_rad"].is_null());
        assert!(v["inference"]["raw_action_29"].is_null());
        assert!(v["command"]["native_command_22_rad"].is_null());
        assert!(!v.to_string().contains("SECRET"));
        let empty = project_sdk_diagnostics(&json!({}), None, 1100);
        assert!(empty["joints"]["position_rad"].is_null());
        assert!(empty["inference"]["inference_ms"].is_null());
    }
    #[test]
    fn missing_raw_fields_and_invalid_voltage_do_not_become_fake_measurements() {
        let mut e = envelope();
        for joint in e["diagnostics"]["joint_header"]["joints"]
            .as_array_mut()
            .unwrap()
        {
            joint.as_object_mut().unwrap().remove("coil_temp");
            joint["motor_vol"] = json!(300);
        }
        e["diagnostics"]["native"]["motor_voltage_raw"] = json!(vec![300; 22]);
        let v = project_sdk_diagnostics(&e, None, 1100);
        assert!(v["joints"]["coil_temperature_raw"].is_null());
        assert!(v["joints"]["motor_voltage_raw"].is_null());
        assert!(v["joints"]["motor_temperature_raw"].is_array());
    }
    #[test]
    fn sdk_log_health_expires_independently_of_policy_health_and_keeps_last_known() {
        let mut e = envelope();
        e["sdk_log_status"] = json!({"healthy":true,"written":17,"dropped":0});
        e["policy_log_status"] = json!({"healthy":true,"written":99});
        let fresh = project_sdk_diagnostics(&e, None, 1100);
        assert_eq!(fresh["logging"]["sdk"]["healthy"], true);
        assert_eq!(fresh["logging"]["policy"]["written"], 99);
        let stale = project_sdk_diagnostics(&e, None, 4000);
        assert_eq!(stale["logging"]["sdk"]["status"], "stale");
        assert_eq!(stale["logging"]["sdk"]["healthy"], false);
        assert_eq!(stale["logging"]["sdk"]["last_known"]["healthy"], true);
        assert_eq!(stale["logging"]["healthy"], false);
        e["diagnostics"]["joint_received_at_ns"] = json!(7000000000u64);
        assert_eq!(
            project_sdk_diagnostics(&e, None, 1100)["logging"]["sdk"]["status"],
            "stale"
        );
        e["sdk_sink_status"] = json!({"healthy":false,"error":"telemetry_atomic_write_failed"});
        let failed = project_sdk_diagnostics(&e, None, 1100);
        assert_eq!(failed["logging"]["sdk"]["status"], "failed");
        assert_eq!(
            failed["logging"]["sdk"]["error"],
            "telemetry_atomic_write_failed"
        );
    }
}

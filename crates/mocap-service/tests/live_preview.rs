use mocap_service::{preview::PreviewState, wire::RawPacket};

#[test]
fn pc_receive_time_stamps_once_at_callback_and_distinguishes_release_from_loss() {
    use mocap_service::{receive_time::ReceiveTimeCalibration, v2::{calibration_hash, fixture_config}};
    let mut calibration = fixture_config().calibration;
    calibration.id = "receive-time-test-calibration".into();
    calibration.hash = calibration_hash(&calibration);
    let mut state = PreviewState::new("test-stream".into());
    state.enable_h1_receive_time(Some(ReceiveTimeCalibration {
        device_id: "headset".into(),
        calibration,
        tracker_layout: None,
    })).unwrap();
    state.service(true);
    let mut raw: serde_json::Value = serde_json::from_str(include_str!("fixtures/legacy-synthetic.json")).unwrap();
    let mut tracking = match &raw["value"] {
        serde_json::Value::String(text) => serde_json::from_str::<serde_json::Value>(text).unwrap(),
        value => value.clone(),
    };
    tracking["appState"] = serde_json::json!({"focus":true});
    let mut ingest = |state: &mut PreviewState, sequence: u64, capture: u64, now: u64, trigger: f64, focus: bool| {
        tracking["Controller"]["right"]["trigger"] = trigger.into();
        tracking["appState"]["focus"] = focus.into();
        raw["value"] = tracking.clone();
        state.ingest(RawPacket {
            device_id: "headset".into(), packet_sequence: sequence.to_string(),
            capture_monotonic_ns: capture.to_string(), raw_json: raw.to_string(),
        }, now).unwrap();
    };
    ingest(&mut state, 1, 100, 130, 1., true);
    let pressed = state.h1_state(140);
    assert_eq!(pressed["native_deadman_authorized"], true);
    assert_eq!(pressed["sample_time_origin"], "pc_sdk_callback");
    assert_eq!(pressed["point_tracking_verified"], false);
    assert_eq!(pressed["latest"]["sample_age_upper_ns"], "30");
    assert_eq!(pressed["latest"]["valid_until_receiver_ns"], "80000100");
    ingest(&mut state, 2, 200, 220, 0., true);
    assert_eq!(state.h1_state(230)["latest"]["native_deadman_released"], true);
    ingest(&mut state, 3, 300, 310, 1., true);
    assert_eq!(state.h1_state(320)["last_native_deadman_release"]["packet_sequence"], "2");
    ingest(&mut state, 4, 400, 420, 0., false);
    assert_eq!(state.h1_state(430)["input_valid"], false);
    assert!(state.h1_state(430)["last_native_deadman_release"].is_null());
    ingest(&mut state, 5, 500, 80_000_501, 1., true);
    assert_eq!(state.h1_state(80_000_502)["input_valid"], false);
    state.source_lost("device_missing");
    assert_ne!(state.h1_state(80_000_503)["stream_id"], pressed["stream_id"]);

    let mut diagnostic = PreviewState::new("diagnostic".into());
    diagnostic.enable_h1_receive_time(None).unwrap();
    diagnostic.service(true);
    ingest(&mut diagnostic, 1, 100, 130, 1., true);
    let preview = diagnostic.h1_state(140);
    assert_eq!(preview["trigger_pressed"], true);
    assert_eq!(preview["input_valid"], true);
    assert_eq!(preview["native_deadman_authorized"], false);
    assert_eq!(preview["calibration_status"], "draft_only");
}

#[test]
fn real_legacy_body_is_visible_but_never_authorizes_and_expires() {
    let mut state = PreviewState::new("test-stream".into());
    state.service(true);
    let packet = RawPacket {
        device_id: "headset".into(),
        packet_sequence: "1".into(),
        capture_monotonic_ns: "100".into(),
        raw_json: include_str!("fixtures/legacy-synthetic.json").into(),
    };
    state.ingest(packet, 100).unwrap();
    let view = state.snapshot(110);
    assert_eq!(view["preview_available"], true);
    assert_eq!(view["points"].as_array().unwrap().len(), 5);
    assert_eq!(view["points"][0]["origin"], "sdk_estimated");
    assert_eq!(view["points"][0]["valid"], serde_json::Value::Null);
    assert_eq!(view["motor_permission"], false);
    assert_eq!(view["input_valid"], false);
    assert_eq!(view["teleop_ready"], false);
    assert_eq!(view["coordinate_frame"], "pico_source_y_up");
    assert_eq!(
        state.snapshot(500_000_101)["points"]
            .as_array()
            .unwrap()
            .len(),
        0
    );
    state.source_lost("device_missing");
    assert_eq!(state.snapshot(120)["preview_available"], false);
}

#[test]
fn bad_or_changed_device_never_leaves_previous_body_visible() {
    let mut state = PreviewState::new("stream".into());
    state.service(true);
    let mut p = RawPacket {
        device_id: "headset".into(),
        packet_sequence: "1".into(),
        capture_monotonic_ns: "10".into(),
        raw_json: include_str!("fixtures/legacy-synthetic.json").into(),
    };
    state.ingest(p.clone(), 10).unwrap();
    p.packet_sequence = "2".into();
    p.raw_json = "{}".into();
    assert!(state.ingest(p, 20).is_err());
    assert_eq!(state.snapshot(21)["preview_available"], false);
}

#[test]
fn actual_preview_records_raw_native_without_granting_control() {
    let base = std::env::temp_dir().join(format!("pico-preview-recording-{}", std::process::id()));
    std::fs::create_dir(&base).unwrap();
    let mut state = PreviewState::new("record-stream".into());
    state.set_record_root(base.clone()).unwrap();
    state.service(true);
    let p = RawPacket {
        device_id: "headset".into(),
        packet_sequence: "1".into(),
        capture_monotonic_ns: "10".into(),
        raw_json: include_str!("fixtures/legacy-synthetic.json").into(),
    };
    state.ingest(p.clone(), 10).unwrap();
    state.start_recording(11).unwrap();
    let path = state.snapshot(12)["recording"]["directory"]
        .as_str()
        .unwrap()
        .to_owned();
    state.ingest(p, 20).unwrap();
    state.maintain(300_000_000_012);
    state.stop_recording(300_000_000_013).unwrap();
    assert!(!state.snapshot(22)["recording"]["active"].as_bool().unwrap());
    let inspection =
        mocap_service::record::inspect(std::path::Path::new(&path), 64 * 1024 * 1024).unwrap();
    assert!(inspection.summary_complete);
    assert_eq!(inspection.packets, 1);
    assert_eq!(state.snapshot(22)["motor_permission"], false);
    assert_eq!(state.snapshot(22)["input_valid"], false);
    std::fs::remove_dir_all(base).unwrap();
}

#[test]
fn collection_recording_is_scoped_idempotent_and_does_not_grant_control() {
    let base=std::env::temp_dir().join(format!("pico-collection-owner-{}",std::process::id()));
    std::fs::create_dir(&base).unwrap();
    let mut state=PreviewState::new("owned-stream".into());state.set_record_root(base.clone()).unwrap();state.service(true);
    state.ingest(RawPacket{device_id:"headset".into(),packet_sequence:"1".into(),capture_monotonic_ns:"10".into(),raw_json:include_str!("fixtures/legacy-synthetic.json").into()},10).unwrap();
    state.recording_action("start",Some("collection-1".into()),11).unwrap();
    let first=state.snapshot(12)["recording"]["directory"].clone();
    state.recording_action("start",Some("collection-1".into()),12).unwrap();
    assert_eq!(state.snapshot(12)["recording"]["directory"],first);
    assert!(state.recording_action("stop",None,13).is_err());
    assert!(state.recording_action("start",Some("collection-2".into()),13).is_err());
    assert!(state.recording_action("stop",Some("collection-2".into()),13).is_err());
    state.recording_action("stop",Some("collection-1".into()),14).unwrap();
    state.recording_action("stop",Some("collection-1".into()),15).unwrap();
    assert_eq!(state.snapshot(15)["recording"]["active"],false);
    assert_eq!(state.snapshot(15)["motor_permission"],false);
    assert!(std::path::Path::new(first.as_str().unwrap()).join("collection.json").exists());
    std::fs::remove_dir_all(base).unwrap();
}

#[test]
fn five_point_export_contains_only_callbacks_in_the_recorded_interval() {
    use mocap_service::preview::PreviewServer;
    use serde_json::{json, Value};
    use std::{
        io::{Read, Write},
        net::TcpStream,
        sync::{Arc, Mutex},
        time::{Duration, Instant},
    };
    let clock = Instant::now();
    let receive_ns = || clock.elapsed().as_nanos() as u64;
    let base = std::env::temp_dir().join(format!("pico-five-point-test-{}", std::process::id()));
    std::fs::create_dir(&base).unwrap();
    let mut preview = PreviewState::new("five-point-stream".into());
    preview.set_record_root(base.clone()).unwrap();
    let state = Arc::new(Mutex::new(preview));
    let server = PreviewServer::bind("127.0.0.1:0".parse().unwrap(), state.clone(), clock).unwrap();
    let addr = server.addr();
    let request = |path: &str, action: Option<&str>| {
        let mut socket = TcpStream::connect(addr).unwrap();
        socket.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        if let Some(action) = action {
            let body = json!({"action":action}).to_string();
            write!(socket,
                "POST {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",
                body.len()
            ).unwrap();
        } else {
            write!(socket, "GET {path} HTTP/1.1\r\nHost: {addr}\r\n\r\n").unwrap();
        }
        let mut response = String::new();
        socket.read_to_string(&mut response).unwrap();
        let (headers, body) = response.split_once("\r\n\r\n").unwrap();
        (headers.to_owned(), body.to_owned())
    };
    let recording = "/v2/mocap/preview/five-point/recording";
    let export = "/v2/mocap/preview/five-point/export";
    assert!(request(export, None).0.starts_with("HTTP/1.1 409"));
    let before_start = receive_ns();
    let (headers, body) = request(recording, Some("start"));
    assert!(headers.starts_with("HTTP/1.1 200"));
    assert_eq!(serde_json::from_str::<Value>(&body).unwrap()["five_point_recording"]["active"], true);
    let ingest = |sequence: u64, time: u64| {
        state.lock().unwrap().ingest(RawPacket {
            device_id: "headset".into(),
            packet_sequence: sequence.to_string(),
            capture_monotonic_ns: time.to_string(),
            raw_json: include_str!("fixtures/legacy-synthetic.json").into(),
        }, receive_ns()).unwrap();
    };
    ingest(1, before_start);
    state.lock().unwrap().service(true);
    let first = receive_ns();
    ingest(2, first);
    assert!(request(export, None).0.starts_with("HTTP/1.1 409"));
    let queued = receive_ns();
    let (_, body) = request(recording, Some("stop"));
    assert_eq!(serde_json::from_str::<Value>(&body).unwrap()["five_point_recording"]["saving"], true);
    ingest(3, queued);
    let points = state.lock().unwrap().snapshot(receive_ns())["points"].as_array().unwrap().clone();
    ingest(4, receive_ns());
    let (headers, body) = request(export, None);
    assert!(headers.starts_with("HTTP/1.1 200"));
    assert!(headers.contains("Content-Type: application/x-ndjson"));
    assert!(headers.contains("Content-Disposition: attachment; filename=\"pico-five-points-"));
    let rows: Vec<Value> = body.lines().map(|line| serde_json::from_str(line).unwrap()).collect();
    assert_eq!(rows.len(), 4);
    assert_eq!(rows[0]["slots"], json!([0, 7, 8, 20, 21]));
    assert_eq!(rows[0]["point_origins"][0], "sdk_estimated");
    assert_eq!(rows[1]["pc_receive_monotonic_ns"], first.to_string());
    assert_eq!(rows[1]["packet_sequence"], "2");
    assert_eq!(rows[2]["packet_sequence"], "3");
    assert_eq!(rows[2]["pc_receive_monotonic_ns"], queued.to_string());
    for (i, point) in points.iter().enumerate() {
        assert_eq!(rows[1]["positions_m"][i], point["position_m"]);
        assert_eq!(rows[1]["quaternions_wxyz"][i], point["quaternion_wxyz"]);
    }
    let start = rows[0]["started_pc_receive_ns"].as_str().unwrap().parse::<u64>().unwrap();
    assert_eq!(rows[1]["elapsed_ns"], (first - start).to_string());
    assert_eq!(rows[3]["frame_count"], 2);
    assert_eq!(rows[3]["complete"], true);

    // Starting another interval with no usable data must not export the previous file.
    assert!(request(recording, Some("start")).0.starts_with("HTTP/1.1 200"));
    assert!(request(recording, Some("stop")).0.starts_with("HTTP/1.1 200"));
    state.lock().unwrap().flush_stopped_five_point_recording(receive_ns());
    assert!(request(export, None).0.starts_with("HTTP/1.1 409"));
    let status = &state.lock().unwrap().snapshot(receive_ns())["five_point_recording"];
    assert_eq!(status["complete"], true);
    assert_eq!(status["frame_count"], 0);
    drop(server);
    std::fs::remove_dir_all(base).unwrap();
}

#[test]
fn reconnect_distinguishes_device_loss_and_subscriber_inactivity() {
    use mocap_service::preview::ReconnectState;
    let mut state = ReconnectState::default();
    assert_eq!(state.reconnect_reason(9_999_999_999), None);
    assert_eq!(state.reconnect_reason(10_000_000_000), Some("preview_sdk_resubscribe_required"));
    state.received(11_000_000_000);
    state.source_lost(12_000_000_000);
    state.source_lost(13_000_000_000);
    assert_eq!(state.reconnect_reason(13_999_999_999), None);
    assert_eq!(state.reconnect_reason(14_000_000_000), Some("preview_device_reconnect_required"));
    state.received(14_000_000_001);
    assert_eq!(state.reconnect_reason(15_000_000_000), None);
    assert_eq!(state.reconnect_reason(24_000_000_001), Some("preview_sdk_resubscribe_required"));
    let mut missing_at_start = ReconnectState::default();
    missing_at_start.source_lost(0);
    assert_eq!(missing_at_start.reconnect_reason(3_000_000_000), None);
    assert_eq!(missing_at_start.reconnect_reason(10_000_000_000), Some("preview_sdk_resubscribe_required"));
}

#[test]
fn manual_reconnect_http_invalidates_old_input_without_granting_motion() {
    use mocap_service::preview::PreviewServer;
    use std::{io::{Read, Write}, net::TcpStream, sync::{Arc,Mutex}, time::Instant};
    let mut preview = PreviewState::new("old-stream".into());
    preview.enable_h1_receive_time(None).unwrap();
    preview.service(true);
    let mut raw: serde_json::Value = serde_json::from_str(include_str!("fixtures/legacy-synthetic.json")).unwrap();
    let mut tracking: serde_json::Value = match &raw["value"] {
        serde_json::Value::String(text) => serde_json::from_str(text).unwrap(),
        value => value.clone(),
    };
    tracking["appState"] = serde_json::json!({"focus":true});
    tracking["Controller"]["right"]["trigger"] = 1.0.into();
    raw["value"] = tracking;
    preview.ingest(RawPacket { device_id:"headset".into(), packet_sequence:"1".into(),
        capture_monotonic_ns:"100".into(), raw_json:raw.to_string() },130).unwrap();
    let old = preview.h1_state(140)["stream_id"].clone();
    let state = Arc::new(Mutex::new(preview));
    let server = PreviewServer::bind("127.0.0.1:0".parse().unwrap(), state.clone(), Instant::now()).unwrap();
    let addr = server.addr();
    for (body, expected) in [(r#"{"action":"start"}"#, "409"), (r#"{"action":"reconnect"}"#, "200")] {
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(std::time::Duration::from_secs(2))).unwrap();
        write!(s,"POST /v2/mocap/preview/reconnect HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{body}",body.len()).unwrap();
        let mut response=String::new(); s.read_to_string(&mut response).unwrap();
        assert!(response.starts_with(&format!("HTTP/1.1 {expected}")));
    }
    let state = state.lock().unwrap();
    assert!(state.reconnect_requested());
    assert_eq!(state.h1_state(150)["input_valid"],false);
    assert_ne!(state.h1_state(150)["stream_id"],old);
    assert_eq!(state.snapshot(150)["motor_permission"],false);
}

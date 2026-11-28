#![cfg(feature = "native")]
//! Mock fixed-array callback fixtures only. No vendor shared library is loaded.
use mocap_service::{
    native_v2::canonical_callback_frame,
    sdk::{callback, CallbackContext, DeviceState, SDK_STATE},
    v2::{calibration_hash, fixture_config, fixture_frame},
    v2_transport::{NativeProducer, Server},
};
use sha2::{Digest, Sha256};
use std::ffi::c_void;
fn mock_config() -> mocap_service::v2::Config {
    let mut c = fixture_config();
    c.source_id = "mock-sdk-source".into();
    c.device_id = "MOCK-PICO-V2".into();
    c.producer = "mock-canonical-producer/v2".into();
    c.calibration.id = "MOCK-CALIBRATION-FOR-TEST".into();
    c.calibration.hash = calibration_hash(&c.calibration);
    c.calibration_status = "verified".into();
    c.native_enabled = true;
    c.producer_verified = true;
    c.clock_verified = true;
    c.source_clock_id = "mock-source-clock".into();
    c.native_token_sha256 = Some(format!("{:x}", Sha256::digest(b"mock-native-secret-token")));
    c
}
#[test]
fn native_receiver_keeps_a_recent_release_across_a_new_pressed_frame() {
    use edge_core::mocap::SourceKind;
    use mocap_service::v2::Receiver;

    let c = mock_config();
    let mut receiver = Receiver::new(c.clone()).unwrap();
    receiver.connect("trigger-fixture", SourceKind::Native, 1).unwrap();
    let mut released = fixture_frame(&c, "trigger-fixture", 1, 100);
    released.deadman.pressed = false;
    receiver.packet(&serde_json::to_string(&released).unwrap(), 110).unwrap();
    let mut pressed = fixture_frame(&c, "trigger-fixture", 2, 200);
    pressed.deadman.pressed = true;
    receiver.packet(&serde_json::to_string(&pressed).unwrap(), 210).unwrap();
    let state = receiver.state(211);
    assert_eq!(state["native_deadman_authorized"], true);
    assert_eq!(state["latest"]["native_deadman_released"], false);
    assert_eq!(state["last_native_deadman_release"]["packet_sequence"], "1");
    receiver.disconnect();
    assert!(receiver.state(212)["last_native_deadman_release"].is_null());
}
#[test]
fn upgraded_unity_tracking_envelope_preserves_canonical_fields_without_legacy_upgrade() {
    let mut c = mock_config();
    c.profile = edge_core::mocap_v2::PROFILE_FOUR_POINT.into();
    let mut frame = fixture_frame(&c, "canonical-sdk-stream", 1, 100);
    frame.points[0].tracked = false;
    let wrapped=serde_json::json!({"functionName":"Tracking","value":serde_json::to_string(&frame).unwrap()}).to_string();
    let decoded = canonical_callback_frame(&c, &c.device_id, &wrapped).unwrap();
    assert_eq!(decoded.profile, c.profile);
    assert_eq!(decoded.points[0].sample_source_ns, 100);
    assert!(!decoded.points[0].tracked);
    let forged =
        serde_json::json!({"functionName":"Other","value":serde_json::to_string(&frame).unwrap()})
            .to_string();
    assert!(canonical_callback_frame(&c, &c.device_id, &forged).is_err());
}
#[test]
fn mock_c_abi_callback_canonical_frame_reaches_native_receiver_without_metadata_rewrite() {
    let c = mock_config();
    let mut f = fixture_frame(&c, "producer-owned-stream", 42, 100);
    f.deadman.pressed = false;
    f.points[0].sample_sequence = 21;
    let raw = serde_json::to_string(&f).unwrap();
    let (ctx, events) = CallbackContext::channel(2);
    let mut payload = DeviceState {
        dev_id: [0; 32],
        state_json: [0; 16352],
    };
    payload.dev_id[..c.device_id.len()].copy_from_slice(c.device_id.as_bytes());
    payload.state_json[..raw.len()].copy_from_slice(raw.as_bytes());
    unsafe {
        callback(
            &ctx as *const _ as *mut c_void,
            SDK_STATE,
            0,
            &mut payload as *mut _ as *mut c_void,
        );
    }
    payload.state_json.fill(0);
    let event = events.try_recv().unwrap();
    let (device, owned) = event.payload().unwrap();
    let decoded = canonical_callback_frame(&c, &device, &owned).unwrap();
    assert_eq!(decoded.packet_sequence, 42);
    assert_eq!(decoded.points[0].sample_sequence, 21);
    assert_eq!(decoded.points[0].sample_source_ns, 100);
    assert_eq!(
        serde_json::to_value(&decoded).unwrap(),
        serde_json::to_value(&f).unwrap()
    );
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        c.clone(),
        "mock-offline-secret-token".into(),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let mut publisher = NativeProducer::connect(
        &format!("ws://{addr}/v2/mocap/native"),
        "mock-native-secret-token".into(),
        &c,
        decoded.stream_id.clone(),
    )
    .unwrap();
    let ack = publisher.packet(decoded).unwrap();
    assert_eq!(ack["accepted"], true, "{ack}");
    assert_eq!(ack["verified"]["source_kind"], "native");
    assert_eq!(ack["verified"]["packet_sequence"], "42");
    assert_eq!(ack["verified"]["native_deadman_authorized"], false);
    assert_eq!(
        publisher.source_event("callback_overflow", 3).unwrap()["accepted"],
        true
    );
    publisher.goodbye().unwrap();
    worker.stop().unwrap();
}
#[test]
fn callback_adapter_never_upgrades_legacy_missing_or_forged_fields() {
    let c = mock_config();
    assert!(canonical_callback_frame(
        &c,
        &c.device_id,
        include_str!("fixtures/legacy-synthetic.json")
    )
    .is_err());
    let frame = fixture_frame(&c, "producer-owned-stream", 1, 100);
    let raw = serde_json::to_string(&frame).unwrap();
    assert!(canonical_callback_frame(&c, "OTHER-DEVICE", &raw).is_err());
    let mut value = serde_json::to_value(&frame).unwrap();
    value["points"][0].as_object_mut().unwrap().remove("valid");
    assert!(canonical_callback_frame(&c, &c.device_id, &value.to_string()).is_err());
    let mut value = serde_json::to_value(&frame).unwrap();
    value["source_kind"] = "native".into();
    assert!(canonical_callback_frame(&c, &c.device_id, &value.to_string()).is_err());
    assert!(
        NativeProducer::validate_credentials(&fixture_config(), "mock-native-secret-token")
            .is_err()
    );
    assert!(NativeProducer::validate_credentials(&c, "mock-offline-secret-token").is_err());
    assert!(NativeProducer::validate_endpoint("ws://192.168.1.2:8773/v2/mocap/native").is_err());
}
#[test]
fn capture_cli_requires_explicit_enable_before_any_sdk_access() {
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_mocap-service"))
        .arg("capture-v2")
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("native_v2_capture_requires_explicit_enable")
    );
}

#[test]
fn preview_stop_marker_is_rejected_before_sdk_or_port_access() {
    let marker = std::env::temp_dir().join(format!(
        "pico-preview-preexisting-stop-{}",
        std::process::id()
    ));
    std::fs::write(&marker, b"stop").unwrap();
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let output = std::process::Command::new(env!("CARGO_BIN_EXE_mocap-service"))
        .args([
            "preview-native",
            "--sdk",
            "/missing-sdk-that-must-not-be-read",
            "--listen",
            &listener.local_addr().unwrap().to_string(),
            "--stop-file",
            marker.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(
        String::from_utf8_lossy(&output.stderr).contains("stop_file_already_exists"),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    std::fs::remove_file(marker).unwrap();
}

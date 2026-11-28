use edge_core::mocap::SourceKind;
use mocap_service::v2::{fixture_config, fixture_frame, Receiver};

#[test]
fn fixture_verification_expiry_and_recenter_latch() {
    let config = fixture_config();
    let mut rx = Receiver::new(config.clone()).unwrap();
    rx.connect("stream", SourceKind::Synthetic, 1).unwrap();
    let f = fixture_frame(&config, "stream", 1, 100);
    rx.packet(&serde_json::to_string(&f).unwrap(), 110).unwrap();
    let state = rx.state(120);
    assert_eq!(state["input_valid"], true);
    assert_eq!(state["native_deadman_authorized"], false);
    assert_eq!(state["latest"]["source_kind"], "synthetic");
    assert_eq!(state["latest"]["positions_m"][0][2], 1.0);
    assert_eq!(rx.state(100_000_110)["input_valid"], false);
    rx.disconnect();
    assert!(rx.connect("stream", SourceKind::Synthetic, 130).is_err());
    rx.connect("fresh-stream", SourceKind::Synthetic, 130)
        .unwrap();
    let mut recenter = fixture_frame(&config, "fresh-stream", 2, 200);
    recenter.recentered = true;
    assert!(rx
        .packet(&serde_json::to_string(&recenter).unwrap(), 210)
        .is_err());
    rx.disconnect();
    assert!(rx
        .connect("new-stream", SourceKind::Synthetic, 300)
        .is_err());
}

#[test]
fn invalid_config_native_forgery_missing_nan_and_time_fail_closed() {
    let config = fixture_config();
    let mut draft = config.clone();
    draft.calibration_status = "draft".into();
    assert!(Receiver::new(draft).is_err());
    let mut corrupt = config.clone();
    corrupt.calibration.scale = 2.;
    assert!(Receiver::new(corrupt).is_err());
    let mut rx = Receiver::new(config.clone()).unwrap();
    assert!(rx.connect("stream", SourceKind::Native, 1).is_err());
    rx.connect("stream", SourceKind::Replay, 1).unwrap();
    let f = fixture_frame(&config, "stream", 1, 100);
    let mut forged = serde_json::to_value(&f).unwrap();
    forged["source_kind"] = "native".into();
    assert!(rx.packet(&forged.to_string(), 110).is_err());
    let mut missing = f.clone();
    missing.points.pop();
    assert!(rx
        .packet(&serde_json::to_string(&missing).unwrap(), 110)
        .is_err());
    let mut nonfinite = serde_json::to_value(&f).unwrap();
    nonfinite["points"][0]["position_m"][0] = serde_json::Value::Null;
    assert!(rx.packet(&nonfinite.to_string(), 110).is_err());
    let text = serde_json::to_string(&f).unwrap();
    assert!(rx
        .packet(&text.replace("[0.0,0.0,1.0]", "[NaN,0.0,1.0]"), 110)
        .is_err());
    rx.packet(&text, 110).unwrap();
    assert_eq!(rx.state(111)["native_deadman_authorized"], false);
    assert!(rx.packet(&text, 120).is_err());
    assert_eq!(rx.state(121)["input_valid"], false);
    let mut backwards = fixture_frame(&config, "stream", 2, 99);
    backwards.deadman.sample_source_ns = 99;
    assert!(rx
        .packet(&serde_json::to_string(&backwards).unwrap(), 130)
        .is_err());
    rx.disconnect();
    assert!(rx.connect("new-stream", SourceKind::Replay, 140).is_err());
}

fn state(addr: std::net::SocketAddr) -> serde_json::Value {
    use std::io::{Read, Write};
    let mut s = std::net::TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(std::time::Duration::from_secs(2)))
        .unwrap();
    write!(
        s,
        "GET /v2/mocap/state HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"
    )
    .unwrap();
    let mut text = String::new();
    s.read_to_string(&mut text).unwrap();
    serde_json::from_str(text.split_once("\r\n\r\n").unwrap().1).unwrap()
}

#[test]
fn websocket_record_and_cli_replay_use_real_routes_without_native_permission() {
    use mocap_service::{
        v2::{visit_records, Config},
        v2_transport::{OfflineProducer, Server},
    };
    use std::{fs, process::Command, time::Duration};
    let root = std::env::temp_dir().join(format!("mocap-v2-chain-{}", std::process::id()));
    if root.exists() {
        fs::remove_dir_all(&root).unwrap();
    }
    fs::create_dir(&root).unwrap();
    let c = fixture_config();
    let token = "offline-fixture-test-token";
    let config = root.join("config.json");
    fs::write(&config, serde_json::to_vec(&c).unwrap()).unwrap();
    let loaded = Config::load(&config).unwrap();
    let token_file = root.join("token");
    fs::write(&token_file, token).unwrap();
    use std::os::unix::fs::PermissionsExt;
    fs::set_permissions(&token_file, fs::Permissions::from_mode(0o600)).unwrap();
    let record = root.join("record");
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        loaded,
        token.into(),
        Some(&record),
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    assert_eq!(state(addr)["input_valid"], false);
    let mut producer = OfflineProducer::connect(
        &format!("ws://{addr}/v2/mocap/synthetic"),
        token.into(),
        &c,
        "record-stream".into(),
        SourceKind::Synthetic,
    )
    .unwrap();
    assert!(OfflineProducer::connect(
        &format!("ws://{addr}/v2/mocap/synthetic"),
        token.into(),
        &c,
        "competing-stream".into(),
        SourceKind::Synthetic
    )
    .is_err());
    for sequence in 1..=3 {
        let ack = producer
            .packet(fixture_frame(
                &c,
                "record-stream",
                sequence,
                producer.receiver_now(),
            ))
            .unwrap();
        assert_eq!(ack["accepted"], true, "{ack}");
        assert_eq!(state(addr)["native_deadman_authorized"], false);
        assert_eq!(state(addr)["input_valid"], true);
        if sequence == 1 {
            let bad = producer
                .rejected_wire("{\"type\":\"frame\",\"frame\":{\"schema\":\"bad\"}}")
                .unwrap();
            assert_eq!(bad["accepted"], false);
            assert_eq!(state(addr)["input_valid"], false);
        }
        if sequence == 2 {
            assert_eq!(
                producer.source_event("callback_overflow", 3).unwrap()["accepted"],
                true
            );
            assert_eq!(state(addr)["input_valid"], false);
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    std::thread::sleep(Duration::from_millis(110));
    assert_eq!(state(addr)["input_valid"], false);
    producer.goodbye().unwrap();
    drop(producer);
    worker.stop().unwrap();
    let mut packets = 0;
    let mut source_events = 0;
    visit_records(&record, |r| {
        if r["event"] == "source_event" {
            source_events += 1;
            assert_eq!(r["reason"], "callback_overflow");
            assert_eq!(r["overflow"], "3");
        }
        if r["raw_json"].is_string() {
            packets += 1;
            assert_eq!(r["source_kind"], "synthetic");
            if r["accepted"] == true {
                assert_eq!(r["verified"]["native_deadman_authorized"], false);
            } else {
                assert!(r["verified"].is_null());
            }
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(packets, 4);
    assert_eq!(source_events, 1);
    let summary: serde_json::Value =
        serde_json::from_slice(&fs::read(record.join("summary.json")).unwrap()).unwrap();
    assert_eq!(summary["complete"], true);
    let replay_record = root.join("replayed");
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        c,
        token.into(),
        Some(&replay_record),
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let output = Command::new(env!("CARGO_BIN_EXE_mocap-service"))
        .args(["replay-v2", "--config"])
        .arg(&config)
        .arg("--token-file")
        .arg(&token_file)
        .arg("--endpoint")
        .arg(format!("ws://{addr}/v2/mocap/replay"))
        .arg("--record-dir")
        .arg(&record)
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let out: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(out["accepted"], "3");
    assert_eq!(out["native_authorized"], false);
    worker.stop().unwrap();
    let mut replay_source_events = 0;
    visit_records(&replay_record, |r| {
        if r["event"] == "source_event" {
            replay_source_events += 1;
            assert_eq!(r["reason"], "callback_overflow");
            assert_eq!(r["overflow"], "3");
        }
        if r["raw_json"].is_string() {
            assert_eq!(r["source_kind"], "replay");
            if r["accepted"] == true {
                assert_eq!(r["verified"]["native_deadman_authorized"], false);
            } else {
                assert!(r["verified"].is_null());
            }
        }
        Ok(())
    })
    .unwrap();
    assert_eq!(replay_source_events, 1);
    let file = record.join("frames.jsonl");
    use std::io::Write;
    std::fs::OpenOptions::new()
        .append(true)
        .open(file)
        .unwrap()
        .write_all(b"tampered\n")
        .unwrap();
    assert!(visit_records(&record, |_| Ok(())).is_err());
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn verified_native_config_still_requires_distinct_native_credential() {
    use mocap_service::v2_transport::{OfflineProducer, Server};
    use sha2::{Digest, Sha256};
    let mut c = fixture_config();
    c.native_enabled = true;
    c.calibration_status = "verified".into();
    c.producer_verified = true;
    c.clock_verified = true;
    c.native_token_sha256 = Some(format!("{:x}", Sha256::digest(b"native-separate-secret")));
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        c.clone(),
        "offline-fixture-test-token".into(),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    assert!(OfflineProducer::connect(
        &format!("ws://{addr}/v2/mocap/native"),
        "offline-fixture-test-token".into(),
        &c,
        "stream".into(),
        SourceKind::Native
    )
    .is_err());
    // Send a forged native claim without using the offline client's built-in safeguard.
    let (mut ws, _) = tungstenite::connect(format!("ws://{addr}/v2/mocap/native")).unwrap();
    let hello = mocap_service::v2_transport::Hello {
        schema: "embodied.mocap.transport/v2".into(),
        token: "offline-fixture-test-token".into(),
        source_id: c.source_id.clone(),
        device_id: c.device_id.clone(),
        stream_id: "forged-native".into(),
        producer: c.producer.clone(),
        profile: c.profile.clone(),
    };
    ws.send(tungstenite::Message::Text(
        serde_json::to_string(&hello).unwrap().into(),
    ))
    .unwrap();
    let ack: serde_json::Value =
        serde_json::from_str(&ws.read().unwrap().into_text().unwrap()).unwrap();
    assert_eq!(ack["accepted"], false);
    assert_eq!(state(addr)["native_deadman_authorized"], false);
    worker.stop().unwrap();
}

#[test]
fn recenter_latch_survives_restart_until_config_epoch_changes() {
    use mocap_service::v2::calibration_hash;
    let path = std::env::temp_dir().join(format!("mocap-v2-lifecycle-{}.json", std::process::id()));
    let _ = std::fs::remove_file(&path);
    let mut c = fixture_config();
    let mut rx = Receiver::new(c.clone()).unwrap();
    rx.attach_lifecycle(&path).unwrap();
    assert!(Receiver::new(c.clone())
        .unwrap()
        .attach_lifecycle(&path)
        .is_err());
    rx.connect("stream", SourceKind::Synthetic, 1).unwrap();
    let mut f = fixture_frame(&c, "stream", 1, 100);
    f.recentered = true;
    assert!(rx.packet(&serde_json::to_string(&f).unwrap(), 110).is_err());
    drop(rx);
    assert!(Receiver::new(c.clone())
        .unwrap()
        .attach_lifecycle(&path)
        .is_err());
    c.calibration.epoch += 1;
    c.calibration.hash = calibration_hash(&c.calibration);
    let mut rx = Receiver::new(c).unwrap();
    rx.attach_lifecycle(&path).unwrap();
    rx.connect("new-stream", SourceKind::Synthetic, 1).unwrap();
    drop(rx);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn v2_routes_reject_untrusted_hosts_origins_and_credentials() {
    use mocap_service::v2_transport::{OfflineProducer, Server};
    use std::io::{Read, Write};
    let c = fixture_config();
    let token = "offline-fixture-test-token";
    assert!(Server::bind("0.0.0.0:0".parse().unwrap(), c.clone(), token.into(), None).is_err());
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        c.clone(),
        token.into(),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    for extra in [
        "Host: attacker.example\r\n".to_string(),
        format!("Host: {addr}\r\nOrigin: http://localhost\r\n"),
        format!("Host: {addr}\r\nHost: attacker.example\r\n"),
    ] {
        let mut tcp = std::net::TcpStream::connect(addr).unwrap();
        write!(tcp, "GET /v2/mocap/state HTTP/1.1\r\n{extra}\r\n").unwrap();
        let mut text = String::new();
        tcp.read_to_string(&mut text).unwrap();
        assert!(text.starts_with("HTTP/1.1 403"));
    }
    assert!(OfflineProducer::connect(
        &format!("ws://{addr}/v2/mocap/synthetic"),
        "incorrect-fixture-test-token".into(),
        &c,
        "wrong-token".into(),
        SourceKind::Synthetic
    )
    .is_err());
    assert_eq!(state(addr)["input_valid"], false);
    worker.stop().unwrap();
}

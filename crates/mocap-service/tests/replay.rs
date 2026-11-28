use edge_core::mocap::SourceKind;
use mocap_service::{
    health::ReceiverConfig,
    parse::{parse_packet, ParseIdentity},
    record::{Record, Recorder},
    transport::{Producer, Server, Worker},
    wire::{Hello, Message, RawPacket},
};
use std::{
    io::{Read, Write},
    net::TcpStream,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::{Duration, Instant},
};
struct Fixture {
    root: PathBuf,
    token: PathBuf,
    recording: PathBuf,
    port: u16,
    worker: Option<Worker>,
}
impl Fixture {
    fn new(name: &str) -> Self {
        use std::os::unix::fs::PermissionsExt;
        let root = std::env::temp_dir().join(format!("mocap-replay-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir(&root).unwrap();
        let token = root.join("token");
        std::fs::write(&token, "replay-regression-private-token").unwrap();
        std::fs::set_permissions(&token, std::fs::Permissions::from_mode(0o600)).unwrap();
        let recording = root.join("input");
        let server = Server::bind(
            "127.0.0.1:0".parse().unwrap(),
            ReceiverConfig::new(
                "replay-regression-private-token".into(),
                "fixture".into(),
                "device".into(),
            ),
            Some(root.join("output")),
        )
        .unwrap();
        let port = server.addr().port();
        Self {
            root,
            token,
            recording,
            port,
            worker: Some(server.start()),
        }
    }
    fn command(&self) -> Command {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_mocap-service"));
        cmd.args([
            "replay",
            "--record-dir",
            self.recording.to_str().unwrap(),
            "--endpoint",
            &format!("ws://127.0.0.1:{}/v1/mocap/replay", self.port),
            "--source-id",
            "fixture",
            "--device-id",
            "device",
            "--token-file",
            self.token.to_str().unwrap(),
        ]);
        cmd
    }
    fn state(&self) -> serde_json::Value {
        read_state(self.port)
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        if let Some(w) = self.worker.take() {
            let _ = w.stop();
        }
        let _ = std::fs::remove_dir_all(&self.root);
    }
}
fn read_state(port: u16) -> serde_json::Value {
    let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
    s.write_all(b"GET /v1/mocap/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .unwrap();
    let mut text = String::new();
    s.read_to_string(&mut text).unwrap();
    serde_json::from_str(text.split("\r\n\r\n").nth(1).unwrap()).unwrap()
}

fn packet(sequence: &str, raw: &str) -> RawPacket {
    RawPacket {
        device_id: "device".into(),
        packet_sequence: sequence.into(),
        capture_monotonic_ns: sequence.into(),
        raw_json: raw.into(),
    }
}
fn good(sequence: &str, now: u64) -> Record {
    let raw = packet(
        sequence,
        r#"{"functionName":"Tracking","value":{"Head":{"pose":"1,2,3,0,0,0,1"}}}"#,
    );
    let frame = parse_packet(
        &raw,
        &ParseIdentity {
            source_kind: SourceKind::Synthetic,
            source_id: "fixture".into(),
            stream_id: "original-stream".into(),
        },
    );
    Record::packet(raw, frame, now)
}
fn write_records(path: &Path, records: Vec<Record>) {
    let mut r = Recorder::create(path, 65536, 65536).unwrap();
    for record in records {
        r.push(record).unwrap();
    }
    r.finish().unwrap();
}
fn bounded_output(mut command: Command, timeout: Duration) -> std::process::Output {
    command.stdout(Stdio::piped()).stderr(Stdio::piped());
    let mut child = command.spawn().unwrap();
    let deadline = Instant::now() + timeout;
    loop {
        if child.try_wait().unwrap().is_some() {
            return child.wait_with_output().unwrap();
        }
        if Instant::now() >= deadline {
            let _ = child.kill();
            let output = child.wait_with_output().unwrap();
            panic!(
                "replay exceeded wall-clock budget: {}",
                String::from_utf8_lossy(&output.stderr)
            );
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}
#[test]
fn native_preview_recording_replays_as_replay_with_source_gap_preserved() {
    let mut fixture = Fixture::new("native-preview");
    let mut preview = mocap_service::preview::PreviewState::new("original-native".into());
    preview
        .set_record_root(fixture.root.join("native"))
        .unwrap();
    preview.service(true);
    let raw = include_str!("fixtures/legacy-synthetic.json");
    preview.ingest(packet("1", raw), 100).unwrap();
    preview.start_recording(110).unwrap();
    fixture.recording = PathBuf::from(
        preview.snapshot(111)["recording"]["directory"]
            .as_str()
            .unwrap(),
    );
    preview.source_lost_with_overflow("callback_overflow", 3);
    preview.service(true);
    preview.ingest(packet("2", raw), 120).unwrap();
    preview.ingest(packet("3", raw), 130).unwrap();
    drop(preview);
    let output = bounded_output(fixture.command(), Duration::from_secs(2));
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let info: serde_json::Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(info["source_kind"], "replay");
    assert_eq!(info["sent"], "2");
    assert_eq!(info["source_events"], "1");
    assert_eq!(fixture.state()["native_data_ready"], false);
}
#[test]
fn tiny_speed_rejects_nonfinite_or_out_of_deadline_gap_without_panic_or_sleeping() {
    for (name, speed) in [("subnormal", "5e-324"), ("long-gap", "0.0000000001")] {
        let fixture = Fixture::new(name);
        write_records(
            &fixture.recording,
            vec![good("1", 0), good("2", 1_000_000_000)],
        );
        let mut cmd = fixture.command();
        cmd.args(["--speed", speed, "--seconds", "1"]);
        let output = bounded_output(cmd, Duration::from_secs(2));
        assert_eq!(
            output.status.code(),
            Some(1),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let error = String::from_utf8_lossy(&output.stderr);
        assert!(
            error.contains("replay_scaled_gap_invalid") || error.contains("replay_duration_limit"),
            "{error}"
        );
        assert!(!error.contains("panicked"));
    }
}
#[test]
fn step_mode_waits_for_input_only_until_global_deadline() {
    let fixture = Fixture::new("step-timeout");
    write_records(&fixture.recording, vec![good("1", 0)]);
    let mut cmd = fixture.command();
    cmd.args(["--step", "--seconds", "1"]).stdin(Stdio::piped());
    let output = bounded_output(cmd, Duration::from_secs(2));
    assert_eq!(output.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&output.stderr).contains("replay_duration_limit"));
}
#[test]
fn source_fault_counts_and_rejected_packets_survive_recording_and_replay_in_order() {
    let mut fixture = Fixture::new("health-trace");
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "replay-regression-private-token".into(),
            "fixture".into(),
            "device".into(),
        ),
        Some(fixture.recording.clone()),
    )
    .unwrap();
    let original_port = server.addr().port();
    let worker = server.start();
    let hello = Hello::new(
        "replay-regression-private-token".into(),
        "fixture".into(),
        "device".into(),
        "original-stream".into(),
        SourceKind::Synthetic,
    );
    let mut original = Producer::connect(
        &format!("ws://127.0.0.1:{original_port}/v1/mocap/synthetic"),
        hello,
    )
    .unwrap();
    original.packet(good("1", 0).raw.unwrap()).unwrap();
    original
        .send(Message::SourceEvent {
            reason: "sdk_device_missing".into(),
            overflow: "0".into(),
        })
        .unwrap();
    original
        .send(Message::SourceEvent {
            reason: "callback_overflow".into(),
            overflow: "7".into(),
        })
        .unwrap();
    original.packet(packet("2", "{malformed")).unwrap();
    original.packet(good("3", 0).raw.unwrap()).unwrap();
    original.goodbye().unwrap();
    let mut received = false;
    for _ in 0..100 {
        let state = read_state(original_port);
        if state["counters"]["accepted"] == "2"
            && state["counters"]["rejected"] == "1"
            && state["streaming"] == false
        {
            received = true;
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(
        received,
        "original receiver did not process the complete trace"
    );
    worker.stop().unwrap();
    let text = std::fs::read_to_string(fixture.recording.join("raw-000.jsonl")).unwrap();
    let events = text
        .lines()
        .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
        .collect::<Vec<_>>();
    let overflow = events
        .iter()
        .find(|r| r["event"] == "callback_overflow")
        .unwrap_or_else(|| panic!("no callback event in {text}"));
    assert_eq!(
        overflow["overflow"], "7",
        "recording discarded exact overflow metadata"
    );
    let output = bounded_output(fixture.command(), Duration::from_secs(2));
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    std::thread::sleep(Duration::from_millis(20));
    let state = fixture.state();
    assert_eq!(state["source_kind"], "replay");
    assert_eq!(state["counters"]["accepted"], "2");
    assert_eq!(state["counters"]["rejected"], "1");
    assert_eq!(state["counters"]["callback_overflow"], "7");
    assert_eq!(state["streaming"], false);
    fixture.worker.take().unwrap().stop().unwrap();
    let mut order = Vec::new();
    mocap_service::record::visit(&fixture.root.join("output"), 65536, |r| {
        order.push(if let Some(e) = r.event {
            e
        } else {
            format!("packet:{}:{}", r.raw.unwrap().packet_sequence, r.accepted)
        });
        Ok(())
    })
    .unwrap();
    assert_eq!(
        order,
        [
            "source_connected",
            "packet:1:true",
            "sdk_device_missing",
            "callback_overflow",
            "packet:2:false",
            "packet:3:true",
            "end_of_stream"
        ]
    );
}
#[test]
fn legacy_fault_count_and_unknown_critical_events_fail_explicitly() {
    for (name, event, error) in [
        (
            "legacy-overflow",
            "callback_overflow",
            "replay_legacy_event_overflow_unknown",
        ),
        (
            "unknown-event",
            "new_tracking_fault",
            "replay_unsupported_event",
        ),
    ] {
        let fixture = Fixture::new(name);
        write_records(&fixture.recording, vec![Record::event(event, 0)]);
        let output = bounded_output(fixture.command(), Duration::from_secs(2));
        assert_eq!(output.status.code(), Some(1));
        assert!(
            String::from_utf8_lossy(&output.stderr).contains(error),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
    }
}
#[test]
fn recorded_receiver_faults_replay_with_exact_reasons() {
    for (i, reason) in [
        "input_rate_exceeded",
        "invalid_source_event",
        "invalid_or_duplicate_json",
        "invalid_wire_message",
        "json_depth_exceeded",
        "binary_message_rejected",
    ]
    .into_iter()
    .enumerate()
    {
        let mut fixture = Fixture::new(&format!("receiver-fault-{i}"));
        write_records(
            &fixture.recording,
            vec![
                Record::event("source_connected", 0),
                Record::source_event(reason, 0, 1),
                Record::event("transport_disconnected", 2),
            ],
        );
        let output = bounded_output(fixture.command(), Duration::from_secs(2));
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let path = fixture.root.join("output/raw-000.jsonl");
        let mut seen = false;
        for _ in 0..100 {
            if std::fs::read_to_string(&path)
                .unwrap_or_default()
                .contains(reason)
            {
                seen = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(seen, "receiver fault {reason} was skipped");
        fixture.worker.take().unwrap().stop().unwrap();
    }
}

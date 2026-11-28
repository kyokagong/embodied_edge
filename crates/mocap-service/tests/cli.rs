use std::{
    io::{Read, Write},
    net::{TcpListener, TcpStream},
    process::{Command, Stdio},
    time::Duration,
};
fn port() -> u16 {
    TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}
fn state(port: u16) -> serde_json::Value {
    let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
    s.write_all(b"GET /v1/mocap/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .unwrap();
    let mut b = String::new();
    s.read_to_string(&mut b).unwrap();
    serde_json::from_str(b.split("\r\n\r\n").nth(1).unwrap()).unwrap()
}
#[test]
fn fixture_capture_receiver_record_inspect_replay_use_real_cli_and_enforce_replay_kind() {
    let bin = env!("CARGO_BIN_EXE_mocap-service");
    let root = std::env::temp_dir().join(format!("mocap-cli-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir(&root).unwrap();
    let token = root.join("token");
    std::fs::write(&token, "this-is-a-long-test-token").unwrap();
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&token, std::fs::Permissions::from_mode(0o600)).unwrap();
    }
    let fixture = root.join("fixture.json");
    std::fs::write(
        &fixture,
        r#"{"functionName":"Tracking","value":{"Head":{"pose":"1,2,3,0,0,0,1"}}}"#,
    )
    .unwrap();
    let recording = root.join("recording");
    let p = port();
    let mut receiver = Command::new(bin)
        .args([
            "receive",
            "--listen",
            &format!("127.0.0.1:{p}"),
            "--source-id",
            "fixture",
            "--device-id",
            "test",
            "--token-file",
            token.to_str().unwrap(),
            "--record-dir",
            recording.to_str().unwrap(),
            "--seconds",
            "1",
        ])
        .stdout(Stdio::null())
        .spawn()
        .unwrap();
    for _ in 0..100 {
        if TcpStream::connect(("127.0.0.1", p)).is_ok() {
            break;
        }
        std::thread::sleep(Duration::from_millis(10))
    }
    let output = Command::new(bin)
        .args([
            "capture",
            "--fixture",
            fixture.to_str().unwrap(),
            "--endpoint",
            &format!("ws://127.0.0.1:{p}/v1/mocap/synthetic"),
            "--source-id",
            "fixture",
            "--device-id",
            "test",
            "--token-file",
            token.to_str().unwrap(),
            "--count",
            "3",
            "--interval-ms",
            "10",
        ])
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(state(p)["counters"]["accepted"], "3");
    assert!(receiver.wait().unwrap().success());
    let inspected = Command::new(bin)
        .args(["inspect", "--record-dir", recording.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(inspected.status.success());
    let info: serde_json::Value = serde_json::from_slice(&inspected.stdout).unwrap();
    assert_eq!(info["accepted"], 3);
    let p2 = port();
    let mut receiver = Command::new(bin)
        .args([
            "receive",
            "--listen",
            &format!("127.0.0.1:{p2}"),
            "--source-id",
            "fixture",
            "--device-id",
            "test",
            "--token-file",
            token.to_str().unwrap(),
            "--seconds",
            "1",
        ])
        .stdout(Stdio::null())
        .spawn()
        .unwrap();
    for _ in 0..100 {
        if TcpStream::connect(("127.0.0.1", p2)).is_ok() {
            break;
        }
        std::thread::sleep(Duration::from_millis(10))
    }
    let out = Command::new(bin)
        .args([
            "replay",
            "--record-dir",
            recording.to_str().unwrap(),
            "--endpoint",
            &format!("ws://127.0.0.1:{p2}/v1/mocap/replay"),
            "--source-id",
            "fixture",
            "--device-id",
            "test",
            "--token-file",
            token.to_str().unwrap(),
            "--speed",
            "2",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    std::thread::sleep(Duration::from_millis(10));
    let end = state(p2);
    assert_eq!(end["source_kind"], "replay");
    assert_eq!(end["streaming"], false);
    assert_eq!(end["native_data_ready"], false);
    assert_eq!(end["counters"]["accepted"], "3");
    assert!(receiver.wait().unwrap().success());
    std::fs::remove_dir_all(root).unwrap();
}
#[test]
fn stop_file_finalizes_recording_without_waiting_for_session_deadline() {
    use std::os::unix::fs::PermissionsExt;
    let bin = env!("CARGO_BIN_EXE_mocap-service");
    let root = std::env::temp_dir().join(format!("mocap-stop-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir(&root).unwrap();
    let token = root.join("token");
    std::fs::write(&token, "long-private-stop-file-test-token").unwrap();
    std::fs::set_permissions(&token, std::fs::Permissions::from_mode(0o600)).unwrap();
    let stop = root.join("stop");
    let recording = root.join("recording");
    let p = port();
    let mut receiver = Command::new(bin)
        .args([
            "receive",
            "--listen",
            &format!("127.0.0.1:{p}"),
            "--source-id",
            "fixture",
            "--device-id",
            "test",
            "--token-file",
            token.to_str().unwrap(),
            "--record-dir",
            recording.to_str().unwrap(),
            "--stop-file",
            stop.to_str().unwrap(),
            "--seconds",
            "30",
        ])
        .stdout(Stdio::null())
        .spawn()
        .unwrap();
    let mut ready = false;
    for _ in 0..100 {
        if TcpStream::connect(("127.0.0.1", p)).is_ok() {
            ready = true;
            break;
        }
        if receiver.try_wait().unwrap().is_some() {
            break;
        }
        std::thread::sleep(Duration::from_millis(10))
    }
    assert!(ready, "receiver did not start with --stop-file");
    std::fs::write(stop, "").unwrap();
    let mut status = None;
    for _ in 0..100 {
        status = receiver.try_wait().unwrap();
        if status.is_some() {
            break;
        }
        std::thread::sleep(Duration::from_millis(10))
    }
    if status.is_none() {
        receiver.kill().unwrap();
    }
    assert!(status.is_some_and(|s| s.success()));
    let summary: serde_json::Value =
        serde_json::from_slice(&std::fs::read(recording.join("summary.json")).unwrap()).unwrap();
    assert_eq!(summary["complete"], true);
    std::fs::remove_dir_all(root).unwrap();
}

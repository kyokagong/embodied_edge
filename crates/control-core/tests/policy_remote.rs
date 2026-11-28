use control_core::{
    blinkmorph::{ControlBackend, ControlCommand},
    policy_remote::RemotePolicyBackend,
};
use std::{
    path::PathBuf,
    time::{Duration, Instant},
};
#[test]
fn offline_is_fail_closed_and_does_not_require_models() {
    let mut backend =
        RemotePolicyBackend::connect(PathBuf::from("/tmp/missing-policy-runner-test.sock"))
            .unwrap();
    let s = backend.snapshot();
    assert!(!s.connected && !s.execution_available);
    assert!(s.latest_inference.is_none());
    assert_eq!(s.metrics["inference_service"]["connected"], false);
    assert!(backend.command(0, ControlCommand::Start).is_err());
}
#[test]
fn stale_browser_command_is_rejected_before_connecting() {
    let mut backend =
        RemotePolicyBackend::connect(PathBuf::from("/tmp/missing-policy-runner-test.sock"))
            .unwrap();
    assert_eq!(
        backend
            .command_received(
                0,
                ControlCommand::Start,
                Instant::now() - Duration::from_millis(201)
            )
            .unwrap_err(),
        "command_expired"
    );
}

use edge_core::policy_rpc::{
    read_frame, write_frame, Request, RequestKind, Response, ServiceInfo, VERSION,
};
use serde_json::{json, Value};
use std::{
    io::Write,
    os::unix::{fs::PermissionsExt, net::UnixListener},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex,
    },
    thread,
};
#[derive(Clone)]
struct FixtureState {
    instance: String,
    fault: Option<&'static str>,
    loaded: bool,
}
struct Peer {
    path: PathBuf,
    state: Arc<Mutex<FixtureState>>,
    commands: mpsc::Receiver<Request>,
    stop: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}
fn policy_snapshot() -> Value {
    json!({"connected":true,"runtime_read_only":true,"runtime_diagnostics":{"blockers":["sample_time_unverified"]},"phase":"disarmed","generation":7,"model_id":"model6000","config_id":"config6000","config_digest":"digest","mode":"motion","selected_clip":null,"clips":["clip"],"source_kind":"hardware","reason":"runtime_read_only","published":0,"inference_ms":99.0,"latest_inference":{"inference_ms":1.25,"input_shapes":{"obs_history":[1,930]},"raw_action_29":[0.1],"inputs":{"obs_history":[123]},"previous_action":[123]},"log_status":{},"runtime_session":"session","standing":{"available":true}})
}
impl Peer {
    fn new() -> Self {
        let parent = std::env::temp_dir().join(format!(
            "control-policy-test-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        std::fs::create_dir(&parent).unwrap();
        std::fs::set_permissions(&parent, std::fs::Permissions::from_mode(0o700)).unwrap();
        let path = parent.join("policy.sock");
        let listener = UnixListener::bind(&path).unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        listener.set_nonblocking(true).unwrap();
        let state = Arc::new(Mutex::new(FixtureState {
            instance: "instance1".into(),
            fault: None,
            loaded: true,
        }));
        let shared = state.clone();
        let stop = Arc::new(AtomicBool::new(false));
        let end = stop.clone();
        let (tx, commands) = mpsc::channel();
        let worker = thread::spawn(move || {
            while !end.load(Ordering::Relaxed) {
                let (mut stream, _) = match listener.accept() {
                    Ok(s) => s,
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(2));
                        continue;
                    }
                    Err(_) => break,
                };
                stream
                    .set_read_timeout(Some(Duration::from_millis(250)))
                    .unwrap();
                stream
                    .set_write_timeout(Some(Duration::from_millis(250)))
                    .unwrap();
                let request: Request = match read_frame(&mut stream) {
                    Ok(r) => r,
                    Err(_) => continue,
                };
                let config = shared.lock().unwrap().clone();
                if let RequestKind::Command { .. } = &request.kind {
                    tx.send(request.clone()).unwrap();
                }
                match config.fault {
                    Some("drop") => continue,
                    Some("oversized") => {
                        let _ = stream.write_all(&131073u32.to_be_bytes());
                        continue;
                    }
                    Some("invalid_json") => {
                        let _ = stream.write_all(&[0, 0, 0, 1, b'{']);
                        continue;
                    }
                    Some("delayed") => {
                        thread::sleep(Duration::from_millis(250));
                    }
                    _ => {}
                }
                let response = Response {
                    version: VERSION,
                    request_id: if config.fault == Some("wrong_id") {
                        "wrong".into()
                    } else {
                        request.request_id
                    },
                    service: ServiceInfo {
                        instance_id: config.instance,
                        pid: 123,
                        engine: "onnx".into(),
                        model_contract: "blinkmorph-v1".into(),
                        model_loaded: config.loaded,
                        warmup_completed: config.loaded,
                        model_id: Some("model6000".into()),
                    },
                    snapshot: Some({
                        let mut snapshot = policy_snapshot();
                        if config.fault == Some("no_inference") {
                            snapshot["latest_inference"] = Value::Null;
                        }
                        snapshot
                    }),
                    error: (config.fault == Some("error")).then(|| "fixture_rejected".into()),
                };
                let _ = write_frame(&mut stream, &response);
            }
        });
        Self {
            path,
            state,
            commands,
            stop,
            worker: Some(worker),
        }
    }
    fn backend(&self) -> RemotePolicyBackend {
        RemotePolicyBackend::connect(self.path.clone()).unwrap()
    }
}
impl Drop for Peer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() {
            worker.join().unwrap();
        }
        let _ = std::fs::remove_dir_all(self.path.parent().unwrap());
    }
}
fn ready(backend: &mut RemotePolicyBackend) -> control_core::blinkmorph::BackendSnapshot {
    for _ in 0..200 {
        let s = backend.snapshot();
        if s.metrics["inference_service"]["connected"] == true {
            return s;
        }
        thread::sleep(Duration::from_millis(5));
    }
    panic!("policy fixture did not become ready")
}
#[test]
fn snapshots_report_real_service_identity_keep_readonly_and_remove_private_inputs() {
    let peer = Peer::new();
    let mut backend = peer.backend();
    let s = ready(&mut backend);
    assert!(s.connected && s.runtime_read_only && !s.execution_available);
    assert_eq!(s.metrics["inference_service"]["instance_id"], "instance1");
    assert_eq!(s.metrics["inference_service"]["pid"], 123);
    assert_eq!(
        s.metrics["inference_service"]["model_contract"],
        "blinkmorph-v1"
    );
    assert_eq!(s.metrics["inference_ms"], 1.25);
    assert_eq!(
        s.latest_inference.as_ref().unwrap()["input_shapes"]["obs_history"],
        json!([1, 930])
    );
    assert!(s.latest_inference.as_ref().unwrap().get("inputs").is_none());
    assert!(s
        .latest_inference
        .as_ref()
        .unwrap()
        .get("previous_action")
        .is_none());
    assert!(s.blockers.contains(&"sample_time_unverified".into()));
}
#[test]
fn commands_preserve_original_age_generation_and_instance_without_replay() {
    let peer = Peer::new();
    let mut backend = peer.backend();
    ready(&mut backend);
    let received = Instant::now() - Duration::from_millis(35);
    backend
        .command_received(
            7,
            ControlCommand::OperatorInput {
                held: true,
                sequence: 10,
            },
            received,
        )
        .unwrap();
    let request = peer.commands.recv_timeout(Duration::from_secs(1)).unwrap();
    assert_eq!(
        request.expected_service_instance.as_deref(),
        Some("instance1")
    );
    if let RequestKind::Command {
        generation,
        received_at_ns,
        command,
    } = request.kind
    {
        assert_eq!(generation, 7);
        assert!(request.issued_at_ns - received_at_ns >= 35_000_000);
        assert_eq!(request.expires_at_ns - received_at_ns, 200_000_000);
        assert_eq!(
            command,
            json!({"kind":"operator_input","parameters":{"held":true}})
        );
    } else {
        panic!("missing command")
    }
    assert!(peer
        .commands
        .recv_timeout(Duration::from_millis(150))
        .is_err());
    assert_eq!(
        backend.command(6, ControlCommand::Start).unwrap_err(),
        "generation_conflict"
    );
    assert_eq!(
        backend
            .command(
                7,
                ControlCommand::Prepare {
                    model_id: "wrong".into(),
                    mode: control_core::blinkmorph::Mode::Motion,
                    config_id: "config6000".into()
                }
            )
            .unwrap_err(),
        "model_or_configuration_mismatch"
    );
}
#[test]
fn policy_disconnect_expires_display_authority_and_live_inference() {
    let peer = Peer::new();
    let mut backend = peer.backend();
    ready(&mut backend);
    peer.state.lock().unwrap().fault = Some("drop");
    thread::sleep(Duration::from_millis(1150));
    let s = backend.snapshot();
    assert!(!s.connected && !s.execution_available && !s.source.connected);
    assert!(s.latest_inference.is_none());
    assert_eq!(s.metrics["inference_service"]["connected"], false);
    assert_eq!(s.metrics["inference_ms"], 0);
    assert!(!s.models[0].available && !s.verified_configs[0].valid);
    assert_eq!(s.standing["available"], false);
}
#[test]
fn restart_cannot_receive_old_instance_command_or_replay_it() {
    let peer = Peer::new();
    let mut backend = peer.backend();
    ready(&mut backend);
    peer.state.lock().unwrap().instance = "instance2".into();
    assert_eq!(
        backend.command(7, ControlCommand::Start).unwrap_err(),
        "policy_service_instance_changed"
    );
    let request = peer.commands.recv_timeout(Duration::from_secs(1)).unwrap();
    assert_eq!(
        request.expected_service_instance.as_deref(),
        Some("instance1")
    );
    assert!(peer
        .commands
        .recv_timeout(Duration::from_millis(250))
        .is_err());
    assert_eq!(
        ready(&mut backend).metrics["inference_service"]["instance_id"],
        "instance2"
    );
}
#[test]
fn malformed_and_unmatched_snapshot_responses_do_not_create_readiness() {
    for fault in ["oversized", "invalid_json", "wrong_id", "error", "delayed"] {
        let peer = Peer::new();
        peer.state.lock().unwrap().fault = Some(fault);
        let mut backend = peer.backend();
        thread::sleep(Duration::from_millis(260));
        let s = backend.snapshot();
        assert!(!s.connected && !s.execution_available, "{fault}");
        assert!(s.latest_inference.is_none(), "{fault}");
    }
}
#[test]
fn failed_command_is_sent_once_and_never_replayed_by_snapshot_polling() {
    let peer = Peer::new();
    let mut backend = peer.backend();
    ready(&mut backend);
    peer.state.lock().unwrap().fault = Some("drop");
    assert!(backend.command(7, ControlCommand::Start).is_err());
    peer.commands.recv_timeout(Duration::from_secs(1)).unwrap();
    assert!(peer
        .commands
        .recv_timeout(Duration::from_millis(250))
        .is_err());
    assert!(!backend.snapshot().execution_available);
}
#[test]
fn unloaded_model_does_not_grant_availability() {
    let peer = Peer::new();
    peer.state.lock().unwrap().loaded = false;
    let mut backend = peer.backend();
    let s = ready(&mut backend);
    assert!(!s.execution_available && !s.models[0].available && !s.verified_configs[0].valid);
    assert_eq!(s.metrics["inference_service"]["model_loaded"], false);
    assert!(s.latest_inference.is_none());
}
#[test]
fn nonprivate_socket_is_never_trusted() {
    let peer = Peer::new();
    std::fs::set_permissions(&peer.path, std::fs::Permissions::from_mode(0o666)).unwrap();
    let mut backend = peer.backend();
    thread::sleep(Duration::from_millis(150));
    assert!(!backend.snapshot().connected);
}
#[test]
fn future_browser_receipt_time_is_rejected() {
    let mut backend =
        RemotePolicyBackend::connect(PathBuf::from("/tmp/missing-policy-runner-test.sock"))
            .unwrap();
    assert_eq!(
        backend
            .command_received(
                0,
                ControlCommand::Start,
                Instant::now() + Duration::from_secs(1)
            )
            .unwrap_err(),
        "command_received_in_future"
    );
}
#[test]
fn expired_command_is_not_delivered_to_an_online_service() {
    let peer = Peer::new();
    let mut backend = peer.backend();
    ready(&mut backend);
    assert_eq!(
        backend
            .command_received(
                7,
                ControlCommand::Start,
                Instant::now() - Duration::from_millis(201)
            )
            .unwrap_err(),
        "command_expired"
    );
    assert!(peer
        .commands
        .recv_timeout(Duration::from_millis(150))
        .is_err());
}
#[test]
fn binary_starts_offline_with_no_model_configuration_or_ort_environment() {
    use std::{
        io::Read,
        net::{TcpListener, TcpStream},
        process::{Command, Stdio},
    };
    struct Child(std::process::Child);
    impl Drop for Child {
        fn drop(&mut self) {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    drop(listener);
    let _child = Child(
        Command::new(env!("CARGO_BIN_EXE_control-core"))
            .args([
                "--policy-socket",
                "/tmp/missing-control-core-binary-test.sock",
                "--listen",
                &address.to_string(),
            ])
            .env_remove("ORT_DYLIB_PATH")
            .env_remove("BLINKMORPH_PACKAGE")
            .env_remove("BLINKMORPH_6000_PACKAGE")
            .current_dir("/tmp")
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    );
    let mut stream = (0..100)
        .find_map(
            |_| match TcpStream::connect_timeout(&address, Duration::from_millis(30)) {
                Ok(stream) => Some(stream),
                Err(_) => {
                    thread::sleep(Duration::from_millis(10));
                    None
                }
            },
        )
        .expect("offline control-core did not start");
    stream
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    write!(
        stream,
        "GET /blinkmorph HTTP/1.1\r\nHost: {address}\r\nConnection: close\r\n\r\n"
    )
    .unwrap();
    let mut response = String::new();
    stream.read_to_string(&mut response).unwrap();
    assert!(response.starts_with("HTTP/1.1 200 "));
    assert!(response.contains("/v1/blinkmorph") || response.contains("blinkmorph/control.js"));
}
#[test]
fn service_metric_without_an_inference_record_does_not_claim_runtime() {
    let peer = Peer::new();
    peer.state.lock().unwrap().fault = Some("no_inference");
    let mut backend = peer.backend();
    let s = ready(&mut backend);
    assert!(s.latest_inference.is_none());
    assert_eq!(s.metrics["inference_ms"], 0.0);
}
#[test]
fn symlink_ancestor_cannot_redirect_the_policy_peer() {
    let peer = Peer::new();
    let alias = std::env::temp_dir().join(format!("policy-alias-{}", rand::random::<u64>()));
    std::os::unix::fs::symlink(std::env::temp_dir(), &alias).unwrap();
    let redirected = alias
        .join(peer.path.parent().unwrap().file_name().unwrap())
        .join("policy.sock");
    let mut backend = RemotePolicyBackend::connect(redirected).unwrap();
    thread::sleep(Duration::from_millis(150));
    let connected = backend.snapshot().metrics["inference_service"]["connected"].clone();
    std::fs::remove_file(alias).unwrap();
    assert_eq!(connected, false);
}
#[test]
fn nonsticky_shared_ancestor_cannot_host_policy_socket() {
    let mut peer = Peer::new();
    let wrapper = std::env::temp_dir().join(format!("policy-shared-{}", rand::random::<u64>()));
    std::fs::create_dir(&wrapper).unwrap();
    std::fs::set_permissions(&wrapper, std::fs::Permissions::from_mode(0o777)).unwrap();
    let private = wrapper.join("private");
    std::fs::rename(peer.path.parent().unwrap(), &private).unwrap();
    peer.path = private.join("policy.sock");
    let mut backend = peer.backend();
    thread::sleep(Duration::from_millis(150));
    let connected = backend.snapshot().metrics["inference_service"]["connected"].clone();
    drop(backend);
    drop(peer);
    std::fs::remove_dir(wrapper).unwrap();
    assert_eq!(connected, false);
}

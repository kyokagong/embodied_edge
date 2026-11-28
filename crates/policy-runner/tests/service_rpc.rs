#![cfg(feature = "supermimic")]
use edge_core::policy_rpc::{
    clock_ns, read_frame, write_frame, Request, RequestKind, Response, ServiceInfo, VERSION,
};
use policy_runner::service_rpc::{Handler, RpcServer, RunnerConfig};
use serde_json::{json, Value};
use std::{
    os::unix::{fs::PermissionsExt, net::UnixStream},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant},
};
struct Fixture {
    ages: Mutex<Vec<Duration>>,
}
impl Handler for Fixture {
    fn snapshot(&self) -> Result<Value, String> {
        Ok(json!({"phase":"disarmed","generation":1}))
    }
    fn command(&self, generation: u64, command: Value, received: Instant) -> Result<Value, String> {
        self.ages.lock().unwrap().push(received.elapsed());
        Ok(json!({"generation":generation,"command":command}))
    }
}
fn info() -> ServiceInfo {
    ServiceInfo {
        instance_id: "fixture-a".into(),
        pid: std::process::id(),
        engine: "onnx".into(),
        model_contract: "blinkmorph-v1".into(),
        model_loaded: false,
        warmup_completed: false,
        model_id: None,
    }
}
fn request(kind: RequestKind) -> Request {
    let now = clock_ns().unwrap();
    Request {
        version: VERSION,
        request_id: "test".into(),
        issued_at_ns: now,
        expires_at_ns: now + 200_000_000,
        expected_service_instance: Some("fixture-a".into()),
        kind,
    }
}
fn exchange(socket: &std::path::Path, r: &Request) -> Response {
    let mut c = UnixStream::connect(socket).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    write_frame(&mut c, r).unwrap();
    read_frame(&mut c).unwrap()
}
#[test]
fn private_server_fences_instances_preserves_source_age_and_serves_one_frame() {
    let dir = std::env::temp_dir().join(format!(
        "policy-rpc-{}-{}",
        std::process::id(),
        clock_ns().unwrap()
    ));
    let path = dir.join("worker.sock");
    let server = RpcServer::bind(&path).unwrap();
    assert_eq!(
        std::fs::metadata(&dir).unwrap().permissions().mode() & 0o777,
        0o700
    );
    assert_eq!(
        std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
        0o600
    );
    assert!(RpcServer::bind(&path).is_err());
    let fixture = Arc::new(Fixture {
        ages: Mutex::new(vec![]),
    });
    let stop = Arc::new(AtomicBool::new(false));
    let handler = fixture.clone();
    let shutdown = stop.clone();
    let thread = std::thread::spawn(move || server.serve(handler, info(), &shutdown));
    let r = request(RequestKind::Snapshot);
    assert_eq!(exchange(&path, &r).snapshot.unwrap()["phase"], "disarmed");
    let received = clock_ns().unwrap() - 80_000_000;
    let r = request(RequestKind::Command {
        generation: 7,
        received_at_ns: received,
        command: json!({"kind":"start"}),
    });
    assert_eq!(exchange(&path, &r).snapshot.unwrap()["generation"], 7);
    assert!(fixture.ages.lock().unwrap()[0] >= Duration::from_millis(80));
    let mut wrong = r.clone();
    wrong.expected_service_instance = Some("old-process".into());
    assert!(exchange(&path, &wrong).error.is_some());
    assert_eq!(fixture.ages.lock().unwrap().len(), 1);
    let mut future = request(RequestKind::Snapshot);
    future.issued_at_ns += 1_000_000_000;
    future.expires_at_ns += 1_000_000_000;
    assert!(exchange(&path, &future).error.is_some());
    let mut stale = request(RequestKind::Command {
        generation: 1,
        received_at_ns: clock_ns().unwrap() - 201_000_000,
        command: json!({"kind":"start"}),
    });
    assert!(exchange(&path, &stale).error.is_some());
    stale.kind = RequestKind::Snapshot;
    let mut c = UnixStream::connect(&path).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    write_frame(&mut c, &stale).unwrap();
    let _: Response = read_frame(&mut c).unwrap();
    assert!(read_frame::<Response>(&mut c).is_err());
    stop.store(true, Ordering::Release);
    thread.join().unwrap().unwrap();
    assert!(!path.exists());
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn refuses_public_parent_and_non_socket_paths() {
    let dir = std::env::temp_dir().join(format!(
        "policy-public-{}-{}",
        std::process::id(),
        clock_ns().unwrap()
    ));
    std::fs::create_dir(&dir).unwrap();
    std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o755)).unwrap();
    assert!(RpcServer::bind(&dir.join("worker.sock")).is_err());
    std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700)).unwrap();
    std::fs::write(dir.join("worker.sock"), b"do not delete").unwrap();
    assert!(RpcServer::bind(&dir.join("worker.sock")).is_err());
    assert_eq!(
        std::fs::read(dir.join("worker.sock")).unwrap(),
        b"do not delete"
    );
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn rejects_unsupported_engine_and_contract_before_loading_model() {
    let config = json!({"schema":"embodied.policy.runner/v1","engine":"onnx","model_contract":"unknown","policy":{"package":"/nonexistent","runtime":"127.0.0.1:9000","key_file":"/nonexistent","principal":"policy","hardware_profile":"q1","environment":"mock"}});
    let c: RunnerConfig = serde_json::from_value(config.clone()).unwrap();
    assert!(c
        .validate()
        .unwrap_err()
        .contains("unsupported_policy_model_contract"));
    let mut config = config;
    config["model_contract"] = "blinkmorph-v1".into();
    config["engine"] = "python".into();
    let c: RunnerConfig = serde_json::from_value(config).unwrap();
    assert!(c
        .validate()
        .unwrap_err()
        .contains("unsupported_policy_engine"));
}
#[test]
fn frame_deadline_is_not_extended_by_slow_partial_reads() {
    use std::io::Write;
    let dir = std::env::temp_dir().join(format!(
        "policy-slow-{}-{}",
        std::process::id(),
        clock_ns().unwrap()
    ));
    let path = dir.join("worker.sock");
    let server = RpcServer::bind(&path).unwrap();
    let stop = Arc::new(AtomicBool::new(false));
    let shutdown = stop.clone();
    let thread = std::thread::spawn(move || {
        server.serve(
            Arc::new(Fixture {
                ages: Mutex::new(vec![]),
            }),
            info(),
            &shutdown,
        )
    });
    let mut c = UnixStream::connect(&path).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let mut writer = c.try_clone().unwrap();
    let slow = std::thread::spawn(move || {
        for byte in [0, 0, 0, 2, b'{', b'}'] {
            if writer.write_all(&[byte]).is_err() {
                break;
            }
            std::thread::sleep(Duration::from_millis(80));
        }
    });
    let start = Instant::now();
    assert!(read_frame::<Response>(&mut c).is_err());
    assert!(
        start.elapsed() < Duration::from_millis(350),
        "slow bytes extended bounded frame deadline: {:?}",
        start.elapsed()
    );
    slow.join().unwrap();
    stop.store(true, Ordering::Release);
    thread.join().unwrap().unwrap();
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn deleting_owner_lock_cannot_replace_a_live_service_socket() {
    let dir = std::env::temp_dir().join(format!(
        "policy-lock-{}-{}",
        std::process::id(),
        clock_ns().unwrap()
    ));
    let path = dir.join("worker.sock");
    let first = RpcServer::bind(&path).unwrap();
    std::fs::remove_file(dir.join("worker.sock.lock")).unwrap();
    assert!(
        RpcServer::bind(&path).is_err(),
        "deleted lock allowed live worker takeover"
    );
    assert!(UnixStream::connect(&path).is_ok());
    drop(first);
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn refuses_symlinked_ancestors_and_hardlinked_owner_lock() {
    use std::os::unix::fs::symlink;
    let dir = std::env::temp_dir().join(format!(
        "policy-link-{}-{}",
        std::process::id(),
        clock_ns().unwrap()
    ));
    std::fs::create_dir(&dir).unwrap();
    std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700)).unwrap();
    std::fs::create_dir(dir.join("real")).unwrap();
    std::fs::set_permissions(dir.join("real"), std::fs::Permissions::from_mode(0o700)).unwrap();
    symlink(dir.join("real"), dir.join("alias")).unwrap();
    assert!(RpcServer::bind(&dir.join("alias/sub/worker.sock")).is_err());
    std::fs::write(dir.join("original"), b"").unwrap();
    std::fs::set_permissions(dir.join("original"), std::fs::Permissions::from_mode(0o600)).unwrap();
    std::fs::hard_link(dir.join("original"), dir.join("worker.sock.lock")).unwrap();
    assert!(RpcServer::bind(&dir.join("worker.sock")).is_err());
    std::fs::remove_dir_all(dir).unwrap();
}
#[test]
fn runner_config_is_bounded_regular_owned_and_not_a_symlink() {
    use policy_runner::service_rpc::read_config;
    use std::os::unix::fs::symlink;
    let dir = std::env::temp_dir().join(format!(
        "policy-config-{}-{}",
        std::process::id(),
        clock_ns().unwrap()
    ));
    std::fs::create_dir(&dir).unwrap();
    let path = dir.join("config.json");
    let valid = json!({"schema":"embodied.policy.runner/v1","engine":"onnx","model_contract":"blinkmorph-v1","policy":{"package":"/nonexistent","runtime":"127.0.0.1:9000","key_file":"/nonexistent","principal":"policy","hardware_profile":"q1","environment":"mock"}});
    std::fs::write(&path, serde_json::to_vec(&valid).unwrap()).unwrap();
    std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
    assert!(read_config(&path).is_ok());
    let encoded = serde_json::to_string(&valid).unwrap();
    std::fs::write(&path, format!("{{\"engine\":\"onnx\",{}", &encoded[1..])).unwrap();
    assert!(read_config(&path).unwrap_err().contains("duplicate field"));
    std::fs::write(&path, &encoded).unwrap();
    symlink(&path, dir.join("link.json")).unwrap();
    assert!(read_config(&dir.join("link.json")).is_err());
    std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o666)).unwrap();
    assert!(read_config(&path).is_err());
    std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
    std::fs::write(&path, vec![b' '; 65_537]).unwrap();
    assert!(read_config(&path).is_err());
    let fifo = std::ffi::CString::new(dir.join("pipe").as_os_str().as_encoded_bytes()).unwrap();
    assert_eq!(unsafe { libc::mkfifo(fifo.as_ptr(), 0o600) }, 0);
    assert!(read_config(&dir.join("pipe")).is_err());
    std::fs::remove_dir_all(dir).unwrap();
}

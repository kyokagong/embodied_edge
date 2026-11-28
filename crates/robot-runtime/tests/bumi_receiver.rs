#![cfg(feature = "execution-v3")]
//! Synthetic callback pipe only; no DDS library or robot connection.
use robot_runtime::adapters::bumi::{run, snapshot};
use serde_json::json;
use std::{
    fs,
    sync::atomic::{AtomicBool, Ordering},
    thread,
    time::{Duration, Instant},
};
#[test]
fn rejected_old_callback_does_not_refresh_feedback_and_next_fresh_callback_recovers() {
    use std::os::unix::fs::PermissionsExt;
    let dir = std::env::temp_dir().join(format!(
        "bumi-callback-recovery-{}-{}",
        std::process::id(),
        edge_core::policy_rpc::clock_ns().unwrap()
    ));
    fs::create_dir(&dir).unwrap();
    fs::set_permissions(&dir, fs::Permissions::from_mode(0o700)).unwrap();
    let script = dir.join("synthetic.py");
    fs::write(&script,r#"import json,time
frame=dict(sequence=1,received_at_ns=time.monotonic_ns()-500000000,motors=[dict(motor_id=i,pos=0.,vel=0.,tau=0.,temperature=25,error=0) for i in range(21)],ori_xyzw=[0.,0.,0.,1.],angular_vel=[0.,0.,0.],linear_acc=[0.,0.,0.],workmode=0,battery={},mode_attempts_blocked=1,dds_writes_blocked=0)
print(json.dumps(frame),flush=True)
time.sleep(.3)
while True:
 frame['sequence']+=1
 frame['received_at_ns']=time.monotonic_ns()
 print(json.dumps(frame),flush=True)
 time.sleep(.02)
"#).unwrap();
    // A harmless existing library is preloaded in place of the device barrier;
    // this fixture never imports vendor code or opens a network socket.
    let preload = [
        "/lib/x86_64-linux-gnu/libc.so.6",
        "/lib/aarch64-linux-gnu/libc.so.6",
    ]
    .into_iter()
    .find(|p| std::path::Path::new(p).exists())
    .unwrap();
    let config = dir.join("runtime.json");
    let socket = dir.join("runtime.sock");
    fs::write(&config,serde_json::to_vec(&json!({"schema":"embodied.bumi.runtime/v1","python":"/usr/bin/python3","bridge":script,"sdk_module_dir":dir,"sdk_library_dir":dir,"dds_config":config,"send_barrier":preload,"log_dir":dir.join("logs")})).unwrap()).unwrap();
    let stop = Box::leak(Box::new(AtomicBool::new(false)));
    let thread_stop: &'static AtomicBool = stop;
    let worker_config = config.clone();
    let worker_socket = socket.clone();
    let worker = thread::spawn(move || run(&worker_config, &worker_socket, thread_stop));
    let mut rejected = false;
    let mut recovered = false;
    let deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < deadline {
        if let Ok(s) = snapshot(&socket) {
            if s.error.as_deref() == Some("bumi_feedback_missing_future_or_stale") {
                rejected = true;
                assert!(s.feedback.is_none());
            }
            if rejected
                && s.fresh_feedback(edge_core::policy_rpc::clock_ns().unwrap())
                    .is_ok()
            {
                recovered = true;
                break;
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    stop.store(true, Ordering::Release);
    assert!(worker.join().unwrap().is_ok());
    fs::remove_dir_all(dir).unwrap();
    assert!(rejected);
    assert!(recovered);
}

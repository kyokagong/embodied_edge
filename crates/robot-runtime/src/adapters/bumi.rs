//! Bumi writable SDK runtime server.
//! Bridges LowController feedback and bounded 21-joint PD commands over a private Unix socket.
use edge_core::{
    bumi::{clamp_native_target, Feedback, Snapshot, NATIVE_TO_HARDWARE, SCHEMA},
    policy_rpc::{clock_ns, read_frame, write_frame},
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    fs::{self, OpenOptions},
    io::{BufRead, BufReader, Read, Write},
    os::unix::{
        fs::{FileTypeExt, MetadataExt, OpenOptionsExt, PermissionsExt},
        net::{UnixListener, UnixStream},
        process::CommandExt,
    },
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::Duration,
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub schema: String,
    pub python: PathBuf,
    pub bridge: PathBuf,
    pub sdk_module_dir: PathBuf,
    pub sdk_library_dir: PathBuf,
    pub dds_config: PathBuf,
    #[serde(default)]
    pub send_barrier: Option<PathBuf>,
    pub log_dir: PathBuf,
}

fn private_parent(path: &Path) -> Result<(), String> {
    let parent = path.parent().ok_or("bumi_socket_parent_required")?;
    for part in parent.ancestors() {
        if fs::symlink_metadata(part)
            .map_err(|e| e.to_string())?
            .file_type()
            .is_symlink()
        {
            return Err("bumi_symlink_socket_parent".into());
        }
    }
    let m = fs::metadata(parent).map_err(|e| e.to_string())?;
    if m.uid() != unsafe { libc::geteuid() } || m.mode() & 0o777 != 0o700 {
        return Err("bumi_socket_parent_requires_owned_0700".into());
    }
    Ok(())
}

pub fn snapshot(socket: &Path) -> Result<Snapshot, String> {
    let mut s = UnixStream::connect(socket).map_err(|e| format!("bumi_runtime_connect: {e}"))?;
    s.set_read_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    write_frame(&mut s, &json!({"kind":"snapshot"}))?;
    read_frame(&mut s)
}

struct Child(std::process::Child);
impl Drop for Child {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct SocketFile {
    path: PathBuf,
    identity: (u64, u64),
}
impl Drop for SocketFile {
    fn drop(&mut self) {
        if fs::symlink_metadata(&self.path).is_ok_and(|m| (m.dev(), m.ino()) == self.identity) {
            let _ = fs::remove_file(&self.path);
        }
    }
}

fn parse_vec21(v: &Value) -> Result<[f32; 21], String> {
    let arr = v.as_array().ok_or("bumi_cmd_array_expected")?;
    if arr.len() != 21 {
        return Err("bumi_cmd_len_must_be_21".into());
    }
    let mut out = [0.0f32; 21];
    for (i, item) in arr.iter().enumerate() {
        let f = item.as_f64().ok_or("bumi_cmd_non_numeric")? as f32;
        if !f.is_finite() {
            return Err("bumi_cmd_nonfinite".into());
        }
        out[i] = f;
    }
    Ok(out)
}

pub fn run(config_path: &Path, socket: &Path, shutdown: &'static AtomicBool) -> Result<(), String> {
    let bytes = fs::read(config_path).map_err(|e| e.to_string())?;
    if bytes.len() > 65536 {
        return Err("bumi_config_too_large".into());
    }
    let c: Config = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    if c.schema != "embodied.bumi.runtime/v1"
        || [
            &c.python,
            &c.bridge,
            &c.sdk_module_dir,
            &c.sdk_library_dir,
            &c.dds_config,
            &c.log_dir,
        ]
        .iter()
        .any(|p| !p.is_absolute())
    {
        return Err("bumi_invalid_runtime_config".into());
    }
    private_parent(socket)?;
    let owner = OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .mode(0o600)
        .custom_flags(libc::O_NOFOLLOW)
        .open(socket.with_extension("owner.lock"))
        .map_err(|e| e.to_string())?;
    owner.try_lock().map_err(|_| "bumi_runtime_already_owned")?;
    if let Ok(m) = fs::symlink_metadata(socket) {
        if !m.file_type().is_socket()
            || m.uid() != unsafe { libc::geteuid() }
            || UnixStream::connect(socket).is_ok()
        {
            return Err("bumi_runtime_socket_in_use".into());
        }
        fs::remove_file(socket).map_err(|e| e.to_string())?;
    }
    let listener = UnixListener::bind(socket).map_err(|e| e.to_string())?;
    fs::set_permissions(socket, fs::Permissions::from_mode(0o600)).map_err(|e| e.to_string())?;
    let m = fs::metadata(socket).map_err(|e| e.to_string())?;
    let _socket_file = SocketFile {
        path: socket.into(),
        identity: (m.dev(), m.ino()),
    };
    listener.set_nonblocking(true).map_err(|e| e.to_string())?;
    let session = format!("bumi-{}-{}", std::process::id(), clock_ns()?);
    fs::create_dir_all(&c.log_dir).map_err(|e| e.to_string())?;
    let journal = Arc::new(Mutex::new(
        OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(c.log_dir.join(format!("{session}.jsonl")))
            .map_err(|e| e.to_string())?,
    ));
    let _ = writeln!(
        journal.lock().unwrap(),
        "{}",
        json!({"event":"runtime_started","runtime_session":session,"runtime_read_only":false,"execution_available":true,"published":0})
    );
    let latest = Arc::new(Mutex::new(Snapshot {
        schema: SCHEMA.into(),
        robot_id: "bumi".into(),
        runtime_session: session,
        runtime_read_only: false,
        execution_available: true,
        published: 0,
        feedback: None,
        error: Some("bumi_waiting_for_feedback".into()),
    }));
    let mut command = Command::new(&c.python);
    command
        .arg("-u")
        .arg(&c.bridge)
        .env("PYTHONPATH", &c.sdk_module_dir)
        .env("LD_LIBRARY_PATH", &c.sdk_library_dir)
        .env_remove("LD_PRELOAD")
        .env(
            "CYCLONEDDS_URI",
            format!("file://{}", c.dds_config.display()),
        )
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit());
    let parent = std::process::id() as libc::pid_t;
    unsafe {
        command.pre_exec(move || {
            if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                return Err(std::io::Error::last_os_error());
            }
            if libc::getppid() != parent {
                return Err(std::io::Error::other("runtime_parent_exited"));
            }
            Ok(())
        });
    }
    let mut child = Child(command.spawn().map_err(|e| e.to_string())?);
    let mut bridge_stdin = child.0.stdin.take().ok_or("bumi_bridge_stdin_missing")?;
    let stdout = child.0.stdout.take().ok_or("bumi_bridge_stdout_missing")?;
    let worker_latest = latest.clone();
    let worker_journal = journal.clone();
    let reader = thread::spawn(move || {
        let mut input = BufReader::new(stdout);
        let mut logged_at = 0;
        let result = (|| -> Result<(), String> {
            loop {
                let mut line = String::new();
                let n = input
                    .by_ref()
                    .take(65537)
                    .read_line(&mut line)
                    .map_err(|e| e.to_string())?;
                if n == 0 {
                    return Err("bumi_bridge_exited".into());
                }
                if n > 65536 || !line.ends_with('\n') {
                    return Err("bumi_bridge_frame_too_large".into());
                }
                let feedback: Feedback = serde_json::from_str(&line)
                    .map_err(|e| format!("bumi_bridge_invalid_frame: {e}"))?;
                let now = clock_ns()?;
                if let Err(error) = feedback.validate(now) {
                    let mut s = worker_latest.lock().unwrap();
                    s.error = Some(error.clone());
                    if now.saturating_sub(logged_at) >= 100_000_000 {
                        let _ = writeln!(
                            worker_journal.lock().unwrap(),
                            "{}",
                            json!({"event":"feedback_rejected","error":error,"received_at_ns":feedback.received_at_ns,"checked_at_ns":now})
                        );
                        logged_at = now;
                    }
                    continue;
                }
                let mut s = worker_latest.lock().unwrap();
                if s.feedback.as_ref().is_some_and(|f| {
                    feedback.sequence <= f.sequence || feedback.received_at_ns <= f.received_at_ns
                }) {
                    return Err("bumi_feedback_sequence_regressed".into());
                }
                s.feedback = Some(feedback);
                s.error = None;
                if now.saturating_sub(logged_at) >= 100_000_000 {
                    let _ = writeln!(
                        worker_journal.lock().unwrap(),
                        "{}",
                        json!({"event":"sdk_feedback","snapshot":*s})
                    );
                    logged_at = now;
                }
            }
        })();
        if let Err(error) = result {
            worker_latest.lock().unwrap().error = Some(error.clone());
            let _ = writeln!(
                worker_journal.lock().unwrap(),
                "{}",
                json!({"event":"runtime_fault","error":error})
            );
        }
    });
    let mut cmd_logged_at = 0u64;
    while !shutdown.load(Ordering::Acquire) {
        if let Some(status) = child.0.try_wait().map_err(|e| e.to_string())? {
            latest.lock().unwrap().error = Some(format!("bumi_bridge_exit: {status}"));
        }
        match listener.accept() {
            Ok((mut stream, _)) => {
                let _ = stream.set_read_timeout(Some(Duration::from_millis(100)));
                let _ = stream.set_write_timeout(Some(Duration::from_millis(100)));
                if let Ok(request) = read_frame::<Value>(&mut stream) {
                    match request["kind"].as_str() {
                        Some("snapshot") => {
                            let mut s = latest.lock().unwrap().clone();
                            if s.error.is_none() {
                                if let Err(e) = s.fresh_feedback(clock_ns()?) {
                                    s.error = Some(e);
                                }
                            }
                            let _ = write_frame(&mut stream, &s);
                        }
                        Some("set_joint") => {
                            let res = (|| -> Result<Value, String> {
                                let pos_native = parse_vec21(&request["pos"])?;
                                let kp_native = parse_vec21(&request["kp"])?;
                                let kd_native = parse_vec21(&request["kd"])?;
                                if kp_native.iter().any(|&v| v < 0.0 || v > 200.0)
                                    || kd_native.iter().any(|&v| v < 0.0 || v > 20.0)
                                {
                                    return Err("bumi_pd_gains_out_of_range".into());
                                }
                                let meas_hw: Option<[f32; 21]> = {
                                    let s = latest.lock().unwrap();
                                    s.feedback.as_ref().map(|f| {
                                        std::array::from_fn(|hw| f.motors[hw].pos as f32)
                                    })
                                };
                                let mut pos_hw = [0.0f32; 21];
                                let mut kp_hw = [0.0f32; 21];
                                let mut kd_hw = [0.0f32; 21];
                                for (i, &hw) in NATIVE_TO_HARDWARE.iter().enumerate() {
                                    let q_meas = meas_hw.map(|m| m[hw]);
                                    pos_hw[hw] = clamp_native_target(i, pos_native[i], q_meas);
                                    kp_hw[hw] = kp_native[i];
                                    kd_hw[hw] = kd_native[i];
                                }
                                let line = serde_json::to_string(&json!({
                                    "kind": "set_joint",
                                    "pos": pos_hw,
                                    "kp": kp_hw,
                                    "kd": kd_hw,
                                }))
                                .map_err(|e| e.to_string())?;
                                writeln!(bridge_stdin, "{line}")
                                    .and_then(|_| bridge_stdin.flush())
                                    .map_err(|e| format!("bumi_bridge_write: {e}"))?;
                                let published = {
                                    let mut s = latest.lock().unwrap();
                                    s.published = s.published.saturating_add(1);
                                    s.published
                                };
                                let now = clock_ns().unwrap_or(0);
                                if now.saturating_sub(cmd_logged_at) >= 100_000_000 {
                                    let _ = writeln!(
                                        journal.lock().unwrap(),
                                        "{}",
                                        json!({"event":"sdk_publish","published":published,"pos_native":pos_native,"pos_hw":pos_hw,"kp_native":kp_native,"kd_native":kd_native})
                                    );
                                    cmd_logged_at = now;
                                }
                                Ok(json!({"ok":true,"published":published}))
                            })();
                            let reply = match res {
                                Ok(v) => v,
                                Err(e) => json!({"ok":false,"error":e}),
                            };
                            let _ = write_frame(&mut stream, &reply);
                        }
                        Some("stop") => {
                            let mode = request["mode"].as_str().unwrap_or("passive");
                            let kd_val = if mode == "damped" { 1.0 } else { 0.0 };
                            let line = serde_json::to_string(&json!({
                                "kind": "stop",
                                "mode": mode,
                            }))
                            .unwrap();
                            let reply = match writeln!(bridge_stdin, "{line}")
                                .and_then(|_| bridge_stdin.flush())
                            {
                                Ok(_) => {
                                    let _ = writeln!(
                                        journal.lock().unwrap(),
                                        "{}",
                                        json!({"event":"sdk_stop","mode":mode,"damping":kd_val,"axes":21})
                                    );
                                    json!({"ok":true,"mode":mode,"axes":21,"damping":kd_val})
                                }
                                Err(e) => json!({"ok":false,"error":format!("bumi_bridge_stop: {e}")}),
                            };
                            let _ = write_frame(&mut stream, &reply);
                        }
                        _ => {
                            let _ = write_frame(&mut stream, &json!({"error":"bumi_unknown_request"}));
                        }
                    }
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_micros(500))
            }
            Err(e) => return Err(e.to_string()),
        }
    }
    let _ = writeln!(bridge_stdin, "{{\"kind\":\"stop\",\"mode\":\"damped\"}}");
    let _ = bridge_stdin.flush();
    drop(bridge_stdin);
    drop(child);
    let _ = reader.join();
    Ok(())
}

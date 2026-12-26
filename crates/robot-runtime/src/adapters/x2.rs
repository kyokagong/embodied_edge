//! Lingxi X2 runtime server (`x2-sdk-server`).
//! Owns the exclusive writer flock lock, read-only/writable config gate,
//! multi-upstream `motion_owner` arbitration (`PolicyRunner` vs `NaviCore`),
//! deterministic 50 Hz state machine, Fail-Closed safety checks, structured JSONL journals,
//! and 100% native Rust ROS 2 (`r2r`) AimDK I/O.
//! High-bandwidth read-only media streaming runs in the independent `x2-media-server` process.
pub mod media_codec;
#[cfg(feature = "x2-ros2")]
pub mod media_server;
#[cfg(feature = "x2-ros2")]
pub mod ros2_native;
pub mod state_machine;
pub mod v4l2_capture;

use edge_core::{
    policy_rpc::{clock_ns, read_frame, write_frame},
    x2::*,
    x2_nav::MotionOwner,
};
use serde::Deserialize;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use state_machine::{RosAction, RosTelemetryFrame, ServiceResult, X2StateMachine};
use std::{
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    net::{SocketAddr, TcpStream},
    os::{
        fd::AsRawFd,
        linux::net::SocketAddrExt,
        unix::{
            ffi::OsStrExt,
            fs::{FileTypeExt, MetadataExt, OpenOptionsExt, PermissionsExt},
            net::{SocketAddr as UnixSocketAddr, UnixDatagram, UnixListener, UnixStream},
        },
    },
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2RuntimeConfig {
    pub schema: String,
    #[serde(default)]
    pub writable: bool,
    #[serde(default = "default_robot_sn")]
    pub robot_sn: String,
    #[serde(default = "default_sku")]
    pub sku: String,
    #[serde(default = "default_fw")]
    pub firmware_version: String,
    #[serde(default = "default_python")]
    pub python: PathBuf,
    #[serde(default)]
    pub media_bridge: Option<PathBuf>,
    #[serde(default)]
    pub aimdk_python_dir: Option<PathBuf>,
    #[serde(default)]
    pub aimdk_lib_dir: Option<PathBuf>,
    #[serde(default)]
    pub dds_profile: Option<PathBuf>,
    #[serde(default = "default_media_listen")]
    pub media_listen: String,
    #[serde(default = "default_lidar_topic")]
    pub lidar_topic: String,
    #[serde(default)]
    pub speed_bounds: SpeedBounds,
    #[serde(default)]
    pub arm_limits: Option<[(f64, f64); 14]>,
    #[serde(default = "default_arm_vel")]
    pub default_max_arm_vel_rad_s: f64,
    #[serde(default = "default_claw_vel")]
    pub default_max_claw_vel_per_s: f64,
    #[serde(default)]
    pub lock_file: Option<PathBuf>,
    pub log_dir: PathBuf,
    #[serde(default)]
    pub mock_mode: bool,
}

fn default_robot_sn() -> String {
    std::env::var("AGIBOT_SN").unwrap_or_else(|_| "X220026C3Z0041".into())
}
fn default_sku() -> String {
    std::env::var("AGIBOT_SKU").unwrap_or_else(|_| "X2 Ultra".into())
}
fn default_fw() -> String {
    std::env::var("AGIBOT_SOFTWARE_VERSION").unwrap_or_else(|_| "v1.1.4".into())
}
fn default_python() -> PathBuf {
    PathBuf::from("/usr/bin/python3")
}
fn default_media_listen() -> String {
    "127.0.0.1:9741".into()
}
fn default_lidar_topic() -> String {
    "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling".into()
}
fn default_arm_vel() -> f64 {
    DEFAULT_MAX_ARM_VEL_RAD_S
}
fn default_claw_vel() -> f64 {
    DEFAULT_MAX_CLAW_VEL_PER_S
}

fn now_mono_ms() -> u64 {
    clock_ns().unwrap_or(0) / 1_000_000
}

struct SocketGuard {
    path: PathBuf,
    identity: (u64, u64),
}
impl Drop for SocketGuard {
    fn drop(&mut self) {
        if fs::symlink_metadata(&self.path).is_ok_and(|m| (m.dev(), m.ino()) == self.identity) {
            let _ = fs::remove_file(&self.path);
        }
    }
}

fn ensure_private_parent(path: &Path) -> Result<(), String> {
    let parent = path.parent().ok_or("x2_socket_parent_required")?;
    if !parent.exists() {
        use std::os::unix::fs::DirBuilderExt;
        fs::DirBuilder::new()
            .recursive(true)
            .mode(0o700)
            .create(parent)
            .map_err(|e| e.to_string())?;
    }
    for anc in parent.ancestors() {
        if anc.as_os_str().is_empty() {
            continue;
        }
        if fs::symlink_metadata(anc)
            .map_err(|e| e.to_string())?
            .file_type()
            .is_symlink()
        {
            return Err("x2_symlink_socket_parent_rejected".into());
        }
    }
    let m = fs::metadata(parent).map_err(|e| e.to_string())?;
    if m.uid() != unsafe { libc::geteuid() } || m.mode() & 0o777 != 0o700 {
        return Err("x2_socket_parent_requires_owned_0700".into());
    }
    Ok(())
}

fn verify_peer_uid(stream: &UnixStream) -> Result<(), String> {
    let mut cred = libc::ucred {
        pid: 0,
        uid: 0,
        gid: 0,
    };
    let mut size = std::mem::size_of::<libc::ucred>() as libc::socklen_t;
    let rc = unsafe {
        libc::getsockopt(
            stream.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_PEERCRED,
            &mut cred as *mut _ as *mut libc::c_void,
            &mut size,
        )
    };
    if rc != 0
        || size as usize != std::mem::size_of::<libc::ucred>()
        || cred.uid != unsafe { libc::geteuid() }
    {
        return Err("x2_runtime_peer_uid_mismatch".into());
    }
    Ok(())
}

fn append_journal(file: &Arc<Mutex<File>>, entry: &Value) {
    if let Ok(mut f) = file.lock() {
        let _ = writeln!(f, "{entry}");
        let _ = f.flush();
    }
}

enum RosActionSink {
    None,
    #[cfg(feature = "x2-ros2")]
    Native(std::sync::mpsc::Sender<RosAction>),
}

fn send_ros_actions(
    sink_slot: &Arc<Mutex<RosActionSink>>,
    cmd_log: &Arc<Mutex<File>>,
    actions: &[RosAction],
    epoch: u64,
    last_vel_log_ms: &mut u64,
    last_upper_log_ms: &mut u64,
) {
    if actions.is_empty() {
        return;
    }
    let now_ms = now_mono_ms();
    let mut guard = sink_slot.lock().unwrap_or_else(|e| e.into_inner());
    for action in actions {
        match &mut *guard {
            RosActionSink::None => {}
            #[cfg(feature = "x2-ros2")]
            RosActionSink::Native(tx) => {
                let _ = tx.send(action.clone());
            }
        }
        let should_log = match action {
            RosAction::PubVelocity { .. } => {
                if now_ms.saturating_sub(*last_vel_log_ms) >= 200 {
                    *last_vel_log_ms = now_ms;
                    true
                } else {
                    false
                }
            }
            RosAction::PubUpperBody { .. } => {
                if now_ms.saturating_sub(*last_upper_log_ms) >= 200 {
                    *last_upper_log_ms = now_ms;
                    true
                } else {
                    false
                }
            }
            _ => true,
        };
        if should_log {
            append_journal(
                cmd_log,
                &json!({
                    "mono_ms": now_ms,
                    "execution_epoch": epoch,
                    "action": action,
                }),
            );
        }
    }
}

fn fetch_media_health(addr: SocketAddr) -> Option<Value> {
    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_millis(150)).ok()?;
    let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(150)));
    let req = format!(
        "GET /health HTTP/1.1\r\nHost: {addr}\r\nConnection: close\r\n\r\n"
    );
    stream.write_all(req.as_bytes()).ok()?;
    let mut buf = Vec::with_capacity(4096);
    stream.take(65536).read_to_end(&mut buf).ok()?;
    let sep = buf.windows(4).position(|w| w == b"\r\n\r\n")?;
    let body = &buf[sep + 4..];
    serde_json::from_slice(body).ok()
}

pub fn run(config_path: &Path, socket: &Path, shutdown: &'static AtomicBool) -> Result<(), String> {
    let bytes = fs::read(config_path).map_err(|e| format!("x2_read_config: {e}"))?;
    if bytes.len() > 65_536 {
        return Err("x2_config_too_large".into());
    }
    let cfg: X2RuntimeConfig =
        serde_json::from_slice(&bytes).map_err(|e| format!("x2_parse_config: {e}"))?;
    if cfg.schema != RUNTIME_SCHEMA {
        return Err(format!("x2_unsupported_runtime_schema: {}", cfg.schema));
    }
    if !cfg.log_dir.is_absolute() {
        return Err("x2_log_dir_must_be_absolute".into());
    }
    ensure_private_parent(socket)?;

    // Unique writer lock: both kernel abstract namespace singleton AND flock inode (never deleted)
    let canonical_sock = socket
        .parent()
        .unwrap()
        .canonicalize()
        .map_err(|e| e.to_string())?
        .join(socket.file_name().ok_or("x2_invalid_socket_name")?);
    let mut digest = Sha256::new();
    digest.update(unsafe { libc::geteuid() }.to_le_bytes());
    digest.update(canonical_sock.as_os_str().as_bytes());
    let abstract_addr =
        UnixSocketAddr::from_abstract_name(format!("embodied-x2-sdk-{:x}", digest.finalize()))
            .map_err(|e| e.to_string())?;
    let _singleton = UnixDatagram::bind_addr(&abstract_addr)
        .map_err(|e| format!("x2_sdk_already_owned_abstract: {e}"))?;

    let lock_path = cfg
        .lock_file
        .clone()
        .unwrap_or_else(|| socket.parent().unwrap().join("x2-sdk.lock"));
    let owner_lock = OpenOptions::new()
        .create(true)
        .truncate(false)
        .read(true)
        .write(true)
        .mode(0o600)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(&lock_path)
        .map_err(|e| format!("x2_lock_open: {e}"))?;
    if unsafe { libc::flock(owner_lock.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
        return Err("x2_sdk_lock_already_held".into());
    }

    if let Ok(m) = fs::symlink_metadata(socket) {
        if !m.file_type().is_socket()
            || m.uid() != unsafe { libc::geteuid() }
            || UnixStream::connect(socket).is_ok()
        {
            return Err("x2_runtime_socket_in_use".into());
        }
        fs::remove_file(socket).map_err(|e| e.to_string())?;
    }
    let listener = UnixListener::bind(socket).map_err(|e| e.to_string())?;
    fs::set_permissions(socket, fs::Permissions::from_mode(0o600)).map_err(|e| e.to_string())?;
    let sock_meta = fs::metadata(socket).map_err(|e| e.to_string())?;
    let _sock_guard = SocketGuard {
        path: socket.into(),
        identity: (sock_meta.dev(), sock_meta.ino()),
    };
    listener.set_nonblocking(true).map_err(|e| e.to_string())?;

    // Separate structured logs per Section 9
    fs::create_dir_all(&cfg.log_dir).map_err(|e| e.to_string())?;
    let cmd_log = Arc::new(Mutex::new(
        OpenOptions::new()
            .create(true)
            .append(true)
            .mode(0o600)
            .open(cfg.log_dir.join("sdk-command.jsonl"))
            .map_err(|e| e.to_string())?,
    ));
    let fault_log = Arc::new(Mutex::new(
        OpenOptions::new()
            .create(true)
            .append(true)
            .mode(0o600)
            .open(cfg.log_dir.join("feedback-fault.jsonl"))
            .map_err(|e| e.to_string())?,
    ));

    let session = format!("x2-{}-{}", std::process::id(), clock_ns()?);
    append_journal(
        &cmd_log,
        &json!({
            "event": "x2_runtime_started",
            "mono_ms": now_mono_ms(),
            "runtime_session": session,
            "writable": cfg.writable,
            "mock_mode": cfg.mock_mode,
            "robot_sn": cfg.robot_sn,
            "speed_bounds": cfg.speed_bounds,
        }),
    );

    let sm = Arc::new(Mutex::new(X2StateMachine::new(
        cfg.writable,
        cfg.robot_sn.clone(),
        cfg.sku.clone(),
        cfg.firmware_version.clone(),
        session,
        cfg.speed_bounds,
        cfg.arm_limits.unwrap_or(ARM_URDF_LIMITS),
        cfg.default_max_arm_vel_rad_s,
        cfg.default_max_claw_vel_per_s,
        cfg.lidar_topic.clone(),
    )));

    let ros_stdin: Arc<Mutex<RosActionSink>> = Arc::new(Mutex::new(RosActionSink::None));
    #[cfg(feature = "x2-ros2")]
    let mut native_ros_handle: Option<ros2_native::NativeRosHandle> = None;

    if !cfg.mock_mode {
        #[cfg(not(feature = "x2-ros2"))]
        {
            return Err("x2_ros2_feature_required_for_live_mode".into());
        }

        #[cfg(feature = "x2-ros2")]
        {
            // Native Rust r2r ROS 2 I/O (aligned with Q1; zero Python bridge subprocess).
            // Media streaming is served independently by pure-Rust `x2-media-server` on `cfg.media_listen`.
            let sm_cb = sm.clone();
            let sink_cb = ros_stdin.clone();
            let cmd_log_cb = cmd_log.clone();
            let on_srv = Arc::new(move |res: ServiceResult, now_ms: u64| {
                append_journal(
                    &cmd_log_cb,
                    &json!({
                        "event": "aimdk_service_result",
                        "mono_ms": now_ms,
                        "op": res.op,
                        "req_id": res.req_id,
                        "ok": res.ok,
                        "code": res.code,
                        "status": res.status,
                        "message": res.message,
                    }),
                );
                let (actions, epoch) = {
                    let mut g = sm_cb.lock().unwrap();
                    let acts = g.on_service_result(res, now_ms);
                    (acts, g.execution_epoch)
                };
                let mut lv = 0u64;
                let mut lu = 0u64;
                send_ros_actions(&sink_cb, &cmd_log_cb, &actions, epoch, &mut lv, &mut lu);
            });
            let handle = ros2_native::spawn_native_ros(cfg.writable, sm.clone(), on_srv)?;
            *ros_stdin.lock().unwrap() = RosActionSink::Native(handle.action_tx.clone());
            native_ros_handle = Some(handle);
        }
    } else {
        // Seed mock telemetry in mock_mode for deterministic local testing
        let now_ms = now_mono_ms();
        let mut g = sm.lock().unwrap();
        g.media_connected = true;
        g.update_telemetry(mock_telemetry_frame(now_ms), now_ms);
    }

    // Background media health polling thread (4 Hz against independent `x2-media-server`)
    let media_stop = Arc::new(AtomicBool::new(false));
    let media_thread = if !cfg.mock_mode {
        if let Ok(media_addr) = cfg.media_listen.parse::<SocketAddr>() {
            let sm_m = sm.clone();
            let stop_m = media_stop.clone();
            Some(thread::spawn(move || {
                while !stop_m.load(Ordering::Acquire) {
                    if let Some(health) = fetch_media_health(media_addr) {
                        let mut g = sm_m.lock().unwrap();
                        g.media_connected = true;
                        if let Ok(vis) =
                            serde_json::from_value::<Vec<X2VisionStreamHealth>>(health["vision"].clone())
                        {
                            g.vision_health = vis;
                        }
                        if let Ok(lid) =
                            serde_json::from_value::<X2LidarHealth>(health["lidar"].clone())
                        {
                            g.lidar_health = lid;
                        }
                    } else {
                        sm_m.lock().unwrap().media_connected = false;
                    }
                    thread::sleep(Duration::from_millis(250));
                }
            }))
        } else {
            None
        }
    } else {
        None
    };

    // 50 Hz deterministic control thread
    let ctrl_stop = Arc::new(AtomicBool::new(false));
    let sm_c = sm.clone();
    let stdin_c = ros_stdin.clone();
    let cmd_log_c = cmd_log.clone();
    let fault_log_c = fault_log.clone();
    let stop_c = ctrl_stop.clone();
    let mock_mode = cfg.mock_mode;
    let ctrl_thread = thread::spawn(move || {
        let mut next = Instant::now();
        let mut last_vel_log = 0u64;
        let mut last_upper_log = 0u64;
        let mut last_fault_sig = String::new();
        while !stop_c.load(Ordering::Acquire) {
            let now_ms = now_mono_ms();
            let (actions, epoch, fault_sig, snap_faults) = {
                let mut g = sm_c.lock().unwrap();
                if mock_mode {
                    g.update_telemetry(mock_telemetry_frame(now_ms), now_ms);
                }
                let acts = g.tick_50hz(now_ms);
                // In mock_mode, auto-confirm async service calls cleanly
                let mut extra_acts = Vec::new();
                if mock_mode {
                    for a in &acts {
                        match a {
                            RosAction::RegisterInputSource { req_id, .. } => {
                                extra_acts.extend(g.on_service_result(
                                    ServiceResult {
                                        op: "register_input_source".into(),
                                        req_id: *req_id,
                                        ok: true,
                                        code: 0,
                                        status: 1,
                                        message: "mock_ok".into(),
                                        payload: None,
                                    },
                                    now_ms,
                                ));
                            }
                            RosAction::SetMcAction { req_id, .. } => {
                                extra_acts.extend(g.on_service_result(
                                    ServiceResult {
                                        op: "set_mc_action".into(),
                                        req_id: *req_id,
                                        ok: true,
                                        code: 0,
                                        status: 1,
                                        message: "mock_ok".into(),
                                        payload: None,
                                    },
                                    now_ms,
                                ));
                            }
                            _ => {}
                        }
                    }
                }
                let mut all = acts;
                all.extend(extra_acts);
                let snap = g.snapshot(now_ms);
                let sig = serde_json::to_string(&snap.faults).unwrap_or_default();
                (all, g.execution_epoch, sig, snap.faults)
            };
            send_ros_actions(
                &stdin_c,
                &cmd_log_c,
                &actions,
                epoch,
                &mut last_vel_log,
                &mut last_upper_log,
            );
            if fault_sig != last_fault_sig {
                last_fault_sig = fault_sig;
                append_journal(
                    &fault_log_c,
                    &json!({"event": "faults_changed", "mono_ms": now_ms, "faults": snap_faults}),
                );
            }
            next += Duration::from_millis(20);
            let now_inst = Instant::now();
            if next > now_inst {
                thread::sleep(next - now_inst);
            } else {
                next = now_inst;
            }
        }
    });

    // Main IPC accept loop
    let mut last_vel_log = 0u64;
    let mut last_upper_log = 0u64;
    while !shutdown.load(Ordering::Acquire) {
        match listener.accept() {
            Ok((mut stream, _)) => {
                let _ = stream.set_read_timeout(Some(Duration::from_millis(120)));
                let _ = stream.set_write_timeout(Some(Duration::from_millis(120)));
                if verify_peer_uid(&stream).is_err() {
                    continue;
                }
                if let Ok(req) = read_frame::<Value>(&mut stream) {
                    let now_ms = now_mono_ms();
                    match req["kind"].as_str() {
                        Some("snapshot") => {
                            let snap = {
                                let mut g = sm.lock().unwrap();
                                g.touch_ipc_activity(now_ms);
                                g.snapshot(now_ms)
                            };
                            let _ = write_frame(&mut stream, &snap);
                        }
                        Some("command") => {
                            let res = (|| -> Result<Value, String> {
                                let cmd: X2Command = serde_json::from_value(req["command"].clone())
                                    .map_err(|e| format!("x2_invalid_command: {e}"))?;
                                let caller = req
                                    .get("caller")
                                    .and_then(|v| serde_json::from_value::<MotionOwner>(v.clone()).ok())
                                    .unwrap_or(MotionOwner::PolicyRunner);
                                let (actions, epoch, snap) = {
                                    let mut g = sm.lock().unwrap();
                                    let mut acts = g.handle_command_from(caller, cmd, now_ms)?;
                                    if mock_mode {
                                        let mut extra = Vec::new();
                                        for a in &acts {
                                            match a {
                                                RosAction::RegisterInputSource { req_id, .. } => {
                                                    extra.extend(g.on_service_result(
                                                        ServiceResult {
                                                            op: "register_input_source".into(),
                                                            req_id: *req_id,
                                                            ok: true,
                                                            code: 0,
                                                            status: 1,
                                                            message: "mock_ok".into(),
                                                            payload: None,
                                                        },
                                                        now_ms,
                                                    ));
                                                }
                                                RosAction::SetMcAction { req_id, .. } => {
                                                    extra.extend(g.on_service_result(
                                                        ServiceResult {
                                                            op: "set_mc_action".into(),
                                                            req_id: *req_id,
                                                            ok: true,
                                                            code: 0,
                                                            status: 1,
                                                            message: "mock_ok".into(),
                                                            payload: None,
                                                        },
                                                        now_ms,
                                                    ));
                                                }
                                                _ => {}
                                            }
                                        }
                                        acts.extend(extra);
                                    }
                                    let ep = g.execution_epoch;
                                    let s = g.snapshot(now_ms);
                                    (acts, ep, s)
                                };
                                send_ros_actions(
                                    &ros_stdin,
                                    &cmd_log,
                                    &actions,
                                    epoch,
                                    &mut last_vel_log,
                                    &mut last_upper_log,
                                );
                                Ok(json!({
                                    "ok": true,
                                    "execution_epoch": epoch,
                                    "snapshot": snap,
                                }))
                            })();
                            let reply = match res {
                                Ok(v) => v,
                                Err(e) => {
                                    append_journal(
                                        &fault_log,
                                        &json!({"event": "command_rejected", "mono_ms": now_ms, "error": e}),
                                    );
                                    json!({"ok": false, "error": e})
                                }
                            };
                            let _ = write_frame(&mut stream, &reply);
                        }
                        Some("last_stored_map_query") => {
                            let val = sm.lock().unwrap().last_stored_map_query.clone();
                            let _ = write_frame(&mut stream, &json!({"ok": true, "result": val}));
                        }
                        _ => {
                            let _ =
                                write_frame(&mut stream, &json!({"ok": false, "error": "x2_unknown_ipc_kind"}));
                        }
                    }
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(2));
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e.to_string()),
        }
    }

    // Graceful shutdown: if writable & active, send safe StopAndStand before teardown
    if cfg.writable {
        let mut actions = Vec::new();
        let epoch = {
            let mut g = sm.lock().unwrap();
            if !matches!(g.state, X2RuntimeState::IdleStand | X2RuntimeState::ReadOnly) {
                g.begin_stop_and_stand(now_mono_ms(), &mut actions);
            }
            g.execution_epoch
        };
        send_ros_actions(
            &ros_stdin,
            &cmd_log,
            &actions,
            epoch,
            &mut last_vel_log,
            &mut last_upper_log,
        );
        thread::sleep(Duration::from_millis(120));
    }

    ctrl_stop.store(true, Ordering::Release);
    media_stop.store(true, Ordering::Release);
    let _ = ctrl_thread.join();
    if let Some(t) = media_thread {
        let _ = t.join();
    }
    *ros_stdin.lock().unwrap() = RosActionSink::None;
    #[cfg(feature = "x2-ros2")]
    if let Some(mut h) = native_ros_handle {
        h.stop_and_join();
    }
    drop(owner_lock);
    Ok(())
}

fn mock_telemetry_frame(now_ms: u64) -> RosTelemetryFrame {
    use state_machine::*;
    RosTelemetryFrame {
        arm: Some(RawJointGroup {
            received_mono_ms: now_ms,
            joints: ARM_JOINT_NAMES
                .iter()
                .enumerate()
                .map(|(i, n)| RawJoint {
                    name: (*n).into(),
                    position: STOW_ARM_POSE[i],
                    ..Default::default()
                })
                .collect(),
        }),
        leg: Some(RawJointGroup {
            received_mono_ms: now_ms,
            joints: LEG_JOINT_NAMES
                .iter()
                .map(|n| RawJoint {
                    name: (*n).into(),
                    ..Default::default()
                })
                .collect(),
        }),
        waist: Some(RawJointGroup {
            received_mono_ms: now_ms,
            joints: WAIST_JOINT_NAMES
                .iter()
                .map(|n| RawJoint {
                    name: (*n).into(),
                    ..Default::default()
                })
                .collect(),
        }),
        head: Some(RawJointGroup {
            received_mono_ms: now_ms,
            joints: HEAD_JOINT_NAMES
                .iter()
                .map(|n| RawJoint {
                    name: (*n).into(),
                    ..Default::default()
                })
                .collect(),
        }),
        hand: Some(RawHandGroup {
            received_mono_ms: now_ms,
            left_hand_type: HAND_TYPE_OMNIPICKER_CLAW,
            right_hand_type: HAND_TYPE_OMNIPICKER_CLAW,
            left_hands: vec![RawJoint {
                name: "left_claw_joint".into(),
                position: 0.0,
                ..Default::default()
            }],
            right_hands: vec![RawJoint {
                name: "right_claw_joint".into(),
                position: 0.0,
                ..Default::default()
            }],
        }),
        imu_torso: Some(RawImu {
            received_mono_ms: now_ms,
            ori_xyzw: [0.0, 0.0, 0.0, 1.0],
            angular_vel: [0.0; 3],
            linear_acc: [0.0, 0.0, 9.81],
        }),
        imu_chest: Some(RawImu {
            received_mono_ms: now_ms,
            ori_xyzw: [0.0, 0.0, 0.0, 1.0],
            angular_vel: [0.0; 3],
            linear_acc: [0.0, 0.0, 9.81],
        }),
        mc: Some(RawMcState {
            received_mono_ms: now_ms,
            action_desc: "STAND_DEFAULT".into(),
            action_status: MC_ACTION_STATUS_RUNNING,
            fsm_state: MC_FSM_SAFE,
            body_status: MC_BODY_STAND,
            input_source_name: INPUT_SOURCE_NAME.into(),
            input_source_priority: INPUT_SOURCE_PRIORITY,
            input_source_timeout_ms: INPUT_SOURCE_TIMEOUT_MS,
            left_hand_status: 2,
            right_hand_status: 2,
            speed_mode: 1,
            speed_bounds: Some(SpeedBounds {
                forward: SpeedBound { min: -1.0, max: 0.8 },
                lateral: SpeedBound { min: -1.0, max: 1.0 },
                angular: SpeedBound { min: -1.0, max: 1.0 },
            }),
        }),
        sm: Some(RawSmState {
            received_mono_ms: now_ms,
            cur_state: "Business".into(),
            cur_status: 1,
        }),
        pmu: Some(RawPmuState {
            received_mono_ms: now_ms,
            battery_pct: Some(85),
            battery_voltage: Some(53.5),
            battery_current: Some(-3.5),
            battery_temp: Some(32.0),
            pmu_temp: Some(46.0),
            orin_voltage: Some(19.1),
            orin_current: Some(4.0),
        }),
        hds: Some(RawHdsState {
            received_mono_ms: now_ms,
            alerts: vec![],
        }),
        temp_ddcu: Some(RawJointTempGroup {
            received_mono_ms: now_ms,
            joints: LEG_JOINT_NAMES
                .iter()
                .chain(WAIST_JOINT_NAMES.iter())
                .map(|n| RawJointTemp {
                    name: (*n).into(),
                    motor_temp: 42,
                    board_temp: 46,
                    mcu_temp: 44,
                    vbus: 53,
                })
                .collect(),
        }),
        temp_udcu: Some(RawJointTempGroup {
            received_mono_ms: now_ms,
            joints: ARM_JOINT_NAMES
                .iter()
                .chain(HEAD_JOINT_NAMES.iter())
                .map(|n| RawJointTemp {
                    name: (*n).into(),
                    motor_temp: 39,
                    board_temp: 43,
                    mcu_temp: 41,
                    vbus: 53,
                })
                .collect(),
        }),
        task_master: None,
        lidar_odom: None,
        mapping_odom: None,
        pnc_response: None,
    }
}

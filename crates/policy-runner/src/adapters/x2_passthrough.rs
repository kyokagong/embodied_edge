//! Lingxi X2 Phase 1 passthrough adapter inside the unified `policy-runner` process.
//!
//! Deliberately does NOT load ONNX Runtime or run model inference:
//! - Reports `policy_mode: "passthrough"`, `model_loaded: false`, `loaded_policy: null`.
//! - Enforces command validation, generation tracking, manipulation sequence scheduling,
//!   high-priority StopAndStand preemption, and non-inference audit logging (`passthrough-task.jsonl`).
use crate::service_rpc::{Handler, RpcServer};
use edge_core::{
    policy_rpc::{clock_ns, read_frame, write_frame, ServiceInfo},
    x2::*,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    fs::{self, OpenOptions},
    io::Write,
    os::unix::{fs::OpenOptionsExt, net::UnixStream},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2PassthroughConfig {
    pub schema: String,
    #[serde(default = "default_contract")]
    pub model_contract: String,
    #[serde(default = "default_policy_mode")]
    pub policy_mode: String,
    pub runtime_socket: PathBuf,
    pub log_dir: PathBuf,
}

fn default_contract() -> String {
    CONTRACT.into()
}
fn default_policy_mode() -> String {
    "x2-passthrough".into()
}

impl X2PassthroughConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != POLICY_CONFIG_SCHEMA && self.schema != "embodied.policy.runner/v1" {
            return Err(format!("x2_unsupported_policy_schema: {}", self.schema));
        }
        if self.model_contract != CONTRACT {
            return Err(format!(
                "x2_unsupported_policy_contract: {}",
                self.model_contract
            ));
        }
        if !self.runtime_socket.is_absolute() || !self.log_dir.is_absolute() {
            return Err("x2_policy_paths_must_be_absolute".into());
        }
        Ok(())
    }
}

struct SequencePlayback {
    req: X2ManipulationSequenceRequest,
    generation: u64,
    started: Instant,
    next_frame: usize,
}

impl SequencePlayback {
    fn frame_due_s(&self, idx: usize) -> f64 {
        if let Some(t) = self.req.frames[idx].t_s {
            t
        } else {
            (idx as f64) / self.req.fps
        }
    }
}

struct Call {
    generation: u64,
    command: Value,
    received: Instant,
    request_id: String,
    reply: mpsc::SyncSender<Result<Value, String>>,
}

struct PassthroughHandler {
    snapshot: Arc<Mutex<X2PolicySnapshot>>,
    calls: mpsc::SyncSender<Call>,
    stop: Arc<AtomicBool>,
    worker: Mutex<Option<thread::JoinHandle<()>>>,
}

impl Drop for PassthroughHandler {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(w) = self.worker.lock().unwrap().take() {
            let _ = w.join();
        }
    }
}

impl Handler for PassthroughHandler {
    fn snapshot(&self) -> Result<Value, String> {
        let snap = self.snapshot.lock().unwrap().clone();
        serde_json::to_value(snap).map_err(|e| e.to_string())
    }

    fn command(&self, generation: u64, command: Value, received: Instant) -> Result<Value, String> {
        self.command_with_request_id(
            generation,
            command,
            received,
            format!("local-{}", clock_ns()?),
        )
    }

    fn command_with_request_id(
        &self,
        generation: u64,
        command: Value,
        received: Instant,
        request_id: String,
    ) -> Result<Value, String> {
        let (reply, rx) = mpsc::sync_channel(1);
        self.calls
            .try_send(Call {
                generation,
                command,
                received,
                request_id,
                reply,
            })
            .map_err(|_| "x2_passthrough_command_queue_full")?;
        rx.recv_timeout(Duration::from_millis(180))
            .map_err(|_| "x2_passthrough_command_timeout")?
    }
}

fn runtime_rpc<T: serde::de::DeserializeOwned>(socket: &Path, req: &Value) -> Result<T, String> {
    let mut s = UnixStream::connect(socket).map_err(|e| format!("x2_runtime_connect: {e}"))?;
    s.set_read_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    write_frame(&mut s, req)?;
    read_frame(&mut s)
}

fn runtime_snapshot(socket: &Path) -> Result<X2RuntimeSnapshot, String> {
    runtime_rpc(socket, &json!({"kind": "snapshot"}))
}

fn runtime_command(socket: &Path, cmd: &X2Command) -> Result<X2RuntimeSnapshot, String> {
    let reply: Value = runtime_rpc(
        socket,
        &json!({"kind": "command", "caller": "policy_runner", "command": cmd}),
    )?;
    if reply["ok"] != true {
        return Err(reply["error"]
            .as_str()
            .unwrap_or("x2_runtime_command_failed")
            .into());
    }
    serde_json::from_value(reply["snapshot"].clone())
        .map_err(|e| format!("x2_runtime_snapshot_decode: {e}"))
}

fn derive_phase(rt: Option<&X2RuntimeSnapshot>) -> String {
    let Some(r) = rt else {
        return "runtime_disconnected".into();
    };
    if r.runtime_read_only {
        return "read_only".into();
    }
    match r.state {
        X2RuntimeState::ReadOnly => "read_only",
        X2RuntimeState::IdleStand => "idle_stand",
        X2RuntimeState::Locomotion => "locomotion",
        X2RuntimeState::TransitionToUpper => "transition_to_upper",
        X2RuntimeState::UpperBodyActive => "upper_body",
        X2RuntimeState::TransitionToHead => "transition_to_head",
        X2RuntimeState::HeadOnly => "head_only",
        X2RuntimeState::StoppingToStand => "stopping",
        X2RuntimeState::FaultBlocked => "fault",
    }
    .into()
}

fn build_policy_snapshot(
    info: &ServiceInfo,
    generation: u64,
    active_task: Option<X2ActiveTask>,
    runtime: Option<X2RuntimeSnapshot>,
    runtime_error: Option<&str>,
) -> X2PolicySnapshot {
    let policy_service = X2PolicyServiceStatus {
        connected: true,
        mode: "passthrough".into(),
        model_loaded: false,
        warmup_completed: false,
        loaded_policy: None,
        instance_id: Some(info.instance_id.clone()),
        pid: Some(info.pid),
        engine: "passthrough".into(),
        contract: CONTRACT.into(),
    };
    let phase = derive_phase(runtime.as_ref());
    let runtime_connected = runtime.is_some();
    let runtime_read_only = runtime.as_ref().is_none_or(|r| r.runtime_read_only);
    let mut blockers = Vec::new();
    let mut faults = Vec::new();
    if let Some(r) = &runtime {
        blockers.extend(r.blockers.clone());
        faults.extend(r.faults.clone());
    } else {
        blockers.push("runtime_service_disconnected".into());
        faults.push(X2FaultEntry {
            source: "runtime".into(),
            code: runtime_error.unwrap_or("runtime_disconnected").into(),
            message: "x2-sdk-server 未连接或已断开".into(),
            hint: "检查 x2-sdk-server 进程及 x2-runtime.sock 状态".into(),
        });
    }
    let execution_available = runtime.as_ref().is_some_and(|r| {
        !r.runtime_read_only
            && r.ros2_connected
            && r.preempted_by_external_source.is_none()
            && r.system.cur_state == "Business"
            && !r.system.stale
            && !r.mc.stale
            && !r.hds.fatal_active
    });

    X2PolicySnapshot {
        schema: POLICY_SNAPSHOT_SCHEMA.into(),
        robot_family: "x2".into(),
        generation,
        phase,
        policy_service,
        active_task,
        runtime_connected,
        runtime_read_only,
        execution_available,
        runtime,
        blockers,
        faults,
        log_status: json!({
            "healthy": true,
            "inference_log": false,
            "passthrough_audit_log": "passthrough-task.jsonl"
        }),
    }
}

pub fn run(cfg: X2PassthroughConfig, socket: &Path, shutdown: &AtomicBool) -> Result<(), String> {
    cfg.validate()?;
    let server = RpcServer::bind(socket)?;
    let info = ServiceInfo {
        instance_id: format!(
            "x2-passthrough-{}-{}-{:08x}",
            std::process::id(),
            clock_ns()?,
            rand::random::<u32>()
        ),
        pid: std::process::id(),
        engine: "passthrough".into(),
        model_contract: CONTRACT.into(),
        model_loaded: false,
        warmup_completed: false,
        model_id: None,
    };

    fs::create_dir_all(&cfg.log_dir).map_err(|e| e.to_string())?;
    let mut journal = OpenOptions::new()
        .create(true)
        .append(true)
        .mode(0o600)
        .open(cfg.log_dir.join("passthrough-task.jsonl"))
        .map_err(|e| e.to_string())?;
    let _ = writeln!(
        journal,
        "{}",
        json!({
            "event": "x2_passthrough_started",
            "mono_ms": clock_ns().unwrap_or(0) / 1_000_000,
            "instance_id": info.instance_id,
            "policy_mode": "passthrough",
            "model_loaded": false,
            "inference": false,
            "runtime_socket": cfg.runtime_socket,
        })
    );
    let _ = journal.flush();

    let initial = build_policy_snapshot(&info, 0, None, None, Some("initializing"));
    let shared_snap = Arc::new(Mutex::new(initial));
    let worker_snap = shared_snap.clone();
    let stop = Arc::new(AtomicBool::new(false));
    let worker_stop = stop.clone();
    let (calls_tx, calls_rx) = mpsc::sync_channel::<Call>(16);
    let info_w = info.clone();
    let rt_sock = cfg.runtime_socket.clone();

    let worker = thread::spawn(move || {
        let mut generation: u64 = 0;
        let mut latest_rt: Option<X2RuntimeSnapshot> = None;
        let mut last_rt_err: Option<String> = None;
        let mut active_task: Option<X2ActiveTask> = None;
        let mut seq_playback: Option<SequencePlayback> = None;
        let mut next_poll = Instant::now();
        let mut last_loc_log_ms: u64 = 0;

        while !worker_stop.load(Ordering::Acquire) {
            let wait_dur = next_poll
                .saturating_duration_since(Instant::now())
                .min(Duration::from_millis(10));
            match calls_rx.recv_timeout(wait_dur) {
                Ok(call) => {
                    let mono_ms = clock_ns().unwrap_or(0) / 1_000_000;
                    let res = (|| -> Result<Value, String> {
                        if call.received.elapsed() > Duration::from_millis(220) {
                            return Err("x2_passthrough_command_expired".into());
                        }
                        let cmd: X2Command = serde_json::from_value(call.command.clone())
                            .map_err(|e| format!("x2_invalid_policy_command: {e}"))?;

                        let is_urgent_stop = matches!(cmd, X2Command::StopAndStand { .. });
                        if !is_urgent_stop && call.generation != 0 && call.generation != generation
                        {
                            return Err("stale_control_generation".into());
                        }

                        match cmd {
                            X2Command::StopAndStand { request_id, reason } => {
                                // Immediately abort any in-flight sequence/passthrough task
                                let aborted = seq_playback.take().map(|s| s.req.task_id);
                                generation = generation.saturating_add(1);
                                active_task = Some(X2ActiveTask {
                                    task_id: format!("stop-{generation}"),
                                    kind: "stop_and_stand".into(),
                                    status: "stopping".into(),
                                    frame: None,
                                    total_frames: None,
                                    generation,
                                });
                                let rt_res = runtime_command(
                                    &rt_sock,
                                    &X2Command::StopAndStand {
                                        request_id: request_id.clone(),
                                        reason: reason.clone(),
                                    },
                                );
                                let _ = writeln!(
                                    journal,
                                    "{}",
                                    json!({
                                        "event": "stop_and_stand",
                                        "inference": false,
                                        "policy_mode": "passthrough",
                                        "mono_ms": mono_ms,
                                        "rpc_request_id": call.request_id,
                                        "request_id": request_id,
                                        "generation": generation,
                                        "aborted_sequence": aborted,
                                        "reason": reason,
                                        "runtime_ok": rt_res.is_ok(),
                                        "runtime_error": rt_res.as_ref().err(),
                                    })
                                );
                                let _ = journal.flush();
                                match rt_res {
                                    Ok(rt_snap) => {
                                        latest_rt = Some(rt_snap);
                                        last_rt_err = None;
                                    }
                                    Err(e) => {
                                        if e == "runtime_read_only" {
                                            return Err(e);
                                        }
                                        last_rt_err = Some(e.clone());
                                        return Err(e);
                                    }
                                }
                            }
                            X2Command::SetMode(req) => {
                                req.validate()?;
                                seq_playback = None;
                                let rt_snap =
                                    runtime_command(&rt_sock, &X2Command::SetMode(req.clone()))?;
                                generation = generation.saturating_add(1);
                                active_task = Some(X2ActiveTask {
                                    task_id: format!("mode-{}-{generation}", req.mode.aimdk_action_desc()),
                                    kind: "set_mode".into(),
                                    status: "requested".into(),
                                    frame: None,
                                    total_frames: None,
                                    generation,
                                });
                                latest_rt = Some(rt_snap);
                                last_rt_err = None;
                                let _ = writeln!(
                                    journal,
                                    "{}",
                                    json!({
                                        "event": "set_mode",
                                        "inference": false,
                                        "policy_mode": "passthrough",
                                        "mono_ms": mono_ms,
                                        "request_id": req.request_id,
                                        "generation": generation,
                                        "mode": req.mode,
                                    })
                                );
                                let _ = journal.flush();
                            }
                            X2Command::Locomotion(req) => {
                                req.validate()?;
                                seq_playback = None;
                                let rt_snap =
                                    runtime_command(&rt_sock, &X2Command::Locomotion(req.clone()))?;
                                generation = generation.saturating_add(1);
                                let is_zero = req.vx_m_s.abs() < 1e-6
                                    && req.vy_m_s.abs() < 1e-6
                                    && req.wz_rad_s.abs() < 1e-6;
                                active_task = if is_zero {
                                    None
                                } else {
                                    Some(X2ActiveTask {
                                        task_id: format!("locomotion-{generation}"),
                                        kind: "locomotion_jog".into(),
                                        status: "active".into(),
                                        frame: None,
                                        total_frames: None,
                                        generation,
                                    })
                                };
                                latest_rt = Some(rt_snap);
                                last_rt_err = None;
                                if is_zero || mono_ms.saturating_sub(last_loc_log_ms) >= 250 {
                                    last_loc_log_ms = mono_ms;
                                    let _ = writeln!(
                                        journal,
                                        "{}",
                                        json!({
                                            "event": "locomotion",
                                            "inference": false,
                                            "policy_mode": "passthrough",
                                            "mono_ms": mono_ms,
                                            "request_id": req.request_id,
                                            "generation": generation,
                                            "vx_m_s": req.vx_m_s,
                                            "vy_m_s": req.vy_m_s,
                                            "wz_rad_s": req.wz_rad_s,
                                            "ttl_ms": req.ttl_ms,
                                        })
                                    );
                                    let _ = journal.flush();
                                }
                            }
                            X2Command::UpperBodyTarget(req) => {
                                req.validate()?;
                                seq_playback = None;
                                let rt_snap = runtime_command(
                                    &rt_sock,
                                    &X2Command::UpperBodyTarget(req.clone()),
                                )?;
                                generation = generation.saturating_add(1);
                                active_task = Some(X2ActiveTask {
                                    task_id: format!("upper-{generation}"),
                                    kind: "upper_body_target".into(),
                                    status: "active".into(),
                                    frame: None,
                                    total_frames: None,
                                    generation,
                                });
                                latest_rt = Some(rt_snap);
                                last_rt_err = None;
                                let _ = writeln!(
                                    journal,
                                    "{}",
                                    json!({
                                        "event": "upper_body_target",
                                        "inference": false,
                                        "policy_mode": "passthrough",
                                        "mono_ms": mono_ms,
                                        "request_id": req.request_id,
                                        "generation": generation,
                                        "preset": req.preset,
                                        "has_arm": req.arm_pos.is_some(),
                                        "left_claw": req.left_claw,
                                        "right_claw": req.right_claw,
                                    })
                                );
                                let _ = journal.flush();
                            }
                            X2Command::ManipulationSequence(req) => {
                                req.validate()?;
                                // Check read-only and upper-body mode before starting sequence
                                let rt = latest_rt
                                    .as_ref()
                                    .ok_or("runtime_service_disconnected")?;
                                if rt.runtime_read_only {
                                    return Err("runtime_read_only".into());
                                }
                                if rt.state != X2RuntimeState::UpperBodyActive {
                                    return Err(format!(
                                        "manipulation_sequence_requires_upper_body_mode:current={:?}",
                                        rt.state
                                    ));
                                }
                                generation = generation.saturating_add(1);
                                let total = req.frames.len();
                                let tid = req.task_id.clone();
                                // Dispatch frame 0 immediately to validate runtime gates Fail-Closed
                                let f0 = &req.frames[0];
                                let first_cmd = X2Command::UpperBodyTarget(X2UpperBodyTargetRequest {
                                    request_id: format!("{}-f0", req.request_id),
                                    arm_pos: f0.arm_pos,
                                    head_pos: None,
                                    left_claw: f0.left_claw,
                                    right_claw: f0.right_claw,
                                    preset: None,
                                    max_vel_rad_s: req.max_vel_rad_s,
                                });
                                let rt_snap = runtime_command(&rt_sock, &first_cmd)?;
                                latest_rt = Some(rt_snap);
                                last_rt_err = None;

                                if total > 1 {
                                    seq_playback = Some(SequencePlayback {
                                        req,
                                        generation,
                                        started: Instant::now(),
                                        next_frame: 1,
                                    });
                                    active_task = Some(X2ActiveTask {
                                        task_id: tid.clone(),
                                        kind: "manipulation_sequence".into(),
                                        status: "running".into(),
                                        frame: Some(1),
                                        total_frames: Some(total),
                                        generation,
                                    });
                                } else {
                                    seq_playback = None;
                                    active_task = Some(X2ActiveTask {
                                        task_id: tid.clone(),
                                        kind: "manipulation_sequence".into(),
                                        status: "completed".into(),
                                        frame: Some(1),
                                        total_frames: Some(1),
                                        generation,
                                    });
                                }
                                let _ = writeln!(
                                    journal,
                                    "{}",
                                    json!({
                                        "event": "manipulation_sequence_started",
                                        "inference": false,
                                        "policy_mode": "passthrough",
                                        "mono_ms": mono_ms,
                                        "task_id": tid,
                                        "generation": generation,
                                        "total_frames": total,
                                    })
                                );
                                let _ = journal.flush();
                            }
                            X2Command::Nav(_) => {
                                return Err("nav_commands_belong_to_navi_core".into());
                            }
                        }

                        let snap = build_policy_snapshot(
                            &info_w,
                            generation,
                            active_task.clone(),
                            latest_rt.clone(),
                            last_rt_err.as_deref(),
                        );
                        *worker_snap.lock().unwrap() = snap.clone();
                        serde_json::to_value(snap).map_err(|e| e.to_string())
                    })();
                    let _ = call.reply.send(res);
                    continue;
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
                Err(mpsc::RecvTimeoutError::Timeout) => {}
            }

            // Advance active manipulation sequence if due
            if let Some(pb) = seq_playback.as_mut() {
                let elapsed = pb.started.elapsed().as_secs_f64();
                if pb.next_frame < pb.req.frames.len() && elapsed >= pb.frame_due_s(pb.next_frame) {
                    let idx = pb.next_frame;
                    let frame = &pb.req.frames[idx];
                    let frame_cmd = X2Command::UpperBodyTarget(X2UpperBodyTargetRequest {
                        request_id: format!("{}-f{idx}", pb.req.request_id),
                        arm_pos: frame.arm_pos,
                        head_pos: None,
                        left_claw: frame.left_claw,
                        right_claw: frame.right_claw,
                        preset: None,
                        max_vel_rad_s: pb.req.max_vel_rad_s,
                    });
                    match runtime_command(&rt_sock, &frame_cmd) {
                        Ok(rt_snap) => {
                            latest_rt = Some(rt_snap);
                            last_rt_err = None;
                            pb.next_frame += 1;
                            let done = pb.next_frame >= pb.req.frames.len();
                            active_task = Some(X2ActiveTask {
                                task_id: pb.req.task_id.clone(),
                                kind: "manipulation_sequence".into(),
                                status: if done { "completed" } else { "running" }.into(),
                                frame: Some(pb.next_frame),
                                total_frames: Some(pb.req.frames.len()),
                                generation: pb.generation,
                            });
                            if done {
                                let _ = writeln!(
                                    journal,
                                    "{}",
                                    json!({
                                        "event": "manipulation_sequence_completed",
                                        "inference": false,
                                        "policy_mode": "passthrough",
                                        "mono_ms": clock_ns().unwrap_or(0) / 1_000_000,
                                        "task_id": pb.req.task_id,
                                        "frames": pb.req.frames.len(),
                                    })
                                );
                                let _ = journal.flush();
                                seq_playback = None;
                            }
                        }
                        Err(e) => {
                            let _ = writeln!(
                                journal,
                                "{}",
                                json!({
                                    "event": "manipulation_sequence_aborted",
                                    "inference": false,
                                    "policy_mode": "passthrough",
                                    "mono_ms": clock_ns().unwrap_or(0) / 1_000_000,
                                    "task_id": pb.req.task_id,
                                    "frame": idx,
                                    "error": e,
                                })
                            );
                            let _ = journal.flush();
                            active_task = Some(X2ActiveTask {
                                task_id: pb.req.task_id.clone(),
                                kind: "manipulation_sequence".into(),
                                status: format!("aborted:{e}"),
                                frame: Some(idx),
                                total_frames: Some(pb.req.frames.len()),
                                generation: pb.generation,
                            });
                            seq_playback = None;
                        }
                    }
                }
            }

            // 20 Hz runtime telemetry poll
            if Instant::now() >= next_poll {
                next_poll = Instant::now() + Duration::from_millis(50);
                match runtime_snapshot(&rt_sock) {
                    Ok(rt_snap) => {
                        if let Some(task) = active_task.as_mut() {
                            if task.kind == "stop_and_stand" {
                                match rt_snap.stop_state {
                                    StopState::StoodStable => task.status = "stood_stable".into(),
                                    StopState::StopFailed => task.status = "stop_failed".into(),
                                    _ => {}
                                }
                            } else if task.kind == "locomotion_jog"
                                && rt_snap.state != X2RuntimeState::Locomotion
                            {
                                task.status = "idle".into();
                            }
                        }
                        latest_rt = Some(rt_snap);
                        last_rt_err = None;
                    }
                    Err(e) => {
                        latest_rt = None;
                        last_rt_err = Some(e);
                        seq_playback = None;
                    }
                }
                let snap = build_policy_snapshot(
                    &info_w,
                    generation,
                    active_task.clone(),
                    latest_rt.clone(),
                    last_rt_err.as_deref(),
                );
                *worker_snap.lock().unwrap() = snap;
            }
        }
    });

    let handler = Arc::new(PassthroughHandler {
        snapshot: shared_snap,
        calls: calls_tx,
        stop,
        worker: Mutex::new(Some(worker)),
    });
    server.serve(handler, info, shutdown)
}

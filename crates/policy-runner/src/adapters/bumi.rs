//! Bumi 40000-step writable policy adapter (CUDA ONNX + 3-motion library).
//! Startup stays disarmed with zero motor commands; operator commands enable, stand,
//! play selected motions, return to neutral, or stop/disable motors.
use crate::backend::{onnx::build_session, BackendOptions, EngineKind};
use crate::service_rpc::{Handler, RpcServer};
use edge_core::{
    bumi::{Snapshot, CONTRACT, NATIVE_JOINT_NAMES, NATIVE_TO_HARDWARE},
    controller::{
        BackendSnapshot, Mode, Model as CatalogModel, MotionClip, PolicyCommand, SourceDiagnostics,
        VerifiedConfig,
    },
    policy_rpc::{clock_ns, read_frame, write_frame, ServiceInfo},
};
use ort::{
    session::Session,
    tensor::TensorElementType,
    value::{TensorRef, ValueType},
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
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

mod reference;
use reference::{load_catalog, measured_native, BumiMetadata, Catalog, Features, Motion};

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub schema: String,
    pub engine: String,
    #[serde(default)]
    pub cuda_device_id: i32,
    pub model_contract: String,
    pub model_id: String,
    pub model_path: PathBuf,
    pub model_sha256: String,
    pub metadata_path: PathBuf,
    pub metadata_sha256: String,
    pub runtime_socket: PathBuf,
    pub log_dir: PathBuf,
    pub catalog_path: PathBuf,
    pub catalog_sha256: String,
}

struct Model {
    engine: EngineKind,
    session: Session,
    meta: BumiMetadata,
}

fn check_f32_1xn(t: &ValueType, width: usize) -> bool {
    matches!(
        t,
        ValueType::Tensor { ty: TensorElementType::Float32, shape, .. }
            if shape.len() == 2 && (shape[0] == 1 || shape[0] < 0) && shape[1] == width as i64
    )
}

impl Model {
    fn load(c: &Config) -> Result<Self, String> {
        let engine = EngineKind::parse(&c.engine)?;
        if !matches!(engine, EngineKind::OnnxCpu | EngineKind::OnnxCuda) {
            return Err(format!("bumi_unsupported_policy_engine: {}", c.engine));
        }
        if c.schema != "embodied.policy.runner/v1"
            || c.model_contract != CONTRACT
            || c.model_id.is_empty()
            || !c.model_path.is_absolute()
            || !c.metadata_path.is_absolute()
            || !c.runtime_socket.is_absolute()
            || !c.log_dir.is_absolute()
            || c.cuda_device_id < 0
        {
            return Err("bumi_invalid_policy_config".into());
        }
        if crate::integrity::hash(&c.model_path)? != c.model_sha256 {
            return Err("bumi_model_sha256_mismatch".into());
        }
        let meta = BumiMetadata::load(&c.metadata_path, &c.metadata_sha256)?;
        let options = BackendOptions {
            engine,
            threads: 1,
            intra_op_spinning: false,
            cuda_device_id: c.cuda_device_id,
            rknn_core_mask: 0,
        };
        let session = build_session(&c.model_path, "bumi_motion", &options)?;
        if session.inputs.len() != 3 || session.outputs.len() != 1 {
            return Err("bumi_model_arity_mismatch".into());
        }
        for (name, width) in [
            ("obs_history", 930usize),
            ("goal_motion", 670usize),
            ("ref_feedback", 160usize),
        ] {
            let inp = session
                .inputs
                .iter()
                .find(|i| i.name == name)
                .ok_or_else(|| format!("bumi_model_input_missing:{name}"))?;
            if !check_f32_1xn(&inp.input_type, width) {
                return Err(format!("bumi_model_input_shape_mismatch:{name}"));
            }
        }
        if session.outputs[0].name != "action_motion"
            || !check_f32_1xn(&session.outputs[0].output_type, 29)
        {
            return Err("bumi_model_output_mismatch".into());
        }
        let mut model = Self {
            engine,
            session,
            meta,
        };
        // Real warmup with valid ref_feedback validity bits so NaN guard passes.
        let mut fb = [0.0f32; 160];
        for v in &mut fb[144..] {
            *v = 1.0;
        }
        model.infer(&vec![0.0; 930], &[0.0; 670], &fb)?;
        Ok(model)
    }

    fn infer(
        &mut self,
        obs_history: &[f32],
        goal_motion: &[f32; 670],
        ref_feedback: &[f32; 160],
    ) -> Result<[f32; 29], String> {
        if obs_history.len() != 930 {
            return Err("bumi_obs_history_len_invalid".into());
        }
        let obs_t = TensorRef::from_array_view(([1usize, 930], obs_history))
            .map_err(|e| e.to_string())?;
        let goal_t = TensorRef::from_array_view(([1usize, 670], goal_motion.as_slice()))
            .map_err(|e| e.to_string())?;
        let fb_t = TensorRef::from_array_view(([1usize, 160], ref_feedback.as_slice()))
            .map_err(|e| e.to_string())?;
        let out = self
            .session
            .run(ort::inputs![
                "obs_history" => obs_t,
                "goal_motion" => goal_t,
                "ref_feedback" => fb_t
            ])
            .map_err(|e| e.to_string())?;
        let (shape, data) = out["action_motion"]
            .try_extract_tensor::<f32>()
            .map_err(|e| e.to_string())?;
        if shape.as_ref() != [1, 29] || data.len() != 29 || data.iter().any(|v| !v.is_finite()) {
            return Err("bumi_invalid_model_output".into());
        }
        for (i, &v) in data.iter().enumerate() {
            if self.meta.missing[i] && v != 0.0 {
                return Err("bumi_missing_joint_nonzero".into());
            }
        }
        Ok(std::array::from_fn(|i| data[i]))
    }
}

struct Call {
    generation: u64,
    command: Value,
    received: Instant,
    request_id: String,
    reply: std::sync::mpsc::SyncSender<Result<Value, String>>,
}

struct Controller {
    state: Arc<Mutex<BackendSnapshot>>,
    calls: std::sync::mpsc::SyncSender<Call>,
    stop: Arc<AtomicBool>,
    worker: Mutex<Option<thread::JoinHandle<()>>>,
}

fn envelope(mut b: BackendSnapshot) -> Result<Value, String> {
    let now = clock_ns()?;
    let at = b.metrics["feedback_received_at_ns"]
        .as_str()
        .and_then(|v| v.parse::<u64>().ok());
    let age = at.and_then(|t| now.checked_sub(t)).map(|v| v as f64 / 1e6);
    b.source.receive_age_ms = age.map(|v| v as u64);
    if let Some(d) = b.runtime_diagnostics.as_mut() {
        d["feedback_age_ms"] = json!(age);
        d["feedback_fresh"] = json!(age.is_some_and(|v| v <= 150.));
    }
    if !age.is_some_and(|v| v <= 150.) {
        b.connected = false;
        b.source.connected = false;
        b.latest_inference = None;
        if !b.blockers.iter().any(|v| v == "feedback_stale") {
            b.blockers.push("feedback_stale".into());
        }
    }
    Ok(json!({"schema":"embodied.policy.backend/v1","backend":b}))
}

impl Drop for Controller {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(w) = self.worker.lock().unwrap().take() {
            let _ = w.join();
        }
    }
}

impl Handler for Controller {
    fn snapshot(&self) -> Result<Value, String> {
        envelope(self.state.lock().unwrap().clone())
    }
    fn command(&self, g: u64, v: Value, received: Instant) -> Result<Value, String> {
        self.command_with_request_id(g, v, received, format!("local-{}", clock_ns()?))
    }
    fn command_with_request_id(
        &self,
        generation: u64,
        command: Value,
        received: Instant,
        request_id: String,
    ) -> Result<Value, String> {
        let (reply, result) = std::sync::mpsc::sync_channel(1);
        self.calls
            .try_send(Call {
                generation,
                command,
                received,
                request_id,
                reply,
            })
            .map_err(|_| "task_command_queue_unavailable")?;
        result
            .recv_timeout(Duration::from_millis(250))
            .map_err(|_| "task_command_timeout")?
    }
}

fn runtime_rpc<T: serde::de::DeserializeOwned>(socket: &Path, req: &Value) -> Result<T, String> {
    let mut s = UnixStream::connect(socket).map_err(|e| format!("runtime_connect: {e}"))?;
    s.set_read_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    write_frame(&mut s, req)?;
    read_frame(&mut s)
}

fn runtime_snapshot(socket: &Path) -> Result<Snapshot, String> {
    runtime_rpc(socket, &json!({"kind":"snapshot"}))
}

fn runtime_set_joint(
    socket: &Path,
    pos: &[f32; 21],
    kp: &[f32; 21],
    kd: &[f32; 21],
) -> Result<u64, String> {
    let reply: Value = runtime_rpc(
        socket,
        &json!({"kind":"set_joint","pos":pos,"kp":kp,"kd":kd}),
    )?;
    if reply["ok"] != true {
        return Err(reply["error"]
            .as_str()
            .unwrap_or("bumi_set_joint_failed")
            .into());
    }
    Ok(reply["published"].as_u64().unwrap_or(0))
}

fn runtime_stop(socket: &Path, mode: &str) -> Result<Value, String> {
    let reply: Value = runtime_rpc(socket, &json!({"kind":"stop","mode":mode}))?;
    if reply["ok"] != true {
        return Err(reply["error"]
            .as_str()
            .unwrap_or("bumi_stop_failed")
            .into());
    }
    Ok(reply)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ControlStage {
    Disarmed,
    ArmedReady,
    PolicyStandup,
    PolicyNeutral,
    PolicyMotion,
}

struct Tasks {
    catalog: Catalog,
    motions: Vec<Motion>,
    selected: usize,
    active_clip: usize,
    neutral_idx: usize,
    getup_idx: usize,
    getup_start: usize,
    getup_hold: usize,
    cursor: usize,
    stage: ControlStage,
    features: Features,
    model_id: String,
    config_id: String,
}

impl Tasks {
    fn reset_disarmed(&mut self) {
        self.stage = ControlStage::Disarmed;
        self.active_clip = self.neutral_idx;
        self.cursor = 0;
        self.features.reset();
    }

    fn is_policy_active(&self) -> bool {
        matches!(
            self.stage,
            ControlStage::PolicyStandup | ControlStage::PolicyNeutral | ControlStage::PolicyMotion
        )
    }

    fn sync_ui_state(&self, b: &mut BackendSnapshot) {
        let (phase, armed, control_state, stand_stage, rt_state) = match self.stage {
            ControlStage::Disarmed => ("disarmed", false, "disabled", "idle", "disarmed"),
            ControlStage::ArmedReady => ("ready", true, "enabled", "awaiting_pose", "armed_ready"),
            ControlStage::PolicyStandup => ("running", true, "standing", "recovery", "running"),
            ControlStage::PolicyNeutral => ("running", true, "standing", "holding", "running"),
            ControlStage::PolicyMotion => {
                ("running", true, "playing_motion", "holding", "running")
            }
        };
        b.phase = phase.into();
        b.metrics["armed"] = json!(armed);
        b.metrics["control_state"] = json!(control_state);
        b.standing = json!({
            "available": true,
            "stage": stand_stage,
            "measured_neutral": matches!(self.stage, ControlStage::PolicyNeutral),
            "reference_frame": if self.is_policy_active() { json!(self.cursor) } else { Value::Null },
            "reason": Value::Null
        });
        if let Some(d) = b.runtime_diagnostics.as_mut() {
            d["runtime_state"] = json!(if b.connected { rt_state } else { "waiting_feedback" });
        }
        let clip = &self.catalog.clips[self.active_clip];
        b.metrics["reference_progress"] = json!({
            "clip_id": clip.name,
            "frame": self.cursor,
            "start": if matches!(self.stage, ControlStage::PolicyStandup) { self.getup_start } else { 0 },
            "end": clip.frames,
            "advancing": self.is_policy_active(),
        });
    }

    fn interrupt(&mut self, b: &mut BackendSnapshot, socket: &Path, source_changed: bool) {
        if self.stage != ControlStage::Disarmed {
            let _ = runtime_stop(socket, "damped");
        }
        if source_changed || self.stage != ControlStage::Disarmed || b.phase == "ready" {
            b.generation = b.generation.saturating_add(1);
        }
        self.reset_disarmed();
        b.latest_inference = None;
        b.metrics["task_id"] = Value::Null;
        b.metrics["task_generation"] = json!(b.generation.to_string());
        b.metrics["task_status"] = json!("interrupted");
        self.sync_ui_state(b);
    }

    fn command(
        &mut self,
        b: &mut BackendSnapshot,
        v: Value,
        socket: &Path,
    ) -> Result<(), String> {
        let cmd: PolicyCommand =
            serde_json::from_value(v.clone()).map_err(|e| format!("invalid_task_command: {e}"))?;
        match cmd {
            PolicyCommand::SelectMotion(id) => {
                let index = self
                    .catalog
                    .clips
                    .iter()
                    .position(|c| c.name == id)
                    .ok_or("unknown_motion_clip")?;
                self.selected = index;
                if self.is_policy_active() {
                    self.active_clip = index;
                    self.cursor = if index == self.getup_idx {
                        self.getup_start
                    } else {
                        0
                    };
                    self.features.reset_alignment();
                    self.stage = if index == self.neutral_idx {
                        ControlStage::PolicyNeutral
                    } else if index == self.getup_idx {
                        ControlStage::PolicyStandup
                    } else {
                        ControlStage::PolicyMotion
                    };
                    b.metrics["task_status"] = json!("playing_motion");
                } else {
                    b.metrics["task_status"] = json!("selected");
                }
                b.task = Some(id);
            }
            PolicyCommand::Prepare { mode } => {
                if mode != Mode::Motion {
                    return Err("human_h1_model_unavailable_for_bumi".into());
                }
                for (key, expected) in [
                    ("model_id", self.model_id.as_str()),
                    ("config_id", self.config_id.as_str()),
                ] {
                    if v["parameters"][key]
                        .as_str()
                        .is_some_and(|id| id != expected)
                    {
                        return Err("model_or_configuration_mismatch".into());
                    }
                }
                if !b.connected {
                    return Err("fresh_feedback_required".into());
                }
                if self.stage == ControlStage::Disarmed {
                    self.stage = ControlStage::ArmedReady;
                }
                b.mode = Some(mode);
                b.metrics["task_status"] = json!("prepared");
            }
            PolicyCommand::PrepareStand => {
                if !b.connected {
                    return Err("fresh_feedback_required".into());
                }
                if self.stage == ControlStage::Disarmed {
                    self.stage = ControlStage::ArmedReady;
                }
                b.metrics["task_status"] = json!("armed_ready");
            }
            PolicyCommand::StandUp => {
                if !b.connected {
                    return Err("fresh_feedback_required".into());
                }
                let was_running = self.is_policy_active();
                self.active_clip = self.getup_idx;
                self.cursor = self.getup_start;
                if was_running {
                    self.features.reset_alignment();
                } else {
                    self.features.reset();
                }
                self.stage = ControlStage::PolicyStandup;
                b.metrics["task_status"] = json!("standup_policy");
            }
            PolicyCommand::StopAndStand => {
                if !b.connected {
                    return Err("fresh_feedback_required".into());
                }
                let was_running = self.is_policy_active();
                self.active_clip = self.neutral_idx;
                self.cursor = 0;
                if was_running {
                    self.features.reset_alignment();
                } else {
                    self.features.reset();
                }
                self.stage = ControlStage::PolicyNeutral;
                b.metrics["task_status"] = json!("neutral_policy");
            }
            PolicyCommand::Start => {
                if !b.connected {
                    return Err("fresh_feedback_required".into());
                }
                let was_running = self.is_policy_active();
                self.active_clip = self.selected;
                self.cursor = if self.selected == self.getup_idx {
                    self.getup_start
                } else {
                    0
                };
                if was_running {
                    self.features.reset_alignment();
                } else {
                    self.features.reset();
                }
                self.stage = if self.selected == self.neutral_idx {
                    ControlStage::PolicyNeutral
                } else if self.selected == self.getup_idx {
                    ControlStage::PolicyStandup
                } else {
                    ControlStage::PolicyMotion
                };
                b.metrics["task_status"] = json!("playing_motion");
            }
            PolicyCommand::Preview => {
                return Err("writable_mode_use_start_or_stand".into());
            }
            PolicyCommand::SwitchMode(mode) => {
                if mode != Mode::Motion {
                    return Err("human_h1_model_unavailable_for_bumi".into());
                }
                b.mode = Some(mode);
                b.metrics["task_status"] = json!("mode_selected");
            }
            PolicyCommand::Cancel | PolicyCommand::Stop => {
                let stop_mode = v["parameters"]["mode"].as_str().unwrap_or("passive");
                let _ = runtime_stop(socket, stop_mode);
                self.reset_disarmed();
                b.metrics["task_status"] = json!("stopped");
                b.metrics["stop_confirmation_basis"] = json!(format!("sdk_{stop_mode}_stop_sent"));
            }
            PolicyCommand::StartCollection { .. } | PolicyCommand::StopCollection => {
                return Err("collection_provider_not_configured".into());
            }
            PolicyCommand::OperatorInput { .. } => {
                return Err("browser_operator_input_removed_use_start_or_stop".into());
            }
        }
        b.generation = b.generation.checked_add(1).ok_or("generation_exhausted")?;
        b.task = Some(self.catalog.clips[self.active_clip].name.clone());
        b.metrics["task_generation"] = json!(b.generation.to_string());
        b.metrics["task_id"] = if self.stage != ControlStage::Disarmed {
            json!(format!(
                "bumi-{}-{}",
                self.catalog.clips[self.active_clip].name, b.generation
            ))
        } else {
            Value::Null
        };
        self.sync_ui_state(b);
        Ok(())
    }
}

pub fn run(c: Config, socket: &Path, shutdown: &AtomicBool) -> Result<(), String> {
    use sha2::{Digest, Sha256};
    let mut model = Model::load(&c)?;
    let (catalog, motions) = load_catalog(&c.catalog_path, &c.catalog_sha256, &model.meta)?;
    let config_digest = format!(
        "{:x}",
        Sha256::digest(serde_json::to_vec(&c).map_err(|e| e.to_string())?)
    );
    let server = RpcServer::bind(socket)?;
    let execution_provider = if model.engine == EngineKind::OnnxCuda {
        "CUDAExecutionProvider"
    } else {
        "CPUExecutionProvider"
    };
    let info = ServiceInfo {
        instance_id: format!("policy-{}-{}", std::process::id(), clock_ns()?),
        pid: std::process::id(),
        engine: model.engine.as_str().into(),
        model_contract: c.model_contract.clone(),
        model_loaded: true,
        warmup_completed: true,
        model_id: Some(c.model_id.clone()),
    };
    fs::create_dir_all(&c.log_dir).map_err(|e| e.to_string())?;
    let mut journal = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(c.log_dir.join(format!("{}.jsonl", info.instance_id)))
        .map_err(|e| e.to_string())?;
    writeln!(
        journal,
        "{}",
        json!({
            "event": "model_ready",
            "engine": model.engine.as_str(),
            "execution_provider": execution_provider,
            "cuda_device_id": if model.engine == EngineKind::OnnxCuda { Some(c.cuda_device_id) } else { None },
            "model_id": c.model_id,
            "model_sha256": c.model_sha256,
            "config_digest": config_digest,
            "catalog_digest": c.catalog_sha256,
            "contract": CONTRACT,
            "motions": catalog.clips.iter().map(|cl| cl.name.as_str()).collect::<Vec<_>>(),
            "runtime_read_only": false
        })
    )
    .map_err(|e| e.to_string())?;

    let config_id = "bumi-40000-cuda-v1".to_string();
    let initial = BackendSnapshot {
        latest_inference: None,
        log_status: json!({"healthy":true,"sample_hz":10}),
        metrics: json!({
            "robot": {"id": "bumi", "label": "Bumi", "joint_count": 21},
            "engine": model.engine.as_str(),
            "execution_provider": execution_provider,
            "preview_tasks": false,
            "joint_names": NATIVE_JOINT_NAMES,
            "policy_to_hardware": NATIVE_TO_HARDWARE,
            "modes": [
                {"id": "motion", "available": true, "reason": null},
                {"id": "human_h1", "available": false, "reason": "human_h1_model_unavailable_for_bumi"}
            ],
            "reference_progress": null,
            "catalog_sha256": c.catalog_sha256,
            "capabilities": {
                "actuation": true,
                "service_management": true,
                "pico": false,
                "recovery": false,
                "motion": true,
                "preview_tasks": false,
                "q1_joint_stop": true,
                "offline_tools": false
            },
            "control_state": "disabled",
            "inference_count": 0,
            "published": 0,
            "armed": false,
            "preview": {"status": "waiting"}
        }),
        standing: json!({"available":true,"stage":"idle","measured_neutral":false,"reference_frame":null,"reason":null}),
        connected: false,
        runtime_read_only: false,
        runtime_diagnostics: Some(json!({
            "execution_scope": {"kind": "operational_sdk"},
            "authority": {"model_writable": true},
            "robot_id": "bumi",
            "runtime_state": "waiting_feedback"
        })),
        execution_available: true,
        phase: "disarmed".into(),
        generation: 0,
        models: vec![CatalogModel {
            id: c.model_id.clone(),
            available: true,
            reason: None,
        }],
        motion_clips: catalog
            .clips
            .iter()
            .map(|v| MotionClip {
                id: v.name.clone(),
                label: v.display_label(),
                available: true,
            })
            .collect(),
        verified_configs: vec![VerifiedConfig {
            id: config_id.clone(),
            model_id: c.model_id.clone(),
            valid: true,
            digest: config_digest,
            reason: Some("bumi_40000_cuda_writable_configuration".into()),
        }],
        selected_model: Some(c.model_id.clone()),
        mode: Some(Mode::Motion),
        config_id: Some(config_id.clone()),
        task: Some(catalog.clips[0].name.clone()),
        source: SourceDiagnostics {
            kind: "hardware".into(),
            connected: false,
            device_id: Some("bumi".into()),
            stream_id: None,
            receive_age_ms: None,
            reasons: vec![],
        },
        blockers: vec![],
    };

    let state = Arc::new(Mutex::new(initial.clone()));
    let worker_state = state.clone();
    let stop = Arc::new(AtomicBool::new(false));
    let worker_stop = stop.clone();
    let (calls, rx) = std::sync::mpsc::sync_channel::<Call>(8);
    let rt_sock = c.runtime_socket.clone();
    let model_id_clone = c.model_id.clone();

    let neutral_idx = catalog
        .clips
        .iter()
        .position(|cl| cl.kind.as_deref() == Some("static_neutral") || cl.name == "neutral")
        .ok_or("bumi_neutral_clip_missing")?;
    let getup_idx = catalog
        .clips
        .iter()
        .position(|cl| cl.kind.as_deref() == Some("half_squat_getup"))
        .ok_or("bumi_half_squat_getup_clip_missing")?;
    let getup_start = catalog.clips[getup_idx].start_frame.unwrap_or(100);
    let getup_hold = catalog.clips[getup_idx].hold_frame.unwrap_or(152);

    let worker = thread::spawn(move || {
        let mut b = initial;
        let mut tasks = Tasks {
            catalog,
            motions,
            selected: 0,
            active_clip: neutral_idx,
            neutral_idx,
            getup_idx,
            getup_start,
            getup_hold,
            cursor: 0,
            stage: ControlStage::Disarmed,
            features: Features::default(),
            model_id: model_id_clone,
            config_id,
        };
        let mut seq = 0u64;
        let mut last_feedback = 0u64;
        let mut session = String::new();
        let mut logged_at = 0u64;
        let mut next = Instant::now();
        let mut timings = std::collections::VecDeque::<(u64, f64)>::new();

        while !worker_stop.load(Ordering::Acquire) {
            match rx.recv_timeout(next.saturating_duration_since(Instant::now())) {
                Ok(call) => {
                    let before = b.generation;
                    let result = if call.received.elapsed() > Duration::from_millis(250) {
                        Err("task_command_expired".into())
                    } else if call.generation != b.generation {
                        Err("stale_control_generation".into())
                    } else {
                        let now = clock_ns().unwrap_or(0);
                        b.connected = b.metrics["feedback_received_at_ns"]
                            .as_str()
                            .and_then(|v| v.parse::<u64>().ok())
                            .is_some_and(|t| now >= t && now - t <= 150_000_000);
                        tasks.command(&mut b, call.command.clone(), &rt_sock)
                    };
                    let _ = writeln!(
                        journal,
                        "{}",
                        json!({
                            "event": "operator_command_result",
                            "request_id": call.request_id,
                            "command": call.command,
                            "requested_generation": call.generation,
                            "before_generation": before,
                            "generation": b.generation,
                            "task_id": b.metrics["task_id"],
                            "result": result.as_ref().err()
                        })
                    );
                    *worker_state.lock().unwrap() = b.clone();
                    let _ = call.reply.send(result.and_then(|_| envelope(b.clone())));
                    continue;
                }
                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => break,
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
            }
            next = Instant::now() + Duration::from_millis(20);
            let result = (|| -> Result<(), String> {
                let snapshot = runtime_snapshot(&rt_sock)?;
                let f = snapshot.fresh_feedback(clock_ns()?)?;

                b.connected = true;
                b.source.connected = true;
                b.source.stream_id = Some(snapshot.runtime_session.clone());
                b.runtime_read_only = snapshot.runtime_read_only;
                b.execution_available = snapshot.execution_available && !snapshot.runtime_read_only;
                b.metrics["published"] = json!(snapshot.published);
                b.metrics["feedback_received_at_ns"] = json!(f.received_at_ns.to_string());
                b.metrics["feedback"] =
                    serde_json::to_value(&snapshot).map_err(|e| e.to_string())?;

                if session != snapshot.runtime_session {
                    if !session.is_empty() {
                        tasks.interrupt(&mut b, &rt_sock, true);
                    }
                    session = snapshot.runtime_session.clone();
                    last_feedback = 0;
                    tasks.features.reset();
                }
                if let Some(d) = b.runtime_diagnostics.as_mut() {
                    d["execution_identity"] = json!({
                        "runtime_session": session,
                        "highest_control_epoch": b.generation,
                        "active_control_epoch": if tasks.stage != ControlStage::Disarmed { Some(b.generation) } else { None }
                    });
                }

                let new_fb = f.sequence != last_feedback;
                if new_fb {
                    last_feedback = f.sequence;
                }
                let clip_idx = tasks.active_clip;
                let frame = tasks.cursor;
                let hold_clamp = matches!(
                    tasks.stage,
                    ControlStage::PolicyNeutral | ControlStage::Disarmed | ControlStage::ArmedReady
                );
                let (obs_hist, goal, ref_fb) = tasks.features.build(
                    f,
                    &tasks.motions[clip_idx],
                    frame,
                    hold_clamp,
                    &model.meta,
                )?;
                let started = clock_ns()?;
                let raw = model.infer(&obs_hist, &goal, &ref_fb)?;
                let completed = clock_ns()?;
                f.validate(completed)?;
                tasks.features.previous = raw;
                seq += 1;
                let (q_meas, _, _, _) = measured_native(f);
                let policy_target = model.meta.action_to_native(&raw, &q_meas);

                // Every active stage (StandUp, StopAndStand/Neutral, PlayMotion) publishes
                // 100% closed-loop CUDA motion.onnx policy targets to LowController at 50 Hz.
                let mut published_now = false;
                let mut sent_target: Option<[f32; 21]> = None;
                match tasks.stage {
                    ControlStage::Disarmed | ControlStage::ArmedReady => {}
                    ControlStage::PolicyStandup => {
                        let pub_cnt = runtime_set_joint(
                            &rt_sock,
                            &policy_target,
                            &model.meta.kp,
                            &model.meta.kd,
                        )?;
                        b.metrics["published"] = json!(pub_cnt);
                        published_now = true;
                        sent_target = Some(policy_target);
                        if tasks.cursor + 1 >= tasks.getup_hold
                            || tasks.cursor + 1 >= tasks.catalog.clips[tasks.getup_idx].frames
                        {
                            tasks.active_clip = tasks.neutral_idx;
                            tasks.cursor = 0;
                            tasks.features.reset_alignment();
                            tasks.stage = ControlStage::PolicyNeutral;
                        } else {
                            tasks.cursor += 1;
                        }
                    }
                    ControlStage::PolicyNeutral => {
                        let pub_cnt = runtime_set_joint(
                            &rt_sock,
                            &policy_target,
                            &model.meta.kp,
                            &model.meta.kd,
                        )?;
                        b.metrics["published"] = json!(pub_cnt);
                        published_now = true;
                        sent_target = Some(policy_target);
                        let last = tasks.catalog.clips[tasks.neutral_idx].frames.saturating_sub(1);
                        if tasks.cursor < last {
                            tasks.cursor += 1;
                        }
                    }
                    ControlStage::PolicyMotion => {
                        let pub_cnt = runtime_set_joint(
                            &rt_sock,
                            &policy_target,
                            &model.meta.kp,
                            &model.meta.kd,
                        )?;
                        b.metrics["published"] = json!(pub_cnt);
                        published_now = true;
                        sent_target = Some(policy_target);
                        if tasks.cursor + 1 >= tasks.catalog.clips[tasks.active_clip].frames {
                            tasks.active_clip = tasks.neutral_idx;
                            tasks.cursor = 0;
                            tasks.features.reset_alignment();
                            tasks.stage = ControlStage::PolicyNeutral;
                        } else {
                            tasks.cursor += 1;
                        }
                    }
                }

                tasks.sync_ui_state(&mut b);
                let duration = (completed - started) as f64 / 1e6;
                timings.push_back((completed, duration));
                while timings.len() > 250 {
                    timings.pop_front();
                }
                let mut sorted: Vec<f64> = timings.iter().map(|t| t.1).collect();
                sorted.sort_by(f64::total_cmp);
                let hz = timings
                    .front()
                    .and_then(|first| completed.checked_sub(first.0))
                    .filter(|span| *span > 0)
                    .map(|span| (timings.len() - 1) as f64 * 1e9 / span as f64);

                let inference = json!({
                    "preview_mode": !published_now,
                    "mode": "motion",
                    "status": "complete",
                    "model_role": "motion",
                    "model_artifact": c.model_sha256,
                    "started_at_ns": started.to_string(),
                    "completed_at_ns": completed.to_string(),
                    "inference_ms": duration,
                    "observation_age_ms": (completed.saturating_sub(f.received_at_ns)) as f64 / 1e6,
                    "input_shapes": {"obs_history": [1, 930], "goal_motion": [1, 670], "ref_feedback": [1, 160]},
                    "output_name": "action_motion",
                    "output_shape": [1, 29],
                    "raw_actions": raw,
                    "native_goal_rad": policy_target,
                    "native_published_rad": sent_target,
                    "reference_frame": frame,
                    "clip_id": tasks.catalog.clips[clip_idx].name,
                    "published": published_now,
                    "trace": {
                        "runtime_session": session,
                        "task_id": b.metrics["task_id"],
                        "task_generation": b.generation.to_string(),
                        "inference_sequence": seq.to_string(),
                        "feedback_sequence": f.sequence.to_string()
                    }
                });
                if completed.saturating_sub(logged_at) >= 100_000_000 {
                    let _ = writeln!(
                        journal,
                        "{}",
                        json!({"event":"inference","stage":b.metrics["control_state"],"inference":inference})
                    );
                    logged_at = completed;
                }
                b.latest_inference = Some(inference);
                b.metrics["inference_count"] = json!(seq);
                b.metrics["preview"] = json!({
                    "status": "running",
                    "input_source": "hardware_feedback_reference",
                    "sequence": seq,
                    "inference_ms": duration,
                    "observed_hz": hz,
                    "p99_ms": sorted[(sorted.len() * 99 / 100).min(sorted.len() - 1)],
                    "over_20ms": timings.iter().filter(|t| t.1 > 20.).count(),
                    "window_samples": timings.len()
                });
                b.blockers.clear();
                Ok(())
            })();
            if let Err(error) = result {
                let now = clock_ns().unwrap_or(0);
                let fresh = b.metrics["feedback_received_at_ns"]
                    .as_str()
                    .and_then(|v| v.parse::<u64>().ok())
                    .is_some_and(|t| now >= t && now - t <= 150_000_000);
                b.connected = fresh;
                b.source.connected = fresh;
                b.latest_inference = None;
                b.metrics["preview"] = json!({"status":"blocked","error":error});
                tasks.interrupt(&mut b, &rt_sock, false);
                b.phase = "fault".into();
                b.blockers = vec![error];
            } else if b.phase == "fault" {
                b.phase = "disarmed".into();
                b.blockers.clear();
            }
            *worker_state.lock().unwrap() = b.clone();
        }
        let _ = runtime_stop(&rt_sock, "damped");
    });

    server.serve(
        Arc::new(Controller {
            state,
            calls,
            stop,
            worker: Mutex::new(Some(worker)),
        }),
        info,
        shutdown,
    )
}

use crate::audit::recorder::AuditRecorder;
use crate::config::AgentConfig;
use crate::executor::control_core_client::ControlCoreClient;
use crate::runtime::events::{now_unix_ms, Priority, UiEvent};
use crate::runtime::queues::DualQueueBus;
use edge_core::x2::{X2Mode, X2ModeRequest, X2UpperBodyPreset, X2UpperBodyTargetRequest};
use serde_json::{json, Value};
use std::{
    path::{Path, PathBuf},
    process::Stdio,
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::process::Command;
use tokio::sync::{broadcast, Mutex, RwLock};
use tokio::task::JoinHandle;

pub struct ActionExecutor {
    bus: Arc<DualQueueBus>,
    cc: Arc<ControlCoreClient>,
    config: Arc<RwLock<AgentConfig>>,
    audit: Arc<AuditRecorder>,
    ui_tx: broadcast::Sender<UiEvent>,
    work_root: PathBuf,
    active_handles: Mutex<Vec<(String, JoinHandle<()>)>>,
}

impl ActionExecutor {
    pub fn new(
        bus: Arc<DualQueueBus>,
        cc: Arc<ControlCoreClient>,
        config: Arc<RwLock<AgentConfig>>,
        audit: Arc<AuditRecorder>,
        ui_tx: broadcast::Sender<UiEvent>,
        work_root: PathBuf,
    ) -> Self {
        Self {
            bus,
            cc,
            config,
            audit,
            ui_tx,
            work_root,
            active_handles: Mutex::new(Vec::new()),
        }
    }

    pub fn control_core(&self) -> &ControlCoreClient {
        &self.cc
    }

    pub fn emit(&self, event: &str, data: Value) {
        let _ = self.ui_tx.send(UiEvent {
            event: event.to_string(),
            ts_ms: now_unix_ms(),
            data,
        });
    }

    pub async fn cancel_active_action(&self, reason: &str) -> Result<(), String> {
        self.cancel_active_actions_except(reason, None).await
    }

    /// Abort active background tool handles, optionally excluding the currently executing `call_id`
    /// (CRITICAL for the `robot_stop` tool so it does not abort its own Tokio task before emitting
    /// `tool_call_result` and returning control to `agent_loop`!).
    async fn cancel_active_actions_except(
        &self,
        reason: &str,
        exclude_call_id: Option<&str>,
    ) -> Result<(), String> {
        let handles_to_abort: Vec<JoinHandle<()>> = {
            let mut guard = self.active_handles.lock().await;
            let mut keep = Vec::new();
            let mut abort_list = Vec::new();
            for (cid, h) in std::mem::take(&mut *guard) {
                if exclude_call_id.is_some_and(|ex| ex == cid) {
                    keep.push((cid, h));
                } else {
                    abort_list.push(h);
                }
            }
            *guard = keep;
            abort_list
        };
        let aborted = handles_to_abort.len();
        for h in handles_to_abort {
            h.abort();
        }
        self.audit.record(
            "action_cancelled",
            None,
            json!({ "reason": reason, "aborted_tools": aborted, "excluded_call_id": exclude_call_id }),
        );
        Ok(())
    }

    pub async fn emergency_stop(&self, reason: &str) -> Result<Value, String> {
        self.emergency_stop_inner(reason, None).await
    }

    async fn emergency_stop_inner(
        &self,
        reason: &str,
        exclude_call_id: Option<&str>,
    ) -> Result<Value, String> {
        let _ = self.cancel_active_actions_except(reason, exclude_call_id).await;
        let req_id = format!("agent-stop-{:08x}", rand::random::<u32>());
        let res = self.cc.stop(&req_id, reason).await;
        self.audit.record(
            "emergency_stop",
            None,
            json!({ "request_id": req_id, "reason": reason, "ok": res.is_ok(), "error": res.as_ref().err() }),
        );
        self.emit(
            "manipulation_op",
            json!({
                "stage": "stopped",
                "api": "POST /v1/stop",
                "semantic_state": "emergency_stop",
                "reason": reason,
            }),
        );
        self.emit(
            "locomotion_op",
            json!({
                "api": "POST /v1/stop",
                "primitive": "emergency_stop",
                "status": "stopped",
                "reason": reason,
            }),
        );
        res
    }

    pub async fn spawn_tool(
        self: &Arc<Self>,
        call_id: String,
        tool_name: String,
        args: Value,
        task_id: Option<String>,
        dry_run: bool,
        model_id: Option<String>,
        expected_epoch: u64,
    ) {
        if self.bus.current_epoch() != expected_epoch {
            return;
        }
        let this = Arc::clone(self);
        let call_id_key = call_id.clone();
        let handle = tokio::spawn(async move {
            if this.bus.current_epoch() != expected_epoch {
                return;
            }
            let started = Instant::now();
            this.emit(
                "tool_call_start",
                json!({
                    "task_id": task_id,
                    "call_id": call_id,
                    "tool": tool_name,
                    "args": args,
                    "dry_run": dry_run,
                }),
            );
            this.audit.record(
                "tool_call_start",
                task_id.as_deref(),
                json!({ "call_id": call_id, "tool": tool_name, "args": args, "dry_run": dry_run }),
            );

            let res = this
                .run_tool(&tool_name, &args, &call_id, task_id.as_deref(), dry_run, model_id.as_deref())
                .await;
            // Drop stale tool result if an interrupt preempted this run_epoch while running
            if this.bus.current_epoch() != expected_epoch {
                return;
            }
            let duration_ms = started.elapsed().as_millis() as u64;
            let (status, result_val) = match res {
                Ok(v) => {
                    let ok = v["ok"].as_bool().unwrap_or(true);
                    (if ok { "ok" } else { "error" }, v)
                }
                Err(err) => ("error", json!({ "ok": false, "error": err })),
            };

            this.emit(
                "tool_call_result",
                json!({
                    "task_id": task_id,
                    "call_id": call_id,
                    "tool": tool_name,
                    "status": status,
                    "duration_ms": duration_ms,
                    "args": args,
                    "result": result_val,
                }),
            );
            this.audit.record(
                "tool_call_result",
                task_id.as_deref(),
                json!({ "call_id": call_id, "tool": tool_name, "status": status, "duration_ms": duration_ms, "result": result_val }),
            );

            let _ = this
                .bus
                .push_message_if_epoch(
                    Priority::P1ActionFeedback,
                    expected_epoch,
                    "action_result",
                    json!({
                        "tool": tool_name,
                        "call_id": call_id,
                        "status": status,
                        "duration_ms": duration_ms,
                        "result": result_val,
                    }),
                    task_id,
                )
                .await;
        });

        let mut guard = self.active_handles.lock().await;
        guard.retain(|(_, h)| !h.is_finished());
        guard.push((call_id_key, handle));
    }

    async fn ensure_upper_body_mode(&self) -> Result<(), String> {
        let tel = self.cc.get_telemetry().await?;
        let state = tel["runtime"]["state"].as_str().unwrap_or("");
        let mc = tel["mc"]["action_desc"].as_str().unwrap_or("");
        if state == "upper_body_active" || mc == "UPPERBODY_REMOTE_SPLIT" {
            return Ok(());
        }
        let req = X2ModeRequest {
            request_id: format!("mode_{:08x}", rand::random::<u32>()),
            mode: X2Mode::UpperBody,
        };
        self.cc.set_mode(&req).await?;
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(150)).await;
            if let Ok(t) = self.cc.get_telemetry().await {
                let st = t["runtime"]["state"].as_str().unwrap_or("");
                let desc = t["mc"]["action_desc"].as_str().unwrap_or("");
                if st == "upper_body_active" || desc == "UPPERBODY_REMOTE_SPLIT" {
                    return Ok(());
                }
                if st == "fault_blocked" || st == "stopping_to_stand" {
                    return Err(format!("mode_switch_aborted:{st}"));
                }
            }
        }
        Err("mode_switch_timeout:upper_body".into())
    }

    async fn check_writable_or_dry_run(&self, requested_dry_run: bool) -> Result<bool, String> {
        let caps = self.cc.get_capabilities().await?;
        let backend_ro = caps["runtime_read_only"].as_bool().unwrap_or(true);
        if requested_dry_run {
            return Ok(true);
        }
        if backend_ro {
            return Err("preflight_refused:runtime_read_only (请开启 Dry-Run 演练或在设备启用可写权限)".into());
        }
        if !caps["runtime_connected"].as_bool().unwrap_or(false)
            || !caps["execution_available"].as_bool().unwrap_or(false)
        {
            return Err(format!("preflight_blocked:blockers={}", caps["blockers"]));
        }
        Ok(false)
    }

    async fn run_tool(
        &self,
        name: &str,
        args: &Value,
        call_id: &str,
        task_id: Option<&str>,
        dry_run: bool,
        model_id: Option<&str>,
    ) -> Result<Value, String> {
        match name {
            "x2_get_robot_state" => {
                let caps = self.cc.get_capabilities().await?;
                let tel = self.cc.get_telemetry().await?;
                let claws: Vec<Value> = tel["joints"]
                    .as_array()
                    .map(|arr| {
                        arr.iter()
                            .filter(|j| {
                                j["group"].as_str() == Some("hand")
                                    || j["name"].as_str().is_some_and(|n| n.contains("claw"))
                            })
                            .cloned()
                            .collect()
                    })
                    .unwrap_or_default();
                let arms_brief: Vec<Value> = tel["joints"]
                    .as_array()
                    .map(|arr| {
                        arr.iter()
                            .filter(|j| j["group"].as_str() == Some("arm"))
                            .map(|j| json!({ "name": j["name"], "feedback": j["feedback"], "stale": j["stale"] }))
                            .collect()
                    })
                    .unwrap_or_default();
                Ok(json!({
                    "ok": true,
                    "runtime_connected": caps["runtime_connected"],
                    "runtime_read_only": caps["runtime_read_only"],
                    "execution_available": caps["execution_available"],
                    "blockers": caps["blockers"],
                    "runtime_state": tel["runtime"]["state"],
                    "mc_action": tel["mc"]["action_desc"],
                    "claws": claws,
                    "arms": arms_brief,
                }))
            }

            "robot_stop" => {
                let reason = args["reason"].as_str().unwrap_or("agent_tool_stop");
                let res = self.emergency_stop_inner(reason, Some(call_id)).await?;
                Ok(json!({ "ok": true, "stopped": true, "receipt": res }))
            }

            "x2_set_mode" => {
                let mode_str = args["mode"].as_str().unwrap_or("stand");
                let mode = match mode_str {
                    "stand" => X2Mode::Stand,
                    "upper_body" => X2Mode::UpperBody,
                    "head_only" => X2Mode::HeadOnly,
                    other => return Err(format!("invalid_mode:{other}")),
                };
                if self.check_writable_or_dry_run(dry_run).await? {
                    return Ok(json!({ "ok": true, "dry_run": true, "executed": false, "mode": mode_str }));
                }
                let req = X2ModeRequest {
                    request_id: format!("mode_{:08x}", rand::random::<u32>()),
                    mode,
                };
                let receipt = self.cc.set_mode(&req).await?;
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "generation": receipt["generation"],
                        "api": "POST /v1/x2/mode",
                        "stage": format!("mode_{mode_str}"),
                        "semantic_state": "mode_switched",
                    }),
                );
                Ok(json!({ "ok": true, "executed": true, "mode": mode_str, "receipt": receipt }))
            }

            "x2_upper_body_preset" => {
                let preset_str = args["preset"].as_str().unwrap_or("hold");
                let preset = match preset_str {
                    "hold" => X2UpperBodyPreset::Hold,
                    "stow" => X2UpperBodyPreset::Stow,
                    "ready_pick" => X2UpperBodyPreset::ReadyPick,
                    other => return Err(format!("invalid_preset:{other}")),
                };
                if self.check_writable_or_dry_run(dry_run).await? {
                    self.emit(
                        "manipulation_op",
                        json!({
                            "task_id": task_id,
                            "call_id": call_id,
                            "arm": "both",
                            "api": "POST /v1/x2/upper_body/target (dry-run)",
                            "stage": format!("preset_{preset_str}"),
                            "semantic_state": "dry_run_preview",
                        }),
                    );
                    return Ok(json!({ "ok": true, "dry_run": true, "executed": false, "preset": preset_str }));
                }
                self.ensure_upper_body_mode().await?;
                let open_for_ready = if matches!(preset, X2UpperBodyPreset::ReadyPick) {
                    Some(1.0)
                } else {
                    None
                };
                let req = X2UpperBodyTargetRequest {
                    request_id: format!("ub_{:08x}", rand::random::<u32>()),
                    arm_pos: None,
                    head_pos: None,
                    left_claw: open_for_ready,
                    right_claw: open_for_ready,
                    preset: Some(preset),
                    max_vel_rad_s: Some(0.5),
                };
                let receipt = self.cc.send_upper_body_target(&req).await?;
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "generation": receipt["generation"],
                        "arm": "both",
                        "api": "POST /v1/x2/upper_body/target",
                        "stage": if preset_str == "stow" { "retracted" } else { "positioned" },
                        "preset": preset_str,
                        "semantic_state": "accepted_by_control_core",
                    }),
                );
                Ok(json!({ "ok": true, "executed": true, "preset": preset_str, "receipt": receipt }))
            }

            "x2_hand_claw_control" => {
                let left = args["left_claw"].as_f64();
                let right = args["right_claw"].as_f64();
                if left.is_none() && right.is_none() {
                    return Err("left_claw or right_claw is required".into());
                }
                let side = match (left, right) {
                    (Some(_), Some(_)) => "both",
                    (Some(_), None) => "left",
                    (None, Some(_)) => "right",
                    (None, None) => "none",
                };
                let req = X2UpperBodyTargetRequest {
                    request_id: format!("claw_{:08x}", rand::random::<u32>()),
                    arm_pos: None,
                    head_pos: None,
                    left_claw: left,
                    right_claw: right,
                    preset: None,
                    max_vel_rad_s: None,
                };
                req.validate()?;
                if self.check_writable_or_dry_run(dry_run).await? {
                    self.emit(
                        "manipulation_op",
                        json!({
                            "task_id": task_id,
                            "call_id": call_id,
                            "arm": side,
                            "api": "POST /v1/x2/upper_body/target (dry-run)",
                            "stage": "closing_claw",
                            "semantic_state": "dry_run_preview",
                            "claw": { "side": side, "requested": right.or(left), "feedback": null },
                        }),
                    );
                    return Ok(json!({
                        "ok": true, "dry_run": true, "executed": false,
                        "left_claw": left, "right_claw": right
                    }));
                }
                self.ensure_upper_body_mode().await?;
                let receipt = self.cc.send_upper_body_target(&req).await?;
                // Poll until OmniPicker claw actually settles (reached target or mechanically stopped on object),
                // avoiding premature mid-stroke readings (~0.53) that falsely look like a grasp.
                let poll_start = Instant::now();
                tokio::time::sleep(Duration::from_millis(350)).await;
                let target_name = if side == "left" {
                    "left_claw_joint"
                } else {
                    "right_claw_joint"
                };
                let target_req = if side == "left" { left } else { right };
                let mut fb_val: Option<f64> = None;
                let mut prev_fb: Option<f64> = None;
                let mut stable_ticks: u32 = 0;
                let mut settled = false;
                while poll_start.elapsed() < Duration::from_millis(1450) {
                    if let Ok(t) = self.cc.get_telemetry().await {
                        fb_val = t["joints"]
                            .as_array()
                            .and_then(|arr| {
                                arr.iter()
                                    .find(|j| j["name"].as_str() == Some(target_name))
                                    .and_then(|j| j["feedback"].as_f64())
                            });
                    }
                    if let (Some(cur), Some(req_v)) = (fb_val, target_req) {
                        if (cur - req_v).abs() <= 0.03 {
                            settled = true;
                            break;
                        }
                    }
                    if let (Some(cur), Some(prev)) = (fb_val, prev_fb) {
                        if (cur - prev).abs() <= 0.008 {
                            stable_ticks += 1;
                            if stable_ticks >= 2 {
                                settled = true;
                                break;
                            }
                        } else {
                            stable_ticks = 0;
                        }
                    }
                    prev_fb = fb_val;
                    tokio::time::sleep(Duration::from_millis(120)).await;
                }
                let wait_ms = poll_start.elapsed().as_millis() as u64;
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "generation": receipt["generation"],
                        "arm": side,
                        "api": "POST /v1/x2/upper_body/target",
                        "stage": "closing_claw",
                        "semantic_state": "executing_hardware_feedback",
                        "claw": {
                            "side": side,
                            "requested": right.or(left),
                            "feedback": fb_val,
                            "left_requested": left,
                            "right_requested": right,
                            "settled": settled,
                            "wait_ms": wait_ms,
                        },
                        "wrist_preview_url": format!("/v1/x2/vision/wrist_{}_rgb/frame.jpg", if side == "left" { "left" } else { "right" }),
                    }),
                );
                Ok(json!({
                    "ok": true,
                    "executed": true,
                    "left_claw": left,
                    "right_claw": right,
                    "claw_feedback": fb_val,
                    "settled": settled,
                    "wait_ms": wait_ms,
                    "generation": receipt["generation"],
                }))
            }

            "x2_head_look" => {
                let yaw = args["yaw_rad"].as_f64().unwrap_or(0.0).clamp(-0.366, 0.366);
                let pitch = args["pitch_rad"].as_f64().unwrap_or(0.0).clamp(-0.3838, 0.3838);
                let req = X2UpperBodyTargetRequest {
                    request_id: format!("head_{:08x}", rand::random::<u32>()),
                    arm_pos: None,
                    head_pos: Some([yaw, pitch]),
                    left_claw: None,
                    right_claw: None,
                    preset: None,
                    max_vel_rad_s: None,
                };
                req.validate()?;
                if self.check_writable_or_dry_run(dry_run).await? {
                    return Ok(json!({ "ok": true, "dry_run": true, "executed": false, "head_pos": [yaw, pitch] }));
                }
                self.ensure_upper_body_mode().await?;
                let receipt = self.cc.send_upper_body_target(&req).await?;
                tokio::time::sleep(Duration::from_millis(650)).await;
                let (head_fb, yaw_fb, pitch_fb) = match self.cc.get_telemetry().await.ok() {
                    Some(t) => {
                        let find = |n: &str| {
                            t["joints"]
                                .as_array()
                                .and_then(|arr| arr.iter().find(|j| j["name"].as_str() == Some(n)))
                                .and_then(|j| j["feedback"].as_f64())
                        };
                        let y = find("head_yaw_joint");
                        let p = find("head_pitch_joint");
                        (
                            Some(json!({ "head_yaw_rad": y, "head_pitch_rad": p })),
                            y,
                            p,
                        )
                    }
                    None => (None, None, None),
                };
                let yaw_err = yaw_fb.map(|y| (y - yaw).abs()).unwrap_or(0.0);
                let pitch_err = pitch_fb.map(|p| (p - pitch).abs()).unwrap_or(0.0);
                let moved_ok = yaw_err <= 0.08 && pitch_err <= 0.08;
                if !moved_ok {
                    return Ok(json!({
                        "ok": false,
                        "executed": false,
                        "error": "head_look_ignored_in_upper_body_mode",
                        "requested_head_pos": [yaw, pitch],
                        "head_feedback": head_fb,
                        "yaw_err_rad": (yaw_err * 1000.0).round() / 1000.0,
                        "pitch_err_rad": (pitch_err * 1000.0).round() / 1000.0,
                        "suggestion": "当前 UPPERBODY_REMOTE_SPLIT 模式下固件会忽略头部转动指令，头未实际移动。无需重复调用 x2_head_look，可直接利用 stereo_left 与 stereo_right 的广角双目画面进行双视角三角测量定位。",
                        "receipt": receipt,
                    }));
                }
                Ok(json!({
                    "ok": true,
                    "executed": true,
                    "requested_head_pos": [yaw, pitch],
                    "head_feedback": head_fb,
                    "receipt": receipt,
                }))
            }

            "x2_arm_gesture" => {
                let gesture = args["gesture"]
                    .as_str()
                    .ok_or("gesture is required")?;
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/run_grasp.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    "gesture".into(),
                    "--gesture".into(),
                    gesture.to_string(),
                ];
                if let Some(v) = args["max_vel_rad_s"].as_f64() {
                    cmd_args.push("--max-vel".into());
                    cmd_args.push(format!("{:.3}", v.clamp(0.1, 1.0)));
                }
                let eff_dry = self.effective_dry_run(dry_run).await;
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "arm": if gesture.contains("left") { "left" } else if gesture.contains("right") { "right" } else { "both" },
                        "api": "POST /v1/skills/manipulation/sequence",
                        "stage": "executing_gesture",
                        "gesture": gesture,
                        "semantic_state": if eff_dry { "dry_run_preview" } else { "executing_hardware_feedback" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit_manipulation_result(task_id, call_id, &out);
                Ok(out)
            }

            "x2_arm_reach_pose" => {
                let arm = args["arm"].as_str().unwrap_or("right");
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/run_grasp.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    "reach".into(),
                    "--arm".into(),
                    arm.to_string(),
                ];
                if let Some(pt) = args["point_base"].as_array().filter(|a| a.len() == 3) {
                    cmd_args.push("--point-base".into());
                    for v in pt {
                        cmd_args.push(v.as_f64().unwrap_or(0.0).to_string());
                    }
                } else if let Some(d) = args["delta_base"].as_array().filter(|a| a.len() == 3) {
                    cmd_args.push("--delta-base".into());
                    for v in d {
                        cmd_args.push(v.as_f64().unwrap_or(0.0).to_string());
                    }
                } else {
                    return Err("point_base or delta_base [x,y,z] is required".into());
                }
                if let Some(vp) = args["via_points_base"].as_array().filter(|a| !a.is_empty()) {
                    cmd_args.push("--via-points-json".into());
                    cmd_args.push(Value::Array(vp.clone()).to_string());
                }
                if let Some(c) = args["claw"].as_f64() {
                    cmd_args.push("--claw".into());
                    cmd_args.push(format!("{:.3}", c.clamp(0.0, 1.0)));
                }
                if let Some(v) = args["max_vel_rad_s"].as_f64() {
                    cmd_args.push("--max-vel".into());
                    cmd_args.push(format!("{:.3}", v.clamp(0.1, 1.0)));
                }
                let eff_dry = self.effective_dry_run(dry_run).await;
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "arm": arm,
                        "api": "POST /v1/skills/manipulation/sequence",
                        "stage": "ik_solving",
                        "semantic_state": if eff_dry { "dry_run_preview" } else { "executing_hardware_feedback" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit_manipulation_result(task_id, call_id, &out);
                Ok(out)
            }

            "x2_inspect_camera" => {
                let camera = args["camera"].as_str().unwrap_or("rgbd_rgb").trim();
                let grid = args["grid"].as_bool().unwrap_or(true);
                let profile = match args["profile"].as_str().unwrap_or("roi_hd").trim() {
                    "default" => "default",
                    _ => "roi_hd",
                };
                let frame = self
                    .cc
                    .get_duplex_frame_jpeg(profile, "single", camera, grid, 82)
                    .await?;
                Ok(json!({
                    "ok": true,
                    "camera": camera,
                    "profile": profile,
                    "width": frame.width,
                    "height": frame.height,
                    "age_ms": frame.age_ms,
                    "coord_grid": grid,
                    "bytes": frame.jpeg.len(),
                    "note": "已获取单路高清全幅画面（0..1000 坐标对应本相机全画幅），可直接基于该画面读取坐标或继续规划。"
                }))
            }

            "x2_observe_scene" => {
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/scene_observe.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                ];
                if let Some(t) = args["target"].as_str().map(str::trim).filter(|s| !s.is_empty()) {
                    cmd_args.push("--target".into());
                    cmd_args.push(t.to_string());
                }
                let vlm_env = self.vision_env(model_id).await;
                self.run_python_json(&cmd_args, vlm_env.as_ref()).await
            }

            "x2_reset_neutral_stand" => {
                if self.check_writable_or_dry_run(dry_run).await? {
                    return Ok(json!({ "ok": true, "dry_run": true, "executed": false, "note": "dry_run preview: neutral_stand" }));
                }
                let res = self.cc.neutral_stand().await?;
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "arm": "both",
                        "api": "POST /v1/x2/neutral_stand",
                        "stage": "retracted",
                        "semantic_state": "neutral_stand_completed",
                    }),
                );
                Ok(res)
            }

            "x2_calibrate_cameras" => self.run_calibration(args, dry_run).await,

            "x2_ik_locate_target" => {
                let target = args["target"].as_str().ok_or("target is required")?;
                let camera = args["camera"].as_str().unwrap_or("rgbd_rgb");
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/vision_locate.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--target".into(),
                    target.to_string(),
                    "--camera".into(),
                    camera.to_string(),
                ];
                let mut has_direct_coords = false;
                if let Some(pt) = args["norm1000_point"].as_array().filter(|a| a.len() == 2) {
                    if let (Some(u), Some(v)) = (pt[0].as_f64(), pt[1].as_f64()) {
                        cmd_args.push("--norm1000-point".into());
                        cmd_args.push(format!("{u:.1}"));
                        cmd_args.push(format!("{v:.1}"));
                        has_direct_coords = true;
                    }
                }
                if let Some(bb) = args["norm1000_bbox"].as_array().filter(|a| a.len() == 4) {
                    if let (Some(x1), Some(y1), Some(x2), Some(y2)) = (
                        bb[0].as_f64(),
                        bb[1].as_f64(),
                        bb[2].as_f64(),
                        bb[3].as_f64(),
                    ) {
                        cmd_args.push("--norm1000-bbox".into());
                        cmd_args.push(format!("{x1:.1}"));
                        cmd_args.push(format!("{y1:.1}"));
                        cmd_args.push(format!("{x2:.1}"));
                        cmd_args.push(format!("{y2:.1}"));
                        has_direct_coords = true;
                    }
                }
                if let Some(px) = args["pixel"].as_array().filter(|a| a.len() == 2) {
                    cmd_args.push("--pixel".into());
                    cmd_args.push(px[0].as_i64().unwrap_or(0).to_string());
                    cmd_args.push(px[1].as_i64().unwrap_or(0).to_string());
                    has_direct_coords = true;
                }
                let vlm_env = if has_direct_coords {
                    None
                } else {
                    self.vision_env(model_id).await
                };
                self.run_python_json(&cmd_args, vlm_env.as_ref()).await
            }

            "x2_ik_run_grasp" => {
                let stage = args["stage"].as_str().unwrap_or("full");
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/run_grasp.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    "grasp".into(),
                    "--stage".into(),
                    stage.to_string(),
                ];
                if let Some(pt) = args["point_base"].as_array().filter(|a| a.len() == 3) {
                    cmd_args.push("--point-base".into());
                    for v in pt {
                        cmd_args.push(v.as_f64().unwrap_or(0.0).to_string());
                    }
                } else if let Some(t) = args["target"].as_str() {
                    cmd_args.push("--target".into());
                    cmd_args.push(t.to_string());
                } else if stage != "close_lift" {
                    return Err("target or point_base is required".into());
                }
                if let Some(arm) = args["arm"].as_str() {
                    cmd_args.push("--arm".into());
                    cmd_args.push(arm.to_string());
                }
                if let Some(app) = args["approach"].as_str() {
                    cmd_args.push("--approach".into());
                    cmd_args.push(app.to_string());
                }
                if let Some(sz) = args["support_z_m"].as_f64() {
                    cmd_args.push("--support-z".into());
                    cmd_args.push(format!("{sz:.4}"));
                }
                if let Some(ex) = args["object_extents_m"].as_array().filter(|a| a.len() == 3) {
                    cmd_args.push("--object-extents".into());
                    for v in ex {
                        cmd_args.push(format!("{:.4}", v.as_f64().unwrap_or(0.0)));
                    }
                }
                if let Some(vp) = args["via_points_base"].as_array().filter(|a| !a.is_empty()) {
                    cmd_args.push("--via-points-json".into());
                    cmd_args.push(Value::Array(vp.clone()).to_string());
                }
                if let Some(v) = args["max_vel_rad_s"].as_f64() {
                    cmd_args.push("--max-vel".into());
                    cmd_args.push(format!("{:.3}", v.clamp(0.1, 1.0)));
                }
                let eff_dry = self.effective_dry_run(dry_run).await;
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "arm": args["arm"].as_str().unwrap_or("auto"),
                        "api": "POST /v1/skills/manipulation/sequence",
                        "stage": "pre_grasp",
                        "semantic_state": if eff_dry { "dry_run_preview" } else { "executing_hardware_feedback" },
                    }),
                );
                let vlm_env = self.vision_env(model_id).await;
                let out = self.run_python_json(&cmd_args, vlm_env.as_ref()).await?;
                self.emit_manipulation_result(task_id, call_id, &out);
                Ok(out)
            }

            "x2_ik_run_place" => {
                let pt = args["point_base"]
                    .as_array()
                    .filter(|a| a.len() == 3)
                    .ok_or("point_base [x,y,z] is required")?;
                let arm = args["arm"]
                    .as_str()
                    .filter(|a| *a == "left" || *a == "right")
                    .ok_or("arm ('left' or 'right') is required")?;
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/run_grasp.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    "place".into(),
                    "--arm".into(),
                    arm.to_string(),
                    "--point-base".into(),
                ];
                for v in pt {
                    cmd_args.push(v.as_f64().unwrap_or(0.0).to_string());
                }
                if let Some(v) = args["max_vel_rad_s"].as_f64() {
                    cmd_args.push("--max-vel".into());
                    cmd_args.push(format!("{:.3}", v.clamp(0.1, 1.0)));
                }
                let eff_dry = self.effective_dry_run(dry_run).await;
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "arm": arm,
                        "api": "POST /v1/skills/manipulation/sequence",
                        "stage": "placing",
                        "semantic_state": if eff_dry { "dry_run_preview" } else { "executing_hardware_feedback" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit_manipulation_result(task_id, call_id, &out);
                Ok(out)
            }

            "x2_aim_observer_arm" => {
                let observer_arm = args["observer_arm"]
                    .as_str()
                    .filter(|a| *a == "left" || *a == "right")
                    .ok_or("observer_arm ('left' or 'right') is required")?;
                let pt = args["look_at_base"]
                    .as_array()
                    .filter(|a| a.len() == 3)
                    .ok_or("look_at_base [x,y,z] is required")?;
                let preset = args["view_preset"].as_str().unwrap_or("high_side");
                let standoff = args["standoff_m"].as_f64().unwrap_or(0.24).clamp(0.16, 0.36);
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/aim_observer.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--observer-arm".into(),
                    observer_arm.to_string(),
                    "--view-preset".into(),
                    preset.to_string(),
                    "--standoff-m".into(),
                    format!("{standoff:.3}"),
                    "--look-at-base".into(),
                ];
                for v in pt {
                    cmd_args.push(v.as_f64().unwrap_or(0.0).to_string());
                }
                if let Some(v) = args["max_vel_rad_s"].as_f64() {
                    cmd_args.push("--max-vel".into());
                    cmd_args.push(format!("{:.3}", v.clamp(0.1, 0.8)));
                }
                let eff_dry = self.effective_dry_run(dry_run).await;
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "manipulation_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "arm": observer_arm,
                        "api": "POST /v1/skills/manipulation/sequence",
                        "stage": "observer_aim",
                        "semantic_state": if eff_dry { "dry_run_preview" } else { "executing_observer_aim" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit_manipulation_result(task_id, call_id, &out);
                Ok(out)
            }

            "x2_wrist_measure_gap" => {
                let active_arm = args["active_arm"]
                    .as_str()
                    .filter(|a| *a == "left" || *a == "right");
                let observer_arm = args["observer_arm"]
                    .as_str()
                    .filter(|a| *a == "left" || *a == "right");
                let mode = match args["mode"].as_str() {
                    Some("active_self") => "active_self",
                    Some("observer_side") => "observer_side",
                    _ => {
                        if observer_arm.is_some() && active_arm.is_none() {
                            "observer_side"
                        } else if active_arm.is_some() {
                            "active_self"
                        } else {
                            return Err("mode ('active_self'|'observer_side') with active_arm or observer_arm is required".into());
                        }
                    }
                };
                if mode == "active_self" && active_arm.is_none() && observer_arm.is_none() {
                    return Err("active_arm ('left' or 'right') is required for mode='active_self'".into());
                }
                if mode == "observer_side" && observer_arm.is_none() && active_arm.is_none() {
                    return Err("observer_arm ('left' or 'right') is required for mode='observer_side'".into());
                }
                let tgt = args["target_norm1000"]
                    .as_array()
                    .filter(|a| a.len() == 2)
                    .ok_or("target_norm1000 [u,v] is required")?;
                let mut cmd_args = vec![
                    self.script_path("skills/x2-ik-manipulation/scripts/wrist_measure.py"),
                    "--config".into(),
                    self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    mode.to_string(),
                    "--target-norm1000".into(),
                    tgt[0].as_f64().unwrap_or(500.0).to_string(),
                    tgt[1].as_f64().unwrap_or(500.0).to_string(),
                ];
                if let Some(aa) = active_arm {
                    cmd_args.push("--active-arm".into());
                    cmd_args.push(aa.to_string());
                }
                if let Some(oa) = observer_arm {
                    cmd_args.push("--observer-arm".into());
                    cmd_args.push(oa.to_string());
                }
                if let Some(tip) = args["fingertip_norm1000"].as_array().filter(|a| a.len() == 2) {
                    cmd_args.push("--fingertip-norm1000".into());
                    cmd_args.push(tip[0].as_f64().unwrap_or(500.0).to_string());
                    cmd_args.push(tip[1].as_f64().unwrap_or(500.0).to_string());
                }
                if let Some(atgt) = args["active_target_norm1000"].as_array().filter(|a| a.len() == 2) {
                    cmd_args.push("--active-target-norm1000".into());
                    cmd_args.push(atgt[0].as_f64().unwrap_or(500.0).to_string());
                    cmd_args.push(atgt[1].as_f64().unwrap_or(500.0).to_string());
                }
                if let Some(s2c) = args["surface_to_center_m"].as_f64() {
                    cmd_args.push("--surface-to-center-m".into());
                    cmd_args.push(format!("{:.4}", s2c.clamp(0.0, 0.06)));
                }
                self.run_python_json(&cmd_args, None).await
            }

            "x2_base_move_relative" => {
                let dx = args["dx_m"].as_f64().unwrap_or(0.0).clamp(-1.5, 2.0);
                let dy = args["dy_m"].as_f64().unwrap_or(0.0).clamp(-1.0, 1.0);
                let dyaw = args["dyaw_deg"].as_f64().unwrap_or(0.0).clamp(-180.0, 180.0);
                let eff_dry = self.effective_dry_run(dry_run).await;
                let mut cmd_args = vec![
                    self.script_path("skills/x2-locomotion/scripts/move_primitive.py"),
                    "--config".into(),
                    self.script_path("skills/x2-locomotion/config/locomotion.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    "move_relative".into(),
                    "--dx-m".into(),
                    format!("{dx:.4}"),
                    "--dy-m".into(),
                    format!("{dy:.4}"),
                    "--dyaw-deg".into(),
                    format!("{dyaw:.2}"),
                ];
                if let Some(mc) = args["min_clearance_m"].as_f64() {
                    cmd_args.push("--min-clearance-m".into());
                    cmd_args.push(format!("{:.3}", mc.clamp(0.38, 0.80)));
                }
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "locomotion_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "api": "POST /v1/skills/locomotion (closed-loop odom)",
                        "primitive": "move_relative",
                        "requested": { "dx_m": dx, "dy_m": dy, "dyaw_deg": dyaw },
                        "status": if eff_dry { "dry_run" } else { "executing" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit(
                    "locomotion_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "generation": out["generation"],
                        "api": "POST /v1/skills/locomotion (closed-loop odom)",
                        "primitive": "move_relative",
                        "requested": { "dx_m": dx, "dy_m": dy, "dyaw_deg": dyaw },
                        "actual_odom_delta": out["actual_odom_delta"],
                        "stop_reason": out["stop_reason"],
                        "elapsed_s": out["elapsed_s"],
                        "status": if out["ok"].as_bool().unwrap_or(false) { "completed" } else { "error" },
                    }),
                );
                Ok(out)
            }

            "x2_approach_target" => {
                let pt = args["target_base"]
                    .as_array()
                    .filter(|a| a.len() == 3)
                    .ok_or("target_base [x,y,z] is required")?;
                let standoff_x = args["standoff_x_m"].as_f64().unwrap_or(0.46).clamp(0.36, 0.65);
                let align_y = args["align_y_m"].as_f64().unwrap_or(0.0).clamp(-0.25, 0.25);
                let eff_dry = self.effective_dry_run(dry_run).await;
                let mut cmd_args = vec![
                    self.script_path("skills/x2-locomotion/scripts/move_primitive.py"),
                    "--config".into(),
                    self.script_path("skills/x2-locomotion/config/locomotion.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--mode".into(),
                    "approach_target".into(),
                    "--target-base".into(),
                    pt[0].as_f64().unwrap_or(0.8).to_string(),
                    pt[1].as_f64().unwrap_or(0.0).to_string(),
                    pt[2].as_f64().unwrap_or(0.25).to_string(),
                    "--standoff-x-m".into(),
                    format!("{standoff_x:.3}"),
                    "--align-y-m".into(),
                    format!("{align_y:.3}"),
                ];
                if let Some(mc) = args["min_clearance_m"].as_f64() {
                    cmd_args.push("--min-clearance-m".into());
                    cmd_args.push(format!("{:.3}", mc.clamp(0.38, 0.80)));
                }
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "locomotion_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "api": "POST /v1/skills/locomotion (approach_target)",
                        "primitive": "approach_target",
                        "requested": { "target_base": pt, "standoff_x_m": standoff_x, "align_y_m": align_y },
                        "status": if eff_dry { "dry_run" } else { "executing" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit(
                    "locomotion_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "api": "POST /v1/skills/locomotion (approach_target)",
                        "primitive": "approach_target",
                        "requested": { "target_base": pt, "standoff_x_m": standoff_x, "align_y_m": align_y },
                        "actual_odom_delta": out["actual_odom_delta"],
                        "stop_reason": out["stop_reason"],
                        "status": if out["ok"].as_bool().unwrap_or(false) { "completed" } else { "error" },
                    }),
                );
                Ok(out)
            }

            "x2_locomotion_move" => {
                let vx = args["vx_m_s"].as_f64().unwrap_or(0.0).clamp(-0.4, 0.4);
                let vy = args["vy_m_s"].as_f64().unwrap_or(0.0).clamp(-0.6, 0.6);
                let wz = args["wz_rad_s"].as_f64().unwrap_or(0.0).clamp(-0.90, 0.90);
                let dur = args["duration_s"].as_f64().unwrap_or(1.0).clamp(0.2, 6.0);
                let eff_dry = self.effective_dry_run(dry_run).await;
                let mut cmd_args = vec![
                    self.script_path("skills/x2-locomotion/scripts/move_primitive.py"),
                    "--config".into(),
                    self.script_path("skills/x2-locomotion/config/locomotion.yaml"),
                    "--control-core-url".into(),
                    self.cc.base_url().to_string(),
                    "--vx".into(),
                    format!("{vx:.3}"),
                    "--vy".into(),
                    format!("{vy:.3}"),
                    "--wz".into(),
                    format!("{wz:.3}"),
                    "--duration-s".into(),
                    format!("{dur:.2}"),
                ];
                if eff_dry {
                    cmd_args.push("--dry-run".into());
                }
                self.emit(
                    "locomotion_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "api": "POST /v1/skills/locomotion",
                        "primitive": if wz.abs() > 0.05 { "turn" } else if vx >= 0.0 { "move_forward" } else { "move_backward" },
                        "requested": { "vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": 300, "duration_s": dur },
                        "status": if eff_dry { "dry_run" } else { "executing" },
                    }),
                );
                let out = self.run_python_json(&cmd_args, None).await?;
                self.emit(
                    "locomotion_op",
                    json!({
                        "task_id": task_id,
                        "call_id": call_id,
                        "generation": out["generation"],
                        "api": "POST /v1/skills/locomotion",
                        "primitive": if wz.abs() > 0.05 { "turn" } else if vx >= 0.0 { "move_forward" } else { "move_backward" },
                        "requested": { "vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": 300, "duration_s": dur },
                        "elapsed_s": out["elapsed_s"],
                        "status": if out["ok"].as_bool().unwrap_or(false) { "completed" } else { "error" },
                    }),
                );
                Ok(out)
            }

            "x2_list_maps" => self.cc.list_maps().await,

            "x2_query_map_objects" => {
                let map_id = args["map_id"]
                    .as_u64()
                    .ok_or("map_id_required".to_string())?;
                let query = args["query"].as_str();
                self.cc.query_map_objects(map_id, query).await
            }

            "x2_navigate_to_pose" => {
                let eff_dry = self.check_writable_or_dry_run(dry_run).await?;
                let map_id = args["map_id"].as_u64().ok_or("map_id_required")?;
                let x_m = args["x_m"].as_f64().ok_or("x_m_required")?;
                let y_m = args["y_m"].as_f64().ok_or("y_m_required")?;
                let yaw_rad = args["yaw_rad"].as_f64().unwrap_or(0.0);
                let radius_m = args["radius_m"].as_f64().unwrap_or(0.35);
                let max_speed_m_s = args["max_speed_m_s"].as_f64().unwrap_or(0.5);
                let payload = json!({
                    "request_id": format!("agent-nav-{call_id}"),
                    "map_id": map_id,
                    "x_m": x_m,
                    "y_m": y_m,
                    "yaw_rad": yaw_rad,
                    "radius_m": radius_m,
                    "max_speed_m_s": max_speed_m_s,
                    "pnc_mode": 0
                });
                if eff_dry {
                    return Ok(json!({ "ok": true, "dry_run": true, "planned_request": payload }));
                }
                self.cc.navigate_to_pose(&payload).await
            }

            "x2_navigate_to_object" => {
                let eff_dry = self.check_writable_or_dry_run(dry_run).await?;
                let map_id = args["map_id"].as_u64().ok_or("map_id_required")?;
                let payload = json!({
                    "request_id": format!("agent-navobj-{call_id}"),
                    "map_id": map_id,
                    "object_id": args.get("object_id").and_then(Value::as_str),
                    "query": args.get("query").and_then(Value::as_str),
                    "radius_m": args["radius_m"].as_f64().unwrap_or(0.35),
                    "max_speed_m_s": args["max_speed_m_s"].as_f64().unwrap_or(0.5)
                });
                if eff_dry {
                    return Ok(json!({ "ok": true, "dry_run": true, "planned_request": payload }));
                }
                self.cc.navigate_to_object(&payload).await
            }

            "x2_start_explore_mapping" => {
                let eff_dry = self.check_writable_or_dry_run(dry_run).await?;
                let map_name = args["map_name"]
                    .as_str()
                    .ok_or("map_name_required")?
                    .to_string();
                let fence = args["fence_bounds_m"]
                    .as_array()
                    .filter(|a| a.len() == 4)
                    .map(|a| {
                        [
                            a[0].as_f64().unwrap_or(-6.0),
                            a[1].as_f64().unwrap_or(6.0),
                            a[2].as_f64().unwrap_or(-6.0),
                            a[3].as_f64().unwrap_or(6.0),
                        ]
                    })
                    .unwrap_or([-6.0, 6.0, -6.0, 6.0]);
                let payload = json!({
                    "request_id": format!("agent-exp-{call_id}"),
                    "map_name": map_name,
                    "fence_bounds_m": fence,
                    "max_duration_s": args["max_duration_s"].as_u64().unwrap_or(600),
                    "min_battery_pct": args["min_battery_pct"].as_u64().unwrap_or(25),
                    "enable_object_mapping": args["enable_object_mapping"].as_bool().unwrap_or(true)
                });
                if eff_dry {
                    return Ok(json!({ "ok": true, "dry_run": true, "planned_request": payload }));
                }
                self.cc.start_explore_mapping(&payload).await
            }

            other => Err(format!("unknown_tool:{other}")),
        }
    }

    fn emit_manipulation_result(&self, task_id: Option<&str>, call_id: &str, out: &Value) {
        let exec = &out["execution"];
        let diag = &out["ik_diagnostics"];
        let frames = diag["frame_count"].as_u64().unwrap_or(0);
        let arm = out["arm"].as_str().unwrap_or("right");
        self.emit(
            "manipulation_op",
            json!({
                "task_id": task_id,
                "call_id": call_id,
                "generation": exec["generation"],
                "arm": arm,
                "api": "POST /v1/skills/manipulation/sequence",
                "stage": if exec["dry_run"].as_bool().unwrap_or(false) { "dry_run_solved" } else if out["ok"].as_bool().unwrap_or(false) { "completed" } else { "failed" },
                "frame_progress": [frames, frames],
                "fps": 25.0,
                "max_vel_rad_s": 0.5,
                "semantic_state": if exec["dry_run"].as_bool().unwrap_or(false) { "dry_run_preview" } else { "hardware_feedback_verified" },
                "max_final_joint_err_rad": exec["max_final_joint_err_rad"],
                "claw": {
                    "side": arm,
                    "feedback": exec["claw_feedback"],
                },
                "key_joints": exec["key_joints"],
                "wrist_preview_url": exec["wrist_check_url"],
            }),
        );
    }

    async fn effective_dry_run(&self, requested: bool) -> bool {
        if requested {
            return true;
        }
        if let Ok(caps) = self.cc.get_capabilities().await {
            if caps["runtime_read_only"].as_bool().unwrap_or(true) {
                return true;
            }
        }
        false
    }

    async fn vision_env(&self, preferred_model: Option<&str>) -> Option<Vec<(String, String)>> {
        let cfg = self.config.read().await;
        let m = cfg.resolve_vision_model(preferred_model)?;
        let provider = m.provider.as_str();
        let mut envs = vec![
            ("AGENT_VLM_PROVIDER".into(), provider.into()),
            ("AGENT_VLM_BASE_URL".into(), m.effective_base_url()),
            ("AGENT_VLM_MODEL".into(), m.model.clone()),
        ];
        if let Some(k) = m.resolve_api_key() {
            envs.push(("AGENT_VLM_API_KEY".into(), k));
        }
        Some(envs)
    }

    fn script_path(&self, rel: &str) -> String {
        let p = self.work_root.join(rel);
        if p.exists() {
            p.to_string_lossy().into_owned()
        } else {
            Path::new(rel).to_string_lossy().into_owned()
        }
    }

    pub async fn run_calibration(&self, args: &Value, dry_run: bool) -> Result<Value, String> {
        let mode = args["mode"].as_str().unwrap_or("inspect");
        let mut cmd_args = vec![
            self.script_path("skills/x2-ik-manipulation/scripts/calibrate_hand_eye.py"),
            "--config".into(),
            self.script_path("skills/x2-ik-manipulation/config/ik_config.yaml"),
            "--control-core-url".into(),
            self.cc.base_url().to_string(),
            "--mode".into(),
            mode.to_string(),
        ];
        if let Some(arm) = args["arm"].as_str().filter(|a| *a == "left" || *a == "right") {
            cmd_args.push("--arm".into());
            cmd_args.push(arm.to_string());
        }
        if let Some(sz) = args["tag_size_mm"].as_f64().filter(|v| *v > 5.0 && *v < 600.0) {
            cmd_args.push("--tag-size-mm".into());
            cmd_args.push(format!("{sz:.2}"));
        }
        if args["reset_samples"].as_bool().unwrap_or(false) {
            cmd_args.push("--reset-samples".into());
        }
        if let Some(tcp_mm) = args["tcp_offset_z_mm"].as_f64() {
            cmd_args.push("--tcp-offset-z-mm".into());
            cmd_args.push(format!("{tcp_mm:.1}"));
        }
        if let Some(tcp_l) = args["tcp_offset_left_mm"].as_f64() {
            cmd_args.push("--tcp-offset-left-mm".into());
            cmd_args.push(format!("{tcp_l:.1}"));
        }
        if let Some(tcp_r) = args["tcp_offset_right_mm"].as_f64() {
            cmd_args.push("--tcp-offset-right-mm".into());
            cmd_args.push(format!("{tcp_r:.1}"));
        }
        if let Some(surf_mm) = args["surface_to_center_mm"].as_f64() {
            cmd_args.push("--surface-to-center-mm".into());
            cmd_args.push(format!("{surf_mm:.1}"));
        }
        if let Some(v) = args["max_vel_rad_s"].as_f64() {
            cmd_args.push("--max-vel".into());
            cmd_args.push(format!("{:.3}", v.clamp(0.15, 0.6)));
        }
        if let Some(px) = args["max_reproj_px"].as_f64() {
            cmd_args.push("--max-reproj-px".into());
            cmd_args.push(format!("{:.2}", px.clamp(1.0, 20.0)));
        }
        if let Some(off) = args["tag_offset_tcp_mm"].as_array().filter(|a| a.len() == 3) {
            cmd_args.push("--tag-offset-tcp-mm".into());
            for v in off {
                cmd_args.push(format!("{:.2}", v.as_f64().unwrap_or(0.0)));
            }
        }
        let is_motion_mode = matches!(mode, "auto_8pt_hand_eye" | "auto_5pt_wrist_eye_in_hand");
        if is_motion_mode {
            let eff_dry = self.effective_dry_run(dry_run).await;
            if eff_dry {
                cmd_args.push("--dry-run".into());
            }
        }
        let timeout_secs = if is_motion_mode { 240 } else { 45 };
        self.run_python_json_with_timeout(&cmd_args, None, timeout_secs)
            .await
    }

    async fn run_python_json(
        &self,
        args: &[String],
        extra_env: Option<&Vec<(String, String)>>,
    ) -> Result<Value, String> {
        self.run_python_json_with_timeout(args, extra_env, 45).await
    }

    async fn run_python_json_with_timeout(
        &self,
        args: &[String],
        extra_env: Option<&Vec<(String, String)>>,
        timeout_secs: u64,
    ) -> Result<Value, String> {
        let mut cmd = Command::new("python3");
        cmd.args(args)
            .current_dir(&self.work_root)
            .env("EMBODIED_EDGE_ROOT", &self.work_root)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .kill_on_drop(true);
        let audit_path_str = self.audit.log_file_path();
        if let Some(log_root) = Path::new(&audit_path_str).parent().and_then(|p| p.parent()) {
            cmd.env("EMBODIED_EDGE_LOG_DIR", log_root);
        }
        if let Some(envs) = extra_env {
            for (k, v) in envs {
                cmd.env(k, v);
            }
        }
        let output = tokio::time::timeout(Duration::from_secs(timeout_secs), cmd.output())
            .await
            .map_err(|_| "skill_script_timeout".to_string())?
            .map_err(|e| format!("spawn_python_failed:{e}"))?;

        let stdout = String::from_utf8_lossy(&output.stdout).trim().to_string();
        let stderr = String::from_utf8_lossy(&output.stderr).trim().to_string();
        if let Some(last_line) = stdout.lines().rev().find(|l| l.trim_start().starts_with('{')) {
            if let Ok(parsed) = serde_json::from_str::<Value>(last_line) {
                return Ok(parsed);
            }
        }
        if !output.status.success() {
            return Err(format!(
                "skill_exit_{}:{}{}",
                output.status.code().unwrap_or(-1),
                if !stderr.is_empty() { &stderr } else { &stdout },
                ""
            ));
        }
        serde_json::from_str(&stdout).map_err(|e| format!("invalid_skill_json:{e}:stdout={stdout}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};

    #[tokio::test]
    async fn cancel_active_actions_except_preserves_self_handle() {
        let bus = Arc::new(DualQueueBus::new());
        let cc = Arc::new(ControlCoreClient::new("http://127.0.0.1:8772"));
        let cfg = Arc::new(RwLock::new(AgentConfig::default()));
        let audit = Arc::new(AuditRecorder::open(&std::env::temp_dir().join("agent-test-audit")));
        let (ui_tx, _) = broadcast::channel(8);
        let exec = ActionExecutor::new(bus, cc, cfg, audit, ui_tx, PathBuf::from("."));

        let self_alive = Arc::new(AtomicBool::new(false));
        let other_aborted = Arc::new(AtomicBool::new(true));

        let self_flag = Arc::clone(&self_alive);
        let h_self = tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(60)).await;
            self_flag.store(true, Ordering::SeqCst);
        });
        let other_flag = Arc::clone(&other_aborted);
        let h_other = tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(200)).await;
            other_flag.store(false, Ordering::SeqCst);
        });

        {
            let mut g = exec.active_handles.lock().await;
            g.push(("call_stop".into(), h_self));
            g.push(("call_other".into(), h_other));
        }

        exec.cancel_active_actions_except("test_stop", Some("call_stop"))
            .await
            .unwrap();

        tokio::time::sleep(Duration::from_millis(120)).await;
        assert!(self_alive.load(Ordering::SeqCst), "excluded robot_stop task must not be aborted");
        assert!(other_aborted.load(Ordering::SeqCst), "sibling task must be aborted");
    }
}

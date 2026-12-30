//! Real-time full-duplex WebSocket session runner (`video-agent-gateway v1`).
//!
//! Coexists cleanly alongside `ClassicAgentLoop`, sharing `DualQueueBus`, `TurnDomainCore`,
//! `ActionExecutor`, `ContextMemoryStore`, `SkillRegistry`, `AuditRecorder`, and `UiEvent` SSE.

use crate::audit::recorder::AuditRecorder;
use crate::config::{AgentConfig, DuplexStreamPolicy, ModelProfile};
use crate::duplex::frame_feeder::{spawn_frame_feeder, FeederState, MotionPhase};
use crate::duplex::protocol::{ClientEvent, ServerEvent, StepMetrics};
use crate::duplex::ws_client::{connect_duplex_ws, fetch_gateway_healthz, WsIncoming};
use crate::executor::action_executor::ActionExecutor;
use crate::memory::extractor::AsyncMemoryExtractor;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::domain_core::TurnDomainCore;
use crate::runtime::events::{now_unix_ms, QueueMessage, TurnRuntimeStatus, UiEvent};
use crate::runtime::queues::DualQueueBus;
use crate::skills::registry::SkillRegistry;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};
use std::time::Duration;
use tokio::sync::{broadcast, RwLock};

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct DuplexStatusSnapshot {
    pub ws_state: String, // "idle" | "connecting" | "connected" | "reconnecting" | "error"
    pub session_id: Option<String>,
    pub model_id: Option<String>,
    pub ws_url: Option<String>,
    pub epoch_id: u32,
    pub epoch_frames_sent: u32,
    pub epoch_frame_watermark: u32,
    pub current_fps: f32,
    pub head_camera: String,
    pub frame_layout: String,
    pub resolution_profile: String,
    pub watch_while_acting: bool,
    pub last_metrics: Option<StepMetrics>,
    pub last_watch_alert: Option<Value>,
    pub last_epoch_summary: Option<String>,
    pub last_error: Option<String>,
    pub updated_ms: u64,
}

impl DuplexStatusSnapshot {
    pub fn idle() -> Self {
        Self {
            ws_state: "idle".into(),
            epoch_id: 0,
            epoch_frame_watermark: 50,
            head_camera: "front_center".into(),
            frame_layout: "t_mosaic_3cam".into(),
            resolution_profile: "default".into(),
            updated_ms: now_unix_ms(),
            ..Default::default()
        }
    }
}

pub struct DuplexSessionRunner {
    pub bus: Arc<DualQueueBus>,
    pub memory: Arc<ContextMemoryStore>,
    pub extractor: Arc<AsyncMemoryExtractor>,
    pub skills: Arc<RwLock<SkillRegistry>>,
    pub executor: Arc<ActionExecutor>,
    pub config: Arc<RwLock<AgentConfig>>,
    pub audit: Arc<AuditRecorder>,
    pub turn_status: Arc<RwLock<TurnRuntimeStatus>>,
    pub duplex_status: Arc<RwLock<DuplexStatusSnapshot>>,
    pub active_duplex: Arc<AtomicBool>,
    pub ui_tx: broadcast::Sender<UiEvent>,
}

async fn wait_epoch_advanced(rx: &mut tokio::sync::watch::Receiver<u64>, active_epoch: u64) {
    loop {
        if *rx.borrow() != active_epoch {
            return;
        }
        if rx.changed().await.is_err() {
            std::future::pending::<()>().await;
        }
    }
}

fn build_duplex_goal(raw_goal: &str, policy: &DuplexStreamPolicy) -> String {
    let layout_hint = if policy.frame_layout == "separate_3cam" {
        "视频帧流含头部中眼与左右腕部三路独立视角。"
    } else {
        "视频帧流为 T 型三视图单帧（上方=头部中眼 HEAD-F/HEAD-D，左下=左腕 L-WRIST，右下=右腕 R-WRIST）。"
    };
    format!(
        "{raw_goal}\n\n[灵犀 X2 实时双工规则] {layout_hint}\
         1) 调用 x2_ik_locate_target / x2_wrist_measure_gap 前如需精确 0..1000 坐标，请先调 x2_inspect_camera 获取单目高清网格帧；\
         2) 移动请用闭环 x2_approach_target / x2_base_move_relative；\
         3) 桌面抓取流程：先定位 3D → ready_pick → pre_grasp → x2_arm_reach_pose 包络质心 → close_lift；\
         4) 完成后务必调用 finish_task(status, summary)。"
    )
}

fn sorted_tool_schemas(mut schemas: Vec<Value>) -> Vec<Value> {
    schemas.sort_by(|a, b| {
        let na = a["function"]["name"].as_str().unwrap_or("");
        let nb = b["function"]["name"].as_str().unwrap_or("");
        na.cmp(nb)
    });
    schemas
}

impl DuplexSessionRunner {
    fn emit(&self, event: &str, data: Value) {
        let _ = self.ui_tx.send(UiEvent {
            event: event.to_string(),
            ts_ms: now_unix_ms(),
            data,
        });
    }

    async fn set_turn_status(&self, st: TurnRuntimeStatus) {
        let val = serde_json::to_value(&st).unwrap_or_else(|_| json!({}));
        *self.turn_status.write().await = st;
        self.emit("turn_status", val);
    }

    async fn update_duplex_status(&self, mutate: impl FnOnce(&mut DuplexStatusSnapshot)) {
        let snap = {
            let mut g = self.duplex_status.write().await;
            mutate(&mut g);
            g.updated_ms = now_unix_ms();
            g.clone()
        };
        self.emit(
            "duplex_status",
            serde_json::to_value(&snap).unwrap_or_else(|_| json!({})),
        );
    }

    /// Run a complete real-time Video-Duplex session for one user request / task,
    /// returning cleanly when the task completes, is preempted by L0/interrupt, or hits an unrecoverable error.
    pub async fn run_session(&self, initial_msg: QueueMessage, profile: ModelProfile) {
        let cfg = self.config.read().await.clone();
        let policy = cfg.duplex_policy.clone().normalize();
        let max_steps = cfg.max_steps_per_turn.clamp(1, 500);
        let active_epoch = initial_msg.epoch;
        let mut epoch_rx = self.bus.subscribe_epoch();

        let raw_goal = initial_msg.payload["goal"]
            .as_str()
            .or_else(|| initial_msg.payload["text"].as_str())
            .unwrap_or("")
            .trim()
            .to_string();
        if raw_goal.is_empty() {
            return;
        }

        let dry_run = initial_msg.payload["dry_run"]
            .as_bool()
            .unwrap_or(cfg.dry_run_default);
        let reasoning_effort = initial_msg.payload["thinking_level"]
            .as_str()
            .map(|s| match s.trim().to_ascii_lowercase().as_str() {
                "low" | "minimal" => "low".to_string(),
                "high" | "medium" => "high".to_string(),
                "xhigh" => "xhigh".to_string(),
                _ => "off".to_string(),
            })
            .unwrap_or_else(|| policy.default_reasoning_effort.clone());
        let resolution_profile = initial_msg.payload["resolution_profile"]
            .as_str()
            .filter(|s| matches!(*s, "cruise" | "default" | "roi_hd"))
            .map(str::to_string)
            .unwrap_or_else(|| policy.resolution_profile.clone());
        let watch_while_acting = initial_msg.payload["watch_while_acting"]
            .as_bool()
            .unwrap_or(policy.watch_while_acting);

        let task_id = initial_msg
            .task_id
            .clone()
            .or_else(|| initial_msg.payload["task_id"].as_str().map(str::to_string))
            .unwrap_or_else(|| format!("dtask_{:08x}", rand::random::<u32>()));
        let session_id = format!("x2-{}-{:04x}", now_unix_ms() / 1000, rand::random::<u16>());
        let ws_url = profile.effective_duplex_ws_url();
        let token = profile.resolve_api_key();
        let ep_opts = profile.duplex_endpoint.clone().unwrap_or_default();
        let started_ms = now_unix_ms();

        self.memory
            .start_task(json!({
                "task_id": task_id,
                "session_id": session_id,
                "goal": raw_goal,
                "route": "video_duplex",
                "model_id": profile.id,
                "dry_run": dry_run,
            }))
            .await;
        self.memory
            .append_session_event(
                "user_msg",
                json!({ "text": raw_goal, "route": "video_duplex", "session_id": session_id }),
            )
            .await;
        self.emit(
            "task_started",
            json!({
                "task_id": task_id,
                "session_id": session_id,
                "goal": raw_goal,
                "route": "video_duplex",
                "model_id": profile.id,
                "dry_run": dry_run,
            }),
        );

        self.active_duplex.store(true, Ordering::SeqCst);
        let _active_guard = ActiveDuplexResetGuard(self.active_duplex.clone());

        self.set_turn_status(TurnRuntimeStatus {
            phase: "thinking".into(),
            route: Some("video_duplex".into()),
            step: 0,
            max_steps,
            task_id: Some(task_id.clone()),
            model_id: Some(profile.id.clone()),
            current_tool: None,
            started_ms: Some(started_ms),
            updated_ms: now_unix_ms(),
            duration_ms: Some(0),
            reason: None,
            summary: Some(format!("连接双工网关 {}…", profile.id)),
        })
        .await;
        self.update_duplex_status(|s| {
            s.ws_state = "connecting".into();
            s.session_id = Some(session_id.clone());
            s.model_id = Some(profile.id.clone());
            s.ws_url = Some(ws_url.clone());
            s.epoch_id = 1;
            s.epoch_frames_sent = 0;
            s.frame_layout = policy.frame_layout.clone();
            s.resolution_profile = resolution_profile.clone();
            s.watch_while_acting = watch_while_acting;
            s.last_error = None;
        })
        .await;

        let mut ws = match connect_duplex_ws(&ws_url, token.as_deref(), Duration::from_secs(6)).await
        {
            Ok(c) => c,
            Err(err) => {
                self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, 0, &err)
                    .await;
                return;
            }
        };

        let tools = {
            let reg = self.skills.read().await;
            sorted_tool_schemas(reg.tool_schemas())
        };
        let start_evt = ClientEvent::TaskStart {
            session_id: session_id.clone(),
            robot_id: ep_opts.robot_id.clone(),
            goal: build_duplex_goal(&raw_goal, &policy),
            tools: Some(tools),
            watch_while_acting,
            evict_previous: ep_opts.evict_previous,
            reasoning_effort: reasoning_effort.clone(),
            resolution_profile: resolution_profile.clone(),
        };
        if let Err(err) = ws
            .sender
            .send_text(serde_json::to_string(&start_evt).unwrap_or_default())
        {
            self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, 0, &err)
                .await;
            return;
        }

        // Wait for session.ready (cancellable by L0 interrupt)
        let ready_evt = tokio::select! {
            biased;
            _ = wait_epoch_advanced(&mut epoch_rx, active_epoch) => {
                let _ = ws.sender.send_text(serde_json::to_string(&ClientEvent::SessionAbort { reason: "l0_preempt".into() }).unwrap_or_default());
                self.finish_interrupted(&task_id, &profile.id, started_ms, max_steps, "preempt_during_handshake").await;
                return;
            }
            res = tokio::time::timeout(Duration::from_secs(8), ws.rx.recv()) => res,
        };

        match ready_evt {
            Ok(Some(WsIncoming::Text(txt))) => match serde_json::from_str::<ServerEvent>(&txt) {
                Ok(ServerEvent::SessionReady {
                    epoch_id,
                    epoch_frame_watermark,
                    tools_count,
                    ..
                }) => {
                    self.audit.log(
                        "INFO",
                        "duplex",
                        "duplex_session_ready",
                        Some(&task_id),
                        format!(
                            "双工会话就绪: session={session_id} epoch={epoch_id} tools={tools_count} profile={resolution_profile}"
                        ),
                        json!({
                            "session_id": session_id,
                            "epoch_id": epoch_id,
                            "tools_count": tools_count,
                            "epoch_frame_watermark": epoch_frame_watermark,
                        }),
                    );
                    self.update_duplex_status(|s| {
                        s.ws_state = "connected".into();
                        s.epoch_id = epoch_id;
                        s.epoch_frame_watermark = epoch_frame_watermark;
                    })
                    .await;
                }
                Ok(ServerEvent::Error { code, message, .. }) => {
                    let err = format!("duplex_start_error:{code}:{message}");
                    self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, 0, &err)
                        .await;
                    return;
                }
                other => {
                    let err = format!("duplex_unexpected_ready:{other:?}");
                    self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, 0, &err)
                        .await;
                    return;
                }
            },
            other => {
                let err = format!("duplex_ready_failed:{other:?}");
                self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, 0, &err)
                    .await;
                return;
            }
        }

        let mut domain = TurnDomainCore::default();
        let (init_tel, init_head, _) = domain
            .sample_compact_telemetry(self.executor.control_core(), &self.memory)
            .await;

        let feeder = spawn_frame_feeder(
            Arc::new(self.executor.control_core().clone()),
            self.memory.clone(),
            ws.sender.clone(),
            policy.clone(),
            FeederState {
                phase: MotionPhase::Idle,
                head_camera: init_head.clone(),
                resolution_profile: resolution_profile.clone(),
            },
        );

        // Push initial keyframe (flags=0x03) and trigger first decision with empty call_id
        let _ = feeder
            .send_action_end_frame(init_head.clone(), resolution_profile.clone())
            .await;
        let first_trigger = ClientEvent::ToolResult {
            call_id: String::new(),
            ok: true,
            result: json!({}),
            telemetry: init_tel,
            request_decision: true,
            reasoning_effort: Some(reasoning_effort.clone()),
        };
        if let Err(err) = ws
            .sender
            .send_text(serde_json::to_string(&first_trigger).unwrap_or_default())
        {
            self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, 0, &err)
                .await;
            return;
        }

        let mut ping_ticker = tokio::time::interval(Duration::from_secs(policy.ping_interval_secs));
        ping_ticker.tick().await;
        let mut step_count: usize = 0;
        let mut last_call_id = String::new();
        let mut last_result_json = json!({});
        let mut last_result_ok = true;
        let mut parse_fail_retried = false;

        loop {
            if self.bus.current_epoch() != active_epoch {
                let _ = ws.sender.send_text(
                    serde_json::to_string(&ClientEvent::SessionAbort {
                        reason: "l0_estop".into(),
                    })
                    .unwrap_or_default(),
                );
                self.finish_interrupted(&task_id, &profile.id, started_ms, max_steps, "l0_estop")
                    .await;
                return;
            }

            tokio::select! {
                biased;

                // 1) L0 preempt / manual interrupt / mode switch (<10ms local stop already fired by Judger)
                _ = wait_epoch_advanced(&mut epoch_rx, active_epoch) => {
                    let _ = ws.sender.send_text(
                        serde_json::to_string(&ClientEvent::SessionAbort {
                            reason: "l0_estop".into(),
                        })
                        .unwrap_or_default(),
                    );
                    self.audit.log(
                        "WARN",
                        "duplex",
                        "duplex_aborted_by_preempt",
                        Some(&task_id),
                        "已向 4x4090 双工网关发送 session.abort 释放推理槽位",
                        json!({ "session_id": session_id, "epoch": active_epoch }),
                    );
                    tokio::time::sleep(Duration::from_millis(80)).await;
                    ws.sender.send_close();
                    self.finish_interrupted(&task_id, &profile.id, started_ms, max_steps, "preempt_interrupt").await;
                    return;
                }

                // 2) Local bus messages (action_result / steer / interrupt)
                bus_msg = self.bus.pop_message() => {
                    match bus_msg.kind.as_str() {
                        "interrupt" => {
                            let reason = bus_msg.payload["reason"].as_str().unwrap_or("interrupt").to_string();
                            let _ = ws.sender.send_text(
                                serde_json::to_string(&ClientEvent::SessionAbort { reason: reason.clone() })
                                    .unwrap_or_default(),
                            );
                            ws.sender.send_close();
                            self.finish_interrupted(&task_id, &profile.id, started_ms, max_steps, &reason).await;
                            return;
                        }
                        "steer" => {
                            if bus_msg.epoch != active_epoch {
                                continue;
                            }
                            let text = bus_msg.payload["text"].as_str().unwrap_or("").trim().to_string();
                            if text.is_empty() {
                                continue;
                            }
                            let preempt = bus_msg.payload["preempt"].as_bool().unwrap_or(true);
                            let eff = bus_msg.payload["reasoning_effort"]
                                .as_str()
                                .map(str::to_string)
                                .or_else(|| Some(reasoning_effort.clone()));
                            let steer_evt = ClientEvent::TaskSteer {
                                text: text.clone(),
                                preempt,
                                reasoning_effort: eff,
                            };
                            let _ = ws.sender.send_text(serde_json::to_string(&steer_evt).unwrap_or_default());
                            self.memory.append_session_event("user_msg", json!({ "text": text, "steer": true })).await;
                            self.audit.log(
                                "INFO",
                                "duplex",
                                "duplex_task_steer",
                                Some(&task_id),
                                format!("发送实时双工纠偏 task.steer(preempt={preempt}): {text}"),
                                json!({ "session_id": session_id, "text": text, "preempt": preempt }),
                            );
                            self.emit("agent_reply", json!({
                                "kind": "duplex_steer",
                                "task_id": task_id,
                                "text": format!("⚡ 已发送实时纠偏：{text}"),
                            }));
                        }
                        "action_result" => {
                            if bus_msg.epoch != active_epoch {
                                continue;
                            }
                            let max_fails = self.config.read().await.max_consecutive_tool_fails.clamp(1, 50);
                            let enriched = domain.process_action_result(
                                &bus_msg.payload,
                                max_fails,
                                &self.audit,
                                &self.ui_tx,
                            );
                            self.memory.append_session_event("action_result", enriched.clone()).await;

                            let (tel, head_cam, _) = domain
                                .sample_compact_telemetry(self.executor.control_core(), &self.memory)
                                .await;
                            feeder.set_state(FeederState {
                                phase: MotionPhase::Idle,
                                head_camera: head_cam.clone(),
                                resolution_profile: resolution_profile.clone(),
                            });
                            // Capture crisp settle-delayed action-end tail frame (flags=0x03) before tool.result
                            let _ = feeder
                                .send_action_end_frame(head_cam.clone(), resolution_profile.clone())
                                .await;

                            let call_id = enriched["call_id"].as_str().unwrap_or("").to_string();
                            let ok = enriched["status"].as_str() != Some("error")
                                && enriched["result"]["ok"].as_bool() != Some(false);
                            let res_val = enriched["result"].clone();

                            last_call_id = call_id.clone();
                            last_result_json = res_val.clone();
                            last_result_ok = ok;
                            parse_fail_retried = false;

                            let evt = ClientEvent::ToolResult {
                                call_id,
                                ok,
                                result: res_val,
                                telemetry: tel,
                                request_decision: true,
                                reasoning_effort: None,
                            };
                            if let Err(err) = ws.sender.send_text(serde_json::to_string(&evt).unwrap_or_default()) {
                                self.handle_disconnect_fail_closed(&task_id, &profile.id, started_ms, max_steps, step_count, &err).await;
                                return;
                            }
                            self.update_duplex_status(|s| {
                                s.epoch_frames_sent = feeder.epoch_frames();
                                s.current_fps = feeder.current_fps();
                                s.head_camera = head_cam;
                            })
                            .await;
                            self.set_turn_status(TurnRuntimeStatus {
                                phase: "thinking".into(),
                                route: Some("video_duplex".into()),
                                step: step_count,
                                max_steps,
                                task_id: Some(task_id.clone()),
                                model_id: Some(profile.id.clone()),
                                current_tool: None,
                                started_ms: Some(started_ms),
                                updated_ms: now_unix_ms(),
                                duration_ms: Some(now_unix_ms().saturating_sub(started_ms)),
                                reason: None,
                                summary: Some("4×4090 双工决策中…".into()),
                            })
                            .await;
                        }
                        _ => {}
                    }
                }

                // 3) Incoming WS frames from video-agent-gateway
                incoming = ws.rx.recv() => {
                    let Some(frame) = incoming else {
                        self.handle_disconnect_fail_closed(&task_id, &profile.id, started_ms, max_steps, step_count, "ws_channel_closed").await;
                        return;
                    };
                    match frame {
                        WsIncoming::Closed(reason) => {
                            self.handle_disconnect_fail_closed(&task_id, &profile.id, started_ms, max_steps, step_count, &reason).await;
                            return;
                        }
                        WsIncoming::Binary(_) => {}
                        WsIncoming::Text(txt) => {
                            let evt: ServerEvent = match serde_json::from_str(&txt) {
                                Ok(e) => e,
                                Err(err) => {
                                    self.audit.log(
                                        "WARN",
                                        "duplex",
                                        "duplex_unknown_server_event",
                                        Some(&task_id),
                                        format!("忽略无法解析的双工事件: {err}"),
                                        json!({ "raw": txt.chars().take(240).collect::<String>() }),
                                    );
                                    continue;
                                }
                            };
                            match evt {
                                ServerEvent::ToolCall {
                                    call_id,
                                    step,
                                    name,
                                    mut arguments,
                                    reasoning_effort: eff,
                                    syntax,
                                    metrics,
                                } => {
                                    step_count = step.max(step_count + 1);
                                    if step_count > max_steps {
                                        let _ = ws.sender.send_text(
                                            serde_json::to_string(&ClientEvent::SessionAbort {
                                                reason: "max_steps_reached".into(),
                                            })
                                            .unwrap_or_default(),
                                        );
                                        self.finish_completed(
                                            &task_id,
                                            &profile.id,
                                            started_ms,
                                            max_steps,
                                            step_count,
                                            "max_steps_reached",
                                            &format!("达到单轮最大步数上限 ({max_steps} 步)"),
                                        )
                                        .await;
                                        return;
                                    }

                                    if let Some(ref m) = metrics {
                                        self.emit("duplex_metrics", json!({
                                            "task_id": task_id,
                                            "session_id": session_id,
                                            "step": step_count,
                                            "tool": name,
                                            "syntax": syntax,
                                            "metrics": m,
                                        }));
                                    }
                                    self.update_duplex_status(|s| {
                                        s.epoch_frames_sent = feeder.epoch_frames();
                                        s.current_fps = feeder.current_fps();
                                        if metrics.is_some() {
                                            s.last_metrics = metrics.clone();
                                        }
                                    })
                                    .await;

                                    self.memory
                                        .append_session_event(
                                            "assistant_tool_calls",
                                            json!({
                                                "route": "video_duplex",
                                                "tool_calls": [{ "id": call_id, "name": name, "arguments": arguments }],
                                            }),
                                        )
                                        .await;
                                    self.emit("llm_step", json!({
                                        "task_id": task_id,
                                        "route": "video_duplex",
                                        "model_id": profile.id,
                                        "model": profile.model,
                                        "thinking_level": eff,
                                        "latency_ms": metrics.as_ref().and_then(|m| m.total_ms).unwrap_or(0.0) as u64,
                                        "step": step_count,
                                        "max_steps": max_steps,
                                        "tool_calls": [name],
                                        "duplex_metrics": metrics,
                                    }));

                                    // Special fast-path 1: on-demand single-camera HD inspection (`x2_inspect_camera`)
                                    if name == "x2_inspect_camera" {
                                        let cam = arguments["camera"].as_str().unwrap_or("rgbd_rgb").to_string();
                                        let grid = arguments["grid"].as_bool().unwrap_or(true);
                                        let prof = arguments["profile"].as_str().unwrap_or("roi_hd").to_string();
                                        self.emit("tool_call_start", json!({
                                            "task_id": task_id,
                                            "call_id": call_id,
                                            "tool": name,
                                            "args": arguments,
                                            "dry_run": dry_run,
                                        }));
                                        let (ok, res_val) = match feeder.send_inspect_camera_frame(cam, prof, grid).await {
                                            Ok(v) => (true, v),
                                            Err(e) => (false, json!({ "ok": false, "error": e })),
                                        };
                                        self.emit("tool_call_result", json!({
                                            "task_id": task_id,
                                            "call_id": call_id,
                                            "tool": name,
                                            "status": if ok { "ok" } else { "error" },
                                            "duration_ms": 20,
                                            "args": arguments,
                                            "result": res_val,
                                        }));
                                        let (tel, _, _) = domain
                                            .sample_compact_telemetry(self.executor.control_core(), &self.memory)
                                            .await;
                                        let evt = ClientEvent::ToolResult {
                                            call_id,
                                            ok,
                                            result: res_val,
                                            telemetry: tel,
                                            request_decision: true,
                                            reasoning_effort: None,
                                        };
                                        let _ = ws.sender.send_text(serde_json::to_string(&evt).unwrap_or_default());
                                        continue;
                                    }

                                    // Special fast-path 2: local read-only tools (`list_skills`, `read_skill`, `memory_*`)
                                    if let Some((ok, res_model, res_ui)) = TurnDomainCore::try_run_local_tool(
                                        &name,
                                        &arguments,
                                        &self.skills,
                                        &self.memory,
                                    ).await {
                                        self.emit("tool_call_result", json!({
                                            "task_id": task_id,
                                            "call_id": call_id,
                                            "tool": name,
                                            "status": if ok { "ok" } else { "error" },
                                            "duration_ms": 1,
                                            "args": arguments,
                                            "result": res_ui,
                                        }));
                                        let (tel, _, _) = domain
                                            .sample_compact_telemetry(self.executor.control_core(), &self.memory)
                                            .await;
                                        let evt = ClientEvent::ToolResult {
                                            call_id,
                                            ok,
                                            result: res_model,
                                            telemetry: tel,
                                            request_decision: true,
                                            reasoning_effort: None,
                                        };
                                        let _ = ws.sender.send_text(serde_json::to_string(&evt).unwrap_or_default());
                                        continue;
                                    }

                                    // Hardware/skill tool execution via shared ActionExecutor
                                    domain.prepare_tool_call(&name, &mut arguments);
                                    let phase = if TurnDomainCore::is_locomotion_tool(&name) {
                                        MotionPhase::LocomotionActive
                                    } else if TurnDomainCore::is_manipulation_tool(&name) {
                                        MotionPhase::ManipulationActive
                                    } else {
                                        MotionPhase::Idle
                                    };
                                    let head_for_phase = if phase == MotionPhase::ManipulationActive {
                                        "rgbd_rgb".to_string()
                                    } else {
                                        "front_center".to_string()
                                    };
                                    feeder.set_state(FeederState {
                                        phase,
                                        head_camera: head_for_phase.clone(),
                                        resolution_profile: resolution_profile.clone(),
                                    });
                                    self.update_duplex_status(|s| {
                                        s.current_fps = feeder.current_fps();
                                        s.head_camera = head_for_phase;
                                    })
                                    .await;

                                    self.set_turn_status(TurnRuntimeStatus {
                                        phase: "executing_tool".into(),
                                        route: Some("video_duplex".into()),
                                        step: step_count,
                                        max_steps,
                                        task_id: Some(task_id.clone()),
                                        model_id: Some(profile.id.clone()),
                                        current_tool: Some(name.clone()),
                                        started_ms: Some(started_ms),
                                        updated_ms: now_unix_ms(),
                                        duration_ms: Some(now_unix_ms().saturating_sub(started_ms)),
                                        reason: None,
                                        summary: Some(format!("双工执行 {name}…")),
                                    })
                                    .await;

                                    self.executor
                                        .spawn_tool(
                                            call_id,
                                            name,
                                            arguments,
                                            Some(task_id.clone()),
                                            dry_run,
                                            Some(profile.id.clone()),
                                            active_epoch,
                                        )
                                        .await;
                                }

                                ServerEvent::WatchAlert {
                                    step,
                                    action,
                                    call_id,
                                    name,
                                    arguments,
                                    message,
                                    ..
                                } => {
                                    let alert_json = json!({
                                        "task_id": task_id,
                                        "step": step,
                                        "action": action,
                                        "call_id": call_id,
                                        "name": name,
                                        "arguments": arguments,
                                        "message": message,
                                    });
                                    self.audit.log(
                                        "WARN",
                                        "duplex",
                                        "duplex_watch_alert",
                                        Some(&task_id),
                                        format!("Watch-While-Acting 预警: action={action} tool={name:?} msg={message}"),
                                        alert_json.clone(),
                                    );
                                    self.emit("watch_alert", alert_json.clone());
                                    self.update_duplex_status(|s| {
                                        s.last_watch_alert = Some(alert_json);
                                    })
                                    .await;

                                    // Local safety gate: only allow whitelisted safety preempt actions
                                    if action == "preempt_tool" {
                                        let tool_nm = name.as_deref().unwrap_or("");
                                        if matches!(tool_nm, "stop_motion" | "robot_stop" | "avoid_obstacle") {
                                            let _ = self.executor.emergency_stop(&format!("watch_alert:{tool_nm}")).await;
                                            let (tel, head_cam, _) = domain
                                                .sample_compact_telemetry(self.executor.control_core(), &self.memory)
                                                .await;
                                            feeder.set_state(FeederState {
                                                phase: MotionPhase::Idle,
                                                head_camera: head_cam.clone(),
                                                resolution_profile: resolution_profile.clone(),
                                            });
                                            let _ = feeder.send_action_end_frame(head_cam, resolution_profile.clone()).await;
                                            let evt = ClientEvent::ToolResult {
                                                call_id: call_id.unwrap_or_default(),
                                                ok: true,
                                                result: json!({
                                                    "ok": true,
                                                    "watch_preempt_applied": true,
                                                    "stopped": true,
                                                    "tool": tool_nm,
                                                }),
                                                telemetry: tel,
                                                request_decision: true,
                                                reasoning_effort: Some("low".into()),
                                            };
                                            let _ = ws.sender.send_text(serde_json::to_string(&evt).unwrap_or_default());
                                        }
                                    }
                                }

                                ServerEvent::EpochRolled {
                                    old_epoch_id,
                                    new_epoch_id,
                                    summary,
                                    cleaned_frames,
                                    ..
                                } => {
                                    feeder.reset_epoch_frames();
                                    let rolled_json = json!({
                                        "task_id": task_id,
                                        "session_id": session_id,
                                        "old_epoch_id": old_epoch_id,
                                        "new_epoch_id": new_epoch_id,
                                        "summary": summary,
                                        "cleaned_frames": cleaned_frames,
                                    });
                                    self.audit.log(
                                        "INFO",
                                        "duplex",
                                        "duplex_epoch_rolled",
                                        Some(&task_id),
                                        format!("双工上下文自动滚动 Epoch {old_epoch_id} -> {new_epoch_id} (清理 {cleaned_frames} 帧)"),
                                        rolled_json.clone(),
                                    );
                                    self.emit("epoch_rolled", rolled_json);
                                    self.update_duplex_status(|s| {
                                        s.epoch_id = new_epoch_id;
                                        s.epoch_frames_sent = 0;
                                        s.last_epoch_summary = Some(summary);
                                    })
                                    .await;
                                }

                                ServerEvent::TaskCompleted {
                                    step,
                                    summary,
                                    metrics,
                                    ..
                                } => {
                                    let final_steps = step.max(step_count);
                                    if let Some(m) = metrics {
                                        self.update_duplex_status(|s| {
                                            s.last_metrics = Some(m);
                                        })
                                        .await;
                                    }
                                    ws.sender.send_close();
                                    self.finish_completed(
                                        &task_id,
                                        &profile.id,
                                        started_ms,
                                        max_steps,
                                        final_steps,
                                        "completed",
                                        &summary,
                                    )
                                    .await;
                                    return;
                                }

                                ServerEvent::Error {
                                    code,
                                    message,
                                    recoverable,
                                } => {
                                    let err_txt = format!("{code}: {message}");
                                    self.emit("duplex_error", json!({
                                        "task_id": task_id,
                                        "code": code,
                                        "message": message,
                                        "recoverable": recoverable,
                                    }));
                                    self.update_duplex_status(|s| {
                                        s.last_error = Some(err_txt.clone());
                                    })
                                    .await;

                                    if code == "TOOL_PARSE_FAILED" && recoverable && !parse_fail_retried {
                                        parse_fail_retried = true;
                                        let (tel, _, _) = domain
                                            .sample_compact_telemetry(self.executor.control_core(), &self.memory)
                                            .await;
                                        let retry_evt = ClientEvent::ToolResult {
                                            call_id: last_call_id.clone(),
                                            ok: last_result_ok,
                                            result: last_result_json.clone(),
                                            telemetry: tel,
                                            request_decision: true,
                                            reasoning_effort: Some("low".into()),
                                        };
                                        let _ = ws.sender.send_text(serde_json::to_string(&retry_evt).unwrap_or_default());
                                        continue;
                                    }
                                    if code == "UPSTREAM_UNAVAILABLE" {
                                        let _ = self.executor.emergency_stop("duplex_upstream_unavailable").await;
                                        if let Some(hurl) = profile.effective_duplex_healthz_url() {
                                            let _ = fetch_gateway_healthz(&hurl, token.as_deref()).await;
                                        }
                                    }
                                    if !recoverable || code == "SESSION_EVICTED" || code == "UPSTREAM_UNAVAILABLE" {
                                        ws.sender.send_close();
                                        self.finish_with_error(&task_id, &profile.id, started_ms, max_steps, step_count, &err_txt).await;
                                        return;
                                    }
                                }

                                ServerEvent::Pong { .. } | ServerEvent::SessionReady { .. } => {}
                            }
                        }
                    }
                }

                // 4) Application-level WS keepalive ping
                _ = ping_ticker.tick() => {
                    let ping = ClientEvent::Ping { ts_ms: now_unix_ms() };
                    let _ = ws.sender.send_text(serde_json::to_string(&ping).unwrap_or_default());
                    self.update_duplex_status(|s| {
                        s.epoch_frames_sent = feeder.epoch_frames();
                        s.current_fps = feeder.current_fps();
                    })
                    .await;
                }
            }
        }
    }

    async fn handle_disconnect_fail_closed(
        &self,
        task_id: &str,
        model_id: &str,
        started_ms: u64,
        max_steps: usize,
        step_count: usize,
        reason: &str,
    ) {
        // Fail-Closed: immediately stop local robot motion when duplex WS drops unexpectedly.
        let _ = self
            .executor
            .emergency_stop(&format!("duplex_disconnected:{reason}"))
            .await;
        self.finish_with_error(
            task_id,
            model_id,
            started_ms,
            max_steps,
            step_count,
            &format!("duplex_ws_disconnected:{reason}（本机已安全停稳）"),
        )
        .await;
    }

    async fn finish_completed(
        &self,
        task_id: &str,
        model_id: &str,
        started_ms: u64,
        max_steps: usize,
        steps: usize,
        status: &str,
        summary: &str,
    ) {
        let dur = now_unix_ms().saturating_sub(started_ms);
        let outcome = json!({
            "status": status,
            "route": "video_duplex",
            "steps": steps,
            "duration_ms": dur,
            "summary": summary,
        });
        if !summary.is_empty() {
            self.memory
                .append_session_event(
                    "assistant_reply",
                    json!({ "text": summary, "model_id": model_id, "route": "video_duplex" }),
                )
                .await;
            self.emit(
                "agent_reply",
                json!({
                    "kind": "duplex_completed",
                    "task_id": task_id,
                    "model_id": model_id,
                    "text": summary,
                    "duration_ms": dur,
                }),
            );
        }
        if let Some(finished) = self.memory.finish_task(outcome.clone()).await {
            self.extractor.schedule_post_task(finished);
        }
        self.set_turn_status(TurnRuntimeStatus {
            phase: "finished".into(),
            route: Some("video_duplex".into()),
            step: steps,
            max_steps,
            task_id: Some(task_id.into()),
            model_id: Some(model_id.into()),
            current_tool: None,
            started_ms: Some(started_ms),
            updated_ms: now_unix_ms(),
            duration_ms: Some(dur),
            reason: Some(status.into()),
            summary: Some(summary.into()),
        })
        .await;
        self.update_duplex_status(|s| {
            s.ws_state = "idle".into();
            s.current_fps = 0.0;
        })
        .await;
        self.emit(
            "task_finished",
            json!({ "task_id": task_id, "outcome": outcome }),
        );
    }

    async fn finish_interrupted(
        &self,
        task_id: &str,
        model_id: &str,
        started_ms: u64,
        max_steps: usize,
        reason: &str,
    ) {
        let dur = now_unix_ms().saturating_sub(started_ms);
        self.memory
            .record_interrupt(json!({ "reason": reason, "route": "video_duplex" }))
            .await;
        self.set_turn_status(TurnRuntimeStatus {
            phase: "interrupted".into(),
            route: Some("video_duplex".into()),
            step: 0,
            max_steps,
            task_id: Some(task_id.into()),
            model_id: Some(model_id.into()),
            current_tool: None,
            started_ms: None,
            updated_ms: now_unix_ms(),
            duration_ms: Some(dur),
            reason: Some(reason.into()),
            summary: Some(format!("双工任务已中断: {reason}")),
        })
        .await;
        self.update_duplex_status(|s| {
            s.ws_state = "idle".into();
            s.current_fps = 0.0;
        })
        .await;
        self.emit(
            "agent_reply",
            json!({
                "kind": "interrupted",
                "task_id": task_id,
                "text": "",
                "reason": reason,
            }),
        );
    }

    async fn finish_with_error(
        &self,
        task_id: &str,
        model_id: &str,
        started_ms: u64,
        max_steps: usize,
        step: usize,
        err: &str,
    ) {
        let dur = now_unix_ms().saturating_sub(started_ms);
        self.memory
            .append_session_event("llm_error", json!({ "error": err, "route": "video_duplex" }))
            .await;
        self.memory.clear_active_task().await;
        self.audit.log(
            "ERROR",
            "duplex",
            "duplex_session_error",
            Some(task_id),
            format!("双工会话异常终止: {err}"),
            json!({ "model_id": model_id, "step": step, "error": err }),
        );
        self.set_turn_status(TurnRuntimeStatus {
            phase: "error".into(),
            route: Some("video_duplex".into()),
            step,
            max_steps,
            task_id: Some(task_id.into()),
            model_id: Some(model_id.into()),
            current_tool: None,
            started_ms: Some(started_ms),
            updated_ms: now_unix_ms(),
            duration_ms: Some(dur),
            reason: Some("duplex_error".into()),
            summary: Some(err.into()),
        })
        .await;
        self.update_duplex_status(|s| {
            s.ws_state = "error".into();
            s.current_fps = 0.0;
            s.last_error = Some(err.into());
        })
        .await;
        self.emit(
            "agent_error",
            json!({
                "task_id": task_id,
                "route": "video_duplex",
                "model_id": model_id,
                "error": err,
            }),
        );
    }
}

struct ActiveDuplexResetGuard(Arc<AtomicBool>);
impl Drop for ActiveDuplexResetGuard {
    fn drop(&mut self) {
        self.0.store(false, Ordering::SeqCst);
    }
}

use crate::audit::recorder::AuditRecorder;
use crate::config::{AgentConfig, ModelProfile, ThinkingLevel};
use crate::executor::action_executor::ActionExecutor;
use crate::memory::extractor::AsyncMemoryExtractor;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::events::{now_unix_ms, Priority, TurnRuntimeStatus, UiEvent};
use crate::runtime::llm_flash::{FlashLlmClient, StepOptions};
use crate::runtime::queues::DualQueueBus;
use crate::skills::registry::SkillRegistry;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;
use tokio::sync::{broadcast, RwLock};

pub struct AgentLoop {
    pub bus: Arc<DualQueueBus>,
    pub memory: Arc<ContextMemoryStore>,
    pub extractor: Arc<AsyncMemoryExtractor>,
    pub skills: Arc<RwLock<SkillRegistry>>,
    pub executor: Arc<ActionExecutor>,
    pub llm: Arc<FlashLlmClient>,
    pub config: Arc<RwLock<AgentConfig>>,
    pub audit: Arc<AuditRecorder>,
    pub turn_status: Arc<RwLock<TurnRuntimeStatus>>,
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

impl AgentLoop {
    fn emit(&self, event: &str, data: serde_json::Value) {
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

    pub async fn run_forever(&self) {
        let mut steps_in_turn: usize = 0;
        let mut turn_active: bool = false;
        let mut active_epoch: u64 = self.bus.current_epoch();
        let mut epoch_rx = self.bus.subscribe_epoch();
        let mut pending_tool_calls: usize = 0;
        let mut turn_started_ms: Option<u64> = None;
        let mut turn_model_id: Option<String> = None;
        let mut turn_thinking: Option<ThinkingLevel> = None;
        let mut turn_dry_run: Option<bool> = None;
        let mut last_user_text: String = String::new();
        let mut last_active_arm: Option<String> = None;
        let mut last_locate_summary: Option<String> = None;
        let mut last_failed_tool: Option<String> = None;
        let mut consecutive_tool_fails: u32 = 0;

        loop {
            let msg = self.bus.pop_message().await;

            match msg.kind.as_str() {
                "task_start" => {
                    if msg.epoch != self.bus.current_epoch() {
                        continue;
                    }
                    active_epoch = msg.epoch;
                    turn_active = true;
                    pending_tool_calls = 0;
                    steps_in_turn = 0;
                    last_locate_summary = None;
                    last_failed_tool = None;
                    consecutive_tool_fails = 0;
                    turn_started_ms = Some(now_unix_ms());
                    turn_model_id = msg.payload["model_id"].as_str().map(str::to_string);
                    turn_thinking = msg.payload["thinking_level"]
                        .as_str()
                        .and_then(ThinkingLevel::from_str_opt);
                    turn_dry_run = msg.payload["dry_run"].as_bool();
                    last_user_text = msg.payload["goal"].as_str().unwrap_or("").to_string();
                    self.memory.start_task(msg.payload.clone()).await;
                    self.emit("task_started", msg.payload.clone());
                }
                "user_msg" => {
                    if msg.epoch != self.bus.current_epoch() {
                        continue;
                    }
                    active_epoch = msg.epoch;
                    turn_active = true;
                    pending_tool_calls = 0;
                    steps_in_turn = 0;
                    last_locate_summary = None;
                    last_failed_tool = None;
                    consecutive_tool_fails = 0;
                    turn_started_ms = Some(now_unix_ms());
                    if let Some(mid) = msg.payload["model_id"].as_str() {
                        turn_model_id = Some(mid.to_string());
                    }
                    if let Some(th) = msg.payload["thinking_level"]
                        .as_str()
                        .and_then(ThinkingLevel::from_str_opt)
                    {
                        turn_thinking = Some(th);
                    }
                    if let Some(dr) = msg.payload["dry_run"].as_bool() {
                        turn_dry_run = Some(dr);
                    }
                    last_user_text = msg.payload["text"].as_str().unwrap_or("").to_string();
                }
                "interrupt" => {
                    let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                    let max_steps = self.config.read().await.max_steps_per_turn.clamp(1, 500);
                    let reason = msg.payload["reason"]
                        .as_str()
                        .unwrap_or("interrupt")
                        .to_string();
                    active_epoch = self.bus.current_epoch();
                    turn_active = false;
                    pending_tool_calls = 0;
                    steps_in_turn = 0;
                    last_locate_summary = None;
                    last_failed_tool = None;
                    consecutive_tool_fails = 0;
                    turn_started_ms = None;
                    last_active_arm = None;
                    self.memory.record_interrupt(msg.payload.clone()).await;
                    self.set_turn_status(TurnRuntimeStatus {
                        phase: "interrupted".into(),
                        step: 0,
                        max_steps,
                        task_id: None,
                        model_id: turn_model_id.clone(),
                        current_tool: None,
                        started_ms: None,
                        updated_ms: now_unix_ms(),
                        duration_ms: dur,
                        reason: Some(reason.clone()),
                        summary: Some(format!("已中断: {reason}")),
                    })
                    .await;
                    self.emit(
                        "agent_reply",
                        json!({
                            "kind": "interrupted",
                            "text": "",
                            "reason": reason,
                            "action_only": true,
                        }),
                    );
                    continue;
                }
                "action_result" => {
                    // Hard gate: drop any stale or post-stop action_result so AgentLoop NEVER restarts after stop
                    if !turn_active || msg.epoch != active_epoch || msg.epoch != self.bus.current_epoch() {
                        continue;
                    }
                    let res = &msg.payload["result"];
                    if let Some(arm) = res["arm"]
                        .as_str()
                        .or_else(|| res["recommended_arm"].as_str())
                        .filter(|a| *a == "left" || *a == "right")
                    {
                        last_active_arm = Some(arm.to_string());
                    } else if res["left_claw"].is_number() && !res["right_claw"].is_number() {
                        last_active_arm = Some("left".into());
                    } else if res["right_claw"].is_number() && !res["left_claw"].is_number() {
                        last_active_arm = Some("right".into());
                    }
                    let mut enriched_payload = msg.payload.clone();
                    let tool_nm = msg.payload["tool"].as_str().unwrap_or("");
                    if tool_nm == "x2_ik_locate_target" && res["ok"].as_bool() == Some(true) {
                        if let Some(pt) = res["point_base_m"].as_array().filter(|a| a.len() == 3) {
                            let tgt = res["target"].as_str().unwrap_or("target");
                            let arm_rec = res["recommended_arm"].as_str().unwrap_or("?");
                            let dsrc = res["depth_source"].as_str().unwrap_or("stereo");
                            let reach = res["reachable"].as_bool().unwrap_or(false);
                            let mut ov_parts = Vec::new();
                            if let Some(ov) = res["overlays"].as_object() {
                                for cam_k in ["front_center", "stereo_left", "stereo_right"] {
                                    if let Some(np) = ov
                                        .get(cam_k)
                                        .and_then(|v| v["norm1000_point"].as_array())
                                        .filter(|a| a.len() == 2)
                                    {
                                        ov_parts.push(format!(
                                            "{cam_k}=[{:.0},{:.0}]",
                                            np[0].as_f64().unwrap_or(0.0),
                                            np[1].as_f64().unwrap_or(0.0)
                                        ));
                                    }
                                }
                            }
                            last_locate_summary = Some(format!(
                                "target='{tgt}' point_base=[{:.3},{:.3},{:.3}] arm={arm_rec} reachable={reach} src={dsrc}{}",
                                pt[0].as_f64().unwrap_or(0.0),
                                pt[1].as_f64().unwrap_or(0.0),
                                pt[2].as_f64().unwrap_or(0.0),
                                if ov_parts.is_empty() {
                                    String::new()
                                } else {
                                    format!(" 投影(0..1000): {}", ov_parts.join(" "))
                                }
                            ));
                        }
                    } else if tool_nm == "x2_locomotion_move" && res["ok"].as_bool() == Some(true) {
                        // Base moved: invalidate pre-move 3D localization anchor
                        last_locate_summary = None;
                    }
                    let st_str = msg.payload["status"].as_str().unwrap_or("ok");
                    let res_ok = msg.payload["result"]["ok"].as_bool();
                    let tool_executed = res["executed"].as_bool() == Some(true)
                        || res["execution"]["executed"].as_bool() == Some(true);
                    if st_str == "error" || res_ok == Some(false) {
                        // Only count non-executed failures (arm_moved=false / planning/collision deadlocks)
                        // toward the stuck-tool circuit breaker; executed wrist refinements or close_lift
                        // empty-grasp retries must NEVER trigger the false "arm did not move" fuse!
                        if !tool_executed {
                            if last_failed_tool.as_deref() == Some(tool_nm) {
                                consecutive_tool_fails += 1;
                            } else {
                                last_failed_tool = Some(tool_nm.to_string());
                                consecutive_tool_fails = 1;
                            }
                            let max_fails = self
                                .config
                                .read()
                                .await
                                .max_consecutive_tool_fails
                                .clamp(1, 50);
                            let warn_threshold = (max_fails / 2).max(2);
                            if consecutive_tool_fails >= warn_threshold {
                                let guard_msg = if consecutive_tool_fails >= max_fails {
                                    format!(
                                        "【熔断警告】工具 `{tool_nm}` 已连续失败 {consecutive_tool_fails}/{max_fails} 次，机械臂未产生有效动作！禁止继续重试，请立刻调用 finish_task(status='blocked') 如实向用户汇报具体阻塞原因（obstacle_direction/error）。"
                                    )
                                } else {
                                    format!(
                                        "【防死循环提醒】工具 `{tool_nm}` 已连续失败 {consecutive_tool_fails}/{max_fails} 次（arm_moved=false，手臂停在原位未动！）。禁止用相似参数原地重试，也不要误以为手臂已抬起去开合夹爪；请认真阅读 error/obstacle_direction/suggestion，采取截然不同的策略（例如切回腰间准备姿 ready_pick、换另一只手臂、改用水平 approach='front'/'inward'/'outward'，或平移避开侧墙）。"
                                    )
                                };
                                if let Some(obj) = enriched_payload
                                    .get_mut("result")
                                    .and_then(Value::as_object_mut)
                                {
                                    obj.insert("_agent_loop_guard".into(), json!(guard_msg));
                                }
                            }
                        } else {
                            // Physical motion actually executed -> clear non-moving deadlock counter
                            last_failed_tool = None;
                            consecutive_tool_fails = 0;
                        }
                    } else if matches!(
                        tool_nm,
                        "x2_ik_run_grasp"
                            | "x2_ik_run_place"
                            | "x2_arm_reach_pose"
                            | "x2_locomotion_move"
                            | "x2_reset_neutral_stand"
                    ) {
                        last_failed_tool = None;
                        consecutive_tool_fails = 0;
                    }
                    self.memory
                        .append_session_event(&msg.kind, enriched_payload)
                        .await;
                    pending_tool_calls = pending_tool_calls.saturating_sub(1);
                    if pending_tool_calls > 0 {
                        // Wait for all parallel tool calls in this step to complete before calling LLM again
                        continue;
                    }
                }
                _ => continue,
            }

            if msg.kind != "action_result" {
                self.memory
                    .append_session_event(&msg.kind, msg.payload.clone())
                    .await;
            }
            let _ = self.memory.maybe_compact_session_only().await;

            let cfg = self.config.read().await.clone();
            let max_steps = cfg.max_steps_per_turn.clamp(1, 500);

            steps_in_turn += 1;
            let active_task = self.memory.active_task_snapshot().await;
            let active_tid = active_task
                .as_ref()
                .and_then(|t| t["task_id"].as_str().map(str::to_string));

            if steps_in_turn > max_steps {
                let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                let summary = format!("达到单轮最大步数上限 ({max_steps} 步)，已自动停止");
                let outcome = json!({
                    "status": "max_steps_reached",
                    "reason": "reached_max_steps_auto_finish",
                    "steps": max_steps,
                    "max_steps": max_steps,
                    "duration_ms": dur,
                    "summary": summary,
                });
                if let Some(finished) = self.memory.finish_task(outcome.clone()).await {
                    self.extractor.schedule_post_task(finished);
                }
                self.audit.log(
                    "WARN",
                    "system",
                    "task_max_steps_reached",
                    active_tid.as_deref(),
                    &summary,
                    outcome.clone(),
                );
                self.set_turn_status(TurnRuntimeStatus {
                    phase: "finished".into(),
                    step: max_steps,
                    max_steps,
                    task_id: active_tid.clone(),
                    model_id: turn_model_id.clone(),
                    current_tool: None,
                    started_ms: turn_started_ms,
                    updated_ms: now_unix_ms(),
                    duration_ms: dur,
                    reason: Some("max_steps_reached".into()),
                    summary: Some(summary),
                })
                .await;
                turn_started_ms = None;
                turn_active = false;
                pending_tool_calls = 0;
                self.emit(
                    "task_finished",
                    json!({ "task_id": active_tid, "outcome": outcome }),
                );
                let _ = self.bus.dispatch_next_task_if_any().await;
                continue;
            }

            let dry_run = turn_dry_run.unwrap_or(cfg.dry_run_default);

            let Some(profile) = cfg.resolve_model(turn_model_id.as_deref()) else {
                let err = "no_model_configured: 请先在「Agent 配置」页面添加至少一个模型";
                self.memory
                    .append_session_event("llm_error", json!({ "error": err }))
                    .await;
                self.set_turn_status(TurnRuntimeStatus {
                    phase: "error".into(),
                    step: steps_in_turn,
                    max_steps,
                    task_id: active_tid.clone(),
                    model_id: None,
                    current_tool: None,
                    started_ms: turn_started_ms,
                    updated_ms: now_unix_ms(),
                    duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                    reason: Some("no_model_configured".into()),
                    summary: Some(err.into()),
                })
                .await;
                turn_started_ms = None;
                self.emit(
                    "agent_error",
                    json!({ "task_id": active_tid, "error": err }),
                );
                self.memory.clear_active_task().await;
                let _ = self.bus.dispatch_next_task_if_any().await;
                continue;
            };

            let thinking_level = turn_thinking
                .clone()
                .unwrap_or_else(|| profile.default_thinking_level.clone());

            self.set_turn_status(TurnRuntimeStatus {
                phase: "thinking".into(),
                step: steps_in_turn,
                max_steps,
                task_id: active_tid.clone(),
                model_id: Some(profile.id.clone()),
                current_tool: None,
                started_ms: turn_started_ms,
                updated_ms: now_unix_ms(),
                duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                reason: None,
                summary: Some(format!("模型 {} 思考决策中…", profile.id)),
            })
            .await;

            let mut loaded_skill_paths = self.memory.loaded_skill_paths().await;
            let (active_skill_name, active_skill_path, active_skill_sop, skill_index_prompt, tool_schemas) = {
                let reg = self.skills.read().await;
                let matched = reg.match_active_skill(active_task.as_ref(), Some(&last_user_text));
                let matched_path = matched.map(|s| {
                    let dir_name = s
                        .dir
                        .file_name()
                        .and_then(|n| n.to_str())
                        .unwrap_or(s.meta.name.as_str());
                    format!("{dir_name}/SKILL.md")
                });
                if active_task.is_some() {
                    if let Some(ref mp) = matched_path {
                        if !loaded_skill_paths.contains(mp) {
                            loaded_skill_paths.push(mp.clone());
                        }
                    }
                }
                (
                    matched.map(|s| s.meta.name.clone()),
                    matched_path,
                    matched.map(|s| s.body.clone()),
                    reg.skill_index_prompt_with_loaded(&loaded_skill_paths),
                    reg.tool_schemas(),
                )
            };

            // Do NOT force `UPPERBODY_REMOTE_SPLIT` / `ready_pick` on step 1 before knowing target distance:
            // raising forearms in front of the chest E1R LiDAR creates a 0.23m self-occlusion false obstacle
            // and blocks walking closer when the target is > 0.54m away. Locate in STAND_DEFAULT first,
            // walk into reach (0.38..0.44m) via `x2_locomotion_move` if needed, then enter `ready_pick`.

            let vision_labels = tokio::select! {
                biased;
                _ = wait_epoch_advanced(&mut epoch_rx, active_epoch) => {
                    turn_active = false;
                    pending_tool_calls = 0;
                    continue;
                }
                v = self.capture_live_visual_obs(
                    &cfg,
                    &profile,
                    last_active_arm.as_deref(),
                    active_task.is_some(),
                    last_locate_summary.as_deref(),
                ) => v,
            };

            let visual_window = if cfg.vision_context.enabled && profile.supports_vision {
                cfg.vision_context.history_window_frames.clamp(1, 6)
            } else {
                0
            };

            let mut prompt_bundle = self
                .memory
                .build_agent_prompt_with_vision(active_skill_sop.as_deref(), visual_window)
                .await;
            if !skill_index_prompt.is_empty() {
                prompt_bundle["skill_index"] = json!(skill_index_prompt);
            }

            let opts = StepOptions {
                thinking_level: thinking_level.clone(),
                max_output_tokens: profile.max_output_tokens,
                action_only_mode: cfg.action_only_mode,
                force_tool_choice: false,
            };

            // Cancellable LLM inference: any P0 interrupt drops this future and kills curl immediately.
            let step_res = tokio::select! {
                biased;
                _ = wait_epoch_advanced(&mut epoch_rx, active_epoch) => {
                    self.audit.log(
                        "WARN",
                        "llm",
                        "llm_aborted_by_preempt",
                        active_tid.as_deref(),
                        format!("在途 LLM 推理已被急停打断并中止 (epoch {active_epoch})"),
                        json!({ "model_id": profile.id, "step": steps_in_turn, "epoch": active_epoch }),
                    );
                    turn_active = false;
                    pending_tool_calls = 0;
                    continue;
                }
                r = self.llm.step(&profile, &cfg.system_prompt, &prompt_bundle, &tool_schemas, &opts) => r,
            };

            if self.bus.current_epoch() != active_epoch {
                turn_active = false;
                pending_tool_calls = 0;
                continue;
            }

            let reply = match step_res {
                Ok(r) => r,
                Err(err) => {
                    let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                    self.memory
                        .append_session_event("llm_error", json!({ "error": err }))
                        .await;
                    self.audit.record(
                        "llm_error",
                        active_tid.as_deref(),
                        json!({ "model_id": profile.id, "error": err }),
                    );
                    self.set_turn_status(TurnRuntimeStatus {
                        phase: "error".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: active_tid.clone(),
                        model_id: Some(profile.id.clone()),
                        current_tool: None,
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: dur,
                        reason: Some("llm_error".into()),
                        summary: Some(err.clone()),
                    })
                    .await;
                    turn_started_ms = None;
                    turn_active = false;
                    pending_tool_calls = 0;
                    self.emit(
                        "agent_error",
                        json!({
                            "task_id": active_tid,
                            "model_id": profile.id,
                            "model": profile.model,
                            "error": err,
                        }),
                    );
                    self.memory.clear_active_task().await;
                    let _ = self.bus.dispatch_next_task_if_any().await;
                    continue;
                }
            };

            let tool_names: Vec<&str> = reply.tool_calls.iter().map(|t| t.name.as_str()).collect();
            let is_chat_reply = reply.tool_calls.is_empty();

            // 1) Pure conversational turn (no tool calls): reply naturally and mark turn finished cleanly.
            if is_chat_reply {
                let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                self.audit.log(
                    "INFO",
                    "llm",
                    "llm_step",
                    active_tid.as_deref(),
                    format!(
                        "模型 {} 普通对话回复 ({}ms, CoT={}): {}",
                        reply.model_id,
                        reply.latency_ms,
                        reply.thinking_level.as_str(),
                        reply.text.chars().take(80).collect::<String>()
                    ),
                    json!({
                        "model_id": reply.model_id,
                        "model": reply.model_name,
                        "thinking_level": reply.thinking_level.as_str(),
                        "latency_ms": reply.latency_ms,
                        "mode": "chat",
                        "step": steps_in_turn,
                        "tool_calls": [],
                        "text_preview": reply.text.chars().take(200).collect::<String>(),
                        "reasoning_len": reply.reasoning.as_ref().map(|s| s.len()).unwrap_or(0),
                        "usage": reply.usage,
                    }),
                );

                if !reply.text.is_empty() {
                    self.memory
                        .append_session_event(
                            "assistant_reply",
                            json!({ "text": reply.text, "model_id": reply.model_id }),
                        )
                        .await;
                    self.emit(
                        "agent_reply",
                        json!({
                            "kind": "chat",
                            "task_id": active_tid,
                            "model_id": reply.model_id,
                            "model": reply.model_name,
                            "thinking_level": reply.thinking_level.as_str(),
                            "latency_ms": reply.latency_ms,
                            "text": reply.text,
                            "reasoning_preview": reply.reasoning.as_ref().map(|r| r.chars().take(280).collect::<String>()),
                            "vision_frames": vision_labels,
                            "vision_window": visual_window,
                            "action_only": false,
                        }),
                    );
                }

                let was_active_task = active_tid.is_some();
                if let Some(finished) = self
                    .memory
                    .finish_task(json!({
                        "status": "completed",
                        "steps": steps_in_turn,
                        "duration_ms": dur,
                        "summary": reply.text.chars().take(120).collect::<String>()
                    }))
                    .await
                {
                    self.extractor.schedule_post_task(finished);
                }

                let outcome = json!({
                    "status": "completed",
                    "kind": if was_active_task { "task_with_reply" } else { "chat" },
                    "steps": steps_in_turn,
                    "duration_ms": dur,
                    "summary": if was_active_task { "任务已结束" } else { "本轮对话已结束" },
                });
                self.set_turn_status(TurnRuntimeStatus {
                    phase: "finished".into(),
                    step: steps_in_turn,
                    max_steps,
                    task_id: active_tid.clone(),
                    model_id: Some(reply.model_id.clone()),
                    current_tool: None,
                    started_ms: turn_started_ms,
                    updated_ms: now_unix_ms(),
                    duration_ms: dur,
                    reason: Some(if was_active_task { "completed" } else { "chat_completed" }.into()),
                    summary: Some(if was_active_task {
                        format!("任务已完成（共 {steps_in_turn} 步）")
                    } else {
                        "本轮对话已结束".into()
                    }),
                })
                .await;
                turn_started_ms = None;
                turn_active = false;
                pending_tool_calls = 0;
                self.emit(
                    "task_finished",
                    json!({ "task_id": active_tid, "outcome": outcome }),
                );
                let _ = self.bus.dispatch_next_task_if_any().await;
                continue;
            }

            // 2) Tool-calling turn
            let has_non_finish_tool = reply.tool_calls.iter().any(|tc| tc.name != "finish_task");
            let current_tid = if let Some(tid) = active_tid.clone() {
                Some(tid)
            } else if has_non_finish_tool {
                let tid = format!("task_{:08x}", rand::random::<u32>());
                let spec = json!({
                    "task_id": tid,
                    "goal": last_user_text,
                    "dry_run": dry_run,
                    "model_id": profile.id,
                    "thinking_level": thinking_level.as_str(),
                });
                self.memory.start_task(spec.clone()).await;
                self.emit("task_started", spec);
                Some(tid)
            } else {
                None
            };

            self.memory
                .append_session_event(
                    "assistant_tool_calls",
                    json!({
                        "text": if cfg.action_only_mode { "" } else { &reply.text },
                        "tool_calls": reply.tool_calls,
                    }),
                )
                .await;

            self.audit.log(
                "INFO",
                "llm",
                "llm_step",
                current_tid.as_deref(),
                format!(
                    "模型 {} 决策调用工具 (第 {}/{} 步, {}ms, CoT={}) -> {}",
                    reply.model_id,
                    steps_in_turn,
                    max_steps,
                    reply.latency_ms,
                    reply.thinking_level.as_str(),
                    tool_names.join(", ")
                ),
                json!({
                    "model_id": reply.model_id,
                    "model": reply.model_name,
                    "thinking_level": reply.thinking_level.as_str(),
                    "latency_ms": reply.latency_ms,
                    "step": steps_in_turn,
                    "max_steps": max_steps,
                    "skill": active_skill_name,
                    "mode": "tool_action",
                    "tool_calls": tool_names,
                    "concise_tool_output": cfg.action_only_mode,
                    "reasoning_len": reply.reasoning.as_ref().map(|s| s.len()).unwrap_or(0),
                    "usage": reply.usage,
                }),
            );

            self.emit(
                "llm_step",
                json!({
                    "task_id": current_tid,
                    "model_id": reply.model_id,
                    "model": reply.model_name,
                    "thinking_level": reply.thinking_level.as_str(),
                    "latency_ms": reply.latency_ms,
                    "step": steps_in_turn,
                    "max_steps": max_steps,
                    "skill": active_skill_name,
                    "action_only_mode": cfg.action_only_mode,
                    "tool_calls": tool_names,
                    "text": if cfg.action_only_mode { "" } else { &reply.text },
                    "reasoning_preview": reply.reasoning.as_ref().map(|r| r.chars().take(280).collect::<String>()),
                    "vision_frames": vision_labels,
                    "vision_window": visual_window,
                    "usage": reply.usage,
                }),
            );

            let mut finished_now = false;
            pending_tool_calls = reply
                .tool_calls
                .iter()
                .filter(|tc| tc.name != "finish_task")
                .count();
            for tc in reply.tool_calls {
                if self.bus.current_epoch() != active_epoch {
                    turn_active = false;
                    pending_tool_calls = 0;
                    break;
                }
                if tc.name == "list_skills" || tc.name == "read_skill" {
                    self.set_turn_status(TurnRuntimeStatus {
                        phase: "executing_tool".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: Some(tc.name.clone()),
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                        reason: None,
                        summary: Some(format!("读取技能库 {}…", tc.name)),
                    })
                    .await;
                    let (status, ui_res, history_res) = if tc.name == "list_skills" {
                        let reg = self.skills.read().await;
                        let v = reg.list_skills_json();
                        ("ok", v.clone(), v)
                    } else {
                        let req_path = tc.arguments["path"].as_str().unwrap_or("");
                        let read_res = {
                            let reg = self.skills.read().await;
                            reg.read_skill_json(req_path)
                        };
                        match read_res {
                            Ok(v) => {
                                let canon_path = v["path"].as_str().unwrap_or(req_path).to_string();
                                let content = v["content"].as_str().unwrap_or("");
                                let bytes = v["bytes"].as_u64().unwrap_or(content.len() as u64);
                                let skill_name = v["skill"].as_str().unwrap_or("").to_string();
                                let already_active = active_task.is_some()
                                    && active_skill_path.as_deref() == Some(canon_path.as_str());
                                let already_pinned = self.memory.is_skill_loaded(&canon_path).await;
                                if already_pinned || already_active {
                                    let dedup = json!({
                                        "ok": true,
                                        "path": canon_path,
                                        "skill": skill_name,
                                        "bytes": bytes,
                                        "already_loaded": true,
                                        "note": "该技能手册已驻留在当前会话系统上下文中，请直接依据手册执行动作，无需再次调用 read_skill。"
                                    });
                                    ("ok", dedup.clone(), dedup)
                                } else {
                                    self.memory.pin_loaded_skill(&canon_path, content).await;
                                    let compact = json!({
                                        "ok": true,
                                        "path": canon_path,
                                        "skill": skill_name,
                                        "bytes": bytes,
                                        "pinned_to_session": true,
                                        "note": "技能手册已加载并常驻本会话系统上下文（不会被会话压缩清除），后续直接执行即可，无需重复 read_skill。"
                                    });
                                    ("ok", v, compact)
                                }
                            }
                            Err(err) => {
                                let e = json!({ "ok": false, "error": err });
                                ("error", e.clone(), e)
                            }
                        }
                    };
                    self.audit.record(
                        "tool_call_result",
                        current_tid.as_deref(),
                        json!({
                            "call_id": tc.id,
                            "tool": tc.name,
                            "status": status,
                            "duration_ms": 1,
                            "args": tc.arguments,
                            "path": history_res.get("path").cloned().unwrap_or(Value::Null),
                            "bytes": history_res.get("bytes").cloned().unwrap_or(Value::Null),
                            "already_loaded": history_res.get("already_loaded").cloned().unwrap_or(Value::Bool(false)),
                            "pinned_to_session": history_res.get("pinned_to_session").cloned().unwrap_or(Value::Bool(false)),
                        }),
                    );
                    self.emit(
                        "tool_call_result",
                        json!({
                            "task_id": current_tid,
                            "call_id": tc.id,
                            "tool": tc.name,
                            "status": status,
                            "duration_ms": 1,
                            "args": tc.arguments,
                            "result": ui_res,
                        }),
                    );
                    let _ = self
                        .bus
                        .push_message_if_epoch(
                            Priority::P1ActionFeedback,
                            active_epoch,
                            "action_result",
                            json!({ "tool": tc.name, "call_id": tc.id, "status": status, "result": history_res }),
                            current_tid.clone(),
                        )
                        .await;
                } else if tc.name.starts_with("memory_") {
                    self.set_turn_status(TurnRuntimeStatus {
                        phase: "executing_tool".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: Some(tc.name.clone()),
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                        reason: None,
                        summary: Some(format!("查询记忆工具 {}…", tc.name)),
                    })
                    .await;
                    let res = self.memory.dispatch_read_tool(&tc.name, &tc.arguments).await;
                    self.emit(
                        "tool_call_result",
                        json!({
                            "task_id": current_tid,
                            "call_id": tc.id,
                            "tool": tc.name,
                            "status": "ok",
                            "duration_ms": 1,
                            "args": tc.arguments,
                            "result": res,
                        }),
                    );
                    let _ = self
                        .bus
                        .push_message_if_epoch(
                            Priority::P1ActionFeedback,
                            active_epoch,
                            "action_result",
                            json!({ "tool": tc.name, "call_id": tc.id, "result": res }),
                            current_tid.clone(),
                        )
                        .await;
                } else if tc.name == "finish_task" {
                    let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                    let status_str = tc.arguments["status"]
                        .as_str()
                        .unwrap_or("completed")
                        .to_string();
                    let summary_str = tc.arguments["summary"]
                        .as_str()
                        .unwrap_or("任务已完成")
                        .to_string();
                    let mut outcome = tc.arguments.clone();
                    outcome["steps"] = json!(steps_in_turn);
                    outcome["duration_ms"] = json!(dur);
                    self.emit(
                        "tool_call_result",
                        json!({
                            "task_id": current_tid,
                            "call_id": tc.id,
                            "tool": "finish_task",
                            "status": "ok",
                            "duration_ms": 0,
                            "args": tc.arguments,
                            "result": { "ok": true },
                        }),
                    );
                    if let Some(finished) = self.memory.finish_task(outcome.clone()).await {
                        self.extractor.schedule_post_task(finished);
                    }
                    self.audit.log(
                        "INFO",
                        "system",
                        "task_finished",
                        current_tid.as_deref(),
                        format!(
                            "任务结束 (共 {steps_in_turn} 步): status={status_str} summary={summary_str}"
                        ),
                        outcome.clone(),
                    );
                    self.set_turn_status(TurnRuntimeStatus {
                        phase: "finished".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: None,
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: dur,
                        reason: Some(status_str),
                        summary: Some(summary_str),
                    })
                    .await;
                    turn_started_ms = None;
                    turn_active = false;
                    pending_tool_calls = 0;
                    last_active_arm = None;
                    last_locate_summary = None;
                    self.emit(
                        "task_finished",
                        json!({ "task_id": current_tid, "outcome": outcome }),
                    );
                    finished_now = true;
                } else {
                    if let Some(arm) = tc.arguments["arm"]
                        .as_str()
                        .filter(|a| *a == "left" || *a == "right")
                    {
                        last_active_arm = Some(arm.to_string());
                    } else if tc.arguments["left_claw"].is_number()
                        && !tc.arguments["right_claw"].is_number()
                    {
                        last_active_arm = Some("left".into());
                    } else if tc.arguments["right_claw"].is_number()
                        && !tc.arguments["left_claw"].is_number()
                    {
                        last_active_arm = Some("right".into());
                    }
                    self.set_turn_status(TurnRuntimeStatus {
                        phase: "executing_tool".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: Some(tc.name.clone()),
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                        reason: None,
                        summary: Some(format!("正在执行 {}…", tc.name)),
                    })
                    .await;
                    self.executor
                        .spawn_tool(
                            tc.id,
                            tc.name,
                            tc.arguments,
                            current_tid.clone(),
                            dry_run,
                            Some(profile.id.clone()),
                            active_epoch,
                        )
                        .await;
                }
            }

            if finished_now {
                let _ = self.bus.dispatch_next_task_if_any().await;
            }
        }
    }

    /// Automatically move into waist-level retracted-elbow horizontal neutral pose (`READY_PICK_ARM_POSE`)
    /// at the beginning of a grasping task so both arms sit safely at waist height with wrist D405 facing forward.
    #[allow(dead_code)]
    async fn ensure_waist_ready_start_pose(
        &self,
        task_id: Option<&str>,
        model_id: &str,
        turn_started_ms: Option<u64>,
        max_steps: usize,
    ) -> Option<String> {
        use edge_core::x2::{
            ARM_JOINT_NAMES, READY_PICK_ARM_POSE, X2Mode, X2ModeRequest, X2UpperBodyPreset,
            X2UpperBodyTargetRequest,
        };

        let cc = self.executor.control_core();
        let caps = cc.get_capabilities().await.ok()?;
        if caps["runtime_read_only"].as_bool().unwrap_or(true)
            || !caps["runtime_connected"].as_bool().unwrap_or(false)
            || !caps["execution_available"].as_bool().unwrap_or(false)
        {
            return None;
        }

        // Check if robot is already in upper_body_active AND close to waist-ready pose
        if let Ok(tel) = cc.get_telemetry().await {
            let state = tel["runtime"]["state"].as_str().unwrap_or("");
            if state == "upper_body_active" {
                if let Some(arr) = tel["joints"].as_array() {
                    let mut max_diff = 0.0_f64;
                    let mut matched = 0usize;
                    for (idx, jname) in ARM_JOINT_NAMES.iter().enumerate() {
                        if let Some(fb) = arr
                            .iter()
                            .find(|j| j["name"].as_str() == Some(*jname))
                            .and_then(|j| j["feedback"].as_f64())
                        {
                            max_diff = max_diff.max((fb - READY_PICK_ARM_POSE[idx]).abs());
                            matched += 1;
                        }
                    }
                    if matched == 14 && max_diff <= 0.30 {
                        return None;
                    }
                }
            }
        }

        self.set_turn_status(TurnRuntimeStatus {
            phase: "executing_tool".into(),
            step: 1,
            max_steps,
            task_id: task_id.map(str::to_string),
            model_id: Some(model_id.to_string()),
            current_tool: Some("harness:ready_pick".into()),
            started_ms: turn_started_ms,
            updated_ms: now_unix_ms(),
            duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
            reason: None,
            summary: Some("抓取任务起始：自动切入腰间后肘水平准备姿（ready_pick）…".into()),
        })
        .await;

        let mode_req = X2ModeRequest {
            request_id: format!("hrm_{:08x}", rand::random::<u32>()),
            mode: X2Mode::UpperBody,
        };
        if let Err(e) = cc.set_mode(&mode_req).await {
            self.audit.log(
                "WARN",
                "harness",
                "grasp_ready_pose_mode_failed",
                task_id,
                format!("抓取起始切入 upper_body 失败: {e}"),
                json!({ "error": e }),
            );
            return None;
        }

        let mode_deadline = tokio::time::Instant::now() + std::time::Duration::from_millis(3500);
        while tokio::time::Instant::now() < mode_deadline {
            if let Ok(tel) = cc.get_telemetry().await {
                if tel["runtime"]["state"].as_str() == Some("upper_body_active")
                    || tel["mc"]["action_desc"].as_str() == Some("UPPERBODY_REMOTE_SPLIT")
                {
                    break;
                }
            }
            tokio::time::sleep(std::time::Duration::from_millis(120)).await;
        }

        let ub_req = X2UpperBodyTargetRequest {
            request_id: format!("hrp_{:08x}", rand::random::<u32>()),
            arm_pos: None,
            head_pos: None,
            left_claw: Some(1.0),
            right_claw: Some(1.0),
            preset: Some(X2UpperBodyPreset::ReadyPick),
            max_vel_rad_s: Some(0.55),
        };
        if let Err(e) = cc.send_upper_body_target(&ub_req).await {
            self.audit.log(
                "WARN",
                "harness",
                "grasp_ready_pose_target_failed",
                task_id,
                format!("抓取起始下发腰间准备姿失败: {e}"),
                json!({ "error": e }),
            );
            return None;
        }

        self.emit(
            "manipulation_op",
            json!({
                "task_id": task_id,
                "arm": "both",
                "api": "POST /v1/x2/upper_body/target",
                "stage": "harness_ready_pick",
                "preset": "ready_pick",
                "semantic_state": "positioning_waist_ready",
            }),
        );

        let settle_deadline = tokio::time::Instant::now() + std::time::Duration::from_millis(2800);
        while tokio::time::Instant::now() < settle_deadline {
            tokio::time::sleep(std::time::Duration::from_millis(160)).await;
            if let Ok(tel) = cc.get_telemetry().await {
                if let Some(arr) = tel["joints"].as_array() {
                    let mut max_diff = 0.0_f64;
                    let mut matched = 0usize;
                    for (idx, jname) in ARM_JOINT_NAMES.iter().enumerate() {
                        if let Some(fb) = arr
                            .iter()
                            .find(|j| j["name"].as_str() == Some(*jname))
                            .and_then(|j| j["feedback"].as_f64())
                        {
                            max_diff = max_diff.max((fb - READY_PICK_ARM_POSE[idx]).abs());
                            matched += 1;
                        }
                    }
                    if matched == 14 && max_diff <= 0.16 {
                        break;
                    }
                }
            }
        }

        let note = "Harness 已在抓取任务起始阶段自动切入「腰间后肘水平准备姿 (ready_pick)」并张开双爪，腕部 D405 正视前方桌面；请直接执行纯双目 x2_ik_locate_target 并采用水平直进 approach='front' 抓取（勿走 top_down）。".to_string();
        self.audit.log(
            "INFO",
            "harness",
            "grasp_waist_ready_prepared",
            task_id,
            &note,
            json!({ "preset": "ready_pick" }),
        );
        Some(note)
    }

    /// Capture fresh multi-camera visual snapshot right before every LLM inference step.
    /// Returns concise camera labels attached to the step (empty if disabled or non-vision model).
    async fn capture_live_visual_obs(
        &self,
        cfg: &AgentConfig,
        profile: &ModelProfile,
        active_arm: Option<&str>,
        has_active_task: bool,
        last_locate_summary: Option<&str>,
    ) -> Vec<String> {
        let vc = &cfg.vision_context;
        if !vc.enabled || !profile.supports_vision {
            return Vec::new();
        }

        let tel = self.executor.control_core().get_telemetry().await.ok();
        let runtime_state = tel
            .as_ref()
            .and_then(|t| t["runtime"]["state"].as_str())
            .unwrap_or("unknown")
            .to_string();
        let mut joint_map: BTreeMap<String, f64> = BTreeMap::new();
        if let Some(arr) = tel.as_ref().and_then(|t| t["joints"].as_array()) {
            for j in arr {
                if let (Some(name), Some(fb)) = (j["name"].as_str(), j["feedback"].as_f64()) {
                    if fb.is_finite() {
                        joint_map.insert(name.to_string(), fb);
                    }
                }
            }
        }
        let head_yaw = joint_map.get("head_yaw_joint").copied().unwrap_or(0.0);
        let head_pitch = joint_map.get("head_pitch_joint").copied().unwrap_or(0.0);
        let left_claw = joint_map.get("left_claw_joint").copied();
        let right_claw = joint_map.get("right_claw_joint").copied();
        let left_tcp_z = load_persisted_tcp_z_m("left");
        let right_tcp_z = load_persisted_tcp_z_m("right");
        let left_tcp = compute_x2_tcp_base_m_with_offset(&joint_map, "left", left_tcp_z);
        let right_tcp = compute_x2_tcp_base_m_with_offset(&joint_map, "right", right_tcp_z);

        let bev_val = self.executor.control_core().get_lidar_bev().await.ok();
        let lidar_nearest_val = tel
            .as_ref()
            .and_then(|t| t.get("lidar"))
            .and_then(|l| l.get("nearest_m"))
            .filter(|v| v.is_object())
            .cloned()
            .or_else(|| {
                bev_val
                    .as_ref()
                    .and_then(|b| b.get("nearest_m"))
                    .filter(|v| v.is_object())
                    .cloned()
            });
        let floor_nearest_val = bev_val
            .as_ref()
            .and_then(|b| b.get("floor_nearest_m"))
            .filter(|v| v.is_object())
            .cloned();

        let mut cameras = if vc.cameras.is_empty() {
            vec![
                "front_center".to_string(),
                "stereo_left".to_string(),
                "stereo_right".to_string(),
            ]
        } else {
            vc.cameras.clone()
        };

        if vc.include_active_wrist {
            let push_unique = |list: &mut Vec<String>, cam: &str| {
                if !list.iter().any(|c| c == cam) {
                    list.push(cam.to_string());
                }
            };
            // Always attach BOTH wrist D405 cameras (active arm first) so the VLM has full
            // first-person close-range visibility on every manipulation/reasoning step.
            match active_arm {
                Some("right") => {
                    push_unique(&mut cameras, "wrist_right_rgb");
                    push_unique(&mut cameras, "wrist_left_rgb");
                }
                _ if has_active_task || active_arm.is_some() || runtime_state == "upper_body_active" => {
                    push_unique(&mut cameras, "wrist_left_rgb");
                    push_unique(&mut cameras, "wrist_right_rgb");
                }
                _ => {
                    push_unique(&mut cameras, "wrist_left_rgb");
                    push_unique(&mut cameras, "wrist_right_rgb");
                }
            }
        }

        let snap = match self
            .executor
            .control_core()
            .get_llm_vision_snapshot(&cameras, vc.max_width, vc.coord_grid_overlay, true)
            .await
        {
            Ok(v) => v,
            Err(err) => {
                self.audit.log(
                    "WARN",
                    "vision",
                    "vision_snapshot_failed",
                    None,
                    format!("拉取实时视觉快照失败，本步降级为纯文本: {err}"),
                    json!({ "cameras": cameras, "error": err }),
                );
                return Vec::new();
            }
        };

        let Some(frames) = snap["frames"].as_array().filter(|a| !a.is_empty()) else {
            return Vec::new();
        };

        let mut labels = Vec::with_capacity(frames.len());
        let mut cam_notes = Vec::with_capacity(frames.len());
        for (idx, f) in frames.iter().enumerate() {
            let cid = f["camera"].as_str().unwrap_or("cam");
            let grid = f["coord_grid"].as_bool().unwrap_or(false);
            let w = f["width"].as_u64().unwrap_or(0);
            let h = f["height"].as_u64().unwrap_or(0);
            let active_tag = match (cid, active_arm) {
                ("wrist_left_rgb", Some("left")) | ("wrist_right_rgb", Some("right")) => "[当前操作手] ",
                _ => "",
            };
            let note = match cid {
                "front_center" if grid => format!(
                    "图{}=front_center({w}x{h} 中眼正置辅助观察, 含0..1000网格；注意中眼无畸变参数，3D定位请优先从 stereo_left 读点)",
                    idx + 1
                ),
                "front_center" => format!("图{}=front_center({w}x{h} 中眼正置前视)", idx + 1),
                "stereo_left" if grid => format!(
                    "图{}=stereo_left({w}x{h} 【主双目定位眼】左眼双目正置, 出厂精准鱼眼内参, 含0..1000坐标网格；调用 x2_ik_locate_target 务必优先传 camera='stereo_left' 并从本图读出目标腰部坐标)",
                    idx + 1
                ),
                "stereo_left" => format!("图{}=stereo_left({w}x{h} 左眼双目正置)", idx + 1),
                "stereo_right" if grid => format!(
                    "图{}=stereo_right({w}x{h} 右眼双目正置, 与左眼组成纯双目立体视觉对)",
                    idx + 1
                ),
                "stereo_right" => format!("图{}=stereo_right({w}x{h} 右眼双目正置)", idx + 1),
                "rgbd_rgb" if grid => format!(
                    "图{}=rgbd_rgb({w}x{h} 脚部RGB-D正置, 含0..1000网格, 主要用于近地/脚部观察)",
                    idx + 1
                ),
                "rgbd_rgb" => format!("图{}=rgbd_rgb({w}x{h} 脚部RGB-D正置)", idx + 1),
                "wrist_left_rgb" => format!(
                    "图{}=wrist_left_rgb({active_tag}{w}x{h} 左夹爪D405正置微距, 含0..1000网格与绿色抓口十字准星GRASP(500,450), 夹爪从画面正下方伸入、抓口在中上方(500,450); 用于抓前2~4cm精对准与抓后确认悬空)",
                    idx + 1
                ),
                "wrist_right_rgb" => format!(
                    "图{}=wrist_right_rgb({active_tag}{w}x{h} 右夹爪D405正置微距, 含0..1000网格与绿色抓口十字准星GRASP(500,450), 夹爪从画面正下方伸入、抓口在中上方(500,450); 用于抓前2~4cm精对准与抓后确认悬空)",
                    idx + 1
                ),
                other => format!("图{}={other}({w}x{h})", idx + 1),
            };
            cam_notes.push(note);
            labels.push(if grid { format!("{cid}(grid)") } else { cid.to_string() });
        }

        let claws_str = format!(
            "L={}, R={}",
            left_claw.map(|v| format!("{v:.2}")).unwrap_or_else(|| "-".into()),
            right_claw.map(|v| format!("{v:.2}")).unwrap_or_else(|| "-".into()),
        );
        let fmt_tcp = |tcp: Option<[f64; 3]>| -> String {
            match tcp {
                Some([x, y, z]) => format!("[{x:.3},{y:.3},{z:.3}]m"),
                None => "unknown".into(),
            }
        };
        let fmt_lidar_val = |k: &str| -> String {
            lidar_nearest_val
                .as_ref()
                .and_then(|o| o.get(k))
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite())
                .map(|v| format!("{v:.2}"))
                .unwrap_or_else(|| "-".into())
        };
        let lidar_str = format!(
            "F={}, L={}, R={}, B={}",
            fmt_lidar_val("front"),
            fmt_lidar_val("left"),
            fmt_lidar_val("right"),
            fmt_lidar_val("rear"),
        );
        let floor_str = match floor_nearest_val.as_ref() {
            Some(fl) if !fl["stale"].as_bool().unwrap_or(true) => {
                if fl["dropoff"].as_bool().unwrap_or(false) {
                    "⚠落差/台阶!".to_string()
                } else {
                    let cf = fl["corridor_front"]
                        .as_f64()
                        .or_else(|| fl["front"].as_f64());
                    match cf {
                        Some(v) if v.is_finite() => format!("{v:.2}m"),
                        _ => "空旷".to_string(),
                    }
                }
            }
            _ => "—".to_string(),
        };
        let arm_self_occ_hint = if runtime_state == "upper_body_active" {
            "（注意：当前抬臂态下 chest_lidar 前向 <0.45m 多为自身前臂遮挡，前方真实地面空旷度请看 floor_rgbd_corridor；调用 x2_locomotion_move 会自动先收臂回 stand 再检测障碍）"
        } else {
            ""
        };
        let locate_note = match last_locate_summary {
            Some(loc) if runtime_state == "upper_body_active" => format!(
                "\n[上次有效定位锚点] {loc}（当前已抬臂：请结合上方 left_tcp/right_tcp 实测坐标与 wrist_rgb 绿色准星 GRASP(500,450) 判断相对偏差并用 x2_arm_reach_pose(delta_base=...) 微调，切勿在未核对当前 TCP 高度时盲目大步抬高）"
            ),
            Some(loc) => format!("\n[上次有效定位锚点] {loc}"),
            None => String::new(),
        };
        let caption = format!(
            "[实时视觉观测 | mode={runtime_state} | head=(yaw={head_yaw:.2}, pitch={head_pitch:.2})rad | claws=({claws_str})]\n\
             [本体与激光雷达实测] left_tcp={} | right_tcp={} | chest_lidar_nearest=({lidar_str})m | floor_rgbd_corridor={floor_str}{arm_self_occ_hint}\n\
             第一人称正置坐标系：画面左半边=机器人左手侧(+Y)，右半边=机器人右手侧(-Y)；腕部图 GRASP(500,450) 目标在准星右方→-Y、左方→+Y、上方→+Z、下方→-Z（近距 10~15cm 处约 100 网格 ≈ 2.2cm，推荐按 2~5cm 稳健渐进微调，确认瓶身进入两指正中央后再闭爪）。\n\
             {}{locate_note}",
            fmt_tcp(left_tcp),
            fmt_tcp(right_tcp),
            cam_notes.join("；")
        );
        let meta = json!({
            "cameras": labels,
            "runtime_state": runtime_state,
            "head_q_rad": [head_yaw, head_pitch],
            "active_arm": active_arm,
            "left_tcp_base_m": left_tcp,
            "right_tcp_base_m": right_tcp,
            "lidar_nearest_m": lidar_nearest_val,
            "floor_nearest_m": floor_nearest_val,
            "coord_grid": vc.coord_grid_overlay,
        });
        let keep = vc.history_window_frames.clamp(1, 6);
        self.memory
            .append_visual_observation(caption, meta, frames.clone(), keep)
            .await;

        labels
    }
}

/// Detect whether a user instruction is a grasping/picking/manipulation request that should
/// start from the waist-level retracted-elbow horizontal neutral pose (`READY_PICK_ARM_POSE`).
#[allow(dead_code)]
fn is_grasp_task_intent(text: &str) -> bool {
    let t = text.trim().to_lowercase();
    if t.is_empty() {
        return false;
    }
    let has_grasp = ["抓", "拿", "夹", "取", "捡", "递", "grasp", "pick", "grab"]
        .iter()
        .any(|kw| t.contains(kw));
    if !has_grasp {
        return false;
    }
    // Exclude stop/cancel phrases even if they mention "停止抓取"
    for stop_kw in ["停止", "停下", "急停", "取消", "别抓", "不要抓", "stop", "cancel", "abort"] {
        if t.contains(stop_kw) {
            return false;
        }
    }
    true
}

/// Read persisted TCP Z offset (meters, negative along wrist_roll_link -Z) from calibration YAML if present.
fn load_persisted_tcp_z_m(side: &str) -> f64 {
    let default_z = -0.18;
    let cal_path = std::env::var("X2_CALIBRATION_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| std::path::PathBuf::from("/home/agi/embodied_edge/config/calibration"))
        .join("head_cameras_extrinsics.yaml");
    let Ok(raw) = std::fs::read_to_string(cal_path) else {
        return default_z;
    };
    let mut in_tcps = false;
    let mut in_side = false;
    let mut seq_idx = 0usize;
    let side_hdr = format!("{side}:");
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let indent = line.len() - line.trim_start().len();
        if indent == 0 {
            in_tcps = trimmed == "tcp_offsets_m:";
            in_side = false;
            continue;
        }
        if !in_tcps {
            continue;
        }
        if trimmed == side_hdr {
            in_side = true;
            seq_idx = 0;
            continue;
        }
        if in_side {
            if let Some(rest) = trimmed.strip_prefix("- ") {
                if seq_idx == 2 {
                    if let Ok(z) = rest.trim().parse::<f64>() {
                        if z.is_finite() && (-0.28..=-0.05).contains(&z) {
                            return z;
                        }
                    }
                    return default_z;
                }
                seq_idx += 1;
            } else if trimmed.ends_with(':') {
                in_side = false;
            }
        }
    }
    default_z
}

/// Exact URDF forward kinematics for Lingxi X2 Ultra (`resources/robots/x2/urdf/x2_ultra.urdf`),
/// computing `{left,right}_gripper_tcp` position in `base_link` including the 3-DOF waist chain.
pub fn compute_x2_tcp_base_m(joints: &BTreeMap<String, f64>, side: &str) -> Option<[f64; 3]> {
    compute_x2_tcp_base_m_with_offset(joints, side, -0.14)
}

pub fn compute_x2_tcp_base_m_with_offset(
    joints: &BTreeMap<String, f64>,
    side: &str,
    tcp_z_m: f64,
) -> Option<[f64; 3]> {
    struct RevoluteLink {
        joint: &'static str,
        xyz: [f64; 3],
        rpy: [f64; 3],
        axis: [f64; 3],
    }

    const WAIST_CHAIN: [RevoluteLink; 3] = [
        RevoluteLink {
            joint: "waist_yaw_joint",
            xyz: [0.0, 0.0, 0.0670600000000297],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "waist_pitch_joint",
            xyz: [0.0, 0.0, 0.0880106468356499],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "waist_roll_joint",
            xyz: [0.0, 0.0, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
    ];

    const LEFT_ARM_CHAIN: [RevoluteLink; 7] = [
        RevoluteLink {
            joint: "left_shoulder_pitch_joint",
            xyz: [0.00329906676354264, 0.143031506663431, 0.241647721005027],
            rpy: [0.209439453777995, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "left_shoulder_roll_joint",
            xyz: [-0.000499991072907324, 0.0495, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
        RevoluteLink {
            joint: "left_shoulder_yaw_joint",
            xyz: [0.00122423638490546, 0.0, -0.121194848262102],
            rpy: [0.0, -0.00597565694965793, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "left_elbow_joint",
            xyz: [0.0140000000488655, 0.000199986464082369, -0.0829500000002385],
            rpy: [0.0, 0.00597565694965793, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "left_wrist_yaw_joint",
            xyz: [-0.0132797235062217, -9.75487744990788e-5, -0.120575783591803],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "left_wrist_pitch_joint",
            xyz: [0.000490001227040848, 0.0, -0.0819985359552045],
            rpy: [0.0, -0.00597566028430406, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "left_wrist_roll_joint",
            xyz: [0.0, 0.0, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
    ];

    const RIGHT_ARM_CHAIN: [RevoluteLink; 7] = [
        RevoluteLink {
            joint: "right_shoulder_pitch_joint",
            xyz: [0.00330093831251838, -0.143030971450747, 0.241648201390685],
            rpy: [-0.209442812383636, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "right_shoulder_roll_joint",
            xyz: [-0.000499999994070091, -0.0495000000000002, 0.0],
            rpy: [0.0, 0.000154003092926045, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
        RevoluteLink {
            joint: "right_shoulder_yaw_joint",
            xyz: [0.000499999999999765, 0.0, -0.121199999999934],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "right_elbow_joint",
            xyz: [0.0139999999999662, -0.0002000000000143, -0.0829500000000745],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "right_wrist_yaw_joint",
            xyz: [-0.0140000017961392, 9.7526096753231e-5, -0.120694276209686],
            rpy: [0.0, 0.0, 3.27341906322599e-5],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "right_wrist_pitch_joint",
            xyz: [0.0, 0.0, -0.081799999999999],
            rpy: [0.0, 0.0, -3.27341932546355e-5],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "right_wrist_roll_joint",
            xyz: [0.0, 0.0, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
    ];

    let arm_chain: &[RevoluteLink] = match side {
        "left" => &LEFT_ARM_CHAIN,
        "right" => &RIGHT_ARM_CHAIN,
        _ => return None,
    };

    // Require at least the arm's primary shoulder & elbow feedback to exist in telemetry.
    if !joints.contains_key(arm_chain[0].joint) || !joints.contains_key(arm_chain[3].joint) {
        return None;
    }

    fn mat3_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
        let mut c = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        c
    }

    fn mat3_vec(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }

    fn rpy_to_mat3(rpy: [f64; 3]) -> [[f64; 3]; 3] {
        let (sr, cr) = rpy[0].sin_cos();
        let (sp, cp) = rpy[1].sin_cos();
        let (sy, cy) = rpy[2].sin_cos();
        let rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]];
        let ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]];
        let rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]];
        mat3_mul(mat3_mul(rz, ry), rx)
    }

    fn axis_angle_to_mat3(axis: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
        let norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        if norm < 1e-12 || angle.abs() < 1e-15 {
            return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        }
        let (x, y, z) = (axis[0] / norm, axis[1] / norm, axis[2] / norm);
        let (s, c) = angle.sin_cos();
        let omc = 1.0 - c;
        [
            [c + x * x * omc, x * y * omc - z * s, x * z * omc + y * s],
            [y * x * omc + z * s, c + y * y * omc, y * z * omc - x * s],
            [z * x * omc - y * s, z * y * omc + x * s, c + z * z * omc],
        ]
    }

    let mut rot = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut pos = [0.0; 3];

    for link in WAIST_CHAIN.iter().chain(arm_chain.iter()) {
        let dp = mat3_vec(rot, link.xyz);
        pos = [pos[0] + dp[0], pos[1] + dp[1], pos[2] + dp[2]];
        rot = mat3_mul(rot, rpy_to_mat3(link.rpy));
        let q = joints.get(link.joint).copied().unwrap_or(0.0);
        rot = mat3_mul(rot, axis_angle_to_mat3(link.axis, q));
    }

    // OmniPicker TCP offset [0.0, 0.0, tcp_z_m] in {left,right}_wrist_roll_link
    let tcp_dp = mat3_vec(rot, [0.0, 0.0, tcp_z_m]);
    Some([pos[0] + tcp_dp[0], pos[1] + tcp_dp[1], pos[2] + tcp_dp[2]])
}

#[cfg(test)]
mod tests {
    use super::compute_x2_tcp_base_m;
    use std::collections::BTreeMap;

    #[test]
    fn x2_tcp_fk_matches_urdf_zero_and_nonzero_poses() {
        let mut q = BTreeMap::new();
        for name in [
            "waist_yaw_joint",
            "waist_pitch_joint",
            "waist_roll_joint",
            "left_shoulder_pitch_joint",
            "left_shoulder_roll_joint",
            "left_shoulder_yaw_joint",
            "left_elbow_joint",
            "left_wrist_yaw_joint",
            "left_wrist_pitch_joint",
            "left_wrist_roll_joint",
            "right_shoulder_pitch_joint",
            "right_shoulder_roll_joint",
            "right_shoulder_yaw_joint",
            "right_elbow_joint",
            "right_wrist_yaw_joint",
            "right_wrist_pitch_joint",
            "right_wrist_roll_joint",
        ] {
            q.insert(name.to_string(), 0.0);
        }
        let l0 = compute_x2_tcp_base_m(&q, "left").expect("left tcp");
        let r0 = compute_x2_tcp_base_m(&q, "right").expect("right tcp");
        // Exact match against x2_ultra.urdf zero-pose FK (< 1e-6 m)
        let exp_l0 = [0.006565605141515722, 0.30520106782135814, -0.12765503273059514];
        let exp_r0 = [0.0032167516074119965, -0.30520499429110265, -0.12766653824376928];
        for i in 0..3 {
            assert!((l0[i] - exp_l0[i]).abs() < 1e-6, "l0[{i}]: {l0:?} vs {exp_l0:?}");
            assert!((r0[i] - exp_r0[i]).abs() < 1e-6, "r0[{i}]: {r0:?} vs {exp_r0:?}");
        }

        // Exact match against x2_ultra.urdf with non-zero 3-DOF waist + 7-DOF right arm
        q.insert("waist_yaw_joint".into(), 0.12);
        q.insert("waist_pitch_joint".into(), 0.08);
        q.insert("waist_roll_joint".into(), -0.05);
        q.insert("right_shoulder_pitch_joint".into(), -0.6);
        q.insert("right_shoulder_roll_joint".into(), -0.2);
        q.insert("right_shoulder_yaw_joint".into(), 0.15);
        q.insert("right_elbow_joint".into(), -1.2);
        q.insert("right_wrist_yaw_joint".into(), 0.3);
        q.insert("right_wrist_pitch_joint".into(), -0.25);
        q.insert("right_wrist_roll_joint".into(), 0.1);
        let r1 = compute_x2_tcp_base_m(&q, "right").expect("right raised");
        let exp_r1 = [0.4864905324406181, -0.13280807368832592, 0.29914635071704476];
        for i in 0..3 {
            assert!((r1[i] - exp_r1[i]).abs() < 1e-6, "r1[{i}]: {r1:?} vs {exp_r1:?}");
        }
    }
}

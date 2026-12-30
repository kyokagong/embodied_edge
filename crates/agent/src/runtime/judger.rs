use crate::audit::recorder::AuditRecorder;
use crate::config::AgentConfig;
use crate::executor::action_executor::ActionExecutor;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::events::{now_unix_ms, JudgeDecision, PerceptionEvent, Priority, UiEvent};
use crate::runtime::queues::DualQueueBus;
use serde_json::{json, Value};
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};
use tokio::sync::{broadcast, RwLock};

pub struct TaskJudger {
    bus: Arc<DualQueueBus>,
    memory: Arc<ContextMemoryStore>,
    executor: Arc<ActionExecutor>,
    config: Arc<RwLock<AgentConfig>>,
    audit: Arc<AuditRecorder>,
    ui_tx: broadcast::Sender<UiEvent>,
    active_duplex: Arc<AtomicBool>,
}

impl TaskJudger {
    pub fn new(
        bus: Arc<DualQueueBus>,
        memory: Arc<ContextMemoryStore>,
        executor: Arc<ActionExecutor>,
        config: Arc<RwLock<AgentConfig>>,
        audit: Arc<AuditRecorder>,
        ui_tx: broadcast::Sender<UiEvent>,
    ) -> Self {
        Self::with_duplex_flag(
            bus,
            memory,
            executor,
            config,
            audit,
            ui_tx,
            Arc::new(AtomicBool::new(false)),
        )
    }

    pub fn with_duplex_flag(
        bus: Arc<DualQueueBus>,
        memory: Arc<ContextMemoryStore>,
        executor: Arc<ActionExecutor>,
        config: Arc<RwLock<AgentConfig>>,
        audit: Arc<AuditRecorder>,
        ui_tx: broadcast::Sender<UiEvent>,
        active_duplex: Arc<AtomicBool>,
    ) -> Self {
        Self {
            bus,
            memory,
            executor,
            config,
            audit,
            ui_tx,
            active_duplex,
        }
    }

    pub fn is_duplex_session_active(&self) -> bool {
        self.active_duplex.load(Ordering::SeqCst)
    }

    pub async fn submit_steer(
        &self,
        text: &str,
        preempt: bool,
        reasoning_effort: Option<&str>,
    ) -> Result<Option<String>, String> {
        let trimmed = text.trim();
        if trimmed.is_empty() {
            return Err("empty_steer_text".into());
        }
        // Still enforce L0 stop keywords even on explicit steer endpoint!
        let text_lower = trimmed.to_lowercase();
        let keywords = self.config.read().await.safety_keywords.clone();
        if keywords
            .iter()
            .any(|k| !k.trim().is_empty() && text_lower.contains(&k.to_lowercase()))
        {
            self.manual_interrupt(&format!("l0_stop_keyword:{trimmed}"))
                .await;
            return Ok(None);
        }
        if !self.is_duplex_session_active() {
            return Err("no_active_duplex_session".into());
        }
        let tid = self.memory.active_task_id().await;
        self.bus
            .push_message(
                Priority::P2ActiveMessage,
                "steer",
                json!({
                    "text": trimmed,
                    "preempt": preempt,
                    "reasoning_effort": reasoning_effort,
                }),
                tid.clone(),
            )
            .await;
        self.emit(
            "judger_decision",
            json!({
                "source": "console.steer",
                "text": trimmed,
                "decision": "enqueue_message",
                "label": "实时双工纠偏 (task.steer)",
                "task_id": tid,
            }),
        );
        Ok(tid)
    }

    fn emit(&self, event: &str, data: Value) {
        let _ = self.ui_tx.send(UiEvent {
            event: event.to_string(),
            ts_ms: now_unix_ms(),
            data,
        });
    }

    pub async fn handle_event(&self, ev: PerceptionEvent) -> (JudgeDecision, Option<String>) {
        // 1) SLAM pose directly refreshes real-time slot, zero LLM cost
        if ev.source == "visual.slam" {
            self.memory.update_slam_snapshot(ev.payload).await;
            return (JudgeDecision::UpdateMemoryOnly, None);
        }

        // 2) L0 deterministic fast-path (<10ms): stop keywords or imminent collision -> POST /v1/stop
        let text = ev.payload["text"].as_str().unwrap_or_default();
        let text_lower = text.to_lowercase();
        let imminent = ev.payload["hazard_flags"]
            .as_array()
            .is_some_and(|arr| arr.iter().any(|v| v.as_str() == Some("imminent_collision")));

        let keywords = self.config.read().await.safety_keywords.clone();
        let hit_stop_kw = keywords
            .iter()
            .any(|k| !k.trim().is_empty() && text_lower.contains(&k.to_lowercase()));

        if imminent || hit_stop_kw {
            let reason = if imminent {
                "l0_imminent_collision".to_string()
            } else {
                format!("l0_stop_keyword:{text}")
            };
            // Preempt run_epoch & flush ALL queued messages/tasks FIRST so nothing stale can dispatch
            self.bus.preempt_and_clear(&reason, ev.payload.clone()).await;
            let _ = self.executor.emergency_stop(&reason).await;
            self.emit(
                "judger_decision",
                json!({
                    "event_id": ev.event_id,
                    "source": ev.source,
                    "text": text,
                    "decision": "preempt_interrupt",
                    "label": "L0 确定性急停打断 (P0)",
                    "reason": reason,
                }),
            );
            self.audit.record(
                "judger_l0_interrupt",
                None,
                json!({ "event_id": ev.event_id, "text": text, "reason": reason }),
            );
            return (JudgeDecision::PreemptInterrupt, None);
        }

        if ev.source == "listener.asr" && !ev.is_final {
            return (JudgeDecision::Drop, None);
        }

        if ev.source == "visual.summary" {
            self.memory.append_observation_buffer(ev.payload).await;
            return (JudgeDecision::UpdateMemoryOnly, None);
        }

        if text.trim().is_empty() {
            return (JudgeDecision::Drop, None);
        }

        // 3) L1 Natural routing using shared active_task + SLAM view:
        //    - When idle (no physical task running): route directly as P2 user message so LLM
        //      can freely decide whether this is normal conversation or a physical robot task.
        //    - When a physical task is actively executing: supplements go to P2, new requests queue in FIFO TaskQueue.
        let view = self.memory.build_judger_view().await;
        if view.active_task.is_none() {
            self.bus
                .push_message(Priority::P2ActiveMessage, "user_msg", ev.payload.clone(), None)
                .await;
            self.emit(
                "judger_decision",
                json!({
                    "event_id": ev.event_id,
                    "source": ev.source,
                    "text": text,
                    "decision": "enqueue_message",
                    "label": "送入 LLM 意图识别 (P2)",
                    "queued": false,
                }),
            );
            self.audit.record(
                "judger_route_message",
                None,
                json!({ "event_id": ev.event_id, "text": text }),
            );
            return (JudgeDecision::EnqueueMessage, None);
        }

        // In active Video-Duplex mode, route any non-stop user text directly as real-time task.steer
        // so the 4x4090 gateway can preempt in-flight inference (~20ms) and replan immediately.
        if self.is_duplex_session_active() {
            let tid = view
                .active_task
                .as_ref()
                .and_then(|t| t["task_id"].as_str().map(str::to_string));
            let mut steer_payload = ev.payload.clone();
            if let Some(obj) = steer_payload.as_object_mut() {
                obj.entry("preempt").or_insert(json!(true));
            }
            self.bus
                .push_message(
                    Priority::P2ActiveMessage,
                    "steer",
                    steer_payload,
                    tid.clone(),
                )
                .await;
            self.emit(
                "judger_decision",
                json!({
                    "event_id": ev.event_id,
                    "source": ev.source,
                    "text": text,
                    "decision": "enqueue_message",
                    "label": "实时双工纠偏 (task.steer)",
                    "task_id": tid,
                }),
            );
            self.audit.record(
                "judger_route_steer",
                tid.as_deref(),
                json!({ "event_id": ev.event_id, "text": text }),
            );
            return (JudgeDecision::EnqueueMessage, tid);
        }

        let is_supplement = text_lower.starts_with("改为")
            || text_lower.starts_with("换成")
            || text_lower.starts_with("补充")
            || text_lower.starts_with("慢一点")
            || text_lower.starts_with("轻一点");

        if is_supplement {
            let tid = view
                .active_task
                .as_ref()
                .and_then(|t| t["task_id"].as_str().map(str::to_string));
            self.bus
                .push_message(
                    Priority::P2ActiveMessage,
                    "user_msg",
                    ev.payload.clone(),
                    tid.clone(),
                )
                .await;
            self.emit(
                "judger_decision",
                json!({
                    "event_id": ev.event_id,
                    "source": ev.source,
                    "text": text,
                    "decision": "enqueue_message",
                    "label": "当前任务补充消息 (P2)",
                    "task_id": tid,
                }),
            );
            return (JudgeDecision::EnqueueMessage, tid);
        }

        let tid = format!("task_{:08x}", rand::random::<u32>());
        let spec = json!({
            "task_id": tid,
            "goal": text.trim(),
            "dry_run": ev.payload["dry_run"].as_bool(),
            "model_id": ev.payload["model_id"],
            "thinking_level": ev.payload["thinking_level"],
            "raw_event": ev.payload,
        });
        self.bus.push_task(spec).await;
        self.emit(
            "judger_decision",
            json!({
                "event_id": ev.event_id,
                "source": ev.source,
                "text": text,
                "decision": "enqueue_task",
                "label": "任务执行中 → 进 Task Queue 排队",
                "task_id": tid,
                "queued": true,
            }),
        );
        self.audit.record(
            "judger_route_task",
            Some(&tid),
            json!({ "event_id": ev.event_id, "text": text, "queued": true }),
        );
        (JudgeDecision::EnqueueTask, Some(tid))
    }

    pub async fn manual_interrupt(&self, reason: &str) {
        // 1) Immediately bump run_epoch, wake in-flight LLM select! cancellers, and drain queues
        self.bus
            .preempt_and_clear(reason, json!({ "source": "manual_interrupt" }))
            .await;
        // 2) Cancel ALL running tool subprocesses and trigger hardware POST /v1/stop
        //    (if invoked by control-core's own /v1/stop callback, skip redundant POST /v1/stop)
        if reason.starts_with("control_core_stop:") {
            let _ = self.executor.cancel_active_action(reason).await;
        } else {
            let _ = self.executor.emergency_stop(reason).await;
        }
        self.emit(
            "judger_decision",
            json!({
                "source": "console.interrupt",
                "decision": "preempt_interrupt",
                "label": "手动打断当前任务 (P0)",
                "reason": reason,
            }),
        );
    }

    pub async fn cancel_without_hardware_stop(&self, reason: &str) {
        self.bus
            .preempt_and_clear(reason, json!({ "source": reason }))
            .await;
        let _ = self.executor.cancel_active_action(reason).await;
    }
}

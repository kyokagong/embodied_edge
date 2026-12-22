pub mod audit;
pub mod config;
pub mod executor;
pub mod http_bridge;
pub mod memory;
pub mod perception;
pub mod runtime;
pub mod skills;

#[cfg(test)]
mod tests {
    use crate::audit::recorder::AuditRecorder;
    use crate::config::AgentConfig;
    use crate::executor::action_executor::ActionExecutor;
    use crate::executor::control_core_client::ControlCoreClient;
    use crate::memory::store::ContextMemoryStore;
    use crate::runtime::events::{JudgeDecision, PerceptionEvent, Priority};
    use crate::runtime::judger::TaskJudger;
    use crate::runtime::queues::DualQueueBus;
    use crate::skills::registry::{parse_skill_md, SkillRegistry};
    use serde_json::json;
    use std::path::Path;
    use std::sync::Arc;
    use tokio::sync::{broadcast, RwLock};

    #[tokio::test]
    async fn dual_queue_bus_orders_p0_before_p3() {
        let bus = DualQueueBus::new();
        bus.push_message(Priority::P3DispatchedTask, "task_start", json!({"n": 1}), None)
            .await;
        bus.push_message(Priority::P2ActiveMessage, "user_msg", json!({"n": 2}), None)
            .await;
        bus.push_message(Priority::P0SafetyInterrupt, "interrupt", json!({"n": 3}), None)
            .await;

        let first = bus.pop_message().await;
        assert_eq!(first.priority, Priority::P0SafetyInterrupt);
        let second = bus.pop_message().await;
        assert_eq!(second.priority, Priority::P2ActiveMessage);
        let third = bus.pop_message().await;
        assert_eq!(third.priority, Priority::P3DispatchedTask);
    }

    #[test]
    fn skill_md_frontmatter_parses_x2_ik_manipulation() {
        let md = std::fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../skills/x2-ik-manipulation/SKILL.md"),
        )
        .unwrap();
        let (meta, body) = parse_skill_md(&md).unwrap();
        assert_eq!(meta.name, "x2-ik-manipulation");
        assert_eq!(meta.robot.as_deref(), Some("lingxi_x2"));
        assert!(meta.required_capabilities.contains(&"manipulation.arm_sequence".to_string()));
        assert!(body.contains("Observe"));
    }

    #[test]
    fn skill_registry_filters_by_capabilities() {
        let skills_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../skills");
        let caps = json!({
            "runtime_connected": true,
            "arm_joints": vec!["j"; 14],
            "vision_streams": [{ "id": "rgbd_rgb" }],
            "speed_bounds": { "forward": { "min": -0.4, "max": 0.4 } }
        });
        let reg = SkillRegistry::load_from_dir(&skills_root, &caps).unwrap();
        let summary = reg.loaded_summary();
        assert!(summary.iter().any(|s| s["name"] == "x2-ik-manipulation" && s["active"] == true));
        assert!(summary.iter().any(|s| s["name"] == "x2-locomotion" && s["active"] == true));
    }

    #[tokio::test]
    async fn memory_isolation_preserves_slam_and_long_term_on_session_reset() {
        let tmp = std::env::temp_dir().join(format!("agent-mem-test-{}.db", rand::random::<u32>()));
        let store = ContextMemoryStore::open(&tmp, 10).unwrap();
        store.update_slam_snapshot(json!({ "x": 1.2, "y": -0.4, "yaw": 0.5 })).await;
        store.upsert_env_fact("item_water", "item_inventory", "矿泉水", &json!({ "shelf": "B2", "qty": 4 }));
        store.append_session_event("user_msg", json!({ "text": "hello" })).await;

        store.reset_session_only().await;
        assert!(store.session_turns_snapshot().await.is_empty());
        assert_eq!(store.slam_snapshot().await["x"], json!(1.2));
        let found = store
            .dispatch_read_tool("memory_get_item_fact", &json!({ "item_name_or_id": "矿泉水" }))
            .await;
        assert_eq!(found["items"].as_array().unwrap().len(), 1);
        let _ = std::fs::remove_file(&tmp);
    }

    #[tokio::test]
    async fn judger_l0_stop_keyword_preempts_and_queues_second_task() {
        let tmp = std::env::temp_dir().join(format!("agent-judger-test-{}.db", rand::random::<u32>()));
        let bus = Arc::new(DualQueueBus::new());
        let memory = Arc::new(ContextMemoryStore::open(&tmp, 6000).unwrap());
        let cc = Arc::new(ControlCoreClient::new("http://127.0.0.1:1")); // unreachable port OK for L0 test
        let cfg = Arc::new(RwLock::new(AgentConfig::default()));
        let audit = Arc::new(AuditRecorder::open(&std::env::temp_dir()));
        let (ui_tx, _) = broadcast::channel(32);
        let executor = Arc::new(ActionExecutor::new(
            bus.clone(),
            cc,
            cfg.clone(),
            audit.clone(),
            ui_tx.clone(),
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        ));
        let judger = TaskJudger::new(bus.clone(), memory.clone(), executor, cfg, audit, ui_tx);

        // First input when idle routes naturally as P2 message so LLM can choose chat vs action
        let (d1, tid1) = judger
            .handle_event(PerceptionEvent {
                event_id: "e1".into(),
                source: "console.chat".into(),
                timestamp_ms: 1,
                is_final: true,
                payload: json!({ "text": "抬起右手" }),
            })
            .await;
        assert_eq!(d1, JudgeDecision::EnqueueMessage);
        assert!(tid1.is_none());

        // Once LLM promotes an action into active_task, subsequent requests queue in TaskQueue
        memory.start_task(json!({ "task_id": "task_active_1", "goal": "抬起右手" })).await;
        let (d2, tid2) = judger
            .handle_event(PerceptionEvent {
                event_id: "e2".into(),
                source: "console.chat".into(),
                timestamp_ms: 2,
                is_final: true,
                payload: json!({ "text": "合上右夹爪" }),
            })
            .await;
        assert_eq!(d2, JudgeDecision::EnqueueTask);
        assert!(tid2.is_some());
        assert_eq!(bus.task_queue_snapshot().await.len(), 1);

        // L0 stop keyword preempts and clears queue
        let (d3, _) = judger
            .handle_event(PerceptionEvent {
                event_id: "e3".into(),
                source: "console.chat".into(),
                timestamp_ms: 3,
                is_final: true,
                payload: json!({ "text": "停下！" }),
            })
            .await;
        assert_eq!(d3, JudgeDecision::PreemptInterrupt);
        assert!(bus.task_queue_snapshot().await.is_empty());
        let top = bus.pop_message().await;
        assert_eq!(top.priority, Priority::P0SafetyInterrupt);
        let _ = std::fs::remove_file(&tmp);
    }

    #[tokio::test]
    async fn sliding_visual_window_retains_latest_k_and_never_bloats_turns() {
        let tmp = std::env::temp_dir().join(format!("agent-vis-test-{}.db", rand::random::<u32>()));
        let store = ContextMemoryStore::open(&tmp, 6000).unwrap();
        for i in 1..=4 {
            store
                .append_session_event("user_msg", json!({ "text": format!("turn {i}") }))
                .await;
            store
                .append_visual_observation(
                    format!("frame {i}"),
                    json!({ "cameras": ["front_center", "rgbd_rgb"] }),
                    vec![json!({ "camera": "rgbd_rgb", "mime_type": "image/jpeg", "b64": format!("B64_{i}") })],
                    3,
                )
                .await;
        }
        // Raw Base64 must never leak into session_turns
        let turns_str = serde_json::to_string(&store.session_turns_snapshot().await).unwrap();
        assert!(!turns_str.contains("B64_"));

        // Sliding window K=2 must expose only the latest 2 visual frames (3 and 4)
        let bundle = store.build_agent_prompt_with_vision(None, 2).await;
        let active = bundle["active_visuals"].as_object().unwrap();
        assert_eq!(active.len(), 2);
        assert!(!active.contains_key("1"));
        assert!(!active.contains_key("2"));
        assert!(active.contains_key("3"));
        assert!(active.contains_key("4"));

        let _ = std::fs::remove_file(&tmp);
    }

    #[tokio::test]
    async fn preempt_and_clear_bumps_epoch_drains_stale_messages_and_drops_old_results() {
        let bus = DualQueueBus::new();
        let mut rx = bus.subscribe_epoch();
        let e0 = bus.current_epoch();

        bus.push_message(Priority::P2ActiveMessage, "user_msg", json!({"text": "grab"}), None)
            .await;
        bus.push_message(Priority::P1ActionFeedback, "action_result", json!({"tool": "old"}), None)
            .await;
        bus.push_task(json!({"task_id": "queued_1", "goal": "next"})).await;

        let e1 = bus.preempt_and_clear("test_estop", json!({})).await;
        assert_eq!(e1, e0 + 1);
        assert_eq!(*rx.borrow_and_update(), e1);
        assert!(bus.task_queue_snapshot().await.is_empty());

        // Stale action_result from old epoch MUST be dropped
        let accepted = bus
            .push_message_if_epoch(
                Priority::P1ActionFeedback,
                e0,
                "action_result",
                json!({"tool": "zombie"}),
                None,
            )
            .await;
        assert!(!accepted);

        // Only the P0 interrupt remains in the message heap
        let top = bus.pop_message().await;
        assert_eq!(top.kind, "interrupt");
        assert_eq!(top.priority, Priority::P0SafetyInterrupt);
        assert_eq!(top.epoch, e1);
    }

    #[tokio::test]
    async fn loaded_skills_survive_session_compaction_and_dedup_index() {
        let tmp = std::env::temp_dir().join(format!("agent_mem_skills_{}.db", rand::random::<u32>()));
        let store = ContextMemoryStore::open(&tmp, 200).expect("open mem");
        assert!(store.pin_loaded_skill("motion-recovery/SKILL.md", "# Recovery SOP\nStep 1").await);
        assert!(!store.pin_loaded_skill("motion-recovery/SKILL.md", "# Recovery SOP\nStep 1").await);
        assert!(store.is_skill_loaded("motion-recovery/SKILL.md").await);

        // Push enough turns to trigger session compaction
        for i in 0..12 {
            store
                .append_session_event("action_result", json!({ "tool": "x2_get_robot_state", "i": i, "pad": "x".repeat(200) }))
                .await;
        }
        assert!(store.maybe_compact_session_only().await);
        // Pinned skill MUST survive compaction intact!
        let bundle = store.build_agent_prompt(None).await;
        assert_eq!(
            bundle["loaded_skills"]["motion-recovery/SKILL.md"].as_str(),
            Some("# Recovery SOP\nStep 1")
        );
        // Resetting session clears loaded_skills
        store.reset_session_only().await;
        assert!(!store.is_skill_loaded("motion-recovery/SKILL.md").await);

        // Default compact threshold raised to 28000
        assert_eq!(crate::config::AgentConfig::default().compact_token_threshold, 28000);
        let _ = std::fs::remove_file(&tmp);
    }
}

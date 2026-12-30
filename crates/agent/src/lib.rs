pub mod audit;
pub mod config;
pub mod duplex;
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

    #[tokio::test]
    async fn interrupt_closes_dangling_tool_calls_and_compaction_keeps_pairs_intact() {
        let tmp = std::env::temp_dir().join(format!("agent_mem_pairs_{}.db", rand::random::<u32>()));
        let store = ContextMemoryStore::open(&tmp, 100).expect("open mem");

        // Simulate an interrupted tool call with no action_result yet
        store
            .append_session_event("user_msg", json!({ "text": "抓苹果" }))
            .await;
        store
            .append_session_event(
                "assistant_tool_calls",
                json!({
                    "tool_calls": [
                        { "id": "call_interrupted_1", "name": "x2_ik_locate_target", "arguments": { "target": "apple" } }
                    ]
                }),
            )
            .await;
        store
            .record_interrupt(json!({ "reason": "manual_preempt" }))
            .await;

        let turns = store.session_turns_snapshot().await;
        let closed = turns.iter().any(|t| {
            t["kind"] == "action_result"
                && t["payload"]["call_id"] == "call_interrupted_1"
                && t["payload"]["status"] == "interrupted"
        });
        assert!(closed, "record_interrupt must append synthetic action_result for dangling call");

        // Now add enough paired turns so compaction slices near a (tool_calls, action_result) boundary
        for i in 0..6 {
            let cid = format!("call_pair_{i}");
            store
                .append_session_event(
                    "assistant_tool_calls",
                    json!({ "tool_calls": [{ "id": cid, "name": "x2_get_robot_state", "arguments": {} }] }),
                )
                .await;
            store
                .append_session_event(
                    "action_result",
                    json!({ "call_id": cid, "tool": "x2_get_robot_state", "result": { "ok": true, "pad": "x".repeat(200) } }),
                )
                .await;
        }
        assert!(store.maybe_compact_session_only().await);
        let after = store.session_turns_snapshot().await;
        // First retained turn must NOT be an orphaned action_result split off from its assistant_tool_calls
        assert_ne!(
            after.first().and_then(|t| t["kind"].as_str()),
            Some("action_result"),
            "compaction must not slice between assistant_tool_calls and its action_result"
        );
        let _ = std::fs::remove_file(&tmp);
    }

    #[tokio::test]
    async fn duplex_session_runner_completes_mock_gateway_loop_with_steer_and_epoch_roll() {
        use crate::config::{AgentInteractionMode, DuplexEndpointOptions, ModelProfile, ModelProvider, ThinkingLevel};
        use crate::duplex::session_runner::{DuplexSessionRunner, DuplexStatusSnapshot};
        use crate::duplex::ws_client::compute_ws_accept;
        use crate::memory::extractor::AsyncMemoryExtractor;
        use crate::runtime::events::{QueueMessage, TurnRuntimeStatus};
        use std::sync::atomic::AtomicBool;
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        use tokio::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let mock_server = tokio::spawn(async move {
            let (mut sock, _) = listener.accept().await.unwrap();
            let mut buf = [0u8; 2048];
            let n = sock.read(&mut buf).await.unwrap();
            let req = String::from_utf8_lossy(&buf[..n]);
            assert!(req.contains("Authorization: Bearer mock-4090-tok"));
            let key = req
                .lines()
                .find_map(|l| l.strip_prefix("Sec-WebSocket-Key:").map(|v| v.trim().to_string()))
                .unwrap();
            let resp = format!(
                "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
                compute_ws_accept(&key)
            );
            sock.write_all(resp.as_bytes()).await.unwrap();

            async fn read_ws_text(s: &mut tokio::net::TcpStream) -> serde_json::Value {
                loop {
                    let mut h = [0u8; 2];
                    s.read_exact(&mut h).await.unwrap();
                    let op = h[0] & 0x0F;
                    let len7 = (h[1] & 0x7F) as usize;
                    let len = if len7 <= 125 {
                        len7
                    } else if len7 == 126 {
                        let mut b = [0u8; 2];
                        s.read_exact(&mut b).await.unwrap();
                        u16::from_be_bytes(b) as usize
                    } else {
                        let mut b = [0u8; 8];
                        s.read_exact(&mut b).await.unwrap();
                        u64::from_be_bytes(b) as usize
                    };
                    let mut mask = [0u8; 4];
                    s.read_exact(&mut mask).await.unwrap();
                    let mut payload = vec![0u8; len];
                    s.read_exact(&mut payload).await.unwrap();
                    for (i, b) in payload.iter_mut().enumerate() {
                        *b ^= mask[i & 3];
                    }
                    if op == 0x1 {
                        return serde_json::from_slice(&payload).unwrap();
                    }
                }
            }

            async fn send_ws_text(s: &mut tokio::net::TcpStream, v: &serde_json::Value) {
                let bytes = serde_json::to_vec(v).unwrap();
                let mut frame = vec![0x81u8];
                if bytes.len() <= 125 {
                    frame.push(bytes.len() as u8);
                } else {
                    frame.push(126);
                    frame.extend_from_slice(&(bytes.len() as u16).to_be_bytes());
                }
                frame.extend_from_slice(&bytes);
                s.write_all(&frame).await.unwrap();
            }

            // 1) Expect task.start
            let start = read_ws_text(&mut sock).await;
            assert_eq!(start["type"], "task.start");
            let sid = start["session_id"].as_str().unwrap().to_string();
            assert!(start["tools"].as_array().unwrap().iter().any(|t| t["function"]["name"] == "x2_inspect_camera"));

            send_ws_text(&mut sock, &json!({
                "type": "session.ready",
                "session_id": sid,
                "epoch_id": 1,
                "resolution_profile": "default",
                "epoch_token_watermark": 20000,
                "epoch_step_watermark": 25,
                "epoch_frame_watermark": 50,
                "watch_while_acting": true,
                "tools_count": 29
            })).await;

            // 2) Expect initial bootstrap tool.result(call_id="")
            let init_tr = read_ws_text(&mut sock).await;
            assert_eq!(init_tr["type"], "tool.result");
            assert_eq!(init_tr["call_id"], "");
            assert_eq!(init_tr["request_decision"], true);

            // 3) Emit local tool.call(list_skills) + epoch.rolled
            send_ws_text(&mut sock, &json!({
                "type": "tool.call",
                "call_id": "call_e1_s001",
                "step": 1,
                "name": "list_skills",
                "arguments": {},
                "reasoning_effort": "off",
                "syntax": "json_tag",
                "metrics": { "warm_ms": 140.0, "ttft_ms": 210.0, "total_ms": 340.0, "cache_hit_pct": 89.5 }
            })).await;

            let tr1 = read_ws_text(&mut sock).await;
            assert_eq!(tr1["type"], "tool.result");
            assert_eq!(tr1["call_id"], "call_e1_s001");
            assert_eq!(tr1["ok"], true);

            // 4) Emit epoch.rolled then task.completed
            send_ws_text(&mut sock, &json!({
                "type": "epoch.rolled",
                "session_id": sid,
                "old_epoch_id": 1,
                "new_epoch_id": 2,
                "summary": "rolled summary",
                "cleaned_frames": 12
            })).await;
            send_ws_text(&mut sock, &json!({
                "type": "task.completed",
                "session_id": sid,
                "step": 2,
                "call_id": "call_e2_s002",
                "summary": "双工模拟闭环成功完成"
            })).await;
        });

        let tmp = std::env::temp_dir().join(format!("agent-duplex-test-{}.db", rand::random::<u32>()));
        let bus = Arc::new(DualQueueBus::new());
        let memory = Arc::new(ContextMemoryStore::open(&tmp, 6000).unwrap());
        let cc = Arc::new(ControlCoreClient::new("http://127.0.0.1:1"));
        let mut cfg_val = AgentConfig::default();
        cfg_val.interaction_mode = AgentInteractionMode::VideoDuplex;
        let cfg = Arc::new(RwLock::new(cfg_val));
        let audit = Arc::new(AuditRecorder::open(&std::env::temp_dir()));
        let (ui_tx, _) = broadcast::channel(64);
        let skills_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../skills");
        let skills = Arc::new(RwLock::new(
            SkillRegistry::load_from_dir(&skills_root, &json!({})).unwrap(),
        ));
        let executor = Arc::new(ActionExecutor::new(
            bus.clone(),
            cc,
            cfg.clone(),
            audit.clone(),
            ui_tx.clone(),
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        ));
        let (extractor, _rx) = AsyncMemoryExtractor::new();
        let turn_status = Arc::new(RwLock::new(TurnRuntimeStatus::idle(100)));
        let duplex_status = Arc::new(RwLock::new(DuplexStatusSnapshot::idle()));
        let active_duplex = Arc::new(AtomicBool::new(false));

        let runner = DuplexSessionRunner {
            bus: bus.clone(),
            memory: memory.clone(),
            extractor: Arc::new(extractor),
            skills,
            executor,
            config: cfg,
            audit,
            turn_status: turn_status.clone(),
            duplex_status: duplex_status.clone(),
            active_duplex: active_duplex.clone(),
            ui_tx,
        };

        let profile = ModelProfile {
            id: "mock-4090".into(),
            name: "Mock 4090".into(),
            provider: ModelProvider::VideoDuplex,
            aws_region: None,
            base_url: format!("ws://{addr}/v1/video-agent/session"),
            model: "Qwen/Qwen4-35B-A3B-FP8".into(),
            api_key: Some("mock-4090-tok".into()),
            api_key_env: None,
            default_thinking_level: ThinkingLevel::Off,
            max_output_tokens: 512,
            temperature: 0.1,
            supports_vision: true,
            timeout_secs: 30,
            duplex_endpoint: Some(DuplexEndpointOptions::default()),
        };

        let msg = QueueMessage {
            priority: Priority::P2ActiveMessage,
            seq: 1,
            epoch: bus.current_epoch(),
            kind: "user_msg".into(),
            payload: json!({ "text": "帮我看看桌上的水杯", "dry_run": true }),
            task_id: None,
        };

        runner.run_session(msg, profile).await;
        mock_server.await.unwrap();

        let ts = turn_status.read().await;
        assert_eq!(ts.phase, "finished");
        assert_eq!(ts.route.as_deref(), Some("video_duplex"));
        assert_eq!(ts.summary.as_deref(), Some("双工模拟闭环成功完成"));
        let ds = duplex_status.read().await;
        assert_eq!(ds.epoch_id, 2);
        assert_eq!(ds.ws_state, "idle");
        assert!(!active_duplex.load(std::sync::atomic::Ordering::SeqCst));
        let _ = std::fs::remove_file(&tmp);
    }
}

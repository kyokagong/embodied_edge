use crate::memory::store::ContextMemoryStore;
use crate::runtime::events::{now_unix_ms, UiEvent};
use serde_json::{json, Value};
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{broadcast, mpsc};

/// Periodic scanner + Post-Task hook asynchronous memory extractor.
pub struct AsyncMemoryExtractor {
    post_task_tx: mpsc::UnboundedSender<Value>,
}

impl AsyncMemoryExtractor {
    pub fn new() -> (Self, mpsc::UnboundedReceiver<Value>) {
        let (tx, rx) = mpsc::unbounded_channel();
        (Self { post_task_tx: tx }, rx)
    }

    pub fn schedule_post_task(&self, task_record: Value) {
        let _ = self.post_task_tx.send(task_record);
    }

    pub async fn run_workers(
        store: Arc<ContextMemoryStore>,
        ui_tx: broadcast::Sender<UiEvent>,
        mut post_task_rx: mpsc::UnboundedReceiver<Value>,
        interval: Duration,
    ) {
        let mut ticker = tokio::time::interval(interval);
        loop {
            tokio::select! {
                _ = ticker.tick() => {
                    if let Some(delta) = store.drain_unextracted_chat_window().await {
                        if let Some(patch) = extract_deterministic_facts(&delta, "periodic") {
                            store.apply_fact_patch(&patch);
                            let _ = ui_tx.send(UiEvent {
                                event: "memory_patch".into(),
                                ts_ms: now_unix_ms(),
                                data: json!({ "trigger": "periodic", "patch": patch }),
                            });
                        }
                    }
                }
                Some(task_rec) = post_task_rx.recv() => {
                    if let Some(patch) = extract_deterministic_facts(&task_rec, "post_task") {
                        store.apply_fact_patch(&patch);
                        let _ = ui_tx.send(UiEvent {
                            event: "memory_patch".into(),
                            ts_ms: now_unix_ms(),
                            data: json!({ "trigger": "post_task", "patch": patch }),
                        });
                    }
                }
            }
        }
    }
}

fn extract_deterministic_facts(record: &Value, trigger: &str) -> Option<Value> {
    if trigger == "post_task" {
        let task_id = record["task"]["task_id"].as_str()?;
        let goal = record["task"]["goal"].as_str().unwrap_or("");
        return Some(json!({
            "env_facts": [{
                "entity_id": format!("last_task_{task_id}"),
                "category": "task_history",
                "name": goal,
                "data": record,
            }]
        }));
    }
    None
}

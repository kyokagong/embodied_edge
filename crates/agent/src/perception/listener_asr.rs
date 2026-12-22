use crate::runtime::events::{now_unix_ms, PerceptionEvent, UiEvent};
use crate::runtime::judger::TaskJudger;
use serde_json::{json, Value};
use std::sync::Arc;
use tokio::sync::broadcast;

/// Processes incoming voice/ASR transcripts from Console mic or audio uploads into PerceptionEvents.
pub async fn submit_asr_transcript(
    judger: &Arc<TaskJudger>,
    ui_tx: &broadcast::Sender<UiEvent>,
    text: String,
    confidence: f64,
    latency_ms: u64,
    is_final: bool,
    extra: Value,
) -> (crate::runtime::events::JudgeDecision, Option<String>) {
    let ev_id = format!("asr_{:08x}", rand::random::<u32>());
    let _ = ui_tx.send(UiEvent {
        event: if is_final { "asr_final" } else { "asr_interim" }.into(),
        ts_ms: now_unix_ms(),
        data: json!({
            "event_id": ev_id,
            "text": text,
            "confidence": confidence,
            "latency_ms": latency_ms,
            "is_final": is_final,
        }),
    });
    let mut payload = extra;
    if !payload.is_object() {
        payload = json!({});
    }
    payload["text"] = json!(text);
    payload["confidence"] = json!(confidence);
    payload["latency_ms"] = json!(latency_ms);

    let ev = PerceptionEvent {
        event_id: ev_id,
        source: "listener.asr".into(),
        timestamp_ms: now_unix_ms(),
        is_final,
        payload,
    };
    judger.handle_event(ev).await
}

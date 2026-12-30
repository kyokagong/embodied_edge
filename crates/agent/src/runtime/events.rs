use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::cmp::Ordering;
use std::time::{SystemTime, UNIX_EPOCH};

pub fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Priority {
    P0SafetyInterrupt = 0,
    P1ActionFeedback = 1,
    P2ActiveMessage = 2,
    P3DispatchedTask = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JudgeDecision {
    PreemptInterrupt,
    EnqueueMessage,
    EnqueueTask,
    UpdateMemoryOnly,
    Drop,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PerceptionEvent {
    pub event_id: String,
    pub source: String, // "console.chat" | "listener.asr" | "visual.summary" | "visual.slam"
    pub timestamp_ms: u64,
    pub is_final: bool,
    pub payload: Value,
}

#[derive(Clone, Debug)]
pub struct QueueMessage {
    pub priority: Priority,
    pub seq: u64,
    pub epoch: u64,
    pub kind: String, // "interrupt" | "user_msg" | "action_result" | "task_start"
    pub payload: Value,
    pub task_id: Option<String>,
}

impl Ord for QueueMessage {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .priority
            .cmp(&self.priority)
            .then_with(|| other.seq.cmp(&self.seq))
    }
}

impl PartialOrd for QueueMessage {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for QueueMessage {
    fn eq(&self, other: &Self) -> bool {
        self.priority == other.priority && self.seq == other.seq
    }
}

impl Eq for QueueMessage {}

/// Broadcast event pushed over GET /v1/agent/events SSE to Console workbench.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct UiEvent {
    pub event: String,
    pub ts_ms: u64,
    pub data: Value,
}

/// Live observable state of the current Agent conversation / task execution turn.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TurnRuntimeStatus {
    pub phase: String, // "idle" | "thinking" | "executing_tool" | "finished" | "interrupted" | "error"
    #[serde(default)]
    pub route: Option<String>, // "classic" | "video_duplex"
    pub step: usize,
    pub max_steps: usize,
    pub task_id: Option<String>,
    pub model_id: Option<String>,
    pub current_tool: Option<String>,
    pub started_ms: Option<u64>,
    pub updated_ms: u64,
    pub duration_ms: Option<u64>,
    pub reason: Option<String>,
    pub summary: Option<String>,
}

impl TurnRuntimeStatus {
    pub fn idle(max_steps: usize) -> Self {
        Self {
            phase: "idle".into(),
            route: None,
            step: 0,
            max_steps,
            task_id: None,
            model_id: None,
            current_tool: None,
            started_ms: None,
            updated_ms: now_unix_ms(),
            duration_ms: None,
            reason: None,
            summary: None,
        }
    }
}

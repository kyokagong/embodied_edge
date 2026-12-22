use serde_json::Value;

/// Deterministic local session-segment compactor.
/// Strictly operates on drained session turns; NEVER touches long-term memory or SLAM.
pub fn summarize_turns(turns: &[Value]) -> String {
    let mut parts = Vec::new();
    for t in turns {
        let kind = t["kind"].as_str().unwrap_or("event");
        match kind {
            "task_start" => {
                let goal = t["payload"]["goal"].as_str().unwrap_or("unknown");
                parts.push(format!("[task_start] {goal}"));
            }
            "user_msg" => {
                let txt = t["payload"]["text"].as_str().unwrap_or("");
                parts.push(format!("[user] {txt}"));
            }
            "action_result" => {
                let tool = t["payload"]["tool"].as_str().unwrap_or("tool");
                let ok = t["payload"]["result"]["ok"].as_bool().unwrap_or(true);
                parts.push(format!("[tool:{tool} ok={ok}]"));
            }
            "interrupt" => {
                let reason = t["payload"]["reason"].as_str().unwrap_or("interrupt");
                parts.push(format!("[interrupt:{reason}]"));
            }
            _ => {}
        }
    }
    if parts.is_empty() {
        format!("(compacted {} session events)", turns.len())
    } else {
        parts.join(" ; ")
    }
}

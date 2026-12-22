use crate::runtime::events::{now_unix_ms, UiEvent};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    collections::VecDeque,
    fs::{self, File, OpenOptions},
    io::Write,
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicU64, Ordering},
        Mutex,
    },
};
use tokio::sync::broadcast;

const MAX_BUFFERED_LOGS: usize = 500;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LogEntry {
    pub seq: u64,
    pub ts_ms: u64,
    pub level: String,    // "INFO" | "WARN" | "ERROR" | "DEBUG"
    pub category: String, // "llm" | "judger" | "tool" | "control" | "config" | "system" | "memory"
    pub event: String,
    pub task_id: Option<String>,
    pub message: String,
    pub detail: Value,
}

pub struct AuditRecorder {
    file_path: PathBuf,
    file: Option<Mutex<File>>,
    seq: AtomicU64,
    buffer: Mutex<VecDeque<LogEntry>>,
    ui_tx: Mutex<Option<broadcast::Sender<UiEvent>>>,
}

impl AuditRecorder {
    pub fn open(dir: &Path) -> Self {
        let file_path = dir.join("agent-audit.jsonl");
        let file = fs::create_dir_all(dir)
            .ok()
            .and_then(|_| {
                OpenOptions::new()
                    .create(true)
                    .append(true)
                    .mode(0o600)
                    .open(&file_path)
                    .ok()
            })
            .map(Mutex::new);

        let mut initial_buf = VecDeque::with_capacity(MAX_BUFFERED_LOGS);
        let mut max_seq: u64 = 0;

        // Hydrate recent historical entries from disk so the Console Logs tab is populated immediately after restart
        if let Ok(raw) = fs::read_to_string(&file_path) {
            let lines: Vec<&str> = raw.lines().collect();
            let start = lines.len().saturating_sub(200);
            for line in &lines[start..] {
                if let Ok(val) = serde_json::from_str::<Value>(line) {
                    max_seq += 1;
                    let entry = if val.get("level").is_some() && val.get("message").is_some() {
                        LogEntry {
                            seq: max_seq,
                            ts_ms: val["ts_ms"].as_u64().unwrap_or(0),
                            level: val["level"].as_str().unwrap_or("INFO").to_string(),
                            category: val["category"].as_str().unwrap_or("system").to_string(),
                            event: val["event"].as_str().unwrap_or("event").to_string(),
                            task_id: val["task_id"].as_str().map(str::to_string),
                            message: val["message"].as_str().unwrap_or("").to_string(),
                            detail: val.get("detail").cloned().unwrap_or(Value::Null),
                        }
                    } else {
                        // Backwards-compatible parse of older audit JSONL lines
                        let ev = val["event"].as_str().unwrap_or("audit").to_string();
                        LogEntry {
                            seq: max_seq,
                            ts_ms: val["ts_ms"].as_u64().unwrap_or(0),
                            level: infer_level(&ev).to_string(),
                            category: infer_category(&ev).to_string(),
                            event: ev.clone(),
                            task_id: val["task_id"].as_str().map(str::to_string),
                            message: ev,
                            detail: val.get("payload").cloned().unwrap_or(Value::Null),
                        }
                    };
                    if initial_buf.len() >= MAX_BUFFERED_LOGS {
                        initial_buf.pop_front();
                    }
                    initial_buf.push_back(entry);
                }
            }
        }

        Self {
            file_path,
            file,
            seq: AtomicU64::new(max_seq),
            buffer: Mutex::new(initial_buf),
            ui_tx: Mutex::new(None),
        }
    }

    pub fn attach_ui_tx(&self, tx: broadcast::Sender<UiEvent>) {
        if let Ok(mut g) = self.ui_tx.lock() {
            *g = Some(tx);
        }
    }

    pub fn log_file_path(&self) -> String {
        self.file_path.to_string_lossy().into_owned()
    }

    pub fn log(
        &self,
        level: &str,
        category: &str,
        event: &str,
        task_id: Option<&str>,
        message: impl Into<String>,
        detail: Value,
    ) {
        let seq = self.seq.fetch_add(1, Ordering::Relaxed) + 1;
        let ts_ms = now_unix_ms();
        let entry = LogEntry {
            seq,
            ts_ms,
            level: level.to_ascii_uppercase(),
            category: category.to_string(),
            event: event.to_string(),
            task_id: task_id.map(str::to_string),
            message: message.into(),
            detail: sanitize_secrets(detail),
        };

        if let Ok(mut buf) = self.buffer.lock() {
            if buf.len() >= MAX_BUFFERED_LOGS {
                buf.pop_front();
            }
            buf.push_back(entry.clone());
        }

        if let Some(lock) = &self.file {
            if let Ok(mut f) = lock.lock() {
                if let Ok(line) = serde_json::to_string(&entry) {
                    let _ = writeln!(f, "{line}");
                    let _ = f.flush();
                }
            }
        }

        if let Ok(g) = self.ui_tx.lock() {
            if let Some(tx) = g.as_ref() {
                let _ = tx.send(UiEvent {
                    event: "agent_log".into(),
                    ts_ms,
                    data: serde_json::to_value(&entry).unwrap_or_else(|_| json!({})),
                });
            }
        }
    }

    /// Backwards-compatible structured audit entry helper.
    pub fn record(&self, event: &str, task_id: Option<&str>, payload: Value) {
        let level = infer_level(event);
        let category = infer_category(event);
        let msg = summarize_event(event, &payload);
        self.log(level, category, event, task_id, msg, payload);
    }

    pub fn query(
        &self,
        since_seq: u64,
        level_filter: Option<&str>,
        category_filter: Option<&str>,
        limit: usize,
    ) -> Value {
        let limit = limit.clamp(1, MAX_BUFFERED_LOGS);
        let buf = self.buffer.lock().unwrap();
        let filtered: Vec<LogEntry> = buf
            .iter()
            .filter(|e| e.seq > since_seq)
            .filter(|e| {
                level_filter
                    .filter(|l| !l.is_empty() && !l.eq_ignore_ascii_case("all"))
                    .is_none_or(|l| e.level.eq_ignore_ascii_case(l))
            })
            .filter(|e| {
                category_filter
                    .filter(|c| !c.is_empty() && !c.eq_ignore_ascii_case("all"))
                    .is_none_or(|c| e.category.eq_ignore_ascii_case(c))
            })
            .cloned()
            .collect();
        let total_matching = filtered.len();
        let start = filtered.len().saturating_sub(limit);
        let mut slice: Vec<LogEntry> = filtered[start..].to_vec();
        // Newest-first (reverse chronological order)
        slice.reverse();
        let latest_seq = self.seq.load(Ordering::Relaxed);
        let error_count = buf.iter().filter(|e| e.level == "ERROR").count();
        json!({
            "ok": true,
            "latest_seq": latest_seq,
            "total_buffered": buf.len(),
            "total_matching": total_matching,
            "error_count": error_count,
            "log_file": self.log_file_path(),
            "entries": slice,
        })
    }
}

fn infer_level(event: &str) -> &'static str {
    if event.contains("error") || event.contains("fail") {
        "ERROR"
    } else if event.contains("interrupt") || event.contains("stop") || event.contains("cancel") {
        "WARN"
    } else {
        "INFO"
    }
}

fn infer_category(event: &str) -> &'static str {
    if event.starts_with("llm_") {
        "llm"
    } else if event.starts_with("judger_") {
        "judger"
    } else if event.starts_with("tool_") {
        "tool"
    } else if event.contains("stop") || event.contains("action_") {
        "control"
    } else if event.starts_with("config_") {
        "config"
    } else if event.starts_with("memory_") {
        "memory"
    } else {
        "system"
    }
}

fn summarize_event(event: &str, p: &Value) -> String {
    match event {
        "tool_call_start" => format!(
            "开始执行工具 {} (dry_run={})",
            p["tool"].as_str().unwrap_or("?"),
            p["dry_run"].as_bool().unwrap_or(false)
        ),
        "tool_call_result" => format!(
            "工具 {} 完成: status={} ({}ms)",
            p["tool"].as_str().unwrap_or("?"),
            p["status"].as_str().unwrap_or("?"),
            p["duration_ms"].as_u64().unwrap_or(0)
        ),
        "llm_step" => format!(
            "模型 {} 推理完成 ({}ms, CoT={}) -> 工具调用: {}",
            p["model_id"].as_str().unwrap_or("?"),
            p["latency_ms"].as_u64().unwrap_or(0),
            p["thinking_level"].as_str().unwrap_or("?"),
            p["tool_calls"]
        ),
        "llm_error" => format!(
            "模型 {} 调用失败: {}",
            p["model_id"].as_str().unwrap_or("?"),
            p["error"].as_str().unwrap_or("unknown")
        ),
        "judger_l0_interrupt" => format!(
            "L0 急停快路径触发: {}",
            p["reason"].as_str().unwrap_or("stop")
        ),
        "judger_route_task" => format!(
            "路由任务 (queued={}): {}",
            p["queued"].as_bool().unwrap_or(false),
            p["text"].as_str().unwrap_or("")
        ),
        "emergency_stop" => format!(
            "已触发 POST /v1/stop (ok={}): {}",
            p["ok"].as_bool().unwrap_or(false),
            p["reason"].as_str().unwrap_or("")
        ),
        _ => event.to_string(),
    }
}

fn sanitize_secrets(mut v: Value) -> Value {
    match &mut v {
        Value::Object(map) => {
            for (k, val) in map.iter_mut() {
                let lower = k.to_ascii_lowercase();
                if lower.contains("api_key")
                    || lower.contains("secret")
                    || lower.contains("authorization")
                {
                    *val = Value::String("[REDACTED]".into());
                } else {
                    let taken = std::mem::replace(val, Value::Null);
                    *val = sanitize_secrets(taken);
                }
            }
        }
        Value::Array(arr) => {
            for item in arr.iter_mut() {
                let taken = std::mem::replace(item, Value::Null);
                *item = sanitize_secrets(taken);
            }
        }
        _ => {}
    }
    v
}

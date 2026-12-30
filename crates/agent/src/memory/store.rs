use crate::memory::models::JudgerView;
use crate::runtime::events::now_unix_ms;
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
    process::Command,
    sync::Mutex as StdMutex,
};
use tokio::sync::RwLock;

/// Three-zone physical isolation:
/// 1) slam_snapshot : live pose & semantic landmark — ALWAYS injected, NEVER compacted.
/// 2) session       : active session summary + turns — ONLY zone eligible for compaction.
/// 3) SQLite memory : long-term env_facts & person_profiles — NEVER compacted with session.
pub struct ContextMemoryStore {
    db_path: PathBuf,
    sqlite_available: bool,
    // Mirror cache for fast deterministic reads and fallback if sqlite3 CLI is absent
    env_facts_cache: StdMutex<BTreeMap<String, (String, String, Value, u64)>>,
    persons_cache: StdMutex<BTreeMap<String, (String, String, Value, u64)>>,
    slam_snapshot: RwLock<Value>,
    session_summary: RwLock<String>,
    session_turns: RwLock<Vec<Value>>,
    loaded_skills: RwLock<BTreeMap<String, String>>,
    unextracted_turns: RwLock<Vec<Value>>,
    visual_frames: RwLock<BTreeMap<u64, Value>>,
    next_visual_id: StdMutex<u64>,
    active_task: RwLock<Option<Value>>,
    compact_token_threshold: usize,
}

fn sql_quote(s: &str) -> String {
    format!("'{}'", s.replace('\'', "''"))
}

impl ContextMemoryStore {
    pub fn open(db_path: impl AsRef<Path>, compact_token_threshold: usize) -> Result<Self, String> {
        let db_path = db_path.as_ref().to_path_buf();
        if let Some(parent) = db_path.parent() {
            let _ = fs::create_dir_all(parent);
        }

        let schema_sql = "
            CREATE TABLE IF NOT EXISTS env_facts (
                entity_id TEXT PRIMARY KEY,
                category  TEXT NOT NULL,
                name      TEXT NOT NULL,
                data_json TEXT NOT NULL,
                updated_ms INTEGER NOT NULL
            );
            CREATE TABLE IF NOT EXISTS person_profiles (
                person_id TEXT PRIMARY KEY,
                display_name TEXT NOT NULL,
                role TEXT NOT NULL,
                data_json TEXT NOT NULL,
                updated_ms INTEGER NOT NULL
            );
        ";

        let sqlite_available = Command::new("sqlite3")
            .arg(&db_path)
            .arg(schema_sql)
            .output()
            .is_ok_and(|o| o.status.success());

        let store = Self {
            db_path,
            sqlite_available,
            env_facts_cache: StdMutex::new(BTreeMap::new()),
            persons_cache: StdMutex::new(BTreeMap::new()),
            slam_snapshot: RwLock::new(json!({ "status": "unknown", "frame": "map" })),
            session_summary: RwLock::new(String::new()),
            session_turns: RwLock::new(Vec::new()),
            loaded_skills: RwLock::new(BTreeMap::new()),
            unextracted_turns: RwLock::new(Vec::new()),
            visual_frames: RwLock::new(BTreeMap::new()),
            next_visual_id: StdMutex::new(0),
            active_task: RwLock::new(None),
            compact_token_threshold,
        };
        store.load_existing_from_sqlite();
        Ok(store)
    }

    fn load_existing_from_sqlite(&self) {
        if !self.sqlite_available {
            return;
        }
        if let Ok(out) = Command::new("sqlite3")
            .arg("-json")
            .arg(&self.db_path)
            .arg("SELECT entity_id, category, name, data_json, updated_ms FROM env_facts;")
            .output()
        {
            if out.status.success() {
                if let Ok(rows) = serde_json::from_slice::<Vec<Value>>(&out.stdout) {
                    let mut cache = self.env_facts_cache.lock().unwrap();
                    for r in rows {
                        if let (Some(id), Some(cat), Some(name), Some(dj)) = (
                            r["entity_id"].as_str(),
                            r["category"].as_str(),
                            r["name"].as_str(),
                            r["data_json"].as_str(),
                        ) {
                            let data = serde_json::from_str(dj).unwrap_or(Value::Null);
                            let ts = r["updated_ms"].as_u64().unwrap_or(0);
                            cache.insert(id.to_string(), (cat.to_string(), name.to_string(), data, ts));
                        }
                    }
                }
            }
        }
        if let Ok(out) = Command::new("sqlite3")
            .arg("-json")
            .arg(&self.db_path)
            .arg("SELECT person_id, display_name, role, data_json, updated_ms FROM person_profiles;")
            .output()
        {
            if out.status.success() {
                if let Ok(rows) = serde_json::from_slice::<Vec<Value>>(&out.stdout) {
                    let mut cache = self.persons_cache.lock().unwrap();
                    for r in rows {
                        if let (Some(id), Some(name), Some(role), Some(dj)) = (
                            r["person_id"].as_str(),
                            r["display_name"].as_str(),
                            r["role"].as_str(),
                            r["data_json"].as_str(),
                        ) {
                            let data = serde_json::from_str(dj).unwrap_or(Value::Null);
                            let ts = r["updated_ms"].as_u64().unwrap_or(0);
                            cache.insert(id.to_string(), (name.to_string(), role.to_string(), data, ts));
                        }
                    }
                }
            }
        }
    }

    pub fn upsert_env_fact(&self, entity_id: &str, category: &str, name: &str, data: &Value) {
        let now = now_unix_ms();
        {
            let mut cache = self.env_facts_cache.lock().unwrap();
            cache.insert(
                entity_id.to_string(),
                (category.to_string(), name.to_string(), data.clone(), now),
            );
        }
        if self.sqlite_available {
            let dj = serde_json::to_string(data).unwrap_or_else(|_| "{}".into());
            let sql = format!(
                "INSERT INTO env_facts(entity_id, category, name, data_json, updated_ms) \
                 VALUES ({}, {}, {}, {}, {}) \
                 ON CONFLICT(entity_id) DO UPDATE SET category=excluded.category, name=excluded.name, data_json=excluded.data_json, updated_ms=excluded.updated_ms;",
                sql_quote(entity_id),
                sql_quote(category),
                sql_quote(name),
                sql_quote(&dj),
                now
            );
            let _ = Command::new("sqlite3").arg(&self.db_path).arg(&sql).output();
        }
    }

    pub fn upsert_person_profile(&self, person_id: &str, display_name: &str, role: &str, data: &Value) {
        let now = now_unix_ms();
        {
            let mut cache = self.persons_cache.lock().unwrap();
            cache.insert(
                person_id.to_string(),
                (display_name.to_string(), role.to_string(), data.clone(), now),
            );
        }
        if self.sqlite_available {
            let dj = serde_json::to_string(data).unwrap_or_else(|_| "{}".into());
            let sql = format!(
                "INSERT INTO person_profiles(person_id, display_name, role, data_json, updated_ms) \
                 VALUES ({}, {}, {}, {}, {}) \
                 ON CONFLICT(person_id) DO UPDATE SET display_name=excluded.display_name, role=excluded.role, data_json=excluded.data_json, updated_ms=excluded.updated_ms;",
                sql_quote(person_id),
                sql_quote(display_name),
                sql_quote(role),
                sql_quote(&dj),
                now
            );
            let _ = Command::new("sqlite3").arg(&self.db_path).arg(&sql).output();
        }
    }

    pub async fn update_slam_snapshot(&self, slam: Value) {
        *self.slam_snapshot.write().await = slam.clone();
        self.upsert_env_fact("robot_current_pose", "spatial_state", "robot_pose", &slam);
    }

    pub async fn slam_snapshot(&self) -> Value {
        self.slam_snapshot.read().await.clone()
    }

    pub async fn start_task(&self, task_spec: Value) {
        *self.active_task.write().await = Some(task_spec);
    }

    pub async fn active_task_snapshot(&self) -> Option<Value> {
        self.active_task.read().await.clone()
    }

    pub async fn active_task_id(&self) -> Option<String> {
        self.active_task
            .read()
            .await
            .as_ref()
            .and_then(|v| v["task_id"].as_str().map(str::to_string))
    }

    pub async fn finish_task(&self, outcome: Value) -> Option<Value> {
        let prev = self.active_task.write().await.take();
        prev.map(|task| {
            json!({
                "task": task,
                "outcome": outcome,
                "finished_ms": now_unix_ms(),
            })
        })
    }

    pub async fn clear_active_task(&self) {
        *self.active_task.write().await = None;
    }

    /// Close any unanswered `assistant_tool_calls` in `session_turns` by appending synthetic
    /// `action_result` events so multi-turn LLM providers (OpenAI Responses / Chat Completions /
    /// Bedrock / Gemini) never reject the next turn with HTTP 400.
    pub async fn close_dangling_tool_calls(&self, status: &str, reason: &str) -> usize {
        let dangling: Vec<(String, String)> = {
            let turns = self.session_turns.read().await;
            let mut answered = std::collections::HashSet::<String>::new();
            for t in turns.iter() {
                if t["kind"].as_str() == Some("action_result") {
                    if let Some(cid) = t["payload"]["call_id"].as_str().filter(|s| !s.is_empty()) {
                        answered.insert(cid.to_string());
                    }
                }
            }
            let mut missing = Vec::new();
            for t in turns.iter() {
                if t["kind"].as_str() == Some("assistant_tool_calls") {
                    if let Some(tcs) = t["payload"]["tool_calls"].as_array() {
                        for tc in tcs {
                            if let Some(cid) = tc["id"].as_str().filter(|s| !s.is_empty()) {
                                if !answered.contains(cid) {
                                    let name = tc["name"].as_str().unwrap_or("tool").to_string();
                                    missing.push((cid.to_string(), name));
                                    answered.insert(cid.to_string());
                                }
                            }
                        }
                    }
                }
            }
            missing
        };
        let count = dangling.len();
        for (cid, tool_name) in dangling {
            self.append_session_event(
                "action_result",
                json!({
                    "call_id": cid,
                    "tool": tool_name,
                    "status": status,
                    "result": {
                        "ok": false,
                        "interrupted": status == "interrupted",
                        "reason": reason,
                    },
                }),
            )
            .await;
        }
        count
    }

    pub async fn record_interrupt(&self, payload: Value) {
        *self.active_task.write().await = None;
        let reason = payload["reason"]
            .as_str()
            .unwrap_or("interrupted")
            .to_string();
        let _ = self.close_dangling_tool_calls("interrupted", &reason).await;
        self.append_session_event("interrupt", payload).await;
    }

    pub async fn append_session_event(&self, kind: &str, payload: Value) {
        let entry = json!({
            "ts_ms": now_unix_ms(),
            "kind": kind,
            "payload": payload,
        });
        self.session_turns.write().await.push(entry.clone());
        self.unextracted_turns.write().await.push(entry);
    }

    pub async fn append_observation_buffer(&self, payload: Value) {
        self.unextracted_turns.write().await.push(json!({
            "ts_ms": now_unix_ms(),
            "kind": "observation",
            "payload": payload,
        }));
    }

    pub async fn append_visual_observation(
        &self,
        caption: String,
        meta: Value,
        frames: Vec<Value>,
        max_retained: usize,
    ) -> u64 {
        let vid = {
            let mut g = self.next_visual_id.lock().unwrap();
            *g += 1;
            *g
        };
        let keep = max_retained.clamp(1, 8);
        {
            let mut map = self.visual_frames.write().await;
            map.insert(
                vid,
                json!({
                    "visual_id": vid,
                    "caption": caption,
                    "meta": meta,
                    "frames": frames,
                }),
            );
            while map.len() > keep {
                if let Some(&oldest) = map.keys().next() {
                    map.remove(&oldest);
                } else {
                    break;
                }
            }
        }
        // Only compact metadata enters session_turns (never Base64 blobs)
        let entry = json!({
            "ts_ms": now_unix_ms(),
            "kind": "visual_obs",
            "payload": {
                "visual_id": vid,
                "caption": caption,
                "meta": meta,
            },
        });
        self.session_turns.write().await.push(entry);
        vid
    }

    pub async fn pin_loaded_skill(&self, path: &str, content: &str) -> bool {
        let mut map = self.loaded_skills.write().await;
        if map.contains_key(path) {
            return false;
        }
        // Keep bounded memory footprint (max 8 pinned skills per session)
        while map.len() >= 8 {
            if let Some(oldest_k) = map.keys().next().cloned() {
                map.remove(&oldest_k);
            } else {
                break;
            }
        }
        map.insert(path.to_string(), content.to_string());
        true
    }

    pub async fn is_skill_loaded(&self, path: &str) -> bool {
        self.loaded_skills.read().await.contains_key(path)
    }

    pub async fn loaded_skill_paths(&self) -> Vec<String> {
        self.loaded_skills.read().await.keys().cloned().collect()
    }

    pub async fn reset_session_only(&self) {
        // Strictly clears Session Context only; SLAM and long-term SQLite memory remain untouched.
        *self.session_summary.write().await = String::new();
        self.session_turns.write().await.clear();
        self.loaded_skills.write().await.clear();
        self.visual_frames.write().await.clear();
        *self.active_task.write().await = None;
    }

    pub async fn build_judger_view(&self) -> JudgerView {
        let turns = self.session_turns.read().await;
        let tail = turns.iter().rev().take(6).rev().cloned().collect();
        JudgerView {
            slam_snapshot: self.slam_snapshot.read().await.clone(),
            active_task: self.active_task.read().await.clone(),
            recent_turns: tail,
        }
    }

    pub async fn build_agent_prompt(&self, active_skill_sop: Option<&str>) -> Value {
        self.build_agent_prompt_with_vision(active_skill_sop, 0).await
    }

    pub async fn build_agent_prompt_with_vision(
        &self,
        active_skill_sop: Option<&str>,
        visual_window_frames: usize,
    ) -> Value {
        let turns = self.session_turns.read().await.clone();
        let mut active_visuals = serde_json::Map::new();
        if visual_window_frames > 0 {
            let mut recent_ids: Vec<u64> = turns
                .iter()
                .rev()
                .filter(|t| t["kind"].as_str() == Some("visual_obs"))
                .filter_map(|t| t["payload"]["visual_id"].as_u64())
                .take(visual_window_frames)
                .collect();
            recent_ids.sort_unstable();
            let vmap = self.visual_frames.read().await;
            for vid in recent_ids {
                if let Some(snap) = vmap.get(&vid) {
                    active_visuals.insert(vid.to_string(), snap.clone());
                }
            }
        }
        let loaded_skills = self.loaded_skills.read().await.clone();
        json!({
            "slam_always_injected": *self.slam_snapshot.read().await,
            "active_task": *self.active_task.read().await,
            "active_skill_sop": active_skill_sop,
            "loaded_skills": loaded_skills,
            "session_summary": *self.session_summary.read().await,
            "session_turns": turns,
            "active_visuals": Value::Object(active_visuals),
        })
    }

    pub async fn session_turns_snapshot(&self) -> Vec<Value> {
        self.session_turns.read().await.clone()
    }

    pub async fn maybe_compact_session_only(&self) -> bool {
        let turns = self.session_turns.read().await;
        let approx_chars: usize = turns
            .iter()
            .map(|t| serde_json::to_string(t).map(|s| s.len()).unwrap_or(0))
            .sum();
        drop(turns);

        // ~4 chars per token heuristic; strictly compacts Session only
        if approx_chars / 4 < self.compact_token_threshold {
            return false;
        }
        let mut turns = self.session_turns.write().await;
        if turns.len() <= 8 {
            return false;
        }
        let mut split = turns.len() - 6;
        // Avoid slicing right between an assistant_tool_calls in turns[..split] and its
        // immediately following action_result(s) at turns[split..], without blocking compaction
        // when turns contain standalone action_result events with no preceding tool_calls.
        if turns[split]["kind"].as_str() == Some("action_result") {
            let mut probe = split;
            while probe > 0 && turns[probe - 1]["kind"].as_str() == Some("action_result") {
                probe -= 1;
            }
            if probe > 0 && turns[probe - 1]["kind"].as_str() == Some("assistant_tool_calls") {
                let mut fwd = split;
                while fwd < turns.len() && turns[fwd]["kind"].as_str() == Some("action_result") {
                    fwd += 1;
                }
                if fwd < turns.len() {
                    split = fwd;
                } else if probe > 1 {
                    split = probe - 1;
                }
            }
        }
        if split == 0 || split >= turns.len() {
            return false;
        }
        let old: Vec<Value> = turns.drain(..split).collect();
        let compact_line = crate::memory::compactor::summarize_turns(&old);
        let mut summary = self.session_summary.write().await;
        if !summary.is_empty() {
            summary.push('\n');
        }
        summary.push_str(&compact_line);
        true
    }

    pub async fn drain_unextracted_chat_window(&self) -> Option<Value> {
        let mut buf = self.unextracted_turns.write().await;
        if buf.is_empty() {
            return None;
        }
        let drained: Vec<Value> = buf.drain(..).collect();
        Some(json!({ "events": drained }))
    }

    pub fn apply_fact_patch(&self, patch: &Value) {
        if let Some(facts) = patch["env_facts"].as_array() {
            for f in facts {
                if let (Some(id), Some(cat), Some(name)) = (
                    f["entity_id"].as_str(),
                    f["category"].as_str(),
                    f["name"].as_str(),
                ) {
                    self.upsert_env_fact(id, cat, name, &f["data"]);
                }
            }
        }
        if let Some(persons) = patch["person_profiles"].as_array() {
            for p in persons {
                if let (Some(id), Some(name), Some(role)) = (
                    p["person_id"].as_str(),
                    p["display_name"].as_str(),
                    p["role"].as_str(),
                ) {
                    self.upsert_person_profile(id, name, role, &p["data"]);
                }
            }
        }
    }

    pub async fn dispatch_read_tool(&self, name: &str, args: &Value) -> Value {
        crate::memory::tools::dispatch_memory_tool(
            name,
            args,
            &self.env_facts_cache,
            &self.persons_cache,
        )
    }

    pub fn memory_stats(&self) -> Value {
        let env_count = self.env_facts_cache.lock().unwrap().len();
        let person_count = self.persons_cache.lock().unwrap().len();
        json!({
            "sqlite_enabled": self.sqlite_available,
            "db_path": self.db_path.to_string_lossy(),
            "env_facts_count": env_count,
            "person_profiles_count": person_count,
        })
    }
}

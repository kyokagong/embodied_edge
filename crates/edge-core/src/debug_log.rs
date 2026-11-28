//! On-demand Q1 diagnostics. Execution uses its existing binding and time checks.
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, DirBuilder, OpenOptions},
    io::{self, BufWriter, Write},
    os::unix::fs::{DirBuilderExt, OpenOptionsExt},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicU64, Ordering::Relaxed},
        mpsc::{self, RecvTimeoutError, SyncSender},
        Arc, RwLock,
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

const PART_BYTES: u64 = 128 * 1024 * 1024;
const COMPONENTS: [&str; 3] = ["control-core", "policy-runner", "robot-runtime"];

#[derive(Clone)]
pub struct Paths {
    pub config: PathBuf,
    pub root: PathBuf,
}

impl Paths {
    pub fn from_env() -> Option<Self> {
        let config = PathBuf::from(std::env::var_os("EMBODIED_DEBUG_CONFIG")?);
        let root = PathBuf::from(std::env::var_os("EMBODIED_DEBUG_ROOT")?);
        (config.is_absolute() && root.is_absolute()).then_some(Self { config, root })
    }

    fn status_file(&self, component: &str) -> PathBuf {
        self.config
            .with_file_name(".debug-status")
            .join(format!("{component}.json"))
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Settings {
    session: String,
    enabled: bool,
}

fn wall_ns() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos()
}

fn unique_id() -> String {
    static SERIAL: AtomicU64 = AtomicU64::new(0);
    format!(
        "{:x}-{:x}-{:x}",
        wall_ns(),
        std::process::id(),
        SERIAL.fetch_add(1, Relaxed)
    )
}

fn directory(path: &Path) -> io::Result<()> {
    DirBuilder::new().recursive(true).mode(0o700).create(path)
}

fn put(path: &Path, value: &impl Serialize) -> io::Result<()> {
    let parent = path
        .parent()
        .ok_or_else(|| io::Error::other("debug path has no parent"))?;
    directory(parent)?;
    let temporary = parent.join(format!(".debug-{}.tmp", unique_id()));
    let result = (|| {
        let mut file = OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(&temporary)?;
        serde_json::to_writer(&mut file, value)?;
        file.write_all(b"\n")?;
        fs::rename(&temporary, path)
    })();
    if result.is_err() {
        let _ = fs::remove_file(&temporary);
    }
    result
}

fn read_settings(path: &Path) -> io::Result<Option<Settings>> {
    match fs::read(path) {
        Ok(bytes) => {
            let value: Settings = serde_json::from_slice(&bytes)?;
            if value.session.is_empty()
                || value.session.len() > 80
                || !value
                    .session
                    .bytes()
                    .all(|b| b.is_ascii_hexdigit() || b == b'-')
            {
                return Err(io::Error::other("invalid debug session id"));
            }
            Ok(Some(value))
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e),
    }
}

/// The console is the only settings writer. A repeated enable preserves the session.
pub fn set_enabled(paths: &Paths, enabled: bool) -> io::Result<()> {
    let old = read_settings(&paths.config)?;
    if old.is_none() && !enabled {
        return Ok(());
    }
    if old.as_ref().is_some_and(|s| s.enabled == enabled) {
        return Ok(());
    }
    let session = if enabled {
        unique_id()
    } else {
        old.map_or_else(unique_id, |s| s.session)
    };
    put(&paths.config, &Settings { session, enabled })
}

pub fn status(paths: &Paths) -> io::Result<Value> {
    let desired = read_settings(&paths.config)?;
    let enabled = desired.as_ref().is_some_and(|v| v.enabled);
    let session = desired.as_ref().map(|v| v.session.as_str());
    let roles: serde_json::Map<String, Value> = COMPONENTS
        .into_iter()
        .map(|role| {
            let row = fs::read(paths.status_file(role))
                .ok()
                .and_then(|b| serde_json::from_slice::<Value>(&b).ok());
            let row = row.filter(|v| {
                v["debug_session_id"].as_str() == session
                    && v["enabled"] == enabled
                    && v["heartbeat_unix_ns"]
                        .as_str()
                        .and_then(|s| s.parse::<u128>().ok())
                        .is_some_and(|t| {
                            wall_ns()
                                .checked_sub(t)
                                .is_some_and(|age| age < 3_000_000_000)
                        })
            });
            (
                role.into(),
                row.unwrap_or_else(|| json!({"state":"waiting"})),
            )
        })
        .collect();
    Ok(
        json!({"available":true,"enabled":enabled,"debug_session_id":session,
        "directory":session.map(|id| paths.root.join(id)), "services":roles}),
    )
}

/// Stable across independently running processes. Distinct accepted playbacks
/// use distinct task generations, even when the selected resource is identical.
pub fn trace_id(session: &str, epoch: u64, generation: u64) -> String {
    let mut digest = Sha256::new();
    digest.update(session.as_bytes());
    digest.update(epoch.to_be_bytes());
    digest.update(generation.to_be_bytes());
    format!("{:x}", digest.finalize())
}

type Payload = Box<dyn FnOnce() -> Arc<Value> + Send>;
struct Record {
    session: Arc<Settings>,
    sequence: u64,
    mono_ns: Option<u64>,
    unix_ns: u128,
    payload: Payload,
}

#[derive(Clone)]
pub struct Recorder {
    tx: SyncSender<Record>,
    session: Arc<RwLock<Option<Arc<Settings>>>>,
    sequence: Arc<AtomicU64>,
    dropped: Arc<AtomicU64>,
}

impl Recorder {
    pub fn from_env(component: &'static str, startup: Value) -> Option<Self> {
        Self::start(Paths::from_env()?, component, startup)
            .map_err(|e| {
                eprintln!("{component} debug recorder: {e}");
            })
            .ok()
    }

    pub fn start(paths: Paths, component: &'static str, startup: Value) -> io::Result<Self> {
        let (tx, rx) = mpsc::sync_channel::<Record>(256);
        let session = Arc::new(RwLock::new(None));
        let dropped = Arc::new(AtomicU64::new(0));
        let active = session.clone();
        let misses = dropped.clone();
        std::thread::Builder::new().name(format!("{component}-debug")).spawn(move || {
            let mut writer = Writer::new(paths, component);
            let mut refresh_at = Instant::now();
            let mut applied = None::<String>;
            let mut recording_error = None;
            let mut baseline_drops = 0;
            let mut last_report = Instant::now() - Duration::from_secs(1);
            loop {
                if Instant::now() >= refresh_at {
                    if let Err(e) = writer.flush() {
                        recording_error = Some(e.to_string());
                    }
                    let config = read_settings(&writer.paths.config);
                    let config_error = config.as_ref().err().map(ToString::to_string);
                    let config = config.ok().flatten();
                    let wanted = config.as_ref().filter(|s| s.enabled);
                    let next = wanted.map(|s| s.session.clone());
                    let changed = next != applied;
                    if changed {
                        if let Some(s) = wanted {
                            baseline_drops = misses.load(Relaxed);
                            recording_error = writer.write(s, 0, crate::policy_rpc::clock_ns().ok(), wall_ns(),
                                &json!({"event":"debug_started","detail":startup})).err().map(|e| e.to_string());
                        } else {
                            if let Some(id) = &applied {
                                let closed = Settings { session: id.clone(), enabled: false };
                                if let Err(e) = writer.write(&closed, 0, crate::policy_rpc::clock_ns().ok(), wall_ns(),
                                    &json!({"event":"debug_stopped","dropped":misses.load(Relaxed).saturating_sub(baseline_drops)})) {
                                    recording_error = Some(e.to_string());
                                }
                            }
                        }
                        *active.write().unwrap() = wanted.cloned().map(Arc::new);
                        applied = next;
                    }
                    let failure = config_error.as_ref().or(recording_error.as_ref());
                    if changed || last_report.elapsed() >= Duration::from_secs(1) {
                        let _ = writer.report(config.as_ref(), misses.load(Relaxed).saturating_sub(baseline_drops), failure);
                        last_report = Instant::now();
                    }
                    refresh_at = Instant::now() + Duration::from_millis(250);
                }
                match rx.recv_timeout(refresh_at.saturating_duration_since(Instant::now())) {
                    Ok(record) => {
                        if let Err(e) = writer.write(&record.session, record.sequence, record.mono_ns,
                                                     record.unix_ns, &(record.payload)()) {
                            recording_error = Some(e.to_string());
                            writer.output = None;
                        }
                    }
                    Err(RecvTimeoutError::Disconnected) => {
                        let _ = writer.flush();
                        break;
                    }
                    Err(RecvTimeoutError::Timeout) => {
                        if let Err(e) = writer.flush() {
                            recording_error = Some(e.to_string());
                        }
                    }
                }
            }
        })?;
        Ok(Self {
            tx,
            session,
            sequence: Arc::new(AtomicU64::new(1)),
            dropped,
        })
    }

    pub fn enabled(&self) -> bool {
        self.session.try_read().is_ok_and(|s| s.is_some())
    }

    pub fn record(&self, payload: impl FnOnce() -> Arc<Value> + Send + 'static) {
        let Ok(active) = self.session.try_read() else {
            self.dropped.fetch_add(1, Relaxed);
            return;
        };
        let Some(session) = active.clone() else {
            return;
        };
        let sequence = self.sequence.fetch_add(1, Relaxed);
        let row = Record {
            session,
            sequence,
            mono_ns: crate::policy_rpc::clock_ns().ok(),
            unix_ns: wall_ns(),
            payload: Box::new(payload),
        };
        if self.tx.try_send(row).is_err() {
            self.dropped.fetch_add(1, Relaxed);
        }
    }
}

#[derive(Clone, Deserialize)]
struct Route {
    runtime_session: String,
    control_epoch: u64,
    task_generation: u64,
    task_id: String,
}

impl Route {
    fn is_standing(&self) -> bool {
        matches!(
            self.task_id.as_str(),
            "standing_neutral" | "standing_half_squat"
        )
    }

    fn same_owner(&self, other: &Self) -> bool {
        self.runtime_session == other.runtime_session && self.control_epoch == other.control_epoch
    }

    fn trace(&self) -> String {
        trace_id(
            &self.runtime_session,
            self.control_epoch,
            self.task_generation,
        )
    }
}

struct Output {
    directory: PathBuf,
    part: u64,
    bytes: u64,
    file: BufWriter<fs::File>,
}

struct Writer {
    paths: Paths,
    component: &'static str,
    instance: String,
    output: Option<Output>,
    play: Option<Route>,
    boot_id: Option<String>,
    task_session: Option<String>,
}

impl Writer {
    fn new(paths: Paths, component: &'static str) -> Self {
        Self {
            paths,
            component,
            instance: unique_id(),
            output: None,
            play: None,
            boot_id: fs::read_to_string("/proc/sys/kernel/random/boot_id")
                .ok()
                .map(|s| s.trim().into()),
            task_session: None,
        }
    }

    fn report(
        &self,
        desired: Option<&Settings>,
        dropped: u64,
        error: Option<&String>,
    ) -> io::Result<()> {
        let enabled = desired.is_some_and(|s| s.enabled);
        put(
            &self.paths.status_file(self.component),
            &json!({
                "state":if error.is_some() || (enabled && dropped > 0) {"degraded"} else if enabled {"recording"} else {"off"},
                "debug_session_id":desired.map(|s| &s.session), "enabled":enabled, "service_instance_id":self.instance,
                "heartbeat_unix_ns":wall_ns().to_string(), "dropped":dropped, "error":error
            }),
        )
    }

    fn flush(&mut self) -> io::Result<()> {
        if let Some(output) = &mut self.output {
            output.file.flush()?;
        }
        Ok(())
    }

    fn write(
        &mut self,
        settings: &Settings,
        seq: u64,
        mono: Option<u64>,
        unix: u128,
        payload: &Value,
    ) -> io::Result<()> {
        if self.task_session.as_deref() != Some(&settings.session) {
            self.task_session = Some(settings.session.clone());
            self.play = None;
        }
        let event = payload
            .get("event")
            .or_else(|| payload.get("kind"))
            .and_then(Value::as_str)
            .unwrap_or("audit");
        let binding = payload
            .get("to")
            .or_else(|| payload.pointer("/detail/target/binding"))
            .or_else(|| payload.pointer("/target/binding"))
            .or_else(|| payload.pointer("/receipt/binding"))
            .or_else(|| {
                (event != "task_transition")
                    .then(|| payload.get("binding"))
                    .flatten()
            });
        let route = binding.and_then(|value| Route::deserialize(value).ok());
        let explicit = payload["trace_id"]
            .as_str()
            .filter(|s| s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit()));
        let exit = matches!(
            event,
            "fence"
                | "stop_requested"
                | "stop_attempt"
                | "finite_damping_exit"
                | "stop_return"
                | "stop_confirmation"
                | "episode_fault"
                | "runtime_fault"
                | "policy_stop_result"
                | "disconnect_fence"
                | "observation_error"
                | "guard_violation"
        );
        let preview = payload["preview_mode"] == true
            || payload["mode"] == "preview"
            || payload
                .pointer("/trace/target_sequence")
                .and_then(Value::as_u64)
                == Some(0);
        let trace = if let Some(id) = explicit {
            Some(id.into())
        } else if let Some(route) = &route {
            if route.is_standing() {
                self.play
                    .as_ref()
                    .filter(|p| p.same_owner(route))
                    .map(Route::trace)
            } else if !preview {
                self.play = Some(route.clone());
                Some(route.trace())
            } else {
                None
            }
        } else if exit
            || matches!(
                event,
                "sdk_source_sample"
                    | "sdk_telemetry"
                    | "publication_sample_return"
                    | "sample_return"
            )
        {
            self.play.as_ref().map(Route::trace)
        } else {
            None
        };
        let root = self.paths.root.join(&settings.session);
        let base = match &trace {
            Some(id) => root.join("tasks").join(id),
            None => root.join("session-events"),
        };
        let dest = base.join(self.component).join(&self.instance);
        let context = route
            .as_ref()
            .or_else(|| trace.as_ref().and(self.play.as_ref()));
        let mut row = json!({
            "schema":"embodied.debug/v1", "level":"DEBUG", "component":self.component,
            "event":event, "event_seq":seq.to_string(), "service_instance_id":self.instance,
            "debug_session_id":settings.session, "trace_id":trace, "request_id":payload["request_id"],
            "task_id":context.map(|r| r.task_id.as_str()).or_else(||payload["task_id"].as_str()),
            "runtime_session":context.map(|r| r.runtime_session.as_str()),
            "control_epoch":context.map(|r| r.control_epoch.to_string()),
            "task_generation":context.map(|r| r.task_generation.to_string()),
            "target_sequence":sequence_field(payload, &["/target_sequence","/detail/target/sequence","/target/sequence","/receipt/sequence","/trace/target_sequence"]),
            "observation_sequence":sequence_field(payload, &["/target/observation_sequence","/detail/target/observation_sequence","/trace/observation_sequence","/observation_sequence","/observation/sequence"]),
            "sdk_sample_sequence":sequence_field(payload, &["/sdk_sample_sequence","/motor_state_sequence"]),
            "phase": if exit { "exit" } else if route.as_ref().is_some_and(Route::is_standing) { "standing" } else if trace.is_some() { "playing" } else { "session" },
            "wall_unix_ns":unix.to_string(), "clock_domain":"linux_clock_monotonic", "boot_id":self.boot_id,
            "logged_mono_ns":mono.map(|n| n.to_string())
        });
        if event == "debug_started" {
            row["metadata"] = json!({"executable":std::env::current_exe().ok(),"pid":std::process::id(),
                "deployment":std::env::var_os("EMBODIED_DEBUG_RELEASE").map(PathBuf::from)});
            row["startup"] = payload["detail"].clone();
            put(&dest.join("startup.json"), &row)?;
            if self.component == "control-core" && !root.join("session.json").exists() {
                put(&root.join("session.json"), &row)?;
            }
        }
        if self.output.as_ref().is_none_or(|o| o.directory != dest) {
            self.flush()?;
            directory(&dest)?;
            let latest = fs::read_dir(&dest)?
                .filter_map(Result::ok)
                .filter_map(|entry| {
                    entry
                        .file_name()
                        .to_str()?
                        .strip_prefix("part-")?
                        .strip_suffix(".jsonl")?
                        .parse::<u64>()
                        .ok()
                })
                .max()
                .unwrap_or(0);
            self.output = Some(open_part(dest.clone(), latest)?);
        }
        let output = self.output.as_mut().unwrap();
        // Serialize the whole payload on this thread. Part size never limits a row.
        let mut bytes = serde_json::to_vec(&row)?;
        bytes.pop(); // final brace of the envelope
        bytes.extend_from_slice(b",\"data\":");
        serde_json::to_writer(&mut bytes, payload)?;
        bytes.extend_from_slice(b"}\n");
        if output.bytes != 0 && output.bytes.saturating_add(bytes.len() as u64) > PART_BYTES {
            output.file.flush()?;
            *output = open_part(output.directory.clone(), output.part + 1)?;
        }
        output.file.write_all(&bytes)?;
        output.bytes += bytes.len() as u64;
        if self.component == "policy-runner" && trace.is_some() && !base.join("task.json").exists()
        {
            put(&base.join("task.json"), &row)?;
        }
        let failure = matches!(
            event,
            "episode_fault" | "runtime_fault" | "observation_error" | "guard_violation"
        ) || event == "sdk_return"
            && (!payload["detail"]["sdk_error"].is_null()
                || !payload["detail"]["gate_error"].is_null());
        if trace.is_some() && failure && !dest.join("first-fault.json").exists() {
            row["failure"] = payload.clone();
            output.file.flush()?;
            put(&dest.join("first-fault.json"), &row)?;
        }
        if trace.is_some() {
            // Terminal events and return-to-stand leave a durable index. The JSONL
            // stream remains the authoritative event history.
            let returning = route.as_ref().is_some_and(Route::is_standing)
                && (event == "sdk_publication"
                    || event == "sdk_return"
                        && !payload["detail"]["commanded_native"].is_null()
                        && payload["detail"]["gate_error"].is_null());
            let stopped = event == "stop_confirmation" && payload["state"] == "disarmed"
                || event == "policy_stop_result" && payload["stopped"] == true;
            if returning || stopped || event == "episode_fault" {
                row["end_reason"] = json!(if returning {
                    "standing_target_published"
                } else if stopped {
                    "stopped"
                } else {
                    "fault"
                });
                row["reason"] = payload["reason"].clone();
                output.file.flush()?;
                put(&dest.join("end.json"), &row)?;
                if self.component == "policy-runner" {
                    put(&base.join("summary.json"), &row)?;
                }
                self.play = None;
            }
        }
        Ok(())
    }
}

fn sequence_field(payload: &Value, candidates: &[&str]) -> Option<String> {
    candidates.iter().find_map(|p| {
        payload.pointer(p).and_then(|v| {
            v.as_u64()
                .map(|n| n.to_string())
                .or_else(|| v.as_str().map(str::to_owned))
        })
    })
}

fn open_part(directory: PathBuf, part: u64) -> io::Result<Output> {
    let path = directory.join(format!("part-{part:06}.jsonl"));
    let file = OpenOptions::new()
        .create(true)
        .append(true)
        .mode(0o600)
        .open(path)?;
    let bytes = file.metadata()?.len();
    Ok(Output {
        directory,
        part,
        bytes,
        file: BufWriter::new(file),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_binding_links_three_writers_and_preserves_large_payload_across_restarts() {
        let temp = std::env::temp_dir().join(format!("debug-test-{}", unique_id()));
        let paths = Paths {
            config: temp.join("diagnostics.json"),
            root: temp.join("debug"),
        };
        set_enabled(&paths, true).unwrap();
        let config = read_settings(&paths.config).unwrap().unwrap();
        let binding = json!({"runtime_session":"sdk-test","control_epoch":2,"task_generation":9,"task_id":"baji"});
        let trace = trace_id("sdk-test", 2, 9);
        let task = paths.root.join(&config.session).join("tasks").join(&trace);
        let large = "x".repeat(700_000);
        let mut events = Vec::new();
        for component in COMPONENTS {
            let mut writer = Writer::new(paths.clone(), component);
            let event = match component {
                "control-core" => {
                    json!({"event":"http_command_result","trace_id":trace,"request_id":"play1"})
                }
                "policy-runner" => json!({"event":"policy_inference","binding":binding,
                    "trace":{"target_sequence":123},"tensor_fixture":large}),
                _ => json!({"event":"target_transform","target":{"binding":binding,
                    "sequence":123,"observation_sequence":33},"sdk_sample_sequence":34}),
            };
            writer.write(&config, 1, Some(2), 3, &event).unwrap();
            writer.flush().unwrap();
            let part = task
                .join(component)
                .join(&writer.instance)
                .join("part-000000.jsonl");
            events.push(serde_json::from_str::<Value>(&fs::read_to_string(part).unwrap()).unwrap());
        }
        assert!(events.iter().all(|e| e["trace_id"] == trace));
        assert_eq!(events[0]["request_id"], "play1");
        assert_eq!(events[1]["data"]["tensor_fixture"], large);
        assert_eq!(events[1]["target_sequence"], events[2]["target_sequence"]);
        assert_eq!(events[2]["observation_sequence"], "33");
        assert_eq!(events[2]["sdk_sample_sequence"], "34");
        let mut restarted = Writer::new(paths.clone(), "policy-runner");
        restarted
            .write(
                &config,
                1,
                Some(2),
                3,
                &json!({"event":"target_prepared","target":{"binding":binding,"sequence":124}}),
            )
            .unwrap();
        restarted.flush().unwrap();
        assert_eq!(fs::read_dir(task.join("policy-runner")).unwrap().count(), 2);
        fs::remove_dir_all(temp).unwrap();
    }
}

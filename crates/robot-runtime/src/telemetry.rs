//! Single-owner SDK telemetry. Callbacks replace one latest snapshot; a worker
//! samples it at 10 Hz and owns all serialization, journaling and atomic disk I/O.
use edge_core::audit::Journal;
use serde_json::{json, Value};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Condvar, Mutex,
    },
    thread,
    time::Duration,
};
pub const SCHEMA: &str = "embodied.q1.sdk-state/v1";
const MAX_BYTES: usize = 65536;
#[derive(Default)]
struct Latest {
    diagnostics: Option<Value>,
    received_unix_ms: Option<u64>,
    publication: Option<Value>,
    revision: u64,
    written: u64,
    coalesced: u64,
    stopping: bool,
    error: Option<&'static str>,
}
struct Shared {
    latest: Mutex<Latest>,
    wake: Condvar,
    audit: Arc<Journal>,
    session: String,
    configured: bool,
}
struct Owner {
    shared: Arc<Shared>,
    join: Mutex<Option<thread::JoinHandle<()>>>,
    _lock: Option<File>,
}
/// Cloneable callback handle. No additional ROS node, subscription or publisher.
#[derive(Clone)]
pub struct Sink {
    owner: Arc<Owner>,
}
impl Drop for Owner {
    fn drop(&mut self) {
        self.shared.latest.lock().unwrap().stopping = true;
        self.shared.wake.notify_all();
        if let Some(join) = self.join.lock().unwrap().take() {
            let _ = join.join();
        }
    }
}
struct Limited {
    bytes: Vec<u8>,
}
impl Write for Limited {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        if self.bytes.len().saturating_add(b.len()) > MAX_BYTES {
            return Err(io::Error::other("telemetry_snapshot_too_large"));
        }
        self.bytes.extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}
fn reject_links(path: &Path) -> io::Result<()> {
    for p in path.ancestors() {
        if p.as_os_str().is_empty() {
            continue;
        }
        match fs::symlink_metadata(p) {
            Ok(m) if m.file_type().is_symlink() => {
                return Err(io::Error::other("telemetry_symlink_rejected"))
            }
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
#[cfg(unix)]
fn private_metadata(m: &fs::Metadata) -> bool {
    use std::os::unix::fs::{MetadataExt, PermissionsExt};
    unsafe extern "C" {
        fn geteuid() -> u32;
    }
    m.is_file()
        && m.uid() == unsafe { geteuid() }
        && m.permissions().mode() & 0o077 == 0
        && m.nlink() == 1
}
#[cfg(not(unix))]
fn private_metadata(m: &fs::Metadata) -> bool {
    m.is_file()
}
fn options() -> OpenOptions {
    let mut o = OpenOptions::new();
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        o.mode(0o600);
        #[cfg(target_os = "linux")]
        o.custom_flags(0o400000);
    }
    o
}
fn validate_cache(path: &Path) -> io::Result<()> {
    reject_links(path)?;
    match fs::symlink_metadata(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(()),
        Err(e) => return Err(e),
        Ok(m) if !private_metadata(&m) || m.len() > MAX_BYTES as u64 => {
            return Err(io::Error::other("telemetry_existing_file_not_owned_cache"))
        }
        Ok(_) => {}
    }
    let mut bytes = Vec::new();
    options()
        .read(true)
        .open(path)?
        .take((MAX_BYTES + 1) as u64)
        .read_to_end(&mut bytes)?;
    let v: Value = serde_json::from_slice(&bytes)
        .map_err(|_| io::Error::other("telemetry_existing_file_not_owned_cache"))?;
    if v["schema"] != SCHEMA || v["robot_id"] != "q1" {
        return Err(io::Error::other("telemetry_existing_file_not_owned_cache"));
    }
    Ok(())
}
fn prepare_path(path: &Path) -> io::Result<File> {
    reject_links(path)?;
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut b = fs::DirBuilder::new();
    b.recursive(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        b.mode(0o700);
    }
    b.create(parent)?;
    validate_cache(path)?;
    let base = path
        .file_name()
        .ok_or_else(|| io::Error::other("invalid_telemetry_basename"))?
        .to_string_lossy();
    let lock = options()
        .write(true)
        .create(true)
        .open(parent.join(format!("{base}.owner.lock")))?;
    if !private_metadata(&lock.metadata()?) {
        return Err(io::Error::other("telemetry_owner_file_not_private"));
    }
    lock.try_lock()
        .map_err(|_| io::Error::other("telemetry_owner_already_locked"))?;
    // Recheck after acquiring ownership; another previous owner may have replaced it.
    validate_cache(path)?;
    Ok(lock)
}
fn atomic_write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    validate_cache(path)?;
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let base = path.file_name().unwrap().to_string_lossy();
    let temp = parent.join(format!(
        "{base}.tmp-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    let result = (|| {
        let mut f = options().write(true).create_new(true).open(&temp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
        validate_cache(path)?;
        fs::rename(&temp, path)?;
        Ok(())
    })();
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}
fn seq(v: &Value) -> Value {
    v.as_u64()
        .or_else(|| v.as_str()?.parse::<u64>().ok())
        .map(|n| json!(n.to_string()))
        .unwrap_or(Value::Null)
}
fn publication(event: &Value, session: &str) -> Result<Option<Value>, String> {
    if event["event"] != "publish_return" {
        return Ok(None);
    }
    let target = &event["target"];
    let b = &target["binding"];
    if b["runtime_session"] != session {
        return Err("telemetry_publication_session_mismatch".into());
    }
    let detail = &event["detail"];
    let success = detail["sdk_error"].is_null()
        && detail["commanded_native"].as_array().is_some_and(|a| {
            a.len() == 22 && a.iter().all(|n| n.as_f64().is_some_and(f64::is_finite))
        });
    Ok(Some(
        json!({"trace":{"runtime_session":session,"control_epoch":seq(&b["control_epoch"]),"task_id":b["task_id"],"task_generation":seq(&b["task_generation"]),"model_package":b["model_package"],"model_generation":seq(&b["model_generation"]),"model_sha256":null,"config_digest":null,"inference_sequence":seq(&target["sequence"]),"observation_sequence":seq(&target["observation_sequence"]),"source_sequence":seq(&target["source_sequence"]),"source_binding":b["source"]},"target_sequence":seq(&target["sequence"]),"sdk_sequence":null,"stage":if success{"sdk_published"}else{"rejected"},"published_at_ns":seq(&event["at_ns"]),"native_command_22_rad":if success{detail["commanded_native"].clone()}else{Value::Null},"motor_slots_22":detail["motor_slots"],"late":detail["late"],"sdk_error":detail["sdk_error"],"device_reported":false}),
    ))
}
impl Sink {
    pub fn open(path: Option<&Path>, session: &str, audit: Arc<Journal>) -> Result<Self, String> {
        if session.is_empty() || session.len() > 256 || session.chars().any(char::is_control) {
            return Err("invalid_telemetry_session".into());
        }
        audit.check()?;
        let lock = path
            .map(prepare_path)
            .transpose()
            .map_err(|_| "telemetry_cache_path_or_owner_invalid")?;
        let shared = Arc::new(Shared {
            latest: Mutex::new(Latest::default()),
            wake: Condvar::new(),
            audit,
            session: session.into(),
            configured: path.is_some(),
        });
        let worker = shared.clone();
        let output = path.map(Path::to_path_buf);
        let join = thread::Builder::new()
            .name("q1-telemetry".into())
            .spawn(move || run(worker, output))
            .map_err(|_| "telemetry_worker_spawn_failed")?;
        Ok(Self {
            owner: Arc::new(Owner {
                shared,
                join: Mutex::new(Some(join)),
                _lock: lock,
            }),
        })
    }
    pub fn clone_sink(&self) -> Self {
        self.clone()
    }
    pub fn check(&self) -> Result<(), String> {
        self.owner.shared.audit.check()?;
        match self.owner.shared.latest.lock().unwrap().error {
            Some(e) => Err(e.into()),
            None => Ok(()),
        }
    }
    pub fn update_diagnostics(&self, diagnostics: Value, now_unix_ms: u64) -> Result<(), String> {
        // Persistence failures must not block latest in-memory feedback.
        if !diagnostics.is_object() {
            return Err("telemetry_diagnostics_not_object".into());
        }
        let mut latest = self.owner.shared.latest.lock().unwrap();
        if latest.revision > latest.written {
            latest.coalesced = latest.coalesced.saturating_add(1)
        }
        latest.revision = latest
            .revision
            .checked_add(1)
            .ok_or("telemetry_revision_exhausted")?;
        latest.diagnostics = Some(diagnostics);
        latest.received_unix_ms = Some(now_unix_ms);
        Ok(())
    }
    pub fn publication_event(&self, event: Value) -> Result<(), String> {
        if let Some(p) = publication(&event, &self.owner.shared.session)? {
            let mut latest = self.owner.shared.latest.lock().unwrap();
            latest.revision = latest
                .revision
                .checked_add(1)
                .ok_or("telemetry_revision_exhausted")?;
            latest.publication = Some(p);
        }
        Ok(())
    }
    pub fn status(&self) -> Value {
        let latest = self.owner.shared.latest.lock().unwrap();
        let audit_ok = self.owner.shared.audit.status()["healthy"] == true;
        json!({"healthy":latest.error.is_none()&&audit_ok,"cache_configured":self.owner.shared.configured,"revision":latest.revision.to_string(),"written_revision":latest.written.to_string(),"coalesced":latest.coalesced,"queue_capacity":1,"error":latest.error.or(if audit_ok{None}else{Some("telemetry_audit_failed")})})
    }
}
fn run(shared: Arc<Shared>, path: Option<PathBuf>) {
    loop {
        let (revision, diagnostics, received, publication, stop) = {
            let latest = shared.latest.lock().unwrap();
            let latest = shared
                .wake
                .wait_timeout_while(latest, Duration::from_millis(100), |l| !l.stopping)
                .unwrap()
                .0;
            if latest.revision == latest.written {
                if latest.stopping {
                    break;
                } else {
                    continue;
                }
            }
            (
                latest.revision,
                latest.diagnostics.clone(),
                latest.received_unix_ms,
                latest.publication.clone(),
                latest.stopping,
            )
        };
        let result = (|| -> Result<(), &'static str> {
            shared.audit.check().map_err(|_| "telemetry_audit_failed")?;
            let snapshot = json!({"schema":SCHEMA,"robot_id":"q1","runtime_session":shared.session,"connected":diagnostics.is_some(),"received_unix_ms":received,"diagnostics":diagnostics,"last_publication":publication,"log_status":shared.audit.status()});
            let mut bounded = Limited {
                bytes: Vec::with_capacity(16384),
            };
            serde_json::to_writer(&mut bounded, &snapshot)
                .map_err(|_| "telemetry_snapshot_too_large_or_invalid")?;
            shared.audit.record(json!({"schema":"embodied.q1.flight/v1","event":"sdk_telemetry","runtime_session":shared.session,"received_unix_ms":received,"diagnostics":snapshot["diagnostics"],"last_publication":snapshot["last_publication"]})).map_err(|_|"telemetry_audit_failed")?;
            if let Some(path) = &path {
                atomic_write(path, &bounded.bytes).map_err(|_| "telemetry_atomic_write_failed")?;
            }
            Ok(())
        })();
        let mut latest = shared.latest.lock().unwrap();
        match result {
            Ok(()) => latest.written = revision,
            Err(e) => {
                latest.error = Some(e);
                break;
            }
        }
        if stop {
            break;
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::audit::Journal;
    use serde_json::{json, Value};
    use std::os::unix::fs::{symlink, PermissionsExt};
    use std::{fs, thread, time::Duration};
    use std::{
        path::{Path, PathBuf},
        sync::Arc,
    };
    fn dir() -> PathBuf {
        let d = std::env::temp_dir().join(format!(
            "q1-telemetry-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&d).unwrap();
        d
    }
    fn read(path: &Path) -> Value {
        for _ in 0..200 {
            if let Ok(b) = fs::read(path) {
                if let Ok(v) = serde_json::from_slice(&b) {
                    return v;
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
        panic!("no telemetry snapshot")
    }
    #[test]
    fn cache_preserves_raw_fields_receipts_and_clone_updates_latest_without_blocking_io() {
        let d = dir();
        let path = d.join("feedback.json");
        let audit = Arc::new(Journal::open_rotating(&d.join("audit"), 1024 * 1024, 2).unwrap());
        let sink = Sink::open(Some(&path), "runtime1", audit.clone()).unwrap();
        let other = sink.clone_sink();
        other.update_diagnostics(json!({"generated_at_ns":10000000000u64,"joint_received_at_ns":9900000000u64,"imu_received_at_ns":9800000000u64,"joint_header":{"joints":[{"name":"a","coil_temp":45,"motor_temp":49,"motor_vol":53}]},"sample_time_verified":false}),1000).unwrap();
        let v = read(&path);
        assert_eq!(v["schema"], "embodied.q1.sdk-state/v1");
        assert_eq!(v["runtime_session"], "runtime1");
        assert_eq!(v["received_unix_ms"], 1000);
        assert_eq!(v["diagnostics"]["joint_received_at_ns"], 9900000000u64);
        assert_eq!(
            v["diagnostics"]["joint_header"]["joints"][0]["coil_temp"],
            45
        );
        assert_eq!(
            fs::metadata(&path).unwrap().permissions().mode() & 0o777,
            0o600
        );
        assert!(fs::metadata(&path).unwrap().len() <= 65536);
        assert!(sink.check().is_ok());
        drop(other);
        drop(sink);
        drop(audit);
        let session = fs::read_dir(&d)
            .unwrap()
            .filter_map(Result::ok)
            .find(|e| e.file_type().unwrap().is_dir())
            .unwrap()
            .path();
        let lines = fs::read_dir(session)
            .unwrap()
            .filter_map(Result::ok)
            .filter(|e| e.file_name().to_string_lossy().starts_with("part-"))
            .map(|e| fs::read_to_string(e.path()).unwrap())
            .collect::<String>();
        assert!(lines.contains("sdk_telemetry"));
        assert!(lines.contains("coil_temp"));
        fs::remove_dir_all(d).unwrap();
    }
    #[test]
    fn existing_unrelated_files_symlinks_and_concurrent_cache_owners_are_rejected() {
        let d = dir();
        let audit = Arc::new(Journal::open_rotating(&d.join("audit"), 1024 * 1024, 2).unwrap());
        let path = d.join("feedback.json");
        fs::write(&path, "precious").unwrap();
        assert!(Sink::open(Some(&path), "r", audit.clone()).is_err());
        assert_eq!(fs::read_to_string(&path).unwrap(), "precious");
        fs::remove_file(&path).unwrap();
        symlink(d.join("outside"), &path).unwrap();
        assert!(Sink::open(Some(&path), "r", audit.clone()).is_err());
        fs::remove_file(&path).unwrap();
        let sink = Sink::open(Some(&path), "r", audit.clone()).unwrap();
        assert!(Sink::open(Some(&path), "r2", audit.clone()).is_err());
        drop(sink);
        drop(audit);
        fs::remove_dir_all(d).unwrap();
    }
    #[test]
    fn publication_evidence_is_bound_to_target_and_never_resets_sensor_receipt() {
        let d = dir();
        let path = d.join("feedback.json");
        let audit = Arc::new(Journal::open_rotating(&d.join("audit"), 1024 * 1024, 2).unwrap());
        let sink = Sink::open(Some(&path), "runtime1", audit.clone()).unwrap();
        sink.update_diagnostics(
            json!({"generated_at_ns":100,"joint_received_at_ns":80}),
            1000,
        )
        .unwrap();
        sink.publication_event(json!({"event":"publish_return","at_ns":120,"target":{"binding":{"runtime_session":"runtime1","control_epoch":1,"model_package":"m","task_id":"dance","task_generation":2,"model_generation":3},"sequence":7,"observation_sequence":5},"detail":{"commanded_native":vec![0.2;22],"motor_slots":[{"native_index":0,"position":0.3,"stiffness":10.0,"damping":1.0}],"sdk_error":null,"late":false}})).unwrap();
        let v = read(&path);
        assert_eq!(v["received_unix_ms"], 1000);
        assert_eq!(v["diagnostics"]["joint_received_at_ns"], 80);
        assert_eq!(v["last_publication"]["native_command_22_rad"][0], 0.2);
        assert_eq!(v["last_publication"]["trace"]["inference_sequence"], "7");
        assert_eq!(v["last_publication"]["stage"], "sdk_published");
        drop(sink);
        drop(audit);
        fs::remove_dir_all(d).unwrap();
    }
    #[test]
    fn failed_operational_audit_does_not_stop_latest_cache_writer() {
        let d = dir();
        let path = d.join("feedback.json");
        let audit = Arc::new(Journal::open_operational_rotating(&d.join("audit"), 1, 2).unwrap());
        let sink = Sink::open(Some(&path), "r", audit.clone()).unwrap();
        audit.record(json!({"force":"writer_failure"})).unwrap();
        for _ in 0..200 {
            if audit.status()["healthy"] == false {
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(audit.status()["healthy"], false);
        sink.update_diagnostics(json!({"sequence":55}), 1001)
            .unwrap();
        let v = read(&path);
        assert_eq!(v["diagnostics"]["sequence"], 55);
        assert_eq!(v["log_status"]["healthy"], false);
        drop(sink);
        drop(audit);
        fs::remove_dir_all(d).unwrap();
    }
    #[test]
    fn persistence_failure_is_observable_but_does_not_reject_in_memory_feedback() {
        let d = dir();
        let path = d.join("feedback.json");
        let audit = Arc::new(Journal::open_rotating(&d.join("audit"), 1024 * 1024, 2).unwrap());
        let sink = Sink::open(Some(&path), "r", audit.clone()).unwrap();
        sink.update_diagnostics(
            json!({"joint_header":{"joints":[{"name":"x".repeat(70000)}]}}),
            1000,
        )
        .unwrap();
        for _ in 0..200 {
            if sink.check().is_err() {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(sink.check().is_err());
        assert_eq!(sink.status()["healthy"], false);
        assert!(sink.update_diagnostics(json!({}), 1001).is_ok());
        assert!(!path.exists());
        drop(sink);
        drop(audit);
        let audit = Arc::new(Journal::open(&d.join("quota"), 1).unwrap());
        let sink = Sink::open(None, "r", audit.clone()).unwrap();
        audit.record(json!({"too":"long"})).unwrap();
        for _ in 0..200 {
            if audit.check().is_err() {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(sink.check().is_err());
        assert!(sink.publication_event(json!({})).is_ok());
        drop(sink);
        drop(audit);
        fs::remove_dir_all(d).unwrap();
    }
}

//! Bounded asynchronous JSONL journals. Operational logging never controls robot liveness.
use serde_json::{json, Value};
use std::{
    collections::VecDeque,
    fs::{self, File, OpenOptions},
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc::{self, SyncSender},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
#[derive(Default)]
struct Metrics {
    files: VecDeque<(PathBuf, u64)>,
    written: u64,
    total_bytes: u64,
    dropped: u64,
    critical_dropped: u64,
    recent_critical_events: VecDeque<Value>,
    archived_bytes: u64,
    namespace_sessions: usize,
    namespace_capacity_bytes: u64,
    failure_reason: Option<String>,
}
pub struct Journal {
    tx: Option<SyncSender<Arc<Value>>>,
    critical_tx: Option<SyncSender<Arc<Value>>>,
    #[cfg(feature = "q1")]
    debug: Option<crate::debug_log::Recorder>,
    operational: bool,
    preserve_all: bool,
    info_only: bool,
    failed: Arc<AtomicBool>,
    metrics: Arc<Mutex<Metrics>>,
    join: Option<thread::JoinHandle<()>>,
    // Held until the worker has drained and joined, including after writer failure.
    _owner: Option<File>,
}
struct Rotation {
    directory: PathBuf,
    part_bytes: u64,
    max_parts: usize,
    preserve_all: bool,
}

struct SegmentWriter {
    file: BufWriter<File>,
    max_bytes: u64,
    line_limit: usize,
    rotation: Option<Rotation>,
    stats: Arc<Mutex<Metrics>>,
    bytes: u64,
    generation: u64,
}
impl SegmentWriter {
    fn write_value(&mut self, value: &Value) -> io::Result<()> {
        let mut line = BoundedLine {
            bytes: Vec::with_capacity(4096),
            limit: self.line_limit - 1,
        };
        serde_json::to_writer(&mut line, value).map_err(io::Error::other)?;
        line.bytes.push(b'\n');
        let size = line.bytes.len() as u64;
        if self.rotation.as_ref().is_some_and(|r| r.preserve_all) {
            let m = self.stats.lock().unwrap();
            if m.archived_bytes.saturating_add(m.total_bytes).saturating_add(size) > 4 * 1024 * 1024 * 1024 {
                return Err(io::Error::other("audit_retained_namespace_capacity_exhausted"));
            }
        }
        if size > self.max_bytes {
            return Err(io::Error::other("audit_record_exceeds_part_quota"));
        }
        if self.bytes.saturating_add(size) > self.max_bytes {
            let r = self
                .rotation
                .as_ref()
                .ok_or_else(|| io::Error::other("audit_quota_exhausted"))?;
            self.file.flush()?;
            self.file.get_ref().sync_all()?;
            let old = {
                let m = self.stats.lock().unwrap();
                (!r.preserve_all && m.files.len() >= r.max_parts).then(|| m.files.front().unwrap().0.clone())
            };
            if let Some(old) = &old {
                fs::remove_file(old)?;
            }
            self.generation = self
                .generation
                .checked_add(1)
                .ok_or_else(|| io::Error::other("audit_generation_exhausted"))?;
            let path = r
                .directory
                .join(format!("part-{:020}.jsonl", self.generation));
            self.file = BufWriter::with_capacity(64 * 1024, private_file(&path, true)?);
            let mut m = self.stats.lock().unwrap();
            if old.is_some() {
                m.files.pop_front();
            }
            m.files.push_back((path, 0));
            self.bytes = 0;
            debug_assert_eq!(self.max_bytes, r.part_bytes);
        }
        self.file.write_all(&line.bytes)?;
        self.bytes += size;
        let mut m = self.stats.lock().unwrap();
        m.files.back_mut().unwrap().1 = self.bytes;
        m.written += 1;
        m.total_bytes += size;
        Ok(())
    }
}

// Serialize off the control thread without allocating beyond the line limit.
struct BoundedLine {
    bytes: Vec<u8>,
    limit: usize,
}
impl Write for BoundedLine {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.bytes.len().saturating_add(bytes.len()) > self.limit {
            return Err(io::Error::other("audit_record_too_large"));
        }
        self.bytes.extend_from_slice(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}
#[cfg(unix)]
fn owned_private(meta: &fs::Metadata) -> bool {
    use std::os::unix::fs::{MetadataExt, PermissionsExt};
    unsafe extern "C" {
        fn geteuid() -> u32;
    }
    meta.uid() == unsafe { geteuid() } && meta.permissions().mode() & 0o077 == 0
}
#[cfg(not(unix))]
fn owned_private(_: &fs::Metadata) -> bool {
    true
}
fn private_file(path: &Path, create_new: bool) -> io::Result<File> {
    let mut o = OpenOptions::new();
    o.write(true);
    if create_new {
        o.create_new(true);
    } else {
        o.create(true);
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        o.mode(0o600);
        // Linux O_NOFOLLOW. No optional libc dependency is needed by audit.
        #[cfg(target_os = "linux")]
        o.custom_flags(0o400000);
    }
    let file = o.open(path)?;
    if !file.metadata()?.is_file() {
        return Err(io::Error::other("audit_path_not_regular"));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let meta = file.metadata()?;
        if !owned_private(&meta) || meta.nlink() != 1 {
            return Err(io::Error::other("audit_file_not_private"));
        }
    }
    Ok(file)
}
fn reject_symlinks(path: &Path) -> io::Result<()> {
    for ancestor in path.ancestors() {
        if ancestor.as_os_str().is_empty() {
            continue;
        }
        match fs::symlink_metadata(ancestor) {
            Ok(m) if m.file_type().is_symlink() => {
                return Err(io::Error::other("audit_symlink_rejected"))
            }
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => {}
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
struct Archive {
    path: PathBuf,
    files: Vec<PathBuf>,
    bytes: u64,
    prunable: bool,
}
fn retained_archives(parent: &Path, base: &str) -> io::Result<Vec<Archive>> {
    let mut out = Vec::new();
    for entry in fs::read_dir(parent)? {
        let entry = entry?;
        let name = entry.file_name();
        let Some(name) = name.to_str() else { continue };
        if !name.starts_with(&format!("{base}.session-")) {
            continue;
        }
        let meta = fs::symlink_metadata(entry.path())?;
        if meta.file_type().is_symlink() {
            return Err(io::Error::other("audit_symlink_rejected"));
        }
        if !meta.is_dir() {
            continue;
        }
        if !owned_private(&meta) {
            continue;
        }
        let manifest = entry.path().join("manifest.json");
        let Ok(meta) = fs::symlink_metadata(&manifest) else {
            continue;
        };
        if !meta.is_file()
            || meta.file_type().is_symlink()
            || !owned_private(&meta)
            || meta.len() > 4096
        {
            continue;
        }
        let marker: Value = match serde_json::from_slice(&fs::read(&manifest)?) {
            Ok(v) => v,
            Err(_) => continue,
        };
        if marker["schema"] != "embodied.audit.session/v1" || marker["basename"] != base {
            continue;
        }
        let mut a = Archive {
            path: entry.path(),
            files: vec![manifest],
            bytes: 0,
            prunable: marker["retention"] != "preserve_all",
        };
        for file in fs::read_dir(entry.path())? {
            let file = file?;
            let name = file.file_name();
            if name == "manifest.json" {
                continue;
            }
            let name = name.to_str().unwrap_or("");
            let meta = fs::symlink_metadata(file.path())?;
            let part = name
                .strip_prefix("part-")
                .and_then(|s| s.strip_suffix(".jsonl"));
            if meta.is_file()
                && owned_private(&meta)
                && !meta.file_type().is_symlink()
                && part.is_some_and(|s| s.len() == 20 && s.bytes().all(|b| b.is_ascii_digit()))
            {
                a.bytes = a
                    .bytes
                    .checked_add(meta.len())
                    .ok_or_else(|| io::Error::other("audit_retention_overflow"))?;
                a.files.push(file.path());
            } else {
                a.prunable = false;
                // Preserve unknown entries, but do not let their disk use bypass
                // retention accounting. A nested directory cannot be bounded
                // without traversing unrelated contents, so refuse this namespace.
                if meta.is_dir() {
                    return Err(io::Error::other("audit_retention_unknown_directory"));
                }
                a.bytes = a
                    .bytes
                    .checked_add(meta.len())
                    .ok_or_else(|| io::Error::other("audit_retention_overflow"))?;
            }
        }
        out.push(a);
    }
    out.sort_by(|a, b| a.path.cmp(&b.path));
    Ok(out)
}
fn prune_archives(parent: &Path, base: &str, session_capacity: u64) -> io::Result<(u64, usize)> {
    let mut archives = retained_archives(parent, base)?;
    let capacity = session_capacity * 4;
    loop {
        let bytes = archives
            .iter()
            .try_fold(0u64, |n, a| n.checked_add(a.bytes))
            .ok_or_else(|| io::Error::other("audit_retention_overflow"))?;
        if archives.len() < 4 && bytes <= capacity - session_capacity {
            return Ok((bytes, archives.len()));
        }
        let i = archives
            .iter()
            .position(|a| a.prunable)
            .ok_or_else(|| io::Error::other("audit_retention_blocked_by_unknown_files"))?;
        let a = archives.remove(i);
        // Never recursive-remove: new or unknown entries make removal fail safely.
        for file in a.files.iter().rev() {
            fs::remove_file(file)?;
        }
        fs::remove_dir(a.path)?;
    }
}
impl Journal {
    /// Original one-file constructor: create-new, 64 KiB line limit and fail-closed quota.
    pub fn open(path: &Path, max_bytes: u64) -> Result<Self, String> {
        if max_bytes == 0 || max_bytes > 1_073_741_824 {
            return Err("invalid_audit_quota".into());
        }
        if let Some(p) = path.parent() {
            fs::create_dir_all(p).map_err(|e| e.to_string())?;
        }
        let file = private_file(path, true).map_err(|e| e.to_string())?;
        Self::start(file, path.to_path_buf(), max_bytes, 65536, None, None)
    }
    /// A new private session per open; retained segments have monotonic names.
    /// At most four managed sessions are retained; older closed sessions can be pruned.
    /// Existing sessions are never reused or overwritten. Unknown entries are preserved.
    pub fn open_rotating(path: &Path, part_bytes: u64, max_parts: usize) -> Result<Self, String> {
        Self::open_segmented(path, part_bytes, max_parts, false)
    }
    /// Preserve all parts and prior sessions within a 4 GiB namespace quota.
    /// A bounded writer queue applies backpressure instead of dropping records.
    /// Exhausting capacity is visible in status and never deletes existing data.
    pub fn open_operational_retained(path: &Path, part_bytes: u64) -> Result<Self, String> {
        let mut journal = Self::open_segmented(path, part_bytes, 1, true)?;
        journal.operational = true;
        journal.preserve_all = true;
        Ok(journal)
    }
    fn open_segmented(path: &Path, part_bytes: u64, max_parts: usize, preserve_all: bool) -> Result<Self, String> {
        if part_bytes == 0
            || max_parts == 0
            || max_parts > 128
            || part_bytes
                .checked_mul(max_parts as u64)
                .is_none_or(|n| n > 268_435_456)
        {
            return Err("invalid_audit_rotation_quota".into());
        }
        reject_symlinks(path).map_err(|e| e.to_string())?;
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."));
        let base = path
            .file_name()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .ok_or("invalid_audit_basename")?;
        let mut builder = fs::DirBuilder::new();
        builder.recursive(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        builder.create(parent).map_err(|e| e.to_string())?;
        reject_symlinks(parent).map_err(|e| e.to_string())?;
        let owner = private_file(&parent.join(format!("{base}.owner.lock")), false)
            .map_err(|e| e.to_string())?;
        owner
            .try_lock()
            .map_err(|_| "audit_owner_already_locked_or_lock_failed")?;
        let session_capacity = part_bytes * max_parts as u64;
        let (archived_bytes, closed_sessions) = if preserve_all {
            let archives = retained_archives(parent, base).map_err(|e| e.to_string())?;
            (archives.iter().map(|a| a.bytes).sum(), archives.len())
        } else {
            prune_archives(parent, base, session_capacity).map_err(|e| e.to_string())?
        };
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_err(|_| "audit_wall_clock_invalid")?
            .as_nanos();
        let directory = parent.join(format!(
            "{base}.session-{ns}-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        let mut b = fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            b.mode(0o700);
        }
        b.create(&directory).map_err(|e| e.to_string())?;
        let mut manifest =
            private_file(&directory.join("manifest.json"), true).map_err(|e| e.to_string())?;
        serde_json::to_writer(
            &mut manifest,
            &json!({"schema":"embodied.audit.session/v1","basename":base,"retention":if preserve_all {"preserve_all"} else {"bounded"}}),
        )
        .map_err(|e| e.to_string())?;
        manifest.sync_all().map_err(|e| e.to_string())?;
        let first = directory.join("part-00000000000000000000.jsonl");
        let file = private_file(&first, true).map_err(|e| e.to_string())?;
        let journal = Self::start(
            file,
            first,
            part_bytes,
            512 * 1024,
            Some(Rotation {
                directory,
                part_bytes,
                max_parts,
                preserve_all,
            }),
            Some(owner),
        )?;
        {
            let mut m = journal.metrics.lock().unwrap();
            m.archived_bytes = archived_bytes;
            m.namespace_sessions = closed_sessions + 1;
            m.namespace_capacity_bytes = if preserve_all {4 * 1024 * 1024 * 1024} else {session_capacity * 4};
        }
        Ok(journal)
    }
    /// Live control services use best-effort telemetry with a separate reserved
    /// important-event queue. Failures remain visible in status, never in control.
    /// Startup path/ownership errors still reject opening the journal.
    pub fn open_operational_rotating(
        path: &Path,
        part_bytes: u64,
        max_parts: usize,
    ) -> Result<Self, String> {
        let mut journal = Self::open_rotating(path, part_bytes, max_parts)?;
        journal.operational = true;
        Ok(journal)
    }
    fn start(
        file: File,
        path: PathBuf,
        max_bytes: u64,
        line_limit: usize,
        rotation: Option<Rotation>,
        owner: Option<File>,
    ) -> Result<Self, String> {
        let (tx, rx) = mpsc::sync_channel::<Arc<Value>>(256);
        let (critical_tx, critical_rx) = mpsc::sync_channel::<Arc<Value>>(64);
        let failed = Arc::new(AtomicBool::new(false));
        let error = failed.clone();
        let metrics = Arc::new(Mutex::new(Metrics {
            files: VecDeque::from([(path, 0)]),
            ..Default::default()
        }));
        let stats = metrics.clone();
        let join = thread::Builder::new()
            .name("edge-audit".into())
            .spawn(move || {
                let result = (|| -> io::Result<()> {
                    let mut writer = SegmentWriter { file: BufWriter::with_capacity(64 * 1024, file), max_bytes, line_limit, rotation, stats: stats.clone(), bytes: 0, generation: 0 };
                    let mut flushed = Instant::now();
                    let mut reported_drops = (0, 0);
                    let mut report_at = Instant::now();
                    loop {
                        // Reserved priority queue cannot be consumed by feedback.
                        let value = match critical_rx.try_recv() {
                            Ok(value) => Some(value),
                            Err(_) => match rx.recv_timeout(Duration::from_millis(10)) {
                                Ok(value) => Some(value),
                                Err(mpsc::RecvTimeoutError::Timeout) => None,
                                Err(mpsc::RecvTimeoutError::Disconnected) => match critical_rx.try_recv() {
                                    Ok(value) => Some(value),
                                    Err(_) => break,
                                },
                            },
                        };
                        if let Some(value) = value { writer.write_value(&value)?; }
                        // Summaries bypass the congested queue, so gaps are explicit.
                        let drops = { let m = stats.lock().unwrap(); (m.dropped, m.critical_dropped) };
                        if drops != reported_drops && report_at.elapsed() >= Duration::from_secs(1) {
                            writer.write_value(&json!({"component":"audit","event":"audit_records_dropped","dropped":drops.0,"critical_dropped":drops.1,"control_interrupted":false}))?;
                            reported_drops = drops;
                            report_at = Instant::now();
                        }
                        if flushed.elapsed() >= Duration::from_millis(100) {
                            writer.file.flush()?;
                            flushed = Instant::now();
                        }
                    }
                    let drops = { let m = stats.lock().unwrap(); (m.dropped, m.critical_dropped) };
                    if drops != reported_drops {
                        writer.write_value(&json!({"component":"audit","event":"audit_records_dropped","dropped":drops.0,"critical_dropped":drops.1,"control_interrupted":false}))?;
                    }
                    writer.file.flush()?;
                    writer.file.get_ref().sync_all()

                })();
                if let Err(reason) = result {
                    let reason = reason.to_string();
                    eprintln!("audit writer failed: {reason}");
                    stats.lock().unwrap().failure_reason.get_or_insert(reason);
                    error.store(true, Ordering::Release);
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            tx: Some(tx),
            critical_tx: Some(critical_tx),
            #[cfg(feature = "q1")]
            debug: None,
            operational: false,
            preserve_all: false,
            info_only: false,
            failed,
            metrics,
            join: Some(join),
            _owner: owner,
        })
    }
    pub fn check(&self) -> Result<(), String> {
        if !self.operational && self.failed.load(Ordering::Acquire) {
            Err("audit_write_failed_or_quota_exhausted".into())
        } else {
            Ok(())
        }
    }
    #[cfg(feature = "q1")]
    pub fn with_debug(mut self, debug: Option<crate::debug_log::Recorder>) -> Self {
        self.debug = debug;
        self
    }
    #[cfg(feature = "q1")]
    pub fn debug(&self) -> Option<&crate::debug_log::Recorder> {
        self.debug.as_ref().filter(|recorder| recorder.enabled())
    }
    pub fn with_info_only(mut self, info_only: bool) -> Self {
        self.info_only = info_only;
        self
    }
    pub fn is_info_only(&self) -> bool {
        self.info_only
    }
    pub fn record(&self, value: Value) -> Result<(), String> {
        if self.info_only {
            return self.check();
        }
        self.enqueue(value, false)
    }
    /// Reserved for operations, task transitions, stops and real faults. A bounded
    /// metadata ring remains available even if the disk writer fails completely.
    pub fn record_critical(&self, value: Value) -> Result<(), String> {
        self.enqueue(value, true)
    }
    fn enqueue(&self, value: Value, critical: bool) -> Result<(), String> {
        self.check()?;
        if critical {
            let event = value
                .get("event")
                .or_else(|| value.get("kind"))
                .and_then(Value::as_str)
                .unwrap_or("event");
            let mut m = self.metrics.lock().unwrap();
            if m.recent_critical_events.len() == 16 {
                m.recent_critical_events.pop_front();
            }
            m.recent_critical_events.push_back(json!({"event":event.chars().take(96).collect::<String>(),"at_ns":value.get("at_ns"),"reason":value.pointer("/detail/reason").or_else(||value.pointer("/detail/error")).or_else(||value.get("reason")).or_else(||value.get("error")).and_then(Value::as_str).map(|v|v.chars().take(256).collect::<String>())}));
        }
        let sender = if critical && self.operational && !self.preserve_all {
            &self.critical_tx
        } else {
            &self.tx
        };
        let value = Arc::new(value);
        #[cfg(feature = "q1")]
        if let Some(debug) = self.debug() {
            let payload = value.clone();
            debug.record(move || payload);
        }
        let sender = sender.as_ref().ok_or("audit_closed")?;
        let result = if self.preserve_all {
            sender.send(value).map_err(|error| mpsc::TrySendError::Disconnected(error.0))
        } else {
            sender.try_send(value)
        };
        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                let full = matches!(error, mpsc::TrySendError::Full(_));
                let mut m = self.metrics.lock().unwrap();
                m.dropped = m.dropped.saturating_add(1);
                if critical {
                    m.critical_dropped = m.critical_dropped.saturating_add(1);
                }
                if !self.operational || !full {
                    self.failed.store(true, Ordering::Release);
                    m.failure_reason.get_or_insert_with(|| {
                        if full {
                            "audit_queue_full"
                        } else {
                            "audit_writer_closed"
                        }
                        .into()
                    });
                }
                if self.operational {
                    Ok(())
                } else {
                    Err("audit_queue_full_or_writer_closed".into())
                }
            }
        }
    }
    /// Metadata only: paths, payloads and credentials are never returned.
    pub fn status(&self) -> Value {
        let m = self.metrics.lock().unwrap();
        json!({"healthy":!self.failed.load(Ordering::Acquire),"failure_reason":m.failure_reason,"control_blocking":!self.operational,"degraded":self.failed.load(Ordering::Acquire)||m.dropped>0,"retention":if self.preserve_all{"preserve_all"}else{"bounded"},"overflow_policy":if self.preserve_all{"backpressure"}else{"drop"},"queue_capacity":256,"critical_queue_capacity":64,"written":m.written,"dropped":m.dropped,"critical_dropped":m.critical_dropped,"recent_critical_events":m.recent_critical_events,
            "files":m.files.iter().map(|(p,n)|json!({"name":p.file_name().and_then(|s|s.to_str()),"bytes":n})).collect::<Vec<_>>(),
            "bytes":m.files.iter().map(|(_,n)|n).sum::<u64>(),"archived_bytes":m.archived_bytes,"namespace_bytes":m.archived_bytes+m.files.iter().map(|(_,n)|n).sum::<u64>(),"namespace_sessions":m.namespace_sessions,"namespace_capacity_bytes":m.namespace_capacity_bytes,"max_sessions":if self.preserve_all{None}else{Some(4)},"error":if self.failed.load(Ordering::Acquire){Some("audit_write_failed_or_quota_exhausted")}else{None}})
    }
}
impl Drop for Journal {
    fn drop(&mut self) {
        self.tx.take();
        self.critical_tx.take();
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn quota_failure_is_visible() {
        let p = std::env::temp_dir().join(format!(
            "audit-quota-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let j = Journal::open(&p, 1).unwrap();
        j.record(serde_json::json!({"long":"entry"})).unwrap();
        for _ in 0..100 {
            if j.check().is_err() {
                break;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(j.check().is_err());
        assert_eq!(
            j.status()["failure_reason"],
            "audit_record_exceeds_part_quota"
        );
        drop(j);
        std::fs::remove_file(p).unwrap();
    }
}

#[cfg(test)]
mod rotating_tests {
    use super::*;
    use std::fs;
    use std::os::unix::fs::{symlink, PermissionsExt};
    fn directory() -> std::path::PathBuf {
        let p = std::env::temp_dir().join(format!(
            "edge-rotating-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&p).unwrap();
        p
    }
    pub(super) fn wait_written(j: &Journal, count: u64) {
        for _ in 0..1000 {
            if j.status()["written"].as_u64() == Some(count) || j.check().is_err() {
                break;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(j.check().is_ok(), "{}", j.status());
        assert_eq!(j.status()["written"], count);
    }
    #[test]
    fn rotation_bounds_retention_and_restart_preserves_previous_session() {
        let dir = directory();
        let base = dir.join("flight.jsonl");
        let j = Journal::open_rotating(&base, 40, 2).unwrap();
        for i in 0..7 {
            j.record(serde_json::json!({"seq":i,"payload":"abcdefgh"}))
                .unwrap();
        }
        wait_written(&j, 7);
        assert_eq!(j.status()["files"].as_array().unwrap().len(), 2);
        assert!(j.status()["bytes"].as_u64().unwrap() <= 80);
        drop(j);
        let sessions = || {
            fs::read_dir(&dir)
                .unwrap()
                .filter_map(Result::ok)
                .filter(|e| e.file_type().unwrap().is_dir())
                .map(|e| e.path())
                .collect::<Vec<_>>()
        };
        let old = sessions();
        assert_eq!(old.len(), 1);
        let mut old_lines = fs::read_dir(&old[0])
            .unwrap()
            .filter_map(Result::ok)
            .filter(|e| e.path().extension().is_some_and(|s| s == "jsonl"))
            .map(|e| fs::read_to_string(e.path()).unwrap())
            .collect::<Vec<_>>();
        old_lines.sort();
        assert_eq!(old_lines.len(), 2);
        assert!(old_lines.iter().any(|s| s.contains("\"seq\":6")));
        let j = Journal::open_rotating(&base, 40, 2).unwrap();
        j.record(serde_json::json!({"seq":8})).unwrap();
        wait_written(&j, 1);
        drop(j);
        assert_eq!(sessions().len(), 2);
        let mut still = fs::read_dir(&old[0])
            .unwrap()
            .filter_map(Result::ok)
            .filter(|e| e.path().extension().is_some_and(|s| s == "jsonl"))
            .map(|e| fs::read_to_string(e.path()).unwrap())
            .collect::<Vec<_>>();
        still.sort();
        assert_eq!(old_lines, still);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn rotating_files_private_owner_exclusive_and_symlinks_rejected() {
        let dir = directory();
        let base = dir.join("flight");
        let j = Journal::open_rotating(&base, 1024, 2).unwrap();
        assert!(Journal::open_rotating(&base, 1024, 2).is_err());
        j.record(serde_json::json!({"seq":1})).unwrap();
        wait_written(&j, 1);
        for e in fs::read_dir(&dir).unwrap().filter_map(Result::ok) {
            let mode = e.metadata().unwrap().permissions().mode() & 0o777;
            assert_eq!(
                mode,
                if e.file_type().unwrap().is_dir() {
                    0o700
                } else {
                    0o600
                }
            );
            if e.file_type().unwrap().is_dir() {
                for f in fs::read_dir(e.path()).unwrap().filter_map(Result::ok) {
                    assert_eq!(f.metadata().unwrap().permissions().mode() & 0o777, 0o600);
                }
            }
        }
        drop(j);
        symlink(&base, dir.join("alias")).unwrap();
        assert!(Journal::open_rotating(&dir.join("alias"), 1024, 2).is_err());
        symlink(&dir, dir.join("nested-alias")).unwrap();
        assert!(Journal::open_rotating(&dir.join("nested-alias/other"), 1024, 2).is_err());
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn queue_full_is_visible_and_subsequent_records_are_refused() {
        let dir = directory();
        let mut j = Journal::open_rotating(&dir.join("flight"), 1024, 2).unwrap();
        let (tx, _rx) = mpsc::sync_channel(256);
        j.tx = Some(tx);
        for _ in 0..256 {
            j.record(serde_json::json!({})).unwrap();
        }
        assert!(j.record(serde_json::json!({})).is_err());
        assert!(j.check().is_err());
        assert_eq!(j.status()["healthy"], false);
        assert_eq!(j.status()["dropped"], 1);
        assert!(j.record(serde_json::json!({})).is_err());
        drop(j);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn rotating_accepts_full_inputs_but_rejects_oversized_records_and_old_open_stays_limited() {
        let dir = directory();
        let j = Journal::open_rotating(&dir.join("flight"), 1024 * 1024, 2).unwrap();
        j.record(serde_json::json!({"input":"x".repeat(100_000)}))
            .unwrap();
        wait_written(&j, 1);
        j.record(serde_json::json!({"input":"x".repeat(512*1024)}))
            .unwrap();
        for _ in 0..1000 {
            if j.check().is_err() {
                break;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(j.check().is_err());
        assert!(j.record(serde_json::json!({})).is_err());
        drop(j);
        let old = Journal::open(&dir.join("old"), 1024 * 1024).unwrap();
        old.record(serde_json::json!({"input":"x".repeat(100_000)}))
            .unwrap();
        for _ in 0..1000 {
            if old.check().is_err() {
                break;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(old.check().is_err());
        drop(old);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn namespace_retention_bounds_restarts_and_preserves_unknown_files() {
        let dir = directory();
        let base = dir.join("flight");
        for i in 0..7 {
            let j = Journal::open_rotating(&base, 80, 2).unwrap();
            j.record(serde_json::json!({"seq":i})).unwrap();
            wait_written(&j, 1);
            assert!(j.status()["namespace_bytes"].as_u64().unwrap() <= 640);
            drop(j);
        }
        let sessions = fs::read_dir(&dir)
            .unwrap()
            .filter_map(Result::ok)
            .filter(|e| e.file_type().unwrap().is_dir())
            .collect::<Vec<_>>();
        assert_eq!(sessions.len(), 4);
        let unknown = dir.join("flight.session-unmanaged");
        fs::create_dir(&unknown).unwrap();
        fs::write(unknown.join("precious"), "keep").unwrap();
        for _ in 0..5 {
            drop(Journal::open_rotating(&base, 80, 2).unwrap());
        }
        assert_eq!(
            fs::read_to_string(unknown.join("precious")).unwrap(),
            "keep"
        );
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn segment_creation_failure_faults_writer_without_following_symlink() {
        let dir = directory();
        let base = dir.join("flight");
        let j = Journal::open_rotating(&base, 40, 2).unwrap();
        j.record(serde_json::json!({"seq":1,"payload":"abcdefgh"}))
            .unwrap();
        wait_written(&j, 1);
        let session = fs::read_dir(&dir)
            .unwrap()
            .filter_map(Result::ok)
            .find(|e| e.file_type().unwrap().is_dir())
            .unwrap()
            .path();
        let external = dir.join("external");
        fs::write(&external, "keep").unwrap();
        symlink(&external, session.join("part-00000000000000000001.jsonl")).unwrap();
        j.record(serde_json::json!({"seq":2,"payload":"abcdefgh"}))
            .unwrap();
        for _ in 0..1000 {
            if j.check().is_err() {
                break;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        assert!(j.check().is_err());
        assert_eq!(j.status()["healthy"], false);
        assert!(j.record(serde_json::json!({})).is_err());
        assert_eq!(fs::read_to_string(external).unwrap(), "keep");
        drop(j);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn retention_preserves_unknown_files_inside_managed_sessions() {
        let dir = directory();
        let base = dir.join("flight");
        let j = Journal::open_rotating(&base, 80, 2).unwrap();
        j.record(serde_json::json!({"seq":1})).unwrap();
        wait_written(&j, 1);
        drop(j);
        let session = fs::read_dir(&dir)
            .unwrap()
            .filter_map(Result::ok)
            .find(|e| e.file_type().unwrap().is_dir())
            .unwrap()
            .path();
        fs::write(session.join("do-not-delete"), "keep").unwrap();
        for _ in 0..7 {
            drop(Journal::open_rotating(&base, 80, 2).unwrap());
        }
        assert_eq!(
            fs::read_to_string(session.join("do-not-delete")).unwrap(),
            "keep"
        );
        fs::write(session.join("do-not-delete"), "x".repeat(700)).unwrap();
        assert!(Journal::open_rotating(&base, 80, 2).is_err());
        assert_eq!(
            fs::metadata(session.join("do-not-delete")).unwrap().len(),
            700
        );
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn existing_owner_lock_hardlinks_are_rejected_without_modifying_target() {
        let dir = directory();
        let external = dir.join("external");
        fs::write(&external, "keep").unwrap();
        fs::set_permissions(&external, fs::Permissions::from_mode(0o600)).unwrap();
        fs::hard_link(&external, dir.join("flight.owner.lock")).unwrap();
        assert!(Journal::open_rotating(&dir.join("flight"), 80, 2).is_err());
        assert_eq!(fs::read_to_string(&external).unwrap(), "keep");
        fs::remove_dir_all(dir).unwrap();
    }
}

#[cfg(test)]
mod operational_tests {
    use super::*;
    fn directory() -> PathBuf {
        let path = std::env::temp_dir().join(format!(
            "operational-audit-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&path).unwrap();
        path
    }
    #[test]
    fn saturated_telemetry_does_not_block_control_and_critical_events_survive() {
        let dir = directory();
        let mut j =
            Journal::open_operational_rotating(&dir.join("flight"), 1024 * 1024, 2).unwrap();
        // Hold a deterministic full normal queue; the real priority writer stays live.
        let (tx, rx) = mpsc::sync_channel(256);
        let real_tx = j.tx.replace(tx).unwrap();
        for _ in 0..300 {
            j.record(json!({"event":"observation"})).unwrap();
        }
        assert!(j.check().is_ok());
        assert_eq!(j.status()["dropped"], 44);
        assert_eq!(j.status()["control_blocking"], false);
        j.record_critical(json!({"event":"runtime_fault","detail":{"reason":"real_sensor_fault"}}))
            .unwrap();
        j.tx = Some(real_tx);
        drop(rx);
        // A subsequent ordinary record must recover rather than latch failed.
        j.record(json!({"event":"recovered"})).unwrap();
        let session = j.metrics.lock().unwrap().files[0]
            .0
            .parent()
            .unwrap()
            .to_owned();
        drop(j);
        let rows: Vec<Value> = fs::read_to_string(session.join("part-00000000000000000000.jsonl"))
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        assert!(rows.iter().any(|r| r["event"] == "runtime_fault"));
        assert!(rows.iter().any(|r| r["event"] == "recovered"));
        assert!(rows
            .iter()
            .any(|r| r["event"] == "audit_records_dropped" && r["dropped"] == 44));
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn important_event_overflow_is_bounded_visible_and_never_blocks_control() {
        let dir = directory();
        let mut j =
            Journal::open_operational_rotating(&dir.join("flight"), 1024 * 1024, 2).unwrap();
        let (tx, rx) = mpsc::sync_channel(64);
        let real = j.critical_tx.replace(tx).unwrap();
        for i in 0..100 {
            j.record_critical(json!({"event":"fault","at_ns":i,"reason":"sensor_invalid"}))
                .unwrap();
        }
        assert!(j.check().is_ok());
        let status = j.status();
        assert_eq!(status["critical_dropped"], 36);
        assert_eq!(
            status["recent_critical_events"].as_array().unwrap().len(),
            16
        );
        assert_eq!(status["recent_critical_events"][15]["at_ns"], 99);
        assert_eq!(
            status["recent_critical_events"][15]["reason"],
            "sensor_invalid"
        );
        j.critical_tx = Some(real);
        drop(rx);
        drop(j);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn failed_writer_is_visible_but_operational_control_keeps_running() {
        let dir = directory();
        let j = Journal::open_operational_rotating(&dir.join("flight"), 1, 2).unwrap();
        j.record(json!({"force":"oversized"})).unwrap();
        for _ in 0..1000 {
            if j.status()["healthy"] == false {
                break;
            }
            thread::sleep(std::time::Duration::from_millis(1));
        }
        assert_eq!(j.status()["healthy"], false);
        assert!(j.check().is_ok());
        j.record(json!({"still":"inferring"})).unwrap();
        j.record_critical(json!({"event":"runtime_fault","at_ns":42}))
            .unwrap();
        assert_eq!(
            j.status()["recent_critical_events"][0]["event"],
            "runtime_fault"
        );
        assert_eq!(j.status()["critical_dropped"], 1);
        drop(j);
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn retained_logging_keeps_every_record_across_segments_and_restarts() {
        let directory = directory();
        let base = directory.join("flight");
        for session in 0..6 {
            let log = Journal::open_operational_retained(&base, 4096).unwrap();
            assert_eq!(log.status()["retention"], "preserve_all");
            for sequence in 0..1000 {
                let value = json!({"session":session,"sequence":sequence,"kind":"evidence"});
                if sequence % 2 == 0 { log.record(value).unwrap(); }
                else { log.record_critical(value).unwrap(); }
            }
            super::rotating_tests::wait_written(&log, 1000);
            assert_eq!(log.status()["dropped"], 0);
            assert_eq!(log.status()["critical_dropped"], 0);
        }
        let mut records = Vec::new();
        let archives = retained_archives(&directory, "flight").unwrap();
        assert_eq!(archives.len(), 6);
        for archive in archives {
            assert!(!archive.prunable);
            for file in archive.files {
                if file.file_name().unwrap() == "manifest.json" { continue; }
                for line in fs::read_to_string(file).unwrap().lines() {
                    let row: Value = serde_json::from_str(line).unwrap();
                    records.push((row["session"].as_u64().unwrap(), row["sequence"].as_u64().unwrap()));
                }
            }
        }
        records.sort_unstable();
        assert_eq!(records, (0..6).flat_map(|session| (0..1000).map(move |sequence| (session, sequence))).collect::<Vec<_>>());
        fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn retained_capacity_failure_preserves_existing_data_and_is_visible() {
        let directory = directory();
        let log = Journal::open_operational_retained(&directory.join("flight"), 4096).unwrap();
        log.record(json!({"event":"fault_evidence"})).unwrap();
        super::rotating_tests::wait_written(&log, 1);
        log.metrics.lock().unwrap().archived_bytes = 4 * 1024 * 1024 * 1024;
        log.record(json!({"event":"over_capacity"})).unwrap();
        for _ in 0..1000 {
            if log.status()["healthy"] == false { break; }
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(log.status()["healthy"], false);
        assert_eq!(log.status()["failure_reason"], "audit_retained_namespace_capacity_exhausted");
        assert!(log.check().is_ok());
        let part = log.metrics.lock().unwrap().files[0].0.clone();
        drop(log);
        assert!(fs::read_to_string(part).unwrap().contains("fault_evidence"));
        fs::remove_dir_all(directory).unwrap();
    }

}

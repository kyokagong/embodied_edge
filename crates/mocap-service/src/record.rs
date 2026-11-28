//! Bounded streaming recording, on a separate worker. Raw payloads stay local.
use crate::{parse::strict_json, wire::RawPacket};
use edge_core::mocap::MocapFrame;
use serde::{Deserialize, Serialize};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::{
    fs::{self, DirBuilder, File, OpenOptions},
    io::{BufRead, BufReader, Read, Write},
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, SyncSender},
        Arc,
    },
    thread::JoinHandle,
};
pub const RECORD_SCHEMA: &str = "embodied.mocap.record/v1";
pub const MAX_LINE: usize = 65_536;
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Record {
    pub schema: String,
    pub receive_monotonic_ns: String,
    pub event: Option<String>,
    pub raw: Option<RawPacket>,
    pub frame: Option<MocapFrame>,
    pub accepted: bool,
    pub reason: Option<String>,
    /// Exact callback loss count; absent in recordings made before event metadata.
    #[serde(default)]
    pub overflow: Option<String>,
}
impl Record {
    pub fn event(event: &str, now: u64) -> Self {
        Self {
            schema: RECORD_SCHEMA.into(),
            receive_monotonic_ns: now.to_string(),
            event: Some(event.into()),
            raw: None,
            frame: None,
            accepted: false,
            reason: None,
            overflow: None,
        }
    }
    pub fn source_event(event: &str, overflow: u64, now: u64) -> Self {
        let mut record = Self::event(event, now);
        record.overflow = Some(overflow.to_string());
        record
    }
    pub fn packet(raw: RawPacket, frame: Result<MocapFrame, String>, now: u64) -> Self {
        let accepted = frame.is_ok();
        let (reason, frame) = match frame {
            Ok(f) => (None, Some(f)),
            Err(e) => (Some(e), None),
        };
        Self {
            schema: RECORD_SCHEMA.into(),
            receive_monotonic_ns: now.to_string(),
            event: None,
            raw: Some(raw),
            frame,
            accepted,
            reason,
            overflow: None,
        }
    }
}
#[derive(Debug, Serialize)]
pub struct Inspection {
    pub schema: String,
    pub records: u64,
    pub packets: u64,
    pub accepted: u64,
    pub rejected: u64,
    pub bytes: u64,
    pub incomplete_tail: bool,
    pub summary_complete: bool,
}
pub struct Recorder {
    tx: Option<SyncSender<Record>>,
    worker: Option<JoinHandle<Result<(), String>>>,
    failed: Arc<AtomicBool>,
}
fn create_file(path: &Path) -> Result<File, String> {
    OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(path)
        .map_err(|e| e.to_string())
}
fn write_meta(path: &Path, v: &serde_json::Value) -> Result<(), String> {
    let mut f = create_file(path)?;
    f.write_all(v.to_string().as_bytes())
        .map_err(|e| e.to_string())?;
    f.sync_all().map_err(|e| e.to_string())
}
impl Recorder {
    pub fn create(path: &Path, budget: u64, shard: u64) -> Result<Self, String> {
        if budget == 0 || budget > 1_073_741_824 || shard == 0 || shard > 67_108_864 {
            return Err("invalid_recording_budget".into());
        }
        DirBuilder::new()
            .mode(0o700)
            .create(path)
            .map_err(|e| e.to_string())?;
        write_meta(
            &path.join("manifest.json"),
            &json!({"schema":RECORD_SCHEMA,"raw_schema":"xrobotoolkit-unity/cdc53166-legacy","budget_bytes":budget,"shard_bytes":shard,"source_kind":"per_record","complete":false}),
        )?;
        let (tx, rx) = mpsc::sync_channel::<Record>(256);
        let failed = Arc::new(AtomicBool::new(false));
        let f = failed.clone();
        let path = path.to_path_buf();
        let worker = std::thread::spawn(move || {
            let mut index = 0;
            let mut total = 0u64;
            let mut count = 0u64;
            let mut shard_bytes = 0;
            let mut sums = Vec::new();
            let mut hash = Sha256::new();
            let mut name = format!("raw-{index:03}.jsonl");
            let mut file = create_file(&path.join(&name))?;
            let mut failure = None;
            for record in rx {
                if failure.is_some() {
                    continue;
                }
                let mut line = serde_json::to_vec(&record).map_err(|e| e.to_string())?;
                line.push(b'\n');
                if line.len() > MAX_LINE || total + line.len() as u64 > budget {
                    f.store(true, Ordering::Release);
                    failure = Some("recording_budget_or_message_limit");
                    continue;
                }
                if shard_bytes > 0 && shard_bytes + line.len() as u64 > shard {
                    file.sync_all().map_err(|e| e.to_string())?;
                    sums.push(format!("{:x}  {name}\n", hash.finalize_reset()));
                    index += 1;
                    name = format!("raw-{index:03}.jsonl");
                    file = create_file(&path.join(&name))?;
                    shard_bytes = 0;
                }
                if file.write_all(&line).is_err() {
                    f.store(true, Ordering::Release);
                    failure = Some("recording_write_failed");
                    continue;
                }
                hash.update(&line);
                total += line.len() as u64;
                shard_bytes += line.len() as u64;
                count += 1;
            }
            file.sync_all().map_err(|e| e.to_string())?;
            sums.push(format!("{:x}  {name}\n", hash.finalize()));
            let complete = failure.is_none() && !f.load(Ordering::Acquire);
            write_meta(
                &path.join("summary.json"),
                &json!({"schema":RECORD_SCHEMA,"complete":complete,"records":count.to_string(),"bytes":total.to_string(),"reason":failure}),
            )?;
            let mut sum_file = create_file(&path.join("SHA256SUMS"))?;
            for line in sums {
                sum_file
                    .write_all(line.as_bytes())
                    .map_err(|e| e.to_string())?
            }
            sum_file.sync_all().map_err(|e| e.to_string())?;
            Ok(())
        });
        Ok(Self {
            tx: Some(tx),
            worker: Some(worker),
            failed,
        })
    }
    pub fn push(&mut self, r: Record) -> Result<(), String> {
        if self.failed.load(Ordering::Acquire) {
            return Err("recording_incomplete".into());
        }
        if self
            .tx
            .as_ref()
            .ok_or("recording_closed")?
            .try_send(r)
            .is_err()
        {
            self.failed.store(true, Ordering::Release);
            return Err("recording_queue_overflow_or_closed".into());
        }
        Ok(())
    }
    pub fn failed(&self) -> bool {
        self.failed.load(Ordering::Acquire) || self.worker.as_ref().is_some_and(|w| w.is_finished())
    }
    pub fn finish(mut self) -> Result<(), String> {
        self.tx.take();
        if let Some(w) = self.worker.take() {
            w.join().map_err(|_| "recording_worker_panicked")??
        }
        Ok(())
    }
}
impl Drop for Recorder {
    fn drop(&mut self) {
        self.tx.take();
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}
pub fn log_files(path: &Path) -> Result<Vec<PathBuf>, String> {
    let mut paths = Vec::new();
    for item in fs::read_dir(path).map_err(|e| e.to_string())? {
        let item = item.map_err(|e| e.to_string())?;
        let name = item.file_name();
        let s = name.to_string_lossy();
        if s.starts_with("raw-") && s.ends_with(".jsonl") {
            if !item.file_type().map_err(|e| e.to_string())?.is_file() {
                return Err("recording_not_regular_file".into());
            }
            paths.push(item.path());
            if paths.len() > 4096 {
                return Err("too_many_shards".into());
            }
        }
    }
    paths.sort();
    Ok(paths)
}
pub fn visit(
    path: &Path,
    max_bytes: u64,
    mut apply: impl FnMut(Record) -> Result<(), String>,
) -> Result<Inspection, String> {
    if max_bytes == 0 || max_bytes > 1_073_741_824 {
        return Err("invalid_inspection_budget".into());
    }
    let mut result = Inspection {
        schema: RECORD_SCHEMA.into(),
        records: 0,
        packets: 0,
        accepted: 0,
        rejected: 0,
        bytes: 0,
        incomplete_tail: false,
        summary_complete: false,
    };
    for file in log_files(path)? {
        let f = File::open(file).map_err(|e| e.to_string())?;
        if result.bytes + f.metadata().map_err(|e| e.to_string())?.len() > max_bytes {
            return Err("recording_too_large".into());
        }
        let mut reader = BufReader::new(f);
        loop {
            let mut line = Vec::new();
            let n = reader
                .by_ref()
                .take((MAX_LINE + 1) as u64)
                .read_until(b'\n', &mut line)
                .map_err(|e| e.to_string())?;
            if n == 0 {
                break;
            }
            result.bytes += n as u64;
            if n > MAX_LINE {
                return Err("record_line_too_long".into());
            }
            if !line.ends_with(b"\n") {
                result.incomplete_tail = true;
                break;
            }
            let text = std::str::from_utf8(&line).map_err(|_| "record_not_utf8")?;
            let value = strict_json(text, MAX_LINE)?;
            let r: Record = serde_json::from_value(value).map_err(|_| "invalid_record")?;
            if r.schema != RECORD_SCHEMA {
                return Err("unknown_record_schema".into());
            }
            crate::parse::decimal(&r.receive_monotonic_ns)?;
            if let Some(overflow) = &r.overflow {
                crate::parse::decimal(overflow)?;
            }
            if r.accepted {
                let raw = r.raw.as_ref().ok_or("accepted_record_missing_packet")?;
                let frame = r.frame.as_ref().ok_or("accepted_record_missing_frame")?;
                let expected = crate::parse::parse_packet(
                    raw,
                    &crate::parse::ParseIdentity {
                        source_kind: frame.source_kind,
                        source_id: frame.source_id.clone(),
                        stream_id: frame.stream_id.clone(),
                    },
                )?;
                if expected != *frame {
                    return Err("record_frame_does_not_match_raw_packet".into());
                }
            }
            result.records += 1;
            if result.records > 1_000_000 {
                return Err("record_count_limit".into());
            }
            if r.raw.is_some() {
                result.packets += 1;
                if r.accepted {
                    result.accepted += 1
                } else {
                    result.rejected += 1
                }
            }
            apply(r)?;
        }
    }
    if let Ok(f) = File::open(path.join("summary.json")) {
        let mut s = String::new();
        f.take(4097)
            .read_to_string(&mut s)
            .map_err(|e| e.to_string())?;
        if s.len() <= 4096 {
            if let Ok(v) = strict_json(&s, 4096) {
                result.summary_complete = v["complete"] == true
            }
        }
    }
    Ok(result)
}
pub fn inspect(path: &Path, max_bytes: u64) -> Result<Inspection, String> {
    visit(path, max_bytes, |_| Ok(()))
}

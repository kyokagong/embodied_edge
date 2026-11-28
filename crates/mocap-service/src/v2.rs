//! Receiver-bound v2 state and bounded local recording. Offline provenance is never promoted.
use crate::{
    parse::strict_json,
    verified::{Calibration, Frame, SourceBinding, VerifiedFivePoints, Verifier},
};
use edge_core::{
    mocap::SourceKind,
    mocap_v2::{
        supported_profile, Deadman, JointCalibration, Point, FIVE_SLOTS, FRAME_SCHEMA, PROFILE,
    },
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    fs::{File, OpenOptions},
    io::{BufRead, BufReader, Read, Seek, SeekFrom, Write},
    os::unix::fs::{DirBuilderExt, OpenOptionsExt},
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, SyncSender},
        Arc,
    },
    thread::JoinHandle,
};

pub const CONFIG_SCHEMA: &str = "embodied.mocap.receiver-config/v2";
pub const RECORD_SCHEMA: &str = "embodied.mocap.record/v2";
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub schema: String,
    pub source_id: String,
    pub device_id: String,
    pub producer: String,
    pub profile: String,
    /// synthetic_fixture is accepted only for offline routes; native requires verified.
    pub calibration_status: String,
    pub calibration: Calibration,
    pub max_age_ns: u64,
    pub max_skew_ns: u64,
    pub native_enabled: bool,
    /// Separate native credential; offline receiver token never authorizes this route.
    pub native_token_sha256: Option<String>,
    pub producer_verified: bool,
    pub clock_verified: bool,
    pub source_clock_id: String,
    pub clock_offset_min_ns: i64,
    pub clock_offset_max_ns: i64,
    /// Receiver clock starts when server binds. Expiry is not renewed by packets or reconnects.
    pub clock_valid_until_receiver_ns: u64,
}
/// Hash is SHA256 of compact serde JSON Calibration with hash set to empty string.
pub fn calibration_hash(c: &Calibration) -> String {
    let mut c = c.clone();
    c.hash.clear();
    format!(
        "{:x}",
        Sha256::digest(serde_json::to_vec(&c).expect("serializable calibration"))
    )
}
impl Config {
    pub fn load(path: &Path) -> Result<Self, String> {
        let mut text = String::new();
        let f = File::open(path).map_err(|e| e.to_string())?;
        if !f.metadata().map_err(|e| e.to_string())?.is_file() {
            return Err("config_not_regular_file".into());
        }
        f.take(65_537)
            .read_to_string(&mut text)
            .map_err(|e| e.to_string())?;
        let config: Self = serde_json::from_value(strict_json(&text, 65_536)?)
            .map_err(|e| format!("invalid_v2_config:{e}"))?;
        config.validate()?;
        Ok(config)
    }
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != CONFIG_SCHEMA
            || !supported_profile(&self.profile)
            || self.profile == edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME
            || !["verified", "synthetic_fixture"].contains(&self.calibration_status.as_str())
            || self.calibration.hash != calibration_hash(&self.calibration)
            || self.max_age_ns > 1_000_000_000
            || self.clock_valid_until_receiver_ns == 0
            || self.source_id.len() > 128
            || self.device_id.len() > 128
            || self.producer.len() > 128
        {
            return Err("invalid_config_or_unverified_calibration".into());
        }
        if self.native_enabled
            && (self.calibration_status != "verified"
                || !self.producer_verified
                || !self.clock_verified
                || !self
                    .native_token_sha256
                    .as_ref()
                    .is_some_and(|h| h.len() == 64 && h.bytes().all(|b| b.is_ascii_hexdigit())))
        {
            return Err("native_requires_locally_verified_profile_calibration_and_clock".into());
        }
        Verifier::new_with_profile(
            self.binding("config-check", SourceKind::Synthetic),
            self.calibration.clone(),
            self.max_age_ns,
            self.max_skew_ns,
            &self.profile,
        )?;
        if self.native_enabled {
            Verifier::new_with_profile(
                self.binding("native-config-check", SourceKind::Native),
                self.calibration.clone(),
                self.max_age_ns,
                self.max_skew_ns,
                &self.profile,
            )?;
        }
        Ok(())
    }
    fn binding(&self, stream: &str, kind: SourceKind) -> SourceBinding {
        let native = kind == SourceKind::Native;
        SourceBinding {
            source_kind: kind,
            producer: self.producer.clone(),
            producer_verified: !native || self.producer_verified,
            source_id: self.source_id.clone(),
            device_id: self.device_id.clone(),
            stream_id: stream.into(),
            source_clock_id: if native {
                self.source_clock_id.clone()
            } else {
                "offline-receiver-clock".into()
            },
            clock_offset_min_ns: if native { self.clock_offset_min_ns } else { 0 },
            clock_offset_max_ns: if native { self.clock_offset_max_ns } else { 0 },
            clock_verified: !native || self.clock_verified,
            clock_valid_until_ns: self.clock_valid_until_receiver_ns,
        }
    }
}
pub struct Receiver {
    pub config: Config,
    verifier: Option<Verifier>,
    latest: Option<VerifiedFivePoints>,
    last_native_deadman_release: Option<(u64, u64)>,
    kind: Option<SourceKind>,
    stream: Option<String>,
    invalidated: bool,
    pub reason: String,
    pub accepted: u64,
    pub rejected: u64,
    pub recording_failed: bool,
    lifecycle_store: Option<File>,
    used_streams: std::collections::BTreeSet<String>,
}
impl Receiver {
    pub fn new(config: Config) -> Result<Self, String> {
        config.validate()?;
        Ok(Self {
            config,
            verifier: None,
            latest: None,
            last_native_deadman_release: None,
            kind: None,
            stream: None,
            invalidated: false,
            reason: "awaiting_source".into(),
            accepted: 0,
            rejected: 0,
            recording_failed: false,
            lifecycle_store: None,
            used_streams: std::collections::BTreeSet::new(),
        })
    }
    /// CLI attaches a private durable epoch latch before listening. A new epoch is explicit re-arm.
    pub fn attach_lifecycle(&mut self, path: &Path) -> Result<(), String> {
        use std::os::unix::fs::PermissionsExt;
        let existed = match std::fs::symlink_metadata(path) {
            Ok(meta) => {
                if !meta.is_file() || meta.permissions().mode() & 0o077 != 0 {
                    return Err("lifecycle_store_requires_private_regular_file".into());
                }
                true
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => false,
            Err(e) => return Err(e.to_string()),
        };
        let mut store = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .open(path)
            .map_err(|e| e.to_string())?;
        store.try_lock().map_err(|_| "lifecycle_store_in_use")?;
        if existed {
            let mut text = String::new();
            Read::by_ref(&mut store)
                .take(4097)
                .read_to_string(&mut text)
                .map_err(|e| e.to_string())?;
            let stored = strict_json(&text, 4096)?;
            let epoch =
                crate::parse::decimal(stored["epoch"].as_str().ok_or("invalid_lifecycle_epoch")?)?;
            if stored["schema"] != "embodied.mocap.lifecycle/v2"
                || stored["source_id"] != self.config.source_id
                || stored["device_id"] != self.config.device_id
            {
                return Err("lifecycle_identity_mismatch".into());
            }
            if self.config.calibration.epoch < epoch
                || (self.config.calibration.epoch == epoch
                    && (stored["invalidated"] != false
                        || stored["calibration_hash"] != self.config.calibration.hash))
            {
                return Err("calibration_invalidated_new_epoch_required".into());
            }
        }
        self.lifecycle_store = Some(store);
        self.save_lifecycle()
    }
    fn save_lifecycle(&mut self) -> Result<(), String> {
        if let Some(store) = &mut self.lifecycle_store {
            let value = json!({"schema":"embodied.mocap.lifecycle/v2","source_id":self.config.source_id,"device_id":self.config.device_id,"calibration_hash":self.config.calibration.hash,"epoch":self.config.calibration.epoch.to_string(),"invalidated":self.invalidated});
            store.seek(SeekFrom::Start(0)).map_err(|e| e.to_string())?;
            store.set_len(0).map_err(|e| e.to_string())?;
            store
                .write_all(value.to_string().as_bytes())
                .map_err(|e| e.to_string())?;
            store.sync_all().map_err(|e| e.to_string())?;
        }
        Ok(())
    }
    pub fn connect(&mut self, stream: &str, kind: SourceKind, now: u64) -> Result<(), String> {
        if self.invalidated {
            return Err("calibration_invalidated_restart_with_new_epoch_required".into());
        }
        if self.verifier.is_some() {
            return Err("source_already_connected".into());
        }
        if stream.is_empty() || stream.len() > 128 {
            return Err("invalid_stream".into());
        }
        if self.used_streams.contains(stream) || self.used_streams.len() >= 4096 {
            return Err("source_stream_reused_or_session_limit".into());
        }
        if kind == SourceKind::Native && !self.config.native_enabled {
            return Err("native_disabled".into());
        }
        if now >= self.config.clock_valid_until_receiver_ns {
            return Err("clock_mapping_expired".into());
        }
        self.verifier = Some(Verifier::new_with_profile(
            self.config.binding(stream, kind),
            self.config.calibration.clone(),
            self.config.max_age_ns,
            self.config.max_skew_ns,
            &self.config.profile,
        )?);
        self.used_streams.insert(stream.into());
        self.latest = None;
        self.last_native_deadman_release = None;
        self.kind = Some(kind);
        self.stream = Some(stream.into());
        self.reason = "awaiting_valid_frame".into();
        Ok(())
    }
    pub fn packet(&mut self, text: &str, now: u64) -> Result<Value, String> {
        let result = strict_json(text, crate::verified::MAX_SDK_JSON_BYTES)
            .and_then(|v| {
                serde_json::from_value::<Frame>(v).map_err(|e| format!("invalid_mocap_v2:{e}"))
            })
            .and_then(|frame| {
                self.verifier
                    .as_mut()
                    .ok_or_else(|| "source_not_connected".to_string())?
                    .verify(&frame, now)
            });
        match result {
            Ok(v) => {
                self.accepted += 1;
                self.reason = "valid".into();
                let out = verified_json(&v);
                if v.native_deadman_released {
                    self.last_native_deadman_release =
                        Some((v.packet_sequence, v.valid_until_receiver_ns));
                }
                self.latest = Some(v);
                Ok(out)
            }
            Err(e) => {
                self.rejected += 1;
                self.latest = None;
                self.reason = e.clone();
                if e.contains("rearm_required") || e.contains("clock_regressed") {
                    self.invalidated = true;
                    if let Err(store_error) = self.save_lifecycle() {
                        self.reason = format!("lifecycle_persistence_failed:{store_error}");
                        return Err(self.reason.clone());
                    }
                }
                Err(e)
            }
        }
    }
    pub(crate) fn latest_invalid(&mut self, reason: &str) {
        self.latest = None;
        self.reason = reason.into();
        self.rejected += 1;
    }
    pub fn disconnect(&mut self) {
        self.verifier = None;
        self.latest = None;
        self.last_native_deadman_release = None;
        if !self.invalidated {
            self.reason = "transport_disconnected".into();
        }
    }
    pub fn state(&self, now: u64) -> Value {
        let valid =
            self.latest.as_ref().is_some_and(|v| {
                now >= v.verified_at_receiver_ns && now < v.valid_until_receiver_ns
            }) && self.verifier.is_some()
                && !self.invalidated;
        let last_release = self.last_native_deadman_release.filter(|(_, expiry)| valid && now < *expiry)
            .map(|(sequence, expiry)| json!({"packet_sequence": sequence.to_string(), "valid_until_receiver_ns": expiry.to_string()}));
        json!({"schema":"embodied.mocap.state/v2", "source_id":self.config.source_id,"device_id":self.config.device_id,
            "producer":self.config.producer,"profile":self.config.profile,"input_profile":self.config.profile,"source_kind":self.kind,"stream_id":self.stream,
            "receiver_monotonic_ns":now.to_string(),"input_valid":valid,"data_ready":valid,
            "native_deadman_authorized":valid && self.latest.as_ref().is_some_and(|v| v.native_deadman_authorized),
            "last_native_deadman_release":last_release,
            "calibration_id":self.config.calibration.id,"calibration_hash":self.config.calibration.hash,"calibration_epoch":self.config.calibration.epoch.to_string(),
            "calibration_status":self.config.calibration_status,"calibration_invalidated":self.invalidated,"lifecycle_persisted":self.lifecycle_store.is_some(),
            "clock_valid_until_receiver_ns":self.config.clock_valid_until_receiver_ns.to_string(),"clock_mapping_source":if self.kind==Some(SourceKind::Native) {"trusted_local_config"}else{"offline_receiver_domain"},
            "reason":if !valid && self.latest.is_some() {"input_expired"} else {&self.reason},
            "accepted":self.accepted.to_string(),"rejected":self.rejected.to_string(),"recording_incomplete":self.recording_failed,
            "latest":self.latest.as_ref().map(verified_json),"motor_permission":false})
    }
}
pub fn verified_json(v: &VerifiedFivePoints) -> Value {
    json!({"source_id":v.source_id,"device_id":v.device_id,"stream_id":v.stream_id,"source_kind":v.source_kind,
        "packet_sequence":v.packet_sequence.to_string(),"calibration_id":v.calibration_id,"calibration_hash":v.calibration_hash,"calibration_epoch":v.calibration_epoch.to_string(),
        "verified_at_receiver_ns":v.verified_at_receiver_ns.to_string(),"valid_until_receiver_ns":v.valid_until_receiver_ns.to_string(),
        "sample_age_upper_ns":v.sample_age_upper_ns.to_string(),"slots":v.slots,"positions_m":v.positions_m,"quaternions_wxyz":v.quaternions_wxyz,
        "native_deadman_authorized":v.native_deadman_authorized,"native_deadman_released":v.native_deadman_released,
        "input_profile":v.input_profile,"point_origins":v.point_origins})
}
pub fn fixture_config() -> Config {
    let mut c = Calibration {
        id: "synthetic-identity-NOT-HUMAN-CALIBRATED".into(),
        hash: String::new(),
        epoch: 1,
        world_basis: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        world_translation_m: [0.; 3],
        scale: 1.,
        joints: std::array::from_fn(|i| JointCalibration {
            source_slot: FIVE_SLOTS[i],
            local_offset_m: [0.; 3],
            joint_rotation_wxyz: [1., 0., 0., 0.],
        }),
    };
    c.hash = calibration_hash(&c);
    Config {
        schema: CONFIG_SCHEMA.into(),
        source_id: "pico-synthetic".into(),
        device_id: "NO-DEVICE-SYNTHETIC".into(),
        producer: "embodied-synthetic-fixture/v2".into(),
        profile: PROFILE.into(),
        calibration_status: "synthetic_fixture".into(),
        calibration: c,
        max_age_ns: 100_000_000,
        max_skew_ns: 20_000_000,
        native_enabled: false,
        native_token_sha256: None,
        producer_verified: false,
        clock_verified: false,
        source_clock_id: "unverified".into(),
        clock_offset_min_ns: 0,
        clock_offset_max_ns: 0,
        clock_valid_until_receiver_ns: 86_400_000_000_000,
    }
}
pub fn fixture_frame(c: &Config, stream: &str, sequence: u64, sample_ns: u64) -> Frame {
    Frame {
        schema: FRAME_SCHEMA.into(),
        profile: c.profile.clone(),
        producer: c.producer.clone(),
        source_id: c.source_id.clone(),
        device_id: c.device_id.clone(),
        stream_id: stream.into(),
        packet_sequence: sequence,
        calibration_id: c.calibration.id.clone(),
        calibration_hash: c.calibration.hash.clone(),
        calibration_epoch: c.calibration.epoch,
        recentered: false,
        points: c
            .calibration
            .joints
            .iter()
            .map(|j| Point {
                source_slot: j.source_slot,
                sample_sequence: sequence,
                sample_source_ns: sample_ns,
                valid: true,
                tracked: true,
                position_m: [0., 0., 1.],
                quaternion_xyzw: [0., 0., 0., 1.],
            })
            .collect(),
        deadman: Deadman {
            sample_sequence: sequence,
            sample_source_ns: sample_ns,
            focused: true,
            pressed: true,
        },
    }
}

/// JSONL worker with bounded queue and 1 GiB total budget. Never blocks the receiver on disk.
pub struct Recorder {
    tx: Option<SyncSender<Value>>,
    worker: Option<JoinHandle<Result<(), String>>>,
    failed: Arc<AtomicBool>,
}
impl Recorder {
    pub fn create(path: &Path, config: &Config) -> Result<Self, String> {
        std::fs::DirBuilder::new()
            .mode(0o700)
            .create(path)
            .map_err(|e| e.to_string())?;
        fn create(p: &Path) -> Result<File, String> {
            OpenOptions::new()
                .create_new(true)
                .write(true)
                .mode(0o600)
                .open(p)
                .map_err(|e| e.to_string())
        }
        let mut manifest = create(&path.join("manifest.json"))?;
        manifest.write_all(json!({"schema":RECORD_SCHEMA,"receiver_config":config,"source_kind":"receiver_bound_per_record","native_permission_reusable":false}).to_string().as_bytes()).map_err(|e|e.to_string())?;
        let mut file = create(&path.join("frames.jsonl"))?;
        let mut summary = create(&path.join("summary.json"))?;
        let (tx, rx) = mpsc::sync_channel::<Value>(256);
        let failed = Arc::new(AtomicBool::new(false));
        let flag = failed.clone();
        let worker = std::thread::spawn(move || {
            let mut bytes = 0u64;
            let mut count = 0u64;
            let mut hash = Sha256::new();
            for record in rx {
                if flag.load(Ordering::Acquire) {
                    continue;
                }
                let mut line = serde_json::to_vec(&record).map_err(|e| e.to_string())?;
                line.push(b'\n');
                if line.len() > 65_536 || bytes + line.len() as u64 > 1_073_741_824 {
                    flag.store(true, Ordering::Release);
                    continue;
                }
                if file.write_all(&line).is_err() {
                    flag.store(true, Ordering::Release);
                    continue;
                }
                hash.update(&line);
                bytes += line.len() as u64;
                count += 1;
            }
            file.sync_all().map_err(|e| e.to_string())?;
            summary.write_all(json!({"schema":RECORD_SCHEMA,"complete":!flag.load(Ordering::Acquire),"records":count.to_string(),"bytes":bytes.to_string(),"frames_sha256":format!("{:x}",hash.finalize())}).to_string().as_bytes()).map_err(|e|e.to_string())?;
            summary.sync_all().map_err(|e| e.to_string())?;
            Ok(())
        });
        Ok(Self {
            tx: Some(tx),
            worker: Some(worker),
            failed,
        })
    }
    pub fn push(&self, record: Value) -> Result<(), String> {
        if self.failed()
            || self
                .tx
                .as_ref()
                .ok_or("recording_closed")?
                .try_send(record)
                .is_err()
        {
            self.failed.store(true, Ordering::Release);
            return Err("recording_incomplete".into());
        }
        Ok(())
    }
    pub fn failed(&self) -> bool {
        self.failed.load(Ordering::Acquire) || self.worker.as_ref().is_some_and(|w| w.is_finished())
    }
    pub fn finish(mut self) -> Result<(), String> {
        self.tx.take();
        self.worker
            .take()
            .ok_or("recording_closed")?
            .join()
            .map_err(|_| "recording_panicked")??;
        if self.failed.load(Ordering::Acquire) {
            return Err("recording_incomplete".into());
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
/// Replays raw producer frames only; serialized acceptance/native fields are never trusted.
pub fn visit_records(
    path: &Path,
    mut apply: impl FnMut(Value) -> Result<(), String>,
) -> Result<u64, String> {
    let mut summary_text = String::new();
    File::open(path.join("summary.json"))
        .map_err(|e| e.to_string())?
        .take(4097)
        .read_to_string(&mut summary_text)
        .map_err(|e| e.to_string())?;
    let summary = strict_json(&summary_text, 4096)?;
    if summary["schema"] != RECORD_SCHEMA || summary["complete"] != true {
        return Err("recording_incomplete_or_unknown_schema".into());
    }
    let mut file = File::open(path.join("frames.jsonl")).map_err(|e| e.to_string())?;
    if !file.metadata().map_err(|e| e.to_string())?.is_file() {
        return Err("recording_not_regular_file".into());
    }
    let mut hash = Sha256::new();
    let mut chunk = [0u8; 8192];
    let mut bytes = 0u64;
    loop {
        let n = file.read(&mut chunk).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        bytes += n as u64;
        if bytes > 1_073_741_824 {
            return Err("recording_too_large".into());
        }
        hash.update(&chunk[..n]);
    }
    if summary["frames_sha256"] != format!("{:x}", hash.finalize())
        || summary["bytes"] != bytes.to_string()
    {
        return Err("recording_digest_or_length_mismatch".into());
    }
    let mut reader =
        BufReader::new(File::open(path.join("frames.jsonl")).map_err(|e| e.to_string())?);
    let mut count = 0;
    let mut total = 0u64;
    loop {
        let mut line = Vec::new();
        let n = reader
            .by_ref()
            .take(65_537)
            .read_until(b'\n', &mut line)
            .map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        total += n as u64;
        if n > 65_536 || !line.ends_with(b"\n") || total > 1_073_741_824 || count >= 1_000_000 {
            return Err("recording_bound_or_incomplete_tail".into());
        }
        let v = strict_json(
            std::str::from_utf8(&line).map_err(|_| "record_not_utf8")?,
            65_536,
        )?;
        if v["schema"] != RECORD_SCHEMA {
            return Err("unknown_record_schema".into());
        }
        apply(v)?;
        count += 1;
    }
    Ok(count)
}

//! Actual SDK geometry and the optional PC-receive-time H1 input on one subscription.
use crate::{
    five_point_recording::{Capture, Export, SLOTS},
    record::{Record, Recorder},
};
use crate::{
    parse::{parse_packet_with_focus, ParseIdentity},
    receive_time::{
        build_adjusted_calibration, build_stand_calibration, CalibrationAdjustOptions,
        CalibrationStandOptions, ReceiveTimeCalibration, ReceiveTimeInput,
    },
    wire::RawPacket,
};
use edge_core::mocap::{MocapFrame, SourceKind};
use serde_json::{json, Value};
use std::path::PathBuf;
use std::{
    io::{Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

pub const PREVIEW_SCHEMA: &str = "embodied.mocap.preview/v1";
pub const PREVIEW_PROFILE: &str = "pico-four-point-sdk-pelvis/v2";
#[derive(Default)]
pub struct ReconnectState {
    last_received: Option<u64>,
    lost_at: Option<u64>,
}
impl ReconnectState {
    pub fn received(&mut self, now: u64) {
        self.last_received = Some(now);
        self.lost_at = None;
    }
    pub fn source_lost(&mut self, now: u64) {
        self.lost_at.get_or_insert(now);
    }
    pub fn reconnect_reason(&self, now: u64) -> Option<&'static str> {
        if self.last_received.is_some()
            && self.lost_at.is_some_and(|at| now.saturating_sub(at) >= 2_000_000_000)
        {
            return Some("preview_device_reconnect_required");
        }
        if now.saturating_sub(self.last_received.unwrap_or(0)) >= 10_000_000_000 {
            return Some("preview_sdk_resubscribe_required");
        }
        None
    }
}

pub struct PreviewState {
    stream: String,
    service_connected: bool,
    reconnect_requested: bool,
    latest: Option<(MocapFrame, u64)>,
    reason: String,
    h1_receive_time: Option<ReceiveTimeInput>,
    calibration_path: Option<PathBuf>,
    last_calibration_note: Option<String>,
    observed: u64,
    rejected: u64,
    record_root: Option<PathBuf>,
    recorder: Option<Recorder>,
    record_directory: Option<PathBuf>,
    record_owner: Option<String>,
    record_error: Option<String>,
    record_until: u64,
    record_serial: u64,
    five_point_capture: Option<Capture>,
    five_point_stop_at: Option<u64>,
    five_point_export: Option<Export>,
    five_point_error: Option<String>,
    last_now: u64,
}
impl PreviewState {
    pub fn new(stream: String) -> Self {
        Self {
            stream,
            service_connected: false,
            reconnect_requested: false,
            latest: None,
            reason: "awaiting_sdk".into(),
            h1_receive_time: None,
            calibration_path: None,
            last_calibration_note: None,
            observed: 0,
            rejected: 0,
            record_root: None,
            recorder: None,
            record_directory: None,
            record_owner: None,
            record_error: None,
            record_until: 0,
            record_serial: 0,
            five_point_capture: None,
            five_point_stop_at: None,
            five_point_export: None,
            five_point_error: None,
            last_now: 0,
        }
    }
    pub fn reconnect_requested(&self) -> bool { self.reconnect_requested }
    pub fn request_reconnect(&mut self) {
        self.reconnect_requested = true;
        self.source_lost("manual_reconnect_requested");
    }
    pub fn enable_h1_receive_time(&mut self, calibration: Option<ReceiveTimeCalibration>) -> Result<(), String> {
        self.h1_receive_time = Some(ReceiveTimeInput::new(self.stream.clone(), calibration)?);
        Ok(())
    }

    pub fn set_calibration_path(&mut self, path: PathBuf) {
        self.calibration_path = Some(path);
    }

    pub fn calibration_action(&mut self, payload: Value, now: u64) -> Result<(), String> {
        let now = self.last_now.max(now);
        self.last_now = now;
        let action = payload["action"]
            .as_str()
            .ok_or("calibration_action_missing")?
            .to_owned();
        let (new_cal, note) = match action.as_str() {
            "auto_stand" => {
                let mut opts_val = payload;
                if let Some(map) = opts_val.as_object_mut() {
                    map.remove("action");
                }
                let opts: CalibrationStandOptions =
                    serde_json::from_value(opts_val).map_err(|e| format!("invalid_stand_options:{e}"))?;
                let (frame, at) = self
                    .latest
                    .as_ref()
                    .filter(|(_, at)| self.service_connected && now >= *at && now - *at <= 500_000_000)
                    .ok_or("no_current_device_frame_for_calibration")?;
                let _ = at;
                let prev_epoch = self
                    .h1_receive_time
                    .as_ref()
                    .map(|h| h.calibration().epoch)
                    .unwrap_or(0);
                let (cal, measured_yaw) = build_stand_calibration(frame, &opts, prev_epoch)?;
                let note = format!(
                    "auto_stand: measured_waist_yaw={measured_yaw:+.1}deg scale={:.3} z_trans={:+.3}m",
                    cal.calibration.scale, cal.calibration.world_translation_m[2]
                );
                (cal, note)
            }
            "adjust" => {
                let mut opts_val = payload;
                if let Some(map) = opts_val.as_object_mut() {
                    map.remove("action");
                }
                let opts: CalibrationAdjustOptions =
                    serde_json::from_value(opts_val).map_err(|e| format!("invalid_adjust_options:{e}"))?;
                let h1 = self
                    .h1_receive_time
                    .as_ref()
                    .ok_or("h1_receive_time_not_enabled")?;
                let device_id = h1
                    .calibrated_device()
                    .map(str::to_owned)
                    .or_else(|| self.latest.as_ref().map(|(f, _)| f.device_id.clone()))
                    .ok_or("calibration_device_id_missing")?;
                let cal = build_adjusted_calibration(
                    h1.calibration(),
                    &device_id,
                    h1.tracker_layout(),
                    &opts,
                )?;
                let note = format!(
                    "adjust: yaw_trim={:+.1}deg scale={:.3} z_trans={:+.3}m",
                    opts.waist_yaw_trim_deg,
                    cal.calibration.scale,
                    cal.calibration.world_translation_m[2]
                );
                (cal, note)
            }
            _ => return Err("invalid_calibration_action".into()),
        };
        if let Some(path) = &self.calibration_path {
            save_calibration_atomic(path, &new_cal)?;
        }
        if let Some(h1) = self.h1_receive_time.as_mut() {
            h1.apply_calibration(new_cal)?;
        } else {
            self.h1_receive_time = Some(ReceiveTimeInput::new(self.stream.clone(), Some(new_cal))?);
        }
        self.last_calibration_note = Some(note);
        Ok(())
    }

    pub fn h1_state(&self, now: u64) -> Value {
        if let Some(input) = &self.h1_receive_time {
            return input.state(now);
        }
        json!({"schema":"embodied.mocap.state/v2","input_valid":false,"data_ready":false,"native_deadman_authorized":false,"motor_permission":false,"latest":Value::Null,"reason":"preview_only_legacy_producer","source_kind":"native","input_profile":PREVIEW_PROFILE,"profile":PREVIEW_PROFILE,"receiver_monotonic_ns":now.to_string(),"calibration_status":"draft_only"})
    }
    pub fn set_record_root(&mut self, root: PathBuf) -> Result<(), String> {
        std::fs::create_dir_all(&root).map_err(|e| e.to_string())?;
        if !std::fs::symlink_metadata(&root)
            .map_err(|e| e.to_string())?
            .is_dir()
        {
            return Err("record_root_not_directory".into());
        }
        self.record_root = Some(root.canonicalize().map_err(|e| e.to_string())?);
        Ok(())
    }
    pub fn recording_action(&mut self, action: &str, owner: Option<String>, now:u64) -> Result<(),String> {
        if owner.as_ref().is_some_and(|id| id.is_empty() || id.len()>96 || !id.bytes().all(|b|b.is_ascii_alphanumeric() || b==b'-')) { return Err("invalid_collection_id".into()); }
        if self.recorder.is_some() && self.record_owner != owner { return Err("recording_owned_by_another_session".into()); }
        match action {
            "start" => {
                if self.recorder.is_some() { return Ok(()); }
                if owner.is_some() && self.record_owner==owner { return Err("collection_already_closed".into()); }
                self.start_recording(now)?;
                self.record_owner=owner;
                if let (Some(id),Some(dir))=(&self.record_owner,&self.record_directory) {
                    if let Err(e)=std::fs::write(dir.join("collection.json"),serde_json::json!({"collection_id":id}).to_string()) {
                        let _=self.stop_recording(now);return Err(e.to_string());
                    }
                }
                Ok(())
            }
            "stop" => {
                if self.record_owner != owner { return Err("recording_owned_by_another_session".into()); }
                self.stop_recording(now)
            }
            _=>Err("preview_action_invalid".into())
        }
    }
    fn five_point_action(&mut self, action: &str, now: u64) -> Result<(), String> {
        let now = self.last_now.max(now);
        self.last_now = now;
        match action {
            "start" => {
                if self.five_point_stop_at.is_some() {
                    return Err("five_point_recording_is_saving".into());
                }
                if self.five_point_capture.is_some() {
                    return Ok(());
                }
                let root = self.record_root.as_ref().ok_or("preview_recording_not_configured")?;
                self.record_serial = self.record_serial.checked_add(1).ok_or("record_sequence_exhausted")?;
                let tracker_layout = self.h1_receive_time.as_ref().map(|h| h.tracker_layout());
                let calibration = self.h1_receive_time.as_ref().map(|h| h.calibration());
                let capture = Capture::start(root, self.record_serial, now, tracker_layout, calibration)
                    .map_err(|e| format!("five_point_recording_start_failed: {e}"))?;
                self.five_point_capture = Some(capture);
                self.five_point_export = None;
                self.five_point_error = None;
                Ok(())
            }
            "stop" => {
                if self.five_point_capture.is_some() {
                    self.five_point_stop_at.get_or_insert(now);
                }
                Ok(())
            }
            _ => Err("preview_action_invalid".into()),
        }
    }

    /// Called when the native event queue is drained. Pending older callbacks are
    /// still collected after Stop, based on their PC callback time.
    pub fn flush_stopped_five_point_recording(&mut self, idle_since: u64) {
        if let Some(at) = self.five_point_stop_at.filter(|at| *at <= idle_since) {
            self.finish_five_point_recording(at, "stopped");
        }
    }

    fn finish_five_point_recording(&mut self, now: u64, reason: &str) {
        self.five_point_stop_at = None;
        if let Some(capture) = self.five_point_capture.take() {
            match capture.finish(now, reason) {
                Ok(export) => self.five_point_export = Some(export),
                Err(e) => self.five_point_error = Some(format!("five_point_recording_save_failed: {e}")),
            }
        }
    }

    fn record_five_points(&mut self, frame: &MocapFrame, focused: Option<bool>, now: u64) {
        if self.five_point_stop_at.is_some_and(|at| {
            frame.capture_monotonic_ns.parse::<u64>().is_ok_and(|captured| captured >= at)
        }) {
            self.flush_stopped_five_point_recording(now);
            return;
        }
        if let Some(capture) = self.five_point_capture.as_mut() {
            let verified = self.h1_receive_time.as_ref().and_then(|h| h.latest_sample(now));
            match capture.push(frame, focused, verified) {
                Ok(true) => {}
                Ok(false) => self.finish_five_point_recording(now, "size_limit"),
                Err(e) => {
                    self.five_point_capture = None;
                    self.five_point_stop_at = None;
                    self.five_point_error = Some(format!("five_point_recording_write_failed: {e}"));
                }
            }
        }
    }

    pub fn start_recording(&mut self, now: u64) -> Result<(), String> {
        let now = now.max(self.last_now);
        self.last_now = now;
        if self.recorder.is_some() {
            return Ok(());
        }
        if self.snapshot(now)["preview_available"] != true {
            return Err("no_current_body_for_recording".into());
        }
        let root = self
            .record_root
            .as_ref()
            .ok_or("preview_recording_not_configured")?;
        self.record_serial = self
            .record_serial
            .checked_add(1)
            .ok_or("record_sequence_exhausted")?;
        let directory = root.join(format!(
            "native-preview-{}-{}",
            self.stream, self.record_serial
        ));
        let mut recorder = Recorder::create(&directory, 64 * 1024 * 1024, 8 * 1024 * 1024)?;
        recorder.push(Record::event("source_connected", now))?;
        self.record_directory = Some(directory);
        self.record_error = None;
        self.record_until = now.saturating_add(300_000_000_000);
        self.recorder = Some(recorder);
        Ok(())
    }
    pub fn stop_recording(&mut self, now: u64) -> Result<(), String> {
        let now = now.max(self.last_now);
        self.last_now = now;
        if let Some(mut recorder) = self.recorder.take() {
            let first = recorder.push(Record::event("end_of_stream", now));
            let result = first.and(recorder.finish());
            if let Err(e) = result {
                self.record_error = Some(e.clone());
                return Err(e);
            }
        }
        Ok(())
    }
    pub fn finish_recordings(&mut self, now: u64) -> Result<(), String> {
        let raw_result = self.stop_recording(now);
        self.flush_stopped_five_point_recording(now);
        self.finish_five_point_recording(now, "service_reconnected");
        raw_result
    }

    pub fn maintain(&mut self, now: u64) {
        self.last_now = self.last_now.max(now);
        if self.recorder.is_some() && now >= self.record_until {
            let _ = self.stop_recording(now);
        }
    }
    pub fn service(&mut self, connected: bool) {
        self.service_connected = connected;
        if !connected {
            self.source_lost("sdk_service_disconnected");
        }
    }
    pub fn source_lost(&mut self, reason: &str) {
        self.source_lost_with_overflow(reason, 0)
    }
    pub fn source_lost_with_overflow(&mut self, reason: &str, overflow: u64) {
        if let Some(recorder) = self.recorder.as_mut() {
            let event = match reason {
                "sdk_service_disconnected" => "sdk_server_disconnected",
                "device_missing" => "sdk_device_missing",
                "callback_overflow" => "callback_overflow",
                _ => "sdk_payload_invalid",
            };
            let mut record = Record::source_event(event, overflow, self.last_now);
            record.reason = Some(reason.into());
            if let Err(e) = recorder.push(record) {
                self.record_error = Some(e);
            }
        }
        self.latest = None;
        self.reason = reason.into();
        if let Some(input) = &mut self.h1_receive_time {
            input.source_lost(reason);
        }
    }
    pub fn ingest(&mut self, packet: RawPacket, now: u64) -> Result<(), String> {
        let id = ParseIdentity {
            source_kind: SourceKind::Native,
            source_id: "pico-local-sdk".into(),
            stream_id: self.stream.clone(),
        };
        self.maintain(now);
        let parsed = parse_packet_with_focus(&packet, &id);
        if let Some(recorder) = self.recorder.as_mut() {
            let recorded = parsed.clone().map(|(frame, _)| frame);
            if let Err(e) = recorder.push(Record::packet(packet.clone(), recorded, now)) {
                self.record_error = Some(e);
                let _ = self.stop_recording(now);
            }
        }
        match parsed {
            Ok((frame, focused)) => {
                if self.service_connected {
                    if let Some(input) = &mut self.h1_receive_time {
                        input.ingest(&frame, focused, now);
                    }
                }
                self.record_five_points(&frame, focused, now);
                self.observed = self.observed.saturating_add(1);
                self.latest = Some((frame, now));
                self.reason = "legacy_component_evidence_unverified".into();
                Ok(())
            }
            Err(e) => {
                self.rejected = self.rejected.saturating_add(1);
                self.source_lost(&e);
                Err(e)
            }
        }
    }
    pub fn snapshot(&self, now: u64) -> Value {
        let age = self.latest.as_ref().map(|(_, at)| now.saturating_sub(*at));
        let current = self.service_connected
            && self
                .latest
                .as_ref()
                .is_some_and(|(_, at)| now >= *at && now - *at <= 500_000_000);
        let frame = self.latest.as_ref().map(|(f, _)| f);
        let points = if current {
            frame.and_then(|f|f.body.as_ref()).map(|b| SLOTS.iter().zip(["Pelvis","Left ankle","Right ankle","Left wrist","Right wrist"]).map(|(&slot,label)|{
            let p=&b.joints[slot];
            json!({"slot":slot,"label":label,"origin":if slot==0 {"sdk_estimated"}else{"sdk_body"},"position_m":p.position_m,
                "quaternion_wxyz":[p.quaternion_xyzw[3],p.quaternion_xyzw[0],p.quaternion_xyzw[1],p.quaternion_xyzw[2]],
                "pose_available":true,"valid":Value::Null,"tracked":Value::Null,"freshness_verified":false,"source_timestamp_ns":p.source_timestamp_ns})
        }).collect::<Vec<_>>()).unwrap_or_default()
        } else {
            vec![]
        };
        let preview_available = points.len() == 5;
        let mut blockers = vec![
            "legacy_component_evidence_unverified",
            "source_clock_unverified",
            "anatomical_calibration_unverified",
        ];
        if !self.service_connected {
            blockers.push("sdk_service_disconnected");
        }
        if !current {
            blockers.push("no_current_device_frame");
        } else if !preview_available {
            blockers.push("sdk_body_missing");
        }
        json!({"schema":PREVIEW_SCHEMA,"profile":PREVIEW_PROFILE,"source_kind":"native","source_id":"pico-local-sdk",
            "service_connected":self.service_connected,"connected":current,"device_data_observed":self.observed>0,
            "device_id":frame.map(|f|&f.device_id),"stream_id":self.stream,"packet_sequence":frame.map(|f|&f.packet_sequence),
            "preview_available":preview_available,"receive_age_ms":age.map(|a|a/1_000_000),"coordinate_frame":"pico_source_y_up",
            "input_valid":false,"data_ready":false,"teleop_ready":false,"native_deadman_authorized":false,"motor_permission":false,
            "points":points,"blockers":blockers,"reason":self.reason,"packets":self.observed.to_string(),"rejected":self.rejected.to_string(),
            "head":if current { frame.and_then(|f|f.head.as_ref()) }else{None},
            "left_controller":if current { frame.and_then(|f|f.left_controller.as_ref()) }else{None},
            "right_controller":if current { frame.and_then(|f|f.right_controller.as_ref()) }else{None},
            "recording":{"collection_id":self.record_owner,"configured":self.record_root.is_some(),"active":self.recorder.is_some(),"directory":self.record_directory,"last_error":self.record_error,"max_bytes":67108864,"max_seconds":300},
            "five_point_recording":{
                "configured":self.record_root.is_some(),
                "active":self.five_point_capture.is_some() && self.five_point_stop_at.is_none(),
                "saving":self.five_point_stop_at.is_some(),
                "frame_count":self.five_point_capture.as_ref().map(|r|r.frames)
                    .or_else(|| self.five_point_export.as_ref().map(|r|r.frames)).unwrap_or(0),
                "export_ready":self.five_point_export.as_ref().is_some_and(|r|r.frames>0),
                "complete":self.five_point_export.as_ref().map(|r|r.complete),
                "last_error":self.five_point_error
            },
            "h1_calibration":self.h1_receive_time.as_ref().map(|h|{
                let mut v = h.diagnostics_json(now);
                if let Some(map) = v.as_object_mut() {
                    map.insert("writable".into(), json!(self.calibration_path.is_some()));
                    map.insert("last_note".into(), json!(self.last_calibration_note));
                }
                v
            }).unwrap_or_else(|| json!({"configured":false,"writable":self.calibration_path.is_some(),"last_note":self.last_calibration_note})),
            "calibration_status":"draft_only","calibration_notice":"SDK pairing is separate from project anatomical calibration"})
    }
}

impl Drop for PreviewState {
    fn drop(&mut self) {
        let _ = self.stop_recording(self.last_now);
        self.flush_stopped_five_point_recording(self.last_now);
        self.finish_five_point_recording(self.last_now, "service_stopped");
    }
}

pub struct PreviewServer {
    stop: Arc<AtomicBool>,
    join: Option<thread::JoinHandle<()>>,
    addr: SocketAddr,
}
impl PreviewServer {
    pub fn bind(
        addr: SocketAddr,
        state: Arc<Mutex<PreviewState>>,
        clock: Instant,
    ) -> Result<Self, String> {
        if !addr.ip().is_loopback() {
            return Err("preview_requires_loopback".into());
        }
        let listener = TcpListener::bind(addr).map_err(|e| e.to_string())?;
        let addr = listener.local_addr().map_err(|e| e.to_string())?;
        listener.set_nonblocking(true).map_err(|e| e.to_string())?;
        let stop = Arc::new(AtomicBool::new(false));
        let done = stop.clone();
        let exporting = Arc::new(AtomicBool::new(false));
        let join = thread::spawn(move || {
            while !done.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((socket, _)) => {
                        let _ = serve(socket, addr, &state, clock, &exporting);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(5))
                    }
                    Err(_) => break,
                }
            }
        });
        Ok(Self {
            stop,
            join: Some(join),
            addr,
        })
    }
    pub fn addr(&self) -> SocketAddr {
        self.addr
    }
}
impl Drop for PreviewServer {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}
fn serve(
    mut s: TcpStream,
    addr: SocketAddr,
    state: &Arc<Mutex<PreviewState>>,
    clock: Instant,
    exporting: &Arc<AtomicBool>,
) -> Result<(), String> {
    s.set_read_timeout(Some(Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    let until = Instant::now() + Duration::from_millis(200);
    let mut raw = Vec::new();
    while !raw.ends_with(b"\r\n\r\n") {
        if raw.len() >= 8192 || Instant::now() >= until {
            return Err("preview_request_bounds".into());
        };
        let mut byte = [0];
        if s.read(&mut byte).map_err(|e| e.to_string())? != 1 {
            return Err("preview_request_eof".into());
        }
        raw.push(byte[0]);
    }
    let text = std::str::from_utf8(&raw).map_err(|_| "preview_request_utf8")?;
    let mut lines = text.split("\r\n");
    let request = lines.next().unwrap_or_default();
    let mut host = None;
    let mut origin = None;
    let mut forbidden = false;
    let mut content_type = None;
    let mut length = None;
    for line in lines.filter(|l| !l.is_empty()) {
        let (k, v) = line.split_once(':').ok_or("preview_bad_header")?;
        match k.to_ascii_lowercase().as_str() {
            "host" => {
                if host.replace(v.trim()).is_some() {
                    forbidden = true
                }
            }
            "origin" => {
                if origin.replace(v.trim()).is_some() {
                    forbidden = true
                }
            }
            "content-type" => {
                if content_type.replace(v.trim()).is_some() {
                    forbidden = true
                }
            }
            "content-length" => {
                if length.replace(v.trim()).is_some() {
                    forbidden = true
                }
            }
            "transfer-encoding" => forbidden = true,
            _ => {}
        }
    }
    let authority = addr.to_string();
    if forbidden
        || host != Some(authority.as_str())
        || origin.is_some_and(|o| o != format!("http://{authority}"))
    {
        return Err("preview_origin_or_host_rejected".into());
    }
    let now = clock.elapsed().as_nanos().min(u64::MAX as u128) as u64;
    let reconnect_action = request == "POST /v2/mocap/preview/reconnect HTTP/1.1";
    let five_point_action = request == "POST /v2/mocap/preview/five-point/recording HTTP/1.1";
    let (body, status) = if request == "GET /v2/mocap/preview/five-point/export HTTP/1.1" && length.is_none() {
        let export = state.lock().map_err(|_| "preview_state_poisoned")?
            .five_point_export.clone().filter(|export| export.frames > 0);
        match export {
            Some(export) if !exporting.swap(true, Ordering::AcqRel) => {
                let active = exporting.clone();
                let started = thread::Builder::new().spawn(move || {
                    let _ = send_export(&mut s, export);
                    active.store(false, Ordering::Release);
                });
                if let Err(e) = started {
                    exporting.store(false, Ordering::Release);
                    return Err(e.to_string());
                }
                return Ok(());
            }
            Some(_) => (json!({"error":"five_point_export_busy"}), "409 Conflict"),
            None => (json!({"error":"no_finished_five_point_recording"}), "409 Conflict"),
        }
    } else if request == "GET /v2/mocap/preview HTTP/1.1" && length.is_none() {
        (
            state
                .lock()
                .map_err(|_| "preview_state_poisoned")?
                .snapshot(now),
            "200 OK",
        )
    } else if (request == "POST /v2/mocap/preview/recording HTTP/1.1" || five_point_action || reconnect_action)
        && content_type == Some("application/json")
    {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Action {
            action: String,
            #[serde(default)]
            collection_id: Option<String>,
        }
        let len = length
            .ok_or("preview_body_length_required")?
            .parse::<usize>()
            .map_err(|_| "preview_body_length_invalid")?;
        if len == 0 || len > 256 {
            return Err("preview_body_bounds".into());
        }
        let mut raw = vec![0; len];
        s.read_exact(&mut raw).map_err(|e| e.to_string())?;
        if Instant::now() >= until {
            return Err("preview_request_timeout".into());
        }
        let action: Action = serde_json::from_value(crate::parse::strict_json(
            std::str::from_utf8(&raw).map_err(|_| "preview_body_utf8")?,
            256,
        )?)
        .map_err(|_| "preview_action_invalid")?;
        let mut state = state.lock().map_err(|_| "preview_state_poisoned")?;
        let now = clock.elapsed().as_nanos().min(u64::MAX as u128) as u64;
        let result = if reconnect_action {
            if action.action != "reconnect" || action.collection_id.is_some() {
                Err("invalid_reconnect_action".into())
            } else {
                state.request_reconnect();
                Ok(())
            }
        } else if five_point_action {
            if action.collection_id.is_some() {
                Err("invalid_five_point_recording_action".into())
            } else {
                state.five_point_action(&action.action, now)
            }
        } else {
            state.recording_action(&action.action, action.collection_id, now)
        };
        match result {
            Ok(()) => (state.snapshot(now), "200 OK"),
            Err(e) => (json!({"error":e,"motor_permission":false}), "409 Conflict"),
        }
    } else if request == "POST /v2/mocap/preview/calibration HTTP/1.1"
        && content_type == Some("application/json")
    {
        let len = length
            .ok_or("preview_body_length_required")?
            .parse::<usize>()
            .map_err(|_| "preview_body_length_invalid")?;
        if len == 0 || len > 4096 {
            return Err("preview_body_bounds".into());
        }
        let mut raw = vec![0; len];
        s.read_exact(&mut raw).map_err(|e| e.to_string())?;
        if Instant::now() >= until {
            return Err("preview_request_timeout".into());
        }
        let payload = crate::parse::strict_json(
            std::str::from_utf8(&raw).map_err(|_| "preview_body_utf8")?,
            4096,
        )?;
        let mut state = state.lock().map_err(|_| "preview_state_poisoned")?;
        let now = clock.elapsed().as_nanos().min(u64::MAX as u128) as u64;
        match state.calibration_action(payload, now) {
            Ok(()) => (state.snapshot(now), "200 OK"),
            Err(e) => (json!({"error":e,"motor_permission":false}), "409 Conflict"),
        }
    } else if request == "GET /v2/mocap/state HTTP/1.1" && length.is_none() {
        (
            state.lock().map_err(|_| "preview_state_poisoned")?.h1_state(now),
            "200 OK",
        )
    } else {
        (json!({"error":"not_found"}), "404 Not Found")
    };
    let body = body.to_string();
    write!(s,"HTTP/1.1 {status}\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",body.len()).map_err(|e|e.to_string())
}

fn send_export(socket: &mut TcpStream, export: Export) -> std::io::Result<()> {
    let file = std::fs::File::open(&export.path)?;
    let len = file.metadata()?.len();
    let name = export.path.file_name().and_then(|name| name.to_str()).unwrap_or("pico-five-points.jsonl");
    write!(
        socket,
        "HTTP/1.1 200 OK\r\nContent-Type: application/x-ndjson\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nContent-Disposition: attachment; filename=\"{name}\"\r\nContent-Length: {len}\r\nConnection: close\r\n\r\n"
    )?;
    std::io::copy(&mut file.take(len), socket)?;
    Ok(())
}

fn save_calibration_atomic(path: &std::path::Path, cal: &ReceiveTimeCalibration) -> Result<(), String> {
    use std::os::unix::fs::OpenOptionsExt;
    let parent = path.parent().ok_or("calibration_path_parent_missing")?;
    std::fs::create_dir_all(parent).map_err(|e| format!("calibration_dir_failed:{e}"))?;
    let bytes = serde_json::to_vec_pretty(cal).map_err(|e| format!("calibration_encode_failed:{e}"))?;
    let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
    let mut file = std::fs::OpenOptions::new()
        .create(true)
        .write(true)
        .truncate(true)
        .mode(0o600)
        .open(&tmp)
        .map_err(|e| format!("calibration_tmp_open_failed:{e}"))?;
    file.write_all(&bytes).map_err(|e| format!("calibration_write_failed:{e}"))?;
    file.write_all(b"\n").map_err(|e| format!("calibration_write_failed:{e}"))?;
    file.sync_all().map_err(|e| format!("calibration_sync_failed:{e}"))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("calibration_rename_failed:{e}"))?;
    Ok(())
}

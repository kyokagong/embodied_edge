use crate::{
    parse::{decimal, parse_packet, ParseIdentity},
    wire::{Hello, RawPacket},
};
use edge_core::mocap::*;
use serde_json::json;
use std::collections::VecDeque;
pub struct ReceiverConfig {
    pub token: String,
    pub source_id: String,
    pub device_id: String,
    pub stale_ns: u64,
}
impl ReceiverConfig {
    pub fn new(token: String, source_id: String, device_id: String) -> Self {
        Self {
            token,
            source_id,
            device_id,
            stale_ns: 100_000_000,
        }
    }
}
pub struct Receiver {
    config: ReceiverConfig,
    active: Option<(u64, Hello)>,
    generation: u64,
    last_streams: VecDeque<String>,
    last_sequence: Option<u64>,
    last_capture: Option<u64>,
    last_source: Option<u64>,
    last_receive: Option<u64>,
    frame: Option<MocapFrame>,
    fault: Option<String>,
    accepted: u64,
    rejected: u64,
    duplicates: u64,
    gaps: u64,
    overflow: u64,
    pub recording: serde_json::Value,
    pub recording_errors: u64,
}
fn safe_id(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 128
        && s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"._-:".contains(&b))
}
fn token_matches(a: &str, b: &str) -> bool {
    if a.len() != b.len() {
        return false;
    }
    a.bytes().zip(b.bytes()).fold(0u8, |a, (x, y)| a | (x ^ y)) == 0
}
impl Receiver {
    pub fn new(config: ReceiverConfig) -> Self {
        Self {
            config,
            active: None,
            generation: 0,
            last_streams: VecDeque::new(),
            last_sequence: None,
            last_capture: None,
            last_source: None,
            last_receive: None,
            frame: None,
            fault: None,
            accepted: 0,
            rejected: 0,
            duplicates: 0,
            gaps: 0,
            overflow: 0,
            recording: json!({"enabled":false}),
            recording_errors: 0,
        }
    }
    pub fn connect(&mut self, h: Hello, entry: SourceKind, _now: u64) -> Result<u64, String> {
        let valid = h.schema == WIRE_SCHEMA
            && h.source_kind == entry
            && h.source_id == self.config.source_id
            && h.device_id == self.config.device_id
            && h.producer_schema == LEGACY_PRODUCER
            && h.frame_profile_id == FRAME_PROFILE
            && safe_id(&h.source_id)
            && safe_id(&h.device_id)
            && safe_id(&h.stream_id)
            && token_matches(&h.token, &self.config.token);
        if !valid {
            return Err("hello_rejected".into());
        }
        if self.active.is_some() {
            return Err("source_busy".into());
        }
        if self.last_streams.contains(&h.stream_id) {
            return Err("stream_reused".into());
        }
        self.generation += 1;
        self.last_streams.push_back(h.stream_id.clone());
        if self.last_streams.len() > 128 {
            self.last_streams.pop_front();
        }
        self.last_sequence = None;
        self.last_capture = None;
        self.last_source = None;
        self.last_receive = None;
        self.frame = None;
        self.fault = None;
        self.active = Some((self.generation, h));
        Ok(self.generation)
    }
    fn reject<T>(&mut self, why: &str) -> Result<T, String> {
        self.rejected += 1;
        self.fault = Some(why.into());
        Err(why.into())
    }
    pub fn packet(&mut self, id: u64, p: RawPacket, now: u64) -> Result<MocapFrame, String> {
        let Some((owner, h)) = &self.active else {
            return Err("no_active_source".into());
        };
        if *owner != id {
            return Err("wrong_session".into());
        }
        let h = h.clone();
        if p.device_id != h.device_id {
            return self.reject("device_mismatch");
        }
        let seq = match decimal(&p.packet_sequence) {
            Ok(x) => x,
            Err(_) => return self.reject("invalid_sequence"),
        };
        let cap = match decimal(&p.capture_monotonic_ns) {
            Ok(x) => x,
            Err(_) => return self.reject("invalid_capture_time"),
        };
        if self.last_sequence.is_some_and(|s| seq <= s) {
            self.duplicates += 1;
            return self.reject("sequence_not_advancing");
        }
        if self.last_capture.is_some_and(|s| cap <= s) {
            return self.reject("capture_time_not_advancing");
        }
        let frame = match parse_packet(
            &p,
            &ParseIdentity {
                source_kind: h.source_kind,
                source_id: h.source_id,
                stream_id: h.stream_id,
            },
        ) {
            Ok(f) => f,
            Err(e) => return self.reject(&e),
        };
        let source = frame
            .source_timestamp_ns
            .as_ref()
            .map(|s| decimal(s))
            .transpose()?;
        if let (Some(old), Some(new)) = (self.last_source, source) {
            if new <= old {
                return self.reject("source_time_not_advancing");
            }
        }
        if let Some(prev) = self.last_sequence {
            self.gaps = self
                .gaps
                .saturating_add(seq.saturating_sub(prev).saturating_sub(1))
        }
        self.last_sequence = Some(seq);
        self.last_capture = Some(cap);
        self.last_source = source;
        self.last_receive = Some(now);
        self.frame = Some(frame.clone());
        self.fault = None;
        self.accepted += 1;
        Ok(frame)
    }
    pub fn source_event(&mut self, id: u64, reason: &str, overflow: u64) {
        if self.active.as_ref().is_some_and(|(x, _)| *x == id) {
            self.fault = Some(reason.into());
            self.last_receive = None;
            self.last_source = None;
            self.frame = None;
            self.overflow = self.overflow.saturating_add(overflow)
        }
    }
    pub fn disconnect(&mut self, id: u64, reason: &str) {
        if self.active.as_ref().is_some_and(|(x, _)| *x == id) {
            self.active = None;
            self.fault = Some(reason.into());
            self.last_receive = None;
        }
    }
    pub fn state(&self, now: u64) -> MocapState {
        let receive_age_ms = self.last_receive.map(|t| now.saturating_sub(t) / 1_000_000);
        let connected = self.active.is_some() && self.last_receive.is_some();
        let streaming = connected
            && self.fault.is_none()
            && self
                .last_receive
                .is_some_and(|t| now.saturating_sub(t) <= self.config.stale_ns);
        let source_kind = self
            .active
            .as_ref()
            .map(|(_, h)| h.source_kind)
            .or_else(|| self.frame.as_ref().map(|f| f.source_kind));
        let mut reasons = self
            .frame
            .as_ref()
            .map(|f| f.reasons.clone())
            .unwrap_or_else(|| vec!["awaiting_packet".into()]);
        if self.active.is_none() {
            reasons.push("disconnected".into())
        }
        if connected && !streaming {
            reasons.push("stale".into())
        }
        if let Some(f) = &self.fault {
            reasons.push(f.clone())
        }
        if source_kind.is_some_and(|k| k != SourceKind::Native) {
            reasons.push("non_native_source".into())
        }
        MocapState {
            schema: STATE_SCHEMA.into(),
            source_kind,
            connected,
            streaming,
            data_ready: false,
            native_data_ready: false,
            teleop_available: false,
            reasons,
            receive_age_ms,
            frame: self.frame.clone(),
            counters: MocapCounters {
                accepted: self.accepted.to_string(),
                rejected: self.rejected.to_string(),
                duplicates: self.duplicates.to_string(),
                sequence_gaps: self.gaps.to_string(),
                callback_overflow: self.overflow.to_string(),
                recording_errors: self.recording_errors.to_string(),
            },
            recording: self.recording.clone(),
        }
    }
}

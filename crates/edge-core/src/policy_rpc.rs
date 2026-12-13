//! Bounded, same-host policy service wire contract. Timestamps use Linux CLOCK_MONOTONIC.
use serde::{de::DeserializeOwned, Deserialize, Serialize};
use std::io::{Read, Write};
pub const VERSION: u32 = 1;
pub const MAX_FRAME_BYTES: usize = 4 * 1024 * 1024;
pub const MAX_REQUEST_AGE_NS: u64 = 200_000_000;
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Request {
    pub version: u32,
    pub request_id: String,
    pub issued_at_ns: u64,
    pub expires_at_ns: u64,
    pub expected_service_instance: Option<String>,
    pub kind: RequestKind,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RequestKind {
    Snapshot,
    Command {
        generation: u64,
        received_at_ns: u64,
        command: serde_json::Value,
    },
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Response {
    pub version: u32,
    pub request_id: String,
    pub service: ServiceInfo,
    pub snapshot: Option<serde_json::Value>,
    pub error: Option<String>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ServiceInfo {
    pub instance_id: String,
    pub pid: u32,
    pub engine: String,
    pub model_contract: String,
    pub model_loaded: bool,
    pub warmup_completed: bool,
    pub model_id: Option<String>,
}
impl Request {
    pub fn validate(&self, now_ns: u64) -> Result<(), String> {
        if self.version != VERSION {
            return Err("unsupported_policy_protocol_version".into());
        }
        if self.request_id.is_empty() || self.request_id.len() > 128 {
            return Err("invalid_policy_request_id".into());
        }
        if self.issued_at_ns == 0
            || self.issued_at_ns > now_ns
            || self.expires_at_ns <= self.issued_at_ns
            || self.expires_at_ns - self.issued_at_ns > MAX_REQUEST_AGE_NS
            || now_ns >= self.expires_at_ns
        {
            return Err("invalid_or_expired_policy_request_deadline".into());
        }
        if let RequestKind::Command { received_at_ns, .. } = &self.kind {
            if self
                .expected_service_instance
                .as_deref()
                .is_none_or(str::is_empty)
            {
                return Err("policy_service_instance_required".into());
            }
            if *received_at_ns == 0
                || *received_at_ns > self.issued_at_ns
                || now_ns - received_at_ns > MAX_REQUEST_AGE_NS
            {
                return Err("invalid_or_expired_policy_command_source".into());
            }
        }
        Ok(())
    }
}
pub fn read_frame<T: DeserializeOwned>(stream: &mut impl Read) -> Result<T, String> {
    let mut size = [0; 4];
    stream
        .read_exact(&mut size)
        .map_err(|e| format!("policy_frame_header: {e}"))?;
    let size = u32::from_be_bytes(size) as usize;
    if size == 0 || size > MAX_FRAME_BYTES {
        return Err("policy_frame_size_out_of_bounds".into());
    }
    let mut bytes = vec![0; size];
    stream
        .read_exact(&mut bytes)
        .map_err(|e| format!("policy_frame_payload: {e}"))?;
    serde_json::from_slice(&bytes).map_err(|e| format!("policy_frame_json: {e}"))
}
pub fn write_frame<T: Serialize>(stream: &mut impl Write, value: &T) -> Result<(), String> {
    // Stop serialization before an oversized value can allocate an unbounded buffer.
    struct Bounded(Vec<u8>);
    impl Write for Bounded {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            if bytes.len() > MAX_FRAME_BYTES - self.0.len() {
                return Err(std::io::Error::other("policy_frame_size_out_of_bounds"));
            }
            self.0.extend_from_slice(bytes);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let mut bytes = Bounded(Vec::new());
    serde_json::to_writer(&mut bytes, value).map_err(|e| e.to_string())?;
    stream
        .write_all(&(bytes.0.len() as u32).to_be_bytes())
        .and_then(|_| stream.write_all(&bytes.0))
        .map_err(|e| format!("policy_frame_write: {e}"))
}
pub fn clock_ns() -> Result<u64, String> {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    if unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) } != 0 {
        return Err(std::io::Error::last_os_error().to_string());
    }
    u64::try_from(ts.tv_sec)
        .ok()
        .and_then(|sec| sec.checked_mul(1_000_000_000))
        .and_then(|ns| {
            u64::try_from(ts.tv_nsec)
                .ok()
                .and_then(|part| ns.checked_add(part))
        })
        .ok_or_else(|| "invalid_monotonic_clock".into())
}

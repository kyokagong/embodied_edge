//! Jetson power mode detection, memory/VRAM reporting, and isolated `vln_infer.jsonl` logging.

use edge_core::vln::VlnStepResponse;
use serde::Serialize;
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File, OpenOptions},
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    process::Command,
    sync::Mutex,
    time::{SystemTime, UNIX_EPOCH},
};

#[derive(Clone, Debug, Default)]
pub struct JetsonPowerStatus {
    pub power_mode: Option<String>,
    pub power_mode_warning: Option<String>,
}

/// Probe Jetson power mode via `nvpmodel -q`. Never mutates system settings.
pub fn probe_jetson_power_mode() -> JetsonPowerStatus {
    let output = match Command::new("nvpmodel").arg("-q").output() {
        Ok(o) if o.status.success() => o,
        _ => return JetsonPowerStatus::default(),
    };
    let text = String::from_utf8_lossy(&output.stdout);
    let mode = text
        .lines()
        .find_map(|line| line.strip_prefix("NV Power Mode:"))
        .map(|s| s.trim().to_string());
    let warning = mode.as_deref().and_then(|m| {
        if m.eq_ignore_ascii_case("MAXN") {
            None
        } else {
            Some(format!(
                "Jetson running in '{m}' (not MAXN); inference latency may be throttled. Consider `nvpmodel -m 0 && jetson_clocks`."
            ))
        }
    });
    JetsonPowerStatus {
        power_mode: mode,
        power_mode_warning: warning,
    }
}

/// Report process / GPU memory footprint in MiB.
///
/// On Jetson unified memory (where `nvidia-smi` reports `[N/A]` for VRAM),
/// falls back to the process `VmRSS` in `/proc/self/status` which reflects the
/// actual unified GPU+host memory committed by `vln-runner`.
pub fn probe_vram_used_mb() -> Option<u64> {
    if let Ok(out) = Command::new("nvidia-smi")
        .args(["--query-gpu=memory.used", "--format=csv,noheader,nounits"])
        .output()
    {
        if out.status.success() {
            let s = String::from_utf8_lossy(&out.stdout);
            if let Some(first) = s.lines().next() {
                if let Ok(mb) = first.trim().parse::<u64>() {
                    return Some(mb);
                }
            }
        }
    }
    // Jetson unified memory fallback: read VmRSS from /proc/self/status.
    let status = fs::read_to_string("/proc/self/status").ok()?;
    for line in status.lines() {
        if let Some(rest) = line.strip_prefix("VmRSS:") {
            let kb: u64 = rest.split_whitespace().next()?.parse().ok()?;
            return Some(kb / 1024);
        }
    }
    None
}

pub fn sha256_hex_prefix(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    let mut out = String::with_capacity(16);
    for b in &digest[..8] {
        use std::fmt::Write as _;
        let _ = write!(out, "{b:02x}");
    }
    out
}

pub fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

#[derive(Serialize)]
struct VlnInferLogEntry<'a> {
    ts_unix_ms: u64,
    transport: &'a str,
    session_id: &'a str,
    generation: u64,
    step_index: u64,
    client_frame_mono_ms: u64,
    client_send_mono_ms: u64,
    image_bytes: usize,
    image_sha256_16: String,
    ok: bool,
    should_stop: bool,
    stop_confidence: f64,
    raw_tokens: Option<&'a str>,
    waypoints_local: &'a [edge_core::vln::VlnWaypointSE2],
    apos_xy: Option<[u32; 2]>,
    opos_xy: Option<[u32; 2]>,
    vit_ms: f64,
    llm_ms: f64,
    server_infer_ms: f64,
    cache_hit_frames: u32,
    cache_miss_frames: u32,
    prompt_tokens: u32,
    generated_tokens: u32,
    error_code: Option<&'a str>,
    error: Option<&'a str>,
}

/// Append-only structured inference logger writing `<log_dir>/vln_infer.jsonl`.
pub struct InferLogger {
    path: PathBuf,
    writer: Mutex<Option<BufWriter<File>>>,
}

impl InferLogger {
    pub fn open(log_dir: &Path) -> Result<Self, String> {
        fs::create_dir_all(log_dir)
            .map_err(|e| format!("create vln log dir {}: {e}", log_dir.display()))?;
        let path = log_dir.join("vln_infer.jsonl");
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .map_err(|e| format!("open {}: {e}", path.display()))?;
        Ok(Self {
            path,
            writer: Mutex::new(Some(BufWriter::new(file))),
        })
    }

    pub fn disabled() -> Self {
        Self {
            path: PathBuf::new(),
            writer: Mutex::new(None),
        }
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn record(&self, transport: &str, image_bytes: &[u8], resp: &VlnStepResponse) {
        let Ok(mut guard) = self.writer.lock() else {
            return;
        };
        let Some(writer) = guard.as_mut() else {
            return;
        };
        let entry = VlnInferLogEntry {
            ts_unix_ms: now_unix_ms(),
            transport,
            session_id: &resp.session_id,
            generation: resp.generation,
            step_index: resp.step_index,
            client_frame_mono_ms: resp.client_frame_mono_ms,
            client_send_mono_ms: resp.client_send_mono_ms,
            image_bytes: image_bytes.len(),
            image_sha256_16: sha256_hex_prefix(image_bytes),
            ok: resp.ok,
            should_stop: resp.should_stop,
            stop_confidence: resp.stop_confidence,
            raw_tokens: resp.raw_tokens.as_deref(),
            waypoints_local: &resp.waypoints_local,
            apos_xy: resp.apos_xy,
            opos_xy: resp.opos_xy,
            vit_ms: resp.vit_ms,
            llm_ms: resp.llm_ms,
            server_infer_ms: resp.server_infer_ms,
            cache_hit_frames: resp.cache_hit_frames,
            cache_miss_frames: resp.cache_miss_frames,
            prompt_tokens: resp.prompt_tokens,
            generated_tokens: resp.generated_tokens,
            error_code: resp.error_code.as_deref(),
            error: resp.error.as_deref(),
        };
        if let Ok(line) = serde_json::to_string(&entry) {
            let _ = writeln!(writer, "{line}");
            let _ = writer.flush();
        }
    }
}

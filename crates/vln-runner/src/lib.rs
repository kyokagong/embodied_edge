//! Independent Vision-Language Navigation (VLN) inference service (`vln-runner`).
//!
//! Designed to run on a dedicated edge compute host (e.g., Jetson AGX Orin 64GB)
//! decoupled from robot HAL/SDK and media ports. Exposes:
//! - HTTP control plane (`GET /health`, `POST /v1/vln/sessions`, `DELETE /v1/vln/sessions/{id}`, `POST /v1/vln/step`)
//! - Persistent binary-framed WebSocket inference stream (`WS /v1/vln/stream`)
//! - Optional local Unix socket (`--socket`) for single-host loopback testing.

pub mod diagnostics;
pub mod engine;
pub mod server;
pub mod session_mgr;
pub mod slowfast;
pub mod waypoint;

use edge_core::vln::{
    VLN_CONFIG_SCHEMA, VLN_DEFAULT_IDLE_TTL_S, VLN_MAX_IDLE_TTL_S, VLN_MAX_IMAGE_BYTES,
    VLN_MIN_IDLE_TTL_S,
};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

fn default_schema() -> String {
    VLN_CONFIG_SCHEMA.into()
}
fn default_listen_addr() -> String {
    "0.0.0.0:9750".into()
}
fn default_backend() -> String {
    if cfg!(feature = "apxinf-cuda") {
        "apxinf_cuda".into()
    } else {
        "mock".into()
    }
}
fn default_quant_mode() -> String {
    "bf16".into()
}
fn default_task_name() -> String {
    "vlnce".into()
}
fn default_max_sessions() -> usize {
    2
}
fn default_idle_ttl_s() -> u64 {
    VLN_DEFAULT_IDLE_TTL_S
}
fn default_max_image_bytes() -> usize {
    VLN_MAX_IMAGE_BYTES
}
fn default_step_watchdog_ms() -> u64 {
    5000
}
fn default_max_new_tokens() -> usize {
    32
}
fn default_vit_cache_entries() -> usize {
    96
}
fn default_max_seq_len() -> usize {
    4096
}
fn default_log_dir() -> PathBuf {
    PathBuf::from("/tmp/embodied_edge_vln")
}

/// Top-level configuration loaded from `--config <path>` (or defaults).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VlnRunnerConfig {
    #[serde(default = "default_schema")]
    pub schema: String,
    #[serde(default = "default_listen_addr")]
    pub listen_addr: String,
    #[serde(default)]
    pub socket: Option<PathBuf>,
    #[serde(default)]
    pub auth_token_env: Option<String>,
    #[serde(default = "default_backend")]
    pub backend: String, // "apxinf_cuda" | "mock"
    #[serde(default)]
    pub model_dir: Option<PathBuf>,
    #[serde(default = "default_quant_mode")]
    pub quant_mode: String, // "bf16" | "w8a8" | "mock"
    #[serde(default = "default_task_name")]
    pub task_name: String, // "vlnce" | "trackvla"
    #[serde(default)]
    pub device_id: usize,
    #[serde(default = "default_max_sessions")]
    pub max_sessions: usize,
    #[serde(default = "default_idle_ttl_s")]
    pub idle_ttl_s: u64,
    #[serde(default = "default_max_image_bytes")]
    pub max_image_bytes: usize,
    #[serde(default = "default_step_watchdog_ms")]
    pub step_watchdog_ms: u64,
    #[serde(default = "default_max_new_tokens")]
    pub max_new_tokens: usize,
    #[serde(default = "default_vit_cache_entries")]
    pub vit_cache_entries: usize,
    #[serde(default = "default_max_seq_len")]
    pub max_seq_len: usize,
    #[serde(default = "default_log_dir")]
    pub log_dir: PathBuf,
    /// Optional artificial latency (ms) used only by the `mock` backend for testing.
    #[serde(default)]
    pub mock_infer_delay_ms: u64,
}

impl Default for VlnRunnerConfig {
    fn default() -> Self {
        Self {
            schema: default_schema(),
            listen_addr: default_listen_addr(),
            socket: None,
            auth_token_env: None,
            backend: default_backend(),
            model_dir: None,
            quant_mode: default_quant_mode(),
            task_name: default_task_name(),
            device_id: 0,
            max_sessions: default_max_sessions(),
            idle_ttl_s: default_idle_ttl_s(),
            max_image_bytes: default_max_image_bytes(),
            step_watchdog_ms: default_step_watchdog_ms(),
            max_new_tokens: default_max_new_tokens(),
            vit_cache_entries: default_vit_cache_entries(),
            max_seq_len: default_max_seq_len(),
            log_dir: default_log_dir(),
            mock_infer_delay_ms: 0,
        }
    }
}

impl VlnRunnerConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != VLN_CONFIG_SCHEMA {
            return Err(format!(
                "unsupported vln_runner config schema '{}', expected '{VLN_CONFIG_SCHEMA}'",
                self.schema
            ));
        }
        if !matches!(self.backend.as_str(), "mock" | "apxinf_cuda") {
            return Err(format!(
                "invalid backend '{}', expected 'mock' or 'apxinf_cuda'",
                self.backend
            ));
        }
        if self.backend == "apxinf_cuda" && self.model_dir.is_none() {
            return Err("backend 'apxinf_cuda' requires model_dir".into());
        }
        if !matches!(self.quant_mode.as_str(), "bf16" | "w8a8" | "mock") {
            return Err(format!(
                "invalid quant_mode '{}', expected 'bf16', 'w8a8', or 'mock'",
                self.quant_mode
            ));
        }
        if self.max_sessions == 0 || self.max_sessions > 32 {
            return Err("max_sessions must be in [1, 32]".into());
        }
        if self.idle_ttl_s < VLN_MIN_IDLE_TTL_S || self.idle_ttl_s > VLN_MAX_IDLE_TTL_S {
            return Err(format!(
                "idle_ttl_s must be in [{VLN_MIN_IDLE_TTL_S}, {VLN_MAX_IDLE_TTL_S}]"
            ));
        }
        if self.max_image_bytes == 0 || self.max_image_bytes > VLN_MAX_IMAGE_BYTES * 4 {
            return Err("max_image_bytes out of safe bounds".into());
        }
        if self.max_new_tokens == 0 || self.max_new_tokens > 128 {
            return Err("max_new_tokens must be in [1, 128]".into());
        }
        Ok(())
    }

    /// Resolve optional Bearer auth token from environment variable (never stored in config).
    pub fn resolve_auth_token(&self) -> Result<Option<String>, String> {
        let Some(env_name) = self.auth_token_env.as_deref() else {
            return Ok(None);
        };
        let trimmed = env_name.trim();
        if trimmed.is_empty() {
            return Ok(None);
        }
        match std::env::var(trimmed) {
            Ok(val) if !val.trim().is_empty() => Ok(Some(val)),
            Ok(_) => Err(format!("auth_token_env '{trimmed}' is set but empty")),
            Err(_) => Err(format!("auth_token_env '{trimmed}' is not set in environment")),
        }
    }
}

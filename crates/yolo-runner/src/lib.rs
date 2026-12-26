//! Independent 2D open-vocabulary object detection service (`yolo-runner`) for Lingxi X2.
//!
//! Zero PyTorch / zero Python runtime. Supports configurable backends:
//! - `remote_vlm_async`: async/on-demand VLM detection over HTTPS via `curl --config <0600 tmp>`
//!   (reuses existing `agent-config.json` model profile or explicit `remote_vlm` config; zero local VRAM).
//! - `trt_yoloworld_fp16`: optional local TensorRT FP16 engine loaded via `dlopen` with `idle_unload_secs`.
//! - `hybrid`: prefers local TRT when `.so` + `.engine` exist, otherwise falls back to `remote_vlm_async`.

pub mod remote_vlm;
pub mod trt_yolo;

use edge_core::x2_nav::YOLO_CONFIG_SCHEMA;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RemoteVlmConfig {
    #[serde(default)]
    pub provider: Option<String>, // "openai_compat" | "gemini_native"
    #[serde(default)]
    pub base_url: Option<String>,
    #[serde(default)]
    pub model: Option<String>,
    #[serde(default)]
    pub api_key_env: Option<String>,
    #[serde(default)]
    pub api_key: Option<String>,
    #[serde(default = "default_timeout_secs")]
    pub timeout_secs: u64,
}

fn default_timeout_secs() -> u64 {
    25
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct YoloRunnerConfig {
    #[serde(default = "default_schema")]
    pub schema: String,
    pub socket: PathBuf,
    pub log_dir: PathBuf,
    #[serde(default = "default_backend")]
    pub backend: String, // "remote_vlm_async" | "trt_yoloworld_fp16" | "hybrid"
    #[serde(default = "default_shim_path")]
    pub trt_shim_path: PathBuf,
    #[serde(default = "default_engine_path")]
    pub trt_engine_path: PathBuf,
    #[serde(default = "default_idle_unload")]
    pub idle_unload_secs: u64,
    #[serde(default)]
    pub agent_config_path: Option<PathBuf>,
    #[serde(default)]
    pub remote_vlm: Option<RemoteVlmConfig>,
}

fn default_schema() -> String {
    YOLO_CONFIG_SCHEMA.into()
}
fn default_backend() -> String {
    "remote_vlm_async".into()
}
fn default_shim_path() -> PathBuf {
    PathBuf::from("/home/agi/embodied_edge/models/yolo/libx2_trt_yolo.so")
}
fn default_engine_path() -> PathBuf {
    PathBuf::from("/home/agi/embodied_edge/models/yolo/yoloworld_v2_s_fp16.engine")
}
fn default_idle_unload() -> u64 {
    60
}

impl Default for YoloRunnerConfig {
    fn default() -> Self {
        Self {
            schema: default_schema(),
            socket: PathBuf::from("/home/agi/embodied_edge/run/x2-yolo.sock"),
            log_dir: PathBuf::from("/home/agi/embodied_edge/logs"),
            backend: default_backend(),
            trt_shim_path: default_shim_path(),
            trt_engine_path: default_engine_path(),
            idle_unload_secs: default_idle_unload(),
            agent_config_path: Some(PathBuf::from(
                "/home/agi/embodied_edge/config/agent-config.json",
            )),
            remote_vlm: None,
        }
    }
}

impl YoloRunnerConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != YOLO_CONFIG_SCHEMA {
            return Err(format!("unsupported_yolo_config_schema:{}", self.schema));
        }
        if !self.socket.is_absolute() || !self.log_dir.is_absolute() {
            return Err("yolo_runner_paths_must_be_absolute".into());
        }
        if !matches!(
            self.backend.as_str(),
            "remote_vlm_async" | "trt_yoloworld_fp16" | "hybrid"
        ) {
            return Err(format!("unsupported_yolo_backend:{}", self.backend));
        }
        Ok(())
    }
}

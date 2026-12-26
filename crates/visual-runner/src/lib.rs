//! Independent geometric visual inference & 3D projection runner (`visual-runner`) for Lingxi X2.
//!
//! Responsibilities:
//! 1. Hosts the warm FP16 TensorRT stereo disparity engine (`libx2_trt_stereo.so` +
//!    `fast_foundationstereo_320x480_fp16.engine`) on loopback HTTP `127.0.0.1:9745`
//!    (`/v1/stereo/status`, `/v1/stereo/infer_bgr`, `/health`) — migrated out of `policy-runner`.
//! 2. Serves Unix domain socket IPC (`x2-visual.sock`) for `navi-core`, `control-core`, and
//!    manipulation skills:
//!    - `{"kind": "status"}` / `{"kind": "health"}` -> `VisualServiceStatus`
//!    - `{"kind": "project_3d", "request": VisualProjectRequest}` -> `VisualProjectResponse`
//!      (fuses `x2-media-server` E1R 3D LiDAR cloud + camera intrinsics + head FK to output `BaseLinkPose3D`).

pub mod project3d;
pub mod trt_stereo;

use edge_core::x2_nav::VISUAL_CONFIG_SCHEMA;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use trt_stereo::X2StereoTrtConfig;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VisualRunnerConfig {
    #[serde(default = "default_schema")]
    pub schema: String,
    pub socket: PathBuf,
    pub log_dir: PathBuf,
    #[serde(default = "default_media_url")]
    pub media_url: String,
    #[serde(default)]
    pub calibration_path: Option<PathBuf>,
    #[serde(default)]
    pub stereo_trt: X2StereoTrtConfig,
}

fn default_schema() -> String {
    VISUAL_CONFIG_SCHEMA.into()
}

fn default_media_url() -> String {
    "http://127.0.0.1:9741".into()
}

impl Default for VisualRunnerConfig {
    fn default() -> Self {
        Self {
            schema: default_schema(),
            socket: PathBuf::from("/home/agi/embodied_edge/run/x2-visual.sock"),
            log_dir: PathBuf::from("/home/agi/embodied_edge/logs"),
            media_url: default_media_url(),
            calibration_path: None,
            stereo_trt: X2StereoTrtConfig::default(),
        }
    }
}

impl VisualRunnerConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != VISUAL_CONFIG_SCHEMA {
            return Err(format!("unsupported_visual_config_schema:{}", self.schema));
        }
        if !self.socket.is_absolute() || !self.log_dir.is_absolute() {
            return Err("visual_runner_paths_must_be_absolute".into());
        }
        Ok(())
    }
}

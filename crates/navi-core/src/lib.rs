//! Independent Navigation, Mapping, Autonomous Exploration & 3D Semantic Object Store (`navi-core`).
//!
//! Architecture boundary:
//! `control-core` -> `navi-core` (`x2-navi.sock`) -> `x2-sdk-server` (`x2-runtime.sock`, `caller: "navi_core"`).
//! Calls `yolo-runner` (`x2-yolo.sock`) and `visual-runner` (`x2-visual.sock`) for 3D semantic object mapping.
//! Strictly separated from `policy-runner` (which exclusively handles locomotion/manipulation policies).

pub mod explorer;
pub mod map_store;
pub mod semantic;
pub mod service;

use edge_core::x2_nav::NAVI_CONFIG_SCHEMA;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NaviCoreConfig {
    #[serde(default = "default_schema")]
    pub schema: String,
    pub socket: PathBuf,
    pub runtime_socket: PathBuf,
    pub visual_socket: PathBuf,
    pub yolo_socket: PathBuf,
    #[serde(default = "default_media_url")]
    pub media_url: String,
    #[serde(default = "default_vendor_maps_dir")]
    pub vendor_maps_dir: PathBuf,
    #[serde(default = "default_semantic_maps_dir")]
    pub semantic_maps_dir: PathBuf,
    pub log_dir: PathBuf,
}

fn default_schema() -> String {
    NAVI_CONFIG_SCHEMA.into()
}
fn default_media_url() -> String {
    "http://127.0.0.1:9741".into()
}
fn default_vendor_maps_dir() -> PathBuf {
    PathBuf::from("/agibot/data/var/MapManagerModule")
}
fn default_semantic_maps_dir() -> PathBuf {
    PathBuf::from("/home/agi/embodied_edge/data/semantic_maps")
}

impl Default for NaviCoreConfig {
    fn default() -> Self {
        Self {
            schema: default_schema(),
            socket: PathBuf::from("/home/agi/embodied_edge/run/x2-navi.sock"),
            runtime_socket: PathBuf::from("/home/agi/embodied_edge/run/x2-runtime.sock"),
            visual_socket: PathBuf::from("/home/agi/embodied_edge/run/x2-visual.sock"),
            yolo_socket: PathBuf::from("/home/agi/embodied_edge/run/x2-yolo.sock"),
            media_url: default_media_url(),
            vendor_maps_dir: default_vendor_maps_dir(),
            semantic_maps_dir: default_semantic_maps_dir(),
            log_dir: PathBuf::from("/home/agi/embodied_edge/logs"),
        }
    }
}

impl NaviCoreConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != NAVI_CONFIG_SCHEMA {
            return Err(format!("unsupported_navi_config_schema:{}", self.schema));
        }
        if !self.socket.is_absolute()
            || !self.runtime_socket.is_absolute()
            || !self.visual_socket.is_absolute()
            || !self.yolo_socket.is_absolute()
            || !self.log_dir.is_absolute()
        {
            return Err("navi_core_paths_must_be_absolute".into());
        }
        Ok(())
    }
}

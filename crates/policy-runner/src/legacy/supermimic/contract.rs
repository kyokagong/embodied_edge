pub use edge_core::compat::q1::hardware::{Hardware, N, NAMES};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, path::Path};
#[derive(Clone, Deserialize, Serialize)]
pub struct Joint {
    pub index: usize,
    pub name: String,
    pub home: f32,
    pub kp: f32,
    pub kd: f32,
    pub model_range_rad: [f32; 2],
}
#[derive(Clone, Deserialize, Serialize)]
pub struct Action {
    pub home: [f32; N],
    pub scale: f32,
    pub clip: f32,
}
#[derive(Clone, Deserialize, Serialize)]
pub struct Contract {
    pub model_kind: String,
    pub policy_hz: u32,
    pub physics_hz: u32,
    pub gait_frequency_hz: f32,
    pub action: Action,
    pub joints: Vec<Joint>,
}
pub use crate::integrity::{contained, hash};
pub fn load(root: &Path) -> Result<Contract, String> {
    let release: serde_json::Value = serde_json::from_slice(
        &std::fs::read(root.join("release.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    if release["iteration"] != 22100
        || release["source_jit_sha256"]
            != "8b9ba29c505501fbf3dfafd7cc8ceb19f331c030e8c6532a8d4f6e39cb6fddba"
    {
        return Err("Unexpected model identity".into());
    }
    let files: BTreeMap<String, String> =
        serde_json::from_value(release["files"].clone()).map_err(|e| e.to_string())?;
    for required in [
        "policy.onnx",
        "deployment_contract.json",
        "dance_catalog.json",
        "source_snapshot.json",
        "golden.json",
    ] {
        if !files.contains_key(required) {
            return Err(format!("Missing manifest entry {required}"));
        }
    }
    for (name, expected) in files {
        if hash(&contained(root, &name)?)? != expected {
            return Err(format!("Artifact digest mismatch: {name}"));
        }
    }
    let c: Contract = serde_json::from_slice(
        &std::fs::read(root.join("deployment_contract.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    if c.model_kind != "q1_unified_shared_decoder"
        || c.policy_hz != 50
        || c.physics_hz != 500
        || c.action.scale != 0.25
        || c.action.clip != 20.
        || c.joints.len() != N
    {
        return Err("Unsupported deployment contract".into());
    }
    for (i, j) in c.joints.iter().enumerate() {
        if j.index != i || j.name != NAMES[i] || j.home != c.action.home[i] {
            return Err("Joint identity differs".into());
        }
    }
    Ok(c)
}

pub const INPUT: usize = 1376;

//! Optional pinned split graphs. Source package and execution transport remain unchanged.
use super::{
    model::{check, Mode},
    package::Package,
};
use ort::session::Session;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::io::Read;
use std::{collections::BTreeMap, path::PathBuf};
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub manifest: PathBuf,
    pub sha256: String,
}
#[derive(Deserialize)]
struct Manifest {
    schema: String,
    source_model_sha256: String,
    source_metadata_sha256: String,
    models: BTreeMap<String, Artifact>,
}
#[derive(Deserialize)]
struct Artifact {
    file: String,
    sha256: String,
}
pub struct Models {
    motion: Session,
    human: Session,
    pub identity: serde_json::Value,
}
impl Models {
    pub fn load(c: &Config, p: &Package, threads: usize) -> Result<Self, String> {
        let bytes = read_bounded(&c.manifest, 65536)?;
        if format!("{:x}", Sha256::digest(&bytes)) != c.sha256 {
            return Err("split_manifest_digest_mismatch".into());
        }
        let m: Manifest = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
        if m.schema != "embodied.blinkmorph.split/v1"
            || m.source_model_sha256 != p.model_sha
            || m.source_metadata_sha256 != p.json_sha
            || m.models.len() != 2
        {
            return Err("split_source_contract_mismatch".into());
        }
        let root = c
            .manifest
            .parent()
            .ok_or("split_parent_missing")?
            .canonicalize()
            .map_err(|e| e.to_string())?;
        let load =
            |role: &str, inputs: &[(&str, Vec<i64>)], output: &str| -> Result<Session, String> {
                let a = m.models.get(role).ok_or("split_role_missing")?;
                let path = crate::integrity::contained(&root, &a.file)?;
                let graph = read_bounded(&path, 128 * 1024 * 1024)?;
                if format!("{:x}", Sha256::digest(&graph)) != a.sha256 {
                    return Err("split_model_digest_mismatch".into());
                }
                let s = Session::builder()
                    .map_err(|e| e.to_string())?
                    .with_intra_threads(threads)
                    .map_err(|e| e.to_string())?
                    .with_inter_threads(1)
                    .map_err(|e| e.to_string())?
                    // Two resident graphs share the CPU with the SDK. Sleeping
                    // idle workers must not compete with the selected graph.
                    .with_intra_op_spinning(false)
                    .map_err(|e| e.to_string())?
                    .with_inter_op_spinning(false)
                    .map_err(|e| e.to_string())?
                    .commit_from_memory(&graph)
                    .map_err(|e| e.to_string())?;
                if s.inputs.len() != inputs.len() || s.outputs.len() != 1 {
                    return Err("split_graph_arity_mismatch".into());
                }
                for (name, shape) in inputs {
                    let i = s
                        .inputs
                        .iter()
                        .find(|i| i.name == *name)
                        .ok_or("split_input_missing")?;
                    if !check(&i.input_type, shape, false) {
                        return Err("split_input_shape_mismatch".into());
                    }
                }
                if s.outputs[0].name != output || !check(&s.outputs[0].output_type, &[1, 29], false)
                {
                    return Err("split_output_mismatch".into());
                }
                Ok(s)
            };
        let motion = load(
            "motion",
            &[("obs_history", vec![1, 930]), ("goal_motion", vec![1, 670])],
            "action_motion",
        )?;
        let human = load(
            "human_h1",
            &[
                ("obs_history", vec![1, 930]),
                ("goal_human", vec![1, 2160]),
                ("human_heading", vec![1, 60]),
            ],
            "action_human",
        )?;
        let identity = serde_json::json!({"manifest_sha256":c.sha256,"motion_sha256":m.models["motion"].sha256,"human_h1_sha256":m.models["human_h1"].sha256});
        Ok(Self {
            motion,
            human,
            identity,
        })
    }
    pub fn session(&mut self, mode: Mode) -> &mut Session {
        match mode {
            Mode::Motion => &mut self.motion,
            Mode::HumanH1 => &mut self.human,
        }
    }
}

fn read_bounded(path: &std::path::Path, limit: u64) -> Result<Vec<u8>, String> {
    let mut bytes = Vec::new();
    std::fs::File::open(path)
        .map_err(|e| e.to_string())?
        .take(limit + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > limit {
        return Err("split_artifact_too_large".into());
    }
    Ok(bytes)
}

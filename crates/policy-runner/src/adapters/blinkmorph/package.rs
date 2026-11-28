use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};
/// Legacy compatibility pins. Generic deployments may supply explicit PackageTrust pins.
pub const MANIFEST_SHA: &str = "85e91489dc1308a6066ab80441b389f395ccc8f200f03c88d007af610b820323";
pub const MANIFEST_SHA_6000: &str =
    "16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156";
pub const MANIFEST_SHA_7000: &str =
    "18d46216ac62731a7c67f4d3f4be6be293c2650e51c403a4d8d52f1a2cf9ce30";
pub const MANIFEST_SHA_20000: &str =
    "9482b60e0ed607430371e6908261775802a7f7a96d964812e1ca59240efeb7d3";
pub const CONSTANTS: [(&str, usize); 9] = [
    ("obs_mean", 93),
    ("obs_var", 93),
    ("goal_mean", 670),
    ("goal_var", 670),
    ("human_mean", 2160),
    ("human_var", 2160),
    ("heading_mean", 60),
    ("heading_var", 60),
    ("morph", 154),
];
/// Deployment content pins grant artifact integrity, never hardware execution qualification.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PackageTrust {
    pub source_manifest_sha256: String,
    pub model_sha256: String,
    pub metadata_sha256: String,
}
impl PackageTrust {
    pub fn validate(&self) -> Result<(), String> {
        for digest in [
            &self.source_manifest_sha256,
            &self.model_sha256,
            &self.metadata_sha256,
        ] {
            if digest.len() != 64
                || !digest
                    .bytes()
                    .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
            {
                return Err("Invalid package trust SHA256 pin".into());
            }
        }
        Ok(())
    }
}
pub struct Package {
    pub root: PathBuf,
    pub robot: String,
    pub metadata: Value,
    pub constants: BTreeMap<String, Vec<f32>>,
    pub model_path: PathBuf,
    pub model_sha: String,
    pub json_sha: String,
    pub source_manifest_sha: String,
    files: BTreeSet<String>,
}
impl Package {
    pub fn load(root: &Path, robot: &str) -> Result<Self, String> {
        Self::load_checked(root, robot, None)
    }
    pub fn load_pinned(root: &Path, robot: &str, trust: &PackageTrust) -> Result<Self, String> {
        trust.validate()?;
        Self::load_checked(root, robot, Some(trust))
    }
    fn load_checked(
        root: &Path,
        robot: &str,
        trust: Option<&PackageTrust>,
    ) -> Result<Self, String> {
        if !["q1", "bumi", "g1"].contains(&robot) {
            return Err("Unsupported robot identity".into());
        }
        let root = root.canonicalize().map_err(|e| e.to_string())?;
        let source_manifest_sha = crate::integrity::hash(&root.join("SHA256SUMS_ALL"))?;
        let legacy_iteration = if let Some(trust) = trust {
            if source_manifest_sha != trust.source_manifest_sha256 {
                return Err("Pinned source manifest digest mismatch".into());
            }
            None
        } else {
            Some(match source_manifest_sha.as_str() {
                MANIFEST_SHA => 5000,
                MANIFEST_SHA_6000 => 6000,
                MANIFEST_SHA_7000 => 7000,
                MANIFEST_SHA_20000 => 20000,
                _ => return Err("Unapproved bundle manifest".into()),
            })
        };
        let list =
            std::fs::read_to_string(root.join("SHA256SUMS_ALL")).map_err(|e| e.to_string())?;
        let mut files = BTreeSet::new();
        for line in list.lines() {
            let (sha, name) = line.split_once(' ').ok_or("Invalid digest entry")?;
            let name = name.trim().strip_prefix("./").unwrap_or(name.trim());
            if sha.len() != 64
                || !sha.bytes().all(|c| c.is_ascii_hexdigit())
                || name.is_empty()
                || Path::new(name)
                    .components()
                    .any(|c| !matches!(c, std::path::Component::Normal(_)))
            {
                return Err("Invalid digest entry".into());
            }
            if !files.insert(name.to_string()) {
                return Err("Duplicate digest entry".into());
            }
            if crate::integrity::hash(&crate::integrity::contained(&root, name)?)? != sha {
                return Err(format!("Digest mismatch: {name}"));
            }
        }
        let json_name = format!("model/{robot}/{robot}.json");
        let model_name = format!("model/{robot}/policy.onnx");
        if !files.contains(&json_name) || !files.contains(&model_name) {
            return Err("Missing model identity".into());
        }
        let jp = crate::integrity::contained(&root, &json_name)?;
        let metadata: Value =
            serde_json::from_slice(&std::fs::read(&jp).map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())?;
        if metadata["iteration"]
            .as_u64()
            .is_none_or(|n| n == 0 || legacy_iteration.is_some_and(|expected| n != expected))
            || metadata["goal_version"] != 2
            || metadata["kp_goal_version"] != 10
            || metadata["goal_anchor"] != "reference"
            || metadata["human_interface"] != true
            || metadata["robot"]["robot"] != robot
        {
            return Err("Incompatible BlinkMorph metadata".into());
        }
        if trust.is_some() {
            // The same declared contract still has to parse its complete robot/action ABI.
            super::features::RobotProfile::from_json(&metadata)?;
        }
        let mut constants = BTreeMap::new();
        for (name, n) in CONSTANTS {
            let a: Vec<f32> = serde_json::from_value(metadata["inputs"][name].clone())
                .map_err(|e| e.to_string())?;
            if a.len() != n
                || a.iter()
                    .any(|v| !v.is_finite() || (name.ends_with("_var") && *v < 0.))
            {
                return Err(format!("Invalid constant {name}"));
            }
            constants.insert(name.into(), a);
        }
        let model_path = crate::integrity::contained(&root, &model_name)?;
        let model_sha = crate::integrity::hash(&model_path)?;
        let json_sha = crate::integrity::hash(&jp)?;
        if trust
            .is_some_and(|pins| pins.model_sha256 != model_sha || pins.metadata_sha256 != json_sha)
        {
            return Err("Pinned model or metadata digest mismatch".into());
        }
        Ok(Self {
            model_sha,
            json_sha,
            source_manifest_sha,
            root,
            robot: robot.into(),
            metadata,
            constants,
            model_path,
            files,
        })
    }
    pub fn compact_source_manifest_sha(&self) -> Option<&str> {
        self.metadata
            .pointer("/mimic_compact/source_manifest_sha256")
            .and_then(Value::as_str)
            .filter(|sha| sha.len() == 64 && sha.bytes().all(|c| c.is_ascii_hexdigit()))
    }
    pub fn is_compact(&self) -> bool {
        self.compact_source_manifest_sha().is_some()
    }
    pub fn compact_source(&self) -> Result<super::compact::Package,String> {
        let expected_sha = self
            .compact_source_manifest_sha()
            .ok_or("not_mimic_compact_package")?;
        let directory=self.metadata.pointer("/mimic_compact/source_directory").and_then(Value::as_str).ok_or("compact_source_missing")?;
        let path=crate::integrity::contained(&self.root,directory)?;
        super::compact::Package::load_with_manifest(&path, expected_sha)
    }
    pub fn verified_file(&self, name: &str) -> Result<PathBuf, String> {
        if !self.files.contains(name) {
            return Err("File absent from approved manifest".into());
        }
        crate::integrity::contained(&self.root, name)
    }
}

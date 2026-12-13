//! Unified configuration schema (`embodied.policy.runner/v2`) with backward-compatible
//! `v1` detection and integrity-checked package manifest loading.

use crate::backend::{BackendOptions, EngineKind, GraphSpec, TensorSpec};
use crate::io::JointMapper;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

pub const SCHEMA_V1: &str = "embodied.policy.runner/v1";
pub const SCHEMA_V2: &str = "embodied.policy.runner/v2";

/// Package root and pinned manifest hash.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PackageSpecV2 {
    pub root: PathBuf,
    #[serde(default = "default_manifest_name")]
    pub manifest: String,
    pub manifest_sha256: String,
}

fn default_manifest_name() -> String {
    "package_manifest.json".into()
}

/// Verified package manifest enumerating allowed relative files and their SHA256 digests.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PackageManifestV2 {
    pub schema: String,
    pub model_id: String,
    #[serde(default)]
    pub iteration: Option<u64>,
    pub files: BTreeMap<String, String>,
}

/// Loaded and integrity-verified package handle for `v2` adapters.
#[derive(Clone, Debug)]
pub struct VerifiedPackage {
    pub root: PathBuf,
    pub manifest_sha256: String,
    pub manifest: PackageManifestV2,
}

impl VerifiedPackage {
    pub fn load(spec: &PackageSpecV2) -> Result<Self, String> {
        if spec.manifest.is_empty()
            || spec.manifest_sha256.len() != 64
            || !spec
                .manifest_sha256
                .bytes()
                .all(|b| b.is_ascii_hexdigit())
        {
            return Err("invalid_package_spec_v2".into());
        }
        let root = spec.root.canonicalize().map_err(|e| e.to_string())?;
        let manifest_path = crate::integrity::contained(&root, &spec.manifest)?;
        let actual_sha = crate::integrity::hash(&manifest_path)?;
        if actual_sha != spec.manifest_sha256 {
            return Err("package_manifest_sha256_mismatch".into());
        }
        let bytes = fs::read(&manifest_path).map_err(|e| e.to_string())?;
        let manifest: PackageManifestV2 =
            serde_json::from_slice(&bytes).map_err(|e| format!("invalid_package_manifest:{e}"))?;
        if manifest.schema != "embodied.policy.package/v1" || manifest.model_id.is_empty() {
            return Err("unsupported_package_manifest_schema".into());
        }
        for (rel, sha) in &manifest.files {
            if sha.len() != 64 || !sha.bytes().all(|b| b.is_ascii_hexdigit()) {
                return Err(format!("invalid_manifest_file_sha256:{rel}"));
            }
        }
        Ok(Self {
            root,
            manifest_sha256: actual_sha,
            manifest,
        })
    }

    /// Resolve a relative file inside the package root and verify its SHA256 against the manifest.
    pub fn verified_file(&self, relative: &str) -> Result<PathBuf, String> {
        let expected = self
            .manifest
            .files
            .get(relative)
            .ok_or_else(|| format!("package_file_not_in_manifest:{relative}"))?;
        let path = crate::integrity::contained(&self.root, relative)?;
        let actual = crate::integrity::hash(&path)?;
        if actual != *expected {
            return Err(format!("package_file_sha256_mismatch:{relative}"));
        }
        Ok(path)
    }

    pub fn read_json<T: serde::de::DeserializeOwned>(&self, relative: &str) -> Result<T, String> {
        let path = self.verified_file(relative)?;
        let bytes = fs::read(&path).map_err(|e| e.to_string())?;
        serde_json::from_slice(&bytes).map_err(|e| format!("package_json_parse_failed:{relative}:{e}"))
    }
}

/// Declarative graph binding in `PolicyConfigV2`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GraphBindingConfig {
    /// Logical path prefix inside package (e.g. `"model/actor"`), or explicit path with extension.
    /// When no `.onnx`/`.rknn` extension is present, `EngineKind::artifact_extension()` is appended.
    pub artifact: String,
    pub inputs: Vec<TensorSpec>,
    pub outputs: Vec<TensorSpec>,
}

impl GraphBindingConfig {
    pub fn resolve_spec(
        &self,
        role: &str,
        package: &VerifiedPackage,
        engine: EngineKind,
    ) -> Result<GraphSpec, String> {
        let rel = if self.artifact.ends_with(".onnx") || self.artifact.ends_with(".rknn") {
            self.artifact.clone()
        } else {
            format!("{}.{}", self.artifact, engine.artifact_extension())
        };
        let artifact_path = package.verified_file(&rel)?;
        let spec = GraphSpec {
            role: role.into(),
            artifact_path,
            inputs: self.inputs.clone(),
            outputs: self.outputs.clone(),
        };
        spec.validate()?;
        Ok(spec)
    }
}

/// Algorithm-layer configuration in `RunnerConfigV2`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PolicyConfigV2 {
    pub family: String,
    pub contract: String,
    pub package: PackageSpecV2,
    /// Relative path inside the package to a `JointMapper` JSON profile.
    pub robot_profile: String,
    /// Family-specific I/O profile deserialized by the corresponding `PolicyFactory`.
    #[serde(default)]
    pub io_profile: Value,
    /// Named computation graph bindings (e.g. `actor`, `task_encoder`, `motion`, `teleop`).
    pub graphs: BTreeMap<String, GraphBindingConfig>,
}

impl PolicyConfigV2 {
    pub fn validate(&self) -> Result<(), String> {
        if self.family.is_empty()
            || self.contract.is_empty()
            || self.robot_profile.is_empty()
            || self.graphs.is_empty()
        {
            return Err("invalid_policy_config_v2".into());
        }
        Ok(())
    }

    pub fn load_robot_profile(&self, package: &VerifiedPackage) -> Result<JointMapper, String> {
        let mapper: JointMapper = package.read_json(&self.robot_profile)?;
        mapper.validate()?;
        Ok(mapper)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RuntimeConfigV2 {
    pub transport: String,
    pub endpoint: String,
    #[serde(default)]
    pub key_file: Option<PathBuf>,
    #[serde(default)]
    pub principal: Option<String>,
    #[serde(default)]
    pub hardware_profile: Option<String>,
    #[serde(default = "default_environment")]
    pub environment: String,
}

fn default_environment() -> String {
    "hardware".into()
}

impl RuntimeConfigV2 {
    pub fn validate(&self) -> Result<(), String> {
        if !["q1_v3", "bumi_unix", "offline_mock"].contains(&self.transport.as_str()) {
            return Err(format!("unsupported_runtime_transport:{}", self.transport));
        }
        if !["mock", "hardware"].contains(&self.environment.as_str()) {
            return Err(format!("unsupported_runtime_environment:{}", self.environment));
        }
        if self.endpoint.is_empty() {
            return Err("runtime_endpoint_empty".into());
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InputsConfigV2 {
    #[serde(default)]
    pub world_odometry: Option<Value>,
    #[serde(default)]
    pub pico_state: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoggingConfigV2 {
    #[serde(default)]
    pub journal: Option<PathBuf>,
}

/// Top-level `embodied.policy.runner/v2` configuration.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunnerConfigV2 {
    pub schema: String,
    pub backend: BackendOptions,
    pub policy: PolicyConfigV2,
    pub runtime: RuntimeConfigV2,
    #[serde(default)]
    pub inputs: InputsConfigV2,
    #[serde(default)]
    pub logging: LoggingConfigV2,
}

impl RunnerConfigV2 {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != SCHEMA_V2 {
            return Err(format!("unsupported_policy_runner_schema:{}", self.schema));
        }
        self.backend.validate()?;
        self.policy.validate()?;
        self.runtime.validate()?;
        Ok(())
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, String> {
        let cfg: Self = serde_json::from_slice(bytes).map_err(|e| e.to_string())?;
        cfg.validate()?;
        Ok(cfg)
    }

    pub fn from_file(path: &Path) -> Result<Self, String> {
        let bytes = fs::read(path).map_err(|e| e.to_string())?;
        Self::from_bytes(&bytes)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::TensorDtype;
    use serde_json::json;

    #[test]
    fn runner_config_v2_parses_and_validates_bfm_example() {
        let raw = json!({
            "schema": "embodied.policy.runner/v2",
            "backend": {
                "engine": "onnx_cuda",
                "threads": 2,
                "cuda_device_id": 0
            },
            "policy": {
                "family": "bfm",
                "contract": "bfm-latent-actor/v1",
                "package": {
                    "root": "/tmp/q1-bfm",
                    "manifest": "package_manifest.json",
                    "manifest_sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
                },
                "robot_profile": "robot_profile.json",
                "io_profile": {
                    "control_hz": 50,
                    "latent": { "dim": 64, "source": "static_bank", "bank_file": "skills/bank.json" }
                },
                "graphs": {
                    "actor": {
                        "artifact": "model/actor",
                        "inputs": [
                            { "name": "obs", "dtype": "f32", "shape": [1, 78] },
                            { "name": "z", "dtype": "f32", "shape": [1, 64] }
                        ],
                        "outputs": [
                            { "name": "action", "dtype": "f32", "shape": [1, 22] }
                        ]
                    }
                }
            },
            "runtime": {
                "transport": "q1_v3",
                "endpoint": "127.0.0.1:9733",
                "environment": "hardware"
            }
        });
        let cfg: RunnerConfigV2 = serde_json::from_value(raw).unwrap();
        cfg.validate().unwrap();
        assert_eq!(cfg.backend.engine, EngineKind::OnnxCuda);
        assert_eq!(cfg.policy.graphs["actor"].inputs[0].dtype, TensorDtype::F32);
    }

    #[test]
    fn runner_config_v2_rejects_unknown_transport_or_schema() {
        let mut raw = json!({
            "schema": "embodied.policy.runner/v99",
            "backend": { "engine": "rknn" },
            "policy": {
                "family": "morphmimic",
                "contract": "morphmimic/v1",
                "package": {
                    "root": "/tmp/mm",
                    "manifest_sha256": "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"
                },
                "robot_profile": "robot_profile.json",
                "graphs": {
                    "motion": {
                        "artifact": "model/motion",
                        "inputs": [{ "name": "obs", "shape": [1, 93] }],
                        "outputs": [{ "name": "action", "shape": [1, 29] }]
                    }
                }
            },
            "runtime": {
                "transport": "offline_mock",
                "endpoint": "local"
            }
        });
        assert!(serde_json::from_value::<RunnerConfigV2>(raw.clone())
            .unwrap()
            .validate()
            .is_err());

        raw["schema"] = json!("embodied.policy.runner/v2");
        raw["runtime"]["transport"] = json!("unknown_bus");
        assert!(serde_json::from_value::<RunnerConfigV2>(raw)
            .unwrap()
            .validate()
            .is_err());
    }
}

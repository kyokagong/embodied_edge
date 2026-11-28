//! Unified inference backend adapter for policy-runner.
//!
//! One policy-runner process adapts across hardware targets (CPU, CUDA GPU,
//! Rockchip RKNN NPU) through a single `InferenceGraph` entry point selected by
//! deployment configuration. Missing hardware runtimes always fail closed; a
//! CUDA or RKNN configuration never silently degrades to CPU.

pub mod onnx;
pub mod rknn;

use serde::{Deserialize, Serialize};
use std::path::PathBuf;

/// Configured execution backend for a policy graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EngineKind {
    OnnxCpu,
    OnnxCuda,
    Rknn,
}

impl EngineKind {
    pub fn parse(name: &str) -> Result<Self, String> {
        match name {
            "onnx" | "onnx_cpu" | "cpu" => Ok(Self::OnnxCpu),
            "onnx_cuda" | "cuda" => Ok(Self::OnnxCuda),
            "rknn" | "rknpu" => Ok(Self::Rknn),
            other => Err(format!("unsupported_policy_engine: {other}")),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::OnnxCpu => "onnx_cpu",
            Self::OnnxCuda => "onnx_cuda",
            Self::Rknn => "rknn",
        }
    }

    pub fn artifact_extension(self) -> &'static str {
        match self {
            Self::OnnxCpu | Self::OnnxCuda => "onnx",
            Self::Rknn => "rknn",
        }
    }
}

/// Static 1xN float32 tensor binding verified at graph load time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TensorSpec {
    pub name: String,
    pub width: usize,
}

/// Contract-verified graph artifact and expected I/O signature.
#[derive(Clone, Debug)]
pub struct GraphSpec {
    pub role: String,
    pub artifact_path: PathBuf,
    pub inputs: Vec<TensorSpec>,
    pub output: TensorSpec,
}

/// Hardware backend tuning parameters.
#[derive(Clone, Debug)]
pub struct BackendOptions {
    pub engine: EngineKind,
    pub threads: usize,
    pub intra_op_spinning: bool,
    pub cuda_device_id: i32,
    pub rknn_core_mask: u32,
}

impl BackendOptions {
    pub fn onnx_cpu(threads: usize) -> Self {
        Self {
            engine: EngineKind::OnnxCpu,
            threads,
            intra_op_spinning: false,
            cuda_device_id: 0,
            rknn_core_mask: 0,
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(1..=8).contains(&self.threads) {
            return Err("backend_threads_out_of_range".into());
        }
        if self.cuda_device_id < 0 {
            return Err("backend_cuda_device_id_invalid".into());
        }
        Ok(())
    }
}

/// Hardware-independent float32 inference graph interface.
pub trait InferenceGraph: Send {
    fn engine(&self) -> EngineKind;
    fn run(&mut self, inputs: &[(&str, &[f32])]) -> Result<Vec<f32>, String>;
}

/// Single entry point to load and validate a graph onto the configured backend.
pub fn load_graph(
    spec: &GraphSpec,
    options: &BackendOptions,
) -> Result<Box<dyn InferenceGraph>, String> {
    options.validate()?;
    if spec.inputs.is_empty() || spec.output.width == 0 {
        return Err("backend_graph_spec_invalid".into());
    }
    if !spec.artifact_path.is_file() {
        return Err(format!(
            "backend_artifact_missing:{}:{}",
            spec.role,
            spec.artifact_path.display()
        ));
    }
    match options.engine {
        EngineKind::OnnxCpu | EngineKind::OnnxCuda => {
            Ok(Box::new(onnx::OnnxGraph::load(spec, options)?))
        }
        EngineKind::Rknn => Ok(Box::new(rknn::RknnGraph::load(spec, options)?)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_kind_parses_all_supported_aliases_and_rejects_unknown() {
        assert_eq!(EngineKind::parse("onnx").unwrap(), EngineKind::OnnxCpu);
        assert_eq!(EngineKind::parse("onnx_cpu").unwrap(), EngineKind::OnnxCpu);
        assert_eq!(EngineKind::parse("cpu").unwrap(), EngineKind::OnnxCpu);
        assert_eq!(EngineKind::parse("cuda").unwrap(), EngineKind::OnnxCuda);
        assert_eq!(EngineKind::parse("onnx_cuda").unwrap(), EngineKind::OnnxCuda);
        assert_eq!(EngineKind::parse("rknn").unwrap(), EngineKind::Rknn);
        assert_eq!(EngineKind::parse("rknpu").unwrap(), EngineKind::Rknn);
        assert!(EngineKind::parse("unknown_npu").is_err());
        assert_eq!(EngineKind::OnnxCpu.artifact_extension(), "onnx");
        assert_eq!(EngineKind::OnnxCuda.artifact_extension(), "onnx");
        assert_eq!(EngineKind::Rknn.artifact_extension(), "rknn");
    }

    #[test]
    fn load_graph_fails_closed_on_missing_artifact() {
        let spec = GraphSpec {
            role: "motion".into(),
            artifact_path: PathBuf::from("/nonexistent/motion.rknn"),
            inputs: vec![TensorSpec {
                name: "obs_history".into(),
                width: 930,
            }],
            output: TensorSpec {
                name: "action_motion".into(),
                width: 29,
            },
        };
        let opts = BackendOptions {
            engine: EngineKind::Rknn,
            ..BackendOptions::onnx_cpu(2)
        };
        let err = load_graph(&spec, &opts).err().unwrap();
        assert!(err.starts_with("backend_artifact_missing:motion:"), "{err}");
    }
}

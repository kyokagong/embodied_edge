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

/// Supported element types at the inference graph boundary.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TensorDtype {
    #[default]
    F32,
    F16,
    I64,
    Bool,
}

impl TensorDtype {
    pub fn parse(name: &str) -> Result<Self, String> {
        match name {
            "f32" | "float32" | "float" => Ok(Self::F32),
            "f16" | "float16" => Ok(Self::F16),
            "i64" | "int64" => Ok(Self::I64),
            "bool" => Ok(Self::Bool),
            other => Err(format!("unsupported_tensor_dtype:{other}")),
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::F32 => "f32",
            Self::F16 => "f16",
            Self::I64 => "i64",
            Self::Bool => "bool",
        }
    }
}

/// Tensor binding verified at graph load time.
///
/// Supports arbitrary static ranks (e.g. `[1, 930]`, `[1, 10, 78]`, `[1, 1, 256]`, `[1]`).
/// A dynamic dimension (`-1`) is only permitted on the leading batch axis (index 0) and is
/// bound to `1` during single-step execution.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TensorSpec {
    pub name: String,
    #[serde(default)]
    pub dtype: TensorDtype,
    pub shape: Vec<i64>,
}

impl TensorSpec {
    pub fn f32_1xn(name: impl Into<String>, width: usize) -> Self {
        Self {
            name: name.into(),
            dtype: TensorDtype::F32,
            shape: vec![1, width as i64],
        }
    }

    pub fn f32(name: impl Into<String>, shape: Vec<i64>) -> Self {
        Self {
            name: name.into(),
            dtype: TensorDtype::F32,
            shape,
        }
    }

    pub fn i64_tensor(name: impl Into<String>, shape: Vec<i64>) -> Self {
        Self {
            name: name.into(),
            dtype: TensorDtype::I64,
            shape,
        }
    }

    pub fn bool_tensor(name: impl Into<String>, shape: Vec<i64>) -> Self {
        Self {
            name: name.into(),
            dtype: TensorDtype::Bool,
            shape,
        }
    }

    /// Resolve the concrete runtime shape (binding leading `-1` batch axis to `1`).
    pub fn resolved_shape(&self) -> Result<Vec<usize>, String> {
        if self.name.is_empty() || self.shape.is_empty() {
            return Err(format!("invalid_tensor_spec:{}", self.name));
        }
        let mut out = Vec::with_capacity(self.shape.len());
        for (idx, &dim) in self.shape.iter().enumerate() {
            if idx == 0 && dim < 0 {
                out.push(1);
            } else if dim > 0 {
                out.push(usize::try_from(dim).map_err(|_| format!("invalid_tensor_dim:{}", self.name))?);
            } else {
                return Err(format!("invalid_tensor_dim:{}:axis={idx}", self.name));
            }
        }
        Ok(out)
    }

    /// Total number of scalar elements for a single batch=1 step.
    pub fn num_elements(&self) -> Result<usize, String> {
        let shape = self.resolved_shape()?;
        shape
            .into_iter()
            .try_fold(1usize, |acc, d| acc.checked_mul(d))
            .ok_or_else(|| format!("tensor_elements_overflow:{}", self.name))
    }

    /// Check whether an actual model graph shape matches this specification.
    pub fn matches_actual_shape(&self, actual: &[i64]) -> bool {
        if actual.len() != self.shape.len() {
            return false;
        }
        actual.iter().zip(&self.shape).enumerate().all(|(idx, (a, e))| {
            if idx == 0 && (*e == 1 || *e < 0) && (*a == 1 || *a < 0) {
                true
            } else {
                *a == *e
            }
        })
    }
}

/// Contract-verified graph artifact and expected multi-input / multi-output signature.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GraphSpec {
    pub role: String,
    pub artifact_path: PathBuf,
    pub inputs: Vec<TensorSpec>,
    pub outputs: Vec<TensorSpec>,
}

impl GraphSpec {
    pub fn validate(&self) -> Result<(), String> {
        if self.role.is_empty() || self.inputs.is_empty() || self.outputs.is_empty() {
            return Err("backend_graph_spec_invalid".into());
        }
        let mut in_names = std::collections::HashSet::new();
        for spec in &self.inputs {
            spec.num_elements()?;
            if !in_names.insert(spec.name.as_str()) {
                return Err(format!("backend_duplicate_input_spec:{}", spec.name));
            }
        }
        let mut out_names = std::collections::HashSet::new();
        for spec in &self.outputs {
            spec.num_elements()?;
            if !out_names.insert(spec.name.as_str()) {
                return Err(format!("backend_duplicate_output_spec:{}", spec.name));
            }
        }
        Ok(())
    }
}

/// Borrowed input tensor slice passed into `InferenceGraph::run_tensors`.
#[derive(Clone, Copy, Debug)]
pub enum TensorView<'a> {
    F32(&'a [f32]),
    I64(&'a [i64]),
    Bool(&'a [bool]),
}

impl<'a> TensorView<'a> {
    pub fn dtype(&self) -> TensorDtype {
        match self {
            Self::F32(_) => TensorDtype::F32,
            Self::I64(_) => TensorDtype::I64,
            Self::Bool(_) => TensorDtype::Bool,
        }
    }

    pub fn len(&self) -> usize {
        match self {
            Self::F32(s) => s.len(),
            Self::I64(s) => s.len(),
            Self::Bool(s) => s.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Owned output tensor returned by `InferenceGraph::run_tensors`.
#[derive(Clone, Debug, PartialEq)]
pub enum TensorBuf {
    F32(Vec<f32>),
    I64(Vec<i64>),
    Bool(Vec<bool>),
}

impl TensorBuf {
    pub fn dtype(&self) -> TensorDtype {
        match self {
            Self::F32(_) => TensorDtype::F32,
            Self::I64(_) => TensorDtype::I64,
            Self::Bool(_) => TensorDtype::Bool,
        }
    }

    pub fn len(&self) -> usize {
        match self {
            Self::F32(v) => v.len(),
            Self::I64(v) => v.len(),
            Self::Bool(v) => v.len(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn as_f32(&self) -> Result<&[f32], String> {
        match self {
            Self::F32(v) => Ok(v.as_slice()),
            other => Err(format!("tensor_dtype_mismatch:expected=f32:actual={}", other.dtype().as_str())),
        }
    }

    pub fn into_f32(self) -> Result<Vec<f32>, String> {
        match self {
            Self::F32(v) => Ok(v),
            other => Err(format!("tensor_dtype_mismatch:expected=f32:actual={}", other.dtype().as_str())),
        }
    }

    pub fn as_i64(&self) -> Result<&[i64], String> {
        match self {
            Self::I64(v) => Ok(v.as_slice()),
            other => Err(format!("tensor_dtype_mismatch:expected=i64:actual={}", other.dtype().as_str())),
        }
    }

    pub fn as_bool(&self) -> Result<&[bool], String> {
        match self {
            Self::Bool(v) => Ok(v.as_slice()),
            other => Err(format!("tensor_dtype_mismatch:expected=bool:actual={}", other.dtype().as_str())),
        }
    }
}

/// Hardware backend tuning parameters.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BackendOptions {
    pub engine: EngineKind,
    #[serde(default = "default_threads")]
    pub threads: usize,
    #[serde(default)]
    pub intra_op_spinning: bool,
    #[serde(default)]
    pub cuda_device_id: i32,
    #[serde(default)]
    pub rknn_core_mask: u32,
}

fn default_threads() -> usize {
    2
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

/// Hardware-independent multi-input, multi-output inference graph interface.
pub trait InferenceGraph: Send {
    fn engine(&self) -> EngineKind;
    fn spec(&self) -> &GraphSpec;

    /// Execute the graph with named typed inputs and return named typed outputs
    /// in the order declared by `spec().outputs`.
    fn run_tensors(
        &mut self,
        inputs: &[(&str, TensorView<'_>)],
    ) -> Result<Vec<(String, TensorBuf)>, String>;

    /// Convenience helper for single-output float32 graphs.
    fn run(&mut self, inputs: &[(&str, &[f32])]) -> Result<Vec<f32>, String> {
        if self.spec().outputs.len() != 1 {
            return Err("backend_run_requires_single_output_graph".into());
        }
        let views: Vec<(&str, TensorView<'_>)> = inputs
            .iter()
            .map(|(name, data)| (*name, TensorView::F32(data)))
            .collect();
        let mut outputs = self.run_tensors(&views)?;
        let (_, buf) = outputs
            .pop()
            .ok_or_else(|| "backend_missing_output".to_string())?;
        buf.into_f32()
    }
}

/// Single entry point to load and validate a graph onto the configured backend.
pub fn load_graph(
    spec: &GraphSpec,
    options: &BackendOptions,
) -> Result<Box<dyn InferenceGraph>, String> {
    options.validate()?;
    spec.validate()?;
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
    fn tensor_spec_resolves_multidim_and_dynamic_batch_shapes() {
        let seq = TensorSpec::f32("obs_history", vec![-1, 10, 78]);
        assert_eq!(seq.resolved_shape().unwrap(), vec![1, 10, 78]);
        assert_eq!(seq.num_elements().unwrap(), 780);
        assert!(seq.matches_actual_shape(&[1, 10, 78]));
        assert!(seq.matches_actual_shape(&[-1, 10, 78]));
        assert!(!seq.matches_actual_shape(&[1, 10, 79]));

        let bad_inner_dyn = TensorSpec::f32("bad", vec![1, -1, 78]);
        assert!(bad_inner_dyn.resolved_shape().is_err());
    }

    #[test]
    fn load_graph_fails_closed_on_missing_artifact() {
        let spec = GraphSpec {
            role: "motion".into(),
            artifact_path: PathBuf::from("/nonexistent/motion.rknn"),
            inputs: vec![TensorSpec::f32_1xn("obs_history", 930)],
            outputs: vec![TensorSpec::f32_1xn("action_motion", 29)],
        };
        let opts = BackendOptions {
            engine: EngineKind::Rknn,
            ..BackendOptions::onnx_cpu(2)
        };
        let err = load_graph(&spec, &opts).err().unwrap();
        assert!(err.starts_with("backend_artifact_missing:motion:"), "{err}");
    }

    #[test]
    fn graph_spec_rejects_duplicate_io_names_and_empty_outputs() {
        let dup = GraphSpec {
            role: "actor".into(),
            artifact_path: PathBuf::from("/tmp/a.onnx"),
            inputs: vec![
                TensorSpec::f32_1xn("obs", 10),
                TensorSpec::f32_1xn("obs", 10),
            ],
            outputs: vec![TensorSpec::f32_1xn("action", 4)],
        };
        assert!(dup.validate().is_err());

        let empty_out = GraphSpec {
            role: "actor".into(),
            artifact_path: PathBuf::from("/tmp/a.onnx"),
            inputs: vec![TensorSpec::f32_1xn("obs", 10)],
            outputs: vec![],
        };
        assert!(empty_out.validate().is_err());
    }
}

//! ONNX Runtime backend adapter supporting both CPU and CUDA execution providers.

use super::{
    BackendOptions, EngineKind, GraphSpec, InferenceGraph, TensorBuf, TensorDtype, TensorSpec,
    TensorView,
};
use ort::{
    execution_providers::{CUDAExecutionProvider, ExecutionProvider},
    session::Session,
    tensor::TensorElementType,
    value::{TensorRef, ValueType},
};
use std::path::Path;

struct BoundTensor {
    name: String,
    dtype: TensorDtype,
    resolved_shape: Vec<usize>,
    num_elements: usize,
}

pub struct OnnxGraph {
    engine: EngineKind,
    spec: GraphSpec,
    session: Session,
    inputs: Vec<BoundTensor>,
    outputs: Vec<BoundTensor>,
}

fn map_ort_dtype(ty: TensorElementType) -> Option<TensorDtype> {
    match ty {
        TensorElementType::Float32 => Some(TensorDtype::F32),
        TensorElementType::Float16 => Some(TensorDtype::F16),
        TensorElementType::Int64 => Some(TensorDtype::I64),
        TensorElementType::Bool => Some(TensorDtype::Bool),
        _ => None,
    }
}

fn check_tensor_type(actual: &ValueType, expected: &TensorSpec) -> bool {
    match actual {
        ValueType::Tensor { ty, shape, .. } => {
            map_ort_dtype(*ty) == Some(expected.dtype) && expected.matches_actual_shape(shape)
        }
        _ => false,
    }
}

fn bind_tensor(spec: &TensorSpec) -> Result<BoundTensor, String> {
    if spec.dtype == TensorDtype::F16 {
        return Err(format!("onnx_f16_io_not_supported_directly:{}", spec.name));
    }
    let resolved_shape = spec.resolved_shape()?;
    let num_elements = spec.num_elements()?;
    Ok(BoundTensor {
        name: spec.name.clone(),
        dtype: spec.dtype,
        resolved_shape,
        num_elements,
    })
}

/// Build an ONNX Runtime session for CPU or CUDA execution, failing closed if CUDA is requested
/// and unavailable.
pub fn build_session(
    artifact_path: &Path,
    role: &str,
    options: &BackendOptions,
) -> Result<Session, String> {
    options.validate()?;
    if !matches!(options.engine, EngineKind::OnnxCpu | EngineKind::OnnxCuda) {
        return Err(format!(
            "onnx_backend_unsupported_engine:{}",
            options.engine.as_str()
        ));
    }

    let mut builder = Session::builder()
        .map_err(|e| e.to_string())?
        .with_intra_threads(options.threads)
        .map_err(|e| e.to_string())?
        .with_inter_threads(1)
        .map_err(|e| e.to_string())?
        .with_intra_op_spinning(options.intra_op_spinning)
        .map_err(|e| e.to_string())?
        .with_inter_op_spinning(false)
        .map_err(|e| e.to_string())?;

    if options.engine == EngineKind::OnnxCuda {
        let cuda = CUDAExecutionProvider::default().with_device_id(options.cuda_device_id);
        if !cuda.is_available().unwrap_or(false) {
            return Err(format!(
                "cuda_execution_provider_unavailable:device={}",
                options.cuda_device_id
            ));
        }
        builder = builder
            .with_execution_providers([cuda.build().error_on_failure()])
            .map_err(|e| format!("cuda_execution_provider_init_failed:{e}"))?;
    }

    builder
        .commit_from_file(artifact_path)
        .map_err(|e| format!("onnx_load_failed:{role}:{e}"))
}

impl OnnxGraph {
    pub fn load(spec: &GraphSpec, options: &BackendOptions) -> Result<Self, String> {
        spec.validate()?;
        let session = build_session(&spec.artifact_path, &spec.role, options)?;

        if session.inputs.len() != spec.inputs.len() || session.outputs.len() != spec.outputs.len()
        {
            return Err(format!(
                "graph_arity_mismatch:{}:expected_in={}:actual_in={}:expected_out={}:actual_out={}",
                spec.role,
                spec.inputs.len(),
                session.inputs.len(),
                spec.outputs.len(),
                session.outputs.len()
            ));
        }

        let mut inputs = Vec::with_capacity(spec.inputs.len());
        for expected in &spec.inputs {
            let actual = session
                .inputs
                .iter()
                .find(|i| i.name == expected.name)
                .ok_or_else(|| format!("graph_input_missing:{}:{}", spec.role, expected.name))?;
            if !check_tensor_type(&actual.input_type, expected) {
                return Err(format!(
                    "graph_input_type_or_shape_mismatch:{}:{}",
                    spec.role, expected.name
                ));
            }
            inputs.push(bind_tensor(expected)?);
        }

        let mut outputs = Vec::with_capacity(spec.outputs.len());
        for expected in &spec.outputs {
            let actual = session
                .outputs
                .iter()
                .find(|o| o.name == expected.name)
                .ok_or_else(|| format!("graph_output_missing:{}:{}", spec.role, expected.name))?;
            if !check_tensor_type(&actual.output_type, expected) {
                return Err(format!(
                    "graph_output_type_or_shape_mismatch:{}:{}",
                    spec.role, expected.name
                ));
            }
            outputs.push(bind_tensor(expected)?);
        }

        Ok(Self {
            engine: options.engine,
            spec: spec.clone(),
            session,
            inputs,
            outputs,
        })
    }
}

impl InferenceGraph for OnnxGraph {
    fn engine(&self) -> EngineKind {
        self.engine
    }

    fn spec(&self) -> &GraphSpec {
        &self.spec
    }

    fn run_tensors(
        &mut self,
        inputs: &[(&str, TensorView<'_>)],
    ) -> Result<Vec<(String, TensorBuf)>, String> {
        if inputs.len() != self.inputs.len() {
            return Err("backend_input_count_mismatch".into());
        }
        let mut values: Vec<(String, ort::session::SessionInputValue<'_>)> =
            Vec::with_capacity(inputs.len());
        for expected in &self.inputs {
            let (_, view) = inputs
                .iter()
                .find(|(name, _)| *name == expected.name.as_str())
                .ok_or_else(|| format!("backend_input_missing:{}", expected.name))?;
            if view.dtype() != expected.dtype {
                return Err(format!(
                    "backend_input_dtype_mismatch:{}:expected={}:actual={}",
                    expected.name,
                    expected.dtype.as_str(),
                    view.dtype().as_str()
                ));
            }
            if view.len() != expected.num_elements {
                return Err(format!(
                    "backend_input_width_mismatch:{}:expected={}:actual={}",
                    expected.name,
                    expected.num_elements,
                    view.len()
                ));
            }
            let input_val: ort::session::SessionInputValue<'_> = match *view {
                TensorView::F32(data) => {
                    if data.iter().any(|v| !v.is_finite()) {
                        return Err(format!("backend_input_non_finite:{}", expected.name));
                    }
                    let arr = ndarray::ArrayViewD::from_shape(expected.resolved_shape.as_slice(), data)
                        .map_err(|e| e.to_string())?;
                    TensorRef::from_array_view(arr)
                        .map_err(|e| e.to_string())?
                        .into()
                }
                TensorView::I64(data) => {
                    let arr = ndarray::ArrayViewD::from_shape(expected.resolved_shape.as_slice(), data)
                        .map_err(|e| e.to_string())?;
                    TensorRef::from_array_view(arr)
                        .map_err(|e| e.to_string())?
                        .into()
                }
                TensorView::Bool(data) => {
                    let arr = ndarray::ArrayViewD::from_shape(expected.resolved_shape.as_slice(), data)
                        .map_err(|e| e.to_string())?;
                    TensorRef::from_array_view(arr)
                        .map_err(|e| e.to_string())?
                        .into()
                }
            };
            values.push((expected.name.clone(), input_val));
        }

        let result = self.session.run(values).map_err(|e| e.to_string())?;
        let mut out_vec = Vec::with_capacity(self.outputs.len());
        for expected in &self.outputs {
            let expected_i64_shape: Vec<i64> =
                expected.resolved_shape.iter().map(|&d| d as i64).collect();
            let buf = match expected.dtype {
                TensorDtype::F32 => {
                    let (shape, data) = result[expected.name.as_str()]
                        .try_extract_tensor::<f32>()
                        .map_err(|e| e.to_string())?;
                    if shape.as_ref() != expected_i64_shape.as_slice()
                        || data.len() != expected.num_elements
                        || data.iter().any(|x| !x.is_finite())
                    {
                        return Err(format!("invalid_policy_output:{}", expected.name));
                    }
                    TensorBuf::F32(data.to_vec())
                }
                TensorDtype::I64 => {
                    let (shape, data) = result[expected.name.as_str()]
                        .try_extract_tensor::<i64>()
                        .map_err(|e| e.to_string())?;
                    if shape.as_ref() != expected_i64_shape.as_slice()
                        || data.len() != expected.num_elements
                    {
                        return Err(format!("invalid_policy_output:{}", expected.name));
                    }
                    TensorBuf::I64(data.to_vec())
                }
                TensorDtype::Bool => {
                    let (shape, data) = result[expected.name.as_str()]
                        .try_extract_tensor::<bool>()
                        .map_err(|e| e.to_string())?;
                    if shape.as_ref() != expected_i64_shape.as_slice()
                        || data.len() != expected.num_elements
                    {
                        return Err(format!("invalid_policy_output:{}", expected.name));
                    }
                    TensorBuf::Bool(data.to_vec())
                }
                TensorDtype::F16 => {
                    return Err(format!("onnx_f16_io_not_supported_directly:{}", expected.name));
                }
            };
            out_vec.push((expected.name.clone(), buf));
        }
        Ok(out_vec)
    }
}

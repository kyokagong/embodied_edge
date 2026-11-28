//! ONNX Runtime backend adapter supporting both CPU and CUDA execution providers.

use super::{BackendOptions, EngineKind, GraphSpec, InferenceGraph};
use ort::{
    execution_providers::{CUDAExecutionProvider, ExecutionProvider},
    session::Session,
    tensor::TensorElementType,
    value::{TensorRef, ValueType},
};
use std::path::Path;

pub struct OnnxGraph {
    engine: EngineKind,
    session: Session,
    input_names: Vec<(String, usize)>,
    output_name: String,
    output_width: usize,
}

fn check_f32_1xn(ty: &ValueType, width: usize) -> bool {
    match ty {
        ValueType::Tensor {
            ty: TensorElementType::Float32,
            shape,
            ..
        } => {
            shape.len() == 2
                && (shape[0] == 1 || shape[0] < 0)
                && shape[1] == width as i64
        }
        _ => false,
    }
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
        let session = build_session(&spec.artifact_path, &spec.role, options)?;

        if session.inputs.len() != spec.inputs.len() || session.outputs.len() != 1 {
            return Err("compact_graph_arity_mismatch".into());
        }
        let mut input_names = Vec::with_capacity(spec.inputs.len());
        for expected in &spec.inputs {
            let actual = session
                .inputs
                .iter()
                .find(|i| i.name == expected.name)
                .ok_or("compact_input_missing")?;
            if !check_f32_1xn(&actual.input_type, expected.width) {
                return Err(format!("compact_input_shape_mismatch:{}", expected.name));
            }
            input_names.push((expected.name.clone(), expected.width));
        }
        if session.outputs[0].name != spec.output.name
            || !check_f32_1xn(&session.outputs[0].output_type, spec.output.width)
        {
            return Err("compact_output_mismatch".into());
        }

        Ok(Self {
            engine: options.engine,
            session,
            input_names,
            output_name: spec.output.name.clone(),
            output_width: spec.output.width,
        })
    }
}

impl InferenceGraph for OnnxGraph {
    fn engine(&self) -> EngineKind {
        self.engine
    }

    fn run(&mut self, inputs: &[(&str, &[f32])]) -> Result<Vec<f32>, String> {
        if inputs.len() != self.input_names.len() {
            return Err("backend_input_count_mismatch".into());
        }
        let mut values: Vec<(String, ort::session::SessionInputValue<'_>)> =
            Vec::with_capacity(inputs.len());
        for (expected_name, expected_width) in &self.input_names {
            let (_, data) = inputs
                .iter()
                .find(|(name, _)| *name == expected_name.as_str())
                .ok_or_else(|| format!("backend_input_missing:{expected_name}"))?;
            if data.len() != *expected_width {
                return Err(format!("backend_input_width_mismatch:{expected_name}"));
            }
            values.push((
                expected_name.clone(),
                TensorRef::from_array_view(([1usize, data.len()], *data))
                    .map_err(|e| e.to_string())?
                    .into(),
            ));
        }
        let result = self.session.run(values).map_err(|e| e.to_string())?;
        let (shape, output) = result[self.output_name.as_str()]
            .try_extract_tensor::<f32>()
            .map_err(|e| e.to_string())?;
        if shape.as_ref() != [1, self.output_width as i64]
            || output.iter().any(|x| !x.is_finite())
        {
            return Err("Invalid policy output".into());
        }
        Ok(output.to_vec())
    }
}

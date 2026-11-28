use super::package::{Package, CONSTANTS};
use ort::{
    session::{Session,RunOptions,run_options::OutputSelector},
    tensor::TensorElementType,
    value::{Tensor, ValueType},
};
use std::collections::BTreeMap;
#[derive(Clone, Copy, Debug)]
pub enum Mode {
    Motion,
    HumanH1,
}
#[derive(Clone)]
pub struct Input {
    pub history: Vec<f32>,
    pub motion: Vec<f32>,
    pub human: Vec<f32>,
    pub heading: Vec<f32>,
    pub points: [bool; 24],
    pub frames: [bool; 10],
    pub heading_valid: bool,
}
impl Input {
    pub fn validate(&self) -> Result<(), String> {
        for (a, n) in [
            (&self.history, 930),
            (&self.motion, 670),
            (&self.human, 2160),
            (&self.heading, 60),
        ] {
            if a.len() != n || a.iter().any(|v| !v.is_finite()) {
                return Err("Invalid BlinkMorph input".into());
            }
        }
        Ok(())
    }
}
pub struct Model {
    session: Option<Session>,
    split: Option<super::split::Models>,
    constants: BTreeMap<String, Vec<f32>>,
    compact: Option<super::compact::Models>,
}
pub(super) fn check(t: &ValueType, shape: &[i64], boolean: bool) -> bool {
    match t {
        ValueType::Tensor {
            ty, shape: actual, ..
        } => {
            *ty == if boolean {
                TensorElementType::Bool
            } else {
                TensorElementType::Float32
            } && actual.len() == shape.len()
                && actual
                    .iter()
                    .zip(shape)
                    .all(|(a, b)| *a == *b || (*b == 1 && *a < 0))
        }
        _ => false,
    }
}
impl Model {
    pub fn requires_ref_feedback(&self)->bool { self.compact.is_some() }
    pub fn load(p: &Package, threads: usize) -> Result<Self, String> {
        if p.is_compact() {return Self::load_compact(&p.compact_source()?,threads);}
        if !(1..=4).contains(&threads) {
            return Err("threads must be 1..4".into());
        }
        if crate::integrity::hash(&p.model_path)? != p.model_sha {
            return Err("Model changed after validation".into());
        }
        let session = Session::builder()
            .map_err(|e| e.to_string())?
            .with_intra_threads(threads)
            .map_err(|e| e.to_string())?
            .with_inter_threads(1)
            .map_err(|e| e.to_string())?
            .with_intra_op_spinning(false)
            .map_err(|e| e.to_string())?
            .with_inter_op_spinning(false)
            .map_err(|e| e.to_string())?
            .commit_from_file(&p.model_path)
            .map_err(|e| e.to_string())?;
        let mut sig: Vec<(&str, Vec<i64>, bool)> = vec![
            ("obs_history", vec![1, 930], false),
            ("goal_motion", vec![1, 670], false),
            ("goal_human", vec![1, 2160], false),
            ("human_heading", vec![1, 60], false),
            ("human_point_mask", vec![1, 24], true),
            ("human_frame_mask", vec![1, 10], true),
            ("human_heading_mask", vec![1], true),
        ];
        sig.extend(
            CONSTANTS
                .iter()
                .map(|(name, n)| (*name, vec![*n as i64], false)),
        );
        if session.inputs.len() != 16 || session.outputs.len() != 2 {
            return Err("Unexpected graph input/output count".into());
        }
        for (name, shape, b) in sig {
            let i = session
                .inputs
                .iter()
                .find(|i| i.name == name)
                .ok_or("Missing named graph input")?;
            if !check(&i.input_type, &shape, b) {
                return Err(format!("Graph ABI mismatch: {name}"));
            }
        }
        for name in ["action_motion", "action_human"] {
            let o = session
                .outputs
                .iter()
                .find(|o| o.name == name)
                .ok_or("Missing named graph output")?;
            if !check(&o.output_type, &[1, 29], false) {
                return Err("Output ABI mismatch".into());
            }
        }
        Ok(Self {
            session: Some(session),
            split: None,
            compact: None,
            constants: p.constants.clone(),
        })
    }
    pub fn load_split(p: &Package, threads: usize, config: Option<&super::split::Config>) -> Result<Self, String> {
        Self::load_with_backend(p, &crate::backend::BackendOptions::onnx_cpu(threads), config)
    }

    pub fn load_with_backend(
        p: &Package,
        options: &crate::backend::BackendOptions,
        config: Option<&super::split::Config>,
    ) -> Result<Self, String> {
        if p.is_compact() {
            return Self::load_compact_with_backend(&p.compact_source()?, options);
        }
        if options.engine != crate::backend::EngineKind::OnnxCpu {
            return Err(format!(
                "legacy_blinkmorph_model_requires_onnx_cpu:{}",
                options.engine.as_str()
            ));
        }
        if let Some(config) = config {
            if !(1..=4).contains(&options.threads) {
                return Err("threads must be 1..4".into());
            }
            return Ok(Self {
                session: None,
                split: Some(super::split::Models::load(config, p, options.threads)?),
                compact: None,
                constants: p.constants.clone(),
            });
        }
        Self::load(p, options.threads)
    }

    pub fn load_compact(package: &super::compact::Package, threads: usize) -> Result<Self,String> {
        Self::load_compact_with_backend(package, &crate::backend::BackendOptions::onnx_cpu(threads))
    }

    pub fn load_compact_with_backend(
        package: &super::compact::Package,
        options: &crate::backend::BackendOptions,
    ) -> Result<Self, String> {
        Ok(Self {
            session: None,
            split: None,
            constants: BTreeMap::new(),
            compact: Some(super::compact::Models::load_with_backend(package, options)?),
        })
    }

    pub fn human_loaded(&self) -> bool {
        self.compact
            .as_ref()
            .is_none_or(|c| c.identity["human_h1_loaded"].as_bool().unwrap_or(true))
    }
    pub fn human_horizon(&self) -> usize {
        self.compact
            .as_ref()
            .map_or(1, |c| c.human_horizon())
    }
    pub fn infer_with_ref_feedback(&mut self,input:&Input,mode:Mode,feedback:&[f32;160])->Result<[f32;29],String> {
        if let Some(compact)=&mut self.compact { return compact.infer(input,mode,feedback); }
        self.infer(input,mode)
    }
    pub fn identity(&self) -> serde_json::Value {
        if let Some(compact)=&self.compact { return compact.identity.clone(); }
        self.split.as_ref().map(|s| s.identity.clone()).unwrap_or(serde_json::Value::Null)
    }
    pub fn infer(&mut self, input: &Input, mode: Mode) -> Result<[f32; 29], String> {
        if self.compact.is_some() { return Err("mimic_compact_requires_dynamic_ref_feedback".into()); }
        input.validate()?;
        if matches!(mode, Mode::HumanH1)
            && (input.points != std::array::from_fn(|i| [0, 7, 8, 20, 21].contains(&i))
                || input.frames != std::array::from_fn(|i| i == 0)
                || !input.heading_valid)
        {
            return Err("human_h1 requires all five points and H1 heading".into());
        }
        let mut values: Vec<(String, ort::session::SessionInputValue<'static>)> = Vec::new();
        for (name, a, n) in [
            ("obs_history", &input.history, 930),
            ("goal_motion", &input.motion, 670),
            ("goal_human", &input.human, 2160),
            ("human_heading", &input.heading, 60),
        ] {
            values.push((
                name.into(),
                Tensor::from_array(([1usize, n], a.clone()))
                    .map_err(|e| e.to_string())?
                    .into(),
            ));
        }
        for (name, _) in CONSTANTS {
            let a = &self.constants[name];
            values.push((
                name.into(),
                Tensor::from_array(([a.len()], a.clone()))
                    .map_err(|e| e.to_string())?
                    .into(),
            ));
        }
        values.push((
            "human_point_mask".into(),
            Tensor::from_array(([1usize, 24], input.points.to_vec()))
                .map_err(|e| e.to_string())?
                .into(),
        ));
        values.push((
            "human_frame_mask".into(),
            Tensor::from_array(([1usize, 10], input.frames.to_vec()))
                .map_err(|e| e.to_string())?
                .into(),
        ));
        values.push((
            "human_heading_mask".into(),
            Tensor::from_array(([1usize], vec![input.heading_valid]))
                .map_err(|e| e.to_string())?
                .into(),
        ));
        let name = match mode {
            Mode::Motion => "action_motion",
            Mode::HumanH1 => "action_human",
        };
        let session = if let Some(split) = &mut self.split { split.session(mode) } else { self.session.as_mut().ok_or("model_session_missing")? };
        values.retain(|(name,_)| session.inputs.iter().any(|i| &i.name == name));
        let options=RunOptions::new().map_err(|e|e.to_string())?.with_outputs(OutputSelector::no_default().with(name));
        let out = session.run_with_options(values,&options).map_err(|e| e.to_string())?;
        let (shape, a) = out[name]
            .try_extract_tensor::<f32>()
            .map_err(|e| e.to_string())?;
        if shape.as_ref() != [1, 29] || a.iter().any(|v| !v.is_finite()) {
            return Err("Invalid policy output".into());
        }
        Ok(std::array::from_fn(|i| a[i]))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn masked_nan_is_rejected() {
        let mut i = Input {
            history: vec![0.; 930],
            motion: vec![0.; 670],
            human: vec![0.; 2160],
            heading: vec![0.; 60],
            points: [false; 24],
            frames: [false; 10],
            heading_valid: false,
        };
        assert!(i.validate().is_ok());
        i.human[2159] = f32::NAN;
        assert!(i.validate().is_err());
    }
}

//! Mimic compact graphs. Dynamic world feedback is required; never invent it.
use super::model::{Input, Mode};
use crate::backend::{load_graph, BackendOptions, EngineKind, GraphSpec, InferenceGraph, TensorSpec};
use serde_json::Value;
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

pub const SOURCE_MANIFEST: &str =
    "edfa919f89c32d277937ef1f3036aef0a959dca653ab7145049338b0b44a06c8";
pub const EFFECTORS: [&str; 4] = [
    "left_ankle_roll_link",
    "right_ankle_roll_link",
    "left_wrist_yaw_link",
    "right_wrist_yaw_link",
];

pub struct Package {
    pub root: PathBuf,
    pub manifest_sha: String,
    pub metadata: Value,
    pub files: BTreeMap<String, String>,
}
impl Package {
    pub fn load(root: &Path) -> Result<Self, String> {
        Self::load_with_manifest(root, SOURCE_MANIFEST)
    }
    pub fn load_with_manifest(root: &Path, expected_manifest: &str) -> Result<Self, String> {
        let root = root.canonicalize().map_err(|e| e.to_string())?;
        let manifest_sha = crate::integrity::hash(&root.join("SHA256SUMS_ALL"))?;
        if manifest_sha != expected_manifest {
            return Err("mimic_compact_source_manifest_mismatch".into());
        }
        let manifest =
            std::fs::read_to_string(root.join("SHA256SUMS_ALL")).map_err(|e| e.to_string())?;
        let mut files = BTreeMap::new();
        for line in manifest.lines() {
            let (sha, name) = line.split_once(' ').ok_or("invalid_compact_manifest")?;
            let name = name.trim().trim_start_matches('*').trim_start_matches("./");
            if sha.len() != 64
                || !sha.bytes().all(|c| c.is_ascii_hexdigit())
                || Path::new(name)
                    .components()
                    .any(|c| !matches!(c, std::path::Component::Normal(_)))
                || files.insert(name.to_owned(), sha.to_owned()).is_some()
            {
                return Err("invalid_compact_manifest".into());
            }
        }
        let mut package = Self {
            root,
            manifest_sha,
            metadata: Value::Null,
            files,
        };
        package.metadata = package.json("model/q1/metadata.json")?;
        let m = &package.metadata;
        let iteration = m["iteration"].as_u64().filter(|&v| v > 0);
        if m["robot"] != "q1"
            || iteration.is_none()
            || m["control_hz"] != 50
            || m["goal_version"] != 2
            || m["goal_anchor"] != "reference"
            || m["history_length"] != 10
            || m["history_order"] != "oldest first"
        {
            return Err("mimic_compact_metadata_contract_mismatch".into());
        }
        let c = &m["ref_feedback_contract"];
        let ref_version = c["version"].as_u64();
        if !matches!(ref_version, Some(1 | 2))
            || c["reference_frame"] != "fixed_episode_world"
            || c["reference_clock"] != "current_physics_frame"
            || c["position_error_frame"] != "current_pelvis"
            || c["rotation_error_frame"] != "current_end_effector"
            || c["body_order"] != serde_json::json!(EFFECTORS)
            || c["offsets_ms"] != serde_json::json!([0, 20, 40, 60])
            || c["layout"] != "4x4x9_errors_then_4x4_validity"
        {
            return Err("mimic_compact_feedback_contract_mismatch".into());
        }
        for path in [
            "model/q1/motion.onnx",
            "model/q1/verification/inputs.npz",
        ] {
            package.file(path)?;
        }
        if package.files.contains_key("model/q1/human_h1.onnx") {
            package.file("model/q1/human_h1.onnx")?;
        } else if package.files.contains_key("model/q1/human_h10.onnx") {
            package.file("model/q1/human_h10.onnx")?;
        } else {
            return Err("compact_file_not_in_manifest".into());
        }
        if package.files.contains_key("model/q1/motion.rknn") {
            package.file("model/q1/motion.rknn")?;
        }
        if package.files.contains_key("model/q1/human_h1.rknn") {
            package.file("model/q1/human_h1.rknn")?;
        }
        if package.files.contains_key("model/q1/human_h10.rknn") {
            package.file("model/q1/human_h10.rknn")?;
        }
        let catalog = package.json("references/catalog.json")?;
        let rows = catalog["clips"]
            .as_array()
            .ok_or("compact_catalog_missing")?;
        let q1: Vec<_> = rows.iter().filter(|v| v["robot"] == "q1").collect();
        let cat_iter = catalog["model_iteration"].as_u64().filter(|&v| v > 0);
        if q1.len() < 7 || cat_iter.is_none() {
            return Err("compact_q1_reference_set_mismatch".into());
        }
        for row in q1 {
            if row["fps"] != 50 {
                return Err("compact_reference_rate_mismatch".into());
            }
            for (key, hash) in [
                ("file", "sha256"),
                ("human_file", "human_sha256"),
                ("five_file", "five_sha256"),
            ] {
                if let Some(name) = row[key].as_str() {
                    let path = package.file(name)?;
                    if crate::integrity::hash(&path)?
                        != row[hash].as_str().ok_or("compact_reference_hash_missing")?
                    {
                        return Err("compact_reference_hash_mismatch".into());
                    }
                }
            }
        }
        package.file("references/recovery_windows.json")?;
        Ok(package)
    }
    pub fn file(&self, name: &str) -> Result<PathBuf, String> {
        let expected = self.files.get(name).ok_or("compact_file_not_in_manifest")?;
        let path = crate::integrity::contained(&self.root, name)?;
        if crate::integrity::hash(&path)? != *expected {
            return Err(format!("compact_file_hash_mismatch:{name}"));
        }
        Ok(path)
    }
    fn json(&self, name: &str) -> Result<Value, String> {
        serde_json::from_slice(&std::fs::read(self.file(name)?).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())
    }
}

pub struct Models {
    motion: Box<dyn InferenceGraph>,
    human: Option<Box<dyn InferenceGraph>>,
    human_horizon: usize,
    missing: [bool; 29],
    pub identity: Value,
}
impl Models {
    pub fn human_horizon(&self) -> usize {
        self.human_horizon
    }
    pub fn load(p: &Package, threads: usize) -> Result<Self, String> {
        Self::load_with_backend(p, &BackendOptions::onnx_cpu(threads))
    }

    pub fn load_with_backend(p: &Package, options: &BackendOptions) -> Result<Self, String> {
        options.validate()?;
        let ext = options.engine.artifact_extension();
        let resolve_artifact = |role: &str| -> Result<PathBuf, String> {
            let rel = format!("model/q1/{role}.{ext}");
            if p.files.contains_key(&rel) {
                p.file(&rel)
            } else if options.engine == EngineKind::Rknn {
                crate::integrity::contained(&p.root, &rel)
            } else {
                Err("compact_file_not_in_manifest".into())
            }
        };
        let load = |role: &str,
                    signature: &[(&str, usize)],
                    output: &str|
         -> Result<Box<dyn InferenceGraph>, String> {
            let artifact_path = resolve_artifact(role)?;
            let spec = GraphSpec {
                role: role.into(),
                artifact_path,
                inputs: signature
                    .iter()
                    .map(|(name, width)| TensorSpec::f32_1xn(*name, *width))
                    .collect(),
                outputs: vec![TensorSpec::f32_1xn(output, 29)],
            };
            load_graph(&spec, options)
        };
        let motion = load(
            "motion",
            &[
                ("obs_history", 930),
                ("goal_motion", 670),
                ("ref_feedback", 160),
            ],
            "action_motion",
        )?;
        let human_horizon = if p.metadata["human_horizon"] == 10
            || p.files.contains_key(&format!("model/q1/human_h10.{ext}"))
        {
            10
        } else {
            1
        };
        let human_role = if human_horizon == 10 {
            "human_h10"
        } else {
            "human_h1"
        };
        let human = match load(
            human_role,
            &[
                ("obs_history", 930),
                ("goal_human", 2160),
                ("human_heading", 60),
                ("ref_feedback", 160),
            ],
            "action_human",
        ) {
            Ok(graph) => Some(graph),
            // RKNN deployments may omit the human graph for Motion-only packages.
            Err(_) if options.engine == EngineKind::Rknn => None,
            Err(error)
                if error == "compact_file_not_in_manifest"
                    && !p.files.contains_key(&format!("model/q1/{human_role}.{ext}")) =>
            {
                None
            }
            Err(error) => return Err(error),
        };
        let perm: Vec<i32> = serde_json::from_value(p.metadata["native_mapping"]["perm"].clone())
            .map_err(|e| e.to_string())?;
        if perm.len() != 29 || perm.iter().any(|n| !(-1..22).contains(n)) {
            return Err("compact_q1_joint_map_invalid".into());
        }
        let identity = serde_json::json!({
            "contract": "mimic-compact-ref-feedback/v1",
            "ref_feedback_version": p.metadata["ref_feedback_contract"]["version"],
            "backend": options.engine.as_str(),
            "iteration": p.metadata["iteration"],
            "human_horizon": human_horizon,
            "human_role": human_role,
            "source_manifest_sha256": p.manifest_sha,
            "metadata_sha256": p.files["model/q1/metadata.json"],
            "motion_sha256": p.files["model/q1/motion.onnx"],
            "motion_rknn_sha256": p.files.get("model/q1/motion.rknn"),
            "human_h1_sha256": p.files.get(&format!("model/q1/{human_role}.onnx")),
            "human_rknn_sha256": p.files.get(&format!("model/q1/{human_role}.rknn")),
            "human_h1_loaded": human.is_some()
        });
        Ok(Self {
            motion,
            human,
            human_horizon,
            missing: std::array::from_fn(|i| perm[i] < 0),
            identity,
        })
    }
    pub fn infer(
        &mut self,
        input: &Input,
        mode: Mode,
        feedback: &[f32; 160],
    ) -> Result<[f32; 29], String> {
        input.validate()?;
        if !feedback.iter().all(|x| x.is_finite())
            || feedback[144..].iter().any(|v| *v != 0. && *v != 1.)
        {
            return Err("compact_ref_feedback_invalid".into());
        }
        // Enforce current-frame 4-effector validity guard explicitly in Rust so
        // NPU backends never rely on hardware NaN propagation.
        if feedback[144..148].iter().any(|v| *v != 1.) {
            return Err("compact_ref_feedback_current_effector_invalid".into());
        }
        if matches!(mode, Mode::HumanH1)
            && (input.points != std::array::from_fn(|i| [0, 7, 8, 20, 21].contains(&i))
                || input.frames != std::array::from_fn(|i| i < self.human_horizon)
                || !input.heading_valid)
        {
            return Err("human_h1 requires all five points and H1 heading".into());
        }
        let action = match mode {
            Mode::Motion => self.motion.run(&[
                ("obs_history", input.history.as_slice()),
                ("goal_motion", input.motion.as_slice()),
                ("ref_feedback", feedback.as_slice()),
            ])?,
            Mode::HumanH1 => {
                let human = self
                    .human
                    .as_mut()
                    .ok_or("compact_human_backend_not_loaded")?;
                human.run(&[
                    ("obs_history", input.history.as_slice()),
                    ("goal_human", input.human.as_slice()),
                    ("human_heading", input.heading.as_slice()),
                    ("ref_feedback", feedback.as_slice()),
                ])?
            }
        };
        if action.len() != 29 || action.iter().any(|x| !x.is_finite()) {
            return Err("Invalid policy output".into());
        }
        if action
            .iter()
            .enumerate()
            .any(|(i, x)| self.missing[i] && *x != 0.)
        {
            return Err("compact_missing_joint_nonzero".into());
        }
        Ok(std::array::from_fn(|i| action[i]))
    }
}

#[derive(Clone, Copy)]
pub struct WorldPose {
    pub position: [f32; 3],
    pub quaternion: [f32; 4],
    pub valid: bool,
}
impl WorldPose {
    fn usable(&self) -> bool {
        self.valid
            && self
                .position
                .iter()
                .chain(self.quaternion.iter())
                .all(|v| v.is_finite())
            && self.quaternion.iter().map(|v| v * v).sum::<f32>() > 0.5
    }
}
fn mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [w, x, y, z] = a;
    let [v, i, j, k] = b;
    [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]
}
fn conjugate(q: [f32; 4]) -> [f32; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}
fn rotate(q: [f32; 4], p: [f32; 3]) -> [f32; 3] {
    let r = mul(mul(q, [0., p[0], p[1], p[2]]), conjugate(q));
    [r[1], r[2], r[3]]
}
/// Current physics frame, clamped to the beginning of this complete clip.
pub fn feedback_frame(command_frame: usize, clip_start: usize) -> usize {
    command_frame.saturating_sub(1).max(clip_start)
}
/// Caller supplies actual world FK and robot-retargeted world targets. Local FK,
/// human points and reference root position are not substitutes for actual world FK.
pub fn global_ref_feedback(
    actual: [WorldPose; 4],
    pelvis: [f32; 4],
    targets: [[WorldPose; 4]; 4],
    remaining: usize,
) -> [f32; 160] {
    let mut out = [0.; 160];
    let pelvis_valid =
        pelvis.iter().all(|x| x.is_finite()) && pelvis.iter().map(|x| x * x).sum::<f32>() > 0.5;
    for frame in 0..4 {
        for body in 0..4 {
            let target = targets[frame][body];
            let current = actual[body];
            if frame > remaining || !pelvis_valid || !target.usable() || !current.usable() {
                continue;
            }
            let delta = rotate(
                conjugate(pelvis),
                std::array::from_fn(|i| target.position[i] - current.position[i]),
            );
            let [w, x, y, z] = mul(conjugate(current.quaternion), target.quaternion);
            let rot = [
                1. - 2. * (y * y + z * z),
                2. * (x * y - w * z),
                2. * (x * y + w * z),
                1. - 2. * (x * x + z * z),
                2. * (x * z - w * y),
                2. * (y * z + w * x),
            ];
            let start = (frame * 4 + body) * 9;
            out[start..start + 3].copy_from_slice(&delta);
            out[start + 3..start + 9].copy_from_slice(&rot);
            out[144 + frame * 4 + body] = 1.;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn feedback_uses_pelvis_position_axes_and_actual_effector_rotation_with_tail_masks() {
        let pose = WorldPose {
            position: [1., 2., 0.],
            quaternion: [1., 0., 0., 0.],
            valid: true,
        };
        let target = WorldPose {
            position: [2., 2., 0.],
            ..pose
        };
        let mut targets = [[target; 4]; 4];
        targets[1][2].valid = false;
        targets[0][3].position[0] = f32::NAN;
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let out = global_ref_feedback([pose; 4], [h, 0., 0., h], targets, 1);
        assert!(out[0].abs() < 1e-6);
        assert!((out[1] + 1.).abs() < 1e-6);
        assert_eq!(&out[3..9], &[1., 0., 0., 1., 0., 0.]);
        assert_eq!(
            &out[144..],
            &[1., 1., 1., 0., 1., 1., 0., 1., 0., 0., 0., 0., 0., 0., 0., 0.]
        );
        assert!(out[27..36].iter().all(|x| *x == 0.));
        assert_eq!(feedback_frame(100, 100), 100);
        assert_eq!(feedback_frame(102, 100), 101);
    }
    #[test]
    fn feedback_uses_full_pelvis_rotation_and_effector_relative_orientation() {
        let h = std::f32::consts::FRAC_1_SQRT_2;
        let actual = WorldPose {
            position: [1., 2., 0.],
            quaternion: [h, 0., 0., h],
            valid: true,
        };
        let target = WorldPose {
            position: [1., 2., 1.],
            quaternion: [h, h, 0., 0.],
            valid: true,
        };
        let out = global_ref_feedback([actual; 4], [h, h, 0., 0.], [[target; 4]; 4], 3);
        let expected = [0., 1., 0., 0., 0., -1., 0., 0., 1.];
        for (got, expected) in out[..9].iter().zip(expected) {
            assert!((got - expected).abs() < 1e-6, "{out:?}");
        }
        let mut missing = [actual; 4];
        missing[1].valid = false;
        let out = global_ref_feedback(missing, [1., 0., 0., 0.], [[target; 4]; 4], 3);
        for frame in 0..4 {
            assert_eq!(out[144 + frame * 4 + 1], 0.);
            assert!(out[(frame * 4 + 1) * 9..(frame * 4 + 2) * 9]
                .iter()
                .all(|x| *x == 0.));
        }
    }
}

/// Export-provided sample used exclusively for graph allocation before service startup.
pub fn warmup_sample(package: &Package) -> Result<(Input, [f32; 160]), String> {
    use ndarray::Array2;
    use ndarray_npy::NpzReader;
    let mut z = NpzReader::new(
        std::fs::File::open(package.file("model/q1/verification/inputs.npz")?)
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut read = |name: &str, width: usize| -> Result<Vec<f32>, String> {
        let a: Array2<f32> = z.by_name(name).map_err(|e| e.to_string())?;
        if a.ncols() != width || a.nrows() == 0 {
            return Err("compact_warmup_shape_invalid".into());
        }
        Ok(a.row(0).to_vec())
    };
    let input = Input {
        history: read("obs_history", 930)?,
        motion: read("goal_motion", 670)?,
        human: read("goal_human", 2160)?,
        heading: read("human_heading", 60)?,
        points: std::array::from_fn(|i| [0, 7, 8, 20, 21].contains(&i)),
        frames: std::array::from_fn(|i| i == 0),
        heading_valid: true,
    };
    let feedback = read("ref_feedback", 160)?
        .try_into()
        .map_err(|_| "compact_warmup_feedback_invalid")?;
    Ok((input, feedback))
}

//! Q1 BFM-Zero v18 (`q1-bfm-zero-deployment-contract-v1`) production adapter.
//!
//! Built on `backend::load_graph` (`InferenceGraph`) and `io::math::projected_gravity`.
//! Matches `examples/q1_bfm_zero_runtime_demo.py` numerically while operating directly in
//! Q1's canonical 22-joint order (`edge_core::compat::q1::hardware::NAMES == joint_order_train`).

use crate::backend::{
    load_graph, BackendOptions, EngineKind, GraphSpec, InferenceGraph, TensorSpec, TensorView,
};
use crate::io::math;
use edge_core::compat::q1::hardware::{N, NAMES};
use ndarray::{Array1, Array2, Array3};
use ndarray_npy::{read_npy, NpzReader};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::fs::{self, File};
use std::path::{Path, PathBuf};

pub const CONTRACT_SCHEMA: &str = "q1-bfm-zero-deployment-contract-v1";
pub const MODEL_ID: &str = "q1-bfm-zero-v18";
pub const ADAPTER_NAME: &str = "bfm_zero_v18";
pub const Z_DIM: usize = 256;
pub const STATE_DIM: usize = 50;
pub const HISTORY_FRAMES: usize = 4;
pub const HISTORY_FRAME_DIM: usize = STATE_DIM + N; // 72
pub const HISTORY_DIM: usize = HISTORY_FRAMES * HISTORY_FRAME_DIM; // 288

pub const BFM_CLIPS: [&str; 7] = [
    "bfm_stand",
    "bfm_getup",
    "bfm_walk_slow",
    "bfm_walk_med",
    "bfm_walk_left",
    "bfm_walk_right",
    "bfm_dance2",
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BfmZeroCommand {
    Stand { ema_alpha: f32 },
    Getup,
    Walk { vx: f32, wz: f32 },
    Dance2,
}

impl BfmZeroCommand {
    pub fn from_clip(clip: &str) -> Result<Self, String> {
        match clip {
            "bfm_stand" => Ok(Self::Stand { ema_alpha: 0.25 }),
            "bfm_getup" => Ok(Self::Getup),
            "bfm_walk_slow" => Ok(Self::Walk { vx: 0.25, wz: 0.0 }),
            "bfm_walk_med" => Ok(Self::Walk { vx: 0.35, wz: 0.0 }),
            "bfm_walk_left" => Ok(Self::Walk { vx: 0.25, wz: 0.25 }),
            "bfm_walk_right" => Ok(Self::Walk { vx: 0.25, wz: -0.25 }),
            "bfm_dance2" => Ok(Self::Dance2),
            other => Err(format!("unknown_bfm_clip:{other}")),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Stand { .. } => "stand",
            Self::Getup => "getup",
            Self::Walk { .. } => "walk",
            Self::Dance2 => "dance2",
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
struct ContractLatents {
    commands_npz: String,
    dance2_npy: String,
    dance2_frames: usize,
    z_dim: usize,
    z_norm: f32,
}

#[derive(Clone, Debug, Deserialize)]
struct ContractScales {
    ang_vel_scale: f32,
    dof_vel_scale: f32,
}

#[derive(Clone, Debug, Deserialize)]
struct DeploymentContract {
    schema: String,
    model_version: String,
    checkpoint_step: u64,
    control_hz: f32,
    onnx_model: String,
    onnx_sha256: String,
    latents: ContractLatents,
    scales: ContractScales,
    joint_order_train: Vec<String>,
    default_joint_pos_train: [f32; N],
    action_scale_vec_train: [f32; N],
    hard_dof_pos_low_train: [f32; N],
    hard_dof_pos_high_train: [f32; N],
}

#[derive(Clone, Debug, Serialize)]
pub struct BfmStepOutput {
    pub raw_action: [f32; N],
    pub clipped_action: [f32; N],
    pub target_q: [f32; N],
    pub mode: &'static str,
    pub dance2_frame: usize,
    pub dance2_finished: bool,
}

struct BfmRuntimeState {
    last_action: [f32; N],
    history_buf: [f32; HISTORY_DIM],
    cur_z: [f32; Z_DIM],
    dance2_frame: usize,
}

impl BfmRuntimeState {
    fn new(z_stand_goal: &[f32; Z_DIM]) -> Self {
        Self {
            last_action: [0.0; N],
            history_buf: [0.0; HISTORY_DIM],
            cur_z: *z_stand_goal,
            dance2_frame: 0,
        }
    }

    fn reset(&mut self, z_stand_goal: &[f32; Z_DIM]) {
        self.last_action = [0.0; N];
        self.history_buf = [0.0; HISTORY_DIM];
        self.cur_z = *z_stand_goal;
        self.dance2_frame = 0;
    }
}

pub struct BfmZeroV18 {
    pub root: PathBuf,
    pub model_id: String,
    pub config_digest: String,
    pub identity: Value,
    graph: Box<dyn InferenceGraph>,
    default_q: [f32; N],
    action_scale: [f32; N],
    hard_low: [f32; N],
    hard_high: [f32; N],
    ang_vel_scale: f32,
    dof_vel_scale: f32,
    z_norm: f32,
    z_stand_goal: [f32; Z_DIM],
    z_stand_reward: [f32; Z_DIM],
    vx_grid: Vec<f32>,
    wz_grid: Vec<f32>,
    z_walk_grid: Array3<f32>,
    z_dance2: Array2<f32>,
    live_state: BfmRuntimeState,
    preview_state: BfmRuntimeState,
}

fn project_z(z: &[f32; Z_DIM], z_norm: f32) -> [f32; Z_DIM] {
    let norm = z.iter().map(|v| v * v).sum::<f32>().sqrt();
    if !norm.is_finite() || norm < 1e-8 {
        return *z;
    }
    let scale = z_norm / norm;
    std::array::from_fn(|i| z[i] * scale)
}

fn parse_sha256sums(root: &Path) -> Result<BTreeMap<String, String>, String> {
    let path = crate::integrity::contained(root, "SHA256SUMS")?;
    let text = fs::read_to_string(&path).map_err(|e| format!("bfm_sha256sums_read:{e}"))?;
    let mut map = BTreeMap::new();
    for line in text.lines().filter(|l| !l.trim().is_empty()) {
        let (sha, name) = line.split_once(' ').ok_or("bfm_invalid_sha256sums_line")?;
        let name = name.trim().trim_start_matches('*').trim_start_matches("./");
        if sha.len() != 64 || !sha.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(format!("bfm_invalid_sha256_entry:{name}"));
        }
        map.insert(name.to_owned(), sha.to_owned());
    }
    Ok(map)
}

fn verified_path(
    root: &Path,
    sums: &BTreeMap<String, String>,
    rel: &str,
) -> Result<PathBuf, String> {
    let expected = sums
        .get(rel)
        .ok_or_else(|| format!("bfm_file_missing_from_sha256sums:{rel}"))?;
    let path = crate::integrity::contained(root, rel)?;
    let actual = crate::integrity::hash(&path)?;
    if actual != *expected {
        return Err(format!("bfm_file_sha256_mismatch:{rel}"));
    }
    Ok(path)
}

fn vec_to_z(slice: &[f32], label: &str) -> Result<[f32; Z_DIM], String> {
    if slice.len() != Z_DIM || !slice.iter().all(|v| v.is_finite()) {
        return Err(format!("bfm_invalid_latent_vector:{label}"));
    }
    Ok(std::array::from_fn(|i| slice[i]))
}

impl BfmZeroV18 {
    pub fn load(root: &Path, threads: usize) -> Result<Self, String> {
        Self::load_with_backend(root, &BackendOptions::onnx_cpu(threads.clamp(1, 4)))
    }

    pub fn load_with_backend(root: &Path, options: &BackendOptions) -> Result<Self, String> {
        options.validate()?;
        let root = root
            .canonicalize()
            .map_err(|e| format!("bfm_package_root_invalid:{e}"))?;
        let sums = parse_sha256sums(&root)?;
        let contract_path = verified_path(&root, &sums, "deployment_contract.json")?;
        let contract_sha = sums["deployment_contract.json"].clone();
        let contract: DeploymentContract = serde_json::from_slice(
            &fs::read(&contract_path).map_err(|e| format!("bfm_contract_read:{e}"))?,
        )
        .map_err(|e| format!("bfm_contract_parse:{e}"))?;

        if contract.schema != CONTRACT_SCHEMA
            || (contract.control_hz - 50.0).abs() > 1e-3
            || contract.latents.z_dim != Z_DIM
            || !contract.latents.z_norm.is_finite()
            || contract.latents.z_norm <= 0.0
        {
            return Err("bfm_contract_unsupported".into());
        }
        if contract.joint_order_train.len() != N
            || contract
                .joint_order_train
                .iter()
                .zip(NAMES)
                .any(|(a, b)| a != b)
        {
            return Err("bfm_joint_order_train_mismatch_with_q1_canonical".into());
        }

        let onnx_path = verified_path(&root, &sums, &contract.onnx_model)?;
        if sums[&contract.onnx_model] != contract.onnx_sha256 {
            return Err("bfm_onnx_sha256_contract_mismatch".into());
        }
        let (artifact_path, rknn_sha) = match options.engine {
            EngineKind::Rknn => {
                let rknn_rel = contract
                    .onnx_model
                    .strip_suffix(".onnx")
                    .map(|prefix| format!("{prefix}.rknn"))
                    .unwrap_or_else(|| format!("{}.rknn", contract.onnx_model));
                let path = if sums.contains_key(&rknn_rel) {
                    verified_path(&root, &sums, &rknn_rel)?
                } else {
                    crate::integrity::contained(&root, &rknn_rel)?
                };
                let sha = crate::integrity::hash(&path)?;
                (path, Some(sha))
            }
            EngineKind::OnnxCpu | EngineKind::OnnxCuda => (onnx_path, None),
        };
        let commands_path = verified_path(&root, &sums, &contract.latents.commands_npz)?;
        let dance2_path = verified_path(&root, &sums, &contract.latents.dance2_npy)?;

        let mut npz = NpzReader::new(
            File::open(&commands_path).map_err(|e| format!("bfm_commands_npz_open:{e}"))?,
        )
        .map_err(|e| format!("bfm_commands_npz_read:{e}"))?;
        let z_stand_goal_arr: Array1<f32> = npz
            .by_name("z_stand_goal")
            .map_err(|e| format!("bfm_missing_z_stand_goal:{e}"))?;
        let z_stand_reward_arr: Array1<f32> = npz
            .by_name("z_stand_reward")
            .map_err(|e| format!("bfm_missing_z_stand_reward:{e}"))?;
        let vx_grid_arr: Array1<f32> = npz
            .by_name("vx_grid")
            .map_err(|e| format!("bfm_missing_vx_grid:{e}"))?;
        let wz_grid_arr: Array1<f32> = npz
            .by_name("wz_grid")
            .map_err(|e| format!("bfm_missing_wz_grid:{e}"))?;
        let z_walk_grid: Array3<f32> = npz
            .by_name("z_walk_grid")
            .map_err(|e| format!("bfm_missing_z_walk_grid:{e}"))?;

        let z_stand_goal = vec_to_z(
            z_stand_goal_arr.as_slice().ok_or("bfm_noncontiguous_z_stand_goal")?,
            "z_stand_goal",
        )?;
        let z_stand_reward = vec_to_z(
            z_stand_reward_arr
                .as_slice()
                .ok_or("bfm_noncontiguous_z_stand_reward")?,
            "z_stand_reward",
        )?;
        let vx_grid = vx_grid_arr.to_vec();
        let wz_grid = wz_grid_arr.to_vec();
        if vx_grid.len() < 2
            || wz_grid.len() < 2
            || z_walk_grid.shape() != [vx_grid.len(), wz_grid.len(), Z_DIM]
            || !z_walk_grid.iter().all(|v| v.is_finite())
        {
            return Err("bfm_walk_grid_shape_or_values_invalid".into());
        }

        let z_dance2: Array2<f32> =
            read_npy(&dance2_path).map_err(|e| format!("bfm_dance2_npy_read:{e}"))?;
        if z_dance2.nrows() == 0
            || z_dance2.nrows() != contract.latents.dance2_frames
            || z_dance2.ncols() != Z_DIM
            || !z_dance2.iter().all(|v| v.is_finite())
        {
            return Err("bfm_dance2_shape_or_values_invalid".into());
        }

        let spec = GraphSpec {
            role: "bfm_zero_v18_actor".into(),
            artifact_path,
            inputs: vec![
                TensorSpec::f32_1xn("state", STATE_DIM),
                TensorSpec::f32_1xn("last_action", N),
                TensorSpec::f32_1xn("history_actor", HISTORY_DIM),
                TensorSpec::f32_1xn("z", Z_DIM),
            ],
            outputs: vec![TensorSpec::f32_1xn("action", N)],
        };
        let mut graph = load_graph(&spec, options)?;

        // Warmup with zero state and z_stand_goal (no motor output).
        let _ = graph.run_tensors(&[
            ("state", TensorView::F32(&[0.0; STATE_DIM])),
            ("last_action", TensorView::F32(&[0.0; N])),
            ("history_actor", TensorView::F32(&[0.0; HISTORY_DIM])),
            ("z", TensorView::F32(&z_stand_goal)),
        ])?;

        let identity = json!({
            "family": "bfm",
            "adapter": ADAPTER_NAME,
            "contract": CONTRACT_SCHEMA,
            "model_version": contract.model_version,
            "checkpoint_step": contract.checkpoint_step,
            "backend": options.engine.as_str(),
            "onnx_sha256": contract.onnx_sha256,
            "rknn_sha256": rknn_sha,
            "contract_sha256": contract_sha,
            "dance2_frames": contract.latents.dance2_frames,
            "z_dim": Z_DIM,
            "z_norm": contract.latents.z_norm,
        });

        Ok(Self {
            root,
            model_id: MODEL_ID.into(),
            config_digest: contract_sha,
            identity,
            graph,
            default_q: contract.default_joint_pos_train,
            action_scale: contract.action_scale_vec_train,
            hard_low: contract.hard_dof_pos_low_train,
            hard_high: contract.hard_dof_pos_high_train,
            ang_vel_scale: contract.scales.ang_vel_scale,
            dof_vel_scale: contract.scales.dof_vel_scale,
            z_norm: contract.latents.z_norm,
            z_stand_goal,
            z_stand_reward,
            vx_grid,
            wz_grid,
            z_walk_grid,
            z_dance2,
            live_state: BfmRuntimeState::new(&z_stand_goal),
            preview_state: BfmRuntimeState::new(&z_stand_goal),
        })
    }

    pub fn engine_name(&self) -> &'static str {
        self.graph.engine().as_str()
    }

    pub fn default_q(&self) -> [f32; N] {
        self.default_q
    }

    pub fn reset_live(&mut self) {
        self.live_state.reset(&self.z_stand_goal);
    }

    pub fn reset_preview(&mut self) {
        self.preview_state.reset(&self.z_stand_goal);
    }

    fn lookup_walk_z(&self, vx: f32, wz: f32) -> [f32; Z_DIM] {
        let vx_c = vx.clamp(self.vx_grid[0], *self.vx_grid.last().unwrap());
        let wz_c = wz.clamp(self.wz_grid[0], *self.wz_grid.last().unwrap());
        if vx_c < 0.05 && wz_c.abs() < 0.05 {
            return self.z_stand_reward;
        }
        let i1 = self
            .vx_grid
            .partition_point(|&v| v <= vx_c)
            .clamp(1, self.vx_grid.len() - 1);
        let i0 = i1 - 1;
        let ax = (vx_c - self.vx_grid[i0]) / (self.vx_grid[i1] - self.vx_grid[i0]).max(1e-6);

        let j1 = self
            .wz_grid
            .partition_point(|&v| v <= wz_c)
            .clamp(1, self.wz_grid.len() - 1);
        let j0 = j1 - 1;
        let aw = (wz_c - self.wz_grid[j0]) / (self.wz_grid[j1] - self.wz_grid[j0]).max(1e-6);

        let z_interp: [f32; Z_DIM] = std::array::from_fn(|k| {
            let z00 = self.z_walk_grid[[i0, j0, k]];
            let z01 = self.z_walk_grid[[i0, j1, k]];
            let z10 = self.z_walk_grid[[i1, j0, k]];
            let z11 = self.z_walk_grid[[i1, j1, k]];
            (1.0 - ax) * ((1.0 - aw) * z00 + aw * z01) + ax * ((1.0 - aw) * z10 + aw * z11)
        });
        project_z(&z_interp, self.z_norm)
    }

    fn select_z_into(
        z_stand_goal: &[f32; Z_DIM],
        z_dance2: &Array2<f32>,
        walk_z: Option<[f32; Z_DIM]>,
        z_norm: f32,
        cmd: BfmZeroCommand,
        state: &mut BfmRuntimeState,
    ) -> ([f32; Z_DIM], usize, bool) {
        match cmd {
            BfmZeroCommand::Stand { ema_alpha } => {
                state.dance2_frame = 0;
                let blended: [f32; Z_DIM] = std::array::from_fn(|i| {
                    (1.0 - ema_alpha) * state.cur_z[i] + ema_alpha * z_stand_goal[i]
                });
                state.cur_z = project_z(&blended, z_norm);
                (state.cur_z, 0, false)
            }
            BfmZeroCommand::Getup => {
                state.dance2_frame = 0;
                let ema_alpha = 0.25f32;
                let blended: [f32; Z_DIM] = std::array::from_fn(|i| {
                    (1.0 - ema_alpha) * state.cur_z[i] + ema_alpha * z_stand_goal[i]
                });
                state.cur_z = project_z(&blended, z_norm);
                (state.cur_z, 0, false)
            }
            BfmZeroCommand::Walk { .. } => {
                state.dance2_frame = 0;
                let target_z = walk_z.unwrap_or(*z_stand_goal);
                let ema_alpha = 0.25f32;
                let blended: [f32; Z_DIM] = std::array::from_fn(|i| {
                    (1.0 - ema_alpha) * state.cur_z[i] + ema_alpha * target_z[i]
                });
                state.cur_z = project_z(&blended, z_norm);
                (state.cur_z, 0, false)
            }
            BfmZeroCommand::Dance2 => {
                let total = z_dance2.nrows();
                let idx = state.dance2_frame.min(total - 1);
                let row = z_dance2.row(idx);
                let target_z: [f32; Z_DIM] = std::array::from_fn(|i| row[i]);
                let finished = idx + 1 >= total;
                state.dance2_frame = (idx + 1).min(total - 1);
                state.cur_z = target_z;
                (state.cur_z, idx, finished)
            }
        }
    }

    fn step_internal(
        &mut self,
        q_train: &[f32; N],
        dq_train: &[f32; N],
        pelvis_quat_wxyz: [f32; 4],
        gyro_b: [f32; 3],
        cmd: BfmZeroCommand,
        use_preview: bool,
    ) -> Result<BfmStepOutput, String> {
        let grav = math::projected_gravity(pelvis_quat_wxyz)?;
        let mut state_vec = [0.0f32; STATE_DIM];
        for i in 0..N {
            state_vec[i] = q_train[i] - self.default_q[i];
            state_vec[N + i] = dq_train[i] * self.dof_vel_scale;
        }
        state_vec[44..47].copy_from_slice(&grav);
        state_vec[47] = gyro_b[0] * self.ang_vel_scale;
        state_vec[48] = gyro_b[1] * self.ang_vel_scale;
        state_vec[49] = gyro_b[2] * self.ang_vel_scale;
        if !state_vec.iter().all(|v| v.is_finite()) {
            return Err("bfm_non_finite_state".into());
        }

        let walk_z = match cmd {
            BfmZeroCommand::Walk { vx, wz } => Some(self.lookup_walk_z(vx, wz)),
            _ => None,
        };
        let rt_state = if use_preview {
            &mut self.preview_state
        } else {
            &mut self.live_state
        };
        let (z, dance2_frame, dance2_finished) = Self::select_z_into(
            &self.z_stand_goal,
            &self.z_dance2,
            walk_z,
            self.z_norm,
            cmd,
            rt_state,
        );

        let action_vec = self.graph.run(&[
            ("state", &state_vec),
            ("last_action", &rt_state.last_action),
            ("history_actor", &rt_state.history_buf),
            ("z", &z),
        ])?;
        if action_vec.len() != N || !action_vec.iter().all(|v| v.is_finite()) {
            return Err("bfm_invalid_action_output".into());
        }

        let raw_action: [f32; N] = std::array::from_fn(|i| action_vec[i]);
        let clipped_action: [f32; N] = std::array::from_fn(|i| raw_action[i].clamp(-1.0, 1.0));

        // Update newest-first 4-frame history with pre-action [state, prev_last_action]
        rt_state
            .history_buf
            .copy_within(0..(HISTORY_DIM - HISTORY_FRAME_DIM), HISTORY_FRAME_DIM);
        rt_state.history_buf[0..STATE_DIM].copy_from_slice(&state_vec);
        rt_state.history_buf[STATE_DIM..HISTORY_FRAME_DIM].copy_from_slice(&rt_state.last_action);
        rt_state.last_action = clipped_action;

        let target_q: [f32; N] = std::array::from_fn(|i| {
            (self.default_q[i] + clipped_action[i] * self.action_scale[i])
                .clamp(self.hard_low[i], self.hard_high[i])
        });

        Ok(BfmStepOutput {
            raw_action,
            clipped_action,
            target_q,
            mode: cmd.label(),
            dance2_frame,
            dance2_finished,
        })
    }

    pub fn step_live(
        &mut self,
        q_train: &[f32; N],
        dq_train: &[f32; N],
        pelvis_quat_wxyz: [f32; 4],
        gyro_b: [f32; 3],
        cmd: BfmZeroCommand,
    ) -> Result<BfmStepOutput, String> {
        self.step_internal(q_train, dq_train, pelvis_quat_wxyz, gyro_b, cmd, false)
    }

    pub fn step_preview(
        &mut self,
        q_train: &[f32; N],
        dq_train: &[f32; N],
        pelvis_quat_wxyz: [f32; 4],
        gyro_b: [f32; 3],
        cmd: BfmZeroCommand,
    ) -> Result<BfmStepOutput, String> {
        self.step_internal(q_train, dq_train, pelvis_quat_wxyz, gyro_b, cmd, true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bfm_clip_names_parse_cleanly() {
        for clip in BFM_CLIPS {
            assert!(BfmZeroCommand::from_clip(clip).is_ok());
        }
        assert!(BfmZeroCommand::from_clip("unknown_clip").is_err());
    }

    #[test]
    fn bfm_v18_matches_python_demo_when_package_present() {
        let pkg = Path::new("/home/kyokagong/models/q1_bfm_zero_v18_20261207");
        if !pkg.is_dir() {
            return;
        }
        let mut model = BfmZeroV18::load(pkg, 2).expect("load bfm v18");
        let q0 = model.default_q();
        let dq0 = [0.0f32; N];
        let quat = [1.0f32, 0.0, 0.0, 0.0];
        let gyro = [0.0f32; 3];
        let sequence = [
            (BfmZeroCommand::Stand { ema_alpha: 0.25 }, -0.280f32, 1.403f32),
            (BfmZeroCommand::Walk { vx: 0.35, wz: 0.0 }, -0.273, 1.392),
            (BfmZeroCommand::Walk { vx: 0.35, wz: -0.35 }, -0.296, 1.331),
            (BfmZeroCommand::Dance2, -0.185, 1.421),
        ];
        for (cmd, expected_min, expected_max) in sequence {
            let out = model.step_live(&q0, &dq0, quat, gyro, cmd).unwrap();
            let min_q = out.target_q.iter().copied().fold(f32::INFINITY, f32::min);
            let max_q = out.target_q.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            assert!(
                (min_q - expected_min).abs() < 2e-3 && (max_q - expected_max).abs() < 2e-3,
                "mode={} got [{min_q:.4}, {max_q:.4}] expected [{expected_min:.3}, {expected_max:.3}]",
                out.mode
            );
        }
    }
}

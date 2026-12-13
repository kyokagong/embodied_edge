//! Bumi 40000-step model metadata, 3-motion NPZ loader, exact Bumi URDF FK, and
//! obs_history[930] / goal_motion[670] / ref_feedback[160] feature builders.
use crate::adapters::blinkmorph::{
    compact::{global_ref_feedback, WorldPose},
    features::{inv, motion_goal, mul, rotate, unit, yaw, MotionFrame},
};
use edge_core::bumi::{clamp_native_target, Feedback, NATIVE_JOINT_NAMES, NATIVE_TO_HARDWARE};
use ndarray::{Array2, Array3};
use ndarray_npy::NpzReader;
use serde::Deserialize;
use std::{fs::File, path::Path};

#[derive(Deserialize)]
pub struct CatalogClip {
    pub name: String,
    #[serde(default)]
    pub dataset: String,
    pub frames: usize,
    pub fps: usize,
    pub sha256: String,
    pub file: String,
    #[serde(default)]
    pub kind: Option<String>,
    #[serde(default)]
    pub start_frame: Option<usize>,
    #[serde(default)]
    pub hold_frame: Option<usize>,
}

#[derive(Deserialize)]
pub struct Catalog {
    pub robot: String,
    pub clips: Vec<CatalogClip>,
}

impl CatalogClip {
    pub fn display_label(&self) -> String {
        let base = match self.name.as_str() {
            "motiondecode_baji_WP_Baji_Quan_17851016" => "八极拳",
            "motiondecode_dance_Pendulum_Shake_2_81574456" => "Pendulum Shake 2 舞蹈",
            "motiondecode_dance_30sexy_7b395bf5" => "30sexy 舞蹈",
            "motiondecode_dance_Bloom_And_Fall_Flower_Shake_88c97064" => "Bloom And Fall Flower Shake 舞蹈",
            "motiondecode_dance_Unintentional_d0a5e41f" => "Unintentional 舞蹈",
            "dance1_subject1" => "LAFAN1 舞蹈第一段",
            "dance1_subject2" => "LAFAN1 舞蹈第二段",
            "dance1_subject3" => "LAFAN1 舞蹈第三段",
            "walk_forward" => "前进",
            "walk_backward" => "后退",
            "walk_left" => "左移",
            "walk_right" => "右移",
            "turn_left" => "左转",
            "turn_right" => "右转",
            "fallAndGetUp1_subject4__neutral_half_squat_032" => "半蹲站起 032",
            "fallAndGetUp1_subject5__neutral_half_squat_038" => "半蹲站起 038",
            "fallAndGetUp1_subject4__neutral_seated_029" => "坐姿站起 029",
            "fallAndGetUp1_subject5__neutral_seated_037" => "坐姿站起 037",
            "fallAndGetUp2_subject2__neutral_lying_041" => "躺姿站起 041",
            "fallAndGetUp1_subject1__neutral_lying_026" => "躺姿站起 026",
            "neutral" => "站立中立位",
            other => other,
        };
        format!(
            "{} · {}帧 / {:.1}s",
            base,
            self.frames,
            self.frames as f64 / self.fps.max(1) as f64
        )
    }
}

#[derive(Clone, Debug)]
pub struct BumiMetadata {
    pub perm: [i32; 29],
    pub sign: [f32; 29],
    pub offset: [f32; 29],
    pub default_joint_pos: [f32; 21],
    pub action_scale: [f32; 21],
    pub kp: [f32; 21],
    pub kd: [f32; 21],
    pub default_canonical: [f32; 29],
    pub missing: [bool; 29],
}

fn parse_f32_array<const N: usize>(v: &serde_json::Value, name: &str) -> Result<[f32; N], String> {
    let arr = v.as_array().ok_or_else(|| format!("bumi_meta_missing:{name}"))?;
    if arr.len() != N {
        return Err(format!("bumi_meta_len:{name}"));
    }
    let mut out = [0.0f32; N];
    for (i, x) in arr.iter().enumerate() {
        let f = x.as_f64().ok_or_else(|| format!("bumi_meta_num:{name}"))? as f32;
        if !f.is_finite() {
            return Err(format!("bumi_meta_nonfinite:{name}"));
        }
        out[i] = f;
    }
    Ok(out)
}

fn parse_i32_array<const N: usize>(v: &serde_json::Value, name: &str) -> Result<[i32; N], String> {
    let arr = v.as_array().ok_or_else(|| format!("bumi_meta_missing:{name}"))?;
    if arr.len() != N {
        return Err(format!("bumi_meta_len:{name}"));
    }
    let mut out = [0i32; N];
    for (i, x) in arr.iter().enumerate() {
        out[i] = x.as_i64().ok_or_else(|| format!("bumi_meta_int:{name}"))? as i32;
    }
    Ok(out)
}

impl BumiMetadata {
    pub fn load(path: &Path, expected_sha: &str) -> Result<Self, String> {
        if !expected_sha.is_empty() && crate::integrity::hash(path)? != expected_sha {
            return Err("bumi_metadata_sha256_mismatch".into());
        }
        let v: serde_json::Value =
            serde_json::from_slice(&std::fs::read(path).map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())?;
        if v["robot"] != "bumi" || v["control_hz"] != 50 || v["history_length"] != 10 {
            return Err("bumi_metadata_contract_mismatch".into());
        }
        let names = v["native_joint_order"]
            .as_array()
            .ok_or("bumi_meta_native_joint_order_missing")?;
        if names.len() != 21
            || names
                .iter()
                .zip(NATIVE_JOINT_NAMES)
                .any(|(a, b)| a.as_str() != Some(b))
        {
            return Err("bumi_meta_native_joint_order_mismatch".into());
        }
        let perm = parse_i32_array::<29>(&v["native_mapping"]["perm"], "perm")?;
        let sign = parse_f32_array::<29>(&v["native_mapping"]["sign"], "sign")?;
        let offset = parse_f32_array::<29>(&v["native_mapping"]["offset"], "offset")?;
        let default_joint_pos =
            parse_f32_array::<21>(&v["native_control"]["default_joint_pos"], "default_joint_pos")?;
        let action_scale =
            parse_f32_array::<21>(&v["native_control"]["action_scale"], "action_scale")?;
        let kp = parse_f32_array::<21>(&v["native_control"]["kp"], "kp")?;
        let kd = parse_f32_array::<21>(&v["native_control"]["kd"], "kd")?;
        if action_scale.iter().any(|&s| s <= 0.0)
            || kp.iter().any(|&g| g < 0.0)
            || kd.iter().any(|&g| g < 0.0)
        {
            return Err("bumi_meta_control_invalid".into());
        }
        let missing = std::array::from_fn(|c| perm[c] < 0);
        let default_canonical = std::array::from_fn(|c| {
            if perm[c] < 0 {
                0.0
            } else {
                sign[c] * default_joint_pos[perm[c] as usize] + offset[c]
            }
        });
        Ok(Self {
            perm,
            sign,
            offset,
            default_joint_pos,
            action_scale,
            kp,
            kd,
            default_canonical,
            missing,
        })
    }

    pub fn to_canonical(&self, native: &[f32; 21], velocity: bool) -> [f32; 29] {
        std::array::from_fn(|c| {
            if self.perm[c] < 0 {
                0.0
            } else {
                self.sign[c] * native[self.perm[c] as usize]
                    + if velocity { 0.0 } else { self.offset[c] }
            }
        })
    }

    pub fn action_to_native(&self, action: &[f32; 29], measured_q: &[f32; 21]) -> [f32; 21] {
        let mut out = self.default_joint_pos;
        for c in 0..29 {
            if self.perm[c] >= 0 {
                let n = self.perm[c] as usize;
                let raw = self.default_joint_pos[n] + self.sign[c] * action[c] * self.action_scale[n];
                out[n] = clamp_native_target(n, raw, Some(measured_q[n]));
            }
        }
        out
    }
}

pub struct Motion {
    pub frames: Vec<MotionFrame>,
    pub native_q0: [f32; 21],
    /// [l_ankle_roll_link, r_ankle_roll_link, l_hand_frame, r_hand_frame] per frame.
    pub effectors: Vec<[WorldPose; 4]>,
}

fn read_npz_motion(path: &Path, meta: &BumiMetadata, expected_frames: usize) -> Result<Motion, String> {
    let mut npz = NpzReader::new(File::open(path).map_err(|e| e.to_string())?)
        .map_err(|e| format!("bumi_npz_open: {e}"))?;
    let q_arr: Array2<f32> = npz
        .by_name("joint_pos.npy")
        .map_err(|e| format!("bumi_npz_joint_pos: {e}"))?;
    let qd_arr: Array2<f32> = npz
        .by_name("joint_vel.npy")
        .map_err(|e| format!("bumi_npz_joint_vel: {e}"))?;
    let pos_arr: Array3<f32> = npz
        .by_name("body_pos_w.npy")
        .map_err(|e| format!("bumi_npz_body_pos: {e}"))?;
    let quat_arr: Array3<f32> = npz
        .by_name("body_quat_w.npy")
        .map_err(|e| format!("bumi_npz_body_quat: {e}"))?;
    let n = q_arr.nrows();
    if n == 0
        || (expected_frames > 0 && n != expected_frames)
        || q_arr.ncols() != 21
        || qd_arr.dim() != (n, 21)
        || pos_arr.dim() != (n, 14, 3)
        || quat_arr.dim() != (n, 14, 4)
    {
        return Err(format!("bumi_npz_shape_mismatch: n={n}"));
    }
    let mut frames = Vec::with_capacity(n);
    let mut effectors = Vec::with_capacity(n);
    let native_q0 = std::array::from_fn(|j| q_arr[[0, j]]);
    // Body indices in Bumi 40000 NPZ:
    // 0: base_link, 3: l_ankle_roll_link, 6: r_ankle_roll_link, 7: waist_yaw_link,
    // 10: l_hand_frame, 13: r_hand_frame
    const EFF_IDX: [usize; 4] = [3, 6, 10, 13];
    for t in 0..n {
        let qn: [f32; 21] = std::array::from_fn(|j| q_arr[[t, j]]);
        let qdn: [f32; 21] = std::array::from_fn(|j| qd_arr[[t, j]]);
        let pelvis_pos = [pos_arr[[t, 0, 0]], pos_arr[[t, 0, 1]], pos_arr[[t, 0, 2]]];
        let pelvis_quat = unit([
            quat_arr[[t, 0, 0]],
            quat_arr[[t, 0, 1]],
            quat_arr[[t, 0, 2]],
            quat_arr[[t, 0, 3]],
        ])?;
        let anchor_pos = [pos_arr[[t, 7, 0]], pos_arr[[t, 7, 1]], pos_arr[[t, 7, 2]]];
        let anchor_quat = unit([
            quat_arr[[t, 7, 0]],
            quat_arr[[t, 7, 1]],
            quat_arr[[t, 7, 2]],
            quat_arr[[t, 7, 3]],
        ])?;
        frames.push(MotionFrame {
            q: meta.to_canonical(&qn, false),
            qd: meta.to_canonical(&qdn, true),
            pelvis_position: pelvis_pos,
            pelvis_quaternion: pelvis_quat,
            anchor_position: anchor_pos,
            anchor_quaternion: anchor_quat,
        });
        let mut eff = [WorldPose {
            position: [0.0; 3],
            quaternion: [1.0, 0.0, 0.0, 0.0],
            valid: false,
        }; 4];
        for (ei, &bi) in EFF_IDX.iter().enumerate() {
            let p = [pos_arr[[t, bi, 0]], pos_arr[[t, bi, 1]], pos_arr[[t, bi, 2]]];
            let q = unit([
                quat_arr[[t, bi, 0]],
                quat_arr[[t, bi, 1]],
                quat_arr[[t, bi, 2]],
                quat_arr[[t, bi, 3]],
            ])?;
            eff[ei] = WorldPose {
                position: p,
                quaternion: q,
                valid: true,
            };
        }
        effectors.push(eff);
    }
    Ok(Motion {
        frames,
        native_q0,
        effectors,
    })
}

pub fn load_catalog(
    catalog_path: &Path,
    expected_sha: &str,
    meta: &BumiMetadata,
) -> Result<(Catalog, Vec<Motion>), String> {
    if !expected_sha.is_empty() && crate::integrity::hash(catalog_path)? != expected_sha {
        return Err("bumi_catalog_sha256_mismatch".into());
    }
    let catalog: Catalog =
        serde_json::from_slice(&std::fs::read(catalog_path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    if catalog.robot != "bumi" || catalog.clips.is_empty() {
        return Err("bumi_catalog_contract_mismatch".into());
    }
    let base = catalog_path
        .parent()
        .and_then(|p| p.parent())
        .ok_or("bumi_catalog_parent_missing")?;
    let mut motions = Vec::with_capacity(catalog.clips.len());
    for clip in &catalog.clips {
        if clip.fps != 50 {
            return Err(format!("bumi_clip_fps_invalid:{}", clip.name));
        }
        let file = base.join(&clip.file);
        if crate::integrity::hash(&file)? != clip.sha256 {
            return Err(format!("bumi_clip_sha256_mismatch:{}", clip.name));
        }
        motions.push(read_npz_motion(&file, meta, clip.frames)?);
    }
    Ok((catalog, motions))
}

fn quat_from_rpy(r: f32, p: f32, y: f32) -> [f32; 4] {
    let (sr, cr) = (r * 0.5).sin_cos();
    let (sp, cp) = (p * 0.5).sin_cos();
    let (sy, cy) = (y * 0.5).sin_cos();
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

fn quat_axis_angle(axis: [f32; 3], angle: f32) -> [f32; 4] {
    let (s, c) = (angle * 0.5).sin_cos();
    [c, axis[0] * s, axis[1] * s, axis[2] * s]
}

fn step_link(
    p: [f32; 3],
    q: [f32; 4],
    xyz: [f32; 3],
    rpy: [f32; 3],
    axis: [f32; 3],
    angle: f32,
) -> ([f32; 3], [f32; 4]) {
    let dp = rotate(q, xyz);
    let np = [p[0] + dp[0], p[1] + dp[1], p[2] + dp[2]];
    let q_origin = quat_from_rpy(rpy[0], rpy[1], rpy[2]);
    let q_joint = quat_axis_angle(axis, angle);
    let nq = mul(mul(q, q_origin), q_joint);
    (np, nq)
}

/// Exact Bumi URDF forward kinematics for anchor (waist_yaw_link) and 4 effectors:
/// [l_ankle_roll_link, r_ankle_roll_link, l_hand_frame, r_hand_frame].
pub fn bumi_fk(
    pelvis_pos: [f32; 3],
    pelvis_quat: [f32; 4],
    q: &[f32; 21],
) -> Result<([f32; 4], [WorldPose; 4]), String> {
    let pq = unit(pelvis_quat)?;
    // Waist: base_link -> waist_yaw_link (joint 0)
    let (wp, wq) = step_link(
        pelvis_pos,
        pq,
        [0.0, 0.0, 0.12905],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        q[0],
    );
    // Left arm: joints 1, 2, 3, 4 + rigid l_hand_frame [0, 0, -0.18702218]
    let (p, r) = step_link(wp, wq, [0.0010007, 0.083723, 0.17204], [0.2618, 0.0, 0.0], [0.0, 1.0, 0.0], q[1]);
    let (p, r) = step_link(p, r, [-0.0010007, 0.044, 0.0], [-0.2618, 0.0, 0.0], [1.0, 0.0, 0.0], q[2]);
    let (p, r) = step_link(p, r, [0.0010007, 0.023135, -0.092344], [0.087266, 0.0, 0.0], [0.0, 0.0, 1.0], q[3]);
    let (p, r) = step_link(p, r, [0.010308, 0.0, -0.061252], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[4]);
    let (lh_p, lh_q) = step_link(p, r, [0.0, 0.0, -0.18702218], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0);

    // Right arm: joints 5, 6, 7, 8 + rigid r_hand_frame [0, 0, -0.18702218]
    let (p, r) = step_link(wp, wq, [0.0010007, -0.083723, 0.17204], [-0.2618, 0.0, 0.0], [0.0, 1.0, 0.0], q[5]);
    let (p, r) = step_link(p, r, [-0.0010007, -0.044, 0.0], [0.2618, 0.0, 0.0], [1.0, 0.0, 0.0], q[6]);
    let (p, r) = step_link(p, r, [0.0010007, -0.023135, -0.092344], [-0.087266, 0.0, 0.0], [0.0, 0.0, 1.0], q[7]);
    let (p, r) = step_link(p, r, [0.010308, 0.0, -0.061252], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[8]);
    let (rh_p, rh_q) = step_link(p, r, [0.0, 0.0, -0.18702218], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 0.0);

    // Left leg: joints 9, 10, 11, 12, 13, 14
    let (p, r) = step_link(pelvis_pos, pq, [0.0010184, 0.1, 0.03875], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[9]);
    let (p, r) = step_link(p, r, [0.0, 0.0, -0.0665], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[10]);
    let (p, r) = step_link(p, r, [0.0, 0.0, -0.098], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], q[11]);
    let (p, r) = step_link(p, r, [0.0, 0.0, -0.101], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[12]);
    let (p, r) = step_link(p, r, [0.00066801, -0.0005, -0.20237], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[13]);
    let (la_p, la_q) = step_link(p, r, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[14]);

    // Right leg: joints 15, 16, 17, 18, 19, 20
    let (p, r) = step_link(pelvis_pos, pq, [0.0010184, -0.1, 0.03875], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[15]);
    let (p, r) = step_link(p, r, [0.0, 0.0, -0.0665], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[16]);
    let (p, r) = step_link(p, r, [0.0, 0.0, -0.098], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], q[17]);
    let (p, r) = step_link(p, r, [0.0, 0.0, -0.101], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[18]);
    let (p, r) = step_link(p, r, [0.00066801, 0.0005, -0.20237], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[19]);
    let (ra_p, ra_q) = step_link(p, r, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[20]);

    Ok((
        unit(wq)?,
        [
            WorldPose { position: la_p, quaternion: unit(la_q)?, valid: true },
            WorldPose { position: ra_p, quaternion: unit(ra_q)?, valid: true },
            WorldPose { position: lh_p, quaternion: unit(lh_q)?, valid: true },
            WorldPose { position: rh_p, quaternion: unit(rh_q)?, valid: true },
        ],
    ))
}

/// Fixed vertical height of Bumi's `ankle_roll_link` origin above the ground plane (`z = 0`)
/// when standing flat on the floor (matches `neutral.npz` and frame 0 of all Bumi 40k clips:
/// left = 0.052516 m, right = 0.052686 m).
pub const BUMI_ANKLE_SOLE_Z: f32 = 0.0526;

#[derive(Default)]
pub struct Features {
    pub history: Vec<f32>,
    pub previous: [f32; 29],
    pub yaw_align: Option<[f32; 4]>,
}

pub fn measured_native(f: &Feedback) -> ([f32; 21], [f32; 21], [f32; 4], [f32; 3]) {
    let q = std::array::from_fn(|i| f.motors[NATIVE_TO_HARDWARE[i]].pos as f32);
    let qd = std::array::from_fn(|i| f.motors[NATIVE_TO_HARDWARE[i]].vel as f32);
    let [x, y, z, w] = f.ori_xyzw;
    let imu_wxyz = [w as f32, x as f32, y as f32, z as f32];
    let gyro = [
        f.angular_vel[0] as f32,
        f.angular_vel[1] as f32,
        f.angular_vel[2] as f32,
    ];
    (q, qd, imu_wxyz, gyro)
}

impl Features {
    pub fn reset(&mut self) {
        self.history.clear();
        self.previous = [0.0; 29];
        self.yaw_align = None;
    }

    pub fn reset_alignment(&mut self) {
        self.yaw_align = None;
    }

    pub fn build(
        &mut self,
        f: &Feedback,
        motion: &Motion,
        frame: usize,
        hold_clamp: bool,
        meta: &BumiMetadata,
    ) -> Result<(Vec<f32>, [f32; 670], [f32; 160]), String> {
        let (q_native, qd_native, imu_raw, gyro) = measured_native(f);
        let imu_q = unit(imu_raw)?;
        let q_can = meta.to_canonical(&q_native, false);
        let qd_can = meta.to_canonical(&qd_native, true);
        let gravity = rotate(inv(imu_q), [0.0, 0.0, -1.0]);

        let mut step = [0.0f32; 93];
        for c in 0..29 {
            if meta.perm[c] >= 0 {
                step[c] = q_can[c] - meta.default_canonical[c];
                step[29 + c] = qd_can[c];
                step[64 + c] = self.previous[c];
            }
        }
        step[58..61].copy_from_slice(&gyro);
        step[61..64].copy_from_slice(&gravity);

        if self.history.is_empty() {
            for _ in 0..10 {
                self.history.extend_from_slice(&step);
            }
        } else {
            self.history.drain(..93);
            self.history.extend_from_slice(&step);
        }

        let idx = frame.min(motion.frames.len() - 1);
        let last = motion.effectors.len() - 1;
        let fb_idx = if hold_clamp {
            idx
        } else {
            idx.saturating_sub(1)
        };
        let align = match self.yaw_align {
            Some(a) => a,
            None => {
                let a = unit(mul(
                    yaw(motion.frames[idx].pelvis_quaternion)?,
                    inv(yaw(imu_q)?),
                ))?;
                self.yaw_align = Some(a);
                a
            }
        };
        let aligned_pelvis_q = unit(mul(align, imu_q))?;

        // Local FK with pelvis at origin, then reconstruct world pelvis position per deployment guide:
        // - XY Re-locate: anchor current pelvis XY to reference root XY at `fb_idx` (`t - Δt`),
        //   which is algebraically identical in `global_ref_feedback` to setting robot XY = (0, 0)
        //   and subtracting `p_ref_root_xy(t - Δt)` from all 4 target window frames (zero XY drift).
        // - Z height (no re-locate): stance-foot ground contact assumption with fixed ankle sole height:
        //   `z_hat = BUMI_ANKLE_SOLE_Z - min(z_la_rel, z_ra_rel)`.
        let (aligned_anchor_q, mut actual_effectors) =
            bumi_fk([0.0; 3], aligned_pelvis_q, &q_native)?;
        let min_foot_rel_z = actual_effectors[0].position[2].min(actual_effectors[1].position[2]);
        let fb_ref_xy = motion.frames[fb_idx].pelvis_position;
        let pelvis_pos = [
            fb_ref_xy[0],
            fb_ref_xy[1],
            (BUMI_ANKLE_SOLE_Z - min_foot_rel_z).clamp(0.15, 0.70),
        ];
        for eff in &mut actual_effectors {
            eff.position[0] += pelvis_pos[0];
            eff.position[1] += pelvis_pos[1];
            eff.position[2] += pelvis_pos[2];
        }

        let goal = motion_goal(&motion.frames, idx, aligned_anchor_q)?;

        let remaining = if hold_clamp {
            3
        } else {
            last.saturating_sub(fb_idx)
        };
        let targets = [
            motion.effectors[fb_idx],
            motion.effectors[(fb_idx + 1).min(last)],
            motion.effectors[(fb_idx + 2).min(last)],
            motion.effectors[(fb_idx + 3).min(last)],
        ];
        let feedback = global_ref_feedback(actual_effectors, aligned_pelvis_q, targets, remaining);

        Ok((self.history.clone(), goal, feedback))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::bumi::Motor;

    fn make_feedback(q_native: &[f32; 21], quat_wxyz: [f32; 4]) -> Feedback {
        let mut motors: [Motor; 21] = std::array::from_fn(|i| Motor {
            motor_id: i as u16,
            pos: 0.0,
            vel: 0.0,
            tau: 0.0,
            temperature: 25,
            error: 0,
        });
        for (i, &q) in q_native.iter().enumerate() {
            motors[NATIVE_TO_HARDWARE[i]].pos = q as f64;
        }
        Feedback {
            sequence: 1,
            received_at_ns: 1,
            ori_xyzw: [
                quat_wxyz[1] as f64,
                quat_wxyz[2] as f64,
                quat_wxyz[3] as f64,
                quat_wxyz[0] as f64,
            ],
            angular_vel: [0.0; 3],
            linear_acc: [0.0, 0.0, 9.81],
            motors,
            workmode: 0,
            battery: serde_json::json!({"soc": 80.0}),
            mode_attempts_blocked: 0,
            dds_writes_blocked: 0,
        }
    }

    fn v2_model_dir() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/bumi/models/bumi-40000-deploy-20261123-v2")
    }

    #[test]
    fn bumi_fk_matches_v2_npz_and_xy_relocate_has_zero_drift() {
        let dir = v2_model_dir();
        if !dir.exists() {
            return;
        }
        let meta = BumiMetadata::load(&dir.join("model/metadata.json"), "").unwrap();
        let (cat, motions) = load_catalog(&dir.join("motions/catalog.json"), "", &meta).unwrap();
        assert_eq!(cat.clips.len(), 5);

        let dance_idx = cat
            .clips
            .iter()
            .position(|c| c.name == "dance1_subject2")
            .unwrap();
        let m = &motions[dance_idx];
        let (anchor_q, eff) = bumi_fk(
            m.frames[0].pelvis_position,
            m.frames[0].pelvis_quaternion,
            &m.native_q0,
        )
        .unwrap();
        for i in 0..4 {
            for a in 0..3 {
                let err = (eff[i].position[a] - m.effectors[0][i].position[a]).abs();
                assert!(
                    err < 5e-3,
                    "effector {i} axis {a}: fk={} npz={} err={err}",
                    eff[i].position[a],
                    m.effectors[0][i].position[a]
                );
            }
        }
        let dot: f32 = anchor_q
            .iter()
            .zip(m.frames[0].anchor_quaternion)
            .map(|(a, b)| a * b)
            .sum::<f32>()
            .abs();
        assert!(dot > 0.999, "anchor quat dot={dot}");

        // Verify XY Re-locate algebraic equivalence and zero accumulated drift:
        // Inject a large crouched/tilted perturbation at frame 0, then evaluate at frame 640
        // with exact reference pose for frame 639 (`fb_idx = 639`).
        let mut features = Features::default();
        let mut perturbed_q = m.native_q0;
        perturbed_q[12] += 0.35; // deep left knee bend
        perturbed_q[18] += 0.35; // deep right knee bend
        let fb0 = make_feedback(&perturbed_q, m.frames[0].pelvis_quaternion);
        let _ = features.build(&fb0, m, 0, false, &meta).unwrap();

        // Build exact native joint vector for frame 639 from canonical `m.frames[639].q`.
        let fb_idx = 639usize;
        let mut q_639 = [0.0f32; 21];
        for c in 0..29 {
            if meta.perm[c] >= 0 {
                q_639[meta.perm[c] as usize] =
                    (m.frames[fb_idx].q[c] - meta.offset[c]) / meta.sign[c];
            }
        }
        let fb_640 = make_feedback(&q_639, m.frames[fb_idx].pelvis_quaternion);
        let (_, _, ref_fb) = features.build(&fb_640, m, fb_idx + 1, false, &meta).unwrap();

        // Compute explicit XY-relocated reference feedback: robot XY = (0,0), targets XY -= ref_root_xy(fb_idx).
        let align = features.yaw_align.unwrap();
        let aligned_q = unit(mul(align, m.frames[fb_idx].pelvis_quaternion)).unwrap();
        let (_, mut local_eff) = bumi_fk([0.0; 3], aligned_q, &q_639).unwrap();
        let z_hat = (BUMI_ANKLE_SOLE_Z
            - local_eff[0].position[2].min(local_eff[1].position[2]))
        .clamp(0.15, 0.70);
        for e in &mut local_eff {
            e.position[2] += z_hat;
        }
        let ref_xy = m.frames[fb_idx].pelvis_position;
        let mut shifted_targets = [
            m.effectors[fb_idx],
            m.effectors[fb_idx + 1],
            m.effectors[fb_idx + 2],
            m.effectors[fb_idx + 3],
        ];
        for frame_t in &mut shifted_targets {
            for e in frame_t {
                e.position[0] -= ref_xy[0];
                e.position[1] -= ref_xy[1];
            }
        }
        let expected_fb = global_ref_feedback(local_eff, aligned_q, shifted_targets, 100);
        for i in 0..160 {
            let diff = (ref_fb[i] - expected_fb[i]).abs();
            assert!(
                diff < 1e-5,
                "ref_feedback[{i}] mismatch: got={} expected={} diff={diff}",
                ref_fb[i],
                expected_fb[i]
            );
        }

        // Also check that for `neutral` frame after a crouched perturbation, Z height matches
        // neutral pelvis Z within 1 mm (no permanent anchor contamination).
        let neutral_idx = cat.clips.iter().position(|c| c.name == "neutral").unwrap();
        let nm = &motions[neutral_idx];
        let mut nf = Features::default();
        let crouch_fb = make_feedback(&perturbed_q, nm.frames[0].pelvis_quaternion);
        let _ = nf.build(&crouch_fb, nm, 0, true, &meta).unwrap();
        let upright_fb = make_feedback(&nm.native_q0, nm.frames[0].pelvis_quaternion);
        let (_, _, neutral_ref_fb) = nf.build(&upright_fb, nm, 1, true, &meta).unwrap();
        // At neutral upright pose, all 4 effector position errors at frame 0 must be < 1 mm!
        for body in 0..4 {
            for axis in 0..3 {
                let err = neutral_ref_fb[body * 9 + axis].abs();
                assert!(
                    err < 1e-3,
                    "neutral body {body} axis {axis} err={err}m (Z anchor contaminated?)"
                );
            }
        }
    }

    #[test]
    fn bumi_fk_matches_v7_20000_all_16_clips() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/bumi/models/bumi-v7-20000-deploy-20261211");
        if !dir.exists() {
            return;
        }
        let meta = BumiMetadata::load(&dir.join("model/metadata.json"), "").unwrap();
        let (cat, motions) = load_catalog(&dir.join("motions/catalog.json"), "", &meta).unwrap();
        assert_eq!(cat.clips.len(), 16);

        for (clip, m) in cat.clips.iter().zip(motions.iter()) {
            let (anchor_q, eff) = bumi_fk(
                m.frames[0].pelvis_position,
                m.frames[0].pelvis_quaternion,
                &m.native_q0,
            )
            .unwrap();
            for i in 0..4 {
                for a in 0..3 {
                    let err = (eff[i].position[a] - m.effectors[0][i].position[a]).abs();
                    assert!(
                        err < 5e-3,
                        "{} effector {i} axis {a}: fk={} npz={} err={err}",
                        clip.name,
                        eff[i].position[a],
                        m.effectors[0][i].position[a]
                    );
                }
            }
            let dot: f32 = anchor_q
                .iter()
                .zip(m.frames[0].anchor_quaternion)
                .map(|(a, b)| a * b)
                .sum::<f32>()
                .abs();
            assert!(dot > 0.999, "{} anchor quat dot={dot}", clip.name);

            let mut features = Features::default();
            let fb = make_feedback(&m.native_q0, m.frames[0].pelvis_quaternion);
            let (hist, goal, ref_fb) = features
                .build(&fb, m, 0, clip.name == "neutral", &meta)
                .unwrap();
            assert_eq!(hist.len(), 930);
            assert!(hist.iter().chain(goal.iter()).chain(ref_fb.iter()).all(|x| x.is_finite()));
        }
    }

    #[test]
    fn bumi_fk_matches_v7_20000_20261212_all_17_clips() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/bumi/models/bumi-v7-20000-deploy-20261212");
        if !dir.exists() {
            return;
        }
        let meta = BumiMetadata::load(&dir.join("model/metadata.json"), "").unwrap();
        let (cat, motions) = load_catalog(&dir.join("motions/catalog.json"), "", &meta).unwrap();
        assert_eq!(cat.clips.len(), 17);
        assert!(cat.clips.iter().any(|c| c.name == "motiondecode_dance_Pendulum_Shake_2_81574456"));

        for (clip, m) in cat.clips.iter().zip(motions.iter()) {
            let (anchor_q, eff) = bumi_fk(
                m.frames[0].pelvis_position,
                m.frames[0].pelvis_quaternion,
                &m.native_q0,
            )
            .unwrap();
            for i in 0..4 {
                for a in 0..3 {
                    let err = (eff[i].position[a] - m.effectors[0][i].position[a]).abs();
                    assert!(
                        err < 5e-3,
                        "{} effector {i} axis {a}: fk={} npz={} err={err}",
                        clip.name,
                        eff[i].position[a],
                        m.effectors[0][i].position[a]
                    );
                }
            }
            let dot: f32 = anchor_q
                .iter()
                .zip(m.frames[0].anchor_quaternion)
                .map(|(a, b)| a * b)
                .sum::<f32>()
                .abs();
            assert!(dot > 0.999, "{} anchor quat dot={dot}", clip.name);
        }
    }
}

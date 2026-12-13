//! BlinkMorph v2/kp10 features. All poses at this boundary are metres and wxyz.
use serde_json::Value;

pub const FIVE_POINTS: [usize; 5] = [0, 7, 8, 20, 21];
#[derive(Clone, Debug)]
pub struct RobotProfile {
    pub native_joint_names: Vec<String>,
    pub default_joint_pos: Vec<f32>,
    pub action_scale: Vec<f32>,
    pub perm: [i32; 29],
    pub sign: [f32; 29],
    pub offset: [f32; 29],
    pub imu_body: String,
    pub anchor_body: String,
    fk: Value,
}
#[derive(Clone, Debug)]
pub struct HumanGoal {
    pub features: [f32; 2160],
    pub heading: [f32; 60],
    pub point_mask: [bool; 24],
    pub frame_mask: [bool; 10],
    pub heading_mask: bool,
}
/// Model-space pose at the standing reference; no device tracking claims.
#[derive(Clone, Debug)]
pub struct HumanPose {
    pub positions: [[f32; 3]; 24],
    pub rotations: [[f32; 4]; 24],
}
#[derive(Clone, Debug)]
pub struct HumanNeutralAlignment {
    source_pelvis_xy: [f32; 2],
    z_offset: f32,
    reference: HumanPose,
    world_rotation: [f32; 4],
}
impl HumanNeutralAlignment {
    pub fn new(source: HumanPose, reference: HumanPose) -> Result<Self, String> {
        for pose in [&source, &reference] {
            for slot in FIVE_POINTS {
                finite(&pose.positions[slot])?;
                unit(pose.rotations[slot])?;
            }
        }
        let body = |pose: &HumanPose| yaw(unit(mul(pose.rotations[0], smpl_rest_inverse()))?);
        let world_rotation = mul(body(&reference)?, inv(body(&source)?));
        let source_pelvis_xy = [source.positions[0][0], source.positions[0][1]];
        let z_offset = reference.positions[0][2] - source.positions[0][2];
        Ok(Self {
            source_pelvis_xy,
            z_offset,
            reference,
            world_rotation,
        })
    }
    /// Rigid world-yaw, XY origin, and vertical rebase anchored on the initial pelvis.
    /// Preserves calibrated limb offsets and joint orientations without welding t=0 hand poses.
    pub fn apply(&self, source: &HumanPose) -> Result<HumanPose, String> {
        let mut pose = self.reference.clone();
        for slot in FIVE_POINTS {
            finite(&source.positions[slot])?;
            let rel = [
                source.positions[slot][0] - self.source_pelvis_xy[0],
                source.positions[slot][1] - self.source_pelvis_xy[1],
                source.positions[slot][2] + self.z_offset,
            ];
            let rotated = rotate(self.world_rotation, [rel[0], rel[1], 0.]);
            pose.positions[slot] = [
                self.reference.positions[0][0] + rotated[0],
                self.reference.positions[0][1] + rotated[1],
                rel[2],
            ];
            pose.rotations[slot] = unit(mul(self.world_rotation, unit(source.rotations[slot])?))?;
        }
        Ok(pose)
    }
    pub fn rebase(&self, source: HumanPose) -> Result<Self, String> {
        Self::new(source, self.reference.clone())
    }
}
#[derive(Clone, Debug)]
pub struct MotionFrame {
    pub q: [f32; 29],
    pub qd: [f32; 29],
    pub pelvis_position: [f32; 3],
    pub pelvis_quaternion: [f32; 4],
    pub anchor_position: [f32; 3],
    pub anchor_quaternion: [f32; 4],
}
#[derive(Default)]
pub struct ObservationHistory {
    frames: Vec<[f32; 93]>,
    sequence: Option<u64>,
}
impl RobotProfile {
    /// Parse the robot section without changing the training JSON or its statistics.
    pub fn from_json(v: &Value) -> Result<Self, String> {
        let r = v.get("robot").ok_or("Missing robot profile")?;
        let native_joint_names: Vec<String> =
            serde_json::from_value(r["native_joint_names"].clone()).map_err(|e| e.to_string())?;
        let default_joint_pos: Vec<f32> =
            serde_json::from_value(r["default_joint_pos"].clone()).map_err(|e| e.to_string())?;
        let action_scale: Vec<f32> =
            serde_json::from_value(r["action_scale"].clone()).map_err(|e| e.to_string())?;
        let perm: [i32; 29] =
            serde_json::from_value(r["translator"]["perm"].clone()).map_err(|e| e.to_string())?;
        let sign: [f32; 29] =
            serde_json::from_value(r["translator"]["sign"].clone()).map_err(|e| e.to_string())?;
        let offset: [f32; 29] =
            serde_json::from_value(r["translator"]["offset"].clone()).map_err(|e| e.to_string())?;
        let n = native_joint_names.len();
        if n == 0 || n > 29 || default_joint_pos.len() != n || action_scale.len() != n {
            return Err("Invalid native profile dimensions".into());
        }
        let mut names = std::collections::HashSet::new();
        if native_joint_names
            .iter()
            .any(|x| x.is_empty() || !names.insert(x))
        {
            return Err("Invalid/duplicate native joint name".into());
        }
        finite(&default_joint_pos)?;
        finite(&action_scale)?;
        finite(&sign)?;
        finite(&offset)?;
        if action_scale.iter().any(|x| *x <= 0.) || sign.iter().any(|x| x.abs() != 1.) {
            return Err("Invalid action scale or translator sign".into());
        }
        let mut covered = vec![false; n];
        for index in perm {
            if index == -1 {
                continue;
            }
            if index < 0 || index as usize >= n || covered[index as usize] {
                return Err("Invalid/duplicate translator permutation".into());
            }
            covered[index as usize] = true;
        }
        if covered.iter().any(|x| !*x) {
            return Err("Unmapped native joint".into());
        }
        let imu_body = r["imu_body"]
            .as_str()
            .filter(|x| !x.is_empty())
            .ok_or("Missing IMU body")?
            .to_owned();
        let anchor_body = r["anchor_body"]
            .as_str()
            .filter(|x| !x.is_empty())
            .ok_or("Missing anchor body")?
            .to_owned();
        let p = Self {
            native_joint_names,
            default_joint_pos,
            action_scale,
            perm,
            sign,
            offset,
            imu_body,
            anchor_body,
            fk: r["fk"].clone(),
        };
        p.anchor_quaternion([1., 0., 0., 0.], &vec![0.; n])?;
        Ok(p)
    }
    pub fn canonical(&self, native: &[f32], velocity: bool) -> Result<[f32; 29], String> {
        if native.len() != self.native_joint_names.len() {
            return Err("Wrong native joint count".into());
        }
        finite(native)?;
        Ok(std::array::from_fn(|c| {
            if self.perm[c] < 0 {
                0.
            } else {
                self.sign[c] * native[self.perm[c] as usize]
                    + if velocity { 0. } else { self.offset[c] }
            }
        }))
    }
    /// q and qd already use calibrated native joint coordinates; gyro is in pelvis.
    pub fn observation(
        &self,
        q: &[f32],
        qd: &[f32],
        gyro: [f32; 3],
        pelvis_quat: [f32; 4],
        previous: [f32; 29],
    ) -> Result<[f32; 93], String> {
        let q = self.canonical(q, false)?;
        let qd = self.canonical(qd, true)?;
        let q0 = self.canonical(&self.default_joint_pos, false)?;
        finite(&gyro)?;
        finite(&previous)?;
        let gravity = rotate(inv(unit(pelvis_quat)?), [0., 0., -1.]);
        let mut out = [0.; 93];
        for c in 0..29 {
            if self.perm[c] >= 0 {
                out[c] = q[c] - q0[c];
                out[29 + c] = qd[c];
                out[64 + c] = previous[c];
            }
        }
        out[58..61].copy_from_slice(&gyro);
        out[61..64].copy_from_slice(&gravity);
        finite(&out)?;
        Ok(out)
    }
    pub fn action_to_native(&self, action: &[f32; 29]) -> Result<Vec<f32>, String> {
        finite(action)?;
        let mut out = self.default_joint_pos.clone();
        for c in 0..29 {
            if self.perm[c] >= 0 {
                let n = self.perm[c] as usize;
                out[n] += self.sign[c] * action[c] * self.action_scale[n];
            }
        }
        finite(&out)?;
        Ok(out)
    }
    pub fn native_to_action(&self, native: &[f32]) -> Result<[f32; 29], String> {
        if native.len() != self.native_joint_names.len() {
            return Err("Wrong native joint count".into());
        }
        finite(native)?;
        let action = std::array::from_fn(|c| {
            if self.perm[c] < 0 {
                0.
            } else {
                let n = self.perm[c] as usize;
                self.sign[c] * (native[n] - self.default_joint_pos[n]) / self.action_scale[n]
            }
        });
        finite(&action)?;
        Ok(action)
    }
    /// Full same-body FK. Position provenance belongs to the caller: a reference
    /// pelvis height produces reference geometry, never a measured root position.
    pub fn anchor_pose(
        &self,
        pelvis_position: [f32; 3],
        pelvis: [f32; 4],
        q_native: &[f32],
    ) -> Result<([f32; 3], [f32; 4]), String> {
        self.fk_pose(pelvis_position, pelvis, q_native, true)
    }
    /// FK from the actual pelvis orientation and measured waist angles.
    pub fn anchor_quaternion(
        &self,
        pelvis: [f32; 4],
        q_native: &[f32],
    ) -> Result<[f32; 4], String> {
        self.fk_pose([0.; 3], pelvis, q_native, false)
            .map(|pose| pose.1)
    }
    fn fk_pose(
        &self,
        pelvis_position: [f32; 3],
        pelvis: [f32; 4],
        q_native: &[f32],
        positions_required: bool,
    ) -> Result<([f32; 3], [f32; 4]), String> {
        finite(&pelvis_position)?;
        let pelvis = unit(pelvis)?;
        if q_native.len() != self.native_joint_names.len() {
            return Err("Wrong FK native joint count".into());
        }
        finite(q_native)?;
        let bodies = self.fk["bodies"].as_array().ok_or("Missing FK bodies")?;
        let anchor = self.fk["anchor"].as_u64().ok_or("Missing FK anchor")? as usize;
        if bodies.is_empty() || bodies.len() > 64 || anchor >= bodies.len() {
            return Err("Invalid FK anchor/body count".into());
        }
        let mut orientations = Vec::with_capacity(bodies.len());
        let mut positions: Vec<[f32; 3]> = Vec::with_capacity(bodies.len());
        for (i, b) in bodies.iter().enumerate() {
            let parent = b["parent"].as_i64().ok_or("Missing FK parent")?;
            let local_position: [f32; 3] = if positions_required {
                serde_json::from_value(b["pos"].clone()).map_err(|e| e.to_string())?
            } else {
                [0.; 3]
            };
            finite(&local_position)?;
            let mut local =
                unit(serde_json::from_value(b["quat"].clone()).map_err(|e| e.to_string())?)?;
            for j in b["joints"].as_array().ok_or("Missing FK joints")? {
                let n = j["native_index"]
                    .as_u64()
                    .ok_or("Invalid FK native_index")? as usize;
                if n >= q_native.len() {
                    return Err("FK joint outside native profile".into());
                }
                if let Some(name) = j["name"].as_str() {
                    if name != self.native_joint_names[n] {
                        return Err("FK joint name/index mismatch".into());
                    }
                }
                let axis: [f32; 3] =
                    serde_json::from_value(j["axis"].clone()).map_err(|e| e.to_string())?;
                finite(&axis)?;
                let norm = axis.iter().map(|x| x * x).sum::<f32>().sqrt();
                if (norm - 1.).abs() > 1e-3 {
                    return Err("FK axis must be unit".into());
                }
                let reference = j["ref"].as_f64().ok_or("Invalid FK joint reference")? as f32;
                if !reference.is_finite() {
                    return Err("Nonfinite FK reference".into());
                }
                let half = (q_native[n] - reference) * 0.5;
                let s = half.sin();
                local = mul(local, [half.cos(), axis[0] * s, axis[1] * s, axis[2] * s]);
            }
            let (parent_position, parent_orientation) = if i == 0 && parent == -1 {
                (pelvis_position, pelvis)
            } else if parent >= 0 && (parent as usize) < i {
                (positions[parent as usize], orientations[parent as usize])
            } else {
                return Err("Invalid FK parent order".into());
            };
            let offset = rotate(parent_orientation, local_position);
            positions.push(std::array::from_fn(|axis| {
                parent_position[axis] + offset[axis]
            }));
            orientations.push(unit(mul(parent_orientation, local))?);
        }
        if bodies[anchor]["name"] != self.anchor_body || bodies[0]["name"] != self.imu_body {
            return Err("FK root/anchor body mismatch".into());
        }
        finite(&positions[anchor])?;
        Ok((positions[anchor], orientations[anchor]))
    }
}
impl ObservationHistory {
    /// Reject duplicate/out-of-order samples before mutating the episode history.
    pub fn push(&mut self, sequence: u64, frame: [f32; 93]) -> Result<[f32; 930], String> {
        finite(&frame)?;
        if self.sequence.is_some_and(|s| sequence <= s) {
            return Err("Observation sequence did not advance".into());
        }
        if self.frames.is_empty() {
            self.frames.resize(10, frame);
        } else {
            self.frames.rotate_left(1);
            self.frames[9] = frame;
        }
        self.sequence = Some(sequence);
        let mut out = [0.; 930];
        for (i, f) in self.frames.iter().enumerate() {
            out[i * 93..(i + 1) * 93].copy_from_slice(f);
        }
        Ok(out)
    }
    pub fn reset(&mut self) {
        self.frames.clear();
        self.sequence = None;
    }
}
/// Reconstruct unnormalised training features from the packed pose golden format.
pub fn human_goal_from_raw(raw: &[f32]) -> Result<HumanGoal, String> {
    human_goal_with_heading(raw, [1., 0., 0., 0.])
}

pub(super) fn smpl_rest_inverse() -> [f32; 4] {
    let half = std::f32::consts::FRAC_PI_4;
    mul([half.cos(), -half.sin(), 0., 0.], [half.cos(), 0., 0., -half.sin()])
}

pub fn align_h1_heading(
    human_pelvis: [f32; 4],
    robot_anchor: [f32; 4],
) -> Result<[f32; 4], String> {
    let human_body = unit(mul(unit(human_pelvis)?, smpl_rest_inverse()))?;
    Ok(mul(yaw(unit(robot_anchor)?)?, inv(yaw(human_body)?)))
}

fn human_goal_with_heading(raw: &[f32], heading_offset: [f32; 4]) -> Result<HumanGoal, String> {
    if raw.len() != 1684 {
        return Err("Human raw goal must contain 1684 values".into());
    }
    finite(raw)?;
    let robot = unit(raw[1680..].try_into().unwrap())?;
    let pelvis = unit(raw[3..7].try_into().unwrap())?;
    let heading_inv = inv(yaw(pelvis)?);
    let origin = [raw[0], raw[1], 0.];
    let undo = smpl_rest_inverse();
    let heading_offset = unit(heading_offset)?;
    let mut out = HumanGoal {
        features: [0.; 2160],
        heading: [0.; 60],
        point_mask: [false; 24],
        frame_mask: [false; 10],
        heading_mask: true,
    };
    for slot in FIVE_POINTS {
        out.point_mask[slot] = true;
    }
    out.frame_mask[0] = true;
    for f in 0..10 {
        for slot in 0..24 {
            let i = (f * 24 + slot) * 7;
            let j = (f * 24 + slot) * 9;
            let p = rotate(
                heading_inv,
                [raw[i] - origin[0], raw[i + 1] - origin[1], raw[i + 2]],
            );
            let q = unit(raw[i + 3..i + 7].try_into().unwrap())?;
            out.features[j..j + 3].copy_from_slice(&p);
            out.features[j + 3..j + 9].copy_from_slice(&rot6(mul(heading_inv, q)));
        }
        let i = f * 24 * 7 + 3;
        let human_pelvis = unit(raw[i..i + 4].try_into().unwrap())?;
        out.heading[f * 6..f * 6 + 6]
            .copy_from_slice(&rot6(mul(inv(robot), mul(heading_offset, mul(human_pelvis, undo)))));
    }
    finite(&out.features)?;
    finite(&out.heading)?;
    Ok(out)
}
/// Five-point causal H1. Future data is finite repeated padding with frame mask off.
/// Caller must enforce source freshness, roles and calibration before this math API.
pub fn human_h1(
    pos: &[[f32; 3]; 24],
    quat: &[[f32; 4]; 24],
    robot_anchor: [f32; 4],
) -> Result<HumanGoal, String> {
    human_h1_with_heading(pos, quat, robot_anchor, [1., 0., 0., 0.])
}

pub fn human_h1_with_heading(
    pos: &[[f32; 3]; 24],
    quat: &[[f32; 4]; 24],
    robot_anchor: [f32; 4],
    heading_offset: [f32; 4],
) -> Result<HumanGoal, String> {
    let mut raw = [0.; 1684];
    for frame in 0..10 {
        for slot in 0..24 {
            let i = (frame * 24 + slot) * 7;
            raw[i..i + 3].copy_from_slice(&pos[slot]);
            raw[i + 3..i + 7].copy_from_slice(&quat[slot]);
        }
    }
    raw[1680..].copy_from_slice(&robot_anchor);
    human_goal_with_heading(&raw, heading_offset)
}
/// Ten-frame delayed FIFO H10 human goal (`[t, t+20ms, ..., t+180ms]`, all 10
/// frames active) matching the fixed `kp_fixed_horizon = 10` export contract.
pub fn human_h10_with_heading(
    frames: &[HumanPose; 10],
    robot_anchor: [f32; 4],
    heading_offset: [f32; 4],
) -> Result<HumanGoal, String> {
    let mut raw = [0.; 1684];
    for (frame, pose) in frames.iter().enumerate() {
        for slot in 0..24 {
            let i = (frame * 24 + slot) * 7;
            raw[i..i + 3].copy_from_slice(&pose.positions[slot]);
            raw[i + 3..i + 7].copy_from_slice(&pose.rotations[slot]);
        }
    }
    raw[1680..].copy_from_slice(&robot_anchor);
    let mut out = human_goal_with_heading(&raw, heading_offset)?;
    out.frame_mask = [true; 10];
    Ok(out)
}
pub fn motion_goal(
    frames: &[MotionFrame],
    start: usize,
    robot_anchor: [f32; 4],
) -> Result<[f32; 670], String> {
    if frames.is_empty() || start >= frames.len() {
        return Err("Invalid motion reference window".into());
    }
    let robot = unit(robot_anchor)?;
    let first = &frames[start];
    finite(&first.pelvis_position)?;
    let y_inv = inv(yaw(unit(first.pelvis_quaternion)?)?);
    let origin = [first.pelvis_position[0], first.pelvis_position[1], 0.];
    let mut out = [0.; 670];
    for k in 0..10 {
        let f = &frames[start.saturating_add(k).min(frames.len() - 1)];
        finite(&f.q)?;
        finite(&f.qd)?;
        finite(&f.anchor_position)?;
        let i = k * 67;
        out[i..i + 29].copy_from_slice(&f.q);
        out[i + 29..i + 58].copy_from_slice(&f.qd);
        let p = rotate(
            y_inv,
            [
                f.anchor_position[0] - origin[0],
                f.anchor_position[1] - origin[1],
                f.anchor_position[2],
            ],
        );
        out[i + 58..i + 61].copy_from_slice(&p);
        out[i + 61..i + 67].copy_from_slice(&rot6(mul(inv(robot), unit(f.anchor_quaternion)?)));
    }
    finite(&out)?;
    Ok(out)
}
fn finite(values: &[f32]) -> Result<(), String> {
    if values.iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err("Nonfinite feature input".into())
    }
}
pub(crate) fn unit(q: [f32; 4]) -> Result<[f32; 4], String> {
    finite(&q)?;
    let norm = q.iter().map(|x| x * x).sum::<f32>().sqrt();
    if !norm.is_finite() || norm < 1e-6 || (norm - 1.).abs() > 1e-3 {
        return Err("Invalid unit quaternion".into());
    }
    Ok(q.map(|x| x / norm))
}
pub(crate) fn inv(q: [f32; 4]) -> [f32; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}
pub(crate) fn mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [w, x, y, z] = a;
    let [v, i, j, k] = b;
    [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]
}
pub(crate) fn rotate(q: [f32; 4], v: [f32; 3]) -> [f32; 3] {
    let r = mul(mul(q, [0., v[0], v[1], v[2]]), inv(q));
    [r[1], r[2], r[3]]
}
pub(crate) fn yaw(q: [f32; 4]) -> Result<[f32; 4], String> {
    let [w, x, y, z] = q;
    let forward_x = 1. - 2. * (y * y + z * z);
    let forward_y = 2. * (w * z + x * y);
    if forward_x.hypot(forward_y) < 1e-6 {
        return Err("Degenerate pelvis heading".into());
    }
    let half = forward_y.atan2(forward_x) * 0.5;
    Ok([half.cos(), 0., 0., half.sin()])
}
fn rot6(q: [f32; 4]) -> [f32; 6] {
    let [w, x, y, z] = q;
    let scale = 2. / q.iter().map(|v| v * v).sum::<f32>();
    [
        1. - scale * (y * y + z * z),
        scale * (x * y - w * z),
        scale * (x * y + w * z),
        1. - scale * (x * x + z * z),
        scale * (x * z - w * y),
        scale * (y * z + w * x),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    fn profile_json() -> Value {
        let perm: Vec<i32> = (0..29)
            .map(|i| match i {
                12 => 13,
                13 => 12,
                14 | 19 | 20 | 21 | 26 | 27 | 28 => -1,
                15..=18 => i - 1,
                22..=25 => i - 4,
                _ => i,
            })
            .collect();
        serde_json::json!({"robot":{"native_joint_names":(0..22).map(|n|format!("joint{n}")).collect::<Vec<_>>(),"default_joint_pos":vec![0.1;22],"action_scale":vec![0.25;22],"translator":{"perm":perm,"sign":vec![1.;29],"offset":vec![0.;29]},"imu_body":"pelvis","anchor_body":"torso_link","fk":{"bodies":[{"name":"pelvis","parent":-1,"quat":[1.,0.,0.,0.],"joints":[]},{"name":"torso_link","parent":0,"quat":[1.,0.,0.,0.],"joints":[{"native_index":12,"axis":[1.,0.,0.],"ref":0.}]}],"anchor":1}}})
    }
    #[test]
    fn q1_mapping_missing_slots_and_previous_raw() {
        let p = RobotProfile::from_json(&profile_json()).unwrap();
        let mut q = vec![0.1; 22];
        q[12] = 0.7;
        q[13] = 0.8;
        let obs = p
            .observation(&q, &vec![2.; 22], [0.; 3], [1., 0., 0., 0.], [3.; 29])
            .unwrap();
        assert!((obs[12] - 0.7).abs() < 1e-6);
        assert!((obs[13] - 0.6).abs() < 1e-6);
        for c in [14, 19, 20, 21, 26, 27, 28] {
            assert_eq!(obs[c], 0.);
            assert_eq!(obs[29 + c], 0.);
            assert_eq!(obs[64 + c], 0.);
        }
        assert_eq!(&obs[61..64], &[0., 0., -1.]);
        assert_eq!(obs[64], 3.);
        let a = p.action_to_native(&[2.; 29]).unwrap();
        assert_eq!(a.len(), 22);
        assert!((a[12] - 0.6).abs() < 1e-6);
        let recovered = p.native_to_action(&a).unwrap();
        for (i, channel) in recovered.iter().enumerate() {
            assert_eq!(*channel, if p.perm[i] < 0 { 0. } else { 2. });
        }
    }
    #[test]
    fn reject_duplicate_map_names_and_nonfinite_action() {
        let mut v = profile_json();
        v["robot"]["translator"]["perm"][1] = 0.into();
        assert!(RobotProfile::from_json(&v).is_err());
        let mut v = profile_json();
        v["robot"]["native_joint_names"][1] = "joint0".into();
        assert!(RobotProfile::from_json(&v).is_err());
        let p = RobotProfile::from_json(&profile_json()).unwrap();
        let mut a = [0.; 29];
        a[14] = f32::NAN;
        assert!(p.action_to_native(&a).is_err());
        assert!(p
            .observation(&[0.; 21], &[0.; 22], [0.; 3], [1., 0., 0., 0.], [0.; 29])
            .is_err());
    }
    #[test]
    fn history_prefill_order_reject_duplicates_without_mutation() {
        let mut h = ObservationHistory::default();
        let first = h.push(5, [1.; 93]).unwrap();
        assert!(first.iter().all(|x| *x == 1.));
        assert!(h.push(5, [7.; 93]).is_err());
        let next = h.push(6, [2.; 93]).unwrap();
        assert_eq!(next[0], 1.);
        assert_eq!(next[837], 2.);
        let mut f = [3.; 93];
        f[0] = f32::NAN;
        assert!(h.push(7, f).is_err());
        assert!(h.push(7, [3.; 93]).is_ok());
        h.reset();
        assert!(h.push(0, [4.; 93]).unwrap().iter().all(|x| *x == 4.));
    }
    #[test]
    fn h1_entry_alignment_removes_initial_yaw_offset_without_changing_pose_or_mask() {
        let mut p = [[0.; 3]; 24];
        p[0] = [0., 0., 0.9];
        p[7] = [0.2, 0., 0.09];
        let mut q = [[1., 0., 0., 0.]; 24];
        q[0] = inv(smpl_rest_inverse());
        let angle: f32 = 41.0_f32.to_radians() * 0.5;
        let robot = [angle.cos(), 0., 0., angle.sin()];
        let before = human_h1(&p, &q, robot).unwrap();
        let offset = align_h1_heading(q[0], robot).unwrap();
        let aligned = human_h1_with_heading(&p, &q, robot, offset).unwrap();
        assert_eq!(before.features, aligned.features);
        assert_eq!(aligned.frame_mask, std::array::from_fn(|i| i == 0));
        let identity = rot6([1., 0., 0., 0.]);
        assert!(aligned.heading[..6].iter().zip(identity).all(|(a, b)| (*a - b).abs() < 1e-6));
        q[0] = mul(robot, q[0]);
        let turned = human_h1_with_heading(&p, &q, robot, offset).unwrap();
        assert!((turned.heading[2] - (2. * angle).sin()).abs() < 1e-6);
    }
    #[test]
    fn human_h1_masks_preserve_z_and_rot6d_rows() {
        let mut p = [[0.; 3]; 24];
        p[0] = [4., 5., 1.];
        p[7] = [5., 5., 0.2];
        let g = human_h1(&p, &[[1., 0., 0., 0.]; 24], [1., 0., 0., 0.]).unwrap();
        assert_eq!(g.point_mask.iter().filter(|x| **x).count(), 5);
        assert_eq!(g.frame_mask.iter().filter(|x| **x).count(), 1);
        assert_eq!(&g.features[..9], &[0., 0., 1., 1., 0., 0., 1., 0., 0.]);
        assert_eq!(&g.features[63..66], &[1., 0., 0.2]);
        assert!(g.heading_mask);
        assert!(g
            .features
            .iter()
            .chain(g.heading.iter())
            .all(|x| x.is_finite()));
        let mut q = [[1., 0., 0., 0.]; 24];
        q[7] = [0.; 4];
        assert!(human_h1(&p, &q, [1., 0., 0., 0.]).is_err());
        let mut p_bad = p;
        p_bad[23][0] = f32::NAN;
        assert!(human_h1(&p_bad, &[[1., 0., 0., 0.]; 24], [1., 0., 0., 0.]).is_err());
    }
    #[test]
    fn motion_current_window_clamp_and_z() {
        let f = MotionFrame {
            q: [2.; 29],
            qd: [3.; 29],
            pelvis_position: [4., 5., 1.],
            pelvis_quaternion: [1., 0., 0., 0.],
            anchor_position: [5., 7., 1.3],
            anchor_quaternion: [1., 0., 0., 0.],
        };
        let g = motion_goal(&[f], 0, [1., 0., 0., 0.]).unwrap();
        assert_eq!(&g[58..61], &[1., 2., 1.3]);
        assert_eq!(&g[61..67], &[1., 0., 0., 1., 0., 0.]);
        assert_eq!(&g[..67], &g[603..]);
        assert!(motion_goal(&[], 0, [1., 0., 0., 0.]).is_err());
    }
    #[test]
    fn fk_composes_measured_root_and_waist_and_rejects_bad_tree() {
        let p = RobotProfile::from_json(&profile_json()).unwrap();
        let mut q = vec![0.; 22];
        q[12] = std::f32::consts::FRAC_PI_2;
        let half = std::f32::consts::FRAC_PI_4;
        let anchor = p
            .anchor_quaternion([half.cos(), 0., 0., half.sin()], &q)
            .unwrap();
        for (a, b) in anchor.iter().zip([0.5, 0.5, 0.5, 0.5]) {
            assert!((a - b).abs() < 1e-6);
        }
        let mut bad = profile_json();
        bad["robot"]["fk"]["bodies"][1]["parent"] = 1.into();
        assert!(RobotProfile::from_json(&bad).is_err());
        assert!(p.anchor_quaternion([0.; 4], &q).is_err());
    }
    #[test]
    fn motion_starts_at_current_reference_and_rotates_by_first_reference_yaw() {
        let half = std::f32::consts::FRAC_PI_4;
        let mut frames = Vec::new();
        for i in 0..3 {
            frames.push(MotionFrame {
                q: [i as f32; 29],
                qd: [0.; 29],
                pelvis_position: [10., 20., 1.],
                pelvis_quaternion: [half.cos(), 0., 0., half.sin()],
                anchor_position: [10., 21., 1.3],
                anchor_quaternion: [1., 0., 0., 0.],
            });
        }
        let out = motion_goal(&frames, 1, [1., 0., 0., 0.]).unwrap();
        assert_eq!(out[0], 1.);
        assert_eq!(out[67], 2.);
        assert_eq!(out[603], 2.);
        assert!((out[58] - 1.).abs() < 1e-6);
        assert!(out[59].abs() < 1e-6);
        assert!((out[60] - 1.3).abs() < 1e-6);
        assert!(motion_goal(&frames, 3, [1., 0., 0., 0.]).is_err());
    }
    #[test]
    #[ignore = "requires model package; set BLINKMORPH_PACKAGE"]
    fn supplied_human_raw_golden() {
        use ndarray::Array2;
        use ndarray_npy::NpzReader;
        let root = std::env::var("BLINKMORPH_PACKAGE").expect("BLINKMORPH_PACKAGE");
        for robot in ["q1", "bumi", "g1"] {
            let value: Value = serde_json::from_slice(
                &std::fs::read(format!("{root}/model/{robot}/{robot}.json")).unwrap(),
            )
            .unwrap();
            let profile = RobotProfile::from_json(&value).unwrap();
            let anchor = profile
                .anchor_quaternion([1., 0., 0., 0.], &profile.default_joint_pos)
                .unwrap();
            assert!(anchor.iter().all(|x| x.is_finite()));
            let mut npz = NpzReader::new(
                std::fs::File::open(format!("{root}/validation/{robot}-parity-inputs.npz"))
                    .unwrap(),
            )
            .unwrap();
            let raw: Array2<f32> = npz.by_name("raw_human_goal").unwrap();
            let feat: Array2<f32> = npz.by_name("goal_human").unwrap();
            let heading: Array2<f32> = npz.by_name("human_heading").unwrap();
            for row in 0..raw.nrows() {
                let g = human_goal_from_raw(raw.row(row).as_slice().unwrap()).unwrap();
                for (a, b) in g
                    .features
                    .iter()
                    .zip(feat.row(row).iter())
                    .chain(g.heading.iter().zip(heading.row(row).iter()))
                {
                    assert!((a - b).abs() < 1e-4, "{robot} row {row}: {a} vs {b}");
                }
            }
        }
    }
}

#[cfg(test)]
mod neutral_alignment_tests {
    use super::*;
    #[test]
    fn neutral_mapping_preserves_body_local_limbs_turns_and_rebases_after_recenter() {
        let smpl_rest = [0.5, 0.5, 0.5, 0.5];
        let mut reference = HumanPose {
            positions: [[0., 0., 0.85]; 24],
            rotations: [smpl_rest; 24],
        };
        reference.positions[7] = [0., 0.10, 0.08];
        reference.positions[8] = [0., -0.10, 0.08];
        reference.positions[20] = [0.05, 0.26, 0.78];
        reference.positions[21] = [0.05, -0.26, 0.78];

        // Start with operator facing +45 deg, elevated by +0.15m, and holding hands in front of chest (NOT arms down).
        let q45 = [0.9238795, 0., 0., 0.3826834];
        let mut source = HumanPose {
            positions: [[1.0, 2.0, 1.0]; 24],
            rotations: [mul(q45, smpl_rest); 24],
        };
        source.positions[7] = [1.0, 2.0, 0.23];
        source.positions[8] = [1.0, 2.0, 0.23];
        // Left wrist near chest at t=0
        let chest_l = rotate(q45, [0.10, 0.04, 0.06]);
        source.positions[20] = [1.0 + chest_l[0], 2.0 + chest_l[1], 1.0 + chest_l[2]];
        source.positions[21] = [1.0, 2.0, 1.05];

        let alignment = HumanNeutralAlignment::new(source.clone(), reference.clone()).unwrap();
        let aligned0 = alignment.apply(&source).unwrap();
        // Pelvis rebases to reference origin and height.
        for a in 0..3 {
            assert!((aligned0.positions[0][a] - reference.positions[0][a]).abs() < 1e-5);
        }
        // Ankles shift rigidly by the same z_offset (-0.15m) -> 0.08m.
        assert!((aligned0.positions[7][2] - 0.08).abs() < 1e-5);
        // Left wrist is NOT welded to arms-down (+0.26 lateral); it stays at its true chest offset (+0.10 fwd, +0.04 left).
        assert!((aligned0.positions[20][0] - 0.10).abs() < 1e-5);
        assert!((aligned0.positions[20][1] - 0.04).abs() < 1e-5);

        // Now turn +90 deg and raise left arm straight forward (+0.55m forward, +0.20m left, +0.30m up).
        let q90 = [std::f32::consts::FRAC_1_SQRT_2, 0., 0., std::f32::consts::FRAC_1_SQRT_2];
        let mut turned = source.clone();
        let q_now = mul(q90, q45);
        turned.rotations[0] = mul(q_now, smpl_rest);
        let fwd_raise = rotate(q_now, [0.55, 0.20, 0.30]);
        turned.positions[20] = [
            turned.positions[0][0] + fwd_raise[0],
            turned.positions[0][1] + fwd_raise[1],
            turned.positions[0][2] + fwd_raise[2],
        ];
        let aligned_turn = alignment.apply(&turned).unwrap();
        let goal = human_h1(&aligned_turn.positions, &aligned_turn.rotations, [1., 0., 0., 0.]).unwrap();
        // In model heading frame: +X = left, -Y = forward, +Z = up.
        let lw = &goal.features[20 * 9..20 * 9 + 3];
        assert!((lw[0] - 0.20).abs() < 1e-4, "left lateral should stay +0.20, got {}", lw[0]);
        assert!((lw[1] - (-0.55)).abs() < 1e-4, "forward raise should stay -0.55, got {}", lw[1]);
        assert!((lw[2] - 1.15).abs() < 1e-4, "height should be 0.85+0.30=1.15, got {}", lw[2]);

        // Rebase resets pelvis origin to reference pelvis.
        let rebased = alignment.rebase(turned.clone()).unwrap().apply(&turned).unwrap();
        for a in 0..3 {
            assert!((rebased.positions[0][a] - reference.positions[0][a]).abs() < 1e-5);
        }
    }
}

//! RPent 5-point Mimic v1 state projection, validation, mapping, and summary tracking.
use super::{
    compact::{global_ref_feedback, WorldPose},
    features::{inv, mul, rotate, smpl_rest_inverse, unit, yaw, HumanPose, RobotProfile, FIVE_POINTS},
};
use serde::{Deserialize, Serialize};

pub const FIVE_POINT_NAMES: [&str; 5] = [
    "pelvis",
    "left_ankle",
    "right_ankle",
    "left_wrist",
    "right_wrist",
];

pub const MAX_TRAJECTORY_FRAMES: usize = 750;
pub const CONTROL_HZ: u32 = 50;
pub const TAIL_REPEAT_FRAMES: usize = 10;
pub const MAX_STEP_SPEED_MPS: f32 = 1.5;
pub const MIN_PELVIS_Z_M: f32 = 0.22;
pub const MAX_PELVIS_Z_M: f32 = 0.49;
pub const MAX_FRAME0_DEVIATION_M: f32 = 0.15;
pub const MAX_TILT_DEG: f32 = 55.0;
pub const FALL_PELVIS_MIN_Z_M: f32 = 0.12;
pub const FALL_PELVIS_MAX_Z_M: f32 = 0.65;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FivePointState {
    pub embodiment: String,
    pub backend: String,
    pub control_step: u64,
    pub sim_time_s: f64,
    pub pelvis_z_m: f32,
    pub pelvis_yaw_deg: f32,
    pub torso_tilt_deg: f32,
    pub fallen: bool,
    pub fall_reason: Option<String>,
    pub terminated: bool,
    pub truncated: bool,
    pub five_point_names: [String; 5],
    pub five_point_pos_w: [[f32; 3]; 5],
    pub five_point_quat_w: [[f32; 4]; 5],
    pub five_point_local_pos: [[f32; 3]; 5],
    pub five_point_local_quat: [[f32; 4]; 5],
    pub neutral_local_pos: [[f32; 3]; 5],
    pub neutral_local_quat: [[f32; 4]; 5],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TrackingErrorMap {
    pub pelvis: f32,
    pub left_ankle: f32,
    pub right_ankle: f32,
    pub left_wrist: f32,
    pub right_wrist: f32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExecutionSummary {
    pub trajectory_id: String,
    pub requested_steps: usize,
    pub executed_steps: usize,
    pub duration_s: f64,
    pub survived: bool,
    pub fall_time_s: Option<f64>,
    pub fall_reason: Option<String>,
    pub pelvis_net_displacement_local_m: [f32; 3],
    pub pelvis_dyaw_deg: f32,
    pub pelvis_min_z_m: f32,
    pub pelvis_max_z_m: f32,
    pub ankle_max_z_m: f32,
    pub wrist_max_z_m: f32,
    pub wrist_min_gap_m: f32,
    pub mean_tracking_error_m: TrackingErrorMap,
    pub max_tracking_error_m: TrackingErrorMap,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RpentTaskSnapshot {
    pub task_id: String,
    pub kind: String,
    pub status: String,
    pub error: Option<String>,
    pub summary: Option<ExecutionSummary>,
    pub terminated: bool,
    pub truncated: bool,
}

#[derive(Clone, Debug)]
pub struct RobotToHumanMapper {
    robot_neutral_pos: [[f32; 3]; 5],
    _robot_neutral_quat: [[f32; 4]; 5],
    human_neutral: HumanPose,
    scale_inv: f32,
    link_to_human_quat: [[f32; 4]; 5],
}

impl RobotToHumanMapper {
    pub fn new(
        robot_neutral_pos: [[f32; 3]; 5],
        robot_neutral_quat: [[f32; 4]; 5],
        human_neutral: HumanPose,
    ) -> Result<Self, String> {
        let r_pelvis_yaw = yaw(unit(robot_neutral_quat[0])?)?;
        let r_origin = [robot_neutral_pos[0][0], robot_neutral_pos[0][1], 0.0];
        let mut r_local_pos = [[0.0f32; 3]; 5];
        let mut r_local_quat = [[1.0f32, 0.0, 0.0, 0.0]; 5];
        for i in 0..5 {
            r_local_pos[i] = rotate(
                inv(r_pelvis_yaw),
                [
                    robot_neutral_pos[i][0] - r_origin[0],
                    robot_neutral_pos[i][1] - r_origin[1],
                    robot_neutral_pos[i][2],
                ],
            );
            r_local_quat[i] = unit(mul(inv(r_pelvis_yaw), unit(robot_neutral_quat[i])?))?;
        }

        let h_pelvis = human_neutral.positions[0];
        let h_l_ankle = human_neutral.positions[7];
        let h_r_ankle = human_neutral.positions[8];
        // `human_neutral` uses FLU positions (+X forward, +Y left) with SMPL body rotations
        // (`q_flu * smpl_rest`). Strip `smpl_rest` before extracting body heading yaw.
        let rest_inv = smpl_rest_inverse();
        let h_pelvis_body = unit(mul(unit(human_neutral.rotations[0])?, rest_inv))?;
        let h_pelvis_yaw = yaw(h_pelvis_body)?;
        let h_origin = [h_pelvis[0], h_pelvis[1], 0.0];
        let mut aligned_human = human_neutral.clone();
        for &slot in &FIVE_POINTS {
            aligned_human.positions[slot] = rotate(
                inv(h_pelvis_yaw),
                [
                    human_neutral.positions[slot][0] - h_origin[0],
                    human_neutral.positions[slot][1] - h_origin[1],
                    human_neutral.positions[slot][2],
                ],
            );
            aligned_human.rotations[slot] =
                unit(mul(inv(h_pelvis_yaw), unit(human_neutral.rotations[slot])?))?;
        }
        let robot_span = r_local_pos[0][2] - r_local_pos[1][2].min(r_local_pos[2][2]);
        let human_span = h_pelvis[2] - h_l_ankle[2].min(h_r_ankle[2]);
        let scale_inv = if robot_span > 0.1 && human_span > 0.2 {
            (human_span / robot_span).clamp(1.0, 3.0)
        } else {
            2.2
        };

        let mut link_to_human_quat = [[1.0f32, 0.0, 0.0, 0.0]; 5];
        for (i, &slot) in FIVE_POINTS.iter().enumerate() {
            link_to_human_quat[i] = unit(mul(inv(r_local_quat[i]), aligned_human.rotations[slot]))?;
        }

        Ok(Self {
            robot_neutral_pos: r_local_pos,
            _robot_neutral_quat: r_local_quat,
            human_neutral: aligned_human,
            scale_inv,
            link_to_human_quat,
        })
    }

    pub fn to_human_pose(
        &self,
        robot_pos_w: &[[f32; 3]; 5],
        robot_quat_w: &[[f32; 4]; 5],
    ) -> Result<HumanPose, String> {
        let mut pose = self.human_neutral.clone();
        let pelvis_yaw = yaw(unit(robot_quat_w[0])?)?;
        for (i, &slot) in FIVE_POINTS.iter().enumerate() {
            // Scale displacement relative to pelvis + neutral height so human scale matches training.
            let dp_world = [
                robot_pos_w[i][0] - robot_pos_w[0][0],
                robot_pos_w[i][1] - robot_pos_w[0][1],
                robot_pos_w[i][2] - self.robot_neutral_pos[0][2],
            ];
            let neutral_dp = rotate(
                pelvis_yaw,
                [
                    self.robot_neutral_pos[i][0] - self.robot_neutral_pos[0][0],
                    self.robot_neutral_pos[i][1] - self.robot_neutral_pos[0][1],
                    self.robot_neutral_pos[i][2] - self.robot_neutral_pos[0][2],
                ],
            );
            let h_base = rotate(
                pelvis_yaw,
                [
                    self.human_neutral.positions[slot][0],
                    self.human_neutral.positions[slot][1],
                    self.human_neutral.positions[slot][2],
                ],
            );
            let rel_dp = [
                dp_world[0] - neutral_dp[0],
                dp_world[1] - neutral_dp[1],
                if i == 0 {
                    dp_world[2]
                } else {
                    robot_pos_w[i][2] - self.robot_neutral_pos[i][2]
                },
            ];
            pose.positions[slot] = [
                robot_pos_w[0][0] * self.scale_inv + h_base[0] + rel_dp[0] * self.scale_inv,
                robot_pos_w[0][1] * self.scale_inv + h_base[1] + rel_dp[1] * self.scale_inv,
                if i == 0 {
                    self.human_neutral.positions[0][2] + rel_dp[2] * self.scale_inv
                } else {
                    (self.human_neutral.positions[slot][2] + rel_dp[2] * self.scale_inv).max(0.0)
                },
            ];
            pose.rotations[slot] = unit(mul(unit(robot_quat_w[i])?, self.link_to_human_quat[i]))?;
        }
        Ok(pose)
    }
}

/// Align odometry world Z so the lowest ankle sits at the model's neutral ground
/// clearance when idle, freezing the calibrated offset during active execution.
pub fn calibrate_world_z_offset(
    pos_w: &mut [[f32; 3]; 5],
    odom_valid: bool,
    locked: bool,
    neutral_ankle_z: f32,
    z_offset: &mut f32,
) {
    if !odom_valid {
        return;
    }
    if !locked {
        let raw_min_ankle_z = pos_w[1][2].min(pos_w[2][2]);
        *z_offset = neutral_ankle_z - raw_min_ankle_z;
    }
    for slot in pos_w.iter_mut() {
        slot[2] += *z_offset;
    }
}

pub fn to_local_five_point(
    pos_w: &[[f32; 3]; 5],
    quat_w: &[[f32; 4]; 5],
) -> Result<([[f32; 3]; 5], [[f32; 4]; 5]), String> {
    let pelvis_yaw = yaw(unit(quat_w[0])?)?;
    let inv_yaw = inv(pelvis_yaw);
    let origin = [pos_w[0][0], pos_w[0][1], 0.0];
    let mut local_pos = [[0.0f32; 3]; 5];
    let mut local_quat = [[1.0f32, 0.0, 0.0, 0.0]; 5];
    for i in 0..5 {
        local_pos[i] = rotate(
            inv_yaw,
            [
                pos_w[i][0] - origin[0],
                pos_w[i][1] - origin[1],
                pos_w[i][2] - origin[2],
            ],
        );
        local_quat[i] = unit(mul(inv_yaw, unit(quat_w[i])?))?;
    }
    Ok((local_pos, local_quat))
}

pub fn quat_yaw_rad(q: [f32; 4]) -> f32 {
    let [w, x, y, z] = q;
    let forward_x = 1.0 - 2.0 * (y * y + z * z);
    let forward_y = 2.0 * (w * z + x * y);
    forward_y.atan2(forward_x)
}

pub fn wrap_deg(deg: f32) -> f32 {
    let mut d = deg % 360.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d < -180.0 {
        d += 360.0;
    }
    d
}

pub fn tilt_deg_from_quat(q: [f32; 4]) -> f32 {
    let [_, x, y, _] = q;
    let up_z = (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0);
    up_z.acos().to_degrees()
}

pub fn compute_torso_tilt_deg(
    profile: &RobotProfile,
    pelvis_quat: [f32; 4],
    q_native: &[f32; 22],
) -> f32 {
    profile
        .anchor_quaternion(pelvis_quat, q_native)
        .map(tilt_deg_from_quat)
        .unwrap_or_else(|_| tilt_deg_from_quat(pelvis_quat))
}

pub fn validate_five_point_trajectory(
    fps: u32,
    pos_w: &[[[f32; 3]; 5]],
    quat_w: &mut [[[f32; 4]; 5]],
    current_pos_w: Option<&[[f32; 3]; 5]>,
) -> Result<(), String> {
    if fps != CONTROL_HZ {
        return Err(format!("invalid_fps:{fps}:expected_{CONTROL_HZ}"));
    }
    let t = pos_w.len();
    if t == 0 || t > MAX_TRAJECTORY_FRAMES || quat_w.len() != t {
        return Err(format!(
            "invalid_trajectory_length:{t}:must_be_1..={MAX_TRAJECTORY_FRAMES}"
        ));
    }
    for (frame_idx, (p_frame, q_frame)) in pos_w.iter().zip(quat_w.iter_mut()).enumerate() {
        for slot in 0..5 {
            if p_frame[slot].iter().any(|v| !v.is_finite()) {
                return Err(format!("nonfinite_position_at_frame_{frame_idx}_slot_{slot}"));
            }
            let q = &mut q_frame[slot];
            if q.iter().any(|v| !v.is_finite()) {
                return Err(format!("nonfinite_quaternion_at_frame_{frame_idx}_slot_{slot}"));
            }
            let norm = q.iter().map(|v| v * v).sum::<f32>().sqrt();
            if !norm.is_finite() || (norm - 1.0).abs() > 0.05 {
                return Err(format!(
                    "unnormalized_quaternion_at_frame_{frame_idx}_slot_{slot}"
                ));
            }
            for v in q.iter_mut() {
                *v /= norm;
            }
        }
        let pz = p_frame[0][2];
        if !(MIN_PELVIS_Z_M..=MAX_PELVIS_Z_M).contains(&pz) {
            return Err(format!(
                "pelvis_z_out_of_range_at_frame_{frame_idx}:{pz:.4}:expected_{MIN_PELVIS_Z_M}..={MAX_PELVIS_Z_M}"
            ));
        }
        if frame_idx > 0 {
            let prev = &pos_w[frame_idx - 1];
            for slot in 0..5 {
                let dist = dist3(p_frame[slot], prev[slot]);
                let speed = dist * (CONTROL_HZ as f32);
                if speed > MAX_STEP_SPEED_MPS {
                    return Err(format!(
                        "step_velocity_exceeded_at_frame_{frame_idx}_slot_{slot}:{speed:.3}_mps_gt_{MAX_STEP_SPEED_MPS}"
                    ));
                }
            }
        }
    }
    if let Some(cur) = current_pos_w {
        let mut max_dev = 0.0f32;
        let mut max_slot = 0usize;
        for slot in 0..5 {
            let d = dist3(pos_w[0][slot], cur[slot]);
            if d > max_dev {
                max_dev = d;
                max_slot = slot;
            }
        }
        if max_dev > MAX_FRAME0_DEVIATION_M {
            return Err(format!(
                "frame0_fk_deviation_too_large_slot_{max_slot}:{max_dev:.4}m_gt_{MAX_FRAME0_DEVIATION_M}m"
            ));
        }
    }
    Ok(())
}

fn dist3(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

pub struct ActiveFivePointTrajectory {
    pub task_id: String,
    pub trajectory_id: String,
    pub pos_w: Vec<[[f32; 3]; 5]>,
    pub quat_w: Vec<[[f32; 4]; 5]>,
    pub return_to_neutral: bool,
    pub step: usize,
    start_pelvis_pos: Option<[f32; 3]>,
    start_pelvis_yaw_rad: Option<f32>,
    last_pelvis_pos: [f32; 3],
    last_pelvis_yaw_rad: f32,
    pelvis_min_z_m: f32,
    pelvis_max_z_m: f32,
    ankle_max_z_m: f32,
    wrist_max_z_m: f32,
    wrist_min_gap_m: f32,
    error_sum: [f64; 5],
    error_max: [f32; 5],
    tracked_steps: usize,
}

impl ActiveFivePointTrajectory {
    pub fn new(
        task_id: String,
        trajectory_id: String,
        pos_w: Vec<[[f32; 3]; 5]>,
        quat_w: Vec<[[f32; 4]; 5]>,
        return_to_neutral: bool,
    ) -> Self {
        Self {
            task_id,
            trajectory_id,
            pos_w,
            quat_w,
            return_to_neutral,
            step: 0,
            start_pelvis_pos: None,
            start_pelvis_yaw_rad: None,
            last_pelvis_pos: [0.0; 3],
            last_pelvis_yaw_rad: 0.0,
            pelvis_min_z_m: f32::INFINITY,
            pelvis_max_z_m: f32::NEG_INFINITY,
            ankle_max_z_m: f32::NEG_INFINITY,
            wrist_max_z_m: f32::NEG_INFINITY,
            wrist_min_gap_m: f32::INFINITY,
            error_sum: [0.0; 5],
            error_max: [0.0; 5],
            tracked_steps: 0,
        }
    }

    pub fn requested_steps(&self) -> usize {
        self.pos_w.len()
    }

    pub fn total_steps(&self) -> usize {
        self.pos_w.len() + TAIL_REPEAT_FRAMES
    }

    pub fn is_finished(&self) -> bool {
        self.step >= self.total_steps()
    }

    pub fn ref_feedback(
        &self,
        current_pos_w: &[[f32; 3]; 5],
        current_quat_w: &[[f32; 4]; 5],
    ) -> [f32; 160] {
        let mut actual = [WorldPose {
            position: [0.0; 3],
            quaternion: [1.0, 0.0, 0.0, 0.0],
            valid: true,
        }; 4];
        for i in 0..4 {
            actual[i] = WorldPose {
                position: current_pos_w[i + 1],
                quaternion: current_quat_w[i + 1],
                valid: true,
            };
        }
        let mut targets = [[WorldPose {
            position: [0.0; 3],
            quaternion: [1.0, 0.0, 0.0, 0.0],
            valid: false,
        }; 4]; 4];
        let last = self.pos_w.len() - 1;
        for offset in 0..4 {
            let idx = (self.step + offset).min(last);
            for ee in 0..4 {
                targets[offset][ee] = WorldPose {
                    position: self.pos_w[idx][ee + 1],
                    quaternion: self.quat_w[idx][ee + 1],
                    valid: true,
                };
            }
        }
        global_ref_feedback(actual, current_quat_w[0], targets, 3)
    }

    pub fn human_window(&self, mapper: &RobotToHumanMapper) -> Result<[HumanPose; 10], String> {
        let last = self.pos_w.len() - 1;
        let mut out = Vec::with_capacity(10);
        for offset in 0..10 {
            let idx = (self.step + offset).min(last);
            out.push(mapper.to_human_pose(&self.pos_w[idx], &self.quat_w[idx])?);
        }
        Ok(out.try_into().map_err(|_| "human_window_len_mismatch")?)
    }

    pub fn record_step(&mut self, measured_pos_w: &[[f32; 3]; 5], measured_quat_w: &[[f32; 4]; 5]) {
        let p = measured_pos_w[0];
        let pyaw = quat_yaw_rad(measured_quat_w[0]);
        if self.start_pelvis_pos.is_none() {
            self.start_pelvis_pos = Some(p);
            self.start_pelvis_yaw_rad = Some(pyaw);
        }
        self.last_pelvis_pos = p;
        self.last_pelvis_yaw_rad = pyaw;
        self.pelvis_min_z_m = self.pelvis_min_z_m.min(p[2]);
        self.pelvis_max_z_m = self.pelvis_max_z_m.max(p[2]);
        self.ankle_max_z_m = self
            .ankle_max_z_m
            .max(measured_pos_w[1][2])
            .max(measured_pos_w[2][2]);
        self.wrist_max_z_m = self
            .wrist_max_z_m
            .max(measured_pos_w[3][2])
            .max(measured_pos_w[4][2]);
        self.wrist_min_gap_m = self
            .wrist_min_gap_m
            .min(dist3(measured_pos_w[3], measured_pos_w[4]));

        let target_idx = self.step.min(self.pos_w.len() - 1);
        for slot in 0..5 {
            let err = dist3(measured_pos_w[slot], self.pos_w[target_idx][slot]);
            self.error_sum[slot] += err as f64;
            self.error_max[slot] = self.error_max[slot].max(err);
        }
        self.tracked_steps += 1;
        self.step += 1;
    }

    pub fn finalize_summary(&self, survived: bool, fall_reason: Option<String>) -> ExecutionSummary {
        let executed = self.step.min(self.pos_w.len());
        let denom = self.tracked_steps.max(1) as f64;
        let disp_local = if let (Some(start_p), Some(start_yaw)) =
            (self.start_pelvis_pos, self.start_pelvis_yaw_rad)
        {
            let dx = self.last_pelvis_pos[0] - start_p[0];
            let dy = self.last_pelvis_pos[1] - start_p[1];
            let dz = self.last_pelvis_pos[2] - start_p[2];
            let c = start_yaw.cos();
            let s = start_yaw.sin();
            [dx * c + dy * s, -dx * s + dy * c, dz]
        } else {
            [0.0; 3]
        };
        let dyaw_deg = self
            .start_pelvis_yaw_rad
            .map(|sy| wrap_deg((self.last_pelvis_yaw_rad - sy).to_degrees()))
            .unwrap_or(0.0);
        ExecutionSummary {
            trajectory_id: self.trajectory_id.clone(),
            requested_steps: self.pos_w.len(),
            executed_steps: executed,
            duration_s: (self.tracked_steps as f64) / (CONTROL_HZ as f64),
            survived,
            fall_time_s: if survived {
                None
            } else {
                Some((self.tracked_steps as f64) / (CONTROL_HZ as f64))
            },
            fall_reason,
            pelvis_net_displacement_local_m: disp_local,
            pelvis_dyaw_deg: dyaw_deg,
            pelvis_min_z_m: if self.pelvis_min_z_m.is_finite() {
                self.pelvis_min_z_m
            } else {
                0.0
            },
            pelvis_max_z_m: if self.pelvis_max_z_m.is_finite() {
                self.pelvis_max_z_m
            } else {
                0.0
            },
            ankle_max_z_m: if self.ankle_max_z_m.is_finite() {
                self.ankle_max_z_m
            } else {
                0.0
            },
            wrist_max_z_m: if self.wrist_max_z_m.is_finite() {
                self.wrist_max_z_m
            } else {
                0.0
            },
            wrist_min_gap_m: if self.wrist_min_gap_m.is_finite() {
                self.wrist_min_gap_m
            } else {
                0.0
            },
            mean_tracking_error_m: TrackingErrorMap {
                pelvis: (self.error_sum[0] / denom) as f32,
                left_ankle: (self.error_sum[1] / denom) as f32,
                right_ankle: (self.error_sum[2] / denom) as f32,
                left_wrist: (self.error_sum[3] / denom) as f32,
                right_wrist: (self.error_sum[4] / denom) as f32,
            },
            max_tracking_error_m: TrackingErrorMap {
                pelvis: self.error_max[0],
                left_ankle: self.error_max[1],
                right_ankle: self.error_max[2],
                left_wrist: self.error_max[3],
                right_wrist: self.error_max[4],
            },
        }
    }
}

pub struct ActiveMotionHold {
    pub task_id: String,
    pub name: String,
    pub target_steps: usize,
    pub trajectory: ActiveFivePointTrajectory,
}

impl ActiveMotionHold {
    pub fn new(
        task_id: String,
        name: String,
        duration_ms: u32,
        neutral_pos_w: [[f32; 3]; 5],
        neutral_quat_w: [[f32; 4]; 5],
    ) -> Self {
        let target_steps = ((duration_ms as f64 / 1000.0) * CONTROL_HZ as f64)
            .round()
            .max(1.0) as usize;
        let traj = ActiveFivePointTrajectory::new(
            task_id.clone(),
            name.clone(),
            vec![neutral_pos_w; target_steps],
            vec![neutral_quat_w; target_steps],
            true,
        );
        Self {
            task_id,
            name,
            target_steps,
            trajectory: traj,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn neutral_pos() -> [[f32; 3]; 5] {
        [
            [0.0, 0.0, 0.42],
            [-0.02, 0.08, 0.044],
            [-0.02, -0.08, 0.044],
            [0.02, 0.16, 0.46],
            [0.02, -0.16, 0.46],
        ]
    }

    fn identity_quats() -> [[f32; 4]; 5] {
        [[1.0, 0.0, 0.0, 0.0]; 5]
    }

    #[test]
    fn validator_accepts_valid_trajectory_and_rejects_bad_frames() {
        let p0 = neutral_pos();
        let mut p1 = p0;
        p1[0][0] += 0.01;
        let mut quats = vec![identity_quats(), identity_quats()];
        assert!(validate_five_point_trajectory(50, &[p0, p1], &mut quats, Some(&p0)).is_ok());

        // Wrong fps
        assert!(validate_five_point_trajectory(30, &[p0], &mut vec![identity_quats()], None).is_err());

        // Excessive frame-0 deviation
        let mut far = p0;
        far[0][0] += 0.25;
        assert!(
            validate_five_point_trajectory(50, &[far], &mut vec![identity_quats()], Some(&p0))
                .is_err()
        );

        // Pelvis too low
        let mut low = p0;
        low[0][2] = 0.15;
        assert!(validate_five_point_trajectory(50, &[low], &mut vec![identity_quats()], None).is_err());

        // Step velocity exceeded (> 1.5 m/s -> > 0.03 m per 20ms step)
        let mut jump = p0;
        jump[3][0] += 0.05;
        assert!(
            validate_five_point_trajectory(50, &[p0, jump], &mut vec![identity_quats(); 2], None)
                .is_err()
        );
    }

    #[test]
    fn summary_tracks_displacement_and_errors() {
        let p0 = neutral_pos();
        let mut p1 = p0;
        p1[0][0] += 0.02;
        let mut traj = ActiveFivePointTrajectory::new(
            "t1".into(),
            "walk".into(),
            vec![p0, p1],
            vec![identity_quats(); 2],
            false,
        );
        traj.record_step(&p0, &identity_quats());
        traj.record_step(&p1, &identity_quats());
        assert_eq!(traj.step, 2);
        let summary = traj.finalize_summary(true, None);
        assert_eq!(summary.requested_steps, 2);
        assert_eq!(summary.executed_steps, 2);
        assert!((summary.pelvis_net_displacement_local_m[0] - 0.02).abs() < 1e-6);
        assert!(summary.mean_tracking_error_m.pelvis < 1e-6);
    }

    #[test]
    fn world_z_calibration_anchors_ground_idle_and_freezes_when_locked() {
        let mut z_offset = 0.0f32;
        let neutral_ankle_z = 0.041053f32;
        // Simulate raw Q1 odometry after standing up from seated boot origin.
        let mut idle_pos = [
            [-0.065, 0.121, 0.151053],
            [-0.152, 0.144, -0.224273],
            [-0.032, 0.016, -0.225757],
            [-0.180, 0.215, 0.198846],
            [0.081, 0.060, 0.191800],
        ];
        calibrate_world_z_offset(&mut idle_pos, true, false, neutral_ankle_z, &mut z_offset);
        assert!((z_offset - 0.26681).abs() < 1e-4);
        assert!((idle_pos[0][2] - 0.417863).abs() < 1e-4);
        assert!((idle_pos[2][2] - neutral_ankle_z).abs() < 1e-5);
        assert!(validate_five_point_trajectory(
            50,
            &[idle_pos],
            &mut vec![identity_quats()],
            Some(&idle_pos)
        )
        .is_ok());

        // While locked (executing trajectory), lifting left ankle by 8 cm must NOT shift ground Z.
        let mut step_pos = [
            [-0.065, 0.121, 0.151053],
            [-0.152, 0.144, -0.144273],
            [-0.032, 0.016, -0.225757],
            [-0.180, 0.215, 0.198846],
            [0.081, 0.060, 0.191800],
        ];
        let locked_before = z_offset;
        calibrate_world_z_offset(&mut step_pos, true, true, neutral_ankle_z, &mut z_offset);
        assert_eq!(z_offset, locked_before);
        assert!((step_pos[1][2] - (neutral_ankle_z + 0.08 + 0.001484)).abs() < 1e-4);

        // Fallback odometry (`odom_valid=false`) does not apply stale odom offset.
        let mut fallback_pos = neutral_pos();
        calibrate_world_z_offset(&mut fallback_pos, false, true, neutral_ankle_z, &mut z_offset);
        assert!((fallback_pos[0][2] - 0.42).abs() < 1e-6);
    }

    #[test]
    fn robot_to_human_mapper_preserves_flu_axes_and_zero_heading_error() {
        use crate::blinkmorph_features::human_h10_with_heading;

        let smpl_rest = [0.5f32, 0.5, 0.5, 0.5];
        let q45 = [0.9238795f32, 0.0, 0.0, 0.3826834];
        let mut human_neutral = HumanPose {
            positions: [[0.0, 0.0, 0.85]; 24],
            rotations: [mul(q45, smpl_rest); 24],
        };
        let offsets = [
            (0, [0.0, 0.0, 0.85]),
            (7, [-0.04, 0.10, 0.0]),
            (8, [-0.11, -0.08, 0.0]),
            (20, [0.06, 0.26, 0.78]),
            (21, [0.05, -0.27, 0.77]),
        ];
        for (slot, off) in offsets {
            let rot = rotate(q45, [off[0], off[1], 0.0]);
            human_neutral.positions[slot] = [1.0 + rot[0], 2.0 + rot[1], off[2]];
        }

        let r_neutral = neutral_pos();
        let mapper = RobotToHumanMapper::new(r_neutral, identity_quats(), human_neutral).unwrap();

        // Robot rotated by +45 deg in world, pushing both wrists +0.10m forward (+X body)
        // and lowering pelvis by -0.10m.
        let mut r_pos_w = [[0.0f32; 3]; 5];
        let r_quat_w = [q45; 5];
        for i in 0..5 {
            let p_rot = rotate(q45, [r_neutral[i][0], r_neutral[i][1], 0.0]);
            r_pos_w[i] = [0.5 + p_rot[0], -0.3 + p_rot[1], r_neutral[i][2]];
        }
        r_pos_w[0][2] -= 0.10;
        let fwd_delta = rotate(q45, [0.10, 0.0, 0.0]);
        for i in [3, 4] {
            r_pos_w[i][0] += fwd_delta[0];
            r_pos_w[i][1] += fwd_delta[1];
        }

        let mapped = mapper.to_human_pose(&r_pos_w, &r_quat_w).unwrap();
        let frames: [HumanPose; 10] = std::array::from_fn(|_| mapped.clone());
        let goal = human_h10_with_heading(&frames, r_quat_w[0], [1.0, 0.0, 0.0, 0.0]).unwrap();

        // heading must be identity [1, 0, 0, 1, 0, 0] (zero spurious yaw error!).
        for (got, exp) in goal.heading[0..6].iter().zip([1.0f32, 0.0, 0.0, 1.0, 0.0, 0.0]) {
            assert!((got - exp).abs() < 1e-4, "heading mismatch: {got} vs {exp}");
        }
        // In model heading frame: +X = left, -Y = forward, +Z = up.
        let l_ank = &goal.features[7 * 9..7 * 9 + 3];
        let r_ank = &goal.features[8 * 9..8 * 9 + 3];
        let l_wri = &goal.features[20 * 9..20 * 9 + 3];
        let r_wri = &goal.features[21 * 9..21 * 9 + 3];
        assert!((l_ank[0] - 0.10).abs() < 1e-4 && (r_ank[0] - (-0.08)).abs() < 1e-4);
        assert!(l_wri[0] > 0.20 && r_wri[0] < -0.20, "left/right wrists swapped: {l_wri:?} {r_wri:?}");
        // Forward (+0.10m * scale_inv) goes into -Y (and neutral was +0.06 -> -0.06), keeping X lateral unchanged.
        assert!(l_wri[1] < -0.20 && r_wri[1] < -0.20, "forward move did not go to -Y: {l_wri:?} {r_wri:?}");
        assert!((l_wri[0] - 0.26).abs() < 1e-3 && (r_wri[0] - (-0.27)).abs() < 1e-3);
        let pelvis_z = goal.features[2];
        assert!(pelvis_z < 0.85 - 0.18, "pelvis Z should lower: {pelvis_z}");
    }
}

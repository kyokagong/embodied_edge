//! Live world-state input and fixed-world feedback for compact motion policies.
//! World odometry is collected natively in Rust via robot-runtime's r2r ROS2
//! subscriptions and delivered inside authenticated Observation frames.
use super::{
    compact::{global_ref_feedback, WorldPose},
    features::{align_h1_heading, inv, mul, rotate, unit, yaw, MotionFrame, RobotProfile},
    package::Package,
};
use edge_core::execution_wire::WorldOdometry;
use serde::Deserialize;
use serde_json::Value;

#[derive(Clone, Debug, serde::Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Topics {
    pub pose: String,
    pub status: String,
}
#[derive(Clone, Deserialize)]
pub struct Pose {
    pub position: [f32; 3],
    pub quaternion: [f32; 4],
    pub frame_id: String,
    pub child_frame_id: String,
    pub source_stamp_ns: String,
}
#[derive(Deserialize)]
struct Joint {
    native_index: usize,
    axis: [f32; 3],
    #[serde(default)]
    pos: [f32; 3],
    #[serde(default)]
    r#ref: f32,
}
#[derive(Deserialize)]
struct Body {
    name: String,
    parent: i32,
    pos: [f32; 3],
    quat: [f32; 4],
    joints: Vec<Joint>,
}
#[derive(Deserialize)]
struct Geometry {
    bodies: Vec<Body>,
    effectors: [usize; 4],
}
impl Geometry {
    fn effectors(&self, root: &Pose, q: &[f32; 22]) -> Result<[WorldPose; 4], String> {
        let mut positions: Vec<[f32; 3]> = Vec::new();
        let mut rotations: Vec<[f32; 4]> = Vec::new();
        for (i, b) in self.bodies.iter().enumerate() {
            let (p, r) = if i == 0 {
                if b.name != "pelvis" {
                    return Err("compact_fk_root_invalid".into());
                }
                (root.position, unit(root.quaternion)?)
            } else {
                if b.parent < 0 || b.parent as usize >= i {
                    return Err("compact_fk_parent_invalid".into());
                }
                let mut offset = b.pos;
                let mut local = unit(b.quat)?;
                for j in &b.joints {
                    let angle =
                        (*q.get(j.native_index).ok_or("compact_fk_joint_invalid")? - j.r#ref) * 0.5;
                    let dr = [
                        angle.cos(),
                        j.axis[0] * angle.sin(),
                        j.axis[1] * angle.sin(),
                        j.axis[2] * angle.sin(),
                    ];
                    let moved = rotate(dr, j.pos);
                    let delta = rotate(local, std::array::from_fn(|a| j.pos[a] - moved[a]));
                    offset = std::array::from_fn(|a| offset[a] + delta[a]);
                    local = mul(local, dr);
                }
                let parent = b.parent as usize;
                let offset = rotate(rotations[parent], offset);
                (
                    std::array::from_fn(|a| positions[parent][a] + offset[a]),
                    unit(mul(rotations[parent], local))?,
                )
            };
            positions.push(p);
            rotations.push(r);
        }
        let mut out = [WorldPose {
            position: [0.; 3],
            quaternion: [1., 0., 0., 0.],
            valid: false,
        }; 4];
        for (i, index) in self.effectors.iter().enumerate() {
            out[i] = WorldPose {
                position: *positions.get(*index).ok_or("compact_fk_effector_missing")?,
                quaternion: rotations[*index],
                valid: true,
            };
        }
        Ok(out)
    }
}
struct Alignment {
    key: String,
    frame: String,
    rotation: [f32; 4],
    translation: [f32; 3],
}
struct HumanRetargetAnchor {
    key: String,
    frame: String,
    yaw_align: [f32; 4],
    scale: f32,
    human_ee_pos: [[f32; 3]; 4],
    human_ee_quat: [[f32; 4]; 4],
    robot_ee_pos: [[f32; 3]; 4],
    robot_ee_quat: [[f32; 4]; 4],
}
pub struct Feedback {
    expected_child: String,
    geometry: ReferenceFeedback,
    world_basis: Option<[f32; 4]>,
    human_anchor: Option<HumanRetargetAnchor>,
}
struct ReferenceFeedback {
    geometry: Geometry,
    alignment: Option<Alignment>,
}
/// Align odometry's horizontal world heading into the SDK IMU world using a
/// yaw-only rotation. A full 3D pitch/roll delta would leak horizontal XY
/// motion or drift into fake vertical Z height changes.
fn apply_imu_world_basis(
    basis: &mut Option<[f32; 4]>,
    actual: &mut Pose,
    pelvis: [f32; 4],
) -> Result<[f32; 4], String> {
    let pelvis = unit(pelvis)?;
    let raw = unit(actual.quaternion)?;
    let rotation = *basis.get_or_insert(unit(mul(yaw(pelvis)?, inv(yaw(raw)?)))?);
    actual.position = rotate(rotation, actual.position);
    actual.quaternion = pelvis;
    Ok(rotation)
}
impl Feedback {
    pub fn start(p: &Package, topics: Option<&Topics>) -> Result<Self, String> {
        let geometry = ReferenceFeedback {
            geometry: serde_json::from_value(p.metadata["robot"]["fk"].clone())
                .map_err(|e| e.to_string())?,
            alignment: None,
        };
        if let Some(topics) = topics {
            if topics.pose != "/embodied_edge/q1/odometry/odom"
                || topics.status != "/embodied_edge/q1/odometry/odom/status"
            {
                return Err("unapproved_q1_odometry_input_topics".into());
            }
        }
        let expected_child = p.metadata["world_odometry"]["expected_child_frame"]
            .as_str()
            .unwrap_or("base_link")
            .into();
        Ok(Self {
            expected_child,
            geometry,
            world_basis: None,
            human_anchor: None,
        })
    }
    pub fn validate_odometry(
        &self,
        odom: Option<&WorldOdometry>,
    ) -> Result<(Pose, Option<u8>, u64), String> {
        let odom = odom.ok_or("mimic_world_odometry_waiting_for_state")?;
        if !odom.valid {
            return Err(format!(
                "mimic_world_odometry_not_ready:status={:?}:age_ms={:.1}",
                odom.estimator_status,
                odom.age_ns as f64 / 1e6
            ));
        }
        if odom.frame_id.is_empty()
            || odom.child_frame_id != self.expected_child
            || odom.position.iter().any(|x| !x.is_finite())
        {
            return Err("mimic_world_odometry_frame_invalid".into());
        }
        unit(odom.quaternion)?;
        Ok((
            Pose {
                position: odom.position,
                quaternion: odom.quaternion,
                frame_id: odom.frame_id.clone(),
                child_frame_id: odom.child_frame_id.clone(),
                source_stamp_ns: odom.source_stamp_ns.clone(),
            },
            odom.estimator_status,
            odom.age_ns,
        ))
    }
    pub fn build(
        &mut self,
        key: &str,
        profile: &RobotProfile,
        q: &[f32; 22],
        pelvis: [f32; 4],
        odom: Option<&WorldOdometry>,
        frames: &[MotionFrame; 4],
        remaining: usize,
    ) -> Result<([f32; 160], Value, [f32; 4]), String> {
        let (mut actual, estimator_status, age_ns) = self.validate_odometry(odom)?;
        let raw_orientation = actual.quaternion;
        if self.geometry.alignment.as_ref().is_none_or(|a| a.key != key) {
            self.world_basis = None;
        }
        // Odometry is expressed in its startup frame; retain the existing SDK
        // pelvis IMU basis for gravity and align horizontal position by yaw only.
        let rotation = apply_imu_world_basis(&mut self.world_basis, &mut actual, pelvis)?;
        let (feedback, mut provenance, model_root) = self
            .geometry
            .build(key, profile, q, frames, remaining, &actual)?;
        provenance["odometry_transport"] = "rust_r2r_sdk_observation".into();
        provenance["odometry_age_ms"] = (age_ns as f64 / 1e6).into();
        provenance["estimator_status"] = serde_json::json!(estimator_status);
        provenance["world_basis_yaw_only"] = true.into();
        provenance["pelvis_orientation_source"] =
            "runtime_imu_legacy_installation_assumption".into();
        provenance["raw_odometry_orientation"] = serde_json::json!(raw_orientation);
        provenance["odometry_to_imu_world_rotation"] = serde_json::json!(rotation);
        Ok((feedback, provenance, model_root))
    }

    /// Build Global + Ref. feedback (`[0, 20, 40, 60] ms`) for live PICO 5-point
    /// delayed-FIFO teleoperation by retargeting human effector deltas
    /// (slots `[7, 8, 20, 21]`: left/right ankle, left/right wrist) from the
    /// natural-standing entry anchor into Q1's episode world frame.
    /// `frames` holds the first 4 frames `[t, t+20ms, t+40ms, t+60ms]` of the
    /// 10-frame (0.2 s) delayed FIFO buffer (or 4 copies when holding).
    pub fn build_live_human_window(
        &mut self,
        key: &str,
        q: &[f32; 22],
        pelvis: [f32; 4],
        odom: Option<&WorldOdometry>,
        frames: &[super::features::HumanPose; 4],
        remaining: usize,
    ) -> Result<([f32; 160], Value, [f32; 4]), String> {
        const HUMAN_EE_SLOTS: [usize; 4] = [7, 8, 20, 21];
        let (mut actual, estimator_status, age_ns) = self.validate_odometry(odom)?;
        let raw_orientation = actual.quaternion;
        if self.human_anchor.as_ref().is_none_or(|a| a.key != key) {
            self.world_basis = None;
        }
        let rotation = apply_imu_world_basis(&mut self.world_basis, &mut actual, pelvis)?;
        let current = self.geometry.geometry.effectors(&actual, q)?;
        if self.human_anchor.as_ref().is_none_or(|a| a.key != key) {
            let f0 = &frames[0];
            let yaw_align = unit(align_h1_heading(f0.rotations[0], actual.quaternion)?)?;
            let mut human_ee_pos = [[0.; 3]; 4];
            let mut human_ee_quat = [[1., 0., 0., 0.]; 4];
            let mut robot_ee_pos = [[0.; 3]; 4];
            let mut robot_ee_quat = [[1., 0., 0., 0.]; 4];
            for (i, slot) in HUMAN_EE_SLOTS.iter().enumerate() {
                if f0.positions[*slot].iter().any(|x| !x.is_finite()) {
                    return Err("live_human_effector_position_invalid".into());
                }
                human_ee_pos[i] = f0.positions[*slot];
                human_ee_quat[i] = unit(f0.rotations[*slot])?;
                robot_ee_pos[i] = current[i].position;
                robot_ee_quat[i] = current[i].quaternion;
            }
            let robot_ankle_z = robot_ee_pos[0][2].min(robot_ee_pos[1][2]);
            let human_ankle_z = human_ee_pos[0][2].min(human_ee_pos[1][2]);
            let robot_span = actual.position[2] - robot_ankle_z;
            let human_span = f0.positions[0][2] - human_ankle_z;
            let scale = if robot_span > 0.2 && human_span > 0.2 {
                (robot_span / human_span).clamp(0.55, 1.05)
            } else {
                0.75
            };
            self.human_anchor = Some(HumanRetargetAnchor {
                key: key.into(),
                frame: actual.frame_id.clone(),
                yaw_align,
                scale,
                human_ee_pos,
                human_ee_quat,
                robot_ee_pos,
                robot_ee_quat,
            });
        }
        let anchor = self.human_anchor.as_ref().unwrap();
        if anchor.frame != actual.frame_id {
            return Err("mimic_odometry_world_frame_changed".into());
        }
        let inv_yaw = inv(anchor.yaw_align);
        let mut targets = [[WorldPose {
            position: [0.; 3],
            quaternion: [1., 0., 0., 0.],
            valid: false,
        }; 4]; 4];
        for (f_idx, pose) in frames.iter().enumerate() {
            for (i, slot) in HUMAN_EE_SLOTS.iter().enumerate() {
                if pose.positions[*slot].iter().any(|x| !x.is_finite()) {
                    return Err("live_human_effector_position_invalid".into());
                }
                let dp_human = [
                    pose.positions[*slot][0] - anchor.human_ee_pos[i][0],
                    pose.positions[*slot][1] - anchor.human_ee_pos[i][1],
                    pose.positions[*slot][2] - anchor.human_ee_pos[i][2],
                ];
                let dp_robot = rotate(anchor.yaw_align, dp_human);
                let target_pos = [
                    anchor.robot_ee_pos[i][0] + anchor.scale * dp_robot[0],
                    anchor.robot_ee_pos[i][1] + anchor.scale * dp_robot[1],
                    anchor.robot_ee_pos[i][2] + anchor.scale * dp_robot[2],
                ];
                let dq_human = mul(unit(pose.rotations[*slot])?, inv(anchor.human_ee_quat[i]));
                let dq_robot = unit(mul(mul(anchor.yaw_align, dq_human), inv_yaw))?;
                let target_quat = unit(mul(dq_robot, anchor.robot_ee_quat[i]))?;
                targets[f_idx][i] = WorldPose {
                    position: target_pos,
                    quaternion: target_quat,
                    valid: true,
                };
            }
        }
        let feedback = global_ref_feedback(current, actual.quaternion, targets, remaining.min(3));
        let provenance = serde_json::json!({
            "source": "live_pico_five_point_h10_fifo_retargeted_ref_feedback",
            "odometry_transport": "rust_r2r_sdk_observation",
            "odometry_age_ms": age_ns as f64 / 1e6,
            "estimator_status": estimator_status,
            "world_basis_yaw_only": true,
            "retarget_scale": anchor.scale,
            "valid_frames": remaining.min(3) + 1,
            "raw_odometry_orientation": raw_orientation,
            "odometry_to_imu_world_rotation": rotation,
        });
        Ok((feedback, provenance, actual.quaternion))
    }
}
impl ReferenceFeedback {
    fn build(
        &mut self,
        key: &str,
        profile: &RobotProfile,
        q: &[f32; 22],
        frames: &[MotionFrame; 4],
        remaining: usize,
        actual: &Pose,
    ) -> Result<([f32; 160], Value, [f32; 4]), String> {
        if self.alignment.as_ref().is_none_or(|a| a.key != key) {
            let rotation = mul(
                yaw(actual.quaternion)?,
                inv(yaw(frames[0].pelvis_quaternion)?),
            );
            let rotated = rotate(rotation, frames[0].pelvis_position);
            self.alignment = Some(Alignment {
                key: key.into(),
                frame: actual.frame_id.clone(),
                rotation,
                translation: std::array::from_fn(|i| actual.position[i] - rotated[i]),
            });
        }
        let a = self.alignment.as_ref().unwrap();
        if a.frame != actual.frame_id {
            return Err("mimic_odometry_world_frame_changed".into());
        }
        let current = self.geometry.effectors(&actual, q)?;
        let mut targets = [[WorldPose {
            position: [0.; 3],
            quaternion: [1., 0., 0., 0.],
            valid: false,
        }; 4]; 4];
        for f in 0..4 {
            let reference = &frames[f];
            let pos = rotate(a.rotation, reference.pelvis_position);
            let pose = Pose {
                position: std::array::from_fn(|i| pos[i] + a.translation[i]),
                quaternion: mul(a.rotation, reference.pelvis_quaternion),
                frame_id: actual.frame_id.clone(),
                child_frame_id: actual.child_frame_id.clone(),
                source_stamp_ns: actual.source_stamp_ns.clone(),
            };
            let mut native = [0.; 22];
            for c in 0..29 {
                if profile.perm[c] >= 0 {
                    native[profile.perm[c] as usize] =
                        (reference.q[c] - profile.offset[c]) / profile.sign[c];
                }
            }
            targets[f] = self.geometry.effectors(&pose, &native)?;
        }
        let value = global_ref_feedback(current, actual.quaternion, targets, remaining);
        let model_root = unit(mul(inv(a.rotation), actual.quaternion))?;
        Ok((
            value,
            serde_json::json!({"source":"native_legged_odometry_estimate","frame_id":actual.frame_id,"child_frame_id":actual.child_frame_id,"source_stamp_ns":actual.source_stamp_ns,"measurement_time_verified":false,"world_alignment_fixed_for_task":true,"world_alignment_rotation":a.rotation,"world_alignment_translation":a.translation,"actual_pelvis_position":actual.position,"actual_pelvis_quaternion":actual.quaternion,"model_pelvis_quaternion":model_root}),
            model_root,
        ))
    }
}

/// Offline FK parity against the supplied world-pose references. No ROS input is started.
pub fn check_reference_geometry(p: &Package) -> Result<Value, String> {
    use ndarray::{Array2, Array3};
    use ndarray_npy::NpzReader;
    let profile = RobotProfile::from_json(&p.metadata)?;
    let geometry: Geometry =
        serde_json::from_value(p.metadata["robot"]["fk"].clone()).map_err(|e| e.to_string())?;
    let catalog: Value = serde_json::from_slice(
        &std::fs::read(p.verified_file("references/catalog.json")?).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut count = 0usize;
    let mut max_position = 0f32;
    let mut max_quaternion = 0f32;
    for row in catalog["clips"]
        .as_array()
        .ok_or("reference_catalog_missing")?
        .iter()
        .filter(|c| c["robot"] == "q1")
    {
        let path = p.verified_file(row["file"].as_str().ok_or("reference_file_missing")?)?;
        let joint_names = super::reference::names(&path, "joint_names")?;
        let body_names = super::reference::names(&path, "body_names")?;
        let order: Vec<usize> = profile
            .native_joint_names
            .iter()
            .map(|n| {
                joint_names
                    .iter()
                    .position(|name| name == n)
                    .ok_or("reference_joint_missing")
            })
            .collect::<Result<_, _>>()?;
        let root = body_names
            .iter()
            .position(|n| n == "pelvis")
            .ok_or("reference_pelvis_missing")?;
        let mut z = NpzReader::new(std::fs::File::open(path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
        let q: Array2<f32> = z.by_name("joint_pos").map_err(|e| e.to_string())?;
        let positions: Array3<f32> = z.by_name("body_pos_w").map_err(|e| e.to_string())?;
        let rotations: Array3<f32> = z.by_name("body_quat_w").map_err(|e| e.to_string())?;
        let mut frames: std::collections::BTreeSet<usize> =
            (0..q.nrows()).step_by((q.nrows() / 40).max(1)).collect();
        frames.insert(q.nrows() - 1);
        for f in frames {
            let native = std::array::from_fn(|i| q[[f, order[i]]]);
            let actual = Pose {
                position: std::array::from_fn(|i| positions[[f, root, i]]),
                quaternion: std::array::from_fn(|i| rotations[[f, root, i]]),
                frame_id: "offline-fixture".into(),
                child_frame_id: "pelvis".into(),
                source_stamp_ns: f.to_string(),
            };
            let got = geometry.effectors(&actual, &native)?;
            let anchor = profile.anchor_pose(actual.position, actual.quaternion, &native)?;
            for (name, pos, quat) in super::compact::EFFECTORS
                .iter()
                .zip(got)
                .map(|(n, v)| (*n, v.position, v.quaternion))
                .chain(std::iter::once(("torso_link", anchor.0, anchor.1)))
            {
                let b = body_names
                    .iter()
                    .position(|n| n == name)
                    .ok_or("reference_body_missing")?;
                for i in 0..3 {
                    max_position = max_position.max((pos[i] - positions[[f, b, i]]).abs());
                }
                let direct = (0..4)
                    .map(|i| (quat[i] - rotations[[f, b, i]]).abs())
                    .fold(0f32, f32::max);
                let negated = (0..4)
                    .map(|i| (quat[i] + rotations[[f, b, i]]).abs())
                    .fold(0f32, f32::max);
                max_quaternion = max_quaternion.max(direct.min(negated));
            }
            count += 1;
        }
    }
    if count == 0 || max_position > 1e-4 || max_quaternion > 1e-4 {
        return Err(format!(
            "compact_fk_reference_mismatch:{count}:{max_position}:{max_quaternion}"
        ));
    }
    Ok(
        serde_json::json!({"samples":count,"max_position_error_m":max_position,"max_quaternion_error":max_quaternion,"source":"supplied_robot_reference_world_poses","live_measurement":false}),
    )
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn imu_gravity_is_preserved_while_odometry_position_uses_a_fixed_yaw_only_basis() {
        let mut basis = None;
        let mut pose = Pose {
            position: [1., 2., 0.5],
            quaternion: [1., 0., 0., 0.],
            frame_id: "odom".into(),
            child_frame_id: "base_link".into(),
            source_stamp_ns: "1".into(),
        };
        // Large pitch/roll tilt + yaw offset between SDK IMU and odometry.
        let pitch = [0.2f32.cos(), 0., 0.2f32.sin(), 0.];
        let yaw_q = [0.25f32.cos(), 0., 0., 0.25f32.sin()];
        let initial = mul(yaw_q, pitch);
        let rotation = apply_imu_world_basis(&mut basis, &mut pose, initial).unwrap();
        assert_eq!(pose.quaternion, initial);
        // Basis rotation must be strictly yaw-only (no x/y tilt components) so Z never leaks.
        assert!(rotation[1].abs() < 1e-6 && rotation[2].abs() < 1e-6);
        assert!((pose.position[2] - 0.5).abs() < 1e-6);
        assert_eq!(pose.position, rotate(rotation, [1., 2., 0.5]));
        let mut next = pose.clone();
        next.position = [3., -1., 0.5];
        next.quaternion = [0.4f32.cos(), 0., 0., 0.4f32.sin()];
        let moved = [0.3f32.cos(), 0., 0.3f32.sin(), 0.];
        assert_eq!(
            apply_imu_world_basis(&mut basis, &mut next, moved).unwrap(),
            rotation
        );
        assert!((next.position[2] - 0.5).abs() < 1e-6);
        assert_eq!(next.position, rotate(rotation, [3., -1., 0.5]));
        assert_eq!(next.quaternion, moved);
    }
    fn fixture() -> (RobotProfile, ReferenceFeedback, MotionFrame, Pose) {
        let metadata = serde_json::json!({"robot":{"native_joint_names":(0..22).map(|i|format!("joint{i}")).collect::<Vec<_>>(),"default_joint_pos":vec![0.;22],"action_scale":vec![1.;22],"canonical_joint_names":(0..29).map(|i|format!("canonical{i}")).collect::<Vec<_>>(),"translator":{"perm":(0..29).map(|i|if i<22{i}else{-1}).collect::<Vec<_>>(),"sign":vec![1.;29],"offset":vec![0.;29]},"imu_body":"pelvis","anchor_body":"pelvis","fk":{"bodies":[{"name":"pelvis","parent":-1,"pos":[0,0,0],"quat":[1,0,0,0],"joints":[]}],"anchor":0,"effectors":[0,0,0,0]}}});
        let profile = RobotProfile::from_json(&metadata).unwrap();
        let feedback = ReferenceFeedback {
            geometry: serde_json::from_value(metadata["robot"]["fk"].clone()).unwrap(),
            alignment: None,
        };
        let frame = MotionFrame {
            q: [0.; 29],
            qd: [0.; 29],
            pelvis_position: [0., 0., 1.],
            pelvis_quaternion: [1., 0., 0., 0.],
            anchor_position: [0., 0., 1.],
            anchor_quaternion: [1., 0., 0., 0.],
        };
        let actual = Pose {
            position: [2., 3., 1.],
            quaternion: [1., 0., 0., 0.],
            frame_id: "odom".into(),
            child_frame_id: "base_link".into(),
            source_stamp_ns: "1".into(),
        };
        (profile, feedback, frame, actual)
    }
    #[test]
    fn world_alignment_is_fixed_and_does_not_erase_actual_translation_or_turns() {
        let (p, mut fb, frame, mut actual) = fixture();
        let frames = std::array::from_fn(|_| frame.clone());
        let (first, _, _) = fb
            .build("task-1", &p, &[0.; 22], &frames, 3, &actual)
            .unwrap();
        assert_eq!(&first[144..], &[1.; 16]);
        assert_eq!(first[0], 0.);
        actual.position[0] += 0.2;
        let (moved, _, _) = fb
            .build("task-1", &p, &[0.; 22], &frames, 3, &actual)
            .unwrap();
        assert!((moved[0] + 0.2).abs() < 1e-6);
        let h = 0.5f32.sqrt();
        actual.quaternion = [h, 0., 0., h];
        let (turned, _, model_root) = fb
            .build("task-1", &p, &[0.; 22], &frames, 0, &actual)
            .unwrap();
        assert!((turned[1] - 0.2).abs() < 1e-6);
        assert!((model_root[3] - h).abs() < 1e-6);
        assert_eq!(&turned[148..], &[0.; 12]);
        actual.frame_id = "different_world".into();
        assert_eq!(
            fb.build("task-1", &p, &[0.; 22], &frames, 3, &actual)
                .unwrap_err(),
            "mimic_odometry_world_frame_changed"
        );
    }
}

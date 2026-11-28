//! H1 input built from the local XR Robotics SDK callback, with PC receive-time provenance.
use crate::v2::{calibration_hash, fixture_config, verified_json};
use edge_core::{
    mocap::{MocapFrame, SourceKind},
    mocap_v2::{
        Calibration, Deadman, Frame, JointCalibration, Point, SourceBinding, VerifiedFivePoints,
        Verifier, FIVE_SLOTS, FRAME_SCHEMA, PROFILE_PC_RECEIVE_TIME,
    },
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

const SOURCE: &str = "pico-local-sdk-receive-time";
const PRODUCER: &str = "xrobotoolkit-pc-callback-receive-time/v2";
const MAX_AGE_NS: u64 = 80_000_000;

/// Training natural standing reference (half_squat hold_frame) in heading frame (+X left, -Y fwd, +Z up).
pub const TRAINING_REF_HEADING_M: [[f64; 3]; 5] = [
    [0.0, 0.0, 0.849],
    [0.102, 0.042, 0.0],
    [-0.084, 0.113, 0.005],
    [0.257, -0.064, 0.785],
    [-0.268, -0.053, 0.774],
];
/// Training natural standing reference wrist quaternions (world Z-up facing +X, wxyz).
const TRAINING_REF_LW_WXYZ: [f64; 4] = [0.682, 0.431, 0.530, -0.260];
const TRAINING_REF_RW_WXYZ: [f64; 4] = [0.284, -0.502, -0.520, -0.630];
/// Standard right-handed PICO Y-up (+X right, +Y up, -Z fwd) -> Z-up (+X fwd, +Y left, +Z up).
const PICO_TO_ZUP_BASIS: [[f64; 3]; 3] = [
    [0.0, 0.0, -1.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
];
/// Exact PICO-to-SMPL post-rotation in Z-up: maps SMPL (+X left, +Y up, +Z fwd) to PICO (-X, +Y, -Z).
const SMPL_REST_WXYZ: [f64; 4] = [0.5, 0.5, 0.5, 0.5];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReceiveTimeCalibration {
    pub device_id: String,
    pub calibration: Calibration,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tracker_layout: Option<String>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CalibrationStandOptions {
    #[serde(default = "default_true")]
    pub auto_scale: bool,
    #[serde(default)]
    pub scale_override: Option<f64>,
    #[serde(default = "default_true")]
    pub auto_waist_yaw: bool,
    #[serde(default)]
    pub waist_yaw_trim_deg: f64,
    #[serde(default = "default_true")]
    pub calibrate_wrists: bool,
    #[serde(default)]
    pub floor_z_offset_m: f64,
    #[serde(default)]
    pub tracker_layout: Option<String>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CalibrationAdjustOptions {
    #[serde(default)]
    pub waist_yaw_trim_deg: f64,
    #[serde(default)]
    pub scale: Option<f64>,
    #[serde(default)]
    pub floor_z_offset_m: f64,
    #[serde(default)]
    pub tracker_layout: Option<String>,
}

fn default_true() -> bool {
    true
}

pub(crate) struct ReceiveTimeInput {
    calibration: Calibration,
    calibrated_device: Option<String>,
    tracker_layout: String,
    initial_stream: String,
    generation: u64,
    verifier: Option<Verifier>,
    latest: Option<VerifiedFivePoints>,
    recent_release: Option<(u64, u64)>,
    trigger: Option<bool>,
    reason: String,
}

impl ReceiveTimeInput {
    pub fn new(stream: String, config: Option<ReceiveTimeCalibration>) -> Result<Self, String> {
        let (calibrated_device, calibration, tracker_layout) = match config {
            Some(config) if !config.device_id.is_empty() => (
                Some(config.device_id),
                config.calibration,
                config
                    .tracker_layout
                    .unwrap_or_else(|| "true_five_point".into()),
            ),
            Some(_) => return Err("receive_time_calibration_device_required".into()),
            None => {
                let mut draft = fixture_config().calibration;
                draft.id = "pc-receive-time-axis-preview".into();
                // Display Z-up before any operator-specific alignment has been measured.
                draft.world_basis = [[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]];
                draft.hash = calibration_hash(&draft);
                (None, draft, "true_five_point".into())
            }
        };
        if calibration.hash != calibration_hash(&calibration)
            || !calibration
                .joints
                .iter()
                .map(|j| j.source_slot)
                .eq(FIVE_SLOTS)
        {
            return Err("receive_time_calibration_hash_or_slots_invalid".into());
        }
        let state = Self {
            calibration,
            calibrated_device,
            tracker_layout,
            initial_stream: stream,
            generation: 1,
            verifier: None,
            latest: None,
            recent_release: None,
            trigger: None,
            reason: "awaiting_sdk_callback".into(),
        };
        state.verifier_for(state.calibrated_device.as_deref().unwrap_or("preview"))?;
        Ok(state)
    }

    pub fn calibration(&self) -> &Calibration {
        &self.calibration
    }

    pub fn tracker_layout(&self) -> &str {
        &self.tracker_layout
    }

    pub fn calibrated_device(&self) -> Option<&str> {
        self.calibrated_device.as_deref()
    }

    pub fn latest_sample(&self, now: u64) -> Option<&VerifiedFivePoints> {
        self.latest
            .as_ref()
            .filter(|v| now >= v.verified_at_receiver_ns && now < v.valid_until_receiver_ns)
    }

    pub fn apply_calibration(&mut self, config: ReceiveTimeCalibration) -> Result<(), String> {
        if config.device_id.is_empty() {
            return Err("receive_time_calibration_device_required".into());
        }
        if config.calibration.hash != calibration_hash(&config.calibration)
            || !config
                .calibration
                .joints
                .iter()
                .map(|j| j.source_slot)
                .eq(FIVE_SLOTS)
        {
            return Err("receive_time_calibration_hash_or_slots_invalid".into());
        }
        let next_gen = self.generation.saturating_add(1);
        let probe = Self {
            calibration: config.calibration.clone(),
            calibrated_device: Some(config.device_id.clone()),
            tracker_layout: config
                .tracker_layout
                .clone()
                .unwrap_or_else(|| self.tracker_layout.clone()),
            initial_stream: self.initial_stream.clone(),
            generation: next_gen,
            verifier: None,
            latest: None,
            recent_release: None,
            trigger: None,
            reason: "calibration_updated".into(),
        };
        probe.verifier_for(&config.device_id)?;
        self.calibration = config.calibration;
        self.calibrated_device = Some(config.device_id);
        if let Some(layout) = config.tracker_layout {
            self.tracker_layout = layout;
        }
        self.generation = next_gen;
        self.verifier = None;
        self.clear_sample("calibration_updated");
        Ok(())
    }

    pub fn diagnostics_json(&self, now: u64) -> Value {
        let sample = self.latest_sample(now);
        let metrics = sample.and_then(heading_diagnostics);
        json!({
            "configured": true,
            "calibrated": self.calibrated_device.is_some(),
            "device_id": self.calibrated_device,
            "tracker_layout": self.tracker_layout,
            "calibration_id": self.calibration.id,
            "calibration_epoch": self.calibration.epoch.to_string(),
            "calibration_hash": self.calibration.hash,
            "scale": self.calibration.scale,
            "world_translation_m": self.calibration.world_translation_m,
            "training_reference_heading_m": TRAINING_REF_HEADING_M,
            "live": metrics,
        })
    }

    fn stream(&self) -> String {
        format!("{}-pc-{}", self.initial_stream, self.generation)
    }

    fn verifier_for(&self, device: &str) -> Result<Verifier, String> {
        Verifier::new_with_profile(
            SourceBinding {
                source_kind: SourceKind::Native,
                producer: PRODUCER.into(),
                producer_verified: true,
                source_id: SOURCE.into(),
                device_id: device.into(),
                stream_id: self.stream(),
                source_clock_id: "pc-sdk-callback-monotonic".into(),
                clock_offset_min_ns: 0,
                clock_offset_max_ns: 0,
                clock_verified: true,
                clock_valid_until_ns: u64::MAX,
            },
            self.calibration.clone(),
            MAX_AGE_NS,
            0,
            PROFILE_PC_RECEIVE_TIME,
        )
    }

    fn clear_sample(&mut self, reason: &str) {
        self.latest = None;
        self.recent_release = None;
        self.trigger = None;
        self.reason = reason.into();
    }

    pub fn source_lost(&mut self, reason: &str) {
        if self.verifier.take().is_some() {
            self.generation = self.generation.saturating_add(1);
        }
        self.clear_sample(reason);
    }

    pub fn ingest(&mut self, frame: &MocapFrame, focused: Option<bool>, now: u64) {
        match self.verify(frame, focused, now) {
            Ok((sample, pressed)) => {
                if !pressed {
                    self.recent_release =
                        Some((sample.packet_sequence, sample.valid_until_receiver_ns));
                }
                self.latest = Some(sample);
                self.trigger = Some(pressed);
                self.reason = "valid_pc_receive_time".into();
            }
            Err(reason) => self.clear_sample(&reason),
        }
    }

    fn verify(
        &mut self,
        frame: &MocapFrame,
        focused: Option<bool>,
        now: u64,
    ) -> Result<(VerifiedFivePoints, bool), String> {
        if focused != Some(true) {
            return Err("xr_app_not_focused".into());
        }
        if self
            .calibrated_device
            .as_ref()
            .is_some_and(|device| device != &frame.device_id)
        {
            return Err("receive_time_calibration_device_mismatch".into());
        }
        let trigger = frame
            .right_controller
            .as_ref()
            .and_then(|controller| controller.trigger)
            .ok_or("right_trigger_missing")?;
        let pressed = match trigger {
            value if value >= 0.75 => true,
            value if value <= 0.20 => false,
            _ => self.trigger.ok_or("right_trigger_indeterminate")?,
        };
        let pose = frame.body.as_ref().ok_or("sdk_body_missing")?;
        let capture_ns = frame
            .capture_monotonic_ns
            .parse::<u64>()
            .map_err(|_| "pc_callback_time_invalid")?;
        let sequence = frame
            .packet_sequence
            .parse::<u64>()
            .map_err(|_| "pc_callback_sequence_invalid")?;
        let points = FIVE_SLOTS
            .iter()
            .map(|&slot| {
                let joint = &pose.joints[usize::from(slot)];
                Point {
                    source_slot: slot,
                    sample_sequence: sequence,
                    sample_source_ns: capture_ns,
                    valid: true,
                    tracked: false,
                    position_m: joint.position_m,
                    quaternion_xyzw: joint.quaternion_xyzw,
                }
            })
            .collect();
        let local_frame = Frame {
            schema: FRAME_SCHEMA.into(),
            profile: PROFILE_PC_RECEIVE_TIME.into(),
            producer: PRODUCER.into(),
            source_id: SOURCE.into(),
            device_id: frame.device_id.clone(),
            stream_id: self.stream(),
            packet_sequence: sequence,
            calibration_id: self.calibration.id.clone(),
            calibration_hash: self.calibration.hash.clone(),
            calibration_epoch: self.calibration.epoch,
            recentered: false,
            points,
            deadman: Deadman {
                sample_sequence: sequence,
                sample_source_ns: capture_ns,
                focused: true,
                pressed,
            },
        };
        if self.verifier.is_none() {
            self.verifier = Some(self.verifier_for(&frame.device_id)?);
        }
        let mut sample = self
            .verifier
            .as_mut()
            .ok_or("pc_receive_verifier_unavailable")?
            .verify(&local_frame, now)?;
        // Only a locally supplied device-bound calibration can authorize the H1 input.
        if self.calibrated_device.is_none() {
            sample.native_deadman_authorized = false;
            sample.native_deadman_released = false;
        }
        Ok((sample, pressed))
    }

    pub fn state(&self, now: u64) -> Value {
        let sample = self
            .latest
            .as_ref()
            .filter(|v| now >= v.verified_at_receiver_ns && now < v.valid_until_receiver_ns);
        let calibrated = self.calibrated_device.is_some();
        let release = self.recent_release.filter(|(_, expiry)| calibrated && sample.is_some() && now < *expiry)
            .map(|(sequence, expiry)| json!({"packet_sequence":sequence.to_string(),"valid_until_receiver_ns":expiry.to_string()}));
        json!({
            "schema":"embodied.mocap.state/v2", "profile":PROFILE_PC_RECEIVE_TIME,
            "input_profile":PROFILE_PC_RECEIVE_TIME, "sample_time_origin":"pc_sdk_callback",
            "point_tracking_verified":false, "source_kind":"native", "source_id":SOURCE,
            "device_id": sample.map(|v| &v.device_id).or(self.calibrated_device.as_ref()),
            "stream_id":self.stream(), "receiver_monotonic_ns":now.to_string(),
            "calibration_id":self.calibration.id, "calibration_hash":self.calibration.hash,
            "calibration_epoch":self.calibration.epoch.to_string(),
            "calibration_status":if calibrated {"verified"} else {"draft_only"},
            "input_valid":sample.is_some(), "data_ready":sample.is_some(),
            "native_deadman_authorized":sample.is_some_and(|v| v.native_deadman_authorized),
            "last_native_deadman_release":release, "trigger_pressed":sample.and(self.trigger),
            "reason":if sample.is_none() && self.latest.is_some() {"input_expired"} else {&self.reason},
            "latest":sample.map(verified_json), "motor_permission":false,
        })
    }
}

pub fn heading_positions_from_verified(sample: &VerifiedFivePoints) -> Option<[[f64; 3]; 5]> {
    let q0 = qnorm(sample.quaternions_wxyz[0])?;
    let y_inv = qinv(qyaw(q0)?);
    let p0 = sample.positions_m[0];
    let mut out = [[0.0; 3]; 5];
    for i in 0..5 {
        let p = sample.positions_m[i];
        out[i] = qrot(y_inv, [p[0] - p0[0], p[1] - p0[1], p[2]]);
    }
    Some(out)
}

pub fn heading_diagnostics(sample: &VerifiedFivePoints) -> Option<Value> {
    let heading = heading_positions_from_verified(sample)?;
    // In heading frame: +X = left, -Y = forward, +Z = up.
    let w_rl = [
        heading[3][0] - heading[4][0],
        heading[3][1] - heading[4][1],
    ];
    let waist_yaw_offset_deg = if w_rl[0].hypot(w_rl[1]) > 0.05 {
        Some((-w_rl[1]).atan2(w_rl[0]).to_degrees())
    } else {
        None
    };
    let smpl_rest_inv = qinv(SMPL_REST_WXYZ);
    let body_q = qnorm(qmul(qnorm(sample.quaternions_wxyz[0])?, smpl_rest_inv))?;
    let up_local = qrot(qinv(body_q), [0.0, 0.0, 1.0]);
    let pelvis_roll_deg = up_local[1].atan2(up_local[2]).to_degrees();
    let pelvis_pitch_deg = (-up_local[0]).atan2(up_local[2]).to_degrees();
    let ankle_mean_z_m = 0.5 * (heading[1][2] + heading[2][2]);
    Some(json!({
        "packet_sequence": sample.packet_sequence.to_string(),
        "heading_positions_m": heading,
        "waist_yaw_offset_deg": waist_yaw_offset_deg,
        "pelvis_roll_deg": pelvis_roll_deg,
        "pelvis_pitch_deg": pelvis_pitch_deg,
        "pelvis_height_m": heading[0][2],
        "ankle_mean_z_m": ankle_mean_z_m,
        "left_wrist_forward_m": -heading[3][1],
        "right_wrist_forward_m": -heading[4][1],
        "left_wrist_lateral_m": heading[3][0],
        "right_wrist_lateral_m": heading[4][0],
    }))
}

/// Build a true-5-point SMPL calibration from a live natural standing PICO frame (arms down, facing forward).
pub fn build_stand_calibration(
    frame: &MocapFrame,
    opts: &CalibrationStandOptions,
    previous_epoch: u64,
) -> Result<(ReceiveTimeCalibration, f64), String> {
    if frame.device_id.is_empty() {
        return Err("calibration_device_id_missing".into());
    }
    if !opts.waist_yaw_trim_deg.is_finite() || opts.waist_yaw_trim_deg.abs() > 90.0 {
        return Err("invalid_waist_yaw_trim_deg".into());
    }
    if !opts.floor_z_offset_m.is_finite() || opts.floor_z_offset_m.abs() > 1.0 {
        return Err("invalid_floor_z_offset_m".into());
    }
    let body = frame.body.as_ref().ok_or("sdk_body_missing")?;
    if body.joints.len() < 22 {
        return Err("sdk_body_joints_incomplete".into());
    }
    let mut p_raw = [[0.0; 3]; 5];
    let mut q_raw = [[1.0, 0.0, 0.0, 0.0]; 5];
    for (i, &slot) in FIVE_SLOTS.iter().enumerate() {
        let j = &body.joints[usize::from(slot)];
        if !j.position_m.iter().all(|v| v.is_finite()) {
            return Err("calibration_pose_nonfinite".into());
        }
        p_raw[i] = j.position_m;
        let [x, y, z, w] = j.quaternion_xyzw;
        q_raw[i] = qnorm([w, x, y, z]).ok_or("calibration_quaternion_invalid")?;
    }
    let ankle_y = 0.5 * (p_raw[1][1] + p_raw[2][1]);
    let pelvis_above_ankle = p_raw[0][1] - ankle_y;
    if !pelvis_above_ankle.is_finite() || pelvis_above_ankle < 0.30 || pelvis_above_ankle > 1.80 {
        return Err("calibration_standing_height_invalid".into());
    }
    let ankle_ref_z = 0.08;
    let target_pelvis_z = TRAINING_REF_HEADING_M[0][2];
    let scale = match opts.scale_override {
        Some(s) => {
            if !s.is_finite() || !(0.5..=2.0).contains(&s) {
                return Err("invalid_calibration_scale".into());
            }
            s
        }
        None if opts.auto_scale => ((target_pelvis_z - ankle_ref_z) / pelvis_above_ankle).clamp(0.6, 1.6),
        None => 1.0,
    };
    let b = PICO_TO_ZUP_BASIS;
    let bt = tr(b);
    let r_pico0 = q_to_mat(q_raw[0]);

    // Horizontally center the solved pelvis directly above the midpoint of left/right ankles
    // (cancels PICO-vs-SMPL skeleton anterior/lateral offset without altering pelvis height Y).
    let ankle_mid = [
        0.5 * (p_raw[1][0] + p_raw[2][0]),
        ankle_y,
        0.5 * (p_raw[1][2] + p_raw[2][2]),
    ];
    let d_world_horiz = [
        (ankle_mid[0] - p_raw[0][0]).clamp(-0.25, 0.25),
        0.0,
        (ankle_mid[2] - p_raw[0][2]).clamp(-0.25, 0.25),
    ];
    let pelvis_local_offset_m = mv(tr(r_pico0), d_world_horiz);
    let p0_centered_raw = [
        p_raw[0][0] + d_world_horiz[0],
        p_raw[0][1],
        p_raw[0][2] + d_world_horiz[2],
    ];
    let p0_zup = mv(b, p0_centered_raw);
    let world_translation_m = [
        -p0_zup[0] * scale,
        -p0_zup[1] * scale,
        ankle_ref_z - ankle_y * scale + opts.floor_z_offset_m,
    ];

    // Base pelvis orientation in Z-up using exact PICO->SMPL 180-deg mapping.
    let q_pel_base = qnorm(qmul(mat_to_q(mm(mm(b, r_pico0), bt)), SMPL_REST_WXYZ))
        .ok_or("pelvis_orientation_invalid")?;
    let y_inv_base = qinv(qyaw(q_pel_base).ok_or("pelvis_yaw_degenerate")?);
    let w_rl_zup = mv(b, [
        p_raw[3][0] - p_raw[4][0],
        p_raw[3][1] - p_raw[4][1],
        p_raw[3][2] - p_raw[4][2],
    ]);
    let w_rl_head = qrot(y_inv_base, w_rl_zup);
    let measured_waist_yaw_deg = if w_rl_head[0].hypot(w_rl_head[1]) > 0.05 {
        (-w_rl_head[1]).atan2(w_rl_head[0]).to_degrees()
    } else {
        0.0
    };
    let total_waist_yaw_deg = if opts.auto_waist_yaw {
        -measured_waist_yaw_deg + opts.waist_yaw_trim_deg
    } else {
        opts.waist_yaw_trim_deg
    };
    // Positive angle rotates SMPL pelvis local +X (left) CCW around local +Y (up),
    // which shifts heading-frame +X toward -Y (forward).
    let half_trim = total_waist_yaw_deg.to_radians() * 0.5;
    let q_smpl_y_trim = [half_trim.cos(), 0.0, half_trim.sin(), 0.0];
    let q_jc_pelvis = qnorm(qmul(SMPL_REST_WXYZ, q_smpl_y_trim)).ok_or("pelvis_trim_invalid")?;

    // Final pelvis body yaw in world Z-up (used to align wrists to SMPL natural arms-down).
    let q_pel_final = qnorm(qmul(mat_to_q(mm(mm(b, r_pico0), bt)), q_jc_pelvis))
        .ok_or("pelvis_final_invalid")?;
    let q_body_yaw = qyaw(qnorm(qmul(q_pel_final, qinv(SMPL_REST_WXYZ))).ok_or("body_yaw_invalid")?)
        .ok_or("body_yaw_degenerate")?;

    let wrist_jc = |idx: usize, ref_q: [f64; 4]| -> Result<[f64; 4], String> {
        if !opts.calibrate_wrists {
            return Ok(SMPL_REST_WXYZ);
        }
        let q_world = mat_to_q(mm(mm(b, q_to_mat(q_raw[idx])), bt));
        let q_desired = qnorm(qmul(q_body_yaw, qnorm(ref_q).ok_or("ref_wrist_invalid")?))
            .ok_or("desired_wrist_invalid")?;
        qnorm(qmul(qinv(q_world), q_desired)).ok_or_else(|| "wrist_jc_invalid".into())
    };

    let joints = [
        JointCalibration {
            source_slot: FIVE_SLOTS[0],
            local_offset_m: pelvis_local_offset_m,
            joint_rotation_wxyz: q_jc_pelvis,
        },
        JointCalibration {
            source_slot: FIVE_SLOTS[1],
            local_offset_m: [0.0; 3],
            joint_rotation_wxyz: SMPL_REST_WXYZ,
        },
        JointCalibration {
            source_slot: FIVE_SLOTS[2],
            local_offset_m: [0.0; 3],
            joint_rotation_wxyz: SMPL_REST_WXYZ,
        },
        JointCalibration {
            source_slot: FIVE_SLOTS[3],
            local_offset_m: [0.0; 3],
            joint_rotation_wxyz: wrist_jc(3, TRAINING_REF_LW_WXYZ)?,
        },
        JointCalibration {
            source_slot: FIVE_SLOTS[4],
            local_offset_m: [0.0; 3],
            joint_rotation_wxyz: wrist_jc(4, TRAINING_REF_RW_WXYZ)?,
        },
    ];
    let epoch = next_epoch(previous_epoch);
    let mut cal = Calibration {
        id: format!("q1-pico-ui-{epoch}"),
        hash: String::new(),
        epoch,
        world_basis: b,
        world_translation_m,
        scale,
        joints,
    };
    cal.hash = calibration_hash(&cal);
    Ok((
        ReceiveTimeCalibration {
            device_id: frame.device_id.clone(),
            calibration: cal,
            tracker_layout: Some(
                opts.tracker_layout
                    .clone()
                    .unwrap_or_else(|| "true_five_point".into()),
            ),
        },
        measured_waist_yaw_deg,
    ))
}

/// Apply incremental manual adjustments (waist yaw trim, scale, floor Z offset) to an existing calibration.
pub fn build_adjusted_calibration(
    current: &Calibration,
    device_id: &str,
    current_layout: &str,
    opts: &CalibrationAdjustOptions,
) -> Result<ReceiveTimeCalibration, String> {
    if device_id.is_empty() {
        return Err("calibration_device_id_missing".into());
    }
    if !opts.waist_yaw_trim_deg.is_finite() || opts.waist_yaw_trim_deg.abs() > 90.0 {
        return Err("invalid_waist_yaw_trim_deg".into());
    }
    if !opts.floor_z_offset_m.is_finite() || opts.floor_z_offset_m.abs() > 1.0 {
        return Err("invalid_floor_z_offset_m".into());
    }
    let mut cal = current.clone();
    if let Some(scale) = opts.scale {
        if !scale.is_finite() || !(0.5..=2.0).contains(&scale) {
            return Err("invalid_calibration_scale".into());
        }
        cal.scale = scale;
    }
    cal.world_translation_m[2] += opts.floor_z_offset_m;
    if opts.waist_yaw_trim_deg.abs() > 1e-6 {
        let half = opts.waist_yaw_trim_deg.to_radians() * 0.5;
        let q_trim = [half.cos(), 0.0, half.sin(), 0.0];
        cal.joints[0].joint_rotation_wxyz =
            qnorm(qmul(cal.joints[0].joint_rotation_wxyz, q_trim))
                .ok_or("pelvis_trim_invalid")?;
    }
    let epoch = next_epoch(current.epoch);
    cal.epoch = epoch;
    cal.id = format!("q1-pico-ui-{epoch}");
    cal.hash = calibration_hash(&cal);
    Ok(ReceiveTimeCalibration {
        device_id: device_id.to_owned(),
        calibration: cal,
        tracker_layout: Some(
            opts.tracker_layout
                .clone()
                .unwrap_or_else(|| current_layout.to_owned()),
        ),
    })
}

fn next_epoch(previous: u64) -> u64 {
    let now_ns = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos()
        .min(u64::MAX as u128) as u64;
    now_ns.max(previous.saturating_add(1))
}

fn qnorm(q: [f64; 4]) -> Option<[f64; 4]> {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !n.is_finite() || n < 1e-9 {
        return None;
    }
    Some(q.map(|v| v / n))
}
fn qinv(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}
fn qmul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [w, x, y, z] = a;
    let [v, i, j, k] = b;
    [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]
}
fn qrot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let r = qmul(qmul(q, [0.0, v[0], v[1], v[2]]), qinv(q));
    [r[1], r[2], r[3]]
}
fn qyaw(q: [f64; 4]) -> Option<[f64; 4]> {
    let [w, x, y, z] = q;
    let fx = 1.0 - 2.0 * (y * y + z * z);
    let fy = 2.0 * (w * z + x * y);
    if fx.hypot(fy) < 1e-6 {
        return None;
    }
    let half = fy.atan2(fx) * 0.5;
    Some([half.cos(), 0.0, 0.0, half.sin()])
}
fn mv(a: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| (0..3).map(|j| a[i][j] * v[j]).sum())
}
fn mm(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
fn tr(a: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}
fn q_to_mat(q: [f64; 4]) -> [[f64; 3]; 3] {
    let [w, x, y, z] = q;
    [
        [1. - 2. * (y * y + z * z), 2. * (x * y - z * w), 2. * (x * z + y * w)],
        [2. * (x * y + z * w), 1. - 2. * (x * x + z * z), 2. * (y * z - x * w)],
        [2. * (x * z - y * w), 2. * (y * z + x * w), 1. - 2. * (x * x + y * y)],
    ]
}
fn mat_to_q(m: [[f64; 3]; 3]) -> [f64; 4] {
    let t = m[0][0] + m[1][1] + m[2][2];
    let q = if t > 0. {
        let s = (t + 1.).sqrt() * 2.;
        [s / 4., (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1. + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.;
        [(m[2][1] - m[1][2]) / s, s / 4., (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s]
    } else if m[1][1] > m[2][2] {
        let s = (1. + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.;
        [(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / 4., (m[1][2] + m[2][1]) / s]
    } else {
        let s = (1. + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.;
        [(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4.]
    };
    qnorm(q).unwrap_or([1., 0., 0., 0.])
}

#[cfg(test)]
mod calibration_tests {
    use super::*;
    use edge_core::mocap::{BodySample, ControllerSample, PoseSample};

    fn make_pico_frame(pelvis_yaw_deg: f64, lw_pos: [f64; 3], rw_pos: [f64; 3], seq: u64) -> MocapFrame {
        let half = pelvis_yaw_deg.to_radians() * 0.5;
        let q_pel_xyzw = [0.0, half.sin(), 0.0, half.cos()];
        let mut joints = vec![
            PoseSample {
                position_m: [0.0, -0.60, 0.0],
                quaternion_xyzw: [0.0, 0.0, 0.0, 1.0],
                source_timestamp_ns: None,
                clock_kind: "unverified_source".into(),
                tracking_status: "unknown".into(),
            };
            24
        ];
        // PICO Y-up: +X=right, +Y=up, -Z=forward; simulate +8cm anterior pelvis-to-ankle offset.
        joints[0].position_m = [0.0, -0.60, 0.0];
        joints[0].quaternion_xyzw = q_pel_xyzw;
        joints[7].position_m = [-0.10, -1.45, 0.08];
        joints[8].position_m = [0.10, -1.45, 0.08];
        joints[20].position_m = lw_pos;
        joints[21].position_m = rw_pos;
        MocapFrame {
            schema: "embodied.mocap.frame/v1".into(),
            source_kind: SourceKind::Native,
            source_id: "pico-local-sdk".into(),
            device_id: "TestDevice".into(),
            stream_id: "s1".into(),
            packet_sequence: seq.to_string(),
            capture_monotonic_ns: (seq * 10_000_000).to_string(),
            source_timestamp_ns: None,
            producer_schema: "test".into(),
            frame_profile_id: "test".into(),
            head: None,
            left_controller: None,
            right_controller: Some(ControllerSample {
                pose: joints[21].clone(),
                grip: Some(0.0),
                trigger: Some(0.0),
                joystick: None,
                buttons: Value::Null,
            }),
            body: Some(BodySample {
                joints,
                source_timestamp_ns: None,
                clock_kind: "unverified_source".into(),
            }),
            reasons: vec![],
        }
    }

    #[test]
    fn stand_calibration_corrects_waist_yaw_scale_and_keeps_forward_raise_forward() {
        // Waist tracker mounted -30 deg off while operator stands facing -Z with arms at sides.
        let stand = make_pico_frame(-30.0, [-0.26, -0.66, 0.0], [0.26, -0.66, 0.0], 1);
        let opts = CalibrationStandOptions {
            auto_scale: true,
            scale_override: None,
            auto_waist_yaw: true,
            waist_yaw_trim_deg: 0.0,
            calibrate_wrists: true,
            floor_z_offset_m: 0.0,
            tracker_layout: Some("true_five_point".into()),
        };
        let (cal, measured_deg) = build_stand_calibration(&stand, &opts, 0).unwrap();
        assert!((measured_deg.abs() - 30.0).abs() < 0.5, "measured={measured_deg}");

        let mut rt = ReceiveTimeInput::new("s1".into(), Some(cal)).unwrap();
        rt.ingest(&stand, Some(true), 10_000_000);
        let diag = rt.diagnostics_json(10_000_000);
        let live = &diag["live"];
        let residual_yaw = live["waist_yaw_offset_deg"].as_f64().unwrap();
        assert!(residual_yaw.abs() < 0.5, "residual waist yaw should be ~0, got {residual_yaw}");
        let pel_z = live["pelvis_height_m"].as_f64().unwrap();
        assert!((pel_z - 0.849).abs() < 1e-3, "pelvis_z={pel_z}");
        let ank_z = live["ankle_mean_z_m"].as_f64().unwrap();
        assert!((ank_z - 0.08).abs() < 1e-3, "ankle_z={ank_z}");
        let hp = live["heading_positions_m"].as_array().unwrap();
        let ankle_mean_y = 0.5 * (hp[1][1].as_f64().unwrap() + hp[2][1].as_f64().unwrap());
        assert!(ankle_mean_y.abs() < 1e-3, "ankles must be centered under pelvis (Y~0), got {ankle_mean_y}");

        // Now raise both arms straight forward (-Z by 0.60m, +Y by 0.30m).
        let fwd = make_pico_frame(-30.0, [-0.26, -0.30, -0.60], [0.26, -0.30, -0.60], 2);
        rt.ingest(&fwd, Some(true), 20_000_000);
        let diag_fwd = rt.diagnostics_json(20_000_000);
        let lw_fwd = diag_fwd["live"]["left_wrist_forward_m"].as_f64().unwrap();
        let rw_fwd = diag_fwd["live"]["right_wrist_forward_m"].as_f64().unwrap();
        let lw_lat = diag_fwd["live"]["left_wrist_lateral_m"].as_f64().unwrap();
        let rw_lat = diag_fwd["live"]["right_wrist_lateral_m"].as_f64().unwrap();
        assert!(lw_fwd > 0.50 && rw_fwd > 0.50, "forward raise must stay forward: lw={lw_fwd}, rw={rw_fwd}");
        assert!((lw_lat + rw_lat).abs() < 0.02, "left/right lateral should be symmetric: lw={lw_lat}, rw={rw_lat}");
    }
}

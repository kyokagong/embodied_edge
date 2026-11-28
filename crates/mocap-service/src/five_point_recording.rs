use crate::receive_time::heading_positions_from_verified;
use edge_core::{
    mocap::{ControllerSample, MocapFrame, PoseSample},
    mocap_v2::{Calibration, VerifiedFivePoints},
};
use serde_json::{json, Value};
use std::{
    fs::{File, OpenOptions},
    io::{self, BufWriter, Write},
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
};

pub(crate) const SLOTS: [usize; 5] = [0, 7, 8, 20, 21];
const MAX_BYTES: u64 = 128 * 1024 * 1024;
const END_RECORD_RESERVE: u64 = 512;

pub(crate) struct Capture {
    partial: PathBuf,
    writer: BufWriter<File>,
    started_at: u64,
    bytes: u64,
    pub(crate) frames: u64,
    prev_ns: Option<u64>,
    prev_pos: Option<[[f64; 3]; 5]>,
    prev_quat: Option<[[f64; 4]; 5]>,
}

#[derive(Clone)]
pub(crate) struct Export {
    pub(crate) path: PathBuf,
    pub(crate) frames: u64,
    pub(crate) complete: bool,
}

impl Capture {
    pub(crate) fn start(
        root: &Path,
        serial: u64,
        now: u64,
        tracker_layout: Option<&str>,
        calibration: Option<&Calibration>,
    ) -> io::Result<Self> {
        let unix_ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_millis();
        let partial = root.join(format!(
            "pico-five-points-{unix_ms}-{}-{serial}.part",
            std::process::id()
        ));
        let file = OpenOptions::new()
            .create_new(true)
            .write(true)
            .mode(0o600)
            .open(&partial)?;
        let mut capture = Self {
            partial,
            writer: BufWriter::new(file),
            started_at: now,
            bytes: 0,
            frames: 0,
            prev_ns: None,
            prev_pos: None,
            prev_quat: None,
        };
        let point_origins = match tracker_layout {
            Some("true_five_point") => ["sdk_body", "sdk_body", "sdk_body", "sdk_body", "sdk_body"],
            _ => ["sdk_estimated", "sdk_body", "sdk_body", "sdk_body", "sdk_body"],
        };
        capture.line(&encode(json!({
            "type":"header",
            "schema":"embodied.mocap.five-point-recording/v1",
            "format_version":2,
            "coordinate_frame":"pico_source_y_up",
            "position_unit":"m",
            "quaternion_order":"wxyz",
            "time_origin":"pc_sdk_callback",
            "started_pc_receive_ns":now.to_string(),
            "slots":SLOTS,
            "roles":["pelvis","left_ankle","right_ankle","left_wrist","right_wrist"],
            "tracker_layout":tracker_layout.unwrap_or("four_point_sdk_pelvis"),
            "point_origins":point_origins,
            "calibration":calibration,
            "extra_channels":[
                "calibrated",
                "head",
                "left_controller",
                "right_controller",
                "body_24_positions_m",
                "body_24_quaternions_wxyz",
                "imu_kinematics"
            ],
        }))?)?;
        Ok(capture)
    }

    /// Returns false when the file is full enough to leave only space for its footer.
    pub(crate) fn push(
        &mut self,
        frame: &MocapFrame,
        focused: Option<bool>,
        verified: Option<&VerifiedFivePoints>,
    ) -> io::Result<bool> {
        let Some(body) = &frame.body else { return Ok(true) };
        let pc_receive_ns = frame.capture_monotonic_ns.parse::<u64>().map_err(io::Error::other)?;
        let Some(elapsed) = pc_receive_ns.checked_sub(self.started_at) else {
            return Ok(true);
        };
        let points = SLOTS.map(|slot| &body.joints[slot]);
        let positions_m: [[f64; 3]; 5] = points.map(|p| p.position_m);
        let quaternions_wxyz: [[f64; 4]; 5] = points.map(|p| xyzw_to_wxyz(p.quaternion_xyzw));

        // Compute IMU-equivalent kinematics (local gravity + finite-difference linear & angular velocity).
        let (lin_vel, ang_vel) = self.compute_kinematics(pc_receive_ns, &positions_m, &quaternions_wxyz);
        let pelvis_gravity_local = rotate_inv_y_up_gravity(quaternions_wxyz[0]);

        let calibrated = verified.map(|v| {
            json!({
                "coordinate_frame": "smpl_z_up",
                "positions_m": v.positions_m,
                "quaternions_wxyz": v.quaternions_wxyz,
                "heading_positions_m": heading_positions_from_verified(v),
            })
        });
        let body_24_positions_m: Vec<[f64; 3]> = body.joints.iter().map(|j| j.position_m).collect();
        let body_24_quaternions_wxyz: Vec<[f64; 4]> = body
            .joints
            .iter()
            .map(|j| xyzw_to_wxyz(j.quaternion_xyzw))
            .collect();

        let encoded = encode(json!({
            "type":"frame",
            "device_id":frame.device_id,
            "stream_id":frame.stream_id,
            "packet_sequence":frame.packet_sequence,
            "pc_receive_monotonic_ns":frame.capture_monotonic_ns,
            "source_timestamp_ns":frame.source_timestamp_ns.as_deref().or(body.source_timestamp_ns.as_deref()),
            "elapsed_ns":elapsed.to_string(),
            "positions_m":positions_m,
            "quaternions_wxyz":quaternions_wxyz,
            "right_trigger":frame.right_controller.as_ref().and_then(|c| c.trigger),
            "focused":focused,
            "calibrated":calibrated,
            "head":frame.head.as_ref().map(pose_json),
            "left_controller":frame.left_controller.as_ref().map(controller_json),
            "right_controller":frame.right_controller.as_ref().map(controller_json),
            "body_24_positions_m":body_24_positions_m,
            "body_24_quaternions_wxyz":body_24_quaternions_wxyz,
            "imu_kinematics":{
                "pelvis_gravity_local":pelvis_gravity_local,
                "five_point_lin_vel_mps":lin_vel,
                "five_point_ang_vel_radps":ang_vel,
            },
        }))?;
        if self.bytes + encoded.len() as u64 + 1 + END_RECORD_RESERVE > MAX_BYTES {
            return Ok(false);
        }
        self.line(&encoded)?;
        self.frames += 1;
        Ok(true)
    }

    fn compute_kinematics(
        &mut self,
        now_ns: u64,
        pos: &[[f64; 3]; 5],
        quat: &[[f64; 4]; 5],
    ) -> (Option<[[f64; 3]; 5]>, Option<[[f64; 3]; 5]>) {
        let out = if let (Some(prev_ns), Some(prev_pos), Some(prev_quat)) =
            (self.prev_ns, self.prev_pos, self.prev_quat)
        {
            let dt = now_ns.saturating_sub(prev_ns) as f64 * 1e-9;
            if dt >= 0.001 && dt <= 0.25 {
                let lv = std::array::from_fn(|i| {
                    std::array::from_fn(|a| (pos[i][a] - prev_pos[i][a]) / dt)
                });
                let av = std::array::from_fn(|i| angular_velocity_local(prev_quat[i], quat[i], dt));
                (Some(lv), Some(av))
            } else {
                (None, None)
            }
        } else {
            (None, None)
        };
        self.prev_ns = Some(now_ns);
        self.prev_pos = Some(*pos);
        self.prev_quat = Some(*quat);
        out
    }

    pub(crate) fn finish(mut self, now: u64, reason: &str) -> io::Result<Export> {
        let complete = reason == "stopped";
        self.line(&encode(json!({
            "type":"end",
            "frame_count":self.frames,
            "stopped_pc_receive_ns":now.to_string(),
            "complete":complete,
            "reason":reason,
        }))?)?;
        self.writer.flush()?;
        let path = self.partial.with_extension("jsonl");
        std::fs::rename(&self.partial, &path)?;
        Ok(Export { path, frames: self.frames, complete })
    }

    fn line(&mut self, line: &[u8]) -> io::Result<()> {
        self.writer.write_all(line)?;
        self.writer.write_all(b"\n")?;
        self.bytes += line.len() as u64 + 1;
        Ok(())
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.partial);
    }
}

fn encode(value: Value) -> io::Result<Vec<u8>> {
    serde_json::to_vec(&value).map_err(io::Error::other)
}

fn xyzw_to_wxyz(q: [f64; 4]) -> [f64; 4] {
    [q[3], q[0], q[1], q[2]]
}

fn pose_json(p: &PoseSample) -> Value {
    json!({
        "position_m": p.position_m,
        "quaternion_wxyz": xyzw_to_wxyz(p.quaternion_xyzw),
        "tracking_status": p.tracking_status,
        "source_timestamp_ns": p.source_timestamp_ns,
    })
}

fn controller_json(c: &ControllerSample) -> Value {
    json!({
        "position_m": c.pose.position_m,
        "quaternion_wxyz": xyzw_to_wxyz(c.pose.quaternion_xyzw),
        "tracking_status": c.pose.tracking_status,
        "trigger": c.trigger,
        "grip": c.grip,
        "joystick": c.joystick,
        "buttons": c.buttons,
    })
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

fn qinv(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

fn qnorm(q: [f64; 4]) -> [f64; 4] {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if n > 1e-9 && n.is_finite() {
        q.map(|v| v / n)
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

/// Unit gravity vector `[0, -1, 0]` in PICO Y-up world rotated into joint local frame.
fn rotate_inv_y_up_gravity(q_wxyz: [f64; 4]) -> [f64; 3] {
    let q = qnorm(q_wxyz);
    let r = qmul(qmul(qinv(q), [0.0, 0.0, -1.0, 0.0]), q);
    [r[1], r[2], r[3]]
}

/// Body-local angular velocity (rad/s) from consecutive unit quaternions over `dt` seconds.
fn angular_velocity_local(q_prev: [f64; 4], q_curr: [f64; 4], dt: f64) -> [f64; 3] {
    let mut dq = qmul(qinv(qnorm(q_prev)), qnorm(q_curr));
    if dq[0] < 0.0 {
        dq = dq.map(|v| -v);
    }
    let v_norm = (dq[1] * dq[1] + dq[2] * dq[2] + dq[3] * dq[3]).sqrt();
    if v_norm < 1e-9 {
        return [0.0; 3];
    }
    let angle = 2.0 * v_norm.atan2(dq[0]);
    let scale = angle / (v_norm * dt);
    [dq[1] * scale, dq[2] * scale, dq[3] * scale]
}

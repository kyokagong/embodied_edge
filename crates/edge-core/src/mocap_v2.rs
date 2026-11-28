//! Versioned, calibrated five-point input contract. This is not motor permission.
use crate::mocap::SourceKind;
use serde::{Deserialize, Serialize};

pub const FRAME_SCHEMA: &str = "embodied.mocap.frame/v2";
pub const PROFILE: &str = "pico-anatomical-five/v2";
pub const PROFILE_FOUR_POINT: &str = "pico-four-point-sdk-pelvis/v2";
pub const PROFILE_PC_RECEIVE_TIME: &str = "pico-sdk-body-pc-receive-time/v2";
pub fn supported_profile(profile: &str) -> bool {
    [PROFILE, PROFILE_FOUR_POINT, PROFILE_PC_RECEIVE_TIME].contains(&profile)
}
pub const FIVE_SLOTS: [u8; 5] = [0, 7, 8, 20, 21];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Point {
    pub source_slot: u8,
    #[serde(with = "decimal")]
    pub sample_sequence: u64,
    #[serde(with = "decimal")]
    pub sample_source_ns: u64,
    pub valid: bool,
    pub tracked: bool,
    pub position_m: [f64; 3],
    pub quaternion_xyzw: [f64; 4],
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Deadman {
    #[serde(with = "decimal")]
    pub sample_sequence: u64,
    #[serde(with = "decimal")]
    pub sample_source_ns: u64,
    pub focused: bool,
    pub pressed: bool,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    pub schema: String,
    pub profile: String,
    pub producer: String,
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    #[serde(with = "decimal")]
    pub packet_sequence: u64,
    pub calibration_id: String,
    pub calibration_hash: String,
    #[serde(with = "decimal")]
    pub calibration_epoch: u64,
    pub recentered: bool,
    pub points: Vec<Point>,
    pub deadman: Deadman,
}
/// Receiver-owned identity and clock bounds. Never deserialize from producer JSON.
#[derive(Clone, Debug)]
pub struct SourceBinding {
    pub source_kind: SourceKind,
    pub producer: String,
    pub producer_verified: bool,
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    pub source_clock_id: String,
    /// receiver_time = source_time + offset; measured conservative interval.
    pub clock_offset_min_ns: i64,
    pub clock_offset_max_ns: i64,
    pub clock_verified: bool,
    pub clock_valid_until_ns: u64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointCalibration {
    pub source_slot: u8,
    /// Offset from reported point to anatomical joint in source local axes, metres.
    pub local_offset_m: [f64; 3],
    /// Post-rotation converting the point's project-world basis to SMPL joint axes.
    pub joint_rotation_wxyz: [f64; 4],
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Calibration {
    pub id: String,
    pub hash: String,
    pub epoch: u64,
    /// Orthogonal source-world to project-world basis (reflection permitted).
    pub world_basis: [[f64; 3]; 3],
    pub world_translation_m: [f64; 3],
    pub scale: f64,
    /// In FIVE_SLOTS order; anatomical, not device casing.
    pub joints: [JointCalibration; 5],
}
#[derive(Clone, Debug)]
pub struct VerifiedFivePoints {
    pub input_profile: String,
    /// Declared acquisition layout; SDK anatomical poses are not hardware casing poses.
    pub point_origins: [String; 5],
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    pub calibration_id: String,
    pub calibration_hash: String,
    pub verified_at_receiver_ns: u64,
    pub valid_until_receiver_ns: u64,
    pub slots: [u8; 5],
    pub positions_m: [[f64; 3]; 5],
    pub quaternions_wxyz: [[f64; 4]; 5],
    pub source_kind: SourceKind,
    pub packet_sequence: u64,
    pub sample_age_upper_ns: u64,
    pub calibration_epoch: u64,
    /// Input authorization only. Runtime still checks model/hardware qualification.
    pub native_deadman_authorized: bool,
    /// An explicit fresh release from the focused native controller.
    pub native_deadman_released: bool,
}

/// Stateful receiver-side verifier. Recreate only after explicit calibration/re-arm.
pub struct Verifier {
    profile: String,
    binding: SourceBinding,
    calibration: Calibration,
    max_age_ns: u64,
    max_skew_ns: u64,
    last_packet: Option<u64>,
    last_samples: Option<[(u64, u64); 5]>,
    last_deadman: Option<(u64, u64)>,
    last_receive: Option<u64>,
    invalidated: bool,
}
impl Verifier {
    pub fn new(
        binding: SourceBinding,
        calibration: Calibration,
        max_age_ns: u64,
        max_skew_ns: u64,
    ) -> Result<Self, String> {
        Self::new_with_profile(binding, calibration, max_age_ns, max_skew_ns, PROFILE)
    }
    pub fn new_with_profile(
        binding: SourceBinding,
        calibration: Calibration,
        max_age_ns: u64,
        max_skew_ns: u64,
        profile: &str,
    ) -> Result<Self, String> {
        if !supported_profile(profile) {
            return Err("unsupported_input_profile".into());
        }
        if !binding.producer_verified
            || !binding.clock_verified
            || max_age_ns == 0
            || max_skew_ns > max_age_ns
            || [
                &binding.producer,
                &binding.source_id,
                &binding.device_id,
                &binding.stream_id,
                &binding.source_clock_id,
            ]
            .iter()
            .any(|s| s.is_empty())
            || binding.clock_offset_min_ns > binding.clock_offset_max_ns
            || (binding.clock_offset_max_ns as i128 - binding.clock_offset_min_ns as i128)
                > max_skew_ns as i128
        {
            return Err("unverified_source_or_clock".into());
        }
        if calibration.id.is_empty()
            || calibration.hash.len() != 64
            || !calibration.hash.bytes().all(|c| c.is_ascii_hexdigit())
            || calibration.epoch == 0
            || !calibration.scale.is_finite()
            || calibration.scale <= 0.
            || !calibration
                .world_translation_m
                .iter()
                .all(|v| v.is_finite())
            || !orthogonal(calibration.world_basis)
        {
            return Err("invalid_calibration".into());
        }
        for (i, j) in calibration.joints.iter().enumerate() {
            if j.source_slot >= 24
                || calibration.joints[..i]
                    .iter()
                    .any(|k| k.source_slot == j.source_slot)
                || !j.local_offset_m.iter().all(|v| v.is_finite())
                || unit(j.joint_rotation_wxyz).is_err()
            {
                return Err("invalid_joint_calibration".into());
            }
        }
        Ok(Self {
            profile: profile.into(),
            binding,
            calibration,
            max_age_ns,
            max_skew_ns,
            last_packet: None,
            last_samples: None,
            last_deadman: None,
            last_receive: None,
            invalidated: false,
        })
    }
    pub fn invalidate(&mut self) {
        self.invalidated = true;
    }
    pub fn verify(&mut self, f: &Frame, now: u64) -> Result<VerifiedFivePoints, String> {
        if self.invalidated {
            return Err("calibration_invalidated_rearm_required".into());
        }
        if self.last_receive.is_some_and(|x| now < x) {
            self.invalidate();
            return Err("receiver_clock_regressed".into());
        }
        if f.recentered
            || f.calibration_id != self.calibration.id
            || f.calibration_hash != self.calibration.hash
            || f.calibration_epoch != self.calibration.epoch
        {
            self.invalidate();
            return Err("calibration_changed_rearm_required".into());
        }
        if f.schema != FRAME_SCHEMA
            || f.profile != self.profile
            || f.producer != self.binding.producer
            || f.source_id != self.binding.source_id
            || f.device_id != self.binding.device_id
            || f.stream_id != self.binding.stream_id
        {
            return Err("source_or_profile_mismatch".into());
        }
        if now >= self.binding.clock_valid_until_ns {
            return Err("clock_mapping_expired".into());
        }
        if f.packet_sequence == 0 || self.last_packet.is_some_and(|x| f.packet_sequence <= x) {
            return Err("packet_not_new".into());
        }
        if f.points.len() > 24 {
            return Err("too_many_points".into());
        }
        for (i, p) in f.points.iter().enumerate() {
            if p.source_slot >= 24
                || f.points[..i].iter().any(|q| q.source_slot == p.source_slot)
                || !p.position_m.iter().all(|v| v.is_finite())
                || unit([
                    p.quaternion_xyzw[3],
                    p.quaternion_xyzw[0],
                    p.quaternion_xyzw[1],
                    p.quaternion_xyzw[2],
                ])
                .is_err()
            {
                return Err("invalid_or_duplicate_pose".into());
            }
        }
        let mut poses = [[0.; 3]; 5];
        let mut quats = [[0.; 4]; 5];
        let mut samples = [(0, 0); 5];
        let mut min_time = u64::MAX;
        let mut max_time = 0;
        let mut age = 0;
        for i in 0..5 {
            let j = &self.calibration.joints[i];
            let p = f
                .points
                .iter()
                .find(|p| p.source_slot == j.source_slot)
                .ok_or("missing_five_point")?;
            let sdk_estimated_pelvis = self.profile == PROFILE_FOUR_POINT && i == 0;
            let receiver_timed = self.profile == PROFILE_PC_RECEIVE_TIME;
            if p.sample_source_ns == 0 {
                return Err("point_sample_time_missing".into());
            }
            if !p.valid || (!p.tracked && !sdk_estimated_pelvis && !receiver_timed) || p.sample_sequence == 0 {
                return Err("point_untracked".into());
            }
            if let Some(last) = self.last_samples {
                if p.sample_source_ns < last[i].1 {
                    self.invalidate();
                    return Err("source_clock_regressed".into());
                }
                if p.sample_sequence <= last[i].0 || p.sample_source_ns <= last[i].1 {
                    return Err("point_sample_not_new".into());
                }
            }
            age = age.max(self.age(p.sample_source_ns, now)?);
            min_time = min_time.min(p.sample_source_ns);
            max_time = max_time.max(p.sample_source_ns);
            samples[i] = (p.sample_sequence, p.sample_source_ns);
            let q = unit([
                p.quaternion_xyzw[3],
                p.quaternion_xyzw[0],
                p.quaternion_xyzw[1],
                p.quaternion_xyzw[2],
            ])?;
            let r = matrix(q);
            let d = mv(r, j.local_offset_m);
            let pos = std::array::from_fn(|a| p.position_m[a] + d[a]);
            let transformed = mv(self.calibration.world_basis, pos);
            poses[i] = std::array::from_fn(|a| {
                transformed[a] * self.calibration.scale + self.calibration.world_translation_m[a]
            });
            let rotation = mm(
                mm(self.calibration.world_basis, r),
                transpose(self.calibration.world_basis),
            );
            quats[i] = unit(mul(quaternion(rotation), unit(j.joint_rotation_wxyz)?))?;
            if !poses[i].iter().all(|x| x.is_finite()) {
                return Err("converted_position_overflow".into());
            }
        }
        if max_time - min_time > self.max_skew_ns {
            return Err("five_point_sample_skew".into());
        }
        let d = &f.deadman;
        if d.sample_source_ns == 0 {
            return Err("deadman_sample_time_missing".into());
        }
        if d.sample_sequence == 0 {
            return Err("deadman_invalid".into());
        }
        age = age.max(self.age(d.sample_source_ns, now)?);
        if let Some((seq, t)) = self.last_deadman {
            if d.sample_source_ns < t {
                self.invalidate();
                return Err("deadman_clock_regressed".into());
            }
            if d.sample_sequence <= seq || d.sample_source_ns <= t {
                return Err("deadman_sample_not_new".into());
            }
        }
        self.last_packet = Some(f.packet_sequence);
        self.last_samples = Some(samples);
        self.last_deadman = Some((d.sample_sequence, d.sample_source_ns));
        self.last_receive = Some(now);
        Ok(VerifiedFivePoints {
            input_profile: self.profile.clone(),
            point_origins: match self.profile.as_str() {
                PROFILE_FOUR_POINT => ["sdk_estimated", "ankle_tracker", "ankle_tracker", "controller", "controller"],
                PROFILE_PC_RECEIVE_TIME => ["sdk_estimated", "sdk_body", "sdk_body", "sdk_body", "sdk_body"],
                _ => ["sdk_body"; 5],
            }.map(str::to_owned),
            source_id: self.binding.source_id.clone(),
            device_id: self.binding.device_id.clone(),
            stream_id: self.binding.stream_id.clone(),
            calibration_id: self.calibration.id.clone(),
            calibration_hash: self.calibration.hash.clone(),
            verified_at_receiver_ns: now,
            valid_until_receiver_ns: now
                .saturating_add(self.max_age_ns - age)
                .min(self.binding.clock_valid_until_ns),
            slots: FIVE_SLOTS,
            positions_m: poses,
            quaternions_wxyz: quats,
            source_kind: self.binding.source_kind,
            packet_sequence: f.packet_sequence,
            sample_age_upper_ns: age,
            calibration_epoch: self.calibration.epoch,
            native_deadman_authorized: self.binding.source_kind == SourceKind::Native
                && d.pressed
                && d.focused,
            native_deadman_released: self.binding.source_kind == SourceKind::Native
                && !d.pressed
                && d.focused,
        })
    }
    fn age(&self, source: u64, now: u64) -> Result<u64, String> {
        let earliest = source as i128 + self.binding.clock_offset_min_ns as i128;
        let latest = source as i128 + self.binding.clock_offset_max_ns as i128;
        if earliest < 0 || latest > now as i128 || now as i128 - earliest >= self.max_age_ns as i128
        {
            return Err("source_sample_stale_or_future".into());
        }
        Ok((now as i128 - earliest) as u64)
    }
}
fn unit(q: [f64; 4]) -> Result<[f64; 4], String> {
    let n = q.iter().map(|x| x * x).sum::<f64>();
    if !n.is_finite() || (n - 1.).abs() > 1e-3 {
        return Err("quaternion_not_unit".into());
    }
    let n = n.sqrt();
    Ok(q.map(|x| x / n))
}
fn orthogonal(b: [[f64; 3]; 3]) -> bool {
    b.iter().flatten().all(|x| x.is_finite())
        && (0..3).all(|i| {
            (0..3).all(|j| {
                ((0..3).map(|k| b[i][k] * b[j][k]).sum::<f64>() - if i == j { 1. } else { 0. })
                    .abs()
                    < 1e-6
            })
        })
}
fn mv(a: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| (0..3).map(|j| a[i][j] * v[j]).sum())
}
fn mm(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
fn transpose(a: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}
fn mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [w, x, y, z] = a;
    let [v, i, j, k] = b;
    [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]
}
fn matrix(q: [f64; 4]) -> [[f64; 3]; 3] {
    let [w, x, y, z] = q;
    [
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - z * w),
            2. * (x * z + y * w),
        ],
        [
            2. * (x * y + z * w),
            1. - 2. * (x * x + z * z),
            2. * (y * z - x * w),
        ],
        [
            2. * (x * z - y * w),
            2. * (y * z + x * w),
            1. - 2. * (x * x + y * y),
        ],
    ]
}
fn quaternion(m: [[f64; 3]; 3]) -> [f64; 4] {
    let t = m[0][0] + m[1][1] + m[2][2];
    if t > 0. {
        let s = (t + 1.).sqrt() * 2.;
        [
            s / 4.,
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
        ]
    } else {
        let i = if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
            0
        } else if m[1][1] > m[2][2] {
            1
        } else {
            2
        };
        let j = (i + 1) % 3;
        let k = (i + 2) % 3;
        let s = (1. + m[i][i] - m[j][j] - m[k][k]).sqrt() * 2.;
        let mut q = [0.; 4];
        q[0] = (m[k][j] - m[j][k]) / s;
        q[i + 1] = s / 4.;
        q[j + 1] = (m[j][i] + m[i][j]) / s;
        q[k + 1] = (m[k][i] + m[i][k]) / s;
        q
    }
}

mod decimal {
    use serde::{Deserialize, Deserializer, Serializer};
    pub fn serialize<S: Serializer>(n: &u64, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(&n.to_string())
    }
    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<u64, D::Error> {
        let s = String::deserialize(d)?;
        if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
            return Err(serde::de::Error::custom("expected decimal u64 string"));
        }
        s.parse().map_err(serde::de::Error::custom)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> (SourceBinding, Calibration, Frame) {
        let b = SourceBinding {
            source_kind: SourceKind::Native,
            producer: "verified-test-producer".into(),
            producer_verified: true,
            source_id: "pico".into(),
            device_id: "device".into(),
            stream_id: "stream".into(),
            source_clock_id: "clock".into(),
            clock_offset_min_ns: 0,
            clock_offset_max_ns: 0,
            clock_verified: true,
            clock_valid_until_ns: 2000,
        };
        let c = Calibration {
            id: "cal".into(),
            hash: "a".repeat(64),
            epoch: 1,
            world_basis: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            world_translation_m: [0., 0., 0.],
            scale: 1.,
            joints: std::array::from_fn(|i| JointCalibration {
                source_slot: FIVE_SLOTS[i],
                local_offset_m: [0.; 3],
                joint_rotation_wxyz: [1., 0., 0., 0.],
            }),
        };
        let f = Frame {
            schema: FRAME_SCHEMA.into(),
            profile: PROFILE.into(),
            producer: b.producer.clone(),
            source_id: b.source_id.clone(),
            device_id: b.device_id.clone(),
            stream_id: b.stream_id.clone(),
            packet_sequence: 1,
            calibration_id: c.id.clone(),
            calibration_hash: c.hash.clone(),
            calibration_epoch: 1,
            recentered: false,
            points: FIVE_SLOTS
                .iter()
                .map(|&source_slot| Point {
                    source_slot,
                    sample_sequence: 1,
                    sample_source_ns: 990,
                    valid: true,
                    tracked: true,
                    position_m: [1., 2., 3.],
                    quaternion_xyzw: [0., 0., 0., 1.],
                })
                .collect(),
            deadman: Deadman {
                sample_sequence: 1,
                sample_source_ns: 990,
                focused: true,
                pressed: true,
            },
        };
        (b, c, f)
    }
    #[test]
    fn estimated_pelvis_is_valid_only_in_locally_pinned_four_point_profile() {
        let (b, c, mut f) = fixture();
        f.profile = "pico-four-point-sdk-pelvis/v2".into();
        f.points[0].tracked = false;
        let mut strict = Verifier::new(b.clone(), c.clone(), 100, 20).unwrap();
        assert!(strict.verify(&f, 1000).is_err());
        let mut four = Verifier::new_with_profile(b, c, 100, 20, &f.profile).unwrap();
        let verified = four.verify(&f, 1000).unwrap();
        assert_eq!(verified.input_profile, f.profile);
        assert_eq!(verified.point_origins[0], "sdk_estimated");
        assert!(verified.native_deadman_authorized);
    }
    #[test]
    fn four_point_profile_still_requires_current_pelvis_and_tracked_limbs() {
        let (b, c, mut f) = fixture();
        f.profile = "pico-four-point-sdk-pelvis/v2".into();
        f.points[0].tracked = false;
        for problem in 0..6 {
            let mut bad = f.clone();
            match problem {
                0 => bad.points[0].valid = false,
                1 => bad.points[0].sample_source_ns = 800,
                2 => {
                    bad.points.remove(0);
                }
                3 => bad.points[1].tracked = false,
                4 => bad.points[0].sample_sequence = 0,
                _ => bad.profile = PROFILE.into(),
            }
            let mut v =
                Verifier::new_with_profile(b.clone(), c.clone(), 100, 20, &f.profile).unwrap();
            assert!(v.verify(&bad, 1000).is_err(), "problem {problem}");
        }
    }
    #[test]
    fn zero_sdk_sample_sentinel_is_not_qualified_by_a_clock_offset() {
        for profile in [PROFILE, PROFILE_FOUR_POINT] {
            for zero_deadman in [false, true] {
                let (mut b, c, mut f) = fixture();
                f.profile = profile.into();
                b.clock_offset_min_ns = 999;
                b.clock_offset_max_ns = 999;
                for point in &mut f.points {
                    point.sample_source_ns = if zero_deadman { 1 } else { 0 };
                }
                f.deadman.sample_source_ns = if zero_deadman { 0 } else { 1 };
                let mut v = Verifier::new_with_profile(b, c, 100, 20, profile).unwrap();
                assert!(
                    v.verify(&f, 1000).is_err(),
                    "profile {profile}, deadman {zero_deadman}"
                );
            }
        }
    }
    #[test]
    fn unknown_profile_cannot_construct_a_verifier() {
        let (b, c, _) = fixture();
        assert!(Verifier::new_with_profile(b, c, 100, 20, "anything").is_err());
    }
    #[test]
    fn valid_five_converts_xyzw_once() {
        let (b, c, f) = fixture();
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        let x = v.verify(&f, 1000).unwrap();
        assert_eq!(x.slots, FIVE_SLOTS);
        assert_eq!(x.quaternions_wxyz[0], [1., 0., 0., 0.]);
        assert_eq!(x.positions_m[0], [1., 2., 3.]);
        assert!(x.native_deadman_authorized);
    }
    #[test]
    fn repeated_point_does_not_become_fresh_from_packet() {
        let (b, c, mut f) = fixture();
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        v.verify(&f, 1000).unwrap();
        f.packet_sequence += 1;
        assert!(v.verify(&f, 1010).is_err());
    }
    #[test]
    fn stale_missing_nan_and_future_rejected() {
        let (b, c, f) = fixture();
        for kind in 0..5 {
            let mut bad = f.clone();
            match kind {
                0 => bad.points[0].sample_source_ns = 800,
                1 => {
                    bad.points.pop();
                }
                2 => bad.points[0].position_m[0] = f64::NAN,
                3 => bad.points[0].sample_source_ns = 1001,
                _ => bad.points[0].valid = false,
            };
            let mut v = Verifier::new(b.clone(), c.clone(), 100, 20).unwrap();
            assert!(v.verify(&bad, 1000).is_err(), "case {kind}");
        }
    }
    #[test]
    fn recenter_or_epoch_mismatch_requires_new_verifier() {
        let (b, c, mut f) = fixture();
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        f.recentered = true;
        assert!(v.verify(&f, 1000).is_err());
        f.recentered = false;
        assert!(v.verify(&f, 1000).is_err());
        let (b, c, mut f) = fixture();
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        f.calibration_epoch = 2;
        assert!(v.verify(&f, 1000).is_err());
        f.calibration_epoch = 1;
        assert!(v.verify(&f, 1000).is_err());
    }
    #[test]
    fn unverified_producer_clock_or_identity_rejected() {
        let (b, c, f) = fixture();
        for kind in 0..4 {
            let mut bad = b.clone();
            match kind {
                0 => bad.producer_verified = false,
                1 => bad.clock_verified = false,
                2 => bad.device_id = "other".into(),
                _ => bad.clock_offset_max_ns = 1000,
            };
            let result =
                Verifier::new(bad, c.clone(), 100, 20).and_then(|mut v| v.verify(&f, 1000));
            assert!(result.is_err());
        }
    }
    #[test]
    fn replay_and_released_deadman_never_authorize_hardware() {
        let (mut b, c, mut f) = fixture();
        b.source_kind = SourceKind::Replay;
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        f.deadman.pressed = false;
        let replay = v.verify(&f, 1000).unwrap();
        assert!(!replay.native_deadman_authorized);
        assert!(!replay.native_deadman_released);
        let (b, c, _) = fixture();
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        let released = v.verify(&f, 1000).unwrap();
        assert!(!released.native_deadman_authorized);
        assert!(released.native_deadman_released);
        let (b, c, _) = fixture();
        f.deadman.focused = false;
        let mut v = Verifier::new(b, c, 100, 20).unwrap();
        let unfocused = v.verify(&f, 1000).unwrap();
        assert!(!unfocused.native_deadman_authorized);
        assert!(!unfocused.native_deadman_released);
    }
    #[test]
    fn deadman_age_focus_duplicates_and_point_skew() {
        let (b, c, f) = fixture();
        for kind in 0..4 {
            let mut bad = f.clone();
            match kind {
                0 => bad.deadman.sample_source_ns = 800,
                1 => bad.points[0].sample_source_ns = 950,
                2 => bad.points.push(bad.points[0].clone()),
                _ => bad.points[0].quaternion_xyzw = [0.; 4],
            };
            assert!(Verifier::new(b.clone(), c.clone(), 100, 20)
                .unwrap()
                .verify(&bad, 1000)
                .is_err());
        }
        let mut bad = f;
        bad.deadman.focused = false;
        assert!(
            !Verifier::new(b, c, 100, 20)
                .unwrap()
                .verify(&bad, 1000)
                .unwrap()
                .native_deadman_authorized
        );
    }
    #[test]
    fn reflected_basis_and_anatomical_offsets_are_applied() {
        let (b, mut c, f) = fixture();
        c.world_basis = [[-1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        c.world_translation_m = [0., 0., -1.];
        c.joints[0].local_offset_m = [0.5, 0., 0.];
        let x = Verifier::new(b, c, 100, 20)
            .unwrap()
            .verify(&f, 1000)
            .unwrap();
        assert_eq!(x.positions_m[0], [-1.5, 2., 2.]);
        assert_eq!(x.quaternions_wxyz[0], [1., 0., 0., 0.]);
    }
    #[test]
    fn clock_expiry_backward_clock_and_binding_calibration_rejected() {
        let (b, c, f) = fixture();
        let mut v = Verifier::new(b.clone(), c.clone(), 100, 20).unwrap();
        assert!(v.verify(&f, 2000).is_err());
        let mut v = Verifier::new(b.clone(), c.clone(), 100, 20).unwrap();
        v.verify(&f, 1000).unwrap();
        assert!(v.verify(&f, 999).is_err());
        assert!(v.verify(&f, 1001).is_err());
        let mut bad = c.clone();
        bad.joints[0].source_slot = bad.joints[1].source_slot;
        assert!(Verifier::new(b.clone(), bad, 100, 20).is_err());
        let mut bad = c;
        bad.world_basis[0][0] = 2.;
        assert!(Verifier::new(b, bad, 100, 20).is_err());
    }
    #[test]
    fn timestamp_numbers_and_unknown_fields_rejected() {
        let (_, _, f) = fixture();
        let mut j = serde_json::to_value(f).unwrap();
        j["packet_sequence"] = 1.into();
        assert!(serde_json::from_value::<Frame>(j).is_err());
    }
}

//! Real Q1 HAL read side. Receipt timestamps are diagnostic only. Source-time
//! evidence, complete named joints and an explicit IMU installation are required
//! before a cached sample can be used by the execution runtime.
use edge_core::compat::q1::hardware::NAMES;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct SdkTime {
    pub sec: i32,
    pub nanosec: u32,
}
impl SdkTime {
    pub fn ns(self) -> Option<u64> {
        if self.sec < 0 || self.nanosec >= 1_000_000_000 {
            return None;
        }
        let n = self.sec as u64 * 1_000_000_000 + self.nanosec as u64;
        (n != 0).then_some(n)
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockEvidence {
    pub source_clock: String,
    pub evidence_id: String,
    /// Add to a source timestamp to obtain Unix nanoseconds. Never inferred from receipt.
    pub source_to_unix_offset_ns: i64,
    pub uncertainty_ns: u64,
    pub valid_from_unix_ns: u64,
    pub valid_until_unix_ns: u64,
}
#[derive(Clone, Copy, Debug)]
pub struct RuntimeEpoch {
    pub unix_ns: u64,
    pub runtime_ns: u64,
    pub uncertainty_ns: u64,
}
impl RuntimeEpoch {
    pub fn capture() -> Result<Self, String> {
        let before = runtime_now_ns();
        let wall = unix_now_ns()?;
        let after = runtime_now_ns();
        Ok(Self {
            unix_ns: wall,
            runtime_ns: before + (after - before) / 2,
            uncertainty_ns: (after - before).div_ceil(2),
        })
    }
    fn unix_at(self, now: u64) -> Option<u64> {
        let n = self.unix_ns as i128 + now as i128 - self.runtime_ns as i128;
        u64::try_from(n).ok()
    }
}
pub fn unix_now_ns() -> Result<u64, String> {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_err(|e| e.to_string())
        .and_then(|d| u64::try_from(d.as_nanos()).map_err(|e| e.to_string()))
}
pub fn runtime_now_ns() -> u64 {
    #[cfg(feature = "execution-v3")]
    {
        edge_core::execution_wire::monotonic_ns()
    }
    #[cfg(not(feature = "execution-v3"))]
    {
        static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
        START
            .get_or_init(std::time::Instant::now)
            .elapsed()
            .as_nanos()
            .min(u64::MAX as u128 - 1) as u64
            + 1
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuInstallation {
    pub evidence_id: String,
    pub frame_id: String,
    /// wxyz: rotate vectors from IMU axes into pelvis axes.
    pub pelvis_from_imu: [f64; 4],
    /// wxyz: rotate the IMU orientation's world basis into project world.
    pub project_world_from_imu_world: [f64; 4],
    pub header_stamp_is_measurement_time: bool,
}
/// Explicit local exception for a supported standing trial. This never certifies
/// hardware sampling time or covariance, and must bind to the approved profile.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SdkCompatibility {
    pub profile_id: String,
    pub evidence_id: String,
    pub joint_time_basis: SdkPublicationTime,
    pub imu_time_basis: SdkPublicationTime,
    pub allow_unknown_imu_covariance: bool,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SdkPublicationTime {
    SdkPublication,
}
#[derive(Clone, Debug, Serialize)]
pub struct TimestampBasis {
    pub joint: &'static str,
    pub imu: &'static str,
}
pub const DEFAULT_ODOMETRY_TOPIC: &str = "/embodied_edge/q1/odometry/odom";
pub const DEFAULT_ODOMETRY_STATUS_TOPIC: &str = "/embodied_edge/q1/odometry/odom/status";
pub const DEFAULT_ODOMETRY_EXPECTED_CHILD_FRAME: &str = "base_link";
/// Maximum acceptable receipt age for legged odometry before marking it stale.
pub const MAX_ODOMETRY_AGE_NS: u64 = 250_000_000;
#[cfg(feature = "ros2")]
const ODOMETRY_PUBLISHER_CHECK_INTERVAL_NS: u64 = 200_000_000;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceConfig {
    #[serde(default)]
    pub sdk_compatibility: Option<SdkCompatibility>,
    pub joint_topic: String,
    pub imu_topic: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub odometry_topic: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub odometry_status_topic: Option<String>,
    pub max_sample_age_ns: u64,
    pub max_pair_skew_ns: u64,
    pub max_clock_uncertainty_ns: u64,
    pub joint_clock: Option<ClockEvidence>,
    pub imu_clock: Option<ClockEvidence>,
    pub imu_installation: Option<ImuInstallation>,
}
impl SourceConfig {
    pub fn validate(&self) -> Result<(), String> {
        if [&self.joint_topic, &self.imu_topic]
            .iter()
            .copied()
            .chain(self.odometry_topic.iter())
            .chain(self.odometry_status_topic.iter())
            .any(|s| !s.starts_with('/') || s.len() > 256 || s.chars().any(char::is_whitespace))
            || self.max_sample_age_ns == 0
            || self.max_sample_age_ns > 1_000_000_000
            || self.max_pair_skew_ns > self.max_sample_age_ns
            || self.max_clock_uncertainty_ns >= self.max_sample_age_ns
        {
            return Err("invalid_q1_source_topics_or_time_bounds".into());
        }
        if let Some(c) = &self.sdk_compatibility {
            if c.profile_id.trim().is_empty()
                || c.evidence_id.trim().is_empty()
                || !c.allow_unknown_imu_covariance
                || [&self.joint_clock, &self.imu_clock]
                    .into_iter()
                    .flatten()
                    .any(|e| e.source_to_unix_offset_ns != 0)
            {
                return Err("invalid_sdk_publication_compatibility_or_nonlocal_clock".into());
            }
        }
        for e in [&self.joint_clock, &self.imu_clock].into_iter().flatten() {
            if e.source_clock.is_empty()
                || e.evidence_id.is_empty()
                || e.valid_from_unix_ns >= e.valid_until_unix_ns
            {
                return Err("invalid_q1_source_clock_evidence".into());
            }
        }
        if let Some(i) = &self.imu_installation {
            if i.frame_id.is_empty()
                || i.evidence_id.is_empty()
                || !unit(i.pelvis_from_imu)
                || !unit(i.project_world_from_imu_world)
            {
                return Err("invalid_q1_imu_installation".into());
            }
        }
        Ok(())
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RawJoint {
    pub name: String,
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
    pub coil_temp: i16,
    pub motor_temp: i16,
    pub motor_vol: u8,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RawJoints {
    pub stamp: SdkTime,
    pub meas_stamp: SdkTime,
    pub sequence: u32,
    pub frame_id: String,
    pub joints: Vec<RawJoint>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RawImu {
    pub stamp: SdkTime,
    pub frame_id: String,
    pub quaternion_wxyz: [f64; 4],
    pub angular_velocity: [f64; 3],
    pub linear_acceleration: [f64; 3],
    pub orientation_covariance: [f64; 9],
    pub angular_velocity_covariance: [f64; 9],
    pub linear_acceleration_covariance: [f64; 9],
}
/// ROS Imu covariance semantics: zero means unknown uncertainty; -1 in the
/// first element marks the associated estimate absent. Neither is a valid
/// known covariance, but they must remain distinguishable in diagnostics.
#[derive(Clone, Copy, Debug, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ImuCovarianceStatus {
    Unknown,
    MissingEstimate,
    KnownValid,
    Invalid,
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct ImuEstimateDiagnostics {
    pub status: ImuCovarianceStatus,
    /// True means the message does not mark the estimate absent with -1.
    /// It does not imply valid covariance, source time or installation.
    pub estimate_present: bool,
}
#[derive(Clone, Copy, Debug, Serialize)]
pub struct ImuCovarianceDiagnostics {
    pub orientation: ImuEstimateDiagnostics,
    pub angular_velocity: ImuEstimateDiagnostics,
    pub linear_acceleration: ImuEstimateDiagnostics,
}
#[derive(Clone, Debug, Serialize)]
pub struct NativeJoints {
    pub position: [f32; 22],
    pub velocity: [f32; 22],
    pub effort: [f32; 22],
    pub temperature: [f32; 22],
    pub motor_voltage_raw: [u8; 22],
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RawOdometry {
    pub stamp: SdkTime,
    pub frame_id: String,
    pub child_frame_id: String,
    pub position: [f64; 3],
    pub quaternion_wxyz: [f64; 4],
}
#[derive(Clone, Debug, Serialize)]
pub struct OdometryDiagnostics {
    pub valid: bool,
    pub estimator_status: Option<u8>,
    pub publishers: usize,
    pub received_at_ns: Option<u64>,
    pub age_ns: Option<u64>,
    pub frame_id: Option<String>,
    pub child_frame_id: Option<String>,
    pub position: Option<[f32; 3]>,
    pub quaternion_wxyz: Option<[f32; 4]>,
    pub source_stamp_ns: Option<String>,
    pub rejected_messages: u64,
}
#[derive(Clone, Debug, Serialize)]
pub struct SourceDiagnostics {
    /// Inspector clock at diagnostic generation; receipt ages are separate from measurement validity.
    pub generated_at_ns: u64,
    pub mode: &'static str,
    pub sequence: u64,
    pub native_joint_names: [&'static str; 22],
    pub native: Option<NativeJoints>,
    pub joint_header: Option<RawJoints>,
    pub imu: Option<RawImu>,
    pub imu_covariance: Option<ImuCovarianceDiagnostics>,
    pub joint_received_at_ns: Option<u64>,
    pub imu_received_at_ns: Option<u64>,
    pub joint_measured_at_ns: Option<u64>,
    pub imu_measured_at_ns: Option<u64>,
    pub joint_measurement_window_ns: Option<[u64; 2]>,
    pub imu_measurement_window_ns: Option<[u64; 2]>,
    pub conservative_observed_at_ns: Option<u64>,
    pub sample_time_verified: bool,
    pub timestamp_basis: TimestampBasis,
    pub control_input_usable: bool,
    pub warnings: Vec<String>,
    pub blockers: Vec<String>,
    pub rejected_joint_messages: u64,
    pub rejected_imu_messages: u64,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub world_odometry: Option<OdometryDiagnostics>,
}
#[derive(Clone)]
pub struct Q1SourceCache {
    config: SourceConfig,
    epoch: RuntimeEpoch,
    joints: Option<(RawJoints, u64)>,
    imu: Option<(RawImu, u64)>,
    odometry: Option<(RawOdometry, u64)>,
    odometry_status: Option<u8>,
    odometry_publishers: usize,
    rejected_odometry: u64,
    sequence: u64,
    joint_watermark: Option<(u32, u64)>,
    imu_watermark: Option<u64>,
    joint_error: Option<String>,
    imu_error: Option<String>,
    rejected_joints: u64,
    rejected_imu: u64,
    clock_error: Option<String>,
}
impl Q1SourceCache {
    pub fn new(config: SourceConfig, epoch: RuntimeEpoch) -> Result<Self, String> {
        config.validate()?;
        Ok(Self {
            config,
            epoch,
            joints: None,
            imu: None,
            odometry: None,
            odometry_status: None,
            odometry_publishers: 0,
            rejected_odometry: 0,
            sequence: 0,
            joint_watermark: None,
            imu_watermark: None,
            joint_error: None,
            imu_error: None,
            rejected_joints: 0,
            rejected_imu: 0,
            clock_error: None,
        })
    }
    pub fn ingest_odometry(&mut self, message: RawOdometry, received_at_ns: u64) -> Result<(), String> {
        let norm: f64 = message.quaternion_wxyz.iter().map(|v| v * v).sum();
        if message.frame_id.is_empty()
            || message.child_frame_id.is_empty()
            || !message
                .position
                .iter()
                .chain(message.quaternion_wxyz.iter())
                .all(|v| v.is_finite() && (*v as f32).is_finite())
            || (norm - 1.).abs() > 0.01
        {
            self.odometry = None;
            self.rejected_odometry = self.rejected_odometry.saturating_add(1);
            return Err("odometry_numeric_or_frame_invalid".into());
        }
        self.odometry = Some((message, received_at_ns));
        Ok(())
    }
    pub fn ingest_odometry_status(&mut self, status: u8) {
        self.odometry_status = Some(status);
    }
    pub fn set_odometry_publishers(&mut self, count: usize) {
        self.odometry_publishers = count;
    }
    fn odometry_diagnostics(&self, now: u64) -> Option<OdometryDiagnostics> {
        if self.odometry.is_none()
            && self.odometry_status.is_none()
            && self.odometry_publishers == 0
            && self.rejected_odometry == 0
        {
            return None;
        }
        let age_ns = self
            .odometry
            .as_ref()
            .and_then(|(_, received)| now.checked_sub(*received));
        let valid = self.odometry.as_ref().is_some_and(|(o, _)| {
            !o.frame_id.is_empty()
                && o.child_frame_id == DEFAULT_ODOMETRY_EXPECTED_CHILD_FRAME
                && self.odometry_publishers > 0
                && age_ns.is_some_and(|age| age < MAX_ODOMETRY_AGE_NS)
        });
        Some(OdometryDiagnostics {
            valid,
            estimator_status: self.odometry_status,
            publishers: self.odometry_publishers,
            received_at_ns: self.odometry.as_ref().map(|(_, t)| *t),
            age_ns,
            frame_id: self.odometry.as_ref().map(|(o, _)| o.frame_id.clone()),
            child_frame_id: self.odometry.as_ref().map(|(o, _)| o.child_frame_id.clone()),
            position: self.odometry.as_ref().map(|(o, _)| o.position.map(|v| v as f32)),
            quaternion_wxyz: self
                .odometry
                .as_ref()
                .map(|(o, _)| o.quaternion_wxyz.map(|v| v as f32)),
            source_stamp_ns: self
                .odometry
                .as_ref()
                .map(|(o, _)| o.stamp.ns().unwrap_or(0).to_string()),
            rejected_messages: self.rejected_odometry,
        })
    }
    #[cfg(feature = "execution-v3")]
    pub fn world_odometry(&self, now: u64) -> Option<edge_core::execution_wire::WorldOdometry> {
        let diag = self.odometry_diagnostics(now)?;
        Some(edge_core::execution_wire::WorldOdometry {
            valid: diag.valid,
            estimator_status: diag.estimator_status,
            position: diag.position.unwrap_or([0.; 3]),
            quaternion: diag.quaternion_wxyz.unwrap_or([1., 0., 0., 0.]),
            frame_id: diag.frame_id.unwrap_or_default(),
            child_frame_id: diag.child_frame_id.unwrap_or_default(),
            source_stamp_ns: diag.source_stamp_ns.unwrap_or_else(|| "0".into()),
            received_at_ns: diag.received_at_ns.unwrap_or(0),
            age_ns: diag.age_ns.unwrap_or(u64::MAX),
        })
    }
    /// Detect local wall-clock jumps against the original runtime epoch. A jump
    /// requires a new cache/epoch; no old sample is remapped onto the new wall time.
    pub fn check_runtime_epoch(&mut self, current: RuntimeEpoch) {
        let tolerance = self
            .config
            .max_clock_uncertainty_ns
            .saturating_add(self.epoch.uncertainty_ns)
            .saturating_add(current.uncertainty_ns);
        if self
            .epoch
            .unix_at(current.runtime_ns)
            .is_none_or(|expected| expected.abs_diff(current.unix_ns) > tolerance)
        {
            self.clock_error = Some("runtime_unix_clock_relation_changed".into());
        }
    }
    pub fn ingest_joints(&mut self, message: RawJoints, received_at_ns: u64) -> Result<(), String> {
        let result: Result<(), String> = (|| {
            decode_native(&message)?;
            let compatibility = self.config.sdk_compatibility.is_some();
            // Publication time is accepted only under an explicit trial profile;
            // the original measurement time and SDK sequence remain untouched.
            let basis = if compatibility {
                message.stamp
            } else {
                message.meas_stamp
            };
            if compatibility && basis.ns().is_none() {
                return Err("joint_publication_time_missing_or_invalid".into());
            }
            if let Some(t) = basis.ns() {
                if self.joint_watermark.is_some_and(|(seq, stamp)| {
                    t <= stamp
                        || (!compatibility && {
                            let delta = message.sequence.wrapping_sub(seq);
                            delta == 0 || delta >= 0x8000_0000
                        })
                }) {
                    return Err("joint_source_time_or_sequence_not_advancing".into());
                }
                self.joint_watermark = Some((message.sequence, t));
            }
            Ok(())
        })();
        match result {
            Ok(()) => {
                self.joints = Some((message, received_at_ns));
                self.joint_error = None;
                self.sequence = self
                    .sequence
                    .checked_add(1)
                    .ok_or("source_sequence_exhausted")?;
                Ok(())
            }
            Err(e) => {
                self.rejected_joints += 1;
                // A duplicate/late packet must not erase a newer valid sample
                // or refresh its receipt/source time. A frozen stream still
                // expires against that original sample's freshness limit.
                if e == "joint_source_time_or_sequence_not_advancing" { return Err(e); }
                self.joint_error = Some(e.clone());
                self.joints = None;
                Err(e)
            }
        }
    }
    pub fn ingest_imu(&mut self, message: RawImu, received_at_ns: u64) -> Result<(), String> {
        let result: Result<(), String> = (|| {
            if let Some(t) = message.stamp.ns() {
                if self.imu_watermark.is_some_and(|last| t <= last) {
                    return Err("imu_source_time_not_advancing".into());
                }
                self.imu_watermark = Some(t);
            }
            if !message
                .angular_velocity
                .iter()
                .all(|v| v.is_finite() && (*v as f32).is_finite())
                || !message.linear_acceleration.iter().all(|v| v.is_finite())
                || !unit(message.quaternion_wxyz)
            {
                return Err("imu_numeric_or_quaternion_invalid".into());
            }
            Ok(())
        })();
        match result {
            Ok(()) => {
                self.imu = Some((message, received_at_ns));
                self.imu_error = None;
                Ok(())
            }
            Err(e) => {
                self.rejected_imu += 1;
                if e == "imu_source_time_not_advancing" { return Err(e); }
                self.imu_error = Some(e.clone());
                self.imu = None;
                Err(e)
            }
        }
    }
    fn map_time(
        &self,
        stamp: SdkTime,
        evidence: Option<&ClockEvidence>,
        now: u64,
        kind: &str,
        blockers: &mut Vec<String>,
    ) -> Option<[u64; 2]> {
        let fail = |reason: &str, blockers: &mut Vec<String>| {
            let reason = if self.config.sdk_compatibility.is_some() {
                reason.replace("measurement", "publication")
            } else {
                reason.to_owned()
            };
            blockers.push(format!("{kind}_{reason}"));
            None
        };
        let Some(source) = stamp.ns() else {
            return fail("measurement_time_missing_or_invalid", blockers);
        };
        let Some(e) = evidence else {
            return fail("clock_mapping_unknown", blockers);
        };
        let Some(current_unix) = self.epoch.unix_at(now) else {
            return fail("runtime_clock_invalid", blockers);
        };
        let Some(uncertainty) = e.uncertainty_ns.checked_add(self.epoch.uncertainty_ns) else {
            return fail("clock_uncertainty_overflow", blockers);
        };
        if uncertainty > self.config.max_clock_uncertainty_ns {
            return fail("clock_uncertainty_exceeded", blockers);
        }
        if current_unix < e.valid_from_unix_ns || current_unix >= e.valid_until_unix_ns {
            return fail("clock_mapping_expired_or_not_yet_valid", blockers);
        }
        let source_unix = source as i128 + e.source_to_unix_offset_ns as i128;
        if source_unix < e.valid_from_unix_ns as i128
            || source_unix >= e.valid_until_unix_ns as i128
        {
            return fail("measurement_outside_clock_evidence", blockers);
        }
        let center = source_unix - self.epoch.unix_ns as i128 + self.epoch.runtime_ns as i128;
        if center + uncertainty as i128 > now as i128 {
            return fail("measurement_time_future_or_uncertain", blockers);
        }
        // The oldest plausible timestamp is used, preserving uncertainty in age.
        let Ok(oldest) = u64::try_from(center - uncertainty as i128) else {
            return fail("measurement_predates_runtime_epoch", blockers);
        };
        if now.saturating_sub(oldest) >= self.config.max_sample_age_ns {
            return fail("measurement_stale", blockers);
        }
        let Ok(newest) = u64::try_from(center + uncertainty as i128) else {
            return fail("measurement_time_overflow", blockers);
        };
        Some([oldest, newest])
    }
    /// Wait only for the declared uncertainty interval of an already-past
    /// publication. Never wait a genuinely future stamp into validity.
    pub fn publication_settle_delay_ns(&self, now:u64)->Option<u64> {
        self.config.sdk_compatibility.as_ref()?;
        if self.clock_error.is_some(){return None;}
        let mut delay=0;
        for (stamp,evidence) in [(self.joints.as_ref()?.0.stamp,self.config.joint_clock.as_ref()?), (self.imu.as_ref()?.0.stamp,self.config.imu_clock.as_ref()?)] {
            let source=stamp.ns()? as i128+evidence.source_to_unix_offset_ns as i128;
            let center=source-self.epoch.unix_ns as i128+self.epoch.runtime_ns as i128;
            if center<0 || center>now as i128 {return None;}
            let uncertainty=evidence.uncertainty_ns.checked_add(self.epoch.uncertainty_ns)?;
            if uncertainty>self.config.max_clock_uncertainty_ns {return None;}
            let upper=u64::try_from(center).ok()?.checked_add(uncertainty)?;
            delay=delay.max(upper.saturating_sub(now));
        }
        (delay>0).then_some(delay)
    }
    fn evaluate(&self, now: u64) -> (Vec<String>, Vec<String>, Option<NativeJoints>, Option<ImuCovarianceDiagnostics>, Option<[u64; 2]>, Option<[u64; 2]>, Option<u64>, bool) {
        let mut blockers = Vec::new();
        let compatibility = self.config.sdk_compatibility.is_some();
        let mut warnings = if compatibility {
            vec![
                "sdk_publication_time_is_not_verified_measurement_time".into(),
                "sdk_compatibility_supported_standing_trial_only_not_production_qualified".into(),
            ]
        } else {
            Vec::new()
        };
        if let Some(e) = &self.clock_error {
            blockers.push(e.clone());
        }
        if let Some(e) = &self.joint_error {
            blockers.push(e.clone());
        }
        if let Some(e) = &self.imu_error {
            blockers.push(e.clone());
        }
        let mut native = None;
        let mut joint_at = None;
        let mut imu_at = None;
        let mut imu_covariance = None;
        if let Some((j, _)) = &self.joints {
            native = decode_native(j).ok();
            joint_at = self.map_time(
                if compatibility { j.stamp } else { j.meas_stamp },
                self.config.joint_clock.as_ref(),
                now,
                "joint",
                &mut blockers,
            );
        } else {
            blockers.push("joint_message_missing".into());
        }
        if let Some((i, _)) = &self.imu {
            imu_at = self.map_time(
                i.stamp,
                self.config.imu_clock.as_ref(),
                now,
                "imu",
                &mut blockers,
            );
            let covariance = ImuCovarianceDiagnostics {
                orientation: covariance_diagnostics(&i.orientation_covariance),
                angular_velocity: covariance_diagnostics(&i.angular_velocity_covariance),
                linear_acceleration: covariance_diagnostics(&i.linear_acceleration_covariance),
            };
            for (kind, estimate) in [
                ("orientation", covariance.orientation),
                ("angular_velocity", covariance.angular_velocity),
                ("linear_acceleration", covariance.linear_acceleration),
            ] {
                // Keep the strict default contract unchanged; compatibility still
                // refuses missing or corrupt estimates in every IMU channel.
                if !compatibility && kind == "linear_acceleration" {
                    continue;
                }
                let reason = match estimate.status {
                    ImuCovarianceStatus::Unknown => Some("covariance_unknown"),
                    ImuCovarianceStatus::MissingEstimate => Some("estimate_missing"),
                    ImuCovarianceStatus::Invalid => Some("covariance_invalid"),
                    ImuCovarianceStatus::KnownValid => None,
                };
                if let Some(reason) = reason {
                    let message = format!("imu_{kind}_{reason}");
                    if compatibility && estimate.status == ImuCovarianceStatus::Unknown {
                        warnings.push(message);
                    } else {
                        blockers.push(message);
                    }
                }
            }
            imu_covariance = Some(covariance);
            match &self.config.imu_installation {
                None => blockers.push("imu_installation_basis_unknown".into()),
                Some(installation) => {
                    if installation.frame_id != i.frame_id {
                        blockers.push("imu_frame_mismatch".into());
                    }
                    if !compatibility && !installation.header_stamp_is_measurement_time {
                        blockers.push("imu_measurement_time_semantics_unverified".into());
                    }
                }
            }
        } else {
            blockers.push("imu_message_missing".into());
        }
        if let (Some(j), Some(i)) = (joint_at, imu_at) {
            // Compare the farthest possible endpoints, not just two oldest
            // timestamps: independent source uncertainties can hide real skew.
            let worst_skew = j[1].abs_diff(i[0]).max(i[1].abs_diff(j[0]));
            if worst_skew > self.config.max_pair_skew_ns {
                blockers.push("joint_imu_measurement_skew_exceeded".into());
            }
        }
        let observed = joint_at.zip(imu_at).map(|(j, i)| j[0].min(i[0]));
        (blockers, warnings, native, imu_covariance, joint_at, imu_at, observed, compatibility)
    }
    pub fn diagnostics(&self, now: u64) -> SourceDiagnostics {
        let (blockers, warnings, native, imu_covariance, joint_at, imu_at, observed, compatibility) =
            self.evaluate(now);
        SourceDiagnostics {
            generated_at_ns: now,
            mode: "READ_ONLY",
            sequence: self.sequence,
            native_joint_names: NAMES,
            native,
            joint_header: self.joints.as_ref().map(|(j, _)| j.clone()),
            imu: self.imu.as_ref().map(|(i, _)| i.clone()),
            imu_covariance,
            joint_received_at_ns: self.joints.as_ref().map(|(_, t)| *t),
            imu_received_at_ns: self.imu.as_ref().map(|(_, t)| *t),
            joint_measured_at_ns: (!compatibility).then_some(joint_at).flatten().map(|t| t[0]),
            imu_measured_at_ns: (!compatibility).then_some(imu_at).flatten().map(|t| t[0]),
            joint_measurement_window_ns: (!compatibility).then_some(joint_at).flatten(),
            imu_measurement_window_ns: (!compatibility).then_some(imu_at).flatten(),
            conservative_observed_at_ns: observed,
            sample_time_verified: !compatibility && blockers.is_empty() && observed.is_some(),
            timestamp_basis: TimestampBasis {
                joint: if compatibility {
                    "sdk_publication"
                } else {
                    "measurement"
                },
                imu: if compatibility {
                    "sdk_publication"
                } else {
                    "measurement"
                },
            },
            control_input_usable: blockers.is_empty() && observed.is_some(),
            warnings,
            blockers,
            rejected_joint_messages: self.rejected_joints,
            rejected_imu_messages: self.rejected_imu,
            world_odometry: self.odometry_diagnostics(now),
        }
    }
    #[cfg(feature = "execution-v3")]
    fn motor_state_from_evaluated(
        &self,
        now: u64,
        blockers: &[String],
        native: Option<NativeJoints>,
        observed: Option<u64>,
        compatibility: bool,
    ) -> Result<crate::execution_v3_q1::Q1MotorState, String> {
        if !blockers.is_empty() || observed.is_none() {
            return Err(format!("q1_source_unverified:{}", blockers.join(",")));
        }
        let native = native.ok_or("native_joint_state_missing")?;
        let imu = self.imu.as_ref().map(|(i, _)| i).ok_or("imu_missing")?;
        let installation = self
            .config
            .imu_installation
            .as_ref()
            .ok_or("imu_basis_unknown")?;
        let q = multiply(
            multiply(
                installation.project_world_from_imu_world,
                imu.quaternion_wxyz,
            ),
            conjugate(installation.pelvis_from_imu),
        );
        let omega = rotate(installation.pelvis_from_imu, imu.angular_velocity);
        if !omega
            .iter()
            .all(|v| v.is_finite() && (*v as f32).is_finite())
        {
            return Err("imu_transformed_angular_velocity_overflow".into());
        }
        let accel = rotate(installation.pelvis_from_imu, imu.linear_acceleration);
        let linear_acceleration_pelvis = if accel
            .iter()
            .all(|v| v.is_finite() && (*v as f32).is_finite())
        {
            accel.map(|v| v as f32)
        } else {
            [0.; 3]
        };
        Ok(crate::execution_v3_q1::Q1MotorState {
            sequence: self.sequence,
            observed_at_ns: observed.ok_or("source_time_missing")?,
            sample_time_verified: !compatibility && blockers.is_empty() && observed.is_some(),
            motor_position: native.position,
            motor_velocity: native.velocity,
            motor_effort: native.effort,
            temperature: native.temperature,
            gyro_pelvis: omega.map(|v| v as f32),
            linear_acceleration_pelvis,
            pelvis_quaternion: q.map(|v| v as f32),
            world_odometry: self.world_odometry(now),
        })
    }
    #[cfg(feature = "execution-v3")]
    pub fn motor_state_without_wait(
        &self,
        now: u64,
        previous: Option<crate::execution_v3_q1::Q1MotorState>,
    ) -> Result<crate::execution_v3_q1::Q1MotorState, String> {
        let (blockers, _, native, _, _, _, observed, compatibility) = self.evaluate(now);
        let current = self.motor_state_from_evaluated(now, &blockers, native, observed, compatibility);
        if current.is_ok() {
            return current;
        }
        let only_settling = !blockers.is_empty() && blockers.iter().all(|b| {
            matches!(b.as_str(), "joint_publication_time_future_or_uncertain" | "imu_publication_time_future_or_uncertain")
        });
        let only_skew = blockers.len() == 1
            && blockers[0] == "joint_imu_measurement_skew_exceeded";
        if (only_settling && self.publication_settle_delay_ns(now).is_some()) || only_skew {
            // Reserve margin on skew fallback so downstream validate_state() does not
            // reject the reused pair a few ms later as expired.
            let margin = if only_skew && self.config.max_sample_age_ns > 30_000_000 {
                15_000_000
            } else {
                0
            };
            if let Some(old) = previous.filter(|s| {
                now.checked_sub(s.observed_at_ns)
                    .is_some_and(|age| age.saturating_add(margin) < self.config.max_sample_age_ns)
            }) {
                // Use an already-valid prior pair with its original sequence and
                // timestamp. Never sleep a new publication into validity.
                return Ok(old);
            }
        }
        current
    }
    #[cfg(feature = "execution-v3")]
    pub fn motor_state(&self, now: u64) -> Result<crate::execution_v3_q1::Q1MotorState, String> {
        let (blockers, _, native, _, _, _, observed, compatibility) = self.evaluate(now);
        self.motor_state_from_evaluated(now, &blockers, native, observed, compatibility)
    }
}
fn decode_native(message: &RawJoints) -> Result<NativeJoints, String> {
    if message.joints.len() != 22 {
        return Err("joint_count_requires_exact_native_22".into());
    }
    let mut seen = [false; 22];
    let mut d = NativeJoints {
        position: [0.; 22],
        velocity: [0.; 22],
        effort: [0.; 22],
        temperature: [0.; 22],
        motor_voltage_raw: [0; 22],
    };
    for j in &message.joints {
        let i = NAMES
            .iter()
            .position(|n| *n == j.name)
            .ok_or_else(|| format!("unknown_native_joint:{}", j.name))?;
        if seen[i]
            || ![j.position, j.velocity, j.effort]
                .iter()
                .all(|v| v.is_finite() && (*v as f32).is_finite())
        {
            return Err("joint_duplicate_or_numeric_invalid".into());
        }
        seen[i] = true;
        d.position[i] = j.position as f32;
        d.velocity[i] = j.velocity as f32;
        d.effort[i] = j.effort as f32;
        d.temperature[i] = j.coil_temp.max(j.motor_temp) as f32;
        d.motor_voltage_raw[i] = j.motor_vol;
    }
    Ok(d)
}
fn unit(q: [f64; 4]) -> bool {
    q.iter().all(|v| v.is_finite()) && (q.iter().map(|v| v * v).sum::<f64>() - 1.).abs() < 0.001
}
#[cfg(any(feature = "execution-v3", test))]
fn conjugate([w, x, y, z]: [f64; 4]) -> [f64; 4] {
    [w, -x, -y, -z]
}
#[cfg(any(feature = "execution-v3", test))]
fn multiply([a, b, c, d]: [f64; 4], [w, x, y, z]: [f64; 4]) -> [f64; 4] {
    [
        a * w - b * x - c * y - d * z,
        a * x + b * w + c * z - d * y,
        a * y - b * z + c * w + d * x,
        a * z + b * y - c * x + d * w,
    ]
}
#[cfg(any(feature = "execution-v3", test))]
fn rotate(q: [f64; 4], [x, y, z]: [f64; 3]) -> [f64; 3] {
    let [_, x, y, z] = multiply(multiply(q, [0., x, y, z]), conjugate(q));
    [x, y, z]
}
fn covariance_diagnostics(c: &[f64; 9]) -> ImuEstimateDiagnostics {
    let status = covariance_status(c);
    ImuEstimateDiagnostics {
        status,
        estimate_present: status != ImuCovarianceStatus::MissingEstimate,
    }
}
fn covariance_status(c: &[f64; 9]) -> ImuCovarianceStatus {
    if c[0] == -1. {
        return ImuCovarianceStatus::MissingEstimate;
    }
    if c.iter().all(|x| *x == 0.) {
        return ImuCovarianceStatus::Unknown;
    }
    if !c.iter().all(|x| x.is_finite()) || c[0] < 0. || c[4] < 0. || c[8] < 0. {
        return ImuCovarianceStatus::Invalid;
    }
    // Covariance units and magnitude must not determine validity. Normalize
    // before products to avoid underflow/overflow and an absolute determinant
    // tolerance admitting a small but strongly indefinite matrix.
    let scale = c.iter().map(|x| x.abs()).fold(0., f64::max);
    let n = c.map(|x| x / scale);
    const RELATIVE_TOLERANCE: f64 = 1e-12;
    if (n[1] - n[3]).abs() > RELATIVE_TOLERANCE
        || (n[2] - n[6]).abs() > RELATIVE_TOLERANCE
        || (n[5] - n[7]).abs() > RELATIVE_TOLERANCE
    {
        return ImuCovarianceStatus::Invalid;
    }
    // Test the symmetric matrix after bounding the relative asymmetry. A real
    // symmetric 3x3 matrix is PSD iff every principal minor is nonnegative.
    let [a, d, f] = [n[0], n[4], n[8]];
    let [b, c, e] = [(n[1] + n[3]) / 2., (n[2] + n[6]) / 2., (n[5] + n[7]) / 2.];
    let minors = [a * d - b * b, a * f - c * c, d * f - e * e];
    let det = a * (d * f - e * e) - b * (b * f - e * c) + c * (b * e - d * c);
    if minors.iter().all(|minor| *minor >= -RELATIVE_TOLERANCE) && det >= -RELATIVE_TOLERANCE {
        ImuCovarianceStatus::KnownValid
    } else {
        ImuCovarianceStatus::Invalid
    }
}

#[cfg(feature = "ros2")]
pub mod ros {
    use super::*;
    use futures::{FutureExt, StreamExt};
    use r2r::{
        aimdk_msgs::msg::JointStateArray, nav_msgs::msg::Odometry, sensor_msgs::msg::Imu,
        std_msgs::msg::UInt8, QosProfile,
    };
    pub struct Q1RosSource {
        joints: Box<dyn futures::Stream<Item = JointStateArray> + Unpin>,
        imu: Box<dyn futures::Stream<Item = Imu> + Unpin>,
        odometry: Box<dyn futures::Stream<Item = Odometry> + Unpin>,
        odometry_status: Box<dyn futures::Stream<Item = UInt8> + Unpin>,
        odometry_topic: String,
        odometry_publishers_checked_at: u64,
        pub cache: Q1SourceCache,
    }
    impl Q1RosSource {
        /// This creates subscriptions only; it cannot create a command publisher.
        pub fn connect(node: &mut r2r::Node, config: SourceConfig) -> Result<Self, String> {
            let odometry_topic = config
                .odometry_topic
                .clone()
                .unwrap_or_else(|| DEFAULT_ODOMETRY_TOPIC.into());
            let odometry_status_topic = config
                .odometry_status_topic
                .clone()
                .unwrap_or_else(|| DEFAULT_ODOMETRY_STATUS_TOPIC.into());
            let cache = Q1SourceCache::new(config.clone(), RuntimeEpoch::capture()?)?;
            let qos = QosProfile {
                depth: 1,
                ..QosProfile::sensor_data()
            };
            let joints = Box::new(
                node.subscribe::<JointStateArray>(&config.joint_topic, qos.clone())
                    .map_err(|e| e.to_string())?,
            );
            let imu = Box::new(
                node.subscribe::<Imu>(&config.imu_topic, qos.clone())
                    .map_err(|e| e.to_string())?,
            );
            let odometry = Box::new(
                node.subscribe::<Odometry>(&odometry_topic, qos.clone())
                    .map_err(|e| e.to_string())?,
            );
            let odometry_status = Box::new(
                node.subscribe::<UInt8>(&odometry_status_topic, qos)
                    .map_err(|e| e.to_string())?,
            );
            Ok(Self {
                joints,
                imu,
                odometry,
                odometry_status,
                odometry_topic,
                odometry_publishers_checked_at: 0,
                cache,
            })
        }
        /// Bounded CPU work: spin and drain queued ROS2/DDS messages until
        /// empty (up to 256 spin passes) so 1kHz joints and 500Hz IMU stay synced.
        pub fn poll(&mut self, node: &mut r2r::Node, now: u64) {
            match RuntimeEpoch::capture() {
                Ok(epoch) => self.cache.check_runtime_epoch(epoch),
                Err(e) => {
                    self.cache.clock_error = Some(format!("runtime_epoch_capture_failed:{e}"))
                }
            }
            for _ in 0..256 {
                // r2r's spin_once(ZERO) executes rcl_take() at most once per topic;
                // iterate until all ready subscriptions yield no further messages.
                node.spin_once(std::time::Duration::ZERO);
                let rx_now = runtime_now_ns().max(now);
                let mut drained = false;
                while let Some(Some(m)) = self.joints.next().now_or_never() {
                    drained = true;
                    let raw = RawJoints {
                        stamp: time(&m.header.stamp),
                        meas_stamp: time(&m.header.meas_stamp),
                        sequence: m.header.sequence,
                        frame_id: m.header.frame_id,
                        joints: m
                            .joints
                            .into_iter()
                            .map(|j| RawJoint {
                                name: j.name,
                                position: j.position,
                                velocity: j.velocity,
                                effort: j.effort,
                                coil_temp: j.coil_temp,
                                motor_temp: j.motor_temp,
                                motor_vol: j.motor_vol,
                            })
                            .collect(),
                    };
                    let _ = self.cache.ingest_joints(raw, rx_now);
                }
                while let Some(Some(m)) = self.imu.next().now_or_never() {
                    drained = true;
                    let (
                        Ok(orientation_covariance),
                        Ok(angular_velocity_covariance),
                        Ok(linear_acceleration_covariance),
                    ) = (
                        m.orientation_covariance.try_into(),
                        m.angular_velocity_covariance.try_into(),
                        m.linear_acceleration_covariance.try_into(),
                    )
                    else {
                        self.cache.imu = None;
                        self.cache.imu_error = Some("imu_covariance_length_invalid".into());
                        self.cache.rejected_imu += 1;
                        continue;
                    };
                    let raw = RawImu {
                        stamp: time(&m.header.stamp),
                        frame_id: m.header.frame_id,
                        quaternion_wxyz: [
                            m.orientation.w,
                            m.orientation.x,
                            m.orientation.y,
                            m.orientation.z,
                        ],
                        angular_velocity: [
                            m.angular_velocity.x,
                            m.angular_velocity.y,
                            m.angular_velocity.z,
                        ],
                        linear_acceleration: [
                            m.linear_acceleration.x,
                            m.linear_acceleration.y,
                            m.linear_acceleration.z,
                        ],
                        orientation_covariance,
                        angular_velocity_covariance,
                        linear_acceleration_covariance,
                    };
                    let _ = self.cache.ingest_imu(raw, rx_now);
                }
                while let Some(Some(m)) = self.odometry.next().now_or_never() {
                    drained = true;
                    let raw = RawOdometry {
                        stamp: time(&m.header.stamp),
                        frame_id: m.header.frame_id,
                        child_frame_id: m.child_frame_id,
                        position: [
                            m.pose.pose.position.x,
                            m.pose.pose.position.y,
                            m.pose.pose.position.z,
                        ],
                        quaternion_wxyz: [
                            m.pose.pose.orientation.w,
                            m.pose.pose.orientation.x,
                            m.pose.pose.orientation.y,
                            m.pose.pose.orientation.z,
                        ],
                    };
                    let _ = self.cache.ingest_odometry(raw, rx_now);
                }
                while let Some(Some(m)) = self.odometry_status.next().now_or_never() {
                    drained = true;
                    self.cache.ingest_odometry_status(m.data);
                }
                if !drained {
                    break;
                }
            }
            if self.odometry_publishers_checked_at == 0
                || now.saturating_sub(self.odometry_publishers_checked_at)
                    >= ODOMETRY_PUBLISHER_CHECK_INTERVAL_NS
            {
                let count = node
                    .get_publishers_info_by_topic(&self.odometry_topic, false)
                    .map(|peers| peers.len())
                    .unwrap_or(0);
                self.cache.set_odometry_publishers(count);
                self.odometry_publishers_checked_at = now;
            }
        }
    }
    fn time(t: &r2r::builtin_interfaces::msg::Time) -> SdkTime {
        SdkTime {
            sec: t.sec,
            nanosec: t.nanosec,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn config() -> SourceConfig {
        let clock = ClockEvidence {
            source_clock: "sdk_test_clock".into(),
            evidence_id: "fixture-only".into(),
            source_to_unix_offset_ns: 0,
            uncertainty_ns: 2,
            valid_from_unix_ns: 1,
            valid_until_unix_ns: 20_000_000_000,
        };
        SourceConfig {
            sdk_compatibility: None,
            joint_topic: "/hal/joint_state".into(),
            imu_topic: "/imu".into(),
            odometry_topic: None,
            odometry_status_topic: None,
            max_sample_age_ns: 100_000_000,
            max_pair_skew_ns: 10_000_000,
            max_clock_uncertainty_ns: 100,
            joint_clock: Some(clock.clone()),
            imu_clock: Some(clock),
            imu_installation: Some(ImuInstallation {
                evidence_id: "fixture-only".into(),
                frame_id: "imu".into(),
                pelvis_from_imu: [1., 0., 0., 0.],
                project_world_from_imu_world: [1., 0., 0., 0.],
                header_stamp_is_measurement_time: true,
            }),
        }
    }
    fn joints(t: u64, seq: u32) -> RawJoints {
        RawJoints {
            stamp: SdkTime {
                sec: 15,
                nanosec: 0,
            },
            meas_stamp: stamp(t),
            sequence: seq,
            frame_id: "motors".into(),
            joints: NAMES
                .iter()
                .enumerate()
                .rev()
                .map(|(i, n)| RawJoint {
                    name: (*n).into(),
                    position: i as f64 / 10.,
                    velocity: 0.,
                    effort: 0.,
                    coil_temp: 20,
                    motor_temp: 25,
                    motor_vol: 48,
                })
                .collect(),
        }
    }
    fn stamp(t: u64) -> SdkTime {
        SdkTime {
            sec: (t / 1_000_000_000) as i32,
            nanosec: (t % 1_000_000_000) as u32,
        }
    }
    fn imu(t: u64) -> RawImu {
        RawImu {
            stamp: stamp(t),
            frame_id: "imu".into(),
            quaternion_wxyz: [1., 0., 0., 0.],
            angular_velocity: [1., 0., 0.],
            linear_acceleration: [0., 0., 9.8],
            orientation_covariance: [0.01, 0., 0., 0., 0.01, 0., 0., 0., 0.01],
            angular_velocity_covariance: [0.01, 0., 0., 0., 0.01, 0., 0., 0., 0.01],
            linear_acceleration_covariance: [0.; 9],
        }
    }
    fn cache(config: SourceConfig) -> Q1SourceCache {
        Q1SourceCache::new(
            config,
            RuntimeEpoch {
                unix_ns: 10_000_000_000,
                runtime_ns: 1_000_000_000,
                uncertainty_ns: 1,
            },
        )
        .unwrap()
    }
    fn sdk_compatibility_config() -> SourceConfig {
        let mut value = serde_json::to_value(config()).unwrap();
        value["sdk_compatibility"] = serde_json::json!({
            "profile_id":"supported-stand-fixture", "evidence_id":"fixture-only",
            "joint_time_basis":"sdk_publication", "imu_time_basis":"sdk_publication",
            "allow_unknown_imu_covariance":true
        });
        value["imu_installation"]["header_stamp_is_measurement_time"] = false.into();
        serde_json::from_value(value).unwrap()
    }
    fn publication_joints(t: u64) -> RawJoints {
        let mut j = joints(0, 0);
        j.stamp = stamp(t);
        j
    }
    #[test]
    fn publication_uncertainty_can_settle_without_accepting_future_or_refreshing_data() {
        let mut c=cache(sdk_compatibility_config());
        c.ingest_joints(publication_joints(10_000_000_000),1_000_000_000).unwrap();
        c.ingest_imu(imu(10_000_000_000),1_000_000_000).unwrap();
        assert_eq!(c.publication_settle_delay_ns(999_999_999),None);
        assert_eq!(c.publication_settle_delay_ns(1_000_000_000),Some(3));
        assert!(!c.diagnostics(1_000_000_000).control_input_usable);
        assert!(c.diagnostics(1_000_000_003).control_input_usable);
        assert_eq!(c.publication_settle_delay_ns(1_200_000_000),None);
        assert!(!c.diagnostics(1_200_000_000).control_input_usable);
    }
    #[test]
    #[cfg(feature = "execution-v3")]
    fn nonblocking_sample_keeps_prior_valid_pair_but_never_hides_future_or_invalid_feedback() {
        let mut c = cache(sdk_compatibility_config());
        c.ingest_joints(publication_joints(10_000_000_000),1_000_000_000).unwrap();
        c.ingest_imu(imu(10_000_000_000),1_000_000_000).unwrap();
        let old = c.motor_state(1_020_000_000).unwrap();
        c.ingest_joints(publication_joints(10_020_000_000),1_020_000_000).unwrap();
        c.ingest_imu(imu(10_020_000_000),1_020_000_000).unwrap();
        let settled = c.motor_state_without_wait(1_020_000_000,Some(old.clone())).unwrap();
        assert_eq!(settled.sequence,old.sequence);
        assert_eq!(settled.observed_at_ns,old.observed_at_ns);
        assert!(!settled.sample_time_verified);
        assert!(c.motor_state_without_wait(1_020_000_003,Some(old.clone())).unwrap().sequence>old.sequence);
        c.ingest_joints(publication_joints(10_030_000_000),1_020_000_000).unwrap();
        assert!(c.motor_state_without_wait(1_020_000_000,Some(old.clone())).is_err());
        assert!(c.motor_state_without_wait(1_200_000_000,Some(old.clone())).is_err());
        let mut invalid=publication_joints(10_020_000_000);invalid.joints[0].position=f64::NAN;
        assert!(c.ingest_joints(invalid,1_020_000_000).is_err());
        assert!(c.motor_state_without_wait(1_020_000_000,Some(old)).is_err());
    }
    #[test]
    #[cfg(feature = "execution-v3")]
    fn nonblocking_sample_bridges_transient_pair_skew_until_prior_expires() {
        let mut cfg = sdk_compatibility_config();
        cfg.max_sample_age_ns = 200_000_000;
        cfg.max_pair_skew_ns = 40_000_000;
        let mut c = cache(cfg);
        c.ingest_joints(publication_joints(10_000_000_000), 1_010_000_000).unwrap();
        c.ingest_imu(imu(10_000_000_000), 1_010_000_000).unwrap();
        let old = c.motor_state(1_020_000_000).unwrap();
        // New IMU frame advances by 60ms ahead of last joint frame (> 40ms max_pair_skew_ns).
        c.ingest_imu(imu(10_060_000_000), 1_065_000_000).unwrap();
        let bridged = c.motor_state_without_wait(1_065_000_000, Some(old.clone())).unwrap();
        assert_eq!(bridged.sequence, old.sequence);
        assert_eq!(bridged.observed_at_ns, old.observed_at_ns);
        // Once the prior pair approaches expiry (within 15ms safety margin), fail closed.
        assert!(c.motor_state_without_wait(1_186_000_000, Some(old)).is_err());
    }
    #[test]
    fn sdk_compatibility_preserves_unknown_covariance_and_unverified_measurement_time() {
        let mut c = cache(sdk_compatibility_config());
        c.ingest_joints(publication_joints(10_000_000_000), 1_010_000_000)
            .unwrap();
        let mut i = imu(10_000_000_000);
        i.orientation_covariance = [0.; 9];
        i.angular_velocity_covariance = [0.; 9];
        c.ingest_imu(i, 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        let v = serde_json::to_value(&d).unwrap();
        assert_eq!(v["control_input_usable"], true, "{v}");
        assert!(!d.sample_time_verified);
        assert_eq!(v["timestamp_basis"]["joint"], "sdk_publication");
        assert_eq!(v["timestamp_basis"]["imu"], "sdk_publication");
        assert!(d.joint_measured_at_ns.is_none());
        assert!(d.imu_measured_at_ns.is_none());
        assert!(d.joint_measurement_window_ns.is_none());
        assert_eq!(d.joint_header.unwrap().sequence, 0);
        assert_eq!(
            v["joint_header"]["meas_stamp"],
            serde_json::json!({"sec":0,"nanosec":0})
        );
        assert_eq!(
            v["imu"]["orientation_covariance"],
            serde_json::json!(([0.; 9]))
        );
        assert_eq!(v["imu_covariance"]["orientation"]["status"], "unknown");
        assert!(v["warnings"].as_array().unwrap().len() >= 3);
        #[cfg(feature = "execution-v3")]
        {
            let motor = c.motor_state(1_020_000_000).unwrap();
            assert!(!motor.sample_time_verified);
            assert_eq!(motor.observed_at_ns, 999_999_997);
        }
    }
    #[test]
    fn late_packets_do_not_clear_fresh_data_or_renew_its_original_timestamps() {
        for offset in [0, 1] {
            let mut c = cache(sdk_compatibility_config());
            c.ingest_joints(publication_joints(10_000_000_000), 1_010_000_000).unwrap();
            c.ingest_imu(imu(10_000_000_000), 1_010_000_000).unwrap();
            let before = c.diagnostics(1_020_000_000);
            let t = 10_000_000_000-offset;
            assert!(c.ingest_joints(publication_joints(t),1_030_000_000).is_err());
            assert!(c.ingest_imu(imu(t),1_030_000_000).is_err());
            let after = c.diagnostics(1_040_000_000);
            assert!(after.control_input_usable);
            assert_eq!(after.sequence,before.sequence);
            assert_eq!(after.joint_received_at_ns,before.joint_received_at_ns);
            assert_eq!(after.imu_received_at_ns,before.imu_received_at_ns);
            assert_eq!(after.conservative_observed_at_ns,before.conservative_observed_at_ns);
            assert_eq!(after.rejected_joint_messages,1);
            assert_eq!(after.rejected_imu_messages,1);
            assert!(!c.diagnostics(1_100_000_000).control_input_usable);
            c.ingest_joints(publication_joints(10_120_000_000),1_130_000_000).unwrap();
            c.ingest_imu(imu(10_120_000_000),1_130_000_000).unwrap();
            assert!(c.diagnostics(1_140_000_000).control_input_usable);
        }
    }
    #[test]
    fn sdk_compatibility_rejects_frozen_or_rolled_back_publication_and_expires_without_receipt_refresh(
    ) {
        for t in [10_000_000_000, 9_999_999_999] {
            let mut c = cache(sdk_compatibility_config());
            c.ingest_joints(publication_joints(10_000_000_000), 1_010_000_000)
                .unwrap();
            c.ingest_imu(imu(10_000_000_000), 1_010_000_000).unwrap();
            assert!(c.diagnostics(1_020_000_000).control_input_usable);
            assert!(!c.diagnostics(1_100_000_000).control_input_usable);
            assert!(c
                .ingest_joints(publication_joints(t), 1_200_000_000)
                .is_err());
            assert!(!c.diagnostics(1_200_000_000).control_input_usable);
            assert!(c.ingest_imu(imu(t), 1_200_000_000).is_err());
        }
    }
    #[test]
    fn sdk_compatibility_still_requires_real_clock_installation_frame_and_valid_estimates() {
        for case in 0..9 {
            let mut cfg = sdk_compatibility_config();
            match case {
                0 => cfg.joint_clock = None,
                1 => cfg.imu_clock = None,
                2 => cfg.imu_installation = None,
                _ => {}
            }
            let mut c = cache(cfg);
            let mut i = imu(10_000_000_000);
            match case {
                3 => i.frame_id = "wrong".into(),
                4 => i.orientation_covariance[0] = -1.,
                5 => i.angular_velocity_covariance[0] = f64::NAN,
                6 => i.quaternion_wxyz = [0.; 4],
                7 => i.angular_velocity = [f64::INFINITY; 3],
                8 => i.linear_acceleration_covariance[0] = -1.,
                _ => {}
            }
            c.ingest_joints(publication_joints(10_000_000_000), 1_010_000_000)
                .unwrap();
            let _ = c.ingest_imu(i, 1_010_000_000);
            assert!(
                !c.diagnostics(1_020_000_000).control_input_usable,
                "case {case}"
            );
        }
    }
    #[test]
    fn sdk_compatibility_requires_explicit_identity_and_same_machine_publication_clock() {
        let base = serde_json::to_value(sdk_compatibility_config()).unwrap();
        for (field, value) in [
            ("profile_id", serde_json::json!(" ")),
            ("evidence_id", serde_json::json!("")),
            ("joint_time_basis", serde_json::json!("measurement")),
            ("allow_unknown_imu_covariance", serde_json::json!(false)),
        ] {
            let mut v = base.clone();
            v["sdk_compatibility"][field] = value;
            assert!(
                serde_json::from_value::<SourceConfig>(v).map_or(true, |c| c.validate().is_err())
            );
        }
        let mut c = sdk_compatibility_config();
        c.joint_clock.as_mut().unwrap().source_to_unix_offset_ns = 1;
        assert!(c.validate().is_err());
    }
    #[test]
    fn decodes_native_order_and_uses_oldest_measurement_time() {
        let mut c = cache(config());
        c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
            .unwrap();
        c.ingest_imu(imu(10_005_000_000), 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        assert!(d.sample_time_verified, "{:?}", d.blockers);
        assert_eq!(d.conservative_observed_at_ns, Some(999_999_997));
        assert_eq!(d.native.unwrap().position[21], 2.1);
        // Neither repeated polling nor a later receipt can refresh source time.
        assert!(!c.diagnostics(1_100_000_000).sample_time_verified);
        assert!(c
            .ingest_joints(joints(10_000_000_000, 2), 1_200_000_000)
            .is_err());
        assert!(!c.diagnostics(1_200_000_000).sample_time_verified);
    }
    #[test]
    fn missing_meas_stamp_remains_visible_but_unverified() {
        let mut c = cache(config());
        let mut j = joints(10_000_000_000, 1);
        j.meas_stamp = SdkTime::default();
        c.ingest_joints(j, 1_010_000_000).unwrap();
        c.ingest_imu(imu(10_000_000_000), 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        assert!(d.native.is_some());
        assert!(!d.sample_time_verified);
        assert!(d
            .blockers
            .iter()
            .any(|s| s == "joint_measurement_time_missing_or_invalid"));
    }
    #[test]
    fn no_clock_mapping_is_not_inferred_from_receipt() {
        let mut cfg = config();
        cfg.joint_clock = None;
        let mut c = cache(cfg);
        c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
            .unwrap();
        c.ingest_imu(imu(10_000_000_000), 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        assert!(d.native.is_some());
        assert!(d.joint_measured_at_ns.is_none());
        assert!(!d.sample_time_verified);
    }
    #[test]
    fn rejects_missing_duplicate_unknown_nonfinite_or_overflowing_joint() {
        for scenario in 0..5 {
            let mut c = cache(config());
            let mut j = joints(10_000_000_000, 1);
            match scenario {
                0 => {
                    j.joints.pop();
                }
                1 => {
                    j.joints[0].name = j.joints[1].name.clone();
                }
                2 => j.joints[0].name = "invented_joint".into(),
                3 => j.joints[0].effort = f64::NAN,
                _ => j.joints[0].position = f64::MAX,
            }
            assert!(c.ingest_joints(j, 1_010_000_000).is_err());
            assert!(c.diagnostics(1_020_000_000).native.is_none());
        }
    }
    #[test]
    fn imu_covariance_diagnostics_distinguish_unknown_from_missing_estimates() {
        let mut c = cache(config());
        let mut i = imu(10_000_000_000);
        i.orientation_covariance = [0.; 9];
        i.angular_velocity_covariance = [-1., 0., 0., 0., 0., 0., 0., 0., 0.];
        c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
            .unwrap();
        c.ingest_imu(i, 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        let json = serde_json::to_value(&d).unwrap();
        assert_eq!(json["imu_covariance"]["orientation"]["status"], "unknown");
        assert_eq!(
            json["imu_covariance"]["orientation"]["estimate_present"],
            true
        );
        assert_eq!(
            json["imu_covariance"]["angular_velocity"]["status"],
            "missing_estimate"
        );
        assert_eq!(
            json["imu_covariance"]["angular_velocity"]["estimate_present"],
            false
        );
        assert_eq!(
            json["imu_covariance"]["linear_acceleration"]["status"],
            "unknown"
        );
        assert!(d.imu.is_some());
        assert_eq!(d.imu.as_ref().unwrap().orientation_covariance, [0.; 9]);
        assert!(!d.sample_time_verified);
        assert!(d
            .blockers
            .iter()
            .any(|s| s == "imu_orientation_covariance_unknown"));
        assert!(d
            .blockers
            .iter()
            .any(|s| s == "imu_angular_velocity_estimate_missing"));
        #[cfg(feature = "execution-v3")]
        assert!(c.motor_state(1_020_000_000).is_err());
    }

    #[test]
    fn imu_covariance_diagnostics_classify_psd_and_invalid_matrices() {
        let cases = [
            (
                [0.01, 0., 0., 0., 0.01, 0., 0., 0., 0.01],
                "known_valid",
                true,
            ),
            ([1., 2., 0., 2., 4., 0., 0., 0., 0.], "known_valid", true),
            ([f64::NAN, 0., 0., 0., 1., 0., 0., 0., 1.], "invalid", false),
            (
                [1., 0., 0., 0., f64::INFINITY, 0., 0., 0., 1.],
                "invalid",
                false,
            ),
            ([1., 0.2, 0., 0., 1., 0., 0., 0., 1.], "invalid", false),
            ([1., 0., 0., 0., -0.1, 0., 0., 0., 1.], "invalid", false),
            ([1., 2., 0., 2., 1., 0., 0., 0., 1.], "invalid", false),
            (
                [1., -0.9, -0.9, -0.9, 1., -0.9, -0.9, -0.9, 1.],
                "invalid",
                false,
            ),
        ];
        for (covariance, expected_status, expected_verified) in cases {
            let mut c = cache(config());
            let mut i = imu(10_000_000_000);
            i.orientation_covariance = covariance;
            c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
                .unwrap();
            c.ingest_imu(i, 1_010_000_000).unwrap();
            let d = c.diagnostics(1_020_000_000);
            let json = serde_json::to_value(&d).unwrap();
            assert_eq!(
                json["imu_covariance"]["orientation"]["status"],
                expected_status
            );
            assert_eq!(
                json["imu_covariance"]["orientation"]["estimate_present"],
                true
            );
            assert_eq!(
                d.sample_time_verified, expected_verified,
                "{:?}",
                d.blockers
            );
            if !expected_verified {
                assert!(d
                    .blockers
                    .iter()
                    .any(|s| s == "imu_orientation_covariance_invalid"));
            }
        }
    }

    #[test]
    fn indefinite_covariance_is_rejected_at_small_and_large_scales() {
        // Eigenvalues are -scale, 2*scale, 2*scale. Every 2x2 principal
        // minor is zero, so the determinant must catch the negative mode.
        for scale in [1e-150, 1e-6, 1., 1e6, 1e150] {
            let covariance = [1., -1., -1., -1., 1., -1., -1., -1., 1.].map(|x| x * scale);
            let mut c = cache(config());
            let mut i = imu(10_000_000_000);
            i.orientation_covariance = covariance;
            c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
                .unwrap();
            c.ingest_imu(i, 1_010_000_000).unwrap();
            let d = c.diagnostics(1_020_000_000);
            let json = serde_json::to_value(&d).unwrap();
            assert_eq!(
                json["imu_covariance"]["orientation"]["status"], "invalid",
                "scale={scale}"
            );
            assert!(!d.sample_time_verified, "scale={scale}");
            assert_eq!(d.imu.unwrap().orientation_covariance, covariance);
        }
    }

    #[test]
    fn known_psd_covariance_keeps_its_classification_across_scales() {
        for base in [
            [2., 0.5, 0.25, 0.5, 1., 0.125, 0.25, 0.125, 3.],
            [1., 2., 0., 2., 4., 0., 0., 0., 0.],
        ] {
            for scale in [1e-150, 1e-6, 1., 1e6, 1e150] {
                let covariance = base.map(|x| x * scale);
                let mut c = cache(config());
                let mut i = imu(10_000_000_000);
                i.orientation_covariance = covariance;
                c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
                    .unwrap();
                c.ingest_imu(i, 1_010_000_000).unwrap();
                let d = c.diagnostics(1_020_000_000);
                let json = serde_json::to_value(&d).unwrap();
                assert_eq!(
                    json["imu_covariance"]["orientation"]["status"], "known_valid",
                    "scale={scale}"
                );
                assert!(d.sample_time_verified, "scale={scale}: {:?}", d.blockers);
                assert_eq!(d.imu.unwrap().orientation_covariance, covariance);
            }
        }
    }

    #[test]
    fn asymmetric_covariance_is_rejected_independently_of_scale() {
        for scale in [1e-150, 1e-6, 1., 1e6, 1e150] {
            let covariance = [2., 0.25, 0., 0.25001, 1., 0., 0., 0., 1.].map(|x| x * scale);
            assert_eq!(
                covariance_status(&covariance),
                ImuCovarianceStatus::Invalid,
                "scale={scale}"
            );
        }
    }

    #[test]
    fn unknown_covariance_keeps_time_and_installation_blockers() {
        let mut cfg = config();
        cfg.joint_clock = None;
        cfg.imu_clock = None;
        cfg.imu_installation = None;
        let mut c = cache(cfg);
        let mut i = imu(10_000_000_000);
        i.orientation_covariance = [0.; 9];
        i.angular_velocity_covariance = [0.; 9];
        let mut j = joints(10_000_000_000, 0);
        j.meas_stamp = SdkTime::default();
        c.ingest_joints(j, 1_010_000_000).unwrap();
        c.ingest_imu(i, 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        let json = serde_json::to_value(&d).unwrap();
        assert_eq!(json["imu_covariance"]["orientation"]["status"], "unknown");
        assert!(!d.sample_time_verified);
        for reason in [
            "joint_measurement_time_missing_or_invalid",
            "imu_clock_mapping_unknown",
            "imu_installation_basis_unknown",
            "imu_orientation_covariance_unknown",
            "imu_angular_velocity_covariance_unknown",
        ] {
            assert!(d.blockers.iter().any(|s| s == reason), "missing {reason}");
        }
        #[cfg(feature = "execution-v3")]
        assert!(c.motor_state(1_020_000_000).is_err());
    }

    #[test]
    fn covariance_and_basis_must_be_known() {
        for scenario in 0..5 {
            let mut cfg = config();
            if scenario == 0 {
                cfg.imu_installation = None;
            }
            let mut c = cache(cfg);
            let mut i = imu(10_000_000_000);
            match scenario {
                1 => i.orientation_covariance = [0.; 9],
                2 => i.angular_velocity_covariance[0] = -1.,
                3 => i.frame_id = "unverified_frame".into(),
                4 => i.orientation_covariance[1] = 0.8,
                _ => {}
            }
            c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
                .unwrap();
            c.ingest_imu(i, 1_010_000_000).unwrap();
            assert!(!c.diagnostics(1_020_000_000).sample_time_verified);
        }
    }
    #[test]
    fn stale_future_skew_expired_and_uncertain_clocks_fail_closed() {
        for scenario in 0..5 {
            let mut cfg = config();
            if scenario == 3 {
                cfg.joint_clock.as_mut().unwrap().valid_until_unix_ns = 10_010_000_000;
            }
            if scenario == 4 {
                cfg.joint_clock.as_mut().unwrap().uncertainty_ns = 101;
            }
            let mut c = cache(cfg);
            let jt = match scenario {
                0 => 9_000_000_000,
                1 => 11_000_000_000,
                _ => 10_000_000_000,
            };
            let it = if scenario == 2 {
                10_019_000_000
            } else {
                10_000_000_000
            };
            c.ingest_joints(joints(jt, 1), 1_010_000_000).unwrap();
            c.ingest_imu(imu(it), 1_010_000_000).unwrap();
            assert!(
                !c.diagnostics(1_020_000_000).sample_time_verified,
                "scenario {scenario}"
            );
        }
    }
    #[test]
    fn source_uncertainty_cannot_hide_joint_imu_skew() {
        let mut cfg = config();
        cfg.max_pair_skew_ns = 5_000_000;
        cfg.max_clock_uncertainty_ns = 40_000_000;
        cfg.joint_clock.as_mut().unwrap().uncertainty_ns = 20_000_000;
        cfg.imu_clock.as_mut().unwrap().uncertainty_ns = 20_000_000;
        let mut c = cache(cfg);
        c.ingest_joints(joints(9_970_000_000, 1), 1_010_000_000)
            .unwrap();
        c.ingest_imu(imu(9_970_000_000), 1_010_000_000).unwrap();
        let d = c.diagnostics(1_020_000_000);
        assert_eq!(d.joint_measured_at_ns, d.imu_measured_at_ns);
        assert!(d.joint_measurement_window_ns.is_some());
        assert!(!d.sample_time_verified);
        assert!(d
            .blockers
            .iter()
            .any(|s| s == "joint_imu_measurement_skew_exceeded"));
    }
    #[test]
    fn joint_sequence_wrap_is_allowed_but_reset_is_rejected() {
        let mut c = cache(config());
        c.ingest_joints(joints(10_000_000_000, u32::MAX), 1_010_000_000)
            .unwrap();
        c.ingest_joints(joints(10_001_000_000, 0), 1_010_000_000)
            .unwrap();
        assert!(c
            .ingest_joints(joints(10_002_000_000, u32::MAX), 1_010_000_000)
            .is_err());
    }
    #[test]
    fn imu_rotation_has_explicit_direction_and_wxyz_order() {
        let s = 0.5_f64.sqrt();
        let v = rotate([s, 0., 0., s], [1., 0., 0.]);
        assert!(v[0].abs() < 1e-10);
        assert!((v[1] - 1.).abs() < 1e-10);
    }
    #[cfg(feature = "execution-v3")]
    #[test]
    fn execution_adapter_rotates_gyro_and_orientation() {
        let mut cfg = config();
        let s = 0.5_f64.sqrt();
        cfg.imu_installation.as_mut().unwrap().pelvis_from_imu = [s, 0., 0., s];
        let mut c = cache(cfg);
        c.ingest_joints(joints(10_000_000_000, 1), 1_010_000_000)
            .unwrap();
        c.ingest_imu(imu(10_000_000_000), 1_010_000_000).unwrap();
        let m = c.motor_state(1_020_000_000).unwrap();
        assert!((m.gyro_pelvis[1] - 1.).abs() < 1e-6);
        assert!((m.pelvis_quaternion[3] + s as f32).abs() < 1e-6);
    }
}

#[cfg(test)]
mod clock_relation_tests {
    use super::*;
    #[test]
    fn local_wall_jump_latches_invalidity_without_remapping_cache() {
        let cfg = SourceConfig {
            sdk_compatibility: None,
            joint_topic: "/joint".into(),
            imu_topic: "/imu".into(),
            odometry_topic: None,
            odometry_status_topic: None,
            max_sample_age_ns: 100,
            max_pair_skew_ns: 10,
            max_clock_uncertainty_ns: 5,
            joint_clock: None,
            imu_clock: None,
            imu_installation: None,
        };
        let mut c = Q1SourceCache::new(
            cfg,
            RuntimeEpoch {
                unix_ns: 1000,
                runtime_ns: 100,
                uncertainty_ns: 1,
            },
        )
        .unwrap();
        c.check_runtime_epoch(RuntimeEpoch {
            unix_ns: 1010,
            runtime_ns: 110,
            uncertainty_ns: 1,
        });
        assert!(c.clock_error.is_none());
        c.check_runtime_epoch(RuntimeEpoch {
            unix_ns: 5000,
            runtime_ns: 120,
            uncertainty_ns: 1,
        });
        assert!(c.clock_error.is_some());
        c.check_runtime_epoch(RuntimeEpoch {
            unix_ns: 1030,
            runtime_ns: 130,
            uncertainty_ns: 1,
        });
        assert!(c.clock_error.is_some());
        assert!(c
            .diagnostics(130)
            .blockers
            .iter()
            .any(|s| s == "runtime_unix_clock_relation_changed"));
    }
    #[test]
    fn malformed_sdk_times_are_never_normalized_into_fresh_samples() {
        assert_eq!(
            SdkTime {
                sec: -1,
                nanosec: 0
            }
            .ns(),
            None
        );
        assert_eq!(
            SdkTime {
                sec: 1,
                nanosec: 1_000_000_000
            }
            .ns(),
            None
        );
        assert_eq!(SdkTime::default().ns(), None);
    }
    #[test]
    fn native_rust_odometry_requires_unit_quaternion_publisher_and_freshness() {
        let cfg = SourceConfig {
            sdk_compatibility: None,
            joint_topic: "/joint".into(),
            imu_topic: "/imu".into(),
            odometry_topic: Some(DEFAULT_ODOMETRY_TOPIC.into()),
            odometry_status_topic: Some(DEFAULT_ODOMETRY_STATUS_TOPIC.into()),
            max_sample_age_ns: 100_000_000,
            max_pair_skew_ns: 10_000_000,
            max_clock_uncertainty_ns: 100,
            joint_clock: None,
            imu_clock: None,
            imu_installation: None,
        };
        let mut cache = Q1SourceCache::new(
            cfg,
            RuntimeEpoch {
                unix_ns: 1_000_000_000,
                runtime_ns: 1_000,
                uncertainty_ns: 1,
            },
        )
        .unwrap();
        let valid_msg = RawOdometry {
            stamp: SdkTime {
                sec: 10,
                nanosec: 500,
            },
            frame_id: "odom".into(),
            child_frame_id: "base_link".into(),
            position: [0.1, -0.2, 0.42],
            quaternion_wxyz: [1., 0., 0., 0.],
        };
        cache.ingest_odometry_status(4);
        cache.ingest_odometry(valid_msg.clone(), 1_000_000).unwrap();
        // Without an active publisher, odometry must not report valid.
        let d = cache.diagnostics(1_010_000).world_odometry.unwrap();
        assert!(!d.valid);
        assert_eq!(d.estimator_status, Some(4));

        cache.set_odometry_publishers(1);
        let d = cache.diagnostics(1_010_000).world_odometry.unwrap();
        assert!(d.valid);
        assert_eq!(d.age_ns, Some(10_000));
        assert_eq!(d.position, Some([0.1, -0.2, 0.42]));

        // Stale odometry beyond MAX_ODOMETRY_AGE_NS must become invalid.
        let d_stale = cache
            .diagnostics(1_000_000 + MAX_ODOMETRY_AGE_NS)
            .world_odometry
            .unwrap();
        assert!(!d_stale.valid);

        // Non-unit quaternion must be rejected and clear cached pose.
        let mut bad = valid_msg;
        bad.quaternion_wxyz = [2., 0., 0., 0.];
        assert!(cache.ingest_odometry(bad, 2_000_000).is_err());
        let d_bad = cache.diagnostics(2_010_000).world_odometry.unwrap();
        assert!(!d_bad.valid);
        assert_eq!(d_bad.rejected_messages, 1);
    }
}

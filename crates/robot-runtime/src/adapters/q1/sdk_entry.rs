//! Local SDK server configuration and finite damping state machine. No middleware
//! is started by parsing or testing these structures.
use crate::{
    execution_v3_q1::{Q1HardwareProfile, Q1MotorState, Q1Slot, TrustedLocalQ1Approval, HAL_ORDER},
    q1_sdk_source::{unix_now_ns, SourceConfig},
};
use edge_core::{
    execution::{Binding, Mode, Qualification, SourceBinding},
    execution_wire::monotonic_ns,
};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

/// Read-only software preflight shared by the server and deployment tooling.
/// Contains no ROS context, SDK ownership lock, socket bind or audit file creation.
/// The private key is deliberately excluded from Debug/Serialize output.
pub struct SdkEntryPreflight {
    pub config: SdkEntryConfig,
    pub physical: Option<PhysicalSdkPreflight>,
}
pub struct PhysicalSdkPreflight {
    pub runtime_session: String,
    pub approval: TrustedLocalQ1Approval,
    pub hardware: Q1HardwareProfile,
    pub qualification: Qualification,
    pub key: Vec<u8>,
}
pub fn preflight_sdk_entry(
    config_path: &Path,
    config_sha256: Option<&str>,
    enable_publisher: bool,
) -> Result<SdkEntryPreflight, String> {
    let data = if enable_publisher {
        read_local_evidence(
            config_path,
            config_sha256.ok_or("enabled_sdk_server_requires_config_sha256")?,
        )?
    } else {
        let d = read_bounded_configuration(config_path).map_err(|e| e.to_string())?;
        if d.len() > 64 * 1024 {
            return Err("sdk_entry_config_too_large".into());
        }
        d
    };
    if !enable_publisher {
        if let Some(expected) = config_sha256 {
            use sha2::{Digest, Sha256};
            if expected.len() != 64 || format!("{:x}", Sha256::digest(&data)) != expected {
                return Err("sdk_readonly_configuration_digest_mismatch".into());
            }
        }
    }
    let config: SdkEntryConfig = serde_json::from_slice(&data).map_err(|e| e.to_string())?;
    config.source.validate()?;
    // Validate all physical configuration before ROS context/node creation.
    let physical = if enable_publisher {
        let w = config
            .write
            .as_ref()
            .ok_or("publisher_requires_explicit_write_configuration")?;
        validate_write_shape(w)?;
        let session = format!("q1-sdk-{:032x}", rand::random::<u128>());
        let binding = Binding {
            robot_id: w.robot_id.clone(),
            hardware_profile: w.hardware_profile.clone(),
            model_package: w.model_package.clone(),
            runtime_session: session.clone(),
            control_epoch: monotonic_ns(),
            task_id: w.startup_task_id.clone(),
            task_generation: 1,
            model_generation: 1,
            mode: w.mode,
            source: if w.mode == Mode::HumanH1 { w.trusted_source.clone() } else { None },
        };
        let approval_started_at = monotonic_ns();
        let mut approval = TrustedLocalQ1Approval::load(
            &w.approval_file,
            &w.approval_sha256,
            &binding,
            approval_started_at,
        )?;
        if let Some(human) = &w.human_h1_approval {
            let mut human_binding = binding.clone();
            human_binding.task_id = "human_h1".into();
            human_binding.mode = Mode::HumanH1;
            human_binding.source = w.trusted_source.clone();
            let human = TrustedLocalQ1Approval::load(
                &human.file, &human.sha256, &human_binding, approval_started_at,
            )?;
            approval = approval.with_human_h1(human)?;
        } else if w.mode == Mode::Motion && w.trusted_source.is_some() {
            return Err("q1_motion_trusted_source_requires_human_h1_approval".into());
        }
        let q = approval.qualification();
        let hardware = approval.hardware_profile().clone();
        w.operational_evidence
            .validate_for_profile(&hardware, unix_now_ns()?)?;
        w.damping_exit.validate(&hardware, q.protective_exit_ns)?;
        if let Some(t) = &hardware.supervised_standing_trial {
            let legacy = t.historical(&hardware)?;
            let i = config
                .source
                .imu_installation
                .as_ref()
                .ok_or("trial_requires_explicit_legacy_imu_assumption")?;
            if config.source.sdk_compatibility.is_none()
                || config.source.max_pair_skew_ns
                    > if t.hoisted_sdk {
                        (legacy.sensor_skew_s * 1e9) as u64
                    } else {
                        20_000_000
                    }
                || config.source.joint_topic != legacy.joint_topic
                || config.source.imu_topic != legacy.imu_topic
                || w.command_topic != legacy.command_topic
                || i.frame_id != legacy.imu_frame
                || i.header_stamp_is_measurement_time
                || i.pelvis_from_imu != [1., 0., 0., 0.]
                || i.project_world_from_imu_world != [1., 0., 0., 0.]
                || w.damping_exit
                    .damping
                    .iter()
                    .enumerate()
                    .any(|(n, v)| *v > legacy.fault_kd[n])
            {
                return Err(
                    "trial_source_or_exit_differs_from_approved_historical_assumptions".into(),
                );
            }
        }
        if config.source.max_sample_age_ns > hardware.max_observation_age_ns {
            return Err("source_age_bound_exceeds_local_hardware_bound".into());
        }
        let now = monotonic_ns();
        let wall = unix_now_ns()?;
        let horizon = wall
            .checked_add(q.valid_until_ns.saturating_sub(now))
            .and_then(|n| n.checked_add(q.protective_exit_ns))
            .ok_or("sdk_evidence_horizon_overflow")?;
        if w.operational_evidence.valid_until_unix_ns <= horizon {
            return Err("ownership_evidence_does_not_cover_runtime_and_finite_exit".into());
        }
        for e in [&config.source.joint_clock, &config.source.imu_clock] {
            if e.as_ref().is_none_or(|e| e.valid_until_unix_ns <= horizon) {
                return Err("source_clock_evidence_does_not_cover_runtime_and_finite_exit".into());
            }
        }
        let compatibility = config.source.sdk_compatibility.as_ref();
        if compatibility.is_some_and(|c| c.profile_id != w.hardware_profile) {
            return Err("sdk_compatibility_profile_does_not_match_approved_hardware".into());
        }
        if config
            .source
            .imu_installation
            .as_ref()
            .is_none_or(|i| compatibility.is_none() && !i.header_stamp_is_measurement_time)
        {
            return Err("physical_sdk_requires_measured_imu_time_and_installation".into());
        }
        let key = read_execution_key(&w.key_file)?;
        Some(PhysicalSdkPreflight {
            runtime_session: session,
            approval,
            hardware,
            qualification: q,
            key,
        })
    } else {
        None
    };
    Ok(SdkEntryPreflight { config, physical })
}
fn read_bounded_configuration(path: &Path) -> Result<Vec<u8>, String> {
    use std::io::Read;
    let mut bytes = Vec::new();
    std::fs::File::open(path)
        .map_err(|e| e.to_string())?
        .take(64 * 1024 + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() > 64 * 1024 {
        return Err("sdk_entry_config_too_large".into());
    }
    Ok(bytes)
}
pub fn validate_write_configuration(w: &SdkWriteConfig) -> Result<(), String> {
    w.operational_evidence.validate(unix_now_ns()?)?;
    validate_write_shape(w)
}
fn validate_write_shape(w: &SdkWriteConfig) -> Result<(), String> {
    if w.principal.is_empty()
        || w.principal == "runtime"
        || !w.command_topic.starts_with('/')
        || w.command_topic.chars().any(char::is_whitespace)
        || w.discovery_settle_ns < 100_000_000
        || w.discovery_settle_ns > 10_000_000_000
        || w.audit_max_bytes < 1_048_576
        || w.audit_max_bytes > 1_073_741_824
    {
        return Err("invalid_sdk_write_identity_topic_discovery_or_audit_bounds".into());
    }
    let addr: std::net::SocketAddr = w
        .bind
        .parse()
        .map_err(|_| "sdk_bind_requires_literal_socket_address")?;
    if !addr.ip().is_loopback() && !w.allow_non_loopback {
        return Err("non_loopback_execution_requires_explicit_config".into());
    }
    Ok(())
}
/// Checks a telemetry-only TCP configuration without opening ROS or a socket.
pub fn preflight_readonly_transport(
    bind: std::net::SocketAddr,
    key_file: &Path,
    principal: &str,
) -> Result<Vec<u8>, String> {
    if !bind.ip().is_loopback() || bind.port() == 0 {
        return Err("readonly_transport_requires_nonzero_loopback".into());
    }
    if principal.is_empty()
        || principal == "runtime"
        || principal.len() > 128
        || principal.chars().any(char::is_control)
    {
        return Err("invalid_readonly_transport_principal".into());
    }
    read_execution_key(key_file)
}
pub fn read_execution_key(path: &Path) -> Result<Vec<u8>, String> {
    use std::{
        io::Read,
        os::unix::fs::{MetadataExt, OpenOptionsExt},
    };
    let mut f = std::fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| e.to_string())?;
    let m = f.metadata().map_err(|e| e.to_string())?;
    if !m.is_file() || m.mode() & 0o077 != 0 || m.len() < 32 || m.len() > 4096 {
        return Err("key_file_requires_regular_private_32_to_4096_bytes".into());
    }
    let mut key = Vec::new();
    (&mut f)
        .take(4097)
        .read_to_end(&mut key)
        .map_err(|e| e.to_string())?;
    if !(32..=4096).contains(&key.len()) {
        return Err("key_file_size_changed".into());
    }
    Ok(key)
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SdkEntryConfig {
    pub source: SourceConfig,
    pub write: Option<SdkWriteConfig>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SdkWriteConfig {
    pub bind: String,
    pub allow_non_loopback: bool,
    pub key_file: PathBuf,
    pub principal: String,
    pub command_topic: String,
    pub approval_file: PathBuf,
    pub approval_sha256: String,
    pub robot_id: String,
    pub hardware_profile: String,
    pub model_package: String,
    pub startup_task_id: String,
    pub mode: Mode,
    pub trusted_source: Option<SourceBinding>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub human_h1_approval: Option<HumanH1ApprovalConfig>,
    pub audit_file: PathBuf,
    pub audit_max_bytes: u64,
    pub discovery_settle_ns: u64,
    pub operational_evidence: OperationalEvidence,
    pub damping_exit: DampingExitConfig,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct HumanH1ApprovalConfig {
    pub file: PathBuf,
    pub sha256: String,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct OperationalEvidence {
    pub evidence_id: String,
    pub valid_until_unix_ns: u64,
    pub vendor_mc_released: bool,
    pub competing_writers_excluded: bool,
    pub hardware_watchdog_confirmed: bool,
}
impl OperationalEvidence {
    pub fn validate_for_profile(
        &self,
        hardware: &Q1HardwareProfile,
        now_unix: u64,
    ) -> Result<(), String> {
        let Some(trial) = &hardware.supervised_standing_trial else {
            return self.validate(now_unix);
        };
        hardware.validate()?;
        if self.evidence_id != trial.evidence_id
            || now_unix >= self.valid_until_unix_ns
            || !self.vendor_mc_released
            || !self.competing_writers_excluded
            || self.hardware_watchdog_confirmed
        {
            return Err("trial_requires_scoped_ownership_and_explicit_unknown_watchdog".into());
        }
        Ok(())
    }
    pub fn validate(&self, now_unix: u64) -> Result<(), String> {
        if self.evidence_id.is_empty()
            || now_unix >= self.valid_until_unix_ns
            || !self.vendor_mc_released
            || !self.competing_writers_excluded
            || !self.hardware_watchdog_confirmed
        {
            return Err("q1_operational_ownership_or_watchdog_evidence_missing_or_expired".into());
        }
        Ok(())
    }
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct DampingExitConfig {
    pub stop_profile: String,
    pub evidence_id: String,
    pub confirmed_for_this_hardware: bool,
    pub damping: [f32; 22],
    pub stopped_velocity_rad_s: [f32; 22],
    pub stable_measurement_ns: u64,
    pub minimum_distinct_measurements: u32,
    /// Guard conditions under which this local stop profile is explicitly approved.
    pub permitted_guard_violations: Vec<ExitGuard>,
    pub effort_limit_behavior: ExitEffortLimitBehavior,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ExitGuard {
    PositionLimits,
    VelocityLimits,
    EffortLimits,
    TemperatureLimit,
    TiltLimit,
}
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ExitEffortLimitBehavior {
    /// The approved damping is an upper bound; reduce it to stay inside effort.
    ReduceDamping,
    /// Explicitly fault and leave the physical fallback to the confirmed watchdog.
    Fault,
}
impl DampingExitConfig {
    pub fn validate(
        &self,
        hardware: &Q1HardwareProfile,
        exit_budget_ns: u64,
    ) -> Result<(), String> {
        if self.stop_profile != hardware.stop_profile
            || self.evidence_id.is_empty()
            || (hardware.supervised_standing_trial.is_none() && !self.confirmed_for_this_hardware)
            || self.stable_measurement_ns == 0
            || self.stable_measurement_ns >= exit_budget_ns
            || self.minimum_distinct_measurements < 2
            || self.damping.iter().any(|v| !v.is_finite() || *v <= 0.)
            || self
                .stopped_velocity_rad_s
                .iter()
                .enumerate()
                .any(|(i, v)| !v.is_finite() || *v <= 0. || *v > hardware.max_velocity[i])
        {
            return Err(
                "q1_finite_damping_exit_requires_explicit_hardware_evidence_and_bounds".into(),
            );
        }
        if let Some(trial) = hardware
            .supervised_standing_trial
            .as_ref()
            .filter(|t| !t.hoisted_sdk)
        {
            if self.evidence_id != trial.evidence_id
                || self.confirmed_for_this_hardware
                || exit_budget_ns > 500_000_000
                || self.minimum_distinct_measurements < 5
                || self.stable_measurement_ns < 100_000_000
                || self.damping.iter().any(|v| *v > 0.8)
                || self.stopped_velocity_rad_s.iter().any(|v| *v > 0.1)
                || !self.permitted_guard_violations.is_empty()
                || self.effort_limit_behavior != ExitEffortLimitBehavior::ReduceDamping
            {
                return Err("trial_finite_exit_must_preserve_approved_unverified_bounds".into());
            }
        }
        Ok(())
    }
}
/// A single finite stop episode. Confirmation uses advancing *measurement* time
/// after the first damping publication, never callback count or receipt time.
#[derive(Default)]
pub struct DampingExit {
    deadline: Option<u64>,
    first_published_at: Option<u64>,
    stable_since: Option<u64>,
    last_sequence: Option<u64>,
    last_measurement_at: Option<u64>,
    measurements: u32,
}
impl DampingExit {
    pub fn prepare(
        &mut self,
        config: &DampingExitConfig,
        hardware: &Q1HardwareProfile,
        state: &Q1MotorState,
        now: u64,
        deadline: u64,
    ) -> Result<([Q1Slot; 22], bool), String> {
        if now >= deadline {
            return Err("q1_finite_exit_deadline_expired".into());
        }
        if hardware.supervised_standing_trial.is_some() {
            hardware.validate()?;
            config.validate(hardware, 500_000_000)?;
            if deadline - now > 500_000_000 {
                return Err("trial_stop_window_exceeds_500ms".into());
            }
        }
        validate_exit_measurement(config, hardware, state, now)?;
        if self.deadline != Some(deadline) {
            *self = Self {
                deadline: Some(deadline),
                ..Self::default()
            };
        }
        if config.effort_limit_behavior == ExitEffortLimitBehavior::Fault
            && (0..22).any(|i| {
                config.damping[i] as f64 * state.motor_velocity[i].abs() as f64
                    > hardware.max_effort[i] as f64
            })
        {
            return Err("q1_finite_exit_damping_effort_exceeded".into());
        }
        let velocity_stable =
            (0..22).all(|i| state.motor_velocity[i].abs() <= config.stopped_velocity_rad_s[i]);
        // A fresh joint update can reveal motion while the aggregate timestamp
        // remains pinned to an older IMU frame. Such motion still breaks the
        // continuous stable window, even though it cannot add a new count.
        if !velocity_stable {
            self.stable_since = None;
            self.measurements = 0;
        }
        let distinct = self.last_sequence.is_none_or(|last| state.sequence > last)
            && self
                .last_measurement_at
                .is_none_or(|last| state.observed_at_ns > last);
        let after_publication = self
            .first_published_at
            .is_some_and(|published| state.observed_at_ns > published);
        if distinct && after_publication {
            self.last_sequence = Some(state.sequence);
            self.last_measurement_at = Some(state.observed_at_ns);
            if (0..22).all(|i| state.motor_velocity[i].abs() <= config.stopped_velocity_rad_s[i]) {
                let since = *self.stable_since.get_or_insert(state.observed_at_ns);
                self.measurements = self.measurements.saturating_add(1);
                let confirmed = state
                    .observed_at_ns
                    .checked_sub(since)
                    .is_some_and(|t| t >= config.stable_measurement_ns)
                    && self.measurements >= config.minimum_distinct_measurements;
                return Ok((damping_slots(config, hardware, state), confirmed));
            }
            self.stable_since = None;
            self.measurements = 0;
        }
        Ok((damping_slots(config, hardware, state), false))
    }
    pub fn published(&mut self, at: u64) {
        self.first_published_at.get_or_insert(at);
    }
}
fn validate_exit_measurement(
    config: &DampingExitConfig,
    hardware: &Q1HardwareProfile,
    state: &Q1MotorState,
    now: u64,
) -> Result<(), String> {
    if (!state.sample_time_verified && hardware.supervised_standing_trial.is_none())
        || state.sequence == 0
        || now
            .checked_sub(state.observed_at_ns)
            .is_none_or(|age| age >= hardware.max_observation_age_ns)
        || !state
            .motor_position
            .iter()
            .chain(state.motor_velocity.iter())
            .chain(state.motor_effort.iter())
            .chain(state.temperature.iter())
            .chain(state.gyro_pelvis.iter())
            .chain(state.pelvis_quaternion.iter())
            .all(|v| v.is_finite())
    {
        return Err("q1_finite_exit_requires_fresh_finite_measured_state".into());
    }
    let norm: f32 = state.pelvis_quaternion.iter().map(|v| v * v).sum();
    if hardware
        .supervised_standing_trial
        .as_ref()
        .is_some_and(|t| {
            !t.hoisted_sdk
                && state.gyro_pelvis.iter().map(|v| v * v).sum::<f32>().sqrt() > t.max_gyro_rad_s
        })
    {
        return Err("trial_exit_gyro_guard_exceeded".into());
    }
    if (norm - 1.).abs() > 0.01 {
        return Err("q1_finite_exit_invalid_measured_orientation".into());
    }
    if hardware.hoisted_sdk() {
        return Ok(());
    }
    let [_, x, y, _] = state.pelvis_quaternion;
    let tilt = (1. - 2. * (x * x + y * y)).clamp(-1., 1.).acos();
    let violations = [
        (
            ExitGuard::PositionLimits,
            (0..22).any(|i| {
                state.motor_position[i] < hardware.lower_motor[i]
                    || state.motor_position[i] > hardware.upper_motor[i]
            }),
        ),
        (
            ExitGuard::VelocityLimits,
            (0..22).any(|i| state.motor_velocity[i].abs() > hardware.max_velocity[i]),
        ),
        (
            ExitGuard::EffortLimits,
            (0..22).any(|i| state.motor_effort[i].abs() > hardware.max_effort[i]),
        ),
        (
            ExitGuard::TemperatureLimit,
            state
                .temperature
                .iter()
                .any(|t| *t > hardware.max_temperature),
        ),
        (ExitGuard::TiltLimit, tilt > hardware.max_tilt_rad),
    ];
    if violations
        .iter()
        .any(|(guard, violated)| *violated && !config.permitted_guard_violations.contains(guard))
    {
        return Err("q1_finite_exit_guard_condition_not_locally_approved".into());
    }
    Ok(())
}
/// Bound both actual middleware handoff and callback confirmation by the
/// finite-stop deadline and the measured sample's own validity. Check the
/// source validity before entering the middleware; there is no SDK duration budget.
pub fn finite_exit_deadlines(
    hardware: &Q1HardwareProfile,
    state: &Q1MotorState,
    stop_deadline: u64,
    now: u64,
) -> Result<(u64, u64), String> {
    let source_expiry = state
        .observed_at_ns
        .checked_add(hardware.max_observation_age_ns)
        .ok_or("q1_finite_exit_source_expiry_overflow")?;
    let confirmation_deadline = stop_deadline.min(source_expiry);
    let handoff_deadline=confirmation_deadline;
    if now >= handoff_deadline {
        return Err("q1_finite_exit_source_or_confirmation_expired".into());
    }
    Ok((handoff_deadline, confirmation_deadline))
}
fn damping_slots(
    config: &DampingExitConfig,
    hardware: &Q1HardwareProfile,
    state: &Q1MotorState,
) -> [Q1Slot; 22] {
    std::array::from_fn(|slot| {
        let i = HAL_ORDER[slot];
        Q1Slot {
            native_index: i,
            position: state.motor_position[i] as f64,
            stiffness: 0.,
            damping: match config.effort_limit_behavior {
                ExitEffortLimitBehavior::Fault => config.damping[i] as f64,
                ExitEffortLimitBehavior::ReduceDamping => {
                    let speed = state.motor_velocity[i].abs() as f64;
                    if speed == 0. {
                        config.damping[i] as f64
                    } else {
                        // Small arithmetic margin keeps the computed measured
                        // damping effort below the configured absolute bound.
                        (config.damping[i] as f64)
                            .min(hardware.max_effort[i] as f64 * (1. - 1e-12) / speed)
                    }
                }
            },
        }
    })
}
/// Root-owned, digest-pinned, bounded regular file. Opens without following a
/// final symlink and validates the opened descriptor before reading.
pub fn read_local_evidence(path: &Path, expected_sha256: &str) -> Result<Vec<u8>, String> {
    use sha2::{Digest, Sha256};
    use std::{
        io::Read,
        os::unix::fs::{MetadataExt, OpenOptionsExt},
    };
    if expected_sha256.len() != 64 || !expected_sha256.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err("q1_evidence_sha256_required".into());
    }
    let mut file = std::fs::OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
        .open(path)
        .map_err(|e| e.to_string())?;
    let meta = file.metadata().map_err(|e| e.to_string())?;
    if !meta.is_file() || meta.uid() != 0 || meta.mode() & 0o022 != 0 || meta.len() > 64 * 1024 {
        return Err("q1_evidence_requires_bounded_root_owned_non_writable_regular_file".into());
    }
    let mut data = Vec::new();
    (&mut file)
        .take(64 * 1024 + 1)
        .read_to_end(&mut data)
        .map_err(|e| e.to_string())?;
    if data.len() > 64 * 1024 || format!("{:x}", Sha256::digest(&data)) != expected_sha256 {
        return Err("q1_local_evidence_digest_mismatch".into());
    }
    Ok(data)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn trial_hardware() -> Q1HardwareProfile {
        let mut v = serde_json::to_value(hardware()).unwrap();
        v["sdk_nonblocking_verified"] = false.into();
        v["hardware_watchdog_verified"] = false.into();
        v["max_step_rad"] = 0.01.into();
        v["max_temperature"] = 60.into();
        v["max_observation_age_ns"] = 80000000u64.into();
        v["max_velocity"] = serde_json::json!(vec![0.25; 22]);
        v["supervised_standing_trial"] = serde_json::json!({"evidence_id":"trial-fixture","historical_profile_file":"/tmp/local-historical.json","historical_profile_sha256":"a".repeat(64),
            "onsite_support_and_estop_confirmed":true,"timestamp_basis":"sdk_publication","imu_basis":"legacy_assumed_identity","neutral_position":vec![0.;22],
            "max_episode_ns":10000000000u64,"max_target_velocity_rad_s":0.08,"max_entry_error_rad":0.2,"max_gyro_rad_s":0.15,"initial_gain_scale":0.05,"gain_ramp_ns":2000000000u64});
        serde_json::from_value(v).unwrap()
    }
    fn trial_exit() -> DampingExitConfig {
        let mut c = config();
        c.evidence_id = "trial-fixture".into();
        c.confirmed_for_this_hardware = false;
        c.damping = [0.8; 22];
        c.stopped_velocity_rad_s = [0.1; 22];
        c.stable_measurement_ns = 100_000_000;
        c.minimum_distinct_measurements = 5;
        c.permitted_guard_violations.clear();
        c.effort_limit_behavior = ExitEffortLimitBehavior::ReduceDamping;
        c
    }
    #[test]
    fn trial_exit_retains_unknown_confirmation_and_requires_post_publication_stability() {
        let h = trial_hardware();
        let c = trial_exit();
        assert!(
            c.validate(&h, 500_000_000).is_ok(),
            "trial stop is explicitly unverified, not a fabricated confirmed hardware stop"
        );
        let mut exit = DampingExit::default();
        let start = 1_000_000_000;
        let mut s = state(1, start);
        s.sample_time_verified = false;
        let (slots, confirmed) = exit
            .prepare(&c, &h, &s, start, start + 500_000_000)
            .unwrap();
        assert!(!confirmed);
        assert!(slots
            .iter()
            .all(|v| v.stiffness == 0. && v.damping <= 0.8 + 1e-6));
        exit.published(start + 1);
        for n in 1..=5 {
            s.sequence = n + 1;
            s.observed_at_ns = start + n * 20_000_000;
            assert!(
                !exit
                    .prepare(&c, &h, &s, s.observed_at_ns, start + 500_000_000)
                    .unwrap()
                    .1
            );
        }
        s.sequence = 7;
        s.observed_at_ns = start + 120_000_000;
        assert!(
            exit.prepare(&c, &h, &s, s.observed_at_ns, start + 500_000_000)
                .unwrap()
                .1
        );
    }
    #[test]
    fn trial_exit_rejects_expanded_caps_and_measured_claims() {
        let h = trial_hardware();
        let mut c = trial_exit();
        c.confirmed_for_this_hardware = true;
        assert!(c.validate(&h, 500_000_000).is_err());
        let mut c = trial_exit();
        c.damping[0] = 0.801;
        assert!(c.validate(&h, 500_000_000).is_err());
        let mut c = trial_exit();
        c.minimum_distinct_measurements = 4;
        assert!(c.validate(&h, 500_000_000).is_err());
        let mut c = trial_exit();
        c.stable_measurement_ns = 99_000_000;
        assert!(c.validate(&h, 500_000_000).is_err());
        let mut c = trial_exit();
        c.stopped_velocity_rad_s[2] = 0.101;
        assert!(c.validate(&h, 500_000_000).is_err());
        assert!(trial_exit().validate(&h, 500_000_001).is_err());
        let mut e = OperationalEvidence {
            evidence_id: "trial-fixture".into(),
            valid_until_unix_ns: 100,
            vendor_mc_released: true,
            competing_writers_excluded: true,
            hardware_watchdog_confirmed: false,
        };
        assert!(e.validate(99).is_err());
        assert!(e.validate_for_profile(&h, 99).is_ok());
        e.hardware_watchdog_confirmed = true;
        assert!(e.validate_for_profile(&h, 99).is_err());
    }
    fn hardware() -> Q1HardwareProfile {
        Q1HardwareProfile {
            supervised_standing_trial: None,
            hardware_profile: "fixture".into(),
            validation_id: "fixture-only".into(),
            stop_profile: "fixture-damping".into(),
            direction: [1.; 22],
            encoder_zero: [0.; 22],
            lower_motor: [-2.; 22],
            upper_motor: [2.; 22],
            kp: [1.; 22],
            kd: [0.1; 22],
            max_effort: [10.; 22],
            max_velocity: [2.; 22],
            max_step_rad: 0.1,
            max_tracking_error_rad: 0.1,
            max_tilt_rad: 0.2,
            max_temperature: 80.,
            max_observation_age_ns: 100,
                        sdk_nonblocking_verified: true,
            hardware_watchdog_verified: true,
        }
    }
    fn config() -> DampingExitConfig {
        DampingExitConfig {
            stop_profile: "fixture-damping".into(),
            evidence_id: "fixture-only".into(),
            confirmed_for_this_hardware: true,
            damping: [0.2; 22],
            stopped_velocity_rad_s: [0.1; 22],
            stable_measurement_ns: 20,
            minimum_distinct_measurements: 3,
            effort_limit_behavior: ExitEffortLimitBehavior::Fault,
            permitted_guard_violations: vec![
                ExitGuard::TiltLimit,
                ExitGuard::TemperatureLimit,
                ExitGuard::VelocityLimits,
            ],
        }
    }
    fn state(sequence: u64, at: u64) -> Q1MotorState {
        Q1MotorState {
            sequence,
            observed_at_ns: at,
            sample_time_verified: true,
            motor_position: [0.2; 22],
            motor_velocity: [0.; 22],
            motor_effort: [0.; 22],
            temperature: [25.; 22],
            gyro_pelvis: [0.; 3],
            linear_acceleration_pelvis: [0., 0., 9.80665],
            pelvis_quaternion: [1., 0., 0., 0.],
            world_odometry: None,
        }
    }
    #[test]
    fn confirmation_requires_post_command_distinct_stable_measurements() {
        let mut exit = DampingExit::default();
        let c = config();
        let h = hardware();
        c.validate(&h, 100).unwrap();
        let (slots, stopped) = exit.prepare(&c, &h, &state(1, 10), 11, 100).unwrap();
        assert!(!stopped);
        assert!(slots.iter().all(|s| s.stiffness == 0.
            && s.damping == 0.2_f32 as f64
            && s.position == 0.2_f32 as f64));
        exit.published(12);
        assert!(!exit.prepare(&c, &h, &state(1, 10), 15, 100).unwrap().1);
        assert!(!exit.prepare(&c, &h, &state(2, 20), 21, 100).unwrap().1);
        // Polling the identical source frame never accumulates stable samples.
        assert!(!exit.prepare(&c, &h, &state(2, 20), 45, 100).unwrap().1);
        assert!(!exit.prepare(&c, &h, &state(3, 30), 46, 100).unwrap().1);
        assert!(exit.prepare(&c, &h, &state(4, 40), 47, 100).unwrap().1);
    }
    #[test]
    fn stale_feedback_deadline_and_excess_damping_fail_closed() {
        let mut e = DampingExit::default();
        assert!(e
            .prepare(&config(), &hardware(), &state(1, 10), 110, 200)
            .is_err());
        assert!(e
            .prepare(&config(), &hardware(), &state(1, 10), 100, 100)
            .is_err());
        let mut c = config();
        c.damping = [100.; 22];
        let mut s = state(1, 10);
        s.motor_velocity = [1.; 22];
        assert!(e.prepare(&c, &hardware(), &s, 11, 100).is_err());
    }
    #[test]
    fn movement_resets_measured_stability_and_a_new_deadline_resets_episode() {
        let mut e = DampingExit::default();
        let c = config();
        let h = hardware();
        e.prepare(&c, &h, &state(1, 10), 11, 100).unwrap();
        e.published(12);
        e.prepare(&c, &h, &state(2, 20), 21, 100).unwrap();
        let mut moving = state(3, 30);
        moving.motor_velocity = [0.2; 22];
        assert!(!e.prepare(&c, &h, &moving, 31, 100).unwrap().1);
        assert!(!e.prepare(&c, &h, &state(4, 40), 41, 100).unwrap().1);
        assert!(!e.prepare(&c, &h, &state(5, 60), 61, 200).unwrap().1);
    }
    #[test]
    fn configured_exit_runs_under_approved_guard_violations_but_requires_valid_sensors() {
        let c = config();
        let h = hardware();
        let mut s = state(1, 10);
        s.temperature = [100.; 22];
        s.motor_velocity = [3.; 22];
        s.pelvis_quaternion = [0.9238795, 0.3826834, 0., 0.];
        assert!(h.validate_state(&s, 11).is_err());
        let (slots, confirmed) = DampingExit::default().prepare(&c, &h, &s, 11, 100).unwrap();
        assert!(!confirmed);
        assert!(slots
            .iter()
            .all(|slot| slot.stiffness == 0. && slot.damping == 0.2_f32 as f64));
        let mut unapproved = c.clone();
        unapproved.permitted_guard_violations.clear();
        assert!(DampingExit::default()
            .prepare(&unapproved, &h, &s, 11, 100)
            .is_err());
        s.sample_time_verified = false;
        assert!(DampingExit::default().prepare(&c, &h, &s, 11, 100).is_err());
        s.sample_time_verified = true;
        s.motor_velocity[0] = f32::NAN;
        assert!(DampingExit::default().prepare(&c, &h, &s, 11, 100).is_err());
        s.motor_velocity[0] = 3.;
        assert!(DampingExit::default()
            .prepare(&c, &h, &s, 110, 200)
            .is_err());
    }
    #[test]
    fn explicitly_approved_effort_limited_damping_reduces_kd_under_overspeed() {
        let mut c = config();
        c.effort_limit_behavior = ExitEffortLimitBehavior::ReduceDamping;
        let mut h = hardware();
        h.max_effort = [0.1; 22];
        let mut s = state(1, 10);
        s.motor_velocity = [3.; 22];
        let (slots, confirmed) = DampingExit::default().prepare(&c, &h, &s, 11, 100).unwrap();
        assert!(!confirmed);
        for slot in slots {
            assert_eq!(slot.stiffness, 0.);
            assert!(slot.damping > 0.);
            assert!(slot.damping < c.damping[slot.native_index] as f64);
            assert!(slot.damping * 3. <= h.max_effort[slot.native_index] as f64);
        }
        c.effort_limit_behavior = ExitEffortLimitBehavior::Fault;
        assert!(DampingExit::default().prepare(&c, &h, &s, 11, 100).is_err());
    }
    #[test]
    fn explicit_stop_preserves_source_and_confirmation_deadline_without_sdk_budget() {
        let h = hardware();
        let s = state(1, 10);
        assert_eq!(finite_exit_deadlines(&h, &s, 200, 99).unwrap(), (110, 110));
        assert!(finite_exit_deadlines(&h, &s, 200, 110).is_err());
        assert_eq!(finite_exit_deadlines(&h, &s, 105, 94).unwrap(), (105, 105));
        assert!(finite_exit_deadlines(&h, &s, 105, 105).is_err());
    }
    #[test]
    fn motion_breaks_stability_even_when_aggregate_imu_timestamp_has_not_advanced() {
        let c = config();
        let h = hardware();
        let mut e = DampingExit::default();
        e.prepare(&c, &h, &state(1, 10), 11, 100).unwrap();
        e.published(12);
        e.prepare(&c, &h, &state(2, 20), 21, 100).unwrap();
        let mut moving = state(3, 20);
        moving.motor_velocity = [0.2; 22];
        e.prepare(&c, &h, &moving, 25, 100).unwrap();
        assert!(!e.prepare(&c, &h, &state(4, 30), 31, 100).unwrap().1);
        assert!(!e.prepare(&c, &h, &state(5, 40), 41, 100).unwrap().1);
        assert!(e.prepare(&c, &h, &state(6, 50), 51, 100).unwrap().1);
    }
    #[test]
    fn shared_preflight_validates_files_without_creating_audit_or_starting_runtime() {
        use crate::q1_sdk_source::{ClockEvidence, ImuInstallation};
        use sha2::{Digest, Sha256};
        use std::os::unix::fs::PermissionsExt;
        let dir =
            std::env::temp_dir().join(format!("q1-sdk-preflight-{:032x}", rand::random::<u128>()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("entry.json");
        let approval_path = dir.join("approval.json");
        let key_path = dir.join("key");
        let audit_path = dir.join("must_not_be_created.jsonl");
        let wall = unix_now_ns().unwrap();
        let clock = ClockEvidence {
            source_clock: "fixture-only".into(),
            evidence_id: "fixture-only".into(),
            source_to_unix_offset_ns: 0,
            uncertainty_ns: 1,
            valid_from_unix_ns: wall - 1_000_000_000,
            valid_until_unix_ns: wall + 10_000_000_000,
        };
        let source = SourceConfig {
            sdk_compatibility: None,
            joint_topic: "/fixture/joints".into(),
            imu_topic: "/fixture/imu".into(),
            odometry_topic: None,
            odometry_status_topic: None,
            max_sample_age_ns: 100,
            max_pair_skew_ns: 10,
            max_clock_uncertainty_ns: 5,
            joint_clock: Some(clock.clone()),
            imu_clock: Some(clock),
            imu_installation: Some(ImuInstallation {
                evidence_id: "fixture-only".into(),
                frame_id: "fixture_imu".into(),
                pelvis_from_imu: [1., 0., 0., 0.],
                project_world_from_imu_world: [1., 0., 0., 0.],
                header_stamp_is_measurement_time: true,
            }),
        };
        let approval = serde_json::json!({"allowed_task_ids":["fixture-task"],"scope":"physical-q1-execution-v3","robot_id":"q1","model_package":"fixture-package","mode":"motion","evidence_expires_unix_s":wall/1_000_000_000+60,"runtime_validity_ns":1_000_000_000u64,"max_target_age_ns":1_000_000,"max_source_age_ns":1_000_000,"max_operator_lease_ns":1_000_000,"protective_exit_ns":100_000_000,"native_lower":([-1.;22]),"native_upper":([1.;22]),"max_command_delta":([0.;22]),"hardware":hardware()});
        let approval_bytes = serde_json::to_vec(&approval).unwrap();
        std::fs::write(&approval_path, &approval_bytes).unwrap();
        std::fs::set_permissions(&approval_path, std::fs::Permissions::from_mode(0o600)).unwrap();
        std::fs::write(&key_path, [7u8; 32]).unwrap();
        std::fs::set_permissions(&key_path, std::fs::Permissions::from_mode(0o600)).unwrap();
        let entry = SdkEntryConfig {
            source,
            write: Some(SdkWriteConfig {
                bind: "127.0.0.1:9733".into(),
                allow_non_loopback: false,
                key_file: key_path,
                principal: "fixture-policy".into(),
                command_topic: "/fixture/command".into(),
                approval_file: approval_path,
                approval_sha256: format!("{:x}", Sha256::digest(&approval_bytes)),
                robot_id: "q1".into(),
                hardware_profile: "fixture".into(),
                model_package: "fixture-package".into(),
                startup_task_id: "fixture-task".into(),
                mode: Mode::Motion,
                trusted_source: None,
                human_h1_approval: None,
                audit_file: audit_path.clone(),
                audit_max_bytes: 1_048_576,
                discovery_settle_ns: 100_000_000,
                operational_evidence: OperationalEvidence {
                    evidence_id: "fixture-only".into(),
                    valid_until_unix_ns: wall + 10_000_000_000,
                    vendor_mc_released: true,
                    competing_writers_excluded: true,
                    hardware_watchdog_confirmed: true,
                },
                damping_exit: config(),
            }),
        };
        let bytes = serde_json::to_vec(&entry).unwrap();
        std::fs::write(&path, &bytes).unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        assert!(preflight_sdk_entry(&path, None, false)
            .unwrap()
            .physical
            .is_none());
        assert!(preflight_sdk_entry(&path, None, true).is_err());
        if unsafe { libc::geteuid() } == 0 {
            let prepared =
                preflight_sdk_entry(&path, Some(&format!("{:x}", Sha256::digest(&bytes))), true)
                    .unwrap();
            assert!(prepared.physical.is_some());
            // A publication-time exception is explicitly bound to this approved
            // hardware profile, while measurement certification remains false.
            let mut compatibility = serde_json::to_value(&entry).unwrap();
            compatibility["source"]["sdk_compatibility"] = serde_json::json!({
                "profile_id":"fixture", "evidence_id":"fixture-supported-stand-only",
                "joint_time_basis":"sdk_publication", "imu_time_basis":"sdk_publication",
                "allow_unknown_imu_covariance":true
            });
            compatibility["source"]["imu_installation"]["header_stamp_is_measurement_time"] =
                false.into();
            let bytes = serde_json::to_vec(&compatibility).unwrap();
            std::fs::write(&path, &bytes).unwrap();
            assert!(preflight_sdk_entry(
                &path,
                Some(&format!("{:x}", Sha256::digest(&bytes))),
                true
            )
            .is_ok());
            compatibility["source"]["sdk_compatibility"]["profile_id"] = "other-profile".into();
            let bytes = serde_json::to_vec(&compatibility).unwrap();
            std::fs::write(&path, &bytes).unwrap();
            assert!(preflight_sdk_entry(
                &path,
                Some(&format!("{:x}", Sha256::digest(&bytes))),
                true
            )
            .is_err());
        }
        assert!(!audit_path.exists());
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn ownership_evidence_has_no_true_defaults_and_expires() {
        let mut e = OperationalEvidence {
            evidence_id: "fixture-only".into(),
            valid_until_unix_ns: 100,
            vendor_mc_released: true,
            competing_writers_excluded: true,
            hardware_watchdog_confirmed: true,
        };
        e.validate(99).unwrap();
        assert!(e.validate(100).is_err());
        e.vendor_mc_released = false;
        assert!(e.validate(99).is_err());
    }
}

#[cfg(test)]
mod evidence_file_tests {
    use super::*;
    use sha2::{Digest, Sha256};
    use std::os::unix::fs::{symlink, PermissionsExt};
    #[test]
    fn digest_permissions_and_symlink_are_checked_on_every_read() {
        let dir =
            std::env::temp_dir().join(format!("q1-sdk-evidence-{:032x}", rand::random::<u128>()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("evidence.json");
        let link = dir.join("link.json");
        let bytes = b"fixture-only-sdk-evidence";
        std::fs::write(&path, bytes).unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        let digest = format!("{:x}", Sha256::digest(bytes));
        if unsafe { libc::geteuid() } == 0 {
            assert_eq!(read_local_evidence(&path, &digest).unwrap(), bytes);
        }
        assert!(read_local_evidence(&path, &"0".repeat(64)).is_err());
        symlink(&path, &link).unwrap();
        assert!(read_local_evidence(&link, &digest).is_err());
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o622)).unwrap();
        assert!(read_local_evidence(&path, &digest).is_err());
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).unwrap();
        std::fs::write(&path, b"changed after startup").unwrap();
        assert!(read_local_evidence(&path, &digest).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }
}

#[cfg(test)]
mod readonly_digest_test {
    use super::*;
    #[test]
    fn supplied_readonly_digest_is_not_silently_ignored() {
        let p =
            std::env::temp_dir().join(format!("sdk-readonly-pin-{}.json", rand::random::<u64>()));
        std::fs::write(
            &p,
            include_bytes!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../config/runtime/q1-sdk.readonly.example.json"
            )),
        )
        .unwrap();
        assert!(preflight_sdk_entry(&p, None, false).is_ok());
        assert!(preflight_sdk_entry(&p, Some(&"0".repeat(64)), false).is_err());
        std::fs::remove_file(p).unwrap();
    }
}

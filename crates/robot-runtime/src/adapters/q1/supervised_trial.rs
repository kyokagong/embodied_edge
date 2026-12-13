//! Explicit, locally approved supported neutral trial. Unknown hardware facts stay unknown.
use super::execution_v3::{Q1HardwareProfile, Q1MotorState};
use edge_core::execution::Target;
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
pub const SCOPE: &str = "physical-q1-supervised-standing-trial-v1";
pub const MODEL: &str = "q1-blinkmorph-6000-16b375b0e98f3f80";
pub const TASK: &str = "standing_neutral";
pub const HOISTED_SCOPE: &str = "physical-q1-hoisted-sdk-v1";
const MAX_OPERATIONAL_TEMPERATURE_RAW: f32 = 80.;
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SupervisedStandingTrial {
    #[serde(default)]
    pub hoisted_sdk: bool,
    /// Normal service provisioning is not an on-site support assertion.
    #[serde(default)]
    pub operational_service: bool,
    pub evidence_id: String,
    pub historical_profile_file: PathBuf,
    pub historical_profile_sha256: String,
    pub onsite_support_and_estop_confirmed: bool,
    pub timestamp_basis: String,
    pub imu_basis: String,
    pub neutral_position: [f32; 22],
    pub max_episode_ns: u64,
    pub max_target_velocity_rad_s: f32,
    pub max_entry_error_rad: f32,
    pub max_gyro_rad_s: f32,
    pub initial_gain_scale: f32,
    pub gain_ramp_ns: u64,
}
impl SupervisedStandingTrial {
    pub fn validate_profile(&self, h: &Q1HardwareProfile) -> Result<(), String> {
        if self.operational_service && h.hardware_profile != "q1-operational-sdk-historical-v1" {
            return Err("operational_service_profile_mismatch".into());
        }
        if self.operational_service && h.max_temperature > MAX_OPERATIONAL_TEMPERATURE_RAW {
            return Err("q1_operational_temperature_limit_exceeds_80_raw".into());
        }
        if self.hoisted_sdk {
            if (!self.onsite_support_and_estop_confirmed && !self.operational_service)
                || self.evidence_id.is_empty()
                || !self.historical_profile_file.is_absolute()
                || self.historical_profile_sha256.len() != 64
                || self.timestamp_basis != "sdk_publication"
                || self.imu_basis != "legacy_assumed_identity"
                || h.hardware_watchdog_verified
                || h.sdk_nonblocking_verified
                || h.direction != [1.; 22]
                || h.encoder_zero != [0.; 22]
                || self.max_episode_ns != 0
            {
                return Err("invalid_explicit_hoisted_sdk_contract".into());
            }
            return Ok(());
        }
        if self.operational_service { return Err("operational_service_requires_inherited_limits".into()); }
        let bounded = |v: f32, cap: f32| v.is_finite() && v > 0. && v <= cap;
        if self.evidence_id.is_empty()
            || self.evidence_id.len() > 256
            || !self.historical_profile_file.is_absolute()
            || self.historical_profile_sha256.len() != 64
            || !self
                .historical_profile_sha256
                .bytes()
                .all(|b| b.is_ascii_hexdigit())
            || !self.onsite_support_and_estop_confirmed
            || self.timestamp_basis != "sdk_publication"
            || self.imu_basis != "legacy_assumed_identity"
            || self.max_episode_ns == 0
            || self.max_episode_ns > 10_000_000_000
            || !bounded(self.max_target_velocity_rad_s, 0.08)
            || !bounded(self.max_entry_error_rad, 0.2)
            || !bounded(self.max_gyro_rad_s, 0.15)
            || !bounded(self.initial_gain_scale, 0.05)
            || !(1_000_000_000..=3_000_000_000).contains(&self.gain_ramp_ns)
            || h.sdk_nonblocking_verified
            || h.hardware_watchdog_verified
            || h.max_step_rad > 0.01
            || h.max_tracking_error_rad > 0.2
            || h.max_tilt_rad > 0.2
            || h.max_temperature > 60.
            || h.max_observation_age_ns > 80_000_000
            || (0..22).any(|i| {
                h.direction[i] != 1.
                    || h.encoder_zero[i] != 0.
                    || h.max_effort[i] > 12.
                    || h.max_velocity[i] > 0.25
                    || !self.neutral_position[i].is_finite()
                    || self.neutral_position[i] < h.lower_motor[i]
                    || self.neutral_position[i] > h.upper_motor[i]
            })
        {
            return Err("invalid_or_expanded_supervised_trial_envelope".into());
        }
        Ok(())
    }
    pub fn validate_entry(&self, s: &Q1MotorState) -> Result<(), String> {
        if self.hoisted_sdk {
            return Ok(());
        }
        if s.gyro_pelvis.iter().any(|v| !v.is_finite())
            || s.gyro_pelvis.iter().map(|v| v * v).sum::<f32>().sqrt() > self.max_gyro_rad_s
        {
            return Err("supervised_trial_gyro_exceeds_entry_limit".into());
        }
        if let Some(i) = (0..22).find(|i| {
            !s.motor_position[*i].is_finite()
                || (s.motor_position[*i] - self.neutral_position[*i]).abs()
                    > self.max_entry_error_rad
        }) {
            return Err(format!(
                "supervised_trial_neutral_entry_joint_{i}:error={:.6},limit={:.6}",
                (s.motor_position[i] - self.neutral_position[i]).abs(),
                self.max_entry_error_rad
            ));
        }
        Ok(())
    }
    pub fn historical(
        &self,
        h: &Q1HardwareProfile,
    ) -> Result<edge_core::compat::q1::hardware::Hardware, String> {
        let bytes = super::sdk_entry::read_local_evidence(
            &self.historical_profile_file,
            &self.historical_profile_sha256,
        )?;
        let legacy: edge_core::compat::q1::hardware::Hardware =
            serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
        legacy.validate()?;
        if !legacy.stand_trial_blockers().is_empty() {
            return Err("supervised_trial_historical_profile_not_supported".into());
        }
        let old = legacy
            .stand_trial
            .as_ref()
            .ok_or("supervised_trial_missing_historical_stand_profile")?;
        if self.hoisted_sdk
            && (h.max_step_rad > legacy.max_step_rad
                || (!self.operational_service
                    && h.max_tracking_error_rad > legacy.max_tracking_error_rad)
                || (self.operational_service
                    && h.max_tracking_error_rad > legacy.max_tracking_error_rad.max(1.0))
                || (!self.operational_service && h.max_temperature > legacy.max_temperature)
                || if self.operational_service {
                    h.max_observation_age_ns > 200_000_000
                } else {
                    h.max_observation_age_ns > (legacy.state_timeout_s * 1e9) as u64
                })
        {
            return Err("hoisted_sdk_profile_exceeds_historical_configuration".into());
        }
        if legacy.imu_to_pelvis != [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
            || legacy.imu_frame != "q1_imu_state"
            || legacy.joint_topic != "/aima/hal/joint/state"
            || legacy.imu_topic != "/aima/hal/imu/state"
            || legacy.command_topic != "/aima/hal/joint/command"
            || (0..22).any(|i| {
                legacy.signs[i] != 1.
                    || legacy.zeros[i] != 0.
                    || legacy.encoder_bias[i] != 0.
                    || (self.neutral_position[i] - old.home[i]).abs() > 1e-6
                    || h.lower_motor[i] < legacy.lower[i]
                    || h.upper_motor[i] > legacy.upper[i]
                    || h.kp[i] > legacy.kp[i]
                    || h.kd[i] > legacy.kd[i]
                    || h.max_effort[i] > old.effort_limit[i]
                    || h.max_velocity[i] > old.measured_velocity_limit[i]
            })
        {
            return Err("supervised_trial_historical_identity_or_bounds_mismatch".into());
        }
        Ok(legacy)
    }
}

/// One owner window. Repeated SDK frames do not refresh the distinct-target
/// speed baseline, and neither tasks nor heartbeats can reset the first handoff.
#[derive(Default)]
pub struct TrialWindow {
    first_handoff: Option<u64>,
    entry: Option<[f32; 22]>,
    last_distinct: Option<(u64, u64, u64, [f32; 22])>,
    retired: bool,
}
impl TrialWindow {
    pub fn deadline(&self, t: &SupervisedStandingTrial) -> Option<u64> {
        if t.hoisted_sdk {
            return None;
        }
        self.first_handoff
            .and_then(|n| n.checked_add(t.max_episode_ns))
    }
    pub fn started(&self) -> bool {
        self.first_handoff.is_some()
    }
    pub fn available(&self, t: &SupervisedStandingTrial, now: u64) -> Result<(), String> {
        if t.hoisted_sdk {
            return Ok(());
        }
        if self.retired {
            return Err("supervised_trial_owner_window_closed".into());
        }
        if self.deadline(t).is_some_and(|d| now >= d) {
            return Err("supervised_trial_ten_second_window_expired".into());
        }
        Ok(())
    }
    pub fn prepare(
        &self,
        t: &SupervisedStandingTrial,
        target: &Target,
        s: &Q1MotorState,
        now: u64,
    ) -> Result<f32, String> {
        self.available(t, now)?;
        if t.hoisted_sdk {
            return Ok(1.);
        }
        t.validate_entry(s)?;
        if target.binding.task_id != TASK
            || target.binding.model_package != MODEL
            || target.binding.mode != edge_core::execution::Mode::Motion
            || target.binding.source.is_some()
        {
            return Err("supervised_trial_only_approved_neutral_task".into());
        }
        if let Some((epoch, seq, at, old)) = &self.last_distinct {
            if target.binding.control_epoch == *epoch && target.sequence == *seq {
                if target.native_target != *old {
                    return Err("supervised_trial_repeated_target_changed".into());
                }
            } else {
                if target.binding.control_epoch != *epoch || target.sequence <= *seq {
                    return Err("supervised_trial_owner_epoch_or_sequence_changed".into());
                }
                let dt =
                    now.checked_sub(*at)
                        .filter(|n| *n > 0)
                        .ok_or("supervised_trial_target_clock_invalid")? as f64
                        / 1e9;
                if (0..22).any(|i| {
                    (target.native_target[i] as f64 - old[i] as f64).abs()
                        > t.max_target_velocity_rad_s as f64 * dt + 1e-8
                }) {
                    return Err("supervised_trial_target_velocity_exceeded".into());
                }
            }
        } else if (0..22).any(|i| (target.native_target[i] - s.motor_position[i]).abs() > 1e-6) {
            return Err("supervised_trial_first_target_must_match_measurement".into());
        }
        let entry = self.entry.as_ref().unwrap_or(&s.motor_position);
        if (0..22).any(|i| {
            target.native_target[i] < entry[i].min(t.neutral_position[i]) - 1e-6
                || target.native_target[i] > entry[i].max(t.neutral_position[i]) + 1e-6
        }) {
            return Err("supervised_trial_target_outside_entry_to_neutral_path".into());
        }
        let elapsed = self
            .first_handoff
            .and_then(|at| now.checked_sub(at))
            .unwrap_or(0);
        let fraction = (elapsed as f64 / t.gain_ramp_ns as f64).clamp(0., 1.) as f32;
        Ok(t.initial_gain_scale + (1. - t.initial_gain_scale) * fraction)
    }
    pub fn handoff(&mut self, target: &Target, s: &Q1MotorState, now: u64) {
        self.first_handoff.get_or_insert(now);
        self.entry.get_or_insert(s.motor_position);
        if self
            .last_distinct
            .as_ref()
            .is_none_or(|(epoch, seq, _, _)| {
                *epoch != target.binding.control_epoch || *seq != target.sequence
            })
        {
            self.last_distinct = Some((
                target.binding.control_epoch,
                target.sequence,
                now,
                target.native_target,
            ));
        }
    }
    pub fn retire(&mut self) {
        if self.started() {
            self.retired = true;
        }
    }
}

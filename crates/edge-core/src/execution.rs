//! Versioned execution contract. All wire deadlines are already mapped into the
//! named runtime session's monotonic nanosecond clock. This module grants no SDK access.
use serde::{Deserialize, Serialize};

pub const VERSION: u32 = 3;
pub const HUMAN_H1_HOLD_TASK: &str = "human_h1_hold";
pub const NATIVE_JOINTS: usize = 22;
pub const CANONICAL_JOINTS: usize = 29;

/// A stopped local command episode is not automatically a device acknowledgement.
#[derive(Clone,Copy,Debug,Serialize,Deserialize,PartialEq,Eq)]
#[serde(rename_all="snake_case")]
pub enum StopConfirmationBasis {
    VerifiedMeasurement,
    SdkPublicationCompatibility,
    /// This owner never attempted a command handoff; no device-stop claim.
    NoPublication,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Motion,
    HumanH1,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind {
    Native,
    Replay,
    Synthetic,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct SourceBinding {
    #[serde(default = "default_input_profile")]
    pub input_profile: String,
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    pub calibration_id: String,
    pub calibration_hash: String,
    pub calibration_epoch: u64,
    pub kind: SourceKind,
}
impl SourceBinding {
    /// A PC callback stream may restart without changing its enrolled device or
    /// field calibration. Other profiles still require the exact stream identity.
    pub fn accepts_reconnection(&self, next: &Self) -> bool {
        self.kind == SourceKind::Native
            && next.kind == SourceKind::Native
            && self.input_profile == crate::mocap_v2::PROFILE_PC_RECEIVE_TIME
            && next.input_profile == self.input_profile
            && next.source_id == self.source_id
            && next.device_id == self.device_id
            && next.calibration_id == self.calibration_id
            && next.calibration_hash == self.calibration_hash
            && next.calibration_epoch == self.calibration_epoch
            && id(&next.stream_id)
    }

    pub fn uses_packet_expiry(&self) -> bool {
        self.input_profile != crate::mocap_v2::PROFILE_PC_RECEIVE_TIME
    }
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Binding {
    pub robot_id: String,
    pub hardware_profile: String,
    pub model_package: String,
    pub runtime_session: String,
    pub control_epoch: u64,
    pub task_id: String,
    pub task_generation: u64,
    pub model_generation: u64,
    pub mode: Mode,
    pub source: Option<SourceBinding>,
}
fn default_input_profile() -> String {
    crate::mocap_v2::PROFILE.into()
}
fn id(s: &str) -> bool {
    !s.is_empty() && s.len() <= 256 && !s.chars().any(char::is_control)
}
impl Binding {
    pub fn validate(&self) -> Result<(), String> {
        if ![
            &self.robot_id,
            &self.hardware_profile,
            &self.model_package,
            &self.runtime_session,
            &self.task_id,
        ]
        .iter()
        .all(|s| id(s))
            || self.control_epoch == 0
            || self.task_generation == 0
            || self.model_generation == 0
        {
            return Err("invalid_execution_identity".into());
        }
        match (self.mode, &self.source) {
            (Mode::Motion, None) => Ok(()),
            (Mode::HumanH1, Some(s))
                if s.kind == SourceKind::Native
                    && crate::mocap_v2::supported_profile(&s.input_profile)
                    && s.calibration_epoch > 0
                    && [
                        &s.source_id,
                        &s.device_id,
                        &s.stream_id,
                        &s.calibration_id,
                        &s.calibration_hash,
                    ]
                    .iter()
                    .all(|s| id(s)) =>
            {
                Ok(())
            }
            _ => Err("invalid_mode_or_untrusted_source".into()),
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Deadlines {
    pub generated_at_ns: u64,
    pub target_expires_ns: u64,
    pub observation_expires_ns: u64,
    pub operator_expires_ns: u64,
    pub source_expires_ns: Option<u64>,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Target {
    pub version: u32,
    pub binding: Binding,
    pub sequence: u64,
    pub observation_sequence: u64,
    pub source_sequence: Option<u64>,
    pub deadlines: Deadlines,
    /// Model-native named joint order; hardware calibration and HAL packing occur later.
    pub native_target: [f32; NATIVE_JOINTS],
    /// Raw, unscaled canonical policy output retained for audit, never inferred from motor angles.
    pub policy_action: [f32; CANONICAL_JOINTS],
    /// Diagnostic only. It never bypasses a lease or input freshness check.
    pub moving: bool,
}
impl Target {
    pub fn validate(&self) -> Result<(), String> {
        self.binding.validate()?;
        if self.version != VERSION {
            return Err("execution_version_mismatch".into());
        }
        if self.sequence == 0
            || self.observation_sequence == 0
            || !self
                .native_target
                .iter()
                .chain(self.policy_action.iter())
                .all(|v| v.is_finite())
        {
            return Err("invalid_execution_target".into());
        }
        let d = &self.deadlines;
        if [
            d.target_expires_ns,
            d.observation_expires_ns,
            d.operator_expires_ns,
        ]
        .iter()
        .any(|v| *v <= d.generated_at_ns)
            || d.source_expires_ns.is_some_and(|v| v <= d.generated_at_ns)
        {
            return Err("invalid_execution_deadlines".into());
        }
        match self.binding.mode {
            Mode::Motion if self.source_sequence.is_none() && d.source_expires_ns.is_none() => {
                Ok(())
            }
            Mode::HumanH1
                if self.source_sequence.is_some_and(|v| v > 0)
                    && self.binding.source.as_ref().is_some_and(|source| {
                        d.source_expires_ns.is_some() == source.uses_packet_expiry()
                    }) =>
            {
                Ok(())
            }
            _ => Err("missing_or_unexpected_source_deadline".into()),
        }
    }
}

/// Trusted runtime-local qualification, not a wire-supplied enable flag. The caller
/// must load this from independently approved hardware/model validation evidence.
/// No default is provided: nominal training gains cannot create a qualification.
#[derive(Clone, Debug)]
pub struct Qualification {
    pub robot_id: String,
    pub hardware_profile: String,
    pub model_package: String,
    pub mode: Mode,
    pub validation_id: String,
    pub stop_profile: String,
    pub valid_until_ns: u64,
    pub max_target_age_ns: u64,
    pub max_observation_age_ns: u64,
    pub max_source_age_ns: u64,
    pub max_operator_lease_ns: u64,
    pub protective_exit_ns: u64,
    pub lower: [f32; NATIVE_JOINTS],
    pub upper: [f32; NATIVE_JOINTS],
    /// Validated tolerance between policy request and SDK publication. Zero is strict.
    pub max_command_delta: [f32; NATIVE_JOINTS],
}
impl Qualification {
    pub fn validate_for(&self, b: &Binding, now: u64) -> Result<(), String> {
        if self.robot_id != b.robot_id
            || self.hardware_profile != b.hardware_profile
            || self.model_package != b.model_package
            || self.mode != b.mode
            || !id(&self.validation_id)
            || !id(&self.stop_profile)
            || self.valid_until_ns <= now
            || [
                self.max_target_age_ns,
                self.max_observation_age_ns,
                self.max_source_age_ns,
                self.max_operator_lease_ns,
                self.protective_exit_ns,
            ]
            .contains(&0)
            || now.checked_add(self.protective_exit_ns).is_none()
        {
            return Err("qualification_missing_or_mismatched".into());
        }
        for i in 0..NATIVE_JOINTS {
            if !self.lower[i].is_finite()
                || !self.upper[i].is_finite()
                || self.lower[i] >= self.upper[i]
                || !self.max_command_delta[i].is_finite()
                || self.max_command_delta[i] < 0.
                || self.max_command_delta[i] > self.upper[i] - self.lower[i]
            {
                return Err("invalid_qualified_limits".into());
            }
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ReceiptStage {
    Accepted,
    SdkPublished,
    DeviceReported,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Receipt {
    pub version: u32,
    pub binding: Binding,
    pub sequence: u64,
    pub stage: ReceiptStage,
    pub at_ns: u64,
    pub commanded_native: Option<[f32; NATIVE_JOINTS]>,
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn source_profile_is_explicitly_bound_and_old_json_defaults_to_original() {
        let old = serde_json::json!({"source_id":"pico","device_id":"device","stream_id":"stream","calibration_id":"cal","calibration_hash":"hash","calibration_epoch":1,"kind":"native"});
        let original: SourceBinding = serde_json::from_value(old.clone()).unwrap();
        assert_eq!(original.input_profile, crate::mocap_v2::PROFILE);
        let mut four_json = old;
        four_json["input_profile"] = crate::mocap_v2::PROFILE_FOUR_POINT.into();
        let four: SourceBinding = serde_json::from_value(four_json).unwrap();
        assert_ne!(original, four);
        let mut b = Binding {
            robot_id: "q1".into(),
            hardware_profile: "h".into(),
            model_package: "m".into(),
            runtime_session: "r".into(),
            control_epoch: 1,
            task_id: "human_h1".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::HumanH1,
            source: Some(four),
        };
        assert!(b.validate().is_ok());
        b.source.as_mut().unwrap().input_profile = "unknown".into();
        assert!(b.validate().is_err());
    }
    #[test]
    fn v3_target_rejects_unknown_version_and_nonfinite_even_when_stationary() {
        let mut target = Target {
                        version: VERSION,
            binding: Binding {
                robot_id: "q1".into(),
                hardware_profile: "hw".into(),
                model_package: "model".into(),
                runtime_session: "boot".into(),
                control_epoch: 1,
                task_id: "task".into(),
                task_generation: 1,
                model_generation: 1,
                mode: Mode::Motion,
                source: None,
            },
            sequence: 1,
            observation_sequence: 1,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: 100,
                target_expires_ns: 120,
                observation_expires_ns: 120,
                operator_expires_ns: 120,
                source_expires_ns: None,
            },
            native_target: [0.; 22],
            policy_action: [0.; 29],
            moving: false,
        };
        assert!(target.validate().is_ok());
        target.version = 2;
        assert!(target.validate().is_err());
        target.version = VERSION;
        target.policy_action[28] = f32::NAN;
        assert!(target.validate().is_err());
    }
}

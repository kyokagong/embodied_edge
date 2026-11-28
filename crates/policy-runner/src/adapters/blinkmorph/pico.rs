//! Receiver-verified PICO -> human features -> ONNX -> Q1 native targets, shadow only.
//! This type does not expose an execution Target and never owns a robot writer.
use super::{
    model::{Input, Mode, Model},
    package::Package,
};
use crate::blinkmorph_features::{human_h1, ObservationHistory, RobotProfile};
use edge_core::mocap_v2::{Frame, Verifier, FIVE_SLOTS};
#[derive(Clone)]
pub struct RobotObservation {
    pub sequence: u64,
    pub sampled_at_receiver_ns: u64,
    pub q: Vec<f32>,
    pub qd: Vec<f32>,
    pub gyro: [f32; 3],
    pub pelvis_quaternion: [f32; 4],
}
pub struct ShadowOutput {
    pub policy_action: [f32; 29],
    pub native_target: Vec<f32>,
    pub packet_sequence: u64,
    pub observation_sequence: u64,
    pub calibration_epoch: u64,
    pub input_authorized: bool,
}
pub struct ShadowRunner {
    verifier: Verifier,
    profile: RobotProfile,
    model: Model,
    history: ObservationHistory,
    previous: [f32; 29],
    max_observation_age_ns: u64,
    failed: bool,
}
impl ShadowRunner {
    pub fn load(
        p: &Package,
        verifier: Verifier,
        max_observation_age_ns: u64,
    ) -> Result<Self, String> {
        if p.robot != "q1" || max_observation_age_ns == 0 {
            return Err("Q1 shadow requires positive observation deadline".into());
        }
        Ok(Self {
            verifier,
            profile: RobotProfile::from_json(&p.metadata)?,
            model: Model::load(p, 2)?,
            history: ObservationHistory::default(),
            previous: [0.; 29],
            max_observation_age_ns,
            failed: false,
        })
    }
    pub fn tick(
        &mut self,
        frame: &Frame,
        obs: &RobotObservation,
        now: u64,
    ) -> Result<ShadowOutput, String> {
        if self.failed {
            return Err(
                "Shadow episode invalidated; explicit new calibrated runner required".into(),
            );
        }
        let result = self.tick_inner(frame, obs, now);
        if result.is_err() {
            self.failed = true;
            self.history.reset();
            self.previous = [0.; 29];
        }
        result
    }
    fn tick_inner(
        &mut self,
        frame: &Frame,
        obs: &RobotObservation,
        now: u64,
    ) -> Result<ShadowOutput, String> {
        validate_observation_time(obs.sampled_at_receiver_ns, now, self.max_observation_age_ns)?;
        let points = self.verifier.verify(frame, now)?;
        let anchor = self
            .profile
            .anchor_quaternion(obs.pelvis_quaternion, &obs.q)?;
        let observation = self.profile.observation(
            &obs.q,
            &obs.qd,
            obs.gyro,
            obs.pelvis_quaternion,
            self.previous,
        )?;
        let history = self.history.push(obs.sequence, observation)?;
        let mut pos = [[0.; 3]; 24];
        let mut quat = [[1., 0., 0., 0.]; 24];
        if points.slots != FIVE_SLOTS {
            return Err("Wrong anatomical slot binding".into());
        }
        for (i, slot) in FIVE_SLOTS.iter().enumerate() {
            pos[*slot as usize] = points.positions_m[i].map(|v| v as f32);
            quat[*slot as usize] = points.quaternions_wxyz[i].map(|v| v as f32);
        }
        let goal = human_h1(&pos, &quat, anchor)?;
        let input = Input {
            history: history.to_vec(),
            motion: vec![0.; 670],
            human: goal.features.to_vec(),
            heading: goal.heading.to_vec(),
            points: goal.point_mask,
            frames: goal.frame_mask,
            heading_valid: goal.heading_mask,
        };
        let action = self.model.infer(&input, Mode::HumanH1)?;
        let native = self.profile.action_to_native(&action)?;
        self.previous = action;
        for (i, perm) in self.profile.perm.iter().enumerate() {
            if *perm < 0 {
                self.previous[i] = 0.;
            }
        }
        Ok(ShadowOutput {
            policy_action: action,
            native_target: native,
            packet_sequence: points.packet_sequence,
            observation_sequence: obs.sequence,
            calibration_epoch: points.calibration_epoch,
            input_authorized: points.native_deadman_authorized,
        })
    }
}
fn validate_observation_time(sampled: u64, now: u64, max_age: u64) -> Result<(), String> {
    if sampled > now || now - sampled >= max_age {
        return Err("Robot observation stale or future".into());
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn observation_deadline_is_exclusive() {
        assert!(validate_observation_time(100, 109, 10).is_ok());
        assert!(validate_observation_time(100, 110, 10).is_err());
        assert!(validate_observation_time(111, 110, 10).is_err());
    }
}

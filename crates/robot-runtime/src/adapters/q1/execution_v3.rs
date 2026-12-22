//! Qualified Q1 SDK hookup. There is deliberately no default physical profile or
//! CLI enable flag. Local evidence is digest pinned, private-to-root for writes,
//! robot/model/mode bound, finite lived, and never accepted over the v3 channel.
use crate::{
    execution_v3::{Publisher, RuntimeClock},
    sdk_ownership::SdkOwnership,
};
use edge_core::{execution::*, execution_wire::Observation};
use serde::{Deserialize, Serialize};
use std::{
    path::Path,
    time::{SystemTime, UNIX_EPOCH},
};
pub const HAL_ORDER: [usize; 22] = [
    14, 15, 16, 17, 18, 19, 20, 21, 13, 0, 1, 2, 3, 4, 5, 12, 6, 7, 8, 9, 10, 11,
];

#[cfg(test)]
mod supervised_profile_tests {
    use super::*;
    fn trial_json() -> serde_json::Value {
        serde_json::json!({
            "hardware_profile":"trial-fixture","validation_id":"explicit-supervised-only","stop_profile":"trial-damping",
            "direction":vec![1.;22],"encoder_zero":vec![0.;22],"lower_motor":vec![-2.;22],"upper_motor":vec![2.;22],
            "kp":vec![10.;22],"kd":vec![0.5;22],"max_effort":vec![8.;22],"max_velocity":vec![0.25;22],
            "max_step_rad":0.01,"max_tracking_error_rad":0.2,"max_tilt_rad":0.2,"max_temperature":60.,
            "max_observation_age_ns":80000000,
            "sdk_nonblocking_verified":false,"hardware_watchdog_verified":false,
            "supervised_standing_trial":{
                "evidence_id":"user-approved-supervised-fixture","historical_profile_file":"/tmp/trial-historical.json",
                "historical_profile_sha256":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
                "onsite_support_and_estop_confirmed":true,"timestamp_basis":"sdk_publication","imu_basis":"legacy_assumed_identity",
                "neutral_position":vec![0.;22],"max_episode_ns":10000000000u64,
                "max_target_velocity_rad_s":0.08,"max_entry_error_rad":0.2,"max_gyro_rad_s":0.15,
                "initial_gain_scale":0.05,"gain_ramp_ns":2000000000u64
            }
        })
    }
    fn state() -> Q1MotorState {
        Q1MotorState {
            sequence: 1,
            observed_at_ns: 1,
            sample_time_verified: false,
            motor_position: [0.; 22],
            motor_velocity: [0.; 22],
            motor_effort: [0.; 22],
            temperature: [20.; 22],
            gyro_pelvis: [0.; 3],
            linear_acceleration_pelvis: [0., 0., 9.80665],
            pelvis_quaternion: [1., 0., 0., 0.],
            world_odometry: None,
        }
    }
    #[test]
    fn explicit_supervised_profile_retains_unknown_measurement_and_watchdog_facts() {
        let decoded = serde_json::from_value::<Q1HardwareProfile>(trial_json());
        assert!(
            decoded.is_ok(),
            "explicit approved trial must deserialize: {:?}",
            decoded.as_ref().err()
        );
        let profile = decoded.unwrap();
        profile.validate().unwrap();
        assert!(!profile.hardware_watchdog_verified && !profile.sdk_nonblocking_verified);
        profile.validate_state(&state(), 2).unwrap();
        let mut strict = trial_json();
        strict
            .as_object_mut()
            .unwrap()
            .remove("supervised_standing_trial");
        let strict: Q1HardwareProfile = serde_json::from_value(strict).unwrap();
        assert!(strict.validate().is_err());
        assert!(strict.validate_state(&state(), 2).is_err());
    }
    #[test]
    fn supervised_profile_cannot_expand_any_approved_bound_or_claim_verified_facts() {
        for (key, value) in [
            ("max_step_rad", 0.0101),
            ("max_tracking_error_rad", 0.201),
            ("max_tilt_rad", 0.201),
            ("max_temperature", 61.),
        ] {
            let mut v = trial_json();
            v[key] = serde_json::json!(value);
            assert!(
                serde_json::from_value::<Q1HardwareProfile>(v)
                    .unwrap()
                    .validate()
                    .is_err(),
                "{key}"
            );
        }
        for key in ["hardware_watchdog_verified", "sdk_nonblocking_verified"] {
            let mut v = trial_json();
            v[key] = true.into();
            assert!(
                serde_json::from_value::<Q1HardwareProfile>(v)
                    .unwrap()
                    .validate()
                    .is_err(),
                "{key}"
            );
        }
        for i in 0..22 {
            let mut v = trial_json();
            v["max_effort"][i] = 12.01.into();
            assert!(serde_json::from_value::<Q1HardwareProfile>(v)
                .unwrap()
                .validate()
                .is_err());
            let mut s = state();
            s.motor_position[i] = 0.2001;
            let p: Q1HardwareProfile = serde_json::from_value(trial_json()).unwrap();
            assert!(p
                .validate_state(&s, 2)
                .unwrap_err()
                .contains("neutral_entry_joint"));
        }
    }
    struct TrialSdk {
        slots: std::sync::Arc<std::sync::Mutex<Vec<[Q1Slot; 22]>>>,
        clock: std::sync::Arc<std::sync::atomic::AtomicU64>,
        sample_delay_ns: u64,
        write_delay_ns: u64,
    }
    impl Q1Sdk for TrialSdk {
        fn exclusive_control_verified(&self) -> bool {
            true
        }
        fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
            self.clock
                .fetch_add(self.sample_delay_ns, std::sync::atomic::Ordering::SeqCst);
            let mut s = state();
            s.observed_at_ns = now;
            s.motor_position = [0.1; 22];
            Ok(s)
        }
        fn publish_slots(
            &mut self,
            slots: &[Q1Slot; 22],
            _: u64,
            _: &RuntimeClock,
        ) -> Result<(), String> {
            self.slots.lock().unwrap().push(slots.clone());
            self.clock
                .fetch_add(self.write_delay_ns, std::sync::atomic::Ordering::SeqCst);
            Ok(())
        }
        fn measured_protective_exit(&mut self, _: &str, _: u64, _: u64) -> Result<bool, String> {
            Ok(true)
        }
    }
    fn target(now: u64, seq: u64, value: f32) -> Target {
        Target {
            version: VERSION,
            binding: Binding {
                robot_id: "q1".into(),
                hardware_profile: "trial-fixture".into(),
                model_package: super::super::supervised_trial::MODEL.into(),
                runtime_session: "trial-test-runtime".into(),
                control_epoch: 1,
                task_id: "standing_neutral".into(),
                task_generation: seq,
                model_generation: 1,
                mode: Mode::Motion,
                source: None,
            },
            sequence: seq,
            observation_sequence: seq,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: now,
                target_expires_ns: now + 40_000_000,
                observation_expires_ns: now + 80_000_000,
                operator_expires_ns: now + 400_000_000,
                source_expires_ns: None,
            },
            native_target: [value; 22],
            policy_action: [0.; 29],
            moving: true,
        }
    }
    fn publisher() -> (
        Q1SdkPublisher<TrialSdk>,
        std::sync::Arc<std::sync::atomic::AtomicU64>,
        std::sync::Arc<std::sync::Mutex<Vec<[Q1Slot; 22]>>>,
    ) {
        use std::sync::{
            atomic::{AtomicU64, Ordering},
            Arc, Mutex,
        };
        let profile: Q1HardwareProfile = serde_json::from_value(trial_json()).unwrap();
        let q = Qualification {
            robot_id: "q1".into(),
            hardware_profile: profile.hardware_profile.clone(),
            model_package: super::super::supervised_trial::MODEL.into(),
            mode: Mode::Motion,
            validation_id: profile.validation_id.clone(),
            stop_profile: profile.stop_profile.clone(),
            valid_until_ns: 900_000_000_000,
            max_target_age_ns: 40_000_000,
            max_observation_age_ns: 80_000_000,
            max_source_age_ns: 80_000_000,
            max_operator_lease_ns: 400_000_000,
            protective_exit_ns: 500_000_000,
            lower: [-0.2; 22],
            upper: [0.2; 22],
            max_command_delta: [0.; 22],
        };
        let approval = TrustedLocalQ1Approval {
            allowed_task_ids: vec!["standing_neutral".into()],
            profile,
            qualification: q,
            human_h1: None,
        };
        let dir =
            std::env::temp_dir().join(format!("q1-trial-owner-{:016x}", rand::random::<u64>()));
        std::fs::create_dir_all(&dir).unwrap();
        let ownership = SdkOwnership::acquire(&dir.join("owner.lock")).unwrap();
        let slots = Arc::new(Mutex::new(vec![]));
        let clock = Arc::new(AtomicU64::new(1_000_000_000));
        let read = clock.clone();
        let mut publisher = Q1SdkPublisher::new(
            TrialSdk {
                slots: slots.clone(),
                clock: clock.clone(),
                sample_delay_ns: 0,
                write_delay_ns: 0,
            },
            approval,
            ownership,
        )
        .unwrap()
        .with_clock(Arc::new(move || read.load(Ordering::SeqCst)));
        publisher.attach_audit(Arc::new(
            edge_core::audit::Journal::open(&dir.join("audit.jsonl"), 16 * 1024 * 1024).unwrap(),
        ));
        (publisher, clock, slots)
    }
    #[test]
    fn sdk_handoff_is_not_cancelled_by_frame_metadata_or_execution_duration() {
        use std::sync::atomic::Ordering;
        for delay in [1_000_000,25_000_000,60_000_000] {
            let(mut p,c,slots)=publisher();p.sdk.write_delay_ns=delay;
            let now=c.load(Ordering::SeqCst);let mut t=target(now,1,0.1);
            t.deadlines.operator_expires_ns=now+1_500_000;
            p.publish(&t,now,now+1_500_000).unwrap();
            assert_eq!(slots.lock().unwrap().len(),1);
        }
    }
    #[test]
    fn operational_sdk_records_slow_calls_without_aborting_or_republishing() {
        use std::sync::atomic::Ordering;
        let (mut publisher, clock, slots) = publisher();
        let profile = &mut publisher.approval.profile;
        let trial = profile.supervised_standing_trial.as_mut().unwrap();
        trial.hoisted_sdk = true;
        trial.operational_service = true;
        trial.onsite_support_and_estop_confirmed = false;
        trial.max_episode_ns = 0;
        profile.max_temperature = 80.;
        profile.hardware_profile = "q1-operational-sdk-historical-v1".into();
        profile.validate().unwrap();
        publisher.approval.qualification.hardware_profile = profile.hardware_profile.clone();
        for (sequence, delay) in [(1, 30_000_000), (2, 700_000_000)] {
            publisher.sdk.write_delay_ns = delay;
            let now = clock.load(Ordering::SeqCst);
            let mut target = target(now, sequence, 0.1);
            target.binding.hardware_profile = "q1-operational-sdk-historical-v1".into();
            publisher.publish(&target, now, now + 40_000_000).unwrap();
            assert_eq!(slots.lock().unwrap().len(), sequence as usize);
        }
    }

    #[test]
    fn trial_owner_first_command_matches_measured_position_and_begins_with_low_gain() {
        use std::sync::atomic::Ordering;
        let (mut p, c, slots) = publisher();
        let now = c.load(Ordering::SeqCst);
        assert!(
            p.publish(&target(now, 1, 0.105), now, now + 40_000_000)
                .is_err(),
            "first target may not jump even within step cap"
        );
        assert!(slots.lock().unwrap().is_empty());
        p.publish(&target(now, 1, 0.1), now, now + 40_000_000)
            .unwrap();
        assert!((slots.lock().unwrap()[0][0].stiffness - 0.5).abs() < 1e-6);
    }
    #[test]
    fn operational_service_is_not_a_hoist_assertion_and_retains_action_guards() {
        let (mut p, clock, slots) = publisher();
        let h = &mut p.approval.profile;
        h.hardware_profile = "q1-operational-sdk-historical-v1".into();
        let t = h.supervised_standing_trial.as_mut().unwrap();
        t.hoisted_sdk = true;
        t.operational_service = true;
        t.onsite_support_and_estop_confirmed = false;
        t.max_episode_ns = 0;
        h.max_temperature = 81.;
        assert_eq!(h.validate().unwrap_err(), "q1_operational_temperature_limit_exceeds_80_raw");
        h.max_temperature = 80.;
        h.validate().unwrap();
        assert!(slots.lock().unwrap().is_empty());
        // Measured joint angle slightly outside mechanical target bounds (e.g. during a fall)
        // must not reject observations; outgoing targets remain clamped inside motor limits.
        let mut out_of_range = state(); out_of_range.motor_position[0] = 3.;
        h.validate_state(&out_of_range, 2).unwrap();
        let mut thermal = state();
        thermal.temperature[0] = 80.;
        h.validate_state(&thermal, 2).unwrap();
        thermal.temperature[0] = 81.;
        assert_eq!(
            h.validate_state(&thermal, 2).unwrap_err(),
            "q1_hoisted_sdk_numeric_temperature_or_physical_range"
        );
        let mut bad = state(); bad.motor_position[0] = f32::NAN;
        assert!(h.validate_state(&bad, 2).is_err());
        let now = clock.load(std::sync::atomic::Ordering::SeqCst);
        let mut wrong = target(now, 1, 0.1); wrong.native_target[0] = f32::NAN;
        assert!(p.publish(&wrong, now, now + 40_000_000).is_err());
        assert!(slots.lock().unwrap().is_empty());
    }
    #[test]
    fn execution_diagnostics_report_each_hot_joint_and_clear_with_fresh_cool_feedback() {
        let (mut p, _, slots) = publisher();
        let profile = &mut p.approval.profile;
        profile.max_temperature = 65.;
        let trial = profile.supervised_standing_trial.as_mut().unwrap();
        trial.hoisted_sdk = true;
        let mut sample = state();
        sample.temperature[0] = 67.;
        sample.temperature[6] = 73.;
        p.last_motor_state = Some(sample.clone());
        let hot = p.execution_diagnostics(2).unwrap();
        assert_eq!(hot["authority"]["model_writable"], false);
        assert_eq!(hot["over_temperature"], serde_json::json!([
            {"joint":"left_hip_pitch_joint","reading_raw":67.,"limit_raw":65.},
            {"joint":"right_hip_pitch_joint","reading_raw":73.,"limit_raw":65.},
        ]));
        let stale = p.execution_diagnostics(100_000_000).unwrap();
        assert_eq!(stale["over_temperature"], serde_json::json!([]));
        assert_eq!(stale["authority"]["model_writable"], false);
        sample.temperature[0] = 65.;
        sample.temperature[6] = 64.;
        sample.sequence += 1;
        sample.observed_at_ns += 1;
        p.last_motor_state = Some(sample);
        let cool = p.execution_diagnostics(3).unwrap();
        assert_eq!(cool["over_temperature"], serde_json::json!([]));
        assert_eq!(cool["authority"]["model_writable"], true);
        assert!(slots.lock().unwrap().is_empty());
    }
    #[test]
    fn inherited_hoisted_sdk_soft_limits_have_no_neutral_entry_or_ten_second_task_gate() {
        use std::sync::atomic::Ordering;
        let (mut p, c, slots) = publisher();
        let h = &mut p.approval.profile;
        let t = h.supervised_standing_trial.as_mut().unwrap();
        t.hoisted_sdk = true;
        t.max_episode_ns = 0;
        t.max_entry_error_rad = 0.;
        h.max_step_rad = 0.72;
        h.max_tracking_error_rad = 0.5;
        h.max_temperature = 65.;
        h.max_tilt_rad = 0.45;
        h.validate().unwrap();
        let mut crouch = state();
        crouch.motor_position = [1.7; 22];
        crouch.temperature = [56.; 22];
        h.validate_state(&crouch, 2).unwrap();
        let mut stages = [TargetStages::default(); 22];
        let requested = [0.9; 22];
        let sample = state();
        let applied = h.supported_target(&requested, &sample, None, Some(&mut stages));
        assert_eq!(applied, h.supported_target(&requested, &sample, None, None));
        assert!(stages[0].tracking_changed);
        assert!(!stages[0].effort_changed);
        assert!((stages[0].after_tracking_rad - 0.5).abs() < 1e-5);
        p.approval.allowed_task_ids.push("dance".into());
        let first = c.load(Ordering::SeqCst);
        let mut requested = target(first, 1, 0.9);
        requested.binding.task_id = "dance".into();
        let applied = p.publish(&requested, first, first + 40_000_000).unwrap();
        assert!(
            (applied[0] - 0.6).abs() < 1e-5,
            "inherit live q±tracking correction rather than reject raw model output"
        );
        assert!(p.control_deadline_ns().is_none());
        c.store(first + 11_000_000_000, Ordering::SeqCst);
        let now = c.load(Ordering::SeqCst);
        requested = target(now, 2, 0.9);
        requested.binding.task_id = "dance".into();
        p.publish(&requested, now, now + 40_000_000).unwrap();
        assert_eq!(slots.lock().unwrap().len(), 2);
        let d = p.execution_diagnostics(now).unwrap();
        assert_eq!(d["execution_scope"]["kind"], "hoisted_sdk");
        assert_eq!(d["execution_scope"]["hardware_watchdog_verified"], false);
    }
    #[test]
    fn hoisted_soft_clamp_f32_rounding_never_trips_tracking_or_step_guard() {
        let (mut p, _, _) = publisher();
        let h = &mut p.approval.profile;
        let t = h.supervised_standing_trial.as_mut().unwrap();
        t.hoisted_sdk = true;
        t.max_episode_ns = 0;
        t.max_entry_error_rad = 0.;
        t.max_gyro_rad_s = 0.;
        h.encoder_zero = [0.; 22];
        h.max_step_rad = 0.72;
        h.max_tracking_error_rad = 0.5;
        h.max_tilt_rad = 0.45;
        h.max_temperature = 80.;
        h.kp = [20.; 22];
        h.kd = [0.8; 22];
        h.max_effort = [16.; 22];
        h.max_velocity = [32.; 22];
        h.lower_motor = [-3.1386; 22];
        h.upper_motor = [1.5678; 22];
        h.validate().unwrap();
        let mut sample = state();
        sample.motor_position = [-1.53364837; 22];
        sample.motor_velocity = [-7.3186798; 22];
        let requested = [-2.4121094; 22];
        let previous = [-2.2578125; 22];
        let applied = h.supported_target(&requested, &sample, Some(&previous), None);
        assert!(h.pack_scaled(&applied, &sample, Some(&previous), 2, 1.).is_ok());

        let step_saturated = h.supported_target(&[0.5; 22], &sample, Some(&previous), None);
        assert!(h.pack_scaled(&step_saturated, &sample, Some(&previous), 2, 1.).is_ok());
    }
    #[test]
    fn sampling_retains_sensor_freshness_without_sdk_duration_budget() {
        use std::sync::atomic::Ordering;
        let (mut p, c, slots) = publisher();
        p.sdk.sample_delay_ns = 3_000_000; // exceeds fixture's 2ms write budget
        p.observe("test",c.load(Ordering::SeqCst)).unwrap();
        let profile = &mut p.approval.profile;
        let trial = profile.supervised_standing_trial.as_mut().unwrap();
        trial.hoisted_sdk = true;
        trial.max_episode_ns = 0;
        trial.max_entry_error_rad = 0.;
        p.observe("test", c.load(Ordering::SeqCst)).unwrap();
        p.sdk.sample_delay_ns = 80_000_001;
        assert!(p.observe("test", c.load(Ordering::SeqCst)).is_err());
        p.sdk.sample_delay_ns = 3_000_000;
        p.sdk.write_delay_ns = 3_000_000;
        let now = c.load(Ordering::SeqCst);
        p.publish(&target(now,1,0.1),now,now+40_000_000).unwrap();
        assert_eq!(slots.lock().unwrap().len(), 1);
    }
    #[test]
    fn trial_repeat_frames_do_not_change_distinct_speed_baseline_and_unstarted_cancel_is_not_device_stop(
    ) {
        use std::sync::atomic::Ordering;
        let (mut p, c, slots) = publisher();
        let first = c.load(Ordering::SeqCst);
        assert_eq!(
            p.stop_confirmation_basis(),
            StopConfirmationBasis::NoPublication
        );
        assert!(p
            .protective_exit("trial-damping", first + 500_000_000, first)
            .unwrap());
        assert!(slots.lock().unwrap().is_empty());
        p.publish(&target(first, 1, 0.1), first, first + 40_000_000)
            .unwrap();
        c.store(first + 18_000_000, Ordering::SeqCst);
        p.publish(
            &target(first, 1, 0.1),
            first + 18_000_000,
            first + 40_000_000,
        )
        .unwrap();
        c.store(first + 20_000_000, Ordering::SeqCst);
        let now = c.load(Ordering::SeqCst);
        p.publish(&target(now, 2, 0.099), now, now + 40_000_000)
            .unwrap();
        assert_eq!(slots.lock().unwrap().len(), 3);
    }
    #[test]
    fn trial_owner_bounds_distinct_target_speed_and_does_not_reset_on_new_epochs() {
        use std::sync::atomic::Ordering;
        let (mut p, c, slots) = publisher();
        let first = c.load(Ordering::SeqCst);
        p.publish(&target(first, 1, 0.1), first, first + 40_000_000)
            .unwrap();
        c.store(first + 1_000_000, Ordering::SeqCst);
        let now = c.load(Ordering::SeqCst);
        assert!(p
            .publish(&target(now, 2, 0.099), now, now + 40_000_000)
            .unwrap_err()
            .contains("target_velocity"));
        assert_eq!(slots.lock().unwrap().len(), 1);
        c.store(first + 10_000_000_000, Ordering::SeqCst);
        let now = c.load(Ordering::SeqCst);
        let mut expired = target(now, 99, 0.1);
        expired.binding.control_epoch = 99;
        assert!(p
            .publish(&expired, now, now + 40_000_000)
            .unwrap_err()
            .contains("window_expired"));
        assert_eq!(slots.lock().unwrap().len(), 1);
    }
    #[test]
    fn trial_owner_rechecks_window_after_audit_and_labels_compatibility_exit() {
        use std::sync::{atomic::Ordering, Arc, Mutex};
        let (mut p, c, slots) = publisher();
        let first = c.load(Ordering::SeqCst);
        p.publish(&target(first, 1, 0.1), first, first + 40_000_000)
            .unwrap();
        let events = Arc::new(Mutex::new(vec![]));
        let sink = events.clone();
        let clock = c.clone();
        p = p.with_event_observer(move |e| {
            if e["event"] == "publish_attempt" {
                clock.store(first + 10_000_000_001, Ordering::SeqCst);
            }
            sink.lock().unwrap().push(e);
            Ok(())
        });
        let now = first + 9_990_000_000;
        c.store(now, Ordering::SeqCst);
        assert!(p
            .publish(&target(now, 2, 0.1), now, now + 40_000_000)
            .is_err());
        assert_eq!(
            slots.lock().unwrap().len(),
            1,
            "audit cannot extend owner window"
        );
        let now = c.load(Ordering::SeqCst);
        assert!(p
            .protective_exit("trial-damping", now + 500_000_000, now)
            .unwrap());
        let captured = events.lock().unwrap();
        let e = captured
            .iter()
            .find(|e| e["event"] == "stop_return")
            .unwrap();
        assert_eq!(e["detail"]["observed_stopped"], true);
        assert_eq!(
            e["detail"]["confirmation_basis"],
            "sdk_publication_compatibility"
        );
        assert!(e["detail"]["measured_stopped"].is_null());
    }
    #[test]
    fn local_trial_approval_requires_its_own_scope_exact_model_and_task_list() {
        use sha2::{Digest, Sha256};
        let dir =
            std::env::temp_dir().join(format!("q1-trial-approval-{:016x}", rand::random::<u64>()));
        std::fs::create_dir_all(&dir).unwrap();
        let historical = include_bytes!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../resources/robots/q1/config/supermimic-stand-trial.json"
        ));
        let legacy: edge_core::compat::q1::hardware::Hardware =
            serde_json::from_slice(historical).unwrap();
        let hpath = dir.join("historical.json");
        std::fs::write(&hpath, historical).unwrap();
        let mut h = trial_json();
        h["lower_motor"] = serde_json::json!(legacy.lower);
        h["upper_motor"] = serde_json::json!(legacy.upper);
        h["supervised_standing_trial"]["historical_profile_file"] = serde_json::json!(hpath);
        h["supervised_standing_trial"]["historical_profile_sha256"] =
            format!("{:x}", Sha256::digest(historical)).into();
        let neutral = legacy.stand_trial.as_ref().unwrap().home;
        h["supervised_standing_trial"]["neutral_position"] = serde_json::json!(neutral);
        let lower: Vec<f32> = (0..22)
            .map(|i| (neutral[i] - 0.2).max(legacy.lower[i]))
            .collect();
        let upper: Vec<f32> = (0..22)
            .map(|i| (neutral[i] + 0.2).min(legacy.upper[i]))
            .collect();
        let expiry = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_secs()
            + 60;
        let mut f = serde_json::json!({"allowed_task_ids":["standing_neutral"],"scope":"physical-q1-supervised-standing-trial-v1","robot_id":"q1",
            "model_package":super::super::supervised_trial::MODEL,"mode":"motion","evidence_expires_unix_s":expiry,"runtime_validity_ns":1000000000,
            "max_target_age_ns":40000000,"max_source_age_ns":80000000,"max_operator_lease_ns":400000000,"protective_exit_ns":500000000,
            "native_lower":lower,"native_upper":upper,"max_command_delta":vec![0.;22],"hardware":h});
        let p = dir.join("approval.json");
        let load = |value: &serde_json::Value| {
            let bytes = serde_json::to_vec(value).unwrap();
            std::fs::write(&p, &bytes).unwrap();
            TrustedLocalQ1Approval::load(
                &p,
                &format!("{:x}", Sha256::digest(&bytes)),
                &target(1, 1, 0.).binding,
                1,
            )
        };
        if unsafe { libc::geteuid() } == 0 {
            let result = load(&f);
            assert!(
                result.is_ok(),
                "explicit trial approval should load: {:?}",
                result.as_ref().err()
            );
            f["allowed_task_ids"] = serde_json::json!(["standing_neutral", "standing_half_squat"]);
            assert!(load(&f).is_err());
            f["allowed_task_ids"] = serde_json::json!(["standing_neutral"]);
            f["scope"] = "physical-q1-execution-v3".into();
            assert!(load(&f).is_err());
        }
        std::fs::remove_dir_all(dir).unwrap();
    }
}
#[derive(Clone, Debug, Serialize)]
pub struct Q1MotorState {
    pub sequence: u64,
    pub observed_at_ns: u64,
    pub sample_time_verified: bool,
    pub motor_position: [f32; 22],
    pub motor_velocity: [f32; 22],
    pub motor_effort: [f32; 22],
    pub temperature: [f32; 22],
    pub gyro_pelvis: [f32; 3],
    #[serde(default)]
    pub linear_acceleration_pelvis: [f32; 3],
    pub pelvis_quaternion: [f32; 4],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub world_odometry: Option<edge_core::execution_wire::WorldOdometry>,
}

#[derive(Clone, Debug, Serialize)]
pub struct Q1Slot {
    pub native_index: usize,
    pub position: f64,
    pub stiffness: f64,
    pub damping: f64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Q1HardwareProfile {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supervised_standing_trial: Option<super::supervised_trial::SupervisedStandingTrial>,
    pub hardware_profile: String,
    pub validation_id: String,
    pub stop_profile: String,
    pub direction: [f32; 22],
    pub encoder_zero: [f32; 22],
    pub lower_motor: [f32; 22],
    pub upper_motor: [f32; 22],
    pub kp: [f32; 22],
    pub kd: [f32; 22],
    pub max_effort: [f32; 22],
    pub max_velocity: [f32; 22],
    pub max_step_rad: f32,
    pub max_tracking_error_rad: f32,
    pub max_tilt_rad: f32,
    pub max_temperature: f32,
    pub max_observation_age_ns: u64,
    pub sdk_nonblocking_verified: bool,
    pub hardware_watchdog_verified: bool,
}
#[derive(Clone, Copy, Default, Serialize)]
struct TargetStages {
    position_changed: bool,
    step_changed: bool,
    tracking_changed: bool,
    effort_changed: bool,
    after_position_rad: f64,
    after_step_rad: f64,
    after_tracking_rad: f64,
    pd_before_limit_nm: f64,
    pd_after_limit_nm: f64,
    speed_scale: f64,
    after_speed_and_position_rad: f64,
}

impl Q1HardwareProfile {
    pub fn operational_service(&self) -> bool {
        self.supervised_standing_trial.as_ref().is_some_and(|t| t.operational_service)
    }
    pub fn hoisted_sdk(&self) -> bool {
        self.supervised_standing_trial
            .as_ref()
            .is_some_and(|t| t.hoisted_sdk)
    }
    pub fn validate(&self) -> Result<(), String> {
        if [
            &self.hardware_profile,
            &self.validation_id,
            &self.stop_profile,
        ]
        .iter()
        .any(|s| s.is_empty() || s.len() > 256 || s.chars().any(char::is_control))
            || self.max_observation_age_ns == 0
            || (self.supervised_standing_trial.is_none()
                && (!self.sdk_nonblocking_verified || !self.hardware_watchdog_verified))
            || ![
                self.max_step_rad,
                self.max_tracking_error_rad,
                self.max_tilt_rad,
                self.max_temperature,
            ]
            .iter()
            .all(|x| x.is_finite() && *x > 0.)
            || self.max_tilt_rad > std::f32::consts::FRAC_PI_2
        {
            return Err("invalid_q1_local_hardware_profile".into());
        }
        if let Some(trial) = &self.supervised_standing_trial {
            trial.validate_profile(self)?;
        }
        for i in 0..22 {
            if ![
                self.encoder_zero[i],
                self.lower_motor[i],
                self.upper_motor[i],
                self.kp[i],
                self.kd[i],
                self.max_effort[i],
                self.max_velocity[i],
            ]
            .iter()
            .all(|v| v.is_finite())
                || ![-1., 1.].contains(&self.direction[i])
                || self.lower_motor[i] >= self.upper_motor[i]
                || self.kp[i] <= 0.
                || self.kd[i] < 0.
                || self.max_effort[i] <= 0.
                || self.max_velocity[i] <= 0.
            {
                return Err("invalid_q1_calibration_limits_or_pd".into());
            }
        }
        Ok(())
    }
    pub fn validate_state(&self, s: &Q1MotorState, now: u64) -> Result<(), String> {
        if (!s.sample_time_verified && self.supervised_standing_trial.is_none())
            || s.sequence == 0
            || now
                .checked_sub(s.observed_at_ns)
                .is_none_or(|age| age >= self.max_observation_age_ns)
            || !s
                .motor_position
                .iter()
                .chain(s.motor_velocity.iter())
                .chain(s.motor_effort.iter())
                .chain(s.temperature.iter())
                .chain(s.gyro_pelvis.iter())
                .chain(s.pelvis_quaternion.iter())
                .all(|v| v.is_finite())
        {
            return Err("q1_sensor_source_time_or_numeric_invalid".into());
        }
        if let Some(trial) = &self.supervised_standing_trial {
            trial.validate_entry(s)?;
        }
        let norm: f32 = s.pelvis_quaternion.iter().map(|v| v * v).sum();
        let [_, x, y, _] = s.pelvis_quaternion;
        let tilt = (1. - 2. * (x * x + y * y)).clamp(-1., 1.).acos();
        if self.hoisted_sdk() {
            if (norm - 1.).abs() > 0.01
                || (0..22).any(|i| s.temperature[i] > self.max_temperature)
            {
                return Err("q1_hoisted_sdk_numeric_temperature_or_physical_range".into());
            }
            return Ok(());
        }
        if (norm - 1.).abs() > 0.01
            || tilt > self.max_tilt_rad
            || (0..22).any(|i| {
                s.motor_velocity[i].abs() > self.max_velocity[i]
                    || s.motor_effort[i].abs() > self.max_effort[i]
                    || s.temperature[i] > self.max_temperature
                    || s.motor_position[i] < self.lower_motor[i]
                    || s.motor_position[i] > self.upper_motor[i]
            })
        {
            return Err("q1_absolute_physical_protection".into());
        }
        Ok(())
    }
    pub fn pack(
        &self,
        native: &[f32; 22],
        s: &Q1MotorState,
        previous: Option<&[f32; 22]>,
        now: u64,
    ) -> Result<[Q1Slot; 22], String> {
        self.pack_scaled(native, s, previous, now, 1.)
    }
    fn pack_scaled(
        &self,
        native: &[f32; 22],
        s: &Q1MotorState,
        previous: Option<&[f32; 22]>,
        now: u64,
        gain_scale: f32,
    ) -> Result<[Q1Slot; 22], String> {
        self.validate()?;
        self.validate_state(s, now)?;
        if !gain_scale.is_finite() || gain_scale <= 0. || gain_scale > 1. {
            return Err("invalid_q1_gain_scale".into());
        }
        let mut motor: [f32; 22] =
            std::array::from_fn(|i| self.encoder_zero[i] + self.direction[i] * native[i]);
        if self.hoisted_sdk() {
            for i in 0..22 {
                if !motor[i].is_finite() {
                    return Err(format!("q1_joint_protection_{i}"));
                }
                motor[i] = motor[i].clamp(self.lower_motor[i], self.upper_motor[i]);
            }
        } else {
            for i in 0..22 {
                let previous = previous.map_or(s.motor_position[i], |p| {
                    self.encoder_zero[i] + self.direction[i] * p[i]
                });
                let tracking = motor[i] - s.motor_position[i];
                let torque =
                    gain_scale * (self.kp[i] * tracking - self.kd[i] * s.motor_velocity[i]);
                if !motor[i].is_finite()
                    || motor[i] < self.lower_motor[i]
                    || motor[i] > self.upper_motor[i]
                    || (motor[i] - previous).abs() > self.max_step_rad
                    || tracking.abs() > self.max_tracking_error_rad
                    || torque.abs() > self.max_effort[i]
                {
                    return Err(format!("q1_joint_protection_{i}"));
                }
            }
        }
        Ok(std::array::from_fn(|slot| {
            let i = HAL_ORDER[slot];
            Q1Slot {
                native_index: i,
                position: motor[i] as f64,
                stiffness: (self.kp[i] * gain_scale) as f64,
                damping: (self.kd[i] * gain_scale) as f64,
            }
        }))
    }
    /// Same soft tracking/PD torque/velocity transforms as a891b86 lowlevel/ros.rs.
    fn supported_target(
        &self,
        native: &[f32; 22],
        s: &Q1MotorState,
        previous: Option<&[f32; 22]>,
        mut stages: Option<&mut [TargetStages; 22]>,
    ) -> [f32; 22] {
        let correction = self.tracking_correction(s);
        std::array::from_fn(|i| {
            let q = s.motor_position[i] as f64;
            let qd = s.motor_velocity[i] as f64;
            let kp = self.kp[i] as f64;
            let kd = self.kd[i] as f64;
            let lo = self.lower_motor[i] as f64;
            let hi = self.upper_motor[i] as f64;
            let old = previous.map_or(q, |p| p[i] as f64).clamp(lo, hi);
            let after_position_rad = (native[i] as f64).clamp(lo, hi);
            let after_step_rad = after_position_rad.clamp(
                old - self.max_step_rad as f64,
                old + self.max_step_rad as f64,
            );
            let after_tracking_rad = after_step_rad.clamp(q - correction, q + correction);
            let pd_before_limit_nm = kp * (after_tracking_rad - q) - kd * qd;
            let limit = self.max_effort[i] as f64;
            let pd_after_limit_nm = pd_before_limit_nm.clamp(-limit, limit);
            let speed_scale = if pd_after_limit_nm * qd > 0. {
                let speed = self.max_velocity[i] as f64;
                ((speed - qd.abs()) / (speed * 0.2)).clamp(0., 1.)
            } else {
                1.
            };
            let torque = pd_after_limit_nm * speed_scale;
            let after_speed_and_position_rad = (q + (torque + kd * qd) / kp).clamp(lo, hi);
            if let Some(trace) = stages.as_deref_mut() {
                trace[i] = TargetStages {
                    position_changed: after_position_rad != native[i] as f64,
                    step_changed: after_step_rad != after_position_rad,
                    tracking_changed: after_tracking_rad != after_step_rad,
                    effort_changed: pd_after_limit_nm != pd_before_limit_nm,
                    after_position_rad, after_step_rad, after_tracking_rad, pd_before_limit_nm,
                    pd_after_limit_nm, speed_scale, after_speed_and_position_rad,
                };
            }
            after_speed_and_position_rad as f32
        })
    }

    fn tracking_correction(&self, s: &Q1MotorState) -> f64 {
        if self.hoisted_sdk() {
            // Do not throttle tracking correction on tilt so policies can execute fall recovery.
            return self.max_tracking_error_rad as f64;
        }
        let [_, x, y, _] = s.pelvis_quaternion;
        let tilt = (1. - 2. * (x * x + y * y)).clamp(-1., 1.).acos();
        let scale = (self.max_tilt_rad / tilt.max(self.max_tilt_rad)).clamp(0.2, 1.);
        (self.max_tracking_error_rad * scale) as f64
    }

    fn guard_details(&self, state: &Q1MotorState, applied: &[f32; 22],
                     previous: Option<&[f32; 22]>, gain: f32, error: &str) -> serde_json::Value {
        use edge_core::compat::q1::hardware::NAMES;
        use serde_json::json;
        let mut checks = Vec::new();
        let mut check = |name, joint, value: f32, lower: Option<f32>, upper: Option<f32>| {
            if !value.is_finite() || lower.is_some_and(|v| value < v) || upper.is_some_and(|v| value > v) {
                checks.push(json!({"check":name,"joint":joint,"value":value,"finite":value.is_finite(),
                    "lower":lower,"upper":upper}));
            }
        };
        if error == "q1_hoisted_sdk_numeric_temperature_or_physical_range" {
            let norm = state.pelvis_quaternion.iter().map(|v| v*v).sum::<f32>();
            check("imu_quaternion_norm_squared_error", None, (norm-1.).abs(), None, Some(0.01));
            for (i, name) in NAMES.iter().copied().enumerate() {
                check("temperature_raw", Some(name), state.temperature[i], None, Some(self.max_temperature));
                check("observed_position_rad", Some(name), state.motor_position[i],
                    Some(self.lower_motor[i]-0.02), Some(self.upper_motor[i]+0.02));
            }
        } else if error.starts_with("q1_joint_protection_") {
            let rounding_tol = if self.hoisted_sdk() { 1e-4 } else { 0. };
            for (i, name) in NAMES.iter().copied().enumerate() {
                let motor = self.encoder_zero[i] + self.direction[i] * applied[i];
                let old = previous.map_or(state.motor_position[i], |p| self.encoder_zero[i] + self.direction[i] * p[i]);
                let tracking = motor - state.motor_position[i];
                let torque = gain * (self.kp[i]*tracking - self.kd[i]*state.motor_velocity[i]);
                let effort = self.max_effort[i] + rounding_tol;
                check("target_position_rad", Some(name), motor, Some(self.lower_motor[i]), Some(self.upper_motor[i]));
                check("step_rad", Some(name), (motor-old).abs(), None, Some(self.max_step_rad + rounding_tol));
                check("tracking_rad", Some(name), tracking.abs(), None, Some(self.max_tracking_error_rad + rounding_tol));
                check("pd_estimate_nm", Some(name), torque, Some(-effort), Some(effort));
            }
        }
        json!(checks)
    }

}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ApprovalFile {
    allowed_task_ids: Vec<String>,
    scope: String,
    robot_id: String,
    model_package: String,
    mode: Mode,
    evidence_expires_unix_s: u64,
    runtime_validity_ns: u64,
    max_target_age_ns: u64,
    max_source_age_ns: u64,
    max_operator_lease_ns: u64,
    protective_exit_ns: u64,
    native_lower: [f32; 22],
    native_upper: [f32; 22],
    max_command_delta: [f32; 22],
    hardware: Q1HardwareProfile,
}
pub struct TrustedLocalQ1Approval {
    allowed_task_ids: Vec<String>,
    profile: Q1HardwareProfile,
    qualification: Qualification,
    human_h1: Option<Box<TrustedLocalQ1Approval>>,
}
impl TrustedLocalQ1Approval {
    pub fn load(
        path: &Path,
        expected_sha256: &str,
        binding: &Binding,
        now: u64,
    ) -> Result<Self, String> {
        use sha2::{Digest, Sha256};
        use std::os::unix::fs::MetadataExt;
        let metadata = std::fs::symlink_metadata(path).map_err(|e| e.to_string())?;
        if !metadata.is_file()
            || metadata.uid() != 0
            || metadata.mode() & 0o022 != 0
            || metadata.len() > 64 * 1024
        {
            return Err("q1_approval_requires_bounded_root_owned_non_writable_regular_file".into());
        }
        let data = std::fs::read(path).map_err(|e| e.to_string())?;
        let digest = format!("{:x}", Sha256::digest(&data));
        if expected_sha256.len() != 64 || digest != expected_sha256 {
            return Err("q1_local_approval_digest_mismatch".into());
        }
        let f: ApprovalFile = serde_json::from_slice(&data).map_err(|e| e.to_string())?;
        let wall_time = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|e| e.to_string())?;
        let wall = wall_time.as_secs();
        let trial = f.hardware.supervised_standing_trial.as_ref();
        let scope = if f.hardware.operational_service() {
            "physical-q1-operational-sdk-v1"
        } else if f.hardware.hoisted_sdk() {
            super::supervised_trial::HOISTED_SCOPE
        } else if trial.is_some() {
            super::supervised_trial::SCOPE
        } else {
            "physical-q1-execution-v3"
        };
        let allow_unbounded_validity =
            f.hardware.operational_service() || f.hardware.hoisted_sdk();
        if f.scope != scope
            || wall >= f.evidence_expires_unix_s
            || f.runtime_validity_ns == 0
            || (!allow_unbounded_validity && f.runtime_validity_ns > 3_600_000_000_000)
        {
            return Err("q1_physical_approval_scope_or_expiry".into());
        }
        check_evidence_horizon(
            wall_time.as_nanos(),
            f.evidence_expires_unix_s,
            f.runtime_validity_ns,
            f.protective_exit_ns,
        )?;
        validate_allowed_task_ids(&f.allowed_task_ids)?;
        f.hardware.validate()?;
        if let Some(t) = trial.filter(|t| !t.hoisted_sdk) {
            if f.robot_id != "q1"
                || f.model_package != super::supervised_trial::MODEL
                || f.mode != Mode::Motion
                || f.allowed_task_ids != [super::supervised_trial::TASK]
                || f.runtime_validity_ns > 900_000_000_000
                || f.evidence_expires_unix_s.saturating_sub(wall) > 900
                || f.max_target_age_ns > 40_000_000
                || f.max_source_age_ns > 80_000_000
                || f.max_operator_lease_ns > 400_000_000
                || f.protective_exit_ns > 500_000_000
                || f.max_command_delta.iter().any(|v| *v != 0.)
                || (0..22).any(|i| {
                    f.native_lower[i] < t.neutral_position[i] - t.max_entry_error_rad
                        || f.native_upper[i] > t.neutral_position[i] + t.max_entry_error_rad
                })
            {
                return Err("supervised_trial_approval_scope_model_task_or_limits_invalid".into());
            }
        }
        if let Some(t) = trial {
            t.historical(&f.hardware)?;
        }
        let q = Qualification {
            robot_id: f.robot_id,
            hardware_profile: f.hardware.hardware_profile.clone(),
            model_package: f.model_package,
            mode: f.mode,
            validation_id: f.hardware.validation_id.clone(),
            stop_profile: f.hardware.stop_profile.clone(),
            valid_until_ns: now
                .checked_add(f.runtime_validity_ns)
                .ok_or("q1_approval_expiry_overflow")?,
            max_target_age_ns: f.max_target_age_ns,
            max_observation_age_ns: f.hardware.max_observation_age_ns,
            max_source_age_ns: f.max_source_age_ns,
            max_operator_lease_ns: f.max_operator_lease_ns,
            protective_exit_ns: f.protective_exit_ns,
            lower: f.native_lower,
            upper: f.native_upper,
            max_command_delta: f.max_command_delta,
        };
        q.validate_for(binding, now)?;
        // Qualification native envelope must fit wholly inside the independently
        // calibrated motor envelope, in either encoder direction.
        for i in 0..22 {
            for native in [q.lower[i], q.upper[i]] {
                let motor = f.hardware.encoder_zero[i] + f.hardware.direction[i] * native;
                if motor < f.hardware.lower_motor[i] || motor > f.hardware.upper_motor[i] {
                    return Err("q1_qualification_outside_motor_limits".into());
                }
            }
        }
        let approval = Self {
            allowed_task_ids: f.allowed_task_ids,
            profile: f.hardware,
            qualification: q,
            human_h1: None,
        };
        approval.validate_binding(binding, now)?;
        Ok(approval)
    }
    pub fn with_human_h1(mut self, approval: Self) -> Result<Self, String> {
        if self.qualification.mode != Mode::Motion
            || approval.qualification.mode != Mode::HumanH1
            || approval.allowed_task_ids != ["human_h1"]
            || !self.allowed_task_ids.iter().any(|task| task == edge_core::execution::HUMAN_H1_HOLD_TASK)
            || approval.qualification.protective_exit_ns != self.qualification.protective_exit_ns
            || approval.qualification.valid_until_ns > self.qualification.valid_until_ns
            || serde_json::to_value(&self.profile).map_err(|e| e.to_string())?
                != serde_json::to_value(&approval.profile).map_err(|e| e.to_string())?
        {
            return Err("q1_human_h1_approval_must_share_motion_hardware_and_exit".into());
        }
        self.human_h1 = Some(Box::new(approval));
        Ok(self)
    }
    fn for_mode(&self, mode: Mode) -> &Self {
        if mode == Mode::HumanH1 {
            self.human_h1.as_deref().unwrap_or(self)
        } else {
            self
        }
    }
    pub fn validate_binding(&self, binding: &Binding, now: u64) -> Result<(), String> {
        binding.validate()?;
        self.qualification.validate_for(binding, now)?;
        if self
            .profile
            .supervised_standing_trial
            .as_ref()
            .is_some_and(|t| !t.hoisted_sdk)
            && (binding.robot_id != "q1"
                || binding.model_package != super::supervised_trial::MODEL
                || binding.task_id != super::supervised_trial::TASK
                || binding.mode != Mode::Motion
                || binding.source.is_some())
        {
            return Err("supervised_trial_only_approved_neutral_task".into());
        }
        if !self
            .allowed_task_ids
            .iter()
            .any(|task| task == &binding.task_id)
        {
            return Err("q1_task_not_locally_qualified".into());
        }
        Ok(())
    }
    pub fn hardware_profile(&self) -> &Q1HardwareProfile {
        &self.profile
    }
    pub fn qualification(&self) -> Qualification {
        self.qualification.clone()
    }
}
fn check_evidence_horizon(
    wall_ns: u128,
    expires_unix_s: u64,
    runtime_ns: u64,
    exit_ns: u64,
) -> Result<(), String> {
    let required = runtime_ns
        .checked_add(exit_ns)
        .ok_or("q1_evidence_horizon_overflow")?;
    let expires_ns = (expires_unix_s as u128) * 1_000_000_000;
    if expires_ns
        .checked_sub(wall_ns)
        .is_none_or(|remaining| remaining < required as u128)
    {
        return Err("q1_evidence_expires_before_runtime_and_exit".into());
    }
    Ok(())
}
fn validate_allowed_task_ids(tasks: &[String]) -> Result<(), String> {
    let mut unique = std::collections::HashSet::new();
    if tasks.is_empty()
        || tasks.len() > 256
        || tasks.iter().any(|task| {
            task.is_empty()
                || task.len() > 256
                || task.chars().any(|c| c.is_control() || "*?[]".contains(c))
                || !unique.insert(task)
        })
    {
        return Err("q1_explicit_unique_task_allowlist_required".into());
    }
    Ok(())
}
/// A runtime-local SDK implementation must provide sample timestamps proven in this
/// runtime clock and a measured finite stop. Raw ROS receipt time is insufficient.
pub trait Q1Sdk {
    fn exclusive_control_verified(&self) -> bool;
    fn sample(&mut self, now: u64) -> Result<Q1MotorState, String>;
    fn publish_slots(
        &mut self,
        slots: &[Q1Slot; 22],
        deadline_ns: u64,
        clock: &RuntimeClock,
    ) -> Result<(), String>;
    fn measured_protective_exit(
        &mut self,
        profile: &str,
        deadline: u64,
        now: u64,
    ) -> Result<bool, String>;
}
pub struct Q1SdkPublisher<S: Q1Sdk> {
    sdk: S,
    clock: RuntimeClock,
    audit: Option<std::sync::Arc<edge_core::audit::Journal>>,
    last_motor_state: Option<Q1MotorState>,
    last_sampled_at_ns: u64,
    approval: TrustedLocalQ1Approval,
    _ownership: SdkOwnership,
    last_native: Option<[f32; 22]>,
    event_observer: Option<Box<dyn Fn(serde_json::Value) -> Result<(), String>>>,
    trial_window: super::supervised_trial::TrialWindow,
}
impl<S: Q1Sdk> Q1SdkPublisher<S> {
    /// Observe already audited SDK events for display; never grants authority.
    pub fn with_event_observer(
        mut self,
        observer: impl Fn(serde_json::Value) -> Result<(), String> + 'static,
    ) -> Self {
        self.event_observer = Some(Box::new(observer));
        self
    }
    pub fn with_clock(mut self, clock: RuntimeClock) -> Self {
        self.clock = clock;
        self
    }
    fn audit_event(
        &self,
        event: &str,
        at: u64,
        target: Option<&Target>,
        detail: serde_json::Value,
    ) -> Result<(), String> {
        let important = !matches!(
            event,
            "sample_return" | "publication_sample_return" | "publish_attempt" | "publish_return"
        ) || ["error", "sdk_error"]
            .iter()
            .any(|key| detail.get(key).is_some_and(|v| !v.is_null()))
            || detail["late"] == true;
        let audit = self.audit.as_ref().ok_or("physical_q1_audit_required")?;
        if !important && audit.is_info_only() && event != "publish_return" {
            return audit.check();
        }
        let value = serde_json::json!({"version":3,"component":"q1_sdk","event":event,"at_ns":at,"target":target,"last_measured_motor_state":if important || event=="publication_sample_return"{self.last_motor_state.as_ref()}else{None},"motor_state_sequence":self.last_motor_state.as_ref().map(|s|s.sequence),"detail":detail});
        if important {
            audit.record_critical(value.clone())?;
        } else {
            audit.record(value.clone())?;
        }
        if let Some(observer) = &self.event_observer {
            observer(value)?;
        }
        Ok(())
    }
    /// Acquire ownership before creating any SDK publisher. The ROS factory below
    /// enforces this order. Generic embeddings must pass their already-held token.
    pub fn new(
        sdk: S,
        approval: TrustedLocalQ1Approval,
        ownership: SdkOwnership,
    ) -> Result<Self, String> {
        validate_allowed_task_ids(&approval.allowed_task_ids)?;
        if !sdk.exclusive_control_verified() {
            return Err("q1_vendor_mc_or_other_publisher_not_excluded".into());
        }
        Ok(Self {
            sdk,
            clock: std::sync::Arc::new(edge_core::execution_wire::monotonic_ns),
            audit: None,
            last_motor_state: None,
            last_sampled_at_ns: 0,
            approval,
            _ownership: ownership,
            last_native: None,
            event_observer: None,
            trial_window: super::supervised_trial::TrialWindow::default(),
        })
    }
}
impl<S: Q1Sdk> Publisher for Q1SdkPublisher<S> {
    fn control_deadline_ns(&self) -> Option<u64> {
        self.approval
            .profile
            .supervised_standing_trial
            .as_ref()
            .and_then(|t| self.trial_window.deadline(t))
    }
    fn stop_confirmation_basis(&self) -> StopConfirmationBasis {
        if self.approval.profile.supervised_standing_trial.is_some() {
            if self.trial_window.started() {
                StopConfirmationBasis::SdkPublicationCompatibility
            } else {
                StopConfirmationBasis::NoPublication
            }
        } else {
            StopConfirmationBasis::VerifiedMeasurement
        }
    }
    fn execution_diagnostics(&self, now: u64) -> Option<serde_json::Value> {
        let p = &self.approval.profile;
        let mut blockers = Vec::<String>::new();
        let mut over_temperature = Vec::new();
        if now >= self.approval.qualification.valid_until_ns {
            blockers.push("local_qualification_expired".into());
        }
        match &self.last_motor_state {
            Some(s) => {
                if let Err(e) = p.validate_state(s, now) {
                    blockers.push(e);
                }
                if s.sequence != 0 && now.checked_sub(s.observed_at_ns)
                    .is_some_and(|age| age < p.max_observation_age_ns)
                {
                    for (joint, reading) in edge_core::compat::q1::hardware::NAMES.iter().zip(s.temperature) {
                        if reading.is_finite() && reading > p.max_temperature {
                            over_temperature.push(serde_json::json!({
                                "joint": joint, "reading_raw": reading, "limit_raw": p.max_temperature,
                            }));
                        }
                    }
                }
            }
            None => blockers.push("native_robot_observation_unavailable".into()),
        }
        if !self.sdk.exclusive_control_verified() {
            blockers.push("exclusive_sdk_owner_unverified".into());
        }
        let scope = if let Some(t) = &p.supervised_standing_trial {
            if let Err(e) = self.trial_window.available(t, now) {
                blockers.push(e);
            }
            if t.hoisted_sdk {
                serde_json::json!({"kind":if p.operational_service(){"operational_sdk"}else{"hoisted_sdk"},"allowed_task_ids":self.approval.allowed_task_ids,
                "measurement_time_verified":false,"hardware_watchdog_verified":false,"imu_installation_verified":false,
                "timestamp_basis":"sdk_publication","imu_basis":"legacy_assumed_identity","stop_confirmation_basis":self.stop_confirmation_basis(),
                "lower":p.lower_motor,"upper":p.upper_motor,"prepare_velocity_rad_s":0.08,"prepare_seconds":20.})
            } else {
                serde_json::json!({"kind":"supervised_standing_trial","allowed_task_ids":[super::supervised_trial::TASK],"measurement_time_verified":false,"hardware_watchdog_verified":false,"imu_installation_verified":false,
                "timestamp_basis":"sdk_publication","imu_basis":"legacy_assumed_identity","max_episode_ns":t.max_episode_ns.to_string(),"max_entry_error_rad":t.max_entry_error_rad,"max_target_velocity_rad_s":t.max_target_velocity_rad_s,
                "owner_window_started":self.trial_window.started(),"owner_window_closed":self.trial_window.available(t,now).is_err(),"owner_deadline_ns":self.trial_window.deadline(t).map(|n|n.to_string()),"stop_confirmation_basis":self.stop_confirmation_basis()})
            }
        } else {
            serde_json::json!({"kind":"physical_qualified","stop_confirmation_basis":"verified_measurement"})
        };
        Some(
            serde_json::json!({"hardware_profile":p.hardware_profile,"execution_scope":scope,"inference_timing":"sequential","blockers":blockers,"temperature_limit_raw":p.max_temperature,"over_temperature":over_temperature,"authority":{"owner":"q1_sdk_execution_v3","factory_mc_writable":false,"model_writable":blockers.is_empty(),"model_blockers":blockers,"fault":null}}),
        )
    }
    fn attach_audit(&mut self, audit: std::sync::Arc<edge_core::audit::Journal>) {
        self.audit = Some(audit);
    }
    fn is_physical(&self) -> bool {
        true
    }

    fn validate_binding(&self, binding: &Binding, now: u64) -> Result<(), String> {
        self.approval.for_mode(binding.mode).validate_binding(binding, now)?;
        if let Some(t) = &self.approval.profile.supervised_standing_trial {
            self.trial_window.available(t, now)?;
        }
        Ok(())
    }
    fn alternate_qualification(&self, now: u64) -> Option<Qualification> {
        self.approval.human_h1.as_ref()
            .filter(|approval| now < approval.qualification.valid_until_ns)
            .map(|approval| approval.qualification())
    }
    fn observe(&mut self, session: &str, _now: u64) -> Result<Observation, String> {
        let started = (self.clock)();
        let sampled = self.sdk.sample(started);
        let now = (self.clock)();
        if let Ok(s) = &sampled {
            self.last_motor_state = Some(s.clone());
            self.last_sampled_at_ns = now;
        }
        self.audit_event(
            "sample_return",
            now,
            None,
            serde_json::json!({"started_ns":started,"elapsed_ns":now.saturating_sub(started),"error":sampled.as_ref().err()}),
        )?;
        let s = sampled?;
        let p = &self.approval.profile;
        if now<started {return Err("q1_sdk_clock_regression".into());}
        let checked_at = (self.clock)();
        if let Err(error) = p.validate_state(&s, checked_at) {
            if let Some(debug) = self.audit.as_ref().and_then(|a| a.debug()) {
                let row = serde_json::json!({"event":"guard_violation","check_stage":"observe",
                    "checked_at_runtime_ns":checked_at,"sdk_sample_sequence":s.sequence,
                    "sdk_sample":s,"error":error,"violations":p.guard_details(&s, &s.motor_position, None, 1., &error)});
                debug.record(move || std::sync::Arc::new(row));
            }
            return Err(error);
        }
        Ok(Observation {
            runtime_session: session.into(),
            sequence: s.sequence,
            observed_at_ns: s.observed_at_ns,
            source: SourceKind::Native,
            valid: true,
            q: std::array::from_fn(|i| p.direction[i] * (s.motor_position[i] - p.encoder_zero[i])),
            qd: std::array::from_fn(|i| p.direction[i] * s.motor_velocity[i]),
            gyro: s.gyro_pelvis,
            pelvis_quaternion: s.pelvis_quaternion,
            linear_acceleration: Some(s.linear_acceleration_pelvis),
            motor_effort: Some(s.motor_effort),
            world_odometry: s.world_odometry,
        })
    }
    fn publish(
        &mut self,
        target: &Target,
        _now: u64,
        _deadline_ns: u64,
    ) -> Result<[f32; 22], String> {
        let started = (self.clock)();
        self.validate_binding(&target.binding, started)?;
        target.validate()?;
        let mut deadline=self.approval.for_mode(target.binding.mode).qualification.valid_until_ns;
        if let Some(owner_deadline)=self.control_deadline_ns(){deadline=deadline.min(owner_deadline);}
        if started>=deadline{return Err("q1_task_qualification_expired".into());}
        if target.deadlines.generated_at_ns>started{return Err("q1_target_clock_invalid".into());}
        if !self.sdk.exclusive_control_verified() {
            return Err("q1_exclusive_sdk_ownership_lost".into());
        }
        self.audit
            .as_ref()
            .ok_or("physical_q1_audit_required")?
            .check()?;
        // Reuse a freshly observed state (< 4 ms old) to avoid redundant ROS2 spin_once
        // within the same control cycle; otherwise sample synchronously as before.
        let (state, sampled) = if let Some(cached) = self.last_motor_state.as_ref().filter(|s| {
            s.sequence != 0
                && self.last_sampled_at_ns != 0
                && started >= self.last_sampled_at_ns
                && started.saturating_sub(self.last_sampled_at_ns) < 4_000_000
                && started
                    .checked_sub(s.observed_at_ns)
                    .is_some_and(|age| age < self.approval.profile.max_observation_age_ns)
        }) {
            (Ok(cached.clone()), started)
        } else {
            let s = self.sdk.sample(started);
            let t = (self.clock)();
            if let Ok(ok_state) = &s {
                self.last_motor_state = Some(ok_state.clone());
                self.last_sampled_at_ns = t;
            }
            (s, t)
        };
        self.audit_event(
            "publication_sample_return",
            sampled,
            Some(target),
            serde_json::json!({"started_ns":started,"error":state.as_ref().err()}),
        )?;
        let state = state?;
        if sampled<started {return Err("q1_sdk_clock_regression".into());}
        let gain_scale = if let Some(trial) = &self.approval.profile.supervised_standing_trial {
            self.trial_window.prepare(trial, target, &state, sampled)?
        } else {
            1.
        };
        let debug = self.audit.as_ref().and_then(|audit| audit.debug());
        let mut stages = debug.is_some().then(|| [TargetStages::default(); 22]);
        let applied = if self.approval.profile.hoisted_sdk() {
            self.approval.profile.supported_target(
                &target.native_target,
                &state,
                self.last_native.as_ref(), stages.as_mut(),
            )
        } else {
            target.native_target
        };
        let slots = self.approval.profile.pack_scaled(
            &applied,
            &state,
            self.last_native.as_ref(),
            sampled,
            gain_scale,
        );
        if let Some(debug) = debug {
            let bound_target = target.clone();
            let exact_state = state.clone();
            let correction = self.approval.profile.tracking_correction(&state);
            let previous = self.last_native;
            let axis_details = slots.as_ref().err().map(|error|
                self.approval.profile.guard_details(&state, &applied, previous.as_ref(), gain_scale, error));
            let error = slots.as_ref().err().cloned();
            debug.record(move || std::sync::Arc::new(serde_json::json!({
                "event":if error.is_some() {"guard_violation"} else {"target_transform"},
                "check_stage":"pack", "sampled_at_runtime_ns":sampled,
                "target":bound_target,"sdk_sample_sequence":exact_state.sequence,"sdk_sample":exact_state,
                "previous_published_rad":previous,"effective_tracking_correction_rad":correction,
                "stages":stages,"final_native_rad":applied,"gain_scale":gain_scale,
                "error":error,"violations":axis_details
            })));
        }
        if let Err(error) = &slots {
            self.audit_event(
                "protection_rejected",
                sampled,
                Some(target),
                serde_json::json!({"error":error}),
            )?;
        }
        let slots = slots?;
        let sending = (self.clock)();
        if sending < sampled || sending >= deadline {
            return Err("q1_qualification_or_clock_invalid_before_handoff".into());
        }
        self.audit_event(
            "publish_attempt",
            sending,
            Some(target),
            serde_json::json!({"effective_deadline_ns":deadline,"motor_slots":slots}),
        )?;
        let sending = (self.clock)();
        if sending >= deadline {
            self.audit_event("handoff_rejected",sending,Some(target),serde_json::json!({"effective_deadline_ns":deadline,"reason":"deadline_expired_during_prepublication_work"}))?;
            return Err("q1_deadline_expired_before_sdk_handoff".into());
        }
        if self.approval.profile.supervised_standing_trial.is_some() {
            self.trial_window.handoff(target, &state, sending);
        }
        let sent = self.sdk.publish_slots(&slots, deadline, &self.clock);
        let finished = (self.clock)();
        self.audit_event("publish_return",finished,Some(target),serde_json::json!({"effective_deadline_ns":deadline,"commanded_native":if sent.is_ok(){Some(applied)}else{None},"motor_slots":slots,"sdk_error":sent.as_ref().err(),"late":finished>=deadline,"sdk_elapsed_ns":finished.saturating_sub(sending)}))?;
        sent?;
        let returning = (self.clock)();
        if returning<finished || finished<sending {return Err("q1_sdk_clock_regression".into());}
        self.last_native = Some(applied);
        Ok(applied)
    }
    fn protective_exit(&mut self, profile: &str, deadline: u64, _now: u64) -> Result<bool, String> {
        let entered = (self.clock)();
        if profile != self.approval.profile.stop_profile || entered >= deadline {
            return Err("q1_stop_profile_or_deadline_invalid".into());
        }
        if self.approval.profile.supervised_standing_trial.is_some() && !self.trial_window.started()
        {
            self.audit_event(
                "trial_cancelled_without_sdk_handoff",
                entered,
                None,
                serde_json::json!({"confirmation_basis":"no_publication","device_reported":false}),
            )?;
            return Ok(true);
        }
        if !self.sdk.exclusive_control_verified() {
            return Err("q1_stop_ownership_lost".into());
        }
        let before_audit = (self.clock)();
        if before_audit < entered || before_audit >= deadline {
            return Err("q1_stop_expired_during_ownership_check".into());
        }
        let _ = self.audit_event(
            "stop_attempt",
            before_audit,
            None,
            serde_json::json!({"profile":profile,"deadline_ns":deadline}),
        );
        // A stop routine already in progress may need further cycles, but a new
        // invocation cannot start with an expired finite qualification deadline.
        let started = (self.clock)();
        if started < before_audit || started >= deadline {
            return Err("q1_stop_deadline_expired_before_sdk_handoff".into());
        }
        let stopped = self
            .sdk
            .measured_protective_exit(profile, deadline, started);
        let finished = (self.clock)();
        let basis = self.stop_confirmation_basis();
        let logged=self.audit_event("stop_return",finished,None,serde_json::json!({"profile":profile,"deadline_ns":deadline,"observed_stopped":stopped.as_ref().ok(),"confirmation_basis":basis,"measured_stopped":if basis==StopConfirmationBasis::VerifiedMeasurement {stopped.as_ref().ok()}else{None},"error":stopped.as_ref().err(),"late":finished>=deadline}));
        let returning = (self.clock)();
        if returning < finished || returning >= deadline || finished >= deadline {
            return Err("q1_stop_confirmation_deadline_expired".into());
        }
        let stopped = stopped?;
        logged?;
        if stopped {
            self.last_native = None;
            self.trial_window.retire();
        }
        Ok(stopped)
    }
}

#[cfg(feature = "ros2")]
pub mod ros {
    //! Concrete ROS message hookup. Trusted local sensor/finite-stop callbacks are
    //! supplied by the one runtime owner; this never creates another sensor SDK.
    use super::*;
    use edge_core::compat::q1::hardware::NAMES;
    use r2r::{aimdk_msgs::msg, QosProfile};
    pub struct RosCommandSink {
        publisher: r2r::Publisher<msg::JointCommandArray>,
        sequence: u32,
        last_stamp_ns: u64,
    }
    pub struct RosQ1Sdk<S, E, X> {
        sink: RosCommandSink,
        sample: S,
        exit: E,
        exclusive: X,
    }
    impl<S, E, X> Q1Sdk for RosQ1Sdk<S, E, X>
    where
        S: FnMut(u64) -> Result<Q1MotorState, String>,
        E: FnMut(&mut RosCommandSink, &str, u64, u64) -> Result<bool, String>,
        X: Fn() -> bool,
    {
        fn exclusive_control_verified(&self) -> bool {
            (self.exclusive)()
        }
        fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
            (self.sample)(now)
        }
        fn publish_slots(
            &mut self,
            slots: &[Q1Slot; 22],
            deadline_ns: u64,
            clock: &RuntimeClock,
        ) -> Result<(), String> {
            self.sink
                .publish_slots_with_clock(slots, deadline_ns, clock)
        }
        fn measured_protective_exit(&mut self, p: &str, d: u64, n: u64) -> Result<bool, String> {
            (self.exit)(&mut self.sink, p, d, n)
        }
    }
    impl RosCommandSink {
        pub fn publish_slots_before(
            &mut self,
            slots: &[Q1Slot; 22],
            deadline_ns: u64,
        ) -> Result<(), String> {
            let clock: RuntimeClock = std::sync::Arc::new(edge_core::execution_wire::monotonic_ns);
            self.publish_slots_with_clock(slots, deadline_ns, &clock)
        }
        fn publish_slots_with_clock(
            &mut self,
            slots: &[Q1Slot; 22],
            deadline_ns: u64,
            clock: &RuntimeClock,
        ) -> Result<(), String> {
            self.sequence = self
                .sequence
                .checked_add(1)
                .ok_or("q1_ros_sequence_exhausted")?;
            let mut packet = msg::JointCommandArray {
                joints: slots
                    .iter()
                    .map(|s| msg::JointCommand {
                        name: NAMES[s.native_index].into(),
                        position: s.position,
                        velocity: 0.,
                        effort: 0.,
                        stiffness: s.stiffness,
                        damping: s.damping,
                        ..Default::default()
                    })
                    .collect(),
                ..Default::default()
            };
            let wall = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_err(|e| e.to_string())?
                .as_nanos() as u64;
            self.last_stamp_ns = wall.max(
                self.last_stamp_ns
                    .checked_add(1)
                    .ok_or("q1_ros_timestamp_overflow")?,
            );
            packet.header.sequence = self.sequence;
            packet.header.stamp = r2r::builtin_interfaces::msg::Time {
                sec: (self.last_stamp_ns / 1_000_000_000) as i32,
                nanosec: (self.last_stamp_ns % 1_000_000_000) as u32,
            };
            if clock() >= deadline_ns {
                return Err("q1_ros_deadline_expired_before_publish".into());
            }
            self.publisher.publish(&packet).map_err(|e| e.to_string())
        }
    }
    pub fn connect<S, E, X>(
        node: &mut r2r::Node,
        command_topic: &str,
        approval: TrustedLocalQ1Approval,
        sample: S,
        exit: E,
        exclusive: X,
    ) -> Result<Q1SdkPublisher<RosQ1Sdk<S, E, X>>, String>
    where
        S: FnMut(u64) -> Result<Q1MotorState, String>,
        E: FnMut(&mut RosCommandSink, &str, u64, u64) -> Result<bool, String>,
        X: Fn() -> bool,
    {
        if !exclusive() {
            return Err("q1_exclusive_takeover_not_verified".into());
        }
        let ownership = SdkOwnership::acquire(Path::new(crate::sdk_ownership::Q1_SDK_LOCK))?;
        let publisher = node
            .create_publisher::<msg::JointCommandArray>(
                command_topic,
                QosProfile {
                    depth: 1,
                    ..QosProfile::sensor_data()
                },
            )
            .map_err(|e| e.to_string())?;
        Q1SdkPublisher::new(
            RosQ1Sdk {
                sink: RosCommandSink {
                    publisher,
                    sequence: 0,
                    last_stamp_ns: 0,
                },
                sample,
                exit,
                exclusive,
            },
            approval,
            ownership,
        )
    }
}

#[cfg(test)]
mod qualification_tests {
    use super::*;
    use crate::execution_v3::ChannelRuntime;
    use edge_core::execution_wire::Request;
    use std::sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    };
    fn binding(task: &str) -> Binding {
        Binding {
            robot_id: "q1".into(),
            hardware_profile: "hw".into(),
            model_package: "model".into(),
            runtime_session: "fixture-boot".into(),
            control_epoch: 1,
            task_id: task.into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        }
    }
    fn approval() -> TrustedLocalQ1Approval {
        let profile = Q1HardwareProfile {
            supervised_standing_trial: None,
            hardware_profile: "hw".into(),
            validation_id: "test-fixture-only".into(),
            stop_profile: "fixture-stop".into(),
            direction: [1.; 22],
            encoder_zero: [0.; 22],
            lower_motor: [-2.; 22],
            upper_motor: [2.; 22],
            kp: [10.; 22],
            kd: [1.; 22],
            max_effort: [10.; 22],
            max_velocity: [5.; 22],
            max_step_rad: 0.1,
            max_tracking_error_rad: 0.5,
            max_tilt_rad: 0.5,
            max_temperature: 70.,
            max_observation_age_ns: 1000,
                        sdk_nonblocking_verified: true,
            hardware_watchdog_verified: true,
        };
        let qualification = Qualification {
            robot_id: "q1".into(),
            hardware_profile: "hw".into(),
            model_package: "model".into(),
            mode: Mode::Motion,
            validation_id: profile.validation_id.clone(),
            stop_profile: profile.stop_profile.clone(),
            valid_until_ns: 10_000,
            max_target_age_ns: 1000,
            max_observation_age_ns: 1000,
            max_source_age_ns: 1000,
            max_operator_lease_ns: 2000,
            protective_exit_ns: 1000,
            lower: [-1.; 22],
            upper: [1.; 22],
            max_command_delta: [0.; 22],
        };
        TrustedLocalQ1Approval {
            profile,
            qualification,
            allowed_task_ids: vec!["SEED_chaines_180".into()],
            human_h1: None,
        }
    }
    struct CountedSdk {
        publishes: Arc<AtomicUsize>,
        sequence: u64,
    }
    impl Q1Sdk for CountedSdk {
        fn exclusive_control_verified(&self) -> bool {
            true
        }
        fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
            self.sequence += 1;
            Ok(Q1MotorState {
                sequence: self.sequence,
                observed_at_ns: now,
                sample_time_verified: true,
                motor_position: [0.; 22],
                motor_velocity: [0.; 22],
                motor_effort: [0.; 22],
                temperature: [20.; 22],
                gyro_pelvis: [0.; 3],
                linear_acceleration_pelvis: [0., 0., 9.80665],
                pelvis_quaternion: [1., 0., 0., 0.],
                world_odometry: None,
            })
        }
        fn publish_slots(
            &mut self,
            _slots: &[Q1Slot; 22],
            _deadline: u64,
            _clock: &RuntimeClock,
        ) -> Result<(), String> {
            self.publishes.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }
        fn measured_protective_exit(&mut self, _p: &str, _d: u64, _n: u64) -> Result<bool, String> {
            Ok(true)
        }
    }
    fn target(task: &str) -> Target {
        Target {
            version: VERSION,
            binding: binding(task),
            sequence: 1,
            observation_sequence: 1,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: 110,
                target_expires_ns: 500,
                observation_expires_ns: 600,
                operator_expires_ns: 1000,
                source_expires_ns: None,
            },
            native_target: [0.05; 22],
            policy_action: [0.2; 29],
            moving: true,
        }
    }
    #[test]
    fn unknown_clip_is_rejected_before_any_sdk_topic_publication() {
        let published = Arc::new(AtomicUsize::new(0));
        let p = std::env::temp_dir().join(format!(
            "q1-clip-qualification-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let ownership = SdkOwnership::acquire(&p).unwrap();
        let clock = Arc::new(std::sync::atomic::AtomicU64::new(100));
        let read = clock.clone();
        let mut publisher = Q1SdkPublisher::new(
            CountedSdk {
                publishes: published.clone(),
                sequence: 0,
            },
            approval(),
            ownership,
        )
        .unwrap()
        .with_clock(Arc::new(move || read.load(Ordering::SeqCst)));
        assert!(publisher
            .validate_binding(&binding("unqualified_clip"), 100)
            .is_err());
        assert!(publisher
            .publish(&target("unqualified_clip"), 110, 500)
            .is_err());
        assert_eq!(published.load(Ordering::Relaxed), 0);
        clock.store(110, Ordering::SeqCst);
        assert_eq!(
            publisher
                .publish(&target("SEED_chaines_180"), 110, 500)
                .unwrap_err(),
            "physical_q1_audit_required"
        );
        assert_eq!(published.load(Ordering::Relaxed), 0);
        clock.store(100, Ordering::SeqCst);
        let q = publisher.approval.qualification();
        let audit_path = std::env::temp_dir().join(format!(
            "q1-clip-audit-{}-{}.jsonl",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        let read = clock.clone();
        let mut runtime = ChannelRuntime::new("fixture-boot", publisher, Some(q), None)
            .unwrap()
            .with_clock(Arc::new(move || read.load(Ordering::SeqCst)))
            .with_audit(audit.clone());
        assert!(runtime
            .handle(
                Request::Prepare {
                    binding: binding("unqualified_clip")
                },
                100
            )
            .error
            .is_some());
        assert_eq!(published.load(Ordering::Relaxed), 0);
        let selected = binding("SEED_chaines_180");
        assert!(runtime
            .handle(
                Request::Prepare {
                    binding: selected.clone()
                },
                100
            )
            .error
            .is_none());
        clock.store(105, Ordering::SeqCst);
        assert!(runtime
            .handle(
                Request::Permit {
                    binding: selected,
                    operator_expires_ns: 1000,
                    human: None
                },
                105
            )
            .error
            .is_none());
        clock.store(110, Ordering::SeqCst);
        let r = runtime.handle(
            Request::Target {
                target: target("SEED_chaines_180"),
            },
            110,
        );
        assert!(r.error.is_none());
        let receipt = r.receipt.unwrap();
        assert_eq!(receipt.stage, ReceiptStage::SdkPublished);
        assert_eq!(receipt.binding.task_id, "SEED_chaines_180");
        assert_eq!(published.load(Ordering::Relaxed), 1);
        drop(runtime);
        drop(audit);
        let _ = std::fs::remove_file(audit_path);
        let _ = std::fs::remove_file(p);
    }
    #[test]
    fn sampling_lag_does_not_cancel_a_sequential_target() {
        use std::sync::atomic::AtomicU64;
        struct DelayedSample {
            clock: Arc<AtomicU64>,
            published: Arc<AtomicUsize>,
        }
        impl Q1Sdk for DelayedSample {
            fn exclusive_control_verified(&self) -> bool {
                true
            }
            fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
                self.clock.store(600, Ordering::SeqCst);
                Ok(Q1MotorState {
                    sequence: 1,
                    observed_at_ns: now,
                    sample_time_verified: true,
                    motor_position: [0.; 22],
                    motor_velocity: [0.; 22],
                    motor_effort: [0.; 22],
                    temperature: [20.; 22],
                    gyro_pelvis: [0.; 3],
                    linear_acceleration_pelvis: [0., 0., 9.80665],
                    pelvis_quaternion: [1., 0., 0., 0.],
                    world_odometry: None,
                })
            }
            fn publish_slots(
                &mut self,
                _slots: &[Q1Slot; 22],
                _deadline: u64,
                _clock: &RuntimeClock,
            ) -> Result<(), String> {
                self.published.fetch_add(1, Ordering::SeqCst);
                Ok(())
            }
            fn measured_protective_exit(
                &mut self,
                _p: &str,
                _d: u64,
                _n: u64,
            ) -> Result<bool, String> {
                Ok(true)
            }
        }
        let clock = Arc::new(AtomicU64::new(110));
        let time = clock.clone();
        let published = Arc::new(AtomicUsize::new(0));
        let path = std::env::temp_dir().join(format!(
            "q1-publish-deadline-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let mut publisher = Q1SdkPublisher::new(
            DelayedSample {
                clock,
                published: published.clone(),
            },
            approval(),
            SdkOwnership::acquire(&path).unwrap(),
        )
        .unwrap()
        .with_clock(Arc::new(move || time.load(Ordering::SeqCst)));
        let audit_path = std::env::temp_dir().join(format!(
            "q1-delay-audit-{}-{}.jsonl",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        publisher.attach_audit(audit.clone());
        assert!(publisher
            .publish(&target("SEED_chaines_180"), 110, 500)
            .is_ok());
        assert_eq!(published.load(Ordering::SeqCst), 1);
        drop(publisher);
        drop(audit);
        let _ = std::fs::remove_file(audit_path);
        let _ = std::fs::remove_file(path);
    }
    #[test]
    fn audit_lag_does_not_create_a_frame_deadline() {
        let published = Arc::new(AtomicUsize::new(0));
        let reads = Arc::new(AtomicUsize::new(0));
        let clock = reads.clone();
        let path = std::env::temp_dir().join(format!(
            "q1-handoff-clock-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit_path = path.with_extension("jsonl");
        let journal = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        let mut publisher = Q1SdkPublisher::new(
            CountedSdk {
                publishes: published.clone(),
                sequence: 0,
            },
            approval(),
            SdkOwnership::acquire(&path).unwrap(),
        )
        .unwrap()
        .with_clock(Arc::new(move || {
            if clock.fetch_add(1, Ordering::SeqCst) < 3 {
                110
            } else {
                600
            }
        }));
        publisher.attach_audit(journal.clone());
        assert!(publisher
            .publish(&target("SEED_chaines_180"), 110, 500)
            .is_ok());
        assert_eq!(published.load(Ordering::SeqCst), 1);
        drop(publisher);
        drop(journal);
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(audit_path);
    }
    #[test]
    fn slow_sdk_completion_is_successful_and_journals_actual_elapsed_time() {
        use std::sync::atomic::AtomicU64;
        struct LateWrite {
            sdk: CountedSdk,
            clock: Arc<AtomicU64>,
        }
        impl Q1Sdk for LateWrite {
            fn exclusive_control_verified(&self) -> bool {
                true
            }
            fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
                self.sdk.sample(now)
            }
            fn publish_slots(
                &mut self,
                slots: &[Q1Slot; 22],
                deadline: u64,
                clock: &RuntimeClock,
            ) -> Result<(), String> {
                self.sdk.publish_slots(slots, deadline, clock)?;
                self.clock.store(600, Ordering::SeqCst);
                Ok(())
            }
            fn measured_protective_exit(
                &mut self,
                _p: &str,
                _d: u64,
                _n: u64,
            ) -> Result<bool, String> {
                Ok(true)
            }
        }
        let published = Arc::new(AtomicUsize::new(0));
        let time = Arc::new(AtomicU64::new(110));
        let read = time.clone();
        let path = std::env::temp_dir().join(format!(
            "q1-late-side-effect-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit_path = path.with_extension("jsonl");
        let journal = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        let mut publisher = Q1SdkPublisher::new(
            LateWrite {
                sdk: CountedSdk {
                    publishes: published.clone(),
                    sequence: 0,
                },
                clock: time,
            },
            approval(),
            SdkOwnership::acquire(&path).unwrap(),
        )
        .unwrap()
        .with_clock(Arc::new(move || read.load(Ordering::SeqCst)));
        publisher.attach_audit(journal.clone());
        assert!(publisher
            .publish(&target("SEED_chaines_180"), 110, 500)
            .is_ok());
        assert_eq!(published.load(Ordering::SeqCst), 1);
        drop(publisher);
        drop(journal);
        let rows: Vec<serde_json::Value> = std::fs::read_to_string(&audit_path)
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        assert!(rows.iter().any(|row| row["event"] == "publish_return"
            && row["detail"]["sdk_elapsed_ns"] == 490
            && row["detail"]["commanded_native"][0].as_f64().unwrap_or(0.) > 0.049));
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(audit_path);
    }
    struct ExitSpy {
        base: CountedSdk,
        exits: Arc<AtomicUsize>,
        late_clock: Option<Arc<std::sync::atomic::AtomicU64>>,
    }
    impl Q1Sdk for ExitSpy {
        fn exclusive_control_verified(&self) -> bool {
            true
        }
        fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
            self.base.sample(now)
        }
        fn publish_slots(
            &mut self,
            slots: &[Q1Slot; 22],
            deadline: u64,
            clock: &RuntimeClock,
        ) -> Result<(), String> {
            self.base.publish_slots(slots, deadline, clock)
        }
        fn measured_protective_exit(
            &mut self,
            _profile: &str,
            _deadline: u64,
            _now: u64,
        ) -> Result<bool, String> {
            self.exits.fetch_add(1, Ordering::SeqCst);
            if let Some(clock) = &self.late_clock {
                clock.store(600, Ordering::SeqCst);
            }
            Ok(true)
        }
    }
    #[test]
    fn stop_deadline_is_rechecked_after_pre_exit_audit() {
        let exits = Arc::new(AtomicUsize::new(0));
        let reads = Arc::new(AtomicUsize::new(0));
        let time = reads.clone();
        let path = std::env::temp_dir().join(format!(
            "q1-stop-handoff-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit_path = path.with_extension("jsonl");
        let audit = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        let mut publisher = Q1SdkPublisher::new(
            ExitSpy {
                base: CountedSdk {
                    publishes: Arc::new(AtomicUsize::new(0)),
                    sequence: 0,
                },
                exits: exits.clone(),
                late_clock: None,
            },
            approval(),
            SdkOwnership::acquire(&path).unwrap(),
        )
        .unwrap()
        .with_clock(Arc::new(move || {
            if time.fetch_add(1, Ordering::SeqCst) < 2 {
                110
            } else {
                600
            }
        }));
        publisher.attach_audit(audit.clone());
        assert!(publisher.protective_exit("fixture-stop", 500, 110).is_err());
        assert_eq!(exits.load(Ordering::SeqCst), 0);
        drop(publisher);
        drop(audit);
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(audit_path);
    }
    #[test]
    fn late_stop_callback_is_rejected_by_sdk_wrapper_itself() {
        use std::sync::atomic::AtomicU64;
        let exits = Arc::new(AtomicUsize::new(0));
        let clock = Arc::new(AtomicU64::new(110));
        let read = clock.clone();
        let path = std::env::temp_dir().join(format!(
            "q1-stop-return-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit_path = path.with_extension("jsonl");
        let audit = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        let mut publisher = Q1SdkPublisher::new(
            ExitSpy {
                base: CountedSdk {
                    publishes: Arc::new(AtomicUsize::new(0)),
                    sequence: 0,
                },
                exits: exits.clone(),
                late_clock: Some(clock),
            },
            approval(),
            SdkOwnership::acquire(&path).unwrap(),
        )
        .unwrap()
        .with_clock(Arc::new(move || read.load(Ordering::SeqCst)));
        publisher.attach_audit(audit.clone());
        assert!(publisher.protective_exit("fixture-stop", 500, 110).is_err());
        assert_eq!(exits.load(Ordering::SeqCst), 1);
        drop(publisher);
        drop(audit);
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(audit_path);
    }
    #[test]
    fn sample_freshness_is_validated_before_handoff_work_not_reaged_as_a_frame_deadline() {
        struct OldState(CountedSdk);
        impl Q1Sdk for OldState {
            fn exclusive_control_verified(&self) -> bool {
                true
            }
            fn sample(&mut self, now: u64) -> Result<Q1MotorState, String> {
                let mut state = self.0.sample(now)?;
                state.observed_at_ns = 1;
                Ok(state)
            }
            fn publish_slots(
                &mut self,
                slots: &[Q1Slot; 22],
                deadline: u64,
                clock: &RuntimeClock,
            ) -> Result<(), String> {
                self.0.publish_slots(slots, deadline, clock)
            }
            fn measured_protective_exit(
                &mut self,
                _p: &str,
                _d: u64,
                _n: u64,
            ) -> Result<bool, String> {
                Ok(true)
            }
        }
        let published = Arc::new(AtomicUsize::new(0));
        let reads = Arc::new(AtomicUsize::new(0));
        let time = reads.clone();
        let path = std::env::temp_dir().join(format!(
            "q1-state-expiry-{}-{}.lock",
            std::process::id(),
            rand::random::<u64>()
        ));
        let audit_path = path.with_extension("jsonl");
        let audit = Arc::new(edge_core::audit::Journal::open(&audit_path, 1_000_000).unwrap());
        let mut qualification = approval();
        qualification.profile.max_observation_age_ns = 150;
        qualification.qualification.max_observation_age_ns = 150;
        let mut publisher = Q1SdkPublisher::new(
            OldState(CountedSdk {
                publishes: published.clone(),
                sequence: 0,
            }),
            qualification,
            SdkOwnership::acquire(&path).unwrap(),
        )
        .unwrap()
        .with_clock(Arc::new(move || {
            if time.fetch_add(1, Ordering::SeqCst) < 3 {
                110
            } else {
                160
            }
        }));
        publisher.attach_audit(audit.clone());
        assert!(publisher
            .publish(&target("SEED_chaines_180"), 110, 500)
            .is_ok());
        assert_eq!(published.load(Ordering::SeqCst), 1);
        drop(publisher);
        drop(audit);
        let _ = std::fs::remove_file(path);
        let _ = std::fs::remove_file(audit_path);
    }
    #[test]
    fn approval_evidence_covers_runtime_and_finite_exit_without_second_rounding() {
        // At 10.9s only 0.1s remains until the evidence's integer Unix expiry.
        assert!(check_evidence_horizon(10_900_000_000, 11, 90_000_000, 20_000_000).is_err());
        assert!(check_evidence_horizon(10_900_000_000, 11, 50_000_000, 40_000_000).is_ok());
        assert!(check_evidence_horizon(11_000_000_000, 11, 1, 1).is_err());
        assert!(check_evidence_horizon(0, u64::MAX, u64::MAX, 1).is_err());
    }
    #[test]
    fn physical_task_allowlist_is_explicit_and_has_no_wildcards() {
        assert!(validate_allowed_task_ids(&[]).is_err());
        for invalid in ["*", "SEED_*", "?", "[]", ""] {
            assert!(validate_allowed_task_ids(&[invalid.into()]).is_err());
        }
        assert!(validate_allowed_task_ids(&["clip".into(), "clip".into()]).is_err());
        assert!(validate_allowed_task_ids(&["SEED_chaines_180".into(), "human_h1".into()]).is_ok());
    }
}

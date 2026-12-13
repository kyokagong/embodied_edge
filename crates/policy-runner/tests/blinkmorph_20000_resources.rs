#![cfg(feature = "supermimic")]
//! Supplied 20000 resources only; no network, publisher or device commands.
use edge_core::{execution::SourceKind, execution_wire::Observation};
use policy_runner::adapters::blinkmorph::{
    model::{Input, Mode, Model},
    package::Package,
    reference,
    split,
    standing::{EntryKind, StandingPlan},
};
use policy_runner::blinkmorph_features::{ObservationHistory, RobotProfile};
use std::path::{Path, PathBuf};

fn repository() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn package() -> Package {
    let root = repository().join("resources/policies/q1/blinkmorph/q1-blinkmorph-20000-9482b60e0ed60743/bundle");
    Package::load(&root, "q1").unwrap()
}
#[test]
#[ignore = "requires supplied 20000 bundle; software-only resource verification"]
fn latest_half_squat_window_and_natural_standing_are_bound_to_20000() {
    let p = package();
    assert_eq!(p.metadata["iteration"], 20000);
    let profile = RobotProfile::from_json(&p.metadata).unwrap();
    let (window, seated) = reference::load_standing_windows(&p).unwrap().unwrap();
    let seated = seated.unwrap();
    assert_eq!((seated.start_frame, seated.stand_frame, seated.hold_end_frame), (215, 374, 374));
    assert_eq!(seated.clip.frames[374].q, window.clip.frames[152].q);
    assert_eq!((window.start_frame, window.stand_frame, window.hold_end_frame), (100, 152, 152));
    assert!(window.case_id.contains("/20000/"));
    StandingPlan::with_seated(&profile, window, Some(seated)).unwrap();
    let clips = reference::load(&p).unwrap();
    assert_eq!(clips.len(), 6);
    assert!(clips.iter().all(|c| !c.name.starts_with("seed_flip") && !c.name.starts_with("fallAndGetUp")));
}

#[test]
#[ignore = "requires supplied 20000 graphs and ORT_DYLIB_PATH; no device I/O"]
fn normal_seated_pose_can_match_and_continue_inference_into_standing_hold() {
    let p = package();
    let profile = RobotProfile::from_json(&p.metadata).unwrap();
    let (half_squat, seated) = reference::load_standing_windows(&p).unwrap().unwrap();
    let seated = seated.unwrap();
    let endpoint = seated.clip.frames[seated.hold_end_frame].q;
    let seated_frames = seated.start_frame..seated.stand_frame;
    let plan = StandingPlan::with_seated(&profile, half_squat, Some(seated)).unwrap();
    let mut obs = Observation {
        runtime_session: "seated-fixture".into(),
        sequence: 1,
        observed_at_ns: 1,
        source: SourceKind::Synthetic,
        valid: true,
        q: [0.; 22],
        qd: [0.; 22],
        gyro: [0.; 3],
        pelvis_quaternion: [1., 0., 0., 0.],
        linear_acceleration: None,
        motor_effort: None,
        world_odometry: None,
    };
    for hip in [80_f32, 90., 100.] {
        for joint in [0, 6] {
            obs.q[joint] = -hip.to_radians();
        }
        for joint in [3, 9] {
            obs.q[joint] = 90_f32.to_radians();
        }
        let nominal = plan.enter(&profile, &obs, EntryKind::HalfSquat).unwrap();
        let supported = plan.enter_hoisted(&profile, &obs, EntryKind::HalfSquat).unwrap();
        for task in [nominal, supported] {
            assert_eq!(task.status().stage, "recovery");
            assert!(seated_frames.contains(&task.status().reference_frame.unwrap()));
        }
    }
    let mut lying = obs.clone();
    lying.pelvis_quaternion = [0.70710677, 0.70710677, 0., 0.];
    assert!(plan.enter_hoisted(&profile, &lying, EntryKind::HalfSquat).is_err());
    let mut invalid = obs.clone();
    invalid.q[0] = f32::NAN;
    assert!(plan.enter_hoisted(&profile, &invalid, EntryKind::HalfSquat).is_err());

    let manifest = repository().join("resources/policies/q1/blinkmorph-split/20000-q1/manifest.json");
    let config = split::Config { sha256: policy_runner::integrity::hash(&manifest).unwrap(), manifest };
    let mut model = Model::load_split(&p, 2, Some(&config)).unwrap();
    let mut task = plan.enter_hoisted(&profile, &obs, EntryKind::HalfSquat).unwrap();
    let mut history = ObservationHistory::default();
    let mut previous = [0.; 29];
    let mut holding = 0;
    for _ in 0..200 {
        let features = profile.observation(&obs.q, &obs.qd, obs.gyro, obs.pelvis_quaternion, previous).unwrap();
        let goal = task.goal(&profile, &obs).unwrap();
        if task.status().stage == "holding" {
            assert_eq!(goal[..29], endpoint);
            assert!(!task.status().measured_neutral);
            holding += 1;
        }
        let input = Input {
            history: history.push(obs.sequence, features).unwrap().to_vec(),
            motion: goal.to_vec(),
            human: vec![0.; 2160],
            heading: vec![0.; 60],
            points: [false; 24],
            frames: [false; 10],
            heading_valid: false,
        };
        previous = model.infer(&input, Mode::Motion).unwrap();
        assert!(previous.iter().all(|x| x.is_finite()));
        task.published(&profile, &obs).unwrap();
        obs.sequence += 1;
        obs.observed_at_ns += 20_000_000;
    }
    assert!(holding >= 20, "standing reference must continue through hold");
}

#[test]
#[ignore = "requires supplied 20000 bundle; software-only resource verification"]
fn teleop_neutral_uses_the_human_frame_paired_with_natural_standing() {
    let p = package();
    let neutral = reference::load_teleop_neutral(&p).unwrap().unwrap();
    for slot in [0,7,8,20,21] {
        assert!(neutral.positions[slot].iter().all(|x|x.is_finite()));
        assert!((neutral.rotations[slot].iter().map(|x|x*x).sum::<f32>()-1.).abs()<1e-3);
    }
    assert!(neutral.positions[0][2] > 0.7);
    assert!(neutral.positions[7][2].abs()<0.05);
    assert!(neutral.positions[8][2].abs()<0.05);
}

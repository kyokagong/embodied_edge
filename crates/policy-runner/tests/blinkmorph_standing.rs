#![cfg(feature = "supermimic")]
use edge_core::{execution::SourceKind, execution_wire::Observation};
use policy_runner::{
    adapters::blinkmorph::{
        reference::{self, RecoveryWindow},
        standing::{EntryKind, StandingPlan, StandingTask},
    },
    blinkmorph_features::{MotionFrame, RobotProfile},
};

fn fixture() -> (RobotProfile, RecoveryWindow) {
    let root = std::env::var("BLINKMORPH_6000_PACKAGE").expect("BLINKMORPH_6000_PACKAGE");
    let metadata =
        serde_json::from_slice(&std::fs::read(format!("{root}/model/q1/q1.json")).unwrap())
            .unwrap();
    let profile = RobotProfile::from_json(&metadata).unwrap();
    let clip = reference::load_npz(
        std::path::Path::new(&format!("{root}/references/q1/fallAndGetUp1_subject5.npz")),
        "fallAndGetUp1_subject5",
        &profile,
        8411,
    )
    .unwrap();
    (
        profile,
        RecoveryWindow {
            case_id: "q1/half_squat/window-6/frame-8303".into(),
            start_frame: 8303,
            stand_frame: 8344,
            hold_end_frame: 8394,
            clip,
        },
    )
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; geometry only, no robot writes"]

fn normal_and_hoisted_policy_keep_holding_with_reference_error_and_irregular_feedback_intervals() {
    let (profile, window) = fixture();
    let plan = StandingPlan::new(&profile, window).unwrap();
    for hoisted in [false, true] {
        let mut obs = observation(&profile, None);
        obs.q[14] += 0.25;
        obs.qd[14] = 0.31;
        let mut task = if hoisted {
            plan.enter_hoisted(&profile, &obs, EntryKind::Neutral)
        } else {
            plan.enter(&profile, &obs, EntryKind::Neutral)
        }
        .unwrap();
        assert_eq!(task.status().stage, "holding");
        for i in 0..2000 {
            if i == 100 {
                obs.observed_at_ns += 70_000_000;
            }
            publish(&mut task, &profile, &mut obs);
        }
        assert_eq!(task.status().stage, "holding");
        assert!(!task.status().measured_neutral);
        assert!(task.status().reason.is_none());
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; real reference geometry only, no robot writes"]
fn hoisted_entry_selects_closest_reference_without_changing_reference_or_policy_output() {
    let (profile, window) = fixture();
    let first = window.clip.frames[8303].clone();
    let mut actual = observation(&profile, Some(&first));
    // Measured deep-squat shape, feet on the ground. Reference mismatch must
    // not become a second hardware gate in the authorized hoisted mode.
    actual.q = [-1.510149359703064, -0.35290515422821045, -0.5083142518997192, 1.9615468978881836, -0.7804985046386719, -0.08466136455535889, -1.4674242734909058, 0.16766059398651123, 0.34351646900177, 1.8773174285888672, -0.7853822708129883, 0.1267756223678589, 0.030410587787628174, -0.023615717887878418, -0.26074016094207764, 0.12739402055740356, 0.010259747505187988, 1.0705363750457764, -0.29370009899139404, 0.016650855541229248, -0.009649395942687988, 0.9374778270721436];
    actual.pelvis_quaternion = [0.9804776310920715, -0.046129241585731506, 0.17069946229457855, 0.08600902557373047];
    let max_reference_roll = window.clip.frames[8303..=8344].iter().map(|f| {
        let mut q = [0.;22];
        for c in 0..29 { if profile.perm[c]>=0 {q[profile.perm[c] as usize]=(f.q[c]-profile.offset[c])/profile.sign[c];} }
        q[7]
    }).fold(f32::NEG_INFINITY, f32::max);
    let plan = StandingPlan::new(&profile, window).unwrap();
    assert!(plan.enter(&profile, &actual, EntryKind::HalfSquat).is_err());
    let mut task = plan.enter_hoisted(&profile, &actual, EntryKind::HalfSquat).unwrap();
    assert_eq!(task.status().reference_frame, Some(8303));
    let goal = task.goal(&profile, &actual).unwrap();
    assert_eq!(&goal[..29], &first.q);
    let policy_action_native = [0.25;22];
    assert_eq!(task.command_native(&profile, &actual, &policy_action_native).unwrap(), policy_action_native);
    actual.q[7] = max_reference_roll + 0.65;
    assert!(plan.enter_hoisted(&profile, &actual, EntryKind::HalfSquat).is_ok());
    assert!(plan.enter(&profile, &actual, EntryKind::HalfSquat).is_err());
    actual.q[7] = max_reference_roll;
    actual.pelvis_quaternion = [0.70710677,0.70710677,0.,0.];
    assert!(plan.enter_hoisted(&profile, &actual, EntryKind::HalfSquat).is_err());
}

#[test]
#[ignore="requires BLINKMORPH_6000_PACKAGE; geometry/SDK preparation only, no model or hardware"]
fn inherited_hoisted_preparation_starts_from_folded_actual_pose_without_reference_reset(){
    let(profile,window)=fixture();let plan=StandingPlan::new(&profile,window).unwrap();
    let mut obs=observation(&profile,None);
    obs.q[0]=-1.31;obs.q[3]=1.698;obs.q[4]=-0.782;obs.q[6]=-1.223;obs.q[9]=1.679;obs.q[10]=-0.785;
    let mut task=plan.enter(&profile,&obs,EntryKind::HoistedPreparation).unwrap();
    let start=obs.q;let mut previous=start;let mut completed=false;
    for tick in 0..2300 {
        task.goal(&profile,&obs).unwrap();
        let command=task.command_native(&profile,&obs,&[2.;22]).unwrap();
        if tick==0 {assert_eq!(command,start);}
        for i in 0..22 {assert!((command[i]-previous[i]).abs()<=0.08*0.02+1e-5);}
        task.published(&profile,&obs).unwrap();
        if command.iter().zip(&profile.default_joint_pos).all(|(a,b)|(a-b).abs()<1e-5){completed=true;break;}
        previous=command;obs.q=command;next(&mut obs);
    }
    assert!(completed,"legacy SDK preparation must not be rejected by 0.20rad/10s neutral constraints");
}
fn observation(profile: &RobotProfile, frame: Option<&MotionFrame>) -> Observation {
    let mut q: [f32; 22] = profile.default_joint_pos.clone().try_into().unwrap();
    if let Some(frame) = frame {
        for c in 0..29 {
            if profile.perm[c] >= 0 {
                q[profile.perm[c] as usize] = (frame.q[c] - profile.offset[c]) / profile.sign[c];
            }
        }
    }
    Observation {
        runtime_session: "test-runtime".into(),
        sequence: 1,
        observed_at_ns: 1_000_000_000,
        source: SourceKind::Native,
        valid: true,
        q,
        qd: [0.; 22],
        gyro: [0.; 3],
        pelvis_quaternion: frame.map_or([1., 0., 0., 0.], |f| f.pelvis_quaternion),
        linear_acceleration: None,
        motor_effort: None,
        world_odometry: None,
    }
}
fn next(obs: &mut Observation) {
    obs.sequence += 1;
    obs.observed_at_ns += 20_000_000;
}
fn publish(task: &mut StandingTask, profile: &RobotProfile, obs: &mut Observation) -> [f32; 670] {
    let goal = task.goal(profile, obs).unwrap();
    task.published(profile, obs).unwrap();
    next(obs);
    goal
}
fn to_holding(task: &mut StandingTask, profile: &RobotProfile, obs: &mut Observation) {
    for _ in 0..600 {
        if task.status().stage == "holding" {
            return;
        }
        publish(task, profile, obs);
    }
    panic!("neutral transition did not reach holding");
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn same_body_fk_translates_reference_geometry_and_rotates_offsets() {
    let (p, _) = fixture();
    let (pos, quat) = p
        .anchor_pose([1., 2., 0.4], [1., 0., 0., 0.], &p.default_joint_pos)
        .unwrap();
    for (a, b) in pos.into_iter().zip([1.0015, 2., 0.5305]) {
        assert!((a - b).abs() < 1e-6);
    }
    assert_eq!(quat, [1., 0., 0., 0.]);
    let h = std::f32::consts::FRAC_PI_4;
    let (pos, _) = p
        .anchor_pose(
            [1., 2., 0.4],
            [h.cos(), 0., 0., h.sin()],
            &p.default_joint_pos,
        )
        .unwrap();
    assert!((pos[0] - 1.).abs() < 1e-6 && (pos[1] - 2.0015).abs() < 1e-6);
    assert!(p
        .anchor_pose([f32::NAN, 0., 0.], [1., 0., 0., 0.], &p.default_joint_pos)
        .is_err());
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn half_squat_starts_at_selected_absolute_frame_and_only_publication_advances() {
    let (p, w) = fixture();
    let first = w.clip.frames[8303].clone();
    let ninth = w.clip.frames[8312].clone();
    let mut o = observation(&p, Some(&first));
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut t = plan.enter(&p, &o, EntryKind::HalfSquat).unwrap();
    assert_eq!(t.status().reference_frame, Some(8303));
    let g = t.goal(&p, &o).unwrap();
    assert_eq!(&g[..29], &first.q);
    assert_eq!(&g[603..632], &ninth.q);
    assert_eq!(g, t.goal(&p, &o).unwrap());
    assert_eq!(t.status().reference_frame, Some(8303));
    t.published(&p, &o).unwrap();
    next(&mut o);
    assert_eq!(t.status().reference_frame, Some(8304));
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]

fn normal_neutral_uses_the_hold_reference_and_half_squat_keeps_its_entry_check() {
    let (p, w) = fixture();
    let target = w.clip.frames[w.hold_end_frame].q;
    let plan = StandingPlan::new(&p, w).unwrap();
    let o = observation(&p, None);
    let mut t = plan.enter(&p, &o, EntryKind::HalfSquat).unwrap();
    assert_eq!(t.status().stage, "holding");
    assert_eq!(t.status().reference_frame, None);
    assert_eq!(&t.goal(&p, &o).unwrap()[..29], &target);

    let mut lying = o.clone();
    lying.pelvis_quaternion = [0.70710677, 0.70710677, 0., 0.];
    assert!(plan.enter(&p, &lying, EntryKind::HalfSquat).is_err());
    let mut outside = o;
    outside.q[0] = 2.8;
    assert!(plan.enter(&p, &outside, EntryKind::HalfSquat).is_err());
    assert!(plan.enter(&p, &outside, EntryKind::Neutral).is_ok());
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn unmatched_half_squat_reports_pelvis_angle_and_limit() {
    let (profile, mut window) = fixture();
    for frame in &mut window.clip.frames[window.start_frame..=window.stand_frame] {
        frame.pelvis_quaternion = [1., 0., 0., 0.];
    }
    let plan = StandingPlan::new(&profile, window).unwrap();
    let mut observation = observation(&profile, None);
    observation.pelvis_quaternion = [0.70710677, 0.70710677, 0., 0.];
    let mismatch = plan.enter(&profile, &observation, EntryKind::HalfSquat).err().unwrap();
    let details: serde_json::Value = serde_json::from_str(
        mismatch.strip_prefix("standing_pose_outside_half_squat_window:")
            .unwrap_or_else(|| panic!("unexpected rejection: {mismatch}")),
    ).unwrap();
    assert_eq!(details["gravity_matches"], false);
    assert!(details["gravity_angle_deg"].as_f64().unwrap()
        > details["gravity_limit_deg"].as_f64().unwrap());
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]

fn recovery_end_immediately_uses_its_standing_pose_with_zero_reference_velocity() {
    let (p, w) = fixture();
    let first = w.clip.frames[8303].clone();
    let last = w.clip.frames[8394].clone();
    let mut o = observation(&p, Some(&first));
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut t = plan.enter(&p, &o, EntryKind::HalfSquat).unwrap();
    for _ in 8303..=8394 {
        publish(&mut t, &p, &mut o);
    }
    assert_eq!(t.status().stage, "holding");
    let goal = t.goal(&p, &o).unwrap();
    for frame in goal.chunks_exact(67) {
        assert_eq!(&frame[..29], &last.q);
        assert!(frame[29..58].iter().all(|v| *v == 0.));
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]

fn neutral_reference_is_loaded_on_the_first_inference_even_with_large_joint_error() {
    let (p, w) = fixture();
    let target = w.clip.frames[w.hold_end_frame].q;
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut o = observation(&p, None);
    o.q[16] += 1.8;
    let mut t = plan.enter(&p, &o, EntryKind::Neutral).unwrap();
    assert_eq!(t.status().stage, "holding");
    let goal = publish(&mut t, &p, &mut o);
    for frame in goal.chunks_exact(67) {
        assert_eq!(&frame[..29], &target);
        assert!(frame[29..58].iter().all(|v| *v == 0.));
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]

fn supervised_neutral_dwell_remains_diagnostic_and_requires_fresh_publications() {
    let (p, w) = fixture();
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut o = observation(&p, None);
    let mut t = plan.enter(&p, &o, EntryKind::SupervisedNeutral).unwrap();
    to_holding(&mut t, &p, &mut o);
    for _ in 0..49 {
        publish(&mut t, &p, &mut o);
    }
    assert_eq!(t.status().stage, "holding");
    o.q[0] += 0.09;
    publish(&mut t, &p, &mut o);
    o.q[0] -= 0.09;
    for _ in 0..49 {
        publish(&mut t, &p, &mut o);
    }
    t.goal(&p, &o).unwrap();
    t.goal(&p, &o).unwrap();
    assert_eq!(t.status().stage, "holding");
    t.published(&p, &o).unwrap();
    assert_eq!(t.status().stage, "holding_neutral_observed");
    assert!(!t.status().measured_neutral);
    assert!(t.goal(&p, &o).is_err());
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]

fn supervised_settling_timeout_remains_scoped_to_the_legacy_trial() {
    let (p, w) = fixture();
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut o = observation(&p, None);
    o.qd[0] = 0.31;
    let mut t = plan.enter(&p, &o, EntryKind::SupervisedNeutral).unwrap();
    for _ in 0..150 {
        publish(&mut t, &p, &mut o);
    }
    t.goal(&p, &o).unwrap();
    assert_eq!(t.published(&p, &o).unwrap_err(), "standing_settling_timeout");
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn invalid_measurement_or_runtime_change_retires_neutral_confirmation() {
    let (p, w) = fixture();
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut o = observation(&p, None);
    let mut t = plan.enter(&p, &o, EntryKind::Neutral).unwrap();
    publish(&mut t, &p, &mut o);
    o.valid = false;
    assert!(t.goal(&p, &o).is_err());
    assert_eq!(t.status().stage, "fault");
    let mut o = observation(&p, None);
    let mut t = plan.enter(&p, &o, EntryKind::Neutral).unwrap();
    o.runtime_session = "different-runtime".into();
    assert!(t.goal(&p, &o).is_err());
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]

fn neutral_reference_is_fixed_while_robot_anchor_uses_live_waist_feedback() {
    let (p, w) = fixture();
    let target = w.clip.frames[w.hold_end_frame].q;
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut o = observation(&p, None);
    let mut t = plan.enter(&p, &o, EntryKind::Neutral).unwrap();
    let first = publish(&mut t, &p, &mut o);
    o.q[12] = 0.4;
    let next = publish(&mut t, &p, &mut o);
    for (before, after) in first.chunks_exact(67).zip(next.chunks_exact(67)) {
        assert_eq!(&before[..29], &target);
        assert_eq!(&after[..61], &before[..61]);
        assert_ne!(&after[61..67], &before[61..67]);
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn first_goal_cannot_use_a_measurement_older_than_the_entry_match() {
    let (p, w) = fixture();
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut entry = observation(&p, None);
    entry.sequence = 20;
    let mut task = plan.enter(&p, &entry, EntryKind::Neutral).unwrap();
    let mut old = entry.clone();
    old.sequence -= 1;
    old.observed_at_ns -= 20_000_000;
    assert!(task.goal(&p, &old).is_err());
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn recovery_tail_padding_keeps_one_world_xy_origin_for_all_future_goals() {
    let (p, w) = fixture();
    let first = w.clip.frames[8303].clone();
    let last = w.clip.frames[8394].clone();
    let mut obs = observation(&p, Some(&first));
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut task = plan.enter(&p, &obs, EntryKind::HalfSquat).unwrap();
    for _ in 8303..8394 {
        publish(&mut task, &p, &mut obs);
    }
    assert_eq!(task.status().reference_frame, Some(8394));
    let mut end = observation(&p, Some(&last));
    end.sequence = obs.sequence;
    end.observed_at_ns = obs.observed_at_ns;
    let goal = task.goal(&p, &end).unwrap();
    for future in 1..10 {
        let dx = goal[future * 67 + 58] - goal[58];
        let dy = goal[future * 67 + 59] - goal[59];
        assert!(
            (dx * dx + dy * dy).sqrt() < 0.2,
            "future {future} changed the world XY origin: dx={dx},dy={dy}"
        );
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; geometry only, no inference"]
fn supervised_neutral_rejects_every_joint_beyond_point_two_without_changing_strict_entry() {
    let (p, w) = fixture();
    let plan = StandingPlan::new(&p, w).unwrap();
    for joint in 0..22 {
        let mut obs = observation(&p, None);
        obs.q[joint] += 0.201;
        assert!(
            plan.enter(&p, &obs, EntryKind::SupervisedNeutral).is_err(),
            "joint {joint}"
        );
        assert!(
            plan.enter(&p, &obs, EntryKind::Neutral).is_ok(),
            "strict joint {joint}"
        );
        obs.q[joint] -= 0.011;
        assert!(
            plan.enter(&p, &obs, EntryKind::SupervisedNeutral).is_ok(),
            "joint {joint}"
        );
    }
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; geometry only, no inference"]
fn supervised_neutral_quintic_stays_below_point_zero_six_rad_per_second() {
    let (p, w) = fixture();
    let plan = StandingPlan::new(&p, w).unwrap();
    let mut obs = observation(&p, None);
    obs.q[16] += 0.199;
    let mut task = plan.enter(&p, &obs, EntryKind::SupervisedNeutral).unwrap();
    publish(&mut task, &p, &mut obs);
    let mut ticks = 0;
    while task.status().stage != "holding" {
        let goal = publish(&mut task, &p, &mut obs);
        for future in 0..10 {
            assert!(goal[future * 67 + 29..future * 67 + 58]
                .iter()
                .all(|v| v.abs() <= 0.060001));
        }
        ticks += 1;
        assert!(ticks <= 500);
    }
    assert!(ticks >= 310);
    obs.q = p.default_joint_pos.clone().try_into().unwrap();
    for _ in 0..50 {
        publish(&mut task, &p, &mut obs);
    }
    assert_eq!(task.status().stage, "holding_neutral_observed");
    assert!(
        !task.status().measured_neutral,
        "publication-clock observations are not verified measurements"
    );
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; geometry only, synthetic raw residual, no inference"]
fn supervised_native_conversion_uses_current_observation_and_bounded_path_instead_of_model_residual(
) {
    let (profile, window) = fixture();
    let plan = StandingPlan::new(&profile, window).unwrap();
    let mut obs = observation(&profile, None);
    obs.q[16] += 0.18;
    let mut task = plan
        .enter(&profile, &obs, EntryKind::SupervisedNeutral)
        .unwrap();
    // Entry and first publication can observe different poses. The first
    // applied command must use the publication's fresh observation.
    next(&mut obs);
    obs.q[16] += 0.01;
    let raw_native = [1.75; 22];
    task.goal(&profile, &obs).unwrap();
    let origin = task.command_native(&profile, &obs, &raw_native).unwrap();
    assert_eq!(origin, obs.q);
    assert_ne!(origin, raw_native);
    assert_eq!(
        origin,
        task.command_native(&profile, &obs, &raw_native).unwrap()
    );
    task.published(&profile, &obs).unwrap();
    next(&mut obs);
    let mut previous = origin;
    let mut nonzero_steps = 0;
    for _ in 0..400 {
        task.goal(&profile, &obs).unwrap();
        let applied = task.command_native(&profile, &obs, &raw_native).unwrap();
        for joint in 0..22 {
            assert!((applied[joint] - previous[joint]).abs() <= 0.06001 * 0.02);
            assert!(applied[joint] >= origin[joint].min(profile.default_joint_pos[joint]) - 1e-6);
            assert!(applied[joint] <= origin[joint].max(profile.default_joint_pos[joint]) + 1e-6);
        }
        if applied != previous {
            nonzero_steps += 1;
        }
        previous = applied;
        task.published(&profile, &obs).unwrap();
        next(&mut obs);
        if task.status().stage == "holding" {
            break;
        }
    }
    assert!(nonzero_steps > 100);
    assert_eq!(previous.to_vec(), profile.default_joint_pos);
    let mut strict = plan.enter(&profile, &obs, EntryKind::Neutral).unwrap();
    strict.goal(&profile, &obs).unwrap();
    assert_eq!(
        strict.command_native(&profile, &obs, &raw_native).unwrap(),
        raw_native
    );
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; geometry only, no inference"]
fn supervised_first_publication_rechecks_entry_envelope_after_preparation() {
    let (profile, window) = fixture();
    let plan = StandingPlan::new(&profile, window).unwrap();
    let mut obs = observation(&profile, None);
    let mut task = plan
        .enter(&profile, &obs, EntryKind::SupervisedNeutral)
        .unwrap();
    next(&mut obs);
    obs.q[16] += 0.201;
    task.goal(&profile, &obs).unwrap();
    assert!(task.command_native(&profile, &obs, &[1.; 22]).is_err());
    assert_eq!(task.status().stage, "fault");
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE; geometry only, no inference"]
fn supervised_first_command_cannot_reinterpret_a_different_fresh_owner_sample() {
    let (profile, window) = fixture();
    let plan = StandingPlan::new(&profile, window).unwrap();
    let mut permit_obs = observation(&profile, None);
    permit_obs.q[16] += 0.18;
    let mut task = plan
        .enter(&profile, &permit_obs, EntryKind::SupervisedNeutral)
        .unwrap();
    task.goal(&profile, &permit_obs).unwrap();
    let command = task
        .command_native(&profile, &permit_obs, &[1.75; 22])
        .unwrap();
    let mut owner_obs = permit_obs.clone();
    next(&mut owner_obs);
    owner_obs.q[16] += 0.00001;
    assert!((owner_obs.q[16] - command[16]).abs() > 1e-6);
    assert_eq!(command, permit_obs.q);
    // A newer sample is not the observation used to prepare this command.
    // Do not silently retarget to it or report it as the original command.
    assert_eq!(
        task.command_native(&profile, &owner_obs, &[1.75; 22])
            .unwrap_err(),
        "standing_command_observation_mismatch"
    );
    assert_eq!(task.status().stage, "fault");
}

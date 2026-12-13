#![cfg(feature = "supermimic")]
//! Real 7000 ONNX with an authenticated loopback runtime. No ROS/HAL/device I/O.
use edge_core::{execution::*, execution_wire::Observation};
use policy_runner::adapters::blinkmorph::{
    package::Package,
    reference,
    service::{Command, Config, Controller},
    standing::{EntryKind, StandingPlan},
};
use robot_runtime::execution_v3::{serve, ChannelRuntime, Publisher, ServerConfig};
use std::{
    net::TcpListener,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

struct Robot {
    q: [f32; 22],
    sequence: u64,
    targets: Arc<Mutex<Vec<Target>>>,
    stops: Arc<Mutex<Vec<String>>>,
    fail_publish: Arc<AtomicBool>,
}
impl Publisher for Robot {
    fn is_physical(&self) -> bool {
        false
    }
    fn observe(&mut self, s: &str, n: u64) -> Result<Observation, String> {
        self.sequence += 1;
        Ok(Observation {
            runtime_session: s.into(),
            sequence: self.sequence,
            observed_at_ns: n,
            source: SourceKind::Synthetic,
            valid: true,
            q: self.q,
            qd: [0.; 22],
            gyro: [0.; 3],
            pelvis_quaternion: [1., 0., 0., 0.],
            linear_acceleration: None,
        motor_effort: None,
        world_odometry: None,
        })
    }
    fn execution_diagnostics(&self, _: u64) -> Option<serde_json::Value> {
        Some(
            serde_json::json!({"hardware_profile":"q1-hoisted-sdk-historical-v1","inference_timing":"sequential","execution_scope":{"kind":"hoisted_sdk","lower":vec![-100.;22],"upper":vec![100.;22]}}),
        )
    }
    fn publish(&mut self, t: &Target, _: u64, _: u64) -> Result<[f32; 22], String> {
        if self.fail_publish.load(Ordering::Acquire) {
            return Err("fixture_sdk_send_failure".into());
        }
        self.targets.lock().unwrap().push(t.clone());
        Ok(t.native_target)
    }
    fn protective_exit(&mut self, reason: &str, _: u64, _: u64) -> Result<bool, String> {
        self.stops.lock().unwrap().push(reason.into());
        Ok(true)
    }
}

#[test]
#[ignore = "requires supplied 7000 models and ORT_DYLIB_PATH; software-only loopback"]
fn natural_standing_and_motion_switches_keep_inference_history_and_owner() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let package = root.join("resources/policies/q1/blinkmorph/q1-blinkmorph-7000-18d46216ac62731a");
    let p = Package::load(&package.join("bundle"), "q1").unwrap();
    let profile = policy_runner::blinkmorph_features::RobotProfile::from_json(&p.metadata).unwrap();
    let window = reference::load_recovery(&p).unwrap().unwrap();
    assert_eq!(
        (
            window.start_frame,
            window.stand_frame,
            window.hold_end_frame
        ),
        (5, 107, 107)
    );
    let q = std::array::from_fn(|n| {
        let c = profile
            .perm
            .iter()
            .position(|v| *v >= 0 && *v as usize == n)
            .unwrap();
        (window.clip.frames[107].q[c] - profile.offset[c]) / profile.sign[c]
    });
    let initial_frame = window.clip.frames[5].clone();
    let plan = StandingPlan::new(&profile, window).unwrap();
    let obs = Observation {
        runtime_session: "fixture".into(),
        sequence: 1,
        observed_at_ns: 1,
        source: SourceKind::Synthetic,
        valid: true,
        q,
        qd: [0.; 22],
        gyro: [0.; 3],
        pelvis_quaternion: [1., 0., 0., 0.],
        linear_acceleration: None,
        motor_effort: None,
        world_odometry: None,
    };
    let mut hold = plan
        .enter_hoisted(&profile, &obs, EntryKind::Neutral)
        .unwrap();
    let goal = hold.goal(&profile, &obs).unwrap();
    let target = profile.canonical(&q, false).unwrap();
    assert_eq!(&goal[..29], &target);
    let clip = reference::load(&p)
        .unwrap()
        .into_iter()
        .min_by_key(|c| c.frames.len())
        .unwrap();
    // Exercise the complete new half-squat reference, independently of the
    // fixed standing feedback used by the loopback controller below.
    let mut squat = obs.clone();
    squat.q = std::array::from_fn(|n| {
        let c = profile
            .perm
            .iter()
            .position(|v| *v >= 0 && *v as usize == n)
            .unwrap();
        (initial_frame.q[c] - profile.offset[c]) / profile.sign[c]
    });
    squat.pelvis_quaternion = initial_frame.pelvis_quaternion;
    let mut recovery = plan
        .enter_hoisted(&profile, &squat, EntryKind::HalfSquat)
        .unwrap();
    assert_eq!(recovery.status().reference_frame, Some(5));
    for _ in 5..=107 {
        recovery.goal(&profile, &squat).unwrap();
        recovery.published(&profile, &squat).unwrap();
        squat.sequence += 1;
        squat.observed_at_ns += 20_000_000;
    }
    assert_eq!(recovery.status().stage, "holding");
    assert_eq!(&recovery.goal(&profile, &squat).unwrap()[..29], &target);

    let targets = Arc::new(Mutex::new(vec![]));
    let stops = Arc::new(Mutex::new(vec![]));
    let fail_publish = Arc::new(AtomicBool::new(false));
    let robot = Robot {
        q,
        sequence: 0,
        targets: targets.clone(),
        stops: stops.clone(),
        fail_publish: fail_publish.clone(),
    };
    let qualification = Qualification {
        robot_id: "q1".into(),
        hardware_profile: "q1-hoisted-sdk-historical-v1".into(),
        model_package: "q1-blinkmorph-7000-18d46216ac62731a".into(),
        mode: Mode::Motion,
        validation_id: "software-fixture".into(),
        stop_profile: "fixture-stop".into(),
        valid_until_ns: u64::MAX,
        max_target_age_ns: 120_000_000,
        max_observation_age_ns: 100_000_000,
        max_source_age_ns: 80_000_000,
        max_operator_lease_ns: 400_000_000,
        protective_exit_ns: 500_000_000,
        lower: [-100.; 22],
        upper: [100.; 22],
        max_command_delta: [0.; 22],
    };
    let temp = std::env::temp_dir().join(format!("blinkmorph-7000-{}", rand::random::<u64>()));
    std::fs::create_dir(&temp).unwrap();
    let debug = edge_core::debug_log::Paths { config:temp.join("diagnostics.json"), root:temp.join("debug") };
    edge_core::debug_log::set_enabled(&debug, true).unwrap();
    let debug_session = edge_core::debug_log::status(&debug).unwrap()["directory"].as_str().unwrap().to_owned();
    let audit = edge_core::audit::Journal::open_operational_rotating(&temp.join("runtime"), 4 * 1024 * 1024, 4)
        .unwrap().with_debug(Some(edge_core::debug_log::Recorder::start(debug.clone(), "robot-runtime",
            serde_json::json!({"source":"synthetic"})).unwrap()));
    let runtime = ChannelRuntime::new("7000-loopback", robot, Some(qualification), None)
        .unwrap().with_audit(Arc::new(audit));
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    let quit = Arc::new(AtomicBool::new(false));
    let done = quit.clone();
    let worker = thread::spawn(move || {
        serve(
            listener,
            runtime,
            ServerConfig {
                principal: "test".into(),
                key: vec![0x71; 32],
                allow_non_loopback: false,
            },
            done,
        )
        .unwrap()
    });
    let key = temp.join("key");
    std::fs::write(&key, [0x71; 32]).unwrap();
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(&key, std::fs::Permissions::from_mode(0o600)).unwrap();
    let manifest = root.join("resources/policies/q1/blinkmorph-split/7000-q1/manifest.json");
    let controller = Controller::spawn_with_debug(Config {
            backend_engine: None,
            world_odometry_topics: None,
            inference_threads: None,
            intra_op_spinning: false,
            cuda_device_id: 0,
            rknn_core_mask: 0,
        package,
        package_trust: None,
        preview_from_validation: false,
        split_models: Some(policy_runner::adapters::blinkmorph::split::Config {
            sha256: policy_runner::integrity::hash(&manifest).unwrap(),
            manifest,
        }),
        collection: None,
        runtime: address,
        key_file: key,
        principal: "test".into(),
        hardware_profile: "q1-hoisted-sdk-historical-v1".into(),
        environment: "mock".into(),
        pico_state: None,
        runtime_feedback_file: None,
        journal: Some(temp.join("flight")),
    }, Some(debug.clone()))
    .unwrap();
    // Command replies are authoritative; the asynchronously published telemetry
    // snapshot can lag a successful command (or an automatic end-of-clip transition).
    let command = |c: Command| {
        let until = Instant::now() + Duration::from_secs(2);
        loop {
            match controller.command(controller.snapshot().generation, c.clone()) {
                Ok(snapshot) => break snapshot,
                Err(error) if error == "stale_control_generation" && Instant::now() < until => {
                    thread::sleep(Duration::from_millis(2))
                }
                Err(error) => panic!("command {c:?}: {error}"),
            }
        }
    };
    let wait = |predicate: &dyn Fn() -> bool| {
        let until = Instant::now() + Duration::from_secs(12);
        while !predicate() {
            assert!(
                Instant::now() < until,
                "state: {}",
                controller.snapshot().reason
            );
            thread::sleep(Duration::from_millis(10));
        }
    };
    wait(&|| controller.snapshot().startup_validated);
    command(Command::StandUp);

    command(Command::Start);
    wait(&|| controller.snapshot().published >= 3);
    let before_idle=controller.snapshot().published;
    thread::sleep(Duration::from_millis(1500));
    assert_eq!(controller.snapshot().phase,"running");
    assert!(controller.snapshot().published>before_idle,"no browser heartbeat is necessary");
    let first = targets.lock().unwrap()[0].clone();
    let stops_before_switching = stops.lock().unwrap().len();

    let original_request = "debug-play-1";
    let first_play = controller.command_with_request_id(controller.snapshot().generation,
        Command::SelectMotion(clip.name.clone()), Instant::now(), Some(original_request.into())).unwrap();
    let first_trace = first_play.debug_trace.unwrap();
    wait(&|| {
        targets
            .lock()
            .unwrap()
            .last()
            .is_some_and(|t| t.binding.task_id == clip.name)
    });
    let before = controller.snapshot().published;
    let neutral = command(Command::StopAndStand);
    assert_eq!(neutral.phase, "running");
    assert_eq!(
        neutral.control_state(),
        policy_runner::adapters::blinkmorph::service::ControlState::Standing
    );
    wait(&|| controller.snapshot().published >= before + 3);
    let playing = command(Command::SelectMotion(clip.name));
    let second_trace = playing.debug_trace.clone().unwrap();
    assert_ne!(first_trace, second_trace);
    wait(&|| controller.snapshot().generation >= playing.generation);
    let until = Instant::now() + Duration::from_secs(12);
    loop {
    
        let s = controller.snapshot();
        assert_eq!(s.phase, "running", "{}", s.reason);
        assert_eq!(
            s.generation, playing.generation,
            "automatic return must preserve the control generation"
        );
        if s.selected_clip.as_deref() == Some("standing_neutral") {
            break;
        }
        assert!(Instant::now() < until);
        thread::sleep(Duration::from_millis(70));
    }
    let log = targets.lock().unwrap();
    for pair in log.windows(2) {
        assert_eq!(pair[1].sequence, pair[0].sequence + 1);
        assert_eq!(pair[1].binding.control_epoch, first.binding.control_epoch);
        assert_eq!(
            pair[1].binding.runtime_session,
            first.binding.runtime_session
        );
    }
    drop(log);
    assert_eq!(
        stops.lock().unwrap().len(),
        stops_before_switching,
        "reference switches must not request a protective stop"
    );
    let stopped = command(Command::Stop);
    assert_ne!(stopped.phase, "running");
    command(Command::StandUp);

    fail_publish.store(true, Ordering::Release);
    command(Command::Start);
    wait(&|| controller.snapshot().phase == "fault");
    let fault = controller.snapshot();
    assert_eq!(fault.reason, "fixture_sdk_send_failure");
    thread::sleep(Duration::from_millis(2200));
    let reconnected = controller.snapshot();
    assert_eq!(reconnected.phase, "fault");
    assert_eq!(reconnected.reason, fault.reason);
    assert_eq!(
        reconnected.generation, fault.generation,
        "reconnect must not churn the operator generation"
    );
    drop(controller);
    quit.store(true, Ordering::Release);
    worker.join().unwrap();
    let traces = PathBuf::from(debug_session).join("tasks");
    let read = |trace: &str, component: &str| -> Vec<serde_json::Value> {
        let instances = std::fs::read_dir(traces.join(trace).join(component)).unwrap();
        instances.flatten().flat_map(|instance| {
            std::fs::read_dir(instance.path()).unwrap().flatten()
                .filter(|part| part.file_name().to_string_lossy().starts_with("part-"))
                .flat_map(|part| std::fs::read_to_string(part.path()).unwrap().lines()
                    .map(|line| serde_json::from_str(line).unwrap()).collect::<Vec<_>>())
                .collect::<Vec<_>>()
        }).collect()
    };
    for trace in [&first_trace, &second_trace] {
        let policy = read(trace, "policy-runner");
        let runtime = read(trace, "robot-runtime");
        assert!(policy.iter().any(|r| r["event"] == "policy_inference"
            && r["data"]["inputs"]["obs_history"]["values"].as_array().is_some_and(|a| a.len() == 930)
            && runtime.iter().any(|sdk| sdk["event"] == "sdk_return"
                && sdk["target_sequence"] == r["target_sequence"]
                && sdk["trace_id"] == r["trace_id"])));
        assert!(policy.iter().any(|r| r["event"] == "sdk_publication" && r["task_id"] == "standing_neutral"));
        assert!(runtime.iter().any(|r| r["event"] == "sdk_return" && r["task_id"] == "standing_neutral"));
    }
    let first_policy = read(&first_trace, "policy-runner");
    assert!(first_policy.iter().any(|r| r["event"] == "operator_command_result" && r["request_id"] == original_request));
    edge_core::debug_log::set_enabled(&debug, false).unwrap();
    std::fs::remove_dir_all(temp).unwrap();
}

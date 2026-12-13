#![cfg(feature = "execution-v3")]
use edge_core::{execution::*, execution_wire::*};
use robot_runtime::{execution_v3::*, sdk_ownership::SdkOwnership};
fn binding() -> Binding {
    Binding {
        robot_id: "q1".into(),
        hardware_profile: "mock-hardware".into(),
        model_package: "mock-model".into(),
        runtime_session: "test-boot".into(),
        control_epoch: 1,
        task_id: "task".into(),
        task_generation: 1,
        model_generation: 1,
        mode: Mode::Motion,
        source: None,
    }
}
#[test]
fn mock_runtime_publishes_then_fences_and_confirms_stop() {
    let mut rt = ChannelRuntime::mock("test-boot", 1).unwrap();
    let b = binding();
    assert!(rt
        .handle(Request::Prepare { binding: b.clone() }, 10)
        .error
        .is_none());
    rt.poll(20);
    let o = rt.handle(Request::Observe, 20).observation.unwrap();
    assert_eq!(o.source, SourceKind::Synthetic);
    assert!(rt
        .handle(
            Request::Permit {
                binding: b.clone(),
                operator_expires_ns: 50_000_000,
                human: None
            },
            30
        )
        .error
        .is_none());
    let t = Target {
                version: VERSION,
        binding: b.clone(),
        sequence: 1,
        observation_sequence: o.sequence,
        source_sequence: None,
        deadlines: Deadlines {
            generated_at_ns: 30,
            target_expires_ns: 30_000_000,
            observation_expires_ns: 40_000_000,
            operator_expires_ns: 50_000_000,
            source_expires_ns: None,
        },
        native_target: [0.; 22],
        policy_action: [0.; 29],
        moving: false,
    };
    let r = rt.handle(Request::Target { target: t }, 30);
    assert_eq!(r.receipt.unwrap().stage, ReceiptStage::SdkPublished);
    assert!(rt.handle(Request::Fence { binding: b }, 40).stopped);
    assert_eq!(rt.state(), "disarmed");
}
#[test]
fn old_frame_metadata_does_not_stop_but_explicit_disconnect_retires_episode() {
    let mut rt = ChannelRuntime::mock("test-boot", 1).unwrap();
    let b = binding();
    rt.handle(Request::Prepare { binding: b.clone() }, 10);
    rt.handle(
        Request::Permit {
            binding: b,
            operator_expires_ns: 1000,
            human: None,
        },
        20,
    );
    rt.poll(1001);
    assert_eq!(rt.state(),"ready");
    rt.disconnect(1002);
    assert_eq!(rt.state(), "disarmed");
}
#[test]
fn unqualified_and_wrong_source_cannot_prepare() {
    let mut rt = ChannelRuntime::new("test-boot", MockPublisher::new(), None, None).unwrap();
    assert!(rt
        .handle(Request::Prepare { binding: binding() }, 10)
        .error
        .is_some());
    let mut rt = ChannelRuntime::mock("test-boot", 1).unwrap();
    let mut b = binding();
    b.mode = Mode::HumanH1;
    b.source = Some(SourceBinding {
        input_profile: edge_core::mocap_v2::PROFILE.into(),
        source_id: "pico".into(),
        device_id: "device".into(),
        stream_id: "stream".into(),
        calibration_id: "cal".into(),
        calibration_hash: "hash".into(),
        calibration_epoch: 1,
        kind: SourceKind::Replay,
    });
    assert!(rt
        .handle(Request::Prepare { binding: b }, 10)
        .error
        .is_some());
}
#[test]
fn ownership_is_cross_descriptor_exclusive() {
    let p = std::env::temp_dir().join(format!("q1-v3-lock-test-{}", std::process::id()));
    let a = SdkOwnership::acquire(&p).unwrap();
    assert!(SdkOwnership::acquire(&p).is_err());
    drop(a);
    assert!(SdkOwnership::acquire(&p).is_ok());
    let _ = std::fs::remove_file(p);
}
#[test]
fn actual_publish_error_fences_and_runs_finite_exit() {
    let mut reference = ChannelRuntime::mock("test-boot", 1).unwrap();
    assert!(reference.handle(Request::Observe, 1).observation.is_some());
    let q = Qualification {
        robot_id: "q1".into(),
        hardware_profile: "mock-hardware".into(),
        model_package: "mock-model".into(),
        mode: Mode::Motion,
        validation_id: "test".into(),
        stop_profile: "mock-finite-stop".into(),
        valid_until_ns: 1_000_000_000,
        max_target_age_ns: 100,
        max_observation_age_ns: 100,
        max_source_age_ns: 100,
        max_operator_lease_ns: 200,
        protective_exit_ns: 100,
        lower: [-1.; 22],
        upper: [1.; 22],
        max_command_delta: [0.; 22],
    };
    let mut p = MockPublisher::new();
    p.fail_publish = true;
    let mut rt = ChannelRuntime::new("test-boot", p, Some(q), None).unwrap();
    let b = binding();
    rt.handle(Request::Prepare { binding: b.clone() }, 10);
    let o = rt
        .handle(
            Request::Permit {
                binding: b.clone(),
                operator_expires_ns: 100,
                human: None,
            },
            20,
        )
        .observation
        .unwrap();
    let t = Target {
                version: VERSION,
        binding: b,
        sequence: 1,
        observation_sequence: o.sequence,
        source_sequence: None,
        deadlines: Deadlines {
            generated_at_ns: 20,
            target_expires_ns: 80,
            observation_expires_ns: 90,
            operator_expires_ns: 100,
            source_expires_ns: None,
        },
        native_target: [0.; 22],
        policy_action: [0.; 29],
        moving: false,
    };
    assert!(rt
        .handle(Request::Target { target: t }, 20)
        .receipt
        .is_none());
    rt.poll(21);
    assert_eq!(rt.state(), "disarmed");
}
#[test]
fn authenticated_tcp_round_trip_and_disconnect_require_fresh_control_epoch() {
    use std::{
        net::TcpListener,
        sync::{
            atomic::{AtomicBool, Ordering},
            Arc,
        },
        thread,
        time::Duration,
    };
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let quit = Arc::new(AtomicBool::new(false));
    let stop = quit.clone();
    let key = [37u8; 32];
    let server = thread::spawn(move || {
        serve(
            listener,
            ChannelRuntime::mock("test-boot", monotonic_ns()).unwrap(),
            ServerConfig {
                principal: "policy".into(),
                key: key.to_vec(),
                allow_non_loopback: false,
            },
            stop,
        )
        .unwrap()
    });
    assert!(V3Client::connect(addr, &[38u8; 32], "policy").is_err());
    thread::sleep(Duration::from_millis(5));
    let mut client = V3Client::connect(addr, &key, "policy").unwrap();
    assert_eq!(client.runtime_session, "test-boot");
    let o = client
        .request(Request::Observe)
        .unwrap()
        .observation
        .unwrap();
    assert_eq!(o.source, SourceKind::Synthetic);
    assert!(client
        .request(Request::Prepare { binding: binding() })
        .unwrap()
        .error
        .is_none());
    let (_, upper) = client.runtime_now_bounds().unwrap();
    assert!(client
        .request(Request::Permit {
            binding: binding(),
            operator_expires_ns: upper + 100_000_000,
            human: None
        })
        .unwrap()
        .error
        .is_none());
    drop(client);
    thread::sleep(Duration::from_millis(10));
    let mut client = V3Client::connect(addr, &key, "policy").unwrap();
    let r = client.request(Request::Observe).unwrap();
    assert_eq!(r.state, "disarmed");
    assert!(r.stopped);
    assert!(client
        .request(Request::Prepare { binding: binding() })
        .unwrap()
        .error
        .is_some());
    let mut fresh = binding();
    fresh.control_epoch = 2;
    assert!(client
        .request(Request::Prepare { binding: fresh })
        .unwrap()
        .error
        .is_none());
    drop(client);
    quit.store(true, Ordering::Release);
    server.join().unwrap();
}
#[test]
fn q1_hardware_packing_enforces_profile_and_fixed_hal_order() {
    use robot_runtime::execution_v3_q1::*;
    let profile = Q1HardwareProfile {
            supervised_standing_trial: None,
        hardware_profile: "hw".into(),
        validation_id: "validated-only-in-test".into(),
        stop_profile: "stop".into(),
        direction: [1.; 22],
        encoder_zero: [0.1; 22],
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
        max_observation_age_ns: 100,
        sdk_nonblocking_verified: true,
        hardware_watchdog_verified: true,
    };
    profile.validate().unwrap();
    let state = Q1MotorState {
        sequence: 1,
        observed_at_ns: 10,
        sample_time_verified: true,
        motor_position: [0.1; 22],
        motor_velocity: [0.; 22],
        motor_effort: [0.; 22],
        temperature: [20.; 22],
        gyro_pelvis: [0.; 3],
        linear_acceleration_pelvis: [0., 0., 9.80665],
        pelvis_quaternion: [1., 0., 0., 0.],
        world_odometry: None,
    };
    let target = [0.05; 22];
    let slots = profile.pack(&target, &state, None, 20).unwrap();
    assert_eq!(slots[0].native_index, 14);
    assert_eq!(slots[8].native_index, 13);
    assert_eq!(slots[15].native_index, 12);
    assert!((slots[0].position - 0.15).abs() < 1e-6);
    let mut bad = state.clone();
    bad.sample_time_verified = false;
    assert!(profile.pack(&target, &bad, None, 20).is_err());
    bad = state.clone();
    bad.motor_velocity[0] = 6.;
    assert!(profile.pack(&target, &bad, None, 20).is_err());
    assert!(profile.pack(&[0.2; 22], &state, None, 20).is_err());
    assert!(profile.pack(&target, &state, None, 110).is_err());
    bad = state.clone();
    bad.motor_effort[0] = 11.;
    assert!(profile.pack(&target, &bad, None, 20).is_err());
    bad = state.clone();
    bad.pelvis_quaternion = [
        std::f32::consts::FRAC_1_SQRT_2,
        std::f32::consts::FRAC_1_SQRT_2,
        0.,
        0.,
    ];
    assert!(profile.pack(&target, &bad, None, 20).is_err());

    let mut flipped = profile.clone();
    flipped.direction[14] = -1.;
    let slots = flipped.pack(&target, &state, None, 20).unwrap();
    assert!((slots[0].position - 0.05).abs() < 1e-6);
}
#[test]
fn runtime_sensor_sampling_is_independent_of_fifty_hz_policy_phase() {
    let mut rt = ChannelRuntime::mock("test-boot", 1).unwrap();
    let first = rt.handle(Request::Observe, 1).observation.unwrap();
    rt.poll(2_000_001);
    let second = rt.handle(Request::Observe, 2_000_001).observation.unwrap();
    assert!(second.sequence > first.sequence);
    assert_eq!(second.observed_at_ns, 2_000_001);
}
#[test]
fn duplicate_sdk_sample_is_cached_without_new_sequence_or_timestamp() {
    struct Frozen {
        sample: Observation,
    }
    impl Publisher for Frozen {
        fn is_physical(&self) -> bool {
            false
        }
        fn observe(&mut self, _session: &str, now: u64) -> Result<Observation, String> {
            let mut o = self.sample.clone();
            o.observed_at_ns = now;
            Ok(o)
        }
        fn publish(
            &mut self,
            t: &Target,
            _now: u64,
            _deadline_ns: u64,
        ) -> Result<[f32; 22], String> {
            Ok(t.native_target)
        }
        fn protective_exit(&mut self, _p: &str, _d: u64, _n: u64) -> Result<bool, String> {
            Ok(true)
        }
    }
    let mut initial = ChannelRuntime::mock("test-boot", 1).unwrap();
    let sample = initial.handle(Request::Observe, 1).observation.unwrap();
    let q = Qualification {
        robot_id: "q1".into(),
        hardware_profile: "mock-hardware".into(),
        model_package: "mock-model".into(),
        mode: Mode::Motion,
        validation_id: "test".into(),
        stop_profile: "mock-finite-stop".into(),
        valid_until_ns: 1_000_000_000,
        max_target_age_ns: 80_000_000,
        max_observation_age_ns: 40_000_000,
        max_source_age_ns: 40_000_000,
        max_operator_lease_ns: 200_000_000,
        protective_exit_ns: 100_000_000,
        lower: [-1.; 22],
        upper: [1.; 22],
        max_command_delta: [0.; 22],
    };
    let mut rt = ChannelRuntime::new("test-boot", Frozen { sample }, Some(q), None).unwrap();
    let b = binding();
    rt.handle(Request::Prepare { binding: b.clone() }, 1);
    let first = rt
        .handle(
            Request::Permit {
                binding: b,
                operator_expires_ns: 100_000_000,
                human: None,
            },
            10,
        )
        .observation
        .unwrap();
    rt.poll(20_000_010);
    let cached = rt.handle(Request::Observe, 20_000_010);
    assert_eq!(cached.state, "ready");
    let cached = cached.observation.unwrap();
    assert_eq!(cached.sequence, first.sequence);
    assert_eq!(cached.observed_at_ns, first.observed_at_ns);
    rt.poll(40_000_001);
    assert_eq!(rt.state(),"ready");
    let refreshed=rt.handle(Request::Permit{binding:binding(),operator_expires_ns:150_000_000,human:None},40_000_001);
    assert!(refreshed.error.is_some(),"a new sample acquisition must reject genuinely stale feedback");
}
#[test]
fn blocking_publication_and_stop_use_fresh_injected_clock_for_receipts() {
    use std::sync::{
        atomic::{AtomicU64, Ordering},
        Arc,
    };
    struct Slow {
        clock: Arc<AtomicU64>,
        sequence: u64,
    }
    impl Publisher for Slow {
        fn is_physical(&self) -> bool {
            false
        }
        fn observe(&mut self, session: &str, now: u64) -> Result<Observation, String> {
            self.sequence += 1;
            Ok(Observation {
                runtime_session: session.into(),
                sequence: self.sequence,
                observed_at_ns: now,
                source: SourceKind::Synthetic,
                valid: true,
                q: [0.; 22],
                qd: [0.; 22],
                gyro: [0.; 3],
                pelvis_quaternion: [1., 0., 0., 0.],
                linear_acceleration: None,
                motor_effort: None,
                world_odometry: None,
            })
        }
        fn publish(&mut self, t: &Target, _now: u64, _deadline: u64) -> Result<[f32; 22], String> {
            self.clock.store(600, Ordering::SeqCst);
            Ok(t.native_target)
        }
        fn protective_exit(&mut self, _p: &str, deadline: u64, _now: u64) -> Result<bool, String> {
            self.clock.store(deadline + 1, Ordering::SeqCst);
            Ok(true)
        }
    }
    let clock = Arc::new(AtomicU64::new(100));
    let read = clock.clone();
    let q = Qualification {
        robot_id: "q1".into(),
        hardware_profile: "mock-hardware".into(),
        model_package: "mock-model".into(),
        mode: Mode::Motion,
        validation_id: "test".into(),
        stop_profile: "mock-finite-stop".into(),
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
    let mut rt = ChannelRuntime::new(
        "test-boot",
        Slow {
            clock: clock.clone(),
            sequence: 0,
        },
        Some(q),
        None,
    )
    .unwrap()
    .with_clock(Arc::new(move || read.load(Ordering::SeqCst)));
    let b = binding();
    assert!(rt
        .handle(Request::Prepare { binding: b.clone() }, 100)
        .error
        .is_none());
    clock.store(105, Ordering::SeqCst);
    assert!(rt
        .handle(
            Request::Permit {
                binding: b.clone(),
                operator_expires_ns: 1000,
                human: None
            },
            105
        )
        .error
        .is_none());
    clock.store(110, Ordering::SeqCst);
    let t = Target {
                version: VERSION,
        binding: b,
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
        native_target: [0.; 22],
        policy_action: [0.; 29],
        moving: true,
    };
    let r = rt.handle(Request::Target { target: t }, 110);
    assert_eq!(r.receipt.unwrap().at_ns,600);
    assert_eq!(r.state,"active_motion");
    rt.disconnect(600);
    rt.poll(601);
    assert_eq!(rt.state(), "disarmed");
}
#[test]
fn runtime_audit_keeps_raw_action_and_sdk_result_after_fence() {
    use std::sync::Arc;
    let path = std::env::temp_dir().join(format!(
        "runtime-audit-{}-{}.jsonl",
        std::process::id(),
        rand::random::<u64>()
    ));
    let journal = Arc::new(edge_core::audit::Journal::open(&path, 1_000_000).unwrap());
    let mut rt = ChannelRuntime::mock("test-boot", 1)
        .unwrap()
        .with_audit(journal.clone());
    let b = binding();
    rt.handle(Request::Prepare { binding: b.clone() }, 10);
    let o = rt
        .handle(
            Request::Permit {
                binding: b.clone(),
                operator_expires_ns: 50_000_000,
                human: None,
            },
            30,
        )
        .observation
        .unwrap();
    let t = Target {
                version: VERSION,
        binding: b.clone(),
        sequence: 1,
        observation_sequence: o.sequence,
        source_sequence: None,
        deadlines: Deadlines {
            generated_at_ns: 30,
            target_expires_ns: 30_000_000,
            observation_expires_ns: 40_000_000,
            operator_expires_ns: 50_000_000,
            source_expires_ns: None,
        },
        native_target: [0.05; 22],
        policy_action: [0.2; 29],
        moving: true,
    };
    assert!(rt
        .handle(Request::Target { target: t }, 30)
        .receipt
        .is_some());
    assert!(rt.handle(Request::Fence { binding: b }, 40).stopped);
    drop(rt);
    drop(journal);
    let rows: Vec<serde_json::Value> = std::fs::read_to_string(&path)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    let received = rows.iter().find(|r| r["event"] == "target_received").unwrap();
    let raw_target = &received["detail"]["target"];
    assert!(raw_target["policy_action"][0].as_f64().unwrap() > 0.19);
    assert!(rows.iter().any(|r| r["event"] == "sdk_return"
        && r["target_sequence"] == raw_target["sequence"]
        && r["binding"] == raw_target["binding"]
        && r["detail"]["commanded_native"][0].as_f64().unwrap_or(0.) > 0.049));
    assert!(rows
        .iter()
        .any(|r| r["event"] == "stop_confirmation" && r["detail"]["measured_stopped"] == true));
    let _ = std::fs::remove_file(path);
}
#[test]
fn observation_callback_delay_cannot_backdate_a_new_operator_permit() {
    use std::sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc,
    };
    struct SlowObserve {
        clock: Arc<AtomicU64>,
        delay: Arc<AtomicBool>,
        sequence: u64,
    }
    impl Publisher for SlowObserve {
        fn is_physical(&self) -> bool {
            false
        }
        fn observe(&mut self, session: &str, now: u64) -> Result<Observation, String> {
            self.sequence += 1;
            if self.delay.load(Ordering::SeqCst) {
                self.clock.store(now + 2_000_000, Ordering::SeqCst);
            }
            Ok(Observation {
                runtime_session: session.into(),
                sequence: self.sequence,
                observed_at_ns: now,
                source: SourceKind::Synthetic,
                valid: true,
                q: [0.; 22],
                qd: [0.; 22],
                gyro: [0.; 3],
                pelvis_quaternion: [1., 0., 0., 0.],
                linear_acceleration: None,
                motor_effort: None,
                world_odometry: None,
            })
        }
        fn publish(
            &mut self,
            _target: &Target,
            _now: u64,
            _deadline: u64,
        ) -> Result<[f32; 22], String> {
            panic!("expired operator lease must never publish")
        }
        fn protective_exit(
            &mut self,
            _profile: &str,
            _deadline: u64,
            _now: u64,
        ) -> Result<bool, String> {
            Ok(true)
        }
    }
    let clock = Arc::new(AtomicU64::new(100));
    let read = clock.clone();
    let delay = Arc::new(AtomicBool::new(false));
    let q = Qualification {
        robot_id: "q1".into(),
        hardware_profile: "mock-hardware".into(),
        model_package: "mock-model".into(),
        mode: Mode::Motion,
        validation_id: "test".into(),
        stop_profile: "mock-finite-stop".into(),
        valid_until_ns: 100_000_000,
        max_target_age_ns: 80_000_000,
        max_observation_age_ns: 100_000_000,
        max_source_age_ns: 100_000_000,
        max_operator_lease_ns: 100_000_000,
        protective_exit_ns: 1_000_000,
        lower: [-1.; 22],
        upper: [1.; 22],
        max_command_delta: [0.; 22],
    };
    let mut rt = ChannelRuntime::new(
        "test-boot",
        SlowObserve {
            clock: clock.clone(),
            delay: delay.clone(),
            sequence: 0,
        },
        Some(q),
        None,
    )
    .unwrap()
    .with_clock(Arc::new(move || read.load(Ordering::SeqCst)));
    let b = binding();
    assert!(rt
        .handle(Request::Prepare { binding: b.clone() }, 100)
        .error
        .is_none());
    clock.store(2_000_100, Ordering::SeqCst);
    delay.store(true, Ordering::SeqCst);
    let r = rt.handle(
        Request::Permit {
            binding: b,
            operator_expires_ns: 3_000_000,
            human: None,
        },
        2_000_100,
    );
    assert_eq!(
        r.error.as_deref(),
        Some("operator_permit_expired_or_invalid")
    );
}

#[test]
fn sequential_tcp_survives_slow_compute_and_sdk_and_accepts_explicit_stop() {
    use std::{net::TcpListener, sync::{Arc, atomic::{AtomicBool, Ordering}}, thread, time::Duration};
    struct SlowSdk(MockPublisher);
    impl Publisher for SlowSdk {
        fn is_physical(&self) -> bool { false }
        fn observe(&mut self, session: &str, now: u64) -> Result<Observation, String> {
            self.0.observe(session, now)
        }
        fn publish(&mut self, target: &Target, now: u64, deadline: u64) -> Result<[f32; 22], String> {
            thread::sleep(Duration::from_millis(700));
            self.0.publish(target, now, deadline)
        }
        fn protective_exit(&mut self, profile: &str, deadline: u64, now: u64) -> Result<bool, String> {
            self.0.protective_exit(profile, deadline, now)
        }
    }
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let address = listener.local_addr().unwrap();
    let now = monotonic_ns();
    let qualification = Qualification {
        robot_id:"q1".into(), hardware_profile:"mock-hardware".into(), model_package:"mock-model".into(),
        mode:Mode::Motion, validation_id:"offline-test".into(), stop_profile:"mock-finite-stop".into(),
        valid_until_ns:now+10_000_000_000, max_target_age_ns:80_000_000, max_observation_age_ns:80_000_000,
        max_source_age_ns:80_000_000, max_operator_lease_ns:400_000_000, protective_exit_ns:500_000_000,
        lower:[-1.;22], upper:[1.;22], max_command_delta:[0.;22],
    };
    let runtime = ChannelRuntime::new("test-boot", SlowSdk(MockPublisher::new()), Some(qualification), None).unwrap();
    let quit = Arc::new(AtomicBool::new(false));
    let done = quit.clone();
    let key = [81u8;32];
    let server = thread::spawn(move || serve(listener, runtime, ServerConfig {
        key:key.to_vec(), principal:"policy".into(), allow_non_loopback:false,
    }, done).unwrap());
    let mut client = V3Client::connect(address, &key, "policy").unwrap();
    assert!(client.request(Request::Prepare {binding:binding()}).unwrap().error.is_none());
    for sequence in 1..=2 {
        let (_, now) = client.runtime_now_bounds().unwrap();
        let observation = client.request(Request::Permit {
            binding:binding(),operator_expires_ns:now+300_000_000,human:None,
        }).unwrap().observation.unwrap();
        let (_, now) = client.runtime_now_bounds().unwrap();
        let target = Target {
            version:VERSION, binding:binding(), sequence, observation_sequence:observation.sequence,
            source_sequence:None, deadlines:Deadlines {
                generated_at_ns:now, target_expires_ns:now+40_000_000,
                observation_expires_ns:now+70_000_000,operator_expires_ns:now+200_000_000,source_expires_ns:None,
            },native_target:[0.1;22],policy_action:[0.;29],moving:true,
        };
        thread::sleep(Duration::from_millis(700));
        let response = client.request(Request::Target {target}).unwrap();
        assert!(response.error.is_none(),"{:?}",response.error);
        assert_eq!(response.receipt.unwrap().sequence, sequence);
    }
    assert!(client.request(Request::Fence {binding:binding()}).unwrap().stopped);
    drop(client);
    thread::sleep(Duration::from_millis(20));
    let mut client = V3Client::connect(address, &key, "policy").unwrap();
    assert_eq!(client.request(Request::Observe).unwrap().state,"disarmed");
    drop(client);
    quit.store(true, Ordering::Release);
    server.join().unwrap();
}

#![cfg(feature = "supermimic")]
//! Software-only controller/protocol tests. The peer publishes fixed synthetic
//! observations, records authenticated requests, and never connects to an SDK.
use edge_core::{
    execution::{Binding, Mode, SourceKind},
    execution_wire::{
        monotonic_ns, read_frame, write_frame, Envelope, Message, Observation, ReplayGuard,
        Request, Response, MAX_REQUEST_LEASE_NS, WIRE_VERSION,
    },
};
use policy_runner::adapters::blinkmorph::service::{Command, Config, Controller, Snapshot};
use std::{
    fs::OpenOptions,
    io::Write,
    net::{Shutdown, SocketAddr, TcpListener, TcpStream},
    os::unix::fs::OpenOptionsExt,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
const KEY: [u8; 32] = [0x69; 32];
const PRINCIPAL: &str = "standing-controller-test";
#[derive(Clone, Copy)]
enum SampleMode {
    Fresh,
    Native,
    Replay,
    Stale,
    Future,
    OldSession,
    OutsidePose,
}
#[derive(Clone)]
struct Exchange {
    startup: bool,
    request: Request,
    response: Response,
}
struct PeerState {
    startup_pending: bool,
    session: u64,
    disconnect: bool,
    binding: Option<Binding>,
    fenced: bool,
    stopped: bool,
    mode: SampleMode,
    after_fence: Option<SampleMode>,
    sequence: u64,
    exchanges: Vec<Exchange>,
}
struct Peer {
    addr: SocketAddr,
    state: Arc<Mutex<PeerState>>,
    quit: Arc<AtomicBool>,
    join: Option<thread::JoinHandle<()>>,
}
impl Peer {
    fn spawn(q: [f32; 22]) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        listener.set_nonblocking(true).unwrap();
        let state = Arc::new(Mutex::new(PeerState {
            startup_pending: true,
            session: 1,
            disconnect: false,
            binding: None,
            fenced: false,
            stopped: true,
            mode: SampleMode::Fresh,
            after_fence: None,
            sequence: 0,
            exchanges: vec![],
        }));
        let quit = Arc::new(AtomicBool::new(false));
        let worker_state = state.clone();
        let worker_quit = quit.clone();
        let join = thread::spawn(move || {
            while !worker_quit.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        let _ = connection(stream, &worker_state, &worker_quit, q);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(2))
                    }
                    Err(e) => panic!("test loopback accept: {e}"),
                }
            }
        });
        Self {
            addr,
            state,
            quit,
            join: Some(join),
        }
    }
    fn exchanges(&self) -> Vec<Exchange> {
        self.state.lock().unwrap().exchanges.clone()
    }
    fn prepares(&self) -> Vec<Binding> {
        self.exchanges()
            .into_iter()
            .filter(|e| !e.startup)
            .filter_map(|e| match e.request {
                Request::Prepare { binding } | Request::PrepareNext { binding } => Some(e.response.prepared_binding.unwrap_or(binding)),
                _ => None,
            })
            .collect()
    }
    fn observe_count(&self) -> usize {
        self.exchanges()
            .iter()
            .filter(|e| matches!(e.request, Request::Observe))
            .count()
    }
    fn wait_observes(&self, additional: usize) {
        let initial = self.observe_count();
        wait_until(
            || self.observe_count() >= initial + additional,
            "authenticated observations did not continue",
        );
    }
    fn assert_no_motion_requests(&self) {
        assert!(
            self.exchanges()
                .iter()
                .all(|e| !matches!(e.request, Request::Target { .. } | Request::Permit { .. })),
            "operator-unheld controller sent a motion request"
        );
    }
    fn restart(&self) {
        let mut s = self.state.lock().unwrap();
        s.session += 1;
        s.startup_pending=true;
        s.disconnect = true;
        s.binding = None;
        s.fenced = false;
        s.stopped = true;
        s.mode = SampleMode::Fresh;
    }
}
impl Drop for Peer {
    fn drop(&mut self) {
        self.quit.store(true, Ordering::Release);
        if let Some(join) = self.join.take() {
            join.join().unwrap();
        }
    }
}
fn envelope(connection: &str, sequence: u64, body: Message) -> Envelope {
    let now = monotonic_ns();
    Envelope {
        version: WIRE_VERSION,
        connection: connection.into(),
        principal: "runtime".into(),
        sequence,
        sent_at_ns: now,
        expires_at_ns: now.saturating_add(MAX_REQUEST_LEASE_NS),
        echo: None,
        body,
    }
}
fn connection(
    mut stream: TcpStream,
    state: &Mutex<PeerState>,
    quit: &AtomicBool,
    q: [f32; 22],
) -> Result<(), String> {
    stream.set_nodelay(true).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_millis(300)))
        .unwrap();
    stream
        .set_write_timeout(Some(Duration::from_millis(100)))
        .unwrap();
    let session = {
        let mut s = state.lock().unwrap();
        s.disconnect = false;
        format!("test-runtime-{}", s.session)
    };
    let connection = format!("test-{:032x}", rand::random::<u128>());
    let challenge = envelope(
        &connection,
        1,
        Message::Challenge {
            runtime_session: session.clone(),
        },
    );
    write_frame(&mut stream, &challenge, &KEY)?;
    let hello = read_frame(&mut stream, &KEY)?;
    let received = monotonic_ns();
    let echo = hello.echo.as_ref().ok_or("test hello lacks clock echo")?;
    if hello.connection != connection
        || hello.principal != PRINCIPAL
        || hello.sequence != 1
        || !matches!(hello.body, Message::Hello)
        || echo.runtime_sent_ns != challenge.sent_at_ns
    {
        return Err("test peer handshake rejected".into());
    }
    let welcome = envelope(
        &connection,
        2,
        Message::Welcome {
            runtime_session: session.clone(),
            runtime_challenge_ns: challenge.sent_at_ns,
            client_received_ns: echo.client_received_ns,
            client_sent_ns: hello.sent_at_ns,
            runtime_received_ns: received,
        },
    );
    write_frame(&mut stream, &welcome, &KEY)?;
    let mut replay = ReplayGuard::default();
    replay.accept(1)?;
    while !quit.load(Ordering::Acquire) {
        if state.lock().unwrap().disconnect {
            let _ = stream.shutdown(Shutdown::Both);
            return Ok(());
        }
        let frame = read_frame(&mut stream, &KEY)?;
        let received = monotonic_ns();
        replay.accept(frame.sequence)?;
        if frame.connection != connection
            || frame.principal != PRINCIPAL
            || frame.expires_at_ns <= received
        {
            return Err("test peer request identity/deadline rejected".into());
        }
        let Message::Request(request) = frame.body else {
            return Err("test peer expected request".into());
        };
        let response = {
            let mut s = state.lock().unwrap();
            let startup=matches!(request,Request::PrepareNext { .. }) && s.startup_pending;
            if startup { s.startup_pending=false; }
            match &request {
                Request::Prepare { binding } => {
                    s.binding = Some(binding.clone()); s.fenced = false;
                }
                Request::PrepareNext { binding } => {
                    let mut allocated=binding.clone();allocated.control_epoch=s.sequence+1;
                    s.binding=Some(allocated);s.fenced=false;
                }
                Request::Fence { .. } => {
                    s.fenced = true;
                    if let Some(mode) = s.after_fence.take() {
                        s.mode = mode;
                    }
                }
                _ => {}
            }
            s.sequence += 1;
            let now = monotonic_ns();
            let observed = match s.mode {
                SampleMode::Stale => now.saturating_sub(200_000_000).max(1),
                SampleMode::Future => now.saturating_add(200_000_000),
                _ => now,
            };
            let source = match s.mode {
                SampleMode::Native => SourceKind::Native,
                SampleMode::Replay => SourceKind::Replay,
                _ => SourceKind::Synthetic,
            };
            let mut position = q;
            if matches!(s.mode, SampleMode::OutsidePose) {
                position[0] = 2.8;
            }
            let observation = Observation {
                runtime_session: if matches!(s.mode, SampleMode::OldSession) {
                    "unrelated-session".into()
                } else {
                    session.clone()
                },
                sequence: s.sequence,
                observed_at_ns: observed,
                source,
                valid: true,
                q: position,
                qd: [0.; 22],
                gyro: [0.; 3],
                pelvis_quaternion: [1., 0., 0., 0.],
                linear_acceleration: None,
        motor_effort: None,
        world_odometry: None,
            };
            let stopped = if s.fenced {
                s.stopped
            } else {
                s.binding.is_none()
            };
            let phase = if s.fenced {
                if stopped {
                    "disarmed"
                } else {
                    "stopping"
                }
            } else if s.binding.is_some() {
                "ready"
            } else {
                "disarmed"
            };
            let response = Response {
                prepared_binding: if matches!(request,Request::PrepareNext { .. }) {s.binding.clone()} else {None},
                stop_confirmation_basis: None,
                read_only: false,
                diagnostics: None,
                runtime_session: session.clone(),
                runtime_received_ns: received,
                state: phase.into(),
                observation: Some(observation),
                receipt: None,
                stopped,
                error: None,
            };
            s.exchanges.push(Exchange {
                startup,
                request,
                response: response.clone(),
            });
            response
        };
        write_frame(
            &mut stream,
            &envelope(&connection, frame.sequence + 1, Message::Response(response)),
            &KEY,
        )?;
    }
    Ok(())
}
struct Fixture {
    controller: Option<Controller>,
    peer: Peer,
    root: PathBuf,
}
impl Fixture {
    fn new() -> Self { Self::with_split(false) }
    fn with_split(split: bool) -> Self {
        let package = PathBuf::from(
            std::env::var_os("BLINKMORPH_6000_PACKAGE").expect("BLINKMORPH_6000_PACKAGE"),
        );
        let metadata: serde_json::Value =
            serde_json::from_slice(&std::fs::read(package.join("model/q1/q1.json")).unwrap())
                .unwrap();
        let q: [f32; 22] =
            serde_json::from_value(metadata["robot"]["default_joint_pos"].clone()).unwrap();
        let peer = Peer::spawn(q);
        let root = std::env::temp_dir().join(format!(
            "blinkmorph-standing-controller-{}-{:016x}",
            std::process::id(),
            rand::random::<u64>()
        ));
        std::fs::create_dir(&root).unwrap();
        let key_file = root.join("key");
        let mut file = OpenOptions::new()
            .create_new(true)
            .write(true)
            .mode(0o600)
            .open(&key_file)
            .unwrap();
        file.write_all(&KEY).unwrap();
        drop(file);
        let controller = Controller::spawn(Config {
            backend_engine: None,
            world_odometry_topics: None,
            inference_threads: None,
            intra_op_spinning: false,
            cuda_device_id: 0,
            rknn_core_mask: 0,
            preview_from_validation: false,
            split_models: if split {
                let manifest=PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../resources/policies/q1/blinkmorph-split/6000-q1/manifest.json");
                Some(policy_runner::adapters::blinkmorph::split::Config { sha256:policy_runner::integrity::hash(&manifest).unwrap(),manifest })
            } else {None},
            collection: None,
            package,
            package_trust: None,
            runtime: peer.addr,
            key_file,
            principal: PRINCIPAL.into(),
            hardware_profile: "test-no-sdk".into(),
            environment: "mock".into(),
            pico_state: None,
            runtime_feedback_file: None,
            journal: Some(root.join("flight.jsonl")),
        })
        .unwrap();
        wait_snapshot(&controller, |s| s.connected && s.startup_validated);
        Self {
            controller: Some(controller),
            peer,
            root,
        }
    }
    fn controller(&self) -> &Controller {
        self.controller.as_ref().unwrap()
    }
    fn command(&self, command: Command) -> Result<Snapshot, String> {
        for _ in 0..5 {
            match self
                .controller()
                .command(self.controller().snapshot().generation, command.clone())
            {
                Err(error) if error == "stale_control_generation" => {
                    thread::sleep(Duration::from_millis(2))
                }
                result => return result,
            }
        }
        Err("test could not obtain current controller generation".into())
    }
    fn ready(&self) -> Binding {
        let before = self.peer.prepares().len();
        let s = self.command(Command::StandUp).unwrap();
        assert_eq!(s.phase, "ready");
        let prepares = self.peer.prepares();
        assert_eq!(prepares.len(), before + 1);
        prepares.last().unwrap().clone()
    }
    fn pending(&self) -> Binding {
        let old = self.ready();
        self.peer.state.lock().unwrap().stopped = false;
        let s = self.command(Command::StopAndStand).unwrap();
        assert_eq!(s.phase, "stopping");
        assert_eq!(s.standing.stage, "waiting_for_measured_stop");
        old
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        drop(self.controller.take());
        let _ = std::fs::remove_dir_all(&self.root);
    }
}
fn wait_until(mut predicate: impl FnMut() -> bool, description: &str) {
    let start = Instant::now();
    while !predicate() {
        assert!(start.elapsed() < Duration::from_secs(5), "{description}");
        thread::sleep(Duration::from_millis(5));
    }
}
fn wait_snapshot(controller: &Controller, predicate: impl Fn(&Snapshot) -> bool) -> Snapshot {
    let mut snapshot = controller.snapshot();
    wait_until(
        || {
            snapshot = controller.snapshot();
            predicate(&snapshot)
        },
        "controller did not reach expected state",
    );
    snapshot
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH; loopback SDK only"]
fn prepare_stand_accepts_fresh_feedback_outside_the_pose_window_without_motion() {
    let f = Fixture::new();
    f.peer.state.lock().unwrap().mode = SampleMode::OutsidePose;
    let count = f.peer.prepares().len();
    let ready = f.command(Command::PrepareStand).unwrap();
    assert_eq!(ready.phase, "ready");
    assert_eq!(ready.standing.stage, "awaiting_pose");
    assert_eq!(f.peer.prepares().len(), count + 1);
    for command in [Command::StandUp, Command::Start] {
        let error = f.command(command).unwrap_err();
        let details = error.strip_prefix("standing_pose_outside_half_squat_window:").unwrap();
        let details: serde_json::Value = serde_json::from_str(details).unwrap();
        assert_eq!(details["joints"][0]["name"], "left_hip_pitch_joint");
        assert_eq!(f.controller().snapshot().phase, "ready");
    }
    f.peer.state.lock().unwrap().mode = SampleMode::Fresh;
    let matched = f.command(Command::StandUp).unwrap();
    assert_eq!(matched.phase, "ready");
    assert_ne!(matched.standing.stage, "awaiting_pose");
    assert_eq!(f.peer.prepares().len(), count + 1);
    f.peer.assert_no_motion_requests();
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn mock_standing_never_prepares_from_native_observation_after_fence() {
    let f = Fixture::new();
    f.ready();
    f.peer.state.lock().unwrap().after_fence = Some(SampleMode::Native);
    let result = f.command(Command::StopAndStand);
    assert!(
        result.is_err(),
        "mock controller accepted native standing observation"
    );
    assert_eq!(
        f.peer.prepares().len(),
        1,
        "mock standing sent a second Prepare using native observation"
    );
    f.peer.assert_no_motion_requests();
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn standing_ready_and_start_without_operator_never_send_a_motion_request() {
    let f = Fixture::new();
    f.ready();
    assert_eq!(
        f.command(Command::Start).unwrap_err(),
        "hold_operator_input_before_start"
    );
    f.peer.wait_observes(3);
    assert_eq!(f.controller().snapshot().phase, "ready");
    assert_eq!(f.peer.prepares().len(), 1);
    f.peer.assert_no_motion_requests();
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn standing_continuation_waits_for_measured_stop_then_prepares_a_new_epoch() {
    let f = Fixture::new();
    let old = f.pending();
    f.peer.wait_observes(3);
    assert_eq!(
        f.peer.prepares().len(),
        1,
        "a new task was prepared before measured stop"
    );
    assert!(f.peer.exchanges().iter().any(
        |e| matches!(&e.request,Request::Fence {binding} if binding==&old) && !e.response.stopped
    ));
    f.peer.state.lock().unwrap().stopped = true;
    let ready = wait_snapshot(f.controller(), |s| s.phase == "ready");
    let prepares = f.peer.prepares();
    assert_eq!(prepares.len(), 2);
    let new = &prepares[1];
    assert_eq!(new.runtime_session, old.runtime_session);
    assert!(new.control_epoch > old.control_epoch);
    assert!(new.task_generation > old.task_generation);
    assert_eq!(
        new.task_generation, ready.generation,
        "public generation must retire pending-task commands when the new task becomes ready"
    );
    let exchanges = f.peer.exchanges();
    let fence = exchanges
        .iter()
        .position(|e| matches!(&e.request,Request::Fence {binding} if binding==&old))
        .unwrap();
    let prepare = exchanges
        .iter()
        .rposition(|e| e.response.prepared_binding.as_ref()==Some(new) || matches!(&e.request,Request::Prepare {binding} if binding==new))
        .unwrap();
    assert!(exchanges[fence + 1..prepare]
        .iter()
        .any(|e| e.response.stopped
            && e.response.state == "disarmed"
            && e.response.observation.as_ref().is_some_and(|o| o.valid
                && o.source == SourceKind::Synthetic
                && o.runtime_session == old.runtime_session)));
    f.peer.assert_no_motion_requests();
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn operator_release_and_stop_each_cancel_waiting_standing_continuation() {
    let f = Fixture::new();
    for cancel in [Command::OperatorInput { held: false }, Command::Stop] {
        f.pending();
        f.peer.wait_observes(2);
        let before = f.peer.prepares().len();
        f.command(cancel).unwrap();
        f.peer.state.lock().unwrap().stopped = true;
        wait_snapshot(f.controller(), |s| s.phase == "disarmed");
        f.peer.wait_observes(3);
        assert_eq!(
            f.peer.prepares().len(),
            before,
            "cancelled standing intent resumed after stop confirmation"
        );
        f.peer.assert_no_motion_requests();
    }
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn restarted_runtime_never_inherits_the_old_pending_standing_request() {
    let f = Fixture::new();
    let old = f.pending();
    f.peer.wait_observes(2);
    let before = f.peer.prepares().len();
    f.peer.restart();
    let reconnected = wait_snapshot(f.controller(), |s| {
        s.connected && s.runtime_session.as_deref() == Some("test-runtime-2")
    });
    assert_ne!(
        reconnected.runtime_session.as_deref(),
        Some(old.runtime_session.as_str())
    );
    f.peer.wait_observes(3);
    assert_eq!(
        f.peer.prepares().len(),
        before,
        "restarted runtime received a Prepare from retired pending intent"
    );
    f.peer.assert_no_motion_requests();
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn standing_rejects_replay_stale_future_and_unrelated_session_observations() {
    let f = Fixture::new();
    for mode in [
        SampleMode::Replay,
        SampleMode::Stale,
        SampleMode::Future,
        SampleMode::OldSession,
    ] {
        f.ready();
        let before = f.peer.prepares().len();
        f.peer.state.lock().unwrap().after_fence = Some(mode);
        assert!(f.command(Command::StopAndStand).is_err());
        assert_eq!(
            f.peer.prepares().len(),
            before,
            "bad source/time/session was used for a new task"
        );
        f.peer.state.lock().unwrap().mode = SampleMode::Fresh;
        wait_snapshot(f.controller(), |s| s.connected);
        f.peer.assert_no_motion_requests();
    }
}
#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn start_matches_current_pose_after_waiting_in_ready() {
    let f = Fixture::new();
    f.ready();
    f.peer.state.lock().unwrap().mode = SampleMode::OutsidePose;
    f.command(Command::OperatorInput { held: true }).unwrap();
    assert!(
        f.command(Command::Start).is_err(),
        "Start used the old ready-time entry pose"
    );
    f.command(Command::OperatorInput { held: false }).unwrap();
    f.peer.wait_observes(2);
    assert_eq!(f.peer.prepares().len(), 1);
    f.peer.assert_no_motion_requests();
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and ORT_DYLIB_PATH"]
fn stopped_standing_requires_an_ordinary_clip_before_ordinary_motion_prepare() {
    let f = Fixture::new();
    f.ready();
    f.command(Command::Stop).unwrap();
    let before = f.peer.prepares().len();
    assert!(
        f.command(Command::Prepare { mode: Mode::Motion }).is_err(),
        "ordinary motion preparation accepted a retired standing task as a clip"
    );
    assert_eq!(
        f.peer.prepares().len(),
        before,
        "ordinary Prepare was sent before selecting an ordinary motion"
    );
    f.peer.assert_no_motion_requests();
}

#[test]
#[ignore="requires local models and ORT_DYLIB_PATH; loopback fake SDK only"]
fn split_mode_switch_requires_no_robot_targets_and_standing_returns_to_motion() {
    let f=Fixture::with_split(true);
    let state=f.command(Command::SwitchMode(edge_core::execution::Mode::HumanH1)).unwrap();
    assert_eq!(state.mode,edge_core::execution::Mode::HumanH1);
    assert!(f.controller().snapshot().model_artifacts["human_h1_sha256"].as_str().is_some());
    assert!(f.command(Command::Prepare { mode:edge_core::execution::Mode::HumanH1 }).is_err(),"missing native source must not be promoted");
    f.ready();let state=wait_snapshot(f.controller(), |s| s.mode==edge_core::execution::Mode::Motion && s.phase=="ready");assert_eq!(state.mode,edge_core::execution::Mode::Motion);
    f.peer.assert_no_motion_requests();
}

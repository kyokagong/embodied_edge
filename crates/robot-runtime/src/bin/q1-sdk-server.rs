//! Concrete Q1 SDK/v3 server. Startup without --enable-publisher creates only subscriptions.
use clap::Parser;
use edge_core::execution_wire::monotonic_ns;
use robot_runtime::{
    execution_v3::{serve, ChannelRuntime, ServerConfig},
    execution_v3_q1::ros,
    q1_sdk_entry::{
        finite_exit_deadlines, preflight_readonly_transport, preflight_sdk_entry,
        read_local_evidence, DampingExit,
    },
    q1_sdk_source::{ros::Q1RosSource, runtime_now_ns, unix_now_ns},
};
use std::{
    cell::{Cell, RefCell},
    net::TcpListener,
    path::PathBuf,
    rc::Rc,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};
const NODE_NAME: &str = "q1_sdk_execution_v3";
#[derive(Parser)]
#[command(
    about = "Real Q1 SDK/v3 server; read-only unless explicitly enabled with pinned local SDK evidence"
)]
struct Args {
    #[arg(long)]
    config: PathBuf,
    #[arg(long)]
    config_sha256: Option<String>,
    /// Authenticated raw telemetry only; never creates a command publisher.
    #[arg(long, requires_all=["key_file","principal"], conflicts_with="enable_publisher")]
    readonly_bind: Option<std::net::SocketAddr>,
    #[arg(long, requires = "readonly_bind")]
    key_file: Option<PathBuf>,
    #[arg(long, requires = "readonly_bind")]
    principal: Option<String>,
    #[arg(long)]
    enable_publisher: bool,
    /// Parse/check local files and exit before any ROS context or publisher exists.
    #[arg(long)]
    preflight_only: bool,
    /// Private latest SDK telemetry cache; display only, never a control input.
    #[arg(long, requires = "telemetry_journal")]
    telemetry_file: Option<PathBuf>,
    /// Bounded rotating sensor/publication journal, also available without writes.
    #[arg(long)]
    telemetry_journal: Option<PathBuf>,
    /// Read-only defaults to 10 seconds; enabled server runs until signal if omitted.
    #[arg(long)]
    seconds: Option<u64>,
}
struct RealIo {
    node: r2r::Node,
    source: Q1RosSource,
    telemetry: Option<robot_runtime::telemetry::Sink>,
    telemetry_tx: Option<std::sync::mpsc::SyncSender<(robot_runtime::q1_sdk_source::SourceDiagnostics, u64)>>,
    telemetry_at: u64,
    telemetry_error: Arc<std::sync::Mutex<Option<String>>>,
}
struct ReadOnlyIo(Rc<RefCell<RealIo>>);
impl robot_runtime::execution_v3::Publisher for ReadOnlyIo {
    fn is_physical(&self) -> bool {
        true
    }
    fn readonly_diagnostics(&mut self, now: u64) -> Result<serde_json::Value, String> {
        let mut io = self.0.borrow_mut();
        io.poll(now);
        let mut value = serde_json::to_value(io.source.cache.diagnostics(monotonic_ns()))
            .map_err(|e| e.to_string())?;
        if let Some(sink) = &io.telemetry {
            value["telemetry_logging"] = sink.status();
        }
        if let Some(error) = io.telemetry_error.lock().ok().and_then(|g| g.clone()) {
            value["telemetry_error"] = serde_json::Value::String(error);
        }
        Ok(value)
    }
    fn observe(
        &mut self,
        _: &str,
        _: u64,
    ) -> Result<edge_core::execution_wire::Observation, String> {
        Err("raw_sdk_diagnostics_are_not_control_observations".into())
    }
    fn publish(
        &mut self,
        _: &edge_core::execution::Target,
        _: u64,
        _: u64,
    ) -> Result<[f32; 22], String> {
        Err("readonly_sdk_has_no_command_publisher".into())
    }
    fn protective_exit(&mut self, _: &str, _: u64, _: u64) -> Result<bool, String> {
        Err("readonly_sdk_cannot_claim_physical_stop".into())
    }
}
impl RealIo {
    fn poll(&mut self, now: u64) {
        self.source.poll(&mut self.node, now);
        let now = monotonic_ns();
        if now.saturating_sub(self.telemetry_at) >= 100_000_000 {
            if let Some(tx) = &self.telemetry_tx {
                if let Ok(unix_ns) = unix_now_ns() {
                    let _ = tx.try_send((self.source.cache.diagnostics(now), unix_ns / 1_000_000));
                }
            }
            self.telemetry_at = now;
        }
    }
}
fn configure_realtime_thread(target_cpu: usize, fifo_priority: i32) {
    #[cfg(target_os = "linux")]
    unsafe {
        let ncpus = libc::sysconf(libc::_SC_NPROCESSORS_ONLN);
        if ncpus > target_cpu as libc::c_long {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            libc::CPU_ZERO(&mut set);
            libc::CPU_SET(target_cpu, &mut set);
            if libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set) == 0 {
                eprintln!("q1-sdk-server pinned control thread to CPU {target_cpu}");
            }
        }
        let param = libc::sched_param {
            sched_priority: fifo_priority,
        };
        if libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) == 0 {
            eprintln!("q1-sdk-server enabled SCHED_FIFO priority {fifo_priority}");
        }
    }
}
fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
fn run() -> Result<(), String> {
    let args = Args::parse();
    if args.seconds.is_some_and(|s| s == 0 || s > 3600) {
        return Err("seconds_requires_1_to_3600_or_omission".into());
    }
    let readonly_transport = if let Some(bind) = args.readonly_bind {
        let principal = args
            .principal
            .as_deref()
            .ok_or("readonly_principal_missing")?;
        Some((
            bind,
            preflight_readonly_transport(
                bind,
                args.key_file.as_deref().ok_or("readonly_key_missing")?,
                principal,
            )?,
        ))
    } else {
        None
    };
    let validated = preflight_sdk_entry(
        &args.config,
        args.config_sha256.as_deref(),
        args.enable_publisher,
    )?;
    if args.preflight_only {
        println!(
            "{}",
            serde_json::json!({"preflight_valid":true,"publisher_requested":args.enable_publisher,"publisher_created":false,"hardware_command_sent":false,
            "execution_scope":validated.physical.as_ref().map(|p|if p.hardware.operational_service(){"operational_sdk"}else if p.hardware.hoisted_sdk(){"hoisted_sdk"}else if p.hardware.supervised_standing_trial.is_some(){"supervised_standing_trial"}else{"physical_qualified"})})
        );
        return Ok(());
    }
    let config = validated.config;
    let audit_info_only = !std::env::var("EMBODIED_SDK_AUDIT_LEVEL")
        .is_ok_and(|v| v.eq_ignore_ascii_case("debug"));
    let debug = if audit_info_only {
        None
    } else {
        edge_core::debug_log::Recorder::from_env("robot-runtime", serde_json::json!({
            "config_sha256":args.config_sha256,"source":config.source,
            "hardware":validated.physical.as_ref().map(|v| &v.hardware),
            "native_joint_names":edge_core::compat::q1::hardware::NAMES,
            "hal_order":robot_runtime::adapters::q1::execution_v3::HAL_ORDER,
        }))
    };
    // Audit creation belongs to the actual server, never read-only preflight.
    let prepared = if let Some(physical) = validated.physical {
        let w = config.write.as_ref().ok_or("write_configuration_missing")?;
        let audit = Arc::new(
            edge_core::audit::Journal::open_operational_retained(
                &w.audit_file,
                w.audit_max_bytes.min(64 * 1024 * 1024),
            )?
            .with_info_only(audit_info_only)
            .with_debug(debug.clone()),
        );
        audit.record_critical(serde_json::json!({"version":3,"component":"q1_sdk_entry","event":"local_sdk_configuration","source":config.source,"config_sha256":args.config_sha256,"hardware_profile":w.hardware_profile,"operational_evidence":w.operational_evidence,"damping_exit":w.damping_exit}))?;
        Some((
            physical.runtime_session,
            physical.approval,
            physical.hardware,
            physical.qualification,
            physical.key,
            audit,
        ))
    } else {
        None
    };
    let mut node = r2r::Node::create(
        r2r::Context::create().map_err(|e| e.to_string())?,
        NODE_NAME,
        "",
    )
    .map_err(|e| e.to_string())?;
    let source = Q1RosSource::connect(&mut node, config.source)?;
    let telemetry_session = prepared
        .as_ref()
        .map(|p| p.0.clone())
        .unwrap_or_else(|| format!("q1-sdk-readonly-{:032x}", rand::random::<u128>()));
    let telemetry_audit = if let Some(p) = &prepared {
        Some(p.5.clone())
    } else {
        args.telemetry_journal
            .as_ref()
            .map(|p| {
                edge_core::audit::Journal::open_operational_retained(p, 16 * 1024 * 1024).map(
                    |audit| Arc::new(audit.with_info_only(audit_info_only).with_debug(debug.clone())),
                )
            })
            .transpose()?
    };
    let telemetry = telemetry_audit
        .map(|audit| {
            robot_runtime::telemetry::Sink::open(
                args.telemetry_file.as_deref(),
                &telemetry_session,
                audit,
            )
        })
        .transpose()?;
    let publication_telemetry = telemetry.clone();
    let telemetry_error = Arc::new(std::sync::Mutex::new(None));
    let telemetry_tx = telemetry.clone().map(|sink| {
        let (tx, rx) =
            std::sync::mpsc::sync_channel::<(robot_runtime::q1_sdk_source::SourceDiagnostics, u64)>(1);
        let err_slot = telemetry_error.clone();
        let _ = std::thread::Builder::new()
            .name("q1-sdk-telemetry".into())
            .spawn(move || {
                while let Ok((diag, unix_ms)) = rx.recv() {
                    let update = serde_json::to_value(diag)
                        .map_err(|e| e.to_string())
                        .and_then(|value| sink.update_diagnostics(value, unix_ms));
                    if let Err(e) = update {
                        if let Ok(mut g) = err_slot.lock() {
                            *g = Some(e);
                        }
                    }
                }
            });
        tx
    });
    let shared = Rc::new(RefCell::new(RealIo {
        node,
        source,
        telemetry,
        telemetry_tx,
        telemetry_at: 0,
        telemetry_error,
    }));
    let Some((session, approval, hardware, q, key, audit)) = prepared else {
        if let Some((bind, key)) = readonly_transport {
            let listener = TcpListener::bind(bind).map_err(|e| e.to_string())?;
            let session = telemetry_session;
            let runtime = ChannelRuntime::read_only(&session, ReadOnlyIo(shared))?;
            let quit = Arc::new(AtomicBool::new(false));
            install_shutdown(quit.clone())?;
            if let Some(seconds) = args.seconds {
                let quit = quit.clone();
                std::thread::spawn(move || {
                    std::thread::sleep(Duration::from_secs(seconds));
                    quit.store(true, Ordering::Release);
                });
            }
            eprintln!(
                "Q1 SDK read-only v3 listening on {bind}; session {session}; no command publisher"
            );
            return serve(
                listener,
                runtime,
                ServerConfig {
                    principal: args.principal.ok_or("readonly_principal_missing")?,
                    key,
                    allow_non_loopback: false,
                },
                quit,
            );
        }
        let start = Instant::now();
        let mut report = Instant::now();
        let seconds = args.seconds.unwrap_or(10);
        while start.elapsed() < Duration::from_secs(seconds) {
            let now = runtime_now_ns();
            shared.borrow_mut().poll(now);
            if report.elapsed() >= Duration::from_millis(100) {
                println!(
                    "{}",
                    serde_json::to_string(&shared.borrow().source.cache.diagnostics(now))
                        .map_err(|e| e.to_string())?
                );
                report = Instant::now();
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        println!(
            "{}",
            serde_json::to_string(&shared.borrow().source.cache.diagnostics(runtime_now_ns()))
                .map_err(|e| e.to_string())?
        );
        return Ok(());
    };
    let w = config.write.ok_or("write_configuration_missing")?;
    // Normal service provisioning creates only a dormant, exclusive writer.
    // Sensor and mechanical validity are checked by observe/prepare/publish.
    // Legacy trial startup retains its original live entry validation.
    if !hardware.operational_service() {
        // Let discovery settle and collect real sensor data before publisher creation.
        let warm = Instant::now();
        let startup_state = loop {
            shared.borrow_mut().poll(monotonic_ns());
            // DDS subscriptions may discover the already-running HAL after the
            // minimum settle interval. Missing initial frames are not a permanent
            // execution fault. Never create a publisher before real data qualifies.
            if warm.elapsed().as_nanos() >= w.discovery_settle_ns as u128 {
                match shared.borrow().source.cache.motor_state(monotonic_ns()) {
                    Ok(state) => break state,
                    Err(error) if warm.elapsed() >= Duration::from_secs(10) => return Err(error),
                    Err(_) => {}
                }
            }
            std::thread::sleep(Duration::from_millis(2));
        };
        // Trial pose is checked by the SDK owner before creating even a dormant
        // publisher, then checked again at every observation and first handoff.
        if hardware.supervised_standing_trial.is_some() && !hardware.operational_service() {
            hardware.validate_state(&startup_state, monotonic_ns())?;
        }
    }
    if !shared
        .borrow()
        .node
        .get_publishers_info_by_topic(&w.command_topic, false)
        .map_err(|e| e.to_string())?
        .is_empty()
    {
        return Err("q1_existing_sdk_command_publisher_blocks_takeover".into());
    }
    let exclusive_io = shared.clone();
    let sample_io = shared.clone();
    let exit_io = shared.clone();
    let evidence_path = args.config.clone();
    let evidence_digest = args.config_sha256.clone().ok_or("config_digest_missing")?;
    let evidence = w.operational_evidence.clone();
    let ownership_hardware = hardware.clone();
    let command_topic = w.command_topic.clone();
    let publisher_created = Rc::new(Cell::new(false));
    let graph_stage = publisher_created.clone();
    let exclusive_cache: Rc<Cell<(u64, bool)>> = Rc::new(Cell::new((0, false)));
    const EXCLUSIVE_RECHECK_NS: u64 = 500_000_000;
    let exclusive = move || {
        let now_mono = monotonic_ns();
        let (cached_at, cached_ok) = exclusive_cache.get();
        if graph_stage.get()
            && cached_ok
            && cached_at != 0
            && now_mono.saturating_sub(cached_at) < EXCLUSIVE_RECHECK_NS
        {
            return true;
        }
        if read_local_evidence(&evidence_path, &evidence_digest).is_err()
            || unix_now_ns()
                .and_then(|now| evidence.validate_for_profile(&ownership_hardware, now))
                .is_err()
        {
            exclusive_cache.set((now_mono, false));
            return false;
        }
        // ros::connect owns a mutable node borrow while invoking this callback
        // during construction. The immediately preceding graph preflight proved
        // absence of other publishers; subsequent checks query the live graph.
        if !graph_stage.get() {
            return true;
        }
        let io = exclusive_io.borrow();
        let ok = match io.node.get_publishers_info_by_topic(&command_topic, false) {
            Ok(peers) => {
                peers.len() == 1
                    && peers[0].node_name == NODE_NAME
                    && peers[0].node_namespace == "/"
            }
            Err(_) => false,
        };
        exclusive_cache.set((now_mono, ok));
        ok
    };
    let sample_audit = audit.clone();
    let mut logged_sequence = 0;
    let mut logged_sample_at = 0;
    let mut last_settled_sample = None;
    let sample = move |_: u64| {
        let now = monotonic_ns();
        let mut io = sample_io.borrow_mut();
        let previous = io
            .source
            .cache
            .motor_state(now)
            .ok()
            .or_else(|| last_settled_sample.clone());
        io.poll(now);
        // Display/cache/logging health is diagnostic, never a sensor validity input.
        let polled = monotonic_ns();
        let result = io.source.cache.motor_state_without_wait(polled, previous);
        if let Ok(state) = &result {
            last_settled_sample = Some(state.clone());
        }
        let sequence = result.as_ref().ok().map(|s| s.sequence);
        if result.is_err()
            || (!sample_audit.is_info_only()
                && sequence.is_some_and(|seq| seq != logged_sequence)
                && polled.saturating_sub(logged_sample_at) >= 20_000_000)
        {
            // Raw SDK diagnostics at 50Hz; full policy observations stay at model cadence.
            let d = io.source.cache.diagnostics(monotonic_ns());
            let row = serde_json::json!({"version":3,"component":"q1_sdk_entry","event":"sdk_source_sample","at_ns":monotonic_ns(),"poll_elapsed_ns":polled.saturating_sub(now),"used_prior_settled_pair":result.as_ref().is_ok_and(|s|s.sequence!=d.sequence),"diagnostics":d,"error":result.as_ref().err()});
            if result.is_err() {
                sample_audit.record_critical(row)?;
            } else {
                sample_audit.record(row)?;
            }
            logged_sequence = sequence.unwrap_or(logged_sequence);
            logged_sample_at = polled;
        }
        result
    };
    let exit_config = w.damping_exit.clone();
    let exit_hardware = hardware.clone();
    let exit_audit = audit.clone();
    let mut exit = DampingExit::default();
    let protective_exit = move |sink: &mut ros::RosCommandSink,
                                profile: &str,
                                deadline: u64,
                                _: u64| {
        if profile != exit_config.stop_profile {
            return Err("q1_finite_exit_profile_mismatch".into());
        }
        let mut io = exit_io.borrow_mut();
        io.poll(monotonic_ns());
        if let Some(delay) = io.source.cache.publication_settle_delay_ns(monotonic_ns()) {
            std::thread::sleep(std::time::Duration::from_nanos(delay));
        }
        let now = monotonic_ns();
        let state = io.source.cache.motor_state(now)?;
        let (slots, confirmed) =
            exit.prepare(&exit_config, &exit_hardware, &state, now, deadline)?;
        let (handoff_deadline, confirmation_deadline) =
            finite_exit_deadlines(&exit_hardware, &state, deadline, monotonic_ns())?;
        sink.publish_slots_before(&slots, handoff_deadline)?;
        let published = monotonic_ns();
        exit.published(published);
        let basis = if exit_hardware.supervised_standing_trial.is_some() {
            edge_core::execution::StopConfirmationBasis::SdkPublicationCompatibility
        } else {
            edge_core::execution::StopConfirmationBasis::VerifiedMeasurement
        };
        exit_audit.record_critical(serde_json::json!({"version":3,"component":"q1_sdk_entry","event":"finite_damping_exit","at_ns":published,"deadline_ns":deadline,"handoff_deadline_ns":handoff_deadline,"confirmation_deadline_ns":confirmation_deadline,"profile":profile,"observed_state":state,"slots":slots,"observed_stopped":confirmed,"confirmation_basis":basis,"measured_stopped":if exit_hardware.supervised_standing_trial.is_none(){Some(confirmed)}else{None},"device_reported":false}))?;
        if monotonic_ns() >= confirmation_deadline {
            return Err("q1_finite_exit_source_or_stop_deadline_overrun".into());
        }
        Ok(confirmed)
    };
    let publisher = {
        let mut io = shared.borrow_mut();
        ros::connect(
            &mut io.node,
            &w.command_topic,
            approval,
            sample,
            protective_exit,
            exclusive,
        )?
    }
    .with_event_observer(move |value| {
        if let Some(sink) = &publication_telemetry {
            sink.publication_event(value)?;
        }
        Ok(())
    });
    publisher_created.set(true);
    // No command is sent during this wait. Require discovery of exactly this owner.
    let discovery = Instant::now();
    loop {
        shared.borrow_mut().poll(monotonic_ns());
        let peers = shared
            .borrow()
            .node
            .get_publishers_info_by_topic(&w.command_topic, false)
            .map_err(|e| e.to_string())?;
        if peers.len() == 1 && peers[0].node_name == NODE_NAME && peers[0].node_namespace == "/" {
            break;
        }
        if !peers.is_empty() {
            return Err("q1_competing_sdk_publisher_during_discovery".into());
        }
        if discovery.elapsed().as_nanos() >= w.discovery_settle_ns as u128 {
            return Err("q1_own_sdk_publisher_not_discovered".into());
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    let listener = TcpListener::bind(&w.bind).map_err(|e| e.to_string())?;
    let runtime =
        ChannelRuntime::new(&session, publisher, Some(q), w.trusted_source)?.with_audit(audit);
    let quit = Arc::new(AtomicBool::new(false));
    install_shutdown(quit.clone())?;
    if let Some(seconds) = args.seconds {
        let quit = quit.clone();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_secs(seconds));
            quit.store(true, Ordering::Release);
        });
    }
    // Pin writable SDK owner to dedicated big core CPU 5 with SCHED_FIFO priority 50
    // (avoiding CPU 4 used by Agent and CPU 6 used by device_manager).
    configure_realtime_thread(5, 50);
    eprintln!(
        "Q1 SDK execution v3 listening on {}; session {}; local SDK evidence {}, stop profile {}",
        w.bind, session, w.operational_evidence.evidence_id, w.damping_exit.stop_profile
    );
    serve(
        listener,
        runtime,
        ServerConfig {
            principal: w.principal,
            key,
            allow_non_loopback: w.allow_non_loopback,
        },
        quit,
    )
}
fn install_shutdown(quit: Arc<AtomicBool>) -> Result<(), String> {
    let (tx, rx) = std::sync::mpsc::sync_channel(1);
    std::thread::spawn(move || {
        let result = (|| -> Result<(), String> {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .map_err(|e| e.to_string())?;
            rt.block_on(async {
                let mut interrupt =
                    tokio::signal::unix::signal(tokio::signal::unix::SignalKind::interrupt())
                        .map_err(|e| e.to_string())?;
                let mut terminate =
                    tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
                        .map_err(|e| e.to_string())?;
                tx.send(Ok(())).map_err(|e| e.to_string())?;
                tokio::select! {_=interrupt.recv()=>{},_=terminate.recv()=>{}}
                quit.store(true, Ordering::Release);
                Ok(())
            })
        })();
        if let Err(e) = result {
            let _ = tx.try_send(Err(e));
        }
    });
    rx.recv_timeout(Duration::from_secs(1))
        .map_err(|e| e.to_string())?
}

#[cfg(test)]
mod readonly_cli_tests {
    use super::*;
    #[test]
    fn readonly_listener_requires_identity_and_never_combines_with_publisher() {
        let base = [
            "q1-sdk-server",
            "--config",
            "missing.json",
            "--readonly-bind",
            "127.0.0.1:9733",
        ];
        assert!(Args::try_parse_from(base).is_err());
        let mut valid = base.to_vec();
        valid.extend(["--key-file", "private.key", "--principal", "policy"]);
        assert!(Args::try_parse_from(valid.clone()).is_ok());
        valid.push("--enable-publisher");
        assert!(Args::try_parse_from(valid).is_err());
        assert!(Args::try_parse_from([
            "q1-sdk-server",
            "--config",
            "missing.json",
            "--key-file",
            "private.key"
        ])
        .is_err());
    }
}

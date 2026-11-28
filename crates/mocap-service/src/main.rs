use edge_core::mocap::SourceKind;
use mocap_service::{
    health::ReceiverConfig,
    parse::{parse_packet, ParseIdentity, MAX_RAW_BYTES},
    record,
    transport::{Producer, Server},
    wire::{Hello, RawPacket},
};
use serde_json::json;
use std::{
    collections::BTreeMap,
    io::{self, Read},
    path::{Path, PathBuf},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
fn fail(s: impl std::fmt::Display) -> String {
    s.to_string()
}
struct Args {
    values: BTreeMap<String, String>,
}
impl Args {
    fn parse(allowed: &[&str], flags: &[&str]) -> Result<Self, String> {
        let mut args = std::env::args().skip(2);
        let mut values = BTreeMap::new();
        while let Some(key) = args.next() {
            if !allowed.contains(&key.as_str()) && !flags.contains(&key.as_str()) {
                return Err(format!("unknown_option:{key}"));
            }
            let value = if flags.contains(&key.as_str()) {
                String::new()
            } else {
                args.next().ok_or_else(|| format!("missing_value:{key}"))?
            };
            if values.insert(key, value).is_some() {
                return Err("duplicate_option".into());
            }
        }
        Ok(Self { values })
    }
    fn get(&self, key: &str) -> Option<&str> {
        self.values.get(key).map(String::as_str)
    }
    fn required(&self, key: &str) -> Result<&str, String> {
        self.get(key)
            .ok_or_else(|| format!("required_option:{key}"))
    }
    fn number(&self, key: &str, default: u64, min: u64, max: u64) -> Result<u64, String> {
        let n = self
            .get(key)
            .map(|s| {
                s.parse::<u64>()
                    .map_err(|_| format!("invalid_number:{key}"))
            })
            .transpose()?
            .unwrap_or(default);
        if n < min || n > max {
            return Err(format!("number_out_of_range:{key}"));
        }
        Ok(n)
    }
    fn id(&self, key: &str) -> Result<String, String> {
        let s = self.required(key)?;
        if s.is_empty()
            || s.len() > 128
            || !s
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"._-:".contains(&b))
        {
            return Err(format!("invalid_identity:{key}"));
        }
        Ok(s.into())
    }
}
fn read_bounded(path: &Path, limit: usize) -> Result<String, String> {
    let f = std::fs::File::open(path).map_err(fail)?;
    if !f.metadata().map_err(fail)?.is_file() {
        return Err("not_regular_file".into());
    }
    let mut s = String::new();
    f.take((limit + 1) as u64)
        .read_to_string(&mut s)
        .map_err(fail)?;
    if s.len() > limit {
        return Err("file_too_large".into());
    }
    Ok(s)
}
fn token(args: &Args) -> Result<String, String> {
    use std::os::unix::fs::PermissionsExt;
    let path = Path::new(args.required("--token-file")?);
    let meta = std::fs::symlink_metadata(path).map_err(fail)?;
    if !meta.is_file() || meta.permissions().mode() & 0o077 != 0 {
        return Err("token_file_requires_owner_only_permissions".into());
    }
    let s = read_bounded(path, 1025)?;
    let s = s.trim_end_matches(['\r', '\n']);
    if s.len() < 16 || s.len() > 1024 || s.chars().any(char::is_whitespace) {
        return Err("invalid_token_file".into());
    }
    Ok(s.into())
}
fn stream_id() -> String {
    format!(
        "{}-{}",
        std::process::id(),
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos()
    )
}
fn producer(args: &Args, kind: SourceKind) -> Result<Producer, String> {
    let endpoint = args.required("--endpoint")?;
    let suffix = match kind {
        SourceKind::Native => "/v1/mocap/native",
        SourceKind::Replay => "/v1/mocap/replay",
        SourceKind::Synthetic => "/v1/mocap/synthetic",
    };
    if !endpoint.ends_with(suffix) {
        return Err("source_kind_endpoint_mismatch".into());
    }
    Producer::connect(
        endpoint,
        Hello::new(
            token(args)?,
            args.id("--source-id")?,
            args.id("--device-id")?,
            stream_id(),
            kind,
        ),
    )
}
fn receive() -> Result<(), String> {
    let a = Args::parse(
        &[
            "--listen",
            "--token-file",
            "--source-id",
            "--device-id",
            "--record-dir",
            "--seconds",
            "--stop-file",
        ],
        &[],
    )?;
    let stop = a.get("--stop-file").map(PathBuf::from);
    if stop.as_ref().is_some_and(|p| p.exists()) {
        return Err("stop_file_already_exists".into());
    }
    let address = a
        .get("--listen")
        .unwrap_or("127.0.0.1:8770")
        .parse()
        .map_err(|_| "invalid_listen_address")?;
    let seconds = a.number("--seconds", 86400, 1, 86400)?;
    let server = Server::bind(
        address,
        ReceiverConfig::new(token(&a)?, a.id("--source-id")?, a.id("--device-id")?),
        a.get("--record-dir").map(PathBuf::from),
    )?;
    println!(
        "{}",
        json!({"schema":"embodied.mocap.receiver/v1","listen":server.addr().to_string(),"data_ready":false})
    );
    let worker = server.start();
    let end = Instant::now() + Duration::from_secs(seconds);
    while Instant::now() < end {
        if stop.as_ref().is_some_and(|p| p.exists()) {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    worker.stop()
}
fn capture() -> Result<(), String> {
    let a = Args::parse(
        &[
            "--fixture",
            "--endpoint",
            "--token-file",
            "--source-id",
            "--device-id",
            "--sdk",
            "--seconds",
            "--count",
            "--interval-ms",
        ],
        &[],
    )?;
    if let Some(path) = a.get("--fixture") {
        if a.get("--sdk").is_some() {
            return Err("fixture_cannot_load_sdk".into());
        }
        let raw = read_bounded(Path::new(path), MAX_RAW_BYTES)?;
        let device = a.id("--device-id")?;
        let id = ParseIdentity {
            source_kind: SourceKind::Synthetic,
            source_id: a.id("--source-id")?,
            stream_id: stream_id(),
        };
        parse_packet(
            &RawPacket {
                device_id: device.clone(),
                packet_sequence: "1".into(),
                capture_monotonic_ns: "1".into(),
                raw_json: raw.clone(),
            },
            &id,
        )?;
        let count = a.number("--count", 1, 1, 100_000)?;
        let interval = a.number("--interval-ms", 20, 4, 1000)?;
        let seconds = a.number("--seconds", 30, 1, 3600)?;
        let mut p = producer(&a, SourceKind::Synthetic)?;
        let clock = Instant::now();
        let mut sent = 0;
        for seq in 1..=count {
            if clock.elapsed() >= Duration::from_secs(seconds) {
                break;
            }
            p.packet(RawPacket {
                device_id: device.clone(),
                packet_sequence: seq.to_string(),
                capture_monotonic_ns: clock.elapsed().as_nanos().to_string(),
                raw_json: raw.clone(),
            })?;
            sent += 1;
            std::thread::sleep(Duration::from_millis(interval));
        }
        p.goodbye()?;
        println!(
            "{}",
            json!({"source_kind":"synthetic","sent":sent.to_string(),"data_ready":false})
        );
        return Ok(());
    }
    native_capture(&a)
}
#[cfg(not(feature = "native"))]
fn native_capture(_: &Args) -> Result<(), String> {
    Err("native_feature_required".into())
}
#[cfg(feature = "native")]
fn sdk_path(a: &Args) -> Result<PathBuf, String> {
    a.get("--sdk")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("PICO_SDK_LIBRARY").map(PathBuf::from))
        .ok_or_else(|| "sdk_path_required".into())
}
#[cfg(feature = "native")]
fn native_capture(a: &Args) -> Result<(), String> {
    use mocap_service::{
        sdk::{NativeCapture, SDK_STATE},
        wire::Message,
    };
    use std::sync::atomic::Ordering;
    let seconds = a.number("--seconds", 10, 1, 3600)?;
    let device = a.id("--device-id")?;
    let mut p = producer(a, SourceKind::Native)?;
    let sdk = NativeCapture::start(&sdk_path(a)?)?;
    let end = Instant::now() + Duration::from_secs(seconds);
    let mut epoch = 0;
    let mut overflow = 0;
    let mut invalid = 0;
    let mut sequence = 0u64;
    let mut sent = 0u64;
    while Instant::now() < end {
        let next = sdk.recv_timeout(Duration::from_millis(10));
        let current = sdk.context.epoch.load(Ordering::Acquire);
        let o = sdk.context.overflow.load(Ordering::Acquire);
        let i = sdk.context.invalid.load(Ordering::Acquire);
        if current != epoch {
            let reason = if o != overflow {
                "callback_overflow"
            } else if i != invalid {
                "sdk_payload_invalid"
            } else {
                "sdk_server_disconnected"
            };
            p.send(Message::SourceEvent {
                reason: reason.into(),
                overflow: o.saturating_sub(overflow).to_string(),
            })?;
            epoch = current;
            overflow = o;
            invalid = i;
        }
        let Ok(event) = next else { continue };
        if event.epoch != current {
            continue;
        }
        if event.event_type != SDK_STATE {
            continue;
        }
        sequence += 1;
        let (dev, raw) = match event.payload() {
            Ok(p) => p,
            Err(_) => {
                p.send(Message::SourceEvent {
                    reason: "sdk_payload_invalid".into(),
                    overflow: "0".into(),
                })?;
                continue;
            }
        };
        if dev != device {
            continue;
        }
        if sdk
            .context
            .now_ns()
            .saturating_sub(event.capture_monotonic_ns)
            > 100_000_000
        {
            p.send(Message::SourceEvent {
                reason: "sdk_payload_invalid".into(),
                overflow: "0".into(),
            })?;
            continue;
        }
        p.packet(RawPacket {
            device_id: dev,
            packet_sequence: sequence.to_string(),
            capture_monotonic_ns: event.capture_monotonic_ns.to_string(),
            raw_json: raw,
        })?;
        sent += 1;
    }
    p.goodbye()?;
    println!(
        "{}",
        json!({"source_kind":"native","sdk_init_code":sdk.init_code,"sent":sent.to_string(),"callback_overflow":overflow.to_string(),"invalid_callbacks":invalid.to_string(),"data_ready":false,"device_data_observed":sent>0,"lifetime":"process"})
    );
    Ok(())
}
fn replay() -> Result<(), String> {
    let a = Args::parse(
        &[
            "--record-dir",
            "--endpoint",
            "--token-file",
            "--source-id",
            "--device-id",
            "--speed",
            "--seconds",
            "--max-bytes",
        ],
        &["--step"],
    )?;
    let speed = a
        .get("--speed")
        .unwrap_or("1")
        .parse::<f64>()
        .map_err(|_| "invalid_speed")?;
    if !speed.is_finite() || speed <= 0. || speed > 16. {
        return Err("speed_out_of_range".into());
    }
    let seconds = a.number("--seconds", 3600, 1, 3600)?;
    let limit = a.number("--max-bytes", 1_073_741_824, 1, 1_073_741_824)?;
    let deadline = Instant::now() + Duration::from_secs(seconds);
    fn remaining(deadline: Instant) -> Result<Duration, String> {
        deadline
            .checked_duration_since(Instant::now())
            .filter(|d| !d.is_zero())
            .ok_or_else(|| "replay_duration_limit".into())
    }
    fn wait_gap(delta: u64, speed: f64, deadline: Instant) -> Result<(), String> {
        if delta > 10_000_000_000 {
            return Err("replay_gap_exceeds_10_seconds".into());
        }
        let scaled = delta as f64 / 1e9 / speed;
        if !scaled.is_finite() {
            return Err("replay_scaled_gap_invalid".into());
        }
        let wait = Duration::try_from_secs_f64(scaled).map_err(|_| "replay_scaled_gap_invalid")?;
        if wait >= remaining(deadline)? {
            return Err("replay_duration_limit".into());
        }
        let wake = Instant::now()
            .checked_add(wait)
            .ok_or("replay_scaled_gap_invalid")?;
        while let Some(left) = wake.checked_duration_since(Instant::now()) {
            if left.is_zero() {
                break;
            }
            std::thread::sleep(
                left.min(remaining(deadline)?)
                    .min(Duration::from_millis(25)),
            );
        }
        remaining(deadline)?;
        Ok(())
    }
    // A blocked stdin reader never blocks the playback deadline. Its queue and
    // accepted line length are bounded, and process exit releases the worker.
    let step = if a.get("--step").is_some() {
        let (tx, rx) = std::sync::mpsc::sync_channel::<Result<(), String>>(1);
        std::thread::Builder::new()
            .name("mocap-replay-step".into())
            .spawn(move || {
                let stdin = io::stdin();
                let mut input = stdin.lock();
                let mut byte = [0u8; 1];
                let mut length = 0;
                loop {
                    match input.read(&mut byte) {
                        Ok(0) => {
                            let _ = tx.send(Err("replay_step_input_eof".into()));
                            break;
                        }
                        Ok(_) => {
                            length += 1;
                            if length > 256 {
                                let _ = tx.send(Err("replay_step_line_too_long".into()));
                                break;
                            }
                            if byte[0] == b'\n' {
                                if tx.send(Ok(())).is_err() {
                                    break;
                                }
                                length = 0;
                            }
                        }
                        Err(_) => {
                            let _ = tx.send(Err("replay_step_input_error".into()));
                            break;
                        }
                    }
                }
            })
            .map_err(|_| "replay_step_worker_failed")?;
        Some(rx)
    } else {
        None
    };
    let mut p = Some(producer(&a, SourceKind::Replay)?);
    let mut previous = None;
    let mut sent = 0u64;
    let mut events = 0u64;
    let mut records = 0u64;
    let mut last_accepted: Option<(u64, u64)> = None;
    let mut original_stream: Option<String> = None;
    let mut connected_recorded = false;
    let mut ended = false;
    let device = a.id("--device-id")?;
    let inspection = record::visit(Path::new(a.required("--record-dir")?), limit, |r| {
        remaining(deadline)?;
        records += 1;
        if records > 100_000 {
            return Err("replay_record_limit".into());
        }
        if r.event.is_some() && r.raw.is_some() {
            return Err("replay_ambiguous_record".into());
        }
        let now = mocap_service::parse::decimal(&r.receive_monotonic_ns)?;
        if let Some(old) = previous {
            let delta = now
                .checked_sub(old)
                .ok_or("record_receive_time_regressed")?;
            if step.is_none() {
                wait_gap(delta, speed, deadline)?;
            }
        }
        previous = Some(now);
        if let Some(event) = r.event {
            match event.as_str() {
                "source_connected" => {
                    if connected_recorded || sent > 0 || ended {
                        return Err("replay_multiple_streams_unsupported".into());
                    }
                    connected_recorded = true;
                }
                "end_of_stream" => {
                    if ended {
                        return Err("replay_multiple_terminal_events".into());
                    }
                    p.as_mut().ok_or("replay_source_ended")?.goodbye()?;
                    p.take();
                    ended = true;
                }
                "transport_disconnected" => {
                    if ended {
                        return Err("replay_multiple_terminal_events".into());
                    }
                    drop(p.take());
                    ended = true;
                }
                "sdk_server_disconnected"
                | "sdk_device_missing"
                | "sdk_payload_invalid"
                | "callback_overflow"
                | "sdk_callback_status_error"
                | "input_rate_exceeded"
                | "invalid_source_event"
                | "invalid_or_duplicate_json"
                | "invalid_wire_message"
                | "json_depth_exceeded"
                | "binary_message_rejected" => {
                    if ended {
                        return Err("replay_record_after_end".into());
                    }
                    let overflow = r.overflow.ok_or("replay_legacy_event_overflow_unknown")?;
                    mocap_service::parse::decimal(&overflow)?;
                    p.as_mut().ok_or("replay_source_ended")?.send(
                        mocap_service::wire::Message::SourceEvent {
                            reason: event,
                            overflow,
                        },
                    )?;
                    events += 1;
                }
                _ => return Err("replay_unsupported_event".into()),
            }
            return Ok(());
        }
        let raw = r.raw.ok_or("replay_record_has_no_event_or_packet")?;
        if ended {
            return Err("replay_record_after_end".into());
        }
        if r.accepted {
            if raw.device_id != device {
                return Err("record_device_mismatch".into());
            }
            let frame = r.frame.as_ref().ok_or("accepted_record_missing_frame")?;
            if original_stream
                .as_ref()
                .is_some_and(|s| s != &frame.stream_id)
            {
                return Err("replay_multiple_streams_unsupported".into());
            }
            original_stream = Some(frame.stream_id.clone());
            let seq = mocap_service::parse::decimal(&raw.packet_sequence)?;
            let cap = mocap_service::parse::decimal(&raw.capture_monotonic_ns)?;
            if last_accepted.is_some_and(|(s, c)| seq <= s || cap <= c) {
                return Err("record_sequence_or_capture_regressed".into());
            }
            last_accepted = Some((seq, cap));
        } else if r.frame.is_some() {
            return Err("replay_rejected_record_has_frame".into());
        }
        if let Some(step) = &step {
            step.recv_timeout(remaining(deadline)?)
                .map_err(|e| match e {
                    std::sync::mpsc::RecvTimeoutError::Timeout => "replay_duration_limit",
                    std::sync::mpsc::RecvTimeoutError::Disconnected => "replay_step_worker_lost",
                })??;
        }
        remaining(deadline)?;
        // Rejected raw packets must traverse the same parser/state machine too.
        p.as_mut().ok_or("replay_source_ended")?.packet(raw)?;
        sent += 1;
        Ok(())
    })?;
    if inspection.incomplete_tail {
        return Err("replay_incomplete_recording_tail".into());
    }
    if let Some(mut p) = p {
        remaining(deadline)?;
        p.goodbye()?;
    }
    println!(
        "{}",
        json!({"source_kind":"replay","sent":sent.to_string(),"source_events":events.to_string(),"data_ready":false,"ended":true})
    );
    Ok(())
}
fn diagnose() -> Result<(), String> {
    let a = Args::parse(&["--sdk", "--seconds"], &["--native"])?;
    if a.get("--native").is_some() {
        return native_diagnose(&a);
    }
    println!(
        "{}",
        json!({"schema":"embodied.mocap.diagnose/v1","native_feature":cfg!(feature="native"),"device_data_observed":false,"data_ready":false,"sdk_loaded":false,"source_clock":"unverified","profile":"pico-raw-unverified/v1"})
    );
    Ok(())
}
#[cfg(not(feature = "native"))]
fn native_diagnose(_: &Args) -> Result<(), String> {
    Err("native_feature_required".into())
}
#[cfg(feature = "native")]
fn native_diagnose(a: &Args) -> Result<(), String> {
    use mocap_service::sdk::{NativeCapture, SDK_STATE};
    use std::{collections::BTreeSet, sync::atomic::Ordering};
    let seconds = a.number("--seconds", 3, 1, 60)?;
    let sdk = NativeCapture::start(&sdk_path(a)?)?;
    let end = Instant::now() + Duration::from_secs(seconds);
    let mut events = BTreeMap::<u32, u64>::new();
    let mut statuses = BTreeMap::<String, u64>::new();
    let mut devices = BTreeSet::new();
    let mut packets = 0u64;
    while Instant::now() < end {
        if let Ok(e) = sdk.recv_timeout(Duration::from_millis(10)) {
            *events.entry(e.event_type).or_default() += 1;
            *statuses
                .entry(format!("{}:{}", e.event_type, e.status))
                .or_default() += 1;
            if let Some(id) = e.device_id() {
                devices.insert(id.to_string());
            }
            if e.event_type == SDK_STATE {
                packets += 1;
            }
        }
    }
    println!(
        "{}",
        json!({"schema":"embodied.mocap.diagnose/v1","sdk_loaded":true,"sdk_init_code":sdk.init_code,"observed_device_ids":devices,"state_packets":packets.to_string(),"events":events,"event_status_counts":statuses,"callback_overflow":sdk.context.overflow.load(Ordering::Acquire).to_string(),"invalid_callbacks":sdk.context.invalid.load(Ordering::Acquire).to_string(),"device_data_observed":packets>0,"data_ready":false,"lifetime":"process","note":"SDK init success only starts the client; no readiness inferred"})
    );
    Ok(())
}
fn receive_v2() -> Result<(), String> {
    use mocap_service::{v2::Config, v2_transport::Server};
    let a = Args::parse(
        &[
            "--config",
            "--token-file",
            "--listen",
            "--record-dir",
            "--seconds",
            "--stop-file",
        ],
        &[],
    )?;
    let config = Config::load(Path::new(a.required("--config")?))?;
    let stop = a.get("--stop-file").map(PathBuf::from);
    if stop.as_ref().is_some_and(|p| p.exists()) {
        return Err("stop_file_already_exists".into());
    }
    let server = Server::bind(
        a.get("--listen")
            .unwrap_or("127.0.0.1:8773")
            .parse()
            .map_err(|_| "invalid_listen_address")?,
        config,
        token(&a)?,
        a.get("--record-dir").map(Path::new),
    )?
    .with_lifecycle(&PathBuf::from(format!(
        "{}.lifecycle.json",
        a.required("--config")?
    )))?;
    println!(
        "{}",
        json!({"schema":"embodied.mocap.receiver/v2","listen":server.addr().to_string(),"state_path":"/v2/mocap/state","native_sdk_loaded":false})
    );
    let worker = server.start();
    let end = Instant::now() + Duration::from_secs(a.number("--seconds", 86400, 1, 86400)?);
    while Instant::now() < end {
        if stop.as_ref().is_some_and(|p| p.exists()) {
            break;
        }
        std::thread::sleep(Duration::from_millis(25));
    }
    worker.stop()
}
fn fixture_v2() -> Result<(), String> {
    let a = Args::parse(&["--config-out", "--frame-out"], &[])?;
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let c = mocap_service::v2::fixture_config();
    for (path, value) in [
        (
            a.required("--config-out")?,
            serde_json::to_value(&c).map_err(fail)?,
        ),
        (
            a.required("--frame-out")?,
            serde_json::to_value(mocap_service::v2::fixture_frame(
                &c,
                "SYNTHETIC-FIXTURE",
                1,
                1,
            ))
            .map_err(fail)?,
        ),
    ] {
        let mut f = std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(path)
            .map_err(fail)?;
        f.write_all(
            serde_json::to_string_pretty(&value)
                .map_err(fail)?
                .as_bytes(),
        )
        .map_err(fail)?;
    }
    println!(
        "{}",
        json!({"source_kind":"synthetic","human_calibration_verified":false,"native_authorized":false})
    );
    Ok(())
}
fn synthetic_v2() -> Result<(), String> {
    use mocap_service::{
        v2::{fixture_frame, Config},
        v2_transport::OfflineProducer,
    };
    let a = Args::parse(
        &[
            "--config",
            "--token-file",
            "--endpoint",
            "--count",
            "--interval-ms",
        ],
        &[],
    )?;
    let c = Config::load(Path::new(a.required("--config")?))?;
    if c.calibration_status != "synthetic_fixture" {
        return Err("synthetic_command_requires_synthetic_fixture_config".into());
    }
    let stream = stream_id();
    let mut p = OfflineProducer::connect(
        a.required("--endpoint")?,
        token(&a)?,
        &c,
        stream.clone(),
        SourceKind::Synthetic,
    )?;
    let count = a.number("--count", 50, 1, 100_000)?;
    let interval = a.number("--interval-ms", 20, 4, 1000)?;
    let mut accepted = 0;
    for seq in 1..=count {
        let f = fixture_frame(&c, &stream, seq, p.receiver_now());
        let ack = p.packet(f)?;
        if ack["accepted"] == true {
            accepted += 1;
        }
        if seq < count {
            std::thread::sleep(Duration::from_millis(interval));
        }
    }
    p.goodbye()?;
    println!(
        "{}",
        json!({"source_kind":"synthetic","sent":count.to_string(),"accepted":accepted.to_string(),"native_authorized":false})
    );
    Ok(())
}
fn replay_v2() -> Result<(), String> {
    use mocap_service::{
        parse::decimal,
        v2::{visit_records, Config},
        v2_transport::OfflineProducer,
        verified::Frame,
    };
    let a = Args::parse(
        &[
            "--config",
            "--token-file",
            "--endpoint",
            "--record-dir",
            "--seconds",
        ],
        &[],
    )?;
    let c = Config::load(Path::new(a.required("--config")?))?;
    let manifest = read_bounded(
        &Path::new(a.required("--record-dir")?).join("manifest.json"),
        65_536,
    )?;
    let manifest = mocap_service::parse::strict_json(&manifest, 65_536)?;
    if manifest["schema"] != mocap_service::v2::RECORD_SCHEMA {
        return Err("unknown_record_manifest_schema".into());
    }
    let recorded_config: Config = serde_json::from_value(manifest["receiver_config"].clone())
        .map_err(|_| "invalid_recorded_config")?;
    recorded_config.validate()?;
    let stream = stream_id();
    let mut p = OfflineProducer::connect(
        a.required("--endpoint")?,
        token(&a)?,
        &c,
        stream.clone(),
        SourceKind::Replay,
    )?;
    let deadline = Instant::now() + Duration::from_secs(a.number("--seconds", 3600, 1, 3600)?);
    let mut previous = None;
    let mut original_base = None;
    let mut replay_base = None;
    let mut sent = 0;
    let mut accepted = 0;
    let mut recorded_stream = None;
    visit_records(Path::new(a.required("--record-dir")?), |r| {
        if Instant::now() >= deadline {
            return Err("replay_duration_limit".into());
        }
        let at = decimal(
            r["receive_monotonic_ns"]
                .as_str()
                .ok_or("record_time_missing")?,
        )?;
        if let Some(old) = previous {
            let gap = at.checked_sub(old).ok_or("record_time_regressed")?;
            if gap > 10_000_000_000 {
                return Err("replay_gap_exceeds_10_seconds".into());
            }
            let wake = Instant::now() + Duration::from_nanos(gap);
            if wake >= deadline {
                return Err("replay_duration_limit".into());
            }
            while Instant::now() < wake {
                std::thread::sleep(
                    wake.saturating_duration_since(Instant::now())
                        .min(Duration::from_millis(25)),
                );
            }
        }
        previous = Some(at);
        if r["event"] == "transport_disconnected" {
            return Ok(());
        }
        if r["event"] == "source_event" {
            p.source_event(
                r["reason"].as_str().ok_or("record_event_reason_missing")?,
                decimal(
                    r["overflow"]
                        .as_str()
                        .ok_or("record_event_overflow_missing")?,
                )?,
            )?;
            return Ok(());
        }
        let raw = r["raw_json"].as_str().ok_or("record_raw_missing")?;
        let parsed =
            mocap_service::parse::strict_json(raw, mocap_service::verified::MAX_SDK_JSON_BYTES)
                .and_then(|v| {
                    serde_json::from_value::<Frame>(v)
                        .map_err(|_| "replay_invalid_producer_frame".into())
                });
        let mut f = match parsed {
            Ok(f) => f,
            Err(_) if r["accepted"] == false => {
                let ack = p.rejected_wire(r["wire_json"].as_str().ok_or("record_wire_missing")?)?;
                if ack["accepted"] != false {
                    return Err("malformed_replay_unexpectedly_accepted".into());
                }
                sent += 1;
                return Ok(());
            }
            Err(e) => return Err(e),
        };
        if recorded_stream.as_ref().is_some_and(|s| s != &f.stream_id) {
            return Err("replay_multiple_streams_unsupported".into());
        }
        recorded_stream = Some(f.stream_id.clone());
        let from = *original_base.get_or_insert(at);
        let to = *replay_base.get_or_insert_with(|| p.receiver_now());
        // Retain per-point lag, relative timestamps, order, recenter events and calibration identity.
        // This is explicitly a new replay receiver-clock session, never a native clock claim.
        let native_offset = if r["source_kind"] == "native" {
            recorded_config.clock_offset_min_ns as i128
        } else {
            0
        };
        let offset = to as i128 - from as i128 + native_offset;
        let rebase = |t: u64| -> Result<u64, String> {
            u64::try_from(t as i128 + offset).map_err(|_| "replay_clock_rebase_overflow".into())
        };
        for point in &mut f.points {
            point.sample_source_ns = rebase(point.sample_source_ns)?;
        }
        f.deadman.sample_source_ns = rebase(f.deadman.sample_source_ns)?;
        f.stream_id = stream.clone();
        let ack = p.packet(f)?;
        if ack["accepted"] == true {
            accepted += 1;
        }
        sent += 1;
        Ok(())
    })?;
    p.goodbye()?;
    println!(
        "{}",
        json!({"source_kind":"replay","sent":sent.to_string(),"accepted":accepted.to_string(),"native_authorized":false})
    );
    Ok(())
}

fn capture_v2() -> Result<(), String> {
    let a = Args::parse(
        &[
            "--config",
            "--token-file",
            "--endpoint",
            "--sdk",
            "--seconds",
        ],
        &["--enable-native-capture"],
    )?;
    if a.get("--enable-native-capture").is_none() {
        return Err("native_v2_capture_requires_explicit_enable".into());
    }
    native_capture_v2(&a)
}
#[cfg(not(feature = "native"))]
fn native_capture_v2(_: &Args) -> Result<(), String> {
    Err("native_feature_required".into())
}
#[cfg(feature = "native")]
fn native_capture_v2(a: &Args) -> Result<(), String> {
    use mocap_service::{
        native_v2::canonical_callback_frame,
        sdk::{NativeCapture, SDK_STATE},
        v2::Config,
        v2_transport::NativeProducer,
    };
    use std::sync::atomic::Ordering;
    let c = Config::load(Path::new(a.required("--config")?))?;
    let credential = token(a)?;
    let endpoint = a.required("--endpoint")?;
    NativeProducer::validate_credentials(&c, &credential)?;
    NativeProducer::validate_endpoint(endpoint)?;
    let seconds = a.number("--seconds", 10, 1, 3600)?;
    let sdk = NativeCapture::start(Path::new(a.required("--sdk")?))?;
    let end = Instant::now() + Duration::from_secs(seconds);
    let mut publisher: Option<NativeProducer> = None;
    let mut epoch = 0;
    let mut overflow = 0;
    let mut invalid = 0;
    let mut sent = 0u64;
    let mut accepted = 0u64;
    let mut rejected = 0u64;
    while Instant::now() < end {
        let next = sdk.recv_timeout(Duration::from_millis(10));
        let current = sdk.context.epoch.load(Ordering::Acquire);
        let o = sdk.context.overflow.load(Ordering::Acquire);
        let i = sdk.context.invalid.load(Ordering::Acquire);
        if current != epoch {
            let reason = if o != overflow {
                "callback_overflow"
            } else if i != invalid {
                "sdk_payload_invalid"
            } else {
                "sdk_server_disconnected"
            };
            if let Some(p) = &mut publisher {
                p.source_event(reason, o.saturating_sub(overflow))?;
            }
            epoch = current;
            overflow = o;
            invalid = i;
        }
        let Ok(event) = next else { continue };
        if event.epoch != current || event.event_type != SDK_STATE {
            continue;
        }
        let frame = event
            .payload()
            .and_then(|(device, raw)| canonical_callback_frame(&c, &device, &raw));
        let frame = match frame {
            Ok(f)
                if sdk
                    .context
                    .now_ns()
                    .saturating_sub(event.capture_monotonic_ns)
                    <= c.max_age_ns =>
            {
                f
            }
            _ => {
                rejected = rejected.saturating_add(1);
                if let Some(p) = &mut publisher {
                    p.source_event("sdk_payload_invalid", 0)?;
                }
                continue;
            }
        };
        // Preserve the producer's stream and every per-sample source identity/time unchanged.
        if publisher.is_none() {
            publisher = Some(NativeProducer::connect(
                endpoint,
                credential.clone(),
                &c,
                frame.stream_id.clone(),
            )?);
        }
        let ack = publisher
            .as_mut()
            .ok_or("native_publisher_missing")?
            .packet(frame)?;
        sent = sent.saturating_add(1);
        if ack["accepted"] == true {
            accepted = accepted.saturating_add(1);
        } else {
            rejected = rejected.saturating_add(1);
        }
    }
    if let Some(p) = &mut publisher {
        p.goodbye()?;
    }
    println!(
        "{}",
        json!({"schema":"embodied.mocap.capture/v2","source_kind":"native","sent":sent.to_string(),"accepted":accepted.to_string(),"rejected":rejected.to_string(),"callback_overflow":overflow.to_string(),"invalid_callbacks":invalid.to_string(),"sdk_init_code":sdk.init_code,"motor_permission":false})
    );
    Ok(())
}

fn inspect_v2() -> Result<(), String> {
    let a = Args::parse(&["--record-dir"], &[])?;
    let mut packets = 0u64;
    let mut accepted = 0u64;
    let mut rejected = 0u64;
    let records = mocap_service::v2::visit_records(Path::new(a.required("--record-dir")?), |r| {
        if r["raw_json"].is_string() {
            packets += 1;
            if r["accepted"] == true {
                accepted += 1;
            } else {
                rejected += 1;
            }
        }
        Ok(())
    })?;
    println!(
        "{}",
        json!({"schema":"embodied.mocap.inspection/v2","records":records.to_string(),"packets":packets.to_string(),"accepted":accepted.to_string(),"rejected":rejected.to_string(),"digest_verified":true,"complete":true})
    );
    Ok(())
}

fn preview_native() -> Result<(), String> {
    let a = Args::parse(
        &[
            "--sdk",
            "--listen",
            "--seconds",
            "--sample-file",
            "--record-root",
            "--stop-file",
            "--h1-calibration",
        ],
        &["--h1-receive-time", "--auto-reconnect"],
    )?;
    native_preview(&a)
}
#[cfg(not(feature = "native"))]
fn native_preview(_: &Args) -> Result<(), String> {
    Err("native_feature_required".into())
}
#[cfg(feature = "native")]
fn native_preview(a: &Args) -> Result<(), String> {
    use mocap_service::{
        preview::{PreviewServer, PreviewState},
        sdk::{NativeCapture, SDK_DISCONNECT, SDK_MISSING, SDK_STATE, SDK_DEVICE_CONNECT},
    };
    use std::{
        io::Write,
        os::unix::fs::OpenOptionsExt,
        sync::{atomic::Ordering, Arc, Mutex},
    };
    let clock = Instant::now();
    let seconds = a.number("--seconds", 3600, 1, 3600)?;
    let stop = a.get("--stop-file").map(PathBuf::from);
    if stop.as_ref().is_some_and(|p| p.exists()) {
        return Err("stop_file_already_exists".into());
    }

    let state = Arc::new(Mutex::new(PreviewState::new(stream_id())));
    let h1_receive_time = a.get("--h1-receive-time").is_some();
    if h1_receive_time {
        let cal_path = a.get("--h1-calibration").map(PathBuf::from);
        let calibration = cal_path.as_ref().map(|path| {
            let text = read_bounded(path, 16_384)?;
            serde_json::from_value(mocap_service::parse::strict_json(&text, 16_384)?).map_err(fail)
        }).transpose()?;
        let mut locked = state.lock().unwrap();
        locked.enable_h1_receive_time(calibration)?;
        if let Some(path) = cal_path {
            locked.set_calibration_path(path);
        }
    } else if a.get("--h1-calibration").is_some() {
        return Err("h1_calibration_requires_receive_time".into());
    }
    if let Some(root) = a.get("--record-root") {
        state.lock().unwrap().set_record_root(PathBuf::from(root))?;
    }
    let server = PreviewServer::bind(
        a.get("--listen")
            .unwrap_or("127.0.0.1:8773")
            .parse()
            .map_err(|_| "invalid_listen_address")?,
        state.clone(),
        clock,
    )?;
    let mut sample = a
        .get("--sample-file")
        .map(|path| {
            std::fs::OpenOptions::new()
                .create_new(true)
                .write(true)
                .mode(0o600)
                .open(path)
                .map_err(fail)
        })
        .transpose()?;
    let sdk = NativeCapture::start_with_clock(&sdk_path(a)?, clock)?;
    println!(
        "{}",
        json!({"schema":"embodied.mocap.preview-server/v1","listen":server.addr().to_string(),"motor_permission":false,"native_sdk_loaded":true,"preview_path":"/v2/mocap/preview","h1_receive_time":h1_receive_time})
    );
    let mut epoch = 0;
    let mut overflow = 0;
    let mut sequence = 0u64;
    let mut selected_device: Option<String> = None;
    let mut sample_count = 0;
    let mut liveness = mocap_service::preview::ReconnectState::default();
    let mut reconnect = None;
    while clock.elapsed() < Duration::from_secs(seconds)
        && !stop.as_ref().is_some_and(|p| p.exists())
    {
        state
            .lock()
            .unwrap()
            .maintain(clock.elapsed().as_nanos().min(u64::MAX as u128) as u64);
        if state.lock().unwrap().reconnect_requested() {
            reconnect = Some("preview_device_reconnect_required");
            break;
        }
        let idle_since = sdk.context.now_ns();
        if a.get("--auto-reconnect").is_some() {
            if let Some(reason) = liveness.reconnect_reason(idle_since) {
                reconnect = Some(reason);
                break;
            }
        }
        let event = sdk.recv_timeout(Duration::from_millis(10));
        let current = sdk.context.epoch.load(Ordering::Acquire);
        if epoch != current {
            let actual_overflow = sdk.context.overflow.load(Ordering::Acquire);
            let lost = actual_overflow.saturating_sub(overflow);
            state.lock().unwrap().source_lost_with_overflow(
                if lost > 0 {
                    "callback_overflow"
                } else {
                    "sdk_source_epoch_changed"
                },
                lost,
            );
            overflow = actual_overflow;
            epoch = current;
        }
        let Ok(event) = event else {
            state.lock().unwrap().flush_stopped_five_point_recording(idle_since);
            continue;
        };
        if event.epoch != current {
            continue;
        }
        if event.event_type == 4 {
            state.lock().unwrap().service(true);
            continue;
        }
        if event.event_type == SDK_DISCONNECT {
            state.lock().unwrap().service(false);
            selected_device = None;
            liveness.source_lost(sdk.context.now_ns());
            continue;
        }
        if event.event_type == SDK_MISSING {
            state.lock().unwrap().source_lost("device_missing");
            selected_device = None;
            liveness.source_lost(sdk.context.now_ns());
            continue;
        }
        if event.event_type == SDK_DEVICE_CONNECT {
            state.lock().unwrap().service(true);
            continue;
        }
        if event.event_type != SDK_STATE {
            continue;
        }
        if sdk
            .context
            .now_ns()
            .saturating_sub(event.capture_monotonic_ns)
            > 100_000_000
        {
            state.lock().unwrap().source_lost("callback_queue_expired");
            continue;
        }
        let (dev, raw) = match event.payload() {
            Ok(v) => v,
            Err(e) => {
                state.lock().unwrap().source_lost(&e);
                continue;
            }
        };
        if selected_device.as_ref().is_some_and(|id| id != &dev) {
            state
                .lock()
                .unwrap()
                .source_lost("unexpected_second_device");
            continue;
        }
        selected_device.get_or_insert(dev.clone());
        sequence = sequence.saturating_add(1);
        let packet = RawPacket {
            device_id: dev,
            packet_sequence: sequence.to_string(),
            capture_monotonic_ns: event.capture_monotonic_ns.to_string(),
            raw_json: raw,
        };
        if sample_count < 16 {
            if let Some(file) = sample.as_mut() {
                writeln!(file, "{}", serde_json::to_string(&packet).map_err(fail)?)
                    .map_err(fail)?;
                sample_count += 1;
            }
        }
        let mut preview = state.lock().unwrap();
        preview.service(true);
        let now = sdk.context.now_ns();
        if preview.ingest(packet, now).is_ok() {
            liveness.received(now);
        }
    }
    if let Some(file) = sample {
        file.sync_all().map_err(fail)?;
    }
    state.lock().unwrap().finish_recordings(sdk.context.now_ns())?;
    drop(server);
    match reconnect {
        Some(reason) => Err(reason.into()),
        None => Ok(()),
    }
}
fn run() -> Result<(), String> {
    match std::env::args().nth(1).as_deref() {
        Some("capture-v2") => capture_v2(),
        Some("preview-native") => preview_native(),
        Some("inspect-v2") => inspect_v2(),
        Some("receive-v2") => receive_v2(),
        Some("fixture-v2") => fixture_v2(),
        Some("synthetic-v2") => synthetic_v2(),
        Some("replay-v2") => replay_v2(),
        Some("receive") => receive(),
        Some("capture") => capture(),
        Some("replay") => replay(),
        Some("diagnose") => diagnose(),
        Some("inspect") => {
            let a = Args::parse(&["--record-dir", "--max-bytes"], &[])?;
            let i = record::inspect(
                Path::new(a.required("--record-dir")?),
                a.number("--max-bytes", 1_073_741_824, 1, 1_073_741_824)?,
            )?;
            println!("{}", serde_json::to_string(&i).map_err(fail)?);
            Ok(())
        }
        Some("--help") | Some("help") | None => {
            println!("mocap-service receive|capture|inspect|replay|diagnose|receive-v2|fixture-v2|synthetic-v2|replay-v2|inspect-v2|capture-v2|preview-native\nSee docs/teleoperation/2026-11-10-mocap-service.md for explicit identities and local token files.");
            Ok(())
        }
        _ => Err("unknown_command".into()),
    }
}
fn main() {
    if let Err(e) = run() {
        eprintln!("mocap-service: {e}");
        let code = match e.as_str() {
            "preview_sdk_resubscribe_required" => 75,
            "preview_device_reconnect_required" => 76,
            _ => 1,
        };
        std::process::exit(code)
    }
}

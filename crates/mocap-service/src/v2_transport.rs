//! Loopback v2 routes sharing the legacy server's bounded websocket I/O implementation.
use crate::{
    parse::{decimal, strict_json},
    transport::{config as ws_config, DeadlineStream},
    v2::{Config, Receiver, Recorder, RECORD_SCHEMA},
};
use edge_core::mocap::SourceKind;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::{
    io::{Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    path::Path,
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};
use tungstenite::{Message, WebSocket};
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hello {
    pub schema: String,
    pub token: String,
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    pub producer: String,
    pub profile: String,
}
#[derive(Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Input {
    Frame { frame: crate::verified::Frame },
    SourceEvent { reason: String, overflow: String },
    Goodbye,
}
pub struct Server {
    listener: TcpListener,
    receiver: Arc<Mutex<Receiver>>,
    recorder: Option<Arc<Recorder>>,
    token: String,
    clock: Instant,
    stop: Arc<AtomicBool>,
}
pub struct Worker {
    stop: Arc<AtomicBool>,
    join: JoinHandle<Result<(), String>>,
}
fn now(clock: Instant) -> u64 {
    clock.elapsed().as_nanos().min(u64::MAX as u128) as u64
}
impl Server {
    pub fn bind(
        addr: SocketAddr,
        config: Config,
        token: String,
        record: Option<&Path>,
    ) -> Result<Self, String> {
        if !addr.ip().is_loopback() {
            return Err("receiver_requires_loopback".into());
        }
        if token.len() < 16 || token.len() > 1024 || token.chars().any(char::is_whitespace) {
            return Err("invalid_token".into());
        }
        if config
            .native_token_sha256
            .as_ref()
            .is_some_and(|h| h == &format!("{:x}", Sha256::digest(token.as_bytes())))
        {
            return Err("native_and_offline_credentials_must_differ".into());
        }
        let receiver = Receiver::new(config.clone())?;
        let recorder = record
            .map(|p| Recorder::create(p, &config))
            .transpose()?
            .map(Arc::new);
        let listener = TcpListener::bind(addr).map_err(|e| e.to_string())?;
        listener.set_nonblocking(true).map_err(|e| e.to_string())?;
        Ok(Self {
            listener,
            receiver: Arc::new(Mutex::new(receiver)),
            recorder,
            token,
            clock: Instant::now(),
            stop: Arc::new(AtomicBool::new(false)),
        })
    }
    pub fn with_lifecycle(self, path: &Path) -> Result<Self, String> {
        self.receiver
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .attach_lifecycle(path)?;
        Ok(self)
    }
    pub fn addr(&self) -> SocketAddr {
        self.listener.local_addr().expect("bound listener")
    }
    pub fn start(self) -> Worker {
        let stop = self.stop.clone();
        let join = thread::spawn(move || self.run());
        Worker { stop, join }
    }
    fn run(self) -> Result<(), String> {
        let slots = Arc::new(AtomicUsize::new(0));
        let mut threads = Vec::new();
        while !self.stop.load(Ordering::Acquire) {
            match self.listener.accept() {
                Ok((stream, _)) => {
                    if slots.fetch_add(1, Ordering::AcqRel) >= 8 {
                        slots.fetch_sub(1, Ordering::AcqRel);
                        continue;
                    }
                    let rx = self.receiver.clone();
                    let rec = self.recorder.clone();
                    let token = self.token.clone();
                    let stop = self.stop.clone();
                    let clock = self.clock;
                    let count = slots.clone();
                    threads.push(thread::spawn(move || {
                        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                            serve(stream, rx, rec, &token, stop, clock)
                        }));
                        count.fetch_sub(1, Ordering::AcqRel);
                    }));
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    thread::sleep(Duration::from_millis(5))
                }
                Err(e) => return Err(e.to_string()),
            }
            let mut i = 0;
            while i < threads.len() {
                if threads[i].is_finished() {
                    let _ = threads.swap_remove(i).join();
                } else {
                    i += 1;
                }
            }
        }
        for t in threads {
            let _ = t.join();
        }
        if let Some(rec) = self.recorder {
            Arc::try_unwrap(rec)
                .map_err(|_| "recording_still_shared")?
                .finish()?;
        }
        Ok(())
    }
}
impl Worker {
    pub fn stop(self) -> Result<(), String> {
        self.stop.store(true, Ordering::Release);
        self.join.join().map_err(|_| "v2_receiver_panicked")?
    }
}
fn http(s: &mut TcpStream, status: &str, body: &Value) {
    let b = body.to_string();
    let _=write!(s,"HTTP/1.1 {status}\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nConnection: close\r\nContent-Length: {}\r\n\r\n{b}",b.len());
}
fn record(rec: &Option<Arc<Recorder>>, rx: &Arc<Mutex<Receiver>>, value: Value) {
    if let Some(r) = rec {
        if r.push(value).is_err() || r.failed() {
            rx.lock()
                .unwrap_or_else(|e| e.into_inner())
                .recording_failed = true;
        }
    }
}
fn serve(
    mut stream: TcpStream,
    rx: Arc<Mutex<Receiver>>,
    rec: Option<Arc<Recorder>>,
    token: &str,
    stop: Arc<AtomicBool>,
    clock: Instant,
) -> Result<(), String> {
    stream
        .set_read_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    stream
        .set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    let end = Instant::now() + Duration::from_millis(750);
    let mut head = [0; 8193];
    let request = loop {
        if Instant::now() >= end || stop.load(Ordering::Acquire) {
            return Err("http_header_timeout".into());
        }
        match stream.peek(&mut head) {
            Ok(0) => return Ok(()),
            Ok(n) => {
                if n > 8192 {
                    return Err("http_header_too_large".into());
                }
                if let Some(at) = head[..n].windows(4).position(|x| x == b"\r\n\r\n") {
                    break std::str::from_utf8(&head[..at + 4])
                        .map_err(|_| "invalid_http")?
                        .to_string();
                }
                thread::sleep(Duration::from_millis(2));
            }
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                continue
            }
            Err(e) => return Err(e.to_string()),
        }
    };
    let hosts: Vec<_> = request
        .lines()
        .skip(1)
        .filter_map(|x| x.split_once(':'))
        .filter(|(k, _)| k.eq_ignore_ascii_case("host"))
        .map(|(_, v)| v.trim())
        .collect();
    let origin = request
        .lines()
        .skip(1)
        .filter_map(|x| x.split_once(':'))
        .any(|(k, _)| k.eq_ignore_ascii_case("origin"));
    let safe = hosts.len() == 1
        && hosts[0]
            .parse::<tungstenite::http::uri::Authority>()
            .ok()
            .is_some_and(|a| {
                let h = a.host().trim_matches(['[', ']']);
                h.eq_ignore_ascii_case("localhost")
                    || h.parse::<std::net::IpAddr>()
                        .is_ok_and(|ip| ip.is_loopback())
            });
    if !safe || origin {
        stream
            .read_exact(&mut head[..request.len()])
            .map_err(|_| "http_read_failed")?;
        http(
            &mut stream,
            "403 Forbidden",
            &json!({"error":"loopback_host_and_no_origin_required"}),
        );
        return Ok(());
    }
    let path = request
        .lines()
        .next()
        .and_then(|l| l.strip_prefix("GET "))
        .and_then(|l| l.strip_suffix(" HTTP/1.1"))
        .ok_or("invalid_http_request")?;
    if path == "/v2/mocap/state" {
        stream
            .read_exact(&mut head[..request.len()])
            .map_err(|_| "http_read_failed")?;
        http(
            &mut stream,
            "200 OK",
            &rx.lock()
                .unwrap_or_else(|e| e.into_inner())
                .state(now(clock)),
        );
        return Ok(());
    }
    let kind = match path {
        "/v2/mocap/native" => SourceKind::Native,
        "/v2/mocap/synthetic" => SourceKind::Synthetic,
        "/v2/mocap/replay" => SourceKind::Replay,
        _ => {
            stream
                .read_exact(&mut head[..request.len()])
                .map_err(|_| "http_read_failed")?;
            http(&mut stream, "404 Not Found", &json!({"error":"not_found"}));
            return Ok(());
        }
    };
    let mut ws = tungstenite::accept_with_config(
        DeadlineStream::new(stream, stop.clone(), request.len()),
        Some(ws_config()),
    )
    .map_err(|_| "websocket_upgrade_failed")?;
    let hello = ws
        .read()
        .map_err(|_| "hello_read_failed")?
        .into_text()
        .map_err(|_| "hello_text_required")?;
    let hello: Hello =
        serde_json::from_value(strict_json(&hello, 4096)?).map_err(|_| "invalid_hello")?;
    let result = {
        let mut r = rx.lock().unwrap_or_else(|e| e.into_inner());
        let credential_ok = if kind == SourceKind::Native {
            r.config
                .native_token_sha256
                .as_ref()
                .is_some_and(|h| h == &format!("{:x}", Sha256::digest(hello.token.as_bytes())))
        } else {
            hello.token == token
        };
        if hello.schema != "embodied.mocap.transport/v2"
            || !credential_ok
            || hello.source_id != r.config.source_id
            || hello.device_id != r.config.device_id
            || hello.producer != r.config.producer
            || hello.profile != r.config.profile
        {
            Err("source_authentication_or_profile_rejected".to_string())
        } else {
            r.connect(&hello.stream_id, kind, now(clock))
        }
    };
    if let Err(e) = result {
        let _ = ws.send(Message::Text(
            json!({"accepted":false,"reason":e}).to_string().into(),
        ));
        return Err(e);
    }
    struct Connection {
        rx: Arc<Mutex<Receiver>>,
        rec: Option<Arc<Recorder>>,
        clock: Instant,
        kind: SourceKind,
    }
    impl Drop for Connection {
        fn drop(&mut self) {
            self.rx
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .disconnect();
            record(
                &self.rec,
                &self.rx,
                json!({"schema":RECORD_SCHEMA,"event":"transport_disconnected","receive_monotonic_ns":now(self.clock).to_string(),"source_kind":self.kind}),
            );
        }
    }
    let _guard = Connection {
        rx: rx.clone(),
        rec: rec.clone(),
        clock,
        kind,
    };
    ws.get_mut().authenticated();
    ws.send(Message::Text(json!({"type":"hello_ack","accepted":true,"source_kind":kind,"receiver_monotonic_ns":now(clock).to_string(),"source_clock":"offline_receiver_domain_or_trusted_native_config"}).to_string().into())).map_err(|_|"hello_ack_failed")?;
    let mut window = Instant::now();
    let mut count = 0;
    while !stop.load(Ordering::Acquire) {
        let text = match ws.read() {
            Ok(Message::Text(t)) => t,
            Ok(Message::Ping(_)) | Ok(Message::Pong(_)) => continue,
            _ => break,
        };
        if window.elapsed() >= Duration::from_millis(100) {
            window = Instant::now();
            count = 0;
        }
        count += 1;
        if count > 32 {
            break;
        }
        let at = now(clock);
        let parsed = strict_json(&text, 32768).and_then(|v| {
            serde_json::from_value::<Input>(v).map_err(|_| "invalid_v2_message".into())
        });
        let (raw, result) = match parsed {
            Ok(Input::Frame { frame }) => {
                let raw = serde_json::to_string(&frame).map_err(|_| "frame_serialize_failed")?;
                let result = rx
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .packet(&raw, at);
                (Value::String(raw), result)
            }
            Ok(Input::SourceEvent { reason, overflow }) => {
                let valid = matches!(
                    reason.as_str(),
                    "sdk_server_disconnected"
                        | "sdk_device_missing"
                        | "sdk_payload_invalid"
                        | "callback_overflow"
                        | "sdk_callback_status_error"
                ) && decimal(&overflow).is_ok();
                let event_reason = if valid {
                    reason.as_str()
                } else {
                    "invalid_source_event"
                };
                rx.lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .latest_invalid(event_reason);
                record(
                    &rec,
                    &rx,
                    json!({"schema":RECORD_SCHEMA,"event":"source_event","reason":event_reason,"overflow":overflow,"receive_monotonic_ns":at.to_string(),"source_kind":kind}),
                );
                ws.send(Message::Text(
                    json!({"type":"source_event_ack","accepted":valid,"reason":event_reason})
                        .to_string()
                        .into(),
                ))
                .map_err(|_| "source_event_ack_failed")?;
                continue;
            }
            Ok(Input::Goodbye) => break,
            Err(e) => {
                let mut r = rx.lock().unwrap_or_else(|e| e.into_inner());
                r.latest_invalid(&e);
                (Value::String(text.to_string()), Err(e))
            }
        };
        let accepted = result.is_ok();
        let reason = result.as_ref().err().cloned();
        let verified = result.ok();
        record(
            &rec,
            &rx,
            json!({"schema":RECORD_SCHEMA,"receive_monotonic_ns":at.to_string(),"source_kind":kind,"raw_json":raw,"wire_json":text.as_str(),"accepted":accepted,"reason":reason,"verified":verified}),
        );
        ws.send(Message::Text(
            json!({"type":"frame_ack","accepted":accepted,"reason":reason,"verified":verified})
                .to_string()
                .into(),
        ))
        .map_err(|_| "frame_ack_failed")?;
    }
    let _ = ws.close(None);
    Ok(())
}
/// Explicit offline client. It has no SDK path and cannot connect to the native route.
pub struct OfflineProducer {
    socket: WebSocket<TcpStream>,
    receiver_anchor: u64,
    clock: Instant,
}
impl OfflineProducer {
    pub fn connect(
        url: &str,
        token: String,
        c: &Config,
        stream: String,
        kind: SourceKind,
    ) -> Result<Self, String> {
        if kind == SourceKind::Native {
            return Err("offline_producer_cannot_claim_native".into());
        }
        Self::connect_bound(url, token, c, stream, kind)
    }
    fn connect_bound(
        url: &str,
        token: String,
        c: &Config,
        stream: String,
        kind: SourceKind,
    ) -> Result<Self, String> {
        use tungstenite::client::IntoClientRequest;
        let req = url.into_client_request().map_err(|_| "invalid_endpoint")?;
        let suffix = match kind {
            SourceKind::Synthetic => "/v2/mocap/synthetic",
            SourceKind::Replay => "/v2/mocap/replay",
            SourceKind::Native => "/v2/mocap/native",
        };
        if req.uri().scheme_str() != Some("ws")
            || req.uri().query().is_some()
            || req.uri().path() != suffix
            || req
                .uri()
                .authority()
                .is_some_and(|a| a.as_str().contains('@'))
        {
            return Err("offline_endpoint_mismatch".into());
        }
        let host = req
            .uri()
            .host()
            .ok_or("endpoint_host_missing")?
            .trim_matches(['[', ']']);
        let ip = if host.eq_ignore_ascii_case("localhost") {
            std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)
        } else {
            host.parse::<std::net::IpAddr>()
                .map_err(|_| "loopback_required")?
        };
        if !ip.is_loopback() {
            return Err("loopback_required".into());
        }
        let tcp = TcpStream::connect_timeout(
            &SocketAddr::new(ip, req.uri().port_u16().unwrap_or(80)),
            Duration::from_millis(500),
        )
        .map_err(|e| e.to_string())?;
        tcp.set_read_timeout(Some(Duration::from_secs(2)))
            .map_err(|e| e.to_string())?;
        tcp.set_write_timeout(Some(Duration::from_secs(2)))
            .map_err(|e| e.to_string())?;
        let (mut socket, _) = tungstenite::client::client_with_config(req, tcp, Some(ws_config()))
            .map_err(|_| "websocket_connect_failed")?;
        let h = Hello {
            schema: "embodied.mocap.transport/v2".into(),
            token,
            source_id: c.source_id.clone(),
            device_id: c.device_id.clone(),
            stream_id: stream,
            producer: c.producer.clone(),
            profile: c.profile.clone(),
        };
        socket
            .send(Message::Text(
                serde_json::to_string(&h)
                    .map_err(|_| "hello_serialize_failed")?
                    .into(),
            ))
            .map_err(|_| "hello_write_failed")?;
        let ack = socket
            .read()
            .map_err(|_| "hello_read_failed")?
            .into_text()
            .map_err(|_| "hello_rejected")?;
        let ack = strict_json(&ack, 4096)?;
        if ack["accepted"] != true {
            return Err(format!("hello_rejected:{}", ack["reason"]));
        }
        let receiver_anchor = decimal(
            ack["receiver_monotonic_ns"]
                .as_str()
                .ok_or("ack_clock_missing")?,
        )?;
        Ok(Self {
            socket,
            receiver_anchor,
            clock: Instant::now(),
        })
    }
    pub fn receiver_now(&self) -> u64 {
        self.receiver_anchor.saturating_add(now(self.clock))
    }
    pub fn packet(&mut self, frame: crate::verified::Frame) -> Result<Value, String> {
        let text =
            serde_json::to_string(&Input::Frame { frame }).map_err(|_| "serialize_failed")?;
        self.wire_text(&text)
    }
    /// Reproduce a malformed recorded envelope without making it a valid producer frame.
    pub fn rejected_wire(&mut self, text: &str) -> Result<Value, String> {
        if strict_json(text, 32768)
            .and_then(|v| {
                serde_json::from_value::<Input>(v).map_err(|_| "invalid_v2_message".into())
            })
            .is_ok()
        {
            return Err("rejected_wire_must_be_malformed".into());
        }
        self.wire_text(text)
    }
    fn wire_text(&mut self, text: &str) -> Result<Value, String> {
        if text.len() > 32768 {
            return Err("frame_too_large".into());
        }
        self.socket
            .send(Message::Text(text.into()))
            .map_err(|_| "frame_write_failed")?;
        let text = self
            .socket
            .read()
            .map_err(|_| "frame_ack_failed")?
            .into_text()
            .map_err(|_| "invalid_ack")?;
        strict_json(&text, 16384)
    }
    pub fn source_event(&mut self, reason: &str, overflow: u64) -> Result<Value, String> {
        let text = serde_json::to_string(&Input::SourceEvent {
            reason: reason.into(),
            overflow: overflow.to_string(),
        })
        .map_err(|_| "source_event_serialize_failed")?;
        self.wire_text(&text)
    }
    pub fn goodbye(&mut self) -> Result<(), String> {
        self.socket
            .send(Message::Text("{\"type\":\"goodbye\"}".into()))
            .map_err(|_| "goodbye_failed")?;
        let _ = self.socket.close(None);
        Ok(())
    }
}

/// Canonical v2 publisher used by the guarded C ABI capture adapter. No sample metadata is synthesized.
#[cfg(feature = "native")]
pub struct NativeProducer {
    inner: OfflineProducer,
}
#[cfg(feature = "native")]
impl NativeProducer {
    pub fn validate_credentials(c: &Config, token: &str) -> Result<(), String> {
        c.validate()?;
        if !c.native_enabled
            || c.calibration_status != "verified"
            || !c.producer_verified
            || !c.clock_verified
            || c.native_token_sha256.as_ref()
                != Some(&format!("{:x}", Sha256::digest(token.as_bytes())))
        {
            return Err("native_capture_requires_verified_config_and_native_credential".into());
        }
        Ok(())
    }
    pub fn validate_endpoint(url: &str) -> Result<(), String> {
        use tungstenite::client::IntoClientRequest;
        let req = url.into_client_request().map_err(|_| "invalid_endpoint")?;
        let host = req
            .uri()
            .host()
            .ok_or("endpoint_host_missing")?
            .trim_matches(['[', ']']);
        if req.uri().scheme_str() != Some("ws")
            || req.uri().path() != "/v2/mocap/native"
            || req.uri().query().is_some()
            || req
                .uri()
                .authority()
                .is_some_and(|a| a.as_str().contains('@'))
            || !(host.eq_ignore_ascii_case("localhost")
                || host
                    .parse::<std::net::IpAddr>()
                    .is_ok_and(|ip| ip.is_loopback()))
        {
            return Err("native_endpoint_requires_loopback_native_route".into());
        }
        Ok(())
    }
    pub fn connect(url: &str, token: String, c: &Config, stream: String) -> Result<Self, String> {
        Self::validate_credentials(c, &token)?;
        Self::validate_endpoint(url)?;
        Ok(Self {
            inner: OfflineProducer::connect_bound(url, token, c, stream, SourceKind::Native)?,
        })
    }
    pub fn packet(&mut self, frame: crate::verified::Frame) -> Result<Value, String> {
        self.inner.packet(frame)
    }
    pub fn source_event(&mut self, reason: &str, overflow: u64) -> Result<Value, String> {
        self.inner.source_event(reason, overflow)
    }
    pub fn goodbye(&mut self) -> Result<(), String> {
        self.inner.goodbye()
    }
}

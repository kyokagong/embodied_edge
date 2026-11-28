use crate::{
    health::{Receiver, ReceiverConfig},
    parse::{decimal, strict_json},
    record::{Record, Recorder},
    wire::{Hello, Message, RawPacket},
};
use edge_core::mocap::SourceKind;
use serde_json::json;
use std::{
    io::{Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};
use tungstenite::{
    handshake::server::{Request, Response},
    protocol::WebSocketConfig,
    Message as WsMessage, WebSocket,
};
pub const MAX_MESSAGE: usize = 65_536;

/// Deliver exactly one frame at a time to prevent websocket read-ahead from
/// hiding the start of the next partial message. This gate only counts header
/// and payload bytes; tungstenite remains responsible for protocol validation.
struct FrameGate {
    header: [u8; 14],
    used: usize,
    needed: usize,
    payload: u64,
    opcode: u8,
    fin: bool,
    fragmented: bool,
}
impl FrameGate {
    fn new() -> Self {
        Self {
            header: [0; 14],
            used: 0,
            needed: 2,
            payload: 0,
            opcode: 0,
            fin: false,
            fragmented: false,
        }
    }
    fn limit(&self) -> usize {
        if self.used < self.needed {
            self.needed - self.used
        } else {
            self.payload.min(usize::MAX as u64) as usize
        }
    }
    fn advance(&mut self, bytes: &[u8]) -> bool {
        if self.used < self.needed {
            self.header[self.used..self.used + bytes.len()].copy_from_slice(bytes);
            self.used += bytes.len();
            if self.used >= 2 && self.needed == 2 {
                self.opcode = self.header[0] & 15;
                self.fin = self.header[0] & 0x80 != 0;
                let extra = match self.header[1] & 127 {
                    126 => 2,
                    127 => 8,
                    _ => 0,
                };
                self.needed = 2 + extra + if self.header[1] & 0x80 != 0 { 4 } else { 0 };
            }
            if self.used == self.needed {
                self.payload = match self.header[1] & 127 {
                    126 => u16::from_be_bytes([self.header[2], self.header[3]]) as u64,
                    127 => u64::from_be_bytes(
                        self.header[2..10].try_into().expect("fixed header width"),
                    ),
                    n => n as u64,
                };
            }
        } else {
            self.payload -= bytes.len() as u64;
        }
        if self.used == self.needed && self.payload == 0 {
            match self.opcode {
                1 | 2 => self.fragmented = !self.fin,
                0 if self.fin => self.fragmented = false,
                _ => {}
            }
            let complete = self.fin && !self.fragmented;
            self.used = 0;
            self.needed = 2;
            return complete;
        }
        false
    }
}
/// One absolute deadline spans all bytes/fragments of a message. Idle producers
/// have no message deadline. The fixed pre-authentication deadline still applies.
pub(crate) struct DeadlineStream {
    stream: TcpStream,
    stop: Arc<AtomicBool>,
    hello_deadline: Option<Instant>,
    message_deadline: Option<Instant>,
    http_remaining: usize,
    gate: FrameGate,
}
impl DeadlineStream {
    pub(crate) fn new(stream: TcpStream, stop: Arc<AtomicBool>, http_remaining: usize) -> Self {
        Self {
            stream,
            stop,
            hello_deadline: Some(Instant::now() + Duration::from_secs(2)),
            message_deadline: None,
            http_remaining,
            gate: FrameGate::new(),
        }
    }
    pub(crate) fn authenticated(&mut self) {
        self.hello_deadline = None;
    }
    fn slice(&self) -> std::io::Result<Duration> {
        if self.stop.load(Ordering::Acquire) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "receiver_stopping",
            ));
        }
        let deadline = match (self.hello_deadline, self.message_deadline) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        let left = deadline
            .map(|d| {
                d.checked_duration_since(Instant::now())
                    .filter(|d| !d.is_zero())
                    .ok_or_else(|| {
                        std::io::Error::new(
                            std::io::ErrorKind::TimedOut,
                            "websocket_message_deadline",
                        )
                    })
            })
            .transpose()?;
        Ok(left
            .unwrap_or(Duration::from_millis(100))
            .min(Duration::from_millis(100)))
    }
}
impl Read for DeadlineStream {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        loop {
            self.stream.set_read_timeout(Some(self.slice()?))?;
            let limit = buf.len().min(if self.http_remaining > 0 {
                self.http_remaining
            } else {
                self.gate.limit()
            });
            match self.stream.read(&mut buf[..limit]) {
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                    ) =>
                {
                    continue
                }
                Ok(n) => {
                    self.slice()?;
                    if n == 0 {
                        return Ok(0);
                    }
                    if self.http_remaining > 0 {
                        self.http_remaining -= n;
                    } else {
                        if self.message_deadline.is_none() {
                            self.message_deadline = Some(Instant::now() + Duration::from_secs(2));
                        }
                        if self.gate.advance(&buf[..n]) {
                            self.message_deadline = None;
                        }
                    }
                    return Ok(n);
                }
                Err(e) => return Err(e),
            }
        }
    }
}
impl Write for DeadlineStream {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.stream.set_write_timeout(Some(self.slice()?))?;
        let n = self.stream.write(buf)?;
        self.slice()?;
        Ok(n)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.slice()?;
        self.stream.flush()
    }
}

/// The client upgrade and first ACK share the TCP connection's absolute budget.
/// Established producers keep their ordinary socket timeouts and may stay idle.
struct ProducerStream {
    stream: TcpStream,
    establishment_deadline: Option<Instant>,
}
impl ProducerStream {
    fn timeout(&self, normal: Duration) -> std::io::Result<Duration> {
        match self.establishment_deadline {
            None => Ok(normal),
            Some(deadline) => deadline
                .checked_duration_since(Instant::now())
                .filter(|d| !d.is_zero())
                .map(|d| d.min(normal))
                .ok_or_else(|| {
                    std::io::Error::new(
                        std::io::ErrorKind::TimedOut,
                        "producer_establishment_deadline",
                    )
                }),
        }
    }
    fn established(&mut self) -> Result<(), String> {
        self.timeout(Duration::from_millis(500))
            .map_err(|_| "source_establishment_timeout")?;
        self.establishment_deadline = None;
        Ok(())
    }
}
impl Read for ProducerStream {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.stream
            .set_read_timeout(Some(self.timeout(Duration::from_millis(500))?))?;
        let n = self.stream.read(buf)?;
        self.timeout(Duration::from_millis(500))?;
        Ok(n)
    }
}
impl Write for ProducerStream {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.stream
            .set_write_timeout(Some(self.timeout(Duration::from_millis(100))?))?;
        let n = self.stream.write(buf)?;
        self.timeout(Duration::from_millis(100))?;
        Ok(n)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.timeout(Duration::from_millis(100))?;
        self.stream.flush()?;
        self.timeout(Duration::from_millis(100))?;
        Ok(())
    }
}

pub struct Server {
    listener: TcpListener,
    receiver: Arc<Mutex<Receiver>>,
    recorder: Option<Arc<Mutex<Recorder>>>,
    stop: Arc<AtomicBool>,
    clock: Instant,
}
pub struct Worker {
    stop: Arc<AtomicBool>,
    join: JoinHandle<Result<(), String>>,
}
pub struct Producer {
    socket: WebSocket<ProducerStream>,
}
fn now(clock: Instant) -> u64 {
    clock.elapsed().as_nanos().min(u64::MAX as u128) as u64
}
pub(crate) fn config() -> WebSocketConfig {
    WebSocketConfig::default()
        .max_message_size(Some(MAX_MESSAGE))
        .max_frame_size(Some(MAX_MESSAGE))
        .write_buffer_size(0)
        .max_write_buffer_size(MAX_MESSAGE * 2)
}
impl Server {
    pub fn bind(
        addr: SocketAddr,
        config: ReceiverConfig,
        record: Option<PathBuf>,
    ) -> Result<Self, String> {
        if !addr.ip().is_loopback() {
            return Err("receiver_requires_loopback_use_ssh_tunnel".into());
        }
        if config.token.len() < 16 || config.token.len() > 1024 {
            return Err("token_length_must_be_16_to_1024".into());
        }
        let listener = TcpListener::bind(addr).map_err(|e| e.to_string())?;
        listener.set_nonblocking(true).map_err(|e| e.to_string())?;
        let mut receiver = Receiver::new(config);
        let recorder = record
            .map(|p| Recorder::create(&p, 1_073_741_824, 67_108_864))
            .transpose()?
            .map(|r| Arc::new(Mutex::new(r)));
        receiver.recording = json!({"enabled":recorder.is_some(),"incomplete":false});
        Ok(Self {
            listener,
            receiver: Arc::new(Mutex::new(receiver)),
            recorder,
            stop: Arc::new(AtomicBool::new(false)),
            clock: Instant::now(),
        })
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
                        drop(stream);
                        continue;
                    }
                    let rx = self.receiver.clone();
                    let rec = self.recorder.clone();
                    let stop = self.stop.clone();
                    let clock = self.clock;
                    let slots = slots.clone();
                    threads.push(thread::spawn(move || {
                        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                            serve(stream, rx, rec, stop, clock)
                        }));
                        slots.fetch_sub(1, Ordering::AcqRel);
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
                    i += 1
                }
            }
        }
        for t in threads {
            let _ = t.join();
        }
        drop(self.recorder);
        Ok(())
    }
}
impl Worker {
    pub fn stop(self) -> Result<(), String> {
        self.stop.store(true, Ordering::Release);
        self.join
            .join()
            .map_err(|_| "receiver_panicked".to_string())?
    }
}
fn http(stream: &mut TcpStream, status: &str, body: &str) {
    let _=write!(stream,"HTTP/1.1 {status}\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\nContent-Length: {}\r\n\r\n{}",body.len(),body);
}
fn record(rec: &Option<Arc<Mutex<Recorder>>>, rx: &Arc<Mutex<Receiver>>, r: Record) {
    if let Some(rec) = rec {
        let mut recorder = rec.lock().unwrap_or_else(|e| e.into_inner());
        if recorder.push(r).is_err() || recorder.failed() {
            let mut r = rx.lock().unwrap_or_else(|e| e.into_inner());
            r.recording_errors += 1;
            r.recording = json!({"enabled":false,"incomplete":true});
        }
    }
}
fn serve(
    mut stream: TcpStream,
    rx: Arc<Mutex<Receiver>>,
    rec: Option<Arc<Mutex<Recorder>>>,
    stop: Arc<AtomicBool>,
    clock: Instant,
) -> Result<(), String> {
    stream
        .set_read_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    stream
        .set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    let deadline = Instant::now() + Duration::from_millis(750);
    let mut head = [0u8; 8193];
    let request = loop {
        if Instant::now() > deadline || stop.load(Ordering::Acquire) {
            return Err("http_header_timeout".into());
        }
        match stream.peek(&mut head) {
            Ok(0) => return Ok(()),
            Ok(n) => {
                if n > 8192 {
                    return Err("http_header_too_large".into());
                }
                if head[..n].windows(4).any(|x| x == b"\r\n\r\n") {
                    break std::str::from_utf8(&head[..n])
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
    let mut hosts = Vec::new();
    let mut origin = false;
    for line in request.lines().skip(1) {
        if let Some((k, v)) = line.split_once(':') {
            if k.eq_ignore_ascii_case("host") {
                hosts.push(v.trim())
            }
            if k.eq_ignore_ascii_case("origin") {
                origin = true
            }
        }
    }
    let safe_host = hosts.len() == 1
        && hosts[0]
            .parse::<tungstenite::http::uri::Authority>()
            .ok()
            .is_some_and(|a| {
                let h = a.host().trim_matches(['[', ']']);
                h.eq_ignore_ascii_case("localhost")
                    || h.parse::<std::net::IpAddr>()
                        .is_ok_and(|ip| ip.is_loopback())
            });
    if !safe_host || origin {
        let n = request.find("\r\n\r\n").ok_or("invalid_http")? + 4;
        stream
            .read_exact(&mut head[..n])
            .map_err(|_| "http_read_failed")?;
        http(
            &mut stream,
            "403 Forbidden",
            "{\"error\":\"loopback_host_and_no_origin_required\"}",
        );
        return Ok(());
    }
    let path = request
        .lines()
        .next()
        .and_then(|x| x.strip_prefix("GET "))
        .and_then(|x| x.strip_suffix(" HTTP/1.1"))
        .ok_or("invalid_http_request")?;
    if path == "/v1/mocap/state" {
        let n = request.find("\r\n\r\n").ok_or("invalid_http")? + 4;
        stream
            .read_exact(&mut head[..n])
            .map_err(|_| "http_read_failed")?;
        let body = serde_json::to_string(
            &rx.lock()
                .unwrap_or_else(|e| e.into_inner())
                .state(now(clock)),
        )
        .map_err(|e| e.to_string())?;
        http(&mut stream, "200 OK", &body);
        return Ok(());
    }
    let kind = match path {
        "/v1/mocap/native" => SourceKind::Native,
        "/v1/mocap/replay" => SourceKind::Replay,
        "/v1/mocap/synthetic" => SourceKind::Synthetic,
        _ => {
            let n = request.find("\r\n\r\n").ok_or("invalid_http")? + 4;
            stream
                .read_exact(&mut head[..n])
                .map_err(|_| "http_read_failed")?;
            http(&mut stream, "404 Not Found", "{\"error\":\"not_found\"}");
            return Ok(());
        }
    };
    let header_len = request.find("\r\n\r\n").ok_or("invalid_http")? + 4;
    let stream = DeadlineStream::new(stream, stop.clone(), header_len);
    let mut ws = tungstenite::accept_hdr_with_config(
        stream,
        |_: &Request, response: Response| Ok(response),
        Some(config()),
    )
    .map_err(|_| "websocket_upgrade_rejected")?;
    let start = Instant::now();
    let text = loop {
        if start.elapsed() > Duration::from_secs(2) || stop.load(Ordering::Acquire) {
            return Err("hello_timeout".into());
        }
        match ws.read() {
            Ok(WsMessage::Text(t)) => break t,
            Ok(WsMessage::Close(_)) => return Ok(()),
            Ok(_) => continue,
            Err(_) => return Err("invalid_hello".into()),
        }
    };
    let h: Hello =
        serde_json::from_value(strict_json(&text, 4096)?).map_err(|_| "invalid_hello")?;
    let id = match rx
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .connect(h, kind, now(clock))
    {
        Ok(id) => id,
        Err(e) => {
            let _ = ws.send(WsMessage::Text(
                json!({"type":"error","reason":e}).to_string().into(),
            ));
            let _ = ws.close(None);
            return Err(e);
        }
    };
    struct Connection {
        rx: Arc<Mutex<Receiver>>,
        id: u64,
        rec: Option<Arc<Mutex<Recorder>>>,
        clock: Instant,
        terminal_recorded: bool,
    }
    impl Drop for Connection {
        fn drop(&mut self) {
            if !self.terminal_recorded {
                self.rx
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .disconnect(self.id, "transport_disconnected");
                record(
                    &self.rec,
                    &self.rx,
                    Record::event("transport_disconnected", now(self.clock)),
                );
            }
        }
    }
    let mut guard = Connection {
        rx: rx.clone(),
        id,
        rec: rec.clone(),
        clock,
        terminal_recorded: false,
    };
    ws.get_mut().authenticated();
    ws.send(WsMessage::Text(
        json!({"type":"hello_ack","accepted":true,"source_kind":kind})
            .to_string()
            .into(),
    ))
    .map_err(|_| "hello_ack_failed")?;
    record(&rec, &rx, Record::event("source_connected", now(clock)));
    let mut window = Instant::now();
    let mut count = 0u32;
    while !stop.load(Ordering::Acquire) {
        let msg = match ws.read() {
            Ok(m) => m,
            Err(_) => break,
        };
        if window.elapsed() >= Duration::from_millis(100) {
            window = Instant::now();
            count = 0
        }
        count += 1;
        if count > 32 {
            rx.lock()
                .unwrap_or_else(|e| e.into_inner())
                .source_event(id, "input_rate_exceeded", 0);
            record(
                &rec,
                &rx,
                Record::source_event("input_rate_exceeded", 0, now(clock)),
            );
            break;
        }
        match msg {
            WsMessage::Text(t) => {
                let parsed = strict_json(&t, MAX_MESSAGE).and_then(|v| {
                    serde_json::from_value::<Message>(v).map_err(|_| "invalid_wire_message".into())
                });
                match parsed {
                    Ok(Message::Packet { packet }) => {
                        let at = now(clock);
                        let result = rx.lock().unwrap_or_else(|e| e.into_inner()).packet(
                            id,
                            packet.clone(),
                            at,
                        );
                        record(&rec, &rx, Record::packet(packet, result, at));
                    }
                    Ok(Message::Goodbye) => {
                        rx.lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .disconnect(id, "end_of_stream");
                        record(&rec, &rx, Record::event("end_of_stream", now(clock)));
                        guard.terminal_recorded = true;
                        break;
                    }
                    Ok(Message::SourceEvent { reason, overflow }) => {
                        let valid = matches!(
                            reason.as_str(),
                            "sdk_server_disconnected"
                                | "sdk_device_missing"
                                | "sdk_payload_invalid"
                                | "callback_overflow"
                                | "sdk_callback_status_error"
                        ) || (kind == SourceKind::Replay
                            && matches!(
                                reason.as_str(),
                                "input_rate_exceeded"
                                    | "invalid_source_event"
                                    | "invalid_or_duplicate_json"
                                    | "invalid_wire_message"
                                    | "json_depth_exceeded"
                                    | "binary_message_rejected"
                            ));
                        if !valid {
                            rx.lock().unwrap_or_else(|e| e.into_inner()).source_event(
                                id,
                                "invalid_source_event",
                                0,
                            );
                            record(
                                &rec,
                                &rx,
                                Record::source_event("invalid_source_event", 0, now(clock)),
                            );
                            break;
                        }
                        let overflow = decimal(&overflow)?;
                        rx.lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .source_event(id, &reason, overflow);
                        record(
                            &rec,
                            &rx,
                            Record::source_event(&reason, overflow, now(clock)),
                        );
                    }
                    Ok(Message::TimeProbe { nonce }) => {
                        if nonce.len() > 64 {
                            break;
                        }
                        ws.send(WsMessage::Text(json!({"type":"time_probe_reply","nonce":nonce,"receive_monotonic_ns":now(clock).to_string(),"clock_mapping":"unverified"}).to_string().into())).map_err(|_|"probe_write_failed")?;
                    }
                    Err(e) => {
                        rx.lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .source_event(id, &e, 0);
                        record(&rec, &rx, Record::source_event(&e, 0, now(clock)));
                        break;
                    }
                }
            }
            WsMessage::Close(_) => break,
            WsMessage::Binary(_) => {
                rx.lock().unwrap_or_else(|e| e.into_inner()).source_event(
                    id,
                    "binary_message_rejected",
                    0,
                );
                record(
                    &rec,
                    &rx,
                    Record::source_event("binary_message_rejected", 0, now(clock)),
                );
                break;
            }
            _ => {}
        }
    }
    drop(guard);
    let _ = ws.close(None);
    Ok(())
}
impl Producer {
    pub fn connect(url: &str, h: Hello) -> Result<Self, String> {
        let establishment_deadline = Instant::now() + Duration::from_millis(500);
        // No source credentials in URLs. Explicit loopback or SSH-tunnel transport.
        let req = tungstenite::client::IntoClientRequest::into_client_request(url)
            .map_err(|_| "invalid_endpoint")?;
        if req.uri().scheme_str() != Some("ws")
            || req.uri().query().is_some()
            || req
                .uri()
                .authority()
                .is_some_and(|a| a.as_str().contains('@'))
        {
            return Err("unsupported_endpoint".into());
        }
        let host = req
            .uri()
            .host()
            .ok_or("missing_endpoint_host")?
            .trim_matches(['[', ']']);
        let port = req.uri().port_u16().unwrap_or(80);
        let ip = if host.eq_ignore_ascii_case("localhost") {
            std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)
        } else {
            host.parse::<std::net::IpAddr>()
                .map_err(|_| "producer_requires_loopback_use_ssh_tunnel")?
        };
        if !ip.is_loopback() {
            return Err("producer_requires_loopback_use_ssh_tunnel".into());
        }
        let remaining = establishment_deadline
            .checked_duration_since(Instant::now())
            .filter(|d| !d.is_zero())
            .ok_or("source_establishment_timeout")?;
        let stream = TcpStream::connect_timeout(&SocketAddr::new(ip, port), remaining)
            .map_err(|_| "source_connect_failed")?;
        stream
            .set_read_timeout(Some(Duration::from_millis(500)))
            .map_err(|e| e.to_string())?;
        stream
            .set_write_timeout(Some(Duration::from_millis(100)))
            .map_err(|e| e.to_string())?;
        let stream = ProducerStream {
            stream,
            establishment_deadline: Some(establishment_deadline),
        };
        let (mut socket, _) = tungstenite::client::client_with_config(req, stream, Some(config()))
            .map_err(|_| "source_handshake_failed")?;
        socket
            .send(WsMessage::Text(
                serde_json::to_string(&h)
                    .map_err(|_| "hello_serialize_failed")?
                    .into(),
            ))
            .map_err(|_| "hello_write_failed")?;
        let ack = socket.read().map_err(|_| "hello_rejected")?;
        let text = ack.into_text().map_err(|_| "hello_rejected")?;
        let ack = strict_json(&text, 4096)?;
        if ack["accepted"] != true {
            return Err("hello_rejected".into());
        }
        socket.get_mut().established()?;
        Ok(Self { socket })
    }
    pub fn send(&mut self, m: Message) -> Result<(), String> {
        let s = serde_json::to_string(&m).map_err(|_| "message_serialize_failed")?;
        if s.len() > MAX_MESSAGE {
            return Err("message_too_large".into());
        }
        self.socket
            .send(WsMessage::Text(s.into()))
            .map_err(|_| "source_write_failed".to_string())
    }
    pub fn packet(&mut self, packet: RawPacket) -> Result<(), String> {
        self.send(Message::Packet { packet })
    }
    pub fn goodbye(&mut self) -> Result<(), String> {
        self.send(Message::Goodbye)?;
        let _ = self.socket.close(None);
        Ok(())
    }
}

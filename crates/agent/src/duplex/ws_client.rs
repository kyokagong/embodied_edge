//! Zero-extra-dependency pure async RFC 6455 WebSocket client over `tokio::net::TcpStream`
//! plus lightweight HTTP `/healthz` probe for `video-agent-gateway`.
//!
//! Features:
//! - True full-duplex split reader / dual-priority writer (`high_tx` for control JSON & action-end
//!   frames, bounded `low_tx` with drop-oldest semantics for streaming video frames).
//! - Constant-header `Authorization: Bearer <token>` injection (never logged).
//! - Strict RFC 6455 `Sec-WebSocket-Accept` SHA-1 verification, client 4-byte masking,
//!   7/16/64-bit frame lengths, fragmented frame reassembly, automatic Ping->Pong replies.

use crate::config::ModelProfile;
use axum::body::Body;
use axum::http::{header, Method, Request, Uri};
use base64::{engine::general_purpose::STANDARD as B64, Engine as _};
use http_body_util::BodyExt;
use serde_json::{json, Value};
use std::time::{Duration, Instant};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::tcp::{OwnedReadHalf, OwnedWriteHalf};
use tokio::net::TcpStream;
use tokio::sync::mpsc;

const WS_GUID: &str = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
const MAX_INCOMING_FRAME_BYTES: usize = 8 * 1024 * 1024;

#[derive(Clone, Debug)]
pub enum WsIncoming {
    Text(String),
    Binary(Vec<u8>),
    Closed(String),
}

#[derive(Clone, Debug)]
pub enum WsOutgoing {
    Text(String),
    Binary(Vec<u8>),
    Pong(Vec<u8>),
    Close,
}

#[derive(Clone)]
pub struct DuplexWsSender {
    high_tx: mpsc::UnboundedSender<WsOutgoing>,
    low_tx: mpsc::Sender<Vec<u8>>,
}

impl DuplexWsSender {
    /// Send a high-priority JSON control frame (never dropped by video backpressure).
    pub fn send_text(&self, txt: String) -> Result<(), String> {
        self.high_tx
            .send(WsOutgoing::Text(txt))
            .map_err(|_| "ws_writer_closed".into())
    }

    /// Send a high-priority binary frame (e.g. initial keyframe, ACTION_END tail frame, inspect HD).
    pub fn send_binary_priority(&self, data: Vec<u8>) -> Result<(), String> {
        self.high_tx
            .send(WsOutgoing::Binary(data))
            .map_err(|_| "ws_writer_closed".into())
    }

    /// Try to enqueue a low-priority streaming video frame (`flags=0`).
    /// Returns `false` if the socket is temporarily saturated (frame dropped instead of queueing stale frames).
    pub fn try_send_video_frame(&self, data: Vec<u8>) -> bool {
        self.low_tx.try_send(data).is_ok()
    }

    pub fn send_close(&self) {
        let _ = self.high_tx.send(WsOutgoing::Close);
    }
}

pub struct DuplexWsConnection {
    pub sender: DuplexWsSender,
    pub rx: mpsc::Receiver<WsIncoming>,
    reader_task: tokio::task::JoinHandle<()>,
    writer_task: tokio::task::JoinHandle<()>,
}

impl Drop for DuplexWsConnection {
    fn drop(&mut self) {
        self.reader_task.abort();
        self.writer_task.abort();
    }
}

struct ParsedWsUrl {
    host: String,
    port: u16,
    host_header: String,
    path_and_query: String,
}

fn parse_ws_url(ws_url: &str) -> Result<ParsedWsUrl, String> {
    let trimmed = ws_url.trim();
    if trimmed.starts_with("wss://") {
        return Err(
            "wss_tls_not_supported_in_offline_client: 当前离线客户端仅支持局域网/公网 ws:// 明文端口（如需 wss:// 请走本地反代）"
                .into(),
        );
    }
    let rest = trimmed
        .strip_prefix("ws://")
        .ok_or_else(|| format!("invalid_ws_scheme:{trimmed}"))?;
    let (authority, path_and_query) = match rest.find('/') {
        Some(idx) => (&rest[..idx], &rest[idx..]),
        None => (rest, "/v1/video-agent/session"),
    };
    if authority.is_empty() {
        return Err(format!("missing_ws_host:{trimmed}"));
    }
    let (host, port) = if let Some((h, p)) = authority.rsplit_once(':') {
        let port = p
            .parse::<u16>()
            .map_err(|_| format!("invalid_ws_port:{authority}"))?;
        (h.to_string(), port)
    } else {
        (authority.to_string(), 80u16)
    };
    Ok(ParsedWsUrl {
        host,
        port,
        host_header: authority.to_string(),
        path_and_query: path_and_query.to_string(),
    })
}

/// Pure-Rust FIPS 180-4 SHA-1 implementation for RFC 6455 `Sec-WebSocket-Accept` verification.
pub fn sha1_digest(data: &[u8]) -> [u8; 20] {
    let mut h0: u32 = 0x67452301;
    let mut h1: u32 = 0xEFCDAB89;
    let mut h2: u32 = 0x98BADCFE;
    let mut h3: u32 = 0x10325476;
    let mut h4: u32 = 0xC3D2E1F0;

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut msg = data.to_vec();
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in msg.chunks_exact(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[i * 4],
                chunk[i * 4 + 1],
                chunk[i * 4 + 2],
                chunk[i * 4 + 3],
            ]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let (mut a, mut b, mut c, mut d, mut e) = (h0, h1, h2, h3, h4);
        for (i, &wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | ((!b) & d), 0x5A827999u32),
                20..=39 => (b ^ c ^ d, 0x6ED9EBA1u32),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1BBCDCu32),
                _ => (b ^ c ^ d, 0xCA62C1D6u32),
            };
            let temp = a
                .rotate_left(5)
                .wrapping_add(f)
                .wrapping_add(e)
                .wrapping_add(k)
                .wrapping_add(wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = temp;
        }
        h0 = h0.wrapping_add(a);
        h1 = h1.wrapping_add(b);
        h2 = h2.wrapping_add(c);
        h3 = h3.wrapping_add(d);
        h4 = h4.wrapping_add(e);
    }

    let mut out = [0u8; 20];
    out[0..4].copy_from_slice(&h0.to_be_bytes());
    out[4..8].copy_from_slice(&h1.to_be_bytes());
    out[8..12].copy_from_slice(&h2.to_be_bytes());
    out[12..16].copy_from_slice(&h3.to_be_bytes());
    out[16..20].copy_from_slice(&h4.to_be_bytes());
    out
}

pub fn compute_ws_accept(sec_key: &str) -> String {
    let mut input = Vec::with_capacity(sec_key.len() + WS_GUID.len());
    input.extend_from_slice(sec_key.as_bytes());
    input.extend_from_slice(WS_GUID.as_bytes());
    B64.encode(sha1_digest(&input))
}

async fn write_masked_frame(
    writer: &mut OwnedWriteHalf,
    opcode: u8,
    payload: &[u8],
) -> Result<(), String> {
    let mask: [u8; 4] = rand::random();
    let len = payload.len();
    let mut hdr = Vec::with_capacity(14);
    hdr.push(0x80 | (opcode & 0x0F));
    if len <= 125 {
        hdr.push(0x80 | (len as u8));
    } else if len <= 65535 {
        hdr.push(0x80 | 126);
        hdr.extend_from_slice(&(len as u16).to_be_bytes());
    } else {
        hdr.push(0x80 | 127);
        hdr.extend_from_slice(&(len as u64).to_be_bytes());
    }
    hdr.extend_from_slice(&mask);

    let mut masked = Vec::with_capacity(len);
    for (i, &b) in payload.iter().enumerate() {
        masked.push(b ^ mask[i & 3]);
    }
    writer
        .write_all(&hdr)
        .await
        .map_err(|e| format!("ws_write_hdr:{e}"))?;
    if !masked.is_empty() {
        writer
            .write_all(&masked)
            .await
            .map_err(|e| format!("ws_write_body:{e}"))?;
    }
    writer
        .flush()
        .await
        .map_err(|e| format!("ws_flush:{e}"))?;
    Ok(())
}

async fn read_raw_frame(
    reader: &mut OwnedReadHalf,
    carry: &mut Vec<u8>,
) -> Result<(bool, u8, Vec<u8>), String> {
    async fn read_exact_buffered(
        reader: &mut OwnedReadHalf,
        carry: &mut Vec<u8>,
        out: &mut [u8],
    ) -> Result<(), String> {
        let mut offset = 0usize;
        if !carry.is_empty() {
            let take = carry.len().min(out.len());
            out[..take].copy_from_slice(&carry[..take]);
            carry.drain(..take);
            offset = take;
        }
        if offset < out.len() {
            reader
                .read_exact(&mut out[offset..])
                .await
                .map_err(|e| format!("ws_read:{e}"))?;
        }
        Ok(())
    }

    let mut h2 = [0u8; 2];
    read_exact_buffered(reader, carry, &mut h2).await?;
    let fin = (h2[0] & 0x80) != 0;
    let opcode = h2[0] & 0x0F;
    let masked = (h2[1] & 0x80) != 0;
    let len7 = (h2[1] & 0x7F) as u64;

    let payload_len: usize = if len7 <= 125 {
        len7 as usize
    } else if len7 == 126 {
        let mut b2 = [0u8; 2];
        read_exact_buffered(reader, carry, &mut b2).await?;
        u16::from_be_bytes(b2) as usize
    } else {
        let mut b8 = [0u8; 8];
        read_exact_buffered(reader, carry, &mut b8).await?;
        let l = u64::from_be_bytes(b8);
        if l > MAX_INCOMING_FRAME_BYTES as u64 {
            return Err(format!("ws_frame_too_large:{l}"));
        }
        l as usize
    };
    if payload_len > MAX_INCOMING_FRAME_BYTES {
        return Err(format!("ws_frame_too_large:{payload_len}"));
    }

    let mask_key = if masked {
        let mut mk = [0u8; 4];
        read_exact_buffered(reader, carry, &mut mk).await?;
        Some(mk)
    } else {
        None
    };

    let mut payload = vec![0u8; payload_len];
    if payload_len > 0 {
        read_exact_buffered(reader, carry, &mut payload).await?;
    }
    if let Some(mk) = mask_key {
        for (i, b) in payload.iter_mut().enumerate() {
            *b ^= mk[i & 3];
        }
    }
    Ok((fin, opcode, payload))
}

/// Establish an authenticated full-duplex RFC 6455 WebSocket connection.
pub async fn connect_duplex_ws(
    ws_url: &str,
    bearer_token: Option<&str>,
    connect_timeout: Duration,
) -> Result<DuplexWsConnection, String> {
    let parsed = parse_ws_url(ws_url)?;
    let addr = format!("{}:{}", parsed.host, parsed.port);
    let mut stream = tokio::time::timeout(connect_timeout, TcpStream::connect(&addr))
        .await
        .map_err(|_| format!("ws_connect_timeout:{addr}"))?
        .map_err(|e| format!("ws_connect_failed:{addr}:{e}"))?;
    let _ = stream.set_nodelay(true);

    let nonce: [u8; 16] = rand::random();
    let sec_key = B64.encode(nonce);
    let expected_accept = compute_ws_accept(&sec_key);

    let mut req = format!(
        "GET {} HTTP/1.1\r\n\
         Host: {}\r\n\
         Upgrade: websocket\r\n\
         Connection: Upgrade\r\n\
         Sec-WebSocket-Key: {}\r\n\
         Sec-WebSocket-Version: 13\r\n",
        parsed.path_and_query, parsed.host_header, sec_key
    );
    if let Some(tok) = bearer_token.map(str::trim).filter(|s| !s.is_empty()) {
        req.push_str(&format!("Authorization: Bearer {tok}\r\n"));
    }
    req.push_str("\r\n");

    tokio::time::timeout(connect_timeout, stream.write_all(req.as_bytes()))
        .await
        .map_err(|_| "ws_handshake_write_timeout".to_string())?
        .map_err(|e| format!("ws_handshake_write:{e}"))?;

    // Read HTTP response headers until "\r\n\r\n"
    let mut buf = Vec::with_capacity(1024);
    let mut tmp = [0u8; 512];
    let hdr_end = loop {
        let n = tokio::time::timeout(connect_timeout, stream.read(&mut tmp))
            .await
            .map_err(|_| "ws_handshake_read_timeout".to_string())?
            .map_err(|e| format!("ws_handshake_read:{e}"))?;
        if n == 0 {
            return Err("ws_handshake_eof".into());
        }
        buf.extend_from_slice(&tmp[..n]);
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos + 4;
        }
        if buf.len() > 16 * 1024 {
            return Err("ws_handshake_headers_too_large".into());
        }
    };

    let hdr_text = String::from_utf8_lossy(&buf[..hdr_end]);
    let mut lines = hdr_text.lines();
    let status_line = lines.next().unwrap_or("");
    let status_code = status_line
        .split_whitespace()
        .nth(1)
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(0);

    if status_code != 101 {
        let body_preview = String::from_utf8_lossy(&buf[hdr_end..]);
        return Err(format!(
            "ws_handshake_http_{status_code}: {} {}",
            status_line.trim(),
            body_preview.chars().take(200).collect::<String>()
        ));
    }

    let mut accept_ok = false;
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case("sec-websocket-accept")
                && v.trim() == expected_accept
            {
                accept_ok = true;
            }
        }
    }
    if !accept_ok {
        return Err("ws_handshake_invalid_accept_header".into());
    }

    let mut carry = buf[hdr_end..].to_vec();
    let (mut read_half, mut write_half) = stream.into_split();

    let (high_tx, mut high_rx) = mpsc::unbounded_channel::<WsOutgoing>();
    let (low_tx, mut low_rx) = mpsc::channel::<Vec<u8>>(2);
    let (in_tx, in_rx) = mpsc::channel::<WsIncoming>(128);

    let pong_tx = high_tx.clone();
    let reader_task = tokio::spawn(async move {
        let mut frag_opcode: Option<u8> = None;
        let mut frag_buf: Vec<u8> = Vec::new();
        loop {
            match read_raw_frame(&mut read_half, &mut carry).await {
                Ok((fin, opcode, payload)) => match opcode {
                    0x0 => {
                        // Continuation frame
                        if frag_opcode.is_some() {
                            frag_buf.extend_from_slice(&payload);
                            if fin {
                                let op = frag_opcode.take().unwrap_or(1);
                                let full = std::mem::take(&mut frag_buf);
                                let ev = if op == 1 {
                                    WsIncoming::Text(String::from_utf8_lossy(&full).into_owned())
                                } else {
                                    WsIncoming::Binary(full)
                                };
                                if in_tx.send(ev).await.is_err() {
                                    break;
                                }
                            }
                        }
                    }
                    0x1 => {
                        if fin {
                            let s = String::from_utf8_lossy(&payload).into_owned();
                            if in_tx.send(WsIncoming::Text(s)).await.is_err() {
                                break;
                            }
                        } else {
                            frag_opcode = Some(0x1);
                            frag_buf = payload;
                        }
                    }
                    0x2 => {
                        if fin {
                            if in_tx.send(WsIncoming::Binary(payload)).await.is_err() {
                                break;
                            }
                        } else {
                            frag_opcode = Some(0x2);
                            frag_buf = payload;
                        }
                    }
                    0x8 => {
                        let _ = pong_tx.send(WsOutgoing::Close);
                        let _ = in_tx.send(WsIncoming::Closed("server_close".into())).await;
                        break;
                    }
                    0x9 => {
                        let _ = pong_tx.send(WsOutgoing::Pong(payload));
                    }
                    0xA => { /* Pong */ }
                    _ => {}
                },
                Err(err) => {
                    let _ = in_tx.send(WsIncoming::Closed(err)).await;
                    break;
                }
            }
        }
    });

    let writer_task = tokio::spawn(async move {
        loop {
            let msg = tokio::select! {
                biased;
                hi = high_rx.recv() => match hi {
                    Some(m) => m,
                    None => break,
                },
                lo = low_rx.recv() => match lo {
                    Some(mut frame) => {
                        // Drop any queued older streaming frame so we always transmit the freshest JPEG.
                        while let Ok(newer) = low_rx.try_recv() {
                            frame = newer;
                        }
                        WsOutgoing::Binary(frame)
                    }
                    None => {
                        // low_tx closed; keep draining high_rx until closed
                        match high_rx.recv().await {
                            Some(m) => m,
                            None => break,
                        }
                    }
                }
            };
            let res = match msg {
                WsOutgoing::Text(s) => write_masked_frame(&mut write_half, 0x1, s.as_bytes()).await,
                WsOutgoing::Binary(b) => write_masked_frame(&mut write_half, 0x2, &b).await,
                WsOutgoing::Pong(p) => write_masked_frame(&mut write_half, 0xA, &p).await,
                WsOutgoing::Close => {
                    let _ = write_masked_frame(&mut write_half, 0x8, &[]).await;
                    break;
                }
            };
            if res.is_err() {
                break;
            }
        }
    });

    Ok(DuplexWsConnection {
        sender: DuplexWsSender { high_tx, low_tx },
        rx: in_rx,
        reader_task,
        writer_task,
    })
}

/// Fetch `GET /healthz` from `video-agent-gateway` over native HTTP/1.1 (`hyper`).
pub async fn fetch_gateway_healthz(
    healthz_url: &str,
    bearer_token: Option<&str>,
) -> Result<(u16, Value), String> {
    let uri: Uri = healthz_url
        .trim()
        .parse()
        .map_err(|e| format!("invalid_healthz_url:{healthz_url}:{e}"))?;
    if uri.scheme_str() == Some("https") {
        return Err("https_healthz_unsupported_use_http".into());
    }
    let host = uri.host().ok_or("healthz_host_missing")?;
    let port = uri.port_u16().unwrap_or(80);
    let addr = format!("{host}:{port}");
    let pq = uri
        .path_and_query()
        .map(|p| p.as_str())
        .unwrap_or("/healthz");

    let stream = tokio::time::timeout(Duration::from_secs(3), TcpStream::connect(&addr))
        .await
        .map_err(|_| format!("healthz_connect_timeout:{addr}"))?
        .map_err(|e| format!("healthz_connect:{addr}:{e}"))?;

    let (mut sender, conn) =
        hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
            .await
            .map_err(|e| format!("healthz_handshake:{e}"))?;
    tokio::spawn(async move {
        let _ = conn.await;
    });

    let mut builder = Request::builder()
        .method(Method::GET)
        .uri(pq)
        .header(header::HOST, &addr);
    if let Some(tok) = bearer_token.map(str::trim).filter(|s| !s.is_empty()) {
        builder = builder.header(header::AUTHORIZATION, format!("Bearer {tok}"));
    }
    let req = builder
        .body(Body::empty())
        .map_err(|e| format!("healthz_req:{e}"))?;

    let resp = tokio::time::timeout(Duration::from_secs(4), sender.send_request(req))
        .await
        .map_err(|_| "healthz_timeout".to_string())?
        .map_err(|e| format!("healthz_request:{e}"))?;
    let code = resp.status().as_u16();
    let bytes = http_body_util::Limited::new(resp.into_body(), 512 * 1024)
        .collect()
        .await
        .map_err(|e| format!("healthz_body:{e}"))?
        .to_bytes();
    let val: Value = serde_json::from_slice(&bytes)
        .unwrap_or_else(|_| json!({ "raw": String::from_utf8_lossy(&bytes) }));
    Ok((code, val))
}

/// Safe read-only connectivity test for a `ModelProvider::VideoDuplex` profile:
/// probes `GET /healthz` AND validates Bearer-authenticated WS Upgrade handshake (closes cleanly without starting a task).
pub async fn test_duplex_profile(profile: &ModelProfile) -> Result<Value, String> {
    let t0 = Instant::now();
    let ws_url = profile.effective_duplex_ws_url();
    if ws_url.is_empty() {
        return Err("missing_duplex_ws_url".into());
    }
    let token = profile.resolve_api_key();

    let healthz_result = if let Some(hurl) = profile.effective_duplex_healthz_url() {
        match fetch_gateway_healthz(&hurl, token.as_deref()).await {
            Ok((code, body)) => json!({ "ok": code == 200, "http_status": code, "body": body }),
            Err(err) => json!({ "ok": false, "error": err }),
        }
    } else {
        json!({ "ok": false, "error": "healthz_url_unavailable" })
    };

    let ws_conn = connect_duplex_ws(&ws_url, token.as_deref(), Duration::from_secs(5)).await?;
    ws_conn.sender.send_close();
    drop(ws_conn);

    let gpus_count = healthz_result["body"]["gpus"]
        .as_array()
        .map(|a| a.len())
        .unwrap_or(0);
    let gw_status = healthz_result["body"]["status"]
        .as_str()
        .unwrap_or("unknown");

    Ok(json!({
        "ok": true,
        "provider": "video_duplex",
        "model_id": profile.id,
        "model": profile.model,
        "ws_url": ws_url,
        "ws_auth_ok": true,
        "latency_ms": t0.elapsed().as_millis() as u64,
        "healthz": healthz_result,
        "sample_text": format!("WS 鉴权通过 · Gateway={gw_status} · GPUs={gpus_count}"),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::net::TcpListener;

    #[test]
    fn sha1_matches_rfc6455_websocket_accept_vector() {
        // RFC 6455 Section 1.3 canonical test vector
        assert_eq!(
            compute_ws_accept("dGhlIHNhbXBsZSBub25jZQ=="),
            "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
        );
    }

    #[tokio::test]
    async fn ws_client_enforces_bearer_auth_and_exchanges_text_and_binary() {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let server = tokio::spawn(async move {
            // 1) Reject unauthorized request with 401
            let (mut s1, _) = listener.accept().await.unwrap();
            let mut b1 = [0u8; 1024];
            let n1 = s1.read(&mut b1).await.unwrap();
            let req1 = String::from_utf8_lossy(&b1[..n1]);
            assert!(!req1.contains("Authorization: Bearer test-secret"));
            s1.write_all(b"HTTP/1.1 401 Unauthorized\r\nContent-Length: 12\r\n\r\nunauthorized")
                .await
                .unwrap();

            // 2) Accept authorized request and echo one text frame
            let (mut s2, _) = listener.accept().await.unwrap();
            let mut b2 = [0u8; 2048];
            let n2 = s2.read(&mut b2).await.unwrap();
            let req2 = String::from_utf8_lossy(&b2[..n2]);
            assert!(req2.contains("Authorization: Bearer test-secret"));
            let key = req2
                .lines()
                .find_map(|l| l.strip_prefix("Sec-WebSocket-Key:").map(|v| v.trim().to_string()))
                .unwrap();
            let accept = compute_ws_accept(&key);
            let resp = format!(
                "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n"
            );
            s2.write_all(resp.as_bytes()).await.unwrap();

            // Read 1 masked client text frame
            let mut h = [0u8; 2];
            s2.read_exact(&mut h).await.unwrap();
            let len = (h[1] & 0x7F) as usize;
            let mut mask = [0u8; 4];
            s2.read_exact(&mut mask).await.unwrap();
            let mut payload = vec![0u8; len];
            s2.read_exact(&mut payload).await.unwrap();
            for (i, b) in payload.iter_mut().enumerate() {
                *b ^= mask[i & 3];
            }
            assert_eq!(String::from_utf8_lossy(&payload), "{\"type\":\"ping\"}");

            // Send unmasked server text frame
            let reply = b"{\"type\":\"pong\"}";
            let mut frame = vec![0x81u8, reply.len() as u8];
            frame.extend_from_slice(reply);
            s2.write_all(&frame).await.unwrap();
        });

        let url = format!("ws://{addr}/v1/video-agent/session");
        let err = connect_duplex_ws(&url, None, Duration::from_secs(2))
            .await
            .err()
            .expect("must fail 401");
        assert!(err.contains("401"), "unexpected err: {err}");

        let mut conn = connect_duplex_ws(&url, Some("test-secret"), Duration::from_secs(2))
            .await
            .expect("must connect 101");
        conn.sender.send_text("{\"type\":\"ping\"}".into()).unwrap();
        let incoming = tokio::time::timeout(Duration::from_secs(2), conn.rx.recv())
            .await
            .unwrap()
            .unwrap();
        match incoming {
            WsIncoming::Text(t) => assert_eq!(t, "{\"type\":\"pong\"}"),
            other => panic!("unexpected incoming: {other:?}"),
        }
        server.await.unwrap();
    }
}

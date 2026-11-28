use edge_core::mocap::SourceKind;
use mocap_service::{
    health::ReceiverConfig,
    transport::{Producer, Server},
    wire::{Hello, RawPacket},
};
use std::{
    io::{Read, Write},
    net::TcpStream,
    time::Duration,
};
fn state(addr: std::net::SocketAddr) -> serde_json::Value {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(1))).unwrap();
    s.write_all(b"GET /v1/mocap/state HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
        .unwrap();
    let mut b = String::new();
    s.read_to_string(&mut b).unwrap();
    serde_json::from_str(b.split("\r\n\r\n").nth(1).unwrap()).unwrap()
}
#[test]
fn real_websocket_requires_hello_and_unique_source_and_http_expires() {
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
        ),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let url = format!("ws://{addr}/v1/mocap/synthetic");
    let h = Hello::new(
        "long-test-token-value".into(),
        "fixture".into(),
        "pico-test".into(),
        "stream-1".into(),
        SourceKind::Synthetic,
    );
    let mut wrong = h.clone();
    wrong.token = "bad".into();
    assert!(Producer::connect(&url, wrong).is_err());
    assert_eq!(state(addr)["connected"], false);
    let mut p = Producer::connect(&url, h.clone()).unwrap();
    assert!(Producer::connect(&url, h).is_err());
    p.packet(RawPacket {
        device_id: "pico-test".into(),
        packet_sequence: "9007199254740993".into(),
        capture_monotonic_ns: "1234567890123456789".into(),
        raw_json: r#"{"functionName":"Tracking","value":{"Head":{"pose":"1,2,3,0,0,0,1"}}}"#.into(),
    })
    .unwrap();
    std::thread::sleep(Duration::from_millis(15));
    let live = state(addr);
    assert_eq!(live["streaming"], true);
    assert_eq!(live["source_kind"], "synthetic");
    assert_eq!(live["data_ready"], false);
    assert_eq!(live["frame"]["packet_sequence"], "9007199254740993");
    std::thread::sleep(Duration::from_millis(110));
    assert_eq!(state(addr)["streaming"], false);
    p.goodbye().unwrap();
    worker.stop().unwrap();
}
#[test]
fn receiver_and_producer_reject_nonloopback_and_browser_origin_or_rebinding_host() {
    assert!(Server::bind(
        "0.0.0.0:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into()
        ),
        None
    )
    .is_err());
    let h = Hello::new(
        "long-test-token-value".into(),
        "fixture".into(),
        "pico-test".into(),
        "stream-2".into(),
        SourceKind::Synthetic,
    );
    assert!(Producer::connect("ws://192.0.2.1:8770/v1/mocap/synthetic", h).is_err());
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
        ),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    for headers in [
        "Host: evil.example\r\n",
        "Host: localhost\r\nOrigin: https://evil.example\r\n",
    ] {
        let mut s = TcpStream::connect(addr).unwrap();
        s.write_all(
            format!("GET /v1/mocap/state HTTP/1.1\r\n{headers}Connection: close\r\n\r\n")
                .as_bytes(),
        )
        .unwrap();
        let mut b = String::new();
        s.read_to_string(&mut b).unwrap();
        assert!(b.starts_with("HTTP/1.1 403"), "{b}");
    }
    worker.stop().unwrap();
}
fn drip_fragment(addr: std::net::SocketAddr) -> std::thread::JoinHandle<()> {
    std::thread::spawn(move || {
        let stream = TcpStream::connect(addr).unwrap();
        let (mut socket, _) =
            tungstenite::client::client(format!("ws://{addr}/v1/mocap/synthetic"), stream).unwrap();
        // A valid masked 65535-byte TEXT frame, whose body never arrives in full.
        socket
            .get_mut()
            .write_all(&[0x81, 0xfe, 0xff, 0xff, 0, 0, 0, 0])
            .unwrap();
        let end = std::time::Instant::now() + Duration::from_secs(4);
        while std::time::Instant::now() < end {
            if socket.get_mut().write_all(b"x").is_err() {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
    })
}
#[test]
fn slow_fragment_does_not_block_receiver_stop() {
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
        ),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let drip = drip_fragment(addr);
    std::thread::sleep(Duration::from_millis(150));
    let begin = std::time::Instant::now();
    worker.stop().unwrap();
    let elapsed = begin.elapsed();
    drip.join().unwrap();
    assert!(
        elapsed < Duration::from_millis(500),
        "stop took {elapsed:?}"
    );
}
#[test]
fn slow_fragment_hits_absolute_hello_deadline() {
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
        ),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let begin = std::time::Instant::now();
    let drip = drip_fragment(addr);
    drip.join().unwrap();
    let elapsed = begin.elapsed();
    worker.stop().unwrap();
    assert!(
        elapsed < Duration::from_secs(3),
        "hello fragment lived for {elapsed:?}"
    );
}
#[test]
fn authenticated_idle_source_can_send_after_two_seconds_without_renewing_stale_data() {
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
        ),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let hello = Hello::new(
        "long-test-token-value".into(),
        "fixture".into(),
        "pico-test".into(),
        "idle-stream".into(),
        SourceKind::Synthetic,
    );
    let mut p = Producer::connect(&format!("ws://{addr}/v1/mocap/synthetic"), hello).unwrap();
    std::thread::sleep(Duration::from_millis(2150));
    p.packet(RawPacket {
        device_id: "pico-test".into(),
        packet_sequence: "1".into(),
        capture_monotonic_ns: "1".into(),
        raw_json: r#"{"functionName":"Tracking","value":{}}"#.into(),
    })
    .unwrap();
    let mut accepted = false;
    for _ in 0..50 {
        if state(addr)["counters"]["accepted"] == "1" {
            accepted = true;
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    p.goodbye().unwrap();
    worker.stop().unwrap();
    assert!(
        accepted,
        "idle producer was disconnected before its first packet"
    );
}
#[test]
fn authenticated_empty_continuations_and_interleaved_pings_share_one_deadline() {
    let server = Server::bind(
        "127.0.0.1:0".parse().unwrap(),
        ReceiverConfig::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
        ),
        None,
    )
    .unwrap();
    let addr = server.addr();
    let worker = server.start();
    let stream = TcpStream::connect(addr).unwrap();
    let (mut socket, _) =
        tungstenite::client::client(format!("ws://{addr}/v1/mocap/synthetic"), stream).unwrap();
    let hello = Hello::new(
        "long-test-token-value".into(),
        "fixture".into(),
        "pico-test".into(),
        "continuation-stream".into(),
        SourceKind::Synthetic,
    );
    socket
        .send(tungstenite::Message::Text(
            serde_json::to_string(&hello).unwrap().into(),
        ))
        .unwrap();
    socket.read().unwrap();
    socket
        .get_mut()
        .write_all(&[0x01, 0x80, 0, 0, 0, 0])
        .unwrap();
    let start = std::time::Instant::now();
    while start.elapsed() < Duration::from_secs(4) {
        if socket
            .get_mut()
            .write_all(&[0x89, 0x80, 0, 0, 0, 0, 0x00, 0x80, 0, 0, 0, 0])
            .is_err()
        {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let elapsed = start.elapsed();
    worker.stop().unwrap();
    assert!(
        elapsed < Duration::from_secs(3),
        "continuation/ping traffic extended message deadline to {elapsed:?}"
    );
}
#[test]
fn wire_faults_record_the_invalidation_and_transport_disconnect() {
    use mocap_service::record;
    for (name, binary) in [("malformed", false), ("binary", true)] {
        let root = std::env::temp_dir().join(format!("mocap-wire-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let server = Server::bind(
            "127.0.0.1:0".parse().unwrap(),
            ReceiverConfig::new(
                "long-test-token-value".into(),
                "fixture".into(),
                "pico-test".into(),
            ),
            Some(root.clone()),
        )
        .unwrap();
        let addr = server.addr();
        let worker = server.start();
        let stream = TcpStream::connect(addr).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let (mut socket, _) =
            tungstenite::client::client(format!("ws://{addr}/v1/mocap/synthetic"), stream).unwrap();
        let hello = Hello::new(
            "long-test-token-value".into(),
            "fixture".into(),
            "pico-test".into(),
            format!("fault-{name}"),
            SourceKind::Synthetic,
        );
        socket
            .send(tungstenite::Message::Text(
                serde_json::to_string(&hello).unwrap().into(),
            ))
            .unwrap();
        socket.read().unwrap();
        let bad = if binary {
            tungstenite::Message::Binary(vec![1, 2, 3].into())
        } else {
            tungstenite::Message::Text("{broken".into())
        };
        socket.send(bad).unwrap();
        let _ = socket.read();
        worker.stop().unwrap();
        let mut events = Vec::new();
        record::visit(&root, 65536, |r| {
            if let Some(e) = r.event {
                events.push((e, r.overflow));
            }
            Ok(())
        })
        .unwrap();
        let reason = if binary {
            "binary_message_rejected"
        } else {
            "invalid_or_duplicate_json"
        };
        assert!(
            events
                .iter()
                .any(|(e, n)| e == reason && n.as_deref() == Some("0")),
            "{events:?}"
        );
        assert_eq!(events.last().unwrap().0, "transport_disconnected");
        std::fs::remove_dir_all(root).unwrap();
    }
}
fn test_producer_hello() -> Hello {
    Hello::new(
        "long-test-token-value".into(),
        "fixture".into(),
        "pico-test".into(),
        "slow-upstream-stream".into(),
        SourceKind::Synthetic,
    )
}
#[test]
fn producer_http_upgrade_has_one_absolute_establishment_deadline() {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let server = std::thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        let mut request = Vec::new();
        let mut byte = [0u8; 1];
        while request.len() < 8192 && !request.ends_with(b"\r\n\r\n") {
            if stream.read_exact(&mut byte).is_err() {
                return;
            }
            request.push(byte[0]);
        }
        let response=b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nX-Slow: ";
        let start = std::time::Instant::now();
        let mut n = 0;
        while start.elapsed() < Duration::from_secs(2) {
            let byte = response.get(n).copied().unwrap_or(b'x');
            if stream.write_all(&[byte]).is_err() {
                break;
            }
            n += 1;
            std::thread::sleep(Duration::from_millis(20));
        }
    });
    let start = std::time::Instant::now();
    let result = Producer::connect(
        &format!("ws://{addr}/v1/mocap/synthetic"),
        test_producer_hello(),
    );
    let elapsed = start.elapsed();
    server.join().unwrap();
    assert!(result.is_err());
    assert!(
        elapsed < Duration::from_secs(1),
        "HTTP drip renewed producer establishment budget: {elapsed:?}"
    );
}
#[test]
fn producer_hello_ack_uses_remaining_upgrade_budget_instead_of_renewing_it() {
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let server = std::thread::spawn(move || {
        let (stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(1)))
            .unwrap();
        std::thread::sleep(Duration::from_millis(300));
        let Ok(mut socket) = tungstenite::accept(stream) else {
            return;
        };
        if socket.read().is_err() {
            return;
        }
        let ack = b"{\"accepted\":true}";
        if socket
            .get_mut()
            .write_all(&[0x81, ack.len() as u8])
            .is_err()
        {
            return;
        }
        for byte in ack {
            if socket.get_mut().write_all(&[*byte]).is_err() {
                break;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    });
    let start = std::time::Instant::now();
    let result = Producer::connect(
        &format!("ws://{addr}/v1/mocap/synthetic"),
        test_producer_hello(),
    );
    let elapsed = start.elapsed();
    server.join().unwrap();
    assert!(
        result.is_err(),
        "producer accepted an ACK after the total deadline"
    );
    assert!(
        elapsed < Duration::from_secs(1),
        "ACK drip renewed establishment budget: {elapsed:?}"
    );
}

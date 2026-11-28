use edge_core::mocap::SourceKind;
use mocap_service::{
    health::{Receiver, ReceiverConfig},
    wire::{Hello, RawPacket},
};
fn hello(kind: SourceKind) -> Hello {
    Hello::new(
        "secret-example-token".into(),
        "capture".into(),
        "device".into(),
        "stream-1".into(),
        kind,
    )
}
fn raw(seq: &str, json: &str) -> RawPacket {
    RawPacket {
        device_id: "device".into(),
        packet_sequence: seq.into(),
        capture_monotonic_ns: seq.into(),
        raw_json: json.into(),
    }
}
#[test]
fn authentication_competition_and_kind_binding_do_not_replace_active_source() {
    let mut r = Receiver::new(ReceiverConfig::new(
        "secret-example-token".into(),
        "capture".into(),
        "device".into(),
    ));
    let mut bad = hello(SourceKind::Native);
    bad.token = "wrong".into();
    assert!(r.connect(bad, SourceKind::Native, 0).is_err());
    assert!(!r.state(0).connected);
    let id = r
        .connect(hello(SourceKind::Native), SourceKind::Native, 1)
        .unwrap();
    assert!(r
        .connect(hello(SourceKind::Native), SourceKind::Native, 2)
        .is_err());
    assert!(r
        .connect(hello(SourceKind::Replay), SourceKind::Native, 2)
        .is_err());
    assert_eq!(r.state(2).source_kind, Some(SourceKind::Native));
    r.disconnect(id, "disconnected");
    assert!(!r.state(3).connected);
}
#[test]
fn duplicate_malformed_timeout_and_reconnect_invalidate_without_renewing_old_parts() {
    let mut r = Receiver::new(ReceiverConfig::new(
        "secret-example-token".into(),
        "capture".into(),
        "device".into(),
    ));
    let id = r
        .connect(hello(SourceKind::Synthetic), SourceKind::Synthetic, 1)
        .unwrap();
    let head = r#"{"functionName":"Tracking","value":{"Head":{"pose":"1,2,3,0,0,0,1"}}}"#;
    r.packet(id, raw("1", head), 10).unwrap();
    assert!(r.state(10).streaming);
    assert!(!r.state(10).data_ready);
    assert!(r.packet(id, raw("1", head), 20).is_err());
    assert!(!r.state(20).streaming);
    r.packet(
        id,
        raw("2", r#"{"functionName":"Tracking","value":{}}"#),
        30,
    )
    .unwrap();
    assert!(r.state(30).frame.unwrap().head.is_none());
    assert!(r.packet(id, raw("3", "bad"), 40).is_err());
    assert!(!r.state(40).streaming);
    r.packet(id, raw("4", head), 50).unwrap();
    assert!(!r.state(100_000_051).streaming);
    r.disconnect(id, "end_of_stream");
    let mut h = hello(SourceKind::Synthetic);
    h.stream_id = "stream-2".into();
    let id2 = r.connect(h, SourceKind::Synthetic, 110_000_000).unwrap();
    assert!(r.state(110_000_000).frame.is_none());
    assert!(r.packet(id, raw("5", head), 110_000_001).is_err());
    r.packet(id2, raw("1", head), 110_000_001).unwrap();
    assert!(r.state(110_000_001).streaming);
}
#[test]
fn adversarial_sequence_gaps_saturate_counters_across_sessions_instead_of_panicking() {
    let mut r = Receiver::new(ReceiverConfig::new(
        "secret-example-token".into(),
        "capture".into(),
        "device".into(),
    ));
    let payload = r#"{"functionName":"Tracking","value":{}}"#;
    for stream in ["counter-stream-1", "counter-stream-2"] {
        let mut h = hello(SourceKind::Synthetic);
        h.stream_id = stream.into();
        let id = r.connect(h, SourceKind::Synthetic, 0).unwrap();
        r.packet(id, raw("1", payload), 1).unwrap();
        r.packet(id, raw("18446744073709551615", payload), 2)
            .unwrap();
        r.disconnect(id, "end_of_stream");
    }
    assert_eq!(r.state(3).counters.sequence_gaps, "18446744073709551615");
}

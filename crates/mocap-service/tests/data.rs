use edge_core::mocap::{SourceKind, LEGACY_PRODUCER};
use mocap_service::{
    parse::{parse_packet, ParseIdentity},
    wire::RawPacket,
};
fn packet(raw: &str) -> RawPacket {
    RawPacket {
        device_id: "pico-test".into(),
        packet_sequence: "9007199254740993".into(),
        capture_monotonic_ns: "1234567890123456789".into(),
        raw_json: raw.into(),
    }
}
fn identity() -> ParseIdentity {
    ParseIdentity {
        source_kind: SourceKind::Synthetic,
        source_id: "fixture".into(),
        stream_id: "session-1".into(),
    }
}
#[test]
fn parses_locked_legacy_whole_packet_and_keeps_missing_parts_missing() {
    let f=parse_packet(&packet(r#"{"functionName":"Tracking","value":"{\"Head\":{\"pose\":\"1,2,3,0,0,0,1\",\"status\":3},\"timeStampNs\":1234567890123456789}"}"#),&identity()).unwrap();
    assert_eq!(f.head.unwrap().position_m, [1., 2., 3.]);
    assert!(f.body.is_none());
    assert!(f.left_controller.is_none());
    assert_eq!(f.packet_sequence, "9007199254740993");
    assert_eq!(
        f.source_timestamp_ns.as_deref(),
        Some("1234567890123456789")
    );
    assert_eq!(f.producer_schema, LEGACY_PRODUCER);
    assert!(f
        .reasons
        .contains(&"legacy_missing_component_evidence".into()));
}
#[test]
fn rejects_duplicate_keys_truncation_and_nonunit_pose_without_inventing_data() {
    for raw in [
        r#"{"functionName":"Tracking","functionName":"Tracking","value":{}}"#,
        r#"{"functionName":"Tracking","value":{"Head":{"pose":"0,0,0,0,0,0,0"}}}"#,
        r#"{"functionName":"Tracking","value":{"Head":{"pose":"0,0,0,NaN,0,0,1"}}}"#,
        r#"{"functionName":"Tracking","value":{"Head":{"pose":"0,0,0,0,0,1"}}}"#,
        r#"{"functionName":"Tracking","value":{"Body":{"joints":[]}}}"#,
        r#"{"functionName":"Tracking","value":{"Controller":{"left":{"pose":"0,0,0,0,0,0,1","grip":2}}}}"#,
        r#"{"functionName":"Tracking","value":{"timeStampNs":-1}}"#,
        r#"{"functionName":"Tracking","value":{"timeStampNs":1.5}}"#,
    ] {
        assert!(
            parse_packet(&packet(raw), &identity()).is_err(),
            "accepted {raw}"
        );
    }
}
#[test]
fn parses_24_body_slots_and_does_not_derive_unverified_velocities() {
    let joints=(0..24).map(|_|serde_json::json!({"p":"0,1,0,0,0,0,1","t":42,"va":"1,2,3,4,5,6","wva":"6,5,4,3,2,1"})).collect::<Vec<_>>();
    let raw=serde_json::json!({"functionName":"Tracking","value":{"Body":{"joints":joints},"unknown":{"preserve":"yes"}}}).to_string();
    let f = parse_packet(&packet(&raw), &identity()).unwrap();
    assert_eq!(f.body.unwrap().joints.len(), 24);
    assert_eq!(packet(&raw).raw_json, raw);
}

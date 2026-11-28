#![cfg(feature = "q1")]
use edge_core::policy_rpc::{
    clock_ns, read_frame, write_frame, Request, RequestKind, MAX_FRAME_BYTES, VERSION,
};
use std::io::Cursor;
fn command() -> Request {
    Request {
        version: VERSION,
        request_id: "r1".into(),
        issued_at_ns: 1_000_000_000,
        expires_at_ns: 1_200_000_000,
        expected_service_instance: Some("worker-a".into()),
        kind: RequestKind::Command {
            generation: 1,
            received_at_ns: 950_000_000,
            command: serde_json::json!({"kind":"start"}),
        },
    }
}
#[test]
fn bounded_frames_roundtrip_and_reject_invalid_payloads() {
    let mut bytes = Vec::new();
    write_frame(&mut bytes, &command()).unwrap();
    let value: Request = read_frame(&mut Cursor::new(bytes)).unwrap();
    assert!(matches!(
        value.kind,
        RequestKind::Command {
            received_at_ns: 950_000_000,
            ..
        }
    ));
    for bytes in [
        0u32.to_be_bytes().to_vec(),
        ((MAX_FRAME_BYTES + 1) as u32).to_be_bytes().to_vec(),
        vec![0, 0, 0, 1, b'{'],
        vec![0, 0, 0, 4, b'{'],
    ] {
        assert!(read_frame::<Request>(&mut Cursor::new(bytes)).is_err());
    }
    assert!(write_frame(&mut Vec::new(), &"x".repeat(MAX_FRAME_BYTES)).is_err());
}
#[test]
fn requests_reject_wrong_version_deadlines_future_and_stale_source() {
    assert!(command().validate(1_050_000_000).is_ok());
    for mutate in [
        |r: &mut Request| r.version = 2,
        |r: &mut Request| r.issued_at_ns = 1_100_000_000,
        |r: &mut Request| r.expires_at_ns = 999_999_999,
        |r: &mut Request| r.expires_at_ns = 1_200_000_001,
        |r: &mut Request| r.expected_service_instance = None,
        |r: &mut Request| {
            r.kind = RequestKind::Command {
                generation: 1,
                received_at_ns: 1_000_000_001,
                command: serde_json::Value::Null,
            }
        },
        |r: &mut Request| {
            r.kind = RequestKind::Command {
                generation: 1,
                received_at_ns: 1,
                command: serde_json::Value::Null,
            }
        },
    ] {
        let mut r = command();
        mutate(&mut r);
        assert!(r.validate(1_050_000_000).is_err());
    }
    assert!(command().validate(1_200_000_000).is_err());
}
#[test]
fn wire_uses_nested_tag_and_rejects_unknown_fields() {
    let value = serde_json::to_value(command()).unwrap();
    assert_eq!(value["kind"]["kind"], "command");
    let mut invalid = value;
    invalid["unexpected"] = true.into();
    assert!(serde_json::from_value::<Request>(invalid).is_err());
    let a = clock_ns().unwrap();
    let b = clock_ns().unwrap();
    assert!(a > 0 && b >= a);
}

//! Independent integration coverage for the v2 decoder/receiver boundary.
#[path = "../src/verified.rs"]
mod verified;
use edge_core::{
    mocap::SourceKind,
    mocap_v2::{Deadman, Point, FIVE_SLOTS, FRAME_SCHEMA, PROFILE},
};
use verified::*;

#[test]
fn decoded_source_cannot_claim_native_or_bypass_binding() {
    let binding = SourceBinding {
        source_kind: SourceKind::Replay,
        producer: "test-v2".into(),
        producer_verified: true,
        source_id: "pico".into(),
        device_id: "dev".into(),
        stream_id: "stream".into(),
        source_clock_id: "test-clock".into(),
        clock_offset_min_ns: 0,
        clock_offset_max_ns: 0,
        clock_verified: true,
        clock_valid_until_ns: 2000,
    };
    let calibration = Calibration {
        id: "test-calibration".into(),
        hash: "a".repeat(64),
        epoch: 1,
        world_basis: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        world_translation_m: [0.; 3],
        scale: 1.,
        joints: std::array::from_fn(|i| JointCalibration {
            source_slot: FIVE_SLOTS[i],
            local_offset_m: [0.; 3],
            joint_rotation_wxyz: [1., 0., 0., 0.],
        }),
    };
    let frame = Frame {
        schema: FRAME_SCHEMA.into(),
        profile: PROFILE.into(),
        producer: binding.producer.clone(),
        source_id: binding.source_id.clone(),
        device_id: binding.device_id.clone(),
        stream_id: binding.stream_id.clone(),
        packet_sequence: 1,
        calibration_id: calibration.id.clone(),
        calibration_hash: calibration.hash.clone(),
        calibration_epoch: 1,
        recentered: false,
        points: FIVE_SLOTS
            .iter()
            .map(|&source_slot| Point {
                source_slot,
                sample_sequence: 1,
                sample_source_ns: 990,
                valid: true,
                tracked: true,
                position_m: [0., 0., 1.],
                quaternion_xyzw: [0., 0., 0., 1.],
            })
            .collect(),
        deadman: Deadman {
            sample_sequence: 1,
            sample_source_ns: 990,
            focused: true,
            pressed: true,
        },
    };
    let json = serde_json::to_vec(&frame).unwrap();
    assert!(json.len() < MAX_SDK_JSON_BYTES);
    let mut verifier = Verifier::new(binding, calibration, 100, 20).unwrap();
    let got = decode_and_verify(&mut verifier, &json, 1000).unwrap();
    assert_eq!(got.source_kind, SourceKind::Replay);
    assert!(!got.native_deadman_authorized);
    assert_eq!(got.positions_m[0], [0., 0., 1.]);
    let mut spoofed = serde_json::to_value(frame).unwrap();
    spoofed["source_kind"] = "native".into();
    assert!(decode_frame(&serde_json::to_vec(&spoofed).unwrap()).is_err());
}

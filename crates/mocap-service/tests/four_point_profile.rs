use edge_core::{mocap::SourceKind, mocap_v2::PROFILE_FOUR_POINT};
use mocap_service::v2::{fixture_config, fixture_frame, Receiver};

#[test]
fn receiver_pins_four_point_profile_and_reports_estimated_pelvis() {
    let mut config = fixture_config();
    config.profile = PROFILE_FOUR_POINT.into();
    let mut rx = Receiver::new(config.clone()).unwrap();
    rx.connect("four-point", SourceKind::Synthetic, 1).unwrap();
    let mut f = fixture_frame(&config, "four-point", 1, 100);
    f.points[0].tracked = false;
    rx.packet(&serde_json::to_string(&f).unwrap(), 110).unwrap();
    let s = rx.state(120);
    assert_eq!(s["input_profile"], PROFILE_FOUR_POINT);
    assert_eq!(s["latest"]["input_profile"], PROFILE_FOUR_POINT);
    assert_eq!(s["latest"]["point_origins"][0], "sdk_estimated");
    assert_eq!(s["motor_permission"], false);
    let mut stale = fixture_frame(&config, "four-point", 2, 200);
    stale.points[0].sample_source_ns = 100;
    stale.points[0].sample_sequence = 1;
    assert!(rx
        .packet(&serde_json::to_string(&stale).unwrap(), 210)
        .is_err());
}

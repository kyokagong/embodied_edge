#![cfg(feature = "execution-v3")]
//! Cross-language configuration contract only: never initializes ROS or an SDK.
use robot_runtime::q1_sdk_entry::preflight_sdk_entry;
use std::path::Path;

#[test]
#[ignore = "requires root-owned Q1_TRIAL_PREFLIGHT_ENTRY fixture; no hardware or model inference"]
fn generated_neutral_session_passes_configuration_preflight_without_side_effects() {
    let file = std::env::var("Q1_TRIAL_PREFLIGHT_ENTRY").expect("fixture path");
    let bytes = std::fs::read(&file).unwrap();
    use sha2::{Digest, Sha256};
    let hash = format!("{:x}", Sha256::digest(&bytes));
    let config: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
    let audit = Path::new(config["write"]["audit_file"].as_str().unwrap());
    assert!(!audit.exists());
    let checked = preflight_sdk_entry(Path::new(&file), Some(&hash), true).unwrap();
    let physical = checked.physical.unwrap();
    assert!(!physical.hardware.hardware_watchdog_verified);
    assert!(!physical.hardware.sdk_nonblocking_verified);
    assert!(physical.hardware.supervised_standing_trial.is_some());
    assert!(
        !audit.exists(),
        "preflight cannot create audit/runtime/publisher"
    );
}

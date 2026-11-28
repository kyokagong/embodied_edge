#![cfg(feature = "supermimic")]
use policy_runner::adapters::blinkmimic::platform::{capabilities, native_interface, PolicyStatus};

#[test]
fn catalog_never_turns_numerical_parity_into_hardware_qualification() {
    let status = PolicyStatus {
        feedback_valid: true,
        protocol_matches: true,
        faulted: false,
        operator_authorized: true,
        hardware_qualified: false,
    };
    let catalog = capabilities(&status);
    let motion = catalog.iter().find(|c| c.id == "motion.named@1").unwrap();
    assert!(!motion.effective());
    assert!(motion.reasons().contains(&"hardware_not_qualified"));
    for id in [
        "teleop.full_body@1",
        "speech.input@1",
        "expression.play@1",
        "gamepad.input@1",
        "mocap.capture@1",
    ] {
        let capability = catalog.iter().find(|c| c.id == id).unwrap();
        assert!(!capability.supported.value);
        assert!(!capability.effective());
    }
}
#[test]
fn runtime_feedback_fault_and_operator_each_gate_motion() {
    let mut status = PolicyStatus {
        feedback_valid: true,
        protocol_matches: true,
        faulted: false,
        operator_authorized: true,
        hardware_qualified: true,
    };
    assert!(capabilities(&status)
        .iter()
        .find(|c| c.id == "motion.named@1")
        .unwrap()
        .effective());
    status.feedback_valid = false;
    assert!(!capabilities(&status)[0].effective());
    status.feedback_valid = true;
    status.protocol_matches = false;
    assert!(!capabilities(&status)[0].effective());
    status.protocol_matches = true;
    status.faulted = true;
    assert!(!capabilities(&status)[0].effective());
    status.faulted = false;
    status.operator_authorized = false;
    assert!(!capabilities(&status)[0].effective());
}
#[test]
fn q1_tensor_layout_stays_in_the_q1_adapter() {
    let abi = native_interface();
    assert_eq!(abi.inputs[0].name, "obs_history");
    assert_eq!(abi.inputs[0].shape, vec![1, 10, 78]);
    assert_eq!(abi.inputs[1].shape, vec![1, 594]);
    assert_eq!(abi.outputs[0].shape, vec![1, 22]);
}

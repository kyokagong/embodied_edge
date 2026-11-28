//! Q1-specific compatibility facade. This module never owns an SDK writer.
use edge_core::{
    capability::{Capability, Condition},
    model::{ModelInterface, TensorSpec},
};

pub struct PolicyStatus {
    pub feedback_valid: bool,
    pub protocol_matches: bool,
    pub faulted: bool,
    pub operator_authorized: bool,
    pub hardware_qualified: bool,
}
fn condition(value: bool, reason: &str) -> Condition {
    if value {
        Condition::yes()
    } else {
        Condition::no(reason)
    }
}
pub fn capabilities(status: &PolicyStatus) -> Vec<Capability> {
    let available = if status.faulted {
        Condition::no("runtime_fault")
    } else if !status.protocol_matches {
        Condition::no("runtime_protocol_mismatch")
    } else {
        condition(status.feedback_valid, "feedback_unavailable")
    };
    let mut catalog = vec![Capability {
        id: "motion.named@1".into(),
        supported: Condition::yes(),
        qualified: condition(status.hardware_qualified, "hardware_not_qualified"),
        enabled: Condition::yes(),
        available,
        authorized: condition(status.operator_authorized, "operator_lease_required"),
    }];
    for id in [
        "teleop.full_body@1",
        "speech.input@1",
        "speech.output@1",
        "expression.play@1",
        "gamepad.input@1",
        "mocap.capture@1",
    ] {
        catalog.push(Capability {
            id: id.into(),
            supported: Condition::no("provider_not_implemented"),
            qualified: Condition::no("not_verified"),
            enabled: Condition::no("disabled"),
            available: Condition::no("unavailable"),
            authorized: Condition::no("unavailable"),
        });
    }
    catalog
}
pub fn native_interface() -> ModelInterface {
    let tensor = |name: &str, shape: Vec<i64>| TensorSpec {
        name: name.into(),
        dtype: "float32".into(),
        shape,
    };
    ModelInterface {
        inputs: vec![
            tensor("obs_history", vec![1, 10, 78]),
            tensor("goal", vec![1, 594]),
        ],
        outputs: vec![tensor("actions", vec![1, 22])],
    }
}

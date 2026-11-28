use control_core::session::OperatorLease;
use edge_core::{
    capability::{Capability, Condition},
    model::{ModelInterface, TensorSpec},
};

fn ready() -> Capability {
    Capability {
        id: "motion.named@1".into(),
        supported: Condition::yes(),
        qualified: Condition::yes(),
        enabled: Condition::yes(),
        available: Condition::yes(),
        authorized: Condition::yes(),
    }
}

#[test]
fn every_capability_constraint_is_required_and_reason_is_preserved() {
    assert!(ready().effective());
    for field in 0..5 {
        let mut c = ready();
        let conditions = [
            &mut c.supported,
            &mut c.qualified,
            &mut c.enabled,
            &mut c.available,
            &mut c.authorized,
        ];
        *conditions.into_iter().nth(field).unwrap() = Condition::no("not_verified");
        assert!(!c.effective());
        assert_eq!(c.reasons(), vec!["not_verified"]);
    }
}

#[test]
fn lease_fences_other_operators_replays_and_expiration() {
    let mut lease = OperatorLease::new(0.6).unwrap();
    assert!(!lease.owns("a", 0.0));
    lease.renew("a", 1, 10.0).unwrap();
    assert!(lease.owns("a", 10.6));
    assert!(!lease.owns("a", 10.601));
    assert!(lease.renew("b", 1, 10.59).is_err());
    assert!(lease.renew("a", 1, 10.2).is_err());
    lease.renew("b", 1, 10.6).unwrap();
    assert!(!lease.owns("a", 10.6));
    assert!(lease.owns("b", 10.6));
    assert_eq!(lease.last_input_at(), 10.6);
}

#[test]
fn nonfinite_and_regressed_clocks_never_authorize_or_mutate_the_lease() {
    assert!(OperatorLease::new(f64::NAN).is_err());
    assert!(OperatorLease::new(0.0).is_err());
    let mut lease = OperatorLease::new(0.6).unwrap();
    lease.renew("a", 1, 10.0).unwrap();
    for now in [f64::NAN, f64::INFINITY, 9.0, -1.0] {
        assert!(!lease.owns("a", now));
        assert!(lease.renew("a", 2, now).is_err());
    }
    assert_eq!(lease.last_input_at(), 10.0);
    lease.renew("a", 2, 10.2).unwrap();
}

#[test]
fn tensor_contract_checks_names_types_and_shapes_without_fixed_joint_count() {
    let spec = TensorSpec {
        name: "actions".into(),
        dtype: "float32".into(),
        shape: vec![1, 21],
    };
    let expected = ModelInterface {
        inputs: vec![],
        outputs: vec![spec.clone()],
    };
    assert!(expected.validate(&expected).is_ok());
    for wrong in [
        TensorSpec {
            name: "raw".into(),
            ..spec.clone()
        },
        TensorSpec {
            dtype: "float64".into(),
            ..spec.clone()
        },
        TensorSpec {
            shape: vec![1, 22],
            ..spec
        },
    ] {
        assert!(expected
            .validate(&ModelInterface {
                inputs: vec![],
                outputs: vec![wrong]
            })
            .is_err());
    }
}

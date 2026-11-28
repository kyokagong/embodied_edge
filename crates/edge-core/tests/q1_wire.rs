#![cfg(feature = "q1")]
use edge_core::compat::q1::types::{Request, Target};

#[test]
fn existing_arm_and_release_wire_discriminants_and_u64_order_are_stable() {
    assert_eq!(
        bincode::serialize(&Request::Arm {
            session: 0x0102030405060708
        })
        .unwrap(),
        [2, 0, 0, 0, 8, 7, 6, 5, 4, 3, 2, 1]
    );
    assert_eq!(
        bincode::serialize(&Request::Release { session: None }).unwrap(),
        [6, 0, 0, 0, 0]
    );
}

#[test]
fn fixed_22_axis_policy_target_wire_preserves_every_field_position() {
    let target = Target {
        session: 11,
        epoch: 12,
        sequence: 13,
        generated: 14.,
        observation: 15.,
        expires: 16.,
        operator_expires: 16.6,
        moving: false,
        q: [0.25; 22],
        raw: [-0.5; 22],
        gain_scale: 1.,
    };
    let request = Request::PolicyTarget {
        version: 2,
        target: Box::new(target),
        reference_rotation: [[1., 2., 3.], [4., 5., 6.], [7., 8., 9.]],
    };
    let mut bytes = Vec::new();
    for n in [1u32, 2] {
        bytes.extend(n.to_le_bytes());
    }
    for n in [11u64, 12, 13] {
        bytes.extend(n.to_le_bytes());
    }
    for n in [14f64, 15., 16., 16.6] {
        bytes.extend(n.to_le_bytes());
    }
    bytes.push(0);
    for n in [0.25f32; 22]
        .into_iter()
        .chain([-0.5; 22])
        .chain([1.])
        .chain([1., 2., 3., 4., 5., 6., 7., 8., 9.])
    {
        bytes.extend(n.to_le_bytes());
    }
    assert_eq!(bincode::serialize(&request).unwrap(), bytes);
    let decoded: Request = bincode::deserialize(&bytes).unwrap();
    assert!(
        matches!(decoded, Request::PolicyTarget { version:2, target, .. } if target.session==11 && target.raw==[-0.5;22] && target.operator_expires==16.6)
    );
}

#![cfg(feature = "supermimic")]
use policy_runner::adapters::blinkmorph::package::Package;
#[test]
fn q1_package_identity_and_rejects_wrong_robot() {
    let Some(root) = std::env::var_os("BLINKMORPH_PACKAGE") else {
        return;
    };
    let p = Package::load(std::path::Path::new(&root), "q1").unwrap();
    assert_eq!(p.robot, "q1");
    assert_eq!(p.constants["morph"].len(), 154);
    assert!(Package::load(std::path::Path::new(&root), "../q1").is_err());
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn approved_6000_bundle_loads_its_own_statistics_and_iteration() {
    let root = std::env::var_os("BLINKMORPH_6000_PACKAGE").unwrap();
    let p = Package::load(std::path::Path::new(&root), "q1").unwrap();
    assert_eq!(
        p.source_manifest_sha,
        "16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156"
    );
    assert_eq!(p.metadata["iteration"], 6000);
    assert_eq!(
        p.model_sha,
        "d756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65"
    );
    let old_root = std::env::var_os("BLINKMORPH_PACKAGE").unwrap();
    let old = Package::load(std::path::Path::new(&old_root), "q1").unwrap();
    assert_eq!(
        old.source_manifest_sha,
        "85e91489dc1308a6066ab80441b389f395ccc8f200f03c88d007af610b820323"
    );
    assert_eq!(old.metadata["iteration"], 5000);
    assert_ne!(p.constants["obs_mean"], old.constants["obs_mean"]);
}

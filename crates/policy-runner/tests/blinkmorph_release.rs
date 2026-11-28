#![cfg(feature = "supermimic")]
use policy_runner::adapters::blinkmorph::release;
#[test]
#[ignore = "requires original model bundle"]
fn immutable_import_is_idempotent_and_detects_changes() {
    let root = std::env::var_os("BLINKMORPH_PACKAGE").expect("BLINKMORPH_PACKAGE required");
    let dest = std::env::temp_dir().join(format!("blinkmorph-import-test-{}", std::process::id()));
    assert!(!dest.exists());
    let a = release::import(std::path::Path::new(&root), &dest).unwrap();
    assert_eq!(a.robot, "q1");
    assert_eq!(
        a,
        release::import(std::path::Path::new(&root), &dest).unwrap()
    );
    let model = dest.join(&a.release_id).join("bundle/model/q1/policy.onnx");
    let mut perm = std::fs::metadata(&model).unwrap().permissions();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        perm.set_mode(0o644);
    }
    std::fs::set_permissions(&model, perm).unwrap();
    std::fs::write(&model, b"damaged graph").unwrap();
    assert!(release::open(&dest.join(&a.release_id)).is_err());
    assert!(release::import(std::path::Path::new(&root), &dest).is_err());
    std::fs::remove_dir_all(dest).unwrap();
}

#[test]
#[ignore = "requires original 5000 and 6000 model bundles"]
fn imports_keep_5000_and_6000_identities_separate_and_reject_a_spoofed_identity() {
    let old_root = std::env::var_os("BLINKMORPH_PACKAGE").unwrap();
    let new_root = std::env::var_os("BLINKMORPH_6000_PACKAGE").unwrap();
    let dest = std::env::temp_dir().join(format!(
        "blinkmorph-version-import-{}-{}",
        std::process::id(),
        rand::random::<u64>()
    ));
    let new = release::import(std::path::Path::new(&new_root), &dest).unwrap();
    assert_eq!(new.release_id, "q1-blinkmorph-6000-16b375b0e98f3f80");
    assert_eq!(
        new.source_manifest_sha256,
        "16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156"
    );
    assert_eq!(new.files["SHA256SUMS_ALL"], new.source_manifest_sha256);
    assert_eq!(release::open(&dest.join(&new.release_id)).unwrap(), new);
    assert_eq!(
        release::import(std::path::Path::new(&new_root), &dest).unwrap(),
        new
    );

    let old = release::import(std::path::Path::new(&old_root), &dest).unwrap();
    assert_eq!(old.release_id, "q1-blinkmorph-5000-85e91489dc1308a6");
    assert_eq!(release::open(&dest.join(&old.release_id)).unwrap(), old);
    let mut spoofed = new.clone();
    spoofed.release_id = old.release_id;
    spoofed.source_manifest_sha256 = old.source_manifest_sha256;
    std::fs::write(
        dest.join(&new.release_id).join("release.json"),
        serde_json::to_vec(&spoofed).unwrap(),
    )
    .unwrap();
    assert!(release::open(&dest.join(&new.release_id)).is_err());
    std::fs::remove_dir_all(dest).unwrap();
}

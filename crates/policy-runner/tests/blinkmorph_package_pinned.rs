#![cfg(feature = "supermimic")]
use policy_runner::{
    adapters::blinkmorph::{
        package::{Package, PackageTrust, CONSTANTS},
        reference, release,
    },
    integrity::hash,
};
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};
struct Fixture {
    root: PathBuf,
    trust: PackageTrust,
}
impl Fixture {
    fn new(mut change: impl FnMut(&mut Value)) -> Self {
        let root = std::env::temp_dir().join(format!(
            "policy-pin-{}-{}",
            std::process::id(),
            rand::random::<u64>()
        ));
        std::fs::create_dir_all(root.join("bundle/model/q1")).unwrap();
        let mut inputs = serde_json::Map::new();
        for (name, n) in CONSTANTS {
            inputs.insert(
                name.into(),
                json!(vec![if name.ends_with("_var") { 1.0 } else { 0.0 }; n]),
            );
        }
        let mut metadata = json!({"iteration":7000,"goal_version":2,"kp_goal_version":10,"goal_anchor":"reference","human_interface":true,"inputs":inputs,
            "robot":{"robot":"q1","native_joint_names":["joint0"],"default_joint_pos":[0.0],"action_scale":[0.25],"translator":{"perm":std::iter::once(0).chain(std::iter::repeat_n(-1,28)).collect::<Vec<_>>(),"sign":vec![1.0;29],"offset":vec![0.0;29]},"imu_body":"pelvis","anchor_body":"pelvis","fk":{"anchor":0,"bodies":[{"name":"pelvis","parent":-1,"quat":[1.0,0.0,0.0,0.0],"joints":[]}]}}});
        change(&mut metadata);
        std::fs::write(
            root.join("bundle/model/q1/q1.json"),
            serde_json::to_vec(&metadata).unwrap(),
        )
        .unwrap();
        std::fs::write(
            root.join("bundle/model/q1/policy.onnx"),
            b"opaque test artifact; never loaded",
        )
        .unwrap();
        std::fs::write(root.join("bundle/extra.txt"), b"also pinned").unwrap();
        let model = hash(&root.join("bundle/model/q1/policy.onnx")).unwrap();
        let metadata = hash(&root.join("bundle/model/q1/q1.json")).unwrap();
        let extra = hash(&root.join("bundle/extra.txt")).unwrap();
        std::fs::write(
            root.join("bundle/SHA256SUMS_ALL"),
            format!(
                "{model}  model/q1/policy.onnx\n{metadata}  model/q1/q1.json\n{extra}  extra.txt\n"
            ),
        )
        .unwrap();
        let source = hash(&root.join("bundle/SHA256SUMS_ALL")).unwrap();
        let files: BTreeMap<String, String> = [
            ("model/q1/policy.onnx".into(), model.clone()),
            ("model/q1/q1.json".into(), metadata.clone()),
            ("extra.txt".into(), extra),
            ("SHA256SUMS_ALL".into(), source.clone()),
        ]
        .into();
        let release = json!({"schema":"embodied.policy.release/v1","release_id":format!("q1-blinkmorph-7000-{}",&source[..16]),"family":"blinkmorph","robot":"q1","adapter_revision":1,"source_manifest_sha256":source,"model_sha256":model,"metadata_sha256":metadata,"files":files,"hardware_qualified":false});
        std::fs::write(
            root.join("release.json"),
            serde_json::to_vec(&release).unwrap(),
        )
        .unwrap();
        Self {
            root,
            trust: PackageTrust {
                source_manifest_sha256: source,
                model_sha256: model,
                metadata_sha256: metadata,
            },
        }
    }
    fn bundle(&self) -> PathBuf {
        self.root.join("bundle")
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.root);
    }
}
#[test]
fn new_compatible_checkpoint_loads_only_with_explicit_pins_and_has_no_recovery() {
    let f = Fixture::new(|_| {});
    assert!(Package::load(&f.bundle(), "q1").is_err());
    let p = Package::load_pinned(&f.bundle(), "q1", &f.trust).unwrap();
    assert_eq!(p.metadata["iteration"], 7000);
    assert!(reference::load_recovery(&p).unwrap().is_none());
    let manifest = release::open_pinned(&f.root, &f.trust).unwrap();
    assert!(!manifest.hardware_qualified);
    assert!(release::open(&f.root).is_err());
}
#[test]
fn pinned_model_metadata_manifest_and_every_listed_artifact_are_checked() {
    let f = Fixture::new(|_| {});
    for slot in 0..3 {
        let mut trust = f.trust.clone();
        match slot {
            0 => trust.source_manifest_sha256 = "0".repeat(64),
            1 => trust.model_sha256 = "0".repeat(64),
            _ => trust.metadata_sha256 = "0".repeat(64),
        };
        assert!(Package::load_pinned(&f.bundle(), "q1", &trust).is_err());
    }
    std::fs::write(f.bundle().join("extra.txt"), b"tampered").unwrap();
    assert!(Package::load_pinned(&f.bundle(), "q1", &f.trust).is_err());
}
#[test]
fn pinning_never_bypasses_metadata_abi_or_release_hardware_rejection() {
    for mutate in [
        |m: &mut Value| m["iteration"] = 0.into(),
        |m: &mut Value| m["goal_version"] = 3.into(),
        |m: &mut Value| m["inputs"]["obs_mean"] = json!([0.0]),
        |m: &mut Value| m["robot"]["translator"]["perm"] = json!([0]),
    ] {
        let f = Fixture::new(mutate);
        assert!(Package::load_pinned(&f.bundle(), "q1", &f.trust).is_err());
    }
    let f = Fixture::new(|_| {});
    let path = f.root.join("release.json");
    let mut m: Value = serde_json::from_slice(&std::fs::read(&path).unwrap()).unwrap();
    m["hardware_qualified"] = true.into();
    std::fs::write(&path, serde_json::to_vec(&m).unwrap()).unwrap();
    assert!(release::open_pinned(&f.root, &f.trust).is_err());
    assert!(Package::load_pinned(
        Path::new("/nonexistent"),
        "q1",
        &PackageTrust {
            source_manifest_sha256: "bad".into(),
            model_sha256: "bad".into(),
            metadata_sha256: "bad".into()
        }
    )
    .is_err());
}

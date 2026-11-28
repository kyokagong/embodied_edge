#![cfg(feature = "supermimic")]
use ndarray::{Array1, Array2};
use ndarray_npy::NpzReader;
use policy_runner::adapters::blinkmorph::{
    model::{Input, Mode, Model},
    package::Package,
    split,
};
use std::{fs::File, path::PathBuf};
#[test]
#[ignore = "requires local supplied models and ORT_DYLIB_PATH"]
fn split_graphs_match_original_and_enforce_pins_and_h1() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let package_path = std::env::var_os("BLINKMORPH_6000_PACKAGE").map(PathBuf::from)
        .unwrap_or_else(|| root.join("resources/policies/q1/blinkmorph/q1-blinkmorph-6000-16b375b0e98f3f80/bundle"));
    let package = Package::load(&package_path, "q1")
    .unwrap();
    let path = std::env::var_os("BLINKMORPH_SPLIT_MANIFEST").map(PathBuf::from)
        .unwrap_or_else(|| root.join("resources/policies/q1/blinkmorph-split/6000-q1/manifest.json"));
    let config = split::Config {
        sha256: policy_runner::integrity::hash(&path).unwrap(),
        manifest: path,
    };
    let mut original = Model::load(&package, 2).unwrap();
    let mut optimized = Model::load_split(&package, 2, Some(&config)).unwrap();
    let mut z =
        NpzReader::new(File::open(package.root.join("validation/q1-parity-inputs.npz")).unwrap())
            .unwrap();
    let h: Array2<f32> = z.by_name("obs_history").unwrap();
    let m: Array2<f32> = z.by_name("goal_motion").unwrap();
    let human: Array2<f32> = z.by_name("goal_human").unwrap();
    let heading: Array2<f32> = z.by_name("human_heading").unwrap();
    let points: Array2<bool> = z.by_name("human_point_mask").unwrap();
    let frames: Array2<bool> = z.by_name("human_frame_mask").unwrap();
    let hm: Array1<bool> = z.by_name("human_heading_mask").unwrap();
    for row in 0..4 {
        let input = Input {
            history: h.row(row).to_vec(),
            motion: m.row(row).to_vec(),
            human: human.row(row).to_vec(),
            heading: heading.row(row).to_vec(),
            points: std::array::from_fn(|i| points[[row, i]]),
            frames: std::array::from_fn(|i| frames[[row, i]]),
            heading_valid: hm[row],
        };
        for mode in [Mode::Motion, Mode::HumanH1] {
            let a = original.infer(&input, mode).unwrap();
            let b = optimized.infer(&input, mode).unwrap();
            assert!(a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-4));
        }
        let mut bad = input;
        bad.frames[1] = true;
        assert!(optimized.infer(&bad, Mode::HumanH1).is_err());
    }
    let mut bad = config.clone();
    bad.sha256 = "0".repeat(64);
    assert!(Model::load_split(&package, 1, Some(&bad)).is_err());
    let mut wrong = package;
    wrong.json_sha = "0".repeat(64);
    assert!(Model::load_split(&wrong, 1, Some(&config)).is_err());
}

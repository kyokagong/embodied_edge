#![cfg(feature = "supermimic")]
use ndarray::{Array0, Array2, Array3};
use ndarray_npy::NpzWriter;
use policy_runner::{
    adapters::blinkmorph::{
        package::Package,
        reference::{self, load_npz},
    },
    blinkmorph_features::{motion_goal, RobotProfile},
};
use std::{fs::File, io::Write, path::PathBuf};
fn npy_names(names: &[&str]) -> Vec<u8> {
    let width = names.iter().map(|s| s.chars().count()).max().unwrap_or(1);
    let header = format!(
        "{{'descr': '<U{width}', 'fortran_order': False, 'shape': ({},), }}\n",
        names.len()
    );
    let mut out = b"\x93NUMPY\x01\x00".to_vec();
    out.extend_from_slice(&(header.len() as u16).to_le_bytes());
    out.extend_from_slice(header.as_bytes());
    for n in names {
        for c in n.chars().chain(std::iter::repeat('\0')).take(width) {
            out.extend_from_slice(&(c as u32).to_le_bytes());
        }
    }
    out
}
fn fixture(joints: &[&str], bodies: &[&str], fps: i64, bad_value: bool) -> PathBuf {
    let path = std::env::temp_dir().join(format!(
        "blinkmorph-ref-{}-{}.npz",
        std::process::id(),
        rand::random::<u64>()
    ));
    let mut n = NpzWriter::new(File::create(&path).unwrap());
    let mut q = Array2::<f32>::zeros((2, 2));
    q[[0, 0]] = 1.;
    q[[0, 1]] = 2.;
    if bad_value {
        q[[1, 0]] = f32::NAN;
    }
    n.add_array("joint_pos", &q).unwrap();
    n.add_array("joint_vel", &Array2::<f32>::zeros((2, 2)))
        .unwrap();
    n.add_array("body_pos_w", &Array3::<f32>::zeros((2, bodies.len(), 3)))
        .unwrap();
    let mut quat = Array3::<f32>::zeros((2, bodies.len(), 4));
    for f in 0..2 {
        for b in 0..bodies.len() {
            quat[[f, b, 0]] = 1.;
        }
    }
    n.add_array("body_quat_w", &quat).unwrap();
    n.add_array("fps", &Array0::from_elem((), fps)).unwrap();
    n.finish().unwrap();
    let f = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(&path)
        .unwrap();
    let mut z = zip::ZipWriter::new_append(f).unwrap();
    for (key, names) in [("joint_names", joints), ("body_names", bodies)] {
        z.start_file(
            format!("{key}.npy"),
            zip::write::SimpleFileOptions::default(),
        )
        .unwrap();
        z.write_all(&npy_names(names)).unwrap();
    }
    z.finish().unwrap();
    path
}
fn profile() -> RobotProfile {
    let mut perm = vec![-1; 29];
    perm[0] = 0;
    perm[1] = 1;
    RobotProfile::from_json(&serde_json::json!({"robot":{"native_joint_names":["a","b"],"default_joint_pos":[0.,0.],"action_scale":[0.25,0.25],"translator":{"perm":perm,"sign":vec![1.;29],"offset":vec![0.;29]},"imu_body":"pelvis","anchor_body":"torso_link","fk":{"bodies":[{"name":"pelvis","parent":-1,"quat":[1.,0.,0.,0.],"joints":[]},{"name":"torso_link","parent":0,"quat":[1.,0.,0.,0.],"joints":[]}],"anchor":1}}})).unwrap()
}
#[test]
fn reference_reorders_by_joint_name_and_validates_schema() {
    let p = profile();
    let path = fixture(&["b", "a"], &["torso_link", "pelvis"], 50, false);
    let c = load_npz(&path, "test", &p, 2).unwrap();
    assert_eq!(&c.frames[0].q[..2], &[2., 1.]);
    assert_eq!(c.frames.len(), 2);
    assert!(load_npz(&path, "test", &p, 3).is_err());
    assert!(motion_goal(&c.frames, 1, [1., 0., 0., 0.]).is_ok());
    std::fs::remove_file(path).unwrap();
    for (j, b, fps, nan) in [
        (&["a", "a"][..], &["pelvis", "torso_link"][..], 50, false),
        (&["a", "b"], &["pelvis", "pelvis"], 50, false),
        (&["a", "b"], &["pelvis", "torso_link"], 120, false),
        (&["a", "b"], &["pelvis", "torso_link"], 50, true),
    ] {
        let path = fixture(j, b, fps, nan);
        assert!(load_npz(&path, "test", &p, 2).is_err());
        std::fs::remove_file(path).unwrap();
    }
}
#[test]
#[ignore = "requires BLINKMORPH_PACKAGE"]
fn supplied_eighteen_references_load_and_goals_are_finite() {
    let root = std::env::var("BLINKMORPH_PACKAGE").unwrap();
    for robot in ["q1", "bumi", "g1"] {
        let p = Package::load(std::path::Path::new(&root), robot).unwrap();
        let clips = reference::load(&p).unwrap();
        assert_eq!(clips.len(), 6);
        for c in clips {
            assert!(!c.frames.is_empty());
            for start in [0, c.frames.len() / 2, c.frames.len() - 1] {
                let goal =
                    motion_goal(&c.frames, start, c.frames[start].anchor_quaternion).unwrap();
                assert!(goal.iter().all(|x| x.is_finite()));
                assert_eq!(&goal[..29], &c.frames[start].q);
            }
        }
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn supplied_6000_recovery_sources_are_not_ordinary_selectable_motions() {
    let root = std::env::var_os("BLINKMORPH_6000_PACKAGE").unwrap();
    for robot in ["q1", "bumi", "g1"] {
        let p = Package::load(std::path::Path::new(&root), robot).unwrap();
        let clips = reference::load(&p).unwrap();
        assert_eq!(clips.len(), 6);
        assert!(clips.iter().all(|c| !c.name.starts_with("fallAndGetUp")));
        if robot != "q1" {
            assert!(reference::load_recovery(&p).unwrap().is_none());
        }
    }
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE and BLINKMORPH_PACKAGE"]
fn recovery_is_only_the_q1_half_squat_window_with_absolute_source_indices() {
    let root = std::env::var_os("BLINKMORPH_6000_PACKAGE").unwrap();
    let p = Package::load(std::path::Path::new(&root), "q1").unwrap();
    let recovery = reference::load_recovery(&p).unwrap().unwrap();
    assert_eq!(recovery.case_id, "q1/half_squat/window-6/frame-8303");
    assert_eq!(
        (
            recovery.start_frame,
            recovery.stand_frame,
            recovery.hold_end_frame
        ),
        (8303, 8344, 8394)
    );
    assert_eq!(recovery.clip.name, "fallAndGetUp1_subject5");
    assert_eq!(recovery.clip.frames.len(), 8411);
    assert_ne!(recovery.clip.frames[0].q, recovery.clip.frames[8303].q);
    let old_root = std::env::var_os("BLINKMORPH_PACKAGE").unwrap();
    let old = Package::load(std::path::Path::new(&old_root), "q1").unwrap();
    assert!(reference::load_recovery(&old).unwrap().is_none());
}

#[test]
#[ignore = "requires BLINKMORPH_6000_PACKAGE"]
fn recovery_rejects_changed_window_boundaries_and_changed_full_clip_bytes() {
    let root = std::env::var_os("BLINKMORPH_6000_PACKAGE").unwrap();
    let dest = std::env::temp_dir().join(format!(
        "blinkmorph-recovery-integrity-{}-{}",
        std::process::id(),
        rand::random::<u64>()
    ));
    let release =
        policy_runner::adapters::blinkmorph::release::import(std::path::Path::new(&root), &dest)
            .unwrap();
    let bundle = dest.join(release.release_id).join("bundle");
    let p = Package::load(&bundle, "q1").unwrap();
    let windows_path = bundle.join("references/recovery_windows.json");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&windows_path, std::fs::Permissions::from_mode(0o644)).unwrap();
    }
    let original = std::fs::read(&windows_path).unwrap();
    let mut windows: serde_json::Value = serde_json::from_slice(&original).unwrap();
    windows["windows"][2]["start_frame"] = 8304.into();
    std::fs::write(&windows_path, serde_json::to_vec(&windows).unwrap()).unwrap();
    assert!(reference::load_recovery(&p).is_err());
    std::fs::write(windows_path, original).unwrap();
    let path = bundle.join("references/q1/fallAndGetUp1_subject5.npz");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o644)).unwrap();
    }
    std::fs::OpenOptions::new()
        .append(true)
        .open(path)
        .unwrap()
        .write_all(b"changed")
        .unwrap();
    assert!(reference::load_recovery(&p).is_err());
    std::fs::remove_dir_all(dest).unwrap();
}

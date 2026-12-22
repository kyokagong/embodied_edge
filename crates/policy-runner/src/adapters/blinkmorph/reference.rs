//! Immutable 50Hz candidates. Loading a clip grants no execution qualification.
use super::package::{Package, MANIFEST_SHA, MANIFEST_SHA_6000, MANIFEST_SHA_7000, MANIFEST_SHA_20000};
use crate::blinkmorph_features::{MotionFrame, RobotProfile};
use ndarray::{Array0, Array2, Array3};
use ndarray_npy::NpzReader;
use std::{collections::HashSet, fs::File, io::Read, path::Path};
#[derive(Clone, Debug)]
pub struct WalkWindow {
    pub entry_start: usize,
    pub loop_start: usize,
    pub loop_end: usize,
    pub loopable: bool,
}

pub struct Clip {
    pub name: String,
    pub frames: Vec<MotionFrame>,
    pub walk_window: Option<WalkWindow>,
}
/// Source frame numbers are absolute indices into the complete verified clip.
pub struct RecoveryWindow {
    pub case_id: String,
    pub start_frame: usize,
    pub stand_frame: usize,
    pub hold_end_frame: usize,
    pub clip: Clip,
}

pub fn load_recovery(p: &Package) -> Result<Option<RecoveryWindow>, String> {
    Ok(load_standing_windows(p)?.map(|(half_squat, _)| half_squat))
}

/// Load only the startup windows supported by this model bundle.
pub fn load_standing_windows(
    p: &Package,
) -> Result<Option<(RecoveryWindow, Option<RecoveryWindow>)>, String> {
    if p.robot == "q1" && (p.is_compact() || (p.source_manifest_sha == MANIFEST_SHA_7000 && p.metadata["iteration"] == 7000)
        || (p.source_manifest_sha == MANIFEST_SHA_20000 && p.metadata["iteration"] == 20000)) {
        return load_natural_recovery(p).map(Some);
    }
    match p.source_manifest_sha.as_str() {
        MANIFEST_SHA => return Ok(None),
        MANIFEST_SHA_6000 if p.robot != "q1" => return Ok(None),
        MANIFEST_SHA_6000 if p.metadata["iteration"] == 6000 => {}
        // A new compatible checkpoint has no reviewed recovery window by default.
        _ => return Ok(None),
    }
    const FILE: &str = "references/q1/fallAndGetUp1_subject5.npz";
    const SHA: &str = "631677786ebc0374b1f1ca0da371fff5f46e9263537135238aff11f9cb29f031";
    const CASE: &str = "q1/half_squat/window-6/frame-8303";
    let windows: serde_json::Value = serde_json::from_slice(
        &std::fs::read(p.verified_file("references/recovery_windows.json")?)
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut candidates = windows["windows"]
        .as_array()
        .ok_or("Missing recovery windows")?
        .iter()
        .filter(|w| w["robot"] == "q1" && w["category"] == "half_squat");
    let w = candidates.next().ok_or("Missing Q1 half-squat window")?;
    if candidates.next().is_some()
        || w["case_id"] != CASE
        || w["file"] != FILE
        || w["clip_sha256"] != SHA
        || w["start_frame"] != 8303
        || w["stand_frame"] != 8344
        || w["hold_end_frame"] != 8394
    {
        return Err("Unapproved Q1 recovery window".into());
    }
    let frame = |key: &str| -> Result<usize, String> {
        usize::try_from(w[key].as_u64().ok_or("Invalid recovery frame")?).map_err(|e| e.to_string())
    };
    let start_frame = frame("start_frame")?;
    let stand_frame = frame("stand_frame")?;
    let hold_end_frame = frame("hold_end_frame")?;
    let catalog: serde_json::Value = serde_json::from_slice(
        &std::fs::read(p.verified_file("references/catalog.json")?).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut sources = catalog["clips"]
        .as_array()
        .ok_or("Missing clip catalog")?
        .iter()
        .filter(|c| c["robot"] == "q1" && c["file"] == FILE);
    let c = sources.next().ok_or("Missing Q1 half-squat source clip")?;
    if sources.next().is_some()
        || c["name"] != "fallAndGetUp1_subject5"
        || c["sha256"] != SHA
        || c["fps"] != 50
        || c["status"] != "training_window_simulation_only"
    {
        return Err("Unapproved Q1 recovery source clip".into());
    }
    let path = p.verified_file(FILE)?;
    if crate::integrity::hash(&path)? != SHA {
        return Err("Recovery clip hash mismatch".into());
    }
    let frames = usize::try_from(c["frames"].as_u64().ok_or("Missing catalog frames")?)
        .map_err(|e| e.to_string())?;
    let profile = RobotProfile::from_json(&p.metadata)?;
    let clip = load_npz(&path, "fallAndGetUp1_subject5", &profile, frames)?;
    if start_frame >= stand_frame
        || stand_frame > hold_end_frame
        || hold_end_frame >= clip.frames.len()
    {
        return Err("Recovery window exceeds complete source clip".into());
    }
    Ok(Some((
        RecoveryWindow {
            case_id: CASE.into(),
            start_frame,
            stand_frame,
            hold_end_frame,
            clip,
        },
        None,
    )))
}

/// Both startup windows end at the bundle's natural standing pose.
fn load_natural_recovery(p: &Package) -> Result<(RecoveryWindow, Option<RecoveryWindow>), String> {
    let windows: serde_json::Value = serde_json::from_slice(&std::fs::read(
        p.verified_file("references/recovery_windows.json")?).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let target_matches = if p.is_compact() || p.source_manifest_sha == MANIFEST_SHA_20000 {
        windows["target_frame"] == 11446
    } else {
        windows["target"]["source"] == "lafan1/walk2_subject4"
            && windows["target"]["zero_based_frame"] == 11446
    };
    if windows["fps"] != 50 || !target_matches {
        return Err("natural_standing_target_contract_mismatch".into());
    }
    let entries = windows["windows"].as_array().ok_or("recovery_windows_missing")?;
    let catalog:serde_json::Value=serde_json::from_slice(&std::fs::read(
        p.verified_file("references/catalog.json")?).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let profile=RobotProfile::from_json(&p.metadata)?;
    let load=|name:&str|->Result<Clip,String>{
        let mut rows=catalog["clips"].as_array().ok_or("reference_catalog_missing")?.iter()
            .filter(|c|c["robot"]=="q1" && c["file"]==name);
        let row=rows.next().ok_or("reference_not_in_catalog")?;
        if rows.next().is_some() || row["fps"]!=50 {return Err("reference_catalog_identity_invalid".into());}
        let path=p.verified_file(name)?;
        if crate::integrity::hash(&path)?!=row["sha256"].as_str().ok_or("reference_digest_missing")? {
            return Err("reference_digest_mismatch".into());
        }
        load_npz(&path,row["name"].as_str().ok_or("reference_name_missing")?,&profile,
            usize::try_from(row["frames"].as_u64().ok_or("reference_frames_missing")?).map_err(|e|e.to_string())?)
    };
    let stand=load(if p.is_compact() { "references/q1/neutral.npz" } else if p.source_manifest_sha == MANIFEST_SHA_20000 {
        "references/q1/approved-stand-source.npz"
    } else { "references/q1/walk2_subject4.npz" })?;
    let target=stand.frames.get(if p.is_compact(){0}else{11446}).ok_or("standing_source_frame_missing")?;
    let load_window = |category: &str| -> Result<RecoveryWindow, String> {
        let mut found = entries.iter().filter(|w| w["robot"] == "q1" && w["category"] == category);
        let window = found.next().ok_or_else(|| format!("q1_{category}_window_missing"))?;
        if found.next().is_some() {
            return Err(format!("duplicate_q1_{category}_window"));
        }
        let file = window["file"].as_str().ok_or("recovery_file_missing")?;
        let clip = load(file)?;
        if crate::integrity::hash(&p.verified_file(file)?)?
            != window["sha256"].as_str().ok_or("window_digest_missing")?
        {
            return Err("window_digest_mismatch".into());
        }
        let frame = |key: &str| {
            usize::try_from(window[key].as_u64().ok_or("recovery_frame_missing")?)
                .map_err(|e| e.to_string())
        };
        let start_frame = frame("start_frame")?;
        let hold = frame("hold_frame")?;
        let end = clip.frames.get(hold).ok_or("recovery_hold_outside_clip")?;
        if start_frame >= hold || end.q.iter().zip(target.q).any(|(a, b)| (a - b).abs() > 1e-6)
            || end.qd.iter().any(|v| v.abs() > 1e-6)
        {
            return Err("recovery_does_not_end_at_natural_standing".into());
        }
        Ok(RecoveryWindow {
            case_id: format!("q1/{category}/{}/frame-{start_frame}", p.metadata["iteration"]),
            start_frame,
            stand_frame: hold,
            hold_end_frame: hold,
            clip,
        })
    };
    let half_squat = load_window("half_squat")?;
    let seated = (p.is_compact() || p.source_manifest_sha == MANIFEST_SHA_20000)
        .then(|| load_window("seated"))
        .transpose()?;
    Ok((half_squat, seated))
}
pub(super) fn names(path: &Path, key: &str) -> Result<Vec<String>, String> {
    let mut zip = zip::ZipArchive::new(File::open(path).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let mut data = vec![];
    zip.by_name(&format!("{key}.npy"))
        .map_err(|e| e.to_string())?
        .take(65537)
        .read_to_end(&mut data)
        .map_err(|e| e.to_string())?;
    if data.len() > 65536 || data.len() < 10 || &data[..6] != b"\x93NUMPY" || data[7] != 0 {
        return Err("Invalid bounded NPY names".into());
    }
    let (start, len) = match data[6] {
        1 => (10usize, u16::from_le_bytes([data[8], data[9]]) as usize),
        2 if data.len() >= 12 => (
            12usize,
            u32::from_le_bytes(data[8..12].try_into().unwrap()) as usize,
        ),
        _ => return Err("Unsupported NPY names version".into()),
    };
    let end = start.checked_add(len).ok_or("NPY header overflow")?;
    let header = std::str::from_utf8(data.get(start..end).ok_or("Truncated NPY header")?)
        .map_err(|e| e.to_string())?;
    if !header.contains("'fortran_order': False") {
        return Err("Unsupported NPY string layout".into());
    }
    let descr = header
        .split("'descr': '")
        .nth(1)
        .and_then(|s| s.split('\'').next())
        .ok_or("Missing NPY dtype")?;
    let width: usize = descr
        .strip_prefix("<U")
        .ok_or("Names must be UTF32-LE")?
        .parse()
        .map_err(|_| "Invalid string width")?;
    if width == 0 || width > 256 {
        return Err("Invalid NPY name width".into());
    }
    let shape = header
        .split("'shape': (")
        .nth(1)
        .and_then(|s| s.split(')').next())
        .ok_or("Missing names shape")?;
    let (count, tail) = shape
        .split_once(',')
        .ok_or("Names must be one-dimensional")?;
    let count: usize = count.trim().parse().map_err(|_| "Invalid names count")?;
    if !tail.trim().is_empty() || count == 0 || count > 64 {
        return Err("Names must be a bounded one-dimensional array".into());
    }
    let bytes = &data[end..];
    if bytes.len() != count * width * 4 {
        return Err("Names shape/payload mismatch".into());
    }
    let mut unique = HashSet::new();
    bytes
        .chunks_exact(width * 4)
        .map(|s| {
            let mut text = String::new();
            let mut ended = false;
            for c in s.chunks_exact(4) {
                let cp = u32::from_le_bytes(c.try_into().unwrap());
                if cp == 0 {
                    ended = true;
                } else {
                    if ended {
                        return Err("Nonzero string padding".into());
                    }
                    text.push(char::from_u32(cp).ok_or("Invalid Unicode name")?);
                }
            }
            if text.is_empty() || !unique.insert(text.clone()) {
                return Err("Empty/duplicate reference name".into());
            }
            Ok(text)
        })
        .collect()
}
/// Array/schema loading only; the bundle loader separately verifies catalog hashes.
pub fn load_npz(
    path: &Path,
    name: &str,
    profile: &RobotProfile,
    expected_frames: usize,
) -> Result<Clip, String> {
    if name.is_empty() || name.len() > 256 || expected_frames == 0 || expected_frames > 100_000 {
        return Err("Invalid reference name/frame count".into());
    }
    let archive = zip::ZipArchive::new(File::open(path).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let size: u128 = archive
        .decompressed_size()
        .ok_or("Reference archive size overflow")?;
    if size > 128 * 1024 * 1024 {
        return Err("Reference archive exceeds size limit".into());
    }
    let joint_names = names(path, "joint_names")?;
    let body_names = names(path, "body_names")?;
    if joint_names.len() != profile.native_joint_names.len() {
        return Err("Reference native joint count mismatch".into());
    }
    let order: Vec<usize> = profile
        .native_joint_names
        .iter()
        .map(|n| {
            joint_names
                .iter()
                .position(|x| x == n)
                .ok_or_else(|| format!("Reference joint missing: {n}"))
        })
        .collect::<Result<_, _>>()?;
    let root = body_names
        .iter()
        .position(|s| s == &profile.imu_body)
        .ok_or("Reference root missing")?;
    let anchor = body_names
        .iter()
        .position(|s| s == &profile.anchor_body)
        .ok_or("Reference anchor missing")?;
    let mut npz =
        NpzReader::new(File::open(path).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    let q: Array2<f32> = npz.by_name("joint_pos").map_err(|e| e.to_string())?;
    let qd: Array2<f32> = npz.by_name("joint_vel").map_err(|e| e.to_string())?;
    let pos: Array3<f32> = npz.by_name("body_pos_w").map_err(|e| e.to_string())?;
    let quat: Array3<f32> = npz.by_name("body_quat_w").map_err(|e| e.to_string())?;
    let fps: Array0<i64> = npz.by_name("fps").map_err(|e| e.to_string())?;
    let n = q.nrows();
    if fps[()] != 50
        || n != expected_frames
        || q.ncols() != joint_names.len()
        || qd.shape() != q.shape()
        || pos.shape() != [n, body_names.len(), 3]
        || quat.shape() != [n, body_names.len(), 4]
        || q.iter()
            .chain(qd.iter())
            .chain(pos.iter())
            .chain(quat.iter())
            .any(|v| !v.is_finite())
    {
        return Err("Reference shape/timebase/value mismatch".into());
    }
    for f in 0..n {
        for b in 0..body_names.len() {
            let norm = (0..4).map(|i| quat[[f, b, i]].powi(2)).sum::<f32>().sqrt();
            if (norm - 1.).abs() > 1e-3 {
                return Err("Invalid reference quaternion".into());
            }
        }
    }
    let mut frames = Vec::with_capacity(n);
    for f in 0..n {
        let native_q: Vec<_> = order.iter().map(|j| q[[f, *j]]).collect();
        let native_qd: Vec<_> = order.iter().map(|j| qd[[f, *j]]).collect();
        frames.push(MotionFrame {
            q: profile.canonical(&native_q, false)?,
            qd: profile.canonical(&native_qd, true)?,
            pelvis_position: std::array::from_fn(|i| pos[[f, root, i]]),
            pelvis_quaternion: std::array::from_fn(|i| quat[[f, root, i]]),
            anchor_position: std::array::from_fn(|i| pos[[f, anchor, i]]),
            anchor_quaternion: std::array::from_fn(|i| quat[[f, anchor, i]]),
        });
    }
    Ok(Clip {
        name: name.into(),
        frames,
        walk_window: None,
    })
}
fn validate_candidate_count(count: usize) -> Result<(), String> {
    if count > 128 {
        return Err("Motion catalog exceeds 128 same-robot candidates".into());
    }
    Ok(())
}
pub fn load(p: &Package) -> Result<Vec<Clip>, String> {
    let catalog: serde_json::Value = serde_json::from_slice(
        &std::fs::read(p.verified_file("references/catalog.json")?).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let profile = RobotProfile::from_json(&p.metadata)?;
    let walk_windows: Option<serde_json::Value> = p
        .verified_file("references/walk_windows.json")
        .ok()
        .and_then(|path| std::fs::read(path).ok())
        .and_then(|bytes| serde_json::from_slice(&bytes).ok());
    let mut clips = vec![];
    let mut clip_names = HashSet::new();
    for c in catalog["clips"]
        .as_array()
        .ok_or("Missing clip catalog")?
        .iter()
        .filter(|c| c["robot"] == p.robot && (c["status"] == "candidate_not_hardware_qualified"
            || ((p.is_compact() || p.source_manifest_sha == MANIFEST_SHA_20000)
                && c["status"] == "simulation_reference_not_hardware_qualified"
                && c["name"].as_str().is_some_and(|n| n.starts_with("dance") || n.starts_with("walk") || n.starts_with("turn") || n.starts_with("motiondecode_")))))
    {
        let path = p.verified_file(c["file"].as_str().ok_or("Missing reference path")?)?;
        if crate::integrity::hash(&path)? != c["sha256"].as_str().ok_or("Missing clip digest")? {
            return Err("Clip hash mismatch".into());
        }
        let name = c["name"].as_str().ok_or("Missing clip name")?;
        if !clip_names.insert(name) || c["fps"] != 50 {
            return Err("Duplicate clip name or invalid catalog fps".into());
        }
        let frames = usize::try_from(c["frames"].as_u64().ok_or("Missing catalog frames")?)
            .map_err(|e| e.to_string())?;
        validate_candidate_count(clips.len() + 1)?;
        let mut clip = load_npz(&path, name, &profile, frames)?;
        if let Some(wc) = walk_windows
            .as_ref()
            .and_then(|w| w["clips"].get(name))
        {
            let entry_start = wc["entry_hold_end_frame"]
                .as_u64()
                .map(|v| v as usize)
                .unwrap_or(0)
                .min(clip.frames.len().saturating_sub(1));
            let loopable = wc["loopable"].as_bool().unwrap_or(false);
            let (loop_start, loop_end, valid_loop) = if loopable {
                let ls = wc["loop_start_frame"].as_u64().map(|v| v as usize);
                let le = wc["loop_end_frame"].as_u64().map(|v| v as usize);
                match (ls, le) {
                    (Some(s), Some(e)) if entry_start <= s && s < e && e < clip.frames.len() => {
                        (s, e, true)
                    }
                    _ => (entry_start, clip.frames.len(), false),
                }
            } else {
                (entry_start, clip.frames.len(), false)
            };
            clip.walk_window = Some(WalkWindow {
                entry_start,
                loop_start,
                loop_end,
                loopable: valid_loop,
            });
        }
        clips.push(clip);
    }
    Ok(clips)
}

#[cfg(test)]
mod catalog_bounds_tests {
    use super::validate_candidate_count;
    #[test]
    fn motion_candidate_count_accepts_empty_and_variable_bounded_catalogs() {
        for count in [0, 1, 6, 128] {
            assert!(validate_candidate_count(count).is_ok());
        }
        for count in [129, usize::MAX] {
            assert!(validate_candidate_count(count).is_err());
        }
    }

    #[test]
    fn q1_mimic_20000_20261212_release_loads_with_pendulum_shake_2() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../resources/policies/q1/mimic/q1-mimic-20000-c86467178c4313cb");
        if !dir.exists() {
            return;
        }
        let trust = super::super::package::PackageTrust {
            source_manifest_sha256: "b7d4e9085087b5e4f129f5f0cab19adf4fefab4cc2c5450a638e676075f0f3f7".into(),
            model_sha256: "26ef5c96cac528c31450b2d6718b7fde67c2b32f9673f33dd31cf4971e300370".into(),
            metadata_sha256: "384e4436ba8b4505df5498d523c666ca0a50b8a0213ab1eb5190d8d80dea73af".into(),
        };
        let m = super::super::release::open_pinned(&dir, &trust).unwrap();
        assert_eq!(m.release_id, "q1-mimic-20000-c86467178c4313cb");
        let p = super::super::package::Package::load_pinned(&dir.join("bundle"), "q1", &trust).unwrap();
        p.compact_source().unwrap();
        let clips = super::load(&p).unwrap();
        assert!(clips.iter().any(|c| c.name == "motiondecode_dance_Pendulum_Shake_2_81574456"));
    }
}

/// The paired human frame at the same natural standing target used by Q1 recovery.
/// Reuse the bundle's digest-verified derivation, never a hard-coded skeleton.
pub fn load_teleop_neutral(p: &Package) -> Result<Option<super::features::HumanPose>, String> {
    if p.robot != "q1" || (!p.is_compact() && p.source_manifest_sha != MANIFEST_SHA_20000) { return Ok(None); }
    let windows: serde_json::Value = serde_json::from_slice(&std::fs::read(
        p.verified_file("references/recovery_windows.json")?).map_err(|e|e.to_string())?)
        .map_err(|e|e.to_string())?;
    let mut rows = windows["windows"].as_array().ok_or("recovery_windows_missing")?
        .iter().filter(|row| row["robot"] == "q1" && row["category"] == "half_squat");
    let row = rows.next().ok_or("teleop_neutral_reference_missing")?;
    if rows.next().is_some() { return Err("duplicate_teleop_neutral_reference".into()); }
    let Some(human_file) = row["human_file"].as_str() else {
        return Ok(None);
    };
    let path = p.verified_file(human_file)?;
    if crate::integrity::hash(&path)? != row["human_sha256"].as_str().ok_or("human_reference_digest_missing")? {
        return Err("human_reference_digest_mismatch".into());
    }
    let frame = usize::try_from(row["hold_frame"].as_u64().ok_or("human_reference_frame_missing")?)
        .map_err(|e|e.to_string())?;
    let mut z = NpzReader::new(File::open(path).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let fps: Array0<i64> = z.by_name("fps").map_err(|e|e.to_string())?;
    let positions: Array3<f32> = z.by_name("human_pos_w").map_err(|e|e.to_string())?;
    let rotations: Array3<f32> = z.by_name("human_quat_w").map_err(|e|e.to_string())?;
    if fps[()] != 50 || positions.shape().len() != 3 || positions.shape()[1..] != [24,3]
        || rotations.shape() != [positions.shape()[0],24,4] || frame >= positions.shape()[0] {
        return Err("human_reference_shape_invalid".into());
    }
    Ok(Some(super::features::HumanPose {
        positions: std::array::from_fn(|s| std::array::from_fn(|a| positions[[frame,s,a]])),
        rotations: std::array::from_fn(|s| std::array::from_fn(|a| rotations[[frame,s,a]])),
    }))
}

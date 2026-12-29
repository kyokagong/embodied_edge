//! LightNav-0.5 RVQ Action Tokenizer decoder & dual-channel pointing parser.
//!
//! Pure Rust implementation (zero Python/NumPy dependency) matching
//! `vllm_lightnav/actions.py` bit-for-bit:
//! - Loads `manifest.json`, `codebook_l{0,1,2}.npy`, `jacobian_weights.npy`
//! - Parses `<act_l{level}_{code}>` action tokens & optional `<pos_x><pos_y>` / `<apos_K>` / `<opos_K>` pointing prefix
//! - Decodes RVQ codes -> `(H, 3)` SE(2) waypoints `[x_m (forward), y_m (+left), yaw_rad (+ccw)]`
//! - Detects stop codes and near-zero trajectories (`STOP_ATOL = 5e-3`)
//! - Validates physical bounds via `VlnWaypointSE2::validate()`.

use edge_core::vln::{VlnEmbodimentSpec, VlnWaypointSE2};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::path::Path;

pub const STOP_ATOL: f64 = 5e-3;
pub const POS_AXIS_BINS: u32 = 1000;
pub const OPOS_VOCAB_SIZE: u32 = 1297;
pub const APOS_STOP_ID: u32 = 1299;
pub const APOS_WAIT_ID: u32 = 1300;

#[derive(Clone, Debug, Deserialize)]
struct StopSpec {
    #[serde(default)]
    l0: Option<usize>,
    #[serde(default)]
    codes: Option<Vec<usize>>,
}

#[derive(Clone, Debug, Deserialize)]
struct PriorSpec {
    dt_s: f64,
}

#[derive(Clone, Debug, Deserialize)]
struct RvqManifest {
    method: String,
    horizon: usize,
    representation: String,
    levels: Vec<usize>,
    feature_dim: usize,
    codebook_files: Vec<String>,
    jacobian_weights_file: String,
    #[serde(default)]
    stop: Option<StopSpec>,
    #[serde(default)]
    prior: Option<PriorSpec>,
}

/// Loaded RVQ Action Tokenizer bundle from `action_tokenizer/vlnce/`.
#[derive(Clone, Debug)]
pub struct RvqActionBundle {
    pub horizon: usize,
    pub representation: String,
    pub levels: Vec<usize>,
    pub feature_dim: usize,
    pub codebooks: Vec<Vec<f32>>, // each [levels[l] * feature_dim]
    pub jacobian_weights: Vec<f32>,
    stop_l0: Option<usize>,
    stop_codes: Option<Vec<usize>>,
    prior_dt_s: f64,
}

/// Decoded LightNav-0.5 prediction for one step.
#[derive(Clone, Debug)]
pub struct DecodedPrediction {
    pub waypoints: Vec<VlnWaypointSE2>,
    pub should_stop: bool,
    pub stop_confidence: f64,
    pub codes: Vec<usize>,
    pub apos_xy: Option<[u32; 2]>,
    pub opos_xy: Option<[u32; 2]>,
    pub raw_text: String,
}

impl RvqActionBundle {
    pub fn load(bundle_dir: &Path) -> Result<Self, String> {
        let man_path = bundle_dir.join("manifest.json");
        let raw = std::fs::read_to_string(&man_path)
            .map_err(|e| format!("read {}: {e}", man_path.display()))?;
        let man: RvqManifest =
            serde_json::from_str(&raw).map_err(|e| format!("parse rvq manifest: {e}"))?;
        if man.method != "rvq" {
            return Err(format!("unsupported action tokenizer method '{}'", man.method));
        }
        if !matches!(
            man.representation.as_str(),
            "se2_diff" | "ego_abs" | "prior_se2_diff"
        ) {
            return Err(format!("unknown rvq representation '{}'", man.representation));
        }
        if man.levels.len() != man.codebook_files.len() {
            return Err("rvq levels/codebook_files length mismatch".into());
        }
        let mut codebooks = Vec::with_capacity(man.levels.len());
        for (lvl, fname) in man.codebook_files.iter().enumerate() {
            let (shape, data) = read_npy_f32(&bundle_dir.join(fname))?;
            if shape != vec![man.levels[lvl], man.feature_dim] {
                return Err(format!(
                    "codebook l{lvl} shape {shape:?} != [{}, {}]",
                    man.levels[lvl], man.feature_dim
                ));
            }
            codebooks.push(data);
        }
        let (w_shape, weights) = read_npy_f32(&bundle_dir.join(&man.jacobian_weights_file))?;
        if w_shape != vec![man.feature_dim] {
            return Err(format!(
                "jacobian_weights shape {w_shape:?} != [{}]",
                man.feature_dim
            ));
        }
        let prior_dt_s = man.prior.as_ref().map(|p| p.dt_s).unwrap_or(0.1);
        Ok(Self {
            horizon: man.horizon,
            representation: man.representation,
            levels: man.levels,
            feature_dim: man.feature_dim,
            codebooks,
            jacobian_weights: weights,
            stop_l0: man.stop.as_ref().and_then(|s| s.l0),
            stop_codes: man.stop.as_ref().and_then(|s| s.codes.clone()),
            prior_dt_s,
        })
    }

    pub fn is_stop_codes(&self, codes: &[usize]) -> bool {
        if self.representation == "prior_se2_diff" {
            if let Some(sc) = &self.stop_codes {
                return codes == sc.as_slice();
            }
        }
        if let Some(l0) = self.stop_l0 {
            return codes.first().copied() == Some(l0);
        }
        false
    }

    pub fn decode_codes(
        &self,
        codes: &[usize],
        prior: Option<(f64, f64)>,
    ) -> Result<Vec<VlnWaypointSE2>, String> {
        if codes.len() != self.levels.len() {
            return Err(format!(
                "expected {} action levels, got {}",
                self.levels.len(),
                codes.len()
            ));
        }
        let mut recon = vec![0.0f32; self.feature_dim];
        for (lvl, &code) in codes.iter().enumerate() {
            if code >= self.levels[lvl] {
                return Err(format!(
                    "action code l{lvl}={code} out of range [0, {})",
                    self.levels[lvl]
                ));
            }
            let row = &self.codebooks[lvl][code * self.feature_dim..(code + 1) * self.feature_dim];
            for (acc, &val) in recon.iter_mut().zip(row.iter()) {
                *acc += val;
            }
        }
        let mut deltas = Vec::with_capacity(self.horizon);
        for j in 0..self.horizon {
            let mut dx = (recon[j * 3] / self.jacobian_weights[j * 3]) as f64;
            let mut dy = (recon[j * 3 + 1] / self.jacobian_weights[j * 3 + 1]) as f64;
            let mut dth = (recon[j * 3 + 2] / self.jacobian_weights[j * 3 + 2]) as f64;
            if self.representation == "prior_se2_diff" {
                let (v_max, w_max) = prior.ok_or_else(|| {
                    "prior_se2_diff requires prior=(max_lin_vel_mps, max_ang_vel_radps)".to_string()
                })?;
                dx *= v_max * self.prior_dt_s;
                dy *= v_max * self.prior_dt_s;
                dth *= w_max * self.prior_dt_s;
            }
            deltas.push((dx, dy, dth));
        }

        let waypoints = if self.representation == "ego_abs" {
            deltas
                .into_iter()
                .map(|(x_m, y_m, yaw_rad)| VlnWaypointSE2 { x_m, y_m, yaw_rad })
                .collect()
        } else {
            compose_to_abs(&deltas)
        };
        for wp in &waypoints {
            wp.validate()?;
        }
        Ok(waypoints)
    }

    pub fn decode_text(
        &self,
        text: &str,
        embodiment: &VlnEmbodimentSpec,
        posxy_axis_bins: u32,
    ) -> Result<DecodedPrediction, String> {
        let codes = parse_action_codes(text)?;
        let prior = Some((embodiment.max_lin_vel_mps, embodiment.max_ang_vel_radps));
        let mut is_stop = self.is_stop_codes(&codes);
        let mut waypoints = vec![VlnWaypointSE2::default(); self.horizon];
        if !is_stop {
            let decoded = self.decode_codes(&codes, prior)?;
            let all_near_zero = decoded.iter().all(|w| {
                w.x_m.abs() <= STOP_ATOL
                    && w.y_m.abs() <= STOP_ATOL
                    && w.yaw_rad.abs() <= STOP_ATOL
            });
            if all_near_zero {
                is_stop = true;
            } else {
                waypoints = decoded;
            }
        }
        let (apos_raw, opos_raw) = parse_posxy(text);
        let apos_xy = apos_raw.map(|xy| on_full_axis(xy, posxy_axis_bins));
        let opos_xy = opos_raw.map(|xy| on_full_axis(xy, posxy_axis_bins));
        let stop_confidence = if is_stop { 1.0 } else { 0.0 };
        Ok(DecodedPrediction {
            waypoints,
            should_stop: is_stop,
            stop_confidence,
            codes,
            apos_xy,
            opos_xy,
            raw_text: text.to_string(),
        })
    }
}

pub fn wrap_to_pi(theta: f64) -> f64 {
    let two_pi = 2.0 * std::f64::consts::PI;
    (theta + std::f64::consts::PI).rem_euclid(two_pi) - std::f64::consts::PI
}

/// Integrate per-step SE(2) differentials into absolute poses in the current robot frame.
pub fn compose_to_abs(deltas: &[(f64, f64, f64)]) -> Vec<VlnWaypointSE2> {
    let mut out = Vec::with_capacity(deltas.len());
    let (mut x, mut y, mut th) = (0.0f64, 0.0f64, 0.0f64);
    for &(dx, dy, dth) in deltas {
        let (c, s) = (th.cos(), th.sin());
        x += c * dx - s * dy;
        y += s * dx + c * dy;
        th = wrap_to_pi(th + dth);
        out.push(VlnWaypointSE2 {
            x_m: x as f32 as f64,
            y_m: y as f32 as f64,
            yaw_rad: th as f32 as f64,
        });
    }
    out
}

/// Parse `<act_l{level}_{code}>` tokens from generated LightNav-0.5 text.
pub fn parse_action_codes(text: &str) -> Result<Vec<usize>, String> {
    let mut by_level: BTreeMap<usize, usize> = BTreeMap::new();
    let mut rest = text;
    while let Some(pos) = rest.find("<act_l") {
        rest = &rest[pos + 6..];
        let Some(end) = rest.find('>') else {
            break;
        };
        let inside = &rest[..end];
        if let Some((lvl_s, code_s)) = inside.split_once('_') {
            if let (Ok(lvl), Ok(code)) = (lvl_s.parse::<usize>(), code_s.parse::<usize>()) {
                by_level.insert(lvl, code);
            }
        }
        rest = &rest[end + 1..];
    }
    if by_level.is_empty() {
        return Err(format!("no <act_l*> tokens in '{text}'"));
    }
    let max_lvl = *by_level.keys().next_back().unwrap();
    let mut out = Vec::with_capacity(max_lvl + 1);
    for lvl in 0..=max_lvl {
        let Some(&code) = by_level.get(&lvl) else {
            return Err(format!("missing action level {lvl} in '{text}'"));
        };
        out.push(code);
    }
    Ok(out)
}

/// Parse optional `(apos, opos)` `<pos_x><pos_y>` pairs from the pointing prefix.
pub fn parse_posxy(text: &str) -> (Option<[u32; 2]>, Option<[u32; 2]>) {
    // Extract tokens `<...>` in order up to the first `<act_l` token.
    let prefix = match text.find("<act_l") {
        Some(idx) => &text[..idx],
        None => text,
    };
    let mut tokens: Vec<&str> = Vec::new();
    let mut cur = prefix;
    while let Some(s) = cur.find('<') {
        cur = &cur[s..];
        let Some(e) = cur.find('>') else { break };
        tokens.push(&cur[..=e]);
        cur = &cur[e + 1..];
    }

    let parse_pos = |tok: &str| -> Option<u32> {
        let inner = tok.strip_prefix("<pos_")?.strip_suffix('>')?;
        let val = inner.parse::<u32>().ok()?;
        (val < POS_AXIS_BINS).then_some(val)
    };

    if tokens.iter().any(|&t| t == "<apos>" || t == "<opos>") {
        let mut apos = None;
        let mut opos = None;
        let mut i = 0;
        while i < tokens.len() {
            if tokens[i] == "<apos>" && apos.is_none() && i + 2 < tokens.len() {
                if let (Some(x), Some(y)) = (parse_pos(tokens[i + 1]), parse_pos(tokens[i + 2])) {
                    apos = Some([x, y]);
                    i += 3;
                    continue;
                }
            } else if tokens[i] == "<opos>" && opos.is_none() && i + 2 < tokens.len() {
                if let (Some(x), Some(y)) = (parse_pos(tokens[i + 1]), parse_pos(tokens[i + 2])) {
                    opos = Some([x, y]);
                    i += 3;
                    continue;
                }
            }
            i += 1;
        }
        return (apos, opos);
    }

    // Unmarked two-slot prefix: slot 0 = apos (pair or sentinel), slot 1 = opos (pair or <novis>)
    let mut idx = 0;
    let apos = if idx + 1 < tokens.len() {
        if let (Some(x), Some(y)) = (parse_pos(tokens[idx]), parse_pos(tokens[idx + 1])) {
            idx += 2;
            Some([x, y])
        } else if matches!(
            tokens[idx],
            "<rotl>" | "<rotr>" | "<stop>" | "<pstop>" | "<pwait>" | "<apos_1300>"
        ) {
            idx += 1;
            None
        } else {
            return (None, None);
        }
    } else if idx < tokens.len()
        && matches!(
            tokens[idx],
            "<rotl>" | "<rotr>" | "<stop>" | "<pstop>" | "<pwait>" | "<apos_1300>"
        )
    {
        idx += 1;
        None
    } else {
        return (None, None);
    };

    let opos = if idx + 1 < tokens.len() {
        if let (Some(x), Some(y)) = (parse_pos(tokens[idx]), parse_pos(tokens[idx + 1])) {
            Some([x, y])
        } else {
            None
        }
    } else {
        None
    };
    (apos, opos)
}

pub fn on_full_axis(xy: [u32; 2], axis_bins: u32) -> [u32; 2] {
    let bins = axis_bins.max(1);
    let step = POS_AXIS_BINS / bins;
    [xy[0] * step + step / 2, xy[1] * step + step / 2]
}

/// Minimal pure-Rust NumPy `.npy` reader (v1.0 / v2.0, little-endian `<f4` and `<f8`, C-order).
pub fn read_npy_f32(path: &Path) -> Result<(Vec<usize>, Vec<f32>), String> {
    let bytes = std::fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    if bytes.len() < 10 || &bytes[0..6] != b"\x93NUMPY" {
        return Err(format!("{}: invalid npy magic", path.display()));
    }
    let major = bytes[6];
    let (header_len, data_off) = match major {
        1 => {
            let l = u16::from_le_bytes([bytes[8], bytes[9]]) as usize;
            (l, 10 + l)
        }
        2 | 3 => {
            if bytes.len() < 12 {
                return Err(format!("{}: truncated npy v2 header", path.display()));
            }
            let l = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]) as usize;
            (l, 12 + l)
        }
        v => return Err(format!("{}: unsupported npy version {v}", path.display())),
    };
    if data_off > bytes.len() {
        return Err(format!("{}: truncated npy payload", path.display()));
    }
    let header_start = data_off - header_len;
    let header = std::str::from_utf8(&bytes[header_start..data_off])
        .map_err(|e| format!("{}: non-utf8 npy header: {e}", path.display()))?;

    let is_f64 = header.contains("'<f8'") || header.contains("\"<f8\"");
    let is_f32 = header.contains("'<f4'") || header.contains("\"<f4\"");
    if !is_f32 && !is_f64 {
        return Err(format!(
            "{}: unsupported npy dtype in header: {header}",
            path.display()
        ));
    }
    if header.contains("'fortran_order': True") {
        return Err(format!("{}: Fortran-order npy unsupported", path.display()));
    }
    let shape_pos = header
        .find("'shape'")
        .ok_or_else(|| format!("{}: missing shape in npy header", path.display()))?;
    let after = &header[shape_pos..];
    let lparen = after.find('(').ok_or("npy shape missing '('")?;
    let rparen = after.find(')').ok_or("npy shape missing ')'")?;
    let shape_inner = &after[lparen + 1..rparen];
    let mut shape = Vec::new();
    for part in shape_inner.split(',') {
        let p = part.trim();
        if !p.is_empty() {
            shape.push(
                p.parse::<usize>()
                    .map_err(|e| format!("npy shape dim '{p}': {e}"))?,
            );
        }
    }
    let count: usize = shape.iter().product();
    let payload = &bytes[data_off..];
    if is_f32 {
        if payload.len() < count * 4 {
            return Err(format!("{}: npy f32 payload too short", path.display()));
        }
        let data: Vec<f32> = payload[..count * 4]
            .chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        Ok((shape, data))
    } else {
        if payload.len() < count * 8 {
            return Err(format!("{}: npy f64 payload too short", path.display()));
        }
        let data: Vec<f32> = payload[..count * 8]
            .chunks_exact(8)
            .map(|c| f64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]) as f32)
            .collect();
        Ok((shape, data))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_action_codes_and_pointing_prefix() {
        let text = "<pos_43><pos_99><pos_44><pos_99><act_l0_233><act_l1_137><act_l2_207>";
        assert_eq!(parse_action_codes(text).unwrap(), vec![233, 137, 207]);
        let (apos, opos) = parse_posxy(text);
        assert_eq!(apos, Some([43, 99]));
        assert_eq!(opos, Some([44, 99]));
        assert_eq!(on_full_axis([43, 99], 100), [435, 995]);

        let text_novis = "<rotl><novis><act_l0_10><act_l1_20><act_l2_30>";
        assert_eq!(parse_posxy(text_novis), (None, None));
        assert_eq!(parse_action_codes(text_novis).unwrap(), vec![10, 20, 30]);
    }

    #[test]
    fn compose_to_abs_integrates_se2_deltas() {
        let deltas = vec![(0.1, 0.0, 0.0), (0.1, 0.0, std::f64::consts::FRAC_PI_2), (0.2, 0.0, 0.0)];
        let abs = compose_to_abs(&deltas);
        assert!((abs[0].x_m - 0.1).abs() < 1e-6);
        assert!((abs[1].x_m - 0.2).abs() < 1e-6);
        assert!((abs[2].x_m - 0.2).abs() < 1e-5);
        assert!((abs[2].y_m - 0.2).abs() < 1e-5);
        assert!((abs[2].yaw_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-5);
    }

    #[test]
    fn load_real_vlnce_bundle_if_present() {
        let bundle_dir = Path::new("/home/kyoka/models/LightNav-0.5/action_tokenizer/vlnce");
        if !bundle_dir.join("manifest.json").exists() {
            return;
        }
        let bundle = RvqActionBundle::load(bundle_dir).unwrap();
        assert_eq!(bundle.horizon, 10);
        assert_eq!(bundle.levels, vec![256, 256, 256]);
        assert!(bundle.is_stop_codes(&[69, 178, 56]));
        assert!(!bundle.is_stop_codes(&[233, 137, 207]));

        let emb = VlnEmbodimentSpec {
            base_type: "point_turn".into(),
            radius_m: 0.18,
            height_m: 0.88,
            max_lin_vel_mps: 1.52,
            max_ang_vel_radps: 3.142,
        };
        let pred_stop = bundle
            .decode_text("<pstop><novis><act_l0_69><act_l1_178><act_l2_56>", &emb, 100)
            .unwrap();
        assert!(pred_stop.should_stop);
        assert_eq!(pred_stop.waypoints.len(), 10);

        let pred_move = bundle
            .decode_text(
                "<pos_50><pos_70><novis><act_l0_233><act_l1_137><act_l2_207>",
                &emb,
                100,
            )
            .unwrap();
        assert_eq!(pred_move.waypoints.len(), 10);
        assert_eq!(pred_move.apos_xy, Some([505, 705]));
        assert_eq!(pred_move.opos_xy, None);
    }
}

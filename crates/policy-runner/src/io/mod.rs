//! Composable, configuration-driven I/O building blocks shared across algorithm adapters.
//!
//! These pure-Rust operators absorb the common observation/state/action differences between
//! BlinkMorph, SuperMimic, MorphMimic, and BFM policy families without coupling to any
//! inference runtime or hardware transport.

use crate::backend::{TensorBuf, TensorDtype, TensorSpec, TensorView};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// Bidirectional mapping between native robot joints (`native_dof`) and policy slots (`slot_dim`).
///
/// For native-space models (e.g. 22-DOF SuperMimic / BFM), `perm` is `[0, 1, ..., N-1]`.
/// For cross-embodiment slotted models (e.g. 29-slot MorphMimic / BlinkMorph on Q1 22-DOF or
/// Bumi 21-DOF), missing slots are marked with `-1` and masked to `0.0`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct JointMapper {
    pub native_joint_names: Vec<String>,
    pub default_joint_pos: Vec<f32>,
    pub action_scale: Vec<f32>,
    /// Slot-to-native index mapping (`len == slot_dim`); `-1` indicates a missing/unmapped slot.
    pub perm: Vec<i32>,
    /// Per-slot sign multiplier (`len == slot_dim`), typically `+1.0` or `-1.0`.
    pub sign: Vec<f32>,
    /// Per-slot additive offset (`len == slot_dim`).
    pub offset: Vec<f32>,
}

impl JointMapper {
    /// Create a 1:1 identity mapper for native-space policies.
    pub fn identity(
        native_joint_names: Vec<String>,
        default_joint_pos: Vec<f32>,
        action_scale: Vec<f32>,
    ) -> Result<Self, String> {
        let n = native_joint_names.len();
        let mapper = Self {
            native_joint_names,
            default_joint_pos,
            action_scale,
            perm: (0..n as i32).collect(),
            sign: vec![1.0; n],
            offset: vec![0.0; n],
        };
        mapper.validate()?;
        Ok(mapper)
    }

    pub fn validate(&self) -> Result<(), String> {
        let n = self.native_joint_names.len();
        let s = self.perm.len();
        if n == 0 || s == 0 {
            return Err("joint_mapper_empty_dimensions".into());
        }
        if self.default_joint_pos.len() != n || self.action_scale.len() != n {
            return Err("joint_mapper_native_vector_len_mismatch".into());
        }
        if self.sign.len() != s || self.offset.len() != s {
            return Err("joint_mapper_slot_vector_len_mismatch".into());
        }
        if !self
            .default_joint_pos
            .iter()
            .chain(&self.action_scale)
            .chain(&self.sign)
            .chain(&self.offset)
            .all(|v| v.is_finite())
        {
            return Err("joint_mapper_non_finite_parameter".into());
        }
        let mut names = HashSet::with_capacity(n);
        for name in &self.native_joint_names {
            if name.is_empty() || !names.insert(name.as_str()) {
                return Err("joint_mapper_invalid_or_duplicate_joint_name".into());
            }
        }
        let mut used_native = vec![false; n];
        for &idx in &self.perm {
            if idx == -1 {
                continue;
            }
            if idx < 0 || idx as usize >= n {
                return Err(format!("joint_mapper_perm_out_of_range:{idx}"));
            }
            let u = idx as usize;
            if used_native[u] {
                return Err(format!("joint_mapper_duplicate_native_index:{u}"));
            }
            used_native[u] = true;
        }
        Ok(())
    }

    pub fn native_dof(&self) -> usize {
        self.native_joint_names.len()
    }

    pub fn slot_dim(&self) -> usize {
        self.perm.len()
    }

    /// Mask indicating which slots are present (`true`) vs missing (`false`).
    pub fn present_mask(&self) -> Vec<bool> {
        self.perm.iter().map(|&idx| idx >= 0).collect()
    }

    /// Float mask (`1.0` for present slots, `0.0` for missing slots) for morphology-conditioned models.
    pub fn present_mask_f32(&self) -> Vec<f32> {
        self.perm
            .iter()
            .map(|&idx| if idx >= 0 { 1.0 } else { 0.0 })
            .collect()
    }

    /// Map native joint positions into policy slot space: `slot[i] = sign[i] * (q[p] - default[p]) + offset[i]`.
    pub fn native_pos_to_slots(&self, native_q: &[f32], subtract_default: bool) -> Result<Vec<f32>, String> {
        if native_q.len() != self.native_dof() || !native_q.iter().all(|v| v.is_finite()) {
            return Err("joint_mapper_invalid_native_q".into());
        }
        let mut out = vec![0.0f32; self.slot_dim()];
        for (slot, &idx) in self.perm.iter().enumerate() {
            if idx >= 0 {
                let u = idx as usize;
                let base = if subtract_default {
                    native_q[u] - self.default_joint_pos[u]
                } else {
                    native_q[u]
                };
                out[slot] = self.sign[slot] * base + self.offset[slot];
            }
        }
        Ok(out)
    }

    /// Map native joint velocities into policy slot space: `slot[i] = sign[i] * qd[p]`.
    pub fn native_vel_to_slots(&self, native_qd: &[f32]) -> Result<Vec<f32>, String> {
        if native_qd.len() != self.native_dof() || !native_qd.iter().all(|v| v.is_finite()) {
            return Err("joint_mapper_invalid_native_qd".into());
        }
        let mut out = vec![0.0f32; self.slot_dim()];
        for (slot, &idx) in self.perm.iter().enumerate() {
            if idx >= 0 {
                out[slot] = self.sign[slot] * native_qd[idx as usize];
            }
        }
        Ok(out)
    }

    /// Project slot-space action back to native joint space (`len == native_dof`).
    ///
    /// Missing slots are rejected if `strict_missing_zero` is true and the model emitted a non-zero value.
    pub fn slots_to_native(
        &self,
        slot_values: &[f32],
        strict_missing_zero: bool,
    ) -> Result<Vec<f32>, String> {
        if slot_values.len() != self.slot_dim() || !slot_values.iter().all(|v| v.is_finite()) {
            return Err("joint_mapper_invalid_slot_values".into());
        }
        let mut native = vec![0.0f32; self.native_dof()];
        for (slot, &idx) in self.perm.iter().enumerate() {
            if idx < 0 {
                if strict_missing_zero && slot_values[slot] != 0.0 {
                    return Err(format!("joint_mapper_missing_slot_nonzero:{slot}"));
                }
                continue;
            }
            native[idx as usize] = self.sign[slot] * (slot_values[slot] - self.offset[slot]);
        }
        Ok(native)
    }
}

/// Ordering of frames in an observation history buffer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HistoryOrder {
    #[default]
    OldestFirst,
    NewestFirst,
}

/// Tensor layout emitted by `HistoryBuffer`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HistoryLayout {
    /// Flattened `[1, length * frame_dim]`.
    #[default]
    Flat2d,
    /// Sequence `[1, length, frame_dim]`.
    Seq3d,
}

/// Strategy used when the first frame is pushed into an empty buffer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HistoryInitFill {
    #[default]
    RepeatFirst,
    Zeros,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HistoryConfig {
    pub length: usize,
    pub frame_dim: usize,
    #[serde(default)]
    pub order: HistoryOrder,
    #[serde(default)]
    pub layout: HistoryLayout,
    #[serde(default)]
    pub init_fill: HistoryInitFill,
}

impl HistoryConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.length == 0 || self.frame_dim == 0 {
            return Err("history_config_invalid_dimensions".into());
        }
        Ok(())
    }

    pub fn tensor_shape(&self) -> Vec<i64> {
        match self.layout {
            HistoryLayout::Flat2d => vec![1, (self.length * self.frame_dim) as i64],
            HistoryLayout::Seq3d => vec![1, self.length as i64, self.frame_dim as i64],
        }
    }
}

/// Sliding observation window supporting configurable order, layout, and initial fill.
#[derive(Clone, Debug)]
pub struct HistoryBuffer {
    config: HistoryConfig,
    frames: Vec<Vec<f32>>,
    flat: Vec<f32>,
}

impl HistoryBuffer {
    pub fn new(config: HistoryConfig) -> Result<Self, String> {
        config.validate()?;
        let total = config.length * config.frame_dim;
        Ok(Self {
            config,
            frames: Vec::new(),
            flat: vec![0.0; total],
        })
    }

    pub fn reset(&mut self) {
        self.frames.clear();
        self.flat.fill(0.0);
    }

    pub fn config(&self) -> &HistoryConfig {
        &self.config
    }

    pub fn push(&mut self, frame: &[f32]) -> Result<&[f32], String> {
        if frame.len() != self.config.frame_dim || !frame.iter().all(|v| v.is_finite()) {
            return Err("history_frame_invalid".into());
        }
        if self.frames.is_empty() {
            match self.config.init_fill {
                HistoryInitFill::RepeatFirst => {
                    self.frames = vec![frame.to_vec(); self.config.length];
                }
                HistoryInitFill::Zeros => {
                    self.frames = vec![vec![0.0; self.config.frame_dim]; self.config.length];
                    self.frames[self.config.length - 1] = frame.to_vec();
                }
            }
        } else {
            self.frames.remove(0);
            self.frames.push(frame.to_vec());
        }
        self.rebuild_flat();
        Ok(self.flat.as_slice())
    }

    pub fn as_slice(&self) -> &[f32] {
        &self.flat
    }

    fn rebuild_flat(&mut self) {
        self.flat.clear();
        match self.config.order {
            HistoryOrder::OldestFirst => {
                for f in &self.frames {
                    self.flat.extend_from_slice(f);
                }
            }
            HistoryOrder::NewestFirst => {
                for f in self.frames.iter().rev() {
                    self.flat.extend_from_slice(f);
                }
            }
        }
    }
}

/// Binding between a recurrent graph's state input and state output tensors (e.g. GRU/LSTM `h`/`c`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RecurrentStateBinding {
    pub in_name: String,
    pub out_name: String,
    pub shape: Vec<i64>,
    #[serde(default)]
    pub dtype: TensorDtype,
}

/// Manages recurrent hidden states across control steps, automatically zeroing on `reset()`.
#[derive(Clone, Debug)]
pub struct RecurrentStateStore {
    bindings: Vec<RecurrentStateBinding>,
    buffers: Vec<Vec<f32>>,
}

impl RecurrentStateStore {
    pub fn new(bindings: Vec<RecurrentStateBinding>) -> Result<Self, String> {
        let mut buffers = Vec::with_capacity(bindings.len());
        for b in &bindings {
            if b.in_name.is_empty() || b.out_name.is_empty() {
                return Err("recurrent_state_binding_empty_name".into());
            }
            if b.dtype != TensorDtype::F32 {
                return Err(format!("recurrent_state_only_f32_supported:{}", b.in_name));
            }
            let spec = TensorSpec {
                name: b.in_name.clone(),
                dtype: b.dtype,
                shape: b.shape.clone(),
            };
            let elems = spec.num_elements()?;
            buffers.push(vec![0.0f32; elems]);
        }
        Ok(Self { bindings, buffers })
    }

    pub fn is_empty(&self) -> bool {
        self.bindings.is_empty()
    }

    pub fn reset(&mut self) {
        for buf in &mut self.buffers {
            buf.fill(0.0);
        }
    }

    pub fn input_views(&self) -> Vec<(&str, TensorView<'_>)> {
        self.bindings
            .iter()
            .zip(&self.buffers)
            .map(|(b, buf)| (b.in_name.as_str(), TensorView::F32(buf.as_slice())))
            .collect()
    }

    pub fn update_from_outputs(&mut self, outputs: &[(String, TensorBuf)]) -> Result<(), String> {
        for (binding, buf) in self.bindings.iter().zip(&mut self.buffers) {
            let (_, out_buf) = outputs
                .iter()
                .find(|(name, _)| name == &binding.out_name)
                .ok_or_else(|| format!("recurrent_state_output_missing:{}", binding.out_name))?;
            let data = out_buf.as_f32()?;
            if data.len() != buf.len() || !data.iter().all(|v| v.is_finite()) {
                return Err(format!("recurrent_state_output_invalid:{}", binding.out_name));
            }
            buf.copy_from_slice(data);
        }
        Ok(())
    }
}

/// How raw policy action is transformed into desired native joint positions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ActionDecodeMode {
    /// `target_q[i] = default_joint_pos[i] + action_scale[i] * native_raw[i]`
    #[default]
    RelativeDefault,
    /// `target_q[i] = current_q[i] + action_scale[i] * native_raw[i]`
    DeltaCurrent,
    /// `target_q[i] = native_raw[i]`
    Absolute,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ActionDecoderConfig {
    #[serde(default)]
    pub decode: ActionDecodeMode,
    /// Optional symmetric clip applied to raw action before decoding (`None` disables raw clip).
    #[serde(default)]
    pub raw_clip: Option<f32>,
    /// Reject non-zero output on missing slots (matches Q1/Bumi compact strictness).
    #[serde(default)]
    pub strict_missing_zero: bool,
}

impl Default for ActionDecoderConfig {
    fn default() -> Self {
        Self {
            decode: ActionDecodeMode::RelativeDefault,
            raw_clip: None,
            strict_missing_zero: false,
        }
    }
}

impl ActionDecoderConfig {
    pub fn validate(&self) -> Result<(), String> {
        if let Some(clip) = self.raw_clip {
            if !clip.is_finite() || clip <= 0.0 {
                return Err("action_decoder_invalid_raw_clip".into());
            }
        }
        Ok(())
    }
}

/// Decoded policy action keeping raw policy output strictly separated from native joint targets.
#[derive(Clone, Debug)]
pub struct DecodedAction {
    /// Raw policy action in policy slot space (after optional training-semantic raw clip).
    pub policy_raw: Vec<f32>,
    /// Target positions in native robot joint order (`len == native_dof`).
    pub target_q: Vec<f32>,
    /// Per-slot indicator of whether `raw_clip` clamped the raw action.
    pub raw_limited: Vec<bool>,
}

/// Stateless action decoder configured from `ActionDecoderConfig`.
#[derive(Clone, Debug)]
pub struct ActionDecoder {
    config: ActionDecoderConfig,
}

impl ActionDecoder {
    pub fn new(config: ActionDecoderConfig) -> Result<Self, String> {
        config.validate()?;
        Ok(Self { config })
    }

    pub fn decode(
        &self,
        raw_slot_action: &[f32],
        current_native_q: &[f32],
        mapper: &JointMapper,
    ) -> Result<DecodedAction, String> {
        if raw_slot_action.len() != mapper.slot_dim()
            || !raw_slot_action.iter().all(|v| v.is_finite())
        {
            return Err("action_decoder_invalid_raw_action".into());
        }
        if current_native_q.len() != mapper.native_dof()
            || !current_native_q.iter().all(|v| v.is_finite())
        {
            return Err("action_decoder_invalid_current_q".into());
        }

        let mut clipped = Vec::with_capacity(raw_slot_action.len());
        let mut raw_limited = Vec::with_capacity(raw_slot_action.len());
        for &v in raw_slot_action {
            let c = match self.config.raw_clip {
                Some(limit) => v.clamp(-limit, limit),
                None => v,
            };
            raw_limited.push((v - c).abs() > 0.0);
            clipped.push(c);
        }

        let native_raw = mapper.slots_to_native(&clipped, self.config.strict_missing_zero)?;
        let target_q: Vec<f32> = match self.config.decode {
            ActionDecodeMode::RelativeDefault => (0..mapper.native_dof())
                .map(|i| mapper.default_joint_pos[i] + mapper.action_scale[i] * native_raw[i])
                .collect(),
            ActionDecodeMode::DeltaCurrent => (0..mapper.native_dof())
                .map(|i| current_native_q[i] + mapper.action_scale[i] * native_raw[i])
                .collect(),
            ActionDecodeMode::Absolute => native_raw,
        };
        if !target_q.iter().all(|v| v.is_finite()) {
            return Err("action_decoder_non_finite_target".into());
        }

        Ok(DecodedAction {
            policy_raw: clipped,
            target_q,
            raw_limited,
        })
    }
}

/// Optional feature-wise normalizer: `(x - mean) / std` with optional symmetric clamp.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Normalizer {
    pub mean: Vec<f32>,
    pub std: Vec<f32>,
    #[serde(default)]
    pub clip: Option<f32>,
}

impl Normalizer {
    pub fn validate(&self) -> Result<(), String> {
        if self.mean.is_empty() || self.mean.len() != self.std.len() {
            return Err("normalizer_len_mismatch".into());
        }
        if !self.mean.iter().all(|v| v.is_finite())
            || !self.std.iter().all(|v| v.is_finite() && *v > 0.0)
        {
            return Err("normalizer_invalid_stats".into());
        }
        if let Some(c) = self.clip {
            if !c.is_finite() || c <= 0.0 {
                return Err("normalizer_invalid_clip".into());
            }
        }
        Ok(())
    }

    pub fn apply(&self, input: &[f32]) -> Result<Vec<f32>, String> {
        if input.len() != self.mean.len() || !input.iter().all(|v| v.is_finite()) {
            return Err("normalizer_input_invalid".into());
        }
        let mut out = Vec::with_capacity(input.len());
        for i in 0..input.len() {
            let mut v = (input[i] - self.mean[i]) / self.std[i];
            if let Some(c) = self.clip {
                v = v.clamp(-c, c);
            }
            out.push(v);
        }
        Ok(out)
    }
}

/// Shared geometry / math helpers for observation encoders.
pub mod math {
    /// Rotate vector `v` by the inverse of unit quaternion `q` (`[w, x, y, z]`).
    pub fn quat_rotate_inv(q_wxyz: [f32; 4], v: [f32; 3]) -> Result<[f32; 3], String> {
        let norm = (q_wxyz[0] * q_wxyz[0]
            + q_wxyz[1] * q_wxyz[1]
            + q_wxyz[2] * q_wxyz[2]
            + q_wxyz[3] * q_wxyz[3])
            .sqrt();
        if !norm.is_finite() || norm < 1e-6 {
            return Err("invalid_unit_quaternion".into());
        }
        let (w, x, y, z) = (
            q_wxyz[0] / norm,
            -q_wxyz[1] / norm,
            -q_wxyz[2] / norm,
            -q_wxyz[3] / norm,
        );
        let tx = 2.0 * (y * v[2] - z * v[1]);
        let ty = 2.0 * (z * v[0] - x * v[2]);
        let tz = 2.0 * (x * v[1] - y * v[0]);
        Ok([
            v[0] + w * tx + (y * tz - z * ty),
            v[1] + w * ty + (z * tx - x * tz),
            v[2] + w * tz + (x * ty - y * tx),
        ])
    }

    /// Projected gravity `[0, 0, -1]` expressed in the body frame from `base_quat_wxyz`.
    pub fn projected_gravity(base_quat_wxyz: [f32; 4]) -> Result<[f32; 3], String> {
        quat_rotate_inv(base_quat_wxyz, [0.0, 0.0, -1.0])
    }

    /// L2-normalize a latent vector (optionally scaling by `scale`, e.g. `sqrt(dim)` for FB-style BFM).
    pub fn l2_normalize(vec: &[f32], scale: f32) -> Result<Vec<f32>, String> {
        if vec.is_empty() || !vec.iter().all(|v| v.is_finite()) || !scale.is_finite() || scale <= 0.0
        {
            return Err("invalid_latent_vector".into());
        }
        let norm = vec.iter().map(|v| v * v).sum::<f32>().sqrt();
        if norm < 1e-8 {
            return Err("zero_norm_latent_vector".into());
        }
        let factor = scale / norm;
        Ok(vec.iter().map(|v| v * factor).collect())
    }

    /// Two-channel gait clock `[sin(phase), cos(phase)]`.
    pub fn gait_clock(phase_rad: f32) -> [f32; 2] {
        [phase_rad.sin(), phase_rad.cos()]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn joint_mapper_maps_slotted_embodiment_and_enforces_missing_mask() {
        let mapper = JointMapper {
            native_joint_names: vec!["j0".into(), "j1".into()],
            default_joint_pos: vec![0.1, -0.2],
            action_scale: vec![0.25, 0.5],
            perm: vec![1, -1, 0],
            sign: vec![-1.0, 1.0, 1.0],
            offset: vec![0.0, 0.0, 0.05],
        };
        mapper.validate().unwrap();
        assert_eq!(mapper.present_mask(), vec![true, false, true]);

        let slots = mapper.native_pos_to_slots(&[0.5, 0.2], true).unwrap();
        // slot 0 -> native 1: -1 * (0.2 - (-0.2)) = -0.4
        // slot 1 -> missing: 0.0
        // slot 2 -> native 0: +1 * (0.5 - 0.1) + 0.05 = 0.45
        assert!((slots[0] - (-0.4)).abs() < 1e-6);
        assert_eq!(slots[1], 0.0);
        assert!((slots[2] - 0.45).abs() < 1e-6);

        assert!(mapper.slots_to_native(&[1.0, 0.1, 0.0], true).is_err());
        let native = mapper.slots_to_native(&[1.0, 0.0, 0.55], true).unwrap();
        assert!((native[0] - 0.5).abs() < 1e-6);
        assert!((native[1] - (-1.0)).abs() < 1e-6);
    }

    #[test]
    fn history_buffer_supports_oldest_and_newest_order_and_zero_fill() {
        let mut h = HistoryBuffer::new(HistoryConfig {
            length: 3,
            frame_dim: 2,
            order: HistoryOrder::OldestFirst,
            layout: HistoryLayout::Seq3d,
            init_fill: HistoryInitFill::RepeatFirst,
        })
        .unwrap();
        assert_eq!(h.config().tensor_shape(), vec![1, 3, 2]);
        assert_eq!(h.push(&[1.0, 2.0]).unwrap(), &[1.0, 2.0, 1.0, 2.0, 1.0, 2.0]);
        assert_eq!(h.push(&[3.0, 4.0]).unwrap(), &[1.0, 2.0, 1.0, 2.0, 3.0, 4.0]);

        let mut h_rev = HistoryBuffer::new(HistoryConfig {
            length: 2,
            frame_dim: 2,
            order: HistoryOrder::NewestFirst,
            layout: HistoryLayout::Flat2d,
            init_fill: HistoryInitFill::Zeros,
        })
        .unwrap();
        assert_eq!(h_rev.push(&[5.0, 6.0]).unwrap(), &[5.0, 6.0, 0.0, 0.0]);
        assert_eq!(h_rev.push(&[7.0, 8.0]).unwrap(), &[7.0, 8.0, 5.0, 6.0]);
    }

    #[test]
    fn recurrent_state_store_round_trips_and_resets() {
        let mut store = RecurrentStateStore::new(vec![RecurrentStateBinding {
            in_name: "h_in".into(),
            out_name: "h_out".into(),
            shape: vec![1, 1, 3],
            dtype: TensorDtype::F32,
        }])
        .unwrap();
        assert_eq!(store.input_views()[0].0, "h_in");
        store
            .update_from_outputs(&[("h_out".into(), TensorBuf::F32(vec![1.0, 2.0, 3.0]))])
            .unwrap();
        match store.input_views()[0].1 {
            TensorView::F32(s) => assert_eq!(s, &[1.0, 2.0, 3.0]),
            _ => panic!("expected f32"),
        }
        store.reset();
        match store.input_views()[0].1 {
            TensorView::F32(s) => assert_eq!(s, &[0.0, 0.0, 0.0]),
            _ => panic!("expected f32"),
        }
    }

    #[test]
    fn action_decoder_separates_clipped_raw_from_decoded_target() {
        let mapper = JointMapper::identity(
            vec!["a".into(), "b".into()],
            vec![0.1, -0.1],
            vec![0.25, 0.5],
        )
        .unwrap();
        let decoder = ActionDecoder::new(ActionDecoderConfig {
            decode: ActionDecodeMode::RelativeDefault,
            raw_clip: Some(2.0),
            strict_missing_zero: false,
        })
        .unwrap();
        let decoded = decoder.decode(&[5.0, -1.0], &[0.0, 0.0], &mapper).unwrap();
        assert_eq!(decoded.policy_raw, vec![2.0, -1.0]);
        assert_eq!(decoded.raw_limited, vec![true, false]);
        assert!((decoded.target_q[0] - 0.6).abs() < 1e-6);
        assert!((decoded.target_q[1] - (-0.6)).abs() < 1e-6);
    }

    #[test]
    fn math_projected_gravity_and_latent_norm() {
        let g = math::projected_gravity([1.0, 0.0, 0.0, 0.0]).unwrap();
        assert!((g[0]).abs() < 1e-6 && (g[1]).abs() < 1e-6 && (g[2] - (-1.0)).abs() < 1e-6);
        let z = math::l2_normalize(&[3.0, 4.0], 1.0).unwrap();
        assert!((z[0] - 0.6).abs() < 1e-6 && (z[1] - 0.8).abs() < 1e-6);
    }
}

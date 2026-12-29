//! LightNav-0.5 SlowFast 5-tier temporal history sampling, frame sizing,
//! prompt rendering, and LRU `VitTubeletCache` bookkeeping.
//!
//! Mirrors `vllm_lightnav/slowfast.py`, `vllm_lightnav/vision.py`,
//! `vllm_lightnav/prompt.py`, and `lightnav/inference/vit_cache.py` bit-for-bit.

use edge_core::vln::VlnEmbodimentSpec;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap, VecDeque};
use std::path::Path;

pub const MIN_FRAME_SIDE: usize = 32;
pub const DEFAULT_VIDEO_FPS: f64 = 10.0;
pub const DEFAULT_MAX_PIXELS_PER_FRAME: usize = 122_880;
pub const GENERATION_PROMPT: &str = "<|im_start|>assistant\n<think>\n\n</think>\n\n";

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SlowFastMode {
    Dense,
    Burst,
    Span,
    Anchor,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SlowFastTier {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub age_lo: usize,
    #[serde(default)]
    pub age_hi: usize,
    pub mode: SlowFastMode,
    #[serde(default = "default_pool_spatial")]
    pub pool_spatial: usize,
    #[serde(default = "default_pool_mode")]
    pub pool_mode: String,
    #[serde(default = "default_pair_stride")]
    pub pair_stride: usize,
    #[serde(default = "default_num_pairs")]
    pub num_pairs: usize,
    #[serde(default = "default_num_frames")]
    pub num_frames: usize,
}

fn default_pool_spatial() -> usize {
    1
}
fn default_pool_mode() -> String {
    "avg".into()
}
fn default_pair_stride() -> usize {
    2
}
fn default_num_pairs() -> usize {
    1
}
fn default_num_frames() -> usize {
    2
}

/// Loaded task configuration from LightNav-0.5 `eval_config.json`.
#[derive(Clone, Debug)]
pub struct LightNavTaskConfig {
    pub task_name: String,
    pub predict_horizon: usize,
    pub action_bundle_rel: String,
    pub slowfast_tiers: Vec<SlowFastTier>,
    pub prompt_style: String,
    pub timestamp_relative: bool,
    pub embodiment: VlnEmbodimentSpec,
    pub max_pixels_per_frame: usize,
    pub video_fps: f64,
    pub posxy_axis_bins: u32,
}

impl Default for LightNavTaskConfig {
    fn default() -> Self {
        Self {
            task_name: "vlnce".into(),
            predict_horizon: 10,
            action_bundle_rel: "action_tokenizer/vlnce".into(),
            slowfast_tiers: default_vlnce_tiers(),
            prompt_style: "unified_traj_embod".into(),
            timestamp_relative: true,
            embodiment: VlnEmbodimentSpec {
                base_type: "point_turn".into(),
                radius_m: 0.18,
                height_m: 0.88,
                max_lin_vel_mps: 1.52,
                max_ang_vel_radps: 3.142,
            },
            max_pixels_per_frame: DEFAULT_MAX_PIXELS_PER_FRAME,
            video_fps: DEFAULT_VIDEO_FPS,
            posxy_axis_bins: 100,
        }
    }
}

pub fn default_vlnce_tiers() -> Vec<SlowFastTier> {
    vec![
        SlowFastTier {
            name: "current".into(),
            age_lo: 0,
            age_hi: 1,
            mode: SlowFastMode::Dense,
            pool_spatial: 1,
            pool_mode: "avg".into(),
            pair_stride: 2,
            num_pairs: 1,
            num_frames: 2,
        },
        SlowFastTier {
            name: "fast".into(),
            age_lo: 2,
            age_hi: 33,
            mode: SlowFastMode::Dense,
            pool_spatial: 2,
            pool_mode: "avg".into(),
            pair_stride: 2,
            num_pairs: 1,
            num_frames: 2,
        },
        SlowFastTier {
            name: "mid".into(),
            age_lo: 34,
            age_hi: 89,
            mode: SlowFastMode::Burst,
            pool_spatial: 2,
            pool_mode: "avg".into(),
            pair_stride: 6,
            num_pairs: 1,
            num_frames: 2,
        },
        SlowFastTier {
            name: "long".into(),
            age_lo: 90,
            age_hi: 1_000_000,
            mode: SlowFastMode::Span,
            pool_spatial: 4,
            pool_mode: "avg".into(),
            pair_stride: 2,
            num_pairs: 14,
            num_frames: 2,
        },
        SlowFastTier {
            name: "anchor".into(),
            age_lo: 0,
            age_hi: 0,
            mode: SlowFastMode::Anchor,
            pool_spatial: 4,
            pool_mode: "avg".into(),
            pair_stride: 2,
            num_pairs: 1,
            num_frames: 2,
        },
    ]
}

impl LightNavTaskConfig {
    pub fn from_eval_config(model_dir: &Path, task_name: &str) -> Result<Self, String> {
        let path = model_dir.join("eval_config.json");
        let raw = std::fs::read_to_string(&path)
            .map_err(|e| format!("read {}: {e}", path.display()))?;
        let root: serde_json::Value =
            serde_json::from_str(&raw).map_err(|e| format!("parse eval_config.json: {e}"))?;
        let common = &root["common"];
        let task = root
            .get("tasks")
            .and_then(|t| t.get(task_name))
            .ok_or_else(|| format!("task '{task_name}' not found in eval_config.json"))?;

        let tiers: Vec<SlowFastTier> = serde_json::from_value(
            task.get("slowfast_tiers")
                .cloned()
                .ok_or_else(|| "eval_config.json missing slowfast_tiers".to_string())?,
        )
        .map_err(|e| format!("parse slowfast_tiers: {e}"))?;
        validate_tiers(&tiers)?;

        let emb = task
            .get("embodiment")
            .ok_or_else(|| "eval_config.json missing embodiment".to_string())?;
        let embodiment = VlnEmbodimentSpec {
            base_type: emb["base_type"].as_str().unwrap_or("point_turn").to_string(),
            radius_m: emb["radius_m"].as_f64().unwrap_or(0.18),
            height_m: emb["height_m"].as_f64().unwrap_or(0.88),
            max_lin_vel_mps: emb["max_lin_vel_mps"].as_f64().unwrap_or(1.52),
            max_ang_vel_radps: emb["max_ang_vel_radps"].as_f64().unwrap_or(3.142),
        };
        embodiment.validate()?;

        let bundle_rel = task["action_tokenizer"]["bundle_path"]
            .as_str()
            .unwrap_or("action_tokenizer/vlnce")
            .to_string();

        Ok(Self {
            task_name: task_name.to_string(),
            predict_horizon: task["predict_horizon"].as_u64().unwrap_or(10) as usize,
            action_bundle_rel: bundle_rel,
            slowfast_tiers: tiers,
            prompt_style: task["prompt_style"]
                .as_str()
                .unwrap_or("unified_traj_embod")
                .to_string(),
            timestamp_relative: task["timestamp_relative"].as_bool().unwrap_or(true),
            embodiment,
            max_pixels_per_frame: task["native_max_pixels_per_frame"]
                .as_u64()
                .unwrap_or(DEFAULT_MAX_PIXELS_PER_FRAME as u64)
                as usize,
            video_fps: task["video_fps"].as_f64().unwrap_or(DEFAULT_VIDEO_FPS),
            posxy_axis_bins: common["posxy_axis_bins"].as_u64().unwrap_or(100) as u32,
        })
    }
}

pub fn validate_tiers(tiers: &[SlowFastTier]) -> Result<(), String> {
    if tiers.is_empty() {
        return Err("slowfast_tiers must be non-empty".into());
    }
    let mut prev_hi: isize = -1;
    for (i, t) in tiers.iter().enumerate() {
        if t.pool_spatial < 1 {
            return Err(format!("tier[{i}].pool_spatial must be >= 1"));
        }
        if t.mode == SlowFastMode::Anchor {
            continue;
        }
        if t.age_hi < t.age_lo {
            return Err(format!("tier[{i}] age_hi < age_lo"));
        }
        if (t.age_lo as isize) <= prev_hi {
            return Err(format!("tier[{i}] overlaps previous tier"));
        }
        prev_hi = t.age_hi as isize;
    }
    Ok(())
}

/// Pair-start ages of a `span` tier, at least 2 apart so pairs never share a frame.
pub fn span_pair_starts(
    age_lo: usize,
    age_hi: usize,
    num_pairs: usize,
    n_available: usize,
) -> Vec<usize> {
    if n_available < 2 {
        return Vec::new();
    }
    let reachable_hi = age_hi.min(n_available - 2);
    if reachable_hi < age_lo {
        return Vec::new();
    }
    if num_pairs <= 1 || reachable_hi == age_lo {
        return vec![reachable_hi];
    }
    let span = (reachable_hi - age_lo) as f64;
    let denom = (num_pairs - 1) as f64;
    let mut raw = BTreeSet::new();
    for i in 0..num_pairs {
        // Python's round() uses round-half-to-even (banker's rounding); use `round_ties_even`.
        let val = age_lo + ((i as f64) * span / denom).round_ties_even() as usize;
        raw.insert(val);
    }
    let mut starts: Vec<usize> = Vec::new();
    for s in raw {
        if starts.last().is_none_or(|&prev| s - prev >= 2) {
            starts.push(s);
        }
    }
    starts
}

pub fn tier_ages(tier: &SlowFastTier, n_available: usize) -> Vec<usize> {
    match tier.mode {
        SlowFastMode::Span => {
            let mut ages = Vec::new();
            for a in span_pair_starts(tier.age_lo, tier.age_hi, tier.num_pairs, n_available) {
                ages.push(a);
                ages.push(a + 1);
            }
            ages
        }
        SlowFastMode::Dense => (tier.age_lo..=tier.age_hi)
            .filter(|&a| a < n_available)
            .collect(),
        SlowFastMode::Burst => {
            let mut ages = Vec::new();
            let stride = tier.pair_stride.max(1);
            let mut a = tier.age_lo;
            while a <= tier.age_hi {
                if a + 1 < n_available {
                    ages.push(a);
                    ages.push(a + 1);
                }
                a = a.saturating_add(stride);
            }
            ages
        }
        SlowFastMode::Anchor => Vec::new(),
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SlowFastSegment {
    /// Absolute episode frame indices (even length; odd segment repeats its newest frame).
    pub frame_ids: Vec<usize>,
    pub pool_spatial: usize,
    pub tier_idx: usize,
}

/// Compute ordered SlowFast segments (oldest segment first) for `current_abs` with
/// `n_available` frames (`current_abs + 1` from episode start).
pub fn slowfast_segments(
    current_abs: usize,
    n_available: usize,
    tiers: &[SlowFastTier],
) -> Result<Vec<SlowFastSegment>, String> {
    let mut dense_ids = BTreeSet::new();
    for tier in tiers {
        if tier.mode == SlowFastMode::Dense {
            for a in tier_ages(tier, n_available) {
                if a <= current_abs {
                    dense_ids.insert(current_abs - a);
                }
            }
        }
    }
    let mut anchor_ids = BTreeSet::new();
    for tier in tiers {
        if tier.mode == SlowFastMode::Anchor {
            for i in 0..tier.num_frames {
                if i <= current_abs && !dense_ids.contains(&i) {
                    anchor_ids.insert(i);
                }
            }
        }
    }

    let mut segments = Vec::new();
    for (ti, tier) in tiers.iter().enumerate() {
        let mut ids: Vec<usize> = match tier.mode {
            SlowFastMode::Anchor => anchor_ids
                .iter()
                .copied()
                .filter(|&i| i < tier.num_frames)
                .collect(),
            SlowFastMode::Dense => {
                let mut v: Vec<usize> = tier_ages(tier, n_available)
                    .into_iter()
                    .filter(|&a| a <= current_abs)
                    .map(|a| current_abs - a)
                    .collect();
                v.sort_unstable();
                v
            }
            SlowFastMode::Burst | SlowFastMode::Span => {
                let ages = tier_ages(tier, n_available);
                let mut v = Vec::new();
                for pair in ages.chunks_exact(2) {
                    if pair[0] > current_abs || pair[1] > current_abs {
                        continue;
                    }
                    let f0 = current_abs - pair[0];
                    let f1 = current_abs - pair[1];
                    if anchor_ids.contains(&f0) || anchor_ids.contains(&f1) {
                        continue;
                    }
                    v.push(f0);
                    v.push(f1);
                }
                v.sort_unstable();
                v
            }
        };
        if ids.is_empty() {
            continue;
        }
        if ids.len() % 2 == 1 {
            if let Some(&last) = ids.last() {
                ids.push(last);
            }
        }
        segments.push(SlowFastSegment {
            frame_ids: ids,
            pool_spatial: tier.pool_spatial,
            tier_idx: ti,
        });
    }
    if segments.is_empty() {
        return Err(format!(
            "no SlowFast segment for current_abs={current_abs}, n_available={n_available}"
        ));
    }
    segments.sort_by_key(|s| s.frame_ids[0]);
    Ok(segments)
}

/// `Qwen3VLVideoProcessor.smart_resize` (transformers 5.9 exact semantics).
pub fn smart_resize(
    num_frames: usize,
    height: usize,
    width: usize,
    temporal_factor: usize,
    factor: usize,
    min_pixels: usize,
    max_pixels: usize,
) -> Result<(usize, usize), String> {
    if height < factor || width < factor {
        return Err(format!(
            "height:{height} or width:{width} must be >= factor:{factor}"
        ));
    }
    let aspect = (height.max(width) as f64) / (height.min(width) as f64);
    if aspect > 200.0 {
        return Err(format!("aspect ratio {aspect} exceeds 200"));
    }
    let mut h_bar = ((height as f64 / factor as f64).round_ties_even() as usize) * factor;
    let mut w_bar = ((width as f64 / factor as f64).round_ties_even() as usize) * factor;
    let t_bar = num_frames.div_ceil(temporal_factor) * temporal_factor;
    if t_bar * h_bar * w_bar > max_pixels {
        let beta = ((num_frames * height * width) as f64 / max_pixels as f64).sqrt();
        h_bar = factor.max((((height as f64) / beta / (factor as f64)).floor() as usize) * factor);
        w_bar = factor.max((((width as f64) / beta / (factor as f64)).floor() as usize) * factor);
    } else if t_bar * h_bar * w_bar < min_pixels {
        let beta = (min_pixels as f64 / (num_frames * height * width) as f64).sqrt();
        h_bar = (((height as f64) * beta / (factor as f64)).ceil() as usize) * factor;
        w_bar = (((width as f64) * beta / (factor as f64)).ceil() as usize) * factor;
    }
    Ok((h_bar, w_bar))
}

/// Target `(height, width)` a frame enters the ViT at (multiples of 32, aspect preserved).
pub fn native_frame_size(
    mut height: usize,
    mut width: usize,
    max_pixels_per_frame: usize,
) -> Result<(usize, usize), String> {
    let short = height.min(width);
    if short == 0 {
        return Err("zero frame dimension".into());
    }
    if short < MIN_FRAME_SIDE {
        height = (height * MIN_FRAME_SIDE).div_ceil(short);
        width = (width * MIN_FRAME_SIDE).div_ceil(short);
    }
    smart_resize(
        2,
        height,
        width,
        2,
        32,
        2 * 32 * 32,
        2 * max_pixels_per_frame,
    )
}

/// Pooled `(h_tokens, w_tokens)` for one tubelet with pre-merge ViT grid `(h_patches, w_patches)`.
pub fn pooled_tubelet_grid(
    h_patches: usize,
    w_patches: usize,
    pool_spatial: usize,
    merge_size: usize,
) -> (usize, usize) {
    let mh = h_patches / merge_size;
    let mw = w_patches / merge_size;
    (mh.div_ceil(pool_spatial), mw.div_ceil(pool_spatial))
}

/// Timestamps (seconds) rendered before each 2-frame tubelet of a segment.
pub fn segment_timestamps(
    frame_ids: &[usize],
    fps: f64,
    reference: Option<usize>,
    temporal_patch_size: usize,
) -> Vec<f64> {
    let mut indices = frame_ids.to_vec();
    let rem = indices.len() % temporal_patch_size;
    if rem != 0 {
        let pad = temporal_patch_size - rem;
        if let Some(&last) = indices.last() {
            indices.extend(std::iter::repeat_n(last, pad));
        }
    }
    let secs: Vec<f64> = indices
        .iter()
        .map(|&idx| match reference {
            None => idx as f64 / fps,
            Some(r) => (r as f64 - idx as f64) / fps,
        })
        .collect();
    secs.chunks_exact(temporal_patch_size)
        .map(|c| (c[0] + c[temporal_patch_size - 1]) * 0.5)
        .collect()
}

pub fn render_embodiment(e: &VlnEmbodimentSpec) -> String {
    format!(
        "Your body: a {} robot, radius {:.2} m, height {:.2} m, max speed {:.2} m/s, max yaw rate {:.2} rad/s. Trajectory tokens are normalized by these limits. ",
        e.base_type, e.radius_m, e.height_m, e.max_lin_vel_mps, e.max_ang_vel_radps
    )
}

/// Render the full expanded prompt text with per-tubelet `<t.t seconds><|vision_start|><|video_pad|>...<|vision_end|>`
/// placeholders, matching `vllm_lightnav/prompt.py` + `processing.py` byte-for-byte.
pub fn render_expanded_prompt(
    cfg: &LightNavTaskConfig,
    instruction: &str,
    embodiment: Option<&VlnEmbodimentSpec>,
    segment_tubelet_specs: &[Vec<(f64, usize)>], // per segment: Vec<(timestamp_s, pooled_token_count)>
) -> String {
    let emb = embodiment.unwrap_or(&cfg.embodiment);
    let body = if cfg.prompt_style == "unified_traj_embod" {
        render_embodiment(emb)
    } else {
        String::new()
    };

    // Match lightnav's processor: splits around <video>, trims text pieces, drops empty
    // separators between consecutive <video> markers, wraps in <|im_start|>user\n...<|im_end|>\n.
    let prefix = "You are a mobile robot. You are given visual observations over time, ordered from earliest to most recent:";
    let suffix = format!(
        ". Your assigned task is: <navigation_task>{instruction}</navigation_task>. \
         You may be at the beginning, middle, or end of the task. \
         {body}Predict your future trajectory as a sequence of coarse-to-fine trajectory tokens."
    );

    let mut prompt = String::with_capacity(4096);
    prompt.push_str("<|im_start|>user\n");
    prompt.push_str(prefix);
    for seg in segment_tubelet_specs {
        for &(ts, num_tokens) in seg {
            use std::fmt::Write as _;
            let _ = write!(prompt, "<{ts:.1} seconds><|vision_start|>");
            for _ in 0..num_tokens {
                prompt.push_str("<|video_pad|>");
            }
            prompt.push_str("<|vision_end|>");
        }
    }
    prompt.push_str(&suffix);
    prompt.push_str("<|im_end|>\n");
    prompt.push_str(GENERATION_PROMPT);
    prompt
}

/// Key for a 2-frame ViT tubelet `(frame_idx_0, frame_idx_1, grid_h, grid_w)`.
pub type TubeletKey = (usize, usize, usize, usize);

/// Generic fixed-capacity LRU cache used for `VitTubeletCache` (raw and pooled embeddings).
pub struct LruTubeletCache<K, V> {
    max_entries: usize,
    map: HashMap<K, V>,
    order: VecDeque<K>,
}

impl<K, V> LruTubeletCache<K, V>
where
    K: Eq + std::hash::Hash + Clone,
{
    pub fn new(max_entries: usize) -> Self {
        Self {
            max_entries: max_entries.max(1),
            map: HashMap::new(),
            order: VecDeque::new(),
        }
    }

    pub fn get(&mut self, key: &K) -> Option<&V> {
        if self.map.contains_key(key) {
            if let Some(pos) = self.order.iter().position(|k| k == key) {
                self.order.remove(pos);
            }
            self.order.push_back(key.clone());
            return self.map.get(key);
        }
        None
    }

    pub fn put(&mut self, key: K, val: V) {
        if let Some(pos) = self.order.iter().position(|k| k == &key) {
            self.order.remove(pos);
        }
        self.order.push_back(key.clone());
        self.map.insert(key, val);
        while self.map.len() > self.max_entries {
            if let Some(oldest) = self.order.pop_front() {
                self.map.remove(&oldest);
            }
        }
    }

    pub fn clear(&mut self) {
        self.map.clear();
        self.order.clear();
    }

    pub fn len(&self) -> usize {
        self.map.len()
    }

    pub fn is_empty(&self) -> bool {
        self.map.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slowfast_matches_reference_at_key_episode_steps() {
        let tiers = default_vlnce_tiers();

        // Step 0 (single frame): current=[0, 0] (odd padded by repeating newest)
        let s0 = slowfast_segments(0, 1, &tiers).unwrap();
        assert_eq!(s0.len(), 1);
        assert_eq!(s0[0].frame_ids, vec![0, 0]);
        assert_eq!(s0[0].pool_spatial, 1);

        // Step 1 (2 frames): current=[0, 1]
        let s1 = slowfast_segments(1, 2, &tiers).unwrap();
        assert_eq!(s1.len(), 1);
        assert_eq!(s1[0].frame_ids, vec![0, 1]);

        // Step 10 (11 frames): dense covers 0..=10 -> fast=[0..=8] (9 -> padded to 10), current=[9, 10]; anchor omitted because 0,1 in dense
        let s10 = slowfast_segments(10, 11, &tiers).unwrap();
        assert_eq!(s10.len(), 2);
        assert_eq!(s10[0].pool_spatial, 2);
        assert_eq!(s10[0].frame_ids.len(), 10);
        assert_eq!(s10[0].frame_ids[0], 0);
        assert_eq!(s10[0].frame_ids[8], 8);
        assert_eq!(s10[0].frame_ids[9], 8);
        assert_eq!(s10[1].frame_ids, vec![9, 10]);
        assert_eq!(s10[1].pool_spatial, 1);

        // Step 200 (201 frames): all 5 tiers active: anchor, long, mid, fast, current
        let s200 = slowfast_segments(200, 201, &tiers).unwrap();
        assert_eq!(s200.len(), 5);
        assert_eq!(s200[0].frame_ids, vec![0, 1]); // anchor
        assert_eq!(s200[0].pool_spatial, 4);
        assert_eq!(s200[4].frame_ids, vec![199, 200]); // current
        assert_eq!(s200[4].pool_spatial, 1);
        for seg in &s200 {
            assert_eq!(seg.frame_ids.len() % 2, 0);
        }
    }

    #[test]
    fn native_frame_size_matches_qwen3vl_smart_resize() {
        // 16:9 1080p with max_pixels_per_frame=122880 -> 256 x 448 (114,688 <= 122,880)
        let (h, w) = native_frame_size(1080, 1920, 122_880).unwrap();
        assert_eq!(h % 32, 0);
        assert_eq!(w % 32, 0);
        assert!(h * w <= 122_880);
        assert_eq!((h, w), (256, 448));

        // 480x640 -> 288 x 384 (110,592 <= 122,880)
        let (h2, w2) = native_frame_size(480, 640, 122_880).unwrap();
        assert_eq!(h2 % 32, 0);
        assert_eq!(w2 % 32, 0);
        assert!(h2 * w2 <= 122_880);
    }

    #[test]
    fn lru_cache_evicts_oldest() {
        let mut cache = LruTubeletCache::new(2);
        cache.put((0, 1, 16, 28), 10);
        cache.put((2, 3, 16, 28), 20);
        assert_eq!(cache.get(&(0, 1, 16, 28)), Some(&10));
        cache.put((4, 5, 16, 28), 30);
        assert_eq!(cache.get(&(2, 3, 16, 28)), None);
        assert_eq!(cache.get(&(0, 1, 16, 28)), Some(&10));
        assert_eq!(cache.get(&(4, 5, 16, 28)), Some(&30));
    }

    #[test]
    fn prompt_rendering_contains_expected_chat_and_video_markers() {
        let cfg = LightNavTaskConfig::default();
        let p = render_expanded_prompt(&cfg, "Walk to the chair", None, &[vec![(0.0, 2)]]);
        assert!(p.starts_with("<|im_start|>user\nYou are a mobile robot."));
        assert!(p.contains("most recent:<0.0 seconds><|vision_start|><|video_pad|><|video_pad|><|vision_end|>. Your assigned task is: <navigation_task>Walk to the chair</navigation_task>."));
        assert!(p.contains("Your body: a point_turn robot, radius 0.18 m, height 0.88 m, max speed 1.52 m/s, max yaw rate 3.14 rad/s."));
        assert!(p.ends_with(GENERATION_PROMPT));
    }
}

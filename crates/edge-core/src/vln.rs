//! Shared Vision-Language Navigation (VLN) cross-host protocol contracts and DTOs.
//!
//! Used by `vln-runner` (remote Jetson AGX Orin inference server) and robot-side
//! `navi-core` / `control-core`. All cross-host latency/staleness calculations use
//! requester echo monotonic timestamps (`client_frame_mono_ms`, `client_send_mono_ms`)
//! so clocks on two machines are never subtracted directly.

use crate::x2_nav::MapWorldPose;
use serde::{Deserialize, Serialize};

pub const VLN_CONFIG_SCHEMA: &str = "embodied.vln_runner/v1";
pub const VLN_CLIENT_DEFAULT_TIMEOUT_MS: u64 = 1200;
pub const VLN_STEP_STALE_MS: u64 = 1800;
pub const VLN_MAX_IMAGE_BYTES: usize = 524_288; // 512 KiB single-frame payload cap
pub const VLN_MAX_HEADER_BYTES: usize = 16_384; // 16 KiB WS binary header JSON cap
pub const VLN_DEFAULT_IDLE_TTL_S: u64 = 60;
pub const VLN_MIN_IDLE_TTL_S: u64 = 5;
pub const VLN_MAX_IDLE_TTL_S: u64 = 3600;
pub const VLN_MAX_WAYPOINT_COORD_M: f64 = 15.0;
pub const VLN_MAX_WAYPOINT_YAW_RAD: f64 = std::f64::consts::PI * 2.0 + 1e-3;

pub fn valid_vln_id(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 96
        && value
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b"-_.".contains(&b))
        && !value.contains("..")
}

/// High-level VLN navigation state reported by `navi-core` and telemetry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum VlnState {
    #[default]
    Idle,
    Connecting,
    Starting,
    Navigating,
    Arrived,
    Blocked,
    StaleBraking,
    Fault,
}

/// One local robot-frame SE(2) waypoint (`+x` forward, `+y` left, `+yaw` CCW).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VlnWaypointSE2 {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

impl VlnWaypointSE2 {
    pub fn validate(&self) -> Result<(), String> {
        if !self.x_m.is_finite() || !self.y_m.is_finite() || !self.yaw_rad.is_finite() {
            return Err("non_finite_waypoint".into());
        }
        if self.x_m.abs() > VLN_MAX_WAYPOINT_COORD_M || self.y_m.abs() > VLN_MAX_WAYPOINT_COORD_M {
            return Err(format!(
                "waypoint_coord_out_of_bounds:x={:.3},y={:.3}",
                self.x_m, self.y_m
            ));
        }
        if self.yaw_rad.abs() > VLN_MAX_WAYPOINT_YAW_RAD {
            return Err(format!("waypoint_yaw_out_of_bounds:{:.3}", self.yaw_rad));
        }
        Ok(())
    }
}

/// Optional embodiment specification matching LightNav-0.5 `unified_traj_embod`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VlnEmbodimentSpec {
    pub base_type: String,
    pub radius_m: f64,
    pub height_m: f64,
    pub max_lin_vel_mps: f64,
    pub max_ang_vel_radps: f64,
}

impl VlnEmbodimentSpec {
    pub fn validate(&self) -> Result<(), String> {
        if self.base_type.trim().is_empty() || self.base_type.len() > 64 {
            return Err("invalid_embodiment_base_type".into());
        }
        if !self.radius_m.is_finite()
            || self.radius_m <= 0.0
            || !self.height_m.is_finite()
            || self.height_m <= 0.0
            || !self.max_lin_vel_mps.is_finite()
            || self.max_lin_vel_mps <= 0.0
            || !self.max_ang_vel_radps.is_finite()
            || self.max_ang_vel_radps <= 0.0
        {
            return Err("invalid_embodiment_limits".into());
        }
        Ok(())
    }
}

fn default_idle_ttl_s() -> u64 {
    VLN_DEFAULT_IDLE_TTL_S
}

fn default_camera_id() -> String {
    "front_center".into()
}

/// Request body for `POST /v1/vln/sessions`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VlnSessionCreateRequest {
    pub request_id: String,
    pub session_id: String,
    pub generation: u64,
    pub instruction: String,
    #[serde(default = "default_idle_ttl_s")]
    pub idle_ttl_s: u64,
    #[serde(default = "default_camera_id")]
    pub camera_id: String,
    #[serde(default)]
    pub embodiment: Option<VlnEmbodimentSpec>,
}

impl VlnSessionCreateRequest {
    pub fn validate(&self) -> Result<(), String> {
        if !valid_vln_id(&self.request_id) {
            return Err("invalid_request_id".into());
        }
        if !valid_vln_id(&self.session_id) {
            return Err("invalid_session_id".into());
        }
        let instr = self.instruction.trim();
        if instr.is_empty() || instr.len() > 2048 {
            return Err("invalid_instruction".into());
        }
        if self.idle_ttl_s < VLN_MIN_IDLE_TTL_S || self.idle_ttl_s > VLN_MAX_IDLE_TTL_S {
            return Err(format!(
                "idle_ttl_s must be in [{VLN_MIN_IDLE_TTL_S}, {VLN_MAX_IDLE_TTL_S}]"
            ));
        }
        if self.camera_id.trim().is_empty() || self.camera_id.len() > 64 {
            return Err("invalid_camera_id".into());
        }
        if let Some(emb) = &self.embodiment {
            emb.validate()?;
        }
        Ok(())
    }
}

/// Response body for `POST /v1/vln/sessions`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VlnSessionCreateResponse {
    pub ok: bool,
    pub session_id: String,
    pub generation: u64,
    pub idle_ttl_s: u64,
    pub model_id: String,
    pub quant_mode: String,
    #[serde(default)]
    pub error_code: Option<String>,
    #[serde(default)]
    pub error: Option<String>,
}

/// Response body for `DELETE /v1/vln/sessions/{session_id}`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VlnSessionDeleteResponse {
    pub ok: bool,
    pub session_id: String,
    pub removed: bool,
    #[serde(default)]
    pub error: Option<String>,
}

/// Metadata carried in the JSON header of every `WS /v1/vln/stream` binary frame
/// and in `POST /v1/vln/step`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VlnStepMeta {
    pub session_id: String,
    pub generation: u64,
    pub step_index: u64,
    pub client_frame_mono_ms: u64,
    pub client_send_mono_ms: u64,
    #[serde(default)]
    pub odom_pose: Option<MapWorldPose>,
    #[serde(default)]
    pub image_width: u32,
    #[serde(default)]
    pub image_height: u32,
}

impl VlnStepMeta {
    pub fn validate(&self) -> Result<(), String> {
        if !valid_vln_id(&self.session_id) {
            return Err("invalid_session_id".into());
        }
        if let Some(pose) = &self.odom_pose {
            pose.validate()?;
        }
        Ok(())
    }
}

/// JSON+base64 request body for `POST /v1/vln/step` (debugging & HTTP fallback).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VlnStepHttpRequest {
    #[serde(flatten)]
    pub meta: VlnStepMeta,
    pub image_jpeg_b64: String,
}

/// Inference reply returned on `WS /v1/vln/stream`, `POST /v1/vln/step`, and Unix IPC.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VlnStepResponse {
    pub ok: bool,
    pub session_id: String,
    pub generation: u64,
    pub step_index: u64,
    pub client_frame_mono_ms: u64,
    pub client_send_mono_ms: u64,
    pub waypoints_local: Vec<VlnWaypointSE2>,
    pub should_stop: bool,
    pub stop_confidence: f64,
    #[serde(default)]
    pub raw_tokens: Option<String>,
    #[serde(default)]
    pub apos_xy: Option<[u32; 2]>,
    #[serde(default)]
    pub opos_xy: Option<[u32; 2]>,
    pub vit_ms: f64,
    pub llm_ms: f64,
    pub server_infer_ms: f64,
    pub cache_hit_frames: u32,
    #[serde(default)]
    pub cache_miss_frames: u32,
    #[serde(default)]
    pub prompt_tokens: u32,
    #[serde(default)]
    pub generated_tokens: u32,
    #[serde(default)]
    pub error_code: Option<String>,
    #[serde(default)]
    pub error: Option<String>,
}

impl VlnStepResponse {
    pub fn error_from_meta(
        meta: &VlnStepMeta,
        error_code: impl Into<String>,
        error: impl Into<String>,
    ) -> Self {
        Self {
            ok: false,
            session_id: meta.session_id.clone(),
            generation: meta.generation,
            step_index: meta.step_index,
            client_frame_mono_ms: meta.client_frame_mono_ms,
            client_send_mono_ms: meta.client_send_mono_ms,
            waypoints_local: Vec::new(),
            should_stop: false,
            stop_confidence: 0.0,
            raw_tokens: None,
            apos_xy: None,
            opos_xy: None,
            vit_ms: 0.0,
            llm_ms: 0.0,
            server_infer_ms: 0.0,
            cache_hit_frames: 0,
            cache_miss_frames: 0,
            prompt_tokens: 0,
            generated_tokens: 0,
            error_code: Some(error_code.into()),
            error: Some(error.into()),
        }
    }

    pub fn validate_waypoints(&self) -> Result<(), String> {
        for wp in &self.waypoints_local {
            wp.validate()?;
        }
        if !self.stop_confidence.is_finite()
            || self.stop_confidence < 0.0
            || self.stop_confidence > 1.0
        {
            return Err("invalid_stop_confidence".into());
        }
        Ok(())
    }
}

/// Service health & runtime telemetry returned by `GET /health` and aggregated into `X2NaviSnapshot`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct VlnServiceStatus {
    pub endpoint: String,
    pub transport: String, // "ws" | "http" | "unix"
    pub connected: bool,
    pub backend: String, // "apxinf_cuda" | "mock"
    pub model_id: String,
    pub quant_mode: String, // "bf16" | "w8a8" | "mock"
    pub model_loaded: bool,
    #[serde(default)]
    pub power_mode: Option<String>,
    pub power_mode_warning: Option<String>,
    #[serde(default)]
    pub active_sessions: usize,
    pub active_session_id: Option<String>,
    pub step_count: u64,
    pub avg_fps: f64,
    pub last_server_infer_ms: Option<f64>,
    pub last_net_rtt_ms: Option<f64>,
    pub last_frame_age_ms: Option<f64>,
    pub dropped_frames: u64,
    pub vram_used_mb: Option<u64>,
    pub last_error: Option<String>,
}

/// Active VLN navigation progress projected into telemetry.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct VlnNavigationProgress {
    pub active: bool,
    pub dry_run: bool,
    pub state: VlnState,
    pub session_id: Option<String>,
    pub instruction: Option<String>,
    pub generation: u64,
    pub step_index: u64,
    pub should_stop: bool,
    pub stop_confidence: f64,
    #[serde(default)]
    pub waypoints_local: Vec<VlnWaypointSE2>,
    pub last_error: Option<String>,
}

/// Encode a `WS /v1/vln/stream` binary frame:
/// `[4-byte BE u32 JSON header len][UTF-8 VlnStepMeta JSON][raw JPEG bytes]`.
pub fn encode_vln_binary_frame(meta: &VlnStepMeta, image_bytes: &[u8]) -> Result<Vec<u8>, String> {
    meta.validate()?;
    if image_bytes.is_empty() {
        return Err("empty_image_payload".into());
    }
    if image_bytes.len() > VLN_MAX_IMAGE_BYTES {
        return Err(format!(
            "image_payload_too_large:{} > {}",
            image_bytes.len(),
            VLN_MAX_IMAGE_BYTES
        ));
    }
    let header = serde_json::to_vec(meta).map_err(|e| format!("encode_vln_meta:{e}"))?;
    if header.len() > VLN_MAX_HEADER_BYTES {
        return Err(format!(
            "header_too_large:{} > {}",
            header.len(),
            VLN_MAX_HEADER_BYTES
        ));
    }
    let mut out = Vec::with_capacity(4 + header.len() + image_bytes.len());
    out.extend_from_slice(&(header.len() as u32).to_be_bytes());
    out.extend_from_slice(&header);
    out.extend_from_slice(image_bytes);
    Ok(out)
}

/// Decode a `WS /v1/vln/stream` binary frame and enforce payload size bounds.
pub fn decode_vln_binary_frame(
    frame: &[u8],
    max_image_bytes: usize,
) -> Result<(VlnStepMeta, &[u8]), String> {
    if frame.len() < 4 {
        return Err("binary_frame_truncated_len".into());
    }
    let header_len = u32::from_be_bytes([frame[0], frame[1], frame[2], frame[3]]) as usize;
    if header_len == 0 || header_len > VLN_MAX_HEADER_BYTES {
        return Err(format!("invalid_header_len:{header_len}"));
    }
    if frame.len() < 4 + header_len {
        return Err("binary_frame_truncated_header".into());
    }
    let header_slice = &frame[4..4 + header_len];
    let image_slice = &frame[4 + header_len..];
    if image_slice.is_empty() {
        return Err("empty_image_payload".into());
    }
    let cap = max_image_bytes.min(VLN_MAX_IMAGE_BYTES * 4);
    if image_slice.len() > cap {
        return Err(format!(
            "image_payload_too_large:{} > {}",
            image_slice.len(),
            cap
        ));
    }
    let meta: VlnStepMeta =
        serde_json::from_slice(header_slice).map_err(|e| format!("invalid_vln_meta_json:{e}"))?;
    meta.validate()?;
    Ok((meta, image_slice))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary_frame_roundtrip_and_bounds() {
        let meta = VlnStepMeta {
            session_id: "sess-001".into(),
            generation: 7,
            step_index: 42,
            client_frame_mono_ms: 123_456,
            client_send_mono_ms: 123_460,
            odom_pose: Some(MapWorldPose {
                x_m: 1.25,
                y_m: -0.5,
                z_m: 0.0,
                yaw_rad: 0.3,
            }),
            image_width: 448,
            image_height: 256,
        };
        let jpeg = vec![0xFF, 0xD8, 0xFF, 0xD9];
        let encoded = encode_vln_binary_frame(&meta, &jpeg).unwrap();
        let (dec_meta, dec_jpeg) = decode_vln_binary_frame(&encoded, VLN_MAX_IMAGE_BYTES).unwrap();
        assert_eq!(dec_meta.session_id, "sess-001");
        assert_eq!(dec_meta.generation, 7);
        assert_eq!(dec_meta.step_index, 42);
        assert_eq!(dec_meta.client_frame_mono_ms, 123_456);
        assert_eq!(dec_meta.client_send_mono_ms, 123_460);
        assert_eq!(dec_jpeg, jpeg.as_slice());

        // Reject oversized frame on decode
        let err = decode_vln_binary_frame(&encoded, 2).unwrap_err();
        assert!(err.contains("image_payload_too_large"), "got {err}");

        // Reject truncated frame
        assert!(decode_vln_binary_frame(&encoded[..3], VLN_MAX_IMAGE_BYTES).is_err());
    }

    #[test]
    fn waypoint_and_session_validation() {
        assert!(VlnWaypointSE2 {
            x_m: 0.5,
            y_m: -0.1,
            yaw_rad: 0.2,
        }
        .validate()
        .is_ok());
        assert!(VlnWaypointSE2 {
            x_m: f64::NAN,
            y_m: 0.0,
            yaw_rad: 0.0,
        }
        .validate()
        .is_err());
        assert!(VlnWaypointSE2 {
            x_m: 50.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        }
        .validate()
        .is_err());

        let req = VlnSessionCreateRequest {
            request_id: "req-1".into(),
            session_id: "sess-1".into(),
            generation: 1,
            instruction: "Walk to the sofa".into(),
            idle_ttl_s: 60,
            camera_id: "front_center".into(),
            embodiment: None,
        };
        assert!(req.validate().is_ok());

        let mut bad = req.clone();
        bad.session_id = "../escape".into();
        assert!(bad.validate().is_err());
    }
}

use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const FRAME_MAGIC: [u8; 4] = *b"EDVF";
pub const FRAME_VERSION: u8 = 1;
pub const FRAME_HEADER_LEN: usize = 32;

/// Force keep frame and bypass gateway static MSE + pose deduplication.
pub const FLAG_FORCE_KEYFRAME: u32 = 0x01;
/// Mark frame as action-end tail frame: bypass deduplication and immediately flush microbatch.
pub const FLAG_ACTION_END_FRAME: u32 = 0x02;

/// Logical camera IDs packed into the EDVF `cam_id: u16` field.
pub const CAM_ID_T_MOSAIC_3CAM: u16 = 0;
pub const CAM_ID_HEAD_FRONT: u16 = 1;
pub const CAM_ID_HEAD_RGBD: u16 = 2;
pub const CAM_ID_WRIST_LEFT: u16 = 3;
pub const CAM_ID_WRIST_RIGHT: u16 = 4;
pub const CAM_ID_INSPECT_HD: u16 = 10;

/// Pack a 32-byte little-endian `EDVF` header immediately followed by raw JPEG bytes.
#[allow(clippy::too_many_arguments)]
pub fn pack_edvf(
    profile: u8,
    cam_id: u16,
    ts_ms: u64,
    pose_x: f32,
    pose_y: f32,
    pose_yaw_deg: f32,
    flags: u32,
    jpeg_bytes: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(FRAME_HEADER_LEN + jpeg_bytes.len());
    out.extend_from_slice(&FRAME_MAGIC);
    out.push(FRAME_VERSION);
    out.push(profile.min(2));
    out.extend_from_slice(&cam_id.to_le_bytes());
    out.extend_from_slice(&ts_ms.to_le_bytes());
    out.extend_from_slice(&pose_x.to_le_bytes());
    out.extend_from_slice(&pose_y.to_le_bytes());
    out.extend_from_slice(&pose_yaw_deg.to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(jpeg_bytes);
    out
}

#[derive(Clone, Debug, PartialEq)]
pub struct ParsedEdvfHeader {
    pub version: u8,
    pub profile: u8,
    pub cam_id: u16,
    pub ts_ms: u64,
    pub pose_x: f32,
    pub pose_y: f32,
    pub pose_yaw_deg: f32,
    pub flags: u32,
}

pub fn parse_edvf_header(pkt: &[u8]) -> Result<(ParsedEdvfHeader, &[u8]), String> {
    if pkt.len() < FRAME_HEADER_LEN + 2 {
        return Err("edvf_packet_too_short".into());
    }
    if pkt[0..4] != FRAME_MAGIC {
        return Err("edvf_bad_magic".into());
    }
    let version = pkt[4];
    if version != FRAME_VERSION {
        return Err(format!("edvf_bad_version:{version}"));
    }
    let profile = pkt[5];
    let cam_id = u16::from_le_bytes([pkt[6], pkt[7]]);
    let ts_ms = u64::from_le_bytes(pkt[8..16].try_into().unwrap());
    let pose_x = f32::from_le_bytes(pkt[16..20].try_into().unwrap());
    let pose_y = f32::from_le_bytes(pkt[20..24].try_into().unwrap());
    let pose_yaw_deg = f32::from_le_bytes(pkt[24..28].try_into().unwrap());
    let flags = u32::from_le_bytes(pkt[28..32].try_into().unwrap());
    let jpeg = &pkt[32..];
    if jpeg.len() < 2 || jpeg[0] != 0xFF || jpeg[1] != 0xD8 {
        return Err("edvf_payload_not_jpeg".into());
    }
    Ok((
        ParsedEdvfHeader {
            version,
            profile,
            cam_id,
            ts_ms,
            pose_x,
            pose_y,
            pose_yaw_deg,
            flags,
        },
        jpeg,
    ))
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum ClientEvent {
    #[serde(rename = "task.start")]
    TaskStart {
        session_id: String,
        robot_id: String,
        goal: String,
        #[serde(skip_serializing_if = "Option::is_none")]
        tools: Option<Vec<Value>>,
        watch_while_acting: bool,
        evict_previous: bool,
        reasoning_effort: String,
        resolution_profile: String,
    },
    #[serde(rename = "tool.result")]
    ToolResult {
        call_id: String,
        ok: bool,
        result: Value,
        telemetry: Value,
        request_decision: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        reasoning_effort: Option<String>,
    },
    #[serde(rename = "task.steer")]
    TaskSteer {
        text: String,
        preempt: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        reasoning_effort: Option<String>,
    },
    #[serde(rename = "session.abort")]
    SessionAbort { reason: String },
    #[serde(rename = "ping")]
    Ping { ts_ms: u64 },
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct StepMetrics {
    #[serde(default)]
    pub warm_ms: Option<f64>,
    #[serde(default)]
    pub ttft_ms: Option<f64>,
    #[serde(default)]
    pub total_ms: Option<f64>,
    #[serde(default)]
    pub prompt_tokens: Option<u64>,
    #[serde(default)]
    pub cached_tokens: Option<u64>,
    #[serde(default)]
    pub completion_tokens: Option<u64>,
    #[serde(default)]
    pub cache_hit_pct: Option<f64>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(tag = "type")]
pub enum ServerEvent {
    #[serde(rename = "session.ready")]
    SessionReady {
        session_id: String,
        #[serde(default = "default_epoch")]
        epoch_id: u32,
        #[serde(default)]
        resolution_profile: String,
        #[serde(default = "default_token_wm")]
        epoch_token_watermark: u64,
        #[serde(default = "default_step_wm")]
        epoch_step_watermark: u32,
        #[serde(default = "default_frame_wm")]
        epoch_frame_watermark: u32,
        #[serde(default)]
        watch_while_acting: bool,
        #[serde(default)]
        tools_count: usize,
    },
    #[serde(rename = "tool.call")]
    ToolCall {
        call_id: String,
        #[serde(default)]
        step: usize,
        name: String,
        #[serde(default)]
        arguments: Value,
        #[serde(default)]
        reasoning_effort: String,
        #[serde(default)]
        syntax: String,
        #[serde(default)]
        metrics: Option<StepMetrics>,
    },
    #[serde(rename = "watch.alert")]
    WatchAlert {
        #[serde(default)]
        step: usize,
        #[serde(default)]
        action: String, // "preempt_tool" | "advisory"
        #[serde(default)]
        call_id: Option<String>,
        #[serde(default)]
        name: Option<String>,
        #[serde(default)]
        arguments: Option<Value>,
        #[serde(default)]
        message: String,
        #[serde(default)]
        metrics: Option<StepMetrics>,
    },
    #[serde(rename = "task.completed")]
    TaskCompleted {
        #[serde(default)]
        session_id: String,
        #[serde(default)]
        step: usize,
        #[serde(default)]
        call_id: String,
        #[serde(default)]
        summary: String,
        #[serde(default)]
        metrics: Option<StepMetrics>,
    },
    #[serde(rename = "epoch.rolled")]
    EpochRolled {
        #[serde(default)]
        session_id: String,
        #[serde(default)]
        old_epoch_id: u32,
        #[serde(default)]
        new_epoch_id: u32,
        #[serde(default)]
        summary: String,
        #[serde(default)]
        cleaned_frames: u32,
    },
    #[serde(rename = "pong")]
    Pong { ts_ms: u64 },
    #[serde(rename = "error")]
    Error {
        code: String,
        #[serde(default)]
        message: String,
        #[serde(default = "default_true")]
        recoverable: bool,
    },
}

fn default_epoch() -> u32 {
    1
}
fn default_token_wm() -> u64 {
    20_000
}
fn default_step_wm() -> u32 {
    25
}
fn default_frame_wm() -> u32 {
    50
}
fn default_true() -> bool {
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn edvf_pack_and_parse_exact_little_endian_layout() {
        let jpeg = [0xFFu8, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0xFF, 0xD9];
        let pkt = pack_edvf(
            1,
            CAM_ID_T_MOSAIC_3CAM,
            1_798_524_598_123,
            1.25,
            -0.5,
            -45.0,
            FLAG_FORCE_KEYFRAME | FLAG_ACTION_END_FRAME,
            &jpeg,
        );
        assert_eq!(pkt.len(), 32 + jpeg.len());
        assert_eq!(&pkt[0..4], b"EDVF");
        assert_eq!(pkt[4], 1);
        assert_eq!(pkt[5], 1);
        let (hdr, payload) = parse_edvf_header(&pkt).expect("valid EDVF");
        assert_eq!(hdr.version, 1);
        assert_eq!(hdr.profile, 1);
        assert_eq!(hdr.cam_id, 0);
        assert_eq!(hdr.ts_ms, 1_798_524_598_123);
        assert!((hdr.pose_x - 1.25).abs() < 1e-6);
        assert!((hdr.pose_y + 0.5).abs() < 1e-6);
        assert!((hdr.pose_yaw_deg + 45.0).abs() < 1e-6);
        assert_eq!(hdr.flags, 0x03);
        assert_eq!(payload, &jpeg);
    }

    #[test]
    fn server_events_deserialize_from_gateway_schema() {
        let ready: ServerEvent = serde_json::from_value(json!({
            "type": "session.ready",
            "session_id": "x2-001",
            "epoch_id": 1,
            "resolution_profile": "default",
            "epoch_token_watermark": 20000,
            "epoch_step_watermark": 25,
            "epoch_frame_watermark": 50,
            "watch_while_acting": true,
            "tools_count": 29
        }))
        .unwrap();
        assert!(matches!(ready, ServerEvent::SessionReady { tools_count: 29, .. }));

        let tc: ServerEvent = serde_json::from_value(json!({
            "type": "tool.call",
            "call_id": "call_e1_s002",
            "step": 2,
            "name": "x2_approach_target",
            "arguments": { "target_base": [0.8, 0.1, 0.3], "standoff_x_m": 0.46 },
            "reasoning_effort": "off",
            "syntax": "pythonic",
            "metrics": { "warm_ms": 180.5, "ttft_ms": 230.0, "total_ms": 380.2, "cache_hit_pct": 91.4 }
        }))
        .unwrap();
        assert!(matches!(tc, ServerEvent::ToolCall { step: 2, .. }));
    }
}

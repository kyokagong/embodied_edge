//! Read-only motion capture contract. No robot targets or actuator messages.
use serde::{Deserialize, Serialize};

pub const FRAME_SCHEMA: &str = "embodied.mocap.frame/v1";
pub const STATE_SCHEMA: &str = "embodied.mocap.state/v1";
pub const WIRE_SCHEMA: &str = "embodied.mocap.transport/v1";
pub const LEGACY_PRODUCER: &str = "xrobotoolkit-unity/cdc53166-legacy";
pub const FRAME_PROFILE: &str = "pico-raw-unverified/v1";

/// JSON timestamps and sequences deliberately remain decimal strings.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct PoseSample {
    pub position_m: [f64; 3],
    pub quaternion_xyzw: [f64; 4],
    pub source_timestamp_ns: Option<String>,
    pub clock_kind: String,
    pub tracking_status: String,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct ControllerSample {
    pub pose: PoseSample,
    pub grip: Option<f64>,
    pub trigger: Option<f64>,
    pub joystick: Option<[f64; 2]>,
    pub buttons: serde_json::Value,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct BodySample {
    pub joints: Vec<PoseSample>,
    pub source_timestamp_ns: Option<String>,
    pub clock_kind: String,
}
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind {
    Native,
    Replay,
    Synthetic,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MocapFrame {
    pub schema: String,
    pub source_kind: SourceKind,
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    pub packet_sequence: String,
    pub capture_monotonic_ns: String,
    pub source_timestamp_ns: Option<String>,
    pub producer_schema: String,
    pub frame_profile_id: String,
    pub head: Option<PoseSample>,
    pub left_controller: Option<ControllerSample>,
    pub right_controller: Option<ControllerSample>,
    pub body: Option<BodySample>,
    pub reasons: Vec<String>,
}
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct MocapCounters {
    pub accepted: String,
    pub rejected: String,
    pub duplicates: String,
    pub sequence_gaps: String,
    pub callback_overflow: String,
    pub recording_errors: String,
}
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct MocapState {
    pub schema: String,
    pub source_kind: Option<SourceKind>,
    pub connected: bool,
    pub streaming: bool,
    pub data_ready: bool,
    pub native_data_ready: bool,
    pub teleop_available: bool,
    pub reasons: Vec<String>,
    pub receive_age_ms: Option<u64>,
    pub frame: Option<MocapFrame>,
    pub counters: MocapCounters,
    pub recording: serde_json::Value,
}

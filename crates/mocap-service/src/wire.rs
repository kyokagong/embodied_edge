use serde::{Deserialize, Serialize};
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RawPacket {
    pub device_id: String,
    pub packet_sequence: String,
    pub capture_monotonic_ns: String,
    pub raw_json: String,
}
use edge_core::mocap::{SourceKind, FRAME_PROFILE, LEGACY_PRODUCER, WIRE_SCHEMA};
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Hello {
    pub schema: String,
    pub token: String,
    pub source_id: String,
    pub device_id: String,
    pub stream_id: String,
    pub source_kind: SourceKind,
    pub producer_schema: String,
    pub frame_profile_id: String,
}
impl Hello {
    pub fn new(
        token: String,
        source_id: String,
        device_id: String,
        stream_id: String,
        source_kind: SourceKind,
    ) -> Self {
        Self {
            schema: WIRE_SCHEMA.into(),
            token,
            source_id,
            device_id,
            stream_id,
            source_kind,
            producer_schema: LEGACY_PRODUCER.into(),
            frame_profile_id: FRAME_PROFILE.into(),
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Message {
    Packet { packet: RawPacket },
    SourceEvent { reason: String, overflow: String },
    TimeProbe { nonce: String },
    Goodbye,
}

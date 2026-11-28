//! Adapter from the existing pinned DeviceState C ABI to the canonical v2 publisher.
//! This never upgrades legacy data or invents tracking, timestamps, deadman or calibration.
use crate::{
    parse::strict_json,
    v2::Config,
    verified::{Frame, MAX_SDK_JSON_BYTES},
};

/// Decode owned callback data after the existing callback copied its fixed arrays.
/// The receiver still checks calibration, monotonic samples, freshness and coordinate conversion.
pub fn canonical_callback_frame(
    config: &Config,
    callback_device: &str,
    raw: &str,
) -> Result<Frame, String> {
    if !config.native_enabled
        || config.calibration_status != "verified"
        || !config.producer_verified
        || !config.clock_verified
    {
        return Err("native_v2_profile_not_verified".into());
    }
    let payload = strict_json(raw, MAX_SDK_JSON_BYTES)?;
    // Official PC Service preserves the Unity Tracking envelope. Only unwrap an
    // already-canonical v2 frame; legacy Head/Body objects still fail decoding.
    let payload = if payload.get("functionName").is_some() {
        if payload["functionName"] != "Tracking" {
            return Err("sdk_payload_is_not_canonical_v2".into());
        }
        match payload.get("value") {
            Some(serde_json::Value::String(inner)) => strict_json(inner, MAX_SDK_JSON_BYTES)?,
            Some(serde_json::Value::Object(inner)) => serde_json::Value::Object(inner.clone()),
            _ => return Err("sdk_payload_is_not_canonical_v2".into()),
        }
    } else {
        payload
    };
    let f: Frame =
        serde_json::from_value(payload).map_err(|_| "sdk_payload_is_not_canonical_v2")?;
    if f.schema != edge_core::mocap_v2::FRAME_SCHEMA
        || f.profile != config.profile
        || f.producer != config.producer
        || f.source_id != config.source_id
        || f.device_id != config.device_id
        || callback_device != f.device_id
        || f.stream_id.is_empty()
        || f.stream_id.len() > 128
    {
        return Err("sdk_v2_identity_or_profile_mismatch".into());
    }
    Ok(f)
}

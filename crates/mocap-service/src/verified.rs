//! Strict v2 decoder for an already authenticated, receiver-bound stream.
//! Legacy SDK JSON is deliberately not upgraded to verified data here.
pub use edge_core::mocap_v2::{
    Calibration, Frame, JointCalibration, SourceBinding, VerifiedFivePoints, Verifier,
};
/// PXREADevStateJson.stateJson is 16352 bytes including its trailing NUL.
pub const MAX_SDK_JSON_BYTES: usize = 16351;

pub fn decode_frame(json: &[u8]) -> Result<Frame, String> {
    if json.is_empty() || json.len() > MAX_SDK_JSON_BYTES || json.contains(&0) {
        return Err("v2_payload_empty_oversized_or_nul".into());
    }
    serde_json::from_slice(json).map_err(|e| format!("invalid_mocap_v2: {e}"))
}
/// `now_receiver_ns` and clock bounds must originate from the receiver monotonic clock.
pub fn decode_and_verify(
    verifier: &mut Verifier,
    json: &[u8],
    now_receiver_ns: u64,
) -> Result<VerifiedFivePoints, String> {
    verifier.verify(&decode_frame(json)?, now_receiver_ns)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_decoder_never_promotes_legacy_json() {
        for bad in [
            b"{}".as_slice(),
            b"{\"schema\":\"embodied.mocap.frame/v1\"}",
            b"\0",
            b"",
        ] {
            assert!(decode_frame(bad).is_err());
        }
        assert!(decode_frame(&vec![b' '; MAX_SDK_JSON_BYTES + 1]).is_err());
    }
}

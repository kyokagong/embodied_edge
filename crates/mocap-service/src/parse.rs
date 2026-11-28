//! Parser pinned to Unity cdc53166; unverified fields stay in RawPacket only.
use crate::wire::RawPacket;
use edge_core::mocap::*;
use serde::de::{self, MapAccess, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer};
use serde_json::{Map, Value};
use std::fmt;
pub const MAX_RAW_BYTES: usize = 16_351;
pub struct ParseIdentity {
    pub source_kind: SourceKind,
    pub source_id: String,
    pub stream_id: String,
}

struct Strict(Value);
impl<'de> Deserialize<'de> for Strict {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = Strict;
            fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
                f.write_str("bounded JSON without duplicate keys")
            }
            fn visit_bool<E: de::Error>(self, v: bool) -> Result<Strict, E> {
                Ok(Strict(Value::Bool(v)))
            }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Strict, E> {
                Ok(Strict(v.into()))
            }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Strict, E> {
                Ok(Strict(v.into()))
            }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Strict, E> {
                serde_json::Number::from_f64(v)
                    .map(|n| Strict(n.into()))
                    .ok_or_else(|| E::custom("nonfinite"))
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Strict, E> {
                Ok(Strict(v.into()))
            }
            fn visit_string<E: de::Error>(self, v: String) -> Result<Strict, E> {
                Ok(Strict(v.into()))
            }
            fn visit_unit<E: de::Error>(self) -> Result<Strict, E> {
                Ok(Strict(Value::Null))
            }
            fn visit_none<E: de::Error>(self) -> Result<Strict, E> {
                Ok(Strict(Value::Null))
            }
            fn visit_seq<A: SeqAccess<'de>>(self, mut a: A) -> Result<Strict, A::Error> {
                let mut v = Vec::new();
                while let Some(x) = a.next_element::<Strict>()? {
                    v.push(x.0);
                }
                Ok(Strict(v.into()))
            }
            fn visit_map<A: MapAccess<'de>>(self, mut a: A) -> Result<Strict, A::Error> {
                let mut m = Map::new();
                while let Some(k) = a.next_key::<String>()? {
                    if m.contains_key(&k) {
                        return Err(de::Error::custom("duplicate_json_key"));
                    }
                    m.insert(k, a.next_value::<Strict>()?.0);
                }
                Ok(Strict(m.into()))
            }
        }
        d.deserialize_any(V)
    }
}
pub fn strict_json(raw: &str, limit: usize) -> Result<Value, String> {
    if raw.len() > limit {
        return Err("message_too_large".into());
    }
    let Strict(v) =
        serde_json::from_str::<Strict>(raw).map_err(|_| "invalid_or_duplicate_json".to_string())?;
    fn depth(v: &Value, n: usize) -> bool {
        n <= 32
            && match v {
                Value::Array(a) => a.iter().all(|x| depth(x, n + 1)),
                Value::Object(m) => m.values().all(|x| depth(x, n + 1)),
                _ => true,
            }
    }
    if !depth(&v, 0) {
        return Err("json_depth_exceeded".into());
    }
    Ok(v)
}
pub fn decimal(v: &str) -> Result<u64, String> {
    if v.is_empty()
        || v.len() > 20
        || !v.bytes().all(|x| x.is_ascii_digit())
        || (v.len() > 1 && v.starts_with('0'))
    {
        return Err("invalid_decimal_u64".into());
    }
    v.parse().map_err(|_| "invalid_decimal_u64".into())
}
pub fn timestamp(v: Option<&Value>) -> Result<Option<String>, String> {
    match v {
        None => Ok(None),
        Some(Value::String(s)) => {
            decimal(s)?;
            Ok(Some(s.clone()))
        }
        Some(Value::Number(n)) => n
            .as_u64()
            .map(|x| Some(x.to_string()))
            .ok_or_else(|| "invalid_source_timestamp".into()),
        _ => Err("invalid_source_timestamp".into()),
    }
}
fn pose(v: &Value, key: &str, t: Option<&Value>) -> Result<PoseSample, String> {
    let s = v.get(key).and_then(Value::as_str).ok_or("missing_pose")?;
    if s.len() > 512 {
        return Err("pose_too_long".into());
    }
    let p = s
        .split(',')
        .map(|x| {
            x.trim()
                .parse::<f64>()
                .map_err(|_| "invalid_pose_number".to_string())
        })
        .collect::<Result<Vec<_>, _>>()?;
    if p.len() != 7 || p.iter().any(|x| !x.is_finite()) {
        return Err("invalid_pose_dimensions_or_number".into());
    }
    let norm = p[3..].iter().map(|x| x * x).sum::<f64>().sqrt();
    if (norm - 1.).abs() > 0.01 {
        return Err("invalid_quaternion_norm".into());
    }
    Ok(PoseSample {
        position_m: [p[0], p[1], p[2]],
        quaternion_xyzw: [p[3], p[4], p[5], p[6]],
        source_timestamp_ns: timestamp(t)?,
        clock_kind: "unverified_source".into(),
        tracking_status: "unknown".into(),
    })
}
fn axis(v: &Value, key: &str, lo: f64, hi: f64) -> Result<Option<f64>, String> {
    match v.get(key) {
        None => Ok(None),
        Some(n) => {
            let x = n.as_f64().ok_or("invalid_axis_type")?;
            if !x.is_finite() || x < lo || x > hi {
                return Err("axis_out_of_range".into());
            }
            Ok(Some(x))
        }
    }
}
fn controller(v: &Value) -> Result<ControllerSample, String> {
    let pose = pose(v, "pose", None)?;
    let grip = axis(v, "grip", 0., 1.)?;
    let trigger = axis(v, "trigger", 0., 1.)?;
    let x = axis(v, "axisX", -1., 1.)?;
    let y = axis(v, "axisY", -1., 1.)?;
    let joystick = match (x, y) {
        (Some(x), Some(y)) => Some([x, y]),
        (None, None) => None,
        _ => return Err("incomplete_joystick".into()),
    };
    let mut buttons = Map::new();
    for key in [
        "axisClick",
        "primaryButton",
        "secondaryButton",
        "menuButton",
    ] {
        if let Some(b) = v.get(key) {
            if !b.is_boolean() {
                return Err("invalid_button_type".into());
            }
            buttons.insert(key.into(), b.clone());
        }
    }
    Ok(ControllerSample {
        pose,
        grip,
        trigger,
        joystick,
        buttons: buttons.into(),
    })
}
pub fn parse_packet(packet: &RawPacket, id: &ParseIdentity) -> Result<MocapFrame, String> {
    parse_packet_with_focus(packet, id).map(|(frame, _)| frame)
}

pub(crate) fn parse_packet_with_focus(
    packet: &RawPacket,
    id: &ParseIdentity,
) -> Result<(MocapFrame, Option<bool>), String> {
    decimal(&packet.packet_sequence)?;
    decimal(&packet.capture_monotonic_ns)?;
    let outer = strict_json(&packet.raw_json, MAX_RAW_BYTES)?;
    if outer.get("functionName").and_then(Value::as_str) != Some("Tracking") {
        return Err("unknown_sdk_function".into());
    }
    let inner = match outer.get("value") {
        Some(Value::String(s)) => strict_json(s, MAX_RAW_BYTES)?,
        Some(Value::Object(m)) => Value::Object(m.clone()),
        _ => return Err("invalid_sdk_value".into()),
    };
    let head = inner
        .get("Head")
        .map(|v| pose(v, "pose", None))
        .transpose()?;
    let left_controller = inner
        .get("Controller")
        .and_then(|v| v.get("left"))
        .map(controller)
        .transpose()?;
    let right_controller = inner
        .get("Controller")
        .and_then(|v| v.get("right"))
        .map(controller)
        .transpose()?;
    if inner.get("Controller").is_some_and(|v| !v.is_object()) {
        return Err("invalid_controller".into());
    }
    let body = inner
        .get("Body")
        .map(|v| -> Result<BodySample, String> {
            let a = v
                .get("joints")
                .and_then(Value::as_array)
                .ok_or("invalid_body")?;
            if a.len() != 24 {
                return Err("body_requires_24_joints".into());
            }
            let joints = a
                .iter()
                .map(|v| pose(v, "p", v.get("t")))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(BodySample {
                joints,
                source_timestamp_ns: None,
                clock_kind: "unverified_source".into(),
            })
        })
        .transpose()?;
    let mut reasons = vec![
        "legacy_missing_component_evidence".into(),
        "profile_unverified".into(),
        "calibration_unconfirmed".into(),
        "source_clock_unverified".into(),
    ];
    if head.is_none() {
        reasons.push("head_missing".into())
    }
    if left_controller.is_none() {
        reasons.push("left_controller_missing".into())
    }
    if right_controller.is_none() {
        reasons.push("right_controller_missing".into())
    }
    if body.is_none() {
        reasons.push("body_missing".into())
    }
    let focus = inner["appState"]["focus"].as_bool();
    Ok((MocapFrame {
        schema: FRAME_SCHEMA.into(),
        source_kind: id.source_kind,
        source_id: id.source_id.clone(),
        device_id: packet.device_id.clone(),
        stream_id: id.stream_id.clone(),
        packet_sequence: packet.packet_sequence.clone(),
        capture_monotonic_ns: packet.capture_monotonic_ns.clone(),
        source_timestamp_ns: timestamp(inner.get("timeStampNs"))?,
        producer_schema: LEGACY_PRODUCER.into(),
        frame_profile_id: FRAME_PROFILE.into(),
        head,
        left_controller,
        right_controller,
        body,
        reasons,
    }, focus))
}

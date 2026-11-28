//! Versioned HTTP control data. No vendor SDK, device writer, or runtime wire types.
use crate::capability::Capability;
use serde::{de, Deserialize, Deserializer, Serialize, Serializer};

/// JSON sequences are decimal strings so browser clients preserve all 64 bits.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Sequence(pub u64);
impl Serialize for Sequence {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.0.to_string())
    }
}
impl<'de> Deserialize<'de> for Sequence {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let value = String::deserialize(deserializer)?;
        if value.is_empty() || value.len() > 20 || !value.bytes().all(|c| c.is_ascii_digit()) {
            return Err(de::Error::custom("sequence must be a decimal u64 string"));
        }
        value.parse().map(Self).map_err(de::Error::custom)
    }
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum InputSource {
    Simulator,
    BrowserGamepad,
    LinuxGamepad,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct NormalizedInput {
    pub source: InputSource,
    pub axes: [f64; 4],
    pub buttons: Vec<bool>,
    pub connected: bool,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SessionRequest {
    pub client_id: String,
    pub sequence: Sequence,
    /// MC requires a real sample; policy accepts only an explicit human heartbeat.
    #[serde(default)]
    pub input: Option<NormalizedInput>,
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct InputRequest {
    pub client_id: String,
    pub sequence: Sequence,
    pub input: NormalizedInput,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Command {
    NamedAction {
        action_id: String,
        #[serde(default)]
        clip_id: Option<String>,
    },
    ProtectiveStop,
    Release,
    CancelTask,
    EmergencyStop,
}
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CommandRequest {
    pub request_id: String,
    pub client_id: String,
    pub command: Command,
}
#[derive(Clone, Debug, Serialize)]
pub struct Identity {
    pub schema: &'static str,
    pub robot_id: String,
    pub robot_family: &'static str,
    pub controller: &'static str,
}
#[derive(Clone, Debug, Serialize)]
pub struct SessionStatus {
    pub schema: &'static str,
    pub robot_id: String,
    pub active: bool,
    pub authorized: bool,
    pub timeout_ms: u32,
    pub input_sequence: Option<Sequence>,
    pub input_age_ms: Option<f64>,
}
#[derive(Clone, Debug, Serialize)]
pub struct RobotStatus {
    pub schema: &'static str,
    pub robot_id: String,
    pub controller: &'static str,
    pub phase: String,
    pub platform_motion_authorized: bool,
    /// An adapter may not know physical actuator mode. It must not infer disarmed.
    pub hardware_mode: Option<String>,
    pub hardware_connected: bool,
    pub feedback_age_ms: Option<f64>,
    pub fault: Option<String>,
    pub control: SessionStatus,
}
#[derive(Clone, Debug, Serialize)]
pub struct CapabilityCatalog {
    pub schema: &'static str,
    pub robot_id: String,
    pub capabilities: Vec<Capability>,
}
#[derive(Clone, Debug, Serialize)]
pub struct ActionDescriptor {
    pub action_id: String,
    pub capability: &'static str,
    pub requires_clip: bool,
    pub supervised: bool,
}
#[derive(Clone, Debug, Serialize)]
pub struct ActionCatalog {
    pub schema: &'static str,
    pub robot_id: String,
    pub actions: Vec<ActionDescriptor>,
}
#[derive(Clone, Debug, Serialize)]
pub struct Receipt {
    pub schema: &'static str,
    pub robot_id: String,
    pub accepted: bool,
    pub request_id: Option<String>,
    pub accepted_sequence: Option<Sequence>,
    pub duplicate: bool,
    /// Acceptance is not physical completion. Observe /state for phase/feedback.
    pub physical_completion: &'static str,
}
#[derive(Clone, Copy, Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ErrorCode {
    UnknownRobot,
    InvalidRequest,
    Forbidden,
    UnsupportedCapability,
    ControlConflict,
    StaleInput,
    PreconditionFailed,
    Unavailable,
    NotFound,
    MethodNotAllowed,
}
#[derive(Clone, Debug, Serialize)]
pub struct ErrorDetail {
    pub code: ErrorCode,
    pub message: String,
}
#[derive(Clone, Debug, Serialize)]
pub struct ApiError {
    pub schema: &'static str,
    pub ok: bool,
    pub error: ErrorDetail,
}

pub fn valid_robot_id(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 64
        && value
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_'))
}
pub fn valid_client_id(value: &str) -> bool {
    !value.is_empty() && value.len() <= 80 && !value.chars().any(char::is_control)
}

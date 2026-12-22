use serde::{Deserialize, Serialize};
use serde_json::Value;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct EnvFact {
    pub entity_id: String,
    pub category: String, // "landmark" | "item_inventory" | "obstacle" | "spatial_state"
    pub name: String,
    pub data: Value,
    pub updated_ms: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PersonProfile {
    pub person_id: String,
    pub display_name: String,
    pub role: String,
    pub data: Value,
    pub updated_ms: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JudgerView {
    pub slam_snapshot: Value,
    pub active_task: Option<Value>,
    pub recent_turns: Vec<Value>,
}

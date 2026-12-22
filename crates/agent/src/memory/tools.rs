use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Mutex as StdMutex;

pub fn dispatch_memory_tool(
    name: &str,
    args: &Value,
    env_facts: &StdMutex<BTreeMap<String, (String, String, Value, u64)>>,
    persons: &StdMutex<BTreeMap<String, (String, String, Value, u64)>>,
) -> Value {
    match name {
        "memory_get_item_fact" => {
            let key = args["item_name_or_id"]
                .as_str()
                .or_else(|| args["item"].as_str())
                .unwrap_or_default()
                .to_lowercase();
            let map = env_facts.lock().unwrap();
            let items: Vec<Value> = map
                .iter()
                .filter(|(id, (cat, nm, _, _))| {
                    cat == "item_inventory"
                        && (key.is_empty()
                            || nm.to_lowercase().contains(&key)
                            || id.to_lowercase().contains(&key))
                })
                .take(5)
                .map(|(id, (cat, nm, data, ts))| {
                    json!({ "entity_id": id, "category": cat, "name": nm, "data": data, "updated_ms": ts })
                })
                .collect();
            json!({ "ok": true, "items": items })
        }
        "memory_get_person" => {
            let key = args["person_ref"]
                .as_str()
                .or_else(|| args["name"].as_str())
                .unwrap_or_default()
                .to_lowercase();
            let map = persons.lock().unwrap();
            let out: Vec<Value> = map
                .iter()
                .filter(|(id, (nm, role, _, _))| {
                    key.is_empty()
                        || nm.to_lowercase().contains(&key)
                        || role.to_lowercase().contains(&key)
                        || id.to_lowercase().contains(&key)
                })
                .take(3)
                .map(|(id, (nm, role, data, ts))| {
                    json!({ "person_id": id, "display_name": nm, "role": role, "data": data, "updated_ms": ts })
                })
                .collect();
            json!({ "ok": true, "persons": out })
        }
        "memory_search" => {
            let q = args["query"].as_str().unwrap_or_default().to_lowercase();
            let map = env_facts.lock().unwrap();
            let facts: Vec<Value> = map
                .iter()
                .filter(|(id, (cat, nm, data, _))| {
                    q.is_empty()
                        || id.to_lowercase().contains(&q)
                        || cat.to_lowercase().contains(&q)
                        || nm.to_lowercase().contains(&q)
                        || data.to_string().to_lowercase().contains(&q)
                })
                .take(8)
                .map(|(id, (cat, nm, data, ts))| {
                    json!({ "entity_id": id, "category": cat, "name": nm, "data": data, "updated_ms": ts })
                })
                .collect();
            json!({ "ok": true, "facts": facts })
        }
        _ => json!({ "ok": false, "error": format!("unknown_memory_tool:{name}") }),
    }
}

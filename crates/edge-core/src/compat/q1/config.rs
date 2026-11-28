use serde_json::Value;
pub fn validate_ros(config: &Value) -> Result<(), String> {
    if !config.is_object() {
        return Err("Configuration must be a JSON object".into());
    }
    let empty = serde_json::json!({});
    let ros = config.get("ros2").unwrap_or(&empty);
    if !ros.is_object() {
        return Err("ros2 configuration must be an object".into());
    }
    let source = ros
        .get("source_name")
        .map_or(Some("edge_q1"), Value::as_str)
        .ok_or("source_name must be a string")?;
    let valid_source = source == "edge_q1"
        || source.strip_prefix("edge_q1_").is_some_and(|suffix| {
            suffix.split('_').all(|segment| {
                !segment.is_empty() && segment.bytes().all(|c| c.is_ascii_alphanumeric())
            })
        });
    if !valid_source {
        return Err("Use a unique edge_q1 source prefix".into());
    }
    let priority = ros
        .get("priority")
        .map_or(Some(30), Value::as_u64)
        .ok_or("priority must be an integer")?;
    if !(1..80).contains(&priority) {
        return Err("priority must be below native rc80".into());
    }
    let timeout = ros
        .get("source_timeout_ms")
        .map_or(Some(1000), Value::as_u64)
        .ok_or("source_timeout_ms must be an integer")?;
    if !(250..=1000).contains(&timeout) {
        return Err("source_timeout_ms must be 250–1000 ms".into());
    }
    for (key, default, maximum) in [
        ("feedback_timeout_s", 0.25, 0.5),
        ("command_timeout_s", 0.25, 0.5),
        ("service_timeout_s", 3., f64::INFINITY),
        ("transition_timeout_s", 20., f64::INFINITY),
        ("source_poll_interval_s", 0.1, f64::INFINITY),
    ] {
        let value = ros.get(key).map_or(Ok(default), |v| number(v, key))?;
        if value <= 0. || value > maximum {
            return Err(format!("Invalid {key}"));
        }
    }
    Ok(())
}
fn number(value: &Value, name: &str) -> Result<f64, String> {
    value
        .as_f64()
        .filter(|x| x.is_finite())
        .ok_or_else(|| format!("Invalid {name}"))
}

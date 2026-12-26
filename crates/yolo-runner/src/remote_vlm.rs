//! Remote Vision-Language Model 2D open-vocabulary object detector for `yolo-runner`.
//! Uses `curl --config <0600 temp file>` (matching `crates/agent/src/runtime/llm_flash.rs`)
//! so API keys never appear in `ps` argv or log files.
use crate::YoloRunnerConfig;
use edge_core::x2_nav::Detection2D;
use serde_json::{json, Value};
use std::{
    fs::{self, OpenOptions},
    io::Write,
    os::unix::fs::{OpenOptionsExt, PermissionsExt},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

#[derive(Clone, Debug)]
pub struct ResolvedVlmEndpoint {
    pub provider: String, // "openai_compat" | "gemini_native"
    pub base_url: String,
    pub model: String,
    pub api_key: Option<String>,
    pub proxy: Option<String>,
    pub timeout_secs: u64,
}

struct TempFileGuard(PathBuf);
impl Drop for TempFileGuard {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

fn extract_profile_key(prof: &Value) -> Option<String> {
    prof["api_key"]
        .as_str()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .or_else(|| {
            prof["api_key_env"]
                .as_str()
                .and_then(|env_k| std::env::var(env_k).ok())
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
        })
}

fn resolve_from_agent_config(path: &Path) -> Option<ResolvedVlmEndpoint> {
    let raw = fs::read_to_string(path).ok()?;
    let cfg: Value = serde_json::from_str(&raw).ok()?;
    let profiles = cfg["models"].as_array()?;

    // Priority: vision_model_id -> default_model_id -> active_model_id -> first profile with valid API key -> first profile
    let preferred_ids = [
        cfg["vision_model_id"].as_str(),
        cfg["default_model_id"].as_str(),
        cfg["active_model_id"].as_str(),
    ];
    let mut prof: Option<&Value> = None;
    for id_opt in preferred_ids.into_iter().flatten() {
        let id = id_opt.trim();
        if id.is_empty() {
            continue;
        }
        if let Some(found) = profiles.iter().find(|m| m["id"].as_str() == Some(id)) {
            if extract_profile_key(found).is_some() {
                prof = Some(found);
                break;
            }
        }
    }
    if prof.is_none() {
        prof = profiles
            .iter()
            .find(|m| extract_profile_key(m).is_some())
            .or_else(|| profiles.first());
    }
    let prof = prof?;
    let base_url = prof["base_url"].as_str()?.trim().to_string();
    let model = prof["model"].as_str()?.trim().to_string();
    if base_url.is_empty() || model.is_empty() {
        return None;
    }
    let provider = prof["provider"]
        .as_str()
        .unwrap_or("openai_compat")
        .to_string();
    let api_key = extract_profile_key(prof);
    let proxy = prof["proxy"]
        .as_str()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty());
    Some(ResolvedVlmEndpoint {
        provider,
        base_url,
        model,
        api_key,
        proxy,
        timeout_secs: 20,
    })
}

pub fn resolve_endpoint(cfg: &YoloRunnerConfig) -> Option<ResolvedVlmEndpoint> {
    if let Some(r) = &cfg.remote_vlm {
        if let (Some(base_url), Some(model)) = (r.base_url.as_deref(), r.model.as_deref()) {
            if !base_url.trim().is_empty() && !model.trim().is_empty() {
                let api_key = r
                    .api_key
                    .as_deref()
                    .map(|s| s.trim().to_string())
                    .filter(|s| !s.is_empty())
                    .or_else(|| {
                        r.api_key_env
                            .as_deref()
                            .and_then(|k| std::env::var(k).ok())
                            .map(|s| s.trim().to_string())
                            .filter(|s| !s.is_empty())
                    });
                return Some(ResolvedVlmEndpoint {
                    provider: r
                        .provider
                        .clone()
                        .unwrap_or_else(|| "openai_compat".into()),
                    base_url: base_url.trim().to_string(),
                    model: model.trim().to_string(),
                    api_key,
                    proxy: None,
                    timeout_secs: r.timeout_secs.clamp(5, 90),
                });
            }
        }
    }
    if let Some(p) = &cfg.agent_config_path {
        if p.is_file() {
            return resolve_from_agent_config(p);
        }
    }
    None
}

fn build_prompt(prompt_hint: Option<&str>) -> String {
    let focus = prompt_hint
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .unwrap_or("furniture, appliances, doors, tables, chairs, sofas, boxes, trash cans, fruits, apples, food, small tabletop/box-top objects, cups, bottles, tools, plants, electronics, signs");
    format!(
        "Detect all clearly visible physical objects in this indoor robot camera image (focus: {focus}). \
Do NOT miss small objects placed on top of tables, desks, shelves, or cardboard boxes (such as fruits, apples, bottles, cups, tools, or small tabletop items). \
Return ONLY valid JSON with this exact schema: \
{{\"objects\":[{{\"label\":\"short_name\",\"category\":\"furniture|appliance|container|door|food|tool|object\",\"bbox_xyxy\":[x1,y1,x2,y2],\"score\":0.85,\"attributes\":{{\"color\":\"...\"}}}}]}}. \
Coordinates x1,y1,x2,y2 MUST be integers in 0..1000 normalized image coordinates (left,top,right,bottom). \
Output at most 20 highest-confidence distinct objects. No markdown prose."
    )
}

pub fn parse_vlm_detections_text(text: &str) -> Result<Vec<Detection2D>, String> {
    let trimmed = text.trim();
    let json_str = if let Some(start) = trimmed.find('{') {
        if let Some(end) = trimmed.rfind('}') {
            &trimmed[start..=end]
        } else {
            trimmed
        }
    } else if let Some(start) = trimmed.find('[') {
        if let Some(end) = trimmed.rfind(']') {
            &trimmed[start..=end]
        } else {
            trimmed
        }
    } else {
        return Err("vlm_response_no_json".into());
    };

    let val: Value =
        serde_json::from_str(json_str).map_err(|e| format!("vlm_json_parse_error:{e}"))?;
    let arr = if let Some(a) = val.as_array() {
        a
    } else if let Some(a) = val["objects"].as_array() {
        a
    } else if let Some(a) = val["detections"].as_array() {
        a
    } else {
        return Ok(Vec::new());
    };

    let mut out = Vec::new();
    for item in arr {
        let Some(label) = item["label"]
            .as_str()
            .or_else(|| item["name"].as_str())
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        let Some(bbox_arr) = item["bbox_xyxy"]
            .as_array()
            .or_else(|| item["bbox"].as_array())
        else {
            continue;
        };
        if bbox_arr.len() != 4 {
            continue;
        }
        let mut coords = [0.0f64; 4];
        let mut ok = true;
        for (i, v) in bbox_arr.iter().enumerate() {
            if let Some(f) = v.as_f64() {
                if f.is_finite() {
                    coords[i] = f.clamp(0.0, 1000.0);
                } else {
                    ok = false;
                }
            } else {
                ok = false;
            }
        }
        if !ok || coords[2] <= coords[0] + 2.0 || coords[3] <= coords[1] + 2.0 {
            continue;
        }
        let score = item["score"]
            .as_f64()
            .or_else(|| item["confidence"].as_f64())
            .unwrap_or(0.75)
            .clamp(0.0, 1.0);
        let category = item["category"]
            .as_str()
            .unwrap_or("object")
            .trim()
            .to_string();
        let attributes = item
            .get("attributes")
            .cloned()
            .unwrap_or_else(|| json!({}));
        out.push(Detection2D {
            label: label.to_string(),
            category,
            bbox_xyxy: coords,
            normalized: true,
            score,
            attributes,
        });
    }
    Ok(out)
}

pub fn detect_via_remote_vlm(
    ep: &ResolvedVlmEndpoint,
    jpeg_b64: &str,
    prompt_hint: Option<&str>,
) -> Result<Vec<Detection2D>, String> {
    let prompt = build_prompt(prompt_hint);
    let (url, body, auth_header) = if ep.provider == "gemini_native" {
        let base = ep.base_url.trim_end_matches('/');
        let key = ep.api_key.as_deref().unwrap_or("");
        let url = format!("{base}/models/{}:generateContent?key={key}", ep.model);
        let body = json!({
            "contents": [{
                "role": "user",
                "parts": [
                    {"text": prompt},
                    {"inline_data": {"mime_type": "image/jpeg", "data": jpeg_b64}}
                ]
            }],
            "generationConfig": {"maxOutputTokens": 1024}
        });
        (url, body, None)
    } else {
        let base = ep.base_url.trim_end_matches('/');
        let url = if base.ends_with("/chat/completions") {
            base.to_string()
        } else {
            format!("{base}/chat/completions")
        };
        let mut body = json!({
            "model": ep.model,
            "max_tokens": 2048,
            "messages": [{
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {"type": "image_url", "image_url": {"url": format!("data:image/jpeg;base64,{jpeg_b64}")}}
                ]
            }]
        });
        if base.contains("aliyuncs.com") || ep.model.to_ascii_lowercase().contains("qwen") {
            body["enable_thinking"] = json!(false);
        }
        let hdr = ep
            .api_key
            .as_deref()
            .map(|k| format!("Authorization: Bearer {k}"));
        (url, body, hdr)
    };

    let pid = std::process::id();
    let ts = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let cfg_path = std::env::temp_dir().join(format!("x2-yolo-curl-{pid}-{ts}.cfg"));
    let _guard = TempFileGuard(cfg_path.clone());
    {
        let mut f = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .mode(0o600)
            .open(&cfg_path)
            .map_err(|e| format!("curl_cfg_open:{e}"))?;
        let _ = fs::set_permissions(&cfg_path, fs::Permissions::from_mode(0o600));
        writeln!(f, "url = \"{}\"", url.replace('"', "\\\"")).map_err(|e| e.to_string())?;
        writeln!(f, "header = \"Content-Type: application/json\"").map_err(|e| e.to_string())?;
        if let Some(h) = auth_header {
            writeln!(f, "header = \"{}\"", h.replace('"', "\\\"")).map_err(|e| e.to_string())?;
        }
        if let Some(p) = &ep.proxy {
            writeln!(f, "proxy = \"{}\"", p.replace('"', "\\\"")).map_err(|e| e.to_string())?;
        }
    }

    let body_bytes = serde_json::to_vec(&body).map_err(|e| e.to_string())?;
    let mut child = Command::new("curl")
        .arg("-sS")
        .arg("--connect-timeout")
        .arg("5")
        .arg("--max-time")
        .arg(ep.timeout_secs.to_string())
        .arg("--config")
        .arg(&cfg_path)
        .arg("-X")
        .arg("POST")
        .arg("--data-binary")
        .arg("@-")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("curl_spawn:{e}"))?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(&body_bytes)
            .map_err(|e| format!("curl_stdin:{e}"))?;
    }
    let out = child
        .wait_with_output()
        .map_err(|e| format!("curl_wait:{e}"))?;
    if !out.status.success() {
        let stderr = String::from_utf8_lossy(&out.stderr);
        return Err(format!("curl_failed:{}:{}", out.status, stderr.trim()));
    }
    let resp: Value =
        serde_json::from_slice(&out.stdout).map_err(|e| format!("vlm_http_json:{e}"))?;
    if let Some(err) = resp.get("error") {
        return Err(format!("vlm_api_error:{err}"));
    }

    let text = if ep.provider == "gemini_native" {
        resp["candidates"][0]["content"]["parts"][0]["text"]
            .as_str()
            .unwrap_or("")
            .to_string()
    } else {
        resp["choices"][0]["message"]["content"]
            .as_str()
            .unwrap_or("")
            .to_string()
    };
    parse_vlm_detections_text(&text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_markdown_wrapped_vlm_json_detections() {
        let raw = r#"```json
        {"objects":[
            {"label":"wooden chair","category":"furniture","bbox_xyxy":[120,300,450,820],"score":0.91,"attributes":{"color":"brown"}},
            {"label":"bad box","bbox_xyxy":[500,500,400,600],"score":0.9}
        ]}
        ```"#;
        let dets = parse_vlm_detections_text(raw).unwrap();
        assert_eq!(dets.len(), 1);
        assert_eq!(dets[0].label, "wooden chair");
        assert!(dets[0].normalized);
        assert_eq!(dets[0].bbox_xyxy, [120.0, 300.0, 450.0, 820.0]);
    }

    #[test]
    fn resolves_default_model_id_with_key_over_first_keyless_model() {
        let tmp = std::env::temp_dir().join(format!("x2-yolo-cfg-test-{}.json", std::process::id()));
        let sample = json!({
            "default_model_id": "cn-vlm",
            "models": [
                {"id": "google-nokey", "provider": "openai_compat", "base_url": "https://blocked.example", "model": "g", "api_key": null},
                {"id": "cn-vlm", "provider": "openai_compat", "base_url": "https://cn.example/v1", "model": "qwen-vl", "api_key": "test-dummy-key"}
            ]
        });
        fs::write(&tmp, serde_json::to_vec(&sample).unwrap()).unwrap();
        let ep = resolve_from_agent_config(&tmp).expect("must resolve default_model_id");
        assert_eq!(ep.model, "qwen-vl");
        assert_eq!(ep.base_url, "https://cn.example/v1");
        let _ = fs::remove_file(&tmp);
    }
}

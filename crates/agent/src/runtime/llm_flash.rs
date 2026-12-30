use crate::audit::recorder::AuditRecorder;
use crate::config::{ModelProfile, ModelProvider, ThinkingLevel};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::PathBuf,
    process::Stdio,
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::io::AsyncWriteExt;
use tokio::process::Command;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ToolCall {
    pub id: String,
    pub name: String,
    pub arguments: Value,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LlmStepReply {
    pub text: String,
    pub reasoning: Option<String>,
    pub tool_calls: Vec<ToolCall>,
    pub model_id: String,
    pub model_name: String,
    pub thinking_level: ThinkingLevel,
    pub latency_ms: u64,
    pub usage: Option<Value>,
}

#[derive(Clone, Debug)]
pub struct StepOptions {
    pub thinking_level: ThinkingLevel,
    pub max_output_tokens: u32,
    pub action_only_mode: bool,
    pub force_tool_choice: bool,
}

struct TempFileGuard(PathBuf);
impl Drop for TempFileGuard {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

/// HTTPS/HTTP LLM client supporting OpenAI-compatible and Google Gemini Native APIs.
/// Uses `curl --config <0600 temp file>` so API keys never appear in process argv (`ps`).
#[derive(Default)]
pub struct FlashLlmClient {
    audit: Option<Arc<AuditRecorder>>,
}

impl FlashLlmClient {
    pub fn new() -> Self {
        Self { audit: None }
    }

    pub fn with_audit(audit: Arc<AuditRecorder>) -> Self {
        Self { audit: Some(audit) }
    }

    fn log(&self, level: &str, event: &str, message: impl Into<String>, detail: Value) {
        if let Some(a) = &self.audit {
            a.log(level, "llm", event, None, message, detail);
        }
    }

    pub async fn step(
        &self,
        profile: &ModelProfile,
        system_prompt: &str,
        prompt_bundle: &Value,
        tool_schemas: &[Value],
        opts: &StepOptions,
    ) -> Result<LlmStepReply, String> {
        let t0 = Instant::now();
        let api_key = profile.resolve_api_key();

        let mut reply = match profile.provider {
            ModelProvider::OpenaiCompat | ModelProvider::AmazonBedrock => {
                if should_use_openai_responses(profile, tool_schemas) {
                    self.call_openai_responses(
                        profile,
                        api_key.as_deref(),
                        system_prompt,
                        prompt_bundle,
                        tool_schemas,
                        opts,
                    )
                    .await?
                } else {
                    self.call_openai_compat(
                        profile,
                        api_key.as_deref(),
                        system_prompt,
                        prompt_bundle,
                        tool_schemas,
                        opts,
                    )
                    .await?
                }
            }
            ModelProvider::GeminiNative => {
                self.call_gemini_native(
                    profile,
                    api_key.as_deref(),
                    system_prompt,
                    prompt_bundle,
                    tool_schemas,
                    opts,
                )
                .await?
            }
            ModelProvider::VideoDuplex => {
                return Err(
                    "video_duplex_provider_must_use_duplex_runner: 该模型为实时双工 WS 协议，请切换至「实时双工模式」运行".into(),
                );
            }
        };

        reply.latency_ms = t0.elapsed().as_millis() as u64;
        reply.model_id = profile.id.clone();
        reply.model_name = profile.model.clone();
        reply.thinking_level = opts.thinking_level.clone();

        // Enforce Action-Only contract: strip free-form prose if model emitted tool calls or action_only_mode is on
        if opts.action_only_mode && !reply.tool_calls.is_empty() {
            reply.text.clear();
        }
        Ok(reply)
    }

    pub async fn test_connection(&self, profile: &ModelProfile) -> Result<Value, String> {
        let t0 = Instant::now();
        let api_key = profile.resolve_api_key();
        let opts = StepOptions {
            thinking_level: ThinkingLevel::Off,
            max_output_tokens: 32,
            action_only_mode: false,
            force_tool_choice: false,
        };
        let bundle = json!({
            "active_task": { "goal": "connectivity_ping" },
            "session_turns": [{ "kind": "user_msg", "payload": { "text": "Reply OK" } }]
        });
        let res = match profile.provider {
            ModelProvider::OpenaiCompat | ModelProvider::AmazonBedrock => {
                self.call_openai_compat(profile, api_key.as_deref(), "Reply OK.", &bundle, &[], &opts)
                    .await
            }
            ModelProvider::GeminiNative => {
                self.call_gemini_native(profile, api_key.as_deref(), "Reply OK.", &bundle, &[], &opts)
                    .await
            }
            ModelProvider::VideoDuplex => {
                return Err("use_duplex_healthz_test_instead".into());
            }
        }?;
        Ok(json!({
            "ok": true,
            "model_id": profile.id,
            "model": profile.model,
            "latency_ms": t0.elapsed().as_millis() as u64,
            "sample_text": res.text.chars().take(80).collect::<String>(),
        }))
    }

    async fn call_openai_compat(
        &self,
        profile: &ModelProfile,
        api_key: Option<&str>,
        system_prompt: &str,
        prompt_bundle: &Value,
        tool_schemas: &[Value],
        opts: &StepOptions,
    ) -> Result<LlmStepReply, String> {
        let resolved_base = profile.effective_base_url();
        let base = resolved_base.trim_end_matches('/');
        if base.is_empty() {
            return Err("llm_missing_base_url: 请配置 Base URL 或 AWS Region".to_string());
        }
        let url = if base.ends_with("/chat/completions") {
            base.to_string()
        } else {
            format!("{base}/chat/completions")
        };

        let messages = build_openai_messages(system_prompt, prompt_bundle, opts.action_only_mode);
        let msg_count = messages.len();
        let (vis_turns, vis_images) = count_active_visuals(prompt_bundle);
        let provider_label = match profile.provider {
            ModelProvider::AmazonBedrock => "Amazon Bedrock (OpenAI 兼容)",
            _ => "OpenAI 兼容",
        };
        self.log(
            "INFO",
            "llm_request",
            format!(
                "发起 {provider_label} 推理: model={} url={} CoT={} msgs={} tools={} vision={}帧/{}图",
                profile.model,
                url,
                opts.thinking_level.as_str(),
                msg_count,
                tool_schemas.len(),
                vis_turns,
                vis_images,
            ),
            json!({
                "model_id": profile.id,
                "model": profile.model,
                "provider": profile.provider.as_str(),
                "aws_region": profile.aws_region,
                "url": url,
                "thinking_level": opts.thinking_level.as_str(),
                "message_count": msg_count,
                "tool_count": tool_schemas.len(),
                "vision_window_turns": vis_turns,
                "vision_image_count": vis_images,
                "concise_tool_output": opts.action_only_mode,
                "has_api_key": api_key.is_some(),
            }),
        );

        let mut body = json!({
            "model": profile.model,
            "messages": messages,
        });

        if !tool_schemas.is_empty() {
            body["tools"] = Value::Array(tool_schemas.to_vec());
            body["tool_choice"] = json!("auto");
        }

        apply_openai_thinking_params(&mut body, profile, &opts.thinking_level);

        let eff_timeout = effective_timeout_secs(profile.timeout_secs, &opts.thinking_level);
        let mut resp = self
            .curl_post_json(&url, api_key, &body, eff_timeout, 2)
            .await;

        // Graceful fallback if provider requires /v1/responses or rejects reasoning_effort / enable_thinking
        if let Err(ref e) = resp {
            if e.contains("http_400") && e.contains("/v1/responses") {
                self.log(
                    "WARN",
                    "llm_fallback_responses_api",
                    "上游要求使用 /v1/responses 进行工具调用，自动切换至 OpenAI Responses API 重试",
                    json!({ "model_id": profile.id, "url": url, "first_error": e }),
                );
                return self
                    .call_openai_responses(
                        profile,
                        api_key,
                        system_prompt,
                        prompt_bundle,
                        tool_schemas,
                        opts,
                    )
                    .await;
            }
            if e.contains("http_400") || e.contains("http_422") {
                self.log(
                    "WARN",
                    "llm_retry_compat",
                    format!("上游返回 400/422，回退兼容参数重试: {}", e.chars().take(180).collect::<String>()),
                    json!({ "model_id": profile.id, "url": url, "first_error": e }),
                );
                if let Some(obj) = body.as_object_mut() {
                    obj.remove("reasoning_effort");
                    obj.remove("enable_thinking");
                    obj.remove("thinking_budget");
                    if obj.get("tool_choice") == Some(&json!("required")) {
                        obj.insert("tool_choice".into(), json!("auto"));
                    }
                }
                resp = self
                    .curl_post_json(&url, api_key, &body, eff_timeout, 1)
                    .await;
            }
        }

        let json_resp = resp?;
        let choice = json_resp["choices"]
            .as_array()
            .and_then(|a| a.first())
            .ok_or_else(|| format!("openai_empty_choices:{json_resp}"))?;
        let msg = &choice["message"];
        let text = msg["content"].as_str().unwrap_or("").trim().to_string();
        let reasoning = msg["reasoning_content"]
            .as_str()
            .or_else(|| msg["reasoning"].as_str())
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());

        let mut tool_calls = Vec::new();
        if let Some(tcs) = msg["tool_calls"].as_array() {
            for (idx, tc) in tcs.iter().enumerate() {
                let id = tc["id"]
                    .as_str()
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("call_{:04x}_{idx}", rand::random::<u16>()));
                let name = tc["function"]["name"]
                    .as_str()
                    .unwrap_or("")
                    .to_string();
                let raw_args = &tc["function"]["arguments"];
                let arguments = match raw_args {
                    Value::String(s) => serde_json::from_str(s).unwrap_or_else(|_| json!({ "raw": s })),
                    other => other.clone(),
                };
                if !name.is_empty() {
                    tool_calls.push(ToolCall {
                        id,
                        name,
                        arguments,
                    });
                }
            }
        }

        Ok(LlmStepReply {
            text,
            reasoning,
            tool_calls,
            model_id: String::new(),
            model_name: String::new(),
            thinking_level: opts.thinking_level.clone(),
            latency_ms: 0,
            usage: json_resp.get("usage").cloned(),
        })
    }

    async fn call_openai_responses(
        &self,
        profile: &ModelProfile,
        api_key: Option<&str>,
        system_prompt: &str,
        prompt_bundle: &Value,
        tool_schemas: &[Value],
        opts: &StepOptions,
    ) -> Result<LlmStepReply, String> {
        let resolved_base = profile.effective_base_url();
        let base = resolved_base.trim_end_matches('/');
        if base.is_empty() {
            return Err("llm_missing_base_url: 请配置 Base URL 或 AWS Region".to_string());
        }
        let url = if base.ends_with("/responses") {
            base.to_string()
        } else if let Some(prefix) = base.strip_suffix("/chat/completions") {
            format!("{prefix}/responses")
        } else {
            format!("{base}/responses")
        };

        let (instructions, input) = build_openai_responses_input(system_prompt, prompt_bundle);
        let input_count = input.len();
        let (vis_turns, vis_images) = count_active_visuals(prompt_bundle);
        let provider_label = match profile.provider {
            ModelProvider::AmazonBedrock => "Amazon Bedrock (Responses API)",
            _ => "OpenAI Responses API",
        };
        self.log(
            "INFO",
            "llm_request",
            format!(
                "发起 {provider_label} 推理: model={} url={} CoT={} items={} tools={} vision={}帧/{}图",
                profile.model,
                url,
                opts.thinking_level.as_str(),
                input_count,
                tool_schemas.len(),
                vis_turns,
                vis_images,
            ),
            json!({
                "model_id": profile.id,
                "model": profile.model,
                "provider": profile.provider.as_str(),
                "aws_region": profile.aws_region,
                "url": url,
                "api_mode": "responses",
                "thinking_level": opts.thinking_level.as_str(),
                "input_count": input_count,
                "tool_count": tool_schemas.len(),
                "vision_window_turns": vis_turns,
                "vision_image_count": vis_images,
                "concise_tool_output": opts.action_only_mode,
                "has_api_key": api_key.is_some(),
            }),
        );

        let mut body = json!({
            "model": profile.model,
            "instructions": instructions,
            "input": input,
        });

        let tools: Vec<Value> = tool_schemas
            .iter()
            .filter_map(|t| {
                let f = t.get("function")?;
                Some(json!({
                    "type": "function",
                    "name": f["name"],
                    "description": f["description"],
                    "parameters": f["parameters"],
                }))
            })
            .collect();
        if !tools.is_empty() {
            body["tools"] = Value::Array(tools);
            body["tool_choice"] = json!("auto");
        }

        let effort_opt = match opts.thinking_level {
            ThinkingLevel::Off => None,
            ThinkingLevel::Minimal | ThinkingLevel::Low => Some("low"),
            ThinkingLevel::Medium => Some("medium"),
            ThinkingLevel::High => Some("high"),
        };
        if let Some(effort) = effort_opt {
            body["reasoning"] = json!({ "effort": effort });
        }

        let eff_timeout = effective_timeout_secs(profile.timeout_secs, &opts.thinking_level);
        let mut resp = self
            .curl_post_json(&url, api_key, &body, eff_timeout, 2)
            .await;

        if let Err(ref e) = resp {
            if e.contains("http_400") || e.contains("http_422") {
                if body.as_object().is_some_and(|o| o.contains_key("reasoning")) {
                    self.log(
                        "WARN",
                        "llm_retry_compat",
                        format!(
                            "Responses API 返回 400/422，移除 reasoning 字段重试: {}",
                            e.chars().take(180).collect::<String>()
                        ),
                        json!({ "model_id": profile.id, "url": url, "first_error": e }),
                    );
                    if let Some(obj) = body.as_object_mut() {
                        obj.remove("reasoning");
                    }
                    resp = self
                        .curl_post_json(&url, api_key, &body, eff_timeout, 1)
                        .await;
                }
            }
        }

        let json_resp = resp?;
        parse_openai_responses_reply(&json_resp, opts.thinking_level.clone())
    }

    async fn call_gemini_native(
        &self,
        profile: &ModelProfile,
        api_key: Option<&str>,
        system_prompt: &str,
        prompt_bundle: &Value,
        tool_schemas: &[Value],
        opts: &StepOptions,
    ) -> Result<LlmStepReply, String> {
        let base = profile.base_url.trim_end_matches('/');
        let url = format!("{base}/models/{}:generateContent", profile.model);
        let (vis_turns, vis_images) = count_active_visuals(prompt_bundle);
        self.log(
            "INFO",
            "llm_request",
            format!(
                "发起 Gemini 原生推理: model={} url={} CoT={} tools={} vision={}帧/{}图",
                profile.model,
                url,
                opts.thinking_level.as_str(),
                tool_schemas.len(),
                vis_turns,
                vis_images,
            ),
            json!({
                "model_id": profile.id,
                "model": profile.model,
                "provider": "gemini_native",
                "url": url,
                "thinking_level": opts.thinking_level.as_str(),
                "tool_count": tool_schemas.len(),
                "vision_window_turns": vis_turns,
                "vision_image_count": vis_images,
                "action_only_mode": opts.action_only_mode,
                "has_api_key": api_key.is_some(),
            }),
        );

        let (sys_full, contents) = build_gemini_contents(system_prompt, prompt_bundle);
        let mut gen_cfg = json!({});

        let thinking_cfg = match opts.thinking_level {
            ThinkingLevel::Off => json!({ "thinkingBudget": 0 }),
            ThinkingLevel::Minimal => json!({ "thinkingBudget": 128 }),
            ThinkingLevel::Low => json!({ "thinkingBudget": 512 }),
            ThinkingLevel::Medium => json!({ "thinkingBudget": 2048 }),
            ThinkingLevel::High => json!({ "thinkingBudget": 8192 }),
        };
        gen_cfg["thinkingConfig"] = thinking_cfg;

        let mut body = json!({
            "systemInstruction": { "parts": [{ "text": sys_full }] },
            "contents": contents,
            "generationConfig": gen_cfg,
        });

        if !tool_schemas.is_empty() {
            let decls: Vec<Value> = tool_schemas
                .iter()
                .filter_map(|t| {
                    let f = t.get("function")?;
                    Some(json!({
                        "name": f["name"],
                        "description": f["description"],
                        "parameters": f["parameters"],
                    }))
                })
                .collect();
            body["tools"] = json!([{ "functionDeclarations": decls }]);
            body["toolConfig"] = json!({
                "functionCallingConfig": { "mode": "AUTO" }
            });
        }

        let eff_timeout = effective_timeout_secs(profile.timeout_secs, &opts.thinking_level);
        let resp = self
            .curl_post_json_gemini(&url, api_key, &body, eff_timeout, 2)
            .await?;

        let parts = resp["candidates"]
            .as_array()
            .and_then(|c| c.first())
            .and_then(|c| c["content"]["parts"].as_array())
            .ok_or_else(|| format!("gemini_empty_candidates:{resp}"))?;

        let mut text_parts = Vec::new();
        let mut thought_parts = Vec::new();
        let mut tool_calls = Vec::new();
        for (idx, p) in parts.iter().enumerate() {
            if let Some(fc) = p.get("functionCall") {
                if let Some(name) = fc["name"].as_str() {
                    tool_calls.push(ToolCall {
                        id: format!("gcall_{:04x}_{idx}", rand::random::<u16>()),
                        name: name.to_string(),
                        arguments: fc.get("args").cloned().unwrap_or_else(|| json!({})),
                    });
                }
            } else if let Some(t) = p["text"].as_str() {
                if p["thought"].as_bool().unwrap_or(false) {
                    thought_parts.push(t.to_string());
                } else {
                    text_parts.push(t.to_string());
                }
            }
        }

        Ok(LlmStepReply {
            text: text_parts.join("\n").trim().to_string(),
            reasoning: if thought_parts.is_empty() {
                None
            } else {
                Some(thought_parts.join("\n"))
            },
            tool_calls,
            model_id: String::new(),
            model_name: String::new(),
            thinking_level: opts.thinking_level.clone(),
            latency_ms: 0,
            usage: resp.get("usageMetadata").cloned(),
        })
    }

    async fn curl_post_json(
        &self,
        url: &str,
        api_key: Option<&str>,
        body: &Value,
        timeout_secs: u64,
        max_retries: usize,
    ) -> Result<Value, String> {
        let mut headers = vec![("Content-Type".to_string(), "application/json".to_string())];
        if let Some(k) = api_key.filter(|s| !s.is_empty()) {
            headers.push(("Authorization".to_string(), format!("Bearer {k}")));
        }
        self.curl_exec_with_retry(url, &headers, body, timeout_secs, max_retries)
            .await
    }

    async fn curl_post_json_gemini(
        &self,
        url: &str,
        api_key: Option<&str>,
        body: &Value,
        timeout_secs: u64,
        max_retries: usize,
    ) -> Result<Value, String> {
        let mut headers = vec![("Content-Type".to_string(), "application/json".to_string())];
        if let Some(k) = api_key.filter(|s| !s.is_empty()) {
            headers.push(("x-goog-api-key".to_string(), k.to_string()));
        }
        self.curl_exec_with_retry(url, &headers, body, timeout_secs, max_retries)
            .await
    }

    async fn curl_exec_with_retry(
        &self,
        url: &str,
        headers: &[(String, String)],
        body: &Value,
        timeout_secs: u64,
        max_retries: usize,
    ) -> Result<Value, String> {
        let backoffs_ms: [u64; 3] = [1200, 2800, 5000];
        let mut attempt: usize = 0;
        loop {
            match self.curl_exec(url, headers, body, timeout_secs).await {
                Ok(v) => return Ok(v),
                Err(err) => {
                    if attempt >= max_retries || !is_retryable_llm_error(&err) {
                        return Err(err);
                    }
                    let delay_ms = backoffs_ms[attempt.min(backoffs_ms.len() - 1)];
                    attempt += 1;
                    self.log(
                        "WARN",
                        "llm_retry_transient",
                        format!(
                            "LLM 调用遇到瞬态错误（第 {attempt}/{max_retries} 次重试，等待 {delay_ms}ms，超时上限 {timeout_secs}s）: {}",
                            err.chars().take(160).collect::<String>()
                        ),
                        json!({
                            "url": url,
                            "attempt": attempt,
                            "max_retries": max_retries,
                            "delay_ms": delay_ms,
                            "timeout_secs": timeout_secs,
                            "error": err,
                        }),
                    );
                    tokio::time::sleep(Duration::from_millis(delay_ms)).await;
                }
            }
        }
    }

    async fn curl_exec(
        &self,
        url: &str,
        headers: &[(String, String)],
        body: &Value,
        timeout_secs: u64,
    ) -> Result<Value, String> {
        // Put URL and Authorization header into a 0600 temp curl config file so secrets never appear in argv.
        let cfg_path = std::env::temp_dir().join(format!(
            "agent-curl-{}-{:08x}.cfg",
            std::process::id(),
            rand::random::<u32>()
        ));
        let clamped_timeout = timeout_secs.clamp(10, 180);
        let mut cfg_txt = format!(
            "url = \"{}\"\nconnect-timeout = 12\nmax-time = {}\n",
            escape_curl_cfg(url),
            clamped_timeout
        );
        for (k, v) in headers {
            cfg_txt.push_str(&format!("header = \"{}: {}\"\n", escape_curl_cfg(k), escape_curl_cfg(v)));
        }
        fs::write(&cfg_path, cfg_txt).map_err(|e| format!("write_curl_cfg:{e}"))?;
        let _ = fs::set_permissions(&cfg_path, fs::Permissions::from_mode(0o600));
        let _guard = TempFileGuard(cfg_path.clone());

        let payload = serde_json::to_vec(body).map_err(|e| format!("serialize_llm_req:{e}"))?;

        let mut child = Command::new("curl")
            .args([
                "-sS",
                "-X",
                "POST",
                "--config",
                cfg_path.to_str().ok_or("invalid_cfg_path")?,
                "--data-binary",
                "@-",
                "-w",
                "\n__HTTP_META__:%{http_code}|%{content_type}",
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .kill_on_drop(true)
            .spawn()
            .map_err(|e| format!("spawn_curl_failed:{e}"))?;

        if let Some(mut stdin) = child.stdin.take() {
            stdin
                .write_all(&payload)
                .await
                .map_err(|e| format!("curl_stdin_write:{e}"))?;
        }

        let output = tokio::time::timeout(
            Duration::from_secs(timeout_secs.clamp(5, 180) + 5),
            child.wait_with_output(),
        )
        .await
        .map_err(|_| "llm_http_timeout".to_string())?
        .map_err(|e| format!("curl_wait:{e}"))?;

        if !output.status.success() {
            let err = String::from_utf8_lossy(&output.stderr);
            let msg = format!("curl_failed:{}", err.trim());
            self.log(
                "ERROR",
                "llm_http_transport_error",
                format!("HTTP 传输失败 ({url}): {}", err.trim()),
                json!({ "url": url, "stderr": err.trim() }),
            );
            return Err(msg);
        }

        let full = String::from_utf8_lossy(&output.stdout);
        let (resp_body, code, content_type) = match full.rsplit_once("\n__HTTP_META__:") {
            Some((b, meta)) => {
                let mut parts = meta.trim().splitn(2, '|');
                let code = parts.next().unwrap_or("0").trim().parse::<u16>().unwrap_or(0);
                let ct = parts.next().unwrap_or("").trim().to_string();
                (b.trim(), code, ct)
            }
            None => (full.trim(), 0, String::new()),
        };

        let preview: String = resp_body.chars().take(360).collect();
        let lower_preview = preview.to_ascii_lowercase();
        let is_html = content_type.to_ascii_lowercase().contains("text/html")
            || lower_preview.starts_with("<!doctype html")
            || lower_preview.starts_with("<html");

        if is_html {
            let err = format!(
                "llm_html_response_not_api (HTTP {code}, {content_type}, url={url}): 服务端返回了网页 HTML 而非 JSON，请检查 Base URL 是否误填了控制台网页地址（百炼 OpenAI 兼容接口地址为 https://dashscope.aliyuncs.com/compatible-mode/v1）"
            );
            self.log(
                "ERROR",
                "llm_html_response",
                &err,
                json!({
                    "url": url,
                    "http_status": code,
                    "content_type": content_type,
                    "body_preview": preview,
                }),
            );
            return Err(err);
        }

        if !(200..300).contains(&code) {
            let err = format!("llm_http_{code}:{preview}");
            self.log(
                "ERROR",
                "llm_http_error",
                format!("上游 LLM 返回错误 HTTP {code} ({url})"),
                json!({
                    "url": url,
                    "http_status": code,
                    "content_type": content_type,
                    "body_preview": preview,
                }),
            );
            return Err(err);
        }

        serde_json::from_str(resp_body).map_err(|e| {
            let err = format!(
                "llm_invalid_json:{e}:{}",
                resp_body.chars().take(200).collect::<String>()
            );
            self.log(
                "ERROR",
                "llm_parse_error",
                format!("解析 LLM JSON 失败 ({url}): {e}"),
                json!({
                    "url": url,
                    "http_status": code,
                    "content_type": content_type,
                    "body_preview": preview,
                }),
            );
            err
        })
    }
}

fn should_use_openai_responses(profile: &ModelProfile, tool_schemas: &[Value]) -> bool {
    let base_lower = profile.effective_base_url().trim_end_matches('/').to_ascii_lowercase();
    if base_lower.ends_with("/responses") {
        return true;
    }
    let model_lower = profile.model.to_ascii_lowercase();
    let is_bedrock = profile.provider == ModelProvider::AmazonBedrock || base_lower.contains("bedrock");
    is_bedrock
        && !tool_schemas.is_empty()
        && (model_lower.contains("openai") || model_lower.contains("gpt"))
}

fn append_responses_visual_parts(items: &mut Vec<Value>, caption: &str, frames: &[Value]) {
    let mut parts = vec![json!({ "type": "input_text", "text": caption })];
    for f in frames {
        if let Some(b64) = f["b64"].as_str().filter(|s| !s.is_empty()) {
            let mime = f["mime_type"].as_str().unwrap_or("image/jpeg");
            parts.push(json!({
                "type": "input_image",
                "image_url": format!("data:{mime};base64,{b64}")
            }));
        }
    }
    if parts.len() <= 1 {
        return;
    }
    if let Some(last) = items.last_mut() {
        if last["role"].as_str() == Some("user") {
            if let Some(arr) = last["content"].as_array_mut() {
                arr.extend(parts);
                return;
            }
        }
    }
    items.push(json!({ "role": "user", "content": parts }));
}

/// Pre-scan `session_turns` and collect `(turn_idx, call_id)` pairs emitted in `assistant_tool_calls`
/// that have a valid, unique matching `action_result` after them.
/// When `require_adjacent` is true (Chat Completions / Gemini), the matching `action_result` must
/// appear in the contiguous block of `action_result` turns immediately following `assistant_tool_calls`.
fn collect_paired_call_ids(
    turns: &[Value],
    require_adjacent: bool,
) -> std::collections::HashSet<(usize, String)> {
    let mut paired = std::collections::HashSet::new();
    let mut claimed_result_turns = std::collections::HashSet::<usize>::new();
    let mut seen_call_ids = std::collections::HashSet::<String>::new();
    for (idx, turn) in turns.iter().enumerate() {
        if turn["kind"].as_str() != Some("assistant_tool_calls") {
            continue;
        }
        let Some(tcs) = turn["payload"]["tool_calls"].as_array() else {
            continue;
        };
        let mut expected = std::collections::HashSet::<String>::new();
        for tc in tcs {
            if let Some(id) = tc["id"].as_str().filter(|s| !s.is_empty()) {
                if !seen_call_ids.contains(id) {
                    expected.insert(id.to_string());
                }
            }
        }
        if expected.is_empty() {
            continue;
        }
        for (later_offset, later) in turns[idx + 1..].iter().enumerate() {
            let later_idx = idx + 1 + later_offset;
            let lkind = later["kind"].as_str().unwrap_or("");
            if lkind == "action_result" {
                if claimed_result_turns.contains(&later_idx) {
                    continue;
                }
                if let Some(cid) = later["payload"]["call_id"].as_str().filter(|s| !s.is_empty()) {
                    if expected.remove(cid) {
                        claimed_result_turns.insert(later_idx);
                        seen_call_ids.insert(cid.to_string());
                        paired.insert((idx, cid.to_string()));
                    }
                }
            } else if require_adjacent {
                break;
            }
        }
    }
    paired
}

/// Convert `session_turns` into OpenAI Responses API `(instructions, input)` items.
fn build_openai_responses_input(system_prompt: &str, bundle: &Value) -> (String, Vec<Value>) {
    let instructions = build_system_context(system_prompt, bundle);
    let active_visuals = bundle["active_visuals"].as_object();
    let mut items: Vec<Value> = Vec::new();
    let mut emitted_call_ids: std::collections::HashSet<String> = std::collections::HashSet::new();

    if let Some(turns) = bundle["session_turns"].as_array() {
        let paired_call_ids = collect_paired_call_ids(turns, false);
        for (turn_idx, turn) in turns.iter().enumerate() {
            let kind = turn["kind"].as_str().unwrap_or("");
            let p = &turn["payload"];
            match kind {
                "user_msg" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        items.push(json!({
                            "role": "user",
                            "content": [{ "type": "input_text", "text": txt }]
                        }));
                    }
                }
                "task_start" => {
                    if let Some(goal) = p["goal"].as_str().filter(|s| !s.trim().is_empty()) {
                        items.push(json!({
                            "role": "user",
                            "content": [{ "type": "input_text", "text": goal }]
                        }));
                    }
                }
                "harness_ready_pose" => {
                    if let Some(note) = p["note"].as_str().filter(|s| !s.trim().is_empty()) {
                        items.push(json!({
                            "role": "user",
                            "content": [{ "type": "input_text", "text": format!("[Harness 起始姿态] {note}") }]
                        }));
                    }
                }
                "visual_obs" => {
                    if let Some(vid) = p["visual_id"].as_u64() {
                        if let Some(snap) = active_visuals.and_then(|m| m.get(&vid.to_string())) {
                            if let Some(frames) = snap["frames"].as_array().filter(|a| !a.is_empty()) {
                                let caption = snap["caption"].as_str().unwrap_or("[实时视觉观测]");
                                append_responses_visual_parts(&mut items, caption, frames);
                            }
                        }
                    }
                }
                "assistant_reply" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        items.push(json!({
                            "role": "assistant",
                            "content": [{ "type": "output_text", "text": txt }]
                        }));
                    }
                }
                "assistant_tool_calls" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        items.push(json!({
                            "role": "assistant",
                            "content": [{ "type": "output_text", "text": txt }]
                        }));
                    }
                    if let Some(tcs) = p["tool_calls"].as_array().filter(|a| !a.is_empty()) {
                        for tc in tcs {
                            let id = tc["id"].as_str().unwrap_or("").to_string();
                            // Strict Responses API invariant: NEVER emit a function_call that lacks a matching
                            // function_call_output (e.g. historical finish_task or interrupted call), or API returns 400.
                            if id.is_empty()
                                || !paired_call_ids.contains(&(turn_idx, id.clone()))
                                || !emitted_call_ids.insert(id.clone())
                            {
                                continue;
                            }
                            let name = tc["name"].as_str().unwrap_or("");
                            let args_str = serde_json::to_string(&tc["arguments"])
                                .unwrap_or_else(|_| "{}".into());
                            items.push(json!({
                                "type": "function_call",
                                "call_id": id,
                                "name": name,
                                "arguments": args_str,
                            }));
                        }
                    }
                }
                "action_result" => {
                    let call_id = p["call_id"].as_str().unwrap_or("");
                    let tool_name = p["tool"].as_str().unwrap_or("tool");
                    let res_str = serde_json::to_string(&p["result"])
                        .unwrap_or_else(|_| "{}".into());
                    if !call_id.is_empty() && emitted_call_ids.remove(call_id) {
                        items.push(json!({
                            "type": "function_call_output",
                            "call_id": call_id,
                            "output": res_str,
                        }));
                    } else {
                        items.push(json!({
                            "role": "user",
                            "content": [{ "type": "input_text", "text": format!("[工具 {tool_name} 返回结果]: {res_str}") }]
                        }));
                    }
                }
                "interrupt" => {
                    let reason = p["reason"].as_str().unwrap_or("stopped");
                    items.push(json!({
                        "role": "user",
                        "content": [{ "type": "input_text", "text": format!("[系统事件] 上一动作已被打断并急停 ({reason})。") }]
                    }));
                }
                _ => {}
            }
        }
    }

    if items.is_empty() {
        items.push(json!({
            "role": "user",
            "content": [{ "type": "input_text", "text": "ping" }]
        }));
    }
    (instructions, items)
}

fn parse_openai_responses_reply(
    json_resp: &Value,
    thinking_level: ThinkingLevel,
) -> Result<LlmStepReply, String> {
    if !json_resp["error"].is_null() {
        return Err(format!("openai_responses_error:{}", json_resp["error"]));
    }
    let output = json_resp["output"]
        .as_array()
        .ok_or_else(|| format!("openai_responses_empty_output:{json_resp}"))?;

    let mut text_parts: Vec<String> = Vec::new();
    let mut reasoning_parts: Vec<String> = Vec::new();
    let mut tool_calls: Vec<ToolCall> = Vec::new();

    for (idx, item) in output.iter().enumerate() {
        match item["type"].as_str().unwrap_or("") {
            "function_call" => {
                let id = item["call_id"]
                    .as_str()
                    .or_else(|| item["id"].as_str())
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("rcall_{:04x}_{idx}", rand::random::<u16>()));
                let name = item["name"].as_str().unwrap_or("").to_string();
                let raw_args = item["arguments"].as_str().unwrap_or("{}");
                let arguments = serde_json::from_str::<Value>(raw_args).unwrap_or_else(|_| {
                    if item["arguments"].is_object() {
                        item["arguments"].clone()
                    } else {
                        json!({})
                    }
                });
                if !name.is_empty() {
                    tool_calls.push(ToolCall {
                        id,
                        name,
                        arguments,
                    });
                }
            }
            "message" => {
                if let Some(contents) = item["content"].as_array() {
                    for c in contents {
                        if matches!(c["type"].as_str(), Some("output_text") | Some("text")) {
                            if let Some(t) = c["text"].as_str().filter(|s| !s.trim().is_empty()) {
                                text_parts.push(t.trim().to_string());
                            }
                        }
                    }
                }
            }
            "reasoning" => {
                if let Some(summary) = item["summary"].as_array() {
                    for s in summary {
                        if let Some(t) = s["text"].as_str().filter(|s| !s.trim().is_empty()) {
                            reasoning_parts.push(t.trim().to_string());
                        }
                    }
                }
            }
            _ => {}
        }
    }

    let text = if !text_parts.is_empty() {
        text_parts.join("\n")
    } else {
        json_resp["output_text"]
            .as_str()
            .unwrap_or("")
            .trim()
            .to_string()
    };
    let reasoning = if reasoning_parts.is_empty() {
        None
    } else {
        Some(reasoning_parts.join("\n"))
    };

    Ok(LlmStepReply {
        text,
        reasoning,
        tool_calls,
        model_id: String::new(),
        model_name: String::new(),
        thinking_level,
        latency_ms: 0,
        usage: json_resp.get("usage").cloned(),
    })
}

fn escape_curl_cfg(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', "")
}

fn apply_openai_thinking_params(body: &mut Value, profile: &ModelProfile, level: &ThinkingLevel) {
    let base_lower = profile.effective_base_url().to_ascii_lowercase();
    let model_lower = profile.model.to_ascii_lowercase();

    // Amazon Bedrock OpenAI-compatible endpoints accept low/medium/high on reasoning models and reject "none"/"minimal"
    if profile.provider == ModelProvider::AmazonBedrock || base_lower.contains("bedrock") {
        let effort = match level {
            ThinkingLevel::Off => return,
            ThinkingLevel::Minimal | ThinkingLevel::Low => "low",
            ThinkingLevel::Medium => "medium",
            ThinkingLevel::High => "high",
        };
        body["reasoning_effort"] = json!(effort);
        return;
    }

    // DashScope / Qwen compatible mode supports enable_thinking + thinking_budget
    if base_lower.contains("dashscope") || model_lower.contains("qwen") {
        match level {
            ThinkingLevel::Off => {
                body["enable_thinking"] = json!(false);
            }
            ThinkingLevel::Minimal => {
                body["enable_thinking"] = json!(true);
                body["thinking_budget"] = json!(128);
            }
            ThinkingLevel::Low => {
                body["enable_thinking"] = json!(true);
                body["thinking_budget"] = json!(512);
            }
            ThinkingLevel::Medium => {
                body["enable_thinking"] = json!(true);
                body["thinking_budget"] = json!(2048);
            }
            ThinkingLevel::High => {
                body["enable_thinking"] = json!(true);
                body["thinking_budget"] = json!(8192);
            }
        }
        return;
    }

    // Standard OpenAI / Gemini OpenAI-compat / OpenRouter reasoning_effort
    let effort = match level {
        ThinkingLevel::Off => "none",
        ThinkingLevel::Minimal => "minimal",
        ThinkingLevel::Low => "low",
        ThinkingLevel::Medium => "medium",
        ThinkingLevel::High => "high",
    };
    body["reasoning_effort"] = json!(effort);
}

fn build_system_context(system_prompt: &str, bundle: &Value) -> String {
    let mut sys = system_prompt.to_string();
    let slam = &bundle["slam_always_injected"];
    let summary = bundle["session_summary"].as_str().unwrap_or("").trim();
    let active_task = &bundle["active_task"];

    sys.push_str("\n\n=== 机器人实时上下文 (只读参考) ===");
    sys.push_str(&format!(
        "\n- 当前状态/SLAM: {}",
        serde_json::to_string(slam).unwrap_or_else(|_| "{}".into())
    ));
    if !active_task.is_null() {
        sys.push_str(&format!(
            "\n- 当前进行中的实体任务: {}",
            serde_json::to_string(active_task).unwrap_or_else(|_| "{}".into())
        ));
    }
    if !summary.is_empty() {
        sys.push_str(&format!("\n- 前序会话摘要: {summary}"));
    }
    if let Some(skill_idx) = bundle["skill_index"].as_str().filter(|s| !s.trim().is_empty()) {
        sys.push_str("\n\n=== 商超技能库路由索引 (只读按需查阅) ===\n");
        sys.push_str(skill_idx);
    }
    let active_sop = bundle["active_skill_sop"]
        .as_str()
        .filter(|s| !s.trim().is_empty() && !active_task.is_null());
    if let Some(sop) = active_sop {
        sys.push_str("\n\n=== 当前技能参考 SOP ===\n");
        sys.push_str(sop);
    }
    if let Some(loaded) = bundle["loaded_skills"].as_object() {
        let mut pinned_blocks = Vec::new();
        for (path, val) in loaded {
            let Some(text) = val.as_str().filter(|s| !s.trim().is_empty()) else {
                continue;
            };
            if active_sop.is_some_and(|s| s.trim() == text.trim()) {
                continue;
            }
            pinned_blocks.push((path.as_str(), text));
        }
        if !pinned_blocks.is_empty() {
            sys.push_str("\n\n=== 本会话已加载技能手册（已常驻上下文，无需重复 read_skill） ===");
            for (path, text) in pinned_blocks {
                sys.push_str(&format!("\n--- [{path}] ---\n{text}\n"));
            }
        }
    }
    sys
}

fn count_active_visuals(bundle: &Value) -> (usize, usize) {
    let Some(map) = bundle["active_visuals"].as_object() else {
        return (0, 0);
    };
    let turns = map.len();
    let imgs: usize = map
        .values()
        .map(|v| v["frames"].as_array().map(|a| a.len()).unwrap_or(0))
        .sum();
    (turns, imgs)
}

fn append_openai_visual_parts(msgs: &mut Vec<Value>, caption: &str, frames: &[Value], after_tool: bool) {
    let mut parts = Vec::with_capacity(frames.len() + 1);
    let prefix = if after_tool { "[动作后实时视觉反馈]\n" } else { "" };
    parts.push(json!({ "type": "text", "text": format!("{prefix}{caption}") }));
    for f in frames {
        if let Some(b64) = f["b64"].as_str().filter(|s| !s.is_empty()) {
            let mime = f["mime_type"].as_str().unwrap_or("image/jpeg");
            parts.push(json!({
                "type": "image_url",
                "image_url": { "url": format!("data:{mime};base64,{b64}") }
            }));
        }
    }
    if parts.len() <= 1 {
        return;
    }

    // Merge into immediately preceding user turn to avoid back-to-back user messages
    if let Some(last) = msgs.last_mut() {
        if last["role"].as_str() == Some("user") {
            match last.get_mut("content") {
                Some(Value::String(existing)) => {
                    let mut merged = vec![json!({ "type": "text", "text": existing.clone() })];
                    merged.extend(parts);
                    last["content"] = Value::Array(merged);
                    return;
                }
                Some(Value::Array(arr)) => {
                    arr.extend(parts);
                    return;
                }
                _ => {}
            }
        }
    }
    msgs.push(json!({ "role": "user", "content": parts }));
}

/// Convert session_turns into standard OpenAI multi-turn multimodal messages (system + user / assistant / tool).
fn build_openai_messages(system_prompt: &str, bundle: &Value, _action_only_mode: bool) -> Vec<Value> {
    let mut msgs = vec![json!({
        "role": "system",
        "content": build_system_context(system_prompt, bundle),
    })];
    let active_visuals = bundle["active_visuals"].as_object();

    let mut emitted_tool_call_ids: std::collections::HashSet<String> = std::collections::HashSet::new();
    if let Some(turns) = bundle["session_turns"].as_array() {
        let paired_call_ids = collect_paired_call_ids(turns, true);
        for (turn_idx, turn) in turns.iter().enumerate() {
            let kind = turn["kind"].as_str().unwrap_or("");
            let p = &turn["payload"];
            match kind {
                "user_msg" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        msgs.push(json!({ "role": "user", "content": txt }));
                    }
                }
                "task_start" => {
                    if let Some(goal) = p["goal"].as_str().filter(|s| !s.trim().is_empty()) {
                        msgs.push(json!({ "role": "user", "content": goal }));
                    }
                }
                "harness_ready_pose" => {
                    if let Some(note) = p["note"].as_str().filter(|s| !s.trim().is_empty()) {
                        msgs.push(json!({ "role": "user", "content": format!("[Harness 起始姿态] {note}") }));
                    }
                }
                "visual_obs" => {
                    if let Some(vid) = p["visual_id"].as_u64() {
                        if let Some(snap) = active_visuals.and_then(|m| m.get(&vid.to_string())) {
                            if let Some(frames) = snap["frames"].as_array().filter(|a| !a.is_empty()) {
                                let caption = snap["caption"].as_str().unwrap_or("[实时视觉观测]");
                                let after_tool = msgs
                                    .last()
                                    .and_then(|m| m["role"].as_str())
                                    == Some("tool");
                                append_openai_visual_parts(&mut msgs, caption, frames, after_tool);
                            }
                        }
                    }
                }
                "assistant_reply" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        msgs.push(json!({ "role": "assistant", "content": txt }));
                    }
                }
                "assistant_tool_calls" => {
                    if let Some(tcs) = p["tool_calls"].as_array().filter(|a| !a.is_empty()) {
                        let mut openai_tcs = Vec::new();
                        for tc in tcs {
                            let id = tc["id"].as_str().unwrap_or("").to_string();
                            // Strict Chat Completions invariant: every assistant tool_call MUST have an
                            // adjacent role="tool" message immediately following it.
                            if id.is_empty()
                                || !paired_call_ids.contains(&(turn_idx, id.clone()))
                                || !emitted_tool_call_ids.insert(id.clone())
                            {
                                continue;
                            }
                            let name = tc["name"].as_str().unwrap_or("");
                            let args_str = serde_json::to_string(&tc["arguments"])
                                .unwrap_or_else(|_| "{}".into());
                            openai_tcs.push(json!({
                                "id": id,
                                "type": "function",
                                "function": { "name": name, "arguments": args_str }
                            }));
                        }
                        if !openai_tcs.is_empty() {
                            let content = p["text"]
                                .as_str()
                                .filter(|s| !s.trim().is_empty())
                                .map(|s| json!(s))
                                .unwrap_or(Value::Null);
                            msgs.push(json!({
                                "role": "assistant",
                                "content": content,
                                "tool_calls": openai_tcs,
                            }));
                        } else if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                            msgs.push(json!({ "role": "assistant", "content": txt }));
                        }
                    }
                }
                "action_result" => {
                    let call_id = p["call_id"].as_str().unwrap_or("");
                    let tool_name = p["tool"].as_str().unwrap_or("tool");
                    let res_str = serde_json::to_string(&p["result"])
                        .unwrap_or_else(|_| "{}".into());
                    if !call_id.is_empty() && emitted_tool_call_ids.remove(call_id) {
                        msgs.push(json!({
                            "role": "tool",
                            "tool_call_id": call_id,
                            "name": tool_name,
                            "content": res_str,
                        }));
                    } else {
                        msgs.push(json!({
                            "role": "user",
                            "content": format!("[工具 {tool_name} 返回结果]: {res_str}"),
                        }));
                    }
                }
                "interrupt" => {
                    let reason = p["reason"].as_str().unwrap_or("stopped");
                    msgs.push(json!({
                        "role": "user",
                        "content": format!("[系统事件] 上一动作已被打断并急停 ({reason})。"),
                    }));
                }
                _ => {}
            }
        }
    }

    // Ensure at least one user turn exists (e.g. connectivity test)
    if msgs.len() == 1 {
        msgs.push(json!({ "role": "user", "content": "ping" }));
    }
    msgs
}

/// Convert session_turns into standard Gemini multi-turn multimodal contents.
fn build_gemini_contents(system_prompt: &str, bundle: &Value) -> (String, Vec<Value>) {
    let sys_full = build_system_context(system_prompt, bundle);
    let active_visuals = bundle["active_visuals"].as_object();
    let mut contents: Vec<Value> = Vec::new();
    let mut emitted_gemini_call_ids: std::collections::HashSet<String> = std::collections::HashSet::new();
    if let Some(turns) = bundle["session_turns"].as_array() {
        let paired_call_ids = collect_paired_call_ids(turns, true);
        for (turn_idx, turn) in turns.iter().enumerate() {
            let kind = turn["kind"].as_str().unwrap_or("");
            let p = &turn["payload"];
            match kind {
                "user_msg" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        contents.push(json!({ "role": "user", "parts": [{ "text": txt }] }));
                    }
                }
                "task_start" => {
                    if let Some(goal) = p["goal"].as_str().filter(|s| !s.trim().is_empty()) {
                        contents.push(json!({ "role": "user", "parts": [{ "text": goal }] }));
                    }
                }
                "harness_ready_pose" => {
                    if let Some(note) = p["note"].as_str().filter(|s| !s.trim().is_empty()) {
                        contents.push(json!({ "role": "user", "parts": [{ "text": format!("[Harness 起始姿态] {note}") }] }));
                    }
                }
                "visual_obs" => {
                    if let Some(vid) = p["visual_id"].as_u64() {
                        if let Some(snap) = active_visuals.and_then(|m| m.get(&vid.to_string())) {
                            if let Some(frames) = snap["frames"].as_array().filter(|a| !a.is_empty()) {
                                let caption = snap["caption"].as_str().unwrap_or("[实时视觉观测]");
                                let mut parts = vec![json!({ "text": caption })];
                                for f in frames {
                                    if let Some(b64) = f["b64"].as_str().filter(|s| !s.is_empty()) {
                                        let mime = f["mime_type"].as_str().unwrap_or("image/jpeg");
                                        parts.push(json!({
                                            "inlineData": { "mimeType": mime, "data": b64 }
                                        }));
                                    }
                                }
                                if parts.len() > 1 {
                                    if let Some(last) = contents.last_mut() {
                                        if last["role"].as_str() == Some("user") {
                                            if let Some(arr) = last["parts"].as_array_mut() {
                                                arr.extend(parts);
                                                continue;
                                            }
                                        }
                                    }
                                    contents.push(json!({ "role": "user", "parts": parts }));
                                }
                            }
                        }
                    }
                }
                "assistant_reply" => {
                    if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                        contents.push(json!({ "role": "model", "parts": [{ "text": txt }] }));
                    }
                }
                "assistant_tool_calls" => {
                    if let Some(tcs) = p["tool_calls"].as_array().filter(|a| !a.is_empty()) {
                        let mut parts: Vec<Value> = Vec::new();
                        for tc in tcs {
                            let id = tc["id"].as_str().unwrap_or("").to_string();
                            if !id.is_empty()
                                && (!paired_call_ids.contains(&(turn_idx, id.clone()))
                                    || !emitted_gemini_call_ids.insert(id))
                            {
                                continue;
                            }
                            parts.push(json!({
                                "functionCall": {
                                    "name": tc["name"],
                                    "args": tc["arguments"]
                                }
                            }));
                        }
                        if !parts.is_empty() {
                            contents.push(json!({ "role": "model", "parts": parts }));
                        } else if let Some(txt) = p["text"].as_str().filter(|s| !s.trim().is_empty()) {
                            contents.push(json!({ "role": "model", "parts": [{ "text": txt }] }));
                        }
                    }
                }
                "action_result" => {
                    let call_id = p["call_id"].as_str().unwrap_or("");
                    let tool_name = p["tool"].as_str().unwrap_or("tool");
                    if call_id.is_empty() || emitted_gemini_call_ids.remove(call_id) {
                        contents.push(json!({
                            "role": "user",
                            "parts": [{
                                "functionResponse": {
                                    "name": tool_name,
                                    "response": p["result"]
                                }
                            }]
                        }));
                    } else {
                        let res_str = serde_json::to_string(&p["result"]).unwrap_or_else(|_| "{}".into());
                        contents.push(json!({
                            "role": "user",
                            "parts": [{ "text": format!("[工具 {tool_name} 返回结果]: {res_str}") }]
                        }));
                    }
                }
                _ => {}
            }
        }
    }
    if contents.is_empty() {
        contents.push(json!({ "role": "user", "parts": [{ "text": "ping" }] }));
    }
    (sys_full, contents)
}

fn effective_timeout_secs(configured: u64, thinking: &ThinkingLevel) -> u64 {
    let floor = match thinking {
        ThinkingLevel::High => 120,
        ThinkingLevel::Medium => 90,
        ThinkingLevel::Off | ThinkingLevel::Minimal | ThinkingLevel::Low => 60,
    };
    configured.max(floor).clamp(15, 180)
}

fn is_retryable_llm_error(err: &str) -> bool {
    if err.contains("llm_http_timeout") {
        return true;
    }
    if err.starts_with("curl_failed:") {
        let lower = err.to_ascii_lowercase();
        return lower.contains("(28)")
            || lower.contains("timed out")
            || lower.contains("(6)")
            || lower.contains("(7)")
            || lower.contains("(35)")
            || lower.contains("(52)")
            || lower.contains("(55)")
            || lower.contains("(56)")
            || lower.contains("reset by peer")
            || lower.contains("empty reply");
    }
    for code in ["408", "429", "500", "502", "503", "504"] {
        if err.starts_with(&format!("llm_http_{code}:")) {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timeout_scales_with_thinking_level() {
        assert_eq!(effective_timeout_secs(45, &ThinkingLevel::Low), 60);
        assert_eq!(effective_timeout_secs(45, &ThinkingLevel::Medium), 90);
        assert_eq!(effective_timeout_secs(45, &ThinkingLevel::High), 120);
        assert_eq!(effective_timeout_secs(150, &ThinkingLevel::Low), 150);
        assert_eq!(effective_timeout_secs(300, &ThinkingLevel::High), 180);
    }

    #[test]
    fn retryable_error_classification_is_safe() {
        assert!(is_retryable_llm_error(
            "curl_failed:curl: (28) Operation timed out after 45001 milliseconds with 0 bytes received"
        ));
        assert!(is_retryable_llm_error("llm_http_timeout"));
        assert!(is_retryable_llm_error("llm_http_429:rate limit"));
        assert!(is_retryable_llm_error("llm_http_502:bad gateway"));
        assert!(is_retryable_llm_error("llm_http_503:unavailable"));
        assert!(!is_retryable_llm_error("llm_http_401:invalid api key"));
        assert!(!is_retryable_llm_error("llm_http_400:bad request"));
        assert!(!is_retryable_llm_error("llm_html_response_not_api"));
    }

    #[test]
    fn bedrock_thinking_params_omit_off_and_map_efforts() {
        let profile = ModelProfile {
            id: "bedrock-test".into(),
            name: "Bedrock Test".into(),
            provider: ModelProvider::AmazonBedrock,
            aws_region: Some("us-east-1".into()),
            base_url: String::new(),
            model: "openai.gpt-oss-120b-1:0".into(),
            api_key: None,
            api_key_env: None,
            default_thinking_level: ThinkingLevel::Low,
            max_output_tokens: 512,
            temperature: 0.1,
            supports_vision: true,
            timeout_secs: 45,
            duplex_endpoint: None,
        };
        let mut body_off = json!({ "model": profile.model });
        apply_openai_thinking_params(&mut body_off, &profile, &ThinkingLevel::Off);
        assert!(body_off.get("reasoning_effort").is_none());

        let mut body_min = json!({ "model": profile.model });
        apply_openai_thinking_params(&mut body_min, &profile, &ThinkingLevel::Minimal);
        assert_eq!(body_min["reasoning_effort"], json!("low"));

        let mut body_high = json!({ "model": profile.model });
        apply_openai_thinking_params(&mut body_high, &profile, &ThinkingLevel::High);
        assert_eq!(body_high["reasoning_effort"], json!("high"));

        let dummy_tools = vec![json!({
            "type": "function",
            "function": {"name": "ping", "description": "ping", "parameters": {"type": "object"}}
        })];
        assert!(should_use_openai_responses(&profile, &dummy_tools));
        assert!(!should_use_openai_responses(&profile, &[]));
    }

    #[test]
    fn openai_responses_input_and_reply_roundtrip() {
        let bundle = json!({
            "slam_always_injected": {},
            "active_visuals": {
                "1": {
                    "caption": "front frame",
                    "frames": [{"mime_type": "image/jpeg", "b64": "AAAA"}]
                }
            },
            "session_turns": [
                {"kind": "user_msg", "payload": {"text": "抓苹果"}},
                {"kind": "visual_obs", "payload": {"visual_id": 1}},
                {"kind": "assistant_tool_calls", "payload": {"tool_calls": [{"id": "call_1", "name": "x2_ik_locate_target", "arguments": {"target": "apple"}}]}},
                {"kind": "action_result", "payload": {"call_id": "call_1", "tool": "x2_ik_locate_target", "result": {"ok": true}}}
            ]
        });
        let (_inst, items) = build_openai_responses_input("sys", &bundle);
        assert_eq!(items.len(), 3); // merged user+visual, function_call, function_call_output
        assert_eq!(items[0]["content"][2]["type"], "input_image");
        assert_eq!(items[1]["type"], "function_call");
        assert_eq!(items[2]["type"], "function_call_output");
        assert_eq!(items[2]["call_id"], "call_1");

        let resp_tc = json!({
            "error": null,
            "output": [{
                "type": "function_call",
                "call_id": "call_f89",
                "name": "get_ping",
                "arguments": "{\"msg\":\"hi\"}"
            }]
        });
        let r1 = parse_openai_responses_reply(&resp_tc, ThinkingLevel::Low).unwrap();
        assert_eq!(r1.tool_calls.len(), 1);
        assert_eq!(r1.tool_calls[0].id, "call_f89");
        assert_eq!(r1.tool_calls[0].arguments["msg"], "hi");

        let resp_msg = json!({
            "error": null,
            "output": [{
                "type": "message",
                "role": "assistant",
                "content": [{"type": "output_text", "text": "done"}]
            }]
        });
        let r2 = parse_openai_responses_reply(&resp_msg, ThinkingLevel::Low).unwrap();
        assert_eq!(r2.text, "done");
        assert!(r2.tool_calls.is_empty());
    }

    #[test]
    fn orphan_function_calls_are_stripped_across_all_providers() {
        // Reproduces HTTP 400 "No tool output found for function call call_orphan_finish"
        // when a previous turn ended with finish_task or was interrupted mid-tool-call.
        let bundle = json!({
            "slam_always_injected": {},
            "active_visuals": {},
            "session_turns": [
                {"kind": "user_msg", "payload": {"text": "上一轮任务"}},
                {"kind": "assistant_tool_calls", "payload": {"tool_calls": [
                    {"id": "call_ok", "name": "x2_ik_locate_target", "arguments": {"target": "apple"}}
                ]}},
                {"kind": "action_result", "payload": {"call_id": "call_ok", "tool": "x2_ik_locate_target", "result": {"ok": true}}},
                {"kind": "assistant_tool_calls", "payload": {"tool_calls": [
                    {"id": "call_orphan_finish", "name": "finish_task", "arguments": {"status": "completed"}},
                    {"id": "call_ok", "name": "x2_ik_locate_target", "arguments": {"target": "dup_unanswered"}}
                ]}},
                {"kind": "user_msg", "payload": {"text": "前面纸箱上有一个苹果，用手抓起来"}}
            ]
        });

        // 1) OpenAI Responses API: every function_call must have an exact 1-to-1 function_call_output
        let (_inst, items) = build_openai_responses_input("sys", &bundle);
        let fc_ids: Vec<&str> = items
            .iter()
            .filter(|it| it["type"] == "function_call")
            .filter_map(|it| it["call_id"].as_str())
            .collect();
        let fco_ids: Vec<&str> = items
            .iter()
            .filter(|it| it["type"] == "function_call_output")
            .filter_map(|it| it["call_id"].as_str())
            .collect();
        assert_eq!(fc_ids, vec!["call_ok"]);
        assert_eq!(fco_ids, vec!["call_ok"]);

        // 2) OpenAI Chat Completions API: orphan tool_call must not appear
        let msgs = build_openai_messages("sys", &bundle, true);
        let chat_tc_ids: Vec<&str> = msgs
            .iter()
            .filter_map(|m| m["tool_calls"].as_array())
            .flatten()
            .filter_map(|tc| tc["id"].as_str())
            .collect();
        let chat_tool_ids: Vec<&str> = msgs
            .iter()
            .filter(|m| m["role"] == "tool")
            .filter_map(|m| m["tool_call_id"].as_str())
            .collect();
        assert_eq!(chat_tc_ids, vec!["call_ok"]);
        assert_eq!(chat_tool_ids, vec!["call_ok"]);

        // 3) Gemini API: orphan functionCall must not appear
        let (_gsys, gcontents) = build_gemini_contents("sys", &bundle);
        let g_fc_names: Vec<&str> = gcontents
            .iter()
            .filter_map(|c| c["parts"].as_array())
            .flatten()
            .filter_map(|p| p["functionCall"]["name"].as_str())
            .collect();
        let g_fr_names: Vec<&str> = gcontents
            .iter()
            .filter_map(|c| c["parts"].as_array())
            .flatten()
            .filter_map(|p| p["functionResponse"]["name"].as_str())
            .collect();
        assert_eq!(g_fc_names, vec!["x2_ik_locate_target"]);
        assert_eq!(g_fr_names, vec!["x2_ik_locate_target"]);
    }
}

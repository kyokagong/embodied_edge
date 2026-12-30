use axum::body::Body;
use axum::http::{header, Method, Request, Uri};
use edge_core::x2::{
    X2LocomotionRequest, X2ManipulationSequenceRequest, X2ModeRequest, X2UpperBodyTargetRequest,
};
use http_body_util::BodyExt;
use serde::Serialize;
use serde_json::{json, Value};
use std::time::Duration;

#[derive(Clone, Debug)]
pub struct DuplexFrameResponse {
    pub jpeg: Vec<u8>,
    pub width: u32,
    pub height: u32,
    pub age_ms: u64,
    pub head_camera: String,
    pub camera_status: String,
}

/// Strongly-typed HTTP client for `control-core`, reusing `edge_core::x2` DTO validation.
#[derive(Clone)]
pub struct ControlCoreClient {
    base_url: String,
}

impl ControlCoreClient {
    pub fn new(base_url: impl Into<String>) -> Self {
        Self {
            base_url: base_url.into().trim_end_matches('/').to_string(),
        }
    }

    pub fn base_url(&self) -> &str {
        &self.base_url
    }

    async fn request_json(
        &self,
        method: Method,
        path: &str,
        body: Option<Vec<u8>>,
    ) -> Result<Value, String> {
        let full = format!("{}{}", self.base_url, path);
        let uri: Uri = full
            .parse()
            .map_err(|e| format!("invalid_control_core_uri:{full}:{e}"))?;
        let host = uri.host().ok_or("control_core_host_missing")?;
        let port = uri.port_u16().unwrap_or(8772);
        let addr = format!("{host}:{port}");

        let stream = tokio::time::timeout(
            Duration::from_secs(3),
            tokio::net::TcpStream::connect(&addr),
        )
        .await
        .map_err(|_| "control_core_connect_timeout".to_string())?
        .map_err(|e| format!("control_core_connect:{e}"))?;

        let (mut sender, conn) =
            hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
                .await
                .map_err(|e| format!("control_core_handshake:{e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });

        let mut builder = Request::builder()
            .method(method)
            .uri(path)
            .header(header::HOST, &addr);
        let req_body = if let Some(b) = body {
            builder = builder.header(header::CONTENT_TYPE, "application/json");
            Body::from(b)
        } else {
            Body::empty()
        };
        let req = builder
            .body(req_body)
            .map_err(|e| format!("control_core_req_build:{e}"))?;

        let resp = tokio::time::timeout(Duration::from_secs(8), sender.send_request(req))
            .await
            .map_err(|_| "control_core_request_timeout".to_string())?
            .map_err(|e| format!("control_core_request:{e}"))?;

        let status = resp.status();
        let bytes = http_body_util::Limited::new(resp.into_body(), 4 * 1024 * 1024)
            .collect()
            .await
            .map_err(|e| format!("control_core_body:{e}"))?
            .to_bytes();

        let parsed: Value = serde_json::from_slice(&bytes)
            .unwrap_or_else(|_| json!({ "raw": String::from_utf8_lossy(&bytes) }));
        if !status.is_success() {
            let err_msg = parsed["error"]
                .as_str()
                .map(str::to_string)
                .unwrap_or_else(|| format!("http_{}", status.as_u16()));
            return Err(format!("control_core_{}:{err_msg}", status.as_u16()));
        }
        Ok(parsed)
    }

    pub async fn get_capabilities(&self) -> Result<Value, String> {
        self.request_json(Method::GET, "/v1/capabilities", None)
            .await
    }

    pub async fn get_telemetry(&self) -> Result<Value, String> {
        self.request_json(Method::GET, "/v1/x2/telemetry", None)
            .await
    }

    pub async fn get_lidar_bev(&self) -> Result<Value, String> {
        self.request_json(Method::GET, "/v1/x2/lidar/bev", None)
            .await
    }

    pub async fn get_leg_odom(&self) -> Result<Value, String> {
        self.request_json(Method::GET, "/v1/x2/odom", None).await
    }

    /// Fetch raw JPEG bytes directly from `/v1/x2/vision/duplex_frame.jpg` (zero Base64 overhead).
    pub async fn get_duplex_frame_jpeg(
        &self,
        profile: &str,
        layout: &str,
        head: &str,
        grid: bool,
        quality: u8,
    ) -> Result<DuplexFrameResponse, String> {
        let path = format!(
            "/v1/x2/vision/duplex_frame.jpg?profile={profile}&layout={layout}&head={head}&grid={}&quality={quality}",
            if grid { 1 } else { 0 }
        );
        let full = format!("{}{}", self.base_url, path);
        let uri: Uri = full
            .parse()
            .map_err(|e| format!("invalid_control_core_uri:{full}:{e}"))?;
        let host = uri.host().ok_or("control_core_host_missing")?;
        let port = uri.port_u16().unwrap_or(8772);
        let addr = format!("{host}:{port}");

        let stream = tokio::time::timeout(
            Duration::from_secs(2),
            tokio::net::TcpStream::connect(&addr),
        )
        .await
        .map_err(|_| "control_core_connect_timeout".to_string())?
        .map_err(|e| format!("control_core_connect:{e}"))?;

        let (mut sender, conn) =
            hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
                .await
                .map_err(|e| format!("control_core_handshake:{e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });

        let req = Request::builder()
            .method(Method::GET)
            .uri(&path)
            .header(header::HOST, &addr)
            .body(Body::empty())
            .map_err(|e| format!("control_core_req_build:{e}"))?;

        let resp = tokio::time::timeout(Duration::from_secs(3), sender.send_request(req))
            .await
            .map_err(|_| "duplex_frame_timeout".to_string())?
            .map_err(|e| format!("duplex_frame_request:{e}"))?;

        let status = resp.status();
        let hdr = |name: &str| -> String {
            resp.headers()
                .get(name)
                .and_then(|v| v.to_str().ok())
                .unwrap_or("")
                .to_string()
        };
        let width = hdr("x-frame-width").parse::<u32>().unwrap_or(0);
        let height = hdr("x-frame-height").parse::<u32>().unwrap_or(0);
        let age_ms = hdr("x-frame-age-ms").parse::<u64>().unwrap_or(0);
        let head_camera = hdr("x-head-camera");
        let camera_status = hdr("x-camera-status");

        let bytes = http_body_util::Limited::new(resp.into_body(), 2 * 1024 * 1024)
            .collect()
            .await
            .map_err(|e| format!("duplex_frame_body:{e}"))?
            .to_bytes();

        if !status.is_success() {
            return Err(format!(
                "duplex_frame_{}:{}",
                status.as_u16(),
                String::from_utf8_lossy(&bytes)
            ));
        }
        if bytes.len() < 4 || bytes[0] != 0xFF || bytes[1] != 0xD8 {
            return Err("duplex_frame_invalid_jpeg".to_string());
        }
        Ok(DuplexFrameResponse {
            jpeg: bytes.to_vec(),
            width,
            height,
            age_ms,
            head_camera,
            camera_status,
        })
    }

    pub async fn get_llm_vision_snapshot(
        &self,
        cameras: &[String],
        max_w: u32,
        grid: bool,
        rotate_rgbd: bool,
    ) -> Result<Value, String> {
        self.get_llm_vision_snapshot_with_overlay(cameras, max_w, grid, rotate_rgbd, None)
            .await
    }

    pub async fn get_llm_vision_snapshot_with_overlay(
        &self,
        cameras: &[String],
        max_w: u32,
        grid: bool,
        rotate_rgbd: bool,
        observer_overlay: Option<(&str, Option<&str>, Option<&str>)>,
    ) -> Result<Value, String> {
        let cams = cameras.join(",");
        let mut path = format!(
            "/v1/x2/vision/llm_snapshot?cameras={cams}&max_w={max_w}&grid={}&rotate_rgbd={}",
            if grid { 1 } else { 0 },
            if rotate_rgbd { 1 } else { 0 },
        );
        if let Some((obs_cam, obs_axes, obs_tcp)) = observer_overlay {
            path.push_str(&format!("&obs_cam={obs_cam}"));
            if let Some(axes) = obs_axes {
                path.push_str(&format!("&obs_axes={axes}"));
            }
            if let Some(tcp) = obs_tcp {
                path.push_str(&format!("&obs_tcp={tcp}"));
            }
        }
        self.request_json(Method::GET, &path, None).await
    }

    async fn post_json<T: Serialize>(&self, path: &str, payload: &T) -> Result<Value, String> {
        let bytes = serde_json::to_vec(payload).map_err(|e| format!("serialize:{e}"))?;
        self.request_json(Method::POST, path, Some(bytes)).await
    }

    pub async fn set_mode(&self, req: &X2ModeRequest) -> Result<Value, String> {
        req.validate()?;
        self.post_json("/v1/x2/mode", req).await
    }

    pub async fn send_locomotion(&self, req: &X2LocomotionRequest) -> Result<Value, String> {
        req.validate()?;
        self.post_json("/v1/skills/locomotion", req).await
    }

    pub async fn send_upper_body_target(
        &self,
        req: &X2UpperBodyTargetRequest,
    ) -> Result<Value, String> {
        req.validate()?;
        self.post_json("/v1/x2/upper_body/target", req).await
    }

    pub async fn send_manipulation_sequence(
        &self,
        req: &X2ManipulationSequenceRequest,
    ) -> Result<Value, String> {
        req.validate()?;
        self.post_json("/v1/skills/manipulation/sequence", req)
            .await
    }

    pub async fn stop(&self, request_id: &str, reason: &str) -> Result<Value, String> {
        self.post_json(
            "/v1/stop",
            &json!({ "request_id": request_id, "reason": reason }),
        )
        .await
    }

    pub async fn list_maps(&self) -> Result<Value, String> {
        self.request_json(Method::GET, "/v1/x2/maps", None).await
    }

    pub async fn query_map_objects(&self, map_id: u64, query: Option<&str>) -> Result<Value, String> {
        let path = match query.map(str::trim).filter(|s| !s.is_empty()) {
            Some(q) => {
                let enc: String = q
                    .bytes()
                    .map(|b| {
                        if b.is_ascii_alphanumeric() || b"-_.~".contains(&b) {
                            (b as char).to_string()
                        } else {
                            format!("%{b:02X}")
                        }
                    })
                    .collect();
                format!("/v1/x2/maps/{map_id}/objects?query={enc}")
            }
            None => format!("/v1/x2/maps/{map_id}/objects"),
        };
        self.request_json(Method::GET, &path, None).await
    }

    pub async fn navigate_to_pose(&self, payload: &Value) -> Result<Value, String> {
        self.post_json("/v1/skills/navigate", payload).await
    }

    pub async fn navigate_to_object(&self, payload: &Value) -> Result<Value, String> {
        self.post_json("/v1/skills/navigate/object", payload).await
    }

    pub async fn start_explore_mapping(&self, payload: &Value) -> Result<Value, String> {
        self.post_json("/v1/x2/slam/explore/start", payload).await
    }

    pub async fn stop_explore_mapping(&self, save_map: bool) -> Result<Value, String> {
        self.post_json("/v1/x2/slam/explore/stop", &json!({ "save_map": save_map }))
            .await
    }

    pub async fn neutral_stand(&self) -> Result<Value, String> {
        // Neutral stand can take up to ~10s (arm stow + STAND_DEFAULT settle)
        let full = format!("{}/v1/x2/neutral_stand", self.base_url);
        let uri: Uri = full
            .parse()
            .map_err(|e| format!("invalid_control_core_uri:{full}:{e}"))?;
        let host = uri.host().ok_or("control_core_host_missing")?;
        let port = uri.port_u16().unwrap_or(8772);
        let addr = format!("{host}:{port}");
        let stream = tokio::time::timeout(
            Duration::from_secs(3),
            tokio::net::TcpStream::connect(&addr),
        )
        .await
        .map_err(|_| "control_core_connect_timeout".to_string())?
        .map_err(|e| format!("control_core_connect:{e}"))?;
        let (mut sender, conn) =
            hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
                .await
                .map_err(|e| format!("control_core_handshake:{e}"))?;
        tokio::spawn(async move {
            let _ = conn.await;
        });
        let req = Request::builder()
            .method(Method::POST)
            .uri("/v1/x2/neutral_stand")
            .header(header::HOST, &addr)
            .header(header::CONTENT_TYPE, "application/json")
            .body(Body::from("{\"interrupt_agent\":false,\"open_claws\":true}"))
            .map_err(|e| format!("control_core_req_build:{e}"))?;
        let resp = tokio::time::timeout(Duration::from_secs(18), sender.send_request(req))
            .await
            .map_err(|_| "neutral_stand_timeout".to_string())?
            .map_err(|e| format!("control_core_request:{e}"))?;
        let status = resp.status();
        let bytes = http_body_util::Limited::new(resp.into_body(), 1024 * 1024)
            .collect()
            .await
            .map_err(|e| format!("control_core_body:{e}"))?
            .to_bytes();
        let parsed: Value = serde_json::from_slice(&bytes)
            .unwrap_or_else(|_| json!({ "raw": String::from_utf8_lossy(&bytes) }));
        if !status.is_success() {
            return Err(format!("neutral_stand_{}:{parsed}", status.as_u16()));
        }
        Ok(parsed)
    }
}

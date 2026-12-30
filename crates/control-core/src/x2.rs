//! Lingxi X2 Phase 1 HTTP API, console asset host, and read-only vision/LiDAR streaming proxy.
//!
//! Architecture boundary:
//! - Every control command goes strictly `control-core` -> `policy-runner` (`x2-passthrough`) -> `x2-sdk-server`.
//! - `control-core` never touches ROS 2, AimDK, or ONNX directly.
//! - High-bandwidth vision MJPEG and LiDAR BEV SSE streams are read-only reverse proxied from `x2-sdk-server` (127.0.0.1:9741).
use crate::{blinkmorph::ControlService, policy_remote::X2PolicyClient};
use axum::{
    body::{to_bytes, Body},
    extract::{Path as AxumPath, Query, Request, State},
    http::{header, HeaderMap, StatusCode},
    response::{IntoResponse, Redirect, Response},
    routing::{any, get, post},
    Json, Router,
};
use edge_core::{policy_rpc::{read_frame, write_frame}, x2::*, x2_nav::*};
use http_body_util::BodyExt;
use serde::Deserialize;
use serde_json::{json, Value};
use std::{
    collections::HashMap,
    fs::{self, File, OpenOptions},
    io::Write,
    os::unix::fs::OpenOptionsExt,
    path::PathBuf,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

const MAX_CMD_BODY_BYTES: usize = 16 * 1024;
const MAX_SEQ_BODY_BYTES: usize = 2 * 1024 * 1024;
const MAX_AGENT_BODY_BYTES: usize = 16 * 1024 * 1024;
/// Base forward AEB hard-brake standoff in `base_link` (pelvis) meters for creep (`vx <= 0.08 m/s`).
/// Accounting for bipedal stride leading-toe reach (~0.32-0.35 m ahead of pelvis), stopping at
/// 0.45 m guarantees >= 10 cm physical toe clearance before boxes/tables while keeping box-top
/// objects inside X2's 0.595 m arm reach.
const AEB_BASE_BRAKE_M: f64 = 0.45;
const AEB_REAR_BRAKE_M: f64 = 0.40;
const AEB_SIDE_BRAKE_M: f64 = 0.38;
const AEB_TURN_PROXIMITY_M: f64 = 0.44;
const AEB_TURN_MAX_WZ_NEAR: f64 = 0.35;
/// Additional dynamic braking margin per (m/s) above 0.08 m/s to absorb bipedal stopping-step glide.
const AEB_SPEED_MARGIN_S: f64 = 0.35;
/// Continuous linear deceleration zone: smoothly ramp max forward speed down from 0.24 m/s at 0.95 m
/// to 0.06 m/s as obstacle distance approaches 0.45 m, shrinking stopping glide to < 2 cm.
const AEB_SLOW_ZONE_M: f64 = 0.95;

fn aeb_max_vx_for_distance(d_m: f64) -> f64 {
    if d_m >= AEB_SLOW_ZONE_M {
        return 0.40;
    }
    ((d_m - AEB_BASE_BRAKE_M) * 0.45).clamp(0.06, 0.24)
}

fn aeb_hard_brake_distance_m(vx_m_s: f64) -> f64 {
    AEB_BASE_BRAKE_M + AEB_SPEED_MARGIN_S * (vx_m_s - 0.08).max(0.0)
}

#[derive(Clone, Debug)]
struct AebSnapshot {
    corridor_front_m: Option<f64>,
    corridor_rear_m: Option<f64>,
    corridor_left_m: Option<f64>,
    corridor_right_m: Option<f64>,
    nearest_footprint_m: Option<f64>,
    lidar_corridor_front_m: Option<f64>,
    floor_rgbd_front_m: Option<f64>,
    floor_dropoff: bool,
    stale: bool,
}

#[derive(Clone)]
pub struct X2ApiState {
    service: ControlService,
    policy: X2PolicyClient,
    media_base: String,
    agent_base: String,
    stereo_base: String,
    navi_socket: Option<PathBuf>,
    ops_log: Option<Arc<Mutex<File>>>,
    aeb_cache: Arc<Mutex<Option<(Instant, AebSnapshot)>>>,
}

impl X2ApiState {
    pub fn new(
        service: ControlService,
        policy: X2PolicyClient,
        media_base: String,
        log_dir: Option<PathBuf>,
    ) -> Self {
        let ops_log = log_dir.and_then(|dir| {
            fs::create_dir_all(&dir).ok()?;
            let file = OpenOptions::new()
                .create(true)
                .append(true)
                .mode(0o600)
                .open(dir.join("control-ops.jsonl"))
                .ok()?;
            Some(Arc::new(Mutex::new(file)))
        });
        Self {
            service,
            policy,
            media_base,
            agent_base: "http://127.0.0.1:8780".to_string(),
            stereo_base: "http://127.0.0.1:9745".to_string(),
            navi_socket: None,
            ops_log,
            aeb_cache: Arc::new(Mutex::new(None)),
        }
    }

    pub fn with_agent_base(mut self, agent_base: String) -> Self {
        self.agent_base = agent_base;
        self
    }

    pub fn with_stereo_base(mut self, stereo_base: String) -> Self {
        self.stereo_base = stereo_base;
        self
    }

    pub fn with_navi_socket(mut self, navi_socket: Option<PathBuf>) -> Self {
        self.navi_socket = navi_socket;
        self
    }

    fn log_op(&self, entry: Value) {
        if let Some(lock) = &self.ops_log {
            if let Ok(mut f) = lock.lock() {
                let _ = writeln!(f, "{entry}");
                let _ = f.flush();
            }
        }
    }

    pub fn router(self) -> Router {
        Router::new()
            .route("/x2", get(|| async { Redirect::temporary("/console") }))
            .route("/v1/capabilities", get(capabilities))
            .route("/v1/x2/telemetry", get(telemetry))
            .route("/v1/x2/mode", post(set_mode))
            .route("/v1/skills/locomotion", post(locomotion))
            .route("/v1/x2/upper_body/target", post(upper_body_target))
            .route("/v1/skills/manipulation/sequence", post(manipulation_sequence))
            .route("/v1/stop", post(stop_and_stand))
            .route("/v1/x2/stop", post(stop_and_stand))
            .route("/v1/x2/neutral_stand", post(neutral_stand))
            .route("/v1/x2/media/stream", get(media_stream))
            .route("/v1/x2/vision/rgbd_depth/raw", get(vision_depth_raw))
            .route("/v1/x2/vision/rgbd_depth/info", get(vision_depth_info))
            .route("/v1/x2/vision/wrist_left_depth/raw", get(vision_wrist_left_depth_raw))
            .route("/v1/x2/vision/wrist_left_depth/info", get(vision_wrist_left_depth_info))
            .route("/v1/x2/vision/wrist_right_depth/raw", get(vision_wrist_right_depth_raw))
            .route("/v1/x2/vision/wrist_right_depth/info", get(vision_wrist_right_depth_info))
            .route("/v1/x2/vision/head_cameras/info", get(vision_head_cameras_info))
            .route("/v1/x2/vision/llm_snapshot", get(vision_llm_snapshot))
            .route("/v1/x2/vision/duplex_frame.jpg", get(vision_duplex_frame))
            .route("/v1/x2/vision/{stream}/stream.mjpeg", get(vision_mjpeg))
            .route("/v1/x2/vision/{stream}/frame.jpg", get(vision_frame))
            .route("/v1/x2/lidar/stream", get(lidar_stream))
            .route("/v1/x2/lidar/bev", get(lidar_bev))
            .route("/v1/x2/odom", get(x2_odom))
            .route("/v1/x2/lidar/obstacles_3d", get(lidar_obstacles_3d))
            .route("/v1/x2/lidar/dense_3d", get(lidar_dense_3d))
            .route("/v1/x2/perception/stereo/status", get(perception_stereo_status))
            .route("/v1/x2/perception/stereo/infer_bgr", post(perception_stereo_infer_bgr))
            .route("/v1/x2/perception/obstacles", get(perception_obstacles))
            .route("/v1/x2/perception/scan_once", post(navi_perception_scan_once))
            .route("/v1/x2/maps", get(navi_list_maps))
            .route("/v1/x2/maps/{map_id}", get(navi_get_map).delete(navi_delete_map))
            .route("/v1/x2/maps/{map_id}/image.png", get(navi_map_image_png))
            .route("/v1/x2/maps/{map_id}/objects", get(navi_list_objects))
            .route("/v1/x2/maps/{map_id}/objects/{object_id}/crop.jpg", get(navi_object_crop))
            .route("/v1/x2/slam/mapping/start", post(navi_mapping_start))
            .route("/v1/x2/slam/mapping/stop", post(navi_mapping_stop))
            .route("/v1/x2/slam/explore/start", post(navi_explore_start))
            .route("/v1/x2/slam/explore/stop", post(navi_explore_stop))
            .route("/v1/x2/slam/explore/resume", post(navi_explore_resume))
            .route("/v1/x2/slam/relocalize", post(navi_relocalize))
            .route("/v1/skills/navigate", post(navi_navigate))
            .route("/v1/skills/navigate/object", post(navi_navigate_object))
            .route("/v1/x2/nav/pause", post(navi_pause))
            .route("/v1/x2/nav/resume", post(navi_resume))
            .route("/v1/x2/nav/stop", post(navi_stop))
            .route("/v1/agent/{*path}", any(proxy_agent))
            .with_state(self)
    }
}

fn secure_headers(mut r: Response) -> Response {
    let h = r.headers_mut();
    h.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    h.insert("x-content-type-options", "nosniff".parse().unwrap());
    h.insert(
        "content-security-policy",
        "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data: blob:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'"
            .parse()
            .unwrap(),
    );
    r
}

fn json_resp(code: StatusCode, val: Value) -> Response {
    secure_headers((code, Json(val)).into_response())
}

fn err_resp(code: StatusCode, err: impl AsRef<str>) -> Response {
    json_resp(code, json!({ "error": err.as_ref() }))
}

fn map_policy_error(e: String) -> Response {
    if e == "runtime_read_only" {
        return err_resp(StatusCode::FORBIDDEN, e);
    }
    if e == "policy_service_unavailable" || e == "runtime_service_disconnected" || e.starts_with("x2_runtime_connect") {
        return err_resp(StatusCode::SERVICE_UNAVAILABLE, e);
    }
    if e.starts_with("invalid_")
        || e.starts_with("non_finite_")
        || e.starts_with("empty_")
        || e.contains("out of URDF bounds")
        || e.contains("must be")
        || e.contains("frame[")
    {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    err_resp(StatusCode::CONFLICT, e)
}

async fn read_json<T: serde::de::DeserializeOwned>(
    req: Request<Body>,
    limit: usize,
) -> Result<T, Response> {
    if req
        .headers()
        .get(header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .is_none_or(|v| v.split(';').next().map(str::trim) != Some("application/json"))
    {
        return Err(err_resp(
            StatusCode::UNSUPPORTED_MEDIA_TYPE,
            "application/json required",
        ));
    }
    let bytes = tokio::time::timeout(Duration::from_secs(3), to_bytes(req.into_body(), limit))
        .await
        .map_err(|_| err_resp(StatusCode::REQUEST_TIMEOUT, "request_body_timeout"))?
        .map_err(|_| err_resp(StatusCode::PAYLOAD_TOO_LARGE, "request_body_too_large"))?;
    serde_json::from_slice(&bytes)
        .map_err(|e| err_resp(StatusCode::UNPROCESSABLE_ENTITY, format!("invalid_json: {e}")))
}

fn hand_type_label(t: u8) -> &'static str {
    match t {
        HAND_TYPE_OMNIPICKER_CLAW => "OmniPicker",
        HAND_TYPE_NIMBLE => "NimbleHand",
        3 => "LeisaiNimbleHand",
        4 => "LiteSHand",
        HAND_TYPE_NONE => "None",
        _ => "Unknown",
    }
}

async fn capabilities(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let (policy_connected, snap_opt) = s.policy.cached_snapshot();
    let rt = snap_opt.as_ref().and_then(|p| p.runtime.as_ref());
    let policy_service = match (policy_connected, snap_opt.as_ref()) {
        (true, Some(p)) => json!({
            "connected": true,
            "mode": p.policy_service.mode,
            "model_loaded": false,
            "warmup_completed": false,
            "loaded_policy": null,
            "instance_id": p.policy_service.instance_id,
            "pid": p.policy_service.pid,
            "engine": p.policy_service.engine,
            "contract": p.policy_service.contract,
        }),
        _ => json!({
            "connected": false,
            "mode": "passthrough",
            "model_loaded": false,
            "warmup_completed": false,
            "loaded_policy": null,
            "instance_id": null,
            "pid": null,
            "engine": "passthrough",
            "contract": CONTRACT,
        }),
    };
    let mut blockers = snap_opt
        .as_ref()
        .map(|p| p.blockers.clone())
        .unwrap_or_default();
    if !policy_connected && !blockers.iter().any(|b| b == "policy_service_unavailable") {
        blockers.insert(0, "policy_service_unavailable".into());
    }
    let left_ht = rt.map(|r| r.mc.left_hand_type).unwrap_or(0);
    let right_ht = rt.map(|r| r.mc.right_hand_type).unwrap_or(0);
    let vision_streams: Vec<Value> = [
        ("rgbd_rgb", "前视 RGB-D 彩色", "/aima/hal/sensor/rgbd_head_front/rgb_image/compressed"),
        ("front_center", "头部前视居中 RGB", "/aima/hal/sensor/rgb_head_front_center/rgb_image/compressed"),
        ("rear", "头部后视 RGB", "/aima/hal/sensor/rgb_head_rear/rgb_image/compressed"),
        ("stereo_left", "前视双目左 RGB", "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed"),
        ("stereo_right", "前视双目右 RGB", "/aima/hal/sensor/stereo_head_front_right/rgb_image/compressed"),
        ("wrist_left_rgb", "左夹爪 D405 RGB", "/aima/hal/sensor/rgbd_wrist_left/rgb_image/compressed"),
        ("wrist_right_rgb", "右夹爪 D405 RGB", "/aima/hal/sensor/rgbd_wrist_right/rgb_image/compressed"),
        ("rgbd_depth_color", "前视 RGB-D 深度伪彩", "/aima/hal/sensor/rgbd_head_front/depth_image"),
    ]
    .iter()
    .map(|(id, label, topic)| {
        json!({
            "id": id,
            "label": label,
            "topic": topic,
            "stream_url": format!("/v1/x2/vision/{id}/stream.mjpeg"),
            "frame_url": format!("/v1/x2/vision/{id}/frame.jpg"),
        })
    })
    .collect();

    json_resp(
        StatusCode::OK,
        json!({
            "schema": "embodied.x2.capabilities/v1",
            "robot_family": "x2",
            "robot_sn": rt.map(|r| r.robot_sn.as_str()).unwrap_or("unknown"),
            "sku": rt.map(|r| r.sku.as_str()).unwrap_or("X2 Ultra"),
            "firmware_version": rt.map(|r| r.firmware_version.as_str()).unwrap_or("v1.1.4"),
            "policy_service": policy_service,
            "runtime_connected": policy_connected && rt.is_some(),
            "runtime_read_only": snap_opt.as_ref().is_none_or(|p| p.runtime_read_only),
            "execution_available": policy_connected && snap_opt.as_ref().is_some_and(|p| p.execution_available),
            "hand_type": {
                "left": left_ht,
                "right": right_ht,
                "left_label": hand_type_label(left_ht),
                "right_label": hand_type_label(right_ht),
            },
            "speed_bounds": rt.map(|r| r.effective_speed_bounds).unwrap_or_default(),
            "config_speed_bounds": rt.map(|r| r.config_speed_bounds).unwrap_or_default(),
            "arm_joints": ARM_JOINT_NAMES,
            "arm_limits": ARM_URDF_LIMITS,
            "head_joints": HEAD_JOINT_NAMES,
            "head_limits": HEAD_URDF_LIMITS,
            "presets": ["hold", "stow", "ready_pick"],
            "vision_streams": vision_streams,
            "depth_raw": {
                "raw_url": "/v1/x2/vision/rgbd_depth/raw",
                "info_url": "/v1/x2/vision/rgbd_depth/info",
            },
            "agent": {
                "state_url": "/v1/agent/state",
                "events_url": "/v1/agent/events",
            },
            "lidar": {
                "topic": rt.map(|r| r.lidar.topic.as_str()).unwrap_or("/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling"),
                "stream_url": "/v1/x2/lidar/stream",
                "bev_url": "/v1/x2/lidar/bev",
            },
            "navigation": {
                "configured": s.navi_socket.is_some(),
                "maps_url": "/v1/x2/maps",
                "mapping_start_url": "/v1/x2/slam/mapping/start",
                "mapping_stop_url": "/v1/x2/slam/mapping/stop",
                "explore_start_url": "/v1/x2/slam/explore/start",
                "explore_stop_url": "/v1/x2/slam/explore/stop",
                "relocalize_url": "/v1/x2/slam/relocalize",
                "navigate_url": "/v1/skills/navigate",
                "navigate_object_url": "/v1/skills/navigate/object",
            },
            "blockers": blockers,
        }),
    )
}

async fn telemetry(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let (policy_connected, snap_opt) = s.policy.cached_snapshot();
    if !policy_connected || snap_opt.is_none() {
        return json_resp(
            StatusCode::OK,
            json!({
                "schema": "embodied.x2.telemetry/v1",
                "robot_family": "x2",
                "http": { "ok": true },
                "policy_service": {
                    "connected": false,
                    "mode": "passthrough",
                    "model_loaded": false,
                    "warmup_completed": false,
                    "loaded_policy": null,
                    "phase": "unavailable",
                    "generation": 0,
                    "active_task": null,
                },
                "runtime": {
                    "connected": false,
                    "read_only": true,
                    "state": "disconnected",
                    "execution_epoch": 0,
                    "stop_state": "idle",
                },
                "ros2": { "connected": false, "media_connected": false },
                "mc": null,
                "system": null,
                "pmu": null,
                "hds": null,
                "joints": [],
                "imu": [],
                "vision": [],
                "lidar": null,
                "blockers": ["policy_service_unavailable"],
                "faults": [{
                    "source": "policy_runner",
                    "code": "policy_service_unavailable",
                    "message": "policy-runner (x2-passthrough) 未连接或已断开",
                    "hint": "检查 policy-runner 进程及 x2-policy.sock",
                }],
            }),
        );
    }

    let p = snap_opt.unwrap();
    let rt = p.runtime.as_ref();
    let navi_snap = fetch_navi_snapshot(s.navi_socket.clone()).await;
    json_resp(
        StatusCode::OK,
        json!({
            "schema": "embodied.x2.telemetry/v1",
            "robot_family": "x2",
            "robot_sn": rt.map(|r| r.robot_sn.as_str()).unwrap_or("unknown"),
            "http": { "ok": true },
            "policy_service": {
                "connected": true,
                "mode": p.policy_service.mode,
                "model_loaded": false,
                "warmup_completed": false,
                "loaded_policy": null,
                "instance_id": p.policy_service.instance_id,
                "pid": p.policy_service.pid,
                "engine": p.policy_service.engine,
                "contract": p.policy_service.contract,
                "phase": p.phase,
                "generation": p.generation,
                "active_task": p.active_task,
            },
            "navi_service": match &navi_snap {
                Some(n) => json!(n),
                None => json!({
                    "connected": false,
                    "configured": s.navi_socket.is_some(),
                    "state": "nav_idle",
                }),
            },
            "visual_service": navi_snap.as_ref().map(|n| &n.visual_service),
            "yolo_service": navi_snap.as_ref().map(|n| &n.yolo_service),
            "runtime": match rt {
                Some(r) => json!({
                    "connected": true,
                    "read_only": r.runtime_read_only,
                    "writable": r.writable,
                    "state": r.state,
                    "motion_owner": r.motion_owner,
                    "execution_epoch": r.execution_epoch,
                    "runtime_session": r.runtime_session,
                    "input_source_registered": r.input_source_registered,
                    "input_source_name": r.input_source_name,
                    "input_source_priority": r.input_source_priority,
                    "preempted_by_external_source": r.preempted_by_external_source,
                    "stop_state": r.stop_state,
                    "stop_error": r.stop_error,
                    "published_velocity_count": r.published_velocity_count,
                    "published_upper_body_count": r.published_upper_body_count,
                    "velocity": r.velocity,
                    "effective_speed_bounds": r.effective_speed_bounds,
                    "config_speed_bounds": r.config_speed_bounds,
                    "error": r.error,
                }),
                None => json!({
                    "connected": false,
                    "read_only": true,
                    "writable": false,
                    "state": "disconnected",
                    "execution_epoch": 0,
                    "stop_state": "idle",
                }),
            },
            "ros2": {
                "connected": rt.is_some_and(|r| r.ros2_connected),
                "media_connected": rt.is_some_and(|r| r.media_connected),
                "firmware_version": rt.map(|r| r.firmware_version.as_str()).unwrap_or("v1.1.4"),
            },
            "mc": rt.map(|r| &r.mc),
            "system": rt.map(|r| &r.system),
            "pmu": rt.map(|r| &r.pmu),
            "hds": rt.map(|r| &r.hds),
            "joints": rt.map(|r| &r.joints).cloned().unwrap_or_default(),
            "imu": rt.map(|r| &r.imu).cloned().unwrap_or_default(),
            "vision": rt.map(|r| &r.vision).cloned().unwrap_or_default(),
            "lidar": rt.map(|r| &r.lidar),
            "slam": navi_snap.as_ref().map(|n| &n.slam).or_else(|| rt.map(|r| &r.slam)),
            "nav": navi_snap.as_ref().map(|n| &n.nav).or_else(|| rt.map(|r| &r.nav)),
            "explore": navi_snap.as_ref().map(|n| &n.explore),
            "latest_perception": navi_snap.as_ref().and_then(|n| n.latest_perception.as_ref()),
            "execution_available": p.execution_available,
            "runtime_read_only": p.runtime_read_only,
            "blockers": p.blockers,
            "faults": p.faults,
            "log_status": p.log_status,
        }),
    )
}

async fn set_mode(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let body: X2ModeRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let req_id = body.request_id.clone();
    let mode = body.mode;
    let client = s.policy.clone();
    let res = tokio::task::spawn_blocking(move || {
        client.send_command(X2Command::SetMode(body), req_id, false)
    })
    .await
    .unwrap_or_else(|e| Err(e.to_string()));
    s.log_op(json!({
        "op": "set_mode",
        "mode": mode,
        "ok": res.is_ok(),
        "error": res.as_ref().err(),
    }));
    match res {
        Ok(snap) => json_resp(
            StatusCode::ACCEPTED,
            json!({
                "accepted": true,
                "mode": mode,
                "generation": snap.generation,
                "phase": snap.phase,
                "runtime_state": snap.runtime.as_ref().map(|r| r.state),
            }),
        ),
        Err(e) => map_policy_error(e),
    }
}

async fn fetch_aeb_snapshot(s: &X2ApiState) -> Option<AebSnapshot> {
    {
        if let Ok(g) = s.aeb_cache.lock() {
            if let Some((ts, snap)) = g.as_ref() {
                if ts.elapsed() < Duration::from_millis(25) {
                    return Some(snap.clone());
                }
            }
        }
    }
    let url = format!("{}/v1/x2/lidar/bev", s.media_base.trim_end_matches('/'));
    let uri: axum::http::Uri = url.parse().ok()?;
    let host = uri.host()?;
    let port = uri.port_u16().unwrap_or(80);
    let path = uri.path_and_query().map(|pq| pq.as_str()).unwrap_or("/v1/x2/lidar/bev");
    let stream = tokio::time::timeout(
        Duration::from_millis(100),
        tokio::net::TcpStream::connect((host, port)),
    )
    .await
    .ok()?
    .ok()?;
    let (mut sender, conn) = hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
        .await
        .ok()?;
    tokio::spawn(async move {
        let _ = conn.await;
    });
    let req = hyper::Request::builder()
        .method("GET")
        .uri(path)
        .header("host", format!("{host}:{port}"))
        .body(http_body_util::Empty::<axum::body::Bytes>::new())
        .ok()?;
    let resp = tokio::time::timeout(Duration::from_millis(140), sender.send_request(req))
        .await
        .ok()?
        .ok()?;
    if !resp.status().is_success() {
        return None;
    }
    let bytes = tokio::time::timeout(Duration::from_millis(140), resp.into_body().collect())
        .await
        .ok()?
        .ok()?
        .to_bytes();
    let v: Value = serde_json::from_slice(&bytes).ok()?;
    let fl = &v["floor_nearest_m"];
    let fl_stale = fl["stale"].as_bool().unwrap_or(true);
    let floor_rgbd_front_m = if fl_stale {
        None
    } else {
        fl["corridor_front"].as_f64().or_else(|| fl["front"].as_f64())
    };
    let floor_dropoff = !fl_stale && fl["dropoff"].as_bool().unwrap_or(false);
    let lidar_corridor_front_m = if v["stale"].as_bool().unwrap_or(true) {
        None
    } else {
        v["lidar_corridor_front_m"].as_f64()
    };
    let corridor_front_m = match (lidar_corridor_front_m, floor_rgbd_front_m) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => v["corridor_front_m"].as_f64(),
    };
    let corridor_rear_m = if v["stale"].as_bool().unwrap_or(true) {
        None
    } else {
        v["corridor_rear_m"].as_f64()
    };
    let corridor_left_m = v["corridor_left_m"].as_f64();
    let corridor_right_m = v["corridor_right_m"].as_f64();
    let nearest_footprint_m = v["nearest_footprint_m"].as_f64();
    let stale = v["stale"].as_bool().unwrap_or(true) && fl_stale;
    let snap = AebSnapshot {
        corridor_front_m,
        corridor_rear_m,
        corridor_left_m,
        corridor_right_m,
        nearest_footprint_m,
        lidar_corridor_front_m,
        floor_rgbd_front_m,
        floor_dropoff,
        stale,
    };
    if let Ok(mut g) = s.aeb_cache.lock() {
        *g = Some((Instant::now(), snap.clone()));
    }
    Some(snap)
}

async fn locomotion(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let mut body: X2LocomotionRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }

    // Unified 360-deg Omni-Directional Automatic Emergency Brake (AEB) fusing chest 3D LiDAR + RGB-D:
    // Checks whichever direction has commanded velocity (front/rear/left/right) and caps in-place turn
    // rate when close to an obstacle so feet never swing into boxes or tables.
    let mut aeb_braked = false;
    let mut aeb_clamped = false;
    let mut aeb_reason: Option<String> = None;
    let mut aeb_snap_out: Option<AebSnapshot> = None;
    let any_motion = body.vx_m_s.abs() > 1e-4 || body.vy_m_s.abs() > 1e-4 || body.wz_rad_s.abs() > 1e-4;
    if any_motion {
        if let Some(aeb) = fetch_aeb_snapshot(&s).await {
            if !aeb.stale {
                if body.vx_m_s > 0.0 {
                    if aeb.floor_dropoff {
                        aeb_braked = true;
                        aeb_reason = Some("rgbd_floor_dropoff".into());
                    } else if let Some(d) = aeb.corridor_front_m {
                        let v_cap = aeb_max_vx_for_distance(d);
                        if body.vx_m_s > v_cap {
                            body.vx_m_s = v_cap;
                            aeb_clamped = true;
                        }
                        let hard_brake_m = aeb_hard_brake_distance_m(body.vx_m_s);
                        if d < hard_brake_m {
                            aeb_braked = true;
                            aeb_reason = Some(format!(
                                "forward_obstacle_aeb:corridor_front_m={d:.3}<{hard_brake_m:.2}"
                            ));
                        }
                    }
                }
                if !aeb_braked && body.vx_m_s < 0.0 {
                    if let Some(d) = aeb.corridor_rear_m {
                        if d < AEB_REAR_BRAKE_M {
                            aeb_braked = true;
                            aeb_reason = Some(format!(
                                "rear_obstacle_aeb:corridor_rear_m={d:.3}<{AEB_REAR_BRAKE_M:.2}"
                            ));
                        }
                    }
                }
                if !aeb_braked && body.vy_m_s > 0.0 {
                    if let Some(d) = aeb.corridor_left_m {
                        if d < AEB_SIDE_BRAKE_M {
                            aeb_braked = true;
                            aeb_reason = Some(format!(
                                "left_obstacle_aeb:corridor_left_m={d:.3}<{AEB_SIDE_BRAKE_M:.2}"
                            ));
                        }
                    }
                }
                if !aeb_braked && body.vy_m_s < 0.0 {
                    if let Some(d) = aeb.corridor_right_m {
                        if d < AEB_SIDE_BRAKE_M {
                            aeb_braked = true;
                            aeb_reason = Some(format!(
                                "right_obstacle_aeb:corridor_right_m={d:.3}<{AEB_SIDE_BRAKE_M:.2}"
                            ));
                        }
                    }
                }
                if !aeb_braked && body.wz_rad_s.abs() > AEB_TURN_MAX_WZ_NEAR {
                    let near_front = aeb
                        .corridor_front_m
                        .map(|d| d < AEB_TURN_PROXIMITY_M)
                        .unwrap_or(false);
                    let near_any = aeb
                        .nearest_footprint_m
                        .map(|d| d < AEB_SIDE_BRAKE_M)
                        .unwrap_or(false);
                    if near_front || near_any {
                        body.wz_rad_s = body
                            .wz_rad_s
                            .clamp(-AEB_TURN_MAX_WZ_NEAR, AEB_TURN_MAX_WZ_NEAR);
                        aeb_clamped = true;
                    }
                }
                if aeb_braked {
                    body.vx_m_s = 0.0;
                    body.vy_m_s = 0.0;
                    body.wz_rad_s = 0.0;
                }
                aeb_snap_out = Some(aeb);
            }
        }
    }

    let req_id = body.request_id.clone();
    let (vx, vy, wz, ttl) = (body.vx_m_s, body.vy_m_s, body.wz_rad_s, body.ttl_ms);
    let client = s.policy.clone();
    let res = tokio::task::spawn_blocking(move || {
        client.send_command(X2Command::Locomotion(body), req_id, true)
    })
    .await
    .unwrap_or_else(|e| Err(e.to_string()));
    if res.is_err() || aeb_braked || (vx == 0.0 && vy == 0.0 && wz == 0.0) {
        s.log_op(json!({
            "op": if aeb_braked { "locomotion_aeb_brake" } else { "locomotion" },
            "vx_m_s": vx,
            "vy_m_s": vy,
            "wz_rad_s": wz,
            "ttl_ms": ttl,
            "aeb_braked": aeb_braked,
            "aeb_reason": aeb_reason,
            "corridor_front_m": aeb_snap_out.as_ref().and_then(|a| a.corridor_front_m),
            "ok": res.is_ok(),
            "error": res.as_ref().err(),
        }));
    }
    match res {
        Ok(snap) => json_resp(
            StatusCode::ACCEPTED,
            json!({
                "accepted": true,
                "generation": snap.generation,
                "phase": snap.phase,
                "velocity": snap.runtime.as_ref().map(|r| &r.velocity),
                "aeb_braked": aeb_braked,
                "aeb_clamped": aeb_clamped,
                "aeb_reason": aeb_reason,
                "corridor_front_m": aeb_snap_out.as_ref().and_then(|a| a.corridor_front_m),
                "corridor_rear_m": aeb_snap_out.as_ref().and_then(|a| a.corridor_rear_m),
                "corridor_left_m": aeb_snap_out.as_ref().and_then(|a| a.corridor_left_m),
                "corridor_right_m": aeb_snap_out.as_ref().and_then(|a| a.corridor_right_m),
                "lidar_corridor_front_m": aeb_snap_out.as_ref().and_then(|a| a.lidar_corridor_front_m),
                "floor_rgbd_front_m": aeb_snap_out.as_ref().and_then(|a| a.floor_rgbd_front_m),
            }),
        ),
        Err(e) => map_policy_error(e),
    }
}

async fn upper_body_target(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let body: X2UpperBodyTargetRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let req_id = body.request_id.clone();
    let preset = body.preset;
    let client = s.policy.clone();
    let res = tokio::task::spawn_blocking(move || {
        client.send_command(X2Command::UpperBodyTarget(body), req_id, true)
    })
    .await
    .unwrap_or_else(|e| Err(e.to_string()));
    s.log_op(json!({
        "op": "upper_body_target",
        "preset": preset,
        "ok": res.is_ok(),
        "error": res.as_ref().err(),
    }));
    match res {
        Ok(snap) => json_resp(
            StatusCode::ACCEPTED,
            json!({
                "accepted": true,
                "generation": snap.generation,
                "phase": snap.phase,
            }),
        ),
        Err(e) => map_policy_error(e),
    }
}

async fn manipulation_sequence(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let body: X2ManipulationSequenceRequest = match read_json(req, MAX_SEQ_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let req_id = body.request_id.clone();
    let task_id = body.task_id.clone();
    let frames = body.frames.len();
    let client = s.policy.clone();
    let res = tokio::task::spawn_blocking(move || {
        client.send_command(X2Command::ManipulationSequence(body), req_id, false)
    })
    .await
    .unwrap_or_else(|e| Err(e.to_string()));
    s.log_op(json!({
        "op": "manipulation_sequence",
        "task_id": task_id,
        "frames": frames,
        "ok": res.is_ok(),
        "error": res.as_ref().err(),
    }));
    match res {
        Ok(snap) => json_resp(
            StatusCode::ACCEPTED,
            json!({
                "accepted": true,
                "task_id": task_id,
                "frames": frames,
                "generation": snap.generation,
                "active_task": snap.active_task,
            }),
        ),
        Err(e) => map_policy_error(e),
    }
}

#[derive(Default, Deserialize)]
struct StopBody {
    #[serde(default)]
    request_id: Option<String>,
    #[serde(default)]
    reason: Option<String>,
}

async fn stop_and_stand(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let bytes = tokio::time::timeout(
        Duration::from_secs(2),
        to_bytes(req.into_body(), MAX_CMD_BODY_BYTES),
    )
    .await
    .ok()
    .and_then(Result::ok)
    .unwrap_or_default();
    let body: StopBody = if bytes.iter().all(|b| b.is_ascii_whitespace()) {
        StopBody::default()
    } else {
        serde_json::from_slice(&bytes).unwrap_or_default()
    };
    let req_id = body
        .request_id
        .filter(|id| valid_request_id(id))
        .unwrap_or_else(|| format!("stop-{:016x}", rand::random::<u64>()));
    let reason = body.reason.clone();
    // Propagate any non-agent-originated hardware E-stop directly to Agent so AgentLoop halts even on hotkeys or direct API stops.
    if !req_id.starts_with("agent-stop-") {
        let agent_base = s.agent_base.clone();
        let stop_reason = format!(
            "control_core_stop:{}",
            reason.as_deref().unwrap_or("estop")
        );
        tokio::spawn(async move {
            notify_agent_interrupt(&agent_base, &stop_reason).await;
        });
    }
    if let Some(nsock) = s.navi_socket.clone() {
        let stop_req_id = req_id.clone();
        tokio::spawn(async move {
            let _ = navi_ipc_async(
                nsock,
                json!({"kind": "urgent_stop", "request_id": stop_req_id}),
                1500,
            )
            .await;
        });
    }
    let client = s.policy.clone();
    let cmd_req_id = req_id.clone();
    let res = tokio::task::spawn_blocking(move || {
        client.send_command(
            X2Command::StopAndStand {
                request_id: cmd_req_id.clone(),
                reason: body.reason,
            },
            cmd_req_id,
            true,
        )
    })
    .await
    .unwrap_or_else(|e| Err(e.to_string()));
    s.log_op(json!({
        "op": "stop_and_stand",
        "request_id": req_id,
        "reason": reason,
        "ok": res.is_ok(),
        "error": res.as_ref().err(),
    }));
    match res {
        Ok(snap) => json_resp(
            StatusCode::ACCEPTED,
            json!({
                "accepted": true,
                "request_id": req_id,
                "generation": snap.generation,
                "phase": snap.phase,
                "stop_state": snap.runtime.as_ref().map(|r| r.stop_state),
                "note": "Stop command accepted; confirm stood_stable via GET /v1/x2/telemetry",
            }),
        ),
        Err(e) => map_policy_error(e),
    }
}

async fn proxy_media_request(
    media_base: &str,
    path_and_query: &str,
    streaming: bool,
) -> Result<Response, Response> {
    let uri: axum::http::Uri = format!("{media_base}{path_and_query}")
        .parse()
        .map_err(|e| err_resp(StatusCode::BAD_GATEWAY, format!("invalid_media_uri: {e}")))?;
    let host = uri
        .host()
        .ok_or_else(|| err_resp(StatusCode::BAD_GATEWAY, "media_host_missing"))?;
    let port = uri.port_u16().unwrap_or(9741);
    let addr = format!("{host}:{port}");
    let stream = tokio::time::timeout(
        Duration::from_millis(800),
        tokio::net::TcpStream::connect(&addr),
    )
    .await
    .map_err(|_| err_resp(StatusCode::SERVICE_UNAVAILABLE, "media_connect_timeout"))?
    .map_err(|e| err_resp(StatusCode::SERVICE_UNAVAILABLE, format!("media_connect: {e}")))?;
    let (mut sender, conn) =
        hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream))
            .await
            .map_err(|e| err_resp(StatusCode::BAD_GATEWAY, format!("media_handshake: {e}")))?;
    tokio::spawn(async move {
        let _ = conn.await;
    });
    let req = axum::http::Request::builder()
        .uri(path_and_query)
        .header(header::HOST, &addr)
        .body(Body::empty())
        .map_err(|e| err_resp(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()))?;
    let hdr_timeout = if streaming {
        Duration::from_millis(5000)
    } else {
        Duration::from_millis(2500)
    };
    let resp = tokio::time::timeout(hdr_timeout, sender.send_request(req))
        .await
        .map_err(|_| err_resp(StatusCode::GATEWAY_TIMEOUT, "media_request_timeout"))?
        .map_err(|e| err_resp(StatusCode::BAD_GATEWAY, format!("media_request: {e}")))?;

    let status = resp.status();
    let ct = resp
        .headers()
        .get(header::CONTENT_TYPE)
        .cloned()
        .unwrap_or_else(|| "application/octet-stream".parse().unwrap());
    let frame_seq = resp.headers().get("x-frame-seq").cloned();
    let frame_age = resp.headers().get("x-frame-age-ms").cloned();
    let frame_w = resp.headers().get("x-frame-width").cloned();
    let frame_h = resp.headers().get("x-frame-height").cloned();
    let head_cam = resp.headers().get("x-head-camera").cloned();
    let cam_status = resp.headers().get("x-camera-status").cloned();

    let mut builder = axum::http::Response::builder()
        .status(status)
        .header(header::CONTENT_TYPE, ct)
        .header(header::CACHE_CONTROL, "no-store")
        .header("x-content-type-options", "nosniff");
    if let Some(v) = frame_seq {
        builder = builder.header("x-frame-seq", v);
    }
    if let Some(v) = frame_age {
        builder = builder.header("x-frame-age-ms", v);
    }
    if let Some(v) = frame_w {
        builder = builder.header("x-frame-width", v);
    }
    if let Some(v) = frame_h {
        builder = builder.header("x-frame-height", v);
    }
    if let Some(v) = head_cam {
        builder = builder.header("x-head-camera", v);
    }
    if let Some(v) = cam_status {
        builder = builder.header("x-camera-status", v);
    }

    let body = if streaming {
        Body::new(resp.into_body())
    } else {
        let bytes = http_body_util::Limited::new(resp.into_body(), 4 * 1024 * 1024)
            .collect()
            .await
            .map_err(|e| err_resp(StatusCode::BAD_GATEWAY, format!("media_body: {e}")))?
            .to_bytes();
        Body::from(bytes)
    };
    builder
        .body(body)
        .map_err(|e| err_resp(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()))
}

fn build_query(params: &HashMap<String, String>) -> String {
    let mut parts = Vec::new();
    for key in ["fps", "width"] {
        if let Some(val) = params.get(key) {
            if val.bytes().all(|b| b.is_ascii_digit() || b == b'.') && !val.is_empty() {
                parts.push(format!("{key}={val}"));
            }
        }
    }
    if parts.is_empty() {
        String::new()
    } else {
        format!("?{}", parts.join("&"))
    }
}

async fn media_stream(
    State(s): State<X2ApiState>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let pq = format!("/v1/x2/media/stream{}", build_query(&params));
    match proxy_media_request(&s.media_base, &pq, true).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_mjpeg(
    State(s): State<X2ApiState>,
    AxumPath(stream): AxumPath<String>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    if !VISION_STREAM_IDS.contains(&stream.as_str()) {
        return err_resp(StatusCode::NOT_FOUND, "unknown_vision_stream");
    }
    let pq = format!("/v1/x2/vision/{stream}/stream.mjpeg{}", build_query(&params));
    match proxy_media_request(&s.media_base, &pq, true).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_frame(
    State(s): State<X2ApiState>,
    AxumPath(stream): AxumPath<String>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    if !VISION_STREAM_IDS.contains(&stream.as_str()) {
        return err_resp(StatusCode::NOT_FOUND, "unknown_vision_stream");
    }
    let pq = format!("/v1/x2/vision/{stream}/frame.jpg{}", build_query(&params));
    match proxy_media_request(&s.media_base, &pq, false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn lidar_stream(
    State(s): State<X2ApiState>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let pq = format!("/v1/x2/lidar/stream{}", build_query(&params));
    match proxy_media_request(&s.media_base, &pq, true).await {
        Ok(r) | Err(r) => r,
    }
}

async fn lidar_bev(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/lidar/bev", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn x2_odom(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/odom", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn lidar_obstacles_3d(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/lidar/obstacles_3d", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn lidar_dense_3d(
    State(s): State<X2ApiState>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let pq = format!("/v1/x2/lidar/dense_3d{}", build_query(&params));
    match proxy_media_request(&s.media_base, &pq, false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn perception_stereo_status(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.stereo_base, "/v1/stereo/status", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn perception_stereo_infer_bgr(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let img_w = req
        .headers()
        .get("x-image-width")
        .and_then(|v| v.to_str().ok())
        .unwrap_or("736")
        .to_string();
    let img_h = req
        .headers()
        .get("x-image-height")
        .and_then(|v| v.to_str().ok())
        .unwrap_or("480")
        .to_string();

    let body_bytes = match tokio::time::timeout(
        Duration::from_secs(5),
        to_bytes(req.into_body(), MAX_AGENT_BODY_BYTES),
    )
    .await
    {
        Ok(Ok(b)) => b,
        Ok(Err(_)) => return err_resp(StatusCode::PAYLOAD_TOO_LARGE, "stereo_payload_too_large"),
        Err(_) => return err_resp(StatusCode::REQUEST_TIMEOUT, "stereo_body_timeout"),
    };

    let uri: axum::http::Uri = match format!("{}/v1/stereo/infer_bgr", s.stereo_base).parse() {
        Ok(u) => u,
        Err(e) => return err_resp(StatusCode::BAD_GATEWAY, format!("invalid_stereo_uri: {e}")),
    };
    let host = uri.host().unwrap_or("127.0.0.1");
    let port = uri.port_u16().unwrap_or(9745);
    let addr = format!("{host}:{port}");
    let stream = match tokio::time::timeout(
        Duration::from_millis(800),
        tokio::net::TcpStream::connect(&addr),
    )
    .await
    {
        Ok(Ok(st)) => st,
        Ok(Err(e)) => {
            return err_resp(
                StatusCode::SERVICE_UNAVAILABLE,
                format!("stereo_service_unavailable: {e}"),
            )
        }
        Err(_) => return err_resp(StatusCode::SERVICE_UNAVAILABLE, "stereo_connect_timeout"),
    };
    let (mut sender, conn) =
        match hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream)).await {
            Ok(v) => v,
            Err(e) => return err_resp(StatusCode::BAD_GATEWAY, format!("stereo_handshake: {e}")),
        };
    tokio::spawn(async move {
        let _ = conn.await;
    });

    let out_req = match axum::http::Request::builder()
        .method(axum::http::Method::POST)
        .uri("/v1/stereo/infer_bgr")
        .header(header::HOST, &addr)
        .header(header::CONTENT_TYPE, "application/octet-stream")
        .header("x-image-width", &img_w)
        .header("x-image-height", &img_h)
        .body(Body::from(body_bytes))
    {
        Ok(r) => r,
        Err(e) => return err_resp(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
    };

    // First call lazily loads the FP16 TensorRT engine (~1.5-3s); subsequent calls run in ~40-60ms.
    let resp = match tokio::time::timeout(Duration::from_secs(15), sender.send_request(out_req)).await
    {
        Ok(Ok(r)) => r,
        Ok(Err(e)) => return err_resp(StatusCode::BAD_GATEWAY, format!("stereo_infer_request: {e}")),
        Err(_) => return err_resp(StatusCode::GATEWAY_TIMEOUT, "stereo_infer_timeout"),
    };

    let status = resp.status();
    let ct = resp
        .headers()
        .get(header::CONTENT_TYPE)
        .cloned()
        .unwrap_or_else(|| "application/octet-stream".parse().unwrap());
    let mut builder = axum::http::Response::builder()
        .status(status)
        .header(header::CONTENT_TYPE, ct)
        .header(header::CACHE_CONTROL, "no-store")
        .header("x-content-type-options", "nosniff");
    for hdr in ["x-disp-width", "x-disp-height", "x-infer-ms", "x-load-ms", "x-backend"] {
        if let Some(v) = resp.headers().get(hdr) {
            builder = builder.header(hdr, v.clone());
        }
    }
    let body = match http_body_util::Limited::new(resp.into_body(), 8 * 1024 * 1024)
        .collect()
        .await
    {
        Ok(col) => Body::from(col.to_bytes()),
        Err(e) => return err_resp(StatusCode::BAD_GATEWAY, format!("stereo_infer_body: {e}")),
    };
    builder
        .body(body)
        .unwrap_or_else(|e| err_resp(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()))
}

// ---------- Independent navi-core IPC & HTTP API handlers ----------

async fn navi_ipc_async(socket: PathBuf, req: Value, timeout_ms: u64) -> Result<Value, String> {
    tokio::task::spawn_blocking(move || {
        let mut s = std::os::unix::net::UnixStream::connect(&socket)
            .map_err(|e| format!("navi_core_unavailable:{e}"))?;
        s.set_read_timeout(Some(Duration::from_millis(timeout_ms)))
            .map_err(|e| e.to_string())?;
        s.set_write_timeout(Some(Duration::from_millis(timeout_ms.min(2000))))
            .map_err(|e| e.to_string())?;
        write_frame(&mut s, &req)?;
        read_frame(&mut s)
    })
    .await
    .map_err(|e| e.to_string())?
}

async fn fetch_navi_snapshot(navi_socket: Option<PathBuf>) -> Option<X2NaviSnapshot> {
    let sock = navi_socket?;
    let v = navi_ipc_async(sock, json!({"kind": "snapshot"}), 250)
        .await
        .ok()?;
    if v["ok"] != true {
        return None;
    }
    serde_json::from_value(v["snapshot"].clone()).ok()
}

fn require_navi_socket(s: &X2ApiState) -> Result<PathBuf, Response> {
    s.navi_socket
        .clone()
        .ok_or_else(|| err_resp(StatusCode::SERVICE_UNAVAILABLE, "navi_core_not_configured"))
}

fn map_navi_reply(res: Result<Value, String>, ok_code: StatusCode) -> Response {
    match res {
        Ok(v) if v["ok"] == true => json_resp(ok_code, v),
        Ok(v) => {
            let err = v["error"]
                .as_str()
                .unwrap_or("navi_core_command_failed")
                .to_string();
            map_policy_error(err)
        }
        Err(e) => err_resp(StatusCode::SERVICE_UNAVAILABLE, e),
    }
}

async fn perception_obstacles(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/perception/obstacles", false).await {
        Ok(r) => r,
        Err(r) => r,
    }
}

async fn navi_map_image_png(
    State(s): State<X2ApiState>,
    AxumPath(map_id): AxumPath<String>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    if map_id.is_empty()
        || !map_id
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return err_resp(StatusCode::BAD_REQUEST, "invalid_map_id");
    }
    let path = format!("/v1/x2/maps/{map_id}/image.png");
    match proxy_media_request(&s.media_base, &path, false).await {
        Ok(r) => r,
        Err(r) => r,
    }
}

async fn navi_list_maps(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    map_navi_reply(
        navi_ipc_async(sock, json!({"kind": "list_maps"}), 2000).await,
        StatusCode::OK,
    )
}

async fn navi_get_map(
    State(s): State<X2ApiState>,
    AxumPath(map_id): AxumPath<u64>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let res = navi_ipc_async(sock, json!({"kind": "get_map", "map_id": map_id}), 2000).await;
    match res {
        Ok(v) if v["ok"] == true => json_resp(StatusCode::OK, v),
        Ok(v) if v["error"].as_str() == Some("map_not_found") => {
            err_resp(StatusCode::NOT_FOUND, "map_not_found")
        }
        other => map_navi_reply(other, StatusCode::OK),
    }
}

async fn navi_delete_map(
    State(s): State<X2ApiState>,
    AxumPath(map_id): AxumPath<u64>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let res = navi_ipc_async(sock, json!({"kind": "delete_map", "map_id": map_id}), 8000).await;
    match res {
        Ok(v) if v["ok"] == true => json_resp(StatusCode::OK, v),
        Ok(v) if v["error"].as_str() == Some("map_not_found") => {
            err_resp(StatusCode::NOT_FOUND, "map_not_found")
        }
        Ok(v)
            if matches!(
                v["error"].as_str(),
                Some("mapping_or_explore_active_stop_first")
                    | Some("map_currently_localized_cannot_delete")
            ) =>
        {
            err_resp(
                StatusCode::CONFLICT,
                v["error"].as_str().unwrap_or("map_delete_conflict"),
            )
        }
        other => map_navi_reply(other, StatusCode::OK),
    }
}

async fn navi_list_objects(
    State(s): State<X2ApiState>,
    AxumPath(map_id): AxumPath<u64>,
    Query(q): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let query = q.get("query").cloned();
    map_navi_reply(
        navi_ipc_async(
            sock,
            json!({"kind": "list_objects", "map_id": map_id, "query": query}),
            2000,
        )
        .await,
        StatusCode::OK,
    )
}

async fn navi_object_crop(
    State(s): State<X2ApiState>,
    AxumPath((map_id, object_id)): AxumPath<(u64, String)>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let res = navi_ipc_async(
        sock,
        json!({"kind": "crop_path", "map_id": map_id, "object_id": object_id}),
        1500,
    )
    .await;
    let Ok(v) = res else {
        return err_resp(StatusCode::SERVICE_UNAVAILABLE, "navi_core_unavailable");
    };
    let Some(path_str) = v["path"].as_str() else {
        return err_resp(StatusCode::NOT_FOUND, "object_crop_not_found");
    };
    match fs::read(path_str) {
        Ok(bytes) => {
            let resp = axum::http::Response::builder()
                .status(StatusCode::OK)
                .header(header::CONTENT_TYPE, "image/jpeg")
                .body(Body::from(bytes))
                .unwrap();
            secure_headers(resp)
        }
        Err(_) => err_resp(StatusCode::NOT_FOUND, "object_crop_not_found"),
    }
}

async fn navi_mapping_start(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2MappingStartRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    let res = navi_ipc_async(sock, json!({"kind": "mapping_start", "request": body}), 4000).await;
    s.log_op(json!({"op": "mapping_start", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_mapping_stop(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2MappingStopRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    let res = navi_ipc_async(sock, json!({"kind": "mapping_stop", "request": body}), 15_000).await;
    s.log_op(json!({"op": "mapping_stop", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_explore_start(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2ExploreStartRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let res = navi_ipc_async(sock, json!({"kind": "explore_start", "request": body}), 4000).await;
    s.log_op(json!({"op": "explore_start", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

#[derive(Default, Deserialize)]
struct ExploreStopBody {
    #[serde(default)]
    save_map: bool,
}

async fn navi_explore_stop(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let bytes = to_bytes(req.into_body(), MAX_CMD_BODY_BYTES)
        .await
        .unwrap_or_default();
    let body: ExploreStopBody = serde_json::from_slice(&bytes).unwrap_or_default();
    let res = navi_ipc_async(
        sock,
        json!({"kind": "explore_stop", "save_map": body.save_map}),
        15_000,
    )
    .await;
    s.log_op(json!({"op": "explore_stop", "save_map": body.save_map, "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_explore_resume(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2ExploreResumeRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    let res = navi_ipc_async(sock, json!({"kind": "explore_resume", "request": body}), 4000).await;
    s.log_op(json!({"op": "explore_resume", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

#[derive(Default, Deserialize)]
struct ScanOnceBody {
    #[serde(default)]
    camera_id: Option<String>,
    #[serde(default)]
    prompt_hint: Option<String>,
}

async fn navi_perception_scan_once(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let bytes = to_bytes(req.into_body(), MAX_CMD_BODY_BYTES)
        .await
        .unwrap_or_default();
    let body: ScanOnceBody = serde_json::from_slice(&bytes).unwrap_or_default();
    let res = navi_ipc_async(
        sock,
        json!({
            "kind": "scan_once",
            "camera_id": body.camera_id.unwrap_or_else(|| "front_center".into()),
            "prompt_hint": body.prompt_hint,
        }),
        2000,
    )
    .await;
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_relocalize(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2RelocalizeRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let res = navi_ipc_async(sock, json!({"kind": "relocalize", "request": body}), 4000).await;
    s.log_op(json!({"op": "relocalize", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_navigate(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2NavigateRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let res = navi_ipc_async(sock, json!({"kind": "navigate", "request": body}), 4000).await;
    s.log_op(json!({"op": "navigate", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_navigate_object(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let body: X2NavigateObjectRequest = match read_json(req, MAX_CMD_BODY_BYTES).await {
        Ok(b) => b,
        Err(e) => return e,
    };
    if let Err(e) = body.validate() {
        return err_resp(StatusCode::UNPROCESSABLE_ENTITY, e);
    }
    let res = navi_ipc_async(sock, json!({"kind": "navigate_object", "request": body}), 4000).await;
    s.log_op(json!({"op": "navigate_object", "ok": res.as_ref().is_ok_and(|v| v["ok"] == true)}));
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_pause(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let res = navi_ipc_async(sock, json!({"kind": "nav_pause", "request_id": "nav-pause"}), 2000).await;
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_resume(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let res = navi_ipc_async(sock, json!({"kind": "nav_resume", "request_id": "nav-resume"}), 2000).await;
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn navi_stop(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let sock = match require_navi_socket(&s) {
        Ok(p) => p,
        Err(r) => return r,
    };
    let res = navi_ipc_async(sock, json!({"kind": "nav_stop", "request_id": "nav-stop"}), 2000).await;
    map_navi_reply(res, StatusCode::ACCEPTED)
}

async fn notify_agent_interrupt(agent_base: &str, reason: &str) {
    let Ok(uri) = format!("{}/v1/agent/interrupt", agent_base.trim_end_matches('/')).parse::<axum::http::Uri>() else {
        return;
    };
    let Some(host) = uri.host() else { return };
    let port = uri.port_u16().unwrap_or(8780);
    let addr = format!("{host}:{port}");
    let Ok(Ok(stream)) = tokio::time::timeout(
        Duration::from_millis(500),
        tokio::net::TcpStream::connect(&addr),
    )
    .await
    else {
        return;
    };
    let Ok((mut sender, conn)) =
        hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream)).await
    else {
        return;
    };
    tokio::spawn(async move {
        let _ = conn.await;
    });
    let body = serde_json::to_vec(&json!({ "reason": reason })).unwrap_or_default();
    if let Ok(req) = axum::http::Request::builder()
        .method(axum::http::Method::POST)
        .uri("/v1/agent/interrupt")
        .header(header::HOST, &addr)
        .header(header::CONTENT_TYPE, "application/json")
        .body(Body::from(body))
    {
        let _ = tokio::time::timeout(Duration::from_millis(800), sender.send_request(req)).await;
    }
}

async fn vision_depth_raw(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/rgbd_depth/raw", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_wrist_left_depth_raw(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/wrist_left_depth/raw", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_wrist_left_depth_info(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/wrist_left_depth/info", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_wrist_right_depth_raw(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/wrist_right_depth/raw", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_wrist_right_depth_info(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/wrist_right_depth/info", false).await {
        Ok(r) | Err(r) => r,
    }
}

#[derive(Default, Deserialize)]
struct NeutralStandBody {
    #[serde(default)]
    interrupt_agent: Option<bool>,
    #[serde(default)]
    open_claws: Option<bool>,
}

async fn neutral_stand(State(s): State<X2ApiState>, req: Request<Body>) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let bytes = tokio::time::timeout(
        Duration::from_secs(2),
        to_bytes(req.into_body(), MAX_CMD_BODY_BYTES),
    )
    .await
    .ok()
    .and_then(Result::ok)
    .unwrap_or_default();
    let body: NeutralStandBody = if bytes.iter().all(|b| b.is_ascii_whitespace()) {
        NeutralStandBody::default()
    } else {
        serde_json::from_slice(&bytes).unwrap_or_default()
    };
    let interrupt_agent = body.interrupt_agent.unwrap_or(true);
    let open_claws = body.open_claws.unwrap_or(true);

    // 1) Preempt active Agent loop ONLY when triggered externally (e.g. Console UI button).
    // When invoked by Agent's own `x2_reset_neutral_stand` tool, `interrupt_agent` is false so it does not kill its own turn.
    if interrupt_agent {
        let agent_base = s.agent_base.clone();
        tokio::spawn(async move {
            notify_agent_interrupt(&agent_base, "control_core_stop:neutral_stand_reset").await;
        });
    }

    // Check runtime readiness & writability
    let (policy_connected, snap_opt) = s.policy.cached_snapshot();
    if !policy_connected {
        return err_resp(StatusCode::SERVICE_UNAVAILABLE, "policy_service_unavailable");
    }
    let Some(snap0) = snap_opt else {
        return err_resp(StatusCode::SERVICE_UNAVAILABLE, "runtime_service_disconnected");
    };
    if snap0.runtime_read_only {
        return err_resp(StatusCode::FORBIDDEN, "runtime_read_only");
    }

    // 2) Reset upper body (14-DOF arms -> STOW neutral, head -> [0,0], claws -> open 1.0)
    let mut arms_reset = false;
    let client = s.policy.clone();
    let mode_req = X2ModeRequest {
        request_id: format!("nmode-{:08x}", rand::random::<u32>()),
        mode: X2Mode::UpperBody,
    };
    let mode_req_id = mode_req.request_id.clone();
    let enter_ub = tokio::task::spawn_blocking(move || {
        client.send_command(X2Command::SetMode(mode_req), mode_req_id, true)
    })
    .await
    .unwrap_or_else(|e| Err(e.to_string()));

    if enter_ub.is_ok() {
        // Wait up to 3.0s for upper_body_active
        let dl_ub = std::time::Instant::now() + Duration::from_millis(3000);
        let mut ub_ready = false;
        while std::time::Instant::now() < dl_ub {
            if let (_, Some(sp)) = s.policy.cached_snapshot() {
                let st = sp.runtime.as_ref().map(|r| r.state);
                let mc = sp.runtime.as_ref().map(|r| r.mc.action_desc.as_str());
                if st == Some(X2RuntimeState::UpperBodyActive) || mc == Some("UPPERBODY_REMOTE_SPLIT") {
                    ub_ready = true;
                    break;
                }
            }
            tokio::time::sleep(Duration::from_millis(120)).await;
        }
        if ub_ready {
            let client2 = s.policy.clone();
            let stow_req = X2UpperBodyTargetRequest {
                request_id: format!("nstow-{:08x}", rand::random::<u32>()),
                arm_pos: None,
                head_pos: Some([0.0, 0.0]),
                left_claw: if open_claws { Some(1.0) } else { None },
                right_claw: if open_claws { Some(1.0) } else { None },
                preset: Some(X2UpperBodyPreset::Stow),
                max_vel_rad_s: Some(0.55),
            };
            let stow_id = stow_req.request_id.clone();
            let stow_res = tokio::task::spawn_blocking(move || {
                client2.send_command(X2Command::UpperBodyTarget(stow_req), stow_id, true)
            })
            .await
            .unwrap_or_else(|e| Err(e.to_string()));

            if stow_res.is_ok() {
                // Poll real joint feedback until arms converge near STOW_ARM_POSE and head near [0,0]
                let dl_settle = std::time::Instant::now() + Duration::from_millis(3800);
                while std::time::Instant::now() < dl_settle {
                    tokio::time::sleep(Duration::from_millis(150)).await;
                    if let (_, Some(sp)) = s.policy.cached_snapshot() {
                        if let Some(rt) = sp.runtime.as_ref() {
                            let max_arm_err = ARM_JOINT_NAMES
                                .iter()
                                .enumerate()
                                .filter_map(|(i, name)| {
                                    rt.joints
                                        .iter()
                                        .find(|j| j.name == *name)
                                        .and_then(|j| j.feedback)
                                        .map(|fb| (fb - STOW_ARM_POSE[i]).abs())
                                })
                                .fold(0.0f64, f64::max);
                            let max_head_err = HEAD_JOINT_NAMES
                                .iter()
                                .filter_map(|name| {
                                    rt.joints
                                        .iter()
                                        .find(|j| j.name == *name)
                                        .and_then(|j| j.feedback)
                                        .map(|fb| fb.abs())
                                })
                                .fold(0.0f64, f64::max);
                            if max_arm_err < 0.12 && max_head_err < 0.08 {
                                arms_reset = true;
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    // 3) Transition cleanly back to STAND_DEFAULT (single StopAndStand, wait full 9s convergence window)
    let mut final_mc = String::from("unknown");
    let mut final_state = String::from("unknown");
    let mut final_stop_error: Option<String> = None;
    let mut stand_ok = false;

    let client3 = s.policy.clone();
    let rid = format!("nstand-{:08x}", rand::random::<u32>());
    let rid_c = rid.clone();
    let _ = tokio::task::spawn_blocking(move || {
        client3.send_command(
            X2Command::StopAndStand {
                request_id: rid_c.clone(),
                reason: Some("neutral_stand_reset".into()),
            },
            rid_c,
            true,
        )
    })
    .await;

    let dl_stand = std::time::Instant::now() + Duration::from_millis(13500);
    while std::time::Instant::now() < dl_stand {
        tokio::time::sleep(Duration::from_millis(200)).await;
        if let (_, Some(sp)) = s.policy.cached_snapshot() {
            if let Some(rt) = sp.runtime.as_ref() {
                final_mc = rt.mc.action_desc.clone();
                final_state = format!("{:?}", rt.state);
                final_stop_error = rt.stop_error.clone().or_else(|| rt.error.clone());
                if rt.mc.action_desc == "STAND_DEFAULT" && rt.state == X2RuntimeState::IdleStand {
                    stand_ok = true;
                    break;
                }
                if rt.stop_state == StopState::StopFailed {
                    break;
                }
            }
        }
    }

    let note = if stand_ok {
        "双臂/头部/夹爪已复位至中位并切回 STAND_DEFAULT 站立模式".to_string()
    } else if arms_reset {
        format!(
            "双臂/头部已复位至中位，但 AimDK MC 尚未切回 STAND_DEFAULT（当前 {}，原因：{}）。若长期报 code=9 动作忙，请用遥控器或 Agibot Go App 切一次站立解除运控忙态",
            final_mc,
            final_stop_error.as_deref().unwrap_or("convergence_timeout")
        )
    } else {
        format!(
            "复位未完全完成（MC={}，状态={}，原因：{}）",
            final_mc,
            final_state,
            final_stop_error.as_deref().unwrap_or("unknown")
        )
    };
    let err_field = if stand_ok {
        None
    } else {
        Some(format!(
            "mc_stand_switch_failed:mc_action={},runtime_state={},detail={}",
            final_mc,
            final_state,
            final_stop_error.as_deref().unwrap_or("none")
        ))
    };

    s.log_op(json!({
        "op": "neutral_stand",
        "interrupt_agent": interrupt_agent,
        "arms_reset": arms_reset,
        "stand_ok": stand_ok,
        "mc_action": final_mc,
        "runtime_state": final_state,
        "stop_error": final_stop_error,
    }));

    json_resp(
        if stand_ok { StatusCode::OK } else { StatusCode::CONFLICT },
        json!({
            "ok": stand_ok,
            "arms_reset": arms_reset,
            "mc_action": final_mc,
            "runtime_state": final_state,
            "stop_error": final_stop_error,
            "error": err_field,
            "note": note,
        }),
    )
}

async fn vision_head_cameras_info(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/head_cameras/info", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_depth_info(State(s): State<X2ApiState>, headers: HeaderMap) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    match proxy_media_request(&s.media_base, "/v1/x2/vision/rgbd_depth/info", false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_llm_snapshot(
    State(s): State<X2ApiState>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let mut parts = Vec::new();
    if let Some(cams) = params.get("cameras") {
        if !cams.is_empty()
            && cams
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_' || b == b',')
        {
            parts.push(format!("cameras={cams}"));
        }
    }
    for key in ["max_w", "grid", "quality", "rotate_rgbd"] {
        if let Some(val) = params.get(key) {
            if !val.is_empty() && val.bytes().all(|b| b.is_ascii_digit()) {
                parts.push(format!("{key}={val}"));
            }
        }
    }
    if let Some(obs_cam) = params.get("obs_cam") {
        if !obs_cam.is_empty()
            && obs_cam
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
        {
            parts.push(format!("obs_cam={obs_cam}"));
        }
    }
    for key in ["obs_axes", "obs_tcp"] {
        if let Some(val) = params.get(key) {
            if !val.is_empty()
                && val.len() <= 128
                && val
                    .bytes()
                    .all(|b| b.is_ascii_digit() || matches!(b, b',' | b'.' | b'-'))
            {
                parts.push(format!("{key}={val}"));
            }
        }
    }
    let pq = if parts.is_empty() {
        "/v1/x2/vision/llm_snapshot".to_string()
    } else {
        format!("/v1/x2/vision/llm_snapshot?{}", parts.join("&"))
    };
    match proxy_media_request(&s.media_base, &pq, false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn vision_duplex_frame(
    State(s): State<X2ApiState>,
    Query(params): Query<HashMap<String, String>>,
    headers: HeaderMap,
) -> Response {
    if !s.service.host_ok(&headers) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let mut parts = Vec::new();
    for key in ["profile", "layout", "head"] {
        if let Some(val) = params.get(key) {
            if !val.is_empty()
                && val.len() <= 48
                && val
                    .bytes()
                    .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
            {
                parts.push(format!("{key}={val}"));
            }
        }
    }
    for key in ["grid", "quality"] {
        if let Some(val) = params.get(key) {
            if !val.is_empty() && val.bytes().all(|b| b.is_ascii_digit()) {
                parts.push(format!("{key}={val}"));
            }
        }
    }
    let pq = if parts.is_empty() {
        "/v1/x2/vision/duplex_frame.jpg".to_string()
    } else {
        format!("/v1/x2/vision/duplex_frame.jpg?{}", parts.join("&"))
    };
    match proxy_media_request(&s.media_base, &pq, false).await {
        Ok(r) | Err(r) => r,
    }
}

async fn proxy_agent(
    State(s): State<X2ApiState>,
    AxumPath(tail): AxumPath<String>,
    req: Request<Body>,
) -> Response {
    if !s.service.host_ok(req.headers()) {
        return err_resp(StatusCode::FORBIDDEN, "forbidden");
    }
    let method = req.method().clone();
    let content_type = req.headers().get(header::CONTENT_TYPE).cloned();
    let query = req
        .uri()
        .query()
        .map(|q| format!("?{q}"))
        .unwrap_or_default();
    let path_and_query = format!("/v1/agent/{}{}", tail.trim_start_matches('/'), query);
    let is_sse = tail.trim_start_matches('/') == "events";

    let body_bytes = match tokio::time::timeout(
        Duration::from_secs(10),
        to_bytes(req.into_body(), MAX_AGENT_BODY_BYTES),
    )
    .await
    {
        Ok(Ok(b)) => b,
        Ok(Err(_)) => return err_resp(StatusCode::PAYLOAD_TOO_LARGE, "agent_request_too_large"),
        Err(_) => return err_resp(StatusCode::REQUEST_TIMEOUT, "agent_request_body_timeout"),
    };

    let uri: axum::http::Uri = match format!("{}{}", s.agent_base, path_and_query).parse() {
        Ok(u) => u,
        Err(e) => return err_resp(StatusCode::BAD_GATEWAY, format!("invalid_agent_uri: {e}")),
    };
    let host = match uri.host() {
        Some(h) => h,
        None => return err_resp(StatusCode::BAD_GATEWAY, "agent_host_missing"),
    };
    let port = uri.port_u16().unwrap_or(8780);
    let addr = format!("{host}:{port}");
    let stream = match tokio::time::timeout(
        Duration::from_millis(800),
        tokio::net::TcpStream::connect(&addr),
    )
    .await
    {
        Ok(Ok(st)) => st,
        Ok(Err(e)) => {
            return err_resp(
                StatusCode::SERVICE_UNAVAILABLE,
                format!("agent_unavailable: {e}"),
            )
        }
        Err(_) => return err_resp(StatusCode::SERVICE_UNAVAILABLE, "agent_connect_timeout"),
    };
    let (mut sender, conn) =
        match hyper::client::conn::http1::handshake(hyper_util::rt::TokioIo::new(stream)).await {
            Ok(v) => v,
            Err(e) => return err_resp(StatusCode::BAD_GATEWAY, format!("agent_handshake: {e}")),
        };
    tokio::spawn(async move {
        let _ = conn.await;
    });

    let mut out_req = axum::http::Request::builder()
        .method(method)
        .uri(path_and_query)
        .header(header::HOST, &addr);
    if let Some(ct) = content_type {
        out_req = out_req.header(header::CONTENT_TYPE, ct);
    }
    let out_req = match out_req.body(Body::from(body_bytes)) {
        Ok(r) => r,
        Err(e) => return err_resp(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()),
    };

    let is_calibration = tail.trim_start_matches('/').starts_with("calibration");
    let timeout_dur = if is_sse {
        Duration::from_secs(5)
    } else if is_calibration {
        Duration::from_secs(245)
    } else {
        Duration::from_secs(60)
    };
    let resp = match tokio::time::timeout(timeout_dur, sender.send_request(out_req)).await {
        Ok(Ok(r)) => r,
        Ok(Err(e)) => return err_resp(StatusCode::BAD_GATEWAY, format!("agent_request: {e}")),
        Err(_) => return err_resp(StatusCode::GATEWAY_TIMEOUT, "agent_request_timeout"),
    };

    let status = resp.status();
    let ct = resp
        .headers()
        .get(header::CONTENT_TYPE)
        .cloned()
        .unwrap_or_else(|| "application/json".parse().unwrap());
    let streaming = is_sse
        || ct
            .to_str()
            .is_ok_and(|v| v.contains("text/event-stream"));

    let mut builder = axum::http::Response::builder()
        .status(status)
        .header(header::CONTENT_TYPE, ct)
        .header(header::CACHE_CONTROL, "no-store")
        .header("x-content-type-options", "nosniff");
    if streaming {
        builder = builder.header("x-accel-buffering", "no");
    }

    let body = if streaming {
        Body::new(resp.into_body())
    } else {
        match http_body_util::Limited::new(resp.into_body(), 8 * 1024 * 1024)
            .collect()
            .await
        {
            Ok(col) => Body::from(col.to_bytes()),
            Err(e) => return err_resp(StatusCode::BAD_GATEWAY, format!("agent_body: {e}")),
        }
    };
    builder
        .body(body)
        .unwrap_or_else(|e| err_resp(StatusCode::INTERNAL_SERVER_ERROR, e.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aeb_hard_brake_distance_scales_with_speed() {
        assert!((aeb_hard_brake_distance_m(0.0) - 0.45).abs() < 1e-6);
        assert!((aeb_hard_brake_distance_m(0.08) - 0.45).abs() < 1e-6);
        assert!((aeb_hard_brake_distance_m(0.18) - 0.485).abs() < 1e-6);
        assert!((aeb_hard_brake_distance_m(0.28) - 0.520).abs() < 1e-6);
        assert!((aeb_max_vx_for_distance(0.95) - 0.40).abs() < 1e-6);
        assert!((aeb_max_vx_for_distance(0.60) - 0.0675).abs() < 1e-4);
        assert!((aeb_max_vx_for_distance(0.45) - 0.06).abs() < 1e-6);
    }
}


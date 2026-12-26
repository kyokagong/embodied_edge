//! Pure-Rust read-only media server (`x2-media-server`) for Lingxi X2.
//! Replaces legacy `x2_media_bridge.py` with zero Python/OpenCV dependencies while maintaining
//! 100% HTTP/SSE/MJPEG/JSON schema compatibility across all existing `/v1/x2/vision/*`,
//! `/v1/x2/lidar/*`, `/v1/x2/media/stream`, and `/health` endpoints, plus read-only map image
//! (`/v1/x2/maps/{map_id}/image.png`) and obstacle polygon (`/v1/x2/perception/obstacles`) feeds.
use crate::adapters::x2::{
    media_codec::{
        decode_jpeg_rgb, depth_u16_to_turbo_rgb, encode_jpeg_rgb, encode_png_gray16,
        jpeg_dimensions, maybe_resize_jpeg, prepare_llm_frame, resize_rgb_bilinear, rotate_rgb_180,
    },
    v4l2_capture,
};
use axum::{
    body::Body,
    extract::{Path as AxumPath, Query, State},
    http::{header, HeaderMap, HeaderValue, StatusCode},
    response::{IntoResponse, Response},
    routing::get,
    Json, Router,
};
use base64::{engine::general_purpose::STANDARD as B64, Engine as _};
use futures::stream;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    collections::{HashMap, VecDeque},
    net::SocketAddr,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
use tokio::sync::Notify;

pub const ROS_RGB_STREAMS: &[(&str, &str, &str)] = &[
    (
        "rgbd_rgb",
        "前视 RGB-D 彩色",
        "/aima/hal/sensor/rgbd_head_front/rgb_image/compressed",
    ),
    (
        "front_center",
        "头部前视居中 RGB",
        "/aima/hal/sensor/rgb_head_front_center/rgb_image/compressed",
    ),
    (
        "rear",
        "头部后视 RGB",
        "/aima/hal/sensor/rgb_head_rear/rgb_image/compressed",
    ),
    (
        "stereo_left",
        "前视双目左 RGB",
        "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed",
    ),
    (
        "stereo_right",
        "前视双目右 RGB",
        "/aima/hal/sensor/stereo_head_front_right/rgb_image/compressed",
    ),
];

pub const WRIST_STREAMS: &[(&str, &str, &str)] = &[
    (
        "wrist_left_rgb",
        "左夹爪 D405 RGB",
        "/aima/hal/sensor/rgbd_wrist_left/rgb_image/compressed",
    ),
    (
        "wrist_right_rgb",
        "右夹爪 D405 RGB",
        "/aima/hal/sensor/rgbd_wrist_right/rgb_image/compressed",
    ),
];

pub const ALL_VISION_ORDER: &[&str] = &[
    "rgbd_rgb",
    "front_center",
    "rear",
    "stereo_left",
    "stereo_right",
    "wrist_left_rgb",
    "wrist_right_rgb",
    "rgbd_depth_color",
];

pub const DEPTH_TOPIC: &str = "/aima/hal/sensor/rgbd_head_front/depth_image";
pub const DEPTH_INFO_TOPIC: &str = "/aima/hal/sensor/rgbd_head_front/depth_camera_info";
pub const OBSTACLE_POLYGON_TOPIC: &str = "/perception/debug/obstacle_polygon";

#[derive(Debug, Clone)]
pub struct MediaServerConfig {
    pub host: String,
    pub port: u16,
    pub lidar_topic: String,
    pub enable_v4l2: bool,
    pub maps_dir: PathBuf,
}

impl Default for MediaServerConfig {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".into(),
            port: 9741,
            lidar_topic: "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling".into(),
            enable_v4l2: true,
            maps_dir: PathBuf::from("/agibot/data/var/MapManagerModule"),
        }
    }
}

struct FrameSlotInner {
    topic: String,
    jpeg: Option<Arc<Vec<u8>>>,
    seq: u64,
    stamp_ms: u64,
    width: Option<u32>,
    height: Option<u32>,
    timestamps: VecDeque<u64>,
    extra: Option<Value>,
    // Shared pre-encoded preview cache for O(1) multi-client SSE streaming
    preview_width: usize,
    preview_seq: u64,
    preview_b64: Option<Arc<String>>,
}

pub struct FrameSlot {
    pub stream_id: String,
    pub label: String,
    inner: Mutex<FrameSlotInner>,
    notify: Notify,
}

impl FrameSlot {
    pub fn new(stream_id: &str, label: &str, topic: &str) -> Self {
        Self {
            stream_id: stream_id.to_string(),
            label: label.to_string(),
            inner: Mutex::new(FrameSlotInner {
                topic: topic.to_string(),
                jpeg: None,
                seq: 0,
                stamp_ms: 0,
                width: None,
                height: None,
                timestamps: VecDeque::with_capacity(32),
                extra: None,
                preview_width: 0,
                preview_seq: 0,
                preview_b64: None,
            }),
            notify: Notify::new(),
        }
    }

    pub fn set_topic(&self, topic: String) {
        if let Ok(mut g) = self.inner.lock() {
            g.topic = topic;
        }
    }

    pub fn put(
        &self,
        jpeg: Vec<u8>,
        now_ms: u64,
        width: Option<u32>,
        height: Option<u32>,
        extra: Option<Value>,
    ) {
        self.put_with_preview(jpeg, now_ms, width, height, extra, None);
    }

    pub fn put_with_preview(
        &self,
        jpeg: Vec<u8>,
        now_ms: u64,
        width: Option<u32>,
        height: Option<u32>,
        extra: Option<Value>,
        preview: Option<(usize, String)>,
    ) {
        let dims = if width.is_none() || height.is_none() {
            jpeg_dimensions(&jpeg)
        } else {
            None
        };
        if let Ok(mut g) = self.inner.lock() {
            g.jpeg = Some(Arc::new(jpeg));
            g.seq = g.seq.saturating_add(1);
            g.stamp_ms = now_ms;
            if let Some(w) = width.or_else(|| dims.map(|d| d.0)) {
                g.width = Some(w);
            }
            if let Some(h) = height.or_else(|| dims.map(|d| d.1)) {
                g.height = Some(h);
            }
            if let Some(ex) = extra {
                g.extra = Some(ex);
            }
            if let Some((pw, b64)) = preview {
                g.preview_width = pw;
                g.preview_seq = g.seq;
                g.preview_b64 = Some(Arc::new(b64));
            }
            if g.timestamps.len() >= 30 {
                g.timestamps.pop_front();
            }
            g.timestamps.push_back(now_ms);
        }
        self.notify.notify_waiters();
    }

    pub fn put_preview_b64(&self, width: usize, seq: u64, b64: String) {
        if let Ok(mut g) = self.inner.lock() {
            if seq >= g.preview_seq {
                g.preview_width = width;
                g.preview_seq = seq;
                g.preview_b64 = Some(Arc::new(b64));
            }
        }
    }

    pub fn preview_snapshot(
        &self,
        desired_width: usize,
        now_ms: u64,
    ) -> (Option<Arc<String>>, u64, u64, f64) {
        let g = self.inner.lock().unwrap();
        let fps = compute_fps(&g.timestamps, now_ms);
        if g.preview_seq > 0 && (desired_width == 0 || g.preview_width == desired_width) {
            return (g.preview_b64.clone(), g.preview_seq, g.stamp_ms, fps);
        }
        (None, g.seq, g.stamp_ms, fps)
    }

    pub fn snapshot(&self) -> (Option<Arc<Vec<u8>>>, u64, u64) {
        let g = self.inner.lock().unwrap();
        (g.jpeg.clone(), g.seq, g.stamp_ms)
    }

    pub fn fps(&self, now_ms: u64) -> f64 {
        let g = self.inner.lock().unwrap();
        compute_fps(&g.timestamps, now_ms)
    }

    pub fn health(&self, now_ms: u64) -> Value {
        let g = self.inner.lock().unwrap();
        let age = if g.stamp_ms > 0 {
            Some(now_ms.saturating_sub(g.stamp_ms))
        } else {
            None
        };
        let stale = age.map(|a| a > 2000).unwrap_or(true);
        let bytes_len = g.jpeg.as_ref().map(|b| b.len());
        let fps = compute_fps(&g.timestamps, now_ms);
        let mut obj = json!({
            "id": self.stream_id,
            "label": self.label,
            "topic": g.topic,
            "fps": fps,
            "age_ms": age,
            "stale": stale,
            "seq": g.seq,
            "width": g.width,
            "height": g.height,
            "bytes": bytes_len,
        });
        if let Some(ex) = &g.extra {
            obj["depth_stats"] = ex.clone();
        }
        obj
    }
}

fn compute_fps(ts: &VecDeque<u64>, now_ms: u64) -> f64 {
    if ts.len() < 2 {
        return 0.0;
    }
    let last = *ts.back().unwrap();
    if now_ms.saturating_sub(last) > 2500 {
        return 0.0;
    }
    let first = *ts.front().unwrap();
    let span = (last.saturating_sub(first)) as f64 / 1000.0;
    if span <= 0.001 {
        return 0.0;
    }
    (((ts.len() - 1) as f64 / span) * 100.0).round() / 100.0
}

#[derive(Debug, Clone, Serialize)]
struct CameraInfoData {
    width: u32,
    height: u32,
    distortion_model: String,
    k: Vec<f64>,
    d: Vec<f64>,
    r: Vec<f64>,
    p: Vec<f64>,
    fx: Option<f64>,
    fy: Option<f64>,
    cx: Option<f64>,
    cy: Option<f64>,
    stamp_ms: u64,
}

struct DepthRawSlot {
    width: u32,
    height: u32,
    data: Vec<u16>,
    seq: u64,
    stamp_ms: u64,
}

struct RgbdRawSlot {
    jpeg: Vec<u8>,
    seq: u64,
}

struct LidarRawSlot {
    point_step: usize,
    x_off: usize,
    y_off: usize,
    z_off: usize,
    frame_id: String,
    data: Vec<u8>,
    seq: u64,
}

#[derive(Debug, Clone, Default, Serialize)]
struct NearestSectors {
    front: Option<f64>,
    rear: Option<f64>,
    left: Option<f64>,
    right: Option<f64>,
}

#[derive(Debug, Clone, Default, Serialize)]
struct FloorObstacleState {
    stamp_ms: u64,
    low_points_mm: Vec<i16>,
    front: Option<f64>,
    left: Option<f64>,
    right: Option<f64>,
    corridor_front: Option<f64>,
    dropoff: bool,
    floor_inliers: usize,
}

struct BevState {
    seq: u64,
    stamp_ms: u64,
    raw_points: usize,
    points_mm: Vec<i16>,
    obs3d_points_mm: Vec<i16>,
    obs3d_frame_id: String,
    dense_frames: VecDeque<(u64, Vec<[f32; 3]>)>,
    nearest: NearestSectors,
    corridor_front: Option<f64>,
    timestamps: VecDeque<u64>,
}

impl Default for BevState {
    fn default() -> Self {
        Self {
            seq: 0,
            stamp_ms: 0,
            raw_points: 0,
            points_mm: Vec::new(),
            obs3d_points_mm: Vec::new(),
            obs3d_frame_id: "lidar_chest_front".into(),
            dense_frames: VecDeque::with_capacity(14),
            nearest: NearestSectors::default(),
            corridor_front: None,
            timestamps: VecDeque::with_capacity(32),
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct ObstaclePolygon {
    pub id: i32,
    pub frame_id: String,
    pub points: Vec<[f32; 3]>,
}

#[derive(Default)]
struct ObstaclePolygonsState {
    seq: u64,
    stamp_ms: u64,
    polygons: Vec<ObstaclePolygon>,
}

pub struct MediaState {
    boot: Instant,
    pub cfg: MediaServerConfig,
    pub stop: Arc<AtomicBool>,
    pub sse_clients: Arc<AtomicUsize>,
    pub slots: HashMap<String, Arc<FrameSlot>>,
    wrist_ros_rx: HashMap<String, Arc<AtomicU64>>,
    rgbd_raw: Mutex<RgbdRawSlot>,
    depth_raw: Mutex<Option<DepthRawSlot>>,
    depth_info: Mutex<Option<CameraInfoData>>,
    head_cam_infos: Mutex<HashMap<String, CameraInfoData>>,
    lidar_raw: Mutex<Option<LidarRawSlot>>,
    bev: Mutex<BevState>,
    floor_obs: Mutex<FloorObstacleState>,
    obstacles: Mutex<ObstaclePolygonsState>,
}

impl MediaState {
    pub fn new(cfg: MediaServerConfig) -> Arc<Self> {
        let mut slots = HashMap::new();
        for &(sid, label, topic) in ROS_RGB_STREAMS {
            slots.insert(sid.to_string(), Arc::new(FrameSlot::new(sid, label, topic)));
        }
        let mut wrist_ros_rx = HashMap::new();
        for &(sid, label, topic) in WRIST_STREAMS {
            slots.insert(sid.to_string(), Arc::new(FrameSlot::new(sid, label, topic)));
            wrist_ros_rx.insert(sid.to_string(), Arc::new(AtomicU64::new(0)));
        }
        slots.insert(
            "rgbd_depth_color".to_string(),
            Arc::new(FrameSlot::new(
                "rgbd_depth_color",
                "前视 RGB-D 深度伪彩",
                DEPTH_TOPIC,
            )),
        );
        Arc::new(Self {
            boot: Instant::now(),
            cfg,
            stop: Arc::new(AtomicBool::new(false)),
            sse_clients: Arc::new(AtomicUsize::new(0)),
            slots,
            wrist_ros_rx,
            rgbd_raw: Mutex::new(RgbdRawSlot {
                jpeg: Vec::new(),
                seq: 0,
            }),
            depth_raw: Mutex::new(None),
            depth_info: Mutex::new(None),
            head_cam_infos: Mutex::new(HashMap::new()),
            lidar_raw: Mutex::new(None),
            bev: Mutex::new(BevState::default()),
            floor_obs: Mutex::new(FloorObstacleState::default()),
            obstacles: Mutex::new(ObstaclePolygonsState::default()),
        })
    }

    pub fn mono_ms(&self) -> u64 {
        self.boot.elapsed().as_millis() as u64 + 1
    }

    pub fn ingest_rgb(&self, sid: &str, is_wrist: bool, data: Vec<u8>) {
        if data.is_empty() {
            return;
        }
        let now = self.mono_ms();
        if is_wrist {
            if let Some(rx) = self.wrist_ros_rx.get(sid) {
                rx.store(now, Ordering::Relaxed);
            }
            if let Some(slot) = self.slots.get(sid) {
                let preview = B64.encode(&data);
                slot.put_with_preview(data, now, None, None, None, Some((0, preview)));
            }
            return;
        }
        if sid == "rgbd_rgb" {
            // Queue latest raw frame for dedicated 180-deg flip worker so ROS thread stays zero-overhead.
            if let Ok(mut g) = self.rgbd_raw.lock() {
                g.jpeg = data;
                g.seq = g.seq.saturating_add(1);
            }
            return;
        }
        if let Some(slot) = self.slots.get(sid) {
            slot.put(data, now, None, None, None);
        }
    }

    pub fn ingest_depth_raw(&self, width: u32, height: u32, raw_bytes: &[u8]) {
        let count = (width as usize).saturating_mul(height as usize);
        if count == 0 || raw_bytes.len() < count * 2 {
            return;
        }
        let mut pixels = Vec::with_capacity(count);
        for chunk in raw_bytes[..count * 2].chunks_exact(2) {
            pixels.push(u16::from_le_bytes([chunk[0], chunk[1]]));
        }
        let now = self.mono_ms();
        if let Ok(mut g) = self.depth_raw.lock() {
            let next_seq = g.as_ref().map(|d| d.seq + 1).unwrap_or(1);
            *g = Some(DepthRawSlot {
                width,
                height,
                data: pixels,
                seq: next_seq,
                stamp_ms: now,
            });
        }
    }

    pub fn ingest_depth_info(
        &self,
        width: u32,
        height: u32,
        distortion_model: String,
        k: Vec<f64>,
        d: Vec<f64>,
        r: Vec<f64>,
        p: Vec<f64>,
    ) {
        let fx = k.first().copied().filter(|&v| v > 0.0);
        let fy = k.get(4).copied().filter(|&v| v > 0.0);
        let cx = k.get(2).copied();
        let cy = k.get(5).copied();
        if let Ok(mut g) = self.depth_info.lock() {
            *g = Some(CameraInfoData {
                width,
                height,
                distortion_model,
                k,
                d,
                r,
                p,
                fx,
                fy,
                cx,
                cy,
                stamp_ms: self.mono_ms(),
            });
        }
    }

    pub fn ingest_head_cam_info(
        &self,
        cam_id: &str,
        width: u32,
        height: u32,
        distortion_model: String,
        k: Vec<f64>,
        d: Vec<f64>,
        r: Vec<f64>,
        p: Vec<f64>,
    ) {
        let fx = k.first().copied();
        let fy = k.get(4).copied();
        let cx = k.get(2).copied();
        let cy = k.get(5).copied();
        if let Ok(mut g) = self.head_cam_infos.lock() {
            g.insert(
                cam_id.to_string(),
                CameraInfoData {
                    width,
                    height,
                    distortion_model,
                    k,
                    d,
                    r,
                    p,
                    fx,
                    fy,
                    cx,
                    cy,
                    stamp_ms: self.mono_ms(),
                },
            );
        }
    }

    pub fn ingest_lidar(
        &self,
        point_step: usize,
        x_off: usize,
        y_off: usize,
        z_off: usize,
        frame_id: String,
        data: Vec<u8>,
    ) {
        if point_step == 0 || data.is_empty() {
            return;
        }
        if let Ok(mut g) = self.lidar_raw.lock() {
            let next_seq = g.as_ref().map(|l| l.seq + 1).unwrap_or(1);
            *g = Some(LidarRawSlot {
                point_step,
                x_off,
                y_off,
                z_off,
                frame_id,
                data,
                seq: next_seq,
            });
        }
    }

    pub fn ingest_obstacle_polygons(&self, polygons: Vec<ObstaclePolygon>) {
        if let Ok(mut g) = self.obstacles.lock() {
            g.seq = g.seq.saturating_add(1);
            g.stamp_ms = self.mono_ms();
            g.polygons = polygons;
        }
    }

    pub fn spawn_workers(self: &Arc<Self>) {
        // 1) rgbd_rgb 180-deg upright rectification worker (~8-10 Hz)
        {
            let st = Arc::clone(self);
            let _ = thread::Builder::new()
                .name("x2-rgbd-rot".into())
                .spawn(move || {
                    let mut last_seq = 0u64;
                    while !st.stop.load(Ordering::Acquire) {
                        let maybe = {
                            let g = st.rgbd_raw.lock().unwrap();
                            if g.seq != last_seq && !g.jpeg.is_empty() {
                                Some((g.seq, g.jpeg.clone()))
                            } else {
                                None
                            }
                        };
                        if let Some((seq, raw)) = maybe {
                            last_seq = seq;
                            let now = st.mono_ms();
                            if let Some((rgb, w, h)) = decode_jpeg_rgb(&raw) {
                                let rot = rotate_rgb_180(&rgb, w, h);
                                let enc = encode_jpeg_rgb(&rot, w, h, 82);
                                // Generate the 384px SSE preview directly from the already-rotated RGB
                                // so h_media_stream never decodes rgbd_rgb a second time.
                                let preview = if w > 384 {
                                    let nh = ((h as f32 * 384.0 / w as f32).round() as usize).max(1);
                                    let sm = resize_rgb_bilinear(&rot, w, h, 384, nh);
                                    let sm_jpg = encode_jpeg_rgb(&sm, 384, nh, 70);
                                    if !sm_jpg.is_empty() {
                                        Some((384usize, B64.encode(&sm_jpg)))
                                    } else {
                                        None
                                    }
                                } else if !enc.is_empty() {
                                    Some((384usize, B64.encode(&enc)))
                                } else {
                                    None
                                };
                                if !enc.is_empty() {
                                    if let Some(slot) = st.slots.get("rgbd_rgb") {
                                        slot.put_with_preview(
                                            enc,
                                            now,
                                            Some(w as u32),
                                            Some(h as u32),
                                            None,
                                            preview,
                                        );
                                    }
                                }
                            } else if let Some(slot) = st.slots.get("rgbd_rgb") {
                                slot.put(raw, now, None, None, None);
                            }
                            thread::sleep(Duration::from_millis(100));
                        } else {
                            thread::sleep(Duration::from_millis(25));
                        }
                    }
                });
        }

        // 2) depth pseudocolor + center/min stats worker (~8 Hz)
        {
            let st = Arc::clone(self);
            let _ = thread::Builder::new()
                .name("x2-depth-color".into())
                .spawn(move || {
                    let mut last_seq = 0u64;
                    while !st.stop.load(Ordering::Acquire) {
                        let maybe = {
                            let g = st.depth_raw.lock().unwrap();
                            match g.as_ref() {
                                Some(d) if d.seq != last_seq => {
                                    Some((d.seq, d.width, d.height, d.data.clone()))
                                }
                                _ => None,
                            }
                        };
                        if let Some((seq, w, h, raw)) = maybe {
                            last_seq = seq;
                            let wu = w as usize;
                            let hu = h as usize;
                            // Compute ground-plane aligned RGB-D low obstacles & drop-off in raw optical frame
                            // (factory R_baselink_sensor already bakes in the upside-down mount).
                            let (fx, fy, cx_i, cy_i) = {
                                let g = st.depth_info.lock().unwrap();
                                match g.as_ref() {
                                    Some(info)
                                        if info.width == w
                                            && info.height == h
                                            && info.fx.is_some()
                                            && info.fy.is_some() =>
                                    {
                                        (
                                            info.fx.unwrap(),
                                            info.fy.unwrap(),
                                            info.cx.unwrap_or(w as f64 * 0.5),
                                            info.cy.unwrap_or(h as f64 * 0.5),
                                        )
                                    }
                                    _ => (
                                        619.0026245117188 * (w as f64 / 1280.0),
                                        619.0026245117188 * (h as f64 / 720.0),
                                        635.5 * (w as f64 / 1280.0),
                                        367.5 * (h as f64 / 720.0),
                                    ),
                                }
                            };
                            let mut floor_out =
                                extract_rgbd_floor_obstacles(&raw, wu, hu, fx, fy, cx_i, cy_i);
                            floor_out.stamp_ms = st.mono_ms();
                            if let Ok(mut fg) = st.floor_obs.lock() {
                                *fg = floor_out;
                            }

                            let rotated: Vec<u16> = raw.into_iter().rev().collect();
                            let total = (wu * hu).max(1);
                            let valid_count =
                                rotated.iter().filter(|&&d| (200..=4000).contains(&d)).count();
                            let valid_ratio =
                                ((valid_count as f64 / total as f64) * 1000.0).round() / 1000.0;

                            let cy = hu / 2;
                            let cx = wu / 2;
                            let mut patch = Vec::new();
                            for py in cy.saturating_sub(10)..(cy + 10).min(hu) {
                                for px in cx.saturating_sub(10)..(cx + 10).min(wu) {
                                    let v = rotated[py * wu + px];
                                    if (200..=4000).contains(&v) {
                                        patch.push(v);
                                    }
                                }
                            }
                            patch.sort_unstable();
                            let center_m = if !patch.is_empty() {
                                Some(((patch[patch.len() / 2] as f64 / 1000.0) * 1000.0).round() / 1000.0)
                            } else {
                                None
                            };

                            let mut sub = Vec::new();
                            for py in (0..hu).step_by(4) {
                                for px in (0..wu).step_by(4) {
                                    let v = rotated[py * wu + px];
                                    if (200..=4000).contains(&v) {
                                        sub.push(v);
                                    }
                                }
                            }
                            sub.sort_unstable();
                            let min_valid_m = if !sub.is_empty() {
                                let idx = (sub.len() * 2 / 100).min(sub.len() - 1);
                                Some(((sub[idx] as f64 / 1000.0) * 1000.0).round() / 1000.0)
                            } else {
                                None
                            };

                            let turbo =
                                depth_u16_to_turbo_rgb(&rotated, wu, hu, 424, 240, 200, 4000);
                            let jpg = encode_jpeg_rgb(&turbo, 424, 240, 78);
                            if !jpg.is_empty() {
                                if let Some(slot) = st.slots.get("rgbd_depth_color") {
                                    let b64 = B64.encode(&jpg);
                                    slot.put_with_preview(
                                        jpg,
                                        st.mono_ms(),
                                        Some(424),
                                        Some(240),
                                        Some(json!({
                                            "center_m": center_m,
                                            "min_valid_m": min_valid_m,
                                            "valid_ratio": valid_ratio,
                                        })),
                                        Some((0, b64)),
                                    );
                                }
                            }
                            thread::sleep(Duration::from_millis(120));
                        } else {
                            thread::sleep(Duration::from_millis(30));
                        }
                    }
                });
        }

        // 3) LiDAR BEV / 3D obstacles / dense cloud worker (~8 Hz)
        {
            let st = Arc::clone(self);
            let _ = thread::Builder::new()
                .name("x2-lidar-proc".into())
                .spawn(move || {
                    let mut last_seq = 0u64;
                    while !st.stop.load(Ordering::Acquire) {
                        let maybe = {
                            let g = st.lidar_raw.lock().unwrap();
                            match g.as_ref() {
                                Some(l) if l.seq != last_seq => Some((
                                    l.seq,
                                    l.point_step,
                                    l.x_off,
                                    l.y_off,
                                    l.z_off,
                                    l.frame_id.clone(),
                                    l.data.clone(),
                                )),
                                _ => None,
                            }
                        };
                        if let Some((seq, step, x_off, y_off, z_off, frame_id, buf)) = maybe {
                            last_seq = seq;
                            st.process_lidar_frame(step, x_off, y_off, z_off, frame_id, &buf);
                            thread::sleep(Duration::from_millis(120));
                        } else {
                            thread::sleep(Duration::from_millis(30));
                        }
                    }
                });
        }

        // 4) Optional pure-Rust V4L2 fallback threads for wrist D405 cameras
        if self.cfg.enable_v4l2 {
            for (sid, vidx) in v4l2_capture::discover_wrist_v4l2_devices() {
                if let Some(slot) = self.slots.get(&sid) {
                    slot.set_topic(format!("/dev/video{vidx} (D405 V4L2)"));
                    let st = Arc::clone(self);
                    let sid_clone = sid.clone();
                    let rx_flag = self.wrist_ros_rx.get(&sid).cloned();
                    let slot_ref = Arc::clone(slot);
                    let _ = v4l2_capture::spawn_wrist_v4l2_worker(
                        sid_clone,
                        vidx,
                        Arc::clone(&self.stop),
                        move || {
                            if let Some(rx) = &rx_flag {
                                let last = rx.load(Ordering::Relaxed);
                                last > 0 && st.mono_ms().saturating_sub(last) < 2000
                            } else {
                                false
                            }
                        },
                        {
                            let st_cb = Arc::clone(self);
                            move |jpg, w, h| {
                                let b64 = B64.encode(&jpg);
                                slot_ref.put_with_preview(
                                    jpg,
                                    st_cb.mono_ms(),
                                    Some(w),
                                    Some(h),
                                    None,
                                    Some((0, b64)),
                                );
                            }
                        },
                    );
                }
            }
        }

        // 5) Dedicated per-camera background preview encoders (384px) for high-res ROS RGB cameras.
        // Runs off Tokio async threads, encodes once per frame across all SSE clients, and stays idle
        // (after 1 warmup frame) when no browser SSE stream is connected.
        for &sid in &["front_center", "rear", "stereo_left", "stereo_right"] {
            if let Some(slot) = self.slots.get(sid).cloned() {
                let st = Arc::clone(self);
                let _ = thread::Builder::new()
                    .name(format!("x2-prev-{sid}"))
                    .spawn(move || {
                        let mut last_seq = 0u64;
                        while !st.stop.load(Ordering::Acquire) {
                            let active = st.sse_clients.load(Ordering::Relaxed) > 0;
                            if !active && last_seq > 0 {
                                thread::sleep(Duration::from_millis(80));
                                continue;
                            }
                            let (jpeg_opt, seq, _) = slot.snapshot();
                            if let Some(jpeg) = jpeg_opt {
                                if seq != last_seq {
                                    let t0 = Instant::now();
                                    let resized = maybe_resize_jpeg(&jpeg, 384, 70);
                                    let b64 = B64.encode(&resized);
                                    slot.put_preview_b64(384, seq, b64);
                                    last_seq = seq;
                                    // Cap per-camera preview encoding at ~8.5 Hz to match max console stream FPS
                                    let min_period = Duration::from_millis(115);
                                    let spent = t0.elapsed();
                                    if spent < min_period {
                                        thread::sleep(min_period - spent);
                                    }
                                    continue;
                                }
                            }
                            thread::sleep(Duration::from_millis(20));
                        }
                    });
            }
        }
    }

    fn process_lidar_frame(
        &self,
        step: usize,
        x_off: usize,
        y_off: usize,
        z_off: usize,
        frame_id: String,
        buf: &[u8],
    ) {
        let n = buf.len() / step;
        if n == 0 || x_off + 4 > step || y_off + 4 > step || z_off + 4 > step {
            return;
        }
        let mut bev_cells: HashMap<(i32, i32), (f32, f32)> = HashMap::with_capacity(2048);
        let mut obs3d_cells: HashMap<(i32, i32, i32), [f32; 3]> = HashMap::with_capacity(1500);
        let mut dense_pts: Vec<[f32; 3]> = Vec::with_capacity(4096);
        let mut r_front = Vec::new();
        let mut r_rear = Vec::new();
        let mut r_left = Vec::new();
        let mut r_right = Vec::new();
        let mut r_corridor = Vec::new();

        for i in 0..n {
            let base = i * step;
            let x = f32::from_le_bytes(buf[base + x_off..base + x_off + 4].try_into().unwrap());
            let y = f32::from_le_bytes(buf[base + y_off..base + y_off + 4].try_into().unwrap());
            let z = f32::from_le_bytes(buf[base + z_off..base + z_off + 4].try_into().unwrap());
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            let r2 = x * x + y * y;
            // Lower Z bound from -0.35 m -> -0.78 m (chest LiDAR ~0.96 m above ground),
            // capturing chair/table legs and box corners down to ~0.18 m off the floor without carpet clutter.
            if (-0.78..=1.20).contains(&z) && r2 >= 0.16 * 0.16 && r2 <= 12.0 * 12.0 {
                let r = r2.sqrt();
                // Chest LiDAR sits +0.1026 m ahead of base_link (pelvis); convert corridor x into base_link frame
                // so LiDAR and downward RGB-D share the exact same physical braking coordinate frame.
                if x >= 0.16 && y.abs() <= 0.34 {
                    r_corridor.push(x + 0.1026);
                }
                if r2 >= 0.22 * 0.22 {
                    if x > 0.0 && y.abs() <= x {
                        r_front.push(r);
                    } else if x < 0.0 && y.abs() <= -x {
                        r_rear.push(r);
                    } else if y > 0.0 && x.abs() < y {
                        r_left.push(r);
                    } else if y < 0.0 && x.abs() < -y {
                        r_right.push(r);
                    }
                    let gx = (x * 20.0).floor() as i32;
                    let gy = (y * 20.0).floor() as i32;
                    bev_cells.entry((gx, gy)).or_insert((x, y));
                }
            }
            if r2 >= 0.24 * 0.24 {
                if (0.15..=1.20).contains(&x)
                    && (-0.85..=0.85).contains(&y)
                    && (-0.45..=0.80).contains(&z)
                {
                    let vx = (x / 0.03).floor() as i32;
                    let vy = (y / 0.03).floor() as i32;
                    let vz = (z / 0.03).floor() as i32;
                    obs3d_cells.entry((vx, vy, vz)).or_insert([x, y, z]);
                }
                if (0.16..=1.85).contains(&x)
                    && (-0.95..=0.95).contains(&y)
                    && (-0.50..=1.15).contains(&z)
                {
                    dense_pts.push([x, y, z]);
                }
            }
        }

        let pct1 = |mut v: Vec<f32>| -> Option<f64> {
            if v.is_empty() {
                return None;
            }
            v.sort_by(|a, b| a.total_cmp(b));
            let idx = (v.len() / 100).min(v.len() - 1);
            Some(((v[idx] as f64) * 100.0).round() / 100.0)
        };
        let nearest = NearestSectors {
            front: pct1(r_front),
            rear: pct1(r_rear),
            left: pct1(r_left),
            right: pct1(r_right),
        };
        let corridor_front = pct1(r_corridor);

        let bev_vec: Vec<(f32, f32)> = bev_cells.into_values().collect();
        let bev_stride = (bev_vec.len() / 1500).max(1);
        let mut points_mm = Vec::with_capacity(bev_vec.len().min(1500) * 2);
        for (x, y) in bev_vec.into_iter().step_by(bev_stride).take(1500) {
            points_mm.push((x * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
            points_mm.push((y * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
        }

        let obs_vec: Vec<[f32; 3]> = obs3d_cells.into_values().collect();
        let obs_stride = (obs_vec.len() / 1200).max(1);
        let mut obs3d_points_mm = Vec::with_capacity(obs_vec.len().min(1200) * 3);
        for p in obs_vec.into_iter().step_by(obs_stride).take(1200) {
            obs3d_points_mm.push((p[0] * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
            obs3d_points_mm.push((p[1] * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
            obs3d_points_mm.push((p[2] * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
        }

        let now = self.mono_ms();
        let mut g = self.bev.lock().unwrap();
        g.seq = g.seq.saturating_add(1);
        g.stamp_ms = now;
        g.raw_points = n;
        g.points_mm = points_mm;
        g.obs3d_points_mm = obs3d_points_mm;
        if !frame_id.is_empty() {
            g.obs3d_frame_id = frame_id;
        }
        if !dense_pts.is_empty() {
            if g.dense_frames.len() >= 12 {
                g.dense_frames.pop_front();
            }
            g.dense_frames.push_back((now, dense_pts));
        }
        g.nearest = nearest;
        g.corridor_front = corridor_front;
        if g.timestamps.len() >= 30 {
            g.timestamps.pop_front();
        }
        g.timestamps.push_back(now);
    }

    pub fn bev_payload(&self) -> Value {
        let now = self.mono_ms();
        let g = self.bev.lock().unwrap();
        let f = self.floor_obs.lock().unwrap();
        let age = if g.stamp_ms > 0 {
            Some(now.saturating_sub(g.stamp_ms))
        } else {
            None
        };
        let f_age = if f.stamp_ms > 0 {
            Some(now.saturating_sub(f.stamp_ms))
        } else {
            None
        };
        let f_stale = f_age.map(|a| a > 2000).unwrap_or(true);
        let low_points_mm: &[i16] = if f_stale { &[] } else { &f.low_points_mm };
        let g_stale = age.map(|a| a > 2000).unwrap_or(true);
        let l_corridor = if g_stale { None } else { g.corridor_front };
        let f_corridor = if f_stale { None } else { f.corridor_front };
        let corridor_front_m = match (l_corridor, f_corridor) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        };
        let fps = compute_fps(&g.timestamps, now);
        json!({
            "seq": g.seq,
            "stamp_ms": g.stamp_ms,
            "age_ms": age,
            "stale": g_stale,
            "fps": fps,
            "raw_points": g.raw_points,
            "bev_points": g.points_mm.len() / 2,
            "nearest_m": g.nearest,
            "lidar_corridor_front_m": l_corridor,
            "corridor_front_m": corridor_front_m,
            "points_mm": g.points_mm,
            "low_points_count": low_points_mm.len() / 2,
            "low_points_mm": low_points_mm,
            "floor_nearest_m": {
                "front": if f_stale { None } else { f.front },
                "left": if f_stale { None } else { f.left },
                "right": if f_stale { None } else { f.right },
                "corridor_front": f_corridor,
                "dropoff": if f_stale { false } else { f.dropoff },
                "floor_inliers": if f_stale { 0 } else { f.floor_inliers },
                "age_ms": f_age,
                "stale": f_stale,
            },
        })
    }

    pub fn obstacles_3d_payload(&self) -> Value {
        let now = self.mono_ms();
        let g = self.bev.lock().unwrap();
        let age = if g.stamp_ms > 0 {
            Some(now.saturating_sub(g.stamp_ms))
        } else {
            None
        };
        json!({
            "ok": true,
            "seq": g.seq,
            "stamp_ms": g.stamp_ms,
            "age_ms": age,
            "stale": age.map(|a| a > 2000).unwrap_or(true),
            "frame_id": g.obs3d_frame_id,
            "voxel_m": 0.03,
            "point_count": g.obs3d_points_mm.len() / 3,
            "points_mm": g.obs3d_points_mm,
        })
    }

    pub fn dense_3d_payload(&self, max_frames: usize, voxel_m: f64, max_points: usize) -> Value {
        let now = self.mono_ms();
        let max_frames = max_frames.clamp(1, 12);
        let voxel_m = voxel_m.clamp(0.005, 0.05);
        let max_points = max_points.clamp(200, 12000);

        let (seq, stamp_ms, age, frame_id, recent): (
            u64,
            u64,
            Option<u64>,
            String,
            Vec<Vec<[f32; 3]>>,
        ) = {
            let g = self.bev.lock().unwrap();
            let age = if g.stamp_ms > 0 {
                Some(now.saturating_sub(g.stamp_ms))
            } else {
                None
            };
            let start = g.dense_frames.len().saturating_sub(max_frames);
            let rec = g
                .dense_frames
                .iter()
                .skip(start)
                .filter(|(ts, pts)| now.saturating_sub(*ts) <= 2500 && !pts.is_empty())
                .map(|(_, pts)| pts.clone())
                .collect();
            (g.seq, g.stamp_ms, age, g.obs3d_frame_id.clone(), rec)
        };

        if recent.is_empty() {
            return json!({
                "ok": true,
                "seq": seq,
                "stamp_ms": stamp_ms,
                "age_ms": age,
                "stale": age.map(|a| a > 2000).unwrap_or(true),
                "frame_id": frame_id,
                "frames_used": 0,
                "raw_points_total": 0,
                "voxel_m": (voxel_m * 10000.0).round() / 10000.0,
                "point_count": 0,
                "points_mm": [],
            });
        }

        let frames_used = recent.len();
        let mut raw_total = 0usize;
        let mut accum: HashMap<(i32, i32, i32), (f64, f64, f64, u32)> = HashMap::with_capacity(8192);
        for frame in &recent {
            raw_total += frame.len();
            for p in frame {
                let gx = (p[0] as f64 / voxel_m).floor() as i32;
                let gy = (p[1] as f64 / voxel_m).floor() as i32;
                let gz = (p[2] as f64 / voxel_m).floor() as i32;
                let e = accum.entry((gx, gy, gz)).or_insert((0.0, 0.0, 0.0, 0));
                e.0 += p[0] as f64;
                e.1 += p[1] as f64;
                e.2 += p[2] as f64;
                e.3 += 1;
            }
        }

        let min_count = if frames_used >= 3 {
            let dense_cnt = accum.values().filter(|v| v.3 >= 2).count();
            if dense_cnt >= 30 { 2 } else { 1 }
        } else {
            1
        };
        let mut centroids: Vec<[f64; 3]> = accum
            .into_values()
            .filter(|v| v.3 >= min_count)
            .map(|(sx, sy, sz, c)| [sx / c as f64, sy / c as f64, sz / c as f64])
            .collect();

        let stride = (centroids.len() / max_points).max(1);
        if stride > 1 || centroids.len() > max_points {
            centroids = centroids.into_iter().step_by(stride).take(max_points).collect();
        }

        let mut points_mm = Vec::with_capacity(centroids.len() * 3);
        for c in &centroids {
            points_mm.push((c[0] * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
            points_mm.push((c[1] * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
            points_mm.push((c[2] * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
        }

        json!({
            "ok": true,
            "seq": seq,
            "stamp_ms": stamp_ms,
            "age_ms": age,
            "stale": age.map(|a| a > 2000).unwrap_or(true),
            "frame_id": frame_id,
            "frames_used": frames_used,
            "raw_points_total": raw_total,
            "voxel_m": (voxel_m * 10000.0).round() / 10000.0,
            "point_count": centroids.len(),
            "points_mm": points_mm,
        })
    }

    pub fn raw_depth_png(&self) -> Option<(Vec<u8>, u64, Option<u64>)> {
        let (w, h, data, seq, stamp_ms) = {
            let g = self.depth_raw.lock().unwrap();
            let d = g.as_ref()?;
            (d.width, d.height, d.data.clone(), d.seq, d.stamp_ms)
        };
        let rotated: Vec<u16> = data.into_iter().rev().collect();
        let png = encode_png_gray16(w, h, &rotated);
        if png.is_empty() {
            return None;
        }
        let age = if stamp_ms > 0 {
            Some(self.mono_ms().saturating_sub(stamp_ms))
        } else {
            None
        };
        Some((png, seq, age))
    }

    pub fn depth_camera_info_payload(&self) -> Option<Value> {
        if let Some(info) = self.depth_info.lock().unwrap().clone() {
            if info.fx.is_some() {
                let w = info.width as f64;
                let h = info.height as f64;
                let cx = info.cx.map(|v| (((w - 1.0) - v) * 1000.0).round() / 1000.0);
                let cy = info.cy.map(|v| (((h - 1.0) - v) * 1000.0).round() / 1000.0);
                return Some(json!({
                    "width": info.width,
                    "height": info.height,
                    "fx": info.fx,
                    "fy": info.fy,
                    "cx": cx,
                    "cy": cy,
                    "distortion_model": info.distortion_model,
                    "d": info.d,
                    "stamp_ms": info.stamp_ms,
                    "estimated": false,
                    "upright_rectified": true,
                }));
            }
        }
        let g = self.depth_raw.lock().unwrap();
        let d = g.as_ref()?;
        let w = d.width as f64;
        let h = d.height as f64;
        let fx = ((w / (2.0 * (86.0_f64.to_radians() / 2.0).tan())) * 100.0).round() / 100.0;
        Some(json!({
            "width": d.width,
            "height": d.height,
            "fx": fx,
            "fy": fx,
            "cx": (((w - 1.0) / 2.0) * 100.0).round() / 100.0,
            "cy": (((h - 1.0) / 2.0) * 100.0).round() / 100.0,
            "distortion_model": "plumb_bob",
            "d": [0.0, 0.0, 0.0, 0.0, 0.0],
            "stamp_ms": d.stamp_ms,
            "estimated": true,
            "upright_rectified": true,
        }))
    }

    pub fn head_cameras_info_payload(&self) -> Value {
        let cams = self.head_cam_infos.lock().unwrap().clone();
        let baseline_m = cams.get("stereo_right").and_then(|sr| {
            if sr.p.len() >= 12 && sr.p[0] > 0.0 {
                Some(((sr.p[3] / sr.p[0]).abs() * 1_000_000.0).round() / 1_000_000.0)
            } else {
                None
            }
        });
        json!({
            "ok": true,
            "cameras": cams,
            "stereo_baseline_m": baseline_m,
        })
    }

    pub fn obstacle_polygons_payload(&self) -> Value {
        let now = self.mono_ms();
        let g = self.obstacles.lock().unwrap();
        let age = if g.stamp_ms > 0 {
            Some(now.saturating_sub(g.stamp_ms))
        } else {
            None
        };
        json!({
            "ok": true,
            "topic": OBSTACLE_POLYGON_TOPIC,
            "seq": g.seq,
            "stamp_ms": g.stamp_ms,
            "age_ms": age,
            "stale": age.map(|a| a > 3000).unwrap_or(true),
            "polygon_count": g.polygons.len(),
            "polygons": g.polygons,
        })
    }

    pub fn health_payload(&self) -> Value {
        let now = self.mono_ms();
        let vision: Vec<Value> = ALL_VISION_ORDER
            .iter()
            .filter_map(|sid| self.slots.get(*sid).map(|s| s.health(now)))
            .collect();
        let bev = self.bev_payload();
        let lidar = json!({
            "topic": self.cfg.lidar_topic,
            "fps": bev["fps"],
            "age_ms": bev["age_ms"],
            "stale": bev["stale"],
            "seq": bev["seq"],
            "raw_points": bev["raw_points"],
            "bev_points": bev["bev_points"],
            "nearest_m": bev["nearest_m"],
        });
        json!({
            "ok": true,
            "backend": "rust_x2_media_server",
            "vision": vision,
            "lidar": lidar,
        })
    }
}

pub fn build_router(state: Arc<MediaState>) -> Router {
    Router::new()
        .route("/health", get(h_health))
        .route("/v1/x2/lidar/bev", get(h_lidar_bev))
        .route("/v1/x2/lidar/obstacles_3d", get(h_lidar_obs3d))
        .route("/v1/x2/lidar/dense_3d", get(h_lidar_dense3d))
        .route("/v1/x2/lidar/stream", get(h_lidar_stream))
        .route("/v1/x2/media/stream", get(h_media_stream))
        .route("/v1/x2/vision/rgbd_depth/raw", get(h_depth_raw))
        .route("/v1/x2/vision/rgbd_depth/info", get(h_depth_info))
        .route("/v1/x2/vision/head_cameras/info", get(h_head_cams_info))
        .route("/v1/x2/vision/llm_snapshot", get(h_llm_snapshot))
        .route("/v1/x2/vision/{stream}/frame.jpg", get(h_vision_frame))
        .route("/v1/x2/vision/{stream}/stream.mjpeg", get(h_vision_mjpeg))
        .route("/v1/x2/maps/{map_id}/image.png", get(h_map_image_png))
        .route("/v1/x2/perception/obstacles", get(h_perception_obstacles))
        .with_state(state)
}

async fn h_health(State(st): State<Arc<MediaState>>) -> Json<Value> {
    Json(st.health_payload())
}

async fn h_lidar_bev(State(st): State<Arc<MediaState>>) -> Json<Value> {
    Json(st.bev_payload())
}

async fn h_lidar_obs3d(State(st): State<Arc<MediaState>>) -> Json<Value> {
    Json(st.obstacles_3d_payload())
}

#[derive(Deserialize)]
struct Dense3dQuery {
    frames: Option<usize>,
    voxel_mm: Option<f64>,
    max_points: Option<usize>,
}

async fn h_lidar_dense3d(
    State(st): State<Arc<MediaState>>,
    Query(q): Query<Dense3dQuery>,
) -> Json<Value> {
    let frames = q.frames.unwrap_or(8);
    let voxel_m = q.voxel_mm.map(|v| v / 1000.0).unwrap_or(0.012);
    let max_points = q.max_points.unwrap_or(6000);
    Json(st.dense_3d_payload(frames, voxel_m, max_points))
}

#[derive(Deserialize)]
struct StreamQuery {
    fps: Option<f64>,
    width: Option<usize>,
}

async fn h_lidar_stream(
    State(st): State<Arc<MediaState>>,
    Query(q): Query<StreamQuery>,
) -> Response {
    let fps = q.fps.unwrap_or(8.0).clamp(1.0, 15.0);
    let interval = Duration::from_secs_f64(1.0 / fps);
    let s = stream::unfold(st, move |st| async move {
        if st.stop.load(Ordering::Acquire) {
            return None;
        }
        let payload = st.bev_payload();
        let chunk = format!("data: {}\n\n", payload);
        tokio::time::sleep(interval).await;
        Some((Ok::<Vec<u8>, std::io::Error>(chunk.into_bytes()), st))
    });
    Response::builder()
        .status(StatusCode::OK)
        .header(header::CONTENT_TYPE, "text/event-stream")
        .header(header::CACHE_CONTROL, "no-store")
        .header("X-Content-Type-Options", "nosniff")
        .body(Body::from_stream(s))
        .unwrap()
}

struct SseClientGuard {
    counter: Arc<AtomicUsize>,
}

impl SseClientGuard {
    fn new(counter: Arc<AtomicUsize>) -> Self {
        counter.fetch_add(1, Ordering::AcqRel);
        Self { counter }
    }
}

impl Drop for SseClientGuard {
    fn drop(&mut self) {
        self.counter.fetch_sub(1, Ordering::AcqRel);
    }
}

async fn h_media_stream(
    State(st): State<Arc<MediaState>>,
    Query(q): Query<StreamQuery>,
) -> Response {
    let fps = q.fps.unwrap_or(6.0).clamp(1.0, 12.0);
    let width = q.width.unwrap_or(384).clamp(160, 960);
    let period = Duration::from_secs_f64(1.0 / fps);

    struct SseState {
        st: Arc<MediaState>,
        _guard: SseClientGuard,
        last_seqs: HashMap<&'static str, u64>,
        last_bev_seq: u64,
        last_tick: Option<Instant>,
    }
    let guard = SseClientGuard::new(Arc::clone(&st.sse_clients));
    let init = SseState {
        st,
        _guard: guard,
        last_seqs: ALL_VISION_ORDER.iter().map(|&k| (k, 0u64)).collect(),
        last_bev_seq: 0,
        last_tick: None,
    };
    let s = stream::unfold(init, move |mut ctx| async move {
        if ctx.st.stop.load(Ordering::Acquire) {
            return None;
        }
        // Sleep before subsequent ticks only so the initial SSE frame flushes in <2 ms.
        if let Some(prev_tick) = ctx.last_tick {
            let elapsed = prev_tick.elapsed();
            if elapsed < period {
                tokio::time::sleep(period - elapsed).await;
            }
        }
        ctx.last_tick = Some(Instant::now());

        let now_ms = ctx.st.mono_ms();
        let mut frames_out = serde_json::Map::new();
        for &sid in ALL_VISION_ORDER {
            if let Some(slot) = ctx.st.slots.get(sid) {
                let prev = *ctx.last_seqs.get(sid).unwrap_or(&0);
                let is_small_native =
                    sid == "rgbd_depth_color" || sid == "wrist_left_rgb" || sid == "wrist_right_rgb";
                if is_small_native || width == 384 {
                    let want_w = if is_small_native { 0 } else { 384 };
                    let (b64_opt, seq, stamp_ms, slot_fps) = slot.preview_snapshot(want_w, now_ms);
                    if let Some(b64) = b64_opt {
                        if seq != prev {
                            ctx.last_seqs.insert(sid, seq);
                            frames_out.insert(
                                sid.to_string(),
                                json!({
                                    "seq": seq,
                                    "age_ms": now_ms.saturating_sub(stamp_ms),
                                    "fps": slot_fps,
                                    "b64": b64.as_str(),
                                }),
                            );
                        }
                    }
                } else {
                    let (jpeg_opt, seq, stamp_ms) = slot.snapshot();
                    if let Some(jpeg) = jpeg_opt {
                        if seq != prev {
                            ctx.last_seqs.insert(sid, seq);
                            let target_w = width;
                            let b64 = tokio::task::spawn_blocking(move || {
                                let data = maybe_resize_jpeg(&jpeg, target_w, 70);
                                B64.encode(&data)
                            })
                            .await
                            .unwrap_or_default();
                            if !b64.is_empty() {
                                frames_out.insert(
                                    sid.to_string(),
                                    json!({
                                        "seq": seq,
                                        "age_ms": now_ms.saturating_sub(stamp_ms),
                                        "fps": slot.fps(now_ms),
                                        "b64": b64,
                                    }),
                                );
                            }
                        }
                    }
                }
            }
        }
        let bev = ctx.st.bev_payload();
        let bev_seq = bev["seq"].as_u64().unwrap_or(0);
        let bev_out = if bev_seq != ctx.last_bev_seq {
            ctx.last_bev_seq = bev_seq;
            Some(bev)
        } else {
            None
        };
        let chunk = if !frames_out.is_empty() || bev_out.is_some() {
            let packet = json!({
                "frames": Value::Object(frames_out),
                "lidar": bev_out,
            });
            format!("data: {}\n\n", packet).into_bytes()
        } else {
            b": keepalive\n\n".to_vec()
        };
        Some((Ok::<Vec<u8>, std::io::Error>(chunk), ctx))
    });
    Response::builder()
        .status(StatusCode::OK)
        .header(header::CONTENT_TYPE, "text/event-stream")
        .header(header::CACHE_CONTROL, "no-store")
        .header("X-Content-Type-Options", "nosniff")
        .body(Body::from_stream(s))
        .unwrap()
}

async fn h_depth_raw(State(st): State<Arc<MediaState>>) -> Response {
    match st.raw_depth_png() {
        Some((png, seq, age_ms)) => {
            let mut headers = HeaderMap::new();
            headers.insert(header::CONTENT_TYPE, HeaderValue::from_static("image/png"));
            headers.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            headers.insert(
                "X-Content-Type-Options",
                HeaderValue::from_static("nosniff"),
            );
            if let Ok(v) = HeaderValue::from_str(&seq.to_string()) {
                headers.insert("X-Frame-Seq", v);
            }
            if let Some(age) = age_ms {
                if let Ok(v) = HeaderValue::from_str(&age.to_string()) {
                    headers.insert("X-Frame-Age-Ms", v);
                }
            }
            (StatusCode::OK, headers, png).into_response()
        }
        None => (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"error": "depth_raw_unavailable"})),
        )
            .into_response(),
    }
}

async fn h_depth_info(State(st): State<Arc<MediaState>>) -> Response {
    match st.depth_camera_info_payload() {
        Some(v) => (StatusCode::OK, Json(v)).into_response(),
        None => (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"error": "depth_camera_info_unavailable"})),
        )
            .into_response(),
    }
}

async fn h_head_cams_info(State(st): State<Arc<MediaState>>) -> Json<Value> {
    Json(st.head_cameras_info_payload())
}

#[derive(Deserialize)]
struct LlmSnapshotQuery {
    cameras: Option<String>,
    max_w: Option<usize>,
    quality: Option<u8>,
    grid: Option<String>,
}

async fn h_llm_snapshot(
    State(st): State<Arc<MediaState>>,
    Query(q): Query<LlmSnapshotQuery>,
) -> Json<Value> {
    let cams_raw = q
        .cameras
        .unwrap_or_else(|| "front_center,stereo_left,stereo_right".into());
    let mut requested: Vec<String> = cams_raw
        .split(',')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    if requested.is_empty() {
        requested = vec![
            "front_center".into(),
            "stereo_left".into(),
            "stereo_right".into(),
        ];
    }
    let max_w = q.max_w.unwrap_or(640).clamp(240, 1280);
    let quality = q.quality.unwrap_or(82).clamp(55, 95);
    let grid_on = !matches!(
        q.grid.as_deref(),
        Some("0") | Some("false") | Some("False")
    );
    let now_ms = st.mono_ms();
    let mut frames_out = Vec::new();
    for sid in requested.into_iter().take(6) {
        let Some(slot) = st.slots.get(&sid) else {
            continue;
        };
        let (Some(jpeg), seq, stamp_ms) = slot.snapshot() else {
            continue;
        };
        let age_ms = now_ms.saturating_sub(stamp_ms);
        let is_rgbd = sid == "rgbd_rgb";
        let is_wrist = sid == "wrist_left_rgb" || sid == "wrist_right_rgb";
        let cam_max_w = if is_wrist { max_w.min(480) } else { max_w };
        let do_grid = grid_on
            && matches!(
                sid.as_str(),
                "front_center"
                    | "stereo_left"
                    | "stereo_right"
                    | "rgbd_rgb"
                    | "wrist_left_rgb"
                    | "wrist_right_rgb"
            );
        let (data, fw, fh) = tokio::task::spawn_blocking(move || {
            prepare_llm_frame(&jpeg, cam_max_w, false, do_grid, is_wrist, quality)
        })
        .await
        .unwrap_or_else(|_| (Vec::new(), 0, 0));
        frames_out.push(json!({
            "camera": sid,
            "label": slot.label,
            "seq": seq,
            "age_ms": age_ms,
            "width": fw,
            "height": fh,
            "rectified_180": is_rgbd,
            "coord_grid": do_grid,
            "mime_type": "image/jpeg",
            "b64": B64.encode(&data),
        }));
    }
    Json(json!({
        "ok": true,
        "ts_ms": now_ms,
        "frames": frames_out,
    }))
}

#[derive(Deserialize)]
struct FrameQuery {
    width: Option<usize>,
}

async fn h_vision_frame(
    State(st): State<Arc<MediaState>>,
    AxumPath(stream_id): AxumPath<String>,
    Query(q): Query<FrameQuery>,
) -> Response {
    let Some(slot) = st.slots.get(&stream_id) else {
        return (
            StatusCode::NOT_FOUND,
            Json(json!({"error": "unknown_vision_stream"})),
        )
            .into_response();
    };
    let (Some(jpeg), seq, stamp_ms) = slot.snapshot() else {
        return (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"error": "vision_frame_unavailable", "stream": stream_id})),
        )
            .into_response();
    };
    let width = q.width.unwrap_or(0).min(1920);
    let data = if width > 0 {
        tokio::task::spawn_blocking(move || maybe_resize_jpeg(&jpeg, width, 74))
            .await
            .unwrap_or_default()
    } else {
        (*jpeg).clone()
    };
    let age_ms = st.mono_ms().saturating_sub(stamp_ms);
    let mut headers = HeaderMap::new();
    headers.insert(header::CONTENT_TYPE, HeaderValue::from_static("image/jpeg"));
    headers.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    headers.insert(
        "X-Content-Type-Options",
        HeaderValue::from_static("nosniff"),
    );
    if let Ok(v) = HeaderValue::from_str(&seq.to_string()) {
        headers.insert("X-Frame-Seq", v);
    }
    if let Ok(v) = HeaderValue::from_str(&age_ms.to_string()) {
        headers.insert("X-Frame-Age-Ms", v);
    }
    (StatusCode::OK, headers, data).into_response()
}

async fn h_vision_mjpeg(
    State(st): State<Arc<MediaState>>,
    AxumPath(stream_id): AxumPath<String>,
    Query(q): Query<StreamQuery>,
) -> Response {
    let Some(slot) = st.slots.get(&stream_id).cloned() else {
        return (
            StatusCode::NOT_FOUND,
            Json(json!({"error": "unknown_vision_stream"})),
        )
            .into_response();
    };
    let fps = q.fps.unwrap_or(8.0).clamp(1.0, 15.0);
    let width = q.width.unwrap_or(0).min(1920);
    let min_period = Duration::from_secs_f64(1.0 / fps);

    struct MjpegState {
        st: Arc<MediaState>,
        slot: Arc<FrameSlot>,
        last_seq: u64,
        last_sent: Instant,
    }
    let init = MjpegState {
        st,
        slot,
        last_seq: 0,
        last_sent: Instant::now() - min_period,
    };
    let s = stream::unfold(init, move |mut ctx| async move {
        loop {
            if ctx.st.stop.load(Ordering::Acquire) {
                return None;
            }
            let (jpeg_opt, seq, _) = ctx.slot.snapshot();
            if jpeg_opt.is_some() {
                if seq != ctx.last_seq {
                    let elapsed = ctx.last_sent.elapsed();
                    if elapsed < min_period {
                        tokio::time::sleep(min_period - elapsed).await;
                    }
                    let (jpeg_now, seq_now, _) = ctx.slot.snapshot();
                    let Some(jpeg_final) = jpeg_now else {
                        continue;
                    };
                    ctx.last_seq = seq_now;
                    ctx.last_sent = Instant::now();
                    let data = if width > 0 {
                        tokio::task::spawn_blocking(move || maybe_resize_jpeg(&jpeg_final, width, 74))
                            .await
                            .unwrap_or_default()
                    } else {
                        (*jpeg_final).clone()
                    };
                    let mut out = Vec::with_capacity(data.len() + 96);
                    out.extend_from_slice(
                        format!(
                            "--x2mjpegframe\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\n\r\n",
                            data.len()
                        )
                        .as_bytes(),
                    );
                    out.extend_from_slice(&data);
                    out.extend_from_slice(b"\r\n");
                    return Some((Ok::<Vec<u8>, std::io::Error>(out), ctx));
                }
            }
            let _ = tokio::time::timeout(Duration::from_millis(500), ctx.slot.notify.notified())
                .await;
        }
    });
    Response::builder()
        .status(StatusCode::OK)
        .header(
            header::CONTENT_TYPE,
            "multipart/x-mixed-replace; boundary=x2mjpegframe",
        )
        .header(header::CACHE_CONTROL, "no-store")
        .header("X-Content-Type-Options", "nosniff")
        .body(Body::from_stream(s))
        .unwrap()
}

fn is_safe_map_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 64
        && id
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
}

async fn h_map_image_png(
    State(st): State<Arc<MediaState>>,
    AxumPath(map_id): AxumPath<String>,
) -> Response {
    if !is_safe_map_id(&map_id) {
        return (
            StatusCode::BAD_REQUEST,
            Json(json!({"error": "invalid_map_id"})),
        )
            .into_response();
    }
    let path = Path::new(&st.cfg.maps_dir)
        .join(&map_id)
        .join("occupancy_map.png");
    match tokio::fs::read(&path).await {
        Ok(bytes) => {
            let mut headers = HeaderMap::new();
            headers.insert(header::CONTENT_TYPE, HeaderValue::from_static("image/png"));
            headers.insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
            headers.insert(
                "X-Content-Type-Options",
                HeaderValue::from_static("nosniff"),
            );
            (StatusCode::OK, headers, bytes).into_response()
        }
        Err(_) => (
            StatusCode::NOT_FOUND,
            Json(json!({"error": "map_image_not_found", "map_id": map_id})),
        )
            .into_response(),
    }
}

async fn h_perception_obstacles(State(st): State<Arc<MediaState>>) -> Json<Value> {
    Json(st.obstacle_polygons_payload())
}

#[cfg(feature = "x2-ros2")]
pub fn spawn_ros2_subscribers(state: Arc<MediaState>) -> Result<(), String> {
    use futures::StreamExt;
    use r2r::{sensor_msgs, QosProfile};

    let ctx = r2r::Context::create().map_err(|e| format!("r2r context: {e}"))?;
    let mut node = r2r::Node::create(ctx, "embodied_x2_media_server", "")
        .map_err(|e| format!("r2r node: {e}"))?;
    let qos_sensor = QosProfile::sensor_data().keep_last(1);

    for &(sid, _, topic) in ROS_RGB_STREAMS {
        let mut sub = node
            .subscribe::<sensor_msgs::msg::CompressedImage>(topic, qos_sensor.clone())
            .map_err(|e| format!("sub {topic}: {e}"))?;
        let st = Arc::clone(&state);
        tokio::spawn(async move {
            while let Some(msg) = sub.next().await {
                if st.stop.load(Ordering::Relaxed) {
                    break;
                }
                st.ingest_rgb(sid, false, msg.data);
            }
        });
    }
    for &(sid, _, topic) in WRIST_STREAMS {
        let mut sub = node
            .subscribe::<sensor_msgs::msg::CompressedImage>(topic, qos_sensor.clone())
            .map_err(|e| format!("sub {topic}: {e}"))?;
        let st = Arc::clone(&state);
        tokio::spawn(async move {
            while let Some(msg) = sub.next().await {
                if st.stop.load(Ordering::Relaxed) {
                    break;
                }
                st.ingest_rgb(sid, true, msg.data);
            }
        });
    }
    {
        let mut sub = node
            .subscribe::<sensor_msgs::msg::Image>(DEPTH_TOPIC, qos_sensor.clone())
            .map_err(|e| format!("sub {DEPTH_TOPIC}: {e}"))?;
        let st = Arc::clone(&state);
        tokio::spawn(async move {
            while let Some(msg) = sub.next().await {
                if st.stop.load(Ordering::Relaxed) {
                    break;
                }
                st.ingest_depth_raw(msg.width, msg.height, &msg.data);
            }
        });
    }
    {
        let mut sub = node
            .subscribe::<sensor_msgs::msg::CameraInfo>(DEPTH_INFO_TOPIC, qos_sensor.clone())
            .map_err(|e| format!("sub {DEPTH_INFO_TOPIC}: {e}"))?;
        let st = Arc::clone(&state);
        tokio::spawn(async move {
            while let Some(msg) = sub.next().await {
                if st.stop.load(Ordering::Relaxed) {
                    break;
                }
                st.ingest_depth_info(
                    msg.width,
                    msg.height,
                    msg.distortion_model,
                    msg.k,
                    msg.d,
                    msg.r,
                    msg.p,
                );
            }
        });
    }
    for &(cam_id, topic) in &[
        (
            "front_center",
            "/aima/hal/sensor/rgb_head_front_center/camera_info",
        ),
        (
            "stereo_left",
            "/aima/hal/sensor/stereo_head_front_left/camera_info",
        ),
        (
            "stereo_right",
            "/aima/hal/sensor/stereo_head_front_right/camera_info",
        ),
    ] {
        let mut sub = node
            .subscribe::<sensor_msgs::msg::CameraInfo>(topic, qos_sensor.clone())
            .map_err(|e| format!("sub {topic}: {e}"))?;
        let st = Arc::clone(&state);
        tokio::spawn(async move {
            while let Some(msg) = sub.next().await {
                if st.stop.load(Ordering::Relaxed) {
                    break;
                }
                st.ingest_head_cam_info(
                    cam_id,
                    msg.width,
                    msg.height,
                    msg.distortion_model,
                    msg.k,
                    msg.d,
                    msg.r,
                    msg.p,
                );
            }
        });
    }
    {
        let mut sub = node
            .subscribe::<sensor_msgs::msg::PointCloud2>(&state.cfg.lidar_topic, qos_sensor.clone())
            .map_err(|e| format!("sub lidar: {e}"))?;
        let st = Arc::clone(&state);
        tokio::spawn(async move {
            while let Some(msg) = sub.next().await {
                if st.stop.load(Ordering::Relaxed) {
                    break;
                }
                let mut x_off = None;
                let mut y_off = None;
                let mut z_off = None;
                for f in &msg.fields {
                    match f.name.as_str() {
                        "x" => x_off = Some(f.offset as usize),
                        "y" => y_off = Some(f.offset as usize),
                        "z" => z_off = Some(f.offset as usize),
                        _ => {}
                    }
                }
                if let (Some(xo), Some(yo), Some(zo)) = (x_off, y_off, z_off) {
                    st.ingest_lidar(
                        msg.point_step as usize,
                        xo,
                        yo,
                        zo,
                        msg.header.frame_id,
                        msg.data,
                    );
                }
            }
        });
    }
    {
        let qos_obs = QosProfile::default().reliable().volatile().keep_last(1);
        if let Ok(mut sub) = node
            .subscribe::<r2r::visualization_msgs::msg::MarkerArray>(OBSTACLE_POLYGON_TOPIC, qos_obs)
        {
            let st = Arc::clone(&state);
            tokio::spawn(async move {
                while let Some(msg) = sub.next().await {
                    if st.stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let polys: Vec<ObstaclePolygon> = msg
                        .markers
                        .into_iter()
                        .filter(|m| !m.points.is_empty())
                        .map(|m| ObstaclePolygon {
                            id: m.id,
                            frame_id: m.header.frame_id,
                            points: m
                                .points
                                .into_iter()
                                .map(|p| [p.x as f32, p.y as f32, p.z as f32])
                                .collect(),
                        })
                        .collect();
                    st.ingest_obstacle_polygons(polys);
                }
            });
        }
    }

    let stop = Arc::clone(&state.stop);
    let _ = thread::Builder::new()
        .name("x2-media-r2r-spin".into())
        .spawn(move || {
            while !stop.load(Ordering::Acquire) {
                node.spin_once(Duration::from_millis(15));
            }
        });
    Ok(())
}

pub async fn serve(cfg: MediaServerConfig) -> Result<(), String> {
    let addr: SocketAddr = format!("{}:{}", cfg.host, cfg.port)
        .parse()
        .map_err(|e| format!("invalid bind addr: {e}"))?;
    let state = MediaState::new(cfg);
    state.spawn_workers();

    #[cfg(feature = "x2-ros2")]
    {
        spawn_ros2_subscribers(Arc::clone(&state))?;
    }

    let router = build_router(Arc::clone(&state));
    let listener = tokio::net::TcpListener::bind(addr)
        .await
        .map_err(|e| format!("bind {addr}: {e}"))?;
    eprintln!("x2-media-server listening on http://{addr}");

    let stop_sig = Arc::clone(&state.stop);
    axum::serve(listener, router)
        .with_graceful_shutdown(async move {
            let _ = tokio::signal::ctrl_c().await;
            stop_sig.store(true, Ordering::Release);
        })
        .await
        .map_err(|e| format!("serve error: {e}"))?;
    state.stop.store(true, Ordering::Release);
    Ok(())
}

/// Project raw `rgbd_head_front/depth_image` (`16UC1`, millimeters) into ground-aligned robot frame
/// using factory `new_factory_calibration_params.yml` `head_rgbd_depth` extrinsics + verified live
/// standing floor-plane basis (`H_cam = 1.1136 m`), filtering out flat floor (`|z| < 0.06 m`),
/// extracting low obstacles (`z ∈ [0.06, 0.65] m`, `x ∈ [0.25, 2.20] m`, `|y| <= 0.75 m`) with
/// 5 cm voxel speckle rejection, and flagging front drop-offs (`z < -0.09 m`).
fn extract_rgbd_floor_obstacles(
    raw_u16: &[u16],
    width: usize,
    height: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
) -> FloorObstacleState {
    if width == 0 || height == 0 || raw_u16.len() < width * height || fx <= 1.0 || fy <= 1.0 {
        return FloorObstacleState::default();
    }
    // Factory R_baselink_sensor & t_baselink_sensor (head_rgbd_depth)
    const R: [[f64; 3]; 3] = [
        [0.004238619805121191, 0.6812458783618948, 0.7320424081411392],
        [0.999540012651965, -0.024869849387505694, 0.017356661520942576],
        [0.0300299385590017, 0.7316321096058956, -0.6810379277131118],
    ];
    const T_X: f64 = 0.0636069;
    const T_Y: f64 = -0.00919066;
    const H_CAM_M: f64 = 1.1136;

    // Ground-aligned orthonormal basis verified against live X2 standing carpet (median residual 1.2 cm)
    const EZ: [f64; 3] = [-0.278114, -0.044702, 0.959506];
    const EY: [f64; 3] = [0.0, 0.998916, 0.046542];
    const EX: [f64; 3] = [0.960548, -0.012944, 0.277812];

    let project = |u: usize, v: usize, d_mm: u16| -> (f64, f64, f64) {
        let d = d_mm as f64 * 0.001;
        let ox = (u as f64 - cx) / fx * d;
        let oy = (v as f64 - cy) / fy * d;
        let oz = d;
        let bx = R[0][0] * ox + R[0][1] * oy + R[0][2] * oz;
        let by = R[1][0] * ox + R[1][1] * oy + R[1][2] * oz;
        let bz = R[2][0] * ox + R[2][1] * oy + R[2][2] * oz;
        let xg = T_X + bx * EX[0] + by * EX[1] + bz * EX[2];
        let yg = T_Y + bx * EY[0] + by * EY[1] + bz * EY[2];
        let zg = bx * EZ[0] + by * EZ[1] + bz * EZ[2] + H_CAM_M;
        (xg, yg, zg)
    };

    // Pass 1: estimate tiny gait-bounce floor offset trim (clamped to ±3 cm) from flat carpet band
    let mut floor_zs: Vec<f64> = Vec::with_capacity(512);
    for v in (0..height).step_by(8) {
        let row = v * width;
        for u in (0..width).step_by(8) {
            let d_mm = raw_u16[row + u];
            if !(250..=3200).contains(&d_mm) {
                continue;
            }
            let (xg, yg, zg) = project(u, v, d_mm);
            if (0.55..=2.10).contains(&xg) && yg.abs() <= 0.75 && (-0.045..=0.045).contains(&zg) {
                floor_zs.push(zg);
            }
        }
    }
    let floor_inliers = floor_zs.len();
    let dz_trim = if floor_inliers >= 30 {
        floor_zs.sort_by(|a, b| a.total_cmp(b));
        floor_zs[floor_inliers / 2].clamp(-0.03, 0.03)
    } else {
        0.0
    };

    // Pass 2: collect low obstacles (5 cm voxel speckle rejection) and drop-offs
    let mut cells: HashMap<(i32, i32), (f64, f64, u32)> = HashMap::with_capacity(512);
    let mut dropoff_pixels = 0usize;
    for v in (0..height).step_by(4) {
        let row = v * width;
        for u in (0..width).step_by(4) {
            let d_mm = raw_u16[row + u];
            if !(250..=3200).contains(&d_mm) {
                continue;
            }
            let (xg, yg, zg_raw) = project(u, v, d_mm);
            let zg = zg_raw - dz_trim;
            if (0.45..=1.45).contains(&xg) && yg.abs() <= 0.42 && zg < -0.09 {
                dropoff_pixels += 1;
            }
            if (0.25..=2.20).contains(&xg) && yg.abs() <= 0.75 && (0.06..=0.65).contains(&zg) {
                let gx = (xg * 20.0).floor() as i32;
                let gy = (yg * 20.0).floor() as i32;
                let entry = cells.entry((gx, gy)).or_insert((0.0, 0.0, 0));
                entry.0 += xg;
                entry.1 += yg;
                entry.2 += 1;
            }
        }
    }

    let mut r_front: Vec<f64> = Vec::new();
    let mut r_left: Vec<f64> = Vec::new();
    let mut r_right: Vec<f64> = Vec::new();
    let mut r_corridor: Vec<f64> = Vec::new();
    let mut kept: Vec<(f64, f64)> = Vec::with_capacity(cells.len());

    for (sx, sy, cnt) in cells.into_values() {
        // Require >= 2 depth hits per 5 cm cell to suppress single-pixel depth noise
        if cnt < 2 {
            continue;
        }
        let x = sx / cnt as f64;
        let y = sy / cnt as f64;
        let r = (x * x + y * y).sqrt();
        kept.push((x, y));
        if y.abs() <= 0.36 {
            r_corridor.push(x);
        }
        if y.abs() <= x {
            r_front.push(r);
        }
        if y > 0.15 && x <= 1.6 {
            r_left.push(r);
        } else if y < -0.15 && x <= 1.6 {
            r_right.push(r);
        }
    }

    let pct_near = |mut v: Vec<f64>| -> Option<f64> {
        if v.is_empty() {
            return None;
        }
        v.sort_by(|a, b| a.total_cmp(b));
        let idx = (v.len() / 20).min(v.len() - 1);
        Some((v[idx] * 100.0).round() / 100.0)
    };

    let stride = (kept.len() / 500).max(1);
    let mut low_points_mm = Vec::with_capacity(kept.len().min(500) * 2);
    for (x, y) in kept.into_iter().step_by(stride).take(500) {
        low_points_mm.push((x * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
        low_points_mm.push((y * 1000.0).round().clamp(-32000.0, 32000.0) as i16);
    }

    FloorObstacleState {
        stamp_ms: 0,
        low_points_mm,
        front: pct_near(r_front),
        left: pct_near(r_left),
        right: pct_near(r_right),
        corridor_front: pct_near(r_corridor),
        dropoff: dropoff_pixels >= 20,
        floor_inliers,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn health_and_bev_schema_parity() {
        let st = MediaState::new(MediaServerConfig {
            enable_v4l2: false,
            ..Default::default()
        });
        let h = st.health_payload();
        assert_eq!(h["ok"], true);
        assert_eq!(h["vision"].as_array().unwrap().len(), 8);
        assert!(h["lidar"]["nearest_m"].is_object());
        assert!(h["lidar"]["floor_nearest_m"].is_object());
        assert!(is_safe_map_id("1797853597084"));
        assert!(!is_safe_map_id("../etc/passwd"));
    }

    #[test]
    fn rgbd_floor_extractor_ignores_flat_carpet_and_flags_low_box() {
        let (w, h) = (320usize, 180usize);
        let (fx, fy, cx, cy) = (619.0 * 0.25, 619.0 * 0.25, 635.5 * 0.25, 367.5 * 0.25);
        // Synthesize a flat floor depth image at z_gnd = 0.0 (using exact inverse of projector)
        const R: [[f64; 3]; 3] = [
            [0.004238619805121191, 0.6812458783618948, 0.7320424081411392],
            [0.999540012651965, -0.024869849387505694, 0.017356661520942576],
            [0.0300299385590017, 0.7316321096058956, -0.6810379277131118],
        ];
        const EZ: [f64; 3] = [-0.278114, -0.044702, 0.959506];
        let mut raw = vec![0u16; w * h];
        for v in 90..h {
            for u in 40..(w - 40) {
                let ux = (u as f64 - cx) / fx;
                let uy = (v as f64 - cy) / fy;
                let bx = R[0][0] * ux + R[0][1] * uy + R[0][2];
                let by = R[1][0] * ux + R[1][1] * uy + R[1][2];
                let bz = R[2][0] * ux + R[2][1] * uy + R[2][2];
                let denom = bx * EZ[0] + by * EZ[1] + bz * EZ[2];
                if denom < -0.15 {
                    let d_m = -1.1136 / denom;
                    if (0.35..=2.8).contains(&d_m) {
                        raw[v * w + u] = (d_m * 1000.0).round() as u16;
                    }
                }
            }
        }
        let clean = extract_rgbd_floor_obstacles(&raw, w, h, fx, fy, cx, cy);
        assert!(clean.floor_inliers >= 30, "expected floor plane inliers");
        assert!(clean.low_points_mm.is_empty(), "flat carpet must not trigger low obstacles");
        assert!(!clean.dropoff);

        // Place a low 20cm box in the center patch by pulling depth closer by 0.28m
        for v in 125..155 {
            for u in 135..185 {
                if raw[v * w + u] > 500 {
                    raw[v * w + u] -= 280;
                }
            }
        }
        let with_box = extract_rgbd_floor_obstacles(&raw, w, h, fx, fy, cx, cy);
        assert!(!with_box.low_points_mm.is_empty(), "low box must be detected");
        assert!(with_box.corridor_front.is_some(), "center low box must report corridor_front");
        assert!(!with_box.dropoff);
    }
}

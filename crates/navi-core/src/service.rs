//! `navi-core` service runtime: Unix socket IPC server (`x2-navi.sock`), non-blocking 5 Hz
//! telemetry & autonomous exploration state machine, persistent resumable task checklist,
//! decoupled asynchronous semantic-scan worker (`yolo-runner` + `visual-runner`),
//! live perception overlay cache, and `<1ms` hot-cached snapshot reads.
use crate::{
    explorer::{turn_then_walk_command, ExploreGrid, ObstacleShield},
    map_store::{load_occupancy_png, load_tum_frame_poses, parse_grid_map_transform, MapStore},
    semantic::SemanticMapper,
    NaviCoreConfig,
};
use base64::{engine::general_purpose::STANDARD as B64, Engine as _};
use edge_core::{
    policy_rpc::{clock_ns, read_frame, write_frame},
    x2::{X2Command, X2FaultEntry, X2LocomotionRequest, X2RuntimeSnapshot},
    x2_nav::*,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    collections::HashSet,
    fs::{self, File, OpenOptions},
    io::{Read, Write},
    net::TcpStream,
    os::unix::{
        fs::OpenOptionsExt,
        net::{UnixListener, UnixStream},
    },
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex, RwLock,
    },
    thread,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

fn ipc_call(socket: &Path, req: &Value, timeout_ms: u64) -> Result<Value, String> {
    let mut s = UnixStream::connect(socket)
        .map_err(|e| format!("ipc_connect({}): {e}", socket.display()))?;
    s.set_read_timeout(Some(Duration::from_millis(timeout_ms)))
        .map_err(|e| e.to_string())?;
    s.set_write_timeout(Some(Duration::from_millis(timeout_ms.min(2000))))
        .map_err(|e| e.to_string())?;
    write_frame(&mut s, req)?;
    read_frame(&mut s)
}

fn runtime_snapshot(socket: &Path) -> Result<X2RuntimeSnapshot, String> {
    let v = ipc_call(socket, &json!({"kind": "snapshot"}), 300)?;
    serde_json::from_value(v).map_err(|e| format!("runtime_snapshot_decode:{e}"))
}

fn runtime_command(socket: &Path, cmd: &X2Command) -> Result<X2RuntimeSnapshot, String> {
    let reply = ipc_call(
        socket,
        &json!({"kind": "command", "caller": "navi_core", "command": cmd}),
        500,
    )?;
    if reply["ok"] != true {
        return Err(reply["error"]
            .as_str()
            .unwrap_or("x2_runtime_command_failed")
            .into());
    }
    serde_json::from_value(reply["snapshot"].clone())
        .map_err(|e| format!("runtime_snapshot_decode:{e}"))
}

fn http_get_bytes(base_url: &str, path: &str, timeout_ms: u64) -> Result<Vec<u8>, String> {
    let stripped = base_url
        .trim_start_matches("http://")
        .trim_end_matches('/');
    let mut stream = TcpStream::connect(stripped).map_err(|e| format!("media_connect:{e}"))?;
    let _ = stream.set_read_timeout(Some(Duration::from_millis(timeout_ms)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(500)));
    let req = format!("GET {path} HTTP/1.1\r\nHost: {stripped}\r\nConnection: close\r\n\r\n");
    stream.write_all(req.as_bytes()).map_err(|e| e.to_string())?;
    let mut buf = Vec::with_capacity(65536);
    stream.read_to_end(&mut buf).map_err(|e| e.to_string())?;
    let Some(split) = buf.windows(4).position(|w| w == b"\r\n\r\n") else {
        return Err("media_http_malformed".into());
    };
    let head = String::from_utf8_lossy(&buf[..split]);
    if !head.starts_with("HTTP/1.1 200") && !head.starts_with("HTTP/1.0 200") {
        return Err(format!(
            "media_http_status:{}",
            head.lines().next().unwrap_or("")
        ));
    }
    Ok(buf[split + 4..].to_vec())
}

fn http_post_json(
    base_url: &str,
    path: &str,
    body: &Value,
    timeout_ms: u64,
) -> Result<Value, String> {
    let stripped = base_url
        .trim_start_matches("http://")
        .trim_end_matches('/');
    let mut stream = TcpStream::connect(stripped).map_err(|e| format!("http_connect({stripped}):{e}"))?;
    let _ = stream.set_read_timeout(Some(Duration::from_millis(timeout_ms)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(timeout_ms.min(2000))));
    let payload = serde_json::to_vec(body).map_err(|e| format!("json_encode:{e}"))?;
    let req = format!(
        "POST {path} HTTP/1.1\r\nHost: {stripped}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        payload.len()
    );
    stream.write_all(req.as_bytes()).map_err(|e| e.to_string())?;
    stream.write_all(&payload).map_err(|e| e.to_string())?;
    let mut buf = Vec::with_capacity(4096);
    stream.read_to_end(&mut buf).map_err(|e| e.to_string())?;
    let Some(split) = buf.windows(4).position(|w| w == b"\r\n\r\n") else {
        return Err("http_post_malformed".into());
    };
    let head = String::from_utf8_lossy(&buf[..split]);
    let status_line = head.lines().next().unwrap_or("");
    if !status_line.contains(" 200") {
        let body_txt = String::from_utf8_lossy(&buf[split + 4..]);
        return Err(format!("http_post_status:{status_line}:{}", body_txt.trim()));
    }
    serde_json::from_slice(&buf[split + 4..]).map_err(|e| format!("http_post_json_decode:{e}"))
}

fn jpeg_dimensions(data: &[u8]) -> Option<(u32, u32)> {
    if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
        return None;
    }
    let mut i = 2usize;
    while i + 9 < data.len() {
        if data[i] != 0xFF {
            i += 1;
            continue;
        }
        while i < data.len() && data[i] == 0xFF {
            i += 1;
        }
        if i >= data.len() {
            break;
        }
        let marker = data[i];
        i += 1;
        if marker == 0xD9 || marker == 0xDA {
            break;
        }
        if i + 2 > data.len() {
            break;
        }
        let seg_len = u16::from_be_bytes([data[i], data[i + 1]]) as usize;
        if seg_len < 2 || i + seg_len > data.len() {
            break;
        }
        if matches!(
            marker,
            0xC0 | 0xC1 | 0xC2 | 0xC3 | 0xC5 | 0xC6 | 0xC7 | 0xC9 | 0xCA | 0xCB | 0xCD | 0xCE | 0xCF
        ) && seg_len >= 7
        {
            let h = u16::from_be_bytes([data[i + 3], data[i + 4]]) as u32;
            let w = u16::from_be_bytes([data[i + 5], data[i + 6]]) as u32;
            if w > 0 && h > 0 {
                return Some((w, h));
            }
        }
        i += seg_len;
    }
    None
}

fn normalize_angle_diff(delta: f64) -> f64 {
    let mut d = delta;
    while d > std::f64::consts::PI {
        d -= std::f64::consts::TAU;
    }
    while d < -std::f64::consts::PI {
        d += std::f64::consts::TAU;
    }
    d
}

fn now_mono_ms() -> u64 {
    clock_ns().unwrap_or(0) / 1_000_000
}

struct ScanJob {
    camera_id: String,
    prompt_hint: Option<String>,
    robot_pose: Option<MapWorldPose>,
    head_q: [f64; 2],
    stamp_sec: f64,
    from_explore: bool,
}

struct ScanJobOutput {
    jpeg: Vec<u8>,
    overlay: LatestPerceptionOverlay,
}

struct BevSample {
    points_mm: Vec<i16>,
    low_points_mm: Vec<i16>,
    shield: ObstacleShield,
}

fn min_opt(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

fn fetch_bev_sample(media_url: &str) -> Option<BevSample> {
    let bytes = http_get_bytes(media_url, "/v1/x2/lidar/bev", 250).ok()?;
    let bev = serde_json::from_slice::<Value>(&bytes).ok()?;
    let points_mm = bev["points_mm"]
        .as_array()
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_i64().map(|x| x as i16))
                .collect()
        })
        .unwrap_or_default();
    let low_points_mm = bev["low_points_mm"]
        .as_array()
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_i64().map(|x| x as i16))
                .collect()
        })
        .unwrap_or_default();
    let fl = &bev["floor_nearest_m"];
    let shield = ObstacleShield {
        corridor_front_m: min_opt(bev["corridor_front_m"].as_f64(), fl["corridor_front"].as_f64()),
        front_nearest_m: min_opt(bev["nearest_m"]["front"].as_f64(), fl["front"].as_f64()),
        left_nearest_m: min_opt(bev["nearest_m"]["left"].as_f64(), fl["left"].as_f64()),
        right_nearest_m: min_opt(bev["nearest_m"]["right"].as_f64(), fl["right"].as_f64()),
        floor_dropoff: fl["dropoff"].as_bool().unwrap_or(false),
    };
    Some(BevSample {
        points_mm,
        low_points_mm,
        shield,
    })
}

/// Persisted checkpoint on disk so autonomous exploration can resume from any task after pause/abort/restart.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct ExploreCheckpoint {
    map_name: String,
    fence_bounds_m: [f64; 4],
    max_duration_s: u64,
    min_battery_pct: u8,
    enable_object_mapping: bool,
    initial_spin_done: bool,
    spin_accum_rad: f64,
    visited_stations: usize,
    frontier_seq: u32,
    returning_to_origin: bool,
    current_task_id: Option<String>,
    tasks: Vec<ExploreTaskItem>,
    blacklisted: Vec<(i32, i32)>,
    last_event: Option<String>,
}

fn build_initial_tasks(fence_bounds_m: [f64; 4], enable_obj: bool) -> Vec<ExploreTaskItem> {
    let ts = now_mono_ms();
    vec![
        ExploreTaskItem {
            id: "init_spin_360".into(),
            kind: "initial_spin".into(),
            title: "1. 原地 360° 环视建图".into(),
            goal: "原地慢转 360° 扫清 E1R 雷达 120° 视场盲区，并触发首轮 3D 识物".into(),
            doing: "等待启动".into(),
            status: ExploreTaskStatus::Pending,
            target_xy: None,
            progress_pct: 0,
            updated_at_ms: ts,
        },
        ExploreTaskItem {
            id: "explore_frontiers".into(),
            kind: "explore_frontier".into(),
            title: "2. 封闭空间双前沿自主探索".into(),
            goal: format!(
                "在围栏 [{:.1},{:.1}]×[{:.1},{:.1}] m 内遍历未知前沿与视觉盲区{}",
                fence_bounds_m[0],
                fence_bounds_m[1],
                fence_bounds_m[2],
                fence_bounds_m[3],
                if enable_obj { " + 3D 识物" } else { "" }
            ),
            doing: "待 360° 环视完成后规划前沿".into(),
            status: ExploreTaskStatus::Pending,
            target_xy: None,
            progress_pct: 0,
            updated_at_ms: ts,
        },
        ExploreTaskItem {
            id: "return_origin".into(),
            kind: "return_origin".into(),
            title: "3. 返回原点 SLAM 闭环".into(),
            goal: "回到建图起点 (0.00, 0.00) m（误差 ≤ 0.45 m）完成全局闭环".into(),
            doing: "等待前沿探索完成".into(),
            status: ExploreTaskStatus::Pending,
            target_xy: Some([0.0, 0.0]),
            progress_pct: 0,
            updated_at_ms: ts,
        },
        ExploreTaskItem {
            id: "save_postprocess".into(),
            kind: "save_map".into(),
            title: "4. 保存地图与 3D 物体重投影".into(),
            goal: "调用官方 stop_mapping 保存 3D/2D 地图并按 10 Hz TUM 轨迹重投影物体入库".into(),
            doing: "等待闭环完成".into(),
            status: ExploreTaskStatus::Pending,
            target_xy: None,
            progress_pct: 0,
            updated_at_ms: ts,
        },
    ]
}

struct ExploreSession {
    map_name: String,
    started: Instant,
    max_duration_s: u64,
    min_battery_pct: u8,
    enable_object_mapping: bool,
    grid: ExploreGrid,
    initial_spin_done: bool,
    spin_started: Instant,
    spin_accum_rad: f64,
    spin_last_yaw: Option<f64>,
    spin_last_scan_rad: f64,
    max_dist_from_origin_m: f64,
    current_target: Option<(f64, f64)>,
    current_path: Vec<(f64, f64)>,
    target_assigned_at: Instant,
    last_sample_pose: Option<(f64, f64)>,
    last_sample_at: Instant,
    scan_in_flight: bool,
    visited_stations: usize,
    frontier_seq: u32,
    returning_to_origin: bool,
    current_task_id: Option<String>,
    tasks: Vec<ExploreTaskItem>,
    last_event: Option<String>,
}

impl ExploreSession {
    fn to_checkpoint(&self) -> ExploreCheckpoint {
        ExploreCheckpoint {
            map_name: self.map_name.clone(),
            fence_bounds_m: self.grid.bounds_m,
            max_duration_s: self.max_duration_s,
            min_battery_pct: self.min_battery_pct,
            enable_object_mapping: self.enable_object_mapping,
            initial_spin_done: self.initial_spin_done,
            spin_accum_rad: self.spin_accum_rad,
            visited_stations: self.visited_stations,
            frontier_seq: self.frontier_seq,
            returning_to_origin: self.returning_to_origin,
            current_task_id: self.current_task_id.clone(),
            tasks: self.tasks.clone(),
            blacklisted: self.grid.blacklisted.iter().copied().collect(),
            last_event: self.last_event.clone(),
        }
    }

    fn set_task_state(
        &mut self,
        id: &str,
        status: ExploreTaskStatus,
        doing: impl Into<String>,
        progress_pct: u8,
    ) {
        let ts = now_mono_ms();
        if let Some(t) = self.tasks.iter_mut().find(|t| t.id == id) {
            t.status = status;
            t.doing = doing.into();
            t.progress_pct = progress_pct.min(100);
            t.updated_at_ms = ts;
        }
        if status == ExploreTaskStatus::Running {
            self.current_task_id = Some(id.to_string());
        }
    }

    fn push_frontier_task(&mut self, tgt: (f64, f64)) -> String {
        // Mark any previously running frontier sub-task as completed
        let ts = now_mono_ms();
        for t in &mut self.tasks {
            if t.kind == "explore_frontier"
                && t.id != "explore_frontiers"
                && t.status == ExploreTaskStatus::Running
            {
                t.status = ExploreTaskStatus::Completed;
                t.progress_pct = 100;
                t.doing = "已抵达或切换下一前沿".into();
                t.updated_at_ms = ts;
            }
        }
        self.frontier_seq = self.frontier_seq.saturating_add(1);
        let fid = format!("frontier_{}", self.frontier_seq);
        let item = ExploreTaskItem {
            id: fid.clone(),
            kind: "explore_frontier".into(),
            title: format!("2.{} 前沿点 ({:.2}, {:.2})", self.frontier_seq, tgt.0, tgt.1),
            goal: format!("安全抵达前沿 ({:.2}, {:.2}) m 并扫描周边新区域", tgt.0, tgt.1),
            doing: "规划 A* 安全路径中…".into(),
            status: ExploreTaskStatus::Running,
            target_xy: Some([tgt.0, tgt.1]),
            progress_pct: 5,
            updated_at_ms: ts,
        };
        // Insert right before `return_origin` so task list order stays intuitive
        let insert_pos = self
            .tasks
            .iter()
            .position(|t| t.id == "return_origin")
            .unwrap_or(self.tasks.len());
        self.tasks.insert(insert_pos, item);
        // Cap old frontier history to keep UI tidy (keep last 12 frontier items)
        let frontier_ids: Vec<String> = self
            .tasks
            .iter()
            .filter(|t| t.id.starts_with("frontier_"))
            .map(|t| t.id.clone())
            .collect();
        if frontier_ids.len() > 12 {
            let drop_id = &frontier_ids[0];
            self.tasks.retain(|t| t.id != *drop_id);
        }
        self.current_task_id = Some(fid.clone());
        fid
    }

    fn current_goal_and_action(&self) -> (Option<String>, Option<String>) {
        if let Some(cid) = &self.current_task_id {
            if let Some(t) = self.tasks.iter().find(|t| t.id == *cid) {
                return (Some(t.goal.clone()), Some(t.doing.clone()));
            }
        }
        (None, self.last_event.clone())
    }
}

enum ExploreTickAction {
    None,
    SendVel { vx: f64, vy: f64, wz: f64 },
    AbortSafety,
    FinishAndSave { map_name: String },
}

struct NaviState {
    cfg: NaviCoreConfig,
    store: MapStore,
    state: X2NavState,
    runtime: Option<X2RuntimeSnapshot>,
    runtime_error: Option<String>,
    visual_status: VisualServiceStatus,
    yolo_status: YoloServiceStatus,
    active_map_id: Option<u64>,
    active_map_name: Option<String>,
    next_task_id: u64,
    explore: Option<ExploreSession>,
    checkpoint: Option<ExploreCheckpoint>,
    semantic: SemanticMapper,
    latest_perception: Option<LatestPerceptionOverlay>,
    manual_scan_in_flight: bool,
    last_error: Option<String>,
    journal: Option<File>,
    scan_tx: mpsc::SyncSender<ScanJob>,
}

impl NaviState {
    fn checkpoint_path(cfg: &NaviCoreConfig) -> PathBuf {
        cfg.semantic_maps_dir.join("_explore_checkpoint.json")
    }

    fn load_checkpoint(cfg: &NaviCoreConfig) -> Option<ExploreCheckpoint> {
        let raw = fs::read_to_string(Self::checkpoint_path(cfg)).ok()?;
        serde_json::from_str(&raw).ok()
    }

    fn save_checkpoint_disk(&mut self) {
        if let Some(ex) = &self.explore {
            let cp = ex.to_checkpoint();
            self.checkpoint = Some(cp.clone());
            let _ = fs::create_dir_all(&self.cfg.semantic_maps_dir);
            if let Ok(bytes) = serde_json::to_vec_pretty(&cp) {
                let _ = fs::write(Self::checkpoint_path(&self.cfg), bytes);
            }
        } else if let Some(cp) = &self.checkpoint {
            let _ = fs::create_dir_all(&self.cfg.semantic_maps_dir);
            if let Ok(bytes) = serde_json::to_vec_pretty(cp) {
                let _ = fs::write(Self::checkpoint_path(&self.cfg), bytes);
            }
        }
    }

    fn new(cfg: NaviCoreConfig, scan_tx: mpsc::SyncSender<ScanJob>) -> Self {
        let _ = fs::create_dir_all(&cfg.log_dir);
        let journal = OpenOptions::new()
            .create(true)
            .append(true)
            .mode(0o600)
            .open(cfg.log_dir.join("navi-task.jsonl"))
            .ok();
        let store = MapStore::new(cfg.vendor_maps_dir.clone(), cfg.semantic_maps_dir.clone());
        let checkpoint = Self::load_checkpoint(&cfg);
        let seed_task_id = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| (d.as_secs() % 1_000_000) * 100)
            .unwrap_or(10_000);
        Self {
            cfg,
            store,
            state: X2NavState::NavIdle,
            runtime: None,
            runtime_error: None,
            visual_status: VisualServiceStatus::default(),
            yolo_status: YoloServiceStatus::default(),
            active_map_id: None,
            active_map_name: None,
            next_task_id: seed_task_id,
            explore: None,
            checkpoint,
            semantic: SemanticMapper::default(),
            latest_perception: None,
            manual_scan_in_flight: false,
            last_error: None,
            journal,
            scan_tx,
        }
    }

    fn log_event(&mut self, event: &str, detail: Value) {
        if let Some(f) = self.journal.as_mut() {
            let _ = writeln!(
                f,
                "{}",
                json!({
                    "mono_ms": now_mono_ms(),
                    "event": event,
                    "state": self.state,
                    "detail": detail,
                })
            );
            let _ = f.flush();
        }
    }

    fn alloc_task_id(&mut self) -> u64 {
        self.next_task_id = self.next_task_id.saturating_add(1);
        self.next_task_id
    }

    fn current_head_q(&self) -> [f64; 2] {
        let Some(rt) = &self.runtime else {
            return [0.0, 0.0];
        };
        let hy = rt
            .joints
            .iter()
            .find(|j| j.name == edge_core::x2::HEAD_JOINT_NAMES[0])
            .and_then(|j| j.feedback)
            .unwrap_or(0.0);
        let hp = rt
            .joints
            .iter()
            .find(|j| j.name == edge_core::x2::HEAD_JOINT_NAMES[1])
            .and_then(|j| j.feedback)
            .unwrap_or(0.0);
        [hy, hp]
    }

    fn apply_polled_status(
        &mut self,
        rt_res: Result<X2RuntimeSnapshot, String>,
        vis_res: Result<VisualServiceStatus, String>,
        yolo_res: Result<YoloServiceStatus, String>,
    ) {
        match rt_res {
            Ok(rt) => {
                if rt.slam.loc_map_id > 0 {
                    self.active_map_id = Some(rt.slam.loc_map_id);
                    if !rt.slam.loc_map_name.is_empty() {
                        self.active_map_name = Some(rt.slam.loc_map_name.clone());
                    }
                }
                if self.explore.is_none() {
                    if rt.slam.slam_state == SLAM_STATE_MAPPING {
                        self.state = X2NavState::ManualMapping;
                    } else if rt.slam.slam_state == SLAM_STATE_RELOCALIZATION {
                        self.state = X2NavState::Relocalizing;
                    } else if rt.slam.slam_state == SLAM_STATE_LOCALIZATION {
                        match rt.nav.pnc_task_status {
                            PNC_STATUS_RUNNING => self.state = X2NavState::Navigating,
                            PNC_STATUS_PAUSED => self.state = X2NavState::NavPaused,
                            PNC_STATUS_FAILED | PNC_STATUS_RECOVERY_TIMEOUT
                                if self.state == X2NavState::Navigating =>
                            {
                                self.state = X2NavState::NavFault;
                            }
                            _ => {
                                if !matches!(
                                    self.state,
                                    X2NavState::PostProcessing | X2NavState::SavingMap
                                ) {
                                    self.state = X2NavState::Localized;
                                }
                            }
                        }
                    } else if !matches!(
                        self.state,
                        X2NavState::PostProcessing | X2NavState::SavingMap | X2NavState::NavFault
                    ) {
                        self.state = X2NavState::NavIdle;
                    }
                }
                self.runtime = Some(rt);
                self.runtime_error = None;
            }
            Err(e) => {
                self.runtime = None;
                self.runtime_error = Some(e);
            }
        }

        match vis_res {
            Ok(st) => self.visual_status = st,
            Err(e) => {
                self.visual_status.connected = false;
                self.visual_status.last_error = Some(e);
            }
        }

        match yolo_res {
            Ok(st) => self.yolo_status = st,
            Err(e) => {
                self.yolo_status.connected = false;
                self.yolo_status.last_error = Some(e);
            }
        }
    }

    fn snapshot(&self) -> X2NaviSnapshot {
        let slam = self
            .runtime
            .as_ref()
            .map(|r| r.slam.clone())
            .unwrap_or_default();
        let nav = self
            .runtime
            .as_ref()
            .map(|r| r.nav.clone())
            .unwrap_or_default();
        let maps = self.store.list_maps(self.active_map_id);
        let current_obj_count = if self.explore.is_some() {
            self.semantic.objects.len()
        } else if let Some(mid) = self.active_map_id {
            self.store.list_objects(mid, None).len()
        } else {
            0
        };

        let explore = if let Some(ex) = &self.explore {
            let (free, occ) = ex.grid.stats();
            let (geo, vis) = ex.grid.find_dual_frontiers();
            let mut preview_frontiers: Vec<(f64, f64)> = geo.iter().copied().take(16).collect();
            for &pt in vis.iter().take(12) {
                if preview_frontiers.len() >= 24 {
                    break;
                }
                preview_frontiers.push(pt);
            }
            let live_grid = Some(ex.grid.build_live_preview(
                &preview_frontiers,
                &ex.current_path,
                ex.current_target,
            ));
            let (current_goal, current_action) = ex.current_goal_and_action();
            X2ExploreProgress {
                active: true,
                resumable: true,
                phase: if ex.returning_to_origin {
                    "returning_to_origin".into()
                } else if !ex.initial_spin_done {
                    "initial_spin_360".into()
                } else {
                    "exploring".into()
                },
                map_name: Some(ex.map_name.clone()),
                current_task_id: ex.current_task_id.clone(),
                current_goal,
                current_action,
                tasks: ex.tasks.clone(),
                explored_free_cells: free,
                occupied_cells: occ,
                frontier_count: geo.len(),
                visual_unseen_count: vis.len(),
                visited_stations: ex.visited_stations,
                detected_objects: self.semantic.objects.len(),
                elapsed_s: (ex.started.elapsed().as_secs_f64() * 10.0).round() / 10.0,
                fence_bounds_m: ex.grid.bounds_m,
                max_duration_s: ex.max_duration_s,
                min_battery_pct: ex.min_battery_pct,
                last_event: ex.last_event.clone(),
                live_grid,
            }
        } else if let Some(cp) = &self.checkpoint {
            let cur_task = cp
                .current_task_id
                .as_deref()
                .and_then(|id| cp.tasks.iter().find(|t| t.id == id));
            X2ExploreProgress {
                active: false,
                resumable: true,
                phase: "paused_checkpoint".into(),
                map_name: Some(cp.map_name.clone()),
                current_task_id: cp.current_task_id.clone(),
                current_goal: cur_task.map(|t| t.goal.clone()),
                current_action: Some(
                    cp.last_event
                        .clone()
                        .unwrap_or_else(|| "已保留探索任务检查点，可选择任意任务恢复继续".into()),
                ),
                tasks: cp.tasks.clone(),
                explored_free_cells: 0,
                occupied_cells: 0,
                frontier_count: 0,
                visual_unseen_count: 0,
                visited_stations: cp.visited_stations,
                detected_objects: self.semantic.objects.len(),
                elapsed_s: 0.0,
                fence_bounds_m: cp.fence_bounds_m,
                max_duration_s: cp.max_duration_s,
                min_battery_pct: cp.min_battery_pct,
                last_event: cp.last_event.clone(),
                live_grid: None,
            }
        } else {
            X2ExploreProgress::default()
        };

        let mut blockers = Vec::new();
        let mut faults = Vec::new();
        if let Some(err) = &self.runtime_error {
            blockers.push("runtime_service_disconnected".into());
            faults.push(X2FaultEntry {
                source: "navi_core".into(),
                code: err.clone(),
                message: "navi-core 无法连接 x2-sdk-server".into(),
                hint: "检查 x2-sdk-server 与 x2-runtime.sock".into(),
            });
        }
        if let Some(err) = &self.last_error {
            faults.push(X2FaultEntry {
                source: "navi_core".into(),
                code: err.clone(),
                message: format!("导航任务异常: {err}"),
                hint: "查看 navi-task.jsonl 获取详细诊断".into(),
            });
        }

        X2NaviSnapshot {
            schema: NAVI_SNAPSHOT_SCHEMA.into(),
            connected: true,
            state: self.state,
            slam,
            nav,
            explore,
            active_map_id: self.active_map_id,
            active_map_name: self.active_map_name.clone(),
            stored_map_count: maps.len(),
            current_semantic_object_count: current_obj_count,
            visual_service: self.visual_status.clone(),
            yolo_service: self.yolo_status.clone(),
            vln_service: Default::default(),
            vln_progress: None,
            latest_perception: self.latest_perception.clone(),
            blockers,
            faults,
            snapshot_mono_ms: now_mono_ms(),
        }
    }

    fn dispatch_async_scan(&mut self, pose: MapWorldPose, head_q: [f64; 2]) -> bool {
        let Some(ex) = self.explore.as_mut() else {
            return false;
        };
        if !ex.enable_object_mapping || ex.scan_in_flight {
            return false;
        }
        let stamp_sec = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);
        if self
            .scan_tx
            .try_send(ScanJob {
                camera_id: "front_center".into(),
                prompt_hint: None,
                robot_pose: Some(pose),
                head_q,
                stamp_sec,
                from_explore: true,
            })
            .is_ok()
        {
            ex.scan_in_flight = true;
            ex.last_sample_pose = Some((pose.x_m, pose.y_m));
            ex.last_sample_at = Instant::now();
            return true;
        }
        false
    }

    fn compute_explore_step(&mut self, bev: Option<BevSample>) -> ExploreTickAction {
        let Some(rt) = self.runtime.clone() else {
            return ExploreTickAction::None;
        };
        if self.explore.is_none() {
            return ExploreTickAction::None;
        }
        if rt.runtime_read_only
            || rt.preempted_by_external_source.is_some()
            || rt.hds.fatal_active
        {
            let reason = if let Some(ext) = &rt.preempted_by_external_source {
                format!("控制权被外部源 ({ext}) 占用，探索暂停（可恢复）")
            } else if rt.runtime_read_only {
                "当前为只读权限，探索暂停".into()
            } else {
                "触发安全门禁，探索暂停".into()
            };
            self.last_error = Some(reason.clone());
            if let Some(ex) = self.explore.as_mut() {
                if let Some(cid) = ex.current_task_id.clone() {
                    ex.set_task_state(&cid, ExploreTaskStatus::Paused, reason.clone(), 0);
                }
                ex.last_event = Some(reason);
            }
            self.save_checkpoint_disk();
            self.explore = None;
            self.state = X2NavState::NavFault;
            return ExploreTickAction::AbortSafety;
        }

        let pose_opt = rt.slam.mapping_pose.or(rt.slam.pose_map);
        let Some(pose) = pose_opt else {
            if let Some(ex) = self.explore.as_mut() {
                ex.last_event = Some("等待官方 SLAM 输出建图里程计 (/slam/mapping/odometry)…".into());
                if let Some(cid) = ex.current_task_id.clone() {
                    ex.set_task_state(
                        &cid,
                        ExploreTaskStatus::Running,
                        "等待官方 SLAM 里程计就绪…",
                        0,
                    );
                }
            }
            return ExploreTickAction::None;
        };

        let head_q = self.current_head_q();
        let shield = if let Some(b) = bev {
            if let Some(ex) = self.explore.as_mut() {
                ex.grid.ingest_lidar_bev(pose, &b.points_mm);
                ex.grid.ingest_low_obstacles(pose, &b.low_points_mm);
            }
            b.shield
        } else {
            ObstacleShield::default()
        };

        let (elapsed_exceeded, low_battery) = {
            let ex = self.explore.as_ref().unwrap();
            (
                ex.started.elapsed().as_secs() >= ex.max_duration_s,
                rt.pmu.battery_pct.is_some_and(|p| p < ex.min_battery_pct),
            )
        };

        let should_trigger_scan = {
            let ex = self.explore.as_ref().unwrap();
            if !ex.enable_object_mapping || ex.scan_in_flight || ex.returning_to_origin {
                false
            } else if !ex.initial_spin_done {
                // Sample every 60 deg (FRAC_PI_3) during 360-deg spin so every tabletop/box centers cleanly
                ex.spin_accum_rad - ex.spin_last_scan_rad >= std::f64::consts::FRAC_PI_3
                    || ex.visited_stations == 0
            } else {
                ex.last_sample_at.elapsed() >= Duration::from_secs(10)
                    && ex.last_sample_pose.map_or(true, |(lx, ly)| {
                        ((pose.x_m - lx).powi(2) + (pose.y_m - ly).powi(2)).sqrt() >= 1.4
                    })
            }
        };
        if should_trigger_scan {
            if self.dispatch_async_scan(pose, head_q) {
                if let Some(ex) = self.explore.as_mut() {
                    ex.spin_last_scan_rad = ex.spin_accum_rad;
                }
            }
        }

        let mut checkpoint_dirty = false;
        let mut stall_abort_reason: Option<String> = None;
        let action = {
            let ex = self.explore.as_mut().unwrap();
            let dist_origin_now = (pose.x_m * pose.x_m + pose.y_m * pose.y_m).sqrt();
            if dist_origin_now > ex.max_dist_from_origin_m {
                ex.max_dist_from_origin_m = dist_origin_now;
            }
            if elapsed_exceeded || low_battery {
                ex.initial_spin_done = true;
                ex.returning_to_origin = true;
                ex.set_task_state(
                    "explore_frontiers",
                    ExploreTaskStatus::Completed,
                    if low_battery {
                        "低电量触发，提前转入返航"
                    } else {
                        "到达探索时长上限，转入返航"
                    },
                    100,
                );
                ex.last_event = Some(if low_battery {
                    "低电量触发，返回原点闭环".into()
                } else {
                    "达到最大时长，返回原点闭环".into()
                });
                checkpoint_dirty = true;
            }

            if !ex.initial_spin_done {
                self.state = X2NavState::AutoExploring;
                if let Some(prev_yaw) = ex.spin_last_yaw {
                    let d = normalize_angle_diff(pose.yaw_rad - prev_yaw).abs();
                    if d < 0.8 {
                        ex.spin_accum_rad += d;
                    }
                }
                ex.spin_last_yaw = Some(pose.yaw_rad);
                let deg = ex.spin_accum_rad.to_degrees().min(360.0);
                let pct = ((deg / 360.0) * 100.0).round() as u8;
                let spin_elapsed = ex.spin_started.elapsed().as_secs();
                if ex.spin_accum_rad >= std::f64::consts::TAU * 0.916 {
                    ex.initial_spin_done = true;
                    ex.set_task_state(
                        "init_spin_360",
                        ExploreTaskStatus::Completed,
                        format!("已完成 360° 环视 ({deg:.0}°)"),
                        100,
                    );
                    ex.set_task_state(
                        "explore_frontiers",
                        ExploreTaskStatus::Running,
                        "正在提取封闭空间双前沿目标…",
                        10,
                    );
                    ex.last_event = Some(format!("完成 360° 环视({deg:.0}°)，开始前沿探索"));
                    checkpoint_dirty = true;
                    ExploreTickAction::SendVel {
                        vx: 0.0,
                        vy: 0.0,
                        wz: 0.0,
                    }
                } else if spin_elapsed >= 75 {
                    if deg >= 240.0 {
                        ex.initial_spin_done = true;
                        ex.set_task_state(
                            "init_spin_360",
                            ExploreTaskStatus::Completed,
                            format!("75s 环视已转 {deg:.0}°，转入前沿探索"),
                            pct.max(66),
                        );
                        ex.set_task_state(
                            "explore_frontiers",
                            ExploreTaskStatus::Running,
                            "正在提取封闭空间双前沿目标…",
                            10,
                        );
                        ex.last_event = Some(format!("环视已转 {deg:.0}°，开始前沿探索"));
                        checkpoint_dirty = true;
                        ExploreTickAction::SendVel {
                            vx: 0.0,
                            vy: 0.0,
                            wz: 0.0,
                        }
                    } else {
                        let reason = format!(
                            "底盘 75s 原地旋转仅转动 {deg:.0}°（未达 240° 有效环视），已暂停探索（可检查转向速度/地面阻力后恢复）"
                        );
                        ex.set_task_state(
                            "init_spin_360",
                            ExploreTaskStatus::Failed,
                            reason.clone(),
                            pct,
                        );
                        ex.last_event = Some(reason.clone());
                        checkpoint_dirty = true;
                        stall_abort_reason = Some(reason);
                        ExploreTickAction::AbortSafety
                    }
                } else {
                    // Start at 0.80 rad/s (verified 0.65 rad/s turned ~6.8 deg/s on floor);
                    // auto-boost to 0.85 rad/s if yaw barely moved after 4s.
                    let wz = if spin_elapsed >= 4 && deg < 12.0 {
                        0.85
                    } else {
                        0.80
                    };
                    let scan_hint = if ex.scan_in_flight { " · 后台识物中" } else { "" };
                    let boost_hint = if wz > 0.82 { " [升档]" } else { "" };
                    let doing = format!(
                        "原地左转 wz={wz:.2} rad/s{boost_hint} ({deg:.0}°/360°){scan_hint}"
                    );
                    ex.set_task_state("init_spin_360", ExploreTaskStatus::Running, doing.clone(), pct);
                    ex.last_event = Some(doing);
                    ExploreTickAction::SendVel {
                        vx: 0.0,
                        vy: 0.0,
                        wz,
                    }
                }
            } else if ex.returning_to_origin {
                self.state = X2NavState::ReturningToOrigin;
                let dist_origin = (pose.x_m * pose.x_m + pose.y_m * pose.y_m).sqrt();
                if dist_origin <= 0.45 {
                    ex.set_task_state(
                        "return_origin",
                        ExploreTaskStatus::Completed,
                        format!("已返回原点附近 ({dist_origin:.2} m)"),
                        100,
                    );
                    ex.set_task_state(
                        "save_postprocess",
                        ExploreTaskStatus::Running,
                        "正在调用 stop_mapping 保存地图并重投影 3D 物体…",
                        50,
                    );
                    checkpoint_dirty = true;
                    ExploreTickAction::FinishAndSave {
                        map_name: ex.map_name.clone(),
                    }
                } else {
                    let path = ex
                        .grid
                        .plan_path((pose.x_m, pose.y_m), (0.0, 0.0))
                        .unwrap_or_else(|| vec![(0.0, 0.0)]);
                    let wp = path
                        .get(4.min(path.len().saturating_sub(1)))
                        .copied()
                        .unwrap_or((0.0, 0.0));
                    let (vx, vy, wz, blocked, hard_stop) =
                        turn_then_walk_command(pose, wp, shield);
                    let pct = ((1.0 - (dist_origin / 5.0).min(1.0)) * 95.0).round() as u8;
                    let doing = if hard_stop {
                        if shield.floor_dropoff {
                            format!("⚠ 脚下检测到落差/台阶，立即零速停步 (距原点 {dist_origin:.2} m)")
                        } else {
                            format!(
                                "⚠ 脚下/走廊近障 ({:.2} m)，立即零速停步 (距原点 {dist_origin:.2} m)",
                                shield.corridor_front_m.unwrap_or(0.0)
                            )
                        }
                    } else if blocked {
                        format!("返航遇障转向脱困 wz={wz:.2} (距原点 {dist_origin:.2} m)")
                    } else if vx > 0.0 {
                        format!("沿路径返回原点 vx={vx:.2} m/s (距原点 {dist_origin:.2} m)")
                    } else {
                        format!("对准返航方向 wz={wz:.2} rad/s (距原点 {dist_origin:.2} m)")
                    };
                    ex.set_task_state("return_origin", ExploreTaskStatus::Running, doing.clone(), pct);
                    ex.last_event = Some(doing);
                    if blocked && ex.started.elapsed().as_secs() >= ex.max_duration_s + 45 {
                        ExploreTickAction::FinishAndSave {
                            map_name: ex.map_name.clone(),
                        }
                    } else {
                        ExploreTickAction::SendVel { vx, vy, wz }
                    }
                }
            } else {
                self.state = X2NavState::AutoExploring;
                let need_replan = match ex.current_target {
                    None => true,
                    Some((tx, ty)) => {
                        let d = ((pose.x_m - tx).powi(2) + (pose.y_m - ty).powi(2)).sqrt();
                        if d <= 0.40 {
                            true
                        } else if ex.target_assigned_at.elapsed() > Duration::from_secs(20) {
                            ex.grid.blacklist_world(tx, ty);
                            if let Some(cid) = ex.current_task_id.clone() {
                                ex.set_task_state(
                                    &cid,
                                    ExploreTaskStatus::Skipped,
                                    "20s 未抵达，已加入不可达黑名单并重规划",
                                    100,
                                );
                            }
                            ex.last_event = Some("前沿超时不可达，切换下一前沿".into());
                            checkpoint_dirty = true;
                            true
                        } else {
                            false
                        }
                    }
                };

                if need_replan {
                    let (free_cells, occ_cells) = ex.grid.stats();
                    let (geo, vis) = ex.grid.find_dual_frontiers();
                    let geo_cnt = geo.len();
                    let vis_cnt = vis.len();
                    let candidates = if !geo.is_empty() { geo } else { vis };
                    let mut far_cands: Vec<(f64, f64)> = candidates
                        .iter()
                        .copied()
                        .filter(|&(cx, cy)| {
                            ((cx - pose.x_m).powi(2) + (cy - pose.y_m).powi(2)).sqrt() >= 0.50
                        })
                        .collect();
                    if far_cands.is_empty() {
                        far_cands = candidates
                            .into_iter()
                            .filter(|&(cx, cy)| {
                                ((cx - pose.x_m).powi(2) + (cy - pose.y_m).powi(2)).sqrt() >= 0.38
                            })
                            .collect();
                    }
                    let mut best: Option<((f64, f64), Vec<(f64, f64)>, f64)> = None;
                    for cand in far_cands {
                        if let Some(path) = ex.grid.plan_path((pose.x_m, pose.y_m), cand) {
                            let cost = path.len() as f64;
                            if best.as_ref().map_or(true, |b| cost < b.2) {
                                best = Some((cand, path, cost));
                            }
                        } else {
                            ex.grid.blacklist_world(cand.0, cand.1);
                        }
                    }
                    // Fallback: when tight furniture makes unknown-boundary clusters unreachable,
                    // pick the farthest reachable non-blacklisted Free cell so the robot walks out
                    // of the starting pocket and opens fresh LiDAR line-of-sight.
                    if best.is_none() {
                        if let Some((far_pt, path)) = ex.grid.farthest_reachable_free((pose.x_m, pose.y_m)) {
                            let cost = path.len() as f64;
                            best = Some((far_pt, path, cost));
                        }
                    }
                    if let Some((tgt, path, _)) = best {
                        ex.current_target = Some(tgt);
                        ex.current_path = path;
                        ex.target_assigned_at = Instant::now();
                        ex.push_frontier_task(tgt);
                        ex.set_task_state(
                            "explore_frontiers",
                            ExploreTaskStatus::Running,
                            format!("已发现 {} 个前沿目标，正在追踪 ({:.2}, {:.2}) m", ex.frontier_seq, tgt.0, tgt.1),
                            ((ex.frontier_seq.min(10) * 9) as u8).max(15),
                        );
                        ex.current_task_id = Some(format!("frontier_{}", ex.frontier_seq));
                        ex.last_event = Some(format!("前往前沿 ({:.2}, {:.2}) m", tgt.0, tgt.1));
                        checkpoint_dirty = true;
                    } else if ex.frontier_seq == 0 && ex.max_dist_from_origin_m < 0.35 {
                        let reason = format!(
                            "未能规划出任何可达前沿（自由栅格={free_cells}、障碍={occ_cells}、几何前沿={geo_cnt}、视觉盲区={vis_cnt}、最大位移={:.2} m），已中止而非误判完成（请检查周边障碍间距或调整起点后恢复）",
                            ex.max_dist_from_origin_m
                        );
                        ex.set_task_state(
                            "explore_frontiers",
                            ExploreTaskStatus::Failed,
                            reason.clone(),
                            0,
                        );
                        ex.last_event = Some(reason.clone());
                        checkpoint_dirty = true;
                        stall_abort_reason = Some(reason);
                    } else {
                        ex.returning_to_origin = true;
                        ex.set_task_state(
                            "explore_frontiers",
                            ExploreTaskStatus::Completed,
                            "全部可达前沿与视觉盲区已覆盖",
                            100,
                        );
                        ex.set_task_state(
                            "return_origin",
                            ExploreTaskStatus::Running,
                            "开始返回原点闭环…",
                            5,
                        );
                        ex.last_event = Some("前沿已全部覆盖，返回原点闭环".into());
                        checkpoint_dirty = true;
                    }
                }

                if stall_abort_reason.is_some() {
                    ExploreTickAction::AbortSafety
                } else if ex.returning_to_origin {
                    ExploreTickAction::SendVel {
                        vx: 0.0,
                        vy: 0.0,
                        wz: 0.0,
                    }
                } else {
                    let wp = ex
                        .current_path
                        .iter()
                        .find(|&&(wx, wy)| {
                            ((wx - pose.x_m).powi(2) + (wy - pose.y_m).powi(2)).sqrt() >= 0.55
                        })
                        .copied()
                        .or(ex.current_target);
                    if let Some(w) = wp {
                        let (vx, vy, wz, blocked, hard_stop) =
                            turn_then_walk_command(pose, w, shield);
                        let tgt = ex.current_target.unwrap_or(w);
                        let dist_t = ((pose.x_m - tgt.0).powi(2) + (pose.y_m - tgt.1).powi(2)).sqrt();
                        let doing = if hard_stop {
                            if let Some((tx, ty)) = ex.current_target.take() {
                                ex.grid.blacklist_world(tx, ty);
                            }
                            if shield.floor_dropoff {
                                "⚠ RGB-D 检测到脚下台阶/落差，立即零速停步并重规划".to_string()
                            } else {
                                format!(
                                    "⚠ 脚下/机身走廊近障 ({:.2} m)，立即零速停步并重规划",
                                    shield.corridor_front_m.unwrap_or(0.0)
                                )
                            }
                        } else if blocked {
                            if let Some((tx, ty)) = ex.current_target.take() {
                                ex.grid.blacklist_world(tx, ty);
                            }
                            format!(
                                "前方走廊遇障 ({:.2} m)，向空旷侧转向 wz={wz:.2} rad/s 脱困",
                                min_opt(shield.corridor_front_m, shield.front_nearest_m).unwrap_or(0.0)
                            )
                        } else if vx > 0.0 {
                            format!(
                                "沿 A* 前进 vx={vx:.2} m/s → ({:.2},{:.2}) · 剩余 {dist_t:.2} m",
                                tgt.0, tgt.1
                            )
                        } else {
                            format!(
                                "原地对准前沿方向 wz={wz:.2} rad/s → ({:.2},{:.2})",
                                tgt.0, tgt.1
                            )
                        };
                        if let Some(cid) = ex.current_task_id.clone() {
                            let pct = ((1.0 - (dist_t / 3.0).min(1.0)) * 90.0).round() as u8;
                            ex.set_task_state(&cid, ExploreTaskStatus::Running, doing.clone(), pct.max(10));
                        }
                        ex.last_event = Some(doing);
                        ExploreTickAction::SendVel { vx, vy, wz }
                    } else {
                        ExploreTickAction::None
                    }
                }
            }
        };

        if checkpoint_dirty {
            self.save_checkpoint_disk();
        }
        if let Some(reason) = stall_abort_reason {
            self.last_error = Some(reason);
            self.explore = None;
            self.state = X2NavState::NavFault;
            return ExploreTickAction::AbortSafety;
        }
        action
    }

    fn resolve_unique_map_name(&self, requested: &str) -> String {
        let existing: HashSet<String> = self
            .store
            .list_maps(None)
            .into_iter()
            .map(|m| m.map_name)
            .collect();
        pick_unique_map_name(requested, &existing)
    }

    fn finish_and_save_map(&mut self, request_id: String, map_name: String) -> Result<Value, String> {
        self.state = X2NavState::SavingMap;
        let existing_ids: HashSet<u64> = self
            .store
            .list_maps(None)
            .into_iter()
            .map(|m| m.map_id)
            .collect();
        let save_name = self.resolve_unique_map_name(&map_name);
        if let Some(ex) = self.explore.as_mut() {
            ex.map_name = save_name.clone();
            ex.set_task_state(
                "save_postprocess",
                ExploreTaskStatus::Running,
                format!("正在保存新地图 '{save_name}' 并执行 3D 物体全局重投影…"),
                60,
            );
        }
        let _ = runtime_command(
            &self.cfg.runtime_socket,
            &X2Command::StopAndStand {
                request_id: format!("{request_id}-halt"),
                reason: Some("finish_mapping".into()),
            },
        );
        let _ = runtime_command(
            &self.cfg.runtime_socket,
            &X2Command::Nav(X2RuntimeNavCommand::StopMapping {
                request_id: request_id.clone(),
                map_name: save_name.clone(),
            }),
        )?;

        // Wait specifically for a NEWLY CREATED map_id (never silently match a pre-existing map)
        let mut saved_map = None;
        for _ in 0..24 {
            if let Some(m) = self.store.find_map_by_name(&save_name) {
                if !existing_ids.contains(&m.map_id) {
                    saved_map = Some(m);
                    break;
                }
            }
            thread::sleep(Duration::from_millis(250));
        }

        let Some(m) = saved_map else {
            let err_msg = format!(
                "官方 map_manager 未生成新地图 '{save_name}'（可能 SLAM 建图未就绪或名称冲突），本次保存失败"
            );
            if let Some(ex) = self.explore.as_mut() {
                ex.set_task_state("save_postprocess", ExploreTaskStatus::Failed, err_msg.clone(), 0);
                ex.last_event = Some(err_msg.clone());
                self.save_checkpoint_disk();
            }
            self.last_error = Some(err_msg.clone());
            self.explore = None;
            self.state = X2NavState::NavFault;
            return Err(format!("map_save_failed_no_new_map:{save_name}"));
        };

        let mut saved_objects = 0usize;
        self.active_map_id = Some(m.map_id);
        self.active_map_name = Some(m.map_name.clone());
        if !self.semantic.objects.is_empty() {
            self.state = X2NavState::PostProcessing;
            let vdir = self.store.vendor_map_dir(m.map_id);
            let tum = load_tum_frame_poses(&vdir.join("frame_poses.txt"));
            let png = load_occupancy_png(&vdir.join("occupancy_map.png"));
            let tf = parse_grid_map_transform(&vdir);
            let crops_dir = self.store.semantic_map_dir(m.map_id).join("crops");
            let finalized = self.semantic.finalize_for_map(
                m.map_id,
                &tum,
                png.as_ref(),
                tf,
                Some(&crops_dir),
            );
            saved_objects = finalized.len();
            let _ = self.store.upsert_objects(m.map_id, &finalized);
            self.log_event(
                "semantic_postprocess_complete",
                json!({
                    "map_id": m.map_id,
                    "map_name": save_name,
                    "tum_poses": tum.len(),
                    "saved_objects": saved_objects,
                }),
            );
        }

        if let Some(ex) = self.explore.as_mut() {
            ex.set_task_state(
                "save_postprocess",
                ExploreTaskStatus::Completed,
                format!(
                    "新地图 '{save_name}' (#{}) 已保存，入库 {saved_objects} 个 3D 语义物体",
                    m.map_id
                ),
                100,
            );
            ex.last_event = Some(format!(
                "探索完成：{save_name} (#{}，{saved_objects} 个语义物体)",
                m.map_id
            ));
            self.save_checkpoint_disk();
        }
        self.explore = None;
        self.state = X2NavState::NavIdle;
        Ok(json!({
            "ok": true,
            "map_name": save_name,
            "map_id": m.map_id,
            "saved_objects": saved_objects,
            "snapshot": self.snapshot(),
        }))
    }

    fn resume_explore_from_task(&mut self, req: X2ExploreResumeRequest) -> Value {
        let Some(cp) = self
            .explore
            .as_ref()
            .map(|e| e.to_checkpoint())
            .or_else(|| self.checkpoint.clone())
        else {
            return json!({"ok": false, "error": "no_explore_checkpoint_to_resume"});
        };

        let target_task_id = req.from_task_id.clone().or_else(|| {
            cp.tasks
                .iter()
                .find(|t| {
                    matches!(
                        t.status,
                        ExploreTaskStatus::Running
                            | ExploreTaskStatus::Paused
                            | ExploreTaskStatus::Pending
                            | ExploreTaskStatus::Failed
                    )
                })
                .map(|t| t.id.clone())
        });

        // If user asked to resume directly at `save_postprocess`, save immediately!
        if target_task_id.as_deref() == Some("save_postprocess") {
            return match self.finish_and_save_map(req.request_id, cp.map_name) {
                Ok(v) => v,
                Err(e) => json!({"ok": false, "error": e}),
            };
        }

        // Ensure SLAM mapping is running (idempotent if already in mapping)
        match runtime_command(
            &self.cfg.runtime_socket,
            &X2Command::Nav(X2RuntimeNavCommand::StartMapping {
                request_id: req.request_id.clone(),
                autonomous: true,
            }),
        ) {
            Ok(rt) => self.runtime = Some(rt),
            Err(e) => {
                self.last_error = Some(e.clone());
                return json!({"ok": false, "error": e});
            }
        }

        let mut grid = ExploreGrid::new(cp.fence_bounds_m);
        for cell in &cp.blacklisted {
            grid.blacklisted.insert(*cell);
        }

        let mut tasks = cp.tasks.clone();
        let mut initial_spin_done = cp.initial_spin_done;
        let mut spin_accum_rad = cp.spin_accum_rad;
        let mut returning_to_origin = cp.returning_to_origin;
        let mut current_target = None;
        let mut active_id = target_task_id.clone();

        if let Some(tid) = target_task_id.as_deref() {
            let sel_pos = tasks.iter().position(|t| t.id == tid);
            if let Some(pos) = sel_pos {
                for (i, t) in tasks.iter_mut().enumerate() {
                    if i < pos && t.status != ExploreTaskStatus::Completed {
                        t.status = ExploreTaskStatus::Skipped;
                        t.doing = "恢复时已跳过".into();
                    } else if i == pos {
                        t.status = ExploreTaskStatus::Running;
                        t.doing = "已从该任务恢复执行…".into();
                    } else if i > pos {
                        t.status = ExploreTaskStatus::Pending;
                    }
                }
            }
            if tid == "init_spin_360" {
                initial_spin_done = false;
                spin_accum_rad = 0.0;
                returning_to_origin = false;
            } else if tid == "return_origin" {
                initial_spin_done = true;
                returning_to_origin = true;
            } else if tid.starts_with("frontier_") {
                initial_spin_done = true;
                returning_to_origin = false;
                if let Some(t) = tasks.iter().find(|t| t.id == tid) {
                    if let Some([x, y]) = t.target_xy {
                        // Remove this frontier from blacklist so we genuinely retry it
                        if let Some((gx, gy)) = grid.world_to_grid(x, y) {
                            grid.blacklisted.remove(&(gx / 4, gy / 4));
                        }
                        current_target = Some((x, y));
                    }
                }
            } else {
                // explore_frontiers
                initial_spin_done = true;
                returning_to_origin = false;
                active_id = Some("explore_frontiers".into());
            }
        }

        let actual_map_name = self.resolve_unique_map_name(&cp.map_name);
        let resume_note = format!(
            "已从任务 {} 恢复自主探索（目标地图: {}）",
            active_id.as_deref().unwrap_or("default"),
            actual_map_name
        );
        self.explore = Some(ExploreSession {
            map_name: actual_map_name.clone(),
            started: Instant::now(),
            max_duration_s: cp.max_duration_s,
            min_battery_pct: cp.min_battery_pct,
            enable_object_mapping: cp.enable_object_mapping,
            grid,
            initial_spin_done,
            spin_started: Instant::now(),
            spin_accum_rad,
            spin_last_yaw: None,
            spin_last_scan_rad: spin_accum_rad - 1.6,
            max_dist_from_origin_m: 0.0,
            current_target,
            current_path: Vec::new(),
            target_assigned_at: Instant::now(),
            last_sample_pose: None,
            last_sample_at: Instant::now() - Duration::from_secs(30),
            scan_in_flight: false,
            visited_stations: cp.visited_stations,
            frontier_seq: cp.frontier_seq,
            returning_to_origin,
            current_task_id: active_id.clone(),
            tasks,
            last_event: Some(resume_note.clone()),
        });
        self.state = if returning_to_origin {
            X2NavState::ReturningToOrigin
        } else {
            X2NavState::AutoExploring
        };
        self.last_error = None;
        self.save_checkpoint_disk();
        self.log_event(
            "explore_resume",
            json!({"from_task_id": active_id, "map_name": cp.map_name}),
        );
        json!({"ok": true, "resumed_task_id": active_id, "snapshot": self.snapshot()})
    }

    fn handle_request(&mut self, req: Value) -> Value {
        let kind = req["kind"].as_str().unwrap_or("");
        match kind {
            "snapshot" | "health" => json!({
                "ok": true,
                "snapshot": self.snapshot(),
            }),
            "list_maps" => json!({
                "ok": true,
                "maps": self.store.list_maps(self.active_map_id),
            }),
            "get_map" => {
                let map_id = req["map_id"].as_u64().unwrap_or(0);
                match self.store.get_map_detail(map_id, self.active_map_id) {
                    Some(detail) => json!({"ok": true, "map": detail}),
                    None => json!({"ok": false, "error": "map_not_found"}),
                }
            }
            "delete_map" => {
                let map_id = req["map_id"].as_u64().unwrap_or(0);
                if map_id == 0 {
                    return json!({"ok": false, "error": "invalid_map_id"});
                }
                if self.explore.is_some()
                    || matches!(
                        self.state,
                        X2NavState::ManualMapping
                            | X2NavState::AutoExploring
                            | X2NavState::ReturningToOrigin
                            | X2NavState::SavingMap
                            | X2NavState::PostProcessing
                    )
                {
                    return json!({"ok": false, "error": "mapping_or_explore_active_stop_first"});
                }
                let localized_id = self
                    .runtime
                    .as_ref()
                    .and_then(|r| (r.slam.slam_state == 3 && r.slam.loc_map_id > 0).then_some(r.slam.loc_map_id));
                if localized_id == Some(map_id) {
                    return json!({"ok": false, "error": "map_currently_localized_cannot_delete"});
                }
                let existing = self.store.list_maps(localized_id);
                let Some(found) = existing.into_iter().find(|m| m.map_id == map_id) else {
                    return json!({"ok": false, "error": "map_not_found"});
                };
                // Delete officially via AimRT map_manager HTTP RPC (command=3 -> MappingCommand::DELETE_MAP)
                let mm_url = std::env::var("X2_MAP_MANAGER_HTTP_URL")
                    .unwrap_or_else(|_| "http://127.0.0.1:50000".into());
                match http_post_json(
                    &mm_url,
                    "/rpc/aimdk.protocol.MappingService/DeleteMap",
                    &json!({"command": 3, "map_id": map_id.to_string()}),
                    5000,
                ) {
                    Ok(resp) => {
                        let code_str = resp["header"]["code"]
                            .as_str()
                            .map(str::to_string)
                            .or_else(|| resp["header"]["code"].as_i64().map(|n| n.to_string()))
                            .unwrap_or_else(|| "unknown".into());
                        if code_str != "0" {
                            let msg = resp["header"]["msg"].as_str().unwrap_or("");
                            return json!({
                                "ok": false,
                                "error": format!("map_manager_delete_failed:{code_str}:{msg}"),
                            });
                        }
                    }
                    Err(e) => {
                        return json!({"ok": false, "error": format!("map_manager_rpc_error:{e}")});
                    }
                }
                let semantic_removed = self.store.delete_semantic_map(map_id).unwrap_or(false);
                if self.active_map_id == Some(map_id) {
                    self.active_map_id = None;
                    self.active_map_name = None;
                }
                self.log_event(
                    "delete_map",
                    json!({
                        "map_id": map_id,
                        "map_name": found.map_name,
                        "semantic_removed": semantic_removed,
                    }),
                );
                json!({
                    "ok": true,
                    "deleted_map_id": map_id,
                    "deleted_map_name": found.map_name,
                    "semantic_removed": semantic_removed,
                    "snapshot": self.snapshot(),
                })
            }
            "list_objects" => {
                let map_id = req["map_id"].as_u64().unwrap_or(0);
                let query = req["query"].as_str();
                json!({
                    "ok": true,
                    "map_id": map_id,
                    "objects": self.store.list_objects(map_id, query),
                })
            }
            "crop_path" => {
                let map_id = req["map_id"].as_u64().unwrap_or(0);
                let object_id = req["object_id"].as_str().unwrap_or("");
                match self.store.crop_path(map_id, object_id) {
                    Some(p) => json!({"ok": true, "path": p}),
                    None => json!({"ok": false, "error": "object_crop_not_found"}),
                }
            }
            "scan_once" => {
                if self.manual_scan_in_flight {
                    return json!({"ok": true, "queued": false, "note": "scan_already_in_flight"});
                }
                let camera_id = req["camera_id"]
                    .as_str()
                    .unwrap_or("front_center")
                    .to_string();
                let prompt_hint = req["prompt_hint"].as_str().map(str::to_string);
                let head_q = self.current_head_q();
                let robot_pose = self
                    .runtime
                    .as_ref()
                    .and_then(|r| r.slam.mapping_pose.or(r.slam.pose_map));
                let stamp_sec = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_secs_f64())
                    .unwrap_or(0.0);
                if self
                    .scan_tx
                    .try_send(ScanJob {
                        camera_id,
                        prompt_hint,
                        robot_pose,
                        head_q,
                        stamp_sec,
                        from_explore: false,
                    })
                    .is_ok()
                {
                    self.manual_scan_in_flight = true;
                    json!({"ok": true, "queued": true})
                } else {
                    json!({"ok": false, "error": "scan_queue_busy"})
                }
            }
            "mapping_start" => {
                let Ok(r) = serde_json::from_value::<X2MappingStartRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_mapping_start_request"});
                };
                self.explore = None;
                self.semantic.clear();
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::StartMapping {
                        request_id: r.request_id.clone(),
                        autonomous: false,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.state = X2NavState::ManualMapping;
                        self.last_error = None;
                        self.log_event("mapping_start", json!({"request_id": r.request_id}));
                        json!({"ok": true, "snapshot": self.snapshot()})
                    }
                    Err(e) => {
                        self.last_error = Some(e.clone());
                        json!({"ok": false, "error": e})
                    }
                }
            }
            "mapping_stop" => {
                let Ok(r) = serde_json::from_value::<X2MappingStopRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_mapping_stop_request"});
                };
                if !valid_map_name(&r.map_name) {
                    return json!({"ok": false, "error": "invalid_map_name"});
                }
                match self.finish_and_save_map(r.request_id, r.map_name) {
                    Ok(v) => v,
                    Err(e) => {
                        self.last_error = Some(e.clone());
                        json!({"ok": false, "error": e})
                    }
                }
            }
            "explore_start" => {
                let Ok(r) = serde_json::from_value::<X2ExploreStartRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_explore_start_request"});
                };
                if let Err(e) = r.validate() {
                    return json!({"ok": false, "error": e});
                }
                let actual_map_name = self.resolve_unique_map_name(&r.map_name);
                self.semantic.clear();
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::StartMapping {
                        request_id: r.request_id.clone(),
                        autonomous: true,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        let mut tasks = build_initial_tasks(r.fence_bounds_m, r.enable_object_mapping);
                        if let Some(first) = tasks.first_mut() {
                            first.status = ExploreTaskStatus::Running;
                            first.doing = "启动原地 360° 环视…".into();
                        }
                        let start_note = if actual_map_name != r.map_name {
                            format!(
                                "地图名 {} 已存在，自动改存为 {}；启动原地 360° 环视建图",
                                r.map_name, actual_map_name
                            )
                        } else {
                            format!("启动原地 360° 环视建图（{}）", actual_map_name)
                        };
                        self.explore = Some(ExploreSession {
                            map_name: actual_map_name.clone(),
                            started: Instant::now(),
                            max_duration_s: r.max_duration_s,
                            min_battery_pct: r.min_battery_pct,
                            enable_object_mapping: r.enable_object_mapping,
                            grid: ExploreGrid::new(r.fence_bounds_m),
                            initial_spin_done: false,
                            spin_started: Instant::now(),
                            spin_accum_rad: 0.0,
                            spin_last_yaw: None,
                            spin_last_scan_rad: -10.0,
                            max_dist_from_origin_m: 0.0,
                            current_target: None,
                            current_path: Vec::new(),
                            target_assigned_at: Instant::now(),
                            last_sample_pose: None,
                            last_sample_at: Instant::now() - Duration::from_secs(30),
                            scan_in_flight: false,
                            visited_stations: 0,
                            frontier_seq: 0,
                            returning_to_origin: false,
                            current_task_id: Some("init_spin_360".into()),
                            tasks,
                            last_event: Some(start_note),
                        });
                        self.state = X2NavState::AutoExploring;
                        self.last_error = None;
                        self.save_checkpoint_disk();
                        self.log_event(
                            "explore_start",
                            json!({
                                "request_id": r.request_id,
                                "requested_map_name": r.map_name,
                                "map_name": actual_map_name,
                                "fence_bounds_m": r.fence_bounds_m,
                            }),
                        );
                        json!({"ok": true, "map_name": actual_map_name, "snapshot": self.snapshot()})
                    }
                    Err(e) => {
                        self.last_error = Some(e.clone());
                        json!({"ok": false, "error": e})
                    }
                }
            }
            "explore_resume" => {
                let Ok(r) = serde_json::from_value::<X2ExploreResumeRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_explore_resume_request"});
                };
                self.resume_explore_from_task(r)
            }
            "explore_stop" => {
                let save = req["save_map"].as_bool().unwrap_or(false);
                let map_name = self.explore.as_ref().map(|e| e.map_name.clone());
                if save {
                    if let Some(name) = map_name {
                        return match self.finish_and_save_map("explore-stop-save".into(), name) {
                            Ok(v) => v,
                            Err(e) => json!({"ok": false, "error": e}),
                        };
                    }
                }
                if let Some(ex) = self.explore.as_mut() {
                    if let Some(cid) = ex.current_task_id.clone() {
                        ex.set_task_state(&cid, ExploreTaskStatus::Paused, "操作员已中止/暂停，可随时从此任务恢复", 0);
                    }
                    ex.last_event = Some("探索已暂停，检查点已保留，可选择任意任务恢复".into());
                }
                self.save_checkpoint_disk();
                self.explore = None;
                let _ = runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::StopAndStand {
                        request_id: "explore-stop".into(),
                        reason: Some("operator_explore_stop".into()),
                    },
                );
                self.state = X2NavState::NavIdle;
                self.log_event("explore_stop", json!({"save_map": save}));
                json!({"ok": true, "snapshot": self.snapshot()})
            }
            "relocalize" => {
                let Ok(r) = serde_json::from_value::<X2RelocalizeRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_relocalize_request"});
                };
                if let Err(e) = r.validate() {
                    return json!({"ok": false, "error": e});
                }
                let pixel_pose = if r.use_origin {
                    let vdir = self.store.vendor_map_dir(r.map_id);
                    let tf = parse_grid_map_transform(&vdir);
                    match tf {
                        Some(tr) => MapPixelPose {
                            u: tr.origin_u,
                            v: tr.origin_v,
                            yaw_rad: r.pixel_pose.map(|p| p.yaw_rad).unwrap_or(0.0),
                        },
                        None => MapPixelPose {
                            u: 0.0,
                            v: 0.0,
                            yaw_rad: 0.0,
                        },
                    }
                } else {
                    r.pixel_pose.unwrap()
                };
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::Relocalize {
                        request_id: r.request_id.clone(),
                        map_id: r.map_id,
                        pixel_pose,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.active_map_id = Some(r.map_id);
                        self.state = X2NavState::Relocalizing;
                        self.last_error = None;
                        self.log_event(
                            "relocalize",
                            json!({"map_id": r.map_id, "pixel_pose": pixel_pose}),
                        );
                        json!({"ok": true, "snapshot": self.snapshot()})
                    }
                    Err(e) => {
                        self.last_error = Some(e.clone());
                        json!({"ok": false, "error": e})
                    }
                }
            }
            "navigate" => {
                let Ok(r) = serde_json::from_value::<X2NavigateRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_navigate_request"});
                };
                if let Err(e) = r.validate() {
                    return json!({"ok": false, "error": e});
                }
                let task_id = self.alloc_task_id();
                let target = MapWorldPose {
                    x_m: r.x_m,
                    y_m: r.y_m,
                    z_m: 0.0,
                    yaw_rad: r.yaw_rad,
                };
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::PncStart {
                        request_id: r.request_id.clone(),
                        task_id,
                        map_id: r.map_id,
                        target,
                        radius_m: r.radius_m,
                        max_forward_speed: r.max_speed_m_s as f32,
                        pnc_mode: r.pnc_mode,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.active_map_id = Some(r.map_id);
                        self.state = X2NavState::Navigating;
                        self.last_error = None;
                        self.log_event(
                            "navigate_start",
                            json!({"task_id": task_id, "map_id": r.map_id, "target": target}),
                        );
                        json!({"ok": true, "task_id": task_id, "snapshot": self.snapshot()})
                    }
                    Err(e) => {
                        self.last_error = Some(e.clone());
                        json!({"ok": false, "error": e})
                    }
                }
            }
            "navigate_object" => {
                let Ok(r) =
                    serde_json::from_value::<X2NavigateObjectRequest>(req["request"].clone())
                else {
                    return json!({"ok": false, "error": "invalid_navigate_object_request"});
                };
                if let Err(e) = r.validate() {
                    return json!({"ok": false, "error": e});
                }
                let objs = self.store.list_objects(r.map_id, r.query.as_deref());
                let matched = if let Some(oid) = r.object_id.as_deref() {
                    objs.into_iter().find(|o| o.object_id == oid)
                } else {
                    objs.into_iter().next()
                };
                let Some(obj) = matched else {
                    return json!({"ok": false, "error": "semantic_object_not_found"});
                };
                let target = obj.approach_pose.unwrap_or(obj.pos_map);
                let task_id = self.alloc_task_id();
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::PncStart {
                        request_id: r.request_id.clone(),
                        task_id,
                        map_id: r.map_id,
                        target,
                        radius_m: r.radius_m,
                        max_forward_speed: r.max_speed_m_s as f32,
                        pnc_mode: PNC_MODE_NORMAL,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.active_map_id = Some(r.map_id);
                        self.state = X2NavState::Navigating;
                        self.last_error = None;
                        self.log_event(
                            "navigate_object_start",
                            json!({
                                "task_id": task_id,
                                "map_id": r.map_id,
                                "object_id": obj.object_id,
                                "label": obj.label,
                                "target": target,
                            }),
                        );
                        json!({
                            "ok": true,
                            "task_id": task_id,
                            "object": obj,
                            "target": target,
                            "snapshot": self.snapshot(),
                        })
                    }
                    Err(e) => {
                        self.last_error = Some(e.clone());
                        json!({"ok": false, "error": e})
                    }
                }
            }
            "nav_pause" => {
                let req_id = req["request_id"].as_str().unwrap_or("nav-pause").to_string();
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::PncPause {
                        request_id: req_id,
                        task_id: 0,
                        map_id: 0,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.state = X2NavState::NavPaused;
                        self.log_event("nav_pause", json!({}));
                        json!({"ok": true, "snapshot": self.snapshot()})
                    }
                    Err(e) => json!({"ok": false, "error": e}),
                }
            }
            "nav_resume" => {
                let req_id = req["request_id"]
                    .as_str()
                    .unwrap_or("nav-resume")
                    .to_string();
                match runtime_command(
                    &self.cfg.runtime_socket,
                    &X2Command::Nav(X2RuntimeNavCommand::PncResume {
                        request_id: req_id,
                        task_id: 0,
                        map_id: 0,
                    }),
                ) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.state = X2NavState::Navigating;
                        self.log_event("nav_resume", json!({}));
                        json!({"ok": true, "snapshot": self.snapshot()})
                    }
                    Err(e) => json!({"ok": false, "error": e}),
                }
            }
            "nav_stop" | "urgent_stop" => {
                let req_id = req["request_id"].as_str().unwrap_or("nav-stop").to_string();
                let was_exploring = self.explore.is_some();
                if let Some(ex) = self.explore.as_mut() {
                    if let Some(cid) = ex.current_task_id.clone() {
                        ex.set_task_state(&cid, ExploreTaskStatus::Paused, "急停中断，已保存检查点可恢复", 0);
                    }
                    ex.last_event = Some("急停中断，已保留任务检查点".into());
                    self.save_checkpoint_disk();
                }
                self.explore = None;
                let cmd = if kind == "urgent_stop" || was_exploring {
                    X2Command::StopAndStand {
                        request_id: req_id,
                        reason: Some("navi_urgent_stop".into()),
                    }
                } else {
                    X2Command::Nav(X2RuntimeNavCommand::PncStop {
                        request_id: req_id,
                        task_id: None,
                        map_id: None,
                    })
                };
                match runtime_command(&self.cfg.runtime_socket, &cmd) {
                    Ok(rt) => {
                        self.runtime = Some(rt);
                        self.state = if self
                            .runtime
                            .as_ref()
                            .is_some_and(|r| r.slam.slam_state == SLAM_STATE_LOCALIZATION)
                        {
                            X2NavState::Localized
                        } else {
                            X2NavState::NavIdle
                        };
                        self.log_event(kind, json!({"was_exploring": was_exploring}));
                        json!({"ok": true, "snapshot": self.snapshot()})
                    }
                    Err(e) => json!({"ok": false, "error": e}),
                }
            }
            _ => json!({"ok": false, "error": format!("unknown_navi_ipc_kind:{kind}")}),
        }
    }
}

/// Runs completely OUTSIDE `Mutex<NaviState>`: pulls RGB frame -> calls `yolo-runner` -> calls `visual-runner`.
fn execute_scan_job_unlocked(cfg: &NaviCoreConfig, job: &ScanJob) -> Result<ScanJobOutput, String> {
    let cam = &job.camera_id;
    // Fetch higher-res 1280px JPEG for async background VLM detection so small tabletop/box-top
    // objects (e.g. fruits, cups, tools) stay sharp without adding any latency to live MJPEG/SSE streams.
    let jpeg = http_get_bytes(
        &cfg.media_url,
        &format!("/v1/x2/vision/{cam}/frame.jpg?width=1280"),
        1500,
    )?;
    let (img_w, img_h) = jpeg_dimensions(&jpeg).unwrap_or((1280, 720));
    let b64 = B64.encode(&jpeg);
    let req_id = format!("scan-{}", now_mono_ms());

    let yolo_req = YoloDetectRequest {
        request_id: req_id.clone(),
        camera_id: cam.clone(),
        image_jpeg_b64: b64,
        prompt_hint: job.prompt_hint.clone(),
    };
    let yolo_reply = ipc_call(
        &cfg.yolo_socket,
        &json!({"kind": "detect", "request": yolo_req}),
        25_000,
    )?;
    let yolo_resp = serde_json::from_value::<YoloDetectResponse>(yolo_reply["response"].clone())
        .map_err(|e| format!("yolo_resp_decode:{e}"))?;
    if !yolo_resp.ok {
        return Err(yolo_resp
            .error
            .unwrap_or_else(|| "yolo_detect_failed".into()));
    }
    if yolo_resp.detections.is_empty() {
        return Ok(ScanJobOutput {
            jpeg,
            overlay: LatestPerceptionOverlay {
                stamp_ms: now_mono_ms(),
                camera_id: cam.clone(),
                yolo_backend: yolo_resp.backend,
                yolo_infer_ms: yolo_resp.infer_ms,
                visual_infer_ms: 0.0,
                image_width: img_w,
                image_height: img_h,
                objects: Vec::new(),
                error: None,
            },
        });
    }

    let vis_req = VisualProjectRequest {
        request_id: req_id,
        camera_id: cam.clone(),
        head_q: job.head_q,
        detections: yolo_resp.detections,
        image_width: Some(img_w),
        image_height: Some(img_h),
    };
    let vis_reply = ipc_call(
        &cfg.visual_socket,
        &json!({"kind": "project_3d", "request": vis_req}),
        3000,
    )?;
    let vis_resp = serde_json::from_value::<VisualProjectResponse>(vis_reply["response"].clone())
        .map_err(|e| format!("visual_resp_decode:{e}"))?;
    if !vis_resp.ok {
        return Err(vis_resp
            .error
            .unwrap_or_else(|| "visual_project_failed".into()));
    }
    Ok(ScanJobOutput {
        jpeg,
        overlay: LatestPerceptionOverlay {
            stamp_ms: now_mono_ms(),
            camera_id: cam.clone(),
            yolo_backend: yolo_resp.backend,
            yolo_infer_ms: yolo_resp.infer_ms,
            visual_infer_ms: vis_resp.infer_ms,
            image_width: img_w,
            image_height: img_h,
            objects: vis_resp.objects,
            error: None,
        },
    })
}

fn poll_external_services_unlocked(
    cfg: &NaviCoreConfig,
) -> (
    Result<X2RuntimeSnapshot, String>,
    Result<VisualServiceStatus, String>,
    Result<YoloServiceStatus, String>,
) {
    let rt_res = runtime_snapshot(&cfg.runtime_socket);
    let vis_res = match ipc_call(&cfg.visual_socket, &json!({"kind": "status"}), 250) {
        Ok(v) if v["ok"] == true => serde_json::from_value::<VisualServiceStatus>(v["status"].clone())
            .map_err(|e| e.to_string()),
        Ok(v) => Err(v["error"]
            .as_str()
            .unwrap_or("visual_status_err")
            .to_string()),
        Err(e) => Err(e),
    };
    let yolo_res = match ipc_call(&cfg.yolo_socket, &json!({"kind": "status"}), 250) {
        Ok(v) if v["ok"] == true => serde_json::from_value::<YoloServiceStatus>(v["status"].clone())
            .map_err(|e| e.to_string()),
        Ok(v) => Err(v["error"]
            .as_str()
            .unwrap_or("yolo_status_err")
            .to_string()),
        Err(e) => Err(e),
    };
    (rt_res, vis_res, yolo_res)
}

pub fn run(cfg: NaviCoreConfig) -> Result<(), String> {
    cfg.validate()?;
    if let Some(parent) = cfg.socket.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let _ = fs::remove_file(&cfg.socket);
    let listener = UnixListener::bind(&cfg.socket)
        .map_err(|e| format!("navi_core_bind({}): {e}", cfg.socket.display()))?;
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("navi_core_nonblocking: {e}"))?;

    let (scan_tx, scan_rx) = mpsc::sync_channel::<ScanJob>(2);
    let state = Arc::new(Mutex::new(NaviState::new(cfg.clone(), scan_tx)));
    let hot_snap = Arc::new(RwLock::new(state.lock().unwrap().snapshot()));
    let stop = Arc::new(AtomicBool::new(false));

    // Dedicated async semantic-scan worker thread
    {
        let cfg_s = cfg.clone();
        let st_s = Arc::clone(&state);
        let snap_s = Arc::clone(&hot_snap);
        let _ = thread::Builder::new()
            .name("navi-semantic-scan".into())
            .spawn(move || {
                while let Ok(job) = scan_rx.recv() {
                    let res = execute_scan_job_unlocked(&cfg_s, &job);
                    let updated_snap = {
                        let mut st = st_s.lock().unwrap();
                        let now_ms = now_mono_ms();
                        if !job.from_explore {
                            st.manual_scan_in_flight = false;
                        }
                        match res {
                            Ok(out) => {
                                let n_new = out.overlay.objects.len();
                                if let Some(pose) = job.robot_pose {
                                    if !out.overlay.objects.is_empty() && job.from_explore {
                                        st.semantic.ingest_projected(
                                            job.stamp_sec,
                                            &job.camera_id,
                                            pose,
                                            &out.overlay.objects,
                                            Some(&out.jpeg),
                                            now_ms,
                                        );
                                    }
                                }
                                st.latest_perception = Some(out.overlay);
                                let total = st.semantic.objects.len();
                                if job.from_explore {
                                    if let Some(ex) = st.explore.as_mut() {
                                        if let Some(pose) = job.robot_pose {
                                            ex.grid.mark_visual_fov(pose, job.head_q[0], 1.35, 3.8);
                                        }
                                        ex.visited_stations += 1;
                                        ex.scan_in_flight = false;
                                        ex.last_event = Some(format!(
                                            "识物完成(站点={}, 本帧={}, 累计={})",
                                            ex.visited_stations, n_new, total
                                        ));
                                    }
                                }
                                st.log_event(
                                    "semantic_station_sampled",
                                    json!({
                                        "from_explore": job.from_explore,
                                        "new_detections": n_new,
                                        "total_objects": total,
                                    }),
                                );
                            }
                            Err(e) => {
                                st.latest_perception = Some(LatestPerceptionOverlay {
                                    stamp_ms: now_ms,
                                    camera_id: job.camera_id.clone(),
                                    yolo_backend: st.yolo_status.backend.clone(),
                                    yolo_infer_ms: 0.0,
                                    visual_infer_ms: 0.0,
                                    image_width: 640,
                                    image_height: 480,
                                    objects: Vec::new(),
                                    error: Some(e.clone()),
                                });
                                if job.from_explore {
                                    if let Some(ex) = st.explore.as_mut() {
                                        if let Some(pose) = job.robot_pose {
                                            ex.grid.mark_visual_fov(pose, job.head_q[0], 1.35, 3.8);
                                        }
                                        ex.visited_stations += 1;
                                        ex.scan_in_flight = false;
                                        ex.last_event = Some(format!("识物异常:{e}"));
                                    }
                                }
                                st.log_event("semantic_station_error", json!({"error": e}));
                            }
                        }
                        st.snapshot()
                    };
                    if let Ok(mut w) = snap_s.write() {
                        *w = updated_snap;
                    }
                }
            });
    }

    // Background 5 Hz poll + autonomous exploration worker
    {
        let cfg_w = cfg.clone();
        let st_w = Arc::clone(&state);
        let snap_w = Arc::clone(&hot_snap);
        let stop_w = Arc::clone(&stop);
        let _ = thread::Builder::new()
            .name("navi-core-tick".into())
            .spawn(move || {
                while !stop_w.load(Ordering::Acquire) {
                    let (rt_res, vis_res, yolo_res) = poll_external_services_unlocked(&cfg_w);
                    let is_exploring = {
                        let mut st = st_w.lock().unwrap();
                        st.apply_polled_status(rt_res, vis_res, yolo_res);
                        st.explore.is_some()
                    };
                    let bev = if is_exploring {
                        fetch_bev_sample(&cfg_w.media_url)
                    } else {
                        None
                    };
                    let action = {
                        let mut st = st_w.lock().unwrap();
                        let act = st.compute_explore_step(bev);
                        let snap = st.snapshot();
                        if let Ok(mut w) = snap_w.write() {
                            *w = snap;
                        }
                        act
                    };

                    match action {
                        ExploreTickAction::None => {}
                        ExploreTickAction::SendVel { vx, vy, wz } => {
                            let res = runtime_command(
                                &cfg_w.runtime_socket,
                                &X2Command::Locomotion(X2LocomotionRequest {
                                    request_id: format!("explore-{}", now_mono_ms()),
                                    vx_m_s: vx,
                                    vy_m_s: vy,
                                    wz_rad_s: wz,
                                    ttl_ms: 350,
                                }),
                            );
                            if let Err(err) = res {
                                let mut st = st_w.lock().unwrap();
                                st.last_error = Some(format!("explore_vel_rejected:{err}"));
                                if let Some(ex) = st.explore.as_mut() {
                                    let msg = format!("底盘拒收速度: {err}");
                                    ex.last_event = Some(msg.clone());
                                    if let Some(cid) = ex.current_task_id.clone() {
                                        ex.set_task_state(&cid, ExploreTaskStatus::Failed, msg, 0);
                                    }
                                }
                                let snap = st.snapshot();
                                if let Ok(mut w) = snap_w.write() {
                                    *w = snap;
                                }
                            }
                        }
                        ExploreTickAction::AbortSafety => {
                            let _ = runtime_command(
                                &cfg_w.runtime_socket,
                                &X2Command::StopAndStand {
                                    request_id: "explore-safety-stop".into(),
                                    reason: Some("safety_gate".into()),
                                },
                            );
                        }
                        ExploreTickAction::FinishAndSave { map_name } => {
                            let mut st = st_w.lock().unwrap();
                            let _ = st.finish_and_save_map("explore-auto-save".into(), map_name);
                            let snap = st.snapshot();
                            if let Ok(mut w) = snap_w.write() {
                                *w = snap;
                            }
                        }
                    }

                    thread::sleep(Duration::from_millis(200));
                }
            });
    }

    eprintln!(
        "navi-core listening on ipc={} runtime={} visual={} yolo={}",
        cfg.socket.display(),
        cfg.runtime_socket.display(),
        cfg.visual_socket.display(),
        cfg.yolo_socket.display()
    );

    while !stop.load(Ordering::Acquire) {
        match listener.accept() {
            Ok((mut stream, _)) => {
                let _ = stream.set_nonblocking(false);
                let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
                let _ = stream.set_write_timeout(Some(Duration::from_secs(30)));
                if let Ok(req) = read_frame::<Value>(&mut stream) {
                    let kind = req["kind"].as_str().unwrap_or("");
                    let reply = if kind == "snapshot" || kind == "health" {
                        let snap = hot_snap.read().unwrap().clone();
                        json!({"ok": true, "snapshot": snap})
                    } else {
                        let mut st = state.lock().unwrap();
                        let r = st.handle_request(req);
                        let snap = st.snapshot();
                        if let Ok(mut w) = hot_snap.write() {
                            *w = snap;
                        }
                        r
                    };
                    let _ = write_frame(&mut stream, &reply);
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(10));
            }
            Err(_) => {
                thread::sleep(Duration::from_millis(25));
            }
        }
    }
    let _ = fs::remove_file(&cfg.socket);
    Ok(())
}

/// Official `map_manager` rejects `StopMapping` when a map with the same `map_name` already exists,
/// causing `FinalizeStopMapping` to discard the newly built map (`save_map: false`).
/// Automatically increment trailing `_<n>` (or append `_2`) until the name is unused.
fn pick_unique_map_name(requested: &str, existing: &HashSet<String>) -> String {
    if !existing.contains(requested) {
        return requested.to_string();
    }
    let (base, start_idx) = match requested.rsplit_once('_') {
        Some((prefix, suffix))
            if !prefix.is_empty() && !suffix.is_empty() && suffix.chars().all(|c| c.is_ascii_digit()) =>
        {
            let parsed = suffix.parse::<u64>().unwrap_or(1);
            (prefix, parsed.saturating_add(1))
        }
        _ => (requested, 2),
    };
    for idx in start_idx..start_idx.saturating_add(500) {
        let cand = format!("{base}_{idx}");
        if !existing.contains(&cand) && valid_map_name(&cand) {
            return cand;
        }
    }
    let ts = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("{base}_{ts}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unique_map_name_avoids_map_manager_duplicate_rejection() {
        let mut existing = HashSet::new();
        assert_eq!(pick_unique_map_name("room_map_1", &existing), "room_map_1");

        existing.insert("room_map_1".to_string());
        assert_eq!(pick_unique_map_name("room_map_1", &existing), "room_map_2");

        existing.insert("room_map_2".to_string());
        assert_eq!(pick_unique_map_name("room_map_1", &existing), "room_map_3");

        existing.insert("office".to_string());
        assert_eq!(pick_unique_map_name("office", &existing), "office_2");
    }
}

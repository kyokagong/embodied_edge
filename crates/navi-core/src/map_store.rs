//! Read-only reader for AgiBot AimDK `/agibot/data/var/MapManagerModule/`
//! and read/write SQLite store for 3D semantic objects under
//! `/home/agi/embodied_edge/data/semantic_maps/<map_id>/`.
//!
//! Uses `libc::dlopen("libsqlite3.so.0")` so zero extra Cargo crates are required and
//! ARM64 cross-compilation works cleanly without SQLite target headers.
use edge_core::x2_nav::{
    GridMapTransform, MapDetail, MapSummary, MapWorldPose, SemanticObjectRecord,
};
use flate2::read::ZlibDecoder;
use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_int, c_void, CStr, CString},
    fs,
    io::Read,
    path::{Path, PathBuf},
    sync::OnceLock,
};

// ---------------- Minimal dynamic libsqlite3.so.0 FFI ----------------

const SQLITE_OK: c_int = 0;
const SQLITE_ROW: c_int = 100;
const SQLITE_OPEN_READONLY: c_int = 0x0000_0001;
const SQLITE_OPEN_READWRITE: c_int = 0x0000_0002;
const SQLITE_OPEN_CREATE: c_int = 0x0000_0004;

type FnOpenV2 = unsafe extern "C" fn(*const c_char, *mut *mut c_void, c_int, *const c_char) -> c_int;
type FnCloseV2 = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnExec = unsafe extern "C" fn(
    *mut c_void,
    *const c_char,
    *const c_void,
    *mut c_void,
    *mut *mut c_char,
) -> c_int;
type FnFree = unsafe extern "C" fn(*mut c_void);
type FnPrepareV2 = unsafe extern "C" fn(
    *mut c_void,
    *const c_char,
    c_int,
    *mut *mut c_void,
    *mut *const c_char,
) -> c_int;
type FnStep = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnFinalize = unsafe extern "C" fn(*mut c_void) -> c_int;
type FnBindText = unsafe extern "C" fn(*mut c_void, c_int, *const c_char, c_int, isize) -> c_int;
type FnBindInt64 = unsafe extern "C" fn(*mut c_void, c_int, i64) -> c_int;
type FnBindDouble = unsafe extern "C" fn(*mut c_void, c_int, f64) -> c_int;
type FnColText = unsafe extern "C" fn(*mut c_void, c_int) -> *const u8;
type FnColInt64 = unsafe extern "C" fn(*mut c_void, c_int) -> i64;
type FnColDouble = unsafe extern "C" fn(*mut c_void, c_int) -> f64;
type FnErrmsg = unsafe extern "C" fn(*mut c_void) -> *const c_char;

struct SqliteLib {
    open_v2: FnOpenV2,
    close_v2: FnCloseV2,
    exec: FnExec,
    free: FnFree,
    prepare_v2: FnPrepareV2,
    step: FnStep,
    finalize: FnFinalize,
    bind_text: FnBindText,
    bind_int64: FnBindInt64,
    bind_double: FnBindDouble,
    col_text: FnColText,
    col_int64: FnColInt64,
    col_double: FnColDouble,
    errmsg: FnErrmsg,
}

unsafe impl Sync for SqliteLib {}
unsafe impl Send for SqliteLib {}

fn sqlite_lib() -> Result<&'static SqliteLib, String> {
    static LIB: OnceLock<Result<SqliteLib, String>> = OnceLock::new();
    LIB.get_or_init(|| unsafe {
        let mut handle = std::ptr::null_mut();
        for name in ["libsqlite3.so.0", "libsqlite3.so"] {
            let cn = CString::new(name).unwrap();
            let h = libc::dlopen(cn.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL);
            if !h.is_null() {
                handle = h;
                break;
            }
        }
        if handle.is_null() {
            return Err("libsqlite3_not_found".into());
        }
        unsafe fn sym<T>(h: *mut c_void, name: &str) -> Result<T, String> {
            let cn = CString::new(name).unwrap();
            let p = libc::dlsym(h, cn.as_ptr());
            if p.is_null() {
                return Err(format!("sqlite_dlsym_missing:{name}"));
            }
            Ok(std::mem::transmute_copy(&p))
        }
        Ok(SqliteLib {
            open_v2: sym(handle, "sqlite3_open_v2")?,
            close_v2: sym(handle, "sqlite3_close_v2")?,
            exec: sym(handle, "sqlite3_exec")?,
            free: sym(handle, "sqlite3_free")?,
            prepare_v2: sym(handle, "sqlite3_prepare_v2")?,
            step: sym(handle, "sqlite3_step")?,
            finalize: sym(handle, "sqlite3_finalize")?,
            bind_text: sym(handle, "sqlite3_bind_text")?,
            bind_int64: sym(handle, "sqlite3_bind_int64")?,
            bind_double: sym(handle, "sqlite3_bind_double")?,
            col_text: sym(handle, "sqlite3_column_text")?,
            col_int64: sym(handle, "sqlite3_column_int64")?,
            col_double: sym(handle, "sqlite3_column_double")?,
            errmsg: sym(handle, "sqlite3_errmsg")?,
        })
    })
    .as_ref()
    .map_err(|e| e.clone())
}

struct SqliteDb {
    lib: &'static SqliteLib,
    ptr: *mut c_void,
}

impl Drop for SqliteDb {
    fn drop(&mut self) {
        if !self.ptr.is_null() {
            unsafe {
                (self.lib.close_v2)(self.ptr);
            }
        }
    }
}

impl SqliteDb {
    fn open(path: &Path, readonly: bool) -> Result<Self, String> {
        let lib = sqlite_lib()?;
        let c_path = CString::new(path.to_string_lossy().as_bytes())
            .map_err(|_| "invalid_sqlite_path".to_string())?;
        let flags = if readonly {
            SQLITE_OPEN_READONLY
        } else {
            SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE
        };
        let mut ptr = std::ptr::null_mut();
        let rc = unsafe { (lib.open_v2)(c_path.as_ptr(), &mut ptr, flags, std::ptr::null()) };
        if rc != SQLITE_OK || ptr.is_null() {
            let msg = if !ptr.is_null() {
                let s = unsafe { CStr::from_ptr((lib.errmsg)(ptr)).to_string_lossy().into_owned() };
                unsafe { (lib.close_v2)(ptr) };
                s
            } else {
                format!("rc={rc}")
            };
            return Err(format!("sqlite_open({}): {msg}", path.display()));
        }
        Ok(Self { lib, ptr })
    }

    fn exec(&self, sql: &str) -> Result<(), String> {
        let c_sql = CString::new(sql).map_err(|_| "sql_nul".to_string())?;
        let mut errmsg: *mut c_char = std::ptr::null_mut();
        let rc = unsafe {
            (self.lib.exec)(
                self.ptr,
                c_sql.as_ptr(),
                std::ptr::null(),
                std::ptr::null_mut(),
                &mut errmsg,
            )
        };
        if rc != SQLITE_OK {
            let msg = if !errmsg.is_null() {
                let s = unsafe { CStr::from_ptr(errmsg).to_string_lossy().into_owned() };
                unsafe { (self.lib.free)(errmsg as *mut c_void) };
                s
            } else {
                format!("rc={rc}")
            };
            return Err(format!("sqlite_exec: {msg}"));
        }
        Ok(())
    }

    fn col_str(&self, stmt: *mut c_void, col: c_int) -> String {
        let p = unsafe { (self.lib.col_text)(stmt, col) };
        if p.is_null() {
            String::new()
        } else {
            unsafe { CStr::from_ptr(p as *const c_char).to_string_lossy().into_owned() }
        }
    }
}

// ---------------- Vendor MapManagerModule Parser ----------------

#[derive(Clone, Debug)]
pub struct TumPoseSample {
    pub stamp_sec: f64,
    pub pose: MapWorldPose,
}

#[derive(Clone, Debug)]
pub struct OccupancyPng {
    pub width: u32,
    pub height: u32,
    pub gray: Vec<u8>,
}

impl OccupancyPng {
    /// Returns true if pixel `(u, v)` is free navigable space (light pixel >= 210 in AimDK occupancy PNG).
    pub fn is_free(&self, u: i32, v: i32) -> bool {
        if u < 0 || v < 0 || (u as u32) >= self.width || (v as u32) >= self.height {
            return false;
        }
        self.gray[(v as u32 * self.width + u as u32) as usize] >= 210
    }
}

/// Parse `grid_map_info.txt` + optional `occupancy_map.yaml` resolution cross-check.
pub fn parse_grid_map_transform(map_dir: &Path) -> Option<GridMapTransform> {
    let info_path = map_dir.join("grid_map_info.txt");
    let raw = fs::read_to_string(&info_path).ok()?;
    let lines: Vec<&str> = raw
        .lines()
        .map(|l| l.trim())
        .filter(|l| !l.is_empty())
        .collect();
    if lines.len() < 3 {
        return None;
    }
    let ppm: f64 = lines[0].parse().ok()?;
    let origin_parts: Vec<f64> = lines[1]
        .split_whitespace()
        .filter_map(|s| s.parse().ok())
        .collect();
    let size_parts: Vec<u32> = lines[2]
        .split_whitespace()
        .filter_map(|s| s.parse().ok())
        .collect();
    if origin_parts.len() < 2 || size_parts.len() < 2 {
        return None;
    }
    let mut tf = GridMapTransform::from_ppm(
        ppm,
        origin_parts[0],
        origin_parts[1],
        size_parts[0],
        size_parts[1],
    )
    .ok()?;

    // Cross-validate against occupancy_map.yaml if present
    if let Ok(yaml_raw) = fs::read_to_string(map_dir.join("occupancy_map.yaml")) {
        for line in yaml_raw.lines() {
            if let Some(rest) = line.trim().strip_prefix("resolution:") {
                if let Ok(res) = rest.trim().parse::<f64>() {
                    if res > 0.0 {
                        tf.meters_per_pixel = res;
                        if tf.validate().is_err() {
                            return None;
                        }
                    }
                }
            }
        }
    }
    Some(tf)
}

/// Parse 10 Hz TUM `frame_poses.txt` (`timestamp_sec tx ty tz qx qy qz qw`).
pub fn load_tum_frame_poses(path: &Path) -> Vec<TumPoseSample> {
    let Ok(raw) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let nums: Vec<f64> = trimmed
            .split_whitespace()
            .filter_map(|s| s.parse::<f64>().ok())
            .collect();
        if nums.len() >= 8 {
            let (qx, qy, qz, qw) = (nums[4], nums[5], nums[6], nums[7]);
            let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
            out.push(TumPoseSample {
                stamp_sec: nums[0],
                pose: MapWorldPose {
                    x_m: nums[1],
                    y_m: nums[2],
                    z_m: nums[3],
                    yaw_rad: yaw,
                },
            });
        }
    }
    out.sort_by(|a, b| a.stamp_sec.total_cmp(&b.stamp_sec));
    out
}

/// Linearly interpolate robot `map` pose from TUM trajectory at `stamp_sec`.
pub fn interpolate_tum_pose(samples: &[TumPoseSample], stamp_sec: f64) -> Option<MapWorldPose> {
    if samples.is_empty() {
        return None;
    }
    if stamp_sec <= samples[0].stamp_sec {
        return Some(samples[0].pose);
    }
    let last = samples.last().unwrap();
    if stamp_sec >= last.stamp_sec {
        return Some(last.pose);
    }
    let idx = samples.partition_point(|s| s.stamp_sec < stamp_sec);
    let a = &samples[idx.saturating_sub(1)];
    let b = &samples[idx.min(samples.len() - 1)];
    let dt = (b.stamp_sec - a.stamp_sec).max(1e-6);
    let t = ((stamp_sec - a.stamp_sec) / dt).clamp(0.0, 1.0);
    let mut dyaw = b.pose.yaw_rad - a.pose.yaw_rad;
    while dyaw > std::f64::consts::PI {
        dyaw -= std::f64::consts::TAU;
    }
    while dyaw < -std::f64::consts::PI {
        dyaw += std::f64::consts::TAU;
    }
    Some(MapWorldPose {
        x_m: a.pose.x_m + (b.pose.x_m - a.pose.x_m) * t,
        y_m: a.pose.y_m + (b.pose.y_m - a.pose.y_m) * t,
        z_m: a.pose.z_m + (b.pose.z_m - a.pose.z_m) * t,
        yaw_rad: a.pose.yaw_rad + dyaw * t,
    })
}

/// Minimal pure-Rust PNG decoder for 8-bit grayscale/RGB/RGBA `occupancy_map.png`.
pub fn load_occupancy_png(path: &Path) -> Option<OccupancyPng> {
    let data = fs::read(path).ok()?;
    if data.len() < 33 || &data[0..8] != b"\x89PNG\r\n\x1a\n" {
        return None;
    }
    let mut pos = 8usize;
    let mut width = 0u32;
    let mut height = 0u32;
    let mut bit_depth = 0u8;
    let mut color_type = 0u8;
    let mut idat = Vec::new();
    while pos + 12 <= data.len() {
        let len = u32::from_be_bytes(data[pos..pos + 4].try_into().ok()?) as usize;
        let ctype = &data[pos + 4..pos + 8];
        let payload_start = pos + 8;
        let payload_end = payload_start.checked_add(len)?;
        if payload_end + 4 > data.len() {
            break;
        }
        let payload = &data[payload_start..payload_end];
        if ctype == b"IHDR" && payload.len() >= 13 {
            width = u32::from_be_bytes(payload[0..4].try_into().ok()?);
            height = u32::from_be_bytes(payload[4..8].try_into().ok()?);
            bit_depth = payload[8];
            color_type = payload[9];
        } else if ctype == b"IDAT" {
            idat.extend_from_slice(payload);
        } else if ctype == b"IEND" {
            break;
        }
        pos = payload_end + 4;
    }
    if width == 0 || height == 0 || bit_depth != 8 {
        return None;
    }
    let bpp: usize = match color_type {
        0 => 1, // Grayscale
        2 => 3, // RGB
        4 => 2, // Grayscale + Alpha
        6 => 4, // RGBA
        _ => return None,
    };
    let mut dec = ZlibDecoder::new(idat.as_slice());
    let mut raw = Vec::new();
    dec.read_to_end(&mut raw).ok()?;
    let stride = (width as usize) * bpp;
    if raw.len() < (height as usize) * (stride + 1) {
        return None;
    }
    let mut prev = vec![0u8; stride];
    let mut cur = vec![0u8; stride];
    let mut gray = Vec::with_capacity((width as usize) * (height as usize));
    for y in 0..height as usize {
        let row_start = y * (stride + 1);
        let filter = raw[row_start];
        let src = &raw[row_start + 1..row_start + 1 + stride];
        for i in 0..stride {
            let a = if i >= bpp { cur[i - bpp] } else { 0 };
            let b = prev[i];
            let c = if i >= bpp { prev[i - bpp] } else { 0 };
            let val = match filter {
                0 => src[i],
                1 => src[i].wrapping_add(a),
                2 => src[i].wrapping_add(b),
                3 => src[i].wrapping_add(((a as u16 + b as u16) / 2) as u8),
                4 => {
                    let p = a as i32 + b as i32 - c as i32;
                    let pa = (p - a as i32).abs();
                    let pb = (p - b as i32).abs();
                    let pc = (p - c as i32).abs();
                    let pr = if pa <= pb && pa <= pc {
                        a
                    } else if pb <= pc {
                        b
                    } else {
                        c
                    };
                    src[i].wrapping_add(pr)
                }
                _ => return None,
            };
            cur[i] = val;
        }
        for x in 0..width as usize {
            gray.push(cur[x * bpp]);
        }
        std::mem::swap(&mut prev, &mut cur);
    }
    Some(OccupancyPng {
        width,
        height,
        gray,
    })
}

// ---------------- MapStore & Semantic Object SQLite Store ----------------

#[derive(Clone, Debug)]
pub struct MapStore {
    pub vendor_maps_dir: PathBuf,
    pub semantic_maps_dir: PathBuf,
}

#[derive(Clone, Debug)]
struct VendorDbRow {
    map_id: u64,
    map_version: String,
    map_name: String,
    topo: Value,
}

impl MapStore {
    pub fn new(vendor_maps_dir: PathBuf, semantic_maps_dir: PathBuf) -> Self {
        let _ = fs::create_dir_all(&semantic_maps_dir);
        Self {
            vendor_maps_dir,
            semantic_maps_dir,
        }
    }

    fn read_vendor_db(&self) -> (Vec<VendorDbRow>, Option<u64>) {
        let db_path = self.vendor_maps_dir.join("map.db");
        if !db_path.is_file() {
            return (Vec::new(), None);
        }
        let Ok(db) = SqliteDb::open(&db_path, true) else {
            return (Vec::new(), None);
        };
        let mut current_id = None;
        if let Ok(c_sql) = CString::new("SELECT map_id FROM current_map LIMIT 1") {
            let mut stmt = std::ptr::null_mut();
            if unsafe {
                (db.lib.prepare_v2)(db.ptr, c_sql.as_ptr(), -1, &mut stmt, std::ptr::null_mut())
            } == SQLITE_OK
                && !stmt.is_null()
            {
                if unsafe { (db.lib.step)(stmt) } == SQLITE_ROW {
                    let s = db.col_str(stmt, 0);
                    current_id = s.parse::<u64>().ok().or_else(|| {
                        let v = unsafe { (db.lib.col_int64)(stmt, 0) };
                        if v > 0 { Some(v as u64) } else { None }
                    });
                }
                unsafe { (db.lib.finalize)(stmt) };
            }
        }

        let mut rows = Vec::new();
        if let Ok(c_sql) =
            CString::new("SELECT map_id, map_version, map_name, topo FROM map ORDER BY map_id DESC")
        {
            let mut stmt = std::ptr::null_mut();
            if unsafe {
                (db.lib.prepare_v2)(db.ptr, c_sql.as_ptr(), -1, &mut stmt, std::ptr::null_mut())
            } == SQLITE_OK
                && !stmt.is_null()
            {
                while unsafe { (db.lib.step)(stmt) } == SQLITE_ROW {
                    let id_str = db.col_str(stmt, 0);
                    let map_id = id_str.parse::<u64>().unwrap_or_else(|_| {
                        let v = unsafe { (db.lib.col_int64)(stmt, 0) };
                        v.max(0) as u64
                    });
                    if map_id == 0 {
                        continue;
                    }
                    let map_version = db.col_str(stmt, 1);
                    let map_name = db.col_str(stmt, 2);
                    let topo_str = db.col_str(stmt, 3);
                    let topo = serde_json::from_str(&topo_str).unwrap_or_else(|_| json!({}));
                    rows.push(VendorDbRow {
                        map_id,
                        map_version,
                        map_name,
                        topo,
                    });
                }
                unsafe { (db.lib.finalize)(stmt) };
            }
        }
        (rows, current_id)
    }

    pub fn list_maps(&self, localized_map_id: Option<u64>) -> Vec<MapSummary> {
        let (mut rows, current_id) = self.read_vendor_db();

        // Fallback/supplement: also list any numeric map folders present on disk
        if let Ok(entries) = fs::read_dir(&self.vendor_maps_dir) {
            for e in entries.flatten() {
                if !e.path().is_dir() {
                    continue;
                }
                let Some(fname) = e.file_name().to_str().map(|s| s.to_string()) else {
                    continue;
                };
                if let Ok(mid) = fname.parse::<u64>() {
                    if !rows.iter().any(|r| r.map_id == mid) {
                        rows.push(VendorDbRow {
                            map_id: mid,
                            map_version: String::new(),
                            map_name: fname,
                            topo: json!({}),
                        });
                    }
                }
            }
        }

        rows.into_iter()
            .map(|r| {
                let dir = self.vendor_maps_dir.join(r.map_id.to_string());
                let tf = parse_grid_map_transform(&dir);
                let has_png = dir.join("occupancy_map.png").is_file();
                let has_pcd = dir.join("map.pcd").is_file();
                let has_frame_poses = dir.join("frame_poses.txt").is_file();
                let obj_count = self.list_objects(r.map_id, None).len();
                MapSummary {
                    map_id: r.map_id,
                    map_name: r.map_name,
                    map_version: r.map_version,
                    transform: tf,
                    has_png,
                    has_pcd,
                    has_frame_poses,
                    has_semantic_objects: obj_count > 0,
                    object_count: obj_count,
                    is_current_map: current_id == Some(r.map_id),
                    is_localized_map: localized_map_id == Some(r.map_id),
                    image_url: format!("/v1/x2/maps/{}/image.png", r.map_id),
                }
            })
            .collect()
    }

    pub fn find_map_by_name(&self, map_name: &str) -> Option<MapSummary> {
        self.list_maps(None)
            .into_iter()
            .find(|m| m.map_name == map_name)
    }

    pub fn get_map_detail(&self, map_id: u64, localized_map_id: Option<u64>) -> Option<MapDetail> {
        let (rows, _) = self.read_vendor_db();
        let topo = rows
            .into_iter()
            .find(|r| r.map_id == map_id)
            .map(|r| r.topo)
            .unwrap_or_else(|| json!({}));
        let summary = self
            .list_maps(localized_map_id)
            .into_iter()
            .find(|m| m.map_id == map_id)?;
        let dir = self.vendor_maps_dir.join(map_id.to_string());
        let pcd = dir.join("map.pcd");
        let manifest_path = self.semantic_map_dir(map_id).join("manifest.json");
        let semantic_manifest = fs::read_to_string(manifest_path)
            .ok()
            .and_then(|s| serde_json::from_str::<Value>(&s).ok());
        Some(MapDetail {
            summary,
            map_dir: dir.to_string_lossy().into_owned(),
            pcd_path: if pcd.is_file() {
                Some(pcd.to_string_lossy().into_owned())
            } else {
                None
            },
            topo,
            semantic_manifest,
        })
    }

    pub fn semantic_map_dir(&self, map_id: u64) -> PathBuf {
        self.semantic_maps_dir.join(map_id.to_string())
    }

    /// Delete our local semantic-object directory (`objects.sqlite`, `crops/`, `manifest.json`)
    /// for a deleted map. Official vendor files under `/agibot/data/var/MapManagerModule/` are
    /// deleted by official `map_manager` via `/rpc/aimdk.protocol.MappingService/DeleteMap`.
    pub fn delete_semantic_map(&self, map_id: u64) -> Result<bool, String> {
        let dir = self.semantic_map_dir(map_id);
        if !dir.exists() {
            return Ok(false);
        }
        fs::remove_dir_all(&dir).map_err(|e| format!("remove_semantic_dir({map_id}):{e}"))?;
        Ok(true)
    }

    pub fn vendor_map_dir(&self, map_id: u64) -> PathBuf {
        self.vendor_maps_dir.join(map_id.to_string())
    }

    fn open_semantic_db(&self, map_id: u64) -> Result<SqliteDb, String> {
        let dir = self.semantic_map_dir(map_id);
        fs::create_dir_all(dir.join("crops")).map_err(|e| format!("create_semantic_dir:{e}"))?;
        let db = SqliteDb::open(&dir.join("objects.sqlite"), false)?;
        db.exec(
            "CREATE TABLE IF NOT EXISTS semantic_objects (
                object_id TEXT PRIMARY KEY,
                map_id INTEGER NOT NULL,
                label TEXT NOT NULL,
                category TEXT NOT NULL,
                attributes_json TEXT NOT NULL,
                x_m REAL NOT NULL,
                y_m REAL NOT NULL,
                z_m REAL NOT NULL,
                yaw_rad REAL NOT NULL,
                size_x_m REAL NOT NULL,
                size_y_m REAL NOT NULL,
                size_z_m REAL NOT NULL,
                approach_json TEXT NOT NULL,
                confidence REAL NOT NULL,
                obs_count INTEGER NOT NULL,
                reprojected INTEGER NOT NULL,
                best_crop_path TEXT NOT NULL,
                updated_at_ms INTEGER NOT NULL
            );",
        )?;
        Ok(db)
    }

    pub fn upsert_objects(&self, map_id: u64, objects: &[SemanticObjectRecord]) -> Result<(), String> {
        let db = self.open_semantic_db(map_id)?;
        let sql = CString::new(
            "INSERT INTO semantic_objects (
                object_id, map_id, label, category, attributes_json,
                x_m, y_m, z_m, yaw_rad, size_x_m, size_y_m, size_z_m,
                approach_json, confidence, obs_count, reprojected, best_crop_path, updated_at_ms
            ) VALUES (?1,?2,?3,?4,?5,?6,?7,?8,?9,?10,?11,?12,?13,?14,?15,?16,?17,?18)
            ON CONFLICT(object_id) DO UPDATE SET
                label=excluded.label,
                category=excluded.category,
                attributes_json=excluded.attributes_json,
                x_m=excluded.x_m, y_m=excluded.y_m, z_m=excluded.z_m, yaw_rad=excluded.yaw_rad,
                size_x_m=excluded.size_x_m, size_y_m=excluded.size_y_m, size_z_m=excluded.size_z_m,
                approach_json=excluded.approach_json,
                confidence=excluded.confidence,
                obs_count=excluded.obs_count,
                reprojected=excluded.reprojected,
                best_crop_path=excluded.best_crop_path,
                updated_at_ms=excluded.updated_at_ms;",
        )
        .unwrap();

        for obj in objects {
            let mut stmt = std::ptr::null_mut();
            let rc = unsafe {
                (db.lib.prepare_v2)(db.ptr, sql.as_ptr(), -1, &mut stmt, std::ptr::null_mut())
            };
            if rc != SQLITE_OK || stmt.is_null() {
                return Err(format!("sqlite_prepare_upsert:rc={rc}"));
            }
            let bind_str = |idx: c_int, s: &str| {
                let cs = CString::new(s).unwrap_or_default();
                // SQLITE_TRANSIENT = -1
                unsafe { (db.lib.bind_text)(stmt, idx, cs.as_ptr(), -1, -1) };
            };
            let attrs = serde_json::to_string(&obj.attributes).unwrap_or_else(|_| "{}".into());
            let approach =
                serde_json::to_string(&obj.approach_pose).unwrap_or_else(|_| "null".into());
            bind_str(1, &obj.object_id);
            unsafe { (db.lib.bind_int64)(stmt, 2, map_id as i64) };
            bind_str(3, &obj.label);
            bind_str(4, &obj.category);
            bind_str(5, &attrs);
            unsafe {
                (db.lib.bind_double)(stmt, 6, obj.pos_map.x_m);
                (db.lib.bind_double)(stmt, 7, obj.pos_map.y_m);
                (db.lib.bind_double)(stmt, 8, obj.pos_map.z_m);
                (db.lib.bind_double)(stmt, 9, obj.pos_map.yaw_rad);
                (db.lib.bind_double)(stmt, 10, obj.size_m[0]);
                (db.lib.bind_double)(stmt, 11, obj.size_m[1]);
                (db.lib.bind_double)(stmt, 12, obj.size_m[2]);
            }
            bind_str(13, &approach);
            unsafe {
                (db.lib.bind_double)(stmt, 14, obj.confidence);
                (db.lib.bind_int64)(stmt, 15, obj.obs_count as i64);
                (db.lib.bind_int64)(stmt, 16, if obj.reprojected { 1 } else { 0 });
            }
            bind_str(17, obj.best_crop_path.as_deref().unwrap_or(""));
            unsafe {
                (db.lib.bind_int64)(stmt, 18, obj.updated_at_ms as i64);
                (db.lib.step)(stmt);
                (db.lib.finalize)(stmt);
            }
        }

        // Also persist a lightweight manifest.json for quick inspection
        let manifest = json!({
            "map_id": map_id,
            "object_count": objects.len(),
            "reprojected_count": objects.iter().filter(|o| o.reprojected).count(),
        });
        let _ = fs::write(
            self.semantic_map_dir(map_id).join("manifest.json"),
            serde_json::to_vec_pretty(&manifest).unwrap_or_default(),
        );
        Ok(())
    }

    pub fn list_objects(&self, map_id: u64, query: Option<&str>) -> Vec<SemanticObjectRecord> {
        let db_path = self.semantic_map_dir(map_id).join("objects.sqlite");
        if !db_path.is_file() {
            return Vec::new();
        }
        let Ok(db) = SqliteDb::open(&db_path, true) else {
            return Vec::new();
        };
        let sql = CString::new(
            "SELECT object_id, map_id, label, category, attributes_json,
                    x_m, y_m, z_m, yaw_rad, size_x_m, size_y_m, size_z_m,
                    approach_json, confidence, obs_count, reprojected, best_crop_path, updated_at_ms
             FROM semantic_objects ORDER BY confidence DESC, obs_count DESC",
        )
        .unwrap();
        let mut stmt = std::ptr::null_mut();
        if unsafe { (db.lib.prepare_v2)(db.ptr, sql.as_ptr(), -1, &mut stmt, std::ptr::null_mut()) }
            != SQLITE_OK
            || stmt.is_null()
        {
            return Vec::new();
        }
        let q_lower = query
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| !s.is_empty());
        let mut out = Vec::new();
        while unsafe { (db.lib.step)(stmt) } == SQLITE_ROW {
            let object_id = db.col_str(stmt, 0);
            let label = db.col_str(stmt, 2);
            let category = db.col_str(stmt, 3);
            let attrs_str = db.col_str(stmt, 4);
            let attributes = serde_json::from_str(&attrs_str).unwrap_or_else(|_| json!({}));
            let approach_str = db.col_str(stmt, 12);
            let approach_pose: Option<MapWorldPose> = serde_json::from_str(&approach_str).ok().flatten();
            let crop_str = db.col_str(stmt, 16);
            let rec = SemanticObjectRecord {
                crop_url: format!("/v1/x2/maps/{map_id}/objects/{object_id}/crop.jpg"),
                object_id,
                map_id,
                label,
                category,
                attributes,
                pos_map: MapWorldPose {
                    x_m: unsafe { (db.lib.col_double)(stmt, 5) },
                    y_m: unsafe { (db.lib.col_double)(stmt, 6) },
                    z_m: unsafe { (db.lib.col_double)(stmt, 7) },
                    yaw_rad: unsafe { (db.lib.col_double)(stmt, 8) },
                },
                size_m: [
                    unsafe { (db.lib.col_double)(stmt, 9) },
                    unsafe { (db.lib.col_double)(stmt, 10) },
                    unsafe { (db.lib.col_double)(stmt, 11) },
                ],
                approach_pose,
                confidence: unsafe { (db.lib.col_double)(stmt, 13) },
                obs_count: unsafe { (db.lib.col_int64)(stmt, 14) }.max(0) as u32,
                reprojected: unsafe { (db.lib.col_int64)(stmt, 15) } != 0,
                best_crop_path: if crop_str.is_empty() { None } else { Some(crop_str) },
                updated_at_ms: unsafe { (db.lib.col_int64)(stmt, 17) }.max(0) as u64,
            };
            if let Some(q) = &q_lower {
                let hay = format!(
                    "{} {} {} {}",
                    rec.object_id, rec.label, rec.category, attrs_str
                )
                .to_ascii_lowercase();
                if !hay.contains(q) {
                    continue;
                }
            }
            out.push(rec);
        }
        unsafe { (db.lib.finalize)(stmt) };
        out
    }

    pub fn crop_path(&self, map_id: u64, object_id: &str) -> Option<PathBuf> {
        if object_id.is_empty()
            || !object_id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            return None;
        }
        let p = self
            .semantic_map_dir(map_id)
            .join("crops")
            .join(format!("{object_id}.jpg"));
        if p.is_file() {
            Some(p)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn semantic_sqlite_roundtrip_and_tum_interpolation() {
        let tmp = std::env::temp_dir().join(format!("x2-navi-store-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        let store = MapStore::new(tmp.join("vendor"), tmp.join("semantic"));
        let rec = SemanticObjectRecord {
            object_id: "obj_chair_1".into(),
            map_id: 1797853597084,
            label: "office chair".into(),
            category: "furniture".into(),
            attributes: json!({"color": "black"}),
            pos_map: MapWorldPose {
                x_m: 2.3,
                y_m: -1.1,
                z_m: 0.5,
                yaw_rad: 0.0,
            },
            size_m: [0.55, 0.55, 0.9],
            approach_pose: Some(MapWorldPose {
                x_m: 1.6,
                y_m: -1.1,
                z_m: 0.0,
                yaw_rad: 0.0,
            }),
            confidence: 0.89,
            obs_count: 3,
            reprojected: true,
            best_crop_path: None,
            crop_url: String::new(),
            updated_at_ms: 123456,
        };
        store.upsert_objects(1797853597084, &[rec]).unwrap();
        let all = store.list_objects(1797853597084, None);
        assert_eq!(all.len(), 1);
        assert_eq!(all[0].label, "office chair");
        assert!(all[0].reprojected);
        let filtered = store.list_objects(1797853597084, Some("black"));
        assert_eq!(filtered.len(), 1);
        let miss = store.list_objects(1797853597084, Some("refrigerator"));
        assert!(miss.is_empty());

        let samples = vec![
            TumPoseSample {
                stamp_sec: 10.0,
                pose: MapWorldPose { x_m: 0.0, y_m: 0.0, z_m: 0.0, yaw_rad: 0.0 },
            },
            TumPoseSample {
                stamp_sec: 11.0,
                pose: MapWorldPose { x_m: 1.0, y_m: 2.0, z_m: 0.0, yaw_rad: 1.0 },
            },
        ];
        let mid = interpolate_tum_pose(&samples, 10.5).unwrap();
        assert!((mid.x_m - 0.5).abs() < 1e-6);
        assert!((mid.y_m - 1.0).abs() < 1e-6);
        assert!((mid.yaw_rad - 0.5).abs() < 1e-6);

        let _ = fs::remove_dir_all(&tmp);
    }
}

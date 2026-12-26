//! Native Rust TensorRT stereo disparity engine host inside `visual-runner`.
//!
//! Architecture:
//! - Dynamically loads `libx2_trt_stereo.so` via `libc::dlopen`/`dlsym` (zero extra Cargo deps,
//!   cross-compiles cleanly without CUDA/TRT headers in the x86 build container).
//! - Lazily initializes and keeps the FP16 TensorRT engine WARM in GPU memory on Jetson Orin NX,
//!   avoiding multi-second cold deserialization per picking call (~40-60ms warm inference).
//! - Serves a loopback-only HTTP/1.1 binary inference server (`127.0.0.1:9745` by default) consumed
//!   by `control-core` (`/v1/x2/perception/stereo/{status,infer_bgr}`) and perception skills.
//! - Logs inference events to `<log_dir>/visual-stereo.jsonl` and reports true loaded/error status.

use edge_core::{policy_rpc::clock_ns, x2_nav::VisualServiceStatus};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_double, c_float, c_int, c_void, CStr, CString},
    fs::{self, File, OpenOptions},
    io::{BufRead, BufReader, Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};

const MAX_INFER_BODY_BYTES: usize = 16 * 1024 * 1024;
const DEFAULT_SHIM_PATH: &str = "/home/agi/embodied_edge/models/stereo/libx2_trt_stereo.so";
const DEFAULT_ENGINE_PATH: &str =
    "/home/agi/embodied_edge/models/stereo/fast_foundationstereo_320x480_fp16.engine";
const DEFAULT_LISTEN_ADDR: &str = "127.0.0.1:9745";

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct X2StereoTrtConfig {
    #[serde(default = "default_true")]
    pub enabled: bool,
    #[serde(default = "default_listen")]
    pub listen: String,
    #[serde(default = "default_shim_path")]
    pub shim_path: PathBuf,
    #[serde(default = "default_engine_path")]
    pub engine_path: PathBuf,
    #[serde(default)]
    pub eager_load: bool,
}

fn default_true() -> bool {
    true
}
fn default_listen() -> String {
    DEFAULT_LISTEN_ADDR.into()
}
fn default_shim_path() -> PathBuf {
    PathBuf::from(DEFAULT_SHIM_PATH)
}
fn default_engine_path() -> PathBuf {
    PathBuf::from(DEFAULT_ENGINE_PATH)
}

impl Default for X2StereoTrtConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            listen: default_listen(),
            shim_path: default_shim_path(),
            engine_path: default_engine_path(),
            eager_load: false,
        }
    }
}

type FnVersion = unsafe extern "C" fn() -> *const c_char;
type FnCreate =
    unsafe extern "C" fn(*const c_char, *mut c_int, *mut c_int, *mut c_char, usize) -> *mut c_void;
type FnInferBgr = unsafe extern "C" fn(
    *mut c_void,
    *const u8,
    *const u8,
    c_int,
    c_int,
    *mut c_float,
    *mut c_double,
    *mut c_char,
    usize,
) -> c_int;
type FnDestroy = unsafe extern "C" fn(*mut c_void);

struct LoadedShim {
    lib: *mut c_void,
    fn_create: FnCreate,
    fn_infer_bgr: FnInferBgr,
    fn_destroy: FnDestroy,
    version: String,
}

unsafe impl Send for LoadedShim {}

impl Drop for LoadedShim {
    fn drop(&mut self) {
        if !self.lib.is_null() {
            unsafe {
                libc::dlclose(self.lib);
            }
            self.lib = std::ptr::null_mut();
        }
    }
}

impl LoadedShim {
    fn load(path: &Path) -> Result<Self, String> {
        let c_path = CString::new(path.to_string_lossy().as_bytes())
            .map_err(|_| "invalid_shim_path_nul".to_string())?;
        let lib = unsafe { libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
        if lib.is_null() {
            let err = unsafe {
                let p = libc::dlerror();
                if p.is_null() {
                    "dlopen_failed".to_string()
                } else {
                    CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            };
            return Err(format!("dlopen({}): {err}", path.display()));
        }

        unsafe fn load_sym<T>(lib: *mut c_void, name: &str) -> Result<T, String> {
            let c_name = CString::new(name).unwrap();
            let sym = libc::dlsym(lib, c_name.as_ptr());
            if sym.is_null() {
                return Err(format!("dlsym_missing:{name}"));
            }
            Ok(std::mem::transmute_copy(&sym))
        }

        let res = unsafe {
            let fn_version: FnVersion = load_sym(lib, "trt_stereo_version")?;
            let fn_create: FnCreate = load_sym(lib, "trt_stereo_create")?;
            let fn_infer_bgr: FnInferBgr = load_sym(lib, "trt_stereo_infer_bgr_u8")?;
            let fn_destroy: FnDestroy = load_sym(lib, "trt_stereo_destroy")?;
            let v_ptr = fn_version();
            let version = if v_ptr.is_null() {
                "unknown".to_string()
            } else {
                CStr::from_ptr(v_ptr).to_string_lossy().into_owned()
            };
            Ok(Self {
                lib,
                fn_create,
                fn_infer_bgr,
                fn_destroy,
                version,
            })
        };
        if res.is_err() {
            unsafe {
                libc::dlclose(lib);
            }
        }
        res
    }
}

struct EngineHandle {
    ptr: *mut c_void,
    input_h: usize,
    input_w: usize,
    load_ms: f64,
}

unsafe impl Send for EngineHandle {}

pub struct TrtStereoState {
    cfg: X2StereoTrtConfig,
    shim: Option<LoadedShim>,
    engine: Option<EngineHandle>,
    infer_count: u64,
    last_infer_ms: Option<f64>,
    last_error: Option<String>,
    journal: Option<File>,
}

impl Drop for TrtStereoState {
    fn drop(&mut self) {
        if let (Some(shim), Some(eng)) = (&self.shim, self.engine.take()) {
            if !eng.ptr.is_null() {
                unsafe {
                    (shim.fn_destroy)(eng.ptr);
                }
            }
        }
    }
}

impl TrtStereoState {
    pub fn new(cfg: X2StereoTrtConfig, log_dir: &Path) -> Self {
        let _ = fs::create_dir_all(log_dir);
        let journal = OpenOptions::new()
            .create(true)
            .append(true)
            .mode(0o600)
            .open(log_dir.join("visual-stereo.jsonl"))
            .ok();
        Self {
            cfg,
            shim: None,
            engine: None,
            infer_count: 0,
            last_infer_ms: None,
            last_error: None,
            journal,
        }
    }

    fn resolve_shim_path(&self) -> PathBuf {
        if let Ok(p) = std::env::var("X2_TRT_STEREO_SHIM") {
            if !p.trim().is_empty() {
                return PathBuf::from(p.trim());
            }
        }
        self.cfg.shim_path.clone()
    }

    fn resolve_engine_path(&self) -> PathBuf {
        if let Ok(p) = std::env::var("X2_STEREO_TRT_ENGINE") {
            if !p.trim().is_empty() {
                return PathBuf::from(p.trim());
            }
        }
        self.cfg.engine_path.clone()
    }

    pub fn ensure_loaded(&mut self) -> Result<(), String> {
        if self.shim.is_none() {
            let sp = self.resolve_shim_path();
            if !sp.is_file() {
                let err = format!("trt_shim_not_found:{}", sp.display());
                self.last_error = Some(err.clone());
                return Err(err);
            }
            match LoadedShim::load(&sp) {
                Ok(s) => self.shim = Some(s),
                Err(e) => {
                    self.last_error = Some(e.clone());
                    return Err(e);
                }
            }
        }
        if self.engine.is_none() {
            let ep = self.resolve_engine_path();
            if !ep.is_file() {
                let err = format!("trt_engine_not_found:{}", ep.display());
                self.last_error = Some(err.clone());
                return Err(err);
            }
            let c_ep = CString::new(ep.to_string_lossy().as_bytes())
                .map_err(|_| "invalid_engine_path_nul".to_string())?;
            let shim = self.shim.as_ref().unwrap();
            let mut out_h: c_int = 320;
            let mut out_w: c_int = 480;
            let mut err_buf = [0u8; 512];
            let t0 = Instant::now();
            let ptr = unsafe {
                (shim.fn_create)(
                    c_ep.as_ptr(),
                    &mut out_h,
                    &mut out_w,
                    err_buf.as_mut_ptr() as *mut c_char,
                    err_buf.len(),
                )
            };
            let load_ms = t0.elapsed().as_secs_f64() * 1000.0;
            if ptr.is_null() {
                let detail = c_buf_to_string(&err_buf);
                let err = format!("trt_engine_create_failed:{detail}");
                self.last_error = Some(err.clone());
                return Err(err);
            }
            self.engine = Some(EngineHandle {
                ptr,
                input_h: out_h.max(1) as usize,
                input_w: out_w.max(1) as usize,
                load_ms,
            });
            self.last_error = None;
            self.log_event(json!({
                "event": "trt_stereo_engine_loaded",
                "backend": "visual_runner_trt_stereo",
                "engine_path": ep,
                "input_h": out_h,
                "input_w": out_w,
                "load_ms": (load_ms * 10.0).round() / 10.0,
            }));
        }
        Ok(())
    }

    pub fn infer_bgr_u8(
        &mut self,
        left_bgr: &[u8],
        right_bgr: &[u8],
        h: usize,
        w: usize,
    ) -> Result<(Vec<u8>, f64, f64), String> {
        self.ensure_loaded()?;
        let shim = self.shim.as_ref().unwrap();
        let eng = self.engine.as_ref().unwrap();
        if h != eng.input_h || w != eng.input_w {
            let err = format!(
                "stereo_input_shape_mismatch:got={}x{},expected={}x{}",
                h, w, eng.input_h, eng.input_w
            );
            self.last_error = Some(err.clone());
            return Err(err);
        }
        let expected_bytes = h * w * 3;
        if left_bgr.len() != expected_bytes || right_bgr.len() != expected_bytes {
            let err = format!(
                "stereo_input_bytes_mismatch:left={},right={},expected={}",
                left_bgr.len(),
                right_bgr.len(),
                expected_bytes
            );
            self.last_error = Some(err.clone());
            return Err(err);
        }

        let mut disp = vec![0.0f32; h * w];
        let mut infer_ms: c_double = 0.0;
        let mut err_buf = [0u8; 512];
        let rc = unsafe {
            (shim.fn_infer_bgr)(
                eng.ptr,
                left_bgr.as_ptr(),
                right_bgr.as_ptr(),
                h as c_int,
                w as c_int,
                disp.as_mut_ptr(),
                &mut infer_ms,
                err_buf.as_mut_ptr() as *mut c_char,
                err_buf.len(),
            )
        };
        if rc != 0 {
            let detail = c_buf_to_string(&err_buf);
            let err = format!("trt_stereo_infer_failed:rc={rc}:{detail}");
            self.last_error = Some(err.clone());
            self.log_event(json!({
                "event": "trt_stereo_infer_error",
                "backend": "visual_runner_trt_stereo",
                "rc": rc,
                "error": err,
            }));
            return Err(err);
        }

        self.infer_count += 1;
        self.last_infer_ms = Some(infer_ms);
        self.last_error = None;
        let load_ms = eng.load_ms;
        self.log_event(json!({
            "event": "trt_stereo_infer_ok",
            "backend": "visual_runner_trt_stereo",
            "h": h,
            "w": w,
            "infer_ms": (infer_ms * 10.0).round() / 10.0,
            "infer_count": self.infer_count,
        }));

        let mut out_bytes = Vec::with_capacity(disp.len() * 4);
        for v in disp {
            out_bytes.extend_from_slice(&v.to_le_bytes());
        }
        Ok((out_bytes, infer_ms, load_ms))
    }

    pub fn service_status(&self, project_count: u64) -> VisualServiceStatus {
        let sp = self.resolve_shim_path();
        let ep = self.resolve_engine_path();
        VisualServiceStatus {
            connected: true,
            backend: "visual_runner_trt_stereo".into(),
            stereo_http_listen: if self.cfg.enabled {
                Some(self.cfg.listen.clone())
            } else {
                None
            },
            shim_exists: sp.is_file(),
            shim_loaded: self.shim.is_some(),
            engine_exists: ep.is_file(),
            engine_loaded: self.engine.is_some(),
            engine_path: Some(ep.to_string_lossy().into_owned()),
            infer_count: self.infer_count,
            project_count,
            last_infer_ms: self.last_infer_ms.map(|v| (v * 10.0).round() / 10.0),
            last_error: self.last_error.clone(),
        }
    }

    pub fn status_json(&self) -> Value {
        let sp = self.resolve_shim_path();
        let ep = self.resolve_engine_path();
        json!({
            "ok": true,
            "backend": "rust_trt_stereo",
            "owner_service": "visual-runner",
            "enabled": self.cfg.enabled,
            "listen": self.cfg.listen,
            "shim_path": sp,
            "shim_exists": sp.is_file(),
            "shim_loaded": self.shim.is_some(),
            "shim_version": self.shim.as_ref().map(|s| s.version.as_str()),
            "engine_path": ep,
            "engine_exists": ep.is_file(),
            "engine_loaded": self.engine.is_some(),
            "input_h": self.engine.as_ref().map(|e| e.input_h).unwrap_or(320),
            "input_w": self.engine.as_ref().map(|e| e.input_w).unwrap_or(480),
            "load_ms": self.engine.as_ref().map(|e| (e.load_ms * 10.0).round() / 10.0),
            "infer_count": self.infer_count,
            "last_infer_ms": self.last_infer_ms.map(|v| (v * 10.0).round() / 10.0),
            "last_error": self.last_error,
        })
    }

    fn log_event(&mut self, mut entry: Value) {
        if let Some(obj) = entry.as_object_mut() {
            obj.insert(
                "mono_ms".into(),
                json!(clock_ns().unwrap_or(0) / 1_000_000),
            );
        }
        if let Some(f) = self.journal.as_mut() {
            let _ = writeln!(f, "{entry}");
            let _ = f.flush();
        }
    }
}

fn c_buf_to_string(buf: &[u8]) -> String {
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    String::from_utf8_lossy(&buf[..end]).into_owned()
}

fn send_http(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    extra_headers: &[(&str, String)],
    body: &[u8],
) {
    let mut head = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nContent-Length: {}\r\nConnection: close\r\n",
        body.len()
    );
    for (k, v) in extra_headers {
        head.push_str(&format!("{k}: {v}\r\n"));
    }
    head.push_str("\r\n");
    let _ = stream.write_all(head.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

fn handle_client(mut stream: TcpStream, state: &Arc<Mutex<TrtStereoState>>) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(15)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(15)));

    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });
    let mut req_line = String::new();
    if reader.read_line(&mut req_line).unwrap_or(0) == 0 {
        return;
    }
    let parts: Vec<&str> = req_line.split_whitespace().collect();
    if parts.len() < 2 {
        send_http(
            &mut stream,
            "400 Bad Request",
            "application/json",
            &[],
            b"{\"error\":\"bad_request\"}",
        );
        return;
    }
    let method = parts[0];
    let path = parts[1].split('?').next().unwrap_or(parts[1]);

    let mut content_len: usize = 0;
    let mut img_w: usize = 480;
    let mut img_h: usize = 320;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            let kl = k.trim().to_ascii_lowercase();
            let vt = v.trim();
            if kl == "content-length" {
                content_len = vt.parse::<usize>().unwrap_or(0);
            } else if kl == "x-image-width" {
                img_w = vt.parse::<usize>().unwrap_or(480);
            } else if kl == "x-image-height" {
                img_h = vt.parse::<usize>().unwrap_or(320);
            }
        }
    }

    if method == "GET" && (path == "/v1/stereo/status" || path == "/health") {
        let body = {
            let st = state.lock().unwrap();
            serde_json::to_vec(&st.status_json()).unwrap_or_else(|_| b"{}".to_vec())
        };
        send_http(&mut stream, "200 OK", "application/json", &[], &body);
        return;
    }

    if method == "POST" && path == "/v1/stereo/infer_bgr" {
        if content_len == 0 || content_len > MAX_INFER_BODY_BYTES {
            let body = serde_json::to_vec(&json!({
                "ok": false,
                "error": "invalid_content_length",
                "content_length": content_len,
            }))
            .unwrap();
            send_http(&mut stream, "400 Bad Request", "application/json", &[], &body);
            return;
        }
        let mut payload = vec![0u8; content_len];
        if let Err(e) = reader.read_exact(&mut payload) {
            let body =
                serde_json::to_vec(&json!({"ok": false, "error": format!("read_body:{e}")}))
                    .unwrap();
            send_http(&mut stream, "400 Bad Request", "application/json", &[], &body);
            return;
        }
        if payload.len() % 2 != 0 {
            let body =
                serde_json::to_vec(&json!({"ok": false, "error": "odd_stereo_payload_length"}))
                    .unwrap();
            send_http(&mut stream, "400 Bad Request", "application/json", &[], &body);
            return;
        }
        let (left_bgr, right_bgr) = payload.split_at(payload.len() / 2);
        let res = {
            let mut st = state.lock().unwrap();
            st.infer_bgr_u8(left_bgr, right_bgr, img_h, img_w)
        };
        match res {
            Ok((disp_bytes, infer_ms, load_ms)) => {
                let hdrs = [
                    ("X-Disp-Width", img_w.to_string()),
                    ("X-Disp-Height", img_h.to_string()),
                    ("X-Infer-Ms", format!("{infer_ms:.2}")),
                    ("X-Load-Ms", format!("{load_ms:.1}")),
                    ("X-Backend", "rust_trt_stereo".to_string()),
                ];
                send_http(
                    &mut stream,
                    "200 OK",
                    "application/octet-stream",
                    &hdrs,
                    &disp_bytes,
                );
            }
            Err(e) => {
                let body = serde_json::to_vec(&json!({
                    "ok": false,
                    "backend": "rust_trt_stereo",
                    "error": e,
                }))
                .unwrap();
                send_http(
                    &mut stream,
                    "503 Service Unavailable",
                    "application/json",
                    &[],
                    &body,
                );
            }
        }
        return;
    }

    send_http(
        &mut stream,
        "404 Not Found",
        "application/json",
        &[],
        b"{\"error\":\"not_found\"}",
    );
}

pub fn spawn_http_server(
    cfg: X2StereoTrtConfig,
    state: Arc<Mutex<TrtStereoState>>,
    stop: Arc<AtomicBool>,
) -> Result<Option<thread::JoinHandle<()>>, String> {
    if !cfg.enabled {
        return Ok(None);
    }
    let addr: SocketAddr = cfg
        .listen
        .parse()
        .map_err(|e| format!("invalid_stereo_trt_listen({}): {e}", cfg.listen))?;
    if !addr.ip().is_loopback() {
        return Err(format!("stereo_trt_listen_must_be_loopback:{}", cfg.listen));
    }
    let listener =
        TcpListener::bind(addr).map_err(|e| format!("stereo_trt_bind({addr}): {e}"))?;
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("stereo_trt_nonblocking: {e}"))?;

    if cfg.eager_load {
        let mut st = state.lock().unwrap();
        let _ = st.ensure_loaded();
    }

    let handle = thread::Builder::new()
        .name("visual-trt-stereo".into())
        .spawn(move || {
            while !stop.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((stream, _peer)) => {
                        let _ = stream.set_nonblocking(false);
                        handle_client(stream, &state);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(10));
                    }
                    Err(_) => {
                        thread::sleep(Duration::from_millis(25));
                    }
                }
            }
        })
        .map_err(|e| format!("stereo_trt_thread_spawn: {e}"))?;
    Ok(Some(handle))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_reports_honest_missing_files_without_panicking() {
        let tmp = std::env::temp_dir().join(format!("x2-vis-trt-test-{}", std::process::id()));
        let cfg = X2StereoTrtConfig {
            enabled: true,
            listen: "127.0.0.1:0".into(),
            shim_path: tmp.join("missing_shim.so"),
            engine_path: tmp.join("missing.engine"),
            eager_load: false,
        };
        let mut st = TrtStereoState::new(cfg, &tmp);
        let status = st.status_json();
        assert_eq!(status["backend"], "rust_trt_stereo");
        assert_eq!(status["owner_service"], "visual-runner");
        assert_eq!(status["shim_exists"], false);
        assert_eq!(status["engine_loaded"], false);
        let err = st.ensure_loaded().unwrap_err();
        assert!(err.contains("trt_shim_not_found"));
        let _ = fs::remove_dir_all(&tmp);
    }

    #[test]
    fn rejects_non_loopback_listen_addr() {
        let stop = Arc::new(AtomicBool::new(false));
        let cfg = X2StereoTrtConfig {
            listen: "0.0.0.0:9745".into(),
            ..Default::default()
        };
        let st = Arc::new(Mutex::new(TrtStereoState::new(
            cfg.clone(),
            &std::env::temp_dir(),
        )));
        let err = spawn_http_server(cfg, st, stop).unwrap_err();
        assert!(err.contains("must_be_loopback"));
    }
}

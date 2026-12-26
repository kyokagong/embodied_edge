//! Optional local TensorRT FP16 YOLO-World shim loader with idle VRAM unload.
//! Never fakes `engine_loaded = true` if the `.so` shim or `.engine` file is missing.
use edge_core::x2_nav::Detection2D;
use std::{
    ffi::{c_char, c_int, c_void, CStr, CString},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

type FnCreate = unsafe extern "C" fn(*const c_char, *mut c_char, usize) -> *mut c_void;
type FnDetectJson = unsafe extern "C" fn(
    *mut c_void,
    *const c_char,
    *const c_char,
    *mut c_char,
    usize,
    *mut c_char,
    usize,
) -> c_int;
type FnDestroy = unsafe extern "C" fn(*mut c_void);

struct LoadedYoloShim {
    lib: *mut c_void,
    fn_create: FnCreate,
    fn_detect_json: FnDetectJson,
    fn_destroy: FnDestroy,
}

unsafe impl Send for LoadedYoloShim {}

impl Drop for LoadedYoloShim {
    fn drop(&mut self) {
        if !self.lib.is_null() {
            unsafe {
                libc::dlclose(self.lib);
            }
        }
    }
}

impl LoadedYoloShim {
    fn load(path: &Path) -> Result<Self, String> {
        let c_path = CString::new(path.to_string_lossy().as_bytes())
            .map_err(|_| "invalid_yolo_shim_path".to_string())?;
        let lib = unsafe { libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
        if lib.is_null() {
            let err = unsafe {
                let p = libc::dlerror();
                if p.is_null() {
                    "dlopen_failed".into()
                } else {
                    CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            };
            return Err(format!("dlopen({}): {err}", path.display()));
        }
        unsafe fn sym<T>(lib: *mut c_void, name: &str) -> Result<T, String> {
            let cn = CString::new(name).unwrap();
            let p = libc::dlsym(lib, cn.as_ptr());
            if p.is_null() {
                return Err(format!("dlsym_missing:{name}"));
            }
            Ok(std::mem::transmute_copy(&p))
        }
        let res = unsafe {
            Ok(Self {
                lib,
                fn_create: sym(lib, "trt_yolo_create")?,
                fn_detect_json: sym(lib, "trt_yolo_detect_b64_json")?,
                fn_destroy: sym(lib, "trt_yolo_destroy")?,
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

pub struct TrtYoloEngine {
    shim_path: PathBuf,
    engine_path: PathBuf,
    idle_unload: Duration,
    shim: Option<LoadedYoloShim>,
    handle: *mut c_void,
    last_used: Option<Instant>,
}

unsafe impl Send for TrtYoloEngine {}

impl Drop for TrtYoloEngine {
    fn drop(&mut self) {
        self.unload();
    }
}

impl TrtYoloEngine {
    pub fn new(shim_path: PathBuf, engine_path: PathBuf, idle_unload_secs: u64) -> Self {
        Self {
            shim_path,
            engine_path,
            idle_unload: Duration::from_secs(idle_unload_secs.max(10)),
            shim: None,
            handle: std::ptr::null_mut(),
            last_used: None,
        }
    }

    pub fn artifacts_present(&self) -> bool {
        self.shim_path.is_file() && self.engine_path.is_file()
    }

    pub fn is_loaded(&self) -> bool {
        !self.handle.is_null()
    }

    pub fn engine_path_str(&self) -> String {
        self.engine_path.to_string_lossy().into_owned()
    }

    pub fn maybe_unload_if_idle(&mut self) {
        if !self.handle.is_null() {
            if let Some(last) = self.last_used {
                if last.elapsed() >= self.idle_unload {
                    self.unload();
                }
            }
        }
    }

    pub fn unload(&mut self) {
        if let Some(shim) = &self.shim {
            if !self.handle.is_null() {
                unsafe {
                    (shim.fn_destroy)(self.handle);
                }
            }
        }
        self.handle = std::ptr::null_mut();
        self.last_used = None;
    }

    fn ensure_loaded(&mut self) -> Result<(), String> {
        if !self.shim_path.is_file() {
            return Err(format!(
                "trt_yolo_shim_not_found:{}",
                self.shim_path.display()
            ));
        }
        if !self.engine_path.is_file() {
            return Err(format!(
                "trt_yolo_engine_not_found:{}",
                self.engine_path.display()
            ));
        }
        if self.shim.is_none() {
            self.shim = Some(LoadedYoloShim::load(&self.shim_path)?);
        }
        if self.handle.is_null() {
            let c_ep = CString::new(self.engine_path.to_string_lossy().as_bytes())
                .map_err(|_| "invalid_engine_path".to_string())?;
            let mut err_buf = [0u8; 512];
            let shim = self.shim.as_ref().unwrap();
            let ptr = unsafe {
                (shim.fn_create)(
                    c_ep.as_ptr(),
                    err_buf.as_mut_ptr() as *mut c_char,
                    err_buf.len(),
                )
            };
            if ptr.is_null() {
                let end = err_buf.iter().position(|&b| b == 0).unwrap_or(err_buf.len());
                let msg = String::from_utf8_lossy(&err_buf[..end]);
                return Err(format!("trt_yolo_create_failed:{msg}"));
            }
            self.handle = ptr;
        }
        self.last_used = Some(Instant::now());
        Ok(())
    }

    pub fn detect(
        &mut self,
        jpeg_b64: &str,
        prompt_hint: Option<&str>,
    ) -> Result<Vec<Detection2D>, String> {
        self.ensure_loaded()?;
        let c_img = CString::new(jpeg_b64).map_err(|_| "invalid_b64_nul".to_string())?;
        let c_prompt = CString::new(prompt_hint.unwrap_or(""))
            .map_err(|_| "invalid_prompt_nul".to_string())?;
        let mut out_buf = vec![0u8; 256 * 1024];
        let mut err_buf = [0u8; 512];
        let shim = self.shim.as_ref().unwrap();
        let rc = unsafe {
            (shim.fn_detect_json)(
                self.handle,
                c_img.as_ptr(),
                c_prompt.as_ptr(),
                out_buf.as_mut_ptr() as *mut c_char,
                out_buf.len(),
                err_buf.as_mut_ptr() as *mut c_char,
                err_buf.len(),
            )
        };
        self.last_used = Some(Instant::now());
        if rc != 0 {
            let end = err_buf.iter().position(|&b| b == 0).unwrap_or(err_buf.len());
            let msg = String::from_utf8_lossy(&err_buf[..end]);
            return Err(format!("trt_yolo_infer_failed:rc={rc}:{msg}"));
        }
        let end = out_buf.iter().position(|&b| b == 0).unwrap_or(out_buf.len());
        let raw = String::from_utf8_lossy(&out_buf[..end]);
        serde_json::from_str::<Vec<Detection2D>>(&raw)
            .map_err(|e| format!("trt_yolo_json_parse:{e}"))
    }
}

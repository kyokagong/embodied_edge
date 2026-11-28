//! Rockchip RKNN2 NPU backend adapter (`librknnrt.so` v2.x, RK3576/RK3588).
//!
//! Dynamically loads `librknnrt.so` at runtime via `dlopen` so the unified
//! `policy-runner` binary compiles cleanly on both x86_64 and ARM64 without a
//! compile-time NPU SDK link dependency.

use super::{BackendOptions, EngineKind, GraphSpec, InferenceGraph};
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    fs,
    ptr,
    sync::OnceLock,
};

type RknnContext = u64;

const RKNN_QUERY_IN_OUT_NUM: c_int = 0;
const RKNN_QUERY_INPUT_ATTR: c_int = 1;
const RKNN_QUERY_OUTPUT_ATTR: c_int = 2;

const RKNN_TENSOR_FLOAT32: c_int = 0;
const RKNN_TENSOR_UNDEFINED: c_int = 3;

const RKNN_MAX_DIMS: usize = 16;
const RKNN_MAX_NAME_LEN: usize = 256;

#[repr(C)]
struct RknnInputOutputNum {
    n_input: u32,
    n_output: u32,
}

#[repr(C)]
struct RknnTensorAttr {
    index: u32,
    n_dims: u32,
    dims: [u32; RKNN_MAX_DIMS],
    name: [c_char; RKNN_MAX_NAME_LEN],
    n_elems: u32,
    size: u32,
    fmt: c_int,
    ty: c_int,
    qnt_type: c_int,
    fl: i8,
    zp: i32,
    scale: f32,
    w_stride: u32,
    size_with_stride: u32,
    pass_through: u8,
    h_stride: u32,
}

#[repr(C)]
struct RknnInput {
    index: u32,
    buf: *mut c_void,
    size: u32,
    pass_through: u8,
    ty: c_int,
    fmt: c_int,
}

#[repr(C)]
struct RknnOutput {
    want_float: u8,
    is_prealloc: u8,
    index: u32,
    buf: *mut c_void,
    size: u32,
}

type FnInit = unsafe extern "C" fn(*mut RknnContext, *mut c_void, u32, u32, *mut c_void) -> c_int;
type FnDestroy = unsafe extern "C" fn(RknnContext) -> c_int;
type FnQuery = unsafe extern "C" fn(RknnContext, c_int, *mut c_void, u32) -> c_int;
type FnSetCoreMask = unsafe extern "C" fn(RknnContext, c_int) -> c_int;
type FnInputsSet = unsafe extern "C" fn(RknnContext, u32, *mut RknnInput) -> c_int;
type FnRun = unsafe extern "C" fn(RknnContext, *mut c_void) -> c_int;
type FnOutputsGet = unsafe extern "C" fn(RknnContext, u32, *mut RknnOutput, *mut c_void) -> c_int;
type FnOutputsRelease = unsafe extern "C" fn(RknnContext, u32, *mut RknnOutput) -> c_int;

struct RknnApi {
    init: FnInit,
    destroy: FnDestroy,
    query: FnQuery,
    set_core_mask: FnSetCoreMask,
    inputs_set: FnInputsSet,
    run: FnRun,
    outputs_get: FnOutputsGet,
    outputs_release: FnOutputsRelease,
}

unsafe impl Send for RknnApi {}
unsafe impl Sync for RknnApi {}

fn load_symbol<T>(handle: *mut c_void, name: &[u8]) -> Result<T, String> {
    let ptr = unsafe { libc::dlsym(handle, name.as_ptr() as *const c_char) };
    if ptr.is_null() {
        return Err(format!(
            "rknn_symbol_missing:{}",
            String::from_utf8_lossy(&name[..name.len().saturating_sub(1)])
        ));
    }
    Ok(unsafe { std::mem::transmute_copy(&ptr) })
}

fn rknn_api() -> Result<&'static RknnApi, String> {
    static API: OnceLock<Result<RknnApi, String>> = OnceLock::new();
    API.get_or_init(|| {
        let candidates = [
            b"librknnrt.so\0".as_slice(),
            b"/usr/lib/librknnrt.so\0".as_slice(),
            b"/usr/lib/aarch64-linux-gnu/librknnrt.so\0".as_slice(),
        ];
        let mut handle = ptr::null_mut();
        for path in candidates {
            handle = unsafe {
                libc::dlopen(
                    path.as_ptr() as *const c_char,
                    libc::RTLD_NOW | libc::RTLD_LOCAL,
                )
            };
            if !handle.is_null() {
                break;
            }
        }
        if handle.is_null() {
            return Err("rknn_runtime_library_unavailable:librknnrt.so".into());
        }
        Ok(RknnApi {
            init: load_symbol(handle, b"rknn_init\0")?,
            destroy: load_symbol(handle, b"rknn_destroy\0")?,
            query: load_symbol(handle, b"rknn_query\0")?,
            set_core_mask: load_symbol(handle, b"rknn_set_core_mask\0")?,
            inputs_set: load_symbol(handle, b"rknn_inputs_set\0")?,
            run: load_symbol(handle, b"rknn_run\0")?,
            outputs_get: load_symbol(handle, b"rknn_outputs_get\0")?,
            outputs_release: load_symbol(handle, b"rknn_outputs_release\0")?,
        })
    })
    .as_ref()
    .map_err(Clone::clone)
}

pub struct RknnGraph {
    api: &'static RknnApi,
    ctx: RknnContext,
    /// `(name, rknn_input_index, expected_width)`
    inputs: Vec<(String, u32, usize)>,
    output_index: u32,
    output_width: usize,
}

// Each RknnGraph owns a private rknn_context and is only accessed via `&mut self`.
unsafe impl Send for RknnGraph {}

impl RknnGraph {
    pub fn load(spec: &GraphSpec, options: &BackendOptions) -> Result<Self, String> {
        let api = rknn_api()?;
        let mut bytes = fs::read(&spec.artifact_path)
            .map_err(|e| format!("rknn_read_failed:{}:{e}", spec.role))?;
        if bytes.is_empty() || bytes.len() > u32::MAX as usize {
            return Err("rknn_model_size_invalid".into());
        }
        let mut ctx: RknnContext = 0;
        let ret = unsafe {
            (api.init)(
                &mut ctx,
                bytes.as_mut_ptr() as *mut c_void,
                bytes.len() as u32,
                0,
                ptr::null_mut(),
            )
        };
        if ret < 0 {
            return Err(format!("rknn_init_failed:{ret}"));
        }

        let init_result = (|| -> Result<Self, String> {
            let mask_ret = unsafe { (api.set_core_mask)(ctx, options.rknn_core_mask as c_int) };
            if mask_ret < 0 {
                return Err(format!("rknn_set_core_mask_failed:{mask_ret}"));
            }

            let mut io_num = RknnInputOutputNum {
                n_input: 0,
                n_output: 0,
            };
            let ret = unsafe {
                (api.query)(
                    ctx,
                    RKNN_QUERY_IN_OUT_NUM,
                    (&mut io_num as *mut RknnInputOutputNum).cast(),
                    std::mem::size_of::<RknnInputOutputNum>() as u32,
                )
            };
            if ret < 0 {
                return Err(format!("rknn_query_io_num_failed:{ret}"));
            }
            if io_num.n_input as usize != spec.inputs.len() || io_num.n_output != 1 {
                return Err("compact_graph_arity_mismatch".into());
            }

            let mut found_inputs: Vec<(String, u32, u32)> = Vec::with_capacity(spec.inputs.len());
            for idx in 0..io_num.n_input {
                let mut attr: RknnTensorAttr = unsafe { std::mem::zeroed() };
                attr.index = idx;
                let ret = unsafe {
                    (api.query)(
                        ctx,
                        RKNN_QUERY_INPUT_ATTR,
                        (&mut attr as *mut RknnTensorAttr).cast(),
                        std::mem::size_of::<RknnTensorAttr>() as u32,
                    )
                };
                if ret < 0 {
                    return Err(format!("rknn_query_input_attr_failed:{idx}:{ret}"));
                }
                let name = unsafe { CStr::from_ptr(attr.name.as_ptr()) }
                    .to_string_lossy()
                    .into_owned();
                found_inputs.push((name, idx, attr.n_elems));
            }

            let mut inputs = Vec::with_capacity(spec.inputs.len());
            for expected in &spec.inputs {
                let (_, idx, n_elems) = found_inputs
                    .iter()
                    .find(|(name, _, _)| name == &expected.name)
                    .ok_or("compact_input_missing")?;
                if *n_elems as usize != expected.width {
                    return Err(format!("compact_input_shape_mismatch:{}", expected.name));
                }
                inputs.push((expected.name.clone(), *idx, expected.width));
            }

            let mut out_attr: RknnTensorAttr = unsafe { std::mem::zeroed() };
            out_attr.index = 0;
            let ret = unsafe {
                (api.query)(
                    ctx,
                    RKNN_QUERY_OUTPUT_ATTR,
                    (&mut out_attr as *mut RknnTensorAttr).cast(),
                    std::mem::size_of::<RknnTensorAttr>() as u32,
                )
            };
            if ret < 0 {
                return Err(format!("rknn_query_output_attr_failed:{ret}"));
            }
            if out_attr.n_elems as usize != spec.output.width {
                return Err("compact_output_mismatch".into());
            }

            Ok(Self {
                api,
                ctx,
                inputs,
                output_index: 0,
                output_width: spec.output.width,
            })
        })();

        if init_result.is_err() {
            unsafe {
                (api.destroy)(ctx);
            }
        }
        init_result
    }
}

impl Drop for RknnGraph {
    fn drop(&mut self) {
        unsafe {
            (self.api.destroy)(self.ctx);
        }
    }
}

impl InferenceGraph for RknnGraph {
    fn engine(&self) -> EngineKind {
        EngineKind::Rknn
    }

    fn run(&mut self, inputs: &[(&str, &[f32])]) -> Result<Vec<f32>, String> {
        if inputs.len() != self.inputs.len() {
            return Err("backend_input_count_mismatch".into());
        }
        let mut rknn_inputs: Vec<RknnInput> = Vec::with_capacity(self.inputs.len());
        for (expected_name, idx, expected_width) in &self.inputs {
            let (_, data) = inputs
                .iter()
                .find(|(name, _)| *name == expected_name.as_str())
                .ok_or_else(|| format!("backend_input_missing:{expected_name}"))?;
            if data.len() != *expected_width {
                return Err(format!("backend_input_width_mismatch:{expected_name}"));
            }
            rknn_inputs.push(RknnInput {
                index: *idx,
                buf: data.as_ptr() as *mut c_void,
                size: (data.len() * std::mem::size_of::<f32>()) as u32,
                pass_through: 0,
                ty: RKNN_TENSOR_FLOAT32,
                fmt: RKNN_TENSOR_UNDEFINED,
            });
        }

        let ret = unsafe {
            (self.api.inputs_set)(
                self.ctx,
                rknn_inputs.len() as u32,
                rknn_inputs.as_mut_ptr(),
            )
        };
        if ret < 0 {
            return Err(format!("rknn_inputs_set_failed:{ret}"));
        }

        let ret = unsafe { (self.api.run)(self.ctx, ptr::null_mut()) };
        if ret < 0 {
            return Err(format!("rknn_run_failed:{ret}"));
        }

        let mut output = RknnOutput {
            want_float: 1,
            is_prealloc: 0,
            index: self.output_index,
            buf: ptr::null_mut(),
            size: 0,
        };
        let ret = unsafe { (self.api.outputs_get)(self.ctx, 1, &mut output, ptr::null_mut()) };
        if ret < 0 {
            return Err(format!("rknn_outputs_get_failed:{ret}"));
        }

        let copied = if output.buf.is_null()
            || (output.size as usize) < self.output_width * std::mem::size_of::<f32>()
        {
            Err("Invalid policy output".into())
        } else {
            let slice =
                unsafe { std::slice::from_raw_parts(output.buf as *const f32, self.output_width) };
            if slice.iter().any(|v| !v.is_finite()) {
                Err("Invalid policy output".into())
            } else {
                Ok(slice.to_vec())
            }
        };

        unsafe {
            (self.api.outputs_release)(self.ctx, 1, &mut output);
        }
        copied
    }
}

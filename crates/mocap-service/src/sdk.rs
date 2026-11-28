//! Minimal read-only C ABI, pinned to vendor/xrobotoolkit-pc-service/PXREARobotSDK.h.
//! Library and callback context intentionally live until process exit: SDK quiescence
//! and Deinit's gRPC cancellation may block. Deinit is attempted on every owned
//! capture exit; a bounded fallback skips native static destructors on failure.
use std::{
    ffi::c_void,
    path::Path,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc::{self, Receiver, SyncSender},
    },
    time::{Duration, Instant},
};
pub const SDK_STATE: u32 = 1 << 25;
pub const SDK_DISCONNECT: u32 = 8;
pub const SDK_MISSING: u32 = 32;
pub const SDK_DEVICE_CONNECT: u32 = 512;
#[repr(C)]
pub struct DeviceState {
    pub dev_id: [u8; 32],
    pub state_json: [u8; 16352],
}
const _: [(); 16384] = [(); std::mem::size_of::<DeviceState>()];
const _: [(); 1] = [(); std::mem::align_of::<DeviceState>()];
pub struct CallbackContext {
    pub overflow: AtomicU64,
    pub invalid: AtomicU64,
    pub epoch: AtomicU64,
    tx: SyncSender<CallbackEvent>,
    clock: Instant,
}
pub struct CallbackEvent {
    pub epoch: u64,
    pub capture_monotonic_ns: u64,
    pub event_type: u32,
    pub status: i32,
    dev_id: [u8; 32],
    state_json: [u8; 16352],
    dev_len: usize,
    json_len: usize,
}
impl CallbackEvent {
    pub fn device_id(&self) -> Option<&str> {
        if self.dev_len == 0 {
            None
        } else {
            std::str::from_utf8(&self.dev_id[..self.dev_len]).ok()
        }
    }
    pub fn payload(&self) -> Result<(String, String), String> {
        if self.event_type != SDK_STATE {
            return Err("not_state_event".into());
        }
        let dev =
            std::str::from_utf8(&self.dev_id[..self.dev_len]).map_err(|_| "sdk_device_not_utf8")?;
        let raw = std::str::from_utf8(&self.state_json[..self.json_len])
            .map_err(|_| "sdk_json_not_utf8")?;
        Ok((dev.into(), raw.into()))
    }
}
impl CallbackContext {
    pub fn now_ns(&self) -> u64 {
        self.clock.elapsed().as_nanos().min(u64::MAX as u128) as u64
    }
    pub fn channel(n: usize) -> (Self, Receiver<CallbackEvent>) {
        Self::channel_with_clock(n, Instant::now())
    }
    fn channel_with_clock(n: usize, clock: Instant) -> (Self, Receiver<CallbackEvent>) {
        let (tx, rx) = mpsc::sync_channel(n.clamp(1, 32));
        (
            Self {
                overflow: AtomicU64::new(0),
                invalid: AtomicU64::new(0),
                epoch: AtomicU64::new(0),
                tx,
                clock,
            },
            rx,
        )
    }
    fn invalidate(&self) {
        self.invalid.fetch_add(1, Ordering::AcqRel);
        self.epoch.fetch_add(1, Ordering::AcqRel);
    }
}
/// # Safety
/// `context` must be the live CallbackContext registered with this SDK; for STATE,
/// `data` must point to the complete vendor DeviceState for this callback duration.
pub unsafe extern "C" fn callback(
    context: *mut c_void,
    event_type: u32,
    status: i32,
    data: *mut c_void,
) {
    if context.is_null() {
        return;
    }
    let ctx = unsafe { &*(context as *const CallbackContext) };
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if event_type == SDK_STATE && status != 0 {
            ctx.invalidate();
            return;
        }
        if matches!(
            event_type,
            SDK_DISCONNECT | SDK_MISSING | SDK_DEVICE_CONNECT
        ) {
            ctx.epoch.fetch_add(1, Ordering::AcqRel);
        }
        if !matches!(
            event_type,
            4 | 16 | SDK_STATE | SDK_DISCONNECT | SDK_MISSING | SDK_DEVICE_CONNECT
        ) {
            return;
        }
        let mut event = CallbackEvent {
            epoch: ctx.epoch.load(Ordering::Acquire),
            capture_monotonic_ns: ctx.clock.elapsed().as_nanos().min(u64::MAX as u128) as u64,
            event_type,
            status,
            dev_id: [0; 32],
            state_json: [0; 16352],
            dev_len: 0,
            json_len: 0,
        };
        unsafe fn copy_prefix<const N: usize>(src: *const u8, dst: &mut [u8; N]) -> Option<usize> {
            for (i, out) in dst.iter_mut().enumerate() {
                let byte = unsafe { src.add(i).read() };
                if byte == 0 {
                    return Some(i);
                }
                *out = byte;
            }
            None
        }
        if event_type == SDK_STATE {
            if data.is_null() {
                ctx.invalidate();
                return;
            }
            // Scan each fixed array only to its NUL; do not read uninitialized trailing C bytes.
            let source = data as *const DeviceState;
            let dev = unsafe {
                copy_prefix(
                    std::ptr::addr_of!((*source).dev_id).cast(),
                    &mut event.dev_id,
                )
            };
            let json = unsafe {
                copy_prefix(
                    std::ptr::addr_of!((*source).state_json).cast(),
                    &mut event.state_json,
                )
            };
            let (Some(dev_len), Some(json_len)) = (dev, json) else {
                ctx.invalidate();
                return;
            };
            if dev_len == 0 || json_len == 0 {
                ctx.invalidate();
                return;
            }
            event.dev_len = dev_len;
            event.json_len = json_len;
        }
        if matches!(event_type, 16 | SDK_MISSING | SDK_DEVICE_CONNECT) && !data.is_null() {
            // The pinned SDK passes std::string::c_str() here, valid until return.
            let Some(n) = (unsafe { copy_prefix(data.cast(), &mut event.dev_id) }) else {
                ctx.invalidate();
                return;
            };
            event.dev_len = n;
        }
        if ctx.tx.try_send(event).is_err() {
            ctx.overflow.fetch_add(1, Ordering::AcqRel);
            ctx.epoch.fetch_add(1, Ordering::AcqRel);
        }
    }));
    if result.is_err() {
        ctx.invalidate();
    }
}
static INITIALIZED: AtomicBool = AtomicBool::new(false);
pub struct NativeCapture {
    pub context: &'static CallbackContext,
    rx: Receiver<CallbackEvent>,
    pub init_code: i32,
    deinit: Option<unsafe extern "C" fn() -> i32>,
}
impl NativeCapture {
    pub fn start(path: &Path) -> Result<Self, String> {
        Self::start_with_clock(path, Instant::now())
    }
    pub fn start_with_clock(path: &Path, clock: Instant) -> Result<Self, String> {
        use std::os::unix::fs::OpenOptionsExt;
        let canonical = path
            .canonicalize()
            .map_err(|_| "sdk_library_path_invalid")?;
        let lock_path = canonical
            .parent()
            .ok_or("sdk_library_parent_missing")?
            .join(".mocap-sdk.lock");
        if std::fs::symlink_metadata(&lock_path).is_ok_and(|m| !m.is_file()) {
            return Err("sdk_lock_not_regular".into());
        }
        let lock = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .open(lock_path)
            .map_err(|_| "sdk_lock_open_failed")?;
        lock.try_lock()
            .map_err(|_| "sdk_in_use_by_another_capture_or_probe")?;
        let lib = unsafe { libloading::Library::new(&canonical) }
            .map_err(|_| "sdk_library_load_failed".to_string())?;
        type Init = unsafe extern "C" fn(
            *mut c_void,
            unsafe extern "C" fn(*mut c_void, u32, i32, *mut c_void),
            u32,
        ) -> i32;
        let init: Init = unsafe {
            *lib.get::<Init>(b"PXREAInit\0")
                .map_err(|_| "sdk_init_symbol_missing")?
        };
        let deinit: unsafe extern "C" fn() -> i32 = unsafe {
            *lib.get::<unsafe extern "C" fn() -> i32>(b"PXREADeinit\0")
                .map_err(|_| "sdk_deinit_symbol_missing")?
        };
        if INITIALIZED.swap(true, Ordering::AcqRel) {
            return Err("sdk_already_initialized_in_process".into());
        }
        let (ctx, rx) = CallbackContext::channel_with_clock(32, clock);
        let context = Box::leak(Box::new(ctx));
        let _ = Box::leak(Box::new(lib));
        let _ = Box::leak(Box::new(lock));
        let mask = 4 | SDK_DISCONNECT | 16 | SDK_MISSING | SDK_DEVICE_CONNECT | SDK_STATE;
        let init_code = unsafe { init(context as *mut _ as *mut c_void, callback, mask) };
        Ok(Self {
            context,
            rx,
            init_code,
            deinit: Some(deinit),
        })
    }
    pub fn recv_timeout(&self, d: Duration) -> Result<CallbackEvent, mpsc::RecvTimeoutError> {
        self.rx.recv_timeout(d)
    }
}
/// Establish SDK quiescence or end this standalone process without ELF finalizers.
pub fn shutdown_or_exit(deinit: impl FnOnce() -> i32 + Send + 'static, timeout: Duration) {
    use std::io::Write;
    fn exit_without_finalizers(reason: &str) -> ! {
        let _ = writeln!(
            std::io::stderr(),
            "mocap-service: {reason}; exiting 74 without native finalizers"
        );
        let _ = std::io::stdout().flush();
        let _ = std::io::stderr().flush();
        unsafe extern "C" {
            fn _exit(status: i32) -> !;
        }
        unsafe { _exit(74) }
    }
    let (tx, rx) = mpsc::channel();
    if std::thread::Builder::new()
        .name("pico-sdk-shutdown".into())
        .spawn(move || {
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(deinit));
            let _ = tx.send(result);
        })
        .is_err()
    {
        exit_without_finalizers("sdk_shutdown_thread_failed")
    }
    match rx.recv_timeout(timeout) {
        Ok(Ok(0)) => {}
        Ok(Ok(_)) => exit_without_finalizers("sdk_shutdown_nonzero"),
        Ok(Err(_)) => exit_without_finalizers("sdk_shutdown_panicked"),
        Err(mpsc::RecvTimeoutError::Timeout) => exit_without_finalizers("sdk_shutdown_timeout"),
        Err(mpsc::RecvTimeoutError::Disconnected) => {
            exit_without_finalizers("sdk_shutdown_worker_lost")
        }
    }
}
impl Drop for NativeCapture {
    fn drop(&mut self) {
        if let Some(deinit) = self.deinit.take() {
            shutdown_or_exit(move || unsafe { deinit() }, Duration::from_secs(2));
        }
    }
}

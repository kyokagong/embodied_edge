#![cfg(feature = "native")]
use mocap_service::sdk::{callback, CallbackContext, DeviceState, SDK_DISCONNECT, SDK_STATE};
use std::{ffi::c_void, sync::atomic::Ordering};
#[test]
fn fixed_abi_callback_copies_before_return_and_rejects_unterminated_arrays() {
    assert_eq!(std::mem::size_of::<DeviceState>(), 16384);
    assert_eq!(std::mem::align_of::<DeviceState>(), 1);
    let (ctx, rx) = CallbackContext::channel(2);
    let p = &ctx as *const _ as *mut c_void;
    let mut state = DeviceState {
        dev_id: [0; 32],
        state_json: [0; 16352],
    };
    state.dev_id[..4].copy_from_slice(b"PICO");
    state.state_json[..2].copy_from_slice(b"{}");
    unsafe { callback(p, SDK_STATE, 0, &mut state as *mut _ as *mut c_void) };
    state.state_json[0] = b'!';
    let event = rx.try_recv().unwrap();
    assert_eq!(event.payload().unwrap().1, "{}");
    state.state_json = [b'x'; 16352];
    unsafe { callback(p, SDK_STATE, 0, &mut state as *mut _ as *mut c_void) };
    assert!(rx.try_recv().is_err());
    assert_eq!(ctx.invalid.load(Ordering::Acquire), 1);
}
#[test]
fn queue_overflow_disconnect_and_null_payload_change_epoch_without_blocking() {
    let (ctx, rx) = CallbackContext::channel(1);
    let p = &ctx as *const _ as *mut c_void;
    let mut s = DeviceState {
        dev_id: [0; 32],
        state_json: [0; 16352],
    };
    s.dev_id[0] = b'x';
    s.state_json[..2].copy_from_slice(b"{}");
    unsafe {
        callback(p, SDK_STATE, 0, &mut s as *mut _ as *mut c_void);
        callback(p, SDK_STATE, 0, &mut s as *mut _ as *mut c_void)
    };
    assert_eq!(ctx.overflow.load(Ordering::Acquire), 1);
    let queued = rx.try_recv().unwrap();
    assert!(queued.epoch < ctx.epoch.load(Ordering::Acquire));
    let epoch = ctx.epoch.load(Ordering::Acquire);
    unsafe {
        callback(p, SDK_DISCONNECT, 0, std::ptr::null_mut());
        callback(p, SDK_STATE, 0, std::ptr::null_mut())
    };
    assert!(ctx.epoch.load(Ordering::Acquire) > epoch);
    assert_eq!(ctx.invalid.load(Ordering::Acquire), 1);
}
#[test]
fn device_connect_preserves_vendor_status_and_bounded_device_identity() {
    let (ctx, rx) = CallbackContext::channel(2);
    let p = &ctx as *const _ as *mut c_void;
    let name = b"PICO-device-1\0";
    unsafe { callback(p, 512, 1, name.as_ptr() as *mut c_void) };
    let event = rx.try_recv().unwrap();
    assert_eq!(event.status, 1);
    assert_eq!(event.device_id(), Some("PICO-device-1"));
    assert_eq!(ctx.invalid.load(Ordering::Acquire), 0);
}
#[test]
fn sdk_shutdown_timeout_child() {
    if std::env::var_os("MOCAP_SHUTDOWN_CHILD").is_none() {
        return;
    }
    mocap_service::sdk::shutdown_or_exit(
        || {
            std::thread::sleep(std::time::Duration::from_secs(3));
            0
        },
        std::time::Duration::from_millis(50),
    );
    panic!("SDK shutdown must exit when quiescence cannot be established");
}
#[test]
fn stalled_sdk_shutdown_exits_process_within_deadline() {
    let start = std::time::Instant::now();
    let output = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "sdk_shutdown_timeout_child", "--nocapture"])
        .env("MOCAP_SHUTDOWN_CHILD", "1")
        .output()
        .unwrap();
    assert_eq!(
        output.status.code(),
        Some(74),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(start.elapsed() < std::time::Duration::from_secs(2));
    assert!(String::from_utf8_lossy(&output.stderr).contains("sdk_shutdown_timeout"));
}

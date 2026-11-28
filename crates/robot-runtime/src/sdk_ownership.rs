//! One cooperating SDK writer across legacy/v3 processes. Keep the inode forever:
//! unlinking a held lock would allow a second process to lock another inode.
use std::{
    fs::{File, OpenOptions},
    os::{fd::AsRawFd, unix::fs::OpenOptionsExt},
    path::Path,
};
pub const Q1_SDK_LOCK: &str = "/tmp/embodied-edge-q1-sdk-owner.lock";
pub struct SdkOwnership {
    _file: File,
}
impl SdkOwnership {
    pub fn acquire(path: &Path) -> Result<Self, String> {
        let f = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(path)
            .map_err(|e| format!("sdk_ownership_open: {e}"))?;
        if unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            return Err("q1_sdk_already_owned".into());
        }
        Ok(Self { _file: f })
    }
}

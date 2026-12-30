//! Pure-Rust V4L2 USB fallback capture for Lingxi X2 wrist RealSense D405 cameras.
//! Uses `libc::ioctl` + `mmap` directly (zero OpenCV/Python dependencies).
//! Only publishes frames to the slot if the matching ROS 2 topic has not delivered frames recently.
use crate::adapters::x2::media_codec::encode_jpeg_rgb;
use std::{
    fs::{self, OpenOptions},
    os::{fd::AsRawFd, unix::fs::OpenOptionsExt},
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

// Linux V4L2 ioctl numbers (same on x86_64 and aarch64)
const VIDIOC_G_FMT: libc::c_ulong = 0xC0D0_5604;
const VIDIOC_S_FMT: libc::c_ulong = 0xC0D0_5605;
const VIDIOC_REQBUFS: libc::c_ulong = 0xC014_5608;
const VIDIOC_QUERYBUF: libc::c_ulong = 0xC058_5609;
const VIDIOC_QBUF: libc::c_ulong = 0xC058_560F;
const VIDIOC_DQBUF: libc::c_ulong = 0xC058_5611;
const VIDIOC_STREAMON: libc::c_ulong = 0x4004_5612;
const VIDIOC_STREAMOFF: libc::c_ulong = 0x4004_5613;
const VIDIOC_S_PARM: libc::c_ulong = 0xC0CC_5616;

#[repr(C)]
struct V4l2CaptureParm {
    capability: u32,
    capturemode: u32,
    timeperframe_num: u32,
    timeperframe_den: u32,
    extendedmode: u32,
    readbuffers: u32,
    reserved: [u32; 4],
}

#[repr(C)]
struct V4l2StreamParm {
    type_: u32,
    capture: V4l2CaptureParm,
    _raw_pad: [u8; 200 - std::mem::size_of::<V4l2CaptureParm>()],
}

const V4L2_BUF_TYPE_VIDEO_CAPTURE: u32 = 1;
const V4L2_MEMORY_MMAP: u32 = 1;
const V4L2_PIX_FMT_YUYV: u32 = u32::from_le_bytes(*b"YUYV");
const V4L2_PIX_FMT_Z16: u32 = u32::from_le_bytes(*b"Z16 ");

#[repr(C)]
struct V4l2PixFormat {
    width: u32,
    height: u32,
    pixelformat: u32,
    field: u32,
    bytesperline: u32,
    sizeimage: u32,
    colorspace: u32,
    priv_: u32,
    flags: u32,
    enc: u32,
    quantization: u32,
    xfer_func: u32,
}

#[repr(C)]
struct V4l2Format {
    type_: u32,
    _pad: u32,
    pix: V4l2PixFormat,
    _raw_pad: [u8; 200 - std::mem::size_of::<V4l2PixFormat>()],
}

#[repr(C)]
struct V4l2RequestBuffers {
    count: u32,
    type_: u32,
    memory: u32,
    capabilities: u32,
    flags: u8,
    reserved: [u8; 3],
}

#[repr(C)]
struct V4l2Buffer {
    index: u32,
    type_: u32,
    bytesused: u32,
    flags: u32,
    field: u32,
    timestamp_sec: libc::c_long,
    timestamp_usec: libc::c_long,
    timecode: [u32; 4],
    sequence: u32,
    memory: u32,
    m_offset: u64,
    length: u32,
    reserved2: u32,
    request_fd: i32,
}

pub fn detect_hub_version() -> &'static str {
    let usb_root = Path::new("/sys/bus/usb/devices");
    if let Ok(entries) = fs::read_dir(usb_root) {
        for entry in entries.flatten() {
            let p = entry.path();
            let vid = fs::read_to_string(p.join("idVendor"))
                .unwrap_or_default()
                .trim()
                .to_ascii_lowercase();
            let pid = fs::read_to_string(p.join("idProduct"))
                .unwrap_or_default()
                .trim()
                .to_ascii_lowercase();
            if vid == "2109" && pid == "0822" {
                let bcd = fs::read_to_string(p.join("bcdDevice"))
                    .unwrap_or_default()
                    .trim()
                    .to_ascii_lowercase();
                return if bcd == "a843" { "V3" } else { "V4" };
            }
        }
    }
    "V4"
}

/// Discover RealSense D405 V4L2 devices matching a specific UVC `index` ("4" for YUYV RGB, "0" for Z16 Depth).
fn discover_wrist_v4l2_by_index(target_index: &str, left_id: &str, right_id: &str) -> Vec<(String, u32)> {
    let hub = detect_hub_version();
    let port_map: [(&str, &[&str]); 2] = if hub == "V3" {
        [
            (left_id, &["2-2.2:1.0", "2-2.3:1.0"]),
            (right_id, &["2-2.1:1.0"]),
        ]
    } else {
        [
            (left_id, &["2-2.1:1.0", "2-2.4:1.0"]),
            (right_id, &["2-2.2:1.0", "2-2.3:1.0"]),
        ]
    };

    let mut found = Vec::new();
    let Ok(entries) = fs::read_dir("/sys/class/video4linux") else {
        return found;
    };
    let mut paths: Vec<_> = entries.flatten().map(|e| e.path()).collect();
    paths.sort();

    for entry in paths {
        let Some(fname) = entry.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(num_str) = fname.strip_prefix("video") else {
            continue;
        };
        let Ok(video_idx) = num_str.parse::<u32>() else {
            continue;
        };
        let name = fs::read_to_string(entry.join("name")).unwrap_or_default();
        let idx = fs::read_to_string(entry.join("index")).unwrap_or_default();
        if !name.contains("RealSense") || idx.trim() != target_index {
            continue;
        }
        let dev_real = fs::canonicalize(entry.join("device"))
            .map(|p| p.to_string_lossy().into_owned())
            .unwrap_or_default();
        for (sid, ports) in &port_map {
            if !found.iter().any(|(s, _)| s == sid) && ports.iter().any(|p| dev_real.contains(p)) {
                found.push(((*sid).to_string(), video_idx));
            }
        }
    }
    found
}

/// Discover RealSense D405 V4L2 RGB capture devices (`index == 4`, YUYV).
pub fn discover_wrist_v4l2_devices() -> Vec<(String, u32)> {
    discover_wrist_v4l2_by_index("4", "wrist_left_rgb", "wrist_right_rgb")
}

/// Discover RealSense D405 V4L2 16-bit Depth capture devices (`index == 0`, `'Z16 '`, 0.1 mm units).
pub fn discover_wrist_depth_v4l2_devices() -> Vec<(String, u32)> {
    discover_wrist_v4l2_by_index("0", "wrist_left_depth", "wrist_right_depth")
}

/// Pre-configure a D405 Z16 depth node to `480x270 @ 15 FPS` BEFORE starting its sibling RGB stream.
/// Verified on live X2 D405 firmware: once the sibling RGB node is streaming, `VIDIOC_S_FMT` on Z16
/// returns `EIO`, whereas pre-configuring `480x270 Z16 @ 15 FPS` upfront allows clean on-demand
/// `REQBUFS + STREAMON` depth captures alongside active dual-wrist RGB streaming with zero USB errors.
pub fn preconfigure_wrist_depth_z16(video_idx: u32) -> bool {
    let dev_path = format!("/dev/video{video_idx}");
    let Ok(file) = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK)
        .open(&dev_path)
    else {
        return false;
    };
    let fd = file.as_raw_fd();
    let mut fmt: V4l2Format = unsafe { std::mem::zeroed() };
    fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.pix.width = 480;
    fmt.pix.height = 270;
    fmt.pix.pixelformat = V4L2_PIX_FMT_Z16;
    fmt.pix.field = 1;
    let sfmt_ok = unsafe { libc::ioctl(fd, VIDIOC_S_FMT as _, &mut fmt) } == 0;
    let mut parm: V4l2StreamParm = unsafe { std::mem::zeroed() };
    parm.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.capture.timeperframe_num = 1;
    parm.capture.timeperframe_den = 15;
    let _ = unsafe { libc::ioctl(fd, VIDIOC_S_PARM as _, &mut parm) };
    sfmt_ok
}

/// On-demand single-shot D405 Z16 depth capture (~200 ms, releases USB bandwidth immediately).
/// Returns `(raw_u16_samples, width, height)` in native D405 units (`0.1 mm`, `depth_scale_m = 0.0001`).
pub fn capture_wrist_depth_oneshot(video_idx: u32) -> Result<(Vec<u16>, u32, u32), String> {
    let dev_path = format!("/dev/video{video_idx}");
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK)
        .open(&dev_path)
        .map_err(|e| format!("open_{dev_path}:{e}"))?;
    let fd = file.as_raw_fd();

    let mut fmt: V4l2Format = unsafe { std::mem::zeroed() };
    fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if unsafe { libc::ioctl(fd, VIDIOC_G_FMT as _, &mut fmt) } != 0
        || fmt.pix.pixelformat != V4L2_PIX_FMT_Z16
        || fmt.pix.width == 0
        || fmt.pix.height == 0
    {
        fmt = unsafe { std::mem::zeroed() };
        fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.pix.width = 480;
        fmt.pix.height = 270;
        fmt.pix.pixelformat = V4L2_PIX_FMT_Z16;
        fmt.pix.field = 1;
        if unsafe { libc::ioctl(fd, VIDIOC_S_FMT as _, &mut fmt) } != 0 {
            let err = std::io::Error::last_os_error();
            return Err(format!("s_fmt_{dev_path}:{err}"));
        }
    }
    let w = fmt.pix.width as usize;
    let h = fmt.pix.height as usize;
    if w == 0 || h == 0 {
        return Err(format!("invalid_depth_dims:{w}x{h}"));
    }

    let mut req: V4l2RequestBuffers = unsafe { std::mem::zeroed() };
    req.count = 3;
    req.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if unsafe { libc::ioctl(fd, VIDIOC_REQBUFS as _, &mut req) } != 0 || req.count == 0 {
        let err = std::io::Error::last_os_error();
        return Err(format!("reqbufs_{dev_path}:{err}"));
    }

    let mut maps: Vec<(*mut libc::c_void, usize)> = Vec::new();
    let mut setup_err: Option<String> = None;
    for idx in 0..req.count {
        let mut buf: V4l2Buffer = unsafe { std::mem::zeroed() };
        buf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = idx;
        if unsafe { libc::ioctl(fd, VIDIOC_QUERYBUF as _, &mut buf) } != 0 {
            setup_err = Some(format!("querybuf_{dev_path}:{}", std::io::Error::last_os_error()));
            break;
        }
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                buf.length as usize,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                buf.m_offset as libc::off_t,
            )
        };
        if ptr == libc::MAP_FAILED {
            setup_err = Some(format!("mmap_{dev_path}:{}", std::io::Error::last_os_error()));
            break;
        }
        maps.push((ptr, buf.length as usize));
        if unsafe { libc::ioctl(fd, VIDIOC_QBUF as _, &mut buf) } != 0 {
            setup_err = Some(format!("qbuf_{dev_path}:{}", std::io::Error::last_os_error()));
            break;
        }
    }

    let mut captured: Option<Vec<u16>> = None;
    let mut stream_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if setup_err.is_none() {
        if unsafe { libc::ioctl(fd, VIDIOC_STREAMON as _, &mut stream_type) } != 0 {
            setup_err = Some(format!("streamon_{dev_path}:{}", std::io::Error::last_os_error()));
        } else {
            let deadline = Instant::now() + Duration::from_millis(1400);
            let mut got_frames = 0u32;
            while got_frames < 3 && Instant::now() < deadline {
                let mut pfd = libc::pollfd {
                    fd,
                    events: libc::POLLIN,
                    revents: 0,
                };
                let pr = unsafe { libc::poll(&mut pfd, 1, 350) };
                if pr <= 0 {
                    continue;
                }
                let mut buf: V4l2Buffer = unsafe { std::mem::zeroed() };
                buf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                buf.memory = V4L2_MEMORY_MMAP;
                if unsafe { libc::ioctl(fd, VIDIOC_DQBUF as _, &mut buf) } != 0 {
                    break;
                }
                let idx = buf.index as usize;
                let expected_bytes = w * h * 2;
                if idx < maps.len() && (buf.bytesused as usize) >= expected_bytes && expected_bytes <= maps[idx].1 {
                    let slice = unsafe {
                        std::slice::from_raw_parts(maps[idx].0 as *const u8, expected_bytes)
                    };
                    let mut out = Vec::with_capacity(w * h);
                    for chunk in slice.chunks_exact(2) {
                        out.push(u16::from_le_bytes([chunk[0], chunk[1]]));
                    }
                    captured = Some(out);
                    got_frames += 1;
                }
                let mut qbuf: V4l2Buffer = unsafe { std::mem::zeroed() };
                qbuf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                qbuf.memory = V4L2_MEMORY_MMAP;
                qbuf.index = buf.index;
                let _ = unsafe { libc::ioctl(fd, VIDIOC_QBUF as _, &mut qbuf) };
            }
            let _ = unsafe { libc::ioctl(fd, VIDIOC_STREAMOFF as _, &mut stream_type) };
        }
    }

    for (ptr, len) in maps {
        unsafe {
            libc::munmap(ptr, len);
        }
    }
    if let Some(err) = setup_err {
        return Err(err);
    }
    match captured {
        Some(samples) => Ok((samples, w as u32, h as u32)),
        None => Err(format!("depth_timeout_{dev_path}")),
    }
}

fn yuyv_to_rgb(yuyv: &[u8], w: usize, h: usize) -> Vec<u8> {
    let mut rgb = vec![0u8; w * h * 3];
    let pairs = (w * h / 2).min(yuyv.len() / 4);
    for i in 0..pairs {
        let y0 = yuyv[i * 4] as f32;
        let u = yuyv[i * 4 + 1] as f32 - 128.0;
        let y1 = yuyv[i * 4 + 2] as f32;
        let v = yuyv[i * 4 + 3] as f32 - 128.0;
        let r0 = (y0 + 1.402 * v).clamp(0.0, 255.0) as u8;
        let g0 = (y0 - 0.344136 * u - 0.714136 * v).clamp(0.0, 255.0) as u8;
        let b0 = (y0 + 1.772 * u).clamp(0.0, 255.0) as u8;
        let r1 = (y1 + 1.402 * v).clamp(0.0, 255.0) as u8;
        let g1 = (y1 - 0.344136 * u - 0.714136 * v).clamp(0.0, 255.0) as u8;
        let b1 = (y1 + 1.772 * u).clamp(0.0, 255.0) as u8;
        let o = i * 6;
        rgb[o] = r0;
        rgb[o + 1] = g0;
        rgb[o + 2] = b0;
        rgb[o + 3] = r1;
        rgb[o + 4] = g1;
        rgb[o + 5] = b1;
    }
    rgb
}

/// Spawn a low-rate (~8 Hz) isolated V4L2 fallback capture thread for one wrist camera.
pub fn spawn_wrist_v4l2_worker<F, G>(
    stream_id: String,
    video_idx: u32,
    stop: Arc<AtomicBool>,
    ros_active: G,
    on_frame: F,
) -> thread::JoinHandle<()>
where
    G: Fn() -> bool + Send + 'static,
    F: Fn(Vec<u8>, u32, u32) + Send + 'static,
{
    thread::Builder::new()
        .name(format!("v4l2-{stream_id}"))
        .spawn(move || {
            let dev_path = format!("/dev/video{video_idx}");
            while !stop.load(Ordering::Acquire) {
                if ros_active() {
                    thread::sleep(Duration::from_millis(500));
                    continue;
                }
                let Ok(file) = OpenOptions::new()
                    .read(true)
                    .write(true)
                    .custom_flags(libc::O_NONBLOCK)
                    .open(&dev_path)
                else {
                    thread::sleep(Duration::from_secs(2));
                    continue;
                };
                let fd = file.as_raw_fd();
                let mut fmt: V4l2Format = unsafe { std::mem::zeroed() };
                fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                fmt.pix.width = 480;
                fmt.pix.height = 270;
                fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
                fmt.pix.field = 1;
                if unsafe { libc::ioctl(fd, VIDIOC_S_FMT as _, &mut fmt) } != 0 {
                    thread::sleep(Duration::from_secs(2));
                    continue;
                }
                let w = fmt.pix.width.max(1) as usize;
                let h = fmt.pix.height.max(1) as usize;

                // Explicitly cap D405 UVC stream to 15 FPS via VIDIOC_S_PARM; its default 90 FPS
                // saturates the shared USB hub when both wrist cameras run together (-EPROTO).
                let mut parm: V4l2StreamParm = unsafe { std::mem::zeroed() };
                parm.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                parm.capture.timeperframe_num = 1;
                parm.capture.timeperframe_den = 15;
                let _ = unsafe { libc::ioctl(fd, VIDIOC_S_PARM as _, &mut parm) };

                let mut req: V4l2RequestBuffers = unsafe { std::mem::zeroed() };
                req.count = 4;
                req.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                req.memory = V4L2_MEMORY_MMAP;
                if unsafe { libc::ioctl(fd, VIDIOC_REQBUFS as _, &mut req) } != 0 || req.count == 0 {
                    thread::sleep(Duration::from_secs(2));
                    continue;
                }

                let mut maps: Vec<(*mut libc::c_void, usize)> = Vec::new();
                let mut ok = true;
                for idx in 0..req.count {
                    let mut buf: V4l2Buffer = unsafe { std::mem::zeroed() };
                    buf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                    buf.memory = V4L2_MEMORY_MMAP;
                    buf.index = idx;
                    if unsafe { libc::ioctl(fd, VIDIOC_QUERYBUF as _, &mut buf) } != 0 {
                        ok = false;
                        break;
                    }
                    let ptr = unsafe {
                        libc::mmap(
                            std::ptr::null_mut(),
                            buf.length as usize,
                            libc::PROT_READ | libc::PROT_WRITE,
                            libc::MAP_SHARED,
                            fd,
                            buf.m_offset as libc::off_t,
                        )
                    };
                    if ptr == libc::MAP_FAILED {
                        ok = false;
                        break;
                    }
                    maps.push((ptr, buf.length as usize));
                    if unsafe { libc::ioctl(fd, VIDIOC_QBUF as _, &mut buf) } != 0 {
                        ok = false;
                        break;
                    }
                }
                let mut stream_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                if ok && unsafe { libc::ioctl(fd, VIDIOC_STREAMON as _, &mut stream_type) } == 0 {
                    let mut consecutive_timeouts = 0u32;
                    let mut last_emit = Instant::now() - Duration::from_secs(1);
                    while !stop.load(Ordering::Acquire) && !ros_active() {
                        let mut pfd = libc::pollfd {
                            fd,
                            events: libc::POLLIN,
                            revents: 0,
                        };
                        let pr = unsafe { libc::poll(&mut pfd, 1, 250) };
                        if pr == 0 {
                            consecutive_timeouts += 1;
                            if consecutive_timeouts >= 12 {
                                eprintln!(
                                    "[v4l2-{stream_id}] {dev_path} poll timeout 3s; reopening device"
                                );
                                break;
                            }
                            continue;
                        }
                        if pr < 0 {
                            let err = std::io::Error::last_os_error();
                            if err.raw_os_error() == Some(libc::EINTR) {
                                continue;
                            }
                            eprintln!(
                                "[v4l2-{stream_id}] {dev_path} poll error: {err}; reopening device"
                            );
                            break;
                        }
                        consecutive_timeouts = 0;
                        let mut buf: V4l2Buffer = unsafe { std::mem::zeroed() };
                        buf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                        buf.memory = V4L2_MEMORY_MMAP;
                        if unsafe { libc::ioctl(fd, VIDIOC_DQBUF as _, &mut buf) } != 0 {
                            let err = std::io::Error::last_os_error();
                            if err.raw_os_error() == Some(libc::EAGAIN) {
                                continue;
                            }
                            eprintln!(
                                "[v4l2-{stream_id}] {dev_path} VIDIOC_DQBUF failed: {err}; reopening"
                            );
                            break;
                        }
                        // Drain UVC frames promptly at 15 FPS, but throttle JPEG encoding to ~8 Hz.
                        if last_emit.elapsed() >= Duration::from_millis(120) {
                            let idx = buf.index as usize;
                            if idx < maps.len() && (buf.bytesused as usize) <= maps[idx].1 {
                                let slice = unsafe {
                                    std::slice::from_raw_parts(
                                        maps[idx].0 as *const u8,
                                        buf.bytesused as usize,
                                    )
                                };
                                if fmt.pix.pixelformat == V4L2_PIX_FMT_YUYV {
                                    let rgb = yuyv_to_rgb(slice, w, h);
                                    let jpg = encode_jpeg_rgb(&rgb, w, h, 78);
                                    if !jpg.is_empty() {
                                        on_frame(jpg, w as u32, h as u32);
                                        last_emit = Instant::now();
                                    }
                                }
                            }
                        }
                        // Pass a clean zeroed v4l2_buffer on re-queue so kernel output flags/fields
                        // returned by VIDIOC_DQBUF cannot cause EINVAL on VIDIOC_QBUF.
                        let mut qbuf: V4l2Buffer = unsafe { std::mem::zeroed() };
                        qbuf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                        qbuf.memory = V4L2_MEMORY_MMAP;
                        qbuf.index = buf.index;
                        if unsafe { libc::ioctl(fd, VIDIOC_QBUF as _, &mut qbuf) } != 0 {
                            let err = std::io::Error::last_os_error();
                            eprintln!(
                                "[v4l2-{stream_id}] {dev_path} VIDIOC_QBUF idx={} failed: {err}; reopening",
                                buf.index
                            );
                            break;
                        }
                    }
                    let _ = unsafe { libc::ioctl(fd, VIDIOC_STREAMOFF as _, &mut stream_type) };
                }
                for (ptr, len) in maps {
                    unsafe {
                        libc::munmap(ptr, len);
                    }
                }
                thread::sleep(Duration::from_millis(500));
            }
        })
        .expect("spawn v4l2 thread")
}

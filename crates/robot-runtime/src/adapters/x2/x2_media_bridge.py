#!/usr/bin/env python3
"""Read-only Pipeline B (5x Head RGB + 2x D405 Wrist/Gripper RGB + 1x Depth pseudocolor)
and Pipeline C (3D LiDAR BEV) media server for Lingxi X2.

Features:
- Single-slot latest-frame overwrite per stream (zero frame backlog).
- Automatic RealSense D405 V4L2 discovery (V3/V4 USB hub aware) for left/right gripper cameras,
  plus passive subscription to /aima/hal/sensor/rgbd_wrist_{left,right}/rgb_image/compressed.
- Multiplexed single-connection SSE endpoint (/v1/x2/media/stream) pushing all 8 vision streams
  and LiDAR BEV over 1 HTTP/1.1 connection so browsers never hit the 6-connection-per-origin cap.
- Individual MJPEG, JPEG frame, and LiDAR endpoints preserved for System 2 and debugging.
"""
import argparse
import base64
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2


ROS_RGB_STREAMS = [
    ("rgbd_rgb", "前视 RGB-D 彩色", "/aima/hal/sensor/rgbd_head_front/rgb_image/compressed"),
    ("front_center", "头部前视居中 RGB", "/aima/hal/sensor/rgb_head_front_center/rgb_image/compressed"),
    ("rear", "头部后视 RGB", "/aima/hal/sensor/rgb_head_rear/rgb_image/compressed"),
    ("stereo_left", "前视双目左 RGB", "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed"),
    ("stereo_right", "前视双目右 RGB", "/aima/hal/sensor/stereo_head_front_right/rgb_image/compressed"),
]
WRIST_STREAMS = [
    ("wrist_left_rgb", "左夹爪 D405 RGB", "/aima/hal/sensor/rgbd_wrist_left/rgb_image/compressed"),
    ("wrist_right_rgb", "右夹爪 D405 RGB", "/aima/hal/sensor/rgbd_wrist_right/rgb_image/compressed"),
]
ALL_VISION_ORDER = [
    "rgbd_rgb",
    "front_center",
    "rear",
    "stereo_left",
    "stereo_right",
    "wrist_left_rgb",
    "wrist_right_rgb",
    "rgbd_depth_color",
]
DEPTH_TOPIC = "/aima/hal/sensor/rgbd_head_front/depth_image"
DEPTH_INFO_TOPIC = "/aima/hal/sensor/rgbd_head_front/depth_camera_info"


def mono_ms() -> int:
    return time.monotonic_ns() // 1_000_000


def detect_hub_version() -> str:
    """Matches /agibot/software/hal_sensor_orin/bin/700-get_hub_version.sh."""
    usb_root = Path("/sys/bus/usb/devices")
    if usb_root.is_dir():
        for dev in usb_root.iterdir():
            vid_f = dev / "idVendor"
            pid_f = dev / "idProduct"
            bcd_f = dev / "bcdDevice"
            if vid_f.is_file() and pid_f.is_file():
                try:
                    vid = vid_f.read_text().strip().lower()
                    pid = pid_f.read_text().strip().lower()
                    if vid == "2109" and pid == "0822":
                        bcd = bcd_f.read_text().strip().lower() if bcd_f.is_file() else ""
                        return "V3" if bcd == "a843" else "V4"
                except OSError:
                    pass
    return "V4"


def discover_wrist_v4l2_devices() -> dict:
    """Find V4L2 RGB capture devices (index==4, YUYV) for RealSense D405 wrist cameras."""
    hub_ver = detect_hub_version()
    if hub_ver == "V3":
        port_map = {
            "wrist_left_rgb": ("2-2.2:1.0", "2-2.3:1.0"),
            "wrist_right_rgb": ("2-2.1:1.0",),
        }
    else:
        port_map = {
            "wrist_left_rgb": ("2-2.1:1.0", "2-2.4:1.0"),
            "wrist_right_rgb": ("2-2.2:1.0", "2-2.3:1.0"),
        }

    found = {}
    v4l_root = Path("/sys/class/video4linux")
    if not v4l_root.is_dir():
        return found

    for entry in sorted(v4l_root.iterdir()):
        if not entry.name.startswith("video"):
            continue
        try:
            name = (entry / "name").read_text().strip()
            idx = (entry / "index").read_text().strip()
            dev_path = os.path.realpath(str(entry / "device"))
        except OSError:
            continue
        # RealSense D405 RGB YUYV stream is always sub-device index 4
        if "RealSense" not in name or idx != "4":
            continue
        video_idx = int(entry.name.replace("video", ""))
        for stream_id, ports in port_map.items():
            if any(p in dev_path for p in ports):
                found[stream_id] = (video_idx, dev_path)
    return found


def discover_orbbec_v4l2_devices() -> dict:
    """Discover Orbbec Gemini 335 RGB (interface :1.4, index 0) and Depth Z16 (interface :1.0, index 0)."""
    found = {}
    v4l_root = Path("/sys/class/video4linux")
    if not v4l_root.is_dir():
        return found
    for entry in sorted(v4l_root.iterdir()):
        if not entry.name.startswith("video"):
            continue
        try:
            name = (entry / "name").read_text().strip()
            idx = (entry / "index").read_text().strip()
            dev_path = os.path.realpath(str(entry / "device"))
        except OSError:
            continue
        if "Orbbec" not in name or idx != "0":
            continue
        video_idx = int(entry.name.replace("video", ""))
        if dev_path.endswith(":1.4"):
            found["rgbd_rgb"] = (video_idx, dev_path)
        elif dev_path.endswith(":1.0"):
            found["rgbd_depth"] = (video_idx, dev_path)
    return found


class FrameSlot:
    def __init__(self, stream_id: str, label: str, topic: str):
        self.stream_id = stream_id
        self.label = label
        self.topic = topic
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.jpeg = None
        self.seq = 0
        self.stamp_ms = 0
        self.width = None
        self.height = None
        self.timestamps = deque(maxlen=30)
        self.extra = {}

    def put(self, jpeg_bytes: bytes, width=None, height=None, extra=None):
        now = mono_ms()
        with self.cond:
            self.jpeg = jpeg_bytes
            self.seq += 1
            self.stamp_ms = now
            if width is not None:
                self.width = width
            if height is not None:
                self.height = height
            if extra is not None:
                self.extra = extra
            self.timestamps.append(now)
            self.cond.notify_all()

    def fps(self, now_ms: int) -> float:
        with self.lock:
            ts = list(self.timestamps)
        if len(ts) < 2 or (now_ms - ts[-1]) > 2500:
            return 0.0
        span = (ts[-1] - ts[0]) / 1000.0
        if span <= 0.001:
            return 0.0
        return round((len(ts) - 1) / span, 2)

    def snapshot(self):
        with self.lock:
            return self.jpeg, self.seq, self.stamp_ms

    def wait_next(self, last_seq: int, timeout_s: float = 0.5):
        with self.cond:
            if self.seq == last_seq:
                self.cond.wait(timeout=timeout_s)
            return self.jpeg, self.seq, self.stamp_ms

    def health(self, now_ms: int) -> dict:
        with self.lock:
            age = (now_ms - self.stamp_ms) if self.stamp_ms > 0 else None
            stale = age is None or age > 2000
            bytes_len = len(self.jpeg) if self.jpeg is not None else None
            out = {
                "id": self.stream_id,
                "label": self.label,
                "topic": self.topic,
                "fps": 0.0,
                "age_ms": age,
                "stale": stale,
                "seq": self.seq,
                "width": self.width,
                "height": self.height,
                "bytes": bytes_len,
            }
            if self.extra:
                out["depth_stats"] = dict(self.extra)
        out["fps"] = self.fps(now_ms)
        return out


class X2MediaNode(Node):
    def __init__(self, lidar_topic: str):
        super().__init__("embodied_x2_media_bridge")
        self.lidar_topic = lidar_topic
        self.slots = {sid: FrameSlot(sid, label, topic) for sid, label, topic in ROS_RGB_STREAMS}
        self._wrist_ros_rx = {}
        self._rgbd_rgb_ros_rx = 0
        self._rgbd_depth_ros_rx = 0
        for sid, label, topic in WRIST_STREAMS:
            self.slots[sid] = FrameSlot(sid, label, topic)
            self._wrist_ros_rx[sid] = 0
        self.slots["rgbd_depth_color"] = FrameSlot("rgbd_depth_color", "前视 RGB-D 深度伪彩", DEPTH_TOPIC)

        self._depth_raw_lock = threading.Lock()
        self._depth_raw = None
        self._depth_raw_seq = 0
        self._depth_raw_stamp_ms = 0
        self._depth_info = None
        self._head_cam_infos = {}

        self._lidar_raw_lock = threading.Lock()
        self._lidar_raw = None
        self._lidar_raw_seq = 0
        self._lidar_frame_id = ""

        self._bev_lock = threading.Lock()
        self._bev_cond = threading.Condition(self._bev_lock)
        self._bev_seq = 0
        self._bev_stamp_ms = 0
        self._bev_raw_points = 0
        self._bev_points_mm = []
        self._obs3d_points_mm = []
        self._obs3d_frame_id = ""
        self._bev_nearest = {"front": None, "rear": None, "left": None, "right": None}
        self._bev_timestamps = deque(maxlen=30)

        qos_v = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        for sid, _, topic in ROS_RGB_STREAMS:
            self.create_subscription(CompressedImage, topic, self._make_rgb_cb(sid, False), qos_v)
        for sid, _, topic in WRIST_STREAMS:
            self.create_subscription(CompressedImage, topic, self._make_rgb_cb(sid, True), qos_v)
        self.create_subscription(Image, DEPTH_TOPIC, self._on_depth, qos_v)
        self.create_subscription(CameraInfo, DEPTH_INFO_TOPIC, self._on_depth_info, qos_v)
        for cam_id, info_topic in (
            ("front_center", "/aima/hal/sensor/rgb_head_front_center/camera_info"),
            ("stereo_left", "/aima/hal/sensor/stereo_head_front_left/camera_info"),
            ("stereo_right", "/aima/hal/sensor/stereo_head_front_right/camera_info"),
        ):
            self.create_subscription(CameraInfo, info_topic, self._make_head_info_cb(cam_id), qos_v)
        self.create_subscription(PointCloud2, lidar_topic, self._on_lidar, qos_v)

        self._stop = threading.Event()
        threading.Thread(target=self._depth_worker, daemon=True).start()
        threading.Thread(target=self._lidar_worker, daemon=True).start()

        # Start V4L2 fallback capture threads for left/right RealSense D405 gripper cameras
        wrist_devs = discover_wrist_v4l2_devices()
        for sid, (vidx, dev_path) in wrist_devs.items():
            self.slots[sid].topic = f"/dev/video{vidx} (D405 V4L2)"
            threading.Thread(
                target=self._wrist_v4l2_worker,
                args=(sid, vidx),
                daemon=True,
            ).start()

        # Start V4L2 fallback threads for Orbbec Gemini 335 RGB + Depth (active only if vendor ROS2 topic is silent)
        orbbec_devs = discover_orbbec_v4l2_devices()
        if "rgbd_rgb" in orbbec_devs:
            vidx, _ = orbbec_devs["rgbd_rgb"]
            threading.Thread(
                target=self._orbbec_rgb_v4l2_worker,
                args=(vidx,),
                daemon=True,
            ).start()
        if "rgbd_depth" in orbbec_devs:
            vidx, _ = orbbec_devs["rgbd_depth"]
            threading.Thread(
                target=self._orbbec_depth_v4l2_worker,
                args=(vidx,),
                daemon=True,
            ).start()

    def stop_workers(self):
        self._stop.set()

    def _make_rgb_cb(self, sid: str, is_wrist: bool):
        slot = self.slots[sid]
        last_rgbd_enc_ms = [0]
        def cb(msg: CompressedImage):
            if msg.data:
                if is_wrist:
                    self._wrist_ros_rx[sid] = mono_ms()
                    slot.put(memoryview(msg.data).tobytes())
                elif sid == "rgbd_rgb":
                    now = mono_ms()
                    self._rgbd_rgb_ros_rx = now
                    # Throttle 180-deg decode/rotate/re-encode to ~10 Hz to keep Orin NX CPU low.
                    if now - last_rgbd_enc_ms[0] < 95:
                        return
                    last_rgbd_enc_ms[0] = now
                    raw_bytes = memoryview(msg.data).tobytes()
                    # X2 head Orbbec RGB-D is physically mounted upside-down (180 deg).
                    # Rectify upright once at the source so Console UI, LLM snapshots, and overlays all share one upright frame.
                    arr = np.frombuffer(raw_bytes, dtype=np.uint8)
                    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if img is not None:
                        img = cv2.rotate(img, cv2.ROTATE_180)
                        ok_enc, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 84])
                        if ok_enc:
                            h, w = img.shape[:2]
                            slot.put(enc.tobytes(), width=int(w), height=int(h))
                            return
                    slot.put(raw_bytes)
                else:
                    slot.put(memoryview(msg.data).tobytes())
        return cb

    def _orbbec_rgb_v4l2_worker(self, video_idx: int):
        slot = self.slots["rgbd_rgb"]
        # Give vendor ROS 2 publisher 2s after boot before engaging fallback
        time.sleep(2.0)
        cap = None
        while not self._stop.is_set():
            if mono_ms() - self._rgbd_rgb_ros_rx < 2500:
                if cap is not None:
                    cap.release()
                    cap = None
                time.sleep(0.5)
                continue
            if cap is None or not cap.isOpened():
                if not os.path.exists(f"/dev/video{video_idx}"):
                    time.sleep(3.0)
                    continue
                cap = cv2.VideoCapture(video_idx, cv2.CAP_V4L2)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_FPS, 10)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    slot.topic = f"/dev/video{video_idx} (Orbbec V4L2 fallback)"
                else:
                    cap.release()
                    cap = None
                    time.sleep(3.0)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                time.sleep(1.0)
                continue
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            ok_enc, enc = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            if ok_enc:
                h, w = frame.shape[:2]
                slot.put(enc.tobytes(), width=int(w), height=int(h))
            time.sleep(0.09)
        if cap is not None:
            cap.release()

    def _orbbec_depth_v4l2_worker(self, video_idx: int):
        slot = self.slots["rgbd_depth_color"]
        time.sleep(2.2)
        frame_bytes = 424 * 240 * 2
        proc = None
        while not self._stop.is_set():
            if mono_ms() - self._rgbd_depth_ros_rx < 2500:
                if proc is not None:
                    proc.terminate()
                    proc.wait(timeout=2)
                    proc = None
                time.sleep(0.5)
                continue
            if proc is None or proc.poll() is not None:
                try:
                    # Configure format & FPS in a separate command so v4l2-ctl does not
                    # print status text onto stdout before the raw binary Z16 frame stream.
                    subprocess.run(
                        [
                            "v4l2-ctl",
                            "-d",
                            f"/dev/video{video_idx}",
                            "--set-fmt-video=width=424,height=240,pixelformat=Z16 ",
                            "--set-parm=10",
                        ],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=3,
                        check=False,
                    )
                    proc = subprocess.Popen(
                        [
                            "v4l2-ctl",
                            "--silent",
                            "-d",
                            f"/dev/video{video_idx}",
                            "--stream-mmap",
                            "--stream-to=-",
                        ],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.DEVNULL,
                        bufsize=frame_bytes * 2,
                    )
                    slot.topic = f"/dev/video{video_idx} (Orbbec Z16 V4L2 fallback)"
                except Exception:
                    proc = None
                    time.sleep(2.0)
                    continue
            try:
                buf = proc.stdout.read(frame_bytes)
                if not buf or len(buf) < frame_bytes:
                    proc.terminate()
                    proc.wait(timeout=2)
                    proc = None
                    time.sleep(1.0)
                    continue
                with self._depth_raw_lock:
                    self._depth_raw = (424, 240, buf)
                    self._depth_raw_seq += 1
                    self._depth_raw_stamp_ms = mono_ms()
            except Exception:
                if proc is not None:
                    proc.terminate()
                    proc = None
                time.sleep(1.0)
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except Exception:
                proc.kill()

    def _wrist_v4l2_worker(self, sid: str, video_idx: int):
        slot = self.slots[sid]
        cap = None
        while not self._stop.is_set():
            # Yield cleanly to ROS 2 topic if vendor hal_camera is actively publishing wrist frames
            if mono_ms() - self._wrist_ros_rx.get(sid, 0) < 2000:
                if cap is not None:
                    cap.release()
                    cap = None
                time.sleep(0.25)
                continue
            if cap is None or not cap.isOpened():
                if not os.path.exists(f"/dev/video{video_idx}"):
                    time.sleep(3.0)
                    continue
                cap = cv2.VideoCapture(video_idx, cv2.CAP_V4L2)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_FPS, 10)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                else:
                    cap.release()
                    cap = None
                    time.sleep(3.0)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                time.sleep(1.0)
                continue
            ok_enc, enc = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
            if ok_enc:
                h, w = frame.shape[:2]
                slot.put(enc.tobytes(), width=int(w), height=int(h))
            time.sleep(0.08)
            time.sleep(0.08)  # ~10 FPS
        if cap is not None:
            cap.release()

    def _make_head_info_cb(self, cam_id: str):
        def cb(msg: CameraInfo):
            k = [float(x) for x in list(msg.k)] if hasattr(msg, "k") else []
            d = [float(x) for x in list(msg.d)] if hasattr(msg, "d") else []
            r = [float(x) for x in list(msg.r)] if hasattr(msg, "r") else []
            p = [float(x) for x in list(msg.p)] if hasattr(msg, "p") else []
            self._head_cam_infos[cam_id] = {
                "width": int(msg.width),
                "height": int(msg.height),
                "distortion_model": str(getattr(msg, "distortion_model", "") or ""),
                "k": k,
                "d": d,
                "r": r,
                "p": p,
                "fx": k[0] if len(k) >= 9 else None,
                "fy": k[4] if len(k) >= 9 else None,
                "cx": k[2] if len(k) >= 9 else None,
                "cy": k[5] if len(k) >= 9 else None,
                "stamp_ms": mono_ms(),
            }
        return cb

    def head_cameras_info_payload(self) -> dict:
        cams = {k: dict(v) for k, v in self._head_cam_infos.items()}
        baseline_m = None
        sr = cams.get("stereo_right")
        if sr and len(sr.get("p") or []) >= 12 and sr["p"][0] > 0:
            baseline_m = round(abs(float(sr["p"][3]) / float(sr["p"][0])), 6)
        return {
            "ok": True,
            "cameras": cams,
            "stereo_baseline_m": baseline_m,
        }

    def _on_depth_info(self, msg: CameraInfo):
        k = list(msg.k) if hasattr(msg, "k") else []
        fx = float(k[0]) if len(k) >= 9 and k[0] > 0 else None
        fy = float(k[4]) if len(k) >= 9 and k[4] > 0 else None
        cx = float(k[2]) if len(k) >= 9 else None
        cy = float(k[5]) if len(k) >= 9 else None
        d = [float(x) for x in list(msg.d)] if hasattr(msg, "d") else []
        self._depth_info = {
            "width": int(msg.width),
            "height": int(msg.height),
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
            "distortion_model": str(getattr(msg, "distortion_model", "") or ""),
            "d": d,
            "stamp_ms": mono_ms(),
            "estimated": False,
        }

    def _on_depth(self, msg: Image):
        if not msg.data or msg.width <= 0 or msg.height <= 0:
            return
        now = mono_ms()
        self._rgbd_depth_ros_rx = now
        with self._depth_raw_lock:
            self._depth_raw = (int(msg.width), int(msg.height), msg.data)
            self._depth_raw_seq += 1
            self._depth_raw_stamp_ms = now

    def raw_depth_png(self):
        with self._depth_raw_lock:
            raw = self._depth_raw
            seq = self._depth_raw_seq
            stamp_ms = self._depth_raw_stamp_ms
        if raw is None:
            return None, seq, None
        w, h, buf = raw
        # Rotate 180 deg upright in lockstep with rgbd_rgb and depth_camera_info (cx', cy')
        arr = cv2.rotate(np.frombuffer(buf, dtype=np.uint16).reshape((h, w)), cv2.ROTATE_180)
        ok, enc = cv2.imencode(".png", arr)
        if not ok:
            return None, seq, None
        age_ms = max(0, mono_ms() - stamp_ms) if stamp_ms > 0 else None
        return enc.tobytes(), seq, age_ms

    def depth_camera_info(self):
        if self._depth_info is not None and self._depth_info.get("fx"):
            info = dict(self._depth_info)
            w = float(info["width"])
            h = float(info["height"])
            if info.get("cx") is not None:
                info["cx"] = round((w - 1.0) - float(info["cx"]), 3)
            if info.get("cy") is not None:
                info["cy"] = round((h - 1.0) - float(info["cy"]), 3)
            info["upright_rectified"] = True
            return info
        with self._depth_raw_lock:
            raw = self._depth_raw
            stamp_ms = self._depth_raw_stamp_ms
        if raw is None:
            return None
        w, h, _ = raw
        # Orbbec Gemini 335 nominal depth FoV (~86 deg H) fallback when ROS CameraInfo is absent
        fx = round(w / (2.0 * np.tan(np.deg2rad(86.0) / 2.0)), 2)
        return {
            "width": int(w),
            "height": int(h),
            "fx": fx,
            "fy": fx,
            "cx": round((w - 1.0) / 2.0, 2),
            "cy": round((h - 1.0) / 2.0, 2),
            "distortion_model": "plumb_bob",
            "d": [0.0, 0.0, 0.0, 0.0, 0.0],
            "stamp_ms": stamp_ms,
            "estimated": True,
            "upright_rectified": True,
        }

    def _on_lidar(self, msg: PointCloud2):
        if not msg.data or msg.point_step <= 0:
            return
        x_off = y_off = z_off = None
        for f in msg.fields:
            if f.name == "x":
                x_off = int(f.offset)
            elif f.name == "y":
                y_off = int(f.offset)
            elif f.name == "z":
                z_off = int(f.offset)
        if x_off is None or y_off is None or z_off is None:
            return
        frame_id = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
        with self._lidar_raw_lock:
            self._lidar_raw = (int(msg.point_step), x_off, y_off, z_off, msg.data)
            self._lidar_frame_id = frame_id
            self._lidar_raw_seq += 1

    def _depth_worker(self):
        last_seq = 0
        slot = self.slots["rgbd_depth_color"]
        while not self._stop.is_set():
            with self._depth_raw_lock:
                seq = self._depth_raw_seq
                raw = self._depth_raw
            if seq == last_seq or raw is None:
                time.sleep(0.03)
                continue
            last_seq = seq
            try:
                w, h, buf = raw
                arr = cv2.rotate(np.frombuffer(buf, dtype=np.uint16).reshape((h, w)), cv2.ROTATE_180)
                valid_mask = (arr >= 200) & (arr <= 4000)
                valid_ratio = float(np.count_nonzero(valid_mask)) / float(arr.size)
                cy, cx = h // 2, w // 2
                patch = arr[max(0, cy - 10):min(h, cy + 10), max(0, cx - 10):min(w, cx + 10)]
                patch_valid = patch[(patch >= 200) & (patch <= 4000)]
                center_m = round(float(np.median(patch_valid)) / 1000.0, 3) if patch_valid.size > 0 else None
                sub = arr[::4, ::4]
                sub_valid = sub[(sub >= 200) & (sub <= 4000)]
                min_valid_m = round(float(np.percentile(sub_valid, 2)) / 1000.0, 3) if sub_valid.size > 0 else None

                small = cv2.resize(arr, (424, 240), interpolation=cv2.INTER_NEAREST)
                invalid = small == 0
                clipped = np.clip(small, 200, 4000).astype(np.float32)
                norm = ((clipped - 200.0) * (255.0 / 3800.0)).astype(np.uint8)
                color = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
                color[invalid] = (0, 0, 0)
                ok, enc = cv2.imencode(".jpg", color, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    slot.put(
                        enc.tobytes(),
                        width=424,
                        height=240,
                        extra={
                            "center_m": center_m,
                            "min_valid_m": min_valid_m,
                            "valid_ratio": round(valid_ratio, 3),
                        },
                    )
            except Exception as exc:
                sys.stderr.write(f"x2_media_bridge depth error: {exc}\n")
                sys.stderr.flush()
            time.sleep(0.12)

    def _lidar_worker(self):
        last_seq = 0
        while not self._stop.is_set():
            with self._lidar_raw_lock:
                seq = self._lidar_raw_seq
                raw = self._lidar_raw
                frame_id = self._lidar_frame_id
            if seq == last_seq or raw is None:
                time.sleep(0.03)
                continue
            last_seq = seq
            try:
                step, x_off, y_off, z_off, buf = raw
                n = len(buf) // step
                if n <= 0:
                    continue
                dt = np.dtype({
                    "names": ["x", "y", "z"],
                    "formats": ["<f4", "<f4", "<f4"],
                    "offsets": [x_off, y_off, z_off],
                    "itemsize": step,
                })
                pts = np.frombuffer(buf[: n * step], dtype=dt)
                x_all = pts["x"]
                y_all = pts["y"]
                z_all = pts["z"]
                finite = np.isfinite(x_all) & np.isfinite(y_all) & np.isfinite(z_all)
                mask = finite & (z_all >= -0.35) & (z_all <= 1.20)
                x = x_all[mask]
                y = y_all[mask]
                z = z_all[mask]
                r2 = x * x + y * y
                valid_r = (r2 >= 0.22 * 0.22) & (r2 <= 12.0 * 12.0)
                x = x[valid_r]
                y = y[valid_r]
                z = z[valid_r]
                r = np.sqrt(r2[valid_r])

                # Near-field 3D obstacle voxels (3cm grid) for arm collision avoidance;
                # exclude r < 0.24m around chest LiDAR housing/bezel (same self-mask as BEV).
                near_r2 = x_all * x_all + y_all * y_all
                near_mask = (
                    finite
                    & (near_r2 >= 0.24 * 0.24)
                    & (x_all >= 0.15) & (x_all <= 1.20)
                    & (y_all >= -0.85) & (y_all <= 0.85)
                    & (z_all >= -0.45) & (z_all <= 0.80)
                )
                nx, ny, nz = x_all[near_mask], y_all[near_mask], z_all[near_mask]
                if nx.size > 0:
                    vx = np.floor(nx / 0.03).astype(np.int32)
                    vy = np.floor(ny / 0.03).astype(np.int32)
                    vz = np.floor(nz / 0.03).astype(np.int32)
                    vkeys = (
                        (vx.astype(np.int64) & 0xFFFFF) << 40
                    ) | (
                        (vy.astype(np.int64) & 0xFFFFF) << 20
                    ) | (
                        vz.astype(np.int64) & 0xFFFFF
                    )
                    _, vidx = np.unique(vkeys, return_index=True)
                    if vidx.size > 1200:
                        stride3 = max(1, vidx.size // 1200)
                        vidx = vidx[::stride3][:1200]
                    xm3 = np.clip(np.round(nx[vidx] * 1000.0), -32000, 32000).astype(np.int16)
                    ym3 = np.clip(np.round(ny[vidx] * 1000.0), -32000, 32000).astype(np.int16)
                    zm3 = np.clip(np.round(nz[vidx] * 1000.0), -32000, 32000).astype(np.int16)
                    flat3 = np.empty(xm3.size * 3, dtype=np.int16)
                    flat3[0::3] = xm3
                    flat3[1::3] = ym3
                    flat3[2::3] = zm3
                    obs3d_mm = flat3.tolist()
                else:
                    obs3d_mm = []

                def sector_min(cond):
                    vals = r[cond]
                    if vals.size == 0:
                        return None
                    return round(float(np.percentile(vals, 1)), 2)

                nearest = {
                    "front": sector_min((x > 0.0) & (np.abs(y) <= x)),
                    "rear": sector_min((x < 0.0) & (np.abs(y) <= -x)),
                    "left": sector_min((y > 0.0) & (np.abs(x) < y)),
                    "right": sector_min((y < 0.0) & (np.abs(x) < -y)),
                }

                if x.size > 0:
                    gx = np.floor(x * 20.0).astype(np.int32)
                    gy = np.floor(y * 20.0).astype(np.int32)
                    keys = (gx.astype(np.int64) << 32) ^ (gy.astype(np.int64) & 0xFFFFFFFF)
                    _, idx = np.unique(keys, return_index=True)
                    if idx.size > 1500:
                        stride = max(1, idx.size // 1500)
                        idx = idx[::stride][:1500]
                    xm = np.clip(np.round(x[idx] * 1000.0), -32000, 32000).astype(np.int16)
                    ym = np.clip(np.round(y[idx] * 1000.0), -32000, 32000).astype(np.int16)
                    flat = np.empty(xm.size * 2, dtype=np.int16)
                    flat[0::2] = xm
                    flat[1::2] = ym
                    points_mm = flat.tolist()
                else:
                    points_mm = []

                now = mono_ms()
                with self._bev_cond:
                    self._bev_seq += 1
                    self._bev_stamp_ms = now
                    self._bev_raw_points = int(n)
                    self._bev_points_mm = points_mm
                    self._obs3d_points_mm = obs3d_mm
                    self._obs3d_frame_id = frame_id
                    self._bev_nearest = nearest
                    self._bev_timestamps.append(now)
                    self._bev_cond.notify_all()
            except Exception as exc:
                sys.stderr.write(f"x2_media_bridge lidar error: {exc}\n")
                sys.stderr.flush()
            time.sleep(0.12)

    def bev_payload(self) -> dict:
        now = mono_ms()
        with self._bev_lock:
            age = (now - self._bev_stamp_ms) if self._bev_stamp_ms > 0 else None
            ts = list(self._bev_timestamps)
            fps = 0.0
            if len(ts) >= 2 and (now - ts[-1]) <= 2500:
                span = (ts[-1] - ts[0]) / 1000.0
                if span > 0.001:
                    fps = round((len(ts) - 1) / span, 2)
            return {
                "seq": self._bev_seq,
                "stamp_ms": self._bev_stamp_ms,
                "age_ms": age,
                "stale": age is None or age > 2000,
                "fps": fps,
                "raw_points": self._bev_raw_points,
                "bev_points": len(self._bev_points_mm) // 2,
                "nearest_m": dict(self._bev_nearest),
                "points_mm": list(self._bev_points_mm),
            }

    def obstacles_3d_payload(self) -> dict:
        now = mono_ms()
        with self._bev_lock:
            age = (now - self._bev_stamp_ms) if self._bev_stamp_ms > 0 else None
            return {
                "ok": True,
                "seq": self._bev_seq,
                "stamp_ms": self._bev_stamp_ms,
                "age_ms": age,
                "stale": age is None or age > 2000,
                "frame_id": self._obs3d_frame_id or "lidar_chest_front",
                "voxel_m": 0.03,
                "point_count": len(self._obs3d_points_mm) // 3,
                "points_mm": list(self._obs3d_points_mm),
            }

    def health_payload(self) -> dict:
        now = mono_ms()
        vision = [self.slots[sid].health(now) for sid in ALL_VISION_ORDER]
        bev = self.bev_payload()
        lidar = {
            "topic": self.lidar_topic,
            "fps": bev["fps"],
            "age_ms": bev["age_ms"],
            "stale": bev["stale"],
            "seq": bev["seq"],
            "raw_points": bev["raw_points"],
            "bev_points": bev["bev_points"],
            "nearest_m": bev["nearest_m"],
        }
        return {"ok": True, "vision": vision, "lidar": lidar}


def draw_norm1000_grid(img: np.ndarray) -> np.ndarray:
    """Overlay a lightweight 0..1000 normalized coordinate reference grid for VLM grounding."""
    h, w = img.shape[:2]
    overlay = img.copy()
    # Subtle cyan grid lines every 100 norm1000 units; slightly brighter at 500 center cross
    for step in range(100, 1000, 100):
        x = int(round(w * step / 1000.0))
        y = int(round(h * step / 1000.0))
        is_mid = step == 500
        color = (0, 255, 255) if is_mid else (210, 220, 80)
        thickness = 1
        cv2.line(overlay, (x, 0), (x, h - 1), color, thickness, cv2.LINE_AA)
        cv2.line(overlay, (0, y), (w - 1, y), color, thickness, cv2.LINE_AA)
    blended = cv2.addWeighted(overlay, 0.34, img, 0.66, 0.0)
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = max(0.32, min(0.45, w / 1600.0))
    for step in range(100, 1000, 100):
        x = int(round(w * step / 1000.0))
        y = int(round(h * step / 1000.0))
        label = str(step)
        # Top edge X labels (with dark halo for legibility)
        cv2.putText(blended, label, (max(2, x - 12), 14), font, scale, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(blended, label, (max(2, x - 12), 14), font, scale, (0, 255, 255), 1, cv2.LINE_AA)
        # Left edge Y labels
        cv2.putText(blended, label, (3, max(16, y + 4)), font, scale, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(blended, label, (3, max(16, y + 4)), font, scale, (0, 255, 255), 1, cv2.LINE_AA)
    return blended


def draw_wrist_grasp_reticle(img: np.ndarray) -> np.ndarray:
    """Draw OmniPicker grasp-mouth target crosshair at nominal (500, 450) on upright wrist D405 frames."""
    h, w = img.shape[:2]
    cx = int(round(w * 0.50))
    cy = int(round(h * 0.45))
    arm_len = max(16, int(round(min(w, h) * 0.08)))
    box_hw = max(24, int(round(w * 0.14)))
    box_hh = max(20, int(round(h * 0.12)))
    color = (60, 255, 120)
    cv2.rectangle(img, (cx - box_hw, cy - box_hh), (cx + box_hw, cy + box_hh), color, 1, cv2.LINE_AA)
    cv2.line(img, (cx - arm_len, cy), (cx + arm_len, cy), color, 2, cv2.LINE_AA)
    cv2.line(img, (cx, cy - arm_len), (cx, cy + arm_len), color, 2, cv2.LINE_AA)
    cv2.circle(img, (cx, cy), 4, (0, 220, 255), -1, cv2.LINE_AA)
    cv2.putText(
        img,
        "GRASP(500,450)",
        (max(4, cx - box_hw), max(16, cy - box_hh - 6)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        color,
        1,
        cv2.LINE_AA,
    )
    return img


def prepare_llm_frame(
    jpeg_bytes: bytes,
    max_width: int,
    rotate_180: bool = False,
    coord_grid: bool = False,
    wrist_reticle: bool = False,
    quality: int = 82,
) -> tuple[bytes, int, int]:
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return jpeg_bytes, 0, 0
    if rotate_180:
        img = cv2.rotate(img, cv2.ROTATE_180)
    h, w = img.shape[:2]
    if max_width > 0 and w > max_width:
        new_h = max(1, int(round(h * (max_width / float(w)))))
        img = cv2.resize(img, (max_width, new_h), interpolation=cv2.INTER_AREA)
        h, w = img.shape[:2]
    if coord_grid:
        img = draw_norm1000_grid(img)
    if wrist_reticle:
        img = draw_wrist_grasp_reticle(img)
    ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    return (enc.tobytes() if ok else jpeg_bytes), w, h


def maybe_resize_jpeg(jpeg_bytes: bytes, target_width: int, quality: int = 74) -> bytes:
    if target_width <= 0:
        return jpeg_bytes
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return jpeg_bytes
    h, w = img.shape[:2]
    if w <= target_width:
        return jpeg_bytes
    new_h = max(1, int(round(h * (target_width / float(w)))))
    resized = cv2.resize(img, (target_width, new_h), interpolation=cv2.INTER_AREA)
    ok, enc = cv2.imencode(".jpg", resized, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    return enc.tobytes() if ok else jpeg_bytes


def make_handler(media: X2MediaNode):
    class MediaHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format, *args):
            return

        def _send_json(self, code: int, obj: dict):
            body = json.dumps(obj, separators=(",", ":")).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path == "/health":
                self._send_json(200, media.health_payload())
                return

            if path == "/v1/x2/lidar/bev":
                self._send_json(200, media.bev_payload())
                return

            if path == "/v1/x2/lidar/obstacles_3d":
                self._send_json(200, media.obstacles_3d_payload())
                return

            # Multiplexed single-connection SSE stream for ALL 8 cameras + 3D LiDAR BEV!
            if path == "/v1/x2/media/stream":
                fps = 6.0
                width = 384
                if "fps" in qs:
                    try:
                        fps = max(1.0, min(12.0, float(qs["fps"][0])))
                    except ValueError:
                        pass
                if "width" in qs:
                    try:
                        width = max(160, min(960, int(qs["width"][0])))
                    except ValueError:
                        pass
                period = 1.0 / fps
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Connection", "close")
                self.end_headers()
                last_seqs = {sid: 0 for sid in ALL_VISION_ORDER}
                last_bev_seq = 0
                try:
                    while not media._stop.is_set():
                        t0 = time.monotonic()
                        now_ms = mono_ms()
                        frames_out = {}
                        for sid in ALL_VISION_ORDER:
                            slot = media.slots[sid]
                            jpeg, seq, stamp_ms = slot.snapshot()
                            if jpeg is not None and seq != last_seqs[sid]:
                                last_seqs[sid] = seq
                                data = maybe_resize_jpeg(jpeg, width if sid != "rgbd_depth_color" else 0, quality=72)
                                frames_out[sid] = {
                                    "seq": seq,
                                    "age_ms": max(0, now_ms - stamp_ms),
                                    "fps": slot.fps(now_ms),
                                    "b64": base64.b64encode(data).decode("ascii"),
                                }
                        bev = media.bev_payload()
                        bev_out = None
                        if bev["seq"] != last_bev_seq:
                            last_bev_seq = bev["seq"]
                            bev_out = bev
                        if frames_out or bev_out is not None:
                            packet = {"frames": frames_out, "lidar": bev_out}
                            chunk = f"data: {json.dumps(packet, separators=(',', ':'))}\n\n".encode("utf-8")
                            self.wfile.write(chunk)
                            self.wfile.flush()
                        else:
                            self.wfile.write(b": keepalive\n\n")
                            self.wfile.flush()
                        elapsed = time.monotonic() - t0
                        if elapsed < period:
                            time.sleep(period - elapsed)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                return

            if path == "/v1/x2/lidar/stream":
                fps = 8.0
                if "fps" in qs:
                    try:
                        fps = max(1.0, min(15.0, float(qs["fps"][0])))
                    except ValueError:
                        pass
                interval = 1.0 / fps
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Connection", "close")
                self.end_headers()
                try:
                    while not media._stop.is_set():
                        payload = json.dumps(media.bev_payload(), separators=(",", ":"))
                        chunk = f"data: {payload}\n\n".encode("utf-8")
                        self.wfile.write(chunk)
                        self.wfile.flush()
                        time.sleep(interval)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                return

            if path == "/v1/x2/vision/rgbd_depth/raw":
                png_bytes, seq, age_ms = media.raw_depth_png()
                if png_bytes is None:
                    self._send_json(503, {"error": "depth_raw_unavailable"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("X-Frame-Seq", str(seq))
                if age_ms is not None:
                    self.send_header("X-Frame-Age-Ms", str(age_ms))
                self.send_header("Content-Length", str(len(png_bytes)))
                self.end_headers()
                self.wfile.write(png_bytes)
                return

            if path == "/v1/x2/vision/rgbd_depth/info":
                info = media.depth_camera_info()
                if info is None:
                    self._send_json(503, {"error": "depth_camera_info_unavailable"})
                    return
                self._send_json(200, info)
                return

            if path == "/v1/x2/vision/head_cameras/info":
                self._send_json(200, media.head_cameras_info_payload())
                return

            if path == "/v1/x2/vision/llm_snapshot":
                cams_raw = qs.get("cameras", ["front_center,stereo_left,stereo_right"])[0]
                requested = [c.strip() for c in cams_raw.split(",") if c.strip()]
                if not requested:
                    requested = ["front_center", "stereo_left", "stereo_right"]
                max_w = 640
                if "max_w" in qs:
                    try:
                        max_w = max(240, min(1280, int(qs["max_w"][0])))
                    except ValueError:
                        pass
                quality = 82
                if "quality" in qs:
                    try:
                        quality = max(55, min(95, int(qs["quality"][0])))
                    except ValueError:
                        pass
                grid_on = qs.get("grid", ["1"])[0] not in ("0", "false", "False")
                rotate_rgbd = qs.get("rotate_rgbd", ["1"])[0] not in ("0", "false", "False")

                now_ms = mono_ms()
                frames_out = []
                for sid in requested[:6]:
                    slot = media.slots.get(sid)
                    if slot is None:
                        continue
                    jpeg, seq, stamp_ms = slot.snapshot()
                    if jpeg is None:
                        continue
                    age_ms = max(0, now_ms - stamp_ms)
                    is_rgbd = sid == "rgbd_rgb"
                    is_wrist = sid in ("wrist_left_rgb", "wrist_right_rgb")
                    cam_max_w = min(max_w, 480) if is_wrist else max_w
                    # rgbd_rgb is already rectified 180 deg upright at ingestion; wrist cameras are natively upright
                    do_rot = False
                    # Overlay 0..1000 coordinate grid on all head recognition/stereo eyes AND wrist cameras
                    do_grid = grid_on and sid in (
                        "front_center",
                        "stereo_left",
                        "stereo_right",
                        "rgbd_rgb",
                        "wrist_left_rgb",
                        "wrist_right_rgb",
                    )
                    data, fw, fh = prepare_llm_frame(
                        jpeg,
                        max_width=cam_max_w,
                        rotate_180=do_rot,
                        coord_grid=do_grid,
                        wrist_reticle=is_wrist,
                        quality=quality,
                    )
                    frames_out.append(
                        {
                            "camera": sid,
                            "label": slot.label,
                            "seq": seq,
                            "age_ms": age_ms,
                            "width": fw,
                            "height": fh,
                            "rectified_180": is_rgbd,
                            "coord_grid": do_grid,
                            "mime_type": "image/jpeg",
                            "b64": base64.b64encode(data).decode("ascii"),
                        }
                    )
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "ts_ms": now_ms,
                        "frames": frames_out,
                    },
                )
                return

            parts = [p for p in path.split("/") if p]
            if len(parts) == 5 and parts[:3] == ["v1", "x2", "vision"]:
                stream_id, tail = parts[3], parts[4]
                slot = media.slots.get(stream_id)
                if slot is None:
                    self._send_json(404, {"error": "unknown_vision_stream"})
                    return
                width = 0
                if "width" in qs:
                    try:
                        width = max(0, min(1920, int(qs["width"][0])))
                    except ValueError:
                        pass
                if tail == "frame.jpg":
                    jpeg, seq, stamp_ms = slot.snapshot()
                    if jpeg is None:
                        self._send_json(503, {"error": "vision_frame_unavailable", "stream": stream_id})
                        return
                    data = maybe_resize_jpeg(jpeg, width)
                    age_ms = max(0, mono_ms() - stamp_ms)
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("X-Content-Type-Options", "nosniff")
                    self.send_header("X-Frame-Seq", str(seq))
                    self.send_header("X-Frame-Age-Ms", str(age_ms))
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return

                if tail == "stream.mjpeg":
                    fps = 8.0
                    if "fps" in qs:
                        try:
                            fps = max(1.0, min(15.0, float(qs["fps"][0])))
                        except ValueError:
                            pass
                    min_period = 1.0 / fps
                    boundary = b"x2mjpegframe"
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=x2mjpegframe")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("X-Content-Type-Options", "nosniff")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    last_seq = 0
                    last_sent = 0.0
                    try:
                        while not media._stop.is_set():
                            jpeg, seq, _ = slot.wait_next(last_seq, timeout_s=0.5)
                            if jpeg is None or seq == last_seq:
                                continue
                            now_t = time.monotonic()
                            wait = min_period - (now_t - last_sent)
                            if wait > 0.0:
                                time.sleep(wait)
                                jpeg, seq, _ = slot.snapshot()
                                if jpeg is None:
                                    continue
                            last_seq = seq
                            last_sent = time.monotonic()
                            data = maybe_resize_jpeg(jpeg, width)
                            header = (
                                b"--" + boundary + b"\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                b"Content-Length: " + str(len(data)).encode("ascii") + b"\r\n\r\n"
                            )
                            self.wfile.write(header)
                            self.wfile.write(data)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

            self._send_json(404, {"error": "not_found"})

    return MediaHandler


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9741)
    parser.add_argument(
        "--lidar-topic",
        default="/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling",
    )
    args = parser.parse_args()

    rclpy.init(args=None)
    media = X2MediaNode(lidar_topic=args.lidar_topic)
    executor = SingleThreadedExecutor()
    executor.add_node(media)

    def spin_ros():
        try:
            while rclpy.ok() and not media._stop.is_set():
                executor.spin_once(timeout_sec=0.02)
        except Exception:
            pass

    ros_thread = threading.Thread(target=spin_ros, daemon=True)
    ros_thread.start()

    server = ReusableThreadingHTTPServer((args.host, args.port), make_handler(media))
    stopping = False

    def handle_sig(_sig, _frame):
        nonlocal stopping
        if not stopping:
            stopping = True
            media.stop_workers()
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)
    try:
        server.serve_forever()
    finally:
        media.stop_workers()
        server.server_close()
        executor.shutdown()
        media.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

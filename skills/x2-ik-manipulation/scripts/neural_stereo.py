#!/usr/bin/env python3
"""Plan A: Virtual-Pinhole Central Crop Rectification + TensorRT 10.7 Neural Stereo
(NVIDIA C-Fast-FoundationStereo 480x736 FP16) for Lingxi X2 Orin NX.

Key improvements over full-frame fisheye OpenCV SGBM:
1. Central Virtual-Pinhole Rectification (`prepare_virtual_pinhole_stereo`):
   Instead of flattening the entire 156x120 deg fisheye image (which compresses the center and
   severely warps edges), projects the central manipulation window (~88 deg H x 64 deg V) onto
   an undistorted virtual pinhole stereo pair (736x480) with dynamic vertical/horizontal principal
   point shift so both low, eye-level, and upper shelves (0.3m .. 1.65m+) stay centered with
   strictly horizontal epipolar lines (v_L == v_R, u_L - u_R = fx_v * B / Z).
2. Zero-dependency TensorRT 10.7 GPU runner (`TrtFastFoundationStereo`):
   Uses native `tensorrt` + `ctypes` (`libcudart.so.12`) — zero pycuda / torch / onnxruntime
   dependencies on Jetson Orin NX. Runs on-demand during stationary picking (~35-60ms inference)
   with ImageNet RGB normalization and photometric left-right warp consistency confidence.
3. Graceful fallback: returns None cleanly when TRT engine or GPU is unavailable so callers can
   fall back seamlessly to virtual-pinhole StereoSGBM+WLS + ZNCC+LRC.
"""
from __future__ import annotations

import ctypes
import math
import os
from pathlib import Path
import time
import numpy as np

# ImageNet RGB normalization constants (in 0..255 pixel scale) for NVIDIA C-Fast-FoundationStereo
_IMAGENET_MEAN_255 = np.array([123.675, 116.28, 103.53], dtype=np.float32).reshape(1, 1, 3)
_IMAGENET_STD_255 = np.array([58.395, 57.12, 57.375], dtype=np.float32).reshape(1, 1, 3)

_CUDA_MEMCPY_H2D = 1
_CUDA_MEMCPY_D2H = 2

_ENGINE_CACHE: dict[str, "TrtFastFoundationStereo"] = {}


def _load_cudart():
    for name in ("libcudart.so.12", "libcudart.so", "/usr/local/cuda/lib64/libcudart.so.12", "/usr/local/cuda/lib64/libcudart.so"):
        try:
            lib = ctypes.CDLL(name)
            lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
            lib.cudaMalloc.restype = ctypes.c_int
            lib.cudaFree.argtypes = [ctypes.c_void_p]
            lib.cudaFree.restype = ctypes.c_int
            lib.cudaMemcpyAsync.argtypes = [
                ctypes.c_void_p,
                ctypes.c_void_p,
                ctypes.c_size_t,
                ctypes.c_int,
                ctypes.c_void_p,
            ]
            lib.cudaMemcpyAsync.restype = ctypes.c_int
            lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
            lib.cudaStreamCreate.restype = ctypes.c_int
            lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
            lib.cudaStreamSynchronize.restype = ctypes.c_int
            lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
            lib.cudaStreamDestroy.restype = ctypes.c_int
            return lib
        except OSError:
            continue
    return None


def resolve_stereo_engine_path(cfg: dict | None = None) -> Path | None:
    """Resolve TensorRT engine file path from env, ik_config.yaml, or standard X2 model directory."""
    candidates: list[str] = []
    env_p = os.environ.get("X2_STEREO_TRT_ENGINE", "").strip()
    if env_p:
        candidates.append(env_p)
    if isinstance(cfg, dict):
        st_cfg = cfg.get("neural_stereo") or {}
        if st_cfg.get("engine_path"):
            candidates.append(str(st_cfg["engine_path"]))
    candidates.extend(
        [
            "/home/agi/embodied_edge/models/stereo/fast_foundationstereo_320x480_fp16.engine",
            "/home/agi/embodied_edge/models/stereo/fast_foundationstereo_480x736_fp16.engine",
            "/home/agi/embodied_edge/models/stereo/fast_foundationstereo.engine",
        ]
    )
    for c in candidates:
        p = Path(c)
        if p.is_file() and p.stat().st_size > 1024 * 1024:
            return p
    return None


def estimate_vertical_epipolar_shift(rect_L_gray: np.ndarray, rect_R_gray: np.ndarray, max_dv: int = 4) -> int:
    """Estimate global vertical epipolar residual (pixels) between rectified left/right frames."""
    h, w = rect_L_gray.shape[:2]
    y1, y2 = int(h * 0.15), int(h * 0.85)
    x1, x2 = int(w * 0.15), int(w * 0.85)
    prof_L = rect_L_gray[y1:y2, x1:x2].astype(np.float32).mean(axis=1)
    prof_R = rect_R_gray[y1:y2, x1:x2].astype(np.float32).mean(axis=1)
    dL = np.diff(prof_L)
    dR = np.diff(prof_R)
    n = dL.size
    if n < 20:
        return 0
    best_dv = 0
    best_score = -1e9
    for dv in range(-max_dv, max_dv + 1):
        if dv >= 0:
            a = dL[: n - dv]
            b = dR[dv:]
        else:
            a = dL[-dv:]
            b = dR[: n + dv]
        denom = float(np.linalg.norm(a) * np.linalg.norm(b))
        if denom < 1e-6:
            continue
        score = float(np.dot(a, b)) / denom
        if score > best_score:
            best_score = score
            best_dv = dv
    return int(best_dv)


def estimate_local_vertical_epipolar_shift(
    rect_L_gray: np.ndarray,
    rect_R_gray: np.ndarray,
    center_uv: tuple[float, float] | None = None,
    max_dv: int = 4,
) -> tuple[float, float, int]:
    """Estimate sub-pixel vertical epipolar residual (pixels) near target ROI, plus global integer dv.

    Returns `(dv_applied_subpx, peak_corr, dv_global_int)`.
    Positive dv means `rect_R` sits lower than `rect_L` so `rect_R` must be shifted upward by `-dv`.
    """
    dv_global = estimate_vertical_epipolar_shift(rect_L_gray, rect_R_gray, max_dv=max_dv)
    h, w = rect_L_gray.shape[:2]
    if center_uv is not None:
        cu, cv_p = float(center_uv[0]), float(center_uv[1])
        half_h = max(32, int(round(h * 0.34)))
        half_w = max(48, int(round(w * 0.36)))
        y1 = max(4, int(round(cv_p)) - half_h)
        y2 = min(h - 4, int(round(cv_p)) + half_h)
        x1 = max(4, int(round(cu)) - half_w)
        x2 = min(w - 4, int(round(cu)) + half_w)
    else:
        y1, y2 = int(h * 0.18), int(h * 0.82)
        x1, x2 = int(w * 0.18), int(w * 0.82)

    if (y2 - y1) < 28 or (x2 - x1) < 28:
        return float(dv_global), 0.0, int(dv_global)

    prof_L = rect_L_gray[y1:y2, x1:x2].astype(np.float32).mean(axis=1)
    prof_R = rect_R_gray[y1:y2, x1:x2].astype(np.float32).mean(axis=1)
    dL = np.diff(prof_L)
    dR = np.diff(prof_R)
    n = dL.size
    if n < 20:
        return float(dv_global), 0.0, int(dv_global)

    dvs = list(range(-max_dv, max_dv + 1))
    scores: list[float] = []
    for dv in dvs:
        if dv >= 0:
            a = dL[: n - dv]
            b = dR[dv:]
        else:
            a = dL[-dv:]
            b = dR[: n + dv]
        denom = float(np.linalg.norm(a) * np.linalg.norm(b))
        scores.append(float(np.dot(a, b)) / denom if denom >= 1e-6 else -1.0)

    best_idx = int(np.argmax(scores))
    best_dv = dvs[best_idx]
    best_sc = float(scores[best_idx])
    if best_sc < 0.30:
        return float(dv_global), round(best_sc, 4), int(dv_global)

    sub_dv = float(best_dv)
    if 0 < best_idx < len(scores) - 1:
        s_m = scores[best_idx - 1]
        s_0 = scores[best_idx]
        s_p = scores[best_idx + 1]
        denom_p = s_m - 2.0 * s_0 + s_p
        if denom_p < -1e-6:
            offset = float(np.clip(0.5 * (s_m - s_p) / denom_p, -0.5, 0.5))
            sub_dv = float(best_dv) + offset
    return float(np.clip(sub_dv, -float(max_dv), float(max_dv))), round(best_sc, 4), int(dv_global)


def compute_virtual_pitch_rotation(
    target_dir_rect: np.ndarray | None,
    max_pitch_rad: float = 0.95,
    deadband_deg: float = 4.0,
) -> tuple[np.ndarray, float]:
    """Compute a common rotation `R_x(theta)` around the rectified stereo baseline axis (+X).

    Because `R_x(theta) @ [B, 0, 0]^T == [B, 0, 0]^T`, rotating BOTH left and right rectified
    cameras by `R_x(theta)` preserves exact horizontal epipolar geometry (`v_L' == v_R'`,
    `u_L' - u_R' == fx_v * B / Z'`) while aiming the virtual optical axis directly at low
    tabletop (-45 deg) or upper-shelf (+30 deg) targets with zero oblique stretching and
    `cy_v = H / 2` centered for Fast-FoundationStereo.
    """
    if target_dir_rect is None:
        return np.eye(3, dtype=np.float64), 0.0
    d = np.asarray(target_dir_rect, dtype=np.float64).reshape(3)
    if d[2] <= 0.15:
        return np.eye(3, dtype=np.float64), 0.0
    theta = float(math.atan2(float(d[1]), float(d[2])))
    if abs(theta) < math.radians(deadband_deg):
        return np.eye(3, dtype=np.float64), 0.0
    theta = float(np.clip(theta, -max_pitch_rad, max_pitch_rad))
    c = math.cos(theta)
    s = math.sin(theta)
    R_x = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, c, -s],
            [0.0, s, c],
        ],
        dtype=np.float64,
    )
    return R_x, theta


def build_virtual_pinhole_matrix(
    out_w: int = 736,
    out_h: int = 480,
    fov_h_deg: float = 88.0,
    target_dir_rect: np.ndarray | None = None,
) -> np.ndarray:
    """Construct virtual rectified pinhole projection matrix P_virt (3x4) for Plan A.

    Using identical (fx_v, fy_v, cx_v, cy_v) for both rectified left and right cameras preserves
    exact horizontal epipolar geometry (v_L == v_R, disp = fx_v * B / Z) while dynamically
    shifting the window center (cx_v, cy_v) so eye-level, high-shelf, or low-table targets sit
    comfortably inside the undistorted pinhole crop.
    """
    fx_v = float(out_w) / (2.0 * math.tan(math.radians(max(42.0, min(115.0, fov_h_deg)) / 2.0)))
    fy_v = fx_v
    cx_v = 0.5 * float(out_w)
    cy_v = 0.5 * float(out_h)

    if target_dir_rect is not None:
        d = np.asarray(target_dir_rect, dtype=np.float64).reshape(3)
        if d[2] > 0.15:
            # Desired normalized coordinates in rectified frame
            nx = float(d[0] / d[2])
            ny = float(d[1] / d[2])
            # Shift principal point so target projects near image center, clamped to valid fisheye cone
            # u = fx_v * nx + cx_v == 0.5 * out_w => cx_v = 0.5 * out_w - fx_v * nx
            dx_shift = float(np.clip(-fx_v * nx, -0.35 * out_w, 0.35 * out_w))
            dy_shift = float(np.clip(-fy_v * ny, -0.48 * out_h, 0.48 * out_h))
            # Only shift when target is noticeably off-center (>10% of half-frame) to keep standard framing stable
            if abs(fx_v * nx) > 0.10 * (0.5 * out_w):
                cx_v = 0.5 * float(out_w) + dx_shift
            if abs(fy_v * ny) > 0.12 * (0.5 * out_h):
                cy_v = 0.5 * float(out_h) + dy_shift

    P = np.zeros((3, 4), dtype=np.float64)
    P[0, 0] = fx_v
    P[1, 1] = fy_v
    P[0, 2] = cx_v
    P[1, 2] = cy_v
    P[2, 2] = 1.0
    return P


def prepare_virtual_pinhole_stereo(
    img_sl: np.ndarray,
    img_sr: np.ndarray,
    info_sl: dict,
    info_sr: dict,
    out_w: int = 736,
    out_h: int = 480,
    fov_h_deg: float = 56.0,
    target_dir_rect: np.ndarray | None = None,
    virtual_pitch_rotate: bool = True,
) -> dict:
    """Rectify raw Kannala-Brandt fisheye stereo pair onto a distortion-free target-aimed virtual pinhole grid."""
    import cv2

    K_L = np.asarray(info_sl["k"], dtype=np.float64).reshape(3, 3)
    D_L = np.asarray(info_sl["d"][:4], dtype=np.float64).reshape(4, 1)
    R_L_factory = np.asarray(info_sl["r"], dtype=np.float64).reshape(3, 3) if len(info_sl.get("r") or []) == 9 else np.eye(3)

    K_R = np.asarray(info_sr["k"], dtype=np.float64).reshape(3, 3)
    D_R = np.asarray(info_sr["d"][:4], dtype=np.float64).reshape(4, 1)
    R_R_factory = np.asarray(info_sr["r"], dtype=np.float64).reshape(3, 3) if len(info_sr.get("r") or []) == 9 else np.eye(3)

    # Rotate BOTH rectified frames around stereo baseline (+X) so low tabletops (-45 deg) and upper shelves
    # sit dead-center at cy=H/2 with zero oblique stretch and strictly preserved horizontal epipolar lines!
    if virtual_pitch_rotate and target_dir_rect is not None:
        R_pitch, virtual_pitch_rad = compute_virtual_pitch_rotation(target_dir_rect)
        R_L = R_pitch @ R_L_factory
        R_R = R_pitch @ R_R_factory
        d_for_P = R_pitch @ np.asarray(target_dir_rect, dtype=np.float64).reshape(3)
    else:
        R_pitch = np.eye(3, dtype=np.float64)
        virtual_pitch_rad = 0.0
        R_L = R_L_factory
        R_R = R_R_factory
        d_for_P = target_dir_rect

    # Scale K if delivered JPEG frame resolution differs from CameraInfo nominal resolution
    raw_h, raw_w = img_sl.shape[:2]
    info_w = float(info_sl.get("width") or raw_w)
    info_h = float(info_sl.get("height") or raw_h)
    K_L_eff = K_L.copy()
    K_R_eff = K_R.copy()
    if abs(raw_w - info_w) > 1.0 or abs(raw_h - info_h) > 1.0:
        sx_i = float(raw_w) / max(1.0, info_w)
        sy_i = float(raw_h) / max(1.0, info_h)
        K_L_eff[0, :] *= sx_i
        K_L_eff[1, :] *= sy_i
        K_R_eff[0, :] *= sx_i
        K_R_eff[1, :] *= sy_i

    P_virt = build_virtual_pinhole_matrix(
        out_w=out_w,
        out_h=out_h,
        fov_h_deg=fov_h_deg,
        target_dir_rect=d_for_P,
    )

    map1_L, map2_L = cv2.fisheye.initUndistortRectifyMap(
        K_L_eff, D_L, R_L, P_virt[:3, :3], (out_w, out_h), cv2.CV_16SC2
    )
    map1_R, map2_R = cv2.fisheye.initUndistortRectifyMap(
        K_R_eff, D_R, R_R, P_virt[:3, :3], (out_w, out_h), cv2.CV_16SC2
    )
    rect_L_bgr = cv2.remap(img_sl, map1_L, map2_L, cv2.INTER_LINEAR)
    rect_R_bgr_raw = cv2.remap(img_sr, map1_R, map2_R, cv2.INTER_LINEAR)

    rect_L = cv2.cvtColor(rect_L_bgr, cv2.COLOR_BGR2GRAY)
    rect_R_raw = cv2.cvtColor(rect_R_bgr_raw, cv2.COLOR_BGR2GRAY)

    # Project target center into virtual pinhole to localize sub-pixel vertical epipolar estimation
    center_uv = (0.5 * out_w, 0.5 * out_h)
    if d_for_P is not None:
        dp = np.asarray(d_for_P, dtype=np.float64).reshape(3)
        if dp[2] > 0.15:
            center_uv = (
                float(P_virt[0, 0] * (dp[0] / dp[2]) + P_virt[0, 2]),
                float(P_virt[1, 1] * (dp[1] / dp[2]) + P_virt[1, 2]),
            )

    dv_local_subpx, dv_local_corr, dv_global = estimate_local_vertical_epipolar_shift(
        rect_L, rect_R_raw, center_uv=center_uv, max_dv=4
    )
    if abs(dv_local_subpx) > 0.05:
        M_shift = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, float(-dv_local_subpx)]], dtype=np.float32)
        rect_R_bgr = cv2.warpAffine(
            rect_R_bgr_raw, M_shift, (out_w, out_h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
        )
        rect_R = cv2.cvtColor(rect_R_bgr, cv2.COLOR_BGR2GRAY)
    else:
        rect_R_bgr = rect_R_bgr_raw
        rect_R = rect_R_raw

    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    clahe_L = clahe.apply(rect_L)
    clahe_R = clahe.apply(rect_R)

    gx_L = cv2.Sobel(rect_L, cv2.CV_32F, 1, 0, ksize=3)
    gy_L = cv2.Sobel(rect_L, cv2.CV_32F, 0, 1, ksize=3)
    grad_L = np.hypot(gx_L, gy_L)
    gx_R = cv2.Sobel(rect_R, cv2.CV_32F, 1, 0, ksize=3)
    gy_R = cv2.Sobel(rect_R, cv2.CV_32F, 0, 1, ksize=3)
    grad_R = np.hypot(gx_R, gy_R)

    return {
        "rect_L_bgr": rect_L_bgr,
        "rect_R_bgr": rect_R_bgr,
        "rect_L": rect_L,
        "rect_R": rect_R,
        "clahe_L": clahe_L,
        "clahe_R": clahe_R,
        "grad_L": grad_L,
        "grad_R": grad_R,
        "dv_global_px": int(dv_global),
        "dv_local_subpx": round(float(dv_local_subpx), 3),
        "dv_local_corr": round(float(dv_local_corr), 3),
        "virtual_pitch_rad": round(float(virtual_pitch_rad), 5),
        "virtual_pitch_deg": round(float(math.degrees(virtual_pitch_rad)), 2),
        "w_r": int(out_w),
        "h_r": int(out_h),
        "R_L": R_L,
        "R_L_factory": R_L_factory,
        "R_pitch": R_pitch,
        "K_L": K_L,
        "D_L": D_L,
        "P_L": P_virt,
        "fx_r": float(P_virt[0, 0]),
        "fy_r": float(P_virt[1, 1]),
        "cx_r": float(P_virt[0, 2]),
        "cy_r": float(P_virt[1, 2]),
        "virtual_pinhole": True,
        "fov_h_deg": float(fov_h_deg),
    }


def preprocess_fast_foundationstereo_bgr(img_bgr: np.ndarray, target_h: int = 480, target_w: int = 736) -> np.ndarray:
    """Convert BGR uint8 image to NCHW float32 ImageNet-normalized tensor (1, 3, H, W)."""
    import cv2

    if img_bgr.shape[0] != target_h or img_bgr.shape[1] != target_w:
        img_bgr = cv2.resize(img_bgr, (target_w, target_h), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB).astype(np.float32)
    norm = (rgb - _IMAGENET_MEAN_255) / _IMAGENET_STD_255
    nchw = np.transpose(norm, (2, 0, 1))[np.newaxis, ...]
    return np.ascontiguousarray(nchw, dtype=np.float32)


def compute_photometric_consistency_map(
    rect_L_gray: np.ndarray,
    rect_R_gray: np.ndarray,
    disp_px: np.ndarray,
) -> np.ndarray:
    """Compute local photometric consistency score [0..1] by warping rect_R back to rect_L via disp_px."""
    import cv2

    h, w = disp_px.shape[:2]
    xs = np.arange(w, dtype=np.float32)[None, :]
    ys = np.arange(h, dtype=np.float32)[:, None]
    map_x = (xs - disp_px).astype(np.float32)
    map_y = np.broadcast_to(ys, (h, w)).astype(np.float32)
    warped_R = cv2.remap(
        rect_R_gray.astype(np.float32),
        map_x,
        map_y,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=-1000.0,
    )
    in_bounds = (map_x >= 0.0) & (map_x <= float(w - 1)) & (warped_R > -500.0)
    # Use local mean-normalized absolute diff so exposure differences between L/R eyes do not penalize score
    k = (7, 7)
    mu_L = cv2.blur(rect_L_gray.astype(np.float32), k)
    mu_R = cv2.blur(np.where(in_bounds, warped_R, rect_L_gray.astype(np.float32)), k)
    diff = np.abs((rect_L_gray.astype(np.float32) - mu_L) - (warped_R - mu_R))
    mean_diff = cv2.blur(np.where(in_bounds, diff, 60.0), (5, 5))
    score = np.clip(1.0 - mean_diff / 45.0, 0.0, 1.0).astype(np.float32)
    score[~in_bounds] = 0.0
    return score


class TrtFastFoundationStereo:
    """Zero-dependency TensorRT 10.7 FP16 stereo runner using native tensorrt + ctypes libcudart."""

    def __init__(self, engine_path: str | Path) -> None:
        import tensorrt as trt

        self.engine_path = str(engine_path)
        self._cudart = _load_cudart()
        if self._cudart is None:
            raise RuntimeError("libcudart_unavailable")

        t0 = time.monotonic()
        self._logger = trt.Logger(trt.Logger.ERROR)
        self._runtime = trt.Runtime(self._logger)
        with open(self.engine_path, "rb") as f:
            engine_bytes = f.read()
        self._engine = self._runtime.deserialize_cuda_engine(engine_bytes)
        if self._engine is None:
            raise RuntimeError(f"failed_to_deserialize_trt_engine:{self.engine_path}")
        self._context = self._engine.create_execution_context()
        if self._context is None:
            raise RuntimeError("failed_to_create_trt_context")

        # Inspect IO tensors
        self.left_name = "left_image"
        self.right_name = "right_image"
        self.out_name = "disparity"
        self.input_h = 480
        self.input_w = 736

        inputs = []
        outputs = []
        for idx in range(self._engine.num_io_tensors):
            name = self._engine.get_tensor_name(idx)
            mode = self._engine.get_tensor_mode(name)
            shape = tuple(self._engine.get_tensor_shape(name))
            if mode == trt.TensorIOMode.INPUT:
                inputs.append((name, shape))
            else:
                outputs.append((name, shape))
        if len(inputs) >= 2:
            self.left_name = inputs[0][0]
            self.right_name = inputs[1][0]
            if len(inputs[0][1]) == 4 and inputs[0][1][2] > 0 and inputs[0][1][3] > 0:
                self.input_h = int(inputs[0][1][2])
                self.input_w = int(inputs[0][1][3])
        if outputs:
            self.out_name = outputs[0][0]

        self._context.set_input_shape(self.left_name, (1, 3, self.input_h, self.input_w))
        self._context.set_input_shape(self.right_name, (1, 3, self.input_h, self.input_w))

        self._in_nbytes = int(1 * 3 * self.input_h * self.input_w * 4)
        self._out_nbytes = int(1 * 1 * self.input_h * self.input_w * 4)

        self._d_left = ctypes.c_void_p()
        self._d_right = ctypes.c_void_p()
        self._d_out = ctypes.c_void_p()
        self._stream = ctypes.c_void_p()

        self._check_cuda(self._cudart.cudaMalloc(ctypes.byref(self._d_left), self._in_nbytes), "cudaMalloc(left)")
        self._check_cuda(self._cudart.cudaMalloc(ctypes.byref(self._d_right), self._in_nbytes), "cudaMalloc(right)")
        self._check_cuda(self._cudart.cudaMalloc(ctypes.byref(self._d_out), self._out_nbytes), "cudaMalloc(out)")
        self._check_cuda(self._cudart.cudaStreamCreate(ctypes.byref(self._stream)), "cudaStreamCreate")

        self._context.set_tensor_address(self.left_name, int(self._d_left.value))
        self._context.set_tensor_address(self.right_name, int(self._d_right.value))
        self._context.set_tensor_address(self.out_name, int(self._d_out.value))
        self.load_ms = round((time.monotonic() - t0) * 1000.0, 1)

    @staticmethod
    def _check_cuda(code: int, op: str) -> None:
        if int(code) != 0:
            raise RuntimeError(f"cuda_error:{op}:code={code}")

    def infer_disparity(self, rect_L_bgr: np.ndarray, rect_R_bgr: np.ndarray) -> tuple[np.ndarray, float]:
        """Run Fast-FoundationStereo FP16 inference and return (disparity_px (H, W) float32, infer_ms)."""
        t0 = time.monotonic()
        left_t = preprocess_fast_foundationstereo_bgr(rect_L_bgr, self.input_h, self.input_w)
        right_t = preprocess_fast_foundationstereo_bgr(rect_R_bgr, self.input_h, self.input_w)
        out_host = np.empty((1, 1, self.input_h, self.input_w), dtype=np.float32)

        self._check_cuda(
            self._cudart.cudaMemcpyAsync(
                self._d_left, left_t.ctypes.data_as(ctypes.c_void_p), self._in_nbytes, _CUDA_MEMCPY_H2D, self._stream
            ),
            "H2D(left)",
        )
        self._check_cuda(
            self._cudart.cudaMemcpyAsync(
                self._d_right, right_t.ctypes.data_as(ctypes.c_void_p), self._in_nbytes, _CUDA_MEMCPY_H2D, self._stream
            ),
            "H2D(right)",
        )
        ok = self._context.execute_async_v3(int(self._stream.value))
        if not ok:
            raise RuntimeError("trt_execute_async_v3_failed")
        self._check_cuda(
            self._cudart.cudaMemcpyAsync(
                out_host.ctypes.data_as(ctypes.c_void_p), self._d_out, self._out_nbytes, _CUDA_MEMCPY_D2H, self._stream
            ),
            "D2H(out)",
        )
        self._check_cuda(self._cudart.cudaStreamSynchronize(self._stream), "cudaStreamSynchronize")
        infer_ms = round((time.monotonic() - t0) * 1000.0, 1)
        return out_host[0, 0].copy(), infer_ms

    def close(self) -> None:
        if getattr(self, "_cudart", None) is None:
            return
        for ptr_name in ("_d_left", "_d_right", "_d_out"):
            ptr = getattr(self, ptr_name, None)
            if ptr is not None and ptr.value:
                self._cudart.cudaFree(ptr)
                setattr(self, ptr_name, ctypes.c_void_p())
        if getattr(self, "_stream", None) is not None and self._stream.value:
            self._cudart.cudaStreamDestroy(self._stream)
            self._stream = ctypes.c_void_p()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


def get_neural_stereo_runner(cfg: dict | None = None) -> TrtFastFoundationStereo | None:
    """Return cached TrtFastFoundationStereo runner if enabled and TRT engine is present, else None."""
    if isinstance(cfg, dict):
        st_cfg = cfg.get("neural_stereo") or {}
        if st_cfg.get("enabled") is False:
            return None
    engine_path = resolve_stereo_engine_path(cfg)
    if engine_path is None:
        return None
    key = str(engine_path)
    if key in _ENGINE_CACHE:
        return _ENGINE_CACHE[key]
    try:
        runner = TrtFastFoundationStereo(engine_path)
        _ENGINE_CACHE[key] = runner
        return runner
    except Exception:
        return None


def infer_disparity_via_rust_service(
    cc,
    rect_L_bgr: np.ndarray,
    rect_R_bgr: np.ndarray,
    target_h: int = 480,
    target_w: int = 736,
) -> dict | None:
    """Primary Plan A inference path: call the warm Rust `policy-runner` TensorRT 10.7 service
    via `control-core` (`POST /v1/x2/perception/stereo/infer_bgr`)."""
    import cv2
    import urllib.request

    if cc is None:
        return None
    l_img = rect_L_bgr
    r_img = rect_R_bgr
    if l_img.shape[0] != target_h or l_img.shape[1] != target_w:
        l_img = cv2.resize(l_img, (target_w, target_h), interpolation=cv2.INTER_LINEAR)
    if r_img.shape[0] != target_h or r_img.shape[1] != target_w:
        r_img = cv2.resize(r_img, (target_w, target_h), interpolation=cv2.INTER_LINEAR)

    payload = np.ascontiguousarray(l_img, dtype=np.uint8).tobytes() + np.ascontiguousarray(r_img, dtype=np.uint8).tobytes()
    url = cc._url("/v1/x2/perception/stereo/infer_bgr")
    req = urllib.request.Request(
        url,
        data=payload,
        headers={
            "Content-Type": "application/octet-stream",
            "X-Image-Width": str(target_w),
            "X-Image-Height": str(target_h),
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=16.0) as resp:
            if resp.status != 200:
                return None
            hdrs = {k.lower(): v for k, v in resp.headers.items()}
            raw = resp.read()
        dw = int(hdrs.get("x-disp-width", target_w))
        dh = int(hdrs.get("x-disp-height", target_h))
        if len(raw) != dw * dh * 4:
            return None
        disp = np.frombuffer(raw, dtype="<f4").reshape((dh, dw)).copy()
        infer_ms = float(hdrs.get("x-infer-ms", 0.0))
        load_ms = float(hdrs.get("x-load-ms", 0.0))
        backend = str(hdrs.get("x-backend", "rust_trt_stereo"))
        return {
            "disp_px": disp,
            "infer_ms": round(infer_ms, 2),
            "load_ms": round(load_ms, 1),
            "backend": backend,
        }
    except Exception:
        return None


def compute_neural_stereo_depth(
    stereo_ctx: dict,
    baseline_m: float,
    cfg: dict | None = None,
    runner: TrtFastFoundationStereo | None = None,
    cc=None,
) -> dict | None:
    """Run Plan A neural stereo on virtual-pinhole rectified stereo pair and return dense depth_ctx.

    Priority:
      1) Warm Rust `policy-runner` TensorRT 10.7 service via `control-core` (`/v1/x2/perception/stereo/infer_bgr`).
      2) Local in-process Python TensorRT fallback (when running standalone without `policy-runner`).
    """
    rect_L_bgr = stereo_ctx.get("rect_L_bgr")
    rect_R_bgr = stereo_ctx.get("rect_R_bgr")
    if rect_L_bgr is None or rect_R_bgr is None:
        return None

    h_r, w_r = int(stereo_ctx["h_r"]), int(stereo_ctx["w_r"])
    ns_cfg = (cfg or {}).get("neural_stereo") or {}
    if ns_cfg.get("enabled") is False:
        return None
    in_h = int(ns_cfg.get("input_height", 480))
    in_w = int(ns_cfg.get("input_width", 736))

    disp_px = None
    infer_ms = None
    load_ms = None
    backend = None
    engine_path = str(ns_cfg.get("engine_path") or "")

    # 1) Primary: warm Rust TensorRT service inside `policy-runner`
    if runner is None and cc is not None:
        rust_res = infer_disparity_via_rust_service(cc, rect_L_bgr, rect_R_bgr, target_h=in_h, target_w=in_w)
        if rust_res is not None:
            disp_px = rust_res["disp_px"]
            infer_ms = rust_res["infer_ms"]
            load_ms = rust_res["load_ms"]
            backend = rust_res["backend"]

    # 2) Fallback: local in-process TensorRT runner (only if Rust service is unavailable)
    if disp_px is None:
        if runner is None:
            runner = get_neural_stereo_runner(cfg)
        if runner is None:
            return None
        disp_px, infer_ms = runner.infer_disparity(rect_L_bgr, rect_R_bgr)
        load_ms = runner.load_ms
        backend = "python_trt_fallback"
        engine_path = runner.engine_path

    if disp_px.shape[0] != h_r or disp_px.shape[1] != w_r:
        import cv2

        sx = float(w_r) / max(1.0, float(disp_px.shape[1]))
        disp_px = cv2.resize(disp_px, (w_r, h_r), interpolation=cv2.INTER_LINEAR) * sx

    fx_r = float(stereo_ctx["fx_r"])
    min_depth_m = 0.18
    max_depth_m = 2.60
    min_disp = max(4.0, (fx_r * baseline_m) / max_depth_m)
    max_disp = (fx_r * baseline_m) / min_depth_m

    valid_mask = np.isfinite(disp_px) & (disp_px >= min_disp) & (disp_px <= max_disp)
    depth_m = np.zeros((h_r, w_r), dtype=np.float32)
    depth_m[valid_mask] = (float(fx_r * baseline_m) / disp_px[valid_mask]).astype(np.float32)
    valid_mask = valid_mask & (depth_m >= min_depth_m) & (depth_m <= max_depth_m)
    depth_m[~valid_mask] = 0.0

    photo_conf = compute_photometric_consistency_map(stereo_ctx["rect_L"], stereo_ctx["rect_R"], disp_px)
    return {
        "depth_m": depth_m,
        "disp_px": disp_px,
        "valid_mask": valid_mask,
        "photo_conf": photo_conf,
        "used_wls": False,
        "neural_stereo": True,
        "stereo_backend": backend,
        "engine_path": engine_path,
        "load_ms": load_ms,
        "infer_ms": infer_ms,
        "valid_ratio": round(float(np.mean(valid_mask)), 3),
    }

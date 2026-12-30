#!/usr/bin/env python3
"""3D Target Localization using Plan A + Plan B Joint Fusion on Lingxi X2 (Orin NX 16GB).

Joint Plan A + Plan B pipeline (works across low, eye-level, and upper shelves — ZERO dependency on
downward-tilted foot RGB-D, ZERO VLM hand-clicked two-view triangulation):
  - Plan A (Virtual-Pinhole Neural Stereo):
    1) Dynamic Central Virtual-Pinhole Rectification (`736x480`, ~88 deg H) from Kannala-Brandt
       fisheye `stereo_left/right` with vertical/horizontal principal-point shift + epipolar shift
       alignment so low, eye-level, and upper shelves stay distortion-free with high focal length.
    2) NVIDIA C-Fast-FoundationStereo FP16 TensorRT 10.7 GPU inference with photometric warp
       consistency gating (automatic graceful fallback to virtual-pinhole SGBM+WLS and ZNCC+LRC).
  - Plan B (Multi-Frame Vertical Chest E1R 3D LiDAR Fusion):
    3) Multi-frame voxel-centroid aggregated E1R cloud (`/v1/x2/lidar/dense_3d`, 120 deg VFOV)
       with live 14-DOF FK arm self-filtering.
    4) Target ray-cone 3D surface clustering + horizontal shelf/support plane RANSAC fitting +
       bottom-ray plane intersection (transparency-immune anchor for PET/glass bottles).
    5) Inverse-variance & tie-break Plan A + Plan B depth fusion with fail-closed confidence gating.

Legacy foot RGB-D path is preserved ONLY when `--camera rgbd_rgb` is explicitly requested.
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
import re
import sys
import urllib.error
import urllib.request
import numpy as np
import yaml

from common import (
    ARM_JOINT_NAMES,
    WAIST_JOINT_NAMES,
    ControlCoreHttp,
    append_probe_jsonl,
    extract_body_q_map,
    extract_waist_q_map,
    load_calibration_yaml,
    load_yaml_config,
    resolve_path,
)
from kinematics import build_x2_kinematics, make_transform
from lidar_fusion import (
    extract_lidar_ray_target_depth,
    fetch_dense_lidar_cloud,
    fit_support_plane_ransac,
    fuse_stereo_and_lidar_depth,
    intersect_bottom_ray_with_plane,
)
from neural_stereo import compute_neural_stereo_depth, prepare_virtual_pinhole_stereo


def _iqr_foreground_median(valid_m: np.ndarray, foreground_bias: bool) -> float:
    if foreground_bias and valid_m.size >= 4:
        cutoff = float(np.percentile(valid_m, 45))
        front = valid_m[valid_m <= cutoff + 0.04]
        if front.size >= 2:
            valid_m = front
    q1, med, q3 = np.percentile(valid_m, [25, 50, 75])
    iqr = max(float(q3 - q1), 0.008)
    inliers = valid_m[np.abs(valid_m - med) <= 1.5 * iqr]
    if inliers.size == 0:
        inliers = valid_m
    return float(np.median(inliers))


def robust_depth_m(
    depth_mm: np.ndarray,
    u: int,
    v: int,
    bbox_depth: list[int] | None = None,
) -> tuple[float, float, int, int]:
    """Adaptive multi-scale & bbox-aware depth sampling (used only for explicit rgbd_rgb legacy mode)."""
    h, w = depth_mm.shape[:2]
    base_r = max(10, int(round(min(h, w) * 0.015)))
    radii = []
    for r in (base_r, 24, 40, 64):
        if r not in radii:
            radii.append(r)

    for idx, radius in enumerate(radii):
        patch = depth_mm[
            max(0, v - radius):min(h, v + radius + 1),
            max(0, u - radius):min(w, u + radius + 1),
        ]
        valid = patch[(patch > 150) & (patch < 2500)].astype(np.float64) / 1000.0
        if valid.size >= 8:
            z_m = _iqr_foreground_median(valid, foreground_bias=(idx > 0))
            return z_m, float(valid.size / max(1, patch.size)), int(radius), int(valid.size)

    if bbox_depth and len(bbox_depth) == 4:
        x1, y1, x2, y2 = bbox_depth
        bw, bh = max(1, x2 - x1), max(1, y2 - y1)
        ix1 = max(0, int(round(x1 + bw * 0.15)))
        ix2 = min(w, int(round(x2 - bw * 0.15)))
        iy1 = max(0, int(round(y1 + bh * 0.15)))
        iy2 = min(h, int(round(y2 - bh * 0.15)))
        if ix2 > ix1 and iy2 > iy1:
            patch = depth_mm[iy1:iy2, ix1:ix2]
            valid = patch[(patch > 150) & (patch < 2500)].astype(np.float64) / 1000.0
            if valid.size >= 8:
                z_m = _iqr_foreground_median(valid, foreground_bias=True)
                return z_m, float(valid.size / max(1, patch.size)), -1, int(valid.size)

    raise RuntimeError(f"insufficient_valid_depth_pixels:pixel=({u},{v}),max_radius={radii[-1]}")


def _post_vlm(url: str, payload: dict, headers: dict, timeout_s: float = 35.0) -> dict:
    req = urllib.request.Request(
        url,
        data=json.dumps(payload).encode("utf-8"),
        headers=headers,
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8"))


def detect_2d_target(rgb_bytes: bytes, target_desc: str, width: int, height: int) -> dict:
    """Fallback Vision LLM 2D grounding when main LLM did not pass norm1000_point/bbox."""
    provider = os.environ.get("AGENT_VLM_PROVIDER", "openai_compat").strip()
    base_url = os.environ.get("AGENT_VLM_BASE_URL", "").strip().rstrip("/")
    model = os.environ.get("AGENT_VLM_MODEL", "").strip()
    api_key = os.environ.get("AGENT_VLM_API_KEY", "").strip()
    if not base_url or not model:
        raise RuntimeError(
            "vlm_not_configured: configure a vision-capable model in Console Agent Config or pass --norm1000-point"
        )

    b64 = base64.b64encode(rgb_bytes).decode("ascii")
    prompt = (
        f"Locate the object '{target_desc}' in this upright first-person robot image. "
        "Use normalized coordinates on a 0..1000 scale (0=left/top, 1000=right/bottom). "
        "Return ONLY valid JSON without markdown fences: "
        '{"found": true, "coord_scale": "norm1000", "u": <0..1000>, "v": <0..1000>, "bbox": [x1, y1, x2, y2], "confidence": <0..1>}. '
        'If not visible, return {"found": false, "confidence": 0.0}.'
    )

    if provider == "gemini_native":
        url = f"{base_url}/models/{model}:generateContent"
        payload = {
            "contents": [
                {
                    "role": "user",
                    "parts": [
                        {"text": prompt},
                        {"inlineData": {"mimeType": "image/jpeg", "data": b64}},
                    ],
                }
            ],
            "generationConfig": {
                "thinkingConfig": {"thinkingBudget": 0},
            },
        }
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["x-goog-api-key"] = api_key
        try:
            data = _post_vlm(url, payload, headers)
        except urllib.error.HTTPError as e:
            body = e.read().decode("utf-8", errors="replace")[:360]
            raise RuntimeError(f"vlm_http_{e.code}:{body}") from e
        parts = data["candidates"][0]["content"]["parts"]
        text = "\n".join(p.get("text", "") for p in parts if not p.get("thought"))
    else:
        url = base_url if base_url.endswith("/chat/completions") else f"{base_url}/chat/completions"
        payload = {
            "model": model,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": prompt},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    ],
                }
            ],
        }
        if provider != "amazon_bedrock" and ("aliyuncs.com" in base_url or "qwen" in model.lower()):
            payload["enable_thinking"] = False
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["Authorization"] = f"Bearer {api_key}"
        try:
            data = _post_vlm(url, payload, headers)
            text = data["choices"][0]["message"].get("content") or ""
        except urllib.error.HTTPError as e:
            err_body = e.read().decode("utf-8", errors="replace")[:360]
            if e.code in (400, 422) and "enable_thinking" in payload:
                payload.pop("enable_thinking", None)
                try:
                    data = _post_vlm(url, payload, headers)
                    text = data["choices"][0]["message"].get("content") or ""
                except urllib.error.HTTPError as e2:
                    b2 = e2.read().decode("utf-8", errors="replace")[:360]
                    raise RuntimeError(f"vlm_http_{e2.code}:{b2}") from e2
            else:
                raise RuntimeError(f"vlm_http_{e.code}:{err_body}") from e

    match = re.search(r"\{.*\}", text, re.S)
    if not match:
        raise RuntimeError(f"vlm_invalid_json:{text[:200]}")
    parsed = json.loads(match.group(0))
    if not parsed.get("found", True):
        raise RuntimeError(f"target_not_visible:{target_desc}")

    raw_u = float(parsed["u"])
    raw_v = float(parsed["v"])
    raw_bbox = parsed.get("bbox")
    scale = str(parsed.get("coord_scale") or "").lower()
    bbox_y_over = isinstance(raw_bbox, list) and len(raw_bbox) == 4 and max(float(raw_bbox[1]), float(raw_bbox[3])) > height
    is_norm1000 = (
        scale == "norm1000"
        or bbox_y_over
        or (raw_u <= 1000.0 and raw_v <= 1000.0 and (not scale or scale != "pixel"))
    )

    if is_norm1000:
        u = int(max(0, min(width - 1, round(raw_u * width / 1000.0))))
        v = int(max(0, min(height - 1, round(raw_v * height / 1000.0))))
        if isinstance(raw_bbox, list) and len(raw_bbox) == 4:
            bbox = [
                int(max(0, min(width - 1, round(float(raw_bbox[0]) * width / 1000.0)))),
                int(max(0, min(height - 1, round(float(raw_bbox[1]) * height / 1000.0)))),
                int(max(0, min(width - 1, round(float(raw_bbox[2]) * width / 1000.0)))),
                int(max(0, min(height - 1, round(float(raw_bbox[3]) * height / 1000.0)))),
            ]
        else:
            bbox = [max(0, u - 48), max(0, v - 48), min(width - 1, u + 48), min(height - 1, v + 48)]
    else:
        u = int(max(0, min(width - 1, round(raw_u))))
        v = int(max(0, min(height - 1, round(raw_v))))
        if isinstance(raw_bbox, list) and len(raw_bbox) == 4:
            bbox = [
                int(max(0, min(width - 1, round(float(raw_bbox[0]))))),
                int(max(0, min(height - 1, round(float(raw_bbox[1]))))),
                int(max(0, min(width - 1, round(float(raw_bbox[2]))))),
                int(max(0, min(height - 1, round(float(raw_bbox[3]))))),
            ]
        else:
            bbox = [max(0, u - 48), max(0, v - 48), min(width - 1, u + 48), min(height - 1, v + 48)]
    return {"u": u, "v": v, "bbox": bbox, "confidence": float(parsed.get("confidence", 0.85))}


def load_extrinsics_meta(cfg: dict) -> tuple[np.ndarray, bool]:
    ext_path = cfg["kinematics"].get("extrinsics_file")
    if not ext_path:
        return np.eye(4, dtype=np.float64), False
    p = resolve_path(ext_path)
    if not p.is_file():
        return np.eye(4, dtype=np.float64), False
    ext = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    T_corr = make_transform(ext.get("translation_m", [0.0, 0.0, 0.0]), ext.get("rpy_rad", [0.0, 0.0, 0.0]))
    return T_corr, bool(ext.get("image_rotated_180", False))


def load_extrinsics_correction(cfg: dict) -> np.ndarray:
    T_corr, _ = load_extrinsics_meta(cfg)
    return T_corr


def load_head_camera_correction(camera_name: str) -> tuple[np.ndarray, bool]:
    """Load persisted residual calibration T_base_corr (left-multiplied in base_link) for a head camera.
    Returns identity if the camera uses direct `head_pitch_link` extrinsics (handled by load_head_camera_extrinsic_spec).
    """
    T, is_cal, frame = load_head_camera_extrinsic_spec(camera_name)
    if is_cal and frame == "base_link":
        return T, True
    return np.eye(4, dtype=np.float64), False


def load_head_camera_extrinsic_spec_with_meta(
    camera_name: str,
) -> tuple[np.ndarray, bool, str, str | None]:
    """Load calibrated camera transform, its reference frame ('head_pitch_link' or 'base_link'),
    and an optional physical-gate rejection reason.

    Physical sanity gates:
      - `head_pitch_link` (6-DOF hand-eye mount): translation norm must be <= 0.30 m.
      - `base_link` (legacy residual alignment): translation norm must be <= 0.035 m and
        rotation norm <= 0.12 rad; larger values indicate corrupted legacy cross-camera alignment
        (e.g. -7.6 cm shift) and are automatically rejected back to nominal URDF.
    """
    from common import load_calibration_yaml

    data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    if not data.get("calibrated"):
        return np.eye(4, dtype=np.float64), False, "base_link", None
    cam_entry = (data.get("cameras") or {}).get(camera_name)
    if not isinstance(cam_entry, dict):
        return np.eye(4, dtype=np.float64), False, "base_link", None
    t_raw = cam_entry.get("translation_m", [0.0, 0.0, 0.0])
    rpy_raw = cam_entry.get("rpy_rad", [0.0, 0.0, 0.0])
    t_norm = float(np.linalg.norm(np.asarray(t_raw, dtype=np.float64)))
    rpy_norm = float(np.linalg.norm(np.asarray(rpy_raw, dtype=np.float64)))
    frame = str(cam_entry.get("frame") or data.get("extrinsics_frame") or "base_link")
    if frame == "head_pitch_link":
        if t_norm > 0.30:
            return (
                np.eye(4, dtype=np.float64),
                False,
                "base_link",
                f"head_pitch_link_translation_exceeds_300mm:{t_norm * 1000.0:.1f}mm",
            )
    else:
        if t_norm > 0.035:
            return (
                np.eye(4, dtype=np.float64),
                False,
                "base_link",
                "legacy_base_link_translation_exceeds_35mm",
            )
        if rpy_norm > 0.12:
            return (
                np.eye(4, dtype=np.float64),
                False,
                "base_link",
                "legacy_base_link_rotation_exceeds_120mrad",
            )
    T = make_transform(t_raw, rpy_raw)
    return T, True, frame, None


def load_head_camera_extrinsic_spec(camera_name: str) -> tuple[np.ndarray, bool, str]:
    """Load calibrated camera transform and its reference frame ('head_pitch_link' or 'base_link')."""
    T, is_cal, frame, _ = load_head_camera_extrinsic_spec_with_meta(camera_name)
    return T, is_cal, frame


def upright_to_raw_180(u: int, v: int, bbox: list[int], width: int, height: int) -> tuple[int, int, list[int]]:
    u_raw = int(max(0, min(width - 1, (width - 1) - u)))
    v_raw = int(max(0, min(height - 1, (height - 1) - v)))
    x1, y1, x2, y2 = bbox
    rx1 = int(max(0, min(width - 1, (width - 1) - x2)))
    ry1 = int(max(0, min(height - 1, (height - 1) - y2)))
    rx2 = int(max(0, min(width - 1, (width - 1) - x1)))
    ry2 = int(max(0, min(height - 1, (height - 1) - y1)))
    return u_raw, v_raw, [min(rx1, rx2), min(ry1, ry2), max(rx1, rx2), max(ry1, ry2)]


def cam_to_base(
    p_cam: np.ndarray,
    cfg: dict,
    head_yaw: float,
    head_pitch: float,
    T_cam_corr: np.ndarray | None = None,
    cam_frame: str | None = None,
    waist_q: dict[str, float] | None = None,
) -> np.ndarray:
    """Transform camera optical 3D point p_cam (+X right, +Y down, +Z forward) to base_link."""
    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    c_frame = cam_frame or cfg["kinematics"].get("head_camera_frame", "rgbd_head_front")
    q_map: dict[str, float] = dict(waist_q or {})
    q_map["head_yaw_joint"] = head_yaw
    q_map["head_pitch_joint"] = head_pitch
    cal_key = "rgbd_head_front" if c_frame == "rgbd_head_front" else ("front_center" if c_frame == "rgb_head_center" else "stereo_left")
    T_spec, is_cal, cal_frame = load_head_camera_extrinsic_spec(cal_key)
    if is_cal and cal_frame == "head_pitch_link":
        T_base_cam = kin.fk(base_frame, "head_pitch_link", q_map) @ T_spec
    else:
        T_base_cam = kin.fk(base_frame, c_frame, q_map)
        if T_cam_corr is not None:
            T_base_cam = T_base_cam @ T_cam_corr
        if is_cal:
            T_base_cam = T_spec @ T_base_cam
    return (T_base_cam @ np.array([p_cam[0], p_cam[1], p_cam[2], 1.0], dtype=np.float64))[:3]


def compute_head_rgbd_transform(
    kin,
    cfg: dict,
    base_frame: str,
    head_q: dict[str, float],
) -> tuple[np.ndarray, bool, str]:
    """Compute exact base_link -> upright canonical rgbd_head_front optical transform (with waist+head FK)."""
    T_spec, is_cal, cal_frame, rejected_reason = load_head_camera_extrinsic_spec_with_meta("rgbd_head_front")
    if is_cal and cal_frame == "head_pitch_link":
        T_base_head = kin.fk(base_frame, "head_pitch_link", head_q)
        return T_base_head @ T_spec, True, "calibrated_head_pitch_link"
    c_frame = cfg["kinematics"].get("head_camera_frame", "rgbd_head_front")
    T_corr, _ = load_extrinsics_meta(cfg)
    T_nom = kin.fk(base_frame, c_frame, head_q) @ T_corr
    if is_cal:
        return T_spec @ T_nom, True, "calibrated_base_link"
    if rejected_reason is not None:
        return T_nom, False, "nominal_urdf_fallback_rejected_legacy_cal"
    return T_nom, False, "nominal_urdf"


def compute_head_eye_transforms(
    kin,
    base_frame: str,
    head_q: dict[str, float],
    info_sl: dict,
    info_sr: dict,
    baseline_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, bool]:
    """Compute exact base_link -> optical transforms for front_center, stereo_left, and stereo_right.
    Supports both:
      - Direct 6-DOF extrinsics mounted on `head_pitch_link` (from auto_8pt_hand_eye calibration), and
      - Legacy `base_link` residual corrections.
    Includes waist 3-DOF + head 2-DOF joints when present in `head_q`.
    """
    T_base_head = kin.fk(base_frame, "head_pitch_link", head_q)

    T_c_spec, cal_c_ok, frame_c = load_head_camera_extrinsic_spec("front_center")
    if cal_c_ok and frame_c == "head_pitch_link":
        T_base_center = T_base_head @ T_c_spec
    else:
        T_base_center = T_c_spec @ kin.fk(base_frame, "rgb_head_center", head_q)

    T_sl_spec, cal_sl_ok, frame_sl = load_head_camera_extrinsic_spec("stereo_left")
    if cal_sl_ok and frame_sl == "head_pitch_link":
        T_base_sl = T_base_head @ T_sl_spec
    else:
        T_base_sl = T_sl_spec @ kin.fk(base_frame, "stereo_head_front", head_q)

    R_L = np.asarray(info_sl["r"], dtype=np.float64).reshape(3, 3) if len(info_sl.get("r") or []) == 9 else np.eye(3)
    R_R = np.asarray(info_sr["r"], dtype=np.float64).reshape(3, 3) if len(info_sr.get("r") or []) == 9 else np.eye(3)
    # p_rect_L = R_L @ p_raw_L, p_rect_R = R_R @ p_raw_R = p_rect_L - [B, 0, 0]
    # => p_raw_L = (R_L^T @ R_R) @ p_raw_R + R_L^T @ [B, 0, 0]
    T_sl_sr = np.eye(4, dtype=np.float64)
    T_sl_sr[:3, :3] = R_L.T @ R_R
    T_sl_sr[:3, 3] = R_L.T @ np.array([baseline_m, 0.0, 0.0], dtype=np.float64)
    T_base_sr = T_base_sl @ T_sl_sr
    return T_base_center, T_base_sl, T_base_sr, bool(cal_c_ok or cal_sl_ok)


def camera_pixel_to_ray_base(
    cam: str,
    u: float,
    v: float,
    img_w: int,
    img_h: int,
    hinfos: dict,
    T_map: dict[str, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    """Convert pixel (u, v) in image of size (img_w, img_h) to unit ray (origin, dir) in base_link."""
    info = hinfos[cam]
    sx = float(info["width"]) / max(1.0, float(img_w))
    sy = float(info["height"]) / max(1.0, float(img_h))
    u_i = float(u) * sx
    v_i = float(v) * sy

    if cam in ("front_center", "rgbd_rgb"):
        d_cam = np.array(
            [(u_i - float(info["cx"])) / float(info["fx"]), (v_i - float(info["cy"])) / float(info["fy"]), 1.0],
            dtype=np.float64,
        )
    else:
        import cv2

        K = np.asarray(info["k"], dtype=np.float64).reshape(3, 3)
        D = np.asarray(info["d"][:4], dtype=np.float64).reshape(4, 1)
        und = cv2.fisheye.undistortPoints(np.array([[[u_i, v_i]]], dtype=np.float64), K, D)
        d_cam = np.array([float(und[0, 0, 0]), float(und[0, 0, 1]), 1.0], dtype=np.float64)

    d_cam = d_cam / max(1e-12, float(np.linalg.norm(d_cam)))
    T_base_cam = T_map[cam]
    origin = T_base_cam[:3, 3].copy()
    direction = T_base_cam[:3, :3] @ d_cam
    direction = direction / max(1e-12, float(np.linalg.norm(direction)))
    return origin, direction


def _resolve_2d_coords(
    rgb_bytes: bytes,
    rgb_w: int,
    rgb_h: int,
    target_desc: str,
    pixel_override: tuple[int, int] | None,
    norm1000_point: tuple[float, float] | None,
    norm1000_bbox: tuple[float, float, float, float] | None,
    allow_waist_adjust: bool = True,
) -> tuple[int, int, list[int], float, str]:
    if pixel_override is not None:
        u = int(max(0, min(rgb_w - 1, pixel_override[0])))
        v = int(max(0, min(rgb_h - 1, pixel_override[1])))
        bw = max(32, int(round(rgb_w * 0.06)))
        bh = max(32, int(round(rgb_h * 0.08)))
        bbox = [max(0, u - bw), max(0, v - bh), min(rgb_w - 1, u + bw), min(rgb_h - 1, v + bh)]
        return u, v, bbox, 1.0, "raw_pixel_override"
    if norm1000_point is not None or norm1000_bbox is not None:
        bbox = None
        if norm1000_bbox is not None:
            nx1, ny1, nx2, ny2 = [float(x) for x in norm1000_bbox]
            bx1 = int(max(0, min(rgb_w - 1, round(min(nx1, nx2) * rgb_w / 1000.0))))
            by1 = int(max(0, min(rgb_h - 1, round(min(ny1, ny2) * rgb_h / 1000.0))))
            bx2 = int(max(0, min(rgb_w - 1, round(max(nx1, nx2) * rgb_w / 1000.0))))
            by2 = int(max(0, min(rgb_h - 1, round(max(ny1, ny2) * rgb_h / 1000.0))))
            bbox = [bx1, by1, max(bx1 + 1, bx2), max(by1 + 1, by2)]
        if norm1000_point is not None:
            u = int(max(0, min(rgb_w - 1, round(float(norm1000_point[0]) * rgb_w / 1000.0))))
            v = int(max(0, min(rgb_h - 1, round(float(norm1000_point[1]) * rgb_h / 1000.0))))
        else:
            u = int((bbox[0] + bbox[2]) // 2)
            v = int((bbox[1] + bbox[3]) // 2)
        if bbox is None:
            bw = max(36, int(round(rgb_w * 0.06)))
            bh = max(36, int(round(rgb_h * 0.08)))
            bbox = [max(0, u - bw), max(0, v - bh), min(rgb_w - 1, u + bw), min(rgb_h - 1, v + bh)]
            return u, v, bbox, 0.95, "main_llm_norm1000"
        if allow_waist_adjust:
            box_w = max(1, bbox[2] - bbox[0])
            box_h = max(1, bbox[3] - bbox[1])
            td_low = (target_desc or "").lower()
            is_bottle_like = any(k in td_low for k in ("瓶", "水", "杯", "罐", "bottle", "cup", "can", "flask", "mug"))
            if is_bottle_like and box_h >= 1.15 * box_w:
                rel_v = (v - bbox[1]) / float(box_h)
                if rel_v < 0.45:
                    v = int(max(0, min(rgb_h - 1, round(bbox[1] + 0.58 * box_h))))
                    return u, v, bbox, 0.95, "main_llm_norm1000_waist_adjusted"
        return u, v, bbox, 0.95, "main_llm_norm1000"
    det = detect_2d_target(rgb_bytes, target_desc, rgb_w, rgb_h)
    return int(det["u"]), int(det["v"]), det["bbox"], float(det["confidence"]), "fallback_vlm"


def _project_point_pinhole(p_cam: np.ndarray, info: dict) -> tuple[float, float] | None:
    if p_cam[2] <= 0.05:
        return None
    u = float(info["fx"]) * p_cam[0] / p_cam[2] + float(info["cx"])
    v = float(info["fy"]) * p_cam[1] / p_cam[2] + float(info["cy"])
    w, h = int(info["width"]), int(info["height"])
    if 0 <= u < w and 0 <= v < h:
        return float(u), float(v)
    return None


def _project_point_fisheye(p_cam: np.ndarray, info: dict) -> tuple[float, float] | None:
    import cv2

    if p_cam[2] <= 0.05:
        return None
    K = np.asarray(info["k"], dtype=np.float64).reshape(3, 3)
    D = np.asarray(info["d"][:4], dtype=np.float64).reshape(4, 1)
    pt = p_cam.reshape(1, 1, 3).astype(np.float64)
    img_pts, _ = cv2.fisheye.projectPoints(pt, np.zeros((3, 1)), np.zeros((3, 1)), K, D)
    u, v = float(img_pts[0, 0, 0]), float(img_pts[0, 0, 1])
    w, h = int(info["width"]), int(info["height"])
    if 0 <= u < w and 0 <= v < h:
        return float(u), float(v)
    return None


def _project_3d_box_corners(
    box_3d: dict | None,
    T_base_cam: np.ndarray,
    info: dict,
    fisheye: bool,
    target_size: tuple[int, int] | None = None,
) -> tuple[list[list[int]] | None, list[list[float]] | None]:
    """Project the 8 corners of an axis-aligned base_link 3D box into a camera image."""
    if not isinstance(box_3d, dict):
        return None, None
    bx = box_3d.get("x")
    by = box_3d.get("y")
    bz = box_3d.get("z")
    if not (isinstance(bx, list) and isinstance(by, list) and isinstance(bz, list) and len(bx) == 2 and len(by) == 2 and len(bz) == 2):
        return None, None
    x0, x1 = float(bx[0]), float(bx[1])
    y0, y1 = float(by[0]), float(by[1])
    z0, z1 = float(bz[0]), float(bz[1])
    # Bottom ring (0..3) then top ring (4..7) in matching order
    corners_base = [
        np.array([x0, y0, z0, 1.0], dtype=np.float64),
        np.array([x1, y0, z0, 1.0], dtype=np.float64),
        np.array([x1, y1, z0, 1.0], dtype=np.float64),
        np.array([x0, y1, z0, 1.0], dtype=np.float64),
        np.array([x0, y0, z1, 1.0], dtype=np.float64),
        np.array([x1, y0, z1, 1.0], dtype=np.float64),
        np.array([x1, y1, z1, 1.0], dtype=np.float64),
        np.array([x0, y1, z1, 1.0], dtype=np.float64),
    ]
    T_cam_base = np.linalg.inv(T_base_cam)
    iw = max(1, int(info.get("width") or (target_size[0] if target_size else 640)))
    ih = max(1, int(info.get("height") or (target_size[1] if target_size else 480)))
    out_w = max(1, int(target_size[0])) if target_size else iw
    out_h = max(1, int(target_size[1])) if target_size else ih
    sx = float(out_w) / float(iw)
    sy = float(out_h) / float(ih)

    pts_px: list[list[int]] = []
    pts_norm: list[list[float]] = []
    in_frame = 0
    for cb in corners_base:
        pc = (T_cam_base @ cb)[:3]
        if pc[2] <= 0.05:
            return None, None
        if fisheye:
            import cv2

            K = np.asarray(info["k"], dtype=np.float64).reshape(3, 3)
            D = np.asarray(info["d"][:4], dtype=np.float64).reshape(4, 1)
            img_pts, _ = cv2.fisheye.projectPoints(pc.reshape(1, 1, 3), np.zeros((3, 1)), np.zeros((3, 1)), K, D)
            u_raw, v_raw = float(img_pts[0, 0, 0]), float(img_pts[0, 0, 1])
        else:
            u_raw = float(info["fx"]) * pc[0] / pc[2] + float(info["cx"])
            v_raw = float(info["fy"]) * pc[1] / pc[2] + float(info["cy"])
        u_s = u_raw * sx
        v_s = v_raw * sy
        if -0.25 * out_w <= u_s <= 1.25 * out_w and -0.25 * out_h <= v_s <= 1.25 * out_h:
            in_frame += 1
        pts_px.append([int(round(u_s)), int(round(v_s))])
        pts_norm.append([round(u_s * 1000.0 / float(out_w), 1), round(v_s * 1000.0 / float(out_h), 1)])
    if in_frame < 4:
        return None, None
    return pts_px, pts_norm


def _build_multi_eye_overlays(
    p_base: np.ndarray,
    T_map: dict[str, np.ndarray],
    head_infos: dict,
    primary_cam: str,
    primary_pixel: list[int],
    primary_bbox: list[int],
    primary_size: list[int],
    inferred_3d_box_m: dict | None = None,
) -> dict:
    """Reproject final 3D point_base_m (and optional 3D box corners) onto head cameras for Console & LLM feedback."""
    overlays: dict = {}
    p_h = np.array([p_base[0], p_base[1], p_base[2], 1.0], dtype=np.float64)

    def proj_box(T_base_cam: np.ndarray, info: dict, fisheye: bool) -> dict | None:
        T_cam_base = np.linalg.inv(T_base_cam)
        pc = (T_cam_base @ p_h)[:3]
        proj_fn = _project_point_fisheye if fisheye else _project_point_pinhole
        uv = proj_fn(pc, info)
        if uv is None:
            return None
        ui, vi = int(round(uv[0])), int(round(uv[1]))
        corners_cam = [
            pc + np.array([-0.05, -0.09, 0.0]),
            pc + np.array([0.05, 0.09, 0.0]),
        ]
        c_uvs = [proj_fn(c, info) for c in corners_cam]
        w, h = int(info["width"]), int(info["height"])
        if c_uvs[0] and c_uvs[1]:
            x1, x2 = sorted([int(round(c_uvs[0][0])), int(round(c_uvs[1][0]))])
            y1, y2 = sorted([int(round(c_uvs[0][1])), int(round(c_uvs[1][1]))])
            bbox = [max(0, x1), max(0, y1), min(w - 1, x2), min(h - 1, y2)]
        else:
            bbox = [max(0, ui - 50), max(0, vi - 70), min(w - 1, ui + 50), min(h - 1, vi + 70)]
        entry = {
            "pixel": [ui, vi],
            "bbox": bbox,
            "size": [w, h],
            "norm1000_point": [round(ui * 1000.0 / max(1, w), 1), round(vi * 1000.0 / max(1, h), 1)],
            "norm1000_bbox": [
                round(bbox[0] * 1000.0 / max(1, w), 1),
                round(bbox[1] * 1000.0 / max(1, h), 1),
                round(bbox[2] * 1000.0 / max(1, w), 1),
                round(bbox[3] * 1000.0 / max(1, h), 1),
            ],
        }
        if inferred_3d_box_m is not None:
            c_px, c_n1000 = _project_3d_box_corners(inferred_3d_box_m, T_base_cam, info, fisheye=fisheye, target_size=(w, h))
            if c_px is not None:
                entry["box_3d_corners_px"] = c_px
                entry["box_3d_corners_norm1000"] = c_n1000
        return entry

    for cam_name, fisheye in (("front_center", False), ("stereo_left", True), ("stereo_right", True), ("rgbd_rgb", False)):
        if cam_name not in head_infos or cam_name not in T_map:
            continue
        if cam_name == primary_cam:
            w, h = primary_size
            entry = {
                "pixel": primary_pixel,
                "bbox": primary_bbox,
                "size": primary_size,
                "norm1000_point": [round(primary_pixel[0] * 1000.0 / max(1, w), 1), round(primary_pixel[1] * 1000.0 / max(1, h), 1)],
                "norm1000_bbox": [
                    round(primary_bbox[0] * 1000.0 / max(1, w), 1),
                    round(primary_bbox[1] * 1000.0 / max(1, h), 1),
                    round(primary_bbox[2] * 1000.0 / max(1, w), 1),
                    round(primary_bbox[3] * 1000.0 / max(1, h), 1),
                ],
            }
            if inferred_3d_box_m is not None:
                c_px, c_n1000 = _project_3d_box_corners(
                    inferred_3d_box_m, T_map[cam_name], head_infos[cam_name], fisheye=fisheye, target_size=(w, h)
                )
                if c_px is not None:
                    entry["box_3d_corners_px"] = c_px
                    entry["box_3d_corners_norm1000"] = c_n1000
            overlays[cam_name] = entry
        else:
            o = proj_box(T_map[cam_name], head_infos[cam_name], fisheye=fisheye)
            if o:
                overlays[cam_name] = o
    return overlays


def _collect_live_arm_spheres(cfg: dict, kin, tel: dict) -> list[tuple[str, str, np.ndarray, float]]:
    """Build current 3D link spheres for both arms in base_link to detect lifted-arm self-occlusion."""
    joints = {
        j["name"]: float(j["feedback"])
        for j in tel.get("joints", [])
        if j.get("feedback") is not None and not j.get("stale")
    }
    if not any(n in joints for n in ARM_JOINT_NAMES):
        return []
    q14 = np.array([joints.get(n, 0.0) for n in ARM_JOINT_NAMES], dtype=np.float64)
    from obstacle_map import ArmCollisionChecker

    checker = ArmCollisionChecker(kin, cfg, waist_q=extract_waist_q_map(tel))
    out: list[tuple[str, str, np.ndarray, float]] = []
    for arm in ("left", "right"):
        for lname, center, rad in checker.arm_spheres(arm, q14):
            # Include OmniPicker + D405 cable halo when checking visual line-of-sight occlusion
            pad = 0.045 if any(k in lname for k in ("wrist", "gripper", "forearm")) else 0.030
            out.append((arm, lname, center, float(rad) + pad))
    return out


def _point_inside_arm(p_base: np.ndarray, arm_spheres: list[tuple[str, str, np.ndarray, float]]) -> str | None:
    for arm, _, center, rad in arm_spheres:
        if float(np.linalg.norm(p_base - center)) <= rad:
            return arm
    return None


def _ray_arm_occlusion(
    ray_origin: np.ndarray,
    ray_dir: np.ndarray,
    arm_spheres: list[tuple[str, str, np.ndarray, float]],
    t_max: float = 0.85,
) -> tuple[str | None, float | None]:
    """Check if the line-of-sight ray intersects a lifted robot arm closer than t_max."""
    best_arm = None
    best_t = None
    for arm, _, center, rad in arm_spheres:
        v = center - ray_origin
        proj = float(np.dot(v, ray_dir))
        if proj < 0.14 or proj > t_max:
            continue
        perp = float(np.linalg.norm(v - proj * ray_dir))
        if perp <= rad:
            if best_t is None or proj < best_t:
                best_t = proj
                best_arm = arm
    return best_arm, best_t


def _zncc_score(a: np.ndarray, b: np.ndarray) -> float:
    af = a.astype(np.float32) - float(a.mean())
    bf = b.astype(np.float32) - float(b.mean())
    denom = float(np.sqrt(np.sum(af * af) * np.sum(bf * bf)))
    if denom < 1e-3:
        return -1.0
    return float(np.sum(af * bf)) / denom


def _estimate_vertical_epipolar_shift(rect_L: np.ndarray, rect_R: np.ndarray, max_dv: int = 4) -> int:
    """Estimate global vertical epipolar residual (pixels) between rectified left/right frames.
    Averaging across X cancels horizontal stereo disparity, leaving pure vertical row misalignment."""
    h, w = rect_L.shape[:2]
    y1, y2 = int(h * 0.15), int(h * 0.85)
    x1, x2 = int(w * 0.15), int(w * 0.85)
    prof_L = rect_L[y1:y2, x1:x2].astype(np.float32).mean(axis=1)
    prof_R = rect_R[y1:y2, x1:x2].astype(np.float32).mean(axis=1)
    # Use 1st derivative (vertical edges) so smooth illumination gradients do not bias shift
    dL = np.diff(prof_L)
    dR = np.diff(prof_R)
    best_dv = 0
    best_score = -1e9
    n = dL.size
    if n < 20:
        return 0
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


def _prepare_rectified_stereo(
    img_sl: np.ndarray,
    img_sr: np.ndarray,
    info_sl: dict,
    info_sr: dict,
    scale: float = 0.5,
) -> dict:
    import cv2

    w_full, h_full = int(info_sl["width"]), int(info_sl["height"])
    w_r, h_r = int(round(w_full * scale)), int(round(h_full * scale))

    K_L = np.asarray(info_sl["k"], dtype=np.float64).reshape(3, 3)
    D_L = np.asarray(info_sl["d"][:4], dtype=np.float64).reshape(4, 1)
    R_L = np.asarray(info_sl["r"], dtype=np.float64).reshape(3, 3) if len(info_sl.get("r") or []) == 9 else np.eye(3)
    P_L = np.asarray(info_sl["p"], dtype=np.float64).reshape(3, 4).copy()
    P_L[:2, :] *= scale

    K_R = np.asarray(info_sr["k"], dtype=np.float64).reshape(3, 3)
    D_R = np.asarray(info_sr["d"][:4], dtype=np.float64).reshape(4, 1)
    R_R = np.asarray(info_sr["r"], dtype=np.float64).reshape(3, 3) if len(info_sr.get("r") or []) == 9 else np.eye(3)
    P_R = np.asarray(info_sr["p"], dtype=np.float64).reshape(3, 4).copy()
    P_R[:2, :] *= scale

    map1_L, map2_L = cv2.fisheye.initUndistortRectifyMap(K_L, D_L, R_L, P_L[:3, :3], (w_r, h_r), cv2.CV_16SC2)
    map1_R, map2_R = cv2.fisheye.initUndistortRectifyMap(K_R, D_R, R_R, P_R[:3, :3], (w_r, h_r), cv2.CV_16SC2)
    rect_L = cv2.cvtColor(cv2.remap(img_sl, map1_L, map2_L, cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)
    rect_R_raw = cv2.cvtColor(cv2.remap(img_sr, map1_R, map2_R, cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)

    # Cancel factory fisheye vertical epipolar residual before dense SGBM matching
    dv_global = _estimate_vertical_epipolar_shift(rect_L, rect_R_raw, max_dv=4)
    if dv_global != 0:
        M_shift = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, float(-dv_global)]], dtype=np.float32)
        rect_R = cv2.warpAffine(rect_R_raw, M_shift, (w_r, h_r), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    else:
        rect_R = rect_R_raw

    # CLAHE boosts specular bottle contours, liquid meniscus, and faint labels for dense SGBM
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    clahe_L = clahe.apply(rect_L)
    clahe_R = clahe.apply(rect_R)

    # Sobel gradient magnitude captures transparent bottle edges, liquid meniscus, and label print reliably
    gx_L = cv2.Sobel(rect_L, cv2.CV_32F, 1, 0, ksize=3)
    gy_L = cv2.Sobel(rect_L, cv2.CV_32F, 0, 1, ksize=3)
    grad_L = np.hypot(gx_L, gy_L)
    gx_R = cv2.Sobel(rect_R, cv2.CV_32F, 1, 0, ksize=3)
    gy_R = cv2.Sobel(rect_R, cv2.CV_32F, 0, 1, ksize=3)
    grad_R = np.hypot(gx_R, gy_R)

    return {
        "rect_L": rect_L,
        "rect_R": rect_R,
        "clahe_L": clahe_L,
        "clahe_R": clahe_R,
        "grad_L": grad_L,
        "grad_R": grad_R,
        "dv_global_px": dv_global,
        "w_r": w_r,
        "h_r": h_r,
        "R_L": R_L,
        "K_L": K_L,
        "D_L": D_L,
        "P_L": P_L,
        "fx_r": float(P_L[0, 0]),
        "fy_r": float(P_L[1, 1]),
        "cx_r": float(P_L[0, 2]),
        "cy_r": float(P_L[1, 2]),
    }


def _compute_dense_sgbm_wls(stereo_ctx: dict, baseline_m: float) -> dict:
    """Compute full-frame dense binocular stereo depth map via StereoSGBM (3-Way) + WLS edge-preserving filter."""
    import cv2

    clahe_L = stereo_ctx["clahe_L"]
    clahe_R = stereo_ctx["clahe_R"]
    fx_r = stereo_ctx["fx_r"]
    min_disp = 8
    num_disp = 160  # divisible by 16; covers ~0.22m .. 3.5m at half-res (fx_r ~ 420..500)
    block_size = 5
    left_matcher = cv2.StereoSGBM_create(
        minDisparity=min_disp,
        numDisparities=num_disp,
        blockSize=block_size,
        P1=8 * block_size * block_size,
        P2=32 * block_size * block_size,
        disp12MaxDiff=2,
        uniquenessRatio=8,
        speckleWindowSize=50,
        speckleRange=2,
        preFilterCap=31,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    )
    disp_L_16 = left_matcher.compute(clahe_L, clahe_R)
    used_wls = False
    conf_map = None
    if hasattr(cv2, "ximgproc") and hasattr(cv2.ximgproc, "createDisparityWLSFilter"):
        right_matcher = cv2.ximgproc.createRightMatcher(left_matcher)
        disp_R_16 = right_matcher.compute(clahe_R, clahe_L)
        wls = cv2.ximgproc.createDisparityWLSFilter(left_matcher)
        wls.setLambda(8000.0)
        wls.setSigmaColor(1.5)
        disp_filt_16 = wls.filter(disp_L_16, clahe_L, disparity_map_right=disp_R_16)
        conf_map = wls.getConfidenceMap()
        disp_px = disp_filt_16.astype(np.float32) / 16.0
        used_wls = True
    else:
        disp_px = disp_L_16.astype(np.float32) / 16.0

    # Strict raw-SGBM validity mask prevents WLS from hallucinating smooth depth inside completely unmatched holes
    raw_disp_px = disp_L_16.astype(np.float32) / 16.0
    valid_mask = (disp_px >= float(min_disp + 2)) & (raw_disp_px >= float(min_disp + 1))
    if conf_map is not None:
        valid_mask = valid_mask & (conf_map >= 165.0)

    depth_m = np.zeros_like(disp_px, dtype=np.float32)
    depth_m[valid_mask] = (float(fx_r * baseline_m) / disp_px[valid_mask]).astype(np.float32)
    valid_mask = valid_mask & (depth_m >= 0.20) & (depth_m <= 2.40)
    depth_m[~valid_mask] = 0.0
    return {
        "depth_m": depth_m,
        "valid_mask": valid_mask,
        "used_wls": used_wls,
        "valid_ratio": round(float(np.mean(valid_mask)), 3),
    }


def _fuse_stereo_and_rgbd_depth(
    t_stereo: float,
    stereo_score: float,
    t_rgbd: float,
) -> tuple[float, str]:
    """Legacy stereo vs downward-RGB-D diagnostic tie-break helper (kept for compatibility & unit tests)."""
    diff = float(t_stereo) - float(t_rgbd)
    if abs(diff) <= 0.05:
        return 0.5 * (float(t_stereo) + float(t_rgbd)), "stereo_rgbd_fused"
    if diff > 0.08 and (float(stereo_score) < 0.52 or float(t_stereo) > 1.35):
        return float(t_rgbd), "rgbd_foreground_preferred"
    if float(stereo_score) >= 0.58 and diff > 0.05:
        return float(t_stereo), "stereo_preferred_over_rgbd_graze"
    return float(t_stereo), "stereo_preferred"


def _stereo_dense_sgbm_locate(
    stereo_ctx: dict,
    dense_ctx: dict,
    primary_cam: str,
    primary_w: int,
    primary_h: int,
    u: int,
    v: int,
    bbox: list[int],
    hinfos: dict,
    T_map: dict[str, np.ndarray],
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
) -> dict:
    """Extract robust 3D depth along the target waist ROI from dense rectified stereo depth map
    (supports both Plan A TensorRT Fast-FoundationStereo and StereoSGBM+WLS fallback)."""
    import cv2

    depth_m = dense_ctx["depth_m"]
    valid_mask = dense_ctx["valid_mask"]
    photo_conf = dense_ctx.get("photo_conf")
    is_neural = bool(dense_ctx.get("neural_stereo"))
    w_r, h_r = stereo_ctx["w_r"], stereo_ctx["h_r"]
    fx_r, fy_r = stereo_ctx["fx_r"], stereo_ctx["fy_r"]
    cx_r, cy_r = stereo_ctx["cx_r"], stereo_ctx["cy_r"]
    R_L = stereo_ctx["R_L"]
    T_base_sl = T_map["stereo_left"]
    T_sl_base = np.linalg.inv(T_base_sl)

    origin_main, dir_main = camera_pixel_to_ray_base(primary_cam, u, v, primary_w, primary_h, hinfos, T_map)
    x1, y1, x2, y2 = bbox
    bw, bh = max(1, x2 - x1), max(1, y2 - y1)
    # Build a dense 5x5 waist-band ROI grid around requested (u, v) inside bbox
    rx_half = max(8.0, min(0.28 * bw, 45.0))
    ry_half = max(8.0, min(0.18 * bh, 32.0))
    us = np.linspace(max(x1 + 0.12 * bw, u - rx_half), min(x2 - 0.12 * bw, u + rx_half), 5)
    vs = np.linspace(max(y1 + 0.12 * bh, v - ry_half), min(y2 - 0.10 * bh, v + ry_half), 5)

    t_hits: list[float] = []
    photo_hits: list[float] = []
    arm_rejected = 0

    if primary_cam == "stereo_left":
        # Direct projection into rectified stereo_left pixel grid
        info_sl = hinfos["stereo_left"]
        sx = float(info_sl["width"]) / max(1.0, float(primary_w))
        sy = float(info_sl["height"]) / max(1.0, float(primary_h))
        pts_in = np.array([[[su * sx, sv * sy]] for sv in vs for su in us], dtype=np.float64)
        pts_rect = cv2.fisheye.undistortPoints(
            pts_in, stereo_ctx["K_L"], stereo_ctx["D_L"], R=R_L, P=stereo_ctx["P_L"]
        ).reshape(-1, 2)
        for ur, vr in pts_rect:
            ui, vi = int(round(ur)), int(round(vr))
            if ui < 2 or ui >= w_r - 2 or vi < 2 or vi >= h_r - 2:
                continue
            patch_m = valid_mask[vi - 2 : vi + 3, ui - 2 : ui + 3]
            if not np.any(patch_m):
                continue
            z_rect = float(np.median(depth_m[vi - 2 : vi + 3, ui - 2 : ui + 3][patch_m]))
            p_rect = np.array([(ur - cx_r) * z_rect / fx_r, (vr - cy_r) * z_rect / fy_r, z_rect], dtype=np.float64)
            p_sl = R_L.T @ p_rect
            p_b = (T_base_sl @ np.append(p_sl, 1.0))[:3]
            if arm_spheres and _point_inside_arm(p_b, arm_spheres) is not None:
                arm_rejected += 1
                continue
            t_proj = float(np.dot(p_b - origin_main, dir_main))
            if 0.20 <= t_proj <= 2.30:
                t_hits.append(t_proj)
                if photo_conf is not None:
                    photo_hits.append(float(np.median(photo_conf[vi - 2 : vi + 3, ui - 2 : ui + 3])))
    else:
        # Intersect each primary ray (e.g. rgbd_rgb or front_center) with dense rectified stereo_left depth surface
        # using fine 1.0 cm steps, 3x3 median patch lookup, and nearest-foreground zero-crossing interpolation.
        t_scan = np.linspace(0.20, 1.85, 166)
        for sv in vs:
            for su in us:
                o_s, d_s = camera_pixel_to_ray_base(primary_cam, float(su), float(sv), primary_w, primary_h, hinfos, T_map)
                O_rect = R_L @ (T_sl_base[:3, :3] @ o_s + T_sl_base[:3, 3])
                D_rect = R_L @ (T_sl_base[:3, :3] @ d_s)
                best_t = None
                best_err = 0.035
                best_photo = None
                prev_signed: float | None = None
                prev_t: float | None = None
                for t_c in t_scan:
                    p_r = O_rect + float(t_c) * D_rect
                    if p_r[2] <= 0.16:
                        prev_signed = None
                        continue
                    ui = int(round(fx_r * p_r[0] / p_r[2] + cx_r))
                    vi = int(round(fy_r * p_r[1] / p_r[2] + cy_r))
                    if ui < 1 or ui >= w_r - 1 or vi < 1 or vi >= h_r - 1:
                        prev_signed = None
                        continue
                    pm = valid_mask[vi - 1 : vi + 2, ui - 1 : ui + 2]
                    if not np.any(pm):
                        prev_signed = None
                        continue
                    z_obs = float(np.median(depth_m[vi - 1 : vi + 2, ui - 1 : ui + 2][pm]))
                    signed = float(p_r[2]) - z_obs
                    err = abs(signed)
                    # Nearest-foreground surface crossing: ray passes from in-front-of (signed < 0) to behind (signed >= 0)
                    if prev_signed is not None and prev_t is not None and prev_signed < 0.0 <= signed and (signed - prev_signed) < 0.14:
                        alpha = (-prev_signed) / max(1e-6, signed - prev_signed)
                        t_cross = float(prev_t + alpha * (float(t_c) - prev_t))
                        p_b = o_s + t_cross * d_s
                        if arm_spheres and _point_inside_arm(p_b, arm_spheres) is not None:
                            arm_rejected += 1
                            prev_signed = signed
                            prev_t = float(t_c)
                            continue
                        best_t = t_cross
                        if photo_conf is not None:
                            best_photo = float(np.median(photo_conf[vi - 1 : vi + 2, ui - 1 : ui + 2]))
                        break
                    if err < best_err:
                        p_b = o_s + float(t_c) * d_s
                        if arm_spheres and _point_inside_arm(p_b, arm_spheres) is not None:
                            arm_rejected += 1
                            prev_signed = signed
                            prev_t = float(t_c)
                            continue
                        best_err = err
                        best_t = float(t_c)
                        if photo_conf is not None:
                            best_photo = float(np.median(photo_conf[vi - 1 : vi + 2, ui - 1 : ui + 2]))
                    prev_signed = signed
                    prev_t = float(t_c)
                if best_t is not None:
                    p_hit = o_s + best_t * d_s
                    t_proj = float(np.dot(p_hit - origin_main, dir_main))
                    if 0.20 <= t_proj <= 2.30:
                        t_hits.append(t_proj)
                        if best_photo is not None:
                            photo_hits.append(best_photo)

    if len(t_hits) < 4:
        return {
            "ok": False,
            "neural_stereo": is_neural,
            "valid_hits": len(t_hits),
            "arm_rejected": arm_rejected,
            "used_wls": dense_ctx["used_wls"],
            "dv_global_px": stereo_ctx["dv_global_px"],
            "depth_source": "plan_a_neural_stereo_sparse" if is_neural else "stereo_sgbm_wls_sparse",
        }

    arr = np.asarray(t_hits, dtype=np.float64)
    # Keep foreground object cluster (bottles/objects sit in front of farther room/table background)
    p30 = float(np.percentile(arr, 30))
    fg = arr[arr <= p30 + 0.08]
    arr_use = fg if fg.size >= 3 else arr
    t_med = _iqr_foreground_median(arr_use, foreground_bias=False)
    inliers = arr_use[np.abs(arr_use - t_med) <= 0.05]
    inlier_n = int(inliers.size)
    spread_m = float(np.std(inliers)) if inlier_n >= 2 else 0.0
    if inlier_n < 3 or spread_m > 0.045:
        return {
            "ok": False,
            "neural_stereo": is_neural,
            "t_m": round(float(t_med), 4),
            "valid_hits": len(t_hits),
            "inliers": inlier_n,
            "spread_m": round(spread_m, 4),
            "arm_rejected": arm_rejected,
            "used_wls": dense_ctx["used_wls"],
            "dv_global_px": stereo_ctx["dv_global_px"],
            "depth_source": "plan_a_neural_stereo_inconsistent" if is_neural else "stereo_sgbm_wls_inconsistent",
        }

    photo_med = float(np.median(photo_hits)) if photo_hits else None
    if is_neural:
        geom_c = float(np.clip(0.80 + 0.010 * min(inlier_n, 16) - spread_m * 4.0, 0.50, 0.96))
        if photo_med is not None:
            # Multiplicative photometric warp gate: hallucinated smooth neural disparities with poor
            # left-right warp consistency MUST drop below 0.80 so LiDAR / RGB-D can rescue/anchor!
            photo_factor = float(np.clip(0.35 + 0.75 * photo_med, 0.35, 1.0))
            conf = float(np.clip(geom_c * photo_factor, 0.30, 0.96))
        else:
            conf = geom_c
        dsrc = "plan_a_fast_foundationstereo_trt"
    else:
        conf = float(np.clip(0.68 + 0.015 * min(inlier_n, 16) - spread_m * 3.0, 0.55, 0.96))
        dsrc = "stereo_dense_sgbm_wls" if dense_ctx["used_wls"] else "stereo_dense_sgbm"

    return {
        "ok": True,
        "neural_stereo": is_neural,
        "t_m": float(t_med),
        "score": round(conf, 3),
        "photo_consistency": round(photo_med, 3) if photo_med is not None else None,
        "valid_hits": len(t_hits),
        "inliers": inlier_n,
        "spread_m": round(spread_m, 4),
        "arm_rejected": arm_rejected,
        "used_wls": dense_ctx["used_wls"],
        "dv_global_px": stereo_ctx["dv_global_px"],
        "depth_source": dsrc,
    }


def _stereo_match_single_ray(
    stereo_ctx: dict,
    baseline_m: float,
    T_base_sl: np.ndarray,
    ray_origin_base: np.ndarray,
    ray_dir_base: np.ndarray,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
) -> dict:
    """Match a single 3D ray across rectified stereo_left/stereo_right using fused Intensity+Gradient ZNCC
    plus Left-Right Consistency (LRC) check and lifted-arm self-occlusion rejection.
    """
    rect_L = stereo_ctx["rect_L"]
    rect_R = stereo_ctx["rect_R"]
    grad_L = stereo_ctx["grad_L"]
    grad_R = stereo_ctx["grad_R"]
    w_r, h_r = stereo_ctx["w_r"], stereo_ctx["h_r"]
    R_L = stereo_ctx["R_L"]
    fx_r, fy_r = stereo_ctx["fx_r"], stereo_ctx["fy_r"]
    cx_r, cy_r = stereo_ctx["cx_r"], stereo_ctx["cy_r"]
    tx_r = -fx_r * baseline_m

    T_sl_base = np.linalg.inv(T_base_sl)
    O_rect = R_L @ (T_sl_base[:3, :3] @ ray_origin_base + T_sl_base[:3, 3])
    D_rect = R_L @ (T_sl_base[:3, :3] @ ray_dir_base)

    patch_r = 9  # 19x19 compact patch (~6-7cm at 0.5m) avoids mixing background into narrow bottles
    # Factory fisheye rectification on live X2 can carry a 2~4px full-res vertical epipolar residual
    # (~1~2px at half-res). Searching a small vertical band dv restores strong ZNCC on thin/transparent edges.
    dv_band = (-3, -2, -1, 0, 1, 2)
    t_grid = np.geomspace(0.22, 2.00, 85)
    arm_hits = 0

    def patch_score(ul: int, ur: int, vl: int, vr: int) -> float:
        pl = rect_L[vl - patch_r:vl + patch_r + 1, ul - patch_r:ul + patch_r + 1]
        pr = rect_R[vr - patch_r:vr + patch_r + 1, ur - patch_r:ur + patch_r + 1]
        s_gray = _zncc_score(pl, pr)
        if s_gray < -0.5:
            return -1.0
        gl = grad_L[vl - patch_r:vl + patch_r + 1, ul - patch_r:ul + patch_r + 1]
        gr = grad_R[vr - patch_r:vr + patch_r + 1, ur - patch_r:ur + patch_r + 1]
        s_grad = _zncc_score(gl, gr)
        if s_grad < -0.5:
            return s_gray
        return 0.65 * s_gray + 0.35 * s_grad

    def eval_t_range(ts: np.ndarray, dvs: tuple[int, ...]) -> tuple[float | None, float, int | None, int | None, int | None, int]:
        nonlocal arm_hits
        bt, bs = None, -1.0
        b_ul = b_ur = b_vl = None
        b_dv = 0
        for t in ts:
            if arm_spheres:
                p_b = ray_origin_base + float(t) * ray_dir_base
                if _point_inside_arm(p_b, arm_spheres) is not None:
                    arm_hits += 1
                    continue
            p_l = O_rect + float(t) * D_rect
            if p_l[2] <= 0.15:
                continue
            ul = int(round(fx_r * p_l[0] / p_l[2] + cx_r))
            vl = int(round(fy_r * p_l[1] / p_l[2] + cy_r))
            ur = int(round((fx_r * p_l[0] + tx_r) / p_l[2] + cx_r))
            if (
                ul - patch_r < 0 or ul + patch_r + 1 > w_r
                or ur - patch_r < 0 or ur + patch_r + 1 > w_r
                or vl - patch_r - 3 < 0 or vl + patch_r + 3 > h_r
            ):
                continue
            for dv in dvs:
                vr = vl + dv
                score = patch_score(ul, ur, vl, vr)
                if score > bs:
                    bs = score
                    bt = float(t)
                    b_ul, b_ur, b_vl, b_dv = ul, ur, vl, dv
        return bt, bs, b_ul, b_ur, b_vl, b_dv

    best_t, best_score, b_ul, b_ur, b_vl, b_dv = eval_t_range(t_grid, dv_band)
    if best_t is not None:
        fine = np.linspace(max(0.20, best_t - 0.08), min(2.10, best_t + 0.08), 41)
        fine_dvs = tuple(sorted({max(-3, min(2, b_dv + o)) for o in (-1, 0, 1)}))
        ft, fs, f_ul, f_ur, f_vl, f_dv = eval_t_range(fine, fine_dvs)
        if ft is not None and fs >= best_score:
            best_t, best_score, b_ul, b_ur, b_vl, b_dv = ft, fs, f_ul, f_ur, f_vl, f_dv

    if best_t is None or b_ul is None or b_ur is None or b_vl is None:
        return {"t_m": None, "score": -1.0, "lrc_ok": False, "lrc_err_px": None, "best_dv_px": 0, "arm_masked_samples": arm_hits}

    # Left-Right Consistency (LRC) check along the matched epipolar row (vl <-> vl + b_dv)
    b_vr = b_vl + b_dv
    disp_best = b_ul - b_ur
    u_min = max(patch_r, b_ur + max(2, disp_best - 36))
    u_max = min(w_r - patch_r - 1, b_ur + min(180, disp_best + 36))
    rev_best_u = b_ul
    rev_best_s = -1.0
    for uc in range(u_min, u_max + 1, 2):
        s_rev = patch_score(uc, b_ur, b_vl, b_vr)
        if s_rev > rev_best_s:
            rev_best_s = s_rev
            rev_best_u = uc
    for uc in range(max(u_min, rev_best_u - 2), min(u_max, rev_best_u + 2) + 1):
        s_rev = patch_score(uc, b_ur, b_vl, b_vr)
        if s_rev > rev_best_s:
            rev_best_s = s_rev
            rev_best_u = uc

    lrc_err_px = abs(rev_best_u - b_ul)
    lrc_ok = bool(lrc_err_px <= 3)
    return {
        "t_m": float(best_t),
        "score": round(float(best_score), 3),
        "lrc_ok": lrc_ok,
        "lrc_err_px": int(lrc_err_px),
        "best_dv_px": int(b_dv),
        "arm_masked_samples": arm_hits,
    }


def _select_bbox_sample_points(
    primary_img: np.ndarray,
    u: int,
    v: int,
    bbox: list[int],
) -> list[tuple[int, int]]:
    """Choose center point + horizontal waist-band sample points strictly centered around requested (u, v).
    Keeping all samples inside a narrow vertical band around `v` prevents tall bottle caps/necks (which are
    closer/higher in tilted head views) from pulling waist depth upward by 4~6 cm.
    """
    import cv2

    ph, pw = primary_img.shape[:2]
    pts: list[tuple[int, int]] = [(u, v)]
    x1, y1, x2, y2 = bbox
    bw, bh = max(1, x2 - x1), max(1, y2 - y1)
    if bw < 20 or bh < 20:
        return pts

    # Restrict vertical band strictly around requested waist row `v` (+-14% of bbox height, clipped inside bbox)
    band_half_h = max(8, int(round(0.14 * bh)))
    vy1 = max(0, max(int(round(y1 + 0.15 * bh)), v - band_half_h))
    vy2 = min(ph - 1, min(int(round(y2 - 0.12 * bh)), v + band_half_h))
    if vy2 <= vy1 + 4:
        vy1 = max(0, v - 8)
        vy2 = min(ph - 1, v + 8)

    # Waist-band horizontal & micro-vertical offsets
    cand_offsets = (
        (-0.18 * bw, 0.0),
        (0.18 * bw, 0.0),
        (0.0, -0.55 * band_half_h),
        (0.0, 0.55 * band_half_h),
    )
    for dx, dy in cand_offsets:
        px = int(max(x1 + int(0.15 * bw), min(x2 - int(0.15 * bw), round(u + dx))))
        py = int(max(vy1, min(vy2, round(v + dy))))
        px = max(0, min(pw - 1, px))
        py = max(0, min(ph - 1, py))
        if all(math.hypot(px - qx, py - qy) >= max(6.0, 0.08 * min(bw, bh)) for qx, qy in pts):
            pts.append((px, py))

    # Add up to 2 highest-gradient pixels strictly INSIDE the waist band (locks onto label print, never cap!)
    ix1 = max(0, int(round(x1 + 0.16 * bw)))
    ix2 = min(pw, int(round(x2 - 0.16 * bw)))
    iy1 = vy1
    iy2 = min(ph, vy2 + 1)
    if ix2 - ix1 >= 10 and iy2 - iy1 >= 8:
        roi = cv2.cvtColor(primary_img[iy1:iy2, ix1:ix2], cv2.COLOR_BGR2GRAY)
        gx = cv2.Sobel(roi, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(roi, cv2.CV_32F, 0, 1, ksize=3)
        gmag = cv2.GaussianBlur(np.hypot(gx, gy), (5, 5), 0)
        flat = gmag.reshape(-1)
        order = np.argsort(flat)[::-1]
        rw = ix2 - ix1
        added = 0
        min_sep = max(8.0, 0.12 * min(bw, bh))
        for flat_idx in order[:400]:
            ry, rx = divmod(int(flat_idx), rw)
            px, py = ix1 + rx, iy1 + ry
            if all(math.hypot(px - qx, py - qy) >= min_sep for qx, qy in pts):
                pts.append((px, py))
                added += 1
                if added >= 2:
                    break
    return pts


def _stereo_triangulate_multi_point(
    primary_cam: str,
    primary_img: np.ndarray,
    u: int,
    v: int,
    bbox: list[int],
    img_sl: np.ndarray,
    img_sr: np.ndarray,
    hinfos: dict,
    T_map: dict[str, np.ndarray],
    baseline_m: float,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
    stereo_ctx: dict | None = None,
) -> dict:
    """Pure stereo depth fallback along primary ray using multi-point gradient+ZNCC voting + LRC."""
    ph, pw = primary_img.shape[:2]
    if stereo_ctx is None:
        stereo_ctx = _prepare_rectified_stereo(img_sl, img_sr, hinfos["stereo_left"], hinfos["stereo_right"], scale=0.5)
    T_base_sl = T_map["stereo_left"]
    origin_main, dir_main = camera_pixel_to_ray_base(primary_cam, u, v, pw, ph, hinfos, T_map)

    sample_pts = _select_bbox_sample_points(primary_img, u, v, bbox)
    samples_info = []
    valid_depths: list[float] = []
    valid_scores: list[float] = []
    all_scores: list[float] = []
    best_single = None

    for idx, (su, sv) in enumerate(sample_pts):
        o_s, d_s = camera_pixel_to_ray_base(primary_cam, su, sv, pw, ph, hinfos, T_map)
        m = _stereo_match_single_ray(stereo_ctx, baseline_m, T_base_sl, o_s, d_s, arm_spheres=arm_spheres)
        t_proj = None
        if m["t_m"] is not None:
            p_s = o_s + float(m["t_m"]) * d_s
            # Project matched 3D sample depth onto the main ray direction so off-center points stay geometrically consistent
            t_proj = float(np.dot(p_s - origin_main, dir_main))
            if t_proj <= 0.18 or t_proj > 2.40:
                t_proj = None
        all_scores.append(float(m["score"]))
        samples_info.append(
            {
                "idx": idx,
                "pixel": [su, sv],
                "t_m": round(t_proj, 4) if t_proj is not None else None,
                "score": m["score"],
                "lrc_ok": m["lrc_ok"],
                "lrc_err_px": m["lrc_err_px"],
            }
        )
        if t_proj is not None and m["lrc_ok"] and m["score"] >= 0.46:
            valid_depths.append(t_proj)
            valid_scores.append(float(m["score"]))
        if t_proj is not None and (best_single is None or m["score"] > best_single["score"]):
            best_single = {"t_m": t_proj, "score": m["score"], "lrc_ok": m["lrc_ok"], "lrc_err_px": m["lrc_err_px"]}

    if len(valid_depths) >= 2:
        arr = np.asarray(valid_depths, dtype=np.float64)
        # Symmetric IQR median (no foreground_bias) avoids pulling waist depth prematurely closer/higher
        t_final = _iqr_foreground_median(arr, foreground_bias=False)
        inlier_mask = np.abs(arr - t_final) <= 0.06
        inlier_n = int(np.sum(inlier_mask))
        spread_m = float(np.std(arr[inlier_mask])) if inlier_n >= 2 else 0.0
        conf_score = float(np.median(np.asarray(valid_scores)[inlier_mask])) if inlier_n >= 1 else float(np.max(valid_scores))
        return {
            "ok": True,
            "t_m": float(t_final),
            "score": round(conf_score, 3),
            "inliers": inlier_n,
            "valid_samples": len(valid_depths),
            "total_samples": len(sample_pts),
            "spread_m": round(spread_m, 4),
            "depth_source": "stereo_multipoint_lrc",
            "samples": samples_info,
        }

    # Single high-confidence LRC-verified match is acceptable (e.g. small cap/tag)
    if len(valid_depths) == 1 and valid_scores[0] >= 0.56:
        return {
            "ok": True,
            "t_m": float(valid_depths[0]),
            "score": round(float(valid_scores[0]), 3),
            "inliers": 1,
            "valid_samples": 1,
            "total_samples": len(sample_pts),
            "spread_m": 0.0,
            "depth_source": "stereo_single_high_conf_lrc",
            "samples": samples_info,
        }

    return {
        "ok": False,
        "t_m": best_single["t_m"] if best_single else None,
        "score": round(float(best_single["score"]), 3) if best_single else round(max(all_scores, default=-1.0), 3),
        "inliers": len(valid_depths),
        "valid_samples": len(valid_depths),
        "total_samples": len(sample_pts),
        "lrc_ok": best_single["lrc_ok"] if best_single else False,
        "depth_source": "stereo_low_confidence_rejected",
        "samples": samples_info,
    }


def _rgbd_active_depth_locate(
    cc: ControlCoreHttp,
    cfg: dict,
    kin,
    base_frame: str,
    head_q: dict[str, float],
    ray_origin_base: np.ndarray,
    ray_dir_base: np.ndarray,
    primary_cam: str = "stereo_left",
    direct_pixel: tuple[int, int] | None = None,
    direct_rgb_size: tuple[int, int] | None = None,
    direct_bbox: list[int] | None = None,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
    depth_mm_pre: np.ndarray | None = None,
    info_pre: dict | None = None,
) -> dict:
    """Plan C: Head 43-deg downward active RGB-D depth extraction (both direct rgbd_rgb and cross-ray).

    Automatically yields `{ok: False, in_fov: False}` for eye-level / upper shelves outside RGB-D FoV,
    while delivering millimeter-scale active depth for tabletop/box/lower-shelf objects.
    """
    import cv2

    rf_cfg = cfg.get("rgbd_fusion") or {}
    max_depth_m = float(rf_cfg.get("max_depth_m", 1.65))
    try:
        info = info_pre if info_pre is not None else cc.get_json("/v1/x2/vision/rgbd_depth/info")
        if depth_mm_pre is not None:
            depth_mm = depth_mm_pre
        else:
            dep_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_depth/raw")
            depth_mm = cv2.imdecode(np.frombuffer(dep_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
        if depth_mm is None or not info.get("fx"):
            return {"ok": False, "in_fov": False, "reason": "rgbd_depth_unavailable"}
        dh, dw = depth_mm.shape[:2]
        fx, fy, cx, cy = float(info["fx"]), float(info["fy"]), float(info["cx"]), float(info["cy"])
        T_base_rgbd, rgbd_cal_ok, rgbd_ext_src = compute_head_rgbd_transform(kin, cfg, base_frame, head_q)

        # Direct rgbd_rgb mode: sample robust patch directly around (u, v) in aligned upright depth map
        if primary_cam == "rgbd_rgb" and direct_pixel is not None and direct_rgb_size is not None:
            rw, rh = direct_rgb_size
            sx = dw / max(1.0, float(rw))
            sy = dh / max(1.0, float(rh))
            du = int(round(direct_pixel[0] * sx))
            dv = int(round(direct_pixel[1] * sy))
            bbox_d = (
                [
                    int(round(direct_bbox[0] * sx)),
                    int(round(direct_bbox[1] * sy)),
                    int(round(direct_bbox[2] * sx)),
                    int(round(direct_bbox[3] * sy)),
                ]
                if direct_bbox and len(direct_bbox) == 4
                else None
            )
            z_m, valid_ratio, used_r, valid_px = robust_depth_m(depth_mm, du, dv, bbox_depth=bbox_d)
            if not (0.18 <= z_m <= max_depth_m):
                return {"ok": False, "in_fov": True, "reason": "rgbd_depth_out_of_range", "z_m": round(z_m, 4)}
            # Compute local depth spread for inverse-variance fusion weight
            r_sp = max(6, min(20, used_r if used_r > 0 else 14))
            sp_patch = depth_mm[max(0, dv - r_sp) : min(dh, dv + r_sp + 1), max(0, du - r_sp) : min(dw, du + r_sp + 1)]
            sp_v = sp_patch[(sp_patch > 180) & (sp_patch < int(max_depth_m * 1000))].astype(np.float64) / 1000.0
            in_sp = sp_v[np.abs(sp_v - z_m) <= 0.05]
            spread_m = float(np.std(in_sp)) if in_sp.size >= 4 else 0.015
            p_cam = np.array([(du - cx) * z_m / fx, (dv - cy) * z_m / fy, z_m], dtype=np.float64)
            p_base = (T_base_rgbd @ np.append(p_cam, 1.0))[:3]
            if arm_spheres:
                hit_arm = _point_inside_arm(p_base, arm_spheres)
                if hit_arm is not None:
                    return {
                        "ok": False,
                        "in_fov": True,
                        "reason": "rgbd_hit_own_arm",
                        "occluding_arm": hit_arm,
                    }
            t_along = float(np.dot(p_base - ray_origin_base, ray_dir_base))
            score = float(np.clip(0.76 + 0.16 * min(1.0, valid_ratio / 0.45) - spread_m * 4.0, 0.55, 0.96))
            return {
                "ok": True,
                "in_fov": True,
                "t_m": float(t_along),
                "z_cam_m": round(float(z_m), 4),
                "score": round(score, 3),
                "spread_m": round(spread_m, 4),
                "valid_px": int(valid_px),
                "valid_ratio": round(float(valid_ratio), 3),
                "used_radius": int(used_r),
                "p_base_m": [round(float(v), 4) for v in p_base],
                "rgbd_extrinsics_source": rgbd_ext_src,
                "rgbd_calibrated": rgbd_cal_ok,
                "depth_info_estimated": bool(info.get("estimated", False)),
                "depth_source": "plan_c_rgbd_direct",
            }

        # Cross-camera ray check: march primary ray through downward RGB-D depth surface (nearest foreground crossing)
        T_rgbd_base = np.linalg.inv(T_base_rgbd)
        in_fov_any = False
        best_hit = None
        prev_signed: float | None = None
        prev_t: float | None = None
        for t in np.linspace(0.22, max_depth_m, 144):
            p_b = ray_origin_base + float(t) * ray_dir_base
            p_d = T_rgbd_base[:3, :3] @ p_b + T_rgbd_base[:3, 3]
            if p_d[2] <= 0.18:
                prev_signed = None
                continue
            u = int(round(fx * p_d[0] / p_d[2] + cx))
            v = int(round(fy * p_d[1] / p_d[2] + cy))
            if u < 6 or u >= dw - 6 or v < 6 or v >= dh - 6:
                prev_signed = None
                continue
            in_fov_any = True
            patch = depth_mm[v - 4 : v + 5, u - 4 : u + 5]
            valid = patch[(patch > 180) & (patch < int(max_depth_m * 1000) + 300)].astype(np.float64) / 1000.0
            if valid.size < 12:
                prev_signed = None
                continue
            q75, q25 = float(np.percentile(valid, 75)), float(np.percentile(valid, 25))
            if (q75 - q25) > 0.055:
                prev_signed = None
                continue
            z_med = float(np.median(valid))
            signed = float(p_d[2]) - z_med
            err = abs(signed)
            if prev_signed is not None and prev_t is not None and prev_signed < 0.0 <= signed and (signed - prev_signed) < 0.12:
                alpha = (-prev_signed) / max(1e-6, signed - prev_signed)
                t_cross = float(prev_t + alpha * (float(t) - prev_t))
                p_hit = ray_origin_base + t_cross * ray_dir_base
                if arm_spheres and _point_inside_arm(p_hit, arm_spheres) is not None:
                    prev_signed = signed
                    prev_t = float(t)
                    continue
                spread_m = float(np.std(valid))
                score = float(np.clip(0.78 + 0.003 * min(int(valid.size), 50) - spread_m * 4.0, 0.58, 0.95))
                return {
                    "ok": True,
                    "in_fov": True,
                    "t_m": float(t_cross),
                    "score": round(score, 3),
                    "spread_m": round(spread_m, 4),
                    "valid_px": int(valid.size),
                    "p_base_m": [round(float(x), 4) for x in p_hit],
                    "rgbd_extrinsics_source": rgbd_ext_src,
                    "rgbd_calibrated": rgbd_cal_ok,
                    "depth_info_estimated": bool(info.get("estimated", False)),
                    "depth_source": "plan_c_rgbd_cross_ray",
                }
            if err < 0.028:
                if arm_spheres and _point_inside_arm(p_b, arm_spheres) is not None:
                    prev_signed = signed
                    prev_t = float(t)
                    continue
                if best_hit is None or err < best_hit[1]:
                    best_hit = (float(t), err, float(np.std(valid)), int(valid.size), p_b.copy())
            prev_signed = signed
            prev_t = float(t)

        if best_hit is not None:
            t_b, _, sp_b, vpx_b, pb = best_hit
            score = float(np.clip(0.74 + 0.003 * min(vpx_b, 50) - sp_b * 4.0, 0.56, 0.93))
            return {
                "ok": True,
                "in_fov": True,
                "t_m": float(t_b),
                "score": round(score, 3),
                "spread_m": round(sp_b, 4),
                "valid_px": vpx_b,
                "p_base_m": [round(float(x), 4) for x in pb],
                "rgbd_extrinsics_source": rgbd_ext_src,
                "rgbd_calibrated": rgbd_cal_ok,
                "depth_info_estimated": bool(info.get("estimated", False)),
                "depth_source": "plan_c_rgbd_cross_ray",
            }
        return {"ok": False, "in_fov": in_fov_any, "reason": "no_rgbd_ray_surface_hit" if in_fov_any else "outside_rgbd_fov"}
    except Exception as exc:
        return {"ok": False, "in_fov": False, "reason": f"rgbd_error:{str(exc)[:80]}"}


def _rgbd_diagnostic_ray_check(
    cc: ControlCoreHttp,
    cfg: dict,
    kin,
    base_frame: str,
    head_q: dict[str, float],
    ray_origin_base: np.ndarray,
    ray_dir_base: np.ndarray,
) -> float | None:
    """Compatibility wrapper returning RGB-D ray depth (meters) or None."""
    res = _rgbd_active_depth_locate(cc, cfg, kin, base_frame, head_q, ray_origin_base, ray_dir_base)
    return float(res["t_m"]) if res.get("ok") and res.get("t_m") is not None else None


def _front_obstacle_min_m(cc: ControlCoreHttp, T_base_lidar: np.ndarray | None = None) -> float | None:
    """Measure closest obstacle ahead of torso using chest 3D LiDAR (base_link-aligned)."""
    try:
        lobs = cc.get_json("/v1/x2/lidar/obstacles_3d")
        raw_mm = lobs.get("points_mm") or []
        if lobs.get("stale") or len(raw_mm) < 9:
            return None
        pts = np.asarray(raw_mm, dtype=np.float64).reshape(-1, 3) / 1000.0
        frame_id = str(lobs.get("frame_id") or "")
        if T_base_lidar is not None and frame_id and frame_id != "base_link":
            T = np.asarray(T_base_lidar, dtype=np.float64).reshape(4, 4)
            pts = (pts @ T[:3, :3].T) + T[:3, 3]
        front = pts[
            (pts[:, 0] >= 0.16)
            & (pts[:, 0] <= 2.50)
            & (np.abs(pts[:, 1]) <= 0.28)
            & (pts[:, 2] >= -0.25)
            & (pts[:, 2] <= 0.65)
        ]
        if front.shape[0] < 3:
            return None
        return float(np.percentile(front[:, 0], 5))
    except Exception:
        return None


def _resolve_surface_to_center_m(cfg: dict, target_desc: str, depth_source: str) -> float:
    """Resolve horizontal front-surface -> object-center radius compensation (meters).

    Stereo/RGB-D measures the closest visible front wall of a bottle/can/box/fruit.
    Advancing along the horizontal viewing direction by ~half-diameter moves the target
    from the front surface into the nominal grasp center.
    Disabled ONLY when the target itself is a flat calibration marker/tag/surface — NOT when
    a 3D graspable object is merely described relative to a nearby marker (e.g. '方码左下方的红苹果').
    """
    desc = (target_desc or "").lower()
    if "tag" in (depth_source or "").lower():
        return 0.0
    object_nouns = (
        "苹果", "瓶", "杯", "罐", "盒", "橙", "橘", "梨", "桃", "香蕉", "果", "球",
        "饮料", "水", "纸巾", "玩具", "物体", "物品", "零食", "袋", "包", "筒",
        "apple", "bottle", "cup", "can", "box", "fruit", "mug", "orange", "banana", "toy",
    )
    marker_only_kw = ("apriltag", "aruco", "标定码", "标定板", "二维码", "calibration", "tag")
    if any(k in desc for k in marker_only_kw) and not any(n in desc for n in object_nouns):
        return 0.0
    default_m = float(cfg.get("kinematics", {}).get("surface_to_center_m", 0.028))
    cal_data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    if isinstance(cal_data, dict) and cal_data.get("surface_to_center_mm") is not None:
        try:
            v_mm = float(cal_data["surface_to_center_mm"])
            if 0.0 <= v_mm <= 80.0:
                default_m = v_mm / 1000.0
        except (TypeError, ValueError):
            pass
    return max(0.0, min(0.08, default_m))


def estimate_apparent_object_size_m(
    bbox: list[int] | None,
    rgb_size: list[int],
    cam_info: dict | None,
    depth_t_m: float,
) -> tuple[list[float] | None, float | None]:
    """Estimate visible object physical width/height (meters) from bbox & camera intrinsics at `depth_t_m`."""
    if not bbox or len(bbox) != 4 or not cam_info or depth_t_m <= 0.10:
        return None, None
    fx_raw = cam_info.get("fx")
    fy_raw = cam_info.get("fy") or fx_raw
    iw = float(cam_info.get("width") or rgb_size[0] or 1)
    ih = float(cam_info.get("height") or rgb_size[1] or 1)
    if not fx_raw or float(fx_raw) <= 1.0:
        return None, None
    pw = float(rgb_size[0] or iw)
    ph = float(rgb_size[1] or ih)
    fx_eff = float(fx_raw) * (pw / max(1.0, iw))
    fy_eff = float(fy_raw) * (ph / max(1.0, ih))
    bw_px = max(1.0, float(bbox[2] - bbox[0]))
    bh_px = max(1.0, float(bbox[3] - bbox[1]))
    w_m = round(float(np.clip((bw_px / fx_eff) * float(depth_t_m), 0.005, 0.50)), 4)
    h_m = round(float(np.clip((bh_px / fy_eff) * float(depth_t_m), 0.005, 0.50)), 4)
    sug_r = round(float(np.clip(0.5 * min(w_m, h_m), 0.005, 0.06)), 4)
    return [w_m, h_m], sug_r


def _backproject_rgbd_region_base(
    depth_mm: np.ndarray,
    rgbd_info: dict,
    T_base_rgbd: np.ndarray,
    x1: int,
    y1: int,
    x2: int,
    y2: int,
    step: int = 1,
    min_depth_mm: int = 180,
    max_depth_mm: int = 1650,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized backprojection of an aligned RGB-D depth ROI to base_link 3D points.
    Returns `(pts_base (N,3), u_valid (N,), v_valid (N,))` after filtering invalid depths and arm spheres.
    """
    dh, dw = depth_mm.shape[:2]
    cx1 = max(0, min(dw - 1, int(x1)))
    cy1 = max(0, min(dh - 1, int(y1)))
    cx2 = max(0, min(dw - 1, int(x2)))
    cy2 = max(0, min(dh - 1, int(y2)))
    if cx2 < cx1 or cy2 < cy1:
        empty3 = np.empty((0, 3), dtype=np.float64)
        empty1 = np.empty((0,), dtype=np.float64)
        return empty3, empty1, empty1

    iw = float(rgbd_info.get("width") or dw)
    ih = float(rgbd_info.get("height") or dh)
    sx = float(dw) / max(1.0, iw)
    sy = float(dh) / max(1.0, ih)
    fx = float(rgbd_info["fx"]) * sx
    fy = float(rgbd_info.get("fy") or rgbd_info["fx"]) * sy
    cx = float(rgbd_info["cx"]) * sx
    cy = float(rgbd_info["cy"]) * sy

    st = max(1, int(step))
    ys = np.arange(cy1, cy2 + 1, st, dtype=np.int32)
    xs = np.arange(cx1, cx2 + 1, st, dtype=np.int32)
    sub = depth_mm[np.ix_(ys, xs)]
    valid = (sub >= min_depth_mm) & (sub <= max_depth_mm)
    if not np.any(valid):
        empty3 = np.empty((0, 3), dtype=np.float64)
        empty1 = np.empty((0,), dtype=np.float64)
        return empty3, empty1, empty1

    uu, vv = np.meshgrid(xs.astype(np.float64), ys.astype(np.float64))
    u_v = uu[valid]
    v_v = vv[valid]
    z_c = sub[valid].astype(np.float64) / 1000.0
    x_c = (u_v - cx) * z_c / fx
    y_c = (v_v - cy) * z_c / fy
    pts_c = np.stack([x_c, y_c, z_c], axis=1)
    pts_b = (pts_c @ T_base_rgbd[:3, :3].T) + T_base_rgbd[:3, 3]

    if arm_spheres and pts_b.shape[0] > 0:
        keep = np.ones(pts_b.shape[0], dtype=bool)
        for _, _, center, rad in arm_spheres:
            d2 = np.sum((pts_b - center) ** 2, axis=1)
            keep &= d2 > (float(rad) ** 2)
        pts_b = pts_b[keep]
        u_v = u_v[keep]
        v_v = v_v[keep]
    return pts_b, u_v, v_v


def _dominant_local_surface_z(pts: np.ndarray, min_pts: int = 12) -> float | None:
    """Find dominant horizontal supporting-surface Z using a 1.5 cm histogram mode + horizontal spread gate."""
    if pts.shape[0] < min_pts:
        return None
    z_vals = pts[:, 2]
    bin_w = 0.015
    bins = np.floor(z_vals / bin_w).astype(np.int64)
    uniq, counts = np.unique(bins, return_counts=True)
    order = np.argsort(counts)[::-1]
    min_peak = max(6, int(0.14 * pts.shape[0]))
    for idx in order[:4]:
        if int(counts[idx]) < min_peak:
            break
        z_bin = (float(uniq[idx]) + 0.5) * bin_w
        inliers = pts[np.abs(z_vals - z_bin) <= 0.016]
        if inliers.shape[0] < max(8, min_pts // 2):
            continue
        xy_span = float(np.ptp(inliers[:, 0]) + np.ptp(inliers[:, 1]))
        if xy_span < 0.04:
            continue
        return float(np.median(inliers[:, 2]))
    return None


def _project_bbox_to_rgbd_depth(
    primary_cam: str,
    bbox: list[int] | None,
    primary_size: list[int],
    depth_shape: tuple[int, int],
    rgbd_info: dict,
    T_base_rgbd: np.ndarray,
    p_surface_hint_base: np.ndarray | None,
    apparent_size_m: list[float] | None,
) -> list[int] | None:
    """Map primary camera bbox into aligned `rgbd_depth_mm` pixel coordinates (or project from 3D hint)."""
    dh, dw = depth_shape
    if primary_cam == "rgbd_rgb" and bbox and len(bbox) == 4:
        pw = max(1.0, float(primary_size[0]))
        ph = max(1.0, float(primary_size[1]))
        sx = float(dw) / pw
        sy = float(dh) / ph
        x1 = int(max(0, min(dw - 1, round(bbox[0] * sx))))
        y1 = int(max(0, min(dh - 1, round(bbox[1] * sy))))
        x2 = int(max(0, min(dw - 1, round(bbox[2] * sx))))
        y2 = int(max(0, min(dh - 1, round(bbox[3] * sy))))
        if (x2 - x1) >= 4 and (y2 - y1) >= 4:
            return [x1, y1, x2, y2]
        return None
    if p_surface_hint_base is None:
        return None
    T_rgbd_base = np.linalg.inv(T_base_rgbd)
    p_c = (T_rgbd_base @ np.append(p_surface_hint_base, 1.0))[:3]
    if p_c[2] <= 0.16 or p_c[2] > 1.65:
        return None
    iw = float(rgbd_info.get("width") or dw)
    ih = float(rgbd_info.get("height") or dh)
    sx = float(dw) / max(1.0, iw)
    sy = float(dh) / max(1.0, ih)
    fx = float(rgbd_info["fx"]) * sx
    fy = float(rgbd_info.get("fy") or rgbd_info["fx"]) * sy
    cx = float(rgbd_info["cx"]) * sx
    cy = float(rgbd_info["cy"]) * sy
    uc = fx * p_c[0] / p_c[2] + cx
    vc = fy * p_c[1] / p_c[2] + cy
    if not (4 <= uc < dw - 4 and 4 <= vc < dh - 4):
        return None
    w_est = float(apparent_size_m[0]) if (apparent_size_m and len(apparent_size_m) == 2) else 0.08
    h_est = float(apparent_size_m[1]) if (apparent_size_m and len(apparent_size_m) == 2) else 0.08
    half_w_px = max(10.0, min(float(dw) * 0.30, 0.60 * w_est * fx / p_c[2]))
    half_h_px = max(10.0, min(float(dh) * 0.30, 0.60 * h_est * fy / p_c[2]))
    x1 = int(max(0, min(dw - 1, round(uc - half_w_px))))
    y1 = int(max(0, min(dh - 1, round(vc - half_h_px))))
    x2 = int(max(0, min(dw - 1, round(uc + half_w_px))))
    y2 = int(max(0, min(dh - 1, round(vc + half_h_px))))
    if (x2 - x1) < 8 or (y2 - y1) < 8:
        return None
    return [x1, y1, x2, y2]


def estimate_object_3d_space(
    depth_mm: np.ndarray | None,
    rgbd_info: dict | None,
    T_base_rgbd: np.ndarray | None,
    bbox_rgbd: list[int] | None,
    p_surface_hint_base: np.ndarray | None = None,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
    shelf_plane: dict | None = None,
    cfg: dict | None = None,
) -> dict:
    """Estimate object 3D occupancy space in `base_link` from aligned RGB-D depth + local support ring.

    Separates observed 3D surface facts (`visible_3d_bounds_m`) from geometric completion
    (`inferred_3d_box_m`, anchored to local `support_surface_z_m` and width-symmetry back-face prior)
    and derives OmniPicker-aligned `grasp_hints` (`side_grasp_z_band_m`, `width_fits_gripper_10cm`,
    `top_down_recommended`). Pure NumPy (< 5 ms).
    """
    if depth_mm is None or rgbd_info is None or T_base_rgbd is None or not rgbd_info.get("fx"):
        return {"ok": False, "reason": "rgbd_depth_or_info_unavailable"}
    if not bbox_rgbd or len(bbox_rgbd) != 4:
        return {"ok": False, "reason": "outside_rgbd_fov"}

    dh, dw = depth_mm.shape[:2]
    x1 = max(0, min(dw - 1, int(bbox_rgbd[0])))
    y1 = max(0, min(dh - 1, int(bbox_rgbd[1])))
    x2 = max(0, min(dw - 1, int(bbox_rgbd[2])))
    y2 = max(0, min(dh - 1, int(bbox_rgbd[3])))
    bw = x2 - x1
    bh = y2 - y1
    if bw < 6 or bh < 6:
        return {"ok": False, "reason": "bbox_too_small_in_rgbd"}

    rf_cfg = (cfg or {}).get("rgbd_fusion") or {}
    max_depth_mm = int(round(float(rf_cfg.get("max_depth_m", 1.65)) * 1000.0))
    claw_cfg = (cfg or {}).get("omnipicker_claw") or {}
    gripper_max_aperture_m = float(claw_cfg.get("max_aperture_m", 0.100))
    gripper_finger_depth_m = float(claw_cfg.get("finger_depth_m", 0.070))

    p_hint = np.asarray(p_surface_hint_base, dtype=np.float64).reshape(3) if p_surface_hint_base is not None else None

    # --- Step A: Local perimeter support-surface Z (handles stacked objects & box front-edges) ---
    gap = max(4, int(round(0.06 * max(bw, bh))))
    ring = max(14, min(44, int(round(0.32 * max(bw, bh)))))
    ring_step = 2 if max(bw, bh) >= 60 else 1
    ring_strips = [
        (x1 - ring, y2 + gap, x2 + ring, y2 + gap + ring),                      # bottom (front-side of object)
        (x1 - gap - ring, y1 + int(0.25 * bh), x1 - gap, y2 + gap + ring),      # left-side support
        (x2 + gap, y1 + int(0.25 * bh), x2 + gap + ring, y2 + gap + ring),      # right-side support
        (x1 - ring, y1 - gap - ring, x2 + ring, y1 - gap),                      # top-rear support (critical near box front edge!)
    ]
    ring_pts_list: list[np.ndarray] = []
    for rx1, ry1, rx2, ry2 in ring_strips:
        pts_s, _, _ = _backproject_rgbd_region_base(
            depth_mm, rgbd_info, T_base_rgbd, rx1, ry1, rx2, ry2,
            step=ring_step, min_depth_mm=180, max_depth_mm=max_depth_mm, arm_spheres=arm_spheres,
        )
        if pts_s.shape[0] > 0:
            ring_pts_list.append(pts_s)
    ring_pts = np.concatenate(ring_pts_list, axis=0) if ring_pts_list else np.empty((0, 3), dtype=np.float64)

    if ring_pts.shape[0] > 0 and p_hint is not None:
        d_xy = np.hypot(ring_pts[:, 0] - p_hint[0], ring_pts[:, 1] - p_hint[1])
        ring_near = ring_pts[
            (d_xy <= 0.28)
            & (ring_pts[:, 2] >= p_hint[2] - 0.24)
            & (ring_pts[:, 2] <= p_hint[2] + 0.015)
        ]
    else:
        ring_near = ring_pts

    z_local = _dominant_local_surface_z(ring_near, min_pts=12)
    z_lidar = (
        float(shelf_plane["z_mean_m"])
        if (isinstance(shelf_plane, dict) and shelf_plane.get("ok") and shelf_plane.get("z_mean_m") is not None)
        else None
    )
    support_z: float | None = None
    support_source = "none"
    if z_local is not None and z_lidar is not None:
        diff_z = z_local - z_lidar
        if abs(diff_z) <= 0.025:
            support_z = z_local
            support_source = "rgbd_local_ring_lidar_verified"
        elif diff_z > 0.025:
            # Local perimeter is higher than global LiDAR plane -> object is stacked on a box/book/riser
            support_z = z_local
            support_source = "rgbd_local_ring_elevated_over_lidar"
        else:
            # Local ring lower than LiDAR plane: prefer the plane closer underneath p_hint (protects box front-edge drop-off)
            if p_hint is not None and (p_hint[2] - 0.24) <= z_lidar <= (p_hint[2] + 0.012):
                support_z = z_lidar
                support_source = "lidar_shelf_plane_preferred_over_low_ring"
            else:
                support_z = z_local
                support_source = "rgbd_local_ring"
    elif z_local is not None:
        support_z = z_local
        support_source = "rgbd_local_ring"
    elif z_lidar is not None and (p_hint is None or (p_hint[2] - 0.28) <= z_lidar <= (p_hint[2] + 0.015)):
        support_z = z_lidar
        support_source = "lidar_shelf_plane_fallback"

    # --- Step B: Foreground 3D point cloud inside bbox (with flat-object fallback) ---
    box_step = 1 if max(bw, bh) <= 85 else (2 if max(bw, bh) <= 180 else 3)
    pts_box, u_box, v_box = _backproject_rgbd_region_base(
        depth_mm, rgbd_info, T_base_rgbd, x1, y1, x2, y2,
        step=box_step, min_depth_mm=180, max_depth_mm=max_depth_mm, arm_spheres=arm_spheres,
    )
    if pts_box.shape[0] < 6:
        return {
            "ok": False,
            "reason": "insufficient_bbox_depth_points",
            "support_surface_z_m": round(float(support_z), 4) if support_z is not None else None,
            "support_surface_source": support_source,
            "bbox_rgbd": [x1, y1, x2, y2],
        }

    # Pre-filter extreme background walls / unrelated far objects peeking into bbox corners
    if p_hint is not None:
        near_mask = (
            (np.abs(pts_box[:, 0] - p_hint[0]) <= 0.24)
            & (np.abs(pts_box[:, 1] - p_hint[1]) <= 0.24)
            & (pts_box[:, 2] <= p_hint[2] + 0.26)
        )
        if int(np.sum(near_mask)) >= 6:
            pts_box = pts_box[near_mask]
            u_box = u_box[near_mask]
            v_box = v_box[near_mask]

    uc_b = 0.5 * (x1 + x2)
    vc_b = 0.5 * (y1 + y2)
    ell_r2 = ((u_box - uc_b) / max(1.0, 0.44 * bw)) ** 2 + ((v_box - vc_b) / max(1.0, 0.44 * bh)) ** 2

    def _cluster_foreground(pts_in: np.ndarray) -> np.ndarray:
        if pts_in.shape[0] < 6:
            return pts_in
        # Keep the coherent foreground object cluster along robot +X (depth)
        x_anchor = float(p_hint[0]) if p_hint is not None else float(np.percentile(pts_in[:, 0], 30))
        x_p25 = float(np.percentile(pts_in[:, 0], 25))
        x_ref = min(x_anchor, x_p25 + 0.04) if p_hint is not None else x_p25
        fg = pts_in[(pts_in[:, 0] >= x_ref - 0.12) & (pts_in[:, 0] <= x_ref + 0.18)]
        return fg if fg.shape[0] >= 6 else pts_in

    extraction_mode = "foreground_above_surface"
    if support_z is not None:
        above_std = pts_box[pts_box[:, 2] >= (support_z + 0.012)]
        p_obj = _cluster_foreground(above_std)
        if p_obj.shape[0] < 12:
            # Flat / low-profile object fallback (< 1.5 cm tall)
            extraction_mode = "flat_object_fallback"
            above_low = pts_box[(pts_box[:, 2] >= (support_z + 0.004)) & (ell_r2 <= 1.0)]
            if above_low.shape[0] >= 8:
                p_obj = _cluster_foreground(above_low)
            else:
                inner_ell = pts_box[(ell_r2 <= 0.52) & (pts_box[:, 2] >= (support_z - 0.008))]
                p_obj = _cluster_foreground(inner_ell) if inner_ell.shape[0] >= 6 else _cluster_foreground(pts_box[ell_r2 <= 1.0])
    else:
        extraction_mode = "no_support_surface_cluster"
        in_ell = pts_box[ell_r2 <= 1.0]
        p_obj = _cluster_foreground(in_ell if in_ell.shape[0] >= 8 else pts_box)

    if p_obj.shape[0] < 6:
        return {
            "ok": False,
            "reason": "insufficient_object_3d_points",
            "extraction_mode": extraction_mode,
            "support_surface_z_m": round(float(support_z), 4) if support_z is not None else None,
            "support_surface_source": support_source,
            "bbox_rgbd": [x1, y1, x2, y2],
        }

    # --- Step C: Observed 3D bounds vs. geometrically completed 3D box ---
    x_front = float(np.percentile(p_obj[:, 0], 5))
    x_vis_back = max(x_front, float(np.percentile(p_obj[:, 0], 95)))
    y_min = float(np.percentile(p_obj[:, 1], 5))
    y_max = max(y_min, float(np.percentile(p_obj[:, 1], 95)))
    z_vis_min = float(np.percentile(p_obj[:, 2], 5))
    z_max = max(z_vis_min, float(np.percentile(p_obj[:, 2], 95)))

    visible_3d_bounds_m = {
        "x": [round(x_front, 4), round(x_vis_back, 4)],
        "y": [round(y_min, 4), round(y_max, 4)],
        "z": [round(z_vis_min, 4), round(z_max, 4)],
        "point_count": int(p_obj.shape[0]),
    }

    width_y = max(0.005, y_max - y_min)
    if support_z is not None and support_z <= (z_max - 0.003):
        z_min = float(support_z)
        bottom_anchored_to_support = True
    else:
        z_min = min(z_vis_min, float(support_z)) if support_z is not None else z_vis_min
        z_max = max(z_max, z_min + 0.005)
        bottom_anchored_to_support = False
    height_z = max(0.005, z_max - z_min)
    vis_depth_x = max(0.005, x_vis_back - x_front)

    # Symmetry prior for self-occluded far back face on standing 3D objects (skipped for flat top-seen objects)
    back_face_inferred = False
    sym_depth_cap = min(width_y, 0.14)
    if extraction_mode != "flat_object_fallback" and height_z >= 0.025 and vis_depth_x < 0.88 * sym_depth_cap:
        x_back = x_front + sym_depth_cap
        back_face_inferred = True
    else:
        x_back = x_vis_back
    depth_x = max(0.005, x_back - x_front)

    center = [
        0.5 * (x_front + x_back),
        0.5 * (y_min + y_max),
        0.5 * (z_min + z_max),
    ]
    inferred_3d_box_m = {
        "x": [round(x_front, 4), round(x_back, 4)],
        "y": [round(y_min, 4), round(y_max, 4)],
        "z": [round(z_min, 4), round(z_max, 4)],
        "center": [round(center[0], 4), round(center[1], 4), round(center[2], 4)],
        "extents_xyz": [round(depth_x, 4), round(width_y, 4), round(height_z, 4)],
        "bottom_anchored_to_support": bottom_anchored_to_support,
        "back_face_inferred": back_face_inferred,
    }

    # --- Step D: OmniPicker-aligned grasp_hints ---
    z_band_lo = max(z_min + 0.022, z_min + 0.28 * height_z) if support_z is not None else (z_min + 0.25 * height_z)
    z_band_hi = min(z_max - 0.010, z_min + 0.72 * height_z)
    top_down_recommended = bool(extraction_mode == "flat_object_fallback" or height_z < 0.032 or z_band_hi < z_band_lo)
    if top_down_recommended:
        z_lo_out = min(z_band_lo, z_max)
        z_hi_out = max(z_band_lo, z_max)
        z_grasp = max(z_min + 0.015, center[2])
    else:
        z_lo_out = z_band_lo
        z_hi_out = z_band_hi
        z_grasp = float(np.clip(center[2], z_lo_out, z_hi_out))

    width_fits_10cm = bool(width_y <= (gripper_max_aperture_m - 0.008))
    depth_fits_7cm = bool(depth_x <= (gripper_finger_depth_m + 0.025))
    suggested_grasp_center_m = [round(center[0], 4), round(center[1], 4), round(z_grasp, 4)]
    z_corr_mm = round((z_grasp - float(p_hint[2])) * 1000.0, 1) if p_hint is not None else None

    grasp_hints = {
        "side_grasp_z_band_m": [round(z_lo_out, 4), round(z_hi_out, 4)],
        "width_fits_gripper_10cm": width_fits_10cm,
        "depth_fits_fingers_7cm": depth_fits_7cm,
        "top_down_recommended": top_down_recommended,
        "suggested_grasp_center_m": suggested_grasp_center_m,
        "z_correction_vs_surface_mm": z_corr_mm,
        "gripper_max_aperture_m": round(gripper_max_aperture_m, 4),
        "gripper_finger_depth_m": round(gripper_finger_depth_m, 4),
    }

    return {
        "ok": True,
        "extraction_mode": extraction_mode,
        "support_surface_z_m": round(float(support_z), 4) if support_z is not None else None,
        "support_surface_source": support_source,
        "lidar_shelf_plane_z_m": round(float(z_lidar), 4) if z_lidar is not None else None,
        "bbox_rgbd": [x1, y1, x2, y2],
        "visible_3d_bounds_m": visible_3d_bounds_m,
        "inferred_3d_box_m": inferred_3d_box_m,
        "grasp_hints": grasp_hints,
    }


def _finalize_result(
    cfg: dict,
    target_desc: str,
    camera: str,
    grounding_source: str,
    depth_source: str,
    p_base: np.ndarray,
    pixel: list[int],
    bbox: list[int],
    rgb_size: list[int],
    head_yaw: float,
    head_pitch: float,
    det_conf: float,
    overlays: dict | None = None,
    front_obstacle_min_m: float | None = None,
    extra: dict | None = None,
    object_3d_space: dict | None = None,
) -> dict:
    p_surface = np.asarray(p_base, dtype=np.float64).copy()
    surf_comp_m = _resolve_surface_to_center_m(cfg, target_desc, depth_source)
    p_grasp = p_surface.copy()
    center_source = "surface_raw"
    use_3d_box = bool(
        isinstance(object_3d_space, dict)
        and object_3d_space.get("ok")
        and isinstance(object_3d_space.get("grasp_hints"), dict)
        and isinstance(object_3d_space["grasp_hints"].get("suggested_grasp_center_m"), list)
        and len(object_3d_space["grasp_hints"]["suggested_grasp_center_m"]) == 3
        and surf_comp_m > 1e-4  # skip 3D center override for flat AprilTag/ArUco calibration markers
    )
    if use_3d_box:
        p_grasp = np.asarray(object_3d_space["grasp_hints"]["suggested_grasp_center_m"], dtype=np.float64)
        center_source = "inferred_3d_box"
    elif surf_comp_m > 1e-4:
        # Fallback when outside RGB-D FoV or 3D box unavailable: advance horizontally along robot->target XY ray
        horiz = np.array([max(0.05, p_surface[0]), p_surface[1], 0.0], dtype=np.float64)
        hnorm = float(np.linalg.norm(horiz))
        hdir = horiz / hnorm if hnorm > 1e-6 else np.array([1.0, 0.0, 0.0], dtype=np.float64)
        p_grasp = p_surface + hdir * surf_comp_m
        center_source = "surface_plus_xy_fallback"
    p_base = p_grasp

    recommended_arm = "left" if p_base[1] >= 0.0 else "right"
    if p_base[1] > 0.04:
        side_label = "left"
    elif p_base[1] < -0.04:
        side_label = "right"
    else:
        side_label = "center"

    wb = cfg["workspace_bounds_base_m"]
    shoulder_anchor = np.array([0.0033, 0.143 if recommended_arm == "left" else -0.143, 0.3967], dtype=np.float64)
    dist_from_shoulder = float(np.linalg.norm(p_base - shoulder_anchor))
    # Dynamically align max reach & x_max with persisted tcp_offsets_m so longer OmniPicker TCPs are never falsely rejected
    kin_cfg = cfg.get("kinematics") or {}
    tcp_default = kin_cfg.get(f"{recommended_arm}_tcp_offset_m", [0.0, 0.0, -0.18])
    tcp_len_m = abs(float(tcp_default[2])) if isinstance(tcp_default, (list, tuple)) and len(tcp_default) == 3 else 0.18
    cal_h, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    if isinstance(cal_h, dict) and (cal_h.get("physical_params_saved") or cal_h.get("calibrated")):
        saved_tcp = (cal_h.get("tcp_offsets_m") or {}).get(recommended_arm)
        if isinstance(saved_tcp, (list, tuple)) and len(saved_tcp) == 3:
            tcp_len_m = abs(float(saved_tcp[2]))
    dyn_reach = round(0.4067 + tcp_len_m + 0.008, 4)  # upper(0.2042) + forearm(0.2025) + tcp + 8mm slack
    max_reach = max(float(wb.get("max_shoulder_reach_m", 0.595)), dyn_reach)
    x_max = max(float(wb["x"][1]), dyn_reach)
    reachable = bool(
        wb["x"][0] <= p_base[0] <= x_max
        and wb["y"][0] <= p_base[1] <= wb["y"][1]
        and wb["z"][0] <= p_base[2] <= wb["z"][1]
        and dist_from_shoulder <= max_reach
    )
    front_clearance_blocked = bool(front_obstacle_min_m is not None and front_obstacle_min_m < 0.40)
    out = {
        "ok": True,
        "target": target_desc,
        "camera": camera,
        "grounding_source": grounding_source,
        "depth_source": depth_source,
        "center_source": center_source,
        "pixel": pixel,
        "rgb_size": rgb_size,
        "bbox": bbox,
        "overlays": overlays or {camera: {"pixel": pixel, "bbox": bbox, "size": rgb_size}},
        "surface_point_base_m": [round(float(v_), 4) for v_ in p_surface],
        "surface_to_center_mm_applied": round(float(np.linalg.norm(p_base[:2] - p_surface[:2])) * 1000.0, 1) if use_3d_box else round(surf_comp_m * 1000.0, 1),
        "point_base_m": [round(float(v_), 4) for v_ in p_base],
        "side_in_robot_frame": side_label,
        "recommended_arm": recommended_arm,
        "distance_from_shoulder_m": round(dist_from_shoulder, 4),
        "max_shoulder_reach_m": round(max_reach, 4),
        "reachable": reachable,
        "front_obstacle_min_m": round(float(front_obstacle_min_m), 4) if front_obstacle_min_m is not None else None,
        "front_clearance_blocked": front_clearance_blocked,
        "confidence": round(float(det_conf), 3),
        "head_q_rad": [round(head_yaw, 4), round(head_pitch, 4)],
    }
    if isinstance(object_3d_space, dict):
        out["object_3d_space"] = object_3d_space
        if object_3d_space.get("ok"):
            out["support_surface_z_m"] = object_3d_space.get("support_surface_z_m")
            out["visible_3d_bounds_m"] = object_3d_space.get("visible_3d_bounds_m")
            out["inferred_3d_box_m"] = object_3d_space.get("inferred_3d_box_m")
            out["grasp_hints"] = object_3d_space.get("grasp_hints")
    if not reachable and p_base[0] > x_max and not front_clearance_blocked:
        out["recommended_step_forward_m"] = round(float(p_base[0] - 0.48), 3)
    elif not reachable and front_clearance_blocked:
        out["reachability_note"] = (
            f"前方箱/桌前壁约 {front_obstacle_min_m:.2f} m，继续直行会触发自动刹车；"
            "可考虑后退(vx<0)并侧移/微转从更近一侧切入，或在确认安全时微调角度后复测。"
        )
    elif reachable:
        out["reachability_note"] = (
            f"目标已在机械臂物理可达工作空间内 (肩距 {dist_from_shoulder:.3f} m <= {max_reach:.3f} m)，"
            f"可直接切入 ready_pick 并尝试用 {recommended_arm} 臂执行抓取。"
        )
    if extra:
        out.update(extra)
    return out


def _hdr_int(hdrs: dict[str, str] | None, key: str) -> int | None:
    if not hdrs:
        return None
    v = hdrs.get(key.lower())
    if v is None:
        return None
    try:
        return int(v)
    except (TypeError, ValueError):
        return None


def _diff_mm(a: float | None, b: float | None) -> float | None:
    if a is None or b is None:
        return None
    return round((float(a) - float(b)) * 1000.0, 1)


def _live_tcp_snapshot(kin, cfg: dict, base_frame: str, tel: dict) -> dict[str, list[float] | None]:
    out: dict[str, list[float] | None] = {"left": None, "right": None}
    q_map = extract_body_q_map(tel)
    for side in ("left", "right"):
        if f"{side}_shoulder_pitch_joint" not in q_map or f"{side}_elbow_joint" not in q_map:
            continue
        ee = cfg["kinematics"].get(f"{side}_ee_frame", f"{side}_gripper_tcp")
        try:
            p = kin.fk(base_frame, ee, q_map)[:3, 3]
            out[side] = [round(float(v), 4) for v in p]
        except Exception:
            pass
    return out


def _emit_locate_probe(cfg: dict, record: dict) -> str | None:
    diag_cfg = cfg.get("diagnostics") or {}
    if diag_cfg.get("probe_enabled") is False:
        return None
    fname = str(diag_cfg.get("locate_probe_file") or "x2_locate_probe.jsonl")
    return append_probe_jsonl(fname, record)


def locate_target(
    cfg: dict,
    target_desc: str,
    pixel_override: tuple[int, int] | None = None,
    norm1000_point: tuple[float, float] | None = None,
    norm1000_bbox: tuple[float, float, float, float] | None = None,
    camera: str = "rgbd_rgb",
    enable_neural_stereo: bool = True,
    enable_lidar_fusion: bool = True,
    enable_rgbd_fusion: bool = True,
) -> dict:
    import cv2

    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    tel = cc.get_json("/v1/x2/telemetry")
    joints = {j["name"]: j for j in tel.get("joints", [])}
    for req_j in ("head_yaw_joint", "head_pitch_joint"):
        if req_j not in joints or joints[req_j].get("stale") or joints[req_j].get("feedback") is None:
            raise RuntimeError(f"head_joint_feedback_stale_or_missing:{req_j}")
    head_yaw = float(joints["head_yaw_joint"]["feedback"])
    head_pitch = float(joints["head_pitch_joint"]["feedback"])
    waist_q = extract_waist_q_map(tel)
    head_q = extract_body_q_map(tel)
    head_q["head_yaw_joint"] = head_yaw
    head_q["head_pitch_joint"] = head_pitch

    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    cam = (camera or "rgbd_rgb").strip().lower()
    lf_cfg = cfg.get("lidar_fusion") or {}
    rf_cfg = cfg.get("rgbd_fusion") or {}
    ns_cfg = cfg.get("neural_stereo") or {}

    lidar_mount_xyz = lf_cfg.get("chest_lidar_in_torso_m") or [0.102633, 0.0, 0.181587]
    try:
        T_base_torso = kin.fk(base_frame, "torso_link", head_q)
        T_base_lidar = T_base_torso @ make_transform(lidar_mount_xyz, [0.0, 0.0, 0.0])
    except Exception:
        T_base_lidar = None

    front_obs_m = _front_obstacle_min_m(cc, T_base_lidar=T_base_lidar)
    arm_spheres = _collect_live_arm_spheres(cfg, kin, tel)
    live_tcps = _live_tcp_snapshot(kin, cfg, base_frame, tel)

    # Fetch head stereo/center camera infos (best-effort when camera == rgbd_rgb so RGB-D+LiDAR still works if stereo info absent)
    hinfos: dict = {}
    baseline_m = 0.0582
    stereo_available = False
    stereo_info_ready = False
    stereo_streams_fresh: bool | None = None
    stereo_offline_reason: str | None = None
    T_map: dict[str, np.ndarray] = {}
    cal_active = False
    try:
        hinfo_resp = cc.get_json("/v1/x2/vision/head_cameras/info")
        hinfos = dict(hinfo_resp.get("cameras") or {})
        baseline_m = float(hinfo_resp.get("stereo_baseline_m") or 0.0582)
        if "stereo_streams_fresh" in hinfo_resp:
            stereo_streams_fresh = bool(hinfo_resp.get("stereo_streams_fresh"))
        if "stereo_left" in hinfos and "stereo_right" in hinfos:
            stereo_info_ready = True
            T_base_center, T_base_sl, T_base_sr, cal_head = compute_head_eye_transforms(
                kin, base_frame, head_q, hinfos["stereo_left"], hinfos["stereo_right"], baseline_m
            )
            T_map["front_center"] = T_base_center
            T_map["stereo_left"] = T_base_sl
            T_map["stereo_right"] = T_base_sr
            cal_active = cal_active or cal_head
            stereo_available = True
        else:
            stereo_offline_reason = "stereo_camera_info_missing"
    except Exception as exc:
        stereo_offline_reason = f"stereo_info_fetch_error:{exc}"
        if cam in ("front_center", "stereo_left", "stereo_right"):
            raise

    if cam in ("front_center", "stereo_left", "stereo_right") and (cam not in hinfos or not stereo_available):
        raise RuntimeError(f"head_stereo_camera_info_unavailable:camera={cam}")

    # Track any legacy calibration physical-gate rejections across head cameras
    cal_rejected_by_cam: dict[str, str] = {}
    for _cname in ("rgbd_head_front", "front_center", "stereo_left"):
        _, _, _, _rej = load_head_camera_extrinsic_spec_with_meta(_cname)
        if _rej:
            cal_rejected_by_cam[_cname] = _rej
    calibration_rejected_reason: str | None = (
        cal_rejected_by_cam.get("rgbd_head_front")
        or next(iter(cal_rejected_by_cam.values()), None)
    )

    # Load downward 43-deg head RGB-D transform & optional pre-fetched info/depth
    T_base_rgbd, rgbd_cal_ok, rgbd_ext_src = compute_head_rgbd_transform(kin, cfg, base_frame, head_q)
    T_map["rgbd_rgb"] = T_base_rgbd
    cal_active = cal_active or rgbd_cal_ok

    rgbd_depth_mm: np.ndarray | None = None
    rgbd_info: dict | None = None
    rgbd_depth_hdrs: dict[str, str] = {}
    if cam == "rgbd_rgb" or (enable_rgbd_fusion and bool(rf_cfg.get("enabled", True))):
        try:
            dep_bytes, rgbd_depth_hdrs = cc.get_bytes("/v1/x2/vision/rgbd_depth/raw")
            rgbd_info = cc.get_json("/v1/x2/vision/rgbd_depth/info")
            rgbd_depth_mm = cv2.imdecode(np.frombuffer(dep_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
            if rgbd_info and rgbd_info.get("fx"):
                hinfos["rgbd_rgb"] = rgbd_info
        except Exception:
            if cam == "rgbd_rgb":
                raise RuntimeError("rgbd_depth_or_info_unavailable")

    if cam == "rgbd_rgb" and "rgbd_rgb" not in hinfos:
        raise RuntimeError("rgbd_camera_info_unavailable")

    # Fetch primary image and head stereo pair (capturing frame sequence & age headers for sync diagnostics)
    primary_bytes, primary_hdrs = cc.get_bytes(f"/v1/x2/vision/{cam}/frame.jpg")
    primary_img = cv2.imdecode(np.frombuffer(primary_bytes, np.uint8), cv2.IMREAD_COLOR)
    if primary_img is None:
        raise RuntimeError(f"failed_to_decode_camera_frame:{cam}")
    ph, pw = primary_img.shape[:2]

    # Legacy 180-deg handling ONLY if rgbd stream is somehow un-rectified
    if cam == "rgbd_rgb" and rgbd_info is not None:
        _, cfg_rotated_180 = load_extrinsics_meta(cfg)
        stream_upright = bool(rgbd_info.get("upright_rectified", True))
        need_local_180 = (not stream_upright) and cfg_rotated_180
    else:
        need_local_180 = False

    u, v, bbox, det_conf, grounding_source = _resolve_2d_coords(
        primary_bytes, pw, ph, target_desc, pixel_override, norm1000_point, norm1000_bbox, allow_waist_adjust=True
    )
    if need_local_180 and pixel_override is None:
        u, v, bbox = upright_to_raw_180(u, v, bbox, pw, ph)

    ray_origin_base, ray_dir_base = camera_pixel_to_ray_base(cam, u, v, pw, ph, hinfos, T_map)
    occ_arm, occ_t = _ray_arm_occlusion(ray_origin_base, ray_dir_base, arm_spheres, t_max=0.80)

    # ---- PLAN C: Downward 43-deg Head RGB-D Active Depth (direct for rgbd_rgb, cross-ray for head cams) ----
    rgbd_res: dict | None = None
    if (cam == "rgbd_rgb" or (enable_rgbd_fusion and bool(rf_cfg.get("enabled", True)))) and rgbd_depth_mm is not None and rgbd_info is not None:
        rgbd_res = _rgbd_active_depth_locate(
            cc,
            cfg,
            kin,
            base_frame,
            head_q,
            ray_origin_base,
            ray_dir_base,
            primary_cam=cam,
            direct_pixel=(u, v) if cam == "rgbd_rgb" else None,
            direct_rgb_size=(pw, ph) if cam == "rgbd_rgb" else None,
            direct_bbox=bbox if cam == "rgbd_rgb" else None,
            arm_spheres=arm_spheres,
            depth_mm_pre=rgbd_depth_mm,
            info_pre=rgbd_info,
        )

    # ---- PLAN A: Baseline-Axis Pitch-Rotated Virtual-Pinhole + TensorRT Fast-FoundationStereo ----
    stereo_ctx: dict = {}
    neural_ctx: dict | None = None
    dense_ctx: dict | None = None
    st_res: dict | None = None
    sl_hdrs: dict[str, str] = {}
    sr_hdrs: dict[str, str] = {}
    stereo_lr_age_diff_ms: int | None = None

    if stereo_available:
        try:
            sl_bytes, sl_hdrs = cc.get_bytes("/v1/x2/vision/stereo_left/frame.jpg") if cam != "stereo_left" else (primary_bytes, primary_hdrs)
            sr_bytes, sr_hdrs = cc.get_bytes("/v1/x2/vision/stereo_right/frame.jpg") if cam != "stereo_right" else (primary_bytes, primary_hdrs)
            age_l = _hdr_int(sl_hdrs, "x-frame-age-ms")
            age_r = _hdr_int(sr_hdrs, "x-frame-age-ms")
            if age_l is not None and age_r is not None:
                stereo_lr_age_diff_ms = abs(age_l - age_r)
            img_sl = primary_img if cam == "stereo_left" else cv2.imdecode(np.frombuffer(sl_bytes, np.uint8), cv2.IMREAD_COLOR)
            img_sr = primary_img if cam == "stereo_right" else cv2.imdecode(np.frombuffer(sr_bytes, np.uint8), cv2.IMREAD_COLOR)
            if img_sl is not None and img_sr is not None:
                use_vp = bool(ns_cfg.get("virtual_pinhole", True))
                use_vp_rot = bool(ns_cfg.get("virtual_pitch_rotate", True))
                vp_w = int(ns_cfg.get("input_width", 480))
                vp_h = int(ns_cfg.get("input_height", 320))
                vp_fov = float(ns_cfg.get("fov_h_deg", 56.0))

                R_L_arr = (
                    np.asarray(hinfos["stereo_left"]["r"], dtype=np.float64).reshape(3, 3)
                    if len(hinfos["stereo_left"].get("r") or []) == 9
                    else np.eye(3)
                )
                T_sl_base = np.linalg.inv(T_map["stereo_left"])
                # Aim virtual pinhole directly at target 3D direction as seen from stereo_left (incorporating RGB-D hint if known)
                if rgbd_res and rgbd_res.get("ok") and rgbd_res.get("t_m") is not None:
                    p_aim_b = ray_origin_base + float(rgbd_res["t_m"]) * ray_dir_base
                    p_aim_sl = T_sl_base[:3, :3] @ p_aim_b + T_sl_base[:3, 3]
                    target_dir_rect = R_L_arr @ p_aim_sl
                else:
                    target_dir_rect = R_L_arr @ (T_sl_base[:3, :3] @ ray_dir_base)

                if use_vp:
                    stereo_ctx = prepare_virtual_pinhole_stereo(
                        img_sl,
                        img_sr,
                        hinfos["stereo_left"],
                        hinfos["stereo_right"],
                        out_w=vp_w,
                        out_h=vp_h,
                        fov_h_deg=vp_fov,
                        target_dir_rect=target_dir_rect,
                        virtual_pitch_rotate=use_vp_rot,
                    )
                else:
                    stereo_ctx = _prepare_rectified_stereo(img_sl, img_sr, hinfos["stereo_left"], hinfos["stereo_right"], scale=0.5)

                if enable_neural_stereo and bool(ns_cfg.get("enabled", True)) and stereo_ctx.get("rect_L_bgr") is not None:
                    neural_ctx = compute_neural_stereo_depth(stereo_ctx, baseline_m, cfg=cfg, cc=cc)
                    if neural_ctx is not None:
                        dense_ctx = neural_ctx
                        neural_res = _stereo_dense_sgbm_locate(
                            stereo_ctx, neural_ctx, cam, pw, ph, u, v, bbox, hinfos, T_map, arm_spheres=arm_spheres
                        )
                        if neural_res.get("ok"):
                            st_res = neural_res
                            st_res["total_samples"] = 25

                if st_res is None:
                    sgbm_ctx = _compute_dense_sgbm_wls(stereo_ctx, baseline_m)
                    if dense_ctx is None:
                        dense_ctx = sgbm_ctx
                    sgbm_res = _stereo_dense_sgbm_locate(
                        stereo_ctx, sgbm_ctx, cam, pw, ph, u, v, bbox, hinfos, T_map, arm_spheres=arm_spheres
                    )
                    if sgbm_res.get("ok"):
                        st_res = sgbm_res
                        st_res["total_samples"] = 25
                    else:
                        st_res = _stereo_triangulate_multi_point(
                            cam, primary_img, u, v, bbox, img_sl, img_sr, hinfos, T_map, baseline_m,
                            arm_spheres=arm_spheres, stereo_ctx=stereo_ctx,
                        )
                        st_res["dense_sgbm_diag"] = sgbm_res
        except Exception as exc:
            stereo_offline_reason = f"stereo_stream_offline:{exc}"
            if cam != "rgbd_rgb":
                raise
    else:
        if stereo_offline_reason is None:
            stereo_offline_reason = "stereo_stream_offline"

    # ---- PLAN B: Multi-Frame Vertical Chest E1R 3D LiDAR Cone + Shelf Plane Fusion ----
    lidar_ctx: dict = {"ok": False, "frames_used": 0, "point_count": 0}
    lidar_res: dict | None = None
    shelf_plane: dict | None = None
    plane_hit: dict | None = None
    if enable_lidar_fusion and bool(lf_cfg.get("enabled", True)):
        lidar_ctx = fetch_dense_lidar_cloud(
            cc,
            arm_spheres=arm_spheres,
            frames=int(lf_cfg.get("frames", 8)),
            voxel_mm=int(lf_cfg.get("voxel_mm", 12)),
            T_base_lidar=T_base_lidar,
        )
        if lidar_ctx.get("ok"):
            pts_lidar = lidar_ctx["points"]
            coarse_lidar = extract_lidar_ray_target_depth(pts_lidar, ray_origin_base, ray_dir_base)
            t_hint = (
                float(rgbd_res["t_m"])
                if (rgbd_res and rgbd_res.get("ok") and rgbd_res.get("t_m") is not None)
                else (
                    float(st_res["t_m"])
                    if (st_res and st_res.get("ok") and st_res.get("t_m") is not None)
                    else (float(coarse_lidar["t_m"]) if coarse_lidar.get("ok") else None)
                )
            )
            if t_hint is not None:
                p_hint = ray_origin_base + t_hint * ray_dir_base
                center_xy_hint = (float(p_hint[0]), float(p_hint[1]))
                z_max_hint = float(p_hint[2])
            else:
                center_xy_hint = None
                z_max_hint = None

            shelf_plane = fit_support_plane_ransac(
                pts_lidar,
                center_xy_hint=center_xy_hint,
                z_max_hint=z_max_hint,
                inlier_thresh_m=float(lf_cfg.get("plane_inlier_thresh_m", 0.015)),
                min_inliers=int(lf_cfg.get("plane_min_inliers", 14)),
            )
            if shelf_plane.get("ok"):
                bx1, by1, bx2, by2 = bbox
                u_bot = int(round(0.5 * (bx1 + bx2)))
                v_bot = int(min(ph - 1, round(by2 - 0.04 * max(1, by2 - by1))))
                bot_o, bot_d = camera_pixel_to_ray_base(cam, u_bot, v_bot, pw, ph, hinfos, T_map)
                plane_hit = intersect_bottom_ray_with_plane(bot_o, bot_d, ray_origin_base, ray_dir_base, shelf_plane)

            bw_px = max(1, bbox[2] - bbox[0])
            cone_half = float(np.clip(0.32 * bw_px / max(300.0, float(pw)), 0.032, 0.062))
            lidar_res = extract_lidar_ray_target_depth(
                pts_lidar,
                ray_origin_base,
                ray_dir_base,
                cone_half_angle_rad=cone_half,
                z_shelf_m=shelf_plane["z_mean_m"] if (shelf_plane and shelf_plane.get("ok")) else None,
            )

    # ---- PLAN A + PLAN B + PLAN C TRI-MODAL FUSION ----
    st_res_for_fusion = st_res
    if st_res_for_fusion is None and stereo_offline_reason:
        st_res_for_fusion = {"ok": False, "reason": stereo_offline_reason}
    fused = fuse_stereo_and_lidar_depth(
        st_res_for_fusion,
        lidar_res,
        plane_hit=plane_hit,
        rgbd_res=rgbd_res if (cam == "rgbd_rgb" or (enable_rgbd_fusion and bool(rf_cfg.get("enabled", True)))) else None,
    )
    arbitration = fused.get("arbitration") or {}
    degraded_modalities = list(arbitration.get("degraded_modalities") or [])
    conflict_warning = arbitration.get("conflict_warning")
    stereo_ready = bool(
        stereo_available
        and stereo_info_ready
        and (stereo_streams_fresh is not False)
        and (sl_hdrs or sr_hdrs)
    )
    stereo_health = {
        "stereo_ready": stereo_ready,
        "stereo_info_ready": stereo_info_ready,
        "stereo_streams_fresh": stereo_streams_fresh,
        "offline_reason": stereo_offline_reason if not stereo_ready else None,
        "lr_age_diff_ms": stereo_lr_age_diff_ms,
    }
    rgbd_occ_arm = rgbd_res.get("occluding_arm") if isinstance(rgbd_res, dict) else None
    effective_occ_arm = occ_arm or rgbd_occ_arm

    t_stereo_val = float(st_res["t_m"]) if (st_res and st_res.get("t_m") is not None) else None
    t_lidar_val = float(lidar_res["t_m"]) if (lidar_res and lidar_res.get("t_m") is not None) else None
    t_rgbd_val = float(rgbd_res["t_m"]) if (rgbd_res and rgbd_res.get("ok") and rgbd_res.get("t_m") is not None) else None
    t_plane_val = float(plane_hit["t_m"]) if (plane_hit and plane_hit.get("ok") and plane_hit.get("t_m") is not None) else None

    def _pt_at(t_val: float | None) -> list[float] | None:
        if t_val is None:
            return None
        p = ray_origin_base + float(t_val) * ray_dir_base
        return [round(float(x), 4) for x in p]

    pairwise_diffs_mm = {
        "stereo_minus_lidar_mm": _diff_mm(t_stereo_val, t_lidar_val),
        "stereo_minus_rgbd_mm": _diff_mm(t_stereo_val, t_rgbd_val),
        "lidar_minus_rgbd_mm": _diff_mm(t_lidar_val, t_rgbd_val),
        "stereo_minus_plane_mm": _diff_mm(t_stereo_val, t_plane_val),
        "lidar_minus_plane_mm": _diff_mm(t_lidar_val, t_plane_val),
        "rgbd_minus_plane_mm": _diff_mm(t_rgbd_val, t_plane_val),
    }

    cal_h_meta, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    probe_payload: dict = {
        "schema": "embodied.x2.locate_probe/v1",
        "target": target_desc,
        "camera": cam,
        "grounding_source": grounding_source,
        "pixel": [u, v],
        "bbox": bbox,
        "rgb_size": [pw, ph],
        "head_q_rad": [round(head_yaw, 4), round(head_pitch, 4)],
        "waist_q_rad": {k: round(float(waist_q.get(k, 0.0)), 4) for k in WAIST_JOINT_NAMES},
        "live_tcps_base_m": live_tcps,
        "ray_origin_base_m": [round(float(x), 4) for x in ray_origin_base],
        "ray_dir_base": [round(float(x), 5) for x in ray_dir_base],
        "calibration_active": cal_active,
        "calibration_method": str(cal_h_meta.get("method") or "nominal_urdf"),
        "calibration_rejected_reason": calibration_rejected_reason,
        "calibration_rejected_by_cam": cal_rejected_by_cam or None,
        "rgbd_extrinsics_source": rgbd_ext_src,
        "stereo_health": stereo_health,
        "arbitration": arbitration,
        "frame_sync": {
            "primary_seq": _hdr_int(primary_hdrs, "x-frame-seq"),
            "primary_age_ms": _hdr_int(primary_hdrs, "x-frame-age-ms"),
            "stereo_left_seq": _hdr_int(sl_hdrs, "x-frame-seq"),
            "stereo_left_age_ms": _hdr_int(sl_hdrs, "x-frame-age-ms"),
            "stereo_right_seq": _hdr_int(sr_hdrs, "x-frame-seq"),
            "stereo_right_age_ms": _hdr_int(sr_hdrs, "x-frame-age-ms"),
            "stereo_lr_age_diff_ms": stereo_lr_age_diff_ms,
            "rgbd_depth_seq": _hdr_int(rgbd_depth_hdrs, "x-frame-seq"),
            "rgbd_depth_age_ms": _hdr_int(rgbd_depth_hdrs, "x-frame-age-ms"),
        },
        "plan_a_stereo": {
            "ok": bool(st_res and st_res.get("ok")),
            "virtual_pinhole": bool(stereo_ctx.get("virtual_pinhole")),
            "virtual_pitch_deg": stereo_ctx.get("virtual_pitch_deg"),
            "fov_h_deg": stereo_ctx.get("fov_h_deg"),
            "w_r": stereo_ctx.get("w_r"),
            "h_r": stereo_ctx.get("h_r"),
            "fx_r": round(float(stereo_ctx["fx_r"]), 2) if stereo_ctx.get("fx_r") is not None else None,
            "cx_r": round(float(stereo_ctx["cx_r"]), 1) if stereo_ctx.get("cx_r") is not None else None,
            "cy_r": round(float(stereo_ctx["cy_r"]), 1) if stereo_ctx.get("cy_r") is not None else None,
            "dv_global_px": stereo_ctx.get("dv_global_px"),
            "dv_local_subpx": stereo_ctx.get("dv_local_subpx"),
            "dv_local_corr": stereo_ctx.get("dv_local_corr"),
            "neural_stereo_used": bool(neural_ctx is not None),
            "backend": neural_ctx.get("stereo_backend") if neural_ctx else ("sgbm_wls" if (dense_ctx and dense_ctx.get("used_wls")) else "sgbm_or_zncc"),
            "infer_ms": neural_ctx.get("infer_ms") if neural_ctx else None,
            "t_m": round(t_stereo_val, 4) if t_stereo_val is not None else None,
            "p_base_m": _pt_at(t_stereo_val),
            "score": st_res.get("score") if st_res else None,
            "photo_consistency": st_res.get("photo_consistency") if st_res else None,
            "spread_m": st_res.get("spread_m") if st_res else None,
            "inliers": st_res.get("inliers") if st_res else None,
            "valid_ratio": dense_ctx.get("valid_ratio") if dense_ctx else None,
            "depth_source": st_res.get("depth_source") if st_res else None,
        },
        "plan_b_lidar": {
            "cloud_ok": bool(lidar_ctx.get("ok")),
            "source": lidar_ctx.get("source"),
            "frames_used": lidar_ctx.get("frames_used", 0),
            "point_count": lidar_ctx.get("point_count", 0),
            "arm_filtered": lidar_ctx.get("arm_filtered", 0),
            "ok": bool(lidar_res and lidar_res.get("ok")),
            "t_m": round(t_lidar_val, 4) if t_lidar_val is not None else None,
            "p_ray_base_m": _pt_at(t_lidar_val),
            "p_cluster_centroid_base_m": lidar_res.get("p_surface_base_m") if lidar_res else None,
            "ray_to_lidar_perp_mm": round(float(lidar_res["ray_to_lidar_perp_m"]) * 1000.0, 1)
            if (lidar_res and lidar_res.get("ray_to_lidar_perp_m") is not None)
            else None,
            "ray_to_lidar_delta_xyz_mm": [round(float(x) * 1000.0, 1) for x in lidar_res["ray_to_lidar_delta_xyz_m"]]
            if (lidar_res and isinstance(lidar_res.get("ray_to_lidar_delta_xyz_m"), list))
            else None,
            "inliers": lidar_res.get("inliers") if lidar_res else 0,
            "spread_m": lidar_res.get("spread_m") if lidar_res else None,
            "score": lidar_res.get("score") if lidar_res else None,
            "reason": lidar_res.get("reason") if (lidar_res and not lidar_res.get("ok")) else None,
            "shelf_plane": shelf_plane,
            "plane_hit": plane_hit,
        },
        "plan_c_rgbd": {
            "ok": bool(rgbd_res and rgbd_res.get("ok")),
            "in_fov": bool(rgbd_res and rgbd_res.get("in_fov")),
            "t_m": round(t_rgbd_val, 4) if t_rgbd_val is not None else None,
            "p_base_m": rgbd_res.get("p_base_m") if rgbd_res else None,
            "score": rgbd_res.get("score") if rgbd_res else None,
            "spread_m": rgbd_res.get("spread_m") if rgbd_res else None,
            "valid_px": rgbd_res.get("valid_px") if rgbd_res else None,
            "depth_info_estimated": rgbd_res.get("depth_info_estimated") if rgbd_res else None,
            "depth_source": rgbd_res.get("depth_source") if rgbd_res else None,
            "reason": rgbd_res.get("reason") if (rgbd_res and not rgbd_res.get("ok")) else None,
        },
        "pairwise_diffs_mm": pairwise_diffs_mm,
        "fusion": fused,
        "occluded_by_arm": effective_occ_arm,
        "occluding_arm_dist_m": round(occ_t, 4) if occ_t is not None else None,
    }

    if not fused.get("ok"):
        is_arm_occ = (
            fused.get("error") == "head_view_occluded_by_arm"
            or (isinstance(rgbd_res, dict) and rgbd_res.get("reason") == "rgbd_hit_own_arm")
            or bool(effective_occ_arm)
        )
        err_code = "head_view_occluded_by_arm" if is_arm_occ else "plan_abc_low_confidence"
        probe_payload["ok"] = False
        probe_payload["error"] = err_code
        probe_file = _emit_locate_probe(cfg, probe_payload)
        arm_hint = effective_occ_arm or "right"
        suggestion = (
            f"当前{arm_hint}臂已遮挡头部视觉视线（rgbd_hit_own_arm），已禁止回退到不可靠层板平面兜底！"
            f"请立刻切换 Stage-3 手部近距测距工具：调用 x2_wrist_measure_gap(mode='active_self', active_arm='{arm_hint}', target_norm1000=[u,v]) "
            f"用操作手自带 D405 0.1mm 深度一步算出精确 delta_base；若操作手画面也看不清目标，再调用 x2_aim_observer_arm + x2_wrist_measure_gap(mode='observer_side', ...)。"
            if is_arm_occ
            else "三源融合（旋转虚拟针孔神经双目 + 胸部E1R多帧点云/层板平面 + 头部RGB-D深度）均未达到置信门限（已拒绝输出不可靠 3D 坐标）。请将 norm1000_point 瞄准物体主体/标签边缘，或微调站位后重试。"
        )
        return {
            "ok": False,
            "error": err_code,
            "camera": cam,
            "pixel": [u, v],
            "bbox": bbox,
            "stereo_ready": stereo_ready,
            "stereo_health": stereo_health,
            "calibration_rejected_reason": calibration_rejected_reason,
            "rgbd_extrinsics_source": rgbd_ext_src,
            "arbitration": arbitration,
            "degraded_modalities": degraded_modalities,
            "conflict_warning": conflict_warning,
            "neural_stereo_used": bool(neural_ctx is not None),
            "stereo_score": st_res.get("score") if st_res else None,
            "stereo_inliers": st_res.get("inliers") if st_res else None,
            "stereo_total_samples": st_res.get("total_samples") if st_res else None,
            "stereo_dv_global_px": stereo_ctx.get("dv_global_px"),
            "stereo_dv_local_subpx": stereo_ctx.get("dv_local_subpx"),
            "dense_valid_ratio": dense_ctx.get("valid_ratio") if dense_ctx else None,
            "candidate_t_stereo_m": round(t_stereo_val, 4) if t_stereo_val is not None else None,
            "candidate_t_lidar_m": round(t_lidar_val, 4) if t_lidar_val is not None else None,
            "candidate_t_rgbd_m": round(t_rgbd_val, 4) if t_rgbd_val is not None else None,
            "lidar_frames_used": lidar_ctx.get("frames_used", 0),
            "shelf_plane": shelf_plane,
            "t_rgbd_diagnostic_m": round(t_rgbd_val, 4) if t_rgbd_val is not None else None,
            "pairwise_diffs_mm": pairwise_diffs_mm,
            "occluded_by_arm": effective_occ_arm,
            "occluding_arm": effective_occ_arm,
            "occluding_arm_dist_m": round(occ_t, 4) if occ_t is not None else None,
            "recommended_next_tool": "x2_wrist_measure_gap" if is_arm_occ else None,
            "probe_log_file": probe_file,
            "suggestion": suggestion,
        }

    t_final = float(fused["t_m"])
    p_base = ray_origin_base + t_final * ray_dir_base
    apparent_size_m, suggested_radius_m = estimate_apparent_object_size_m(bbox, [pw, ph], hinfos.get(cam), t_final)

    object_3d_space: dict = {"ok": False, "reason": "rgbd_depth_unavailable"}
    if rgbd_depth_mm is not None and rgbd_info is not None:
        bbox_rgbd = _project_bbox_to_rgbd_depth(
            primary_cam=cam,
            bbox=bbox,
            primary_size=[pw, ph],
            depth_shape=rgbd_depth_mm.shape[:2],
            rgbd_info=rgbd_info,
            T_base_rgbd=T_base_rgbd,
            p_surface_hint_base=p_base,
            apparent_size_m=apparent_size_m,
        )
        object_3d_space = estimate_object_3d_space(
            depth_mm=rgbd_depth_mm,
            rgbd_info=rgbd_info,
            T_base_rgbd=T_base_rgbd,
            bbox_rgbd=bbox_rgbd,
            p_surface_hint_base=p_base,
            arm_spheres=arm_spheres,
            shelf_plane=shelf_plane,
            cfg=cfg,
        )

    if object_3d_space.get("ok"):
        ib = object_3d_space["inferred_3d_box_m"]
        gh = object_3d_space["grasp_hints"]
        ex = ib["extents_xyz"]
        zb = gh["side_grasp_z_band_m"]
        sup_z = object_3d_space.get("support_surface_z_m")
        sup_txt = f"局部支撑面 z={sup_z:.3f}m，" if sup_z is not None else ""
        back_txt = "（背面由宽度对称先验补全，深长物体请结合视觉画面修正）" if ib.get("back_face_inferred") else "（42°俯视已直接看到顶部纵深）"
        td_txt = " ⚠物体极矮/扁平，侧抓易刮桌面，建议谨慎下探或调整策略。" if gh.get("top_down_recommended") else ""
        w_txt = "" if gh.get("width_fits_gripper_10cm") else " ⚠物体左右宽度超出OmniPicker 10cm张口，请换窄边/朝向！"
        envelope_guidance = (
            f"3D占据空间已估算：{sup_txt}推断3D框尺寸约 {ex[0]*100:.1f}×{ex[1]*100:.1f}×{ex[2]*100:.1f} cm{back_txt}，"
            f"腰部推荐侧抓Z带=[{zb[0]:.3f}, {zb[1]:.3f}]m（point_base_m 已按腰部中心修正，同时保留实测前沿 surface_point_base_m）。"
            f"OmniPicker TCP 位于两指指腹中心（有效指深~7cm、最大开口~10cm），pre_grasp 到位后请对照双指与推荐Z带自主定夺最终包络位移！{td_txt}{w_txt}"
        )
    elif apparent_size_m is not None:
        envelope_guidance = (
            f"实测前沿表面位于 surface_point_base_m，由包围框与深度测得物体表观宽×高约 "
            f"{apparent_size_m[0]*100:.1f}×{apparent_size_m[1]*100:.1f} cm（估算半厚/半径约 {suggested_radius_m*100:.1f} cm）。"
            f"OmniPicker TCP 位于两指指腹中心（有效指深约 7 cm、最大开口约 10 cm）：pre_grasp 到位后，"
            f"请结合物体真实形状与腕部/俯视画面，自主定夺最终需要深入到物体质心包络区的 delta_base！"
        )
    else:
        envelope_guidance = (
            "实测前沿表面位于 surface_point_base_m；OmniPicker TCP 位于两指指腹中心（有效指深约 7 cm、最大开口约 10 cm），"
            "pre_grasp 后请结合物体形状与画面自主定夺最终深入质心包络区的位移。"
        )

    inferred_box_for_overlay = object_3d_space.get("inferred_3d_box_m") if object_3d_space.get("ok") else None
    p_overlay_ref = (
        np.asarray(object_3d_space["grasp_hints"]["suggested_grasp_center_m"], dtype=np.float64)
        if object_3d_space.get("ok")
        else p_base
    )
    overlays = _build_multi_eye_overlays(
        p_overlay_ref, T_map, hinfos, cam, [u, v], bbox, [pw, ph], inferred_3d_box_m=inferred_box_for_overlay
    )
    result = _finalize_result(
        cfg,
        target_desc,
        camera=cam,
        grounding_source=grounding_source,
        depth_source=str(fused["depth_source"]),
        p_base=p_base,
        pixel=[u, v],
        bbox=bbox,
        rgb_size=[pw, ph],
        head_yaw=head_yaw,
        head_pitch=head_pitch,
        det_conf=min(det_conf, float(fused["score"])),
        overlays=overlays,
        front_obstacle_min_m=front_obs_m,
        object_3d_space=object_3d_space,
        extra={
            "fusion_mode": fused.get("fusion_mode"),
            "fusion_weights": fused.get("weights"),
            "rejected_outlier": fused.get("rejected_outlier"),
            "virtual_pinhole_used": bool(stereo_ctx.get("virtual_pinhole")),
            "virtual_pitch_deg": stereo_ctx.get("virtual_pitch_deg"),
            "virtual_fx_px": round(float(stereo_ctx["fx_r"]), 2) if stereo_ctx.get("fx_r") is not None else None,
            "neural_stereo_used": bool(neural_ctx is not None),
            "stereo_backend": neural_ctx.get("stereo_backend") if neural_ctx else ("sgbm_wls" if (dense_ctx and dense_ctx.get("used_wls")) else "sgbm_or_zncc"),
            "neural_stereo_infer_ms": neural_ctx.get("infer_ms") if neural_ctx else None,
            "neural_stereo_load_ms": neural_ctx.get("load_ms") if neural_ctx else None,
            "stereo_score": st_res.get("score") if st_res else None,
            "stereo_inliers": st_res.get("inliers") if st_res else None,
            "stereo_total_samples": st_res.get("total_samples") if st_res else None,
            "stereo_spread_m": st_res.get("spread_m") if st_res else None,
            "stereo_photo_consistency": st_res.get("photo_consistency") if st_res else None,
            "stereo_dv_global_px": stereo_ctx.get("dv_global_px"),
            "stereo_dv_local_subpx": stereo_ctx.get("dv_local_subpx"),
            "stereo_lr_age_diff_ms": stereo_lr_age_diff_ms,
            "dense_wls_used": dense_ctx.get("used_wls") if dense_ctx else False,
            "dense_valid_ratio": dense_ctx.get("valid_ratio") if dense_ctx else None,
            "t_stereo_m": round(t_stereo_val, 4) if t_stereo_val is not None else None,
            "t_lidar_m": round(t_lidar_val, 4) if t_lidar_val is not None else None,
            "t_rgbd_m": round(t_rgbd_val, 4) if t_rgbd_val is not None else None,
            "rgbd_in_fov": bool(rgbd_res and rgbd_res.get("in_fov")),
            "rgbd_extrinsics_source": rgbd_ext_src,
            "lidar_inliers": lidar_res.get("inliers") if lidar_res else 0,
            "lidar_spread_m": lidar_res.get("spread_m") if lidar_res else None,
            "lidar_frames_used": lidar_ctx.get("frames_used", 0),
            "lidar_source": lidar_ctx.get("source"),
            "ray_to_lidar_perp_mm": round(float(lidar_res["ray_to_lidar_perp_m"]) * 1000.0, 1)
            if (lidar_res and lidar_res.get("ray_to_lidar_perp_m") is not None)
            else None,
            "ray_to_lidar_delta_xyz_mm": [round(float(x) * 1000.0, 1) for x in lidar_res["ray_to_lidar_delta_xyz_m"]]
            if (lidar_res and isinstance(lidar_res.get("ray_to_lidar_delta_xyz_m"), list))
            else None,
            "stereo_lidar_diff_m": fused.get("stereo_lidar_diff_m"),
            "pairwise_diffs_mm": pairwise_diffs_mm,
            "t_plane_m": round(t_plane_val, 4) if t_plane_val is not None else None,
            "shelf_plane": shelf_plane if (shelf_plane and shelf_plane.get("ok")) else None,
            "t_rgbd_diagnostic_m": round(t_rgbd_val, 4) if t_rgbd_val is not None else None,
            "waist_q_rad": {k: round(float(waist_q.get(k, 0.0)), 4) for k in WAIST_JOINT_NAMES},
            "occluded_by_arm_near_ray": effective_occ_arm,
            "stereo_baseline_m": baseline_m,
            "stereo_ready": stereo_ready,
            "stereo_health": stereo_health,
            "calibration_active": cal_active,
            "calibration_rejected_reason": calibration_rejected_reason,
            "arbitration": arbitration,
            "degraded_modalities": degraded_modalities,
            "conflict_warning": conflict_warning,
            "apparent_size_m": apparent_size_m,
            "suggested_center_offset_m": suggested_radius_m,
            "envelope_guidance": envelope_guidance,
        },
    )
    probe_payload["ok"] = True
    probe_payload["t_final_m"] = round(t_final, 4)
    probe_payload["center_source"] = result.get("center_source")
    probe_payload["surface_point_base_m"] = result["surface_point_base_m"]
    probe_payload["point_base_m"] = result["point_base_m"]
    probe_payload["surface_to_center_mm_applied"] = result["surface_to_center_mm_applied"]
    probe_payload["apparent_size_m"] = apparent_size_m
    probe_payload["suggested_center_offset_m"] = suggested_radius_m
    probe_payload["object_3d_space"] = object_3d_space
    probe_payload["recommended_arm"] = result["recommended_arm"]
    probe_payload["reachable"] = result["reachable"]
    probe_payload["distance_from_shoulder_m"] = result["distance_from_shoulder_m"]
    probe_payload["max_shoulder_reach_m"] = result["max_shoulder_reach_m"]
    probe_file = _emit_locate_probe(cfg, probe_payload)
    if probe_file:
        result["probe_log_file"] = probe_file
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--target", required=True)
    ap.add_argument("--camera", choices=["front_center", "stereo_left", "stereo_right", "rgbd_rgb"], default="rgbd_rgb")
    ap.add_argument("--pixel", nargs=2, type=int, default=None, help="Direct pixel (u v) override")
    ap.add_argument("--norm1000-point", nargs=2, type=float, default=None, help="Upright 0..1000 [u v] from main LLM")
    ap.add_argument("--norm1000-bbox", nargs=4, type=float, default=None, help="Upright 0..1000 [x1 y1 x2 y2] from main LLM")
    ap.add_argument("--disable-neural-stereo", action="store_true", help="Disable TensorRT neural stereo (force SGBM fallback)")
    ap.add_argument("--disable-lidar-fusion", action="store_true", help="Disable Plan B chest E1R multi-frame LiDAR fusion")
    ap.add_argument("--disable-rgbd-fusion", action="store_true", help="Disable Plan C downward head RGB-D depth fusion")
    args = ap.parse_args()
    try:
        cfg = load_yaml_config(args.config)
        if args.control_core_url:
            cfg["control_core"]["base_url"] = args.control_core_url
        print(
            json.dumps(
                locate_target(
                    cfg,
                    args.target,
                    pixel_override=tuple(args.pixel) if args.pixel else None,
                    norm1000_point=tuple(args.norm1000_point) if args.norm1000_point else None,
                    norm1000_bbox=tuple(args.norm1000_bbox) if args.norm1000_bbox else None,
                    camera=args.camera,
                    enable_neural_stereo=not args.disable_neural_stereo,
                    enable_lidar_fusion=not args.disable_lidar_fusion,
                    enable_rgbd_fusion=not args.disable_rgbd_fusion,
                ),
                ensure_ascii=False,
            )
        )
    except Exception as exc:
        print(json.dumps({"ok": False, "stage": "vision_locate", "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

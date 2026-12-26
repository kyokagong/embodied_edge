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

from common import ARM_JOINT_NAMES, ControlCoreHttp, extract_body_q_map, load_calibration_yaml, load_yaml_config, resolve_path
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
                "temperature": 0.0,
                "thinkingConfig": {"thinkingBudget": 0},
            },
        }
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["x-goog-api-key"] = api_key
        data = _post_vlm(url, payload, headers)
        parts = data["candidates"][0]["content"]["parts"]
        text = "\n".join(p.get("text", "") for p in parts if not p.get("thought"))
    else:
        url = base_url if base_url.endswith("/chat/completions") else f"{base_url}/chat/completions"
        payload = {
            "model": model,
            "temperature": 0.0,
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
        if provider != "amazon_bedrock":
            payload["enable_thinking"] = False
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["Authorization"] = f"Bearer {api_key}"
        try:
            data = _post_vlm(url, payload, headers)
        except urllib.error.HTTPError as e:
            if e.code in (400, 422):
                payload.pop("enable_thinking", None)
                data = _post_vlm(url, payload, headers)
            else:
                body = e.read().decode("utf-8", errors="replace")[:240]
                raise RuntimeError(f"vlm_http_{e.code}:{body}") from e
        text = data["choices"][0]["message"].get("content") or ""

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


def load_head_camera_extrinsic_spec(camera_name: str) -> tuple[np.ndarray, bool, str]:
    """Load calibrated camera transform and its reference frame ('head_pitch_link' or 'base_link')."""
    from common import load_calibration_yaml

    data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    if not data.get("calibrated"):
        return np.eye(4, dtype=np.float64), False, "base_link"
    cam_entry = (data.get("cameras") or {}).get(camera_name)
    if not isinstance(cam_entry, dict):
        return np.eye(4, dtype=np.float64), False, "base_link"
    T = make_transform(
        cam_entry.get("translation_m", [0.0, 0.0, 0.0]),
        cam_entry.get("rpy_rad", [0.0, 0.0, 0.0]),
    )
    frame = str(cam_entry.get("frame") or data.get("extrinsics_frame") or "base_link")
    return T, True, frame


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
) -> np.ndarray:
    """Transform camera optical 3D point p_cam (+X right, +Y down, +Z forward) to base_link."""
    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    c_frame = cam_frame or cfg["kinematics"].get("head_camera_frame", "rgbd_head_front")
    T_base_cam = kin.fk(base_frame, c_frame, {"head_yaw_joint": head_yaw, "head_pitch_joint": head_pitch})
    if T_cam_corr is not None:
        T_base_cam = T_base_cam @ T_cam_corr
    cal_key = "rgbd_head_front" if c_frame == "rgbd_head_front" else ("front_center" if c_frame == "rgb_head_center" else "stereo_left")
    T_cal, _ = load_head_camera_correction(cal_key)
    T_base_cam = T_cal @ T_base_cam
    return (T_base_cam @ np.array([p_cam[0], p_cam[1], p_cam[2], 1.0], dtype=np.float64))[:3]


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

    if cam == "front_center":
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


def _build_multi_eye_overlays(
    p_base: np.ndarray,
    T_map: dict[str, np.ndarray],
    head_infos: dict,
    primary_cam: str,
    primary_pixel: list[int],
    primary_bbox: list[int],
    primary_size: list[int],
) -> dict:
    """Reproject final 3D point_base_m onto front_center, stereo_left, stereo_right for Console & LLM feedback."""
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
        return {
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

    for cam_name, fisheye in (("front_center", False), ("stereo_left", True), ("stereo_right", True)):
        if cam_name not in head_infos or cam_name not in T_map:
            continue
        if cam_name == primary_cam:
            w, h = primary_size
            overlays[cam_name] = {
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

    checker = ArmCollisionChecker(kin, cfg)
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
        # Intersect each primary ray (e.g. front_center) with dense rectified stereo_left depth surface
        t_scan = np.linspace(0.22, 1.65, 95)
        for sv in vs:
            for su in us:
                o_s, d_s = camera_pixel_to_ray_base(primary_cam, float(su), float(sv), primary_w, primary_h, hinfos, T_map)
                O_rect = R_L @ (T_sl_base[:3, :3] @ o_s + T_sl_base[:3, 3])
                D_rect = R_L @ (T_sl_base[:3, :3] @ d_s)
                best_t = None
                best_err = 0.04
                best_photo = None
                for t_c in t_scan:
                    p_r = O_rect + float(t_c) * D_rect
                    if p_r[2] <= 0.18:
                        continue
                    ui = int(round(fx_r * p_r[0] / p_r[2] + cx_r))
                    vi = int(round(fy_r * p_r[1] / p_r[2] + cy_r))
                    if ui < 1 or ui >= w_r - 1 or vi < 1 or vi >= h_r - 1 or not valid_mask[vi, ui]:
                        continue
                    z_obs = float(depth_m[vi, ui])
                    err = abs(z_obs - float(p_r[2]))
                    if err < best_err:
                        p_b = o_s + float(t_c) * d_s
                        if arm_spheres and _point_inside_arm(p_b, arm_spheres) is not None:
                            arm_rejected += 1
                            continue
                        best_err = err
                        best_t = float(t_c)
                        if photo_conf is not None:
                            best_photo = float(photo_conf[vi, ui])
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
        base_c = 0.78 + 0.010 * min(inlier_n, 16) - spread_m * 3.0
        if photo_med is not None:
            # Blend photometric warp agreement without over-penalizing slightly specular bottles
            base_c = 0.75 * base_c + 0.25 * max(0.35, photo_med)
        conf = float(np.clip(base_c, 0.58, 0.97))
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


def _rgbd_diagnostic_ray_check(
    cc: ControlCoreHttp,
    cfg: dict,
    kin,
    base_frame: str,
    head_q: dict[str, float],
    ray_origin_base: np.ndarray,
    ray_dir_base: np.ndarray,
) -> float | None:
    """Read-only diagnostic cross-check against downward foot RGB-D when target happens to be inside its FoV.
    NEVER overrides pure binocular stereo localization (future shelf/forward scenes are outside foot RGB-D FoV).
    """
    import cv2

    try:
        dep_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_depth/raw")
        info = cc.get_json("/v1/x2/vision/rgbd_depth/info")
        depth_mm = cv2.imdecode(np.frombuffer(dep_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
        if depth_mm is None or not info.get("fx"):
            return None
        dh, dw = depth_mm.shape[:2]
        fx, fy, cx, cy = float(info["fx"]), float(info["fy"]), float(info["cx"]), float(info["cy"])
        T_base_rgbd = kin.fk(base_frame, cfg["kinematics"].get("head_camera_frame", "rgbd_head_front"), head_q)
        T_corr, _ = load_extrinsics_meta(cfg)
        T_cal_rgbd, _ = load_head_camera_correction("rgbd_head_front")
        T_rgbd_base = np.linalg.inv(T_cal_rgbd @ (T_base_rgbd @ T_corr))

        hits: list[tuple[float, float]] = []
        for t in np.linspace(0.24, 1.50, 100):
            p_b = ray_origin_base + t * ray_dir_base
            p_d = T_rgbd_base[:3, :3] @ p_b + T_rgbd_base[:3, 3]
            if p_d[2] <= 0.18:
                continue
            u = int(round(fx * p_d[0] / p_d[2] + cx))
            v = int(round(fy * p_d[1] / p_d[2] + cy))
            if u < 6 or u >= dw - 6 or v < 6 or v >= dh - 6:
                continue
            patch = depth_mm[v - 4:v + 5, u - 4:u + 5]
            valid = patch[(patch > 200) & (patch < 2200)].astype(np.float64) / 1000.0
            if valid.size < 12:
                continue
            if float(np.percentile(valid, 75) - np.percentile(valid, 25)) > 0.06:
                continue
            err = abs(float(np.median(valid)) - p_d[2])
            if err < 0.03:
                hits.append((float(t), err))
        if not hits:
            return None
        return float(min(hits, key=lambda x: x[1])[0])
    except Exception:
        return None


def _front_obstacle_min_m(cc: ControlCoreHttp) -> float | None:
    """Measure closest obstacle ahead of torso using chest 3D LiDAR (base_link-aligned)."""
    try:
        lobs = cc.get_json("/v1/x2/lidar/obstacles_3d")
        raw_mm = lobs.get("points_mm") or []
        if lobs.get("stale") or len(raw_mm) < 9:
            return None
        pts = np.asarray(raw_mm, dtype=np.float64).reshape(-1, 3) / 1000.0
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

    Stereo/RGB-D measures the closest visible front wall of a bottle/can/box.
    Advancing along the horizontal viewing direction by ~half-diameter moves the target
    from the front surface into the true grasp center.
    Disabled automatically for flat markers/tags/calibration targets.
    """
    desc = (target_desc or "").lower()
    if any(k in desc for k in ("tag", "apriltag", "aruco", "标定", "二维码", "码", "桌面", "平面")):
        return 0.0
    if "tag" in (depth_source or "").lower():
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
) -> dict:
    p_surface = np.asarray(p_base, dtype=np.float64).copy()
    surf_comp_m = _resolve_surface_to_center_m(cfg, target_desc, depth_source)
    p_grasp = p_surface.copy()
    if surf_comp_m > 1e-4:
        # Advance horizontally along the robot->target XY ray so front surface becomes object center
        horiz = np.array([max(0.05, p_surface[0]), p_surface[1], 0.0], dtype=np.float64)
        hnorm = float(np.linalg.norm(horiz))
        hdir = horiz / hnorm if hnorm > 1e-6 else np.array([1.0, 0.0, 0.0], dtype=np.float64)
        p_grasp = p_surface + hdir * surf_comp_m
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
    if isinstance(cal_h, dict):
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
        "pixel": pixel,
        "rgb_size": rgb_size,
        "bbox": bbox,
        "overlays": overlays or {camera: {"pixel": pixel, "bbox": bbox, "size": rgb_size}},
        "surface_point_base_m": [round(float(v_), 4) for v_ in p_surface],
        "surface_to_center_mm_applied": round(surf_comp_m * 1000.0, 1),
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


def locate_target(
    cfg: dict,
    target_desc: str,
    pixel_override: tuple[int, int] | None = None,
    norm1000_point: tuple[float, float] | None = None,
    norm1000_bbox: tuple[float, float, float, float] | None = None,
    camera: str = "stereo_left",
    enable_neural_stereo: bool = True,
    enable_lidar_fusion: bool = True,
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
    head_q = extract_body_q_map(tel)
    head_q["head_yaw_joint"] = head_yaw
    head_q["head_pitch_joint"] = head_pitch

    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    cam = (camera or "stereo_left").strip().lower()
    front_obs_m = _front_obstacle_min_m(cc)
    arm_spheres = _collect_live_arm_spheres(cfg, kin, tel)

    # Primary Path: Plan A (Virtual-Pinhole Neural Stereo) + Plan B (Multi-Frame Chest E1R LiDAR Fusion)
    # Covers low, eye-level, and upper shelves with ZERO dependency on downward foot RGB-D.
    if cam in ("front_center", "stereo_left", "stereo_right"):
        hinfo_resp = cc.get_json("/v1/x2/vision/head_cameras/info")
        hinfos = hinfo_resp.get("cameras") or {}
        baseline_m = float(hinfo_resp.get("stereo_baseline_m") or 0.0582)

        if cam not in hinfos or "stereo_left" not in hinfos or "stereo_right" not in hinfos:
            raise RuntimeError(f"head_stereo_camera_info_unavailable:camera={cam}")

        T_base_center, T_base_sl, T_base_sr, cal_active = compute_head_eye_transforms(
            kin, base_frame, head_q, hinfos["stereo_left"], hinfos["stereo_right"], baseline_m
        )
        T_map = {
            "front_center": T_base_center,
            "stereo_left": T_base_sl,
            "stereo_right": T_base_sr,
        }

        primary_bytes, _ = cc.get_bytes(f"/v1/x2/vision/{cam}/frame.jpg")
        primary_img = cv2.imdecode(np.frombuffer(primary_bytes, np.uint8), cv2.IMREAD_COLOR)
        if primary_img is None:
            raise RuntimeError(f"failed_to_decode_camera_frame:{cam}")
        ph, pw = primary_img.shape[:2]

        sl_bytes, _ = cc.get_bytes("/v1/x2/vision/stereo_left/frame.jpg") if cam != "stereo_left" else (primary_bytes, {})
        sr_bytes, _ = cc.get_bytes("/v1/x2/vision/stereo_right/frame.jpg") if cam != "stereo_right" else (primary_bytes, {})
        img_sl = primary_img if cam == "stereo_left" else cv2.imdecode(np.frombuffer(sl_bytes, np.uint8), cv2.IMREAD_COLOR)
        img_sr = primary_img if cam == "stereo_right" else cv2.imdecode(np.frombuffer(sr_bytes, np.uint8), cv2.IMREAD_COLOR)
        if img_sl is None or img_sr is None:
            raise RuntimeError("failed_to_decode_head_stereo_frames")

        u, v, bbox, det_conf, grounding_source = _resolve_2d_coords(
            primary_bytes, pw, ph, target_desc, pixel_override, norm1000_point, norm1000_bbox, allow_waist_adjust=True
        )
        ray_origin_base, ray_dir_base = camera_pixel_to_ray_base(cam, u, v, pw, ph, hinfos, T_map)
        occ_arm, occ_t = _ray_arm_occlusion(ray_origin_base, ray_dir_base, arm_spheres, t_max=0.80)

        # ---- PLAN A: Central Virtual-Pinhole Rectification + TensorRT Fast-FoundationStereo ----
        ns_cfg = cfg.get("neural_stereo") or {}
        use_vp = bool(ns_cfg.get("virtual_pinhole", True))
        vp_w = int(ns_cfg.get("input_width", 736))
        vp_h = int(ns_cfg.get("input_height", 480))
        vp_fov = float(ns_cfg.get("fov_h_deg", 88.0))

        R_L_arr = (
            np.asarray(hinfos["stereo_left"]["r"], dtype=np.float64).reshape(3, 3)
            if len(hinfos["stereo_left"].get("r") or []) == 9
            else np.eye(3)
        )
        T_sl_base = np.linalg.inv(T_base_sl)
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
            )
        else:
            stereo_ctx = _prepare_rectified_stereo(img_sl, img_sr, hinfos["stereo_left"], hinfos["stereo_right"], scale=0.5)

        neural_ctx = None
        dense_ctx = None
        st_res = None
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

        # Fallback inside Plan A: Virtual-Pinhole StereoSGBM+WLS -> Multi-point Gradient+ZNCC+LRC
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

        # ---- PLAN B: Multi-Frame Vertical Chest E1R 3D LiDAR Cone + Shelf Plane Fusion ----
        lf_cfg = cfg.get("lidar_fusion") or {}
        lidar_ctx: dict = {"ok": False, "frames_used": 0, "point_count": 0}
        lidar_res: dict | None = None
        shelf_plane: dict | None = None
        plane_hit: dict | None = None
        if enable_lidar_fusion and bool(lf_cfg.get("enabled", True)):
            # Live X2 verified frame: `/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling`
            # is already un-rolled to upright axes (+X fwd, +Y left, +Z up) originating at the chest
            # LiDAR mount on `torso_link` ([0.102633, 0.0, 0.181587]). Applying live waist FK brings
            # chest E1R points into exact `base_link` alignment (<1mm..3cm vs head stereo & RGB-D).
            lidar_mount_xyz = lf_cfg.get("chest_lidar_in_torso_m") or [0.102633, 0.0, 0.181587]
            try:
                T_base_torso = kin.fk(base_frame, "torso_link", head_q)
                T_base_lidar = T_base_torso @ make_transform(lidar_mount_xyz, [0.0, 0.0, 0.0])
            except Exception:
                T_base_lidar = None
            lidar_ctx = fetch_dense_lidar_cloud(
                cc,
                arm_spheres=arm_spheres,
                frames=int(lf_cfg.get("frames", 8)),
                voxel_mm=int(lf_cfg.get("voxel_mm", 12)),
                T_base_lidar=T_base_lidar,
            )
            if lidar_ctx.get("ok"):
                pts_lidar = lidar_ctx["points"]
                # Coarse depth hint (from Plan A or initial LiDAR cone) focuses RANSAC on the target shelf
                coarse_lidar = extract_lidar_ray_target_depth(pts_lidar, ray_origin_base, ray_dir_base)
                t_hint = (
                    float(st_res["t_m"])
                    if (st_res and st_res.get("ok") and st_res.get("t_m") is not None)
                    else (float(coarse_lidar["t_m"]) if coarse_lidar.get("ok") else None)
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

                # Refine LiDAR ray-cone cluster strictly above the fitted shelf surface
                bw_px = max(1, bbox[2] - bbox[0])
                cone_half = float(np.clip(0.32 * bw_px / max(300.0, float(pw)), 0.032, 0.062))
                lidar_res = extract_lidar_ray_target_depth(
                    pts_lidar,
                    ray_origin_base,
                    ray_dir_base,
                    cone_half_angle_rad=cone_half,
                    z_shelf_m=shelf_plane["z_mean_m"] if (shelf_plane and shelf_plane.get("ok")) else None,
                )

        # ---- PLAN A + PLAN B JOINT FUSION ----
        fused = fuse_stereo_and_lidar_depth(st_res, lidar_res, plane_hit=plane_hit)

        # Optional read-only diagnostic reading from foot RGB-D (NEVER overrides Plan A+B)
        t_rgbd_diag = _rgbd_diagnostic_ray_check(cc, cfg, kin, base_frame, head_q, ray_origin_base, ray_dir_base)

        if not fused.get("ok"):
            err_code = "target_occluded_by_arm" if occ_arm else "plan_ab_low_confidence"
            suggestion = (
                f"当前{occ_arm}臂处于头部双目视线前方(约{occ_t:.2f}m)遮挡了目标！请勿在手臂挡住视线时重复头部定位，建议改看手腕微距图 wrist_{occ_arm}_rgb 用 x2_arm_reach_pose(delta_base=...) 微调，或先切回腰间准备姿 ready_pick 后再重新定位。"
                if occ_arm
                else "方案A(虚拟针孔神经双目/SGBM)与方案B(胸部E1R多帧点云+层板平面)均未达到置信门限（已拒绝输出不可靠 3D 坐标）。请将 norm1000_point 瞄准物体主体/标签边缘，或微调站位后重试。"
            )
            return {
                "ok": False,
                "error": err_code,
                "camera": cam,
                "pixel": [u, v],
                "bbox": bbox,
                "neural_stereo_used": bool(neural_ctx is not None),
                "stereo_score": st_res.get("score") if st_res else None,
                "stereo_inliers": st_res.get("inliers") if st_res else None,
                "stereo_total_samples": st_res.get("total_samples") if st_res else None,
                "stereo_dv_global_px": stereo_ctx.get("dv_global_px"),
                "dense_valid_ratio": dense_ctx.get("valid_ratio") if dense_ctx else None,
                "candidate_t_stereo_m": round(st_res["t_m"], 4) if (st_res and st_res.get("t_m") is not None) else None,
                "candidate_t_lidar_m": round(lidar_res["t_m"], 4) if (lidar_res and lidar_res.get("t_m") is not None) else None,
                "lidar_frames_used": lidar_ctx.get("frames_used", 0),
                "shelf_plane": shelf_plane,
                "t_rgbd_diagnostic_m": round(t_rgbd_diag, 4) if t_rgbd_diag is not None else None,
                "occluded_by_arm": occ_arm,
                "occluding_arm_dist_m": round(occ_t, 4) if occ_t is not None else None,
                "suggestion": suggestion,
            }

        t_final = float(fused["t_m"])
        p_base = ray_origin_base + t_final * ray_dir_base
        overlays = _build_multi_eye_overlays(p_base, T_map, hinfos, cam, [u, v], bbox, [pw, ph])
        return _finalize_result(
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
            extra={
                "fusion_mode": fused.get("fusion_mode"),
                "virtual_pinhole_used": bool(stereo_ctx.get("virtual_pinhole")),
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
                "dense_wls_used": dense_ctx.get("used_wls") if dense_ctx else False,
                "dense_valid_ratio": dense_ctx.get("valid_ratio") if dense_ctx else None,
                "t_stereo_m": round(float(st_res["t_m"]), 4) if (st_res and st_res.get("t_m") is not None) else None,
                "t_lidar_m": round(float(lidar_res["t_m"]), 4) if (lidar_res and lidar_res.get("t_m") is not None) else None,
                "lidar_inliers": lidar_res.get("inliers") if lidar_res else 0,
                "lidar_spread_m": lidar_res.get("spread_m") if lidar_res else None,
                "lidar_frames_used": lidar_ctx.get("frames_used", 0),
                "lidar_source": lidar_ctx.get("source"),
                "stereo_lidar_diff_m": fused.get("stereo_lidar_diff_m"),
                "t_plane_m": round(float(plane_hit["t_m"]), 4) if (plane_hit and plane_hit.get("ok")) else None,
                "shelf_plane": shelf_plane if (shelf_plane and shelf_plane.get("ok")) else None,
                "t_rgbd_diagnostic_m": round(t_rgbd_diag, 4) if t_rgbd_diag is not None else None,
                "occluded_by_arm_near_ray": occ_arm,
                "stereo_baseline_m": baseline_m,
                "calibration_active": cal_active,
            },
        )

    # Explicit Legacy Path: downward foot rgbd_rgb + rgbd_depth/raw (only when --camera rgbd_rgb is explicitly selected)
    rgb_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_rgb/frame.jpg")
    depth_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_depth/raw")
    info = cc.get_json("/v1/x2/vision/rgbd_depth/info")
    rgb_img = cv2.imdecode(np.frombuffer(rgb_bytes, np.uint8), cv2.IMREAD_COLOR)
    depth_mm = cv2.imdecode(np.frombuffer(depth_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
    if rgb_img is None or depth_mm is None:
        raise RuntimeError("failed_to_decode_rgb_or_depth")
    rgb_h, rgb_w = rgb_img.shape[:2]
    dep_h, dep_w = depth_mm.shape[:2]

    T_corr, cfg_rotated_180 = load_extrinsics_meta(cfg)
    stream_upright = bool(info.get("upright_rectified", False))
    need_local_180 = (not stream_upright) and cfg_rotated_180

    u, v, bbox, det_conf, grounding_source = _resolve_2d_coords(
        rgb_bytes, rgb_w, rgb_h, target_desc, pixel_override, norm1000_point, norm1000_bbox
    )
    if need_local_180 and pixel_override is None:
        u, v, bbox = upright_to_raw_180(u, v, bbox, rgb_w, rgb_h)

    sx = dep_w / max(1.0, float(rgb_w))
    sy = dep_h / max(1.0, float(rgb_h))
    du, dv = int(round(u * sx)), int(round(v * sy))
    bbox_depth = [int(round(bbox[0] * sx)), int(round(bbox[1] * sy)), int(round(bbox[2] * sx)), int(round(bbox[3] * sy))]

    z_m, depth_ratio, used_radius, valid_px = robust_depth_m(depth_mm, du, dv, bbox_depth=bbox_depth)
    fx, fy, cx, cy = float(info["fx"]), float(info["fy"]), float(info["cx"]), float(info["cy"])
    p_cam = np.array([(du - cx) * z_m / fx, (dv - cy) * z_m / fy, z_m], dtype=np.float64)
    p_base = cam_to_base(p_cam=p_cam, cfg=cfg, head_yaw=head_yaw, head_pitch=head_pitch, T_cam_corr=T_corr)

    return _finalize_result(
        cfg,
        target_desc,
        camera="rgbd_rgb",
        grounding_source=grounding_source,
        depth_source="rgbd_depth",
        p_base=p_base,
        pixel=[u, v],
        bbox=bbox,
        rgb_size=[rgb_w, rgb_h],
        head_yaw=head_yaw,
        head_pitch=head_pitch,
        det_conf=min(det_conf, max(depth_ratio, 0.25)),
        front_obstacle_min_m=front_obs_m,
        extra={
            "stream_upright_rectified": stream_upright,
            "p_cam_m": [round(float(v_), 4) for v_ in p_cam],
            "depth_sampling_radius": used_radius,
            "depth_valid_pixels": valid_px,
            "depth_info_estimated": bool(info.get("estimated", False)),
        },
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--target", required=True)
    ap.add_argument("--camera", choices=["front_center", "stereo_left", "stereo_right", "rgbd_rgb"], default="stereo_left")
    ap.add_argument("--pixel", nargs=2, type=int, default=None, help="Direct pixel (u v) override")
    ap.add_argument("--norm1000-point", nargs=2, type=float, default=None, help="Upright 0..1000 [u v] from main LLM")
    ap.add_argument("--norm1000-bbox", nargs=4, type=float, default=None, help="Upright 0..1000 [x1 y1 x2 y2] from main LLM")
    ap.add_argument("--disable-neural-stereo", action="store_true", help="Disable TensorRT neural stereo (force SGBM fallback)")
    ap.add_argument("--disable-lidar-fusion", action="store_true", help="Disable Plan B chest E1R multi-frame LiDAR fusion")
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
                ),
                ensure_ascii=False,
            )
        )
    except Exception as exc:
        print(json.dumps({"ok": False, "stage": "vision_locate", "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

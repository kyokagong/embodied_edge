#!/usr/bin/env python3
"""Close-Range Wrist D405 Measurement (`x2_wrist_measure_gap`) — Dual Mode:

1) Stage-3A `mode="active_self"` (Default / Preferred):
   Uses the ACTIVE grasping hand's own RealSense D405 0.1 mm Z16 depth
   (`/v1/x2/vision/wrist_{active}_depth/{info,raw}`). Computes the target-to-TCP offset purely
   inside the local wrist rigid-body chain `T_tcp_cam = inv(T_wrist_tcp) @ T_wrist_cam`, so it is
   100% decoupled from head extrinsics, waist posture, and shoulder/elbow joint errors, requiring
   ZERO observer-arm movement.

2) Stage-3B `mode="observer_side"` (Fallback / Side-View Blind-Spot Fill):
   Uses the idle observer wrist D405 camera watching both the target and active grasping fingertips,
   with hard physical gating (`tip_fk_residual <= 45 mm`, `tip_mad <= 10 mm`, `tri_sep <= 25 mm`)
   and explicit multi-source arbitration so mis-clicked fingertip pixels can never override the
   stable `d405_observer_depth_vs_fk_tcp` measurement.
"""
from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import zlib
import numpy as np

from common import (
    ARM_JOINT_NAMES,
    ControlCoreHttp,
    append_probe_jsonl,
    extract_waist_q_map,
    load_yaml_config,
    probe_log_dir,
)
from execute_control import extract_current_arm_pos
from ik_solver import (
    compute_wrist_camera_pose_base,
    describe_observer_camera_axes,
    load_wrist_camera_extrinsics,
)
from kinematics import build_x2_kinematics


def decode_png_gray16(data: bytes) -> np.ndarray:
    """Decode a 16-bit grayscale PNG without requiring OpenCV/PIL (works everywhere)."""
    try:
        import cv2  # type: ignore

        arr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
        if arr is not None and arr.ndim == 2:
            return arr.astype(np.uint16)
    except Exception:
        pass

    if len(data) < 24 or data[:8] != b"\x89PNG\r\n\x1a\n":
        raise RuntimeError("invalid_png_header")
    pos = 8
    idat = bytearray()
    w = h = 0
    while pos + 12 <= len(data):
        ln = struct.unpack(">I", data[pos : pos + 4])[0]
        ct = data[pos + 4 : pos + 8]
        chunk = data[pos + 8 : pos + 8 + ln]
        pos += 12 + ln
        if ct == b"IHDR":
            w, h = struct.unpack(">II", chunk[:8])
        elif ct == b"IDAT":
            idat.extend(chunk)
        elif ct == b"IEND":
            break
    raw = zlib.decompress(bytes(idat))
    bpp = 2
    stride = w * bpp
    out = np.zeros((h, stride), dtype=np.uint8)
    for y in range(h):
        ft = raw[y * (stride + 1)]
        row = np.frombuffer(raw[y * (stride + 1) + 1 : (y + 1) * (stride + 1)], dtype=np.uint8).copy()
        if ft == 1:
            for i in range(bpp, stride):
                row[i] = (int(row[i]) + int(row[i - bpp])) & 0xFF
        elif ft == 2 and y > 0:
            row = ((row.astype(np.int32) + out[y - 1].astype(np.int32)) & 0xFF).astype(np.uint8)
        elif ft == 3:
            up = out[y - 1] if y > 0 else np.zeros(stride, dtype=np.uint8)
            for i in range(stride):
                a = int(row[i - bpp]) if i >= bpp else 0
                row[i] = (int(row[i]) + ((a + int(up[i])) >> 1)) & 0xFF
        elif ft == 4:
            up = out[y - 1] if y > 0 else np.zeros(stride, dtype=np.uint8)
            for i in range(stride):
                a = int(row[i - bpp]) if i >= bpp else 0
                b = int(up[i])
                c = int(up[i - bpp]) if (y > 0 and i >= bpp) else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                row[i] = (int(row[i]) + pr) & 0xFF
        out[y] = row
    return np.frombuffer(out.tobytes(), dtype=">u2").reshape((h, w))


def sample_d405_depth_m(
    depth_u16: np.ndarray,
    norm1000_uv: list[float],
    depth_scale_m: float = 0.0001,
    radius_px: int = 6,
    min_m: float = 0.065,
    max_m: float = 0.70,
    prefer_front_pct: float = 35.0,
) -> tuple[float | None, dict]:
    """Robustly sample D405 depth around a normalized 0..1000 pixel.
    Uses lower-median (`prefer_front_pct`) so background bleed around thin fingers or curved objects
    does not pull depth behind the foreground surface.
    """
    h, w = depth_u16.shape[:2]
    u = int(round(np.clip(float(norm1000_uv[0]) / 1000.0, 0.0, 1.0) * (w - 1)))
    v = int(round(np.clip(float(norm1000_uv[1]) / 1000.0, 0.0, 1.0) * (h - 1)))
    patch = depth_u16[
        max(0, v - radius_px) : min(h, v + radius_px + 1),
        max(0, u - radius_px) : min(w, u + radius_px + 1),
    ]
    vals_m = patch.astype(np.float64) * float(depth_scale_m)
    valid = vals_m[(vals_m >= min_m) & (vals_m <= max_m)]
    if valid.size < 6 and radius_px < 12:
        patch2 = depth_u16[max(0, v - 12) : min(h, v + 13), max(0, u - 12) : min(w, u + 13)]
        vals_m2 = patch2.astype(np.float64) * float(depth_scale_m)
        valid = vals_m2[(vals_m2 >= min_m) & (vals_m2 <= max_m)]
        too_close_px = int(np.sum((vals_m2 > 0.0) & (vals_m2 < min_m)))
        zero_px = int(np.sum(vals_m2 == 0.0))
        total_px = int(vals_m2.size)
    else:
        too_close_px = int(np.sum((vals_m > 0.0) & (vals_m < min_m)))
        zero_px = int(np.sum(vals_m == 0.0))
        total_px = int(vals_m.size)
    if valid.size < 3:
        return None, {
            "px": [u, v],
            "valid_pixels": int(valid.size),
            "too_close_pixels": too_close_px,
            "zero_ratio": round(zero_px / max(1, total_px), 3),
            "mad_mm": None,
        }
    z_m = float(np.percentile(valid, prefer_front_pct))
    mad_mm = float(np.median(np.abs(valid - z_m))) * 1000.0
    return z_m, {
        "px": [u, v],
        "valid_pixels": int(valid.size),
        "too_close_pixels": too_close_px,
        "zero_ratio": round(zero_px / max(1, total_px), 3),
        "mad_mm": round(mad_mm, 2),
    }


def backproject_norm1000_to_cam(
    norm1000_uv: list[float],
    z_m: float,
    w: int,
    h: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> np.ndarray:
    u = (float(norm1000_uv[0]) / 1000.0) * float(w)
    v = (float(norm1000_uv[1]) / 1000.0) * float(h)
    return np.array([(u - cx) * z_m / fx, (v - cy) * z_m / fy, z_m], dtype=np.float64)


def project_base_point_to_norm1000(
    p_base: np.ndarray,
    T_base_cam: np.ndarray,
    w: int,
    h: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> list[float] | None:
    """Project a 3D point in `base_link` into normalized 0..1000 camera image coordinates."""
    T_cam_base = np.linalg.inv(T_base_cam)
    p_cam = (T_cam_base @ np.append(np.asarray(p_base, dtype=np.float64), 1.0))[:3]
    if float(p_cam[2]) <= 0.02:
        return None
    u = fx * (float(p_cam[0]) / float(p_cam[2])) + cx
    v = fy * (float(p_cam[1]) / float(p_cam[2])) + cy
    return [round((u / max(1.0, float(w))) * 1000.0, 1), round((v / max(1.0, float(h))) * 1000.0, 1)]


def triangulate_two_rays(
    o1: np.ndarray,
    d1: np.ndarray,
    o2: np.ndarray,
    d2: np.ndarray,
) -> tuple[np.ndarray | None, float, float, float]:
    """Closed-form midpoint triangulation of two 3D rays (o1 + t1*d1, o2 + t2*d2).
    Returns `(midpoint_3d, separation_m, t1, t2)`.
    """
    d1 = d1 / max(float(np.linalg.norm(d1)), 1e-9)
    d2 = d2 / max(float(np.linalg.norm(d2)), 1e-9)
    w0 = o1 - o2
    a = 1.0
    b = float(np.dot(d1, d2))
    c = 1.0
    d = float(np.dot(d1, w0))
    e = float(np.dot(d2, w0))
    denom = a * c - b * b
    if abs(denom) < 1e-5:
        return None, 999.0, 0.0, 0.0
    t1 = (b * e - c * d) / denom
    t2 = (a * e - b * d) / denom
    if t1 <= 0.04 or t2 <= 0.04 or t1 > 1.20 or t2 > 1.20:
        return None, 999.0, float(t1), float(t2)
    p1 = o1 + t1 * d1
    p2 = o2 + t2 * d2
    mid = 0.5 * (p1 + p2)
    sep = float(np.linalg.norm(p1 - p2))
    return mid, sep, float(t1), float(t2)


def compute_active_self_delta(
    p_surf_cam: np.ndarray,
    T_wrist_cam: np.ndarray,
    T_wrist_tcp: np.ndarray,
    T_base_tcp: np.ndarray,
    surface_to_center_m: float = 0.025,
) -> dict:
    """Compute target-to-TCP 3D delta purely inside the active wrist local rigid-body chain.

    `T_tcp_cam = inv(T_wrist_tcp) @ T_wrist_cam` depends ONLY on the rigid wrist bracket and
    OmniPicker finger length (zero head-camera extrinsics, zero waist/shoulder/elbow FK drift).
    """
    p_surf_cam = np.asarray(p_surf_cam, dtype=np.float64)
    ray_dir = p_surf_cam / max(float(np.linalg.norm(p_surf_cam)), 1e-9)
    s2c = float(np.clip(surface_to_center_m, 0.0, 0.05))
    p_center_cam = p_surf_cam + s2c * ray_dir

    T_tcp_cam = np.linalg.inv(T_wrist_tcp) @ T_wrist_cam
    dp_tcp = (T_tcp_cam @ np.append(p_center_cam, 1.0))[:3]

    R_base_tcp = np.asarray(T_base_tcp[:3, :3], dtype=np.float64)
    p_active_tcp = np.asarray(T_base_tcp[:3, 3], dtype=np.float64)
    delta_base = R_base_tcp @ dp_tcp
    target_base = p_active_tcp + delta_base

    R_base_cam = R_base_tcp @ T_tcp_cam[:3, :3]
    # Intuitive clearances along active wrist camera axes + base_link Z
    forward_gap_mm = float(np.dot(delta_base, R_base_cam[:, 2])) * 1000.0
    lateral_offset_mm = float(np.dot(delta_base, R_base_cam[:, 0])) * 1000.0
    vertical_offset_mm = float(delta_base[2]) * 1000.0

    return {
        "p_center_cam": p_center_cam,
        "dp_tcp": dp_tcp,
        "delta_base": delta_base,
        "target_base": target_base,
        "forward_gap_mm": round(forward_gap_mm, 1),
        "lateral_offset_mm": round(lateral_offset_mm, 1),
        "vertical_offset_mm": round(vertical_offset_mm, 1),
    }


def arbitrate_observer_candidates(
    p_active_tcp: np.ndarray,
    d405_rel_delta_base: np.ndarray | None,
    d405_abs_delta_base: np.ndarray | None,
    d405_target_base: np.ndarray | None,
    tip_fk_residual_mm: float | None,
    tip_mad_mm: float | None,
    tip_pixel_err_norm1000: float | None = None,
    tri_delta_base: np.ndarray | None = None,
    tri_target_base: np.ndarray | None = None,
    tri_sep_mm: float | None = None,
    tip_fk_max_mm: float = 45.0,
    tip_mad_max_mm: float = 10.0,
    tri_sep_max_mm: float = 25.0,
) -> dict:
    """Deterministic multi-source arbitration for Stage-3B (`observer_side`) wrist measurement.

    Hard gates:
      1) `d405_same_frame_relative_depth` requires `tip_fk_residual_mm <= 45.0` AND `tip_mad_mm <= 10.0`
         (and if projected FK pixel error > 120 norm1000 units with residual > 35 mm, rejects).
      2) `dual_wrist_triangulation` requires `tri_sep_mm <= 25.0`.
    Consistency arbitration:
      - Both `same_frame_relative` (gated) and `observer_depth_vs_fk_tcp` valid:
        - `||diff|| <= 30 mm` -> weighted fusion `0.65 * rel + 0.35 * abs`, confidence='high'.
        - `||diff|| > 30 mm`  -> NO averaging! Prefer `observer_depth_vs_fk_tcp` when
          `tip_fk_residual_mm > 25 mm`, else `same_frame_relative` when `tip_fk_residual_mm <= 20 mm`
          (else `observer_depth_vs_fk_tcp`), and emit explicit `conflict_warning`.
      - When `same_frame_relative` is rejected by Gate 1 -> fall back cleanly to stable
        `d405_observer_depth_vs_fk_tcp` (or gated `dual_wrist_triangulation`).
    """
    rejected_candidates: dict[str, str] = {}
    conflict_warning: str | None = None
    tip_intercept_msg: str | None = None

    rel_valid = False
    if d405_rel_delta_base is not None:
        reasons: list[str] = []
        if tip_fk_residual_mm is None or float(tip_fk_residual_mm) > tip_fk_max_mm:
            reasons.append(f"tip_fk_residual_{tip_fk_residual_mm}mm_exceeds_{tip_fk_max_mm:.0f}mm")
        if tip_mad_mm is not None and float(tip_mad_mm) > tip_mad_max_mm:
            reasons.append(f"tip_mad_{tip_mad_mm}mm_exceeds_{tip_mad_max_mm:.0f}mm")
        if tip_pixel_err_norm1000 is not None and float(tip_pixel_err_norm1000) > 120.0:
            reasons.append(f"tip_pixel_offset_{tip_pixel_err_norm1000:.0f}_exceeds_120_norm1000")
        if reasons:
            rejected_candidates["d405_same_frame_relative_depth"] = (
                "rejected_tip_pixel_mismatch:" + ";".join(reasons)
            )
            tip_intercept_msg = (
                f"fingertip_norm1000 与 FK 指尖偏差 {tip_fk_residual_mm} mm"
                + (
                    f"（像素偏离 {tip_pixel_err_norm1000:.0f}/1000）"
                    if tip_pixel_err_norm1000 is not None and tip_pixel_err_norm1000 > 120.0
                    else ""
                )
                + " 已自动拦截，改用 D405 目标深度+FK TCP 精确计算"
            )
        else:
            rel_valid = True

    abs_valid = d405_abs_delta_base is not None
    tri_valid = False
    if tri_delta_base is not None:
        if tri_sep_mm is not None and float(tri_sep_mm) <= tri_sep_max_mm:
            tri_valid = True
        else:
            rejected_candidates["dual_wrist_triangulation"] = (
                f"rejected_triangulation_sep:{tri_sep_mm}mm_exceeds_{tri_sep_max_mm:.0f}mm"
            )

    method = "unavailable"
    confidence = "none"
    chosen_delta: np.ndarray | None = None
    chosen_target: np.ndarray | None = None
    rel_vs_abs_diff_mm: float | None = None

    if rel_valid and abs_valid:
        rel_arr = np.asarray(d405_rel_delta_base, dtype=np.float64)
        abs_arr = np.asarray(d405_abs_delta_base, dtype=np.float64)
        diff_mm = float(np.linalg.norm(rel_arr - abs_arr)) * 1000.0
        rel_vs_abs_diff_mm = round(diff_mm, 1)
        if diff_mm <= 30.0:
            method = "d405_fused_rel_and_fk"
            confidence = "high"
            chosen_delta = 0.65 * rel_arr + 0.35 * abs_arr
            chosen_target = p_active_tcp + chosen_delta
        else:
            # Disagreement > 30mm: do NOT average
            if tip_fk_residual_mm is not None and float(tip_fk_residual_mm) <= 20.0:
                method = "d405_same_frame_relative_depth"
                confidence = "medium"
                chosen_delta = rel_arr
                chosen_target = p_active_tcp + chosen_delta
                conflict_warning = (
                    f"rel_vs_fk_diff_{diff_mm:.1f}mm: preferred_same_frame_relative(tip_fk_err={tip_fk_residual_mm}mm<=20mm)"
                )
            else:
                method = "d405_observer_depth_vs_fk_tcp"
                confidence = "medium"
                chosen_delta = abs_arr
                chosen_target = (
                    np.asarray(d405_target_base, dtype=np.float64)
                    if d405_target_base is not None
                    else (p_active_tcp + chosen_delta)
                )
                conflict_warning = (
                    f"rel_vs_fk_diff_{diff_mm:.1f}mm: preferred_observer_depth_vs_fk_tcp(tip_fk_err={tip_fk_residual_mm}mm)"
                )
    elif rel_valid:
        method = "d405_same_frame_relative_depth"
        confidence = "high"
        chosen_delta = np.asarray(d405_rel_delta_base, dtype=np.float64)
        chosen_target = p_active_tcp + chosen_delta
    elif abs_valid:
        method = "d405_observer_depth_vs_fk_tcp"
        confidence = "high" if not rejected_candidates else "medium_high"
        chosen_delta = np.asarray(d405_abs_delta_base, dtype=np.float64)
        chosen_target = (
            np.asarray(d405_target_base, dtype=np.float64)
            if d405_target_base is not None
            else (p_active_tcp + chosen_delta)
        )
    elif tri_valid:
        method = "dual_wrist_triangulation"
        confidence = "medium"
        chosen_delta = np.asarray(tri_delta_base, dtype=np.float64)
        chosen_target = (
            np.asarray(tri_target_base, dtype=np.float64)
            if tri_target_base is not None
            else (p_active_tcp + chosen_delta)
        )

    return {
        "method": method,
        "confidence": confidence,
        "chosen_delta": chosen_delta,
        "chosen_target": chosen_target,
        "rejected_candidates": rejected_candidates,
        "conflict_warning": conflict_warning,
        "tip_intercept_msg": tip_intercept_msg,
        "rel_vs_abs_diff_mm": rel_vs_abs_diff_mm,
    }


def _read_latest_head_probe_info() -> dict:
    """Best-effort read of the latest valid head locate anchor & 3D box from `x2_locate_probe.jsonl`."""
    info: dict = {"point_base_m": None, "extents_xyz": None, "side_grasp_z_band_m": None, "support_surface_z_m": None}
    try:
        path = probe_log_dir() / "x2_locate_probe.jsonl"
        if not path.is_file():
            return info
        lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
        for line in reversed(lines[-40:]):
            if not line.strip():
                continue
            obj = json.loads(line)
            pt = obj.get("result_point_base_m") or obj.get("point_base_m")
            if obj.get("ok") and isinstance(pt, list) and len(pt) == 3:
                info["point_base_m"] = [float(v) for v in pt]
                s3d = obj.get("object_3d_space")
                if isinstance(s3d, dict) and s3d.get("ok"):
                    info["support_surface_z_m"] = s3d.get("support_surface_z_m")
                    ib = s3d.get("inferred_3d_box_m") or {}
                    if isinstance(ib.get("extents_xyz"), list) and len(ib["extents_xyz"]) == 3:
                        info["extents_xyz"] = [float(v) for v in ib["extents_xyz"]]
                    gh = s3d.get("grasp_hints") or {}
                    if isinstance(gh.get("side_grasp_z_band_m"), list) and len(gh["side_grasp_z_band_m"]) == 2:
                        info["side_grasp_z_band_m"] = [float(v) for v in gh["side_grasp_z_band_m"]]
                break
    except Exception:
        pass
    return info


def _read_latest_head_anchor_base_m() -> list[float] | None:
    return _read_latest_head_probe_info().get("point_base_m")


def _compute_head_vs_wrist_diff_mm(
    head_anchor_base_m: list[float] | None,
    wrist_target_base: np.ndarray | None,
) -> float | None:
    if head_anchor_base_m is None or wrist_target_base is None or len(head_anchor_base_m) != 3:
        return None
    diff = np.asarray(wrist_target_base, dtype=np.float64) - np.asarray(head_anchor_base_m, dtype=np.float64)
    return round(float(np.linalg.norm(diff)) * 1000.0, 1)


def _fetch_wrist_d405_depth(cc: ControlCoreHttp, arm: str) -> tuple[dict | None, np.ndarray | None, str | None]:
    try:
        depth_info = cc.get_json(f"/v1/x2/vision/wrist_{arm}_depth/info")
        if depth_info.get("ok") and depth_info.get("available"):
            raw_png, _ = cc.get_bytes(f"/v1/x2/vision/wrist_{arm}_depth/raw")
            return depth_info, decode_png_gray16(raw_png), None
        return depth_info, None, str(depth_info.get("error") or "wrist_depth_unavailable")
    except Exception as exc:
        return None, None, str(exc)


def measure_wrist_gap(
    cfg: dict,
    target_norm1000: list[float],
    mode: str | None = None,
    active_arm: str | None = None,
    observer_arm: str | None = None,
    fingertip_norm1000: list[float] | None = None,
    active_target_norm1000: list[float] | None = None,
    surface_to_center_m: float = 0.025,
    max_delta_m: float = 0.14,
    head_anchor_base_m: list[float] | None = None,
) -> dict:
    # Auto-infer mode for full backwards compatibility
    resolved_mode = (mode or "").strip().lower()
    if resolved_mode not in ("active_self", "observer_side"):
        if observer_arm in ("left", "right") and not active_arm:
            resolved_mode = "observer_side"
        elif active_arm in ("left", "right"):
            resolved_mode = "active_self"
        else:
            raise ValueError("must specify mode ('active_self'|'observer_side') with active_arm or observer_arm")

    if resolved_mode == "active_self":
        if active_arm not in ("left", "right"):
            if observer_arm in ("left", "right"):
                active_arm = "right" if observer_arm == "left" else "left"
            else:
                raise ValueError("active_arm ('left' or 'right') is required for mode='active_self'")
    else:
        if observer_arm not in ("left", "right"):
            if active_arm in ("left", "right"):
                observer_arm = "right" if active_arm == "left" else "left"
            else:
                raise ValueError("observer_arm ('left' or 'right') is required for mode='observer_side'")
        active_arm = "right" if observer_arm == "left" else "left"

    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    tel = cc.get_json("/v1/x2/telemetry")
    q14 = extract_current_arm_pos(tel)
    waist_q = extract_waist_q_map(tel)
    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    q_map = dict(waist_q)
    for i in range(14):
        q_map[ARM_JOINT_NAMES[i]] = float(q14[i])

    active_ee = cfg["kinematics"].get(f"{active_arm}_ee_frame", f"{active_arm}_gripper_tcp")
    active_wrist = cfg["kinematics"].get(f"{active_arm}_wrist_frame", f"{active_arm}_wrist_roll_link")
    T_base_tcp = kin.fk(base_frame, active_ee, q_map)
    p_active_tcp = T_base_tcp[:3, 3]
    head_anchor = head_anchor_base_m if head_anchor_base_m is not None else _read_latest_head_anchor_base_m()

    # =========================================================================
    # MODE 1: Stage-3A `active_self` — Active Hand Own D405 Self-Localization
    # =========================================================================
    if resolved_mode == "active_self":
        T_wrist_cam, fov_act, w_cal = load_wrist_camera_extrinsics(active_arm)
        T_base_wrist = kin.fk(base_frame, active_wrist, q_map)
        T_wrist_tcp = np.linalg.inv(T_base_wrist) @ T_base_tcp
        T_bc_act = T_base_wrist @ T_wrist_cam

        depth_info, depth_u16, depth_err = _fetch_wrist_d405_depth(cc, active_arm)
        w = int((depth_info or {}).get("width") or 480)
        h = int((depth_info or {}).get("height") or 270)
        fx = float((depth_info or {}).get("fx") or (w / (2.0 * math.tan(math.radians(fov_act / 2.0)))))
        fy = float((depth_info or {}).get("fy") or fx)
        cx = float((depth_info or {}).get("cx") or (w * 0.5))
        cy = float((depth_info or {}).get("cy") or (h * 0.5))
        depth_scale_m = float((depth_info or {}).get("depth_scale_m") or 0.0001)

        if depth_u16 is None:
            fail_out = {
                "ok": False,
                "mode": "active_self",
                "error": "active_wrist_depth_unavailable",
                "depth_error": depth_err,
                "active_arm": active_arm,
                "too_close_for_d405": False,
                "suggestion": (
                    f"操作手 {active_arm} D405 深度暂不可用（{depth_err}）。"
                    f"可调用 x2_aim_observer_arm 抬起副手并用 mode='observer_side' 测距，或目视微调。"
                ),
            }
            append_probe_jsonl("x2_wrist_measure_probe.jsonl", fail_out)
            return fail_out

        z_cam, tgt_stat = sample_d405_depth_m(
            depth_u16, target_norm1000, depth_scale_m=depth_scale_m, prefer_front_pct=35.0
        )
        valid_px = int((tgt_stat or {}).get("valid_pixels") or 0)
        mad_mm = (tgt_stat or {}).get("mad_mm")
        too_close_px = int((tgt_stat or {}).get("too_close_pixels") or 0)
        zero_ratio = float((tgt_stat or {}).get("zero_ratio") or 0.0)
        too_close = bool(
            (z_cam is None and (too_close_px >= 3 or zero_ratio >= 0.70))
            or (z_cam is not None and z_cam < 0.075)
        )

        rejected_candidates: dict[str, str] = {}
        if z_cam is None or valid_px < 6 or (mad_mm is not None and float(mad_mm) > 8.0):
            rej_reason = (
                "d405_too_close_blind_zone"
                if too_close
                else (
                    f"insufficient_valid_pixels:{valid_px}<6"
                    if (z_cam is None or valid_px < 6)
                    else f"high_depth_mad:{mad_mm}mm>8mm"
                )
            )
            rejected_candidates["d405_active_self_depth"] = rej_reason
            fail_out = {
                "ok": False,
                "mode": "active_self",
                "error": "active_d405_blind_zone_too_close" if too_close else "active_d405_depth_noisy_or_empty",
                "active_arm": active_arm,
                "too_close_for_d405": too_close,
                "d405_target_stat": tgt_stat,
                "rejected_candidates": rejected_candidates,
                "active_tcp_base_m": [round(float(v), 4) for v in p_active_tcp],
                "suggestion": (
                    f"目标已进入操作手 {active_arm} D405 <7cm 近距盲区！若腕部画面两根黑色手指已包住物体，可直接调 x2_ik_run_grasp(stage='close_lift', arm='{active_arm}')；若不确定前后包络，请调 x2_aim_observer_arm 抬起副手侧视补盲。"
                    if too_close
                    else f"操作手 {active_arm} D405 目标邻域深度有效像素不足或噪声偏大（{rej_reason}）。请将 target_norm1000 瞄准物体表面实心区域重试，或切换副手 x2_aim_observer_arm + mode='observer_side'。"
                ),
            }
            probe_file = append_probe_jsonl("x2_wrist_measure_probe.jsonl", fail_out)
            if probe_file:
                fail_out["probe_log_file"] = probe_file
            return fail_out

        p_surf_cam = backproject_norm1000_to_cam(target_norm1000, z_cam, w, h, fx, fy, cx, cy)
        calc = compute_active_self_delta(
            p_surf_cam=p_surf_cam,
            T_wrist_cam=T_wrist_cam,
            T_wrist_tcp=T_wrist_tcp,
            T_base_tcp=T_base_tcp,
            surface_to_center_m=surface_to_center_m,
        )
        chosen_delta = calc["delta_base"]
        chosen_target = calc["target_base"]
        raw_norm = float(np.linalg.norm(chosen_delta))
        clamped_delta = chosen_delta.copy()
        was_clamped = False
        if raw_norm > max_delta_m:
            clamped_delta = chosen_delta * (max_delta_m / raw_norm)
            was_clamped = True

        axis_info = describe_observer_camera_axes(T_bc_act, chosen_target, img_w=w, fov_deg_h=fov_act)
        head_probe = _read_latest_head_probe_info()
        head_vs_wrist_mm = _compute_head_vs_wrist_diff_mm(head_anchor, chosen_target)
        # Estimate physical clearance from OmniPicker fingertips (~3.5 cm ahead of TCP) to visible surface
        # using nominal camera-to-TCP forward projection (independent of world rotation errors)
        p_tcp_in_cam = (np.linalg.inv(T_wrist_cam) @ T_wrist_tcp)[:3, 3]
        tcp_to_surface_along_cam_m = float(z_cam) - float(p_tcp_in_cam[2])
        fingertip_to_surface_est_m = tcp_to_surface_along_cam_m - 0.035
        head_ext = head_probe.get("extents_xyz")
        half_depth_hint_m = round(min(0.055, 0.5 * float(head_ext[0])), 4) if head_ext else None
        tcp_push_to_center_est_m = (
            round(tcp_to_surface_along_cam_m + half_depth_hint_m, 4) if half_depth_hint_m is not None else None
        )
        eff_conf = "high" if w_cal else "low_uncalibrated_extrinsics"
        ext_warn = None if w_cal else "wrist_d405_uncalibrated_nominal_mount"
        tip_hint_txt = (
            f"指尖(超TCP约3.5cm)距物体可见前表面估算余量≈{fingertip_to_surface_est_m*100:+.1f}cm"
            + (
                f"；结合头部3D框半厚 {half_depth_hint_m*100:.1f}cm，TCP 约需沿视线前推 {tcp_push_to_center_est_m*100:+.1f}cm 即可让两指指腹中心包住物体质心。"
                if tcp_push_to_center_est_m is not None
                else "（TCP 位于两指指腹中心，有效指深约 7 cm，请叠加物体半厚决定最终前推量）。"
            )
        )
        uncal_prefix = (
            f"⚠【腕部外参未标定(calibrated=false)】此模式投影出的 target_base_m / delta_base 可能存在 5~9 cm 姿态偏差，"
            f"仅相机直距 d405_surface_z_m={z_cam:.3f}m（距物体表面约 {z_cam*100:.1f} cm）绝对可靠！"
            f"请以头部3D框、支撑面与腕部真实双指画面为主，由你自主定夺最终深入物体质心的 delta_base。"
            if not w_cal
            else ""
        )
        out = {
            "ok": True,
            "mode": "active_self",
            "method": "d405_active_self_depth",
            "confidence": eff_conf,
            "extrinsics_warning": ext_warn,
            "active_arm": active_arm,
            "observer_arm": None,
            "wrist_extrinsics_calibrated": w_cal,
            "active_tcp_base_m": [round(float(v), 4) for v in p_active_tcp],
            "target_base_m": [round(float(v), 4) for v in chosen_target],
            "recommended_delta_base_m": [round(float(v), 4) for v in clamped_delta],
            "active_d405_delta_base_m": [round(float(v), 4) for v in chosen_delta],
            "dp_tcp_m": [round(float(v), 4) for v in calc["dp_tcp"]],
            "raw_delta_norm_mm": round(raw_norm * 1000.0, 1),
            "clamped": was_clamped,
            "d405_depth_available": True,
            "d405_depth_scale_m": depth_scale_m,
            "d405_surface_z_m": round(float(z_cam), 4),
            "tcp_to_surface_along_cam_m": round(tcp_to_surface_along_cam_m, 4),
            "fingertip_to_surface_est_m": round(fingertip_to_surface_est_m, 4),
            "tcp_push_to_center_est_m": tcp_push_to_center_est_m,
            "head_3d_box_extents_m": [round(v, 4) for v in head_ext] if head_ext else None,
            "head_side_grasp_z_band_m": head_probe.get("side_grasp_z_band_m"),
            "d405_target_stat": tgt_stat,
            "forward_gap_mm": calc["forward_gap_mm"],
            "lateral_offset_mm": calc["lateral_offset_mm"],
            "vertical_offset_mm": calc["vertical_offset_mm"],
            "too_close_for_d405": False,
            "rejected_candidates": rejected_candidates,
            "conflict_warning": ext_warn,
            "head_anchor_base_m": [round(float(v), 4) for v in head_anchor] if head_anchor else None,
            "head_anchor_vs_wrist_target_diff_mm": head_vs_wrist_mm,
            "image_axis_mapping": axis_info,
            "note": (
                f"{uncal_prefix}操作手 {active_arm} 自带 D405 测得目标表面直距 {z_cam*100:.1f} cm；{tip_hint_txt}"
                f"（参考估算 delta_base={[round(float(v), 4) for v in clamped_delta]} m，"
                f"前向净距 {calc['forward_gap_mm']:+.1f} mm，侧偏 {calc['lateral_offset_mm']:+.1f} mm，垂直 {calc['vertical_offset_mm']:+.1f} mm）。"
                + (
                    f"若已确认与视觉一致，可结合物体3D框尺寸与画面最终定夺 delta_base 并调用 x2_arm_reach_pose(arm='{active_arm}', delta_base=..., claw=1.0) 包住目标！"
                    if w_cal
                    else "请勿盲从上述未标定投影坐标，结合头部3D框、推荐Z带与腕部双指画面自主定夺最终包络位移。"
                )
            ),
        }
        probe_file = append_probe_jsonl("x2_wrist_measure_probe.jsonl", out)
        if probe_file:
            out["probe_log_file"] = probe_file
        return out

    # =========================================================================
    # MODE 2: Stage-3B `observer_side` — Observer Wrist Third-Person Measurement
    # =========================================================================
    T_bc_obs, fov_obs, w_cal = compute_wrist_camera_pose_base(kin, cfg, observer_arm, q14, waist_q=waist_q)
    T_bc_act, fov_act, _ = compute_wrist_camera_pose_base(kin, cfg, active_arm, q14, waist_q=waist_q)

    depth_info, depth_u16, depth_err = _fetch_wrist_d405_depth(cc, observer_arm)

    w = int((depth_info or {}).get("width") or 480)
    h = int((depth_info or {}).get("height") or 270)
    fx = float((depth_info or {}).get("fx") or (w / (2.0 * math.tan(math.radians(fov_obs / 2.0)))))
    fy = float((depth_info or {}).get("fy") or fx)
    cx = float((depth_info or {}).get("cx") or (w * 0.5))
    cy = float((depth_info or {}).get("cy") or (h * 0.5))
    depth_scale_m = float((depth_info or {}).get("depth_scale_m") or 0.0001)

    projected_tcp_norm1000 = project_base_point_to_norm1000(p_active_tcp, T_bc_obs, w, h, fx, fy, cx, cy)
    tip_pixel_err_norm1000: float | None = None
    if fingertip_norm1000 is not None and projected_tcp_norm1000 is not None:
        tip_pixel_err_norm1000 = round(
            math.hypot(
                float(fingertip_norm1000[0]) - float(projected_tcp_norm1000[0]),
                float(fingertip_norm1000[1]) - float(projected_tcp_norm1000[1]),
            ),
            1,
        )

    d405_target_cam = None
    d405_target_base = None
    d405_tip_cam = None
    d405_tip_base = None
    d405_rel_delta_base = None
    d405_abs_delta_base = None
    tip_fk_residual_mm = None
    tgt_stat = None
    tip_stat = None
    z_tgt_val = None

    if depth_u16 is not None:
        z_tgt, tgt_stat = sample_d405_depth_m(depth_u16, target_norm1000, depth_scale_m=depth_scale_m, prefer_front_pct=35.0)
        if z_tgt is not None:
            z_tgt_val = float(z_tgt)
            p_tgt_surf_cam = backproject_norm1000_to_cam(target_norm1000, z_tgt, w, h, fx, fy, cx, cy)
            ray_dir_cam = p_tgt_surf_cam / max(float(np.linalg.norm(p_tgt_surf_cam)), 1e-6)
            d405_target_cam = p_tgt_surf_cam + float(np.clip(surface_to_center_m, 0.0, 0.05)) * ray_dir_cam
            d405_target_base = (T_bc_obs @ np.append(d405_target_cam, 1.0))[:3]
            d405_abs_delta_base = d405_target_base - p_active_tcp

        if fingertip_norm1000 is not None:
            z_tip, tip_stat = sample_d405_depth_m(depth_u16, fingertip_norm1000, depth_scale_m=depth_scale_m, prefer_front_pct=25.0)
            if z_tip is not None:
                d405_tip_cam = backproject_norm1000_to_cam(fingertip_norm1000, z_tip, w, h, fx, fy, cx, cy)
                d405_tip_base = (T_bc_obs @ np.append(d405_tip_cam, 1.0))[:3]
                tip_fk_residual_mm = round(float(np.linalg.norm(d405_tip_base - p_active_tcp)) * 1000.0, 1)
                if d405_target_cam is not None:
                    dp_cam = d405_target_cam - d405_tip_cam
                    d405_rel_delta_base = T_bc_obs[:3, :3] @ dp_cam

    # Dual-wrist close-range wide-baseline triangulation (when active wrist pixel is also given)
    tri_target_base = None
    tri_delta_base = None
    tri_sep_mm = None
    tri_baseline_m = round(float(np.linalg.norm(T_bc_obs[:3, 3] - T_bc_act[:3, 3])), 4)
    if active_target_norm1000 is not None:
        fx_o = float(w) / (2.0 * math.tan(math.radians(fov_obs / 2.0)))
        ray_o_cam = backproject_norm1000_to_cam(target_norm1000, 1.0, w, h, fx_o, fx_o, w * 0.5, h * 0.5)
        d_o_base = T_bc_obs[:3, :3] @ (ray_o_cam / max(float(np.linalg.norm(ray_o_cam)), 1e-9))

        fx_a = float(w) / (2.0 * math.tan(math.radians(fov_act / 2.0)))
        ray_a_cam = backproject_norm1000_to_cam(active_target_norm1000, 1.0, w, h, fx_a, fx_a, w * 0.5, h * 0.5)
        d_a_base = T_bc_act[:3, :3] @ (ray_a_cam / max(float(np.linalg.norm(ray_a_cam)), 1e-9))

        mid, sep_m, _, _ = triangulate_two_rays(T_bc_obs[:3, 3], d_o_base, T_bc_act[:3, 3], d_a_base)
        if mid is not None and sep_m <= 0.08:
            tri_target_base = mid
            tri_sep_mm = round(sep_m * 1000.0, 1)
            tri_delta_base = tri_target_base - p_active_tcp

    arb = arbitrate_observer_candidates(
        p_active_tcp=p_active_tcp,
        d405_rel_delta_base=d405_rel_delta_base,
        d405_abs_delta_base=d405_abs_delta_base,
        d405_target_base=d405_target_base,
        tip_fk_residual_mm=tip_fk_residual_mm,
        tip_mad_mm=(tip_stat or {}).get("mad_mm"),
        tip_pixel_err_norm1000=tip_pixel_err_norm1000,
        tri_delta_base=tri_delta_base,
        tri_target_base=tri_target_base,
        tri_sep_mm=tri_sep_mm,
    )
    method = arb["method"]
    chosen_delta = arb["chosen_delta"]
    chosen_target = arb["chosen_target"]

    if chosen_delta is None or chosen_target is None:
        fail_out = {
            "ok": False,
            "mode": "observer_side",
            "error": "wrist_measurement_unavailable",
            "depth_error": depth_err,
            "target_depth_stat": tgt_stat,
            "fingertip_depth_stat": tip_stat,
            "d405_tip_vs_fk_residual_mm": tip_fk_residual_mm,
            "projected_tcp_norm1000": projected_tcp_norm1000,
            "rejected_candidates": arb["rejected_candidates"],
            "observer_arm": observer_arm,
            "active_arm": active_arm,
            "suggestion": "请确认目标与主手指尖位于副手 D405 0.07~0.60m 视野内，或改用操作手 mode='active_self' 测距。",
        }
        append_probe_jsonl("x2_wrist_measure_probe.jsonl", fail_out)
        return fail_out

    raw_norm = float(np.linalg.norm(chosen_delta))
    clamped_delta = chosen_delta.copy()
    was_clamped = False
    if raw_norm > max_delta_m:
        clamped_delta = chosen_delta * (max_delta_m / raw_norm)
        was_clamped = True

    axis_info = describe_observer_camera_axes(T_bc_obs, chosen_target, img_w=w, fov_deg_h=fov_obs)
    head_vs_wrist_mm = _compute_head_vs_wrist_diff_mm(head_anchor, chosen_target)
    intercept_prefix = f"【{arb['tip_intercept_msg']}】" if arb.get("tip_intercept_msg") else ""
    eff_conf = arb["confidence"]
    ext_warn = None
    uncal_obs_prefix = ""
    if not w_cal:
        ext_warn = "wrist_d405_uncalibrated_nominal_mount"
        eff_conf = (
            "medium_uncalibrated_extrinsics"
            if method == "d405_same_frame_relative_depth"
            else "low_uncalibrated_extrinsics"
        )
        uncal_obs_prefix = (
            "⚠【副手腕部 D405 外参未标定(calibrated=false)】其世界系投影 target_base_m / delta_base 可能存在 5~9 cm 姿态偏差，"
            "请仅作参考，优先结合副手侧视真实画面、头部表面点与物体表观尺寸由你自主定夺最终质心包络位移！"
        )
    merged_conflict = arb["conflict_warning"] or ext_warn
    out = {
        "ok": True,
        "mode": "observer_side",
        "method": method,
        "confidence": eff_conf,
        "extrinsics_warning": ext_warn,
        "observer_arm": observer_arm,
        "active_arm": active_arm,
        "wrist_extrinsics_calibrated": w_cal,
        "active_tcp_base_m": [round(float(v), 4) for v in p_active_tcp],
        "target_base_m": [round(float(v), 4) for v in chosen_target],
        "recommended_delta_base_m": [round(float(v), 4) for v in clamped_delta],
        "active_d405_delta_base_m": None,
        "raw_delta_norm_mm": round(raw_norm * 1000.0, 1),
        "clamped": was_clamped,
        "d405_depth_available": depth_u16 is not None,
        "d405_depth_scale_m": depth_scale_m,
        "d405_surface_z_m": round(z_tgt_val, 4) if z_tgt_val is not None else None,
        "d405_target_stat": tgt_stat,
        "d405_fingertip_stat": tip_stat,
        "d405_tip_vs_fk_residual_mm": tip_fk_residual_mm,
        "projected_tcp_norm1000": projected_tcp_norm1000,
        "tip_pixel_err_norm1000": tip_pixel_err_norm1000,
        "d405_rel_delta_base_m": [round(float(v), 4) for v in d405_rel_delta_base] if d405_rel_delta_base is not None else None,
        "d405_abs_delta_base_m": [round(float(v), 4) for v in d405_abs_delta_base] if d405_abs_delta_base is not None else None,
        "rel_vs_abs_diff_mm": arb["rel_vs_abs_diff_mm"],
        "dual_wrist_baseline_m": tri_baseline_m,
        "dual_wrist_triangulation_residual_mm": tri_sep_mm,
        "dual_wrist_delta_base_m": [round(float(v), 4) for v in tri_delta_base] if tri_delta_base is not None else None,
        "rejected_candidates": arb["rejected_candidates"],
        "conflict_warning": merged_conflict,
        "head_anchor_base_m": [round(float(v), 4) for v in head_anchor] if head_anchor else None,
        "head_anchor_vs_wrist_target_diff_mm": head_vs_wrist_mm,
        "image_axis_mapping": axis_info,
        "note": (
            f"{uncal_obs_prefix}{intercept_prefix}通过 {method}（置信度 {eff_conf}）估算 {active_arm} 夹爪到目标 3D 差值："
            f"delta_base={[round(float(v), 4) for v in clamped_delta]} m（总距 {raw_norm * 1000:.1f} mm）。"
            f"请结合双视角真实手指位置与物体质心偏置，由你自主定夺最终 delta_base 并调用 x2_arm_reach_pose(arm='{active_arm}', delta_base=..., claw=1.0) 包住目标后再 close_lift。"
        ),
    }
    probe_file = append_probe_jsonl("x2_wrist_measure_probe.jsonl", out)
    if probe_file:
        out["probe_log_file"] = probe_file
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--mode", choices=["active_self", "observer_side"], default=None)
    ap.add_argument("--active-arm", choices=["left", "right"], default=None)
    ap.add_argument("--observer-arm", choices=["left", "right"], default=None)
    ap.add_argument("--target-norm1000", nargs=2, type=float, required=True)
    ap.add_argument("--fingertip-norm1000", nargs=2, type=float, default=None)
    ap.add_argument("--active-target-norm1000", nargs=2, type=float, default=None)
    ap.add_argument("--surface-to-center-m", type=float, default=0.025)
    ap.add_argument("--head-anchor-base", nargs=3, type=float, default=None)
    args = ap.parse_args()
    cfg = load_yaml_config(args.config)
    if args.control_core_url:
        cfg["control_core"]["base_url"] = args.control_core_url
    try:
        res = measure_wrist_gap(
            cfg=cfg,
            mode=args.mode,
            active_arm=args.active_arm,
            observer_arm=args.observer_arm,
            target_norm1000=args.target_norm1000,
            fingertip_norm1000=args.fingertip_norm1000,
            active_target_norm1000=args.active_target_norm1000,
            surface_to_center_m=args.surface_to_center_m,
            head_anchor_base_m=args.head_anchor_base,
        )
        print(json.dumps(res, ensure_ascii=False))
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        sys.exit(0)

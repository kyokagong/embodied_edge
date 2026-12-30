#!/usr/bin/env python3
"""Eye-in-hand wrist D405 visual fine alignment at pre-grasp for Lingxi X2.

Uses calibrated (or verified nominal) wrist_d405_extrinsics.yaml to estimate small
lateral/vertical target centering offsets in wrist_{left,right}_rgb right before
final grasp descent, strictly safety-bounded so low-confidence frames never disturb
the collision-free head-localized trajectory.
"""
from __future__ import annotations

import math
import numpy as np

from common import ARM_JOINT_NAMES, ControlCoreHttp, extract_body_q_map, load_calibration_yaml
from execute_control import extract_current_arm_pos
from kinematics import build_x2_kinematics, make_transform


def _detect_foreground_centroid_in_grasp_roi(img_bgr: np.ndarray, aim_uv: tuple[float, float]) -> tuple[tuple[float, float] | None, float, str]:
    """Segment the most prominent foreground object in the upper-center gripper mouth ROI.
    Verified on live X2 wrist D405: OmniPicker body & fingers occupy the BOTTOM (y > 0.58),
    while the open grasp mouth & target object appear in the UPPER-CENTER region (y in [0.06, 0.58]).
    """
    import cv2

    h, w = img_bgr.shape[:2]
    y1, y2 = int(h * 0.06), int(h * 0.58)
    x1, x2 = int(w * 0.14), int(w * 0.86)
    roi = img_bgr[y1:y2, x1:x2]
    if roi.size == 0:
        return None, 0.0, "empty_roi"

    lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
    # Estimate background color from top/left/right border strips of upper ROI (avoiding bottom fingers)
    bh, bw = roi.shape[:2]
    border_pixels = np.concatenate(
        [
            lab[:, : max(4, bw // 10), :].reshape(-1, 3),
            lab[:, -max(4, bw // 10) :, :].reshape(-1, 3),
            lab[: max(4, bh // 10), :, :].reshape(-1, 3),
        ],
        axis=0,
    )
    bg_med = np.median(border_pixels, axis=0)
    # Emphasize chroma (a, b) + luminance contrast (water bottle cap/label/reflection pops against brown box)
    diff = lab - bg_med.reshape(1, 1, 3)
    dist = np.sqrt(0.45 * diff[:, :, 0] ** 2 + 1.4 * diff[:, :, 1] ** 2 + 1.4 * diff[:, :, 2] ** 2)

    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    edge = cv2.GaussianBlur(np.hypot(gx, gy), (9, 9), 0)
    edge_norm = edge / max(1.0, float(np.percentile(edge, 98))) * 22.0

    score_map = dist + 0.55 * edge_norm
    thr = max(18.0, float(np.percentile(score_map, 84)))
    mask = (score_map >= thr).astype(np.uint8) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None, 0.0, "no_foreground_contour"

    aim_roi_x = aim_uv[0] - x1
    aim_roi_y = aim_uv[1] - y1
    roi_area = float(bh * bw)
    best = None
    best_rank = -1.0

    for c in cnts:
        area = float(cv2.contourArea(c))
        area_frac = area / max(1.0, roi_area)
        if area_frac < 0.015 or area_frac > 0.65:
            continue
        M = cv2.moments(c)
        if M["m00"] <= 1e-3:
            continue
        cx_r = float(M["m10"] / M["m00"])
        cy_r = float(M["m01"] / M["m00"])
        d_aim = math.hypot(cx_r - aim_roi_x, cy_r - aim_roi_y) / max(1.0, math.hypot(bw, bh))
        # Compute mean contrast inside contour
        c_mask = np.zeros((bh, bw), dtype=np.uint8)
        cv2.drawContours(c_mask, [c], -1, 255, -1)
        mean_score = float(score_map[c_mask > 0].mean())
        rank = mean_score * math.exp(-2.8 * d_aim) * min(1.0, area_frac / 0.05)
        if rank > best_rank:
            best_rank = rank
            best = (x1 + cx_r, y1 + cy_r, mean_score, area_frac, d_aim)

    if best is None:
        return None, 0.0, "no_compact_foreground_blob"

    u_det, v_det, mean_score, area_frac, d_aim = best
    conf = float(np.clip((mean_score - 14.0) / 30.0, 0.0, 0.92) * math.exp(-1.5 * d_aim))
    return (u_det, v_det), round(conf, 3), f"foreground_blob(area={area_frac:.3f},score={mean_score:.1f})"


def estimate_wrist_alignment(
    cfg: dict,
    cc: ControlCoreHttp,
    arm: str,
    tel: dict,
    target_desc: str | None = None,
) -> dict:
    """Capture wrist_{arm}_rgb at pre-grasp and estimate a bounded base_link fine alignment delta."""
    ws_cfg = cfg.get("wrist_servo") or {}
    if not ws_cfg.get("enabled", True):
        return {"enabled": False, "applied": False, "reason": "disabled_in_config"}

    wcam = f"wrist_{arm}_rgb"
    wcal, _ = load_calibration_yaml("wrist_d405_extrinsics.yaml")
    is_calibrated = bool(wcal.get("calibrated", False))
    if ws_cfg.get("require_calibrated", True) and not is_calibrated:
        return {
            "enabled": True,
            "applied": False,
            "camera": wcam,
            "calibrated": False,
            "reason": "wrist_extrinsics_uncalibrated",
        }

    import cv2

    try:
        raw, _ = cc.get_bytes(f"/v1/x2/vision/{wcam}/frame.jpg")
        img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return {"enabled": True, "applied": False, "camera": wcam, "calibrated": is_calibrated, "reason": "decode_failed"}
    except Exception as exc:
        return {"enabled": True, "applied": False, "camera": wcam, "calibrated": is_calibrated, "reason": f"capture_failed:{exc}"}

    h, w = img.shape[:2]
    arm_cal = wcal.get(arm) or {}
    aim_norm = arm_cal.get("aim_uv_norm") or [0.50, 0.45]
    aim_u = float(aim_norm[0]) * float(w)
    aim_v = float(aim_norm[1]) * float(h)
    fov_h = float(arm_cal.get("fov_deg_h") or 84.0)
    fx = float(w) / (2.0 * math.tan(math.radians(fov_h / 2.0)))

    # 1) Check fiducial marker first if target explicitly references tag/marker
    det_uv = None
    conf = 0.0
    method = "none"
    td_low = (target_desc or "").lower()
    if any(k in td_low for k in ("tag", "apriltag", "aruco", "marker", "标定", "二维码")):
        try:
            from calibrate_hand_eye import detect_markers

            ms = detect_markers(img)
            if ms:
                det_uv = (float(ms[0]["center_px"][0]), float(ms[0]["center_px"][1]))
                conf = 0.96
                method = f"fiducial_{ms[0]['dict']}_id{ms[0]['id']}"
        except Exception:
            pass

    # 2) General foreground object centering in gripper mouth ROI
    if det_uv is None:
        det_uv, conf, method = _detect_foreground_centroid_in_grasp_roi(img, (aim_u, aim_v))

    min_conf = float(ws_cfg.get("min_confidence", 0.55))
    max_shift = float(ws_cfg.get("max_shift_m", 0.035))
    min_apply = float(ws_cfg.get("min_apply_m", 0.006))
    standoff_m = float(ws_cfg.get("standoff_m", 0.11))

    if det_uv is None or conf < min_conf:
        return {
            "enabled": True,
            "applied": False,
            "camera": wcam,
            "calibrated": bool(wcal.get("calibrated", False)),
            "method": method,
            "confidence": conf,
            "aim_px": [round(aim_u, 1), round(aim_v, 1)],
            "detected_px": [round(det_uv[0], 1), round(det_uv[1], 1)] if det_uv else None,
            "reason": "below_min_confidence",
        }

    du = det_uv[0] - aim_u
    dv = det_uv[1] - aim_v
    # Convert pixel offset at pre-grasp standoff to camera-frame displacement [dx_cam, dy_cam, 0]
    d_cam = np.array([(du / fx) * standoff_m, (dv / fx) * standoff_m, 0.0], dtype=np.float64)

    # Transform camera-frame offset into base_link via T_base_wrist @ T_wrist_cam
    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    wrist_frame = cfg["kinematics"].get(f"{arm}_wrist_frame", f"{arm}_wrist_roll_link")
    q14 = extract_current_arm_pos(tel)
    q_map = extract_body_q_map(tel)
    q_map.update(dict(zip(ARM_JOINT_NAMES, q14)))
    T_bw = kin.fk(base_frame, wrist_frame, q_map)
    T_wc = make_transform(
        arm_cal.get("translation_m", [0.045, 0.0, -0.055]),
        arm_cal.get("rpy_rad", [math.pi, 0.0, -math.pi / 2.0]),
    )
    R_bc = (T_bw @ T_wc)[:3, :3]
    delta_base = R_bc @ d_cam
    # Keep correction strictly bounded per axis
    delta_base = np.clip(delta_base, -max_shift, max_shift)
    norm_m = float(np.linalg.norm(delta_base))

    if norm_m < min_apply:
        return {
            "enabled": True,
            "applied": False,
            "camera": wcam,
            "calibrated": bool(wcal.get("calibrated", False)),
            "method": method,
            "confidence": conf,
            "pixel_offset": [round(du, 1), round(dv, 1)],
            "delta_base_m": [round(float(x), 4) for x in delta_base],
            "reason": "already_centered",
        }

    return {
        "enabled": True,
        "applied": True,
        "camera": wcam,
        "calibrated": bool(wcal.get("calibrated", False)),
        "method": method,
        "confidence": conf,
        "aim_px": [round(aim_u, 1), round(aim_v, 1)],
        "detected_px": [round(det_uv[0], 1), round(det_uv[1], 1)],
        "pixel_offset": [round(du, 1), round(dv, 1)],
        "delta_base_m": [round(float(x), 4) for x in delta_base],
        "delta_norm_m": round(norm_m, 4),
    }

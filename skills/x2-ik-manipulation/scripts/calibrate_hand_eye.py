#!/usr/bin/env python3
"""Dynamic fiducial-marker hand-eye and cross-camera calibration for Lingxi X2.

Features:
- Auto-detects AprilTag / ArUco dictionary & ID directly from live camera frames.
- Dynamically estimates physical marker side length (tag_size_m) from factory-calibrated
  fisheye stereo triangulation + RGB-D plane fit (no hardcoded marker size needed across scenes;
  optional --tag-size-mm override still supported).
- Modes:
    * inspect         : Read-only scan across all cameras, dynamic tag size & cross-camera error (mm).
    * align_head      : Zero-motion cross-camera alignment (aligns front_center & rgbd_head_front
                        to factory stereo 3D tag center) and persists head_cameras_extrinsics.yaml.
    * touch_hand_eye  : Records (FK(q_fb), head_cam_tag_3d) touch sample(s) and solves 3D translation
                        (N=1..2) or full 6-DOF Kabsch rigid hand-eye transform (N>=3).
    * wrist_eye_in_hand: Records (T_base_wrist(q_fb), solvePnP(wrist_rgb)) samples and solves
                        cv2.calibrateHandEye -> persists wrist_d405_extrinsics.yaml.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

from common import (
    ARM_JOINT_NAMES,
    ControlCoreHttp,
    calibration_persist_dir,
    extract_body_q_map,
    load_calibration_yaml,
    load_yaml_config,
    save_calibration_yaml,
)
from execute_control import execute_sequence, extract_current_arm_pos
from kinematics import build_x2_kinematics, make_transform
from vision_locate import (
    _project_point_fisheye,
    _project_point_pinhole,
    load_extrinsics_meta,
    load_head_camera_correction,
    load_head_camera_extrinsic_spec,
)

MARKER_DICTS = [
    "DICT_APRILTAG_36h11",
    "DICT_APRILTAG_25h9",
    "DICT_APRILTAG_16h5",
    "DICT_4X4_50",
    "DICT_4X4_250",
    "DICT_5X5_100",
    "DICT_6X6_250",
    "DICT_ARUCO_ORIGINAL",
]


def _rot_to_rpy(R: np.ndarray) -> list[float]:
    sy = math.sqrt(float(R[0, 0] ** 2 + R[1, 0] ** 2))
    if sy > 1e-6:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        pitch = math.atan2(float(-R[2, 0]), sy)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(float(-R[1, 2]), float(R[1, 1]))
        pitch = math.atan2(float(-R[2, 0]), sy)
        yaw = 0.0
    return [round(roll, 6), round(pitch, 6), round(yaw, 6)]


def _kabsch_rigid(src_pts: np.ndarray, dst_pts: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Solve R, t minimizing ||R @ src_i + t - dst_i||^2 (N x 3 arrays)."""
    c_src = src_pts.mean(axis=0)
    c_dst = dst_pts.mean(axis=0)
    H = (src_pts - c_src).T @ (dst_pts - c_dst)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    t = c_dst - R @ c_src
    pred = (src_pts @ R.T) + t
    rms = float(np.sqrt(np.mean(np.sum((pred - dst_pts) ** 2, axis=1))))
    return R, t, rms


def detect_markers(img_bgr: np.ndarray, preferred_dict: str | None = None) -> list[dict]:
    """Auto-detect ArUco/AprilTag markers with sub-pixel corner refinement."""
    import cv2

    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    search_dicts = [preferred_dict] + [d for d in MARKER_DICTS if d != preferred_dict] if preferred_dict else list(MARKER_DICTS)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)

    for dname in search_dicts:
        if not dname or not hasattr(cv2.aruco, dname):
            continue
        ad = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dname))
        if hasattr(cv2.aruco, "ArucoDetector"):
            params = cv2.aruco.DetectorParameters()
            corners, ids, _ = cv2.aruco.ArucoDetector(ad, params).detectMarkers(gray)
        else:
            params = cv2.aruco.DetectorParameters_create()
            corners, ids, _ = cv2.aruco.detectMarkers(gray, ad, parameters=params)
        if ids is None or len(ids) == 0:
            continue
        out = []
        for c_raw, mid in zip(corners, ids.flatten()):
            pts = c_raw.reshape(4, 2).astype(np.float32)
            try:
                pts = cv2.cornerSubPix(gray, pts.reshape(-1, 1, 2), (5, 5), (-1, -1), criteria).reshape(4, 2)
            except Exception:
                pass
            side_px = float(np.mean([np.linalg.norm(pts[(i + 1) % 4] - pts[i]) for i in range(4)]))
            out.append(
                {
                    "dict": dname,
                    "id": int(mid),
                    "corners": pts.astype(np.float64),
                    "px_side": round(side_px, 2),
                    "center_px": [round(float(pts[:, 0].mean()), 2), round(float(pts[:, 1].mean()), 2)],
                }
            )
        out.sort(key=lambda m: m["px_side"], reverse=True)
        return out
    return []


def _triangulate_stereo_corners(
    corners_l: np.ndarray,
    corners_r: np.ndarray,
    info_sl: dict,
    info_sr: dict,
    baseline_m: float,
    img_sl_shape: tuple[int, int],
    img_sr_shape: tuple[int, int],
) -> tuple[np.ndarray | None, float | None]:
    """Triangulate 4 marker corners in raw stereo_head_front optical coordinates."""
    import cv2

    K_L = np.asarray(info_sl["k"], dtype=np.float64).reshape(3, 3)
    D_L = np.asarray(info_sl["d"][:4], dtype=np.float64).reshape(4, 1)
    R_L = np.asarray(info_sl["r"], dtype=np.float64).reshape(3, 3)
    P_L = np.asarray(info_sl["p"], dtype=np.float64).reshape(3, 4)

    K_R = np.asarray(info_sr["k"], dtype=np.float64).reshape(3, 3)
    D_R = np.asarray(info_sr["d"][:4], dtype=np.float64).reshape(4, 1)
    R_R = np.asarray(info_sr["r"], dtype=np.float64).reshape(3, 3)
    P_R = np.asarray(info_sr["p"], dtype=np.float64).reshape(3, 4)

    sxl = float(info_sl["width"]) / max(1.0, float(img_sl_shape[1]))
    syl = float(info_sl["height"]) / max(1.0, float(img_sl_shape[0]))
    sxr = float(info_sr["width"]) / max(1.0, float(img_sr_shape[1]))
    syr = float(info_sr["height"]) / max(1.0, float(img_sr_shape[0]))

    pts_l = np.stack([corners_l[:, 0] * sxl, corners_l[:, 1] * syl], axis=1).reshape(4, 1, 2)
    pts_r = np.stack([corners_r[:, 0] * sxr, corners_r[:, 1] * syr], axis=1).reshape(4, 1, 2)

    rect_l = cv2.fisheye.undistortPoints(pts_l, K_L, D_L, R=R_L, P=P_L).reshape(4, 2)
    rect_r = cv2.fisheye.undistortPoints(pts_r, K_R, D_R, R=R_R, P=P_R).reshape(4, 2)

    fx = float(P_L[0, 0])
    fy = float(P_L[1, 1])
    cx = float(P_L[0, 2])
    cy = float(P_L[1, 2])

    pts_3d_sl = []
    for i in range(4):
        disp = float(rect_l[i, 0] - rect_r[i, 0])
        if disp <= 1.5:
            return None, None
        z = fx * baseline_m / disp
        if z < 0.15 or z > 3.0:
            return None, None
        x = (float(rect_l[i, 0]) - cx) * z / fx
        y = (float(rect_l[i, 1]) - cy) * z / fy
        p_rect = np.array([x, y, z], dtype=np.float64)
        p_raw_sl = R_L.T @ p_rect
        pts_3d_sl.append(p_raw_sl)

    pts_arr = np.asarray(pts_3d_sl, dtype=np.float64)
    edges = [float(np.linalg.norm(pts_arr[(i + 1) % 4] - pts_arr[i])) for i in range(4)]
    mean_edge = float(np.mean(edges))
    if mean_edge < 0.015 or mean_edge > 0.50:
        return None, None
    return pts_arr, mean_edge


def _rgbd_marker_3d(
    corners_rgb: np.ndarray,
    rgb_shape: tuple[int, int],
    depth_mm: np.ndarray,
    depth_info: dict,
) -> tuple[np.ndarray | None, float | None]:
    """Fit a robust 3D plane inside the detected marker on RGB-D depth and intersect the 4 corner rays."""
    import cv2

    dh, dw = depth_mm.shape[:2]
    rh, rw = rgb_shape
    sx = dw / max(1.0, float(rw))
    sy = dh / max(1.0, float(rh))
    c_dep = np.stack([corners_rgb[:, 0] * sx, corners_rgb[:, 1] * sy], axis=1)

    fx, fy = float(depth_info["fx"]), float(depth_info["fy"])
    cx, cy = float(depth_info["cx"]), float(depth_info["cy"])

    # Create interior mask of the marker polygon (shrunk slightly to avoid border depth jumps)
    center = c_dep.mean(axis=0)
    shrunk = center + 0.80 * (c_dep - center)
    mask = np.zeros((dh, dw), dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.round(shrunk).astype(np.int32), 255)
    vs, us = np.where((mask > 0) & (depth_mm > 180) & (depth_mm < 2500))
    if us.size < 25:
        return None, None

    zs = depth_mm[vs, us].astype(np.float64) / 1000.0
    z_med = float(np.median(zs))
    inliers = np.abs(zs - z_med) < 0.05
    if int(np.sum(inliers)) < 20:
        return None, None
    us_i, vs_i, zs_i = us[inliers].astype(np.float64), vs[inliers].astype(np.float64), zs[inliers]
    xs_i = (us_i - cx) * zs_i / fx
    ys_i = (vs_i - cy) * zs_i / fy
    pts = np.stack([xs_i, ys_i, zs_i], axis=1)

    # SVD plane fit: n . (p - p0) = 0
    p0 = pts.mean(axis=0)
    _, _, Vt = np.linalg.svd(pts - p0, full_matrices=False)
    n = Vt[-1]
    if np.dot(n, p0) > 0:
        n = -n

    corners_3d = []
    for u_c, v_c in c_dep:
        ray = np.array([(u_c - cx) / fx, (v_c - cy) / fy, 1.0], dtype=np.float64)
        denom = float(np.dot(n, ray))
        if abs(denom) < 1e-6:
            return None, None
        t = float(np.dot(n, p0)) / denom
        if t < 0.15 or t > 2.5:
            return None, None
        corners_3d.append(t * ray)

    arr = np.asarray(corners_3d, dtype=np.float64)
    edges = [float(np.linalg.norm(arr[(i + 1) % 4] - arr[i])) for i in range(4)]
    mean_edge = float(np.mean(edges))
    if mean_edge < 0.015 or mean_edge > 0.50:
        return None, None
    return arr, mean_edge


def _solve_pnp_marker(
    corners_px: np.ndarray,
    tag_size_m: float,
    K: np.ndarray,
    D: np.ndarray,
    fisheye: bool = False,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Return (R_cam_tag, t_cam_tag) for a square marker centered at origin."""
    import cv2

    s = float(tag_size_m) / 2.0
    obj_pts = np.array(
        [[-s, s, 0.0], [s, s, 0.0], [s, -s, 0.0], [-s, -s, 0.0]],
        dtype=np.float64,
    )
    if fisheye:
        und = cv2.fisheye.undistortPoints(corners_px.reshape(4, 1, 2), K, D[:4].reshape(4, 1), P=K).reshape(4, 2)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, und, K, np.zeros((4, 1)), flags=cv2.SOLVEPNP_IPPE_SQUARE)
    else:
        ok, rvec, tvec = cv2.solvePnP(obj_pts, corners_px, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.reshape(3)


def _capture_head_observations(
    cc: ControlCoreHttp,
    cfg: dict,
    kin,
    head_q: dict[str, float],
    tag_size_override_m: float | None = None,
    preferred_dict: str | None = None,
    target_id: int | None = None,
) -> dict:
    """Capture live head camera frames, auto-detect marker, dynamically estimate tag_size_m,
    and compute nominal & calibrated 3D marker centers in base_link for every seeing camera."""
    import cv2

    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    hinfo_resp = cc.get_json("/v1/x2/vision/head_cameras/info")
    hinfos = hinfo_resp.get("cameras") or {}
    baseline_m = float(hinfo_resp.get("stereo_baseline_m") or 0.0582)

    frames: dict[str, np.ndarray] = {}
    dets: dict[str, dict] = {}
    chosen_dict = preferred_dict
    chosen_id = target_id

    for cam in ("front_center", "stereo_left", "stereo_right", "rgbd_rgb"):
        try:
            raw, _ = cc.get_bytes(f"/v1/x2/vision/{cam}/frame.jpg")
            img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            frames[cam] = img
            ms = detect_markers(img, preferred_dict=chosen_dict)
            if chosen_id is not None:
                ms = [m for m in ms if m["id"] == chosen_id]
            if ms:
                dets[cam] = ms[0]
                if chosen_dict is None:
                    chosen_dict = ms[0]["dict"]
                if chosen_id is None:
                    chosen_id = ms[0]["id"]
        except Exception:
            continue

    if not dets:
        raise RuntimeError("no_fiducial_marker_detected_in_head_cameras")

    # 1) Stereo 4-corner triangulation (independent of tag_size_m!)
    stereo_corners_cam = None
    tag_size_stereo_m = None
    if "stereo_left" in dets and "stereo_right" in dets and "stereo_left" in hinfos and "stereo_right" in hinfos:
        stereo_corners_cam, tag_size_stereo_m = _triangulate_stereo_corners(
            dets["stereo_left"]["corners"],
            dets["stereo_right"]["corners"],
            hinfos["stereo_left"],
            hinfos["stereo_right"],
            baseline_m,
            frames["stereo_left"].shape[:2],
            frames["stereo_right"].shape[:2],
        )

    # 2) RGB-D 4-corner plane intersection (independent of tag_size_m!)
    rgbd_corners_cam = None
    tag_size_rgbd_m = None
    if "rgbd_rgb" in dets:
        try:
            dep_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_depth/raw")
            dep_info = cc.get_json("/v1/x2/vision/rgbd_depth/info")
            depth_mm = cv2.imdecode(np.frombuffer(dep_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
            if depth_mm is not None and dep_info.get("fx"):
                rgbd_corners_cam, tag_size_rgbd_m = _rgbd_marker_3d(
                    dets["rgbd_rgb"]["corners"],
                    frames["rgbd_rgb"].shape[:2],
                    depth_mm,
                    dep_info,
                )
        except Exception:
            pass

    # 3) Dynamically determine physical tag_size_m
    if tag_size_override_m is not None:
        tag_size_m = float(tag_size_override_m)
        tag_size_source = "user_override"
    elif tag_size_stereo_m is not None and tag_size_rgbd_m is not None:
        rel_diff = abs(tag_size_stereo_m - tag_size_rgbd_m) / max(1e-6, tag_size_stereo_m)
        if rel_diff <= 0.15:
            tag_size_m = 0.65 * tag_size_stereo_m + 0.35 * tag_size_rgbd_m
            tag_size_source = "dynamic_stereo_rgbd_fused"
        else:
            tag_size_m = tag_size_stereo_m
            tag_size_source = "dynamic_stereo_triangulation"
    elif tag_size_stereo_m is not None:
        tag_size_m = tag_size_stereo_m
        tag_size_source = "dynamic_stereo_triangulation"
    elif tag_size_rgbd_m is not None:
        tag_size_m = tag_size_rgbd_m
        tag_size_source = "dynamic_rgbd_plane"
    else:
        raise RuntimeError("cannot_estimate_dynamic_tag_size_from_stereo_or_rgbd")

    # 4) Compute nominal and calibrated 3D marker centers in base_link for each head camera
    T_opt_rgbd, _ = load_extrinsics_meta(cfg)
    T_base_head = kin.fk(base_frame, "head_pitch_link", head_q)
    T_nom_center = kin.fk(base_frame, "rgb_head_center", head_q)
    T_nom_stereo = kin.fk(base_frame, "stereo_head_front", head_q)
    T_nom_rgbd = kin.fk(base_frame, cfg["kinematics"].get("head_camera_frame", "rgbd_head_front"), head_q) @ T_opt_rgbd

    nominal_centers: dict[str, np.ndarray] = {}
    calibrated_centers: dict[str, np.ndarray] = {}
    raw_cam_centers: dict[str, np.ndarray] = {}
    raw_cam_corners: dict[str, np.ndarray] = {}
    raw_img_shapes: dict[str, tuple[int, int]] = {}

    def apply_cal(cname: str, p_cam: np.ndarray, T_nom: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        p_nom = (T_nom @ np.append(p_cam, 1.0))[:3]
        T_spec, is_cal, frame = load_head_camera_extrinsic_spec(cname)
        if is_cal and frame == "head_pitch_link":
            p_cal = ((T_base_head @ T_spec) @ np.append(p_cam, 1.0))[:3]
        elif is_cal:
            p_cal = (T_spec @ np.append(p_nom, 1.0))[:3]
        else:
            p_cal = p_nom.copy()
        return p_nom, p_cal

    if stereo_corners_cam is not None:
        p_sl_cam = stereo_corners_cam.mean(axis=0)
        p_nom, p_cal = apply_cal("stereo_left", p_sl_cam, T_nom_stereo)
        raw_cam_centers["stereo_left"] = p_sl_cam
        raw_cam_corners["stereo_left"] = dets["stereo_left"]["corners"]
        raw_img_shapes["stereo_left"] = frames["stereo_left"].shape[:2]
        if "stereo_right" in dets:
            raw_cam_corners["stereo_right"] = dets["stereo_right"]["corners"]
            raw_img_shapes["stereo_right"] = frames["stereo_right"].shape[:2]
        nominal_centers["stereo_left"] = p_nom
        calibrated_centers["stereo_left"] = p_cal

    if rgbd_corners_cam is not None:
        p_rgbd_cam = rgbd_corners_cam.mean(axis=0)
        p_nom, p_cal = apply_cal("rgbd_head_front", p_rgbd_cam, T_nom_rgbd)
        raw_cam_centers["rgbd_head_front"] = p_rgbd_cam
        nominal_centers["rgbd_head_front"] = p_nom
        calibrated_centers["rgbd_head_front"] = p_cal

    if "front_center" in dets and "front_center" in hinfos:
        info_c = hinfos["front_center"]
        fh, fw = frames["front_center"].shape[:2]
        sx = float(info_c["width"]) / max(1.0, float(fw))
        sy = float(info_c["height"]) / max(1.0, float(fh))
        c_scaled = np.stack([dets["front_center"]["corners"][:, 0] * sx, dets["front_center"]["corners"][:, 1] * sy], axis=1)
        K_c = np.asarray(info_c["k"], dtype=np.float64).reshape(3, 3)
        D_c = np.asarray(info_c.get("d") or [0, 0, 0, 0], dtype=np.float64)
        pnp = _solve_pnp_marker(c_scaled, tag_size_m, K_c, D_c, fisheye=False)
        if pnp is not None:
            _, t_c = pnp
            p_nom, p_cal = apply_cal("front_center", t_c, T_nom_center)
            raw_cam_centers["front_center"] = t_c
            raw_cam_corners["front_center"] = dets["front_center"]["corners"]
            raw_img_shapes["front_center"] = frames["front_center"].shape[:2]
            nominal_centers["front_center"] = p_nom
            calibrated_centers["front_center"] = p_cal

    return {
        "marker_dict": chosen_dict,
        "marker_id": chosen_id,
        "tag_size_m": round(float(tag_size_m), 5),
        "tag_size_mm": round(float(tag_size_m * 1000.0), 2),
        "tag_size_source": tag_size_source,
        "tag_size_stereo_mm": round(float(tag_size_stereo_m * 1000.0), 2) if tag_size_stereo_m is not None else None,
        "tag_size_rgbd_mm": round(float(tag_size_rgbd_m * 1000.0), 2) if tag_size_rgbd_m is not None else None,
        "detected_cameras": {k: {"id": v["id"], "px_side": v["px_side"], "center_px": v["center_px"]} for k, v in dets.items()},
        "nominal_centers": nominal_centers,
        "calibrated_centers": calibrated_centers,
        "raw_cam_centers": raw_cam_centers,
        "raw_cam_corners": raw_cam_corners,
        "raw_img_shapes": raw_img_shapes,
        "hinfos": hinfos,
        "baseline_m": baseline_m,
    }


def _cross_camera_discrepancy_mm(centers: dict[str, np.ndarray]) -> dict[str, float]:
    keys = sorted(centers.keys())
    out: dict[str, float] = {}
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            a, b = keys[i], keys[j]
            out[f"{a}_vs_{b}_mm"] = round(float(np.linalg.norm(centers[a] - centers[b]) * 1000.0), 2)
    return out


def _auto_8pt_waypoints_base(arm: str) -> list[list[float]]:
    """8 collision-safe airborne 3D waypoints spanning near/far, left/right, low/high inside head-eye FoV."""
    sign = -1.0 if arm == "right" else 1.0
    return [
        [0.38, sign * 0.14, 0.42],
        [0.35, sign * 0.04, 0.44],
        [0.35, sign * 0.24, 0.44],
        [0.45, sign * 0.06, 0.48],
        [0.45, sign * 0.22, 0.48],
        [0.46, sign * 0.14, 0.38],
        [0.37, sign * 0.22, 0.35],
        [0.37, sign * 0.05, 0.35],
    ]


def _compute_reproj_stats(
    p_head_list: list[np.ndarray],
    obs_px_list: list[np.ndarray],
    img_shapes: list[tuple[int, int]],
    T_head_cam: np.ndarray,
    cam_info: dict,
    fisheye: bool,
) -> tuple[float, float, list[float]]:
    """Project FK ground-truth 3D points (in head_pitch_link) into camera pixels via solved T_head_cam."""
    T_cam_head = np.linalg.inv(T_head_cam)
    errs: list[float] = []
    for p_h, obs_uv, (ih, iw) in zip(p_head_list, obs_px_list, img_shapes):
        p_c = (T_cam_head @ np.append(p_h, 1.0))[:3]
        proj = _project_point_fisheye(p_c, cam_info) if fisheye else _project_point_pinhole(p_c, cam_info)
        if proj is None:
            errs.append(999.0)
            continue
        sx = float(cam_info["width"]) / max(1.0, float(iw))
        sy = float(cam_info["height"]) / max(1.0, float(ih))
        err = float(math.hypot(proj[0] - float(obs_uv[0]) * sx, proj[1] - float(obs_uv[1]) * sy))
        errs.append(round(err, 2))
    if not errs:
        return 999.0, 999.0, []
    arr = np.asarray(errs, dtype=np.float64)
    return round(float(np.sqrt(np.mean(arr * arr))), 2), round(float(np.max(arr)), 2), errs


def _run_auto_8pt_hand_eye(
    cc: ControlCoreHttp,
    cfg: dict,
    kin,
    arm: str,
    tag_size_override_m: float | None,
    preferred_dict: str | None,
    marker_id: int | None,
    max_vel: float,
    max_reproj_px: float,
    tag_offset_tcp_m: list[float],
    dry_run: bool,
) -> dict:
    """Method 1: Automated 8-point tag-in-gripper self-calibration.
    Moves the gripper holding an AprilTag through 8 airborne 3D poses, records exact waist+head+arm FK(q_fb),
    solves 6-DOF T_head_cam mounted on `head_pitch_link`, and only saves if reprojection RMS <= max_reproj_px.
    """
    from ik_solver import plan_reach_sequence
    from obstacle_map import CollisionBlockedError, ObstacleMap

    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    ee_frame = cfg["kinematics"].get(f"{arm}_ee_frame", f"{arm}_gripper_tcp")
    waypoints = _auto_8pt_waypoints_base(arm)
    tag_off = np.asarray(tag_offset_tcp_m, dtype=np.float64).reshape(3)

    tel0 = cc.get_json("/v1/x2/telemetry")
    q14_curr = extract_current_arm_pos(tel0)
    jmap0 = {j["name"]: j for j in tel0.get("joints", [])}
    claw_key = f"{arm}_claw_joint"
    claw_fb0 = (jmap0.get(claw_key) or {}).get("feedback")
    # Preserve current gripping pressure so the held AprilTag never drops!
    claw_hold = float(np.clip(float(claw_fb0) - 0.03, 0.0, 1.0)) if claw_fb0 is not None else 0.15

    # Build obstacle map excluding current held tag/arm so airborne calibration avoids table/walls
    obs_map = None
    if bool((cfg.get("collision_avoidance") or {}).get("enabled", True)):
        try:
            obs_map = ObstacleMap.from_live_sensors(cfg, cc, tel0, active_arm=arm, exclude_current_tcp=True)
        except Exception:
            obs_map = None

    if dry_run:
        # Zero-motion preflight: verify IK + obstacle clearance for all 8 poses and check live marker visibility
        reachable_poses = 0
        pose_checks = []
        q_sim = list(q14_curr)
        for idx, wp in enumerate(waypoints):
            try:
                plan = plan_reach_sequence(
                    cfg,
                    arm=arm,
                    point_base=wp,
                    delta_base=None,
                    q14_current=q_sim,
                    claw_target=claw_hold,
                    max_vel_override=max_vel,
                    obstacle_map=obs_map,
                )
                reachable_poses += 1
                q_sim = plan["sequence_request"]["frames"][-1]["arm_pos"]
                pose_checks.append({"idx": idx + 1, "target_base_m": wp, "ok": True, "frames": len(plan["sequence_request"]["frames"])})
            except Exception as exc:
                pose_checks.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "reason": str(exc)[:120]})

        marker_preview = None
        try:
            body_q0 = extract_body_q_map(tel0)
            m0 = _capture_head_observations(cc, cfg, kin, body_q0, tag_size_override_m, preferred_dict, marker_id)
            marker_preview = {
                "detected": True,
                "marker_dict": m0["marker_dict"],
                "marker_id": m0["marker_id"],
                "tag_size_mm": m0["tag_size_mm"],
                "tag_size_source": m0["tag_size_source"],
                "cameras": list(m0["detected_cameras"].keys()),
            }
        except Exception as exc:
            marker_preview = {"detected": False, "error": str(exc)}

        return {
            "ok": reachable_poses >= 5,
            "mode": "auto_8pt_hand_eye",
            "dry_run": True,
            "executed": False,
            "arm": arm,
            "claw_hold_value": round(claw_hold, 3),
            "reachable_poses": reachable_poses,
            "total_poses": len(waypoints),
            "max_reproj_px_gate": max_reproj_px,
            "marker_preview": marker_preview,
            "pose_checks": pose_checks,
            "note": "Dry-Run 预检完成（未执行机械运动）。确认夹爪已稳固夹住标定码后，关闭 Dry-Run 即可启动真机 8 点自动标定。",
        }

    # Live execution: verify writable before moving
    caps = cc.get_json("/v1/capabilities")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")
    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")

    collected: list[dict] = []
    pose_log: list[dict] = []
    chosen_dict = preferred_dict
    chosen_id = marker_id
    hinfos_ref = None
    baseline_ref = 0.0582
    est_tag_sizes_m: list[float] = []

    for idx, wp in enumerate(waypoints):
        tel_cur = cc.get_json("/v1/x2/telemetry")
        q_cur = extract_current_arm_pos(tel_cur)
        try:
            plan = plan_reach_sequence(
                cfg,
                arm=arm,
                point_base=wp,
                delta_base=None,
                q14_current=q_cur,
                claw_target=claw_hold,
                max_vel_override=max_vel,
                obstacle_map=obs_map,
            )
            exec_res = execute_sequence(cfg, seq_req=plan["sequence_request"], arm=arm, dry_run=False)
            if not exec_res.get("ok"):
                pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "reason": f"exec_err={exec_res.get('active_arm_max_err_rad')}"})
                continue
        except CollisionBlockedError as cbe:
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "reason": f"collision:{cbe.payload.get('colliding_link')}"})
            continue
        except Exception as exc:
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "reason": str(exc)[:120]})
            continue

        # Settle arm vibration before capturing synchronized FK(q_fb) + head images
        time.sleep(0.50)
        tel_fb = cc.get_json("/v1/x2/telemetry")
        body_q = extract_body_q_map(tel_fb)
        T_base_head = kin.fk(base_frame, "head_pitch_link", body_q)
        T_base_tcp = kin.fk(base_frame, ee_frame, body_q)
        p_marker_base = (T_base_tcp @ np.array([tag_off[0], tag_off[1], tag_off[2], 1.0], dtype=np.float64))[:3]
        p_marker_head = (np.linalg.inv(T_base_head) @ np.append(p_marker_base, 1.0))[:3]

        try:
            obs = _capture_head_observations(cc, cfg, kin, body_q, tag_size_override_m, chosen_dict, chosen_id)
        except Exception as exc:
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "reason": f"marker_not_seen:{exc}"})
            continue

        if chosen_dict is None:
            chosen_dict = obs["marker_dict"]
        if chosen_id is None:
            chosen_id = obs["marker_id"]
        if hinfos_ref is None:
            hinfos_ref = obs["hinfos"]
            baseline_ref = float(obs["baseline_m"])
        if obs.get("tag_size_m"):
            est_tag_sizes_m.append(float(obs["tag_size_m"]))

        collected.append(
            {
                "idx": idx + 1,
                "p_marker_head": p_marker_head,
                "p_marker_base": p_marker_base,
                "raw_cam_centers": obs["raw_cam_centers"],
                "raw_cam_corners": obs["raw_cam_corners"],
                "raw_img_shapes": obs["raw_img_shapes"],
                "detected_cameras": obs["detected_cameras"],
            }
        )
        pose_log.append(
            {
                "idx": idx + 1,
                "target_base_m": wp,
                "ok": True,
                "p_marker_base_m": [round(float(v), 4) for v in p_marker_base],
                "cameras": list(obs["raw_cam_centers"].keys()),
                "tag_size_mm": obs["tag_size_mm"],
            }
        )

    # Smoothly return arm to safe front holding pose (NEVER open claw so the tag does not fall!)
    try:
        tel_end = cc.get_json("/v1/x2/telemetry")
        q_end = extract_current_arm_pos(tel_end)
        home_wp = waypoints[0]
        plan_home = plan_reach_sequence(
            cfg, arm=arm, point_base=home_wp, delta_base=None, q14_current=q_end, claw_target=claw_hold, max_vel_override=max_vel, obstacle_map=obs_map
        )
        execute_sequence(cfg, seq_req=plan_home["sequence_request"], arm=arm, dry_run=False)
    except Exception:
        pass

    if len(collected) < 5 or hinfos_ref is None:
        return {
            "ok": False,
            "saved": False,
            "mode": "auto_8pt_hand_eye",
            "arm": arm,
            "error": "insufficient_valid_calibration_samples",
            "valid_samples": len(collected),
            "required_samples": 5,
            "pose_log": pose_log,
            "note": "有效持码采样点少于 5 个，未覆盖原有标定文件。请确认 AprilTag 正对头部三眼、无强反光且夹爪稳固握持。",
        }

    # Solve 6-DOF T_head_cam mounted on `head_pitch_link` for each camera via Kabsch SVD
    solved_cams: dict[str, dict] = {}
    fit_report: dict[str, dict] = {}
    gate_passed = True
    gate_failures: list[str] = []
    stationary_diag: str | None = None

    for cname, fisheye in (("stereo_left", True), ("front_center", False), ("rgbd_head_front", False)):
        c_samples = [s for s in collected if cname in s["raw_cam_centers"]]
        if len(c_samples) < 5:
            if cname in ("stereo_left", "front_center"):
                gate_passed = False
                gate_failures.append(f"{cname}:samples={len(c_samples)}<5")
            continue

        src = np.stack([s["raw_cam_centers"][cname] for s in c_samples], axis=0)
        dst = np.stack([s["p_marker_head"] for s in c_samples], axis=0)
        src_spread_mm = float(np.max(np.linalg.norm(src - src.mean(axis=0), axis=1)) * 1000.0)
        dst_spread_mm = float(np.max(np.linalg.norm(dst - dst.mean(axis=0), axis=1)) * 1000.0)
        if src_spread_mm < 25.0 and dst_spread_mm > 60.0:
            gate_passed = False
            gate_failures.append(
                f"{cname}:marker_stationary(cam_move={src_spread_mm:.1f}mm,arm_move={dst_spread_mm:.1f}mm)"
            )
            if stationary_diag is None:
                stationary_diag = (
                    f"检测到标定码几乎静止未随夹爪移动（相机观测位移仅 {src_spread_mm:.1f} mm，而机械臂移动了 {dst_spread_mm:.1f} mm）！"
                    "步骤 2 必须先将硬纸板标定码夹紧在选定手臂的夹爪指尖内，码面正对机器人头部三眼，再执行 8 点自动标定。"
                )
        R, t, rms_3d_m = _kabsch_rigid(src, dst)
        T_head_cam = np.eye(4, dtype=np.float64)
        T_head_cam[:3, :3] = R
        T_head_cam[:3, 3] = t
        rms_3d_mm = round(rms_3d_m * 1000.0, 2)

        reproj_rms_px = None
        reproj_max_px = None
        reproj_per_pt = []
        if cname in hinfos_ref:
            p_h_list = [s["p_marker_head"] for s in c_samples if cname in s["raw_cam_corners"]]
            obs_uv_list = [s["raw_cam_corners"][cname].mean(axis=0) for s in c_samples if cname in s["raw_cam_corners"]]
            shapes_list = [s["raw_img_shapes"][cname] for s in c_samples if cname in s["raw_cam_corners"]]
            if p_h_list:
                reproj_rms_px, reproj_max_px, reproj_per_pt = _compute_reproj_stats(
                    p_h_list, obs_uv_list, shapes_list, T_head_cam, hinfos_ref[cname], fisheye=fisheye
                )

        # Also cross-verify stereo_right reprojection using solved T_head_sl @ T_sl_sr
        sr_reproj_rms = None
        if cname == "stereo_left" and "stereo_right" in hinfos_ref:
            info_sl = hinfos_ref["stereo_left"]
            info_sr = hinfos_ref["stereo_right"]
            R_L = np.asarray(info_sl["r"], dtype=np.float64).reshape(3, 3)
            R_R = np.asarray(info_sr["r"], dtype=np.float64).reshape(3, 3)
            T_sl_sr = np.eye(4, dtype=np.float64)
            T_sl_sr[:3, :3] = R_L.T @ R_R
            T_sl_sr[:3, 3] = R_L.T @ np.array([baseline_ref, 0.0, 0.0], dtype=np.float64)
            T_head_sr = T_head_cam @ T_sl_sr
            sr_samples = [s for s in c_samples if "stereo_right" in s["raw_cam_corners"]]
            if sr_samples:
                sr_reproj_rms, _, _ = _compute_reproj_stats(
                    [s["p_marker_head"] for s in sr_samples],
                    [s["raw_cam_corners"]["stereo_right"].mean(axis=0) for s in sr_samples],
                    [s["raw_img_shapes"]["stereo_right"] for s in sr_samples],
                    T_head_sr,
                    info_sr,
                    fisheye=True,
                )

        if cname in ("stereo_left", "front_center"):
            if rms_3d_mm > 15.0:
                gate_passed = False
                gate_failures.append(f"{cname}:rms_3d_mm={rms_3d_mm}>15.0")
            if reproj_rms_px is not None and reproj_rms_px > max_reproj_px:
                gate_passed = False
                gate_failures.append(f"{cname}:reproj_rms_px={reproj_rms_px}>{max_reproj_px}")

        solved_cams[cname] = {
            "frame": "head_pitch_link",
            "translation_m": [round(float(x), 5) for x in t],
            "rpy_rad": _rot_to_rpy(R),
            "rms_3d_mm": rms_3d_mm,
            "reproj_rms_px": reproj_rms_px,
            "samples": len(c_samples),
        }
        fit_report[cname] = {
            "samples": len(c_samples),
            "frame": "head_pitch_link",
            "translation_m": solved_cams[cname]["translation_m"],
            "rpy_rad": solved_cams[cname]["rpy_rad"],
            "rms_3d_mm": rms_3d_mm,
            "reproj_rms_px": reproj_rms_px,
            "reproj_max_px": reproj_max_px,
            "reproj_per_point_px": reproj_per_pt,
            "stereo_right_reproj_rms_px": sr_reproj_rms,
        }

    saved_file = None
    if gate_passed and "stereo_left" in solved_cams:
        cal_data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
        if not isinstance(cal_data, dict):
            cal_data = {}
        cams_out = dict(cal_data.get("cameras") or {})
        cams_out.update(solved_cams)
        cal_data.update(
            {
                "calibrated": True,
                "method": "auto_8pt_hand_eye_head_pitch",
                "extrinsics_frame": "head_pitch_link",
                "calibrated_at": datetime.now(timezone.utc).isoformat(),
                "calibrated_arm": arm,
                "sample_count": len(collected),
                "marker_dict": chosen_dict,
                "marker_id": chosen_id,
                "tag_size_m": round(float(tag_size_override_m or np.median(est_tag_sizes_m)), 5),
                "tag_size_source": "user_override" if tag_size_override_m is not None else "dynamic_stereo_median",
                "max_reproj_px_gate": max_reproj_px,
                "cameras": cams_out,
            }
        )
        saved_file = str(save_calibration_yaml("head_cameras_extrinsics.yaml", cal_data))

    return {
        "ok": bool(gate_passed and saved_file is not None),
        "saved": bool(saved_file is not None),
        "mode": "auto_8pt_hand_eye",
        "arm": arm,
        "valid_samples": len(collected),
        "total_poses": len(waypoints),
        "marker_dict": chosen_dict,
        "marker_id": chosen_id,
        "tag_size_mm": round(float((tag_size_override_m or np.median(est_tag_sizes_m)) * 1000.0), 2),
        "max_reproj_px_gate": max_reproj_px,
        "gate_passed": gate_passed,
        "gate_failures": gate_failures,
        "fit_report": fit_report,
        "pose_log": pose_log,
        "saved_file": saved_file,
        "note": (
            "自动 8 点手眼自标定通过重投影与 3D 残差验收，外参已持久化生效（挂接于 head_pitch_link）！现在可以取下标定码直接抓取无码商品。"
            if gate_passed and saved_file
            else (
                stationary_diag
                if stationary_diag
                else f"未通过验收门禁（{', '.join(gate_failures)}），已拒绝覆盖原有标定文件。请核对 tag_size_mm 实测边长并确保夹爪握稳标定码（码面正对头部三眼）后重试。"
            )
        ),
    }


def get_calibration_status(cfg: dict) -> dict:
    """Pure local calibration readiness & persisted physical params (works offline without live telemetry)."""
    cal_h, path_h = load_calibration_yaml("head_cameras_extrinsics.yaml")
    cal_w, path_w = load_calibration_yaml("wrist_d405_extrinsics.yaml")

    cal_method = str(cal_h.get("method") or "nominal_urdf")
    head_hand_eye_cal = bool(cal_h.get("calibrated", False)) and (
        cal_method.startswith("auto_8pt_hand_eye") or cal_method.startswith("touch_hand_eye")
    )
    head_cross_aligned = bool(cal_h.get("calibrated", False))

    def _wrist_arm_ready(side: str) -> bool:
        if not bool(cal_w.get("calibrated", False)):
            return False
        entry = cal_w.get(side)
        return isinstance(entry, dict) and isinstance(entry.get("translation_m"), list) and len(entry["translation_m"]) == 3

    wrist_ready = {"left": _wrist_arm_ready("left"), "right": _wrist_arm_ready("right")}
    wrist_any_ready = wrist_ready["left"] or wrist_ready["right"]

    kin_cfg = cfg.get("kinematics") or {}
    tcps_saved = cal_h.get("tcp_offsets_m") or {}
    left_tcp = tcps_saved.get("left") or kin_cfg.get("left_tcp_offset_m", [0.0, 0.0, -0.14])
    right_tcp = tcps_saved.get("right") or kin_cfg.get("right_tcp_offset_m", [0.0, 0.0, -0.14])
    tcp_mm = {
        "left": round(abs(float(left_tcp[2])) * 1000.0, 1),
        "right": round(abs(float(right_tcp[2])) * 1000.0, 1),
    }

    tag_size_mm = None
    if cal_h.get("tag_size_mm") is not None:
        tag_size_mm = round(float(cal_h["tag_size_mm"]), 2)
    elif cal_h.get("tag_size_m") is not None:
        tag_size_mm = round(float(cal_h["tag_size_m"]) * 1000.0, 2)

    surf_mm = float(kin_cfg.get("surface_to_center_m", 0.028)) * 1000.0
    if cal_h.get("surface_to_center_mm") is not None:
        try:
            surf_mm = float(cal_h["surface_to_center_mm"])
        except (TypeError, ValueError):
            pass

    physical_params_saved = bool(cal_h.get("physical_params_saved", False))
    missing = []
    if not physical_params_saved:
        missing.append("实机物理测量参数（夹爪 TCP 长度 / 标定码黑框边长 / 瓶心半径补偿）")
    if not head_hand_eye_cal:
        missing.append("头部三眼-手臂 6-DOF 手眼标定（auto_8pt_hand_eye）")
    if not wrist_any_ready:
        missing.append("腕部 D405 眼在手上标定（auto_5pt_wrist_eye_in_hand）")

    calibration_ready = head_hand_eye_cal and wrist_any_ready
    return {
        "ok": True,
        "mode": "status",
        "calibration_ready": calibration_ready,
        "physical_params_saved": physical_params_saved,
        "head_cross_aligned": head_cross_aligned,
        "head_hand_eye_calibrated": head_hand_eye_cal,
        "head_method": cal_method,
        "head_calibrated_at": cal_h.get("calibrated_at"),
        "wrist_calibrated": wrist_ready,
        "wrist_any_calibrated": wrist_any_ready,
        "wrist_calibrated_at": cal_w.get("calibrated_at"),
        "tcp_offset_z_mm": tcp_mm,
        "tag_size_mm": tag_size_mm,
        "surface_to_center_mm": round(surf_mm, 1),
        "head_file": str(path_h),
        "wrist_file": str(path_w),
        "missing_items": missing,
        "measurement_guides": {
            "tag_size_mm": "用卷尺/直尺紧贴测量 AprilTag/ArUco 黑色外边框的实际边长（单位 mm，不含外圈白边；例如 130）。",
            "tcp_offset_z_mm": "从手腕最末端旋转关节轴心（wrist_roll_link 法兰中心）沿夹爪朝向直线量到 OmniPicker 两指垫合拢夹持中心点的物理长度（单位 mm；默认 140）。",
            "surface_to_center_mm": "双目视觉测到的是物体最前方表面，需沿水平视线向内补偿半个直径到抓取中心（500ml 矿泉水瓶直径 ~60 mm 建议填 28~30 mm；扁平物体可填 0）。",
        },
    }


def save_physical_params(
    cfg: dict,
    arm: str = "right",
    tcp_offset_z_mm: float | None = None,
    tcp_offset_left_mm: float | None = None,
    tcp_offset_right_mm: float | None = None,
    tag_size_mm: float | None = None,
    surface_to_center_mm: float | None = None,
) -> dict:
    """Persist user-measured physical parameters cleanly without faking camera extrinsic calibration."""
    cal_h, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    if not isinstance(cal_h, dict) or not cal_h:
        cal_h = {"calibrated": False, "cameras": {}, "tcp_offsets_m": {}}
    tcps = dict(cal_h.get("tcp_offsets_m") or {})

    if tcp_offset_z_mm is not None:
        v = abs(float(tcp_offset_z_mm))
        if not (50.0 <= v <= 260.0):
            raise RuntimeError(f"invalid_tcp_offset_z_mm:{v}:expected_50_to_260")
        tcps[arm] = [0.0, 0.0, round(-v / 1000.0, 4)]
    if tcp_offset_left_mm is not None:
        v = abs(float(tcp_offset_left_mm))
        if not (50.0 <= v <= 260.0):
            raise RuntimeError(f"invalid_tcp_offset_left_mm:{v}:expected_50_to_260")
        tcps["left"] = [0.0, 0.0, round(-v / 1000.0, 4)]
    if tcp_offset_right_mm is not None:
        v = abs(float(tcp_offset_right_mm))
        if not (50.0 <= v <= 260.0):
            raise RuntimeError(f"invalid_tcp_offset_right_mm:{v}:expected_50_to_260")
        tcps["right"] = [0.0, 0.0, round(-v / 1000.0, 4)]
    if tcps:
        cal_h["tcp_offsets_m"] = tcps

    if tag_size_mm is not None:
        v = float(tag_size_mm)
        if not (15.0 <= v <= 400.0):
            raise RuntimeError(f"invalid_tag_size_mm:{v}:expected_15_to_400")
        cal_h["tag_size_mm"] = round(v, 2)
        cal_h["tag_size_m"] = round(v / 1000.0, 5)

    if surface_to_center_mm is not None:
        v = float(surface_to_center_mm)
        if not (0.0 <= v <= 80.0):
            raise RuntimeError(f"invalid_surface_to_center_mm:{v}:expected_0_to_80")
        cal_h["surface_to_center_mm"] = round(v, 1)

    cal_h["physical_params_saved"] = True
    cal_h["physical_params_updated_at"] = datetime.now(timezone.utc).isoformat()
    saved_path = save_calibration_yaml("head_cameras_extrinsics.yaml", cal_h)
    st = get_calibration_status(cfg)
    st["mode"] = "save_params"
    st["saved_file"] = str(saved_path)
    st["note"] = "物理测量参数已持久化保存并立即对 IK 与双目瓶心补偿生效。"
    return st


def _auto_5pt_wrist_waypoints_base(anchor_base: np.ndarray, arm: str) -> list[tuple[list[float], list[float]]]:
    """Generate 5 diverse (position, wrist_joint_delta_rad) viewing poses for the forward-looking wrist D405.
    On Lingxi X2, the wrist D405 faces forward along the gripper fingers (+X in ready_pick), so positioning the
    TCP ~24-28 cm closer to the robot than an upright/tilted (or table) marker keeps the tag centered in D405 FoV
    while varying both 3D position and wrist roll/pitch/yaw orientation for cv2.calibrateHandEye (Tsai AX=XB).
    """
    ax, ay, az = float(anchor_base[0]), float(anchor_base[1]), float(anchor_base[2])
    # Position TCP ~25 cm in front of the marker (closer to robot chest) inside safe reachable workspace
    hx = float(np.clip(ax - 0.25, 0.28, 0.44))
    hy = float(np.clip(ay, -0.24, -0.05)) if arm == "right" else float(np.clip(ay, 0.05, 0.24))
    # Slightly above marker center so forward-looking D405 sees both upright/tilted and table-placed tags
    hz = float(np.clip(az + 0.08, 0.30, 0.48))
    # (target_xyz_base_m, [d_wrist_yaw, d_wrist_pitch, d_wrist_roll] rad)
    return [
        ([round(hx, 3), round(hy, 3), round(hz, 3)], [0.00, 0.00, 0.00]),
        ([round(hx - 0.03, 3), round(hy + 0.04, 3), round(hz + 0.03, 3)], [0.18, 0.14, -0.16]),
        ([round(hx + 0.03, 3), round(hy - 0.04, 3), round(hz + 0.02, 3)], [-0.18, 0.12, 0.18]),
        ([round(hx - 0.02, 3), round(hy - 0.03, 3), round(hz - 0.02, 3)], [0.15, -0.12, 0.18]),
        ([round(hx + 0.02, 3), round(hy + 0.04, 3), round(hz + 0.04, 3)], [-0.16, -0.10, -0.18]),
    ]


def _run_auto_5pt_wrist_eye_in_hand(
    cc: ControlCoreHttp,
    cfg: dict,
    kin,
    arm: str,
    tag_size_override_m: float | None,
    preferred_dict: str | None,
    marker_id: int | None,
    max_vel: float,
    dry_run: bool,
) -> dict:
    """Automated 5-pose wrist D405 eye-in-hand calibration.
    Place a flat AprilTag face-up on the table/box ahead of the robot; the arm moves through 5 varied
    hover poses + wrist tilts above the tag, solves T_wrist_cam via cv2.calibrateHandEye (Tsai),
    validates physical bounds, and persists `calibrated: true` into wrist_d405_extrinsics.yaml.
    """
    import cv2
    from common import ARM_JOINT_NAMES, ARM_URDF_LIMITS, clamp_q14_to_urdf
    from execute_control import execute_sequence
    from ik_solver import plan_reach_sequence
    from obstacle_map import ObstacleMap

    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    wrist_frame = cfg["kinematics"].get(f"{arm}_wrist_frame", f"{arm}_wrist_roll_link")
    ee_frame = cfg["kinematics"].get(f"{arm}_ee_frame", f"{arm}_gripper_tcp")
    wcam = f"wrist_{arm}_rgb"

    tel0 = cc.get_json("/v1/x2/telemetry")
    q14_curr = extract_current_arm_pos(tel0)
    body_q0 = extract_body_q_map(tel0)
    body_q0.update(dict(zip(ARM_JOINT_NAMES, q14_curr)))
    p_tcp0 = kin.fk(base_frame, ee_frame, body_q0)[:3, 3]

    # Resolve tag_size_m and 3D marker anchor: head cameras first, else saved params + current TCP anchor
    tag_size_m = tag_size_override_m
    tag_source = "user_override" if tag_size_override_m is not None else None
    anchor_base = np.array([0.38, -0.16 if arm == "right" else 0.16, max(0.12, float(p_tcp0[2]) - 0.20)], dtype=np.float64)
    anchor_source = "nominal_table_anchor"
    head_preview = None
    try:
        h_obs = _capture_head_observations(cc, cfg, kin, body_q0, tag_size_override_m, preferred_dict, marker_id)
        if tag_size_m is None:
            tag_size_m = float(h_obs["tag_size_m"])
            tag_source = f"live_head_{h_obs['tag_size_source']}"
        if preferred_dict is None:
            preferred_dict = h_obs["marker_dict"]
        cal_centers = h_obs.get("calibrated_centers") or h_obs.get("nominal_centers") or {}
        if cal_centers:
            pts = np.stack([np.asarray(v, dtype=np.float64) for v in cal_centers.values()], axis=0)
            anchor_base = np.median(pts, axis=0)
            anchor_source = "live_head_marker_3d"
        head_preview = {
            "detected": True,
            "marker_dict": h_obs["marker_dict"],
            "marker_id": h_obs["marker_id"],
            "tag_size_mm": h_obs["tag_size_mm"],
            "anchor_base_m": [round(float(v), 4) for v in anchor_base],
        }
    except Exception as exc:
        head_preview = {"detected": False, "error": str(exc)[:140]}
        cal_h, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
        if tag_size_m is None and cal_h.get("tag_size_m"):
            tag_size_m = float(cal_h["tag_size_m"])
            tag_source = "persisted_head_calibration"

    if tag_size_m is None:
        raise RuntimeError("tag_size_m_unknown:请先在步骤1填写标定码黑框边长(tag_size_mm)并保存，或让头部三眼看到标定码")

    waypoints = _auto_5pt_wrist_waypoints_base(anchor_base, arm)
    obs_map = None
    if bool((cfg.get("collision_avoidance") or {}).get("enabled", True)):
        try:
            obs_map = ObstacleMap.from_live_sensors(cfg, cc, tel0, active_arm=arm, exclude_current_tcp=True)
        except Exception:
            obs_map = None

    w_idx_base = 4 if arm == "left" else 11  # wrist_yaw, wrist_pitch, wrist_roll indices in q14

    def _apply_wrist_tilt(plan_dict: dict, dw: list[float]) -> dict:
        frames = plan_dict["sequence_request"]["frames"]
        if not frames or not any(abs(v) > 1e-4 for v in dw):
            return plan_dict
        q_end = list(frames[-1]["arm_pos"])
        q_tilted = list(q_end)
        for k in range(3):
            idx = w_idx_base + k
            lo, hi = ARM_URDF_LIMITS[idx]
            q_tilted[idx] = float(np.clip(q_end[idx] + dw[k], lo + 0.05, hi - 0.05))
        q_tilted = clamp_q14_to_urdf(q_tilted)
        t_last = float(frames[-1]["t_s"])
        steps = 12
        for s in range(1, steps + 1):
            a = s / float(steps)
            q_s = [q_end[j] + a * (q_tilted[j] - q_end[j]) for j in range(14)]
            f_new = dict(frames[-1])
            f_new["t_s"] = round(t_last + s * 0.04, 4)
            f_new["arm_pos"] = [round(v, 5) for v in q_s]
            frames.append(f_new)
        return plan_dict

    if dry_run:
        reachable_poses = 0
        pose_checks = []
        q_sim = list(q14_curr)
        for idx, (wp, dw) in enumerate(waypoints):
            try:
                plan = plan_reach_sequence(
                    cfg,
                    arm=arm,
                    point_base=wp,
                    delta_base=None,
                    q14_current=q_sim,
                    claw_target=1.0,
                    max_vel_override=max_vel,
                    obstacle_map=obs_map,
                )
                plan = _apply_wrist_tilt(plan, dw)
                reachable_poses += 1
                q_sim = plan["sequence_request"]["frames"][-1]["arm_pos"]
                pose_checks.append({"idx": idx + 1, "target_base_m": wp, "wrist_tilt_rad": dw, "ok": True})
            except Exception as exc:
                pose_checks.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "reason": str(exc)[:120]})

        wrist_preview = {"detected": False}
        try:
            raw, _ = cc.get_bytes(f"/v1/x2/vision/{wcam}/frame.jpg")
            img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                ms = detect_markers(img, preferred_dict=preferred_dict)
                if ms:
                    wrist_preview = {"detected": True, "dict": ms[0]["dict"], "id": ms[0]["id"], "center_px": ms[0]["center_px"]}
        except Exception as exc:
            wrist_preview = {"detected": False, "error": str(exc)[:100]}

        return {
            "ok": reachable_poses >= 3,
            "mode": "auto_5pt_wrist_eye_in_hand",
            "dry_run": True,
            "arm": arm,
            "camera": wcam,
            "tag_size_mm": round(tag_size_m * 1000.0, 2),
            "tag_size_source": tag_source,
            "anchor_source": anchor_source,
            "anchor_base_m": [round(float(v), 4) for v in anchor_base],
            "reachable_poses": reachable_poses,
            "total_poses": len(waypoints),
            "pose_checks": pose_checks,
            "head_marker_preview": head_preview,
            "wrist_marker_preview": wrist_preview,
            "note": "Dry-Run 零动作预检完成：确认 5 个悬停位姿至少 3 个可达且标定码已平放在前方桌面后，取消勾选 Dry-Run 执行实机 5 姿腕部标定。",
        }

    # Live execution: verify writable and execution availability before moving
    caps = cc.get_json("/v1/capabilities")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")
    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")

    wcal, _ = load_calibration_yaml("wrist_d405_extrinsics.yaml")
    fov_h = float(((wcal.get(arm) or {}).get("fov_deg_h")) or 84.0)
    samples = []
    pose_log = []

    for idx, (wp, dw) in enumerate(waypoints):
        tel_i = cc.get_json("/v1/x2/telemetry")
        q14_i = extract_current_arm_pos(tel_i)
        try:
            plan = plan_reach_sequence(
                cfg,
                arm=arm,
                point_base=wp,
                delta_base=None,
                q14_current=q14_i,
                claw_target=1.0,
                max_vel_override=max_vel,
                obstacle_map=obs_map,
            )
            plan = _apply_wrist_tilt(plan, dw)
        except Exception as exc:
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "stage": "plan", "error": str(exc)[:120]})
            continue

        exec_res = execute_sequence(cfg, seq_req=plan["sequence_request"], arm=arm, dry_run=False)
        if not exec_res.get("ok"):
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "stage": "exec", "error": str(exec_res.get("error", f"active_arm_max_err_rad={exec_res.get('active_arm_max_err_rad')}"))})
            continue
        time.sleep(0.55)

        tel_fb = cc.get_json("/v1/x2/telemetry")
        q14_fb = extract_current_arm_pos(tel_fb)
        q_map = extract_body_q_map(tel_fb)
        q_map.update(dict(zip(ARM_JOINT_NAMES, q14_fb)))
        T_bw = kin.fk(base_frame, wrist_frame, q_map)

        try:
            raw, _ = cc.get_bytes(f"/v1/x2/vision/{wcam}/frame.jpg")
            img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                raise RuntimeError("decode_failed")
            ms = detect_markers(img, preferred_dict=preferred_dict)
            if marker_id is not None:
                ms = [m for m in ms if m["id"] == marker_id]
            if not ms:
                raise RuntimeError(f"no_marker_in_{wcam}")
            det = ms[0]
            if preferred_dict is None:
                preferred_dict = det["dict"]
            h, w = img.shape[:2]
            fx = float(w) / (2.0 * math.tan(math.radians(fov_h / 2.0)))
            K = np.array([[fx, 0.0, w / 2.0], [0.0, fx, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
            pnp = _solve_pnp_marker(det["corners"], tag_size_m, K, np.zeros((4, 1)), fisheye=False)
            if pnp is None:
                raise RuntimeError("solvepnp_failed")
            R_ct, t_ct = pnp
            samples.append(
                {
                    "R_base_wrist": T_bw[:3, :3].tolist(),
                    "t_base_wrist": T_bw[:3, 3].tolist(),
                    "R_cam_tag": R_ct.tolist(),
                    "t_cam_tag": t_ct.tolist(),
                    "tag_size_m": tag_size_m,
                    "center_px": det["center_px"],
                }
            )
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": True, "marker_center_px": det["center_px"]})
        except Exception as exc:
            pose_log.append({"idx": idx + 1, "target_base_m": wp, "ok": False, "stage": "observe", "error": str(exc)[:120]})

    # Return arm smoothly to first neutral hover pose
    try:
        tel_end = cc.get_json("/v1/x2/telemetry")
        q_end = extract_current_arm_pos(tel_end)
        plan_home = plan_reach_sequence(
            cfg, arm=arm, point_base=waypoints[0][0], delta_base=None, q14_current=q_end, claw_target=1.0, max_vel_override=max_vel, obstacle_map=obs_map
        )
        execute_sequence(cfg, seq_req=plan_home["sequence_request"], arm=arm, dry_run=False)
    except Exception:
        pass

    if len(samples) < 3:
        return {
            "ok": False,
            "mode": "auto_5pt_wrist_eye_in_hand",
            "arm": arm,
            "camera": wcam,
            "valid_samples": len(samples),
            "total_poses": len(waypoints),
            "pose_log": pose_log,
            "saved": False,
            "error": f"insufficient_wrist_samples:{len(samples)}<3",
            "note": f"有效腕部识码姿态仅 {len(samples)}/5 组（至少需 3 组），未覆盖标定文件。请将标定码立放或 45°~90° 斜靠在机器人胸前 55~70 cm 处（正对选定手臂），确保腕部 D405 相机画面中能完整看到标定码后重试。",
        }

    R_g2b = [np.asarray(s["R_base_wrist"], dtype=np.float64) for s in samples]
    t_g2b = [np.asarray(s["t_base_wrist"], dtype=np.float64).reshape(3, 1) for s in samples]
    R_t2c = [np.asarray(s["R_cam_tag"], dtype=np.float64) for s in samples]
    t_t2c = [np.asarray(s["t_cam_tag"], dtype=np.float64).reshape(3, 1) for s in samples]
    R_c2g, t_c2g = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=cv2.CALIB_HAND_EYE_TSAI)
    t_norm = float(np.linalg.norm(t_c2g))
    gate_passed = 0.005 <= t_norm <= 0.25

    saved_file = None
    if gate_passed:
        wdata, _ = load_calibration_yaml("wrist_d405_extrinsics.yaml")
        arm_entry = dict(wdata.get(arm) or {})
        arm_entry.update(
            {
                "parent_frame": wrist_frame,
                "translation_m": [round(float(x), 5) for x in t_c2g.flatten()],
                "rpy_rad": _rot_to_rpy(R_c2g),
                "sample_count": len(samples),
                "fov_deg_h": fov_h,
            }
        )
        wdata.update(
            {
                "calibrated": True,
                "method": "auto_5pt_cv2_calibrateHandEye_tsai",
                "calibrated_at": datetime.now(timezone.utc).isoformat(),
                arm: arm_entry,
            }
        )
        saved_file = str(save_calibration_yaml("wrist_d405_extrinsics.yaml", wdata))

    return {
        "ok": gate_passed,
        "mode": "auto_5pt_wrist_eye_in_hand",
        "arm": arm,
        "camera": wcam,
        "valid_samples": len(samples),
        "total_poses": len(waypoints),
        "tag_size_mm": round(tag_size_m * 1000.0, 2),
        "gate_passed": gate_passed,
        "translation_norm_m": round(t_norm, 4),
        "T_wrist_cam": {"translation_m": [round(float(x), 5) for x in t_c2g.flatten()], "rpy_rad": _rot_to_rpy(R_c2g)},
        "pose_log": pose_log,
        "saved": bool(saved_file),
        "saved_file": saved_file,
        "note": (
            f"自动 5 姿腕部 D405 眼在手上标定完成并已持久化激活（{len(samples)} 组样本，|t|={t_norm*1000:.1f}mm），下次抓取将自动启用腕部微距伺服！"
            if gate_passed and saved_file
            else f"腕部标定结果超出合理物理范围（|t|={t_norm:.3f}m 需在 0.005~0.25m 内），已拒绝保存，请确认 tag_size_mm 并重试。"
        ),
    }


def run_calibration(
    cfg: dict,
    mode: str = "inspect",
    arm: str = "right",
    tag_size_mm: float | None = None,
    preferred_dict: str | None = None,
    marker_id: int | None = None,
    reset_samples: bool = False,
    tcp_offset_z_mm: float | None = None,
    tcp_offset_left_mm: float | None = None,
    tcp_offset_right_mm: float | None = None,
    surface_to_center_mm: float | None = None,
    max_vel: float = 0.35,
    max_reproj_px: float = 4.0,
    tag_offset_tcp_mm: tuple[float, float, float] | None = None,
    dry_run: bool = False,
) -> dict:
    if mode == "status":
        return get_calibration_status(cfg)
    if mode == "save_params":
        return save_physical_params(
            cfg,
            arm=arm,
            tcp_offset_z_mm=tcp_offset_z_mm,
            tcp_offset_left_mm=tcp_offset_left_mm,
            tcp_offset_right_mm=tcp_offset_right_mm,
            tag_size_mm=tag_size_mm,
            surface_to_center_mm=surface_to_center_mm,
        )

    import cv2

    # Optional physical measurements update without faking camera extrinsic calibration
    if any(v is not None for v in (tcp_offset_z_mm, tcp_offset_left_mm, tcp_offset_right_mm, surface_to_center_mm)):
        save_physical_params(
            cfg,
            arm=arm,
            tcp_offset_z_mm=tcp_offset_z_mm,
            tcp_offset_left_mm=tcp_offset_left_mm,
            tcp_offset_right_mm=tcp_offset_right_mm,
            tag_size_mm=tag_size_mm,
            surface_to_center_mm=surface_to_center_mm,
        )

    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    tel = cc.get_json("/v1/x2/telemetry")
    head_q = extract_body_q_map(tel)

    kin = build_x2_kinematics(cfg)
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    tag_override_m = (float(tag_size_mm) / 1000.0) if tag_size_mm is not None else None
    persist_dir = calibration_persist_dir()

    if mode == "inspect":
        obs = _capture_head_observations(cc, cfg, kin, head_q, tag_override_m, preferred_dict, marker_id)
        # Also check wrist cameras read-only
        wrist_seen = {}
        for wcam in ("wrist_left_rgb", "wrist_right_rgb"):
            try:
                raw, _ = cc.get_bytes(f"/v1/x2/vision/{wcam}/frame.jpg")
                img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    ms = detect_markers(img, preferred_dict=obs["marker_dict"])
                    if ms:
                        wrist_seen[wcam] = {"dict": ms[0]["dict"], "id": ms[0]["id"], "px_side": ms[0]["px_side"], "center_px": ms[0]["center_px"]}
            except Exception:
                pass
        cal_data, cal_path = load_calibration_yaml("head_cameras_extrinsics.yaml")
        cal_method = str(cal_data.get("method") or "nominal_urdf")
        active_tcps = {
            "left": list(((cal_data.get("tcp_offsets_m") or {}).get("left")) or cfg["kinematics"].get("left_tcp_offset_m", [0.0, 0.0, -0.14])),
            "right": list(((cal_data.get("tcp_offsets_m") or {}).get("right")) or cfg["kinematics"].get("right_tcp_offset_m", [0.0, 0.0, -0.14])),
        }
        return {
            "ok": True,
            "mode": "inspect",
            "calibration_active": bool(cal_data.get("calibrated", False)),
            "cross_camera_aligned": bool(cal_data.get("calibrated", False)),
            "hand_eye_calibrated": cal_method.startswith("touch_hand_eye") or cal_method.startswith("auto_8pt_hand_eye"),
            "calibration_method": cal_method,
            "extrinsics_frame": str(cal_data.get("extrinsics_frame") or "base_link"),
            "tcp_offsets_m": active_tcps,
            "calibration_file": str(cal_path),
            "marker_dict": obs["marker_dict"],
            "marker_id": obs["marker_id"],
            "tag_size_m": obs["tag_size_m"],
            "tag_size_mm": obs["tag_size_mm"],
            "tag_size_source": obs["tag_size_source"],
            "tag_size_stereo_mm": obs["tag_size_stereo_mm"],
            "tag_size_rgbd_mm": obs["tag_size_rgbd_mm"],
            "detected_head_cameras": obs["detected_cameras"],
            "detected_wrist_cameras": wrist_seen,
            "nominal_centers_base_m": {k: [round(float(x), 4) for x in v] for k, v in obs["nominal_centers"].items()},
            "calibrated_centers_base_m": {k: [round(float(x), 4) for x in v] for k, v in obs["calibrated_centers"].items()},
            "nominal_discrepancy_mm": _cross_camera_discrepancy_mm(obs["nominal_centers"]),
            "calibrated_discrepancy_mm": _cross_camera_discrepancy_mm(obs["calibrated_centers"]),
        }

    if mode == "align_head":
        obs = _capture_head_observations(cc, cfg, kin, head_q, tag_override_m, preferred_dict, marker_id)
        nom = obs["nominal_centers"]
        ref_cam = "stereo_left" if "stereo_left" in nom else next(iter(nom.keys()))
        cal_data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
        if not cal_data:
            cal_data = {"calibrated": False, "cameras": {}, "tcp_offsets_m": {}}
        cams_out = dict(cal_data.get("cameras") or {})

        # Preserve existing stereo_left hand-eye correction if already touch-calibrated
        T_ref_cal, ref_was_cal = load_head_camera_correction(ref_cam)
        p_ref = (T_ref_cal @ np.append(nom[ref_cam], 1.0))[:3] if ref_was_cal else nom[ref_cam]
        if ref_cam not in cams_out:
            cams_out[ref_cam] = {"translation_m": [0.0, 0.0, 0.0], "rpy_rad": [0.0, 0.0, 0.0]}

        applied_shifts_mm = {}
        for cname, p_nom in nom.items():
            if cname == ref_cam:
                continue
            dt = p_ref - p_nom
            if float(np.linalg.norm(dt)) > 0.25:
                raise RuntimeError(f"excessive_cross_camera_shift:{cname}:norm_m={np.linalg.norm(dt):.3f}")
            cams_out[cname] = {
                "translation_m": [round(float(x), 5) for x in dt],
                "rpy_rad": [0.0, 0.0, 0.0],
            }
            applied_shifts_mm[cname] = [round(float(x * 1000.0), 2) for x in dt]

        cal_data.update(
            {
                "calibrated": True,
                "method": "dynamic_marker_cross_camera_align" if not ref_was_cal else cal_data.get("method", "touch_hand_eye"),
                "calibrated_at": datetime.now(timezone.utc).isoformat(),
                "reference_camera": ref_cam,
                "marker_dict": obs["marker_dict"],
                "marker_id": obs["marker_id"],
                "tag_size_m": obs["tag_size_m"],
                "tag_size_source": obs["tag_size_source"],
                "cameras": cams_out,
            }
        )
        saved_path = save_calibration_yaml("head_cameras_extrinsics.yaml", cal_data)
        return {
            "ok": True,
            "mode": "align_head",
            "saved_file": str(saved_path),
            "reference_camera": ref_cam,
            "marker_dict": obs["marker_dict"],
            "marker_id": obs["marker_id"],
            "tag_size_mm": obs["tag_size_mm"],
            "tag_size_source": obs["tag_size_source"],
            "before_discrepancy_mm": _cross_camera_discrepancy_mm(nom),
            "applied_shifts_mm": applied_shifts_mm,
        }

    if mode == "auto_8pt_hand_eye":
        off_m = [float(v) / 1000.0 for v in tag_offset_tcp_mm] if tag_offset_tcp_mm else [0.0, 0.0, 0.0]
        return _run_auto_8pt_hand_eye(
            cc=cc,
            cfg=cfg,
            kin=kin,
            arm=arm,
            tag_size_override_m=tag_override_m,
            preferred_dict=preferred_dict,
            marker_id=marker_id,
            max_vel=float(np.clip(max_vel, 0.15, 0.6)),
            max_reproj_px=float(np.clip(max_reproj_px, 1.0, 20.0)),
            tag_offset_tcp_m=off_m,
            dry_run=dry_run,
        )

    if mode == "auto_5pt_wrist_eye_in_hand":
        return _run_auto_5pt_wrist_eye_in_hand(
            cc=cc,
            cfg=cfg,
            kin=kin,
            arm=arm,
            tag_size_override_m=tag_override_m,
            preferred_dict=preferred_dict,
            marker_id=marker_id,
            max_vel=float(np.clip(max_vel, 0.15, 0.6)),
            dry_run=dry_run,
        )

    if mode == "touch_hand_eye":
        samples_path = persist_dir / "hand_eye_samples.json"
        if reset_samples and samples_path.is_file():
            samples_path.unlink()
        samples = json.loads(samples_path.read_text(encoding="utf-8")) if samples_path.is_file() else []

        obs = _capture_head_observations(cc, cfg, kin, head_q, tag_override_m, preferred_dict, marker_id)
        q14 = extract_current_arm_pos(tel)
        q_map = extract_body_q_map(tel)
        q_map.update(dict(zip(ARM_JOINT_NAMES, q14)))
        ee_frame = cfg["kinematics"].get(f"{arm}_ee_frame", f"{arm}_gripper_tcp")
        p_tcp_fk = kin.fk(base_frame, ee_frame, q_map)[:3, 3]

        samples.append(
            {
                "arm": arm,
                "p_tcp_fk": [round(float(x), 5) for x in p_tcp_fk],
                "nominal_centers": {k: [round(float(x), 5) for x in v] for k, v in obs["nominal_centers"].items()},
                "tag_size_m": obs["tag_size_m"],
            }
        )
        persist_dir.mkdir(parents=True, exist_ok=True)
        samples_path.write_text(json.dumps(samples, indent=2), encoding="utf-8")

        cal_data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
        cams_out = dict(cal_data.get("cameras") or {})
        fit_report = {}

        for cname in ("front_center", "stereo_left", "rgbd_head_front"):
            pairs = [
                (np.asarray(s["nominal_centers"][cname], dtype=np.float64), np.asarray(s["p_tcp_fk"], dtype=np.float64))
                for s in samples
                if cname in s.get("nominal_centers", {})
            ]
            if not pairs:
                continue
            src = np.stack([p[0] for p in pairs], axis=0)
            dst = np.stack([p[1] for p in pairs], axis=0)
            if len(pairs) >= 3:
                R, t, rms = _kabsch_rigid(src, dst)
                rpy = _rot_to_rpy(R)
            else:
                t = (dst - src).mean(axis=0)
                rpy = [0.0, 0.0, 0.0]
                rms = float(np.sqrt(np.mean(np.sum(((src + t) - dst) ** 2, axis=1))))
            if float(np.linalg.norm(t)) > 0.30:
                raise RuntimeError(f"touch_hand_eye_shift_too_large:{cname}:norm_m={np.linalg.norm(t):.3f}")
            cams_out[cname] = {
                "translation_m": [round(float(x), 5) for x in t],
                "rpy_rad": rpy,
            }
            fit_report[cname] = {
                "samples": len(pairs),
                "mode": "rigid_6dof_kabsch" if len(pairs) >= 3 else "translation_offset",
                "translation_mm": [round(float(x * 1000.0), 2) for x in t],
                "rms_mm": round(rms * 1000.0, 2),
            }

        cal_data.update(
            {
                "calibrated": True,
                "method": "touch_hand_eye_kabsch" if len(samples) >= 3 else "touch_hand_eye_translation",
                "calibrated_at": datetime.now(timezone.utc).isoformat(),
                "sample_count": len(samples),
                "marker_dict": obs["marker_dict"],
                "marker_id": obs["marker_id"],
                "tag_size_m": obs["tag_size_m"],
                "tag_size_source": obs["tag_size_source"],
                "cameras": cams_out,
            }
        )
        saved_path = save_calibration_yaml("head_cameras_extrinsics.yaml", cal_data)
        return {
            "ok": True,
            "mode": "touch_hand_eye",
            "arm": arm,
            "sample_count": len(samples),
            "p_tcp_fk_base_m": [round(float(x), 4) for x in p_tcp_fk],
            "tag_size_mm": obs["tag_size_mm"],
            "fit_report": fit_report,
            "saved_file": str(saved_path),
        }

    if mode == "wrist_eye_in_hand":
        wcam = f"wrist_{arm}_rgb"
        samples_path = persist_dir / f"wrist_samples_{arm}.json"
        if reset_samples and samples_path.is_file():
            samples_path.unlink()
        samples = json.loads(samples_path.read_text(encoding="utf-8")) if samples_path.is_file() else []

        # Dynamically get tag_size_m: user override -> live head cameras -> saved head calibration
        tag_size_m = tag_override_m
        tag_source = "user_override" if tag_override_m is not None else None
        if tag_size_m is None:
            try:
                head_obs = _capture_head_observations(cc, cfg, kin, head_q, None, preferred_dict, marker_id)
                tag_size_m = float(head_obs["tag_size_m"])
                tag_source = f"live_head_{head_obs['tag_size_source']}"
                if preferred_dict is None:
                    preferred_dict = head_obs["marker_dict"]
            except Exception:
                cal_h, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
                if cal_h.get("tag_size_m"):
                    tag_size_m = float(cal_h["tag_size_m"])
                    tag_source = "persisted_head_calibration"
        if tag_size_m is None:
            raise RuntimeError("tag_size_m_unknown:ensure_marker_visible_in_head_cameras_or_pass_tag_size_mm")

        raw, _ = cc.get_bytes(f"/v1/x2/vision/{wcam}/frame.jpg")
        img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise RuntimeError(f"failed_to_decode_{wcam}")
        ms = detect_markers(img, preferred_dict=preferred_dict)
        if marker_id is not None:
            ms = [m for m in ms if m["id"] == marker_id]
        if not ms:
            raise RuntimeError(f"no_marker_detected_in_{wcam}")
        det = ms[0]

        h, w = img.shape[:2]
        # D405 nominal pinhole intrinsics (84 deg HFOV when CameraInfo endpoint is not exposed)
        wcal, _ = load_calibration_yaml("wrist_d405_extrinsics.yaml")
        fov_h = float(((wcal.get(arm) or {}).get("fov_deg_h")) or 84.0)
        fx = float(w) / (2.0 * math.tan(math.radians(fov_h / 2.0)))
        K = np.array([[fx, 0.0, w / 2.0], [0.0, fx, h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        pnp = _solve_pnp_marker(det["corners"], tag_size_m, K, np.zeros((4, 1)), fisheye=False)
        if pnp is None:
            raise RuntimeError("wrist_solvepnp_failed")
        R_ct, t_ct = pnp

        q14 = extract_current_arm_pos(tel)
        from common import ARM_JOINT_NAMES

        q_map = extract_body_q_map(tel)
        q_map.update(dict(zip(ARM_JOINT_NAMES, q14)))
        wrist_frame = cfg["kinematics"].get(f"{arm}_wrist_frame", f"{arm}_wrist_roll_link")
        T_bw = kin.fk(base_frame, wrist_frame, q_map)

        samples.append(
            {
                "R_base_wrist": T_bw[:3, :3].tolist(),
                "t_base_wrist": T_bw[:3, 3].tolist(),
                "R_cam_tag": R_ct.tolist(),
                "t_cam_tag": t_ct.tolist(),
                "tag_size_m": tag_size_m,
                "center_px": det["center_px"],
            }
        )
        persist_dir.mkdir(parents=True, exist_ok=True)
        samples_path.write_text(json.dumps(samples, indent=2), encoding="utf-8")

        out = {
            "ok": True,
            "mode": "wrist_eye_in_hand",
            "arm": arm,
            "camera": wcam,
            "sample_count": len(samples),
            "tag_size_mm": round(tag_size_m * 1000.0, 2),
            "tag_size_source": tag_source,
            "marker_center_px": det["center_px"],
            "solved": False,
        }
        if len(samples) >= 3:
            R_g2b = [np.asarray(s["R_base_wrist"], dtype=np.float64) for s in samples]
            t_g2b = [np.asarray(s["t_base_wrist"], dtype=np.float64).reshape(3, 1) for s in samples]
            R_t2c = [np.asarray(s["R_cam_tag"], dtype=np.float64) for s in samples]
            t_t2c = [np.asarray(s["t_cam_tag"], dtype=np.float64).reshape(3, 1) for s in samples]
            R_c2g, t_c2g = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=cv2.CALIB_HAND_EYE_TSAI)
            wdata, _ = load_calibration_yaml("wrist_d405_extrinsics.yaml")
            arm_entry = dict(wdata.get(arm) or {})
            arm_entry.update(
                {
                    "parent_frame": wrist_frame,
                    "translation_m": [round(float(x), 5) for x in t_c2g.flatten()],
                    "rpy_rad": _rot_to_rpy(R_c2g),
                    "sample_count": len(samples),
                }
            )
            wdata.update(
                {
                    "calibrated": True,
                    "method": "cv2_calibrateHandEye_tsai",
                    "calibrated_at": datetime.now(timezone.utc).isoformat(),
                    arm: arm_entry,
                }
            )
            saved_path = save_calibration_yaml("wrist_d405_extrinsics.yaml", wdata)
            out["solved"] = True
            out["saved_file"] = str(saved_path)
            out["T_wrist_cam"] = {"translation_m": arm_entry["translation_m"], "rpy_rad": arm_entry["rpy_rad"]}
        else:
            out["note"] = f"已采集 {len(samples)}/3 组腕部视角样本，请微调腕部姿态后继续采集至 >=3 组自动求解"
        return out

    raise RuntimeError(f"unsupported_calibration_mode:{mode}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--mode", choices=["status", "save_params", "inspect", "align_head", "touch_hand_eye", "auto_8pt_hand_eye", "auto_5pt_wrist_eye_in_hand", "wrist_eye_in_hand"], default="inspect")
    ap.add_argument("--arm", choices=["left", "right"], default="right")
    ap.add_argument("--tag-size-mm", type=float, default=None, help="Optional override; omitted = dynamic vision estimation")
    ap.add_argument("--dict", dest="preferred_dict", default=None)
    ap.add_argument("--marker-id", type=int, default=None)
    ap.add_argument("--reset-samples", action="store_true")
    ap.add_argument("--tcp-offset-z-mm", type=float, default=None, help="Optional measured wrist_roll->pinch-center length (mm) for active arm")
    ap.add_argument("--tcp-offset-left-mm", type=float, default=None, help="Optional measured left wrist_roll->pinch-center length (mm)")
    ap.add_argument("--tcp-offset-right-mm", type=float, default=None, help="Optional measured right wrist_roll->pinch-center length (mm)")
    ap.add_argument("--surface-to-center-mm", type=float, default=None, help="Optional front-surface->grasp-center radius compensation (mm)")
    ap.add_argument("--max-vel", type=float, default=0.35, help="Max joint speed (rad/s) for auto calibration")
    ap.add_argument("--max-reproj-px", type=float, default=4.0, help="Reprojection RMS gate (px) before saving calibration")
    ap.add_argument("--tag-offset-tcp-mm", nargs=3, type=float, default=None, help="Optional [dx dy dz] mm offset of tag center in gripper TCP frame")
    ap.add_argument("--dry-run", action="store_true", help="Zero-motion preflight check for auto calibration")
    args = ap.parse_args()
    try:
        cfg = load_yaml_config(args.config)
        if args.control_core_url:
            cfg["control_core"]["base_url"] = args.control_core_url
        res = run_calibration(
            cfg,
            mode=args.mode,
            arm=args.arm,
            tag_size_mm=args.tag_size_mm,
            preferred_dict=args.preferred_dict,
            marker_id=args.marker_id,
            reset_samples=args.reset_samples,
            tcp_offset_z_mm=args.tcp_offset_z_mm,
            tcp_offset_left_mm=args.tcp_offset_left_mm,
            tcp_offset_right_mm=args.tcp_offset_right_mm,
            surface_to_center_mm=args.surface_to_center_mm,
            max_vel=args.max_vel,
            max_reproj_px=args.max_reproj_px,
            tag_offset_tcp_mm=tuple(args.tag_offset_tcp_mm) if args.tag_offset_tcp_mm else None,
            dry_run=args.dry_run,
        )
        print(json.dumps(res, ensure_ascii=False))
    except Exception as exc:
        print(json.dumps({"ok": False, "stage": "calibrate_hand_eye", "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

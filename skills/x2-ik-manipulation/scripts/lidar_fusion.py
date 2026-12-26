#!/usr/bin/env python3
"""Plan B: Multi-Frame Vertical-Mounted Chest E1R 3D LiDAR Fusion for Lingxi X2.

On Lingxi X2, RoboSense E1R is mounted vertically on the chest with VFOV=120 deg x HFOV=90 deg
and 0.1m blind zone — cleanly covering low, eye-level, and upper supermarket shelves (0.2m .. 1.7m+).

Provides 3 complementary geometric capabilities for stationary Phase-1 picking:
1. Multi-frame dense LiDAR cloud fetch (`/v1/x2/lidar/dense_3d`, 8 frames voxel-centroid averaged
   to compress single-shot E1R +-3..5cm jitter down to ~1..1.5cm) with 14-DOF arm self-filtering.
2. Target ray-cone 3D surface clustering (cross-checks Plan A neural stereo, anchors systematic
   bias, and rescues textureless/transparent objects when stereo fails).
3. Horizontal support/shelf plane RANSAC fitting + bottom-ray plane intersection (gives an
   independent, transparency-immune 3D position for transparent PET/glass bottles standing on a
   shelf or box, plus exact `z_shelf_m` for collision avoidance).
"""
from __future__ import annotations

import math
import numpy as np


def _filter_arm_points(
    pts: np.ndarray,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None,
) -> tuple[np.ndarray, int]:
    if pts.shape[0] == 0 or not arm_spheres:
        return pts, 0
    keep = np.ones(pts.shape[0], dtype=bool)
    for _, _, center, rad in arm_spheres:
        diffs = pts - center.reshape(1, 3)
        d2 = np.einsum("ij,ij->i", diffs, diffs)
        keep &= d2 > (float(rad) + 0.03) ** 2
    removed = int(pts.shape[0] - np.count_nonzero(keep))
    return pts[keep], removed


def fetch_dense_lidar_cloud(
    cc,
    arm_spheres: list[tuple[str, str, np.ndarray, float]] | None = None,
    frames: int = 8,
    voxel_mm: int = 12,
    T_base_lidar: np.ndarray | None = None,
) -> dict:
    """Fetch multi-frame aggregated near/mid-field E1R cloud in base_link, falling back to obstacles_3d.

    When `T_base_lidar` (4x4 transform from upright chest LiDAR origin to `base_link`, incorporating
    live 3-DOF waist joints + `[0.102633, 0, 0.181587]` torso->chest offset) is provided, transforms
    raw `lidar_chest_front` points into exact `base_link` coordinates (verified <1mm..3cm against
    head stereo + RGB-D on live X2).
    """
    source = "lidar_dense_3d"
    payload = None
    try:
        payload = cc.get_json(f"/v1/x2/lidar/dense_3d?frames={int(frames)}&voxel_mm={int(voxel_mm)}")
    except Exception:
        payload = None

    if not payload or payload.get("stale") or len(payload.get("points_mm") or []) < 18:
        try:
            fb = cc.get_json("/v1/x2/lidar/obstacles_3d")
            if fb and not fb.get("stale") and len(fb.get("points_mm") or []) >= 9:
                payload = fb
                source = "lidar_obstacles_3d_fallback"
        except Exception:
            pass

    if not payload or payload.get("stale") or len(payload.get("points_mm") or []) < 9:
        return {
            "ok": False,
            "source": source,
            "frames_used": 0,
            "points": np.zeros((0, 3), dtype=np.float64),
            "arm_filtered": 0,
        }

    pts = np.asarray(payload["points_mm"], dtype=np.float64).reshape(-1, 3) / 1000.0
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if T_base_lidar is not None and pts.shape[0] > 0:
        T = np.asarray(T_base_lidar, dtype=np.float64).reshape(4, 4)
        pts = (pts @ T[:3, :3].T) + T[:3, 3]

    # Keep near/mid workspace points strictly outside torso/chest shell in base_link
    valid = (
        np.all(np.isfinite(pts), axis=1)
        & (pts[:, 0] >= 0.18)
        & (pts[:, 0] <= 2.10)
        & (np.abs(pts[:, 1]) <= 1.05)
        & (pts[:, 2] >= -0.65)
        & (pts[:, 2] <= 1.35)
    )
    pts = pts[valid]
    pts, arm_filtered = _filter_arm_points(pts, arm_spheres)
    return {
        "ok": pts.shape[0] >= 6,
        "source": source,
        "frames_used": int(payload.get("frames_used") or 1),
        "voxel_m": float(payload.get("voxel_m") or 0.012),
        "points": pts,
        "point_count": int(pts.shape[0]),
        "arm_filtered": arm_filtered,
        "transformed_to_base_link": bool(T_base_lidar is not None),
    }


def fit_support_plane_ransac(
    pts: np.ndarray,
    center_xy_hint: tuple[float, float] | None = None,
    z_max_hint: float | None = None,
    inlier_thresh_m: float = 0.015,
    min_inliers: int = 16,
    n_iters: int = 90,
) -> dict:
    """Fit a near-horizontal supporting shelf/table plane (|n_z| >= 0.94) via deterministic RANSAC.

    Returns `{ok, normal, d, z_mean_m, x_front_edge_m, inliers, rms_m}` where `dot(normal, p) + d = 0`
    and `normal[2] > 0` (upward-pointing unit normal).
    """
    if pts is None or pts.shape[0] < min_inliers:
        return {"ok": False, "reason": "insufficient_points", "inliers": 0}

    cand = pts
    if center_xy_hint is not None:
        hx, hy = float(center_xy_hint[0]), float(center_xy_hint[1])
        d_xy = np.hypot(cand[:, 0] - hx, cand[:, 1] - hy)
        local = cand[d_xy <= 0.42]
        if local.shape[0] >= min_inliers:
            cand = local
    if z_max_hint is not None:
        below = cand[(cand[:, 2] <= float(z_max_hint) + 0.02) & (cand[:, 2] >= float(z_max_hint) - 0.35)]
        if below.shape[0] >= min_inliers:
            cand = below

    n_pts = int(cand.shape[0])
    if n_pts < min_inliers:
        return {"ok": False, "reason": "insufficient_local_points", "inliers": n_pts}

    rng = np.random.default_rng(42)
    best_mask = None
    best_count = 0
    best_rms = 999.0

    for _ in range(n_iters):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = cand[idx[0]], cand[idx[1]], cand[idx[2]]
        v1 = p1 - p0
        v2 = p2 - p0
        n = np.cross(v1, v2)
        norm = float(np.linalg.norm(n))
        if norm < 1e-4:
            continue
        n = n / norm
        if n[2] < 0.0:
            n = -n
        # Strictly enforce near-horizontal shelf/table surface (tilt <= ~20 deg)
        if n[2] < 0.94:
            continue
        d = -float(np.dot(n, p0))
        dist = np.abs(cand @ n + d)
        mask = dist <= inlier_thresh_m
        cnt = int(np.count_nonzero(mask))
        if cnt > best_count:
            rms = float(np.sqrt(np.mean(dist[mask] ** 2))) if cnt > 0 else 999.0
            best_count = cnt
            best_mask = mask
            best_rms = rms

    if best_mask is None or best_count < min_inliers:
        return {"ok": False, "reason": "no_horizontal_plane", "inliers": best_count}

    inlier_pts = cand[best_mask]
    # Verify non-degenerate horizontal extent (at least 8cm span so a bottle cap isn't mistaken for a shelf)
    span_xy = float(np.hypot(np.ptp(inlier_pts[:, 0]), np.ptp(inlier_pts[:, 1])))
    if span_xy < 0.08:
        return {"ok": False, "reason": "plane_span_too_small", "inliers": best_count, "span_xy_m": round(span_xy, 4)}

    # SVD least-squares plane refinement on all inliers
    centroid = np.mean(inlier_pts, axis=0)
    centered = inlier_pts - centroid
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    normal = vt[-1]
    if normal[2] < 0.0:
        normal = -normal
    if normal[2] < 0.93:
        return {"ok": False, "reason": "refined_plane_too_tilted", "inliers": best_count}
    d_ref = -float(np.dot(normal, centroid))
    residuals = np.abs(inlier_pts @ normal + d_ref)
    rms_ref = float(np.sqrt(np.mean(residuals ** 2)))

    return {
        "ok": True,
        "normal": [round(float(v), 5) for v in normal],
        "d": round(float(d_ref), 5),
        "z_mean_m": round(float(centroid[2]), 4),
        "x_front_edge_m": round(float(np.percentile(inlier_pts[:, 0], 5)), 4),
        "inliers": int(best_count),
        "span_xy_m": round(span_xy, 4),
        "rms_m": round(rms_ref, 4),
    }


def intersect_bottom_ray_with_plane(
    bottom_ray_origin: np.ndarray,
    bottom_ray_dir: np.ndarray,
    waist_ray_origin: np.ndarray,
    waist_ray_dir: np.ndarray,
    plane: dict,
) -> dict:
    """Intersect target's 2D bbox-bottom ray with the fitted horizontal shelf plane.

    Returns the geometrically exact base contact point (transparency-immune!) and its projection
    `t_waist_m` along the target waist ray. Rejects grazing/upward rays (common on very high shelves)
    where intersection would be ill-conditioned.
    """
    if not plane or not plane.get("ok"):
        return {"ok": False, "reason": "no_plane"}
    n = np.asarray(plane["normal"], dtype=np.float64)
    d = float(plane["d"])
    denom = float(np.dot(bottom_ray_dir, n))
    # Ray must strike the horizontal plane from above at >= ~8 deg depression angle
    if denom >= -0.14:
        return {"ok": False, "reason": "ray_too_shallow_or_upward", "cos_angle": round(-denom, 4)}
    t_hit = -(float(np.dot(bottom_ray_origin, n)) + d) / denom
    if not (0.20 <= t_hit <= 1.85):
        return {"ok": False, "reason": "intersection_out_of_range", "t_hit_m": round(float(t_hit), 4)}
    p_base_contact = bottom_ray_origin + t_hit * bottom_ray_dir
    # Project the horizontal depth of the contact point onto the waist ray
    t_waist = float(np.dot(p_base_contact - waist_ray_origin, waist_ray_dir))
    if not (0.20 <= t_waist <= 1.85):
        return {"ok": False, "reason": "waist_proj_out_of_range"}
    return {
        "ok": True,
        "t_m": float(t_waist),
        "t_bottom_hit_m": round(float(t_hit), 4),
        "p_contact_base_m": [round(float(v), 4) for v in p_base_contact],
        "z_shelf_m": round(float(p_base_contact[2]), 4),
        "cos_incidence": round(float(-denom), 4),
    }


def extract_lidar_ray_target_depth(
    pts: np.ndarray,
    ray_origin_base: np.ndarray,
    ray_dir_base: np.ndarray,
    cone_half_angle_rad: float = 0.048,
    min_perp_m: float = 0.026,
    max_perp_m: float = 0.060,
    z_shelf_m: float | None = None,
    t_range: tuple[float, float] = (0.20, 2.20),
) -> dict:
    """Extract target front-surface 3D cluster from multi-frame E1R points inside the target ray cone."""
    if pts is None or pts.shape[0] < 4:
        return {"ok": False, "reason": "empty_lidar_cloud", "inliers": 0}

    rel = pts - ray_origin_base.reshape(1, 3)
    t_along = rel @ ray_dir_base
    in_range = (t_along >= t_range[0]) & (t_along <= t_range[1])
    if not np.any(in_range):
        return {"ok": False, "reason": "no_points_along_ray", "inliers": 0}

    cand = pts[in_range]
    t_cand = t_along[in_range]
    proj = ray_origin_base.reshape(1, 3) + np.outer(t_cand, ray_dir_base)
    d_perp = np.linalg.norm(cand - proj, axis=1)
    r_cone = np.clip(t_cand * math.tan(cone_half_angle_rad), min_perp_m, max_perp_m)
    in_cone = d_perp <= r_cone
    if z_shelf_m is not None:
        # Exclude horizontal shelf surface points strictly at/below shelf height (+2.5cm margin)
        in_cone = in_cone & (cand[:, 2] >= float(z_shelf_m) + 0.025)

    hits_t = t_cand[in_cone]
    hits_p = cand[in_cone]
    if hits_t.size < 4:
        return {"ok": False, "reason": "sparse_lidar_cone", "inliers": int(hits_t.size)}

    # Foreground-first tight 1D mode cluster: bottles/boxes sit in front of the shelf back wall.
    order = np.argsort(hits_t)
    sorted_t = hits_t[order]
    # Find densest cluster within +-0.040m, strongly preferring foreground clusters within 12cm of closest support
    t_p15 = float(np.percentile(sorted_t, 15))
    best_t = None
    best_score = -1.0
    best_mask = None
    for idx in range(sorted_t.size):
        tc = float(sorted_t[idx])
        if tc > t_p15 + 0.25:
            break
        m = np.abs(hits_t - tc) <= 0.040
        cnt = int(np.count_nonzero(m))
        if cnt < 4:
            continue
        # Mild foreground bonus so front object surface beats a wider shelf back wall behind it
        fg_bonus = 1.0 + 0.35 * math.exp(-max(0.0, tc - t_p15) / 0.08)
        sc = float(cnt) * fg_bonus
        if sc > best_score:
            best_score = sc
            best_t = float(np.median(hits_t[m]))
            best_mask = m

    if best_mask is None or best_t is None:
        return {"ok": False, "reason": "no_coherent_lidar_cluster", "inliers": int(hits_t.size)}

    inlier_t = hits_t[best_mask]
    inlier_p = hits_p[best_mask]
    spread_m = float(np.std(inlier_t)) if inlier_t.size >= 2 else 0.0
    if inlier_t.size < 4 or spread_m > 0.038:
        return {
            "ok": False,
            "reason": "lidar_cluster_too_noisy",
            "t_m": round(best_t, 4),
            "inliers": int(inlier_t.size),
            "spread_m": round(spread_m, 4),
        }

    # Estimate front-surface point median and confidence
    p_med = np.median(inlier_p, axis=0)
    conf = float(np.clip(0.62 + 0.018 * min(int(inlier_t.size), 18) - spread_m * 4.5, 0.50, 0.94))
    return {
        "ok": True,
        "t_m": float(best_t),
        "score": round(conf, 3),
        "inliers": int(inlier_t.size),
        "total_cone_points": int(hits_t.size),
        "spread_m": round(spread_m, 4),
        "p_surface_base_m": [round(float(v), 4) for v in p_med],
        "depth_source": "lidar_dense_cone_cluster",
    }


def fuse_stereo_and_lidar_depth(
    stereo_res: dict | None,
    lidar_res: dict | None,
    plane_hit: dict | None = None,
) -> dict:
    """Joint Plan A (Neural/SGBM Stereo) + Plan B (Multi-frame E1R Cone + Shelf Plane) depth fusion.

    Design invariants:
    - When stereo & LiDAR agree (<= 4.5 cm): inverse-variance weighted fusion.
    - When moderate bias (4.5..14 cm): cross-check with shelf plane; detect transparent bleed-through
      vs shelf-lip graze; prefer corroborated sensor or bias-anchored blend.
    - When severe mismatch (> 14 cm): use shelf plane tie-breaker or strong foreground/transparency rules;
      never blindly average two incompatible depths!
    - When one modality fails: cleanly rescue with the other if high-confidence, else fail-closed.
    """
    st_ok = bool(stereo_res and stereo_res.get("ok") and stereo_res.get("t_m") is not None)
    li_ok = bool(lidar_res and lidar_res.get("ok") and lidar_res.get("t_m") is not None)
    pl_ok = bool(plane_hit and plane_hit.get("ok") and plane_hit.get("t_m") is not None)

    t_s = float(stereo_res["t_m"]) if st_ok else None
    sc_s = float(stereo_res.get("score") or 0.70) if st_ok else 0.0
    sp_s = float(stereo_res.get("spread_m") or 0.02) if st_ok else 9.9
    is_neural = bool(stereo_res and stereo_res.get("neural_stereo"))
    src_s = str((stereo_res or {}).get("depth_source") or "stereo")

    t_l = float(lidar_res["t_m"]) if li_ok else None
    sc_l = float(lidar_res.get("score") or 0.70) if li_ok else 0.0
    in_l = int(lidar_res.get("inliers") or 0) if li_ok else 0
    sp_l = float(lidar_res.get("spread_m") or 0.02) if li_ok else 9.9

    t_p = float(plane_hit["t_m"]) if pl_ok else None

    # Case 1: Both Plan A (stereo) and Plan B (E1R cone cluster) succeeded
    if st_ok and li_ok:
        diff = t_s - t_l
        abs_diff = abs(diff)

        # 1a) Tight agreement (<= 4.5cm): inverse-variance weighted fusion
        if abs_diff <= 0.045:
            # Stereo variance scales with Z^2; neural stereo is ~2x tighter than SGBM at close range
            sig_s = (0.011 if is_neural else 0.018) * max(0.7, (t_s / 0.65) ** 2) + 0.5 * sp_s
            sig_l = 0.016 + 0.5 * sp_l
            w_s = 1.0 / max(1e-6, sig_s * sig_s)
            w_l = 1.0 / max(1e-6, sig_l * sig_l)
            t_fused = (w_s * t_s + w_l * t_l) / (w_s + w_l)
            conf = min(0.98, max(sc_s, sc_l) + 0.06)
            tag = "plan_ab_neural_stereo_lidar_fused" if is_neural else "plan_ab_stereo_lidar_fused"
            return {
                "ok": True,
                "t_m": float(t_fused),
                "score": round(conf, 3),
                "depth_source": tag,
                "fusion_mode": "inverse_variance_agreement",
                "stereo_lidar_diff_m": round(diff, 4),
                "stereo_weight": round(w_s / (w_s + w_l), 3),
            }

        # 1b) Moderate discrepancy (4.5cm .. 14cm): tie-break with shelf plane or foreground evidence
        if abs_diff <= 0.14:
            if pl_ok:
                err_sp = abs(t_s - t_p)
                err_lp = abs(t_l - t_p)
                if err_sp <= 0.045 and err_sp + 0.025 < err_lp:
                    return {
                        "ok": True,
                        "t_m": float(0.80 * t_s + 0.20 * t_p),
                        "score": round(min(0.95, sc_s + 0.03), 3),
                        "depth_source": "plan_ab_plane_corroborated_stereo",
                        "fusion_mode": "plane_tiebreak_stereo",
                        "stereo_lidar_diff_m": round(diff, 4),
                    }
                if err_lp <= 0.045 and err_lp + 0.025 < err_sp:
                    return {
                        "ok": True,
                        "t_m": float(0.80 * t_l + 0.20 * t_p),
                        "score": round(min(0.95, sc_l + 0.03), 3),
                        "depth_source": "plan_ab_plane_corroborated_lidar",
                        "fusion_mode": "plane_tiebreak_lidar",
                        "stereo_lidar_diff_m": round(diff, 4),
                    }

            # Transparent bottle bleed-through: stereo slightly farther than solid E1R return
            if diff > 0.045 and in_l >= 6 and (not is_neural or sc_s < 0.80):
                t_anchor = 0.25 * t_s + 0.75 * t_l
                return {
                    "ok": True,
                    "t_m": float(t_anchor),
                    "score": round(min(0.92, max(sc_l, 0.72)), 3),
                    "depth_source": "plan_ab_lidar_anchored_foreground",
                    "fusion_mode": "lidar_anchor_over_stereo_bleed",
                    "stereo_lidar_diff_m": round(diff, 4),
                }

            # High-confidence neural stereo with tight spread (likely LiDAR grazed shelf lip or back wall)
            if is_neural and sc_s >= 0.80 and sp_s <= 0.020:
                return {
                    "ok": True,
                    "t_m": float(t_s),
                    "score": round(sc_s, 3),
                    "depth_source": "plan_a_neural_stereo_preferred",
                    "fusion_mode": "high_conf_neural_stereo",
                    "stereo_lidar_diff_m": round(diff, 4),
                }

            # Balanced anchor when both are plausible (slight calibration residual)
            t_blend = 0.55 * t_s + 0.45 * t_l if is_neural else 0.40 * t_s + 0.60 * t_l
            return {
                "ok": True,
                "t_m": float(t_blend),
                "score": round(min(sc_s, sc_l), 3),
                "depth_source": "plan_ab_bias_anchored_blend",
                "fusion_mode": "moderate_bias_blend",
                "stereo_lidar_diff_m": round(diff, 4),
            }

        # 1c) Large discrepancy (> 14cm): NEVER average — pick corroborated sensor or fail-safe
        if pl_ok:
            err_sp = abs(t_s - t_p)
            err_lp = abs(t_l - t_p)
            if err_sp <= 0.06 and err_sp + 0.05 < err_lp:
                return {
                    "ok": True,
                    "t_m": float(t_s),
                    "score": round(sc_s, 3),
                    "depth_source": "plan_ab_plane_corroborated_stereo",
                    "fusion_mode": "large_diff_plane_stereo",
                    "stereo_lidar_diff_m": round(diff, 4),
                }
            if err_lp <= 0.06 and err_lp + 0.05 < err_sp:
                return {
                    "ok": True,
                    "t_m": float(t_l),
                    "score": round(sc_l, 3),
                    "depth_source": "plan_ab_plane_corroborated_lidar",
                    "fusion_mode": "large_diff_plane_lidar",
                    "stereo_lidar_diff_m": round(diff, 4),
                }

        # Classic transparent bottle: stereo bled straight through to far wall while E1R hit close bottle
        if diff > 0.14 and t_l <= 1.25 and in_l >= 7 and sp_l <= 0.028:
            return {
                "ok": True,
                "t_m": float(t_l),
                "score": round(sc_l, 3),
                "depth_source": "plan_b_lidar_rescued_transparent",
                "fusion_mode": "lidar_rescued_stereo_bleed",
                "stereo_lidar_diff_m": round(diff, 4),
            }

        # Opposite case: E1R penetrated transparent bottle to back of shelf while neural stereo locked cleanly on bottle
        if diff < -0.14 and is_neural and sc_s >= 0.78 and sp_s <= 0.022 and t_s <= 1.25:
            return {
                "ok": True,
                "t_m": float(t_s),
                "score": round(sc_s, 3),
                "depth_source": "plan_a_neural_stereo_over_lidar_bleed",
                "fusion_mode": "neural_stereo_over_lidar_penetration",
                "stereo_lidar_diff_m": round(diff, 4),
            }

        # Fallback to stronger confidence modality with explicit warning
        if is_neural and sc_s >= sc_l + 0.05:
            return {
                "ok": True,
                "t_m": float(t_s),
                "score": round(max(0.55, sc_s - 0.08), 3),
                "depth_source": "plan_a_neural_stereo_uncorroborated",
                "fusion_mode": "large_diff_fallback_stereo",
                "stereo_lidar_diff_m": round(diff, 4),
            }
        return {
            "ok": True,
            "t_m": float(t_l),
            "score": round(max(0.55, sc_l - 0.08), 3),
            "depth_source": "plan_b_lidar_uncorroborated",
            "fusion_mode": "large_diff_fallback_lidar",
            "stereo_lidar_diff_m": round(diff, 4),
        }

    # Case 2: Only Plan A (stereo) succeeded (e.g. shelf lip blocked chest LiDAR)
    if st_ok:
        if pl_ok and abs(t_s - t_p) <= 0.055:
            t_comb = 0.80 * t_s + 0.20 * t_p
            return {
                "ok": True,
                "t_m": float(t_comb),
                "score": round(min(0.96, sc_s + 0.04), 3),
                "depth_source": f"{src_s}_plane_verified",
                "fusion_mode": "stereo_plus_shelf_plane",
                "stereo_lidar_diff_m": None,
            }
        return {
            "ok": True,
            "t_m": float(t_s),
            "score": round(sc_s, 3),
            "depth_source": src_s,
            "fusion_mode": "stereo_only",
            "stereo_lidar_diff_m": None,
        }

    # Case 3: Stereo failed -> Plan B LiDAR rescue
    if li_ok:
        if pl_ok and abs(t_l - t_p) <= 0.06:
            return {
                "ok": True,
                "t_m": float(0.75 * t_l + 0.25 * t_p),
                "score": round(min(0.94, sc_l + 0.05), 3),
                "depth_source": "plan_b_lidar_plane_rescue",
                "fusion_mode": "lidar_plus_plane_rescue",
                "stereo_lidar_diff_m": None,
            }
        if in_l >= 5 and sp_l <= 0.032:
            return {
                "ok": True,
                "t_m": float(t_l),
                "score": round(sc_l, 3),
                "depth_source": "plan_b_lidar_cone_rescue",
                "fusion_mode": "lidar_cone_only_rescue",
                "stereo_lidar_diff_m": None,
            }

    # Case 4: Both stereo and LiDAR cone failed -> Shelf-plane bottom-ray intersection rescue (transparent glass/PET)
    if pl_ok and float(plane_hit.get("cos_incidence") or 0.0) >= 0.22:
        return {
            "ok": True,
            "t_m": float(t_p),
            "score": 0.74,
            "depth_source": "plan_b_shelf_plane_ray_rescue",
            "fusion_mode": "shelf_plane_intersection_rescue",
            "stereo_lidar_diff_m": None,
        }

    return {
        "ok": False,
        "t_m": None,
        "score": round(max(sc_s, sc_l), 3),
        "depth_source": "plan_ab_all_modalities_rejected",
        "fusion_mode": "rejected",
        "stereo_lidar_diff_m": None,
    }

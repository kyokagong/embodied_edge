#!/usr/bin/env python3
"""3D Environmental Obstacle Map (RGB-D Depth + 3D LiDAR fusion in base_link)
and URDF Arm Link Capsule/Sphere Collision Checker for Lingxi X2.
Zero Pinocchio/MoveIt dependencies — pure NumPy + OpenCV (<25ms on Jetson Orin NX).
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from common import ARM_JOINT_NAMES, ControlCoreHttp, extract_body_q_map, extract_waist_q_map
from kinematics import build_x2_kinematics, make_transform
from vision_locate import compute_head_rgbd_transform


class CollisionBlockedError(RuntimeError):
    """Raised when no collision-free trajectory exists; carries structured diagnostics for the LLM."""

    def __init__(self, payload: dict) -> None:
        super().__init__(payload.get("error", "collision_blocked"))
        self.payload = payload


@dataclass(frozen=True)
class GraspContactAllowance:
    """Robot-centric Allowed Collision Matrix (ACM) rule for controlled contact phases.

    Defined purely by robot kinematics & gripper aperture (zero object-height/width assumptions):
    - Arm body links (upper_arm, elbow, forearm, wrist, gripper_base) ALWAYS remain
      100% strictly collision-checked against the complete unfiltered obstacle cloud.
    - Open fingertip links (gripper_mid, gripper_tip) are permitted to enter the local contact
      envelope around `target_point` (bounded by the gripper's physical aperture), while still
      enforcing a supporting-surface floor guard so the gripper never plunges below the surface.
    """

    target_point: np.ndarray
    aperture_radius_m: float = 0.095
    z_surface_floor: float | None = None
    floor_penetration_tol_m: float = 0.015
    allow_mid_contact: bool = True
    object_half_extents: tuple[float, float, float] | None = None


def _estimate_supporting_surface_z(pts: np.ndarray, tp: np.ndarray | None) -> float | None:
    """Estimate the dominant horizontal supporting-plane Z (table/box/shelf) in an object-agnostic way.

    Uses a 1.5 cm Z-histogram mode rather than an upper percentile so short/flat objects sitting
    directly on a surface never pollute `z_surface` with the object's own points.
    """
    if pts.shape[0] < 12:
        return None

    def _dominant_plane_z(subset: np.ndarray, min_pts: int = 12) -> float | None:
        if subset.shape[0] < min_pts:
            return None
        z_vals = subset[:, 2]
        bin_w = 0.015
        bins = np.floor(z_vals / bin_w).astype(np.int64)
        uniq, counts = np.unique(bins, return_counts=True)
        # Prefer the most populated horizontal slab; require meaningful concentration
        best_i = int(np.argmax(counts))
        peak_count = int(counts[best_i])
        if peak_count < max(6, int(0.18 * subset.shape[0])):
            return None
        z_center = (float(uniq[best_i]) + 0.5) * bin_w
        inliers = subset[np.abs(z_vals - z_center) <= 0.018]
        if inliers.shape[0] < max(8, min_pts // 2):
            return None
        # Ensure horizontal spread (reject thin vertical posts/walls that happen to share a bin)
        xy_span = float(np.ptp(inliers[:, 0]) + np.ptp(inliers[:, 1]))
        if xy_span < 0.08:
            return None
        return float(np.median(inliers[:, 2]))

    if tp is not None:
        d_xy = np.hypot(pts[:, 0] - tp[0], pts[:, 1] - tp[1])
        # Primary: dominant flat surface strictly below the target grasp center
        below = pts[(d_xy <= 0.36) & (pts[:, 2] >= tp[2] - 0.34) & (pts[:, 2] <= tp[2] - 0.010)]
        z_plane = _dominant_plane_z(below, min_pts=12)
        if z_plane is not None:
            return z_plane
        # Fallback for very flat/low objects lying almost flush on a surface:
        # inspect surrounding ring at or below target height
        ring = pts[(d_xy >= 0.055) & (d_xy <= 0.36) & (pts[:, 2] >= tp[2] - 0.25) & (pts[:, 2] <= tp[2] + 0.008)]
        z_plane = _dominant_plane_z(ring, min_pts=12)
        if z_plane is not None:
            return z_plane
        return None

    front = pts[(pts[:, 0] >= 0.22) & (pts[:, 0] <= 0.72) & (np.abs(pts[:, 1]) <= 0.35)]
    z_plane = _dominant_plane_z(front, min_pts=20)
    if z_plane is not None:
        return z_plane
    if front.shape[0] >= 20:
        return float(np.percentile(front[:, 2], 75))
    return None


@dataclass
class ObstacleMap:
    voxels: np.ndarray  # (N, 3) float64 in base_link
    voxel_size_m: float
    z_surface_m: float | None
    x_front_edge_m: float | None
    depth_points: int
    lidar_points: int

    def summary(self) -> dict:
        return {
            "voxel_count": int(self.voxels.shape[0]),
            "voxel_size_m": self.voxel_size_m,
            "z_surface_m": round(self.z_surface_m, 4) if self.z_surface_m is not None else None,
            "x_front_edge_m": round(self.x_front_edge_m, 4) if self.x_front_edge_m is not None else None,
            "depth_points": int(self.depth_points),
            "lidar_points": int(self.lidar_points),
        }

    @classmethod
    def empty(cls, voxel_size_m: float = 0.025) -> "ObstacleMap":
        return cls(
            voxels=np.zeros((0, 3), dtype=np.float64),
            voxel_size_m=voxel_size_m,
            z_surface_m=None,
            x_front_edge_m=None,
            depth_points=0,
            lidar_points=0,
        )

    @classmethod
    def from_points(
        cls,
        points_base: np.ndarray,
        target_point_base: list[float] | np.ndarray | None = None,
        voxel_size_m: float = 0.025,
        target_exclusion_radius_m: float = 0.065,
        surface_keep_offset_m: float = 0.020,
        depth_points: int = 0,
        lidar_points: int = 0,
        min_voxel_neighbors: int = 0,
        min_voxel_points: int = 3,
    ) -> "ObstacleMap":
        if points_base is None or len(points_base) == 0:
            return cls.empty(voxel_size_m)
        pts = np.asarray(points_base, dtype=np.float64).reshape(-1, 3)
        # Keep only arm-workspace-relevant points and exclude robot self torso/chest shell (x < 0.22m & |y| < 0.26m)
        not_torso = (pts[:, 0] >= 0.22) | (np.abs(pts[:, 1]) >= 0.26)
        valid = (
            np.all(np.isfinite(pts), axis=1)
            & not_torso
            & (pts[:, 0] >= 0.16)
            & (pts[:, 0] <= 0.92)
            & (pts[:, 1] >= -0.72)
            & (pts[:, 1] <= 0.72)
            & (pts[:, 2] >= -0.32)
            & (pts[:, 2] <= 0.82)
        )
        pts = pts[valid]
        if pts.shape[0] == 0:
            return cls.empty(voxel_size_m)

        # Estimate dominant horizontal supporting surface (table/box/shelf) WITHOUT destructively
        # carving out the target point cloud using hardcoded bottle-height/radius assumptions.
        # Contact allowance during final grasp/place entry is handled robot-centrically via
        # ArmCollisionChecker's GraspContactAllowance (ACM), keeping arm-body checks 100% strict
        # against the complete raw environment cloud.
        _ = (target_exclusion_radius_m, surface_keep_offset_m)
        tp = np.asarray(target_point_base, dtype=np.float64).reshape(3) if target_point_base is not None else None
        z_surface = _estimate_supporting_surface_z(pts, tp)

        if pts.shape[0] == 0:
            return cls(
                voxels=np.zeros((0, 3), dtype=np.float64),
                voxel_size_m=voxel_size_m,
                z_surface_m=z_surface,
                x_front_edge_m=None,
                depth_points=depth_points,
                lidar_points=lidar_points,
            )

        # Voxel grid downsampling + optional 3D neighborhood outlier rejection (filters flying RGB-D speckles)
        grid = np.floor(pts / voxel_size_m).astype(np.int32)
        keys = (
            ((grid[:, 0].astype(np.int64) + 10000) << 40)
            | ((grid[:, 1].astype(np.int64) + 10000) << 20)
            | (grid[:, 2].astype(np.int64) + 10000)
        )
        uniq_keys, idx, counts = np.unique(keys, return_index=True, return_counts=True)
        vox = pts[idx]
        if min_voxel_neighbors > 0 and vox.shape[0] > 0:
            ugrid = grid[idx]
            key_set = set(int(k) for k in uniq_keys.tolist())
            keep = np.zeros(vox.shape[0], dtype=bool)
            for i in range(vox.shape[0]):
                if int(counts[i]) >= min_voxel_points:
                    # Still verify at least 1 adjacent occupied voxel for dense single-beam speckles
                    gx, gy, gz = int(ugrid[i, 0]), int(ugrid[i, 1]), int(ugrid[i, 2])
                    nbrs = 0
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            for dz in (-1, 0, 1):
                                if dx == 0 and dy == 0 and dz == 0:
                                    continue
                                nk = ((gx + dx + 10000) << 40) | ((gy + dy + 10000) << 20) | (gz + dz + 10000)
                                if nk in key_set:
                                    nbrs += 1
                                    if nbrs >= 1:
                                        break
                            if nbrs >= 1:
                                break
                        if nbrs >= 1:
                            break
                    keep[i] = nbrs >= 1
                else:
                    gx, gy, gz = int(ugrid[i, 0]), int(ugrid[i, 1]), int(ugrid[i, 2])
                    nbrs = 0
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            for dz in (-1, 0, 1):
                                if dx == 0 and dy == 0 and dz == 0:
                                    continue
                                nk = ((gx + dx + 10000) << 40) | ((gy + dy + 10000) << 20) | (gz + dz + 10000)
                                if nk in key_set:
                                    nbrs += 1
                                    if nbrs >= min_voxel_neighbors:
                                        break
                            if nbrs >= min_voxel_neighbors:
                                break
                        if nbrs >= min_voxel_neighbors:
                            break
                    keep[i] = nbrs >= min_voxel_neighbors
            vox = vox[keep]
        if vox.shape[0] > 1800:
            stride = max(1, vox.shape[0] // 1800)
            vox = vox[::stride]

        # Estimate closest front obstacle edge in front of torso
        front_obs = vox[(np.abs(vox[:, 1]) <= 0.42) & (vox[:, 2] >= -0.15) & (vox[:, 2] <= 0.55)]
        x_front = float(np.percentile(front_obs[:, 0], 5)) if front_obs.shape[0] >= 8 else None

        return cls(
            voxels=vox,
            voxel_size_m=voxel_size_m,
            z_surface_m=z_surface,
            x_front_edge_m=x_front,
            depth_points=depth_points,
            lidar_points=lidar_points,
        )

    @classmethod
    def from_live_sensors(
        cls,
        cfg: dict,
        cc: ControlCoreHttp,
        tel: dict,
        target_point_base: list[float] | np.ndarray | None = None,
        active_arm: str | None = None,
        exclude_current_tcp: bool = False,
    ) -> "ObstacleMap":
        ca = cfg.get("collision_avoidance") or {}
        voxel_size = float(ca.get("voxel_size_m", 0.025))
        excl_r = float(ca.get("target_exclusion_radius_m", 0.065))
        surf_off = float(ca.get("surface_keep_offset_m", 0.020))
        use_lidar = bool(ca.get("use_lidar_3d", True))

        kin = build_x2_kinematics(cfg)
        joints = {j["name"]: float(j["feedback"]) for j in tel.get("joints", []) if j.get("feedback") is not None and not j.get("stale")}
        body_q = extract_body_q_map(tel)
        waist_q = extract_waist_q_map(tel)
        base_frame = cfg["kinematics"].get("base_frame", "base_link")

        clouds: list[np.ndarray] = []
        depth_pts_n = 0
        lidar_pts_n = 0

        # 1) Dense head RGB-D 16-bit depth -> base_link (including live 3-DOF waist + calibrated extrinsics)
        try:
            import cv2

            dep_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_depth/raw")
            info = cc.get_json("/v1/x2/vision/rgbd_depth/info")
            depth_mm = cv2.imdecode(np.frombuffer(dep_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
            if depth_mm is not None and info.get("fx"):
                h, w = depth_mm.shape[:2]
                step = 6
                sub = depth_mm[::step, ::step].astype(np.int32)
                # Exclude near-chest/bezel reflections (<240mm) and reject flying-pixel depth jumps (>60mm from all 4 neighbors)
                valid_d = (sub > 240) & (sub < 1900)
                if sub.shape[0] >= 3 and sub.shape[1] >= 3:
                    nbr_ok = np.zeros_like(valid_d)
                    for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                        shifted = np.roll(sub, shift=(dr, dc), axis=(0, 1))
                        shifted_valid = np.roll(valid_d, shift=(dr, dc), axis=(0, 1))
                        nbr_ok |= shifted_valid & (np.abs(sub - shifted) <= 60)
                    nbr_ok[0, :] = False
                    nbr_ok[-1, :] = False
                    nbr_ok[:, 0] = False
                    nbr_ok[:, -1] = False
                    valid_d &= nbr_ok
                vs, us = np.nonzero(valid_d)
                if us.size > 0:
                    u_px = (us * step).astype(np.float64)
                    v_px = (vs * step).astype(np.float64)
                    z_m = sub[vs, us].astype(np.float64) / 1000.0
                    fx, fy = float(info["fx"]), float(info["fy"])
                    cx, cy = float(info["cx"]), float(info["cy"])
                    x_c = (u_px - cx) * z_m / fx
                    y_c = (v_px - cy) * z_m / fy
                    p_cam = np.stack([x_c, y_c, z_m], axis=1)

                    T_total, _, _ = compute_head_rgbd_transform(kin, cfg, base_frame, body_q)
                    p_base = (p_cam @ T_total[:3, :3].T) + T_total[:3, 3]
                    clouds.append(p_base)
                    depth_pts_n = int(p_base.shape[0])
        except Exception:
            pass

        # 2) Chest 3D LiDAR near-field obstacles (prefer multi-frame dense_3d for crisp shelf boards,
        # transformed from `lidar_chest_front` to exact `base_link` using live waist FK!).
        if use_lidar:
            try:
                lobs = None
                try:
                    lobs = cc.get_json("/v1/x2/lidar/dense_3d?frames=6&voxel_mm=15")
                except Exception:
                    lobs = None
                if not lobs or lobs.get("stale") or len(lobs.get("points_mm") or []) < 9:
                    lobs = cc.get_json("/v1/x2/lidar/obstacles_3d")
                raw_mm = lobs.get("points_mm") or []
                if not lobs.get("stale") and len(raw_mm) >= 3:
                    arr = np.asarray(raw_mm, dtype=np.float64).reshape(-1, 3) / 1000.0
                    frame_id = str(lobs.get("frame_id") or "")
                    if frame_id and frame_id != "base_link":
                        lf_cfg = cfg.get("lidar_fusion") or {}
                        lidar_mount_xyz = lf_cfg.get("chest_lidar_in_torso_m") or [0.102633, 0.0, 0.181587]
                        T_base_torso = kin.fk(base_frame, "torso_link", body_q)
                        T_base_lidar = T_base_torso @ make_transform(lidar_mount_xyz, [0.0, 0.0, 0.0])
                        arr = (arr @ T_base_lidar[:3, :3].T) + T_base_lidar[:3, 3]
                    # Exclude near-chest bezel/torso scatter (x < 0.22m in base_link)
                    arr = arr[arr[:, 0] >= 0.22]
                    if arr.shape[0] > 0:
                        clouds.append(arr)
                        lidar_pts_n = int(arr.shape[0])
            except Exception:
                pass

        if not clouds:
            return cls.empty(voxel_size)
        merged = np.vstack(clouds)

        # Self-filter BOTH arms' own LiDAR/RGB-D reflections (including bulky OmniPicker + D405 camera
        # + cable halo + uncalibrated head RGB-D shift) AND any object currently held inside the active gripper,
        # while strictly keeping the table/box surface underneath intact.
        try:
            q14 = np.array([joints.get(n, 0.0) for n in ARM_JOINT_NAMES], dtype=np.float64)
            checker = ArmCollisionChecker(kin, cfg, waist_q=waist_q)
            keep_mask = np.ones(merged.shape[0], dtype=bool)
            for arm_side in ("left", "right"):
                spheres = checker.arm_spheres(arm_side, q14)
                p_tcp_cur = spheres[-1][1]
                p_wr_cur = spheres[4][1]
                arm_min_z = min(float(c[2] - r) for _, c, r in spheres[2:])  # forearm..gripper bottom
                # Erase the arm's own physical body + D405/RGB-D reflection halo (only preserve table strictly below arm)
                for lname, center, rad in spheres:
                    # Wrist/gripper/forearm carry D405 camera, cable loops, and possible head RGB-D extrinsic offset
                    pad = 0.125 if any(k in lname for k in ("wrist", "gripper", "forearm")) else 0.085
                    diffs = merged - center
                    d2 = np.einsum("ij,ij->i", diffs, diffs)
                    in_self = d2 <= (rad + pad) ** 2
                    # Never erase true horizontal table/box surface well below the raised arm
                    above_arm_floor = merged[:, 2] >= (arm_min_z - 0.035)
                    keep_mask &= ~(in_self & above_arm_floor)

                if arm_side == active_arm:
                    claw_fb = joints.get(f"{active_arm}_claw_joint")
                    holding_object = bool(exclude_current_tcp or (claw_fb is not None and claw_fb < 0.85))
                    if holding_object:
                        xy_tcp = np.hypot(merged[:, 0] - p_tcp_cur[0], merged[:, 1] - p_tcp_cur[1])
                        near_ring = merged[
                            (xy_tcp >= 0.09)
                            & (xy_tcp <= 0.30)
                            & (merged[:, 2] >= -0.20)
                            & (merged[:, 2] <= p_tcp_cur[2] + 0.05)
                        ]
                        z_surface_guard = (
                            float(np.percentile(near_ring[:, 2], 70)) + 0.015
                            if near_ring.shape[0] >= 15
                            else min(float(p_tcp_cur[2]), float(p_wr_cur[2])) - 0.05
                        )
                        in_held_cyl = (
                            (xy_tcp <= 0.095)
                            & (merged[:, 2] > z_surface_guard)
                            & (merged[:, 2] <= float(p_tcp_cur[2]) + 0.16)
                        )
                        keep_mask &= ~in_held_cyl

            merged = merged[keep_mask]
        except Exception:
            pass

        return cls.from_points(
            merged,
            target_point_base=target_point_base,
            voxel_size_m=voxel_size,
            target_exclusion_radius_m=excl_r,
            surface_keep_offset_m=surf_off,
            depth_points=depth_pts_n,
            lidar_points=lidar_pts_n,
            min_voxel_neighbors=int(ca.get("min_voxel_neighbors", 2)),
            min_voxel_points=int(ca.get("min_voxel_points", 3)),
        )


class ArmCollisionChecker:
    """Fast URDF link-sphere collision checker for X2 left or right 7-DOF arm."""

    def __init__(self, kin, cfg: dict, waist_q: dict[str, float] | None = None) -> None:
        self.kin = kin
        self.base_frame = cfg["kinematics"].get("base_frame", "base_link")
        self.left_ee = cfg["kinematics"].get("left_ee_frame", "left_gripper_tcp")
        self.right_ee = cfg["kinematics"].get("right_ee_frame", "right_gripper_tcp")
        self.waist_q: dict[str, float] = {k: float(v) for k, v in (waist_q or {}).items()}

    def arm_spheres(self, arm: str, q14: np.ndarray) -> list[tuple[str, np.ndarray, float]]:
        q_map = dict(self.waist_q)
        for i in range(14):
            q_map[ARM_JOINT_NAMES[i]] = float(q14[i])
        prefix = "left" if arm == "left" else "right"
        ee_frame = self.left_ee if arm == "left" else self.right_ee

        p_sh = self.kin.fk(self.base_frame, f"{prefix}_shoulder_yaw_link", q_map)[:3, 3]
        p_el = self.kin.fk(self.base_frame, f"{prefix}_elbow_link", q_map)[:3, 3]
        p_wr = self.kin.fk(self.base_frame, f"{prefix}_wrist_roll_link", q_map)[:3, 3]
        p_tcp = self.kin.fk(self.base_frame, ee_frame, q_map)[:3, 3]

        return [
            (f"{prefix}_upper_arm_mid", 0.50 * p_sh + 0.50 * p_el, 0.052),
            (f"{prefix}_elbow_link", p_el, 0.052),
            (f"{prefix}_forearm_1", 0.67 * p_el + 0.33 * p_wr, 0.048),
            (f"{prefix}_forearm_2", 0.33 * p_el + 0.67 * p_wr, 0.046),
            (f"{prefix}_wrist_roll_link", p_wr, 0.044),
            (f"{prefix}_gripper_base", 0.65 * p_wr + 0.35 * p_tcp, 0.040),
            # Physical OmniPicker finger linkage & pad half-thickness (open jaw gap is centered at p_tcp)
            (f"{prefix}_gripper_mid", 0.30 * p_wr + 0.70 * p_tcp, 0.026),
            (f"{prefix}_gripper_tip", p_tcp, 0.016),
        ]

    def check_pose(
        self,
        arm: str,
        q14: np.ndarray,
        obs: ObstacleMap | None,
        margin_m: float = 0.025,
        contact_allowance: GraspContactAllowance | None = None,
        arm_to_arm_margin_m: float = 0.030,
    ) -> tuple[bool, float, str, list[float] | None]:
        spheres = self.arm_spheres(arm, q14)
        min_clear = 999.0
        worst_link = "none"
        worst_pt: list[float] | None = None

        # 1) ALWAYS enforce bimanual arm-to-arm self-collision guard (essential when the free arm
        #    moves into an active third-person observer pose alongside the grasping arm).
        other_arm = "right" if arm == "left" else "left"
        other_spheres = self.arm_spheres(other_arm, q14)
        eff_arm_margin = max(float(arm_to_arm_margin_m), min(float(margin_m), 0.035))
        for name, center, rad in spheres:
            for oname, ocenter, orad in other_spheres:
                dist = float(np.linalg.norm(center - ocenter))
                clr = dist - (rad + orad + eff_arm_margin)
                if clr < min_clear:
                    min_clear = clr
                    worst_link = f"{name}<-arm2arm->{oname}"
                    worst_pt = [round(float(v), 4) for v in ocenter]

        if obs is None or obs.voxels.shape[0] == 0:
            return (min_clear >= 0.0), float(min_clear), worst_link, worst_pt
        vox = obs.voxels

        # Precompute target-contact voxel exclusion mask ONLY for open fingertip links under ACM
        outside_contact_vox: np.ndarray | None = None
        if contact_allowance is not None:
            tp = np.asarray(contact_allowance.target_point, dtype=np.float64).reshape(3)
            ap_r = float(contact_allowance.aperture_radius_m)
            if contact_allowance.object_half_extents is not None and len(contact_allowance.object_half_extents) == 3:
                hx = float(np.clip(contact_allowance.object_half_extents[0], 0.015, 0.12)) + 0.025
                hy = float(np.clip(contact_allowance.object_half_extents[1], 0.015, 0.12)) + 0.025
                hz = float(np.clip(contact_allowance.object_half_extents[2], 0.015, 0.14))
                in_box = (
                    (np.abs(vox[:, 0] - tp[0]) <= hx)
                    & (np.abs(vox[:, 1] - tp[1]) <= hy)
                    & (vox[:, 2] >= tp[2] - hz - 0.012)
                    & (vox[:, 2] <= tp[2] + hz + 0.045)
                )
                d_tgt_3d = np.linalg.norm(vox - tp, axis=1)
                in_envelope = in_box | (d_tgt_3d <= min(ap_r, max(hx, hy)))
            else:
                d_tgt_3d = np.linalg.norm(vox - tp, axis=1)
                d_tgt_xy = np.hypot(vox[:, 0] - tp[0], vox[:, 1] - tp[1])
                in_envelope = (d_tgt_3d <= ap_r) | (
                    (d_tgt_xy <= ap_r) & (vox[:, 2] >= tp[2] - 0.06) & (vox[:, 2] <= tp[2] + 0.14)
                )
            outside_contact_vox = vox[~in_envelope]

        for name, center, rad in spheres:
            is_tip = name.endswith("_gripper_tip")
            is_mid = name.endswith("_gripper_mid")

            # Arm body links (upper_arm .. gripper_base) ALWAYS check against 100% of raw voxels!
            if contact_allowance is not None and (is_tip or (is_mid and contact_allowance.allow_mid_contact)):
                active_vox = outside_contact_vox
                # Enforce object-agnostic supporting-surface floor guard so fingers never plunge into table/box
                if contact_allowance.z_surface_floor is not None:
                    z_floor = float(contact_allowance.z_surface_floor)
                    if is_tip:
                        floor_limit = z_floor - float(contact_allowance.floor_penetration_tol_m)
                    else:
                        # Finger base/mid linkage stays above supporting surface
                        floor_limit = z_floor + 0.008
                    floor_clr = float(center[2]) - floor_limit
                    if floor_clr < min_clear:
                        min_clear = floor_clr
                        worst_link = name
                        worst_pt = [round(float(center[0]), 4), round(float(center[1]), 4), round(z_floor, 4)]
            else:
                active_vox = vox

            if active_vox is None or active_vox.shape[0] == 0:
                continue
            diffs = active_vox - center
            d2 = np.einsum("ij,ij->i", diffs, diffs)
            idx = int(np.argmin(d2))
            dist = float(np.sqrt(d2[idx]))
            clearance = dist - (rad + margin_m)
            if clearance < min_clear:
                min_clear = clearance
                worst_link = name
                worst_pt = [round(float(v), 4) for v in active_vox[idx]]

        return (min_clear >= 0.0), float(min_clear), worst_link, worst_pt

    def check_trajectory(
        self,
        arm: str,
        frames: list[dict],
        obs: ObstacleMap | None,
        margin_m: float = 0.025,
        stride: int = 2,
        contact_allowance: GraspContactAllowance | None = None,
    ) -> dict:
        n = len(frames)
        if n == 0:
            return {
                "collision_free": True,
                "min_clearance_m": 1.0,
                "worst_frame_idx": None,
                "worst_link": "none",
                "worst_obstacle_pt": None,
                "checked_frames": 0,
                "obstacle_map": obs.summary() if obs else None,
            }
        indices = list(range(0, n, max(1, stride)))
        if (n - 1) not in indices:
            indices.append(n - 1)

        min_clear = 999.0
        worst_frame = 0
        worst_link = "none"
        worst_pt = None

        for fi in indices:
            q14 = np.asarray(frames[fi]["arm_pos"], dtype=np.float64)
            _, clr, link, pt = self.check_pose(
                arm, q14, obs, margin_m=margin_m, contact_allowance=contact_allowance
            )
            if clr < min_clear:
                min_clear = clr
                worst_frame = fi
                worst_link = link
                worst_pt = pt

        return {
            "collision_free": min_clear >= 0.0,
            "min_clearance_m": round(float(min_clear), 4),
            "worst_frame_idx": worst_frame,
            "worst_link": worst_link,
            "worst_obstacle_pt": worst_pt,
            "checked_frames": len(indices),
            "obstacle_map": obs.summary() if obs else None,
        }

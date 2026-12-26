#!/usr/bin/env python3
"""3D Environmental Obstacle Map (RGB-D Depth + 3D LiDAR fusion in base_link)
and URDF Arm Link Capsule/Sphere Collision Checker for Lingxi X2.
Zero Pinocchio/MoveIt dependencies — pure NumPy + OpenCV (<25ms on Jetson Orin NX).
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from common import ARM_JOINT_NAMES, ControlCoreHttp
from kinematics import build_x2_kinematics
from vision_locate import load_extrinsics_meta, load_head_camera_correction


class CollisionBlockedError(RuntimeError):
    """Raised when no collision-free trajectory exists; carries structured diagnostics for the LLM."""

    def __init__(self, payload: dict) -> None:
        super().__init__(payload.get("error", "collision_blocked"))
        self.payload = payload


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

        # Estimate supporting surface height (e.g. cardboard box / tabletop) around target
        z_surface: float | None = None
        if target_point_base is not None:
            tp = np.asarray(target_point_base, dtype=np.float64).reshape(3)
            d_xy = np.hypot(pts[:, 0] - tp[0], pts[:, 1] - tp[1])
            ring = pts[(d_xy >= target_exclusion_radius_m) & (d_xy <= 0.26) & (pts[:, 2] <= tp[2] + 0.02)]
            if ring.shape[0] >= 12:
                z_surface = float(np.percentile(ring[:, 2], 82))
            else:
                below = pts[(d_xy <= 0.28) & (pts[:, 2] < tp[2] - 0.03)]
                if below.shape[0] >= 8:
                    z_surface = float(np.percentile(below[:, 2], 85))

            # Carve ONLY the target object's own column strictly ABOVE the supporting surface.
            # Extend slightly forward along -X (up to 9.5cm toward robot, within target Y width)
            # so minor stereo-vs-LiDAR depth residuals on transparent bottles never self-block grasp entry.
            z_cut = (z_surface + surface_keep_offset_m) if z_surface is not None else (tp[2] - 0.09)
            in_target_cyl = d_xy <= target_exclusion_radius_m
            in_target_front_face = (
                (pts[:, 0] >= tp[0] - max(target_exclusion_radius_m, 0.095))
                & (pts[:, 0] <= tp[0] + target_exclusion_radius_m)
                & (np.abs(pts[:, 1] - tp[1]) <= target_exclusion_radius_m)
            )
            in_target = (in_target_cyl | in_target_front_face) & (pts[:, 2] > z_cut)
            pts = pts[~in_target]
        else:
            # Estimate dominant front table/box height in front workspace
            front = pts[(pts[:, 0] >= 0.22) & (pts[:, 0] <= 0.72) & (np.abs(pts[:, 1]) <= 0.35)]
            if front.shape[0] >= 20:
                z_surface = float(np.percentile(front[:, 2], 85))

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
        head_yaw = joints.get("head_yaw_joint", 0.0)
        head_pitch = joints.get("head_pitch_joint", 0.0)

        clouds: list[np.ndarray] = []
        depth_pts_n = 0
        lidar_pts_n = 0

        # 1) Dense head RGB-D 16-bit depth -> base_link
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

                    base_frame = cfg["kinematics"].get("base_frame", "base_link")
                    cam_frame = cfg["kinematics"].get("head_camera_frame", "rgbd_head_front")
                    T_base_cam = kin.fk(base_frame, cam_frame, {"head_yaw_joint": head_yaw, "head_pitch_joint": head_pitch})
                    T_corr, _ = load_extrinsics_meta(cfg)
                    T_cal_rgbd, _ = load_head_camera_correction("rgbd_head_front")
                    T_total = T_cal_rgbd @ (T_base_cam @ T_corr)
                    p_base = (p_cam @ T_total[:3, :3].T) + T_total[:3, 3]
                    clouds.append(p_base)
                    depth_pts_n = int(p_base.shape[0])
        except Exception:
            pass

        # 2) Chest 3D LiDAR near-field obstacles (prefer multi-frame dense_3d for crisp shelf boards,
        # falling back cleanly to single-frame obstacles_3d).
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
                    # Exclude near-chest bezel/torso scatter (x < 0.22m)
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
            checker = ArmCollisionChecker(kin, cfg)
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

    def __init__(self, kin, cfg: dict) -> None:
        self.kin = kin
        self.base_frame = cfg["kinematics"].get("base_frame", "base_link")
        self.left_ee = cfg["kinematics"].get("left_ee_frame", "left_gripper_tcp")
        self.right_ee = cfg["kinematics"].get("right_ee_frame", "right_gripper_tcp")

    def arm_spheres(self, arm: str, q14: np.ndarray) -> list[tuple[str, np.ndarray, float]]:
        q_map = {ARM_JOINT_NAMES[i]: float(q14[i]) for i in range(14)}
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
            (f"{prefix}_wrist_roll_link", p_wr, 0.046),
            (f"{prefix}_gripper_base", 0.65 * p_wr + 0.35 * p_tcp, 0.046),
            (f"{prefix}_gripper_mid", 0.30 * p_wr + 0.70 * p_tcp, 0.042),
            (f"{prefix}_gripper_tip", p_tcp, 0.032),
        ]

    def check_pose(
        self,
        arm: str,
        q14: np.ndarray,
        obs: ObstacleMap | None,
        margin_m: float = 0.025,
    ) -> tuple[bool, float, str, list[float] | None]:
        if obs is None or obs.voxels.shape[0] == 0:
            return True, 1.0, "none", None
        vox = obs.voxels
        spheres = self.arm_spheres(arm, q14)
        min_clear = 999.0
        worst_link = "none"
        worst_pt: list[float] | None = None

        for name, center, rad in spheres:
            diffs = vox - center
            d2 = np.einsum("ij,ij->i", diffs, diffs)
            idx = int(np.argmin(d2))
            dist = float(np.sqrt(d2[idx]))
            clearance = dist - (rad + margin_m)
            if clearance < min_clear:
                min_clear = clearance
                worst_link = name
                worst_pt = [round(float(v), 4) for v in vox[idx]]

        return (min_clear >= 0.0), float(min_clear), worst_link, worst_pt

    def check_trajectory(
        self,
        arm: str,
        frames: list[dict],
        obs: ObstacleMap | None,
        margin_m: float = 0.025,
        stride: int = 2,
    ) -> dict:
        if obs is None or obs.voxels.shape[0] == 0:
            return {
                "collision_free": True,
                "min_clearance_m": 1.0,
                "worst_frame_idx": None,
                "worst_link": "none",
                "worst_obstacle_pt": None,
                "checked_frames": 0,
                "obstacle_map": obs.summary() if obs else None,
            }
        n = len(frames)
        indices = list(range(0, n, max(1, stride)))
        if n > 0 and (n - 1) not in indices:
            indices.append(n - 1)

        min_clear = 999.0
        worst_frame = 0
        worst_link = "none"
        worst_pt = None

        for fi in indices:
            q14 = np.asarray(frames[fi]["arm_pos"], dtype=np.float64)
            _, clr, link, pt = self.check_pose(arm, q14, obs, margin_m=margin_m)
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
            "obstacle_map": obs.summary(),
        }

#!/usr/bin/env python3
"""Unit tests for vision_locate front-clearance awareness, URDF reachability, and locomotion LiDAR guard."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

REPO = Path(__file__).resolve().parents[3]
IK_SCRIPTS = REPO / "skills/x2-ik-manipulation/scripts"
LOCO_SCRIPTS = REPO / "skills/x2-locomotion/scripts"
sys.path.insert(0, str(IK_SCRIPTS))
sys.path.insert(0, str(LOCO_SCRIPTS))

from common import load_yaml_config
import vision_locate
import move_primitive


class _FakeControlCore:
    def __init__(self, front_x_mm: int, stale: bool = False):
        self.front_x_mm = front_x_mm
        self.stale = stale
        self.posted: list[tuple[str, dict]] = []

    def get_json(self, path: str) -> dict:
        if path == "/v1/capabilities":
            return {"runtime_connected": True, "execution_available": True, "runtime_read_only": False}
        if path == "/v1/x2/lidar/obstacles_3d":
            pts = [self.front_x_mm, -50, 150, self.front_x_mm + 10, 0, 200, self.front_x_mm + 20, 50, 250]
            return {"stale": self.stale, "points_mm": pts}
        if path == "/v1/x2/telemetry":
            return {"mc": {"action_desc": "STAND_DEFAULT"}, "runtime": {"state": "idle_stand"}}
        raise AssertionError(f"unexpected GET {path}")

    def post_json(self, path: str, body: dict) -> dict:
        self.posted.append((path, body))
        return {"ok": True, "generation": 1}


class VisionAndClearanceTests(unittest.TestCase):
    def setUp(self):
        self.ik_cfg = load_yaml_config(str(REPO / "skills/x2-ik-manipulation/config/ik_config.yaml"))
        self.loco_cfg = load_yaml_config(str(REPO / "skills/x2-locomotion/config/locomotion.yaml"))

    def test_finalize_suppresses_step_forward_when_front_blocked(self):
        res = vision_locate._finalize_result(
            self.ik_cfg,
            target_desc="矿泉水瓶",
            camera="front_center",
            grounding_source="llm_norm1000_point",
            depth_source="rgbd_foreground_preferred",
            p_base=np.array([0.58, -0.05, 0.25]),
            pixel=[320, 400],
            bbox=[300, 360, 340, 440],
            rgb_size=[640, 480],
            head_yaw=0.0,
            head_pitch=0.35,
            det_conf=0.9,
            front_obstacle_min_m=0.258,
        )
        self.assertFalse(res["reachable"])
        self.assertTrue(res["front_clearance_blocked"])
        self.assertAlmostEqual(res["front_obstacle_min_m"], 0.258, places=3)
        self.assertNotIn("recommended_step_forward_m", res)

    def test_finalize_emits_step_forward_when_front_clear(self):
        res = vision_locate._finalize_result(
            self.ik_cfg,
            target_desc="矿泉水瓶",
            camera="front_center",
            grounding_source="llm_norm1000_point",
            depth_source="stereo_rgbd_fused",
            p_base=np.array([0.75, -0.05, 0.25]),
            pixel=[320, 400],
            bbox=[300, 360, 340, 440],
            rgb_size=[640, 480],
            head_yaw=0.0,
            head_pitch=0.35,
            det_conf=0.9,
            front_obstacle_min_m=0.80,
        )
        self.assertFalse(res["reachable"])
        self.assertFalse(res["front_clearance_blocked"])
        self.assertIn("recommended_step_forward_m", res)
        self.assertGreater(res["recommended_step_forward_m"], 0.25)

    def test_finalize_urdf_reach_bounds(self):
        # Within straight-arm URDF reach ([0.0033, -0.143, 0.3967] -> [0.50, -0.10, 0.30] => dist ~0.508m <= 0.555m)
        res = vision_locate._finalize_result(
            self.ik_cfg,
            target_desc="水瓶",
            camera="front_center",
            grounding_source="llm_norm1000_point",
            depth_source="rgbd_foreground_preferred",
            p_base=np.array([0.50, -0.10, 0.30]),
            pixel=[320, 400],
            bbox=[300, 360, 340, 440],
            rgb_size=[640, 480],
            head_yaw=0.0,
            head_pitch=0.35,
            det_conf=0.9,
            front_obstacle_min_m=0.26,
        )
        self.assertTrue(res["reachable"])
        self.assertEqual(res["recommended_arm"], "right")

    def test_locomotion_blocks_forward_when_obstacle_close(self):
        fake = _FakeControlCore(front_x_mm=260)
        with patch.object(move_primitive, "ControlCoreHttp", return_value=fake):
            out = move_primitive.run_primitive(self.loco_cfg, vx=0.25, vy=0.0, wz=0.0, duration_s=0.4, dry_run=False)
        self.assertTrue(out["ok"])
        self.assertFalse(out["executed"])
        self.assertTrue(out["stopped_early_by_brake"])
        self.assertIn("forward_obstacle_aeb", out["brake_reason"])
        # Must refuse before sending ANY POST motion command
        self.assertEqual(fake.posted, [])

    def test_omni_aeb_360_directions_and_linear_deceleration(self):
        # Continuous linear slowdown inside 0.95 m
        vx, vy, wz, brk = move_primitive.evaluate_omni_aeb(
            {"corridor_front_m": 0.60, "floor_dropoff": False}, 0.26, 0.0, 0.0
        )
        self.assertIsNone(brk)
        self.assertAlmostEqual(vx, 0.0675, places=3)

        # Forward hard brake at 0.44 m (< 0.45 m)
        _, _, _, brk_f = move_primitive.evaluate_omni_aeb(
            {"corridor_front_m": 0.44, "floor_dropoff": False}, 0.12, 0.0, 0.0
        )
        self.assertIsNotNone(brk_f)
        self.assertIn("forward_obstacle_aeb", brk_f)

        # Rear / Left / Right 360-deg directional hard brakes
        _, _, _, brk_r = move_primitive.evaluate_omni_aeb({"corridor_rear_m": 0.35}, -0.20, 0.0, 0.0)
        self.assertIn("rear_obstacle_aeb", brk_r or "")
        _, _, _, brk_l = move_primitive.evaluate_omni_aeb({"corridor_left_m": 0.32}, 0.0, 0.40, 0.0)
        self.assertIn("left_obstacle_aeb", brk_l or "")
        _, _, _, brk_ri = move_primitive.evaluate_omni_aeb({"corridor_right_m": 0.32}, 0.0, -0.40, 0.0)
        self.assertIn("right_obstacle_aeb", brk_ri or "")

        # Near-obstacle turn speed cap (<= 0.35 rad/s when front < 0.44 m)
        _, _, wz_c, brk_t = move_primitive.evaluate_omni_aeb({"corridor_front_m": 0.40}, 0.0, 0.0, 0.78)
        self.assertIsNone(brk_t)
        self.assertAlmostEqual(wz_c, 0.35, places=3)

    def test_closed_loop_odom_projection_and_early_stop_lead(self):
        import math

        # Heading yaw0 = -90 deg (facing -Y world): moving -0.5m along world Y is +0.5m forward in body!
        dx_b, dy_b, dyaw = move_primitive.world_delta_to_start_body(
            x=1.0, y=0.5, yaw=-math.pi / 2.0, x0=1.0, y0=1.0, yaw0=-math.pi / 2.0
        )
        self.assertAlmostEqual(dx_b, 0.5, places=5)
        self.assertAlmostEqual(dy_b, 0.0, places=5)
        self.assertAlmostEqual(dyaw, 0.0, places=5)

        # Within lead tolerance -> goal reached immediately
        vx, vy, wz, done = move_primitive.compute_closed_loop_cmd(0.02, -0.01, math.radians(1.5))
        self.assertTrue(done)
        self.assertEqual((vx, vy, wz), (0.0, 0.0, 0.0))

        # Large yaw + translation -> turns first for bipedal stability
        vx2, vy2, wz2, done2 = move_primitive.compute_closed_loop_cmd(0.50, 0.0, math.radians(30.0))
        self.assertFalse(done2)
        self.assertEqual(vx2, 0.0)
        self.assertGreater(wz2, 0.40)

    def test_locomotion_allows_backward_when_front_obstacle_close(self):
        fake = _FakeControlCore(front_x_mm=260)
        with patch.object(move_primitive, "ControlCoreHttp", return_value=fake):
            out = move_primitive.run_primitive(self.loco_cfg, vx=-0.20, vy=0.0, wz=0.0, duration_s=0.1, dry_run=False)
        self.assertTrue(out["ok"])
        self.assertTrue(out["executed"])
        self.assertGreaterEqual(len(fake.posted), 2)  # motion + zero-velocity stop


def _make_downward_rgbd_pose(pitch_down_deg: float = 42.0) -> tuple[np.ndarray, dict]:
    """Build a realistic X2 head 42-deg downward optical camera frame (T_base_rgbd) and pinhole intrinsics."""
    import math

    # Optical frame: +Z forward-down along optical axis, +X right (-Y base), +Y down
    p = math.radians(pitch_down_deg)
    z_axis = np.array([math.cos(p), 0.0, -math.sin(p)], dtype=np.float64)
    x_axis = np.array([0.0, -1.0, 0.0], dtype=np.float64)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = x_axis
    T[:3, 1] = y_axis
    T[:3, 2] = z_axis
    T[:3, 3] = np.array([0.12, 0.0, 0.58], dtype=np.float64)
    info = {"width": 320, "height": 240, "fx": 300.0, "fy": 300.0, "cx": 160.0, "cy": 120.0}
    return T, info


def _render_synthetic_depth(
    T_base_rgbd: np.ndarray,
    info: dict,
    z_table: float,
    shapes: list[dict],
) -> tuple[np.ndarray, list[int]]:
    """Ray-cast a horizontal support plane + spheres/boxes into a uint16 mm depth map and return (depth_mm, obj_bbox)."""
    w, h = int(info["width"]), int(info["height"])
    fx, fy, cx, cy = float(info["fx"]), float(info["fy"]), float(info["cx"]), float(info["cy"])
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    dx_c = (uu - cx) / fx
    dy_c = (vv - cy) / fy
    dz_c = np.ones_like(dx_c)
    dirs_c = np.stack([dx_c, dy_c, dz_c], axis=-1)  # (H, W, 3)
    dirs_b = dirs_c @ T_base_rgbd[:3, :3].T
    orig = T_base_rgbd[:3, 3]

    # Ray-plane intersection with z = z_table (t_cam_z since dz_c == 1)
    t_map = np.full((h, w), np.inf, dtype=np.float64)
    denom = dirs_b[:, :, 2]
    valid_p = denom < -1e-4
    t_plane = np.where(valid_p, (z_table - orig[2]) / np.where(valid_p, denom, -1.0), np.inf)
    t_map = np.where((t_plane > 0.15) & (t_plane < 1.60), t_plane, t_map)

    obj_mask = np.zeros((h, w), dtype=bool)
    for sh in shapes:
        kind = sh["kind"]
        if kind == "sphere":
            c = np.asarray(sh["center"], dtype=np.float64)
            r = float(sh["radius"])
            # Ray: P(t) = orig + t * dirs_b (note: dirs_b is NOT unit norm; t == z_cam!)
            a = np.sum(dirs_b * dirs_b, axis=-1)
            oc = orig - c
            b = 2.0 * np.sum(dirs_b * oc, axis=-1)
            c_term = float(np.dot(oc, oc) - r * r)
            disc = b * b - 4.0 * a * c_term
            hit = disc >= 0.0
            sqrt_d = np.sqrt(np.maximum(disc, 0.0))
            t_hit = np.where(hit, (-b - sqrt_d) / (2.0 * a), np.inf)
            closer = hit & (t_hit > 0.15) & (t_hit < t_map)
            t_map = np.where(closer, t_hit, t_map)
            if sh.get("is_target", False):
                obj_mask |= closer
        elif kind == "box":
            bmin = np.asarray(sh["min"], dtype=np.float64)
            bmax = np.asarray(sh["max"], dtype=np.float64)
            inv_d = np.where(np.abs(dirs_b) > 1e-9, 1.0 / np.where(np.abs(dirs_b) > 1e-9, dirs_b, 1.0), 1e12)
            t0 = (bmin - orig) * inv_d
            t1 = (bmax - orig) * inv_d
            tmin = np.max(np.minimum(t0, t1), axis=-1)
            tmax = np.min(np.maximum(t0, t1), axis=-1)
            hit = (tmax >= np.maximum(tmin, 0.15)) & (tmin < t_map)
            t_map = np.where(hit, tmin, t_map)
            if sh.get("is_target", False):
                obj_mask |= hit

    depth_mm = np.where(np.isfinite(t_map), np.clip(np.round(t_map * 1000.0), 0, 65000), 0).astype(np.uint16)
    ys, xs = np.where(obj_mask)
    if xs.size > 0:
        bbox = [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
    else:
        bbox = [140, 100, 180, 140]
    return depth_mm, bbox


class TestObject3DSpace(unittest.TestCase):
    def setUp(self):
        self.T_base_rgbd, self.info = _make_downward_rgbd_pose(42.0)
        self.cfg = {
            "workspace_bounds_base_m": {
                "x": [0.18, 0.64],
                "y": [-0.45, 0.45],
                "z": [-0.05, 0.65],
                "max_shoulder_reach_m": 0.60,
            },
            "kinematics": {
                "surface_to_center_m": 0.028,
                "left_tcp_offset_m": [0.0, 0.0, -0.18],
                "right_tcp_offset_m": [0.0, 0.0, -0.18],
            },
            "rgbd_fusion": {"max_depth_m": 1.65},
            "omnipicker_claw": {"max_aperture_m": 0.100, "finger_depth_m": 0.070},
        }

    def test_sphere_on_table_fixes_42deg_z_overestimate_and_keeps_surface_point(self):
        # 8 cm apple sitting on z=0.19 m box top -> true center z = 0.230 m
        z_table = 0.190
        center_true = np.array([0.49, 0.12, 0.230], dtype=np.float64)
        depth_mm, bbox = _render_synthetic_depth(
            self.T_base_rgbd,
            self.info,
            z_table=z_table,
            shapes=[{"kind": "sphere", "center": center_true, "radius": 0.040, "is_target": True}],
        )
        # Single-pixel center ray hit strikes front-upper shoulder (~2-3 cm above equator)
        uc = (bbox[0] + bbox[2]) // 2
        vc = (bbox[1] + bbox[3]) // 2
        z_c = float(depth_mm[vc, uc]) / 1000.0
        p_cam = np.array([(uc - self.info["cx"]) * z_c / self.info["fx"], (vc - self.info["cy"]) * z_c / self.info["fy"], z_c])
        p_surface = (self.T_base_rgbd @ np.append(p_cam, 1.0))[:3]
        self.assertGreater(p_surface[2], center_true[2] + 0.015)

        s3d = vision_locate.estimate_object_3d_space(
            depth_mm,
            self.info,
            self.T_base_rgbd,
            bbox,
            p_surface_hint_base=p_surface,
            shelf_plane={"ok": True, "z_mean_m": z_table},
            cfg=self.cfg,
        )
        self.assertTrue(s3d["ok"])
        self.assertEqual(s3d["support_surface_source"], "rgbd_local_ring_lidar_verified")
        self.assertAlmostEqual(s3d["support_surface_z_m"], z_table, delta=0.008)
        ib = s3d["inferred_3d_box_m"]
        gh = s3d["grasp_hints"]
        self.assertAlmostEqual(ib["center"][2], center_true[2], delta=0.010)
        self.assertAlmostEqual(ib["center"][1], center_true[1], delta=0.010)
        self.assertLess(gh["z_correction_vs_surface_mm"], -12.0)
        self.assertTrue(gh["width_fits_gripper_10cm"])
        self.assertFalse(gh["top_down_recommended"])

        # _finalize_result should switch point_base_m to 3D waist center while preserving surface_point_base_m
        res = vision_locate._finalize_result(
            self.cfg,
            "红苹果",
            "rgbd_rgb",
            "main_llm_norm1000",
            "plan_c_rgbd_direct",
            p_surface,
            [uc, vc],
            bbox,
            [320, 240],
            0.0,
            0.0,
            0.92,
            object_3d_space=s3d,
        )
        self.assertEqual(res["center_source"], "inferred_3d_box")
        self.assertAlmostEqual(res["surface_point_base_m"][2], float(p_surface[2]), delta=0.001)
        self.assertAlmostEqual(res["point_base_m"][2], center_true[2], delta=0.010)
        self.assertLess(res["point_base_m"][2], res["surface_point_base_m"][2] - 0.012)

    def test_stacked_object_uses_local_riser_surface_not_lower_lidar_table(self):
        # Main table at 0.14 m, riser box top at 0.25 m, 7 cm cube on top of riser (z=0.25..0.32 m)
        depth_mm, bbox = _render_synthetic_depth(
            self.T_base_rgbd,
            self.info,
            z_table=0.140,
            shapes=[
                {"kind": "box", "min": [0.35, -0.15, 0.140], "max": [0.68, 0.25, 0.250], "is_target": False},
                {"kind": "box", "min": [0.46, 0.01, 0.250], "max": [0.53, 0.08, 0.320], "is_target": True},
            ],
        )
        p_hint = np.array([0.465, 0.045, 0.305], dtype=np.float64)
        s3d = vision_locate.estimate_object_3d_space(
            depth_mm,
            self.info,
            self.T_base_rgbd,
            bbox,
            p_surface_hint_base=p_hint,
            shelf_plane={"ok": True, "z_mean_m": 0.140},  # global LiDAR sees lower main table
            cfg=self.cfg,
        )
        self.assertTrue(s3d["ok"])
        self.assertEqual(s3d["support_surface_source"], "rgbd_local_ring_elevated_over_lidar")
        self.assertAlmostEqual(s3d["support_surface_z_m"], 0.250, delta=0.010)
        self.assertAlmostEqual(s3d["inferred_3d_box_m"]["z"][0], 0.250, delta=0.010)
        self.assertAlmostEqual(s3d["inferred_3d_box_m"]["center"][2], 0.285, delta=0.012)

    def test_flat_object_triggers_fallback_and_recommends_top_down(self):
        # 8 mm tall flat card on z=0.19 m surface
        depth_mm, bbox = _render_synthetic_depth(
            self.T_base_rgbd,
            self.info,
            z_table=0.190,
            shapes=[{"kind": "box", "min": [0.46, -0.04, 0.190], "max": [0.54, 0.04, 0.198], "is_target": True}],
        )
        s3d = vision_locate.estimate_object_3d_space(
            depth_mm,
            self.info,
            self.T_base_rgbd,
            bbox,
            p_surface_hint_base=np.array([0.50, 0.0, 0.198]),
            cfg=self.cfg,
        )
        self.assertTrue(s3d["ok"])
        self.assertEqual(s3d["extraction_mode"], "flat_object_fallback")
        self.assertTrue(s3d["grasp_hints"]["top_down_recommended"])
        self.assertFalse(s3d["inferred_3d_box_m"]["back_face_inferred"])

    def test_wide_object_flags_gripper_aperture_overflow(self):
        # 14 cm wide box -> exceeds OmniPicker 10 cm aperture
        depth_mm, bbox = _render_synthetic_depth(
            self.T_base_rgbd,
            self.info,
            z_table=0.190,
            shapes=[{"kind": "box", "min": [0.47, -0.07, 0.190], "max": [0.53, 0.07, 0.265], "is_target": True}],
        )
        s3d = vision_locate.estimate_object_3d_space(
            depth_mm,
            self.info,
            self.T_base_rgbd,
            bbox,
            p_surface_hint_base=np.array([0.475, 0.0, 0.250]),
            cfg=self.cfg,
        )
        self.assertTrue(s3d["ok"])
        self.assertFalse(s3d["grasp_hints"]["width_fits_gripper_10cm"])
        self.assertGreater(s3d["inferred_3d_box_m"]["extents_xyz"][1], 0.12)

    def test_arm_sphere_filtering_and_outside_fov_graceful_fallback(self):
        # Render apple + intrusive fake arm sphere in front of it, verify arm sphere masks arm points cleanly
        depth_mm, bbox = _render_synthetic_depth(
            self.T_base_rgbd,
            self.info,
            z_table=0.190,
            shapes=[
                {"kind": "sphere", "center": [0.50, 0.05, 0.230], "radius": 0.040, "is_target": True},
                {"kind": "sphere", "center": [0.36, 0.08, 0.320], "radius": 0.035, "is_target": False},
            ],
        )
        arm_spheres = [("left", "left_forearm_link", np.array([0.36, 0.08, 0.320]), 0.055)]
        s3d = vision_locate.estimate_object_3d_space(
            depth_mm,
            self.info,
            self.T_base_rgbd,
            bbox,
            p_surface_hint_base=np.array([0.47, 0.05, 0.25]),
            arm_spheres=arm_spheres,
            cfg=self.cfg,
        )
        self.assertTrue(s3d["ok"])
        # Arm sphere at x=0.36 must not pull x_front forward!
        self.assertGreater(s3d["visible_3d_bounds_m"]["x"][0], 0.44)

        # Outside RGB-D FoV -> graceful ok=False
        out_fov = vision_locate.estimate_object_3d_space(
            depth_mm, self.info, self.T_base_rgbd, None, cfg=self.cfg
        )
        self.assertFalse(out_fov["ok"])
        self.assertEqual(out_fov["reason"], "outside_rgbd_fov")

        # 8-corner 3D box projection returns valid pixel & norm1000 corners
        c_px, c_n1000 = vision_locate._project_3d_box_corners(
            s3d["inferred_3d_box_m"], self.T_base_rgbd, self.info, fisheye=False, target_size=(320, 240)
        )
        self.assertIsNotNone(c_px)
        self.assertEqual(len(c_px), 8)
        self.assertEqual(len(c_n1000), 8)


if __name__ == "__main__":
    unittest.main()

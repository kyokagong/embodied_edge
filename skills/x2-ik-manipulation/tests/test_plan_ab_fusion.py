#!/usr/bin/env python3
"""Unit tests for Plan A (Virtual-Pinhole Neural Stereo) + Plan B (Multi-Frame E1R LiDAR Fusion)."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest
import numpy as np

REPO = Path(__file__).resolve().parents[3]
IK_SCRIPTS = REPO / "skills/x2-ik-manipulation/scripts"
sys.path.insert(0, str(IK_SCRIPTS))

import lidar_fusion
import neural_stereo


class PlanABFusionTests(unittest.TestCase):
    def test_virtual_pinhole_shifts_for_eye_level_and_high_shelves(self):
        # Straight-ahead centered target -> stays near standard center
        P_center = neural_stereo.build_virtual_pinhole_matrix(
            out_w=736, out_h=480, fov_h_deg=88.0, target_dir_rect=np.array([0.0, 0.0, 1.0])
        )
        self.assertAlmostEqual(P_center[0, 0], P_center[1, 1], places=4)
        self.assertAlmostEqual(P_center[0, 2], 368.0, places=3)
        self.assertAlmostEqual(P_center[1, 2], 240.0, places=3)

        # High/eye-level target (negative y in optical frame -> upward ray) shifts cy downward
        # so the upward target projects near vertical center of the 480x736 virtual pinhole crop.
        d_up = np.array([0.05, -0.45, 1.0], dtype=np.float64)
        P_up = neural_stereo.build_virtual_pinhole_matrix(
            out_w=736, out_h=480, fov_h_deg=88.0, target_dir_rect=d_up
        )
        v_proj = P_up[1, 1] * (d_up[1] / d_up[2]) + P_up[1, 2]
        self.assertGreater(P_up[1, 2], 240.0 + 100.0)
        self.assertGreater(v_proj, 120.0)
        self.assertLess(v_proj, 360.0)

    def test_ransac_shelf_plane_recovers_eye_level_shelf_amid_outliers(self):
        rng = np.random.default_rng(123)
        # Eye-level shelf at z = 0.52m in base_link, x in [0.45, 0.75], y in [-0.30, 0.30]
        xs = rng.uniform(0.45, 0.75, size=140)
        ys = rng.uniform(-0.30, 0.30, size=140)
        zs = 0.52 + rng.normal(0.0, 0.004, size=140)
        shelf_pts = np.column_stack([xs, ys, zs])

        # Add vertical shelf back wall + bottle points as outliers
        wall_pts = np.column_stack(
            [np.full(50, 0.78), rng.uniform(-0.3, 0.3, 50), rng.uniform(0.52, 0.85, 50)]
        )
        bottle_pts = np.column_stack(
            [rng.uniform(0.54, 0.60, 25), rng.uniform(-0.03, 0.03, 25), rng.uniform(0.54, 0.72, 25)]
        )
        cloud = np.vstack([shelf_pts, wall_pts, bottle_pts])

        plane = lidar_fusion.fit_support_plane_ransac(cloud, center_xy_hint=(0.58, 0.0), z_max_hint=0.62)
        self.assertTrue(plane["ok"])
        self.assertAlmostEqual(plane["z_mean_m"], 0.52, delta=0.01)
        self.assertGreater(plane["normal"][2], 0.99)
        self.assertAlmostEqual(plane["x_front_edge_m"], 0.46, delta=0.03)

    def test_bottom_ray_plane_intersection_recovers_transparent_bottle_base(self):
        plane = {"ok": True, "normal": [0.0, 0.0, 1.0], "d": -0.30}
        origin = np.array([0.06, 0.0, 0.60], dtype=np.float64)
        # Target stands on shelf at (0.56, -0.05, 0.30), waist at z = 0.40
        p_base_true = np.array([0.56, -0.05, 0.30], dtype=np.float64)
        p_waist_true = np.array([0.56, -0.05, 0.40], dtype=np.float64)
        bot_dir = (p_base_true - origin) / np.linalg.norm(p_base_true - origin)
        waist_dir = (p_waist_true - origin) / np.linalg.norm(p_waist_true - origin)

        hit = lidar_fusion.intersect_bottom_ray_with_plane(origin, bot_dir, origin, waist_dir, plane)
        self.assertTrue(hit["ok"])
        self.assertAlmostEqual(hit["p_contact_base_m"][0], 0.56, delta=0.002)
        self.assertAlmostEqual(hit["p_contact_base_m"][1], -0.05, delta=0.002)
        self.assertAlmostEqual(hit["z_shelf_m"], 0.30, delta=0.002)

        # Upward ray (high shelf above camera) must be cleanly rejected instead of blowing up
        up_dir = np.array([0.95, 0.0, 0.31], dtype=np.float64)
        up_dir /= np.linalg.norm(up_dir)
        hit_up = lidar_fusion.intersect_bottom_ray_with_plane(origin, up_dir, origin, up_dir, plane)
        self.assertFalse(hit_up["ok"])

    def test_lidar_ray_cone_locks_foreground_bottle_and_excludes_shelf_and_backwall(self):
        origin = np.array([0.06, 0.04, 0.60], dtype=np.float64)
        # Eye-level bottle at x=0.58, y=0.04, z=0.60 (same height as camera -> purely horizontal ray!)
        ray_dir = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        rng = np.random.default_rng(7)

        bottle = np.column_stack(
            [
                rng.normal(0.58, 0.008, size=18),
                rng.normal(0.04, 0.012, size=18),
                rng.normal(0.60, 0.015, size=18),
            ]
        )
        back_wall = np.column_stack(
            [
                rng.normal(0.86, 0.008, size=30),
                rng.normal(0.04, 0.015, size=30),
                rng.normal(0.60, 0.020, size=30),
            ]
        )
        shelf_surface = np.column_stack(
            [
                rng.uniform(0.45, 0.75, size=30),
                rng.normal(0.04, 0.015, size=30),
                rng.normal(0.50, 0.003, size=30),
            ]
        )
        pts = np.vstack([bottle, back_wall, shelf_surface])
        res = lidar_fusion.extract_lidar_ray_target_depth(pts, origin, ray_dir, z_shelf_m=0.50)
        self.assertTrue(res["ok"])
        # Expected t = 0.58 - 0.06 = 0.52 m
        self.assertAlmostEqual(res["t_m"], 0.52, delta=0.015)
        self.assertGreaterEqual(res["inliers"], 12)

    def test_plan_ab_joint_fusion_modes(self):
        # 1) Agreement within 4.5cm -> inverse-variance weighted fusion
        f_agree = lidar_fusion.fuse_stereo_and_lidar_depth(
            {"ok": True, "t_m": 0.562, "score": 0.90, "spread_m": 0.008, "neural_stereo": True, "depth_source": "plan_a_fast_foundationstereo_trt"},
            {"ok": True, "t_m": 0.578, "score": 0.85, "inliers": 14, "spread_m": 0.012},
        )
        self.assertTrue(f_agree["ok"])
        self.assertEqual(f_agree["depth_source"], "plan_ab_neural_stereo_lidar_fused")
        self.assertGreater(f_agree["t_m"], 0.562)
        self.assertLess(f_agree["t_m"], 0.578)

        # 2) Transparent bottle stereo bleed-through (stereo=1.45m, LiDAR=0.55m) -> LiDAR rescues!
        f_bleed = lidar_fusion.fuse_stereo_and_lidar_depth(
            {"ok": True, "t_m": 1.45, "score": 0.65, "spread_m": 0.03, "neural_stereo": False, "depth_source": "stereo_dense_sgbm_wls"},
            {"ok": True, "t_m": 0.55, "score": 0.86, "inliers": 12, "spread_m": 0.014},
        )
        self.assertTrue(f_bleed["ok"])
        self.assertEqual(f_bleed["depth_source"], "plan_b_lidar_rescued_transparent")
        self.assertAlmostEqual(f_bleed["t_m"], 0.55, places=3)

        # 3) E1R penetrated glass bottle to back wall (LiDAR=0.92m), high-conf neural stereo locked on bottle (0.58m)
        f_neural = lidar_fusion.fuse_stereo_and_lidar_depth(
            {"ok": True, "t_m": 0.58, "score": 0.91, "spread_m": 0.010, "neural_stereo": True, "depth_source": "plan_a_fast_foundationstereo_trt"},
            {"ok": True, "t_m": 0.92, "score": 0.78, "inliers": 9, "spread_m": 0.018},
        )
        self.assertTrue(f_neural["ok"])
        self.assertEqual(f_neural["depth_source"], "plan_a_neural_stereo_over_lidar_bleed")
        self.assertAlmostEqual(f_neural["t_m"], 0.58, places=3)

        # 4) Both stereo and LiDAR cone failed on crystal-clear bottle, shelf plane bottom-ray rescues
        f_plane = lidar_fusion.fuse_stereo_and_lidar_depth(
            {"ok": False, "score": 0.30},
            {"ok": False, "inliers": 1},
            plane_hit={"ok": True, "t_m": 0.61, "cos_incidence": 0.42},
        )
        self.assertTrue(f_plane["ok"])
        self.assertEqual(f_plane["depth_source"], "plan_b_shelf_plane_ray_rescue")
        self.assertAlmostEqual(f_plane["t_m"], 0.61, places=3)

        # 5) All modalities fail -> fail-closed
        f_fail = lidar_fusion.fuse_stereo_and_lidar_depth({"ok": False}, {"ok": False}, plane_hit={"ok": False})
        self.assertFalse(f_fail["ok"])
        self.assertIsNone(f_fail["t_m"])

    def test_fetch_dense_lidar_cloud_applies_T_base_lidar_transform(self):
        class _FakeCC:
            def get_json(self, path):
                pts = [[400, 0, 0], [410, 10, 0], [420, -10, 0], [430, 0, 20], [440, 10, 20], [450, -10, 20], [460, 0, 40]]
                return {"ok": True, "stale": False, "frames_used": 6, "voxel_m": 0.012, "points_mm": [c for p in pts for c in p]}

        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = [0.1026, 0.0, 0.3367]
        res = lidar_fusion.fetch_dense_lidar_cloud(_FakeCC(), T_base_lidar=T)
        self.assertTrue(res["ok"])
        self.assertTrue(res["transformed_to_base_link"])
        self.assertEqual(res["frames_used"], 6)
        self.assertAlmostEqual(float(res["points"][0, 0]), 0.5026, delta=1e-3)
        self.assertAlmostEqual(float(res["points"][0, 2]), 0.3367, delta=1e-3)


if __name__ == "__main__":
    unittest.main()

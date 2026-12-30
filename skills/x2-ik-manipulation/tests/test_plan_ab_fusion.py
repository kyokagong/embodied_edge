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
        # Verify exact horizontal-XY upright projection (old 3D dot-product overestimated by +5..7 cm!)
        expected_t_waist = float(np.linalg.norm(p_waist_true - origin))
        self.assertAlmostEqual(hit["t_m"], expected_t_waist, delta=0.002)
        self.assertLess(hit["lateral_err_m"], 0.002)

        # Steep tabletop geometry (camera z=0.60, bottle base z=0.15, waist z=0.25 at x=0.45): must stay < 2mm!
        plane_low = {"ok": True, "normal": [0.0, 0.0, 1.0], "d": -0.15}
        p_b_low = np.array([0.45, 0.0, 0.15], dtype=np.float64)
        p_w_low = np.array([0.45, 0.0, 0.25], dtype=np.float64)
        d_b_low = (p_b_low - origin) / np.linalg.norm(p_b_low - origin)
        d_w_low = (p_w_low - origin) / np.linalg.norm(p_w_low - origin)
        hit_low = lidar_fusion.intersect_bottom_ray_with_plane(origin, d_b_low, origin, d_w_low, plane_low)
        self.assertTrue(hit_low["ok"])
        self.assertAlmostEqual(hit_low["t_m"], float(np.linalg.norm(p_w_low - origin)), delta=0.002)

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

    def test_baseline_axis_virtual_pitch_rotation_preserves_epipolar_and_centers_tabletop(self):
        # Tabletop ray 48 deg downward in factory rectified left frame
        d_table = np.array([0.04, 1.11, 1.0], dtype=np.float64)
        R_x, theta = neural_stereo.compute_virtual_pitch_rotation(d_table)
        self.assertGreater(theta, 0.75)
        # Baseline vector [B, 0, 0] MUST be strictly invariant under R_x(theta)
        b_vec = np.array([0.0582, 0.0, 0.0], dtype=np.float64)
        np.testing.assert_allclose(R_x @ b_vec, b_vec, atol=1e-12)
        # Rotated target direction has y' ~= 0 so cy stays centered at H/2 with zero stretch
        d_rot = R_x @ d_table
        self.assertAlmostEqual(float(d_rot[1]), 0.0, places=6)
        P_v = neural_stereo.build_virtual_pinhole_matrix(out_w=480, out_h=320, fov_h_deg=56.0, target_dir_rect=d_rot)
        self.assertAlmostEqual(P_v[1, 2], 160.0, places=3)
        self.assertGreater(P_v[0, 0], 440.0)  # ~451 px focal length at 56 deg FoV

    def test_subpixel_local_epipolar_shift_estimation(self):
        h, w = 240, 320
        y = np.arange(h, dtype=np.float32)[:, None]
        # Synthetic textured vertical profile shifted by +1.5 px in right image
        prof_l = 128.0 + 60.0 * np.sin(2.0 * np.pi * y / 28.0) + 25.0 * np.cos(2.0 * np.pi * y / 13.0)
        prof_r = 128.0 + 60.0 * np.sin(2.0 * np.pi * (y - 1.5) / 28.0) + 25.0 * np.cos(2.0 * np.pi * (y - 1.5) / 13.0)
        img_l = np.broadcast_to(prof_l, (h, w)).astype(np.uint8)
        img_r = np.broadcast_to(prof_r, (h, w)).astype(np.uint8)
        dv_sub, corr, _ = neural_stereo.estimate_local_vertical_epipolar_shift(img_l, img_r, center_uv=(160, 120), max_dv=4)
        self.assertGreater(corr, 0.90)
        self.assertAlmostEqual(dv_sub, 1.5, delta=0.25)

    def test_low_photo_neural_stereo_never_overrides_lidar_and_trimodal_consensus_rejects_outlier(self):
        # 1) Low photometric neural stereo (hallucinated smooth output) MUST let LiDAR anchor even if spread is tiny
        f_low_photo = lidar_fusion.fuse_stereo_and_lidar_depth(
            {
                "ok": True,
                "t_m": 0.68,
                "score": 0.82,
                "photo_consistency": 0.32,
                "spread_m": 0.008,
                "neural_stereo": True,
                "depth_source": "plan_a_fast_foundationstereo_trt",
            },
            {"ok": True, "t_m": 0.58, "score": 0.85, "inliers": 12, "spread_m": 0.012},
        )
        self.assertTrue(f_low_photo["ok"])
        self.assertEqual(f_low_photo["depth_source"], "plan_ab_lidar_anchored_foreground")
        self.assertLess(abs(f_low_photo["t_m"] - 0.58), 0.03)

        # 2) Tri-modal 3-way agreement -> gold-standard tri-modal fusion
        f_tri = lidar_fusion.fuse_stereo_and_lidar_depth(
            {"ok": True, "t_m": 0.515, "score": 0.90, "photo_consistency": 0.85, "spread_m": 0.009, "neural_stereo": True},
            {"ok": True, "t_m": 0.525, "score": 0.85, "inliers": 14, "spread_m": 0.012},
            rgbd_res={"ok": True, "t_m": 0.520, "score": 0.91, "spread_m": 0.007},
        )
        self.assertTrue(f_tri["ok"])
        self.assertEqual(f_tri["depth_source"], "plan_abc_tri_modal_fused")
        self.assertAlmostEqual(f_tri["t_m"], 0.520, delta=0.006)

        # 3) Tri-modal 2-of-3 consensus rejects biased stereo outlier when RGB-D + LiDAR agree!
        f_cons = lidar_fusion.fuse_stereo_and_lidar_depth(
            {"ok": True, "t_m": 0.640, "score": 0.84, "photo_consistency": 0.45, "spread_m": 0.010, "neural_stereo": True},
            {"ok": True, "t_m": 0.525, "score": 0.84, "inliers": 12, "spread_m": 0.013},
            rgbd_res={"ok": True, "t_m": 0.518, "score": 0.90, "spread_m": 0.008},
        )
        self.assertTrue(f_cons["ok"])
        self.assertEqual(f_cons["depth_source"], "plan_abc_consensus_rgbd_lidar")
        self.assertEqual(f_cons["rejected_outlier"], "stereo")
        self.assertAlmostEqual(f_cons["t_m"], 0.520, delta=0.008)

    def test_waist_fk_consistency_tcp_guard_and_probe_jsonl(self):
        import json
        import os
        import tempfile
        from common import READY_PICK_ARM_POSE, append_probe_jsonl, load_yaml_config
        from ik_solver import X2ArmIKSolver
        from obstacle_map import ObstacleMap

        cfg = load_yaml_config(str(REPO / "skills/x2-ik-manipulation/config/ik_config.yaml"))
        q_seed = np.array(READY_PICK_ARM_POSE, dtype=np.float64)

        # Live waist_pitch=0.08 rad shifts TCP by ~36mm in Z compared to zero-waist; IK with waist_q must match < 2mm
        wq = {"waist_yaw_joint": 0.0, "waist_pitch_joint": 0.08, "waist_roll_joint": 0.0}
        s0 = X2ArmIKSolver(cfg)
        sw = X2ArmIKSolver(cfg, waist_q=wq)
        p0 = s0.fk_tcp("right", q_seed)[:3, 3]
        pw = sw.fk_tcp("right", q_seed)[:3, 3]
        self.assertGreater(abs(float(pw[2] - p0[2])), 0.015)

        p_goal = pw + np.array([0.08, 0.0, 0.03])
        q_sol, pos_err, _ = sw.solve_arm_pose("right", p_goal, None, q_seed)
        self.assertLess(pos_err, 0.002)
        np.testing.assert_allclose(sw.fk_tcp("right", q_sol)[:3, 3], p_goal, atol=0.002)

        # Uncalibrated calibration YAML must NOT overwrite ik_config.yaml's measured -0.18m TCP!
        with tempfile.TemporaryDirectory() as td:
            old_cal = os.environ.get("EMBODIED_EDGE_CALIBRATION_DIR")
            old_probe = os.environ.get("EMBODIED_EDGE_PROBE_DIR")
            os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = td
            os.environ["EMBODIED_EDGE_PROBE_DIR"] = td
            try:
                (Path(td) / "head_cameras_extrinsics.yaml").write_text(
                    "calibrated: false\ntcp_offsets_m:\n  left: [0.0, 0.0, -0.14]\n  right: [0.0, 0.0, -0.14]\n",
                    encoding="utf-8",
                )
                s_check = X2ArmIKSolver(cfg)
                j_tcp = s_check.kin.joints_by_child["right_gripper_tcp"]
                self.assertAlmostEqual(float(j_tcp.origin_T[2, 3]), -0.18, places=4)

                # Probe writer appends valid JSONL line
                pf = append_probe_jsonl("x2_locate_probe.jsonl", {"schema": "test", "ok": True, "diff_mm": 12.3})
                self.assertIsNotNone(pf)
                lines = Path(pf).read_text(encoding="utf-8").strip().splitlines()
                self.assertEqual(len(lines), 1)
                rec = json.loads(lines[0])
                self.assertEqual(rec["schema"], "test")
                self.assertAlmostEqual(rec["diff_mm"], 12.3)
            finally:
                if old_cal is None:
                    os.environ.pop("EMBODIED_EDGE_CALIBRATION_DIR", None)
                else:
                    os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = old_cal
                if old_probe is None:
                    os.environ.pop("EMBODIED_EDGE_PROBE_DIR", None)
                else:
                    os.environ["EMBODIED_EDGE_PROBE_DIR"] = old_probe

        # ObstacleMap transforms raw lidar_chest_front frame_id points into base_link (+0.1026 X, +0.3367 Z)
        xs, ys = np.meshgrid(np.linspace(0.30, 0.55, 16), np.linspace(-0.20, 0.20, 18))
        raw_lidar_pts = np.stack([xs.ravel(), ys.ravel(), np.full(xs.size, -0.10)], axis=1)
        pts_mm = (raw_lidar_pts * 1000.0).round().astype(int).ravel().tolist()

        class _LidarOnlyCC:
            def get_bytes(self, _path):
                raise RuntimeError("no rgbd")

            def get_json(self, path):
                if "dense_3d" in path or "obstacles_3d" in path:
                    return {"stale": False, "frame_id": "lidar_chest_front", "points_mm": pts_mm}
                raise RuntimeError(path)

        tel_zero = {"joints": [{"name": "waist_pitch_joint", "feedback": 0.0, "stale": False}]}
        obs_l = ObstacleMap.from_live_sensors(cfg, _LidarOnlyCC(), tel_zero)
        self.assertGreater(obs_l.voxels.shape[0], 10)
        # Raw z=-0.10m in lidar_chest_front -> +0.2367m in base_link!
        self.assertAlmostEqual(float(np.median(obs_l.voxels[:, 2])), 0.2367, delta=0.015)


if __name__ == "__main__":
    unittest.main()

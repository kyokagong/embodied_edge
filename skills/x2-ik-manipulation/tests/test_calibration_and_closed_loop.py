#!/usr/bin/env python3
"""Unit tests for dynamic hand-eye calibration, gravity-sag closed-loop trim, and wrist D405 servoing."""
from __future__ import annotations

import os
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

REPO = Path(__file__).resolve().parents[3]
IK_SCRIPTS = REPO / "skills/x2-ik-manipulation/scripts"
sys.path.insert(0, str(IK_SCRIPTS))

from common import ARM_URDF_LIMITS, STOW_ARM_POSE, load_yaml_config, save_calibration_yaml
import calibrate_hand_eye
import ik_solver
import vision_locate
import wrist_servo


class CalibrationAndClosedLoopTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_yaml_config(str(REPO / "skills/x2-ik-manipulation/config/ik_config.yaml"))

    def test_kabsch_rigid_recovers_exact_transform(self):
        rng = np.random.default_rng(7)
        src = rng.uniform(-0.4, 0.6, size=(6, 3))
        th = 0.08
        R_true = np.array([[np.cos(th), -np.sin(th), 0.0], [np.sin(th), np.cos(th), 0.0], [0.0, 0.0, 1.0]])
        t_true = np.array([0.025, -0.018, 0.031])
        dst = (src @ R_true.T) + t_true
        R_est, t_est, rms = calibrate_hand_eye._kabsch_rigid(src, dst)
        self.assertLess(rms, 1e-6)
        self.assertTrue(np.allclose(R_est, R_true, atol=1e-5))
        self.assertTrue(np.allclose(t_est, t_true, atol=1e-5))

    def test_gravity_trim_ramps_monotonically_from_cmd_prev(self):
        solver = ik_solver.X2ArmIKSolver(self.cfg)
        q_des = np.array(STOW_ARM_POSE, dtype=np.float64)
        q_des[7:14] = [-0.54, -0.15, 0.0, -1.96, 0.0, 0.0, 0.0]
        p_tgt = solver.fk_tcp("right", q_des)[:3, 3]
        # Simulate real X2 gravity sag (+0.096 rad on shoulder pitch, +0.067 rad on elbow)
        q_fb = q_des.copy()
        q_fb[7] += 0.096
        q_fb[10] += 0.067

        trim = ik_solver.build_gravity_trim_sequence(
            self.cfg, "right", q_fb, q_des, q_des, p_tgt, claw_val=1.0, obstacle_map=None
        )
        self.assertTrue(trim["needed"])
        self.assertGreater(trim["tcp_err_m"], 0.03)
        seq = trim["sequence_request"]
        self.assertIsNotNone(seq)
        # First frame MUST start from q_cmd_prev (= q_des), NOT drop down to q_fb!
        f0 = np.array(seq["frames"][0]["arm_pos"])
        f_end = np.array(seq["frames"][-1]["arm_pos"])
        self.assertTrue(np.allclose(f0[7:14], q_des[7:14], atol=1e-3))
        # Shoulder pitch setpoint should move MORE negative (upward) to cancel +0.096 rad sag
        self.assertLess(f_end[7], q_des[7] - 0.05)
        for v, (lo, hi) in zip(f_end, ARM_URDF_LIMITS):
            self.assertGreaterEqual(v, lo)
            self.assertLessEqual(v, hi)

    def test_grasp_plan_exposes_closed_loop_phases_and_close_lift(self):
        plan = ik_solver.plan_grasp_sequence(
            self.cfg, arm="right", point_base=[0.46, -0.16, 0.32], q14_current=list(STOW_ARM_POSE)
        )
        self.assertIn("phases", plan)
        ph = plan["phases"]
        self.assertGreater(len(ph["to_pre_grasp_seq"]["frames"]), 2)
        self.assertGreater(len(ph["pre_to_grasp_seq"]["frames"]), 2)
        seq_cl = ik_solver.build_close_and_lift_sequence(
            self.cfg,
            arm="right",
            q_cmd_hold=ph["q_grasp"],
            qs_lift=ph["qs_lift"],
            qs_retract=ph["qs_retract"],
            max_vel=ph["effective_max_vel"],
            q_sag_offset=np.zeros(14),
        )
        self.assertGreater(len(seq_cl["frames"]), 5)

    def test_persisted_calibration_override_loads(self):
        with tempfile.TemporaryDirectory() as td:
            old = os.environ.get("EMBODIED_EDGE_CALIBRATION_DIR")
            os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = td
            try:
                save_calibration_yaml(
                    "head_cameras_extrinsics.yaml",
                    {
                        "calibrated": True,
                        "cameras": {
                            "front_center": {"translation_m": [0.015, -0.01, 0.02], "rpy_rad": [0.0, 0.0, 0.0]},
                        },
                    },
                )
                T, active = vision_locate.load_head_camera_correction("front_center")
                self.assertTrue(active)
                self.assertTrue(np.allclose(T[:3, 3], [0.015, -0.01, 0.02], atol=1e-6))
            finally:
                if old is None:
                    os.environ.pop("EMBODIED_EDGE_CALIBRATION_DIR", None)
                else:
                    os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = old

    def test_wrist_foreground_centroid_detects_object_in_roi(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("cv2 not installed in build container")

        # Synthetic 480x640 cardboard background + bright blue bottle cap/label at (360, 310)
        img = np.full((480, 640, 3), (95, 130, 165), dtype=np.uint8)
        cv2.circle(img, (360, 310), 42, (230, 90, 20), -1)
        det, conf, _ = wrist_servo._detect_foreground_centroid_in_grasp_roi(img, (320.0, 297.6))
        self.assertIsNotNone(det)
        self.assertGreater(conf, 0.55)
        self.assertLess(abs(det[0] - 360.0), 10.0)
        self.assertLess(abs(det[1] - 310.0), 10.0)

    def test_gravity_trim_checks_real_obstacle_map_without_crashing(self):
        from obstacle_map import ObstacleMap

        solver = ik_solver.X2ArmIKSolver(self.cfg)
        q_des = np.array(STOW_ARM_POSE, dtype=np.float64)
        q_des[7:14] = [-0.54, -0.15, 0.0, -1.96, 0.0, 0.0, 0.0]
        p_tgt = solver.fk_tcp("right", q_des)[:3, 3]
        q_fb = q_des.copy()
        q_fb[7] += 0.09

        # Non-empty obstacle map far from the arm -> must run check_pose cleanly and return trim sequence
        far_pts = np.array(
            [[0.65, 0.35, 0.20], [0.65, 0.36, 0.20], [0.66, 0.35, 0.20], [0.66, 0.36, 0.20], [0.65, 0.35, 0.21]] * 3,
            dtype=np.float64,
        )
        obs_far = ObstacleMap.from_points(far_pts, min_voxel_neighbors=0, min_voxel_points=1)
        self.assertGreater(obs_far.voxels.shape[0], 0)
        trim_ok = ik_solver.build_gravity_trim_sequence(
            self.cfg, "right", q_fb, q_des, q_des, p_tgt, claw_val=1.0, obstacle_map=obs_far
        )
        self.assertTrue(trim_ok["needed"])
        self.assertIsNotNone(trim_ok["sequence_request"])

        # Obstacle right on the trimmed TCP -> must cleanly return blocked_by_collision without throwing
        p_new_approx = solver.fk_tcp("right", q_des)[:3, 3]
        near_pts = np.tile(p_new_approx, (8, 1))
        obs_near = ObstacleMap.from_points(near_pts, min_voxel_neighbors=0, min_voxel_points=1)
        trim_blk = ik_solver.build_gravity_trim_sequence(
            self.cfg, "right", q_fb, q_des, q_des, p_tgt, claw_val=1.0, obstacle_map=obs_near
        )
        self.assertFalse(trim_blk["needed"])
        self.assertTrue(trim_blk.get("blocked_by_collision"))
        self.assertIsInstance(trim_blk["tcp_err_m"], float)

    def test_held_object_upward_lift_filters_self_and_bottle_while_keeping_box(self):
        from common import ARM_JOINT_NAMES
        from obstacle_map import ObstacleMap

        solver = ik_solver.X2ArmIKSolver(self.cfg)
        q_hold = np.array(STOW_ARM_POSE, dtype=np.float64)
        # Solve realistic right-arm grasp pose above box at [0.43, -0.22, 0.30]
        p_hold = np.array([0.43, -0.22, 0.30], dtype=np.float64)
        qs, err, _, _, _ = solver.solve_cartesian_segment("right", q_hold, p_hold, None, safety_margin_m=0.025)
        self.assertTrue(qs and err < 0.01)
        q_cur = qs[-1]
        p_tcp = solver.fk_tcp("right", q_cur)[:3, 3]
        p_wr = solver.checker.arm_spheres("right", q_cur)[4][1]

        # Build synthetic LiDAR cloud: box top at z=0.22 + held bottle around TCP + wrist halo
        xs, ys = np.meshgrid(np.linspace(0.28, 0.60, 12), np.linspace(-0.38, 0.15, 12))
        box_pts = np.stack([xs.ravel(), ys.ravel(), np.full(xs.size, 0.22)], axis=1)
        bottle_pts = np.array(
            [[p_tcp[0] + dx, p_tcp[1] + dy, p_tcp[2] + dz] for dx in (-0.03, 0.0, 0.03) for dy in (-0.03, 0.0, 0.03) for dz in (0.0, 0.05, 0.10)],
            dtype=np.float64,
        )
        wrist_halo = np.array(
            [[p_wr[0] + dx, p_wr[1] + dy, p_wr[2] + dz] for dx in (-0.04, 0.0, 0.04) for dy in (-0.04, 0.0, 0.04) for dz in (0.04, 0.08)],
            dtype=np.float64,
        )
        all_pts_mm = (np.vstack([box_pts, bottle_pts, wrist_halo]) * 1000.0).round().astype(int).ravel().tolist()

        class _FakeCC:
            def get_bytes(self, _path):
                raise RuntimeError("no rgbd in unit test")

            def get_json(self, path):
                if path == "/v1/x2/lidar/obstacles_3d":
                    return {"stale": False, "points_mm": all_pts_mm}
                raise RuntimeError(path)

        tel = {
            "joints": [{"name": n, "feedback": float(v), "stale": False} for n, v in zip(ARM_JOINT_NAMES, q_cur)]
            + [
                {"name": "head_yaw_joint", "feedback": 0.0, "stale": False},
                {"name": "head_pitch_joint", "feedback": 0.0, "stale": False},
                {"name": "right_claw_joint", "feedback": 0.18, "stale": False},  # closed/holding bottle!
            ]
        }
        obs = ObstacleMap.from_live_sensors(
            self.cfg, _FakeCC(), tel, target_point_base=(p_tcp + np.array([0.0, 0.0, 0.10])).tolist(),
            active_arm="right", exclude_current_tcp=True,
        )
        # Box surface must still be preserved in the obstacle map!
        self.assertGreater(obs.voxels.shape[0], 10)
        # Upward 10cm lift must succeed cleanly without self-blocking!
        plan = ik_solver.plan_reach_sequence(
            self.cfg, arm="right", point_base=None, delta_base=[0.0, 0.0, 0.10],
            q14_current=q_cur.tolist(), obstacle_map=obs,
        )
        self.assertTrue(plan["ok"])
        self.assertTrue(plan["ik_diagnostics"]["collision_check"]["collision_free"])

    def test_bottle_waist_grounding_lowers_cap_aim_to_waist(self):
        # Upright mineral water bottle bbox [600, 700, 700, 950] (h=250, w=100), cap point [650, 730] (rel_v=0.12)
        u, v, bbox, _, src = vision_locate._resolve_2d_coords(
            b"", 1000, 1000, "矿泉水瓶", None, (650.0, 730.0), (600.0, 700.0, 700.0, 950.0)
        )
        self.assertEqual(src, "main_llm_norm1000_waist_adjusted")
        self.assertEqual(u, 650)
        self.assertAlmostEqual(v, 700 + 0.58 * 250, delta=2)

        # Already-waist point [650, 860] (rel_v=0.64) must remain unchanged
        _, v2, _, _, src2 = vision_locate._resolve_2d_coords(
            b"", 1000, 1000, "矿泉水瓶", None, (650.0, 860.0), (600.0, 700.0, 700.0, 950.0)
        )
        self.assertEqual(src2, "main_llm_norm1000")
        self.assertEqual(v2, 860)

    def test_stereo_rgbd_fusion_rejects_premature_rgbd_graze_and_keeps_transparent_guard(self):
        # Case 1 (seq=461): strong near stereo on bottle label vs premature too-close RGB-D box-rim graze
        t1, src1 = vision_locate._fuse_stereo_and_rgbd_depth(0.5072, 0.68, 0.3817)
        self.assertEqual(src1, "stereo_preferred_over_rgbd_graze")
        self.assertAlmostEqual(t1, 0.5072, places=4)

        # Case 2 (seq=216): stereo bled through transparent bottle to far background (1.91m) -> keep RGB-D
        t2, src2 = vision_locate._fuse_stereo_and_rgbd_depth(1.9092, 0.413, 0.5164)
        self.assertEqual(src2, "rgbd_foreground_preferred")
        self.assertAlmostEqual(t2, 0.5164, places=4)

        # Case 3 (aligned stereo + RGB-D): agree within 5cm -> clean fusion
        t3, src3 = vision_locate._fuse_stereo_and_rgbd_depth(0.6209, 0.602, 0.6242)
        self.assertEqual(src3, "stereo_rgbd_fused")
        self.assertAlmostEqual(t3, 0.62255, places=4)

    def test_wrist_servo_skips_when_extrinsics_uncalibrated(self):
        with tempfile.TemporaryDirectory() as td:
            old = os.environ.get("EMBODIED_EDGE_CALIBRATION_DIR")
            os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = td
            try:
                save_calibration_yaml("wrist_d405_extrinsics.yaml", {"calibrated": False})
                res = wrist_servo.estimate_wrist_alignment(self.cfg, None, "right", {})
                self.assertFalse(res["applied"])
                self.assertEqual(res["reason"], "wrist_extrinsics_uncalibrated")
            finally:
                if old is None:
                    os.environ.pop("EMBODIED_EDGE_CALIBRATION_DIR", None)
                else:
                    os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = old


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Unit tests for X2 staged localization routing & precision grasp fixes (Modules A, B, C)."""
from __future__ import annotations

import os
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
import yaml

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

import lidar_fusion
import vision_locate
import wrist_measure
from common import load_yaml_config
from kinematics import build_x2_kinematics, make_transform


class TestLocalizationRoutingFixes(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_yaml_config("skills/x2-ik-manipulation/config/ik_config.yaml")
        cls.kin = build_x2_kinematics(cls.cfg)

    # ------------------------------------------------------------------
    # Module A: Legacy base_link calibration physical sanity gate
    # ------------------------------------------------------------------
    def test_module_a_rejects_legacy_76mm_base_link_calibration(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            cal_path = Path(tmp) / "head_cameras_extrinsics.yaml"
            cal_path.write_text(
                yaml.safe_dump(
                    {
                        "calibrated": True,
                        "method": "dynamic_marker_cross_camera_align",
                        "cameras": {
                            "rgbd_head_front": {
                                "translation_m": [-0.07587, -0.01373, 0.01876],
                                "rpy_rad": [0.0, 0.0, 0.0],
                            },
                            "front_center": {
                                "translation_m": [0.01483, 0.00021, -0.02123],
                                "rpy_rad": [0.0, 0.0, 0.0],
                            },
                        },
                    }
                ),
                encoding="utf-8",
            )
            old_env = os.environ.get("EMBODIED_EDGE_CALIBRATION_DIR")
            os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = tmp
            try:
                T_rgbd, is_cal_r, frame_r, rej_r = vision_locate.load_head_camera_extrinsic_spec_with_meta("rgbd_head_front")
                self.assertFalse(is_cal_r)
                self.assertEqual(rej_r, "legacy_base_link_translation_exceeds_35mm")
                self.assertTrue(np.allclose(T_rgbd, np.eye(4)))

                # Small (<35mm) front_center residual passes
                T_fc, is_cal_fc, frame_fc, rej_fc = vision_locate.load_head_camera_extrinsic_spec_with_meta("front_center")
                self.assertTrue(is_cal_fc)
                self.assertIsNone(rej_fc)
                self.assertEqual(frame_fc, "base_link")
                self.assertAlmostEqual(float(T_fc[0, 3]), 0.01483, places=5)

                # compute_head_rgbd_transform marks rejected fallback explicitly
                head_q = {"head_yaw_joint": 0.0, "head_pitch_joint": 0.0}
                _, cal_flag, src = vision_locate.compute_head_rgbd_transform(self.kin, self.cfg, "base_link", head_q)
                self.assertFalse(cal_flag)
                self.assertEqual(src, "nominal_urdf_fallback_rejected_legacy_cal")
            finally:
                if old_env is None:
                    os.environ.pop("EMBODIED_EDGE_CALIBRATION_DIR", None)
                else:
                    os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = old_env

    def test_module_a_accepts_6dof_head_pitch_link_within_box(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            cal_path = Path(tmp) / "head_cameras_extrinsics.yaml"
            cal_path.write_text(
                yaml.safe_dump(
                    {
                        "calibrated": True,
                        "method": "auto_8pt_hand_eye",
                        "extrinsics_frame": "head_pitch_link",
                        "cameras": {
                            "rgbd_head_front": {
                                "frame": "head_pitch_link",
                                "translation_m": [0.09, 0.01, 0.06],
                                "rpy_rad": [-2.3, 0.0, -1.57],
                            }
                        },
                    }
                ),
                encoding="utf-8",
            )
            old_env = os.environ.get("EMBODIED_EDGE_CALIBRATION_DIR")
            os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = tmp
            try:
                _, is_cal, frame, rej = vision_locate.load_head_camera_extrinsic_spec_with_meta("rgbd_head_front")
                self.assertTrue(is_cal)
                self.assertEqual(frame, "head_pitch_link")
                self.assertIsNone(rej)
            finally:
                if old_env is None:
                    os.environ.pop("EMBODIED_EDGE_CALIBRATION_DIR", None)
                else:
                    os.environ["EMBODIED_EDGE_CALIBRATION_DIR"] = old_env

    # ------------------------------------------------------------------
    # Module B: Hard rejection on rgbd_hit_own_arm + close-regime conflict
    # ------------------------------------------------------------------
    def test_module_b_rgbd_hit_own_arm_blocks_shelf_plane_rescue(self) -> None:
        fused = lidar_fusion.fuse_stereo_and_lidar_depth(
            stereo_res={"ok": False, "reason": "stereo_stream_offline"},
            lidar_res={"ok": False, "reason": "sparse_lidar_cone"},
            plane_hit={"ok": True, "t_m": 0.62, "cos_incidence": 0.68},
            rgbd_res={"ok": False, "in_fov": True, "reason": "rgbd_hit_own_arm", "occluding_arm": "right"},
        )
        self.assertFalse(fused["ok"])
        self.assertEqual(fused["error"], "head_view_occluded_by_arm")
        self.assertEqual(fused["occluding_arm"], "right")
        self.assertEqual(fused["recommended_next_tool"], "x2_wrist_measure_gap")
        self.assertIn("stereo", fused["degraded_modalities"])
        self.assertEqual(fused["arbitration"]["rejected_modalities"]["rgbd"], "rgbd_hit_own_arm")
        self.assertEqual(fused["arbitration"]["rejected_modalities"]["stereo"], "stereo_stream_offline")

    def test_module_b_close_regime_conflict_prefers_rgbd_without_averaging(self) -> None:
        fused = lidar_fusion.fuse_stereo_and_lidar_depth(
            stereo_res={"ok": True, "t_m": 0.562, "score": 0.88, "spread_m": 0.012, "neural_stereo": True, "photo_consistency": 0.85},
            lidar_res={"ok": False, "reason": "sparse_lidar_cone"},
            plane_hit=None,
            rgbd_res={"ok": True, "t_m": 0.490, "score": 0.86, "spread_m": 0.008},
        )
        self.assertTrue(fused["ok"])
        self.assertAlmostEqual(fused["t_m"], 0.490, places=4)
        self.assertIsNotNone(fused["conflict_warning"])
        self.assertIn("72mm", fused["conflict_warning"])
        self.assertEqual(fused["arbitration"]["regime"], "close_rgbd_authority")

    # ------------------------------------------------------------------
    # Module C: Observer tip-FK <=45mm gate replay + active_self geometry
    # ------------------------------------------------------------------
    def test_module_c_observer_gate_intercepts_all_10_bad_tip_clicks(self) -> None:
        # Replay 10 representative frames matching 2026-12-28 real probe scatter:
        # mis-clicked fingertips had tip_fk_residual=62..150mm & dy=-0.12..-0.16m,
        # while observer_depth_vs_fk_tcp stayed tightly clustered (<1cm scatter).
        p_tcp = np.array([0.380, -0.180, 0.230], dtype=np.float64)
        true_target = np.array([0.440, -0.220, 0.225], dtype=np.float64)
        true_delta = true_target - p_tcp

        bad_residuals = [62.0, 74.5, 81.0, 95.2, 108.4, 118.0, 127.6, 136.1, 144.8, 150.0]
        abs_noises = [
            [0.002, -0.001, 0.001],
            [-0.003, 0.002, -0.001],
            [0.001, 0.003, 0.000],
            [-0.002, -0.002, 0.002],
            [0.003, 0.001, -0.002],
            [-0.001, 0.002, 0.001],
            [0.002, -0.003, 0.000],
            [-0.002, 0.001, -0.001],
            [0.001, -0.002, 0.002],
            [0.000, 0.001, -0.001],
        ]

        chosen_deltas = []
        for idx, (res_mm, noise) in enumerate(zip(bad_residuals, abs_noises)):
            bad_rel = true_delta + np.array([0.03, -0.12 - 0.004 * idx, 0.02], dtype=np.float64)
            good_abs = true_delta + np.asarray(noise, dtype=np.float64)
            arb = wrist_measure.arbitrate_observer_candidates(
                p_active_tcp=p_tcp,
                d405_rel_delta_base=bad_rel,
                d405_abs_delta_base=good_abs,
                d405_target_base=p_tcp + good_abs,
                tip_fk_residual_mm=res_mm,
                tip_mad_mm=4.5,
            )
            self.assertEqual(arb["method"], "d405_observer_depth_vs_fk_tcp")
            self.assertIn("d405_same_frame_relative_depth", arb["rejected_candidates"])
            self.assertIsNotNone(arb["tip_intercept_msg"])
            chosen_deltas.append(arb["chosen_delta"])

        arr = np.asarray(chosen_deltas, dtype=np.float64)
        # All 10 outputs must stay within < 10 mm total scatter from true_delta
        max_err_mm = float(np.max(np.linalg.norm(arr - true_delta, axis=1))) * 1000.0
        self.assertLess(max_err_mm, 10.0)

    def test_module_c_observer_good_tip_fuses_and_large_conflict_never_averages(self) -> None:
        p_tcp = np.array([0.38, -0.18, 0.23], dtype=np.float64)
        rel = np.array([0.050, -0.020, 0.005], dtype=np.float64)
        abs_close = np.array([0.058, -0.016, 0.004], dtype=np.float64)  # ~9 mm diff
        arb_ok = wrist_measure.arbitrate_observer_candidates(
            p_active_tcp=p_tcp,
            d405_rel_delta_base=rel,
            d405_abs_delta_base=abs_close,
            d405_target_base=p_tcp + abs_close,
            tip_fk_residual_mm=18.0,
            tip_mad_mm=3.2,
        )
        self.assertEqual(arb_ok["method"], "d405_fused_rel_and_fk")
        self.assertEqual(arb_ok["confidence"], "high")
        self.assertTrue(np.allclose(arb_ok["chosen_delta"], 0.65 * rel + 0.35 * abs_close))

        # >30 mm conflict with tip_fk_residual=34 mm -> prefer observer_depth_vs_fk_tcp, DO NOT average
        abs_far = np.array([0.095, -0.020, 0.005], dtype=np.float64)  # 45 mm diff
        arb_conflict = wrist_measure.arbitrate_observer_candidates(
            p_active_tcp=p_tcp,
            d405_rel_delta_base=rel,
            d405_abs_delta_base=abs_far,
            d405_target_base=p_tcp + abs_far,
            tip_fk_residual_mm=34.0,
            tip_mad_mm=4.0,
        )
        self.assertEqual(arb_conflict["method"], "d405_observer_depth_vs_fk_tcp")
        self.assertTrue(np.allclose(arb_conflict["chosen_delta"], abs_far))
        self.assertIsNotNone(arb_conflict["conflict_warning"])

    def test_module_c_active_self_local_chain_invariance_and_signs(self) -> None:
        # Wrist D405 sits 12.5 cm behind TCP along camera +Z, pointing forward along base +X
        T_wrist_tcp = make_transform([0.0, 0.0, -0.18], [0.0, 0.0, 0.0])
        T_wrist_cam = make_transform([0.045, 0.0, -0.055], [np.pi, 0.0, -np.pi / 2.0])
        # Mount wrist so camera +Z points along base +X (pitch -90 deg about Y on wrist -> -Z_wrist -> +X_base)
        T_base_wrist_a = make_transform([0.30, -0.20, 0.25], [0.0, -np.pi / 2.0, 0.0])
        T_base_tcp_a = T_base_wrist_a @ T_wrist_tcp

        # Object surface is 0.22 m in front of D405 (+Z_cam), shifted +0.02 m right (+X_cam) and -0.01 m up (-Y_cam)
        p_surf_cam = np.array([0.02, -0.01, 0.22], dtype=np.float64)
        res_a = wrist_measure.compute_active_self_delta(
            p_surf_cam=p_surf_cam,
            T_wrist_cam=T_wrist_cam,
            T_wrist_tcp=T_wrist_tcp,
            T_base_tcp=T_base_tcp_a,
            surface_to_center_m=0.025,
        )

        # Verify exact geometric equivalence with full chain: T_base_cam @ p_center_cam - p_tcp
        T_base_cam_a = T_base_wrist_a @ T_wrist_cam
        p_target_expected = (T_base_cam_a @ np.append(res_a["p_center_cam"], 1.0))[:3]
        delta_expected = p_target_expected - T_base_tcp_a[:3, 3]
        self.assertTrue(np.allclose(res_a["delta_base"], delta_expected, atol=1e-6))

        # Forward gap should be positive (target is ~24.5cm from cam - 12.5cm tcp offset ≈ +120mm ahead of TCP!)
        self.assertGreater(res_a["forward_gap_mm"], 100.0)
        self.assertLess(res_a["forward_gap_mm"], 140.0)
        # Lateral offset along camera +X should be positive (+20mm + tiny ray shift)
        self.assertGreater(res_a["lateral_offset_mm"], 15.0)

        # Shift waist/shoulder translation by +15cm arbitrarily -> delta_base MUST BE 100% INVARIANT!
        T_base_wrist_b = T_base_wrist_a.copy()
        T_base_wrist_b[:3, 3] += np.array([0.15, -0.08, 0.12])
        T_base_tcp_b = T_base_wrist_b @ T_wrist_tcp
        res_b = wrist_measure.compute_active_self_delta(
            p_surf_cam=p_surf_cam,
            T_wrist_cam=T_wrist_cam,
            T_wrist_tcp=T_wrist_tcp,
            T_base_tcp=T_base_tcp_b,
            surface_to_center_m=0.025,
        )
        self.assertTrue(np.allclose(res_a["delta_base"], res_b["delta_base"], atol=1e-9))

    def test_observer_gravity_ff_preserves_raised_active_arm_when_observer_starts_from_stow(self) -> None:
        from ik_solver import apply_continuous_gravity_ff

        q_fb = [0.10, 0.25, 0.0, -1.60, 0.0, 0.20, 0.0, 0.40, 0.0, 0.0, -1.16, 0.0, 0.0, 0.0]
        # Left arm (active) holds +0.10 rad gravity FF; right arm (observer) is hanging at stow with 0 sag
        q_pub = list(q_fb)
        q_pub[0] -= 0.10
        q_pub[3] -= 0.08
        seq = {"frames": [{"t": 0.0, "arm_pos": list(q_fb)}, {"t": 0.5, "arm_pos": list(q_fb)}]}
        seq_out, _, meta = apply_continuous_gravity_ff(self.cfg, seq, "right", q_fb, q_pub)
        self.assertTrue(meta["applied"])
        self.assertTrue(meta["other_arm_hold_preserved"])
        # Every frame MUST keep left arm's gravity-compensated command q_pub[0:7], NOT q_fb[0:7]!
        for fr in seq_out["frames"]:
            self.assertAlmostEqual(fr["arm_pos"][0], q_pub[0], places=4)
            self.assertAlmostEqual(fr["arm_pos"][3], q_pub[3], places=4)

    def test_surface_to_center_not_zeroed_for_apple_near_marker(self) -> None:
        s2c_apple = vision_locate._resolve_surface_to_center_m(
            self.cfg, "当前在方码纸张左下方、纸箱顶面前沿的红苹果", "plan_ac_stereo_rgbd_fused"
        )
        self.assertGreaterEqual(s2c_apple, 0.020)
        s2c_tag = vision_locate._resolve_surface_to_center_m(
            self.cfg, "AprilTag 标定码 25", "plan_ac_stereo_rgbd_fused"
        )
        self.assertEqual(s2c_tag, 0.0)

    def test_apparent_object_size_estimation(self) -> None:
        sz, rad = vision_locate.estimate_apparent_object_size_m(
            bbox=[288, 319, 374, 419],
            rgb_size=[1280, 720],
            cam_info={"fx": 600.0, "fy": 600.0, "width": 1280, "height": 720},
            depth_t_m=0.51,
        )
        self.assertIsNotNone(sz)
        self.assertAlmostEqual(sz[0], 0.0731, places=3)
        self.assertAlmostEqual(sz[1], 0.0850, places=3)
        self.assertAlmostEqual(rad, 0.0366, places=3)

    def test_observer_left_arm_clears_tall_box_via_high_overhead_vantage(self) -> None:
        from common import READY_PICK_ARM_POSE
        from ik_solver import plan_observer_pose
        from obstacle_map import ObstacleMap

        # Replicate live gpt-6.3-astra geometry: tall box top at z=0.22m, apple at [0.42,-0.07,0.24]
        xs = np.linspace(0.28, 0.62, 14)
        ys = np.linspace(-0.28, 0.28, 14)
        gx, gy = np.meshgrid(xs, ys)
        pts = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, 0.22)])
        obs = ObstacleMap.from_points(pts, target_point_base=[0.42, -0.07, 0.24], min_voxel_neighbors=0, min_voxel_points=1)
        res = plan_observer_pose(
            cfg=self.cfg,
            observer_arm="left",
            look_at_base=[0.42, -0.07, 0.24],
            q14_current=list(READY_PICK_ARM_POSE),
            view_preset="high_side",
            standoff_m=0.30,
            obstacle_map=obs,
        )
        self.assertTrue(res["ok"])
        self.assertTrue(res["ik_diagnostics"]["collision_check"]["collision_free"])


if __name__ == "__main__":
    unittest.main()

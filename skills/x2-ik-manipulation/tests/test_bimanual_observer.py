#!/usr/bin/env python3
"""Unit tests for GPT-Ada Phase 1/2/3 bimanual active observer, arm-to-arm safety,
dual-wrist triangulation, and D405 0.1mm relative depth measurement."""
from __future__ import annotations

import struct
import sys
import unittest
import zlib
from pathlib import Path
import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS_DIR))

from common import READY_PICK_ARM_POSE, load_yaml_config
from ik_solver import X2ArmIKSolver, describe_observer_camera_axes, plan_observer_pose
from kinematics import build_x2_kinematics, make_transform
from obstacle_map import ArmCollisionChecker, ObstacleMap
from wrist_measure import (
    backproject_norm1000_to_cam,
    decode_png_gray16,
    sample_d405_depth_m,
    triangulate_two_rays,
)


def _encode_png_gray16_py(arr: np.ndarray) -> bytes:
    h, w = arr.shape[:2]
    raw = bytearray()
    for y in range(h):
        raw.append(0)
        raw.extend(arr[y].astype(">u2").tobytes())
    comp = zlib.compress(bytes(raw), level=1)

    def chunk(ctype: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(ctype + payload) & 0xFFFFFFFF
        return struct.pack(">I", len(payload)) + ctype + payload + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", w, h, 16, 0, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", comp) + chunk(b"IEND", b"")


class TestBimanualObserver(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_yaml_config("skills/x2-ik-manipulation/config/ik_config.yaml")
        cls.kin = build_x2_kinematics(cls.cfg)

    def test_arm_to_arm_collision_guard_catches_overlapping_arms_without_env_voxels(self) -> None:
        checker = ArmCollisionChecker(self.kin, self.cfg)
        q_ready = np.array(READY_PICK_ARM_POSE, dtype=np.float64)
        ok_sep, clr_sep, _, _ = checker.check_pose("right", q_ready, None)
        self.assertTrue(ok_sep, f"ready_pick arms should have clean separation, got clr={clr_sep}")

        # Solve both arms to the exact same centerline point -> must fail arm-to-arm check!
        solver = X2ArmIKSolver(self.cfg)
        p_same = np.array([0.36, 0.0, 0.28], dtype=np.float64)
        q_l, _, _ = solver.solve_arm_pose("left", p_same, None, q_ready)
        q_both, _, _ = solver.solve_arm_pose("right", p_same, None, q_l)
        ok_col, clr_col, link_col, _ = checker.check_pose("right", q_both, None)
        self.assertFalse(ok_col, f"overlapping left/right arms must fail arm-to-arm collision, got clr={clr_col}")
        self.assertIn("arm2arm", link_col)

    def test_plan_observer_pose_solves_collision_free_look_at_with_closed_claw(self) -> None:
        q_ready = list(READY_PICK_ARM_POSE)
        # Put a simple flat tabletop below target at z=0.14
        xs = np.linspace(0.26, 0.56, 12)
        ys = np.linspace(-0.25, 0.25, 12)
        gx, gy = np.meshgrid(xs, ys)
        pts = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, 0.14)])
        obs = ObstacleMap.from_points(pts, target_point_base=[0.42, 0.08, 0.24])

        res = plan_observer_pose(
            cfg=self.cfg,
            observer_arm="right",
            look_at_base=[0.42, 0.08, 0.24],
            q14_current=q_ready,
            view_preset="high_side",
            standoff_m=0.24,
            obstacle_map=obs,
        )
        self.assertTrue(res["ok"])
        self.assertEqual(res["observer_arm"], "right")
        self.assertEqual(res["observer_camera"], "wrist_right_rgb")
        self.assertLessEqual(res["gaze_error_deg"], 28.0)
        self.assertTrue(res["ik_diagnostics"]["collision_check"]["collision_free"])
        # Observer claw must close to configured close_value for unobstructed FoV
        last_frame = res["sequence_request"]["frames"][-1]
        self.assertAlmostEqual(last_frame["right_claw"], float(self.cfg["omnipicker_claw"]["close_value"]), places=3)
        self.assertIn("summary_cn", res["image_axis_mapping"])

        # Also verify convergence from a straight-arm hanging pose with stooped waist
        q_hang = [-0.50, -0.05, -0.05, -0.14, 0.0, 0.05, 0.0, -0.50, 0.05, 0.02, -0.12, 0.0, 0.02, -0.03]
        res_hang = plan_observer_pose(
            cfg=self.cfg,
            observer_arm="right",
            look_at_base=[0.42, 0.08, 0.24],
            q14_current=q_hang,
            view_preset="high_side",
            standoff_m=0.24,
            obstacle_map=obs,
            waist_q={"waist_yaw_joint": 0.0, "waist_pitch_joint": 0.35, "waist_roll_joint": 0.02},
        )
        self.assertTrue(res_hang["ok"])
        self.assertLess(res_hang["gaze_error_deg"], 5.0)
        self.assertLess(res_hang["ik_diagnostics"]["wrist_pos_err_m"], 0.015)

    def test_phase3_d405_same_frame_relative_gap_cancels_translation_bias(self) -> None:
        # Synthesize 480x270 16-bit Z16 depth in 0.1 mm units (depth_scale = 0.0001 m)
        w, h = 480, 270
        fx = fy = 266.6
        cx, cy = 240.0, 135.0
        p_tgt_cam_true = np.array([0.04, -0.02, 0.28], dtype=np.float64)
        p_tip_cam_true = np.array([-0.03, 0.01, 0.25], dtype=np.float64)
        dp_cam_true = p_tgt_cam_true - p_tip_cam_true

        def proj_norm1000(p_c: np.ndarray) -> list[float]:
            u = fx * (p_c[0] / p_c[2]) + cx
            v = fy * (p_c[1] / p_c[2]) + cy
            return [(u / w) * 1000.0, (v / h) * 1000.0]

        uv_tgt = proj_norm1000(p_tgt_cam_true)
        uv_tip = proj_norm1000(p_tip_cam_true)

        depth_u16 = np.zeros((h, w), dtype=np.uint16)
        ut, vt = int(round(uv_tgt[0] / 1000.0 * (w - 1))), int(round(uv_tgt[1] / 1000.0 * (h - 1)))
        up, vp = int(round(uv_tip[0] / 1000.0 * (w - 1))), int(round(uv_tip[1] / 1000.0 * (h - 1)))
        depth_u16[vt - 8 : vt + 9, ut - 8 : ut + 9] = int(round(p_tgt_cam_true[2] / 0.0001))
        depth_u16[vp - 8 : vp + 9, up - 8 : up + 9] = int(round(p_tip_cam_true[2] / 0.0001))

        # Round-trip through 16-bit PNG encoder/decoder
        png = _encode_png_gray16_py(depth_u16)
        dec = decode_png_gray16(png)
        self.assertEqual(dec.shape, (h, w))

        z_tgt, _ = sample_d405_depth_m(dec, uv_tgt, depth_scale_m=0.0001)
        z_tip, _ = sample_d405_depth_m(dec, uv_tip, depth_scale_m=0.0001)
        self.assertIsNotNone(z_tgt)
        self.assertIsNotNone(z_tip)
        self.assertAlmostEqual(z_tgt, p_tgt_cam_true[2], places=4)
        self.assertAlmostEqual(z_tip, p_tip_cam_true[2], places=4)

        p_tgt_rec = backproject_norm1000_to_cam(uv_tgt, z_tgt, w, h, fx, fy, cx, cy)
        p_tip_rec = backproject_norm1000_to_cam(uv_tip, z_tip, w, h, fx, fy, cx, cy)
        # Even with huge +5cm wrist translation calibration bias in T_base_cam, R_bc @ (p_tgt - p_tip) is invariant!
        T_bc_biased = make_transform([0.45 + 0.05, -0.22 - 0.04, 0.35 + 0.03], [0.1, 0.25, -1.1])
        delta_base_true = T_bc_biased[:3, :3] @ dp_cam_true
        delta_base_rec = T_bc_biased[:3, :3] @ (p_tgt_rec - p_tip_rec)
        err_mm = float(np.linalg.norm(delta_base_rec - delta_base_true)) * 1000.0
        self.assertLess(err_mm, 0.5)

    def test_phase2_dual_wrist_triangulation_sub_millimeter_accuracy(self) -> None:
        o1 = np.array([0.38, -0.22, 0.34], dtype=np.float64)
        o2 = np.array([0.36, 0.14, 0.28], dtype=np.float64)
        p_true = np.array([0.46, 0.04, 0.24], dtype=np.float64)
        mid, sep, t1, t2 = triangulate_two_rays(o1, p_true - o1, o2, p_true - o2)
        self.assertIsNotNone(mid)
        self.assertLess(sep, 1e-6)
        self.assertLess(float(np.linalg.norm(mid - p_true)), 1e-6)
        self.assertGreater(t1, 0.10)
        self.assertGreater(t2, 0.08)


if __name__ == "__main__":
    unittest.main()

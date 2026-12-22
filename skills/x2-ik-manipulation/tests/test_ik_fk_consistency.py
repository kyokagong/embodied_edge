#!/usr/bin/env python3
"""Offline FK/IK roundtrip consistency (<2mm) and URDF limit verification tests."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from common import ARM_URDF_LIMITS, READY_PICK_ARM_POSE, load_yaml_config
from ik_solver import X2ArmIKSolver


class TestIkFkConsistency(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_yaml_config(Path(__file__).resolve().parents[1] / "config/ik_config.yaml")
        cls.solver = X2ArmIKSolver(cls.cfg)

    def test_random_reachable_targets_converge_within_limits(self) -> None:
        rng = np.random.default_rng(42)
        q_seed = np.array(READY_PICK_ARM_POSE, dtype=np.float64)
        for arm in ("left", "right"):
            sl = slice(0, 7) if arm == "left" else slice(7, 14)
            for _ in range(50):
                # Generate guaranteed reachable TCP targets by sampling around ready-pick pose
                q_sample = q_seed.copy()
                for idx in range(*sl.indices(14)):
                    lo, hi = ARM_URDF_LIMITS[idx]
                    q_sample[idx] = float(np.clip(q_seed[idx] + rng.uniform(-0.35, 0.35), lo + 0.08, hi - 0.08))
                T_target = self.solver.fk_tcp(arm, q_sample)
                p_target = T_target[:3, 3]

                q_sol, pos_err, _ = self.solver.solve_arm_pose(arm, p_target, None, q_seed)
                self.assertLess(pos_err, 0.002, f"{arm} IK pos_err={pos_err:.5f}m exceeded 2mm")
                # Verify FK roundtrip matches
                T_check = self.solver.fk_tcp(arm, q_sol)
                fk_err = float(np.linalg.norm(T_check[:3, 3] - p_target))
                self.assertLess(fk_err, 0.002)
                # Verify all 14 joints remain strictly inside URDF limits
                for i, (lo, hi) in enumerate(ARM_URDF_LIMITS):
                    self.assertGreaterEqual(q_sol[i], lo, f"joint {i} below lo")
                    self.assertLessEqual(q_sol[i], hi, f"joint {i} above hi")
                # Verify inactive arm remained untouched
                other = slice(7, 14) if arm == "left" else slice(0, 7)
                np.testing.assert_allclose(q_sol[other], q_seed[other], atol=1e-9)

    def test_head_rgbd_optical_projection_orientation(self) -> None:
        from vision_locate import cam_to_base, load_extrinsics_meta, robust_depth_m

        T_corr, rotated_180 = load_extrinsics_meta(self.cfg)
        self.assertFalse(rotated_180, "x2_media_bridge now rectifies rgbd_rgb/depth 180-deg upright at source")

        # Canonical upright CameraInfo: cx' = 1279 - 635.5 = 643.5, cy' = 719 - 367.5 = 351.5
        fx, fy, cx, cy, z = 619.0, 619.0, 643.5, 351.5, 0.456

        # Bottle on robot's LEFT side in upright image (u=420 < cx, v=158 < cy)
        p_cam_l = np.array([(420 - cx) * z / fx, (158 - cy) * z / fy, z], dtype=np.float64)
        p_base_l = cam_to_base(p_cam_l, self.cfg, 0.0, 0.0, T_corr)
        self.assertGreater(p_base_l[0], 0.45)
        self.assertGreater(p_base_l[1], 0.10)
        self.assertGreater(p_base_l[2], 0.25)

        # Object on robot's RIGHT side in upright image (u=860 > cx)
        p_cam_r = np.array([(860 - cx) * z / fx, (158 - cy) * z / fy, z], dtype=np.float64)
        p_base_r = cam_to_base(p_cam_r, self.cfg, 0.0, 0.0, T_corr)
        self.assertLess(p_base_r[1], -0.10)

        # Verify exact mathematical equivalence with raw unrotated URDF projection
        p_cam_raw = np.array([((1279 - 420) - 635.5) * z / fx, ((719 - 158) - 367.5) * z / fy, z], dtype=np.float64)
        p_base_raw = cam_to_base(p_cam_raw, self.cfg, 0.0, 0.0, np.eye(4))
        np.testing.assert_allclose(p_base_l, p_base_raw, atol=1e-9)

        # Adaptive depth must recover from a central hole (like a transparent bottle)
        dep = np.zeros((720, 1280), dtype=np.uint16)
        dep[545:600, 840:890] = 440
        dep[560:580, 852:872] = 0
        z_m, _, used_r, valid_px = robust_depth_m(dep, 862, 570, bbox_depth=[790, 445, 935, 695])
        self.assertAlmostEqual(z_m, 0.44, places=2)
        self.assertGreaterEqual(valid_px, 8)
        self.assertGreater(used_r, 10)


if __name__ == "__main__":
    unittest.main()

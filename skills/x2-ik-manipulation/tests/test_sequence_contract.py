#!/usr/bin/env python3
"""Verify generated manipulation sequences satisfy every edge_core::x2::X2ManipulationSequenceRequest constraint."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from common import ARM_URDF_LIMITS, MAX_ALLOWED_ARM_VEL_RAD_S, MAX_SEQUENCE_FRAMES, READY_PICK_ARM_POSE, STOW_ARM_POSE, load_yaml_config
from ik_solver import X2ArmIKSolver, plan_gesture_sequence, plan_grasp_sequence, plan_reach_sequence


class TestSequenceContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_yaml_config(Path(__file__).resolve().parents[1] / "config/ik_config.yaml")
        cls.solver = X2ArmIKSolver(cls.cfg)

    def _assert_valid_sequence(self, seq: dict) -> None:
        self.assertTrue(1 <= len(seq["request_id"]) <= 128)
        self.assertTrue(1 <= len(seq["task_id"]) <= 128)
        self.assertTrue(1.0 <= seq["fps"] <= 50.0)
        self.assertTrue(0.0 < seq["max_vel_rad_s"] <= MAX_ALLOWED_ARM_VEL_RAD_S)
        frames = seq["frames"]
        self.assertTrue(1 <= len(frames) <= MAX_SEQUENCE_FRAMES)
        prev_t = -1.0
        for idx, f in enumerate(frames):
            t_s = f["t_s"]
            self.assertGreater(t_s, prev_t, f"frame[{idx}] non-monotonic t_s={t_s} <= {prev_t}")
            prev_t = t_s
            arm_pos = f["arm_pos"]
            self.assertEqual(len(arm_pos), 14)
            for j, val in enumerate(arm_pos):
                lo, hi = ARM_URDF_LIMITS[j]
                self.assertTrue(lo <= val <= hi, f"frame[{idx}] joint[{j}]={val} outside [{lo},{hi}]")
            for k in ("left_claw", "right_claw"):
                if k in f:
                    self.assertTrue(0.0 <= f[k] <= 1.0)

    def test_grasp_reach_and_gestures_pass_contract(self) -> None:
        q_cur = list(READY_PICK_ARM_POSE)
        T_r = self.solver.fk_tcp("right", np.array(q_cur))
        p_target = (T_r[:3, 3] + np.array([0.08, 0.0, 0.02])).tolist()

        grasp = plan_grasp_sequence(self.cfg, "right", p_target, q_cur)
        self.assertTrue(grasp["ok"])
        self._assert_valid_sequence(grasp["sequence_request"])

        reach = plan_reach_sequence(self.cfg, "right", None, [0.05, 0.0, 0.04], q_cur, claw_target=0.8)
        self.assertTrue(reach["ok"])
        self._assert_valid_sequence(reach["sequence_request"])

        for g in ("stow", "ready_pick", "raise_right", "raise_left", "raise_both", "wave_right", "wave_left", "handshake_right", "open_arms"):
            res = plan_gesture_sequence(self.cfg, g, STOW_ARM_POSE)
            self.assertTrue(res["ok"], g)
            self._assert_valid_sequence(res["sequence_request"])

    def test_out_of_urdf_hardware_seed_is_clamped_safely(self) -> None:
        # Simulate real X2 encoder drift: left_shoulder_roll_joint = -0.0739 < -0.0610
        drifted = list(STOW_ARM_POSE)
        drifted[1] = -0.0739
        drifted[8] = 0.0739  # right_shoulder_roll_joint > 0.0610

        reach_r = plan_reach_sequence(self.cfg, "right", None, [0.0, 0.0, 0.05], drifted)
        self._assert_valid_sequence(reach_r["sequence_request"])

        reach_l = plan_reach_sequence(self.cfg, "left", None, [0.0, 0.0, 0.05], drifted)
        self._assert_valid_sequence(reach_l["sequence_request"])

        grasp_l = plan_grasp_sequence(self.cfg, "left", [0.48, 0.16, 0.30], drifted)
        self._assert_valid_sequence(grasp_l["sequence_request"])

        gest_l = plan_gesture_sequence(self.cfg, "raise_left", drifted)
        self._assert_valid_sequence(gest_l["sequence_request"])

    def test_multi_stage_grasp_and_place_clear_cardboard_box_obstacle(self) -> None:
        from ik_solver import plan_place_sequence
        from obstacle_map import CollisionBlockedError, ObstacleMap

        # Build synthetic cardboard box top + front face (x in [0.34, 0.72], y in [-0.28, 0.28], z in [-0.10, 0.24])
        # plus water bottle cylinder standing on left side of box at [0.48, +0.16, 0.34]
        xs = np.linspace(0.34, 0.72, 16)
        ys = np.linspace(-0.28, 0.28, 22)
        top_x, top_y = np.meshgrid(xs, ys)
        box_top = np.stack([top_x.ravel(), top_y.ravel(), np.full(top_x.size, 0.24)], axis=1)
        fz = np.linspace(-0.08, 0.24, 12)
        fy, fzz = np.meshgrid(ys, fz)
        box_front = np.stack([np.full(fy.size, 0.34), fy.ravel(), fzz.ravel()], axis=1)
        # Bottle cylinder above box surface
        bz = np.linspace(0.25, 0.42, 8)
        bottle = np.stack([np.full(bz.size, 0.48), np.full(bz.size, 0.16), bz], axis=1)
        cloud = np.vstack([box_top, box_front, bottle])

        p_bottle = [0.48, 0.16, 0.34]
        obs = ObstacleMap.from_points(cloud, target_point_base=p_bottle)
        self.assertIsNotNone(obs.z_surface_m)
        self.assertAlmostEqual(obs.z_surface_m, 0.24, delta=0.03)
        self.assertGreater(obs.voxels.shape[0], 50)

        # Starting from low STOW pose (below box top!), multi-stage grasp MUST lift over box without colliding!
        grasp = plan_grasp_sequence(self.cfg, "left", p_bottle, STOW_ARM_POSE, obstacle_map=obs)
        self.assertTrue(grasp["ok"])
        self._assert_valid_sequence(grasp["sequence_request"])
        col = grasp["ik_diagnostics"]["collision_check"]
        self.assertTrue(col["collision_free"], f"grasp collided with box: {col}")
        self.assertGreaterEqual(col["min_clearance_m"], 0.0)

        # Multi-stage place from elevated carry pose MUST also clear the box cleanly
        q_carry = grasp["sequence_request"]["frames"][-1]["arm_pos"]
        place = plan_place_sequence(self.cfg, "left", p_bottle, q_carry, obstacle_map=obs)
        self.assertTrue(place["ok"])
        self._assert_valid_sequence(place["sequence_request"])
        self.assertTrue(place["ik_diagnostics"]["collision_check"]["collision_free"])

        # Fail-closed test: solid wall blocking the entire front at x=0.35 up to z=0.60 MUST refuse execution
        wy, wz = np.meshgrid(np.linspace(-0.4, 0.4, 24), np.linspace(0.0, 0.62, 20))
        wall = np.stack([np.full(wy.size, 0.35), wy.ravel(), wz.ravel()], axis=1)
        obs_wall = ObstacleMap.from_points(wall, target_point_base=[0.48, 0.16, 0.34], min_voxel_neighbors=2)
        with self.assertRaises(CollisionBlockedError):
            plan_grasp_sequence(self.cfg, "left", [0.48, 0.16, 0.34], STOW_ARM_POSE, obstacle_map=obs_wall)

        # Flying-pixel outlier rejection: isolated depth speckle at [0.257, -0.202, 0.353] MUST be filtered out
        # while the real cardboard box surface stays solid
        speckles = np.array([
            [0.2568, -0.2021, 0.3528],
            [0.19, -0.15, 0.28],  # robot chest shell self-reflection
        ])
        cloud_with_noise = np.vstack([cloud, speckles])
        obs_clean = ObstacleMap.from_points(
            cloud_with_noise,
            target_point_base=p_bottle,
            min_voxel_neighbors=2,
            min_voxel_points=3,
        )
        d_speckle = np.linalg.norm(obs_clean.voxels - np.array([0.2568, -0.2021, 0.3528]), axis=1).min()
        self.assertGreater(d_speckle, 0.08, "isolated flying pixel should be filtered out")
        self.assertGreater(obs_clean.voxels.shape[0], 50, "real box surface voxels must remain intact")

        # Left side wall/doorframe at y=+0.27m (reproduces live X2 scenario where left_forearm_1 previously blocked):
        # 7-DOF collision-repulsive nullspace + inward transit MUST route left arm clear of the wall!
        wx, wz = np.meshgrid(np.linspace(0.22, 0.32, 6), np.linspace(0.12, 0.34, 8))
        left_doorframe = np.stack([wx.ravel(), np.full(wx.size, 0.275), wz.ravel()], axis=1)
        cloud_wall_left = np.vstack([cloud, left_doorframe])
        obs_door = ObstacleMap.from_points(cloud_wall_left, target_point_base=[0.468, 0.03, 0.31])
        grasp_door = plan_grasp_sequence(self.cfg, "left", [0.468, 0.03, 0.31], STOW_ARM_POSE, obstacle_map=obs_door)
        self.assertTrue(grasp_door["ok"])
        self._assert_valid_sequence(grasp_door["sequence_request"])
        self.assertTrue(grasp_door["ik_diagnostics"]["collision_check"]["collision_free"])


if __name__ == "__main__":
    unittest.main()

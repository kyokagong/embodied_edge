#!/usr/bin/env python3
"""Object-agnostic ACM & phase-separated collision avoidance tests.

Verifies that grasping works across diverse object geometries (low/short fruit,
flat tabletop object, wide box, tall bottle) WITHOUT per-object heuristics, while
strictly preserving arm-body collision safety, front-barrier blocking, and the
supporting-surface floor guard.
"""
from __future__ import annotations

from pathlib import Path
import sys
import unittest
import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from common import READY_PICK_ARM_POSE, STOW_ARM_POSE, load_yaml_config
from ik_solver import X2ArmIKSolver, plan_grasp_sequence, plan_place_sequence, plan_reach_sequence
from obstacle_map import CollisionBlockedError, ObstacleMap


def _make_surface_cloud(
    x_range: tuple[float, float] = (0.36, 0.72),
    y_range: tuple[float, float] = (-0.36, 0.24),
    z_top: float = 0.245,
) -> np.ndarray:
    xs = np.linspace(x_range[0], x_range[1], 18)
    ys = np.linspace(y_range[0], y_range[1], 24)
    tx, ty = np.meshgrid(xs, ys)
    top = np.stack([tx.ravel(), ty.ravel(), np.full(tx.size, z_top)], axis=1)
    fz = np.linspace(0.0, z_top, 10)
    fy, fzz = np.meshgrid(ys, fz)
    front = np.stack([np.full(fy.size, x_range[0]), fy.ravel(), fzz.ravel()], axis=1)
    return np.vstack([top, front])


def _make_box_object(center: list[float], half_extents: tuple[float, float, float]) -> np.ndarray:
    cx, cy, cz = center
    hx, hy, hz = half_extents
    xs = np.linspace(cx - hx, cx + hx, 5)
    ys = np.linspace(cy - hy, cy + hy, 5)
    zs = np.linspace(cz - hz, cz + hz, 4)
    gx, gy, gz = np.meshgrid(xs, ys, zs)
    return np.stack([gx.ravel(), gy.ravel(), gz.ravel()], axis=1)


class TestGeneralAcmCollision(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = load_yaml_config(Path(__file__).resolve().parents[1] / "config/ik_config.yaml")
        cls.solver = X2ArmIKSolver(cls.cfg)

    def test_short_object_on_box_reproduces_live_apple_and_succeeds(self) -> None:
        """Short ~7 cm object sitting directly on a cardboard box (reproduces live X2 apple trace)."""
        surface = _make_surface_cloud(x_range=(0.40, 0.74), y_range=(-0.36, 0.16), z_top=0.245)
        p_target = [0.520, -0.170, 0.282]
        # Dense object voxels including front surface right in front of center (previously self-blocked!)
        obj_pts = _make_box_object(p_target, (0.038, 0.038, 0.036))
        exact_live_voxel = np.array([[0.500, -0.175, 0.291]], dtype=np.float64)
        cloud = np.vstack([surface, obj_pts, exact_live_voxel])

        obs = ObstacleMap.from_points(cloud, target_point_base=p_target, min_voxel_neighbors=0, min_voxel_points=1)
        # Dominant horizontal plane must recover box top (0.245), NOT get polluted by the short object (0.282)!
        self.assertIsNotNone(obs.z_surface_m)
        self.assertAlmostEqual(obs.z_surface_m, 0.245, delta=0.015)

        # Both stage="pre_grasp" and stage="full" MUST succeed cleanly
        pre = plan_grasp_sequence(
            self.cfg, "right", p_target, READY_PICK_ARM_POSE, obstacle_map=obs, approach="front", stage="pre_grasp"
        )
        self.assertTrue(pre["ok"])
        self.assertTrue(pre["ik_diagnostics"]["collision_check"]["collision_free"])
        self.assertIn("grasp_phase_advisory", pre["ik_diagnostics"]["collision_check"])

        full = plan_grasp_sequence(
            self.cfg, "right", p_target, READY_PICK_ARM_POSE, obstacle_map=obs, approach="front", stage="full"
        )
        self.assertTrue(full["ok"])
        self.assertTrue(full["ik_diagnostics"]["collision_check"]["collision_free"])

        # Open-gripper visual-servo micro-approach (pre_grasp -> grasp) via plan_reach_sequence MUST also succeed
        q_pre = pre["phases"]["q_pre_grasp"]
        reach = plan_reach_sequence(
            self.cfg, "right", point_base=p_target, delta_base=None, q14_current=q_pre, claw_target=1.0, obstacle_map=obs
        )
        self.assertTrue(reach["ok"])
        self.assertTrue(reach["ik_diagnostics"]["collision_check"]["collision_free"])

    def test_flat_tabletop_object_succeeds_without_height_hacks(self) -> None:
        """Flat ~2 cm object (e.g. phone/card) lying almost flush on a tabletop at z=0.25."""
        surface = _make_surface_cloud(x_range=(0.40, 0.72), y_range=(-0.34, 0.20), z_top=0.250)
        p_flat = [0.470, -0.150, 0.264]  # only 1.4 cm above table!
        obj_pts = _make_box_object(p_flat, (0.040, 0.060, 0.010))
        cloud = np.vstack([surface, obj_pts])

        obs = ObstacleMap.from_points(cloud, target_point_base=p_flat, min_voxel_neighbors=0, min_voxel_points=1)
        self.assertIsNotNone(obs.z_surface_m)
        self.assertAlmostEqual(obs.z_surface_m, 0.250, delta=0.015)

        pre = plan_grasp_sequence(
            self.cfg, "right", p_flat, READY_PICK_ARM_POSE, obstacle_map=obs, approach="auto", stage="pre_grasp"
        )
        self.assertTrue(pre["ok"])
        self.assertTrue(pre["ik_diagnostics"]["collision_check"]["collision_free"])

        full = plan_grasp_sequence(
            self.cfg, "right", p_flat, READY_PICK_ARM_POSE, obstacle_map=obs, approach="auto", stage="full"
        )
        self.assertTrue(full["ok"])
        self.assertTrue(full["ik_diagnostics"]["collision_check"]["collision_free"])

    def test_wide_graspable_object_exceeding_old_bottle_radius_succeeds(self) -> None:
        """16 cm wide x 8 cm deep graspable object (exceeding legacy 6.5 cm bottle cylinder) succeeds generically."""
        surface = _make_surface_cloud(x_range=(0.38, 0.72), y_range=(-0.36, 0.20), z_top=0.240)
        p_wide = [0.490, -0.160, 0.305]
        obj_pts = _make_box_object(p_wide, (0.040, 0.080, 0.055))
        cloud = np.vstack([surface, obj_pts])

        obs = ObstacleMap.from_points(cloud, target_point_base=p_wide, min_voxel_neighbors=0, min_voxel_points=1)
        full = plan_grasp_sequence(
            self.cfg, "right", p_wide, READY_PICK_ARM_POSE, obstacle_map=obs, approach="auto", stage="full"
        )
        self.assertTrue(full["ok"])
        self.assertTrue(full["ik_diagnostics"]["collision_check"]["collision_free"])

    def test_overdeep_solid_block_hitting_gripper_palm_is_strictly_blocked(self) -> None:
        """A 15 cm deep solid block deeper than OmniPicker fingers MUST block right_gripper_base collision."""
        surface = _make_surface_cloud(x_range=(0.38, 0.72), y_range=(-0.36, 0.20), z_top=0.240)
        p_deep = [0.490, -0.160, 0.305]
        obj_pts = _make_box_object(p_deep, (0.075, 0.075, 0.055))
        cloud = np.vstack([surface, obj_pts])

        obs = ObstacleMap.from_points(cloud, target_point_base=p_deep, min_voxel_neighbors=0, min_voxel_points=1)
        with self.assertRaises(CollisionBlockedError) as ctx:
            plan_grasp_sequence(
                self.cfg, "right", p_deep, READY_PICK_ARM_POSE, obstacle_map=obs, approach="auto", stage="full"
            )
        self.assertEqual(ctx.exception.payload["colliding_link"], "right_gripper_base")

    def test_supporting_surface_floor_guard_still_blocks_table_plunge(self) -> None:
        """Floor guard MUST reject plunging the gripper TCP below the table surface."""
        surface = _make_surface_cloud(x_range=(0.36, 0.72), y_range=(-0.36, 0.20), z_top=0.250)
        p_below_table = [0.470, -0.160, 0.210]  # 4 cm BELOW the table surface!
        obs = ObstacleMap.from_points(surface, target_point_base=p_below_table, min_voxel_neighbors=0, min_voxel_points=1)
        # Even if z_surface is set from surrounding table, plunging below it must be blocked
        obs.z_surface_m = 0.250
        with self.assertRaises(CollisionBlockedError) as ctx:
            plan_grasp_sequence(
                self.cfg, "right", p_below_table, READY_PICK_ARM_POSE, obstacle_map=obs, approach="auto", stage="full"
            )
        self.assertEqual(ctx.exception.payload["error"], "collision_blocked")

    def test_arm_body_collision_with_low_shelf_ceiling_is_still_strictly_blocked(self) -> None:
        """Arm body links (wrist/forearm/gripper_base) MUST remain 100% strictly collision-checked."""
        surface = _make_surface_cloud(x_range=(0.36, 0.72), y_range=(-0.36, 0.20), z_top=0.240)
        # Solid low horizontal shelf board right at wrist/forearm height above the approach corridor
        sx, sy = np.meshgrid(np.linspace(0.24, 0.44, 12), np.linspace(-0.34, 0.05, 16))
        shelf_board = np.stack([sx.ravel(), sy.ravel(), np.full(sx.size, 0.335)], axis=1)
        # Plus vertical front bar right in front of the arm corridor
        by, bz = np.meshgrid(np.linspace(-0.32, 0.02, 14), np.linspace(0.24, 0.50, 12))
        front_bar = np.stack([np.full(by.size, 0.34), by.ravel(), bz.ravel()], axis=1)
        cloud = np.vstack([surface, shelf_board, front_bar])

        p_target = [0.500, -0.160, 0.310]
        obs = ObstacleMap.from_points(cloud, target_point_base=p_target, min_voxel_neighbors=0, min_voxel_points=1)
        with self.assertRaises(CollisionBlockedError):
            plan_grasp_sequence(
                self.cfg, "right", p_target, STOW_ARM_POSE, obstacle_map=obs, approach="auto", stage="full"
            )

    def test_place_on_surface_works_generically_for_short_height(self) -> None:
        """Placing an object gently near a tabletop surface succeeds via phase-separated ACM."""
        surface = _make_surface_cloud(x_range=(0.38, 0.72), y_range=(-0.34, 0.24), z_top=0.240)
        p_place = [0.470, -0.160, 0.285]
        obs = ObstacleMap.from_points(surface, target_point_base=p_place, min_voxel_neighbors=0, min_voxel_points=1)
        place = plan_place_sequence(self.cfg, "right", p_place, READY_PICK_ARM_POSE, obstacle_map=obs)
        self.assertTrue(place["ok"])
        self.assertTrue(place["ik_diagnostics"]["collision_check"]["collision_free"])


if __name__ == "__main__":
    unittest.main()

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
            with self.assertRaises(RuntimeError) as ctx:
                move_primitive.run_primitive(self.loco_cfg, vx=0.25, vy=0.0, wz=0.0, duration_s=0.4, dry_run=False)
        self.assertIn("forward_obstacle_too_close", str(ctx.exception))
        # Must refuse before sending ANY POST command
        self.assertEqual(fake.posted, [])

    def test_locomotion_allows_backward_when_front_obstacle_close(self):
        fake = _FakeControlCore(front_x_mm=260)
        with patch.object(move_primitive, "ControlCoreHttp", return_value=fake):
            out = move_primitive.run_primitive(self.loco_cfg, vx=-0.20, vy=0.0, wz=0.0, duration_s=0.1, dry_run=False)
        self.assertTrue(out["ok"])
        self.assertTrue(out["executed"])
        self.assertGreaterEqual(len(fake.posted), 2)  # motion + zero-velocity stop


if __name__ == "__main__":
    unittest.main()

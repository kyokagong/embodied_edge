"""Local all-joint HAL stop fixtures; never contact a robot or reference project."""
import copy
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('q1_joint_stop', Path(__file__).resolve().parents[1] / 'crates/robot-runtime/src/adapters/q1/joint_stop.py')
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


def stamp(n=1):
    return NS(sec=100, nanosec=n)


def header(n=1):
    return NS(stamp=stamp(n), sequence=0, frame_id='q1', meas_stamp=stamp(0))


def state(n=1):
    return NS(header=header(n), joints=[NS(name=name, position=i * .01) for i, name in enumerate(sorted(adapter.NAMES))])


class CommandArray:
    def __init__(self):
        self.header = header()
        self.joints = []


class Node:
    def __init__(self, competing=0, feedback=True, subscribers=1):
        self.competing, self.feedback, self.subscribers = competing, feedback, subscribers
        self.published = []
        self.counter = 1
    def get_clock(self):
        return NS(now=lambda: NS(to_msg=lambda: stamp(99)))
    def create_subscription(self, type_, topic, callback, qos):
        self.callback = callback
        return object()
    def count_publishers(self, topic):
        return self.competing
    def create_publisher(self, type_, topic, qos):
        return NS(get_subscription_count=lambda: self.subscribers, publish=lambda m: self.published.append(copy.deepcopy(m)))
    def spin(self, *args, **kwargs):
        if self.feedback:
            self.counter += 1
            self.callback(state(self.counter))


class JointStopTests(unittest.TestCase):
    def test_passive_and_damped_all_22_with_same_real_positions(self):
        for mode, damping in [('passive', 0.), ('damped', 5.)]:
            s = state()
            message = adapter.build_command(Node(), s, mode, CommandArray, NS)
            self.assertEqual([j.name for j in message.joints], [j.name for j in s.joints])
            self.assertEqual([j.position for j in message.joints], [j.position for j in s.joints])
            self.assertEqual(len(message.joints), 22)
            for j in message.joints:
                self.assertEqual((j.velocity, j.effort, j.stiffness, j.damping), (0., 0., 0., damping))
            self.assertEqual(message.header.meas_stamp.nanosec, 0, 'unknown measurement time stays unchanged')
            self.assertEqual(message.header.frame_id, 'q1')

    def test_duplicate_missing_or_unexpected_joints_rejected(self):
        for change in ['duplicate', 'missing', 'unknown']:
            s = state()
            if change == 'duplicate': s.joints[0].name = s.joints[1].name
            if change == 'missing': s.joints.pop()
            if change == 'unknown': s.joints[0].name = 'other_robot_axis'
            with self.assertRaisesRegex(ValueError, 'all_22'):
                adapter.build_command(Node(), s, 'passive', CommandArray, NS)

    def test_nonfinite_positions_and_unknown_mode_rejected(self):
        s = state(); s.joints[0].position = math.nan
        with self.assertRaisesRegex(ValueError, 'nonfinite'):
            adapter.build_command(Node(), s, 'passive', CommandArray, NS)
        with self.assertRaisesRegex(ValueError, 'mode'):
            adapter.build_command(Node(), state(), 'enable', CommandArray, NS)

    def run_stop(self, node):
        tick = [0.]
        def now():
            tick[0] += .025
            return tick[0]
        with patch.object(adapter.time, 'monotonic', side_effect=now):
            return adapter.stop(node, 'passive', CommandArray, NS, NS, None, node.spin)

    def test_single_frame_and_feedback_keeps_advancing(self):
        node = Node()
        result = self.run_stop(node)
        self.assertTrue(result['success'])
        self.assertTrue(result['feedback_continues'])
        self.assertFalse(result['motor_power_changed'])
        self.assertEqual(result['physical_completion'], 'unobserved')
        self.assertEqual(len(node.published), 1)
        self.assertEqual(result['axes'], 22)

    def test_competing_writer_prevents_publication(self):
        node = Node(competing=1)
        with self.assertRaisesRegex(RuntimeError, 'competing'):
            self.run_stop(node)
        self.assertEqual(node.published, [])

    def test_missing_real_feedback_or_subscriber_prevents_publication(self):
        for node in [Node(feedback=False), Node(subscribers=0)]:
            with self.assertRaisesRegex(RuntimeError, 'feedback_or_hal_subscriber_missing'):
                self.run_stop(node)
            self.assertEqual(node.published, [])

    def test_stopped_feedback_after_publication_is_not_success(self):
        node = Node()
        original = node.spin
        def spin(*args, **kwargs):
            if not node.published:
                original(*args, **kwargs)
        node.spin = spin
        result = self.run_stop(node)
        self.assertFalse(result['success'])
        self.assertTrue(result['command_sent'])
        self.assertFalse(result['feedback_continues'])
        self.assertEqual(len(node.published), 1)


if __name__ == '__main__':
    unittest.main()

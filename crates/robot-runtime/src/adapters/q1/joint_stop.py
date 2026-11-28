#!/usr/bin/env python3
"""One-shot Q1 passive/damped HAL stop. Keeps motor power and feedback running.

Independent implementation of the user's reference stop semantics. No imports
from their reference project, no power service, CAN command or driver changes.
The managed SDK writer must exit before this temporary writer acquires its lock.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import stat
import sys
import time

NAMES = frozenset([
    'left_hip_pitch_joint', 'left_hip_roll_joint', 'left_hip_yaw_joint',
    'left_knee_joint', 'left_ankle_pitch_joint', 'left_ankle_roll_joint',
    'right_hip_pitch_joint', 'right_hip_roll_joint', 'right_hip_yaw_joint',
    'right_knee_joint', 'right_ankle_pitch_joint', 'right_ankle_roll_joint',
    'waist_roll_joint', 'waist_yaw_joint', 'left_shoulder_pitch_joint',
    'left_shoulder_roll_joint', 'left_shoulder_yaw_joint', 'left_elbow_joint',
    'right_shoulder_pitch_joint', 'right_shoulder_roll_joint',
    'right_shoulder_yaw_joint', 'right_elbow_joint'])


def build_command(node, state, mode, array_type, joint_type):
    if mode not in ('passive', 'damped'):
        raise ValueError('unsupported_joint_stop_mode')
    names = [j.name for j in state.joints]
    if len(names) != 22 or set(names) != NAMES:
        raise ValueError('joint_stop_requires_all_22_q1_joints')
    if not all(math.isfinite(float(j.position)) for j in state.joints):
        raise ValueError('joint_stop_nonfinite_position')
    message = array_type()
    message.header.stamp = node.get_clock().now().to_msg()
    message.header.sequence = 0
    message.header.frame_id = state.header.frame_id
    message.header.meas_stamp = state.header.meas_stamp
    for joint in state.joints:
        command = joint_type()
        command.name = joint.name
        command.position = float(joint.position)
        command.velocity = command.effort = command.stiffness = 0.0
        command.damping = 5.0 if mode == 'damped' else 0.0
        message.joints.append(command)
    return message


def stop(node, mode, array_type, joint_type, state_type, qos, spin_once):
    latest = [None, 0.0]
    def receive(message):
        latest[:] = [message, time.monotonic()]
    subscription = node.create_subscription(state_type, '/aima/hal/joint/state', receive, qos)
    # Let ROS graph discovery settle before creating the sole command publisher.
    deadline = time.monotonic() + .5
    while time.monotonic() < deadline:
        spin_once(node, timeout_sec=.05)
    if node.count_publishers('/aima/hal/joint/command') != 0:
        raise RuntimeError('joint_stop_competing_publisher')
    publisher = node.create_publisher(array_type, '/aima/hal/joint/command', qos)
    deadline = time.monotonic() + 5
    while latest[0] is None or publisher.get_subscription_count() < 1:
        if time.monotonic() >= deadline:
            raise RuntimeError('joint_stop_real_feedback_or_hal_subscriber_missing')
        spin_once(node, timeout_sec=.05)
    if time.monotonic() - latest[1] > .1:
        raise RuntimeError('joint_stop_feedback_stale')
    message = build_command(node, latest[0], mode, array_type, joint_type)
    before = latest[0].header.stamp
    before_stamp = (before.sec, before.nanosec)
    publisher.publish(message)
    published_at = time.monotonic()
    advancing = set()
    deadline = published_at + 1
    while time.monotonic() < deadline:
        spin_once(node, timeout_sec=.02)
        stamp = latest[0].header.stamp
        stamp = (stamp.sec, stamp.nanosec)
        if latest[1] > published_at and stamp > before_stamp:
            advancing.add(stamp)
        if len(advancing) >= 2:
            break
    result = {'success': True, 'operation': 'joint_stop', 'mode': mode,
              'command_sent': True, 'axes': 22, 'stiffness': 0.0,
              'damping': 5.0 if mode == 'damped' else 0.0,
              'feedback_continues': len(advancing) >= 2,
              'confirmation_basis': 'hal_publication_and_separate_feedback',
              'physical_completion': 'unobserved', 'motor_power_changed': False,
              'joints': [{'name': j.name, 'position': j.position,
                          'velocity': j.velocity, 'effort': j.effort,
                          'stiffness': j.stiffness, 'damping': j.damping} for j in message.joints]}
    if not result['feedback_continues']:
        result.update(success=False, error='joint_stop_sent_but_feedback_not_continuing')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['passive', 'damped'], required=True)
    args = parser.parse_args()
    if os.environ.get('EMBODIED_Q1_STOP_ENV') != '1':
        env = os.environ.copy()
        env['EMBODIED_Q1_STOP_ENV'] = '1'
        os.execve('/bin/bash', ['bash', '-c',
            'source /opt/ros/humble/setup.bash; '
            'export AMENT_PREFIX_PATH=/robot/software/interface/aimdk_msgs:$AMENT_PREFIX_PATH; '
            'export PYTHONPATH=/robot/software/interface/aimdk_msgs/local/lib/python3.10/dist-packages:$PYTHONPATH; '
            'export LD_LIBRARY_PATH=/robot/software/interface/aimdk_msgs/lib:$LD_LIBRARY_PATH; '
            'export PYTHONDONTWRITEBYTECODE=1; exec /usr/bin/python3 "$@"',
            'q1-joint-stop', str(Path(__file__).resolve()), '--mode', args.mode], env)
    import rclpy
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from aimdk_msgs.msg import JointCommand, JointCommandArray, JointStateArray
    # Keep the existing owner-lock inode. Never replace or unlink it.
    fd = os.open('/tmp/embodied-edge-q1-sdk-owner.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'r+') as lock:
        info = os.fstat(lock.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
            raise RuntimeError('joint_stop_owner_lock_invalid')
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node = rclpy.create_node('embodied_edge_joint_stop')
        try:
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            result = stop(node, args.mode, JointCommandArray, JointCommand, JointStateArray, qos, rclpy.spin_once)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result['success'] else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(json.dumps({'success': False, 'error': str(error), 'physical_completion': 'unobserved'}))
        sys.exit(1)

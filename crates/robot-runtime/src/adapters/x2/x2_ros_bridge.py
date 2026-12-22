#!/usr/bin/env python3
"""Controlled ROS 2 AimDK I/O bridge for x2-sdk-server (Pipeline A + gated writers).

Safety guarantee:
- When launched WITHOUT --writable, NO ROS 2 publishers or service clients are created.
- All receive timestamps use local CLOCK_MONOTONIC milliseconds (time.monotonic_ns() // 1_000_000).
- High-rate callbacks (500 Hz joints/IMUs) perform O(1) raw reference storage only; serialization
  runs at 20 Hz on the latest slot to minimize CPU impact on Jetson Orin NX.
"""
import argparse
import json
import math
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from aimdk_msgs.msg import (
    AlertCodeArray,
    CommonRequest,
    HandStateArray,
    JointStateArray,
    McActionCommand,
    McCommonState,
    McInputAction,
    McLocomotionVelocity,
    MessageHeader,
    PmuState,
    PncTaskRequest,
    RequestHeader,
    SmSystemState,
    UpperBodyCommandArray,
)
try:
    from aimdk_msgs.msg import JointNoRealTimeStateArray
except ImportError:
    JointNoRealTimeStateArray = None
from aimdk_msgs.srv import GetCurrentInputSource, SetMcAction, SetMcInputSource
from sensor_msgs.msg import Imu


def mono_ms() -> int:
    return time.monotonic_ns() // 1_000_000


def safe_float(val, default=0.0) -> float:
    f = float(val)
    return f if math.isfinite(f) else default


class X2RosBridge(Node):
    def __init__(self, writable: bool, node_name: str):
        super().__init__(node_name)
        self.writable = writable
        self._stdout_lock = threading.Lock()
        self._raw = {}
        self._upper_seq = 0
        self._vel_seq = 0

        qos_fast = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        qos_state = QoSProfile(
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Pipeline A: O(1) raw-slot callbacks (no per-packet dict allocation at 500 Hz)
        self.create_subscription(JointStateArray, "/aima/hal/joint/arm/state", self._mk_cb("arm"), qos_fast)
        self.create_subscription(JointStateArray, "/aima/hal/joint/leg/state", self._mk_cb("leg"), qos_fast)
        self.create_subscription(JointStateArray, "/aima/hal/joint/waist/state", self._mk_cb("waist"), qos_fast)
        self.create_subscription(JointStateArray, "/aima/hal/joint/head/state", self._mk_cb("head"), qos_fast)
        self.create_subscription(HandStateArray, "/aima/hal/joint/hand/state", self._mk_cb("hand"), qos_state)
        self.create_subscription(Imu, "/aima/hal/imu/torso/state", self._mk_cb("imu_torso"), qos_fast)
        self.create_subscription(Imu, "/aima/hal/imu/chest/state", self._mk_cb("imu_chest"), qos_fast)
        self.create_subscription(McCommonState, "/aima/mc/common/state", self._mk_cb("mc"), qos_state)
        self.create_subscription(SmSystemState, "/aima/sm/system_state", self._mk_cb("sm"), qos_state)
        self.create_subscription(PmuState, "/aima/hal/pmu/state", self._mk_cb("pmu"), qos_state)
        self.create_subscription(AlertCodeArray, "/aima/hds/alert_code_list", self._mk_cb("hds"), qos_state)
        if JointNoRealTimeStateArray is not None:
            self.create_subscription(
                JointNoRealTimeStateArray,
                "/aima/hal/joint/norealtime/ddcu_joint/state",
                self._mk_cb("temp_ddcu"),
                qos_state,
            )
            self.create_subscription(
                JointNoRealTimeStateArray,
                "/aima/hal/joint/norealtime/udcu_joint/state",
                self._mk_cb("temp_udcu"),
                qos_state,
            )

        # Writers and service clients are ONLY instantiated when Rust explicitly passes --writable
        self.pub_vel = None
        self.pub_upper = None
        self.pub_pnc = None
        self.cli_input_source = None
        self.cli_get_input_source = None
        self.cli_set_action = None

        if self.writable:
            qos_pub = QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.pub_vel = self.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", qos_pub)
            self.pub_upper = self.create_publisher(UpperBodyCommandArray, "/mc/upper_body_command", qos_pub)
            self.pub_pnc = self.create_publisher(PncTaskRequest, "/aima/te/pnc_task_request", 10)
            self.cli_input_source = self.create_client(SetMcInputSource, "/aimdk_5Fmsgs/srv/SetMcInputSource")
            self.cli_get_input_source = self.create_client(GetCurrentInputSource, "/aimdk_5Fmsgs/srv/GetCurrentInputSource")
            self.cli_set_action = self.create_client(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction")

        # 20 Hz telemetry emission to Rust stdout
        self.create_timer(0.05, self._emit_telemetry)

    def _mk_cb(self, key: str):
        raw = self._raw
        def cb(msg):
            raw[key] = (time.monotonic_ns() // 1_000_000, msg)
        return cb

    def _emit_json(self, obj: dict):
        line = json.dumps(obj, separators=(",", ":")) + "\n"
        with self._stdout_lock:
            try:
                sys.stdout.write(line)
                sys.stdout.flush()
            except BrokenPipeError:
                pass

    def _encode_joints(self, ts: int, msg: JointStateArray) -> dict:
        return {
            "received_mono_ms": ts,
            "joints": [
                {
                    "name": j.name,
                    "position": safe_float(j.position),
                    "velocity": safe_float(j.velocity),
                    "effort": safe_float(j.effort),
                    "error_code": int(j.error_code),
                }
                for j in msg.joints
            ],
        }

    def _encode_hand(self, ts: int, msg: HandStateArray) -> dict:
        def conv(items):
            return [
                {
                    "name": h.name,
                    "position": safe_float(h.position),
                    "velocity": safe_float(h.velocity),
                    "effort": safe_float(h.effort),
                    "error_code": int(h.faultcode),
                    "state": int(h.state),
                }
                for h in items
            ]
        return {
            "received_mono_ms": ts,
            "left_hand_type": int(msg.left_hand_type.value),
            "right_hand_type": int(msg.right_hand_type.value),
            "left_hands": conv(msg.left_hands),
            "right_hands": conv(msg.right_hands),
        }

    def _encode_imu(self, ts: int, msg: Imu) -> dict:
        return {
            "received_mono_ms": ts,
            "ori_xyzw": [
                safe_float(msg.orientation.x),
                safe_float(msg.orientation.y),
                safe_float(msg.orientation.z),
                safe_float(msg.orientation.w, 1.0),
            ],
            "angular_vel": [
                safe_float(msg.angular_velocity.x),
                safe_float(msg.angular_velocity.y),
                safe_float(msg.angular_velocity.z),
            ],
            "linear_acc": [
                safe_float(msg.linear_acceleration.x),
                safe_float(msg.linear_acceleration.y),
                safe_float(msg.linear_acceleration.z),
            ],
        }

    def _encode_mc(self, ts: int, msg: McCommonState) -> dict:
        sp = msg.speed_status
        return {
            "received_mono_ms": ts,
            "action_desc": str(msg.action_info.action_desc),
            "action_status": int(msg.action_info.status.value),
            "fsm_state": int(msg.fsm_state.current_state),
            "body_status": int(msg.body_status.value),
            "input_source_name": str(msg.input_source.name),
            "input_source_priority": int(msg.input_source.priority),
            "input_source_timeout_ms": int(msg.input_source.timeout),
            "left_hand_status": int(msg.runtime_model.left_hand_status.value),
            "right_hand_status": int(msg.runtime_model.right_hand_status.value),
            "speed_mode": int(sp.speed_mode.value),
            "speed_bounds": {
                "forward": {
                    "min": safe_float(sp.forward_bounds.min_value, -1.0),
                    "max": safe_float(sp.forward_bounds.max_value, 0.8),
                },
                "lateral": {
                    "min": safe_float(sp.lateral_bounds.min_value, -1.0),
                    "max": safe_float(sp.lateral_bounds.max_value, 1.0),
                },
                "angular": {
                    "min": safe_float(sp.angular_bounds.min_value, -1.0),
                    "max": safe_float(sp.angular_bounds.max_value, 1.0),
                },
            },
        }

    def _emit_telemetry(self):
        frame = {}
        raw = self._raw
        for k in ("arm", "leg", "waist", "head"):
            if k in raw:
                ts, m = raw[k]
                frame[k] = self._encode_joints(ts, m)
        if "hand" in raw:
            ts, m = raw["hand"]
            frame["hand"] = self._encode_hand(ts, m)
        for k in ("imu_torso", "imu_chest"):
            if k in raw:
                ts, m = raw[k]
                frame[k] = self._encode_imu(ts, m)
        if "mc" in raw:
            ts, m = raw["mc"]
            frame["mc"] = self._encode_mc(ts, m)
        if "sm" in raw:
            ts, m = raw["sm"]
            frame["sm"] = {
                "received_mono_ms": ts,
                "cur_state": str(m.cur_state),
                "cur_status": int(m.cur_status.value),
            }
        if "pmu" in raw:
            ts, m = raw["pmu"]
            frame["pmu"] = {
                "received_mono_ms": ts,
                "battery_pct": int(m.battery_remaining_capacity_percentage),
                "battery_voltage": safe_float(m.battery_voltage),
                "battery_current": safe_float(m.battery_current),
                "battery_temp": safe_float(m.battery_temperature),
                "pmu_temp": safe_float(m.pmu_temperature),
                "orin_voltage": safe_float(m.orin_voltage),
                "orin_current": safe_float(m.orin_current),
            }
        if "hds" in raw:
            ts, m = raw["hds"]
            frame["hds"] = {
                "received_mono_ms": ts,
                "alerts": [
                    {
                        "code": str(a.code),
                        "timestamp": int(a.timestamp),
                        "first_timestamp": int(a.first_timestamp),
                    }
                    for a in m.list
                ],
            }
        for k in ("temp_ddcu", "temp_udcu"):
            if k in raw:
                ts, m = raw[k]
                frame[k] = {
                    "received_mono_ms": ts,
                    "joints": [
                        {
                            "name": str(j.name),
                            "motor_temp": int(j.motor_temp),
                            "board_temp": int(j.board_temp),
                            "mcu_temp": int(j.mcu_temp),
                            "vbus": int(j.vbus),
                        }
                        for j in m.joints
                    ],
                }
        self._emit_json({"kind": "telemetry", "frame": frame})

    def _call_with_retry(self, client, req_factory, retries=8, timeout_s=0.25):
        if not client.wait_for_service(timeout_sec=1.0):
            return None, "service_unavailable"
        for _ in range(retries):
            req = req_factory()
            fut = client.call_async(req)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and not fut.done():
                time.sleep(0.01)
            if fut.done():
                try:
                    return fut.result(), None
                except Exception as exc:
                    return None, str(exc)
        return None, "service_timeout"

    def handle_action(self, action: dict):
        if not self.writable:
            return
        kind = action.get("kind")
        if kind == "pub_velocity" and self.pub_vel is not None:
            msg = McLocomotionVelocity()
            msg.header = MessageHeader()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.sequence = self._vel_seq
            self._vel_seq += 1
            msg.source = str(action["source"])
            msg.forward_velocity = float(action["forward_velocity"])
            msg.lateral_velocity = float(action["lateral_velocity"])
            msg.angular_velocity = float(action["angular_velocity"])
            self.pub_vel.publish(msg)
        elif kind == "pub_upper_body" and self.pub_upper is not None:
            msg = UpperBodyCommandArray()
            now = self.get_clock().now()
            msg.header = MessageHeader()
            msg.header.stamp.sec = now.nanoseconds // 1_000_000_000
            msg.header.stamp.nanosec = now.nanoseconds % 1_000_000_000
            msg.header.frame_id = "mc_upper_body"
            msg.header.sequence = self._upper_seq
            self._upper_seq += 1
            msg.source = str(action["source"])
            msg.hand_sub_mode = int(action["hand_sub_mode"])
            msg.head_pos = [float(x) for x in action["head_pos"]]
            msg.arm_pos = [float(x) for x in action["arm_pos"]]
            msg.hand_pos = [float(x) for x in action["hand_pos"]]
            self.pub_upper.publish(msg)
        elif kind == "pub_pnc_stop" and self.pub_pnc is not None:
            msg = PncTaskRequest()
            msg.header = MessageHeader()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.task_request = PncTaskRequest.TASK_REQUEST_STOP
            self.pub_pnc.publish(msg)
        elif kind == "register_input_source" and self.cli_input_source is not None:
            threading.Thread(
                target=self._run_register_input_source, args=(action,), daemon=True
            ).start()
        elif kind == "set_mc_action" and self.cli_set_action is not None:
            threading.Thread(
                target=self._run_set_mc_action, args=(action,), daemon=True
            ).start()

    def _run_register_input_source(self, action: dict):
        req_id = int(action["req_id"])
        name = str(action["name"])
        priority = int(action["priority"])
        timeout_ms = int(action["timeout_ms"])

        def build(act_val):
            def _f():
                r = SetMcInputSource.Request()
                r.request = CommonRequest()
                r.request.header = RequestHeader()
                r.request.header.stamp = self.get_clock().now().to_msg()
                r.action = McInputAction()
                r.action.value = act_val
                r.input_source.name = name
                r.input_source.priority = priority
                r.input_source.timeout = timeout_ms
                return r
            return _f

        res, err = self._call_with_retry(
            self.cli_input_source, build(McInputAction.INPUTACTION_ADD)
        )
        if res is not None and res.response.header.code == 0:
            self._emit_json({
                "kind": "service_result",
                "result": {"op": "register_input_source", "req_id": req_id, "ok": True, "code": 0, "status": 1, "message": "added"},
            })
            return
        res2, err2 = self._call_with_retry(
            self.cli_input_source, build(McInputAction.INPUTACTION_ENABLE)
        )
        if res2 is not None and res2.response.header.code == 0:
            self._emit_json({
                "kind": "service_result",
                "result": {"op": "register_input_source", "req_id": req_id, "ok": True, "code": 0, "status": 1, "message": "enabled"},
            })
            return
        code = int(res2.response.header.code) if res2 is not None else (-1 if res is None else int(res.response.header.code))
        msg = err2 or err or "register_input_source_failed"
        self._emit_json({
            "kind": "service_result",
            "result": {"op": "register_input_source", "req_id": req_id, "ok": False, "code": code, "status": 2, "message": msg},
        })

    def _run_set_mc_action(self, action: dict):
        req_id = int(action["req_id"])
        source = str(action["source"])
        action_desc = str(action["action_desc"])

        def build():
            r = SetMcAction.Request()
            r.header = RequestHeader()
            r.header.stamp = self.get_clock().now().to_msg()
            r.source = source
            cmd = McActionCommand()
            cmd.action_desc = action_desc
            r.command = cmd
            return r

        res, err = self._call_with_retry(self.cli_set_action, build)
        if res is None:
            self._emit_json({
                "kind": "service_result",
                "result": {"op": "set_mc_action", "req_id": req_id, "ok": False, "code": -1, "status": 4, "message": err or "timeout"},
            })
            return
        code = int(res.response.header.code)
        status = int(res.response.status.value)
        message = str(res.response.message)
        ok = (code == 0 and status == 1)
        self._emit_json({
            "kind": "service_result",
            "result": {"op": "set_mc_action", "req_id": req_id, "ok": ok, "code": code, "status": status, "message": message},
        })


def stdin_reader(node: X2RosBridge, stop_evt: threading.Event):
    for line in sys.stdin:
        if stop_evt.is_set():
            break
        line = line.strip()
        if not line:
            continue
        try:
            action = json.loads(line)
            node.handle_action(action)
        except Exception as exc:
            sys.stderr.write(f"x2_ros_bridge stdin error: {exc}\n")
            sys.stderr.flush()
    stop_evt.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--writable", action="store_true", help="Enable AimDK write publishers and service clients")
    parser.add_argument("--node-name", default="embodied_x2_ros_bridge")
    args = parser.parse_args()

    rclpy.init(args=None)
    node = X2RosBridge(writable=args.writable, node_name=args.node_name)
    stop_evt = threading.Event()
    reader = threading.Thread(target=stdin_reader, args=(node, stop_evt), daemon=True)
    reader.start()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop_evt.is_set():
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

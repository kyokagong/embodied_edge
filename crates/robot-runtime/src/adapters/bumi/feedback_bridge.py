#!/usr/bin/env python3
"""Official Bumi LowController SDK bridge (writable).
Stdout (dup fd 1) carries JSON feedback frames to bumi-sdk-server.
Stdin receives JSON motor commands: set_joint / stop.
No motor torque is applied on startup until an explicit set_joint command arrives.
"""
import json
import math
import os
import signal
import sys
import threading
import time

output = os.fdopen(os.dup(1), 'w', buffering=1)
os.dup2(2, 1)

from lowcontrol_py import LowController, MotorCmd

lock = threading.Lock()
cmd_lock = threading.Lock()
latest = None
sequence = 0
stopping = threading.Event()
armed = False
last_cmd_time = 0.0

for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: stopping.set())

ctrl = LowController.instance()
cmds = []
for hw in range(21):
    c = MotorCmd()
    c.motor_id = hw
    c.pos = 0.0
    c.vel = 0.0
    c.tau = 0.0
    c.kp = 0.0
    c.kd = 0.0
    cmds.append(c)

def send_damp(kd_val, frames=5):
    with cmd_lock:
        for _ in range(frames):
            for hw in range(21):
                c = cmds[hw]
                c.motor_id = hw
                c.pos = 0.0
                c.vel = 0.0
                c.tau = 0.0
                c.kp = 0.0
                c.kd = float(kd_val)
            ctrl.set_joint(cmds)
            if frames > 1:
                time.sleep(0.01)

def on_status(status):
    global latest, sequence
    received = time.monotonic_ns()
    with lock:
        sequence += 1
        latest = {
            'sequence': sequence,
            'received_at_ns': received,
            'motors': [
                dict(
                    motor_id=int(m.motor_id),
                    pos=float(m.pos),
                    vel=float(m.vel),
                    tau=float(m.tau),
                    temperature=int(m.temperature),
                    error=int(m.error),
                )
                for m in status.motor_data
            ],
            'ori_xyzw': [float(x) for x in status.imu_data.ori],
            'angular_vel': [float(x) for x in status.imu_data.angular_vel],
            'linear_acc': [float(x) for x in status.imu_data.linear_acc],
            'workmode': int(status.workmode),
            'battery': {
                name: int(getattr(status.bms_data, name))
                for name in ('battery_soc', 'battery_soh', 'battery_temp', 'battery_alarm')
            },
            'mode_attempts_blocked': 0,
            'dds_writes_blocked': 0,
        }

def command_reader():
    global armed, last_cmd_time
    for raw in sys.stdin:
        if stopping.is_set():
            break
        raw = raw.strip()
        if not raw:
            continue
        try:
            msg = json.loads(raw)
        except json.JSONDecodeError:
            continue
        kind = msg.get('kind')
        if kind == 'set_joint':
            pos = msg.get('pos')
            kp = msg.get('kp')
            kd = msg.get('kd')
            if (
                isinstance(pos, list) and len(pos) == 21
                and isinstance(kp, list) and len(kp) == 21
                and isinstance(kd, list) and len(kd) == 21
                and all(math.isfinite(float(x)) for x in pos)
                and all(math.isfinite(float(x)) and float(x) >= 0.0 for x in kp)
                and all(math.isfinite(float(x)) and float(x) >= 0.0 for x in kd)
            ):
                with cmd_lock:
                    for hw in range(21):
                        c = cmds[hw]
                        c.motor_id = hw
                        c.pos = float(pos[hw])
                        c.vel = 0.0
                        c.tau = 0.0
                        c.kp = float(kp[hw])
                        c.kd = float(kd[hw])
                    ctrl.set_joint(cmds)
                armed = True
                last_cmd_time = time.monotonic()
        elif kind == 'stop':
            mode = msg.get('mode', 'passive')
            kd_val = 1.0 if mode == 'damped' else 0.0
            armed = False
            send_damp(kd_val, frames=5)
    # Stdin closed -> parent exited; damp safely if armed.
    if armed:
        armed = False
        send_damp(0.5, frames=5)
    stopping.set()

if not ctrl.init():
    raise RuntimeError('LowController.init() failed')
ctrl.subscribe_robot_hardware_status(on_status)

reader_thread = threading.Thread(target=command_reader, daemon=True)
reader_thread.start()

last_sequence = 0
while not stopping.wait(0.002):
    if armed and (time.monotonic() - last_cmd_time) > 0.25:
        armed = False
        send_damp(0.5, frames=5)
    with lock:
        frame = latest
    if frame and frame['sequence'] != last_sequence:
        output.write(json.dumps(frame, allow_nan=False, separators=(',', ':')) + '\n')
        last_sequence = frame['sequence']

if armed:
    armed = False
    send_damp(0.5, frames=5)
os._exit(0)

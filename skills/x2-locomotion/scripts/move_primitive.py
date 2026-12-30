#!/usr/bin/env python3
"""Closed-loop and safety-hardened flat-ground locomotion controller for Lingxi X2.

Supports three modes:
  1) `--mode move_relative` (`x2_base_move_relative`):
     20 Hz closed-loop displacement controller driven by live MC leg odometry
     (`/aima/mc/leg_odometry` via `/v1/x2/lidar/bev` + `/v1/x2/odom`) with continuous
     linear deceleration, early-stop lead compensation, and 360-deg omni-directional AEB.
  2) `--mode approach_target` (`x2_approach_target`):
     Two-phase closed-loop docking to bring a 3D target `target_base_m` to a desired
     grasping standoff `(standoff_x_m, align_y_m)` while respecting hard obstacle clearance.
  3) `--mode velocity` (legacy fallback / internal):
     Velocity + duration primitive hardened with 0.45 m hard standoff, continuous linear
     deceleration, 360-deg omni-directional AEB, and zero glitch-skip delay.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
import uuid
import numpy as np

IK_SCRIPTS = Path(__file__).resolve().parents[2] / "x2-ik-manipulation/scripts"
sys.path.insert(0, str(IK_SCRIPTS))
from common import ControlCoreHttp, load_yaml_config


def wrap_pi(rad: float) -> float:
    return (float(rad) + math.pi) % (2.0 * math.pi) - math.pi


def world_delta_to_start_body(
    x: float,
    y: float,
    yaw: float,
    x0: float,
    y0: float,
    yaw0: float,
) -> tuple[float, float, float]:
    """Rotate world-frame odometry displacement into the starting `base_link` frame."""
    dx_w = float(x) - float(x0)
    dy_w = float(y) - float(y0)
    c = math.cos(float(yaw0))
    s = math.sin(float(yaw0))
    dx_b = c * dx_w + s * dy_w
    dy_b = -s * dx_w + c * dy_w
    dyaw = wrap_pi(float(yaw) - float(yaw0))
    return dx_b, dy_b, dyaw


def compute_linear_vx_cap(d_front_m: float | None, min_front_m: float = 0.45, slow_zone_m: float = 0.95) -> float:
    """Continuous linear deceleration envelope: smoothly ramp max forward speed down to 0.06 m/s
    as front clearance approaches `min_front_m`, minimizing bipedal stopping-step glide (<2 cm)."""
    if d_front_m is None or d_front_m >= slow_zone_m:
        return 0.40
    return float(max(0.06, min(0.24, 0.45 * (float(d_front_m) - float(min_front_m)))))


def compute_hard_brake_m(cmd_vx: float, min_front_m: float = 0.45, speed_margin_s: float = 0.35) -> float:
    return float(min_front_m) + float(speed_margin_s) * max(0.0, float(cmd_vx) - 0.08)


def evaluate_omni_aeb(
    status: dict,
    cmd_vx: float,
    cmd_vy: float,
    cmd_wz: float,
    min_front_m: float = 0.45,
    min_rear_m: float = 0.40,
    min_side_m: float = 0.38,
    turn_prox_m: float = 0.44,
    turn_max_wz: float = 0.35,
    slow_zone_m: float = 0.95,
    speed_margin_s: float = 0.35,
) -> tuple[float, float, float, str | None]:
    """Apply 360-deg omni-directional AEB & continuous deceleration to `(cmd_vx, cmd_vy, cmd_wz)`.
    Returns `(safe_vx, safe_vy, safe_wz, brake_reason_or_None)`.
    """
    vx, vy, wz = float(cmd_vx), float(cmd_vy), float(cmd_wz)
    front_m = status.get("corridor_front_m")
    rear_m = status.get("corridor_rear_m")
    left_m = status.get("corridor_left_m")
    right_m = status.get("corridor_right_m")
    foot_m = status.get("nearest_footprint_m")
    dropoff = bool(status.get("floor_dropoff", False))

    if vx > 0.0:
        if dropoff:
            return 0.0, 0.0, 0.0, "rgbd_floor_dropoff"
        if front_m is not None:
            v_cap = compute_linear_vx_cap(front_m, min_front_m=min_front_m, slow_zone_m=slow_zone_m)
            vx = min(vx, v_cap)
            hard_m = compute_hard_brake_m(vx, min_front_m=min_front_m, speed_margin_s=speed_margin_s)
            if front_m < hard_m:
                return 0.0, 0.0, 0.0, f"forward_obstacle_aeb:corridor_front_m={front_m:.3f}<{hard_m:.2f}"

    if vx < 0.0 and rear_m is not None and rear_m < min_rear_m:
        return 0.0, 0.0, 0.0, f"rear_obstacle_aeb:corridor_rear_m={rear_m:.3f}<{min_rear_m:.2f}"

    if vy > 0.0 and left_m is not None and left_m < min_side_m:
        return 0.0, 0.0, 0.0, f"left_obstacle_aeb:corridor_left_m={left_m:.3f}<{min_side_m:.2f}"

    if vy < 0.0 and right_m is not None and right_m < min_side_m:
        return 0.0, 0.0, 0.0, f"right_obstacle_aeb:corridor_right_m={right_m:.3f}<{min_side_m:.2f}"

    if abs(wz) > turn_max_wz:
        near_front = front_m is not None and front_m < turn_prox_m
        near_any = foot_m is not None and foot_m < min_side_m
        if near_front or near_any:
            wz = max(-turn_max_wz, min(turn_max_wz, wz))

    return vx, vy, wz, None


def compute_closed_loop_cmd(
    err_x: float,
    err_y: float,
    err_yaw_rad: float,
    pos_tol_m: float = 0.025,
    yaw_tol_rad: float = math.radians(3.0),
    lead_x_m: float = 0.025,
    lead_y_m: float = 0.025,
    lead_yaw_rad: float = math.radians(3.0),
) -> tuple[float, float, float, bool]:
    """Compute smooth decelerating bipedal velocity command from remaining body-frame error.
    Uses early-stop lead compensation so bipedal stopping-step glide lands cleanly on target.
    Returns `(vx, vy, wz, goal_reached)`.
    """
    x_done = abs(err_x) <= max(pos_tol_m, lead_x_m)
    y_done = abs(err_y) <= max(pos_tol_m, lead_y_m)
    yaw_done = abs(err_yaw_rad) <= max(yaw_tol_rad, lead_yaw_rad)
    if x_done and y_done and yaw_done:
        return 0.0, 0.0, 0.0, True

    # For bipedal stability, finish large yaw turns before long translations
    if abs(err_yaw_rad) > math.radians(8.0) and (abs(err_x) > 0.12 or abs(err_y) > 0.12):
        mag = min(0.70, max(0.42, abs(err_yaw_rad) * 1.4))
        return 0.0, 0.0, math.copysign(mag, err_yaw_rad), False

    vx = 0.0
    if not x_done:
        rem = abs(err_x) - lead_x_m
        mag = min(0.24, max(0.08, 0.65 * rem + 0.05))
        vx = math.copysign(mag, err_x)

    vy = 0.0
    if not y_done:
        rem = abs(err_y) - lead_y_m
        # X2 bipedal lateral gait needs >= 0.28 m/s to step cleanly
        mag = min(0.45, max(0.28, 0.90 * rem + 0.22))
        vy = math.copysign(mag, err_y)

    wz = 0.0
    if not yaw_done:
        rem = abs(err_yaw_rad) - lead_yaw_rad
        mag = min(0.68, max(0.42, 1.35 * rem + 0.35))
        wz = math.copysign(mag, err_yaw_rad)

    return vx, vy, wz, False


def _front_obstacle_min_m(cc: ControlCoreHttp) -> float | None:
    """Fallback closest obstacle ahead of torso using /v1/x2/lidar/obstacles_3d."""
    try:
        lobs = cc.get_json("/v1/x2/lidar/obstacles_3d")
        raw_mm = lobs.get("points_mm") or []
        if lobs.get("stale") or len(raw_mm) < 9:
            return None
        pts = np.asarray(raw_mm, dtype=np.float64).reshape(-1, 3) / 1000.0
        front = pts[
            (pts[:, 0] >= 0.16)
            & (pts[:, 0] <= 2.50)
            & (np.abs(pts[:, 1]) <= 0.34)
            & (pts[:, 2] >= -0.25)
            & (pts[:, 2] <= 0.65)
        ]
        if front.shape[0] < 3:
            return None
        return float(np.percentile(front[:, 0], 5))
    except Exception:
        return None


def _read_bev_and_odom(cc: ControlCoreHttp) -> dict:
    """Read unified 360-deg corridors + live leg_odometry from `/v1/x2/lidar/bev` in one local call."""
    try:
        bev = cc.get_json("/v1/x2/lidar/bev")
    except Exception:
        l3d = _front_obstacle_min_m(cc)
        lid = round(l3d + 0.1026, 3) if l3d is not None else None
        return {
            "seq": None,
            "corridor_front_m": lid,
            "lidar_corridor_front_m": lid,
            "floor_rgbd_front_m": None,
            "corridor_rear_m": None,
            "corridor_left_m": None,
            "corridor_right_m": None,
            "nearest_footprint_m": lid,
            "floor_dropoff": False,
            "leg_odom": None,
        }
    fl = bev.get("floor_nearest_m") or {}
    fl_stale = bool(fl.get("stale", True))
    dropoff = (not fl_stale) and bool(fl.get("dropoff"))
    floor_m = None
    if not fl_stale:
        raw_fl = fl.get("corridor_front")
        if raw_fl is None:
            raw_fl = fl.get("front")
        if raw_fl is not None:
            floor_m = float(raw_fl)

    lidar_stale = bool(bev.get("stale", True))
    lidar_front = None if lidar_stale else (
        float(bev["lidar_corridor_front_m"]) if bev.get("lidar_corridor_front_m") is not None else None
    )
    corridor_front = float(bev["corridor_front_m"]) if bev.get("corridor_front_m") is not None else None
    if corridor_front is None:
        cands = [v for v in (lidar_front, floor_m) if v is not None]
        corridor_front = min(cands) if cands else None

    corridor_rear = None if lidar_stale else (
        float(bev["corridor_rear_m"]) if bev.get("corridor_rear_m") is not None else None
    )
    corridor_left = float(bev["corridor_left_m"]) if bev.get("corridor_left_m") is not None else None
    corridor_right = float(bev["corridor_right_m"]) if bev.get("corridor_right_m") is not None else None
    nearest_foot = float(bev["nearest_footprint_m"]) if bev.get("nearest_footprint_m") is not None else None

    odom = bev.get("leg_odom") if isinstance(bev.get("leg_odom"), dict) else None
    if not odom or odom.get("stale", True):
        try:
            odom2 = cc.get_json("/v1/x2/odom")
            if isinstance(odom2, dict) and not odom2.get("stale", True):
                odom = odom2
        except Exception:
            pass

    return {
        "seq": bev.get("seq"),
        "corridor_front_m": corridor_front,
        "lidar_corridor_front_m": lidar_front,
        "floor_rgbd_front_m": floor_m,
        "corridor_rear_m": corridor_rear,
        "corridor_left_m": corridor_left,
        "corridor_right_m": corridor_right,
        "nearest_footprint_m": nearest_foot,
        "floor_dropoff": dropoff,
        "leg_odom": odom,
    }


def _send_zero_brake(cc: ControlCoreHttp, ttl_ms: int) -> None:
    for idx in range(2):
        try:
            cc.post_json(
                "/v1/skills/locomotion",
                {
                    "request_id": f"loc_brake_{idx}_{uuid.uuid4().hex[:8]}",
                    "vx_m_s": 0.0,
                    "vy_m_s": 0.0,
                    "wz_rad_s": 0.0,
                    "ttl_ms": ttl_ms,
                },
            )
        except Exception:
            pass
        if idx == 0:
            time.sleep(0.05)


def _wait_standstill_settled(cc: ControlCoreHttp, min_wait_s: float = 0.55, max_wait_s: float = 2.20) -> str:
    """Wait after braking until X2 completes its stopping footstep and truly settles in STAND_DEFAULT."""
    t_stop = time.monotonic()
    mc_desc = "unknown"
    prev_xy: tuple[float, float] | None = None
    still_count = 0
    while True:
        elapsed = time.monotonic() - t_stop
        try:
            tel = cc.get_json("/v1/x2/telemetry")
            mc_desc = str((tel.get("mc") or {}).get("action_desc") or "unknown")
        except Exception:
            pass
        try:
            st = _read_bev_and_odom(cc)
            od = st.get("leg_odom") or {}
            if not od.get("stale", True):
                cur_xy = (float(od.get("x_m", 0.0)), float(od.get("y_m", 0.0)))
                if prev_xy is not None:
                    step_d = math.hypot(cur_xy[0] - prev_xy[0], cur_xy[1] - prev_xy[1])
                    if step_d < 0.004:
                        still_count += 1
                    else:
                        still_count = 0
                prev_xy = cur_xy
        except Exception:
            pass
        if elapsed >= min_wait_s and mc_desc == "STAND_DEFAULT" and (prev_xy is None or still_count >= 2):
            return mc_desc
        if elapsed >= max_wait_s:
            return mc_desc
        time.sleep(0.08)


def _is_locomotion_mc_ready(tel: dict) -> tuple[bool, str, str]:
    mc_desc = str((tel.get("mc") or {}).get("action_desc") or "unknown")
    rt_state = str((tel.get("runtime") or {}).get("state") or "unknown")
    ok_mc = (
        mc_desc in ("STAND_DEFAULT", "LOCOMOTION_DEFAULT", "LOCOMOTION_STEP")
        or mc_desc.startswith("RL_LOCOMOTION")
    )
    ok_rt = rt_state in ("idle_stand", "locomotion")
    return (ok_mc and ok_rt), mc_desc, rt_state


def _ensure_stand_ready(cc: ControlCoreHttp, timeout_s: float = 9.5) -> tuple[str, str, bool]:
    tel = cc.get_json("/v1/x2/telemetry")
    ready, mc_desc, rt_state = _is_locomotion_mc_ready(tel)
    if ready:
        return mc_desc, rt_state, False

    if rt_state != "stopping_to_stand":
        cc.post_json("/v1/x2/mode", {"request_id": f"mode_{uuid.uuid4().hex[:8]}", "mode": "stand"})
    deadline = time.monotonic() + timeout_s
    last_err = None
    while time.monotonic() < deadline:
        time.sleep(0.25)
        tel = cc.get_json("/v1/x2/telemetry")
        ready, mc_desc, rt_state = _is_locomotion_mc_ready(tel)
        if ready:
            return mc_desc, rt_state, True
        rt = tel.get("runtime") or {}
        if rt.get("stop_error") or rt.get("error"):
            last_err = rt.get("stop_error") or rt.get("error")
        if rt_state == "fault_blocked" or str(rt.get("stop_state") or "") == "stop_failed":
            break
    rt_err = (tel.get("runtime") or {}).get("stop_error") or (tel.get("runtime") or {}).get("error") or last_err
    raise RuntimeError(f"mc_mode_switch_failed:mc_action={mc_desc},runtime_state={rt_state},detail={rt_err}")


def _limits_from_cfg(cfg: dict, min_clearance_override: float | None = None) -> dict:
    d = cfg.get("defaults") or {}
    min_front = float(d.get("min_front_obstacle_m", 0.45))
    if min_clearance_override is not None:
        min_front = max(0.38, min(0.80, float(min_clearance_override)))
    return {
        "ttl_ms": int(d.get("ttl_ms", 180)),
        "renew": float(d.get("renew_interval_s", 0.05)),
        "min_front_m": min_front,
        "min_rear_m": float(d.get("min_rear_obstacle_m", 0.40)),
        "min_side_m": float(d.get("min_side_obstacle_m", 0.38)),
        "turn_prox_m": float(d.get("turn_proximity_m", 0.44)),
        "turn_max_wz": float(d.get("turn_max_wz_near_rad_s", 0.35)),
        "slow_zone_m": float(d.get("slow_zone_m", 0.95)),
        "speed_margin_s": float(d.get("speed_brake_margin_s", 0.35)),
        "pos_tol_m": float(d.get("odom_pos_tol_m", 0.025)),
        "yaw_tol_rad": math.radians(float(d.get("odom_yaw_tol_deg", 3.0))),
        "lead_x_m": float(d.get("odom_stop_lead_x_m", 0.025)),
        "lead_y_m": float(d.get("odom_stop_lead_y_m", 0.025)),
        "lead_yaw_rad": math.radians(float(d.get("odom_stop_lead_yaw_deg", 3.0))),
        "max_time_s": float(d.get("odom_max_time_s", 12.0)),
    }


def _corridor_summary(st: dict) -> dict:
    def _r(k: str) -> float | None:
        v = st.get(k)
        return round(float(v), 3) if v is not None else None

    return {
        "front_obstacle_min_m": _r("corridor_front_m"),
        "corridor_front_m": _r("corridor_front_m"),
        "lidar_corridor_front_m": _r("lidar_corridor_front_m"),
        "floor_rgbd_front_m": _r("floor_rgbd_front_m"),
        "corridor_rear_m": _r("corridor_rear_m"),
        "corridor_left_m": _r("corridor_left_m"),
        "corridor_right_m": _r("corridor_right_m"),
        "nearest_footprint_m": _r("nearest_footprint_m"),
        "floor_dropoff": bool(st.get("floor_dropoff", False)),
    }


def run_move_relative(
    cfg: dict,
    dx_m: float = 0.0,
    dy_m: float = 0.0,
    dyaw_deg: float = 0.0,
    min_clearance_m: float | None = None,
    max_time_s: float | None = None,
    dry_run: bool = False,
) -> dict:
    """Closed-loop body-frame relative displacement using MC leg odometry + 360-deg AEB."""
    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    caps = cc.get_json("/v1/capabilities")
    lim = _limits_from_cfg(cfg, min_clearance_override=min_clearance_m)
    dx_req = float(np.clip(dx_m, -1.5, 2.0))
    dy_req = float(np.clip(dy_m, -1.0, 1.0))
    dyaw_deg_req = float(np.clip(dyaw_deg, -180.0, 180.0))
    dyaw_req = math.radians(dyaw_deg_req)
    timeout_s = float(np.clip(max_time_s if max_time_s is not None else lim["max_time_s"], 1.5, 20.0))

    st0 = _read_bev_and_odom(cc)
    od0 = st0.get("leg_odom") or {}
    odom_ok = isinstance(od0, dict) and not od0.get("stale", True)

    if dry_run:
        vx_p, vy_p, wz_p, done0 = compute_closed_loop_cmd(dx_req, dy_req, dyaw_req)
        _, _, _, pre_brake = evaluate_omni_aeb(
            st0,
            vx_p,
            vy_p,
            wz_p,
            min_front_m=lim["min_front_m"],
            min_rear_m=lim["min_rear_m"],
            min_side_m=lim["min_side_m"],
            turn_prox_m=lim["turn_prox_m"],
            turn_max_wz=lim["turn_max_wz"],
            slow_zone_m=lim["slow_zone_m"],
            speed_margin_s=lim["speed_margin_s"],
        )
        return {
            "ok": True,
            "mode": "move_relative",
            "executed": False,
            "dry_run": True,
            "odom_available": odom_ok,
            "requested_delta": {"dx_m": round(dx_req, 3), "dy_m": round(dy_req, 3), "dyaw_deg": round(dyaw_deg_req, 1)},
            "already_within_tolerance": done0,
            "would_brake_immediately": pre_brake is not None,
            "brake_reason": pre_brake,
            **_corridor_summary(st0),
        }

    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")

    mc_before, _, switched = _ensure_stand_ready(cc, timeout_s=9.5)
    if switched:
        time.sleep(0.35)

    st0 = _read_bev_and_odom(cc)
    od0 = st0.get("leg_odom") or {}
    if not isinstance(od0, dict) or od0.get("stale", True):
        raise RuntimeError("leg_odometry_unavailable_or_stale")

    x0 = float(od0["x_m"])
    y0 = float(od0["y_m"])
    yaw0 = float(od0["yaw_rad"])

    vx_init, vy_init, wz_init, done_init = compute_closed_loop_cmd(
        dx_req,
        dy_req,
        dyaw_req,
        pos_tol_m=lim["pos_tol_m"],
        yaw_tol_rad=lim["yaw_tol_rad"],
        lead_x_m=lim["lead_x_m"],
        lead_y_m=lim["lead_y_m"],
        lead_yaw_rad=lim["lead_yaw_rad"],
    )
    if done_init:
        return {
            "ok": True,
            "mode": "move_relative",
            "executed": False,
            "stop_reason": "already_at_goal",
            "requested_delta": {"dx_m": round(dx_req, 3), "dy_m": round(dy_req, 3), "dyaw_deg": round(dyaw_deg_req, 1)},
            "actual_odom_delta": {"dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0},
            "residual_error": {"dx_m": round(dx_req, 3), "dy_m": round(dy_req, 3), "dyaw_deg": round(dyaw_deg_req, 1)},
            "mc_action_before": mc_before,
            "mc_action_after": mc_before,
            **_corridor_summary(st0),
        }

    # Pre-move 360-deg AEB check using creep threshold so we never even initiate a colliding step
    _, _, _, pre_brake = evaluate_omni_aeb(
        st0,
        min(vx_init, 0.08) if vx_init > 0.0 else vx_init,
        vy_init,
        wz_init,
        min_front_m=lim["min_front_m"],
        min_rear_m=lim["min_rear_m"],
        min_side_m=lim["min_side_m"],
        turn_prox_m=lim["turn_prox_m"],
        turn_max_wz=lim["turn_max_wz"],
        slow_zone_m=lim["slow_zone_m"],
        speed_margin_s=lim["speed_margin_s"],
    )
    if pre_brake is not None:
        return {
            "ok": True,
            "mode": "move_relative",
            "executed": False,
            "stopped_early_by_brake": True,
            "stop_reason": "aeb_obstacle_stop",
            "brake_reason": pre_brake,
            "requested_delta": {"dx_m": round(dx_req, 3), "dy_m": round(dy_req, 3), "dyaw_deg": round(dyaw_deg_req, 1)},
            "actual_odom_delta": {"dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0},
            "residual_error": {"dx_m": round(dx_req, 3), "dy_m": round(dy_req, 3), "dyaw_deg": round(dyaw_deg_req, 1)},
            "mc_action_before": mc_before,
            "mc_action_after": mc_before,
            **_corridor_summary(st0),
            "note": f"出发前触发 360° 防撞护盾（{pre_brake}），已阻止碰撞移动；可先调整方向/后退或直接定位抓取。",
        }

    t0 = time.monotonic()
    ticks = 0
    last_gen = None
    stop_reason = "timeout"
    brake_reason: str | None = None
    st_now = st0
    last_progress_t = t0
    best_err_norm = math.hypot(dx_req, dy_req) + 0.3 * abs(dyaw_req)

    try:
        while time.monotonic() - t0 < timeout_s:
            st_now = _read_bev_and_odom(cc)
            od = st_now.get("leg_odom") or {}
            if not isinstance(od, dict) or od.get("stale", True):
                stop_reason = "odom_lost"
                break
            tx, ty, tyaw = world_delta_to_start_body(
                float(od["x_m"]), float(od["y_m"]), float(od["yaw_rad"]), x0, y0, yaw0
            )
            err_x = dx_req - tx
            err_y = dy_req - ty
            err_yaw = wrap_pi(dyaw_req - tyaw)
            err_norm = math.hypot(err_x, err_y) + 0.3 * abs(err_yaw)
            if err_norm < best_err_norm - 0.015:
                best_err_norm = err_norm
                last_progress_t = time.monotonic()
            elif time.monotonic() - last_progress_t > 2.8 and ticks >= 15:
                stop_reason = "stalled_no_progress"
                break

            cmd_vx, cmd_vy, cmd_wz, reached = compute_closed_loop_cmd(
                err_x,
                err_y,
                err_yaw,
                pos_tol_m=lim["pos_tol_m"],
                yaw_tol_rad=lim["yaw_tol_rad"],
                lead_x_m=lim["lead_x_m"],
                lead_y_m=lim["lead_y_m"],
                lead_yaw_rad=lim["lead_yaw_rad"],
            )
            if reached:
                stop_reason = "reached_goal"
                break

            safe_vx, safe_vy, safe_wz, reason_aeb = evaluate_omni_aeb(
                st_now,
                cmd_vx,
                cmd_vy,
                cmd_wz,
                min_front_m=lim["min_front_m"],
                min_rear_m=lim["min_rear_m"],
                min_side_m=lim["min_side_m"],
                turn_prox_m=lim["turn_prox_m"],
                turn_max_wz=lim["turn_max_wz"],
                slow_zone_m=lim["slow_zone_m"],
                speed_margin_s=lim["speed_margin_s"],
            )
            if reason_aeb is not None:
                stop_reason = "aeb_obstacle_stop"
                brake_reason = reason_aeb
                break

            res = cc.post_json(
                "/v1/skills/locomotion",
                {
                    "request_id": f"loc_cl_{uuid.uuid4().hex[:10]}",
                    "vx_m_s": round(safe_vx, 4),
                    "vy_m_s": round(safe_vy, 4),
                    "wz_rad_s": round(safe_wz, 4),
                    "ttl_ms": lim["ttl_ms"],
                },
            )
            last_gen = res.get("generation")
            ticks += 1
            if res.get("aeb_braked"):
                stop_reason = "aeb_obstacle_stop"
                brake_reason = str(res.get("aeb_reason") or "control_core_aeb_brake")
                break
            time.sleep(lim["renew"])
    finally:
        _send_zero_brake(cc, lim["ttl_ms"])

    elapsed = round(time.monotonic() - t0, 3)
    mc_after = _wait_standstill_settled(cc, min_wait_s=0.55, max_wait_s=2.20)
    st_end = _read_bev_and_odom(cc)
    od_end = st_end.get("leg_odom") or {}
    if isinstance(od_end, dict) and not od_end.get("stale", True):
        act_x, act_y, act_yaw = world_delta_to_start_body(
            float(od_end["x_m"]), float(od_end["y_m"]), float(od_end["yaw_rad"]), x0, y0, yaw0
        )
    else:
        act_x, act_y, act_yaw = 0.0, 0.0, 0.0

    res_x = dx_req - act_x
    res_y = dy_req - act_y
    res_yaw_deg = math.degrees(wrap_pi(dyaw_req - act_yaw))
    stopped_by_brake = stop_reason == "aeb_obstacle_stop"
    out = {
        "ok": True,
        "mode": "move_relative",
        "executed": ticks > 0,
        "stop_reason": stop_reason,
        "stopped_early_by_brake": stopped_by_brake,
        "brake_reason": brake_reason,
        "generation": last_gen,
        "ticks": ticks,
        "elapsed_s": elapsed,
        "mc_action_before": mc_before,
        "mc_action_after": mc_after,
        "requested_delta": {"dx_m": round(dx_req, 3), "dy_m": round(dy_req, 3), "dyaw_deg": round(dyaw_deg_req, 1)},
        "actual_odom_delta": {"dx_m": round(act_x, 3), "dy_m": round(act_y, 3), "dyaw_deg": round(math.degrees(act_yaw), 1)},
        "residual_error": {"dx_m": round(res_x, 3), "dy_m": round(res_y, 3), "dyaw_deg": round(res_yaw_deg, 1)},
        **_corridor_summary(st_end),
    }
    cf = out.get("corridor_front_m")
    if stopped_by_brake:
        out["note"] = (
            f"闭环移动触发 360° 安全刹车停稳（{brake_reason}，实测位移 dx={act_x:+.3f}m, dy={act_y:+.3f}m, dyaw={math.degrees(act_yaw):+.1f}°；"
            f"当前前方净空 {cf:.2f}m，已保留安全脚尖净空）。可直接重新定位并准备抓取。"
            if cf is not None
            else f"闭环移动触发安全刹车停稳（{brake_reason}）。"
        )
    else:
        out["note"] = (
            f"闭环位移完成（{stop_reason}）：目标 ({dx_req:+.2f}m, {dy_req:+.2f}m, {dyaw_deg_req:+.1f}°) → "
            f"实测里程计 ({act_x:+.3f}m, {act_y:+.3f}m, {math.degrees(act_yaw):+.1f}°)，残差 ({res_x:+.3f}m, {res_y:+.3f}m, {res_yaw_deg:+.1f}°)。"
        )
    return out


def run_approach_target(
    cfg: dict,
    target_base_m: list[float],
    standoff_x_m: float = 0.46,
    align_y_m: float = 0.0,
    min_clearance_m: float | None = None,
    dry_run: bool = False,
) -> dict:
    """Two-phase closed-loop docking to place `target_base_m` at ideal grasp standoff `(standoff_x_m, align_y_m)`."""
    tx, ty, tz = float(target_base_m[0]), float(target_base_m[1]), float(target_base_m[2])
    st_x = float(np.clip(standoff_x_m, 0.36, 0.65))
    al_y = float(np.clip(align_y_m, -0.25, 0.25))
    dy_needed = float(np.clip(ty - al_y, -0.80, 0.80))
    dx_needed = float(np.clip(tx - st_x, -0.60, 2.00))

    phases: list[dict] = []
    tot_dx = 0.0
    tot_dy = 0.0
    tot_dyaw = 0.0
    last_res: dict | None = None

    if dry_run:
        r_lat = run_move_relative(cfg, dx_m=0.0, dy_m=dy_needed, dyaw_deg=0.0, min_clearance_m=min_clearance_m, dry_run=True) if abs(dy_needed) > 0.045 else None
        r_fwd = run_move_relative(cfg, dx_m=dx_needed, dy_m=0.0, dyaw_deg=0.0, min_clearance_m=min_clearance_m, dry_run=True) if abs(dx_needed) > 0.035 else None
        return {
            "ok": True,
            "mode": "approach_target",
            "executed": False,
            "dry_run": True,
            "target_base_m": [round(tx, 4), round(ty, 4), round(tz, 4)],
            "planned_lateral_dy_m": round(dy_needed, 3),
            "planned_forward_dx_m": round(dx_needed, 3),
            "standoff_x_m": st_x,
            "align_y_m": al_y,
            "lateral_preview": r_lat,
            "forward_preview": r_fwd,
        }

    # Phase 1: Lateral alignment first (eliminates side offset before approaching box edge)
    if abs(dy_needed) > 0.045:
        r_lat = run_move_relative(
            cfg, dx_m=0.0, dy_m=dy_needed, dyaw_deg=0.0, min_clearance_m=min_clearance_m, dry_run=False
        )
        phases.append({"phase": "lateral_align", **r_lat})
        od = r_lat.get("actual_odom_delta") or {}
        tot_dx += float(od.get("dx_m", 0.0))
        tot_dy += float(od.get("dy_m", 0.0))
        tot_dyaw += float(od.get("dyaw_deg", 0.0))
        last_res = r_lat

    # Phase 2: Closed-loop forward/backward approach with continuous deceleration & hard obstacle stop
    rem_dx = dx_needed - tot_dx
    if abs(rem_dx) > 0.035:
        r_fwd = run_move_relative(
            cfg, dx_m=rem_dx, dy_m=0.0, dyaw_deg=0.0, min_clearance_m=min_clearance_m, dry_run=False
        )
        phases.append({"phase": "forward_approach", **r_fwd})
        od = r_fwd.get("actual_odom_delta") or {}
        tot_dx += float(od.get("dx_m", 0.0))
        tot_dy += float(od.get("dy_m", 0.0))
        tot_dyaw += float(od.get("dyaw_deg", 0.0))
        last_res = r_fwd

    est_after = [round(tx - tot_dx, 3), round(ty - tot_dy, 3), round(tz, 3)]
    stop_reason = (last_res or {}).get("stop_reason", "already_in_standoff")
    corridors = {
        k: (last_res or {}).get(k)
        for k in (
            "front_obstacle_min_m",
            "corridor_front_m",
            "corridor_rear_m",
            "corridor_left_m",
            "corridor_right_m",
            "floor_rgbd_front_m",
            "lidar_corridor_front_m",
        )
    }
    return {
        "ok": True,
        "mode": "approach_target",
        "executed": any(bool(p.get("executed")) for p in phases),
        "stop_reason": stop_reason,
        "stopped_early_by_brake": any(bool(p.get("stopped_early_by_brake")) for p in phases),
        "brake_reason": (last_res or {}).get("brake_reason"),
        "target_base_before_m": [round(tx, 4), round(ty, 4), round(tz, 4)],
        "estimated_target_after_base_m": est_after,
        "actual_odom_delta": {"dx_m": round(tot_dx, 3), "dy_m": round(tot_dy, 3), "dyaw_deg": round(tot_dyaw, 1)},
        "phases": phases,
        **corridors,
        "note": (
            f"闭环贴近停靠完成（{stop_reason}）：实测位移 dx={tot_dx:+.3f}m, dy={tot_dy:+.3f}m；"
            f"预计目标现位于 {est_after}m，前方安全净空 {corridors.get('corridor_front_m')}m。"
            "请调用 x2_ik_locate_target(camera='rgbd_rgb') 复测精确表面点后进入双手 ready_pick 与 pre_grasp。"
        ),
    }


def run_primitive(
    cfg: dict,
    vx: float,
    vy: float,
    wz: float,
    duration_s: float,
    dry_run: bool = False,
) -> dict:
    """Legacy velocity+duration primitive hardened with 360-deg AEB, continuous deceleration,
    0.45 m hard front standoff, and zero glitch-skip delay."""
    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    caps = cc.get_json("/v1/capabilities")
    lim = _limits_from_cfg(cfg)
    max_dur = float(cfg["defaults"].get("max_duration_s", 8.0))
    dur = max(0.1, min(max_dur, float(duration_s)))

    st0 = _read_bev_and_odom(cc)
    if dry_run:
        _, _, _, pre_brake = evaluate_omni_aeb(
            st0,
            vx,
            vy,
            wz,
            min_front_m=lim["min_front_m"],
            min_rear_m=lim["min_rear_m"],
            min_side_m=lim["min_side_m"],
            turn_prox_m=lim["turn_prox_m"],
            turn_max_wz=lim["turn_max_wz"],
            slow_zone_m=lim["slow_zone_m"],
            speed_margin_s=lim["speed_margin_s"],
        )
        return {
            "ok": True,
            "executed": False,
            "dry_run": True,
            "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": lim["ttl_ms"], "duration_s": dur},
            "runtime_read_only": caps.get("runtime_read_only"),
            "min_front_obstacle_m": lim["min_front_m"],
            "would_block_forward": pre_brake is not None,
            "brake_reason": pre_brake,
            **_corridor_summary(st0),
        }

    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")

    mc_before, _, switched = _ensure_stand_ready(cc, timeout_s=9.5)
    if switched:
        time.sleep(0.35)

    st0 = _read_bev_and_odom(cc)
    _, _, _, pre_brake = evaluate_omni_aeb(
        st0,
        min(vx, 0.08) if vx > 0.0 else vx,
        vy,
        wz,
        min_front_m=lim["min_front_m"],
        min_rear_m=lim["min_rear_m"],
        min_side_m=lim["min_side_m"],
        turn_prox_m=lim["turn_prox_m"],
        turn_max_wz=lim["turn_max_wz"],
        slow_zone_m=lim["slow_zone_m"],
        speed_margin_s=lim["speed_margin_s"],
    )
    if pre_brake is not None:
        return {
            "ok": True,
            "executed": False,
            "stopped_early_by_brake": True,
            "brake_reason": pre_brake,
            "mc_action_before": mc_before,
            "mc_action_after": mc_before,
            "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": lim["ttl_ms"]},
            **_corridor_summary(st0),
            "note": f"前方/周向障碍已进入硬安全净空（{pre_brake}），已阻止碰撞移动。",
        }

    t0 = time.monotonic()
    last_gen = None
    ticks = 0
    stopped_by_brake = False
    brake_reason = None
    try:
        while time.monotonic() - t0 < dur:
            st_now = _read_bev_and_odom(cc)
            safe_vx, safe_vy, safe_wz, reason_now = evaluate_omni_aeb(
                st_now,
                vx,
                vy,
                wz,
                min_front_m=lim["min_front_m"],
                min_rear_m=lim["min_rear_m"],
                min_side_m=lim["min_side_m"],
                turn_prox_m=lim["turn_prox_m"],
                turn_max_wz=lim["turn_max_wz"],
                slow_zone_m=lim["slow_zone_m"],
                speed_margin_s=lim["speed_margin_s"],
            )
            if reason_now is not None:
                stopped_by_brake = True
                brake_reason = reason_now
                break

            res = cc.post_json(
                "/v1/skills/locomotion",
                {
                    "request_id": f"loc_{uuid.uuid4().hex[:10]}",
                    "vx_m_s": round(safe_vx, 4),
                    "vy_m_s": round(safe_vy, 4),
                    "wz_rad_s": round(safe_wz, 4),
                    "ttl_ms": lim["ttl_ms"],
                },
            )
            last_gen = res.get("generation")
            ticks += 1
            if res.get("aeb_braked"):
                stopped_by_brake = True
                brake_reason = str(res.get("aeb_reason") or "control_core_aeb_brake")
                break
            time.sleep(lim["renew"])
    finally:
        _send_zero_brake(cc, lim["ttl_ms"])

    elapsed = round(time.monotonic() - t0, 3)
    mc_after = _wait_standstill_settled(cc, min_wait_s=0.55, max_wait_s=2.20)
    st_end = _read_bev_and_odom(cc)
    return {
        "ok": True,
        "executed": ticks > 0,
        "stopped_early_by_brake": stopped_by_brake,
        "brake_reason": brake_reason,
        "generation": last_gen,
        "ticks": ticks,
        "elapsed_s": elapsed,
        "mc_action_before": mc_before,
        "mc_action_after": mc_after,
        "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": lim["ttl_ms"]},
        **_corridor_summary(st_end),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-locomotion/config/locomotion.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--mode", choices=["velocity", "move_relative", "approach_target"], default="velocity")
    # velocity mode args
    ap.add_argument("--vx", type=float, default=0.0)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--duration-s", type=float, default=1.0)
    # move_relative args
    ap.add_argument("--dx-m", type=float, default=0.0)
    ap.add_argument("--dy-m", type=float, default=0.0)
    ap.add_argument("--dyaw-deg", type=float, default=0.0)
    ap.add_argument("--min-clearance-m", type=float, default=None)
    ap.add_argument("--max-time-s", type=float, default=None)
    # approach_target args
    ap.add_argument("--target-base", nargs=3, type=float, default=None)
    ap.add_argument("--standoff-x-m", type=float, default=0.46)
    ap.add_argument("--align-y-m", type=float, default=0.0)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    cfg = load_yaml_config(args.config)
    if args.control_core_url:
        cfg["control_core"]["base_url"] = args.control_core_url
    try:
        if args.mode == "move_relative":
            res = run_move_relative(
                cfg,
                dx_m=args.dx_m,
                dy_m=args.dy_m,
                dyaw_deg=args.dyaw_deg,
                min_clearance_m=args.min_clearance_m,
                max_time_s=args.max_time_s,
                dry_run=args.dry_run,
            )
        elif args.mode == "approach_target":
            if args.target_base is None:
                raise ValueError("target_base [x,y,z] is required for mode=approach_target")
            res = run_approach_target(
                cfg,
                target_base_m=args.target_base,
                standoff_x_m=args.standoff_x_m,
                align_y_m=args.align_y_m,
                min_clearance_m=args.min_clearance_m,
                dry_run=args.dry_run,
            )
        else:
            res = run_primitive(cfg, args.vx, args.vy, args.wz, args.duration_s, args.dry_run)
        print(json.dumps(res, ensure_ascii=False))
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

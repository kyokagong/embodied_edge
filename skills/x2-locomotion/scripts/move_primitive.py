#!/usr/bin/env python3
"""Execute a bounded flat-ground locomotion primitive on Lingxi X2 via control-core.
Verifies real hardware mc.action_desc is in a locomotion-capable mode (STAND_DEFAULT / RL_LOCOMOTION)
before publishing velocity; never silently succeeds while stuck in UPPERBODY_REMOTE_SPLIT.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
import uuid
import numpy as np

IK_SCRIPTS = Path(__file__).resolve().parents[2] / "x2-ik-manipulation/scripts"
sys.path.insert(0, str(IK_SCRIPTS))
from common import ControlCoreHttp, load_yaml_config


def _front_obstacle_min_m(cc: ControlCoreHttp) -> float | None:
    """Measure closest obstacle ahead of torso using chest 3D LiDAR (base_link-aligned)."""
    try:
        lobs = cc.get_json("/v1/x2/lidar/obstacles_3d")
        raw_mm = lobs.get("points_mm") or []
        if lobs.get("stale") or len(raw_mm) < 9:
            return None
        pts = np.asarray(raw_mm, dtype=np.float64).reshape(-1, 3) / 1000.0
        # Front corridor: ahead of chest bezel (x>=0.16), torso width (|y|<=0.28), above floor & below head
        front = pts[
            (pts[:, 0] >= 0.16)
            & (pts[:, 0] <= 2.50)
            & (np.abs(pts[:, 1]) <= 0.28)
            & (pts[:, 2] >= -0.25)
            & (pts[:, 2] <= 0.65)
        ]
        if front.shape[0] < 3:
            return None
        return float(np.percentile(front[:, 0], 5))
    except Exception:
        return None


def _read_bev_brake_status(cc: ControlCoreHttp) -> tuple[float | None, float | None, float | None, bool]:
    """Read unified base_link front safety corridor distances from /v1/x2/lidar/bev in a single local call.
    Returns (fused_corridor_m, lidar_corridor_base_m, floor_rgbd_corridor_m, floor_dropoff).
    All distances are in `base_link` (pelvis) meters so LiDAR and downward RGB-D align identically.
    """
    try:
        bev = cc.get_json("/v1/x2/lidar/bev")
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
        lidar_m = None
        if not lidar_stale:
            raw_lid = bev.get("lidar_corridor_front_m")
            if raw_lid is not None:
                lidar_m = float(raw_lid)
            else:
                # Fallback to /v1/x2/lidar/obstacles_3d (+0.1026 m lidar->base_link offset)
                l3d = _front_obstacle_min_m(cc)
                if l3d is not None:
                    lidar_m = round(l3d + 0.1026, 3)

        cands = [v for v in (lidar_m, floor_m) if v is not None]
        fused = min(cands) if cands else None
        return fused, lidar_m, floor_m, dropoff
    except Exception:
        l3d = _front_obstacle_min_m(cc)
        lid = round(l3d + 0.1026, 3) if l3d is not None else None
        return lid, lid, None, False


def _wait_standstill_settled(cc: ControlCoreHttp, min_wait_s: float = 0.50, max_wait_s: float = 1.40) -> str:
    """Wait after sending zero velocity until X2 finishes its braking footstep and settles into STAND_DEFAULT."""
    t_stop = time.monotonic()
    mc_desc = "unknown"
    while True:
        elapsed = time.monotonic() - t_stop
        try:
            tel = cc.get_json("/v1/x2/telemetry")
            mc_desc = str((tel.get("mc") or {}).get("action_desc") or "unknown")
        except Exception:
            pass
        if elapsed >= min_wait_s and mc_desc == "STAND_DEFAULT":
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

    # Request clean stand mode transition once (avoid resetting an in-progress stopping_to_stand timer)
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
        stop_st = str(rt.get("stop_state") or "")
        if rt_state == "fault_blocked" or stop_st == "stop_failed":
            break
    rt_err = (tel.get("runtime") or {}).get("stop_error") or (tel.get("runtime") or {}).get("error") or last_err
    raise RuntimeError(
        f"mc_mode_switch_failed:mc_action={mc_desc},runtime_state={rt_state},detail={rt_err}"
    )


def run_primitive(
    cfg: dict,
    vx: float,
    vy: float,
    wz: float,
    duration_s: float,
    dry_run: bool = False,
) -> dict:
    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    caps = cc.get_json("/v1/capabilities")
    max_dur = float(cfg["defaults"].get("max_duration_s", 8.0))
    dur = max(0.1, min(max_dur, float(duration_s)))
    ttl_ms = int(cfg["defaults"].get("ttl_ms", 300))

    min_front_limit = float(cfg["defaults"].get("min_front_obstacle_m", 0.54))
    min_floor_limit = float(cfg["defaults"].get("min_floor_obstacle_m", 0.54))
    slow_zone_m = float(cfg["defaults"].get("slow_zone_m", 0.74))
    slow_max_vx = float(cfg["defaults"].get("slow_max_vx_m_s", 0.22))

    if dry_run:
        front_obs_before, lidar_m, floor_m, dropoff = _read_bev_brake_status(cc)
        would_block = bool(
            vx > 0.0
            and (
                dropoff
                or (lidar_m is not None and lidar_m < min_front_limit)
                or (floor_m is not None and floor_m < min_floor_limit)
            )
        )
        return {
            "ok": True,
            "executed": False,
            "dry_run": True,
            "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": ttl_ms, "duration_s": dur},
            "runtime_read_only": caps.get("runtime_read_only"),
            "front_obstacle_min_m": round(front_obs_before, 3) if front_obs_before is not None else None,
            "lidar_corridor_front_m": round(lidar_m, 3) if lidar_m is not None else None,
            "floor_rgbd_front_m": round(floor_m, 3) if floor_m is not None else None,
            "floor_dropoff": dropoff,
            "min_front_obstacle_m": min_front_limit,
            "min_floor_obstacle_m": min_floor_limit,
            "would_block_forward": would_block,
        }

    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")

    # CRITICAL: Switch to STAND_DEFAULT (lowering raised arms out of chest LiDAR FOV) BEFORE measuring
    # front obstacles so `ready_pick` forearms are never misclassified as a front wall!
    mc_before, rt_before, switched_to_stand = _ensure_stand_ready(cc, timeout_s=9.5)
    if switched_to_stand:
        time.sleep(0.35)

    def _check_forward_brake(fused_m: float | None, lid_m: float | None, fl_m: float | None, drop: bool) -> str | None:
        if vx <= 0.0:
            return None
        if drop:
            return "rgbd_floor_dropoff"
        if lid_m is not None and lid_m < min_front_limit:
            return f"lidar_corridor_base_m={lid_m:.3f}<{min_front_limit:.2f}"
        if fl_m is not None and fl_m < min_floor_limit:
            return f"floor_rgbd_front_m={fl_m:.3f}<{min_floor_limit:.2f}"
        if fused_m is not None and fused_m < min(min_front_limit, min_floor_limit):
            return f"corridor_front_m={fused_m:.3f}"
        return None

    front_obs_before, lidar_before, floor_before, dropoff_before = _read_bev_brake_status(cc)
    pre_brake = _check_forward_brake(front_obs_before, lidar_before, floor_before, dropoff_before)
    if pre_brake is not None:
        # Already within AEB safety standoff — refuse forward push cleanly without touching the object,
        # while informing the agent it can either attempt grasp directly or back up / strafe / turn.
        return {
            "ok": True,
            "executed": False,
            "stopped_early_by_brake": True,
            "brake_reason": pre_brake,
            "mc_action_before": mc_before,
            "mc_action_after": mc_before,
            "front_obstacle_min_m": round(front_obs_before, 3) if front_obs_before is not None else None,
            "lidar_corridor_front_m": round(lidar_before, 3) if lidar_before is not None else None,
            "floor_rgbd_front_m": round(floor_before, 3) if floor_before is not None else None,
            "floor_dropoff": dropoff_before,
            "note": (
                "前方障碍已进入安全刹车距离（保留夹爪抓取净空、防止碰触物体），已阻止继续前进；"
                "可直接复测定位尝试抓取，或通过后退(vx<0)/侧移(vy)/转向(wz)调整站位。"
            ),
            "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": ttl_ms},
        }

    # 20 Hz (50ms) active brake & renew loop for crisp automotive-style stopping before boxes/tables
    renew = float(cfg["defaults"].get("renew_interval_s", 0.05))
    t0 = time.monotonic()
    last_gen = None
    ticks = 0
    stopped_by_brake = False
    brake_reason = None
    front_obs_after = front_obs_before
    lidar_after = lidar_before
    floor_after = floor_before
    try:
        while time.monotonic() - t0 < dur:
            cmd_vx = vx
            if vx > 0.0:
                fused_now, lidar_now, floor_now, dropoff_now = _read_bev_brake_status(cc)
                if fused_now is not None:
                    front_obs_after = fused_now
                if lidar_now is not None:
                    lidar_after = lidar_now
                if floor_now is not None:
                    floor_after = floor_now
                reason_now = _check_forward_brake(fused_now, lidar_now, floor_now, dropoff_now)
                if reason_now is not None:
                    stopped_by_brake = True
                    brake_reason = reason_now
                    break
                # Smooth approach deceleration inside slow_zone_m so stop-step inertia stays tiny
                if fused_now is not None and fused_now < slow_zone_m and cmd_vx > slow_max_vx:
                    cmd_vx = slow_max_vx

            res = cc.post_json(
                "/v1/skills/locomotion",
                {
                    "request_id": f"loc_{uuid.uuid4().hex[:10]}",
                    "vx_m_s": cmd_vx,
                    "vy_m_s": vy,
                    "wz_rad_s": wz,
                    "ttl_ms": ttl_ms,
                },
            )
            last_gen = res.get("generation")
            ticks += 1
            if res.get("aeb_braked"):
                stopped_by_brake = True
                brake_reason = str(res.get("aeb_reason") or "control_core_aeb_brake")
                break
            time.sleep(renew)
    finally:
        # Active braking: send two zero-velocity brake packets 50ms apart to kill forward momentum immediately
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

    elapsed = round(time.monotonic() - t0, 3)
    # Wait until bipedal stopping-step inertia finishes and MC settles in STAND_DEFAULT
    mc_after = _wait_standstill_settled(cc, min_wait_s=0.50, max_wait_s=1.40)
    settled_fused, settled_lidar, settled_floor, settled_drop = _read_bev_brake_status(cc)
    if settled_fused is not None:
        front_obs_after = settled_fused
    if settled_lidar is not None:
        lidar_after = settled_lidar
    if settled_floor is not None:
        floor_after = settled_floor

    out = {
        "ok": True,
        "executed": ticks > 0,
        "stopped_early_by_brake": stopped_by_brake,
        "brake_reason": brake_reason,
        "generation": last_gen,
        "ticks": ticks,
        "elapsed_s": elapsed,
        "mc_action_before": mc_before,
        "mc_action_after": mc_after,
        "front_obstacle_min_m": round(front_obs_after, 3) if front_obs_after is not None else None,
        "lidar_corridor_front_m": round(lidar_after, 3) if lidar_after is not None else None,
        "floor_rgbd_front_m": round(floor_after, 3) if floor_after is not None else None,
        "floor_dropoff": settled_drop,
        "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": ttl_ms},
    }
    if stopped_by_brake:
        out["note"] = (
            "行进中检测到前方障碍，已自动刹车并停稳（保留安全抓取净空，未碰触物体）；"
            "可复测目标定位尝试抓取，或自主后退/侧移/转向调整站位。"
        )
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-locomotion/config/locomotion.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--vx", type=float, default=0.0)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--duration-s", type=float, default=1.0)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    cfg = load_yaml_config(args.config)
    if args.control_core_url:
        cfg["control_core"]["base_url"] = args.control_core_url
    try:
        print(json.dumps(run_primitive(cfg, args.vx, args.vy, args.wz, args.duration_s, args.dry_run), ensure_ascii=False))
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

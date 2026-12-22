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


def _is_locomotion_mc_ready(tel: dict) -> tuple[bool, str, str]:
    mc_desc = str((tel.get("mc") or {}).get("action_desc") or "unknown")
    rt_state = str((tel.get("runtime") or {}).get("state") or "unknown")
    ok_mc = (
        mc_desc in ("STAND_DEFAULT", "LOCOMOTION_DEFAULT", "LOCOMOTION_STEP")
        or mc_desc.startswith("RL_LOCOMOTION")
    )
    ok_rt = rt_state in ("idle_stand", "locomotion")
    return (ok_mc and ok_rt), mc_desc, rt_state


def _ensure_stand_ready(cc: ControlCoreHttp, timeout_s: float = 9.5) -> tuple[str, str]:
    tel = cc.get_json("/v1/x2/telemetry")
    ready, mc_desc, rt_state = _is_locomotion_mc_ready(tel)
    if ready:
        return mc_desc, rt_state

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
            return mc_desc, rt_state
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

    min_front_limit = float(cfg["defaults"].get("min_front_obstacle_m", 0.35))
    front_obs_before = _front_obstacle_min_m(cc)

    if dry_run:
        return {
            "ok": True,
            "executed": False,
            "dry_run": True,
            "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": ttl_ms, "duration_s": dur},
            "runtime_read_only": caps.get("runtime_read_only"),
            "front_obstacle_min_m": round(front_obs_before, 3) if front_obs_before is not None else None,
            "min_front_obstacle_m": min_front_limit,
            "would_block_forward": bool(vx > 0.0 and front_obs_before is not None and front_obs_before < min_front_limit),
        }

    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")

    if vx > 0.0 and front_obs_before is not None and front_obs_before < min_front_limit:
        raise RuntimeError(
            f"forward_obstacle_too_close:front_obstacle_min_m={front_obs_before:.3f},limit_m={min_front_limit:.2f}"
        )

    mc_before, rt_before = _ensure_stand_ready(cc, timeout_s=9.5)

    renew = float(cfg["defaults"].get("renew_interval_s", 0.12))
    t0 = time.monotonic()
    last_gen = None
    ticks = 0
    stopped_by_obstacle = False
    front_obs_after = front_obs_before
    try:
        while time.monotonic() - t0 < dur:
            if vx > 0.0 and ticks > 0:
                fmin = _front_obstacle_min_m(cc)
                if fmin is not None:
                    front_obs_after = fmin
                    if fmin < min_front_limit:
                        stopped_by_obstacle = True
                        break
            res = cc.post_json(
                "/v1/skills/locomotion",
                {
                    "request_id": f"loc_{uuid.uuid4().hex[:10]}",
                    "vx_m_s": vx,
                    "vy_m_s": vy,
                    "wz_rad_s": wz,
                    "ttl_ms": ttl_ms,
                },
            )
            last_gen = res.get("generation")
            ticks += 1
            time.sleep(renew)
    finally:
        # Always send zero velocity on completion or error
        try:
            cc.post_json(
                "/v1/skills/locomotion",
                {
                    "request_id": f"loc_stop_{uuid.uuid4().hex[:8]}",
                    "vx_m_s": 0.0,
                    "vy_m_s": 0.0,
                    "wz_rad_s": 0.0,
                    "ttl_ms": ttl_ms,
                },
            )
        except Exception:
            pass

    elapsed = round(time.monotonic() - t0, 3)
    tel_after = cc.get_json("/v1/x2/telemetry")
    mc_after = str((tel_after.get("mc") or {}).get("action_desc") or "unknown")
    if front_obs_after is None:
        front_obs_after = _front_obstacle_min_m(cc)
    if stopped_by_obstacle:
        raise RuntimeError(
            f"forward_obstacle_too_close_mid_walk:front_obstacle_min_m={front_obs_after:.3f},limit_m={min_front_limit:.2f},elapsed_s={elapsed}"
        )
    return {
        "ok": True,
        "executed": True,
        "generation": last_gen,
        "ticks": ticks,
        "elapsed_s": elapsed,
        "mc_action_before": mc_before,
        "mc_action_after": mc_after,
        "front_obstacle_min_m": round(front_obs_after, 3) if front_obs_after is not None else None,
        "requested": {"vx_m_s": vx, "vy_m_s": vy, "wz_rad_s": wz, "ttl_ms": ttl_ms},
    }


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

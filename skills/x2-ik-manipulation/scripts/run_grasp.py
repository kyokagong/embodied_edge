#!/usr/bin/env python3
"""Unified CLI entrypoint for x2-ik-manipulation (grasp / place / reach / gesture),
with live RGB-D + 3D LiDAR obstacle avoidance, eye-in-hand wrist D405 fine alignment,
and real-time joint-feedback gravity-sag closed-loop compensation.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import numpy as np

from common import (
    ControlCoreHttp,
    READY_PICK_ARM_POSE,
    STOW_ARM_POSE,
    WAIST_JOINT_NAMES,
    append_probe_jsonl,
    clamp_q14_to_urdf,
    extract_waist_q_map,
    load_yaml_config,
)
from execute_control import (
    execute_sequence,
    extract_current_arm_cmd,
    extract_current_arm_pos,
    is_upper_body_active,
)
from ik_solver import (
    X2ArmIKSolver,
    apply_continuous_gravity_ff,
    build_claw_hold_sequence,
    build_close_and_lift_sequence,
    build_gravity_trim_sequence,
    build_lift_only_sequence,
    build_sequence_from_waypoints,
    plan_gesture_sequence,
    plan_grasp_sequence,
    plan_place_sequence,
    plan_pre_to_grasp_refined,
    plan_reach_sequence,
)
from obstacle_map import CollisionBlockedError, GraspContactAllowance, ObstacleMap
from vision_locate import locate_target
from wrist_servo import estimate_wrist_alignment


def _emit_grasp_probe(cfg: dict, record: dict) -> str | None:
    diag_cfg = cfg.get("diagnostics") or {}
    if diag_cfg.get("probe_enabled") is False:
        return None
    fname = str(diag_cfg.get("grasp_probe_file") or "x2_grasp_probe.jsonl")
    return append_probe_jsonl(fname, record)


def _read_latest_probe_context() -> dict:
    """Read latest valid head (`x2_locate_probe.jsonl`) and wrist (`x2_wrist_measure_probe.jsonl`)
    target 3D coordinates + 3D space hints so every `close_lift` probe records the full sensor error chain."""
    from common import probe_log_dir

    pdir = probe_log_dir()
    ctx: dict = {
        "head_pt": None,
        "wrist_pt": None,
        "head_z_band": None,
        "head_support_z": None,
    }
    try:
        hp = pdir / "x2_locate_probe.jsonl"
        if hp.is_file():
            for line in reversed(hp.read_text(encoding="utf-8", errors="ignore").splitlines()[-40:]):
                if not line.strip():
                    continue
                obj = json.loads(line)
                pt = obj.get("result_point_base_m") or obj.get("point_base_m")
                if obj.get("ok") and isinstance(pt, list) and len(pt) == 3:
                    ctx["head_pt"] = [round(float(v), 4) for v in pt]
                    s3d = obj.get("object_3d_space")
                    if isinstance(s3d, dict) and s3d.get("ok"):
                        if s3d.get("support_surface_z_m") is not None:
                            ctx["head_support_z"] = float(s3d["support_surface_z_m"])
                        zb = (s3d.get("grasp_hints") or {}).get("side_grasp_z_band_m")
                        if isinstance(zb, list) and len(zb) == 2:
                            ctx["head_z_band"] = [float(zb[0]), float(zb[1])]
                    break
    except Exception:
        pass
    try:
        wp = pdir / "x2_wrist_measure_probe.jsonl"
        if wp.is_file():
            for line in reversed(wp.read_text(encoding="utf-8", errors="ignore").splitlines()[-40:]):
                if not line.strip():
                    continue
                obj = json.loads(line)
                pt = obj.get("target_base_m")
                if obj.get("ok") and isinstance(pt, list) and len(pt) == 3:
                    ctx["wrist_pt"] = [round(float(v), 4) for v in pt]
                    break
    except Exception:
        pass
    return ctx


def _z_vs_band_mm(z_m: float, z_band: list[float] | None) -> float | None:
    if not (isinstance(z_band, list) and len(z_band) == 2):
        return None
    lo, hi = float(z_band[0]), float(z_band[1])
    if z_m < lo:
        return round((z_m - lo) * 1000.0, 1)
    if z_m > hi:
        return round((z_m - hi) * 1000.0, 1)
    return 0.0


def _pt_dist_mm(a: list[float] | None, b: list[float] | None) -> float | None:
    if not (isinstance(a, list) and isinstance(b, list) and len(a) == 3 and len(b) == 3):
        return None
    d = np.asarray(a, dtype=np.float64) - np.asarray(b, dtype=np.float64)
    return round(float(np.linalg.norm(d)) * 1000.0, 1)


def _run_gravity_trim_loop(
    cfg: dict,
    cc: ControlCoreHttp,
    arm: str,
    q_desired: list[float] | np.ndarray,
    q_cmd_init: list[float] | np.ndarray,
    p_target_base: list[float] | np.ndarray,
    claw_val: float | None,
    obs: ObstacleMap | None,
    contact_allowance: GraspContactAllowance | None = None,
    waist_q: dict[str, float] | None = None,
) -> tuple[np.ndarray, dict]:
    """Iteratively cancel steady-state joint PD gravity sag before closing claw or finishing reach."""
    gc = cfg.get("gravity_compensation") or {}
    if not gc.get("enabled", True):
        return np.asarray(q_cmd_init, dtype=np.float64), {"enabled": False, "iters": 0}

    max_iters = max(0, int(gc.get("max_iters", 2)))
    settle_s = float(gc.get("settle_wait_s", 0.25))
    q_cmd = np.asarray(q_cmd_init, dtype=np.float64).copy()
    history: list[dict] = []

    for it in range(max_iters):
        if settle_s > 0:
            time.sleep(settle_s)
        tel_now = cc.get_json("/v1/x2/telemetry")
        q_fb = extract_current_arm_pos(tel_now)
        wq_now = extract_waist_q_map(tel_now)
        trim = build_gravity_trim_sequence(
            cfg,
            arm,
            q_fb,
            q_desired,
            q_cmd,
            p_target_base,
            claw_val,
            obstacle_map=obs,
            contact_allowance=contact_allowance,
            waist_q=wq_now,
        )
        step_info = {
            "iter": it + 1,
            "tcp_err_before_m": trim["tcp_err_m"],
            "tcp_actual_before_m": trim["tcp_actual_m"],
            "needed": trim["needed"],
        }
        if not trim["needed"] or trim["sequence_request"] is None:
            if trim.get("blocked_by_collision"):
                step_info["blocked_by_collision"] = True
            history.append(step_info)
            break
        step_info["max_joint_sag_rad"] = trim.get("max_joint_sag_rad")
        execute_sequence(cfg, seq_req=trim["sequence_request"], arm=arm, dry_run=False)
        q_cmd = np.asarray(trim["q_cmd_new"], dtype=np.float64)
        history.append(step_info)

    # Final readback after last trim
    if history and history[-1].get("needed"):
        if settle_s > 0:
            time.sleep(settle_s)
        tel_fin = cc.get_json("/v1/x2/telemetry")
        q_fb_fin = extract_current_arm_pos(tel_fin)
        solver = X2ArmIKSolver(cfg, waist_q=extract_waist_q_map(tel_fin))
        p_fin = solver.fk_tcp(arm, np.asarray(q_fb_fin, dtype=np.float64))[:3, 3]
        final_err_m = round(float(np.linalg.norm(np.asarray(p_target_base, dtype=np.float64) - p_fin)), 4)
        final_tcp_m = [round(float(x), 4) for x in p_fin]
    else:
        final_err_m = history[-1]["tcp_err_before_m"] if history else None
        final_tcp_m = history[-1]["tcp_actual_before_m"] if history else None

    return q_cmd, {
        "enabled": True,
        "iters_applied": sum(1 for h in history if h.get("needed")),
        "initial_tcp_err_m": history[0]["tcp_err_before_m"] if history else None,
        "final_tcp_err_m": final_err_m,
        "final_tcp_actual_m": final_tcp_m,
        "history": history,
    }


def _read_live_tcp_m(cfg: dict, cc: ControlCoreHttp, arm: str) -> list[float] | None:
    try:
        tel = cc.get_json("/v1/x2/telemetry")
        q_fb = extract_current_arm_pos(tel)
        p = X2ArmIKSolver(cfg, waist_q=extract_waist_q_map(tel)).fk_tcp(arm, np.asarray(q_fb, dtype=np.float64))[:3, 3]
        return [round(float(x), 4) for x in p]
    except Exception:
        return None


def _ensure_bimanual_ready_pick(
    cfg: dict,
    cc: ControlCoreHttp,
    tel: dict,
    q_curr: list[float],
    waist_q: dict[str, float],
    max_vel: float | None = None,
) -> tuple[bool, dict, list[float], dict[str, float]]:
    """Ensure BOTH arms are cleanly raised into waist-level `READY_PICK_ARM_POSE` above the tabletop
    before planning/executing a grasp.

    Why:
      - During walking (Stage-1) and unobstructed head locating (Stage-2), arms stay hanging down
        in STAND_DEFAULT so they do not occlude chest LiDAR or head RGB-D.
      - Before extending any grasping arm (`pre_grasp` / `full`), lifting BOTH arms first into
        `READY_PICK_ARM_POSE` (elbows tucked at waist sides, both wrists at z≈0.30m above tabletop)
        prevents IK singularity / table-lip trapping on both the active arm AND the observer arm.
      - If one arm is already raised in `upper_body_active`, its live gravity-compensated command
        (`q_cmd_live`) is strictly preserved while only the hanging arm lifts to `ready_pick`.
    """
    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    q_arr = np.asarray(q_curr, dtype=np.float64)
    z_left = float(solver.fk_tcp("left", q_arr)[2, 3])
    z_right = float(solver.fk_tcp("right", q_arr)[2, 3])
    upper_active = is_upper_body_active(tel)
    need_left = (not upper_active) or (z_left < 0.08)
    need_right = (not upper_active) or (z_right < 0.08)
    if not need_left and not need_right:
        return False, tel, q_curr, waist_q

    q_cmd_live = extract_current_arm_cmd(tel) if upper_active else None
    q_start = np.asarray(clamp_q14_to_urdf(q_cmd_live if q_cmd_live is not None else q_curr), dtype=np.float64)
    q_goal = q_start.copy()
    q_ready = np.asarray(clamp_q14_to_urdf(READY_PICK_ARM_POSE), dtype=np.float64)
    if need_left:
        q_goal[0:7] = q_ready[0:7]
    if need_right:
        q_goal[7:14] = q_ready[7:14]

    c_open = float(cfg["omnipicker_claw"]["open_value"])
    cl = c_open if need_left else None
    cr = c_open if need_right else None
    fps = float(cfg["trajectory"]["fps"])
    vel = float(max_vel if max_vel is not None else min(0.50, cfg["trajectory"]["default_max_vel_rad_s"]))
    seq_ready, _ = build_sequence_from_waypoints(
        [(q_start, cl, cr, 0.0), (q_goal, cl, cr, 0.65)],
        fps=fps,
        max_vel=vel,
    )
    exec_ready = execute_sequence(cfg, seq_req=seq_ready, arm="both", dry_run=False)
    if not exec_ready.get("ok"):
        raise RuntimeError(f"auto_bimanual_ready_pick_failed:{exec_ready.get('error')}")

    tel_new = cc.get_json("/v1/x2/telemetry")
    q_new = extract_current_arm_pos(tel_new)
    waist_new = extract_waist_q_map(tel_new)
    return True, tel_new, q_new, waist_new


def _execute_pre_grasp_only(
    cfg: dict,
    cc: ControlCoreHttp,
    arm: str,
    plan: dict,
    obs: ObstacleMap | None,
    q_fb_init: list[float] | None = None,
    q_cmd_live: list[float] | None = None,
) -> dict:
    """Stage 1 only: move open gripper to collision-free pre-grasp standoff and STOP for wrist visual alignment."""
    ph = plan["phases"]
    c_open = float(ph["c_open"])
    p_pre = np.asarray(ph["p_pre_grasp"], dtype=np.float64)
    p_grasp = np.asarray(ph["p_grasp"], dtype=np.float64)
    q_pre = np.asarray(ph["q_pre_grasp"], dtype=np.float64)

    seq_pre = ph["to_pre_grasp_seq"]
    q_cmd_after = q_pre
    ff_meta: dict = {"applied": False}
    if q_fb_init is not None and q_cmd_live is not None:
        seq_pre, q_cmd_after, ff_meta = apply_continuous_gravity_ff(cfg, seq_pre, arm, q_fb_init, q_cmd_live)

    exec_pre = execute_sequence(cfg, seq_req=seq_pre, arm=arm, dry_run=False, q_desired_ref=q_pre)
    _, grav_res = _run_gravity_trim_loop(cfg, cc, arm, q_pre, q_cmd_after, p_pre, c_open, obs)
    grav_res["continuous_ff"] = ff_meta
    cur_tcp = _read_live_tcp_m(cfg, cc, arm) or grav_res.get("final_tcp_actual_m")
    delta_to_target = (
        [round(float(p_grasp[i] - cur_tcp[i]), 4) for i in range(3)]
        if cur_tcp is not None
        else None
    )
    return {
        "ok": bool(exec_pre.get("ok")),
        "executed": True,
        "stage": "pre_grasp",
        "arm": arm,
        "claw_open": True,
        "stayed_at_pre_grasp": True,
        "current_tcp_base_m": cur_tcp,
        "target_grasp_base_m": [round(float(x), 4) for x in p_grasp],
        "delta_to_target_m": delta_to_target,
        "claw_feedback": exec_pre.get("claw_feedback"),
        "gravity_trim": grav_res,
        "wrist_check_url": f"/v1/x2/vision/wrist_{arm}_rgb/frame.jpg",
        "next_step_hint": (
            f"已停在粗入场观测位(张爪)。请结合下一轮自动附带的【俯视工作区2.0x特写 rgbd_rgb_zoom*(看水平前后±X与左右±Y)】与【wrist_{arm}_rgb 真实黑色双指(看高度±Z与两指包络)】，"
            "直接用 x2_arm_reach_pose(delta_base=[dx,dy,dz], claw=1.0) 做渐进闭环微调；"
            "双视角确认两根张开的手指已从两侧包住目标物体后，调用 x2_ik_run_grasp(stage='close_lift', arm=...) 原地闭合校验并抬起！"
        ),
    }


def _execute_close_and_verify_lift(
    cfg: dict,
    cc: ControlCoreHttp,
    arm: str,
    obs: ObstacleMap | None,
    max_vel: float,
    dry_run: bool,
) -> dict:
    """Close claw AT CURRENT wrist-aligned TCP pose, verify grasp_detected via settled claw feedback,
    and ONLY lift if actually grasping (on empty grasp: reopen and STAY near target instead of lifting blindly!).
    """
    if dry_run:
        return {"ok": True, "executed": False, "dry_run": True, "stage": "close_lift", "arm": arm}

    c_open = float(cfg["omnipicker_claw"]["open_value"])
    c_close = float(cfg["omnipicker_claw"]["close_value"])
    min_closure = float((cfg.get("omnipicker_claw") or {}).get("grasp_success_min_closure", 0.05))
    lift_h = float(cfg["trajectory"].get("lift_height_m", 0.08))

    tel_now = cc.get_json("/v1/x2/telemetry")
    q_cur = extract_current_arm_pos(tel_now)
    wq_now = extract_waist_q_map(tel_now)
    q_hold_cmd = extract_current_arm_cmd(tel_now) or q_cur
    tcp_at_close = [
        round(float(x), 4)
        for x in X2ArmIKSolver(cfg, waist_q=wq_now).fk_tcp(arm, np.asarray(q_cur, dtype=np.float64))[:3, 3]
    ]

    # 1) Close claw in place while preserving live gravity-holding command q_hold_cmd (ZERO downward dip while closing!)
    seq_close = build_claw_hold_sequence(cfg, arm, q_hold_cmd, c_close, hold_s=0.95)
    exec_close = execute_sequence(cfg, seq_req=seq_close, arm=arm, dry_run=False, q_desired_ref=q_cur)
    time.sleep(0.35)
    tel_after = cc.get_json("/v1/x2/telemetry")
    jmap = {j["name"]: j for j in tel_after.get("joints", [])}
    claw_fb = (jmap.get(f"{arm}_claw_joint") or {}).get("feedback")
    grasp_detected = bool(claw_fb is not None and float(claw_fb) > (c_close + min_closure))
    wq_after = extract_waist_q_map(tel_after)
    q_after_fb = extract_current_arm_pos(tel_after)
    tcp_closed_settled = [
        round(float(x), 4)
        for x in X2ArmIKSolver(cfg, waist_q=wq_after).fk_tcp(arm, np.asarray(q_after_fb, dtype=np.float64))[:3, 3]
    ]

    probe_ctx = _read_latest_probe_context()
    last_head_tgt = probe_ctx["head_pt"]
    last_wrist_tgt = probe_ctx["wrist_pt"]
    last_head_z_band = probe_ctx["head_z_band"]
    last_head_support_z = probe_ctx["head_support_z"]
    pre_close_z_vs_band_mm = _z_vs_band_mm(float(tcp_at_close[2]), last_head_z_band)
    pre_close_z_above_sup_mm = (
        round((float(tcp_at_close[2]) - float(last_head_support_z)) * 1000.0, 1)
        if last_head_support_z is not None
        else None
    )

    if not grasp_detected:
        # Empty grasp: reopen claw in place at q_hold_cmd and STAY right here so LLM can refine via wrist reticle!
        q_stay_fb = q_after_fb
        q_stay_cmd = extract_current_arm_cmd(tel_after) or q_hold_cmd
        seq_reopen = build_claw_hold_sequence(cfg, arm, q_stay_cmd, c_open, hold_s=0.55)
        execute_sequence(cfg, seq_req=seq_reopen, arm=arm, dry_run=False, q_desired_ref=q_stay_fb)
        cur_tcp = _read_live_tcp_m(cfg, cc, arm)
        probe_file = _emit_grasp_probe(
            cfg,
            {
                "schema": "embodied.x2.grasp_probe/v1",
                "mode": "grasp",
                "stage": "close_lift",
                "arm": arm,
                "ok": False,
                "executed": True,
                "grasp_detected": False,
                "claw_feedback": claw_fb,
                "claw_feedback_closed": claw_fb,
                "waist_q_rad": {k: round(float(wq_after.get(k, 0.0)), 4) for k in WAIST_JOINT_NAMES},
                "pre_close_tcp_base_m": tcp_at_close,
                "tcp_before_close_base_m": tcp_at_close,
                "tcp_at_closed_settle_base_m": tcp_closed_settled,
                "tcp_after_base_m": cur_tcp,
                "last_head_target_base_m": last_head_tgt,
                "last_wrist_target_base_m": last_wrist_tgt,
                "pre_close_vs_head_diff_mm": _pt_dist_mm(tcp_at_close, last_head_tgt),
                "pre_close_vs_wrist_diff_mm": _pt_dist_mm(tcp_at_close, last_wrist_tgt),
                "last_head_side_grasp_z_band_m": last_head_z_band,
                "pre_close_tcp_z_vs_z_band_mm": pre_close_z_vs_band_mm,
                "pre_close_tcp_z_above_support_mm": pre_close_z_above_sup_mm,
                "obstacle_map": obs.summary() if obs is not None else None,
            },
        )
        return {
            "ok": False,
            "executed": True,
            "stage": "close_lift",
            "arm": arm,
            "grasp_detected": False,
            "claw_feedback_closed": claw_fb,
            "stayed_near_target": True,
            "arm_retracted": False,
            "current_tcp_base_m": cur_tcp,
            "probe_log_file": probe_file,
            "wrist_check_url": f"/v1/x2/vision/wrist_{arm}_rgb/frame.jpg",
            "suggestion": (
                f"闭合检测为空抓（claw_feedback={claw_fb} <= {c_close + min_closure:.2f}），已原地重新张爪并停在原位（未抬高撤回！）。"
                f"请对照【俯视2.0x特写 rgbd_rgb_zoom*(看水平前后±X与左右±Y)】和【wrist_{arm}_rgb 真实黑色双指(看高度±Z与居中)】，判断偏差方向并用 x2_arm_reach_pose(delta_base=[dx,dy,dz], claw=1.0) 微调 2~5cm 后继续尝试 close_lift。"
            ),
        }

    # 2) Verified grasp -> smooth vertical lift (+lift_h) carrying live gravity feed-forward so bottle lifts straight up
    q_lifted_start = q_after_fb
    q_lifted_cmd = extract_current_arm_cmd(tel_after) or q_hold_cmd
    plan_lift = plan_reach_sequence(
        cfg,
        arm=arm,
        point_base=None,
        delta_base=[0.0, 0.0, lift_h],
        q14_current=q_lifted_start,
        claw_target=c_close,
        max_vel_override=min(max_vel, 0.35),
        obstacle_map=obs,
        waist_q=wq_after,
    )
    q_lift_des = plan_lift["sequence_request"]["frames"][-1]["arm_pos"]
    seq_lift_ff, _, _ = apply_continuous_gravity_ff(
        cfg, plan_lift["sequence_request"], arm, q_lifted_start, q_lifted_cmd
    )
    exec_lift = execute_sequence(cfg, seq_req=seq_lift_ff, arm=arm, dry_run=False, q_desired_ref=q_lift_des)
    cur_tcp = _read_live_tcp_m(cfg, cc, arm)
    probe_file = _emit_grasp_probe(
        cfg,
        {
            "schema": "embodied.x2.grasp_probe/v1",
            "mode": "grasp",
            "stage": "close_lift",
            "arm": arm,
            "ok": bool(exec_lift.get("ok")),
            "executed": True,
            "grasp_detected": True,
            "claw_feedback": claw_fb,
            "claw_feedback_closed": claw_fb,
            "claw_feedback_lifted": exec_lift.get("claw_feedback", claw_fb),
            "waist_q_rad": {k: round(float(wq_after.get(k, 0.0)), 4) for k in WAIST_JOINT_NAMES},
            "grasp_success_tcp_base_m": tcp_closed_settled,
            "pre_close_tcp_base_m": tcp_at_close,
            "tcp_before_close_base_m": tcp_at_close,
            "tcp_after_base_m": cur_tcp,
            "last_head_target_base_m": last_head_tgt,
            "last_wrist_target_base_m": last_wrist_tgt,
            "pre_close_vs_head_diff_mm": _pt_dist_mm(tcp_at_close, last_head_tgt),
            "pre_close_vs_wrist_diff_mm": _pt_dist_mm(tcp_at_close, last_wrist_tgt),
            "last_head_side_grasp_z_band_m": last_head_z_band,
            "pre_close_tcp_z_vs_z_band_mm": pre_close_z_vs_band_mm,
            "pre_close_tcp_z_above_support_mm": pre_close_z_above_sup_mm,
            "obstacle_map": obs.summary() if obs is not None else None,
        },
    )
    return {
        "ok": bool(exec_lift.get("ok")),
        "executed": True,
        "stage": "close_lift",
        "arm": arm,
        "grasp_detected": True,
        "claw_feedback": exec_lift.get("claw_feedback", claw_fb),
        "lifted_height_m": lift_h,
        "arm_retracted": False,
        "grasp_success_tcp_base_m": tcp_closed_settled,
        "current_tcp_base_m": cur_tcp,
        "probe_log_file": probe_file,
        "wrist_check_url": f"/v1/x2/vision/wrist_{arm}_rgb/frame.jpg",
    }


def _execute_closed_loop_grasp(
    cfg: dict,
    cc: ControlCoreHttp,
    arm: str,
    plan: dict,
    obs: ObstacleMap | None,
    target_desc: str | None,
) -> dict:
    """Execute grasp in 4 closed-loop stages:
    1) Collision-free transit to pre-grasp (claw open)
    2) Eye-in-hand wrist D405 visual fine alignment at pre-grasp
    3) Move pre-grasp -> grasp (claw open) + real-time gravity-sag closed-loop trim
    4) Close claw + verify grasp_detected BEFORE lifting (if empty grasp: reopen & stay near target!)
    """
    ph = plan["phases"]
    eff_vel = float(ph["effective_max_vel"])
    c_open = float(ph["c_open"])
    p_grasp = np.asarray(ph["p_grasp"], dtype=np.float64)
    q_grasp = np.asarray(ph["q_grasp"], dtype=np.float64)

    # Stage 1: Transit to pre-grasp
    exec_pre = execute_sequence(cfg, seq_req=ph["to_pre_grasp_seq"], arm=arm, dry_run=False)
    time.sleep(0.20)

    # Stage 2: Wrist D405 visual fine alignment at pre-grasp
    tel_pre = cc.get_json("/v1/x2/telemetry")
    ws_res = estimate_wrist_alignment(cfg, cc, arm, tel_pre, target_desc=target_desc)
    seq_pre_to_grasp = ph["pre_to_grasp_seq"]
    p_grasp_eff = p_grasp.copy()
    q_grasp_eff = q_grasp.copy()

    if ws_res.get("applied") and isinstance(ws_res.get("delta_base_m"), list):
        p_cand = p_grasp + np.asarray(ws_res["delta_base_m"], dtype=np.float64)
        q_start_pre = extract_current_arm_pos(tel_pre)
        refined = plan_pre_to_grasp_refined(
            cfg, arm, q_start_pre, p_cand, obs, eff_vel, c_open, waist_q=extract_waist_q_map(tel_pre)
        )
        if refined is not None:
            seq_pre_to_grasp, q_grasp_eff = refined
            p_grasp_eff = p_cand
            ws_res["replan_applied"] = True
            ws_res["refined_grasp_base_m"] = [round(float(x), 4) for x in p_grasp_eff]
        else:
            ws_res["replan_applied"] = False
            ws_res["replan_fallback"] = "collision_or_ik_limit"

    # Stage 3: Carry measured pre-grasp gravity sag feed-forward smoothly into pre_to_grasp so
    # the arm arrives close to p_grasp without dropping 8~10 cm and bouncing back up!
    q_pre_des = np.asarray(ph["q_pre_grasp"], dtype=np.float64)
    q_pre_fb = np.asarray(extract_current_arm_pos(tel_pre), dtype=np.float64)
    gc_cfg = cfg.get("gravity_compensation") or {}
    q_cmd_after_reach = q_grasp_eff.copy()
    if gc_cfg.get("enabled", True) and seq_pre_to_grasp.get("frames"):
        from common import clamp_q14_to_urdf

        sl = slice(0, 7) if arm == "left" else slice(7, 14)
        dq_ff = np.zeros(14, dtype=np.float64)
        dq_ff[sl] = np.clip(0.65 * (q_pre_des[sl] - q_pre_fb[sl]), -0.10, 0.10)
        n_fr = len(seq_pre_to_grasp["frames"])
        new_frames = []
        for idx, fr in enumerate(seq_pre_to_grasp["frames"]):
            alpha = float(idx) / max(1.0, float(n_fr - 1))
            q_mod = clamp_q14_to_urdf((np.asarray(fr["arm_pos"], dtype=np.float64) + alpha * dq_ff).tolist(), eps=0.015)
            fr_copy = dict(fr)
            fr_copy["arm_pos"] = [round(float(v), 5) for v in q_mod]
            new_frames.append(fr_copy)
        seq_pre_to_grasp = dict(seq_pre_to_grasp)
        seq_pre_to_grasp["frames"] = new_frames
        q_cmd_after_reach = np.asarray(new_frames[-1]["arm_pos"], dtype=np.float64)

    exec_reach = execute_sequence(cfg, seq_req=seq_pre_to_grasp, arm=arm, dry_run=False, q_desired_ref=q_grasp_eff)
    ca_cfg = cfg.get("collision_avoidance") or {}
    grasp_trim_acm = (
        GraspContactAllowance(
            target_point=p_grasp_eff,
            aperture_radius_m=float(ca_cfg.get("gripper_contact_aperture_m", 0.095)),
            z_surface_floor=obs.z_surface_m,
            floor_penetration_tol_m=float(ca_cfg.get("floor_penetration_tol_m", 0.015)),
            allow_mid_contact=True,
        )
        if obs is not None
        else None
    )
    q_cmd_trimmed, grav_res = _run_gravity_trim_loop(
        cfg, cc, arm, q_grasp_eff, q_cmd_after_reach, p_grasp_eff, c_open, obs, contact_allowance=grasp_trim_acm
    )

    # Stage 4: Close claw in place FIRST, verify grasp_detected via settled claw feedback,
    # and ONLY lift/retract if an object is actually held (prevents blind lift-retract on empty grasp!).
    c_close = float(ph["c_close"])
    min_closure = float((cfg.get("omnipicker_claw") or {}).get("grasp_success_min_closure", 0.05))
    seq_close_only = build_claw_hold_sequence(cfg, arm, q_cmd_trimmed, c_close, hold_s=0.95)
    exec_close = execute_sequence(cfg, seq_req=seq_close_only, arm=arm, dry_run=False)
    time.sleep(0.35)
    tel_post_close = cc.get_json("/v1/x2/telemetry")
    jmap_pc = {j["name"]: j for j in tel_post_close.get("joints", [])}
    claw_fb = (jmap_pc.get(f"{arm}_claw_joint") or {}).get("feedback")
    grasp_detected = bool(claw_fb is not None and float(claw_fb) > (c_close + min_closure))

    if not grasp_detected:
        # Empty grasp: reopen and STAY right at grasp vicinity so LLM can adjust 2~3cm via wrist reticle!
        seq_reopen = build_claw_hold_sequence(cfg, arm, q_cmd_trimmed, c_open, hold_s=0.50)
        execute_sequence(cfg, seq_req=seq_reopen, arm=arm, dry_run=False)
        post_tcp = _read_live_tcp_m(cfg, cc, arm) or grav_res.get("final_tcp_actual_m")
        return {
            "ok": False,
            "executed": True,
            "closed_loop_grasp": True,
            "task_id": exec_close.get("task_id"),
            "generation": exec_close.get("generation"),
            "claw_feedback": claw_fb,
            "grasp_detected": False,
            "stayed_near_target": True,
            "arm_retracted": False,
            "current_tcp_base_m": post_tcp,
            "active_arm_max_err_rad": exec_close.get("active_arm_max_err_rad"),
            "key_joints": exec_close.get("key_joints"),
            "wrist_check_url": exec_close.get("wrist_check_url"),
            "wrist_servo": ws_res,
            "gravity_trim": grav_res,
            "suggestion": (
                f"到达目标闭合后检测为空抓（claw_feedback={claw_fb}），已自动原地张爪停在目标旁（未抬高撤回！）。"
                f"请对照【俯视2.0x特写 rgbd_rgb_zoom*(看水平±X/±Y)】和【wrist_{arm}_rgb 真实黑色双指(看高度±Z)】，用 x2_arm_reach_pose(delta_base=[dx,dy,dz], claw=1.0) 微调对正目标物体后再调 x2_ik_run_grasp(stage='close_lift', arm='{arm}')。"
            ),
        }

    q_sag_offset = q_cmd_trimmed - q_grasp_eff
    seq_lift = build_lift_only_sequence(
        cfg,
        arm=arm,
        q_cmd_hold=q_cmd_trimmed,
        qs_lift=ph["qs_lift"],
        qs_retract=ph["qs_retract"],
        max_vel=eff_vel,
        q_sag_offset=q_sag_offset,
    )
    exec_lift = execute_sequence(cfg, seq_req=seq_lift, arm=arm, dry_run=False)
    post_tcp = _read_live_tcp_m(cfg, cc, arm)

    return {
        "ok": bool(exec_pre.get("ok") and exec_reach.get("ok") and exec_lift.get("ok")),
        "executed": True,
        "closed_loop_grasp": True,
        "task_id": exec_lift.get("task_id"),
        "generation": exec_lift.get("generation"),
        "claw_feedback": exec_lift.get("claw_feedback", claw_fb),
        "grasp_detected": True,
        "arm_retracted": True,
        "current_tcp_base_m": post_tcp,
        "active_arm_max_err_rad": exec_lift.get("active_arm_max_err_rad"),
        "key_joints": exec_lift.get("key_joints"),
        "wrist_check_url": exec_lift.get("wrist_check_url"),
        "wrist_servo": ws_res,
        "gravity_trim": grav_res,
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--mode", choices=["grasp", "place", "reach", "gesture"], default="grasp")
    ap.add_argument("--target", default=None, help="Semantic object description, e.g. '矿泉水'")
    ap.add_argument("--camera", choices=["front_center", "stereo_left", "stereo_right", "rgbd_rgb"], default="rgbd_rgb")
    ap.add_argument("--pixel", nargs=2, type=int, default=None, help="Optional RGB pixel (u v) override")
    ap.add_argument("--norm1000-point", nargs=2, type=float, default=None, help="Optional upright 0..1000 [u v]")
    ap.add_argument("--norm1000-bbox", nargs=4, type=float, default=None, help="Optional upright 0..1000 [x1 y1 x2 y2]")
    ap.add_argument("--point-base", nargs=3, type=float, default=None, help="Direct base_link [x y z] target (m)")
    ap.add_argument("--delta-base", nargs=3, type=float, default=None, help="Relative [dx dy dz] shift (m) for reach")
    ap.add_argument("--gesture", default=None, help="Named gesture for --mode gesture")
    ap.add_argument("--arm", choices=["left", "right"], default=None)
    ap.add_argument("--stage", choices=["full", "pre_grasp", "close_lift"], default="full", help="Grasp stage: pre_grasp (stop for wrist eye-in-hand alignment), close_lift (close+verify+lift at current pose), or full")
    ap.add_argument("--approach", choices=["auto", "top_down", "front", "inward", "outward"], default="auto")
    ap.add_argument("--support-z", type=float, default=None, help="Optional local support-surface Z (m) from 3D object space")
    ap.add_argument("--object-extents", nargs=3, type=float, default=None, help="Optional object 3D extents [dx dy dz] (m) for pre-grasp standoff & ACM")
    ap.add_argument("--via-points-json", default=None, help="Optional JSON list of 3D intermediate waypoints [[x,y,z], ...]")
    ap.add_argument("--claw", type=float, default=None)
    ap.add_argument("--max-vel", type=float, default=None)
    ap.add_argument("--no-collision-check", action="store_true", help="Disable live Depth+LiDAR collision check (debug only)")
    ap.add_argument("--dry-run", action="store_true", help="Sense + collision-free IK solve only; do not write hardware")
    args = ap.parse_args()

    cfg = load_yaml_config(args.config)
    if args.control_core_url:
        cfg["control_core"]["base_url"] = args.control_core_url

    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    tel = None
    try:
        tel = cc.get_json("/v1/x2/telemetry")
        q_curr = extract_current_arm_pos(tel)
        waist_q = extract_waist_q_map(tel)
        telemetry_live = True
    except Exception as e:
        if args.dry_run:
            q_curr = list(STOW_ARM_POSE)
            waist_q = extract_waist_q_map(None)
            telemetry_live = False
        else:
            raise RuntimeError(f"failed_to_read_live_arm_feedback:{e}") from e

    use_obs = (not args.no_collision_check) and bool((cfg.get("collision_avoidance") or {}).get("enabled", True)) and tel is not None
    loc = None
    obs = None
    tcp_before: list[float] | None = None
    target_pt_probe: list[float] | None = list(args.point_base) if args.point_base is not None else None

    via_points = None
    if args.via_points_json:
        parsed_vp = json.loads(args.via_points_json)
        if isinstance(parsed_vp, list) and all(isinstance(p, list) and len(p) == 3 for p in parsed_vp):
            via_points = [[float(v) for v in p] for p in parsed_vp]

    if args.mode == "gesture":
        if not args.gesture:
            raise SystemExit("--gesture is required for --mode gesture")
        plan = plan_gesture_sequence(cfg, args.gesture, q_curr, max_vel_override=args.max_vel)
        arm = plan["arm"]
    elif args.mode == "reach":
        arm = args.arm or ("left" if (args.point_base and args.point_base[1] >= 0.0) else "right")
        p_cur_tcp = X2ArmIKSolver(cfg, waist_q=waist_q).fk_tcp(arm, np.asarray(q_curr, dtype=np.float64))[:3, 3]
        tcp_before = [round(float(x), 4) for x in p_cur_tcp]
        if args.point_base is not None:
            reach_target_pt = [float(v) for v in args.point_base]
            is_upward_lift = reach_target_pt[2] > float(p_cur_tcp[2]) + 0.01
        elif args.delta_base is not None:
            reach_target_pt = [float(p_cur_tcp[i] + args.delta_base[i]) for i in range(3)]
            is_upward_lift = float(args.delta_base[2]) > 0.005
        else:
            reach_target_pt = None
            is_upward_lift = False
        target_pt_probe = [round(float(x), 4) for x in reach_target_pt] if reach_target_pt is not None else None
        obs = (
            ObstacleMap.from_live_sensors(
                cfg,
                cc,
                tel,
                target_point_base=reach_target_pt,
                active_arm=arm,
                exclude_current_tcp=is_upward_lift,
            )
            if use_obs
            else None
        )
        plan = plan_reach_sequence(
            cfg,
            arm=arm,
            point_base=args.point_base,
            delta_base=args.delta_base,
            q14_current=q_curr,
            claw_target=args.claw,
            max_vel_override=args.max_vel,
            obstacle_map=obs,
            via_points_base=via_points,
            waist_q=waist_q,
        )
    elif args.mode == "place":
        if args.point_base is None:
            raise SystemExit("--point-base is required for --mode place")
        arm = args.arm or ("left" if args.point_base[1] >= 0.0 else "right")
        p_cur_tcp = X2ArmIKSolver(cfg, waist_q=waist_q).fk_tcp(arm, np.asarray(q_curr, dtype=np.float64))[:3, 3]
        tcp_before = [round(float(x), 4) for x in p_cur_tcp]
        obs = (
            ObstacleMap.from_live_sensors(
                cfg, cc, tel, target_point_base=args.point_base, active_arm=arm, exclude_current_tcp=True
            )
            if use_obs
            else None
        )
        plan = plan_place_sequence(
            cfg,
            arm=arm,
            point_base=args.point_base,
            q14_current=q_curr,
            max_vel_override=args.max_vel,
            obstacle_map=obs,
            waist_q=waist_q,
        )
    else:
        if args.stage == "close_lift":
            arm = args.arm or "right"
            obs = (
                ObstacleMap.from_live_sensors(cfg, cc, tel, active_arm=arm, exclude_current_tcp=True)
                if use_obs
                else None
            )
            eff_vel = float(args.max_vel) if args.max_vel is not None else 0.35
            exec_res = _execute_close_and_verify_lift(cfg, cc, arm, obs, eff_vel, dry_run=args.dry_run)
            print(
                json.dumps(
                    {
                        "ok": bool(exec_res.get("ok")),
                        "mode": "grasp",
                        "stage": "close_lift",
                        "arm": arm,
                        "telemetry_live": telemetry_live,
                        "execution": exec_res,
                    },
                    ensure_ascii=False,
                )
            )
            return

        if args.point_base is not None:
            loc = {
                "point_base_m": args.point_base,
                "recommended_arm": args.arm or ("left" if args.point_base[1] >= 0.0 else "right"),
                "reachable": True,
            }
        else:
            if not args.target:
                raise SystemExit("--target or --point-base is required for grasp mode")
            loc = locate_target(
                cfg,
                args.target,
                pixel_override=tuple(args.pixel) if args.pixel else None,
                norm1000_point=tuple(args.norm1000_point) if args.norm1000_point else None,
                norm1000_bbox=tuple(args.norm1000_bbox) if args.norm1000_bbox else None,
                camera=args.camera,
            )
            if not loc.get("ok"):
                print(
                    json.dumps(
                        {
                            "ok": False,
                            "stage": "vision_locate",
                            "reason": loc.get("error", "vision_locate_failed"),
                            "loc": loc,
                        },
                        ensure_ascii=False,
                    )
                )
                return
            if not loc.get("reachable"):
                print(
                    json.dumps(
                        {
                            "ok": False,
                            "stage": "vision_locate",
                            "reason": "target_out_of_arm_workspace",
                            "loc": loc,
                        },
                        ensure_ascii=False,
                    )
                )
                return
        arm = args.arm or loc["recommended_arm"]
        target_pt_probe = [round(float(x), 4) for x in loc["point_base_m"]]
        auto_ready_pick_done = False
        if (
            args.stage in ("pre_grasp", "full")
            and not args.dry_run
            and telemetry_live
            and tel is not None
        ):
            auto_ready_pick_done, tel, q_curr, waist_q = _ensure_bimanual_ready_pick(
                cfg, cc, tel, q_curr, waist_q, max_vel=args.max_vel
            )
        p_cur_tcp = X2ArmIKSolver(cfg, waist_q=waist_q).fk_tcp(arm, np.asarray(q_curr, dtype=np.float64))[:3, 3]
        tcp_before = [round(float(x), 4) for x in p_cur_tcp]
        obs = ObstacleMap.from_live_sensors(cfg, cc, tel, target_point_base=loc["point_base_m"], active_arm=arm) if use_obs else None
        support_z_override = args.support_z
        if support_z_override is None and loc.get("support_surface_z_m") is not None:
            support_z_override = float(loc["support_surface_z_m"])
        if obs is not None:
            if support_z_override is not None:
                obs.z_surface_m = float(support_z_override)
            elif obs.z_surface_m is None and isinstance(loc.get("shelf_plane"), dict) and loc["shelf_plane"].get("ok"):
                obs.z_surface_m = float(loc["shelf_plane"]["z_mean_m"])
        object_extents = args.object_extents
        if object_extents is None and isinstance(loc.get("inferred_3d_box_m"), dict):
            ex = loc["inferred_3d_box_m"].get("extents_xyz")
            if isinstance(ex, list) and len(ex) == 3:
                object_extents = [float(v) for v in ex]
        plan = plan_grasp_sequence(
            cfg,
            arm=arm,
            point_base=loc["point_base_m"],
            q14_current=q_curr,
            max_vel_override=args.max_vel,
            obstacle_map=obs,
            approach=args.approach,
            via_points_base=via_points,
            stage=args.stage,
            waist_q=waist_q,
            object_extents_m=object_extents,
        )
        if auto_ready_pick_done:
            plan["auto_bimanual_ready_pick"] = True

    q_cmd_live = extract_current_arm_cmd(tel) if telemetry_live else None

    if args.mode == "grasp" and not args.dry_run and "phases" in plan:
        if args.stage == "pre_grasp":
            exec_res = _execute_pre_grasp_only(
                cfg, cc, arm, plan, obs, q_fb_init=q_curr, q_cmd_live=q_cmd_live
            )
        else:
            exec_res = _execute_closed_loop_grasp(cfg, cc, arm, plan, obs, target_desc=args.target)
    else:
        seq_exec = plan["sequence_request"]
        q_des_reach = list(seq_exec["frames"][-1]["arm_pos"]) if seq_exec.get("frames") else list(q_curr)
        q_cmd_after_reach = np.asarray(q_des_reach, dtype=np.float64)
        ff_meta: dict = {"applied": False}
        if args.mode in ("reach", "place") and not args.dry_run and q_cmd_live is not None:
            seq_exec, q_cmd_after_reach, ff_meta = apply_continuous_gravity_ff(
                cfg, seq_exec, arm, q_curr, q_cmd_live
            )
        exec_res = execute_sequence(
            cfg,
            seq_req=seq_exec,
            arm=arm,
            dry_run=args.dry_run,
            q_desired_ref=q_des_reach if ff_meta.get("applied") else None,
        )
        # Apply gravity-sag closed-loop trim on live reach execution only if residual > tol_m
        if args.mode == "reach" and not args.dry_run and exec_res.get("ok") and plan.get("tcp_target_base_m"):
            try:
                ca_cfg = cfg.get("collision_avoidance") or {}
                open_reach = (args.claw is None) or (float(args.claw) >= 0.5)
                reach_trim_acm = (
                    GraspContactAllowance(
                        target_point=np.asarray(plan["tcp_target_base_m"], dtype=np.float64),
                        aperture_radius_m=float(ca_cfg.get("gripper_contact_aperture_m", 0.095)),
                        z_surface_floor=obs.z_surface_m,
                        floor_penetration_tol_m=float(ca_cfg.get("floor_penetration_tol_m", 0.015)),
                        allow_mid_contact=True,
                    )
                    if (obs is not None and open_reach)
                    else None
                )
                _, grav_res = _run_gravity_trim_loop(
                    cfg,
                    cc,
                    arm,
                    q_des_reach,
                    q_cmd_after_reach,
                    plan["tcp_target_base_m"],
                    args.claw,
                    obs,
                    contact_allowance=reach_trim_acm,
                )
                grav_res["continuous_ff"] = ff_meta
                exec_res["gravity_trim"] = grav_res
            except Exception as trim_exc:
                exec_res["gravity_trim"] = {"enabled": True, "continuous_ff": ff_meta, "error": str(trim_exc)}

    tcp_after = exec_res.get("current_tcp_base_m")
    if tcp_after is None and not args.dry_run and telemetry_live:
        tcp_after = _read_live_tcp_m(cfg, cc, arm)
    probe_file = None
    if args.mode in ("grasp", "reach", "place"):
        grav_meta = exec_res.get("gravity_trim") if isinstance(exec_res.get("gravity_trim"), dict) else None
        probe_file = _emit_grasp_probe(
            cfg,
            {
                "schema": "embodied.x2.grasp_probe/v1",
                "mode": args.mode,
                "stage": args.stage if args.mode == "grasp" else None,
                "arm": arm,
                "dry_run": bool(args.dry_run),
                "ok": bool(exec_res.get("ok")),
                "executed": bool(exec_res.get("executed")),
                "waist_q_rad": {k: round(float(waist_q.get(k, 0.0)), 4) for k in WAIST_JOINT_NAMES},
                "target_point_base_m": target_pt_probe,
                "delta_base_m": [round(float(x), 4) for x in args.delta_base] if args.delta_base is not None else None,
                "tcp_before_base_m": tcp_before,
                "tcp_after_base_m": tcp_after,
                "grasp_detected": exec_res.get("grasp_detected"),
                "claw_feedback": exec_res.get("claw_feedback"),
                "gravity_trim_summary": {
                    "initial_tcp_err_m": grav_meta.get("initial_tcp_err_m"),
                    "final_tcp_err_m": grav_meta.get("final_tcp_err_m"),
                    "iters_applied": grav_meta.get("iters_applied"),
                }
                if grav_meta
                else None,
                "obstacle_map": obs.summary() if obs is not None else None,
                "ik_pos_err_m": (plan.get("ik_diagnostics") or {}).get("pos_err_m")
                or (plan.get("ik_diagnostics") or {}).get("grasp_pos_err_m"),
            },
        )
        if probe_file:
            exec_res["probe_log_file"] = probe_file

    print(
        json.dumps(
            {
                "ok": bool(exec_res.get("ok")),
                "mode": args.mode,
                "arm": arm,
                "telemetry_live": telemetry_live,
                "loc": loc,
                "ik_diagnostics": plan["ik_diagnostics"],
                "execution": exec_res,
            },
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    try:
        main()
    except CollisionBlockedError as cbe:
        try:
            append_probe_jsonl(
                "x2_grasp_probe.jsonl",
                {
                    "schema": "embodied.x2.grasp_probe/v1",
                    "ok": False,
                    "error": "collision_blocked",
                    "payload": cbe.payload,
                },
            )
        except Exception:
            pass
        print(json.dumps(cbe.payload, ensure_ascii=False))
        sys.exit(1)
    except Exception as exc:
        print(json.dumps({"ok": False, "arm_moved": False, "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

#!/usr/bin/env python3
"""GPT-Ada Phase-1/2/3 Active Observer CLI (`x2_aim_observer_arm`).

Positions the free arm's wrist RealSense D405 camera at a collision-free third-person vantage
looking directly at the grasp target & active fingertips, then reports the exact achieved
camera pose, base_link image-axis mapping, and projected active-arm TCP pixel.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import numpy as np

from common import (
    ControlCoreHttp,
    READY_PICK_ARM_POSE,
    append_probe_jsonl,
    clamp_q14_to_urdf,
    extract_waist_q_map,
    load_yaml_config,
)
from execute_control import execute_sequence, extract_current_arm_cmd, extract_current_arm_pos
from ik_solver import (
    X2ArmIKSolver,
    apply_continuous_gravity_ff,
    build_sequence_from_waypoints,
    compute_wrist_camera_pose_base,
    describe_observer_camera_axes,
    plan_observer_pose,
)
from kinematics import build_x2_kinematics
from obstacle_map import CollisionBlockedError, ObstacleMap


def project_base_point_to_norm1000(
    T_base_cam: np.ndarray,
    pt_base: np.ndarray,
    img_w: int = 480,
    img_h: int = 270,
    fov_deg_h: float = 84.0,
) -> list[float] | None:
    T_cb = np.linalg.inv(T_base_cam)
    p_cam = (T_cb @ np.array([pt_base[0], pt_base[1], pt_base[2], 1.0], dtype=np.float64))[:3]
    if p_cam[2] <= 0.04:
        return None
    fx = float(img_w) / (2.0 * math.tan(math.radians(fov_deg_h / 2.0)))
    fy = fx
    cx = float(img_w) * 0.5
    cy = float(img_h) * 0.5
    u = fx * (p_cam[0] / p_cam[2]) + cx
    v = fy * (p_cam[1] / p_cam[2]) + cy
    u_n = (u / float(img_w)) * 1000.0
    v_n = (v / float(img_h)) * 1000.0
    if -50.0 <= u_n <= 1050.0 and -50.0 <= v_n <= 1050.0:
        return [round(float(u_n), 1), round(float(v_n), 1)]
    return None


def run_aim_observer(
    cfg: dict,
    observer_arm: str,
    look_at_base: list[float],
    view_preset: str = "high_side",
    standoff_m: float = 0.24,
    max_vel: float | None = None,
    dry_run: bool = False,
) -> dict:
    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    tel = cc.get_json("/v1/x2/telemetry")
    q14_cur = extract_current_arm_pos(tel)
    q_cmd_live = extract_current_arm_cmd(tel)
    waist_q = extract_waist_q_map(tel)

    # If the observer arm is still hanging low below tabletop height (z < 0.08 m), first smoothly
    # tuck-lift ONLY the observer arm into waist-level READY_PICK_ARM_POSE while preserving the
    # active grasping arm's live gravity-compensated holding command (`q_cmd_live`).
    if not dry_run:
        z_obs = float(
            X2ArmIKSolver(cfg, waist_q=waist_q).fk_tcp(observer_arm, np.asarray(q14_cur, dtype=np.float64))[2, 3]
        )
        if z_obs < 0.08:
            obs_sl = slice(0, 7) if observer_arm == "left" else slice(7, 14)
            q_start_pre = np.asarray(
                clamp_q14_to_urdf(q_cmd_live if q_cmd_live is not None else q14_cur), dtype=np.float64
            )
            q_ready_pre = q_start_pre.copy()
            q_ready_pre[obs_sl] = np.asarray(clamp_q14_to_urdf(READY_PICK_ARM_POSE), dtype=np.float64)[obs_sl]
            c_close = float(cfg["omnipicker_claw"]["close_value"])
            cl_p = c_close if observer_arm == "left" else None
            cr_p = c_close if observer_arm == "right" else None
            seq_pre_lift, _ = build_sequence_from_waypoints(
                [(q_start_pre, cl_p, cr_p, 0.0), (q_ready_pre, cl_p, cr_p, 0.65)],
                fps=float(cfg["trajectory"]["fps"]),
                max_vel=float(max_vel if max_vel is not None else 0.45),
            )
            seq_pre_lift, _, _ = apply_continuous_gravity_ff(
                cfg, seq_pre_lift, observer_arm, q14_cur, q_cmd_live
            )
            exec_pre_lift = execute_sequence(cfg, seq_req=seq_pre_lift, arm=observer_arm, dry_run=False)
            if exec_pre_lift.get("ok"):
                tel = cc.get_json("/v1/x2/telemetry")
                q14_cur = extract_current_arm_pos(tel)
                q_cmd_live = extract_current_arm_cmd(tel)
                waist_q = extract_waist_q_map(tel)

    obs = ObstacleMap.from_live_sensors(
        cfg,
        cc,
        tel,
        target_point_base=look_at_base,
        active_arm=observer_arm,
    )

    plan = plan_observer_pose(
        cfg=cfg,
        observer_arm=observer_arm,
        look_at_base=look_at_base,
        q14_current=q14_cur,
        view_preset=view_preset,
        standoff_m=standoff_m,
        obstacle_map=obs,
        max_vel_override=max_vel,
        waist_q=waist_q,
    )
    seq_req = plan.pop("sequence_request")
    # Preserve the active grasping arm's live gravity-compensated holding command (`q_cmd_live`)
    # so moving the observer arm NEVER drops the suspended active grasping arm by 6~8 cm!
    seq_req, _, gravity_ff_meta = apply_continuous_gravity_ff(
        cfg, seq_req, observer_arm, q14_cur, q_cmd_live
    )

    exec_res = execute_sequence(
        cfg=cfg,
        seq_req=seq_req,
        arm=observer_arm,
        dry_run=dry_run,
    )

    # Re-read actual hardware feedback joints after execution so axis mapping & TCP projection
    # reflect the true achieved physical pose of both arms.
    kin = build_x2_kinematics(cfg)
    tel_after = tel if dry_run else cc.get_json("/v1/x2/telemetry")
    q14_after = q14_cur if dry_run else extract_current_arm_pos(tel_after)
    waist_after = waist_q if dry_run else extract_waist_q_map(tel_after)
    T_bc_after, fov_h, w_cal = compute_wrist_camera_pose_base(
        kin, cfg, observer_arm, q14_after, waist_q=waist_after
    )
    active_arm = "right" if observer_arm == "left" else "left"
    active_ee = cfg["kinematics"].get(f"{active_arm}_ee_frame", f"{active_arm}_gripper_tcp")
    q_map_after = dict(waist_after)
    from common import ARM_JOINT_NAMES
    for i in range(14):
        q_map_after[ARM_JOINT_NAMES[i]] = float(q14_after[i])
    p_active_tcp = kin.fk(cfg["kinematics"].get("base_frame", "base_link"), active_ee, q_map_after)[:3, 3]
    p_focus = np.asarray(plan["look_at_base_m"], dtype=np.float64)
    axis_after = describe_observer_camera_axes(T_bc_after, p_focus, img_w=480, fov_deg_h=fov_h)
    tcp_proj = project_base_point_to_norm1000(T_bc_after, p_active_tcp, 480, 270, fov_h)

    out = {
        "ok": bool(exec_res.get("ok", False)),
        "executed": bool(exec_res.get("executed", False)),
        "dry_run": dry_run,
        "observer_arm": observer_arm,
        "observer_camera": f"wrist_{observer_arm}_rgb",
        "observer_depth_camera": f"wrist_{observer_arm}_depth",
        "active_arm": active_arm,
        "selected_vantage": plan["selected_vantage"],
        "look_at_base_m": plan["look_at_base_m"],
        "camera_pos_base_m": [round(float(v), 4) for v in T_bc_after[:3, 3]],
        "active_tcp_base_m": [round(float(v), 4) for v in p_active_tcp],
        "projected_active_tcp_norm1000": tcp_proj,
        "gaze_error_deg": plan["gaze_error_deg"],
        "wrist_extrinsics_calibrated": w_cal,
        "image_axis_mapping": axis_after,
        "gravity_ff_preserved": gravity_ff_meta,
        "ik_diagnostics": plan["ik_diagnostics"],
        "execution": exec_res,
        "note": (
            f"副手({observer_arm})已到位作为第三视角侧视观察眼（{plan['selected_vantage']}，夹爪已闭合防遮挡）。"
            f"请在下一帧 wrist_{observer_arm}_rgb 中同时观察目标与 {active_arm} 指尖（图上已叠加红+X/绿+Y/蓝+Z坐标轴与青色TCP准星）。"
            f"{axis_after['summary_cn']}。可直接调用 x2_wrist_measure_gap 用 D405 0.1mm 深度精确测出目标与指尖的 3D 差值 delta_base！"
        ),
    }
    probe_file = append_probe_jsonl("x2_observer_probe.jsonl", {k: v for k, v in out.items() if k != "execution"})
    if probe_file:
        out["probe_log_file"] = probe_file
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--observer-arm", choices=["left", "right"], required=True)
    ap.add_argument("--look-at-base", nargs=3, type=float, required=True)
    ap.add_argument("--view-preset", choices=["high_side", "side", "front_oblique"], default="high_side")
    ap.add_argument("--standoff-m", type=float, default=0.24)
    ap.add_argument("--max-vel", type=float, default=None)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    cfg = load_yaml_config(args.config)
    if args.control_core_url:
        cfg["control_core"]["base_url"] = args.control_core_url
    try:
        res = run_aim_observer(
            cfg=cfg,
            observer_arm=args.observer_arm,
            look_at_base=args.look_at_base,
            view_preset=args.view_preset,
            standoff_m=args.standoff_m,
            max_vel=args.max_vel,
            dry_run=args.dry_run,
        )
        print(json.dumps(res, ensure_ascii=False))
    except CollisionBlockedError as exc:
        print(json.dumps(exc.payload, ensure_ascii=False))
        sys.exit(0)
    except Exception as exc:
        print(json.dumps({"ok": False, "arm_moved": False, "error": str(exc)}, ensure_ascii=False))
        sys.exit(0)

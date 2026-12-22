#!/usr/bin/env python3
"""Step 3: Preflight check, switch to upper_body mode, submit 14-DOF manipulation sequence
to control-core, and poll /v1/x2/telemetry to verify real hardware joint convergence.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
import uuid
import numpy as np

from common import ARM_JOINT_NAMES, ControlCoreHttp, load_yaml_config


def extract_current_arm_pos(tel: dict) -> list[float]:
    jmap = {j["name"]: j for j in tel.get("joints", [])}
    out = []
    for name in ARM_JOINT_NAMES:
        item = jmap.get(name)
        if not item or item.get("stale") or item.get("feedback") is None:
            raise RuntimeError(f"arm_feedback_stale_or_missing:{name}")
        out.append(float(item["feedback"]))
    return out


def is_upper_body_active(tel: dict) -> bool:
    rt = tel.get("runtime") or {}
    state = rt.get("state")
    mc_desc = (tel.get("mc") or {}).get("action_desc")
    return state == "upper_body_active" or mc_desc == "UPPERBODY_REMOTE_SPLIT"


def extract_current_arm_cmd(tel: dict | None) -> list[float] | None:
    """Extract live commanded/published 14-DOF arm target when in upper_body mode.
    Returns None if not in upper_body_active or if any joint lacks a valid command.
    """
    if not tel or not is_upper_body_active(tel):
        return None
    jmap = {j["name"]: j for j in tel.get("joints", [])}
    out: list[float] = []
    for name in ARM_JOINT_NAMES:
        item = jmap.get(name)
        if not item:
            return None
        val = item.get("published")
        if val is None:
            val = item.get("requested")
        if val is None:
            return None
        fval = float(val)
        if not np.isfinite(fval):
            return None
        out.append(fval)
    return out


def execute_sequence(
    cfg: dict,
    seq_req: dict,
    arm: str,
    dry_run: bool = False,
    q_desired_ref: list[float] | np.ndarray | None = None,
) -> dict:
    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    caps = cc.get_json("/v1/capabilities")
    tel = cc.get_json("/v1/x2/telemetry")

    # 1) Preflight: never claim physical execution in dry-run or read-only mode
    if dry_run:
        return {
            "ok": True,
            "executed": False,
            "dry_run": True,
            "runtime_read_only": caps.get("runtime_read_only"),
            "frame_count": len(seq_req["frames"]),
            "task_id": seq_req["task_id"],
            "note": "dry_run preview only; no hardware command sent",
        }

    if not caps.get("runtime_connected") or not caps.get("execution_available"):
        raise RuntimeError(f"preflight_blocked:blockers={caps.get('blockers')}")
    if caps.get("runtime_read_only"):
        raise RuntimeError("preflight_refused:runtime_read_only")

    # 2) Ensure robot is in upper_body mode (UPPERBODY_REMOTE_SPLIT)
    if not is_upper_body_active(tel):
        cc.post_json(
            "/v1/x2/mode",
            {"request_id": f"mode_{uuid.uuid4().hex[:10]}", "mode": "upper_body"},
        )
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            tel = cc.get_json("/v1/x2/telemetry")
            if is_upper_body_active(tel):
                break
            rt = tel.get("runtime") or {}
            if rt.get("state") in ("fault_blocked", "stopping_to_stand"):
                raise RuntimeError(f"mode_switch_aborted:state={rt.get('state')}")
            time.sleep(0.15)
        else:
            raise RuntimeError(f"mode_switch_timeout:upper_body:last_state={(tel.get('runtime') or {}).get('state')}")

    # 3) Submit 14-DOF arm + claw trajectory sequence (HTTP 202 = accepted, not completed)
    receipt = cc.post_json("/v1/skills/manipulation/sequence", seq_req)

    # 4) Poll /v1/x2/telemetry until sequence finishes or aborts
    total_t = float(seq_req["frames"][-1].get("t_s") or (len(seq_req["frames"]) / max(1.0, float(seq_req["fps"]))))
    deadline = time.monotonic() + total_t + 10.0
    final_tel = tel
    # Brief pause so active_task registers
    time.sleep(0.12)
    while time.monotonic() < deadline:
        final_tel = cc.get_json("/v1/x2/telemetry")
        rt = final_tel.get("runtime") or {}
        if rt.get("state") in ("fault_blocked", "stopping_to_stand") or rt.get("preempted_by_external_source"):
            raise RuntimeError(
                f"execution_aborted:state={rt.get('state')},preempted={rt.get('preempted_by_external_source')}"
            )
        active = (final_tel.get("policy_service") or {}).get("active_task")
        if active is None or active.get("task_id") != seq_req["task_id"]:
            break
        act_status = str(active.get("status") or "").lower()
        if act_status == "completed":
            time.sleep(0.25)
            final_tel = cc.get_json("/v1/x2/telemetry")
            break
        if act_status in ("aborted", "failed", "error"):
            raise RuntimeError(f"sequence_aborted:status={act_status}")
        time.sleep(0.15)
    else:
        try:
            cc.post_json("/v1/stop", {"request_id": f"stop_{uuid.uuid4().hex[:8]}", "reason": "ik_sequence_timeout"})
        except Exception:
            pass
        raise RuntimeError("execution_timeout_stopped")

    # 5) Verify final hardware joint feedback against true geometric IK target (q_desired_ref if supplied,
    # otherwise final commanded frame) so continuous gravity feed-forward offsets are never penalized as tracking errors.
    q_actual = np.array(extract_current_arm_pos(final_tel), dtype=np.float64)
    q_cmd_end = np.array(seq_req["frames"][-1]["arm_pos"], dtype=np.float64)
    q_eval_target = (
        np.array(q_desired_ref, dtype=np.float64)
        if q_desired_ref is not None and len(q_desired_ref) == 14
        else q_cmd_end
    )
    joint_errs = np.abs(q_actual - q_eval_target)
    cmd_errs = np.abs(q_actual - q_cmd_end)
    max_joint_err = float(np.max(joint_errs))
    if arm == "left":
        active_err = float(np.max(joint_errs[:7]))
        active_cmd_err = float(np.max(cmd_errs[:7]))
    elif arm == "right":
        active_err = float(np.max(joint_errs[7:14]))
        active_cmd_err = float(np.max(cmd_errs[7:14]))
    else:
        active_err = max_joint_err
        active_cmd_err = float(np.max(cmd_errs))

    jmap = {j["name"]: j for j in final_tel.get("joints", [])}
    claw_name = "left_claw_joint" if arm == "left" else "right_claw_joint"
    claw_fb = (jmap.get(claw_name) or {}).get("feedback")

    key_joints = []
    sample_names = (
        ["left_shoulder_pitch_joint", "left_elbow_joint"]
        if arm == "left"
        else ["right_shoulder_pitch_joint", "right_elbow_joint"]
    )
    for jn in sample_names:
        idx = ARM_JOINT_NAMES.index(jn)
        key_joints.append(
            {
                "name": jn,
                "requested": round(float(q_eval_target[idx]), 4),
                "commanded": round(float(q_cmd_end[idx]), 4),
                "feedback": round(float(q_actual[idx]), 4),
            }
        )

    return {
        "ok": active_err < 0.22,
        "executed": True,
        "task_id": seq_req["task_id"],
        "generation": receipt.get("generation"),
        "frame_count": len(seq_req["frames"]),
        "max_final_joint_err_rad": round(max_joint_err, 4),
        "active_arm_max_err_rad": round(active_err, 4),
        "active_arm_cmd_err_rad": round(active_cmd_err, 4),
        "claw_feedback": claw_fb,
        "key_joints": key_joints,
        "wrist_check_url": f"/v1/x2/vision/wrist_{'left' if arm == 'left' else 'right'}_rgb/frame.jpg",
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--sequence-file", required=True)
    ap.add_argument("--arm", choices=["left", "right", "both"], default="right")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    cfg = load_yaml_config(args.config)
    raw = json.loads(Path(args.sequence_file).read_text(encoding="utf-8"))
    seq_req = raw.get("sequence_request", raw)
    print(json.dumps(execute_sequence(cfg, seq_req, args.arm, dry_run=args.dry_run), ensure_ascii=False))

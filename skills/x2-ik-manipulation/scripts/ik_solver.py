#!/usr/bin/env python3
"""Step 2: Collision-Aware 7-DOF Damped Least-Squares IK + Multi-Stage Obstacle-Avoiding Planner
+ Min-Jerk 14-DOF sequence generator for Lingxi X2 (grasp / place / reach / gesture).
"""
from __future__ import annotations

import argparse
import json
import uuid
import numpy as np

from common import (
    ARM_JOINT_NAMES,
    ARM_URDF_LIMITS,
    MAX_SEQUENCE_FRAMES,
    READY_PICK_ARM_POSE,
    STOW_ARM_POSE,
    clamp_q14_to_urdf,
    load_calibration_yaml,
    load_yaml_config,
)
from kinematics import build_x2_kinematics, make_transform, rot_log
from obstacle_map import ArmCollisionChecker, CollisionBlockedError, GraspContactAllowance, ObstacleMap

# Retracted-elbow waist-level horizontal posture used as nullspace bias for tabletop manipulation (no sky-high elbows)
ELEVATED_ARM_POSE = [
    0.32, 0.22, 0.08, -2.02, 0.00, 0.00, 0.00,
    0.32, -0.22, -0.08, -2.02, 0.00, 0.00, 0.00,
]

# Elbow-inward horizontal posture: tucks shoulder_roll & elbow slightly inward when side walls/doorframes exist
INWARD_ELEVATED_ARM_POSE = [
    0.36, 0.08, -0.16, -2.06, 0.00, 0.00, 0.00,
    0.36, -0.08, 0.16, -2.06, 0.00, 0.00, 0.00,
]


def _classify_obstacle_direction(
    arm: str,
    colliding_link: str,
    obs_pt: list[float] | None,
    p_target: np.ndarray,
    z_surface: float | None,
) -> tuple[str, str]:
    """Return (obstacle_direction, accurate_actionable_suggestion) based on 3D obstacle geometry."""
    other_arm = "right" if arm == "left" else "left"
    other_cn = "右臂" if arm == "left" else "左臂"
    if not obs_pt or len(obs_pt) != 3:
        return (
            "unknown",
            f"路径存在碰撞风险，建议先切入腰间准备姿 ready_pick、换用{other_cn}(arm='{other_arm}')、尝试 approach='front'/'inward' 或调整站位后重试",
        )
    ox, oy, oz = float(obs_pt[0]), float(obs_pt[1]), float(obs_pt[2])
    # Side wall / doorframe check: obstacle close in X (<0.36m) and outside the active shoulder in Y
    if arm == "left" and ox < 0.36 and oy > 0.20:
        return (
            "left_side_wall",
            f"障碍物位于左臂外侧([x={ox:.2f}, y={oy:.2f}, z={oz:.2f}]，如左侧墙面/门框)，单纯后退无法远离！建议改用右臂(arm='right')、向右平移(vy<0)，或改用 approach='inward'",
        )
    if arm == "right" and ox < 0.36 and oy < -0.20:
        return (
            "right_side_wall",
            f"障碍物位于右臂外侧([x={ox:.2f}, y={oy:.2f}, z={oz:.2f}]，如右侧墙面/障碍)，单纯后退无法远离！建议改用左臂(arm='left')、向左平移(vy>0)，或改用 approach='inward'",
        )
    if z_surface is not None and oz <= z_surface + 0.04:
        return (
            "below_surface",
            f"连杆 {colliding_link} 贴近台面/箱面(z={oz:.2f}m)，建议先切入腰间准备姿 ready_pick 并适当提高目标 z（+3~5cm）走水平 approach='front'，或换用{other_cn}(arm='{other_arm}')",
        )
    if ox < float(p_target[0]) - 0.06:
        dy_t = abs(oy - float(p_target[1]))
        dx_t = float(p_target[0]) - ox
        if dx_t <= 0.12 and dy_t <= 0.09 and (z_surface is None or oz > z_surface + 0.03):
            return (
                "near_target_front_surface",
                f"目标正前方 {dx_t*100:.1f}cm 处存在点云([x={ox:.2f}, y={oy:.2f}, z={oz:.2f}])，极可能是目标物体前方遮挡物或定位深度偏深！建议重新调用 x2_ik_locate_target 核对目标位置，或改用 approach='inward'/'outward' 水平侧前切入",
            )
        return (
            "front_obstacle",
            f"目标前方存在遮挡物([x={ox:.2f}, y={oy:.2f}, z={oz:.2f}])，建议改用 approach='inward'/'outward' 水平侧绕、换用{other_cn}(arm='{other_arm}')，或适当调整站位",
        )
    return (
        "near_target_obstacle",
        f"目标附近存在障碍物([x={ox:.2f}, y={oy:.2f}, z={oz:.2f}])，建议改用 approach='front'/'inward'、微调目标点或换用{other_cn}(arm='{other_arm}')",
    )


def _build_collision_error_payload(
    mode: str,
    arm: str,
    p_target: np.ndarray,
    p_cur_tcp: np.ndarray,
    col_report: dict,
    obs: ObstacleMap,
    approach_tried: str | None = None,
    hard_margin_m: float = 0.005,
) -> dict:
    obs_pt = col_report.get("worst_obstacle_pt")
    link = str(col_report.get("worst_link") or "unknown")
    direction, suggestion = _classify_obstacle_direction(arm, link, obs_pt, p_target, obs.z_surface_m)
    min_clr = float(col_report.get("min_clearance_m", -1.0))
    payload = {
        "ok": False,
        "arm_moved": False,
        "error": "collision_blocked",
        "mode": mode,
        "arm": arm,
        "current_tcp_base_m": [round(float(v), 4) for v in p_cur_tcp],
        "target_base_m": [round(float(v), 4) for v in p_target],
        "colliding_link": link,
        "min_clearance_m": round(min_clr, 4),
        "actual_physical_clearance_m": round(min_clr + hard_margin_m, 4),
        "worst_frame_idx": col_report.get("worst_frame_idx"),
        "obstacle_point_base_m": obs_pt,
        "obstacle_direction": direction,
        "z_surface_m": obs.z_surface_m,
        "suggestion": suggestion,
    }
    if approach_tried is not None:
        payload["approach_tried"] = approach_tried
    return payload


class X2ArmIKSolver:
    def __init__(self, cfg: dict, waist_q: dict[str, float] | None = None) -> None:
        self.cfg = cfg
        self.kin = build_x2_kinematics(cfg)
        self.waist_q: dict[str, float] = {k: float(v) for k, v in (waist_q or {}).items()}
        self.checker = ArmCollisionChecker(self.kin, cfg, waist_q=self.waist_q)
        self.base_frame = cfg["kinematics"].get("base_frame", "base_link")
        self.left_ee = cfg["kinematics"].get("left_ee_frame", "left_gripper_tcp")
        self.right_ee = cfg["kinematics"].get("right_ee_frame", "right_gripper_tcp")

    def _q_map(self, q14: np.ndarray) -> dict[str, float]:
        q_map = dict(self.waist_q)
        for i in range(14):
            q_map[ARM_JOINT_NAMES[i]] = float(q14[i])
        return q_map

    def fk_tcp(self, arm: str, q14: np.ndarray) -> np.ndarray:
        ee_frame = self.left_ee if arm == "left" else self.right_ee
        return self.kin.fk(self.base_frame, ee_frame, self._q_map(q14))

    def fk_wrist(self, arm: str, q14: np.ndarray) -> np.ndarray:
        wrist_frame = self.cfg["kinematics"].get(f"{arm}_wrist_frame", f"{arm}_wrist_roll_link")
        return self.kin.fk(self.base_frame, wrist_frame, self._q_map(q14))

    def solve_arm_pose(
        self,
        arm: str,
        target_pos: np.ndarray,
        target_rot: np.ndarray | None,
        q14_seed: np.ndarray,
        elevated_posture: bool = False,
        obs: ObstacleMap | None = None,
        safety_margin_m: float = 0.025,
        posture_bias: str | None = None,
        contact_allowance: GraspContactAllowance | None = None,
        ee_frame_override: str | None = None,
        rot_weight_override: float | None = None,
    ) -> tuple[np.ndarray, float, float]:
        """Solve single 7-DOF arm IK while locking the inactive arm at q14_seed.
        When `obs` is supplied, adds a collision-repulsive nullspace gradient on the 7-DOF
        redundant elbow/shoulder joints to actively push colliding links away from obstacles.
        """
        ic = self.cfg["ik_solver"]
        margin = float(ic.get("urdf_limit_margin_rad", 0.03))
        active_slice = slice(0, 7) if arm == "left" else slice(7, 14)
        active_names = ARM_JOINT_NAMES[active_slice]
        ee_frame = ee_frame_override or (self.left_ee if arm == "left" else self.right_ee)

        lo = np.array([ARM_URDF_LIMITS[i][0] + margin for i in range(*active_slice.indices(14))], dtype=np.float64)
        hi = np.array([ARM_URDF_LIMITS[i][1] - margin for i in range(*active_slice.indices(14))], dtype=np.float64)
        if posture_bias == "inward":
            nom_src = INWARD_ELEVATED_ARM_POSE
        elif posture_bias == "elevated" or elevated_posture:
            nom_src = ELEVATED_ARM_POSE
        else:
            nom_src = READY_PICK_ARM_POSE
        q_nom = np.array(nom_src[active_slice], dtype=np.float64)

        q14 = np.array(clamp_q14_to_urdf(q14_seed), dtype=np.float64)
        q_act = np.clip(q14[active_slice], lo, hi)
        q14[active_slice] = q_act

        w_pos = float(ic.get("pos_weight", 1.0))
        w_rot = float(rot_weight_override if rot_weight_override is not None else ic.get("rot_weight", 0.25)) if target_rot is not None else 0.0
        lam = float(ic.get("damping", 1e-3))
        if posture_bias == "neutral":
            w_post = 0.0
        else:
            w_post = float(ic.get("posture_reg_weight", 0.02)) * (1.8 if (elevated_posture or posture_bias in ("elevated", "inward")) else 1.0)
        pos_tol = float(ic.get("pos_tol_m", 0.004))
        rot_tol = float(ic.get("rot_tol_rad", 0.08))
        max_iters = int(ic.get("max_iters", 140))

        use_repulsion = obs is not None and obs.voxels.shape[0] > 0
        pos_err = 999.0
        rot_err = 0.0
        I7 = np.eye(7, dtype=np.float64)
        for it in range(max_iters):
            q_map = self._q_map(q14)
            T_cur, J_full = self.kin.fk_and_jacobian(self.base_frame, ee_frame, q_map, active_names)
            p_err = target_pos - T_cur[:3, 3]
            pos_err = float(np.linalg.norm(p_err))
            if target_rot is not None:
                r_err = rot_log(target_rot @ T_cur[:3, :3].T)
                rot_err = float(np.linalg.norm(r_err))
                if pos_err <= pos_tol and rot_err <= rot_tol:
                    break
                J_task = np.vstack([w_pos * J_full[:3, :], w_rot * J_full[3:, :]])
                e_task = np.concatenate([w_pos * p_err, w_rot * r_err])
            else:
                rot_err = 0.0
                if pos_err <= pos_tol:
                    break
                J_task = w_pos * J_full[:3, :]
                e_task = w_pos * p_err

            # Active-set column masking: prevent saturated joints at URDF bounds from stalling DLS/nullspace
            JJt_raw = J_task @ J_task.T + (lam * lam) * np.eye(J_task.shape[0], dtype=np.float64)
            dq_raw = J_task.T @ np.linalg.solve(JJt_raw, e_task)
            J_eff = J_task.copy()
            for j in range(7):
                if (q_act[j] <= lo[j] + 1e-4 and dq_raw[j] < 0.0) or (q_act[j] >= hi[j] - 1e-4 and dq_raw[j] > 0.0):
                    J_eff[:, j] = 0.0

            JJt = J_eff @ J_eff.T + (lam * lam) * np.eye(J_eff.shape[0], dtype=np.float64)
            J_pinv = J_eff.T @ np.linalg.inv(JJt)
            N = I7 - J_pinv @ J_eff
            # Decay posture regularization to zero in second half so nullspace NEVER fights convergence near reach limits
            if w_post > 0.0 and pos_err > 0.005 and it < (max_iters // 2):
                null_gain = w_post * (1.0 - float(it) / float(max_iters // 2))
            else:
                null_gain = 0.0
            dq = J_pinv @ e_task + null_gain * (N @ (q_nom - q_act))
            dq = np.clip(dq, -0.35, 0.35)
            q_act = np.clip(q_act + dq, lo, hi)
            q14[active_slice] = q_act

        # Fast post-convergence 7-DOF nullspace collision repulsion (max 4 steps, only when near obstacle!)
        if use_repulsion and pos_err <= max(0.015, pos_tol * 12.0):
            _, clr0, _, _ = self.checker.check_pose(
                arm, q14, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
            )
            if clr0 < 0.012:
                delta = 0.05
                for _ in range(4):
                    q_map = self._q_map(q14)
                    T_cur, J_full = self.kin.fk_and_jacobian(self.base_frame, ee_frame, q_map, active_names)
                    p_err = target_pos - T_cur[:3, 3]
                    J_task = w_pos * J_full[:3, :]
                    JJt = J_task @ J_task.T + (lam * lam) * np.eye(3, dtype=np.float64)
                    J_pinv = J_task.T @ np.linalg.inv(JJt)
                    N = I7 - J_pinv @ J_task
                    grad = np.zeros(7, dtype=np.float64)
                    for j_idx in range(4):
                        q_p = q14.copy()
                        q_p[active_slice.start + j_idx] = float(np.clip(q_act[j_idx] + delta, lo[j_idx], hi[j_idx]))
                        _, clr_p, _, _ = self.checker.check_pose(
                            arm, q_p, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
                        )
                        q_m = q14.copy()
                        q_m[active_slice.start + j_idx] = float(np.clip(q_act[j_idx] - delta, lo[j_idx], hi[j_idx]))
                        _, clr_m, _, _ = self.checker.check_pose(
                            arm, q_m, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
                        )
                        grad[j_idx] = (clr_p - clr_m) / (2.0 * delta)
                    gn = float(np.linalg.norm(grad))
                    if gn < 1e-4:
                        break
                    dq_rep = J_pinv @ (w_pos * p_err) + 0.16 * (N @ (grad / gn))
                    q_try = q14.copy()
                    q_try[active_slice] = np.clip(q_act + np.clip(dq_rep, -0.22, 0.22), lo, hi)
                    pe_try = float(np.linalg.norm(target_pos - self.fk_tcp(arm, q_try)[:3, 3]))
                    if pe_try > max(pos_err + 0.004, 0.008):
                        continue
                    _, clr_new, _, _ = self.checker.check_pose(
                        arm, q_try, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
                    )
                    if clr_new > clr0 + 1e-4:
                        q14 = q_try
                        q_act = q14[active_slice]
                        clr0 = clr_new
                        pos_err = pe_try
                        if clr0 >= 0.015:
                            break
                    else:
                        break

        return q14, pos_err, rot_err

    def _segment_clear(
        self,
        arm: str,
        q_a: np.ndarray,
        q_b: np.ndarray,
        obs: ObstacleMap,
        margin_m: float,
        checks: int = 4,
        contact_allowance: GraspContactAllowance | None = None,
    ) -> tuple[bool, float, str, list[float] | None]:
        min_clr = 999.0
        worst_link = "none"
        worst_pt: list[float] | None = None
        for k in range(1, checks + 1):
            s = float(k) / float(checks)
            qk = q_a + s * (q_b - q_a)
            ok, clr, link, pt = self.checker.check_pose(
                arm, qk, obs, margin_m=margin_m, contact_allowance=contact_allowance
            )
            if clr < min_clr:
                min_clr, worst_link, worst_pt = clr, link, pt
            if not ok:
                return False, min_clr, worst_link, worst_pt
        return True, min_clr, worst_link, worst_pt

    def plan_joint_rrt_connect(
        self,
        arm: str,
        q_start: np.ndarray,
        q_goal: np.ndarray,
        obs: ObstacleMap,
        margin_m: float,
        max_iters: int = 90,
        step_rad: float = 0.28,
        contact_allowance: GraspContactAllowance | None = None,
    ) -> list[np.ndarray] | None:
        """Fast deterministic 7-DOF joint-space RRT-Connect + shortcut smoothing fallback
        when straight-line Cartesian interpolation collides with an obstacle."""
        ok_g, _, _, _ = self.checker.check_pose(
            arm, q_goal, obs, margin_m=margin_m, contact_allowance=contact_allowance
        )
        if not ok_g:
            return None
        ok_dir, _, _, _ = self._segment_clear(
            arm, q_start, q_goal, obs, margin_m, checks=5, contact_allowance=contact_allowance
        )
        if ok_dir:
            return [q_goal]

        active_slice = slice(0, 7) if arm == "left" else slice(7, 14)
        lim_margin = float(self.cfg["ik_solver"].get("urdf_limit_margin_rad", 0.03))
        lo = np.array([ARM_URDF_LIMITS[i][0] + lim_margin for i in range(*active_slice.indices(14))], dtype=np.float64)
        hi = np.array([ARM_URDF_LIMITS[i][1] - lim_margin for i in range(*active_slice.indices(14))], dtype=np.float64)

        rng = np.random.default_rng(20261219)
        tree_a: list[np.ndarray] = [q_start.copy()]
        parent_a: list[int] = [-1]
        tree_b: list[np.ndarray] = [q_goal.copy()]
        parent_b: list[int] = [-1]

        def nearest_idx(tree: list[np.ndarray], q_ref: np.ndarray) -> int:
            q_ref_a = q_ref[active_slice]
            best_i = 0
            best_d = 1e9
            for i, qn in enumerate(tree):
                d = float(np.linalg.norm(qn[active_slice] - q_ref_a))
                if d < best_d:
                    best_d, best_i = d, i
            return best_i

        def steer(q_from: np.ndarray, q_to: np.ndarray) -> np.ndarray:
            diff = q_to[active_slice] - q_from[active_slice]
            dist = float(np.linalg.norm(diff))
            out = q_from.copy()
            if dist <= step_rad:
                out[active_slice] = q_to[active_slice]
            else:
                out[active_slice] = np.clip(q_from[active_slice] + (step_rad / dist) * diff, lo, hi)
            return out

        def trace(tree: list[np.ndarray], parents: list[int], idx: int) -> list[np.ndarray]:
            path = []
            cur = idx
            while cur >= 0:
                path.append(tree[cur])
                cur = parents[cur]
            path.reverse()
            return path

        swapped = False
        found_path: list[np.ndarray] | None = None
        for it in range(max_iters):
            q_rand = q_start.copy()
            if it % 4 == 0:
                # Goal / inward-lifted bias
                mid_bias = 0.5 * (q_start[active_slice] + q_goal[active_slice])
                q_rand[active_slice] = np.clip(mid_bias + rng.normal(0.0, 0.45, size=7), lo, hi)
            else:
                q_rand[active_slice] = rng.uniform(lo, hi)

            ni = nearest_idx(tree_a, q_rand)
            q_new = steer(tree_a[ni], q_rand)
            ok_seg, _, _, _ = self._segment_clear(
                arm, tree_a[ni], q_new, obs, margin_m, checks=3, contact_allowance=contact_allowance
            )
            if ok_seg:
                tree_a.append(q_new)
                parent_a.append(ni)
                new_a_idx = len(tree_a) - 1

                # Try connecting tree_b toward q_new
                nb = nearest_idx(tree_b, q_new)
                cur_b_idx = nb
                for _ in range(6):
                    q_b_step = steer(tree_b[cur_b_idx], q_new)
                    ok_b, _, _, _ = self._segment_clear(
                        arm, tree_b[cur_b_idx], q_b_step, obs, margin_m, checks=3, contact_allowance=contact_allowance
                    )
                    if not ok_b:
                        break
                    tree_b.append(q_b_step)
                    parent_b.append(cur_b_idx)
                    cur_b_idx = len(tree_b) - 1
                    if float(np.linalg.norm(q_b_step[active_slice] - q_new[active_slice])) < 1e-3:
                        pa = trace(tree_a, parent_a, new_a_idx)
                        pb = trace(tree_b, parent_b, cur_b_idx)
                        pb.reverse()
                        raw = (pb[:-1] + pa) if swapped else (pa + pb[1:])
                        found_path = raw
                        break
                if found_path is not None:
                    break
            tree_a, tree_b = tree_b, tree_a
            parent_a, parent_b = parent_b, parent_a
            swapped = not swapped

        if found_path is None or len(found_path) < 2:
            return None

        # Greedy shortcut smoothing to eliminate jerky RRT zigzags
        smooth = list(found_path)
        for _ in range(25):
            if len(smooth) <= 2:
                break
            i = int(rng.integers(0, len(smooth) - 2))
            j = int(rng.integers(i + 2, len(smooth)))
            ok_sc, _, _, _ = self._segment_clear(
                arm, smooth[i], smooth[j], obs, margin_m, checks=5, contact_allowance=contact_allowance
            )
            if ok_sc:
                smooth = smooth[: i + 1] + smooth[j:]

        return smooth[1:]

    def solve_cartesian_segment(
        self,
        arm: str,
        q_start: np.ndarray,
        p_target: np.ndarray,
        obs: ObstacleMap | None,
        safety_margin_m: float,
        step_m: float = 0.04,
        elevated_posture: bool = False,
        pos_tol_mult: float = 12.0,
        posture_bias: str | None = None,
        hard_margin_m: float = 0.005,
        allow_rrt_fallback: bool = True,
        contact_allowance: GraspContactAllowance | None = None,
    ) -> tuple[list[np.ndarray], float, float, str, list[float] | None]:
        """Solve multi-substep Cartesian IK with 7-DOF collision-repulsive nullspace,
        falling back to joint-space RRT-Connect when straight-line Cartesian motion hits an obstacle.
        Returns (q_waypoints_excl_start, final_pos_err, min_clearance_m, worst_link, worst_pt).
        """
        p_start = self.fk_tcp(arm, q_start)[:3, 3]
        dist = float(np.linalg.norm(p_target - p_start))
        n_steps = max(1, min(8, int(np.ceil(dist / max(0.015, step_m)))))
        tol = float(self.cfg["ik_solver"]["pos_tol_m"]) * pos_tol_mult

        q_prev = q_start.copy()
        qs: list[np.ndarray] = []
        min_clear = 999.0
        worst_link = "none"
        worst_pt: list[float] | None = None
        last_err = 0.0

        for i in range(1, n_steps + 1):
            s = float(i) / float(n_steps)
            p_sub = p_start + s * (p_target - p_start)
            q_sol, pe, _ = self.solve_arm_pose(
                arm, p_sub, None, q_prev,
                elevated_posture=elevated_posture,
                obs=obs,
                safety_margin_m=safety_margin_m,
                posture_bias=posture_bias,
                contact_allowance=contact_allowance,
            )
            if pe > tol and (elevated_posture or posture_bias is not None):
                q_sol2, pe2, _ = self.solve_arm_pose(
                    arm, p_sub, None, q_prev,
                    elevated_posture=False,
                    obs=obs,
                    safety_margin_m=safety_margin_m,
                    posture_bias="neutral",
                    contact_allowance=contact_allowance,
                )
                if pe2 < pe:
                    q_sol, pe = q_sol2, pe2
            if pe > tol:
                return [], pe, -1.0, "ik_unconverged", None
            _, clr, link, pt = self.checker.check_pose(
                arm, q_sol, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
            )
            q_mid = 0.5 * (q_prev + q_sol)
            _, clr_m, link_m, pt_m = self.checker.check_pose(
                arm, q_mid, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
            )
            if clr_m < clr:
                clr, link, pt = clr_m, link_m, pt_m
            if clr < min_clear:
                min_clear, worst_link, worst_pt = clr, link, pt
            qs.append(q_sol)
            q_prev = q_sol
            last_err = pe

        # If straight-line Cartesian path violated hard margin, try RRT-Connect to a collision-free goal IK pose
        if allow_rrt_fallback and obs is not None and (min_clear + safety_margin_m) < hard_margin_m + 0.008:
            # Try solving goal pose with inward/elevated repulsion seeds to find a clean goal q_goal
            best_qg = qs[-1]
            _, best_g_clr, _, _ = self.checker.check_pose(
                arm, best_qg, obs, margin_m=hard_margin_m, contact_allowance=contact_allowance
            )
            for bias_try in ("inward", "elevated", "neutral"):
                q_try, pe_try, _ = self.solve_arm_pose(
                    arm, p_target, None, q_start,
                    elevated_posture=(bias_try != "neutral"),
                    obs=obs,
                    safety_margin_m=safety_margin_m,
                    posture_bias=bias_try,
                    contact_allowance=contact_allowance,
                )
                if pe_try <= tol:
                    _, c_try, _, _ = self.checker.check_pose(
                        arm, q_try, obs, margin_m=hard_margin_m, contact_allowance=contact_allowance
                    )
                    if c_try > best_g_clr:
                        best_qg, best_g_clr, last_err = q_try, c_try, pe_try
            if best_g_clr >= 0.0:
                rrt_qs = self.plan_joint_rrt_connect(
                    arm, q_start, best_qg, obs, margin_m=hard_margin_m, contact_allowance=contact_allowance
                )
                if rrt_qs:
                    # Re-evaluate clearance along the RRT path against preferred safety_margin_m
                    r_min = 999.0
                    r_link = "none"
                    r_pt: list[float] | None = None
                    prev_q = q_start
                    for rq in rrt_qs:
                        for qchk in (0.5 * (prev_q + rq), rq):
                            _, c_r, l_r, p_r = self.checker.check_pose(
                                arm, qchk, obs, margin_m=safety_margin_m, contact_allowance=contact_allowance
                            )
                            if c_r < r_min:
                                r_min, r_link, r_pt = c_r, l_r, p_r
                        prev_q = rq
                    if r_min > min_clear:
                        return rrt_qs, last_err, r_min, r_link, r_pt

        return qs, last_err, min_clear, worst_link, worst_pt


def min_jerk_segment(
    q0: np.ndarray,
    q1: np.ndarray,
    claw_l0: float | None,
    claw_l1: float | None,
    claw_r0: float | None,
    claw_r1: float | None,
    fps: float,
    max_vel: float,
    min_dur: float = 0.35,
):
    """Quintic minimum-jerk joint-space trajectory guaranteeing peak velocity <= max_vel."""
    max_dq = float(np.max(np.abs(q1 - q0)))
    dur = max(min_dur, 1.875 * max_dq / max_vel if max_dq > 1e-4 else min_dur)
    n = max(2, int(np.ceil(dur * fps)))
    ts = np.linspace(0.0, dur, n)
    out = []
    for t in ts[1:]:
        s = float(t / dur)
        alpha = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
        cl = None if (claw_l0 is None or claw_l1 is None) else float(claw_l0 + alpha * (claw_l1 - claw_l0))
        cr = None if (claw_r0 is None or claw_r1 is None) else float(claw_r0 + alpha * (claw_r1 - claw_r0))
        out.append((float(t), q0 + alpha * (q1 - q0), cl, cr))
    return out, float(dur)


def build_sequence_from_waypoints(
    waypoints: list[tuple[np.ndarray, float | None, float | None, float]],
    fps: float,
    max_vel: float,
    task_id: str | None = None,
) -> tuple[dict, float]:
    frames: list[dict] = []
    t_cursor = 0.0
    for (qa, la, ra, _), (qb, lb, rb, min_d) in zip(waypoints[:-1], waypoints[1:]):
        seg, dur = min_jerk_segment(qa, qb, la, lb, ra, rb, fps, max_vel, min_d)
        for dt, q_frame, cl, cr in seg:
            q_safe = clamp_q14_to_urdf(q_frame)
            f: dict = {
                "t_s": round(t_cursor + dt, 4),
                "arm_pos": [round(float(v), 5) for v in q_safe],
            }
            if cl is not None:
                f["left_claw"] = round(float(np.clip(cl, 0.0, 1.0)), 4)
            if cr is not None:
                f["right_claw"] = round(float(np.clip(cr, 0.0, 1.0)), 4)
            frames.append(f)
        t_cursor += dur

    if len(frames) == 0 or len(frames) > MAX_SEQUENCE_FRAMES:
        raise RuntimeError(f"invalid_sequence_frame_count:{len(frames)}")

    req = {
        "request_id": f"ik_{uuid.uuid4().hex[:12]}",
        "task_id": task_id or f"task_ik_{uuid.uuid4().hex[:8]}",
        "fps": float(fps),
        "max_vel_rad_s": float(max_vel),
        "frames": frames,
    }
    return req, float(t_cursor)


def _collision_cfg(cfg: dict) -> tuple[bool, float, float, float, bool]:
    ca = cfg.get("collision_avoidance") or {}
    enabled = bool(ca.get("enabled", True))
    margin = float(ca.get("safety_margin_m", 0.025))
    hard_margin = float(ca.get("hard_collision_margin_m", 0.005))
    lift_above = float(ca.get("clearance_lift_above_surface_m", 0.16))
    fail_closed = bool(ca.get("fail_closed_on_collision", True))
    return enabled, margin, hard_margin, lift_above, fail_closed


def _make_contact_allowance(
    cfg: dict,
    target_point: np.ndarray,
    obs: ObstacleMap | None,
    object_extents_m: list[float] | None = None,
) -> GraspContactAllowance | None:
    if obs is None:
        return None
    ca = cfg.get("collision_avoidance") or {}
    aperture = float(ca.get("gripper_contact_aperture_m", 0.095))
    floor_tol = float(ca.get("floor_penetration_tol_m", 0.015))
    half_ext: tuple[float, float, float] | None = None
    if isinstance(object_extents_m, (list, tuple)) and len(object_extents_m) == 3:
        try:
            vals = [float(v) for v in object_extents_m]
            if all(0.005 <= v <= 0.40 for v in vals):
                half_ext = (0.5 * vals[0], 0.5 * vals[1], 0.5 * vals[2])
        except (TypeError, ValueError):
            half_ext = None
    return GraspContactAllowance(
        target_point=np.asarray(target_point, dtype=np.float64).reshape(3),
        aperture_radius_m=aperture,
        z_surface_floor=obs.z_surface_m,
        floor_penetration_tol_m=floor_tol,
        allow_mid_contact=True,
        object_half_extents=half_ext,
    )


def _merge_phase_collision_reports(
    phase_reports: list[tuple[str, dict]],
    obs: ObstacleMap | None,
) -> dict:
    """Combine per-phase collision reports (each evaluated with its own ACM) into one unified report."""
    min_clr = 999.0
    worst_link = "none"
    worst_pt = None
    worst_frame = 0
    worst_phase = "none"
    checked_total = 0
    phase_summary: dict[str, dict] = {}
    frame_offset = 0

    for pname, rep in phase_reports:
        phase_summary[pname] = {
            "collision_free": bool(rep.get("collision_free", True)),
            "min_clearance_m": rep.get("min_clearance_m"),
            "worst_link": rep.get("worst_link"),
        }
        checked_total += int(rep.get("checked_frames", 0))
        clr = float(rep.get("min_clearance_m", 1.0))
        if clr < min_clr:
            min_clr = clr
            worst_link = str(rep.get("worst_link") or "none")
            worst_pt = rep.get("worst_obstacle_pt")
            wf = rep.get("worst_frame_idx")
            worst_frame = frame_offset + (int(wf) if wf is not None else 0)
            worst_phase = pname
        frame_offset += int(rep.get("_frame_count", 0))

    if min_clr >= 998.0:
        min_clr = 1.0
    return {
        "collision_free": min_clr >= 0.0,
        "min_clearance_m": round(float(min_clr), 4),
        "worst_frame_idx": worst_frame,
        "worst_phase": worst_phase,
        "worst_link": worst_link,
        "worst_obstacle_pt": worst_pt,
        "checked_frames": checked_total,
        "phase_checks": phase_summary,
        "obstacle_map": obs.summary() if obs is not None else None,
    }


def _compute_z_clearance(p_ref: np.ndarray, obs: ObstacleMap | None, lift_above: float) -> float:
    # Keep horizontal transit level with target waist height (avoid exaggerated overhead lifting)
    z_base = p_ref[2] + 0.02
    if obs is not None and obs.z_surface_m is not None:
        z_base = max(z_base, obs.z_surface_m + min(0.08, max(0.05, lift_above * 0.5)))
    return float(np.clip(z_base, 0.24, 0.42))


def _find_safe_transit(
    solver: X2ArmIKSolver,
    arm: str,
    q0: np.ndarray,
    p_target: np.ndarray,
    obs: ObstacleMap | None,
    z_clear: float,
    margin: float,
    hard_margin: float = 0.005,
) -> tuple[list[np.ndarray], np.ndarray, float]:
    """Stage 1: Enter waist-level retracted-elbow neutral pose (READY_PICK_ARM_POSE) when starting low,
    or glide horizontally at waist/target height before direct front approach — never swing sky-high."""
    side = 1.0 if arm == "left" else -1.0
    p0 = solver.fk_tcp(arm, q0)[:3, 3]
    active_slice = slice(0, 7) if arm == "left" else slice(7, 14)

    # First check: if starting from low hanging stow pose (z < 0.16m), smoothly transition active arm
    # through the waist-level retracted-elbow neutral ready pose first!
    q_ready = q0.copy()
    q_ready[active_slice] = np.asarray(READY_PICK_ARM_POSE[active_slice], dtype=np.float64)
    if p0[2] < 0.16:
        if obs is None:
            return [q_ready], q_ready, 0.05
        ok_r, clr_r, _, _ = solver._segment_clear(arm, q0, q_ready, obs, margin_m=margin, checks=6)
        if ok_r:
            return [q_ready], q_ready, clr_r

    x_obs_front = obs.x_front_edge_m if (obs and obs.x_front_edge_m is not None) else (p_target[0] - 0.14)
    x_safe_close = float(np.clip(min(x_obs_front - 0.02, p_target[0] - 0.12), 0.22, 0.34))

    candidates: list[tuple[list[np.ndarray], str]] = [
        # Waist-level horizontal staging right in front of the selected shoulder (matches W4 ready pose)
        ([np.array([x_safe_close, float(np.clip(p_target[1] + 0.04 * side, -0.32, 0.32)), z_clear], dtype=np.float64)], "inward"),
        ([np.array([x_safe_close, side * 0.18, z_clear], dtype=np.float64)], "elevated"),
        ([np.array([x_safe_close, side * 0.12, z_clear], dtype=np.float64)], "inward"),
        ([np.array([min(p0[0] + 0.06, x_safe_close), side * 0.24, z_clear], dtype=np.float64)], "elevated"),
        ([np.array([max(0.22, p0[0]), p0[1], z_clear], dtype=np.float64)], "inward"),
    ]

    best: tuple[list[np.ndarray], np.ndarray, float] | None = None
    for pts_seq, bias in candidates:
        q_cur = q0.copy()
        qs_all: list[np.ndarray] = []
        min_c = 999.0
        ok_seq = True
        for pt_c in pts_seq:
            qs, pe, clr, _, _ = solver.solve_cartesian_segment(
                arm, q_cur, pt_c, obs, safety_margin_m=margin, step_m=0.055,
                elevated_posture=True, posture_bias=bias, hard_margin_m=hard_margin,
                allow_rrt_fallback=False,
            )
            if not qs:
                ok_seq = False
                break
            qs_all.extend(qs)
            q_cur = qs[-1]
            min_c = min(min_c, clr)
        if not ok_seq or not qs_all:
            continue
        if best is None or min_c > best[2]:
            best = (qs_all, qs_all[-1], min_c)
        if min_c >= 0.02:
            return qs_all, qs_all[-1], min_c

    if best is not None:
        if obs is not None and (best[2] + margin) < hard_margin + 0.005:
            rrt_qs = solver.plan_joint_rrt_connect(arm, q0, best[1], obs, margin_m=hard_margin)
            if rrt_qs:
                return rrt_qs, rrt_qs[-1], hard_margin
        return best
    return [], q0, 0.0


def _append_arm_waypoints(
    waypoints: list[tuple[np.ndarray, float | None, float | None, float]],
    arm: str,
    qs: list[np.ndarray],
    claw_val: float | None,
    sub_min_dur: float = 0.22,
) -> None:
    cl = claw_val if arm == "left" else None
    cr = claw_val if arm == "right" else None
    for q in qs:
        waypoints.append((q, cl, cr, sub_min_dur))


def plan_grasp_sequence(
    cfg: dict,
    arm: str,
    point_base: list[float],
    q14_current: list[float],
    task_id: str | None = None,
    max_vel_override: float | None = None,
    obstacle_map: ObstacleMap | None = None,
    approach: str = "auto",
    via_points_base: list[list[float]] | None = None,
    stage: str = "full",
    waist_q: dict[str, float] | None = None,
    object_extents_m: list[float] | None = None,
) -> dict:
    """Multi-stage collision-free grasp planner with phase-separated ACM collision checking:
    Stage 1: Free-space transit to safe staging pose (strict full-cloud check on all 8 links)
    Stage 2: Multi-approach free-space pre-grasp search (strict full-cloud check on all 8 links)
    Stage 3: Controlled grasp entry & lift (arm body 100% strict; open fingertips allowed inside
             robot-centric grasp aperture above supporting-surface floor guard)
    Stage 4: Free-space retract (strict full-cloud check on all 8 links)
    """
    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    tr = cfg["trajectory"]
    claw_cfg = cfg["omnipicker_claw"]
    ca_enabled, margin, hard_margin, lift_above, fail_closed = _collision_cfg(cfg)
    obs = obstacle_map if (ca_enabled and obstacle_map is not None and obstacle_map.voxels.shape[0] > 0) else None

    p_grasp = np.array(point_base, dtype=np.float64)
    grasp_acm = _make_contact_allowance(cfg, p_grasp, obs, object_extents_m=object_extents_m)
    q0 = np.array(clamp_q14_to_urdf(q14_current), dtype=np.float64)
    p0 = solver.fk_tcp(arm, q0)[:3, 3]
    side = 1.0 if arm == "left" else -1.0
    z_clear = _compute_z_clearance(p_grasp, obs, lift_above)
    lift_h = float(tr["lift_height_m"])
    p_lift = np.array([p_grasp[0], p_grasp[1], max(p_grasp[2] + lift_h, z_clear - 0.02)], dtype=np.float64)
    p_lift[2] = min(0.62, p_lift[2])

    # Stage 1: Safe tabletop-clearing transit (runs BEFORE via_points_base too if arm starts below tabletop!)
    qs_transit: list[np.ndarray] = []
    q_transit = q0.copy()
    clr_transit = 1.0
    if p0[2] < 0.16 or (obs is not None and p0[2] < z_clear - 0.05):
        qs_transit, q_transit, clr_transit = _find_safe_transit(
            solver, arm, q0, p_grasp, obs, z_clear, margin, hard_margin=hard_margin
        )
    if via_points_base:
        q_prev_v = q_transit.copy()
        for vp in via_points_base:
            p_v = np.array(vp, dtype=np.float64)
            qsv, _, clrv, _, _ = solver.solve_cartesian_segment(
                arm, q_prev_v, p_v, obs, safety_margin_m=margin, step_m=0.05,
                elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
            )
            if qsv:
                qs_transit.extend(qsv)
                q_prev_v = qsv[-1]
                clr_transit = min(clr_transit, clrv)
        q_transit = q_prev_v

    # Stage 2 & 3: Horizontal front-first pre-grasp candidates (plus slight elevated front standoff
    # so short/flat objects sitting directly on a surface always have a clean free-space pre_grasp).
    # Account for object front-to-back depth so pre_grasp always sits cleanly in front of the front wall!
    backoff = float(tr["pre_grasp_backoff_m"])
    if isinstance(object_extents_m, (list, tuple)) and len(object_extents_m) == 3:
        try:
            obj_dx = float(object_extents_m[0])
            if 0.01 <= obj_dx <= 0.35:
                backoff = max(backoff, min(0.16, 0.5 * obj_dx + 0.075))
        except (TypeError, ValueError):
            pass
    pre_z_floor = (float(obs.z_surface_m) + 0.030) if (obs is not None and obs.z_surface_m is not None) else None

    def _safe_pre(pt: np.ndarray) -> np.ndarray:
        out_pt = pt.copy()
        if pre_z_floor is not None and out_pt[2] < pre_z_floor:
            out_pt[2] = pre_z_floor
        return out_pt

    all_candidates: list[tuple[str, np.ndarray, str]] = [
        ("direct_front", _safe_pre(p_grasp + np.array([-backoff, 0.0, 0.0])), "elevated"),
        ("level_front_slight_up", _safe_pre(p_grasp + np.array([-backoff, 0.0, 0.025])), "elevated"),
        ("angled_front_above", _safe_pre(p_grasp + np.array([-backoff, 0.0, 0.055])), "elevated"),
        ("level_front_inward", _safe_pre(p_grasp + np.array([-backoff, -0.035 * side, 0.02])), "inward"),
        ("level_front_outward", _safe_pre(p_grasp + np.array([-backoff, 0.05 * side, 0.02])), "elevated"),
        ("outer_side_level", _safe_pre(p_grasp + np.array([-max(0.06, backoff - 0.02), 0.085 * side, 0.03])), "elevated"),
    ]
    app_norm = (approach or "auto").strip().lower()
    if app_norm == "inward":
        pre_candidates = [c for c in all_candidates if c[0] in ("level_front_inward", "direct_front", "level_front_slight_up", "angled_front_above")]
    elif app_norm == "outward":
        pre_candidates = [c for c in all_candidates if c[0] in ("level_front_outward", "outer_side_level", "direct_front", "angled_front_above")]
    elif app_norm == "front":
        pre_candidates = [c for c in all_candidates if c[0] in ("direct_front", "level_front_slight_up", "angled_front_above", "level_front_inward")]
    else:
        pre_candidates = all_candidates

    best_plan = None
    last_ik_err = 0.0
    pre_only = (stage or "full").strip().lower() == "pre_grasp"

    for label, p_pre, bias in pre_candidates:
        # Free-space transit -> pre_grasp: STRICT full-cloud check on all 8 links (contact_allowance=None)
        qs_pre, err_pre, clr_pre, link_pre, pt_pre = solver.solve_cartesian_segment(
            arm, q_transit, p_pre, obs, safety_margin_m=margin, step_m=0.045,
            elevated_posture=True, posture_bias=bias, hard_margin_m=hard_margin,
            allow_rrt_fallback=False, contact_allowance=None,
        )
        if not qs_pre:
            last_ik_err = err_pre
            continue
        q_pre = qs_pre[-1]

        # Controlled grasp entry pre_grasp -> grasp: arm body 100% strict + fingertip contact ACM
        qs_grasp, err_grasp, clr_grasp, link_grasp, pt_grasp = solver.solve_cartesian_segment(
            arm, q_pre, p_grasp, obs, safety_margin_m=margin, step_m=0.03,
            elevated_posture=True, posture_bias=bias, hard_margin_m=hard_margin,
            allow_rrt_fallback=False, contact_allowance=grasp_acm,
        )
        if not qs_grasp:
            last_ik_err = err_grasp
            continue
        q_grasp = qs_grasp[-1]

        # Initial lift off surface: arm body 100% strict + fingertip contact ACM
        qs_lift, err_lift, clr_lift, link_lift, pt_lift = solver.solve_cartesian_segment(
            arm, q_grasp, p_lift, obs, safety_margin_m=margin, step_m=0.035,
            elevated_posture=True, posture_bias=bias, hard_margin_m=hard_margin,
            allow_rrt_fallback=False, contact_allowance=grasp_acm,
        )
        if not qs_lift:
            last_ik_err = err_lift
            continue

        # Retract after picking up object: arm body 100% strict + grasp_acm excludes only the
        # stale pre-grasp ghost voxels of the object that has just been lifted off the surface!
        qs_retract, _, clr_ret, link_ret, pt_ret = solver.solve_cartesian_segment(
            arm, qs_lift[-1], solver.fk_tcp(arm, q_transit)[:3, 3], obs, safety_margin_m=margin, step_m=0.05,
            elevated_posture=True, posture_bias=bias, hard_margin_m=hard_margin,
            allow_rrt_fallback=False, contact_allowance=grasp_acm,
        )
        if not qs_retract:
            qs_retract = [q_transit]
            clr_ret = clr_transit

        if pre_only:
            rank_clr = min(clr_transit, clr_pre)
            tie_clr = min(clr_grasp, clr_lift, clr_ret)
        else:
            rank_clr = min(clr_transit, clr_pre, clr_grasp, clr_lift, clr_ret)
            tie_clr = clr_pre

        worst_link, worst_pt = link_pre, pt_pre
        for c_v, l_v, p_v in ((clr_grasp, link_grasp, pt_grasp), (clr_lift, link_lift, pt_lift), (clr_ret, link_ret, pt_ret)):
            if c_v <= rank_clr + 1e-6:
                worst_link, worst_pt = l_v, p_v

        cand_info = ((rank_clr, tie_clr), label, qs_pre, qs_grasp, qs_lift, qs_retract, err_pre, err_grasp, err_lift, worst_link, worst_pt)
        if best_plan is None or cand_info[0] > best_plan[0]:
            best_plan = cand_info
        if obs is None or rank_clr >= 0.015:
            break

    if best_plan is None:
        raise RuntimeError(f"ik_not_converged:grasp:pos_err={last_ik_err:.4f}m,target={p_grasp.round(3).tolist()}")

    (
        (best_rank_clr, _),
        chosen_approach,
        qs_pre,
        qs_grasp,
        qs_lift,
        qs_retract,
        e_pre,
        e_grasp,
        e_lift,
        _,
        _,
    ) = best_plan

    # If winning candidate still grazes hard margin on free-space transit/retract segments, run fast RRT-Connect detour
    if obs is not None and (best_rank_clr + margin) < hard_margin + 0.005:
        if qs_pre:
            ok_p, _, _, _ = solver._segment_clear(arm, q_transit, qs_pre[-1], obs, hard_margin, checks=5, contact_allowance=None)
            if not ok_p:
                rrt_p = solver.plan_joint_rrt_connect(arm, q_transit, qs_pre[-1], obs, hard_margin, contact_allowance=None)
                if rrt_p:
                    qs_pre = rrt_p
        if qs_retract and not pre_only:
            ok_r, _, _, _ = solver._segment_clear(arm, qs_lift[-1], qs_retract[-1], obs, hard_margin, checks=5, contact_allowance=grasp_acm)
            if not ok_r:
                rrt_r = solver.plan_joint_rrt_connect(arm, qs_lift[-1], qs_retract[-1], obs, hard_margin, contact_allowance=grasp_acm)
                if rrt_r:
                    qs_retract = rrt_r

    fps = float(tr["fps"])
    max_vel = float(max_vel_override if max_vel_override is not None else tr["default_max_vel_rad_s"])
    c_open = float(claw_cfg["open_value"])
    c_close = float(claw_cfg["close_value"])
    cl_open = c_open if arm == "left" else None
    cr_open = c_open if arm == "right" else None
    cl_close = c_close if arm == "left" else None
    cr_close = c_close if arm == "right" else None

    def _build_phase_sequences(vel: float):
        wp_full: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl_open, cr_open, 0.0)]
        _append_arm_waypoints(wp_full, arm, qs_transit, c_open, sub_min_dur=0.28)
        _append_arm_waypoints(wp_full, arm, qs_pre, c_open, sub_min_dur=0.24)
        _append_arm_waypoints(wp_full, arm, qs_grasp, c_open, sub_min_dur=0.25)
        wp_full.append((qs_grasp[-1], cl_close, cr_close, float(tr["grasp_hold_s"])))
        _append_arm_waypoints(wp_full, arm, qs_lift, c_close, sub_min_dur=0.26)
        _append_arm_waypoints(wp_full, arm, qs_retract, c_close, sub_min_dur=0.30)
        s_full, dur_full = build_sequence_from_waypoints(wp_full, fps=fps, max_vel=vel, task_id=task_id)

        wp_pre: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl_open, cr_open, 0.0)]
        _append_arm_waypoints(wp_pre, arm, qs_transit, c_open, sub_min_dur=0.28)
        _append_arm_waypoints(wp_pre, arm, qs_pre, c_open, sub_min_dur=0.24)
        s_pre, _ = build_sequence_from_waypoints(wp_pre, fps=fps, max_vel=vel)

        q_pre_end = qs_pre[-1]
        wp_g: list[tuple[np.ndarray, float | None, float | None, float]] = [(q_pre_end, cl_open, cr_open, 0.0)]
        _append_arm_waypoints(wp_g, arm, qs_grasp, c_open, sub_min_dur=0.25)
        s_g, _ = build_sequence_from_waypoints(wp_g, fps=fps, max_vel=vel)

        wp_gl: list[tuple[np.ndarray, float | None, float | None, float]] = [(q_pre_end, cl_open, cr_open, 0.0)]
        _append_arm_waypoints(wp_gl, arm, qs_grasp, c_open, sub_min_dur=0.25)
        wp_gl.append((qs_grasp[-1], cl_close, cr_close, float(tr["grasp_hold_s"])))
        _append_arm_waypoints(wp_gl, arm, qs_lift, c_close, sub_min_dur=0.26)
        s_gl, _ = build_sequence_from_waypoints(wp_gl, fps=fps, max_vel=vel)

        wp_ret: list[tuple[np.ndarray, float | None, float | None, float]] = [(qs_lift[-1], cl_close, cr_close, 0.0)]
        _append_arm_waypoints(wp_ret, arm, qs_retract, c_close, sub_min_dur=0.30)
        s_ret, _ = build_sequence_from_waypoints(wp_ret, fps=fps, max_vel=vel)
        return s_full, dur_full, s_pre, s_g, s_gl, s_ret

    seq_req, total_dur, seq_to_pre, seq_pre_to_grasp, seq_grasp_lift, seq_retract = _build_phase_sequences(max_vel)

    def _eval_phase_checks(chk_margin: float) -> tuple[dict, dict]:
        rep_pre = solver.checker.check_trajectory(
            arm, seq_to_pre["frames"], obs, margin_m=chk_margin, stride=2, contact_allowance=None
        )
        rep_pre["_frame_count"] = len(seq_to_pre["frames"])
        rep_gl = solver.checker.check_trajectory(
            arm, seq_grasp_lift["frames"], obs, margin_m=chk_margin, stride=2, contact_allowance=grasp_acm
        )
        rep_gl["_frame_count"] = len(seq_grasp_lift["frames"])
        rep_ret = solver.checker.check_trajectory(
            arm, seq_retract["frames"], obs, margin_m=chk_margin, stride=2, contact_allowance=grasp_acm
        )
        rep_ret["_frame_count"] = len(seq_retract["frames"])
        if pre_only:
            merged = _merge_phase_collision_reports([("pre_grasp", rep_pre)], obs)
            merged["grasp_phase_advisory"] = {
                "collision_free": bool(rep_gl.get("collision_free", True)),
                "min_clearance_m": rep_gl.get("min_clearance_m"),
                "worst_link": rep_gl.get("worst_link"),
                "worst_obstacle_pt": rep_gl.get("worst_obstacle_pt"),
            }
            return merged, rep_gl
        merged = _merge_phase_collision_reports(
            [("pre_grasp", rep_pre), ("grasp_lift", rep_gl), ("retract", rep_ret)], obs
        )
        return merged, rep_gl

    col_report, _ = _eval_phase_checks(margin)
    soft_margin_warning = False
    if obs is not None and fail_closed and not col_report["collision_free"]:
        col_hard, _ = _eval_phase_checks(hard_margin)
        if not col_hard["collision_free"]:
            raise CollisionBlockedError(
                _build_collision_error_payload(
                    "grasp", arm, p_grasp, p0, col_hard, obs,
                    approach_tried=chosen_approach, hard_margin_m=hard_margin,
                )
            )
        # Physically collision-free (>5mm actual clearance) but inside 25mm soft margin -> slow down cautiously!
        soft_margin_warning = True
        cautious_vel = min(max_vel, 0.35)
        if cautious_vel < max_vel - 1e-3:
            seq_req, total_dur, seq_to_pre, seq_pre_to_grasp, seq_grasp_lift, seq_retract = _build_phase_sequences(cautious_vel)
        col_report["collision_free"] = True
        col_report["soft_margin_warning"] = True
        col_report["actual_physical_clearance_m"] = round(float(col_hard["min_clearance_m"]) + hard_margin, 4)

    eff_vel = min(max_vel, 0.35) if soft_margin_warning else max_vel
    q_pre_end = qs_pre[-1]

    return {
        "ok": True,
        "mode": "grasp",
        "stage": stage,
        "arm": arm,
        "ik_diagnostics": {
            "approach": chosen_approach,
            "z_clearance_m": round(z_clear, 4),
            "pre_grasp_pos_err_m": round(e_pre, 5),
            "grasp_pos_err_m": round(e_grasp, 5),
            "lift_pos_err_m": round(e_lift, 5),
            "soft_margin_warning": soft_margin_warning,
            "total_duration_s": round(total_dur, 3),
            "frame_count": len(seq_req["frames"]),
            "collision_check": col_report,
        },
        "sequence_request": seq_req,
        "phases": {
            "to_pre_grasp_seq": seq_to_pre,
            "pre_to_grasp_seq": seq_pre_to_grasp,
            "q_pre_grasp": [round(float(v), 5) for v in q_pre_end],
            "p_pre_grasp": [round(float(v), 5) for v in solver.fk_tcp(arm, q_pre_end)[:3, 3]],
            "q_grasp": [round(float(v), 5) for v in qs_grasp[-1]],
            "p_grasp": [round(float(v), 5) for v in p_grasp],
            "qs_lift": [[round(float(v), 5) for v in q] for q in qs_lift],
            "qs_retract": [[round(float(v), 5) for v in q] for q in qs_retract],
            "effective_max_vel": round(float(eff_vel), 4),
            "c_open": c_open,
            "c_close": c_close,
            "grasp_hold_s": float(tr["grasp_hold_s"]),
        },
    }


def plan_place_sequence(
    cfg: dict,
    arm: str,
    point_base: list[float],
    q14_current: list[float],
    task_id: str | None = None,
    max_vel_override: float | None = None,
    obstacle_map: ObstacleMap | None = None,
    waist_q: dict[str, float] | None = None,
) -> dict:
    """Multi-stage collision-free place planner:
    Stage 1: Move above place point at high clearance (z >= z_clear)
    Stage 2: Vertical Cartesian descent to place point
    Stage 3: Open claw and hold
    Stage 4: Vertical Cartesian lift back above z_clear
    Stage 5: Retract safely to high-clearance transit pose
    """
    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    tr = cfg["trajectory"]
    claw_cfg = cfg["omnipicker_claw"]
    ca_enabled, margin, hard_margin, lift_above, fail_closed = _collision_cfg(cfg)
    obs = obstacle_map if (ca_enabled and obstacle_map is not None and obstacle_map.voxels.shape[0] > 0) else None

    p_place = np.array(point_base, dtype=np.float64)
    place_acm = _make_contact_allowance(cfg, p_place, obs)
    q0 = np.array(clamp_q14_to_urdf(q14_current), dtype=np.float64)
    z_clear = _compute_z_clearance(p_place, obs, lift_above)
    p_above = np.array([p_place[0], p_place[1], max(p_place[2] + 0.12, z_clear)], dtype=np.float64)
    p_above[2] = min(0.60, p_above[2])

    # Stage 1: Ensure arm rises to z_clear first if currently low, then moves horizontally to p_above (strict!)
    p0 = solver.fk_tcp(arm, q0)[:3, 3]
    qs_rise: list[np.ndarray] = []
    q_high = q0.copy()
    if p0[2] < z_clear - 0.04:
        qs_rise, q_high, _ = _find_safe_transit(solver, arm, q0, p_place, obs, z_clear, margin, hard_margin=hard_margin)

    qs_above, e_above, _, _, _ = solver.solve_cartesian_segment(
        arm, q_high, p_above, obs, safety_margin_m=margin, step_m=0.045,
        elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
        contact_allowance=None,
    )
    if not qs_above:
        raise RuntimeError(f"ik_not_converged:place_above:pos_err={e_above:.4f}m")
    q_above = qs_above[-1]

    # Stage 2: Vertical descent to place point (arm body strict + fingertip contact ACM with floor guard)
    qs_down, e_down, _, _, _ = solver.solve_cartesian_segment(
        arm, q_above, p_place, obs, safety_margin_m=margin, step_m=0.03,
        elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
        contact_allowance=place_acm,
    )
    if not qs_down:
        raise RuntimeError(f"ik_not_converged:place_descend:pos_err={e_down:.4f}m")
    q_down = qs_down[-1]

    # Stage 4: Vertical lift back to p_above after releasing object
    qs_up, e_up, _, _, _ = solver.solve_cartesian_segment(
        arm, q_down, p_above, obs, safety_margin_m=margin, step_m=0.035,
        elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
        contact_allowance=place_acm,
    )
    if not qs_up:
        qs_up = [q_above]

    # Stage 5: Safe high-clearance retract (strict!)
    qs_back, _, _, _, _ = solver.solve_cartesian_segment(
        arm, qs_up[-1], solver.fk_tcp(arm, q_high)[:3, 3], obs, safety_margin_m=margin, step_m=0.05,
        elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
        contact_allowance=None,
    )
    if not qs_back:
        qs_back = [q_high]

    fps = float(tr["fps"])
    max_vel = float(max_vel_override if max_vel_override is not None else tr["default_max_vel_rad_s"])
    c_open = float(claw_cfg["open_value"])
    c_close = float(claw_cfg["close_value"])
    cl_open = c_open if arm == "left" else None
    cr_open = c_open if arm == "right" else None
    cl_close = c_close if arm == "left" else None
    cr_close = c_close if arm == "right" else None

    def _build_place_seqs(vel: float):
        wps_all: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl_close, cr_close, 0.0)]
        _append_arm_waypoints(wps_all, arm, qs_rise, c_close, sub_min_dur=0.25)
        _append_arm_waypoints(wps_all, arm, qs_above, c_close, sub_min_dur=0.25)
        _append_arm_waypoints(wps_all, arm, qs_down, c_close, sub_min_dur=0.28)
        wps_all.append((q_down, cl_open, cr_open, 0.55))
        _append_arm_waypoints(wps_all, arm, qs_up, c_open, sub_min_dur=0.28)
        _append_arm_waypoints(wps_all, arm, qs_back, c_open, sub_min_dur=0.28)
        s_all, d_all = build_sequence_from_waypoints(wps_all, fps=fps, max_vel=vel, task_id=task_id)

        wps_t: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl_close, cr_close, 0.0)]
        _append_arm_waypoints(wps_t, arm, qs_rise, c_close, sub_min_dur=0.25)
        _append_arm_waypoints(wps_t, arm, qs_above, c_close, sub_min_dur=0.25)
        s_t, _ = build_sequence_from_waypoints(wps_t, fps=fps, max_vel=vel)

        wps_c: list[tuple[np.ndarray, float | None, float | None, float]] = [(q_above, cl_close, cr_close, 0.0)]
        _append_arm_waypoints(wps_c, arm, qs_down, c_close, sub_min_dur=0.28)
        wps_c.append((q_down, cl_open, cr_open, 0.55))
        _append_arm_waypoints(wps_c, arm, qs_up, c_open, sub_min_dur=0.28)
        s_c, _ = build_sequence_from_waypoints(wps_c, fps=fps, max_vel=vel)

        wps_b: list[tuple[np.ndarray, float | None, float | None, float]] = [(qs_up[-1], cl_open, cr_open, 0.0)]
        _append_arm_waypoints(wps_b, arm, qs_back, c_open, sub_min_dur=0.28)
        s_b, _ = build_sequence_from_waypoints(wps_b, fps=fps, max_vel=vel)
        return s_all, d_all, s_t, s_c, s_b

    seq_req, total_dur, seq_transit, seq_contact, seq_back = _build_place_seqs(max_vel)

    def _eval_place_checks(chk_margin: float) -> dict:
        r_t = solver.checker.check_trajectory(arm, seq_transit["frames"], obs, margin_m=chk_margin, stride=2, contact_allowance=None)
        r_t["_frame_count"] = len(seq_transit["frames"])
        r_c = solver.checker.check_trajectory(arm, seq_contact["frames"], obs, margin_m=chk_margin, stride=2, contact_allowance=place_acm)
        r_c["_frame_count"] = len(seq_contact["frames"])
        r_b = solver.checker.check_trajectory(arm, seq_back["frames"], obs, margin_m=chk_margin, stride=2, contact_allowance=None)
        r_b["_frame_count"] = len(seq_back["frames"])
        return _merge_phase_collision_reports([("transit_above", r_t), ("place_contact", r_c), ("retract", r_b)], obs)

    col_report = _eval_place_checks(margin)
    soft_margin_warning = False
    if obs is not None and fail_closed and not col_report["collision_free"]:
        col_hard = _eval_place_checks(hard_margin)
        if not col_hard["collision_free"]:
            raise CollisionBlockedError(
                _build_collision_error_payload("place", arm, p_place, p0, col_hard, obs, hard_margin_m=hard_margin)
            )
        soft_margin_warning = True
        cautious_vel = min(max_vel, 0.35)
        if cautious_vel < max_vel - 1e-3:
            seq_req, total_dur, seq_transit, seq_contact, seq_back = _build_place_seqs(cautious_vel)
        col_report["collision_free"] = True
        col_report["soft_margin_warning"] = True
        col_report["actual_physical_clearance_m"] = round(float(col_hard["min_clearance_m"]) + hard_margin, 4)

    return {
        "ok": True,
        "mode": "place",
        "arm": arm,
        "ik_diagnostics": {
            "z_clearance_m": round(z_clear, 4),
            "above_pos_err_m": round(e_above, 5),
            "place_pos_err_m": round(e_down, 5),
            "lift_pos_err_m": round(e_up, 5),
            "soft_margin_warning": soft_margin_warning,
            "total_duration_s": round(total_dur, 3),
            "frame_count": len(seq_req["frames"]),
            "collision_check": col_report,
        },
        "sequence_request": seq_req,
    }


def _is_safe_escape_trajectory(
    checker: ArmCollisionChecker,
    arm: str,
    frames: list[dict],
    obs: ObstacleMap,
    hard_margin: float,
    contact_allowance: GraspContactAllowance | None = None,
) -> tuple[bool, float, float]:
    """Allow an escape trajectory when frame[0] is already grazing an obstacle (e.g. arm resting
    near the box after grasping/sagging), PROVIDED clearance never worsens significantly and the
    arm exits into strictly collision-free space (final clearance >= 0)."""
    if len(frames) < 2:
        return False, -1.0, -1.0
    q0 = np.asarray(frames[0]["arm_pos"], dtype=np.float64)
    _, clr0, _, _ = checker.check_pose(arm, q0, obs, margin_m=hard_margin, contact_allowance=contact_allowance)
    if clr0 >= 0.0:
        return False, clr0, clr0

    n = len(frames)
    indices = list(range(0, n, 2))
    if (n - 1) not in indices:
        indices.append(n - 1)

    exited_graze = False
    min_after_exit = 999.0
    clr_end = clr0
    for fi in indices:
        qf = np.asarray(frames[fi]["arm_pos"], dtype=np.float64)
        _, clr, _, _ = checker.check_pose(arm, qf, obs, margin_m=hard_margin, contact_allowance=contact_allowance)
        clr_end = clr
        if clr < clr0 - 0.008:
            # Moving deeper into obstacle -> strictly forbidden!
            return False, clr0, clr_end
        if exited_graze:
            min_after_exit = min(min_after_exit, clr)
        elif clr >= 0.0:
            exited_graze = True

    ok_escape = bool(exited_graze and clr_end >= 0.0 and min_after_exit >= -0.002)
    return ok_escape, clr0, clr_end


def plan_reach_sequence(
    cfg: dict,
    arm: str,
    point_base: list[float] | None,
    delta_base: list[float] | None,
    q14_current: list[float],
    claw_target: float | None = None,
    task_id: str | None = None,
    max_vel_override: float | None = None,
    obstacle_map: ObstacleMap | None = None,
    via_points_base: list[list[float]] | None = None,
    waist_q: dict[str, float] | None = None,
) -> dict:
    """Solve collision-aware single-arm IK to reach an absolute base_link point, relative delta,
    or explicit multi-waypoint path via `via_points_base`."""
    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    tr = cfg["trajectory"]
    ca_enabled, margin, hard_margin, lift_above, fail_closed = _collision_cfg(cfg)
    obs = obstacle_map if (ca_enabled and obstacle_map is not None and obstacle_map.voxels.shape[0] > 0) else None

    q0 = np.array(clamp_q14_to_urdf(q14_current), dtype=np.float64)
    p_cur = solver.fk_tcp(arm, q0)[:3, 3]
    if point_base is not None:
        p_goal = np.array(point_base, dtype=np.float64)
    elif delta_base is not None:
        p_goal = p_cur + np.array(delta_base, dtype=np.float64)
    else:
        raise RuntimeError("point_base_or_delta_required")

    # When reaching with an open gripper (e.g. eye-in-hand micro-alignment onto a target object),
    # allow open fingertips inside the local target contact envelope while keeping arm body links
    # 100% strictly collision-checked and enforcing the supporting-surface floor guard.
    open_gripper_reach = (claw_target is None) or (float(claw_target) >= 0.5)
    reach_acm = _make_contact_allowance(cfg, p_goal, obs) if (obs is not None and open_gripper_reach) else None

    used_detour = False
    chosen_qs: list[np.ndarray] = []
    chosen_pe = 999.0

    if via_points_base:
        q_prev = q0.copy()
        all_pts = list(via_points_base) + [p_goal.tolist()]
        for idx_wp, pt in enumerate(all_pts):
            p_wp = np.array(pt, dtype=np.float64)
            seg_acm = reach_acm if idx_wp == (len(all_pts) - 1) else None
            q_seg, pe_seg, _, _, _ = solver.solve_cartesian_segment(
                arm, q_prev, p_wp, obs, safety_margin_m=margin, step_m=0.045,
                elevated_posture=(obs is not None), posture_bias="inward", hard_margin_m=hard_margin,
                contact_allowance=seg_acm,
            )
            if not q_seg:
                chosen_qs = []
                chosen_pe = pe_seg
                break
            chosen_qs.extend(q_seg)
            q_prev = q_seg[-1]
            chosen_pe = pe_seg
        used_detour = True
    else:
        # Try direct Cartesian substepped path first (with inward repulsion when obs present)
        qs_direct, pe_direct, clr_direct, _, _ = solver.solve_cartesian_segment(
            arm, q0, p_goal, obs, safety_margin_m=margin, step_m=0.045,
            elevated_posture=(obs is not None), posture_bias=("inward" if obs is not None else None),
            hard_margin_m=hard_margin, contact_allowance=reach_acm,
        )
        chosen_qs = qs_direct
        chosen_pe = pe_direct

        # If direct path collides with obstacles, automatically route over high-clearance z_clear!
        if obs is not None and (not qs_direct or clr_direct < 0.0):
            z_clear = _compute_z_clearance(p_goal, obs, lift_above)
            qs_tr, q_tr, _ = _find_safe_transit(solver, arm, q0, p_goal, obs, z_clear, margin, hard_margin=hard_margin)
            p_over = np.array([p_goal[0], p_goal[1], max(p_goal[2] + 0.08, z_clear)], dtype=np.float64)
            p_over[2] = min(0.60, p_over[2])
            qs_ov, _, _, _, _ = solver.solve_cartesian_segment(
                arm, q_tr, p_over, obs, safety_margin_m=margin, step_m=0.045,
                elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
                contact_allowance=None,
            )
            q_seed_goal = qs_ov[-1] if qs_ov else q_tr
            qs_fin, pe_fin, _, _, _ = solver.solve_cartesian_segment(
                arm, q_seed_goal, p_goal, obs, safety_margin_m=margin, step_m=0.035,
                elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
                contact_allowance=reach_acm,
            )
            if qs_fin:
                chosen_qs = qs_tr + qs_ov + qs_fin
                chosen_pe = pe_fin
                used_detour = True

    if not chosen_qs:
        raise RuntimeError(f"ik_not_converged:reach:pos_err={chosen_pe:.4f}m,target={p_goal.round(3).tolist()}")

    fps = float(tr["fps"])
    max_vel = float(max_vel_override if max_vel_override is not None else tr["default_max_vel_rad_s"])
    cl = claw_target if arm == "left" else None
    cr = claw_target if arm == "right" else None
    waypoints: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl, cr, 0.0)]
    _append_arm_waypoints(waypoints, arm, chosen_qs, claw_target, sub_min_dur=0.28)
    seq_req, total_dur = build_sequence_from_waypoints(waypoints, fps=fps, max_vel=max_vel, task_id=task_id)

    col_report = solver.checker.check_trajectory(
        arm, seq_req["frames"], obs, margin_m=margin, stride=2, contact_allowance=reach_acm
    )
    soft_margin_warning = False
    if obs is not None and fail_closed and not col_report["collision_free"]:
        col_hard = solver.checker.check_trajectory(
            arm, seq_req["frames"], obs, margin_m=hard_margin, stride=2, contact_allowance=reach_acm
        )
        if not col_hard["collision_free"]:
            ok_esc, clr0, clr_end = _is_safe_escape_trajectory(
                solver.checker, arm, seq_req["frames"], obs, hard_margin, contact_allowance=reach_acm
            )
            if not ok_esc:
                raise CollisionBlockedError(
                    _build_collision_error_payload("reach", arm, p_goal, p_cur, col_hard, obs, hard_margin_m=hard_margin)
                )
            col_report["escape_from_initial_graze"] = True
            col_report["initial_clearance_m"] = round(float(clr0), 4)
            col_report["final_clearance_m"] = round(float(clr_end), 4)
        soft_margin_warning = True
        cautious_vel = min(max_vel, 0.35)
        if cautious_vel < max_vel - 1e-3:
            seq_req, total_dur = build_sequence_from_waypoints(waypoints, fps=fps, max_vel=cautious_vel, task_id=task_id)
        col_report["collision_free"] = True
        col_report["soft_margin_warning"] = True
        col_report["actual_physical_clearance_m"] = round(float(col_hard["min_clearance_m"]) + hard_margin, 4)

    return {
        "ok": True,
        "mode": "reach",
        "arm": arm,
        "tcp_start_base_m": [round(float(v), 4) for v in p_cur],
        "tcp_target_base_m": [round(float(v), 4) for v in p_goal],
        "ik_diagnostics": {
            "used_high_clearance_detour": used_detour,
            "reach_pos_err_m": round(chosen_pe, 5),
            "reach_rot_err_rad": 0.0,
            "soft_margin_warning": soft_margin_warning,
            "total_duration_s": round(total_dur, 3),
            "frame_count": len(seq_req["frames"]),
            "collision_check": col_report,
        },
        "sequence_request": seq_req,
    }


def plan_gesture_sequence(
    cfg: dict,
    gesture: str,
    q14_current: list[float],
    task_id: str | None = None,
    max_vel_override: float | None = None,
) -> dict:
    """Generate URDF-safe min-jerk sequence for common upper-body hand/arm gestures."""
    tr = cfg["trajectory"]
    fps = float(tr["fps"])
    max_vel = float(max_vel_override if max_vel_override is not None else tr["default_max_vel_rad_s"])
    q0 = np.array(clamp_q14_to_urdf(q14_current), dtype=np.float64)

    def arm_with(base: np.ndarray, side: str, vals7: list[float]) -> np.ndarray:
        out = base.copy()
        for idx, v in enumerate(vals7):
            lo, hi = ARM_URDF_LIMITS[(0 if side == "left" else 7) + idx]
            out[(0 if side == "left" else 7) + idx] = float(np.clip(v, lo + 0.03, hi - 0.03))
        return out

    g = gesture.strip().lower()
    arm_label = "both"
    if g == "stow":
        waypoints = [(q0, None, None, 0.0), (np.array(STOW_ARM_POSE), None, None, 0.8)]
    elif g == "ready_pick":
        waypoints = [(q0, None, None, 0.0), (np.array(READY_PICK_ARM_POSE), 1.0, 1.0, 0.8)]
    elif g == "raise_right":
        arm_label = "right"
        q_up = arm_with(q0, "right", [-0.95, -0.25, 0.0, -1.35, 0.0, 0.0, 0.0])
        waypoints = [(q0, None, None, 0.0), (q_up, None, 1.0, 0.9)]
    elif g == "raise_left":
        arm_label = "left"
        q_up = arm_with(q0, "left", [-0.95, 0.25, 0.0, -1.35, 0.0, 0.0, 0.0])
        waypoints = [(q0, None, None, 0.0), (q_up, 1.0, None, 0.9)]
    elif g == "raise_both":
        q_up = arm_with(arm_with(q0, "left", [-0.90, 0.22, 0.0, -1.35, 0.0, 0.0, 0.0]), "right", [-0.90, -0.22, 0.0, -1.35, 0.0, 0.0, 0.0])
        waypoints = [(q0, None, None, 0.0), (q_up, 1.0, 1.0, 0.9)]
    elif g == "wave_right":
        arm_label = "right"
        q_mid = arm_with(q0, "right", [-1.05, -0.35, -0.15, -1.55, 0.0, 0.0, 0.0])
        q_w1 = arm_with(q0, "right", [-1.05, -0.55, -0.35, -1.55, 0.0, 0.0, 0.0])
        q_w2 = arm_with(q0, "right", [-1.05, -0.20, 0.15, -1.55, 0.0, 0.0, 0.0])
        waypoints = [
            (q0, None, None, 0.0),
            (q_mid, None, 1.0, 0.8),
            (q_w1, None, 1.0, 0.5),
            (q_w2, None, 1.0, 0.5),
            (q_w1, None, 1.0, 0.5),
            (q_mid, None, 1.0, 0.5),
            (np.array(STOW_ARM_POSE), None, 1.0, 0.9),
        ]
    elif g == "wave_left":
        arm_label = "left"
        q_mid = arm_with(q0, "left", [-1.05, 0.35, 0.15, -1.55, 0.0, 0.0, 0.0])
        q_w1 = arm_with(q0, "left", [-1.05, 0.55, 0.35, -1.55, 0.0, 0.0, 0.0])
        q_w2 = arm_with(q0, "left", [-1.05, 0.20, -0.15, -1.55, 0.0, 0.0, 0.0])
        waypoints = [
            (q0, None, None, 0.0),
            (q_mid, 1.0, None, 0.8),
            (q_w1, 1.0, None, 0.5),
            (q_w2, 1.0, None, 0.5),
            (q_w1, 1.0, None, 0.5),
            (q_mid, 1.0, None, 0.5),
            (np.array(STOW_ARM_POSE), 1.0, None, 0.9),
        ]
    elif g == "handshake_right":
        arm_label = "right"
        q_hs = arm_with(q0, "right", [-0.55, -0.10, 0.0, -1.10, 0.0, 0.0, 0.0])
        waypoints = [(q0, None, None, 0.0), (q_hs, None, 0.8, 0.9)]
    elif g == "open_arms":
        q_open = arm_with(arm_with(q0, "left", [-0.25, 0.65, 0.0, -0.85, 0.0, 0.0, 0.0]), "right", [-0.25, -0.65, 0.0, -0.85, 0.0, 0.0, 0.0])
        waypoints = [(q0, None, None, 0.0), (q_open, 1.0, 1.0, 0.9)]
    else:
        raise RuntimeError(f"unknown_gesture:{gesture}")

    seq_req, total_dur = build_sequence_from_waypoints(waypoints, fps=fps, max_vel=max_vel, task_id=task_id)
    return {
        "ok": True,
        "mode": "gesture",
        "gesture": g,
        "arm": arm_label,
        "ik_diagnostics": {
            "total_duration_s": round(total_dur, 3),
            "frame_count": len(seq_req["frames"]),
        },
        "sequence_request": seq_req,
    }


def plan_pre_to_grasp_refined(
    cfg: dict,
    arm: str,
    q_start: list[float] | np.ndarray,
    p_grasp_new: list[float] | np.ndarray,
    obstacle_map: ObstacleMap | None,
    max_vel: float,
    claw_val: float,
    waist_q: dict[str, float] | None = None,
) -> tuple[dict, np.ndarray] | None:
    """Re-plan short collision-free segment from current pre-grasp pose to wrist-servo-refined grasp target."""
    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    ca_enabled, margin, hard_margin, _, fail_closed = _collision_cfg(cfg)
    obs = obstacle_map if (ca_enabled and obstacle_map is not None and obstacle_map.voxels.shape[0] > 0) else None
    q0 = np.array(clamp_q14_to_urdf(list(q_start)), dtype=np.float64)
    p_goal = np.array(p_grasp_new, dtype=np.float64)
    grasp_acm = _make_contact_allowance(cfg, p_goal, obs)

    qs, err, _, _, _ = solver.solve_cartesian_segment(
        arm, q0, p_goal, obs, safety_margin_m=margin, step_m=0.025,
        elevated_posture=True, posture_bias="inward", hard_margin_m=hard_margin,
        allow_rrt_fallback=False, contact_allowance=grasp_acm,
    )
    if not qs or err > 0.012:
        return None
    fps = float(cfg["trajectory"]["fps"])
    cl = claw_val if arm == "left" else None
    cr = claw_val if arm == "right" else None
    wps: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl, cr, 0.0)]
    _append_arm_waypoints(wps, arm, qs, claw_val, sub_min_dur=0.25)
    seq_req, _ = build_sequence_from_waypoints(wps, fps=fps, max_vel=max_vel)
    if obs is not None and fail_closed:
        col_hard = solver.checker.check_trajectory(
            arm, seq_req["frames"], obs, margin_m=hard_margin, stride=2, contact_allowance=grasp_acm
        )
        if not col_hard["collision_free"]:
            return None
    return seq_req, qs[-1]


def apply_continuous_gravity_ff(
    cfg: dict,
    seq_req: dict,
    arm: str,
    q_fb: list[float] | np.ndarray,
    q_cmd_live: list[float] | np.ndarray | None,
) -> tuple[dict, np.ndarray, dict]:
    """Carry live steady-state gravity-sag feed-forward (q_cmd_live - q_fb) seamlessly across a sequence.

    Eliminates the 6~9 cm downward plunge & upward bounce on micro-adjustments (x2_arm_reach_pose / pre_grasp /
    close_lift) caused by resetting frame[0] to uncompensated q_fb under UPPERBODY_REMOTE_SPLIT PD compliance.
    Also preserves the inactive arm's live holding command so the idle arm does not dip.
    """
    frames = seq_req.get("frames") or []
    if not frames:
        return seq_req, np.asarray(q_fb, dtype=np.float64), {"applied": False, "reason": "empty_frames"}

    q_ik_end = np.asarray(frames[-1]["arm_pos"], dtype=np.float64)
    gc = cfg.get("gravity_compensation") or {}
    if not gc.get("enabled", True) or q_cmd_live is None:
        return seq_req, q_ik_end, {"applied": False, "reason": "no_live_cmd"}

    q_fb_arr = np.asarray(clamp_q14_to_urdf(list(q_fb)), dtype=np.float64)
    q_pub_arr = np.asarray(clamp_q14_to_urdf(list(q_cmd_live)), dtype=np.float64)
    max_off = min(float(gc.get("max_joint_offset_rad", 0.22)), 0.20)
    ff_damping = float(gc.get("continuous_ff_damping", 0.90))
    sl = slice(0, 7) if arm == "left" else slice(7, 14)
    other_sl = slice(7, 14) if arm == "left" else slice(0, 7)

    # Damped & bounded feed-forward prevents multi-step accumulation while eliminating initial torque drop.
    # Also ALWAYS preserve the inactive arm's live holding command (`q_pub_arr[other_sl]`) even when
    # the moving arm itself currently has negligible sag (e.g. observer arm rising from stow while
    # active grasping arm is raised high against gravity!).
    dq_active = np.clip(ff_damping * (q_pub_arr[sl] - q_fb_arr[sl]), -max_off, max_off)
    max_ff_rad = float(np.max(np.abs(dq_active)))
    max_other_diff_rad = float(np.max(np.abs(q_pub_arr[other_sl] - q_fb_arr[other_sl])))
    if max_ff_rad < 0.004 and max_other_diff_rad < 0.004:
        return seq_req, q_ik_end, {
            "applied": False,
            "reason": "negligible_sag",
            "max_ff_rad": round(max_ff_rad, 4),
            "max_other_hold_rad": round(max_other_diff_rad, 4),
        }

    apply_active_ff = max_ff_rad >= 0.004
    new_frames = []
    for fr in frames:
        q_fr = np.asarray(fr["arm_pos"], dtype=np.float64).copy()
        if apply_active_ff:
            q_fr[sl] = q_fr[sl] + dq_active
        q_fr[other_sl] = q_pub_arr[other_sl]
        q_clamped = clamp_q14_to_urdf(q_fr.tolist(), eps=0.012)
        fr_new = dict(fr)
        fr_new["arm_pos"] = [round(float(v), 5) for v in q_clamped]
        new_frames.append(fr_new)

    seq_out = dict(seq_req)
    seq_out["frames"] = new_frames
    q_cmd_end = np.asarray(new_frames[-1]["arm_pos"], dtype=np.float64)
    return seq_out, q_cmd_end, {
        "applied": True,
        "active_ff_applied": apply_active_ff,
        "other_arm_hold_preserved": max_other_diff_rad >= 0.004,
        "max_ff_rad": round(max_ff_rad, 4),
        "max_other_hold_rad": round(max_other_diff_rad, 4),
        "dq_active_rad": [round(float(v), 4) for v in dq_active],
    }


def build_gravity_trim_sequence(
    cfg: dict,
    arm: str,
    q_fb: list[float] | np.ndarray,
    q_desired: list[float] | np.ndarray,
    q_cmd_prev: list[float] | np.ndarray,
    p_target_base: list[float] | np.ndarray,
    claw_val: float | None,
    obstacle_map: ObstacleMap | None = None,
    contact_allowance: GraspContactAllowance | None = None,
    waist_q: dict[str, float] | None = None,
) -> dict:
    """Compute a monotonic gravity-sag feed-forward trim trajectory starting from q_cmd_prev.

    Starting from q_cmd_prev (not q_fb) prevents an initial downward dip before lifting against
    gravity under UPPERBODY_REMOTE_SPLIT PD joint compliance.
    """
    gc = cfg.get("gravity_compensation") or {}
    tol_m = float(gc.get("tol_m", 0.008))
    gain = float(gc.get("gain", 0.85))
    max_off = float(gc.get("max_joint_offset_rad", 0.18))
    trim_dur = float(gc.get("trim_duration_s", 0.55))

    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    q_fb_arr = np.array(clamp_q14_to_urdf(list(q_fb)), dtype=np.float64)
    q_des_arr = np.array(clamp_q14_to_urdf(list(q_desired)), dtype=np.float64)
    q_prev_arr = np.array(clamp_q14_to_urdf(list(q_cmd_prev)), dtype=np.float64)
    p_tgt = np.array(p_target_base, dtype=np.float64)

    p_actual = solver.fk_tcp(arm, q_fb_arr)[:3, 3]
    err_vec = p_tgt - p_actual
    err_m = float(np.linalg.norm(err_vec))

    if err_m <= tol_m:
        return {
            "needed": False,
            "tcp_actual_m": [round(float(x), 4) for x in p_actual],
            "tcp_err_m": round(err_m, 4),
            "q_cmd_new": [round(float(x), 5) for x in q_prev_arr],
            "sequence_request": None,
        }

    sl = slice(0, 7) if arm == "left" else slice(7, 14)
    dq_sag = q_des_arr[sl] - q_fb_arr[sl]
    q_new = q_prev_arr.copy()
    cand_active = q_prev_arr[sl] + gain * dq_sag
    # Clamp total feed-forward offset around nominal IK solution and strictly inside URDF bounds
    cand_active = np.clip(cand_active, q_des_arr[sl] - max_off, q_des_arr[sl] + max_off)
    q_new[sl] = cand_active
    q_new = np.array(clamp_q14_to_urdf(q_new.tolist(), eps=0.015), dtype=np.float64)

    ca_enabled, _, hard_margin, _, fail_closed = _collision_cfg(cfg)
    obs = obstacle_map if (ca_enabled and obstacle_map is not None and obstacle_map.voxels.shape[0] > 0) else None
    if obs is not None and fail_closed:
        col_ok = True
        for q_chk in (0.5 * (q_prev_arr + q_new), q_new):
            ok_step, _, _, _ = solver.checker.check_pose(
                arm, q_chk, obs, margin_m=hard_margin, contact_allowance=contact_allowance
            )
            if not ok_step:
                col_ok = False
                break
        if not col_ok:
            return {
                "needed": False,
                "blocked_by_collision": True,
                "tcp_actual_m": [round(float(x), 4) for x in p_actual],
                "tcp_err_m": round(err_m, 4),
                "q_cmd_new": [round(float(x), 5) for x in q_prev_arr],
                "sequence_request": None,
            }

    fps = float(cfg["trajectory"]["fps"])
    cl = claw_val if arm == "left" else None
    cr = claw_val if arm == "right" else None
    wps: list[tuple[np.ndarray, float | None, float | None, float]] = [
        (q_prev_arr, cl, cr, 0.0),
        (q_new, cl, cr, trim_dur),
    ]
    seq_req, _ = build_sequence_from_waypoints(wps, fps=fps, max_vel=0.45)
    return {
        "needed": True,
        "tcp_actual_m": [round(float(x), 4) for x in p_actual],
        "tcp_err_m": round(err_m, 4),
        "err_vec_m": [round(float(x), 4) for x in err_vec],
        "max_joint_sag_rad": round(float(np.max(np.abs(dq_sag))), 4),
        "q_cmd_new": [round(float(x), 5) for x in q_new],
        "sequence_request": seq_req,
    }


def build_close_and_lift_sequence(
    cfg: dict,
    arm: str,
    q_cmd_hold: list[float] | np.ndarray,
    qs_lift: list[list[float]] | list[np.ndarray],
    qs_retract: list[list[float]] | list[np.ndarray],
    max_vel: float,
    q_sag_offset: np.ndarray | None = None,
) -> dict:
    """Close claw while holding the gravity-compensated grasp setpoint, then lift and retract."""
    tr = cfg["trajectory"]
    claw_cfg = cfg["omnipicker_claw"]
    fps = float(tr["fps"])
    c_open = float(claw_cfg["open_value"])
    c_close = float(claw_cfg["close_value"])
    cl_open = c_open if arm == "left" else None
    cr_open = c_open if arm == "right" else None
    cl_close = c_close if arm == "left" else None
    cr_close = c_close if arm == "right" else None

    q_hold = np.array(clamp_q14_to_urdf(list(q_cmd_hold)), dtype=np.float64)
    off = (0.7 * q_sag_offset) if q_sag_offset is not None else np.zeros(14, dtype=np.float64)

    lift_qs = [np.array(clamp_q14_to_urdf((np.asarray(q, dtype=np.float64) + off).tolist(), eps=0.015), dtype=np.float64) for q in qs_lift]
    ret_qs = [np.array(clamp_q14_to_urdf((np.asarray(q, dtype=np.float64) + 0.5 * off).tolist(), eps=0.015), dtype=np.float64) for q in qs_retract]

    wps: list[tuple[np.ndarray, float | None, float | None, float]] = [
        (q_hold, cl_open, cr_open, 0.0),
        (q_hold, cl_close, cr_close, float(tr["grasp_hold_s"])),
    ]
    _append_arm_waypoints(wps, arm, lift_qs, c_close, sub_min_dur=0.26)
    _append_arm_waypoints(wps, arm, ret_qs, c_close, sub_min_dur=0.30)
    seq_req, _ = build_sequence_from_waypoints(wps, fps=fps, max_vel=max_vel)
    return seq_req


def build_claw_hold_sequence(
    cfg: dict,
    arm: str,
    q_cmd_hold: list[float] | np.ndarray,
    claw_val: float,
    hold_s: float = 0.90,
) -> dict:
    """Hold exact current/gravity-compensated arm joints while smoothly driving the active claw."""
    fps = float(cfg["trajectory"]["fps"])
    q_hold = np.array(clamp_q14_to_urdf(list(q_cmd_hold)), dtype=np.float64)
    cl = float(claw_val) if arm == "left" else None
    cr = float(claw_val) if arm == "right" else None
    wps: list[tuple[np.ndarray, float | None, float | None, float]] = [
        (q_hold, cl, cr, 0.0),
        (q_hold, cl, cr, max(0.35, float(hold_s))),
    ]
    seq_req, _ = build_sequence_from_waypoints(wps, fps=fps, max_vel=0.35)
    return seq_req


def load_wrist_camera_extrinsics(arm: str) -> tuple[np.ndarray, float, bool]:
    """Load `T_wrist_cam` (4x4 from `{arm}_wrist_roll_link` to D405 optical frame),
    horizontal FOV (deg), and calibration status from `wrist_d405_extrinsics.yaml`."""
    wcal, _ = load_calibration_yaml("wrist_d405_extrinsics.yaml")
    arm_cal = wcal.get(arm) or {}
    t_wc = arm_cal.get("translation_m") or [0.045, 0.0, -0.055]
    rpy_wc = arm_cal.get("rpy_rad") or [3.141592653589793, 0.0, -1.5707963267948966]
    fov_h = float(arm_cal.get("fov_deg_h") or 84.0)
    calibrated = bool(wcal.get("calibrated", False))
    return make_transform(t_wc, rpy_wc), fov_h, calibrated


def compute_wrist_camera_pose_base(
    kin,
    cfg: dict,
    arm: str,
    q14: list[float] | np.ndarray,
    waist_q: dict[str, float] | None = None,
) -> tuple[np.ndarray, float, bool]:
    """Compute live 4x4 `T_base_cam` of `{arm}` wrist D405 optical frame in `base_link`."""
    base_frame = cfg["kinematics"].get("base_frame", "base_link")
    wrist_frame = cfg["kinematics"].get(f"{arm}_wrist_frame", f"{arm}_wrist_roll_link")
    q_map = dict(waist_q or {})
    for i in range(14):
        q_map[ARM_JOINT_NAMES[i]] = float(q14[i])
    T_bw = kin.fk(base_frame, wrist_frame, q_map)
    T_wc, fov_h, calibrated = load_wrist_camera_extrinsics(arm)
    return (T_bw @ T_wc), fov_h, calibrated


def describe_observer_camera_axes(
    T_base_cam: np.ndarray,
    focus_base: np.ndarray,
    img_w: int = 480,
    fov_deg_h: float = 84.0,
) -> dict:
    """Compute exact mapping from observer wrist image directions (+right, +up, +depth) into `base_link`
    so the VLM never flips signs when viewing an angled side-observer frame."""
    import math

    R_bc = np.asarray(T_base_cam[:3, :3], dtype=np.float64)
    p_cam = np.asarray(T_base_cam[:3, 3], dtype=np.float64)
    v_right = R_bc[:, 0]      # +u (image right)
    v_up = -R_bc[:, 1]        # -v (image up)
    v_depth = R_bc[:, 2]      # +Z_cam (into scene)
    dist_m = float(np.linalg.norm(np.asarray(focus_base, dtype=np.float64) - p_cam))
    fx = float(img_w) / (2.0 * math.tan(math.radians(fov_deg_h / 2.0)))
    mm_per_100px = round((100.0 / max(fx, 1.0)) * max(dist_m, 0.08) * 1000.0, 1)

    def _fmt_vec_cn(v: np.ndarray) -> str:
        labels = [("+X前", "-X后"), ("+Y左", "-Y右"), ("+Z上", "-Z下")]
        comps = sorted(
            [(abs(float(v[i])), labels[i][0] if v[i] >= 0 else labels[i][1], float(v[i])) for i in range(3)],
            key=lambda x: x[0],
            reverse=True,
        )
        parts = [f"{lbl}({val:+.2f})" for mag, lbl, val in comps if mag >= 0.25]
        return "+".join(parts[:2]) if parts else f"{comps[0][1]}({comps[0][2]:+.2f})"

    summary_cn = (
        f"画面向右≈{_fmt_vec_cn(v_right)}；"
        f"画面向上≈{_fmt_vec_cn(v_up)}；"
        f"画面变深(远离副手)≈{_fmt_vec_cn(v_depth)}；"
        f"目标处比例尺≈{mm_per_100px:.1f}mm/100px(物距{dist_m*100:.1f}cm)"
    )
    return {
        "image_right_base": [round(float(x), 3) for x in v_right],
        "image_up_base": [round(float(x), 3) for x in v_up],
        "image_depth_base": [round(float(x), 3) for x in v_depth],
        "camera_distance_to_focus_m": round(dist_m, 4),
        "mm_per_100px": mm_per_100px,
        "summary_cn": summary_cn,
    }


def _look_at_camera_rotation(cam_pos: np.ndarray, focus_pos: np.ndarray) -> np.ndarray:
    """Build an upright 3x3 optical camera rotation `R_base_cam` (+Z toward focus, -Y toward +Z_base)."""
    z_axis = np.asarray(focus_pos, dtype=np.float64) - np.asarray(cam_pos, dtype=np.float64)
    n = float(np.linalg.norm(z_axis))
    if n < 1e-5:
        z_axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        z_axis = z_axis / n
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(z_axis, world_up))) > 0.96:
        world_up = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_axis = np.cross(z_axis, world_up)
    x_norm = float(np.linalg.norm(x_axis))
    if x_norm < 1e-5:
        x_axis = np.array([0.0, -1.0, 0.0], dtype=np.float64)
    else:
        x_axis = x_axis / x_norm
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / max(float(np.linalg.norm(y_axis)), 1e-9)
    return np.column_stack([x_axis, y_axis, z_axis])


def plan_observer_pose(
    cfg: dict,
    observer_arm: str,
    look_at_base: list[float],
    q14_current: list[float],
    view_preset: str = "high_side",
    standoff_m: float = 0.24,
    active_tcp_base: list[float] | None = None,
    obstacle_map: ObstacleMap | None = None,
    max_vel_override: float | None = None,
    waist_q: dict[str, float] | None = None,
    task_id: str | None = None,
) -> dict:
    """GPT-Ada Phase-1/2/3 active third-person observer planner:
    Positions the free `observer_arm`'s wrist D405 camera at a collision-free side/elevated vantage
    with optical axis aimed directly at the target + active fingertip gap, claw closed for clean FoV.
    """
    solver = X2ArmIKSolver(cfg, waist_q=waist_q)
    tr = cfg["trajectory"]
    ca_enabled, margin, hard_margin, _, fail_closed = _collision_cfg(cfg)
    obs = obstacle_map if (ca_enabled and obstacle_map is not None and obstacle_map.voxels.shape[0] > 0) else None

    q0 = np.array(clamp_q14_to_urdf(q14_current), dtype=np.float64)
    p_target = np.asarray(look_at_base, dtype=np.float64).reshape(3)
    other_arm = "right" if observer_arm == "left" else "left"
    p_other_tcp = (
        np.asarray(active_tcp_base, dtype=np.float64).reshape(3)
        if active_tcp_base is not None
        else solver.fk_tcp(other_arm, q0)[:3, 3]
    )
    # Focus midpoint slightly biased toward the target object so both target & active fingers frame well
    if float(np.linalg.norm(p_other_tcp - p_target)) <= 0.25:
        p_focus = 0.65 * p_target + 0.35 * p_other_tcp
    else:
        p_focus = p_target.copy()

    T_wc, fov_h, w_calibrated = load_wrist_camera_extrinsics(observer_arm)
    R_wc = T_wc[:3, :3]
    t_wc = T_wc[:3, 3]
    wrist_frame = cfg["kinematics"].get(f"{observer_arm}_wrist_frame", f"{observer_arm}_wrist_roll_link")

    # Side sign: left arm sits on +Y side, right arm sits on -Y side
    s = 1.0 if observer_arm == "left" else -1.0
    st = float(np.clip(standoff_m, 0.16, 0.36))
    z_floor_safe = (obs.z_surface_m + 0.12) if (obs is not None and obs.z_surface_m is not None) else -0.05

    # Ordered candidate vantage offsets [dx, dy, dz] from p_focus in base_link.
    # Includes high-overhead / wide-back escape vantages so tall boxes or close walls never trap
    # the observer arm's wrist or closed gripper fingers.
    preset_candidates: dict[str, list[tuple[str, np.ndarray]]] = {
        "high_side": [
            ("high_side_primary", np.array([-0.06, s * st, 0.11])),
            ("high_side_closer", np.array([-0.08, s * (st * 0.85), 0.14])),
            ("high_overhead", np.array([-0.12, s * (st * 0.90), 0.21])),
            ("wide_high_side", np.array([-0.10, s * (st + 0.06), 0.18])),
            ("wide_high_back", np.array([-0.18, s * (st + 0.04), 0.24])),
            ("side_level", np.array([-0.05, s * st, 0.04])),
            ("front_oblique", np.array([-0.14, s * (st * 0.90), 0.12])),
        ],
        "side": [
            ("side_primary", np.array([-0.04, s * st, 0.04])),
            ("high_side_fallback", np.array([-0.06, s * st, 0.11])),
            ("high_overhead_fallback", np.array([-0.12, s * (st * 0.92), 0.20])),
            ("wide_high_back", np.array([-0.18, s * (st + 0.05), 0.24])),
            ("front_oblique", np.array([-0.13, s * (st * 0.90), 0.08])),
            ("side_back", np.array([-0.11, s * (st * 0.95), 0.05])),
        ],
        "front_oblique": [
            ("front_oblique_primary", np.array([-0.14, s * (st * 0.85), 0.10])),
            ("high_side_fallback", np.array([-0.07, s * st, 0.14])),
            ("high_overhead_fallback", np.array([-0.14, s * (st * 0.90), 0.22])),
            ("wide_high_back", np.array([-0.20, s * (st + 0.05), 0.25])),
            ("side_level", np.array([-0.05, s * st, 0.04])),
        ],
    }
    candidates = preset_candidates.get(view_preset, preset_candidates["high_side"])

    best_sol = None
    best_score = -1e9
    tried_errors: list[str] = []

    # Prepare a non-singular bent-elbow seed for observer_arm (preserving inactive arm at q0)
    # so Look-At IK converges to < 1 mm even when called from a straight-arm / hanging posture.
    obs_slice = slice(0, 7) if observer_arm == "left" else slice(7, 14)
    q_seed_ready = q0.copy()
    q_seed_ready[obs_slice] = np.array(READY_PICK_ARM_POSE[obs_slice], dtype=np.float64)
    seed_list = [("ready", q_seed_ready), ("cur", q0)]

    for cname, offset in candidates:
        p_cam = p_focus + offset
        # Clamp observer camera inside comfortable arm workspace & above supporting surface
        p_cam[0] = float(np.clip(p_cam[0], 0.16, 0.50))
        p_cam[1] = float(np.clip(p_cam[1], -0.48, 0.48))
        p_cam[2] = float(np.clip(max(p_cam[2], z_floor_safe), 0.08, 0.62))
        # Ensure clean separation from active arm TCP
        if float(np.linalg.norm(p_cam - p_other_tcp)) < 0.14:
            p_cam[1] += s * 0.06
            p_cam[2] = min(0.58, p_cam[2] + 0.04)

        R_bc_goal = _look_at_camera_rotation(p_cam, p_focus)
        R_bw_goal = R_bc_goal @ R_wc.T
        p_wr_goal = p_cam - R_bw_goal @ t_wc

        for seed_tag, q_seed in seed_list:
            for bias in ("elevated", None, "inward"):
                q_goal, pe, re = solver.solve_arm_pose(
                    observer_arm,
                    p_wr_goal,
                    R_bw_goal,
                    q_seed,
                    elevated_posture=(bias == "elevated"),
                    obs=obs,
                    safety_margin_m=margin,
                    posture_bias=bias,
                    ee_frame_override=wrist_frame,
                    rot_weight_override=0.35,
                )
                # Check actual achieved camera gaze angle to p_focus
                T_bc_act, _, _ = compute_wrist_camera_pose_base(solver.kin, cfg, observer_arm, q_goal, waist_q=waist_q)
                cam_pos_act = T_bc_act[:3, 3]
                cam_z_act = T_bc_act[:3, 2]
                to_focus = p_focus - cam_pos_act
                dist_act = float(np.linalg.norm(to_focus))
                cos_gaze = float(np.dot(cam_z_act, to_focus / max(dist_act, 1e-6)))
                gaze_err_deg = float(np.degrees(np.arccos(np.clip(cos_gaze, -1.0, 1.0))))
                if pe > 0.075 or gaze_err_deg > 28.0:
                    tried_errors.append(f"{cname}({seed_tag}/{bias}):pe={pe:.3f},gaze={gaze_err_deg:.1f}deg")
                    continue

                # Check pose clearance (environment + bimanual arm-to-arm!)
                _, clr_pose, link_pose, _ = solver.checker.check_pose(
                    observer_arm, q_goal, obs, margin_m=hard_margin
                )
                if clr_pose < 0.0:
                    tried_errors.append(f"{cname}({seed_tag}/{bias}):col={link_pose}({clr_pose:.3f})")
                    continue

                # Score: prioritize crisp gaze alignment, high clearance, and closeness to desired standoff
                score = -2.5 * gaze_err_deg - 120.0 * pe + 40.0 * min(clr_pose, 0.12) - 15.0 * abs(dist_act - st)
                if score > best_score:
                    best_score = score
                    best_sol = (cname, q_goal, pe, re, gaze_err_deg, T_bc_act, clr_pose)
            if best_sol is not None and best_sol[4] < 3.0 and best_sol[2] < 0.01:
                break

    if best_sol is None:
        raise RuntimeError(
            f"observer_ik_failed:arm={observer_arm},look_at={p_target.round(3).tolist()},tried={tried_errors[:6]}"
        )

    cname, q_goal, pe, re, gaze_err_deg, T_bc_act, _ = best_sol

    # Build smooth collision-checked trajectory from q0 -> q_goal with closed observer claw (0.0)
    fps = float(tr["fps"])
    max_vel = float(max_vel_override if max_vel_override is not None else min(0.45, tr["default_max_vel_rad_s"]))
    c_close = float(cfg["omnipicker_claw"]["close_value"])
    cl = c_close if observer_arm == "left" else None
    cr = c_close if observer_arm == "right" else None

    # Check direct joint interpolation first; if blocked (e.g. swinging up from hanging pose past a table),
    # try elbow-tucked waist transit (`q_tuck` / `q_seed_ready`) before falling back to RRT-Connect!
    qs_path: list[np.ndarray] = [q_goal]
    seg_ok, _, _, _ = solver._segment_clear(observer_arm, q0, q_goal, obs, margin_m=hard_margin, checks=12)
    if not seg_ok:
        q_tuck = q0.copy()
        s_off = 0 if observer_arm == "left" else 7
        q_tuck[s_off + 0] = 0.35  # shoulder_pitch tucked back
        q_tuck[s_off + 1] = 0.25 if observer_arm == "left" else -0.25  # shoulder_roll slightly out
        q_tuck[s_off + 3] = -2.05  # elbow deeply bent to keep forearm behind table edge
        q_side = q0.copy()
        q_side[s_off + 1] = 0.65 if observer_arm == "left" else -0.65
        q_out = q_side.copy()
        q_out[s_off + 0] = -0.55  # raise elbow/hand HIGH above table while still wide outside
        q_out[s_off + 3] = -1.65
        found_transit = False
        for mid_seq in ([q_seed_ready], [q_tuck], [q_out], [q_side, q_out]):
            chain = [q0] + mid_seq + [q_goal]
            if all(
                solver._segment_clear(observer_arm, chain[i], chain[i + 1], obs, margin_m=hard_margin, checks=8)[0]
                for i in range(len(chain) - 1)
            ):
                qs_path = mid_seq + [q_goal]
                found_transit = True
                break
        if not found_transit:
            rrt_path = solver.plan_joint_rrt_connect(observer_arm, q0, q_goal, obs, margin_m=hard_margin, max_iters=260)
            if rrt_path is not None and len(rrt_path) >= 2:
                qs_path = rrt_path[1:]

    waypoints: list[tuple[np.ndarray, float | None, float | None, float]] = [(q0, cl, cr, 0.0)]
    _append_arm_waypoints(waypoints, observer_arm, qs_path, c_close, sub_min_dur=0.40)
    seq_req, total_dur = build_sequence_from_waypoints(waypoints, fps=fps, max_vel=max_vel, task_id=task_id)

    col_report = solver.checker.check_trajectory(observer_arm, seq_req["frames"], obs, margin_m=hard_margin, stride=2)
    if fail_closed and not col_report["collision_free"]:
        ok_esc, clr0, clr_end = _is_safe_escape_trajectory(
            solver.checker, observer_arm, seq_req["frames"], obs, hard_margin
        )
        if not ok_esc:
            p_cur = solver.fk_tcp(observer_arm, q0)[:3, 3]
            raise CollisionBlockedError(
                _build_collision_error_payload(
                    "observer_aim", observer_arm, p_focus, p_cur, col_report, obs or ObstacleMap.empty(), hard_margin_m=hard_margin
                )
            )
        col_report["collision_free"] = True
        col_report["escape_from_initial_graze"] = True
        col_report["initial_clearance_m"] = round(float(clr0), 4)
        col_report["final_clearance_m"] = round(float(clr_end), 4)

    axis_info = describe_observer_camera_axes(T_bc_act, p_focus, img_w=480, fov_deg_h=fov_h)
    return {
        "ok": True,
        "mode": "observer_aim",
        "observer_arm": observer_arm,
        "observer_camera": f"wrist_{observer_arm}_rgb",
        "observer_depth_camera": f"wrist_{observer_arm}_depth",
        "active_arm": other_arm,
        "selected_vantage": cname,
        "look_at_base_m": [round(float(v), 4) for v in p_focus],
        "camera_pos_base_m": [round(float(v), 4) for v in T_bc_act[:3, 3]],
        "gaze_error_deg": round(gaze_err_deg, 2),
        "wrist_extrinsics_calibrated": w_calibrated,
        "image_axis_mapping": axis_info,
        "ik_diagnostics": {
            "wrist_pos_err_m": round(pe, 5),
            "wrist_rot_err_rad": round(re, 4),
            "total_duration_s": round(total_dur, 3),
            "frame_count": len(seq_req["frames"]),
            "collision_check": col_report,
        },
        "sequence_request": seq_req,
    }


def build_lift_only_sequence(
    cfg: dict,
    arm: str,
    q_cmd_hold: list[float] | np.ndarray,
    qs_lift: list[list[float]] | list[np.ndarray],
    qs_retract: list[list[float]] | list[np.ndarray],
    max_vel: float,
    q_sag_offset: np.ndarray | None = None,
) -> dict:
    """Lift (and optionally retract) a verified grasped object while keeping the claw firmly closed."""
    fps = float(cfg["trajectory"]["fps"])
    c_close = float(cfg["omnipicker_claw"]["close_value"])
    cl_close = c_close if arm == "left" else None
    cr_close = c_close if arm == "right" else None
    q_hold = np.array(clamp_q14_to_urdf(list(q_cmd_hold)), dtype=np.float64)
    off = (0.7 * q_sag_offset) if q_sag_offset is not None else np.zeros(14, dtype=np.float64)
    lift_qs = [np.array(clamp_q14_to_urdf((np.asarray(q, dtype=np.float64) + off).tolist(), eps=0.015), dtype=np.float64) for q in qs_lift]
    ret_qs = [np.array(clamp_q14_to_urdf((np.asarray(q, dtype=np.float64) + 0.5 * off).tolist(), eps=0.015), dtype=np.float64) for q in qs_retract]
    wps: list[tuple[np.ndarray, float | None, float | None, float]] = [
        (q_hold, cl_close, cr_close, 0.0),
    ]
    _append_arm_waypoints(wps, arm, lift_qs, c_close, sub_min_dur=0.26)
    if ret_qs:
        _append_arm_waypoints(wps, arm, ret_qs, c_close, sub_min_dur=0.30)
    seq_req, _ = build_sequence_from_waypoints(wps, fps=fps, max_vel=max_vel)
    return seq_req


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--mode", choices=["grasp", "place", "reach", "gesture"], default="grasp")
    ap.add_argument("--arm", choices=["left", "right"], default="right")
    ap.add_argument("--point-base", nargs=3, type=float, default=None)
    ap.add_argument("--delta-base", nargs=3, type=float, default=None)
    ap.add_argument("--gesture", default=None)
    ap.add_argument("--claw", type=float, default=None)
    ap.add_argument("--max-vel", type=float, default=None)
    ap.add_argument("--q-current-json", required=True, help="Current 14-DOF arm feedback JSON array")
    args = ap.parse_args()
    cfg = load_yaml_config(args.config)
    q_cur = json.loads(args.q_current_json)
    if args.mode == "grasp":
        if args.point_base is None:
            raise SystemExit("--point-base is required for grasp mode")
        res = plan_grasp_sequence(cfg, args.arm, args.point_base, q_cur, max_vel_override=args.max_vel)
    elif args.mode == "place":
        if args.point_base is None:
            raise SystemExit("--point-base is required for place mode")
        res = plan_place_sequence(cfg, args.arm, args.point_base, q_cur, max_vel_override=args.max_vel)
    elif args.mode == "reach":
        res = plan_reach_sequence(cfg, args.arm, args.point_base, args.delta_base, q_cur, claw_target=args.claw, max_vel_override=args.max_vel)
    else:
        if not args.gesture:
            raise SystemExit("--gesture is required for gesture mode")
        res = plan_gesture_sequence(cfg, args.gesture, q_cur, max_vel_override=args.max_vel)
    print(json.dumps(res, ensure_ascii=False))

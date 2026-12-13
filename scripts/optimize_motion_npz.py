#!/usr/bin/env python3
"""Kinematic feasibility post-processing for high-dynamic reference motion NPZ clips.

Zero-retraining optimization for Q1 and Bumi 50 Hz reference motions:
  1. Tempo scaling (default 0.90x) — identical frame count across Q1 & Bumi for sync dances.
  2. Smooth C1 tanh pelvic tilt soft-clamping (knee=15 deg, cap=20 deg) preserving world yaw.
  3. Zero-phase low-pass smoothing (default 5.0 Hz cutoff at 50 Hz) on joint_pos, root_pos, root_quat.
  4. Exact forward kinematics (Q1 MuJoCo XML / Bumi URDF) + central finite-difference velocity rebuild.

Uses only Python stdlib + numpy. Does not contact any robot.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


# ---------------------------------------------------------------------------
# Quaternion math (w, x, y, z)
# ---------------------------------------------------------------------------
def q_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    w2, x2, y2, z2 = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ], axis=-1)


def q_conj(q: np.ndarray) -> np.ndarray:
    out = q.copy()
    out[..., 1:] = -out[..., 1:]
    return out


def q_norm(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    return q / np.maximum(n, 1e-12)


def q_rot(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    # v: (..., 3) -> rotate by unit quaternion q (..., 4)
    qv = np.concatenate([np.zeros(v.shape[:-1] + (1,), dtype=q.dtype), v], axis=-1)
    return q_mul(q_mul(q, qv), q_conj(q))[..., 1:]


def q_from_axis_angle(axis: np.ndarray, angle: np.ndarray) -> np.ndarray:
    half = 0.5 * angle
    s = np.sin(half)[..., None]
    c = np.cos(half)[..., None]
    return np.concatenate([c, axis * s], axis=-1)


def q_from_rpy(r: float, p: float, y: float) -> np.ndarray:
    sr, cr = math.sin(0.5 * r), math.cos(0.5 * r)
    sp, cp = math.sin(0.5 * p), math.cos(0.5 * p)
    sy, cy = math.sin(0.5 * y), math.cos(0.5 * y)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], dtype=np.float64)


def q_log(q: np.ndarray) -> np.ndarray:
    """Log map of unit quaternion(s) -> rotation vector (..., 3)."""
    q = q_norm(q)
    # Canonicalize hemisphere w >= 0
    sign = np.where(q[..., :1] < 0.0, -1.0, 1.0)
    q = q * sign
    v = q[..., 1:]
    vn = np.linalg.norm(v, axis=-1, keepdims=True)
    w = np.clip(q[..., :1], -1.0, 1.0)
    angle = 2.0 * np.arctan2(vn, w)
    scale = np.where(vn > 1e-8, angle / np.maximum(vn, 1e-8), 2.0)
    return v * scale


def q_exp(rotvec: np.ndarray) -> np.ndarray:
    """Exp map of rotation vector (..., 3) -> unit quaternion (..., 4)."""
    theta = np.linalg.norm(rotvec, axis=-1, keepdims=True)
    half = 0.5 * theta
    scale = np.where(theta > 1e-8, np.sin(half) / np.maximum(theta, 1e-8), 0.5)
    return np.concatenate([np.cos(half), rotvec * scale], axis=-1)


def q_hemisphere_continuous(qs: np.ndarray) -> np.ndarray:
    out = qs.astype(np.float64).copy()
    for i in range(1, len(out)):
        if float(np.dot(out[i - 1], out[i])) < 0.0:
            out[i] = -out[i]
    return q_norm(out)


def q_slerp_sequence(qs: np.ndarray, t_new: np.ndarray) -> np.ndarray:
    """SLERP resample a continuous unit quaternion sequence (N, 4) at fractional indices t_new."""
    qs = q_hemisphere_continuous(qs)
    n = len(qs)
    t_clipped = np.clip(t_new, 0.0, n - 1.0)
    i0 = np.floor(t_clipped).astype(np.int64)
    i1 = np.minimum(i0 + 1, n - 1)
    alpha = (t_clipped - i0)[:, None]
    q0 = qs[i0]
    q1 = qs[i1]
    dot = np.sum(q0 * q1, axis=-1, keepdims=True)
    q1 = np.where(dot < 0.0, -q1, q1)
    dot = np.clip(np.abs(dot), 0.0, 1.0)
    theta = np.arccos(dot)
    sin_t = np.sin(theta)
    w0 = np.where(sin_t > 1e-6, np.sin((1.0 - alpha) * theta) / np.maximum(sin_t, 1e-6), 1.0 - alpha)
    w1 = np.where(sin_t > 1e-6, np.sin(alpha * theta) / np.maximum(sin_t, 1e-6), alpha)
    return q_norm(w0 * q0 + w1 * q1)


def root_tilt_deg(qs: np.ndarray) -> np.ndarray:
    q = q_norm(qs.astype(np.float64))
    gz = np.clip(1.0 - 2.0 * (q[:, 1] ** 2 + q[:, 2] ** 2), -1.0, 1.0)
    return np.degrees(np.arccos(gz))


def soft_clamp_pelvis_tilt(qs: np.ndarray, knee_deg: float, max_deg: float) -> np.ndarray:
    """Decompose q_root = q_yaw * q_tilt and apply C1 tanh soft-saturation to tilt angle."""
    if max_deg <= 0.0 or max_deg >= 180.0:
        return q_hemisphere_continuous(qs)
    q = q_hemisphere_continuous(qs)
    # Extract yaw around world Z from rotated X-axis (standard ZYX yaw)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    q_yaw = np.stack([np.cos(0.5 * yaw), np.zeros_like(yaw), np.zeros_like(yaw), np.sin(0.5 * yaw)], axis=-1)
    q_tilt = q_mul(q_conj(q_yaw), q)
    rv = q_log(q_tilt)
    angle = np.linalg.norm(rv, axis=-1)
    knee = math.radians(knee_deg)
    cap = math.radians(max_deg)
    span = max(cap - knee, 1e-6)
    new_angle = np.where(
        angle <= knee,
        angle,
        knee + span * np.tanh((angle - knee) / span),
    )
    scale = np.where(angle > 1e-8, new_angle / np.maximum(angle, 1e-8), 1.0)
    q_tilt_clamped = q_exp(rv * scale[:, None])
    return q_hemisphere_continuous(q_mul(q_yaw, q_tilt_clamped))


def zero_phase_lowpass_1d(arr: np.ndarray, fps: float, cutoff_hz: float) -> np.ndarray:
    """Zero-phase Gaussian low-pass filter along axis 0 with edge reflection padding."""
    if cutoff_hz <= 0.0 or len(arr) < 5:
        return arr.copy()
    # Gaussian -3 dB cutoff: sigma_t = sqrt(ln(2)) / (2 * pi * f_c)
    sigma_samples = math.sqrt(math.log(2.0)) / (2.0 * math.pi * cutoff_hz) * fps
    radius = max(1, int(math.ceil(3.5 * sigma_samples)))
    k_idx = np.arange(-radius, radius + 1, dtype=np.float64)
    kernel = np.exp(-0.5 * (k_idx / max(sigma_samples, 1e-6)) ** 2)
    kernel /= kernel.sum()
    pad = min(radius, len(arr) - 1)
    padded = np.pad(arr, [(pad, pad)] + [(0, 0)] * (arr.ndim - 1), mode="edge")
    # Recompute kernel if truncated for very short clips
    if pad < radius:
        k_idx = np.arange(-pad, pad + 1, dtype=np.float64)
        kernel = np.exp(-0.5 * (k_idx / max(sigma_samples, 1e-6)) ** 2)
        kernel /= kernel.sum()
    out = np.zeros_like(arr, dtype=np.float64)
    for k, w in enumerate(kernel):
        out += w * padded[k:k + len(arr)]
    return out


def zero_phase_lowpass_quat(qs: np.ndarray, fps: float, cutoff_hz: float) -> np.ndarray:
    """Zero-phase smoothing on unit quaternions via local tangent space."""
    if cutoff_hz <= 0.0 or len(qs) < 5:
        return q_hemisphere_continuous(qs)
    q = q_hemisphere_continuous(qs)
    # Smooth in R^4 then renormalize (accurate for small inter-frame steps at 50 Hz)
    q_s = zero_phase_lowpass_1d(q, fps, cutoff_hz)
    return q_hemisphere_continuous(q_s)


def finite_diff_vel(arr: np.ndarray, dt: float) -> np.ndarray:
    """Central finite differences along axis 0 (one-sided at endpoints)."""
    out = np.zeros_like(arr, dtype=np.float64)
    if len(arr) < 2:
        return out
    out[1:-1] = (arr[2:] - arr[:-2]) / (2.0 * dt)
    out[0] = (arr[1] - arr[0]) / dt
    out[-1] = (arr[-1] - arr[-2]) / dt
    return out


def finite_diff_ang_vel_world(qs: np.ndarray, dt: float) -> np.ndarray:
    """World-frame angular velocity from unit quaternion sequence (N, B, 4)."""
    n = len(qs)
    out = np.zeros(qs.shape[:-1] + (3,), dtype=np.float64)
    if n < 2:
        return out
    # dq = q(t+dt) * conj(q(t-dt)) -> world angular velocity = log(dq) / (2*dt)
    if n >= 3:
        dq = q_mul(qs[2:], q_conj(qs[:-2]))
        out[1:-1] = q_log(dq) / (2.0 * dt)
    out[0] = q_log(q_mul(qs[1], q_conj(qs[0]))) / dt
    out[-1] = q_log(q_mul(qs[-1], q_conj(qs[-2]))) / dt
    return out


# ---------------------------------------------------------------------------
# Forward Kinematics: Q1 (MuJoCo XML) and Bumi (exact URDF)
# ---------------------------------------------------------------------------
def build_q1_fk(fk_json_path: Path, joint_names: list[str], body_names: list[str]):
    meta = json.loads(fk_json_path.read_text())
    fk = meta["robot"]["fk"]
    native_order = meta["robot"]["native_joint_names"]
    # Map fk's native_index -> NPZ joint_names index
    idx_map = [joint_names.index(n) for n in native_order]
    bodies = []
    for b in fk["bodies"]:
        js = []
        for j in b["joints"]:
            js.append({
                "idx": idx_map[int(j["native_index"])],
                "axis": np.array(j["axis"], dtype=np.float64),
                "pos": np.array(j["pos"], dtype=np.float64),
                "ref": float(j.get("ref", 0.0)),
            })
        bodies.append({
            "name": b["name"],
            "parent": int(b["parent"]),
            "pos": np.array(b["pos"], dtype=np.float64),
            "quat": np.array(b["quat"], dtype=np.float64),
            "joints": js,
        })
    xml_body_names = [b["name"] for b in bodies]
    out_indices = [xml_body_names.index(n) for n in body_names]

    def fk_batch(root_pos: np.ndarray, root_quat: np.ndarray, q: np.ndarray):
        n_frames = len(q)
        ps = [None] * len(bodies)
        rs = [None] * len(bodies)
        for i, b in enumerate(bodies):
            if i == 0:
                ps[i] = root_pos.astype(np.float64)
                rs[i] = q_norm(root_quat.astype(np.float64))
            else:
                local = np.broadcast_to(b["quat"], (n_frames, 4)).copy()
                off = np.broadcast_to(b["pos"], (n_frames, 3)).copy()
                for j in b["joints"]:
                    ang = q[:, j["idx"]] - j["ref"]
                    dr = q_from_axis_angle(np.broadcast_to(j["axis"], (n_frames, 3)), ang)
                    anchor = np.broadcast_to(j["pos"], (n_frames, 3))
                    off = off + q_rot(local, anchor - q_rot(dr, anchor))
                    local = q_mul(local, dr)
                par = b["parent"]
                ps[i] = ps[par] + q_rot(rs[par], off)
                rs[i] = q_norm(q_mul(rs[par], local))
        body_pos = np.stack([ps[idx] for idx in out_indices], axis=1)
        body_quat = np.stack([rs[idx] for idx in out_indices], axis=1)
        return body_pos, body_quat

    return fk_batch


def build_bumi_fk(joint_names: list[str], body_names: list[str]):
    """Exact Bumi URDF FK matching crates/policy-runner/src/adapters/bumi/reference.rs."""
    expected_joints = [
        "waist_yaw_joint",
        "l_arm_pitch_joint", "l_arm_roll_joint", "l_arm_yaw_joint", "l_elbow_pitch_joint",
        "r_arm_pitch_joint", "r_arm_roll_joint", "r_arm_yaw_joint", "r_elbow_pitch_joint",
        "l_leg_pitch_joint", "l_leg_roll_joint", "l_leg_yaw_joint", "l_knee_pitch_joint",
        "l_ankle_pitch_joint", "l_ankle_roll_joint",
        "r_leg_pitch_joint", "r_leg_roll_joint", "r_leg_yaw_joint", "r_knee_pitch_joint",
        "r_ankle_pitch_joint", "r_ankle_roll_joint",
    ]
    j_order = [joint_names.index(n) for n in expected_joints]

    def step(p, r, xyz, rpy, axis, angle):
        n_frames = len(p)
        xyz_b = np.broadcast_to(np.array(xyz, dtype=np.float64), (n_frames, 3))
        q_orig = np.broadcast_to(q_from_rpy(*rpy), (n_frames, 4))
        q_jnt = q_from_axis_angle(np.broadcast_to(np.array(axis, dtype=np.float64), (n_frames, 3)), angle)
        np_ = p + q_rot(r, xyz_b)
        nr = q_norm(q_mul(q_mul(r, q_orig), q_jnt))
        return np_, nr

    def fk_batch(root_pos: np.ndarray, root_quat: np.ndarray, q_raw: np.ndarray):
        q = q_raw[:, j_order].astype(np.float64)
        n_frames = len(q)
        zero = np.zeros(n_frames, dtype=np.float64)
        bp = root_pos.astype(np.float64)
        bq = q_norm(root_quat.astype(np.float64))

        res = {"base_link": (bp, bq)}
        # Waist
        wp, wq = step(bp, bq, [0.0, 0.0, 0.12905], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], q[:, 0])
        res["waist_yaw_link"] = (wp, wq)
        # Left arm
        p, r = step(wp, wq, [0.0010007, 0.083723, 0.17204], [0.2618, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 1])
        p, r = step(p, r, [-0.0010007, 0.044, 0.0], [-0.2618, 0.0, 0.0], [1.0, 0.0, 0.0], q[:, 2])
        res["l_arm_roll_link"] = (p, r)
        p, r = step(p, r, [0.0010007, 0.023135, -0.092344], [0.087266, 0.0, 0.0], [0.0, 0.0, 1.0], q[:, 3])
        p, r = step(p, r, [0.010308, 0.0, -0.061252], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 4])
        res["l_elbow_pitch_link"] = (p, r)
        p, r = step(p, r, [0.0, 0.0, -0.18702218], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], zero)
        res["l_hand_frame"] = (p, r)
        # Right arm
        p, r = step(wp, wq, [0.0010007, -0.083723, 0.17204], [-0.2618, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 5])
        p, r = step(p, r, [-0.0010007, -0.044, 0.0], [0.2618, 0.0, 0.0], [1.0, 0.0, 0.0], q[:, 6])
        res["r_arm_roll_link"] = (p, r)
        p, r = step(p, r, [0.0010007, -0.023135, -0.092344], [-0.087266, 0.0, 0.0], [0.0, 0.0, 1.0], q[:, 7])
        p, r = step(p, r, [0.010308, 0.0, -0.061252], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 8])
        res["r_elbow_pitch_link"] = (p, r)
        p, r = step(p, r, [0.0, 0.0, -0.18702218], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], zero)
        res["r_hand_frame"] = (p, r)
        # Left leg
        p, r = step(bp, bq, [0.0010184, 0.1, 0.03875], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 9])
        p, r = step(p, r, [0.0, 0.0, -0.0665], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[:, 10])
        res["l_leg_roll_link"] = (p, r)
        p, r = step(p, r, [0.0, 0.0, -0.098], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], q[:, 11])
        p, r = step(p, r, [0.0, 0.0, -0.101], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 12])
        res["l_knee_pitch_link"] = (p, r)
        p, r = step(p, r, [0.00066801, -0.0005, -0.20237], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 13])
        p, r = step(p, r, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[:, 14])
        res["l_ankle_roll_link"] = (p, r)
        # Right leg
        p, r = step(bp, bq, [0.0010184, -0.1, 0.03875], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 15])
        p, r = step(p, r, [0.0, 0.0, -0.0665], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[:, 16])
        res["r_leg_roll_link"] = (p, r)
        p, r = step(p, r, [0.0, 0.0, -0.098], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], q[:, 17])
        p, r = step(p, r, [0.0, 0.0, -0.101], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 18])
        res["r_knee_pitch_link"] = (p, r)
        p, r = step(p, r, [0.00066801, 0.0005, -0.20237], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], q[:, 19])
        p, r = step(p, r, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], q[:, 20])
        res["r_ankle_roll_link"] = (p, r)

        body_pos = np.stack([res[n][0] for n in body_names], axis=1)
        body_quat = np.stack([res[n][1] for n in body_names], axis=1)
        return body_pos, body_quat

    return fk_batch


def optimize_npz(
    src: Path,
    dst: Path,
    robot: str,
    q1_xml: Path | None,
    speed: float,
    tilt_knee_deg: float,
    tilt_max_deg: float,
    cutoff_hz: float,
) -> dict:
    z = np.load(src, allow_pickle=False)
    fps = int(z["fps"])
    assert fps == 50, f"expected 50 Hz, got {fps}"
    body_names = [str(x) for x in z["body_names"]]
    joint_names = [str(x) for x in z["joint_names"]]
    q_orig = z["joint_pos"].astype(np.float64)
    jv_orig = z["joint_vel"].astype(np.float64)
    bp_orig = z["body_pos_w"].astype(np.float64)
    bq_orig = z["body_quat_w"].astype(np.float64)

    if robot == "q1":
        assert q1_xml is not None, "--q1-xml is required for robot=q1"
        fk_fn = build_q1_fk(q1_xml, joint_names, body_names)
    elif robot == "bumi":
        fk_fn = build_bumi_fk(joint_names, body_names)
    else:
        raise ValueError(f"unsupported robot: {robot}")

    # Verify FK matches original NPZ before modification
    check_bp, check_bq = fk_fn(bp_orig[:, 0, :], bq_orig[:, 0, :], q_orig)
    fk_pos_err = float(np.max(np.abs(check_bp - bp_orig)))
    fk_quat_err = float(np.max(np.minimum(np.abs(check_bq - bq_orig), np.abs(check_bq + bq_orig))))
    if fk_pos_err > 1e-3 or fk_quat_err > 1e-3:
        raise RuntimeError(f"FK mismatch on {src.name}: pos={fk_pos_err:.6f}m quat={fk_quat_err:.6f}")

    orig_tilt = root_tilt_deg(bq_orig[:, 0, :])
    n_orig = len(q_orig)

    # 1. Tempo scaling (uniform linear / SLERP resampling)
    if abs(speed - 1.0) > 1e-6:
        n_new = int(round((n_orig - 1) / speed)) + 1
        t_src = np.linspace(0.0, n_orig - 1.0, n_new)
        t_orig = np.arange(n_orig, dtype=np.float64)
        q_new = np.stack([np.interp(t_src, t_orig, q_orig[:, j]) for j in range(q_orig.shape[1])], axis=-1)
        rp_new = np.stack([np.interp(t_src, t_orig, bp_orig[:, 0, k]) for k in range(3)], axis=-1)
        rq_new = q_slerp_sequence(bq_orig[:, 0, :], t_src)
    else:
        n_new = n_orig
        q_new = q_orig.copy()
        rp_new = bp_orig[:, 0, :].copy()
        rq_new = q_hemisphere_continuous(bq_orig[:, 0, :])

    # 2. Smooth pelvic tilt soft-clamping
    rq_new = soft_clamp_pelvis_tilt(rq_new, tilt_knee_deg, tilt_max_deg)

    # 3. Zero-phase low-pass smoothing
    q_new = zero_phase_lowpass_1d(q_new, float(fps), cutoff_hz)
    rp_new = zero_phase_lowpass_1d(rp_new, float(fps), cutoff_hz)
    rq_new = zero_phase_lowpass_quat(rq_new, float(fps), cutoff_hz)
    # Re-apply tilt cap gently in case low-pass slightly overshot (Gaussian is non-negative so it won't, but safe)
    rq_new = soft_clamp_pelvis_tilt(rq_new, tilt_knee_deg, tilt_max_deg)

    # 4. Recompute all 14 bodies via exact FK + finite-difference velocities
    bp_new, bq_new = fk_fn(rp_new, rq_new, q_new)
    # Ensure hemisphere continuity per body for clean angular velocity differentiation
    for b in range(bq_new.shape[1]):
        bq_new[:, b, :] = q_hemisphere_continuous(bq_new[:, b, :])
    dt = 1.0 / float(fps)
    jv_new = finite_diff_vel(q_new, dt)
    blv_new = finite_diff_vel(bp_new, dt)
    bav_new = finite_diff_ang_vel_world(bq_new, dt)

    new_tilt = root_tilt_deg(bq_new[:, 0, :])

    dst.parent.mkdir(parents=True, exist_ok=True)
    np.savez(
        dst,
        fps=z["fps"],
        joint_pos=q_new.astype(np.float32),
        body_pos_w=bp_new.astype(np.float32),
        body_quat_w=bq_new.astype(np.float32),
        joint_vel=jv_new.astype(np.float32),
        body_lin_vel_w=blv_new.astype(np.float32),
        body_ang_vel_w=bav_new.astype(np.float32),
        body_names=z["body_names"],
        joint_names=z["joint_names"],
        robot=z["robot"],
        root_body=z["root_body"],
    )

    return {
        "clip": src.stem,
        "robot": robot,
        "orig_frames": n_orig,
        "new_frames": n_new,
        "fk_verify_pos_err_m": round(fk_pos_err, 6),
        "fk_verify_quat_err": round(fk_quat_err, 6),
        "orig_max_tilt_deg": round(float(orig_tilt.max()), 2),
        "new_max_tilt_deg": round(float(new_tilt.max()), 2),
        "orig_gt20_frames": int((orig_tilt > 20.0).sum()),
        "new_gt20_frames": int((new_tilt > 20.0).sum()),
        "orig_max_qd_rad_s": round(float(np.max(np.abs(jv_orig))), 2),
        "new_max_qd_rad_s": round(float(np.max(np.abs(jv_new))), 2),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--robot", choices=["q1", "bumi"], required=True)
    p.add_argument(
        "--q1-fk-json",
        type=Path,
        default=Path("resources/policies/q1/mimic/q1-mimic-20000-c86467178c4313cb/bundle/model/q1/q1.json"),
    )
    p.add_argument("--speed", type=float, default=0.90)
    p.add_argument("--tilt-knee-deg", type=float, default=15.0)
    p.add_argument("--tilt-max-deg", type=float, default=20.0)
    p.add_argument("--cutoff-hz", type=float, default=5.0)
    args = p.parse_args()
    stats = optimize_npz(
        args.input,
        args.output,
        args.robot,
        args.q1_fk_json if args.robot == "q1" else None,
        args.speed,
        args.tilt_knee_deg,
        args.tilt_max_deg,
        args.cutoff_hz,
    )
    print(json.dumps(stats, ensure_ascii=False))


if __name__ == "__main__":
    main()

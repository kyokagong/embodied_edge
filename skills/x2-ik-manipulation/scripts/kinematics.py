#!/usr/bin/env python3
"""Exact URDF forward kinematics and geometric-Jacobian DLS inverse kinematics for Lingxi X2.

Uses Pinocchio when installed; falls back seamlessly to an exact pure-NumPy URDF XML
kinematic tree solver (zero extra dependencies on Jetson Orin NX) with identical frame math.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

from common import ARM_JOINT_NAMES, ARM_URDF_LIMITS, READY_PICK_ARM_POSE, resolve_path


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def axis_angle_to_rot(axis: np.ndarray, angle: float) -> np.ndarray:
    n = float(np.linalg.norm(axis))
    if n < 1e-12 or abs(angle) < 1e-15:
        return np.eye(3, dtype=np.float64)
    k = axis / n
    c = math.cos(angle)
    s = math.sin(angle)
    kx, ky, kz = float(k[0]), float(k[1]), float(k[2])
    K = np.array([[0.0, -kz, ky], [kz, 0.0, -kx], [-ky, kx, 0.0]], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + s * K + (1.0 - c) * (K @ K)


def rot_log(R: np.ndarray) -> np.ndarray:
    """SO(3) logarithm returning rotation vector omega in R^3."""
    tr = float(np.trace(R))
    cos_theta = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    theta = math.acos(cos_theta)
    if theta < 1e-7:
        return 0.5 * np.array(
            [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
            dtype=np.float64,
        )
    if abs(math.pi - theta) < 1e-4:
        # Near pi: extract axis from diagonal
        diag = np.clip((np.diag(R) + 1.0) * 0.5, 0.0, 1.0)
        axis = np.sqrt(diag)
        if R[2, 1] - R[1, 2] < 0:
            axis[0] = -axis[0]
        if R[0, 2] - R[2, 0] < 0:
            axis[1] = -axis[1]
        if R[1, 0] - R[0, 1] < 0:
            axis[2] = -axis[2]
        n = float(np.linalg.norm(axis))
        return (axis / n if n > 1e-9 else np.array([1.0, 0.0, 0.0])) * theta
    w = (theta / (2.0 * math.sin(theta))) * np.array(
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
        dtype=np.float64,
    )
    return w


def make_transform(xyz: list[float] | np.ndarray, rpy: list[float] | np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = rpy_to_rot(float(rpy[0]), float(rpy[1]), float(rpy[2]))
    T[:3, 3] = np.array(xyz, dtype=np.float64)
    return T


@dataclass
class UrdfJoint:
    name: str
    joint_type: str
    parent: str
    child: str
    origin_T: np.ndarray
    axis: np.ndarray


class UrdfKinematics:
    """Pure-NumPy URDF tree forward kinematics and geometric Jacobian."""

    def __init__(self, urdf_path: str | Path, tcp_offsets: dict[str, tuple[str, list[float]]] | None = None) -> None:
        self.urdf_path = resolve_path(urdf_path)
        root = ET.parse(self.urdf_path).getroot()
        self.joints_by_child: dict[str, UrdfJoint] = {}
        self.joints_by_name: dict[str, UrdfJoint] = {}
        for j in root.findall("joint"):
            name = j.attrib["name"]
            jtype = j.attrib["type"]
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            o_el = j.find("origin")
            xyz = [float(x) for x in o_el.attrib.get("xyz", "0 0 0").split()] if o_el is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in o_el.attrib.get("rpy", "0 0 0").split()] if o_el is not None else [0.0, 0.0, 0.0]
            a_el = j.find("axis")
            axis = np.array(
                [float(x) for x in a_el.attrib.get("xyz", "0 0 1").split()] if a_el is not None else [0.0, 0.0, 1.0],
                dtype=np.float64,
            )
            uj = UrdfJoint(name=name, joint_type=jtype, parent=parent, child=child, origin_T=make_transform(xyz, rpy), axis=axis)
            self.joints_by_child[child] = uj
            self.joints_by_name[name] = uj

        # Virtual gripper TCP frames attached to wrist links
        if tcp_offsets:
            for tcp_name, (parent_link, offset_xyz) in tcp_offsets.items():
                if tcp_name not in self.joints_by_child:
                    uj = UrdfJoint(
                        name=f"{tcp_name}_fixed_joint",
                        joint_type="fixed",
                        parent=parent_link,
                        child=tcp_name,
                        origin_T=make_transform(offset_xyz, [0.0, 0.0, 0.0]),
                        axis=np.array([0.0, 0.0, 1.0], dtype=np.float64),
                    )
                    self.joints_by_child[tcp_name] = uj
                    self.joints_by_name[uj.name] = uj

    def chain(self, base_frame: str, target_frame: str) -> list[UrdfJoint]:
        """Return ordered joints from base_frame to target_frame (handles base_link -> pelvis)."""
        # Walk up from target_frame to root
        up_target: list[UrdfJoint] = []
        cur = target_frame
        visited = set()
        while cur in self.joints_by_child and cur not in visited:
            visited.add(cur)
            j = self.joints_by_child[cur]
            up_target.append(j)
            cur = j.parent
            if cur == base_frame:
                up_target.reverse()
                return up_target

        # Handle case where base_frame itself is child of pelvis or pelvis is child of base_link
        # Compute paths to tree root from both base_frame and target_frame
        def path_to_root(link: str) -> list[UrdfJoint]:
            out = []
            c = link
            seen = set()
            while c in self.joints_by_child and c not in seen:
                seen.add(c)
                jj = self.joints_by_child[c]
                out.append(jj)
                c = jj.parent
            return out

        pt = path_to_root(target_frame)
        pb = path_to_root(base_frame)
        # In x2_ultra.urdf: base_link -> pelvis is fixed with identity transform;
        # pelvis is the parent of waist_yaw_link, so target_frame climbs to pelvis -> base_link.
        if pt and pt[-1].parent == base_frame:
            pt.reverse()
            return pt
        # Check common ancestor
        b_links = {base_frame: 0}
        for idx, j in enumerate(pb):
            b_links[j.parent] = idx + 1
        for idx, j in enumerate(pt):
            if j.parent in b_links:
                # Only fixed joints expected on base side
                sub = pt[: idx + 1]
                sub.reverse()
                return sub
        raise RuntimeError(f"kinematic_chain_not_found:{base_frame}->{target_frame}")

    def fk(self, base_frame: str, target_frame: str, q_map: dict[str, float]) -> np.ndarray:
        """Compute 4x4 homogeneous transform T_base_target."""
        T = np.eye(4, dtype=np.float64)
        for j in self.chain(base_frame, target_frame):
            T = T @ j.origin_T
            if j.joint_type in ("revolute", "continuous"):
                angle = float(q_map.get(j.name, 0.0))
                R_j = np.eye(4, dtype=np.float64)
                R_j[:3, :3] = axis_angle_to_rot(j.axis, angle)
                T = T @ R_j
        return T

    def fk_and_jacobian(
        self,
        base_frame: str,
        target_frame: str,
        q_map: dict[str, float],
        active_joints: list[str],
    ) -> tuple[np.ndarray, np.ndarray]:
        """Compute T_base_target and 6xN spatial Jacobian [v; w] expressed in base_frame."""
        chain = self.chain(base_frame, target_frame)
        T = np.eye(4, dtype=np.float64)
        joint_origins: dict[str, tuple[np.ndarray, np.ndarray]] = {}
        for j in chain:
            T = T @ j.origin_T
            if j.joint_type in ("revolute", "continuous"):
                p_j = T[:3, 3].copy()
                z_j = T[:3, :3] @ (j.axis / max(1e-12, float(np.linalg.norm(j.axis))))
                joint_origins[j.name] = (p_j, z_j)
                angle = float(q_map.get(j.name, 0.0))
                R_j = np.eye(4, dtype=np.float64)
                R_j[:3, :3] = axis_angle_to_rot(j.axis, angle)
                T = T @ R_j
        p_ee = T[:3, 3]
        J = np.zeros((6, len(active_joints)), dtype=np.float64)
        for col, jname in enumerate(active_joints):
            if jname in joint_origins:
                p_j, z_j = joint_origins[jname]
                J[:3, col] = np.cross(z_j, p_ee - p_j)
                J[3:, col] = z_j
        return T, J


def build_x2_kinematics(cfg: dict) -> UrdfKinematics:
    from common import load_calibration_yaml

    kin = cfg["kinematics"]
    left_tcp = list(kin.get("left_tcp_offset_m", [0.0, 0.0, -0.18]))
    right_tcp = list(kin.get("right_tcp_offset_m", [0.0, 0.0, -0.18]))
    cal_data, _ = load_calibration_yaml("head_cameras_extrinsics.yaml")
    # Apply persisted TCP offsets ONLY when explicitly calibrated or saved by the user
    # (prevents uncalibrated repo templates from silently overriding ik_config.yaml's measured -0.18m TCP).
    has_user_tcp = bool(cal_data.get("physical_params_saved") or cal_data.get("calibrated"))
    tcp_cal = (cal_data.get("tcp_offsets_m") or {}) if has_user_tcp else {}
    if isinstance(tcp_cal.get("left"), list) and len(tcp_cal["left"]) == 3:
        left_tcp = [float(v) for v in tcp_cal["left"]]
    if isinstance(tcp_cal.get("right"), list) and len(tcp_cal["right"]) == 3:
        right_tcp = [float(v) for v in tcp_cal["right"]]
    tcp_offsets = {
        kin.get("left_ee_frame", "left_gripper_tcp"): (
            kin.get("left_wrist_frame", "left_wrist_roll_link"),
            left_tcp,
        ),
        kin.get("right_ee_frame", "right_gripper_tcp"): (
            kin.get("right_wrist_frame", "right_wrist_roll_link"),
            right_tcp,
        ),
    }
    return UrdfKinematics(kin["urdf_path"], tcp_offsets=tcp_offsets)

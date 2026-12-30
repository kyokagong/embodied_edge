#!/usr/bin/env python3
"""Shared constants (aligned 100% with crates/edge-core/src/x2.rs) and stdlib HTTP client."""
from __future__ import annotations

import json
import os
from pathlib import Path
import time
import urllib.error
import urllib.request
import yaml

# Exact 14-DOF arm joint names and URDF limits from crates/edge-core/src/x2.rs
ARM_JOINT_NAMES = [
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_yaw_joint",
    "left_wrist_pitch_joint",
    "left_wrist_roll_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_yaw_joint",
    "right_wrist_pitch_joint",
    "right_wrist_roll_joint",
]

ARM_URDF_LIMITS = [
    (-3.08, 2.04),
    (-0.061, 2.993),
    (-2.556, 2.556),
    (-2.3556, 0.0),
    (-2.556, 2.556),
    (-0.558, 0.558),
    (-1.571, 0.724),
    (-3.08, 2.04),
    (-2.993, 0.061),
    (-2.556, 2.556),
    (-2.3556, 0.0),
    (-2.556, 2.556),
    (-0.558, 0.558),
    (-0.724, 1.571),
]

HEAD_JOINT_NAMES = ["head_yaw_joint", "head_pitch_joint"]
HEAD_URDF_LIMITS = [(-0.366, 0.366), (-0.3838, 0.3838)]
WAIST_JOINT_NAMES = ["waist_yaw_joint", "waist_pitch_joint", "waist_roll_joint"]


def extract_waist_q_map(tel: dict | None) -> dict[str, float]:
    """Extract live 3-DOF waist joint feedback angles from telemetry (0.0 fallback if absent)."""
    q_map: dict[str, float] = {n: 0.0 for n in WAIST_JOINT_NAMES}
    if not isinstance(tel, dict):
        return q_map
    for j in tel.get("joints", []):
        name = j.get("name")
        fb = j.get("feedback")
        if name in q_map and fb is not None and not j.get("stale"):
            q_map[name] = float(fb)
    return q_map


def extract_body_q_map(tel: dict) -> dict[str, float]:
    """Extract live waist (3-DOF) + head (2-DOF) + arm (14-DOF) feedback angles from telemetry."""
    q_map: dict[str, float] = {}
    for j in tel.get("joints", []):
        name = j.get("name")
        fb = j.get("feedback")
        if name and fb is not None and not j.get("stale"):
            if name in WAIST_JOINT_NAMES or name in HEAD_JOINT_NAMES or name in ARM_JOINT_NAMES:
                q_map[name] = float(fb)
    for n in WAIST_JOINT_NAMES + HEAD_JOINT_NAMES:
        q_map.setdefault(n, 0.0)
    return q_map

STOW_ARM_POSE = [
    0.40, 0.00, 0.00, -1.16, 0.00, 0.00, 0.00,
    0.40, 0.00, 0.00, -1.16, 0.00, 0.00, 0.00,
]

# Waist-to-chest retracted-elbow horizontal ready-pick neutral posture (matches edge-core READY_PICK_ARM_POSE):
# Elbows tucked at waist sides (x≈-0.01m), wrists above tabletop/box height (z≈0.30m), OmniPicker + D405 horizontal forward.
READY_PICK_ARM_POSE = [
    0.15, 0.22, 0.00, -2.22, 0.00, 0.35, 0.00,
    0.15, -0.22, 0.00, -2.22, 0.00, 0.35, 0.00,
]

DEFAULT_MAX_ARM_VEL_RAD_S = 0.5
MAX_ALLOWED_ARM_VEL_RAD_S = 1.5
MAX_SEQUENCE_FRAMES = 1500


def clamp_q14_to_urdf(q14: list[float] | tuple[float, ...], eps: float = 1e-4) -> list[float]:
    """Clamp all 14 arm joint values strictly inside ARM_URDF_LIMITS.

    Real hardware encoders at rest/stow can drift a few milliradians past URDF hard bounds
    (e.g. left_shoulder_roll_joint = -0.0739 vs [-0.0610, 2.9930]), which would otherwise
    cause control-core to reject frame[0] with HTTP 422 even for the inactive arm.
    """
    if len(q14) != 14:
        raise ValueError(f"expected 14 arm joints, got {len(q14)}")
    out: list[float] = []
    for val, (lo, hi) in zip(q14, ARM_URDF_LIMITS):
        v = float(val)
        lo_s = lo + eps
        hi_s = hi - eps
        if v < lo_s:
            v = lo_s
        elif v > hi_s:
            v = hi_s
        out.append(v)
    return out


def repo_root() -> Path:
    env_root = os.environ.get("EMBODIED_EDGE_ROOT")
    if env_root:
        return Path(env_root)
    return Path(__file__).resolve().parents[3]


def resolve_path(rel_or_abs: str | Path) -> Path:
    p = Path(rel_or_abs)
    if p.is_absolute():
        return p
    if p.exists():
        return p.resolve()
    cand = repo_root() / p
    if cand.exists():
        return cand.resolve()
    return p


def load_yaml_config(path: str | Path) -> dict:
    p = resolve_path(path)
    return yaml.safe_load(p.read_text(encoding="utf-8"))


def calibration_persist_dir() -> Path:
    """Return persistent calibration directory that survives release upgrades on X2.
    Priority:
      1) EMBODIED_EDGE_CALIBRATION_DIR env var
      2) <base_dir>/config/calibration when running under <base_dir>/releases/<sha>/...
      3) <repo_root>/resources/robots/x2/calibration
    """
    env_dir = os.environ.get("EMBODIED_EDGE_CALIBRATION_DIR")
    if env_dir:
        return Path(env_dir)
    root = repo_root().resolve()
    if root.parent.name == "releases":
        return root.parent.parent / "config" / "calibration"
    return root / "resources" / "robots" / "x2" / "calibration"


def resolve_calibration_file(filename: str, fallback_rel: str | None = None) -> Path:
    persisted = calibration_persist_dir() / filename
    if persisted.is_file():
        return persisted
    if fallback_rel:
        fb = resolve_path(fallback_rel)
        if fb.is_file():
            return fb
    bundled = repo_root() / "resources" / "robots" / "x2" / "calibration" / filename
    return bundled


def load_calibration_yaml(filename: str, fallback_rel: str | None = None) -> tuple[dict, Path]:
    p = resolve_calibration_file(filename, fallback_rel=fallback_rel)
    if p.is_file():
        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        if isinstance(data, dict):
            return data, p
    return {}, p


def save_calibration_yaml(filename: str, data: dict) -> Path:
    d = calibration_persist_dir()
    d.mkdir(parents=True, exist_ok=True)
    p = d / filename
    p.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return p


def probe_log_dir() -> Path:
    """Resolve persistent diagnostic probe directory (survives release upgrades on X2).

    Priority:
      1) EMBODIED_EDGE_PROBE_DIR env var
      2) <EMBODIED_EDGE_LOG_DIR>/probes env var
      3) <base_dir>/logs/probes when running under <base_dir>/releases/<sha>/...
      4) <repo_root>/artifacts/x2/probes
    """
    env_probe = os.environ.get("EMBODIED_EDGE_PROBE_DIR", "").strip()
    if env_probe:
        return Path(env_probe)
    env_log = os.environ.get("EMBODIED_EDGE_LOG_DIR", "").strip()
    if env_log:
        return Path(env_log) / "probes"
    root = repo_root().resolve()
    if root.parent.name == "releases":
        return root.parent.parent / "logs" / "probes"
    return root / "artifacts" / "x2" / "probes"


def append_probe_jsonl(filename: str, record: dict) -> str | None:
    """Best-effort JSONL diagnostic probe writer; never raises into perception/control paths."""
    if os.environ.get("EMBODIED_EDGE_DISABLE_PROBES", "").strip().lower() in ("1", "true", "yes"):
        return None
    try:
        from datetime import datetime, timezone

        d = probe_log_dir()
        d.mkdir(parents=True, exist_ok=True)
        path = d / filename
        envelope = {
            "ts_utc": datetime.now(timezone.utc).isoformat(),
            "mono_ms": round(time.monotonic() * 1000.0, 1),
            "pid": os.getpid(),
        }
        envelope.update(record)
        line = json.dumps(envelope, ensure_ascii=False, separators=(",", ":"), default=str) + "\n"
        with path.open("a", encoding="utf-8") as f:
            f.write(line)
        return str(path)
    except Exception:
        return None


class ControlCoreHttp:
    """Zero-dependency HTTP client for control-core (works on Jetson Orin without httpx)."""

    def __init__(self, base_url: str, timeout_s: float = 5.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout_s = float(timeout_s)

    def _url(self, path: str) -> str:
        if not path.startswith("/"):
            path = "/" + path
        return self.base_url + path

    def get_bytes(self, path: str) -> tuple[bytes, dict[str, str]]:
        req = urllib.request.Request(self._url(path), method="GET")
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                hdrs = {k.lower(): v for k, v in resp.headers.items()}
                return resp.read(), hdrs
        except urllib.error.HTTPError as e:
            body = e.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"http_get_failed:{path}:{e.code}:{body}") from e

    def get_json(self, path: str) -> dict:
        data, _ = self.get_bytes(path)
        return json.loads(data.decode("utf-8"))

    def post_json(self, path: str, payload: dict) -> dict:
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        req = urllib.request.Request(
            self._url(path),
            data=raw,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            body = e.read().decode("utf-8", errors="replace")
            raise RuntimeError(f"http_post_failed:{path}:{e.code}:{body}") from e

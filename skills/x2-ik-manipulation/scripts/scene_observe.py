#!/usr/bin/env python3
"""Stage 1 (Read-Only Scene Discovery): Capture upright robot-perspective camera frames
(front_center wide view + 180-deg rectified head rgbd_rgb close-up) and query the configured VLM
to analyze visible objects, their robot-frame side (left/center/right), and next action.
Never sends any hardware motion command.
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import re
import sys
import urllib.error
import urllib.request
import numpy as np

from common import ControlCoreHttp, load_yaml_config
from vision_locate import load_extrinsics_meta


def _post_vlm(url: str, payload: dict, headers: dict, timeout_s: float = 40.0) -> dict:
    req = urllib.request.Request(
        url,
        data=json.dumps(payload).encode("utf-8"),
        headers=headers,
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _prepare_jpeg_for_vlm(raw_bytes: bytes, rotate_180: bool = False, max_width: int = 960) -> bytes:
    import cv2

    img = cv2.imdecode(np.frombuffer(raw_bytes, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return raw_bytes
    if rotate_180:
        img = cv2.rotate(img, cv2.ROTATE_180)
    h, w = img.shape[:2]
    if w > max_width:
        scale = max_width / float(w)
        img = cv2.resize(img, (max_width, max(1, int(round(h * scale)))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    return buf.tobytes() if ok else raw_bytes


def observe_scene(cfg: dict, target_desc: str | None = None) -> dict:
    provider = os.environ.get("AGENT_VLM_PROVIDER", "openai_compat").strip()
    base_url = os.environ.get("AGENT_VLM_BASE_URL", "").strip().rstrip("/")
    model = os.environ.get("AGENT_VLM_MODEL", "").strip()
    api_key = os.environ.get("AGENT_VLM_API_KEY", "").strip()
    if not base_url or not model:
        raise RuntimeError("vlm_not_configured: configure a vision-capable model in Console Agent Config")

    cc = ControlCoreHttp(cfg["control_core"]["base_url"], timeout_s=cfg["control_core"]["timeout_s"])
    tel = cc.get_json("/v1/x2/telemetry")
    _, image_rotated_180 = load_extrinsics_meta(cfg)

    joints = {j["name"]: j for j in tel.get("joints", [])}
    head_yaw = float((joints.get("head_yaw_joint") or {}).get("feedback") or 0.0)
    head_pitch = float((joints.get("head_pitch_joint") or {}).get("feedback") or 0.0)
    runtime_state = (tel.get("runtime") or {}).get("state")

    images: list[tuple[str, bytes]] = []
    cameras_used: list[str] = []

    try:
        front_bytes, _ = cc.get_bytes("/v1/x2/vision/front_center/frame.jpg")
        images.append(("front_center", _prepare_jpeg_for_vlm(front_bytes, rotate_180=False)))
        cameras_used.append("front_center")
    except Exception:
        pass

    try:
        rgbd_bytes, _ = cc.get_bytes("/v1/x2/vision/rgbd_rgb/frame.jpg")
        images.append(("rgbd_rgb", _prepare_jpeg_for_vlm(rgbd_bytes, rotate_180=image_rotated_180)))
        cameras_used.append("rgbd_rgb")
    except Exception:
        pass

    if not images:
        raise RuntimeError("no_camera_frames_available")

    cam_desc_lines = []
    for idx, (cid, _) in enumerate(images, start=1):
        if cid == "front_center":
            cam_desc_lines.append(
                f"Image {idx} (front_center): wide-angle upright first-person forward camera."
            )
        else:
            cam_desc_lines.append(
                f"Image {idx} (rgbd_rgb): close-up downward-tilted upright head RGB-D manipulation camera (already rectified upright)."
            )

    target_clause = (
        f"The user is specifically looking for target: '{target_desc}'. "
        "Carefully distinguish objects on the table/box directly in front of the robot vs background/floor objects."
        if target_desc
        else "List the main manipulable objects visible in front of the robot."
    )

    prompt = (
        "You are the vision perception module of humanoid robot Lingxi X2.\n"
        + "\n".join(cam_desc_lines)
        + "\nCoordinate convention for ALL images (already upright first-person robot view):\n"
        "- Left half of the image = robot's LEFT side (left arm).\n"
        "- Center of the image = directly ahead of robot.\n"
        "- Right half of the image = robot's RIGHT side (right arm).\n"
        + target_clause
        + "\nReturn ONLY valid JSON without markdown fences:\n"
        "{\n"
        '  "scene_summary": "concise Chinese description of what is in front of the robot",\n'
        '  "objects": [\n'
        '    {"name": "object name", "side_in_robot_frame": "left|center|right", "visible_in": "front_center|rgbd|both", "approx_distance": "near|medium|far", "note": "brief location note"}\n'
        "  ],\n"
        '  "target_check": {\n'
        f'    "target": {json.dumps(target_desc, ensure_ascii=False)},\n'
        '    "found": true,\n'
        '    "visible_in_front": true,\n'
        '    "visible_in_rgbd": true,\n'
        '    "side_in_robot_frame": "left|center|right|unknown",\n'
        '    "recommended_arm": "left|right|none",\n'
        '    "suggested_next_action": "x2_ik_locate_target|x2_head_look|x2_locomotion_move|not_found",\n'
        '    "reason": "brief Chinese reason"\n'
        "  }\n"
        "}"
    )

    if provider == "gemini_native":
        url = f"{base_url}/models/{model}:generateContent"
        parts: list[dict] = [{"text": prompt}]
        for _, img_bytes in images:
            parts.append({"inlineData": {"mimeType": "image/jpeg", "data": base64.b64encode(img_bytes).decode("ascii")}})
        payload = {
            "contents": [{"role": "user", "parts": parts}],
            "generationConfig": {
                "thinkingConfig": {"thinkingBudget": 0},
            },
        }
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["x-goog-api-key"] = api_key
        try:
            data = _post_vlm(url, payload, headers)
        except urllib.error.HTTPError as e:
            body = e.read().decode("utf-8", errors="replace")[:360]
            raise RuntimeError(f"vlm_http_{e.code}:{body}") from e
        resp_parts = data["candidates"][0]["content"]["parts"]
        text = "\n".join(p.get("text", "") for p in resp_parts if not p.get("thought"))
    else:
        url = base_url if base_url.endswith("/chat/completions") else f"{base_url}/chat/completions"
        content: list[dict] = [{"type": "text", "text": prompt}]
        for _, img_bytes in images:
            b64 = base64.b64encode(img_bytes).decode("ascii")
            content.append({"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}})
        payload = {
            "model": model,
            "messages": [{"role": "user", "content": content}],
        }
        if provider != "amazon_bedrock" and ("aliyuncs.com" in base_url or "qwen" in model.lower()):
            payload["enable_thinking"] = False
        headers = {"Content-Type": "application/json"}
        if api_key:
            headers["Authorization"] = f"Bearer {api_key}"
        try:
            data = _post_vlm(url, payload, headers)
            text = data["choices"][0]["message"].get("content") or ""
        except urllib.error.HTTPError as e:
            err_body = e.read().decode("utf-8", errors="replace")[:360]
            if e.code in (400, 422) and "enable_thinking" in payload:
                payload.pop("enable_thinking", None)
                try:
                    data = _post_vlm(url, payload, headers)
                    text = data["choices"][0]["message"].get("content") or ""
                except urllib.error.HTTPError as e2:
                    b2 = e2.read().decode("utf-8", errors="replace")[:360]
                    raise RuntimeError(f"vlm_http_{e2.code}:{b2}") from e2
            elif e.code == 400 and "/responses" in err_body:
                resp_url = (
                    base_url[:-len("/chat/completions")] + "/responses"
                    if base_url.endswith("/chat/completions")
                    else f"{base_url}/responses"
                )
                r_parts: list[dict] = [{"type": "input_text", "text": prompt}]
                for _, img_bytes in images:
                    b64 = base64.b64encode(img_bytes).decode("ascii")
                    r_parts.append({"type": "input_image", "image_url": f"data:image/jpeg;base64,{b64}"})
                r_payload = {"model": model, "input": [{"role": "user", "content": r_parts}]}
                try:
                    rdata = _post_vlm(resp_url, r_payload, headers)
                except urllib.error.HTTPError as e2:
                    b2 = e2.read().decode("utf-8", errors="replace")[:360]
                    raise RuntimeError(f"vlm_http_{e2.code}:{b2}") from e2
                chunks = []
                for item in rdata.get("output") or []:
                    if item.get("type") == "message":
                        for c in item.get("content") or []:
                            if c.get("type") in ("output_text", "text") and c.get("text"):
                                chunks.append(c["text"])
                text = "\n".join(chunks) or str(rdata.get("output_text") or "")
            else:
                raise RuntimeError(f"vlm_http_{e.code}:{err_body}") from e

    match = re.search(r"\{.*\}", text, re.S)
    if not match:
        raise RuntimeError(f"vlm_invalid_json:{text[:240]}")
    parsed = json.loads(match.group(0))
    return {
        "ok": True,
        "cameras_used": cameras_used,
        "rgbd_rectified_180": image_rotated_180,
        "head_q_rad": [round(head_yaw, 4), round(head_pitch, 4)],
        "runtime_state": runtime_state,
        "scene_summary": parsed.get("scene_summary", ""),
        "objects": parsed.get("objects", []),
        "target_check": parsed.get("target_check"),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="skills/x2-ik-manipulation/config/ik_config.yaml")
    ap.add_argument("--control-core-url", default=None)
    ap.add_argument("--target", default=None, help="Optional target object focus, e.g. '水瓶'")
    args = ap.parse_args()
    try:
        cfg = load_yaml_config(args.config)
        if args.control_core_url:
            cfg["control_core"]["base_url"] = args.control_core_url
        print(json.dumps(observe_scene(cfg, args.target), ensure_ascii=False))
    except Exception as exc:
        print(json.dumps({"ok": False, "stage": "scene_observe", "error": str(exc)}, ensure_ascii=False))
        sys.exit(1)

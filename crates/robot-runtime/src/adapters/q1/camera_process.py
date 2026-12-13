#!/usr/bin/env python3
"""Read-only Q1 head RGB camera capture service for RPent /v1/camera/head."""
import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import signal
import threading
import time

import rclpy
from aimdk_msgs.srv import CaptureJpegImage
from PIL import Image


class HeadCameraCapture:
    def __init__(self, camera_id: str, width: int, height: int, fovy_deg: float, timeout_ms: int):
        self.camera_id = camera_id
        self.width = width
        self.height = height
        self.fovy_deg = fovy_deg
        self.timeout_ms = timeout_ms
        self._lock = threading.Lock()
        self._latest = None
        self._latest_at = 0.0
        rclpy.init(args=None)
        self._node = rclpy.create_node("embodied_q1_head_camera")
        self._client = self._node.create_client(
            CaptureJpegImage, "/aima/hal/camera/CaptureJpegImage"
        )

    def close(self):
        try:
            self._node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

    def capture(self):
        with self._lock:
            now = time.monotonic()
            if self._latest is not None and (now - self._latest_at) < 0.08:
                return self._latest
            if not self._client.wait_for_service(timeout_sec=0.5):
                raise RuntimeError("head_camera_service_unavailable")
            req = CaptureJpegImage.Request()
            req.camera_id = self.camera_id
            req.timeout_ms = self.timeout_ms
            fut = self._client.call_async(req)
            rclpy.spin_until_future_complete(self._node, fut, timeout_sec=1.5)
            if not fut.done() or fut.result() is None:
                raise RuntimeError("head_camera_capture_timeout")
            res = fut.result()
            if res.response.header.code != 0 or not res.jpeg.image.data:
                raise RuntimeError(
                    f"head_camera_capture_failed:code={res.response.header.code}"
                )
            raw_bytes = bytes(res.jpeg.image.data)
            with Image.open(io.BytesIO(raw_bytes)) as img:
                resized = img.convert("RGB").resize((self.width, self.height), Image.BILINEAR)
                buf = io.BytesIO()
                resized.save(buf, format="JPEG", quality=80)
                encoded = base64.b64encode(buf.getvalue()).decode("ascii")
            payload = {
                "image_b64": encoded,
                "meta": {
                    "camera_name": "head",
                    "width": self.width,
                    "height": self.height,
                    "fovy_deg": self.fovy_deg,
                },
            }
            self._latest = payload
            self._latest_at = time.monotonic()
            return payload


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8774)
    parser.add_argument("--camera-id", default="head_monocular_centra")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fovy-deg", type=float, default=80.0)
    parser.add_argument("--timeout-ms", type=int, default=1000)
    args = parser.parse_args()

    camera = HeadCameraCapture(
        args.camera_id, args.width, args.height, args.fovy_deg, args.timeout_ms
    )

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path != "/v1/camera/head":
                body = json.dumps({"error": "not_found"}).encode()
                self.send_response(404)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            try:
                payload = camera.capture()
                body = json.dumps(payload).encode()
                self.send_response(200)
            except Exception as exc:
                body = json.dumps({"error": str(exc)}).encode()
                self.send_response(503)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format, *args):
            return

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    stopping = False

    def handle_signal(_sig, _frame):
        nonlocal stopping
        if not stopping:
            stopping = True
            threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        camera.close()


if __name__ == "__main__":
    main()

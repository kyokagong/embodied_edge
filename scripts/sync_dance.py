#!/usr/bin/env python3
"""Synchronously trigger or stop a named dance on Q1 and Bumi via control-core HTTP API."""
import argparse
import json
import sys
import threading
import time
import urllib.error
import urllib.request

DEFAULT_DANCE = "motiondecode_dance_Pendulum_Shake_2_81574456"

# Edit host/port here directly, or override via --q1 HOST:PORT / --bumi HOST:PORT
DEFAULT_ROBOTS = {
    "q1": {"host": "192.168.54.41", "port": 8080},
    "bumi": {"host": "192.168.54.42", "port": 8080},
}


def parse_host_port(spec: str) -> dict:
    spec = spec.strip()
    if "://" in spec:
        spec = spec.split("://", 1)[1]
    spec = spec.rstrip("/")
    if ":" not in spec:
        raise ValueError(f"Expected HOST:PORT, got: {spec!r}")
    host, port_str = spec.rsplit(":", 1)
    return {"host": host, "port": int(port_str)}


def http_json(method: str, url: str, payload: dict | None, timeout: float) -> tuple[int, dict | str, float]:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    t0 = time.monotonic()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8", "replace")
            elapsed_ms = (time.monotonic() - t0) * 1000.0
            try:
                return resp.status, json.loads(raw), elapsed_ms
            except json.JSONDecodeError:
                return resp.status, raw, elapsed_ms
    except urllib.error.HTTPError as e:
        raw = e.read().decode("utf-8", "replace")
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        try:
            body = json.loads(raw)
        except json.JSONDecodeError:
            body = raw
        return e.code, body, elapsed_ms
    except Exception as e:
        elapsed_ms = (time.monotonic() - t0) * 1000.0
        return 0, {"error": str(e)}, elapsed_ms


def broadcast(targets: dict[str, dict], method: str, path: str, payload: dict | None, timeout: float) -> dict:
    barrier = threading.Barrier(len(targets))
    results: dict[str, dict] = {}
    lock = threading.Lock()

    def worker(name: str, cfg: dict):
        url = f"http://{cfg['host']}:{cfg['port']}{path}"
        barrier.wait()
        status, body, elapsed_ms = http_json(method, url, payload, timeout)
        with lock:
            results[name] = {
                "url": url,
                "status": status,
                "elapsed_ms": round(elapsed_ms, 2),
                "body": body,
            }

    threads = [threading.Thread(target=worker, args=(k, v)) for k, v in targets.items()]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return results


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Synchronously play/stop a dance on Q1 and Bumi.",
    )
    parser.add_argument(
        "action",
        nargs="?",
        default="play",
        choices=["play", "stop", "list"],
        help="Action to run: play (default), stop, or list",
    )
    parser.add_argument(
        "--dance",
        default=DEFAULT_DANCE,
        help=f"Dance name to play (default: {DEFAULT_DANCE})",
    )
    parser.add_argument(
        "--mode",
        default="stand",
        choices=["stand", "disarm", "stop"],
        help="Stop mode for 'stop' action: stand (default, hold neutral) or disarm",
    )
    parser.add_argument(
        "--q1",
        metavar="HOST:PORT",
        help=f"Override Q1 host:port (default: {DEFAULT_ROBOTS['q1']['host']}:{DEFAULT_ROBOTS['q1']['port']})",
    )
    parser.add_argument(
        "--bumi",
        metavar="HOST:PORT",
        help=f"Override Bumi host:port (default: {DEFAULT_ROBOTS['bumi']['host']}:{DEFAULT_ROBOTS['bumi']['port']})",
    )
    parser.add_argument(
        "--only",
        choices=["q1", "bumi"],
        help="Send only to one robot (useful for testing)",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Before 'play', query /v1/dances on all targets and abort if any robot is unavailable or missing the dance",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="HTTP request timeout in seconds (default: 5.0)",
    )
    args = parser.parse_args()

    targets = {k: dict(v) for k, v in DEFAULT_ROBOTS.items()}
    if args.q1:
        targets["q1"] = parse_host_port(args.q1)
    if args.bumi:
        targets["bumi"] = parse_host_port(args.bumi)
    if args.only:
        targets = {args.only: targets[args.only]}

    if args.action == "list":
        res = broadcast(targets, "GET", "/v1/dances", None, args.timeout)
        print(json.dumps(res, indent=2, ensure_ascii=False))
        return 0 if all(r["status"] == 200 for r in res.values()) else 1

    if args.action == "play":
        if args.check:
            pre = broadcast(targets, "GET", "/v1/dances", None, args.timeout)
            bad = []
            for name, r in pre.items():
                body = r["body"] if isinstance(r["body"], dict) else {}
                if r["status"] != 200 or not body.get("execution_available"):
                    bad.append(f"{name}: unavailable ({r['status']} {r['body']})")
                elif args.dance not in (body.get("dances") or []):
                    bad.append(f"{name}: dance '{args.dance}' not in available dances")
            if bad:
                print("Preflight check failed, aborting sync play:", file=sys.stderr)
                for msg in bad:
                    print("  -", msg, file=sys.stderr)
                return 2
        res = broadcast(targets, "POST", "/v1/dance/play", {"name": args.dance}, args.timeout)
        print(json.dumps({"action": "play", "dance": args.dance, "results": res}, indent=2, ensure_ascii=False))
        return 0 if all(r["status"] == 200 for r in res.values()) else 1

    if args.action == "stop":
        res = broadcast(targets, "POST", "/v1/dance/stop", {"mode": args.mode}, args.timeout)
        print(json.dumps({"action": "stop", "mode": args.mode, "results": res}, indent=2, ensure_ascii=False))
        return 0 if all(r["status"] == 200 for r in res.values()) else 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

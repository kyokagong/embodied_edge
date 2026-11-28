#!/usr/bin/env python3
"""Exercise local software deployment only; never select an SDK/native stack."""
import argparse
import json
import pathlib
import signal
import subprocess
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--report", type=pathlib.Path)
    args = parser.parse_args()
    binary = ROOT / "target/debug/edge-deploy"
    config = ROOT / "config/deployments/examples/blinkmorph-software.stack.yaml"
    stop_marker = ROOT / ".local/blinkmorph/mocap.stop"
    assert "kind: SoftwareStack" in config.read_text()
    assert not stop_marker.exists(), "existing stop marker requires operator attention"
    # Idempotent initialization retains existing private keys and rejects changed configs.
    subprocess.run([str(ROOT / "target/debug/blinkmorph-software-init"), "--root", str(ROOT)], check=True)
    with tempfile.TemporaryDirectory(prefix="blinkmorph-stack-", dir=ROOT / ".local") as directory:
        state = pathlib.Path(directory) / "supervisor"

        def command(*argv):
            result = subprocess.run([str(binary), "stack", *map(str, argv)], check=True, capture_output=True, text=True)
            return json.loads(result.stdout)

        common = ["--root", ROOT, "--bin-dir", ROOT / "target/debug", "--state-dir", state]
        assert command("preflight", config, "--root", ROOT, "--bin-dir", ROOT / "target/debug")["spawned"] is False
        for release in ("synthetic-r1", "synthetic-r2"):
            command("stage", config, "--release", release, *common)
            assert command("activate", release, "--state-dir", state)["started"] is False
        assert command("revert", "--state-dir", state)["started"] is False
        assert json.loads((state / "selection.json").read_text())["active"] == "synthetic-r1"
        with (pathlib.Path(directory) / "supervisor.log").open("w+") as log:
            owner = subprocess.Popen([str(binary), "stack", "run", "--state-dir", str(state)], stdout=log, stderr=log)
            try:
                deadline = time.monotonic() + 70
                while True:
                    status = command("status", "--state-dir", state)
                    if status.get("running") is True and len(status.get("processes", [])) == 3:
                        break
                    assert owner.poll() is None, "supervisor exited before ready"
                    assert time.monotonic() < deadline, "software stack readiness timeout"
                    time.sleep(0.1)
                assert status["automatic_motion_resume"] is False
                assert all(child["running"] for child in status["processes"])
                assert command("stop", "--state-dir", state, "--timeout-ms", "15000")["stopped"] is True
                assert owner.wait(timeout=5) == 0
                stopped = command("status", "--state-dir", state)
                assert stopped["running"] is False and stopped["owner_lock_held"] is False
                assert all(not child["running"] for child in stopped["processes"])
                report = {"software_stack_only": True, "sdk_started": False, "pico_native_capture": False,
                          "stage_activate_revert": True, "services_started": ["runtime", "mocap", "console"],
                          "explicit_stop_and_reap": True, "automatic_motion_resume": False}
                if args.report:
                    args.report.parent.mkdir(parents=True, exist_ok=True)
                    args.report.write_text(json.dumps(report, indent=2) + "\n")
                print(json.dumps(report))
            finally:
                if owner.poll() is None:
                    owner.send_signal(signal.SIGINT)
                    try:
                        owner.wait(timeout=15)
                    except subprocess.TimeoutExpired:
                        owner.kill()
                        owner.wait()
                log.seek(0)
                output = log.read()
                if output:
                    print(output[-3000:], file=__import__("sys").stderr)
                # Only remove the marker this test's owned receiver created.
                if owner.returncode == 0 and stop_marker.exists():
                    stop_marker.unlink()


if __name__ == "__main__":
    main()

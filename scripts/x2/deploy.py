#!/usr/bin/env python3
"""Deploy sealed Lingxi X2 Phase 1 package to Jetson Orin NX (/home/agi/embodied_edge)."""
import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "deploy/x2"))
from manage import verify_release


def deploy(args):
    package = args.package.resolve()
    verify_release(package)
    if not re.fullmatch(r"[a-zA-Z0-9.-]+", args.host):
        raise RuntimeError("invalid SSH host")
    ssh = [
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=8",
        "-p",
        str(args.port),
        f"{args.ssh_user}@{args.host}",
    ]

    def remote(cmd: list, **kwargs):
        return subprocess.run(ssh + [shlex.join(cmd)], check=True, **kwargs)

    stage = remote(
        ["mktemp", "-d", "/tmp/embodied-edge-x2.XXXXXX"],
        capture_output=True,
        text=True,
    ).stdout.strip()
    if not re.fullmatch(r"/tmp/embodied-edge-x2\.[A-Za-z0-9]+", stage):
        raise RuntimeError("invalid remote staging dir")

    with tempfile.TemporaryDirectory(prefix="x2-upload-") as tmp:
        archive = Path(tmp) / "x2-services.tar.gz"
        with tarfile.open(archive, "w:gz") as tar:
            tar.add(package, arcname=package.name)
        subprocess.run(
            [
                "scp",
                "-q",
                "-P",
                str(args.port),
                str(archive),
                f"{args.ssh_user}@{args.host}:{stage}/x2-services.tar.gz",
            ],
            check=True,
        )

    remote(["tar", "xzf", f"{stage}/x2-services.tar.gz", "-C", stage])
    staged_pkg = f"{stage}/{package.name}"

    active = f"{args.base_dir}/config/x2-active.json"
    # Stop existing stack cleanly before installing if active exists
    remote(
        [
            "bash",
            "-lc",
            f"if [ -f {shlex.quote(active)} ]; then "
            f"rel=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))[\"release\"])' {shlex.quote(active)}); "
            f"su - {shlex.quote(args.run_user)} -c \"python3 $rel/tools/manage.py --active {active} stop\" || true; fi",
        ]
    )

    install_cmd = [
        "python3",
        f"{staged_pkg}/tools/install.py",
        "--package",
        staged_pkg,
        "--base-dir",
        args.base_dir,
        "--user",
        args.run_user,
        "--listen",
        args.listen,
        "--media-listen",
        args.media_listen,
    ]
    if args.writable:
        install_cmd.append("--writable")

    out = remote(install_cmd, capture_output=True, text=True).stdout
    info = json.loads(out)
    remote(["rm", "-rf", stage])

    if not args.stage_only:
        rel = info["release"]
        # Preserve proxy env vars configured in /home/<run_user>/.bashrc or /root/.bashrc
        # (non-interactive `su -` otherwise drops them, causing LLM/VLM calls to miss local v2ray).
        proxy_bootstrap = (
            f"for rc in /root/.bashrc /home/{shlex.quote(args.run_user)}/.bashrc; do "
            "[ -r \"$rc\" ] && eval \"$(grep -E '^export (proxy|http_proxy|https_proxy|all_proxy|no_proxy|HTTP_PROXY|HTTPS_PROXY|ALL_PROXY|NO_PROXY)=' \"$rc\" 2>/dev/null)\"; "
            "done; "
            "CLEAN_NO_PROXY=\"$(printf '%s' \"${no_proxy:-$NO_PROXY}\" | tr -d ' ')\"; "
            "for loop in localhost 127.0.0.1 ::1; do "
            "case \",$CLEAN_NO_PROXY,\" in *\",$loop,\"*) ;; *) CLEAN_NO_PROXY=\"${CLEAN_NO_PROXY:+$CLEAN_NO_PROXY,}$loop\" ;; esac; "
            "done; "
            f"su -s /bin/bash {shlex.quote(args.run_user)} -c \""
            "export http_proxy=\\\"${http_proxy:-$HTTP_PROXY}\\\" "
            "https_proxy=\\\"${https_proxy:-$HTTPS_PROXY}\\\" "
            "all_proxy=\\\"${all_proxy:-$ALL_PROXY}\\\" "
            "no_proxy=\\\"$CLEAN_NO_PROXY\\\" "
            "HTTP_PROXY=\\\"${http_proxy:-$HTTP_PROXY}\\\" "
            "HTTPS_PROXY=\\\"${https_proxy:-$HTTPS_PROXY}\\\" "
            "ALL_PROXY=\\\"${all_proxy:-$ALL_PROXY}\\\" "
            "NO_PROXY=\\\"$CLEAN_NO_PROXY\\\"; "
            f"python3 {shlex.quote(rel + '/tools/manage.py')} --active {shlex.quote(active)} start\""
        )
        start_out = remote(["bash", "-c", proxy_bootstrap], capture_output=True, text=True).stdout
        info["start"] = json.loads(start_out)

        # Prune superseded old releases under <base_dir>/releases/ ONLY after the new release starts healthy.
        if not args.keep_old and info["start"].get("ready"):
            active_name = Path(rel).name
            releases_dir = f"{args.base_dir}/releases"
            prune_py = (
                "import json, pathlib, shutil, sys\n"
                "rdir = pathlib.Path(sys.argv[1])\n"
                "keep = sys.argv[2]\n"
                "removed = []\n"
                "for p in (sorted(rdir.iterdir()) if rdir.is_dir() else []):\n"
                "    if p.name != keep and p.is_dir() and not p.is_symlink():\n"
                "        shutil.rmtree(p)\n"
                "        removed.append(p.name)\n"
                "print(json.dumps(removed))\n"
            )
            pruned_out = remote(
                ["python3", "-c", prune_py, releases_dir, active_name],
                capture_output=True,
                text=True,
            ).stdout.strip()
            try:
                info["pruned_old_releases"] = json.loads(pruned_out)
            except Exception:
                info["pruned_old_releases"] = []

    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--package", required=True, type=Path)
    p.add_argument("--host", default="192.168.54.99")
    p.add_argument("--port", type=int, default=22)
    p.add_argument("--ssh-user", default="root")
    p.add_argument("--run-user", default="agi")
    p.add_argument("--base-dir", default="/home/agi/embodied_edge")
    p.add_argument("--listen", default="0.0.0.0:8772")
    p.add_argument("--media-listen", default="127.0.0.1:9741")
    p.add_argument("--writable", action="store_true")
    p.add_argument("--stage-only", action="store_true")
    p.add_argument("--keep-old", action="store_true", help="Keep superseded release directories under <base_dir>/releases/")
    deploy(p.parse_args())

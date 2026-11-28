#!/usr/bin/env python3
"""Archive explicitly named obsolete SDK packages/launch records, then retire them.

Only digest-named releases under /home/run/embodied-edge-sdk and their validated
inactive readonly launch records are eligible. Shared ROS logs are out of scope.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import re
import shlex
import subprocess
import uuid

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("q1_history", ROOT / "scripts/q1/archive-previous-deployment.py")
history = importlib.util.module_from_spec(spec)
spec.loader.exec_module(history)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ssh-key", type=Path, required=True)
    parser.add_argument("--keep-package", required=True)
    parser.add_argument("--obsolete-package", action="append", required=True)
    parser.add_argument("--history", type=Path, required=True)
    args = parser.parse_args()
    obsolete = args.obsolete_package
    if len(set(obsolete)) != len(obsolete) or args.keep_package in obsolete or any(not re.fullmatch(r"[0-9a-f]{64}", item) for item in [args.keep_package, *obsolete]):
        parser.error("distinct digest-named obsolete packages and a separate current package are required")
    options = ["-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=8", "-i", str(args.ssh_key.resolve(strict=True))]
    target = "run@192.168.54.41"
    def ssh(command, **kwargs):
        return subprocess.run(["ssh", *options, target, command], check=True, **kwargs)
    def remote_python(code, *values):
        return json.loads(ssh("python3 -c " + shlex.quote(code) + " " + " ".join(shlex.quote(json.dumps(value)) for value in values), capture_output=True, text=True).stdout)
    discover = r'''
import importlib.util,json,sys
from pathlib import Path
s=importlib.util.spec_from_file_location("managed","/usr/local/lib/embodied-edge-q1-readonly/manage.py");m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
home=Path("/home/run");keep,obsolete=map(json.loads,sys.argv[1:]);active=m.current(home)
if active["package_sha256"]!=keep:raise ValueError("latest package is not active")
records=[]
for path in sorted((home/".config/embodied-edge/readonly-releases").glob("*.json")):
 value=m.revision(home,path.stem)
 if value["package_sha256"] in obsolete:records.append({"identity":path.stem,"path":str(path)})
for identity in obsolete:m.verify_package(home,home/"embodied-edge-sdk"/identity)
print(json.dumps({"records":records,"pointer":m.pointer(home),"active":active}))
'''
    metadata = remote_python(discover, args.keep_package, obsolete)
    ssh("systemctl is-active --quiet embodied-edge-q1-readonly.service")
    roots = ["/home/run/embodied-edge-sdk/" + item for item in obsolete] + [record["path"] for record in metadata["records"]]
    def inventory():
        return json.loads(ssh("python3 -c " + shlex.quote(history.INVENTORY) + " " + shlex.quote(json.dumps(roots)), capture_output=True, text=True).stdout)
    entries = inventory()
    folder = args.history.absolute()
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    archive = folder / "obsolete-sdk-releases.tar.gz"
    remote = "/tmp/embodied-q1-history-" + uuid.uuid4().hex + ".tar.gz"
    ssh("umask 077 && nice -n 19 ionice -c 3 tar --numeric-owner --use-compress-program='gzip -1' -cf " + shlex.quote(remote) + " -C / -- " + " ".join(shlex.quote(root.lstrip("/")) for root in roots), timeout=180)
    remote_sha = ssh("sha256sum -- " + shlex.quote(remote), capture_output=True, text=True).stdout.split()[0]
    subprocess.run(["scp", "-q", *options, target + ":" + remote, str(archive)], check=True, timeout=120)
    archive.chmod(0o600)
    if history.sha(archive) != remote_sha:
        raise ValueError("obsolete SDK archive transport digest mismatch")
    members = history.verify_archive(archive, entries)
    if inventory() != entries:
        raise ValueError("obsolete SDK release changed during archive")
    receipt = {"schema": "embodied.q1.retired-sdk-archive/v1", "archive": str(archive), "archive_sha256": remote_sha,
               "archive_members_verified": members, "obsolete_packages": obsolete, "keep_package": args.keep_package,
               "roots": roots, "entries": entries, "active_before_retirement": metadata, "cleanup_completed": False}
    manifest = folder / "manifest.json"
    manifest.write_text(json.dumps(receipt, indent=2) + "\n")
    manifest.chmod(0o600)
    # The remote helper holds one lifecycle lock and validates every package,
    # inactive record and old process before its first state mutation.
    cleanup = r'''
import importlib.util,json,sys
from pathlib import Path
s=importlib.util.spec_from_file_location("managed","/usr/local/lib/embodied-edge-q1-readonly/manage.py");m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
keep,obsolete,records=map(json.loads,sys.argv[1:])
print(json.dumps(m.retire_archived(Path("/home/run"),keep,obsolete,records)))
'''
    receipt["cleanup_result"] = remote_python(cleanup, args.keep_package, obsolete, [record["identity"] for record in metadata["records"]])
    receipt["cleanup_completed"] = True
    manifest.write_text(json.dumps(receipt, indent=2) + "\n")
    ssh("rm -- " + shlex.quote(remote))
    print(json.dumps({"archive": str(archive), "archive_sha256": remote_sha, "archive_members_verified": members, "cleanup_result": receipt["cleanup_result"]}))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Archive and remove only identified previous custom Q1 deployment paths.

Archive comes first. Cleanup rechecks the remote inventory and active newest
package; it refuses a changed snapshot, running old executable, or missing archive.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import tarfile
import uuid

ROOT = Path(__file__).resolve().parents[2]
OLD_PACKAGES = ("0d982872807e4773d1a184c785677ee4841d936d57bff58e68276f5e82292130", "c6973dfc98d1216e187c5b7fc264bd04c191ba73e8c3ffe9e356d630e9b2048b", "8b8c092ecc36b13842b74f9dca9200392860904052569a3dfdfbcd801237bb01")
INVENTORY = r'''
import hashlib,json,os,stat,sys
from pathlib import Path
roots=json.loads(sys.argv[1])
entries=[]
for name in roots:
 root=Path(name)
 if root.is_symlink() or not root.exists(): raise ValueError("owned archive root missing or symlink: "+name)
 paths=[root]+sorted(root.rglob("*")) if root.is_dir() else [root]
 for path in paths:
  m=path.lstat(); value={"path":str(path),"mode":stat.S_IMODE(m.st_mode),"uid":m.st_uid,"gid":m.st_gid}
  if stat.S_ISREG(m.st_mode):
   h=hashlib.sha256()
   with path.open("rb") as stream:
    for block in iter(lambda:stream.read(1048576),b""):h.update(block)
   value.update(type="file",size=m.st_size,sha256=h.hexdigest())
  elif stat.S_ISDIR(m.st_mode):value["type"]="directory"
  elif stat.S_ISLNK(m.st_mode):value.update(type="symlink",target=os.readlink(path))
  elif stat.S_ISSOCK(m.st_mode):value["type"]="socket"
  else:raise ValueError("unrecognized previous deployment entry: "+str(path))
  entries.append(value)
print(json.dumps(entries,sort_keys=True,separators=(",",":")))
'''


def sha(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            result.update(block)
    return result.hexdigest()


def verify_archive(archive, entries):
    expected = {entry["path"].lstrip("/"): entry for entry in entries if entry["type"] != "socket"}
    seen = set()
    with tarfile.open(archive, "r:gz") as stream:
        for member in stream:
            name = member.name.rstrip("/")
            if name not in expected or name in seen:
                raise ValueError("unexpected/duplicate history archive member: " + name)
            seen.add(name)
            entry = expected[name]
            if member.mode != entry["mode"] or member.uid != entry["uid"] or member.gid != entry["gid"]:
                raise ValueError("history archive metadata mismatch: " + name)
            if entry["type"] == "file":
                if member.islnk():
                    target = expected.get(member.linkname)
                    if not target or target["type"] != "file" or target["sha256"] != entry["sha256"] or member.linkname not in seen or member.linkname == name:
                        raise ValueError("history archive hardlink target mismatch")
                elif not member.isfile():
                    raise ValueError("history archive file type mismatch")
                h, size = hashlib.sha256(), 0
                with stream.extractfile(member) as data:
                    for block in iter(lambda: data.read(1048576), b""):
                        h.update(block)
                        size += len(block)
                if size != entry["size"] or h.hexdigest() != entry["sha256"]:
                    raise ValueError("history archive digest mismatch: " + name)
            elif entry["type"] == "directory" and not member.isdir():
                raise ValueError("history archive directory mismatch")
            elif entry["type"] == "symlink" and (not member.issym() or member.linkname != entry["target"]):
                raise ValueError("history archive symlink mismatch")
    if seen != set(expected):
        raise ValueError("history archive is incomplete")
    return len(seen)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["archive", "cleanup"])
    parser.add_argument("--host", default="192.168.54.41", choices=["192.168.54.41"])
    parser.add_argument("--ssh-key", type=Path, required=True)
    parser.add_argument("--history", type=Path, required=True)
    parser.add_argument("--keep-package", help="new active SDK package identity; required for cleanup")
    parser.add_argument("--resume-remote-archive", help="resume only an owned /tmp/embodied-q1-history-<uuid>.tar.gz archive job")
    args = parser.parse_args()
    options = ["-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=8", "-i", str(args.ssh_key.resolve(strict=True))]
    target = "run@" + args.host
    def ssh(command, **kwargs):
        return subprocess.run(["ssh", *options, target, command], check=True, **kwargs)
    def inventory(roots):
        return json.loads(ssh("sudo -n python3 -c " + shlex.quote(INVENTORY) + " " + shlex.quote(json.dumps(roots)), capture_output=True, text=True).stdout)
    history = args.history.absolute()
    manifest = history / "manifest.json"
    archive = history / "previous-q1-deployment.tar.gz"
    if args.command == "archive":
        if args.resume_remote_archive and not re.fullmatch(r"/tmp/embodied-q1-history-[0-9a-f]{32}\.tar\.gz", args.resume_remote_archive):
            raise ValueError("resume path must be an owned history archive job")
        history.mkdir(parents=True, mode=0o700, exist_ok=bool(args.resume_remote_archive))
        if archive.exists() or manifest.exists():
            raise ValueError("refusing to overwrite existing PC archive or manifest")
        roots = ["/home/run/q1-supermimic"] + ["/home/run/embodied-edge-sdk/" + value for value in OLD_PACKAGES]
        logs = json.loads(ssh("python3 -c " + shlex.quote("import json;from pathlib import Path;print(json.dumps([str(p) for p in sorted(Path('/home/run/.ros/log').glob('q1-sdk-inspect_*.log')) if p.is_file() and not p.is_symlink()]))"), capture_output=True, text=True).stdout)
        roots += logs
        entries = inventory(roots)
        remote = args.resume_remote_archive or "/tmp/embodied-q1-history-" + uuid.uuid4().hex + ".tar.gz"
        if args.resume_remote_archive:
            # fuser observes the archive descriptor held by this exact tar/gzip job.
            ssh("while sudo -n fuser " + shlex.quote(remote) + " >/dev/null 2>&1; do sleep 2; done", timeout=1800)
        else:
            command = "umask 077 && sudo -n nice -n 19 ionice -c 3 tar --numeric-owner --use-compress-program='gzip -1' -cf " + shlex.quote(remote) + " -C / -- " + " ".join(shlex.quote(root.lstrip("/")) for root in roots)
            ssh(command, timeout=1800)
        ssh("sudo -n chown run:run " + shlex.quote(remote) + " && chmod 600 " + shlex.quote(remote))
        remote_sha = ssh("sha256sum -- " + shlex.quote(remote), capture_output=True, text=True).stdout.split()[0]
        subprocess.run(["scp", "-q", *options, target + ":" + remote, str(archive)], check=True, timeout=600)
        archive.chmod(0o600)
        if sha(archive) != remote_sha:
            raise ValueError("history archive transport digest mismatch")
        count = verify_archive(archive, entries)
        if inventory(roots) != entries:
            raise ValueError("previous deployment changed during archive; refusing cleanup")
        value = {"schema": "embodied.q1.previous-deployment-archive/v1", "host": args.host, "archive_sha256": remote_sha, "archive": str(archive), "archive_members_verified": count, "roots": roots, "entries": entries, "cleanup_completed": False}
        manifest.write_text(json.dumps(value, indent=2) + "\n")
        manifest.chmod(0o600)
        ssh("rm -- " + shlex.quote(remote))
        print(json.dumps({key:value[key] for key in ("archive", "archive_sha256", "archive_members_verified", "roots")}))
        return
    if not args.keep_package or not re.fullmatch(r"[0-9a-f]{64}", args.keep_package) or args.keep_package in OLD_PACKAGES:
        parser.error("cleanup requires the distinct new active --keep-package SHA256")
    value = json.loads(manifest.read_text())
    if value["host"] != args.host or value["archive_sha256"] != sha(archive):
        raise ValueError("verified local history archive is unavailable or changed")
    verify_archive(archive, value["entries"])
    active = json.loads(ssh("python3 /usr/local/lib/embodied-edge-q1-readonly/manage.py status", capture_output=True, text=True).stdout)
    if active["package_sha256"] != args.keep_package or active["motor_permission"] is not False:
        raise ValueError("new read-only package must be verified active before cleanup")
    ssh("systemctl is-active --quiet embodied-edge-q1-readonly.service")
    if inventory(value["roots"]) != value["entries"]:
        raise ValueError("previous deployment changed after archive; refusing cleanup")
    cleanup = r'''
import json,os,re,shutil,sys
from pathlib import Path
roots=json.loads(sys.argv[1]);keep=sys.argv[2]
for root in roots:
 if not (root=="/home/run/q1-supermimic" or root in ["/home/run/embodied-edge-sdk/"+s for s in json.loads(sys.argv[3])] or re.fullmatch(r"/home/run/\.ros/log/q1-sdk-inspect_[0-9]+_[0-9]+\.log",root)):
  raise ValueError("path outside exact previous deployment allowlist")
for item in Path("/proc").iterdir():
 if not item.name.isdigit():continue
 try:
  exe=os.readlink(item/"exe");cwd=os.readlink(item/"cwd")
  args=(item/"cmdline").read_bytes().decode(errors="replace").split("\0")
 except (OSError,PermissionError):continue
 if any(exe==r or exe.startswith(r+"/") or cwd==r or cwd.startswith(r+"/") or any(a==r or a.startswith(r+"/") for a in args) for r in roots if not r.startswith("/home/run/.ros/log/")):
  raise ValueError("previous deployment still has a running process: "+item.name)
for root in roots:
 path=Path(root)
 if path.is_symlink():raise ValueError("archive root became symlink")
 if path.is_dir():shutil.rmtree(path)
 else:path.unlink()
remaining=sorted(p.name for p in Path("/home/run/embodied-edge-sdk").iterdir())
if remaining!=[keep]:raise ValueError("unexpected remaining SDK release: "+repr(remaining))
print(json.dumps({"removed_roots":roots,"remaining_sdk_packages":remaining}))
'''
    result = ssh("sudo -n python3 -c " + shlex.quote(cleanup) + " " + shlex.quote(json.dumps(value["roots"])) + " " + shlex.quote(args.keep_package) + " " + shlex.quote(json.dumps(OLD_PACKAGES)), text=True, capture_output=True)
    value["cleanup_completed"] = True
    value["cleanup_result"] = json.loads(result.stdout)
    manifest.write_text(json.dumps(value, indent=2) + "\n")
    print(result.stdout.strip())


if __name__ == "__main__":
    main()

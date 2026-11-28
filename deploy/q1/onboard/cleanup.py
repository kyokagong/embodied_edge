#!/usr/bin/env python3
"""Retain the active Q1 release/SDK/model only, after successful deployment.

Never stops processes, touches vendor paths, admin evidence, logs, or owner locks.
Only manifest-owned directory inventories may be removed; live references win.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import sys
sys.dont_write_bytecode = True

ROOTS = (Path('/opt/embodied_edge/releases'), Path('/opt/embodied_edge/sdk'), Path('/home/user/embodied_edge/models'))
LEGACY_ROOTS = (Path('/home/run/embodied-edge-onboard/releases'), Path('/home/run/embodied-edge-sdk'))


def no_links(path):
    for part in [path, *path.parents]:
        if part.is_symlink():
            raise ValueError('cleanup symlink rejected: ' + str(part))


def inventory(root):
    no_links(root)
    files = set()
    for path in root.rglob('*'):
        if path.is_symlink() or not (path.is_file() or path.is_dir()):
            raise ValueError('cleanup nonregular entry: ' + str(path))
        if path.is_file():
            files.add(path.relative_to(root).as_posix())
    return files


def sealed_inventory(root):
    no_links(root)
    manifest = root / 'SHA256SUMS'
    no_links(manifest)
    if not manifest.is_file() or manifest.stat().st_size > 2*1024*1024:
        raise ValueError('cleanup bounded manifest required')
    raw = manifest.read_bytes()
    if hashlib.sha256(raw).hexdigest() != root.name:
        raise ValueError('cleanup package identity mismatch')
    names = set()
    for row in raw.decode().splitlines():
        match = re.fullmatch(r'[0-9a-f]{64}  (.+)', row)
        if not match:
            raise ValueError('cleanup invalid manifest')
        name = match[1]
        p = PurePosixPath(name)
        if p.is_absolute() or '..' in p.parts or '\\' in name or p.as_posix() != name or name in names or name == 'SHA256SUMS':
            raise ValueError('cleanup invalid manifest path')
        names.add(name)
    actual = inventory(root)
    extras = actual - names - {'SHA256SUMS'}
    def generated_cache(name):
        match = re.fullmatch(r'tools/__pycache__/([A-Za-z0-9_]+)\.cpython-[0-9]+(?:\.opt-[0-9]+)?\.pyc', name)
        return bool(match and 'tools/'+match[1]+'.py' in names)
    if not names or not names <= actual or any(not generated_cache(n) for n in extras):
        raise ValueError('cleanup unknown package contents: ' + str(root))
    return names


def live_paths():
    paths = set()
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            paths.add(os.readlink(proc/'exe'))
            paths.add(os.readlink(proc/'cwd'))
            for row in (proc/'maps').read_text().splitlines():
                fields = row.split(maxsplit=5)
                if len(fields) == 6 and fields[5].startswith('/'):
                    paths.add(fields[5].removesuffix(' (deleted)'))
            for fd in (proc/'fd').iterdir():
                try:
                    paths.add(os.readlink(fd))
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    pass
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    return paths


def cleanup(active, roots=ROOTS, references=None, legacy_roots=LEGACY_ROOTS):
    active = Path(active)
    no_links(active)
    before = active.read_bytes()
    c = json.loads(before)
    keep = {Path(c[k]) for k in ('release', 'sdk_release', 'model_package')}
    for path, root in zip((Path(c[k]) for k in ('release', 'sdk_release', 'model_package')), roots):
        no_links(root)
        no_links(path)
        if path.parent != root or not path.is_dir():
            raise ValueError('cleanup active resource outside managed root')
    # Include config references (e.g. split-model manifest) and all live mappings.
    refs = set(live_paths() if references is None else references)
    def paths(value):
        if isinstance(value, dict):
            for v in value.values(): paths(v)
        elif isinstance(value, list):
            for v in value: paths(v)
        elif isinstance(value, str) and value.startswith('/'):
            refs.add(value)
    paths(c)
    for key in ('policy_config', 'sdk_config'):
        if c.get(key):
            no_links(Path(c[key])); paths(json.loads(Path(c[key]).read_text()))
    packages = []
    model_inventories = {}
    skipped = []
    for root in (*roots[:2], *legacy_roots):
        if not root.exists(): continue
        no_links(root)
        for folder in sorted(root.iterdir()):
            if not re.fullmatch('[0-9a-f]{64}', folder.name):
                skipped.append(str(folder)); continue
            names = sealed_inventory(folder)
            if root == roots[0] or root in legacy_roots:
                marker = folder/'model/release.json'
                if marker.is_file():
                    model_id = json.loads(marker.read_text())['release_id']
                    model_inventories.setdefault(model_id, []).append({n[6:] for n in names if n.startswith('model/')})
            packages.append(folder)
    for folder in sorted(roots[2].iterdir()):
        if folder in keep: continue
        no_links(folder)
        marker = folder/'release.json'
        if not folder.is_dir() or not marker.is_file():
            skipped.append(str(folder)); continue
        no_links(marker)
        if json.loads(marker.read_text()).get('release_id') != folder.name or inventory(folder) not in model_inventories.get(folder.name, []):
            skipped.append(str(folder)); continue
        packages.append(folder)
    removed = []; retained_in_use = []; removed_bytes = 0
    # Complete the preflight before any removal, and recheck active on each delete.
    for folder in packages:
        if folder in keep: continue
        if any(ref == str(folder) or ref.startswith(str(folder)+'/') for ref in refs):
            retained_in_use.append(str(folder)); continue
        if active.read_bytes() != before: raise ValueError('cleanup active changed')
        size = sum(p.stat().st_size for p in folder.rglob('*') if p.is_file())
        no_links(folder)
        shutil.rmtree(folder)
        removed.append(str(folder)); removed_bytes += size
    return {'removed': removed, 'removed_bytes': removed_bytes, 'retained_active': sorted(map(str, keep)), 'retained_in_use': retained_in_use, 'skipped_unmanaged': skipped}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--active', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(cleanup(args.active)))

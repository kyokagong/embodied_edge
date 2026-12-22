#!/usr/bin/env python3
"""Seal Bumi writable LowController SDK bindings with the bundled 40000-step model and 3 motions."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys
sys.path.insert(0, str(Path(__file__).parent))
from processes import verify
OFFICIAL_SDK_SHA = '3377f681636ee16db9bf45a1a65815580ea442c4befa084307b7897d2304133d'

def materialize(code, sdk, model_id):
    verify(code)
    if hashlib.sha256((sdk/'lib/aarch64/libnoetix_sdk.a').read_bytes()).hexdigest() != OFFICIAL_SDK_SHA:
        raise RuntimeError('SDK differs from reviewed official 3.1.0 library')
    stage = code.parent/'assembled'
    stage.mkdir()
    shutil.copytree(code, stage, dirs_exist_ok=True, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    (stage/'sdk').mkdir()
    bindings = list((sdk/'build-jetson').glob('lowcontrol_py.cpython-310-aarch64-linux-gnu.so'))
    if len(bindings) != 1:
        raise RuntimeError('official LowController Python 3.10 binding unavailable')
    shutil.copyfile(bindings[0], stage/'sdk'/bindings[0].name)
    for name in ('libddsc.so.11', 'libddscxx.so.11'):
        shutil.copyfile(sdk/'dds/aarch64/lib'/name, stage/'lib'/name)
    model_sha = hashlib.sha256((stage/'model/motion.onnx').read_bytes()).hexdigest()
    (stage/'notices/onboard-sources.json').write_text(json.dumps(dict(
        code_package=code.name,
        sdk_commit='95b264598ed671a76f7959a69c21b1b99f40c0b2',
        sdk_static_sha256=OFFICIAL_SDK_SHA,
        sdk_binding_source=str(bindings[0]),
        model_sha256=model_sha,
        model_id=model_id,
        writable=True,
    ), indent=2)+'\n')
    (stage/'SHA256SUMS').unlink()
    manifest=''.join(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(stage)}\n'
                     for p in sorted(stage.rglob('*')) if p.is_file()).encode()
    (stage/'SHA256SUMS').write_bytes(manifest)
    final = code.parent/hashlib.sha256(manifest).hexdigest()
    stage.rename(final)
    verify(final)
    print(final)

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--code', type=Path, required=True)
    p.add_argument('--sdk', type=Path, required=True)
    p.add_argument('--model-id', default='bumi-v9-26000-20261214')
    a=p.parse_args()
    materialize(a.code.resolve(), a.sdk.resolve(), a.model_id)

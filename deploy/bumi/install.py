#!/usr/bin/env python3
"""Install an already sealed writable Bumi release into the project's existing layout."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import pwd
import shutil
import sys
import time
sys.path.insert(0, str(Path(__file__).parent))
from processes import atomic, verify

def install(package, user):
    if os.geteuid() != 0:
        raise RuntimeError('installation requires sudo; services run as the deployment user')
    verify(package)
    account = pwd.getpwnam(user)
    base = Path('/home/user/embodied_edge')
    active = base / 'config/onboard-active.json'
    if active.exists():
        previous = json.loads(active.read_text())
        if previous.get('robot_id') != 'bumi':
            raise RuntimeError('existing active deployment is not Bumi')
        state = Path(previous['state_dir']) / 'processes.json'
        if state.exists():
            sys.path.insert(0, previous['release'] + '/tools')
            from processes import matches
            if any(matches(r) for r in json.loads(state.read_text()).values()):
                raise RuntimeError('stop existing Bumi processes before installing')
    release = Path('/opt/embodied_edge/releases') / package.name
    release.parent.mkdir(parents=True, exist_ok=True)
    if release.exists():
        verify(release)
    else:
        shutil.copytree(package, release)
    for path in [release, *release.rglob('*')]:
        if path.is_symlink():
            raise RuntimeError('sealed release contains symlink')
        os.chown(path, 0, 0)
        path.chmod(0o755 if path.is_dir() or path.parent.name == 'bin' else 0o644)
    logs = Path('/robot/persist/log/embodied_edge')
    for path in (base, base/'bin', base/'config', base/'models', base/'run', base/'state', logs,
                 logs/'processes', logs/'sdk-flight', logs/'policy-flight'):
        path.mkdir(parents=True, exist_ok=True)
        os.chown(path, account.pw_uid, account.pw_gid)
        path.chmod(0o700)
    helper_src = release/'tools/onboard-services.sh'
    if helper_src.is_file():
        helper_dst = base/'bin/bumi-services.sh'
        shutil.copyfile(helper_src, helper_dst)
        os.chown(helper_dst, account.pw_uid, account.pw_gid)
        helper_dst.chmod(0o700)
    bundle_dir = base/'models'/package.name
    shutil.copytree(release/'model', bundle_dir/'model', dirs_exist_ok=True)
    shutil.copytree(release/'motions', bundle_dir/'motions', dirs_exist_ok=True)
    for path in [bundle_dir, *bundle_dir.rglob('*')]:
        os.chown(path, account.pw_uid, account.pw_gid)
        path.chmod(0o700 if path.is_dir() else 0o600)
    model = bundle_dir/'model/motion.onnx'
    metadata = bundle_dir/'model/metadata.json'
    catalog = bundle_dir/'motions/catalog.json'
    dds = base/'config/bumi-dds.xml'
    shutil.copyfile(release/'config/dds.xml', dds)
    runtime_socket = str(base/'run/bumi-runtime.sock')
    policy_socket = str(base/'run/policy.sock')
    runtime = dict(
        schema='embodied.bumi.runtime/v1',
        python='/usr/bin/python3',
        bridge=str(release/'tools/feedback_bridge.py'),
        sdk_module_dir=str(release/'sdk'),
        sdk_library_dir=str(release/'lib'),
        dds_config=str(dds),
        log_dir=str(logs/'sdk-flight'),
    )
    policy = dict(
        schema='embodied.policy.runner/v1',
        engine='onnx_cuda',
        cuda_device_id=0,
        model_contract='bumi-40000-v1',
        model_id=json.loads((release/'notices/onboard-sources.json').read_text())['model_id'],
        model_path=str(model),
        model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        metadata_path=str(metadata),
        metadata_sha256=hashlib.sha256(metadata.read_bytes()).hexdigest(),
        catalog_path=str(catalog),
        catalog_sha256=hashlib.sha256(catalog.read_bytes()).hexdigest(),
        runtime_socket=runtime_socket,
        log_dir=str(logs/'policy-flight'),
    )
    runtime_path = base/'config/bumi-runtime.json'
    policy_path = base/'config/bumi-policy.json'
    for path, value in ((runtime_path, runtime), (policy_path, policy)):
        atomic(path, value)
        os.chown(path, account.pw_uid, account.pw_gid)
    os.chown(dds, account.pw_uid, account.pw_gid)
    if active.exists():
        shutil.copyfile(active, base/'state'/f'active-before-{time.time_ns()}.json')
    atomic(active, dict(
        schema='embodied.bumi.deployment/v1',
        robot_id='bumi',
        release=str(release),
        runtime_config=str(runtime_path),
        policy_config=str(policy_path),
        runtime_socket=runtime_socket,
        policy_socket=policy_socket,
        state_dir=str(base/'state'),
        process_log_dir=str(logs/'processes'),
        listen='0.0.0.0:8772',
    ))
    os.chown(active, account.pw_uid, account.pw_gid)
    print(json.dumps({'active': str(active), 'release': str(release), 'user': user, 'runtime_read_only': False}))

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', required=True, type=Path)
    parser.add_argument('--user', required=True)
    args = parser.parse_args()
    install(args.package.resolve(), args.user)

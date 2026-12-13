#!/usr/bin/env python3
"""Verify the immutable on-body release and exec one of its two managed services.

This launcher never supplies qualifications or changes firmware/MC mode. A
physical publisher still has to pass q1-sdk-server's protected local preflight.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat

SCHEMA = 'embodied.q1.onboard-active/v2'


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def no_links(path):
    for p in [path, *path.parents]:
        if p.is_symlink():
            raise ValueError('symlink rejected')


def verify_package(root):
    no_links(root)
    manifest = root / 'SHA256SUMS'
    no_links(manifest)
    if not manifest.is_file() or manifest.stat().st_size > 2 * 1024 * 1024:
        raise ValueError('bounded manifest required')
    identity = digest(manifest)
    if root.name != identity:
        raise ValueError('package identity mismatch')
    listed = set()
    for line in manifest.read_text().splitlines():
        match = re.fullmatch(r'([0-9a-f]{64})  (.+)', line)
        if not match:
            raise ValueError('invalid manifest')
        expected, name = match.groups()
        relative = PurePosixPath(name)
        if (relative.is_absolute() or '..' in relative.parts or '\\' in name
                or relative.as_posix() != name or name in listed or name == 'SHA256SUMS'):
            raise ValueError('invalid manifest path')
        p = root / name
        no_links(p)
        if not p.is_file() or digest(p) != expected:
            raise ValueError('package file changed')
        listed.add(name)
    actual = set()
    for p in root.rglob('*'):
        if p.is_symlink() or not (p.is_dir() or p.is_file()):
            raise ValueError('nonregular package entry')
        if p.is_file() and p != manifest:
            actual.add(p.relative_to(root).as_posix())
    if not listed or actual != listed:
        raise ValueError('package file inventory mismatch')
    return identity


def private_json(path, *, allow_root_readable=False):
    no_links(path)
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, 'rb') as stream:
        m = os.fstat(stream.fileno())
        permitted_mode = (not (m.st_mode & 0o077) or
                          (allow_root_readable and m.st_uid == 0 and stat.S_IMODE(m.st_mode) == 0o644))
        if (not stat.S_ISREG(m.st_mode) or m.st_uid not in (0, os.geteuid())
                or not permitted_mode or m.st_size > 65536 or m.st_nlink != 1):
            raise ValueError('private bounded owned configuration required')
        data = stream.read(65537)
    if len(data) > 65536:
        raise ValueError('configuration too large')
    return json.loads(data)


def command(active_path, service):
    c = private_json(active_path)
    if c.get('schema') != SCHEMA or type(c.get('publisher_enabled')) is not bool:
        raise ValueError('invalid active record')
    release, sdk = Path(c['release']), Path(c['sdk_release'])
    if not release.is_absolute() or not sdk.is_absolute():
        raise ValueError('absolute release paths required')
    verify_package(release)
    verify_package(sdk)
    policy_path, sdk_path = Path(c['policy_config']), Path(c['sdk_config'])
    runner = private_json(policy_path)
    entry = private_json(sdk_path, allow_root_readable=True)
    if digest(policy_path) != c['policy_config_sha256'] or digest(sdk_path) != c['sdk_config_sha256']:
        raise ValueError('configuration digest mismatch')
    if (runner.get('schema')!='embodied.policy.runner/v1' or runner.get('engine') not in ('onnx','onnx_cpu','cuda','rknn')
            or runner.get('model_contract') not in ('blinkmorph-v1','mimic-compact-ref-feedback/v1')):
        raise ValueError('unsupported policy runner contract')
    policy = runner['policy']
    model = Path(c.get('model_package', str(release / 'model')))
    if policy['package'] != str(model) or policy['environment'] != 'hardware':
        raise ValueError('model package/environment mismatch')
    # External persistent resources must match the sealed distribution exactly.
    if model != release / 'model':
        no_links(model)
        for line in (release/'SHA256SUMS').read_text().splitlines():
            expected, name=line.split('  ',1)
            if name.startswith('model/'):
                resource=model/name.removeprefix('model/');no_links(resource)
                if digest(resource)!=expected:raise ValueError('persistent model resource changed')
    if policy['runtime'] != '127.0.0.1:9733':
        raise ValueError('on-body runtime must be loopback')
    if bool(entry.get('write')) != c['publisher_enabled']:
        raise ValueError('publisher configuration mismatch')
    # A private cache is the only shared filesystem interface, never a target.
    for key in ['telemetry_file', 'sdk_journal']:
        p = Path(c[key])
        if not p.is_absolute():
            raise ValueError('absolute state paths required')
        no_links(p)
    socket=Path(c['policy_socket'])
    if not socket.is_absolute():
        raise ValueError('absolute policy socket required')
    no_links(socket)
    if service == 'odometry':
        config=Path(c['odometry_config'])
        private_json(config)
        if digest(config)!=c.get('odometry_config_sha256'):raise ValueError('odometry configuration digest mismatch')
        return [str(release/'run'),'q1-odometry','--config',str(config)]
    if service == 'camera':
        return [str(release/'run'),'q1-camera','--host','127.0.0.1','--port','8774']
    if service == 'console':
        argv = [str(release / 'run'),'control-core','--policy-socket',str(socket),
                '--listen', c['listen'],'--allow-remote','--q1-feedback-file', c['telemetry_file']]
        if c.get('rpent_listen'):
            argv += ['--rpent-listen', c['rpent_listen']]
        if c.get('camera_url'):
            argv += ['--camera-url', c['camera_url']]
        if policy.get('pico_state'):
            argv += ['--pico-control-receiver', policy['pico_state']]
        if c.get('trial_profile_file'):
            trial=Path(c['trial_profile_file'])
            if not trial.is_absolute():raise ValueError('absolute trial template path required')
            private_json(trial)
            if digest(trial)!=c.get('trial_profile_sha256'):raise ValueError('trial template digest mismatch')
            argv += ['--trial-profile-file',str(trial)]
        return argv
    if service == 'policy':
        return [str(release / 'run'),'policy-runner','--config',str(policy_path),'--socket',str(socket)]
    if service != 'sdk':
        raise ValueError('unknown managed service')
    argv = [str(sdk / 'run'), 'q1-sdk-server', '--config', str(sdk_path),
            '--config-sha256', c['sdk_config_sha256'], '--telemetry-file', c['telemetry_file'],
            '--telemetry-journal', c['sdk_journal']]
    if c['publisher_enabled']:
        argv.append('--enable-publisher')
    else:
        argv += ['--readonly-bind', '127.0.0.1:9733', '--key-file', policy['key_file'],
                 '--principal', policy['principal']]
    return argv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--active', type=Path, required=True)
    parser.add_argument('service', choices=['sdk', 'policy', 'console', 'odometry', 'camera'])
    parser.add_argument('--verify-only', action='store_true')
    a = parser.parse_args()
    argv = command(a.active, a.service)
    if a.verify_only:
        print(json.dumps({'verified': True, 'service': a.service, 'started': False}))
        return
    os.umask(0o077)
    os.execv(argv[0], argv)


if __name__ == '__main__':
    main()

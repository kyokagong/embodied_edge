#!/usr/bin/env python3
"""Prepare or inspect the Q1 trial contract; never enable a publisher or move Q1.

prepare writes only an observational template. status/preflight call the unified
console's authenticated read API. Physical authorization is not produced here.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import urllib.parse
import urllib.request

MODEL = 'q1-blinkmorph-6000-16b375b0e98f3f80'
SOURCE = '16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156'
MODEL_HASH = 'd756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65'
HISTORY = 'e33d406028847c3006779a26daf07c01ed70d3c70f957665526b116c07084057'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def template(historical, model):
    if historical.is_symlink() or digest(historical) != HISTORY:
        raise ValueError('historical profile identity mismatch')
    release = json.loads((model / 'release.json').read_text())
    if (release['release_id'], release['source_manifest_sha256'], release['model_sha256']) != (MODEL, SOURCE, MODEL_HASH):
        raise ValueError('6000 release identity mismatch')
    bundle = model / 'bundle'
    if digest(bundle / 'SHA256SUMS_ALL') != SOURCE or digest(bundle / 'model/q1/policy.onnx') != MODEL_HASH:
        raise ValueError('6000 source/model digest mismatch')
    historical_data = json.loads(historical.read_text())
    neutral = historical_data['stand_trial']['home']
    metadata = json.loads((bundle / 'model/q1/q1.json').read_text())
    if (len(neutral) != 22 or len(metadata['robot']['default_joint_pos']) != 22
            or any(abs(a-b)>1e-6 for a,b in zip(neutral, metadata['robot']['default_joint_pos']))):
        raise ValueError('historical neutral differs from model')
    return {
        'schema': 'embodied.q1.supervised-standing-template/v1', 'robot_id': 'q1',
        'model_package': MODEL, 'source_manifest_sha256': SOURCE, 'model_sha256': MODEL_HASH,
        'historical_profile_sha256': HISTORY, 'neutral_position': neutral,
        'limits': {'max_entry_error_rad': .2, 'max_target_velocity_rad_s': .08,
                   'max_measured_velocity_rad_s': .25, 'max_gyro_rad_s': .15,
                   'max_tilt_rad': .2, 'max_temperature_raw': 60,
                   'max_window_ns': '10000000000', 'max_session_ns': '900000000000'},
        'assumptions': {'measurement_time_verified': False, 'imu_installation_verified': False,
                        'hardware_watchdog_verified': False}, 'prepared': True,
    }


def write_template(path, value):
    # No replacement of an existing approval/configuration or symlink.
    if path.name != 'supervised-neutral-template.json':
        raise ValueError('observational template filename required')
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'w') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())


def readiness(base):
    u = urllib.parse.urlsplit(base)
    if u.scheme != 'http' or not u.hostname or u.username or u.password or u.path not in ('', '/') or u.query or u.fragment:
        raise ValueError('plain console origin required')
    origin = base.rstrip('/')
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(origin + '/blinkmorph', timeout=5) as response:
        html = response.read(2*1024*1024).decode()
    token = re.search(r'name="blinkmorph-token" content="([^"]+)"', html)
    if token is None:
        raise ValueError('console token unavailable')
    request = urllib.request.Request(origin + '/v1/robots/q1/trial', headers={'X-BlinkMorph-Token': token.group(1)})
    with opener.open(request, timeout=5) as response:
        value = json.load(response)
    if value.get('schema') != 'embodied.q1.trial-readiness/v1' or value.get('armed') is not False or value.get('motor_permission') is not False:
        raise ValueError('unexpected observational API contract')
    return value


def main():
    p = argparse.ArgumentParser(description=__doc__)
    commands = p.add_subparsers(dest='command', required=True)
    prepare = commands.add_parser('prepare')
    prepare.add_argument('--historical', type=Path, required=True)
    prepare.add_argument('--model', type=Path, required=True)
    prepare.add_argument('--output', type=Path, required=True)
    for name in ('status', 'preflight'):
        c = commands.add_parser(name)
        c.add_argument('--console', default='http://192.168.54.41:8772')
    a = p.parse_args()
    if a.command == 'prepare':
        value = template(a.historical, a.model)
        write_template(a.output, value)
        print(json.dumps({'prepared': True, 'armed': False, 'motor_permission': False, 'path': str(a.output)}))
    else:
        value = readiness(a.console)
        print(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
        if a.command == 'preflight' and not (value.get('software_ready') and value.get('pose_precheck_passed')):
            raise SystemExit(2)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Manage the three Bumi ordinary processes; never sends robot commands."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import urllib.request

NAMES = ('runtime', 'policy', 'console')
ROLE_MAP = {'sdk': 'runtime', 'policy': 'policy', 'console': 'console'}
ACTIONS = ('start', 'stop', 'status',
           'start-sdk', 'stop-sdk',
           'start-policy', 'stop-policy',
           'start-console', 'stop-console')

def read(path):
    return json.loads(Path(path).read_text())

def identity(pid):
    try:
        raw = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        if raw[0] == 'Z':
            return None
        return {'pid': pid, 'start_ticks': raw[19],
                'exe': os.readlink(f'/proc/{pid}/exe')}
    except (FileNotFoundError, ProcessLookupError):
        return None

def matches(record):
    return bool(record) and identity(record['pid']) == {k: record[k] for k in ('pid','start_ticks','exe')}

def verify(release):
    manifest = (release / 'SHA256SUMS').read_bytes()
    if hashlib.sha256(manifest).hexdigest() != release.name:
        raise RuntimeError('release identity mismatch')
    for line in manifest.decode().splitlines():
        digest, name = line.split('  ', 1)
        path = release / name
        if path.is_symlink() or not path.resolve().is_relative_to(release.resolve()):
            raise RuntimeError('release path rejected')
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'release digest mismatch: {name}')

def atomic(path, value):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, indent=2) + '\n')
    temp.chmod(0o600)
    temp.replace(path)

def stop_one(record):
    if not matches(record):
        return
    os.kill(record['pid'], signal.SIGTERM)
    until = time.monotonic() + 5
    while matches(record) and time.monotonic() < until:
        time.sleep(0.05)
    if matches(record):
        os.killpg(record['pid'], signal.SIGKILL)

def make_commands(release, active):
    commands = {
        'runtime': [str(release/'bin/bumi-sdk-server'), '--config', active['runtime_config'], '--socket', active['runtime_socket']],
        'policy': [str(release/'bin/policy-runner'), '--config', active['policy_config'], '--socket', active['policy_socket']],
        'console': [str(release/'bin/control-core'), '--robot', 'bumi', '--policy-socket', active['policy_socket'], '--listen', active['listen'], '--allow-loopback-forwarding'],
    }
    if not active['listen'].startswith('127.0.0.1:'):
        commands['console'].append('--allow-remote')
    return commands

def start_one(name, command, release, config_digest, log_dir):
    env = os.environ.copy()
    env.pop('LD_PRELOAD', None)
    env['LD_LIBRARY_PATH'] = f"{release/'lib'}:/usr/lib/aarch64-linux-gnu/nvidia"
    if name == 'policy':
        ort_libs = sorted((release/'lib').glob('libonnxruntime.so.1.*'))
        if len(ort_libs) != 1:
            raise RuntimeError(f'expected single libonnxruntime.so.1.* in {release/"lib"}')
        env['ORT_DYLIB_PATH'] = str(ort_libs[0])
    with (log_dir/f'{name}.log').open('ab', buffering=0) as log:
        child = subprocess.Popen(command, cwd=release, env=env,
                                 stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                 start_new_session=True)
    until = time.monotonic() + 2
    record = identity(child.pid)
    while record and record['exe'] != command[0] and time.monotonic() < until:
        time.sleep(0.01)
        record = identity(child.pid)
    if not record or record['exe'] != command[0]:
        raise RuntimeError(f'{name} failed to start; see {log_dir}')
    record['config_digest'] = config_digest
    return record

def run(active_path, action):
    active = read(active_path)
    release = Path(active['release'])
    state = Path(active['state_dir']) / 'processes.json'
    old = read(state) if state.exists() else {}
    if action == 'status':
        print(json.dumps({n: {'running': matches(old.get(n)), 'identity': old.get(n)}
                          for n in NAMES}, indent=2))
        return
    # Held for the entire start/stop transaction. Never remove the lock inode.
    import fcntl
    with (state.parent / 'manager.lock').open('a') as owner:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = read(state) if state.exists() else {}
        if action == 'stop':
            for name in reversed(NAMES):
                stop_one(old.get(name))
            atomic(state, {})
            return
        if action.startswith('stop-'):
            target = ROLE_MAP[action.split('-', 1)[1]]
            stop_one(old.get(target))
            old.pop(target, None)
            atomic(state, old)
            return
        verify(release)
        config_digest = hashlib.sha256(json.dumps(active,sort_keys=True).encode() + Path(active['runtime_config']).read_bytes() + Path(active['policy_config']).read_bytes()).hexdigest()
        if action.startswith('start-'):
            target = ROLE_MAP[action.split('-', 1)[1]]
            if matches(old.get(target)):
                if old[target].get('config_digest') != config_digest:
                    raise RuntimeError('active configuration changed; stop before start')
                return
            commands = make_commands(release, active)
            log_dir = Path(active['process_log_dir']) / str(time.time_ns())
            log_dir.mkdir(parents=True, mode=0o700)
            record = start_one(target, commands[target], release, config_digest, log_dir)
            old[target] = record
            atomic(state, old)
            if target == 'runtime':
                until = time.monotonic() + 5
                while time.monotonic() < until and matches(record):
                    if Path(active['runtime_socket']).exists():
                        return
                    time.sleep(0.1)
            elif target == 'policy':
                until = time.monotonic() + 20
                while time.monotonic() < until and matches(record):
                    if Path(active['policy_socket']).exists():
                        return
                    time.sleep(0.2)
            elif target == 'console':
                until = time.monotonic() + 5
                while time.monotonic() < until and matches(record):
                    try:
                        urllib.request.urlopen('http://127.0.0.1:8772/health', timeout=1).close()
                        return
                    except OSError:
                        time.sleep(0.1)
            if not matches(record):
                raise RuntimeError(f'{target} exited; see {log_dir}')
            return
        if any(matches(r) for r in old.values()):
            if all(matches(old.get(n)) for n in NAMES):
                if any(old[n].get('config_digest') != config_digest for n in NAMES):
                    raise RuntimeError('active configuration changed; stop before start')
                return
            raise RuntimeError('partial process stack; stop before start')
        commands = make_commands(release, active)
        log_dir = Path(active['process_log_dir']) / str(time.time_ns())
        log_dir.mkdir(parents=True, mode=0o700)
        records = {}
        try:
            for name in NAMES:
                record = start_one(name, commands[name], release, config_digest, log_dir)
                records[name] = record
                atomic(state, records)
                time.sleep(0.2)
            until = time.monotonic() + 20
            while time.monotonic() < until:
                if not all(matches(records[n]) for n in NAMES):
                    raise RuntimeError(f'process exited; see {log_dir}')
                try:
                    s = json.load(urllib.request.urlopen('http://127.0.0.1:8772/health', timeout=1))
                    if s['ready'] and s['inference_count'] > 0 and s['published'] == 0:
                        print(json.dumps({'ready': True, 'log_dir': str(log_dir), 'inference_count': s['inference_count']}))
                        return
                except (OSError, ValueError, KeyError):
                    time.sleep(0.2)
            raise RuntimeError(f'Bumi feedback/inference readiness timeout; see {log_dir}')
        except BaseException:
            # Terminate only children created by this transaction.
            for n in reversed(NAMES):
                if matches(records.get(n)):
                    os.kill(records[n]['pid'], signal.SIGTERM)
            raise

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--active', default='/home/user/embodied_edge/config/onboard-active.json')
    parser.add_argument('action', choices=ACTIONS)
    args = parser.parse_args()
    run(args.active, args.action)

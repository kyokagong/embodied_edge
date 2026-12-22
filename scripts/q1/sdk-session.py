#!/usr/bin/env python3
"""Local protected SDK session preparation/arm/disarm, including hoisted controls.

prepare-session writes candidates only (expired by default). --fixture creates
short-lived offline preflight data and cannot arm. arm/disarm must be invoked
locally as root from an installed protected copy of this helper. Starting the
three existing services sends no Target; the console still needs operator hold.
This tool never changes MC mode, firmware, or any unknown qualification fact.
"""
import argparse
import copy
import fcntl
import hashlib
import ipaddress
import json
import math
import os
from pathlib import Path, PurePosixPath
import pwd
import re
import stat
import socket
import subprocess
import time
import urllib.request
import urllib.parse

MODEL = 'q1-blinkmorph-6000-16b375b0e98f3f80'
SOURCE = '16b375b0e98f3f807b3ceeb55456e30b274110e564fd88e39ac2429757ee8156'
MODEL_HASH = 'd756af58e20745535a4a78296781b580d38a5f99afb0e87d689154c6e44a1a65'
HISTORY = 'e33d406028847c3006779a26daf07c01ed70d3c70f957665526b116c07084057'
MOTOR = 'efe74447768e6920ec01bd51d13c254cc6d77d3c620e675aede7482296f9d3d4'
MOTOR_PATH = Path('/robot/software/device_manager/bin/cfg/tmp/temp_cfg_file_for_MotorModule.yaml')
ACTIVE_SCHEMA = 'embodied.q1.onboard-active/v2'
OPERATIONAL_PROTECTION = Path('/opt/embodied_edge/admin/operational-protection.json')
MAX_OPERATIONAL_TEMPERATURE_RAW = 80
NAMES = ['left_hip_pitch_joint','left_hip_roll_joint','left_hip_yaw_joint','left_knee_joint','left_ankle_pitch_joint','left_ankle_roll_joint','right_hip_pitch_joint','right_hip_roll_joint','right_hip_yaw_joint','right_knee_joint','right_ankle_pitch_joint','right_ankle_roll_joint','waist_roll_joint','waist_yaw_joint','left_shoulder_pitch_joint','left_shoulder_roll_joint','left_shoulder_yaw_joint','left_elbow_joint','right_shoulder_pitch_joint','right_shoulder_roll_joint','right_shoulder_yaw_joint','right_elbow_joint']


def no_links(path):
    if not path.is_absolute(): raise ValueError('absolute path required')
    for p in [path, *path.parents]:
        if p.is_symlink(): raise ValueError('symlink rejected')


def parent_fd(path):
    """Pin every directory inode without following symlinks, including races."""
    if not path.is_absolute() or '..' in path.parts: raise ValueError('absolute canonical path required')
    fd = os.open('/', os.O_RDONLY | os.O_DIRECTORY)
    try:
        for component in path.parent.parts[1:]:
            child = os.open(component, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=fd)
            os.close(fd); fd = child
        return fd
    except Exception:
        os.close(fd); raise


def open_read(path):
    fd = parent_fd(path)
    try: return os.open(path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd)
    finally: os.close(fd)


def read_bytes(path, limit=65536, private=False):
    path = Path(path); no_links(path)
    fd = open_read(path)
    with os.fdopen(fd, 'rb') as stream:
        m = os.fstat(stream.fileno())
        if not stat.S_ISREG(m.st_mode) or m.st_nlink != 1 or m.st_size > limit:
            raise ValueError('bounded single-link regular file required')
        if private and (m.st_uid not in (0, os.geteuid(), run_uid()) or m.st_mode & 0o077):
            raise ValueError('private owned configuration required')
        data = stream.read(limit + 1)
    if len(data) > limit: raise ValueError('file grew beyond bound')
    return data


def run_uid():
    try: return pwd.getpwnam('run').pw_uid
    except KeyError: return -1


def read_json(path, private=False, limit=65536):
    def pairs(items):
        out = {}
        for key, value in items:
            if key in out: raise ValueError('duplicate JSON key')
            out[key] = value
        return out
    return json.loads(read_bytes(path,limit=limit,private=private), object_pairs_hook=pairs,
                      parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite JSON')))


def sha(path):
    no_links(path)
    h = hashlib.sha256()
    fd = open_read(path)
    with os.fdopen(fd, 'rb') as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode): raise ValueError('regular digest input required')
        for block in iter(lambda: stream.read(1024 * 1024), b''): h.update(block)
    return h.hexdigest()


def encoded(value): return (json.dumps(value, indent=2, allow_nan=False) + '\n').encode()
def json_digest(value): return hashlib.sha256(encoded(value)).hexdigest()


def verify_package(root):
    no_links(root)
    manifest = root / 'SHA256SUMS'
    data = read_bytes(manifest, 2 * 1024 * 1024)
    if hashlib.sha256(data).hexdigest() != root.name: raise ValueError('release identity mismatch')
    listed = set()
    for line in data.decode().splitlines():
        match = re.fullmatch(r'([0-9a-f]{64})  (.+)', line)
        if not match: raise ValueError('invalid inventory')
        expected, name = match.groups(); relative = PurePosixPath(name)
        if relative.is_absolute() or '..' in relative.parts or '\\' in name or relative.as_posix() != name or name in listed or name == 'SHA256SUMS': raise ValueError('invalid package path')
        if sha(root / name) != expected: raise ValueError('package digest mismatch')
        listed.add(name)
    actual = set()
    for p in root.rglob('*'):
        if p.is_symlink() or not (p.is_dir() or p.is_file()): raise ValueError('nonregular package entry')
        if p.is_file() and p != manifest: actual.add(p.relative_to(root).as_posix())
    if not listed or listed != actual: raise ValueError('package inventory mismatch')


def check_root_path(path, missing=False):
    no_links(path)
    paths = [path, *path.parents]
    for p in paths:
        if missing and p == path and not p.exists(): continue
        m = p.stat()
        if m.st_uid != 0 or m.st_mode & 0o022: raise ValueError('root-owned nonwritable path required: ' + str(p))


def validate_operational_temperature(value):
    if type(value) not in (int, float) or not 0 < value <= MAX_OPERATIONAL_TEMPERATURE_RAW:
        raise ValueError(f'max_temperature_raw must be a positive number at most {MAX_OPERATIONAL_TEMPERATURE_RAW}')
    return value


def operational_temperature_limit(path):
    check_root_path(path, missing=True)
    try:
        config = read_json(path, limit=1024)
    except FileNotFoundError:
        config = {'max_temperature_raw': MAX_OPERATIONAL_TEMPERATURE_RAW}
        put(path, encoded(config), mode=0o600)
    if not isinstance(config, dict) or config.keys() != {'max_temperature_raw'}:
        raise ValueError('operational-protection.json requires only max_temperature_raw')
    return validate_operational_temperature(config['max_temperature_raw'])


def load_context(active_path, hoisted=False):
    active = read_json(active_path, private=True)
    if active.get('schema') != ACTIVE_SCHEMA or active.get('publisher_enabled') is not False:
        raise ValueError('current readonly active record required')
    for key in ['release', 'sdk_release']: verify_package(Path(active[key]))
    for key in ['policy_config', 'sdk_config']:
        if sha(Path(active[key])) != active[key + '_sha256']: raise ValueError('active configuration digest mismatch')
    runner = read_json(Path(active['policy_config']), private=True)
    if runner.get('schema') != 'embodied.policy.runner/v1' or runner.get('engine') not in ('onnx','onnx_cpu','cuda','rknn') or runner.get('model_contract') not in ('blinkmorph-v1','mimic-compact-ref-feedback/v1'): raise ValueError('unsupported runner')
    if read_json(Path(active['sdk_config']), private=True).get('write') is not None: raise ValueError('readonly SDK configuration required')
    policy = runner['policy']; model = Path(active.get('model_package',str(Path(active['release'])/'model')))
    if model != Path(active['release'])/'model':
        for line in (Path(active['release'])/'SHA256SUMS').read_text().splitlines():
            expected,name=line.split('  ',1)
            if name.startswith('model/') and sha(model/name.removeprefix('model/'))!=expected:
                raise ValueError('persistent model resource changed')
    if policy['package'] != str(model) or policy['runtime'] != '127.0.0.1:9733' or policy['environment'] != 'hardware' or policy['principal'] != 'policy': raise ValueError('local policy binding mismatch')
    release = read_json(model / 'release.json')
    identity=(release['release_id'],release['source_manifest_sha256'],release['model_sha256'])
    allowed={(MODEL,SOURCE,MODEL_HASH)}
    if hoisted: allowed.add(('q1-blinkmorph-7000-18d46216ac62731a','18d46216ac62731a7c67f4d3f4be6be293c2650e51c403a4d8d52f1a2cf9ce30','8f24257b162b6f1e39c37cf6d4c82ed687f83b30e0a0b55e3cc687f0355b6e7c'))
    if hoisted: allowed.add(('q1-blinkmorph-20000-9482b60e0ed60743','9482b60e0ed607430371e6908261775802a7f7a96d964812e1ca59240efeb7d3','61d46084504ad39e5e57cf89615cb81421cca3aaf2d6be5cad072d788072d01f'))
    if hoisted: allowed.add(('q1-mimic-12000-edfa919f89c32d27','577fb22765a03548a6fed51485a40124939c9cedbb6dae885e66b6611a651f86','d55d89c6db2da416436a41c1b58ad0c2a16878db1f40520e8c4fc3e158455ad1'))
    if hoisted: allowed.add(('q1-mimic-40000-c7b6151862091d69','bc9cdfcf3598c78072c9e1d6c5b6d903eec9411a8ce034d0f15127e003270b54','134a200af414cfb532b9c75fc00b3691093374fc8a3ae29fe62a58104296ad52'))
    if hoisted: allowed.add(('q1-mimic-40000-088fbb6fc1140a16','32bb86f9b7ce6bc04443c1b95eb16ad40e904876b6122a252ae9e52e9896c15d','134a200af414cfb532b9c75fc00b3691093374fc8a3ae29fe62a58104296ad52'))
    if hoisted: allowed.add(('q1-mimic-20000-90aa92f81bb8b863','d27ecbd602765743d8aa6d0bcaf9e500096d95ec15110d7f2b1243e9252f527d','26ef5c96cac528c31450b2d6718b7fde67c2b32f9673f33dd31cf4971e300370'))
    if hoisted: allowed.add(('q1-mimic-20000-c86467178c4313cb','b7d4e9085087b5e4f129f5f0cab19adf4fefab4cc2c5450a638e676075f0f3f7','26ef5c96cac528c31450b2d6718b7fde67c2b32f9673f33dd31cf4971e300370'))
    if hoisted: allowed.add(('q1-mimic-25000-ad3c8d7d8917139d','858d2055278f6ab2f21547c67c32e276e0029b0aa51a4572094e1297d5ed7b60','72b8e140ecaefc0bd07a573b18a2c82bc6ab486ac3e5273a24768ff2d2249177'))
    if hoisted: allowed.add(('q1-mimic-26000-3ffa58cc561228b1','2e529696723396a452a81004642a44beadfa41d235d83f13501a3af25ee0b9d5','13ef5cd8a999d42f125c5a1f5ee28736517eaf2a985bc59d7c2a6da1cd375849'))
    if identity not in allowed: raise ValueError('model identity mismatch for SDK scope')
    if (release.get('family')=='mimic') != (runner['model_contract']=='mimic-compact-ref-feedback/v1'): raise ValueError('model input contract mismatch')
    if sha(model/'bundle/SHA256SUMS_ALL')!=identity[1] or sha(model/'bundle/model/q1/policy.onnx')!=identity[2]: raise ValueError('model payload changed')
    historical_path = Path(active['release']) / 'notices/q1-historical-hardware.json'
    if sha(historical_path) != HISTORY: raise ValueError('historical profile mismatch')
    historical = read_json(historical_path)
    if historical['stand_trial']['hardware_config_sha256'] != MOTOR: raise ValueError('historical MotorModule identity mismatch')
    default = read_json(model / 'bundle/model/q1/q1.json',limit=2*1024*1024)['robot']['default_joint_pos']
    if len(default) != 22 or any(abs(a-b) > 1e-6 for a,b in zip(default,historical['stand_trial']['home'])): raise ValueError('neutral model/history mismatch')
    key = Path(policy['key_file']); m = key.stat(); no_links(key)
    if not stat.S_ISREG(m.st_mode) or m.st_mode & 0o077 or not 32 <= m.st_size <= 4096: raise ValueError('existing private runtime key required')
    return active, runner, historical


def vector(value, length):
    if not isinstance(value, list) or len(value) != length or any(type(n) not in (int,float) or not math.isfinite(n) for n in value): raise ValueError('finite complete vector required')
    return value


def check_pose(cache, history, now, hoisted=False):
    if cache.get('schema') not in ('embodied.q1.sdk-state/v1','embodied.q1.sdk-readonly-state/v1') or cache.get('robot_id') != 'q1' or cache.get('connected') is not True: raise ValueError('live Q1 SDK cache required')
    d = cache['diagnostics']; age = now - int(cache['received_unix_ms']) * 1_000_000
    if age < 0 or age >= 80_000_000: raise ValueError('cache expired or future')
    if d['native_joint_names'] != NAMES or int(d.get('sequence',0)) <= 0: raise ValueError('native SDK order/sequence invalid')
    for field in ['joint_received_at_ns','imu_received_at_ns']:
        delta = int(d['generated_at_ns']) - int(d[field])
        if delta < 0 or delta + age >= 80_000_000: raise ValueError('SDK receipt expired')
    stamps = []
    for header in [d['joint_header'],d['imu']]:
        stamp = header['stamp']; sec, ns = stamp['sec'],stamp['nanosec']
        if type(sec) is not int or type(ns) is not int or sec < 0 or not 0 <= ns < 10**9: raise ValueError('invalid SDK publication stamp')
        at = sec * 10**9 + ns
        if not 0 <= now - at < 80_000_000: raise ValueError('SDK publication expired')
        stamps.append(at)
    if abs(stamps[0]-stamps[1]) > 20_000_000: raise ValueError('SDK topic skew exceeded')
    native = d['native']; home = vector(history['stand_trial']['home'],22)
    q = vector(native['position'],22)
    for i,(a,b) in enumerate(zip(q,home)):
        if (not hoisted and abs(a-b) > .2) or not history['lower'][i]-(.02 if hoisted else 0) <= a <= history['upper'][i]+(.02 if hoisted else 0): raise ValueError('neutral entry joint %s error %.6f' % (NAMES[i],abs(a-b)))
    if max(abs(x) for x in vector(native['velocity'],22)) > (.25 if not hoisted else max(history['stand_trial']['measured_velocity_limit'])): raise ValueError('entry velocity exceeded')
    effort=vector(native['effort'],22)
    if not hoisted and any(abs(x) > min(12.,history['stand_trial']['effort_limit'][i]) for i,x in enumerate(effort)): raise ValueError('entry effort exceeded')
    if max(vector(native['temperature'],22)) > (history['max_temperature'] if hoisted else 60): raise ValueError('raw temperature exceeded')
    gyro=vector(d['imu']['angular_velocity'],3)
    if not hoisted and math.hypot(*gyro) > .15: raise ValueError('entry gyro exceeded')
    quat = vector(d['imu']['quaternion_wxyz'],4); norm_squared = sum(n*n for n in quat)
    if abs(norm_squared-1) > .01: raise ValueError('quaternion invalid')
    tilt = math.acos(max(-1,min(1,1-2*(quat[1]**2+quat[2]**2))))
    if not hoisted and tilt > .2: raise ValueError('legacy_assumed_identity entry tilt exceeded')
    return (int(d['sequence']), tuple(stamps), int(cache['received_unix_ms']))


def advancing_pose(path,history,timeout=1.0,hoisted=False):
    for attempt in range(50 if hoisted else 1):
        try:
            first=check_pose(read_json(path,private=True),history,time.time_ns(),hoisted)
            break
        except ValueError as error:
            if not hoisted or 'expired' not in str(error) or attempt==49:raise
            time.sleep(.02)
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        time.sleep(.02)
        try: current=check_pose(read_json(path,private=True),history,time.time_ns(),hoisted)
        except ValueError: continue
        if current[0]>first[0] and current[2]>first[2] and all(a>b for a,b in zip(current[1],first[1])):
            return
    raise ValueError('two independent fresh SDK publication stamps did not advance; raw sequence/meas_stamp stay unchanged')


def render(history, directory, runner, now, live=False, fixture=False, hoisted=False, service=False,
           temperature_limit_raw=MAX_OPERATIONAL_TEMPERATURE_RAW):
    """Pure JSON rendering; no process, SDK, middleware, socket or service calls."""
    hoisted = hoisted or service
    home = history['stand_trial']['home']; evidence = 'explicit-local-neutral-' + str(now)
    expires = now // 10**9 + 899 if live or fixture else now // 10**9 - 1
    until = expires * 10**9
    profile = 'q1-supervised-neutral-6000-v1'; stop = 'q1-supervised-neutral-finite-damping-v1'
    hardware = {'hardware_profile':profile,'validation_id':evidence,'stop_profile':stop,
                'direction':[1.]*22,'encoder_zero':[0.]*22,'lower_motor':history['lower'],'upper_motor':history['upper'],
                'kp':history['kp'],'kd':history['kd'],'max_effort':[min(12.,n) for n in history['stand_trial']['effort_limit']],
                'max_velocity':[.25]*22,'max_step_rad':.01,'max_tracking_error_rad':.2,'max_tilt_rad':.2,'max_temperature':60.,
                'max_observation_age_ns':80_000_000,'sdk_nonblocking_verified':False,'hardware_watchdog_verified':False,
                'supervised_standing_trial':{'evidence_id':evidence,'historical_profile_file':str(directory/'historical.json'),'historical_profile_sha256':HISTORY,
                    'onsite_support_and_estop_confirmed':bool(live or fixture),'timestamp_basis':'sdk_publication','imu_basis':'legacy_assumed_identity',
                    'neutral_position':home,'max_episode_ns':10_000_000_000,'max_target_velocity_rad_s':.08,'max_entry_error_rad':.2,
                    'max_gyro_rad_s':.15,'initial_gain_scale':.05,'gain_ramp_ns':2_000_000_000}}
    model_id=read_json(Path(runner['policy']['package'])/'release.json')['release_id'] if 'package' in runner['policy'] else MODEL
    if not hoisted and model_id!=MODEL: raise ValueError('supervised neutral scope remains 6000 only')
    approval = {'allowed_task_ids':['standing_neutral'],'scope':'physical-q1-supervised-standing-trial-v1','robot_id':'q1','model_package':model_id,'mode':'motion',
                'evidence_expires_unix_s':expires,'runtime_validity_ns':840_000_000_000,'max_target_age_ns':40_000_000,'max_source_age_ns':80_000_000,
                'max_operator_lease_ns':400_000_000,'protective_exit_ns':500_000_000,'native_lower':[max(history['lower'][i],v-.199999) for i,v in enumerate(home)],
                'native_upper':[min(history['upper'][i],v+.199999) for i,v in enumerate(home)],'max_command_delta':[0.]*22,'hardware':hardware}
    clock = {'source_clock':'same-host-unix-sdk-publication','evidence_id':evidence,'source_to_unix_offset_ns':0,'uncertainty_ns':1_000_000,
             'valid_from_unix_ns':now-1_000_000_000,'valid_until_unix_ns':until}
    source = {'joint_topic':history['joint_topic'],'imu_topic':history['imu_topic'],'max_sample_age_ns':80_000_000,'max_pair_skew_ns':20_000_000,
              'max_clock_uncertainty_ns':5_000_000,'joint_clock':clock,'imu_clock':clock,
              'sdk_compatibility':{'profile_id':profile,'evidence_id':evidence,'joint_time_basis':'sdk_publication','imu_time_basis':'sdk_publication','allow_unknown_imu_covariance':True},
              'imu_installation':{'evidence_id':evidence,'frame_id':history['imu_frame'],'pelvis_from_imu':[1.,0.,0.,0.],
                                  'project_world_from_imu_world':[1.,0.,0.,0.],'header_stamp_is_measurement_time':False}}
    write = {'bind':'127.0.0.1:9733','allow_non_loopback':False,'key_file':runner['policy']['key_file'],'principal':runner['policy']['principal'],
             'command_topic':history['command_topic'],'approval_file':str(directory/'approval.json'),'approval_sha256':json_digest(approval),
             'robot_id':'q1','hardware_profile':profile,'model_package':model_id,'startup_task_id':'standing_neutral','mode':'motion','trusted_source':None,
             'audit_file':str(Path(runner['policy'].get('journal','/home/run/.local/state/embodied-edge/q1/policy-flight')).parent/'neutral-sdk-audit.jsonl'),
             'audit_max_bytes':16*1024*1024,'discovery_settle_ns':500_000_000,
             'operational_evidence':{'evidence_id':evidence,'valid_until_unix_ns':until,'vendor_mc_released':bool(live or fixture),
                                     'competing_writers_excluded':bool(live or fixture),'hardware_watchdog_confirmed':False},
             'damping_exit':{'stop_profile':stop,'evidence_id':evidence,'confirmed_for_this_hardware':False,'damping':[min(.8,n) for n in history['fault_kd']],
                             'stopped_velocity_rad_s':[.1]*22,'stable_measurement_ns':100_000_000,'minimum_distinct_measurements':5,
                             'permitted_guard_violations':[],'effort_limit_behavior':'reduce_damping'}}
    policy = copy.deepcopy(runner); policy['policy']['hardware_profile'] = profile
    if hoisted:
        profile='q1-hoisted-sdk-historical-v1';stop='q1-hoisted-sdk-finite-damping-v1'
        # Long-lived validity (100y runtime / 101y evidence) so operational and
        # hoisted sessions never time out or expire mid-run, while remaining
        # well within u64 nanosecond bounds (max ~584y from UNIX epoch).
        long_runtime_ns=100*365*86400*10**9
        expires=now//10**9+101*365*86400 if live or fixture else now//10**9-1;until=expires*10**9
        hardware.update(hardware_profile=profile,stop_profile=stop,max_effort=history['stand_trial']['effort_limit'],
            max_velocity=history['stand_trial']['measured_velocity_limit'],max_step_rad=history['max_step_rad'],
            max_tracking_error_rad=history['max_tracking_error_rad'],max_tilt_rad=history['max_tilt_rad'],
            max_temperature=history['max_temperature'],max_observation_age_ns=int(history['state_timeout_s']*1e9))
        hardware['supervised_standing_trial'].update(hoisted_sdk=True,max_episode_ns=0,max_entry_error_rad=0,
            max_target_velocity_rad_s=max(history['stand_trial']['policy_velocity_limit']),max_gyro_rad_s=0)
        approval.update(scope='physical-q1-hoisted-sdk-v1',runtime_validity_ns=long_runtime_ns,evidence_expires_unix_s=expires,
            max_target_age_ns=120_000_000,native_lower=history['lower'],native_upper=history['upper'],
            max_command_delta=[(b-a)*.999999 for a,b in zip(history['lower'],history['upper'])])
        clock['valid_until_unix_ns']=until
        source.update(max_sample_age_ns=hardware['max_observation_age_ns'],max_pair_skew_ns=int(history['sensor_skew_s']*1e9))
        source['sdk_compatibility']['profile_id']=profile
        write.update(hardware_profile=profile,approval_sha256=json_digest(approval))
        write['operational_evidence']['valid_until_unix_ns']=until
        write['damping_exit'].update(stop_profile=stop,permitted_guard_violations=['position_limits','velocity_limits','effort_limits','temperature_limit','tilt_limit'])
        policy['policy']['hardware_profile']=profile
    if service:
        profile='q1-operational-sdk-historical-v1'
        hardware.update(hardware_profile=profile, max_tracking_error_rad=1.0, max_temperature=validate_operational_temperature(temperature_limit_raw), max_observation_age_ns=200_000_000)
        hardware['supervised_standing_trial'].update(operational_service=True,onsite_support_and_estop_confirmed=False)
        approval['scope']='physical-q1-operational-sdk-v1'
        source.update(max_sample_age_ns=200_000_000)
        write.update(hardware_profile=profile,approval_sha256=json_digest(approval))
        source['sdk_compatibility']['profile_id']=profile
        policy['policy']['hardware_profile']=profile
    return {'approval.json':approval,'sdk.json':{'source':source,'write':write},'policy.json':policy,
            'session.json':{'schema':'embodied.q1.neutral-session/v1','fixture':fixture,'armed':False,'expires_unix_s':expires,
                            'scope':'operational_sdk' if service else 'hoisted_sdk' if hoisted else 'standing_neutral_only','unknown_facts':['measurement_time','imu_installation','hardware_watchdog'],
                            'start_sends_target':False}}


def put(path, data, mode=0o644, owner=None, replace=False):
    no_links(path); parent = parent_fd(path); temporary = path.name + '.new-' + str(os.getpid())
    try:
        try:
            old = os.stat(path.name, dir_fd=parent, follow_symlinks=False)
            if not replace or not stat.S_ISREG(old.st_mode): raise ValueError('refusing existing/nonregular session artifact')
        except FileNotFoundError: pass
        fd = os.open(temporary, os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW, mode, dir_fd=parent)
        try:
            with os.fdopen(fd,'wb') as stream:
                stream.write(data); stream.flush(); os.fsync(stream.fileno())
                os.fchmod(stream.fileno(),mode)
                if owner is not None: os.fchown(stream.fileno(),*owner)
            os.replace(temporary,path.name,src_dir_fd=parent,dst_dir_fd=parent)
            os.fsync(parent)
        finally:
            try: os.unlink(temporary,dir_fd=parent)
            except FileNotFoundError: pass
    finally: os.close(parent)


def write_bundle(directory, rendered, historical_bytes, owner=None):
    no_links(directory); directory.mkdir(mode=0o755)
    os.chmod(directory,0o755)
    put(directory/'historical.json',historical_bytes)
    for name,value in rendered.items(): put(directory/name,encoded(value),0o600 if name=='policy.json' else 0o644,owner if name=='policy.json' else None)


def inventory():
    out=[]
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try: raw=(p/'cmdline').read_bytes()
        except FileNotFoundError: continue
        except PermissionError: raise ValueError('cannot inspect all local SDK processes')
        if raw: out.append((int(p.name),[v.decode(errors='replace') for v in raw.rstrip(b'\0').split(b'\0')]))
    return out


def validate_inventory(processes, expected_sdk_pid):
    sdk=[]
    for pid,args in processes:
        name=Path(args[0]).name
        if name in {'mc','q1-rt','q1-stand','q1-guardian','q1-onboard-edge'} or name.startswith('mc_'):
            raise ValueError('vendor MC or competing legacy writer present: '+name)
        if name=='q1-sdk-server': sdk.append(pid)
    expected=[] if expected_sdk_pid==0 else [expected_sdk_pid]
    if sdk != expected: raise ValueError('single managed SDK owner required')


def run(argv):
    program={'runuser':'/usr/sbin/runuser'}.get(argv[0])
    if program is None: raise ValueError('only fixed runuser tool is allowed')
    return subprocess.run([program,*argv[1:]],check=True,capture_output=True,text=True,timeout=60)


def process_control(active,action):
    return run(['runuser','-u','run','--','/usr/bin/python3',str(Path(active['release'])/'tools/processes.py'),
                '--active',active['_active_path'],action])


def check_local_ownership(stopped=False,active=None):
    if active is None:raise ValueError('ordinary process context required')
    pid=0
    if not stopped:
        record=read_json(Path(active['process_state_dir'])/'sdk.json',private=True)
        pid=record['pid'];p=Path('/proc')/str(pid)
        ticks=(p/'stat').read_text().rsplit(')',1)[1].split()[19]
        if ticks!=record['start_ticks'] or str((p/'exe').resolve())!=str(Path(active['sdk_release'])/'bin/q1-sdk-server'):
            raise ValueError('managed SDK process identity mismatch')
    validate_inventory(inventory(),pid)


def check_motor_module():
    if sha(MOTOR_PATH)!=MOTOR: raise ValueError('current MotorModule differs from approved efe744 configuration')


def preflight(active, directory):
    # Never execute a run-owned release, launcher, or Python module as root.
    args=['runuser','-u','run','--',str(Path(active['sdk_release'])/'run'),'q1-sdk-server',
          '--config',str(directory/'sdk.json'),'--config-sha256',sha(directory/'sdk.json'),
          '--enable-publisher','--preflight-only']
    result=run(args)
    try: report=json.loads(result.stdout.strip().splitlines()[-1])
    except (ValueError,IndexError): raise ValueError('SDK preflight report invalid')
    profile=read_json(directory/'sdk.json')['write']['hardware_profile']; service=profile=='q1-operational-sdk-historical-v1'
    hoisted=profile=='q1-hoisted-sdk-historical-v1'
    if report.get('preflight_valid') is not True or report.get('publisher_created') is not False or report.get('hardware_command_sent') is not False or report.get('execution_scope')!=('operational_sdk' if service else 'hoisted_sdk' if hoisted else 'supervised_standing_trial'): raise ValueError('SDK preflight did not confirm no-command scope')
    put(directory/'preflight.json',encoded(report))


def fetch_backend(active):
    authority=active['listen']; url=urllib.parse.urlsplit('http://'+authority)
    address=ipaddress.ip_address(url.hostname)
    if not url.port or url.path or url.username or url.password: raise ValueError('literal local console authority required')
    # Refuse a remote address even when a modified active record names one.
    family=socket.AF_INET6 if address.version==6 else socket.AF_INET
    with socket.socket(family,socket.SOCK_STREAM) as probe: probe.bind((str(address),0))
    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self,*args): raise ValueError('console redirect rejected')
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect())
    with opener.open('http://'+authority+'/blinkmorph',timeout=2) as response:
        page=response.read(2*1024*1024+1)
    if len(page)>2*1024*1024: raise ValueError('console HTML exceeds bound')
    token=re.search(rb'name="blinkmorph-token" content="([^"<>]+)"',page)
    if token is None or len(token.group(1))>256: raise ValueError('console token unavailable')
    request=urllib.request.Request('http://'+authority+'/v1/blinkmorph/state',headers={'X-BlinkMorph-Token':token.group(1).decode('ascii')})
    with opener.open(request,timeout=2) as response: data=response.read(256*1024+1)
    if len(data)>256*1024: raise ValueError('console state exceeds bound')
    return json.loads(data)['backend']


def ready_backend(backend,profile):
    diag=backend.get('runtime_diagnostics') or {}; scope=diag.get('execution_scope') or {}
    service=profile=='q1-operational-sdk-historical-v1'
    if service:
        return (backend.get('connected') is True and backend.get('runtime_read_only') is False
            and diag.get('hardware_profile')==profile and scope.get('kind')=='operational_sdk'
            and backend.get('phase')!='fault' and backend.get('task') is None
            and (backend.get('metrics') or {}).get('published')==0
            and (backend.get('metrics') or {}).get('inference_service',{}).get('warmup_completed') is True)
    if backend.get('connected') is not True or backend.get('runtime_read_only') is not False or backend.get('execution_available') is not True: return False
    hoisted=profile=='q1-hoisted-sdk-historical-v1'
    if scope.get('kind')!=('operational_sdk' if service else 'hoisted_sdk' if hoisted else 'supervised_standing_trial'): return False
    if not hoisted and scope.get('allowed_task_ids')!=['standing_neutral']: return False
    if diag.get('hardware_profile')!=profile: return False
    if any(scope.get(k) is not False for k in ['measurement_time_verified','imu_installation_verified','hardware_watchdog_verified']): return False
    if not hoisted and (scope.get('owner_window_started') is not False or scope.get('owner_window_closed') is not False): return False
    if backend.get('task') is not None or backend.get('phase')=='fault' or (backend.get('metrics') or {}).get('published')!=0: return False
    if diag.get('blockers') or (diag.get('authority') or {}).get('model_writable') is not True: return False
    return True


def wait_ready(active,profile,timeout=90):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        try:
            process_control(active,'status')
            if ready_backend(fetch_backend(active),profile): return
        except (ValueError,OSError,KeyError,subprocess.SubprocessError): pass
        time.sleep(.2)
    raise ValueError('session startup unconfirmed: services/API/scope/profile/no-target checks failed')


def pc_receive_time_source():
    profile = 'pico-sdk-body-pc-receive-time/v2'
    identity = ('source_id','device_id','stream_id','calibration_id','calibration_hash','calibration_epoch')
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    for _ in range(25):
        started = time.monotonic_ns()
        try:
            with opener.open('http://127.0.0.1:8773/v2/mocap/state', timeout=.35) as response:
                state = json.loads(response.read(65537))
            elapsed = time.monotonic_ns() - started
            latest = state['latest'] or {}
            if (state['schema'] == 'embodied.mocap.state/v2'
                and state['profile'] == latest.get('input_profile') == profile
                and state['sample_time_origin'] == 'pc_sdk_callback'
                and state['source_kind'] == latest.get('source_kind') == 'native'
                and state['calibration_status'] == 'verified' and state['input_valid'] is True
                and latest.get('slots') == [0,7,8,20,21]
                and (latest.get('native_deadman_released') is True or state['native_deadman_authorized'] is True)
                and all(isinstance(state.get(key),str) and 0 < len(state[key]) <= 256
                        and state[key] == latest.get(key) for key in identity)
                and re.fullmatch('[0-9a-f]{64}',state['calibration_hash'])
                and 0 < int(state['calibration_epoch']) < 2**64
                and elapsed < int(latest['valid_until_receiver_ns']) - int(state['receiver_monotonic_ns']) <= 80_000_000):
                return dict({key:state[key] for key in identity},kind='native',input_profile=profile,
                            calibration_epoch=int(state['calibration_epoch']))
        except (OSError,ValueError,KeyError,TypeError):
            pass
        time.sleep(.06)
    raise ValueError('no fresh calibrated PC receive-time PICO source on loopback:8773')


def arm(active_path, directory, onsite, hoisted=False, service=False, h1_pc_receive_time=False):
    hoisted = hoisted or service
    if not onsite and not service: raise ValueError('explicit --onsite-support-and-estop confirmation required')
    if h1_pc_receive_time and not (onsite and service):
        raise ValueError('H1 field trial requires normal service with on-site support and emergency stop confirmed')
    if os.geteuid()!=0: raise ValueError('arm requires local root')
    check_root_path(Path(__file__).absolute()); check_root_path(directory,missing=True)
    active,runner,history=load_context(active_path,hoisted=hoisted)
    if 'process_state_dir' not in active:raise ValueError('migrate to project-local processes before arming')
    control=dict(active,_active_path=str(active_path))
    if not service: advancing_pose(Path(active['telemetry_file']),history,hoisted=hoisted)
    check_motor_module(); check_local_ownership(active=active)
    user=pwd.getpwnam('run'); owner=(user.pw_uid,user.pw_gid)
    temperature_limit = operational_temperature_limit(OPERATIONAL_PROTECTION) if service else history['max_temperature']
    rendered=render(history,directory,runner,time.time_ns(),live=True,hoisted=hoisted,service=service,
                    temperature_limit_raw=temperature_limit)
    if hoisted:
        catalog=read_json(Path(active.get('model_package',str(Path(active['release'])/'model')))/'bundle/references/catalog.json')
        tasks=['standing_neutral','standing_half_squat','rpent_5pt']+[c['name'] for c in catalog['clips'] if c['robot']=='q1' and (c.get('status')=='candidate_not_hardware_qualified' or (c.get('status')=='simulation_reference_not_hardware_qualified' and c['name'].startswith(('dance','motiondecode_','walk','turn'))))]
        rendered['approval.json']['allowed_task_ids']=sorted(set(tasks))
        rendered['sdk.json']['write']['approval_sha256']=json_digest(rendered['approval.json'])
    if h1_pc_receive_time:
        motion = rendered['approval.json']
        motion['allowed_task_ids'] = sorted(set(motion['allowed_task_ids']) | {'human_h1_hold'})
        human = copy.deepcopy(motion)
        human.update(mode='human_h1',allowed_task_ids=['human_h1'])
        rendered['human-h1-approval.json'] = human
        rendered['sdk.json']['write'].update(
            approval_sha256=json_digest(motion),
            trusted_source=pc_receive_time_source(),
            human_h1_approval={'file':str(directory/'human-h1-approval.json'),'sha256':json_digest(human)},
        )
    historical=read_bytes(Path(active['release'])/'notices/q1-historical-hardware.json')
    write_bundle(directory,rendered,historical,owner)
    put(directory/'readonly-active.json',encoded(active))
    put(directory/'readonly-policy.json',read_bytes(Path(active['policy_config']),private=True))
    put(directory/'readonly-sdk.json',read_bytes(Path(active['sdk_config']),private=True))
    preflight(active,directory)
    if not service: advancing_pose(Path(active['telemetry_file']),history,hoisted=hoisted)
    check_motor_module(); check_local_ownership(active=active)
    if read_json(active_path,private=True)!=active: raise ValueError('active record changed during preflight')
    candidate=copy.deepcopy(active)
    candidate.update({'sdk_config':str(directory/'sdk.json'),'sdk_config_sha256':sha(directory/'sdk.json'),
                      'policy_config':str(directory/'policy.json'),'policy_config_sha256':sha(directory/'policy.json'),'publisher_enabled':True})
    put(directory/'armed-active.json',encoded(candidate))
    # Stop UI/policy before the SDK owner; start in reverse. No command RPC exists here.
    process_control(control,'stop')
    try:
        check_local_ownership(stopped=True,active=active)
        if not hoisted and time.time_ns()>=rendered['session.json']['expires_unix_s']*10**9-841_000_000_000: raise ValueError('session preflight took too long; re-arm explicitly')
        put(active_path,encoded(candidate),0o600,owner,replace=True)
        process_control(dict(candidate,_active_path=str(active_path)),'start')
        wait_ready(dict(candidate,_active_path=str(active_path)),rendered['approval.json']['hardware']['hardware_profile'])
        put(directory/'arm-result.json',encoded({'armed':True,'start_sends_target':False,'expires_unix_s':rendered['session.json']['expires_unix_s']}))
    except Exception as start_error:
        # Restore readonly references even if stopping the processes fails. A failure
        # never auto-restarts services or restores any writable configuration.
        stop_error=None; restore_error=None
        try: process_control(dict(candidate,_active_path=str(active_path)),'stop')
        except Exception as error: stop_error=error
        try: put(active_path,encoded(active),0o600,owner,replace=True)
        except Exception as error: restore_error=error
        report={'armed':None,'arm_succeeded':False,'physical_stop_confirmed':False,'startup_error':str(start_error),'stop_error':str(stop_error) if stop_error else None,
                'restore_error':str(restore_error) if restore_error else None,'readonly_active_restored':restore_error is None,
                'services_stop_confirmed':stop_error is None}
        try: put(directory/'arm-failure.json',encoded(report))
        except OSError: pass
        if stop_error or restore_error:
            raise ValueError('arm failed; cleanup stop=' + str(stop_error) + '; readonly restore=' + str(restore_error)) from start_error
        raise


def disarm(active_path,directory):
    if os.geteuid()!=0: raise ValueError('disarm requires local root')
    check_root_path(Path(__file__).absolute()); check_root_path(directory)
    for name in ['readonly-active.json','readonly-policy.json','readonly-sdk.json','armed-active.json']: check_root_path(directory/name)
    previous=read_json(directory/'readonly-active.json'); current=read_json(active_path,private=True)
    expected=read_json(directory/'armed-active.json')
    if current not in (expected,previous) or previous.get('publisher_enabled') is not False or previous.get('schema')!=ACTIVE_SCHEMA: raise ValueError('session active identity mismatch; refusing unrelated configuration')
    sdk=read_json(directory/'readonly-sdk.json')
    if sdk.get('write') is not None: raise ValueError('readonly backup required')
    for key,name in [('policy_config','readonly-policy.json'),('sdk_config','readonly-sdk.json')]:
        if sha(directory/name)!=previous[key+'_sha256']: raise ValueError('readonly backup digest mismatch')
    for key in ['release','sdk_release']: verify_package(Path(previous[key]))
    user=pwd.getpwnam('run'); owner=(user.pw_uid,user.pw_gid)
    control=dict(current,_active_path=str(active_path))
    stop_error=None; restore_errors=[]
    try:
        process_control(control,'stop'); check_local_ownership(stopped=True,active=current)
    except Exception as error: stop_error=error
    # A failed stop must not leave the next service start pointing to a writable
    # session. Restoring references is distinct from confirming physical stop.
    for key,name in [('policy_config','readonly-policy.json'),('sdk_config','readonly-sdk.json')]:
        try: put(Path(previous[key]),read_bytes(directory/name),0o600,owner,replace=True)
        except Exception as error: restore_errors.append(str(error))
    active_restored=False
    try:
        put(active_path,encoded(previous),0o600,owner,replace=True)
        active_restored=True
    except Exception as error: restore_errors.append(str(error))
    if stop_error or restore_errors:
        put(directory/'disarm-failure.json',encoded({'armed':None,'disarm_succeeded':False,'stop_error':str(stop_error) if stop_error else None,
            'restore_errors':restore_errors,'readonly_active_restored':active_restored,'services_stop_confirmed':stop_error is None,
            'physical_stop_confirmed':False}),replace=True)
        raise ValueError('disarm stop failed or readonly restore failed: '+str(stop_error)+'; '+str(restore_errors))
    process_control(dict(previous,_active_path=str(active_path)),'start')
    put(directory/'disarm-result.json',encoded({'armed':False,'publisher_enabled':False,'start_sends_target':False}),replace=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__); sub=parser.add_subparsers(dest='command',required=True)
    for name in ['prepare-session','arm','disarm']:
        p=sub.add_parser(name); p.add_argument('--active',type=Path,default=Path('/home/user/embodied_edge/config/onboard-active.json'));p.add_argument('--session-dir',type=Path,required=True)
        if name=='prepare-session': p.add_argument('--fixture',action='store_true',help='future-dated offline fixture only; cannot arm')
        if name=='arm':
            p.add_argument('--service',action='store_true',help='provision normal service; no robot command or on-site support assertion')
            p.add_argument('--onsite-support-and-estop',action='store_true')
            p.add_argument('--hoisted-sdk',action='store_true',help='inherit a891b86 supported SDK controls; requires actual hoist')
            p.add_argument('--h1-pc-receive-time',action='store_true',help='explicit on-site H1 trial with the calibrated PC receiver')
    a=parser.parse_args()
    if a.command=='prepare-session':
        active,runner,history=load_context(a.active)
        rendered=render(history,a.session_dir,runner,time.time_ns(),fixture=a.fixture)
        write_bundle(a.session_dir,rendered,read_bytes(Path(active['release'])/'notices/q1-historical-hardware.json'))
        print(json.dumps({'prepared':True,'armed':False,'fixture':a.fixture,'expired_by_default':not a.fixture,'directory':str(a.session_dir)})); return
    if os.geteuid()!=0: raise ValueError('arm/disarm require local root')
    # Cooperating helper invocations serialize the active-record/service transition.
    lock=Path('/run/embodied-edge-q1-neutral-session.lock')
    fd=os.open(lock,os.O_CREAT|os.O_RDWR|os.O_NOFOLLOW,0o600)
    with os.fdopen(fd,'r+') as stream:
        m=os.fstat(stream.fileno())
        if m.st_uid!=0 or m.st_mode&0o077: raise ValueError('root private session lock required')
        fcntl.flock(stream,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if a.command=='arm': arm(a.active,a.session_dir,a.onsite_support_and_estop,a.hoisted_sdk,a.service,a.h1_pc_receive_time)
        else: disarm(a.active,a.session_dir)
    print(json.dumps({'armed':a.command=='arm','start_sends_target':False}))


if __name__=='__main__':
    try: main()
    except (ValueError,OSError,KeyError,TypeError,subprocess.SubprocessError) as error:
        raise SystemExit('SDK session refused: '+str(error))

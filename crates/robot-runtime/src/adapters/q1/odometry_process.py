#!/usr/bin/env python3
"""Project-owned, read-only use of Q1's installed legged odometry estimator."""
import argparse
import copy
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

NAMESPACE = '/embodied_edge/q1/odometry'
VENDOR = Path('/robot/software/legged_odom/bin')
SENSOR_TOPICS = {'/aima/hal/imu/state', '/aima/hal/joint/state', '/aima/mc/common/state'}

def render(main, parameters, vendor, work):
    """Pure config generation; keeps sensor calibration without an MC action prerequisite."""
    main, parameters = copy.deepcopy(main), copy.deepcopy(parameters)
    publishers = main['aimrt']['channel']['pub_topics_options']
    mapping = {row['topic_name']: NAMESPACE + row['topic_name'] for row in publishers}
    def rewrite(value):
        if isinstance(value, dict):
            return {key: rewrite(item) for key, item in value.items()}
        if isinstance(value, list):
            return [rewrite(item) for item in value]
        return mapping.get(value, value) if isinstance(value, str) else value
    main = rewrite(main)
    aim = main['aimrt']
    aim['plugin']['plugins'] = [p for p in aim['plugin']['plugins'] if p['name'] == 'ros2_plugin']
    if len(aim['plugin']['plugins']) != 1:
        raise ValueError('exactly one ROS2 input plugin required')
    aim['plugin']['plugins'][0]['options']['node_name'] = 'embodied_q1_odometry'
    aim['channel']['backends'] = [b for b in aim['channel']['backends'] if b['type'] == 'ros2']
    for row in aim['channel']['sub_topics_options']:
        if row['topic_name'] not in SENSOR_TOPICS:
            raise ValueError('unexpected estimator input')
        row['enable_backends'] = ['ros2']
    aim['log']['backends'] = [{'type': 'console'}]
    aim['configurator'] = {'temp_cfg_path': str(work / 'generated')}
    module = main['OnlineLeggedOdomModule']
    module.update(env_path=str(vendor), config_path=str(work / 'parameters.yaml'),
                  enable_tf=False, enable_path=False, enable_csv=False)
    params = parameters['legged_odom']
    params.update(urdf_filename=str(vendor / 'urdf/q1_22dof.urdf'),
                  init_robot_state_source='heuristic', enable_init_robot_state_gate=False,
                  in_plane_assumption=False, enable_debug_stream=False,
                  enable_touch_detection=False)
    for sensor in ['gyro', 'accel']:
        if params['enable_'+sensor+'_bias_calibration'] is not True or params[sensor+'_bias_calibration_frames'] != 300:
            raise ValueError('sensor startup calibration required')
    for row in aim['channel']['pub_topics_options']:
        if not row['topic_name'].startswith(NAMESPACE + '/'):
            raise ValueError('estimator output outside private namespace')
    return main, parameters

def run(config_path):
    import yaml
    config = json.loads(config_path.read_text())
    if config.keys() != {'state_dir'}:
        raise ValueError('unexpected odometry launch configuration')
    work = Path(config['state_dir'])
    if not work.is_absolute() or '..' in work.parts:
        raise ValueError('absolute estimator state directory required')
    for path in [work, *work.parents]:
        if path.is_symlink():
            raise ValueError('estimator state symlink rejected')
    work.mkdir(mode=0o700, parents=True, exist_ok=True)
    owner = os.open(work/'owner.lock', os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
    main_path = VENDOR/'cfg/legged_odom_q1.yaml'
    params_path = VENDOR/'cfg/params_legged_odometry_q1.yaml'
    main, params = render(yaml.safe_load(main_path.read_text()), yaml.safe_load(params_path.read_text()), VENDOR, work)
    for name, value in [('config.yaml', main), ('parameters.yaml', params)]:
        destination = work/name
        if destination.is_symlink():
            raise ValueError('estimator generated file symlink rejected')
        destination.write_text(yaml.safe_dump(value, sort_keys=False))
        destination.chmod(0o600)
    environment = os.environ.copy()
    for key in ['ROBOT_ENABLE_LOG_CONTROL', 'ROBOT_ENABLE_TRACE', 'ROBOT_ENABLE_EVENT_COMPONENT',
                'ROBOT_ENABLE_HDS_COMPONENT', 'ROBOT_ENABLE_MONITOR', 'ROBOT_ENABLE_MONITOR_COMPONENT']:
        environment[key] = 'false'
    environment.update(EM_APP_NAME='embodied-edge-q1-odometry', OTA_LOG_LEVEL='info', LOG_PATH=str(work))
    environment['LD_LIBRARY_PATH'] = str(VENDOR.parent/'lib') + ':' + str(VENDOR) + ':' + environment.get('LD_LIBRARY_PATH', '')
    stopping = False
    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True
    for number in [signal.SIGINT, signal.SIGTERM]:
        signal.signal(number, stop)
    child = subprocess.Popen([str(VENDOR/'aima-legged_odom-app'), '--cfg_file_path='+str(work/'config.yaml')],
                             cwd=VENDOR, env=environment, stdin=subprocess.DEVNULL, start_new_session=True)
    print(json.dumps({'kind':'q1_readonly_odometry_start', 'pid':child.pid, 'namespace':NAMESPACE,
                      'vendor_binary_sha256':hashlib.sha256((VENDOR/'aima-legged_odom-app').read_bytes()).hexdigest(),
                      'vendor_config_sha256':hashlib.sha256(main_path.read_bytes()).hexdigest(),
                      'vendor_parameters_sha256':hashlib.sha256(params_path.read_bytes()).hexdigest(),
                      'sensor_transport':'ros2', 'initialization':'300_frame_sensor_calibration_without_mc_action_gate',
                      'hardware_command_publisher':False, 'measurement_time_verified':False}), flush=True)
    try:
        while not stopping and child.poll() is None:
            time.sleep(.1)
        if not stopping and child.returncode:
            raise RuntimeError('read-only odometry estimator exited: '+str(child.returncode))
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        os.close(owner)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    run(parser.parse_args().config)

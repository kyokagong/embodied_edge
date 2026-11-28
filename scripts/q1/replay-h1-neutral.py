#!/usr/bin/env python3
"""CPU input interventions on captured H1 logs. No robot, publisher or plant simulation.
Requires numpy/onnxruntime in the selected Python environment.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort

POINTS = [0, 7, 8, 20, 21]


def rotation(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def rz(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def heading(r):
    return rz(np.arctan2(r[1, 0], r[0, 0]))


def rot6(r):
    return r[:, :2].reshape(-1)


def anchor_rotation(robot, obs):
    quaternions = []
    for body in robot['fk']['bodies']:
        local = rotation(body['quat'])
        for joint in body['joints']:
            axis = np.asarray(joint['axis'], float)
            t = obs['q'][joint['native_index']] - joint['ref']
            cross = np.array([[0., -axis[2], axis[1]], [axis[2], 0., -axis[0]], [-axis[1], axis[0], 0.]])
            local = local @ (np.eye(3)*np.cos(t) + (1-np.cos(t))*np.outer(axis, axis) + np.sin(t)*cross)
        parent = rotation(obs['pelvis_quaternion']) if body['parent'] < 0 else quaternions[body['parent']]
        quaternions.append(parent @ local)
    return quaternions[robot['fk']['anchor']]


def inputs(record):
    out = {}
    for k, value in record['inputs'].items():
        if isinstance(value, dict):
            value = value['values']
        out[k] = np.asarray(value, dtype=np.bool_ if k.endswith('mask') else np.float32).reshape(1, -1)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--records', required=True, type=Path)
    p.add_argument('--bundle', required=True, type=Path)
    p.add_argument('--split', required=True, type=Path)
    p.add_argument('--report', required=True, type=Path)
    args = p.parse_args()
    manifest = json.loads((args.split/'manifest.json').read_text())
    models = {}
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    for name in ['motion', 'human_h1']:
        row = manifest['models'][name]
        path = args.split/row['file']
        assert hashlib.sha256(path.read_bytes()).hexdigest() == row['sha256']
        models[name] = ort.InferenceSession(str(path), sess_options=opts, providers=['CPUExecutionProvider'])
    metadata = json.loads((args.bundle/'model/q1/q1.json').read_text())
    robot = metadata['robot']
    names = robot['native_joint_names']
    order = np.asarray(robot['translator']['perm'])
    signs = np.asarray(robot['translator']['sign'])
    nz = order >= 0
    home = np.asarray(robot['default_joint_pos'])
    scale = np.asarray(robot['action_scale'])
    hip = names.index('right_hip_pitch_joint')

    def run(values, name='human_h1'):
        model = models[name]
        feed = {v.name: np.asarray(values[v.name], dtype=np.bool_ if v.type == 'tensor(bool)' else np.float32).reshape(
            [n if isinstance(n, int) and n > 0 else 1 for n in v.shape]) for v in model.get_inputs()}
        return model.run(None, feed)[0].reshape(-1)

    def native(action):
        q = home.copy()
        q[order[nz]] += signs[nz]*action[nz]*scale[order[nz]]
        return q

    def action(q):
        result = np.zeros(29, np.float32)
        result[nz] = signs[nz]*(q[order[nz]]-home[order[nz]])/scale[order[nz]]
        return result

    windows = json.loads((args.bundle/'references/recovery_windows.json').read_text())
    row = next(r for r in windows['windows'] if r['robot'] == 'q1' and r['category'] == 'half_squat')
    paired = args.bundle/row['human_file']
    assert hashlib.sha256(paired.read_bytes()).hexdigest() == row['human_sha256']
    z = np.load(paired, allow_pickle=False)
    frame = row['hold_frame']
    pos, quat = z['human_pos_w'][frame].astype(float), z['human_quat_w'][frame].astype(float)
    yinv = heading(rotation(quat[0])).T
    reference = np.zeros((10, 24, 9), np.float32)
    reference[:, :, :3] = (yinv @ (pos-pos[0]*[1, 1, 0]).T).T
    reference[:, :, 3:] = np.asarray([rot6(yinv @ rotation(q)) for q in quat])
    undo = rotation([np.sqrt(.5), -np.sqrt(.5), 0., 0.]) @ rotation([np.sqrt(.5), 0., 0., -np.sqrt(.5)])
    body = rotation(quat[0]) @ undo
    records = []
    for line in args.records.open():
        try:
            r = json.loads(line)
        except ValueError:
            continue
        records.append(r)
    trials = sorted(set(r.get('trial', 0) for r in records))
    results = []
    for trial in trials:
        rs = [r for r in records if r.get('trial', 0) == trial]
        human = [r for r in rs if r.get('kind') == 'policy_inference' and r.get('mode', r.get('binding', {}).get('mode')) == 'human_h1' and r.get('inputs') and r.get('raw_action_29')]
        if not human:
            continue
        first = min(human, key=lambda r: r.get('seq', r.get('trace', {}).get('target_sequence', 0)))
        sequence = first.get('seq', first.get('trace', {}).get('target_sequence'))
        pub = next(r for r in rs if r.get('kind') == 'sdk_publication' and r.get('seq') == sequence-1)
        prepared = next(r for r in rs if r.get('kind') == 'target_prepared' and r.get('seq') == sequence)
        obs = prepared['observation']
        origin = np.asarray(pub['receipt']['commanded_native'])
        x = inputs(first)
        pose = x['goal_human'].reshape(10, 24, 9)
        robot_anchor = anchor_rotation(robot, obs)
        align = heading(robot_anchor) @ heading(body).T
        corrected_heading = np.tile(rot6(robot_anchor.T @ align @ body), 10).reshape(1, 60)
        variants = {
            'logged_input': x,
            'neutral_pose_and_robot_heading': dict(x, goal_human=reference.reshape(1, 2160), human_heading=corrected_heading),
        }
        result = {'trial': trial, 'first_sequence': sequence, 'model_reproduction_max_abs_error': float(np.max(np.abs(run(x)-np.asarray(first['raw_action_29'])))),
                  'ankle_height_offset_m': float(np.mean(pose[0, [7, 8], 2]-reference[0, [7, 8], 2])), 'variants': {}}
        for label, v in variants.items():
            h0 = x['obs_history'].reshape(10, 93)
            h = h0.copy()
            previous = origin.copy()
            commands = []
            raw_first = None
            for step in range(90):
                if step:
                    h = np.concatenate([h[1:], np.concatenate([h0[-1, :64], action(previous)])[None, :]])
                raw = native(run(dict(v, obs_history=h.reshape(1, 930))))
                if raw_first is None:
                    raw_first = raw.copy()
                t = min(step/30., 1.)
                previous = origin+(raw-origin)*(t*t*(3-2*t))
                assert np.isfinite(previous).all()
                commands.append(previous.copy())
            commands = np.asarray(commands)
            result['variants'][label] = {'raw_first_right_hip_rad': float(raw_first[hip]),
                'first_applied_max_delta_rad': float(np.max(np.abs(commands[0]-origin))),
                'peak_right_hip_delta_rad': float(np.max(np.abs(commands[:, hip]-origin[hip]))),
                'peak_leg_delta_rad': float(np.max(np.abs(commands[:, :12]-origin[:12]))),
                'last_right_hip_rad': float(commands[-1, hip])}
        # Frozen human reference continues to expose robot attitude error to H1.
        tilted = rz(0.) @ rotation([np.cos(.025), 0., np.sin(.025), 0.]) @ robot_anchor
        base = variants['neutral_pose_and_robot_heading']
        correction = np.tile(rot6(tilted.T @ align @ body), 10).reshape(1, 60)
        delta = float(np.max(np.abs(run(base)-run(dict(base, human_heading=correction)))))
        result['frozen_reference_feedback_response_max_action_delta'] = delta
        assert result['model_reproduction_max_abs_error'] < 1e-4
        assert result['variants']['neutral_pose_and_robot_heading']['first_applied_max_delta_rad'] == 0.
        assert delta > 1e-4
        results.append(result)
    assert len(results) >= 2, 'requires both recorded falls'
    report = {'hardware_command_sent': False, 'plant_simulation': False, 'physical_balance_qualified': False,
        'method': '90 inference steps with recorded first robot observation fixed; input intervention, not a prediction of robot dynamics',
        'records_sha256': hashlib.sha256(args.records.read_bytes()).hexdigest(),
        'models': {k: v['sha256'] for k, v in manifest['models'].items()},
        'neutral_human_reference': row, 'results': results}
    args.report.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'report': str(args.report), 'trials': len(results), 'checks_passed': True, 'physical_balance_qualified': False}))


if __name__ == '__main__':
    main()

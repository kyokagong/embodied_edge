#!/usr/bin/env python3
"""Offline incident audit. Reads recorded inputs and supplied NPZ; no robot I/O.

NumPy is required; --ablate additionally requires ONNX Runtime. Ablations are
counterfactual model inputs, never a claim of closed-loop stability.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np


def rotation(q):
    w, x, y, z = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def yaw_matrix(matrix):
    angle = np.arctan2(matrix[1, 0], matrix[0, 0])
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def from_six(values):
    columns = np.asarray(values).reshape(3, 2)
    x = columns[:, 0] / np.linalg.norm(columns[:, 0])
    y = columns[:, 1] - x * (x @ columns[:, 1])
    y /= np.linalg.norm(y)
    return np.column_stack((x, y, np.cross(x, y)))


def actual_fk(geometry, q, position, root_rotation):
    poses = []
    for i, body in enumerate(geometry['bodies']):
        if i == 0:
            poses.append((np.asarray(position), root_rotation))
            continue
        offset = np.array(body['pos'], dtype=float)
        local = rotation(body['quat'])
        for joint in body['joints']:
            axis = np.array(joint['axis'])
            half = (q[joint['native_index']] - joint.get('ref', 0)) / 2
            turn = rotation(np.r_[np.cos(half), axis*np.sin(half)])
            pivot = np.array(joint.get('pos', [0, 0, 0]))
            offset += local @ (pivot-turn@pivot)
            local = local @ turn
        parent_p, parent_r = poses[body['parent']]
        poses.append((parent_p+parent_r@offset, parent_r@local))
    return poses


def feedback(actual, pelvis, reference, frame_indices, transform, translation, effectors):
    errors = []
    for frame in frame_indices:
        for body, actual_body in effectors:
            p, r = actual[actual_body]
            target_p = transform @ reference['body_pos_w'][frame, body] + translation
            target_r = transform @ rotation(reference['body_quat_w'][frame, body])
            errors.extend(pelvis.T @ (target_p-p))
            errors.extend((r.T @ target_r)[:, :2].flatten())
    return np.r_[errors, np.ones(16)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--incident', type=Path, required=True)
    parser.add_argument('--package', type=Path, required=True, help='Original compact source bundle')
    parser.add_argument('--formal-package', type=Path, required=True, help='Normalized deployment package')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--ablate', action='store_true')
    args = parser.parse_args()
    with gzip.open(args.incident/'first-policy.jsonl.gz', 'rt') as stream:
        records = [json.loads(line) for line in stream]
    inference = [r for r in records if r.get('kind') == 'policy_inference']
    prepared = [r for r in records if r.get('kind') == 'target_prepared']
    assert len(inference) == len(prepared) > 0
    metadata = json.loads((args.package/'model/q1/metadata.json').read_text())
    formal = json.loads((args.formal_package/'bundle/model/q1/q1.json').read_text())['robot']
    geometry = formal['fk']
    bodies = [b['name'] for b in geometry['bodies']]
    native_names = metadata['native_joint_order']
    perm = np.array(metadata['native_mapping']['perm'])
    present = perm >= 0
    windows = json.loads((args.package/'references/recovery_windows.json').read_text())['windows']
    window = next(w for w in windows if w['robot'] == 'q1' and w['category'] == 'seated')
    seated = np.load(args.package/window['file'])
    neutral = np.load(args.package/'references/q1/neutral.npz')
    references = {'standing_half_squat': seated, 'standing_neutral': neutral}
    errors, goal_errors, rows, initial = [], [], [], None
    for record, target in zip(inference, prepared):
        assert record['trace']['target_sequence'] == target['target']['sequence']
        task = record['trace']['task_id']
        reference = references[task]
        names = reference['joint_names'].astype(str).tolist()
        order = [names.index(n) for n in native_names]
        canonical = np.zeros((len(reference['joint_pos']), 29))
        canonical[:, present] = reference['joint_pos'][:, np.array(order)[perm[present]]]
        goal = np.array(record['inputs']['goal_motion']['values']).reshape(10, 67)
        distance = np.max(np.abs(canonical-goal[0, :29]), axis=1)
        command_frame = int(np.argmin(distance))
        assert distance[command_frame] < 1e-6
        frame_indices = np.maximum(command_frame-1, 0) + np.arange(4)
        frame_indices = np.minimum(frame_indices, len(canonical)-1)
        if task == 'standing_neutral':
            frame_indices[:] = 0
        source = record['ref_feedback_source']
        actual = actual_fk(geometry, target['observation']['q'], source['actual_pelvis_position'],
                           rotation(source['actual_pelvis_quaternion']))
        body_names = reference['body_names'].astype(str).tolist()
        anchor = bodies.index('torso_link')
        ref_anchor = body_names.index('torso_link')
        # Infer the task's fixed yaw from its *goal orientation*, independently
        # of the 160D feedback values that are being checked.
        model_from_world = rotation(source['world_alignment_rotation']).T
        model_anchor = model_from_world @ actual[anchor][1]
        task_rotation = model_anchor @ from_six(goal[0, 61:67]) @ rotation(reference['body_quat_w'][command_frame, ref_anchor]).T
        assert np.max(abs(task_rotation-yaw_matrix(task_rotation))) < 2e-5
        root_body = body_names.index('pelvis')
        first_root = task_rotation @ reference['body_pos_w'][command_frame,root_body]
        heading_inv = yaw_matrix(task_rotation @ rotation(reference['body_quat_w'][command_frame,root_body])).T
        rebuilt_goal = []
        for k in range(10):
            frame = min(command_frame+k, len(canonical)-1)
            qd = np.zeros(29)
            qd[present] = reference['joint_vel'][frame,np.array(order)[perm[present]]]
            position = heading_inv @ (task_rotation@reference['body_pos_w'][frame,ref_anchor]-np.r_[first_root[:2],0.])
            orientation = model_anchor.T @ task_rotation @ rotation(reference['body_quat_w'][frame,ref_anchor])
            rebuilt_goal.append(np.r_[canonical[frame],qd,position,orientation[:,:2].flatten()])
        goal_error = float(np.max(abs(np.array(rebuilt_goal)-goal)))
        goal_errors.append(goal_error)
        world_transform = rotation(source['world_alignment_rotation']) @ task_rotation
        effectors = [(body_names.index(n), bodies.index(n)) for n in
                     ['left_ankle_roll_link', 'right_ankle_roll_link', 'left_wrist_yaw_link', 'right_wrist_yaw_link']]
        rebuilt = feedback(actual, rotation(source['actual_pelvis_quaternion']), reference,
                           frame_indices, world_transform, source['world_alignment_translation'], effectors)
        observed = np.array(record['inputs']['ref_feedback']['values'])
        error = float(np.max(np.abs(rebuilt-observed)))
        errors.append(error)
        rows.append({'sequence':record['trace']['target_sequence'], 'task':task,
                     'command_frame':command_frame, 'feedback_frames':frame_indices.tolist(), 'feedback_max_error':error, 'goal_max_error':goal_error})
        if initial is None:
            reference_velocity = reference['joint_vel'][command_frame, order]
            actual_velocity = np.array(target['observation']['qd'])
            initial = {'command_frame':command_frame, 'declared_start_frame':window['start_frame'],
                       'selected_reference_joint_velocity':dict(zip(native_names, reference_velocity.tolist())),
                       'actual_joint_velocity':dict(zip(native_names, actual_velocity.tolist())),
                       'reference_horizon_left_hip_rad':goal[:, 0].tolist(),
                       'per_joint_reference_error_rad':dict(zip(native_names, (reference['joint_pos'][command_frame, order]-target['observation']['q']).tolist()))}
            first_context = (actual, source, reference, command_frame, task_rotation, world_transform, effectors)
    assert max(errors) < 2e-5, max(errors)
    assert max(goal_errors) < 2e-5, max(goal_errors)
    report = {'schema':'mimic-start-audit/v1', 'samples':len(rows), 'feedback_max_error':max(errors),
              'goal_max_error':max(goal_errors),
              'method':'NPZ world targets + independent matrix FK and rotation math', 'initial':initial,
              'rows':rows, 'robot_io':False, 'smoothing_added':False,
              'source_ref_feedback_sha256':hashlib.sha256((args.package/'model/source-reference/model/ref_feedback.py').read_bytes()).hexdigest()}
    if args.ablate:
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        session = ort.InferenceSession(str(args.package/'model/q1/motion.onnx'), options, providers=['CPUExecutionProvider'])
        first = inference[0]
        feed = {n:np.array(first['inputs'][n]['values'], dtype=np.float32).reshape(1, -1)
                for n in ['obs_history', 'goal_motion', 'ref_feedback']}
        actual, source, reference, command, task_rotation, transform, effectors = first_context
        variants = {'recorded':{n:v.copy() for n,v in feed.items()}}
        velocity_only = {n:v.copy() for n,v in feed.items()}
        velocity_only['goal_motion'].reshape(10,67)[:,29:58] = 0
        variants['reference_velocity_zero_only_inconsistent_ablation'] = velocity_only
        static = {n:v.copy() for n,v in feed.items()}
        static_goal = np.repeat(feed['goal_motion'].reshape(10,67)[:1], 10, axis=0)
        static_goal[:,29:58] = 0
        static['goal_motion'] = static_goal.reshape(1,670)
        static['ref_feedback'] = feedback(actual, rotation(source['actual_pelvis_quaternion']), reference,
                                        [command]*4, transform, source['world_alignment_translation'], effectors).astype(np.float32).reshape(1,160)
        variants['static_reference_at_selected_pose'] = static
        # A diagnostic hold at the measured joint pose. The reference pelvis
        # height remains the supplied trajectory height (not odometry's arbitrary
        # origin). This is a hypothetical reference, never an execution fallback.
        measured_hold = {n:v.copy() for n,v in variants['recorded'].items()}
        q = np.asarray(prepared[0]['observation']['q'])
        canonical = np.zeros(29)
        canonical[present] = q[perm[present]]
        model_root = rotation(source['model_pelvis_quaternion'])
        reference_root = np.asarray(reference['body_pos_w'][command-1, 0])
        pose = actual_fk(geometry, q, reference_root, model_root)
        anchor_position = yaw_matrix(model_root).T @ (pose[bodies.index('torso_link')][0]-np.r_[reference_root[:2],0.])
        goal = np.r_[canonical, np.zeros(29), anchor_position, np.eye(3)[:,:2].flatten()]
        measured_hold['goal_motion'] = np.tile(goal, 10).astype(np.float32).reshape(1,670)
        measured_hold['ref_feedback'] = np.r_[np.tile(np.r_[np.zeros(3),np.eye(3)[:,:2].flatten()],16),np.ones(16)].astype(np.float32).reshape(1,160)
        variants['hypothetical_hold_at_measured_pose'] = measured_hold
        # Initialize the complete observation at the supplied current physics
        # reference, including joint and angular velocity; keep goal clock intact.
        aligned = {n:v.copy() for n,v in variants['recorded'].items()}
        physical = command-1
        names = reference['joint_names'].astype(str).tolist()
        order = [names.index(n) for n in native_names]
        root_body = reference['body_names'].astype(str).tolist().index('pelvis')
        root_rotation = transform @ rotation(reference['body_quat_w'][physical,root_body])
        root_position = transform @ reference['body_pos_w'][physical,root_body]+source['world_alignment_translation']
        matched_q = reference['joint_pos'][physical,order]
        matched_poses = actual_fk(geometry,matched_q,root_position,root_rotation)
        canon_q,canon_qd = np.zeros(29),np.zeros(29)
        canon_q[present]=matched_q[perm[present]]
        canon_qd[present]=reference['joint_vel'][physical,np.array(order)[perm[present]]]
        model_root = rotation(source['world_alignment_rotation']).T @ root_rotation
        gyro = rotation(reference['body_quat_w'][physical,root_body]).T @ reference['body_ang_vel_w'][physical,root_body]
        observation = np.r_[canon_q-metadata['default_canonical_joint_pos'],canon_qd,gyro,model_root.T@np.array([0.,0.,-1.]),np.zeros(29)]
        aligned['obs_history']=np.tile(observation,10).astype(np.float32).reshape(1,930)
        aligned_goal=aligned['goal_motion'].reshape(10,67)
        model_anchor=rotation(source['world_alignment_rotation']).T@matched_poses[bodies.index('torso_link')][1]
        reference_anchor=reference['body_names'].astype(str).tolist().index('torso_link')
        for k in range(10):
            aligned_goal[k,61:67]=(model_anchor.T@task_rotation@rotation(reference['body_quat_w'][command+k,reference_anchor]))[:,:2].flatten()
        aligned['ref_feedback']=feedback(matched_poses,root_rotation,reference,[physical+k for k in range(4)],transform,source['world_alignment_translation'],effectors).astype(np.float32).reshape(1,160)
        variants['hypothetical_full_state_at_reference_physics_frame']=aligned
        cases = {}
        for name, values in variants.items():
            action = session.run(None, values)[0].reshape(-1)
            native = np.array(metadata['native_control']['default_joint_pos'])
            for c in np.flatnonzero(present):
                n = perm[c]
                native[n] += metadata['native_mapping']['sign'][c]*metadata['native_control']['action_scale'][n]*action[c]
            current_q = matched_q if name == 'hypothetical_full_state_at_reference_physics_frame' else q
            current_qd = reference['joint_vel'][physical,order] if name == 'hypothetical_full_state_at_reference_physics_frame' else np.asarray(prepared[0]['observation']['qd'])
            nominal_pd = np.asarray(metadata['native_control']['kp'])*(native-current_q)-np.asarray(metadata['native_control']['kd'])*current_qd
            cases[name] = {'action':action.tolist(), 'native_target':dict(zip(native_names,native.tolist())),
                           'input_native_q':dict(zip(native_names,current_q.tolist())),
                           'position_pd_estimate_nm':dict(zip(native_names,nominal_pd.tolist()))}
        report['counterfactuals'] = cases
        report['counterfactuals_are_not_closed_loop_validation'] = True
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({'samples':len(rows), 'feedback_max_error':max(errors), 'initial':initial,
                      'counterfactual_hip_targets':{k:v['native_target']['left_hip_pitch_joint'] for k,v in report.get('counterfactuals',{}).items()}}))


if __name__ == '__main__':
    main()

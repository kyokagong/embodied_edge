#!/usr/bin/env python3
"""Local CPU operator profile using a recorded NPZ; no robot/network access."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--threads', type=int, default=2, choices=[1, 2, 4])
    parser.add_argument('--runs', type=int, default=100)
    args = parser.parse_args()
    if args.runs <= 0:
        parser.error('--runs must be positive')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    options = ort.SessionOptions()
    options.intra_op_num_threads = args.threads
    options.inter_op_num_threads = 1
    options.add_session_config_entry('session.intra_op.allow_spinning', '0')
    options.add_session_config_entry('session.inter_op.allow_spinning', '0')
    options.enable_profiling = True
    options.profile_file_prefix = str(args.output.with_suffix('.trace'))
    session = ort.InferenceSession(str(args.model), options, providers=['CPUExecutionProvider'])
    recorded = np.load(args.inputs)
    names = [item.name for item in session.get_inputs()]
    samples = recorded[names[0]].shape[0]
    for index in range(args.runs):
        feed = {name:recorded[name][index % samples:index % samples+1] for name in names}
        session.run(None, feed)
    trace = Path(session.end_profiling())
    events = json.loads(trace.read_text())
    ops = defaultdict(lambda: {'calls':0, 'duration_us':0})
    nodes = defaultdict(lambda: {'calls':0, 'duration_us':0})
    for event in events:
        if event.get('cat') != 'Node' or not event.get('name', '').endswith('_kernel_time'):
            continue
        detail = event.get('args', {})
        op = detail.get('op_name', 'unknown')
        for row in [ops[op], nodes[event['name']]]:
            row['calls'] += 1
            row['duration_us'] += event['dur']
        nodes[event['name']].update(op=op, provider=detail.get('provider'), input_shapes=detail.get('input_type_shape'))
    total = sum(row['duration_us'] for row in ops.values())
    for group in [ops,nodes]:
        for row in group.values():
            row['percent_operator_time'] = row['duration_us']*100/total if total else 0
            row['mean_us'] = row['duration_us']/row['calls']
    report = {'schema':'mimic-operator-profile/v1', 'provider':'CPUExecutionProvider', 'threads':args.threads,
              'runs':args.runs, 'profile_overhead_included':True, 'profile_is_not_latency_benchmark':True,
              'model_bytes':args.model.stat().st_size, 'trace':str(trace),
              'operators':dict(sorted(ops.items(),key=lambda item:item[1]['duration_us'],reverse=True)),
              'top_nodes':dict(sorted(nodes.items(),key=lambda item:item[1]['duration_us'],reverse=True)[:15]),
              'robot_io':False}
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'operators':report['operators'],'report':str(args.output)}))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Verify split graphs against original outputs; optionally benchmark/profile CPU inference.

Uses export validation samples only. Never connects to a robot, SDK or HAL.
"""
import argparse
import json
from pathlib import Path
import platform
import sys
import time

from blinkmorph_model_tools import (
    ROLES, Source, contained, dependencies, outside, parity, session, sha,
    validate_options, validate_signature, validation_options, write_json,
)


def verified_artifacts(source, directory):
    directory = Path(directory).resolve(strict=True)
    manifest_path = directory / 'manifest.json'
    if manifest_path.stat().st_size > 65536:
        raise ValueError('Split manifest exceeds 64KiB')
    manifest = json.loads(manifest_path.read_text())
    if manifest.get('schema') != 'embodied.blinkmorph.split/v1' or set(manifest.get('models', {})) != set(ROLES):
        raise ValueError('Unsupported split manifest schema/roles')
    for key in ('source_model_sha256', 'source_metadata_sha256'):
        if manifest.get(key) != source.identity[key]:
            raise ValueError(f'Split graph does not belong to supplied original: {key}')
    if manifest.get('validation_inputs_sha256', source.identity['validation_inputs_sha256']) != source.identity['validation_inputs_sha256']:
        raise ValueError('Validation input digest mismatch')
    artifacts = {}
    for role, spec in ROLES.items():
        entry = manifest['models'][role]
        path = contained(directory, entry['file'])
        if sha(path) != entry['sha256'] or entry.get('output') != spec['output']:
            raise ValueError(f'{role}: artifact digest/output mismatch')
        artifacts[role] = path
    return manifest_path, manifest, artifacts


def benchmark(model_session, output, feeds, samples, warmup, hz):
    np, _, _ = dependencies()
    for index in range(warmup):
        model_session.run([output], feeds[index % len(feeds)])
    period = 1. / hz
    next_at = time.perf_counter()
    starts, elapsed, missed = [], [], 0
    for index in range(samples):
        delay = next_at - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        began = time.perf_counter()
        value = model_session.run([output], feeds[index % len(feeds)])[0]
        finished = time.perf_counter()
        elapsed.append((finished - began) * 1000)
        starts.append(began)
        if not np.isfinite(value).all():
            raise ValueError('Benchmark produced a non-finite output')
        next_at += period
        if finished > next_at:
            missed += 1
            next_at = finished  # no catch-up burst after an overrun
    return {'samples': samples, 'warmup': warmup, 'target_hz': hz,
            'observed_hz': (samples - 1) / (starts[-1] - starts[0]),
            'latency_ms': {'p50': float(np.percentile(elapsed, 50)),
                           'p95': float(np.percentile(elapsed, 95)),
                           'p99': float(np.percentile(elapsed, 99)), 'max': max(elapsed)},
            'over_20ms': sum(t > 20 for t in elapsed), 'missed_periods': missed,
            'raw_latency_ms': elapsed}


def profile_model(path, output, feeds, threads, prefix, samples):
    model_session = session(path, threads, prefix)
    for index in range(samples):
        model_session.run([output], feeds[index % len(feeds)])
    trace_path = Path(model_session.end_profiling())
    events = json.loads(trace_path.read_text())
    operators = {}
    for event in events:
        if event.get('cat') != 'Node' or 'dur' not in event:
            continue
        name = event.get('args', {}).get('op_name', 'unknown')
        item = operators.setdefault(name, {'op': name, 'calls': 0, 'total_us': 0.})
        item['calls'] += 1
        item['total_us'] += event['dur']
    return {'trace': trace_path.name, 'samples': samples,
            'includes_cold_start': True,
            'top_operators': sorted(operators.values(), key=lambda x: x['total_us'], reverse=True)[:20]}


def run(args):
    validate_options(args)
    np, onnx, ort = dependencies()
    source = Source(args.source)
    manifest_path, manifest, artifacts = verified_artifacts(source, args.models)
    output = outside(args.report_directory, source.root, source.bundle, args.models)
    if output.exists():
        raise ValueError('Report directory exists; use a new directory')
    output.mkdir(parents=True)
    try:
        original = session(source.model, args.threads)
        validate_signature(original)
        identity = sha(manifest_path)
        report = {'schema': 'embodied.blinkmorph.optimization-check/v1',
                  **source.identity, 'manifest_sha256': identity,
                  'hardware_command_sent': False, 'hardware_qualified': False,
                  'closed_loop_50hz_verified': False,
                  'environment': {'machine': platform.machine(), 'platform': platform.platform(),
                      'python': platform.python_version(), 'numpy': np.__version__,
                      'onnx': onnx.__version__, 'onnxruntime': ort.__version__,
                      'provider': 'CPUExecutionProvider', 'intra_threads': args.threads,
                      'inter_threads': 1, 'spinning': False},
                  'timing_scope': 'session.run with fixed export inputs; no sensor, SDK, RPC or Rust tensor/log work',
                  'original_output_selection': 'request selected output only; ORT default execution settings',
                  'models': {}}
        for role, spec in ROLES.items():
            optimized = session(artifacts[role], args.threads)
            validate_signature(optimized, role)
            result = {'sha256': manifest['models'][role]['sha256'],
                      'parity': parity(source, original, optimized, role, args.samples, args.seed, args.atol)}
            golden = list(source.feeds(role, 4, args.seed))
            names = list(spec['inputs'])
            reduced = [{name: feed[name] for name in names} for feed in golden]
            if args.benchmark_samples:
                result['original'] = benchmark(original, spec['output'], golden,
                    args.benchmark_samples, args.warmup, args.hz)
                result['optimized'] = benchmark(optimized, spec['output'], reduced,
                    args.benchmark_samples, args.warmup, args.hz)
                result['p50_speedup'] = result['original']['latency_ms']['p50'] / result['optimized']['latency_ms']['p50']
            if args.profile:
                for label, path, feeds in [('original', source.model, golden),
                                          ('optimized', artifacts[role], reduced)]:
                    result[label + '_profile'] = profile_model(path, spec['output'], feeds,
                        args.threads, output / (role + '-' + label), args.profile_samples)
            report['models'][role] = result
        source.unchanged()
        if sha(manifest_path) != identity or any(sha(path) != manifest['models'][role]['sha256']
                                               for role, path in artifacts.items()):
            raise ValueError('Split artifacts changed during validation')
        report['status'] = 'passed'
        write_json(output / 'report.json', report)
        return report
    except BaseException as error:
        write_json(output / 'failure.json', {'status': 'failed', 'error': str(error),
                                            'hardware_command_sent': False})
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--models', type=Path, required=True, help='Split directory containing manifest.json')
    parser.add_argument('--report-directory', type=Path, required=True, help='New directory outside input artifacts')
    validation_options(parser)
    parser.add_argument('--benchmark-samples', type=int, default=0, help='0 disables timing; otherwise at least 2 per graph')
    parser.add_argument('--warmup', type=int, default=20)
    parser.add_argument('--hz', type=float, default=50)
    parser.add_argument('--profile', action='store_true', help='Separate instrumented ORT pass; excludes timed benchmark')
    parser.add_argument('--profile-samples', type=int, default=20)
    args = parser.parse_args()
    import math
    if (args.benchmark_samples < 0 or args.benchmark_samples == 1 or args.warmup < 0
            or not math.isfinite(args.hz) or args.hz <= 0 or args.profile_samples < 1):
        parser.error('Require benchmark-samples=0 or >=2, warmup>=0, finite hz>0, profile-samples>=1')
    try:
        report = run(args)
    except Exception as error:
        parser.exit(2, f'check-blinkmorph-split: {error}\n')
    print(json.dumps({'status': report['status'], 'report': str(args.report_directory / 'report.json'),
                      'parity': {role: item['parity'] for role, item in report['models'].items()}},
                     ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()

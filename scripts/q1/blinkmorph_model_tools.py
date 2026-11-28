"""Shared offline BlinkMorph validation helpers. No robot, SDK or network access."""
import hashlib
import importlib
import json
from functools import lru_cache
from pathlib import Path

CONSTANTS = {
    'obs_mean': 93, 'obs_var': 93, 'goal_mean': 670, 'goal_var': 670,
    'human_mean': 2160, 'human_var': 2160, 'heading_mean': 60,
    'heading_var': 60, 'morph': 154,
}
DYNAMIC = {'obs_history': 930, 'goal_motion': 670, 'goal_human': 2160, 'human_heading': 60}
ROLES = {
    'motion': {'output': 'action_motion', 'first_linear': 5,
               'inputs': {'obs_history': 930, 'goal_motion': 670},
               'purpose': '指定参考动作、训练起身与站立保持'},
    'human_h1': {'output': 'action_human', 'first_linear': 22,
                 'inputs': {'obs_history': 930, 'goal_human': 2160, 'human_heading': 60},
                 'purpose': '双手柄、双踝Tracker与SDK估算骨盆的五点H1遥操'},
}


@lru_cache(maxsize=1)
def dependencies():
    try:
        return tuple(importlib.import_module(n) for n in ('numpy', 'onnx', 'onnxruntime'))
    except ImportError as error:
        raise ValueError('Missing model tools dependency; install scripts/q1/'
                         'requirements-blinkmorph-tools.txt in an isolated Python environment') from error


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def outside(path, *roots):
    path = Path(path).expanduser()
    if path.is_symlink():
        raise ValueError('Output must not be a symlink')
    path = path.resolve()
    for root in roots:
        root = Path(root).resolve()
        if path == root or root in path.parents:
            raise ValueError(f'Output must be outside immutable input directory: {root}')
    return path


def contained(root, name):
    relative = Path(name)
    if relative.is_absolute() or '..' in relative.parts:
        raise ValueError('Artifact path escapes split directory')
    path = (Path(root) / relative).resolve(strict=True)
    if Path(root).resolve() not in path.parents or not path.is_file():
        raise ValueError('Artifact path escapes split directory or is not a file')
    return path


def session(path, threads=2, profile_prefix=None):
    _, _, ort = dependencies()
    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    options.inter_op_num_threads = 1
    options.add_session_config_entry('session.intra_op.allow_spinning', '0')
    options.add_session_config_entry('session.inter_op.allow_spinning', '0')
    if profile_prefix is not None:
        options.enable_profiling = True
        options.profile_file_prefix = str(profile_prefix)
    return ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])


class Source:
    def __init__(self, source):
        np, _, _ = dependencies()
        self.root = Path(source).expanduser().resolve(strict=True)
        self.bundle = self.root if (self.root / 'model/q1/policy.onnx').is_file() else self.root / 'bundle'
        if self.bundle.name == 'bundle' and (self.bundle.parent / 'release.json').is_file():
            self.root = self.bundle.parent
        self.model = self.bundle / 'model/q1/policy.onnx'
        self.metadata = self.bundle / 'model/q1/q1.json'
        self.golden = self.bundle / 'validation/q1-parity-inputs.npz'
        meta = json.loads(self.metadata.read_text())
        if meta.get('robot', {}).get('robot') != 'q1':
            raise ValueError('Only the Q1 BlinkMorph export is supported')
        self.constants = {}
        for name, size in CONSTANTS.items():
            values = np.asarray(meta['inputs'][name], dtype=np.float32)
            if values.shape != (size,) or not np.isfinite(values).all():
                raise ValueError(f'Invalid Q1 metadata constant: {name}')
            self.constants[name] = values
        shapes = {n: (4, size) for n, size in DYNAMIC.items()}
        shapes.update(human_point_mask=(4, 24), human_frame_mask=(4, 10), human_heading_mask=(4,))
        self.samples = {}
        with np.load(self.golden, allow_pickle=False) as archive:
            for name, shape in shapes.items():
                values = archive[name]
                dtype = np.bool_ if name.endswith('mask') else np.float32
                if values.shape != shape or values.dtype != dtype or not np.isfinite(values).all():
                    raise ValueError(f'Invalid golden input: {name}; expected {shape}, {dtype}')
                self.samples[name] = values.copy()
        self.identity = {'source_model_sha256': sha(self.model),
                         'source_metadata_sha256': sha(self.metadata),
                         'validation_inputs_sha256': sha(self.golden)}

    def unchanged(self):
        current = [sha(p) for p in (self.model, self.metadata, self.golden)]
        if current != list(self.identity.values()):
            raise ValueError('Source files changed during validation')

    def feeds(self, role, count=260, seed=20261115):
        np, _, _ = dependencies()
        rng = np.random.default_rng(seed)
        for index in range(count):
            feed = {name: values.copy() for name, values in self.constants.items()}
            feed.update({name: values[index % 4:index % 4 + 1].copy()
                         for name, values in self.samples.items()})
            if role == 'human_h1':
                feed.update(h1_masks())
            else:
                for name in ('goal_human', 'human_heading', 'human_point_mask',
                             'human_frame_mask', 'human_heading_mask'):
                    feed[name].fill(0)
            if index >= 4:
                for name in DYNAMIC:
                    feed[name] += rng.normal(0, .2, feed[name].shape).astype(np.float32)
            yield feed


def h1_masks():
    np, _, _ = dependencies()
    return {'human_point_mask': np.array([[i in (0, 7, 8, 20, 21) for i in range(24)]], dtype=bool),
            'human_frame_mask': np.array([[i == 0 for i in range(10)]], dtype=bool),
            'human_heading_mask': np.array([True])}


def validate_signature(model_session, role=None):
    specs = ROLES[role]['inputs'] if role else {**DYNAMIC, **CONSTANTS,
        'human_point_mask': 24, 'human_frame_mask': 10, 'human_heading_mask': 1}
    if {i.name for i in model_session.get_inputs()} != set(specs):
        raise ValueError(f'Unsupported BlinkMorph input signature: {role or "original"}')
    for item in model_session.get_inputs():
        shape = [specs[item.name]] if item.name in CONSTANTS or item.name == 'human_heading_mask' else [1, specs[item.name]]
        expected_type = 'tensor(bool)' if item.name.endswith('mask') else 'tensor(float)'
        actual = list(item.shape)
        if actual and item.name not in CONSTANTS and (actual[0] is None or isinstance(actual[0], str)):
            actual[0] = 1
        if actual != shape or item.type != expected_type:
            raise ValueError(f'Unsupported input shape/type: {item.name}: {item.shape}, {item.type}')
    outputs = {o.name: o for o in model_session.get_outputs()}
    names = [ROLES[role]['output']] if role else [r['output'] for r in ROLES.values()]
    if set(outputs) != set(names):
        raise ValueError('Unexpected BlinkMorph outputs')
    for name in names:
        shape = outputs[name].shape
        if (outputs[name].type != 'tensor(float)' or len(shape) != 2 or shape[1] != 29
                or shape[0] not in (1, None) and not isinstance(shape[0], str)):
            raise ValueError(f'Unexpected output shape: {name}: {shape}')


def parity(source, original, optimized, role, count=260, seed=20261115, atol=1e-4):
    np, _, _ = dependencies()
    maximum = 0.
    names = [i.name for i in optimized.get_inputs()]
    for index, feed in enumerate(source.feeds(role, count, seed)):
        output = ROLES[role]['output']
        expected = original.run([output], feed)[0]
        actual = optimized.run([output], {name: feed[name] for name in names})[0]
        if expected.shape != (1, 29) or actual.shape != (1, 29) or not (
                np.isfinite(expected).all() and np.isfinite(actual).all()):
            raise ValueError(f'{role}: invalid original or optimized output at sample {index}')
        error = float(np.max(np.abs(expected - actual)))
        maximum = max(maximum, error)
        if error > atol:
            raise ValueError(f'{role}: parity failed at sample {index}: max_abs_error={error} > {atol}')
    return {'samples': count, 'seed': seed, 'golden_samples': 4, 'random_noise_std': .2,
            'max_abs_error': maximum, 'atol': atol, 'passed': True}


def validation_options(parser):
    parser.add_argument('--samples', type=int, default=260, help='Parity cases per model, at least 4 (default: 260)')
    parser.add_argument('--seed', type=int, default=20261115)
    parser.add_argument('--atol', type=float, default=1e-4, help='Absolute error limit, no greater than 1e-4')
    parser.add_argument('--threads', type=int, choices=(1, 2, 3, 4), default=2)


def validate_options(args):
    import math
    if args.samples < 4 or args.seed < 0 or not math.isfinite(args.atol) or not 0 <= args.atol <= 1e-4:
        raise ValueError('Require samples >= 4, seed >= 0 and finite 0 <= atol <= 1e-4')

"""Offline model-tool regressions. No device/network access or SDK writes."""
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts/q1'))
import blinkmorph_model_tools as common


def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'scripts/q1' / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


exporter = load('blinkmorph_export', 'export-blinkmorph-split.py')
checker = load('blinkmorph_check', 'check-blinkmorph-split.py')
try:
    np, onnx, ort = common.dependencies()
    HAS_MODELS = True
except ValueError:
    HAS_MODELS = False


class ToolBoundaries(unittest.TestCase):
    def test_cli_help_does_not_require_models_or_a_device(self):
        for script in ('export-blinkmorph-split.py', 'check-blinkmorph-split.py'):
            result = subprocess.run([sys.executable, str(ROOT / 'scripts/q1' / script), '--help'],
                                    capture_output=True, text=True, check=True)
            self.assertIn('--source', result.stdout)

    def test_output_cannot_replace_inputs_or_follow_symlinks(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            source = root / 'source'
            source.mkdir()
            for path in (source, source / 'result'):
                with self.assertRaisesRegex(ValueError, 'outside'):
                    common.outside(path, source)
            alias = root / 'alias'
            alias.symlink_to(root / 'not-yet-created')
            with self.assertRaisesRegex(ValueError, 'symlink'):
                common.outside(alias, source)

    def test_manifest_rejects_wrong_source_digest_and_escape_paths(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            identities = {'source_model_sha256': 'source', 'source_metadata_sha256': 'metadata',
                          'validation_inputs_sha256': 'inputs'}
            manifest = {'schema': 'embodied.blinkmorph.split/v1', **identities, 'models': {}}
            for role, spec in common.ROLES.items():
                p = root / (role + '.onnx')
                p.write_bytes(b'placeholder graph for digest checks only')
                manifest['models'][role] = {'file': p.name, 'sha256': common.sha(p), 'output': spec['output']}
            path = root / 'manifest.json'
            common.write_json(path, manifest)
            checker.verified_artifacts(SimpleNamespace(identity=identities), root)
            manifest['models']['motion']['sha256'] = '0' * 64
            common.write_json(path, manifest)
            with self.assertRaisesRegex(ValueError, 'digest'):
                checker.verified_artifacts(SimpleNamespace(identity=identities), root)
            manifest['source_model_sha256'] = 'wrong'
            common.write_json(path, manifest)
            with self.assertRaisesRegex(ValueError, 'supplied original'):
                checker.verified_artifacts(SimpleNamespace(identity=identities), root)
            with self.assertRaisesRegex(ValueError, 'escapes'):
                common.contained(root, '../outside.onnx')

    def test_invalid_validation_settings_are_rejected(self):
        for samples, seed, atol in ((3, 0, 1e-4), (4, -1, 1e-4), (4, 0, float('nan')), (4, 0, .1)):
            with self.assertRaises(ValueError):
                common.validate_options(argparse.Namespace(samples=samples, seed=seed, atol=atol))

    def test_source_signature_accepts_symbolic_heading_mask_batch(self):
        inputs = []
        for name, size in {**common.DYNAMIC, **common.CONSTANTS,
                           'human_point_mask': 24, 'human_frame_mask': 10, 'human_heading_mask': 1}.items():
            shape = [size] if name in common.CONSTANTS else ['batch', size]
            if name == 'human_heading_mask':
                shape = ['batch']
            inputs.append(SimpleNamespace(name=name, shape=shape,
                type='tensor(bool)' if name.endswith('mask') else 'tensor(float)'))
        fake = SimpleNamespace(get_inputs=lambda: inputs, get_outputs=lambda: [
            SimpleNamespace(name='action_motion', shape=['batch', 29], type='tensor(float)'),
            SimpleNamespace(name='action_human', shape=['batch', 29], type='tensor(float)')])
        common.validate_signature(fake)
        inputs[0].shape = ['batch', 931]
        with self.assertRaisesRegex(ValueError, 'shape/type'):
            common.validate_signature(fake)


@unittest.skipUnless(HAS_MODELS, 'install scripts/q1/requirements-blinkmorph-tools.txt')
class NumericalFailures(unittest.TestCase):
    def test_nan_in_either_reference_or_result_and_wrong_outputs_fail_parity(self):
        source = SimpleNamespace(feeds=lambda role, count, seed: ({'x': np.zeros((1, 1))} for _ in range(count)))
        class Session:
            def __init__(self, value): self.value = value
            def get_inputs(self): return [SimpleNamespace(name='x')]
            def run(self, outputs, feed): return [np.full((1, 29), self.value)]
        for expected, actual in ((float('nan'), 0.), (0., float('nan')), (0., .1)):
            with self.assertRaisesRegex(ValueError, 'invalid|parity failed'):
                common.parity(source, Session(expected), Session(actual), 'motion', 4)

    def test_unknown_architecture_fails_without_mutating_original(self):
        graph = onnx.helper.make_graph([
            onnx.helper.make_node('Identity', ['x'], ['action_motion'])], 'unsupported',
            [onnx.helper.make_tensor_value_info('x', onnx.TensorProto.FLOAT, [1, 29])],
            [onnx.helper.make_tensor_value_info('action_motion', onnx.TensorProto.FLOAT, [1, 29])])
        model = onnx.helper.make_model(graph)
        before = model.SerializeToString()
        with self.assertRaisesRegex(ValueError, 'Unsupported BlinkMorph decoder'):
            exporter.optimize(model, {'morph': np.zeros(154, dtype=np.float32)}, 'motion')
        self.assertEqual(model.SerializeToString(), before)

    def test_nonstandard_gemm_layout_is_rejected(self):
        bad = onnx.helper.make_node('Gemm', ['x', 'w', 'b'], ['y'], transB=0)
        with self.assertRaisesRegex(ValueError, 'Gemm layout'):
            exporter.gemm(bad)


if __name__ == '__main__':
    unittest.main()

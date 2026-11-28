import hashlib
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1] / 'deploy/q1/onboard/manage.py'
spec = importlib.util.spec_from_file_location('onboard', MODULE)
onboard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(onboard)


class OnboardLauncherTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def private(self, name, value):
        p = self.root / name
        p.write_text(json.dumps(value))
        p.chmod(0o600)
        return p

    def package(self, name):
        p = self.root / name
        p.mkdir()
        (p / 'run').write_text('fixture only')
        manifest = hashlib.sha256(b'fixture only').hexdigest() + '  run\n'
        (p / 'SHA256SUMS').write_text(manifest)
        destination = self.root / hashlib.sha256(manifest.encode()).hexdigest()
        # Distinct package contents for SDK and console fixtures.
        if destination.exists():
            (p / 'run').write_text(name)
            (p / 'SHA256SUMS').write_text(hashlib.sha256(name.encode()).hexdigest()+'  run\n')
            destination = self.root / onboard.digest(p / 'SHA256SUMS')
        p.rename(destination)
        return destination

    def fixture(self):
        release, sdk = self.package('console'), self.package('sdk')
        policy = self.private('policy.json', {'schema':'embodied.policy.runner/v1','engine':'onnx','model_contract':'blinkmorph-v1','policy':{'package':str(release/'model'),
            'runtime':'127.0.0.1:9733','environment':'hardware',
            'key_file':'/private/runtime.key','principal':'policy','pico_state':'127.0.0.1:8773'}})
        entry = self.private('sdk.json', {'source':{},'write':None})
        c = {'schema':onboard.SCHEMA,'release':str(release),'sdk_release':str(sdk),
             'policy_config':str(policy),'policy_config_sha256':onboard.digest(policy),
             'sdk_config':str(entry),'sdk_config_sha256':onboard.digest(entry),
             'publisher_enabled':False,'listen':'192.168.54.41:8772',
             'policy_socket':str(self.root/'policy.sock'),
             'telemetry_file':str(self.root/'telemetry.json'),'sdk_journal':str(self.root/'sdk-flight')}
        return self.private('active.json', c), c

    def test_compact_contract_uses_same_services_and_rejects_unknown_contract(self):
        active,c=self.fixture()
        config=Path(c['policy_config']);runner=json.loads(config.read_text())
        for contract,valid in [('mimic-compact-ref-feedback/v1',True),('arbitrary-onnx',False)]:
            runner['model_contract']=contract;config.write_text(json.dumps(runner));c['policy_config_sha256']=onboard.digest(config);active.write_text(json.dumps(c))
            if valid:
                self.assertEqual(onboard.command(active,'policy')[1],'policy-runner')
                self.assertIn('--readonly-bind',onboard.command(active,'sdk'))
            else:
                with self.assertRaisesRegex(ValueError,'unsupported policy runner contract'):onboard.command(active,'policy')

    def test_private_odometry_config_is_pinned_without_changing_sdk_writer_arguments(self):
        active,c=self.fixture();config=self.private('odometry.json',{'state_dir':str(self.root/'odometry')})
        c.update(odometry_config=str(config),odometry_config_sha256=onboard.digest(config));active.write_text(json.dumps(c))
        argv=onboard.command(active,'odometry')
        self.assertEqual(argv[1],'q1-odometry');self.assertIn(str(config),argv)
        self.assertIn('--readonly-bind',onboard.command(active,'sdk'))
        config.write_text('{}')
        with self.assertRaisesRegex(ValueError,'odometry configuration digest mismatch'):onboard.command(active,'odometry')

    def test_sensor_service_cannot_implicitly_enable_publisher(self):
        active, c = self.fixture()
        argv = onboard.command(active, 'sdk')
        self.assertIn('--readonly-bind', argv)
        self.assertNotIn('--enable-publisher', argv)
        c['publisher_enabled'] = True
        active.write_text(json.dumps(c))
        with self.assertRaisesRegex(ValueError,'publisher configuration mismatch'):
            onboard.command(active, 'sdk')

    def test_mutated_release_and_configuration_rejected(self):
        active,c=self.fixture()
        self.assertEqual(onboard.command(active,'console')[0],str(Path(c['release'])/'run'))
        Path(c['policy_config']).write_text('{}')
        with self.assertRaisesRegex(ValueError,'configuration digest mismatch'):
            onboard.command(active,'console')
        Path(c['release'],'run').write_text('changed')
        with self.assertRaisesRegex(ValueError,'package file changed'):
            onboard.command(active,'console')

    def test_independent_services_select_generic_programs_and_socket(self):
        active,c=self.fixture()
        core=onboard.command(active,'console');policy=onboard.command(active,'policy')
        self.assertEqual(core[1],'control-core')
        self.assertEqual(policy[1],'policy-runner')
        self.assertIn(c['policy_socket'],core)
        self.assertIn(c['policy_socket'],policy)
        self.assertNotIn('--config',core)
        self.assertNotIn('blinkmorph-console',str(core)+str(policy))

    def test_persistent_model_copy_is_bound_to_sealed_distribution(self):
        active,c=self.fixture();stage=self.root/'external-model-release';stage.mkdir()
        (stage/'run').write_text('fixture');(stage/'model').mkdir();(stage/'model/release.json').write_text('model bytes')
        manifest=''.join(onboard.digest(stage/name)+'  '+name+'\n' for name in ['run','model/release.json'])
        (stage/'SHA256SUMS').write_text(manifest);release=self.root/hashlib.sha256(manifest.encode()).hexdigest();stage.rename(release)
        external=self.root/'persistent-model';external.mkdir();(external/'release.json').write_text('model bytes')
        c.update(release=str(release),model_package=str(external))
        policy=json.loads(Path(c['policy_config']).read_text());policy['policy']['package']=str(external)
        Path(c['policy_config']).write_text(json.dumps(policy));c['policy_config_sha256']=onboard.digest(Path(c['policy_config']))
        active.write_text(json.dumps(c));self.assertIn('policy-runner',onboard.command(active,'policy'))
        (external/'release.json').write_text('tampered')
        with self.assertRaisesRegex(ValueError,'persistent model resource changed'):onboard.command(active,'policy')

    def test_observational_trial_template_is_pinned_and_never_enables_sdk(self):
        active,c=self.fixture()
        trial=self.private('supervised-neutral-template.json',{'prepared':True})
        c.update(trial_profile_file=str(trial),trial_profile_sha256=onboard.digest(trial))
        active.write_text(json.dumps(c))
        self.assertIn('--trial-profile-file',onboard.command(active,'console'))
        self.assertNotIn('--enable-publisher',onboard.command(active,'sdk'))
        trial.write_text('{}')
        with self.assertRaisesRegex(ValueError,'trial template digest mismatch'):
            onboard.command(active,'console')

    @unittest.skipUnless(os.geteuid()==0, 'requires root-owned fixture')
    def test_only_sdk_configuration_can_be_root_readable(self):
        active,c=self.fixture()
        sdk=Path(c['sdk_config']);sdk.chmod(0o644)
        self.assertIn('--readonly-bind',onboard.command(active,'sdk'))
        policy=Path(c['policy_config']);policy.chmod(0o644)
        with self.assertRaisesRegex(ValueError,'private bounded'):
            onboard.command(active,'sdk')

    def test_symlink_public_config_and_unlisted_files_rejected(self):
        active,c=self.fixture()
        link=self.root/'link';link.symlink_to(active)
        with self.assertRaisesRegex(ValueError,'symlink'):
            onboard.command(link,'sdk')
        active.chmod(0o644)
        with self.assertRaisesRegex(ValueError,'private bounded'):
            onboard.command(active,'sdk')
        active.chmod(0o600)
        Path(c['release'],'extra').write_text('unexpected')
        with self.assertRaisesRegex(ValueError,'inventory'):
            onboard.command(active,'sdk')


if __name__ == '__main__':
    unittest.main()

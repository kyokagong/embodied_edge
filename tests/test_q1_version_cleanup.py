"""Disposable local directories only; no robot/network access."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('cleanup',ROOT/'deploy/q1/onboard/cleanup.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)


class VersionCleanupTests(unittest.TestCase):
    def fixture(self, root):
        roots=tuple(root/n for n in ['releases','sdk','models'])
        for path in roots:path.mkdir()
        def package(parent, model_id):
            folder=parent/'incoming';folder.mkdir()
            (folder/'model').mkdir()
            (folder/'model/release.json').write_text(json.dumps({'release_id':model_id}))
            (folder/'bin').mkdir();(folder/'bin/program').write_text(model_id)
            manifest=''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.relative_to(folder).as_posix()+'\n' for p in sorted(folder.rglob('*')) if p.is_file())
            (folder/'SHA256SUMS').write_text(manifest)
            dest=parent/hashlib.sha256(manifest.encode()).hexdigest();folder.rename(dest)
            return dest
        old=package(roots[0],'old');new=package(roots[0],'new')
        old_sdk=package(roots[1],'old-sdk');new_sdk=package(roots[1],'new-sdk')
        for name in ['old','new']:
            (roots[2]/name).mkdir();(roots[2]/name/'release.json').write_text(json.dumps({'release_id':name}))
        active=root/'active.json';active.write_text(json.dumps({'release':str(new),'sdk_release':str(new_sdk),'model_package':str(roots[2]/'new')}))
        return roots,active,old,old_sdk

    def test_only_active_versions_remain_and_nonversion_data_is_preserved(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);roots,active,old,old_sdk=self.fixture(root)
            (root/'logs').mkdir();(root/'logs/evidence').write_text('keep')
            result=mod.cleanup(active,roots,references=set(),legacy_roots=())
            self.assertEqual(len(result['removed']),3)
            self.assertFalse(old.exists());self.assertFalse(old_sdk.exists())
            self.assertEqual([len(list(p.iterdir())) for p in roots],[1,1,1])
            self.assertEqual((root/'logs/evidence').read_text(),'keep')
            self.assertEqual(mod.cleanup(active,roots,references=set(),legacy_roots=())['removed'],[])

    def test_running_old_library_is_never_deleted(self):
        with tempfile.TemporaryDirectory() as d:
            roots,active,old,_=self.fixture(Path(d))
            result=mod.cleanup(active,roots,references={str(old/'bin/program')},legacy_roots=())
            self.assertTrue(old.exists());self.assertIn(str(old),result['retained_in_use'])

    def test_symlinks_and_unknown_files_abort_before_any_deletion(self):
        for symlink in [False,True]:
            with self.subTest(symlink=symlink),tempfile.TemporaryDirectory() as d:
                roots,active,old,old_sdk=self.fixture(Path(d))
                if symlink:(old/'alias').symlink_to('/tmp')
                else:(old/'unknown').write_text('keep')
                with self.assertRaises(ValueError):mod.cleanup(active,roots,references=set(),legacy_roots=())
                self.assertTrue(old.exists());self.assertTrue(old_sdk.exists())

    def test_config_reference_to_previous_release_is_preserved(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);roots,active,old,_=self.fixture(root)
            policy=root/'policy.json';policy.write_text(json.dumps({'split_models':{'manifest':str(old/'model/release.json')}}))
            c=json.loads(active.read_text());c['policy_config']=str(policy);active.write_text(json.dumps(c))
            result=mod.cleanup(active,roots,references=set(),legacy_roots=())
            self.assertTrue(old.exists());self.assertIn(str(old),result['retained_in_use'])

    def test_migrated_legacy_packages_are_also_removed(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);roots,active,old,_=self.fixture(root)
            legacy=root/'old-home';legacy.mkdir()
            old.rename(legacy/old.name)
            result=mod.cleanup(active,roots,references=set(),legacy_roots=(legacy,))
            self.assertEqual(list(legacy.iterdir()),[])
            self.assertIn(str(legacy/old.name),result['removed'])

    def test_generated_bytecode_for_a_manifest_owned_tool_is_allowed(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);roots,active,old,_=self.fixture(root)
            tools=old/'tools';tools.mkdir();(tools/'manage.py').write_text('# original tool')
            manifest=(old/'SHA256SUMS').read_text()+hashlib.sha256((tools/'manage.py').read_bytes()).hexdigest()+'  tools/manage.py\n'
            (old/'SHA256SUMS').write_text(manifest)
            renamed=old.with_name(hashlib.sha256(manifest.encode()).hexdigest());old.rename(renamed);old=renamed
            cache=old/'tools/__pycache__';cache.mkdir();(cache/'manage.cpython-310.pyc').write_bytes(b'generated')
            result=mod.cleanup(active,roots,references=set(),legacy_roots=())
            self.assertFalse(old.exists());self.assertIn(str(old),result['removed'])

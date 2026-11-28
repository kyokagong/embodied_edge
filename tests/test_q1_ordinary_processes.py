"""Real local disposable child processes; never touches ROS/SDK/system services."""
import importlib.util
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import contextlib
import io
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('ordinary_processes',ROOT/'deploy/q1/onboard/processes.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
install_spec=importlib.util.spec_from_file_location('ordinary_install',ROOT/'deploy/q1/onboard/install.py')
installer=importlib.util.module_from_spec(install_spec);install_spec.loader.exec_module(installer)

class OrdinaryProcessesTests(unittest.TestCase):
    def test_individual_policy_start_requires_sdk_without_signalling_others(self):
        with tempfile.TemporaryDirectory() as folder:
            manager=self.fixture(Path(folder))
            with patch.object(manager,'stop_role',side_effect=AssertionError('must not signal')):
                with self.assertRaisesRegex(ValueError,'start SDK before policy'):
                    manager.start(['policy'])

    def test_poll_lock_contention_waits_then_completes_status(self):
        with tempfile.TemporaryDirectory() as folder:
            manager=self.fixture(Path(folder))
            with open(manager.state/'manager.lock','w') as held:
                mod.fcntl.flock(held,mod.fcntl.LOCK_EX)
                timer=threading.Timer(.15,lambda:mod.fcntl.flock(held,mod.fcntl.LOCK_UN));timer.start()
                started=time.monotonic()
                try:
                    with patch.object(sys,'argv',['processes.py','--active',str(manager.path),'status']), contextlib.redirect_stdout(io.StringIO()) as output:
                        with self.assertRaises(SystemExit) as result:mod.main()
                    self.assertEqual(result.exception.code,3)
                    self.assertFalse(json.loads(output.getvalue())['all_running'])
                    self.assertGreaterEqual(time.monotonic()-started,.1)
                finally:timer.join()

    def test_socket_ancestors_are_private_without_changing_home_permissions(self):
        path=installer.policy_socket_path()
        self.assertEqual(path,Path('/home/user/embodied_edge/run/policy.sock'))
        with tempfile.TemporaryDirectory() as directory:
            private=Path(directory)/'embodied_edge'/'run';mod.private_directory(private)
            self.assertEqual(private.stat().st_mode & 0o777,0o700)
            private.chmod(0o775)
            with self.assertRaisesRegex(ValueError,'0700'):mod.private_directory(private)

    def test_only_sensor_bootstrap_can_recover_unattached_backend(self):
        unavailable={'phase':'unavailable','connected':False,'task':None,'metrics':{'published':0}}
        self.assertTrue(installer.upgrade_is_idle({'publisher_enabled':False},unavailable))
        self.assertFalse(installer.upgrade_is_idle({'publisher_enabled':True},unavailable))
        self.assertFalse(installer.upgrade_is_idle({'publisher_enabled':False},dict(unavailable,task='active')))
        self.assertTrue(installer.upgrade_is_idle({'publisher_enabled':True},dict(unavailable,phase='fault',connected=True)))
        self.assertTrue(installer.upgrade_is_idle({'publisher_enabled':True},dict(unavailable,phase='fault',metrics={'published':1})))

    def test_faulted_session_allows_upgrade_while_active_motion_remains_blocked(self):
        active={'publisher_enabled':True}
        fault={'phase':'fault','connected':True,'task':'human_h1_hold','metrics':{'published':1196},'runtime_diagnostics':{'runtime_state':'fault'}}
        self.assertTrue(installer.upgrade_is_idle(active,fault))
        for phase in ['running','starting','stopping']:
            self.assertFalse(installer.upgrade_is_idle(active,dict(fault,phase=phase)))

    def test_startup_import_does_not_modify_sealed_package_inventory(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'staging';tools=root/'tools';tools.mkdir(parents=True)
            for name in ['processes.py','manage.py']:(tools/name).write_bytes((ROOT/'deploy/q1/onboard'/name).read_bytes())
            manifest=''.join(hashlib.sha256((tools/name).read_bytes()).hexdigest()+'  tools/'+name+'\n' for name in ['manage.py','processes.py'])
            (root/'SHA256SUMS').write_text(manifest);sealed=root.parent/hashlib.sha256(manifest.encode()).hexdigest();root.rename(sealed)
            subprocess.run([sys.executable,str(sealed/'tools/processes.py'),'--help'],check=True,capture_output=True)
            mod.launcher.verify_package(sealed)
            self.assertFalse((sealed/'tools/__pycache__').exists())

    def fixture(self,root):
        active=root/'active.json';state=root/'processes'
        active.write_text(json.dumps({'schema':mod.launcher.SCHEMA,'process_state_dir':str(state)}));active.chmod(0o600)
        return mod.Processes(active)

    def test_pid_identity_reuse_is_rejected_without_signalling(self):
        with tempfile.TemporaryDirectory() as folder:
            manager=self.fixture(Path(folder));child=subprocess.Popen([sys.executable,'-c','import time;time.sleep(30)'])
            try:
                record=dict(mod.process(child.pid),active_sha256=mod.launcher.digest(manager.path))
                record['start_ticks']='0';mod.put(manager.state/'sdk.json',record)
                with patch.object(mod.signal,'pidfd_send_signal',side_effect=AssertionError('must not signal')):
                    with self.assertRaisesRegex(ValueError,'identity changed'):manager.stop_role('sdk')
                self.assertIsNone(child.poll())
            finally:child.terminate();child.wait(timeout=3)

    def test_real_own_child_stops_gracefully_and_metadata_remains(self):
        with tempfile.TemporaryDirectory() as folder:
            manager=self.fixture(Path(folder));child=subprocess.Popen([sys.executable,'-c','import signal,time;signal.signal(signal.SIGINT,lambda *_:exit(0));time.sleep(30)'])
            try:
                record=dict(mod.process(child.pid),active_sha256=mod.launcher.digest(manager.path))
                mod.put(manager.state/'sdk.json',record);manager.children[child.pid]=child
                manager.stop_role('sdk');self.assertIsNotNone(child.poll());self.assertTrue((manager.state/'sdk.json').is_file())
                self.assertFalse(manager.status()['all_running'])
            finally:
                if child.poll() is None:child.terminate();child.wait(timeout=3)

    def test_new_active_configuration_cannot_silently_reuse_old_processes(self):
        with tempfile.TemporaryDirectory() as folder:
            manager=self.fixture(Path(folder));child=subprocess.Popen([sys.executable,'-c','import time;time.sleep(30)'])
            try:
                identity=mod.process(child.pid)
                for role in mod.ROLES:mod.put(manager.state/(role+'.json'),dict(identity,active_sha256='old-configuration'))
                with self.assertRaisesRegex(ValueError,'configuration changed'):manager.start()
                self.assertIsNone(child.poll())
            finally:child.terminate();child.wait(timeout=3)

    def test_normal_deployment_has_no_system_service_commands(self):
        for relative in ['scripts/q1/deploy-onboard.py','scripts/q1/sdk-session.py','deploy/q1/onboard/install.py','deploy/q1/onboard/processes.py']:
            source=(ROOT/relative).read_text()
            self.assertNotIn('systemctl',source);self.assertNotIn('/etc/systemd',source)

if __name__=='__main__':unittest.main()

"""Local-only Bumi deployment integrity and send-barrier checks. No networking."""
import ctypes
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('bumi_processes',ROOT/'deploy/bumi/processes.py')
manager=importlib.util.module_from_spec(spec)
spec.loader.exec_module(manager)

class DeploymentTests(unittest.TestCase):
    def test_manifest_rejects_changed_release_and_file(self):
        with tempfile.TemporaryDirectory() as d:
            stage=Path(d)/'stage';stage.mkdir();(stage/'binary').write_bytes(b'original')
            sums=hashlib.sha256(b'original').hexdigest()+'  binary\n'
            (stage/'SHA256SUMS').write_text(sums)
            release=stage.with_name(hashlib.sha256(sums.encode()).hexdigest());stage.rename(release)
            manager.verify(release)
            (release/'binary').write_bytes(b'changed')
            with self.assertRaisesRegex(RuntimeError,'digest mismatch'):manager.verify(release)
    def test_reused_pid_is_not_stopped(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root/'processes.json').write_text(json.dumps({'runtime':{'pid':123,'start_ticks':'10','exe':'old'}}))
            (root/'active.json').write_text(json.dumps({'release':d,'state_dir':d}))
            with patch.object(manager,'identity',return_value={'pid':123,'start_ticks':'11','exe':'other'}),patch.object(manager.os,'kill') as kill:
                manager.run(root/'active.json','stop')
                kill.assert_not_called()
    def test_start_refuses_silent_config_change_with_existing_processes(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for name in ('runtime','policy'):(root/f'{name}.json').write_text('{}')
            active=dict(release=d,state_dir=d,runtime_config=str(root/'runtime.json'),policy_config=str(root/'policy.json'))
            (root/'active.json').write_text(json.dumps(active))
            (root/'processes.json').write_text(json.dumps({n:dict(pid=123,start_ticks='10',exe='old',config_digest='previous') for n in manager.NAMES}))
            with patch.object(manager,'matches',return_value=True),patch.object(manager,'verify'):
                with self.assertRaisesRegex(RuntimeError,'configuration changed'):
                    manager.run(root/'active.json','start')
    def test_barrier_blocks_initial_mode_and_terminates_before_dds_write(self):
        with tempfile.TemporaryDirectory() as d:
            lib=Path(d)/'guard.so'
            subprocess.run(['cc','-shared','-fPIC',str(ROOT/'crates/robot-runtime/src/adapters/bumi/readonly_guard.c'),'-o',str(lib)],check=True)
            g=ctypes.CDLL(str(lib));self.assertEqual(g.bumi_guard_active(),0xB601)
            mode=getattr(g,'_ZN6noetix10DDSWrapper15publishModeDataERKN12RobotSetMode7SetModeE')
            mode(None,None);self.assertEqual(g.bumi_guard_mode_attempts(),1)
            for name,code,args in [('dds_write',88,'0,None'),('dds_write_ts',89,'0,None,0'),('dds_writecdr',90,'0,None')]:
                p=subprocess.run([sys.executable,'-c',f'import ctypes;g=ctypes.CDLL({str(lib)!r});g.{name}({args})'])
                self.assertEqual(p.returncode,code)

if __name__=='__main__':unittest.main()

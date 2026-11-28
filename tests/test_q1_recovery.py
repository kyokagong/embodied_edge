"""Local recovery orchestration fixtures only; no Q1/network/HAL operations."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock,patch
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('recovery_under_test',ROOT/'deploy/q1/onboard/recovery.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)

class RecoveryTests(unittest.TestCase):
    def fixture(self,root,writable=True):
        sdk=root/'sdk.json';sdk.write_text(json.dumps({'write':{'hardware_profile':'q1-hoisted-sdk-historical-v1'}}));sdk.chmod(0o600)
        active=root/'active.json';active.write_text(json.dumps({'schema':mod.managed.launcher.SCHEMA,'process_state_dir':str(root/'processes'),'release':'/opt/embodied_edge/releases/'+'a'*64,'sdk_release':'/opt/embodied_edge/sdk/'+'b'*64,'publisher_enabled':writable,'sdk_config':str(sdk)}));active.chmod(0o600)
        return mod.managed.Processes(active)

    def test_repeated_request_and_second_browser_share_one_detached_worker(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d));child=Mock(pid=991)
            birth={'pid':991,'start_ticks':'123','exe':'/usr/bin/python3'}
            with patch.object(mod.subprocess,'Popen',return_value=child) as spawn,patch.object(mod.managed,'process',return_value=birth):
                a=mod.schedule(manager,'request-1');b=mod.schedule(manager,'request-1');c=mod.schedule(manager,'request-2')
                self.assertTrue(a['accepted']);self.assertTrue(b['duplicate']);self.assertTrue(c['duplicate']);self.assertEqual(spawn.call_count,1)
                kwargs=spawn.call_args.kwargs;self.assertTrue(kwargs['start_new_session']);self.assertIs(kwargs['stdin'],mod.subprocess.DEVNULL)
                self.assertEqual(c['recovery']['request_id'],'request-1')
                self.assertNotIn('worker',a['recovery']);self.assertNotIn('source_release',a['recovery'])

    def test_dead_worker_is_reported_failed_not_successful(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d));_,path=mod.state_paths(manager)
            mod.managed.put(path,{'status':'running','request_id':'r','worker':{'pid':991,'start_ticks':'1','exe':'old'}})
            with patch.object(mod.managed,'process',return_value=None):self.assertEqual(mod.status(manager)['error'],'recovery_worker_exited')
            mod.managed.put(path,{'status':'succeeded','request_id':'r'})
            self.assertEqual(mod.status(manager)['status'],'succeeded')

    def test_invalid_request_cannot_inject_path_or_command(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d))
            with patch.object(mod.subprocess,'Popen',side_effect=AssertionError('must not spawn')):
                for value in ['../escape','x/y','x;shutdown','', 'x'*129]:
                    with self.subTest(value=value),self.assertRaises(ValueError):mod.schedule(manager,value)

    def test_retry_preserves_writable_intent_only_for_exact_failed_bootstrap(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d),writable=False);_,path=mod.state_paths(manager)
            old={'status':'failed','desired_writable':True,'profile':'q1-hoisted-sdk-historical-v1','fallback_active_sha256':mod.managed.launcher.digest(manager.path)};mod.managed.put(path,old)
            with patch.object(mod.subprocess,'Popen',return_value=Mock(pid=991)),patch.object(mod.managed,'process',return_value={'pid':991,'start_ticks':'1','exe':'python'}):mod.schedule(manager,'retry-1')
            self.assertTrue(mod.managed.launcher.private_json(path)['desired_writable'])
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d),writable=False);_,path=mod.state_paths(manager)
            mod.managed.put(path,dict(old,fallback_active_sha256='different-config'))
            with patch.object(mod.subprocess,'Popen',return_value=Mock(pid=991)),patch.object(mod.managed,'process',return_value={'pid':991,'start_ticks':'1','exe':'python'}):mod.schedule(manager,'retry-2')
            self.assertFalse(mod.managed.launcher.private_json(path)['desired_writable'])

    def test_recovery_stops_before_reinstall_and_waits_for_real_idle_readiness(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d));events=[];manager.stop=lambda:events.append('stop')
            state={'connected':True,'phase':'disarmed','task':None,'metrics':{'published':0,'inference_service':{'warmup_completed':True}},'blockers':[],'runtime_read_only':False,'log_status':{'healthy':True},'runtime_diagnostics':{'audit_logging':{'healthy':True}}}
            fresh=Mock(config=manager.config);fresh.status.return_value={'all_running':True,'configuration_matches':True}
            updates=[];record={'request_id':'r','desired_writable':True}
            with patch.object(mod,'installer_settings',return_value={'activate_hoisted':True}),patch.object(mod,'preserve_context',return_value=['fault']),patch.object(mod.managed,'Processes',return_value=fresh),patch.object(mod,'backend',return_value=state):
                mod.run_steps(manager,record,lambda stage,msg,**kw:updates.append((stage,kw)),lambda settings:events.append(('install',settings)))
            self.assertEqual(events[0],'stop');self.assertEqual(events[1],('install',{'activate_hoisted':True}));self.assertEqual(updates[-1][1]['status'],'succeeded')
            self.assertFalse(any('target' in str(event).lower() for event in events))
            for mutation in [{'phase':'fault'},{'task':'old'},{'metrics':{'published':1,'inference_service':{'warmup_completed':True}}},{'runtime_read_only':True},{'blockers':['invalid_sensor']},{'log_status':{'healthy':False}}]:
                with self.subTest(mutation=mutation),patch.object(mod,'installer_settings',return_value={}),patch.object(mod,'preserve_context',return_value=[]),patch.object(mod.managed,'Processes',return_value=fresh),patch.object(mod,'backend',return_value=dict(state,**mutation)):
                    with self.assertRaises(RuntimeError):mod.run_steps(manager,record,lambda *a,**k:None,lambda _:None)

    def test_sealed_recovery_import_does_not_create_bytecode(self):
        self.assertIn('sys.dont_write_bytecode=True',(ROOT/'deploy/q1/onboard/recovery.py').read_text())
        self.assertIn('recovery.py',(ROOT/'scripts/q1/build-onboard-arm64.sh').read_text())

    def test_recovery_reuses_a_preflighted_h1_session_disarmed(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d));events=[];manager.stop=lambda:events.append('stop');manager.start=lambda:events.append('start')
            state={'connected':True,'phase':'disarmed','task':None,'metrics':{'published':0,'inference_service':{'warmup_completed':True}},'blockers':[],'runtime_read_only':False,'log_status':{'healthy':True},'runtime_diagnostics':{'audit_logging':{'healthy':True},'human_h1_transition_configured':True}}
            fresh=Mock(config=manager.config);fresh.status.return_value={'all_running':True,'configuration_matches':True}
            updates=[];record={'request_id':'h1','desired_writable':True}
            with patch.object(mod,'installer_settings',return_value={'service_mode':True}),patch.object(mod,'preserve_context',return_value=[]),patch.object(mod,'h1_recovery_session',return_value=True),patch.object(mod.managed,'Processes',return_value=fresh),patch.object(mod,'backend',return_value=state):
                mod.run_steps(manager,record,lambda stage,msg,**kw:updates.append((stage,kw)),lambda _:self.fail('must reuse the original H1 session'))
            self.assertEqual(events,['stop','start'])
            self.assertTrue(updates[-1][1]['restored_h1'])
            state['runtime_diagnostics']['human_h1_transition_configured']=False
            self.assertFalse(mod.recovery_ready(fresh.status(),state,True,True,True))

    def test_failed_recovery_restores_only_missing_console(self):
        manager=Mock(path=Path('/sample/active.json'));fresh=Mock()
        with patch.object(mod.managed,'Processes',return_value=fresh):
            fresh.status.return_value={'roles':{'console':{'running':False}}}
            mod.restore_console_after_failure(manager)
            fresh.start.assert_called_once_with(['console'])
            fresh.start.reset_mock()
            fresh.status.return_value={'roles':{'console':{'running':True}}}
            mod.restore_console_after_failure(manager)
            fresh.start.assert_not_called()

    def test_another_deployment_cannot_race_a_live_recovery(self):
        import os
        spec=importlib.util.spec_from_file_location('recovery_install',ROOT/'deploy/q1/onboard/install.py');installer=importlib.util.module_from_spec(spec);spec.loader.exec_module(installer)
        with tempfile.TemporaryDirectory() as d:
            state=Path(d);(state/'recovery').mkdir();worker=mod.managed.process(os.getpid())
            (state/'recovery/current.json').write_text(json.dumps({'status':'running','request_id':'r1','worker':worker}))
            with self.assertRaisesRegex(ValueError,'recovery_in_progress'):installer.check_recovery_transaction(state)
            installer.check_recovery_transaction(state,'r1')
            worker['start_ticks']='0';(state/'recovery/current.json').write_text(json.dumps({'status':'running','request_id':'r1','worker':worker}))
            installer.check_recovery_transaction(state)

    def test_recovery_uses_normal_writable_service_even_after_readonly_deployment(self):
        with tempfile.TemporaryDirectory() as d:
            manager=self.fixture(Path(d),writable=False)
            manager.config['listen']='127.0.0.1:8772'
            record={'source_release':manager.config['release'],'source_sdk_release':manager.config['sdk_release'],
                    'source_active_sha256':'0'*64,'request_id':'reset','desired_writable':False}
            with patch.object(mod.managed.launcher,'verify_package'),patch.object(mod.managed.launcher,'digest',return_value='0'*64):
                settings=mod.installer_settings(manager,record)
            self.assertTrue(settings['activate_hoisted']);self.assertTrue(settings['service_mode'])

    def test_context_capture_never_contacts_an_external_authority(self):
        with patch.object(mod.urllib.request,'build_opener',side_effect=AssertionError('must not contact external host')):
            for authority in ['example.com:8772','127.0.0.1:8772/path','user@127.0.0.1:8772']:
                with self.subTest(authority=authority),self.assertRaises(ValueError):mod.backend({'listen':authority})

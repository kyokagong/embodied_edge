"""Fixture-only session tooling tests; never run SDK, ROS, systemd or a robot."""
import copy
import importlib.util
import json
from pathlib import Path
import tempfile
import types
from contextlib import ExitStack
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('neutral_session', ROOT / 'scripts/q1/sdk-session.py')
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
HISTORY = ROOT / 'artifacts/q1/training-alignment/2026-11-07/deployed_hardware.json'


class NeutralSessionTests(unittest.TestCase):
    def test_verified_model_metadata_can_exceed_private_configuration_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)/'model.json';p.write_text(json.dumps({'padding':'x'*100000,'robot':{'default_joint_pos':[0]*22}}));p.chmod(0o600)
            with self.assertRaisesRegex(ValueError,'bounded'):mod.read_json(p,private=True)
            self.assertEqual(len(mod.read_json(p,limit=2*1024*1024)['robot']['default_joint_pos']),22)

    def setUp(self):
        self.h = json.loads(HISTORY.read_text())
        self.now = 2_000_000_000_000_000_000

    def cache(self):
        return {'schema': 'embodied.q1.sdk-state/v1', 'robot_id': 'q1', 'connected': True,
                'received_unix_ms': self.now // 1_000_000,
                'diagnostics': {'sequence':1, 'generated_at_ns': 10_000_000_000, 'joint_received_at_ns': 9_990_000_000,
                                'imu_received_at_ns': 9_990_000_000, 'native_joint_names': mod.NAMES,
                                'joint_header': {'sequence': 0, 'stamp': {'sec': self.now // 10**9, 'nanosec': 0}},
                                'native': {'position': list(self.h['stand_trial']['home']), 'velocity': [0.] * 22,
                                           'effort': [0.] * 22, 'temperature': [40.] * 22},
                                'imu': {'stamp': {'sec': self.now // 10**9, 'nanosec': 0},
                                        'quaternion_wxyz': [1., 0., 0., 0.], 'angular_velocity': [0., 0., 0.]}}}

    def test_entry_rejects_squat_stale_and_timestamp_republication_uncertainty_stays_explicit(self):
        mod.check_pose(self.cache(), self.h, self.now)
        for mutate in [lambda c: c['diagnostics']['native']['position'].__setitem__(3, 1.7),
                       lambda c: c.__setitem__('received_unix_ms', self.now // 10**6 - 81),
                       lambda c: c['diagnostics'].__setitem__('joint_received_at_ns', 9_000_000_000),
                       lambda c: c['diagnostics']['joint_header']['stamp'].__setitem__('sec', 1)]:
            c = copy.deepcopy(self.cache()); mutate(c)
            with self.assertRaises(ValueError): mod.check_pose(c, self.h, self.now)

    def test_render_only_neutral_and_unknown_facts_false(self):
        cfg = {'policy': {'key_file': '/home/run/runtime.key', 'principal': 'policy'}}
        rendered = mod.render(self.h, Path('/var/lib/embodied-edge/session'), cfg, self.now, live=True)
        a, e = rendered['approval.json'], rendered['sdk.json']
        self.assertEqual(a['allowed_task_ids'], ['standing_neutral'])
        self.assertEqual(a['scope'], 'physical-q1-supervised-standing-trial-v1')
        self.assertEqual(a['runtime_validity_ns'], 840_000_000_000)
        self.assertLessEqual(a['evidence_expires_unix_s'] - self.now // 10**9, 900)
        self.assertFalse(a['hardware']['hardware_watchdog_verified'])
        self.assertFalse(a['hardware']['sdk_nonblocking_verified'])
        self.assertFalse(e['write']['operational_evidence']['hardware_watchdog_confirmed'])
        self.assertFalse(e['write']['damping_exit']['confirmed_for_this_hardware'])
        self.assertFalse(e['source']['imu_installation']['header_stamp_is_measurement_time'])
        self.assertEqual(e['write']['startup_task_id'], 'standing_neutral')
        self.assertEqual(e['write']['trusted_source'], None)
        for clock in ['joint_clock', 'imu_clock']:
            self.assertEqual(e['source'][clock]['source_to_unix_offset_ns'], 0)
        self.assertEqual(e['write']['approval_sha256'], mod.json_digest(a))
        self.assertNotIn('target', rendered)

    def test_explicit_hoisted_scope_inherits_actual_profile_without_neutral_gate(self):
        cfg={'policy':{'key_file':'/home/run/runtime.key','principal':'policy'}}
        r=mod.render(self.h,Path('/tmp/hoisted-contract'),cfg,self.now,fixture=True,hoisted=True)
        a=r['approval.json'];h=a['hardware'];t=h['supervised_standing_trial']
        self.assertTrue(t['hoisted_sdk']);self.assertEqual(t['max_episode_ns'],0)
        self.assertEqual(a['scope'],'physical-q1-hoisted-sdk-v1')
        self.assertEqual(h['max_effort'],self.h['stand_trial']['effort_limit'])
        self.assertEqual(h['max_velocity'],self.h['stand_trial']['measured_velocity_limit'])
        self.assertFalse(h['hardware_watchdog_verified'])
        c=self.cache();c['diagnostics']['native']['position'][3]=1.7
        mod.check_pose(c,self.h,self.now,hoisted=True)
        with self.assertRaises(ValueError):mod.check_pose(c,self.h,self.now)
        c['diagnostics']['native']['position'][3]=3.
        with self.assertRaises(ValueError):mod.check_pose(c,self.h,self.now,hoisted=True)

    def test_default_candidate_expired_and_fixture_is_labelled(self):
        cfg = {'policy': {'key_file': '/home/run/runtime.key', 'principal': 'policy'}}
        expired = mod.render(self.h, Path('/tmp/candidate'), cfg, self.now)
        self.assertLess(expired['approval.json']['evidence_expires_unix_s'], self.now // 10**9)
        fixture = mod.render(self.h, Path('/tmp/fixture'), cfg, self.now, fixture=True)
        self.assertTrue(fixture['session.json']['fixture'])
        self.assertFalse(fixture['session.json']['armed'])

    def test_missing_onsite_confirmation_rejects_before_any_read_or_write(self):
        with patch.object(mod, 'load_context', side_effect=AssertionError('must not read')), patch.object(mod, 'write_bundle', side_effect=AssertionError('must not write')):
            with self.assertRaisesRegex(ValueError, 'onsite'): mod.arm(Path('/unused'), Path('/unused'), False)

    def test_arm_squat_writes_no_candidate_or_active_and_runs_no_subprocess(self):
        c = self.cache(); c['diagnostics']['native']['position'][3] = 1.7
        with patch.object(mod, 'load_context', return_value=({'telemetry_file':'cache','process_state_dir':'/processes'}, {}, self.h)), patch.object(mod, 'read_json', return_value=c), patch.object(mod, 'check_local_ownership'), patch.object(mod, 'check_motor_module'), patch.object(mod, 'check_root_path'), patch.object(mod.time, 'time_ns', return_value=self.now), patch.object(mod.os, 'geteuid', return_value=0), patch.object(mod, 'write_bundle', side_effect=AssertionError('no writes')), patch.object(mod.subprocess, 'run', side_effect=AssertionError('no subprocess')):
            with self.assertRaisesRegex(ValueError, 'entry'): mod.arm(Path('/active'), Path('/session'), True)

    def test_process_inventory_rejects_mc_foreign_and_multiple_sdk_owners(self):
        for inventory in [[(7,['/robot/mc'])], [(1,['/bin/q1-sdk-server']), (2,['/bin/q1-sdk-server'])], [(3,['/bin/q1-rt'])]]:
            with self.assertRaises(ValueError): mod.validate_inventory(inventory, expected_sdk_pid=1)
        mod.validate_inventory([(1,['/bin/q1-sdk-server'])], expected_sdk_pid=1)

    def test_raw_sequence_zero_and_two_fresh_publication_stamps_must_advance(self):
        first=self.cache(); second=copy.deepcopy(first)
        self.assertEqual(first['diagnostics']['joint_header']['sequence'],0)
        second['diagnostics']['sequence']=2;second['received_unix_ms']+=1
        for header in [second['diagnostics']['joint_header'],second['diagnostics']['imu']]: header['stamp']['nanosec']=1_000_000
        with patch.object(mod,'read_json',side_effect=[first,second]),patch.object(mod.time,'time_ns',side_effect=[self.now,self.now+1_000_000]),patch.object(mod.time,'monotonic',side_effect=[0,.1]),patch.object(mod.time,'sleep'):
            mod.advancing_pose(Path('/cache'),self.h)
        frozen=copy.deepcopy(second)
        for header in [frozen['diagnostics']['joint_header'],frozen['diagnostics']['imu']]: header['stamp']['nanosec']=0
        with patch.object(mod,'read_json',side_effect=[first,frozen]),patch.object(mod.time,'time_ns',return_value=self.now+1_000_000),patch.object(mod.time,'monotonic',side_effect=[0,.1,2]),patch.object(mod.time,'sleep'):
            with self.assertRaisesRegex(ValueError,'did not advance'): mod.advancing_pose(Path('/cache'),self.h)

    def test_quaternion_matches_runtime_norm_squared_and_raw_tilt(self):
        c=self.cache();c['diagnostics']['imu']['quaternion_wxyz']=[1.01,0,0,0]
        with self.assertRaisesRegex(ValueError,'quaternion'): mod.check_pose(c,self.h,self.now)

    def test_start_confirmation_requires_actual_trial_profile_no_target_and_false_unknowns(self):
        b={'connected':True,'runtime_read_only':False,'execution_available':True,'task':None,'phase':'disarmed','metrics':{'published':0},
           'runtime_diagnostics':{'hardware_profile':'profile','blockers':[],'authority':{'model_writable':True},'execution_scope':{
               'kind':'supervised_standing_trial','allowed_task_ids':['standing_neutral'],'measurement_time_verified':False,
               'imu_installation_verified':False,'hardware_watchdog_verified':False,'owner_window_started':False,'owner_window_closed':False}}}
        self.assertTrue(mod.ready_backend(b,'profile'))
        for mutate in [lambda x:x['metrics'].__setitem__('published',1),lambda x:x['runtime_diagnostics'].__setitem__('hardware_profile','other'),
                       lambda x:x['runtime_diagnostics']['execution_scope'].__setitem__('allowed_task_ids',['standing_neutral','dance']),
                       lambda x:x['runtime_diagnostics']['execution_scope'].__setitem__('measurement_time_verified',True)]:
            changed=copy.deepcopy(b);mutate(changed);self.assertFalse(mod.ready_backend(changed,'profile'))

    def transition(self,root,*,failure=False,stop_failure=False,disarm_stop_failure=False,service=False,catalog_clips=None):
        release=root/'release';(release/'notices').mkdir(parents=True)
        (release/'notices/q1-historical-hardware.json').write_bytes(HISTORY.read_bytes())
        active_path=root/'active.json';sdk=root/'sdk-original.json';policy=root/'policy-original.json'
        sdk.write_bytes(mod.encoded({'write':None}));policy.write_bytes(mod.encoded({'policy':{'key_file':'/home/run/runtime.key','principal':'policy'}}))
        sdk.chmod(0o600);policy.chmod(0o600)
        active={'schema':mod.ACTIVE_SCHEMA,'publisher_enabled':False,'release':str(release),'sdk_release':str(release),
                'policy_config':str(policy),'policy_config_sha256':mod.sha(policy),'sdk_config':str(sdk),'sdk_config_sha256':mod.sha(sdk),'telemetry_file':str(root/'cache.json'),'process_state_dir':str(root/'processes')}
        active_path.write_bytes(mod.encoded(active));active_path.chmod(0o600)
        if service:
            catalog=release/'model/bundle/references/catalog.json';catalog.parent.mkdir(parents=True);catalog.write_text(json.dumps({'clips':catalog_clips or []}))
        runner=json.loads(policy.read_text());directory=root/'session';events=[];stop_calls=0
        def fake_run(active,action):
            nonlocal stop_calls
            events.append(action)
            if action=='stop':
                stop_calls+=1
                if stop_failure and stop_calls>1: raise ValueError('cleanup stop failed')
            return types.SimpleNamespace(stdout='')
        with ExitStack() as stack:
            for name,value in [('load_context',(active,runner,self.h)),('check_root_path',None),('check_motor_module',None),('check_local_ownership',None),('advancing_pose',None),('preflight',None)]: stack.enter_context(patch.object(mod,name,return_value=value))
            if service:
                stack.enter_context(patch.object(mod,'advancing_pose',side_effect=AssertionError('deployment must not check pose')))
                protection = root/'operational-protection.json'
                protection.write_bytes(mod.encoded({'max_temperature_raw': 72}))
                stack.enter_context(patch.object(mod,'OPERATIONAL_PROTECTION',protection))
            stack.enter_context(patch.object(mod.os,'geteuid',return_value=0));stack.enter_context(patch.object(mod.time,'time_ns',return_value=self.now))
            stack.enter_context(patch.object(mod.pwd,'getpwnam',return_value=types.SimpleNamespace(pw_uid=0,pw_gid=0)))
            stack.enter_context(patch.object(mod,'process_control',side_effect=fake_run))
            stack.enter_context(patch.object(mod,'wait_ready',side_effect=ValueError('startup unconfirmed') if failure else None))
            if failure:
                with self.assertRaisesRegex(ValueError,'cleanup stop|startup unconfirmed'):mod.arm(active_path,directory,not service,service=service)
                self.assertFalse(json.loads(active_path.read_text())['publisher_enabled'])
                self.assertFalse((directory/'arm-result.json').exists())
                self.assertTrue(json.loads((directory/'arm-failure.json').read_text())['readonly_active_restored'])
            else:
                mod.arm(active_path,directory,not service,service=service)
                self.assertTrue(json.loads(active_path.read_text())['publisher_enabled'])
                if service:
                    self.assertEqual(mod.read_json(directory/'approval.json')['hardware']['max_temperature'], 72)
                    self.assertEqual(mod.read_json(protection), {'max_temperature_raw': 72})
                with patch.object(mod,'verify_package'):
                    if disarm_stop_failure:
                        def rejected_stop(active,action):
                            events.append(action)
                            raise ValueError('disarm stop failed')
                        with patch.object(mod,'process_control',side_effect=rejected_stop):
                            with self.assertRaisesRegex(ValueError,'stop failed'):mod.disarm(active_path,directory)
                    else: mod.disarm(active_path,directory)
                self.assertEqual(json.loads(active_path.read_text()),active)
        return events

    def test_service_accepts_neutral_reference_without_status_and_keeps_task_allowlist(self):
        clips=[{'robot':'q1','name':'neutral','file':'references/q1/neutral.npz'},
               {'robot':'q1','name':'dance1_subject1','status':'simulation_reference_not_hardware_qualified'},
               {'robot':'q1','name':'walk_forward','status':'simulation_reference_not_hardware_qualified'},
               {'robot':'q1','name':'turn_left','status':'simulation_reference_not_hardware_qualified'},
               {'robot':'q1','name':'fallAndGetUp1_subject5__neutral_half_squat_006','status':'simulation_reference_not_hardware_qualified'},
               {'robot':'bumi','name':'dance_other','status':'candidate_not_hardware_qualified'}]
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);self.transition(root,service=True,catalog_clips=clips)
            approval=mod.read_json(root/'session/approval.json')
            self.assertEqual(approval['allowed_task_ids'],['dance1_subject1','rpent_5pt','standing_half_squat','standing_neutral','turn_left','walk_forward'])

    def test_normal_service_starts_without_hoist_or_pose_and_never_sends_commands(self):
        with tempfile.TemporaryDirectory() as directory: events=self.transition(Path(directory),service=True)
        self.assertEqual(events,['stop','start','stop','start'])

    def test_arm_and_disarm_transitions_use_only_existing_services_no_commands(self):
        with tempfile.TemporaryDirectory() as directory:events=self.transition(Path(directory))
        self.assertEqual(events,['stop','start','stop','start'])

    def test_readiness_failure_restores_readonly_even_if_cleanup_stop_fails(self):
        for stop_failure in [False,True]:
            with tempfile.TemporaryDirectory() as directory: events=self.transition(Path(directory),failure=True,stop_failure=stop_failure)
            self.assertEqual(events,['stop','start','stop'])

    def test_disarm_stop_failure_restores_readonly_and_does_not_restart(self):
        with tempfile.TemporaryDirectory() as directory: events=self.transition(Path(directory),disarm_stop_failure=True)
        self.assertEqual(events,['stop','start','stop'])


class Natural7000SessionTests(unittest.TestCase):
    def test_hoisted_configuration_binds_7000_without_changing_historical_calibration(self):
        history=json.loads(HISTORY.read_text())
        with tempfile.TemporaryDirectory() as directory:
            package=Path(directory)/'model';package.mkdir()
            model_id='q1-blinkmorph-7000-18d46216ac62731a'
            (package/'release.json').write_text(json.dumps({'release_id':model_id}))
            cfg={'policy':{'package':str(package),'key_file':'/fixture/key','principal':'policy'}}
            r=mod.render(history,Path(directory)/'session',cfg,2_000_000_000_000_000_000,fixture=True,hoisted=True)
            self.assertEqual(r['approval.json']['model_package'],model_id)
            self.assertEqual(r['sdk.json']['write']['model_package'],model_id)
            self.assertEqual(r['approval.json']['hardware']['kp'],history['kp'])
            with self.assertRaisesRegex(ValueError,'6000 only'):
                mod.render(history,Path(directory)/'session',cfg,2_000_000_000_000_000_000,fixture=True)


class Natural20000SessionTests(unittest.TestCase):
    def test_20000_render_keeps_historical_gains_and_requires_hoisted_scope(self):
        history=json.loads(HISTORY.read_text())
        with tempfile.TemporaryDirectory() as directory:
            package=Path(directory)/'model';package.mkdir()
            model_id='q1-blinkmorph-20000-9482b60e0ed60743'
            (package/'release.json').write_text(json.dumps({'release_id':model_id}))
            cfg={'policy':{'package':str(package),'key_file':'/fixture/key','principal':'policy'}}
            r=mod.render(history,Path(directory)/'session',cfg,2_000_000_000_000_000_000,fixture=True,hoisted=True)
            self.assertEqual(r['sdk.json']['write']['model_package'],model_id)
            self.assertEqual(r['approval.json']['hardware']['kp'],history['kp'])
            with self.assertRaisesRegex(ValueError,'6000 only'):
                mod.render(history,Path(directory)/'session',cfg,2_000_000_000_000_000_000,fixture=True)


class OperationalServiceTests(unittest.TestCase):
    def test_temperature_config_initializes_and_preserves_valid_edits(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(mod, 'check_root_path'):
            path = Path(directory)/'operational-protection.json'
            self.assertEqual(mod.operational_temperature_limit(path), 80)
            self.assertEqual(mod.read_json(path), {'max_temperature_raw': 80})
            path.write_bytes(mod.encoded({'max_temperature_raw': 71.5}))
            self.assertEqual(mod.operational_temperature_limit(path), 71.5)
            invalid = [{}, {'max_temperature_raw': 81}, {'max_temperature_raw': 0},
                       {'max_temperature_raw': True}, {'max_temperature_raw': '80'}]
            for config in invalid:
                with self.subTest(config=config):
                    path.write_bytes(mod.encoded(config))
                    with self.assertRaisesRegex(ValueError, 'max_temperature_raw'):
                        mod.operational_temperature_limit(path)
                    self.assertEqual(mod.read_json(path), config)

    def test_service_configuration_never_asserts_hoist_and_keeps_mechanical_limits(self):
        h=json.loads(HISTORY.read_text())
        r=mod.render(h,Path('/fixture/session'),{'policy':{'key_file':'/fixture/key','principal':'policy'}},2_000_000_000_000_000_000,fixture=True,service=True)
        a=r['approval.json'];hardware=a['hardware'];trial=hardware['supervised_standing_trial']
        self.assertTrue(trial['operational_service']);self.assertFalse(trial['onsite_support_and_estop_confirmed'])
        self.assertEqual(a['scope'],'physical-q1-operational-sdk-v1')
        self.assertEqual(hardware['lower_motor'],h['lower']);self.assertEqual(hardware['upper_motor'],h['upper'])
        self.assertEqual(hardware['kp'],h['kp']);self.assertEqual(hardware['max_temperature'],80)
        self.assertFalse(r['session.json']['start_sends_target'])
        self.assertEqual(r['sdk.json']['write']['approval_sha256'],mod.json_digest(a))
        self.assertEqual(r['policy.json']['policy']['hardware_profile'],'q1-operational-sdk-historical-v1')
    def test_service_readiness_does_not_hide_action_blockers_or_require_a_task(self):
        b={'connected':True,'runtime_read_only':False,'phase':'disarmed','task':None,
           'metrics':{'published':0,'inference_service':{'warmup_completed':True}},
           'runtime_diagnostics':{'hardware_profile':'q1-operational-sdk-historical-v1','execution_scope':{'kind':'operational_sdk'},'blockers':['physical_range']}}
        self.assertTrue(mod.ready_backend(b,'q1-operational-sdk-historical-v1'))
        for key,value in [('runtime_read_only',True),('phase','fault'),('task','old')]:
            self.assertFalse(mod.ready_backend(dict(b,**{key:value}),'q1-operational-sdk-historical-v1'))


if __name__ == '__main__': unittest.main()

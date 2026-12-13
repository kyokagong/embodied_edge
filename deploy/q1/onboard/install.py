#!/usr/bin/env python3
"""Target-side ordinary-process installation. Never accesses systemd."""
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import sys
import time
import urllib.request
import re
import shutil

def policy_socket_path():
    # SDK resource partition has private project ancestors; the login home's
    # existing group-writable state ancestors are deliberately not reused.
    return Path('/home/user/embodied_edge/run/policy.sock')

def upgrade_is_idle(previous, backend):
    if backend['phase'] in ('disarmed','ready','fault'):return True
    return (backend['phase']=='unavailable' and previous.get('publisher_enabled') is False
            and not backend['connected'] and not backend.get('task')
            and backend.get('metrics',{}).get('published',0)==0)

def check_recovery_transaction(state,request_id=None):
    path=state/'recovery/current.json'
    if not path.exists():return
    if path.is_symlink() or path.stat().st_size>65536:raise ValueError('invalid recovery state')
    record=json.loads(path.read_text())
    if record.get('status') not in ('queued','running'):return
    owner=record.get('worker') or {}
    try:
        proc=Path('/proc')/str(int(owner['pid']))
        fields=(proc/'stat').read_text().rsplit(')',1)[1].split()
        live=fields[0]!='Z' and fields[19]==owner['start_ticks'] and os.readlink(proc/'exe')==owner['exe']
    except (OSError,KeyError,ValueError):live=False
    if live and request_id!=record.get('request_id'):raise ValueError('recovery_in_progress; wait before deploying another version')

def main(c):
    service_mode=c.get('service_mode',False)
    h1_pc_receive_time=c.get('h1_pc_receive_time',False)
    home=Path('/home/user/embodied_edge');cfg=home/'config';state=home/'state'
    logs=Path('/robot/persist/log/embodied_edge')
    home.mkdir(mode=0o700,exist_ok=True);logs.mkdir(mode=0o700,exist_ok=True)
    if home.is_symlink() or logs.is_symlink():raise ValueError('project directory symlink rejected')
    cfg.mkdir(mode=0o700,parents=True,exist_ok=True);state.mkdir(mode=0o700,parents=True,exist_ok=True)
    check_recovery_transaction(state,c.get('recovery_request_id'))
    active=cfg/'onboard-active.json'
    previous_path=active if active.exists() else Path('/home/run/.config/embodied-edge/onboard-active.json')
    previous={}
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));base='http://'+c['host']+':8772'
    def backend():
        with opener.open(base+'/blinkmorph',timeout=2) as response:html=response.read().decode()
        token=re.search(r'name="blinkmorph-token" content="([^"]+)"',html).group(1)
        request=urllib.request.Request(base+'/v1/blinkmorph/state',headers={'X-BlinkMorph-Token':token})
        with opener.open(request,timeout=2) as response:return json.load(response)['backend']
    if previous_path.exists():
        previous=json.loads(previous_path.read_text())
        if previous.get('publisher_enabled') and not c['activate_hoisted']:raise ValueError('explicitly disarm before a sensor-only replacement')
        if previous.get('process_state_dir'):
            try:
                before=backend()
                if not upgrade_is_idle(previous,before):raise ValueError('stop the current task before upgrade')
            except urllib.error.URLError:
                if h1_pc_receive_time:raise
            subprocess.run(['/usr/bin/python3',str(Path(previous['release'])/'tools/processes.py'),'--active',str(previous_path),'stop'],check=True)
        else:
            # Initial migration must retire the old launch mechanism explicitly;
            # this installer never signals an untracked process.
            for proc in Path('/proc').glob('[0-9]*'):
                try:args=(proc/'cmdline').read_bytes().split(b'\0')
                except (FileNotFoundError,ProcessLookupError):continue
                if args and Path(os.fsdecode(args[0])).name in ('q1-sdk-server','policy-runner','control-core'):
                    raise ValueError('untracked old processes present; explicit migration required')
    backup=state/('process-upgrade-'+str(time.time_ns()));backup.mkdir(mode=0o700)
    if previous:shutil.copyfile(previous_path,backup/'previous-active.json')
    def put(path,value):
        if path.is_symlink():raise ValueError('configuration symlink rejected')
        if path.exists():(backup/path.name).write_bytes(path.read_bytes())
        temporary=path.with_name(path.name+'.new');fd=os.open(temporary,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
        with os.fdopen(fd,'w') as stream:json.dump(value,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
        os.replace(temporary,path)
        return hashlib.sha256(path.read_bytes()).hexdigest()
    # All cooperating SDK writers keep this same inode, including legacy tools.
    fd=os.open('/tmp/embodied-edge-q1-sdk-owner.lock',os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
    try:
        m=os.fstat(fd)
        if not stat.S_ISREG(m.st_mode) or m.st_uid!=os.geteuid() or m.st_nlink!=1 or m.st_mode&0o077:raise ValueError('private SDK lock required')
    finally:os.close(fd)
    key=cfg/'runtime.key'
    if not key.exists() and previous:
        old_policy=json.loads(Path(previous['policy_config']).read_text());old_key=Path(old_policy['policy']['key_file'])
        if old_key.is_symlink() or old_key.stat().st_mode&0o077:raise ValueError('private migration key required')
        fd=os.open(key,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
        with os.fdopen(fd,'wb') as stream:stream.write(old_key.read_bytes())
    if key.is_symlink() or not key.is_file() or key.stat().st_mode&0o077:raise ValueError('existing private runtime key required')
    entry={'source':{'joint_topic':'/aima/hal/joint/state','imu_topic':'/aima/hal/imu/state','max_sample_age_ns':200000000,
        'max_pair_skew_ns':20000000,'max_clock_uncertainty_ns':5000000,'joint_clock':None,'imu_clock':None,'imu_installation':None},'write':None}
    sdk_config=cfg/'onboard-sdk.json';sdk_hash=put(sdk_config,entry)
    release=Path(c['console']);manifest=json.loads((release/'model/release.json').read_text())
    model=home/'models'/manifest['release_id'];model.parent.mkdir(mode=0o700,exist_ok=True)
    if not model.exists():
        incoming=model.with_name(model.name+'.incoming-'+str(time.time_ns()))
        shutil.copytree(release/'model',incoming);incoming.rename(model)
    policy={'preview_from_validation':not c['activate_hoisted'],'package':str(model),'runtime':'127.0.0.1:9733','key_file':str(key),'principal':'policy',
        'hardware_profile':'q1-sdk-pending-operational-calibration','environment':'hardware','pico_state':'127.0.0.1:8773',
        'journal':str(logs/'policy-flight'),'package_trust':{k:manifest[k] for k in ['source_manifest_sha256','model_sha256','metadata_sha256']}}
    split_manifest=release/'split-models/manifest.json'
    if split_manifest.is_file():
        policy['split_models']={'manifest':str(split_manifest),'sha256':hashlib.sha256(split_manifest.read_bytes()).hexdigest()}
    odometry={}
    if manifest['family']=='mimic':
        input_config=cfg/'onboard-odometry.json'
        input_hash=put(input_config,{'state_dir':str(state/'odometry')})
        odometry={'odometry_config':str(input_config),'odometry_config_sha256':input_hash}
        policy['world_odometry_topics']={'pose':'/embodied_edge/q1/odometry/odom','status':'/embodied_edge/q1/odometry/odom/status'}
    engine=c.get('engine','onnx')
    if engine=='rknn':
        policy['rknn_core_mask']=int(c.get('rknn_core_mask',0))
    bfm_dir=home/'models'/'q1_bfm_zero_v18_20261207'
    if (bfm_dir/'deployment_contract.json').is_file():
        policy['bfm_package']=str(bfm_dir)
        policy['bfm_threads']=2
    runner={'schema':'embodied.policy.runner/v1','engine':engine,'model_contract':('mimic-compact-ref-feedback/v1' if manifest['family']=='mimic' else 'blinkmorph-v1'),'policy':policy}
    policy_config=cfg/'onboard-policy.json';policy_hash=put(policy_config,runner)
    helper=release/'tools/sdk-session.py'
    if hashlib.sha256(helper.read_bytes()).hexdigest()!=c['neutral_helper_sha256']:raise ValueError('helper digest mismatch')
    installed=Path('/opt/embodied_edge/admin/q1-sdk-session.py')
    if installed.exists():(backup/'previous-sdk-session.py').write_bytes(installed.read_bytes())
    subprocess.run(['sudo','-n','install','-d','-o','root','-g','root','-m','0755',str(installed.parent),str(installed.parent/'sdk-sessions')],check=True)
    subprocess.run(['sudo','-n','install','-o','root','-g','root','-m','0644',str(helper),str(installed)],check=True)
    if hashlib.sha256(installed.read_bytes()).hexdigest()!=c['neutral_helper_sha256']:raise ValueError('installed helper changed')
    put(active,{'schema':'embodied.q1.onboard-active/v2','deployment_mode':'ordinary_process','release':str(release),
        'sdk_release':c['sdk'],'sdk_config':str(sdk_config),'sdk_config_sha256':sdk_hash,'policy_config':str(policy_config),
        'policy_config_sha256':policy_hash,'publisher_enabled':False,'listen':c['host']+':8772','rpent_listen':'0.0.0.0:8080','camera_enabled':False,'camera_url':'http://127.0.0.1:8774/v1/camera/head','telemetry_file':str(state/'sdk.json'),
        'sdk_journal':str(logs/'sdk-flight'),'policy_socket':str(policy_socket_path()),'process_state_dir':str(state/'processes'),
        'process_log_dir':str(logs/'processes'),'model_package':str(model),**odometry})
    manager=release/'tools/processes.py'
    subprocess.run(['/usr/bin/python3',str(manager),'--active',str(active),'start'],check=True)
    for _ in range(120):
        try:
            b=backend()
            if b['connected'] and b['runtime_read_only'] is True and b['phase']=='disarmed' and b['metrics']['published']==0 and b['metrics']['inference_service']['warmup_completed']:break
        except (ValueError,KeyError,OSError):pass
        time.sleep(.5)
    else:raise RuntimeError('ordinary process bootstrap not ready; inspect project logs')
    if c['activate_hoisted']:
        session=installed.parent/'sdk-sessions'/('process-hoisted-'+str(time.time_ns()))
        mode=['--service'] if service_mode else ['--onsite-support-and-estop','--hoisted-sdk']
        if h1_pc_receive_time:mode.extend(['--onsite-support-and-estop','--h1-pc-receive-time'])
        subprocess.run(['sudo','-n','python3',str(installed),'arm','--active',str(active),'--session-dir',str(session),*mode],check=True)
    # Do not prune the previous deployment until the replacement is healthy,
    # idle, and has never sent a robot target. No action is started here.
    for _ in range(120):
        try:
            b=backend()
            if (b['connected'] and b['phase']=='disarmed' and not b.get('task')
                and b['metrics']['published']==0
                and b['metrics']['inference_service']['warmup_completed']
                and (service_mode or not b.get('blockers'))
                and (not h1_pc_receive_time or (b.get('runtime_diagnostics') or {}).get('human_h1_transition_configured') is True)
                and b.get('log_status',{}).get('healthy') is True
                and (not c['activate_hoisted'] or (b.get('runtime_diagnostics') or {}).get('audit_logging',{}).get('healthy') is True)
                and b['runtime_read_only'] is (not c['activate_hoisted'])): break
        except (ValueError,KeyError,OSError): pass
        time.sleep(.5)
    else: raise RuntimeError('replacement not healthy/idle; previous releases retained')
    cleanup=subprocess.run(['/usr/bin/python3',str(release/'tools/cleanup.py'),'--active',str(active)],check=True,capture_output=True,text=True)
    cleanup_report=json.loads(cleanup.stdout)
    (backup/'version-cleanup.json').write_text(json.dumps(cleanup_report,indent=2)+'\n')
    final=json.loads(active.read_text())
    print(json.dumps({'schema':'embodied.q1.ordinary-process-deployment/v1','release':str(release),'sdk_release':c['sdk'],
        'publisher_enabled':final['publisher_enabled'],'auto_start_task':False,'version_cleanup':cleanup_report,'backup':str(backup),'process_state_dir':str(state/'processes')}))

if __name__=='__main__':main(json.loads(sys.argv[1]))

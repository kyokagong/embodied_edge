#!/usr/bin/env python3
"""Detached, user-requested recovery of the three project processes. No task RPC."""
import argparse
import fcntl
import importlib.util
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import urllib.parse
import subprocess
import sys
import time
import urllib.request
sys.dont_write_bytecode=True
spec=importlib.util.spec_from_file_location('recovery_processes',Path(__file__).with_name('processes.py'))
managed=importlib.util.module_from_spec(spec);spec.loader.exec_module(managed)
RUNNING={'queued','running'}


def state_paths(manager):
    base=manager.state.parent/'recovery'
    managed.private_directory(base)
    return base,base/'current.json'


def public(value):
    return {k:value[k] for k in ['schema','request_id','status','stage','message','started_unix_ns','updated_unix_ns','finished_unix_ns','error','restored_writable','restored_h1','no_actions_started','before_faults'] if k in value}


def worker_alive(value):
    owner=value.get('worker')
    if not owner:return False
    try:return managed.process(owner['pid'])==owner
    except (OSError,ValueError):return False


def status(manager):
    _,path=state_paths(manager)
    if not path.exists():return {'schema':'embodied.q1.recovery/v1','status':'idle','stage':'idle','message':'尚未请求恢复'}
    value=managed.launcher.private_json(path)
    if value['status'] in RUNNING and not worker_alive(value):
        # Report a dead worker, do not invent successful recovery or clear evidence.
        value=dict(value,status='failed',stage='interrupted',error='recovery_worker_exited',message='恢复进程已退出，可重新点击一键恢复')
    return public(value)


def schedule(manager,request_id):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}',request_id):raise ValueError('invalid recovery request id')
    base,current=state_paths(manager);requests=base/'requests';managed.private_directory(requests)
    result_path=requests/(request_id+'.json')
    if result_path.exists():return {'accepted':True,'duplicate':True,'recovery':public(managed.launcher.private_json(result_path))}
    old=managed.launcher.private_json(current) if current.exists() else {}
    if old.get('status') in RUNNING and worker_alive(old):return {'accepted':True,'duplicate':True,'recovery':public(old)}
    config=manager.config
    desired=config['publisher_enabled'];profile=None
    if desired:
        entry=managed.launcher.private_json(Path(config['sdk_config']),allow_root_readable=True)
        profile=(entry.get('write') or {}).get('hardware_profile')
    elif (old.get('status')=='failed' and old.get('desired_writable') is True
          and old.get('fallback_active_sha256')==managed.launcher.digest(manager.path)):
        # Retry a failed writable recovery from its exact readonly bootstrap.
        # A separate deployment/config edit invalidates this intent.
        desired=True;profile=old.get('profile')
    if desired and profile not in ('q1-hoisted-sdk-historical-v1','q1-operational-sdk-historical-v1'):raise ValueError('recovery supports the existing hoisted SDK configuration only; configuration left unchanged')
    now=time.time_ns();record={'schema':'embodied.q1.recovery/v1','request_id':request_id,'status':'queued','stage':'queued',
        'message':'已接受，正在准备停止旧服务','started_unix_ns':now,'updated_unix_ns':now,'desired_writable':desired,
        'worker':managed.process(os.getpid()),'profile':profile,'source_release':config['release'],'source_sdk_release':config['sdk_release'],'source_active_sha256':managed.launcher.digest(manager.path),'no_actions_started':True}
    managed.put(current,record);managed.put(result_path,record)
    log=requests/(request_id+'.log');fd=os.open(log,os.O_WRONLY|os.O_APPEND|os.O_CREAT|os.O_NOFOLLOW,0o600)
    try:
        with os.fdopen(fd,'ab') as stream:
            child=subprocess.Popen(['/usr/bin/python3',str(Path(config['release'])/'tools/recovery.py'),'--active',str(manager.path),'run','--request-id',request_id],stdin=subprocess.DEVNULL,stdout=stream,stderr=stream,start_new_session=True,close_fds=True,umask=0o077)
        birth=managed.process(child.pid)
        if birth is None:raise RuntimeError('recovery worker exited during launch')
        record['worker']=birth;managed.put(result_path,record);managed.put(current,record)
    except Exception as error:
        record.update(status='failed',stage='launch_failed',error=str(error),message='恢复进程启动失败');managed.put(result_path,record);managed.put(current,record);raise
    return {'accepted':True,'duplicate':False,'recovery':public(record)}


def backend(config):
    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self,*args):raise ValueError('console redirect rejected')
    base='http://'+config['listen'];url=urllib.parse.urlsplit(base)
    address=ipaddress.ip_address(url.hostname)
    if not url.port or url.path or url.username or url.password:raise ValueError('literal local console authority required')
    family=socket.AF_INET6 if address.version==6 else socket.AF_INET
    with socket.socket(family,socket.SOCK_STREAM) as probe:probe.bind((str(address),0))
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}),NoRedirect())
    with opener.open(base+'/blinkmorph',timeout=2) as r:html=r.read(2*1024*1024+1)
    token=re.search(rb'name="blinkmorph-token" content="([^"<>]{1,256})"',html)
    if token is None:raise ValueError('console token unavailable')
    request=urllib.request.Request(base+'/v1/blinkmorph/state',headers={'X-BlinkMorph-Token':token[1].decode('ascii')})
    with opener.open(request,timeout=2) as r:data=r.read(256*1024+1)
    if len(data)>256*1024:raise ValueError('console snapshot exceeds bound')
    return json.loads(data)['backend']


def preserve_context(manager,directory):
    managed.private_directory(directory)
    try:
        b=backend(manager.config)
        saved={k:b.get(k) for k in ['phase','task','generation','blockers','runtime_diagnostics','log_status']}
    except Exception as error:saved={'snapshot_error':str(error)}
    managed.put(directory/'before.json',saved)
    # Bounded diagnostic tails supplement the existing rolling journals. Never
    # copy private configuration/key files or remove any owner lock inode.
    config=manager.config
    entry=managed.launcher.private_json(Path(config['sdk_config']),allow_root_readable=True)
    policy=managed.launcher.private_json(Path(config['policy_config']))
    bases=[('sdk',(entry.get('write') or {}).get('audit_file',config.get('sdk_journal'))),('policy',policy['policy'].get('journal'))]
    for role,value in bases:
        if not value:continue
        path=Path(value);managed.launcher.no_links(path.parent)
        folders=sorted(path.parent.glob(path.name+'.session-*'))
        if not folders:continue
        parts=sorted(folders[-1].glob('part-*.jsonl'))
        if not parts:continue
        with os.fdopen(os.open(parts[-1],os.O_RDONLY|os.O_NOFOLLOW),'rb') as stream:
            size=os.fstat(stream.fileno()).st_size;stream.seek(max(0,size-1024*1024));data=stream.read(1024*1024)
        if size>1024*1024:data=data.partition(b'\n')[2]
        if not data.endswith(b'\n'):data=data.rpartition(b'\n')[0]+b'\n'
        destination=directory/(role+'-tail.jsonl');fd=os.open(destination,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
        with os.fdopen(fd,'wb') as stream:stream.write(data)
    return saved.get('blockers',[])


def installer_settings(manager,record):
    c=manager.config
    if c['release']!=record['source_release'] or c['sdk_release']!=record['source_sdk_release'] or managed.launcher.digest(manager.path)!=record['source_active_sha256']:
        raise ValueError('deployment changed while recovery was queued')
    release=Path(c['release']);managed.launcher.verify_package(release);managed.launcher.verify_package(Path(c['sdk_release']))
    host=c['listen'].rsplit(':',1)[0];ipaddress.ip_address(host)
    settings={'console':str(release),'sdk':c['sdk_release'],'host':host,'user':'run','neutral_helper_sha256':managed.launcher.digest(release/'tools/sdk-session.py'),'activate_hoisted':True,'service_mode':True,'recovery_request_id':record['request_id']}
    try:
        runner=managed.launcher.private_json(Path(c['policy_config']))
        if runner.get('engine') in ('onnx','onnx_cpu','cuda','rknn'):
            settings['engine']=runner['engine']
        mask=(runner.get('policy') or {}).get('rknn_core_mask')
        if mask is not None:
            settings['rknn_core_mask']=int(mask)
    except Exception:
        pass
    return settings


def h1_recovery_session(config):
    if not config['publisher_enabled']:
        return None
    path=Path(config['sdk_config'])
    entry=managed.launcher.private_json(path,allow_root_readable=True)
    write=entry.get('write') or {}
    if write.get('human_h1_approval') is None:
        return None
    sha=config.get('sdk_config_sha256')
    if not sha or managed.launcher.digest(path)!=sha:
        raise ValueError('existing H1 SDK configuration digest mismatch')
    try:
        result=subprocess.run([str(Path(config['sdk_release'])/'run'),'q1-sdk-server',
            '--config',str(path),'--config-sha256',sha,'--enable-publisher','--preflight-only'],
            check=True,capture_output=True,text=True,timeout=10)
        report=json.loads(result.stdout.strip().splitlines()[-1])
        return (report.get('preflight_valid') is True and report.get('publisher_created') is False
                and report.get('hardware_command_sent') is False)
    except (OSError,ValueError,IndexError,subprocess.SubprocessError):
        return False


def recovery_ready(state, b, writable, service_mode, h1):
    runtime=b.get('runtime_diagnostics') or {}
    return (state['all_running'] and state['configuration_matches'] and b['connected']
            and b['phase']=='disarmed' and not b.get('task') and b['metrics']['published']==0
            and (service_mode or not b.get('blockers')) and b['runtime_read_only'] is (not writable)
            and b['metrics']['inference_service']['warmup_completed']
            and b.get('log_status',{}).get('healthy') is True
            and (not writable or runtime.get('audit_logging',{}).get('healthy') is True)
            and (not h1 or runtime.get('human_h1_transition_configured') is True))


def run_steps(manager,record,update,install):
    settings=installer_settings(manager,record)
    record['desired_writable']=True
    update('saving_context','保留故障上下文')
    base,_=state_paths(manager)
    faults=preserve_context(manager,base/'requests'/(record['request_id']+'-evidence'))
    existing_h1=h1_recovery_session(manager.config)
    update('stopping_services','停止旧策略、SDK与页面服务',before_faults=faults)
    # This is an explicit recovery request, not the per-service button which
    # requires disarmed. Graceful shutdown keeps the SDK's own stop semantics.
    manager.stop()
    update('rebuilding_session','重建SDK会话与项目服务，不恢复旧动作')
    if existing_h1:
        # Reuse the exact live configuration, including its pinned source and
        # absolute evidence expiry. The new processes start disarmed.
        manager.start()
    else:
        install(settings)
    update('checking_ready','检查服务连接、模型预热和待命状态')
    for _ in range(60 if existing_h1 else 1):
        try:
            fresh=managed.Processes(manager.path);state=fresh.status();b=backend(fresh.config)
            if recovery_ready(state,b,record['desired_writable'],settings.get('service_mode'),existing_h1):
                break
            reason=','.join(b.get('blockers') or [b.get('phase','unknown')])
        except (OSError,ValueError,KeyError) as error:
            reason=str(error)
        if existing_h1:time.sleep(.5)
    else:
        raise RuntimeError('recovery readiness incomplete: '+reason)
    message='服务已恢复'
    if existing_h1:message='服务与原 H1 执行配置已恢复，等待操作'
    if existing_h1 is False:message='站立服务已恢复，原 H1 执行配置未通过预检'
    update('complete',message,status='succeeded',restored_writable=record['desired_writable'],
           restored_h1=bool(existing_h1),finished_unix_ns=time.time_ns())


def restore_console_after_failure(manager):
    # A refused SDK session may stop the bootstrap stack. Keep the error and
    # retry button reachable without restarting any SDK writer or policy task.
    fresh=managed.Processes(manager.path)
    if not fresh.status()['roles']['console']['running']:
        fresh.start(['console'])


def run(manager,request_id):
    time.sleep(.75)  # Let the request response reach the browser before HTTP stops.
    base,current=state_paths(manager)
    fd=os.open(base/'worker.lock',os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
    with os.fdopen(fd,'r+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        record=managed.launcher.private_json(current)
        if record.get('request_id')!=request_id or record.get('worker')!=managed.process(os.getpid()):raise ValueError('recovery worker identity mismatch')
        result_path=base/'requests'/(request_id+'.json')
        def update(stage,message,**fields):
            record.update({'status':'running','stage':stage,'message':message,'updated_unix_ns':time.time_ns(),**fields})
            managed.put(result_path,record);managed.put(current,record)
        try:
            spec=importlib.util.spec_from_file_location('recovery_installer',Path(__file__).with_name('install.py'))
            installer=importlib.util.module_from_spec(spec);spec.loader.exec_module(installer)
            run_steps(manager,record,update,installer.main)
        except Exception as error:
            extra={}
            try:
                cfg=managed.launcher.private_json(manager.path)
                if record['desired_writable'] and cfg['publisher_enabled'] is False and cfg['release']==record['source_release'] and cfg['sdk_release']==record['source_sdk_release']:
                    extra['fallback_active_sha256']=managed.launcher.digest(manager.path)
            except Exception:pass
            try:restore_console_after_failure(manager)
            except Exception as console_error:extra['console_restore_error']=str(console_error)[:768]
            reason=str(error)
            log=base/'requests'/(request_id+'.log')
            if log.exists():
                with log.open('rb') as stream:
                    stream.seek(max(0,log.stat().st_size-8192));lines=stream.read(8192).decode(errors='replace').splitlines()
                causes=[line for line in lines if line.startswith(('SDK session refused:', 'ValueError:', 'RuntimeError:'))]
                if causes:reason=causes[-1][:768]
            update('failed','恢复失败：'+reason,status='failed',error=reason,finished_unix_ns=time.time_ns(),**extra)
            raise


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--active',type=Path,required=True);p.add_argument('action',choices=['run']);p.add_argument('--request-id',required=True);a=p.parse_args()
    run(managed.Processes(a.active),a.request_id)

#!/usr/bin/env python3
"""Project-local detached processes. No systemd, no auto-restart, no task RPC."""
import argparse
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import signal
import socket
import stat
import subprocess
import sys
import time

sys.dont_write_bytecode=True
spec=importlib.util.spec_from_file_location('onboard_launcher',Path(__file__).with_name('manage.py'))
launcher=importlib.util.module_from_spec(spec);spec.loader.exec_module(launcher)
ROLES=('sdk','policy','console')
PROGRAMS={'sdk':'q1-sdk-server','policy':'policy-runner','console':'control-core'}

def process(pid):
    if type(pid) is not int or pid<=1:raise ValueError('invalid PID')
    root=Path('/proc')/str(pid)
    try:
        fields=(root/'stat').read_text().rsplit(')',1)[1].split()
        if fields[0]=='Z':return None
        return {'pid':pid,'start_ticks':fields[19],'exe':os.readlink(root/'exe')}
    except (FileNotFoundError,ProcessLookupError):return None

def private_directory(path):
    if not path.is_absolute():raise ValueError('absolute state directory required')
    launcher.no_links(path);path.mkdir(mode=0o700,parents=True,exist_ok=True)
    m=path.stat()
    if m.st_uid!=os.geteuid() or stat.S_IMODE(m.st_mode)!=0o700:raise ValueError('owned 0700 state directory required')

def put(path,value):
    launcher.no_links(path)
    temporary=path.with_name(path.name+'.new-'+str(os.getpid()))
    fd=os.open(temporary,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
    try:
        with os.fdopen(fd,'w') as stream:
            json.dump(value,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
        os.replace(temporary,path)
    finally:temporary.unlink(missing_ok=True)

class Processes:
    def __init__(self,active):
        self.path=Path(active);self.config=launcher.private_json(self.path)
        if self.config.get('schema')!=launcher.SCHEMA:raise ValueError('active schema mismatch')
        self.state=Path(self.config['process_state_dir']);private_directory(self.state)
        self.children={}
        roles=['sdk']
        if self.config.get('odometry_config'):roles.append('odometry')
        if self.config.get('camera_enabled'):roles.append('camera')
        roles.extend(['policy','console'])
        self.roles=tuple(roles)

    def record(self,role):
        path=self.state/(role+'.json')
        return launcher.private_json(path) if path.exists() else None

    def identity(self,role,record):
        current=process(record['pid'])
        if current is None:return None
        expected={k:record[k] for k in ('pid','start_ticks','exe')}
        if record.get('starting'):
            valid=current['pid']==record['pid'] and current['start_ticks']==record['start_ticks'] and current['exe'] in (record['exe'],record['expected_exe'])
        else:valid=current==expected
        if not valid:raise ValueError(role+' PID identity changed; refusing operation')
        return current

    def status(self):
        rows={}
        for role in self.roles:
            record=self.record(role)
            rows[role]={'running':bool(record and self.identity(role,record)),'configuration_matches':bool(record and record['active_sha256']==launcher.digest(self.path)),'process':record}
        return {'schema':'embodied.q1.local-processes/v1','all_running':all(v['running'] for v in rows.values()),'configuration_matches':all(v['configuration_matches'] for v in rows.values()),'roles':rows,'auto_restart':False}

    def stop_role(self,role,timeout=20):
        record=self.record(role)
        if not record or not self.identity(role,record):return
        fd=os.pidfd_open(record['pid'])
        try:
            self.identity(role,record)
            signal.pidfd_send_signal(fd,signal.SIGINT)
            deadline=time.monotonic()+timeout
            while self.identity(role,record):
                if time.monotonic()>=deadline:raise RuntimeError(role+' did not exit; no forced kill used')
                time.sleep(.05)
        finally:os.close(fd)
        child=self.children.pop(record['pid'],None)
        if child:child.wait(timeout=1)

    def stop(self):
        for role in reversed(self.roles):self.stop_role(role)
        return self.status()

    def start(self, selected=None):
        status=self.status()
        roles=tuple(selected) if selected else self.roles
        if selected:
            if any(status['roles'][r]['running'] and not status['roles'][r]['configuration_matches'] for r in self.roles):raise ValueError('configuration changed; stop before restart')
            if 'policy' in roles and not status['roles']['sdk']['running']:raise ValueError('start SDK before policy')
            roles=tuple(r for r in roles if not status['roles'][r]['running'])
            if not roles:return status
        if not selected and status['all_running']:
            if not status['configuration_matches']:raise ValueError('active configuration changed; stop before restart')
            return status
        if not selected and any(row['running'] for row in status['roles'].values()):raise ValueError('partial stack exists; stop it explicitly')
        # Check before creating an SDK publisher; never kill an untracked owner.
        host,port=self.config['listen'].rsplit(':',1)
        probes=[('127.0.0.1',9733)] if 'sdk' in roles else []
        if 'console' in roles:
            probes.append((host,int(port)))
            if self.config.get('rpent_listen'):
                rh,rp=self.config['rpent_listen'].rsplit(':',1)
                probes.append((rh,int(rp)))
        for address in probes:
            with socket.socket() as probe:
                probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);probe.bind(address)
        args={role:launcher.command(self.path,role) for role in roles}
        private_directory(Path(self.config['policy_socket']).parent)
        log_root=Path(self.config.get('process_log_dir',str(self.state/'logs')));private_directory(log_root)
        logs=log_root/str(time.time_ns());private_directory(logs)
        for role in roles:
            expected=str(Path(sys.executable).resolve()) if role in ('odometry','camera') else str(Path(self.config['sdk_release'] if role=='sdk' else self.config['release'])/'bin'/PROGRAMS[role])
            environment=os.environ.copy()
            environment['PYTHONDONTWRITEBYTECODE']='1'
            environment['EMBODIED_DEBUG_CONFIG']=str(self.path.parent/'diagnostics.json')
            environment['EMBODIED_DEBUG_ROOT']=str(log_root.parent/'debug')
            environment['EMBODIED_DEBUG_RELEASE']=str(Path(expected).parent.parent)
            if role=='sdk':
                ros=logs/'ros';private_directory(ros);environment['ROS_LOG_DIR']=str(ros)
            output=logs/(role+'.log');fd=os.open(output,os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
            with os.fdopen(fd,'wb') as stream:
                child=subprocess.Popen(args[role],stdin=subprocess.DEVNULL,stdout=stream,stderr=stream,
                    cwd=str(self.state.parent),env=environment,start_new_session=True,close_fds=True,umask=0o077)
            self.children[child.pid]=child
            birth=process(child.pid)
            if birth is None:raise RuntimeError(role+' exited during launch; see '+str(output))
            record=dict(birth,role=role,log_file=str(output),argv=args[role],active_sha256=launcher.digest(self.path),
                started_unix_ns=time.time_ns(),expected_exe=expected,starting=True)
            put(self.state/(role+'.json'),record)
            deadline=time.monotonic()+45
            while True:
                current=process(child.pid)
                if current and current['exe']==expected:break
                if child.poll() is not None:raise RuntimeError(role+' exited during startup; see '+str(output))
                if time.monotonic()>=deadline:raise RuntimeError(role+' did not exec expected binary; see '+str(output))
                time.sleep(.05)
            record.update(current,starting=False)
            if role=='sdk':
                try:os.setpriority(os.PRIO_PROCESS,child.pid,-15)
                except PermissionError:
                    try:subprocess.run(['sudo','-n','renice','-n','-15','-p',str(child.pid)],stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=2,check=False)
                    except Exception:pass
                except Exception:pass
            put(logs/(role+'.json'),record);put(self.state/(role+'.json'),record)
        return self.status()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--active',type=Path,required=True)
    p.add_argument('action',choices=['start','stop','status','start-sdk','stop-sdk','start-policy','stop-policy','start-console','stop-console','recover','recovery-status']);p.add_argument('--request-id');a=p.parse_args()
    processes=Processes(a.active)
    fd=os.open(processes.state/'manager.lock',os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
    with os.fdopen(fd,'r+') as lock:
        # Status polling and an operator action can arrive together. Serialize
        # briefly rather than dropping a valid action on a transient poll lock.
        deadline=time.monotonic()+5
        while True:
            try:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic()>=deadline:raise RuntimeError('project process manager busy; retry after current action')
                time.sleep(.05)
        if a.action in ('recover','recovery-status'):
            spec=importlib.util.spec_from_file_location('project_recovery',Path(__file__).with_name('recovery.py'))
            recovery=importlib.util.module_from_spec(spec);spec.loader.exec_module(recovery)
            result=recovery.schedule(processes,a.request_id or '') if a.action=='recover' else recovery.status(processes)
        elif '-' in a.action:
            action,role=a.action.split('-');result=processes.start([role]) if action=='start' else (processes.stop_role(role) or processes.status())
        else:result=getattr(processes,a.action)()
    print(json.dumps(result))
    if a.action=='status' and not (result['all_running'] and result['configuration_matches']):raise SystemExit(3)

if __name__=='__main__':main()

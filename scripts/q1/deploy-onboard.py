#!/usr/bin/env python3
"""Install unified Q1 services as project-local ordinary processes.

The sensor-only switch explicitly stages the non-actuating portion when local
physical qualifications are unavailable. It is not a successful write acceptance.
"""
import argparse
import hashlib
import importlib.util
import ipaddress
import json
from pathlib import Path
import re
import shlex
import subprocess
import tarfile
import tempfile
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('onboard', ROOT/'deploy/q1/onboard/manage.py')
onboard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(onboard)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--console-package', type=Path, required=True)
    p.add_argument('--sdk-package', type=Path, required=True)
    p.add_argument('--ssh-key', type=Path, required=True)
    p.add_argument('--host', default='192.168.54.41')
    p.add_argument('--user', default='run')
    mode=p.add_mutually_exclusive_group(required=False)
    mode.add_argument('--sensor-only', action='store_true')
    mode.add_argument('--hoisted-sdk', action='store_true',help='deploy and enable the explicitly authorized historical hoisted SDK configuration; startup sends no Target')
    p.add_argument('--stage-only',action='store_true',help='transfer and verify packages only; leave current processes/configuration untouched')
    p.add_argument('--h1-pc-receive-time',action='store_true',help='enable the calibrated PC receiver during a confirmed on-site H1 trial')
    p.add_argument('--onsite-support-and-estop',action='store_true',help='confirm on-site support and emergency stop for H1')
    p.add_argument('--engine',default='onnx',choices=['onnx','onnx_cpu','cuda','rknn'],help='inference backend engine for policy-runner (default: onnx)')
    p.add_argument('--rknn-core-mask',type=int,default=0,help='RKNN NPU core mask when --engine rknn (default: 0 AUTO)')
    a = p.parse_args()
    if a.h1_pc_receive_time and not a.onsite_support_and_estop:
        p.error('--h1-pc-receive-time requires --onsite-support-and-estop')
    if not a.stage_only and (a.sensor_only or a.hoisted_sdk):
        raise ValueError('deployment uses normal writable service configuration; omit legacy mode flags')
    ipaddress.ip_address(a.host)
    if not re.fullmatch('[a-z_][a-z0-9_-]{0,31}', a.user):
        raise ValueError('invalid user')
    packages = [a.console_package.resolve(), a.sdk_package.resolve()]
    identities = [onboard.verify_package(package) for package in packages]
    options = ['-o','BatchMode=yes','-o','ConnectTimeout=8','-o','IdentitiesOnly=yes',
               '-o','StrictHostKeyChecking=yes','-i',str(a.ssh_key.resolve(strict=True))]
    target = a.user+'@'+a.host

    def remote(cmd, **kw):
        return subprocess.run(['ssh',*options,target,cmd],check=True,timeout=240,**kw)

    # SDK guide 2.1.6: applications in /opt; private resources/config in
    # /home/user; persistent logs in /robot/persist/log. No boot integration.
    remote('sudo -n install -d -o root -g root -m 755 /opt/embodied_edge'
           +' && sudo -n install -d -o '+shlex.quote(a.user)+' -g '+shlex.quote(a.user)
           +' -m 700 /opt/embodied_edge/releases /opt/embodied_edge/sdk')
    bases = ['/opt/embodied_edge/releases','/opt/embodied_edge/sdk']
    paths = [base+'/'+identity for base,identity in zip(bases,identities)]
    for package,destination in zip(packages,paths):
        exists=subprocess.run(['ssh',*options,target,'test -d '+shlex.quote(destination)],timeout=15).returncode==0
        if exists:
            continue
        incoming=destination+'.incoming-'+uuid.uuid4().hex
        remote('mkdir -m 700 -p '+shlex.quote(incoming))
        reuse=None
        if package==packages[0]:
            probe="import json,pathlib,sys; p=pathlib.Path(sys.argv[1]); c=json.loads(p.read_text()) if p.is_file() and not p.is_symlink() else {}; print(c.get('release',''))"
            discovery="import pathlib; a=pathlib.Path('/home/user/embodied_edge/config/onboard-active.json'); print(a if a.exists() else '/home/run/.config/embodied-edge/onboard-active.json')"
            active_path=remote('python3 -c '+shlex.quote(discovery),capture_output=True,text=True).stdout.strip()
            result=remote('python3 -c '+shlex.quote(probe)+' '+shlex.quote(active_path),capture_output=True,text=True)
            candidate=result.stdout.strip()
            if re.fullmatch(r'(?:/opt/embodied_edge/releases|/home/run/embodied-edge-onboard/releases)/[0-9a-f]{64}',candidate):
                expected=json.loads((package/'model/release.json').read_text())
                check="import json,pathlib,sys; p=pathlib.Path(sys.argv[1])/'model/release.json'; print(json.dumps(json.loads(p.read_text())) if p.is_file() else '{}')"
                found=remote('python3 -c '+shlex.quote(check)+' '+shlex.quote(candidate),capture_output=True,text=True)
                if json.loads(found.stdout)==expected:
                    reuse=candidate+'/model'
                    remote('mkdir -p '+shlex.quote(incoming+'/model')+' && cp -a '+shlex.quote(reuse+'/.')+' '+shlex.quote(incoming+'/model/'))
        with tempfile.TemporaryDirectory(prefix='q1-onboard-') as folder:
            archive=Path(folder)/'package.tar.gz'
            with tarfile.open(archive,'w:gz',compresslevel=1) as tar:
                for line in (package/'SHA256SUMS').read_text().splitlines():
                    name=line.split('  ',1)[1]
                    if reuse and name.startswith('model/'):continue
                    tar.add(package/name,arcname=name,recursive=False)
                tar.add(package/'SHA256SUMS',arcname='SHA256SUMS',recursive=False)
            # A new model cannot reuse the previous model payload. Allow its full
            # sealed archive to cross a slower robot LAN, while retaining a bound.
            subprocess.run(['scp','-q',*options,str(archive),target+':'+incoming+'/package.tar.gz'],check=True,timeout=1200)
        remote('tar -xzf '+shlex.quote(incoming+'/package.tar.gz')+' -C '+shlex.quote(incoming)
               +' && rm -- '+shlex.quote(incoming+'/package.tar.gz')
               +' && cd '+shlex.quote(incoming)+' && sha256sum -c SHA256SUMS >/dev/null'
               +' && test ! -e '+shlex.quote(destination)+' && mv -- '+shlex.quote(incoming)+' '+shlex.quote(destination))
    if a.stage_only:
        print(json.dumps({'staged':True,'release':paths[0],'sdk_release':paths[1],'processes_changed':False}));return
    settings={'console':paths[0],'sdk':paths[1],'host':a.host,'user':a.user,
              'neutral_helper_sha256':onboard.digest(packages[0]/'tools/sdk-session.py'),
              'activate_hoisted':True,'service_mode':True,'h1_pc_receive_time':a.h1_pc_receive_time,
              'engine':a.engine,'rknn_core_mask':a.rknn_core_mask}
    # Execute the ordinary-process installer as run; no system service mutation.
    program=(ROOT/'deploy/q1/onboard/install.py').read_text()
    remote('python3 -c '+shlex.quote(program)+' '+shlex.quote(json.dumps(settings)))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Stage or install Bumi services, assembling existing model/SDK on device."""
import argparse
import getpass
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'deploy/bumi'))
from processes import verify

def deploy(args):
    package = args.package.resolve()
    verify(package)
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*', args.user):
        raise RuntimeError('invalid deployment user')
    if not re.fullmatch(r'[a-zA-Z0-9.-]+', args.host):
        raise RuntimeError('invalid SSH host')
    if not re.fullmatch(r'[0-9a-f]{64}', args.model_sha256):
        raise RuntimeError('invalid model SHA256')
    ssh = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', '-p', str(args.port), f'{args.user}@{args.host}']
    def remote(command, **kwargs):
        return subprocess.run(ssh+[shlex.join(command)], check=True, **kwargs)
    stage = remote(['mktemp', '-d', '/tmp/embodied-edge-bumi.XXXXXX'], capture_output=True, text=True).stdout.strip()
    if not re.fullmatch(r'/tmp/embodied-edge-bumi\.[A-Za-z0-9]+', stage):
        raise RuntimeError('invalid remote staging directory')
    with tempfile.TemporaryDirectory(prefix='bumi-upload-') as local:
        archive = Path(local)/'services.tar.gz'
        with tarfile.open(archive, 'w:gz') as tar:
            tar.add(package, arcname=package.name)
        subprocess.run(['scp', '-q', '-P', str(args.port), str(archive), f'{args.user}@{args.host}:{stage}/services.tar.gz'], check=True)
    remote(['tar', 'xzf', stage+'/services.tar.gz', '-C', stage])
    code = stage+'/'+package.name
    final = remote(['python3',code+'/tools/materialize.py','--code',code,'--sdk',args.sdk,
                    '--model',args.model,'--model-sha256',args.model_sha256,'--model-id',args.model_id], capture_output=True,text=True).stdout.strip()
    if not re.fullmatch(re.escape(stage)+r'/[0-9a-f]{64}', final):
        raise RuntimeError('invalid assembled package path')
    print(json.dumps({'staged': final, 'code_package': package.name}), flush=True)
    if args.stage_only:
        return
    command = ['python3',final+'/tools/install.py','--package',final,'--user',args.user]
    probe = subprocess.run(ssh+['sudo -n true'], capture_output=True)
    if probe.returncode == 0:
        remote(['sudo','-n',*command])
    else:
        if args.sudo_password_stdin:
            password = sys.stdin.readline().rstrip('\n')
        elif sys.stdin.isatty():
            password = getpass.getpass('Bumi sudo password: ')
        else:
            raise RuntimeError('sudo requires a password; authorize credentials or prepare deployment permissions')
        if not password:
            raise RuntimeError('empty sudo password')
        remote(['sudo','-S','-p','',*command], input=(password+'\n').encode())
    active='/home/user/embodied_edge/config/onboard-active.json'
    remote(['python3','/opt/embodied_edge/releases/'+Path(final).name+'/tools/processes.py','--active',active,'start'])
    print(json.dumps({'active':active,'release':'/opt/embodied_edge/releases/'+Path(final).name}))

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--package',required=True,type=Path)
    p.add_argument('--host',default='192.168.54.58')
    p.add_argument('--port',type=int,default=2222)
    p.add_argument('--user',default='noetix')
    p.add_argument('--sdk',default='/home/noetix/jetson-deploy/sdk')
    p.add_argument('--model',default='/home/noetix/jetson-deploy/policy/policy_dance.onnx')
    p.add_argument('--model-id',default='bumi-mimic-reference')
    p.add_argument('--model-sha256',default='43451654f438fa0651e6fcc731ce947e8aa97203b3d7c1bc9da060fde7da3d18')
    p.add_argument('--stage-only',action='store_true')
    p.add_argument('--sudo-password-stdin',action='store_true')
    deploy(p.parse_args())

#!/usr/bin/env python3
"""One-time, explicitly approved retirement of exactly three project units.

Normal deployment does not call this tool. No vendor or other unit is changed.
"""
import argparse
import json
from pathlib import Path
import shlex
import subprocess

UNITS=('embodied-edge-q1-console.service','embodied-edge-q1-policy-runner.service','embodied-edge-q1-runtime.service')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--ssh-key',type=Path,required=True)
    p.add_argument('--confirm-only-these-three-project-units',action='store_true',required=True);a=p.parse_args()
    program=r'''
import hashlib,json,pathlib,re,subprocess,time,urllib.request
units=['embodied-edge-q1-console.service','embodied-edge-q1-policy-runner.service','embodied-edge-q1-runtime.service']
cfg=pathlib.Path('/home/run/.config/embodied-edge/onboard-active.json');active=json.loads(cfg.read_text())
opener=urllib.request.build_opener(urllib.request.ProxyHandler({}));origin='http://'+active['listen']
html=opener.open(origin+'/blinkmorph',timeout=3).read().decode();token=re.search(r'name="blinkmorph-token" content="([^"]+)"',html).group(1)
request=urllib.request.Request(origin+'/v1/blinkmorph/state',headers={'X-BlinkMorph-Token':token})
b=json.load(opener.open(request,timeout=3))['backend']
if b['phase']!='disarmed':raise ValueError('stop the current task before migration')
backup=pathlib.Path('/home/run/.local/state/embodied-edge/q1/history')/('retired-project-units-'+str(time.time_ns()))
backup.mkdir(mode=0o700,parents=True)
(backup/'onboard-active.json').write_bytes(cfg.read_bytes());(backup/'backend-before.json').write_text(json.dumps(b,indent=2))
digests={}
for unit in units:
    path=pathlib.Path('/etc/systemd/system')/unit
    if path.is_symlink():raise ValueError('foreign unit symlink refused')
    data=path.read_bytes()
    if not data.startswith(b'# Managed-By: embodied-edge-q1-onboard-v1\n') or b'\nUser=run\n' not in data:raise ValueError('foreign unit refused')
    digests[unit]=hashlib.sha256(data).hexdigest();(backup/unit).write_bytes(data)
subprocess.run(['sudo','-n','systemctl','disable','--now',*units],check=True)
for unit in units:
    path=pathlib.Path('/etc/systemd/system')/unit
    if hashlib.sha256(path.read_bytes()).hexdigest()!=digests[unit]:raise ValueError('unit changed during retirement')
    subprocess.run(['sudo','-n','rm','--',str(path)],check=True)
subprocess.run(['sudo','-n','systemctl','daemon-reload'],check=True)
for unit in units:
    if (pathlib.Path('/etc/systemd/system')/unit).exists() or (pathlib.Path('/etc/systemd/system/multi-user.target.wants')/unit).is_symlink():raise ValueError('project unit retirement incomplete')
report={'schema':'embodied.q1.project-unit-retirement/v1','retired_units':units,'backup':str(backup),'unit_sha256':digests,'vendor_services_changed':False,'future_deployment':'ordinary_process'}
(backup/'retirement.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
'''
    subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','-o','IdentitiesOnly=yes',
        '-i',str(a.ssh_key.resolve(strict=True)),'run@192.168.54.41','python3 -c '+shlex.quote(program)],check=True)

if __name__=='__main__':main()

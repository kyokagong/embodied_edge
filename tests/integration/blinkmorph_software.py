#!/usr/bin/env python3
"""Offline model -> control API -> authenticated v3 -> synthetic SDK. No physical inputs."""
import argparse,contextlib,json,os,pathlib,re,signal,socket,subprocess,tempfile,time,urllib.request,uuid
ROOT=pathlib.Path(__file__).resolve().parents[2]
RELEASE='q1-blinkmorph-5000-85e91489dc1308a6'
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--report',type=pathlib.Path);a=parser.parse_args()
 b=ROOT/'target/debug';children=[];logs=[];published=False
 with tempfile.TemporaryDirectory(prefix='blinkmorph-software-') as d:
  d=pathlib.Path(d)
  def spawn(argv):
   f=open(d/('process-%d.log'%len(children)),'w+');logs.append(f)
   p=subprocess.Popen([str(x) for x in argv],cwd=ROOT,stdout=f,stderr=f);children.append(p);return p
  def request(path,body=None,token=None):
   headers={'Content-Type':'application/json','Origin':'http://127.0.0.1:8772'}
   if token:headers['X-BlinkMorph-Token']=token
   r=urllib.request.Request('http://127.0.0.1:8772'+path,data=None if body is None else json.dumps(body).encode(),headers=headers)
   with urllib.request.urlopen(r,timeout=5) as x:return x.read().decode()
  try:
   key=d/'runtime-key';key.write_bytes(os.urandom(32));key.chmod(0o600)
   tokenfile=d/'receiver-token';tokenfile.write_text(os.urandom(32).hex());tokenfile.chmod(0o600)
   subprocess.run([str(b/'mocap-service'),'fixture-v2','--config-out',str(d/'pico.json'),'--frame-out',str(d/'frame.json')],check=True,cwd=ROOT,stdout=subprocess.DEVNULL)
   release=ROOT/'resources/policies/q1/blinkmorph'/RELEASE
   assert release.exists(),'run blinkmorph-import before integration test'
   config={'package':str(release),'runtime':'127.0.0.1:9733','key_file':str(key),'principal':'policy','hardware_profile':'mock-hardware','environment':'mock','pico_state':'127.0.0.1:8773'}
   (d/'policy.json').write_text(json.dumps(config))
   runtime=spawn([b/'q1-execution-v3','mock-server','--bind','127.0.0.1:9733','--key-file',key,'--ownership-lock',d/'sdk.lock','--model-package',RELEASE,'--run-for-ms','90000'])
   console=spawn([b/'blinkmorph-console','--config',d/'policy.json','--listen','127.0.0.1:8772','--pico-config',d/'pico.json','--pico-token-file',tokenfile,'--mocap-binary',b/'mocap-service','--record-dir',d/'recording','--stop-file',d/'stop'])
   end=time.monotonic()+60
   while True:
    try:html=request('/blinkmorph');break
    except Exception:
     assert console.poll() is None,'console failed'
     if time.monotonic()>end:raise TimeoutError('console startup')
     time.sleep(.2)
   token=re.search(r'name="blinkmorph-token" content="([a-f0-9]+)"',html).group(1)
   def state():return json.loads(request('/v1/blinkmorph/state',token=token))['backend']
   end=time.monotonic()+5
   while not state()['connected']:
    assert time.monotonic()<end,'runtime connection missing';time.sleep(.05)
   session=json.loads(request('/v1/blinkmorph/session',{'client_id':'software-test'},token))['session_id']
   sequence=0
   def command(c):
    s=state();return json.loads(request('/v1/blinkmorph/commands',{'client_id':'software-test','session_id':session,'request_id':str(uuid.uuid4()),'expected_generation':s['generation'],'command':c},token))
   def process(profile,action):return json.loads(request('/v1/blinkmorph/processes',{'client_id':'software-test','session_id':session,'request_id':str(uuid.uuid4()),'profile':profile,'action':action},token))
   # Process ownership and actual synthetic reception exercised through the same UI API.
   process('record','start');time.sleep(.1)
   subprocess.run([str(b/'mocap-service'),'synthetic-v2','--config',str(d/'pico.json'),'--token-file',str(tokenfile),'--endpoint','ws://127.0.0.1:8773/v2/mocap/synthetic','--count','3','--interval-ms','20'],check=True,cwd=ROOT,stdout=subprocess.DEVNULL)
   process('record','stop');assert (d/'recording').exists()
   process('receiver','start');time.sleep(.1);process('replay','start');time.sleep(.3)
   v=json.loads(request('/v2/mocap/state'));assert v['source_kind']=='replay' and not v['native_deadman_authorized'];process('replay','stop');process('receiver','stop')
   s=state();clip=min(s['motion_clips'],key=lambda c:len(c['id']))['id']
   command({'kind':'select_motion','clip_id':clip})
   s=state();command({'kind':'prepare','mode':'motion','model_id':s['models'][0]['id'],'config_id':s['verified_configs'][0]['id']})
   sequence+=1;command({'kind':'operator_input','held':True,'sequence':sequence});command({'kind':'start'})
   observed=[]
   for _ in range(10):
    time.sleep(.08);s=state();observed.append(s['phase'])
    if s['phase']!='running':raise AssertionError('policy stopped: '+str(s))
    sequence+=1;command({'kind':'operator_input','held':True,'sequence':sequence})
   # Release fences the same runtime and never resumes on state polling.
   sequence+=1;command({'kind':'operator_input','held':False,'sequence':sequence});time.sleep(.1)
   assert state()['phase'] in ('disarmed','stopping')
   time.sleep(.5);assert state()['phase']=='disarmed'
   report={'synthetic_sdk_only':True,'hardware_command_sent':False,'pico_real_capture':False,'native_authorization_from_replay':False,'model_release':RELEASE,'running_observations':len(observed),'control_api':True,'record_replay_v2':True,'release_stopped':True}
   if a.report:a.report.parent.mkdir(parents=True,exist_ok=True);a.report.write_text(json.dumps(report,indent=2))
   print(json.dumps(report))
  finally:
   for p in reversed(children):
    if p.poll() is None:
     p.send_signal(signal.SIGINT)
     try:p.wait(timeout=6)
     except subprocess.TimeoutExpired:p.kill();p.wait()
   for f in logs:
    f.seek(0);text=f.read()
    if text:print(text[-2000:],file=__import__('sys').stderr)
    f.close()
if __name__=='__main__':main()

#!/usr/bin/env python3
"""Validate the shared Controller business chain in preview, never actuate Bumi.
All models/references and numeric comparison remain on the board. Only aggregate
results print. A rejected Start verifies the independent physical boundary.
"""
import argparse,json,math,re,time,uuid,urllib.request,urllib.error
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--base',default='http://127.0.0.1:8772')
p.add_argument('--report',type=Path,required=True)
a=p.parse_args()
http=urllib.request.build_opener(urllib.request.ProxyHandler({}))
html=http.open(a.base+'/console',timeout=3).read().decode()
match=re.search(r'name="blinkmorph-token" content="([^"<>]+)"',html)
assert match,'shared console token missing'
headers={'X-BlinkMorph-Token':match[1],'Content-Type':'application/json'}
client='verify-'+uuid.uuid4().hex
checks=[]
def get():
    req=urllib.request.Request(a.base+'/v1/control/state',headers=headers)
    with http.open(req,timeout=3) as r:return json.load(r)['backend']
def safe(b):
    assert b['runtime_read_only'] and not b['execution_available']
    assert b['metrics']['published']==0 and b['metrics']['armed'] is False
    f=b['metrics'].get('feedback',{}).get('feedback')
    if f:assert f['mode_attempts_blocked']==1 and f['dds_writes_blocked']==0
    return b
def send(command,generation=None,request_id=None,expected=202):
    b=safe(get())
    payload=dict(client_id=client,session_id='shared-console',request_id=request_id or uuid.uuid4().hex,
                 expected_generation=b['generation'] if generation is None else generation,command=command)
    req=urllib.request.Request(a.base+'/v1/control/commands',headers=headers,data=json.dumps(payload).encode())
    try:
        with http.open(req,timeout=3) as r:status=r.status;value=json.load(r)
    except urllib.error.HTTPError as e:status=e.code;value=json.load(e)
    assert status==expected,(command['kind'],status,value.get('error'))
    return value,payload
def wait(predicate,seconds=3):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        b=safe(get())
        if predicate(b):return b
        time.sleep(.08)
    raise AssertionError('state condition timeout')

b=wait(lambda b:b['connected'] and b['metrics']['inference_count']>0)
assert 'console-profile' not in html and 'id="prepare-task"' in html
assert len(b['motion_clips'])>=2 and b['verified_configs'][0]['valid'] and b['verified_configs'][0]['digest']
assert b['mode']=='motion' and len(b['metrics']['modes'])==2
assert b['metrics']['modes'][1]['id']=='human_h1' and b['metrics']['modes'][1]['available'] is False
assert b['metrics']['inference_service']['model_loaded'] and b['metrics']['inference_service']['warmup_completed']
assert b['metrics']['inference_service']['engine']=='onnx_cuda',b['metrics']['inference_service']
assert b['metrics'].get('execution_provider')=='CUDAExecutionProvider',b['metrics'].get('execution_provider')
checks.append('shared_mode_model_config_and_motion_catalog')
model=b['selected_model'];config=b['config_id'];clip=b['motion_clips'][0]['id'];second=b['motion_clips'][1]['id']
send({'kind':'switch_mode','mode':'motion'})
send({'kind':'select_motion','clip_id':clip})
prepare={'kind':'prepare','model_id':model,'mode':'motion','config_id':config}
b=get();generation=b['generation'];rid=uuid.uuid4().hex
result,_=send(prepare,generation,rid)
assert result['receipt']['phase']=='ready'
repeat,_=send(prepare,generation,rid,expected=200)
assert repeat['duplicate'] and repeat['receipt']==result['receipt']
send({'kind':'cancel'},get()['generation'],rid,409)
send({'kind':'cancel'},generation,expected=409)
assert get()['generation']==result['receipt']['generation']
checks.append('shared_prepare_idempotency_reuse_and_generation_fencing')
for command,error in [({'kind':'start'},'execution_not_authorized_use_preview'),({'kind':'switch_mode','mode':'human_h1'},'human_h1_model_unavailable_for_bumi'),({'kind':'select_motion','clip_id':'not-registered'},'unknown_motion_clip')]:
    before=get()['generation'];reply,_=send(command,expected=409);assert reply['error']==error
    assert get()['generation']==before and get()['metrics']['inference_service']['connected']
checks.append('physical_start_rejected_and_unsupported_mode_explicit_without_false_disconnect')
send({'kind':'preview'})
b=wait(lambda b:b['phase']=='previewing' and b['metrics']['reference_progress']['frame']>=12)
assert b['latest_inference']['input_shapes']=={'obs':[1,570]} and len(b['latest_inference']['raw_actions'])==21
old_task=b['metrics']['task_id'];assert old_task
send({'kind':'switch_mode','mode':'motion'})
b=wait(lambda b:b['phase']=='disarmed' and b['latest_inference'] and b['latest_inference']['trace']['task_id'] is None)
assert b['metrics']['task_id'] is None
checks.append('preview_progress_and_mode_switch_withdraws_old_task')
send({'kind':'select_motion','clip_id':second});send(prepare);send({'kind':'preview'})
b=wait(lambda b:b['phase']=='previewing' and b['metrics']['reference_progress']['frame']>=12)
assert b['metrics']['task_id']!=old_task
send({'kind':'cancel'})
b=wait(lambda b:b['phase']=='disarmed' and b['latest_inference'] and b['latest_inference']['trace']['task_id'] is None)
assert b['metrics']['stop_confirmation_basis']=='no_publication'
checks.append('second_clip_prepare_preview_cancel_and_history_reset')
send({'kind':'select_motion','clip_id':clip});send(prepare);send({'kind':'preview'})
b=wait(lambda b:b['phase']=='completed',10)
assert b['metrics']['reference_progress']['frame']==b['metrics']['reference_progress']['end']-1
assert b['metrics']['reference_progress']['physical_completion']=='unobserved'
checks.append('reference_completion_is_not_mechanical_completion')
send({'kind':'cancel'})
# SDK callback suspension exercises freshness and recovery; only this project's
# identified read-only bridge is touched. No firmware or vendor process changes.
import os,signal,sys
active=json.loads(Path('/home/user/embodied_edge/config/onboard-active.json').read_text())
sys.path.insert(0,active['release']+'/tools')
from processes import matches
records=json.loads((Path(active['state_dir'])/'processes.json').read_text())
assert matches(records['runtime']);runtime_pid=records['runtime']['pid'];children=[]
for entry in Path('/proc').iterdir():
    if not entry.name.isdigit():continue
    try:
        fields=(entry/'stat').read_text().rsplit(')',1)[1].split()
        if int(fields[1])==runtime_pid:children.append(int(entry.name))
    except (FileNotFoundError,ProcessLookupError):pass
assert len(children)==1
bridge=children[0]
assert (active['release']+'/tools/feedback_bridge.py').encode() in Path(f'/proc/{bridge}/cmdline').read_bytes()
send(prepare);send({'kind':'preview'})
active_preview=wait(lambda b:b['phase']=='previewing' and b['metrics']['reference_progress']['frame']>=6)
assert active_preview['metrics']['task_id']
os.kill(bridge,signal.SIGSTOP)
try:
    time.sleep(.4);stale=get();assert not stale['connected'] and stale['latest_inference'] is None
    count=stale['metrics']['inference_count'];time.sleep(.2);assert get()['metrics']['inference_count']==count
finally:os.kill(bridge,signal.SIGCONT)
b=wait(lambda b:b['connected'] and b['latest_inference'] is not None,5)
assert b['phase']=='disarmed' and b['metrics']['task_id'] is None
assert b['generation']>active_preview['generation']
checks.append('feedback_expiry_recovery_without_resuming_old_task')
# Independent numpy feature construction and Python ORT graph comparison.
import numpy as np
import onnxruntime as ort
cfg=json.loads(Path(active['policy_config']).read_text());catalog=json.loads(Path(cfg['catalog_path']).read_text())
reference=json.loads((Path(cfg['catalog_path']).parent/catalog['clips'][0]['file']).read_text())
opts=ort.SessionOptions();opts.intra_op_num_threads=1;opts.inter_op_num_threads=1
session=ort.InferenceSession(cfg['model_path'],sess_options=opts,providers=['CPUExecutionProvider'])
default=np.array([float(x) for x in session.get_modelmeta().custom_metadata_map['default_joint_pos'].split(',')],dtype=np.float32)
indices=[4,14,20,5,15,0,10,6,16,1,11,7,17,2,12,8,18,3,13,9,19]
def normalize(q):return np.asarray(q,dtype=float)/np.linalg.norm(q)
def mul(q,r):
    w,x,y,z=q;a,b,c,d=r
    return np.array([w*a-x*b-y*c-z*d,w*b+x*a+y*d-z*c,w*c-x*d+y*a+z*b,w*d+x*c-y*b+z*a])
comparisons=[];feature_errors=[]
log=max(Path(cfg['log_dir']).glob('*.jsonl'),key=lambda p:p.stat().st_mtime_ns)
with log.open() as stream:
    for line in stream:
        try:row=json.loads(line)
        except json.JSONDecodeError:continue
        if row.get('event')!='preview_inference' or row['inference']['reference_frame']==0:continue
        inp=np.asarray(row['input'],dtype=np.float32).reshape(1,570)
        actual=session.run(None,{'obs':inp})[0].reshape(21)
        comparisons.append(float(np.max(np.abs(actual-np.asarray(row['inference']['raw_actions'],dtype=np.float32)))))
        f=row['feedback'];frame=row['inference']['reference_frame'];q=np.array([f['motors'][i]['pos'] for i in indices]);dq=np.array([f['motors'][i]['vel'] for i in indices])
        x,y,z,w=f['ori_xyzw'];torso=mul(normalize([w,x,y,z]),[math.cos(q[2]/2),0,0,math.sin(q[2]/2)])
        relative=normalize(mul(mul(torso*np.array([1,-1,-1,-1]),row['alignment']),reference['body_quat_w'][frame]))
        w,x,y,z=relative;rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w)],[2*(x*y+z*w),1-2*(x*x+z*z)],[2*(x*z-y*w),2*(y*z+x*w)]])
        step=np.concatenate([reference['joint_pos'][frame],reference['joint_vel'][frame],rotation.reshape(-1),f['angular_vel'],q.astype(np.float32)-default,dq]).astype(np.float32)
        feature_errors.append(float(np.max(np.abs(np.clip(step,-18,18)-inp[0,-114:-21]))))
        if len(comparisons)>=20:break
assert len(comparisons)==20 and max(comparisons)<1e-4 and max(feature_errors)<1e-5,(len(comparisons),max(comparisons),max(feature_errors))
checks.append('independent_reference_features_and_onnx_outputs')
b=safe(get());result=dict(checks=checks,passed=True,robot_id='bumi',engine=b['metrics']['inference_service']['engine'],execution_provider=b['metrics'].get('execution_provider'),model_id=model,motion_clips=len(b['motion_clips']),input_shape=[1,570],joints=21,numeric_cases=20,output_max_abs_error=max(comparisons),feature_max_abs_error=max(feature_errors),preview=b['metrics'].get('preview'),published=0,armed=False,final_phase=b['phase'],release=active['release'],full_physical_motion_tested=False)
a.report.parent.mkdir(parents=True,exist_ok=True);a.report.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))

#!/usr/bin/env python3
"""Normalize the supplied compact Q1 bundle for the unified policy service.
Copies immutable source evidence; no robot connections or execution commands.
"""
import argparse, hashlib, json, shutil, tempfile, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
SOURCE='edfa919f89c32d277937ef1f3036aef0a959dca653ab7145049338b0b44a06c8'
XML_SHA='a10f1829fdf6b2a5a66f3a4bf8f8ce0cd5d067def8823d2286315c8eb758f4b6'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def put(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n')
def numbers(e,k,default):return [float(x) for x in e.get(k,default).split()]
def mul(a,b):
 w,x,y,z=a;v,i,j,k=b;return np.array([w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v])
def rot(q,p):
 q=np.asarray(q);return mul(mul(q,[0,*p]),q*[1,-1,-1,-1])[1:]
def main():
 a=argparse.ArgumentParser();a.add_argument('--source',type=Path,required=True);a.add_argument('--xml',type=Path,required=True);a.add_argument('--output',type=Path,required=True);o=a.parse_args()
 assert sha(o.source/'SHA256SUMS_ALL')==SOURCE;assert sha(o.xml)==XML_SHA;assert not o.output.exists()
 meta=json.loads((o.source/'model/q1/metadata.json').read_text());names=meta['native_joint_order'];bodies=[]
 def visit(b,parent):
  index=len(bodies);js=[]
  for j in b.findall('joint'):
   if j.get('type')=='free':continue
   assert j.get('name') in names,j.get('name')
   js.append({'name':j.get('name'),'native_index':names.index(j.get('name')),'axis':numbers(j,'axis','0 0 1'),'pos':numbers(j,'pos','0 0 0'),'ref':float(j.get('ref','0'))})
  bodies.append({'name':b.get('name'),'parent':parent,'pos':numbers(b,'pos','0 0 0'),'quat':numbers(b,'quat','1 0 0 0'),'joints':js})
  for child in b.findall('body'):visit(child,index)
 visit(ET.parse(o.xml).getroot().find('worldbody/body'),-1)
 # The free root's XML initial spawn position is replaced by each supplied root pose.
 assert bodies[0]['quat']==[1.,0.,0.,0.] and not bodies[0]['joints']
 bodies[0]['pos']=[0.,0.,0.]
 body_names=[b['name'] for b in bodies];fk={'bodies':bodies,'slot0':0,'anchor':body_names.index('torso_link'),'imu':0,'effectors':[body_names.index(n) for n in ['left_ankle_roll_link','right_ankle_roll_link','left_wrist_yaw_link','right_wrist_yaw_link']],'asset_sha256':XML_SHA}
 def forward(q,pelvis,quaternion):
  ps=[];rs=[]
  for i,b in enumerate(bodies):
   if i==0:p=np.asarray(pelvis);r=np.asarray(quaternion)
   else:
    local=np.asarray(b['quat']);off=np.asarray(b['pos'])
    for j in b['joints']:
     half=(q[j['native_index']]-j['ref'])/2;dr=np.array([np.cos(half),*(np.sin(half)*np.asarray(j['axis']))]);anchor=np.asarray(j['pos']);off=off+rot(local,anchor-rot(dr,anchor));local=mul(local,dr)
    par=b['parent'];p=ps[par]+rot(rs[par],off);r=mul(rs[par],local)
   ps.append(p);rs.append(r)
  return ps,rs
 cat=json.loads((o.source/'references/catalog.json').read_text());max_pos=max_quat=0.;count=0
 for row in cat['clips']:
  if row['robot']!='q1':continue
  z=np.load(o.source/row['file'],allow_pickle=False);bn=[str(n) for n in z['body_names']];qn=[str(n) for n in z['joint_names']];order=[qn.index(n) for n in names]
  for f in sorted(set([0,len(z['joint_pos'])-1,*range(0,len(z['joint_pos']),max(1,len(z['joint_pos'])//40))])):
   ps,rs=forward(z['joint_pos'][f,order],z['body_pos_w'][f,bn.index('pelvis')],z['body_quat_w'][f,bn.index('pelvis')])
   for name in ['torso_link','left_ankle_roll_link','right_ankle_roll_link','left_wrist_yaw_link','right_wrist_yaw_link']:
    i=body_names.index(name);k=bn.index(name);max_pos=max(max_pos,float(np.max(abs(ps[i]-z['body_pos_w'][f,k]))));want=z['body_quat_w'][f,k];max_quat=max(max_quat,float(min(np.max(abs(rs[i]-want)),np.max(abs(rs[i]+want)))))
   count+=1
 assert max_pos<1e-4 and max_quat<1e-4,(max_pos,max_quat)
 out=o.output;bundle=out/'bundle';bundle.mkdir(parents=True)
 # Preserve authenticated Q1 source subset and the original full manifest.
 for p in o.source.rglob('*'):
  if not p.is_file():continue
  rel=str(p.relative_to(o.source))
  if rel.startswith(('model/q1/','model/source-reference/','references/q1/','references/human50/q1/','references/five_point/q1/','licenses/')) or rel in ['SHA256SUMS_ALL','manifest.json','references/catalog.json','references/recovery_windows.json','README_部署指南.md','model/部署指南.md']:
   dst=bundle/'compact-source'/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,dst)
 for p in (o.source/'references').rglob('*'):
  if not p.is_file():continue
  rel=str(p.relative_to(o.source));
  if rel.startswith(('references/q1/','references/human50/q1/','references/five_point/q1/')) or p.name in ['catalog.json','recovery_windows.json']:
   dst=bundle/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(p,dst)
 robot={'robot':'q1','native_joint_names':names,'default_joint_pos':meta['native_control']['default_joint_pos'],'action_scale':meta['native_control']['action_scale'],'canonical_joint_names':meta['canonical_joint_order'],'translator':meta['native_mapping'],'imu_body':'pelvis','anchor_body':'torso_link','root_body':'pelvis','fk':fk,'pd':{'kp':meta['native_control']['kp'],'kd':meta['native_control']['kd'],'effort_limit':meta['native_control']['effort']}}
 constants={'morph':meta['morphology']}
 for name,v in meta['normalizers'].items():constants[name+'_mean']=v['mean'];constants[name+'_var']=v['var']
 normalized={'iteration':12000,'goal_version':2,'kp_goal_version':10,'goal_anchor':'reference','human_interface':True,'robot':robot,'inputs':constants,'mimic_compact':{'source_directory':'compact-source','source_manifest_sha256':SOURCE,'source_metadata_sha256':sha(o.source/'model/q1/metadata.json')},'world_odometry':{'topic':'/odom','status_topic':'/odom/status','ros_setup':'/opt/ros/humble/setup.bash','dds_profile':'/robot/software/entry/cfg/develop/ros_dds_configuration.xml','expected_child_frame':'base_link'}}
 put(bundle/'model/q1/q1.json',normalized);shutil.copyfile(o.source/'model/q1/motion.onnx',bundle/'model/q1/policy.onnx')
 files={str(p.relative_to(bundle)):sha(p) for p in sorted(bundle.rglob('*')) if p.is_file()};manifest=''.join(f'{h}  {p}\n' for p,h in files.items());(bundle/'SHA256SUMS_ALL').write_text(manifest);source_sha=sha(bundle/'SHA256SUMS_ALL');files['SHA256SUMS_ALL']=source_sha
 release={'schema':'embodied.policy.release/v1','release_id':'q1-mimic-12000-'+SOURCE[:16],'family':'mimic','robot':'q1','adapter_revision':2,'source_manifest_sha256':source_sha,'model_sha256':sha(bundle/'model/q1/policy.onnx'),'metadata_sha256':sha(bundle/'model/q1/q1.json'),'files':files,'hardware_qualified':False}
 put(out/'release.json',release);put(out/'fk-validation.json',{'asset_sha256':XML_SHA,'samples':count,'max_position_error_m':max_pos,'max_quaternion_error':max_quat,'hardware_commands_sent':False});print(json.dumps({'release_id':release['release_id'],'package':str(out),'fk_samples':count,'max_position_error_m':max_pos}))
if __name__=='__main__':main()

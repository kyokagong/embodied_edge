/* PC preparation only. Drafts are never accepted as runtime calibration. */
(function(root){
'use strict';
const KEY='embodied.pico.calibration-draft/v1';
const FIELDS=['operator','height_cm','device','versions','floor_yaw_notes','roles','notes','ground_height_source_m','forward_yaw_deg','scale','left_wrist_offset_m','right_wrist_offset_m'];
const FOUR_PROFILE='four_point_sdk_pelvis',SLOTS=[0,7,8,20,21];
function snapshot(state){
  if(!state||state.schema!=='embodied.mocap.state/v1')return {connection:'接收端不可用',packets:'—',age:'—',tracking:'未知',source:'未知 · 非现场采集',field_observation_available:false,reasons:'等待本机接收端。'};
  const frame=state.frame,matching=frame&&frame.source_kind===state.source_kind;
  const stream=Boolean(state.connected&&state.streaming&&matching);
  const count=state.counters&&typeof state.counters.accepted==='string'?state.counters.accepted:'0';
  let tracking='未知 / 未验证';
  if(stream&&frame.body&&Array.isArray(frame.body.joints))tracking=`Body ${frame.body.joints.length} 点 / 逐点有效性未验证`;
  return {source:({native:'原生 SDK · 未验证',replay:'回放 · 非现场采集',synthetic:'合成 · 非现场采集'}[state.source_kind]||'未知 · 非现场采集'),field_observation_available:Boolean(stream&&state.source_kind==='native'&&frame.body&&Array.isArray(frame.body.joints)&&frame.body.joints.length===24),source_kind:state.source_kind,device_id:stream?frame.device_id:null,stream_id:stream?frame.stream_id:null,packet_sequence:stream?frame.packet_sequence:null,connection:!state.connected?'未连接':stream?'已连接 · 接收中':'已连接 · 等待数据',packets:`${count} 包${stream?' · 序号 '+String(frame.packet_sequence):''}`,age:typeof state.receive_age_ms==='number'?`${state.receive_age_ms} ms`:'—',tracking,reasons:(Array.isArray(state.reasons)?state.reasons.map(String).join('；'):'')||'当前为只读预览；数据就绪与机器人运动许可尚未开放。'};
}
function previewView(state,elapsedMs=0){
 const result={available:false,controlReady:false,points:[],quaternions:[],origins:[],pelvis:'SDK 骨盆估算 · 未收到',reason:'等待 PICO 原生预览',ageMs:null};
 try{
  if(!state||state.schema!=='embodied.mocap.preview/v1'||state.profile!=='pico-four-point-sdk-pelvis/v2')throw Error('四点预览格式不符');
  if(state.preview_available!==true||state.source_kind!=='native'||state.connected!==true||state.service_connected!==true||state.device_data_observed!==true)throw Error('未收到现场 PICO 数据');
  if(typeof state.device_id!=='string'||!state.device_id||typeof state.stream_id!=='string'||!state.stream_id||typeof state.packet_sequence!=='string'||! /^(0|[1-9][0-9]{0,19})$/.test(state.packet_sequence)||BigInt(state.packet_sequence)>18446744073709551615n)throw Error('现场设备或会话身份缺失');
  if(!Number.isFinite(state.receive_age_ms)||state.receive_age_ms<0||!Number.isFinite(elapsedMs)||elapsedMs<0||state.receive_age_ms+elapsedMs>500)throw Error('现场预览已过期');
  if(state.motor_permission!==false||state.teleop_ready!==false)throw Error('预览端点不能声明电机许可');
  if(!Array.isArray(state.points)||state.points.length!==5||new Set(state.points.map(p=>p.slot)).size!==5)throw Error('四点与估算骨盆数据不完整');
  const points=SLOTS.map(slot=>state.points.find(p=>p.slot===slot));
  if(points.some((p,i)=>!p||!Array.isArray(p.position_m)||p.position_m.length!==3||!p.position_m.every(Number.isFinite)||!Array.isArray(p.quaternion_wxyz)||p.quaternion_wxyz.length!==4||!p.quaternion_wxyz.every(Number.isFinite)||Math.abs(Math.hypot(...p.quaternion_wxyz)-1)>.1||p.valid===false||p.tracked===false||(i===0?p.origin!=='sdk_estimated':!['sdk_body','controller','ankle_tracker'].includes(p.origin))))throw Error('位姿或估算来源无效');
  result.available=true;result.points=points.map(p=>p.position_m.slice());result.quaternions=points.map(p=>p.quaternion_wxyz.slice());result.origins=points.map(p=>p.origin);result.ageMs=state.receive_age_ms+elapsedMs;result.pelvis='SDK 解算骨盆 · 估算点';
  result.reason=(Array.isArray(state.blockers)?state.blockers.map(String).join('；'):'')||'现场原始预览；样本新鲜性与外参仍需验证';result.device_id=state.device_id;result.stream_id=state.stream_id;result.packet_sequence=state.packet_sequence;
 }catch(e){result.reason=e.message||'现场预览不可用';}
 return result;
}
function calibratePreview(view,calibration){
 if(!view.available)return {...view,points:[],quaternions:[],draftApplied:false};
 const floor=calibration.ground_height_source_m??0,yaw=calibration.forward_yaw_deg??0,scale=calibration.scale??1;
 if(![floor,yaw,scale].every(Number.isFinite)||Math.abs(floor)>10||Math.abs(yaw)>180||scale<.1||scale>10)throw Error('预览标定参数无效');
 const a=-yaw*Math.PI/180,c=Math.cos(a),s=Math.sin(a),world=[Math.cos(a/2),0,Math.sin(a/2),0];
 const mul=(a,b)=>[a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
 const points=view.points.map((point,i)=>{let p=point.slice();const offset=i===3?calibration.left_wrist_offset_m:i===4?calibration.right_wrist_offset_m:null;if(offset){if(!Array.isArray(offset)||offset.length!==3||!offset.every(v=>Number.isFinite(v)&&Math.abs(v)<=1))throw Error('手腕偏移无效');if(view.origins[i]==='controller'){const q=view.quaternions[i],v=mul(mul(q,[0,...offset]),[q[0],-q[1],-q[2],-q[3]]);p=p.map((x,j)=>x+v[j+1]);}}return [(c*p[0]+s*p[2])*scale,(p[1]-floor)*scale,(-s*p[0]+c*p[2])*scale];});
 return {...view,controlReady:false,points,quaternions:view.quaternions.map(q=>mul(world,q)),draftApplied:true,reason:view.reason+'；仅预览已应用标定草稿，SDK Body 手腕不重复应用手柄偏移'};
}
function recordingControls(state){
 const r=state&&state.five_point_recording;
 if(!state||state.schema!=='embodied.mocap.preview/v1'||state.source_kind!=='native'||state.motor_permission!==false||!r||r.configured!==true)
   return {start:false,stop:false,export:false,label:'录制未配置'};
 const frames=Number(r.frame_count)||0;
 let label='等待录制';
 if(r.last_error)label='录制错误：'+String(r.last_error);
 else if(r.saving)label='正在保存 · '+frames+' 帧';
 else if(r.active)label='录制中 · '+frames+' 帧';
 else if(r.complete===false)label='达到文件大小上限 · 已保存 '+frames+' 帧';
 else if(r.complete===true)label=frames?'已保存 · '+frames+' 帧':'已停止 · 这段时间未收到五点帧';
 return {start:!r.active&&!r.saving,stop:r.active===true,export:r.export_ready===true,label};
}
function q1View(state,elapsedMs=0){
 const result={available:false,joints:[],timeVerified:false,motorPermission:false,reason:'Q1 只读反馈未连接',ageMs:null,imu:null};
 try{
  if(!state||state.schema!=='embodied.q1.sdk-readonly-state/v1'||state.robot_id!=='q1')throw Error('Q1 反馈格式不符');
  if(state.read_only!==true||state.motor_permission!==false||state.publication_ready!==false)throw Error('只读反馈不能声明发布许可');
  if(state.connected!==true||state.fresh!==true||!Number.isFinite(state.receive_age_ms)||state.receive_age_ms<0||!Number.isFinite(elapsedMs)||elapsedMs<0||state.receive_age_ms+elapsedMs>2000)throw Error('Q1 只读反馈已过期或未连接');
  if(state.sdk_joint_fresh!==undefined&&(state.sdk_joint_fresh!==true||!Number.isFinite(state.sdk_joint_receive_age_ms)||state.sdk_joint_receive_age_ms<0||state.sdk_joint_receive_age_ms+elapsedMs>2000))throw Error('Q1 关节 SDK 接收已过期');
  const d=state.diagnostics,n=d&&d.native,names=d&&d.native_joint_names;
  if(!n||!Array.isArray(names)||names.length!==22||new Set(names).size!==22||!names.every(name=>typeof name==='string'&&name.length>0&&name.length<128)||!['position','velocity','effort','temperature'].every(key=>Array.isArray(n[key])&&n[key].length===22&&n[key].every(Number.isFinite)))throw Error('Q1 native22 反馈不完整或数值无效');
  result.available=true;result.ageMs=state.receive_age_ms+elapsedMs;result.timeVerified=d.sample_time_verified===true;result.joints=names.map((name,i)=>({name,q:n.position[i],qd:n.velocity[i],effort:n.effort[i],temperature:n.temperature[i]}));result.jointAgeMs=Number.isFinite(state.sdk_joint_receive_age_ms)?state.sdk_joint_receive_age_ms+elapsedMs:null;result.imu=(state.sdk_imu_fresh===undefined||(state.sdk_imu_fresh===true&&Number.isFinite(state.sdk_imu_receive_age_ms)&&state.sdk_imu_receive_age_ms>=0&&state.sdk_imu_receive_age_ms+elapsedMs<=2000))?d.imu||null:null;result.reason=[state.reason,...(Array.isArray(d.blockers)?d.blockers:[])].filter(Boolean).map(String).join('；')||'Q1 只读 SDK 反馈；不是运动许可';
 }catch(e){result.reason=e.message||'Q1 反馈不可用';}
 return result;
}
function neutralDraft(state,now){
 const v=previewView(state);if(!v.available)throw Error(v.reason);
 return {schema:'embodied.pico.neutral-draft/v1',input_profile:FOUR_PROFILE,status:'draft_only',verified:false,motor_permission:false,created_at:now||new Date().toISOString(),coordinate_frame:'sdk_source_unverified',source_evidence:{device_id:v.device_id,stream_id:v.stream_id,packet_sequence:v.packet_sequence,receive_age_ms:v.ageMs,sample_freshness_verified:false},points:SLOTS.map((slot,i)=>({slot,origin:v.origins[i],position_m:v.points[i],quaternion_wxyz:v.quaternions[i]})),ankle_height_source_m:(v.points[1][1]+v.points[2][1])/2,notes:'静立样本，不等于地面高度；SDK 骨盆为估算。需独立确认世界基变换、地面、前向和手腕外参。'};
}
function parameters(data){
 const scalar=(key,min,max,fallback=null)=>{if(!data[key])return fallback;const n=Number(data[key]);if(!Number.isFinite(n)||n<min||n>max)throw Error('标定数值超出范围：'+key);return n;};
 const offset=key=>{if(!data[key])return null;const v=data[key].split(',').map(x=>Number(x.trim()));if(v.length!==3||!v.every(n=>Number.isFinite(n)&&Math.abs(n)<=1)||data[key].split(',').some(x=>!x.trim()))throw Error('手腕偏移须为三个米制数值，每轴不超过 1m');return v;};
 return {coordinate_frame:'sdk_source_unverified',ground_height_source_m:scalar('ground_height_source_m',-10,10),forward_yaw_deg:scalar('forward_yaw_deg',-180,180),scale:scalar('scale',.1,10,1),left_wrist_offset_m:offset('left_wrist_offset_m'),right_wrist_offset_m:offset('right_wrist_offset_m'),verified:false};
}
function importDraft(text){
 if(typeof text!=='string'||text.length>65536)throw Error('草稿文件超过 64KiB');
 const d=JSON.parse(text);if(!d||d.schema!==KEY||d.status!=='draft_only'||d.verified!==false||d.hardware_qualified!==false||(d.input_profile!==undefined&&d.input_profile!==FOUR_PROFILE))throw Error('仅允许导入未验证的四点标定草稿');
 const result=makeDraft(d.values||{},d.checks||{},new Date().toISOString());result.checks.sides=false;return result;
}
function makeDraft(values,checks,now,observation){
 const data={};for(const key of FIELDS)data[key]=String(values[key]||'').trim();
 if(data.height_cm){const h=Number(data.height_cm);if(!Number.isFinite(h)||h<80||h>250)throw new Error('请输入 80–250 cm 的实际身高，或留空。');}
 for(const key of FIELDS){if(data[key].length>(key==='notes'?2000:500))throw new Error('草稿文本过长。');}
 return {schema:KEY,input_profile:FOUR_PROFILE,calibration_parameters:parameters(data),status:'draft_only',verified:false,hardware_qualified:false,created_at:now||new Date().toISOString(),values:data,checks:{paired:Boolean(checks.paired),vendor:Boolean(checks.vendor),sides:Boolean(checks.sides&&observation&&observation.field_observation_available&&observation.source_kind==='native'),floor:Boolean(checks.floor),recenter:Boolean(checks.recenter)},observation_evidence:observation&&observation.field_observation_available&&observation.source_kind==='native'?{source_kind:'native',device_id:observation.device_id||null,stream_id:observation.stream_id||null,packet_sequence:observation.packet_sequence||null}:null};
}
if(typeof module!=='undefined')module.exports={snapshot,makeDraft,previewView,neutralDraft,importDraft,q1View,recordingControls,calibratePreview};
if(!root.document)return;
let currentObservation=null,liveSnapshot=null,liveStartedAt=0,neutral=null,displayCalibration=null,recordingPending=false,calibrationPending=false,q1Snapshot=null,q1StartedAt=0;
const nowMs=()=>root.performance&&root.performance.now?root.performance.now():NaN;
const $=id=>root.document.getElementById(id),form=$('draft-form'),message=$('draft-message');
function values(){const out={};for(const key of FIELDS)out[key]=form.elements.namedItem(key).value;return out;}
function checks(){const out={};for(const e of root.document.querySelectorAll('[data-check]'))out[e.dataset.check]=e.checked;return out;}
function draft(){return makeDraft(values(),checks(),undefined,currentObservation);}
try{const saved=JSON.parse(root.localStorage.getItem(KEY)||'null');if(saved&&saved.schema===KEY&&saved.status==='draft_only'){for(const key of FIELDS)form.elements.namedItem(key).value=String(saved.values&&saved.values[key]||'');for(const e of root.document.querySelectorAll('[data-check]'))e.checked=e.dataset.check==='sides'?false:Boolean(saved.checks&&saved.checks[e.dataset.check]);message.textContent=`已恢复本机草稿 · ${saved.created_at||'时间未知'}（未验证）`;}}catch(_){message.textContent='无法恢复草稿，可重新填写或导出。';}
form.addEventListener('submit',e=>{e.preventDefault();try{const d=draft();root.localStorage.setItem(KEY,JSON.stringify(d));message.textContent=`已保存本机草稿 · ${d.created_at}（未验证）`;}catch(err){message.textContent=err.message||'保存失败，请导出草稿。';}});
$('export').addEventListener('click',()=>{try{const d=draft();const url=URL.createObjectURL(new Blob([JSON.stringify(d,null,2)],{type:'application/json'}));const a=root.document.createElement('a');a.href=url;a.download='pico-calibration-draft.json';root.document.body.appendChild(a);a.click();a.remove();root.setTimeout(()=>URL.revokeObjectURL(url),1000);message.textContent='已导出草稿；此文件未经验证，不可作为真机标定配置。';}catch(err){message.textContent=err.message;}});
$('apply-preview').addEventListener('click',()=>{try{displayCalibration=parameters(values());renderFour();$('preview-calibration-message').textContent='仅显示已应用草稿：地面/前向/尺度。SDK Body 已是手腕解剖点，不重复套用手柄偏移。中立样本与原始录制保持 SDK 源坐标；后端许可不变。';}catch(e){displayCalibration=null;$('preview-calibration-message').textContent=e.message;}});
$('reset-preview').addEventListener('click',()=>{displayCalibration=null;renderFour();$('preview-calibration-message').textContent='已恢复 SDK 源坐标预览。';});
$('import-draft').addEventListener('change',async e=>{try{const file=e.target.files&&e.target.files[0];if(!file)return;if(file.size>65536)throw Error('草稿文件超过 64KiB');const d=importDraft(await file.text());for(const key of FIELDS)form.elements.namedItem(key).value=d.values[key];for(const c of root.document.querySelectorAll('[data-check]'))c.checked=Boolean(d.checks[c.dataset.check]);root.localStorage.setItem(KEY,JSON.stringify(d));message.textContent='已导入未验证草稿；左右观察项需在本次现场重新确认。';}catch(err){message.textContent=err.message||'导入失败';}finally{e.target.value='';}});
function exportJson(data,name){const url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'})),a=root.document.createElement('a');a.href=url;a.download=name;root.document.body.appendChild(a);a.click();a.remove();root.setTimeout(()=>URL.revokeObjectURL(url),1000);}
for(const action of ['start','stop'])$('record-'+action).addEventListener('click',async()=>{
 if(recordingPending)return;
 const requestStarted=nowMs();
 recordingPending=true;
 $('record-message').textContent='';
 renderFour();
 try{
   const response=await root.fetch('/v2/mocap/preview/five-point/recording',{
     method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action}),
     cache:'no-store',signal:AbortSignal.timeout(2500)
   });
   const value=await response.json();
   if(!response.ok)throw Error(value.error||'录制请求失败');
   liveSnapshot=value;
   liveStartedAt=requestStarted;
 }catch(error){
   $('record-message').textContent=error.message||'录制失败';
 }finally{
   recordingPending=false;
   renderFour();
 }
});
$('record-export').addEventListener('click',()=>{
 if(recordingPending||!recordingControls(liveSnapshot).export)return;
 const link=root.document.createElement('a');
 link.href='/v2/mocap/preview/five-point/export';
 link.download='';
 root.document.body.appendChild(link);
 link.click();
 link.remove();
});
$('capture-neutral').addEventListener('click',()=>{try{const v=previewView(liveSnapshot,nowMs()-liveStartedAt);if(!v.available)throw Error(v.reason);neutral=neutralDraft(liveSnapshot);$('export-neutral').disabled=false;$('neutral-message').textContent='已记录静立样本 · '+neutral.created_at+' · 未验证；脚踝源高度 '+neutral.ankle_height_source_m.toFixed(3)+'m，不自动作为地面。';}catch(e){$('neutral-message').textContent=e.message;}});
$('export-neutral').addEventListener('click',()=>{if(neutral)exportJson(neutral,'pico-neutral-draft.json');});
function drawFour(v){const c=$('four-preview'),ctx=c.getContext('2d');if(!ctx)return;ctx.clearRect(0,0,c.width,c.height);ctx.fillStyle='#b8cbd7';ctx.font='14px sans-serif';if(!v.available){ctx.fillText('现场预览已清空 · '+v.reason,18,32);return;}const pts=v.points.map(p=>p.map(x=>Math.max(-1000,Math.min(1000,x)))),xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]),mx=(Math.min(...xs)+Math.max(...xs))/2,my=(Math.min(...ys)+Math.max(...ys))/2,scale=Math.min((c.width-200)/Math.max(1,Math.max(...xs)-Math.min(...xs)),(c.height-90)/Math.max(1,Math.max(...ys)-Math.min(...ys)));const labels=['骨盆 · SDK 估算','左踝 · SDK Body','右踝 · SDK Body','左腕 · SDK Body','右腕 · SDK Body'];for(let i=0;i<5;i++){const x=c.width/2+(pts[i][0]-mx)*scale,y=c.height/2-(pts[i][1]-my)*scale;ctx.fillStyle=i===0?'#f9ca65':'#67d8b0';ctx.beginPath();ctx.arc(x,y,i===0?8:5,0,Math.PI*2);ctx.fill();ctx.fillText(labels[i],x+12,y-8);}ctx.fillStyle='#b8cbd7';ctx.fillText(v.draftApplied?'草稿显示坐标 X/Y · 米 · 未验证':'SDK 源 X/Y 投影 · 米 · 仅预览',18,c.height-18);}
function renderH1Calibration(state,available){
 if(!$('h1-cal-table'))return;
 const cal=state&&state.h1_calibration;
 const configured=Boolean(cal&&cal.configured);
 const live=configured&&cal.live&&available?cal.live:null;
 $('h1-cal-stand').disabled=calibrationPending||!configured||!available;
 $('h1-cal-adjust').disabled=calibrationPending||!configured;
 $('h1-cal-badge').textContent=!configured?'未启用 --h1-receive-time':(cal.writable?'可热更新并保存':'仅内存热更新（未传 --h1-calibration）');
 $('h1-cal-id').textContent=configured?`${cal.calibration_id||'—'} · ${cal.tracker_layout==='true_five_point'?'真五点':'四点'}`:'—';
 $('h1-cal-scale-cur').textContent=configured&&Number.isFinite(cal.scale)?cal.scale.toFixed(3):'—';
 if(live){
  const wy=live.waist_yaw_offset_deg;
  $('h1-cal-waist-yaw').textContent=Number.isFinite(wy)?`${wy>=0?'+':''}${wy.toFixed(1)}°${Math.abs(wy)>5?' (建议修正)':' (正常)'}`:'两手靠太近';
  $('h1-cal-tilt').textContent=`${live.pelvis_roll_deg>=0?'+':''}${live.pelvis_roll_deg.toFixed(1)}° / ${live.pelvis_pitch_deg>=0?'+':''}${live.pelvis_pitch_deg.toFixed(1)}°`;
  $('h1-cal-heights').textContent=`${live.pelvis_height_m.toFixed(3)}m / ${live.ankle_mean_z_m.toFixed(3)}m`;
 }else{
  $('h1-cal-waist-yaw').textContent='—';$('h1-cal-tilt').textContent='—';$('h1-cal-heights').textContent='—';
 }
 if(!calibrationPending&&cal&&cal.last_note&&!$('h1-cal-message').dataset.sticky){
  $('h1-cal-message').textContent='最近标定：'+cal.last_note;
 }
 const names=['骨盆 Pelvis (0)','左踝 L-Ankle (7)','右踝 R-Ankle (8)','左腕 L-Wrist (20)','右腕 R-Wrist (21)'];
 const refs=(cal&&Array.isArray(cal.training_reference_heading_m)&&cal.training_reference_heading_m.length===5)?cal.training_reference_heading_m:[[0,0,0.849],[0.102,0.042,0],[-0.084,0.113,0.005],[0.257,-0.064,0.785],[-0.268,-0.053,0.774]];
 const pts=live&&Array.isArray(live.heading_positions_m)&&live.heading_positions_m.length===5?live.heading_positions_m:null;
 const tbody=$('h1-cal-table');tbody.replaceChildren();
 for(let i=0;i<5;i++){
  const tr=root.document.createElement('tr');
  const r=refs[i],rFwd=-r[1];
  const p=pts?pts[i]:null,pFwd=p?-p[1]:null;
  let note='等待数据';
  if(p){
   const dx=p[0]-r[0],df=pFwd-rFwd,dz=p[2]-r[2];
   if(i===0)note=Math.abs(dz)>0.08?`骨盆高度差 ${dz>=0?'+':''}${dz.toFixed(2)}m`:'高度正常';
   else if(i===1||i===2)note=Math.abs(p[2]-0.08)>0.06?`脚踝高度 ${p[2].toFixed(2)}m（目标≈0.08m）`:'落地正常';
   else note=pFwd>0.35?`前伸 ${pFwd.toFixed(2)}m`:`偏置(左${dx>=0?'+':''}${dx.toFixed(2)}, 前${df>=0?'+':''}${df.toFixed(2)}, 上${dz>=0?'+':''}${dz.toFixed(2)})`;
  }
  const cells=[names[i],p?p[0].toFixed(3):'—',p?pFwd.toFixed(3):'—',p?p[2].toFixed(3):'—',`(${r[0].toFixed(2)}, ${rFwd.toFixed(2)}, ${r[2].toFixed(2)})`,note];
  for(const text of cells){const td=root.document.createElement('td');td.textContent=text;tr.appendChild(td);}
  tbody.appendChild(tr);
 }
}
async function postCalibration(body){
 if(calibrationPending)return;
 calibrationPending=true;
 const msg=$('h1-cal-message');
 if(msg){msg.dataset.sticky='1';msg.textContent='正在提交标定并热更新…';}
 renderFour();
 try{
  const started=nowMs();
  const response=await root.fetch('/v2/mocap/preview/calibration',{
   method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),
   cache:'no-store',signal:AbortSignal.timeout(3000)
  });
  const value=await response.json();
  if(!response.ok)throw Error(value.error||'标定失败');
  liveSnapshot=value;liveStartedAt=started;
  if(msg){delete msg.dataset.sticky;msg.textContent='已应用并保存：'+(value.h1_calibration&&value.h1_calibration.last_note||'完成')+'（不授予电机许可）';}
 }catch(err){
  if(msg){msg.textContent='标定失败：'+(err.message||'未知错误');}
 }finally{
  calibrationPending=false;renderFour();
 }
}
if($('h1-cal-stand'))$('h1-cal-stand').addEventListener('click',async()=>{
 if(calibrationPending)return;
 const payload={
  action:'auto_stand',
  auto_waist_yaw:Boolean($('h1-opt-yaw')&&$('h1-opt-yaw').checked),
  auto_scale:Boolean($('h1-opt-scale')&&$('h1-opt-scale').checked),
  calibrate_wrists:Boolean($('h1-opt-wrists')&&$('h1-opt-wrists').checked),
  tracker_layout:$('h1-cal-layout')?$('h1-cal-layout').value:'true_five_point'
 };
 if($('h1-opt-countdown')&&$('h1-opt-countdown').checked){
  calibrationPending=true;renderFour();
  for(let sec=3;sec>=1;sec--){
   if($('h1-cal-message'))$('h1-cal-message').textContent=`请放下鼠标、双臂自然垂下正视前方… ${sec} 秒后自动采集`;
   await new Promise(r=>root.setTimeout(r,1000));
  }
  calibrationPending=false;
 }
 await postCalibration(payload);
});
if($('h1-cal-adjust'))$('h1-cal-adjust').addEventListener('click',async()=>{
 const yaw=Number($('h1-cal-yaw')?$('h1-cal-yaw').value:0);
 const floor=Number($('h1-cal-floor')?$('h1-cal-floor').value:0);
 const scaleText=$('h1-cal-scale')?$('h1-cal-scale').value.trim():'';
 const scale=scaleText?Number(scaleText):null;
 if(!Number.isFinite(yaw)||Math.abs(yaw)>90||!Number.isFinite(floor)||Math.abs(floor)>1||(scale!==null&&(!Number.isFinite(scale)||scale<0.5||scale>2.0))){
  if($('h1-cal-message'))$('h1-cal-message').textContent='微调参数超出有效范围';
  return;
 }
 const payload={action:'adjust',waist_yaw_trim_deg:yaw,floor_z_offset_m:floor,tracker_layout:$('h1-cal-layout')?$('h1-cal-layout').value:'true_five_point'};
 if(scale!==null)payload.scale=scale;
 await postCalibration(payload);
 if($('h1-cal-yaw'))$('h1-cal-yaw').value='0';
 if($('h1-cal-floor'))$('h1-cal-floor').value='0';
});
function renderFour(){const recording=recordingControls(liveSnapshot);$('record-start').disabled=recordingPending||!recording.start;$('record-stop').disabled=recordingPending||!recording.stop;$('record-export').disabled=recordingPending||!recording.export;$('record-state').textContent=recording.label;const raw=previewView(liveSnapshot,liveSnapshot?nowMs()-liveStartedAt:0),v=displayCalibration?calibratePreview(raw,displayCalibration):raw;$('pelvis-origin').textContent=v.pelvis;$('preview-device').textContent=v.device_id||'—';$('preview-age').textContent=v.ageMs===null?'—':v.ageMs.toFixed(1)+' ms';$('preview-reason').textContent=v.reason;$('capture-neutral').disabled=!v.available;drawFour(v);renderH1Calibration(liveSnapshot,v.available);if(v.available){const previous=currentObservation;if(!previous||previous.device_id!==v.device_id||previous.stream_id!==v.stream_id)root.document.querySelector('[data-check="sides"]').checked=false;currentObservation={preview_observation:true,field_observation_available:true,source_kind:'native',device_id:v.device_id,stream_id:v.stream_id,packet_sequence:v.packet_sequence};$('source-kind').textContent='原生 SDK · 五点预览';$('connection').textContent='已连接 · 现场预览中';$('packets').textContent='序号 '+v.packet_sequence;$('age').textContent=v.ageMs.toFixed(1)+' ms';$('tracking').textContent='五个 SDK 解剖点 · 追踪证据未验证';$('live-reasons').textContent=v.reason;const sides=root.document.querySelector('[data-check="sides"]');sides.disabled=false;$('observation-hint').textContent='可观察原生手脚左右；此观察不证明时间、外参或电机许可。';}else if(currentObservation&&currentObservation.preview_observation){currentObservation=null;const sides=root.document.querySelector('[data-check="sides"]');sides.disabled=true;sides.checked=false;$('source-kind').textContent='原生 SDK · 预览已失效';$('connection').textContent='未连接 / 已失效';$('packets').textContent='—';$('age').textContent='—';$('tracking').textContent='未知';$('live-reasons').textContent=v.reason;$('observation-hint').textContent='现场预览无效，左右观察项已清空。';}}
async function refreshFour(){const started=nowMs();try{const r=await root.fetch('/v2/mocap/preview',{cache:'no-store',signal:AbortSignal.timeout(1000)});if(!r.ok)throw Error('现场预览不可用 (HTTP '+r.status+')');const value=await r.json();if(!recordingPending&&started>=liveStartedAt){liveSnapshot=value;liveStartedAt=started;}}catch(_){if(!recordingPending&&started>=liveStartedAt)liveSnapshot=null;}renderFour();root.setTimeout(refreshFour,100);}
root.setInterval(renderFour,50);
function renderQ1(){const v=q1View(q1Snapshot,q1Snapshot?nowMs()-q1StartedAt:0);$('q1-connected').textContent=v.available?'已连接 · 只读':'未连接 / 已失效';$('q1-age').textContent=v.ageMs===null?'—':v.ageMs.toFixed(0)+' ms';$('q1-time').textContent=v.timeVerified?'SDK 测量时间已验证':'SDK 测量时间未验证';$('q1-native').textContent=v.available?'22 关节实测':'—';$('q1-receipt-age').textContent=v.jointAgeMs==null?'未知':v.jointAgeMs.toFixed(1)+' ms';$('q1-reason').textContent=v.reason;$('q1-imu').textContent=v.imu?JSON.stringify(v.imu):'IMU 尚无有效数据';const rows=$('q1-joints');rows.replaceChildren();for(const joint of v.joints){const row=root.document.createElement('tr');for(const value of [joint.name,joint.q.toFixed(4),joint.qd.toFixed(4),joint.effort.toFixed(3),joint.temperature.toFixed(1)]){const cell=root.document.createElement('td');cell.textContent=value;row.appendChild(cell);}rows.appendChild(row);}}
async function refreshQ1(){const started=nowMs();try{const r=await root.fetch('/v1/q1/feedback',{cache:'no-store',signal:AbortSignal.timeout(1000)});if(!r.ok)throw Error('Q1 反馈不可用');q1Snapshot=await r.json();q1StartedAt=started;}catch(_){q1Snapshot=null;}renderQ1();root.setTimeout(refreshQ1,500);}
root.setInterval(renderQ1,100);

$('clear').addEventListener('click',()=>{if(!root.confirm('清空当前浏览器中的标定草稿？已导出的文件不受影响。'))return;try{root.localStorage.removeItem(KEY);form.reset();for(const e of root.document.querySelectorAll('[data-check]'))e.checked=false;message.textContent='草稿已清空。';}catch(_){message.textContent='浏览器拒绝清空本地存储。';}});
$('copy').addEventListener('click',async()=>{try{await root.navigator.clipboard.writeText($('commands').textContent);$('copy-message').textContent='命令已复制；执行前替换真实设备 ID。';}catch(_){$('copy-message').textContent='浏览器不允许复制，请手动选中上方命令。';}});
async function refresh(){if(liveSnapshot&&previewView(liveSnapshot,nowMs()-liveStartedAt).available){root.setTimeout(refresh,1000);return;}try{const r=await fetch('/v1/inputs/mocap/state',{cache:'no-store',signal:AbortSignal.timeout(1800)});if(!r.ok)throw new Error(`接收状态请求失败 (${r.status})`);const v=snapshot(await r.json());const previousObservation=currentObservation;currentObservation=v;$('source-kind').textContent=v.source;const sides=root.document.querySelector('[data-check="sides"]');sides.disabled=!v.field_observation_available;if(sides.disabled||!previousObservation||previousObservation.device_id!==v.device_id||previousObservation.stream_id!==v.stream_id)sides.checked=false;$('observation-hint').textContent=v.field_observation_available?'已收到现场原生 Body，可人工观察左右槽位；追踪/外参仍未验证。':'当前不是现场原生 Body，观察项不可计入。';$('connection').textContent=v.connection;$('packets').textContent=v.packets;$('age').textContent=v.age;$('tracking').textContent=v.tracking;$('live-reasons').textContent=v.reasons;}catch(err){currentObservation=null;$('source-kind').textContent='未知 · 非现场采集';const sides=root.document.querySelector('[data-check="sides"]');sides.disabled=true;sides.checked=false;$('observation-hint').textContent='现场观察项需接收到原生 Body 数据。';$('connection').textContent='接收端不可用';$('packets').textContent='—';$('age').textContent='—';$('tracking').textContent='未知';$('live-reasons').textContent=`${err.message}。可先完成配对和草稿；启动本机链路后自动更新。`;}root.setTimeout(refresh,1000);}
refresh();refreshFour();refreshQ1();
})(typeof globalThis!=='undefined'?globalThis:this);

'use strict';
const assert=require('node:assert/strict');
const vm=require('node:vm');
const fs=require('node:fs');
class Element {
 constructor(id='',tag='div'){this.id=id;this.tagName=tag;this.value='';this.textContent='';this.disabled=true;this.children=[];this.handlers={};this.content='test-token';}
 addEventListener(event,fn){(this.handlers[event]??=[]).push(fn);}
 dispatch(event,detail={}){return Promise.all((this.handlers[event]||[]).map(fn=>fn({preventDefault(){},pointerId:1,...detail})));}
 replaceChildren(){this.children=[];this.value='';}
 appendChild(e){this.children.push(e);if(e.tagName==='option'&&!this.value)this.value=e.value;}
 setPointerCapture(){}
 getContext(){return canvasContext;}
}
const draws=[];const canvasContext={clearRect:()=>draws.push('clear'),fillRect(){},fillText(){},beginPath(){},arc:()=>draws.push('point'),fill(){}};
const ids=[...fs.readFileSync('console-web/src/blinkmorph.html','utf8').matchAll(/id="([^"]+)"/g)].map(m=>m[1]);
const elements=Object.fromEntries(ids.map(id=>[id,new Element(id)]));elements.mode.value='motion';
const document=new Element();document.getElementById=id=>elements[id];document.querySelector=()=>new Element();document.createElement=tag=>new Element('',tag);document.hidden=false;
const timers=[],intervals=[],requests=[];let sequence=0,stateOnline=true,processFailure=false,picoOnline=true,localMs=0,inputReleaseChangesGeneration=false,forceHeartbeatConflict=false;
let recoveryState={status:'idle',message:'尚未请求恢复'},recoveryServerOnline=true,requiredToken='test-token';
let debugEnabled=false, rejectStandingPose=false;
const managed={sdk:{running:true,process:{pid:10}},policy:{running:true,process:{pid:11}},console:{running:true,process:{pid:12}}};
let picoState={schema:'embodied.mocap.state/v2',input_valid:true,source_kind:'synthetic',source_id:'fixture',device_id:'NO-DEVICE',stream_id:'stream',calibration_id:'fixture-cal',calibration_hash:'hash',calibration_epoch:'1',calibration_status:'synthetic_fixture',calibration_invalidated:false,receiver_monotonic_ns:'1000000000',clock_valid_until_receiver_ns:'10000000000',reason:'valid',latest:{source_kind:'synthetic',source_id:'fixture',device_id:'NO-DEVICE',stream_id:'stream',calibration_id:'fixture-cal',calibration_hash:'hash',calibration_epoch:'1',packet_sequence:'1',verified_at_receiver_ns:'990000000',valid_until_receiver_ns:'1100000000',slots:[0,7,8,20,21],positions_m:[[0,1,0],[-0.2,0,0],[0.2,0,0],[-0.4,1.1,0],[0.4,1.1,0]],quaternions_wxyz:Array.from({length:5},()=>[1,0,0,0])}};
const snapshot={runtime_diagnostics:{execution_identity:{runtime_session:'runtime-boot',highest_control_epoch:'9007199254740993',active_control_epoch:null}},connected:true,mode:'motion',generation:0,phase:'idle',task:null,models:[{id:'model',available:true}],motion_clips:[{id:'clip',label:'合成片段',available:true}],verified_configs:[{id:'verified',model_id:'model',valid:true,digest:'sha256:fixture'}],source:{kind:'mock',connected:true,receive_age_ms:1},latest_inference:{status:'complete',inference_ms:2.5},metrics:{published:12,inference_ms:2.5},blockers:[]};
async function fetch(path,options={}){
 const body=options.body?JSON.parse(options.body):null;requests.push({path,body,headers:options.headers});
 const response=(status,v)=>({ok:status<400,status,json:async()=>v});
 if(path==='/blinkmorph')return {ok:true,status:200,text:async()=>`<meta name="blinkmorph-token" content="${requiredToken}">`};
 if(path.startsWith('/v1/blinkmorph/')&&options.headers['X-BlinkMorph-Token']!==requiredToken)return response(403,{error:'forbidden'});
 if(path==='/v1/blinkmorph/debug'){
  if(body) debugEnabled=body.enabled;
  return response(200,{available:true,enabled:debugEnabled,directory:'/tmp/debug/session',
    services:Object.fromEntries(['control-core','policy-runner','robot-runtime'].map(role=>[role,{state:debugEnabled?'recording':'off'}]))});
 }
 if(path==='/v1/blinkmorph/recovery'){if(!recoveryServerOnline)throw Error('HTTP reconnecting');if(body){assert.deepEqual(Object.keys(body).sort(),['client_id','request_id']);recoveryState={status:'queued',stage:'queued',request_id:body.request_id,message:'正在恢复'};return response(202,{accepted:true,recovery:recoveryState});}return response(200,recoveryState);}
 if(path==='/v1/blinkmorph/state')return stateOnline?response(200,{backend:snapshot,pico_state_url:'/v2/mocap/state'}):response(503,{error:'scheduler_lost'});
 if(path==='/v1/blinkmorph/session'){if(!requests.some(r=>r.path===path&&r!==requests.at(-1)))snapshot.generation++;return response(200,{session_id:'session',lease_ms:30000});}
 if(path==='/v1/blinkmorph/commands'){
  assert.equal(body.session_id,'shared-console');assert.equal(body.expected_generation,snapshot.generation);
  if(rejectStandingPose&&body.command.kind==='stand_up')return response(409,{error:'standing_pose_outside_half_squat_window:'+JSON.stringify({frame:117,reference_kind:'seated',joints:[{name:'left_hip_pitch_joint',actual_rad:-1.697,reference_rad:-1.148,difference_rad:.549,limit_rad:.35}],joint_count:1,gravity_matches:true})});
  if(forceHeartbeatConflict&&body.command.kind==='operator_input'&&body.command.held){forceHeartbeatConflict=false;snapshot.phase='fault';snapshot.blockers=['fixture_sdk_send_failure'];snapshot.generation++;sequence=body.command.sequence;return response(409,{error:'generation_conflict'});}
  if(body.command.kind==='operator_input'){assert.equal(body.command.sequence,++sequence);if(inputReleaseChangesGeneration&&!body.command.held){snapshot.generation++;snapshot.phase='disarmed';}}
  else if(snapshot.phase==='running'&&body.command.kind==='switch_mode'&&body.command.mode==='human_h1'){
   snapshot.generation++;snapshot.metrics.pico_trigger_state='awaiting_trigger';
  }
  else if(snapshot.phase==='running'&&snapshot.metrics.pico_trigger_state&&body.command.kind==='stop_and_stand'){
   snapshot.generation++;snapshot.mode='motion';snapshot.task='standing_neutral';snapshot.standing.stage='holding';
   snapshot.metrics.pico_trigger_state=null;
  }
  else if(snapshot.phase==='running'&&['select_motion','stop_and_stand'].includes(body.command.kind)){snapshot.generation++;}
  else {snapshot.generation++;snapshot.phase=['prepare','prepare_stand','stand_up','stop_and_stand'].includes(body.command.kind)?'ready':body.command.kind==='start'?'running':'disarmed';}
  return response(202,{receipt:{generation:snapshot.generation,phase:snapshot.phase}});
 }
 if(path==='/v1/blinkmorph/services'&&body){assert.equal(body.session_id,'shared-console');assert.ok(['sdk','policy','console'].includes(body.role));managed[body.role].running=body.action==='start';return response(202,{accepted:true});}
 if(path==='/v1/blinkmorph/services')return response(200,{roles:managed});
 if(path==='/v1/blinkmorph/processes'&&body)return processFailure?response(409,{error:'spawn_failed'}):response(200,{receipt:{phase:'running'}});
 if(path==='/v1/blinkmorph/motor-power')return response(200,{success:true,command_sent:true,axes:22,mode:body.mode,damping:body.mode==='damped'?5:0,feedback_continues:true});
 if(path==='/v1/blinkmorph/processes')return response(200,{profiles:[{profile:'record',enabled:true,phase:'stopped',source_kind:'synthetic'}]});
 if(path==='/v2/mocap/preview/reconnect')return response(200,{schema:'embodied.mocap.preview/v1',motor_permission:false,teleop_ready:false});
 if(path==='/v2/mocap/state')return picoOnline?response(200,picoState):response(503,{error:'receiver_offline'});
 throw Error('unexpected URL '+path);
}
const root=new Element();Object.assign(root,{document,fetch,confirm:()=>true,crypto:process.argv.includes('--insecure-http')?{getRandomValues:array=>require('node:crypto').webcrypto.getRandomValues(array)}:{randomUUID:()=>String(requests.length)},AbortSignal,Date,JSON,performance:{now:()=>localMs},setTimeout:(fn,ms)=>timers.push({fn,ms}),setInterval:(fn,ms)=>intervals.push({fn,ms})});
vm.createContext(root);vm.runInContext(fs.readFileSync('console-web/src/components/blinkmorph.js','utf8'),root);
const flush=async()=>{for(let i=0;i<5;i++)await new Promise(setImmediate);};
(async()=>{
 await flush();
 const reconnectBefore=requests.filter(r=>r.body?.command).length;
 await elements['pico-reconnect'].dispatch('click');await flush();
 assert.equal(requests.filter(r=>r.path==='/v2/mocap/preview/reconnect').length,1);
 assert.equal(requests.filter(r=>r.body?.command).length,reconnectBefore);
 assert.equal(elements.stop.disabled,false);
 assert.match(elements['pico-reconnect-status'].textContent,/等待新的五点/);
 snapshot.standing={available:true,stage:'idle',measured_neutral:false};await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements['debug-enabled'].disabled,false);
 elements['debug-enabled'].checked=true;
 await elements['debug-enabled'].dispatch('change');
 assert.deepEqual(requests.filter(r=>r.path==='/v1/blinkmorph/debug'&&r.body).at(-1).body,{enabled:true});
 assert.match(elements['debug-status'].textContent,/SDK 记录中/);
 assert.equal(elements['debug-copy-path'].title,'/tmp/debug/session');
 assert.equal(requests.filter(r=>r.path==='/v1/blinkmorph/commands').length,0);
 assert.equal(elements['stand-up'].disabled,false);assert.equal(elements.start.disabled,true);
 assert.equal(elements['enable-control'].disabled,false);
 const enableBegin=requests.length;await elements['enable-control'].dispatch('click');await flush();
 const enabling=requests.slice(enableBegin).filter(r=>r.body?.command).map(r=>r.body.command);
 assert.deepEqual(enabling.map(c=>c.kind),['prepare_stand']);
 assert.ok(!enabling.some(c=>c.kind==='start'||c.kind==='operator_input'&&c.held));
 assert.equal(snapshot.phase,'ready');assert.equal(elements['enable-control'].disabled,true);
 rejectStandingPose=true;
 const beforeRejectedStand=requests.length;
 await elements['stand-up'].dispatch('click');await flush();
 assert.match(elements['operation-message'].textContent,/坐姿参考第 117 帧）\n左髋俯仰.*0\.549 rad.*0\.350 rad/);
 assert.equal(snapshot.phase,'ready');
 assert.deepEqual(requests.slice(beforeRejectedStand).filter(r=>r.body?.command).map(r=>r.body.command.kind),['stand_up']);
 rejectStandingPose=false;
 await elements['stand-up'].dispatch('click');await flush();
 const kinds=requests.filter(r=>r.body?.command).map(r=>r.body.command.kind);
 assert.ok(kinds.indexOf('stand_up')>=0);assert.ok(kinds.lastIndexOf('start')>kinds.indexOf('stand_up'));
 assert.equal(requests.filter(r=>r.body?.command?.kind==='operator_input').length,0);
 snapshot.standing={available:true,stage:'recovery',measured_neutral:true};snapshot.phase='running';await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements.start.disabled,true,'recovery must not be mistaken for holding, even with an old measured flag');
 snapshot.standing={available:true,stage:'holding',measured_neutral:false};await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements.start.disabled,false,'holding is sufficient without precise neutral confirmation');
 const playBegin=requests.length;await elements.start.dispatch('click');await flush();
 const play=requests.slice(playBegin).filter(r=>r.body?.command).map(r=>r.body.command);
 assert.ok(play.some(c=>c.kind==='select_motion'));assert.ok(!play.some(c=>['prepare','stop','start'].includes(c.kind)||c.kind==='operator_input'&&!c.held));
 const neutralBegin=requests.length;await elements['stop-and-stand'].dispatch('click');await flush();
 const neutral=requests.slice(neutralBegin).filter(r=>r.body?.command).map(r=>r.body.command);
 assert.ok(neutral.some(c=>c.kind==='stop_and_stand'));assert.ok(!neutral.some(c=>['stop','prepare','cancel'].includes(c.kind)||c.kind==='operator_input'&&!c.held));
 const beforeTeleop=requests.length;
 elements.mode.value='human_h1';await elements.mode.dispatch('change');await flush();
 assert.equal(requests.length,beforeTeleop,'selecting a mode must leave standing active');
 snapshot.runtime_diagnostics.human_h1_transition_configured=true;
 await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements.start.disabled,true,'synthetic pose is never available for live control');
 const originalPico=picoState;
 picoState={...picoState,source_kind:'native',calibration_status:'verified',native_deadman_authorized:false,
  latest:{...picoState.latest,source_kind:'native',native_deadman_released:true}};
 await timers.find(t=>t.ms===100).fn();await flush();
 assert.equal(elements.start.disabled,false);
 const sourceKeys=['input_profile','source_id','device_id','stream_id','calibration_id','calibration_hash','calibration_epoch'];
 snapshot.runtime_diagnostics.human_h1_source=Object.fromEntries(sourceKeys.map(key=>[key,picoState.latest[key]??picoState[key]]));
 snapshot.runtime_diagnostics.human_h1_source.calibration_epoch='1795091459106368803';
 picoState.calibration_epoch='1795091459106368803';picoState.latest.calibration_epoch=picoState.calibration_epoch;
 await timers.find(t=>t.ms===1500).fn();await timers.find(t=>t.ms===100).fn();await flush();
 assert.equal(elements.start.disabled,false,'decimal u64 calibration epoch must match exactly');
 snapshot.runtime_diagnostics.human_h1_source.stream_id='previous-stream';
 await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements.start.disabled,true,'new flow waits for actual runtime binding');
 assert.match(elements['mode-description'].textContent,/自动更新绑定/);
 snapshot.runtime_diagnostics.human_h1_source.stream_id=picoState.latest.stream_id;
 await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements.start.disabled,false);
 await elements.start.dispatch('click');await flush();
 assert.deepEqual(requests.slice(beforeTeleop).filter(r=>r.body?.command).map(r=>r.body.command),[{kind:'switch_mode',mode:'human_h1'}]);
 assert.equal(snapshot.phase,'running');
 assert.equal(snapshot.mode,'motion','arming keeps the standing model active');
 assert.match(elements['mode-description'].textContent,/已待命.*右手扳机/);
 assert.equal(elements.start.disabled,true);
 snapshot.mode='human_h1';snapshot.task='human_h1';snapshot.standing.stage='idle';
 snapshot.metrics.pico_trigger_state='following';
 await timers.find(t=>t.ms===1500).fn();await flush();
 assert.match(elements['mode-description'].textContent,/跟随中/);
 snapshot.mode='motion';snapshot.task='human_h1_hold';snapshot.metrics.pico_trigger_state='holding';
 await timers.find(t=>t.ms===1500).fn();await flush();
 assert.match(elements['mode-description'].textContent,/定格人体姿态.*持续平衡/);
 await elements['stop-and-stand'].dispatch('click');await flush();
 assert.equal(snapshot.mode,'motion');assert.equal(snapshot.phase,'running');
 elements.mode.value='motion';await elements.mode.dispatch('change');
 picoState=originalPico;await timers.find(t=>t.ms===100).fn();await flush();
 const beforeBlur=requests.length;
 await root.dispatch('blur');document.hidden=true;await document.dispatch('visibilitychange');await root.dispatch('pagehide');await flush();
 assert.equal(requests.length,beforeBlur,'browser lifecycle must send no control commands');
 await elements.stop.dispatch('click');await flush();assert.equal(requests.filter(r=>r.path==='/v1/blinkmorph/motor-power').length,1);assert.match(elements['operation-message'].textContent,/全22轴 stiffness=0、damping=0/);await elements['damped-stop'].dispatch('click');await flush();assert.equal(requests.filter(r=>r.path==='/v1/blinkmorph/motor-power').at(-1).body.mode,'damped');assert.match(elements['operation-message'].textContent,/damping=5/);
 assert.equal(requests.filter(r=>r.path==='/v1/blinkmorph/session').length,0);
 assert.equal(requests.filter(r=>r.body?.command?.kind==='operator_input').length,0);
 const newest=snapshot.generation;snapshot.generation=0;await timers.find(t=>t.ms===1500).fn();await flush();assert.equal(elements.generation.textContent,String(newest),'late state reads cannot regress command generation');snapshot.generation=newest;
 snapshot.runtime_read_only=true;snapshot.execution_available=false;await timers.find(t=>t.ms===1500).fn();await flush();
 for(const id of ['enable-control','stand-up','start','stop-and-stand'])assert.equal(elements[id].disabled,true);
 snapshot.runtime_read_only=false;snapshot.execution_available=false;snapshot.standing={available:true,stage:'holding',measured_neutral:true};await timers.find(t=>t.ms===1500).fn();await flush();assert.equal(elements.start.disabled,true,'holding cannot bypass invalid execution chain');
 const beforeLoss=requests.filter(r=>r.body?.command).length;stateOnline=false;await timers.find(t=>t.ms===1500).fn();await flush();assert.equal(elements.start.disabled,true);assert.equal(requests.filter(r=>r.body?.command).length,beforeLoss,'network loss must not cancel onboard control');
 // Recovery stays available even when the normal scheduler/execution controls fail.
 stateOnline=true;snapshot.phase='fault';snapshot.execution_available=false;snapshot.blockers=['q1_finite_exit_source_or_sdk_budget_expired'];
 await timers.find(t=>t.ms===1500).fn();await flush();assert.equal(elements['recover-control'].disabled,false);
 const recoveryBegin=requests.length;await elements['recover-control'].dispatch('click');await flush();
 assert.equal(elements['recover-control'].disabled,true);assert.equal(elements['enable-control'].disabled,true);
 await elements['recover-control'].dispatch('click');assert.equal(requests.slice(recoveryBegin).filter(r=>r.path==='/v1/blinkmorph/recovery'&&r.body).length,1,'duplicate click cannot restart twice');
 recoveryServerOnline=false;stateOnline=false;await timers.find(t=>t.ms===2000).fn();await flush();
 assert.match(elements['recovery-status'].textContent,/等待页面服务重新连接/);assert.equal(elements['recover-control'].disabled,true);
 recoveryServerOnline=true;stateOnline=true;requiredToken='new-server-token';
 snapshot.phase='disarmed';snapshot.task=null;snapshot.blockers=['q1_hoisted_sdk_numeric_temperature_or_physical_range'];snapshot.execution_available=false;snapshot.generation=0;snapshot.standing={available:true,stage:'idle',measured_neutral:false};
 snapshot.runtime_diagnostics.over_temperature=[
  {joint:'left_hip_pitch_joint',reading_raw:67,limit_raw:65},
  {joint:'right_hip_pitch_joint',reading_raw:73,limit_raw:65},
 ];
 snapshot.metrics.inference_service={connected:true,instance_id:'new-service',model_loaded:true,warmup_completed:true,sdk_binding_validated:true,preview_ready:false};
 recoveryState={status:'succeeded',stage:'complete',message:'服务已恢复'};
 await timers.find(t=>t.ms===2000).fn();await flush();
 assert.ok(requests.slice(recoveryBegin).some(r=>r.path==='/blinkmorph'),'fetch fresh page token after the server restarts');
 assert.equal(elements['recover-control'].disabled,false);assert.equal(elements['enable-control'].disabled,true);assert.equal(elements['stand-up'].disabled,true);
 assert.match(elements['operation-message'].textContent,/服务已恢复/);
 assert.equal(elements['recovery-status'].textContent,'服务已恢复 · 动作仍受限');
 assert.match(elements['temperature-blockers'].textContent,/左髋俯仰 67，上限 65\n右髋俯仰 73，上限 65/);
 snapshot.runtime_diagnostics.over_temperature=[];snapshot.blockers=[];snapshot.execution_available=true;
 snapshot.metrics.inference_service.preview_ready=true;
 await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements['recovery-status'].textContent,'服务已恢复 · 动作执行条件正常');
 assert.equal(elements['temperature-blockers'].hidden,true);
 assert.equal(elements['enable-control'].disabled,false);assert.equal(elements['stand-up'].disabled,false);assert.equal(elements.start.disabled,true);
 assert.equal(requests.slice(recoveryBegin).filter(r=>r.body?.command).length,0,'recovery must not send stand/start/permit/old motion commands');
 await elements['recover-control'].dispatch('click');await flush();recoveryState={status:'failed',error:'invalid_sensor',message:'failed'};
 snapshot.phase='fault';snapshot.execution_available=false;await timers.find(t=>t.ms===2000).fn();await flush();
 assert.match(elements['recovery-status'].textContent,/invalid_sensor/);assert.equal(elements['recover-control'].disabled,false);assert.equal(elements['enable-control'].disabled,true);
 // A stale motion request must never be replayed on the new server after token refresh.
 recoveryState={status:'succeeded',message:'恢复完成'};snapshot.phase='disarmed';snapshot.execution_available=true;snapshot.generation=0;snapshot.standing={available:true,stage:'idle',measured_neutral:false};
 await timers.find(t=>t.ms===2000).fn();await timers.find(t=>t.ms===1500).fn();await flush();
 requiredToken='third-server-token';const staleBegin=requests.length;
 await elements['enable-control'].dispatch('click');await flush();
 assert.equal(snapshot.phase,'disarmed','old enable must not execute after a server restart');
 assert.equal(requests.slice(staleBegin).filter(r=>r.body?.command).length,1,'no automatic POST replay');
 console.log('PASS Controller actions plus fault recovery, duplicate suppression, restart reconnection and no automatic motion');
})().catch(e=>{console.error(e);process.exitCode=1;});

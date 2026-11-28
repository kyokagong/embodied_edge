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
const timers=[],intervals=[],requests=[];let sequence=0,stateOnline=true,processFailure=false,picoOnline=true,localMs=0,inputReleaseChangesGeneration=false;
const managed={sdk:{running:true,process:{pid:10}},policy:{running:true,process:{pid:11}},console:{running:true,process:{pid:12}}};
let picoState={schema:'embodied.mocap.state/v2',input_valid:true,source_kind:'synthetic',source_id:'fixture',device_id:'NO-DEVICE',stream_id:'stream',calibration_id:'fixture-cal',calibration_hash:'hash',calibration_epoch:'1',calibration_status:'synthetic_fixture',calibration_invalidated:false,receiver_monotonic_ns:'1000000000',clock_valid_until_receiver_ns:'10000000000',reason:'valid',latest:{source_kind:'synthetic',source_id:'fixture',device_id:'NO-DEVICE',stream_id:'stream',calibration_id:'fixture-cal',calibration_hash:'hash',calibration_epoch:'1',packet_sequence:'1',verified_at_receiver_ns:'990000000',valid_until_receiver_ns:'1100000000',slots:[0,7,8,20,21],positions_m:[[0,1,0],[-0.2,0,0],[0.2,0,0],[-0.4,1.1,0],[0.4,1.1,0]],quaternions_wxyz:Array.from({length:5},()=>[1,0,0,0])}};
const snapshot={runtime_diagnostics:{execution_identity:{runtime_session:'runtime-boot',highest_control_epoch:'9007199254740993',active_control_epoch:null}},connected:true,generation:0,phase:'idle',task:null,models:[{id:'model',available:true}],motion_clips:[{id:'clip',label:'合成片段',available:true}],verified_configs:[{id:'verified',model_id:'model',valid:true,digest:'sha256:fixture'}],source:{kind:'mock',connected:true,receive_age_ms:1},latest_inference:{status:'complete',inference_ms:2.5},metrics:{published:12,inference_ms:2.5},blockers:[]};
async function fetch(path,options={}){
 const body=options.body?JSON.parse(options.body):null;requests.push({path,body,headers:options.headers});
 const response=(status,v)=>({ok:status<400,status,json:async()=>v});
 if(path==='/v1/blinkmorph/state')return stateOnline?response(200,{backend:snapshot,pico_state_url:'/v2/mocap/state'}):response(503,{error:'scheduler_lost'});
 if(path==='/v1/blinkmorph/session'){if(!requests.some(r=>r.path===path&&r!==requests.at(-1)))snapshot.generation++;return response(200,{session_id:'session',lease_ms:30000});}
 if(path==='/v1/blinkmorph/commands'){
  assert.equal(body.session_id,'session');assert.equal(body.expected_generation,snapshot.generation);
  if(body.command.kind==='operator_input'){assert.equal(body.command.sequence,++sequence);if(inputReleaseChangesGeneration&&!body.command.held){snapshot.generation++;snapshot.phase='disarmed';}}
  else if(body.command.kind==='start_collection'){snapshot.generation++;snapshot.metrics.collection={status:'recording',collection_id:'sample'};}
  else {if(body.command.kind==='switch_mode')snapshot.mode=body.command.mode;snapshot.generation++;snapshot.phase=['prepare','stand_up','stop_and_stand'].includes(body.command.kind)?'ready':body.command.kind==='start'?'running':'disarmed';}
  return response(202,{receipt:{generation:snapshot.generation,phase:snapshot.phase}});
 }
 if(path==='/v1/blinkmorph/services'&&body){assert.equal(body.session_id,'session');assert.ok(['sdk','policy','console'].includes(body.role));managed[body.role].running=body.action==='start';return response(202,{accepted:true});}
 if(path==='/v1/blinkmorph/services')return response(200,{roles:managed});
 if(path==='/v1/blinkmorph/processes'&&body)return processFailure?response(409,{error:'spawn_failed'}):response(200,{receipt:{phase:'running'}});
 if(path==='/v1/blinkmorph/processes')return response(200,{profiles:[{profile:'record',enabled:true,phase:'stopped',source_kind:'synthetic'}]});
 if(path==='/v2/mocap/state')return picoOnline?response(200,picoState):response(503,{error:'receiver_offline'});
 throw Error('unexpected URL '+path);
}
const root=new Element();Object.assign(root,{document,fetch,crypto:process.argv.includes('--insecure-http')?{getRandomValues:array=>require('node:crypto').webcrypto.getRandomValues(array)}:{randomUUID:()=>String(requests.length)},AbortSignal,Date,JSON,performance:{now:()=>localMs},setTimeout:(fn,ms)=>timers.push({fn,ms}),setInterval:(fn,ms)=>intervals.push({fn,ms})});
vm.createContext(root);vm.runInContext(fs.readFileSync('console-web/src/components/blinkmorph.js','utf8'),root);
const flush=async()=>{for(let i=0;i<5;i++)await new Promise(setImmediate);};
(async()=>{
 await flush();snapshot.standing={available:true,stage:'idle',measured_neutral:false};await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements['stand-up'].disabled,false);assert.equal(elements.start.disabled,true);
 await elements['stand-up'].dispatch('click');await flush();
 const kinds=requests.filter(r=>r.body?.command).map(r=>r.body.command.kind);
 assert.ok(kinds.indexOf('stand_up')>=0);assert.ok(kinds.lastIndexOf('start')>kinds.indexOf('stand_up'));
 assert.equal(requests.filter(r=>r.body?.command?.kind==='operator_input').at(-1).body.command.held,true);
 snapshot.standing={available:true,stage:'holding_neutral_observed',measured_neutral:false};snapshot.phase='running';await timers.find(t=>t.ms===1500).fn();await flush();
 assert.equal(elements.start.disabled,false);
 await elements.start.dispatch('click');await flush();
 const play=requests.filter(r=>r.body?.command).map(r=>r.body.command.kind);
 assert.ok(play.lastIndexOf('select_motion')<play.lastIndexOf('prepare'));assert.ok(play.lastIndexOf('prepare')<play.lastIndexOf('start'));
 await elements['stop-and-stand'].dispatch('click');await flush();assert.ok(requests.some(r=>r.body?.command?.kind==='stop_and_stand'));
 await elements.stop.dispatch('click');await flush();assert.equal(requests.filter(r=>r.body?.command).at(-1).body.command.kind,'stop');
 await root.dispatch('blur');await flush();assert.equal(requests.filter(r=>r.body?.command?.kind==='operator_input').at(-1).body.command.held,false);
 const newest=snapshot.generation;snapshot.generation=0;await timers.find(t=>t.ms===1500).fn();await flush();assert.equal(elements.generation.textContent,String(newest),'late state reads cannot regress command generation');snapshot.generation=newest;
 snapshot.phase='disarmed';elements.mode.value='human_h1';await elements.mode.dispatch('change');await flush();
 assert.equal(snapshot.mode,'human_h1');assert.equal(elements.clip.disabled,true);assert.equal(elements.start.textContent,'开始遥操并采集');
 elements['collection-name'].value='测试采集';const mark=requests.length;
 await elements.start.dispatch('click');await flush();
 const teleop=requests.slice(mark).filter(r=>r.body?.command).map(r=>r.body.command.kind);
 assert.ok(teleop.includes('prepare'));assert.ok(teleop.includes('start_collection'));assert.ok(teleop.includes('start'));
 assert.ok(!teleop.includes('select_motion'));assert.ok(teleop.indexOf('start_collection')<teleop.indexOf('start'));
 snapshot.runtime_read_only=true;snapshot.execution_available=false;await timers.find(t=>t.ms===1500).fn();await flush();
 for(const id of ['stand-up','start','stop-and-stand'])assert.equal(elements[id].disabled,true);
 stateOnline=false;await timers.find(t=>t.ms===1500).fn();await flush();assert.equal(elements.start.disabled,true);
 console.log('PASS dual mode / PICO collection and Controller one-click stand/play/neutral, disable, blur and unavailable states');
})().catch(e=>{console.error(e);process.exitCode=1;});

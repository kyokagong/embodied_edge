'use strict';
const assert=require('node:assert/strict');
const vm=require('node:vm');
const fs=require('node:fs');
class Element {
 constructor(id='',tag='div'){this.id=id;this.tagName=tag;this.value='';this.textContent='';this.disabled=true;this.children=[];this.handlers={};this.content='test-token';}
 addEventListener(event,fn){(this.handlers[event]??=[]).push(fn);}
 dispatch(event,detail={}){return Promise.all((this.handlers[event]||[]).map(fn=>fn({preventDefault(){},pointerId:1,...detail})));}
 replaceChildren(...nodes){this.children=[];this.value='';for(const n of nodes)this.appendChild(n);}
 append(...nodes){for(const n of nodes)this.appendChild(n);}
 get options(){return this.children;}
 setAttribute(k,v){(this.attributes??={})[k]=String(v);}
 getAttribute(k){return this.attributes?.[k];}
 appendChild(e){this.children.push(e);if(e.tagName==='option'&&!this.value)this.value=e.value;}
 setPointerCapture(){}
 getContext(){return canvasContext;}
}
const draws=[];const canvasContext={clearRect:()=>draws.push('clear'),fillRect(){},fillText(){},beginPath(){},arc:()=>draws.push('point'),fill(){}};
const ids=[...fs.readFileSync('console-web/src/blinkmorph.html','utf8').matchAll(/id="([^"]+)"/g)].map(m=>m[1]);
const elements=Object.fromEntries(ids.map(id=>[id,new Element(id)]));elements.mode.value='motion';
const document=new Element();document.getElementById=id=>elements[id];document.querySelector=()=>new Element();document.createElement=tag=>new Element('',tag);document.hidden=false;

document.querySelectorAll=()=>[];elements.mode.children=[Object.assign(new Element('','option'),{value:'motion'}),Object.assign(new Element('','option'),{value:'human_h1'})];
const timers=[],intervals=[],requests=[];let localMs=0;
const backend={connected:true,runtime_read_only:true,execution_available:false,phase:'disarmed',generation:0,mode:'motion',task:'clip',selected_model:'model',config_id:'verified',models:[{id:'model',available:true}],motion_clips:[{id:'clip',label:'参考动作',available:true}],verified_configs:[{id:'verified',model_id:'model',valid:true,digest:'f'.repeat(64)}],source:{kind:'hardware',connected:true,receive_age_ms:5},runtime_diagnostics:{feedback_age_ms:5,execution_scope:{kind:'preview'}},standing:{available:false,stage:'unavailable'},blockers:['execution_not_authorized_use_preview'],metrics:{robot:{id:'bumi',label:'Bumi',joint_count:21},preview_tasks:true,published:0,modes:[{id:'motion',available:true},{id:'human_h1',available:false,reason:'human_h1_model_unavailable_for_bumi'}],capabilities:{preview_tasks:true,pico:false,recovery:false,service_management:false},joint_names:Array.from({length:21},(_,i)=>'joint-'+i),policy_to_hardware:Array.from({length:21},(_,i)=>i),feedback:{runtime_session:'fixture',feedback:{sequence:1,motors:Array.from({length:21},()=>({pos:.25,vel:0,tau:0,temperature:30,error:0}))}},preview:{status:'running',sequence:1,inference_ms:.4},inference_service:{connected:true,model_loaded:true,warmup_completed:true,model_id:'model',instance_id:'fixture',pid:123,engine:'onnx',model_contract:'reference-v1'}},latest_inference:{status:'complete',preview_mode:true,inference_ms:.4,native_goal_rad:Array(21).fill(.5)}};
async function fetch(path,options={}){
 const body=options.body?JSON.parse(options.body):null;requests.push({path,body});
 const response=(status,value)=>({ok:status<400,status,json:async()=>value});
 if(path==='/v1/blinkmorph/state')return response(200,{backend:JSON.parse(JSON.stringify(backend))});
 if(path==='/v1/blinkmorph/commands'){
  assert.equal(body.expected_generation,backend.generation);
  assert.ok(['select_motion','prepare','preview','cancel','switch_mode'].includes(body.command.kind),'only software task commands');
  backend.generation++;backend.phase=body.command.kind==='prepare'?'ready':body.command.kind==='preview'?'previewing':'disarmed';
  return response(202,{receipt:{generation:backend.generation,phase:backend.phase,task:backend.task}});
 }
 if(path==='/v1/blinkmorph/recovery')return response(200,{status:'idle'});
 if(path==='/v1/blinkmorph/debug')return response(200,{available:false,enabled:false});
 if(path==='/v1/blinkmorph/services')return response(200,{roles:Object.fromEntries(['sdk','policy','console'].map(r=>[r,{running:true,process:{pid:123}}]))});
 if(path==='/v1/blinkmorph/processes')return response(200,{profiles:[]});
 return response(503,{error:'provider_unavailable'});
}
const root=new Element();Object.assign(root,{document,fetch,confirm:()=>{throw Error('no hardware confirmation in preview');},crypto:require('node:crypto').webcrypto,AbortSignal,Date,JSON,performance:{now:()=>localMs},setTimeout:(fn,ms)=>timers.push({fn,ms}),setInterval:(fn,ms)=>intervals.push({fn,ms})});
vm.createContext(root);vm.runInContext(fs.readFileSync('console-web/src/components/console.js','utf8'),root);vm.runInContext(fs.readFileSync('console-web/src/components/blinkmorph.js','utf8'),root);
const flush=async()=>{for(let i=0;i<10;i++)await new Promise(setImmediate);};
(async()=>{
 await flush();assert.equal(requests.filter(r=>r.body).length,0,'loading never issues a task');
 assert.equal(elements['prepare-task'].disabled,false);assert.equal(elements.mode.disabled,false);assert.equal(elements.clip.disabled,false);
 assert.equal(elements.mode.options[1].disabled,true,'unsupported mode stays visible with a reason');
 for(const id of ['enable-control','stand-up','start','stop-and-stand','stop','damped-stop'])assert.equal(elements[id].disabled,true,id);
 await elements['prepare-task'].dispatch('click');await flush();assert.equal(backend.phase,'ready');assert.equal(elements['preview-task'].disabled,false);
 await elements['preview-task'].dispatch('click');await flush();assert.equal(backend.phase,'previewing');assert.match(elements.phase.textContent,/预览/);
 await elements['cancel-task'].dispatch('click');await flush();assert.equal(backend.phase,'disarmed');
 assert.deepEqual(requests.filter(r=>r.body?.command).map(r=>r.body.command.kind),['select_motion','prepare','preview','cancel']);
 localMs=700;for(const interval of intervals.filter(i=>i.ms===50))interval.fn();
 const table=elements['telemetry-panel'].children.find(n=>n.className==='q1-telemetry-scroll').children[0];
 assert.equal(table.children[1].children.length,21);assert.equal(table.children[1].children[0].children[1].textContent,'—');
 console.log('PASS shared Controller DOM: catalog, supported modes, prepare/preview/cancel, generation, zero automatic/hardware commands, 21-axis expiry');
})().catch(e=>{console.error(e);process.exitCode=1;});

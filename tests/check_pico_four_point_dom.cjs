'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
class Element{
 constructor(){this.value='';this.disabled=false;this.checked=false;this.textContent='';this.handlers={};this.children=[];}
 click(){lastDownload=this.href;}
 remove(){}
 addEventListener(name,fn){(this.handlers[name]??=[]).push(fn);}
 appendChild(value){this.children.push(value);}replaceChildren(){this.children=[];}
 getContext(){return {clearRect(){},fillText(){},beginPath(){},arc(){},fill(){}};}
}
const html=fs.readFileSync('console-web/src/pico-setup.html','utf8');
const elements=Object.fromEntries([...html.matchAll(/id="([^"]+)"/g)].map(m=>[m[1],new Element()]));
const fields=Object.fromEntries([...html.matchAll(/name="([^"]+)"/g)].map(m=>[m[1],new Element()]));
elements['draft-form'].elements={namedItem:name=>fields[name]};
const checks=['paired','vendor','sides','floor','recenter'].map(check=>{const e=new Element();e.dataset={check};return e;});
const document={getElementById:id=>elements[id],querySelector:()=>checks[2],querySelectorAll:()=>checks,createElement:()=>new Element(),body:new Element()};
const intervals=[],timers=[],storage=new Map();let localMs=0,connected=true,lastDownload;
const preview={schema:'embodied.mocap.preview/v1',profile:'pico-four-point-sdk-pelvis/v2',preview_available:true,source_kind:'native',connected:true,service_connected:true,device_data_observed:true,device_id:'PICO',stream_id:'session',packet_sequence:'1',receive_age_ms:10,teleop_ready:false,motor_permission:false,five_point_recording:{configured:true,active:false},blockers:['sample_time_unknown'],points:[0,7,8,20,21].map((slot,i)=>({slot,origin:i===0?'sdk_estimated':'sdk_body',position_m:[i*.1,i===1||i===2?.1:1,0],quaternion_wxyz:[1,0,0,0],valid:null,tracked:null}))};
const root={document,console,AbortSignal,Date,JSON,performance:{now:()=>localMs},setInterval:(fn,ms)=>intervals.push({fn,ms}),setTimeout:(fn,ms)=>timers.push({fn,ms}),localStorage:{getItem:k=>storage.get(k)||null,setItem:(k,v)=>storage.set(k,v)},fetch:async (path,options={})=>{if(path==='/v2/mocap/preview/five-point/recording'&&options.method==='POST'){localMs+=600;return {ok:true,json:async()=>({...preview,connected,five_point_recording:{configured:true,active:JSON.parse(options.body).action==='start',export_ready:JSON.parse(options.body).action==='stop',complete:JSON.parse(options.body).action==='stop'?true:null,frame_count:5}})};}return path==='/v2/mocap/preview'?{ok:true,json:async()=>({...preview,connected})}:{ok:false,status:503,json:async()=>({})};}};
vm.createContext(root);vm.runInContext(fs.readFileSync('console-web/src/components/pico-setup.js','utf8'),root);
const flush=async()=>{for(let i=0;i<5;i++)await new Promise(setImmediate);};
(async()=>{
 await flush();assert.match(elements.connection.textContent,/现场预览中/);assert.equal(elements['capture-neutral'].disabled,false);checks[2].checked=true;
 localMs=600;intervals.find(timer=>timer.ms===50).fn();
 assert.equal(elements['capture-neutral'].disabled,true);assert.equal(checks[2].checked,false);assert.equal(checks[2].disabled,true);
 assert.doesNotMatch(elements.connection.textContent,/现场预览中/);assert.equal(elements.packets.textContent,'—');assert.equal(elements.age.textContent,'—');assert.match(elements['live-reasons'].textContent,/过期|不可用/);
 localMs=0;await timers.find(timer=>timer.ms===100).fn();await flush();assert.equal(elements['capture-neutral'].disabled,false);
 await elements['record-start'].handlers.click[0]();assert.equal(elements['capture-neutral'].disabled,true,'slow recording responses must not renew preview age');
 assert.equal(elements['record-export'].disabled,true);
 assert.match(elements['record-state'].textContent,/录制中 · 5 帧/);
 await elements['record-stop'].handlers.click[0]();
 assert.match(elements['record-state'].textContent,/已保存 · 5 帧/);
 assert.equal(elements['record-export'].disabled,false);
 elements['record-export'].handlers.click[0]();
 assert.equal(lastDownload,'/v2/mocap/preview/five-point/export');
 console.log('PICO live page immediately clears shared source and connection labels when preview expires');
})().catch(error=>{console.error(error);process.exitCode=1;});

'use strict';
// Shared Controller fixtures or live HTTP checks; only software preview task commands.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),os=require('node:os'),http=require('node:http');
const {spawn}=require('node:child_process');
const root=path.resolve(__dirname,'../..'),delay=ms=>new Promise(r=>setTimeout(r,ms));
const live=process.argv[2],output=path.resolve(process.argv[3]||'artifacts/bumi/console/2026-11-21');fs.mkdirSync(output,{recursive:true});
let session,id=0,chrome,server;const pending=new Map(),exceptions=[],writes=[],network=[];
let sequence=0,freeze=false;
const fixture=()=>({connected:true,runtime_read_only:true,execution_available:false,generation:0,phase:'disarmed',task:'clip',mode:'motion',selected_model:'fixture-model',config_id:'fixture-config',models:[{id:'fixture-model',available:true}],motion_clips:[{id:'clip',label:'参考片段',available:true}],verified_configs:[{id:'fixture-config',model_id:'fixture-model',valid:true,digest:'f'.repeat(64)}],source:{kind:'hardware',connected:true,receive_age_ms:5},runtime_diagnostics:{execution_scope:{kind:'preview'},feedback_age_ms:5,execution_identity:{runtime_session:'fixture'}},standing:{available:false,stage:'unavailable'},blockers:['execution_not_authorized_use_preview'],metrics:{robot:{id:'bumi',label:'Bumi',joint_count:21},preview_tasks:true,published:0,inference_count:1,capabilities:{preview_tasks:true,motion:true,pico:false,recovery:false,service_management:false,q1_joint_stop:false,offline_tools:false},modes:[{id:'motion',available:true},{id:'human_h1',available:false,reason:'human_h1_model_unavailable_for_bumi'}],joint_names:Array.from({length:21},(_,i)=>'joint-'+i),policy_to_hardware:Array.from({length:21},(_,i)=>i),inference_service:{connected:true,model_loaded:true,warmup_completed:true,model_id:'fixture-model',instance_id:'fixture-policy',pid:123,engine:'onnx',model_contract:'reference-v1'},feedback:{runtime_session:'fixture',feedback:{sequence:0,motors:Array.from({length:21},(_,i)=>({pos:.25,vel:0,tau:0,temperature:30,error:i===0?1:0})),ori_xyzw:[0,0,0,1],angular_vel:[0,0,0],linear_acc:[0,0,0]}},preview:{status:'running',sequence:1,inference_ms:.4}},latest_inference:{status:'complete',preview_mode:true,inference_ms:.4,started_at_ns:'1',native_goal_rad:Array(21).fill(.5),trace:{inference_sequence:'1'}}});
let backend=fixture();
function call(method,params={}){return new Promise((resolve,reject)=>{const seq=++id,t=setTimeout(()=>{pending.delete(seq);reject(Error('CDP timeout '+method+' '+JSON.stringify({exceptions,network:network.slice(-15)})));},15000);pending.set(seq,{resolve:r=>{clearTimeout(t);resolve(r);},reject});chrome.stdio[3].write(JSON.stringify({id:seq,method,params,...(session&&!/^(Target|Browser)\./.test(method)?{sessionId:session}:{})})+'\0');});}
async function evaluate(expression){const r=await call('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails));return r.result.value;}
(async()=>{
 let url=live;
 if(!live){server=http.createServer((req,res)=>{
  const assets={'/console.js':'components/console.js','/blinkmorph/control.js':'components/blinkmorph.js','/blinkmorph/control.css':'styles/pico-setup.css','/telemetry.css':'components/telemetry.css','/telemetry.js':'components/telemetry.js'};
  if(req.url==='/console'||req.url==='/blinkmorph'){res.setHeader('Content-Type','text/html');res.end(fs.readFileSync(path.join(root,'console-web/src/blinkmorph.html'),'utf8').replace('__CONTROL_TOKEN__','fixture').replace('__CONSOLE_ROBOT__','bumi').replace('data-q1-telemetry','data-robot-telemetry'));}
  else if(req.url==='/v1/blinkmorph/state'||req.url==='/v1/control/state'){if(!freeze)backend.metrics.feedback.feedback.sequence=++sequence;backend.metrics.inference_count++;backend.metrics.reference_progress={clip_id:'clip',frame:backend.phase==='previewing'?sequence:0,end:342,advancing:backend.phase==='previewing'};res.setHeader('Content-Type','application/json');res.end(JSON.stringify({backend}));}
  else if(req.url==='/v1/blinkmorph/commands'){
   let body='';req.on('data',c=>body+=c);req.on('end',()=>{const v=JSON.parse(body);assert.equal(v.expected_generation,backend.generation);backend.generation++;backend.phase=v.command.kind==='prepare'?'ready':v.command.kind==='preview'?'previewing':'disarmed';res.setHeader('Content-Type','application/json');res.writeHead(202);res.end(JSON.stringify({receipt:{generation:backend.generation,phase:backend.phase,task:backend.task}}));});
  }else if(req.url==='/v1/blinkmorph/recovery'){res.setHeader('Content-Type','application/json');res.end(JSON.stringify({status:'idle'}));}
  else if(req.url==='/v1/blinkmorph/debug'){res.setHeader('Content-Type','application/json');res.end(JSON.stringify({available:false,enabled:false}));}
  else if(req.url==='/v1/blinkmorph/processes'){res.setHeader('Content-Type','application/json');res.end(JSON.stringify({profiles:[]}));}
  else if(req.url==='/v1/blinkmorph/services'){res.setHeader('Content-Type','application/json');res.end(JSON.stringify({roles:Object.fromEntries(['sdk','policy','console'].map(role=>[role,{running:true,process:{pid:123}}]))}));}
  else if(assets[req.url]){res.setHeader('Content-Type',req.url.endsWith('.css')?'text/css':'text/javascript');res.end(fs.readFileSync(path.join(root,'console-web/src',assets[req.url])));}
  else {res.statusCode=404;res.end();}
 });await new Promise(r=>server.listen(0,'127.0.0.1',r));url='http://127.0.0.1:'+server.address().port+'/console';}
 const temp=fs.mkdtempSync(path.join(os.tmpdir(),'edge-console-chrome-')),log=fs.openSync(path.join(output,'chrome.log'),'w');
 const env={...process.env};for(const key of Object.keys(env))if(/^(all|https?|no)_proxy$/i.test(key))delete env[key];
 chrome=spawn(fs.existsSync('/opt/google/chrome/chrome')?'/opt/google/chrome/chrome':'/usr/bin/google-chrome',['--headless','--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--no-proxy-server','--remote-debugging-pipe','--user-data-dir='+temp,'about:blank'],{stdio:['ignore',log,log,'pipe','pipe'],env});
 let input='';chrome.stdio[4].on('data',chunk=>{input+=chunk.toString();let b;while((b=input.indexOf('\0'))>=0){const m=JSON.parse(input.slice(0,b));input=input.slice(b+1);if(m.method==='Network.requestWillBeSent')network.push({request:m.params.request.url});if(m.method==='Network.responseReceived')network.push({response:m.params.response.url,status:m.params.response.status});if(m.method==='Network.loadingFailed')network.push({failure:m.params.errorText});if(m.method==='Runtime.exceptionThrown')exceptions.push(m.params.exceptionDetails.text);if(m.method==='Network.requestWillBeSent'&&!['GET','HEAD'].includes(m.params.request.method))writes.push(m.params.request.method);const p=pending.get(m.id);if(p){pending.delete(m.id);m.error?p.reject(Error(JSON.stringify(m.error))):p.resolve(m.result);}}});
 try{
  const target=await call('Target.createTarget',{url:'about:blank'});session=(await call('Target.attachToTarget',{targetId:target.targetId,flatten:true})).sessionId;
  await call('Runtime.enable');await call('Page.enable');await call('Network.enable');
  const reports=[];
  for(const width of [1440,390]){
   await call('Emulation.setDeviceMetricsOverride',{width,height:1000,deviceScaleFactor:1,mobile:false});await call('Page.navigate',{url});
   let data;
   for(let i=0;i<50;i++){await delay(100);data=await evaluate(`(()=>{const t=document.querySelector('[aria-label="本体关节遥测"]');return {rows:t?.tBodies[0].rows.length,loaded:document.getElementById('policy-model')?.textContent.includes('已加载'),physicalButtons:['enable-control','stand-up','start','stop-and-stand','stop','damped-stop'].every(id=>document.getElementById(id).disabled),prepareEnabled:!document.getElementById('prepare-task').disabled,sdk:document.getElementById('sdk-status')?.textContent,exceptions:0};})()`);if(data.loaded&&data.rows)break;}
   assert.equal(data.rows,21);assert.equal(data.loaded,true);assert.equal(data.physicalButtons,true);assert.equal(data.prepareEnabled,true);assert.match(data.sdk,/已连接/);
   const stable=await evaluate(`window.savedRow=document.querySelector('[aria-label="本体关节遥测"]').tBodies[0].rows[0];window.savedScroll=document.querySelector('#telemetry-panel .q1-telemetry-scroll');savedScroll.scrollLeft=80;true`);await delay(300);assert.equal(await evaluate(`savedRow===document.querySelector('[aria-label="本体关节遥测"]').tBodies[0].rows[0]`),true);
   reports.push({width,...data});
  }
  if(!live){freeze=true;await delay(650);assert.equal(await evaluate(`document.querySelector('[aria-label="本体关节遥测"]').tBodies[0].rows[0].cells[1].textContent`),'—');freeze=false;await delay(300);}
  const automaticWrites=writes.length;assert.equal(automaticWrites,0);
  await evaluate(`document.getElementById('prepare-task').click()`);
  for(let i=0;i<40;i++){await delay(100);if(await evaluate(`!document.getElementById('preview-task').disabled`))break;}
  assert.equal(await evaluate(`document.getElementById('preview-task').disabled`),false);
  await evaluate(`document.getElementById('preview-task').click()`);await delay(500);
  assert.match(await evaluate(`document.getElementById('phase').textContent`),/预览/);
  assert.equal(await evaluate(`document.querySelector('#mode option[value="human_h1"]').disabled`),true);
  await evaluate(`document.getElementById('cancel-task').click()`);await delay(400);
  assert.deepEqual(exceptions,[]);assert.ok(writes.length>=4,'prepare uses select+prepare, then preview and cancel');
  const report={live:!!live,network_transport:'direct_browser_http',viewports:reports,shared_controller_workflow_verified:true,local_stale_expiry_verified:!live,automatic_post_requests:0,software_task_post_requests:writes.length,javascript_errors:0};
  fs.writeFileSync(path.join(output,live?'live-browser.json':'fixture-browser.json'),JSON.stringify(report,null,2)+'\n');console.log(JSON.stringify(report));
 }finally{try{await call('Browser.close');}catch{}chrome.kill();if(server)server.close();try{fs.rmSync(temp,{recursive:true,force:true,maxRetries:2,retryDelay:100});}catch{}}
})().catch(e=>{console.error(e);process.exitCode=1;chrome?.kill();server?.close();});

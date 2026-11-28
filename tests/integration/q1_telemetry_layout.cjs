'use strict';
// Browser layout checks with changing fixtures; no network or robot access.
// Never clicks controls or posts robot commands.
const assert=require('node:assert/strict'),fs=require('node:fs'),os=require('node:os'),path=require('node:path');
const {spawn}=require('node:child_process');
const out=path.resolve(process.argv[2]||'artifacts/q1/console-layout/2026-11-14');
fs.mkdirSync(out,{recursive:true});const delay=ms=>new Promise(r=>setTimeout(r,ms));
const root=path.resolve(__dirname,'../..');let receipt=0;
function snapshot(){
 const s=JSON.parse(fs.readFileSync(path.join(root,'console-web/tests/fixtures/q1-telemetry-unavailable.json'))),n=++receipt,long=n%2?'diagnostic_'+('long_reason_'.repeat(70)):'short';
 s.runtime_session='fixture-session';s.snapshot_seq=String(n);s.generated_at_ns=String(1000000000+n);s.generated_unix_ms=Date.now();
 s.joints.names=Array.from({length:22},(_,i)=>'joint-'+i);s.joints.order='q1_native_22';
 s.joints.quality={fresh:n%3!==0,receive_age_ms:n%3===0?900:10,measurement_time_verified:false,available_fields:['position_rad','velocity_rad_s','effort_raw','coil_temperature_raw','motor_temperature_raw','motor_voltage_raw'],blockers:n%2?[long]:[]};
 for(const key of s.joints.quality.available_fields)s.joints[key]=Array.from({length:22},(_,i)=>Math.sin(n+i)*123.456);
 s.imu.quality={...s.joints.quality};s.imu.angular_velocity_raw=[1,2,3];s.imu.quaternion_wxyz_raw=[1,0,0,0];
 s.inference_service={connected:n%4!==0,engine:'onnx',model_contract:'blinkmorph-v1',model_loaded:true,warmup_completed:true,model_id:long,instance_id:long,pid:304078};
 s.diagnostics={blockers:[long]};s.authority={owner:'q1_sdk_execution_v3',model_writable:true,model_blockers:[long]};
 s.inference=n%2?{trace:{runtime_session:s.runtime_session,inference_sequence:String(n),model_package:long},raw_action_29:Array(29).fill(n),native_goal_22_rad:Array(22).fill(n),inference_ms:4.2,completed_at_ns:String(n),error:long}:null;
 return s;
}
let chrome,session,id=0;const pending=new Map(),exceptions=[],commands=[];
function call(method,params={}){return new Promise((resolve,reject)=>{const seq=++id,t=setTimeout(()=>{pending.delete(seq);reject(Error('CDP timeout '+method));},15000);pending.set(seq,{resolve:r=>{clearTimeout(t);resolve(r);},reject});chrome.stdio[3].write(JSON.stringify({id:seq,method,params,...(session&&!/^(Target|Browser)\./.test(method)?{sessionId:session}:{})})+'\0');});}
async function evaluate(expression){const r=await call('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw Error(JSON.stringify(r.exceptionDetails));return r.result.value;}
const measure="JSON.stringify({height:document.documentElement.scrollHeight,width:document.documentElement.scrollWidth,rects:[...document.querySelectorAll('#telemetry-panel table,.control-data-table:not(.fault-table),.fault-panel,#message,#telemetry-panel')].map(n=>{const r=n.getBoundingClientRect();return [r.top+scrollY,r.left+scrollX,r.width,r.height]})})";
(async()=>{

 const profile=fs.mkdtempSync(path.join(os.tmpdir(),'q1-layout-')),log=fs.openSync(path.join(out,'fixture-chrome.log'),'w');
 const env={...process.env};for(const key of Object.keys(env))if(/^(all|https?|no)_proxy$/i.test(key))delete env[key];
 chrome=spawn('/usr/bin/google-chrome',['--headless','--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--no-proxy-server','--remote-debugging-pipe','--user-data-dir='+profile,'about:blank'],{stdio:['ignore',log,log,'pipe','pipe'],env});
 try{
  let input='';chrome.stdio[4].on('data',chunk=>{input+=chunk.toString();let boundary;while((boundary=input.indexOf('\0'))>=0){const m=JSON.parse(input.slice(0,boundary));input=input.slice(boundary+1);if(m.method==='Runtime.exceptionThrown')exceptions.push(m.params);if(m.method==='Network.requestWillBeSent'&&m.params.request.url.includes('/commands'))commands.push(m.params.request.url);const p=pending.get(m.id);if(p){pending.delete(m.id);m.error?p.reject(Error(JSON.stringify(m.error))):p.resolve(m.result);}}});
  const target=await call('Target.createTarget',{url:'about:blank'});session=(await call('Target.attachToTarget',{targetId:target.targetId,flatten:true})).sessionId;
  await call('Runtime.enable');await call('Page.enable');await call('Network.enable');const report={fixture_only:true,viewports:[],robot_commands_sent:false};
  for(const [width,height] of [[1440,1800],[390,844]]){
   await call('Emulation.setDeviceMetricsOverride',{width,height,deviceScaleFactor:1,mobile:false});{
    await call('Page.navigate',{url:'about:blank'});
    let html=fs.readFileSync(path.join(root,'console-web/src/blinkmorph.html'),'utf8').replace('__CONTROL_TOKEN__','fixture-token');
    html=html.replace(/<script[^>]*><\/script>/g,'').replace(/<link[^>]*rel="stylesheet"[^>]*>/g,'');
    html=html.replace('</head>','<style>'+fs.readFileSync(path.join(root,'console-web/src/styles/pico-setup.css'),'utf8')+fs.readFileSync(path.join(root,'console-web/src/components/telemetry.css'),'utf8')+'</style></head>');
    const tree=await call('Page.getFrameTree');await call('Page.setDocumentContent',{frameId:tree.frameTree.frame.id,html});
    const samples=Array.from({length:12},snapshot);
    await evaluate('window.fixtures='+JSON.stringify(samples)+';window.fixtureIndex=0;window.fetch=async(url)=>{let value;if(url==="/v1/robots/q1/telemetry")value=fixtures[(fixtureIndex++)%fixtures.length];else if(url==="/v1/blinkmorph/state")value={backend:{connected:true,phase:"disarmed",runtime_read_only:false,execution_available:true,generation:1,task:null,models:[],motion_clips:[],verified_configs:[],blockers:fixtureIndex%2?["long_reason_".repeat(70)]:[],metrics:{inference_service:fixtures[fixtureIndex%fixtures.length].inference_service},standing:{available:true,stage:"idle"}}};else if(url==="/v1/blinkmorph/session")value={session_id:"fixture-session"};else if(url==="/v1/blinkmorph/processes")value={profiles:[]};else value={reason:"not_configured"};return {ok:true,json:async()=>structuredClone(value)}};true');
    await evaluate(fs.readFileSync(path.join(root,'console-web/src/components/blinkmorph.js'),'utf8'));
    await evaluate(fs.readFileSync(path.join(root,'console-web/src/components/telemetry.js'),'utf8'));
   }
   for(let n=0;n<100;n++){if(await evaluate("document.querySelectorAll('#telemetry-panel table').length>=10&&document.querySelector('#telemetry-panel').textContent.includes('已连接')"))break;await delay(100);}
   await delay(2000);assert.ok(await evaluate("document.querySelectorAll('#telemetry-panel table').length>=10"));
   await evaluate("window.layoutTable=document.querySelector('.q1-joints-table');window.layoutCell=layoutTable.tBodies[0].rows[0].cells[1].firstChild;document.querySelector('#telemetry-panel details').open=true;layoutTable.parentElement.scrollLeft=140;document.querySelectorAll('.q1-telemetry-value')[2].scrollLeft=5");
   await delay(300);const baseline=await evaluate(measure);let changed=0;
   for(let n=0;n<30;n++){await delay(100);if(await evaluate(measure)!==baseline)changed++;}
   assert.equal(changed,0,'no layout movement across 30 refresh samples at '+width);
   assert.ok(await evaluate("layoutTable===document.querySelector('.q1-joints-table')&&layoutCell===layoutTable.tBodies[0].rows[0].cells[1].firstChild"),'cells retain identity');
   assert.equal(await evaluate("layoutTable.parentElement.scrollLeft"),140,'horizontal scroll persists');
   const m=JSON.parse(baseline);assert.ok(m.width<=width,'tables scroll internally without widening page');
   const shot=await call('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});fs.writeFileSync(path.join(out,'fixture-'+width+'.png'),Buffer.from(shot.data,'base64'));
   report.viewports.push({width,height,samples:30,layout_changes:changed,table_count:await evaluate("document.querySelectorAll('#telemetry-panel table').length"),dom_reused:true,scroll_preserved:true});
  }
  assert.equal(exceptions.length,0,JSON.stringify(exceptions));assert.equal(commands.length,0);report.js_exceptions=exceptions.length;
  fs.writeFileSync(path.join(out,'fixture-layout.json'),JSON.stringify(report,null,2));console.log(JSON.stringify(report));
 }finally{if(chrome.exitCode===null){try{await call('Browser.close');}catch{}}if(chrome.exitCode===null)chrome.kill('SIGTERM');await new Promise(r=>chrome.exitCode!==null?r():chrome.once('exit',r));fs.closeSync(log);fs.rmSync(profile,{recursive:true,force:true,maxRetries:5,retryDelay:100});}
})().catch(e=>{console.error(e);process.exitCode=1;});

'use strict';
// Uses live sources and a private Chrome profile; --record tests local recording only. No robot control request.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const os=require('node:os');
const {spawn,execFileSync}=require('node:child_process');
const {WebSocket}=require('undici');
const positional=process.argv.slice(2).filter(argument=>argument!=='--record');
const directory=path.resolve(positional[0]||'artifacts/pico/2026-11-14-four-point-ui');
const url=positional[1]||'http://127.0.0.1:8771/pico/setup';
const withRecording=process.argv.includes('--record');
let recordingEvidence=null;let recordingStarted=false;
assert.equal(new URL(url).hostname,'127.0.0.1');
fs.mkdirSync(directory,{recursive:true});
const profile=fs.mkdtempSync(path.join(os.tmpdir(),'pico-console-chrome-'));
const chromeLog=fs.openSync(path.join(directory,'chrome.log'),'w');
const chrome=spawn('/usr/bin/google-chrome',['--headless','--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--no-proxy-server','--remote-debugging-port=0','--user-data-dir='+profile,'--window-size=1400,2200','about:blank'],{stdio:['ignore',chromeLog,chromeLog]});
const pending=new Map();const exceptions=[];let socket,seq=0;
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function waitFor(test,seconds=15){const end=Date.now()+seconds*1000;while(Date.now()<end){const result=await test();if(result)return result;await sleep(100);}throw Error('readonly page condition timed out');}
function call(method,params={}){return new Promise((resolve,reject)=>{const id=++seq;const timer=setTimeout(()=>{pending.delete(id);reject(Error('CDP timeout: '+method));},10000);pending.set(id,{resolve:value=>{clearTimeout(timer);resolve(value);},reject});socket.send(JSON.stringify({id,method,params}));});}
async function evaluate(expression){const r=await call('Runtime.evaluate',{expression,awaitPromise:true,returnByValue:true});assert.equal(r.exceptionDetails,undefined,JSON.stringify(r.exceptionDetails));return r.result.value;}
(async()=>{
 try{
  await waitFor(()=>fs.existsSync(path.join(profile,'DevToolsActivePort')));
  const port=fs.readFileSync(path.join(profile,'DevToolsActivePort'),'utf8').split('\n')[0];
  const pages=await (await fetch('http://127.0.0.1:'+port+'/json/list')).json();
  socket=new WebSocket(pages.find(p=>p.type==='page').webSocketDebuggerUrl);
  await new Promise((resolve,reject)=>{socket.addEventListener('open',resolve,{once:true});socket.addEventListener('error',reject,{once:true});});
  socket.addEventListener('message',event=>{const value=JSON.parse(event.data);if(value.method==='Runtime.exceptionThrown')exceptions.push(value.params);const p=pending.get(value.id);if(p){pending.delete(value.id);value.error?p.reject(Error(JSON.stringify(value.error))):p.resolve(value.result);}});
  await call('Runtime.enable');await call('Page.enable');await call('Page.navigate',{url});
  await call('Browser.setDownloadBehavior',{behavior:'allow',downloadPath:directory});
  await waitFor(()=>evaluate("document.getElementById('capture-neutral') && !document.getElementById('capture-neutral').disabled && document.getElementById('q1-native').textContent.includes('22')"));
  const actual=await evaluate("({pelvis:document.getElementById('pelvis-origin').textContent,device:document.getElementById('preview-device').textContent,q1:document.getElementById('q1-native').textContent,blockers:document.getElementById('preview-reason').textContent,q1blockers:document.getElementById('q1-reason').textContent})");
  assert.match(actual.pelvis,/估算/);assert.notEqual(actual.device,'—');assert.match(actual.q1,/22/);
  if(withRecording){
   await waitFor(()=>evaluate("!document.getElementById('record-start').disabled"));
   recordingStarted=true;
   await evaluate("document.getElementById('record-start').click();true");
   await waitFor(()=>evaluate("document.getElementById('record-state').textContent.includes('正在记录')"));
   const recording=await evaluate("fetch('/v2/mocap/preview',{cache:'no-store'}).then(r=>r.json()).then(v=>({directory:v.recording.directory,motor_permission:v.motor_permission}))");
   assert.equal(recording.motor_permission,false);assert.equal(typeof recording.directory,'string');
   const recordingDirectory=path.resolve(recording.directory);
   assert.ok(recordingDirectory.startsWith(path.resolve('artifacts/pico/recordings')+path.sep));
   await sleep(2500);
   await evaluate("document.getElementById('record-stop').click();true");
   await waitFor(()=>evaluate("!document.getElementById('record-start').disabled && document.getElementById('record-stop').disabled"));
   const inspection=JSON.parse(execFileSync(path.resolve('target/debug/mocap-service'),['inspect','--record-dir',recordingDirectory,'--max-bytes','67108864'],{encoding:'utf8'}));
   recordingStarted=false;
   assert.equal(inspection.summary_complete,true);assert.equal(inspection.incomplete_tail,false);assert.ok(inspection.packets>0);assert.ok(inspection.accepted>0);
   recordingEvidence={directory:recordingDirectory,inspection,button_start_stop:true,robot_commands_sent:false};
   fs.writeFileSync(path.join(directory,'recording-live.json'),JSON.stringify(recordingEvidence,null,2)+'\n');
  }
  await evaluate("document.getElementById('capture-neutral').click(); document.getElementById('export-neutral').click(); true");
  await waitFor(()=>fs.existsSync(path.join(directory,'pico-neutral-draft.json')));
  const neutral=JSON.parse(fs.readFileSync(path.join(directory,'pico-neutral-draft.json')));
  assert.equal(neutral.verified,false);assert.equal(neutral.motor_permission,false);assert.equal(neutral.points[0].origin,'sdk_estimated');
  await evaluate("document.getElementById('draft-form').elements.namedItem('operator').value='browser-live-check';document.getElementById('draft-form').elements.namedItem('height_cm').value='175';document.getElementById('draft-form').dispatchEvent(new Event('submit',{bubbles:true,cancelable:true}));document.getElementById('export').click();true");
  await waitFor(()=>fs.existsSync(path.join(directory,'pico-calibration-draft.json')));
  const draft=JSON.parse(fs.readFileSync(path.join(directory,'pico-calibration-draft.json')));
  assert.equal(draft.status,'draft_only');assert.equal(draft.verified,false);assert.equal(draft.hardware_qualified,false);assert.equal(draft.input_profile,'four_point_sdk_pelvis');
  await evaluate("(()=>{const d=new DataTransfer();d.items.add(new File([localStorage.getItem('embodied.pico.calibration-draft/v1')],'draft.json',{type:'application/json'}));const f=document.getElementById('import-draft');f.files=d.files;f.dispatchEvent(new Event('change'));return true;})()");
  await waitFor(()=>evaluate("document.getElementById('draft-message').textContent.includes('已导入')"));
  await call('Page.reload');
  await waitFor(()=>evaluate("document.getElementById('draft-form')&&document.getElementById('draft-form').elements.namedItem('operator').value==='browser-live-check'"));
  await waitFor(()=>evaluate("document.getElementById('q1-native').textContent.includes('22') && !document.getElementById('capture-neutral').disabled"));
  const screenshot=await call('Page.captureScreenshot',{format:'png',captureBeyondViewport:true});
  fs.writeFileSync(path.join(directory,'page-live.png'),Buffer.from(screenshot.data,'base64'));
  await call('Network.enable');await call('Network.emulateNetworkConditions',{offline:true,latency:0,downloadThroughput:0,uploadThroughput:0});
  await waitFor(()=>evaluate("document.getElementById('capture-neutral').disabled"));
  const offline=await evaluate("({connection:document.getElementById('connection').textContent,source:document.getElementById('source-kind').textContent})");
  assert.doesNotMatch(offline.connection,/现场预览中/);
  assert.equal(exceptions.length,0,JSON.stringify(exceptions));
  const report={live_native_preview:true,live_q1_readonly:true,actual,recording:recordingEvidence,neutral_capture_export:true,draft_save_import_reload:true,hardware_qualified:false,robot_commands_sent:false,pico_motor_permission:false};
  fs.writeFileSync(path.join(directory,'browser-live.json'),JSON.stringify(report,null,2)+'\n');console.log(JSON.stringify(report));
 }catch(error){
  if(socket){try{console.error(await evaluate("({url:location.href,state:document.readyState,neutral:document.getElementById('capture-neutral')?.disabled,q1:document.getElementById('q1-native')?.textContent,q1reason:document.getElementById('q1-reason')?.textContent,preview:document.getElementById('preview-reason')?.textContent})"));console.error('browser exceptions:',JSON.stringify(exceptions));}catch(_){} }
  throw error;
 }finally{
  if(recordingStarted&&socket){try{await evaluate("fetch('/v2/mocap/preview/recording',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:'stop'})}).then(r=>r.ok)");}catch(_){}}
  if(socket)socket.close();chrome.kill('SIGTERM');await new Promise(resolve=>{if(chrome.exitCode!==null)resolve();else chrome.once('exit',resolve);});fs.closeSync(chromeLog);fs.rmSync(profile,{recursive:true,force:true});
 }
})().catch(error=>{console.error(error);process.exitCode=1;});

'use strict';
// Real Chrome DOM/CSS/Controller against deployed HTTP, using a CDP binding for
// HTTP transport where this host's Chrome cannot navigate local listeners.
// The binding rejects every POST except software prepare/preview/cancel/select.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),os=require('node:os'),http=require('node:http');
const {spawn}=require('node:child_process');
const base=process.argv[2]||'http://127.0.0.1:18772';const output=path.resolve(process.argv[3]||'artifacts/bumi/unified-business/2026-11-21');fs.mkdirSync(output,{recursive:true});
let chrome,session,id=0;const pending=new Map(),errors=[],posts=[];const delay=ms=>new Promise(r=>setTimeout(r,ms));
function request(url,options={}){return new Promise((resolve,reject)=>{const u=new URL(url,base),headers={...(options.headers||{})};if(options.body)headers.Origin=new URL(base).origin;const req=http.request(u,{method:options.method||'GET',headers,agent:false},r=>{const chunks=[];r.on('data',v=>chunks.push(v));r.on('end',()=>resolve({status:r.statusCode,body:Buffer.concat(chunks).toString()}));});req.on('error',reject);req.setTimeout(5000,()=>req.destroy(Error('HTTP timeout')));if(options.body)req.write(options.body);req.end();});}
function call(method,params={}){return new Promise((resolve,reject)=>{const seq=++id,t=setTimeout(()=>{pending.delete(seq);reject(Error('CDP timeout '+method));},10000);pending.set(seq,{resolve:r=>{clearTimeout(t);resolve(r);},reject});chrome.stdio[3].write(JSON.stringify({id:seq,method,params,...(session&&!/^(Target|Browser)\./.test(method)?{sessionId:session}:{})})+'\0');});}
async function evaluate(expression){const r=await call('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});if(r.exceptionDetails)throw Error(r.exceptionDetails.text);return r.result.value;}
async function relay(event){
 const data=JSON.parse(event.payload),options=data.options||{};
 if(options.method==='POST'){
   const body=JSON.parse(options.body||'{}'),kind=body.command?.kind;
   if(!data.path.endsWith('/commands')||!['prepare','preview','cancel','select_motion','switch_mode'].includes(kind))throw Error('blocked non-preview POST');
   posts.push(kind);
 }
 try{const response=await request(data.path,options);await evaluate(`window.deliverHttp(${data.id},${JSON.stringify(response)})`);}
 catch(e){await evaluate(`window.deliverHttp(${data.id},{status:503,body:'{"error":"http_transport_failed"}'})`);throw e;}
}
(async()=>{
 const page=await request('/console');assert.equal(page.status,200);
 const source={};for(const name of ['/console.js','/blinkmorph/control.js','/blinkmorph/control.css','/telemetry.css']){const r=await request(name);assert.equal(r.status,200);source[name]=r.body;}
 const temp=fs.mkdtempSync(path.join(os.tmpdir(),'unified-business-chrome-')),log=fs.openSync(path.join(output,'render-chrome.log'),'w');
 const env={...process.env};for(const key of Object.keys(env))if(/^(all|https?|no)_proxy$/i.test(key))delete env[key];
 chrome=spawn('/opt/google/chrome/chrome',['--headless','--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--remote-debugging-pipe','--user-data-dir='+temp,'about:blank'],{stdio:['ignore',log,log,'pipe','pipe'],env});
 let input='';chrome.stdio[4].on('data',chunk=>{input+=chunk;let b;while((b=input.indexOf('\0'))>=0){const m=JSON.parse(input.slice(0,b));input=input.slice(b+1);if(m.method==='Runtime.exceptionThrown')errors.push(m.params.exceptionDetails.text);if(m.method==='Runtime.bindingCalled'&&m.params.name==='httpRelay')relay(m.params).catch(e=>errors.push(e.message));const p=pending.get(m.id);if(p){pending.delete(m.id);m.error?p.reject(Error(JSON.stringify(m.error))):p.resolve(m.result);}}});
 try{
  const target=await call('Target.createTarget',{url:'about:blank'});session=(await call('Target.attachToTarget',{targetId:target.targetId,flatten:true})).sessionId;
  await call('Runtime.enable');await call('Page.enable');await call('Runtime.addBinding',{name:'httpRelay'});
  const html=page.body.replace(/<script[^>]*><\/script>/g,'').replace(/<link[^>]*rel="stylesheet"[^>]*>/g,'').replace('</head>','<style>'+source['/blinkmorph/control.css']+source['/telemetry.css']+'</style></head>');
  const tree=await call('Page.getFrameTree');await call('Page.setDocumentContent',{frameId:tree.frameTree.frame.id,html});
  await evaluate(`window.httpId=0;window.httpReplies=new Map();window.deliverHttp=(id,response)=>{const resolve=window.httpReplies.get(id);if(resolve){window.httpReplies.delete(id);resolve({ok:response.status<400,status:response.status,json:async()=>JSON.parse(response.body),text:async()=>response.body});}};window.fetch=(path,options={})=>new Promise(resolve=>{const id=++window.httpId;window.httpReplies.set(id,resolve);window.httpRelay(JSON.stringify({id,path,options:{method:options.method,body:options.body,headers:options.headers}}));});true`);
  await evaluate(source['/console.js']);await evaluate(source['/blinkmorph/control.js']);
  let ready=false;
  for(let i=0;i<80;i++){await delay(100);if(await evaluate(`!!document.querySelector('[aria-label="本体关节遥测"]')&&!document.getElementById('prepare-task').disabled`)){ready=true;break;}}
  assert(ready,'shared Controller ready for software tasks');assert.equal(posts.length,0,'page load issued no task');
  const viewports=[];
  for(const width of [1440,390]){
   await call('Emulation.setDeviceMetricsOverride',{width,height:1000,deviceScaleFactor:1,mobile:false});await delay(250);
   const state=await evaluate(`(()=>{const t=document.querySelector('[aria-label="本体关节遥测"]');return {width:innerWidth,rows:t.tBodies[0].rows.length,modes:[...document.getElementById('mode').options].map(o=>({value:o.value,disabled:o.disabled})),clips:document.getElementById('clip').options.length,config:document.getElementById('config').options.length,physicalButtonsDisabled:['enable-control','stand-up','start','stop-and-stand','stop','damped-stop'].every(id=>document.getElementById(id).disabled),preparedEnabled:!document.getElementById('prepare-task').disabled};})()`);
   assert.equal(state.rows,21);assert.equal(state.clips,2);assert.equal(state.config,1);assert(state.physicalButtonsDisabled&&state.preparedEnabled);assert(state.modes.find(m=>m.value==='human_h1').disabled);viewports.push(state);
  }
  await evaluate(`document.getElementById('prepare-task').click()`);
  let prepared=false;for(let i=0;i<50;i++){await delay(100);if(await evaluate(`!document.getElementById('preview-task').disabled`)){prepared=true;break;}}assert(prepared,'prepare accepted through shared Controller');
  await evaluate(`document.getElementById('preview-task').click()`);await delay(600);
  assert.match(await evaluate(`document.getElementById('phase').textContent`),/预览/);
  assert.match(await evaluate(`document.getElementById('reference-progress').textContent`),/预览推进/);
  await evaluate(`document.getElementById('cancel-task').click()`);await delay(500);
  assert.match(await evaluate(`document.getElementById('phase').textContent`),/待命/);
  assert.deepEqual(posts,['select_motion','prepare','preview','cancel']);assert.deepEqual(errors,[]);
  const result={passed:true,transport:'cdp_binding_to_deployed_http',direct_chrome_network_verified:false,viewports,shared_controller_posts:posts,automatic_posts:0,physical_posts:0,javascript_errors:0};
  fs.writeFileSync(path.join(output,'chrome-controller.json'),JSON.stringify(result,null,2)+'\n');console.log(JSON.stringify(result));
 }finally{try{await call('Browser.close');}catch{}chrome.kill();}
})().catch(e=>{console.error(e);chrome?.kill();process.exitCode=1;});

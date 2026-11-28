'use strict';
// Exercises LAN HTTP pages only. Never posts a robot command or starts recording.
const assert=require('node:assert/strict'),fs=require('node:fs'),os=require('node:os'),path=require('node:path');
const {spawn}=require('node:child_process'),{WebSocket}=require('undici');
const host=process.argv[2]||'192.168.54.49',out=path.resolve(process.argv[3]||'artifacts/pico/2026-11-14-lan-access');
assert.match(host,/^(\d{1,3}\.){3}\d{1,3}$/);fs.mkdirSync(out,{recursive:true});
const profile=fs.mkdtempSync(path.join(os.tmpdir(),'console-lan-')),log=fs.openSync(path.join(out,'chrome.log'),'w');
const chromeEnv={...process.env};for(const key of Object.keys(chromeEnv))if(/^(all|https?|no)_proxy$/i.test(key))delete chromeEnv[key];
const chrome=spawn('/usr/bin/google-chrome',['--headless','--disable-background-networking','--log-net-log='+path.join(out,'netlog.json'),'--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--no-proxy-server','--remote-debugging-port=0','--user-data-dir='+profile,'--window-size=1400,1800','about:blank'],{stdio:['ignore',log,log],env:chromeEnv});
let socket,id=0;const pending=new Map(),exceptions=[],events=[];
const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function until(f){const end=Date.now()+15000;while(Date.now()<end){if(await f())return;await delay(100);}throw Error('LAN page condition timed out');}
function call(method,params={}){return new Promise((resolve,reject)=>{const seq=++id,timer=setTimeout(()=>{pending.delete(seq);reject(Error('CDP timeout '+method));},10000);pending.set(seq,{resolve:x=>{clearTimeout(timer);resolve(x);},reject});socket.send(JSON.stringify({id:seq,method,params}));});}
async function evaluate(expression){const result=await call('Runtime.evaluate',{expression,awaitPromise:true,returnByValue:true});assert.equal(result.exceptionDetails,undefined);return result.result.value;}
(async()=>{
try{
 await until(()=>fs.existsSync(path.join(profile,'DevToolsActivePort')));
 const port=fs.readFileSync(path.join(profile,'DevToolsActivePort'),'utf8').split('\n')[0];
 const targets=await(await fetch('http://127.0.0.1:'+port+'/json/list')).json();
 socket=new WebSocket(targets.find(t=>t.type==='page').webSocketDebuggerUrl);
 await new Promise((resolve,reject)=>{socket.addEventListener('open',resolve,{once:true});socket.addEventListener('error',reject,{once:true});});
 socket.addEventListener('message',event=>{const message=JSON.parse(event.data);if(message.method==='Runtime.exceptionThrown')exceptions.push(message.params);if(['Page.frameNavigated','Network.loadingFailed','Network.requestWillBeSent'].includes(message.method))events.push(message);const p=pending.get(message.id);if(p){pending.delete(message.id);message.error?p.reject(Error(JSON.stringify(message.error))):p.resolve(message.result);}});
 await call('Runtime.enable');await call('Page.enable');await call('Network.enable');
 await call('Page.navigate',{url:`http://${host}:8771/pico/setup`});
 await until(()=>evaluate("document.getElementById('capture-neutral')!==null"));
 const setup=await evaluate("Promise.all(['/v2/mocap/preview','/v1/q1/feedback'].map(async p=>{const r=await fetch(p,{cache:'no-store'});return {path:p,status:r.status,body:await r.json()};}))");
 for(const response of setup)assert.equal(response.status,200);
 assert.equal(setup[0].body.motor_permission,false);assert.equal(setup[1].body.read_only,true);
 await call('Page.navigate',{url:`http://${host}:8772/blinkmorph`});
 await until(()=>evaluate("document.getElementById('phase')&&document.getElementById('phase').textContent==='disarmed'"));
 const main=await evaluate("({origin:location.origin,secure:isSecureContext,randomUUID:typeof crypto.randomUUID,getRandomValues:typeof crypto.getRandomValues,phase:document.getElementById('phase').textContent,blockers:document.getElementById('blockers').textContent})");
 assert.equal(main.origin,`http://${host}:8772`);assert.equal(main.secure,false);assert.equal(main.getRandomValues,'function');assert.equal(main.phase,'disarmed');
 assert.equal(exceptions.length,0,JSON.stringify(exceptions));
 const screenshot=await call('Page.captureScreenshot',{format:'png'});fs.writeFileSync(path.join(out,'console-lan.png'),Buffer.from(screenshot.data,'base64'));
 const report={lan_host:host,setup_statuses:setup.map(r=>({path:r.path,status:r.status})),main,js_exceptions:exceptions.length,robot_commands_sent:false};
 fs.writeFileSync(path.join(out,'browser-lan.json'),JSON.stringify(report,null,2)+'\n');console.log(JSON.stringify(report));
}catch(error){fs.writeFileSync(path.join(out,'navigation-events.json'),JSON.stringify(events,null,2));if(socket){try{console.error(await evaluate("({url:location.href,state:document.readyState,text:document.body?.innerText.slice(0,1000)})"));}catch(_){}}throw error;}finally{if(socket){try{await call('Browser.close');}catch(_){}socket.close();}if(chrome.exitCode===null)chrome.kill('SIGTERM');await new Promise(resolve=>chrome.exitCode!==null?resolve():chrome.once('exit',resolve));fs.closeSync(log);fs.rmSync(profile,{recursive:true,force:true,maxRetries:5,retryDelay:100});}
})().catch(error=>{console.error(error);process.exitCode=1;});

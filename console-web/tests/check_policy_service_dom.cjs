// Fixture-only rendering: no service, model runtime, network or robot writes.
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const html = fs.readFileSync(path.join(__dirname, '../src/blinkmorph.html'), 'utf8');
const script = fs.readFileSync(path.join(__dirname, '../src/components/blinkmorph.js'), 'utf8');
class Element {
  constructor(tag = 'div') { this.tagName = tag; this.children = []; this.handlers = {}; this.value = ''; this.textContent = ''; this.disabled = true; this.content = 'fixture-token'; }
  addEventListener(event, handler) { (this.handlers[event] ||= []).push(handler); }
  replaceChildren() { this.children = []; this.value = ''; }
  appendChild(node) { this.children.push(node); if (node.tagName === 'option' && !this.value) this.value = node.value; }
  getContext() { return null; }
  setPointerCapture() {}
}
const service = () => ({connected:true,instance_id:'policy-fixture-instance',pid:8123,engine:'onnx',model_contract:'blinkmorph-v1',model_loaded:true,warmup_completed:true,model_id:'fixture-model-6000'});
const backend = () => ({connected:true,generation:3,phase:'idle',runtime_read_only:true,execution_available:false,source:{kind:'hardware'},models:[],motion_clips:[],verified_configs:[],blockers:['runtime_read_only'],latest_inference:null,metrics:{inference_ms:0,published:0,inference_service:service()}});
async function page(snapshot) {
  const elements = Object.fromEntries([...html.matchAll(/id="([^"]+)"/g)].map(match => [match[1], new Element()]));
  elements.mode.value = 'motion';
  const document = new Element();
  Object.assign(document, {getElementById:id => elements[id],querySelector:() => new Element(),createElement:tag => new Element(tag)});
  const timers = [], calls = []; let stateOnline = true, toolsOnline = true;
  const root = new Element();
  Object.assign(root, {document,crypto:{randomUUID:() => 'fixture-id'},AbortSignal,Date,JSON,performance:{now:() => 0},setInterval(){},setTimeout:(fn,ms) => timers.push({fn,ms}),fetch:async(url,options) => {
    calls.push({url,options});
    if (url === '/v1/blinkmorph/state') { if (!stateOnline) throw Error('control_core_offline'); return {ok:true,json:async() => ({backend:snapshot})}; }
    if (url === '/v1/blinkmorph/session') return {ok:true,json:async() => ({session_id:'fixture-session'})};
    if (url === '/v1/blinkmorph/processes' && !toolsOnline) throw Error('offline_tools_unavailable');
    if (url === '/v1/blinkmorph/processes') return {ok:true,json:async() => ({profiles:[{profile:'receiver',enabled:false,phase:'unavailable',source_kind:'replay',reason:'profile_disabled'}]})};
    return {ok:false,status:503,json:async() => ({error:'fixture_offline'})};
  }});
  vm.runInNewContext(script, root);
  const flush = async() => { for (let index=0;index<5;index++) await new Promise(setImmediate); };
  await flush();
  return {elements,calls,refresh:async() => { await timers.find(timer => timer.ms===1500).fn(); await flush(); },disconnect:() => {stateOnline=false;},reconnect:() => {stateOnline=true;},disconnectTools:() => {toolsOnline=false;}};
}
(async() => {
  // A loaded ONNX model remains visibly loaded when hardware execution is blocked.
  let snapshot = backend(), view = await page(snapshot);
  assert.match(view.elements.message.textContent,/服务已连接/);
  assert.doesNotMatch(view.elements.message.textContent,/正在读取|连接后端/);
  assert.match(view.elements['http-status'].textContent,/control-core.*已连接/);
  assert.ok(view.elements['policy-service'], 'console exposes dedicated policy-runner service status');
  assert.match(view.elements['policy-service'].textContent,/policy-runner.*已连接/);
  assert.match(view.elements['policy-instance'].textContent,/policy-fixture-instance.*8123/);
  assert.match(view.elements['policy-engine'].textContent,/onnx.*blinkmorph-v1/);
  assert.match(view.elements['policy-model'].textContent,/已加载.*fixture-model-6000/);
  assert.match(view.elements['policy-model'].textContent,/预热完成/);
  assert.match(view.elements['policy-execution'].textContent,/受限.*runtime_read_only/);
  assert.equal(view.elements.inference.textContent,'尚未运行');
  assert.equal(view.elements['stand-up'].disabled,true);
  assert.equal(view.elements.start.disabled,true);
  assert.equal(view.elements.processes.children[0].children.filter(node => node.tagName==='button').length,0,'disabled offline tools have no misleading launch controls');

  view.disconnectTools();await view.refresh();
  assert.match(view.elements['policy-service'].textContent,/policy-runner.*已连接/,'offline tool API failure must not disconnect the inference service view');
  assert.match(view.elements['policy-model'].textContent,/已加载/);

  snapshot.runtime_read_only=false;snapshot.execution_available=true;snapshot.blockers=[];
  await view.refresh();
  assert.match(view.elements['policy-execution'].textContent,/空闲/);
  assert.equal(view.elements.inference.textContent,'尚未运行','a synthetic metrics default is not inference evidence');
  snapshot.latest_inference={status:'complete',inference_ms:4.25,trace:{inference_sequence:'17'}};
  snapshot.metrics.inference_ms=99;
  await view.refresh();
  assert.equal(view.elements.inference.textContent,'4.25 ms · 最近一次结果','timing comes from the actual latest record');
  snapshot.phase='fault';snapshot.blockers=['model_worker_fault'];
  await view.refresh();
  assert.match(view.elements['policy-execution'].textContent,/故障.*model_worker_fault/);
  assert.match(view.elements.message.textContent,/后端已连接.*故障/);
  assert.equal(view.elements['fault-list'].children[0].children[2].children[0].textContent,'model_worker_fault');
  assert.match(view.elements['policy-model'].textContent,/已加载/);

  snapshot.metrics.inference_service.connected=false;snapshot.connected=false;snapshot.latest_inference=null;
  await view.refresh();
  assert.match(view.elements['policy-service'].textContent,/离线.*不可用/);
  assert.doesNotMatch(view.elements['policy-model'].textContent,/已加载/);
  assert.equal(view.elements.inference.textContent,'不可用 · 服务离线');
  assert.equal(view.elements.start.disabled,true);

  snapshot=backend();snapshot.metrics.inference_service.model_loaded=false;snapshot.metrics.inference_service.warmup_completed=false;
  view=await page(snapshot);
  assert.match(view.elements['policy-model'].textContent,/未加载/);
  assert.match(view.elements['policy-execution'].textContent,/模型未就绪/);
  snapshot.metrics.inference_service.model_loaded=true;
  await view.refresh();
  assert.match(view.elements['policy-model'].textContent,/已加载.*预热未完成/);
  assert.match(view.elements['policy-execution'].textContent,/模型未就绪/);

  // Older snapshots cannot establish deployment/load state, even with a 0 ms metric.
  snapshot=backend();delete snapshot.metrics.inference_service;
  view=await page(snapshot);
  assert.match(view.elements['policy-service'].textContent,/未知.*旧版状态/);
  assert.match(view.elements['policy-model'].textContent,/未知/);
  assert.equal(view.elements.inference.textContent,'尚未运行');
  view.disconnect();await view.refresh();
  assert.match(view.elements['policy-service'].textContent,/不可用/);
  assert.equal(view.elements.inference.textContent,'不可用 · 控制台失联');
  assert.doesNotMatch(view.elements['policy-instance'].textContent,/8123/);
  assert.match(view.elements.message.textContent,/控制服务状态不可用.*control_core_offline/);
  assert.match(view.elements['generation'].textContent,/当前状态不可用/);
  view.reconnect();await view.refresh();
  assert.match(view.elements.message.textContent,/服务已连接/);
  assert.doesNotMatch(view.elements.message.textContent,/control_core_offline|连接后端/);
  console.log('PASS policy service DOM: loaded/read-only, idle, real timing, fault, disconnected, unready, old schema and control-core loss');
})().catch(error => {console.error(error);process.exitCode=1;});

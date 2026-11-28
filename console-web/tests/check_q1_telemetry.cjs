// Fixtures only: this test never contacts or actuates a robot.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
class Element {
  constructor(tag) { this.tagName = tag; this.children = []; this.attributes = {}; this._text = ''; }
  set textContent(value) { this._text = String(value); this.children = []; }
  get textContent() { return this._text + this.children.map(node => node.textContent).join(''); }
  set innerHTML(_) { throw Error('innerHTML must never parse telemetry'); }
  append(...nodes) { this.children.push(...nodes); }
  replaceChildren(...nodes) { this._text = ''; this.children = nodes; }
  setAttribute(key, value) { this.attributes[key] = String(value); }
}
let time = 0;
const timers = new Map();
let nextTimer = 1;
const document = { readyState: 'complete', createElement: tag => new Element(tag), querySelector: () => null, querySelectorAll: () => [] };
const window = { performance: { now: () => time }, setTimeout: (fn,ms) => { const id = nextTimer++; fn.delay=ms; timers.set(id, fn); return id; }, clearTimeout: id => timers.delete(id) };
vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../src/components/telemetry.js'), 'utf8'), { window, document, WeakMap, JSON, Number, Array, Object, String, Math });
const {render, mount} = window.EdgeQ1Telemetry;
assert.equal(typeof render, 'function');
const empty = () => JSON.parse(fs.readFileSync(path.join(__dirname, 'fixtures/q1-telemetry-unavailable.json'), 'utf8'));
const vector = (length, start) => Array.from({ length }, (_, i) => start + i / 100);
const fixture = () => {
  const value = empty();
  value.execution_identity={runtime_session:'session-a',highest_control_epoch:'9007199254740993',active_control_epoch:'9007199254740993',task_id:'task'};
  value.runtime_session = 'session-a'; value.snapshot_seq = '90071992547409931234'; value.generated_at_ns = '90071992547409931234';
  value.joints.names = Array.from({length:22}, (_,i) => 'joint-' + i);
  for (const key of ['position_rad','velocity_rad_s','effort_raw','coil_temperature_raw','motor_temperature_raw','motor_voltage_raw']) value.joints[key] = vector(22, 1);
  value.joints.quality.fresh = true; value.joints.quality.receive_age_ms = 10;
  value.joints.quality.available_fields = ['position_rad','velocity_rad_s','effort_raw','coil_temperature_raw','motor_temperature_raw','motor_voltage_raw'];
  value.imu.quality.fresh = true; value.imu.quality.receive_age_ms = 20; value.imu.angular_velocity_raw = [81,82,83];
  value.inference.trace = {runtime_session:'session-a', model_package:'model-id', model_generation:'90071992547409931239', inference_sequence:'90071992547409931236',task_generation:'90071992547409931235'};
  value.inference.status = 'complete'; value.inference.inference_ms = 4.25; value.inference.completed_at_ns = '2345';
  value.inference.raw_action_29 = vector(29, 29); value.inference.native_goal_22_rad = vector(22, 22);
  return value;
};
const all = (root, tag) => [...root.children.flatMap(node => [node, ...all(node)])].filter(node => !tag || node.tagName === tag);
const bodyOf = (root, label) => all(root,'table').find(node => node.attributes['aria-label'] === label).children.find(node => node.tagName === 'tbody');
const jointRows = root => bodyOf(root,'Q1 native 22 joint telemetry').children;
const gyro = root => bodyOf(root,'IMU 原始值与 pelvis 观测').children[0].children.slice(2).map(node=>node.textContent).join(', ');
const root = new Element('section');
render(root, empty());
assert.match(root.textContent, /—/);
assert.doesNotMatch(root.textContent, /NaN|undefined/);
let value = fixture(); render(root, value);
assert.match(root.textContent, /90071992547409931236/);
assert.match(root.textContent, /model-id/);
assert.match(root.textContent, /90071992547409931239/);
assert.match(root.textContent, /SDK 值/);
assert.match(root.textContent, /SDK 执行代际/);
assert.match(root.textContent, /9007199254740993/);
assert.match(root.textContent, /measurement_time_verified/);
all(root,'details')[0].open=true;
root.children.find(node=>node.className==='q1-telemetry-scroll').scrollLeft=140;
const mountedTable=all(root,'table')[0], mountedRow=jointRows(root)[0], mountedCell=mountedRow.children[1].children[0];
render(root,value);
assert.equal(all(root,'table')[0],mountedTable,'refresh reuses the table');
assert.equal(jointRows(root)[0],mountedRow,'refresh reuses the joint row');
assert.equal(jointRows(root)[0].children[1].children[0],mountedCell,'refresh only changes cell text');
assert.equal(all(root,'details')[0].open,true,'poll refresh preserves expanded raw inspection');
assert.equal(root.children.find(node=>node.className==='q1-telemetry-scroll').scrollLeft,140,'poll refresh preserves horizontal table position');
let rows = jointRows(root);
assert.equal(rows.length,22); assert.equal(rows[0].children[0].textContent,'joint-0');
assert.equal(rows[0].children[1].textContent,'1.0000');
assert.equal(rows[0].children[2].textContent,'22.0000');
assert.equal(rows[0].children[3].textContent,'—','inference goal is never an SDK command');
assert.equal(gyro(root),'81.0000, 82.0000, 83.0000');
value.command = {...value.command, trace:{runtime_session:'session-a',inference_sequence:'8'},stage:'accepted',native_command_22_rad:vector(22,6)};
render(root,value); assert.equal(jointRows(root)[0].children[3].textContent,'—');
value.snapshot_seq = '90071992547409931235'; value.command.stage = 'sdk_published'; value.command.published_at_ns = '3456';
render(root,value); assert.equal(jointRows(root)[0].children[3].textContent,'6.0000');
time = 485; render(root,value);
assert.equal(jointRows(root)[0].children[1].textContent,'1.0000');
assert.equal(gyro(root),'—, —, —','IMU expires independently before joints');
time = 600; render(root,value);
assert.equal(jointRows(root)[0].children[1].textContent,'—','local elapsed expires repeated snapshots');
assert.equal(gyro(root),'—, —, —','stale IMU clears independently');
assert.match(root.textContent,/历史/); assert.match(root.textContent,/2345/);
value = fixture(); value.snapshot_seq='90071992547409931237'; value.joints.quality.display_ttl_ms=1000; render(root,value);
time=1350; render(root,value);
assert.equal(jointRows(root)[0].children[1].textContent,'1.0000','server display TTL overrides default');
assert.equal(gyro(root),'—, —, —','IMU retains independent default TTL');
value = fixture(); value.runtime_session = 'session-b'; render(root,value);
assert.doesNotMatch(root.textContent,/model-id|29\.28/,'old session inference is discarded');
assert.equal(jointRows(root)[0].children[2].textContent,'—');
value = fixture(); value.snapshot_seq = '90071992547409931236'; value.joints.position_rad = [88]; value.joints.velocity_rad_s[0] = null; value.joints.motor_voltage_raw = null;
render(root,value); rows=jointRows(root);
assert.equal(rows[0].children[1].textContent,'—'); assert.equal(rows[0].children[4].textContent,'—'); assert.equal(rows[0].children[8].textContent,'—');
value.joints.names[0]='<img src=x onerror=alert(1)>'; value.inference.error='<script>alert(1)</script>';
render(root,value); assert.match(root.textContent,/<img src=x/); assert.match(root.textContent,/<script>/);
assert.equal(all(root,'img').length,0); assert.equal(all(root,'script').length,0);
render(root,{schema:'wrong'}); assert.doesNotMatch(root.textContent,/model-id|joint-0/);
// Service loading and runtime write authority are independent observations.
value=fixture();value.inference_service={connected:true,instance_id:'policy-shared-instance',pid:9123,engine:'onnx',model_contract:'blinkmorph-v1',model_loaded:true,warmup_completed:true,model_id:'shared-model'};
value.inference=empty().inference;value.authority.model_writable=false;value.authority.model_blockers=['runtime_read_only'];
render(root,value);
assert.match(root.textContent,/policy-runner.*已连接/);
assert.match(root.textContent,/policy-shared-instance.*9123/);
assert.match(root.textContent,/onnx.*blinkmorph-v1/);
assert.match(root.textContent,/已加载.*预热完成.*shared-model/);
assert.match(root.textContent,/尚未运行/);
assert.doesNotMatch(root.textContent,/duration=0/);
time+=1100;render(root,value);
assert.match(root.textContent,/policy-runner.*不可用.*过期/,'a held response cannot claim a live policy service indefinitely');
assert.doesNotMatch(root.textContent,/shared-model/);
value=JSON.parse(JSON.stringify(value));render(root,value);
assert.match(root.textContent,/policy-runner.*已连接/,'a new receipt refreshes service status even with unchanged runtime snapshot sequence');
value.inference_service.connected=false;
value.inference=fixture().inference;
render(root,value);
assert.match(root.textContent,/policy-runner.*离线/);
assert.match(root.textContent,/历史/,'retained inference records are explicitly historical');
delete value.inference_service;
render(root,value);
assert.match(root.textContent,/旧版状态.*未知/);
(async () => {
  time=0; const calls=[]; let fail=false;
  document.querySelector = selector => selector.includes('blinkmorph-token') ? {content:'test-token'} : null;
  window.fetch = async (url, options) => { calls.push({url,options}); if(fail) throw Error('offline'); return {ok:true,json:async()=>fixture()}; };
  const mounted = new Element('div'); const stop = mount(mounted);
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(calls[0].url,'/v1/robots/q1/telemetry');
  assert.equal(calls[0].options.headers['X-BlinkMorph-Token'],'test-token');
  assert.match(mounted.textContent,/model-id/);
  fail=true; time=800; const callbacks=[...timers.values()];timers.clear();callbacks.forEach(fn=>fn());
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(jointRows(mounted)[0].children[1].textContent,'—');
  assert.match(mounted.textContent,/offline|断开|失败/);
  stop(); assert.equal(timers.size,0);
  // A stalled fetch or JSON body must time out, retry and ignore a late reply.
  let resolveHung,attempts=0;
  window.fetch=()=>{attempts++;return attempts===1?new Promise(resolve=>{resolveHung=resolve;}):Promise.resolve({ok:true,json:async()=>fixture()});};
  const stalled=new Element('div'),closeStalled=mount(stalled);
  assert.equal(all(stalled,'table').length>=10,true,'tables mount before first data');
  const timeout=[...timers.entries()].find(([,fn])=>fn.delay===3000);
  assert.ok(timeout);timers.delete(timeout[0]);timeout[1]();
  await new Promise(resolve=>setImmediate(resolve));
  assert.match(stalled.textContent,/超时.*重试/);
  const retry=[...timers.entries()].filter(([,fn])=>fn.delay===200).at(-1);
  timers.delete(retry[0]);retry[1]();await new Promise(resolve=>setImmediate(resolve));
  assert.equal(attempts,2);assert.match(stalled.textContent,/已连接/);
  resolveHung({ok:true,json:async()=>({...fixture(),runtime_session:'late-session'})});
  await new Promise(resolve=>setImmediate(resolve));assert.doesNotMatch(stalled.textContent,/late-session/);
  closeStalled();assert.equal(timers.size,0);
  // A hung response body has the same bounded deadline as the network request.
  window.fetch=async()=>({ok:true,json:()=>new Promise(()=>{})});
  const bodyStalled=new Element('div'),closeBody=mount(bodyStalled);
  const bodyTimeout=[...timers.entries()].find(([,fn])=>fn.delay===3000);timers.delete(bodyTimeout[0]);bodyTimeout[1]();
  await new Promise(resolve=>setImmediate(resolve));assert.match(bodyStalled.textContent,/超时/);closeBody();
  // No dependency on DOMContentLoaded or the control component's deferred script.
  const early=new Element('section');
  const earlyDocument={...document,readyState:'loading',querySelectorAll:()=>[early],addEventListener:()=>{}};
  const earlyWindow={...window,fetch:async()=>({ok:true,json:async()=>fixture()})};
  vm.runInNewContext(fs.readFileSync(path.join(__dirname,'../src/components/telemetry.js'),'utf8'),{window:earlyWindow,document:earlyDocument,WeakMap,JSON,Number,Array,Object,String,Math});
  assert.ok(all(early,'table').length>=10,'mount without waiting for DOMContentLoaded');
  console.log('PASS Q1 shared telemetry: native order, nulls, publication evidence, local TTL, session reset, malformed fields, literal XSS, authenticated polling');
})().catch(error=>{ console.error(error);process.exitCode=1; });

'use strict';
const assert=require('node:assert/strict');
const fs=require('node:fs');
const {view,prepare}=require('../console-web/src/components/blinkmorph.js');
assert.equal(view(null).ready,false);
const configs=[{id:'verified',model_id:'model',valid:true,digest:'sha256:abc'}];
assert.deepEqual(prepare('model','motion','verified',configs),{kind:'prepare',model_id:'model',mode:'motion',config_id:'verified'});
assert.throws(()=>prepare('model','motion','draft',configs));
assert.throws(()=>prepare('wrong','motion','verified',configs));
assert.throws(()=>prepare('model','offline','verified',configs));
assert.throws(()=>prepare('model','motion','verified',[{...configs[0],valid:false}]));
const snapshot=view({backend:{connected:true,generation:4,phase:'ready',models:[{id:'a',available:true},{id:'b',available:false}],motion_clips:[{id:'c',available:true}],verified_configs:configs,source:{kind:'synthetic'},blockers:['hardware_disabled']}});
assert.equal(snapshot.generation,4);assert.equal(snapshot.source,'synthetic');assert.equal(snapshot.models.length,1);assert.equal(snapshot.configs.length,1);assert.equal(snapshot.clips.length,1);
const html=fs.readFileSync('console-web/src/blinkmorph.html','utf8'),js=fs.readFileSync('console-web/src/components/blinkmorph.js','utf8');
for(const id of ['stand-up','start','stop-and-stand','stop'])assert.match(html,new RegExp(`id="${id}" disabled`));
assert.match(js,/expected_generation:current.generation/);assert.match(js,/addEventListener\('click'/);assert.match(js,/pagehide/);assert.match(js,/stale|sequence:\+\+inputSequence/);assert.match(js,/textContent/);assert.doesNotMatch(js,/innerHTML/);
console.log('BlinkMorph console view, verified config gating, heartbeat and backend wiring checks passed');

const readonly=view({backend:{connected:true,runtime_read_only:true,execution_available:false,runtime_diagnostics:{blockers:['sdk_measurement_time_unverified'],native22:[1]},generation:5,phase:'disarmed',source:{kind:'hardware'},blockers:['runtime_read_only','sdk_measurement_time_unverified']}});
assert.equal(readonly.ready,true,'read-only authentication remains a connected transport');
assert.equal(readonly.readOnly,true);assert.equal(readonly.executionAvailable,false);
assert.equal(readonly.connectionStatus,'已连接 · 只读 · 未满足执行条件');
assert.equal(readonly.diagnostics.runtime.blockers[0],'sdk_measurement_time_unverified');
assert.match(readonly.reason,/sdk_measurement_time_unverified/);
const legacy=view({backend:{connected:true,phase:'ready'}});assert.equal(legacy.executionAvailable,true);
assert.equal(view({backend:{connected:false,execution_available:true}}).executionAvailable,false);
console.log('BlinkMorph read-only runtime transport and execution capability checks passed');

for(const id of ['prepare','hold','select-motion','switch','cancel'])assert.doesNotMatch(html,new RegExp('id=\"'+id+'\"'));

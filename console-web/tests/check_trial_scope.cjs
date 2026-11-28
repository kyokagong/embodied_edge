const assert=require('node:assert/strict');const {view,runtimeScope}=require('../src/components/blinkmorph.js');
const scope={kind:'supervised_standing_trial',allowed_task_ids:['standing_neutral'],measurement_time_verified:false,imu_installation_verified:false,hardware_watchdog_verified:false};
let b={connected:true,execution_available:true,task:'dance',standing:{available:true},runtime_diagnostics:{execution_scope:scope}};
let v=view({backend:b});assert.equal(v.scope.trial,true);assert.equal(v.scope.genericMotion,false);assert.equal(v.scope.neutralStart,false);
b.task='standing_neutral';v=view({backend:b});assert.equal(v.scope.neutralStart,true);
assert.match(v.scope.label,/受监护.*仅.*中立/);assert.equal(runtimeScope({}).genericMotion,true);assert.equal(runtimeScope({runtime_diagnostics:{execution_scope:{kind:'physical_qualified'}}}).genericMotion,true);assert.equal(runtimeScope({runtime_diagnostics:{execution_scope:{kind:'strict'}}}).genericMotion,false);
assert.equal(runtimeScope({runtime_diagnostics:{execution_scope:{kind:'unknown'}}}).genericMotion,false);
assert.equal(runtimeScope({...b,runtime_diagnostics:{execution_scope:{...scope,allowed_task_ids:['standing_neutral','dance']}}}).neutralStart,false);
console.log('PASS trial runtime scope: neutral-only task identity, strict default, unknown scope fail closed');

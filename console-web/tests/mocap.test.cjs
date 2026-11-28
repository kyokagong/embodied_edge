const assert = require('node:assert/strict');
const {view} = require('../src/components/mocap.js');
const pose = {position_m:[1,2,3], quaternion_xyzw:[0,0,0,1]};
const state = {schema:'embodied.mocap.state/v1',source_kind:'native',connected:true,streaming:true,
  data_ready:false,native_data_ready:false,teleop_available:false,reasons:['legacy_timing_unverified'],
  frame:{source_kind:'native',packet_sequence:'9007199254740993',body:{joints:Array.from({length:24},()=>pose)}}};
assert.equal(view(state).sequence,'9007199254740993');
assert.equal(view(state).points.length,24);
assert.equal(view(state).ready,false);
assert.equal(view({...state,data_ready:true,native_data_ready:true}).ready,false);
assert.equal(view({...state,connected:false}).points.length,0);
assert.equal(view({...state,streaming:false}).points.length,0);
assert.equal(view({...state,source_kind:'replay'}).source,'来源不一致');
assert.equal(view({...state,source_kind:'replay',frame:{...state.frame,source_kind:'replay'}}).source,'回放');
assert.equal(view({...state,frame:{...state.frame,body:{joints:[{position_m:[Infinity,0,0]}]}}}).points.length,0);
assert.throws(()=>view({...state,schema:'wrong'}),/schema/);
assert.equal(view(null).points.length,0);
const headOnly={...state,frame:{...state.frame,body:null,head:pose}};
assert.deepEqual(view(headOnly).parts.head,pose);
assert.equal(view(headOnly).points.length,0);
assert.equal(view({...headOnly,streaming:false}).parts.head,null);
console.log('PASS: mocap preview source identity, decimal sequence, invalid/stale clearing, read-only status');

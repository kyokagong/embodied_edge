'use strict';
const assert=require('node:assert/strict');
const {picoView,decimalU64}=require('../console-web/src/components/blinkmorph.js');
function fixture(kind='synthetic'){
 const identity={source_kind:kind,source_id:'fixture',device_id:'NO-DEVICE',stream_id:'s',calibration_id:'cal',calibration_hash:'hash',calibration_epoch:'1'};
 return {...identity,schema:'embodied.mocap.state/v2',input_valid:true,calibration_status:kind==='native'?'verified':'synthetic_fixture',calibration_invalidated:false,receiver_monotonic_ns:'9007199254740993',clock_valid_until_receiver_ns:'9007209254740993',reason:'valid',latest:{...identity,packet_sequence:'18446744073709551615',verified_at_receiver_ns:'9007199253740993',valid_until_receiver_ns:'9007199354740993',slots:[0,7,8,20,21],positions_m:[[0,1,0],[-0.2,0,0],[0.2,0,0],[-0.4,1.1,0],[0.4,1.1,0]],quaternions_wxyz:Array.from({length:5},()=>[1,0,0,0])}};
}
for(const kind of ['native','synthetic','replay']){const v=picoView(fixture(kind));assert.equal(v.valid,true);assert.equal(v.points.length,5);assert.equal(v.ageMs,1);assert.match(v.source,kind==='native'?/原生/:kind==='replay'?/回放/:/合成/);}
assert.equal(decimalU64('18446744073709551615'),18446744073709551615n);
for(const value of ['18446744073709551616','01','-1','1e3',1,null])assert.throws(()=>decimalU64(value));
const bad=[s=>s.schema='embodied.mocap.state/v1',s=>s.input_valid=false,s=>s.latest.source_kind='replay',s=>s.source_kind='unknown',s=>s.latest.stream_id='other',s=>s.latest.calibration_epoch='2',s=>s.calibration_invalidated=true,s=>s.latest.positions_m[0][0]=Infinity,s=>s.latest.positions_m[1][1]=NaN,s=>s.latest.positions_m.push([0,0,0]),s=>s.latest.slots=[0,7,8,20,22],s=>s.latest.quaternions_wxyz[0]=[0,0,0,0],s=>s.latest.valid_until_receiver_ns=s.receiver_monotonic_ns,s=>s.latest.verified_at_receiver_ns='9007199254740994',s=>s.receiver_monotonic_ns=9007199254740993,s=>s.latest.packet_sequence='18446744073709551616'];
for(const mutate of bad){const s=fixture();mutate(s);const v=picoView(s);assert.equal(v.valid,false);assert.equal(v.points.length,0);}
assert.equal(picoView(fixture(),99.999999).valid,true);assert.equal(picoView(fixture(),100).valid,false);assert.equal(picoView(fixture(),NaN).valid,false);assert.equal(picoView(null).valid,false);
const immutable=fixture(),v=picoView(immutable);v.points[0][0]=55;assert.equal(immutable.latest.positions_m[0][0],0);
console.log('PICO v2 preview validates schema, five finite poses, source/session binding, exact u64 deadlines and local expiry');
const four=fixture('native');four.input_profile='pico-four-point-sdk-pelvis/v2';four.latest.input_profile=four.input_profile;four.latest.point_origins=['sdk_estimated','ankle_tracker','ankle_tracker','controller','controller'];
const fv=picoView(four);assert.equal(fv.valid,true);assert.equal(fv.profile,'four_point_sdk_pelvis');assert.equal(fv.pelvisOrigin,'sdk_estimated');assert.match(fv.reason,/估算/);
for(const change of [s=>s.latest.input_profile='pico-anatomical-five/v2',s=>s.latest.point_origins[0]='tracked',s=>s.latest.point_origins.pop(),s=>s.input_profile='unknown']){const s=structuredClone(four);change(s);assert.equal(picoView(s).valid,false);}

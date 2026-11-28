'use strict';
const assert=require('node:assert/strict');
const {previewView,neutralDraft,makeDraft,importDraft}=require('../console-web/src/components/pico-setup.js');
const slots=[0,7,8,20,21];
function fixture(){return {schema:'embodied.mocap.preview/v1',profile:'pico-four-point-sdk-pelvis/v2',preview_available:true,source_kind:'native',connected:true,service_connected:true,device_data_observed:true,device_id:'PICO',stream_id:'session',packet_sequence:'100',receive_age_ms:10,teleop_ready:false,motor_permission:false,blockers:['sample_freshness_unknown'],points:slots.map((slot,i)=>({slot,origin:i===0?'sdk_estimated':'sdk_body',position_m:[i*.1,i===1||i===2?.08:1,0],quaternion_wxyz:[1,0,0,0],valid:null,tracked:null,freshness_verified:false}))};}
const source=fixture(),view=previewView(source);
assert.equal(view.available,true);assert.equal(view.controlReady,false);assert.equal(view.points.length,5);assert.match(view.pelvis,/SDK.*估算/);assert.match(view.reason,/sample_freshness_unknown/);
view.points[0][0]=999;assert.equal(source.points[0].position_m[0],0);
for(const change of [s=>s.connected=false,s=>s.service_connected=false,s=>s.device_data_observed=false,s=>s.receive_age_ms=501,s=>s.receive_age_ms=-1,s=>s.source_kind='synthetic',s=>s.points[0].position_m[0]=NaN,s=>s.points[0].quaternion_wxyz=[0,0,0,0],s=>s.points[0].origin='measured',s=>s.points[2].slot=7,s=>s.points.pop(),s=>s.device_id='',s=>s.packet_sequence='01']){const s=fixture();change(s);const v=previewView(s);assert.equal(v.available,false);assert.equal(v.points.length,0);}
assert.equal(previewView(source,491).available,false);assert.equal(previewView(source,NaN).available,false);
const candidate=neutralDraft(fixture(),'test');
assert.equal(candidate.status,'draft_only');assert.equal(candidate.verified,false);assert.equal(candidate.motor_permission,false);assert.equal(candidate.input_profile,'four_point_sdk_pelvis');assert.equal(candidate.source_evidence.device_id,'PICO');assert.equal(candidate.points[0].origin,'sdk_estimated');assert.equal(candidate.source_evidence.sample_freshness_verified,false);
assert.throws(()=>neutralDraft({...fixture(),connected:false}));
let draft=makeDraft({height_cm:'175',ground_height_source_m:'0.08',forward_yaw_deg:'30',scale:'1',left_wrist_offset_m:'0,0,-0.05',right_wrist_offset_m:'0,0,-0.05'}, {}, 'test');
assert.equal(draft.input_profile,'four_point_sdk_pelvis');assert.equal(draft.calibration_parameters.ground_height_source_m,.08);assert.deepEqual(draft.calibration_parameters.left_wrist_offset_m,[0,0,-.05]);
for(const values of [{scale:'0'},{forward_yaw_deg:'Infinity'},{ground_height_source_m:'NaN'},{left_wrist_offset_m:'1,2'},{right_wrist_offset_m:'1e10,0,0'}])assert.throws(()=>makeDraft(values,{},'test'));
const restored=importDraft(JSON.stringify(draft));assert.equal(restored.verified,false);assert.equal(restored.checks.sides,false);
assert.throws(()=>importDraft(JSON.stringify({...draft,verified:true})));assert.throws(()=>importDraft(JSON.stringify({...draft,hardware_qualified:true})));assert.throws(()=>importDraft('x'.repeat(65537)));
console.log('PICO four-point preview and neutral calibration drafts preserve provenance and never grant control');
const {q1View}=require('../console-web/src/components/pico-setup.js');
function robot(){return {schema:'embodied.q1.sdk-readonly-state/v1',robot_id:'q1',connected:true,fresh:true,read_only:true,motor_permission:false,publication_ready:false,receive_age_ms:10,diagnostics:{native_joint_names:Array.from({length:22},(_,i)=>'joint'+i),native:{position:Array(22).fill(.1),velocity:Array(22).fill(.2),effort:Array(22).fill(.3),temperature:Array(22).fill(35)},imu:{quaternion_wxyz:[1,0,0,0]},sample_time_verified:false,blockers:['clock_relation_missing']}};}
const rv=q1View(robot());assert.equal(rv.available,true);assert.equal(rv.joints.length,22);assert.equal(rv.timeVerified,false);assert.equal(rv.motorPermission,false);assert.match(rv.reason,/clock_relation_missing/);
for(const change of [s=>s.motor_permission=true,s=>s.read_only=false,s=>s.fresh=false,s=>s.connected=false,s=>s.receive_age_ms=2001,s=>s.diagnostics.native.position[0]=NaN,s=>s.diagnostics.native_joint_names.pop()]){const s=robot();change(s);assert.equal(q1View(s).available,false);assert.equal(q1View(s).joints.length,0);}
assert.equal(q1View(robot(),2000).available,false);assert.equal(q1View(null).available,false);
const {recordingControls}=require('../console-web/src/components/pico-setup.js');
assert.deepEqual(recordingControls(null),{start:false,stop:false,export:false,label:'录制未配置'});
assert.equal(recordingControls({...fixture(),five_point_recording:{configured:true,active:false}}).start,true);
assert.equal(recordingControls({...fixture(),five_point_recording:{configured:true,active:true,directory:'/private/recording'}}).stop,true);
assert.equal(recordingControls({...fixture(),source_kind:'replay',five_point_recording:{configured:true,active:false}}).start,false);
const ageRobot=robot();ageRobot.sdk_joint_fresh=true;ageRobot.sdk_imu_fresh=true;ageRobot.sdk_joint_receive_age_ms=1900;ageRobot.sdk_imu_receive_age_ms=1900;
assert.equal(q1View(ageRobot,101).available,false);
ageRobot.sdk_joint_receive_age_ms=1;assert.equal(q1View(ageRobot,101).available,true);assert.equal(q1View(ageRobot,101).imu,null);
const {calibratePreview}=require('../console-web/src/components/pico-setup.js');
const pv=previewView(fixture()),transformed=calibratePreview(pv,{ground_height_source_m:.08,forward_yaw_deg:90,scale:2,left_wrist_offset_m:[.1,0,0],right_wrist_offset_m:[.1,0,0]});
assert.equal(transformed.controlReady,false);assert.equal(transformed.draftApplied,true);assert.ok(Math.abs(transformed.points[1][1])<1e-9);assert.ok(Math.abs(transformed.points[3][0])<1e-9);assert.ok(Math.abs(transformed.points[3][2]-.6)<1e-9);assert.equal(pv.points[1][1],.08);
assert.throws(()=>calibratePreview(pv,{scale:Infinity}));

assert.equal(recordingControls({...fixture(),five_point_recording:{configured:true,saving:true,frame_count:12}}).start,false);
assert.equal(recordingControls({...fixture(),five_point_recording:{configured:true,active:false,export_ready:true,complete:true,frame_count:12}}).export,true);

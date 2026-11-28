'use strict';
const assert=require('node:assert/strict');
const {statusView,view}=require('../console-web/src/components/blinkmorph.js');
const service={connected:true,model_loaded:true,warmup_completed:true};
const baseline={connected:true,phase:'disarmed',runtime_read_only:false,execution_available:true,blockers:[],metrics:{inference_service:service},runtime_diagnostics:{runtime_state:'disarmed',authority:{model_writable:true,model_blockers:[]},blockers:[]}};
let state=statusView(baseline);assert.match(state.summary,/后端已连接.*待命/);assert.equal(state.faults.length,0);assert.match(state.http,/已连接/);assert.match(state.sdk,/已连接/);
const broken={...baseline,phase:'fault',blockers:['failed to fill whole buffer'],latest_inference:{status:'error',error:'failed to fill whole buffer',raw_action_29:null}};
state=statusView(broken);assert.match(state.summary,/后端已连接.*调度器故障/);assert.equal(state.sdkState,'disarmed');assert.match(state.write,/写入配置已启用/);
assert.equal(state.faults.length,1,'duplicate reports merge sources');assert.match(state.faults[0].source,/策略调度.*最近错误记录/);assert.match(state.faults[0].reason,/通信帧未接收完整/);assert.equal(state.faults[0].code,'failed to fill whole buffer');assert.match(state.faults[0].next,/不能区分/);
assert.match(view({backend:broken}).policy.inference,/尚未推理.*故障/,'a pre-inference transport error is not an inference result');
state=statusView({...baseline,latest_inference:broken.latest_inference});assert.equal(state.faults.length,0,'historical error does not invent a current failure');
assert.equal(view({backend:{...baseline,latest_inference:{status:'error',started_at_ns:'123',error:'model_failed'}}}).policy.inference,'推理失败 · model_failed');
state=statusView({...baseline,phase:'fault',blockers:['Resource temporarily unavailable (os error 11)']});assert.match(state.faults[0].reason,/EAGAIN/);
state=statusView({...baseline,phase:'fault'});assert.equal(state.faults[0].code,'fault_reason_not_reported');
state=statusView({...baseline,blockers:['some_unknown_reason']});assert.match(state.faults[0].reason,/暂无对应中文解释/);assert.equal(state.faults[0].code,'some_unknown_reason');
state=statusView({...baseline,metrics:{inference_service:{...service,connected:false}},connected:false});assert.match(state.http,/已连接/);assert.match(state.policy,/未连接/);assert.match(state.sdk,/未连接/);assert.match(state.write,/未知/);
state=statusView(null,'HTTP 503');assert.match(state.summary,/不可用.*HTTP 503/);assert.match(state.sdk,/未知/);assert.equal(state.faults[0].source,'控制服务 HTTP');
state=statusView(baseline,null,'control_owned');assert.match(state.http,/已连接/);assert.match(state.session,/无需申请操作权/);assert.equal(state.faults.length,0);
state=statusView({...baseline,phase:'ready',blockers:['standing_prepared_hold_to_run']});assert.equal(state.faults.length,0,'waiting for operator hold is informational');
console.log('PASS actual status layers, precise fault causes, merged raw reasons, unknowns, operation ownership and no phantom inference');

state=statusView({...baseline,phase:'running',runtime_diagnostics:{...baseline.runtime_diagnostics,audit_logging:{healthy:true,degraded:true,control_blocking:false,dropped:12}}});
assert.match(state.summary,/日志记录降级.*控制继续运行/);assert.doesNotMatch(state.summary,/执行阻塞/);assert.equal(state.faults[0].code,'audit_records_dropped');
state=statusView({...baseline,phase:'running',log_status:{healthy:false,control_blocking:false,failure_reason:'audit_writer_closed'}});
assert.match(state.summary,/日志记录降级/);assert.equal(state.faults[0].source,'策略日志写入');

state=statusView({...baseline,phase:'running',runtime_diagnostics:{...baseline.runtime_diagnostics,audit_logging:{healthy:false,control_blocking:false,failure_reason:'audit_writer_closed'}},log_status:{healthy:false,control_blocking:false,failure_reason:'audit_writer_closed'}});
assert.equal(state.faults.length,1);assert.match(state.summary,/日志记录降级/);assert.doesNotMatch(state.summary,/执行阻塞/);

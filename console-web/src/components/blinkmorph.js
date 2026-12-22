(function(root){'use strict';
function randomId(cryptoSource){
 if(cryptoSource&&typeof cryptoSource.randomUUID==='function')return cryptoSource.randomUUID();
 if(!cryptoSource||typeof cryptoSource.getRandomValues!=='function')throw Error('浏览器缺少安全随机数 API，请使用支持 Web Crypto 的浏览器');
 const bytes=cryptoSource.getRandomValues(new Uint8Array(16));bytes[6]=(bytes[6]&15)|64;bytes[8]=(bytes[8]&63)|128;
 const hex=Array.from(bytes,n=>n.toString(16).padStart(2,'0')).join('');
 return [hex.slice(0,8),hex.slice(8,12),hex.slice(12,16),hex.slice(16,20),hex.slice(20)].join('-');
}
function faultExplanation(code){
 const raw=String(code);
 if(raw.includes('failed to fill whole buffer'))return {reason:'SDK 通信帧未接收完整，本次请求失败',next:'核对 SDK 与 policy-runner 同一时段的读写/重连日志；错误本身不能区分超时、断开或对端退出。'};
 if(/os error 11|temporarily unavailable/i.test(raw))return {reason:'通信读写暂时不可用（EAGAIN / os error 11）',next:'检查响应等待、超时及连接重建日志，确认出错的具体请求。'};
 if(/clock_mapping_stale|imu_clock_mapping_unknown/.test(raw))return {reason:'时钟映射已过期或尚未建立',next:'检查 SDK 与策略服务的时间同步/握手记录，不要把接收时间当成已验证的测量时间。'};
 if(/clock_uncertainty/.test(raw))return {reason:'服务间时钟映射的不确定性超过配置要求',next:'检查同步握手耗时与本机调度延迟。'};
 if(raw==='joint_message_missing')return {reason:'未收到真实关节反馈',next:'核对 HAL 关节话题和厂商驱动状态；停止应仅撤销 policy 并发送全22轴零刚度命令，不应关闭反馈。'};
 if(raw==='runtime_read_only')return {reason:'SDK 当前配置为只读',next:'核对本地部署的 SDK 写入配置及 active 记录。'};
 if(raw==='execution_not_authorized_use_preview')return {reason:'当前为不使能预览模式（电机执行未授权，仅开放软件任务与推理预览）',next:'服务与推理预览均正常；如需真机动作需先配置并授权可写 SDK 契约。'};
 if(/operator_input_expired/.test(raw))return {reason:'操作者按住许可已过期',next:'检查按住状态、窗口焦点及许可心跳；本项不表示模型加载失败。'};
 if(/policy_service_unavailable|scheduler_not_attached/.test(raw))return {reason:'control-core 未连接到策略服务',next:'检查 policy-runner 进程、私有 socket 和连接日志。'};
 if(raw==='sdk_not_connected')return {reason:'策略服务尚未与 SDK 建立有效连接',next:'检查 SDK 进程、127.0.0.1:9733 与认证/握手日志。'};
 if(raw==='policy_model_not_loaded'||raw==='policy_model_not_warmed')return {reason:raw==='policy_model_not_loaded'?'策略模型尚未加载成功':'策略模型预热尚未完成',next:'检查 policy-runner 的模型路径、摘要与加载/预热日志。'};
 if(/timeout|timed out|deadline|expired/i.test(raw))return {reason:'请求或数据未在有效期限内完成',next:'按原始错误检索对应服务日志，确认是请求超时还是数据过期。'};
 if(raw==='fault_reason_not_reported')return {reason:'调度器报告故障，但接口未提供具体原因',next:'查看 policy-runner 与 SDK 日志；页面不会编造故障原因。'};
 if(/stop_and_stand_mc_busy|stop_and_stand_convergence_timeout/.test(raw))return {reason:'本机任务与指令流已全部停止，但 AimDK 运控拒绝切换到 STAND_DEFAULT（MC 返回忙碌/动作占用）',next:'请核对机器人是否处于吊装/零力矩或存在厂商侧动作状态；确认安全后可重切站立或使用遥控器复位 MC。'};
 if(raw==='audit_records_dropped')return {reason:'日志队列拥塞，部分普通记录已丢弃；控制继续运行',next:'检查日志 dropped 与 critical_dropped 计数，故障和停止事件使用独立优先队列。'};
 if(/audit_writer|audit_write_failed|audit_queue_full/.test(raw))return {reason:'日志写入降级；运行日志不撤销机器人控制',next:'检查磁盘和日志状态；实际传感、机械限位与停止检查仍然有效。'};
 return {reason:'后端报告此原因（暂无对应中文解释）',next:'使用原始错误检索对应服务日志。'};
}
function phaseText(value){const names={disarmed:'未使能',idle:'待命',ready:'任务准备就绪',previewing:'参考任务推理预览（不使能）',completed:'参考预览结束（未执行动作）',running:'策略运行中',active_motion:'动作控制中',active_human:'人体跟随中',stopping:'正在停止',fault:'故障'};return value==='disarmed'?'待命（无动作任务）':names[value]?names[value]+'（'+value+'）':String(value||'未知');}
function statusView(backend,failure,sessionFailure){
 const b=backend&&typeof backend==='object'?backend:null,rows=[];
 const add=(source,value)=>{
  if(value===null||value===undefined||value===''||value===false)return;
  if(Array.isArray(value)){value.forEach(v=>add(source,v));return;}
  const code=typeof value==='string'?value:JSON.stringify(value);
  const old=rows.find(row=>row.code===code);
  if(old){if(!old.source.split(' / ').includes(source))old.source+=' / '+source;return;}
  rows.push({source,code,...faultExplanation(code)});
 };
 if(!b){
  const code=String(failure||'backend_state_missing');
  rows.push({source:'控制服务 HTTP',code,reason:'无法读取 control-core 当前状态',next:'检查页面网络、8772 端口和 control-core 日志；下方旧数值不再作为当前状态展示。'});
  return {summary:'控制服务状态不可用 · '+code,level:'fault',http:'不可用',policy:'未知 · 控制服务状态不可用',sdk:'未知 · 控制服务状态不可用',sdkState:'未知',write:'未知',session:'未知',faults:rows};
 }
 const d=b.runtime_diagnostics||{},authority=d.authority||{},service=(b.metrics||{}).inference_service;
 const known=service&&typeof service.connected==='boolean',passthrough=known&&(service.mode==='passthrough'||service.engine==='passthrough'),fault=/fault|error/i.test(String(b.phase||''));
 const info=new Set(['standing_prepared_hold_to_run','standing_prepared_ready']);
 (Array.isArray(b.blockers)?b.blockers:[]).filter(value=>fault||!info.has(value)).forEach(value=>add('策略调度',value));
 add('SDK 执行条件',d.blockers);add('SDK 写入权限',authority.model_blockers);add('SDK 故障',authority.fault);
 const addLog=(name,log)=>{if(log&&log.healthy===false)add(name,log.failure_reason||log.error||'audit_writer_failed');else if(log&&log.degraded===true)add(name,'audit_records_dropped');};
 addLog('SDK 日志写入',d.audit_logging);addLog('策略日志写入',b.log_status);
 if(b.connected===true&&b.runtime_read_only===true)add('SDK 写入配置','runtime_read_only');
 if(known&&!service.connected)add('策略服务连接','policy_service_unavailable');
 if(b.connected!==true)add('SDK 连接','sdk_not_connected');
 if(known&&service.connected&&!passthrough){
  if(service.model_loaded===false)add('模型加载','policy_model_not_loaded');
  else if(service.warmup_completed===false)add('模型预热','policy_model_not_warmed');
 }
 if(b.standing&&b.standing.stage==='fault')add('站姿任务',b.standing.reason);
 if(fault&&b.latest_inference)add('最近错误记录',b.latest_inference.error);
 if(fault&&rows.length===0)add('策略调度','fault_reason_not_reported');
 if(!fault&&b.execution_available===false&&rows.length===0)add('SDK 执行条件','execution_available=false');
 const executionRows=rows.filter(row=>row.source.split(' / ').some(source=>!['SDK 日志写入','策略日志写入'].includes(source)));
 const mcDesc=b.metrics?.x2?.runtime?.mc?.action_desc;
 const x2IdleText=mcDesc==='UPPERBODY_REMOTE_SPLIT'?'上肢模式就绪（UPPERBODY_REMOTE_SPLIT · 直通模式）':mcDesc==='PASSIVE_DEFAULT'?'零力矩安全态（PASSIVE_DEFAULT · 直通模式）':mcDesc==='DAMPING_DEFAULT'?'阻尼安全态（DAMPING_DEFAULT · 直通模式）':mcDesc&&mcDesc!=='STAND_DEFAULT'?`MC: ${mcDesc}（直通模式）`:'站立待命（STAND_DEFAULT · 直通模式）';
 const summary=known&&!service.connected?'后端已连接 · 策略服务未连接':b.connected!==true?'后端已连接 · SDK 未连接':fault?'后端已连接 · 调度器故障（原因见下表）':executionRows.length?'服务已连接 · 动作执行条件待满足（原因见下表）':rows.length?'后端已连接 · 日志记录降级（控制继续运行）':!known?'后端已连接 · 策略服务状态未报告':'后端已连接 · '+({disarmed:'待命',idle:'待命',idle_stand:x2IdleText,locomotion:'平地移动中',upper_body:'上肢与夹爪控制中',read_only:'只读观测中',ready:'任务已准备，等待开始',running:'任务运行中',stopping:'正在停止'}[b.phase]||String(b.phase||'状态未报告'));
 return {summary,level:fault?'fault':rows.length?'warning':'connected',http:'control-core · 已连接',policy:!known?'未报告':service.connected?(passthrough?'policy-runner · 已连接（直通模式·无模型）':'policy-runner · 已连接'):'policy-runner · 未连接',sdk:b.connected===true?'SDK · 已连接':'SDK · 未连接',sdkState:d.runtime_state||'未报告',write:b.connected!==true?'未知 · SDK 未连接':b.runtime_read_only===true?'只读':b.runtime_read_only===false?'写入配置已启用（执行条件另行检查）':'未报告',session:'共享控制台 · 无需申请操作权',faults:rows};
}
function policyView(backend){
 const b=backend||{},metrics=b.metrics||{},service=metrics.inference_service;
 const known=service&&typeof service==='object'&&!Array.isArray(service),online=known&&service.connected===true;
 const passthrough=known&&(service.mode==='passthrough'||service.engine==='passthrough');
 const loaded=online&&service.model_loaded===true,warm=loaded&&service.warmup_completed===true;
 const reasons=(b.blockers||[]).join('；'),fault=/fault|error/i.test(String(b.phase||''));
 let execution;
 if(known&&!online)execution='不可用 · 服务未部署或已断开';
 else if(known&&!passthrough&&(!loaded||!warm))execution='受限 · 模型未就绪';
 else if(!fault&&known&&service.sdk_binding_validated===false)execution='受限 · SDK 启动绑定校验尚未通过';
 else if(fault)execution='故障 · '+(reasons||String(b.phase));
 else if(b.runtime_read_only===true)execution='执行受限 · runtime_read_only'+(reasons?' · '+reasons:'');
 else if(!b.connected||b.execution_available===false)execution='执行受限 · '+(reasons||'运行时未满足执行条件');
 else execution=/running|executing|locomotion|upper_body/i.test(String(b.phase||''))?'任务运行中':'空闲 · 等待任务';
 const latest=b.latest_inference,record=latest&&typeof latest==='object'&&!Array.isArray(latest)&&(typeof latest.started_at_ns==='string'||typeof (latest.trace||{}).inference_sequence==='string'||typeof latest.inference_ms==='number');
 const duration=record&&typeof latest.inference_ms==='number'&&Number.isFinite(latest.inference_ms)&&latest.inference_ms>=0?latest.inference_ms:null;
 const preview=metrics.preview||{};
 return {preview:passthrough?'直通模式（不运行 ONNX 推理）':preview.status==='running'?(preview.input_source==='export_validation_replay'?'验证样本预览（非实时反馈） · 序列 ':'持续预览推理 · 序列 ')+String(preview.sequence)+' · '+String(preview.inference_ms)+' ms · '+Number(preview.observed_hz||0).toFixed(2)+' Hz · P99 '+Number(preview.p99_ms||0).toFixed(2)+' ms · 超20ms '+String(preview.over_20ms??0)+'/'+String(preview.window_samples??0)+' · 未发布':preview.status==='blocked'?'预览暂停 · '+String(preview.error):'等待预览数据',available:!known||(online&&(passthrough||(loaded&&warm))&&service.sdk_binding_validated!==false),service:!known?'policy-runner · 未知 · 旧版状态未报告服务':online?(passthrough?'policy-runner · 已连接（直通模式·无模型）':'policy-runner · 已连接'):'policy-runner · 离线 · 不可用（未部署或已断开）',instance:online?String(service.instance_id||'未知')+' · PID '+String(service.pid??'未知'):'—',engine:online?String(service.engine||'未知')+' · '+String(service.model_contract||'未知')+(service.active_adapter?' · adapter='+String(service.active_adapter):''):'未知',model:!known?'未知 · 未报告模型加载状态':!online?'不可用 · 服务离线':passthrough?'未加载 · 直通模式（Phase 1 无模型）':(loaded?'已加载':'未加载')+' · '+String(service.model_id||'未报告模型')+' · '+(warm?'预热完成':'预热未完成'),execution,inference:known&&!online?'不可用 · 服务离线':passthrough?'直通模式（未执行模型推理）':!record?(/fault|error/i.test(String(b.phase||''))?'尚未推理 · 调度器故障':'尚未运行'):latest.status==='error'?'推理失败 · '+String(latest.error||'原因未报告'):duration===null?'最近一次结果 · 耗时未知':duration.toFixed(2)+' ms · '+(latest.preview_mode?'预览推理 · 未发布':'最近一次结果')};
}
function runtimeScope(backend){
 const b=backend||{},raw=b.runtime_diagnostics&&b.runtime_diagnostics.execution_scope,kind=raw&&raw.kind;
 const trial=kind==='supervised_standing_trial',hoisted=['hoisted_sdk','operational_sdk'].includes(kind),strict=!raw||kind==='physical_qualified'||hoisted;
 const allowed=trial&&Array.isArray(raw.allowed_task_ids)&&raw.allowed_task_ids.length===1&&raw.allowed_task_ids[0]==='standing_neutral';
 return {trial,genericMotion:strict||b.metrics?.preview_tasks===true,neutralStart:strict||(allowed&&b.task==='standing_neutral'),neutralPrepare:strict||allowed,label:b.metrics?.preview_tasks===true?'软件任务与推理预览（不使能） · 电机执行未授权':kind==='operational_sdk'?'控制服务 · SDK真实可写':hoisted?'吊装调试 · SDK真实可写':trial?'受监护试运行 · 仅已站立回中立':strict?'普通strict运行时资格':'未知执行scope · 不开放动作'};
}
function view(state){
 const b=state&&state.backend;if(!b)return {ready:false,executionAvailable:false,reason:'后端不可用'};
 const connected=Boolean(b.connected),readOnly=b.runtime_read_only===true,policy=policyView(b);
 const standing=b.standing||{},standingView={available:standing.available===true,stage:String(standing.stage||'unavailable'),referenceFrame:standing.reference_frame??null,measuredNeutral:connected&&!readOnly&&standing.measured_neutral===true,reason:standing.reason||null};
 return {ready:connected,scope:runtimeScope(b),policy,standing:standingView,readOnly,executionAvailable:connected&&!readOnly&&b.execution_available!==false&&policy.available,connectionStatus:!connected?'未连接':readOnly?'已连接 · 只读 · 未满足执行条件':b.execution_available===false?'已连接 · 未满足执行条件':'已连接',generation:b.generation,phase:String(b.phase),task:b.task||'—',selectedModel:b.selected_model||'未选择',selectedMode:b.mode||'未选择',selectedConfig:b.config_id||'未选择',source:(b.source&&b.source.kind)||'unknown',age:b.source&&b.source.receive_age_ms,reason:(b.blockers||[]).join('；')||'后端条件正常',models:(b.models||[]).filter(m=>m.available),clips:(b.motion_clips||[]).filter(c=>c.available),configs:(b.verified_configs||[]).filter(c=>c.valid&&c.digest),diagnostics:{source:b.source||{},runtime:b.runtime_diagnostics||null},metrics:b.metrics||{}};
}
const PICO_PATH='/v2/mocap/state',FIVE_SLOTS=[0,7,8,20,21],U64_MAX=18446744073709551615n;
function decimalU64(value){if(typeof value!=='string'||! /^(0|[1-9][0-9]{0,19})$/.test(value))throw Error('时间或序号必须为十进制 u64 字符串');const n=BigInt(value);if(n>U64_MAX)throw Error('u64 超出范围');return n;}
function picoView(state,elapsedMs=0){
 const kinds={native:'原生 · 现场来源（不代表电机许可）',synthetic:'合成 · 非现场采集',replay:'回放 · 非现场采集'};
 const kind=state&&state.source_kind,calibration=state&&state.calibration_status;
 const result={valid:false,kind:kinds[kind]?kind:'unknown',source:kinds[kind]||'未知 · 不可用于预览',calibration:calibration==='synthetic_fixture'?'合成 fixture · 非人体标定':calibration==='verified'?'接收端已验证配置（不代表硬件资格）':'标定状态未知',reason:String(state&&state.reason||'等待 PICO v2 接收端'),ageMs:null,points:[],quaternions:[],profile:'unknown',pelvisOrigin:'unknown'};
 try {
  if(!state||state.schema!=='embodied.mocap.state/v2')throw Error('PICO v2 状态格式不符');
  if(!kinds[kind])throw Error('PICO 数据来源未知');
  if(state.calibration_invalidated===true)throw Error('标定已失效，五点已清空');
  if(state.input_valid!==true)throw Error(String(state.reason||'接收端输入无效'));
  if(!Number.isFinite(elapsedMs)||elapsedMs<0||elapsedMs>1e9)throw Error('本机计时无效');
  const latest=state.latest;
  if(!latest||latest.source_kind!==kind)throw Error('接收端与五点来源不一致');
  for(const key of ['source_id','device_id','stream_id','calibration_id','calibration_hash'])if(typeof state[key]!=='string'||!state[key]||latest[key]!==state[key])throw Error('五点会话或配置身份不一致');
  if(decimalU64(latest.calibration_epoch)!==decimalU64(state.calibration_epoch))throw Error('标定代际不一致');
  const profile=state.input_profile;
  if(profile!==undefined&&!['pico-anatomical-five/v2','pico-four-point-sdk-pelvis/v2','pico-sdk-body-pc-receive-time/v2'].includes(profile))throw Error('不支持的 PICO 输入配置');
  if(profile!==undefined&&latest.input_profile!==profile)throw Error('输入配置身份不一致');
  if(profile==='pico-four-point-sdk-pelvis/v2'){
   const expected=['sdk_estimated','ankle_tracker','ankle_tracker','controller','controller'];
   if(!Array.isArray(latest.point_origins)||latest.point_origins.length!==5||!expected.every((value,i)=>latest.point_origins[i]===value))throw Error('四点与估算骨盆来源不一致');
   result.profile='four_point_sdk_pelvis';result.pelvisOrigin='sdk_estimated';
  }else if(profile==='pico-sdk-body-pc-receive-time/v2'){
   const expected=['sdk_estimated','sdk_body','sdk_body','sdk_body','sdk_body'];
   if(state.sample_time_origin!=='pc_sdk_callback'||state.point_tracking_verified!==false||!Array.isArray(latest.point_origins)||latest.point_origins.length!==5||!expected.every((value,i)=>latest.point_origins[i]===value))throw Error('PC 接收时间来源不一致');
   result.profile='sdk_body_pc_receive_time';result.pelvisOrigin='sdk_estimated';
  }else{result.profile='anatomical_five';result.pelvisOrigin=latest.point_origins&&latest.point_origins[0]||'anatomical';}
  decimalU64(latest.packet_sequence);
  const received=decimalU64(state.receiver_monotonic_ns),verified=decimalU64(latest.verified_at_receiver_ns),deadline=decimalU64(latest.valid_until_receiver_ns);
  const elapsedNs=BigInt(Math.ceil(elapsedMs*1e6)),now=received+elapsedNs;
  if(now>U64_MAX||verified>received||deadline<=now)throw Error('PICO 五点已过期');
  if(state.clock_valid_until_receiver_ns!==undefined&&decimalU64(state.clock_valid_until_receiver_ns)<=now)throw Error('接收端时钟映射已过期');
  if(!Array.isArray(latest.slots)||latest.slots.length!==5||!FIVE_SLOTS.every((slot,i)=>latest.slots[i]===slot))throw Error('需要严格的五点槽位 0/7/8/20/21');
  const finiteRows=(rows,width)=>Array.isArray(rows)&&rows.length===5&&rows.every(row=>Array.isArray(row)&&row.length===width&&row.every(v=>typeof v==='number'&&Number.isFinite(v)));
  if(!finiteRows(latest.positions_m,3)||!finiteRows(latest.quaternions_wxyz,4))throw Error('五点位姿缺失或包含非有限数');
  if(!latest.quaternions_wxyz.every(q=>{const n=Math.hypot(...q);return n>=0.9&&n<=1.1;}))throw Error('五点旋转不是有效单位四元数');
  result.valid=true;result.reason=result.profile==='sdk_body_pc_receive_time'?'SDK 五点 · PC 接收时间 · 逐点追踪状态未知':result.pelvisOrigin==='sdk_estimated'?'四点＋SDK 估算骨盆有效 · 估算不等于腰部实测':'五点有效 · 仅显示接收端实际位置';result.ageMs=Number(now-verified)/1e6;
  result.points=latest.positions_m.map(p=>p.slice());result.quaternions=latest.quaternions_wxyz.map(q=>q.slice());
 }catch(e){result.reason=e.message||'PICO v2 输入不可用';}
 return result;
}
function prepare(model,mode,config,configs){if(!['motion','human_h1'].includes(mode))throw Error('模式无效');if(!configs.some(c=>c.id===config&&c.model_id===model&&c.valid&&c.digest))throw Error('请选择匹配模型的已验证配置；草稿不能用于准备。');return {kind:'prepare',model_id:model,mode,config_id:config};}
if(typeof module!=='undefined')module.exports={view,runtimeScope,prepare,picoView,decimalU64,randomId,statusView,faultExplanation};if(!root.document)return;
const $=id=>root.document.getElementById(id),token=root.document.querySelector('meta[name="blinkmorph-token"]').content;
const client='browser-'+(randomId(root.crypto)),headers={'Content-Type':'application/json','X-BlinkMorph-Token':token};let session='shared-console',current=null,busy=false,configs=[],flowBusy=false,flowEpoch=0,recoveryBusy=false,recoverySucceeded=false,recoverySubmitError='';
let tokenRefresh=null,picoReconnectBusy=false,picoReconnectUntil=0,picoReconnectStream=null;
async function refreshControlToken(){
 if(!tokenRefresh)tokenRefresh=(async()=>{const response=await root.fetch('/blinkmorph',{cache:'no-store',signal:AbortSignal.timeout(2500)});if(!response.ok)throw Error('页面服务尚未恢复');const html=await response.text();const match=html.match(/name="blinkmorph-token" content="([^"<>]{1,256})"/);if(!match)throw Error('页面连接标识尚未就绪');headers['X-BlinkMorph-Token']=match[1];})().finally(()=>{tokenRefresh=null;});
 return tokenRefresh;
}
async function api(path,body,timeoutMs=2500){const send=()=>root.fetch(path,{method:body?'POST':'GET',headers,body:body?JSON.stringify(body):undefined,cache:'no-store',signal:AbortSignal.timeout(timeoutMs)});let r=await send();if(r.status===403){await refreshControlToken();if(body&&path!=='/v1/blinkmorph/recovery')throw Error('页面服务已重启，请核对新状态后重新操作');r=await send();}let v;try{v=await r.json();}catch(_){throw Error(`HTTP ${r.status}`);}if(!r.ok)throw Error(v.error||`HTTP ${r.status}`);return v;}
// Read-only recovery polling is not a browser liveness lease. The detached job
// continues when this tab closes, reloads, blurs or loses its network connection.
function showRecovery(value){
 recoveryBusy=['queued','running'].includes(value.status);
 recoverySucceeded=value.status==='succeeded';
 $('recovery-status').textContent=value.message||value.error||'恢复状态未知';
 if(value.status==='failed')$('recovery-status').textContent='恢复失败：'+(value.error||value.message||'未知原因')+'；修正现场条件后可重试。';
 if(value.status==='idle'&&recoverySubmitError)$('recovery-status').textContent=recoverySubmitError;
 controls();
}
async function pollRecovery(){
 try{const wasBusy=recoveryBusy;const value=await api('/v1/blinkmorph/recovery');const finished=wasBusy&&!['queued','running'].includes(value.status);if(finished)current=null;showRecovery(value);if(finished){busy=false;flowBusy=false;await refresh(false);if(recoverySucceeded)$('operation-message').textContent='服务已恢复';}}
 catch(e){recoverySucceeded=false;$('recovery-status').textContent=recoveryBusy?'恢复任务继续运行，正在等待页面服务重新连接…':'恢复状态暂不可读：'+e.message;controls();}
 root.setTimeout(pollRecovery,2000);
}
async function recoverControl(){
 if(recoveryBusy)return;
 flowEpoch++;flowBusy=false;busy=false;recoveryBusy=true;recoverySucceeded=false;recoverySubmitError='';controls();
 $('recovery-status').textContent='正在提交恢复请求，完成后保持未使能…';
 try{const result=await api('/v1/blinkmorph/recovery',{client_id:client,request_id:randomId(root.crypto)},10000);showRecovery(result.recovery);}
 catch(e){recoveryBusy=false;recoverySubmitError='恢复请求未确认：'+e.message; $('recovery-status').textContent=recoverySubmitError;controls();}
}
$('recover-control').addEventListener('click',recoverControl);
pollRecovery();
function options(id,items,label){const e=$(id),old=e.value;e.replaceChildren();for(const item of items){const o=root.document.createElement('option');o.value=item.id;o.textContent=label(item);e.appendChild(o);}if(items.some(i=>i.id===old))e.value=old;}
function configOptions(){options('config',configs.filter(c=>c.model_id===$('model').value),c=>`${c.id} · ${c.digest.slice(0,12)}`);$('config-status').textContent=$('config').value?'配置来自后端已验证不可变资源；草稿仍单独保存。':'没有匹配模型的有效配置；请在后端完成验证/导入。';}
function standingHoldReady(){return current&&current.phase==='running'&&current.standing.available&&['holding','holding_neutral_observed'].includes(current.standing.stage);}
function renderExecutionRestrictions(){
 if(recoverySucceeded){
  const execution=current?.ready?(current.executionAvailable?'动作执行条件正常':'动作仍受限'):'动作状态待确认';
  $('recovery-status').textContent='服务已恢复 · '+execution;
 }
 const temperatures=current?.diagnostics?.runtime?.over_temperature;
 const hot=Array.isArray(temperatures)?temperatures.filter(t=>
  t&&typeof t.joint==='string'&&Number.isFinite(t.reading_raw)&&Number.isFinite(t.limit_raw)
 ):[];
 const box=$('temperature-blockers');
 box.hidden=hot.length===0;
 box.textContent=hot.length?'关节超温（SDK 原始读数）\n'+hot.map(t=>
  jointLabel(t.joint)+' '+t.reading_raw+'，上限 '+t.limit_raw
 ).join('\n'):'';
}
function picoBindingBlocker(){
 const source=current?.diagnostics.runtime?.human_h1_source;
 if(source===undefined)return '';
 if(!source)return 'Q1 尚未配置 H1 输入源';
 const sample=picoSnapshot?.latest;
 if(!sample)return '等待 PICO 五点数据';
 for(const key of ['input_profile','source_id','device_id','calibration_id','calibration_hash','calibration_epoch']){
  if(String(source[key])!==String(sample[key]??picoSnapshot[key]))return 'H1 设备或现场标定不匹配，请检查配置';
 }
 return source.stream_id===sample.stream_id?'':'五点已恢复，等待 H1 自动更新绑定';
}
function renderPicoReconnect(){
 $('pico-reconnect').disabled=picoReconnectBusy||recoveryBusy;
 if(picoReconnectBusy){$('pico-reconnect-status').textContent='正在刷新 PC 连接…';return;}
 if(!picoReconnectUntil)return;
 const valid=picoSnapshot&&picoView(picoSnapshot,monotonicNow()-picoStartedAt).valid;
 const changed=valid&&picoSnapshot.latest?.stream_id!==picoReconnectStream;
 const blocker=valid?picoBindingBlocker():'';
 if(changed&&!blocker&&current?.diagnostics.runtime?.human_h1_source){
  $('pico-reconnect-status').textContent='PICO 数据已恢复，H1 绑定已更新。松开右手扳机后可继续操作。';picoReconnectUntil=0;
 }else if(monotonicNow()>picoReconnectUntil){
  $('pico-reconnect-status').textContent='重连尚未完成：'+(blocker||picoFailure||'请检查 XR Robotics 的 PC 连接和 Send');picoReconnectUntil=0;
 }else $('pico-reconnect-status').textContent=changed?(blocker||'五点已恢复，等待 Q1 绑定状态'):'正在等待新的五点数据，请保持 XR Robotics 已连接并开启 Send。';
}
async function reconnectPico(){
 if(picoReconnectBusy)return;
 picoReconnectBusy=true;picoReconnectUntil=0;renderPicoReconnect();
 picoReconnectStream=picoSnapshot?.latest?.stream_id??null;
 try{
  await api('/v2/mocap/preview/reconnect',{action:'reconnect'},3000);
  picoSnapshot=null;picoFailure='PICO 正在重新连接';renderPico();
  picoReconnectUntil=monotonicNow()+45000;
 }catch(e){$('pico-reconnect-status').textContent='PICO 重连请求失败：'+e.message;}
 finally{picoReconnectBusy=false;renderPicoReconnect();}
}
$('pico-reconnect').addEventListener('click',reconnectPico);
function picoStartBlocker(){
 const pico=picoView(picoSnapshot);
 if(!pico.valid)return picoSnapshot?pico.reason:picoFailure;
 if(pico.kind!=='native'||picoSnapshot.calibration_status!=='verified')return '等待已标定的原生五点';
 if(picoSnapshot.native_deadman_authorized!==true&&picoSnapshot.latest?.native_deadman_released!==true)return '等待头显前台的右手扳机状态';
 if(current?.diagnostics.runtime?.human_h1_transition_configured!==true)return 'Q1 尚未装配 H1 执行配置';
 return picoBindingBlocker();
}
function controls(){renderExecutionRestrictions();renderPicoReconnect();const enabled=Boolean(session&&current&&current.ready&&!busy&&!flowBusy&&!recoveryBusy),execution=enabled&&current.executionAvailable;
 const browsing=Boolean(session&&current&&current.policy.available&&!busy&&!flowBusy&&!recoveryBusy);
 const preview=current?.metrics.preview_tasks===true;
 const isX2=current?.metrics?.robot?.id==='x2'||current?.metrics?.active_adapter==='x2_passthrough';
 const isBfm=!isX2&&(current?.metrics?.active_adapter==='bfm_zero_v18'||$('model').value==='q1-bfm-zero-v18');
 if(isBfm&&$('mode').value==='human_h1')$('mode').value='motion';
 const human=!isX2&&!isBfm&&$('mode').value==='human_h1';
 const hasClip=id=>Boolean(current?.clips?.some(c=>c.id===id));
 const isMimicDrive=!isX2&&!isBfm&&!human&&['walk_forward','walk_backward','walk_left','walk_right','turn_left','turn_right'].some(hasClip);
 $('clip').disabled=!browsing||human;
 const picoBlocker=human?picoStartBlocker():'';
 const triggerState=current?.metrics.pico_trigger_state;
 $('start').textContent=human?'启动 PICO 遥操':isBfm?'执行 BFM 指令':'播放动作';
 $('mode-description').textContent=isBfm
  ?'BFM-Zero v18 适配器（'+(current?.metrics?.inference_service?.engine==='rknn'?'RKNN NPU':'ONNX')+' · 50Hz）：单模型支持站立、零样本倒地自主起身、速度行走与 dance2 舞蹈；切换模型需先停止当前动作。'
  :human
  ? ({awaiting_trigger:picoBlocker||'已待命。松开后按住右手扳机开始跟随。',following:'PICO H1 跟随中。松开右手扳机定格人体姿态，策略继续平衡。',holding:'已定格人体姿态，策略持续平衡。再次按住右手扳机恢复跟随。'})[triggerState]
    ||picoBlocker||'站立保持后，保持自然站姿、双臂垂下，点击启动完成中立对齐。'
  :current?.metrics?.engine==='onnx_cuda'
  ?'动作模型（BlinkMorph / ONNX CUDA）：支持半蹲/坐/躺站起、前后左右行走转向与 dance1 舞蹈；切换模型需先停止当前动作。'
  :'动作模型（BlinkMorph / RKNN）：支持站立起身、前后左右行走转向与 dance1 舞蹈；切换模型需先停止当前动作。';
 const capture=current&&current.metrics.collection;
 $('collection-status').textContent=capture&&capture.status?'采集 '+capture.collection_id+' · '+capture.status+(capture.error?' · '+capture.error:'')+' · 数据完整性待核对':'尚未采集';
 $('enable-control').disabled=!(execution&&current.standing.available&&current.scope.genericMotion&&['disarmed','idle'].includes(current.phase));
 $('stand-up').disabled=!(execution&&current.standing.available&&current.scope.genericMotion);
 if(isX2){
  $('stop-and-stand').textContent='■ 停止所有任务并恢复站立 (Esc / Space)';
  $('stop-and-stand').className='x2-estop-btn';
  $('stop-and-stand').disabled=!(session&&current&&current.ready&&!current.readOnly);
 }else{
  $('stop-and-stand').textContent='停止并回中立';
  $('stop-and-stand').className='';
  $('stop-and-stand').disabled=!(execution&&current.standing.available&&current.scope.neutralPrepare);
 }
 if($('hud-estop'))$('hud-estop').disabled=$('stop-and-stand').disabled;
 $('start').disabled=!(execution&&current.scope.genericMotion&&(isBfm?current.phase==='running':standingHoldReady())&&!picoBlocker&&!(human&&triggerState));
 const drivePanel=$('bfm-drive-panel');
 if(drivePanel){
  drivePanel.hidden=!(isX2||isBfm||isMimicDrive);
  if($('bfm-speed-wrap'))$('bfm-speed-wrap').hidden=!isBfm;
  if($('bfm-speed'))$('bfm-speed').disabled=!isBfm||!browsing;
  if(isX2){
   if($('bfm-drive-status'))$('bfm-drive-status').textContent='平地移动（STAND_DEFAULT · 按住点动 100ms 续期，松开/失焦即发零速；后端 300ms 死人开关兜底）';
   if($('bfm-rot-left'))$('bfm-rot-left').textContent='↺ 左转';
   if($('bfm-rot-right'))$('bfm-rot-right').textContent='↻ 右转';
   if($('bfm-left'))$('bfm-left').textContent='← 左移';
   if($('bfm-right'))$('bfm-right').textContent='→ 右移';
   if($('bfm-back'))$('bfm-back').textContent='↓ 后退';
   if($('bfm-halt'))$('bfm-halt').textContent='■ 零速停步';
   const canX2Drive=Boolean(session&&current&&current.ready&&!current.readOnly&&current.executionAvailable);
   for(const id of ['bfm-rot-left','bfm-fwd','bfm-rot-right','bfm-left','bfm-halt','bfm-right','bfm-back']){
    if($(id))$(id).disabled=!canX2Drive;
   }
  }else if(isBfm){
   if($('bfm-rot-left'))$('bfm-rot-left').textContent='↺ 左旋';
   if($('bfm-rot-right'))$('bfm-rot-right').textContent='↻ 右旋';
   if($('bfm-left'))$('bfm-left').textContent='← 左前转';
   if($('bfm-right'))$('bfm-right').textContent='→ 右前转';
   if($('bfm-back'))$('bfm-back').textContent='↓ 减速/站立';
   const canDrive=Boolean(execution&&current.phase==='running');
   for(const id of ['bfm-rot-left','bfm-fwd','bfm-rot-right','bfm-left','bfm-halt','bfm-right','bfm-back']){
    if($(id))$(id).disabled=!canDrive;
   }
  }else{
   if($('bfm-rot-left'))$('bfm-rot-left').textContent='↺ 左转';
   if($('bfm-rot-right'))$('bfm-rot-right').textContent='↻ 右转';
   if($('bfm-left'))$('bfm-left').textContent='← 左移';
   if($('bfm-right'))$('bfm-right').textContent='→ 右移';
   if($('bfm-back'))$('bfm-back').textContent='↓ 后退';
   const canMimic=Boolean(isMimicDrive&&execution&&current.phase==='running'&&current.selectedMode==='motion');
   const btnMap=[['bfm-fwd','walk_forward'],['bfm-back','walk_backward'],['bfm-left','walk_left'],['bfm-right','walk_right'],['bfm-rot-left','turn_left'],['bfm-rot-right','turn_right']];
   for(const [id,clipId] of btnMap){if($(id))$(id).disabled=!(canMimic&&hasClip(clipId));}
   if($('bfm-halt'))$('bfm-halt').disabled=!canMimic;
  }
 }
 $('stop').disabled=!session||busy;
 $('damped-stop').disabled=!session||busy||recoveryBusy;
 $('stop').disabled=!session||busy||recoveryBusy;
 $('recover-control').disabled=recoveryBusy;
 for(const id of ['config','mode'])$(id).disabled=!browsing||(id==='mode'&&isBfm);
 $('model').disabled=!browsing||['running','stopping'].includes(current?.phase||'');
 if($('prepare-task'))$('prepare-task').disabled=!(preview&&enabled&&!human);
 if($('preview-task'))$('preview-task').disabled=!(preview&&enabled&&current.phase==='ready');
 if($('cancel-task'))$('cancel-task').disabled=!(preview&&session&&!busy);
 if(preview){$('stop').disabled=true;$('damped-stop').disabled=true;$('recover-control').disabled=true;}
}

const jointLabels={hip_pitch:'髋俯仰',hip_roll:'髋横滚',hip_yaw:'髋偏航',knee:'膝',ankle_pitch:'踝俯仰',ankle_roll:'踝横滚',shoulder_pitch:'肩俯仰',shoulder_roll:'肩横滚',shoulder_yaw:'肩偏航',elbow:'肘'};
function jointLabel(id){
 const pair=/^(left|right)_(.+)_joint$/.exec(id);
 if(pair&&jointLabels[pair[2]])return (pair[1]==='left'?'左':'右')+jointLabels[pair[2]];
 return {waist_roll_joint:'腰横滚',waist_yaw_joint:'腰偏航'}[id]||id;
}
function standingPoseError(message){
 const code='standing_pose_outside_half_squat_window';
 if(message===code)return '当前姿态与起身参考不匹配。';
 if(!message.startsWith(code+':'))return null;
 try{
  const d=JSON.parse(message.slice(code.length+1));
  const rad=n=>Number(n).toFixed(3)+' rad';
  const reasons=d.joints.map(j=>jointLabel(j.name)+'实测 '+rad(j.actual_rad)+'，参考 '+rad(j.reference_rad)+'，相差 '+rad(j.difference_rad)+'，允许 '+rad(j.limit_rad));
  if(d.joint_count>d.joints.length)reasons.push('另有 '+(d.joint_count-d.joints.length)+' 个关节偏差超限');
  if(!d.gravity_matches)reasons.push('骨盆朝向偏差 '+d.gravity_angle_deg.toFixed(1)+'°，允许 '+d.gravity_limit_deg.toFixed(1)+'°');
  const reference=({seated:'坐姿',half_squat:'半蹲'})[d.reference_kind]||'';
  return ['起身姿态不匹配（'+reference+'参考第 '+d.frame+' 帧）',...reasons].join('\n');
 }catch{return '当前姿态与起身参考不匹配。';}
}
function operationError(error){
 const poseError=standingPoseError(error.message);
 if(poseError)return poseError;
 if(/generation_conflict|stale_control_generation/.test(error.message)){
  return current&&current.phase==='fault'?'任务已因后端故障停止：'+current.reason+'；操作状态已刷新。':'操作期间任务状态已变化；状态已刷新，请按当前状态操作。';
 }
 if(error.message==='standing_upright_pose_required')return '骨盆倾斜超出起身允许范围。';
 if(error.message==='pico_teleop_requires_upright_standing')return '当前关节和 IMU 反馈超出允许的站姿范围。';
 return error.message;
}
async function command(value){if(busy||(recoveryBusy&&!['stop','cancel'].includes(value.kind)))return false;if(current&&((['prepare','prepare_stand','select_motion','switch_mode','stand_up'].includes(value.kind)&&!current.scope.genericMotion)||(value.kind==='start'&&!current.scope.neutralStart)||(value.kind==='stop_and_stand'&&!current.scope.neutralPrepare))){$('operation-message').textContent='执行scope仅允许已站立回中立；当前任务或白名单不符';return;}if(['prepare','prepare_stand','start','stand_up','stop_and_stand'].includes(value.kind)&&(!current||!current.executionAvailable)&&!(value.kind==='prepare'&&current?.metrics.preview_tasks===true)){$('operation-message').textContent=current&&current.readOnly?'runtime_read_only':'运行时未满足执行条件';return;}busy=true;controls();try{const v=await api('/v1/blinkmorph/commands',{client_id:client,session_id:session,request_id:randomId(root.crypto),expected_generation:current.generation,command:value});if(current&&Number.isSafeInteger(v.receipt.generation)){current.generation=v.receipt.generation;current.phase=v.receipt.phase;}$('operation-message').textContent=`后端接受：${v.receipt.phase} · 软件确认；物理完成未知`;return true;}catch(e){if(/generation_conflict|stale_control_generation/.test(e.message))await refresh(false);$('operation-message').textContent=operationError(e);return false;}finally{busy=false;await refresh(false);}}
// Browser lifetime never controls the running robot task.
async function release(){}
async function holdStart(){if(!current||!current.executionAvailable)return;if(current.phase==='ready')await command({kind:'start'});controls();}

$('model').addEventListener('change',async()=>{
 configOptions();controls();
 const chosen=$('model').value;
 if(chosen&&current&&chosen!==current.selectedModel){
  await command({kind:'select_model',model_id:chosen});
 }
});$('config').addEventListener('change',controls);
$('mode').addEventListener('change',()=>{controls();if(current?.metrics.preview_tasks)command({kind:'switch_mode',mode:$('mode').value});});
$('clip').addEventListener('change',()=>{if(current?.metrics.preview_tasks)command({kind:'select_motion',clip_id:$('clip').value});});
if($('prepare-task'))$('prepare-task').addEventListener('click',async()=>{if(!await command({kind:'select_motion',clip_id:$('clip').value}))return;await command(prepare($('model').value,$('mode').value,$('config').value,configs));});
if($('preview-task'))$('preview-task').addEventListener('click',()=>command({kind:'preview'}));
if($('cancel-task'))$('cancel-task').addEventListener('click',()=>command({kind:'cancel'}));
async function controllerAction(kind){
 if(flowBusy)return;const intent=++flowEpoch;flowBusy=true;controls();
 try{
  if(kind==='play'&&!((current?.metrics?.active_adapter==='bfm_zero_v18'?current.phase==='running':standingHoldReady())&&current.executionAvailable))throw Error('请先进入站立保持，并确认执行链路正常');
  const clip=$('clip').value, mode=$('mode').value;
  const continuous=current&&current.phase==='running'&&current.selectedMode==='motion'&&mode==='motion'&&kind!=='disable';
  if(!continuous)await release();
  if(kind==='disable'){await command({kind:'stop'});return;}
  if(kind==='play'){
   if(mode==='human_h1'){
    const blocker=picoStartBlocker();if(blocker)throw Error(blocker);
    await command({kind:'switch_mode',mode:'human_h1'});
    return;
   }
   if(!await command({kind:'select_motion',clip_id:clip}))return;
   if(!(current&&current.phase==='running')&&!await command(prepare($('model').value,mode,$('config').value,configs)))return;
  }else if(!await command({kind:kind==='enable'?'prepare_stand':kind==='stand'?'stand_up':'stop_and_stand'}))return;
  const deadline=Date.now()+6000;
  while(current&&current.phase==='stopping'&&Date.now()<deadline){await new Promise(resolve=>root.setTimeout(resolve,100));await refresh(false);}
  if(kind==='enable'){if(!current||current.phase!=='ready')throw Error('使能准备未完成');$('operation-message').textContent='准备完成。点击“站起来”时检查当前起身姿态。';return;}
  if(current&&current.phase==='running')return;
  if(!current||current.phase!=='ready')throw Error('任务未就绪：'+String(current&&current.reason));
  if(intent!==flowEpoch)throw Error('控制操作已取消');
  await holdStart();
 }catch(e){$('operation-message').textContent=e.message;}
 finally{flowBusy=false;controls();}
}
let x2JogTimer=null,x2JogDir=null;
function isX2Active(){return current?.metrics?.robot?.id==='x2'||current?.metrics?.active_adapter==='x2_passthrough';}
function x2VelFor(dir){
 const vx=Number($('x2-cfg-vx')?.value||0.25),vy=Number($('x2-cfg-vy')?.value||0.50),wz=Number($('x2-cfg-wz')?.value||0.30);
 if(dir==='walk_forward')return [vx,0,0];
 if(dir==='walk_backward')return [-vx,0,0];
 if(dir==='walk_left')return [0,vy,0];
 if(dir==='walk_right')return [0,-vy,0];
 if(dir==='turn_left')return [0,0,wz];
 if(dir==='turn_right')return [0,0,-wz];
 return [0,0,0];
}
async function sendX2Locomotion(vx,vy,wz){
 try{
  const r=await root.fetch('/v1/skills/locomotion',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({request_id:randomId(root.crypto),vx_m_s:vx,vy_m_s:vy,wz_rad_s:wz,ttl_ms:300}),cache:'no-store'});
  let v={};try{v=await r.json();}catch(_){}
  if($('operation-message')){
   const err=String(v.error||'unknown');
   const hint=err.includes('locomotion_rejected_in_state')?'当前处于上肢控制模式，请先点击「切回站立模式」后再移动':err;
   $('operation-message').textContent=r.ok?`✓ X2 移动下发 (${vx.toFixed(2)}, ${vy.toFixed(2)}, ${wz.toFixed(2)}) -> HTTP ${r.status}`:`✗ X2 移动被拒 (${r.status}): ${hint}`;
   $('operation-message').className='control-cell '+(r.ok?'op-ok':'op-err');
  }
 }catch(e){if($('operation-message')){$('operation-message').textContent='✗ X2 移动请求失败: '+e.message;$('operation-message').className='control-cell op-err';}}
}
function stopX2Jog(sendZero=true){
 if(x2JogTimer){root.clearInterval?.(x2JogTimer);x2JogTimer=null;}
 const was=x2JogDir!==null;x2JogDir=null;
 if(sendZero&&was&&isX2Active()&&!current?.readOnly)void sendX2Locomotion(0,0,0);
}
function startX2Jog(dir){
 if(!isX2Active()||current?.readOnly)return;
 stopX2Jog(false);x2JogDir=dir;
 const [vx,vy,wz]=x2VelFor(dir);void sendX2Locomotion(vx,vy,wz);
 x2JogTimer=root.setInterval(()=>{
  if(x2JogDir!==dir||current?.readOnly){stopX2Jog(true);return;}
  const [cvx,cvy,cwz]=x2VelFor(dir);void sendX2Locomotion(cvx,cvy,cwz);
 },100);
}
async function sendX2Stop(reason){
 stopX2Jog(false);
 if($('operation-message'))$('operation-message').textContent='正在发送 X2 停止并恢复站立 (STAND_DEFAULT)…';
 try{
  const r=await root.fetch('/v1/stop',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({request_id:randomId(root.crypto),reason}),cache:'no-store'});
  let v={};try{v=await r.json();}catch(_){}
  if($('operation-message'))$('operation-message').textContent=r.ok?'X2 停止并恢复站立已受理 (HTTP 202)，等待实机确认 STAND_DEFAULT':`X2 停止被拒 (${r.status}): ${v.error||'unknown'}`;
 }catch(e){if($('operation-message'))$('operation-message').textContent='X2 停止请求失败: '+e.message;}
}
$('enable-control').addEventListener('click',()=>controllerAction('enable'));
$('stand-up').addEventListener('click',()=>controllerAction('stand'));
$('stop-and-stand').addEventListener('click',()=>{if(isX2Active())void sendX2Stop('console_button');else controllerAction('neutral');});
$('start').addEventListener('click',()=>controllerAction('play'));
let desiredWalkHold=null,activeWalkHold=null,walkHoldSyncing=false,activeWalkKey=null;
async function syncWalkHold(){
 if(walkHoldSyncing)return;
 walkHoldSyncing=true;
 try{
  while(desiredWalkHold!==activeWalkHold){
   const target=desiredWalkHold;
   if(!current||current.phase!=='running'||current.metrics?.active_adapter==='bfm_zero_v18'||current.selectedMode!=='motion'){
    activeWalkHold=null;desiredWalkHold=null;break;
   }
   while(busy){await new Promise(r=>root.setTimeout(r,20));}
   if(desiredWalkHold!==target)continue;
   if(target){
    if(!current.clips?.some(c=>c.id===target.clip)){activeWalkHold=null;desiredWalkHold=null;break;}
    if($('clip'))$('clip').value=target.clip;
    const ok=await command({kind:'select_motion',clip_id:target.clip});
    if(ok){
     activeWalkHold=target;
     if($('bfm-drive-status'))$('bfm-drive-status').textContent=`按住行走中：${target.label}（${target.clip}）· 松开平滑回站立`;
    }else{
     activeWalkHold=null;desiredWalkHold=null;
     if($('bfm-drive-status'))$('bfm-drive-status').textContent=`方向指令未执行：${target.label} · ${$('operation-message')?.textContent||'请查看上方提示'}`;
     break;
    }
   }else{
    const ok=await command({kind:'stop_and_stand'});
    activeWalkHold=null;
    if($('bfm-drive-status'))$('bfm-drive-status').textContent=ok?'松开按键：正在平滑收步恢复站立…':`停步指令未执行：${$('operation-message')?.textContent||'请查看上方提示'}`;
   }
  }
 }finally{walkHoldSyncing=false;}
}
function setWalkHold(clip,label){
 if(!current||current.phase!=='running'||current.metrics?.active_adapter==='bfm_zero_v18'||current.selectedMode!=='motion')return;
 if(clip){
  if(desiredWalkHold&&desiredWalkHold.clip===clip)return;
  desiredWalkHold={clip,label};
 }else{
  if(!desiredWalkHold&&!activeWalkHold)return;
  desiredWalkHold=null;
 }
 syncWalkHold();
}
async function bfmDrive(vxMmS,wzMradS,label,mimicClip){
 if(!current||current.phase!=='running')return;
 if(current.metrics?.active_adapter==='bfm_zero_v18'){
  const ok=await command({kind:'set_velocity',vx_mm_s:vxMmS,wz_mrad_s:wzMradS});
  if($('bfm-drive-status'))$('bfm-drive-status').textContent=ok?`BFM 行走指令已下发：${label}（vx=${(vxMmS/1000).toFixed(2)} m/s, wz=${(wzMradS/1000).toFixed(2)} rad/s）`:`BFM 指令未执行：${$('operation-message')?.textContent||'请查看上方提示'}`;
  return;
 }
 if(current.selectedMode!=='motion')return;
 if(!mimicClip){
  desiredWalkHold=null;activeWalkKey=null;
  const ok=await command({kind:'stop_and_stand'});
  activeWalkHold=null;
  if($('bfm-drive-status'))$('bfm-drive-status').textContent=ok?'已触发平滑收步站立（回中立保持）':`停步指令未执行：${$('operation-message')?.textContent||'请查看上方提示'}`;
  return;
 }
 setWalkHold(mimicClip,label);
}
function bfmSpeedMm(){return Number($('bfm-speed')?.value||250);}
function bindDriveButton(id,bfmArgs,mimicClip,mimicLabel){
 const el=$(id);if(!el)return;
 el.addEventListener('pointerdown',e=>{
  if(el.disabled)return;
  if(isX2Active()){
   e.preventDefault();
   try{el.setPointerCapture?.(e.pointerId);}catch{}
   startX2Jog(mimicClip);return;
  }
  if(current?.metrics?.active_adapter==='bfm_zero_v18'){
   bfmDrive(...bfmArgs(),mimicClip);return;
  }
  e.preventDefault();
  try{el.setPointerCapture?.(e.pointerId);}catch{}
  setWalkHold(mimicClip,mimicLabel);
 });
 const releaseBtn=()=>{
  if(isX2Active()){stopX2Jog(true);return;}
  if(current?.metrics?.active_adapter==='bfm_zero_v18')return;
  setWalkHold(null,'松开回站立');
 };
 el.addEventListener('pointerup',releaseBtn);
 el.addEventListener('pointercancel',releaseBtn);
 el.addEventListener('pointerleave',()=>{if(isX2Active()&&x2JogDir===mimicClip)stopX2Jog(true);});
 el.addEventListener('click',e=>{
  // Keyboard-activated click fallback when pointerdown didn't fire
  if(e.detail===0&&current?.metrics?.active_adapter==='bfm_zero_v18')bfmDrive(...bfmArgs(),mimicClip);
 });
}
bindDriveButton('bfm-fwd',()=>[bfmSpeedMm(),0,'前进'],'walk_forward','前进');
bindDriveButton('bfm-back',()=>[0,0,'减速/原地站立'],'walk_backward','后退');
bindDriveButton('bfm-left',()=>[bfmSpeedMm(),250,'左前转'],'walk_left','左移');
bindDriveButton('bfm-right',()=>[bfmSpeedMm(),-250,'右前转'],'walk_right','右移');
bindDriveButton('bfm-rot-left',()=>[0,250,'原地左旋'],'turn_left','左转');
bindDriveButton('bfm-rot-right',()=>[0,-250,'原地右旋'],'turn_right','右转');
if($('bfm-halt'))$('bfm-halt').addEventListener('click',()=>{if(isX2Active()){stopX2Jog(false);void sendX2Locomotion(0,0,0);}else bfmDrive(0,0,'停步站立',null);});
function keyToMimicDrive(k){
 if(k==='ArrowUp'||k==='w'||k==='W')return {clip:'walk_forward',label:'前进',bfm:()=>[bfmSpeedMm(),0,'前进']};
 if(k==='ArrowDown'||k==='s'||k==='S')return {clip:'walk_backward',label:'后退',bfm:()=>[0,0,'停步站立']};
 if(k==='ArrowLeft'||k==='a'||k==='A')return {clip:'walk_left',label:'左移',bfm:()=>[bfmSpeedMm(),250,'左前转']};
 if(k==='ArrowRight'||k==='d'||k==='D')return {clip:'walk_right',label:'右移',bfm:()=>[bfmSpeedMm(),-250,'右前转']};
 if(k==='q'||k==='Q')return {clip:'turn_left',label:'左转',bfm:()=>[0,250,'原地左旋']};
 if(k==='e'||k==='E')return {clip:'turn_right',label:'右转',bfm:()=>[0,-250,'原地右旋']};
 return null;
}
root.addEventListener?.('keydown',e=>{
 if(isX2Active()){
  const tag=(e.target&&e.target.tagName||'').toUpperCase();
  if(['INPUT','SELECT','TEXTAREA'].includes(tag))return;
  if(e.key==='Escape'||(e.key===' '&&!e.repeat)){e.preventDefault();void sendX2Stop('hotkey_'+e.key);return;}
  if(e.repeat)return;
  const m=keyToMimicDrive(e.key);if(!m)return;
  e.preventDefault();activeWalkKey=e.key.toLowerCase();startX2Jog(m.clip);return;
 }
 if(e.repeat||!current||current.phase!=='running')return;
 if(current.metrics?.active_adapter!=='bfm_zero_v18'&&current.selectedMode!=='motion')return;
 const tag=(e.target&&e.target.tagName||'').toUpperCase();
 if(['INPUT','SELECT','TEXTAREA'].includes(tag))return;
 const k=e.key;
 if(k===' '){e.preventDefault();bfmDrive(0,0,'停步站立',null);return;}
 const m=keyToMimicDrive(k);if(!m)return;
 e.preventDefault();
 if(current.metrics?.active_adapter==='bfm_zero_v18'){
  bfmDrive(...m.bfm(),m.clip);
 }else{
  activeWalkKey=k.toLowerCase();
  setWalkHold(m.clip,m.label);
 }
});
root.addEventListener?.('keyup',e=>{
 if(!activeWalkKey)return;
 if(e.key.toLowerCase()===activeWalkKey){
  activeWalkKey=null;
  if(isX2Active()){stopX2Jog(true);return;}
  setWalkHold(null,'松开回站立');
 }
});
root.addEventListener?.('blur',()=>{
 if(x2JogDir){activeWalkKey=null;stopX2Jog(true);}
 if(activeWalkKey||desiredWalkHold||activeWalkHold){
  activeWalkKey=null;
  setWalkHold(null,'失焦回站立');
 }
});
root.document?.addEventListener?.('visibilitychange',()=>{if(root.document.hidden&&x2JogDir){activeWalkKey=null;stopX2Jog(true);}});
function motorPowerText(result){
 if(result.success&&result.command_sent&&(result.axes===22||result.axes===21))return (result.mode==='damped'?'阻尼停止':'无阻尼失能')+'：全'+result.axes+'轴 stiffness=0、damping='+result.damping+' 命令已发布；关节反馈继续，机械效果需现场核对。';
 return '停止未确认：'+(result.error||'设备状态未知');
}
async function disableMotors(mode='passive'){
 if(busy)return;
 if(!root.confirm(mode==='damped'?'停止 policy 并向全22轴发送 stiffness=0、damping=5 的阻尼停止命令？请保持可靠支撑。':'无阻尼失能后关节可自由活动。确认吊架或可靠支撑已承重，再停止 policy 并发送全22轴零刚度、零阻尼命令。'))return;
 flowEpoch++;await release();busy=true;controls();
 $('operation-message').textContent='正在停止 policy 并发送全22轴停止命令，保持驱动与反馈运行…';
 try{const result=await api('/v1/blinkmorph/motor-power',{client_id:client,session_id:session,request_id:randomId(root.crypto),support_confirmed:true,mode},60000);
  const message=motorPowerText(result);$('operation-message').textContent=message;
  $('motor-power-status').textContent='最近停止结果：'+message+' · '+new Date().toLocaleTimeString();
 }catch(e){$('operation-message').textContent='停止未确认：'+e.message;}
 finally{busy=false;await refresh(false);controls();}
}
$('stop').addEventListener('click',()=>disableMotors('passive'));
$('damped-stop').addEventListener('click',()=>disableMotors('damped'));
async function processAction(profile,action){try{await api('/v1/blinkmorph/processes',{client_id:client,session_id:session,request_id:randomId(root.crypto),profile,action});$('operation-message').textContent='本机进程操作已接受。';await processes();}catch(e){$('operation-message').textContent=e.message;}}
async function processes(){const v=await api('/v1/blinkmorph/processes');$('processes').replaceChildren();for(const p of v.profiles){const row=root.document.createElement('p'),text=root.document.createElement('span');text.textContent=`${p.profile} · ${p.source_kind} · ${p.phase}${p.reason?' · '+p.reason:''} `;row.appendChild(text);for(const action of p.enabled?['start','stop']:[]){const b=root.document.createElement('button');b.type='button';b.textContent=action==='start'?'启动':'停止';b.disabled=!p.enabled||!session||(action==='start'&&p.phase==='running');b.addEventListener('click',()=>processAction(p.profile,action));row.appendChild(b);}$('processes').appendChild(row);}}
function renderPolicy(policy){for(const [id,value] of [['preview-status',policy.preview||'未知'],['policy-service',policy.service],['policy-instance',policy.instance],['policy-engine',policy.engine],['policy-model',policy.model],['policy-execution',policy.execution],['inference',policy.inference]])$(id).textContent=value;}
let lastRead='尚未成功读取';const faultRows=[];
function renderStatus(backend,failure,sessionFailure){
 const state=statusView(backend,failure,sessionFailure);
 const sdkCheck=backend&&backend.metrics&&backend.metrics.inference_service&&backend.metrics.inference_service.sdk_binding_validated;
 const serviceMode=backend?.runtime_diagnostics?.execution_scope?.kind==='operational_sdk';
 $('startup-check').textContent=serviceMode&&sdkCheck===true?'服务就绪 · 动作条件在显式操作时检查（未发送动作）':sdkCheck===true?'已通过 · 任务绑定与停止校验（未发布动作目标）':sdkCheck===false?'未通过或正在校验 · 查看故障原因':'未报告';
 $('message').textContent=state.summary;$('message').className='notice console-notice status-'+state.level;
 for(const [id,value] of [['http-status',state.http],['sdk-status',state.sdk],['sdk-state',phaseText(state.sdkState)],['sdk-write',state.write],['session-status',state.session],['last-state-read',lastRead]])$(id).textContent=value;
 const rows=state.faults.length?state.faults:[{source:'—',reason:'当前未报告故障或执行阻塞',code:'—',next:'—'}];
 for(let i=0;i<rows.length;i++){
  if(!faultRows[i]){const node=root.document.createElement('tr'),cells=[];for(let j=0;j<4;j++){const cell=root.document.createElement('td'),value=root.document.createElement('div');value.className='control-cell';cell.appendChild(value);node.appendChild(cell);cells.push(value);}$('fault-list').appendChild(node);faultRows.push({node,cells});}
  faultRows[i].node.hidden=false;[rows[i].source,rows[i].reason,rows[i].code,rows[i].next].forEach((value,j)=>faultRows[i].cells[j].textContent=value);
 }
 for(let i=rows.length;i<faultRows.length;i++)faultRows[i].node.hidden=true;
 $('fault-count').textContent=String(state.faults.length);
 if($('tab-fault-badge')){$('tab-fault-badge').textContent=String(state.faults.length);$('tab-fault-badge').className='tab-badge'+(state.faults.length?' has-faults':'');}
}
async function refresh(poll=true){try{const state=await api('/v1/blinkmorph/state');if(!state||!state.backend)throw Error('backend_state_missing');if(state.motor_power&&state.motor_power.operation==='joint_stop')$('motor-power-status').textContent='最近停止结果（非持续监测）：'+motorPowerText(state.motor_power);const next=view(state);if(current&&next.generation<current.generation&&next.policy.instance===current.policy.instance){if(poll)root.setTimeout(refresh,current?.metrics.preview_tasks?100:1500);return;}current=next;root.EdgeConsole?.render(state.backend);lastRead=new Date().toLocaleTimeString();configs=current.configs;renderPolicy(current.policy);$('phase').textContent=phaseText(current.phase)+(current.readOnly?' · 只读':!current.ready?' · SDK 未连接':'');$('generation').textContent=String(current.generation);const identity=state.backend.connected?((state.backend.runtime_diagnostics||{}).execution_identity||{}):{};for(const [id,key] of [['execution-session','runtime_session'],['execution-highest','highest_control_epoch'],['execution-active','active_control_epoch']])$(id).textContent=String(identity[key]??'—');const stand=current.standing;const stages={awaiting_pose:'已准备，等待起身请求',idle:'空闲待命',read_only:'只读观测（不写硬件）',stopping:'等待恢复 STAND_DEFAULT…',stood_stable:'已确认稳定站立 (STAND_DEFAULT)',stop_failed:'停止恢复失败',unavailable:'当前模型无站立计划',waiting_for_measured_stop:current.scope.trial?'原动作已撤销，等待发布时间兼容停止观测（未确认采样时间）':'原动作已撤销，等待实测停止',holding_neutral_observed:'中立已观测 · 发布时间兼容观测 / 未确认采样时间',recovery:'起身参考',settling:'稳定姿态',returning_neutral:'平滑回中立',holding:'持续推理保持中立',fault:'站立任务故障'};$('standing-status').textContent=!current.ready?'运行时未连接':!current.executionAvailable?'站立未开放：'+current.reason:(stand.reason&&current.phase==='fault'?'调度故障：'+stand.reason:(current.metrics.pico_trigger_state==='following'?'PICO H1 跟随中':current.metrics.pico_trigger_state==='holding'?'PICO 定格保持':(({disabled:'策略未使能',enabled:'使能就绪',playing_motion:'播放动作',teleoperating:'PICO H1 遥操',standing:'站立参考',lying:'躺姿参考'})[current.metrics.control_state]||'')+' · '+(stages[stand.stage]||stand.stage)))+(stand.referenceFrame===null?'':' · 原始帧 '+stand.referenceFrame)+(stand.measuredNeutral&&!current.scope.trial?' · 中立关节姿态已确认':current.scope.trial?' · 未确认采样时间':'');$('task').textContent=current.task;$('selection-state').textContent=`后端当前：模型 ${current.selectedModel} · 模式 ${current.selectedMode} · 配置 ${current.selectedConfig}`+(current.metrics.model_artifacts?.manifest_sha256?' · '+(current.selectedMode==='human_h1'?'PICO H1图 ':'动作图 ')+String(current.metrics.model_artifacts[current.selectedMode==='human_h1'?'human_h1_sha256':'motion_sha256']).slice(0,12):'');$('source').textContent=({mock:'模拟 SDK 执行 · 非真机',hardware:'硬件执行配置 · 资格由运行时检查',synthetic:'合成运行时观测 · 非真机'}[current.source]||current.source+' · 执行环境待确认');$('published').textContent=String(current.metrics.published??current.metrics.published_count??'—');$('age').textContent=current.age==null?'—':current.age+' ms';$('blockers').textContent=current.scope.label+' · '+current.reason;$('diagnostics').textContent=JSON.stringify(current.diagnostics);options('model',current.models,m=>m.id);if(current.selectedModel&&current.models.some(m=>m.id===current.selectedModel))$('model').value=current.selectedModel;const clipTitles={walk_forward:'前进 · walk_forward',walk_backward:'后退 · walk_backward',walk_left:'左移 · walk_left',walk_right:'右移 · walk_right',turn_left:'左转 · turn_left',turn_right:'右转 · turn_right',dance1_subject1:'LAFAN1 Dance1-1 · dance1_subject1',dance1_subject2:'LAFAN1 Dance1-2 · dance1_subject2',dance1_subject3:'LAFAN1 Dance1-3 · dance1_subject3',motiondecode_dance_Pendulum_Shake_2_81574456:'Pendulum Shake 2 舞蹈 · motiondecode_dance_Pendulum_Shake_2_81574456',motiondecode_dance_30sexy_7b395bf5:'30sexy 舞蹈 · motiondecode_dance_30sexy_7b395bf5',motiondecode_dance_Bloom_And_Fall_Flower_Shake_88c97064:'Bloom And Fall Flower Shake 舞蹈 · motiondecode_dance_Bloom_And_Fall_Flower_Shake_88c97064',motiondecode_dance_Unintentional_d0a5e41f:'Unintentional 舞蹈 · motiondecode_dance_Unintentional_d0a5e41f'};
options('clip',current.clips,c=>clipTitles[c.id]||c.label||c.id);configOptions();renderStatus(state.backend,null,null);try{await processes();}catch(e){$('processes').textContent='离线工具状态不可用 · '+e.message;}}catch(e){current=null;renderPolicy({service:'policy-runner · 不可用 · 控制台失联',instance:'—',engine:'未知',model:'未知 · 控制台失联',execution:'不可用 · 控制台失联',inference:'不可用 · 控制台失联'});$('phase').textContent='未知 · 控制服务状态不可用';$('standing-status').textContent='未知 · 控制服务状态不可用';for(const id of ['generation','execution-session','execution-highest','execution-active','task','source','published','age','selection-state','blockers','diagnostics'])$(id).textContent='— · 当前状态不可用';renderStatus(null,e.message);}controls();if(poll)root.setTimeout(refresh,current?.metrics.preview_tasks?100:isX2Active()?400:1500);}
let managedRunning={};
async function refreshServices(){
 try{const status=await api('/v1/blinkmorph/services');for(const role of ['sdk','policy','console']){
  const row=status.roles[role],running=row.running;managedRunning[role]=running;
  const passthrough=current?.metrics?.inference_service?.mode==='passthrough'||isX2Active();
  let health=running?'● 运行中':'○ 已停止';
  if(running&&role==='policy')health+=current&&current.phase==='fault'?' · 调度故障：'+current.reason:passthrough?(current&&current.policy.available?' · 直通模式（无模型）· 已连接':' · 直通服务未就绪'):(current&&current.policy.available?' · 模型/SDK就绪':' · 就绪状态未满足或未确认');
  if(running&&role==='sdk')health+=current&&current.ready?' · SDK已连接':' · SDK连接未确认';
  if(running&&role==='console')health+=' · HTTP/页面在线';
  $('service-'+role).textContent=health+' · PID '+String(row.process&&row.process.pid||'—');
  $('service-'+role).className='control-cell '+(running?'svc-up':'svc-down');
  $('service-start-'+role).disabled=current?.metrics.capabilities?.service_management===false||!session||running||recoveryBusy;$('service-stop-'+role).disabled=current?.metrics.capabilities?.service_management===false||!session||!running||recoveryBusy;
 }
 if($('service-message').textContent==='正在读取项目进程状态'||$('service-message').textContent.startsWith('服务状态读取失败：')||$('service-message').textContent.startsWith('已读取进程状态')){
  $('service-message').textContent=current?.metrics.capabilities?.service_management===false?'已读取进程状态；当前本体未开放页面启停按钮（进程正常，请使用板上脚本启停）。':'已读取进程状态；操作接受后请以上表实际 PID 与就绪状态为准。';
 }}catch(e){$('service-message').textContent='服务状态读取失败：'+e.message;for(const role of ['sdk','policy','console']){$('service-'+role).textContent='未知 · 状态不可用';$('service-start-'+role).disabled=true;$('service-stop-'+role).disabled=true;}}
 root.setTimeout(refreshServices,3000);
}
async function serviceAction(role,action){
 if(recoveryBusy)return;
 try{if(action==='stop'){
  await release();
  if(isX2Active()){
   if(current&&['locomotion','upper_body'].includes(current.phase))await sendX2Stop('service_stop');
  }else if(current&&current.ready){if(!await command({kind:'stop'}))throw Error('停止动作未确认，请查看操作结果');}
 }
 const result=await api('/v1/blinkmorph/services',{client_id:client,session_id:session,request_id:randomId(root.crypto),role,action});
 $('service-message').textContent='已接受 '+role+' '+action+'；正在核对实际进程状态。'+(role==='console'&&action==='stop'?'页面即将断开，重新启动请使用 PC 项目脚本。':'');
 }catch(e){$('service-message').textContent='服务操作失败：'+e.message;}
}
for(const role of ['sdk','policy','console'])for(const action of ['start','stop'])$('service-'+action+'-'+role).addEventListener('click',()=>serviceAction(role,action));
refreshServices();
let picoSnapshot=null,picoStartedAt=0,picoFailure='等待 PICO v2 接收端';
const monotonicNow=()=>root.performance&&typeof root.performance.now==='function'?root.performance.now():NaN;
function drawPico(v){
 const canvas=$('pico-preview'),ctx=canvas.getContext('2d');if(!ctx)return;
 const width=canvas.width,height=canvas.height;ctx.clearRect(0,0,width,height);ctx.fillStyle='#10202e';ctx.fillRect(0,0,width,height);ctx.font='14px sans-serif';
 if(!v.valid){ctx.fillStyle='#dae3ed';ctx.fillText('五点已清空 · '+v.reason,18,36);return;}
 // Fixed anatomical points only. No inferred bones, joints, HMD or fake limbs.
 const names=[v.pelvisOrigin==='sdk_estimated'?'骨盆 0 · SDK 估算':'骨盆 0','左踝 7','右踝 8','左腕 20','右腕 21'],colors=['#f9ca65','#67d8b0','#b89aff','#67bfff','#ff91a8'];
 const bounded=v.points.map(p=>p.map(n=>Math.max(-1000,Math.min(1000,n)))),xs=bounded.map(p=>p[0]),ys=bounded.map(p=>p[1]);
 const minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys),scale=Math.min((width-180)/Math.max(maxX-minX,1),(height-100)/Math.max(maxY-minY,1));
 for(let i=0;i<5;i++){const p=bounded[i],x=width/2+(p[0]-(minX+maxX)/2)*scale,y=height/2-(p[1]-(minY+maxY)/2)*scale;ctx.fillStyle=colors[i];ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);ctx.fill();ctx.fillText(names[i],x+10,y-8);}
 ctx.fillStyle='#dae3ed';ctx.fillText('X/Y 投影 · 米 · 五点示意，非完整骨架',18,height-18);
}
function renderPico(){
 const v=picoView(picoSnapshot,picoSnapshot?monotonicNow()-picoStartedAt:0);
 if(!picoSnapshot)v.reason=picoFailure;
 $('pico-source').textContent=v.source;
 $('pico-age').textContent=v.ageMs===null?'—':v.ageMs.toFixed(1)+' ms';
 $('pico-calibration').textContent=v.calibration;
 const profiles={four_point_sdk_pelvis:'四点＋SDK 估算骨盆',anatomical_five:'解剖五点配置',sdk_body_pc_receive_time:'SDK 五点 · PC 接收时间'};
 $('pico-input-profile').textContent=profiles[v.profile]||'未知';
 $('pico-diagnostics').textContent=v.reason;
 drawPico(v);
}
async function refreshPico(){if(current?.metrics.capabilities?.pico===false){picoSnapshot=null;picoFailure='当前模式未配置人体模型与输入提供者';renderPico();root.setTimeout(refreshPico,2000);return;}const started=monotonicNow();try{const r=await root.fetch(PICO_PATH,{headers,cache:'no-store',signal:AbortSignal.timeout(1000)});if(!r.ok)throw Error(`PICO v2 接收端不可用（HTTP ${r.status}）`);picoSnapshot=await r.json();picoStartedAt=started;}catch(e){picoSnapshot=null;picoFailure=e.message||'PICO v2 接收端不可用';}renderPico();renderPicoReconnect();if($('mode').value==='human_h1')controls();root.setTimeout(refreshPico,100);}
root.setInterval(renderPico,25);

const debugToggle = $('debug-enabled');
if (debugToggle) {
  let busy = false;
  let value = null;
  const status = $('debug-status');
  const traceButton = $('debug-copy-trace');
  const pathButton = $('debug-copy-path');

  const show = (next) => {
    value = next;
    debugToggle.checked = next.enabled === true;
    debugToggle.disabled = busy || next.available !== true;
    const labels = { recording: '记录中', off: '已关闭', waiting: '等待确认', degraded: '记录不完整' };
    const roles = [['control-core', '控制台'], ['policy-runner', '策略'], ['robot-runtime', 'SDK']];
    status.textContent = next.available
      ? roles.map(([role, name]) => {
        const service = next.services?.[role];
        const dropped = service?.dropped ? `（丢失 ${service.dropped} 条）` : '';
        return `${name} ${labels[service?.state] || labels.waiting}${dropped}${service?.error ? ` · ${service.error}` : ''}`;
      }).join(' · ')
      : '此服务未配置详细日志目录';
    const trace = current?.metrics?.debug_trace;
    const directory = next.directory && (trace ? `${next.directory}/tasks/${trace}` : next.directory);
    traceButton.disabled = !trace;
    traceButton.title = trace || '';
    pathButton.disabled = !directory;
    pathButton.title = directory || '';
  };

  const update = async (enabled) => {
    try {
      show(await api('/v1/blinkmorph/debug', enabled === undefined ? undefined : { enabled }));
    } catch (error) {
      if (value) debugToggle.checked = value.enabled;
      status.textContent = `Debug 状态读取失败 · ${error.message}`;
    }
  };

  debugToggle.addEventListener('change', async () => {
    busy = true;
    debugToggle.disabled = true;
    try { await update(debugToggle.checked); }
    finally {
      busy = false;
      debugToggle.disabled = value?.available !== true;
    }
  });
  for (const button of [traceButton, pathButton]) {
    button.addEventListener('click', async () => {
      try {
        if (root.navigator?.clipboard?.writeText) {
          await root.navigator.clipboard.writeText(button.title);
          status.textContent = '已复制';
        } else {
          root.prompt('复制诊断信息', button.title);
        }
      } catch (error) {
        status.textContent = `复制失败 · ${error.message}`;
      }
    });
  }

  const pollDebug = async () => {
    if (!busy) {
      busy = true;
      try { await update(); }
      finally {
        busy = false;
        debugToggle.disabled = value?.available !== true;
      }
    }
    root.setTimeout(pollDebug, 1800);
  };
  pollDebug();
}
refresh();refreshPico();
})(typeof globalThis!=='undefined'?globalThis:this);

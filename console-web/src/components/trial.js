(function(window){'use strict';
const receipts=new WeakMap(),now=()=>window.performance&&window.performance.now?window.performance.now():NaN;
const reasons={entry_pose_outside_trial_envelope:'当前姿态超出中立接入范围（≤0.20 rad）；蹲坐不属于首轮已站立回中立入口',legacy_assumed_tilt_exceeds_limit:'旧单位变换假设下倾斜超过0.20 rad',explicit_local_session_required:'仍需显式现场授权会话',measurement_time_unverified:'未确认采样时间',imu_installation_legacy_assumption:'IMU安装沿用旧单位变换假设',hardware_watchdog_unverified:'硬件watchdog未验证',joint_receipt_stale_or_unknown:'关节SDK源接收时间过期或未知',imu_receipt_stale_or_unknown:'IMU SDK源接收时间过期或未知'};
function render(container,value,error,started){
 let receipt=receipts.get(container);if(!receipt||receipt.value!==value){receipt={value,at:started===undefined?now():started};receipts.set(container,receipt);}
 const elapsed=now()-receipt.at,known=value&&value.schema==='embodied.q1.trial-readiness/v1',o=known&&value.observations||{};
 const fresh=key=>known&&Number.isFinite(elapsed)&&elapsed>=0&&o[key+'_fresh']===true&&typeof o[key+'_receive_age_ms']==='number'&&Number.isFinite(o[key+'_receive_age_ms'])&&o[key+'_receive_age_ms']>=0&&o[key+'_receive_age_ms']+elapsed<=500;
 const joint=fresh('joint'),imu=fresh('imu'),passed=known&&joint&&imu&&value.pose_precheck_passed===true;
 const nodes=[],add=(tag,text)=>{const e=document.createElement(tag);e.textContent=text;nodes.push(e);},num=n=>typeof n==='number'&&Number.isFinite(n)?n.toFixed(4):'—';
 add('h2','受监护中立试运行 · 软件准备');add('p','此卡片仅观察准备模板与姿态，不授予电机权限；模板 armed=false、motor_permission=false。真实执行权限请查看调度器与运行时诊断。');
 add('p',known&&value.profile_loaded===true&&value.software_ready===true?'软件已准备 · 本台Q1 / 6000 受保护契约已加载':'准备契约不可用');
 add('p',passed?'姿态预检通过，仍需检查显式现场会话':!known?'姿态预检不可用':!joint||!imu?'SDK姿态观测过期或不可用':'姿态预检未通过，不能新建首轮中立会话');
 add('p','仅 standing_neutral（已站立回中立）及保护停止；半蹲恢复、通用动作片段、HumanH1 / PICO 不在首轮白名单。单次最多10秒，现场会话最长15分钟。');
 add('p','发布时间兼容观测 · 未确认采样时间；IMU倾角基于 legacy_assumed_identity，安装与世界坐标未经物理标定。');
 add('p','最大中立差 '+num(joint?o.max_entry_error_rad:null)+' rad · 关节 '+(joint&&typeof o.worst_joint==='string'?o.worst_joint:'—')+' · 上限 0.20 rad');
 add('p','倾角（旧单位变换假设） '+num(imu?o.tilt_rad_legacy_assumed_identity:null)+' rad · 上限 0.20 rad · 四元数范数 '+num(imu?o.quaternion_norm:null));
 add('p','最大关节速度 '+num(joint?o.max_measured_velocity_rad_s:null)+' rad/s · 陀螺范数 '+num(imu?o.gyro_norm_rad_s:null)+' rad/s · 原始SDK温度最大值 '+num(joint?o.max_temperature_raw:null)+'（单位未确认）');
 add('p','SDK源年龄：关节 '+(joint?num(o.joint_receive_age_ms+elapsed):'过期或未知')+' ms · IMU '+(imu?num(o.imu_receive_age_ms+elapsed):'过期或未知')+' ms；500 ms仅为页面展示期限，SDK owner另行检查80 ms许可门。');
 if(error)add('p','准备状态读取失败：'+String(error));
 for(const b of known&&Array.isArray(value.blockers)?value.blockers:[])if(typeof b==='string')add('p',reasons[b]||b);
 for(const l of known&&Array.isArray(value.limitations)?value.limitations:[])if(typeof l==='string')add('p',l);
 container.replaceChildren(...nodes);
}
function mount(container){
 let stopped=false,value=null,error=null,started=0,pollTimer,tickTimer;
 const token=document.querySelector('meta[name="blinkmorph-token"]');
 const paint=()=>{if(!stopped)render(container,value,error,started);};
 const tick=()=>{if(stopped)return;paint();tickTimer=window.setTimeout(tick,100);};
 async function poll(){if(stopped)return;const at=now();try{const response=await window.fetch('/v1/robots/q1/trial',{headers:{'X-BlinkMorph-Token':token?token.content:''},cache:'no-store',...(window.AbortSignal?{signal:window.AbortSignal.timeout(1000)}:{})});if(!response.ok)throw Error('HTTP '+response.status);const next=await response.json();if(stopped)return;value=next;started=at;error=null;}catch(e){if(stopped)return;value=null;started=at;error=e.message||'不可用';}paint();if(!stopped)pollTimer=window.setTimeout(poll,500);}
 tick();poll();return()=>{stopped=true;window.clearTimeout(pollTimer);window.clearTimeout(tickTimer);};
}
window.EdgeQ1Trial=Object.freeze({render,mount});
function boot(){document.querySelectorAll('[data-q1-trial]').forEach(mount);}
if(document.readyState==='loading')document.addEventListener('DOMContentLoaded',boot);else boot();
})(window);

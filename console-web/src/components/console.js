/* Shared presentation extensions. Business state, choices and commands are owned
 * by the same Controller in blinkmorph.js for every robot. No independent polling. */
(function(root){
 'use strict';
 const finite=v=>typeof v==='number'&&Number.isFinite(v),text=v=>v==null?'—':typeof v==='object'?JSON.stringify(v):String(v);
 let state=null,identity=null,received=0,baseAge=null,ui=null;
 const clock=()=>root.performance.now();
 function quality(age,elapsed,ttl=500){return finite(age)&&age>=0&&finite(elapsed)&&elapsed>=0&&age+elapsed<=ttl;}
 function mount(robot){
  const d=root.document,panel=d.getElementById('telemetry-panel');if(!panel)return null;
  panel.className='q1-telemetry';panel.replaceChildren();
  const title=d.createElement('h2');title.textContent=robot.label+' · '+robot.joint_count+' 关节、推理监控与记录';panel.append(title);
  const note=d.createElement('p');note.textContent='页面显示期限 500 ms，与 runtime 的 150 ms 反馈校验分别计算。请求目标为预览结果，未发送到 SDK。';panel.append(note);
  const infHeading=d.createElement('h3');infHeading.textContent='推理监控（耗时、频率与执行后端）';panel.append(infHeading);
  const infScroll=d.createElement('div');infScroll.className='q1-telemetry-scroll';const infTable=d.createElement('table');infTable.className='q1-data-table';infTable.setAttribute('aria-label','推理监控指标');
  const infHead=d.createElement('thead'),infHr=d.createElement('tr');for(const s of ['字段','当前值']){const th=d.createElement('th');th.textContent=s;infHr.append(th);}infHead.append(infHr);infTable.append(infHead);
  const infBody=d.createElement('tbody'),infCells=[];
  for(const label of ['推理引擎 / Provider','模型 / 契约','最近推理耗时','P99 耗时（250帧窗口）','实测推理频率','超 20 ms 帧数','观测延迟','推理累计序列','参考任务进度','发布状态']){
   const r=d.createElement('tr'),th=d.createElement('th'),td=d.createElement('td');th.scope='row';th.textContent=label;td.textContent='—';r.append(th,td);infBody.append(r);infCells.push(td);
  }
  infTable.append(infBody);infScroll.append(infTable);panel.append(infScroll);
  const scroll=d.createElement('div');scroll.className='q1-telemetry-scroll';const table=d.createElement('table');table.className='q1-data-table q1-joints-table';table.setAttribute('aria-label','本体关节遥测');
  const tr=d.createElement('tr');for(const s of ['关节名','实测 rad','预览目标 rad（历史）','SDK 已发布 rad','速度 rad/s','扭矩 SDK 原始值','温度 SDK 原始值','错误码']){const th=d.createElement('th');th.textContent=s;tr.append(th);}const head=d.createElement('thead');head.append(tr);table.append(head);
  const body=d.createElement('tbody'),rows=[];
  for(let i=0;i<robot.joint_count;i++){const row=d.createElement('tr'),cells=[];for(let j=0;j<8;j++){const cell=d.createElement(j?'td':'th');cell.textContent='—';row.append(cell);cells.push(cell);}body.append(row);rows.push(cells);}table.append(body);scroll.append(table);panel.append(scroll);
  const status=d.createElement('p'),imu=d.createElement('pre'),raw=d.createElement('details'),summary=d.createElement('summary'),rawText=d.createElement('pre');summary.textContent='原始推理与任务 Trace（历史记录）';raw.append(summary,rawText);panel.append(status,imu,raw);
  root.setInterval(paint,50);return {rows,infCells,status,imu,rawText};
 }
 function paint(){
  if(!ui||!state)return;
  const m=state.metrics||{},snapshot=m.feedback||{},f=snapshot.feedback||{},inf=state.latest_inference,prev=m.preview||{},svc=m.inference_service||{},prog=m.reference_progress;
  const fresh=quality(baseAge,clock()-received)&&state.connected;
  ui.status.textContent=fresh?'真实关节与 IMU 反馈 · 接收年龄 '+(baseAge+clock()-received).toFixed(1)+' ms':'实测反馈显示已过期；历史推理保留，SDK 连接另行显示';
  const infVals=[
   (m.engine||svc.engine||'—')+(m.execution_provider?' · '+m.execution_provider:''),
   (svc.model_id||state.selected_model||'—')+' · '+(svc.model_contract||'—'),
   finite(inf?.inference_ms)?inf.inference_ms.toFixed(3)+' ms':finite(prev.inference_ms)?prev.inference_ms.toFixed(3)+' ms':'—',
   finite(prev.p99_ms)?prev.p99_ms.toFixed(3)+' ms':'—',
   finite(prev.observed_hz)?prev.observed_hz.toFixed(2)+' Hz':'—',
   prev.window_samples!=null?String(prev.over_20ms??0)+' / '+String(prev.window_samples):'—',
   finite(inf?.observation_age_ms)?inf.observation_age_ms.toFixed(2)+' ms':'—',
   m.inference_count!=null?String(m.inference_count):'—',
   prog?prog.clip_id+' · 帧 '+prog.frame+' / '+prog.end+(prog.advancing?'（推进中）':'（未推进）'):'—',
   'published='+String(m.published??0)+(state.runtime_read_only?'（只读未发布）':'')
  ];
  ui.infCells.forEach((cell,i)=>{if(cell.textContent!==infVals[i])cell.textContent=infVals[i];});
  const names=m.joint_names||[],mapping=m.policy_to_hardware||[];
  ui.rows.forEach((cells,i)=>{const m=f.motors?.[mapping[i]]||{};const values=[names[i],fresh?m.pos:null,inf?.native_goal_rad?.[i],inf?.native_published_rad?.[i],fresh?m.vel:null,fresh?m.tau:null,fresh?m.temperature:null,fresh?m.error:null];values.forEach((v,j)=>{const next=finite(v)&&j>0&&j<6?v.toFixed(4):text(v);if(cells[j].textContent!==next)cells[j].textContent=next;});});
  ui.imu.textContent=text(fresh?{ori_xyzw:f.ori_xyzw,angular_velocity_raw:f.angular_vel,linear_acceleration_raw:f.linear_acc,battery:f.battery,workmode:f.workmode,measurement_time_verified:false}:null);
  ui.rawText.textContent=text(inf);
 }
 function render(backend){
  const d=root.document,metrics=backend?.metrics||{},robot=metrics.robot;
  if(!robot)return;
  const set=(id,v)=>{const node=d.getElementById(id);if(node)node.textContent=text(v);};
  set('console-title',robot.label+' · 本体控制台');d.title=robot.label+' · 本体控制台';
  const link=d.getElementById('feedback-link');if(link){link.href='/v1/robots/'+robot.id+'/telemetry';link.textContent=robot.label+' SDK 实测 JSON →';}
  for(const node of d.querySelectorAll('[data-console-capability]')){const key=node.getAttribute('data-console-capability');if(key in (metrics.capabilities||{}))node.hidden=metrics.capabilities[key]!==true;}
  const modes=d.getElementById('mode');if(modes)for(const option of modes.options){const mode=metrics.modes?.find(m=>m.id===option.value);if(mode){option.disabled=!mode.available;option.title=mode.reason||'';option.textContent=(mode.id==='motion'?'模式1 · 动作跟随':'模式2 · PICO 遥操')+(mode.available?'':' · '+(mode.reason==='human_h1_model_unavailable_for_bumi'?'尚未装配兼容的 H1 模型':mode.reason));}}
  const p=metrics.reference_progress;
  set('reference-progress',p?'参考 '+p.clip_id+' · 帧 '+p.frame+' / '+p.end+' · '+(p.advancing?'播放推进中':'未推进'):'等待选择参考任务');
  if(backend.runtime_read_only)set('motor-power-status','未使能；SDK 写入被独立拒绝。取消任务只结束软件预览。');
  if(!Number.isInteger(robot.joint_count)||robot.joint_count<1||robot.joint_count>128)return;
  if(!ui)ui=mount(robot);
  const f=metrics.feedback?.feedback,key=metrics.feedback?.runtime_session+'/'+f?.sequence;
  if(key!==identity){identity=key;received=clock();baseAge=backend.runtime_diagnostics?.feedback_age_ms??backend.source?.receive_age_ms;}
  state=backend;paint();
 }
 const api=Object.freeze({render,quality});if(typeof module!=='undefined')module.exports=api;root.EdgeConsole=api;
})(typeof globalThis!=='undefined'?globalThis:this);

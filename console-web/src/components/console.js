/* Shared presentation extensions. Business state, choices and commands are owned
 * by the same Controller in blinkmorph.js for every robot. No independent polling. */
(function(root){
 'use strict';
 const finite=v=>typeof v==='number'&&Number.isFinite(v),text=v=>v==null?'—':typeof v==='object'?JSON.stringify(v):String(v);
 const fmt=(v,d=3)=>finite(v)?v.toFixed(d):'—';
 let state=null,identity=null,received=0,baseAge=null,ui=null;
 let x2Ui=null,x2Media=null,x2Bound=false,x2ArmBuilt=false,x2ReqSeq=1,x2Latest=null,x2GroupFilter='all',x2LastStopState=null;
 const clock=()=>root.performance.now();
 function quality(age,elapsed,ttl=500){return finite(age)&&age>=0&&finite(elapsed)&&elapsed>=0&&age+elapsed<=ttl;}

 // --- Unified Tabbed Shell & HUD ---
 function initTabs(){
  const d=root.document;
  if(!d||typeof d.querySelectorAll!=='function')return;
  const tabs=[...d.querySelectorAll('.console-tab[data-tab-target]')];
  const panels=[...d.querySelectorAll('.console-tab-panel[data-tab-panel]')];
  if(!tabs.length||!panels.length)return;
  const activate=target=>{
   for(const btn of tabs){
    const on=btn.dataset.tabTarget===target;
    btn.classList.toggle('is-active',on);
    btn.setAttribute('aria-selected',on?'true':'false');
   }
   for(const panel of panels){
    panel.hidden=panel.dataset.tabPanel!==target;
   }
  };
  for(const btn of tabs){
   btn.addEventListener('click',()=>activate(btn.dataset.tabTarget));
  }
  const hudEstop=d.getElementById('hud-estop');
  if(hudEstop){
   hudEstop.addEventListener('click',()=>{d.getElementById('stop-and-stand')?.click();});
  }
 }
 if(root.document)initTabs();

 function renderHudPills(items){
  const d=root.document,box=d?.getElementById('hud-pills');
  if(!box)return;
  box.replaceChildren();
  for(const item of items){
   const span=d.createElement('span');
   span.className='hud-pill'+(item.level?' '+item.level:'');
   span.textContent=item.text;
   box.append(span);
  }
 }

 function syncFaultBadge(){
  const d=root.document,fc=d?.getElementById('fault-count'),badge=d?.getElementById('tab-fault-badge');
  if(!fc||!badge)return;
  const n=Number.parseInt(fc.textContent,10);
  const count=Number.isFinite(n)?n:0;
  badge.textContent=String(count);
  badge.classList.toggle('has-faults',count>0);
 }

 // --- Q1 / Bumi shared telemetry panel ---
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

 // --- Lingxi X2 unified presentation & sensor/upper-body bindings ---
 const X2_STREAM_LABELS={
  rgbd_rgb:'1. 前视 RGB-D 彩色',
  front_center:'2. 头部前视居中 RGB',
  rear:'3. 头部后视 RGB',
  stereo_left:'4. 前视双目左 RGB',
  stereo_right:'5. 前视双目右 RGB',
  wrist_left_rgb:'6. 左夹爪 D405 RGB',
  wrist_right_rgb:'7. 右夹爪 D405 RGB',
  rgbd_depth_color:'8. RGB-D 深度伪彩'
 };
 const X2_GROUP_LABELS={arm:'双臂',leg:'双腿',waist:'腰部',head:'头部',hand:'夹爪',claw:'夹爪'};
 function x2ErrHint(code){
  const s=String(code||'unknown');
  if(s.includes('robot_must_be_stand_stable_before_upper_body'))return '请先确认机器人处于稳定站立状态再切换上肢模式';
  if(s.includes('upper_body_target_requires_upper_body_mode'))return '当前为站立模式，请先点击「进入上肢控制」';
  if(s.includes('locomotion_rejected_in_state'))return '当前处于上肢控制模式，请先点击「切回站立模式」后再移动';
  if(s.includes('preempted_by_external_source'))return '控制权被外部遥控器/APP 占用，请释放后重试';
  if(s.includes('runtime_read_only'))return '当前为只读观测部署，不允许写入硬件';
  return s;
 }
 function x2ReqId(prefix){x2ReqSeq+=1;return `${prefix}-${Date.now()}-${x2ReqSeq}`;}
 async function x2Post(url,body,label){
  const d=root.document,op=d.getElementById('operation-message');
  try{
   const r=await root.fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),cache:'no-store'});
   let v={};try{v=await r.json();}catch(_){}
   if(op){
    op.textContent=r.ok?`✓ ${label} 已受理 (HTTP ${r.status}) · gen=${v.generation??'—'}`:`✗ ${label} 被拒 (${r.status}): ${x2ErrHint(v.error)} [${v.error||'unknown'}]`;
    op.className='control-cell '+(r.ok?'op-ok':'op-err');
   }
   return r.ok;
  }catch(e){
   if(op){op.textContent=`✗ ${label} 请求失败: ${e.message}`;op.className='control-cell op-err';}
   return false;
  }
 }
 function drawX2Lidar(bev){
  const d=root.document,canvas=d.getElementById('x2-lidar-canvas');if(!canvas||!bev)return;
  const ctx=canvas.getContext?.('2d');if(!ctx)return;
  const w=canvas.width,h=canvas.height;
  ctx.fillStyle='#04080d';ctx.fillRect(0,0,w,h);
  const cx=w*0.5,cy=h*0.62,scale=Math.min(w,h)/10.2;
  ctx.strokeStyle='#182b3f';ctx.lineWidth=1;
  for(const r of [1,2,3,4,5]){ctx.beginPath();ctx.arc(cx,cy,r*scale,0,Math.PI*2);ctx.stroke();ctx.fillStyle='#5c7c96';ctx.font='10px monospace';ctx.fillText(r+'m',cx+3,cy-r*scale+11);}
  ctx.strokeStyle='#223b52';ctx.beginPath();ctx.moveTo(cx,0);ctx.lineTo(cx,h);ctx.moveTo(0,cy);ctx.lineTo(w,cy);ctx.stroke();
  ctx.fillStyle='#3ce7d2';ctx.beginPath();ctx.moveTo(cx,cy-10);ctx.lineTo(cx-6,cy+7);ctx.lineTo(cx+6,cy+7);ctx.closePath();ctx.fill();
  const pts=Array.isArray(bev.points_mm)?bev.points_mm:[];
  for(let i=0;i+1<pts.length;i+=2){
   const xm=pts[i]/1000,ym=pts[i+1]/1000,px=cx-ym*scale,py=cy-xm*scale;
   if(px<0||px>=w||py<0||py>=h)continue;
   const dist=Math.hypot(xm,ym);
   ctx.fillStyle=dist<0.8?'#ff5268':dist<2.0?'#f5c156':'#3ce7d2';
   ctx.fillRect(px-1,py-1,2.2,2.2);
  }
  const n=bev.nearest_m||{};
  for(const [id,val] of [['x2-lid-front',n.front],['x2-lid-rear',n.rear],['x2-lid-left',n.left],['x2-lid-right',n.right]]){
   const el=d.getElementById(id);if(el)el.textContent=val!=null?val.toFixed(2)+' m':'— m';
  }
  const meta=d.getElementById('x2-meta-lidar');
  if(meta){meta.textContent=`${fmt(bev.fps,1)} FPS · ${bev.age_ms??'—'}ms · ${bev.bev_points??0} 点${bev.stale?' · STALE':''}`;meta.className=bev.stale?'x2-cam-meta stale':'x2-cam-meta';}
 }
 function connectX2Media(){
  const d=root.document;
  if(typeof root.EventSource!=='function')return;
  if(x2Media){x2Media.close();x2Media=null;}
  const fps=d.getElementById('x2-stream-fps')?.value||'8';
  const statusEl=d.getElementById('x2-media-status');
  const es=new root.EventSource(`/v1/x2/media/stream?fps=${encodeURIComponent(fps)}&width=384`);
  es.onopen=()=>{if(statusEl)statusEl.textContent=`单连接多路复用实时流在线 · ${fps} FPS · 8 路视觉 + 3D LiDAR BEV`;};
  es.onmessage=(ev)=>{
   try{
    const pkt=JSON.parse(ev.data);
    if(pkt.frames){
     for(const [sid,f] of Object.entries(pkt.frames)){
      const img=d.getElementById('x2-img-'+sid);
      if(img&&f.b64)img.src='data:image/jpeg;base64,'+f.b64;
      const meta=d.getElementById('x2-meta-'+sid);
      if(meta){meta.textContent=`${fmt(f.fps,1)} FPS · ${f.age_ms??'—'}ms`;meta.className='x2-cam-meta';}
      const zoomModal=d.getElementById('x2-zoom-modal'),zoomImg=d.getElementById('x2-zoom-img');
      if(zoomModal&&!zoomModal.hidden&&zoomImg&&zoomImg.dataset.stream===sid&&f.b64)zoomImg.src='data:image/jpeg;base64,'+f.b64;
     }
    }
    if(pkt.lidar)drawX2Lidar(pkt.lidar);
   }catch(_){}
  };
  es.onerror=()=>{if(statusEl)statusEl.textContent='单连接视觉/雷达实时流重连中…';};
  x2Media=es;
 }
 function buildX2ArmSliders(names,limits){
  const d=root.document,box=d.getElementById('x2-arm-sliders');
  if(!box||x2ArmBuilt||!Array.isArray(names))return;
  box.replaceChildren();
  for(let i=0;i<names.length;i++){
   const [lo,hi]=(limits&&limits[i])||[-1.5,1.5];
   const row=d.createElement('label');row.className='x2-arm-row';
   const name=d.createElement('span');name.textContent=names[i].replace('_joint','');
   const inp=d.createElement('input');inp.type='range';inp.min=String(lo);inp.max=String(hi);inp.step='0.02';inp.value='0';inp.dataset.x2ArmIdx=String(i);
   const val=d.createElement('span');val.id='x2-arm-val-'+i;val.textContent='0.00';
   inp.addEventListener('input',()=>{val.textContent=Number(inp.value).toFixed(2);});
   row.append(name,inp,val);box.append(row);
  }
  x2ArmBuilt=true;
 }
 function syncX2ArmSliders(){
  const d=root.document,joints=x2Latest?.runtime?.joints||[];
  const arms=joints.filter(j=>j.group==='arm');
  for(let i=0;i<arms.length;i++){
   const fb=arms[i].feedback,inp=d.querySelector(`input[data-x2-arm-idx="${i}"]`),val=d.getElementById('x2-arm-val-'+i);
   if(inp&&finite(fb)){inp.value=fb.toFixed(2);if(val)val.textContent=fb.toFixed(2);}
  }
 }
 function bindX2Controls(){
  if(x2Bound)return;
  x2Bound=true;
  const d=root.document;
  d.getElementById('x2-stream-fps')?.addEventListener('change',connectX2Media);
  for(const [id,vid] of [['x2-cfg-vx','x2-val-vx'],['x2-cfg-vy','x2-val-vy'],['x2-cfg-wz','x2-val-wz']]){
   d.getElementById(id)?.addEventListener('input',()=>{const el=d.getElementById(vid);if(el)el.textContent=Number(d.getElementById(id).value).toFixed(2);});
  }
  d.getElementById('x2-btn-mode-upper')?.addEventListener('click',()=>void x2Post('/v1/x2/mode',{request_id:x2ReqId('mode'),mode:'upper_body'},'切换上肢模式 (UPPERBODY_REMOTE_SPLIT)'));
  d.getElementById('x2-btn-mode-stand')?.addEventListener('click',()=>void x2Post('/v1/x2/mode',{request_id:x2ReqId('mode'),mode:'stand'},'切回站立模式 (STAND_DEFAULT)'));
  d.getElementById('x2-btn-preset-hold')?.addEventListener('click',()=>void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('ub'),preset:'hold'},'上肢保持当前姿态'));
  d.getElementById('x2-btn-preset-stow')?.addEventListener('click',()=>void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('ub'),preset:'stow'},'上肢安全收臂'));
  d.getElementById('x2-btn-preset-ready')?.addEventListener('click',()=>void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('ub'),preset:'ready_pick'},'上肢抓取准备'));
  for(const btn of d.querySelectorAll('.x2-claw-btn')){
   btn.addEventListener('click',()=>{
    const side=btn.dataset.x2Claw,val=Number(btn.dataset.x2Val);
    const sl=d.getElementById(side==='left'?'x2-slider-left-claw':'x2-slider-right-claw');
    const lb=d.getElementById(side==='left'?'x2-val-left-claw':'x2-val-right-claw');
    if(sl)sl.value=String(val);if(lb)lb.textContent=Math.round(val*100)+'%';
    const payload=side==='left'?{left_claw:val}:{right_claw:val};
    void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('claw'),...payload},side==='left'?'左夹爪':'右夹爪');
   });
  }
  d.getElementById('x2-slider-left-claw')?.addEventListener('change',e=>{
   const v=Number(e.target.value),lb=d.getElementById('x2-val-left-claw');if(lb)lb.textContent=Math.round(v*100)+'%';
   void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('claw'),left_claw:v},'左夹爪');
  });
  d.getElementById('x2-slider-right-claw')?.addEventListener('change',e=>{
   const v=Number(e.target.value),lb=d.getElementById('x2-val-right-claw');if(lb)lb.textContent=Math.round(v*100)+'%';
   void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('claw'),right_claw:v},'右夹爪');
  });
  d.getElementById('x2-btn-sync-arm')?.addEventListener('click',()=>{
   syncX2ArmSliders();const op=d.getElementById('operation-message');if(op)op.textContent='已从实机关节反馈同步双臂 14 轴滑块';
  });
  d.getElementById('x2-btn-send-arm')?.addEventListener('click',()=>{
   const vals=[];for(let i=0;i<14;i++){const inp=d.querySelector(`input[data-x2-arm-idx="${i}"]`);vals.push(inp?Number(inp.value):0);}
   void x2Post('/v1/x2/upper_body/target',{request_id:x2ReqId('arm'),arm_pos:vals},'下发双臂 14 轴目标');
  });
  const modal=d.getElementById('x2-zoom-modal'),zImg=d.getElementById('x2-zoom-img'),zTitle=d.getElementById('x2-zoom-title');
  for(const img of d.querySelectorAll('img[data-x2-zoom]')){
   img.addEventListener('click',()=>{
    const sid=img.dataset.x2Zoom;
    if(zTitle)zTitle.textContent=X2_STREAM_LABELS[sid]||sid;
    if(zImg){zImg.dataset.stream=sid;zImg.src=img.src||`/v1/x2/vision/${sid}/frame.jpg`;}
    if(modal)modal.hidden=false;
   });
  }
  const closeZoom=()=>{if(modal)modal.hidden=true;if(zImg){delete zImg.dataset.stream;zImg.removeAttribute('src');}};
  d.getElementById('x2-zoom-close')?.addEventListener('click',closeZoom);
  modal?.addEventListener('click',e=>{if(e.target===modal)closeZoom();});
  root.fetch?.('/v1/capabilities',{cache:'no-store'}).then(r=>r.ok?r.json():null).then(caps=>{
   if(!caps)return;
   if(caps.arm_joints&&caps.arm_limits)buildX2ArmSliders(caps.arm_joints,caps.arm_limits);
   const b=caps.speed_bounds;
   if(b){
    const cap=(id,vid,m)=>{const el=d.getElementById(id);if(el&&finite(m)){el.max=m.toFixed(2);if(Number(el.value)>m){el.value=m.toFixed(2);const v=d.getElementById(vid);if(v)v.textContent=el.value;}}};
    cap('x2-cfg-vx','x2-val-vx',Math.min(Math.abs(b.forward.min),Math.abs(b.forward.max)));
    cap('x2-cfg-vy','x2-val-vy',Math.min(Math.abs(b.lateral.min),Math.abs(b.lateral.max)));
    cap('x2-cfg-wz','x2-val-wz',Math.min(Math.abs(b.angular.min),Math.abs(b.angular.max)));
   }
  }).catch(()=>{});
  connectX2Media();
 }

 function mountX2Telemetry(robot){
  const d=root.document,panel=d.getElementById('telemetry-panel');if(!panel)return null;
  panel.className='q1-telemetry';panel.replaceChildren();
  const h2=d.createElement('h2');h2.textContent=robot.label+' · 31 身体关节 + 2 夹爪、电机温控与双 IMU 遥测';panel.append(h2);

  // 4-card KPI Summary
  const kpiGrid=d.createElement('div');kpiGrid.className='x2-kpi-grid';
  const kpis={};
  for(const [key,title] of [['sys','系统与 MC 状态'],['pmu','PMU 电源与温度'],['thermal','31 关节电机温控'],['imu','双 IMU 与 HDS 诊断']]){
   const card=d.createElement('div');card.className='x2-kpi-card';
   const t=d.createElement('div');t.className='x2-kpi-title';t.textContent=title;
   const main=d.createElement('div');main.className='x2-kpi-main';main.textContent='—';
   const sub=d.createElement('div');sub.className='x2-kpi-sub';sub.textContent='等待遥测数据…';
   card.append(t,main,sub);kpiGrid.append(card);
   kpis[key]={main,sub};
  }
  panel.append(kpiGrid);

  // Group Filter Bar
  const filterBar=d.createElement('div');filterBar.className='x2-filter-bar';
  const pills=d.createElement('div');pills.className='x2-filter-pills';
  const filterDefs=[['all','全部 (33)'],['arm','双臂 (14)'],['leg','双腿 (12)'],['waist','腰部 (3)'],['head','头部 (2)'],['hand','夹爪 (2)']];
  const filterBtns=[];
  for(const [gk,label] of filterDefs){
   const b=d.createElement('button');b.type='button';b.className='x2-filter-btn'+(gk==='all'?' is-active':'');
   b.textContent=label;b.dataset.group=gk;
   b.addEventListener('click',()=>{
    x2GroupFilter=gk;
    for(const other of filterBtns)other.classList.toggle('is-active',other.dataset.group===gk);
    applyX2JointFilter();
   });
   pills.append(b);filterBtns.push(b);
  }
  const legend=d.createElement('span');legend.className='x2-temp-legend';
  legend.textContent='温度格式: 电机 / 驱动板 (°C) · <55 正常 · 55-69 偏高 · ≥70 预警';
  filterBar.append(pills,legend);panel.append(filterBar);

  // Non-clipped 9-column Joints Table
  const jScroll=d.createElement('div');jScroll.className='x2-joints-scroll';
  const jTable=d.createElement('table');jTable.className='x2-joints-table';jTable.setAttribute('aria-label','X2 33 关节遥测');
  const colgroup=d.createElement('colgroup');
  for(const cls of ['c-group','c-name','c-num','c-num','c-num','c-num','c-temp','c-state','c-age']){
   const col=d.createElement('col');col.className=cls;colgroup.append(col);
  }
  jTable.append(colgroup);
  const thead=d.createElement('thead'),hr=d.createElement('tr');
  for(const col of ['部位','关节名','请求目标','实际下发','实机反馈','误差','电机 / 板温','状态/故障码','年龄']){
   const th=d.createElement('th');th.textContent=col;hr.append(th);
  }
  thead.append(hr);jTable.append(thead);
  const jBody=d.createElement('tbody'),jRows=[];
  for(let i=0;i<33;i++){
   const r=d.createElement('tr'),cells=[];
   for(let c=0;c<9;c++){
    const cell=d.createElement(c===1?'th':'td');
    if(c===0){const sp=d.createElement('span');sp.className='group-badge';sp.textContent='—';cell.append(sp);}
    else if(c===6){const sp=d.createElement('span');sp.className='temp-pill temp-na';sp.textContent='—';cell.append(sp);}
    else cell.textContent='—';
    r.append(cell);cells.push(cell);
   }
   jBody.append(r);jRows.push({tr:r,cells,group:''});
  }
  jTable.append(jBody);jScroll.append(jTable);panel.append(jScroll);
  return {kpis,jRows};
 }

 function applyX2JointFilter(){
  if(!x2Ui)return;
  for(const row of x2Ui.jRows){
   row.tr.hidden=x2GroupFilter!=='all'&&row.group!==x2GroupFilter;
  }
 }

 function renderX2(backend,robot){
  const d=root.document,x2=backend?.metrics?.x2;
  x2Latest=x2;
  const link=d.getElementById('feedback-link');
  if(link){link.href='/v1/x2/telemetry';link.textContent='X2 遥测 JSON →';}
  bindX2Controls();
  if(!x2Ui)x2Ui=mountX2Telemetry(robot);
  const rt=x2?.runtime;
  const writable=Boolean(backend.connected&&!backend.runtime_read_only&&rt&&!rt.preempted_by_external_source);
  for(const sel of ['#x2-btn-mode-upper','#x2-btn-mode-stand','#x2-btn-preset-hold','#x2-btn-preset-stow','#x2-btn-preset-ready','#x2-btn-send-arm','#x2-slider-left-claw','#x2-slider-right-claw']){
   const el=d.querySelector(sel);if(el)el.disabled=!writable;
  }
  for(const btn of d.querySelectorAll('.x2-claw-btn'))btn.disabled=!writable;
  const hudEstop=d.getElementById('hud-estop'),stopBtn=d.getElementById('stop-and-stand');
  if(hudEstop&&stopBtn){hudEstop.disabled=stopBtn.disabled;}

  const pb=d.getElementById('x2-preempt-banner');
  if(pb){
   if(rt?.preempted_by_external_source){pb.hidden=false;pb.textContent=`控制权当前被外部源 (${rt.preempted_by_external_source}) 占用，请松开遥控器或释放手机 APP。`;}
   else pb.hidden=true;
  }
  const btnUpper=d.getElementById('x2-btn-mode-upper'),btnStand=d.getElementById('x2-btn-mode-stand');
  const mcDesc=rt?.mc?.action_desc||'';
  if(rt&&rt.stop_state!==x2LastStopState){
   const prevStop=x2LastStopState;x2LastStopState=rt.stop_state;
   const op=d.getElementById('operation-message');
   if(op&&prevStop==='stopping'){
    if(rt.stop_state==='stood_stable'){op.textContent='✓ 所有任务已停止，实机已确认稳定站立 (STAND_DEFAULT)';op.className='control-cell op-ok';}
    else if(rt.stop_state==='idle'){op.textContent=`✓ 所有软件任务已停止（硬件当前处于 ${mcDesc||'安全态'}）`;op.className='control-cell op-ok';}
    else if(rt.stop_state==='stop_failed'){op.textContent=`✗ 本机任务已停止，但 AimDK 切换站立失败: ${rt.stop_error||'timeout'}`;op.className='control-cell op-err';}
   }
  }
  if(btnUpper&&btnStand){
   const isUpper=mcDesc==='UPPERBODY_REMOTE_SPLIT'||rt?.state==='upper_body_active';
   const isStand=mcDesc==='STAND_DEFAULT'&&rt?.state!=='upper_body_active';
   btnUpper.className=isUpper?'':'secondary';
   btnUpper.textContent=isUpper?'✓ 上肢控制中 (点击接管/保持)':'进入上肢控制';
   btnStand.className=isStand?'':'secondary';
   btnStand.textContent=isStand?'✓ 当前站立模式':'切回站立模式';
  }
  if(rt?.velocity){
   const vr=d.getElementById('x2-vel-readout'),v=rt.velocity;
   if(vr)vr.textContent=`请求: (${fmt(v.requested?.[0],2)}, ${fmt(v.requested?.[1],2)}, ${fmt(v.requested?.[2],2)}) · 发布: (${fmt(v.published?.[0],2)}, ${fmt(v.published?.[1],2)}, ${fmt(v.published?.[2],2)}) · 速度: ${rt.published_velocity_count??0} · 上肢: ${rt.published_upper_body_count??0}`;
  }
  if(Array.isArray(rt?.vision)){
   for(const v of rt.vision){
    if(v.id==='rgbd_depth_color'&&v.depth_stats){
     const ds=v.depth_stats,el=d.getElementById('x2-depth-stats');
     if(el)el.textContent=`中心: ${fmt(ds.center_m,2)} m · 最近: ${fmt(ds.min_valid_m,2)} m · 有效率: ${ds.valid_ratio!=null?Math.round(ds.valid_ratio*100)+'%':'—'}`;
    }
    if(v.stale){
     const meta=d.getElementById('x2-meta-'+v.id);
     if(meta){meta.textContent=`${fmt(v.fps,1)} FPS · ${v.age_ms??'—'}ms · STALE`;meta.className='x2-cam-meta stale';}
    }
   }
  }

  // Compute thermal stats across body actuators with valid (>0°C) temperature sensors
  const joints=rt?.joints||[];
  let maxMotorTemp=null,maxMotorJoint='',maxBoardTemp=null,sumMotorTemp=0,motorTempCount=0;
  for(const j of joints){
   const hasMt=finite(j.motor_temp)&&j.motor_temp>0;
   const hasBt=hasMt&&finite(j.board_temp)&&j.board_temp>0&&j.board_temp<120;
   if(hasMt){
    sumMotorTemp+=j.motor_temp;motorTempCount+=1;
    if(maxMotorTemp===null||j.motor_temp>maxMotorTemp){maxMotorTemp=j.motor_temp;maxMotorJoint=j.name;}
   }
   if(hasBt&&(maxBoardTemp===null||j.board_temp>maxBoardTemp))maxBoardTemp=j.board_temp;
  }
  const avgMotorTemp=motorTempCount?sumMotorTemp/motorTempCount:null;

  // Update Sticky Top HUD
  const metaEl=d.getElementById('hud-robot-meta');
  if(metaEl&&rt)metaEl.textContent=`SN: ${rt.robot_sn||'—'} · ${rt.firmware_version||'v1.1.4'}`;
  const beacon=d.getElementById('hud-beacon');
  if(beacon){
   beacon.className='hud-beacon'+(!backend.connected?' fault':(backend.runtime_read_only||rt?.preempted_by_external_source)?' warn':'');
  }
  const mc=rt?.mc||{},sys=rt?.system||{},pmu=rt?.pmu||{},hds=rt?.hds||{};
  const tempLevel=maxMotorTemp==null?'':maxMotorTemp>=70?'danger':maxMotorTemp>=55?'warn':'ok';
  renderHudPills([
   {text:'HTTP: OK',level:'ok'},
   {text:'Policy: 直通(无模型)',level:'ok'},
   {text:rt?`ROS2: ${rt.ros2_connected?'OK':'OFF'}`:'ROS2: —',level:rt?.ros2_connected?'ok':'danger'},
   {text:`MC: ${mc.action_desc||'—'}`,level:mc.action_desc?'ok':''},
   {text:backend.runtime_read_only?'权限: 只读观测':'权限: 真机可写',level:backend.runtime_read_only?'warn':'ok'},
   {text:`电量: ${pmu.battery_pct??'—'}% (${fmt(pmu.battery_voltage,1)}V)`,level:pmu.battery_pct!=null&&pmu.battery_pct<25?'danger':'ok'},
   {text:`最高电机温: ${maxMotorTemp!=null?maxMotorTemp+'°C':'—'}`,level:tempLevel}
  ]);

  if(x2Ui&&rt){
   const k=x2Ui.kpis;
   k.sys.main.textContent=`${mc.action_desc||'—'} · ${sys.cur_state||'—'}`;
   k.sys.sub.textContent=`FSM=${mc.fsm_state??'—'} · body=${mc.body_status??'—'} · 源=${mc.input_source_name||rt.input_source_name||'—'}(p${mc.input_source_priority??rt.input_source_priority??'—'}) · age=${mc.age_ms??'—'}ms`;

   k.pmu.main.textContent=`${pmu.battery_pct??'—'}% · ${fmt(pmu.battery_voltage,2)}V / ${fmt(pmu.battery_current,2)}A`;
   k.pmu.sub.textContent=`电池 ${fmt(pmu.battery_temp,1)}°C · PMU ${fmt(pmu.pmu_temp,1)}°C · Orin ${fmt(pmu.orin_voltage,1)}V · age=${pmu.age_ms??'—'}ms`;

   k.thermal.main.textContent=maxMotorTemp!=null?`最高 ${maxMotorTemp}°C · 均值 ${fmt(avgMotorTemp,1)}°C`:'等待温度话题…';
   k.thermal.sub.textContent=maxMotorTemp!=null?`最热关节: ${maxMotorJoint} · 驱动板最高 ${maxBoardTemp??'—'}°C (${motorTempCount}/31 关节在线)`:'订阅 /aima/hal/joint/norealtime/{ddcu,udcu}_joint/state';

   const imuParts=(rt.imu||[]).map(im=>{
    const rpy=im.rpy_deg?im.rpy_deg.map(x=>x.toFixed(1)).join(','):'—';
    return `${im.name==='torso'?'Torso':'Chest'}=[${rpy}]°`;
   });
   k.imu.main.textContent=`HDS ${(hds.alerts||[]).length} 告警 · fatal=${String(!!hds.fatal_active)}`;
   k.imu.sub.textContent=(imuParts.join(' · ')||'IMU 等待中')+(rt.preempted_by_external_source?` · 外部抢占:${rt.preempted_by_external_source}`:'');

   x2Ui.jRows.forEach((row,i)=>{
    const j=joints[i];
    if(!j)return;
    row.group=j.group;
    const cells=row.cells;
    const gLabel=X2_GROUP_LABELS[j.group]||j.group;
    const badge=cells[0].firstChild;if(badge&&badge.textContent!==gLabel)badge.textContent=gLabel;
    if(cells[1].textContent!==j.name)cells[1].textContent=j.name;
    const err=finite(j.published)&&finite(j.feedback)?j.published-j.feedback:null;
    const nums=[fmt(j.requested,3),fmt(j.published,3),fmt(j.feedback,3),fmt(err,3)];
    for(let c=0;c<4;c++){if(cells[2+c].textContent!==nums[c])cells[2+c].textContent=nums[c];}

    // Motor / Board temperature pill (0°C means actuator has no thermistor on that channel)
    const tPill=cells[6].firstChild;
    if(tPill){
     const hasMt=finite(j.motor_temp)&&j.motor_temp>0;
     const hasBt=hasMt&&finite(j.board_temp)&&j.board_temp>0&&j.board_temp<120;
     if(hasMt){
      const mt=j.motor_temp+'°C';
      const bt=hasBt?j.board_temp+'°C':'—';
      const txt=`${mt} / ${bt}`;
      const peak=Math.max(j.motor_temp,hasBt?j.board_temp:0);
      const cls='temp-pill '+(peak>=70?'temp-hot':peak>=55?'temp-warm':'temp-ok');
      if(tPill.textContent!==txt)tPill.textContent=txt;
      if(tPill.className!==cls)tPill.className=cls;
     }else{
      if(tPill.textContent!=='—')tPill.textContent='—';
      if(tPill.className!=='temp-pill temp-na')tPill.className='temp-pill temp-na';
     }
    }
    const st=j.error_code?'ERR:'+j.error_code:(j.state!=null?'OK('+j.state+')':'OK');
    const age=(j.age_ms!=null?j.age_ms+'ms':'—')+(j.stale?' !':'');
    if(cells[7].textContent!==st)cells[7].textContent=st;
    if(cells[8].textContent!==age)cells[8].textContent=age;
   });
   applyX2JointFilter();
  }
 }

 function render(backend){
  const d=root.document,metrics=backend?.metrics||{},robot=metrics.robot;
  syncFaultBadge();
  if(!robot)return;
  const set=(id,v)=>{const node=d.getElementById(id);if(node)node.textContent=text(v);};
  set('console-title',robot.label+' · Console 控制台');d.title=robot.label+' · Console 控制台';
  for(const node of d.querySelectorAll('[data-console-capability]')){const key=node.getAttribute('data-console-capability');if(key in (metrics.capabilities||{}))node.hidden=metrics.capabilities[key]!==true;}
  if(robot.id==='x2'){renderX2(backend,robot);return;}

  // Q1 / Bumi HUD pills
  const metaEl=d.getElementById('hud-robot-meta');
  if(metaEl)metaEl.textContent=String(robot.id||'robot').toUpperCase();
  renderHudPills([
   {text:'HTTP: OK',level:'ok'},
   {text:metrics.inference_service?.connected?'Policy: 在线':'Policy: 离线',level:metrics.inference_service?.connected?'ok':'danger'},
   {text:backend.connected?'SDK: 已连接':'SDK: 未连接',level:backend.connected?'ok':'danger'},
   {text:backend.runtime_read_only?'权限: 只读':'权限: 可写',level:backend.runtime_read_only?'warn':'ok'},
   {text:`阶段: ${backend.phase||'—'}`}
  ]);

  const link=d.getElementById('feedback-link');if(link){link.href='/v1/robots/'+robot.id+'/telemetry';link.textContent=robot.label+' 遥测 JSON →';}
  const modes=d.getElementById('mode');if(modes)for(const option of modes.options){const mode=metrics.modes?.find(m=>m.id===option.value);if(mode){option.disabled=!mode.available;option.title=mode.reason||'';option.textContent=(mode.id==='motion'?'模式1 · 动作跟随':'模式2 · PICO 遥操')+(mode.available?'':' · '+(mode.reason==='human_h1_model_unavailable_for_bumi'?'尚未装配兼容的 H1 模型':mode.reason));}}
  const p=metrics.reference_progress;
  set('reference-progress',p?'参考 '+p.clip_id+' · 帧 '+p.frame+' / '+p.end+(p.advancing?'播放推进中':'未推进'):'等待选择参考任务');
  if(backend.runtime_read_only)set('motor-power-status','未使能；SDK 写入被独立拒绝。取消任务只结束软件预览。');
  if(!Number.isInteger(robot.joint_count)||robot.joint_count<1||robot.joint_count>128)return;
  if(!ui)ui=mount(robot);
  const f=metrics.feedback?.feedback,key=metrics.feedback?.runtime_session+'/'+f?.sequence;
  if(key!==identity){identity=key;received=clock();baseAge=backend.runtime_diagnostics?.feedback_age_ms??backend.source?.receive_age_ms;}
  state=backend;paint();
 }
 const api=Object.freeze({render,quality});if(typeof module!=='undefined')module.exports=api;root.EdgeConsole=api;
})(typeof globalThis!=='undefined'?globalThis:this);

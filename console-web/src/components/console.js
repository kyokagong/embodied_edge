/* Shared presentation extensions. Business state, choices and commands are owned
 * by the same Controller in blinkmorph.js for every robot. No independent polling. */
(function(root){
 'use strict';
 const finite=v=>typeof v==='number'&&Number.isFinite(v),text=v=>v==null?'—':typeof v==='object'?JSON.stringify(v):String(v);
 const fmt=(v,d=3)=>finite(v)?v.toFixed(d):'—';
 let state=null,identity=null,received=0,baseAge=null,ui=null;
 let x2Ui=null,x2Media=null,x2Bound=false,x2ArmBuilt=false,x2ReqSeq=1,x2Latest=null,x2GroupFilter='all',x2LastStopState=null;
let x2NavBound=false,x2NavTimer=null,x2NavMaps=[],x2NavSelectedMap=null,x2NavObjects=[],x2NavImg=null,x2NavImgMapId=null,x2NavLatestTel=null,x2PrevExploreActive=false,x2PrevActiveMapId=null;
let x2LatestPerception=null,x2OverlayEnabled=true,x2LastBev=null;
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
  x2LastBev=bev;
  const ctx=canvas.getContext?.('2d');if(!ctx)return;
  const w=canvas.width,h=canvas.height;
  ctx.fillStyle='#04080d';ctx.fillRect(0,0,w,h);
  const cx=w*0.5,cy=h*0.62,scale=Math.min(w,h)/10.2;
  ctx.strokeStyle='#182b3f';ctx.lineWidth=1;
  for(const r of [1,2,3,4,5]){ctx.beginPath();ctx.arc(cx,cy,r*scale,0,Math.PI*2);ctx.stroke();ctx.fillStyle='#5c7c96';ctx.font='10px monospace';ctx.fillText(r+'m',cx+3,cy-r*scale+11);}
  ctx.strokeStyle='#223b52';ctx.beginPath();ctx.moveTo(cx,0);ctx.lineTo(cx,h);ctx.moveTo(0,cy);ctx.lineTo(w,cy);ctx.stroke();
  // Draw ±0.36 m × 0.72 m body safety corridor shield ahead of robot
  ctx.strokeStyle='rgba(251,146,60,0.40)';ctx.lineWidth=1;
  ctx.strokeRect(cx-0.36*scale,cy-0.72*scale,0.72*scale,0.72*scale);
  ctx.fillStyle='#3ce7d2';ctx.beginPath();ctx.moveTo(cx,cy-10);ctx.lineTo(cx-6,cy+7);ctx.lineTo(cx+6,cy+7);ctx.closePath();ctx.fill();
  const pts=Array.isArray(bev.points_mm)?bev.points_mm:[];
  for(let i=0;i+1<pts.length;i+=2){
   const xm=pts[i]/1000,ym=pts[i+1]/1000,px=cx-ym*scale,py=cy-xm*scale;
   if(px<0||px>=w||py<0||py>=h)continue;
   const dist=Math.hypot(xm,ym);
   ctx.fillStyle=dist<0.8?'#ff5268':dist<2.0?'#f5c156':'#3ce7d2';
   ctx.fillRect(px-1,py-1,2.2,2.2);
  }
  // Overlay downward RGB-D low floor obstacle points (magenta/orange) so operator can verify ground obstacles
  const lowPts=Array.isArray(bev.low_points_mm)?bev.low_points_mm:[];
  for(let i=0;i+1<lowPts.length;i+=2){
   const xm=lowPts[i]/1000,ym=lowPts[i+1]/1000,px=cx-ym*scale,py=cy-xm*scale;
   if(px<0||px>=w||py<0||py>=h)continue;
   const inCorr=Math.abs(ym)<=0.36&&xm<0.72;
   ctx.fillStyle=inCorr?'#ff5268':'#e879f9';
   ctx.fillRect(px-1.6,py-1.6,3.2,3.2);
  }
  // Overlay visual-runner 3D projected objects onto LiDAR BEV when enabled
  if(x2OverlayEnabled&&x2LatestPerception&&Array.isArray(x2LatestPerception.objects)){
   for(const obj of x2LatestPerception.objects){
    const bp=obj.base_pose;if(!bp||!finite(bp.x_m)||!finite(bp.y_m))continue;
    const px=cx-bp.y_m*scale,py=cy-bp.x_m*scale;
    if(px<6||px>w-6||py<6||py>h-6)continue;
    const isLidar=obj.source==='lidar_ray_cone';
    const col=isLidar?'#22c55e':'#f59e0b';
    ctx.save();ctx.translate(px,py);
    ctx.fillStyle=col;ctx.beginPath();ctx.moveTo(0,-6);ctx.lineTo(6,0);ctx.lineTo(0,6);ctx.lineTo(-6,0);ctx.closePath();ctx.fill();
    ctx.strokeStyle='#04080d';ctx.lineWidth=1.2;ctx.stroke();
    const lbl=`${obj.detection?.label||'obj'} ${fmt(obj.depth_m,1)}m`;
    ctx.font='bold 10px sans-serif';
    const tw=ctx.measureText(lbl).width+6;
    ctx.fillStyle='rgba(4,8,13,0.82)';ctx.fillRect(8,-8,tw,14);
    ctx.fillStyle=col;ctx.fillText(lbl,11,2);
    ctx.restore();
   }
  }
  const n=bev.nearest_m||{};
  for(const [id,val] of [['x2-lid-front',n.front],['x2-lid-rear',n.rear],['x2-lid-left',n.left],['x2-lid-right',n.right]]){
   const el=d.getElementById(id);if(el)el.textContent=val!=null?val.toFixed(2)+' m':'— m';
  }
  const flEl=d.getElementById('x2-lid-floor');
  const fl=bev.floor_nearest_m||{};
  if(flEl){
   if(fl.dropoff){flEl.textContent='⚠ 落差!';flEl.style.color='#f87171';}
   else{
    const fd=fl.corridor_front??fl.front;
    flEl.textContent=fd!=null?fd.toFixed(2)+' m':(fl.stale?'离线':'安全');
    flEl.style.color=fd!=null?(fd<0.45?'#f87171':fd<0.72?'#fbbf24':'#e879f9'):'#86efac';
   }
  }
  const meta=d.getElementById('x2-meta-lidar');
  if(meta){
   const lowCnt=bev.low_points_count??(lowPts.length/2);
   meta.textContent=`${fmt(bev.fps,1)} FPS · ${bev.age_ms??'—'}ms · ${bev.bev_points??0} 点 · 脚下低障=${lowCnt}${fl.dropoff?' · ⚠落差':''}${bev.stale?' · STALE':''}`;
   meta.className=bev.stale?'x2-cam-meta stale':'x2-cam-meta';
  }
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
    root.requestAnimationFrame?.(()=>renderX2PerceptionOverlays());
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
  bindX2NavControls();
 }

 function x2NavSetStatus(textStr,isErr){
  const el=root.document.getElementById('x2-nav-op-status');
  if(!el)return;
  el.textContent=textStr;
  el.style.color=isErr?'#f87171':'#86efac';
 }

 async function x2NavPost(url,body,label){
  try{
   const r=await root.fetch(url,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});
   const v=await r.json().catch(()=>({}));
   if(r.ok&&v.ok!==false){x2NavSetStatus(`✓ ${label} 已受理`,false);return v;}
   x2NavSetStatus(`✗ ${label} 失败 (${r.status}): ${v.error||'unknown'}`,true);
   return null;
  }catch(e){x2NavSetStatus(`✗ ${label} 通信失败: ${e}`,true);return null;}
 }

 function drawX2NavCanvas(){
  const d=root.document,cv=d.getElementById('x2-nav-map-canvas');
  if(!cv)return;
  const ctx=cv.getContext('2d');if(!ctx)return;
  const W=cv.width,H=cv.height;
  ctx.fillStyle='#0f172a';ctx.fillRect(0,0,W,H);
  const slam=x2NavLatestTel?.slam;
  const ex=x2NavLatestTel?.explore;
  // During active autonomous exploration, render the live incremental ExploreGrid instead of a stale saved PNG!
  if(ex?.active&&ex.live_grid&&ex.live_grid.width>0&&ex.live_grid.height>0&&ex.live_grid.cells_b64){
   const g=ex.live_grid;
   const gw=g.width,gh=g.height;
   const [xMin,xMax,yMin,yMax]=Array.isArray(g.bounds_m)&&g.bounds_m.length===4?g.bounds_m:[-5,5,-5,5];
   const spanX=Math.max(0.1,xMax-xMin),spanY=Math.max(0.1,yMax-yMin);
   const toLive=(wx,wy)=>[(wx-xMin)/spanX*W,(1-(wy-yMin)/spanY)*H];
   try{
    const raw=root.atob(g.cells_b64);
    const cw=W/gw,ch=H/gh;
    const cellW=Math.max(1,Math.ceil(cw)),cellH=Math.max(1,Math.ceil(ch));
    const total=gw*gh;
    for(let idx=0;idx<total;idx++){
     const byteIdx=idx>>2;
     if(byteIdx>=raw.length)break;
     const val=(raw.charCodeAt(byteIdx)>>((idx&3)*2))&3;
     if(val===0)continue;
     const gx=idx%gw,gy=(idx/gw)|0;
     ctx.fillStyle=val===2?'#f43f5e':(val===3?'#bae6fd':'#cbd5e1');
     ctx.fillRect(gx*cw,H-(gy+1)*ch,cellW,cellH);
    }
   }catch(_){}
   // Origin crosshair
   const org=toLive(0,0);
   ctx.strokeStyle='rgba(148,163,184,0.45)';ctx.lineWidth=1;
   ctx.beginPath();ctx.moveTo(org[0]-8,org[1]);ctx.lineTo(org[0]+8,org[1]);ctx.moveTo(org[0],org[1]-8);ctx.lineTo(org[0],org[1]+8);ctx.stroke();
   // Candidate frontiers
   if(Array.isArray(g.frontiers_xy)){
    ctx.fillStyle='#38bdf8';
    for(const f of g.frontiers_xy){
     const pt=toLive(f[0],f[1]);
     ctx.beginPath();ctx.arc(pt[0],pt[1],3.5,0,Math.PI*2);ctx.fill();
    }
   }
   // Planned A* path
   if(Array.isArray(g.path_xy)&&g.path_xy.length>=2){
    ctx.strokeStyle='#22c55e';ctx.lineWidth=2.2;ctx.beginPath();
    g.path_xy.forEach((p,i)=>{const pt=toLive(p[0],p[1]);if(i===0)ctx.moveTo(pt[0],pt[1]);else ctx.lineTo(pt[0],pt[1]);});
    ctx.stroke();
   }
   // Active target ring
   if(Array.isArray(g.target_xy)&&g.target_xy.length===2){
    const pt=toLive(g.target_xy[0],g.target_xy[1]);
    ctx.strokeStyle='#f59e0b';ctx.lineWidth=2.5;ctx.beginPath();ctx.arc(pt[0],pt[1],6.5,0,Math.PI*2);ctx.stroke();
   }
   // Live robot pose during mapping
   const pose=slam?.mapping_pose||slam?.pose_map;
   if(pose){
    const pt=toLive(pose.x_m,pose.y_m);
    const ang=-(pose.yaw_rad||0);
    ctx.save();ctx.translate(pt[0],pt[1]);ctx.rotate(ang);
    ctx.fillStyle='#22d3ee';ctx.beginPath();ctx.moveTo(10,0);ctx.lineTo(-7,-6);ctx.lineTo(-4,0);ctx.lineTo(-7,6);ctx.closePath();ctx.fill();
    ctx.restore();
   }
   // Top-left live grid badge
   ctx.fillStyle='rgba(15,23,42,0.82)';ctx.fillRect(8,8,Math.min(W-16,320),24);
   ctx.fillStyle='#38bdf8';ctx.font='12px sans-serif';
   ctx.fillText(`实时建图栅格 · ${ex.map_name||''} · 自由=${ex.explored_free_cells} · 前沿=${ex.frontier_count}`,14,24);
   return;
  }
  const m=x2NavSelectedMap;
  if(!m){ctx.fillStyle='#94a3b8';ctx.font='14px sans-serif';ctx.fillText('暂无已加载地图',16,28);return;}
  if(x2NavImg&&x2NavImg.complete&&x2NavImg.naturalWidth>0){
   ctx.imageSmoothingEnabled=false;
   ctx.drawImage(x2NavImg,0,0,W,H);
  }
  const tf=m.transform;
  const toCanvas=(wx,wy)=>{
   if(!tf||!tf.width||!tf.height)return null;
   const u=tf.origin_u+wx*tf.pixels_per_meter;
   const v=tf.origin_v-wy*tf.pixels_per_meter;
   return [u/tf.width*W,v/tf.height*H];
  };
  // Draw semantic objects
  for(const obj of x2NavObjects){
   const pt=toCanvas(obj.pos_map?.x_m||0,obj.pos_map?.y_m||0);
   if(!pt)continue;
   ctx.fillStyle='#f59e0b';ctx.beginPath();ctx.arc(pt[0],pt[1],5,0,Math.PI*2);ctx.fill();
   ctx.strokeStyle='#0f172a';ctx.lineWidth=1.5;ctx.stroke();
   ctx.fillStyle='#fef3c7';ctx.font='11px sans-serif';ctx.fillText(obj.label||obj.object_id,pt[0]+7,pt[1]+4);
  }
  // Draw robot live pose
  const pose=slam?.pose_map||slam?.mapping_pose;
  if(pose){
   const pt=toCanvas(pose.x_m,pose.y_m);
   if(pt){
    const ang=-(pose.yaw_rad||0);
    ctx.save();ctx.translate(pt[0],pt[1]);ctx.rotate(ang);
    ctx.fillStyle='#22d3ee';ctx.beginPath();ctx.moveTo(10,0);ctx.lineTo(-7,-6);ctx.lineTo(-4,0);ctx.lineTo(-7,6);ctx.closePath();ctx.fill();
    ctx.restore();
   }
  }
 }

 async function refreshX2NavObjects(){
  const d=root.document,tbody=d.getElementById('x2-nav-obj-tbody');
  if(!x2NavSelectedMap||!tbody)return;
  const q=(d.getElementById('x2-nav-obj-query')?.value||'').trim();
  const url=`/v1/x2/maps/${x2NavSelectedMap.map_id}/objects`+(q?`?query=${encodeURIComponent(q)}`:'');
  try{
   const r=await root.fetch(url,{cache:'no-store'});
   if(!r.ok)return;
   const data=await r.json();
   x2NavObjects=Array.isArray(data.objects)?data.objects:[];
   tbody.replaceChildren();
   if(!x2NavObjects.length){
    const tr=d.createElement('tr');const td=d.createElement('td');td.colSpan=4;td.textContent='当前地图暂无语义物体记录';tr.append(td);tbody.append(tr);
   }else{
    for(const obj of x2NavObjects){
     const tr=d.createElement('tr');
     const c1=d.createElement('td');c1.textContent=`${obj.label} (${obj.category||'obj'})`;
     const c2=d.createElement('td');c2.textContent=`(${fmt(obj.pos_map?.x_m,2)}, ${fmt(obj.pos_map?.y_m,2)}, ${fmt(obj.pos_map?.z_m,2)})`;
     const c3=d.createElement('td');c3.textContent=`${Math.round((obj.confidence||0)*100)}% · ${obj.obs_count||1}次${obj.reprojected?' · 已重投影':''}`;
     const c4=d.createElement('td');
     const btn=d.createElement('button');btn.type='button';btn.className='secondary';btn.textContent='导航前往';
     btn.addEventListener('click',()=>void x2NavPost('/v1/skills/navigate/object',{request_id:x2ReqId('navobj'),map_id:x2NavSelectedMap.map_id,object_id:obj.object_id},`导航至 ${obj.label}`));
     c4.append(btn);tr.append(c1,c2,c3,c4);tbody.append(tr);
    }
   }
   drawX2NavCanvas();
  }catch(_){}
 }

 async function refreshX2NavMaps(preferredMapId){
  const d=root.document,sel=d.getElementById('x2-nav-map-select');if(!sel)return;
  try{
   const r=await root.fetch('/v1/x2/maps',{cache:'no-store'});if(!r.ok)return;
   const data=await r.json();
   x2NavMaps=Array.isArray(data.maps)?data.maps:[];
   const prevId=preferredMapId!=null?preferredMapId:x2NavSelectedMap?.map_id;
   sel.replaceChildren();
   if(!x2NavMaps.length){
    const opt=d.createElement('option');opt.value='';opt.textContent='暂无本地地图';sel.append(opt);
    x2NavSelectedMap=null;drawX2NavCanvas();return;
   }
   for(const m of x2NavMaps){
    const opt=d.createElement('option');opt.value=String(m.map_id);
    opt.textContent=`${m.map_name||m.map_id} (#${m.map_id})${m.is_localized_map?' [已定位]':''}${m.object_count?` · ${m.object_count}物体`:''}`;
    sel.append(opt);
   }
   const pick=x2NavMaps.find(m=>m.map_id===prevId)||x2NavMaps.find(m=>m.is_localized_map)||x2NavMaps[0];
   sel.value=String(pick.map_id);
   selectX2NavMap(pick);
  }catch(_){}
 }

 function selectX2NavMap(m){
  x2NavSelectedMap=m;
  if(!m)return;
  if(x2NavImgMapId!==m.map_id){
   x2NavImgMapId=m.map_id;
   const img=new root.Image();
   img.onload=()=>drawX2NavCanvas();
   img.src=m.image_url+`?t=${Date.now()}`;
   x2NavImg=img;
  }
  void refreshX2NavObjects();
  drawX2NavCanvas();
 }

 async function pollX2NavTelemetry(){
  const d=root.document;
  try{
   const r=await root.fetch('/v1/x2/telemetry',{cache:'no-store'});if(!r.ok)return;
   const t=await r.json();x2NavLatestTel=t;
   const setChip=(id,txt,cls)=>{const el=d.getElementById(id);if(!el)return;el.textContent=txt;el.className='agent-chip'+(cls?' '+cls:'');};
   const ns=t.navi_service,vs=t.visual_service,ys=t.yolo_service,sl=t.slam,nv=t.nav,ex=t.explore;
   setChip('x2-badge-navi',ns?.connected?`Navi: ${ns.state||'idle'}`:'Navi: 离线',ns?.connected?'ok':'warn');
   setChip('x2-badge-visual',vs?.connected?`Visual: ${vs.engine_loaded?'TRT就绪':'待机'}`:'Visual: 离线',vs?.connected?'ok':'warn');
   setChip('x2-badge-yolo',ys?.connected?`YOLO: ${ys.backend||'vlm'}`:'YOLO: 离线',ys?.connected?'ok':'warn');
   setChip('x2-badge-slam',`SLAM: ${sl?.slam_state_label||'UNKNOWN'}${sl?.loc_map_id?' #'+sl.loc_map_id:''}`,sl?.slam_state===3?'ok':'');
   setChip('x2-badge-pnc',`PNC: ${nv?.pnc_status_label||'IDLE'}`,nv?.pnc_task_status===1?'ok':'');
   setChip('x2-badge-owner',`Owner: ${t.runtime?.motion_owner||'none'}`,t.runtime?.motion_owner&&t.runtime.motion_owner!=='none'?'warn':'');
   const pr=d.getElementById('x2-nav-pose-readout');
   const p=sl?.pose_map||sl?.mapping_pose;
   if(pr){
    const modeTxt=d.getElementById('x2-nav-click-mode')?.value==='relocalize'?'像素重定位':'导航目标点';
    pr.textContent=p?`位姿 (map): x=${fmt(p.x_m,2)}m y=${fmt(p.y_m,2)}m yaw=${fmt(p.yaw_rad,2)}rad · 点击模式: ${modeTxt}`:`位姿: 未定位 · 点击模式: ${modeTxt}`;
   }
   const ep=d.getElementById('x2-nav-explore-progress');
   if(ep){
    ep.textContent=ex?.active?`自主探索中 (${ex.map_name||'—'} · ${ex.phase}): 自由栅格=${ex.explored_free_cells} · 前沿=${ex.frontier_count} · 视觉未覆=${ex.visual_unseen_count} · 站点=${ex.visited_stations} · 物体=${ex.detected_objects} · ${fmt(ex.elapsed_s,0)}s · ${ex.last_event||''}`:(ex?.resumable?`自主探索已暂停 (${ex.map_name||'—'}) · 已保留任务检查点，可选择任意任务恢复`:'自主探索: 空闲');
   }
   const nowActive=Boolean(ex?.active);
   const activeMapId=ns?.active_map_id??null;
   const exploreJustFinished=x2PrevExploreActive&&!nowActive;
   const activeMapChanged=activeMapId!=null&&activeMapId!==x2PrevActiveMapId;
   x2PrevExploreActive=nowActive;
   if(activeMapId!=null)x2PrevActiveMapId=activeMapId;
   if(exploreJustFinished||activeMapChanged){
    void refreshX2NavMaps(activeMapId);
   }
   renderX2ExploreTasks(ex);
   x2LatestPerception=t.latest_perception||null;
   renderX2PerceptionOverlays();
   drawX2NavCanvas();
  }catch(_){}
 }

 function x2TaskStatusLabel(st){
  return ({pending:'待执行',running:'进行中',paused:'已暂停',completed:'已完成',failed:'失败',skipped:'已跳过'})[st]||st||'—';
 }

 function renderX2ExploreTasks(ex){
  const d=root.document;
  const listEl=d.getElementById('x2-explore-task-list');
  const resumeBtn=d.getElementById('x2-nav-explore-resume');
  if(resumeBtn)resumeBtn.disabled=!(ex&&ex.resumable&&!ex.active);
  const chip=d.getElementById('x2-task-phase-chip');
  if(chip){
   chip.textContent=ex?.active?`执行中 · ${ex.phase}`:(ex?.resumable?'可恢复检查点':'空闲');
   chip.className='agent-chip'+(ex?.active?' ok':(ex?.resumable?' warn':''));
  }
  const tasks=Array.isArray(ex?.tasks)?ex.tasks:[];
  const cur=tasks.find(x=>x.id===ex?.current_task_id)||tasks.find(x=>x.status==='running');
  const setT=(id,v)=>{const el=d.getElementById(id);if(el)el.textContent=v;};
  setT('x2-task-cur-title',cur?cur.title:(ex?.resumable?`已暂停（地图: ${ex.map_name||'—'}）`:'暂无运行中的探索任务'));
  setT('x2-task-cur-goal',ex?.current_goal||cur?.goal||'—');
  setT('x2-task-cur-doing',ex?.current_action||cur?.doing||ex?.last_event||'—');
  if(!listEl)return;
  if(!tasks.length){
   listEl.replaceChildren();
   const empty=d.createElement('div');empty.className='x2-task-empty';
   empty.textContent='启动自主探索后将列出 360° 环视、前沿探索、回原点闭环与保存重投影各阶段任务；中断后可点任意任务恢复继续。';
   listEl.append(empty);
   return;
  }
  const prevScroll=listEl.scrollTop;
  listEl.replaceChildren();
  for(const tk of tasks){
   const st=tk.status||'pending';
   const card=d.createElement('div');card.className=`x2-task-item st-${st}`;
   const r1=d.createElement('div');r1.className='x2-task-row1';
   const title=d.createElement('span');title.className='x2-task-title';title.textContent=tk.title||tk.id;
   const meta=d.createElement('div');meta.className='x2-task-meta';
   const badge=d.createElement('span');badge.className=`x2-task-badge st-${st}`;
   badge.textContent=`${x2TaskStatusLabel(st)}${tk.progress_pct?` ${tk.progress_pct}%`:''}`;
   meta.append(badge);
   if(ex?.resumable){
    const rbtn=d.createElement('button');rbtn.type='button';rbtn.className='secondary x2-task-resume-btn';
    rbtn.textContent=ex.active&&tk.id===ex.current_task_id?'重试':'从此恢复';
    rbtn.title=`从任务「${tk.title}」恢复继续自主探索`;
    rbtn.addEventListener('click',()=>void x2NavPost('/v1/x2/slam/explore/resume',{request_id:x2ReqId('res'),from_task_id:tk.id},`从「${tk.title}」恢复探索`));
    meta.append(rbtn);
   }
   r1.append(title,meta);
   const det=d.createElement('div');det.className='x2-task-detail';
   det.textContent=`目标: ${tk.goal||'—'} ｜ 动作: ${tk.doing||'—'}`;
   card.append(r1,det);
   listEl.append(card);
  }
  listEl.scrollTop=prevScroll;
 }

 function drawPerceptionBoxesOnCanvas(canvas,perc,detailed){
  if(!canvas)return;
  const rect=canvas.getBoundingClientRect();
  const cw=Math.max(1,Math.round(rect.width||canvas.width||384));
  const ch=Math.max(1,Math.round(rect.height||canvas.height||288));
  if(canvas.width!==cw||canvas.height!==ch){canvas.width=cw;canvas.height=ch;}
  const ctx=canvas.getContext?.('2d');if(!ctx)return;
  ctx.clearRect(0,0,cw,ch);
  if(!x2OverlayEnabled||!perc||!Array.isArray(perc.objects)||!perc.objects.length)return;
  const imgW=perc.image_width||640,imgH=perc.image_height||480;
  for(const obj of perc.objects){
   const det=obj.detection;if(!det||!Array.isArray(det.bbox_xyxy)||det.bbox_xyxy.length!==4)continue;
   const [rx1,ry1,rx2,ry2]=det.bbox_xyxy;
   const x1=det.normalized?(rx1/1000*cw):(rx1/imgW*cw);
   const y1=det.normalized?(ry1/1000*ch):(ry1/imgH*ch);
   const x2=det.normalized?(rx2/1000*cw):(rx2/imgW*cw);
   const y2=det.normalized?(ry2/1000*ch):(ry2/imgH*ch);
   const bw=Math.max(4,x2-x1),bh=Math.max(4,y2-y1);
   const isLidar=obj.source==='lidar_ray_cone';
   const col=isLidar?'#22c55e':'#f59e0b';
   ctx.strokeStyle=col;ctx.lineWidth=detailed?2.2:1.6;
   ctx.strokeRect(x1,y1,bw,bh);
   const bp=obj.base_pose||{};
   const tag=detailed
    ?`${det.label} ${Math.round((det.score||0)*100)}% · ${fmt(obj.depth_m,2)}m [${isLidar?'LiDAR':'Est'}] (${fmt(bp.x_m,2)},${fmt(bp.y_m,2)},${fmt(bp.z_m,2)})`
    :`${det.label} ${fmt(obj.depth_m,1)}m${isLidar?'✓':''}`;
   ctx.font=detailed?'bold 12px sans-serif':'bold 10px sans-serif';
   const tw=ctx.measureText(tag).width+6,th=detailed?17:14;
   const ly=Math.max(0,y1-th);
   ctx.fillStyle='rgba(4,8,13,0.82)';ctx.fillRect(x1,ly,Math.min(tw,cw-x1),th);
   ctx.fillStyle=col;ctx.fillText(tag,x1+3,ly+th-4);
  }
 }

 function renderX2PerceptionOverlays(){
  const d=root.document,perc=x2LatestPerception;
  const chip=d.getElementById('x2-yolo-overlay-chip');
  if(chip){
   if(!perc){chip.textContent='YOLO+3D: 待命';chip.className='agent-chip';}
   else if(perc.error){chip.textContent=`YOLO+3D 异常: ${perc.error}`;chip.className='agent-chip warn';}
   else{
    const lidarCnt=(perc.objects||[]).filter(o=>o.source==='lidar_ray_cone').length;
    chip.textContent=`YOLO: ${(perc.objects||[]).length}物体 (${Math.round(perc.yolo_infer_ms||0)}ms) · Visual 3D: ${lidarCnt} LiDAR (${fmt(perc.visual_infer_ms,1)}ms)`;
    chip.className='agent-chip ok';
   }
  }
  const fcCanvas=d.getElementById('x2-yolo-overlay-front_center');
  drawPerceptionBoxesOnCanvas(fcCanvas,perc&&perc.camera_id==='front_center'?perc:null,false);
  const zoomModal=d.getElementById('x2-zoom-modal'),zImg=d.getElementById('x2-zoom-img'),zCv=d.getElementById('x2-zoom-overlay');
  if(zoomModal&&!zoomModal.hidden&&zCv){
   const match=perc&&zImg&&zImg.dataset.stream===perc.camera_id?perc:null;
   drawPerceptionBoxesOnCanvas(zCv,match,true);
  }
  if(x2LastBev)drawX2Lidar(x2LastBev);
 }

 function bindX2NavControls(){
  if(x2NavBound)return;
  x2NavBound=true;
  const d=root.document;
  d.getElementById('x2-nav-refresh-maps')?.addEventListener('click',()=>void refreshX2NavMaps());
  d.getElementById('x2-nav-delete-map')?.addEventListener('click',async()=>{
   const m=x2NavSelectedMap;
   if(!m)return x2NavSetStatus('请先选择要删除的地图',true);
   const msg=`确定永久删除地图「${m.map_name||m.map_id} (#${m.map_id})」及其 3D 语义物体记录吗？此操作不可撤销。`;
   if(typeof root.confirm==='function'&&!root.confirm(msg))return;
   const btn=d.getElementById('x2-nav-delete-map');
   if(btn)btn.disabled=true;
   try{
    const r=await root.fetch(`/v1/x2/maps/${encodeURIComponent(m.map_id)}`,{method:'DELETE'});
    const v=await r.json().catch(()=>({}));
    if(r.ok&&v.ok!==false){
     x2NavSetStatus(`✓ 已删除地图 ${m.map_name||m.map_id} (#${m.map_id})`,false);
     x2NavSelectedMap=null;x2NavImgMapId=null;x2NavImg=null;x2NavObjects=[];
     await refreshX2NavMaps();
     if(!x2NavSelectedMap){
      const tbody=d.getElementById('x2-nav-obj-tbody');
      if(tbody)tbody.replaceChildren();
      drawX2NavCanvas();
     }
    }else{
     const err=v.error||'unknown';
     const hint=err==='mapping_or_explore_active_stop_first'?'建图或自主探索运行中，请先停止再删除':(err==='map_currently_localized_cannot_delete'?'该地图正在定位中，请先退出定位或切换地图':err);
     x2NavSetStatus(`✗ 删除地图失败 (${r.status}): ${hint}`,true);
    }
   }catch(e){x2NavSetStatus(`✗ 删除地图通信失败: ${e}`,true);}
   finally{if(btn)btn.disabled=false;}
  });
  d.getElementById('x2-nav-obj-refresh')?.addEventListener('click',()=>void refreshX2NavObjects());
  d.getElementById('x2-nav-map-select')?.addEventListener('change',e=>{
   const id=Number(e.target.value);const m=x2NavMaps.find(x=>x.map_id===id);if(m)selectX2NavMap(m);
  });
  d.getElementById('x2-nav-reloc-origin')?.addEventListener('click',()=>{
   if(!x2NavSelectedMap)return x2NavSetStatus('请先选择地图',true);
   void x2NavPost('/v1/x2/slam/relocalize',{request_id:x2ReqId('reloc'),map_id:x2NavSelectedMap.map_id,use_origin:true},'原点重定位');
  });
  d.getElementById('x2-nav-map-start')?.addEventListener('click',()=>void x2NavPost('/v1/x2/slam/mapping/start',{request_id:x2ReqId('map')},'手动开始建图'));
  d.getElementById('x2-nav-map-stop')?.addEventListener('click',()=>{
   const name=(d.getElementById('x2-nav-map-name')?.value||'room_map_1').trim();
   void x2NavPost('/v1/x2/slam/mapping/stop',{request_id:x2ReqId('map'),map_name:name},`保存地图 ${name}`).then(()=>refreshX2NavMaps());
  });
  d.getElementById('x2-nav-explore-start')?.addEventListener('click',()=>{
   const name=(d.getElementById('x2-nav-map-name')?.value||'room_map_1').trim();
   const half=Math.max(2,Math.min(15,Number(d.getElementById('x2-nav-fence-half')?.value||5)));
   const dur=Math.max(60,Math.min(1800,Number(d.getElementById('x2-nav-max-dur')?.value||600)));
   void x2NavPost('/v1/x2/slam/explore/start',{request_id:x2ReqId('exp'),map_name:name,fence_bounds_m:[-half,half,-half,half],max_duration_s:dur,min_battery_pct:25,enable_object_mapping:true},`启动自主探索 ${name}`);
  });
  d.getElementById('x2-nav-explore-stop-save')?.addEventListener('click',()=>void x2NavPost('/v1/x2/slam/explore/stop',{save_map:true},'停止探索并保存').then(()=>refreshX2NavMaps()));
  d.getElementById('x2-nav-explore-abort')?.addEventListener('click',()=>void x2NavPost('/v1/x2/slam/explore/stop',{save_map:false},'暂停/中止探索'));
  d.getElementById('x2-nav-explore-resume')?.addEventListener('click',()=>void x2NavPost('/v1/x2/slam/explore/resume',{request_id:x2ReqId('res')},'从中断点恢复探索'));
  d.getElementById('x2-yolo-overlay-toggle')?.addEventListener('change',e=>{
   x2OverlayEnabled=Boolean(e.target.checked);
   renderX2PerceptionOverlays();
  });
  d.getElementById('x2-btn-scan-once')?.addEventListener('click',async()=>{
   const chip=d.getElementById('x2-yolo-overlay-chip');
   if(chip){chip.textContent='YOLO+3D: 正在识图与投影…';chip.className='agent-chip warn';}
   await x2NavPost('/v1/x2/perception/scan_once',{camera_id:'front_center'},'触发实时 YOLO+3D 识图');
  });
  d.getElementById('x2-nav-pause')?.addEventListener('click',()=>void x2NavPost('/v1/x2/nav/pause',{request_id:x2ReqId('np')},'暂停导航'));
  d.getElementById('x2-nav-resume')?.addEventListener('click',()=>void x2NavPost('/v1/x2/nav/resume',{request_id:x2ReqId('nr')},'恢复导航'));
  d.getElementById('x2-nav-stop')?.addEventListener('click',()=>void x2NavPost('/v1/x2/nav/stop',{request_id:x2ReqId('ns')},'停止导航'));
  d.getElementById('x2-nav-map-canvas')?.addEventListener('click',e=>{
   const m=x2NavSelectedMap;if(!m||!m.transform)return x2NavSetStatus('当前地图缺少 grid_map_info 坐标参数',true);
   const rect=e.currentTarget.getBoundingClientRect();
   const u=(e.clientX-rect.left)/rect.width*m.transform.width;
   const v=(e.clientY-rect.top)/rect.height*m.transform.height;
   const mode=d.getElementById('x2-nav-click-mode')?.value||'navigate';
   if(mode==='relocalize'){
    void x2NavPost('/v1/x2/slam/relocalize',{request_id:x2ReqId('reloc'),map_id:m.map_id,use_origin:false,pixel_pose:{u,v,yaw_rad:0}},`像素重定位 (${u.toFixed(0)},${v.toFixed(0)})`);
   }else{
    const x_m=(u-m.transform.origin_u)/m.transform.pixels_per_meter;
    const y_m=-(v-m.transform.origin_v)/m.transform.pixels_per_meter;
    void x2NavPost('/v1/skills/navigate',{request_id:x2ReqId('nav'),map_id:m.map_id,x_m,y_m,yaw_rad:0,radius_m:0.35,max_speed_m_s:0.5,pnc_mode:0},`导航至 (${x_m.toFixed(2)}, ${y_m.toFixed(2)})`);
   }
  });
  void refreshX2NavMaps();
  void pollX2NavTelemetry();
  if(!x2NavTimer&&root.setInterval)x2NavTimer=root.setInterval(()=>void pollX2NavTelemetry(),1500);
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
   const mcSrc=rt?.mc?.input_source_name||'';
   const stickyHint=!rt.preempted_by_external_source&&(mcSrc==='app_proxy'||mcSrc==='rc')?` · 上次源: ${mcSrc}(操作时自动接管)`:'';
   if(vr)vr.textContent=`请求: (${fmt(v.requested?.[0],2)}, ${fmt(v.requested?.[1],2)}, ${fmt(v.requested?.[2],2)}) · 发布: (${fmt(v.published?.[0],2)}, ${fmt(v.published?.[1],2)}, ${fmt(v.published?.[2],2)}) · 速度: ${rt.published_velocity_count??0} · 上肢: ${rt.published_upper_body_count??0}${stickyHint}`;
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

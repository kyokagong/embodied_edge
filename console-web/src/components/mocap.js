/* Read-only source preview. Polling this endpoint never renews robot control. */
(function (root) {
  'use strict';
  function view(state) {
    const empty = {source:'未连接', sequence:'—', points:[], ready:false, streaming:false, reasons:[],parts:{head:null,left:null,right:null}};
    if (!state) return empty;
    if (state.schema !== 'embodied.mocap.state/v1') throw new Error('mocap schema mismatch');
    const frame = state.frame;
    const matching = !frame || frame.source_kind === state.source_kind;
    const streaming = Boolean(state.connected && state.streaming && matching && frame);
    let points = streaming && frame.body && frame.body.joints;
    points = Array.isArray(points) && points.length === 24 && points.every(p => p &&
      Array.isArray(p.position_m) && p.position_m.length === 3 && p.position_m.every(Number.isFinite))
      ? points.map(p => p.position_m) : [];
    return {source:matching ? ({native:'原生 SDK',replay:'回放',synthetic:'合成测试'}[state.source_kind] || '未连接') : '来源不一致',
      sequence:streaming && typeof frame.packet_sequence === 'string' ? frame.packet_sequence : '—',
      // Strict readiness requires an implemented enriched profile, absent in this release.
      points, streaming, ready:false,
      parts:streaming ? {head:frame.head || null,left:frame.left_controller || null,right:frame.right_controller || null} : empty.parts,
      reasons:Array.isArray(state.reasons) ? state.reasons.map(String) : []};
  }
  if (typeof module !== 'undefined') module.exports = {view};
  if (!root.document) return;
  const $ = id => root.document.getElementById(id);
  const edges = [[0,1],[0,2],[0,3],[1,4],[2,5],[3,6],[4,7],[5,8],[6,9],[7,10],[8,11],
    [9,12],[9,13],[9,14],[12,15],[13,16],[14,17],[16,18],[17,19],[18,20],[19,21],[20,22],[21,23]];
  function draw(points) {
    const canvas = $('skeleton'), ctx = canvas.getContext('2d');
    ctx.clearRect(0,0,canvas.width,canvas.height);
    if (!points.length) {ctx.fillStyle='#93a5b5';ctx.font='18px sans-serif';ctx.fillText('暂无新鲜 Body 数据',24,50);return;}
    const xs=points.map(p=>p[0]), ys=points.map(p=>p[1]);
    const minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys);
    const scale=Math.min(480/Math.max(maxX-minX,.1),360/Math.max(maxY-minY,.1));
    const xy=points.map(p=>[280+(p[0]-(minX+maxX)/2)*scale,220-(p[1]-(minY+maxY)/2)*scale]);
    ctx.strokeStyle='#59d8d1';ctx.lineWidth=3;
    for (const [a,b] of edges) {ctx.beginPath();ctx.moveTo(...xy[a]);ctx.lineTo(...xy[b]);ctx.stroke();}
    ctx.fillStyle='#e2f8f6';for (const p of xy) {ctx.beginPath();ctx.arc(...p,4,0,Math.PI*2);ctx.fill();}
  }
  function render(state, error) {
    const v=view(state);
    $('source').textContent=v.source;$('streaming').textContent=v.streaming?'接收中':'未接收 / 已失效';
    $('ready').textContent=v.ready?'数据就绪':'数据未通过严格校验';
    $('sequence').textContent=v.sequence;$('age').textContent=state && state.receive_age_ms != null ? `${state.receive_age_ms} ms`:'—';
    $('reason').textContent=error || v.reasons.join('\n') || '等待来源连接';
    $('profile').textContent=state && state.frame ? state.frame.frame_profile_id : '未确认';
    $('counts').textContent=state ? JSON.stringify(state.counters,null,2) : '—';
    $('recording').textContent=state ? JSON.stringify(state.recording,null,2) : '—';
    const poseText = pose => {
      if (!pose || !Array.isArray(pose.position_m) || pose.position_m.length!==3 || !pose.position_m.every(Number.isFinite)) return '位姿未知 / 本包缺失';
      return `源位置 (m)：${pose.position_m.map(v=>v.toFixed(3)).join(', ')}\n追踪状态：${pose.tracking_status || 'unknown'}\n样本时钟：${pose.clock_kind || 'unknown'}`;
    };
    const numberText = value => Number.isFinite(value) ? value.toFixed(3) : '未知';
    $('head-pose').textContent=poseText(v.parts.head);
    for (const side of ['left','right']) {
      const part=v.parts[side];
      $(`${side}-pose`).textContent=poseText(part && part.pose)+`\nGrip：${numberText(part && part.grip)}  Trigger：${numberText(part && part.trigger)}`;
    }
    draw(v.points);
  }
  async function refresh() {
    try {
      const response=await fetch('/v1/inputs/mocap/state',{cache:'no-store',signal:AbortSignal.timeout(1500)});
      if (!response.ok) throw new Error(`动捕服务不可用 (${response.status})`);
      render(await response.json());
    } catch(error) {render(null,error.message);}
    root.setTimeout(refresh,200);
  }
  refresh();
})(typeof globalThis !== 'undefined' ? globalThis : this);

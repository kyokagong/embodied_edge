/* System 2 Agent Workbench & Model Configuration UI
 * Uses single SSE /v1/agent/events, same-origin /v1/agent/* proxy, and downward-only Dry-Run lock. */
(function (root) {
  'use strict';
  if (!root.document) return;

  const d = root.document;
  const $ = (id) => d.getElementById(id);

  let es = null;
  let agentState = null;
  let agentConfig = null;
  let toolSeq = 0;
  let bound = false;
  let recognition = null;
  let recording = false;
  let logEntries = [];
  let logLatestSeq = 0;
  let logViewClearedBeforeSeq = 0;
  let turnStatus = null;
  let neutralStandBusy = false;
  let calibrationStatus = null;
  let calibrationBypassed = false;
  let calModalAutoShown = false;
  let pendingChatAfterCal = null;
  let calBusy = false;
  const hudState = {
    headLoc: null,
    wristMeasure: null,
    anchor: null,
  };
  const MAX_UI_LOGS = 400;

  function setChip(el, text, cls) {
    if (!el) return;
    el.textContent = text;
    el.className = 'agent-chip' + (cls ? ' ' + cls : '');
  }

  function escHtml(s) {
    return String(s ?? '')
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;');
  }

  async function agentFetch(path, opts = {}) {
    const res = await root.fetch(path, {
      cache: 'no-store',
      headers: { 'Content-Type': 'application/json', ...(opts.headers || {}) },
      ...opts,
    });
    let data = {};
    try {
      data = await res.json();
    } catch (_) {}
    if (!res.ok) {
      throw new Error(data.error || `HTTP ${res.status}`);
    }
    return data;
  }

  function appendChatCard(kind, metaChips, bodyText, cotText) {
    const feed = $('agent-chat-feed');
    if (!feed) return;
    const empty = feed.querySelector('.agent-empty');
    if (empty) empty.remove();

    const card = d.createElement('div');
    card.className = 'agent-msg ' + kind;
    const meta = d.createElement('div');
    meta.className = 'agent-msg-meta';
    for (const c of metaChips) {
      const sp = d.createElement('span');
      sp.className = 'agent-chip' + (c.cls ? ' ' + c.cls : '');
      sp.textContent = c.text;
      meta.append(sp);
    }
    const body = d.createElement('div');
    body.className = 'agent-msg-body';
    body.textContent = bodyText;
    card.append(meta, body);

    if (cotText) {
      const det = d.createElement('details');
      const sum = d.createElement('summary');
      sum.textContent = 'CoT 思考摘要';
      sum.style.cursor = 'pointer';
      sum.style.fontSize = '11px';
      sum.style.color = '#88a8c2';
      const pre = d.createElement('div');
      pre.className = 'agent-msg-cot';
      pre.textContent = cotText;
      det.append(sum, pre);
      card.append(det);
    }
    feed.append(card);
    feed.scrollTop = feed.scrollHeight;
  }

  function upsertToolCard(data, isResult) {
    const feed = $('agent-tool-feed');
    if (!feed) return;
    const empty = feed.querySelector('.agent-empty');
    if (empty) empty.remove();

    const callId = data.call_id || `call_${++toolSeq}`;
    let card = feed.querySelector(`[data-call-id="${callId}"]`);
    if (!card) {
      toolSeq += 1;
      card = d.createElement('div');
      card.className = 'agent-tool-card';
      card.dataset.callId = callId;
      card.dataset.seq = String(toolSeq);
      feed.append(card);
    }
    const seqNum = card.dataset.seq || String(toolSeq);
    const status = isResult ? (data.status === 'ok' ? 'OK' : 'ERR') : 'RUNNING';
    const chipCls = !isResult ? 'blue' : data.status === 'ok' ? 'ok' : 'danger';
    const durTxt = isResult && data.duration_ms != null ? ` · ${data.duration_ms}ms` : '';

    const argsStr = JSON.stringify(data.args ?? {});
    const resStr = isResult ? JSON.stringify(data.result ?? {}) : '执行中…';
    const fullJson = JSON.stringify(data, null, 2);

    card.innerHTML =
      `<div class="agent-tool-head">` +
      `<span>#${seqNum} ${escHtml(data.tool || 'unknown')}</span>` +
      `<span class="agent-chip ${chipCls}">${status}${durTxt}</span>` +
      `</div>` +
      `<div class="agent-tool-kv">` +
      `<div>args: ${escHtml(argsStr.slice(0, 180))}</div>` +
      `<div>res : ${escHtml(resStr.slice(0, 220))}</div>` +
      `</div>` +
      `<details><summary>展开完整 JSON</summary><pre>${escHtml(fullJson)}</pre></details>`;

    const countEl = $('agent-tool-count');
    if (countEl) countEl.textContent = `${toolSeq} Calls`;
    feed.scrollTop = feed.scrollHeight;

    // Update 6-camera HUD overlays & TCP-target telemetry from locate / wrist_measure results
    if (isResult && data.result) {
      if (data.tool === 'x2_wrist_measure_gap' || data.result.mode === 'active_self' || data.result.mode === 'observer_side') {
        hudState.wristMeasure = data.result;
        if (data.result.ok && Array.isArray(data.result.target_base_m)) {
          hudState.anchor = {
            ...(hudState.anchor || {}),
            target_base_m: data.result.target_base_m,
            active_tcp_base_m: data.result.active_tcp_base_m || hudState.anchor?.active_tcp_base_m,
            tcp_to_target_delta_m: data.result.recommended_delta_base_m,
            source: `${data.result.mode || 'wrist'}:${data.result.method || 'd405'}`,
            arm: data.result.active_arm,
            observer_arm: data.result.observer_arm,
            conflict_warning: data.result.conflict_warning || null,
          };
        }
        renderAllHudOverlays();
        updateTcpTargetDeltaPanel();
      } else if (data.result.overlays || data.result.loc?.overlays || data.result.bbox || data.result.loc?.bbox) {
        const loc = data.result.loc || data.result;
        hudState.headLoc = loc;
        if (loc.ok !== false && Array.isArray(loc.point_base_m)) {
          const s3d = loc.object_3d_space && loc.object_3d_space.ok ? loc.object_3d_space : null;
          hudState.anchor = {
            ...(hudState.anchor || {}),
            target_base_m: loc.point_base_m,
            surface_point_base_m: loc.surface_point_base_m || hudState.anchor?.surface_point_base_m,
            support_surface_z_m: loc.support_surface_z_m ?? s3d?.support_surface_z_m ?? null,
            visible_3d_bounds_m: loc.visible_3d_bounds_m || s3d?.visible_3d_bounds_m || null,
            inferred_3d_box_m: loc.inferred_3d_box_m || s3d?.inferred_3d_box_m || null,
            grasp_hints: loc.grasp_hints || s3d?.grasp_hints || null,
            source: loc.depth_source || 'tri_modal',
            arm: loc.recommended_arm || hudState.anchor?.arm,
            stereo_ready: loc.stereo_ready,
            degraded_modalities: loc.degraded_modalities,
            conflict_warning: loc.conflict_warning || null,
          };
        }
        renderAllHudOverlays();
        updateTcpTargetDeltaPanel();
      }
    }
  }

  function fmtSignedCm(m) {
    if (typeof m !== 'number' || !Number.isFinite(m)) return '—';
    const cm = m * 100.0;
    return `${cm >= 0 ? '+' : ''}${cm.toFixed(1)}cm`;
  }

  function drawHudBanner(ctx, w, lines) {
    if (!Array.isArray(lines) || !lines.length) return;
    ctx.save();
    ctx.font = '11px monospace';
    const padX = 6;
    const padY = 4;
    const lineH = 14;
    let maxW = 0;
    for (const ln of lines) {
      const tw = ctx.measureText ? ctx.measureText(ln.text).width : ln.text.length * 6.5;
      if (tw > maxW) maxW = tw;
    }
    const boxW = Math.min(w - 8, Math.ceil(maxW) + padX * 2);
    const boxH = lines.length * lineH + padY * 2 - 2;
    ctx.fillStyle = 'rgba(7, 13, 24, 0.78)';
    ctx.fillRect(4, 4, boxW, boxH);
    ctx.strokeStyle = 'rgba(92, 162, 214, 0.45)';
    ctx.lineWidth = 1;
    ctx.strokeRect(4, 4, boxW, boxH);
    lines.forEach((ln, idx) => {
      ctx.fillStyle = ln.color || '#d8f1ff';
      ctx.fillText(ln.text, 4 + padX, 4 + padY + 10 + idx * lineH, boxW - padX * 2);
    });
    ctx.restore();
  }

  function drawSingleCameraOverlay(camKey, entry, label, isPrimary, hudLines) {
    const canvas = $(`x2-vision-overlay-${camKey}`);
    const img = $(`x2-img-${camKey}`);
    if (!canvas || !img) return;
    const ctx = canvas.getContext?.('2d');
    if (!ctx) return;
    const w = img.clientWidth || 384;
    const h = img.clientHeight || 240;
    canvas.width = w;
    canvas.height = h;
    ctx.clearRect(0, 0, w, h);

    if (entry) {
      const srcW = (entry.size && entry.size[0]) || img.naturalWidth || 640;
      const srcH = (entry.size && entry.size[1]) || img.naturalHeight || 480;
      // Account for CSS object-fit: contain letterboxing
      const scale = Math.min(w / srcW, h / srcH);
      const offX = (w - srcW * scale) * 0.5;
      const offY = (h - srcH * scale) * 0.5;
      const mapX = (x) => offX + x * scale;
      const mapY = (y) => offY + y * scale;

      if (Array.isArray(entry.bbox) && entry.bbox.length === 4) {
        const [x1, y1, x2, y2] = entry.bbox;
        ctx.strokeStyle = isPrimary ? '#3ce7d2' : '#ffbe3d';
        ctx.lineWidth = isPrimary ? 2.0 : 1.5;
        ctx.strokeRect(mapX(x1), mapY(y1), (x2 - x1) * scale, (y2 - y1) * scale);
      }
      if (Array.isArray(entry.box_3d_corners_px) && entry.box_3d_corners_px.length === 8) {
        const pts = entry.box_3d_corners_px.map((p) => [mapX(Number(p[0])), mapY(Number(p[1]))]);
        const drawEdges = (pairs, color, width) => {
          ctx.save();
          ctx.strokeStyle = color;
          ctx.lineWidth = width;
          ctx.beginPath();
          for (const [i, j] of pairs) {
            ctx.moveTo(pts[i][0], pts[i][1]);
            ctx.lineTo(pts[j][0], pts[j][1]);
          }
          ctx.stroke();
          ctx.restore();
        };
        // Bottom support face (amber), vertical pillars (cyan), top face (mint)
        drawEdges([[0, 1], [1, 2], [2, 3], [3, 0]], '#ffbe3d', 2.0);
        drawEdges([[0, 4], [1, 5], [2, 6], [3, 7]], 'rgba(60, 231, 210, 0.85)', 1.5);
        drawEdges([[4, 5], [5, 6], [6, 7], [7, 4]], '#7ef0be', 2.0);
      }
      if (Array.isArray(entry.pixel) && entry.pixel.length === 2) {
        const px = mapX(entry.pixel[0]);
        const py = mapY(entry.pixel[1]);
        ctx.fillStyle = '#ff5268';
        ctx.beginPath();
        ctx.arc(px, py, 4, 0, Math.PI * 2);
        ctx.fill();
        const boxW = Math.min(w - 4, label.length * 6.5 + 10);
        const bx = Math.max(2, Math.min(w - boxW - 2, px - 4));
        const by = Math.max(2, py - 20);
        ctx.fillStyle = 'rgba(7, 13, 24, 0.82)';
        ctx.fillRect(bx, by, boxW, 16);
        ctx.fillStyle = isPrimary ? '#7ef0be' : '#ffd87a';
        ctx.font = '11px monospace';
        ctx.fillText(label, bx + 4, by + 12);
      }
    }

    if (Array.isArray(hudLines) && hudLines.length > 0) {
      drawHudBanner(ctx, w, hudLines);
    }
  }

  function buildHeadHudLines() {
    const loc = hudState.headLoc;
    const anc = hudState.anchor;
    if (!loc && !anc) return [];
    const lines = [];
    const activeMods = loc?.arbitration?.active_modalities;
    const srcLabel = Array.isArray(activeMods) && activeMods.length
      ? activeMods.filter((m) => m !== 'plane').join('+') || loc.depth_source || 'head'
      : (anc?.source || loc?.depth_source || 'head');
    const stereoOffline = loc?.stereo_ready === false || anc?.stereo_ready === false;
    const warnTxt = anc?.conflict_warning || loc?.conflict_warning || (stereoOffline ? 'stereo_offline' : null);
    if (warnTxt) {
      lines.push({ text: `SRC: ${srcLabel} | WARN: ${String(warnTxt).slice(0, 34)}`, color: '#ffb84d' });
    } else {
      lines.push({ text: `SRC: ${srcLabel}`, color: '#7ef0be' });
    }
    const tgt = anc?.target_base_m || loc?.point_base_m;
    if (Array.isArray(tgt) && tgt.length === 3) {
      lines.push({
        text: `TGT: [${tgt.map((v) => Number(v).toFixed(2)).join(',')}]m`,
        color: '#d8f1ff',
      });
    }
    const ib = anc?.inferred_3d_box_m || loc?.inferred_3d_box_m || loc?.object_3d_space?.inferred_3d_box_m;
    const gh = anc?.grasp_hints || loc?.grasp_hints || loc?.object_3d_space?.grasp_hints;
    const supZ = anc?.support_surface_z_m ?? loc?.support_surface_z_m ?? loc?.object_3d_space?.support_surface_z_m;
    if (ib && Array.isArray(ib.extents_xyz) && ib.extents_xyz.length === 3) {
      const ex = ib.extents_xyz.map((v) => (Number(v) * 100.0).toFixed(1));
      const zb = Array.isArray(gh?.side_grasp_z_band_m) && gh.side_grasp_z_band_m.length === 2
        ? ` Z带[${Number(gh.side_grasp_z_band_m[0]).toFixed(3)}..${Number(gh.side_grasp_z_band_m[1]).toFixed(3)}]`
        : '';
      const supStr = typeof supZ === 'number' ? ` 面${Number(supZ).toFixed(3)}m` : '';
      const badFit = gh?.width_fits_gripper_10cm === false || gh?.top_down_recommended === true;
      lines.push({
        text: `3D: ${ex[0]}×${ex[1]}×${ex[2]}cm${zb}${supStr}`,
        color: badFit ? '#ffb84d' : '#7ef0be',
      });
    }
    const delta = computeLiveTcpDeltaM();
    if (delta) {
      const distCm = Math.hypot(delta[0], delta[1], delta[2]) * 100.0;
      lines.push({
        text: `TCP->TGT: Δx${fmtSignedCm(delta[0])} Δy${fmtSignedCm(delta[1])} Δz${fmtSignedCm(delta[2])} (|Δ|=${distCm.toFixed(1)}cm)`,
        color: distCm <= 5.0 ? '#7ef0be' : '#9ed4ff',
      });
    }
    return lines;
  }

  function buildWristHudLines(camKey) {
    const wm = hudState.wristMeasure;
    if (!wm) return [];
    const side = camKey === 'wrist_left_rgb' ? 'left' : camKey === 'wrist_right_rgb' ? 'right' : null;
    if (!side) return [];
    const matchesActive = wm.mode === 'active_self' && wm.active_arm === side;
    const matchesObserver = wm.mode === 'observer_side' && wm.observer_arm === side;
    if (!matchesActive && !matchesObserver) return [];

    const lines = [];
    const zCm = typeof wm.d405_surface_z_m === 'number' ? `${(wm.d405_surface_z_m * 100.0).toFixed(1)}cm` : '—';
    const modeTag = wm.mode === 'active_self' ? 'ACTIVE_SELF' : 'OBSERVER';
    lines.push({
      text: `D405: ${zCm} · ${modeTag} (${wm.method || wm.error || 'n/a'})`,
      color: wm.ok ? '#7ef0be' : '#ff7b8a',
    });
    if (matchesActive && typeof wm.forward_gap_mm === 'number') {
      lines.push({
        text: `GAP: fwd ${(wm.forward_gap_mm / 10).toFixed(1)}cm lat ${(wm.lateral_offset_mm / 10).toFixed(1)}cm z ${(wm.vertical_offset_mm / 10).toFixed(1)}cm`,
        color: '#d8f1ff',
      });
    } else if (Array.isArray(wm.recommended_delta_base_m) && wm.recommended_delta_base_m.length === 3) {
      const [dx, dy, dz] = wm.recommended_delta_base_m;
      const dCm = Math.hypot(dx, dy, dz) * 100.0;
      lines.push({
        text: `Δ: ${fmtSignedCm(dx)} ${fmtSignedCm(dy)} ${fmtSignedCm(dz)} (|Δ|=${dCm.toFixed(1)}cm)`,
        color: '#d8f1ff',
      });
    }
    if (typeof wm.d405_tip_vs_fk_residual_mm === 'number') {
      const rejected = Boolean(wm.rejected_candidates && wm.rejected_candidates.d405_same_frame_relative_depth);
      lines.push({
        text: rejected
          ? `tip_err=${wm.d405_tip_vs_fk_residual_mm.toFixed(0)}mm REJECTED (using FK TCP)`
          : `tip_err=${wm.d405_tip_vs_fk_residual_mm.toFixed(0)}mm OK`,
        color: rejected ? '#ff6b7a' : '#7ef0be',
      });
    } else if (wm.too_close_for_d405) {
      lines.push({ text: 'D405 <7cm 盲区 (建议闭爪或启副手)', color: '#ffb84d' });
    }
    return lines;
  }

  function computeLiveTcpDeltaM() {
    const anc = hudState.anchor;
    if (!anc) return null;
    if (Array.isArray(anc.tcp_to_target_delta_m) && anc.tcp_to_target_delta_m.length === 3) {
      return anc.tcp_to_target_delta_m.map(Number);
    }
    if (Array.isArray(anc.target_base_m) && anc.target_base_m.length === 3 && Array.isArray(anc.active_tcp_base_m) && anc.active_tcp_base_m.length === 3) {
      return [
        Number(anc.target_base_m[0]) - Number(anc.active_tcp_base_m[0]),
        Number(anc.target_base_m[1]) - Number(anc.active_tcp_base_m[1]),
        Number(anc.target_base_m[2]) - Number(anc.active_tcp_base_m[2]),
      ];
    }
    return null;
  }

  function updateTcpTargetDeltaPanel() {
    const el = $('agent-hand-tcp-delta');
    if (!el) return;
    const anc = hudState.anchor;
    const delta = computeLiveTcpDeltaM();
    if (!anc && !delta) {
      el.textContent = '—';
      return;
    }
    const src = anc?.source ? ` [${anc.source}]` : '';
    let boxSuffix = '';
    const ib = anc?.inferred_3d_box_m;
    const gh = anc?.grasp_hints;
    if (ib && Array.isArray(ib.extents_xyz) && ib.extents_xyz.length === 3) {
      const ex = ib.extents_xyz.map((v) => (Number(v) * 100.0).toFixed(1));
      let zTag = '';
      if (Array.isArray(gh?.side_grasp_z_band_m) && gh.side_grasp_z_band_m.length === 2) {
        const zlo = Number(gh.side_grasp_z_band_m[0]);
        const zhi = Number(gh.side_grasp_z_band_m[1]);
        zTag = ` · Z带[${zlo.toFixed(3)}..${zhi.toFixed(3)}]m`;
        if (Array.isArray(anc?.active_tcp_base_m) && anc.active_tcp_base_m.length === 3) {
          const tz = Number(anc.active_tcp_base_m[2]);
          if (tz > zhi) zTag += ` (Z偏高+${((tz - zhi) * 100).toFixed(1)}cm)`;
          else if (tz < zlo) zTag += ` (Z偏低${((tz - zlo) * 100).toFixed(1)}cm)`;
          else zTag += ' (Z带内✓)';
        }
      }
      boxSuffix = ` | 3D:${ex[0]}×${ex[1]}×${ex[2]}cm${zTag}`;
    }
    if (delta) {
      const distCm = Math.hypot(delta[0], delta[1], delta[2]) * 100.0;
      el.textContent = `ΔX ${fmtSignedCm(delta[0])} · ΔY ${fmtSignedCm(delta[1])} · ΔZ ${fmtSignedCm(delta[2])} · |Δ|=${distCm.toFixed(1)}cm${src}${boxSuffix}`;
    } else if (Array.isArray(anc?.target_base_m)) {
      el.textContent = `目标 [${anc.target_base_m.map((v) => Number(v).toFixed(3)).join(',')}]m${src}${boxSuffix}`;
    }
  }

  function renderAllHudOverlays() {
    const allCams = ['front_center', 'stereo_left', 'stereo_right', 'rgbd_rgb', 'wrist_left_rgb', 'wrist_right_rgb'];
    const loc = hudState.headLoc;
    const primaryCam = loc?.camera || 'rgbd_rgb';
    const label = loc && Array.isArray(loc.point_base_m)
      ? `${loc.target || 'target'} [${loc.point_base_m.join(',')}]`
      : String(loc?.target || 'target');
    const headLines = buildHeadHudLines();

    for (const camKey of allCams) {
      const isWrist = camKey === 'wrist_left_rgb' || camKey === 'wrist_right_rgb';
      let entry = null;
      if (!isWrist && loc) {
        if (loc.overlays && typeof loc.overlays === 'object' && loc.overlays[camKey]) {
          entry = loc.overlays[camKey];
        } else if (camKey === primaryCam && (loc.pixel || loc.bbox)) {
          entry = { pixel: loc.pixel, bbox: loc.bbox, size: loc.rgb_size || [640, 480] };
        }
      }
      const hudLines = isWrist
        ? buildWristHudLines(camKey)
        : (camKey === 'rgbd_rgb' || camKey === 'front_center' ? headLines : []);
      drawSingleCameraOverlay(camKey, entry, label, camKey === primaryCam, hudLines);
    }
  }

  function drawVisionOverlay(loc) {
    hudState.headLoc = loc;
    renderAllHudOverlays();
  }

  function updateManipulationPanel(op) {
    const statusChip = $('agent-op-hand-status');
    const stage = String(op.stage || 'idle');
    const armLabel = op.arm === 'left' ? '左臂' : op.arm === 'right' ? '右臂' : op.arm === 'both' ? '双臂' : '上肢';
    const isErr = stage === 'failed' || stage === 'stopped';
    const isDone = stage === 'completed' || stage === 'dry_run_solved' || stage === 'retracted';
    setChip(statusChip, `${armLabel} · ${stage}`, isErr ? 'danger' : isDone ? 'ok' : 'blue');

    const stagesMap = [
      ['agent-stg-mode', ['mode_upper_body', 'executing_gesture', 'ik_solving', 'pre_grasp', 'closing_claw', 'positioned', 'retracted', 'completed', 'dry_run_solved']],
      ['agent-stg-plan', ['ik_solving', 'pre_grasp', 'executing_gesture', 'closing_claw', 'completed', 'dry_run_solved']],
      ['agent-stg-move', ['executing_gesture', 'positioned', 'closing_claw', 'completed']],
      ['agent-stg-claw', ['closing_claw', 'completed']],
      ['agent-stg-done', ['completed', 'dry_run_solved', 'retracted']],
    ];
    for (const [id, activeSet] of stagesMap) {
      const el = $(id);
      if (!el) continue;
      el.className = 'agent-stage' + (activeSet.includes(stage) ? (stage === 'completed' || stage === 'dry_run_solved' ? ' done' : ' now') : '');
    }

    const set = (id, v) => { const el = $(id); if (el) el.textContent = v; };
    set('agent-hand-api', op.api || 'POST /v1/skills/manipulation/sequence');
    const prog = Array.isArray(op.frame_progress) ? `${op.frame_progress[0]}/${op.frame_progress[1]} 帧` : (op.gesture || op.preset || '—');
    set('agent-hand-seq', `${armLabel} · ${prog}${op.generation != null ? ` · gen #${op.generation}` : ''}`);
    if (Array.isArray(op.key_joints) && op.key_joints.length) {
      const summary = op.key_joints
        .map((j) => `${j.name.replace('_joint', '')}: ${j.requested} vs ${j.feedback}`)
        .join(' | ');
      set('agent-hand-joints', summary + (op.max_final_joint_err_rad != null ? ` (max err ${op.max_final_joint_err_rad})` : ''));
    } else if (op.semantic_state) {
      set('agent-hand-joints', String(op.semantic_state));
    }

    const claw = op.claw || {};
    const fb = typeof claw.feedback === 'number' ? claw.feedback : null;
    const req = typeof claw.requested === 'number' ? claw.requested : null;
    const pct = fb != null ? Math.round(fb * 100) : req != null ? Math.round(req * 100) : null;
    if (pct != null) {
      set(
        'agent-hand-claw-text',
        `夹爪(${claw.side || armLabel}) 目标 ${req != null ? Math.round(req * 100) + '%' : '—'} · 反馈 ${fb != null ? Math.round(fb * 100) + '%' : '待读'}`
      );
      const fill = $('agent-hand-claw-bar');
      if (fill) fill.style.width = `${Math.max(0, Math.min(100, pct))}%`;
    }
  }

  function updateLocomotionPanel(op) {
    const statusChip = $('agent-op-loco-status');
    const st = String(op.status || 'idle');
    setChip(statusChip, st, st === 'completed' ? 'ok' : st === 'executing' ? 'blue' : st === 'stopped' || st === 'error' ? 'danger' : '');
    const set = (id, v) => { const el = $(id); if (el) el.textContent = v; };
    set('agent-loco-prim', String(op.primitive || '—'));
    set('agent-loco-api', String(op.api || 'POST /v1/skills/locomotion'));
    const r = op.requested || {};
    set(
      'agent-loco-vel',
      `vx=${r.vx_m_s ?? 0} · vy=${r.vy_m_s ?? 0} · wz=${r.wz_rad_s ?? 0} · ttl=${r.ttl_ms ?? 300}ms`
    );
    set('agent-loco-elapsed', op.elapsed_s != null ? `${op.elapsed_s}s` : st);
  }

  function currentInteractionMode() {
    return agentState?.interaction_mode || agentConfig?.interaction_mode || 'classic';
  }

  function renderDuplexTelemetry(ds, policy) {
    const strip = $('agent-duplex-telemetry-strip');
    const mode = currentInteractionMode();
    const isDuplex = mode === 'video_duplex' || agentState?.active_route === 'video_duplex';
    if (strip) strip.hidden = !isDuplex;

    // Toggle quick controls and send button label
    const profWrap = $('agent-chat-duplex-profile-wrap');
    const watchWrap = $('agent-chat-duplex-watch-wrap');
    if (profWrap) profWrap.hidden = !isDuplex;
    if (watchWrap) watchWrap.hidden = !isDuplex;

    const sendBtn = $('agent-send-btn');
    const inp = $('agent-chat-input');
    const duplexActive = agentState?.active_route === 'video_duplex' || ds?.ws_state === 'connected';
    if (sendBtn) {
      sendBtn.textContent = (isDuplex && duplexActive) ? '⚡ 实时纠偏 (Steer)' : (isDuplex ? '启动双工任务' : '发送');
    }
    if (inp) {
      inp.placeholder = (isDuplex && duplexActive)
        ? '任务执行中：输入即时文字纠偏（~20ms 抢占重规划），回车发送…'
        : (isDuplex ? '输入具身操作目标，启动 4×4090 实时双工会话…' : '输入对话或操作指令，回车发送…');
    }

    const classicBtn = $('agent-route-classic-btn');
    const duplexBtn = $('agent-route-duplex-btn');
    if (classicBtn) classicBtn.classList.toggle('is-active', mode !== 'video_duplex');
    if (duplexBtn) duplexBtn.classList.toggle('is-active', mode === 'video_duplex');

    if (!ds) return;
    const wsState = String(ds.ws_state || 'idle').toUpperCase();
    const wsCls = wsState === 'CONNECTED' ? 'ok' : (wsState === 'ERROR' ? 'danger' : (wsState === 'CONNECTING' || wsState === 'RECONNECTING' ? 'warn' : ''));
    setChip(
      $('agent-duplex-ws-chip'),
      `Duplex WS: ${wsState}${ds.last_error && wsState === 'ERROR' ? ` (${String(ds.last_error).slice(0, 36)})` : ''}`,
      wsCls
    );

    const layoutLabel = (ds.frame_layout || policy?.frame_layout) === 'separate_3cam' ? '3路独立帧' : 'T型3图';
    const prof = ds.resolution_profile || policy?.resolution_profile || 'default';
    const resStr = prof === 'cruise' ? '384×288' : (prof === 'roi_hd' ? '640×480' : '512×384');
    const fps = typeof ds.current_fps === 'number' ? ds.current_fps.toFixed(1) : '0.0';
    const headTag = ds.head_camera === 'rgbd_rgb' ? 'HEAD-D' : 'HEAD-F';
    setChip(
      $('agent-duplex-stream-chip'),
      `3图流: ${layoutLabel}(${headTag}) · ${resStr} · ${fps}Hz`,
      'blue'
    );

    const m = ds.last_metrics || {};
    const cacheTxt = typeof m.cache_hit_pct === 'number' ? `${m.cache_hit_pct.toFixed(1)}%` : '—';
    const ttftTxt = typeof m.ttft_ms === 'number' ? `${Math.round(m.ttft_ms)}ms` : '—';
    const warmTxt = typeof m.warm_ms === 'number' ? `${Math.round(m.warm_ms)}ms` : '—';
    setChip(
      $('agent-duplex-metrics-chip'),
      `Epoch #${ds.epoch_id ?? 0} (${ds.epoch_frames_sent ?? 0}/${ds.epoch_frame_watermark ?? 50}帧) · Cache ${cacheTxt} · Warm ${warmTxt} · TTFT ${ttftTxt}`,
      typeof m.cache_hit_pct === 'number' && m.cache_hit_pct >= 70 ? 'ok' : ''
    );

    const watchOn = ds.watch_while_acting ?? policy?.watch_while_acting ?? true;
    const alertMsg = ds.last_watch_alert?.message || ds.last_watch_alert?.name || '';
    setChip(
      $('agent-duplex-watch-chip'),
      alertMsg ? `Watch 预警: ${String(alertMsg).slice(0, 28)}` : `Watch 巡检: ${watchOn ? 'ON' : 'OFF'}`,
      alertMsg ? 'warn' : (watchOn ? 'ok' : '')
    );
  }

  function populateModelSelectors(models, defaultModelId, defaultThinking, interactionMode, defaultDuplexModelId) {
    const mode = interactionMode || currentInteractionMode();
    const isDuplex = mode === 'video_duplex';
    const chatModelSel = $('agent-chat-model');
    const cfgDefModelSel = $('agent-cfg-default-model');
    const cfgDefDuplexSel = $('agent-cfg-default-duplex-model');
    const prevChat = chatModelSel?.value;

    const allModels = models || [];
    const classicModels = allModels.filter((m) => m.provider !== 'video_duplex');
    const duplexModels = allModels.filter((m) => m.provider === 'video_duplex');
    const chatList = isDuplex ? duplexModels : classicModels;
    const activeDefaultId = isDuplex ? defaultDuplexModelId : defaultModelId;

    const fillSel = (sel, list, emptyText) => {
      if (!sel) return;
      sel.replaceChildren();
      if (!list.length) {
        const opt = d.createElement('option');
        opt.value = '';
        opt.textContent = emptyText;
        sel.append(opt);
        return;
      }
      for (const m of list) {
        const opt = d.createElement('option');
        opt.value = m.id;
        const keyBadge = m.has_api_key ? '' : ' [未设Token/Key]';
        opt.textContent = `${m.name} (${m.model})${keyBadge}`;
        sel.append(opt);
      }
    };

    fillSel(
      chatModelSel,
      chatList,
      isDuplex
        ? '（尚未配置 4×4090 双工模型，请前往「Agent 配置」添加）'
        : '（尚未配置传统模型，请前往「Agent 配置」）'
    );
    fillSel(cfgDefModelSel, classicModels, '（尚未配置传统模型）');
    fillSel(cfgDefDuplexSel, duplexModels, '（尚未配置双工模型）');

    if (chatModelSel && chatList.length) {
      if (prevChat && chatList.some((m) => m.id === prevChat)) {
        chatModelSel.value = prevChat;
      } else if (activeDefaultId && chatList.some((m) => m.id === activeDefaultId)) {
        chatModelSel.value = activeDefaultId;
      }
    }
    if (cfgDefModelSel && defaultModelId && classicModels.some((m) => m.id === defaultModelId)) {
      cfgDefModelSel.value = defaultModelId;
    }
    if (cfgDefDuplexSel && defaultDuplexModelId && duplexModels.some((m) => m.id === defaultDuplexModelId)) {
      cfgDefDuplexSel.value = defaultDuplexModelId;
    }

    const chatThink = $('agent-chat-thinking');
    if (chatThink && !chatThink.dataset.userChanged) {
      const selectedModel = chatList.find((m) => m.id === chatModelSel?.value);
      chatThink.value = isDuplex
        ? (agentConfig?.duplex_policy?.default_reasoning_effort || selectedModel?.default_thinking_level || 'off')
        : (selectedModel?.default_thinking_level || defaultThinking || 'low');
    }
  }

  function renderTurnStatus(ts) {
    if (ts) turnStatus = ts;
    const bar = $('agent-turn-status-bar');
    const txt = $('agent-turn-text');
    const meta = $('agent-turn-meta');
    if (!bar || !txt || !meta) return;
    const s = turnStatus || { phase: 'idle', step: 0, max_steps: 100 };
    const maxS = s.max_steps || 100;
    const step = s.step || 0;
    const active = s.phase === 'thinking' || s.phase === 'executing_tool';
    const elapsedMs = active && s.started_ms
      ? Math.max(0, Date.now() - s.started_ms)
      : (typeof s.duration_ms === 'number' ? s.duration_ms : null);
    const durStr = elapsedMs != null ? `${(elapsedMs / 1000).toFixed(1)}s` : '';

    let cls = 'is-idle';
    let label = '空闲 · 等待输入';
    if (s.phase === 'thinking') {
      cls = 'is-running';
      label = `模型思考中… (${s.model_id || 'LLM'})`;
    } else if (s.phase === 'executing_tool') {
      cls = 'is-running';
      label = `工具执行中… (${s.current_tool || 'tool'})`;
    } else if (s.phase === 'finished') {
      if (s.reason === 'max_steps_reached') {
        cls = 'is-warn';
        label = `⚠ 已达最大步数上限并自动停止`;
      } else {
        cls = 'is-done';
        label = s.summary ? `✓ ${s.summary}` : '✓ 本轮已完成';
      }
    } else if (s.phase === 'interrupted') {
      cls = 'is-error';
      label = `■ 任务已中断 (${s.reason || 'stopped'})`;
    } else if (s.phase === 'error') {
      cls = 'is-error';
      label = `✗ 异常结束 (${s.reason || 'error'})`;
    }

    bar.className = 'agent-turn-bar ' + cls;
    txt.textContent = label;
    meta.textContent = `${step} / ${maxS} 步${durStr ? ` · ${durStr}` : ''}`;
  }

  function renderAgentState(st) {
    agentState = st;
    if (st.turn_status) renderTurnStatus(st.turn_status);
    setChip($('agent-conn-chip'), st.connected ? 'Agent: CONNECTED' : 'Agent: OFFLINE', st.connected ? 'ok' : 'danger');
    setChip($('agent-asr-chip'), st.asr_ready ? 'ASR: READY' : 'ASR: OFF', st.asr_ready ? 'ok' : 'warn');
    setChip($('agent-queue-chip'), `Task Queue: ${st.task_queue_len ?? 0} 排队`, (st.task_queue_len ?? 0) > 0 ? 'blue' : '');
    setChip(
      $('agent-mode-chip'),
      st.action_only_mode ? '意图自主决策 · 工具精简文本' : '意图自主决策 · 完整文本',
      st.action_only_mode ? 'ok' : 'blue'
    );

    const activeChip = $('agent-active-task-chip');
    if (activeChip) {
      activeChip.textContent = st.active_task
        ? `active_task: ${st.active_task.task_id} · ${String(st.active_task.goal || '').slice(0, 20)}`
        : 'active_task: 空闲';
    }

    // Downward-only Dry-Run lock: never allow UI to pretend writable when backend is read-only
    const dryChk = $('agent-dryrun-toggle');
    const dryTxt = $('agent-dryrun-text');
    if (dryChk && dryTxt) {
      if (st.backend_read_only) {
        dryChk.checked = true;
        dryChk.disabled = true;
        dryTxt.textContent = 'Dry-Run 锁定（后端只读）';
      } else {
        dryChk.disabled = false;
        if (!dryChk.dataset.userTouched) dryChk.checked = Boolean(st.dry_run_default);
        dryTxt.textContent = dryChk.checked ? 'Dry-Run 演练开启（不写硬件）' : '真机可执行（跟随后端权限）';
      }
    }

    for (const id of ['x2-neutral-stand-btn', 'agent-neutral-stand-btn']) {
      const b = $(id);
      if (b && !neutralStandBusy) {
        b.disabled = Boolean(st.backend_read_only);
        b.title = st.backend_read_only ? '后端处于只读模式，不可执行硬件复位' : '打断当前任务 → 收回双臂与头部 → 切换至 STAND_DEFAULT';
      }
    }

    populateModelSelectors(
      st.models || [],
      st.default_model_id,
      st.default_thinking_level,
      st.interaction_mode,
      st.default_duplex_model_id
    );
    renderDuplexTelemetry(st.duplex_status, st.duplex_policy);
    renderSkillsTable(st.loaded_skills || []);
  }

  function renderSkillsTable(skills) {
    const tbody = $('agent-cfg-skills-body');
    if (!tbody) return;
    tbody.replaceChildren();
    if (!skills.length) {
      const tr = d.createElement('tr');
      tr.innerHTML = '<td colspan="4">未扫描到 SKILL.md</td>';
      tbody.append(tr);
      return;
    }
    for (const s of skills) {
      const tr = d.createElement('tr');
      const statusHtml = s.active
        ? '<span class="agent-chip ok">已激活</span>'
        : `<span class="agent-chip warn">缺少能力: ${escHtml((s.unmet_capabilities || []).join(', '))}</span>`;
      tr.innerHTML =
        `<td><code>${escHtml(s.name)}</code></td>` +
        `<td>${statusHtml}</td>` +
        `<td>${escHtml((s.tools || []).join(', ') || '—')}</td>` +
        `<td>${escHtml(s.description || '')}</td>`;
      tbody.append(tr);
    }
  }

  function renderConfigPage(cfg) {
    agentConfig = cfg;
    populateModelSelectors(
      cfg.models || [],
      cfg.default_model_id,
      cfg.default_thinking_level,
      cfg.interaction_mode,
      cfg.default_duplex_model_id
    );

    const tbody = $('agent-cfg-models-body');
    if (tbody) {
      tbody.replaceChildren();
      const models = cfg.models || [];
      if (!models.length) {
        const tr = d.createElement('tr');
        tr.innerHTML = '<td colspan="6">暂无模型配置，请在右侧表单添加模型。</td>';
        tbody.append(tr);
      }
      for (const m of models) {
        const isDuplex = m.provider === 'video_duplex';
        const isDef = isDuplex
          ? (m.id === cfg.default_duplex_model_id)
          : (m.id === cfg.default_model_id);
        const tr = d.createElement('tr');
        const keyInfo = m.has_api_key
          ? m.api_key_source === 'config'
            ? `<span class="agent-chip ok">${escHtml(m.api_key_masked || '已存')}</span>`
            : `<span class="agent-chip blue">ENV:${escHtml(m.api_key_env || '')}</span>`
          : '<span class="agent-chip warn">未配置 Key</span>';
        const providerCell = m.provider === 'amazon_bedrock'
          ? `<code>amazon_bedrock</code>${m.aws_region ? `<br><small style="color:#7e9bb5">${escHtml(m.aws_region)}</small>` : ''}`
          : isDuplex
            ? `<span class="agent-chip blue">Video-Duplex WS</span>`
            : `<code>${escHtml(m.provider)}</code>`;
        tr.innerHTML =
          `<td><code>${escHtml(m.id)}</code>${isDef ? `<span class="agent-chip ok" style="margin-left:4px;">${isDuplex ? '默认双工' : '默认'}</span>` : ''}</td>` +
          `<td>${escHtml(m.name)}<br><small style="color:#7e9bb5">${escHtml(m.model)}</small></td>` +
          `<td>${providerCell}</td>` +
          `<td><code>${escHtml(m.default_thinking_level || 'low')}</code></td>` +
          `<td>${keyInfo}</td>` +
          `<td class="agent-model-actions">` +
          `<button type="button" class="secondary" data-act="edit" data-id="${escHtml(m.id)}">编辑</button>` +
          `<button type="button" class="secondary" data-act="default" data-id="${escHtml(m.id)}">设为默认</button>` +
          `<button type="button" class="secondary" data-act="test" data-id="${escHtml(m.id)}">测连通</button>` +
          `<button type="button" class="secondary" data-act="delete" data-id="${escHtml(m.id)}">删除</button>` +
          `</td>`;
        tbody.append(tr);
      }
    }

    const setVal = (id, v) => { const el = $(id); if (el != null && v != null) el.value = String(v); };
    const setChk = (id, v) => { const el = $(id); if (el) el.checked = Boolean(v); };
    setChk('agent-cfg-action-only', cfg.action_only_mode);
    setChk('agent-cfg-dryrun-default', cfg.dry_run_default);
    setVal('agent-cfg-interaction-mode', cfg.interaction_mode || 'classic');
    setVal('agent-cfg-default-thinking', cfg.default_thinking_level || 'low');
    setVal('agent-cfg-judger-mode', cfg.judger_mode || 'fast_rule');
    setVal('agent-cfg-max-steps', String(cfg.max_steps_per_turn ?? 100));
    setVal('agent-cfg-max-tool-fails', String(cfg.max_consecutive_tool_fails ?? 8));
    const vc = cfg.vision_context || {};
    setChk('agent-cfg-vision-enabled', vc.enabled !== false);
    setChk('agent-cfg-vision-wrist', vc.include_active_wrist !== false);
    setChk('agent-cfg-vision-grid', vc.coord_grid_overlay !== false);
    setVal('agent-cfg-vision-window', String(vc.history_window_frames ?? 2));
    setVal('agent-cfg-vision-maxw', String(vc.max_width ?? 640));
    setVal('agent-cfg-vision-cameras', (vc.cameras || ['front_center', 'stereo_left', 'stereo_right']).join(', '));
    const dp = cfg.duplex_policy || {};
    setVal('agent-cfg-duplex-layout', dp.frame_layout || 't_mosaic_3cam');
    setVal('agent-cfg-duplex-profile', dp.resolution_profile || 'default');
    setVal('agent-cfg-duplex-idle-fps', String(dp.idle_fps ?? 1.0));
    setVal('agent-cfg-duplex-loco-fps', String(dp.locomotion_fps ?? 2.5));
    setVal('agent-cfg-duplex-manip-fps', String(dp.manipulation_fps ?? 1.5));
    setVal('agent-cfg-duplex-settle-ms', String(dp.settle_delay_ms ?? 100));
    setVal('agent-cfg-duplex-backoff', String(dp.epoch_backoff_frames ?? 32));
    setVal('agent-cfg-duplex-effort', dp.default_reasoning_effort || 'off');
    setChk('agent-cfg-duplex-watch', dp.watch_while_acting !== false);
    setVal('agent-chat-duplex-profile', dp.resolution_profile || 'default');
    setChk('agent-chat-duplex-watch', dp.watch_while_acting !== false);
    setVal('agent-cfg-system-prompt', cfg.system_prompt || '');
    setVal('agent-cfg-safety-keywords', (cfg.safety_keywords || []).join(', '));
    renderDuplexTelemetry(agentState?.duplex_status, dp);
  }

  function bedrockBaseUrlForRegion(region) {
    const r = String(region || '').trim();
    return r ? `https://bedrock-runtime.${r}.amazonaws.com/openai/v1` : '';
  }

  function inferBedrockRegionFromUrl(url) {
    const m = String(url || '').trim().match(/^https?:\/\/bedrock-(?:runtime|mantle)\.([a-z0-9-]+)\./i);
    return m ? m[1].toLowerCase() : '';
  }

  function isDefaultOrAutoBaseUrl(url) {
    const u = String(url || '').trim();
    if (!u) return true;
    return u === 'https://api.openai.com/v1'
      || u === 'https://generativelanguage.googleapis.com/v1beta'
      || /^https:\/\/bedrock-runtime\.[a-z0-9-]+\.amazonaws\.com\/openai\/v1$/i.test(u);
  }

  function syncProviderFormUI(autoFillBaseUrl = false, defaultEmptyRegion = false) {
    const provider = $('agent-m-provider')?.value || 'openai_compat';
    const regionWrap = $('agent-m-aws-region-wrap');
    const duplexWrap = $('agent-m-duplex-wrap');
    const regionInput = $('agent-m-aws-region');
    const baseInput = $('agent-m-base-url');
    const baseLabel = $('agent-m-base-url-label');
    const modelInput = $('agent-m-model');
    const keyInput = $('agent-m-api-key');
    const envInput = $('agent-m-api-key-env');
    const isBedrock = provider === 'amazon_bedrock';
    const isDuplex = provider === 'video_duplex';

    if (regionWrap) regionWrap.hidden = !isBedrock;
    if (duplexWrap) duplexWrap.hidden = !isDuplex;

    if (isDuplex) {
      if (autoFillBaseUrl && baseInput && isDefaultOrAutoBaseUrl(baseInput.value)) {
        baseInput.value = 'ws://192.168.3.239:31234/v1/video-agent/session';
      }
      if (autoFillBaseUrl && modelInput && !modelInput.value.trim()) {
        modelInput.value = 'Qwen/Qwen4-35B-A3B-FP8';
      }
      if (baseLabel) {
        baseLabel.innerHTML = '双工 WebSocket 地址（局域网 <code>ws://192.168.3.239:31234/v1/video-agent/session</code> 或公网映射地址）';
      }
      if (baseInput) baseInput.placeholder = 'ws://192.168.3.239:31234/v1/video-agent/session';
      if (modelInput) modelInput.placeholder = 'Qwen/Qwen4-35B-A3B-FP8';
      if (keyInput) keyInput.placeholder = 'Gateway Bearer Token（0600 落盘，不回显）';
      if (envInput) envInput.placeholder = '留空默认读 GATEWAY_BEARER_TOKEN';
    } else if (isBedrock) {
      if (defaultEmptyRegion && regionInput && !regionInput.value.trim()) {
        regionInput.value = inferBedrockRegionFromUrl(baseInput?.value) || 'us-east-1';
      }
      const region = regionInput?.value.trim() || '';
      if (autoFillBaseUrl && baseInput && region && isDefaultOrAutoBaseUrl(baseInput.value)) {
        baseInput.value = bedrockBaseUrlForRegion(region);
      }
      if (baseLabel) {
        baseLabel.innerHTML = 'API Base URL（默认按 AWS 区域生成 <code>https://bedrock-runtime.&lt;region&gt;.amazonaws.com/openai/v1</code>，也可改填 Mantle 端点 <code>https://bedrock-mantle.&lt;region&gt;.api.aws/v1</code>）';
      }
      if (baseInput) baseInput.placeholder = 'https://bedrock-runtime.us-east-1.amazonaws.com/openai/v1';
      if (modelInput) modelInput.placeholder = '如 openai.gpt-oss-120b-1:0 / us.anthropic.claude-sonnet-4-20250514-v1:0';
      if (keyInput) keyInput.placeholder = 'Amazon Bedrock API Key (Bearer Token)';
      if (envInput) envInput.placeholder = '默认可留空自动读 AWS_BEARER_TOKEN_BEDROCK';
    } else if (provider === 'gemini_native') {
      if (autoFillBaseUrl && baseInput && isDefaultOrAutoBaseUrl(baseInput.value)) {
        baseInput.value = 'https://generativelanguage.googleapis.com/v1beta';
      }
      if (baseLabel) {
        baseLabel.innerHTML = 'API Base URL（Google Gemini 原生填 <code>https://generativelanguage.googleapis.com/v1beta</code>）';
      }
      if (baseInput) baseInput.placeholder = 'https://generativelanguage.googleapis.com/v1beta';
      if (modelInput) modelInput.placeholder = '如 gemini-2.5-flash / gemini-2.5-pro';
      if (keyInput) keyInput.placeholder = 'AIza...';
      if (envInput) envInput.placeholder = '如 GEMINI_API_KEY';
    } else {
      if (autoFillBaseUrl && baseInput && /^https:\/\/bedrock-runtime\.[a-z0-9-]+\.amazonaws\.com\/openai\/v1$/i.test(baseInput.value.trim())) {
        baseInput.value = 'https://api.openai.com/v1';
      }
      if (baseLabel) {
        baseLabel.innerHTML = 'API Base URL（百炼 OpenAI 兼容填 <code>https://dashscope.aliyuncs.com/compatible-mode/v1</code>，切勿填控制台网页地址）';
      }
      if (baseInput) baseInput.placeholder = 'https://dashscope.aliyuncs.com/compatible-mode/v1';
      if (modelInput) modelInput.placeholder = '如 gemini-2.5-flash / gpt-4o-mini / qwen-plus';
      if (keyInput) keyInput.placeholder = 'sk-... / AIza...';
      if (envInput) envInput.placeholder = '如 GEMINI_API_KEY / OPENAI_API_KEY';
    }
  }

  function fillModelEditor(m) {
    const setVal = (id, v) => { const el = $(id); if (el) el.value = v ?? ''; };
    setVal('agent-m-id', m.id);
    setVal('agent-m-name', m.name);
    setVal('agent-m-provider', m.provider || 'openai_compat');
    setVal('agent-m-aws-region', m.aws_region || inferBedrockRegionFromUrl(m.base_url) || '');
    setVal('agent-m-base-url', m.base_url);
    setVal('agent-m-model', m.model);
    setVal('agent-m-api-key', '');
    setVal('agent-m-api-key-env', m.api_key_env || '');
    setVal('agent-m-thinking', m.default_thinking_level || 'low');
    setVal('agent-m-max-tokens', String(m.max_output_tokens ?? 512));
    setVal('agent-m-temp', String(m.temperature ?? 0.1));
    const vis = $('agent-m-vision');
    if (vis) vis.checked = m.supports_vision !== false;
    const ep = m.duplex_endpoint || {};
    setVal('agent-m-duplex-robot-id', ep.robot_id || 'x2-01');
    setVal('agent-m-duplex-healthz', ep.healthz_url || '');
    const evictEl = $('agent-m-duplex-evict');
    if (evictEl) evictEl.checked = ep.evict_previous !== false;
    syncProviderFormUI(false);
    const msg = $('agent-cfg-status');
    if (msg) msg.textContent = m.id ? `正在编辑模型 ${m.id}（API Key 留空将保留已保存密钥）` : '正在新建模型配置';
  }

  async function refreshAgent() {
    try {
      const [st, cfg] = await Promise.all([
        agentFetch('/v1/agent/state'),
        agentFetch('/v1/agent/config'),
      ]);
      renderAgentState(st);
      renderConfigPage(cfg);
    } catch (e) {
      setChip($('agent-conn-chip'), `Agent: OFFLINE (${e.message})`, 'danger');
    }
  }

  function connectEvents() {
    if (typeof root.EventSource !== 'function') return;
    if (es) { es.close(); es = null; }
    es = new root.EventSource('/v1/agent/events');
    es.onopen = () => {
      setChip($('agent-conn-chip'), 'Agent: CONNECTED', 'ok');
    };
    es.onerror = () => {
      setChip($('agent-conn-chip'), 'Agent: RECONNECTING', 'warn');
    };

    const on = (name, fn) => es.addEventListener(name, (ev) => {
      try { fn(JSON.parse(ev.data)); } catch (_) {}
    });

    on('judger_decision', (data) => {
      const cls = data.decision === 'preempt_interrupt' ? 'danger' : data.queued ? 'warn' : 'ok';
      const src = data.source === 'listener.asr' ? '🎙 语音 ASR' : data.source === 'console.interrupt' ? '■ 控制台打断' : '⌨ 文本输入';
      appendChatCard(
        'user',
        [
          { text: src, cls: 'blue' },
          { text: `Judger → ${data.label || data.decision}`, cls },
        ],
        data.text || data.reason || ''
      );
      void refreshAgentStateOnly();
    });

    on('llm_step', (data) => {
      const tools = Array.isArray(data.tool_calls) && data.tool_calls.length
        ? data.tool_calls.join(', ')
        : '（无动作调用）';
      const bodyTxt = data.text
        ? `${data.text}\n[已派发工具: ${tools}]`
        : `已派发工具: ${tools}`;
      const chips = [
        { text: `${data.model_id || data.model} · ${data.latency_ms ?? 0}ms`, cls: 'ok' },
        { text: `CoT: ${data.thinking_level || 'low'}`, cls: 'blue' },
        { text: '动作工具调用', cls: 'ok' },
      ];
      if (Array.isArray(data.vision_frames) && data.vision_frames.length) {
        chips.push({ text: `👁 ${data.vision_frames.join('+')}`, cls: 'blue' });
      }
      appendChatCard(
        'agent',
        chips,
        bodyTxt,
        data.reasoning_preview || ''
      );
    });

    on('agent_reply', (data) => {
      if (data.kind === 'interrupted') {
        appendChatCard('error', [{ text: 'L0 中断确认', cls: 'danger' }], `已触发安全停止：${data.reason || 'interrupt'}`);
      } else if (data.text) {
        const chips = [
          { text: `${data.model_id || data.model || 'Agent'}${data.latency_ms != null ? ` · ${data.latency_ms}ms` : ''}`, cls: 'ok' },
          { text: '普通对话回复', cls: 'blue' },
        ];
        if (data.thinking_level) chips.push({ text: `CoT: ${data.thinking_level}` });
        if (Array.isArray(data.vision_frames) && data.vision_frames.length) {
          chips.push({ text: `👁 ${data.vision_frames.join('+')}`, cls: 'blue' });
        }
        appendChatCard('agent', chips, data.text, data.reasoning_preview || '');
      }
    });

    on('agent_error', (data) => {
      appendChatCard('error', [{ text: 'Agent 错误', cls: 'danger' }], String(data.error || 'unknown_error'));
      void refreshAgentStateOnly();
    });

    on('tool_call_start', (data) => upsertToolCard(data, false));
    on('tool_call_result', (data) => upsertToolCard(data, true));
    on('localization_anchor', (data) => {
      hudState.anchor = { ...(hudState.anchor || {}), ...data };
      if (data.tool === 'x2_wrist_measure_gap') {
        hudState.wristMeasure = { ...(hudState.wristMeasure || {}), ...data, ok: true };
      }
      renderAllHudOverlays();
      updateTcpTargetDeltaPanel();
    });
    on('manipulation_op', (data) => updateManipulationPanel(data));
    on('locomotion_op', (data) => updateLocomotionPanel(data));
    on('turn_status', (ts) => renderTurnStatus(ts));
    on('task_finished', (data) => {
      const out = data?.outcome || {};
      const isMax = out.status === 'max_steps_reached' || out.reason === 'reached_max_steps_auto_finish';
      const steps = out.steps != null ? `${out.steps} 步` : '';
      const dur = typeof out.duration_ms === 'number' ? `${(out.duration_ms / 1000).toFixed(1)}s` : '';
      const meta = [steps, dur].filter(Boolean).join(' · ');
      const kind = out.kind === 'chat' ? '本轮对话已结束' : isMax ? '达到最大步数上限，任务已停止' : '任务已结束';
      const summary = out.summary && out.summary !== kind ? `：${out.summary}` : '';
      appendChatCard(
        isMax ? 'warn-banner' : 'done-banner',
        [
          { text: isMax ? '⚠ 步数上限停止' : '✓ 已结束', cls: isMax ? 'warn' : 'ok' },
          ...(meta ? [{ text: meta, cls: 'blue' }] : []),
        ],
        `${kind}${summary}`
      );
      void refreshAgentStateOnly();
    });
    on('config_updated', (cfg) => renderConfigPage(cfg));
    on('mode_changed', (data) => {
      if (agentState) agentState.interaction_mode = data.interaction_mode;
      if (agentConfig) agentConfig.interaction_mode = data.interaction_mode;
      appendChatCard(
        'system',
        [{ text: '运行模式切换', cls: 'blue' }],
        `已切换至 ${data.interaction_mode === 'video_duplex' ? '⚡ 实时双工模式 (Video-Duplex)' : '传统回合模式 (Classic)'}`
      );
      void refreshAgent();
    });
    on('duplex_status', (ds) => {
      if (agentState) agentState.duplex_status = ds;
      renderDuplexTelemetry(ds, agentState?.duplex_policy || agentConfig?.duplex_policy);
    });
    on('duplex_metrics', (data) => {
      if (agentState?.duplex_status && data?.metrics) {
        agentState.duplex_status.last_metrics = data.metrics;
        renderDuplexTelemetry(agentState.duplex_status, agentState?.duplex_policy);
      }
    });
    on('watch_alert', (data) => {
      appendChatCard(
        'warn-banner',
        [{ text: `⚠ Watch 巡检 (${data.action || 'advisory'})`, cls: 'warn' }],
        `${data.name ? `[${data.name}] ` : ''}${data.message || '检测到过程风险'}`
      );
    });
    on('epoch_rolled', (data) => {
      appendChatCard(
        'system',
        [{ text: `Epoch ${data.old_epoch_id} → ${data.new_epoch_id}`, cls: 'blue' }],
        `双工上下文自动摘要压缩（清理 ${data.cleaned_frames ?? 0} 帧）：${data.summary || ''}`
      );
    });
    on('duplex_error', (data) => {
      appendChatCard(
        'error',
        [{ text: `双工错误 ${data.code || ''}`, cls: data.recoverable ? 'warn' : 'danger' }],
        String(data.message || 'duplex_error')
      );
    });
    on('agent_log', (entry) => {
      if ($('agent-log-autorefresh')?.checked !== false) {
        ingestLogEntries([entry], null, null);
      }
    });
    on('session_reset', () => {
      const cf = $('agent-chat-feed');
      if (cf) cf.innerHTML = '<div class="agent-empty">会话已清空（长期记忆与 SLAM 状态保持不变）。</div>';
      const tf = $('agent-tool-feed');
      if (tf) tf.innerHTML = '<div class="agent-empty">等待 Agent 工具调用…</div>';
      toolSeq = 0;
      const c = $('agent-tool-count');
      if (c) c.textContent = '0 Calls';
      void refreshAgentStateOnly();
    });
  }

  function formatLogTime(tsMs) {
    if (!tsMs) return '—';
    const dt = new Date(tsMs);
    const pad = (n, w = 2) => String(n).padStart(w, '0');
    return `${pad(dt.getHours())}:${pad(dt.getMinutes())}:${pad(dt.getSeconds())}.${pad(dt.getMilliseconds(), 3)}`;
  }

  function renderLogsTable() {
    const tbody = $('agent-log-tbody');
    if (!tbody) return;
    const lvlFilter = $('agent-log-level')?.value || 'all';
    const catFilter = $('agent-log-category')?.value || 'all';
    const q = ($('agent-log-search')?.value || '').trim().toLowerCase();

    const visible = logEntries.filter((e) => {
      if (e.seq <= logViewClearedBeforeSeq) return false;
      if (lvlFilter !== 'all' && e.level !== lvlFilter) return false;
      if (catFilter !== 'all' && e.category !== catFilter) return false;
      if (q) {
        const hay = `${e.event} ${e.task_id || ''} ${e.message || ''} ${JSON.stringify(e.detail || {})}`.toLowerCase();
        if (!hay.includes(q)) return false;
      }
      return true;
    });
    // Reverse chronological order: newest log entry at the top
    visible.sort((a, b) => b.seq - a.seq);

    const errCount = logEntries.filter((e) => e.seq > logViewClearedBeforeSeq && e.level === 'ERROR').length;
    const badge = $('agent-log-err-badge');
    if (badge) {
      badge.textContent = String(errCount);
      badge.classList.toggle('has-faults', errCount > 0);
    }
    const statsChip = $('agent-log-stats-chip');
    if (statsChip) {
      statsChip.textContent = `${visible.length} / ${logEntries.length} 条 · ${errCount} 错误 · seq #${logLatestSeq}`;
    }

    tbody.replaceChildren();
    if (!visible.length) {
      const tr = d.createElement('tr');
      tr.innerHTML = '<td colspan="6" class="agent-empty">暂无匹配的 Agent 日志记录</td>';
      tbody.append(tr);
      return;
    }

    for (const e of visible) {
      const tr = d.createElement('tr');
      const lvl = String(e.level || 'INFO').toUpperCase();
      if (lvl === 'ERROR') tr.className = 'lvl-error';
      else if (lvl === 'WARN') tr.className = 'lvl-warn';

      const lvlCls = lvl === 'ERROR' ? 'danger' : lvl === 'WARN' ? 'warn' : 'ok';
      const detailJson = e.detail && Object.keys(e.detail).length ? JSON.stringify(e.detail, null, 2) : '';
      const evLabel = e.task_id ? `${e.event}<br><small style="color:#7ea0bc">${escHtml(e.task_id)}</small>` : escHtml(e.event);

      tr.innerHTML =
        `<td>#${e.seq}</td>` +
        `<td>${formatLogTime(e.ts_ms)}</td>` +
        `<td><span class="agent-chip ${lvlCls}">${escHtml(lvl)}</span></td>` +
        `<td><span class="agent-chip blue">${escHtml(e.category || 'sys')}</span></td>` +
        `<td>${evLabel}</td>` +
        `<td><div class="agent-log-msg">${escHtml(e.message || '')}</div>` +
        (detailJson ? `<details class="agent-log-detail"><summary>详情 JSON</summary><pre>${escHtml(detailJson)}</pre></details>` : '') +
        `</td>`;
      tbody.append(tr);
    }

    if ($('agent-log-autoscroll')?.checked) {
      const sc = $('agent-log-scroll');
      if (sc) sc.scrollTop = 0;
    }
  }

  function ingestLogEntries(entries, latestSeq, logFile) {
    if (logFile) {
      const fp = $('agent-log-filepath');
      if (fp) fp.textContent = `磁盘日志：${logFile}`;
    }
    let added = false;
    for (const e of entries || []) {
      if (!e || typeof e.seq !== 'number') continue;
      if (e.seq > logLatestSeq) logLatestSeq = e.seq;
      if (!logEntries.some((x) => x.seq === e.seq)) {
        logEntries.push(e);
        added = true;
      }
    }
    if (typeof latestSeq === 'number' && latestSeq > logLatestSeq) {
      logLatestSeq = latestSeq;
    }
    if (added) {
      logEntries.sort((a, b) => a.seq - b.seq);
      if (logEntries.length > MAX_UI_LOGS) {
        logEntries = logEntries.slice(logEntries.length - MAX_UI_LOGS);
      }
      renderLogsTable();
    }
  }

  async function pollAgentLogs(fullReload = false) {
    const since = fullReload ? 0 : logLatestSeq;
    try {
      const res = await agentFetch(`/v1/agent/logs?since_seq=${since}&limit=300`);
      if (fullReload) {
        logEntries = [];
        logLatestSeq = 0;
      }
      ingestLogEntries(res.entries || [], res.latest_seq, res.log_file);
      if (!res.entries?.length && fullReload) renderLogsTable();
      const liveChip = $('agent-log-live-chip');
      if (liveChip) {
        const auto = $('agent-log-autorefresh')?.checked !== false;
        setChip(liveChip, auto ? `实时持续刷新中 · #${res.latest_seq ?? logLatestSeq}` : '自动刷新已暂停', auto ? 'ok' : 'warn');
      }
    } catch (e) {
      setChip($('agent-log-live-chip'), `日志拉取失败: ${e.message}`, 'danger');
    }
  }

  function isStopCommandText(text) {
    const t = String(text || '').trim().toLowerCase();
    return ['停下', '停止', '急停', '别动', 'stop', 'halt', 'estop'].some((k) => t === k || t.includes(k));
  }

  function renderCalibrationStatus(st) {
    if (!st || typeof st !== 'object') return;
    calibrationStatus = st;
    const ready = Boolean(st.calibration_ready);
    const paramsSaved = Boolean(st.physical_params_saved);
    const headReady = Boolean(st.head_hand_eye_calibrated);
    const wristReady = Boolean(st.wrist_any_calibrated);

    const topChip = $('agent-cal-status-chip');
    if (ready) {
      setChip(topChip, '标定就绪 (头眼+腕部)', 'ok');
    } else if (calibrationBypassed) {
      setChip(topChip, '标定未完成 (本次已跳过)', 'warn');
    } else {
      setChip(topChip, '⚠ 未完成标定 · 对话前必配', 'danger');
    }

    setChip(
      $('cal-wiz-badge-params'),
      paramsSaved ? '① 物理参数：已保存 ✓' : '① 物理参数：待填写测量值',
      paramsSaved ? 'ok' : 'warn'
    );
    setChip(
      $('cal-wiz-badge-head'),
      headReady ? `② 头部 6-DOF 手眼：已标定 ✓ (${st.head_method || 'ok'})` : '② 头部 6-DOF 手眼：未标定',
      headReady ? 'ok' : 'danger'
    );
    const wSides = [];
    if (st.wrist_calibrated?.right) wSides.push('右');
    if (st.wrist_calibrated?.left) wSides.push('左');
    setChip(
      $('cal-wiz-badge-wrist'),
      wristReady ? `③ 腕部 D405 伺服：已激活 ✓ (${wSides.join('/')}臂)` : '③ 腕部 D405 伺服：未标定',
      wristReady ? 'ok' : 'danger'
    );

    const setIfEmptyOrSync = (id, val) => {
      const el = $(id);
      if (!el || val == null || val === '') return;
      if (d.activeElement !== el) el.value = String(val);
    };
    if (st.tag_size_mm != null) {
      setIfEmptyOrSync('cal-wiz-tag-mm', st.tag_size_mm);
      setIfEmptyOrSync('agent-cal-tag-mm', st.tag_size_mm);
    }
    if (st.tcp_offset_z_mm?.right != null) {
      setIfEmptyOrSync('cal-wiz-tcp-right-mm', st.tcp_offset_z_mm.right);
      setIfEmptyOrSync('agent-cal-tcp-right-mm', st.tcp_offset_z_mm.right);
    }
    if (st.tcp_offset_z_mm?.left != null) {
      setIfEmptyOrSync('cal-wiz-tcp-left-mm', st.tcp_offset_z_mm.left);
      setIfEmptyOrSync('agent-cal-tcp-left-mm', st.tcp_offset_z_mm.left);
    }
    if (st.surface_to_center_mm != null) {
      setIfEmptyOrSync('cal-wiz-surface-mm', st.surface_to_center_mm);
      setIfEmptyOrSync('agent-cal-surface-mm', st.surface_to_center_mm);
    }

    const contBtn = $('cal-wiz-continue-btn');
    if (contBtn) {
      contBtn.disabled = !ready;
      contBtn.textContent = ready
        ? (pendingChatAfterCal ? '✓ 标定已就绪，继续发送暂存指令' : '✓ 标定已就绪，开始对话')
        : '请先完成步骤 1~3 标定（或点击左侧跳过）';
    }
    if (cal3dGuide) cal3dGuide.render();
  }

  // Interactive 3D Measurement Guide (zero-CDN Canvas 3D, synced live with Step 1 inputs)
  let cal3dGuide = null;
  function setupCalibration3DGuide() {
    const canvas = $('cal-3d-canvas');
    if (!canvas) return null;
    const ctx = canvas.getContext('2d');
    if (!ctx) return null;
    const badge = $('cal-3d-badge');
    const noteEl = $('cal-3d-note');
    const tabBtns = Array.from(d.querySelectorAll('.cal-3d-tab[data-cal3d-mode]'));

    const DEFAULTS = {
      tcp: { yaw: -0.55, pitch: 0.28 },
      tag: { yaw: 0.42, pitch: 0.22 },
      bottle: { yaw: -0.68, pitch: 0.34 },
    };
    const st = { mode: 'tcp', armSide: 'right', yaw: -0.55, pitch: 0.28, dragging: false, lx: 0, ly: 0 };

    function readVal(mode) {
      if (mode === 'tcp') {
        const id = st.armSide === 'left' ? 'cal-wiz-tcp-left-mm' : 'cal-wiz-tcp-right-mm';
        const v = Number($(id)?.value || 140);
        return Number.isFinite(v) ? Math.max(80, Math.min(220, v)) : 140;
      }
      if (mode === 'tag') {
        const v = Number($('cal-wiz-tag-mm')?.value || 130);
        return Number.isFinite(v) && v >= 20 ? Math.max(40, Math.min(220, v)) : 130;
      }
      const v = Number($('cal-wiz-surface-mm')?.value ?? 28);
      return Number.isFinite(v) ? Math.max(0, Math.min(60, v)) : 28;
    }

    function projFactory(w, h, scaleMul = 1.0) {
      const cy = Math.cos(st.yaw), sy = Math.sin(st.yaw);
      const cp = Math.cos(st.pitch), sp = Math.sin(st.pitch);
      const fov = Math.min(w, h) * 1.48 * scaleMul;
      const camDist = 520;
      return (x, y, z) => {
        const x1 = x * cy + z * sy;
        const z1 = -x * sy + z * cy;
        const y2 = y * cp - z1 * sp;
        const z2 = y * sp + z1 * cp;
        const d_ = Math.max(80, camDist - z2);
        const s = fov / d_;
        return { sx: w * 0.5 + x1 * s, sy: h * 0.53 - y2 * s, z: z2 };
      };
    }

    function line3(P, a, b, color, width = 2, dash = []) {
      const p1 = P(a[0], a[1], a[2]), p2 = P(b[0], b[1], b[2]);
      ctx.save();
      ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
      ctx.beginPath(); ctx.moveTo(p1.sx, p1.sy); ctx.lineTo(p2.sx, p2.sy); ctx.stroke();
      ctx.restore();
    }
    function poly3(P, pts, fill, stroke, lw = 1.2) {
      const sp = pts.map((q) => P(q[0], q[1], q[2]));
      ctx.save();
      ctx.beginPath();
      sp.forEach((p, i) => (i === 0 ? ctx.moveTo(p.sx, p.sy) : ctx.lineTo(p.sx, p.sy)));
      ctx.closePath();
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.stroke(); }
      ctx.restore();
    }
    function box3(P, cx, cy, cz, sx, sy, sz, fill, stroke) {
      const hx = sx / 2, hy = sy / 2, hz = sz / 2;
      const v = [
        [cx - hx, cy - hy, cz - hz], [cx + hx, cy - hy, cz - hz],
        [cx + hx, cy + hy, cz - hz], [cx - hx, cy + hy, cz - hz],
        [cx - hx, cy - hy, cz + hz], [cx + hx, cy - hy, cz + hz],
        [cx + hx, cy + hy, cz + hz], [cx - hx, cy + hy, cz + hz],
      ];
      const faces = [[0,1,2,3],[4,5,6,7],[0,1,5,4],[2,3,7,6],[1,2,6,5],[0,3,7,4]];
      faces
        .map((f) => {
          const pts = f.map((i) => v[i]);
          const zAvg = pts.reduce((acc, q) => acc + P(q[0], q[1], q[2]).z, 0) / 4;
          return { pts, zAvg };
        })
        .sort((a, b) => a.zAvg - b.zAvg)
        .forEach((f) => poly3(P, f.pts, fill, stroke, 1.1));
    }
    function cylY(P, cx, y0, y1, cz, r, fill, stroke, segs = 18) {
      const top = [], bot = [];
      for (let i = 0; i < segs; i++) {
        const a = (i / segs) * Math.PI * 2;
        top.push([cx + Math.cos(a) * r, y1, cz + Math.sin(a) * r]);
        bot.push([cx + Math.cos(a) * r, y0, cz + Math.sin(a) * r]);
      }
      const quads = [];
      for (let i = 0; i < segs; i++) {
        const j = (i + 1) % segs;
        const pts = [bot[i], bot[j], top[j], top[i]];
        const zAvg = pts.reduce((acc, q) => acc + P(q[0], q[1], q[2]).z, 0) / 4;
        quads.push({ pts, zAvg });
      }
      quads.sort((a, b) => a.zAvg - b.zAvg).forEach((q) => poly3(P, q.pts, fill, stroke, 0.7));
      poly3(P, top, fill, stroke, 1.1);
      poly3(P, bot, fill, stroke, 1.0);
    }
    function dot3(P, pt, r, color, label, offset = [10, -6]) {
      const p = P(pt[0], pt[1], pt[2]);
      ctx.save();
      ctx.fillStyle = color;
      ctx.beginPath(); ctx.arc(p.sx, p.sy, r, 0, Math.PI * 2); ctx.fill();
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.4; ctx.stroke();
      if (label) {
        ctx.font = '600 12px -apple-system, BlinkMacSystemFont, sans-serif';
        const tw = ctx.measureText(label).width;
        const lx = p.sx + offset[0], ly = p.sy + offset[1];
        ctx.fillStyle = 'rgba(6, 13, 24, 0.88)';
        ctx.fillRect(lx - 4, ly - 12, tw + 8, 16);
        ctx.fillStyle = color;
        ctx.fillText(label, lx, ly);
      }
      ctx.restore();
    }
    function arrow2(p1, p2, color, text) {
      const ang = Math.atan2(p2.sy - p1.sy, p2.sx - p1.sx), hl = 7;
      ctx.save();
      ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2.2;
      ctx.beginPath(); ctx.moveTo(p1.sx, p1.sy); ctx.lineTo(p2.sx, p2.sy); ctx.stroke();
      for (const [pt, dir] of [[p2, ang], [p1, ang + Math.PI]]) {
        ctx.beginPath();
        ctx.moveTo(pt.sx, pt.sy);
        ctx.lineTo(pt.sx - hl * Math.cos(dir - 0.42), pt.sy - hl * Math.sin(dir - 0.42));
        ctx.lineTo(pt.sx - hl * Math.cos(dir + 0.42), pt.sy - hl * Math.sin(dir + 0.42));
        ctx.closePath(); ctx.fill();
      }
      if (text) {
        const mx = (p1.sx + p2.sx) / 2, my = (p1.sy + p2.sy) / 2;
        ctx.font = '700 12px ui-monospace, monospace';
        const tw = ctx.measureText(text).width;
        ctx.fillStyle = 'rgba(6, 13, 24, 0.92)';
        ctx.fillRect(mx - tw / 2 - 5, my - 10, tw + 10, 18);
        ctx.strokeStyle = color; ctx.lineWidth = 1;
        ctx.strokeRect(mx - tw / 2 - 5, my - 10, tw + 10, 18);
        ctx.fillStyle = color;
        ctx.fillText(text, mx - tw / 2, my + 3);
      }
      ctx.restore();
    }
    function floorGrid(P, y) {
      for (let g = -140; g <= 140; g += 35) {
        line3(P, [g, y, -140], [g, y, 140], 'rgba(148,163,184,0.12)', 1);
        line3(P, [-140, y, g], [140, y, g], 'rgba(148,163,184,0.12)', 1);
      }
    }

    function render() {
      const parent = canvas.parentElement;
      if (!parent) return;
      const rect = parent.getBoundingClientRect();
      if (rect.width < 20 || rect.height < 20) return;
      const dpr = root.devicePixelRatio || 1;
      const w = Math.floor(rect.width), h = Math.floor(rect.height);
      if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
        canvas.width = w * dpr;
        canvas.height = h * dpr;
      }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.fillStyle = '#060d18';
      ctx.fillRect(0, 0, w, h);

      const val = readVal(st.mode);
      if (st.mode === 'tcp') {
        const P = projFactory(w, h, 1.05);
        const ox = -45, padX = ox + val, tipX = padX + 14;
        floorGrid(P, -72);
        box3(P, ox - 45, 0, 0, 82, 40, 40, '#334155', '#94a3b8');
        box3(P, ox + 12, 0, 0, 32, 46, 46, '#475569', '#94a3b8');
        box3(P, ox + 55, 0, 0, 62, 52, 38, '#475569', '#94a3b8');
        box3(P, ox + 52, 33, 0, 26, 15, 44, '#334155', '#22d3ee');
        const jawBase = ox + 86;
        box3(P, (jawBase + tipX) / 2, 16, 0, Math.max(22, tipX - jawBase), 10, 18, '#475569', '#94a3b8');
        box3(P, (jawBase + tipX) / 2, -16, 0, Math.max(22, tipX - jawBase), 10, 18, '#475569', '#94a3b8');
        box3(P, padX, 9, 0, 24, 5, 16, '#0f172a', '#22d3ee');
        box3(P, padX, -9, 0, 24, 5, 16, '#0f172a', '#22d3ee');
        const urdfTipX = ox + 181.7;
        line3(P, [urdfTipX, -36, 0], [urdfTipX, 36, 0], 'rgba(148,163,184,0.45)', 1.4, [4, 4]);
        const pU = P(urdfTipX, 40, 0);
        ctx.fillStyle = '#94a3b8'; ctx.font = '11.5px ui-monospace, monospace';
        ctx.fillText('URDF灵巧手指尖 181.7mm', pU.sx - 70, pU.sy);
        dot3(P, [ox, 0, 0], 5.5, '#ef4444', 'wrist_roll 轴心 (0)', [-74, -32]);
        dot3(P, [padX, 0, 0], 5.5, '#22d3ee', '指垫合拢中心 (TCP)', [-18, -32]);
        line3(P, [ox, 0, 0], [ox, -52, 0], '#ef4444', 1.2, [3, 3]);
        line3(P, [padX, 0, 0], [padX, -52, 0], '#22d3ee', 1.2, [3, 3]);
        arrow2(P(ox, -48, 0), P(padX, -48, 0), '#34d399', `${st.armSide === 'left' ? '左' : '右'}TCP = ${val} mm`);
        arrow2(P(ox - 81.8, 32, 0), P(ox, 32, 0), '#94a3b8', 'URDF 81.8mm');
        if (badge) badge.textContent = `URDF wrist_roll_link(0,0,0) → 指垫合拢中心 = ${val} mm（官方URDF仅建灵巧手指尖 -181.7mm，掌心默认 140mm）`;
        if (noteEl) noteEl.innerHTML = '📏 <strong>TCP 长度测量：</strong>起点为手腕弯曲转轴中心（红点，URDF <code>wrist_pitch/roll</code> 共原点），沿夹爪朝向直线量到 OmniPicker 两指垫合拢夹持中心（青点）。官方 URDF 没建 OmniPicker，默认 140 mm，实测修正可消除 1~2 cm 系统偏差。';
      } else if (st.mode === 'tag') {
        const P = projFactory(w, h, 0.98);
        floorGrid(P, -92);
        const halfB = val / 2, pad = 16, halfW = halfB + pad;
        poly3(P, [[-halfW,-halfW,-2],[halfW,-halfW,-2],[halfW,halfW,-2],[-halfW,halfW,-2]], '#f8fafc', '#94a3b8', 1.4);
        poly3(P, [[-halfB,-halfB,0],[halfB,-halfB,0],[halfB,halfB,0],[-halfB,halfB,0]], '#0f172a', '#34d399', 2.4);
        const cell = (val * 0.72) / 4, off = -cell * 2;
        const pat = [[1,0,1,1],[0,1,0,1],[1,1,0,0],[0,1,1,0]];
        for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) if (pat[r][c]) {
          const x0 = off + c * cell, y0 = off + (3 - r) * cell;
          poly3(P, [[x0,y0,1],[x0+cell,y0,1],[x0+cell,y0+cell,1],[x0,y0+cell,1]], '#f8fafc', null);
        }
        box3(P, 0, -halfW - 14, 0, 34, 24, 20, '#475569', '#94a3b8');
        dot3(P, [0, -halfW - 2, 4], 5, '#22d3ee', '夹爪夹住底边，码面正对头部三眼', [-82, 20]);
        line3(P, [-halfB, halfB, 2], [-halfB, halfW + 20, 2], '#34d399', 1.4, [3, 3]);
        line3(P, [halfB, halfB, 2], [halfB, halfW + 20, 2], '#34d399', 1.4, [3, 3]);
        arrow2(P(-halfB, halfW + 16, 2), P(halfB, halfW + 16, 2), '#34d399', `tag_size_mm = ${val} mm (只量黑框)`);
        line3(P, [halfB, 0, 2], [halfW, 0, 2], '#ef4444', 2.4);
        const w2 = P(halfW, 0, 2);
        ctx.fillStyle = '#ef4444'; ctx.font = '600 12px -apple-system, BlinkMacSystemFont, sans-serif';
        ctx.fillText('✗ 白边不计入', w2.sx + 7, w2.sy + 4);
        if (badge) badge.textContent = `tag_size_mm = ${val} mm（纸面纯黑外框物理尺寸恒定，移动时靠像素缩放反算 3D 距离）`;
        if (noteEl) noteEl.innerHTML = '📏 <strong>为什么移动时也必须填它？</strong>纸上纯黑框的<strong>物理边长恒定不变</strong>，机器人/手臂移动时画面像素大小变化正是 <code>solvePnP</code> 反算精确距离（Z ≈ f·物理边长/像素宽）的唯一标尺；<strong>标定完成后即可撤掉标定码</strong>。';
      } else {
        const P = projFactory(w, h, 0.98);
        floorGrid(P, -72);
        const bottleR = 30, bx = 35;
        box3(P, bx, -68, 0, 140, 10, 120, '#334155', '#94a3b8');
        cylY(P, bx, -63, 52, 0, bottleR, 'rgba(56,189,248,0.18)', '#38bdf8', 18);
        cylY(P, bx, 52, 72, 0, 13, '#22d3ee', '#38bdf8', 12);
        box3(P, -125, 62, -24, 24, 18, 18, '#475569', '#fbbf24');
        box3(P, -125, 62, 24, 24, 18, 18, '#475569', '#fbbf24');
        const pCam = P(-125, 82, 0);
        ctx.fillStyle = '#fbbf24'; ctx.font = '600 12px -apple-system, BlinkMacSystemFont, sans-serif';
        ctx.fillText('头部双目', pCam.sx - 24, pCam.sy);
        const surfPt = [bx - bottleR, 0, 0], centerPt = [bx - bottleR + val, 0, 0];
        line3(P, [-113, 62, -24], surfPt, '#fbbf24', 1.5, [5, 4]);
        line3(P, [-113, 62, 24], surfPt, '#fbbf24', 1.5, [5, 4]);
        box3(P, centerPt[0], 0, -bottleR - 10, 26, 12, 8, '#0f172a', '#22d3ee');
        box3(P, centerPt[0], 0, bottleR + 10, 26, 12, 8, '#0f172a', '#22d3ee');
        dot3(P, surfPt, 5.5, '#fbbf24', '双目实测前壁', [-90, 20]);
        dot3(P, centerPt, 5.5, '#22d3ee', '最终抓取中心', [12, -14]);
        line3(P, surfPt, [surfPt[0], -35, 0], '#fbbf24', 1.2, [3, 3]);
        line3(P, centerPt, [centerPt[0], -35, 0], '#22d3ee', 1.2, [3, 3]);
        if (val >= 4) arrow2(P(surfPt[0], -33, 0), P(centerPt[0], -33, 0), '#34d399', `+${val} mm`);
        if (badge) badge.textContent = `surface_to_center_mm = +${val} mm（双目测到前壁 → 沿水平视线推进到瓶心）`;
        if (noteEl) noteEl.innerHTML = '📏 <strong>表面→瓶心补偿：</strong>量取商品直径除以 2（500 ml 水瓶直径 ~58~60 mm → 填 <strong>28~30 mm</strong>）。双目测到的是橙点（瓶前壁），加上此补偿后爪心对准青点（瓶心），避免只捏到瓶壁滑脱。';
      }
    }

    function setMode(mode, armSide) {
      if (!DEFAULTS[mode]) return;
      st.mode = mode;
      if (armSide) st.armSide = armSide;
      st.yaw = DEFAULTS[mode].yaw;
      st.pitch = DEFAULTS[mode].pitch;
      tabBtns.forEach((b) => b.classList.toggle('is-active', b.dataset.cal3dMode === mode));
      render();
    }

    tabBtns.forEach((b) => b.addEventListener('click', () => setMode(b.dataset.cal3dMode)));
    $('cal-3d-reset-btn')?.addEventListener('click', () => setMode(st.mode));

    canvas.addEventListener('mousedown', (e) => { st.dragging = true; st.lx = e.clientX; st.ly = e.clientY; });
    root.addEventListener('mousemove', (e) => {
      if (!st.dragging) return;
      st.yaw += (e.clientX - st.lx) * 0.01;
      st.pitch = Math.max(-1.1, Math.min(1.1, st.pitch + (e.clientY - st.ly) * 0.01));
      st.lx = e.clientX; st.ly = e.clientY;
      render();
    });
    root.addEventListener('mouseup', () => { st.dragging = false; });
    canvas.addEventListener('touchstart', (e) => {
      if (e.touches[0]) { st.dragging = true; st.lx = e.touches[0].clientX; st.ly = e.touches[0].clientY; }
    }, { passive: true });
    root.addEventListener('touchmove', (e) => {
      if (st.dragging && e.touches[0]) {
        st.yaw += (e.touches[0].clientX - st.lx) * 0.01;
        st.pitch = Math.max(-1.1, Math.min(1.1, st.pitch + (e.touches[0].clientY - st.ly) * 0.01));
        st.lx = e.touches[0].clientX; st.ly = e.touches[0].clientY;
        render();
      }
    }, { passive: true });
    root.addEventListener('touchend', () => { st.dragging = false; });
    root.addEventListener('resize', () => { if (!$('agent-cal-modal')?.hidden) render(); });

    // Live sync when user focuses or edits any Step 1 measurement input
    const wire = (id, mode, side) => {
      const el = $(id);
      if (!el) return;
      el.addEventListener('focus', () => setMode(mode, side));
      el.addEventListener('input', () => {
        if (st.mode !== mode || (side && st.armSide !== side)) setMode(mode, side);
        else render();
      });
    };
    wire('cal-wiz-tcp-right-mm', 'tcp', 'right');
    wire('cal-wiz-tcp-left-mm', 'tcp', 'left');
    wire('cal-wiz-tag-mm', 'tag');
    wire('cal-wiz-surface-mm', 'bottle');

    setMode('tcp', 'right');
    return { render, setMode };
  }

  function openCalibrationModal(reasonText) {
    const modal = $('agent-cal-modal');
    if (!modal) return;
    const banner = $('cal-wiz-pending-banner');
    if (banner) {
      if (pendingChatAfterCal) {
        banner.hidden = false;
        banner.textContent = `已暂存待发送指令：「${pendingChatAfterCal}」—— 请先在下方核对/填写实测物理参数并完成头眼与腕部标定（或显式点击右下角跳过）后再执行。`;
      } else if (reasonText) {
        banner.hidden = false;
        banner.textContent = reasonText;
      } else {
        banner.hidden = true;
      }
    }
    modal.hidden = false;
    if (cal3dGuide) {
      root.requestAnimationFrame(() => cal3dGuide.render());
    }
  }

  function closeCalibrationModal() {
    const modal = $('agent-cal-modal');
    if (modal) modal.hidden = true;
  }

  async function refreshCalibrationStatus(opts = {}) {
    const outEl = $('cal-wiz-output');
    try {
      const st = await agentFetch('/v1/agent/calibration/status');
      renderCalibrationStatus(st);
      if (outEl && (!outEl.dataset.hasActionOutput)) {
        const missing = (st.missing_items || []).length
          ? `待完成项：\n- ${(st.missing_items || []).join('\n- ')}`
          : '✓ 全部标定项已完成并生效！';
        outEl.textContent = `${missing}\n\n当前持久化配置：\n` + JSON.stringify({
          calibration_ready: st.calibration_ready,
          physical_params_saved: st.physical_params_saved,
          head_hand_eye_calibrated: st.head_hand_eye_calibrated,
          wrist_calibrated: st.wrist_calibrated,
          tcp_offset_z_mm: st.tcp_offset_z_mm,
          tag_size_mm: st.tag_size_mm,
          surface_to_center_mm: st.surface_to_center_mm,
        }, null, 2);
      }
      if (opts.autoPopup && !st.calibration_ready && !calibrationBypassed && !calModalAutoShown) {
        calModalAutoShown = true;
        openCalibrationModal('检测到当前尚未完成完整的头眼 6-DOF 与腕部 D405 标定，请先按步骤填写实机测量参数并完成标定后再开始抓取对话。');
      }
      return st;
    } catch (e) {
      setChip($('agent-cal-status-chip'), '标定状态读取失败', 'warn');
      if (outEl && !outEl.dataset.hasActionOutput) {
        outEl.textContent = `暂无法读取标定状态（机器人或 Agent 服务未就绪）：${e.message}`;
      }
      return null;
    }
  }

  function needsCalibrationGate(text) {
    if (isStopCommandText(text)) return false;
    if (calibrationBypassed) return false;
    if (calibrationStatus && calibrationStatus.calibration_ready) return false;
    return true;
  }

  async function refreshAgentStateOnly() {
    try {
      const st = await agentFetch('/v1/agent/state');
      renderAgentState(st);
    } catch (_) {}
  }

  async function sendChatText(textOverride, opts = {}) {
    const inp = $('agent-chat-input');
    const text = (textOverride ?? inp?.value ?? '').trim();
    if (!text) return;

    if (!opts.skipCalGate && needsCalibrationGate(text)) {
      pendingChatAfterCal = text;
      openCalibrationModal();
      void refreshCalibrationStatus({ autoPopup: false });
      return;
    }

    if (!textOverride && inp) inp.value = '';

    const dryChk = $('agent-dryrun-toggle');
    const modelSel = $('agent-chat-model');
    const thinkSel = $('agent-chat-thinking');
    const mode = currentInteractionMode();
    const isDuplex = mode === 'video_duplex';
    const duplexActive = agentState?.active_route === 'video_duplex';

    if (isDuplex && duplexActive) {
      try {
        await agentFetch('/v1/agent/steer', {
          method: 'POST',
          body: JSON.stringify({
            text,
            preempt: true,
            reasoning_effort: thinkSel?.value || null,
          }),
        });
      } catch (e) {
        appendChatCard('error', [{ text: '双工纠偏失败', cls: 'danger' }], e.message);
      }
      return;
    }

    const payload = {
      text,
      dry_run: Boolean(dryChk?.checked),
      model_id: modelSel?.value || null,
      thinking_level: thinkSel?.value || (isDuplex ? 'off' : 'low'),
      resolution_profile: isDuplex ? ($('agent-chat-duplex-profile')?.value || 'default') : null,
      watch_while_acting: isDuplex ? Boolean($('agent-chat-duplex-watch')?.checked) : null,
    };
    try {
      await agentFetch('/v1/agent/chat', { method: 'POST', body: JSON.stringify(payload) });
    } catch (e) {
      appendChatCard('error', [{ text: '发送失败', cls: 'danger' }], e.message);
    }
  }

  async function switchInteractionMode(targetMode) {
    if (!targetMode || targetMode === currentInteractionMode()) return;
    const postMode = async (forcePreempt) => {
      const resp = await root.fetch('/v1/agent/mode', {
        method: 'POST',
        cache: 'no-store',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          interaction_mode: targetMode,
          force_preempt: Boolean(forcePreempt),
        }),
      });
      let data = {};
      try { data = await resp.json(); } catch (_) {}
      return { ok: resp.ok, status: resp.status, data };
    };
    try {
      let res = await postMode(false);
      if (res.status === 409 && res.data?.code === 'ACTIVE_TASK_RUNNING') {
        const confirmed = typeof root.confirm === 'function'
          ? root.confirm('当前有任务正在执行，切换运行模式将立即触发安全急停并中止在途任务，是否继续？')
          : false;
        if (!confirmed) return;
        res = await postMode(true);
      }
      if (!res.ok) {
        appendChatCard('error', [{ text: '切换模式失败', cls: 'danger' }], res.data?.message || res.data?.error || `HTTP ${res.status}`);
        return;
      }
      if (res.data?.config) renderConfigPage(res.data.config);
      void refreshAgentStateOnly();
    } catch (e) {
      appendChatCard('error', [{ text: '切换模式失败', cls: 'danger' }], e.message);
    }
  }

  async function probeDuplexHealthz() {
    const chip = $('agent-duplex-gw-chip');
    setChip(chip, '4090 后端: 探测中…', 'blue');
    try {
      const mid = $('agent-chat-model')?.value || '';
      const q = mid ? `?model_id=${encodeURIComponent(mid)}` : '';
      const res = await agentFetch(`/v1/agent/duplex/healthz${q}`);
      const h = res.healthz || {};
      const gpus = Array.isArray(h.gpus) ? h.gpus.length : 0;
      const st = h.status || (res.ok ? 'ok' : 'unhealthy');
      setChip(chip, `4090 后端: ${String(st).toUpperCase()} (${gpus}×GPU)`, res.ok ? 'ok' : 'warn');
    } catch (e) {
      setChip(chip, `4090 后端: FAIL (${String(e.message).slice(0, 28)})`, 'danger');
    }
  }

  function openDuplexFramePreview() {
    const prof = $('agent-chat-duplex-profile')?.value || agentConfig?.duplex_policy?.resolution_profile || 'default';
    const head = agentState?.duplex_status?.head_camera || 'front_center';
    const url = `/v1/x2/vision/duplex_frame.jpg?profile=${encodeURIComponent(prof)}&layout=t_mosaic_3cam&head=${encodeURIComponent(head)}&t=${Date.now()}`;
    if (typeof root.open === 'function') {
      root.open(url, '_blank', 'noopener');
    }
  }

  async function triggerNeutralStand(btnEl) {
    if (neutralStandBusy) return;
    neutralStandBusy = true;
    const btns = [$('x2-neutral-stand-btn'), $('agent-neutral-stand-btn')].filter(Boolean);
    for (const b of btns) b.disabled = true;
    const opMsg = $('operation-message');
    if (opMsg) opMsg.textContent = '正在执行恢复中位站姿（收回双臂 + 头部回正 + 切 STAND_DEFAULT）…';
    appendChatCard('system', [{ text: '中位复位', cls: 'blue' }], '正在执行一键恢复中位站姿（打断任务 → 收回双臂与头部 → 切换站立模式）…');
    try {
      const resp = await root.fetch('/v1/x2/neutral_stand', {
        method: 'POST',
        cache: 'no-store',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ interrupt_agent: true, open_claws: true }),
      });
      let res = {};
      try { res = await resp.json(); } catch (_) {}
      if (resp.ok && res.ok) {
        const txt = `✓ 中位站姿复位完成（MC: ${res.mc_action || 'STAND_DEFAULT'} · arms_reset=${res.arms_reset ? '是' : '否'} · ${res.note || 'ok'}）`;
        if (opMsg) opMsg.textContent = txt;
        appendChatCard('assistant', [{ text: '中位复位完成', cls: 'ok' }], txt);
      } else if (res.arms_reset) {
        const txt = `⚠ ${res.note || `双臂已复位，但 MC 仍为 ${res.mc_action || 'unknown'}（${res.stop_error || res.error || `HTTP ${resp.status}`}）`}`;
        if (opMsg) opMsg.textContent = txt;
        appendChatCard('error', [{ text: '双臂已复位 · MC切换受阻', cls: 'warn' }], txt);
      } else {
        const txt = `✗ 恢复中位站姿失败: ${res.note || res.stop_error || res.error || `HTTP ${resp.status}`}`;
        if (opMsg) opMsg.textContent = txt;
        appendChatCard('error', [{ text: '中位复位失败', cls: 'danger' }], txt);
      }
      void refreshAgentStateOnly();
    } catch (e) {
      const txt = `✗ 恢复中位站姿失败: ${e.message}`;
      if (opMsg) opMsg.textContent = txt;
      appendChatCard('error', [{ text: '中位复位失败', cls: 'danger' }], txt);
    } finally {
      neutralStandBusy = false;
      for (const b of btns) b.disabled = Boolean(agentState?.backend_read_only);
    }
  }

  async function triggerInterrupt(reason) {
    try {
      await agentFetch('/v1/agent/interrupt', {
        method: 'POST',
        body: JSON.stringify({ reason: reason || 'console_manual_interrupt' }),
      });
    } catch (_) {}
  }

  function setupVoiceMic() {
    const btn = $('agent-mic-btn');
    if (!btn) return;
    const SR = root.SpeechRecognition || root.webkitSpeechRecognition;
    if (!SR) {
      btn.title = '当前浏览器不支持 Web Speech API，请使用 Chrome/Edge 或文本输入';
      btn.addEventListener('click', () => {
        appendChatCard('error', [{ text: '语音提示', cls: 'warn' }], '当前浏览器未开启 Web Speech API（非 HTTPS 或浏览器不支持），请使用文本输入或快捷指令。');
      });
      return;
    }
    btn.addEventListener('click', () => {
      if (recording && recognition) {
        recognition.stop();
        return;
      }
      recognition = new SR();
      recognition.lang = 'zh-CN';
      recognition.interimResults = false;
      recognition.maxAlternatives = 1;
      const t0 = Date.now();
      recording = true;
      btn.classList.add('recording');
      btn.textContent = '⏹ 结束说话';
      recognition.onresult = async (ev) => {
        const res = ev.results?.[0]?.[0];
        if (!res) return;
        const transcript = res.transcript || '';
        if (needsCalibrationGate(transcript)) {
          pendingChatAfterCal = transcript;
          openCalibrationModal();
          return;
        }
        const conf = typeof res.confidence === 'number' ? res.confidence : 0.92;
        const dryChk = $('agent-dryrun-toggle');
        const modelSel = $('agent-chat-model');
        const thinkSel = $('agent-chat-thinking');
        try {
          await agentFetch('/v1/agent/voice', {
            method: 'POST',
            body: JSON.stringify({
              text: transcript,
              confidence: conf,
              latency_ms: Date.now() - t0,
              is_final: true,
              dry_run: Boolean(dryChk?.checked),
              model_id: modelSel?.value || null,
              thinking_level: thinkSel?.value || 'low',
            }),
          });
        } catch (e) {
          appendChatCard('error', [{ text: 'ASR 提交失败', cls: 'danger' }], e.message);
        }
      };
      recognition.onerror = (ev) => {
        appendChatCard('error', [{ text: '语音识别错误', cls: 'warn' }], String(ev.error || 'speech_error'));
      };
      recognition.onend = () => {
        recording = false;
        btn.classList.remove('recording');
        btn.textContent = '🎙 语音输入';
      };
      recognition.start();
    });
  }

  function bindWorkbench() {
    if (bound) return;
    bound = true;

    $('agent-send-btn')?.addEventListener('click', () => void sendChatText());
    $('agent-chat-input')?.addEventListener('keydown', (e) => {
      if (e.key === 'Enter' && !e.shiftKey) {
        e.preventDefault();
        void sendChatText();
      }
    });
    $('agent-interrupt-btn')?.addEventListener('click', () => void triggerInterrupt('console_preempt_button'));
    $('x2-neutral-stand-btn')?.addEventListener('click', (e) => void triggerNeutralStand(e.currentTarget));
    $('agent-neutral-stand-btn')?.addEventListener('click', (e) => void triggerNeutralStand(e.currentTarget));
    $('agent-reset-session-btn')?.addEventListener('click', () => {
      void agentFetch('/v1/agent/session/reset', { method: 'POST', body: '{}' });
    });
    $('agent-open-config-btn')?.addEventListener('click', () => {
      d.querySelector('.console-tab[data-tab-target="agent-config"]')?.click();
    });
    $('agent-route-classic-btn')?.addEventListener('click', () => void switchInteractionMode('classic'));
    $('agent-route-duplex-btn')?.addEventListener('click', () => void switchInteractionMode('video_duplex'));
    $('agent-duplex-healthz-btn')?.addEventListener('click', () => void probeDuplexHealthz());
    $('agent-duplex-preview-btn')?.addEventListener('click', () => openDuplexFramePreview());

    $('agent-dryrun-toggle')?.addEventListener('change', (e) => {
      e.target.dataset.userTouched = '1';
      const txt = $('agent-dryrun-text');
      if (txt) txt.textContent = e.target.checked ? 'Dry-Run 演练开启（不写硬件）' : '真机可执行（跟随后端权限）';
    });

    $('agent-chat-model')?.addEventListener('change', (e) => {
      const m = (agentState?.models || agentConfig?.models || []).find((x) => x.id === e.target.value);
      const think = $('agent-chat-thinking');
      if (m && think && !think.dataset.userChanged) {
        think.value = m.default_thinking_level || 'low';
      }
    });
    $('agent-chat-thinking')?.addEventListener('change', (e) => {
      e.target.dataset.userChanged = '1';
    });

    for (const btn of d.querySelectorAll('.agent-quick-btn[data-quick-text]')) {
      btn.addEventListener('click', () => void sendChatText(btn.dataset.quickText));
    }

    // Sync global E-stop buttons AND Esc/Space hotkeys to immediately interrupt AgentLoop
    for (const id of ['hud-estop', 'stop-and-stand']) {
      $(id)?.addEventListener('click', () => void triggerInterrupt('console_global_estop'));
    }
    root.addEventListener('keydown', (e) => {
      const tag = (e.target && e.target.tagName || '').toUpperCase();
      const inInput = tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || e.target?.isContentEditable;
      if (e.key === 'Escape' || (e.key === ' ' && !inInput)) {
        void triggerInterrupt(`console_hotkey_${e.key === ' ' ? 'space' : 'esc'}`);
      }
    });

    // Config Page: Provider / AWS Region auto-fill
    $('agent-m-provider')?.addEventListener('change', () => {
      syncProviderFormUI(true, true);
    });
    $('agent-m-aws-region')?.addEventListener('input', () => {
      if ($('agent-m-provider')?.value === 'amazon_bedrock') {
        syncProviderFormUI(true, false);
      }
    });
    syncProviderFormUI(false, false);

    // Config Page: Save Model
    $('agent-m-save-btn')?.addEventListener('click', async () => {
      const status = $('agent-cfg-status');
      const id = $('agent-m-id')?.value.trim() || '';
      const provider = $('agent-m-provider')?.value || 'openai_compat';
      const aws_region = provider === 'amazon_bedrock'
        ? ($('agent-m-aws-region')?.value.trim() || null)
        : null;
      let base_url = $('agent-m-base-url')?.value.trim() || '';
      if (!base_url && provider === 'amazon_bedrock' && aws_region) {
        base_url = bedrockBaseUrlForRegion(aws_region);
        if ($('agent-m-base-url')) $('agent-m-base-url').value = base_url;
      }
      const model = $('agent-m-model')?.value.trim() || '';
      if (!id || !base_url || !model) {
        if (status) {
          status.textContent = provider === 'amazon_bedrock'
            ? '✗ 请填写模型 ID、AWS 区域（或 Base URL）和模型名'
            : '✗ 请填写模型 ID、Base URL 和模型名';
        }
        return;
      }
      const patch = {
        id,
        name: $('agent-m-name')?.value.trim() || id,
        provider,
        aws_region,
        base_url,
        model: model || (provider === 'video_duplex' ? 'Qwen/Qwen4-35B-A3B-FP8' : ''),
        api_key: $('agent-m-api-key')?.value.trim() || null,
        api_key_env: $('agent-m-api-key-env')?.value.trim() || null,
        default_thinking_level: $('agent-m-thinking')?.value || (provider === 'video_duplex' ? 'off' : 'low'),
        max_output_tokens: Number($('agent-m-max-tokens')?.value || 512),
        temperature: Number($('agent-m-temp')?.value || 0.1),
        supports_vision: provider === 'video_duplex' ? true : Boolean($('agent-m-vision')?.checked),
        duplex_endpoint: provider === 'video_duplex'
          ? {
              robot_id: $('agent-m-duplex-robot-id')?.value.trim() || 'x2-01',
              evict_previous: Boolean($('agent-m-duplex-evict')?.checked),
              healthz_url: $('agent-m-duplex-healthz')?.value.trim() || null,
            }
          : null,
      };
      try {
        const cfg = await agentFetch('/v1/agent/config', {
          method: 'POST',
          body: JSON.stringify({ upsert_model: patch }),
        });
        renderConfigPage(cfg);
        if ($('agent-m-api-key')) $('agent-m-api-key').value = '';
        if (status) status.textContent = `✓ 模型 ${id} 已保存并热生效`;
        void refreshAgentStateOnly();
      } catch (e) {
        if (status) status.textContent = `✗ 保存失败: ${e.message}`;
      }
    });

    $('agent-m-new-btn')?.addEventListener('click', () => {
      fillModelEditor({
        id: '',
        name: '',
        provider: 'openai_compat',
        aws_region: '',
        base_url: 'https://api.openai.com/v1',
        model: '',
        api_key_env: '',
        default_thinking_level: 'low',
        max_output_tokens: 512,
        temperature: 0.1,
        supports_vision: true,
      });
    });

    // Model Table Actions (edit / default / test / delete)
    $('agent-cfg-models-body')?.addEventListener('click', async (ev) => {
      const btn = ev.target.closest('button[data-act]');
      if (!btn) return;
      const act = btn.dataset.act;
      const id = btn.dataset.id;
      const status = $('agent-cfg-status');
      if (act === 'edit') {
        const m = (agentConfig?.models || []).find((x) => x.id === id);
        if (m) fillModelEditor(m);
      } else if (act === 'default') {
        try {
          const m = (agentConfig?.models || []).find((x) => x.id === id);
          const payload = m?.provider === 'video_duplex'
            ? { default_duplex_model_id: id }
            : { default_model_id: id };
          const cfg = await agentFetch('/v1/agent/config', {
            method: 'POST',
            body: JSON.stringify(payload),
          });
          renderConfigPage(cfg);
          if (status) status.textContent = `✓ 已将 ${id} 设为${m?.provider === 'video_duplex' ? '默认双工' : '默认传统'}模型`;
        } catch (e) {
          if (status) status.textContent = `✗ 设置失败: ${e.message}`;
        }
      } else if (act === 'test') {
        if (status) status.textContent = `正在测试模型 ${id} 连通性…`;
        try {
          const res = await agentFetch('/v1/agent/config/test', {
            method: 'POST',
            body: JSON.stringify({ model_id: id }),
          });
          if (status) status.textContent = `✓ 模型 ${id} 连通成功 (${res.latency_ms}ms · ${res.sample_text || 'OK'})`;
        } catch (e) {
          if (status) status.textContent = `✗ 模型 ${id} 连通失败: ${e.message}`;
        }
      } else if (act === 'delete') {
        try {
          const cfg = await agentFetch('/v1/agent/config', {
            method: 'POST',
            body: JSON.stringify({ delete_model_id: id }),
          });
          renderConfigPage(cfg);
          if (status) status.textContent = `✓ 已删除模型 ${id}`;
        } catch (e) {
          if (status) status.textContent = `✗ 删除失败: ${e.message}`;
        }
      }
    });

    // Config Page: Save Policy & System Prompt
    $('agent-policy-save-btn')?.addEventListener('click', async () => {
      const status = $('agent-policy-status');
      const kws = ($('agent-cfg-safety-keywords')?.value || '')
        .split(/[,，\n]/)
        .map((s) => s.trim())
        .filter(Boolean);
      const visCams = ($('agent-cfg-vision-cameras')?.value || 'front_center, stereo_left, stereo_right')
        .split(/[,，\n]/)
        .map((s) => s.trim())
        .filter(Boolean);
      const body = {
        action_only_mode: Boolean($('agent-cfg-action-only')?.checked),
        dry_run_default: Boolean($('agent-cfg-dryrun-default')?.checked),
        interaction_mode: $('agent-cfg-interaction-mode')?.value || 'classic',
        default_model_id: $('agent-cfg-default-model')?.value || '',
        default_duplex_model_id: $('agent-cfg-default-duplex-model')?.value || '',
        default_thinking_level: $('agent-cfg-default-thinking')?.value || 'low',
        judger_mode: $('agent-cfg-judger-mode')?.value || 'fast_rule',
        max_steps_per_turn: Number($('agent-cfg-max-steps')?.value || 100),
        max_consecutive_tool_fails: Number($('agent-cfg-max-tool-fails')?.value || 8),
        vision_context: {
          enabled: Boolean($('agent-cfg-vision-enabled')?.checked),
          cameras: visCams.length ? visCams : ['front_center', 'stereo_left', 'stereo_right'],
          include_active_wrist: Boolean($('agent-cfg-vision-wrist')?.checked),
          history_window_frames: Number($('agent-cfg-vision-window')?.value || 2),
          max_width: Number($('agent-cfg-vision-maxw')?.value || 640),
          coord_grid_overlay: Boolean($('agent-cfg-vision-grid')?.checked),
        },
        duplex_policy: {
          frame_layout: $('agent-cfg-duplex-layout')?.value || 't_mosaic_3cam',
          resolution_profile: $('agent-cfg-duplex-profile')?.value || 'default',
          idle_fps: Number($('agent-cfg-duplex-idle-fps')?.value || 1.0),
          locomotion_fps: Number($('agent-cfg-duplex-loco-fps')?.value || 2.5),
          manipulation_fps: Number($('agent-cfg-duplex-manip-fps')?.value || 1.5),
          settle_delay_ms: Number($('agent-cfg-duplex-settle-ms')?.value || 100),
          epoch_backoff_frames: Number($('agent-cfg-duplex-backoff')?.value || 32),
          watch_while_acting: Boolean($('agent-cfg-duplex-watch')?.checked),
          default_reasoning_effort: $('agent-cfg-duplex-effort')?.value || 'off',
          ping_interval_secs: 10,
        },
        system_prompt: $('agent-cfg-system-prompt')?.value || '',
        safety_keywords: kws,
      };
      try {
        const cfg = await agentFetch('/v1/agent/config', {
          method: 'POST',
          body: JSON.stringify(body),
        });
        renderConfigPage(cfg);
        if (status) status.textContent = '✓ Agent 策略与 System Prompt 已保存并生效';
        void refreshAgentStateOnly();
      } catch (e) {
        if (status) status.textContent = `✗ 保存策略失败: ${e.message}`;
      }
    });

    $('agent-prompt-reset-btn')?.addEventListener('click', () => {
      if (agentConfig?.default_system_prompt && $('agent-cfg-system-prompt')) {
        $('agent-cfg-system-prompt').value = agentConfig.default_system_prompt;
      }
    });

    // Online Hand-Eye & Physical Params Calibration (Wizard Modal + Config Tab)
    function setCalButtonsDisabled(disabled) {
      calBusy = disabled;
      for (const id of [
        'agent-cal-save-params-btn',
        'agent-cal-inspect-btn',
        'agent-cal-auto8-btn',
        'agent-cal-auto5-wrist-btn',
        'cal-wiz-save-params-btn',
        'cal-wiz-prep-open-btn',
        'cal-wiz-clamp-close-btn',
        'cal-wiz-claw-open-btn',
        'cal-wiz-inspect-btn',
        'cal-wiz-auto8-dry-btn',
        'cal-wiz-auto8-run-btn',
        'cal-wiz-wrist5-dry-btn',
        'cal-wiz-wrist5-run-btn',
        'cal-wiz-refresh-btn',
      ]) {
        const el = $(id);
        if (el) el.disabled = disabled;
      }
    }

    function setStepFeedback(elId, text, tone) {
      const el = $(elId);
      if (!el) return;
      if (!text) {
        el.hidden = true;
        el.textContent = '';
        el.className = 'cal-step-feedback';
        return;
      }
      el.hidden = false;
      el.textContent = text;
      el.className = `cal-step-feedback ${tone || ''}`.trim();
    }

    async function runWizardClawHelper(action) {
      if (calBusy) return;
      const arm = $('cal-wiz-arm')?.value || 'right';
      const armLabel = arm === 'left' ? '左臂' : '右臂';
      const clawKey = arm === 'left' ? 'left_claw' : 'right_claw';
      setCalButtonsDisabled(true);
      try {
        setStepFeedback('cal-wiz-step2-msg', `正在切换上肢模式并执行 ${armLabel} 夹码辅助动作…`, 'warn');
        const reqMode = `cal_mode_${Date.now().toString(36)}`;
        const mResp = await root.fetch('/v1/x2/mode', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ request_id: reqMode, mode: 'upper_body' }),
        });
        if (!mResp.ok) {
          const mTxt = await mResp.text();
          throw new Error(`切换 upper_body 失败 (${mResp.status}): ${mTxt.slice(0, 140)}`);
        }
        await new Promise((r) => root.setTimeout(r, 450));

        const reqUb = `cal_claw_${Date.now().toString(36)}`;
        let payload;
        let okMsg;
        if (action === 'prep_open') {
          payload = { request_id: reqUb, preset: 'ready_pick', [clawKey]: 1.0 };
          okMsg = `✓ 已将 ${armLabel} 抬至抓取准备位并张开夹爪。请将硬纸板标定码放入两指尖（码面朝向头部三眼），然后点击「合拢夹紧标定码」。`;
        } else if (action === 'clamp_close') {
          payload = { request_id: reqUb, [clawKey]: 0.05 };
          okMsg = `✓ 已合拢 ${armLabel} 夹爪夹紧标定码！请确认码面稳固正对头部三眼，然后先点「Dry-Run 预检 8 点」再点「真机执行 8 点自动头眼标定」。`;
        } else {
          payload = { request_id: reqUb, [clawKey]: 1.0 };
          okMsg = `✓ 已松开 ${armLabel} 夹爪，可以取下标定码并立放到机器人前方桌面进行步骤 3。`;
        }
        const uResp = await root.fetch('/v1/x2/upper_body/target', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(payload),
        });
        if (!uResp.ok) {
          const uTxt = await uResp.text();
          throw new Error(`夹爪控制被拒 (${uResp.status}): ${uTxt.slice(0, 140)}`);
        }
        setStepFeedback('cal-wiz-step2-msg', okMsg, 'ok');
      } catch (e) {
        setStepFeedback('cal-wiz-step2-msg', `✗ ${e.message}`, 'danger');
      } finally {
        setCalButtonsDisabled(false);
      }
    }

    async function runCalibrationAction(mode, opts = {}) {
      if (calBusy) return;
      const fromWizard = Boolean(opts.fromWizard);
      const outEl = fromWizard ? $('cal-wiz-output') : $('agent-cal-output');
      const otherOutEl = fromWizard ? $('agent-cal-output') : $('cal-wiz-output');
      const arm = $(fromWizard ? 'cal-wiz-arm' : 'agent-cal-arm')?.value || 'right';
      const tagRaw = ($(fromWizard ? 'cal-wiz-tag-mm' : 'agent-cal-tag-mm')?.value || '').trim();
      const tcpRightRaw = ($(fromWizard ? 'cal-wiz-tcp-right-mm' : 'agent-cal-tcp-right-mm')?.value || '').trim();
      const tcpLeftRaw = ($(fromWizard ? 'cal-wiz-tcp-left-mm' : 'agent-cal-tcp-left-mm')?.value || '').trim();
      const surfaceRaw = ($(fromWizard ? 'cal-wiz-surface-mm' : 'agent-cal-surface-mm')?.value || '').trim();
      const reprojRaw = ($(fromWizard ? 'cal-wiz-reproj-px' : 'agent-cal-reproj-px')?.value || '4.0').trim();
      const dryRun =
        opts.dryRun !== undefined
          ? Boolean(opts.dryRun)
          : mode === 'inspect' || mode === 'save_params'
          ? true
          : Boolean($('agent-cal-dryrun')?.checked);

      const body = {
        mode,
        arm,
        tag_size_mm: tagRaw ? Number(tagRaw) : null,
        tcp_offset_right_mm: tcpRightRaw ? Number(tcpRightRaw) : null,
        tcp_offset_left_mm: tcpLeftRaw ? Number(tcpLeftRaw) : null,
        surface_to_center_mm: surfaceRaw !== '' ? Number(surfaceRaw) : null,
        max_reproj_px: reprojRaw ? Number(reprojRaw) : 4.0,
        dry_run: dryRun,
      };
      setCalButtonsDisabled(true);
      const runningText =
        mode === 'save_params'
          ? '正在保存实测物理参数（TCP 长度 / 标定码边长 / 瓶心半径补偿）…'
          : mode === 'auto_8pt_hand_eye' && !dryRun
          ? `正在执行 ${arm} 臂 8 点自动头眼标定（约 60~120 秒，期间保持夹爪夹紧不松手）…`
          : mode === 'auto_5pt_wrist_eye_in_hand' && !dryRun
          ? `正在执行 ${arm} 臂 5 姿自动腕部 D405 标定（约 30~60 秒，将在码上方安全悬停采姿）…`
          : `正在执行 ${mode}（${dryRun ? 'Dry-Run 零动作' : '只读'}）…`;
      const stepMsgId =
        mode === 'auto_5pt_wrist_eye_in_hand'
          ? 'cal-wiz-step3-msg'
          : mode === 'inspect' || mode === 'auto_8pt_hand_eye'
          ? 'cal-wiz-step2-msg'
          : null;
      if (outEl) {
        outEl.dataset.hasActionOutput = '1';
        outEl.textContent = runningText;
      }
      if (fromWizard && stepMsgId) {
        setStepFeedback(stepMsgId, `⏳ ${runningText}`, 'warn');
      }
      try {
        const res = await agentFetch('/v1/agent/calibration/run', {
          method: 'POST',
          body: JSON.stringify(body),
        });
        const formatted = JSON.stringify(res, null, 2);
        if (outEl) outEl.textContent = formatted;
        if (otherOutEl) otherOutEl.textContent = formatted;
        if (mode === 'save_params' && $('cal-wiz-params-msg')) {
          $('cal-wiz-params-msg').textContent = res.ok
            ? `✓ 已保存（右TCP=${res.tcp_offset_z_mm?.right}mm, 左TCP=${res.tcp_offset_z_mm?.left}mm, 码边长=${res.tag_size_mm ?? '未填'}mm, 瓶心补偿=${res.surface_to_center_mm}mm）`
            : `✗ 保存失败: ${res.error || 'unknown'}`;
        }
        if (fromWizard && stepMsgId) {
          if (res.ok && res.saved) {
            setStepFeedback(stepMsgId, `✓ 标定通过并已保存：${res.note || '完成'}`, 'ok');
          } else if (res.ok && dryRun) {
            const extra =
              mode === 'inspect'
                ? `已识别到码 ID=${res.marker_id ?? '?'}（相机: ${Object.keys(res.detected_head_cameras || {}).join(', ') || '无'}；双目估边长 ${res.tag_size_stereo_mm ?? '?'} mm）`
                : `${res.note || '预检通过'}（可达 ${res.reachable_poses ?? '?'}/${res.total_poses ?? '?'} 姿）`;
            setStepFeedback(stepMsgId, `✓ ${extra}`, 'ok');
          } else {
            const detail = res.note || res.error || (res.gate_failures || []).join('; ') || '未通过验收';
            setStepFeedback(stepMsgId, `✗ 未完成/未保存：${detail}`, 'danger');
          }
        }
        await refreshCalibrationStatus({ autoPopup: false });
      } catch (e) {
        const errTxt = `✗ 标定请求失败: ${e.message}`;
        if (outEl) outEl.textContent = errTxt;
        if (mode === 'save_params' && $('cal-wiz-params-msg')) {
          $('cal-wiz-params-msg').textContent = errTxt;
        }
        if (fromWizard && stepMsgId) {
          setStepFeedback(stepMsgId, errTxt, 'danger');
        }
      } finally {
        setCalButtonsDisabled(false);
      }
    }

    $('agent-open-cal-modal-btn')?.addEventListener('click', () => {
      openCalibrationModal();
      void refreshCalibrationStatus({ autoPopup: false });
    });
    $('agent-cal-status-chip')?.addEventListener('click', () => {
      openCalibrationModal();
      void refreshCalibrationStatus({ autoPopup: false });
    });
    $('agent-cal-open-wizard-btn')?.addEventListener('click', () => {
      openCalibrationModal();
      void refreshCalibrationStatus({ autoPopup: false });
    });
    $('cal-wiz-close-btn')?.addEventListener('click', () => closeCalibrationModal());
    $('cal-wiz-refresh-btn')?.addEventListener('click', () => void refreshCalibrationStatus({ autoPopup: false }));
    $('cal-wiz-save-params-btn')?.addEventListener('click', () => void runCalibrationAction('save_params', { fromWizard: true, dryRun: true }));
    $('cal-wiz-prep-open-btn')?.addEventListener('click', () => void runWizardClawHelper('prep_open'));
    $('cal-wiz-clamp-close-btn')?.addEventListener('click', () => void runWizardClawHelper('clamp_close'));
    $('cal-wiz-claw-open-btn')?.addEventListener('click', () => void runWizardClawHelper('claw_open'));
    $('cal-wiz-inspect-btn')?.addEventListener('click', () => void runCalibrationAction('inspect', { fromWizard: true, dryRun: true }));
    $('cal-wiz-auto8-dry-btn')?.addEventListener('click', () => void runCalibrationAction('auto_8pt_hand_eye', { fromWizard: true, dryRun: true }));
    $('cal-wiz-auto8-run-btn')?.addEventListener('click', () => void runCalibrationAction('auto_8pt_hand_eye', { fromWizard: true, dryRun: false }));
    $('cal-wiz-wrist5-dry-btn')?.addEventListener('click', () => void runCalibrationAction('auto_5pt_wrist_eye_in_hand', { fromWizard: true, dryRun: true }));
    $('cal-wiz-wrist5-run-btn')?.addEventListener('click', () => void runCalibrationAction('auto_5pt_wrist_eye_in_hand', { fromWizard: true, dryRun: false }));

    $('cal-wiz-continue-btn')?.addEventListener('click', () => {
      closeCalibrationModal();
      if (pendingChatAfterCal) {
        const txt = pendingChatAfterCal;
        pendingChatAfterCal = null;
        void sendChatText(txt, { skipCalGate: true });
      }
    });
    $('cal-wiz-bypass-btn')?.addEventListener('click', () => {
      calibrationBypassed = true;
      if (calibrationStatus) renderCalibrationStatus(calibrationStatus);
      else setChip($('agent-cal-status-chip'), '标定未完成 (本次已跳过)', 'warn');
      closeCalibrationModal();
      if (pendingChatAfterCal) {
        const txt = pendingChatAfterCal;
        pendingChatAfterCal = null;
        void sendChatText(txt, { skipCalGate: true });
      }
    });

    $('agent-cal-save-params-btn')?.addEventListener('click', () => void runCalibrationAction('save_params', { fromWizard: false, dryRun: true }));
    $('agent-cal-inspect-btn')?.addEventListener('click', () => void runCalibrationAction('inspect', { fromWizard: false, dryRun: true }));
    $('agent-cal-auto8-btn')?.addEventListener('click', () => void runCalibrationAction('auto_8pt_hand_eye', { fromWizard: false }));
    $('agent-cal-auto5-wrist-btn')?.addEventListener('click', () => void runCalibrationAction('auto_5pt_wrist_eye_in_hand', { fromWizard: false }));

    // Agent Logs Tab Controls
    $('agent-log-level')?.addEventListener('change', renderLogsTable);
    $('agent-log-category')?.addEventListener('change', renderLogsTable);
    $('agent-log-search')?.addEventListener('input', renderLogsTable);
    $('agent-log-refresh-btn')?.addEventListener('click', () => void pollAgentLogs(true));
    $('agent-log-clear-btn')?.addEventListener('click', () => {
      logViewClearedBeforeSeq = logLatestSeq;
      renderLogsTable();
    });
    $('agent-log-autorefresh')?.addEventListener('change', (e) => {
      setChip(
        $('agent-log-live-chip'),
        e.target.checked ? `实时持续刷新中 · #${logLatestSeq}` : '自动刷新已暂停',
        e.target.checked ? 'ok' : 'warn'
      );
      if (e.target.checked) void pollAgentLogs(false);
    });

    setupVoiceMic();
    cal3dGuide = setupCalibration3DGuide();
  }

  function init() {
    const robot = d.querySelector('meta[name="console-robot"]')?.content;
    if (robot !== 'x2') return;
    bindWorkbench();
    void refreshAgent();
    void refreshCalibrationStatus({ autoPopup: true });
    void pollAgentLogs(true);
    connectEvents();
    root.setInterval(() => {
      if (turnStatus && (turnStatus.phase === 'thinking' || turnStatus.phase === 'executing_tool')) {
        renderTurnStatus(null);
      }
    }, 300);
    root.setInterval(() => {
      void refreshAgentStateOnly();
    }, 5000);
    root.setInterval(() => {
      if ($('agent-log-autorefresh')?.checked !== false) {
        void pollAgentLogs(false);
      }
    }, 2000);
  }

  if (d.readyState === 'loading') {
    d.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})(typeof globalThis !== 'undefined' ? globalThis : this);

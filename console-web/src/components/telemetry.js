/* Shared display-only Q1 telemetry. Stable DOM; no controller or SDK writes. */
(function (global) {
  'use strict';
  const SCHEMA = 'embodied.q1.telemetry/v1';
  const TTL_MS = 500;
  const views = new WeakMap();
  const now = () => global.performance.now();
  const object = value => value && typeof value === 'object' && !Array.isArray(value) ? value : {};
  const text = value => value === null || value === undefined ? '—' : typeof value === 'object' ? JSON.stringify(value) : String(value);
  const counter = value => typeof value === 'string' && /^\d+$/.test(value) ? value : '—';
  const number = value => typeof value === 'number' && Number.isFinite(value) ? value : null;
  const array = (value, length) => Array.isArray(value) && value.length === length && value.every(item => item === null || number(item) !== null) ? value : null;
  const scalar = value => number(value) === null ? '—' : value.toFixed(4);
  const element = (tag, value, className) => {
    const node = document.createElement(tag);
    if (value !== undefined) node.textContent = text(value);
    if (className) node.className = className;
    return node;
  };
  function update(node, value) {
    const next = text(value);
    if (node.textContent !== next) node.textContent = next;
  }
  function age(quality, elapsed) {
    const received = number(quality.receive_age_ms);
    return received === null || received < 0 ? null : received + elapsed;
  }
  function fresh(quality, elapsed) {
    const elapsedAge = age(quality, elapsed), ttl = number(quality.display_ttl_ms);
    return quality.fresh === true && elapsedAge !== null && elapsedAge <= (ttl !== null && ttl > 0 ? ttl : TTL_MS);
  }
  function sameSession(record, session) {
    return session !== null && session !== undefined && object(record.trace).runtime_session === session;
  }
  const milliseconds = value => number(value) === null ? '—' : value.toFixed(1) + ' ms';
  // Tables are mounted once. Refreshes only change text in existing cells, so
  // focus, expanded details and both scroll axes survive each incoming sample.
  function table(parent, title, headers, rowLabels, className) {
    const scroll = element('div', undefined, 'q1-telemetry-scroll');
    const node = element('table', undefined, className || 'q1-data-table');
    node.setAttribute('aria-label', title);
    const caption = element('caption', title), head = element('thead'), heading = element('tr');
    headers.forEach(label => { const th = element('th', label); th.setAttribute('scope', 'col'); heading.append(th); });
    head.append(heading); node.append(caption, head);
    const body = element('tbody'), rows = [];
    rowLabels.forEach(label => {
      const row = element('tr'), cells = [];
      headers.forEach((_, index) => {
        const cell = element(index === 0 ? 'th' : 'td');
        if (index === 0) cell.setAttribute('scope', 'row');
        const value = element('span', index === 0 ? label : '—', 'q1-telemetry-value');
        cell.append(value); row.append(cell); cells.push(value);
      });
      body.append(row); rows.push(cells);
    });
    node.append(body); scroll.append(node); parent.append(scroll);
    return rows;
  }
  function fields(parent, title, labels) {
    const rows = table(parent, title, ['字段', '值', '字段', '值'],
      Array.from({length:Math.ceil(labels.length / 2)}, (_, i) => labels[i * 2]), 'q1-fields-table');
    rows.forEach((row, i) => update(row[2], labels[i * 2 + 1] || '—'));
    return values => rows.forEach((row, i) => {
      update(row[1], values[i * 2]); update(row[3], values[i * 2 + 1]);
    });
  }
  function details(parent, title) {
    const panel = element('details'); panel.append(element('summary', title)); parent.append(panel); return panel;
  }
  function mountView(container) {
    container.className = 'q1-telemetry';
    container.replaceChildren(element('h2', 'Q1 · 22 关节、推理与记录'));
    const view = {};
    view.overview = fields(container, '会话、服务与控制权限', [
      '遥测连接', '连接错误', '会话', 'snapshot seq', '生成时间 ns', '生成时间 unix_ms',
      '统一推理服务', '实例 / PID', '推理引擎 / 契约', '模型加载 / 预热', '模型 ID', 'SDK owner',
      'factory_mc_writable', 'model_writable', 'model blockers', 'fault'
    ]);
    view.execution = fields(container, 'SDK 执行代际', ['运行会话','最高已分配代际','当前绑定代际','当前绑定任务']);
    view.quality = table(container, '数据新鲜度', ['来源', '状态', '接收延迟', '测量延迟', 'measurement_time_verified', '源序列', 'frame'], ['关节', 'IMU'], 'q1-quality-table');
    view.times = table(details(container, '采集时间与来源诊断'), '时间依据', ['字段', '关节', 'IMU'],
      ['received_at_ns', 'source_stamp', 'source_meas_stamp', 'measurement_window_ns', 'timestamp_basis', 'blockers', 'source', 'available_fields'], 'q1-time-table');
    view.diagnostics = fields(container, '时间、来源与单位', ['timestamp_basis', 'compatibility_profile', 'sample_time_verified', 'blockers', '位置 / 速度', 'effort / 温度 / 电压']);
    view.inference = fields(container, '推理与 SDK 发布记录', [
      '推理（历史结果）', '模式', '模型', '推理序列', 'task generation', 'model generation',
      '推理耗时', '完成时间 ns', '观测延迟', '排队耗时', '预测 published', '推理 error',
      'SDK stage', '目标序列', 'SDK 序列', 'SDK 推理序列', 'SDK 发布时间 ns', 'device_reported',
      'late', 'sdk_error'
    ]);
    container.append(element('p', '预测目标、SDK 发布记录与设备实际反馈分别展示。SDK 发布不证明设备接受或已经到达目标。', 'q1-telemetry-note'));
    view.joints = table(container, 'Q1 native 22 joint telemetry', ['关节名', '实测 rad', '预测目标 rad（历史）', 'SDK 已发布 rad（记录）', '速度 rad/s', 'effort SDK 值', '线圈温度 SDK 值', '电机温度 SDK 值', '电压 SDK raw_u8'], Array(22).fill('—'), 'q1-joints-table');
    view.imu = table(container, 'IMU 原始值与 pelvis 观测', ['数据', 'w', 'x', 'y', 'z'], ['原始角速度', '原始四元数', '原始线加速度', 'pelvis 四元数', 'pelvis 角速度'], 'q1-imu-table');
    view.imuStatus = fields(container, 'IMU 验证状态', ['installation_verified', 'covariance_status']);
    view.raw = table(details(container, '完整模型输出 raw_action_29（模型顺序 / 历史）'), '模型原始输出', ['模型索引', 'raw action'], Array.from({length:29}, (_, i) => String(i)), 'q1-raw-table');
    view.trace = fields(details(container, '推理 trace / 输入输出元数据'), '推理元数据', ['trace', 'started_at_ns', 'output_name', 'input_shapes']);
    view.commands = fields(details(container, 'SDK 发布证据与电机槽位'), '发布证据', ['motor_slots_22', 'trace']);
    view.logging = fields(container, '记录健康与队列', ['healthy', 'session', 'queued', 'queue capacity', 'written', 'dropped', 'retention bytes', 'error', 'SDK 日志', '策略日志']);
    view.logDetails = fields(details(container, '记录与来源详细诊断'), '详细诊断', ['logging', 'diagnostics']);
    const links = element('p');
    for (const [label, href] of [['遥测 JSON','/v1/robots/q1/telemetry'],['调试事件 JSON','/v1/robots/q1/telemetry/events?limit=100'],['日志状态 JSON','/v1/robots/q1/logs/status']]) {
      const link = element('a', label); link.setAttribute('href',href); links.append(link);
    }
    container.append(links); return view;
  }
  function render(container, snapshot) {
    let state = views.get(container);
    if (!state) {
      state = {identity:null,received:now(),serviceReceived:now(),snapshot:null,error:null,ui:mountView(container)};
      views.set(container,state);
    }
    const valid = snapshot && snapshot.schema === SCHEMA && snapshot.robot_id === 'q1';
    if (!valid) { state.identity = null; state.snapshot = null; }
    snapshot = valid ? snapshot : {};
    const identity = text(snapshot.runtime_session) + '/' + counter(snapshot.snapshot_seq);
    if (valid && identity !== state.identity) { state.identity = identity; state.received = now(); }
    if (valid && snapshot !== state.snapshot) state.serviceReceived = now();
    state.snapshot = valid ? snapshot : null;
    const elapsed = Math.max(0, now() - state.received), ui = state.ui;
    const joints = object(snapshot.joints), imu = object(snapshot.imu), authority = object(snapshot.authority);
    const jq = object(joints.quality), iq = object(imu.quality), diagnostics = object(snapshot.diagnostics);
    const inference = sameSession(object(snapshot.inference), snapshot.runtime_session) ? object(snapshot.inference) : {};
    const command = sameSession(object(snapshot.command), snapshot.runtime_session) ? object(snapshot.command) : {};
    const published = command.stage === 'sdk_published' || command.stage === 'device_reported';
    const goal = array(inference.native_goal_22_rad,22), actualCommand = published ? array(command.native_command_22_rad,22) : null;
    const service = object(snapshot.inference_service), serviceKnown = typeof service.connected === 'boolean';
    const serviceFresh = valid && !state.error && now() - state.serviceReceived <= 1000;
    const serviceOnline = serviceKnown && serviceFresh && service.connected === true;
    ui.overview([
      valid ? state.error ? '连接失败 · 保留历史；过期实测清空' : '已连接' : '遥测不可用 · 等待 ' + SCHEMA, state.error,
      snapshot.runtime_session, counter(snapshot.snapshot_seq), counter(snapshot.generated_at_ns), snapshot.generated_unix_ms,
      !serviceKnown ? 'policy-runner · 旧版状态 · 服务与模型加载状态未知' : !serviceFresh ? 'policy-runner · 不可用 · 连接状态过期' : !serviceOnline ? 'policy-runner · 离线 · 不可用' : 'policy-runner · 已连接',
      serviceOnline ? text(service.instance_id) + ' · PID=' + text(service.pid) : null,
      serviceOnline ? text(service.engine) + ' · ' + text(service.model_contract) : null,
      !serviceOnline ? '未知 · 服务不可用或未报告' : (service.model_loaded === true ? '已加载' : '未加载') + ' · ' + (service.warmup_completed === true ? '预热完成' : '预热未完成'),
      serviceOnline ? service.model_id : null, authority.owner, authority.factory_mc_writable, authority.model_writable, authority.model_blockers, authority.fault
    ]);
    const execution = object(snapshot.execution_identity);
    ui.execution([execution.runtime_session,counter(execution.highest_control_epoch),counter(execution.active_control_epoch),execution.task_id]);
    [jq,iq].forEach((quality, index) => {
      const row = ui.quality[index];
      [fresh(quality,elapsed) ? '新鲜' : '过期 / 未知', milliseconds(age(quality,elapsed)),
        number(quality.measurement_age_ms) === null ? '—' : milliseconds(quality.measurement_age_ms + elapsed),
        quality.measurement_time_verified, counter(quality.source_sequence), quality.frame_id
      ].forEach((value,i) => update(row[i + 1],value));
      ['received_at_ns','source_stamp','source_meas_stamp','measurement_window_ns','timestamp_basis','blockers','source','available_fields'].forEach((key,i) => update(ui.times[i][index + 1],quality[key]));
    });
    ui.diagnostics([snapshot.timestamp_basis ?? diagnostics.timestamp_basis, snapshot.compatibility_profile ?? diagnostics.compatibility_profile,
      diagnostics.sample_time_verified ?? false,diagnostics.blockers,'rad / rad/s','SDK 原始值（单位未验证）']);
    const trace = object(inference.trace), hasInference = typeof trace.inference_sequence === 'string' || inference.completed_at_ns != null;
    ui.inference([
      !hasInference ? serviceOnline && service.model_loaded && service.warmup_completed ? '模型已就绪，等待启动任务（尚未运行）' : serviceKnown && !serviceOnline ? '不可用 · 服务离线或状态过期；尚未运行' : '尚未运行' : inference.status,
      inference.mode, trace.model_package, counter(trace.inference_sequence), counter(trace.task_generation), counter(trace.model_generation),
      milliseconds(inference.inference_ms), counter(inference.completed_at_ns), milliseconds(inference.observation_age_ms), milliseconds(inference.queue_wait_ms), inference.published, inference.error,
      command.stage, counter(command.target_sequence), counter(command.sdk_sequence), counter(object(command.trace).inference_sequence), counter(command.published_at_ns), command.device_reported, command.late, command.sdk_error
    ]);
    const names = joints.order === 'q1_native_22' && Array.isArray(joints.names) && joints.names.length === 22 && joints.names.every(name => typeof name === 'string') && new Set(joints.names).size === 22 ? joints.names : null;
    const measured = ['position_rad','velocity_rad_s','effort_raw','coil_temperature_raw','motor_temperature_raw','motor_voltage_raw'].map(key => fresh(jq,elapsed) && names && Array.isArray(jq.available_fields) && jq.available_fields.includes(key) ? array(joints[key],22) : null);
    ui.joints.forEach((row,index) => {
      update(row[0],names ? names[index] : '—');
      [measured[0]?.[index],goal?.[index],actualCommand?.[index],...measured.slice(1).map(values => values?.[index])].forEach((value,i) => update(row[i + 1],scalar(value)));
    });
    const imuFresh = fresh(iq,elapsed), verified = iq.installation_verified === true;
    [imuFresh ? array(imu.angular_velocity_raw,3) : null,imuFresh ? array(imu.quaternion_wxyz_raw,4) : null,
      imuFresh ? array(imu.linear_acceleration_raw,3) : null,imuFresh && verified ? array(imu.pelvis_quaternion_wxyz,4) : null,
      imuFresh && verified ? array(imu.gyro_pelvis_rad_s,3) : null].forEach((vector,index) => {
        const values = index === 1 || index === 3 ? vector || [null,null,null,null] : [null,...(vector || [null,null,null])];
        values.forEach((value,i) => update(ui.imu[index][i + 1],scalar(value)));
      });
    ui.imuStatus([iq.installation_verified ?? false,imu.covariance_status]);
    const raw = array(inference.raw_action_29,29);
    ui.raw.forEach((row,i) => update(row[1],scalar(raw?.[i])));
    ui.trace([inference.trace,inference.started_at_ns,inference.output_name,inference.input_shapes]);
    ui.commands([published ? command.motor_slots_22 : null,command.trace]);
    const logging = object(snapshot.logging);
    ui.logging([logging.healthy,logging.session_id,logging.queued,logging.queue_capacity,counter(logging.written),counter(logging.dropped),logging.retention_bytes,logging.error,logging.sdk,logging.policy]);
    ui.logDetails([logging,diagnostics]);
  }
  function mount(container, options) {
    options = options || {};
    let stopped = false, timer = null;
    const interval = number(options.intervalMs) !== null && options.intervalMs >= 50 ? options.intervalMs : 200;
    render(container,null);
    const state = views.get(container);
    const meta = document.querySelector('meta[name="blinkmorph-token"]');
    const token = meta && meta.content && !meta.content.startsWith('__') ? meta.content : null;
    let activeController = null;
    async function poll() {
      if (stopped) return;
      let timeout = null;
      activeController = typeof global.AbortController === 'function' ? new global.AbortController() : null;
      try {
        const deadline = new Promise((_,reject) => { timeout = global.setTimeout(() => {
          if (activeController) activeController.abort();
          reject(Error('遥测请求超时（3秒），正在重试'));
        },3000); });
        const request = (async () => {
          const response = await global.fetch('/v1/robots/q1/telemetry', {headers:token ? {'X-BlinkMorph-Token':token} : {},cache:'no-store',...(activeController ? {signal:activeController.signal} : {})});
          if (!response.ok) throw Error('HTTP ' + response.status);
          const snapshot = await response.json();
          if (!snapshot || snapshot.schema !== SCHEMA || snapshot.robot_id !== 'q1') throw Error('遥测数据格式不符，正在重试');
          return snapshot;
        })();
        const snapshot = await Promise.race([request,deadline]);
        if (!stopped) {state.error = null;render(container,snapshot);}
      } catch (error) {
        if (!stopped) {state.error = text(error.message || error);render(container,state.snapshot);}
      } finally {
        if(timeout !== null) global.clearTimeout(timeout);
        activeController = null;
        if (!stopped) timer = global.setTimeout(poll,interval);
      }
    }
    let expiryTimer = null;
    function expire() {if (stopped) return;render(container,state.snapshot);expiryTimer = global.setTimeout(expire,interval);}
    expiryTimer = global.setTimeout(expire,interval);poll();
    return function unmount() {stopped = true;global.clearTimeout(timer);global.clearTimeout(expiryTimer);if(activeController) activeController.abort();};
  }
  global.EdgeQ1Telemetry = {render,mount};
  function autoMount() {
    document.querySelectorAll('[data-q1-telemetry]').forEach(container => {
      if (views.has(container)) return;
      try { mount(container); } catch(error) { container.textContent='遥测组件初始化失败：'+text(error.message || error); }
    });
  }
  // Mount existing panels immediately; do not wait for unrelated deferred scripts.
  autoMount();
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded',autoMount,{once:true});
})(window);

(() => {
  'use strict';
  const names = {'motion.named@1':'预制动作','teleop.full_body@1':'全身遥操','mocap.capture@1':'动捕采集','speech.input@1':'语音输入','speech.output@1':'语音输出','expression.play@1':'表情','gamepad.input@1':'手柄控制'};
  const reasons = {provider_not_implemented:'服务尚未实现',not_verified:'尚未验证',disabled:'未启用',unavailable:'当前不可用',hardware_not_qualified:'真机动作资格未完成',operator_lease_required:'需要当前操作者许可',runtime_fault:'本体或策略存在故障',runtime_protocol_mismatch:'本体服务协议不匹配',feedback_unavailable:'等待有效本体反馈'};
  function render(container, snapshot) {
    if (!container) return;
    if (!Array.isArray(snapshot?.capabilities)) {
      const note=document.createElement('p');note.textContent='暂无法读取能力目录';container.replaceChildren(note);return;
    }
    container.replaceChildren(...snapshot.capabilities.map(item => {
      const row=document.createElement('div');row.className='capability-row';
      const name=document.createElement('strong');name.textContent=names[item.capability?.id] || item.capability?.id || '未知能力';
      const status=document.createElement('p');
      status.textContent=item.effective === true ? '可用' : [...new Set((item.reasons || ['unavailable']).map(code => reasons[code] || code))].join('；');
      row.append(name,status);return row;
    }));
  }
  window.EdgeCapabilities=Object.freeze({render});
})();

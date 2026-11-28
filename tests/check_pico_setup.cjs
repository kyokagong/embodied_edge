// No browser or device required: pin readonly setup/source/draft semantics.
const assert = require('node:assert/strict');
const {snapshot, makeDraft} = require('../console-web/src/components/pico-setup.js');
for (const kind of ['native', 'replay', 'synthetic']) {
  const view = snapshot({schema:'embodied.mocap.state/v1', connected:true, streaming:true,
    source_kind:kind, counters:{accepted:'4'}, frame:{source_kind:kind, packet_sequence:'4',
      device_id:'device', stream_id:'stream', body:{joints:Array(24).fill({})}}});
  assert.equal(view.field_observation_available, kind === 'native');
  assert.match(view.source, kind === 'native' ? /原生/ : /非现场采集/);
  const draft = makeDraft({height_cm:'175'}, {paired:true,vendor:true,sides:true,floor:true,recenter:true}, 'test', view);
  assert.equal(draft.checks.sides, kind === 'native');
  assert.equal(Boolean(draft.observation_evidence), kind === 'native');
  assert.equal(draft.status, 'draft_only');
  assert.equal(draft.verified, false);
  assert.equal(draft.hardware_qualified, false);
}
assert.equal(makeDraft({}, {sides:true}, 'test').checks.sides, false);
assert.equal(snapshot(null).field_observation_available, false);
assert.equal(snapshot({schema:'wrong'}).connection, '接收端不可用');
assert.equal(snapshot({schema:'embodied.mocap.state/v1', connected:true, streaming:true,
  source_kind:'native', frame:{source_kind:'replay',body:{joints:Array(24)}}}).field_observation_available, false);
assert.throws(() => makeDraft({height_cm:'NaN'}, {}, 'test'));
assert.throws(() => makeDraft({notes:'x'.repeat(2001)}, {}, 'test'));
console.log('PASS: PICO setup source identity, readonly status and calibration draft semantics');

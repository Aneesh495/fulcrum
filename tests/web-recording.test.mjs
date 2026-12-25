import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { runInNewContext } from 'node:vm';

const app = readFileSync(new URL('../web/app.js', import.meta.url), 'utf8');
const recording = JSON.parse(readFileSync(new URL('../web/trajectory.json', import.meta.url), 'utf8'));

function load(fetch) {
  const nodes = new Map();
  const controls = [];
  let chartClears = 0;
  const context = new Proxy({}, { get: (target, name) => target[name] ?? (() => {}) });
  const chartContext = new Proxy({ clearRect() { chartClears++; } }, {
    get: (target, name) => target[name] ?? (() => {}),
  });
  const document = {
    getElementById(id) {
      if (!nodes.has(id)) {
        const events = new Map();
        nodes.set(id, {
          value: id === 'scenario-select' ? 'recorded' : '',
          disabled: false, textContent: '',
          getContext: () => id === 'canvas-chart' ? chartContext : context,
          parentElement: { getBoundingClientRect: () => ({ width: 800, height: 500 }) },
          addEventListener: (name, listener) => events.set(name, listener),
          emit(name) { events.get(name)?.({ target: this }); },
          querySelector: () => recordedOption,
        });
      }
      return nodes.get(id);
    },
    querySelectorAll: () => [],
  };
  const recordedOption = { disabled: false };
  runInNewContext(app, {
    document, fetch,
    window: { devicePixelRatio: 1, addEventListener() {} },
    performance: { now: () => 0 },
    requestAnimationFrame: action => controls.push(action),
  });
  return { element: id => document.getElementById(id), controls, recordedOption, chartClears: () => chartClears };
}

test('missing native recording leaves browser illustrations playable', async () => {
  const { element, controls, recordedOption } = load(async () => ({ ok: false, status: 404 }));
  await new Promise(setImmediate);
  assert.equal(element('scenario-select').disabled, false, 'missing asset must not disable other scenarios');
  assert.equal(element('scenario-select').value, 'double_pendulum');
  assert.equal(element('btn-reset').disabled, false);
  assert.equal(recordedOption.disabled, true);
  assert.equal(element('timeline-scrubber').disabled, true);
  assert.match(element('recording-status').textContent, /Native recording unavailable/);
  assert.equal(controls.length, 1);
  element('btn-play').emit('click');
  assert.match(element('btn-play').textContent, /Pause/);
  element('scenario-select').value = 'newtons_cradle';
  element('scenario-select').emit('change');
  assert.match(element('btn-play').textContent, /Play/);
});

test('reset and seek stay locked until the recording request resolves', async () => {
  let release;
  const pending = new Promise(resolve => { release = resolve; });
  const { element } = load(() => pending);
  assert.equal(element('btn-reset').disabled, true);
  assert.equal(element('timeline-scrubber').disabled, true);
  release({ ok: true, json: async () => recording });
  await new Promise(setImmediate);
  assert.equal(element('btn-reset').disabled, false);
  assert.equal(element('timeline-scrubber').disabled, false);
});

test('an empty recording also falls back to an illustration', async () => {
  const { element } = load(async () => ({ ok: true, json: async () => ({ frames: [] }) }));
  await new Promise(setImmediate);
  assert.equal(element('scenario-select').disabled, false);
  assert.equal(element('scenario-select').value, 'double_pendulum');
});

test('the bundled native recording remains the default when available', async () => {
  const { element, controls, recordedOption } = load(async () => ({ ok: true, json: async () => recording }));
  await new Promise(setImmediate);
  assert.equal(element('scenario-select').value, 'recorded');
  assert.equal(recordedOption.disabled, false);
  assert.equal(element('timeline-scrubber').disabled, false);
  assert.equal(element('recording-status').textContent, '');
  assert.equal(element('val-integrator').textContent, recording.metadata.integrator);
  assert.equal(controls.length, 1);
});

test('resuming an exact frame never jumps backwards before time advances', async () => {
  const { element, controls } = load(async () => ({ ok: true, json: async () => recording }));
  await new Promise(setImmediate);
  const seek = element('timeline-scrubber');
  seek.value = 29;
  seek.emit('input');
  assert.equal(seek.value, 29);
  element('btn-play').emit('click');
  controls.shift()(0);
  assert.equal(seek.value, 29, 'first resume frame must preserve the seek position');
  controls.shift()(11);
  assert.equal(seek.value, 30, 'replay still advances after one frame interval');
});

test('an unusable later frame does not make the native replay selectable', async () => {
  const broken = structuredClone(recording);
  broken.frames[29].links = null;
  const { element, controls, recordedOption } = load(async () => ({
    ok: true, json: async () => broken,
  }));
  await new Promise(setImmediate);
  assert.equal(element('scenario-select').value, 'double_pendulum');
  assert.equal(recordedOption.disabled, true);
  assert.equal(element('timeline-scrubber').disabled, true);
  assert.equal(element('btn-play').disabled, false);
  element('btn-play').emit('click');
  controls.shift()(11);
  assert.equal(controls.length, 1, 'illustration still animates');
});

test('seeking to the end of a long recording keeps the chart animating', async () => {
  const long = { ...recording, frames: Array(131072).fill(recording.frames[0]) };
  const { element, controls } = load(async () => ({ ok: true, json: async () => long }));
  await new Promise(setImmediate);
  const seek = element('timeline-scrubber');
  seek.value = seek.max;
  seek.emit('input');
  controls.shift()(0);
  assert.equal(seek.value, 131071);
  assert.equal(controls.length, 1);
});

test('the timeline starts at the first timestamp in a trimmed recording', async () => {
  const trimmed = { ...recording, frames: recording.frames.slice(10) };
  const { element } = load(async () => ({ ok: true, json: async () => trimmed }));
  await new Promise(setImmediate);
  const first = trimmed.frames[0].time;
  const last = trimmed.frames.at(-1).time;
  assert.ok(first > 0);
  assert.equal(element('scrubber-time-start').textContent, first.toFixed(2) + 's');
  assert.equal(element('scrubber-time-end').textContent, last.toFixed(2) + 's');
  assert.equal(element('timeline-scrubber').value, 0);
  element('scenario-select').value = 'double_pendulum';
  element('scenario-select').emit('change');
  assert.equal(element('scrubber-time-start').textContent, '');
});

test('paused recording redraws its chart only when the visible data changes', async () => {
  const { element, controls, chartClears } = load(async () => ({
    ok: true, json: async () => recording,
  }));
  await new Promise(setImmediate);
  const seek = element('timeline-scrubber');
  seek.value = 29;
  seek.emit('input');
  controls.shift()(0);
  assert.equal(chartClears(), 1);
  for (let frame = 1; frame <= 60; frame++) controls.shift()(frame * 16);
  assert.equal(chartClears(), 1, 'paused animation must not repaint an unchanged chart');
  seek.value = 30;
  seek.emit('input');
  controls.shift()(976);
  assert.equal(chartClears(), 2, 'seeking paints changed history once');
  element('btn-reset').emit('click');
  controls.shift()(992);
  assert.equal(chartClears(), 3, 'reset clears the previously drawn chart');
  element('scenario-select').value = 'double_pendulum';
  element('scenario-select').emit('change');
  controls.shift()(1008);
  assert.equal(chartClears(), 4, 'switch clears the recorded chart');
  element('btn-play').emit('click');
  controls.shift()(1024);
  controls.shift()(1040);
  assert.equal(chartClears(), 6, 'live energy updates still repaint');
});

test('recordings with a backwards timestamp fall back to an illustration', async () => {
  const broken = structuredClone(recording);
  broken.frames[29].time = broken.frames[28].time - 1;
  const { element, recordedOption } = load(async () => ({ ok: true, json: async () => broken }));
  await new Promise(setImmediate);
  assert.equal(element('scenario-select').value, 'double_pendulum');
  assert.equal(recordedOption.disabled, true);
});

test('irregular recorded timestamps drive playback rather than the metadata nominal interval', async () => {
  const irregular = { ...recording, frames: recording.frames.slice(0,3).map((frame,index) => ({
    ...frame, time: [10,10.25,11][index],
  })) };
  const { element, controls } = load(async () => ({ ok: true, json: async () => irregular }));
  await new Promise(setImmediate);
  const seek = element('timeline-scrubber');
  element('btn-play').emit('click');
  controls.shift()(0);
  controls.shift()(50);
  assert.equal(seek.value, 0, 'nominal dt must not advance before the next recorded timestamp');
  for (let i=2;i<=6;i++) controls.shift()(i*50);
  assert.equal(seek.value, 1);
  assert.match(element('val-time').textContent, /10\.250/);
});

test('replay button recognizes end of recording regardless of DOM string coercion', async () => {
  const { element } = load(async () => ({ ok: true, json: async () => recording }));
  await new Promise(setImmediate);
  const seek = element('timeline-scrubber');
  seek.value = String(seek.max);
  seek.emit('input');
  // Real range elements expose strings, while setting max in the test
  // creates a number; the endpoint check must compare numeric positions.
  seek.value = String(seek.max);
  element('btn-play').emit('click');
  assert.equal(seek.value, 0);
});

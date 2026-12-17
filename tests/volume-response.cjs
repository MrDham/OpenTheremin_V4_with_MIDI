'use strict';

const assert = require('node:assert/strict');

// CPU cycles between oscillator transitions, not UART or sample-clock ticks.
// Repeat the same large steps and fixed periods used for the fork benchmark.
const steps = Array.from({length: 8}, (_, i) => 150 + 47 * i);
const levels = [6720, 7100, 7500, 7880, 8280, 8700, 9100, 9480, 9880, 10280];
const fine = [5300, 6350, 5300, 7588, 7620, 7652, 7684, 7652, 7620, 7588, 11400, 5300, 11400];
const holdStart = 550;
const fineStart = holdStart + levels.length * 125;
const muteMs = fineStart + fine.length * 90;

function makeVolumePlan(cyclesPerMs) {
  const events = [];
  function add(ms, pitch, volume) {
    events.push({cycle: ms * cyclesPerMs, pitchHalfPeriod: pitch, volumeHalfPeriod: volume});
  }
  add(0, 10000, 7600);
  steps.forEach((ms, i) => add(ms, i % 2 ? 10000 : 8500, i % 2 ? 7600 : 10000));
  levels.forEach((period, i) => add(holdStart + 125 * i, 9582, period));
  fine.forEach((period, i) => add(fineStart + 90 * i, 9582, period));
  return events;
}

function analyzeVolume(messages, cyclesPerMs, instrument, muted) {
  const volume = messages.filter(m => m.status === 0xb1 && m.data[0] === 7);
  const valueAt = ms => volume.findLast(m => m.cycle < ms * cyclesPerMs).data[1];
  assert(volume.length, 'Missing CC7 stream');
  const responseMs = steps.map((ms, i) => {
    const across = value => i % 2 ? value <= 77 : value >= 77;
    assert(!across(valueAt(ms)), 'The previous step must have settled');
    const hit = volume.find(m => m.cycle >= ms * cyclesPerMs && across(m.data[1]));
    assert(hit, 'Missing CC7 midpoint crossing');
    // AVR8js timestamps the UART write. Allow one final 8N1 byte at 31,250 baud.
    const delay = (hit.endCycle + 5120) / cyclesPerMs - ms;
    assert(delay < 14, 'CC7 midpoint missed three scheduler windows plus serialization');
    return delay;
  });
  let changes = 0;
  let noisyHolds = 0;
  levels.forEach((_, i) => {
    const ms = holdStart + 125 * i;
    const updates = volume.filter(m => m.cycle >= (ms + 55) * cyclesPerMs
      && m.cycle < (ms + 125) * cyclesPerMs);
    const values = [valueAt(ms + 55), ...updates.map(m => m.data[1])];
    const span = Math.max(...values) - Math.min(...values);
    assert(span <= (muted ? 1 : 2), 'Excessive movement during a fixed hold');
    if (span) noisyHolds++;
    changes += updates.length;
  });
  const settled = fine.map((_, i) => valueAt(fineStart + (i + 1) * 90));
  assert.equal(settled[0], 0);
  assert.equal(settled[2], 0);
  assert.deepEqual(settled.slice(-3), [127, 0, 127], 'Endpoints must remain reachable');
  if (muted) {
    assert.equal(settled[1], 1, 'Do not suppress an intentional soft opening');
    assert.deepEqual(settled.slice(3, 10), [39, 40, 41, 42, 41, 40, 39],
      'Sustained single-unit gestures must work in both directions');
  } else {
    assert(settled[6] >= settled[3] + 2 && settled[6] >= settled[9] + 2,
      'Small gestures must survive the audio-on capture jitter');
  }
  if (instrument) {
    const attacks = messages.filter(m => m.status === 0x91 && m.data[1] > 0
      && m.cycle >= (fineStart + 90) * cyclesPerMs && m.cycle < (fineStart + 180) * cyclesPerMs);
    assert(attacks.length, 'Expected a quiet Note On');
    for (const note of attacks) {
      assert(volume.findLast(m => m.cycle < note.cycle).data[1] > 0,
        'Quiet Note On must not start behind a stale CC7 zero');
    }
  }
  assert.deepEqual(messages.slice(-2).map(m => [m.status, ...m.data]),
    [[0xb1, 123, 0], [0xb1, 120, 0]], 'Mute must finish with both channel shutdown messages');
  return {responseMs, changes, noisyHolds, settled};
}

function checkVolumeRuns(traces, muted) {
  const metrics = traces.map(t => t.volumeMetrics);
  const responses = metrics.flatMap(t => t.responseMs).sort((a, b) => a - b);
  const half = responses.length / 2;
  const median = (responses[half - 1] + responses[half]) / 2;
  const p95 = responses[Math.ceil(0.95 * responses.length) - 1];
  const changes = metrics.reduce((n, t) => n + t.changes, 0);
  const holds = traces.length * levels.length;
  console.log(JSON.stringify({summary: 'CC7 steps and holds', median, p95, holds, changes,
    noisyHolds: metrics.reduce((n, t) => n + t.noisyHolds, 0),
    peakCycles: Math.max(...traces.map(t => t.maxEdgeToReturn))}));
  // Guard against large regressions, not exact phase- or compiler-dependent counts.
  assert(median < 8.5 && p95 < 12, 'Simultaneous motion delayed CC7 excessively');
  assert(changes < holds * (muted ? 0.75 : 4), 'Excessive CC7 traffic at rest');
}

module.exports = {makeVolumePlan, analyzeVolume, checkVolumeRuns, muteMs};

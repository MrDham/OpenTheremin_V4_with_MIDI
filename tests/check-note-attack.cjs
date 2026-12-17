'use strict';

const assert = require('node:assert/strict');

// Exercise both 14-bit assignments with the same saved synth setup.
const profiles = Object.freeze({synth16: 16, synth17: 17});
const openings = [150, 280, 410, 540, 670];
const openMs = 65;

function pitchHalfPeriod(ms, phase) {
  // Sweep the pitch transition from 2 ms before to 4 ms after the loop opens.
  const transitions = openings.filter(start => ms >= start + phase - 2).length;
  return transitions % 2 ? 8400 : 10000;
}

function volumeHalfPeriod(ms, high) {
  // One extra cycle every other edge varies the phase relative to INT1.
  const open = openings.some(start => ms >= start && ms < start + openMs);
  return (open ? 7120 : 5300) + Number(high);
}

function check(timelines, lifecycle, cyclesPerMs, phase, rodCc) {
  const label = 'CC' + rodCc + '/' + (rodCc + 32) + ' phase ' + phase;
  assert.equal(lifecycle.panicCount, 1, label + ' expected a single mute panic');
  assert.equal(lifecycle.freshNotes.length, openings.length, label + ' expected five fresh notes');
  assert(timelines.rod.length > 0, label + ' missing paired rod updates');
  for (const [i, note] of lifecycle.freshNotes.entries()) {
    const start = openings[i] * cyclesPerMs;
    const end = (openings[i] + openMs) * cyclesPerMs;
    const attack = label + ' at ' + openings[i] + ' ms';
    assert(note.cycle >= start && note.cycle < end, attack + ' missing synchronized Note On');
    const before = timelines.loop.findLast(cc => cc.cycle < start);
    assert.equal(before?.value, 0, attack + ' must begin at zero CC7');
    // With six bytes reserved for bend and Note On, a rod pair can use the
    // entire remaining budget. A later CC7 cannot repair a silent attack.
    const volume = timelines.loop.findLast(cc => cc.endCycle < note.cycle);
    assert(volume?.value > 0 && volume.cycle >= start, attack + ' Note On preceded positive CC7');
  }
  return {attacks: lifecycle.freshNotes.length, pairs: timelines.rod.length};
}

module.exports = {profiles, pitchHalfPeriod, volumeHalfPeriod, check};

// Compile the Uno sketch with the boot profile and transport under test.
// From the repo root, install the pinned test dependency and run (Node.js 20.19+):
//   npm --prefix tests ci
//   node tests/check-midi.cjs path/to/instrument/Open_Theremin_V4.ino.hex 31250 --instrument
//   node tests/check-midi.cjs path/to/instrument/Open_Theremin_V4.ino.hex 31250 --instrument --saved-controller
//   node tests/check-midi.cjs path/to/controller/Open_Theremin_V4.ino.hex 31250
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --saved
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --corrupt
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --legacy
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --wrap
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --cal-valid
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --cal-legacy
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --cal-invalid-legacy
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --sweep
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --saved --channel-change
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --loop-reassign
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --rod-reassign
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --variable-length --aftertouch-toggle
//   node tests/check-midi.cjs path/to/audio/Open_Theremin_V4.ino.hex 31250 --audio-enabled --audio-play
//   node tests/check-midi.cjs path/to/controller/Open_Theremin_V4.ino.hex 31250 --stress-default
//   node tests/check-midi.cjs path/to/native-din/Open_Theremin_V4.ino.hex 31250 --saved --variable-length --stress-expressive
//   node tests/check-midi.cjs path/to/instrument/Open_Theremin_V4.ino.hex 31250 --instrument --note-attack
// The unmodified sketch uses --instrument (audio and variable-length MIDI).
// With no flags the harness expects the opt-in controller. The sweep compares 16
// oscillator and button phases with fresh and saved synth settings.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const avr = require('avr8js');
const noteAttack = require('./check-note-attack.cjs');
const volumeTest = require('./volume-response.cjs');

const cpuHz = 16000000;
const cyclesPerMs = cpuHz / 1000;
const samplePeriod = 512;
const settingsMagic = 0x324d544f;
const settingsVersion = 2;
const settingsPayloadSize = 15;
const settingsRecordSize = 25;
const settingsSlotA = 32;
const settingsSlotB = 64;
const calibrationMagic = 0x3143544f;
const calibrationVersion = 1;
const calibrationPayloadSize = 12;
const calibrationRecordSize = 22;
const calibrationSlotA = 96;
const calibrationSlotB = 128;
const calibrationDacMax = 4095;
const calibrationPeriodMin = 18824;
const calibrationPeriodMax = 29090;
const adcReferenceVoltage = 5;
const midiSchedulerTicks = 141;
const schedulerWindowCycles = midiSchedulerTicks * samplePeriod;
const stressDurationMs = 1120;

const scenarios = Object.freeze({
  noteAttack: Object.freeze({durationMs: 875, mute: true, muteMs: 825, events: []}),
  volume: Object.freeze({
    durationMs: volumeTest.muteMs + 50, mute: true, muteMs: volumeTest.muteMs, events: [],
  }),
  baseline: Object.freeze({durationMs: 126, mute: true, events: []}),
  audio: Object.freeze({
    durationMs: 960,
    mute: true,
    muteMs: 900,
    // The input clock continues after PD2 stops. Use the real lower-row menu.
    events: Object.freeze([
      {ms: 285, channel: 6, raw: 64},
      {ms: 295, channel: 7, raw: 64},   // -1 octave
      {ms: 355, channel: 7, raw: 960},  // +1 octave
      {ms: 415, channel: 7, raw: 512},  // center
      {ms: 470, channel: 6, raw: 192},  // timbre
      ...Array.from({length: 8}, (_, i) => ({ms: 480 + i * 48, channel: 7, raw: i * 128 + 64})),
    ]),
  }),
  channelChange: Object.freeze({
    durationMs: 330,
    mute: false,
    // Select the channel menu at the final count of sector 2, then cross the
    // boundary by one count while moving the value pot. Selection must remain
    // latched to channel rather than accidentally changing Note Lifecycle.
    events: Object.freeze([
      Object.freeze({ms: 220, channel: 6, raw: 383}),
      Object.freeze({ms: 228, channel: 6, raw: 384}),
      // Let ADC conversion observe the one-count boundary crossing before the
      // value pot moves. Buggy raw-sector dispatch will now deterministically
      // enter Note Lifecycle instead of the latched Channel menu.
      Object.freeze({ms: 236, channel: 7, raw: 352}), // Internal channel 5 / MIDI channel 6.
    ]),
  }),
  loopReassign: Object.freeze({
    durationMs: 270,
    mute: false,
    events: Object.freeze([
      Object.freeze({ms: 220, channel: 6, raw: 960}), // Loop CC menu, sector 7.
      Object.freeze({ms: 228, channel: 7, raw: 192}), // CC1 Modulation.
    ]),
  }),
  rodReassign: Object.freeze({
    durationMs: 270,
    mute: false,
    events: Object.freeze([
      Object.freeze({ms: 220, channel: 6, raw: 832}), // Rod CC menu, sector 6.
      Object.freeze({ms: 228, channel: 7, raw: 448}), // Paired CC16/48.
    ]),
  }),
  aftertouchToggle: Object.freeze({
    durationMs: 290,
    mute: false,
    events: Object.freeze([
      Object.freeze({ms: 220, channel: 6, raw: 448}), // Note Lifecycle menu, sector 3.
      Object.freeze({ms: 228, channel: 7, raw: 576}), // Enable only Channel Pressure.
      Object.freeze({ms: 245, channel: 7, raw: 0}), // Disable and explicitly release pressure.
    ]),
  }),
  schedulerStress: Object.freeze({
    durationMs: stressDurationMs,
    mute: false,
    stress: true,
    events: Object.freeze([]),
  }),
});

function adcVoltage(raw) {
  assert(Number.isInteger(raw) && raw >= 0 && raw <= 1023, 'ADC stimulus must be 10-bit');
  return raw * adcReferenceVoltage / 1023;
}

function settingsCrc16(data) {
  let crc = 0xffff;
  for (const value of data) {
    crc ^= value << 8;
    for (let bit = 0; bit < 8; bit++) {
      crc = ((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1) & 0xffff;
    }
  }
  return crc;
}

function makeSettingsRecord(settings, sequence) {
  const record = Buffer.alloc(settingsRecordSize);
  record.writeUInt32LE(settingsMagic, 0);
  record[4] = settingsVersion;
  record[5] = settingsPayloadSize;
  record.writeUInt16LE(sequence, 6);
  record.set([
    settings.registerValue, settings.wavetable, settings.channel,
    settings.bendRange, settings.trigger, settings.aftertouch,
    settings.legato, settings.pitchBend, settings.loopCc,
    settings.rodCc, settings.rodCcLow,
  ], 8);
  record.writeUInt32LE(settings.rodScale, 19);
  record.writeUInt16LE(settingsCrc16(record.subarray(4, 23)), 23);
  return record;
}

function updateSettingsRecordCrc(record) {
  record.writeUInt16LE(settingsCrc16(record.subarray(4, 23)), 23);
  return record;
}

function makeCalibrationRecord(calibration, sequence) {
  const record = Buffer.alloc(calibrationRecordSize);
  record.writeUInt32LE(calibrationMagic, 0);
  record[4] = calibrationVersion;
  record[5] = calibrationPayloadSize;
  record.writeUInt16LE(sequence, 6);
  record.writeUInt16LE(calibration.pitchDac, 8);
  record.writeUInt16LE(calibration.volumeDac, 10);
  record.writeUInt32LE(calibration.pitchPeriod, 12);
  record.writeUInt32LE(calibration.volumePeriod, 16);
  record.writeUInt16LE(settingsCrc16(record.subarray(4, 20)), 20);
  return record;
}

function updateCalibrationRecordCrc(record) {
  record.writeUInt16LE(settingsCrc16(record.subarray(4, 20)), 20);
  return record;
}

function writeLegacyCalibration(memory, calibration) {
  const legacy = Buffer.alloc(calibrationPayloadSize);
  legacy.writeInt16LE(calibration.pitchDac, 0);
  legacy.writeInt16LE(calibration.volumeDac, 2);
  legacy.writeInt32LE(calibration.pitchPeriod, 4);
  legacy.writeInt32LE(calibration.volumePeriod, 8);
  memory.set(legacy, 0);
}

function calibrationRecordIsValid(memory, address) {
  const record = Buffer.from(memory.slice(address, address + calibrationRecordSize));
  if (record.readUInt32LE(0) !== calibrationMagic
      || record[4] !== calibrationVersion
      || record[5] !== calibrationPayloadSize
      || record.readUInt16LE(20) !== settingsCrc16(record.subarray(4, 20))) {
    return false;
  }
  const pitchDac = record.readUInt16LE(8);
  const volumeDac = record.readUInt16LE(10);
  const pitchPeriod = record.readUInt32LE(12);
  const volumePeriod = record.readUInt32LE(16);
  return pitchDac <= calibrationDacMax && volumeDac <= calibrationDacMax
    && pitchPeriod >= calibrationPeriodMin && pitchPeriod <= calibrationPeriodMax
    && volumePeriod >= calibrationPeriodMin && volumePeriod <= calibrationPeriodMax;
}

function calibrationPayloadFromRecord(memory, address) {
  const record = Buffer.from(memory.slice(address, address + calibrationRecordSize));
  return {
    pitchDac: record.readUInt16LE(8),
    volumeDac: record.readUInt16LE(10),
    pitchPeriod: record.readUInt32LE(12),
    volumePeriod: record.readUInt32LE(16),
  };
}

const instrumentSettings = Object.freeze({
  registerValue: 2, wavetable: 0, channel: 1, bendRange: 48, trigger: 0,
  aftertouch: 1, legato: 1, pitchBend: 1,
  loopCc: 7, rodCc: 255, rodCcLow: 255, rodScale: 128,
});

const controllerSettings = Object.freeze({
  ...instrumentSettings, trigger: 127, aftertouch: 0, legato: 0, pitchBend: 0, rodCc: 18,
});

const savedSettings = Object.freeze({
  registerValue: 2, wavetable: 0, channel: 2, bendRange: 2, trigger: 10,
  aftertouch: 1, legato: 1, pitchBend: 1,
  loopCc: 11, rodCc: 16, rodCcLow: 48, rodScale: 128,
});

const newerSettings = Object.freeze({
  registerValue: 1, wavetable: 3, channel: 3, bendRange: 12, trigger: 8,
  aftertouch: 1, legato: 1, pitchBend: 1,
  loopCc: 74, rodCc: 17, rodCcLow: 49, rodScale: 96,
});

const defaultCalibration = Object.freeze({
  pitchDac: 2048, volumeDac: 2048, pitchPeriod: 22857, volumePeriod: 22857,
});

const savedCalibration = Object.freeze({
  // Inclusive semantic boundaries must remain usable records.
  pitchDac: 0, volumeDac: calibrationDacMax,
  pitchPeriod: calibrationPeriodMin, volumePeriod: calibrationPeriodMax,
});

const newerCalibration = Object.freeze({
  pitchDac: 3210, volumeDac: 987, pitchPeriod: 26000, volumePeriod: 20000,
});

const legacyCalibration = Object.freeze({
  pitchDac: 1111, volumeDac: 2222, pitchPeriod: 22000, volumePeriod: 24000,
});

function loadUnoFlash(path) {
  const flash = new Uint8Array(32768).fill(0xff);
  let base = 0;
  for (const line of fs.readFileSync(path, 'ascii').trim().split(/\r?\n/)) {
    assert.match(line, /^:[a-f\d]+$/i);
    const record = Buffer.from(line.slice(1), 'hex');
    assert.equal(record.length, record[0] + 5, 'Incomplete Intel HEX record');
    assert.equal(record.reduce((sum, value) => sum + value, 0) & 255, 0, 'Intel HEX checksum');
    const type = record[3];
    if (type === 1) break;
    if (type === 2 || type === 4) {
      base = record.readUInt16BE(4) * (type === 2 ? 16 : 65536);
    } else if (type === 0) {
      flash.set(record.subarray(4, -1), base + record.readUInt16BE(1));
    }
  }
  return new Uint16Array(flash.buffer);
}

function decodeMessages(bytes) {
  const messages = [];
  for (let i = 0; i < bytes.length;) {
    const first = bytes[i++];
    const {cycle, value: status} = first;
    assert(status >= 0x80 && status < 0xf0, 'Expected a MIDI channel status');
    const type = status >> 4;
    const length = type === 12 || type === 13 ? 1 : 2;
    const dataBytes = bytes.slice(i, i + length);
    const data = dataBytes.map(byte => byte.value);
    assert.equal(dataBytes.length, length, 'Incomplete MIDI message');
    assert(data.every(value => value < 128), 'Invalid MIDI data byte');
    messages.push({
      cycle,
      endCycle: dataBytes.at(-1).cycle,
      byteCount: length + 1,
      status,
      data,
    });
    i += length;
  }
  return messages;
}

function messageBytes(message) {
  return [message.status, ...message.data];
}

function findMessageSequence(messages, expected, fromCycle = 0) {
  for (let i = 0; i <= messages.length - expected.length; i++) {
    if (messages[i].cycle < fromCycle) continue;
    if (expected.every((bytes, offset) => {
      const actual = messageBytes(messages[i + offset]);
      return actual.length === bytes.length
        && actual.every((value, index) => value === bytes[index]);
    })) {
      return i;
    }
  }
  return -1;
}

function assertControllerSnapshot(messages, oldCc, newCc, changeCycle, label) {
  const oldMessages = messages.filter(message => message.cycle < changeCycle
    && (message.status & 0xf0) === 0xb0 && message.data[0] === oldCc);
  const newMessages = messages.filter(message => message.cycle >= changeCycle
    && (message.status & 0xf0) === 0xb0 && message.data[0] === newCc);
  assert(oldMessages.length, `${label}: missing original controller traffic`);
  assert(newMessages.length, `${label}: reassignment must publish the current value`);
  const previous = oldMessages.at(-1);
  const snapshot = newMessages[0];
  assert.equal(snapshot.data[1], previous.data[1],
    `${label}: the first value on the new CC must snapshot the stationary hand`);
  assert(snapshot.cycle - changeCycle < 20 * cyclesPerMs,
    `${label}: current value must be published promptly after reassignment`);
}

function assertPairedControllerSnapshot(messages, oldCc, msbCc, lsbCc, changeCycle, label) {
  const oldMessages = messages.filter(message => message.cycle < changeCycle
    && (message.status & 0xf0) === 0xb0 && message.data[0] === oldCc);
  assert(oldMessages.length, `${label}: missing original controller traffic`);
  const msbIndex = messages.findIndex(message => message.cycle >= changeCycle
    && (message.status & 0xf0) === 0xb0 && message.data[0] === msbCc);
  assert(msbIndex >= 0, `${label}: reassignment must publish the current MSB`);
  const msb = messages[msbIndex];
  const lsb = messages[msbIndex + 1];
  assert(lsb, `${label}: paired LSB is missing`);
  assert.equal(lsb.status, msb.status, `${label}: paired CCs must use the same channel`);
  assert.equal(lsb.data[0], lsbCc,
    `${label}: the LSB must immediately follow the MSB without interleaving`);
  assert.equal(msb.data[1], oldMessages.at(-1).data[1],
    `${label}: the new MSB must snapshot the stationary rod value`);
  assert(msb.cycle - changeCycle < 20 * cyclesPerMs,
    `${label}: paired current value must be published promptly after reassignment`);
}

function makeStressPlan(phase) {
  const cycles = milliseconds => milliseconds * cyclesPerMs;
  const resting = Object.freeze({pitchHalfPeriod: 6800, volumeHalfPeriod: 9800});
  const approach = Object.freeze({pitchHalfPeriod: 8200, volumeHalfPeriod: 3500});
  const probes = [
    {ms: 180, pitchHalfPeriod: 5600, volumeHalfPeriod: 8000, noteActive: true},
    {ms: 240, pitchHalfPeriod: 7800, volumeHalfPeriod: 10800, noteActive: true},
    {ms: 300, pitchHalfPeriod: 6200, volumeHalfPeriod: 7200, noteActive: true},
    {ms: 360, pitchHalfPeriod: 8200, volumeHalfPeriod: 10200, noteActive: true},
    {ms: 420, pitchHalfPeriod: 5400, volumeHalfPeriod: 3500, noteActive: false},
    {ms: 480, ...resting, noteActive: true},
  ].map(event => ({...event, cycle: cycles(event.ms)}));

  const pitchPattern = [5200, 7600, 6000, 8200, 5600, 7000];
  const volumePattern = [7000, 10800, 8200, 10000, 7600, 10400];
  const rapidStartMs = 540;
  const rapidEndMs = 720;
  const rapidEvents = [];
  for (let ms = rapidStartMs; ms < rapidEndMs; ++ms) {
    const index = ms - rapidStartMs + phase;
    rapidEvents.push({
      ms,
      cycle: cycles(ms),
      pitchHalfPeriod: pitchPattern[index % pitchPattern.length],
      volumeHalfPeriod: volumePattern[(index * 5) % volumePattern.length],
      rapid: true,
    });
  }

  const finalStateMs = 900;
  const periodEvents = [{
    ms: 40,
    cycle: cycles(40),
    ...resting,
  }, ...probes, ...rapidEvents, {
    ms: 880,
    cycle: cycles(880),
    ...approach,
  }, {
    ms: finalStateMs,
    cycle: cycles(finalStateMs),
    ...resting,
    final: true,
  }];
  const buttonOffset = (phase * 83) % samplePeriod;
  const buttonIntervals = [
    {start: cycles(740) + buttonOffset, end: cycles(748) + buttonOffset},
    {start: cycles(800) + buttonOffset, end: cycles(808) + buttonOffset},
  ];
  return {
    approach,
    resting,
    probes,
    periodEvents,
    rapidStartCycle: cycles(rapidStartMs),
    rapidEndCycle: cycles(rapidEndMs),
    rapidEventCount: rapidEvents.length,
    finalStateCycle: cycles(finalStateMs),
    buttonIntervals,
    phaseSignature: [
      256 + (phase * 37) % 512,
      3500 + (phase * 971) % 9000,
      7100 + (phase * 1229) % 7500,
      buttonOffset,
    ].join(':'),
  };
}

function panicSequenceAt(messages, index) {
  const noteOff = messages[index];
  const allNotesOff = messages[index + 1];
  const allSoundOff = messages[index + 2];
  if (!noteOff || !allNotesOff || !allSoundOff) return false;
  const channel = noteOff.status & 0x0f;
  return (noteOff.status & 0xf0) === 0x90 && noteOff.data[1] === 0
    && allNotesOff.status === (0xb0 | channel)
    && allNotesOff.data[0] === 123 && allNotesOff.data[1] === 0
    && allSoundOff.status === (0xb0 | channel)
    && allSoundOff.data[0] === 120 && allSoundOff.data[1] === 0;
}

function splitMidiBursts(messages, charCycles) {
  const bursts = [];
  let current = null;
  const finish = () => {
    if (current) bursts.push(current);
    current = null;
  };
  const append = message => {
    if (!current) {
      current = {
        kind: 'scheduled',
        firstCycle: message.cycle,
        endCycle: message.endCycle,
        byteCount: 0,
        messages: [],
      };
    }
    current.messages.push(message);
    current.byteCount += message.byteCount;
    current.endCycle = message.endCycle;
  };

  for (let index = 0; index < messages.length;) {
    if (panicSequenceAt(messages, index)) {
      finish();
      const panicMessages = messages.slice(index, index + 3);
      bursts.push({
        kind: 'panic',
        firstCycle: panicMessages[0].cycle,
        endCycle: panicMessages.at(-1).endCycle,
        byteCount: panicMessages.reduce((sum, message) => sum + message.byteCount, 0),
        messages: panicMessages,
      });
      index += 3;
      continue;
    }
    const message = messages[index++];
    if (current && message.cycle - current.endCycle > 2 * charCycles) finish();
    append(message);
  }
  finish();
  return bursts;
}

function buildControllerTimelines(messages, settings, threeByteOnly) {
  const channel = settings ? settings.channel : 1;
  const loopCc = settings ? settings.loopCc : 7;
  const rodCc = settings ? settings.rodCc : 18;
  const rodCcLow = settings ? settings.rodCcLow : 255;
  const timelines = {
    loop: messages.filter(message => message.status === (0xb0 | channel)
      && message.data[0] === loopCc)
      .map(message => ({cycle: message.cycle, endCycle: message.endCycle,
        value: message.data[1]})),
    rod: [],
  };

  for (let index = 0; index < messages.length; ++index) {
    const message = messages[index];
    if (message.status !== (0xb0 | channel) || message.data[0] !== rodCc) continue;
    if (rodCcLow < 128) {
      const low = messages[index + 1];
      assert(low, 'Paired rod CC is missing its LSB message');
      assert.equal(low.status, message.status, 'Paired rod CC channel changed between bytes');
      assert.equal(low.data[0], rodCcLow, 'Paired rod CC LSB must immediately follow its MSB');
      timelines.rod.push({
        cycle: message.cycle,
        endCycle: low.endCycle,
        value: (message.data[1] << 7) | low.data[1],
      });
    } else {
      timelines.rod.push({cycle: message.cycle, endCycle: message.endCycle,
        value: message.data[1]});
    }
  }
  if (rodCcLow < 128) {
    for (let index = 0; index < messages.length; ++index) {
      const message = messages[index];
      if (message.status === (0xb0 | channel) && message.data[0] === rodCcLow) {
        const previous = messages[index - 1];
        assert(previous && previous.status === message.status && previous.data[0] === rodCc,
          'Paired rod CC LSB was emitted without its immediately preceding MSB');
      }
    }
  }
  if (settings && settings.aftertouch === 1 && !threeByteOnly) {
    timelines.pressure = messages.filter(message => message.status === (0xd0 | channel))
      .map(message => ({cycle: message.cycle, endCycle: message.endCycle,
        value: message.data[0]}));
  }
  if (settings && settings.pitchBend === 1) {
    timelines.bend = messages.filter(message => message.status === (0xe0 | channel))
      .map(message => ({cycle: message.cycle, endCycle: message.endCycle,
        value: message.data[0] | (message.data[1] << 7)}));
  }
  return timelines;
}

function assertLifecycleOrdering(messages, expectedChannel, charCycles) {
  const freshNotes = [];
  let activeNote = null;
  let noteStarts = 0;
  let legatoTransitions = 0;
  let panicCount = 0;
  for (let index = 0; index < messages.length;) {
    if (panicSequenceAt(messages, index)) {
      const noteOff = messages[index];
      assert.equal(noteOff.status & 0x0f, expectedChannel,
        'Panic must use the active MIDI channel');
      if (activeNote !== null) assert.equal(noteOff.data[0], activeNote,
        'Panic must release the active note');
      activeNote = null;
      panicCount++;
      index += 3;
      continue;
    }

    const message = messages[index];
    const positiveNote = (message.status & 0xf0) === 0x90 && message.data[1] > 0;
    if (positiveNote) {
      assert.fail('Positive Note On was not immediately preceded by its pitch bend');
    }
    if ((message.status & 0xf0) === 0xe0) {
      const noteOn = messages[index + 1];
      if (noteOn && (noteOn.status & 0xf0) === 0x90 && noteOn.data[1] > 0
          && noteOn.status === (0x90 | expectedChannel)
          && noteOn.cycle - message.endCycle <= 2 * charCycles) {
        const possibleRelease = messages[index + 2];
        const legato = possibleRelease
          && possibleRelease.status === noteOn.status && possibleRelease.data[1] === 0
          && possibleRelease.cycle - noteOn.endCycle <= 2 * charCycles;
        if (legato) {
          assert(activeNote !== null, 'Legato transition requires an active prior note');
          assert.equal(possibleRelease.data[0], activeNote,
            'Legato must release the previously active note');
          activeNote = noteOn.data[0];
          legatoTransitions++;
          noteStarts++;
          index += 3;
          continue;
        }
        assert.equal(activeNote, null, 'Fresh Note On cannot overlap an active note');
        freshNotes.push(noteOn);
        activeNote = noteOn.data[0];
        noteStarts++;
        index += 2;
        continue;
      }
    }
    if ((message.status & 0xf0) === 0x90 && message.data[1] === 0) {
      assert(activeNote !== null, 'Standalone Note Off has no active note');
      assert.equal(message.data[0], activeNote, 'Standalone Note Off released the wrong note');
      activeNote = null;
    }
    index++;
  }
  // The stress scenario resumes playing after panic. Its capture can end mid-note.
  return {noteStarts, legatoTransitions, panicCount, freshNotes, activeNote};
}

function lastTimelineValue(timeline, predicate) {
  const matches = timeline.filter(predicate);
  assert(matches.length, 'Controller timeline is missing a required observation');
  return matches.at(-1);
}

function analyzeSchedulerStress(messages, plan, settings, threeByteOnly, nominalBaud) {
  const charCycles = Math.round(cpuHz * 10 / nominalBaud);
  const bursts = splitMidiBursts(messages, charCycles);
  assert(bursts.length, 'Scheduler stress emitted no MIDI bursts');
  for (const burst of bursts) {
    if (burst.kind === 'panic') {
      assert.equal(burst.byteCount, 9, 'Panic must remain one complete nine-byte transaction');
    } else {
      assert(burst.byteCount <= 12,
        `Scheduled MIDI burst exceeded 12 bytes: ${burst.byteCount}`);
    }
  }

  const expectedChannel = settings ? settings.channel : 1;
  const lifecycle = assertLifecycleOrdering(messages, expectedChannel, charCycles);
  assert(lifecycle.panicCount >= 1, 'Stress must exercise a complete panic transaction');
  if (settings) {
    assert(lifecycle.noteStarts >= 2, 'Expressive stress must restart notes after lifecycle changes');
    assert(lifecycle.legatoTransitions >= 1, 'Expressive stress must exercise legato ordering');
  }

  let rodReservationDeferrals = 0;
  if (settings && settings.rodCcLow < 128) {
    const findLegato = burst => {
      for (let index = 0; index < burst.messages.length; ++index) {
        const message = burst.messages[index];
        const noteOn = burst.messages[index + 1];
        const noteOff = burst.messages[index + 2];
        if ((message.status & 0xf0) === 0xe0
            && noteOn && noteOn.status === (0x90 | expectedChannel) && noteOn.data[1] > 0
            && noteOff && noteOff.status === noteOn.status && noteOff.data[1] === 0) {
          return {bend: message, noteOn, noteOff};
        }
      }
      return null;
    };
    const findRodPair = burst => {
      for (let index = 0; index < burst.messages.length; ++index) {
        const message = burst.messages[index];
        const low = burst.messages[index + 1];
        if (message.status === (0xb0 | expectedChannel)
            && message.data[0] === settings.rodCc
            && low && low.status === message.status && low.data[0] === settings.rodCcLow) {
          return {high: message, low,
            value: (message.data[1] << 7) | low.data[1]};
        }
      }
      return null;
    };
    const scheduled = bursts.filter(burst => burst.kind === 'scheduled');
    for (let index = 1; index + 1 < scheduled.length; ++index) {
      const previous = scheduled[index - 1];
      const reserved = scheduled[index];
      const next = scheduled[index + 1];
      const previousLegato = findLegato(previous);
      const reservedRod = findRodPair(reserved);
      const nextLegato = findLegato(next);
      if (!previousLegato || !reservedRod || !nextLegato) continue;
      // With the saved scale of 128, one semitone is exactly 128 rod counts.
      // Matching the reserved absolute rod snapshot to the following new note
      // distinguishes the actual deferred target from an unrelated CC visit.
      const reservedTargetNote = Math.min(127, (reservedRod.value + 64) >> 7);
      if (nextLegato.noteOn.data[0] !== reservedTargetNote) continue;
      const previousGap = reserved.firstCycle - previous.firstCycle;
      const nextGap = next.firstCycle - reserved.firstCycle;
      assert(previousGap > schedulerWindowCycles / 2
          && previousGap < schedulerWindowCycles * 3 / 2,
      'Rod reservation must immediately follow the legato scheduler visit');
      assert(nextGap > schedulerWindowCycles / 2
          && nextGap < schedulerWindowCycles * 3 / 2,
      'Deferred legato bundle must use the next scheduler visit');
      assert(!reserved.messages.some(message => (message.status & 0xf0) === 0xe0),
        'Deferred legato target leaked a standalone bend while the old note remained active');
      assert(!reserved.messages.some(message => (message.status & 0xf0) === 0x90
          && message.data[1] > 0),
      'Rod-reservation visit must defer the complete legato target');
      rodReservationDeferrals++;
    }
  }

  const panicBurst = bursts.find(burst => burst.kind === 'panic'
    && burst.firstCycle >= plan.buttonIntervals[0].start);
  assert(panicBurst, 'Mute press did not produce a panic burst');
  const panicAge = panicBurst.firstCycle - plan.buttonIntervals[0].start;
  assert(panicAge >= 0 && panicAge < 2 * schedulerWindowCycles,
    `Panic latency exceeded two scheduler windows: ${panicAge} cycles`);

  const timelines = buildControllerTimelines(messages, settings, threeByteOnly);
  const controllerAges = {};
  const ageLimit = (settings ? 6 : 3) * schedulerWindowCycles;
  for (const [name, timeline] of Object.entries(timelines)) {
    assert(timeline.length, `${name} controller emitted no values during stress`);
    let worst = 0;
    for (let index = 0; index < plan.probes.length; ++index) {
      const event = plan.probes[index];
      if (name === 'bend' && !event.noteActive) continue;
      const before = lastTimelineValue(timeline, point => point.endCycle < event.cycle);
      const nextCycle = index + 1 < plan.probes.length
        ? plan.probes[index + 1].cycle : plan.rapidStartCycle;
      const changed = timeline.find(point => point.cycle >= event.cycle
        && point.cycle < nextCycle && point.value !== before.value);
      assert(changed, `${name} controller did not publish a changed value after ${event.ms} ms`);
      worst = Math.max(worst, changed.endCycle - event.cycle);
    }
    assert(worst < ageLimit,
      `${name} controller age ${worst} exceeded ${ageLimit} cycles`);
    controllerAges[name] = worst;

    const rapidMessages = timeline.filter(point => point.cycle >= plan.rapidStartCycle
      && point.cycle < plan.rapidEndCycle);
    assert(rapidMessages.length > 0, `${name} controller emitted nothing in rapid stress`);
    assert(rapidMessages.length < plan.rapidEventCount,
      `${name} controller did not demonstrate deliberate latest-value coalescing`);
  }

  // Returning to the initial physical state must eventually reproduce the
  // newest complete controller snapshot. Bend is relative to the active note;
  // the absolute rod controller is the stable pitch oracle instead.
  for (const [name, timeline] of Object.entries(timelines)) {
    if (name === 'bend') continue;
    const initial = lastTimelineValue(timeline,
      point => point.endCycle < plan.probes[0].cycle);
    const finalCandidates = timeline.filter(point => point.endCycle >= plan.finalStateCycle);
    assert(finalCandidates.length,
      `${name} controller emitted no final-state observation after coalescing`);
    const final = finalCandidates.at(-1);
    // Instruction-boundary stimulus jitter can keep a filtered integer result
    // alternating by one MIDI count for the same nominal oscillator period.
    assert(Math.abs(final.value - initial.value) <= 1,
      `${name} controller failed to deliver the newest settled value after coalescing`);
  }

  const scheduledRapidBursts = bursts.filter(burst => burst.kind === 'scheduled'
    && burst.firstCycle >= plan.rapidStartCycle
    && burst.firstCycle < plan.rapidEndCycle);
  assert(scheduledRapidBursts.length >= 20,
    'Rapid stress did not exercise enough scheduler windows');
  let worstSchedulerSlip = 0;
  for (let index = 1; index < scheduledRapidBursts.length; ++index) {
    const interval = scheduledRapidBursts[index].firstCycle
      - scheduledRapidBursts[index - 1].firstCycle;
    // Latest-value coalescing can legitimately produce a quiet scheduler
    // visit when several source updates quantize to the same MIDI value.
    // Measure phase error against the nearest whole scheduler interval.
    const windows = Math.max(1, Math.round(interval / schedulerWindowCycles));
    const slip = Math.abs(interval - windows * schedulerWindowCycles);
    assert(slip < schedulerWindowCycles / 2,
      `Scheduler burst lost its window phase: ${slip} cycles`);
    worstSchedulerSlip = Math.max(worstSchedulerSlip, slip);
  }

  return {
    maxScheduledBurstBytes: Math.max(...bursts.filter(burst => burst.kind === 'scheduled')
      .map(burst => burst.byteCount)),
    maxScheduledBurstWireUs: Math.max(...bursts.filter(burst => burst.kind === 'scheduled')
      .map(burst => burst.byteCount)) * 320,
    panicAgeCycles: panicAge,
    worstSchedulerSlipCycles: worstSchedulerSlip,
    controllerAgeCycles: controllerAges,
    rapidSourceUpdates: plan.rapidEventCount,
    rapidScheduledBursts: scheduledRapidBursts.length,
    lifecycle,
    rodReservationDeferrals,
  };
}

// Reconstruct U6 words from the compiled Uno firmware. Use a fixed reference
// near 440 Hz and look for changes in harmonic content as the user turns Value.
function checkAudio(bytes, muteCycle, sourceStopCycle) {
  const samples = [];
  for (let i = 0; i < bytes.length; i += 2) {
    assert.equal(bytes[i] >> 4, 7, 'Unexpected audio DAC configuration');
    samples.push(((bytes[i] & 15) << 8 | bytes[i + 1]) - 2048);
  }
  // Anchor to the last complete sample so setup time cannot move the windows.
  const rate = cpuHz / samplePeriod;
  const at = ms => samples.length + Math.round((ms * cyclesPerMs - sourceStopCycle) / samplePeriod);
  const span = (from, to) => samples.slice(at(from), at(to));
  const rms = a => Math.sqrt(a.reduce((v, x) => v + x * x, 0) / a.length);
  const level = rms(span(255, 280));
  assert.equal(rms(span(120, 150)), 0, 'Closed loop must silence the DAC');
  const halfGain = rms(span(200, 218)) / level;
  assert(halfGain > 0.19 && halfGain < 0.35, 'Half loop should give roughly quarter gain');
  assert(level > 1000 && level < 1600, 'Expected a full-level tone');
  function frequency(a) {
    // Positive-going zero crossings on the first (nearly sinusoidal) timbre.
    const crossings = [];
    for (let i = 1; i < a.length; i++) {
      if (a[i - 1] <= 0 && a[i] > 0) crossings.push(i - a[i] / (a[i] - a[i - 1]));
    }
    assert(crossings.length > 3, 'Missing periodic waveform');
    return (crossings.length - 1) * rate / (crossings.at(-1) - crossings[0]);
  }
  const pitches = [[250, 280], [310, 345], [370, 405], [430, 465]]
    .map(window => frequency(span(...window)));
  for (const [i, hz] of [440,220,880,440].entries()) {
    assert(Math.abs(pitches[i] - hz) < 3, 'Register ' + i + ' measured ' + pitches[i] + ' Hz');
  }
  const timbres = new Set();
  for (let i = 0; i < 8; i++) {
    const a = span(490 + i * 48, 525 + i * 48);
    assert(Math.min(...a) < -1200 && Math.max(...a) > 1200, 'Missing timbre ' + (i + 1));
    // Relative harmonic amplitudes distinguish waveforms independent of start phase.
    const magnitudes = Array.from({length: 6}, (_, h) => {
      let re = 0, im = 0;
      for (const [n, value] of a.entries()) {
        const theta = 2 * Math.PI * (h + 1) * pitches[0] * n / rate;
        const sample = value * (1 - Math.cos(2 * Math.PI * n / (a.length - 1)));
        re += sample * Math.cos(theta);
        im += sample * Math.sin(theta);
      }
      return Math.hypot(re, im);
    });
    assert(magnitudes[0] > 200 * a.length, 'Missing fundamental in timbre ' + (i + 1));
    timbres.add(magnitudes.slice(1).map(m => Math.round(100 * m / magnitudes[0])).join(','));
  }
  assert.equal(timbres.size, 8, 'Expected eight distinct timbres');
  const muteMs = muteCycle / cyclesPerMs;
  assert(rms(span(muteMs - 12, muteMs)) > 300, 'Expected a sounding note before Mute');
  const tail = samples.slice(at(muteMs + 10));
  assert(tail.length >= 1000 && tail.every(v => v === 0), 'Mute must silence U6 even if PD2 stops');
  console.log(JSON.stringify({pitches, halfGain, timbres: timbres.size, silentSamples: tail.length}));
}

function run(flash, nominalBaud, phase, profile, threeByteOnly, audioMuted,
    scenarioName = 'baseline', calibrationProfile = 'valid-default') {
  const scenario = scenarios[scenarioName];
  assert(scenario, `Unknown scenario: ${scenarioName}`);
  const cpu = new avr.CPU(flash);
  const portB = new avr.AVRIOPort(cpu, avr.portBConfig);
  new avr.AVRIOPort(cpu, avr.portCConfig);
  const portD = new avr.AVRIOPort(cpu, avr.portDConfig);
  for (const config of [avr.timer0Config, avr.timer1Config, avr.timer2Config]) {
    new avr.AVRTimer(cpu, config);
  }
  const spi = new avr.AVRSPI(cpu, avr.spiConfig, cpuHz);
  const serial = new avr.AVRUSART(cpu, avr.usart0Config, cpuHz);
  const adc = new avr.AVRADC(cpu, avr.adcConfig);
  adc.channelValues.fill(adcVoltage(512));
  const attackRun = scenarioName === 'noteAttack';
  const volumeRun = scenarioName === 'volume';
  if (attackRun || volumeRun) adc.channelValues[7] = adcVoltage(64);

  // Calibration and controller settings use independent EEPROM records. Most
  // controller tests boot from a valid 700 Hz record; the explicit legacy
  // profile covers the slower one-time migration transaction.
  const eeprom = new avr.EEPROMMemoryBackend(1024);
  const calibration = new DataView(eeprom.memory.buffer);
  writeLegacyCalibration(eeprom.memory, defaultCalibration);
  let expectedCalibration = defaultCalibration;
  let legacyCalibrationBefore = null;
  if (calibrationProfile === 'valid') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    eeprom.memory.set(makeCalibrationRecord(savedCalibration, 7), calibrationSlotA);
    expectedCalibration = savedCalibration;
  } else if (calibrationProfile === 'bad-crc') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    const corrupt = makeCalibrationRecord(savedCalibration, 7);
    corrupt[20] ^= 1;
    eeprom.memory.set(corrupt, calibrationSlotA);
  } else if (calibrationProfile === 'bad-magic') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    const badMagic = makeCalibrationRecord(savedCalibration, 7);
    badMagic[0] ^= 1;
    eeprom.memory.set(badMagic, calibrationSlotA);
  } else if (calibrationProfile === 'bad-version') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    const badVersion = makeCalibrationRecord(savedCalibration, 7);
    badVersion[4] = calibrationVersion + 1;
    eeprom.memory.set(updateCalibrationRecordCrc(badVersion), calibrationSlotA);
  } else if (calibrationProfile === 'bad-size') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    const badSize = makeCalibrationRecord(savedCalibration, 7);
    badSize[5] = calibrationPayloadSize - 1;
    eeprom.memory.set(updateCalibrationRecordCrc(badSize), calibrationSlotA);
  } else if (calibrationProfile === 'bad-semantic') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    eeprom.memory.set(makeCalibrationRecord({
      ...savedCalibration,
      pitchDac: calibrationDacMax + 1,
      volumePeriod: calibrationPeriodMin - 1,
    }, 7), calibrationSlotA);
  } else if (calibrationProfile === 'torn') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    eeprom.memory.set(makeCalibrationRecord(savedCalibration, 7), calibrationSlotA);
    const torn = makeCalibrationRecord(newerCalibration, 8);
    torn[0] = 0xff;
    torn[1] = 0xff;
    eeprom.memory.set(torn, calibrationSlotB);
    expectedCalibration = savedCalibration;
  } else if (calibrationProfile === 'dual') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    eeprom.memory.set(makeCalibrationRecord(savedCalibration, 7), calibrationSlotA);
    eeprom.memory.set(makeCalibrationRecord(newerCalibration, 8), calibrationSlotB);
    expectedCalibration = newerCalibration;
  } else if (calibrationProfile === 'wrap') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    eeprom.memory.set(makeCalibrationRecord(savedCalibration, 0xffff), calibrationSlotA);
    eeprom.memory.set(makeCalibrationRecord(newerCalibration, 0), calibrationSlotB);
    expectedCalibration = newerCalibration;
  } else if (calibrationProfile === 'tie') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
    eeprom.memory.set(makeCalibrationRecord(savedCalibration, 7), calibrationSlotA);
    eeprom.memory.set(makeCalibrationRecord(newerCalibration, 7), calibrationSlotB);
    expectedCalibration = newerCalibration;
  } else if (calibrationProfile === 'legacy') {
    writeLegacyCalibration(eeprom.memory, legacyCalibration);
    legacyCalibrationBefore = eeprom.memory.slice(0, calibrationPayloadSize);
    expectedCalibration = legacyCalibration;
  } else if (calibrationProfile === 'invalid-legacy') {
    eeprom.memory.fill(0xff, 0, calibrationPayloadSize);
  } else {
    assert.equal(calibrationProfile, 'valid-default',
      'Unknown calibration profile: ' + calibrationProfile);
    eeprom.memory.set(makeCalibrationRecord(defaultCalibration, 1), calibrationSlotA);
  }
  // These boot-time EEPROM images verify validation, selection, and fallback.
  // They do not inject power loss or write faults while save_parameters runs.
  let expectedSettings = null;
  if (attackRun) {
    const rodCc = noteAttack.profiles[profile];
    expectedSettings = {...instrumentSettings, bendRange: 2, rodCc, rodCcLow: rodCc + 32};
    eeprom.memory.set(makeSettingsRecord(expectedSettings, 1), settingsSlotA);
  } else if (profile === 'saved') {
    eeprom.memory.set(makeSettingsRecord(savedSettings, 7), settingsSlotA);
    expectedSettings = savedSettings;
  } else if (profile === 'saved-controller') {
    eeprom.memory.set(makeSettingsRecord(controllerSettings, 7), settingsSlotA);
    expectedSettings = controllerSettings;
  } else if (profile === 'corrupt') {
    const corrupt = makeSettingsRecord(savedSettings, 7);
    corrupt[23] ^= 1;
    eeprom.memory.set(corrupt, settingsSlotA);
  } else if (profile === 'bad-pair') {
    eeprom.memory.set(makeSettingsRecord({...savedSettings, rodCc: 74, rodCcLow: 48}, 7), settingsSlotA);
  } else if (profile === 'bad-magic') {
    const badMagic = makeSettingsRecord(savedSettings, 7);
    badMagic[0] ^= 0x01;
    eeprom.memory.set(badMagic, settingsSlotA);
  } else if (profile === 'bad-version') {
    const badVersion = makeSettingsRecord(savedSettings, 7);
    badVersion[4] = settingsVersion + 1;
    eeprom.memory.set(updateSettingsRecordCrc(badVersion), settingsSlotA);
  } else if (profile === 'bad-size') {
    const badSize = makeSettingsRecord(savedSettings, 7);
    badSize[5] = settingsPayloadSize - 1;
    eeprom.memory.set(updateSettingsRecordCrc(badSize), settingsSlotA);
  } else if (profile === 'both-invalid') {
    const corrupt = makeSettingsRecord(savedSettings, 7);
    corrupt[23] ^= 1;
    eeprom.memory.set(corrupt, settingsSlotA);
    eeprom.memory.set(makeSettingsRecord({...newerSettings, channel: 16}, 8), settingsSlotB);
  } else if (profile === 'torn') {
    eeprom.memory.set(makeSettingsRecord(savedSettings, 7), settingsSlotA);
    const torn = makeSettingsRecord(newerSettings, 8);
    torn[0] = 0xff;
    torn[1] = 0xff;
    eeprom.memory.set(torn, settingsSlotB);
    expectedSettings = savedSettings;
  } else if (profile === 'dual') {
    eeprom.memory.set(makeSettingsRecord(savedSettings, 7), settingsSlotA);
    eeprom.memory.set(makeSettingsRecord(newerSettings, 8), settingsSlotB);
    expectedSettings = newerSettings;
  } else if (profile === 'wrap') {
    eeprom.memory.set(makeSettingsRecord(savedSettings, 0xffff), settingsSlotA);
    eeprom.memory.set(makeSettingsRecord(newerSettings, 0), settingsSlotB);
    expectedSettings = newerSettings;
  } else if (profile === 'tie') {
    eeprom.memory.set(makeSettingsRecord(savedSettings, 7), settingsSlotA);
    eeprom.memory.set(makeSettingsRecord(newerSettings, 7), settingsSlotB);
    // Equal generations resolve deterministically to slot B.
    expectedSettings = newerSettings;
  } else if (profile === 'legacy') {
    calibration.setUint16(12, 0x5555, true);
    calibration.setUint16(14, 1, true);
    eeprom.memory.set([2, 0, 2, 2, 2, 10, 1, 1, 1, 11, 16, 48], 16);
    calibration.setUint32(28, 128, true);
  }
  const settingsBefore = eeprom.memory.slice(settingsSlotA, calibrationSlotA);
  const attackEeprom = attackRun ? eeprom.memory.slice() : null;
  new avr.AVREEPROM(cpu, eeprom);
  const bytes = [];
  const audioBytes = [];
  const dac2Bytes = [];
  spi.onByte = value => {
    if (!(cpu.data[avr.portBConfig.PORT] & 0x04)) audioBytes.push(value);
    if (!(cpu.data[avr.portBConfig.PORT] & 0x02)) dac2Bytes.push(value);
    cpu.addClockEvent(() => spi.completeTransfer(0), spi.transferCycles);
  };
  serial.onByteTransmit = value => bytes.push({cycle: cpu.cycles, value});
  portD.setPin(6, true);

  // avr8js 0.21.1 models Timer1 but lacks a PB0-to-ICP1 connection. Latch its
  // current count and raise ICF1 on PB0 rising edges. Firmware handles the ISR.
  const t1 = avr.timer1Config;
  const captureIRQ = {
    address: t1.captureInterrupt, enableRegister: t1.TIMSK, enableMask: 0x20,
    flagRegister: t1.TIFR, flagMask: 0x20,
  };
  let sample = false, pitch = false, volume = false, buttonDown = false;
  let nextSample = 256 + (phase * 37) % 512;
  let nextPitch = 3500 + (phase * 971) % 9000;
  let nextVolume = 7100 + (phase * 1229) % 7500;
  const stressPlan = scenario.stress ? makeStressPlan(phase) : null;
  let pitchHalfPeriod = stressPlan ? stressPlan.approach.pitchHalfPeriod : 0;
  let volumeHalfPeriod = stressPlan ? stressPlan.approach.volumeHalfPeriod : 0;
  const periodEvents = volumeRun ? volumeTest.makeVolumePlan(cyclesPerMs) : stressPlan?.periodEvents;
  let periodEventIndex = 0;
  // A real legacy migration transaction takes roughly 75 ms on the AVR
  // EEPROM. Keep the performance stimulus relative to completed startup so
  // this one profile observes the same play interval as all other boots.
  const startupAllowanceMs = calibrationProfile === 'legacy' ? 100 : 0;
  const audioTest = scenarioName === 'audio';
  const muteCycle = scenario.mute
    ? ((scenario.muteMs ?? 80) + startupAllowanceMs) * cyclesPerMs + (phase * 1601) % 32000
    : Infinity;
  const stopCycle = (scenario.durationMs + startupAllowanceMs) * cyclesPerMs;
  // A full 12-byte DIN burst occupies 3.84 ms. Stop the stress clock five
  // milliseconds early so the final accepted transaction is fully observable.
  const sourceStopCycle = stopCycle - (scenario.stress ? 5 : 1) * cyclesPerMs;
  const stimulusEvents = scenario.events.map(event => ({
    cycle: (event.ms + startupAllowanceMs) * cyclesPerMs,
    channel: event.channel,
    raw: event.raw,
  }));
  let stimulusIndex = 0;
  let sampleEdge = 0, enabledEdges = 0, completedSamples = 0;
  let entry = null, serviceEdge = 0, latchPulses = 0;
  let minVectorToReturn = Infinity, maxVectorToReturn = 0, maxEdgeToReturn = 0;
  let maxEdgeToVector = 0, overlaps = 0;
  portD.addListener((value, previous) => {
    if (entry !== null && (previous & 0x80) && !(value & 0x80)) latchPulses++;
  });

  // Stop the source one millisecond before the scenario ends and allow the
  // final in-flight ISR to return.
  while (cpu.cycles < stopCycle) {
    while (stimulusIndex < stimulusEvents.length
        && cpu.cycles >= stimulusEvents[stimulusIndex].cycle) {
      const event = stimulusEvents[stimulusIndex++];
      adc.channelValues[event.channel] = adcVoltage(event.raw);
    }
    while (periodEvents && periodEventIndex < periodEvents.length
        && cpu.cycles >= periodEvents[periodEventIndex].cycle) {
      const event = periodEvents[periodEventIndex++];
      pitchHalfPeriod = event.pitchHalfPeriod;
      volumeHalfPeriod = event.volumeHalfPeriod;
    }
    if (cpu.cycles >= nextSample && nextSample < sourceStopCycle) {
      sample = !sample;
      portD.setPin(3, sample);
      if (sample) {
        sampleEdge = nextSample;
        if (cpu.data[avr.INT1.EIMSK] & 2) enabledEdges++;
      }
      nextSample += samplePeriod / 2;
    }
    if (cpu.cycles >= nextPitch) {
      pitch = !pitch;
      portB.setPin(0, pitch);
      if (pitch && (cpu.data[t1.TCCRB] & 0x40)) {
        // Simulated hardware capture must preserve a pending CPU high-byte read.
        const savedHigh = cpu.data[t1.TCNT + 1];
        cpu.data[t1.ICR] = cpu.readData(t1.TCNT);
        cpu.data[t1.ICR + 1] = cpu.data[t1.TCNT + 1];
        cpu.data[t1.TCNT + 1] = savedHigh;
        cpu.setInterruptFlag(captureIRQ);
      }
      // Step from 20,800 to 19,164 Timer1 cycles and settle near A4 at center trim.
      nextPitch += audioTest ? (cpu.cycles < 100 * cyclesPerMs ? 10400 : 9582)
        : attackRun ? noteAttack.pitchHalfPeriod(cpu.cycles / cyclesPerMs, phase)
        : periodEvents ? pitchHalfPeriod
        : (cpu.cycles < 40 * cyclesPerMs ? 9000 : 6800);
    }
    // Finish the final pulse, then hold PD2 low before Mute.
    if (cpu.cycles >= nextVolume && (!audioTest || volume || cpu.cycles < 875 * cyclesPerMs)) {
      volume = !volume;
      portD.setPin(2, volume);
      nextVolume += audioTest
        ? (cpu.cycles < 165 * cyclesPerMs ? 6000 : cpu.cycles < 220 * cyclesPerMs ? 8400 : 11300)
        : attackRun ? noteAttack.volumeHalfPeriod(cpu.cycles / cyclesPerMs, volume)
        : periodEvents ? volumeHalfPeriod
        : (cpu.cycles < 40 * cyclesPerMs ? 7500 : 9800);
    }
    const press = stressPlan
      ? stressPlan.buttonIntervals.some(interval => cpu.cycles >= interval.start
          && cpu.cycles < interval.end)
      : cpu.cycles >= muteCycle && cpu.cycles < muteCycle + 20 * cyclesPerMs;
    if (press !== buttonDown) {
      portD.setPin(6, !press);
      buttonDown = press;
    }
    if (cpu.pc === avr.INT1.interrupt) {
      entry = cpu.cycles;
      serviceEdge = sampleEdge;
      maxEdgeToVector = Math.max(maxEdgeToVector, entry - serviceEdge);
      latchPulses = 0;
    }
    const returning = entry !== null && cpu.progMem[cpu.pc] === 0x9518; // RETI
    avr.avrInstruction(cpu);
    if (returning) {
      assert.equal(latchPulses, 1, 'Audio and CV share one LDAC pulse per sample');
      minVectorToReturn = Math.min(minVectorToReturn, cpu.cycles - entry);
      maxVectorToReturn = Math.max(maxVectorToReturn, cpu.cycles - entry);
      const edgeToReturn = cpu.cycles - serviceEdge;
      maxEdgeToReturn = Math.max(maxEdgeToReturn, edgeToReturn);
      if (edgeToReturn >= samplePeriod) overlaps++;
      completedSamples++;
      entry = null;
    }
    cpu.tick();
  }

  // Integer UART divisors at 16 MHz. avr8js reports the truncated baud.
  const actualBaud = {31250: 31250, 57600: 58823, 115200: 117647}[nominalBaud];
  assert.equal(serial.baudRate, actualBaud, 'UART baud rate');
  assert.equal(serial.bitsPerChar, 8);
  assert.equal(serial.stopBits, 1);
  assert.equal(serial.parityEnabled, false);
  assert.equal(cpu.data[avr.usart0Config.UCSRB] & 0xf8, 0x08,
    'UART must keep TX enabled without RX or UART interrupts');
  assert.equal(cpu.data[avr.timer0Config.TIMSK], 0,
    'Timer0 overflow interrupt must remain disabled during play');
  assert(completedSamples > 3000, 'Expected sustained sample-clock service');
  assert.equal(enabledEdges, completedSamples, 'Every enabled edge should complete');
  if (audioMuted) {
    assert.deepEqual(audioBytes, [0x78, 0x00],
      'Muted build must initialize U6 to midpoint without waveform writes');
  } else {
    assert.equal(audioBytes.length, completedSamples * 2,
      'Audio-enabled build must write one U6 word per completed sample');
  }
  assert.equal(dac2Bytes.length, 4,
    'Startup must write exactly one pitch and one volume calibration word to DAC2');
  const startupDac2Words = [
    (dac2Bytes[0] << 8) | dac2Bytes[1],
    (dac2Bytes[2] << 8) | dac2Bytes[3],
  ];
  assert.deepEqual(startupDac2Words, [
    0x7000 | expectedCalibration.pitchDac,
    0xf000 | expectedCalibration.volumeDac,
  ], 'Startup DAC2 words must come from the selected calibration or safe defaults');
  if (calibrationProfile === 'legacy') {
    assert.deepEqual(eeprom.memory.slice(0, calibrationPayloadSize), legacyCalibrationBefore,
      'Legacy migration must preserve bytes 0..11 exactly');
    assert(calibrationRecordIsValid(eeprom.memory, calibrationSlotA),
      'Legacy migration must create a valid slot-A record');
    assert.deepEqual(calibrationPayloadFromRecord(eeprom.memory, calibrationSlotA),
      legacyCalibration, 'Migrated record must reproduce the complete legacy payload');
    assert.equal(calibration.getUint16(calibrationSlotA + 6, true), 1,
      'First migrated calibration record must start at sequence 1');
    assert(eeprom.memory.slice(calibrationSlotB,
      calibrationSlotB + calibrationRecordSize).every(value => value === 0xff),
    'Legacy migration must leave the alternate slot erased');
  }
  if (calibrationProfile === 'invalid-legacy') {
    assert(eeprom.memory.slice(0, calibrationPayloadSize).every(value => value === 0xff),
      'Invalid legacy bytes must not be rewritten as an apparently valid calibration');
    assert(!calibrationRecordIsValid(eeprom.memory, calibrationSlotA)
      && !calibrationRecordIsValid(eeprom.memory, calibrationSlotB),
    'Invalid legacy data must not create a versioned calibration record');
  }
  if (['bad-crc', 'bad-magic', 'bad-version', 'bad-size', 'bad-semantic']
      .includes(calibrationProfile)) {
    assert(!calibrationRecordIsValid(eeprom.memory, calibrationSlotA)
      && !calibrationRecordIsValid(eeprom.memory, calibrationSlotB),
    'Rejected calibration records must not be silently repaired from invalid legacy data');
  }
  assert.deepEqual(eeprom.memory.slice(settingsSlotA, calibrationSlotA), settingsBefore,
    'Boot and play must leave both settings slots unchanged, even during fallback');
  if (profile === 'legacy') {
    assert(eeprom.memory.slice(12, 32).every(value => value === 0xff),
      'Legacy MIDI settings must be physically erased');
    assert.equal(calibration.getInt16(0, true), 2048, 'Pitch DAC calibration must be preserved');
    assert.equal(calibration.getInt16(2, true), 2048, 'Volume DAC calibration must be preserved');
    assert.equal(calibration.getInt32(4, true), 22857, 'Pitch period calibration must be preserved');
    assert.equal(calibration.getInt32(8, true), 22857, 'Volume period calibration must be preserved');
  }
  if (threeByteOnly) {
    assert.equal(bytes.length % 3, 0, 'Bridge output must contain complete three-byte groups');
    for (let i = 0; i < bytes.length; i += 3) {
      assert(bytes[i].value >= 0x80 && bytes[i].value < 0xf0,
        'Every bridge group must start with a MIDI channel status');
      assert(bytes[i + 1].value < 0x80 && bytes[i + 2].value < 0x80,
        'Bridge data bytes must remain seven-bit values');
      assert(![0xc0, 0xd0].includes(bytes[i].value & 0xf0),
        'Bridge mode must not emit two-byte MIDI message types');
    }
  }
  const messages = decodeMessages(bytes);
  const playing = messages.filter(message => message.cycle < muteCycle);
  const statuses = [...new Set(playing.map(message => message.status))].sort((a, b) => a - b);
  const settings = expectedSettings ?? compiledDefaults;
  const channel = settings.channel;
  const notesEnabled = settings.trigger < 127;
  const pressureEnabled = settings.aftertouch === 1 && !threeByteOnly;
  let stressMetrics = null;
  let attackMetrics;
  if (scenarioName === 'baseline') {
    assert.deepEqual(statuses, notesEnabled
      ? [0x90 | channel, 0xb0 | channel, ...(pressureEnabled ? [0xd0 | channel] : []), 0xe0 | channel]
      : [0xb1]);
  }
  if (notesEnabled && scenarioName !== 'channelChange') {
    assert(playing.some(m => m.status === (0x90 | channel) && m.data[1] > 0), 'Expected a synth note on');
  }
  if (settings === instrumentSettings) {
    const note = playing.find(m => m.status === 0x91 && m.data[1] > 0);
    assert.equal(note.data[1], 63, 'Zero trigger should yield fixed velocity 63');
    assert(playing.some(m => m.status === 0xd1 && m.data[0] > 0),
      'The volume sweep must produce nonzero Channel Pressure');
    const bends = playing.filter(m => m.status === 0xe1);
    const bendValue = m => m.data[0] | (m.data[1] << 7);
    assert(new Set(bends.map(bendValue)).size > 1, 'Pitch bend must track the rod');
    const lifecycle = assertLifecycleOrdering(messages, channel, cpuHz * 10 / nominalBaud);
    assert.equal(lifecycle.activeNote, null, 'Mute must leave no active note');
    assert.equal(lifecycle.panicCount, 1, 'Mute must silence the instrument once');
    if (audioTest) {
      // One octave is 2048 bend units in the original ±48-semitone range.
      const [center, low, high, restored] = [280, 345, 405, 465].map(ms =>
        bendValue(bends.findLast(m => m.cycle < ms * cyclesPerMs)));
      assert(Math.abs(low - center + 2048) < 100 && Math.abs(high - center - 2048) < 100
        && Math.abs(restored - center) < 100, 'Pitch bend must follow the register changes');
    }
  }
  const ccValues = new Map();
  for (const {data: [cc, value]} of playing.filter(message => message.status >> 4 === 11)) {
    if (cc >= 120) continue; // Exclude channel-mode panic messages from performance CCs.
    if (!ccValues.has(cc)) ccValues.set(cc, new Set());
    ccValues.get(cc).add(value);
  }
  const controls = [...ccValues.keys()].sort((a, b) => a - b);
  let expectedControls = [settings.loopCc, settings.rodCc, settings.rodCcLow]
    .filter(value => value < 128).sort((a, b) => a - b);
  if (scenarioName === 'loopReassign') expectedControls = [1, 7, 18];
  if (scenarioName === 'rodReassign') expectedControls = [7, 16, 18, 48];
  assert.deepEqual(controls, expectedControls);
  if (scenarioName === 'baseline' || audioTest) {
    if (!audioTest) {
      for (const values of ccValues.values()) assert(values.size > 1, 'Expected a changing controller');
    }
    const muted = messages.filter(message => message.cycle >= muteCycle);
    // Previously queued performance bytes may finish after the button edge.
    // The final three messages must silence the current note and channel.
    const shutdown = muted.slice(-3);
    assert.equal(shutdown.length, 3, 'Missing mute sequence');
    const lastNoteOn = messages.slice(0, -3).reverse()
      .find(m => m.status === (0x90 | channel) && m.data[1] > 0);
    const expectedNote = notesEnabled ? lastNoteOn.data[0] : 0;
    assert.deepEqual(shutdown.map(messageBytes), [
      [0x90 | channel, expectedNote, 0],
      [0xb0 | channel, 123, 0], [0xb0 | channel, 120, 0],
    ]);
    if (audioTest) {
      assert(!audioMuted && profile === 'fresh' && nominalBaud === 31250,
        'Use the fresh audio-enabled build');
      checkAudio(audioBytes, muteCycle, sourceStopCycle);
    } else if (!phase && !notesEnabled && profile !== 'legacy') assert.equal(muted.length, 3);
  } else if (scenarioName === 'channelChange') {
    assert(expectedSettings && notesEnabled, 'Channel-change regression requires saved note settings');
    const oldChannel = expectedSettings.channel;
    const newChannel = 5;
    const changeCycle = 236 * cyclesPerMs;
    const oldNoteOn = messages.find(message => message.cycle < changeCycle
      && message.status === (0x90 | oldChannel) && message.data[1] > 0);
    assert(oldNoteOn, 'Channel-change regression requires an active old-channel note');
    const oldNoteOff = messages.find(message => message.cycle >= changeCycle
      && message.status === (0x90 | oldChannel) && message.data[1] === 0);
    assert(oldNoteOff, 'Changing channel must stop the active note on the old channel');
    const panicIndex = findMessageSequence(messages, [
      [0x90 | oldChannel, oldNoteOff.data[0], 0],
      [0xb0 | oldChannel, 123, 0],
      [0xb0 | oldChannel, 120, 0],
    ], changeCycle);
    assert(panicIndex >= 0, 'Changing channel must emit a contiguous old-channel panic');
    const afterPanic = messages.slice(panicIndex + 3);
    const newNoteIndex = afterPanic.findIndex(message =>
      message.status === (0x90 | newChannel) && message.data[1] > 0);
    const newNoteOn = afterPanic[newNoteIndex];
    assert(newNoteOn,
      'Boundary noise must not change the selected menu; the new channel must restart its note');
    const beforeNewNote = afterPanic.slice(0, newNoteIndex);
    const prepositionBends = beforeNewNote.filter(message =>
      message.status === (0xe0 | newChannel));
    assert.equal(prepositionBends.length, 1,
      'The new channel must receive exactly one pitch-preposition bend before its fresh Note On');
    assert.equal(beforeNewNote.at(-1), prepositionBends[0],
      'The pitch-preposition bend must immediately precede the fresh Note On');
    assert(!beforeNewNote.some(message =>
      message.status === (0x90 | newChannel) && message.data[1] === 0),
    'The new channel must not receive Note Off before its fresh Note On');
    const oldControllerValues = new Map();
    for (const message of messages) {
      if (message.cycle >= changeCycle) break;
      if (message.status === (0xb0 | oldChannel) && message.data[0] < 120) {
        oldControllerValues.set(message.data[0], message.data[1]);
      }
    }
    const snapshotIndex = beforeNewNote.findIndex(message => message.status === (0xb0 | newChannel)
      && oldControllerValues.get(message.data[0]) === message.data[1]);
    assert(snapshotIndex >= 0,
      'The new channel must receive at least one current-value CC snapshot before Note On');
    assert(snapshotIndex < beforeNewNote.length - 1,
      'Current-value CC snapshots must precede the pitch-preposition bend');
    let newChannelNoteActive = false;
    for (const message of afterPanic) {
      if (message.status !== (0x90 | newChannel)) continue;
      if (message.data[1] > 0) {
        newChannelNoteActive = true;
      } else {
        assert(newChannelNoteActive,
          'The new channel must not receive Note Off without an earlier positive Note On');
        newChannelNoteActive = false;
      }
    }
    assert(!afterPanic.some(message =>
      message.status === (0x90 | oldChannel) && message.data[1] > 0),
    'No old-channel note may restart after its panic');
  } else if (scenarioName === 'loopReassign') {
    assertControllerSnapshot(messages, 7, 1, 228 * cyclesPerMs, 'Loop CC');
  } else if (scenarioName === 'rodReassign') {
    assertPairedControllerSnapshot(messages, 18, 16, 48, 228 * cyclesPerMs, 'Rod CC');
  } else if (scenarioName === 'aftertouchToggle') {
    assert(!threeByteOnly,
      'The aftertouch toggle regression requires native variable-length MIDI framing');
    const pressureStatus = 0xd0 | channel;
    const enableCycle = 228 * cyclesPerMs;
    const disableCycle = 245 * cyclesPerMs;
    assert(!messages.some(message => message.cycle < enableCycle
      && message.status === pressureStatus),
    'Channel Pressure must remain off before the menu enables it');
    const enabledPressure = messages.filter(message => message.cycle >= enableCycle
      && message.cycle < disableCycle && message.status === pressureStatus);
    assert(enabledPressure.length,
      'Enabling Channel Pressure must publish the stationary hand value');
    assert(enabledPressure[0].data[0] > 0,
      'The stationary enable stimulus must exercise a nonzero Channel Pressure value');
    assert(enabledPressure[0].cycle - enableCycle < 20 * cyclesPerMs,
      'Channel Pressure current value must be published promptly when enabled');
    // The raw ADC stimulus can land immediately after a scheduler snapshot,
    // so one already-observed nonzero value may still leave the UART first.
    const releasedPressure = messages.find(message => message.cycle >= disableCycle
      && message.status === pressureStatus && message.data[0] === 0);
    assert(releasedPressure,
      'Disabling Channel Pressure must publish an explicit zero release');
    assert(releasedPressure.cycle - disableCycle < 20 * cyclesPerMs,
      'Channel Pressure zero release must be published promptly when disabled');
    assert(!messages.some(message => message.cycle > releasedPressure.cycle
      && message.status === pressureStatus && message.data[0] !== 0),
    'No stale nonzero Channel Pressure may follow the explicit zero release');
  } else if (attackRun) {
    assert.deepEqual(eeprom.memory, attackEeprom, 'Attacks must not change EEPROM');
    assert(messages.every(m => (m.status & 15) === channel), 'Unexpected attack channel');
    const timelines = buildControllerTimelines(messages, settings, threeByteOnly);
    const lifecycle = assertLifecycleOrdering(messages, channel, cpuHz * 10 / nominalBaud);
    assert.equal(lifecycle.activeNote, null, 'Mute must leave no active note');
    attackMetrics = noteAttack.check(timelines, lifecycle, cyclesPerMs, phase, settings.rodCc);
  } else if (scenarioName === 'schedulerStress') {
    stressMetrics = analyzeSchedulerStress(messages, stressPlan, expectedSettings,
      threeByteOnly, nominalBaud);
  }
  return {
    nominalBaud, actualBaud: serial.baudRate,
    framing: threeByteOnly ? 'three-byte' : 'variable-length', messages: messages.length,
    bytes: bytes.length, profile, calibrationProfile, phase, scenario: scenarioName,
    statuses, controls, audioBytes: audioBytes.length,
    startupDac2Words,
    enabledEdges, completedSamples,
    minVectorToReturn, maxVectorToReturn, maxEdgeToVector, maxEdgeToReturn, overlaps,
    stressMetrics, attackMetrics,
    volumeMetrics: volumeRun
      ? volumeTest.analyzeVolume(messages, cyclesPerMs, settings === instrumentSettings, audioMuted)
      : undefined,
    phaseSignature: stressPlan ? stressPlan.phaseSignature : undefined,
  };
}

const [, , path, baudArg, ...args] = process.argv;
const nominalBaud = Number(baudArg);
const profileNames = [
  '--saved', '--saved-controller', '--corrupt', '--bad-pair', '--bad-magic', '--bad-version',
  '--bad-size', '--both-invalid', '--torn', '--dual', '--wrap', '--tie', '--legacy',
];
const calibrationProfileNames = new Map([
  ['--cal-valid', 'valid'],
  ['--cal-bad-crc', 'bad-crc'],
  ['--cal-bad-magic', 'bad-magic'],
  ['--cal-bad-version', 'bad-version'],
  ['--cal-bad-size', 'bad-size'],
  ['--cal-bad-semantic', 'bad-semantic'],
  ['--cal-torn', 'torn'],
  ['--cal-dual', 'dual'],
  ['--cal-wrap', 'wrap'],
  ['--cal-tie', 'tie'],
  ['--cal-legacy', 'legacy'],
  ['--cal-invalid-legacy', 'invalid-legacy'],
]);
const scenarioNames = new Map([
  ['--audio-play', 'audio'],
  ['--note-attack', 'noteAttack'],
  ['--volume-response', 'volume'],
  ['--channel-change', 'channelChange'],
  ['--loop-reassign', 'loopReassign'],
  ['--rod-reassign', 'rodReassign'],
  ['--aftertouch-toggle', 'aftertouchToggle'],
]);
const stressOptionNames = new Set(['--stress-default', '--stress-expressive']);
const validOptions = new Set([
  '--sweep', '--instrument', '--variable-length', '--audio-enabled', ...stressOptionNames,
  ...profileNames, ...calibrationProfileNames.keys(), ...scenarioNames.keys(),
]);
const profileOptions = args.filter(value => profileNames.includes(value));
const calibrationProfileOptions = args.filter(value => calibrationProfileNames.has(value));
const scenarioOptions = args.filter(value => scenarioNames.has(value));
const stressOptions = args.filter(value => stressOptionNames.has(value));
const options = new Set(args);
assert(path && [31250, 57600, 115200].includes(nominalBaud)
    && args.every(value => validOptions.has(value))
    && options.size === args.length
    && profileOptions.length <= 1
    && calibrationProfileOptions.length <= 1
    && scenarioOptions.length <= 1
    && stressOptions.length <= 1
    && !(scenarioOptions.length && stressOptions.length),
  'Usage: node tests/check-midi.cjs <Uno .hex> <31250|57600|115200> '
    + '[--instrument] [--saved|--saved-controller|--corrupt|--bad-pair|--bad-magic|--bad-version|--bad-size|'
    + '--both-invalid|--torn|--dual|--wrap|--tie|--legacy] '
    + '[--cal-valid|--cal-bad-crc|--cal-bad-magic|--cal-bad-version|--cal-bad-size|'
    + '--cal-bad-semantic|--cal-torn|--cal-dual|--cal-wrap|--cal-tie|--cal-legacy|'
    + '--cal-invalid-legacy] '
    + '[--channel-change|--loop-reassign|--rod-reassign|--aftertouch-toggle] '
    + '[--variable-length] [--audio-enabled] [--audio-play|--note-attack|--volume-response] [--sweep] '
    + '[--stress-default|--stress-expressive]');
const flash = loadUnoFlash(path);
const compiledDefaults = options.has('--instrument') ? instrumentSettings : controllerSettings;
const threeByteOnly = !options.has('--instrument') && !options.has('--variable-length');
const audioMuted = !options.has('--instrument') && !options.has('--audio-enabled');
const scenarioName = scenarioOptions.length ? scenarioNames.get(scenarioOptions[0]) : 'baseline';
assert(!options.has('--instrument') || (!stressOptions.length && ['baseline', 'audio', 'volume', 'noteAttack'].includes(scenarioName)),
  'Use the instrument with the baseline, phase sweep, volume, note attack or audio playback scenario');
const calibrationProfile = calibrationProfileOptions.length
  ? calibrationProfileNames.get(calibrationProfileOptions[0]) : 'valid-default';

function assertTiming(trace) {
  assert.equal(trace.overlaps, 0,
    'Sample deadline overlap in ' + trace.profile + ' phase ' + trace.phase);
  assert(trace.maxEdgeToReturn < samplePeriod,
    'Sample ISR must return before the next 512-cycle sample edge; '
      + trace.profile + ' phase ' + trace.phase + ' took ' + trace.maxEdgeToReturn + ' cycles');
}

if (scenarioName === 'noteAttack') {
  assert(nominalBaud === 31250 && !profileOptions.length && !calibrationProfileOptions.length
    && !options.has('--sweep'), 'Note attack uses its own saved settings and phases at 31,250 baud');
  for (const profile of Object.keys(noteAttack.profiles)) {
    const traces = Array.from({length: 7}, (_, phase) =>
      run(flash, nominalBaud, phase, profile, threeByteOnly, audioMuted, scenarioName));
    traces.forEach(assertTiming);
    console.log(JSON.stringify({summary: 'CC7 before Note On', profile,
      attacks: traces.reduce((n, t) => n + t.attackMetrics.attacks, 0),
      rodPairs: traces.reduce((n, t) => n + t.attackMetrics.pairs, 0),
      peakCycles: Math.max(...traces.map(t => t.maxEdgeToReturn))}));
  }
} else if (scenarioName === 'volume') {
  assert(nominalBaud === 31250 && !profileOptions.length && !calibrationProfileOptions.length
    && !options.has('--sweep'), 'The volume test uses fresh settings and its own phases at 31,250 baud');
  const traces = Array.from({length: 4}, (_, phase) =>
    run(flash, nominalBaud, phase, 'fresh', threeByteOnly, audioMuted, 'volume'));
  traces.forEach(assertTiming);
  volumeTest.checkVolumeRuns(traces, audioMuted);
} else if (stressOptions.length) {
  const expressive = options.has('--stress-expressive');
  assert.equal(nominalBaud, 31250, 'Scheduler stress is defined at DIN MIDI baud');
  assert(audioMuted || !expressive, 'Expressive stress requires the native DIN build');
  assert.equal(calibrationProfileOptions.length, 0,
    'Scheduler stress boots from the normal valid calibration record');
  if (expressive) {
    assert.deepEqual(profileOptions, ['--saved'],
      'Expressive stress requires the saved maximal controller profile');
    assert.equal(threeByteOnly, false,
      'Expressive stress requires standards-aware variable-length MIDI');
  } else {
    assert.equal(profileOptions.length, 0,
      'Default stress uses the fresh two-CC controller profile');
    assert.equal(threeByteOnly, true,
      'Default stress uses conservative three-byte framing');
  }
  assert(stressDurationMs > 1000, 'Scheduler stress must exceed one simulated second');
  const phaseCount = expressive ? 32 : 1;
  const profile = expressive ? 'saved' : 'fresh';
  const traces = [];
  for (let phase = 0; phase < phaseCount; ++phase) {
    const trace = run(flash, nominalBaud, phase, profile, threeByteOnly, audioMuted,
      'schedulerStress', 'valid-default');
    assertTiming(trace);
    traces.push(trace);
  }
  assert.equal(new Set(traces.map(trace => trace.phaseSignature)).size, phaseCount,
    'Scheduler stress phase vectors must be unique');

  const controllerAgeCycles = {};
  for (const trace of traces) {
    for (const [name, age] of Object.entries(trace.stressMetrics.controllerAgeCycles)) {
      controllerAgeCycles[name] = Math.max(controllerAgeCycles[name] || 0, age);
    }
  }
  const rodReservationDeferrals = traces.reduce((sum, trace) =>
    sum + trace.stressMetrics.rodReservationDeferrals, 0);
  if (expressive) {
    assert(rodReservationDeferrals > 0,
      'The 32-phase expressive stress did not force the paired-rod legato deferral path');
  }
  console.log(JSON.stringify({
    summary: expressive ? 'expressive scheduler stress'
      : audioMuted ? 'default scheduler stress' : 'audio scheduler stress',
    phases: phaseCount,
    durationMs: stressDurationMs,
    maxScheduledBurstBytes: Math.max(...traces.map(trace =>
      trace.stressMetrics.maxScheduledBurstBytes)),
    maxScheduledBurstWireUs: Math.max(...traces.map(trace =>
      trace.stressMetrics.maxScheduledBurstWireUs)),
    worstControllerAgeCycles: controllerAgeCycles,
    worstSchedulerSlipCycles: Math.max(...traces.map(trace =>
      trace.stressMetrics.worstSchedulerSlipCycles)),
    worstPanicAgeCycles: Math.max(...traces.map(trace =>
      trace.stressMetrics.panicAgeCycles)),
    rodReservationDeferrals,
    maxEdgeToReturn: Math.max(...traces.map(trace => trace.maxEdgeToReturn)),
    completedSamples: traces.reduce((sum, trace) => sum + trace.completedSamples, 0),
    overlaps: traces.reduce((sum, trace) => sum + trace.overlaps, 0),
  }));
} else if (options.has('--sweep')) {
  assert.equal(nominalBaud, 31250, 'The phase sweep uses a 31,250-baud build');
  assert.equal(profileOptions.length, 0, 'The sweep selects its own profiles');
  assert.equal(calibrationProfileOptions.length, 0,
    'The sweep uses the normal valid calibration profile');
  assert.equal(scenarioName, 'baseline', 'The sweep selects the baseline scenario');
  for (const profile of ['fresh', 'saved']) {
    const traces = Array.from({length: 16}, (_, phase) =>
      run(flash, nominalBaud, phase, profile, threeByteOnly, audioMuted));
    for (const trace of traces) assertTiming(trace);
    for (const trace of traces) console.log(JSON.stringify(trace));
    const worst = traces.reduce((a, b) => a.maxEdgeToReturn > b.maxEdgeToReturn ? a : b);
    const totalOverlaps = traces.reduce((n, trace) => n + trace.overlaps, 0);
    assert.equal(totalOverlaps, 0, profile + ' sweep must have zero deadline overlaps');
    assert(worst.maxEdgeToReturn < samplePeriod,
      profile + ' sweep ISR return must remain below 512 cycles');
    console.log(JSON.stringify({
      summary: profile, traces: traces.length, worstPhase: worst.phase,
      maxEdgeToReturn: worst.maxEdgeToReturn,
      completedSamples: traces.reduce((n, trace) => n + trace.completedSamples, 0),
      overlaps: totalOverlaps,
    }));
  }
} else {
  const profile = profileOptions.length ? profileOptions[0].slice(2) : 'fresh';
  assert(scenarioName !== 'channelChange' || profile === 'saved',
    'The channel-change regression requires --saved');
  assert(scenarioName !== 'aftertouchToggle' || !threeByteOnly,
    'The aftertouch toggle regression requires --variable-length');
  const trace = run(flash, nominalBaud, 0, profile, threeByteOnly, audioMuted,
    scenarioName, calibrationProfile);
  console.log(JSON.stringify(trace));
  assertTiming(trace);
}

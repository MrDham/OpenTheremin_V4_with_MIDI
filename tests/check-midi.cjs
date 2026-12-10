// Compile the Uno sketch with the transport and default controller settings under test.
// From the repo root, install the test-only emulator and run (Node.js 18+):
//   npm install --prefix tests --no-save --package-lock=false avr8js@0.21.1
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --saved
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --corrupt
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --legacy
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --wrap
//   node tests/check-midi.cjs path/to/Open_Theremin_V4.ino.hex 31250 --sweep
// A single run accepts nominal baud 31250, 57600, or 115200. Bridge-safe
// three-byte framing and muted audio are the defaults. The sweep compares 16
// oscillator and button phases with fresh and saved synth settings.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const avr = require('avr8js');

const cpuHz = 16000000;
const cyclesPerMs = cpuHz / 1000;
const samplePeriod = 512;
const settingsMagic = 0x324d544f;
const settingsVersion = 2;
const settingsPayloadSize = 15;
const settingsRecordSize = 25;
const settingsSlotA = 32;
const settingsSlotB = 64;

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
    const {cycle, value: status} = bytes[i++];
    assert(status >= 0x80 && status < 0xf0, 'Expected a MIDI channel status');
    const type = status >> 4;
    const length = type === 12 || type === 13 ? 1 : 2;
    const data = bytes.slice(i, i + length).map(byte => byte.value);
    assert.equal(data.length, length, 'Incomplete MIDI message');
    assert(data.every(value => value < 128), 'Invalid MIDI data byte');
    messages.push({cycle, status, data});
    i += length;
  }
  return messages;
}

function run(flash, nominalBaud, phase, profile, threeByteOnly, audioMuted) {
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
  adc.channelValues.fill(2.5);

  // Seed 700 Hz calibration baselines. Fresh settings leave the MIDI area erased.
  const eeprom = new avr.EEPROMMemoryBackend(1024);
  const calibration = new DataView(eeprom.memory.buffer);
  calibration.setInt16(0, 2048, true);
  calibration.setInt16(2, 2048, true);
  calibration.setInt32(4, 22857, true);
  calibration.setInt32(8, 22857, true);
  let expectedSettings = null;
  if (profile === 'saved') {
    eeprom.memory.set(makeSettingsRecord(savedSettings, 7), settingsSlotA);
    expectedSettings = savedSettings;
  } else if (profile === 'corrupt') {
    const corrupt = makeSettingsRecord(savedSettings, 7);
    corrupt[23] ^= 1;
    eeprom.memory.set(corrupt, settingsSlotA);
  } else if (profile === 'bad-pair') {
    eeprom.memory.set(makeSettingsRecord({...savedSettings, rodCc: 74, rodCcLow: 48}, 7), settingsSlotA);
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
  } else if (profile === 'legacy') {
    calibration.setUint16(12, 0x5555, true);
    calibration.setUint16(14, 1, true);
    eeprom.memory.set([2, 0, 2, 2, 2, 10, 1, 1, 1, 11, 16, 48], 16);
    calibration.setUint32(28, 128, true);
  }
  new avr.AVREEPROM(cpu, eeprom);
  const bytes = [];
  const audioBytes = [];
  spi.onByte = value => {
    if (!(cpu.data[avr.portBConfig.PORT] & 0x04)) audioBytes.push(value);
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
  const muteCycle = 80 * cyclesPerMs + (phase * 1601) % 32000;
  let sampleEdge = 0, enabledEdges = 0, completedSamples = 0;
  let entry = null, serviceEdge = 0, latchPulses = 0;
  let minVectorToReturn = Infinity, maxVectorToReturn = 0, maxEdgeToReturn = 0;
  let maxEdgeToVector = 0, overlaps = 0;
  portD.addListener((value, previous) => {
    if (entry !== null && (previous & 0x80) && !(value & 0x80)) latchPulses++;
  });

  // Stop the source at 125 ms and allow the last in-flight ISR to return.
  while (cpu.cycles < 126 * cyclesPerMs) {
    if (cpu.cycles >= nextSample && nextSample < 125 * cyclesPerMs) {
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
        cpu.data[t1.ICR] = cpu.readData(t1.TCNT);
        cpu.data[t1.ICR + 1] = cpu.data[t1.TCNT + 1];
        cpu.setInterruptFlag(captureIRQ);
      }
      nextPitch += cpu.cycles < 40 * cyclesPerMs ? 9000 : 6800;
    }
    if (cpu.cycles >= nextVolume) {
      volume = !volume;
      portD.setPin(2, volume);
      nextVolume += cpu.cycles < 40 * cyclesPerMs ? 7500 : 9800;
    }
    const press = cpu.cycles >= muteCycle && cpu.cycles < muteCycle + 20 * cyclesPerMs;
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
  const saved = expectedSettings !== null;
  const channel = saved ? expectedSettings.channel : 1;
  const pressureEnabled = saved && expectedSettings.aftertouch === 1 && !threeByteOnly;
  assert.deepEqual(statuses, saved
    ? [0x90 | channel, 0xb0 | channel, ...(pressureEnabled ? [0xd0 | channel] : []), 0xe0 | channel]
    : [0xb1]);
  if (saved) {
    assert(playing.some(m => m.status === (0x90 | channel) && m.data[1] > 0), 'Expected a synth note on');
  }
  const ccValues = new Map();
  for (const {data: [cc, value]} of playing.filter(message => message.status >> 4 === 11)) {
    if (!ccValues.has(cc)) ccValues.set(cc, new Set());
    ccValues.get(cc).add(value);
  }
  const controls = [...ccValues.keys()].sort((a, b) => a - b);
  const expectedControls = saved
    ? [expectedSettings.loopCc, expectedSettings.rodCc, expectedSettings.rodCcLow]
        .filter(value => value < 128).sort((a, b) => a - b)
    : [7, 18];
  assert.deepEqual(controls, expectedControls);
  for (const values of ccValues.values()) assert(values.size > 1, 'Expected a changing controller');
  const muted = messages.filter(message => message.cycle >= muteCycle);
  // Previously queued performance bytes may finish after the button edge.
  // The final three messages must silence the current note and channel.
  const shutdown = muted.slice(-3);
  assert.equal(shutdown.length, 3, 'Missing mute sequence');
  const lastNoteOn = messages.slice(0, -3).reverse().find(m => m.status === (0x90 | channel) && m.data[1] > 0);
  const expectedNote = saved ? lastNoteOn.data[0] : 0;
  assert.deepEqual(shutdown.map(({status, data}) => [status, ...data]), [
    [0x90 | channel, expectedNote, 0],
    [0xb0 | channel, 123, 0], [0xb0 | channel, 120, 0],
  ]);
  if (!phase && !saved && profile !== 'legacy') assert.equal(muted.length, 3);
  return {
    nominalBaud, actualBaud: serial.baudRate,
    framing: threeByteOnly ? 'three-byte' : 'variable-length', messages: messages.length,
    bytes: bytes.length, profile, phase, statuses, controls, audioBytes: audioBytes.length,
    enabledEdges, completedSamples,
    minVectorToReturn, maxVectorToReturn, maxEdgeToVector, maxEdgeToReturn, overlaps,
  };
}

const [, , path, baudArg, ...args] = process.argv;
const nominalBaud = Number(baudArg);
const profileNames = ['--saved', '--corrupt', '--bad-pair', '--torn', '--dual', '--wrap', '--legacy'];
const validOptions = new Set(['--sweep', '--variable-length', '--audio-enabled', ...profileNames]);
const profileOptions = args.filter(value => profileNames.includes(value));
const options = new Set(args);
assert(path && [31250, 57600, 115200].includes(nominalBaud)
    && args.every(value => validOptions.has(value))
    && options.size === args.length
    && profileOptions.length <= 1,
  'Usage: node tests/check-midi.cjs <Uno .hex> <31250|57600|115200> '
    + '[--saved|--corrupt|--bad-pair|--torn|--dual|--wrap|--legacy] '
    + '[--variable-length] [--audio-enabled] [--sweep]');
const flash = loadUnoFlash(path);
const threeByteOnly = !options.has('--variable-length');
const audioMuted = !options.has('--audio-enabled');
if (options.has('--sweep')) {
  assert.equal(nominalBaud, 31250, 'The phase sweep uses a 31,250-baud build');
  assert.equal(profileOptions.length, 0, 'The sweep selects its own profiles');
  for (const profile of ['fresh', 'saved']) {
    const traces = Array.from({length: 16}, (_, phase) =>
      run(flash, nominalBaud, phase, profile, threeByteOnly, audioMuted));
    for (const trace of traces) console.log(JSON.stringify(trace));
    const worst = traces.reduce((a, b) => a.maxEdgeToReturn > b.maxEdgeToReturn ? a : b);
    console.log(JSON.stringify({
      summary: profile, traces: traces.length, worstPhase: worst.phase,
      maxEdgeToReturn: worst.maxEdgeToReturn,
      completedSamples: traces.reduce((n, trace) => n + trace.completedSamples, 0),
      overlaps: traces.reduce((n, trace) => n + trace.overlaps, 0),
    }));
  }
} else {
  const profile = profileOptions.length ? profileOptions[0].slice(2) : 'fresh';
  const trace = run(flash, nominalBaud, 0, profile, threeByteOnly, audioMuted);
  console.log(JSON.stringify(trace));
  assert.equal(trace.overlaps, 0, 'Sample deadline missed under the reference stimulus');
}

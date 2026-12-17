#!/usr/bin/env node
'use strict';

// Exercise the real firmware path for a missing 31.25 kHz reference clock.
// The Function button is held long enough to enter calibration, then GetQ()
// must time out from Timer2 rather than waiting forever on PD3.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const avr = require('avr8js');

const cpuHz = 16000000;
const cyclesPerMs = cpuHz / 1000;
const sampleHalfPeriod = 256;
const settingsSlotA = 32;
const settingsMagic = 0x324d544f;
const settingsVersion = 2;
const settingsPayloadSize = 15;
const settingsRecordSize = 25;
const calibrationSlotA = 96;
const calibrationMagic = 0x3143544f;
const calibrationVersion = 1;
const calibrationPayloadSize = 12;
const calibrationRecordSize = 22;
const ledMask = 0x30;

const savedCalibration = Object.freeze({
  pitchDac: 1234,
  volumeDac: 2345,
  pitchPeriod: 22857,
  volumePeriod: 22857,
});

const savedSettings = Object.freeze({
  registerValue: 2,
  wavetable: 0,
  channel: 2,
  bendRange: 2,
  trigger: 10,
  aftertouch: 1,
  legato: 1,
  pitchBend: 1,
  loopCc: 11,
  rodCc: 16,
  rodCcLow: 48,
  rodScale: 128,
});

function loadUnoFlash(path) {
  const flash = new Uint8Array(32768).fill(0xff);
  let base = 0;
  for (const line of fs.readFileSync(path, 'ascii').trim().split(/\r?\n/)) {
    assert.match(line, /^:[a-f\d]+$/i);
    const record = Buffer.from(line.slice(1), 'hex');
    assert.equal(record.length, record[0] + 5, 'Incomplete Intel HEX record');
    assert.equal(record.reduce((sum, value) => sum + value, 0) & 255, 0,
      'Intel HEX checksum');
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

function crc16(data) {
  let crc = 0xffff;
  for (const value of data) {
    crc ^= value << 8;
    for (let bit = 0; bit < 8; ++bit) {
      crc = ((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1) & 0xffff;
    }
  }
  return crc;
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
  record.writeUInt16LE(crc16(record.subarray(4, 20)), 20);
  return record;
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
  record.writeUInt16LE(crc16(record.subarray(4, 23)), 23);
  return record;
}

const [, , hexPath, flag] = process.argv;
const audioEnabled = flag === '--audio-enabled';
assert(hexPath && process.argv.length === (audioEnabled ? 4 : 3),
  'Usage: node tests/check-calibration-timeout.cjs <Uno .hex> [--audio-enabled]');
// Three 150 ms prompts precede the missing-reference measurement.
const promptMs = audioEnabled ? 450 : 0;

const cpu = new avr.CPU(loadUnoFlash(hexPath));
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

const eeprom = new avr.EEPROMMemoryBackend(1024);
eeprom.memory.set(makeCalibrationRecord(savedCalibration, 7), calibrationSlotA);
eeprom.memory.set(makeSettingsRecord(savedSettings, 7), settingsSlotA);
const eepromBefore = eeprom.memory.slice();
new avr.AVREEPROM(cpu, eeprom);

const dac2Bytes = [];
const stoppedAudioBytes = [];
const midiBytes = [];
spi.onByte = value => {
  if (audioEnabled && !(cpu.data[avr.portBConfig.PORT] & 0x04)
      && !(cpu.data[avr.INT1.EIMSK] & 2)) stoppedAudioBytes.push(value);
  if (!(cpu.data[avr.portBConfig.PORT] & 0x02)) {
    assert(cpu.data[avr.portBConfig.PORT] & 0x04, 'U6 and DAC2 both selected');
    // PD3 is absent, so inspect exclusion even if no interrupt happens to fire.
    if (dac2Bytes.length >= 4) {
      assert(!(cpu.data[avr.INT1.EIMSK] & 2) || !cpu.interruptsEnabled,
        'Calibration restore must exclude the audio ISR while using SPI');
    }
    dac2Bytes.push(value);
  }
  cpu.addClockEvent(() => spi.completeTransfer(0), spi.transferCycles);
};
serial.onByteTransmit = value => midiBytes.push({cycle: cpu.cycles, value});

portD.setPin(6, true);
const timer2 = avr.timer2Config;
const timer2Snapshot = () => ({
  controlA: cpu.data[timer2.TCCRA],
  controlB: cpu.data[timer2.TCCRB],
  interruptMask: cpu.data[timer2.TIMSK],
});

// avr8js models Timer1 but not the Uno's PB0-to-ICP1 wire. Reproduce that
// hardware link while the normal play clock is active before calibration.
const timer1 = avr.timer1Config;
const captureIRQ = {
  address: timer1.captureInterrupt,
  enableRegister: timer1.TIMSK,
  enableMask: 0x20,
  flagRegister: timer1.TIFR,
  flagMask: 0x20,
};

const shortPressCycle = 100 * cyclesPerMs;
const shortReleaseCycle = shortPressCycle + 20 * cyclesPerMs;
const resumeClockCycle = shortReleaseCycle + 30 * cyclesPerMs;
const longPressCycle = 200 * cyclesPerMs;
const absoluteDeadline = longPressCycle + (4400 + promptMs) * cyclesPerMs;
let sample = false;
let pitch = false;
let volume = false;
let buttonDown = false;
let sampleClockEnabled = true;
let shortPressApplied = false;
let shortReleaseApplied = false;
let clockResumed = false;
let longPressApplied = false;
let nextSample = 256;
let nextPitch = 3500;
let nextVolume = 7100;
let savedTimer2 = null;
let enteredCycle = null;
let failedCycle = null;
let releaseCycle = null;
let ledState = null;

while (cpu.cycles < absoluteDeadline) {
  if (!shortPressApplied && cpu.cycles >= shortPressCycle) {
    // A short Mute tap must panic synchronously even when the scheduler clock
    // disappears at the same instant. Otherwise a receiver can retain a note.
    sampleClockEnabled = false;
    sample = false;
    portD.setPin(3, false);
    portD.setPin(6, false);
    buttonDown = true;
    shortPressApplied = true;
  }
  if (!shortReleaseApplied && cpu.cycles >= shortReleaseCycle) {
    portD.setPin(6, true);
    buttonDown = false;
    shortReleaseApplied = true;
  }
  if (!clockResumed && cpu.cycles >= resumeClockCycle) {
    sampleClockEnabled = true;
    sample = false;
    portD.setPin(3, false);
    nextSample = cpu.cycles + sampleHalfPeriod;
    clockResumed = true;
  }
  if (!longPressApplied && cpu.cycles >= longPressCycle) {
    // Freeze the reference input again for the complete calibration attempt.
    sampleClockEnabled = false;
    sample = false;
    portD.setPin(3, false);
    savedTimer2 = timer2Snapshot();
    portD.setPin(6, false);
    buttonDown = true;
    longPressApplied = true;
  }

  if (sampleClockEnabled && cpu.cycles >= nextSample) {
    sample = !sample;
    portD.setPin(3, sample);
    nextSample += sampleHalfPeriod;
  }
  if (cpu.cycles >= nextPitch) {
    pitch = !pitch;
    portB.setPin(0, pitch);
    if (pitch && (cpu.data[timer1.TCCRB] & 0x40)) {
      cpu.data[timer1.ICR] = cpu.readData(timer1.TCNT);
      cpu.data[timer1.ICR + 1] = cpu.data[timer1.TCNT + 1];
      cpu.setInterruptFlag(captureIRQ);
    }
    nextPitch += cpu.cycles < 40 * cyclesPerMs ? 9000 : 6800;
  }
  if (cpu.cycles >= nextVolume) {
    volume = !volume;
    portD.setPin(2, volume);
    nextVolume += cpu.cycles < 40 * cyclesPerMs ? 7500 : 9800;
  }

  avr.avrInstruction(cpu);
  cpu.tick();

  const currentLeds = cpu.data[avr.portCConfig.PORT] & ledMask;
  if (currentLeds !== ledState) {
    ledState = currentLeds;
    if (longPressApplied && buttonDown && enteredCycle === null
        && cpu.cycles >= longPressCycle + 2050 * cyclesPerMs
        && currentLeds === ledMask) {
      enteredCycle = cpu.cycles;
    } else if (enteredCycle !== null && failedCycle === null && currentLeds === 0) {
      failedCycle = cpu.cycles;
      // Release only after the firmware has latched the failure result. Resume
      // the external clock to prove normal play can continue after the abort.
      portD.setPin(6, true);
      buttonDown = false;
      releaseCycle = cpu.cycles;
      sampleClockEnabled = true;
      sample = false;
      portD.setPin(3, false);
      nextSample = cpu.cycles + sampleHalfPeriod;
    }
  }

  if (releaseCycle !== null && cpu.cycles >= releaseCycle + 100 * cyclesPerMs) break;
}

assert(savedTimer2, 'Function-button stimulus was not applied');
assert(enteredCycle !== null,
  'The long Function hold never reached the calibration branch');
assert(failedCycle !== null,
  'Missing PD3 reference clock did not leave calibration before the deadline');
assert(releaseCycle !== null && cpu.cycles >= releaseCycle + 100 * cyclesPerMs,
  'Firmware did not continue running after the timed-out calibration');

assert(shortPressApplied && shortReleaseApplied && clockResumed,
  'Short no-clock Mute stimulus was not completed');
const channel = savedSettings.channel;
const activeNotes = new Set();
let latestPositiveNote = null;
for (let index = 0; index + 2 < midiBytes.length; index += 3) {
  const message = midiBytes.slice(index, index + 3);
  if (message[0].cycle >= shortPressCycle) break;
  if (message[0].value === (0x90 | channel)) {
    if (message[2].value > 0) {
      activeNotes.add(message[1].value);
      latestPositiveNote = message[1].value;
    } else {
      activeNotes.delete(message[1].value);
    }
  }
}
const activeNote = activeNotes.has(latestPositiveNote)
  ? latestPositiveNote : [...activeNotes].at(-1);
assert(activeNote !== undefined && activeNote !== null,
  'No-clock Mute regression requires an active saved-profile note before the tap');
const panicValues = [
  0x90 | channel, activeNote, 0,
  0xb0 | channel, 123, 0,
  0xb0 | channel, 120, 0,
];
let panicStart = -1;
for (let index = 0; index + panicValues.length <= midiBytes.length; ++index) {
  if (midiBytes[index].cycle < shortPressCycle) continue;
  if (panicValues.every((value, offset) => midiBytes[index + offset].value === value)) {
    panicStart = index;
    break;
  }
}
assert(panicStart >= 0,
  'Short Mute tap without PD3 must emit contiguous Note Off, CC123, and CC120');
const mutePanicCycles = midiBytes[panicStart].cycle - shortPressCycle;
assert(mutePanicCycles >= 0 && mutePanicCycles < 10 * cyclesPerMs,
  `No-clock Mute panic was not prompt: ${mutePanicCycles} cycles`);
assert(midiBytes[panicStart + 8].cycle < resumeClockCycle,
  'Mute panic must finish before the external scheduler clock resumes');

const holdCycles = enteredCycle - longPressCycle;
const timeoutCycles = failedCycle - enteredCycle - promptMs * cyclesPerMs;
assert(holdCycles >= 2050 * cyclesPerMs && holdCycles < 2150 * cyclesPerMs,
  `Calibration hold deadline was outside tolerance: ${holdCycles} cycles`);
assert(timeoutCycles >= 1980 * cyclesPerMs && timeoutCycles < 2050 * cyclesPerMs,
  `GetQ capture timeout was outside tolerance: ${timeoutCycles} cycles`);
assert.equal(cpu.data[avr.portCConfig.PORT] & ledMask, 0,
  'Calibration failure LEDs must remain latched with both LEDs off');
assert.deepEqual(timer2Snapshot(), savedTimer2,
  'Calibration timeout must restore the prior Timer2 control and interrupt mask');
assert.deepEqual(eeprom.memory, eepromBefore,
  'Failed calibration must leave every EEPROM byte unchanged');

assert(cpu.data[avr.INT1.EIMSK] & 2, 'Calibration must resume the sample interrupt');
if (audioEnabled) {
  assert.deepEqual(stoppedAudioBytes, [0x78, 0x00],
    'Silence the last prompt sample before the calibration measurements');
}
assert.equal(dac2Bytes.length, 8, 'Expected startup and rollback DAC2 pairs');
const dac2Words = [];
for (let index = 0; index < dac2Bytes.length; index += 2) {
  dac2Words.push((dac2Bytes[index] << 8) | dac2Bytes[index + 1]);
}
const expectedDac2Words = [
  0x7000 | savedCalibration.pitchDac,
  0xf000 | savedCalibration.volumeDac,
];
assert.deepEqual(dac2Words.slice(0, 2), expectedDac2Words,
  'Startup must apply the saved calibration');
assert.deepEqual(dac2Words.slice(-2), expectedDac2Words,
  'Timed-out calibration must restore the prior runtime DAC values');
assert.equal(midiBytes.length >= 18, true,
  'Mute and calibration entry must each emit a complete MIDI panic');

console.log(JSON.stringify({
  test: 'calibration-reference-timeout',
  noClockMutePanicCycles: mutePanicCycles,
  noClockMutePanicMs: mutePanicCycles / cyclesPerMs,
  holdCycles,
  holdMs: holdCycles / cyclesPerMs,
  promptMs,
  timeoutCycles,
  timeoutMs: timeoutCycles / cyclesPerMs,
  finalLeds: 'both-off',
  timer2Restored: true,
  eepromPreserved: true,
  restoredDac2Words: dac2Words.slice(-2),
}));

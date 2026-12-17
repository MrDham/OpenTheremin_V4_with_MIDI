#!/usr/bin/env node
'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const avr = require('avr8js');

const cpuHz = 16000000;
const calibrationMagic = 0x3143544f;
const calibrationVersion = 1;
const calibrationPayloadSize = 12;
const calibrationRecordSize = 22;
const calibrationSlotA = 96;
const calibrationSlotB = 128;

const legacyCalibration = Object.freeze({
  pitchDac: 1111,
  volumeDac: 2222,
  pitchPeriod: 22000,
  volumePeriod: 24000,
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
    for (let bit = 0; bit < 8; bit++) {
      crc = ((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1) & 0xffff;
    }
  }
  return crc;
}

function writeLegacyCalibration(memory, calibration) {
  const legacy = Buffer.alloc(calibrationPayloadSize);
  legacy.writeInt16LE(calibration.pitchDac, 0);
  legacy.writeInt16LE(calibration.volumeDac, 2);
  legacy.writeInt32LE(calibration.pitchPeriod, 4);
  legacy.writeInt32LE(calibration.volumePeriod, 8);
  memory.set(legacy, 0);
}

function recordIsValid(memory, address) {
  const record = Buffer.from(memory.slice(address, address + calibrationRecordSize));
  return record.readUInt32LE(0) === calibrationMagic
    && record[4] === calibrationVersion
    && record[5] === calibrationPayloadSize
    && record.readUInt16LE(20) === crc16(record.subarray(4, 20));
}

function recordPayload(memory, address) {
  const record = Buffer.from(memory.slice(address, address + calibrationRecordSize));
  return {
    pitchDac: record.readUInt16LE(8),
    volumeDac: record.readUInt16LE(10),
    pitchPeriod: record.readUInt32LE(12),
    volumePeriod: record.readUInt32LE(16),
  };
}

function bootUntilCalibrationApplied(flash, eeprom) {
  const cpu = new avr.CPU(flash);
  new avr.AVRIOPort(cpu, avr.portBConfig);
  new avr.AVRIOPort(cpu, avr.portCConfig);
  const portD = new avr.AVRIOPort(cpu, avr.portDConfig);
  const spi = new avr.AVRSPI(cpu, avr.spiConfig, cpuHz);
  new avr.AVREEPROM(cpu, eeprom);

  const dac2Bytes = [];
  spi.onByte = value => {
    if (!(cpu.data[avr.portBConfig.PORT] & 0x02)) dac2Bytes.push(value);
    cpu.addClockEvent(() => spi.completeTransfer(0), spi.transferCycles);
  };
  portD.setPin(6, true);

  const deadline = cpuHz / 4;
  while (dac2Bytes.length < 4 && cpu.cycles < deadline) {
    avr.avrInstruction(cpu);
    cpu.tick();
  }
  assert.equal(dac2Bytes.length, 4,
    'Firmware did not apply pitch and volume calibration before the boot deadline');
  return [
    (dac2Bytes[0] << 8) | dac2Bytes[1],
    (dac2Bytes[2] << 8) | dac2Bytes[3],
  ];
}

const [, , hexPath] = process.argv;
assert(hexPath && process.argv.length === 3,
  'Usage: node tests/check-calibration-store.cjs <Uno .hex>');

const flash = loadUnoFlash(hexPath);
const eeprom = new avr.EEPROMMemoryBackend(1024);
writeLegacyCalibration(eeprom.memory, legacyCalibration);
const legacyBefore = eeprom.memory.slice(0, calibrationPayloadSize);
const erasedSlotB = new Uint8Array(calibrationRecordSize).fill(0xff);
const expectedDac2Words = [
  0x7000 | legacyCalibration.pitchDac,
  0xf000 | legacyCalibration.volumeDac,
];

// Drop the first magic byte during the commit-last phase. The payload and CRC
// reach EEPROM, but readback must reject the incomplete record and invalidate
// the destination. This is an emulator-only power/write-fault injection.
const writeMemory = eeprom.writeMemory.bind(eeprom);
let faultEnabled = true;
let droppedWrites = 0;
eeprom.writeMemory = (address, value) => {
  if (faultEnabled && address === calibrationSlotA) {
    droppedWrites++;
    return;
  }
  writeMemory(address, value);
};

const firstBootDac2Words = bootUntilCalibrationApplied(flash, eeprom);
assert.equal(droppedWrites, 1, 'The first boot must exercise exactly one dropped commit write');
assert.deepEqual(firstBootDac2Words, expectedDac2Words,
  'A failed migration must still apply the valid legacy calibration in RAM');
assert.deepEqual(eeprom.memory.slice(0, calibrationPayloadSize), legacyBefore,
  'A failed migration must preserve legacy bytes 0..11');
assert(!recordIsValid(eeprom.memory, calibrationSlotA),
  'Readback failure must leave slot A invalid');
assert(eeprom.memory.slice(calibrationSlotA, calibrationSlotA + 4)
  .every(value => value === 0xff),
'Readback failure must invalidate the complete destination magic');
assert.deepEqual(eeprom.memory.slice(calibrationSlotB,
  calibrationSlotB + calibrationRecordSize), erasedSlotB,
'A failed first migration must not touch slot B');

// A fresh CPU with the same EEPROM models the next power-on. Removing the
// fault must let load() retry from the preserved legacy block and commit slot A.
faultEnabled = false;
const secondBootDac2Words = bootUntilCalibrationApplied(flash, eeprom);
assert.deepEqual(secondBootDac2Words, expectedDac2Words,
  'The retry must apply the same antenna calibration');
assert.deepEqual(eeprom.memory.slice(0, calibrationPayloadSize), legacyBefore,
  'A successful retry must still preserve legacy bytes 0..11');
assert(recordIsValid(eeprom.memory, calibrationSlotA),
  'The next boot must retry and commit a valid slot-A record');
assert.equal(new DataView(eeprom.memory.buffer).getUint16(calibrationSlotA + 6, true), 1,
  'The recovered migration must use sequence 1');
assert.deepEqual(recordPayload(eeprom.memory, calibrationSlotA), legacyCalibration,
  'The recovered record must reproduce the complete legacy payload');
assert.deepEqual(eeprom.memory.slice(calibrationSlotB,
  calibrationSlotB + calibrationRecordSize), erasedSlotB,
'A successful first record must leave slot B erased');

console.log(JSON.stringify({
  test: 'calibration-store-fault-retry',
  droppedWrites,
  firstBootDac2Words,
  secondBootDac2Words,
  migratedSequence: 1,
  legacyPreserved: true,
}));

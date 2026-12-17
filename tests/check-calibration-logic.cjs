#!/usr/bin/env node
'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const avr = require('avr8js');

const cpuHz = 16000000;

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

const [, , hexPath] = process.argv;
assert(hexPath, 'Usage: node tests/check-calibration-logic.cjs <Uno .hex>');

const cpu = new avr.CPU(loadUnoFlash(hexPath));
new avr.AVRIOPort(cpu, avr.portBConfig);
new avr.AVRIOPort(cpu, avr.portCConfig);
new avr.AVRIOPort(cpu, avr.portDConfig);
new avr.AVRTimer(cpu, avr.timer0Config);
new avr.AVRTimer(cpu, avr.timer1Config);
new avr.AVRTimer(cpu, avr.timer2Config);
const serial = new avr.AVRUSART(cpu, avr.usart0Config, cpuHz);

let output = '';
serial.onByteTransmit = value => {
  output += String.fromCharCode(value);
};

const deadline = 250 * (cpuHz / 1000);
while (!output.includes('\n') && cpu.cycles < deadline) {
  avr.avrInstruction(cpu);
  cpu.tick();
}

assert(output.includes('\n'),
  `Calibration logic test timed out after ${cpu.cycles} cycles; output=${JSON.stringify(output)}`);
assert.match(output, /^PASS \d+\r?\n$/,
  `Calibration logic firmware reported failure: ${JSON.stringify(output)}`);
assert.equal(output.trim(), 'PASS 36');

console.log(JSON.stringify({
  test: 'calibration-logic',
  result: output.trim(),
  cycles: cpu.cycles,
}));

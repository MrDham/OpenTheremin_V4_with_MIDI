#!/usr/bin/env node
'use strict';

const assert = require('node:assert/strict');
const childProcess = require('node:child_process');
const fs = require('node:fs');
const path = require('node:path');

const repoRoot = path.resolve(__dirname, '..');
const sketchPath = path.join(repoRoot, 'Software', 'Open_Theremin_V4');
const harnessPath = path.join(__dirname, 'check-midi.cjs');
const calibrationLogicSketchPath = path.join(__dirname, 'calibration_logic_test');
const calibrationLogicHarnessPath = path.join(__dirname, 'check-calibration-logic.cjs');
const calibrationStoreHarnessPath = path.join(__dirname, 'check-calibration-store.cjs');
const calibrationTimeoutHarnessPath = path.join(__dirname, 'check-calibration-timeout.cjs');
const defaultBuildRoot = path.join(__dirname, '.build');

function failUsage(message) {
  if (message) console.error(message);
  console.error('Usage: node tests/run-verification.cjs [--skip-build] [--build-root <directory>]');
  process.exit(2);
}

let skipBuild = false;
let buildRoot = defaultBuildRoot;
for (let index = 2; index < process.argv.length; index++) {
  const argument = process.argv[index];
  if (argument === '--skip-build') {
    if (skipBuild) failUsage('Duplicate --skip-build option');
    skipBuild = true;
  } else if (argument === '--build-root') {
    if (++index >= process.argv.length) failUsage('Missing value for --build-root');
    buildRoot = path.resolve(process.argv[index]);
  } else if (argument === '--help' || argument === '-h') {
    failUsage();
  } else {
    failUsage('Unknown option: ' + argument);
  }
}

const controllerFlag = '-DOT_CONTROLLER_PROFILE=1';
const controllerProfile = Object.freeze({name: 'controller', flags: [controllerFlag]});
const buildProfiles = Object.freeze([
  Object.freeze({name: 'instrument', flags: []}),
  controllerProfile,
  Object.freeze({name: 'audio', flags: [controllerFlag, '-DOT_MUTE_AUDIO=0']}),
  Object.freeze({name: 'usb115', flags: [controllerFlag, '-DOT_MIDI_BAUD=115200UL']}),
  Object.freeze({name: 'native-din', flags: [controllerFlag, '-DOT_MIDI_THREE_BYTE_ONLY=0']}),
]);

function displayArgument(argument) {
  return /[\s"]/.test(argument) ? JSON.stringify(argument) : argument;
}

function runCommand(command, args, label) {
  console.log('\n==> ' + label);
  console.log([command, ...args].map(displayArgument).join(' '));
  const result = childProcess.spawnSync(command, args, {
    cwd: repoRoot,
    env: process.env,
    stdio: 'inherit',
  });
  if (result.error) throw result.error;
  assert.equal(result.status, 0, label + ' failed with exit code ' + result.status);
}

function buildPathFor(profile) {
  return path.join(buildRoot, profile.name);
}

function hexPathFor(profile) {
  return path.join(buildPathFor(profile), 'Open_Theremin_V4.ino.hex');
}

function calibrationLogicBuildPath() {
  return path.join(buildRoot, 'calibration-logic');
}

function calibrationLogicHexPath() {
  return path.join(calibrationLogicBuildPath(), 'calibration_logic_test.ino.hex');
}

function compile(profile) {
  const profileBuildPath = buildPathFor(profile);
  fs.mkdirSync(profileBuildPath, {recursive: true});
  const args = [
    'compile',
    '--fqbn', 'arduino:avr:uno',
    '--warnings', 'all',
    '--clean',
    '--build-path', profileBuildPath,
  ];
  if (profile.flags.length) {
    args.push('--build-property', 'compiler.cpp.extra_flags=' + profile.flags.join(' '));
  }
  args.push(sketchPath);
  runCommand(process.env.ARDUINO_CLI || 'arduino-cli', args, 'compile ' + profile.name);
  assert(fs.existsSync(hexPathFor(profile)),
    'Arduino CLI did not produce the expected HEX: ' + hexPathFor(profile));
}

function compileCalibrationLogic() {
  const outputPath = calibrationLogicBuildPath();
  fs.mkdirSync(outputPath, {recursive: true});
  runCommand(process.env.ARDUINO_CLI || 'arduino-cli', [
    'compile',
    '--fqbn', 'arduino:avr:uno',
    '--warnings', 'all',
    '--clean',
    '--build-path', outputPath,
    '--build-property', `compiler.cpp.extra_flags=-I${sketchPath}`,
    calibrationLogicSketchPath,
  ], 'compile calibration logic test');
  assert(fs.existsSync(calibrationLogicHexPath()),
    'Arduino CLI did not produce the calibration logic test HEX: '
      + calibrationLogicHexPath());
}

function verify(profileName, baud, options, label) {
  const profile = buildProfiles.find(candidate => candidate.name === profileName);
  assert(profile, 'Unknown build profile: ' + profileName);
  const hexPath = hexPathFor(profile);
  assert(fs.existsSync(hexPath),
    'Missing prebuilt HEX for ' + profileName + ': ' + hexPath);
  runCommand(process.execPath, [harnessPath, hexPath, String(baud), ...options], label);
}

if (!skipBuild) {
  for (const profile of buildProfiles) compile(profile);
  compileCalibrationLogic();
} else {
  console.log('Using prebuilt HEX files under ' + buildRoot);
}

assert(fs.existsSync(calibrationLogicHexPath()),
  'Missing prebuilt calibration logic test HEX: ' + calibrationLogicHexPath());
runCommand(process.execPath, [calibrationLogicHarnessPath, calibrationLogicHexPath()],
  'calibration logic: deterministic AVR tests');
runCommand(process.execPath, [calibrationStoreHarnessPath, hexPathFor(controllerProfile)],
  'calibration store: interrupted-write and retry tests');
runCommand(process.execPath, [calibrationTimeoutHarnessPath, hexPathFor(controllerProfile)],
  'calibration: missing reference-clock timeout and rollback');

verify('instrument', 31250, ['--instrument', '--note-attack'],
  'instrument: CC7 before Note On with either paired rod assignment');
verify('instrument', 31250, ['--instrument', '--sweep'],
  'instrument: fresh and saved synth settings across 16 phases');
verify('instrument', 31250, ['--instrument', '--audio-play'],
  'instrument: register changes, pitch bend, timbres and mute');
verify('instrument', 31250, ['--instrument', '--saved-controller'],
  'instrument: saved CC-only settings override note defaults');
verify('instrument', 31250, ['--instrument', '--corrupt'],
  'instrument: CRC-corrupt settings fall back to instrument defaults');
verify('instrument', 31250, ['--instrument', '--both-invalid'],
  'instrument: two invalid records fall back to instrument defaults');

verify('controller', 31250, ['--note-attack'], 'controller: saved synth note attacks');
verify('audio', 31250, ['--audio-enabled', '--note-attack'], 'audio: saved synth note attacks');
verify('controller', 31250, ['--volume-response'], 'controller: volume steps and steady holds');
verify('audio', 31250, ['--volume-response', '--audio-enabled'], 'audio: volume steps and steady holds');
verify('instrument', 31250, ['--volume-response', '--instrument'], 'instrument: volume and quiet attacks');

const controllerCases = Object.freeze([
  Object.freeze({label: 'fresh defaults', options: []}),
  Object.freeze({label: 'valid saved settings', options: ['--saved']}),
  Object.freeze({label: 'CRC-corrupt settings', options: ['--corrupt']}),
  Object.freeze({label: 'invalid controller pair', options: ['--bad-pair']}),
  Object.freeze({label: 'invalid settings magic', options: ['--bad-magic']}),
  Object.freeze({label: 'invalid settings version', options: ['--bad-version']}),
  Object.freeze({label: 'invalid payload size', options: ['--bad-size']}),
  Object.freeze({label: 'both settings slots invalid', options: ['--both-invalid']}),
  Object.freeze({label: 'torn newer slot fallback', options: ['--torn']}),
  Object.freeze({label: 'newer dual-slot selection', options: ['--dual']}),
  Object.freeze({label: 'sequence wrap selection', options: ['--wrap']}),
  Object.freeze({label: 'equal-sequence tie break', options: ['--tie']}),
  Object.freeze({label: 'legacy settings erasure', options: ['--legacy']}),
  Object.freeze({label: 'valid calibration record', options: ['--cal-valid']}),
  Object.freeze({label: 'CRC-corrupt calibration record', options: ['--cal-bad-crc']}),
  Object.freeze({label: 'invalid calibration magic', options: ['--cal-bad-magic']}),
  Object.freeze({label: 'invalid calibration version', options: ['--cal-bad-version']}),
  Object.freeze({label: 'invalid calibration payload size', options: ['--cal-bad-size']}),
  Object.freeze({label: 'semantically invalid calibration', options: ['--cal-bad-semantic']}),
  Object.freeze({label: 'torn newer calibration fallback', options: ['--cal-torn']}),
  Object.freeze({label: 'newer dual calibration-slot selection', options: ['--cal-dual']}),
  Object.freeze({label: 'calibration sequence wrap selection', options: ['--cal-wrap']}),
  Object.freeze({label: 'equal calibration sequence tie break', options: ['--cal-tie']}),
  Object.freeze({label: 'legacy calibration migration', options: ['--cal-legacy']}),
  Object.freeze({label: 'invalid legacy calibration safe defaults', options: ['--cal-invalid-legacy']}),
  Object.freeze({label: 'strict scheduler phase sweep', options: ['--sweep']}),
  Object.freeze({
    label: 'active channel change and selector latch',
    options: ['--saved', '--channel-change'],
  }),
  Object.freeze({label: 'stationary loop CC reassignment', options: ['--loop-reassign']}),
  Object.freeze({label: 'stationary paired rod CC reassignment', options: ['--rod-reassign']}),
]);

for (const testCase of controllerCases) {
  verify('controller', 31250, testCase.options, 'controller: ' + testCase.label);
}
verify('audio', 31250, ['--audio-enabled', '--sweep'],
  'audio enabled: strict scheduler phase sweep');
verify('audio', 31250, ['--audio-enabled', '--stress-default'],
  'audio enabled: one-second scheduler stress');
verify('audio', 31250, ['--audio-enabled', '--audio-play'],
  'audio enabled: register, timbre, gain and mute with missing volume input');
const audioProfile = buildProfiles.find(profile => profile.name === 'audio');
runCommand(process.execPath, [calibrationTimeoutHarnessPath, hexPathFor(audioProfile),
  '--audio-enabled'], 'audio enabled: prompt delay and calibration rollback SPI exclusion');
verify('usb115', 115200, [], 'USB serial 115200: fresh defaults');
verify('native-din', 31250, ['--saved', '--variable-length'],
  'native DIN: variable-length channel pressure');
verify('native-din', 31250, ['--variable-length', '--aftertouch-toggle'],
  'native DIN: stationary Channel Pressure enable and release');
verify('controller', 31250, ['--stress-default'],
  'controller: one-second scheduler stress');
verify('native-din', 31250,
  ['--saved', '--variable-length', '--stress-expressive'],
  'native DIN: 32-phase expressive scheduler stress');

console.log('\nAll firmware verification profiles passed.');

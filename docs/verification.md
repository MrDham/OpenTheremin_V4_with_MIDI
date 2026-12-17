# Instrument and controller verification matrix

The AVR8js tests run compiled Uno firmware. Use the [listening guide](audio.md) and [controller worksheet](hardware-smoke-test.md) for physical checks.

## Supported build profiles

All profiles target `arduino:avr:uno` on the 16 MHz ATmega328P. Definitions not listed remain at their defaults.

| Profile | Build definitions | Intended transport | Expected consequence |
|---|---|---|---|
| Instrument (default) | No overrides | 31,250 baud, onboard audio and standard MIDI | Channel 2 notes, legato, pitch bend, pressure and loop CC7 with fresh settings. |
| Shared bridge-safe controller | `OT_CONTROLLER_PROFILE=1`, `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1` | CH340 USB serial and physical MIDI OUT in parallel | Muted controller profile. Every emitted message is three bytes, so Channel Pressure is suppressed. |
| Standards-aware expressive | `OT_CONTROLLER_PROFILE=1`, `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=0`, `OT_MUTE_AUDIO=1` | Physical MIDI OUT and/or CH340 USB serial through OpenTheremin Bridge | Restores two-byte Channel Pressure. Do not feed this mixed-length stream to a legacy bridge that blindly groups bytes in threes. |
| USB 115 diagnostic | `OT_CONTROLLER_PROFILE=1`, `OT_MIDI_BAUD=115200`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1` | CH340 USB serial to a bridge configured for 115200 | Lower serial wire time for USB-only comparison. The physical output is not valid DIN MIDI at this baud. |
| Audio-enabled regression | `OT_CONTROLLER_PROFILE=1`, `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=0` | Shared USB serial / physical MIDI, plus theremin audio | Confirms that restoring the wavetable path still fits the sample window. It is not the controller-product default. |

The firmware has one UART transmit signal. USB serial and the soldered MIDI circuit are electrical listeners on that same signal; they are not independently clocked ports. Only the 31,250-baud profiles can serve both at once. A host bridge must use the same baud as the firmware. OpenTheremin Bridge supports both conservative three-byte-only and standard variable-length profiles.

## Timing and interrupt architecture

The external board clock drives PD3/INT1 at 31.25 kHz, so one sample frame is 32 microseconds or 512 CPU cycles. INT1 performs the time-critical audio/CV latch work and increments the MIDI scheduler counter. PB0/ICP1 captures pitch periods in Timer1 hardware. PD2/INT0 snapshots Timer1 for the volume period, so an interrupt already in progress can add timestamp jitter to that software capture.

MIDI formatting and UART writes happen in the foreground, not in an ISR. The UART is transmit-only, its receive and data-register interrupts remain disabled, and each write polls for transmit-register space. INT1 can preempt that wait. Timer0 overflow remains disabled during normal play, the 2.080-second calibration hold, pitch calibration and audible prompts. The firmware instead saves Timer2, runs it in normal mode at CPU/1024 and polls its overflow flag for 64-microsecond deadline ticks; no Timer2 ISR is enabled. Timer0 compare is active only while Timer0 counts external volume-oscillator edges with INT1 disabled.

The foreground considers MIDI after 141 sample ticks, nominally every 4.512 ms. This is an opportunity, not a hard delivery deadline: ADC reads, calibration, interrupt load and the previous UART burst can postpone the check. If the external sample clock stops, the scheduler also stops.

Calibration counter boundaries are explicit. Timer1 is stopped, reset and started atomically for the board-clock and pitch measurements, then stopped and snapshotted atomically with any pending overflow included. Volume calibration resets and starts the Timer0 external counter and Timer1 gate in one atomic block. Its compare point is zero, so each interrupt represents a completed 256-edge wrap; a pending compare flag is added before the final counter snapshot.

## MIDI wire and scheduler budget

MIDI serial uses 8N1 framing, or ten wire bits per byte.

| Burst | 31,250-baud wire time | Approximate foreground wait from an idle UART | Portion of one 4.512 ms scheduler interval |
|---|---:|---:|---:|
| One three-byte message | 0.96 ms | 0.32 ms | 21% |
| Controller loop CC plus rod CC, six bytes | 1.92 ms | 1.28 ms | 43% |
| Panic or legato transaction, nine bytes | 2.88 ms | 2.24 ms | 64% |
| Twelve-byte expressive burst | 3.84 ms | 3.20 ms | 85% |

The wait estimate assumes the UART is initially idle and can hold one byte in its shift register plus one in its data register, so the foreground wait is approximately `(bytes - 2) * 320 microseconds`. Actual alignment can add or remove part of one byte time. At 115,200 baud a byte is about 86.8 microseconds and a three-byte message about 0.26 ms, before CH340, operating-system and host-bridge latency.

The scheduler now admits at most 12 bytes per 141-tick visit and sends only complete typed messages or lifecycle transactions. Threshold Note Off and the nine-byte panic transaction have first priority and are never coalesced. An initial note is an atomic six-byte bend/Note On transaction, and every emitted legato change is an atomic nine-byte bend/new-Note-On/old-Note-Off transaction, preserving the established note/bend order. An urgent panic sent outside the regular visit restarts the window so the foreground cannot append another full 12-byte burst immediately.

Run `node tests/check-midi.cjs <instrument.hex> 31250 --instrument --note-attack` to check both saved 14-bit rod mappings. The simulator opens the volume loop five times at seven pitch alignments per mapping. Every fresh note must follow a positive CC7. It also checks the paired messages, note releases, mute, EEPROM and sample deadlines. For a controller image, omit `--instrument` and add `--audio-enabled` if it has sound.

Continuous output uses four typed latest-value slots: loop CC, rod CC (one three-byte message or one atomic six-byte 14-bit pair), pitch bend and optional two-byte Channel Pressure. With CC7 on the loop, no rod CC and at least eight bytes available for continuous messages, volume goes first. At a fresh Note On, CC7 also goes first if the previous volume was zero or a refresh is pending. This leaves six bytes reserved for bend and Note On and may defer a paired rod update. All other constrained visits rotate the starting slot to prevent starvation. After MIDI output the foreground checks once for a pending CC7 capture. See [volume response and the pitch bend trade-off](volume-response.md). If the complete slot does not fit in the remaining byte budget, it stays pending for a later visit; a rod pair is never split. A newer hand position may replace an unsent continuous value, so intermediate CC, bend and pressure values are deliberately coalesced. The last-sent cache advances only after the complete message succeeds. Rod fairness can reserve one visit after an emitted legato bundle; the next not-yet-emitted legato target is then deferred as a whole and may be replaced by a newer target. No bend for that deferred target is emitted against the old note. Note Off and panic are never coalesced, and every note-start or legato bundle that reaches the wire remains atomic.

Filling a scheduler window therefore cannot overflow a software byte queue, truncate a message or interleave two transactions: there is no raw-byte queue, the polling writer waits for UART room, and INT1 continues to run. At most 12 bytes consume 3.84 ms on the wire and about 3.20 ms of foreground wait from an idle UART, leaving nominal headroom inside the 4.512 ms interval. The default two-CC update uses six bytes and drains in one visit. A maximum steady expressive set can exceed one visit, but typed-slot coalescing bounds memory and backlog rather than replaying stale positions.

## Automated matrix

The regression harness runs the compiled Uno HEX in AVR8js. Release evidence should distinguish what the runner actually executes from requirements that remain physical gates.

From a clean clone, install the pinned tools and run the complete build/test matrix:

```text
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8
npm --prefix tests ci
npm --prefix tests test
```

The verified CI combination is Node.js 20.19, Arduino CLI 1.5.1 and Arduino AVR Boards 1.8.8. The runner builds all five profiles plus the deterministic calibration-logic sketch under `tests/.build/`. Set the `ARDUINO_CLI` environment variable to the full executable path when `arduino-cli` is not on `PATH`. To validate already-built images, run `npm --prefix tests run test:prebuilt -- --build-root <directory>` with profile subdirectories named `instrument`, `controller`, `audio`, `usb115` and `native-din`, plus `calibration-logic`.

CI stages the three 31,250-baud images `instrument` (original musical defaults), `audio-midi` (CC controller with audio) and `midi-only` (muted CC controller) alongside `SHA256SUMS`. The USB diagnostic, variable-length controller and calibration test sketch remain test inputs.

| Profile / harness | Cases run by `tests/run-verification.cjs` |
|---|---|
| Instrument and both controllers | [CC7 steps and holds](volume-response.md), small gestures, both endpoints, mute and quiet instrument note attacks. |
| Instrument, 31,250 | Fresh and saved 16-phase sweeps, nonzero Channel Pressure, CC7 without rod CC, notes and mute, ±48-semitone bend tracking, register and timbre changes, invalid-slot fallback and saved CC-only override. Boot and playback must leave both settings slots unchanged. |
| Shared 31,250, muted, three-byte | Full boot-record selection and rejection suite for controller settings and calibration; legacy erasure/migration; channel-change selector boundary; stationary loop/rod reassignment; 16 fresh plus 16 saved interrupt phases; and a greater-than-one-second default scheduler stress. |
| Variable-length 31,250 | Saved expressive baseline, stationary Channel Pressure enable/release, and 32 unique greater-than-one-second expressive stress phases covering atomic rod pairs, lifecycle ordering, deliberate coalescing, controller age, scheduler slip and the paired-rod legato-deferral path. |
| USB-only 115,200 | Fresh-default baseline, three-byte framing, UART configuration, mute and interrupt timing. |
| Audio-enabled 31,250 | 16 fresh plus 16 saved interrupt phases, one U6 write per sample and shared-LDAC checks. The [audio profile](audio.md) also exercises the default MIDI stress pattern, three register settings, eight distinct spectra, approximate quarter gain at half loop level, silence with missing loop edges, and calibration timeout with exclusive SPI access. |
| Calibration logic sketch | 36 deterministic assertions for nine-sample endpoint medians and successful, invalid, flat, unbracketed, non-monotonic and exhausted bounded-solver paths. |
| Controller fault/timeout harnesses | Interrupted legacy-calibration migration with next-boot retry; short Mute panic while PD3 is absent; 2.080-second long hold and bounded missing-reference timeout; EEPROM/DAC rollback, Timer2 restoration and both-off failure latch. |

This is not a claim that every scenario is executed on every profile. The release checklist defines which targeted emulator and physical checks are required for each image that is actually published.

Use the command documented in [the firmware review](firmware-review.md#build-and-simulator-results) for the current harness. Store the build flags, tool versions, image checksum, phase count, simulated edge count and maximum observed ISR time with the result.

## EEPROM coverage and residual limits

Controller settings use two 25-byte v2 records at EEPROM addresses 32 and 64. Validation covers magic, version, payload length, sequence selection, semantic ranges and CRC-16/CCITT. A save invalidates the target, writes its body, commits magic last and verifies the readback. A torn or corrupt new generation should fall back to the previous valid slot; if neither slot is valid, the compiled profile’s defaults apply. Legacy MIDI settings at 12–31 are erased instead of migrated.

The boot-state matrix covers corrupt and torn controller-settings records, but it does not inject a failed EEPROM cell write during `save_parameters()` or automatically observe the red-only `CAL_UI_SETTINGS_SAVE_FAILED` indication. That path is source-reviewed and remains a physical/residual release gate; do not report it as fault-injection coverage.

Calibration uses separate packed 22-byte records at addresses 96 and 128. Each `OTC1` record carries version 1, a 12-byte payload, a wrap-aware sequence and CRC-16/CCITT over version through payload. Semantic validation accepts 12-bit DAC values from 0 through 4095 and pitch/volume periods from 18,824 through 29,090 timer ticks, the inclusive range derived from the 700 Hz target with the existing ±150 Hz acceptance. The newest valid generation wins; equal sequences select slot B deterministically.

A calibration save invalidates the destination magic, writes the body and CRC, commits all four magic bytes last, then compares a full readback. Failure re-invalidates the target and leaves the previous valid slot untouched. A successful run is eligible for persistence only after both bounded solvers and both measured base periods validate, so a partial or failed pitch/volume run does not replace the last valid calibration.

Bytes 0–11 remain a read-only migration source. When neither new slot validates, the loader interprets the old signed layout, accepts it only if the same DAC and period bounds pass, and attempts a transactional migration. A failed migration still supplies the valid legacy values for that boot and retries later; it never erases or modifies the legacy block. If no versioned or semantically valid legacy calibration exists, the unit requires physical calibration.

Once an `OTC1` slot is valid, the legacy block is ignored. If older firmware is installed and later recalibrates only bytes 0–11, reinstalling this firmware will still prefer the stale valid `OTC1` record. Before returning from that downgrade, back up EEPROM and invalidate both `OTC1` slots or recalibrate with the new firmware.

The emulator injects byte-level corruption and torn-write states, but it cannot reproduce the analog oscillator or a power failure inside a real EEPROM cell program cycle. Physical endpoint, calibration and power-cycle checks therefore remain release gates.

## What the emulator cannot prove

AVR8js is useful for instruction timing and deterministic register behavior, but it does not model the complete instrument. It cannot certify:

- the V4 oscillator and antenna response, analog noise, grounding, warm-up drift or electromagnetic interference;
- the real 31.25 kHz external clock's electrical jitter and duty cycle (the frozen-input absence and bounded-abort logic are modeled deterministically);
- physical pot end stops, ADC noise or whether a worn pot reaches the final eight counts;
- DAC settling, shared-LDAC analog behavior, CV accuracy or audible output quality;
- CH340 buffering, Windows COM-port scheduling, host-bridge behavior or loopMIDI latency;
- the soldered current-loop circuit, resistor values, connector pinout, cable direction, optocoupler threshold or Roland interface settings;
- a true power cut during an EEPROM cell write, except for explicitly injected byte-level torn-write states.

The applicable rows of the physical worksheet are therefore a merge and release gate, not optional corroboration: [hardware-smoke-test.md](hardware-smoke-test.md). A USB/loopMIDI pre-release may leave physical DIN explicitly unverified; any claim of DIN support requires the DIN rows to pass.

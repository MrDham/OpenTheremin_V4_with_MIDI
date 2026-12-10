# Controller verification matrix

This document defines what each build is for, what the automated AVR8js harness can establish, and what still requires an OpenTheremin V4. It describes the controller candidate in [product PR #1](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/1); it is not a substitute for a physical release test.

## Supported build profiles

All profiles target `arduino:avr:uno` on the 16 MHz ATmega328P. Definitions not listed remain at their defaults.

| Profile | Build definitions | Intended transport | Expected consequence |
|---|---|---|---|
| Shared bridge-safe controller | `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1` | CH340 USB serial and physical MIDI OUT in parallel | Release candidate and normal controller profile. Every emitted message is three bytes, so Channel Pressure is suppressed. |
| Standards-aware expressive | `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=0`, `OT_MUTE_AUDIO=1` | Physical MIDI OUT and/or CH340 USB serial through OpenTheremin Bridge | Restores two-byte Channel Pressure. Do not feed this mixed-length stream to a legacy bridge that blindly groups bytes in threes. |
| USB 115 diagnostic | `OT_MIDI_BAUD=115200`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1` | CH340 USB serial to a bridge configured for 115200 | Lower serial wire time for USB-only comparison. The physical output is not valid DIN MIDI at this baud. |
| Audio-enabled regression | `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=0` | Shared USB serial / physical MIDI, plus theremin audio | Confirms that restoring the wavetable path still fits the sample window. It is not the controller-product default. |

The firmware has one UART transmit signal. USB serial and the soldered MIDI circuit are electrical listeners on that same signal; they are not independently clocked ports. The default 31,250-baud image is therefore the only profile intended to serve both at once. A host bridge must use the same baud as the firmware. OpenTheremin Bridge supports both conservative three-byte-only and standard variable-length profiles.

## Timing and interrupt architecture

The external board clock drives PD3/INT1 at 31.25 kHz, so one sample frame is 32 microseconds or 512 CPU cycles. INT1 performs the time-critical audio/CV latch work and increments the MIDI scheduler counter. PB0/ICP1 captures pitch periods in Timer1 hardware. PD2/INT0 snapshots Timer1 for the volume period, so an interrupt already in progress can add timestamp jitter to that software capture.

MIDI formatting and UART writes happen in the foreground, not in an ISR. The UART is transmit-only, its receive and data-register interrupts remain disabled, and each write polls for transmit-register space. INT1 can preempt that wait. Timer0 overflow is disabled during normal play to remove Arduino timing jitter and is restored for calibration routines that use `delay()`.

The foreground considers MIDI after 141 sample ticks, nominally every 4.512 ms. This is an opportunity, not a hard delivery deadline: ADC reads, calibration, interrupt load and the previous UART burst can postpone the check. If the external sample clock stops, the scheduler also stops.

## MIDI wire and scheduler budget

MIDI serial uses 8N1 framing, or ten wire bits per byte.

| Burst | 31,250-baud wire time | Approximate foreground wait from an idle UART | Portion of one 4.512 ms scheduler interval |
|---|---:|---:|---:|
| One three-byte message | 0.96 ms | 0.32 ms | 21% |
| Default loop CC plus rod CC, six bytes | 1.92 ms | 1.28 ms | 43% |
| Mute panic, nine bytes | 2.88 ms | 2.24 ms | 64% |
| Twelve-byte expressive burst | 3.84 ms | 3.20 ms | 85% |
| Eighteen-byte legato transition | 5.76 ms | 5.12 ms | 128% |

The wait estimate assumes the UART is initially idle and can hold one byte in its shift register plus one in its data register, so the foreground wait is approximately `(bytes - 2) * 320 microseconds`. Actual alignment can add or remove part of one byte time. At 115,200 baud a byte is about 86.8 microseconds and a three-byte message about 0.26 ms, before CH340, operating-system and host-bridge latency.

Filling a scheduler window does not corrupt an in-flight MIDI message. The polling writer waits for room, bytes leave in order, and INT1 continues to run. There is no software transmit queue that can overflow. The cost is freshness: elapsed scheduler periods collapse into one later update, capture handoffs retain the newest available period, and change-only CC/bend output can skip intermediate hand positions. A long expressive burst can therefore delay the next decision or miss a very short threshold crossing. Note Off and panic messages must remain highest priority in any future output-budget work.

For the default two-CC profile, the six-byte worst case fits comfortably inside one scheduler interval. Reducing the interval would raise wire occupancy without producing more useful 7-bit controller states. Variable-length Channel Pressure and 14-bit rod pairs need a separate stress test because they add bytes and are not part of the bridge-safe default.

## Automated matrix

The regression harness runs the compiled Uno HEX in AVR8js. A release candidate should record the result for every row rather than treating one successful build as coverage of all profiles.

From a clean clone, install the pinned tools and run the complete build/test matrix:

```text
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8
npm --prefix tests ci
npm --prefix tests test
```

The verified CI combination is Node.js 20.19, Arduino CLI 1.5.1 and Arduino AVR Boards 1.8.8. The runner builds all four profiles under `tests/.build/`, then executes the EEPROM, MIDI-state, framing and phase-sweep cases. Set the `ARDUINO_CLI` environment variable to the full executable path when `arduino-cli` is not on `PATH`. To validate already-built images, run `npm --prefix tests run test:prebuilt -- --build-root <directory>` with profile subdirectories named `default`, `audio`, `usb115` and `native-din`.

| Scenario | Shared 31250 | Variable MIDI | USB 115 | Audio enabled |
|---|:---:|:---:|:---:|:---:|
| Build, flash/RAM report and startup | Required | Required | Required | Required |
| Fresh EEPROM defaults: channel 2, CC7, CC18, no notes | Required | Required | Required | Required |
| Saved expressive settings and lifecycle combinations | Required | Required | Required | Required |
| Three-byte grouping / absence of Channel Pressure | Required | N/A | Required | Required |
| Two-byte Channel Pressure and following-message framing | N/A | Required | N/A | N/A |
| Mute Note Off, CC123 and CC120 | Required | Required | Required | Required |
| Channel change panics the old channel, silences the lifecycle and refreshes controllers | Required | Required | Required | Required |
| Loop/rod CC reassignment publishes the current value without requiring hand motion | Required | Required | Required | Required |
| Eight menu sectors and boundary/hysteresis cases | Required | Required | Required | Required |
| Dual-slot CRC, semantic rejection, torn write, sequence wrap and legacy-settings erasure | Required | Required | Required | Required |
| Calibration/save gesture: opposing rails save; center/center does not | Required | Required | Required | Required |
| UART/Timer0 interrupt state and sample-edge phase sweep | Required | Required | Required | Required |
| U6 midpoint only / no play-mode audio writes | Required | Required | Required | N/A |
| One audio write per sample, shared LDAC behavior | N/A | N/A | N/A | Required |

Use the command documented in [the firmware review](firmware-review.md#build-and-simulator-results) for the current harness. Store the build flags, tool versions, image checksum, phase count, simulated edge count and maximum observed ISR time with the result.

## EEPROM coverage and limitation

Controller settings use two 25-byte v2 records at EEPROM addresses 32 and 64. Validation covers magic, version, payload length, sequence selection, semantic ranges and CRC-16/CCITT. A save invalidates the target, writes its body, commits magic last and verifies the readback. A torn or corrupt new generation should fall back to the previous valid slot; if neither slot is valid, the complete controller default set is used. Legacy MIDI settings at 12–31 are erased instead of migrated.

Calibration remains in the original 12-byte block at addresses 0–11. That block is deliberately preserved, but it is not versioned, CRC-protected or semantically validated by the v2 settings loader. Automated EEPROM tests must not claim that v2 records make antenna calibration power-fail-safe. Recovery from damaged calibration values still requires a physical recalibration path.

## What the emulator cannot prove

AVR8js is useful for instruction timing and deterministic register behavior, but it does not model the complete instrument. It cannot certify:

- the V4 oscillator and antenna response, analog noise, grounding, warm-up drift or electromagnetic interference;
- the real 31.25 kHz external clock's jitter, duty cycle or absence;
- physical pot end stops, ADC noise or whether a worn pot reaches the final eight counts;
- DAC settling, shared-LDAC analog behavior, CV accuracy or audible output quality;
- CH340 buffering, Windows COM-port scheduling, host-bridge behavior or loopMIDI latency;
- the soldered current-loop circuit, resistor values, connector pinout, cable direction, optocoupler threshold or Roland interface settings;
- a true power cut during an EEPROM cell write, except for explicitly injected byte-level torn-write states.

The applicable rows of the physical worksheet are therefore a merge and release gate, not optional corroboration: [hardware-smoke-test.md](hardware-smoke-test.md). A USB/loopMIDI pre-release may leave physical DIN explicitly unverified; any claim of DIN support requires the DIN rows to pass.

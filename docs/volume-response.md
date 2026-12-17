# Volume control response on the V4

We compared [MrDham V2.1](https://github.com/MrDham/OpenTheremin_V4_with_MIDI/tree/9cc63d8a384ec2f64ae6f88d1d5c9dd100004ba9), [PR #28](https://github.com/MrDham/OpenTheremin_V4_with_MIDI/pull/28) before and after the CC7 changes, and the [v2.3.0](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/tag/v2.3.0) and [v2.3.1](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/tag/v2.3.1) controller releases. The instrument starts with notes, bend and pressure. The controllers use CC7 and CC18. The two controller HEX files in this benchmark, built before the fresh-note scheduling change, matched the published v2.3.1 downloads byte for byte.

**Three different measurements** appear below. Simulated steps measure firmware response. Direct USB serial captures measure spacing between CC7 messages. The Windows test measures how long it took for MIDI to resume after reconnecting USB.

## Why the loop can move while the hand is still

The pitch oscillator uses a hardware timestamp. Interrupt INT0 reads the volume timestamp in software, so a busy sample interrupt can delay it. Near a MIDI boundary, 64 Timer1 counts (4 μs) span a complete CC7 unit. The quarter-step filter reduces these variations but the final integer can still cross a boundary in either direction.

The updated firmware checks a margin of 14 mapped counts around a boundary, where a CC7 unit is 32 counts. Only a change inside that margin needs three matching observations. A stable small movement can therefore cost two extra scheduler visits, nominally about 9 ms with no contention. A brief movement near the boundary may be suppressed. Large changes, full scale, zero, leaving silence, note attacks and mapping refreshes bypass the check. The last transmitted CC7 is kept separate from the raw value used for note triggering and velocity.

## Why the instrument was slower with both hands moving

Against [MrDham V2.1](https://github.com/MrDham/OpenTheremin_V4_with_MIDI/tree/9cc63d8a384ec2f64ae6f88d1d5c9dd100004ba9), the earlier PR at `6d126eb` went from 6.26 to 8.75 ms with simultaneous steps but from 7.42 to 7.06 ms with pitch held steady. The coefficient and debounce time were unchanged. Two effects were visible in the simultaneous runs.

1. The foreground waits for the UART. While occupied, new loop periods can replace an unread one, slowing progress of the volume filter. Watching the ready flag from 150 to 517 ms over 16 phases showed 1,815 replacements in 5,414 publications at `6d126eb`, compared with 315 in 5,414 on V2.1. These counts refer to sensor updates.
2. Pressure or pitch bend preceded CC7 on 112 of 128 crossings. Three preceding bytes take 0.96 ms on the wire, five take 1.60 ms.

The updated firmware checks once for a waiting volume capture after the MIDI visit when the loop is mapped to CC7. It sends CC7 first when rod CC is disabled and all eight possible continuous bytes fit. In these benchmark builds constrained visits kept round-robin scheduling. The [later scheduler change](verification.md) also gives CC7 priority on a fresh Note On from zero volume or with a pending refresh. The interrupt code, calibration, EEPROM format, UART rate and 12-byte budget per 141 sample ticks remain unchanged.

## Results in the emulator

The 14 December 2026 rerun used Arduino CLI 1.6.0, Arduino AVR Boards 1.8.8, a 16 MHz Uno and AVR8js 0.21.1. Each image ran 128 simultaneous pitch and volume steps across 16 interrupt alignments. A separate test held ten loop levels at 12 alignments for 120 holds per image. We counted CC7 messages during the final 70 ms of each 125 ms hold. A hold counts as noisy if its value changed at least once.

| Instrument | CC7 median / p95 (ms) | Noisy holds | CC7 updates | Peak sample time (µs) | Late returns | Mute to CC120, median (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| MrDham V2.1 | 6.26 / 9.52 | 116 | 797 | 36.75 | 18 | 5.74 |
| PR #28 at `6d126eb` | 8.75 / 10.87 | 111 | 922 | 27.06 | 0 | 3.50 |
| PR #28 with v2.3.1 changes | 7.11 / 9.46 | 69 | 239 | 27.38 | 0 | 3.32 |

The update reduced stationary CC7 traffic **74.1%** versus the earlier PR. The simultaneous CC7 median improved by 1.63 ms using unrounded values, though stock V2.1 was still about 0.86 ms faster. With pitch steady the CC7 medians were 7.42, 7.06 and 6.75 ms respectively.

There is a trade-off for an expressive player. With simultaneous gestures, median / p95 pitch bend went from **9.19 / 13.67** to **9.62 / 14.53 ms** between the two PR revisions. Channel Pressure went from **9.25 / 15.05** to **9.13 / 12.40 ms**. For bend and pressure we measured each control's own midpoint between the previous value and the value 44 ms after the step.

| Controller | CC7 median / p95 (ms) | CC18 median / p95 (ms) | Noisy holds | CC7 updates | Peak sample time (µs) | Late returns |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| MrDham V2.1, saved CC7/18 with audio | 6.61 / 9.42 | 8.23 / 11.22 | 115 | 807 | 34.69 | 47 |
| Audio + MIDI v2.3.0 | 7.50 / 9.32 | 7.90 / 11.23 | 115 | 783 | 26.63 | 0 |
| Audio + MIDI v2.3.1 | 7.49 / 9.39 | 8.24 / 11.04 | 70 | 206 | 26.31 | 0 |
| MIDI only v2.3.0 | 7.39 / 9.57 | 7.41 / 10.63 | 52 | 187 | 13.50 | 0 |
| MIDI only v2.3.1 | 7.18 / 9.37 | 8.01 / 10.77 | 2 | 2 | 13.38 | 0 |

Peak sample time runs from the external clock edge through interrupt return. A late return reaches the next 32 µs tick. All 364,999 edges per image were serviced. An overlap alone cannot establish an audible glitch. Both controller profiles traded a slightly longer median rod response for fewer loop updates at rest.

In a separate [digital audio test](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/20), the updated instrument and audio controller rendered A4 at 440.12 Hz. All eight timbre RMS levels stayed within 0.43% of their respective baselines. When volume edges stopped before Mute, the DAC reached sustained silence within 0.60 ms. The muted build remained silent. These checks cannot establish analog sound quality.

## Physical controller results

The [direct serial comparison](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/20#issuecomment-7687113954) used one V4 on Windows at 31,250 baud. The tested controller images match the v2.3.1 downloads. The motion figures measure the interval between messages arriving at the PC.

| Profile and observation | v2.3.0 | v2.3.1 |
| --- | ---: | ---: |
| MIDI only, updates during 16 s at rest | 870 | 143 |
| MIDI only, moving gap, median / p95 (ms) | 4.77 / 9.19 | 4.78 / 9.72 |
| Audio + MIDI, median updates/s at rest | 93.1 | 47.1 |
| Audio + MIDI, moving gap, median / p95 (ms) | 4.91 / 9.91 | 4.96 / 14.52 |

Each audio build contributed three comparable eight-second holds. The movement comparison used six matched one-way crossings per muted build and nine per audio build. Both profiles reached zero and recovered. The longer audio p95 gap deserves [controlled slow sweeps](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/17). Hand movement had no independent clock. The controller's active rod CC also bypasses the volume priority used by the fresh instrument profile, so these measurements cannot confirm the instrument timing above.

### USB recovery with Bridge

In a separate [Windows 11 test of Bridge v0.5.1](https://github.com/fantuz/OpenTheremin-Bridge/blob/2ece78558509a50bebdb7f1cf6dd605ad6f04a5b/docs/windows-midi-services.md#released-bridge-and-firmware) with v2.3.1 Audio + MIDI, MIDI-OX received 5,919 channel 2 CC7 and CC18 messages before unplugging USB and 2,792 after reconnecting. All 8,711 matched the decoded stream during its listening window. Two WinMM listeners each matched all 9,497 complete messages. The parser counted a partial message only at Stop. No invalid messages or output errors were reported.

After 9.047 s without COM11, Bridge reopened the port 0.266 s after it reappeared. Both controls reached the built-in MIDI input after 1.891 s, including the startup grace period. This was one recovery on one PC. The test excluded physical DIN, analog sound quality and hand-to-effect timing.

## Repeating the checks

From the repository root run `npm --prefix tests ci` followed by `npm --prefix tests test`. The [verification matrix](verification.md) builds the default instrument and both opt-in controllers alongside the other UART profiles. For a focused check on already compiled images use

```sh
node tests/check-midi.cjs tests/.build/controller/Open_Theremin_V4.ino.hex 31250 --volume-response
node tests/check-midi.cjs tests/.build/audio/Open_Theremin_V4.ino.hex 31250 --volume-response --audio-enabled
node tests/check-midi.cjs tests/.build/instrument/Open_Theremin_V4.ino.hex 31250 --volume-response --instrument
```

The CI regression uses four alignments, 32 paired steps and 40 settled holds per build, then tests small steps, quiet note activation, both endpoints and Mute. It uses a shorter combined sequence, so its exact counts differ from the separate full-length trials above. For the longer test, volume and pitch half-periods alternated between 7,600 and 10,000 cycles and between 10,000 and 8,500 cycles respectively. Eight steps began at 150 ms and repeated every 47 ms. The first crossing of CC7 value 77 or CC18 value 70 in the requested direction ended each interval. We used the nearest-rank p95. The [baseline issue](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/16) describes the longer measurement. Half-periods for the ten fixed levels were 6,720, 7,100, 7,500, 7,880, 8,280, 8,700, 9,100, 9,480, 9,880 and 10,280 CPU cycles. For these holds the pitch half-period was 9,582 cycles.

AVR8js timestamps UART writes. Our estimate adds one 320 μs character for the final byte. Its transmit-buffer model differs from the physical ATmega328P. [OpenTheremin Bridge](https://github.com/fantuz/OpenTheremin-Bridge), USB and the host are outside the timing measurement. See [hardware testing](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/19) and [the MCU TX trace](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/12).

# OpenTheremin V4 physical smoke-test worksheet

Use this worksheet for the **opt-in controller** (`OT_CONTROLLER_PROFILE=1`). All defaults below refer to that build. For the standard instrument, start with the [audio guide](audio.md) and verify channel 2 notes, CC7, bend and pressure against the [instrument settings](../README.md#default-startup-configuration). Keep the MIDI capture, build manifest and any scope screenshots with the result.

## Test record

| Field | Value |
|---|---|
| Date / tester | |
| Board revision / serial or label | |
| Hardware MIDI modification | Connector, resistor values and wiring notes: |
| Candidate commit | |
| Arduino CLI / IDE version | |
| Arduino AVR Boards version | |
| FQBN | `arduino:avr:uno` |
| HEX SHA-256 | |
| Build definitions | |
| Windows / CH340 driver | |
| USB COM port | |
| Serial-to-MIDI bridge and version | |
| Virtual MIDI port | |
| DIN interface / port / cable | |
| MIDI monitor and version | |
| Logic analyzer / UART decoder | |
| Pre-test EEPROM backup / SHA-256 | |
| Volume / Pitch endpoint samples and medians | |

## Safety and preflight

- [ ] Power is off while checking the soldered MIDI connector and resistor network.
- [ ] The theremin transmit signal goes to MIDI OUT and the interface connection is MIDI IN. No external voltage is driven into the ATmega328P TX pin.
- [ ] The physical circuit and connector pinout have been checked against the [GaudiLabs V4 MIDI interface notes](https://www.gaudi.ch/OpenTheremin/index.php/opentheremin-v4/midi-interface), not inferred only from a cable label.
- [ ] For a V4.5 J3 breakout, the intended MCU transmit signal is J3 pin 6, labelled `RXD` from the CH340 side; J3 pin 4 is MCU receive. Record a continuity check if this breakout is used.
- [ ] MIDI-OX, Arduino Serial Monitor and legacy serial converters are not competing with OpenTheremin Bridge for the same COM port.
- [ ] The release candidate is compiled for the classic 16 MHz Arduino Uno target, not merely uploaded to a bare Uno for functional testing.

Do not infer that a silent DIN port is a firmware failure until the TX pin has been observed. The USB and physical paths share firmware bytes but have different electrical and host-side failure modes.

## A. Flash and identify the controller image

Build or select the shared bridge-safe controller profile:

```text
OT_CONTROLLER_PROFILE=1
OT_MIDI_BAUD=31250
OT_MIDI_THREE_BYTE_ONLY=1
OT_MUTE_AUDIO=1
OT_MIDI_SCHEDULER_TICKS=141
OT_MIDI_WINDOW_BYTES=12
```

- [ ] Compile succeeds; record flash and static RAM use: ____________________.
- [ ] Record the exact source commit and HEX checksum above.
- [ ] Flash and power-cycle the instrument.
- [ ] The audio output remains silent. This is expected and does not imply that sensing or MIDI is stopped.
- [ ] The play LED state appears; no repeated reset or brownout behavior is observed.

## B. USB serial path at 31,250

Start a dedicated loopMIDI port and run [OpenTheremin Bridge](https://github.com/fantuz/OpenTheremin-Bridge) against the board's COM port at **31,250 baud**. Its default asserted-DTR policy matches Arduino/Processing behavior; opening COM normally resets the controller once, and the 1.5-second startup grace discards that transient. Record the bridge version or commit. If the CH340 driver or bridge cannot open 31,250, record that as a host-path limitation; do not silently substitute 115,200 while testing the same image.

```powershell
opentheremin-bridge run --serial COM11 --baud 31250 --midi-out "loopMIDI Port" --monitor decoded
```

Decoded monitoring is for this diagnostic worksheet. Use `--monitor off` (the default) during normal performance.

- [ ] MIDI-OX receives from the virtual port and channel messages are visible.
- [ ] From PLAY, one short Function-button tap enters MUTE.
- [ ] The capture contains a three-byte Note Off encoded as Note On with zero velocity: `91 nn 00`.
- [ ] It is followed by All Notes Off `B1 7B 00` and All Sound Off `B1 78 00`.
- [ ] Every message boundary remains a complete three-byte group; no `Dn vv` Channel Pressure message appears.
- [ ] A second short tap returns to PLAY.

Observed bytes and timestamps:

```text

```

This panic test does not depend on antenna calibration or controller motion. If it fails, diagnose the UART/COM/bridge path before changing the antenna setup.

## C. Physical MIDI OUT in parallel

Leave OpenTheremin Bridge running on the USB path. Connect the theremin MIDI OUT to the selected interface MIDI IN. On a Roland UM-3G, set the relevant THRU switch so the computer captures that input rather than bypassing it.

- [ ] The same short MUTE tap produces `91 nn 00`, `B1 7B 00`, `B1 78 00` on the DIN interface.
- [ ] The USB-derived and DIN-derived captures have the same bytes and order. Their host timestamps need not match exactly.
- [ ] Repeated PLAY/MUTE taps produce no truncated, reordered or stuck messages.
- [ ] With a logic analyzer or oscilloscope, MCU TX idles high and uses approximately 32 microseconds per bit.
- [ ] With hands initially steady, a MUTE request is one complete nine-byte Note Off / CC123 / CC120 transaction; normal scheduled output does not append immediately after it.
- [ ] In a separate sustained-controller trace with no button action, each scheduler visit contributes at most 12 complete MIDI bytes. Any 14-bit rod MSB/LSB pair remains adjacent and in that order.
- [ ] Under simultaneous loop, rod and pitch motion, continuous values may skip intermediate positions, but Note Off, panic and note-start/legato transactions remain complete and ordered.
- [ ] If bytes exist on MCU TX but not at the interface, the failure is recorded against the output circuit, connector, cable direction or receiver rather than the encoder.

Observed DIN bytes / electrical notes:

```text

```

Use the MCU-TX logic-analyzer trace for the 12-byte wire-budget gate. CH340, bridge, loopMIDI and MIDI-OX buffering can merge events or change host timestamps and therefore cannot prove scheduler burst length.

## D. Calibration and default controllers

Warm the instrument in its intended physical location. Put both Pitch and Volume pots at their center positions before the long press. Center/center is the deliberate **calibrate without saving settings** gesture.

- [ ] Hold Function until calibration starts, then release as directed by the LEDs.
- [ ] Muted-audio builds give no countdown tones; the LED sequence completes normally.
- [ ] A successful calibration-only run returns to the normal Play indication; both LEDs off is a test failure and the previous calibration remains active.
- [ ] Power-cycle once; the instrument loads the newly verified calibration without a forced recovery loop or implausible DAC/period behavior.
- [ ] Return to PLAY and move only the loop hand. MIDI-OX shows channel-2 CC7: `B1 07 vv`.
- [ ] Move only the rod hand. MIDI-OX shows channel-2 CC18: `B1 12 vv`.
- [ ] No Note On or Pitch Bend is generated with the fresh default trigger of 127 and lifecycle flags off.
- [ ] The rod's observed range is recorded rather than assumed to span 0–127: __________ to __________.
- [ ] CV and gate behavior, if used on this board, remains unchanged: ____________________.

If the board already has a valid v2 settings record, either document those saved values or deliberately set and save the defaults before interpreting this section. Flashing firmware alone does not erase a valid v2 record.

## E. Preserved eight-position menu

Enter MUTE before editing parameters. The Register knob selects the sector; the Timbre knob selects its value. Verify the existing arrangement without relying only on LED blink count.

| Sector | Parameter | Values to sample | Pass / notes |
|---:|---|---|---|
| 1 | Register | -1 octave, center, +1 octave | |
| 2 | Timbre | Eight wavetables; setting is retained even though audio is muted | |
| 3 | MIDI channel | 1–16; change sends panic on the old channel | |
| 4 | Note lifecycle | Eight combinations of aftertouch, legato and bend | |
| 5 | Pitch-bend range | 1, 2, 4, 5, 7, 12, 24, 48 | |
| 6 | Trigger / velocity | 0–127; 127 disables notes | |
| 7 | Rod CC | None, 8, 10, 16/48, 17/49, 18, 19, 74 | |
| 8 | Loop CC | None, 1, 2, 4, 7, 11, 71, 74 | |

- [ ] Small selector noise near a sector boundary does not cause a data-pot edit in an unselected neighbor.
- [ ] Changing MIDI channel while a note is active sends Note Off, CC123 and CC120 on the old channel before new-channel output.
- [ ] Changing loop or rod CC causes the current controller value to appear on the new assignment without requiring a second hand movement.
- [ ] Returning from MUTE does not revive a stale note lifecycle.

## F. Save gesture, calibration records and power-cycle recovery

Choose a harmless, observable setting change and record it: ____________________. Perform this section only when overwriting the saved controller setup is acceptable. Back up the full EEPROM first and record its checksum in the test record; bytes 0–11 are a non-destructive legacy migration source and must not be casually replaced.

- [ ] Turn Volume fully left and Pitch fully right **before** starting long-press calibration.
- [ ] Record nine ADC samples per upper pot using a separately labelled diagnostic build or equivalent fixture. Volume samples: ____________________. Pitch samples: ____________________.
- [ ] The sorted-sample medians satisfy Volume 0–7 and Pitch 1016–1023. Volume median: ______. Pitch median: ______.
- [ ] Calibration completes and a short both-LED confirmation reports that the requested controller-settings save also verified.
- [ ] Power-cycle; the chosen setting is restored from a valid v2 record.
- [ ] An EEPROM readback contains a valid 22-byte `OTC1` calibration record at address 96 or 128; its DACs are 0–4095 and both periods are 18,824–29,090 ticks.
- [ ] A second successful calibration writes the alternate calibration slot with the next sequence while the prior valid generation remains recoverable.
- [ ] Bytes 0–11 match the pre-test backup; successful new-format saves do not erase or rewrite the legacy source.
- [ ] Repeat center/center calibration with a different unsaved temporary setting; after power-cycle, the previous saved setting still wins.
- [ ] Restore the intended release/user setup and save it once more.

The firmware takes nine samples and uses each median; it does not decide from one ADC conversion. Endpoint snapping is not part of this candidate. If either median cannot enter its final-eight-count band, record all samples and fail the physical save-gesture gate rather than broadening the release image. Any other upper-pot positions perform calibration only, and the lower two menu knobs are irrelevant to the save decision.

To validate upgrade migration on hardware, use only a sacrificial or fully backed-up test EEPROM. Begin with a semantically valid legacy block at 0–11 and erased/invalid slots at 96 and 128, then boot once. Verify that the instrument uses the legacy values, creates one valid `OTC1` record, and leaves bytes 0–11 byte-for-byte unchanged. Restore the owner's intended EEPROM afterward. Corrupt-record, torn-write and sequence-wrap permutations remain deterministic emulator gates; do not simulate a power cut on a valued instrument.

## G. Optional standards-aware variable-length profile

Flash a separately labelled image with `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=0`, `OT_MUTE_AUDIO=1`. Use OpenTheremin Bridge for the USB path; disconnect every legacy converter that groups bytes in threes. Test USB and physical DIN as separate rows because successful USB framing does not validate the soldered circuit.

- [ ] USB through OpenTheremin Bridge decodes standard CC, Note, Pitch Bend and two-byte Channel Pressure.
- [ ] Enable aftertouch in lifecycle sector 4; the USB monitor receives `D1 vv` on channel 2 and the following message remains correctly framed.
- [ ] If physical MIDI OUT support is claimed, repeat the same checks independently through the DIN receiver.
- [ ] Sustained 14-bit rod and expressive lifecycle motion coalesces continuous values when necessary but does not split the six-byte rod pair or lose Note Off/panic messages.
- [ ] A wire-level stress capture still observes the 12-byte scheduled-visit ceiling; the optional two-byte pressure slot makes progress without starving loop, rod or bend updates.

This profile proves standard variable-length framing only on each path actually tested. It does not change the shared electrical UART into two independently clocked transports.

## H. Optional USB-only 115,200 diagnostic

Flash a separately labelled image with `OT_MIDI_BAUD=115200`, keep `OT_MIDI_THREE_BYTE_ONLY=1`, and configure OpenTheremin Bridge to the same baud. A Java-converter comparison may be recorded separately as legacy evidence.

- [ ] The USB-derived panic and CC messages match the default profile.
- [ ] End-to-end event latency is measured with the same host, bridge and monitor: ____________________.
- [ ] The test report states that the soldered MIDI OUT is intentionally invalid as DIN MIDI at this baud.

Do not compare the 115,200 wire time alone with DIN. CH340 buffering, Windows scheduling, bridge processing and virtual-port latency are part of the measured USB route.

## Result and evidence

| Gate | Result | Evidence location |
|---|---|---|
| Default build / flash | Pass / Fail / Not run | |
| USB serial 31,250 | Pass / Fail / Host blocked | |
| Physical DIN 31,250 | Pass / Fail / Not fitted | |
| Twelve-byte UART scheduler | Pass / Fail | |
| Calibration / default CCs | Pass / Fail | |
| Menu and lifecycle | Pass / Fail | |
| Median save gesture / power cycle | Pass / Fail | |
| Calibration slots / legacy migration | Pass / Fail / Emulator only | |
| Variable-length USB bridge | Pass / Fail / Not run | |
| Variable-length physical DIN | Pass / Fail / Not fitted | |
| USB-only 115,200 | Pass / Fail / Not run | |

Overall decision: **PASS / FAIL / CONDITIONAL**

A final hardware-release PASS requires the default USB path, calibration, nine-sample endpoint gesture, settings/calibration power-cycle recovery and MCU-TX scheduler trace to pass. Physical DIN and the variable-length profile may be marked unverified only when the release notes omit those support claims. Legacy migration may use the backed-up hardware procedure above or be declared emulator-only in a pre-release; a final upgrade claim requires the physical migration row.

Open follow-ups and observations:

```text

```

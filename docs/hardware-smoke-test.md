# OpenTheremin V4 physical smoke-test worksheet

Complete this worksheet on an OpenTheremin V4 before merging the controller candidate or publishing a release image. Keep the raw MIDI-OX capture, build manifest and any scope screenshots with the result.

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

## Safety and preflight

- [ ] Power is off while checking the soldered MIDI connector and resistor network.
- [ ] The theremin transmit signal goes to MIDI OUT and the interface connection is MIDI IN. No external voltage is driven into the ATmega328P TX pin.
- [ ] The physical circuit and connector pinout have been checked against the [GaudiLabs V4 MIDI interface notes](https://www.gaudi.ch/OpenTheremin/index.php/opentheremin-v4/midi-interface), not inferred only from a cable label.
- [ ] For a V4.5 J3 breakout, the intended MCU transmit signal is J3 pin 6, labelled `RXD` from the CH340 side; J3 pin 4 is MCU receive. Record a continuity check if this breakout is used.
- [ ] MIDI-OX, Arduino Serial Monitor and legacy serial converters are not competing with OpenTheremin Bridge for the same COM port.
- [ ] The release candidate is compiled for the classic 16 MHz Arduino Uno target, not merely uploaded to a bare Uno for functional testing.

Do not infer that a silent DIN port is a firmware failure until the TX pin has been observed. The USB and physical paths share firmware bytes but have different electrical and host-side failure modes.

## A. Flash and identify the default image

Build or select the shared bridge-safe controller profile:

```text
OT_MIDI_BAUD=31250
OT_MIDI_THREE_BYTE_ONLY=1
OT_MUTE_AUDIO=1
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
- [ ] If bytes exist on MCU TX but not at the interface, the failure is recorded against the output circuit, connector, cable direction or receiver rather than the encoder.

Observed DIN bytes / electrical notes:

```text

```

## D. Calibration and default controllers

Warm the instrument in its intended physical location. Put both Pitch and Volume pots at their center positions before the long press. Center/center is the deliberate **calibrate without saving settings** gesture.

- [ ] Hold Function until calibration starts, then release as directed by the LEDs.
- [ ] Muted-audio builds give no countdown tones; the LED sequence completes normally.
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

## F. Save gesture and power-cycle recovery

Choose a harmless, observable setting change and record it: ____________________. Perform this section only when overwriting the saved controller setup is acceptable.

- [ ] Turn Volume fully left and Pitch fully right **before** starting long-press calibration.
- [ ] The actual ADC endpoints are known or measured to satisfy Volume `< 8` and Pitch `> 1015`.
- [ ] Calibration completes and the board returns to PLAY.
- [ ] Power-cycle; the chosen setting is restored from a valid v2 record.
- [ ] Repeat center/center calibration with a different unsaved temporary setting; after power-cycle, the previous saved setting still wins.
- [ ] Restore the intended release/user setup and save it once more.

Endpoint snapping is not part of this candidate. If either pot cannot reach the final eight ADC counts, record its observed endpoint and treat that as evidence for the tracked endpoint-tolerance improvement; do not broaden the gesture during a release test. Any future tolerance must retain opposing-rail directionality and leave center/center as no-save.

## G. Optional standards-aware variable-length profile

Flash a separately labelled image with `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=0`, `OT_MUTE_AUDIO=1`. Use OpenTheremin Bridge for the USB path; disconnect every legacy converter that groups bytes in threes. Test USB and physical DIN as separate rows because successful USB framing does not validate the soldered circuit.

- [ ] USB through OpenTheremin Bridge decodes standard CC, Note, Pitch Bend and two-byte Channel Pressure.
- [ ] Enable aftertouch in lifecycle sector 4; the USB monitor receives `D1 vv` on channel 2 and the following message remains correctly framed.
- [ ] If physical MIDI OUT support is claimed, repeat the same checks independently through the DIN receiver.
- [ ] Sustained 14-bit rod and expressive lifecycle motion does not lose Note Off or panic messages.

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
| Calibration / default CCs | Pass / Fail | |
| Menu and lifecycle | Pass / Fail | |
| Save / power cycle | Pass / Fail | |
| Variable-length USB bridge | Pass / Fail / Not run | |
| Variable-length physical DIN | Pass / Fail / Not fitted | |
| USB-only 115,200 | Pass / Fail / Not run | |

Overall decision: **PASS / FAIL / CONDITIONAL**

Open follow-ups and observations:

```text

```

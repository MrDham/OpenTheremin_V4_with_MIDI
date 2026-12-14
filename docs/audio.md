# Playing the V4 through its Audio jack

The MIDI controller build is silent by default. The V4 can also synthesize sound on the board while continuing to send channel 2 CC7 and CC18 at 31,250 baud with the default settings. You can play through the Audio jack with the computer disconnected from the MIDI software. The web instrument and desktop Bridge are optional.

## Enable the onboard synthesizer

Keep a copy of the [muted firmware and checksum](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/tag/v2.2.0) and record your current settings before changing firmware. Follow the [Uno installation steps](../README.md#installation). In [build.h](../Software/Open_Theremin_V4/build.h), set `OT_MUTE_AUDIO` to `0` and rebuild. Leave the MIDI settings alone. For an isolated build from the repository root, use the following command.

```sh
arduino-cli compile --fqbn arduino:avr:uno --build-property compiler.cpp.extra_flags=-DOT_MUTE_AUDIO=0 --output-dir build/audio Software/Open_Theremin_V4
```

The command only builds. Upload the sketch with an Uno-compatible tool when ready. Use the sketch-only HEX for a board with its bootloader installed. Rebuild with `OT_MUTE_AUDIO=1` to go back to controller-only operation. The audio flag lives in flash. It does not change the EEPROM format or require a settings save. Existing valid settings still take precedence over defaults. See the [upgrade notes](../README.md#installation) for older firmware.

## A first listening test without playing a tune

1. Put the V4 on a stable stand away from nearby objects. Follow the [GaudiLabs V4 manual, pages 3–4](https://www.gaudi.ch/OpenTheremin/images/stories/OpenTheremin/OTV4/Instructions_OpenThereminV4.pdf#page=3) for grounding. Connect the **Audio** jack to a wired amplifier or active speaker. Start with the amplifier turned down. A stereo breakout carries the mono sound on the **left** and a possible gate signal on the right. Monitor the left alone. Mixing in the right can produce clicks at the gate threshold. See [GaudiLabs CV and gate](https://www.gaudi.ch/OpenTheremin/index.php/opentheremin-v4/control-voltage-gate) and [FAQ](https://www.gaudi.ch/OpenTheremin/index.php/home/notes).
2. Let it warm up for a few minutes. Leave the lower two knobs alone during calibration. Put **Volume** and **Pitch** near center. Hold Function until calibration begins, just over two seconds, then release and step clear. Wait for blue Play. The audio build plays prompts. Center calibration preserves the saved MIDI setup. Volume fully left with Pitch fully right requests a settings save.
3. Start with the center register and timbre 1. The lower knobs use [MrDham’s Parameter and Value menu](../README.md#open-theremin-and-midi-interface-guide). Select parameter **1** and move Value to low, center or high for −1, 0 or +1 octave. Parameter **2** selects the eight timbres by moving Value through its eight sectors. Moving Parameter alone does not apply a new Value. The original GaudiLabs lower-knob instructions apply to its stock firmware.
4. Hold the pitch hand still. Lower the other hand toward the loop until silent. Slowly lift it for a swell, then repeat in short pulses. Volume adjusts antenna sensitivity. Use the speaker for listening level. Expect a smooth fade, a usable quiet region and clear starts and stops.
5. Hold the loop hand steady and approach the rod slowly. Pitch should rise continuously to the ear. Move back for a descending slide. Pause on a note and gently wiggle a finger to produce vibrato. Use Pitch to set the edge of the playing range. Try a low slide too. See [Carolina Eyck’s technique overview](https://www.carolinaeyck.com/theremin) and [Moog’s volume-hand exercises, pp. 16–17](https://cdn.inmusicbrands.com/Moog/EtherwaveTheremin/Etherwave-Theremin_Manual_2022.pdf#page=16).
6. Try all three registers and eight timbres. Turn down the speaker before switching timbres. Tap Function to mute while sustaining a note, then tap again to resume. Repeat with Bridge and a MIDI monitor running. Keep the browser synthesizer closed so it cannot mask a fault. Listening alone cannot measure serial timing.

For a hardware report, record the board revision, firmware checksum, settings, audio channel and speaker. Include a short left-channel recording with steady tone, quiet fade, glide, vibrato, rapid pulses and Mute. Note any pitch jumps, clipping, clicks or delay and whether they correlate with MIDI activity.

## What the firmware does

The external 31.25 kHz sample clock drives INT1 every 32 µs. The interrupt latches the previous sample, looks up one of eight 1,024-sample wavetables and stages the next 12-bit word for U6. The 16-bit phase increment controls pitch. The loop feeds a curved gain law `v × (v + 2)` with an 8-bit input. MIDI uses the foreground UART. A long message burst can delay the next hand-position update while the audio interrupt keeps running.

One pitch increment is 31,250 / 65,536 ≈ 0.477 Hz. This is about 1.9 cents at 440 Hz and 7.5 cents at 110 Hz. This is a digital resolution estimate. Physical stability also depends on trim, oscillator jitter, grounding and the player's position. A slow slide in the bass is a useful listening check.

The [verification matrix](verification.md) exercises the compiled firmware. The audio tests reconstruct U6 words and check gain, fundamental frequency, timbre changes and mute even if volume edges stop. They also check rollback when the external clock fails. Those tests cannot establish actual hand-to-sound latency, analog output quality, pitch field linearity or the feel of a real V4.

# OpenTheremin V4 MIDI controller firmware

[![Firmware verification](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/actions/workflows/firmware-verification.yml/badge.svg?branch=main)](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/actions/workflows/firmware-verification.yml)
[![Firmware release](https://img.shields.io/github/v/release/fantuznet/OpenTheremin_V4_with_MIDI?label=firmware)](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/latest)
[![Arduino Uno](https://img.shields.io/badge/Arduino-Uno-00878F?logo=arduino&logoColor=white)](#installation)
[![OpenTheremin Bridge](https://img.shields.io/github/v/release/fantuz/OpenTheremin-Bridge?label=OpenTheremin%20Bridge)](https://github.com/fantuz/OpenTheremin-Bridge/releases/latest)
[![License GPLv3](https://img.shields.io/badge/license-GPLv3-blue)](LICENSE)

Use an OpenTheremin V4 as a hands-free MIDI controller for rekordbox or another MIDI app. The Arduino firmware reads the two antennas and sends MIDI over the instrument's USB serial connection at **31,250 baud**. The default controller profile mutes the built-in audio and maps both antennas to MIDI Control Change messages.

[OpenTheremin Bridge](https://github.com/fantuz/OpenTheremin-Bridge) is the companion desktop app and CLI. It reads this firmware's USB serial stream and forwards the MIDI messages to an output your music software can use.

## Downloads and compatibility

| Component | Availability |
| --- | --- |
| Arduino firmware | [Stable v2.2.0 release](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/tag/v2.2.0) · [Source ZIP](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/archive/refs/tags/v2.2.0.zip) · [Sketch-only HEX](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/download/v2.2.0/OpenThereminV4-controller-31250-bridge3-muted-v2.2.0.hex) · [SHA-256 checksums](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/download/v2.2.0/SHA256SUMS) |
| Desktop Bridge | [Latest stable installers and portable downloads](https://github.com/fantuz/OpenTheremin-Bridge/releases/latest) for Windows x64, macOS Apple Silicon, and Linux x86-64. Use [Bridge v0.2.1](https://github.com/fantuz/OpenTheremin-Bridge/releases/tag/v0.2.1) with this release. Windows hardware test evidence for earlier Bridge builds is listed below. |

The firmware builds on [MrDham V2.1](https://github.com/MrDham/OpenTheremin_V4_with_MIDI/releases/tag/V2.1), a fork of [GaudiLabs/OpenThereminV4](https://github.com/GaudiLabs/OpenThereminV4). [fantuz/OpenThereminV4](https://github.com/fantuz/OpenThereminV4) tracks the GaudiLabs reference line for hardware and firmware comparisons. This controller fork keeps the original eight-position [settings menu](#settings) and [calibration and save gestures](#calibration-and-configuration-saving).

## Controller defaults

These settings apply when there is no valid saved v2 settings record.

| Setting | Default |
|---|---|
| Register / timbre | Center register / first wavetable |
| MIDI channel | Channel 2 (status low nibble `1`) |
| Note lifecycle | Aftertouch off, legato off, pitch bend off |
| Pitch-bend range | 48 semitones, stored but inactive while pitch bend is off |
| Trigger / velocity | 127, which disables Note On and Pitch Bend output |
| Loop antenna | CC7, one 7-bit value when it changes |
| Rod antenna | CC18, one 7-bit value when it changes; range follows pitch, tuning and register |
| Audio | Muted controller build |

The corresponding build defaults are `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1`, `OT_MUTE_AUDIO=1`, `OT_MIDI_SCHEDULER_TICKS=141` and `OT_MIDI_WINDOW_BYTES=12`. Legacy V2 MIDI settings are deliberately erased on first boot. The old antenna-calibration bytes at 0–11 are never erased: a semantically valid legacy calibration is used immediately and migrated transactionally into the new dual-slot calibration store. A valid controller-settings v2 record overrides the runtime table, so a previously saved setup can produce different messages.

The onboard CH340 carries the MCU's 31,250-baud UART stream over USB serial. OpenTheremin Bridge forwards that stream to a MIDI destination. The three-byte compatibility profile also works with converters that read fixed groups of three bytes. The same UART can feed an add-on MIDI OUT circuit, which still needs physical verification. [DIN test tracker](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/6)

MIDI output is bounded to 12 complete bytes per nominal 4.512 ms scheduler visit. Note Off and panic traffic has priority and is never coalesced. Every emitted note-start or legato bundle is indivisible and preserves its bend/note order; when paired-rod fairness defers a not-yet-emitted legato target for one visit, a newer target may replace that unsent target. Loop CC, rod CC, pitch bend and optional Channel Pressure use four round-robin latest-value slots. If a complete controller message does not fit, it waits, and a newer continuous value may replace the pending one. A six-byte 14-bit rod pair is never split. There is no raw-byte FIFO to overflow, truncate or interleave messages.

`OT_MUTE_AUDIO=1` is also the default. The audio DAC is held at its silent midpoint and wavetable generation is removed from the sample interrupt. Antenna sensing, MIDI, CV, gate, calibration and shared LDAC timing remain active. Audio prompts are skipped entirely in this profile rather than reproduced as silent delays. Set it to 0 in `build.h` to restore normal theremin audio and audible calibration prompts.

## Verification

- **Firmware on hardware.** The default build passed calibration, controller-settings save, EEPROM retention after a power cycle, and USB MIDI output on a V4. [Firmware bench results](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/11#issuecomment-7625333760)
- **Windows MIDI forwarding.** The tagged Bridge v0.1.0 CLI passed a physical loopMIDI capture. The v0.2.0 RC2 GUI passed live MIDI-OX testing with Monitor set to Decoded, Hex, and Off. The released v0.2.0 Windows installer passed install, launch, and uninstall without the Visual C++ Redistributable. [CLI capture](https://github.com/fantuz/OpenTheremin-Bridge/issues/11#issuecomment-7638112330) · [GUI hardware result](https://github.com/fantuz/OpenTheremin-Bridge/pull/16#issuecomment-7656151258) · [v0.2.0 release notes](https://github.com/fantuz/OpenTheremin-Bridge/releases/tag/v0.2.0)
- **Open hardware checks.** AVR simulation verified the 12-byte scheduler ceiling. The [MCU TX logic-analyzer trace](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/12), [physical DIN output](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/6), and [live Bridge forwarding on macOS and Linux](https://github.com/fantuz/OpenTheremin-Bridge/issues/13) remain open.

See the [verification matrix](docs/verification.md), [firmware timing comparison](docs/firmware-review.md), [hardware smoke-test worksheet](docs/hardware-smoke-test.md), and [Bridge firmware compatibility guide](https://github.com/fantuz/OpenTheremin-Bridge/blob/v0.2.0/docs/firmware-compatibility.md) for test scope and build details.

## Installation

1. Download and extract the [v2.2.0 firmware source ZIP](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/archive/refs/tags/v2.2.0.zip). Keep the whole `Open_Theremin_V4` folder together.
2. Open [`Software/Open_Theremin_V4/Open_Theremin_V4.ino`](Software/Open_Theremin_V4/Open_Theremin_V4.ino) in Arduino IDE. Install **Arduino AVR Boards** in Boards Manager if needed. Firmware CI uses AVR Boards 1.8.8. Select **Tools → Board → Arduino AVR Boards → Arduino Uno** for the V4's 16 MHz ATmega328P. [Arduino IDE upload guide](https://support.arduino.cc/hc/en-us/articles/4733418441116-Upload-a-sketch-in-Arduino-IDE)
3. Connect the Theremin's side USB port. Temporarily disconnect the rear ribbon cable on the Eurorack version. Select the instrument's port under **Tools → Port**. Close the Bridge and any serial monitor before uploading.
4. Leave [`build.h`](Software/Open_Theremin_V4/build.h) at its defaults for USB serial through the Bridge. Click **Verify**, then **Upload**. The firmware uses 31,250 baud, three-byte MIDI compatibility, and muted audio.

## First test on Windows

1. [Upload the Arduino sketch](#installation) and close Arduino Serial Monitor and any serial converter. Start loopMIDI, create a port, and open [OpenTheremin Bridge v0.2.0](https://github.com/fantuz/OpenTheremin-Bridge/releases/tag/v0.2.0). Select the Theremin's COM port and the loopMIDI destination, then click **Start bridge**. Use **Refresh ports** if a port is missing. The Bridge asserts DTR and waits 1.5 seconds for the controller to restart.
2. Open that virtual input in MIDI-OX with channel messages enabled. Once the firmware is running in PLAY, tap the function button to enter MUTE. At the default channel, expect Note Off `91 nn 00`, All Notes Off `B1 7B 00`, then All Sound Off `B1 78 00`. This works independently of antenna calibration and is sent immediately even if the external sample clock has stopped. Tap again to play.
3. After calibrating, move one hand at a time. Expect `B1 07 vv` for the loop and `B1 12 vv` for the rod (`vv` is the changing value in hex). If the board has a saved synth setup, use parameter slots 3, 4, 6, 7 and 8 to set channel 2, note lifecycle 0, trigger 127, rod CC18 and loop CC7. The original parameter guide is below.
4. Release the input in MIDI-OX if necessary. Open MIDI Learn in rekordbox Performance mode, select the virtual port, and learn each as a 7-bit absolute knob/slider. [AlphaTheta MIDI Learn guide](https://cdn.rekordbox.com/files/20241203210623/rekordbox7.0.5_midi_learn_operation_guide_EN.pdf)

To see messages in the GUI, stop the Bridge and select **Decoded** or **Hex** before restarting. **Off** keeps forwarding active with the sent and error counters. The equivalent CLI diagnostic command is below. Replace `COM11` and `loopMIDI Port` with the names on your system.

```powershell
.\opentheremin-bridge.exe run --serial COM11 --baud 31250 --midi-out "loopMIDI Port" --monitor decoded
```

For optional DIN bench testing, connect the Theremin OUT to the interface IN and monitor it alongside USB. On a Roland UM-3G, set the matching port's THRU switch to OFF for USB capture. Set `OT_MIDI_THREE_BYTE_ONLY=0` to allow standard two-byte Channel Pressure when using a message-aware receiver such as the Rust bridge. [V4.5 schematic](https://github.com/GaudiLabs/OpenThereminV4/blob/71c73ad93ec0a0366fb0e692190a0a3ddb8e5cb7/Electronics/OpenThereminV45_Schematic.pdf)

## OpenTheremin and MIDI interface guide

This repository also includes the schematics, circuit board designs, and bills of materials from the OpenTheremin V4.5 hardware lineage. [Hardware files](Electronics)

### New : Improved MPE Compatibility
Version 2.0 of MIDI SW has been improved to better support synthesizers compatible with MIDI Polyphonic Expression (MPE) technology (Support of monophonic aftertouch, list of CC for volume loop more in line with specific musical gestures of MPE instruments, first startup configuration compatible with MPE). MPE offers many advantages for the MIDI theremins (see "First user experience..." later in this readme file).   

### New : Save your favourite configuration
Version 2.0 and higher also provides the capacity to save your favourite startup configuration in EEPROM so as it persits after power OFF/ON cycle (see "Calibration and configuration saving" later in this document). 

### Open Source Theremin based on the Arduino Platform

OpenTheremin is an arduino based real Theremin instrument. The legendary music instrument was invented by Leon Theremin back in 1920. The theremin is played with two antennas, one to control the pitch and one for volume. The electronic shield with two ports to connect those antennas comprises two heterodyne oscillators to measure the distance of the hand to the antenna when playing the instrument. The resulting signal is fed into a AtMega328P microcontroller. After linearization and filtering the circuit generates the instruments sound that is then played through a high quality digital analog audio converter on the board. The characteristics of the sound can be determined by a wave table on the arduino.

For more info on the open source project and on availability of ready made shield see:

http://www.gaudi.ch/OpenTheremin/

### MIDI 1.0 standard
MIDI is an acronym for Musical Interface for Digital Instrument. It is a quite old standard dating
back to 1983 that was initially designed to connect together (keyboard) synthesizers. 
MIDI 1.0 standard is implemented here in the open theremin to allow its usesr to control an external syntheziser. 
More information about MIDI and Theremin : https://app.box.com/s/s3yx1ro1v8ay061626wy09vmbo7do23q 

### MPE (MIDI Polyphonic Expression)
MIDI Polyphonic Expression is an attempt to adapt MIDI 1.0 protocol to polyphonic continuous controllers. 
The development of these controllers by the late 2010’s led to the development of software synths that can be interesting to play with a theremin because of their great Pitch Bend Range of 48 semitones allowing long glissandos. 
Somehow, MPE also incidentaly formalized the way to interact with monophonic continuous controlers like the theremin. 

The onboard USB connection uses a CH340 serial adapter. Direct USB MIDI requires a separate interface. For a compact add-on MIDI connector, see the [MIDI Association TRS specification](https://www.midi.org/midi-articles/trs-specification-adopted-and-released) and the [hardware smoke-test worksheet](docs/hardware-smoke-test.md).

### First user experience with Open Theremin (MIDI software version 2.0 or higher) paired with the Surge XT software synthesizer

Surge XT is a free, open-source (GNU GPL3) hybrid synthesizer. It is completely independent of the Open Theremin with MIDI project, but when used in conjunction with it, this synthesizer could provide a very satisfying user experience. 

1. Install SURGE XT from https://surge-synthesizer.github.io/ on your computer
2. Power and ground your theremin. For this synth example select the original V2.1 settings listed under Default Startup Configuration below.
3. Connect your theremin's MIDI interface to your computer (if you have a "twin DIN" to USB cable, connect MIDI IN cable to the theremin)
4. Let your theremin warm up and calibrate it with Pitch and Volume knob at 12 o'clock 
5. Start SURGE XT in standalone mode and activate the proper MIDI input connected to your theremin in option menu.
6. Configure audio properly in Surge XT (depending on your system)
7. Activate MPE mode
8. Select a fancy preset
9. Play

### How does it work ? 

The MIDI open theremin generates NOTE ON/OFF messages and  Continuous Controler changes (MIDI CC) depending on settings and hands' position next to antennas. 


MIDI CC: 

It is possible to assign independant MIDI CCs to the PITCH ANTENNA (ROD) and to the VOLUME ANTENNA (LOOP).  

NOTE ON/OFF: 

In MIDI standard NOTE ON/OFF messages have a NOTE NUMBER and a VELOCITY. 

Let's consider a Fade-in / Picth Variation / Fade-out sequence (I use right handed convention): 

 1. Fade-In

     When left hand moves away from VOLUME ANTENNA (LOOP) and volume crosses a settable threshold (Volume trigger), a NOTE ON is generated. VELOCITY depends on how fast left hand is moving.
     Right hand's position next to PITCH ANTENNA (ROD) determines the starting NOTE NUMBER. 


 3. Pitch variation

    When right hand moves next to PITCH ANTENNA (ROD), PITCH BEND messages are generated (if activated) to reach exact pitch as long as pitch bend range will do.  Beyond, a new NOTE ON followed by a NOTE OFF for the previous note are generated if legato mode is activated. Pitch bend range can be configured (1, 2, 4, 5, 7, 12, 24 or 48 semitones) to align with synth's maximum capabilities. 

 4. Fade-Out

    When left hand moves close to VOLUME ANTENNA (LOOP) and volume goes under Volume trigger threshold, a NOTE OFF is generated to mute the playing note. 

  
MONOPHONIC AFTERTOUCH: 

It is possible to control Monophonic Aftertouch with the upper range of VOLUME ANTENNA (LOOP). 
It works like the CC assigned to the antenna except that the CC covers the full range of the antenna sensitivity whereas Aftertouch covers the upper 50% range with a full 7 bits definition (from 0 to 127). Thus, aftertouch provides an additional control, allowing you to modulate the sound after the note has been played and has become audible. 

Channel Pressure is a two-byte MIDI message. It is intentionally suppressed while `OT_MIDI_THREE_BYTE_ONLY` is 1 for compatibility with legacy converters that group serial input in threes. Physical DIN still receives every emitted Note, CC and Pitch Bend message. The Rust OpenTheremin Bridge understands standard variable-length MIDI, so setting the option to 0 works over USB as well as DIN.

For rekordbox, Channel Pressure has no automatic audio-FX meaning. Its documented MIDI Learn path is CC-oriented, so pressure is useful only if the particular target explicitly learns or accepts a `Dn vv` message. A future rekordbox-focused option should expose the same upper-half response as an ordinary assignable CC instead. Channel Pressure remains valuable for synthesizers over either standards-aware path; the bridge-safe default continues to suppress it.

MUTE CAPACITIVE BUTTON: 

Sends current NOTE OFF, ALL NOTE OFF and ALL SOUND OFF messages on selected channel so as no sound survives to "mute order" and keep the theremin in mute state (no sound and no MIDI massages) until it is pushed again. 

### Settings

The original MrDham eight-position menu arrangement is intentionally preserved. The Register knob selects one of the eight sectors and the Timbre knob changes that sector's value. A selector move must cross a 32-ADC-count threshold; data-knob changes continue to use the last selector position that crossed that threshold, which reduces accidental writes into a neighboring sector. This is hysteresis, not a change to the menu labels or values.
 
 "Register" pot becomes "Selected Parameter" pot and have 8 positions. 
 
 "Timbre" pot becomes "Parameter's Value" and have a variable number of positions depending on selected parameter: 
 
 1. Register: 3 positions (-1 Octave, center, +1 Octave) as in original Open Theremin V4 

 2. Timbre: 8 positions as in original Open Theremin V4

 3. Channel: 16 positions (channel 1 to 16)

 4. Note Lifecycle: 8 positions 
     Activates Aftertouch (MSB), Legato and PitchBend (LSB) in a 3 bit binary encoding mode.  

 5. Pitch bend range: 8 positions (1, 2, 4, 5, 7, 12, 24, 48 Semitones). 
     For classical glissando and in order to have same note on audio and MIDI, use exactly same pitch bend range on your synth. 
     Maximum setting possible is recomended.

 6. Volume trigger / Velocity sensitivity (how fast moves the volume loop's hand): 128 positions (0 to 127)

    The volume trigger can be configured so as we have some volume at note attack on percussive sounds.

    The volume trigger setting is also used to set sensitivity for velocity (how fast left hand is moving when note is triggered).

    Volume trigger = 127 (Maximum) won't generate any NOTE ON. It can be used to generate MIDI CC only.

    Tweakable parameter in application.cpp: "#define VELOCITY_SENS 9" -> How easy it is to reach highest velocity (127). Something betwen 5 and 12.
    Changing this to your taste may require some test and trial.
     
 7. Rod antenna MIDI CC: 8 positions
   
     None, 8-Balance, 10-Pan, 16-MSB/48-LSB-GeneralPurpose-1, 17-MSB/49-LSB-GeneralPurpose-2, 18-GeneralPurpose-3, 19-GeneralPurpose-4, 74-cutoff

    For 14 Bit CC messages, MSB and LSB are always sent together and in the following order: MSB (1st), LSB (2nd) as per MIDI 1.0 Standard.

    The receiver can bufferize MSB to synchronize it with the LSB.

    In function "Application::set_parameters" of application.cpp you can tweak the code to configure the list of CC associated Rod antenna.

    You can aslo scale the CC sensivity to hand movement (128 corresponding to 1:1 scale).

    Manipulation of Rod antenna MIDI CC is not error proof. It is much easier to change its value in MUTE mode. 
    
 8. Loop antenna MIDI CC: 8 positions

     None, 1-Modulation, 2-breath, 4-Pedal, 7-Volume, 11-Expression, 71-Resonnance, 74-Cutoff

     Before 2.0, the 8 positions used to be 1-Modulation, 7-Volume, 11-Expression, 71-Resonnance, 74-Cutoff, 91-Reverb, 93-Chorus, 95-Phaser. This modification was decided in order to allow "None" option and to give priority to CC numbers that better correspond to a musical gesture than to an effect control (e.g. Breath over Reverb).

     In function "Application::set_parameters" of application.cpp you can tweak the code to configure the list of CC associated Loop antenna.

     Manipulation of Loop antenna MIDI CC is not error proof. It is much easier to change its value in MUTE mode. 
   
Select a Parameter and move "Parameter's Value" to change corresponding setting 

While you rotate the pots, the LED toggles (OFF/PINK) every steps to give you some angular feedback before going back to PLAY/MUTE Status. 
Please look at the quick guide here for more detail: https://github.com/MrDham/OpenTheremin_V4_with_MIDI/blob/main/Antiseche%20open%20theremin%20PnB.pdf 
 
### Default Startup configuration

This branch defaults to the two-controller configuration described above. For the original V2.1 MPE synth configuration, select the following settings with the two parameter knobs.

 1. Register = Center 

 2. Timbre = 1st Waveform 

 3. Channel = MIDI Channel 2 

 4. Note Lifecycle = Aftertouch on/Legato on/Pitch Bend on 

 5. Pitch bend range = 48 Semitones

 6. Volume trigger = 0

 7. Rod antenna MIDI CC = None

 8. Loop antenna MIDI CC = 7-Volume. 

Before version 2.0 it used to be: Register = Center, Timbre = 1st Waveform, Channel = MIDI Channel 1, Note Lifecycle = Legato on/Pitch Bend on, Pitch bend range = 2 Semitones, Volume trigger = 0, Rod antenna MIDI CC = None, Loop antenna MIDI CC = 7-Volume


You can save your own favourite startup configuration in EEPROM (see "CALIBRATION AND SAVING STARTUP CONFIGURATION") so as it persists after Power OFF ON cycle. 

### Technical detail about MPE impacting settings

A global principle of MPE is to define one or two zones (called Upper and Lower Zone), 
each one having a Manager Channel (1 or 16) and a group of Member Channels (between Channel 2 and
Channel 15). These Member Channels are purposed to distribute the polyphonic notes when using a
polyphonic controller, each note being taken as a monophonic instrument. This way, each note can
have its own Pitch Bend, its own Aftertouch and its own Continuous Controlers. Hence the name of
“polyphonic expression”.

A common default setting of MPE synths is to have Pich Bend Range of Manager Channel set to 2 (for Pitch wheel control) and
Pitch Bend Range of Member Channels set to 48 (for long glissandos). 

Without entering into too much detail here, the theremin being monophonic, it simply needs to use
one of the Member Channels (e.g. Channel 2 for the Lower Zone) and to have Pitch Bend Range set
to 48 to be able to control properly a MPE synth. 

However, there is one limitation : The open theremin won't send any RPN message to configure the receiver (the role to configure another device is not taken by the open theremin, intentionally). It is up the user to configure the synth with proper settings. Activating MPE with with one zone (Lower Zone) and one Member Channel should work properly. This point is to be considered particularly when using a DAW.  

### Calibration and configuration saving

You can perform calibration with or without saving your configuration (in both cases antennas are calibrated). If you save a configuration, it will persist after Power OFF-ON cycle. 

Controller settings use two alternating records at EEPROM 32 and 64. Calibration independently uses packed 22-byte `OTC1` records at 96 and 128. Both stores carry a schema version, wrap-aware sequence, semantic checks and CRC-16/CCITT. A save invalidates the alternate destination, writes its body and CRC, commits its four magic bytes last, then compares a full readback. If a write is torn or verification fails, the previous valid generation remains available.

Calibration records accept only DAC values 0–4095 and pitch/volume periods 18,824–29,090 timer ticks. When neither `OTC1` slot is valid, bytes 0–11 are read as the old signed layout and accepted only through those same bounds. A valid legacy calibration is used for that boot and migrated without changing or erasing bytes 0–11; if migration fails it remains usable and the next boot retries. Invalid legacy data is not converted into a plausible-looking record: the unit must complete a fresh physical calibration.

Downgrading needs one explicit precaution. Once either `OTC1` slot is valid, this firmware ignores legacy bytes 0–11. An older firmware may recalibrate only that legacy block, but those newer physical values will not supersede the still-valid `OTC1` record when this firmware is installed again. Before returning from such a downgrade, invalidate both `OTC1` slots or perform a fresh calibration with the new firmware; back up EEPROM first.

The calibration search is a bounded bisection over the 12-bit DAC range. It measures both endpoints, requires a bracketed target, allows at most 12 midpoint iterations and rejects invalid, flat, unbracketed or non-monotonic responses. Pitch and volume are committed as one result only after both reach a measured in-tolerance point and their base periods pass the record bounds. A failed or partial run leaves the previous valid calibration untouched.

How to save configuration during calibration:

 1. Turn Volume full left

 2. Turn Pitch full right

 3. Long press Function Button

    *  Wait for end of calibration 

 4. Re-center Pitch & Volume

Keep Pitch and Volume centered—or use any positions other than the two opposing endpoint bands—to perform calibration without saving the controller configuration.

The settings-save gesture is qualified from nine 10-bit ADC samples of each upper pot. It is accepted only when the Volume median is 0–7 and the Pitch median is 1016–1023. The median rejects isolated ADC spikes while preserving the deliberate fully-left/fully-right gesture; the thresholds are the final eight counts and were selected from measured kit endpoints of Volume 0–2 and Pitch 1019–1023. The two lower menu knobs are not read for this decision. This is not endpoint snapping: ADC values are not rewritten, and a unit whose median cannot reach both bands should be measured and treated as a failed physical gesture test rather than silently widening the release firmware.

The LEDs distinguish outcomes in muted-audio builds: normal Play follows a successful calibration-only run, and two short simultaneous flashes precede Play after a successful settings save. Both LEDs off means calibration or its record verification failed; red only means calibration committed but the requested controller-settings record did not verify. Re-center the upper pots after either operation.

### Audio output 

Audio is muted in the default controller build. U6 is initialized to its 2048 midpoint and receives no play-mode waveform writes. This greatly reduces flash use and sample-interrupt work. Set `OT_MUTE_AUDIO` to 0 and rebuild for the original audio behavior. Calibration remains functional in muted mode, but its countdown tones and their delays are omitted; use the LEDs for status.

### CV GATE 

CV GATE processing from antennas to output jacks is the same as in classic open theremin V4. I just increased precision of associated mathematics to follow more accurately audio and MIDI frequency so as you can control your analog devices and MIDI devices side by side. 

### Need some support ? 
For this product line, log bugs, requests and test results in [fantuznet/OpenTheremin_V4_with_MIDI](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues). Upstream behavior can still be compared with the MrDham and GaudiLabs trackers.

### Any questions about MIDI and theremins ?
The answer is probably there: https://app.box.com/s/s3yx1ro1v8ay061626wy09vmbo7do23q 

### Added and removed compare to Open Theremin V4. 
Serial communication implemented for program monitoring purpose was removed (Particularly during calibration).
If you need to monitor calibration for antenna problem fixing, please use original master branch from 
https://github.com/GaudiLabs/OpenThereminV4. 

Serial port is used to send MIDI messages now. 

### How to know in which firmware version the device is running
* V1.x: The melody at the begining of calibration is an ascending sequence: C4, C5, C6.
* V2.x: The melody at the begining of calibration is a descending sequence: C6, C5, C4. 
  
### Aknowledgement
All this is based on the original project created by Urs Gaudenz with great contributions from Thierry Frenkel. Open theremin V3 and now V4 have been great fun to play since 2017 for me. Thanks !

Many thanks to @JuliusKB (https://github.com/JuliusKB) for test, trial and fruitfull challenge on design during the developement phase of version 1.0. 

Many thanks to Pat Morisson (https://www.saxophoneboutique.com/) for his testing, and for encouraging to explore MPE during the development phase of version 2.0. He was a huge help in setting up a “plug-and-play” scenario with MIDI. 

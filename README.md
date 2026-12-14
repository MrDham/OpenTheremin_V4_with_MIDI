# OpenTheremin V4 with MIDI

Play the V4 through its **Audio jack** or use it with a MIDI synthesizer. The standard Arduino build keeps the V2.1 instrument settings, including notes, legato, pitch bend and monophonic aftertouch. A second build option turns the antennas into two independent MIDI controls. Both use the original [eight-position menu](#settings) and [calibration and save gesture](#calibration-and-configuration-saving).

[Playing and listening guide](docs/audio.md) · [USB MIDI with OpenTheremin Bridge](#usb-midi-with-opentheremin-bridge) · [Hardware files](Electronics) · [AVR tests](docs/verification.md)

## Installation

**Before upgrading from V2.1, record your MIDI settings and back up EEPROM.** On first boot the new settings store clears the old raw MIDI values at bytes 12–31. Valid legacy antenna calibration at bytes 0–11 is preserved and migrated separately. See [calibration and configuration saving](#calibration-and-configuration-saving) for details, including downgrades.

1. Download this repository and keep the entire sketch folder together. Open [Open_Theremin_V4.ino](Software/Open_Theremin_V4/Open_Theremin_V4.ino) in Arduino IDE. Install Arduino AVR Boards and select **Arduino Uno** for the V4's 16 MHz ATmega328P.
2. For a playable instrument, leave [build.h](Software/Open_Theremin_V4/build.h) unchanged. For hands-free CC control, set `OT_CONTROLLER_PROFILE` to `1` before compiling.
3. Connect the side USB port. Temporarily disconnect the rear ribbon cable on the Eurorack version. Select the instrument under **Tools → Port**, close Bridge and other serial applications, then verify and upload.
4. Start with speaker volume low. Let the instrument warm up. Keep the upper controls near center and hold Function until calibration starts. Step away from the antennas and wait for Play.

## Choosing a profile

| Fresh settings | Instrument (default) | Controller (`OT_CONTROLLER_PROFILE=1`) |
| --- | --- | --- |
| Onboard audio and calibration tones | On | Muted |
| MIDI channel and rate | Channel 2 at 31,250 baud | Channel 2 at 31,250 baud |
| Loop | CC7, note trigger at 0 and Channel Pressure | CC7 only, trigger at 127 |
| Rod | Pitch bend, ±48 semitones, no rod CC | CC18 |
| Note lifecycle | Aftertouch, legato and pitch bend on | All three off |
| Register and timbre | Center, waveform 1 | Center, waveform 1 |

A valid saved MIDI configuration takes priority over the table. Reflashing alone will not change saved mappings. To restore the instrument settings, use the [startup configuration](#default-startup-configuration) and save deliberately. The audio and message-length options below are set at compile time.

- `OT_MUTE_AUDIO=0` enables onboard sound, including on a controller with CC7 and CC18.
- `OT_MIDI_THREE_BYTE_ONLY=1` suppresses two-byte Channel Pressure for older fixed-length converters. The instrument defaults to `0` and the controller to `1`.
- `OT_MIDI_BAUD` defaults to `31250`. USB serial and an optional DIN OUT circuit share the UART. Use a matching host rate. Only 31,250 baud supports standard DIN MIDI.

## USB MIDI with OpenTheremin Bridge

The onboard CH340 appears as a serial port. [OpenTheremin Bridge](https://github.com/fantuz/OpenTheremin-Bridge) is an optional open-source desktop app and CLI that turns this stream into a MIDI input. It understands the instrument's two-byte Channel Pressure as well as notes, CCs and pitch bend. [Download installers or portable builds](https://github.com/fantuz/OpenTheremin-Bridge/releases/latest) for Windows x64, macOS Intel or Apple Silicon, and Linux x86-64. The Audio jack works independently.

1. Close Serial Monitor. In Bridge, select the V4 serial port and **31,250 baud**. Choose **Create virtual port — OpenTheremin MIDI** on a supported system, or select an existing destination such as loopMIDI or IAC. [Windows setup and USB recovery](https://github.com/fantuz/OpenTheremin-Bridge/blob/v0.5.1/docs/windows-midi-services.md)
2. Start Bridge. Select **OpenTheremin MIDI** or the chosen destination as an input in your synth or MIDI monitor. Listen on channel 2 or all channels. Set the synth's pitch bend range to ±48 semitones for the fresh instrument profile.
3. Move one hand near each antenna separately. The instrument sends notes and expression. In the controller profile look for `B1 07 vv` on the loop and `B1 12 vv` on the rod. Bridge's **Decoded** and **Hex** modes show traffic. **Off** continues forwarding.

For example, on Windows with an existing loopMIDI port, substitute your own port names.

```powershell
.\opentheremin-bridge.exe run --serial COM11 --baud 31250 --midi-out "loopMIDI Port" --monitor decoded
```

## Verification and provenance

The [AVR tests](docs/verification.md) run compiled Uno images and check MIDI ordering, settings recovery, audio and calibration. The scheduler admits complete messages within a 12-byte budget per nominal 4.512 ms visit. Note Off and panic take priority. Pending continuous values can be replaced by newer values. See the [timing comparison](docs/firmware-review.md).

The [CC7 benchmark](docs/volume-response.md) compares V2.1 and both revisions of the instrument. In simulation, the new volume handling reduced stationary updates from 922 to 239 over 120 holds and the median simultaneous CC7 response from 8.75 to 7.11 ms. Stock V2.1 still reached 6.26 ms. Median pitch bend rose from 9.19 to 9.62 ms between revisions.

The optional controller builds match the [v2.3.1 controller HEX files](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/releases/tag/v2.3.1). With Audio + MIDI and [Bridge v0.5.1](https://github.com/fantuz/OpenTheremin-Bridge/releases/tag/v0.5.1), both CCs resumed automatically 1.891 s after COM11 returned on one Windows 11 PC. The fork's [calibration and USB tests](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/11#issuecomment-7625333760) and [Bridge hardware results](https://github.com/fantuz/OpenTheremin-Bridge/blob/2ece78558509a50bebdb7f1cf6dd605ad6f04a5b/docs/windows-midi-services.md#released-bridge-and-firmware) apply to those configurations. The instrument profile needs a separate board check. The [MCU TX trace](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/12) and [physical DIN output](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/issues/6) remain unverified.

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
MIDI stands for Musical Instrument Digital Interface. It is a quite old standard dating
back to 1983 that was initially designed to connect together (keyboard) synthesizers. 
MIDI 1.0 standard is implemented here in the open theremin to allow its usesr to control an external syntheziser. 
More information about MIDI and Theremin : https://app.box.com/s/s3yx1ro1v8ay061626wy09vmbo7do23q 

### MPE (MIDI Polyphonic Expression)
MIDI Polyphonic Expression is an attempt to adapt MIDI 1.0 protocol to polyphonic continuous controllers. 
The development of these controllers by the late 2010’s led to the development of software synths that can be interesting to play with a theremin because of their great Pitch Bend Range of 48 semitones allowing long glissandos. 
Somehow, MPE also incidentaly formalized the way to interact with monophonic continuous controlers like the theremin. 

For USB serial, see [OpenTheremin Bridge](#usb-midi-with-opentheremin-bridge). For a physical MIDI OUT, connect the instrument OUT to the computer interface IN. See the [V4.5 schematic](https://github.com/GaudiLabs/OpenThereminV4/blob/71c73ad93ec0a0366fb0e692190a0a3ddb8e5cb7/Electronics/OpenThereminV45_Schematic.pdf) and [hardware worksheet](docs/hardware-smoke-test.md).

### First user experience with Open Theremin (MIDI software version 2.0 or higher) paired with the Surge XT software synthesizer

Surge XT is a free, open-source (GNU GPL3) hybrid synthesizer. It is completely independent of the Open Theremin with MIDI project, but when used in conjunction with it, this synthesizer could provide a very satisfying user experience. 

1. Install SURGE XT from https://surge-synthesizer.github.io/ on your computer
2. Power and ground your theremin. If you have saved other settings, select the [instrument defaults](#default-startup-configuration) for this example.
3. Start [OpenTheremin Bridge](#usb-midi-with-opentheremin-bridge) for USB serial or connect the Theremin MIDI OUT to your interface MIDI IN.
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

For MIDI Learn in apps such as rekordbox, the controller profile provides two ordinary 7-bit CCs. Select the instrument profile for synthesizers that use Channel Pressure for expression.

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

    Tweakable parameter in application.cpp: "#define VELOCITY_SENS 11" -> How easy it is to reach highest velocity (127). Something betwen 5 and 12.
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

These are the original V2.1 instrument defaults. They apply when `OT_CONTROLLER_PROFILE=0` and no valid settings record exists. You can also select them with the Parameter and Value knobs.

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

The instrument generates sound through the Audio jack. See the [listening guide](docs/audio.md). In the muted controller build, U6 stays at its 2048 midpoint and the sample interrupt skips waveform generation. Calibration still works and the LEDs indicate its result. Countdown tones and their delays are omitted.

### CV GATE 

CV GATE processing from antennas to output jacks is the same as in classic open theremin V4. I just increased precision of associated mathematics to follow more accurately audio and MIDI frequency so as you can control your analog devices and MIDI devices side by side. 

### Need some support ? 
Report firmware bugs and questions in [MrDham’s issue tracker](https://github.com/MrDham/OpenTheremin_V4_with_MIDI/issues). For desktop USB forwarding, use the [OpenTheremin Bridge tracker](https://github.com/fantuz/OpenTheremin-Bridge/issues).

### Any questions about MIDI and theremins ?
The answer is probably there: https://app.box.com/s/s3yx1ro1v8ay061626wy09vmbo7do23q 

### Added and removed compare to Open Theremin V4. 
Serial communication implemented for program monitoring purpose was removed (Particularly during calibration).
If you need to monitor calibration for antenna problem fixing, please use original master branch from 
https://github.com/GaudiLabs/OpenThereminV4. 

Serial port is used to send MIDI messages now. 

### Identifying audio-enabled firmware by its calibration tones
* V1.x: The melody at the begining of calibration is an ascending sequence: C4, C5, C6.
* V2.x: The melody at the begining of calibration is a descending sequence: C6, C5, C4. 
  
### Aknowledgement
All this is based on the original project created by Urs Gaudenz with great contributions from Thierry Frenkel. Open theremin V3 and now V4 have been great fun to play since 2017 for me. Thanks !

Many thanks to @JuliusKB (https://github.com/JuliusKB) for test, trial and fruitfull challenge on design during the developement phase of version 1.0. 

Many thanks to Pat Morisson (https://www.saxophoneboutique.com/) for his testing, and for encouraging to explore MPE during the development phase of version 2.0. He was a huge help in setting up a “plug-and-play” scenario with MIDI. 

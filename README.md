# OPEN THEREMIN V4 
# MIDI controller firmware for rekordbox

This repository belongs to the MIDI-product lineage, not the reference-firmware lineage:

- [GaudiLabs/OpenThereminV4](https://github.com/GaudiLabs/OpenThereminV4) -> [fantuz/OpenThereminV4](https://github.com/fantuz/OpenThereminV4) is the reference line used to compare GaudiLabs hardware, calibration and later firmware changes.
- [GaudiLabs/OpenThereminV4](https://github.com/GaudiLabs/OpenThereminV4) -> [MrDham/OpenTheremin_V4_with_MIDI](https://github.com/MrDham/OpenTheremin_V4_with_MIDI) -> [fantuznet/OpenTheremin_V4_with_MIDI](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI) is the MIDI-product line intended for the controller build.

The controller candidate is tracked in [fantuznet product PR #1](https://github.com/fantuznet/OpenTheremin_V4_with_MIDI/pull/1). Until that PR is merged and passes a physical-board smoke test, the product repository's default branch remains the released MrDham-derived baseline. The two lines should stay separate: selected GaudiLabs fixes can be reviewed and ported, but merging the divergent histories wholesale would also import different calibration and serial-output behavior.

This candidate builds on [MrDham V2.1](https://github.com/MrDham/OpenTheremin_V4_with_MIDI/releases/tag/V2.1). With no valid v2 settings record, its exact runtime defaults are:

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

The corresponding build defaults are `OT_MIDI_BAUD=31250`, `OT_MIDI_THREE_BYTE_ONLY=1` and `OT_MUTE_AUDIO=1`. Legacy V2 MIDI settings are deliberately erased on first boot while the antenna calibration is preserved. A valid v2 record overrides the runtime table, so a previously saved setup can produce different messages.

The default build sends one shared **31,250 baud** stream to the CH340 USB serial input and a correctly wired physical MIDI OUT. The recommended Windows host is [fantuz/OpenTheremin-Bridge](https://github.com/fantuz/OpenTheremin-Bridge), a standards-aware Rust bridge tested with this controller profile. The three-byte-only default also remains compatible with legacy fixed-group converters, but they are no longer the primary path.

`OT_MUTE_AUDIO=1` is also the default. The audio DAC is held at its silent midpoint and wavetable generation is removed from the sample interrupt. Antenna sensing, MIDI, CV, gate, calibration and shared LDAC timing remain active. Set it to 0 in `build.h` to restore normal theremin audio and audible calibration prompts.

The [firmware comparison and timing measurements](docs/firmware-review.md) cover the GaudiLabs and MIDI histories, Arduino builds and simulated UART output. Use the [verification matrix](docs/verification.md) to distinguish emulator evidence from hardware evidence, the [physical smoke-test worksheet](docs/hardware-smoke-test.md) for a board test, and the [release checklist](docs/release-checklist.md) before merging or publishing binaries. The bridge repository owns the reciprocal [firmware compatibility and release-pairing contract](https://github.com/fantuz/OpenTheremin-Bridge/blob/main/docs/firmware-compatibility.md), currently proposed in [bridge PR #5](https://github.com/fantuz/OpenTheremin-Bridge/pull/5).

### First test on Windows

1. Build for **Arduino Uno** (classic 16 MHz ATmega328P). Start loopMIDI, then run `opentheremin-bridge run --serial COM11 --baud 31250 --midi-out "loopMIDI Port" --monitor decoded`, replacing the endpoint names if needed. The bridge's asserted-DTR default intentionally produces the normal Arduino reset pulse and drains the startup transient for 1.5 seconds. Close Arduino Serial Monitor and every legacy converter first because only one process can own the COM port. Leave `OT_MIDI_THREE_BYTE_ONLY` set to 1 for this first conservative profile.
2. Open that virtual input in MIDI-OX with channel messages enabled. Once the firmware is running in PLAY, tap the function button to enter MUTE. At the default channel, expect `B1 7B 00` followed by `B1 78 00`. This works independently of antenna calibration. Tap again to play.
3. After calibrating, move one hand at a time. Expect `B1 07 vv` for the loop and `B1 12 vv` for the rod (`vv` is the changing value in hex). If the board has a saved synth setup, use parameter slots 3, 4, 6, 7 and 8 to set channel 2, note lifecycle 0, trigger 127, rod CC18 and loop CC7. The original parameter guide is below.
4. Release the input in MIDI-OX if necessary. Open MIDI Learn in rekordbox Performance mode, select the virtual port, and learn each as a 7-bit absolute knob/slider. [AlphaTheta MIDI Learn guide](https://cdn.rekordbox.com/files/20241203210623/rekordbox7.0.5_midi_learn_operation_guide_EN.pdf)

`--monitor decoded` is deliberately verbose and is for diagnosis. After confirming the route, run the bridge with `--monitor off` (the default) for normal performance.

For shared USB serial and physical MIDI OUT, the defaults require no source change. Connect OUT to the interface's IN and monitor both inputs. On a Roland UM-3G, set the matching port's THRU switch to OFF for USB capture. `OT_MIDI_THREE_BYTE_ONLY=0` restores standard two-byte Channel Pressure on both DIN and USB when using the Rust bridge; it is incompatible only with legacy converters that blindly group bytes in threes. The base V4.5 side USB uses a CH340G USB-to-serial chip. [V4.5 schematic](https://github.com/GaudiLabs/OpenThereminV4/blob/71c73ad93ec0a0366fb0e692190a0a3ddb8e5cb7/Electronics/OpenThereminV45_Schematic.pdf)

Open Source Theremin Instrument

Schematics, printed circuit board (PCB) design, bill of materials (BOM) and Arduino UNO compatible software with MIDI support for the OpenTheremin V4

This repositoty includes software and hardware design. Anyway just the software part is modified here to support MIDI. 

It is synchronised with V4.5.0 from  GaudiLabs/OpenThereminV4. 

### New : Improved MPE Compatibility
Version 2.0 of MIDI SW has been improved to better support synthesizers compatible with MIDI Polyphonic Expression (MPE) technology (Support of monophonic aftertouch, list of CC for volume loop more in line with specific musical gestures of MPE instruments, first startup configuration compatible with MPE). MPE offers many advantages for the MIDI theremins (see "First user experience..." later in this readme file).   

### New : Save your favourite configuration
Version 2.0 and higher also provides the capacity to save your favourite startup configuration in EEPROM so as it persits after power OFF/ON cycle (see "Calibration and configuration saving" later in this document). 

#  OPEN THEREMIN AND MIDI INTERFACE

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

### Installation
1. Download ZIP file from the green "<> Code" icon and unzip the file in proper directory.  
2. Open up the Arduino IDE (install it from https://www.arduino.cc/)
3. Open the File "Open_Theremin_V4.ino"
4. Select the UART speed and bridge/DIN framing for your connection in `build.h` as described above.

   NOTES: 
   
   * If you look carefully at the schematic, you may notice that the serial controler can no more be reprogramed into a MIDI controler.  
   Anyway, I kept the reference to HIDUINO here, just in case that some users want to add some additional material to make a real MIDI USB interface. 
   
   * Open Theremin being very compact, instead of DIN 5 connector, you might want to use a TRS 2.5 mm (recommanded) or 3.5 mm Jack connector as recently adopted by the MIDI standard: https://www.midi.org/midi-articles/trs-specification-adopted-and-released  
   
5. Connect your Open Theremin to the computer via the USB port on the right side (temporarily disconnect the ribbon cable at the back for the Eurorack version)
6. Select the correct usb port in Tools -> Serial Port
7. Select "Arduino Uno" board in Tools -> Board
8. Upload the code by clicking on the upload button.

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

Settings use two alternating EEPROM records with a schema version, sequence number, semantic checks and CRC-16. A save invalidates the destination, writes its complete body, commits its magic bytes last, then reads it back and invalidates it again if verification fails. If power fails during a later save, the previous valid record is retained. Old MrDham/V2 settings at bytes 12–31 are erased to `0xFF`; calibration values at bytes 0–11 are not erased.

The v2 record protects controller settings only. The 12-byte legacy calibration block at bytes 0–11 retains the original unversioned layout and has no CRC or semantic validation. Preserving it avoids forcing every existing instrument to recalibrate, but a corrupted or incompatible calibration block is outside the v2 fallback guarantee. If calibration behavior is implausible, perform a fresh calibration before diagnosing MIDI mapping.

How to save configuration during calibration:

 1. Turn Volume full left

 2. Turn Pitch full right

 3. Long press Function Button

    *  Wait for end of calibration 

 4. Re-center Pitch & Volume

Keep Pitch and Volume centered to perform calibration without saving configuration. 

The current save test is deliberately strict: the sampled 10-bit Volume value must be below 8 and Pitch must be above 1015 when long-press calibration starts. There is no endpoint snapping in this candidate. A future endpoint-snap change may make worn or imperfect pots easier to use, but it must be measured on real boards and must continue to require the two opposing rails; ordinary center/center calibration must never become a save gesture.

### Audio output 

Audio is muted in the default controller build. U6 is initialized to its 2048 midpoint and receives no play-mode waveform writes. This greatly reduces flash use and sample-interrupt work. Set `OT_MUTE_AUDIO` to 0 and rebuild for the original audio behavior. Calibration remains functional in muted mode, but its countdown tones are silent; use the LEDs for status.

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

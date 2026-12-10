// Build definitions

#ifndef _BUILD_H
#define _BUILD_H

// Use 115200 or 57600 to match the USB serial bridge, or 31250 for DIN.
// Arduino CLI can override this with compiler.cpp.extra_flags=-DOT_MIDI_BAUD=31250.
#ifndef OT_MIDI_BAUD
#define OT_MIDI_BAUD 115200UL
#endif
#if OT_MIDI_BAUD != 115200UL && OT_MIDI_BAUD != 57600UL && OT_MIDI_BAUD != 31250UL
#error "Select 115200 or 57600 for the USB serial bridge, or 31250 for DIN."
#endif

// Set to build with logarithmic 1V/oct pitch control voltage output
#define CV_LOG 1

// Set the trigger levels for the Gate signal (0 to 127 in preparation for later midi extensions)
#define GATE_ON  20 // That's the level which will drive the Gate high when volume increases from lower
#define GATE_OFF 16 // That's the level which will drive the Gate low when volume decreases from higher
// Making both values equal risk the gate signal to bounce, leave at least 4 (hysteresis) between both.
// Set both to 128 to disable the Gate Signal.

#endif // _BUILD_H

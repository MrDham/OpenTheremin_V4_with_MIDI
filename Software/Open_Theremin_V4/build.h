// Build definitions

#ifndef _BUILD_H
#define _BUILD_H

// The fork defaults to one shared stream for USB serial and physical MIDI DIN.
// USB-only builds may select 115200 or 57600 instead.
// Arduino CLI can override this with compiler.cpp.extra_flags=-DOT_MIDI_BAUD=31250.
#ifndef OT_MIDI_BAUD
#define OT_MIDI_BAUD 31250UL
#endif
#if OT_MIDI_BAUD != 115200UL && OT_MIDI_BAUD != 57600UL && OT_MIDI_BAUD != 31250UL
#error "OT_MIDI_BAUD must be 31250, 57600, or 115200."
#endif

// Legacy fixed-three-byte serial bridges cannot frame the two-byte MIDI
// channel-pressure message. The Rust OpenTheremin Bridge and standard DIN MIDI
// handle variable message lengths correctly. Keep 1 for the conservative first
// controller release; set 0 only with a standards-aware receiver/bridge.
#ifndef OT_MIDI_THREE_BYTE_ONLY
#define OT_MIDI_THREE_BYTE_ONLY 1
#endif
#if OT_MIDI_THREE_BYTE_ONLY != 0 && OT_MIDI_THREE_BYTE_ONLY != 1
#error "OT_MIDI_THREE_BYTE_ONLY must be 0 or 1."
#endif

// Controller-only builds hold the audio DAC at its silent midpoint and remove
// wavetable generation from the sample interrupt. Set to 0 for normal audio.
#ifndef OT_MUTE_AUDIO
#define OT_MUTE_AUDIO 1
#endif
#if OT_MUTE_AUDIO != 0 && OT_MUTE_AUDIO != 1
#error "OT_MUTE_AUDIO must be 0 or 1."
#endif

// Set to build with logarithmic 1V/oct pitch control voltage output
#define CV_LOG 1

// Set the trigger levels for the Gate signal (0 to 127 in preparation for later midi extensions)
#define GATE_ON  20 // That's the level which will drive the Gate high when volume increases from lower
#define GATE_OFF 16 // That's the level which will drive the Gate low when volume decreases from higher
// Making both values equal risk the gate signal to bounce, leave at least 4 (hysteresis) between both.
// Set both to 128 to disable the Gate Signal.

#endif // _BUILD_H

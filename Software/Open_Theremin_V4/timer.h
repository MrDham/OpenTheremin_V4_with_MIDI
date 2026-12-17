#ifndef _TIMER_H
#define _TIMER_H

#include <stdint.h>
#include <util/atomic.h>

extern volatile uint16_t timer;
extern volatile uint16_t midi_timer;

inline uint16_t millisToTicks(uint16_t milliseconds) {
  return milliseconds * (1000.0f/32);
}

inline void resetTimer() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    timer = 0;
  }
}

// ISR only. A long calibration must leave elapsed deadlines due until serviced.
inline void incrementElapsedTicks(volatile uint16_t &counter) {
  const uint16_t elapsed = counter;
  if (elapsed != UINT16_MAX) {
    counter = elapsed + 1;
  }
}

inline void incrementTimer() {
  incrementElapsedTicks(timer);
}

inline void incrementMidiTimer() {
  incrementElapsedTicks(midi_timer);
}

inline uint16_t takeMidiTicksIfDue(uint16_t interval) {
  uint16_t elapsed;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    elapsed = midi_timer;
    if (elapsed >= interval) {
      midi_timer = 0;
    }
  }
  return elapsed >= interval ? elapsed : 0;
}

// Urgent out-of-band traffic (panic or pressure release) owns the current MIDI
// window. Restarting the counter prevents the normal loop from immediately
// appending another full scheduled burst.
inline void restartMidiWindow() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    midi_timer = 0;
  }
}

inline bool timerExpired(uint16_t ticks) {
  uint16_t elapsed;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    elapsed = timer;
  }
  return elapsed >= ticks;
}

inline bool timerUnexpired(uint16_t ticks) {
  return !timerExpired(ticks);
}

inline bool timerExpiredMillis(uint16_t milliseconds) {
  return timerExpired(millisToTicks(milliseconds));
}

inline bool timerUnexpiredMillis(uint16_t milliseconds) {
  return timerUnexpired(millisToTicks(milliseconds));
}

void ticktimer (uint16_t ticks);
void millitimer (uint16_t milliseconds);



#endif // _TIMER_H

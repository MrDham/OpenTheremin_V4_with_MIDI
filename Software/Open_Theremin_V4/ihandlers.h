#ifndef _IHANDLERS_H
#define _IHANDLERS_H

#include <util/atomic.h>

extern volatile uint16_t pitch;              // Pitch value
extern volatile uint16_t vol;                // Volume value
extern volatile uint16_t vScaledVolume;      // Volume byte
extern volatile int16_t pitchCV;              // Pitch CV value
extern volatile uint16_t volCV;                // Volume CV value

extern volatile uint16_t pitch_counter;      // Pitch counter
extern volatile uint16_t pitch_counter_l;    // Last value of pitch counter

extern volatile uint16_t vol_counter;      // Pitch counter
extern volatile uint16_t vol_counter_l;    // Last value of pitch counter

extern volatile uint16_t timer_overflow_counter;         // counter for frequency measurement


extern volatile bool volumeValueAvailable;   // Volume read flag
extern volatile bool pitchValueAvailable;    // Pitch read flag
extern volatile bool volumeCVAvailable;   // Volume CV flag
extern volatile bool pitchCVAvailable;    // Pitch CV flag
extern volatile bool reenableInt1;    // Pitch read flag

extern volatile uint8_t  vWavetableSelector;
extern volatile uint16_t vPointerIncrement; // Table pointer increment

// Test, consume and clear one published capture without an ISR interleaving the
// readiness check and the 16-bit value read.
inline bool takeCapture(volatile uint16_t &source, volatile bool &ready, uint16_t &sample) {
  bool available;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    available = ready;
    if (available) {
      sample = source;
      ready = false;
    }
  }
  return available;
}

inline void setWavetableSampleAdvance(uint16_t val) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    vPointerIncrement = val;
  }
}

inline void setAudioVolume(uint8_t volume) {
  // The maximum is 255 * 257 = 65535, which needs unsigned arithmetic on AVR.
  const uint16_t scaled = static_cast<uint16_t>(volume) * (volume + 2U);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    vScaledVolume = scaled;
  }
}

inline void disableInt1() { EIMSK &= ~ (1 << INT1); }
inline void enableInt1()  { if (reenableInt1) EIMSK |=   (1 << INT1); }

void ihInitialiseTimer();
void ihInitialiseInterrupts();
void ihInitialisePitchMeasurement();
void ihInitialiseVolumeMeasurement();

#endif // _IHANDLERS_H

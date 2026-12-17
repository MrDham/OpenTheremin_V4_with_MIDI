#ifndef _CALIBRATION_STORE_H
#define _CALIBRATION_STORE_H

#include <stdint.h>

// Antenna calibration is independent from the controller-settings records.
// Bytes 0..11 remain the legacy source for one-time migration. The two
// versioned records live beyond both controller-settings slots.
namespace CalibrationStore
{
  static const int SLOT_A_ADDRESS = 96;
  static const int SLOT_B_ADDRESS = 128;

  static const uint16_t DAC_MAX = 4095;

  // A successful antenna calibration targets a 700 Hz beat. These inclusive
  // period limits are derived from the existing accepted drift of +/-150 Hz:
  // ceil(16 MHz / 850 Hz) through floor(16 MHz / 550 Hz).
  static const uint32_t PERIOD_MIN = 18824UL;
  static const uint32_t PERIOD_MAX = 29090UL;

  struct __attribute__((packed)) Payload
  {
    uint16_t pitchDac;
    uint16_t volumeDac;
    uint32_t pitchPeriod;
    uint32_t volumePeriod;
  };

  enum LoadResult : uint8_t
  {
    LOAD_NONE = 0,
    LOAD_RECORD,
    LOAD_LEGACY_MIGRATED,
    LOAD_LEGACY_UNCOMMITTED
  };

  // Validate both DAC and measured-period domains before values reach the
  // analog outputs or runtime pitch/volume calculations.
  bool payloadIsValid(const Payload &payload);

  // Load the newest valid versioned record. If neither slot is valid, accept
  // only a semantically valid legacy block at EEPROM 0..11 and attempt a
  // transactional migration without erasing or modifying that block.
  LoadResult load(Payload &payload);

  // Write a complete payload to the alternate slot. The destination magic is
  // invalidated first and committed last; the prior valid slot remains intact
  // until full readback verification succeeds.
  bool save(const Payload &payload);
}

#endif // _CALIBRATION_STORE_H

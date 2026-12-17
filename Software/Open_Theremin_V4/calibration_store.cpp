#include "calibration_store.h"

#include "EEPROM.h"

#include <stddef.h>

namespace
{
  static const uint32_t CALIBRATION_MAGIC = 0x3143544FUL; // EEPROM bytes: "OTC1"
  static const uint8_t CALIBRATION_VERSION = 1;

  struct __attribute__((packed)) CalibrationRecord
  {
    uint32_t magic;
    uint8_t version;
    uint8_t payloadSize;
    uint16_t sequence;
    CalibrationStore::Payload payload;
    uint16_t crc;
  };

  struct __attribute__((packed)) LegacyCalibration
  {
    int16_t pitchDac;
    int16_t volumeDac;
    int32_t pitchPeriod;
    int32_t volumePeriod;
  };

  static_assert(sizeof(CalibrationStore::Payload) == 12,
      "Unexpected calibration payload layout");
  static_assert(sizeof(CalibrationRecord) == 22,
      "Unexpected calibration record layout");
  static_assert(sizeof(LegacyCalibration) == 12,
      "Unexpected legacy calibration layout");
  static_assert(CalibrationStore::SLOT_A_ADDRESS + sizeof(CalibrationRecord)
          <= CalibrationStore::SLOT_B_ADDRESS,
      "Calibration EEPROM slots overlap");

  uint16_t crc16Ccitt(const uint8_t *data, size_t length)
  {
    uint16_t crc = 0xFFFF;
    while (length-- != 0)
    {
      crc ^= (uint16_t)(*data++) << 8;
      for (uint8_t bit = 0; bit < 8; ++bit)
      {
        crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
      }
    }
    return crc;
  }

  uint16_t recordCrc(const CalibrationRecord &record)
  {
    const size_t first = offsetof(CalibrationRecord, version);
    const size_t last = offsetof(CalibrationRecord, crc);
    return crc16Ccitt(reinterpret_cast<const uint8_t *>(&record) + first,
        last - first);
  }

  bool sequenceIsNewer(uint16_t first, uint16_t second)
  {
    return (int16_t)(first - second) > 0;
  }

  bool readRecord(int address, CalibrationRecord &record)
  {
    EEPROM.get(address, record);
    return record.magic == CALIBRATION_MAGIC
        && record.version == CALIBRATION_VERSION
        && record.payloadSize == sizeof(CalibrationStore::Payload)
        && record.crc == recordCrc(record)
        && CalibrationStore::payloadIsValid(record.payload);
  }

  bool readLegacy(CalibrationStore::Payload &payload)
  {
    LegacyCalibration legacy;
    EEPROM.get(0, legacy);

    if (legacy.pitchDac < 0 || legacy.volumeDac < 0
        || legacy.pitchPeriod < 0 || legacy.volumePeriod < 0)
    {
      return false;
    }

    payload.pitchDac = (uint16_t)legacy.pitchDac;
    payload.volumeDac = (uint16_t)legacy.volumeDac;
    payload.pitchPeriod = (uint32_t)legacy.pitchPeriod;
    payload.volumePeriod = (uint32_t)legacy.volumePeriod;
    return CalibrationStore::payloadIsValid(payload);
  }

  void invalidateMagic(int address)
  {
    for (uint8_t offset = 0; offset < sizeof(uint32_t); ++offset)
    {
      EEPROM.update(address + offset, 0xFF);
    }
  }
}

namespace CalibrationStore
{
  bool payloadIsValid(const Payload &payload)
  {
    return payload.pitchDac <= DAC_MAX
        && payload.volumeDac <= DAC_MAX
        && payload.pitchPeriod >= PERIOD_MIN
        && payload.pitchPeriod <= PERIOD_MAX
        && payload.volumePeriod >= PERIOD_MIN
        && payload.volumePeriod <= PERIOD_MAX;
  }

  LoadResult load(Payload &payload)
  {
    CalibrationRecord first;
    CalibrationRecord second;
    const bool firstValid = readRecord(SLOT_A_ADDRESS, first);
    const bool secondValid = readRecord(SLOT_B_ADDRESS, second);

    if (firstValid && secondValid)
    {
      // As with controller settings, equal generations resolve
      // deterministically to slot B.
      payload = sequenceIsNewer(first.sequence, second.sequence)
          ? first.payload : second.payload;
      return LOAD_RECORD;
    }
    if (firstValid)
    {
      payload = first.payload;
      return LOAD_RECORD;
    }
    if (secondValid)
    {
      payload = second.payload;
      return LOAD_RECORD;
    }

    if (!readLegacy(payload))
    {
      return LOAD_NONE;
    }

    // A failed migration must not make a usable legacy calibration disappear.
    // save() never writes bytes 0..11, so a later boot can retry.
    return save(payload) ? LOAD_LEGACY_MIGRATED : LOAD_LEGACY_UNCOMMITTED;
  }

  bool save(const Payload &payload)
  {
    if (!payloadIsValid(payload))
    {
      return false;
    }

    CalibrationRecord first;
    CalibrationRecord second;
    const bool firstValid = readRecord(SLOT_A_ADDRESS, first);
    const bool secondValid = readRecord(SLOT_B_ADDRESS, second);

    int targetAddress = SLOT_A_ADDRESS;
    uint16_t nextSequence = 1;
    if (firstValid && secondValid)
    {
      if (sequenceIsNewer(first.sequence, second.sequence))
      {
        targetAddress = SLOT_B_ADDRESS;
        nextSequence = first.sequence + 1;
      }
      else
      {
        targetAddress = SLOT_A_ADDRESS;
        nextSequence = second.sequence + 1;
      }
    }
    else if (firstValid)
    {
      targetAddress = SLOT_B_ADDRESS;
      nextSequence = first.sequence + 1;
    }
    else if (secondValid)
    {
      targetAddress = SLOT_A_ADDRESS;
      nextSequence = second.sequence + 1;
    }

    CalibrationRecord record = {};
    record.magic = CALIBRATION_MAGIC;
    record.version = CALIBRATION_VERSION;
    record.payloadSize = sizeof(Payload);
    record.sequence = nextSequence;
    record.payload = payload;
    record.crc = recordCrc(record);

    invalidateMagic(targetAddress);

    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
    for (uint8_t offset = offsetof(CalibrationRecord, version);
        offset < sizeof(CalibrationRecord); ++offset)
    {
      EEPROM.update(targetAddress + offset, bytes[offset]);
    }

    // Commit all four magic bytes last. A partially committed destination
    // cannot equal the complete record magic.
    for (uint8_t offset = 0; offset < sizeof(record.magic); ++offset)
    {
      EEPROM.update(targetAddress + offset, bytes[offset]);
    }

    CalibrationRecord verification;
    bool verified = readRecord(targetAddress, verification);
    const uint8_t *verificationBytes =
        reinterpret_cast<const uint8_t *>(&verification);
    for (uint8_t offset = 0; verified && offset < sizeof(CalibrationRecord);
        ++offset)
    {
      verified = verificationBytes[offset] == bytes[offset];
    }

    if (!verified)
    {
      invalidateMagic(targetAddress);
    }
    return verified;
  }
}

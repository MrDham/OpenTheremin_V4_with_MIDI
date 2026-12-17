#ifndef _CALIBRATION_LOGIC_H
#define _CALIBRATION_LOGIC_H

#include <stddef.h>
#include <stdint.h>

// The deliberate settings-save gesture remains Volume fully left and Pitch
// fully right. Measurements on the tested kit were Volume 0..2 and Pitch
// 1019..1023, so keep the established final-eight-count enter bands. A median
// rejects isolated ADC spikes without widening the gesture from one unit's
// measurements.
static const uint16_t CAL_SAVE_VOLUME_MAX = 7;
static const uint16_t CAL_SAVE_PITCH_MIN = 1016;
static const uint8_t CAL_SAVE_SAMPLE_COUNT = 9;

inline uint16_t calibrationMedianNine(const uint16_t *values)
{
  uint16_t sorted[CAL_SAVE_SAMPLE_COUNT];
  for (uint8_t index = 0; index < CAL_SAVE_SAMPLE_COUNT; ++index)
  {
    sorted[index] = values[index];
  }
  for (uint8_t index = 1; index < CAL_SAVE_SAMPLE_COUNT; ++index)
  {
    const uint16_t value = sorted[index];
    uint8_t position = index;
    while (position != 0 && sorted[position - 1] > value)
    {
      sorted[position] = sorted[position - 1];
      --position;
    }
    sorted[position] = value;
  }
  return sorted[CAL_SAVE_SAMPLE_COUNT / 2];
}

inline bool calibrationSettingsSaveGesture(
    const uint16_t *volumeSamples,
    const uint16_t *pitchSamples)
{
  return calibrationMedianNine(volumeSamples) <= CAL_SAVE_VOLUME_MAX
      && calibrationMedianNine(pitchSamples) >= CAL_SAVE_PITCH_MIN;
}

static const uint16_t CALIBRATION_DAC_MIN = 0;
static const uint16_t CALIBRATION_DAC_MAX = 4095;
static const uint8_t CALIBRATION_MAX_ITERATIONS = 12;
static const uint32_t CALIBRATION_MEASUREMENT_MAX = 2000000UL;

enum CalibrationSolveStatus : uint8_t
{
  CAL_SOLVE_NEEDS_MEASUREMENT = 0,
  CAL_SOLVE_SUCCESS,
  CAL_SOLVE_INVALID_MEASUREMENT,
  CAL_SOLVE_ZERO_SLOPE,
  CAL_SOLVE_UNBRACKETED,
  CAL_SOLVE_NON_MONOTONIC,
  CAL_SOLVE_EXHAUSTED
};

inline bool calibrationMeasurementIsValid(uint32_t measurement)
{
  return measurement != 0 && measurement <= CALIBRATION_MEASUREMENT_MAX;
}

inline uint32_t calibrationAbsoluteError(int32_t error)
{
  return error < 0 ? static_cast<uint32_t>(-static_cast<int64_t>(error))
                   : static_cast<uint32_t>(error);
}

inline bool calibrationErrorsHaveSameSign(int32_t first, int32_t second)
{
  return (first < 0 && second < 0) || (first > 0 && second > 0);
}

// A bounded bisection solver is deliberately used instead of the legacy
// secant update. Every candidate stays in the 12-bit DAC range, no division is
// possible, and a valid result is returned only after a measured point reaches
// the requested tolerance.
class BoundedCalibrationSolver
{
public:
  BoundedCalibrationSolver(uint32_t target, uint16_t tolerance)
    : target_(target), tolerance_(tolerance), lowDac_(CALIBRATION_DAC_MIN),
      highDac_(CALIBRATION_DAC_MAX), lowMeasurement_(0), highMeasurement_(0),
      lowError_(0), highError_(0), candidate_(0), iterations_(0)
  {
  }

  CalibrationSolveStatus begin(
      uint32_t lowMeasurement,
      uint32_t highMeasurement,
      uint16_t &result)
  {
    if (!calibrationMeasurementIsValid(target_)
        || !calibrationMeasurementIsValid(lowMeasurement)
        || !calibrationMeasurementIsValid(highMeasurement))
    {
      return CAL_SOLVE_INVALID_MEASUREMENT;
    }

    lowDac_ = CALIBRATION_DAC_MIN;
    highDac_ = CALIBRATION_DAC_MAX;
    lowMeasurement_ = lowMeasurement;
    highMeasurement_ = highMeasurement;
    lowError_ = static_cast<int32_t>(lowMeasurement_) - static_cast<int32_t>(target_);
    highError_ = static_cast<int32_t>(highMeasurement_) - static_cast<int32_t>(target_);
    iterations_ = 0;

    if (calibrationAbsoluteError(lowError_) <= tolerance_)
    {
      result = lowDac_;
      return CAL_SOLVE_SUCCESS;
    }
    if (calibrationAbsoluteError(highError_) <= tolerance_)
    {
      result = highDac_;
      return CAL_SOLVE_SUCCESS;
    }
    if (lowMeasurement_ == highMeasurement_)
    {
      return CAL_SOLVE_ZERO_SLOPE;
    }
    if (calibrationErrorsHaveSameSign(lowError_, highError_))
    {
      return CAL_SOLVE_UNBRACKETED;
    }

    candidate_ = midpoint();
    return CAL_SOLVE_NEEDS_MEASUREMENT;
  }

  uint16_t candidate() const
  {
    return candidate_;
  }

  CalibrationSolveStatus observe(uint32_t measurement, uint16_t &result)
  {
    if (!calibrationMeasurementIsValid(measurement))
    {
      return CAL_SOLVE_INVALID_MEASUREMENT;
    }

    const uint32_t minimum = lowMeasurement_ < highMeasurement_
        ? lowMeasurement_ : highMeasurement_;
    const uint32_t maximum = lowMeasurement_ > highMeasurement_
        ? lowMeasurement_ : highMeasurement_;
    const uint32_t slack = static_cast<uint32_t>(tolerance_) * 2U;
    if (measurement + slack < minimum || measurement > maximum + slack)
    {
      return CAL_SOLVE_NON_MONOTONIC;
    }

    const int32_t error = static_cast<int32_t>(measurement)
        - static_cast<int32_t>(target_);
    if (calibrationAbsoluteError(error) <= tolerance_)
    {
      result = candidate_;
      return CAL_SOLVE_SUCCESS;
    }

    if (calibrationErrorsHaveSameSign(error, lowError_))
    {
      lowDac_ = candidate_;
      lowMeasurement_ = measurement;
      lowError_ = error;
    }
    else if (calibrationErrorsHaveSameSign(error, highError_))
    {
      highDac_ = candidate_;
      highMeasurement_ = measurement;
      highError_ = error;
    }
    else
    {
      // Zero was handled by the tolerance check, so reaching this branch
      // means the measured response no longer maintains the bracket.
      return CAL_SOLVE_NON_MONOTONIC;
    }

    ++iterations_;
    if (iterations_ >= CALIBRATION_MAX_ITERATIONS || highDac_ - lowDac_ <= 1)
    {
      return CAL_SOLVE_EXHAUSTED;
    }

    candidate_ = midpoint();
    return CAL_SOLVE_NEEDS_MEASUREMENT;
  }

private:
  uint16_t midpoint() const
  {
    return lowDac_ + ((highDac_ - lowDac_) >> 1);
  }

  uint32_t target_;
  uint16_t tolerance_;
  uint16_t lowDac_;
  uint16_t highDac_;
  uint32_t lowMeasurement_;
  uint32_t highMeasurement_;
  int32_t lowError_;
  int32_t highError_;
  uint16_t candidate_;
  uint8_t iterations_;
};

#endif // _CALIBRATION_LOGIC_H

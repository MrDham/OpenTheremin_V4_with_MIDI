#include "calibration_logic.h"

static uint8_t checks = 0;
static uint8_t failure = 0;

static void expect(bool condition, uint8_t id)
{
  ++checks;
  if (!condition && failure == 0)
  {
    failure = id;
  }
}

static void testSaveGesture()
{
  const uint16_t measuredVolume[CAL_SAVE_SAMPLE_COUNT] = {
    0, 2, 1, 7, 0, 2, 1, 0, 2
  };
  const uint16_t measuredPitch[CAL_SAVE_SAMPLE_COUNT] = {
    1023, 1019, 1021, 1016, 1022, 1020, 1023, 1018, 1019
  };
  expect(calibrationSettingsSaveGesture(measuredVolume, measuredPitch), 1);

  const uint16_t boundaryVolume[CAL_SAVE_SAMPLE_COUNT] = {
    7, 7, 7, 7, 7, 7, 7, 7, 7
  };
  const uint16_t boundaryPitch[CAL_SAVE_SAMPLE_COUNT] = {
    1016, 1016, 1016, 1016, 1016, 1016, 1016, 1016, 1016
  };
  expect(calibrationSettingsSaveGesture(boundaryVolume, boundaryPitch), 32);

  const uint16_t volumeOutside[CAL_SAVE_SAMPLE_COUNT] = {
    8, 8, 8, 8, 8, 0, 1, 2, 3
  };
  expect(!calibrationSettingsSaveGesture(volumeOutside, measuredPitch), 2);

  const uint16_t pitchOutside[CAL_SAVE_SAMPLE_COUNT] = {
    1015, 1015, 1015, 1015, 1015, 1016, 1017, 1018, 1019
  };
  expect(!calibrationSettingsSaveGesture(measuredVolume, pitchOutside), 3);

  const uint16_t noisyVolume[CAL_SAVE_SAMPLE_COUNT] = {
    0, 1, 2, 3, 4, 1023, 1023, 1023, 1023
  };
  const uint16_t noisyPitch[CAL_SAVE_SAMPLE_COUNT] = {
    1023, 1022, 1021, 1020, 1019, 0, 0, 0, 0
  };
  expect(calibrationSettingsSaveGesture(noisyVolume, noisyPitch), 4);
  expect(calibrationMedianNine(measuredVolume) == 1, 5);
  expect(calibrationMedianNine(measuredPitch) == 1020, 6);

  const uint16_t center[CAL_SAVE_SAMPLE_COUNT] = {
    512, 512, 512, 512, 512, 512, 512, 512, 512
  };
  const uint16_t low[CAL_SAVE_SAMPLE_COUNT] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0
  };
  const uint16_t high[CAL_SAVE_SAMPLE_COUNT] = {
    1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023
  };
  expect(!calibrationSettingsSaveGesture(center, center), 33);
  expect(!calibrationSettingsSaveGesture(high, low), 34);
  expect(!calibrationSettingsSaveGesture(low, low), 35);
  expect(!calibrationSettingsSaveGesture(high, high), 36);
}

static void testSolverValidation()
{
  uint16_t result = 0x5555;
  BoundedCalibrationSolver invalidTarget(0, 2);
  expect(invalidTarget.begin(100, 900, result) == CAL_SOLVE_INVALID_MEASUREMENT, 7);
  expect(result == 0x5555, 8);

  BoundedCalibrationSolver invalidEndpoint(500, 2);
  expect(invalidEndpoint.begin(0, 900, result) == CAL_SOLVE_INVALID_MEASUREMENT, 9);

  BoundedCalibrationSolver zeroSlope(500, 2);
  expect(zeroSlope.begin(400, 400, result) == CAL_SOLVE_ZERO_SLOPE, 10);

  BoundedCalibrationSolver unbracketed(500, 2);
  expect(unbracketed.begin(100, 200, result) == CAL_SOLVE_UNBRACKETED, 11);

  BoundedCalibrationSolver lowSuccess(500, 2);
  expect(lowSuccess.begin(499, 900, result) == CAL_SOLVE_SUCCESS, 12);
  expect(result == CALIBRATION_DAC_MIN, 13);

  BoundedCalibrationSolver highSuccess(500, 2);
  expect(highSuccess.begin(100, 501, result) == CAL_SOLVE_SUCCESS, 14);
  expect(result == CALIBRATION_DAC_MAX, 15);

  expect(calibrationMeasurementIsValid(CALIBRATION_MEASUREMENT_MAX), 16);
  expect(!calibrationMeasurementIsValid(CALIBRATION_MEASUREMENT_MAX + 1UL), 17);
  expect(calibrationAbsoluteError(INT32_MIN) == 2147483648UL, 18);
}

static void testSolverProgress()
{
  uint16_t result = 0;
  BoundedCalibrationSolver direct(500, 0);
  expect(direct.begin(100, 900, result) == CAL_SOLVE_NEEDS_MEASUREMENT, 19);
  expect(direct.candidate() == 2047, 20);
  expect(direct.observe(500, result) == CAL_SOLVE_SUCCESS, 21);
  expect(result == 2047, 22);

  BoundedCalibrationSolver descending(500, 0);
  expect(descending.begin(900, 100, result) == CAL_SOLVE_NEEDS_MEASUREMENT, 23);
  expect(descending.observe(500, result) == CAL_SOLVE_SUCCESS, 24);

  BoundedCalibrationSolver nonMonotonic(500, 2);
  expect(nonMonotonic.begin(100, 900, result) == CAL_SOLVE_NEEDS_MEASUREMENT, 25);
  expect(nonMonotonic.observe(50, result) == CAL_SOLVE_NON_MONOTONIC, 26);

  BoundedCalibrationSolver invalidObservation(500, 2);
  expect(invalidObservation.begin(100, 900, result) == CAL_SOLVE_NEEDS_MEASUREMENT, 27);
  expect(invalidObservation.observe(0, result) == CAL_SOLVE_INVALID_MEASUREMENT, 28);

  BoundedCalibrationSolver iterative(500, 0);
  CalibrationSolveStatus status = iterative.begin(100, 900, result);
  uint8_t observations = 0;
  bool candidatesInRange = true;
  while (status == CAL_SOLVE_NEEDS_MEASUREMENT && observations < 20)
  {
    const uint16_t candidate = iterative.candidate();
    candidatesInRange = candidatesInRange && candidate <= CALIBRATION_DAC_MAX;
    const uint32_t measurement = candidate < 2500 ? 499 : 501;
    status = iterative.observe(measurement, result);
    ++observations;
  }
  expect(candidatesInRange, 29);
  expect(status == CAL_SOLVE_EXHAUSTED, 30);
  expect(observations <= CALIBRATION_MAX_ITERATIONS, 31);
}

void setup()
{
  Serial.begin(115200);
  testSaveGesture();
  testSolverValidation();
  testSolverProgress();

  if (failure == 0)
  {
    Serial.print(F("PASS "));
    Serial.println(checks);
  }
  else
  {
    Serial.print(F("FAIL "));
    Serial.println(failure);
  }
}

void loop()
{
}

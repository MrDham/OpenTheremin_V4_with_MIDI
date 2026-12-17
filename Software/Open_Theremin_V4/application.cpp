#include "Arduino.h"

#include "application.h"

#include "hw.h"
#include "SPImcpDAC.h"
#include "ihandlers.h"
#include "timer.h"
#include "EEPROM.h"
#include "calibration_logic.h"
#include "calibration_store.h"
#include <stddef.h>

// Accelerate calibration.
// In some electromagnetic variable environment (e.g. a very noodling eurorack) you might be calibrating often and maybe want it done fast.
// Uncommenting the following line will have following consequences:
//    Accelerate each calibration step 10 times for pitch and 5 times for volume. 
//    Extend tolerance on volume calibration. 
//#define _FAST_CALL

// Reduce output impedance of gate. 
//Uncomment only if you have put a minimum 1K resistor between output of the Atmega328p and the jack connector 
//#define _GATE_UNPULLED


const AppMode AppModeValues[] = {MUTE, NORMAL};
const int16_t PitchCalibrationTolerance = 15;
#ifndef _FAST_CALL
const int16_t VolumeCalibrationTolerance = 21;
#endif 
#ifdef _FAST_CALL
const int16_t VolumeCalibrationTolerance = 100;
#endif 
const int16_t PitchFreqOffset = 700;
const int16_t VolumeFreqOffset = 700;
const int8_t HYST_VAL = 140;

static const int LEGACY_SETTINGS_FIRST = 12;
static const int LEGACY_SETTINGS_LAST = 31;
static const int SETTINGS_SLOT_A = 32;
static const int SETTINGS_SLOT_B = 64;
static const uint32_t SETTINGS_MAGIC = 0x324D544FUL; // EEPROM bytes: "OTM2"
static const uint8_t SETTINGS_VERSION = 2;

struct __attribute__((packed)) SettingsPayload
{
  uint8_t registerValue;
  uint8_t wavetable;
  uint8_t midiChannel;
  uint8_t bendRange;
  uint8_t trigger;
  uint8_t aftertouch;
  uint8_t legato;
  uint8_t pitchBend;
  uint8_t loopCc;
  uint8_t rodCc;
  uint8_t rodCcLow;
  uint32_t rodScale;
};

struct __attribute__((packed)) SettingsRecord
{
  uint32_t magic;
  uint8_t version;
  uint8_t payloadSize;
  uint16_t sequence;
  SettingsPayload payload;
  uint16_t crc;
};

static_assert(sizeof(SettingsPayload) == 15, "Unexpected settings payload layout");
static_assert(sizeof(SettingsRecord) == 25, "Unexpected settings record layout");

static int32_t pitchCalibrationBase = 0;
static int16_t pitchDAC = 0;
static int16_t volumeDAC = 0;

enum CalibrationUiState : uint8_t
{
  CAL_UI_NORMAL = 0,
  CAL_UI_RECALIBRATION_REQUIRED,
  CAL_UI_CALIBRATION_FAILED,
  CAL_UI_SETTINGS_SAVE_FAILED
};
static CalibrationUiState calibrationUiState = CAL_UI_NORMAL;
static const uint16_t CALIBRATION_HOLD_MS = 2080;
static bool calibrationButtonTimerActive = false;

// Timer2 is otherwise unused by the firmware. Long foreground waits use it as
// a /1024 polled deadline so no Arduino Timer0 overflow or Timer2 ISR can
// preempt the 31.25 kHz sample interrupt. Every user saves and restores the
// complete Timer2 run configuration; callers deliberately do not nest.
struct PolledTimer2State
{
  uint8_t savedControlA;
  uint8_t savedControlB;
  uint8_t savedCounter;
  uint8_t savedInterruptMask;
  uint16_t overflows;
  uint16_t deadlineTicks;
  bool active;
};
static PolledTimer2State polledTimer2 = {};

static bool startPolledTimer2Deadline(uint16_t milliseconds)
{
  if (polledTimer2.active) return false;

  const uint32_t ticks =
      ((uint32_t)milliseconds * (F_CPU / 1024UL) + 999UL) / 1000UL;
  polledTimer2.deadlineTicks = ticks > UINT16_MAX
      ? UINT16_MAX : static_cast<uint16_t>(ticks);
  polledTimer2.overflows = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    polledTimer2.savedControlA = TCCR2A;
    polledTimer2.savedControlB = TCCR2B;
    polledTimer2.savedCounter = TCNT2;
    polledTimer2.savedInterruptMask = TIMSK2;

    TCCR2B = 0;
    TIMSK2 = 0;
    TCCR2A = 0;
    TCNT2 = 0;
    TIFR2 = _BV(TOV2);
    TCCR2B = _BV(CS22) | _BV(CS21) | _BV(CS20); // CPU clock /1024.
  }
  polledTimer2.active = true;
  return true;
}

static bool polledTimer2DeadlineExpired()
{
  if (!polledTimer2.active) return true;

  uint16_t overflows;
  uint8_t counter;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    counter = TCNT2;
    if (TIFR2 & _BV(TOV2))
    {
      TIFR2 = _BV(TOV2);
      if (polledTimer2.overflows != UINT16_MAX)
        ++polledTimer2.overflows;
      // Re-read after accounting for the wrap so the two parts are coherent.
      counter = TCNT2;
    }
    overflows = polledTimer2.overflows;
  }
  const uint32_t elapsed = (uint32_t)overflows * 256UL + counter;
  return elapsed >= polledTimer2.deadlineTicks;
}

static void stopPolledTimer2Deadline()
{
  if (!polledTimer2.active) return;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR2B = 0;
    TIMSK2 = 0;
    TIFR2 = _BV(TOV2);
    TCNT2 = polledTimer2.savedCounter;
    TCCR2A = polledTimer2.savedControlA;
    TCCR2B = polledTimer2.savedControlB;
    TIMSK2 = polledTimer2.savedInterruptMask;
  }
  polledTimer2.active = false;
}

static void startTimer1Measurement(uint8_t clockSelect)
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR1B = 0;
    TCNT1 = 0;
    timer_overflow_counter = 0;
    TIFR1 = _BV(TOV1);
    TCCR1B = clockSelect;
  }
}

static void abortTimer1Measurement()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR1B = 0;
    TIFR1 = _BV(TOV1);
  }
}

static uint32_t stopAndReadTimer1Measurement()
{
  uint16_t counter;
  uint16_t overflows;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR1B = 0;
    counter = TCNT1;
    overflows = timer_overflow_counter;
    // An overflow which occurred after the last ISR but before the atomic stop
    // is represented only by its pending flag.
    if ((TIFR1 & _BV(TOV1)) && overflows != UINT16_MAX)
      ++overflows;
    TIFR1 = _BV(TOV1);
  }
  return counter + 65536UL * overflows;
}

static int32_t volCalibrationBase = 0;

static uint8_t new_midi_note =0;
static uint8_t old_midi_note =0;

static uint8_t new_midi_loop_cc_val =0;
static uint8_t old_midi_loop_cc_val = 0;
// Keep the last transmitted CC7 separate from the raw velocity reference.
static uint8_t sent_volume_cc = 0;
static uint8_t pending_volume_cc = 0;
static uint8_t pending_volume_visits = 0;
static uint8_t midi_velocity = 0;

static uint8_t loop_hand_pos = 0; 

static uint8_t new_midi_aftertouch_val = 0;
static uint8_t old_midi_aftertouch_val = 0;

static uint16_t new_midi_rod_cc_val =0;
static uint16_t old_midi_rod_cc_val =0;

static uint16_t new_midi_bend =0;
static uint16_t old_midi_bend = 0;
static uint8_t midi_bend_low; 
static uint8_t midi_bend_high;

static uint16_t log_freq = 0; 
static uint32_t long_log_note = 0;
static uint32_t midi_key_follow = 2048; 
      
// Configuration parameters
static uint8_t registerValue = 2;
  // wavetable selector is defined and initialized in ihandlers.cpp
static uint8_t midi_channel = 1;
static uint8_t old_midi_channel = 1;
static uint8_t midi_bend_range = 48;
// Factory MIDI settings apply only if neither EEPROM slot is valid.
static uint8_t loop_midi_cc = 7;
#if OT_CONTROLLER_PROFILE
static uint8_t midi_volume_trigger = 127;
static uint8_t flag_aftertouch_on = 0;
static uint8_t flag_legato_on = 0;
static uint8_t flag_pitch_bend_on = 0;
static uint8_t rod_midi_cc = 18;
#else
static uint8_t midi_volume_trigger = 0;
static uint8_t flag_aftertouch_on = 1;
static uint8_t flag_legato_on = 1;
static uint8_t flag_pitch_bend_on = 1;
static uint8_t rod_midi_cc = 255;
#endif
static uint8_t rod_midi_cc_lo = 255; 
static uint32_t rod_cc_scale = 128;

// Controller values are cached to avoid flooding the UART. Configuration
// changes need one explicit snapshot even when the player's hands are still.
static bool refresh_midi_loop_cc = true;
static bool refresh_midi_rod_cc = true;
static bool refresh_midi_aftertouch = true;
static uint8_t midi_controller_cursor = 0;
static bool reserve_midi_rod_pair = false;

static inline void requestMidiControllerRefresh()
{
  refresh_midi_loop_cc = true;
  refresh_midi_rod_cc = true;
  refresh_midi_aftertouch = true;
}

// tweakable paramameters
#define VELOCITY_SENS  11 // How easy it is to reach highest velocity (127). Something betwen 5 and 12.
//#define PLAYER_ACCURACY  0.2 // between 0 (very accurate players) and 0.5 (not accurate at all)
#define PLAYER_ACCURACY  819 // between 0 (very accurate players) and 2048 (not accurate at all)

static uint16_t data_pot_value = 0; 
static uint16_t old_data_pot_value = 0; 

static uint16_t param_pot_value = 0; 
static uint16_t old_param_pot_value = 0; 

static bool midiBendRangeIsValid(uint8_t value)
{
  switch (value)
  {
    case 1:
    case 2:
    case 4:
    case 5:
    case 7:
    case 12:
    case 24:
    case 48:
      return true;
    default:
      return false;
  }
}

static bool midiCcIsValid(uint8_t value)
{
  return value < 128 || value == 255;
}

static bool midiCcPairIsValid(uint8_t high, uint8_t low)
{
  if (!midiCcIsValid(high) || !midiCcIsValid(low)) return false;
  if (high == 255) return low == 255;
  return low == 255 || (high < 32 && low == high + 32);
}

static uint16_t settingsCrc16(const uint8_t *data, size_t length)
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

static uint16_t settingsRecordCrc(const SettingsRecord &record)
{
  const size_t first = offsetof(SettingsRecord, version);
  const size_t last = offsetof(SettingsRecord, crc);
  return settingsCrc16(reinterpret_cast<const uint8_t *>(&record) + first, last - first);
}

static bool settingsPayloadIsValid(const SettingsPayload &settings)
{
  return settings.registerValue >= 1 && settings.registerValue <= 3
      && settings.wavetable < 8
      && settings.midiChannel < 16
      && midiBendRangeIsValid(settings.bendRange)
      && settings.trigger < 128
      && settings.aftertouch <= 1
      && settings.legato <= 1
      && settings.pitchBend <= 1
      && midiCcIsValid(settings.loopCc)
      && midiCcPairIsValid(settings.rodCc, settings.rodCcLow)
      && settings.rodScale >= 1 && settings.rodScale <= 128;
}

static bool readSettingsRecord(int address, SettingsRecord &record)
{
  EEPROM.get(address, record);
  return record.magic == SETTINGS_MAGIC
      && record.version == SETTINGS_VERSION
      && record.payloadSize == sizeof(SettingsPayload)
      && record.crc == settingsRecordCrc(record)
      && settingsPayloadIsValid(record.payload);
}

static bool settingsSequenceIsNewer(uint16_t first, uint16_t second)
{
  return (int16_t)(first - second) > 0;
}

static void eraseLegacySettings()
{
  for (int address = LEGACY_SETTINGS_FIRST; address <= LEGACY_SETTINGS_LAST; ++address)
  {
    EEPROM.update(address, 0xFF);
  }
}

static void applySettings(const SettingsPayload &settings)
{
  registerValue = settings.registerValue;
  vWavetableSelector = settings.wavetable;
  midi_channel = settings.midiChannel;
  old_midi_channel = midi_channel;
  midi_bend_range = settings.bendRange;
  midi_volume_trigger = settings.trigger;
  flag_aftertouch_on = settings.aftertouch;
  flag_legato_on = settings.legato;
  flag_pitch_bend_on = settings.pitchBend;
  loop_midi_cc = settings.loopCc;
  rod_midi_cc = settings.rodCc;
  rod_midi_cc_lo = settings.rodCcLow;
  rod_cc_scale = settings.rodScale;
}

static void midiUartBegin()
{
  UCSR0B = 0;
#if OT_MIDI_BAUD == 57600UL
  // Match Arduino HardwareSerial's 16 MHz compatibility exception.
  const uint16_t baudSetting = (F_CPU / 8 / OT_MIDI_BAUD - 1) / 2;
  UCSR0A = 0;
#else
  const uint16_t baudSetting = (F_CPU / 4 / OT_MIDI_BAUD - 1) / 2;
  UCSR0A = _BV(U2X0);
#endif
  UBRR0H = baudSetting >> 8;
  UBRR0L = baudSetting;
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00); // 8 data bits, no parity, 1 stop bit
  UCSR0B = _BV(TXEN0);                // Transmit only, with no UART ISR
}

static inline void midiUartWrite(uint8_t value)
{
  while (!(UCSR0A & _BV(UDRE0))) {}
  UDR0 = value;
}

Application::Application()
  : _state(PLAYING),
    _mode(NORMAL) {};

void Application::setup()
{


  HW_LED1_ON;
  HW_LED2_OFF;

  pinMode(Application::BUTTON_PIN, INPUT_PULLUP);
  pinMode(Application::LED_PIN_1, OUTPUT);
  pinMode(Application::LED_PIN_2, OUTPUT);

  digitalWrite(Application::LED_PIN_1, HIGH); // turn the LED off by making the voltage LOW

  SPImcpDACinit();
#if OT_MUTE_AUDIO
  SPImcpDACmute();
#endif

  CalibrationStore::Payload storedCalibration;
  const CalibrationStore::LoadResult calibrationLoad =
      CalibrationStore::load(storedCalibration);
  if (calibrationLoad == CalibrationStore::LOAD_NONE)
  {
    // Do not manufacture an apparently valid EEPROM record from corrupt or
    // erased bytes. These conservative in-RAM values keep the unit operable
    // until the user performs a successful calibration.
    storedCalibration.pitchDac = 2048;
    storedCalibration.volumeDac = 2048;
    storedCalibration.pitchPeriod = 22857;
    storedCalibration.volumePeriod = 22857;
    calibrationUiState = CAL_UI_RECALIBRATION_REQUIRED;
  }

  pitchDAC = storedCalibration.pitchDac;
  volumeDAC = storedCalibration.volumeDac;
  pitchCalibrationBase = storedCalibration.pitchPeriod;
  volCalibrationBase = storedCalibration.volumePeriod;

  SPImcpDAC2Asend(pitchDAC);
  SPImcpDAC2Bsend(volumeDAC);

  initialiseTimer();
  initialiseInterrupts();

  init_parameters();
  midi_setup();

  if (calibrationUiState == CAL_UI_RECALIBRATION_REQUIRED)
  {
    // Both LEDs at startup mean EEPROM calibration was unusable. Playing uses
    // safe defaults; a successful long-press calibration clears the warning.
    HW_LED1_ON;
    HW_LED2_ON;
  }
}

void Application::initialiseTimer()
{
  ihInitialiseTimer();
}

void Application::initialiseInterrupts()
{
  ihInitialiseInterrupts();
}

void Application::InitialisePitchMeasurement()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    ihInitialisePitchMeasurement();
    TCCR1B = 0;
    TIFR1 = _BV(TOV1);
  }
}

void Application::InitialiseVolumeMeasurement()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    ihInitialiseVolumeMeasurement();
    // Start both counters together inside GetVolumeMeasurement.
    TCCR0B = 0;
    TCCR1B = 0;
    TCNT0 = 0;
    timer_overflow_counter = 0;
    TIFR0 = _BV(OCF0A) | _BV(TOV0);
    TIFR1 = _BV(TOV1);
  }
}

bool Application::GetQMeasurement(uint32_t &measurement)
{
  if (!startPolledTimer2Deadline(2000)) return false;
  abortTimer1Measurement();

  while (!(PIND & (1 << PORTD3)))
  {
    if (polledTimer2DeadlineExpired())
    {
      abortTimer1Measurement();
      stopPolledTimer2Deadline();
      return false;
    }
  }
  while ((PIND & (1 << PORTD3)))
  {
    if (polledTimer2DeadlineExpired())
    {
      abortTimer1Measurement();
      stopPolledTimer2Deadline();
      return false;
    }
  }

  startTimer1Measurement(_BV(CS10));
  for (uint16_t edge = 0; edge < 31250; ++edge)
  {
    while (!(PIND & (1 << PORTD3)))
    {
      if (polledTimer2DeadlineExpired())
      {
        abortTimer1Measurement();
        stopPolledTimer2Deadline();
        return false;
      }
    }
    while ((PIND & (1 << PORTD3)))
    {
      if (polledTimer2DeadlineExpired())
      {
        abortTimer1Measurement();
        stopPolledTimer2Deadline();
        return false;
      }
    }
  }

  measurement = stopAndReadTimer1Measurement();
  stopPolledTimer2Deadline();
  // The nominal result is 16,000,000 CPU clocks for one second. Reject a
  // missing, doubled, or grossly unstable sample clock before deriving target
  // oscillator frequencies from it.
  return measurement >= 8000000UL && measurement <= 24000000UL;
}

unsigned long Application::GetPitchMeasurement()
{
#ifndef _FAST_CALL
  const uint16_t measurementMs = 1000;
#endif 
#ifdef _FAST_CALL
  const uint16_t measurementMs = 100;
#endif 

  if (!startPolledTimer2Deadline(measurementMs)) return 0;
  startTimer1Measurement(_BV(CS12) | _BV(CS11) | _BV(CS10));
  while (!polledTimer2DeadlineExpired()) {}
  const uint32_t frequency = stopAndReadTimer1Measurement();
  stopPolledTimer2Deadline();

#ifndef _FAST_CALL
  return frequency;
#endif 
#ifdef _FAST_CALL
  return (10 * frequency);
#endif 
}

unsigned long Application::GetVolumeMeasurement()
{
  uint8_t counter;
  uint16_t overflows;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR0B = 0;
    TCCR1B = 0;
    TCNT0 = 0;
#ifndef _FAST_CALL
    TCNT1 = 49911;
#endif 
#ifdef _FAST_CALL
    TCNT1 = 62411;
#endif 
    timer_overflow_counter = 0;
    TIFR0 = _BV(OCF0A) | _BV(TOV0);
    TIFR1 = _BV(TOV1);
    // Timer0 counts rising edges on T0; Timer1 provides the one-second gate.
    TCCR0B = _BV(CS02) | _BV(CS01) | _BV(CS00);
    TCCR1B = _BV(CS12) | _BV(CS10); // CPU clock /1024.
  }

  while (!(TIFR1 & _BV(TOV1))) {}

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    TCCR1B = 0;
    TCCR0B = 0;
    counter = TCNT0;
    overflows = timer_overflow_counter;
    // Compare at 255 raises OCF0A on the following timer edge, at the wrap.
    // Account for that wrap if the ISR has yet to run.
    if ((TIFR0 & _BV(OCF0A)) && overflows != UINT16_MAX)
      ++overflows;
    TIFR0 = _BV(OCF0A) | _BV(TOV0);
    TIFR1 = _BV(TOV1);
  }

  const uint32_t frequency = counter + (uint32_t)overflows * 256UL;

#ifndef _FAST_CALL
  return frequency;
#endif 
#ifdef _FAST_CALL
  return (5 * frequency);
#endif 
}

AppMode Application::nextMode()
{
  return _mode == NORMAL ? MUTE : AppModeValues[_mode + 1];
}

void Application::loop()
{
  int32_t pitch_v = 0, pitch_l = 0; // Last value of pitch  (for filtering)
  int32_t filteredVolumePeriod = 0;

  uint16_t volumePotValue = 0;
  uint16_t pitchPotValue = 0;

  int16_t tmpPitch;
  uint16_t capturedPeriod;

mloop: // Main loop avoiding the GCC "optimization"

  pitchPotValue = analogRead(PITCH_POT);
  volumePotValue = analogRead(VOLUME_POT);

  set_parameters ();
  
  if (_state == PLAYING && HW_BUTTON_PRESSED)
  {
    // The long-press deadline is independent from both the external sample
    // clock and Arduino's interrupt-driven Timer0 timebase.
    calibrationButtonTimerActive =
        startPolledTimer2Deadline(CALIBRATION_HOLD_MS);
    resetTimer();
    _state = CALIBRATING;
    _mode = nextMode();

    if (_mode == NORMAL)
    {
      HW_LED1_ON;
      HW_LED2_OFF;
      _midistate = MIDI_SILENT;
      requestMidiControllerRefresh();
    }
    else
    {
      HW_LED1_OFF;
      HW_LED2_ON;
#if !OT_MUTE_AUDIO
      // A lost loop input must not leave the last note sounding. Silence the
      // next generated sample before the foreground waits for MIDI TX space.
      setAudioVolume(0);
#endif
      // Mute is safety traffic, so do not defer it to the INT1-driven MIDI
      // scheduler. If the external sample clock has stopped, a queued panic
      // would otherwise never reach the receiver.
      midi_panic(midi_channel);
      _midistate = MIDI_MUTE;
    };
    // playModeSettingSound();
  }

  if (_state == CALIBRATING && HW_BUTTON_RELEASED)
  {
    if (calibrationButtonTimerActive)
    {
      stopPolledTimer2Deadline();
      calibrationButtonTimerActive = false;
    }
    _state = PLAYING;
  };

  if (_state == CALIBRATING
      && calibrationButtonTimerActive
      && polledTimer2DeadlineExpired())
  {
    // Calibration and prompt helpers reuse Timer2, so end the button deadline
    // before any of them can start. No polled deadline is ever nested.
    stopPolledTimer2Deadline();
    calibrationButtonTimerActive = false;
    uint16_t volumeSamples[CAL_SAVE_SAMPLE_COUNT];
    uint16_t pitchSamples[CAL_SAVE_SAMPLE_COUNT];
    for (uint8_t sample = 0; sample < CAL_SAVE_SAMPLE_COUNT; ++sample)
    {
      // Interleave the two upper controls so both medians represent the same
      // short interval. The lower menu row is deliberately never consulted.
      volumeSamples[sample] = analogRead(VOLUME_POT);
      pitchSamples[sample] = analogRead(PITCH_POT);
    }
    const bool settingsSaveRequested = calibrationSettingsSaveGesture(
        volumeSamples, pitchSamples);

    midi_panic(midi_channel);
    
    HW_LED1_ON;
    HW_LED2_ON;

    playStartupSound();

    const bool calibrationSaved = calibrate();
    if (calibrationSaved) playCalibratingCountdownSound();

    const bool settingsSaved = !settingsSaveRequested
        || (calibrationSaved && save_parameters());

    _mode = NORMAL;
    if (calibrationSaved && settingsSaved)
    {
      calibrationUiState = CAL_UI_NORMAL;
      if (settingsSaveRequested)
      {
        // Two short simultaneous flashes distinguish calibration+settings-save
        // from the steady calibration-only success indication.
        for (uint8_t flash = 0; flash < 2; ++flash)
        {
          HW_LED1_ON;
          HW_LED2_ON;
          delay_NOP(22158);
          HW_LED1_OFF;
          HW_LED2_OFF;
          delay_NOP(22158);
        }
      }
      HW_LED1_ON;
      HW_LED2_OFF;
    }
    else if (!calibrationSaved)
    {
      // Both off: tuning/capture/calibration-record failure.
      calibrationUiState = CAL_UI_CALIBRATION_FAILED;
      HW_LED1_OFF;
      HW_LED2_OFF;
    }
    else
    {
      // Red only: calibration committed but the requested settings record did
      // not verify. The previous settings record remains active.
      calibrationUiState = CAL_UI_SETTINGS_SAVE_FAILED;
      HW_LED1_OFF;
      HW_LED2_ON;
    }

    while (HW_BUTTON_PRESSED)
      ; // NOP
    _state = PLAYING;
    _midistate = MIDI_SILENT;
    requestMidiControllerRefresh();
  };



  if (takeCapture(pitch, pitchValueAvailable, capturedPeriod))
  { // If capture event

    pitch_v = capturedPeriod; // Averaging pitch values
    pitch_v = pitch_l + ((pitch_v - pitch_l) >> 2);
    pitch_l = pitch_v;

    //HW_LED2_ON;

    // set wave frequency for each mode
    switch (_mode)
    {
      case MUTE: /* NOTHING! */;
        break;
      case NORMAL: {
        const int32_t adjustedPitch = pitchCalibrationBase - pitch_v + 2048 - (pitchPotValue << 2);
        tmpPitch = constrain(adjustedPitch, 0L, 16383L);
        setWavetableSampleAdvance(tmpPitch >> registerValue);
        if (tmpPitch != pitch_p)
        { // output new pitch CV value only if pitch value changed (saves runtime resources)
          pitch_p = tmpPitch;
          log_freq = log2U16((uint16_t)tmpPitch);
#if CV_LOG
          // 819 DAC steps per octave. log_freq has twelve fractional bits.
          const int16_t nextPitchCV = log_freq >= 37104U
              ? (819UL * (log_freq - 37104U)) >> 12
              : 0;
#else
          const int16_t nextPitchCV = tmpPitch >> 2; // 819Hz/V for Korg & Yamaha
#endif
          ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            pitchCV = nextPitchCV;
            pitchCVAvailable = true;
          }
        }
        break;
      }
    };

    //  HW_LED2_OFF;

  }

  updateVolume(volumePotValue, filteredVolumePeriod);

  // The earliest update remains at tick 141 (4.512 ms). Count ticks during MIDI output
  // towards the next update, including time spent waiting for UART buffer space.
  const uint16_t elapsedMidiTicks = takeMidiTicksIfDue(OT_MIDI_SCHEDULER_TICKS);
  if (elapsedMidiTicks != 0)
  {
    midi_application(elapsedMidiTicks);
    // A serial burst can outlast a loop period. With CC7, consume a waiting
    // capture before the ADC scans. Other loop mappings keep their cadence.
    if (loop_midi_cc == 7) updateVolume(volumePotValue, filteredVolumePeriod);
  }

  goto mloop; // End of main loop
}

void Application::updateVolume(uint16_t volumePotValue, int32_t &filteredPeriod)
{
  uint16_t capturedPeriod;
  int32_t vol_v;
  uint16_t tmpVolume;
  if (takeCapture(vol, volumeValueAvailable, capturedPeriod))
  { // Repeated periods still advance the filter and apply knob or mute changes.
    vol_v = max(capturedPeriod, 5000U); // Averaging volume values
    vol_v = filteredPeriod + ((vol_v - filteredPeriod) >> 2);
    filteredPeriod = vol_v;

    switch (_mode)
    {
      case MUTE:
        vol_v = 0;
        break;
      case NORMAL:
        vol_v = MAX_VOLUME - (volCalibrationBase - vol_v) / 2 + (volumePotValue << 2) - 1024;
        break;
    };

    // Limit and set volume value
    vol_v = min(vol_v, 4095);
    vol_v = max(vol_v, 0);
    loop_hand_pos  = vol_v >> 4;

    // Most synthesizers "exponentiate" the volume CV themselves, thus send the "raw" volume for CV:
    if (vol_v != vol_p) {
      vol_p = vol_v;
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        volCV = static_cast<uint16_t>(vol_v);
        volumeCVAvailable = true;
      }
    }

    // Give vScaledVolume a pseudo-exponential characteristic:
    setAudioVolume(loop_hand_pos);

    tmpVolume = loop_hand_pos >> 1;

    if (!gate_p && (tmpVolume >= GATE_ON))
    {
      gate_p = true;
#ifndef _GATE_UNPULLED
      // pull the gate up to sense, first (to prevent short-circuiting the IO pin:
      GATE_PULLUP;
      if (GATE_SENSE)
      { // if it goes up, drive the gate full high:
        GATE_DRIVE_HIGH;
      }
#endif
#ifdef _GATE_UNPULLED
      GATE_UNPULLED_HIGH;
#endif
    }
    else if (gate_p && (tmpVolume <= GATE_OFF))
    {
      gate_p = false;
#ifndef _GATE_UNPULLED
      // drive the gate low:
      GATE_DRIVE_LOW;
#endif
#ifdef _GATE_UNPULLED
      GATE_UNPULLED_LOW;
#endif

    }

  }
}

bool Application::captureCalibrationBases(
    uint32_t &pitchPeriod,
    uint32_t &volumePeriod)
{
  // Timer1 has just switched from the volume measurement gate to the play
  // timebase. Allow several beat cycles for the ISRs to replace old capture
  // timestamps before accepting a published period.
  delayWithPolledTimer(10);
  if (!startPolledTimer2Deadline(50)) return false;
  uint16_t pitchSample = 0;
  uint16_t volumeSample = 0;
  bool havePitch = false;
  bool haveVolume = false;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    pitchValueAvailable = false;
    volumeValueAvailable = false;
  }

  while (!(havePitch && haveVolume) && !polledTimer2DeadlineExpired())
  {
    if (!havePitch)
      havePitch = takeCapture(pitch, pitchValueAvailable, pitchSample);
    if (!haveVolume)
      haveVolume = takeCapture(vol, volumeValueAvailable, volumeSample);
  }
  stopPolledTimer2Deadline();

  if (!(havePitch && haveVolume)) return false;
  pitchPeriod = pitchSample;
  volumePeriod = volumeSample;
  return true;
}

bool Application::calibrate()
{
  const CalibrationStore::Payload previous = {
      static_cast<uint16_t>(pitchDAC),
      static_cast<uint16_t>(volumeDAC),
      static_cast<uint32_t>(pitchCalibrationBase),
      static_cast<uint32_t>(volCalibrationBase)
  };
  CalibrationStore::Payload candidate = previous;
  uint32_t qTicks = 0;

  HW_LED1_ON;
  HW_LED2_ON;
  InitialisePitchMeasurement();
  interrupts();
  SPImcpDACinit();
#if !OT_MUTE_AUDIO
  // INT1 is stopped. The last prompt sample may still be latched on U6.
  SPImcpDACmute();
#endif

  bool success = GetQMeasurement(qTicks)
      && calibrate_pitch(qTicks, candidate.pitchDac)
      && calibrate_volume(qTicks, candidate.volumeDac);

  // Always restore the play timers and external capture interrupts, even when
  // a tuning stage failed.
  initialiseTimer();
  initialiseInterrupts();

  if (success)
  {
    success = captureCalibrationBases(
        candidate.pitchPeriod, candidate.volumePeriod)
        && CalibrationStore::payloadIsValid(candidate)
        && CalibrationStore::save(candidate);
  }

  if (success)
  {
    pitchDAC = candidate.pitchDac;
    volumeDAC = candidate.volumeDac;
    pitchCalibrationBase = candidate.pitchPeriod;
    volCalibrationBase = candidate.volumePeriod;
  }
  else
  {
    // A failed measurement, solver, capture, or EEPROM verification never
    // leaks a partial calibration into either runtime state or persistent data.
    pitchDAC = previous.pitchDac;
    volumeDAC = previous.volumeDac;
    pitchCalibrationBase = previous.pitchPeriod;
    volCalibrationBase = previous.volumePeriod;
  }

  // Capture required INT1 above. Keep it out of the shared SPI bus just
  // for the two tuning words, on both commit and rollback. Timer1 input
  // capture and the volume edge interrupt can continue during these writes.
  disableInt1();
  SPImcpDAC2Asend(pitchDAC);
  SPImcpDAC2Bsend(volumeDAC);
  enableInt1();
  return success;
}

bool Application::calibrate_pitch(uint32_t qTicks, uint16_t &candidateDac)
{
  const float scaledTarget = (16000000.0f / qTicks) * 500000.0f;
  if (scaledTarget <= PitchFreqOffset) return false;
  const uint32_t target = static_cast<uint32_t>(scaledTarget) - PitchFreqOffset;

  // Hold the volume oscillator away from its rail while tuning pitch.
  SPImcpDAC2Bsend(1600);
  SPImcpDAC2Asend(CALIBRATION_DAC_MIN);
  delayWithPolledTimer(100);
  const uint32_t lowMeasurement = GetPitchMeasurement();
  SPImcpDAC2Asend(CALIBRATION_DAC_MAX);
  delayWithPolledTimer(100);
  const uint32_t highMeasurement = GetPitchMeasurement();

  BoundedCalibrationSolver solver(target, PitchCalibrationTolerance);
  uint16_t result = 0;
  CalibrationSolveStatus status = solver.begin(
      lowMeasurement, highMeasurement, result);
  while (status == CAL_SOLVE_NEEDS_MEASUREMENT)
  {
    SPImcpDAC2Asend(solver.candidate());
    delayWithPolledTimer(100);
    status = solver.observe(GetPitchMeasurement(), result);
    HW_LED1_TOGGLE;
  }

  if (status != CAL_SOLVE_SUCCESS) return false;
  candidateDac = result;
  SPImcpDAC2Asend(candidateDac);
  return true;
}

bool Application::calibrate_volume(uint32_t qTicks, uint16_t &candidateDac)
{
  const float scaledTarget = (16000000.0f / qTicks) * 460800.0f;
  if (scaledTarget <= VolumeFreqOffset) return false;
  const uint32_t target = static_cast<uint32_t>(scaledTarget) - VolumeFreqOffset;

  InitialiseVolumeMeasurement();
  interrupts();
  SPImcpDAC2Bsend(CALIBRATION_DAC_MIN);
  delay_NOP(44316);
  const uint32_t lowMeasurement = GetVolumeMeasurement();
  SPImcpDAC2Bsend(CALIBRATION_DAC_MAX);
  delay_NOP(44316);
  const uint32_t highMeasurement = GetVolumeMeasurement();

  BoundedCalibrationSolver solver(target, VolumeCalibrationTolerance);
  uint16_t result = 0;
  CalibrationSolveStatus status = solver.begin(
      lowMeasurement, highMeasurement, result);
  while (status == CAL_SOLVE_NEEDS_MEASUREMENT)
  {
    SPImcpDAC2Bsend(solver.candidate());
    delay_NOP(44316);
    status = solver.observe(GetVolumeMeasurement(), result);
    HW_LED1_TOGGLE;
  }

  if (status != CAL_SOLVE_SUCCESS) return false;
  candidateDac = result;
  SPImcpDAC2Bsend(candidateDac);
  HW_LED1_ON;
  HW_LED2_OFF;
  return true;
}

// calculate log2 of an unsigned from 1 to 65535 into a 4.12 fixed point unsigned
// To avoid use of log (double) function
uint16_t Application::log2U16 (uint16_t lin_input)
{
  uint32_t long_lin; // To turn input into a 16.16 fixed point
  //unsigned long bit_pos;
  uint32_t log_output; // 4.12 fixed point log calculation

  int32_t long_x1;
  int32_t long_x2;
  int32_t long_x3;

  const int32_t POLY_A0 = 37;  
  const int32_t POLY_A1 = 46390; 
  const int32_t POLY_A2 = -18778; 
  const int32_t POLY_A3 = 5155; 


  if (lin_input != 0)
  {    
    long_lin = (uint32_t) (lin_input) << 16; 
    log_output = 0; 

    // Calculate integer part of log2 and reduce long_lin into 16.16 between 1 and 2
    if (long_lin >= 16777216) // 2^(8 + 16)
    {
      log_output += 8 << 12;
      long_lin = long_lin  >> 8;        
    }

    if (long_lin >= 1048576) // 2^(4 + 16)
    {
      log_output += 4 << 12;
      long_lin = long_lin  >> 4;        
    }

    if (long_lin >= 262144) // 2^(2 + 16)
    {
      log_output += 2 << 12;
      long_lin = long_lin  >> 2;        
    }

    if (long_lin >= 131072) // 2^(1 + 16)
    {
      log_output += 1 << 12;
      long_lin = long_lin  >> 1;        
    }
 
    // long_lin is between 1 and 2 now (16.16 fixed point)
    // Calculate 3rd degree polynomial approximation log(x)=Polynomial(x-1) in signed long s15.16 and reduce to unsigned 4.12 at the very end. 
    
    long_lin = long_lin >> 1; // reduce to 17.15 bit to support signed operations here after
       
    long_x1 = long_lin-(32768); //(x-1) we have the decimal part in s15 now
    long_x2 = (long_x1 * long_x1) >> 15 ; // (x-1)^2
    long_x3 = (long_x2 * long_x1) >> 15 ; // (x-1)^3

    log_output += ( (POLY_A0) 
                  + ((POLY_A1 * long_x1) >> 15) 
                  + ((POLY_A2 * long_x2) >> 15) 
                  + ((POLY_A3 * long_x3) >> 15)  ) >> 3;
  }
  else
  {
    log_output=0; 
  }
  
  return log_output; 
}




void Application::hzToAddVal(float hz)
{
  setWavetableSampleAdvance((uint16_t)(hz * HZ_ADDVAL_FACTOR));
}

void Application::playNote(float hz, uint16_t milliseconds = 500, uint8_t volume = 255)
{
#if OT_MUTE_AUDIO
  (void)hz;
  (void)milliseconds;
  (void)volume;
#else
  setAudioVolume(volume);
  hzToAddVal(hz);
  delayWithPolledTimer(milliseconds);
  setAudioVolume(0);
#endif
}

void Application::delayWithPolledTimer(uint16_t milliseconds)
{
  if (!startPolledTimer2Deadline(milliseconds)) return;
  while (!polledTimer2DeadlineExpired()) {}
  stopPolledTimer2Deadline();
}

void Application::playStartupSound()
{
  playNote(MIDDLE_C * 4, 150, 25);
  playNote(MIDDLE_C * 2, 150, 25);
  playNote(MIDDLE_C, 150, 25);
}

void Application::playCalibratingCountdownSound()
{
  playNote(MIDDLE_C * 2, 150, 25);
  playNote(MIDDLE_C * 2, 150, 25);
}

void Application::playModeSettingSound()
{
  for (int i = 0; i <= _mode; i++)
  {
    playNote(MIDDLE_C * 2, 200, 25);
    delayWithPolledTimer(100);
  }
}

void Application::delay_NOP(unsigned long time)
{
  volatile unsigned long i = 0;
  for (i = 0; i < time; i++)
  {
    __asm__ __volatile__("nop");
  }
}

void Application::midi_setup() 
{
  // MIDI is output-only. Polling the data register in the foreground lets the
  // 31.25 kHz audio interrupt preempt transmission without UART-ISR jitter.
  midiUartBegin();
      
  _midistate = MIDI_SILENT; 
}


void Application::midi_msg_send(uint8_t channel, uint8_t midi_cmd1, uint8_t midi_cmd2_val1, uint8_t midi_val2) 
{
  midiUartWrite((midi_cmd1 & 0xF0) | (channel & 0x0F));
  midiUartWrite(midi_cmd2_val1 & 0x7F);
  midiUartWrite(midi_val2 & 0x7F);
}

void Application::midi_pressure_send(uint8_t channel, uint8_t pressure)
{
#if OT_MIDI_THREE_BYTE_ONLY
  (void)channel;
  (void)pressure;
#else
  midiUartWrite(0xD0 | (channel & 0x0F));
  midiUartWrite(pressure & 0x7F);
#endif
}

bool Application::midi_try_msg_send(
    uint8_t &remaining,
    uint8_t channel,
    uint8_t command,
    uint8_t data1,
    uint8_t data2)
{
  if (remaining < 3) return false;
  midi_msg_send(channel, command, data1, data2);
  remaining -= 3;
  return true;
}

bool Application::midi_try_pressure_send(
    uint8_t &remaining,
    uint8_t channel,
    uint8_t pressure)
{
#if OT_MIDI_THREE_BYTE_ONLY
  (void)remaining;
  (void)channel;
  (void)pressure;
  return true;
#else
  if (remaining < 2) return false;
  midi_pressure_send(channel, pressure);
  remaining -= 2;
  return true;
#endif
}

bool Application::midi_try_rod_send(uint8_t &remaining)
{
  if (rod_midi_cc >= 128) return true;
  const uint8_t required = rod_midi_cc_lo < 128 ? 6 : 3;
  if (remaining < required) return false;
  midi_msg_send(midi_channel, 0xB0, rod_midi_cc,
      static_cast<uint8_t>(new_midi_rod_cc_val >> 7));
  if (rod_midi_cc_lo < 128)
  {
    midi_msg_send(midi_channel, 0xB0, rod_midi_cc_lo,
        static_cast<uint8_t>(new_midi_rod_cc_val & 0x7F));
  }
  remaining -= required;
  return true;
}

bool Application::midi_try_note_start(uint8_t &remaining)
{
  if (remaining < 6) return false;
  midi_msg_send(midi_channel, 0xE0, midi_bend_low, midi_bend_high);
  midi_msg_send(midi_channel, 0x90, new_midi_note, midi_velocity);
  remaining -= 6;
  old_midi_bend = new_midi_bend;
  old_midi_note = new_midi_note;
  _midistate = MIDI_PLAYING;
  return true;
}

bool Application::midi_try_legato(uint8_t &remaining)
{
  if (remaining < 9) return false;
  const uint8_t previousNote = old_midi_note;
  // Pre-position pitch, start the replacement, then release the old note. The
  // bundle is indivisible so a scheduler boundary cannot create a wrong note.
  midi_msg_send(midi_channel, 0xE0, midi_bend_low, midi_bend_high);
  midi_msg_send(midi_channel, 0x90, new_midi_note, midi_velocity);
  midi_msg_send(midi_channel, 0x90, previousNote, 0);
  remaining -= 9;
  old_midi_bend = new_midi_bend;
  old_midi_note = new_midi_note;
  return true;
}

void Application::midi_panic(uint8_t channel)
{
  midi_msg_send(channel, 0x90, old_midi_note, 0);
  midi_msg_send(channel, 0xB0, 0x7B, 0x00);
  midi_msg_send(channel, 0xB0, 0x78, 0x00);
  reserve_midi_rod_pair = false;
  restartMidiWindow();
}

// Only CC7 uses this margin. Keep the audio, gate, pressure, note trigger
// and velocity paths on the original hand position.
static uint8_t volumeControllerValue(uint8_t value, int16_t level, bool startingNote)
{
  // A bin is 32 mapped counts wide. A 14-count margin on each side
  // leaves the center of the next bin immediately reachable.
  const int16_t margin = 14;
  const int16_t distance = level - static_cast<int16_t>(sent_volume_cc) * 32;
  if (refresh_midi_loop_cc || startingNote || sent_volume_cc == 0
      || value == 0 || value == 127 || value == sent_volume_cc
      || distance < -margin || distance >= 32 + margin)
  {
    pending_volume_visits = 0;
    return value;
  }

  // A steady one-step reversal must eventually get through. Confirm it
  // on the third matching observation, retrying if the UART budget is full.
  if (value != pending_volume_cc) pending_volume_visits = 0;
  pending_volume_cc = value;
  if (pending_volume_visits >= 2) return value;
  ++pending_volume_visits;
  return sent_volume_cc;
}

void Application::midi_drain_continuous(
    uint8_t &remaining,
    uint8_t maximumSpend,
    bool allowPitchBend)
{
  uint8_t spent = 0;
  // With no rod CC, a loop CC, pressure and bend need at most eight bytes.
  // Send volume first only when every slot fits. Preserve rotation under load.
  const uint8_t start = loop_midi_cc == 7 && rod_midi_cc >= 128 && maximumSpend >= 8
      ? 0 : midi_controller_cursor;

  for (uint8_t offset = 0; offset < 4 && spent < maximumSpend; ++offset)
  {
    const uint8_t slot = (start + offset) & 0x03;
    const uint8_t allowance = min(remaining,
        static_cast<uint8_t>(maximumSpend - spent));
    uint8_t slotRemaining = allowance;
    bool sent = false;

    switch (slot)
    {
      case 0: // Loop antenna CC.
      {
        uint8_t value = new_midi_loop_cc_val;
        const bool volume = loop_midi_cc == 7;
        if (volume)
        {
          const bool startingNote = _midistate == MIDI_SILENT && value > midi_volume_trigger;
          value = volumeControllerValue(value, static_cast<int16_t>(vol_p), startingNote);
        }
        if (refresh_midi_loop_cc || value != (volume ? sent_volume_cc : old_midi_loop_cc_val))
        {
          sent = loop_midi_cc >= 128
              || midi_try_msg_send(slotRemaining, midi_channel, 0xB0,
                  loop_midi_cc, value);
          if (!sent) break;
          if (volume) sent_volume_cc = value;
          pending_volume_visits = 0;
          refresh_midi_loop_cc = false;
        }
        // Keep velocity and trigger independent of the CC7 margin.
        old_midi_loop_cc_val = new_midi_loop_cc_val;
        break;
      }

      case 1: // Channel Pressure.
        if (refresh_midi_aftertouch
            || new_midi_aftertouch_val != old_midi_aftertouch_val)
        {
          sent = flag_aftertouch_on == 0
              || midi_try_pressure_send(slotRemaining, midi_channel,
                  new_midi_aftertouch_val);
          if (sent)
          {
            old_midi_aftertouch_val = new_midi_aftertouch_val;
            refresh_midi_aftertouch = false;
          }
        }
        break;

      case 2: // Rod antenna CC, with a paired 14-bit message when selected.
      {
        const bool changed = rod_midi_cc_lo < 128
            ? new_midi_rod_cc_val != old_midi_rod_cc_val
            : (new_midi_rod_cc_val >> 7) != (old_midi_rod_cc_val >> 7);
        if (refresh_midi_rod_cc || changed)
        {
          sent = midi_try_rod_send(slotRemaining);
          if (sent)
          {
            old_midi_rod_cc_val = new_midi_rod_cc_val;
            refresh_midi_rod_cc = false;
          }
        }
        break;
      }

      case 3: // Continuous pitch bend is meaningful only for an active note.
        if (allowPitchBend && _midistate == MIDI_PLAYING
            && new_midi_bend != old_midi_bend)
        {
          sent = midi_try_msg_send(slotRemaining, midi_channel, 0xE0,
              midi_bend_low, midi_bend_high);
          if (sent) old_midi_bend = new_midi_bend;
        }
        break;
    }

    if (sent)
    {
      const uint8_t used = allowance - slotRemaining;
      remaining -= used;
      spent += used;
      midi_controller_cursor = (slot + 1) & 0x03;
    }
  }

  // Even when no slot fit, advance the first candidate so a large paired CC
  // cannot be starved indefinitely by smaller continuously changing messages.
  if (midi_controller_cursor == start)
  {
    midi_controller_cursor = (start + 1) & 0x03;
  }
}

// MIDI is drained through four typed latest-value slots. Intermediate
// controller samples may be coalesced, but every transmitted MIDI message and
// lifecycle bundle is complete and bounded by OT_MIDI_WINDOW_BYTES.
void Application::midi_application(uint16_t elapsedTicks)
{
  uint8_t remaining = OT_MIDI_WINDOW_BYTES;

  // Calculate loop antena cc value for midi 
  new_midi_loop_cc_val = loop_hand_pos >> 1; 
  new_midi_loop_cc_val = min (new_midi_loop_cc_val, 127);
  const int16_t delta_loop_cc_val = (int16_t)new_midi_loop_cc_val
      - (int16_t)old_midi_loop_cc_val;

  // Calculate aftertouch value for midi based on upper range of loop hand position
  if (loop_hand_pos > 128)
  {
    new_midi_aftertouch_val = loop_hand_pos - 128; 
  }
  else
  {
    new_midi_aftertouch_val = 0; 
  }

  // Calculate log freq 
  if (vPointerIncrement < 18)  // vPointerIncrement = tmpPitch >> registerValue
  {
    // Lowest note
    long_log_note = 0; 
  }
  else if (vPointerIncrement > 26315) // vPointerIncrement = tmpPitch >> registerValue
  {
    // Highest note
    long_log_note = 127UL << 12;
  }
  else 
  {
    // Find note in the playing range
    // 16795 = log2U16 (C0 [8.1758] * HZ_ADDVAL_FACTOR [2.09785])
    long_log_note = 12 * ((uint32_t)(log_freq - ((uint16_t) registerValue * 4096) - 16795)); // Precise note played in the logaritmic scale 
  }
  
  
  // Calculate rod antena cc value for midi 
  new_midi_rod_cc_val = (uint16_t) min((long_log_note * rod_cc_scale) >> 12, 16383); // 14 bit value 

  // State machine for MIDI
  switch (_midistate)
  {
  case MIDI_SILENT:
    // If player's hand moves away from volume antenna
    if (new_midi_loop_cc_val > midi_volume_trigger)
    {
      // Set key follow to the minimum in order to use closest note played as the center note 
      midi_key_follow = 2048;

      // Calculate note and associated pitch bend 
      calculate_note_bend ();

      // Use the same nonzero interval that triggered this update. On AVR the
      // velocity numerator can exceed the range of a 16-bit int.
      const int32_t velocityChange = (int32_t)VELOCITY_SENS * midi_volume_trigger * delta_loop_cc_val;
      const int32_t calculatedVelocity = ((127 - midi_volume_trigger) >> 1) + velocityChange / elapsedTicks;
      midi_velocity = (uint8_t)min(max(abs(calculatedVelocity), 1L), 127L);

      // Preserve the established channel-change contract: publish up to six
      // bytes of current controller state, then atomically pre-position pitch
      // and start the note with the six reserved bytes.
      // A paired rod update can consume all six pre-attack bytes. If the
      // receiver is silent or needs a refresh, publish CC7 before the note.
      // The paired update remains pending and the bend/note bundle stays intact.
      if (loop_midi_cc == 7 && (sent_volume_cc == 0 || refresh_midi_loop_cc))
        midi_controller_cursor = 0;
      midi_drain_continuous(remaining, remaining - 6);
      midi_try_note_start(remaining);
    }
    else midi_drain_continuous(remaining, remaining);
    break; 
  
  case MIDI_PLAYING:
    // If player's hand is far from volume antenna
    if (new_midi_loop_cc_val > midi_volume_trigger)
    {
      if ( flag_legato_on == 1)
      {
        // Set key follow so as next played note will be at limit of pitch bend range
        midi_key_follow = ((uint32_t) midi_bend_range * 4096) - PLAYER_ACCURACY;
      }
      else
      {
        // Set key follow to max so as no key follows
        midi_key_follow = 520192; // 127*2^12
      }

      // Calculate note and associated pitch bend 
      calculate_note_bend (); 

      bool noteTransitionDeferred = false;
      if (new_midi_note != old_midi_note)
      {
        const bool rodPairPending = rod_midi_cc_lo < 128
            && (refresh_midi_rod_cc
                || new_midi_rod_cc_val != old_midi_rod_cc_val);
        if (reserve_midi_rod_pair && rodPairPending)
        {
          // A perpetual stream of nine-byte legato bundles otherwise leaves
          // only three bytes and could starve the indivisible six-byte rod
          // pair. Give that pair one bounded reservation, coalescing the note
          // transition to the next visit.
          if (midi_try_rod_send(remaining))
          {
            old_midi_rod_cc_val = new_midi_rod_cc_val;
            refresh_midi_rod_cc = false;
            reserve_midi_rod_pair = false;
            noteTransitionDeferred = true;
          }
        }
        else
        {
          reserve_midi_rod_pair = false;
          if (midi_try_legato(remaining) && rod_midi_cc_lo < 128)
          {
            reserve_midi_rod_pair = true;
          }
        }
      }
      midi_drain_continuous(remaining, remaining, !noteTransitionDeferred);
    }
    else // Means that player's hand moves to the volume antenna
    {
      // Lifecycle traffic has priority over coalescible controller state.
      if (midi_try_msg_send(remaining, midi_channel, 0x90, old_midi_note, 0))
      {
        _midistate = MIDI_SILENT;
        reserve_midi_rod_pair = false;
      }
      midi_drain_continuous(remaining, remaining);
    }
    break;
    
  case MIDI_MUTE:
    //do nothing
    break;
    
  }
}

void Application::calculate_note_bend ()
{
  int32_t long_log_bend;
  int32_t long_norm_log_bend;
    
  long_log_bend = ((int32_t)long_log_note) - (((int32_t) old_midi_note) * 4096); // How far from last played midi chromatic note we are

  // If too much far from last midi chromatic note played (midi_key_follow depends on pitch bend range)
  if ((abs (long_log_bend) >= midi_key_follow) && (midi_key_follow != 520192))
  {
    new_midi_note = (uint8_t) ((long_log_note + 2048) >> 12);  // Select the new midi chromatic note - round to integer part by adding 1/2 before shifting
    long_log_bend = ((int32_t) long_log_note) - (((int32_t) new_midi_note) * 4096); // calculate bend to reach precise note played
  }
  else
  {
     new_midi_note = old_midi_note; // No change 
  }

  // If pitch bend activated 
  if (flag_pitch_bend_on == 1)
  {
    // use it to reach precise note played
    long_norm_log_bend = (long_log_bend / midi_bend_range);
    if (long_norm_log_bend > 4096)
    {
      long_norm_log_bend = 4096; 
    }
    else if (long_norm_log_bend < -4096)
    {
      long_norm_log_bend = -4096; 
    }
    new_midi_bend = 8192 + ((long_norm_log_bend * 8191) >> 12); // Calculate midi pitch bend
  }
  else
  {
    // Don't use pitch bend 
    new_midi_bend = 8192; 
  }
  

  // Prepare the 2 bites of picth bend midi message
  midi_bend_low = (int8_t) (new_midi_bend & 0x007F);
  midi_bend_high = (int8_t) ((new_midi_bend & 0x3F80)>> 7);
}


void Application::init_parameters ()
{
  // init data pot value to avoid 1st position to be taken into account

  param_pot_value = analogRead(REGISTER_SELECT_POT);
  old_param_pot_value = param_pot_value;

  data_pot_value = analogRead(WAVE_SELECT_POT);
  old_data_pot_value = data_pot_value;

  SettingsRecord first;
  SettingsRecord second;
  const bool firstValid = readSettingsRecord(SETTINGS_SLOT_A, first);
  const bool secondValid = readSettingsRecord(SETTINGS_SLOT_B, second);

  if (firstValid && secondValid)
  {
    applySettings(settingsSequenceIsNewer(first.sequence, second.sequence)
        ? first.payload : second.payload);
  }
  else if (firstValid)
  {
    applySettings(first.payload);
  }
  else if (secondValid)
  {
    applySettings(second.payload);
  }

  // Legacy V2 settings are deliberately not migrated. Erasing only bytes
  // 12..31 preserves the per-unit antenna calibration at bytes 0..11.
  eraseLegacySettings();
}

bool Application::save_parameters ()
{
  SettingsRecord first;
  SettingsRecord second;
  const bool firstValid = readSettingsRecord(SETTINGS_SLOT_A, first);
  const bool secondValid = readSettingsRecord(SETTINGS_SLOT_B, second);

  int targetAddress = SETTINGS_SLOT_A;
  uint16_t nextSequence = 1;
  if (firstValid && secondValid)
  {
    if (settingsSequenceIsNewer(first.sequence, second.sequence))
    {
      targetAddress = SETTINGS_SLOT_B;
      nextSequence = first.sequence + 1;
    }
    else
    {
      targetAddress = SETTINGS_SLOT_A;
      nextSequence = second.sequence + 1;
    }
  }
  else if (firstValid)
  {
    targetAddress = SETTINGS_SLOT_B;
    nextSequence = first.sequence + 1;
  }
  else if (secondValid)
  {
    targetAddress = SETTINGS_SLOT_A;
    nextSequence = second.sequence + 1;
  }

  SettingsRecord record = {};
  record.magic = SETTINGS_MAGIC;
  record.version = SETTINGS_VERSION;
  record.payloadSize = sizeof(SettingsPayload);
  record.sequence = nextSequence;
  record.payload.registerValue = registerValue;
  record.payload.wavetable = vWavetableSelector;
  record.payload.midiChannel = midi_channel;
  record.payload.bendRange = midi_bend_range;
  record.payload.trigger = midi_volume_trigger;
  record.payload.aftertouch = flag_aftertouch_on;
  record.payload.legato = flag_legato_on;
  record.payload.pitchBend = flag_pitch_bend_on;
  record.payload.loopCc = loop_midi_cc;
  record.payload.rodCc = rod_midi_cc;
  record.payload.rodCcLow = rod_midi_cc_lo;
  record.payload.rodScale = rod_cc_scale;
  record.crc = settingsRecordCrc(record);

  eraseLegacySettings();

  // Invalidate the destination before changing its body. The previous slot
  // remains valid until this record is completely committed.
  for (uint8_t offset = 0; offset < sizeof(record.magic); ++offset)
  {
    EEPROM.update(targetAddress + offset, 0xFF);
  }

  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&record);
  for (uint8_t offset = offsetof(SettingsRecord, version); offset < sizeof(SettingsRecord); ++offset)
  {
    EEPROM.update(targetAddress + offset, bytes[offset]);
  }

  // Write the magic bytes last. A partial commit cannot equal the full magic.
  for (uint8_t offset = 0; offset < sizeof(record.magic); ++offset)
  {
    EEPROM.update(targetAddress + offset, bytes[offset]);
  }

  SettingsRecord verification;
  bool verified = readSettingsRecord(targetAddress, verification);
  const uint8_t *verificationBytes = reinterpret_cast<const uint8_t *>(&verification);
  for (uint8_t offset = 0; verified && offset < sizeof(SettingsRecord); ++offset)
  {
    verified = verificationBytes[offset] == bytes[offset];
  }
  if (!verified)
  {
    for (uint8_t offset = 0; offset < sizeof(record.magic); ++offset)
    {
      EEPROM.update(targetAddress + offset, 0xFF);
    }
  }
  return verified;
}


void Application::set_parameters ()
{
  uint16_t data_steps;
  
  param_pot_value = analogRead(REGISTER_SELECT_POT);
  data_pot_value = analogRead(WAVE_SELECT_POT);

  // If parameter pot moved
  if (abs((int32_t)param_pot_value - (int32_t)old_param_pot_value) >= 32)
  {
    // Blink the LED relatively to pot position
    resetTimer();
    if (((param_pot_value >> 7) % 2) == 0)
    {
      HW_LED1_OFF;
      HW_LED2_OFF;
    }
    else
    {
      HW_LED1_ON;
      HW_LED2_ON;
    }

    // Memorize data pot value to monitor changes
    old_param_pot_value = param_pot_value;
  }
  
  // Else If data pot moved
  else if (abs((int32_t)data_pot_value - (int32_t)old_data_pot_value) >= 8)
  {
    const uint8_t previous_aftertouch = flag_aftertouch_on;
    const uint8_t previous_loop_midi_cc = loop_midi_cc;
    const uint8_t previous_rod_midi_cc = rod_midi_cc;
    const uint8_t previous_rod_midi_cc_lo = rod_midi_cc_lo;

    // Modify selected parameter
    // Use the last selector position which passed the 32-count movement
    // threshold. This keeps data-pot writes in one stable menu sector.
    switch (old_param_pot_value >> 7)
    {
    case 0:
      // Transpose
      switch (data_pot_value >> 8)
      {
      case 0:
        registerValue=3; // -1 Octave
        data_steps = 1;
        break; 
      case 1:
      case 2:
        registerValue=2; // Center
        data_steps = 2;
        break; 
      default:
        registerValue=1; // +1 Octave 
        data_steps = 3;
        break; 
      }
      break;
      
    case 1:
      // Waveform
      data_steps = data_pot_value >> 7;
      vWavetableSelector = data_steps;
      break;
      
    case 2:
      // Channel
      data_steps = data_pot_value >> 6;
      midi_channel = (uint8_t)(data_steps & 0x000F);
      if (old_midi_channel != midi_channel)
      {
        // Stop the old channel atomically before any new-channel snapshot.
        midi_panic(old_midi_channel);
        if (_midistate == MIDI_PLAYING)
        {
          _midistate = MIDI_SILENT;
        }
        old_midi_channel = midi_channel;
        requestMidiControllerRefresh();
      }
      break;
        
    case 3:
      // Note Lifecycle
      data_steps = data_pot_value >> 7;
      switch (data_steps)
      {
      case 0:
        flag_aftertouch_on = 0;
        flag_legato_on = 0;
        flag_pitch_bend_on = 0;
        break; 
      case 1:
        flag_aftertouch_on = 0;
        flag_legato_on = 0;
        flag_pitch_bend_on = 1;
        break; 
      case 2:
        flag_aftertouch_on = 0;
        flag_legato_on = 1;
        flag_pitch_bend_on = 0;
        break; 
      case 3:
        flag_aftertouch_on = 0;
        flag_legato_on = 1;
        flag_pitch_bend_on = 1;
        break;  
      case 4:
        flag_aftertouch_on = 1;
        flag_legato_on = 0;
        flag_pitch_bend_on = 0;
        break; 
      case 5:
        flag_aftertouch_on = 1;
        flag_legato_on = 0;
        flag_pitch_bend_on = 1;
        break; 
      case 6:
        flag_aftertouch_on = 1;
        flag_legato_on = 1;
        flag_pitch_bend_on = 0;
        break; 
      default:
        flag_aftertouch_on = 1;
        flag_legato_on = 1;
        flag_pitch_bend_on = 1;
        break;  
      }
      break;
      
    case 4:
      // Pitch-Bend range
      data_steps = data_pot_value >> 7;
      switch (data_steps)
      {
      case 0:
        midi_bend_range = 1; 
        break; 
      case 1:
        midi_bend_range = 2; 
        break; 
      case 2:
        midi_bend_range = 4; 
        break; 
      case 3:
        midi_bend_range = 5; 
        break; 
      case 4:
        midi_bend_range = 7; 
        break; 
      case 5:
        midi_bend_range = 12; 
        break; 
      case 6:
        midi_bend_range = 24; 
        break;  
      default:
        midi_bend_range = 48; 
        break;  
      }
      break;
      
    case 5:
      // Volume trigger
      if ((data_pot_value >> 3) < 127)
      {
        data_steps = 0; // Note messages generated
      }
      else
      {
        data_steps = 1; // Note messages not generated
      }
      midi_volume_trigger = (uint8_t)((data_pot_value >> 3) & 0x007F);
      break;
      
    case 6:
      //Rod antenna cc
      data_steps = data_pot_value >> 7;
      switch (data_steps)
      {
      case 0:
        rod_midi_cc = 255; // Nothing
        rod_midi_cc_lo = 255; // Nothing
        rod_cc_scale = 128;
        break; 
      case 1:
        rod_midi_cc = 8; // Balance
        rod_midi_cc_lo = 255; // No least significant bits
        rod_cc_scale = 128;
        break; 
      case 2:
        rod_midi_cc = 10; // Pan
        rod_midi_cc_lo = 255; // No least significant bits
        rod_cc_scale = 128;
        break; 
      case 3:
        rod_midi_cc = 16; // General Purpose 1 (14 Bits)
        rod_midi_cc_lo = 48; // General Purpose 1 least significant bits
        rod_cc_scale = 128;
        break; 
      case 4:
        rod_midi_cc = 17; // General Purpose 2 (14 Bits)
        rod_midi_cc_lo = 49; // General Purpose 2 least significant bits
        rod_cc_scale = 128;
        break; 
      case 5:
        rod_midi_cc = 18; // General Purpose 3 (7 Bits)
        rod_midi_cc_lo = 255; // No least significant bits
        rod_cc_scale = 128;
        break; 
      case 6:
        rod_midi_cc = 19; // General Purpose 4 (7 Bits)
        rod_midi_cc_lo = 255; // No least significant bits
        rod_cc_scale = 128;
        break; 
      default:
        rod_midi_cc = 74; // Cutoff (exists of both loop and rod)
        rod_midi_cc_lo = 255; // No least significant bits
        rod_cc_scale = 128;
        break; 
      }
      break;
      
          
    default:
      // Loop antenna cc
      data_steps = data_pot_value >> 7;
      switch (data_steps)
      {
      case 0:
        loop_midi_cc = 255; // None
        break; 
      case 1:
        loop_midi_cc = 1; // Modulation
        break; 
      case 2:
        loop_midi_cc = 2; // Breath
        break; 
      case 3:
        loop_midi_cc = 4; // Pedal
        break; 
      case 4:
        loop_midi_cc = 7; // Volume
        break; 
      case 5:
        loop_midi_cc = 11; // Expression
        break; 
      case 6:
        loop_midi_cc = 71; // Resonnance
        break; 
      default:
        loop_midi_cc = 74; // Cutoff (exists of both loop and rod)
        break; 
      }
      break;
    }

    if (previous_loop_midi_cc != loop_midi_cc)
    {
      refresh_midi_loop_cc = true;
    }
    if (previous_rod_midi_cc != rod_midi_cc
        || previous_rod_midi_cc_lo != rod_midi_cc_lo)
    {
      refresh_midi_rod_cc = true;
    }
    if (previous_aftertouch == 1 && flag_aftertouch_on == 0)
    {
      // Release pressure explicitly for native variable-length receivers.
      // Bridge-safe builds compile this two-byte message to a no-op.
      midi_pressure_send(midi_channel, 0);
      restartMidiWindow();
      old_midi_aftertouch_val = 0;
      refresh_midi_aftertouch = false;
    }
    else if (previous_aftertouch == 0 && flag_aftertouch_on == 1)
    {
      refresh_midi_aftertouch = true;
    }

    // Blink the LED relatively to pot position
    resetTimer();
    if ((data_steps % 2) == 0)
    {
      HW_LED1_OFF;
      HW_LED2_OFF;
    }
    else
    {
      HW_LED1_ON;
      HW_LED2_ON;
    }


    // Memorize data pot value to monitor changes
    old_data_pot_value = data_pot_value;
  }

  else
  {
    if (timerExpired(65000))
    //restore LED status
    {
      if (calibrationUiState == CAL_UI_RECALIBRATION_REQUIRED)
      {
        HW_LED1_ON;
        HW_LED2_ON;
      }
      else if (calibrationUiState == CAL_UI_CALIBRATION_FAILED)
      {
        HW_LED1_OFF;
        HW_LED2_OFF;
      }
      else if (calibrationUiState == CAL_UI_SETTINGS_SAVE_FAILED)
      {
        HW_LED1_OFF;
        HW_LED2_ON;
      }
      else if (_mode == NORMAL)
      {
        HW_LED1_ON;
        HW_LED2_OFF;
      }
      else
      {
        HW_LED1_OFF;
        HW_LED2_ON;
      }
    }
  }
}

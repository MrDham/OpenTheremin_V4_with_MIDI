#include "Arduino.h"

#include "application.h"

#include "hw.h"
#include "SPImcpDAC.h"
#include "ihandlers.h"
#include "timer.h"
#include "EEPROM.h"
#include <stddef.h>

// Accelerate calibration.
// In some electromagnetic variable environment (e.g. a very noodling eurorack) you might be calibrating often and maybe want it done fast.
// Uncommenting the following line will have following consequences:
//    Accelerate each calibration step 10 times for pitch and 5 times for volume. 
//    Extend tolerance on volume calibration. 
//    EEPROM saving of calibration values will be performed only once in a session  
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

#ifdef _FAST_CALL
static int16_t ever_calibrated = 0;
#endif 


static int32_t pitchCalibrationBase = 0;
static int32_t pitchCalibrationBaseFreq = 0;
static int32_t pitchCalibrationConstant = 0;
static int32_t pitchSensitivityConstant = 70000;
static int16_t pitchDAC = 0;
static int16_t volumeDAC = 0;
static float qMeasurement = 0;

static int32_t volCalibrationBase = 0;

static uint8_t new_midi_note =0;
static uint8_t old_midi_note =0;

static uint8_t new_midi_loop_cc_val =0;
static uint8_t old_midi_loop_cc_val =0;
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
// Two independent three-byte CCs until a saved MIDI configuration is loaded.
static uint8_t midi_volume_trigger = 127;
static uint8_t flag_aftertouch_on = 0;
static uint8_t flag_legato_on = 0;
static uint8_t flag_pitch_bend_on = 0;
static uint8_t loop_midi_cc = 7;
static uint8_t rod_midi_cc = 18;
static uint8_t rod_midi_cc_lo = 255; 
static uint32_t rod_cc_scale = 128;

// Controller values are cached to avoid flooding the UART. Configuration
// changes need one explicit snapshot even when the player's hands are still.
static bool refresh_midi_loop_cc = true;
static bool refresh_midi_rod_cc = true;
static bool refresh_midi_aftertouch = true;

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

  EEPROM.get(0, pitchDAC);
  EEPROM.get(2, volumeDAC);

  SPImcpDAC2Asend(pitchDAC);
  SPImcpDAC2Bsend(volumeDAC);

  initialiseTimer();
  initialiseInterrupts();

  EEPROM.get(4, pitchCalibrationBase);
  EEPROM.get(8, volCalibrationBase);

  init_parameters();
  midi_setup();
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
  ihInitialisePitchMeasurement();
}

void Application::InitialiseVolumeMeasurement()
{
  ihInitialiseVolumeMeasurement();
}

unsigned long Application::GetQMeasurement()
{
  int qn = 0;

  TCCR1B = (1 << CS10);

  while (!(PIND & (1 << PORTD3)))
    ;
  while ((PIND & (1 << PORTD3)))
    ;

  TCNT1 = 0;
  timer_overflow_counter = 0;
  while (qn < 31250)
  {
    while (!(PIND & (1 << PORTD3)))
      ;
    qn++;
    while ((PIND & (1 << PORTD3)))
      ;
  };

  TCCR1B = 0;

  unsigned long frequency = TCNT1;
  unsigned long temp = 65536 * (unsigned long)timer_overflow_counter;
  frequency += temp;

  return frequency;
}

unsigned long Application::GetPitchMeasurement()
{
  TCNT1 = 0;
  timer_overflow_counter = 0;
  TCCR1B = (1 << CS12) | (1 << CS11) | (1 << CS10);

#ifndef _FAST_CALL
  delay(1000);
#endif 
#ifdef _FAST_CALL
  delay(100);
#endif 


  TCCR1B = 0;

  unsigned long frequency = TCNT1;
  unsigned long temp = 65536 * (unsigned long)timer_overflow_counter;
  frequency += temp;

#ifndef _FAST_CALL
  return frequency;
#endif 
#ifdef _FAST_CALL
  return (10 * frequency);
#endif 
}

unsigned long Application::GetVolumeMeasurement()
{
  timer_overflow_counter = 0;

  TCNT0 = 0;
#ifndef _FAST_CALL
  TCNT1 = 49911;
#endif 
#ifdef _FAST_CALL
  TCNT1 = 62411; 
#endif 
  TCCR0B = (1 << CS02) | (1 << CS01) | (1 << CS00); // //External clock source on T0 pin. Clock on rising edge.
  TIFR1 = (1 << TOV1);                              //Timer1 INT Flag Reg: Clear Timer Overflow Flag

  while (!(TIFR1 & ((1 << TOV1))))
    ;                                                         // on Timer 1 overflow (1s)
  TCCR0B = 0;                                                 // Stop TimerCounter 0
  unsigned long frequency = TCNT0;                            // get counter 0 value
  unsigned long temp = (unsigned long)timer_overflow_counter; // and overflow counter

  frequency += temp * 256;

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
  int32_t vol_v = 0, vol_l = 0; // Last value of volume (for filtering and for tracking)

  uint16_t volumePotValue = 0;
  uint16_t pitchPotValue = 0;

  uint16_t tmpVolume;
  int16_t tmpPitch;
  uint16_t capturedPeriod;

mloop: // Main loop avoiding the GCC "optimization"

  pitchPotValue = analogRead(PITCH_POT);
  volumePotValue = analogRead(VOLUME_POT);

  set_parameters ();
  
  if (_state == PLAYING && HW_BUTTON_PRESSED)
  {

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
      _midistate = MIDI_STOP;
    };
    // playModeSettingSound();
  }

  if (_state == CALIBRATING && HW_BUTTON_RELEASED)
  {

    _state = PLAYING;
  };

  if (_state == CALIBRATING && timerExpired(65000))
  {
    // Send current note off, all note off and all sound off
    midi_msg_send(midi_channel, 0x90, old_midi_note, 0);
    midi_msg_send(midi_channel, 0xB0, 0x7B, 0x00);
    midi_msg_send(midi_channel, 0xB0, 0x78, 0x00);
    
    HW_LED1_ON;
    HW_LED2_ON;

    playStartupSound();

    calibrate_pitch();
    calibrate_volume();

    initialiseTimer();
    initialiseInterrupts();

    playCalibratingCountdownSound();
    calibrate();

#ifdef _FAST_CALL
    ever_calibrated = 1;
#endif 
    
    if ((volumePotValue < 8) && (pitchPotValue > 1015))
    {
      save_parameters (); 
    }

    _mode = NORMAL;
    HW_LED2_OFF;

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

  if (takeCapture(vol, volumeValueAvailable, capturedPeriod))
  { // Repeated periods still advance the filter and apply knob or mute changes.
    vol_v = max(capturedPeriod, 5000U); // Averaging volume values
    vol_v = vol_l + ((vol_v - vol_l) >> 2);
    vol_l = vol_v;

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

  // The earliest update remains at tick 141 (4.512 ms). Count ticks during MIDI output
  // towards the next update, including time spent waiting for UART buffer space.
  const uint16_t elapsedMidiTicks = takeMidiTicksIfDue(141);
  if (elapsedMidiTicks != 0)
  {
    midi_application(elapsedMidiTicks);
  }

  goto mloop; // End of main loop
}

void Application::calibrate()
{
  uint16_t period;
  resetTimer();
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    pitchValueAvailable = false;
    pitch_counter_l = pitch_counter;
  }
  while (!pitchValueAvailable && timerUnexpiredMillis(10))
    ; // Keep the original timeout and latest-period fallback.
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    period = pitch;
  }
  pitchCalibrationBase = period;
  pitchCalibrationBaseFreq = period ? FREQ_FACTOR / period : 0;
  pitchCalibrationConstant = FREQ_FACTOR / pitchSensitivityConstant / 2 + 200;

  resetTimer();
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    volumeValueAvailable = false;
    vol_counter_l = vol_counter;
  }
  while (!volumeValueAvailable && timerUnexpiredMillis(10))
    ;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    period = vol;
  }
  volCalibrationBase = period;

#ifdef _FAST_CALL
if (ever_calibrated == 0)
{
#endif 
  EEPROM.put(4, pitchCalibrationBase);
  EEPROM.put(8, volCalibrationBase);
#ifdef _FAST_CALL
}
#endif 

}

void Application::calibrate_pitch()
{
  static int16_t pitchXn0 = 0;
  static int16_t pitchXn1 = 0;
  static int16_t pitchXn2 = 0;
  static float q0 = 0;
  static long pitchfn0 = 0;
  static long pitchfn1 = 0;
  static long pitchfn = 0;
  
  // limit the number of calibration iteration to 12 
  // the algorythm used is normaly faster than dichotomy which normaly finds a 12Bit number in 12 iterations max
  static uint16_t l_iteration_pitch = 0;


  HW_LED1_ON;
  HW_LED2_ON;

  InitialisePitchMeasurement();
  interrupts();
  SPImcpDACinit();

  qMeasurement = GetQMeasurement(); // Measure Arudino clock frequency

  q0 = (16000000 / qMeasurement * 500000); //Calculated set frequency based on Arudino clock frequency

  pitchXn0 = 0;
  pitchXn1 = 4095;

  pitchfn = q0 - PitchFreqOffset; // Add offset calue to set frequency


  SPImcpDAC2Bsend(1600);

  SPImcpDAC2Asend(pitchXn0);
  delay(100);
  pitchfn0 = GetPitchMeasurement();

  SPImcpDAC2Asend(pitchXn1);
  delay(100);
  pitchfn1 = GetPitchMeasurement();



  l_iteration_pitch = 0;
  while ((abs(pitchfn0 - pitchfn1) > PitchCalibrationTolerance) && (l_iteration_pitch < 12))
  { // max allowed pitch frequency offset

    SPImcpDAC2Asend(pitchXn0);
    delay(100);
    pitchfn0 = GetPitchMeasurement() - pitchfn;

    SPImcpDAC2Asend(pitchXn1);
    delay(100);
    pitchfn1 = GetPitchMeasurement() - pitchfn;

    pitchXn2 = pitchXn1 - ((pitchXn1 - pitchXn0) * pitchfn1) / (pitchfn1 - pitchfn0); // new DAC value
    
    pitchXn0 = pitchXn1;
    pitchXn1 = pitchXn2;

    HW_LED1_TOGGLE;
  
    l_iteration_pitch ++;
  }
  delay(100);
#ifdef _FAST_CALL
if (ever_calibrated == 0)
{
#endif 
  EEPROM.put(0, pitchXn0);
#ifdef _FAST_CALL
}
#endif 
}

void Application::calibrate_volume()
{

  static int16_t volumeXn0 = 0;
  static int16_t volumeXn1 = 0;
  static int16_t volumeXn2 = 0;
  static float q0 = 0;
  static long volumefn0 = 0;
  static long volumefn1 = 0;
  static long volumefn = 0;

  // limit the number of calibration iteration to 12 
  // the algorythm used is normaly faster than dichotomy which normaly finds a 12Bit number in 12 iterations max
  static uint16_t l_iteration_volume = 0; 
  
  InitialiseVolumeMeasurement();
  interrupts();
  SPImcpDACinit();

  volumeXn0 = 0;
  volumeXn1 = 4095;

  q0 = (16000000 / qMeasurement * 460800);
  volumefn = q0 - VolumeFreqOffset;


  SPImcpDAC2Bsend(volumeXn0);
  delay_NOP(44316); //44316=100ms

  volumefn0 = GetVolumeMeasurement();

  SPImcpDAC2Bsend(volumeXn1);

  delay_NOP(44316); //44316=100ms
  volumefn1 = GetVolumeMeasurement();

  l_iteration_volume = 0;
  while ((abs(volumefn0 - volumefn1) > VolumeCalibrationTolerance) && (l_iteration_volume < 12))
  {

    SPImcpDAC2Bsend(volumeXn0);
    delay_NOP(44316); //44316=100ms
    volumefn0 = GetVolumeMeasurement() - volumefn;

    SPImcpDAC2Bsend(volumeXn1);
    delay_NOP(44316); //44316=100ms
    volumefn1 = GetVolumeMeasurement() - volumefn;

    volumeXn2 = volumeXn1 - ((volumeXn1 - volumeXn0) * volumefn1) / (volumefn1 - volumefn0); // calculate new DAC value

    volumeXn0 = volumeXn1;
    volumeXn1 = volumeXn2;

    HW_LED1_TOGGLE;

    l_iteration_volume ++;
  }
#ifdef _FAST_CALL
if (ever_calibrated == 0)
{
#endif 
  EEPROM.put(2, volumeXn0);
#ifdef _FAST_CALL
}
#endif 


  HW_LED1_ON;
  HW_LED2_OFF;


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
  setAudioVolume(volume);
  hzToAddVal(hz);
  millitimer(milliseconds);
  setAudioVolume(0);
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
    millitimer(100);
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

// midi_application sends note and volume and uses pitch bend to simulate continuous picth. 
// Calibrate pitch bend and other parameters accordingly to the receiver synth (see midi_calibrate). 
// New notes won't be generated as long as pitch bend will do the job. 
// The bigger is synth's pitch bend range the beter is the effect.  
void Application::midi_application(uint16_t elapsedTicks)
{
  int16_t delta_loop_cc_val = 0; 
  
  
  // Calculate loop antena cc value for midi 
  new_midi_loop_cc_val = loop_hand_pos >> 1; 
  new_midi_loop_cc_val = min (new_midi_loop_cc_val, 127);
  delta_loop_cc_val = (int16_t)new_midi_loop_cc_val - (int16_t)old_midi_loop_cc_val;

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

  // A single CC carries only the upper seven bits. Paired CCs carry all fourteen.
  const bool rod_cc_changed = rod_midi_cc_lo < 128
      ? new_midi_rod_cc_val != old_midi_rod_cc_val
      : (new_midi_rod_cc_val >> 7) != (old_midi_rod_cc_val >> 7);

  // State machine for MIDI
  switch (_midistate)
  {
  case MIDI_SILENT:  
    // Always refresh midi loop antena cc. 
    if (refresh_midi_loop_cc || new_midi_loop_cc_val != old_midi_loop_cc_val)
    {
      if (loop_midi_cc < 128)
      {
        midi_msg_send(midi_channel, 0xB0, loop_midi_cc, new_midi_loop_cc_val);
      }
      old_midi_loop_cc_val = new_midi_loop_cc_val;
      refresh_midi_loop_cc = false;
    }
    else
    {
      // do nothing
    }

    // Always refresh aftertouch. 
    if (refresh_midi_aftertouch || new_midi_aftertouch_val != old_midi_aftertouch_val)
    {
      if (flag_aftertouch_on == 1)
      {
        midi_pressure_send(midi_channel, new_midi_aftertouch_val);
      }
      old_midi_aftertouch_val = new_midi_aftertouch_val;
      refresh_midi_aftertouch = false;
    }
    else
    {
      // do nothing
    }

    // Always refresh midi rod antena cc if applicable. 
    if (refresh_midi_rod_cc || rod_cc_changed)
    {
      if (rod_midi_cc < 128) 
      {
        midi_msg_send(midi_channel, 0xB0, rod_midi_cc, (uint8_t)(new_midi_rod_cc_val >> 7));
        if (rod_midi_cc_lo < 128)
        {
          midi_msg_send(midi_channel, 0xB0, rod_midi_cc_lo, (uint8_t)(new_midi_rod_cc_val & 0x007F)); 
        }
      }
      old_midi_rod_cc_val = new_midi_rod_cc_val;
      refresh_midi_rod_cc = false;
    }
    else
    {
      // do nothing
    }

    // If player's hand moves away from volume antenna
    if (new_midi_loop_cc_val > midi_volume_trigger)
    {
      // Set key follow to the minimum in order to use closest note played as the center note 
      midi_key_follow = 2048;

      // Calculate note and associated pitch bend 
      calculate_note_bend ();
      
      // Send pitch bend to reach precise played note (send 8192 (no pitch bend) in case of midi_bend_range == 1)
      midi_msg_send(midi_channel, 0xE0, midi_bend_low, midi_bend_high);
      old_midi_bend = new_midi_bend;

      // Use the same nonzero interval that triggered this update. On AVR the
      // velocity numerator can exceed the range of a 16-bit int.
      const int32_t velocityChange = (int32_t)VELOCITY_SENS * midi_volume_trigger * delta_loop_cc_val;
      const int32_t calculatedVelocity = ((127 - midi_volume_trigger) >> 1) + velocityChange / elapsedTicks;
      midi_velocity = (uint8_t)min(max(abs(calculatedVelocity), 1L), 127L);

      
      // Play the note
      midi_msg_send(midi_channel, 0x90, new_midi_note, midi_velocity);
      old_midi_note = new_midi_note;

      _midistate = MIDI_PLAYING;
    }
    else
    {
      // Do nothing
    }
    break; 
  
  case MIDI_PLAYING:  
    // Always refresh midi loop antena cc. 
    if (refresh_midi_loop_cc || new_midi_loop_cc_val != old_midi_loop_cc_val)
    {
      if (loop_midi_cc < 128)
      {
        midi_msg_send(midi_channel, 0xB0, loop_midi_cc, new_midi_loop_cc_val);
      }
      old_midi_loop_cc_val = new_midi_loop_cc_val;
      refresh_midi_loop_cc = false;
    }
    else
    {
      // do nothing
    }

    // Always refresh aftertouch. 
    if (refresh_midi_aftertouch || new_midi_aftertouch_val != old_midi_aftertouch_val)
    {
      if (flag_aftertouch_on == 1)
      {
        midi_pressure_send(midi_channel, new_midi_aftertouch_val);
      }
      old_midi_aftertouch_val = new_midi_aftertouch_val;
      refresh_midi_aftertouch = false;
    }
    else
    {
      // do nothing
    }

    // Always refresh midi rod antena cc if applicable. 
    if (refresh_midi_rod_cc || rod_cc_changed)
    {
      if (rod_midi_cc < 128) 
      {
        midi_msg_send(midi_channel, 0xB0, rod_midi_cc, (uint8_t)(new_midi_rod_cc_val >> 7));
        if (rod_midi_cc_lo < 128)
        {
          midi_msg_send(midi_channel, 0xB0, rod_midi_cc_lo, (uint8_t)(new_midi_rod_cc_val & 0x007F)); 
        }
      }
      old_midi_rod_cc_val = new_midi_rod_cc_val;
      refresh_midi_rod_cc = false;
    }
    else
    {
      // do nothing
    }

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
      
      // Refresh midi pitch bend value
      if (new_midi_bend != old_midi_bend)
      {
        midi_msg_send(midi_channel, 0xE0, midi_bend_low, midi_bend_high);   
        old_midi_bend = new_midi_bend;
      }
      else
      {
        // do nothing
      } 
      
      // Refresh midi note
      if (new_midi_note != old_midi_note) 
      {
        // Play new note before muting old one to play legato on monophonic synth 
        // (pitch pend management tends to break expected effect here)
        midi_msg_send(midi_channel, 0x90, new_midi_note, midi_velocity);
        midi_msg_send(midi_channel, 0x90, old_midi_note, 0);
        old_midi_note = new_midi_note;
      }
      else 
      {
        // do nothing
      } 
    }
    else // Means that player's hand moves to the volume antenna
    {
      // Send note off
      midi_msg_send(midi_channel, 0x90, old_midi_note, 0);

      _midistate = MIDI_SILENT;
    }
    break;
    
  case MIDI_STOP:
    // Send current note off, all note off and all sound off
    midi_msg_send(midi_channel, 0x90, old_midi_note, 0);
    midi_msg_send(midi_channel, 0xB0, 0x7B, 0x00);
    midi_msg_send(midi_channel, 0xB0, 0x78, 0x00);

    _midistate = MIDI_MUTE;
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

void Application::save_parameters ()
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
        // Send current note off, all note off and all sound off to overkill any stuck notes
        midi_msg_send(old_midi_channel, 0x90, old_midi_note, 0);
        midi_msg_send(old_midi_channel, 0xB0, 0x7B, 0x00);
        midi_msg_send(old_midi_channel, 0xB0, 0x78, 0x00);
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
      if (_mode == NORMAL)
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

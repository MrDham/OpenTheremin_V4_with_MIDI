#ifndef _APPLICATION_H
#define _APPLICATION_H

#include <avr/io.h>

#include "build.h"

enum AppState {CALIBRATING = 0, PLAYING};
enum AppMode  {MUTE = 0, NORMAL};
enum AppMidiState {MIDI_SILENT = 0, MIDI_PLAYING, MIDI_MUTE};

class Application {
  public:
    Application();
    
    void setup();
    void loop();
    
  private:
    static const uint16_t MAX_VOLUME = 4095;
    static const uint32_t TRIM_PITCH_FACTOR = 33554432;

    static const int16_t BUTTON_PIN = 6;
    static const int16_t LED_PIN_1  = 18;
    static const int16_t LED_PIN_2  = 19;
    

    static const int16_t PITCH_POT = 0;
    static const int16_t VOLUME_POT = 1;
    static const int16_t WAVE_SELECT_POT = 7;
    static const int16_t REGISTER_SELECT_POT = 6;

    int16_t pitch_p = -1; 
    int32_t vol_p = -1;
    bool gate_p = false;
    


    AppState _state;
    AppMode  _mode;
    AppMidiState _midistate;
        
    void updateVolume(uint16_t volumePotValue, int32_t &filteredPeriod);
    bool calibrate();
    bool calibrate_pitch(uint32_t qTicks, uint16_t &candidateDac);
    bool calibrate_volume(uint32_t qTicks, uint16_t &candidateDac);
    bool captureCalibrationBases(uint32_t &pitchPeriod, uint32_t &volumePeriod);


    AppMode nextMode();
    
    void initialiseTimer();
    void initialiseInterrupts();
    void InitialisePitchMeasurement();
    void InitialiseVolumeMeasurement();
    unsigned long GetPitchMeasurement();
    unsigned long GetVolumeMeasurement();
    bool GetQMeasurement(uint32_t &measurement);


    const float HZ_ADDVAL_FACTOR = 2.09785;
    const float MIDDLE_C = 261.6;

    void playNote(float hz, uint16_t milliseconds, uint8_t volume);
    uint16_t log2U16 (uint16_t lin_input);  
    void hzToAddVal(float hz);
    void playStartupSound();
    void playCalibratingCountdownSound();
    void playModeSettingSound();
    void delayWithPolledTimer(uint16_t milliseconds);
    void delay_NOP(unsigned long time);

    void midi_setup();
    void midi_msg_send(uint8_t channel, uint8_t midi_cmd1, uint8_t midi_cmd2_val1, uint8_t midi_val2);
    void midi_pressure_send(uint8_t channel, uint8_t pressure);
    bool midi_try_msg_send(uint8_t &remaining, uint8_t channel, uint8_t command, uint8_t data1, uint8_t data2);
    bool midi_try_pressure_send(uint8_t &remaining, uint8_t channel, uint8_t pressure);
    bool midi_try_rod_send(uint8_t &remaining);
    bool midi_try_note_start(uint8_t &remaining);
    bool midi_try_legato(uint8_t &remaining);
    void midi_drain_continuous(uint8_t &remaining, uint8_t maximumSpend,
        bool allowPitchBend = true);
    void midi_panic(uint8_t channel);
    void midi_application(uint16_t elapsedTicks);
    void calculate_note_bend ();
    bool save_parameters ();
    void init_parameters ();
    void set_parameters ();


};

#endif // _APPLICATION_H

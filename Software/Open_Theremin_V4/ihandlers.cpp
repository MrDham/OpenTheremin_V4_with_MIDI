#include "Arduino.h"

#include "ihandlers.h"
#include "SPImcpDAC.h"
#include "timer.h"
#include "build.h"

#if !OT_MUTE_AUDIO
  #include "theremin_sintable.c"
  #include "theremin_sintable2.c"
  #include "theremin_sintable3.c"
  #include "theremin_sintable4.c"
  #include "theremin_sintable5.c"
  #include "theremin_sintable6.c"
  #include "theremin_sintable7.c"
  #include "theremin_sintable8.c"

const int16_t *const wavetables[] = { //Fixed following a suggestion by Michael Freitas, does not need to be in PROGMEM
    sine_table,
    sine_table2,
    sine_table3,
    sine_table4,
    sine_table5,
    sine_table6,
    sine_table7,
    sine_table8};

static const uint32_t MCP_DAC_BASE = 2048;
#endif

#define INT0_STATE (PIND & (1 << PORTD2))
#define PC_STATE (PINB & (1 << PORTB0))

// Added by ThF 20200419
// #define TH_DEBUG 			// <-- comment this out for normal operation
// end

#ifdef TH_DEBUG
#include "hw.h"
#endif

volatile uint16_t vScaledVolume = 0;
volatile uint16_t vPointerIncrement = 0;

volatile uint16_t pitch = 0;           // Pitch value
volatile uint16_t pitch_counter = 0;   // Pitch counter
volatile uint16_t pitch_counter_l = 0; // Last value of pitch counter
static uint16_t pending_pitch = 0;     // Staged until the input is debounced

volatile bool volumeValueAvailable = 0; // Volume read flag
volatile bool pitchValueAvailable = 0;  // Pitch read flag
volatile bool reenableInt1 = 0;         // reeanble Int1

volatile uint16_t vol; // Volume value
volatile uint16_t vol_counter = 0;
volatile uint16_t vol_counter_i = 0; // Volume counter
volatile uint16_t vol_counter_l;     // Last value of volume counter
static uint16_t pending_vol = 0;     // Staged until the input is debounced

volatile int16_t pitchCV;              // Pitch CV value
volatile uint16_t volCV;                // Volume CV value
volatile bool volumeCVAvailable;   // Volume CV flag
volatile bool pitchCVAvailable;    // Pitch CV flag


volatile uint16_t timer_overflow_counter; // counter for frequency measurement

volatile uint8_t vWavetableSelector = 0; // wavetable selector

#if !OT_MUTE_AUDIO
static uint16_t pointer = 0; // DDS phase, owned by INT1
#endif
static volatile uint8_t debounce_p, debounce_v = 0; // Counters for debouncing

void ihInitialiseTimer()
{
  /* Setup Timer 1, 16 bit timer used to measure pitch and volume frequency */
  TCCR1A = 0;                          // Set Timer 1 to Normal port operation (Arduino does activate something here ?)
  TCCR1B = (1 << ICES1) | (1 << CS10); // Input Capture Positive edge select, Run without prescaling (16 Mhz)
  TIMSK1 = (1 << ICIE1);               // Enable Input Capture Interrupt

  TCCR0A = 3; //Arduino Default: Fast PWM
  TCCR0B = 3; //Arduino Default: clk I/O /64 (From prescaler)
  // millis(), micros() and delay() are unused during play. Leave Timer0 running
  // for its normal pin behavior without letting its overflow ISR delay audio.
  TIMSK0 = 0;
}

void ihInitialiseInterrupts()
{
  /* Setup interrupts for Wave Generator and Volume read */
  EICRA = (1 << ISC00) | (1 << ISC01) | (1 << ISC11) | (1 << ISC10); // The rising edges of INT0 and INT1 generate an interrupt request.
  reenableInt1 = true;
  EIMSK = (1 << INT0) | (1 << INT1); // Enable External Interrupt INT0 and INT1
}

void ihInitialisePitchMeasurement() //Measurement of variable frequency oscillator on Timer 1
{
  reenableInt1 = false;
  EIMSK = 0;             // Disable External Interrupts
  TCCR1A = 0;            //Normal port operation Timer 1
  TIMSK1 = (1 << TOIE1); //Timer/Counter1, Overflow Interrupt Enable

  // Pitch calibration uses a polled Timer2 deadline. Keep Arduino's Timer0
  // overflow ISR disabled so it cannot preempt calibration or audio prompts.
  TCCR0A = 3;
  TCCR0B = 3;
  TIMSK0 = 0;
  TIFR0 = (1 << TOV0);
}

void ihInitialiseVolumeMeasurement() //Measurement of variable frequency oscillator on Timer 0
{
  reenableInt1 = false;
  EIMSK = 0;  // Disable External Interrupts
  TIMSK1 = 0; //Timer/Counter1, Overflow Interrupt Disable

  TCCR0A = 0;             // Normal port operation, OC0A disconnected. Timer 0
  TIMSK0 = (1 << OCIE0A); // Timer0 Output Compare A interrupt enable.
  // The ATmega328P sets OCF0A on the timer edge after the compare match.
  // Matching at 255 therefore extends the count on the 255-to-0 wrap.
  OCR0A = 0xff;

  TCCR1A = 0;                         //Normal port operation Timer 1
  TCCR1B = (1 << CS10) | (1 << CS12); // clk I/O /1024 (From prescaler)
  TCCR1C = 0;
}

/* Externaly generated 31250 Hz Interrupt for WAVE generator (32us) */
ISR(INT1_vect)
{
// An already-running UART or timer ISR can delay entry. Keep work within one sample.

// Added by ThF 20200419
#ifdef TH_DEBUG
  HW_LED2_ON;
#endif

  // Latch previously written DAC value:
  SPImcpDAClatch();

#if !OT_MUTE_AUDIO
  int16_t waveSample;
  uint32_t scaledSample = 0;
  uint16_t offset = (uint16_t)(pointer >> 6) & 0x3ff;

  // Play sound:
  // Read next wave table value
  waveSample = (int16_t)pgm_read_word_near(wavetables[vWavetableSelector] + offset);
  // scale with volume
  scaledSample = ((int32_t)waveSample * (uint32_t)vScaledVolume) >> 16; // The compiler optimizes this better than any assembly written by hand !!!
  // send out
  SPImcpDACsend(scaledSample + MCP_DAC_BASE); //Send result to Digital to Analogue Converter (audio out) (5.5 us)
  // move on:
  pointer += vPointerIncrement; // increment table pointer
#endif

  incrementTimer(); // update 32us timer
  incrementMidiTimer();           // update 32us miditimer


  // Input-edge ISRs reset these counters between sample interrupts.
  // Within this non-nested ISR a single snapshot per input is sufficient.
  uint8_t pitchSamples = debounce_p;
  if (PC_STATE)
    debounce_p = ++pitchSamples;
  if (pitchSamples == 3)
  {
    const uint16_t captured = ICR1;
    pitch_counter = captured;
    pending_pitch = captured - pitch_counter_l;
    pitch_counter_l = captured;
  }
  else if (pitchSamples == 5)
  {
    // Publish the value and readiness together from this non-nested ISR.
    pitch = pending_pitch;
    pitchValueAvailable = true;
  }

  uint8_t volumeSamples = debounce_v;
  if (INT0_STATE)
    debounce_v = ++volumeSamples;
  if (volumeSamples == 3)
  {
    const uint16_t captured = vol_counter_i;
    vol_counter = captured;
    pending_vol = captured - vol_counter_l;
    vol_counter_l = captured;
  }
  else if (volumeSamples == 5)
  {
    // Publish the value and readiness together from this non-nested ISR.
    vol = pending_vol;
    volumeValueAvailable = true;
  }
  // Output CV only if new values available
  /* 
 * At the very end to limit potential interference with sound generation
 * Priority on pitchCV, volumeCV if occurring at the same moment might be delayed by 32us without harm,
 * but it's better to do max. 1 additional SPI transaction per interrupt do leave enough headroom for the loop.
 */
  if (pitchCVAvailable)
  {
    SPImcpDAC3Asend(pitchCV); //Send result to Digital to Analogue Converter (pitchCV out) (5.5 us)
    pitchCVAvailable=false;   //Reset flag
  }
  else if (volumeCVAvailable)
  {
    SPImcpDAC3Bsend(volCV);   //Send result to Digital to Analogue Converter (volCV out) (5.5 us)
    volumeCVAvailable=false;  //Reset flag
  }

// Added by ThF 20200419
#ifdef TH_DEBUG
  HW_LED2_OFF;
#endif
}

/* VOLUME read - interrupt service routine for capturing volume counter value */
ISR(INT0_vect)
{
  vol_counter_i = TCNT1;
  debounce_v = 0;
};

/* PITCH read - interrupt service routine for capturing pitch counter value */
ISR(TIMER1_CAPT_vect)
{
  debounce_p = 0;
};

/* VOLUME read absolute frequency - extend the external Timer0 edge count */
ISR(TIMER0_COMPA_vect)
{
  timer_overflow_counter++;
}

/* PITCH/Q absolute frequency - extend the Timer1 measurement count */
ISR(TIMER1_OVF_vect)
{
  timer_overflow_counter++;
}



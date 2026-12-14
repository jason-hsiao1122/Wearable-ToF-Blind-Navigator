#pragma once
#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <math.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "The fast stepper scheduler requires a 16 MHz ATmega328P Nano."
#endif

// Timer2 CTC, 16 MHz/8/(99+1)=20 kHz. Owns Timer2 (no tone/Timer2 PWM).
// ULN2003 IN1..4 are fixed to PORTD bits 2..5. UART D0/D1 are preserved.
// All floating-point planning happens in the main loop; ISR is integer-only.
namespace NanoStepper {
constexpr uint16_t TICK_US = 50;
constexpr int32_t ONE_STEP_Q = 65536L;
static volatile bool enabled = false;
static volatile bool queueFault = false;
static volatile int32_t idealQ = 0;
static volatile int32_t endQ = 0;
static volatile int32_t incrementQ = 0;
static volatile int32_t emittedSteps = 0;
static volatile uint16_t ticksLeft = 0;
static uint8_t phase = 0;
static const uint8_t sequence[8] = {0x1,0x3,0x2,0x6,0x4,0xC,0x8,0x9};

inline void writePhase() {
  PORTD = (PORTD & uint8_t(~0x3C)) | uint8_t(sequence[phase]<<2);
}

inline void begin() {
  for (uint8_t i=2; i<=5; ++i) pinMode(i,OUTPUT);
  uint8_t saved = SREG; cli();
  TCCR2B=0; TCCR2A=0; TIMSK2=0;
  TCNT2=0; OCR2A=99;
  TIFR2=_BV(OCF2A)|_BV(TOV2);
  idealQ=endQ=incrementQ=emittedSteps=0;
  ticksLeft=0; phase=0; queueFault=false; enabled=true;
  writePhase();
  TCCR2A=_BV(WGM21);
  TCCR2B=_BV(CS21);
  TIMSK2=_BV(OCIE2A);
  SREG=saved;
}

inline void end() {
  uint8_t saved=SREG; cli();
  TIMSK2=0; TCCR2B=0; TCCR2A=0;
  enabled=false; ticksLeft=0;
  PORTD &= uint8_t(~0x3C);
  SREG=saved;
}

inline int32_t position() {
  uint8_t saved=SREG; cli();
  int32_t value=emittedSteps;
  SREG=saved;
  return value; // Emitted commands only, no motor feedback
}

inline bool schedule(float targetSteps, uint32_t durationUs, float maxRate) {
  if (!isfinite(targetSteps) || fabsf(targetSteps)>16000.0f ||
      durationUs<TICK_US || durationUs>100000UL || !(maxRate>0 && maxRate<=5000)) return false;
  uint16_t ticks=(durationUs+TICK_US-1)/TICK_US;
  int32_t target=lroundf(targetSteps*ONE_STEP_Q);
  int32_t maxDelta=lroundf(maxRate*(uint32_t(ticks)*TICK_US*0.000001f)*ONE_STEP_Q);
  uint8_t saved=SREG; cli();
  int32_t delta=target-idealQ;
  if (!enabled || queueFault || delta>maxDelta+1 || delta < -maxDelta-1) {
    SREG=saved; return false;
  }
  // One short segment is replaced atomically; there is no growing move queue.
  endQ=target; incrementQ=delta/ticks; ticksLeft=ticks;
  SREG=saved;
  return true;
}

inline void onTick() {
  if (!enabled || !ticksLeft) return;
  --ticksLeft;
  idealQ = ticksLeft ? idealQ+incrementQ : endQ;
  // Use an unsigned shift explicitly: AVR gcc otherwise emits a slow signed
  // 32-bit division call even for /65536, which must not run at 20 kHz.
  int32_t ideal=idealQ;
  uint32_t magnitude=ideal<0 ? uint32_t(-ideal) : uint32_t(ideal);
  int32_t rounded=int32_t((magnitude+32768UL)>>16);
  if (ideal<0) rounded=-rounded;
  int32_t delta=rounded-emittedSteps;
  if (delta>1 || delta < -1) {
    // Never emit a burst of overdue steps from the interrupt handler.
    queueFault=true; enabled=false; PORTD &= uint8_t(~0x3C); return;
  }
  if (delta) {
    phase=(phase+(delta>0 ? 1 : 7)) & 7;
    emittedSteps=rounded;
    writePhase();
  }
}
}

ISR(TIMER2_COMPA_vect) { NanoStepper::onTick(); }

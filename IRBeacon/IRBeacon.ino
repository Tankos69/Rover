#include <Arduino.h>

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "Use a classic 16 MHz Uno."
#endif

void setup() {
  digitalWrite(3, LOW);
  pinMode(3, OUTPUT);  // OC2B, active high NPN driver
  TCCR2B = 0;
  TCCR2A = _BV(WGM21);
  TCNT2 = 0;
  OCR2A = 209;
  OCR2B = 104;
  TCCR2B = _BV(CS20);  // CTC toggle: 16 MHz / (2 * 210) = 38.095 kHz
}

void burst() {
  TCCR2A = _BV(WGM21) | _BV(COM2B0);
  delayMicroseconds(500);
  TCCR2A = _BV(WGM21);  // reconnect the LOW port latch
}

void loop() {
  burst();
  delayMicroseconds(1500);
  burst();
  delayMicroseconds(2500);
  burst();
  delay(14);
  delayMicroseconds(500);
}

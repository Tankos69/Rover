#include <Arduino.h>
#include <Wire.h>
#include "tracking.h"

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "Use a classic 16 MHz Uno."
#endif

Receiver leftIR, rightIR;
// Updated only by the sampling loop. A hung loop cannot fake a live sensor
// even if the Wire interrupt continues answering requests.
volatile uint8_t report = 0;

void sendBearing() {
  uint8_t value = report;
  Wire.write(value);
  Wire.write(uint8_t(~value));
}

void setup() {
  pinMode(8, INPUT_PULLUP);
  pinMode(11, INPUT_PULLUP);
  Wire.begin(0x32);
  Wire.onRequest(sendBearing);
}

void loop() {
  uint32_t us = micros();
  uint8_t pins = PINB;
  bool left = leftIR.sample(!(pins & _BV(PB0)), us);
  bool right = rightIR.sample(!(pins & _BV(PB3)), us);
  // Upper six bits count 10 ms intervals, lower two are left/right flags.
  report = uint8_t((us / 10000UL) << 2) | bearing(left, right);
}

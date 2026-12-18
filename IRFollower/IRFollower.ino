#include <Arduino.h>
#include "tracking.h"

#if !defined(__AVR_ATmega328P__) || F_CPU != 16000000UL
#error "Use a classic 16 MHz Uno."
#endif

Receiver leftIR, rightIR;
Follow follow;
uint32_t lastReport;
bool ready;

// Timer1 counts at 2 MHz. Match RoverController's 62.66 Hz, 15% gas,
// and inverted steering (+/- 40% logical). See tests/ir_test.py.
void drive(bool moving, Bearing side) {
  OCR1A = moving ? 3150 : 3019;
  OCR1B = !moving || side == BOTH ? 3067 : side == LEFT_ONLY ? 2652 : 3514;
}

void setup() {
  Serial.begin(115200);
  pinMode(8, INPUT_PULLUP);
  pinMode(11, INPUT_PULLUP);
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  ICR1 = 31917;
  drive(false, LOST);
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  Serial.println(F("Monitor. F to follow for 5s, S to stop."));
}

void loop() {
  uint32_t us = micros();
  uint8_t pins = PINB;
  bool left = leftIR.sample(!(pins & _BV(PB0)), us);
  bool right = rightIR.sample(!(pins & _BV(PB3)), us);
  Bearing side = bearing(left, right);
  uint32_t now = millis();
  if (now >= 5000) ready = true;
  if (Serial.available()) {
    int c = Serial.read();
    if (c == 'F' && ready && side != LOST) follow.arm(now);
    else if (c != '\r' && c != '\n') follow.stop();
  }
  bool moving = follow.update(side, now);
  drive(moving, side);
  if (uint32_t(now - lastReport) >= 200) {
    lastReport = now;
    Serial.print(side == LOST ? F("LOST") : side == BOTH ? F("BOTH") :
                 side == LEFT_ONLY ? F("LEFT") : F("RIGHT"));
    Serial.println(moving ? F(" FOLLOW") : ready ? F(" MONITOR") : F(" WAIT"));
  }
}

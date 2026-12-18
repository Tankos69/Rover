"""Run both sketches against simulated demodulated signals and Uno registers."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
stub = r'''
#pragma once
#include <stdint.h>
#define F(x) x
#define _BV(n) (1U << (n))
enum {OUTPUT, LOW, INPUT_PULLUP, PB0=0, PB3=3, WGM21=1, COM2B0=4, CS20=0,
      COM1A1=7, COM1B1=5, WGM11=1, WGM13=4, WGM12=3, CS11=1};
uint16_t OCR1A, OCR1B, TCNT1, ICR1;
uint8_t TCCR1A, TCCR1B, TCCR2A, TCCR2B, TCNT2, OCR2A, OCR2B, PINB;
void pinMode(int,int) {}
void digitalWrite(int,int) {}
uint32_t t;
uint32_t micros() {return t;}
uint32_t millis() {return t/1000;}
int command;
struct {
  void begin(int) {}
  void print(const char*) {}
  void println(const char*) {}
  int available() {return command;}
  int read() {int c=command; command=0; return c;}
} Serial;
'''
test = r'''
#include <Arduino.h>
#include <cassert>
#include "RoverController/rover_control.h"
#include "IRFollower/IRFollower.ino"

int sensors;
void delayMicroseconds(int us) {
  for (;us>0;us-=20,t+=20) {
    PINB = (TCCR2A & _BV(COM2B0)) ? ~sensors : 255;
    loop();
  }
}
void delay(int ms) { delayMicroseconds(ms*1000); }
namespace tx {
#include "IRBeacon/IRBeacon.ino"
}
void check(int gas, int turn) {
  assert(OCR1A == rover::dutyTicks(rover::throttleDuty(gas)));
  assert(OCR1B == rover::dutyTicks(rover::steeringDuty(-turn)));
}
int main() {
  setup(); tx::setup();
  assert(ICR1+1 == rover::PERIOD_TICKS && OCR2A == 209);
  sensors=1;
  tx::loop(); tx::loop();
  command='F'; tx::loop(); check(0,0);
  t=5100000;
  command='F'; tx::loop(); check(0,0);
  tx::loop(); check(0,0);
  command='F'; tx::loop(); check(15,-40);
  sensors=9;
  tx::loop(); tx::loop(); check(15,0);
  sensors=8;
  for(int i=0;i<4;i++) tx::loop();
  check(15,40);
  sensors=0;
  for(int i=0;i<4;i++) tx::loop();
  check(0,0);
  sensors=9;
  tx::loop(); tx::loop(); check(0,0);
  command='F'; tx::loop(); check(15,0);
  command='S'; tx::loop(); check(0,0);
  command='F';
  for(int i=0;i<251;i++) tx::loop();
  check(0,0);
  Receiver r;
  for(uint32_t i=0;i<100000;i+=20) {
    assert(!r.sample(i%2000<500,i)); // continuous regular interference
  }
  for(uint32_t i=0;i<40000;i+=20) {
    uint32_t p=i%20000;
    bool on=p<500 || (p>=2000 && p<2500) || (p>=5000 && p<5500);
    assert(r.sample(on,0xffffc000u+i) == (i>=25500));
  }
  assert(!r.sample(true,100000));
}
'''
with tempfile.TemporaryDirectory() as folder:
    path = Path(folder)
    (path/'Arduino.h').write_text(stub)
    (path/'test.cpp').write_text(test)
    subprocess.run(['g++', '-std=c++11', '-D__AVR_ATmega328P__', '-DF_CPU=16000000UL',
                    '-I', folder, '-I', root, path/'test.cpp', '-o', path/'test'], check=True)
    subprocess.run([path/'test'], check=True)

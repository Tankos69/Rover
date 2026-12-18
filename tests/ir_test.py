"""Simulate beacon, sensor and main controller I2C polling together."""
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
struct {
  uint8_t address, bytes[2], offset;
  void (*callback)();
  void begin(uint8_t a) { address=a; }
  void onRequest(void (*f)()) {callback=f;}
  void write(uint8_t b) {bytes[offset++]=b;}
  void clearWireTimeoutFlag() {}
  bool getWireTimeoutFlag() {return false;}
  int requestFrom(uint8_t a,uint8_t n,uint8_t) {
    if (address!=a || n!=2) return 0;
    offset=0;
    callback();
    int count=offset;
    offset=0;
    return count;
  }
  int read() { return bytes[offset++]; }
} Wire;
'''
test = r'''
#include <Arduino.h>
#include <cassert>
#include "RoverController/ir_link.h"
#include "IRSensor/IRSensor.ino"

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
int main() {
  setup(); tx::setup();
  assert(OCR2A == 209);
  ir::Follow follow;
  sensors=1;
  tx::loop();
  follow.start(millis(),5000);
  assert(!follow.active);
  tx::loop();
  follow.start(millis(),5000);
  assert(follow.active && follow.side==ir::LEFT_ONLY);
  tx::loop();
  assert(follow.update(millis()) && follow.active);
  sensors=9;
  tx::loop(); tx::loop();
  assert(follow.update(millis()) && follow.side==ir::BOTH);
  sensors=8;
  for(int i=0;i<4;i++) { tx::loop(); follow.update(millis()); }
  assert(follow.active && follow.side==ir::RIGHT_ONLY);
  sensors=0;
  for(int i=0;i<4;i++) { tx::loop(); follow.update(millis()); }
  assert(!follow.active && follow.side==ir::LOST);
  sensors=9;
  tx::loop(); tx::loop();
  assert(!follow.update(millis()) && !follow.active);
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
    (path/'Wire.h').write_text('#include <Arduino.h>\n')
    (path/'Arduino.h').write_text(stub)
    (path/'test.cpp').write_text(test)
    subprocess.run(['g++', '-std=c++11', '-D__AVR_ATmega328P__', '-DF_CPU=16000000UL',
                    '-I', folder, '-I', root, path/'test.cpp', '-o', path/'test'], check=True)
    subprocess.run([path/'test'], check=True)

"""Exercise the sketch's real output functions with simulated Uno registers.

This checks dispatch and edge scheduling, not AVR ISR latency or real waveforms.
Run with python3 tests/output_test.py (requires g++).
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
ARDUINO = r"""
#pragma once
#include <stdint.h>
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define F(text) text
#define _BV(bit) (1U << (bit))
static volatile uint8_t ports[3] = {};
static uint8_t digitalPinToPort(uint8_t p) { return p < 8 ? 0 : p < 14 ? 1 : 2; }
static uint8_t digitalPinToBitMask(uint8_t p) { return _BV(p < 8 ? p : p < 14 ? p - 8 : p - 14); }
static volatile uint8_t* portOutputRegister(uint8_t p) { return &ports[p]; }
static void delay(unsigned long) {}
static void pinMode(uint8_t, uint8_t) {}
static void digitalWrite(uint8_t p, uint8_t v) {
  if (v) ports[digitalPinToPort(p)] |= digitalPinToBitMask(p);
  else ports[digitalPinToPort(p)] &= ~digitalPinToBitMask(p);
}
static uint32_t fakeMillis = 0;
static uint32_t millis() { return fakeMillis; }
static volatile uint16_t OCR1A, OCR1B, ICR1, TCNT1;
static volatile uint8_t TCCR1A, TCCR1B, TIMSK1, TIFR1;
static volatile uint8_t TCCR2A,TCCR2B,TIMSK2,TCNT2,OCR2A,OCR2B,TIFR2;
enum {OCF2A=1,OCF2B=2,WGM21=1,OCIE2A=1,OCIE2B=2,CS22=2};
#define PORTB ports[1]
enum {PB1=1, PB2=2, COM1A1=7, COM1B1=5, WGM11=1, WGM12=3,
      WGM13=4, CS11=1, OCIE1A=1, OCIE1B=2, OCF1A=1, OCF1B=2, TOV1=0};
struct FakeSerial {
  void begin(unsigned long) {}
  int available() { return 0; }
  int read() { return -1; }
  template<class T> void print(T) {}
  template<class T> void print(T, int) {}
  void println() {}
  template<class T> void println(T) {}
};
static FakeSerial Serial;
"""
HARNESS = r"""
#include <assert.h>
#include "RoverController.ino"
static bool high(uint8_t pin) {
  return ports[digitalPinToPort(pin)] & digitalPinToBitMask(pin);
}
static void send(const char* text) {
  char line[80];
  strcpy(line, text);
  command(line);
}
#if ROVER_ENABLE_DISPLAY
static void checkDisplay(const uint8_t expected[4]) {
  for (int digit=0;digit<4;++digit) {
    TIMER2_COMPA_vect();
    for (int i=0;i<4;++i) assert(high(DISPLAY_PINS[7+i])==!bool(ROVER_DISPLAY_NPN));
    TIMER2_COMPB_vect();
    for (int i=0;i<4;++i) {
      bool selected=i==digit && expected[digit]!=0;
      assert(high(DISPLAY_PINS[7+i])==bool(ROVER_DISPLAY_NPN ? selected : !selected));
    }
    for (int i=0;i<7;++i) assert(high(DISPLAY_PINS[i])==bool(expected[digit] & (1<<i)));
  }
}
#endif
int main() {
  beginSignals();
  gasDuty = 946;
  turnDuty = 961;
  writeOutputs();
  if (HARDWARE_PWM) {
    assert(TCCR1A & _BV(COM1A1));
    assert(TCCR1A & _BV(COM1B1));
    assert(ICR1 == rover::PERIOD_TICKS - 1);
    assert(OCR1A == rover::dutyTicks(THROTTLE_PIN == 9 ? gasDuty : turnDuty));
    assert(OCR1B == rover::dutyTicks(THROTTLE_PIN == 9 ? turnDuty : gasDuty));
    gasDuty = 0;
    turnDuty = 10000;
    writeOutputs();
    assert(!high(THROTTLE_PIN) && high(STEERING_PIN));
    assert(!(TCCR1A & (_BV(COM1A1) | _BV(COM1B1))));
  } else {
    assert(OCR1A == rover::PERIOD_TICKS - 1);
    TCNT1 = 0;
    TIMER1_COMPA_vect();
    assert(high(THROTTLE_PIN) && high(STEERING_PIN));
    assert(OCR1B == rover::dutyTicks(946));
    TCNT1 = OCR1B;
    TIMER1_COMPB_vect();
    assert(!high(THROTTLE_PIN) && high(STEERING_PIN));
    assert(OCR1B == rover::dutyTicks(961));
    TCNT1 = OCR1B;
    TIMER1_COMPB_vect();
    assert(!high(THROTTLE_PIN) && !high(STEERING_PIN));
    assert(!(TIMSK1 & _BV(OCIE1B)));

    // Queue a new setting during a pulse: it must wait until the next frame.
    TCNT1 = 0;
    TIMER1_COMPA_vect();
    gasDuty = 0;
    turnDuty = 10000;
    writeOutputs();
    assert(high(THROTTLE_PIN) && high(STEERING_PIN));
    assert(activeGasTicks == rover::dutyTicks(946));
    TCNT1 = 0;
    TIMER1_COMPA_vect();
    assert(!high(THROTTLE_PIN) && high(STEERING_PIN));
    assert(!(TIMSK1 & _BV(OCIE1B)));

    // Identical edges, and an ISR delayed beyond BOTH close edges, must clear
    // both outputs, not leave one high until the next frame.
    for (uint16_t delta = 0; delta < 2; ++delta) {
      gasDuty = 946;
      turnDuty = 946 + delta;
      writeOutputs();
      TCNT1 = 0;
      TIMER1_COMPA_vect();
      TCNT1 = rover::dutyTicks(turnDuty) + 20;
      TIMER1_COMPB_vect();
      assert(!high(THROTTLE_PIN) && !high(STEERING_PIN));
      assert(!(TIMSK1 & _BV(OCIE1B)));
    }
  }
  // Exercise actual serial command dispatch and nonblocking loop, including
  // output synchronization, steering during braking, and immediate STOP.
  throttle.raw(rover::THROTTLE_NEUTRAL);
  fakeMillis = 0;
  send("gas 14");
  send("gas -60");
  assert(throttle.phase() == rover::Throttle::BRAKING);
  fakeMillis = 500;
  loop();
  assert(gasDuty == rover::THROTTLE_NEUTRAL);
  send("turn 50");
  fakeMillis = 1500;
  loop();
  assert(gasDuty == rover::throttleDuty(-60));
  assert(turnDuty == rover::steeringDuty(ROVER_INVERT_STEERING ? -50 : 50));
  send("gas 14");
  send("gas -60");
  send("stop");
  fakeMillis += 2000;
  loop();
  assert(gasDuty == rover::THROTTLE_NEUTRAL);
  assert(turnDuty == rover::STEERING_NEUTRAL);
  send("duty gas 8.26");
  assert(!throttle.transitioning() && gasDuty == 826);

  // Run the included route through its reverse step. The handshake adds
  // 1500 ms; all 4000 ms of the reverse movement must then be preserved.
  fakeMillis = 10000;
  send("run");
  fakeMillis = 15000; loop();
  fakeMillis = 15500; loop();
  fakeMillis = 16500; loop();
  fakeMillis = 18500; loop();
  assert(sequence.index() == 4 && throttle.transitioning());
  fakeMillis = 19000; loop();
  assert(gasDuty == rover::THROTTLE_NEUTRAL);
  fakeMillis = 20000; loop();
  assert(gasDuty == rover::throttleDuty(-15));
  fakeMillis = 23999; loop();
  assert(sequence.index() == 4);
  fakeMillis = 24000; loop();
  assert(sequence.index() == 5 && gasDuty == rover::THROTTLE_NEUTRAL);
  // Sensor driver: calibrate known stationary bias, integrate fresh gyro data,
  // reject a sample gap, and recover via a new calibration.
  fakeMillis=0; Wire.present=true;
  Wire.bytes[12]=0; Wire.bytes[13]=131; // +1 deg/s stationary gyro bias.
  imu.begin();
  for (int i=1;i<=200;++i) { fakeMillis=i*10; imu.update(fakeMillis); }
  assert(imu.ready && !imu.calibrating && !imu.fault);
  assert(fabs(imu.yaw)<.001f && fabs(imu.speed)<.001f);
  Wire.bytes[12]=0x05; Wire.bytes[13]=0x1E; // 1310 raw = +10 deg/s.
  for (int i=201;i<=300;++i) { fakeMillis=i*10; imu.update(fakeMillis); }
  assert(fabs(imu.yaw-9*ROVER_GYRO_YAW_SIGN)<.01f); // Bias removed before sign.
  fakeMillis+=60; imu.update(fakeMillis);
  assert(imu.fault && !imu.ready && imu.error==Mpu6500::SAMPLE_GAP && imu.sampleGapMs==60);
  Wire.bytes[12]=Wire.bytes[13]=0;
  imu.begin();
  for (int i=1;i<=200;++i) { fakeMillis+=10; imu.update(fakeMillis); }
  assert(imu.ready && imu.error==Mpu6500::NONE);
  if (ROVER_ENABLE_IMU) {
    // Exercise serial dispatch and completion with a calibrated sensor.
    send("gas 20");
    send("angle 0 -100 30");
    assert(gasDuty==rover::throttleDuty(20));
    send("stop");
    send("angle 15 -100 30");
    assert(motion.active);
    imu.yaw=-30;
    loop();
    assert(!motion.active && gasDuty==rover::THROTTLE_NEUTRAL);
    send("yturn 15 -100");
    assert(motion.active);
    send("stop");
    assert(!motion.active && gasDuty==rover::THROTTLE_NEUTRAL);
    send("speed 30 0.5"); // Experimental mode is off by default.
    assert(!motion.active && gasDuty==rover::THROTTLE_NEUTRAL);
    const rover::Step sensorRoute[]={rover::Turn(15,-100,30),{20,0,1000}};
    sequence=rover::Sequence(sensorRoute,2);
    imu.yaw=0;
    send("run");
    assert(sequence.running() && motion.active && sequence.index()==0);
    imu.yaw=-29; loop();
    assert(sequence.index()==0);
    imu.yaw=-30; loop();
    assert(sequence.index()==1 && !motion.active && gasDuty==rover::throttleDuty(20));
    send("stop");
    send("angle 15 -100 30");
    assert(motion.active);
  }
  Wire.present=false;
  fakeMillis+=10; imu.update(fakeMillis);
  assert(imu.fault && !imu.ready && imu.error==Mpu6500::STATUS_READ);
  if (ROVER_ENABLE_IMU) {
    loop();
    assert(!motion.active && gasDuty==rover::THROTTLE_NEUTRAL);
  }

  imu.begin();
  assert(imu.error==Mpu6500::NO_DEVICE);
  Wire.present=true;
  imu.begin();
  // Stable measured offsets must calibrate even when they exceed 5 dps.
  const float offsets[3]={13.37f,2.39f,-2.20f};
  for (int axis=0;axis<3;++axis) {
    int16_t raw=int16_t(offsets[axis]*131);
    Wire.bytes[8+2*axis]=uint16_t(raw)>>8;
    Wire.bytes[9+2*axis]=uint16_t(raw)&255;
  }
  for (int i=0;i<200;++i) {fakeMillis+=10; imu.update(fakeMillis);}
  assert(imu.ready && !imu.fault);
  for (int axis=0;axis<3;++axis) assert(fabs(imu.gyroBias(axis)-offsets[axis])<.01f);
  for (int i=0;i<100;++i) {fakeMillis+=10; imu.update(fakeMillis);}
  assert(fabs(imu.yaw)<.001f); // Stable Z bias removed for a full second.
  imu.begin();
  // Variable angular rate is still rejected, even around a large offset.
  for (int i=0;i<200;++i) {
    int16_t raw=int16_t((13.37f+(i%2 ? 1 : -1))*131);
    Wire.bytes[8]=uint16_t(raw)>>8; Wire.bytes[9]=uint16_t(raw)&255;
    fakeMillis+=10; imu.update(fakeMillis);
  }
  assert(imu.error==Mpu6500::CAL_GYRO_NOISE);
  imu.begin();
  for (int axis=0;axis<3;++axis) Wire.bytes[8+2*axis]=Wire.bytes[9+2*axis]=0;

  Wire.bytes[4]=Wire.bytes[5]=Wire.bytes[13]=0; // No gravity: accel check fails.
  fakeMillis+=10; imu.update(fakeMillis);
  assert(imu.error==Mpu6500::CAL_MOVING);
  assert(imu.accel[2]==0 && imu.gyro[2]==0);
  Wire.bytes[4]=0x40;
  fakeMillis+=10; imu.update(fakeMillis);
  assert(imu.accel[2]==0); // Fault preserves the rejected sample.
  send("status");

#if ROVER_ENABLE_DISPLAY
  bool motorBefore[2]={high(THROTTLE_PIN), high(STEERING_PIN)};
  turnDisplay.begin();
  assert(OCR2A==249 && OCR2B==16 && (TIMSK2 & _BV(OCIE2A)) && (TIMSK2 & _BV(OCIE2B)));
  turnDisplay.show(180,true,true);
  const uint8_t expected[4]={0,0x06,0x7f,0x3f};
  for (int digit=0;digit<4;++digit) {
    TIMER2_COMPA_vect();
    for (int i=0;i<4;++i) assert(high(DISPLAY_PINS[7+i])==!bool(ROVER_DISPLAY_NPN));
    TIMER2_COMPB_vect();
    for (int i=0;i<4;++i) assert(high(DISPLAY_PINS[7+i])==bool(ROVER_DISPLAY_NPN ? (i==digit && expected[digit]!=0) : !(i==digit && expected[digit]!=0)));
    for (int i=0;i<7;++i) assert(high(DISPLAY_PINS[i])==bool(expected[digit] & (1<<i)));
  }
  assert(high(THROTTLE_PIN)==motorBefore[0] && high(STEERING_PIN)==motorBefore[1]);
  const uint8_t zero[4]={0,0,0,0x3f};
  turnDisplay.show(0,true,true); checkDisplay(zero);
  const uint8_t allEight[4]={0x7f,0x7f,0x7f,0x7f};
  turnDisplay.show(8888,true,true); checkDisplay(allEight);
  turnDisplay.show(0,true,false);
  for (int digit=0;digit<4;++digit) {
    TIMER2_COMPA_vect();
    TIMER2_COMPB_vect();
    assert(high(DISPLAY_PINS[7+digit])==bool(ROVER_DISPLAY_NPN));
    assert(high(DISPLAY_PINS[6])); // Fault dashes.
    assert(!high(DISPLAY_PINS[0]));
  }
#if ROVER_ENABLE_IMU
  // Real command -> IMU yaw -> loop -> display -> multiplex GPIO integration.
  Wire.present=true;
  for (int i=0;i<14;++i) Wire.bytes[i]=0;
  Wire.bytes[4]=0x40;
  imu.begin();
  for (int i=0;i<200;++i) {fakeMillis+=10; imu.update(fakeMillis);}
  assert(imu.ready);
  send("angle 14 -100 90"); loop(); checkDisplay(zero);
  imu.yaw=-45; loop();
  const uint8_t fortyFive[4]={0,0,0x66,0x6d}; checkDisplay(fortyFive);
  imu.yaw=-90; loop();
  const uint8_t ninety[4]={0,0,0x6f,0x3f}; checkDisplay(ninety);
  assert(!motion.active && gasDuty==rover::THROTTLE_NEUTRAL);
  loop(); checkDisplay(ninety); // Retained after completion.
  send("angle 14 100 90"); loop(); checkDisplay(zero); // New origin.
  imu.yaw=-91; loop();
  const uint8_t minusOne[4]={0,0,0x40,0x06}; checkDisplay(minusOne);
  Wire.present=false; fakeMillis+=10; loop();
  const uint8_t dashes[4]={0x40,0x40,0x40,0x40}; checkDisplay(dashes);
#endif
#endif

  // Distinguish a short burst, a timeout, and a register-address NACK.
  for (int failure=0;failure<3;++failure) {
    Wire.present=true; Wire.failAtReg=255;
    Wire.shortCount=-1; Wire.failTxCode=0; Wire.injectTimeout=false;
    for (int i=0;i<14;++i) Wire.bytes[i]=0;
    Wire.bytes[4]=0x40;
    Mpu6500 probe; probe.begin();
    for (int i=0;i<200;++i) {fakeMillis+=10; probe.update(fakeMillis);}
    assert(probe.ready);
    Wire.failAtReg=0x3b;
    if (failure==0) Wire.shortCount=5;
    if (failure==1) {Wire.shortCount=0; Wire.injectTimeout=true;}
    if (failure==2) Wire.failTxCode=2;
    fakeMillis+=10; probe.update(fakeMillis);
    assert(probe.error==Mpu6500::DATA_READ && !probe.ready);
    assert(probe.i2cAddress==0x68 && probe.i2cRegister==0x3b && probe.i2cRequested==14);
    assert(probe.i2cReceived==(failure==0 ? 5 : 0));
    assert(probe.i2cTxStatus==(failure==2 ? 2 : 0));
    assert(probe.i2cTimeout==(failure==1));
    Wire.failAtReg=255; fakeMillis+=10; probe.update(fakeMillis);
    assert(probe.error==Mpu6500::DATA_READ && probe.i2cRegister==0x3b); // Latched.
  }

#if ROVER_ENABLE_IMU && ROVER_ENABLE_DISPLAY
  // A stationary, healthy sensor must trigger the no-progress stop and queue
  // neutral pulses, not hold drive indefinitely while waiting for 90 degrees.
  Wire.present=true; Wire.failAtReg=255; Wire.shortCount=-1;
  Wire.failTxCode=0; Wire.injectTimeout=false;
  for (int i=0;i<14;++i) Wire.bytes[i]=0;
  Wire.bytes[4]=0x40;
  imu.begin();
  for (int i=0;i<200;++i) {fakeMillis+=10; imu.update(fakeMillis);}
  assert(imu.ready);
  send("angle 15 50 90");
  for (int i=0;i<300;++i) {fakeMillis+=10; loop();}
  assert(!motion.active && motion.failure==rover::MotionControl::NO_PROGRESS);
  assert(gasDuty==rover::THROTTLE_NEUTRAL && turnDuty==rover::STEERING_NEUTRAL);
  assert(requestedGasTicks==rover::dutyTicks(rover::THROTTLE_NEUTRAL));
  assert(requestedTurnTicks==rover::dutyTicks(rover::STEERING_NEUTRAL));
#endif

  // Same raw +Z rotation, opposite mounting signs: only the correctly mapped
  // right-positive yaw should satisfy a requested right turn (never abs(yaw)).
  Wire.present=true; Wire.failAtReg=255; Wire.shortCount=-1;
  Wire.failTxCode=0; Wire.injectTimeout=false;
  for (int i=0;i<14;++i) Wire.bytes[i]=0;
  Wire.bytes[4]=0x40; Wire.bytes[13]=131; // +1 dps calibration offset.
  Mpu6500 positive(1), negative(-1);
  positive.begin(); negative.begin();
  for(int i=0;i<200;++i) {
    fakeMillis+=10; positive.update(fakeMillis); negative.update(fakeMillis);
  }
  assert(positive.ready && negative.ready);
  Wire.bytes[12]=0x05; Wire.bytes[13]=0x1e; // +10 raw, +9 corrected dps.
  rover::MotionControl rightTurn, wrongSign;
  assert(rightTurn.start(rover::Turn(15,50,8),fakeMillis,positive.yaw,true,false));
  assert(wrongSign.start(rover::Turn(15,50,8),fakeMillis,negative.yaw,true,false));
  for(int i=0;i<100;++i) {
    fakeMillis+=10; positive.update(fakeMillis); negative.update(fakeMillis);
    rightTurn.update(fakeMillis,positive.yaw,0,true,false);
    wrongSign.update(fakeMillis,negative.yaw,0,true,false);
  }
  assert(!rightTurn.active && !rightTurn.failed && rightTurn.turnedDegrees>=8);
  assert(wrongSign.active && wrongSign.turnedDegrees<0);
  assert(fabs(positive.yaw-9)<.01f && fabs(negative.yaw+9)<.01f);

  // Manual steering and route/motion steering use the same logical mapping;
  // raw duty remains a physical signal test even with inversion enabled.
  send("turn 50");
  assert(turnDuty==rover::steeringDuty(ROVER_INVERT_STEERING ? -50 : 50));
  movement(15,50);
  assert(turnDuty==rover::steeringDuty(ROVER_INVERT_STEERING ? -50 : 50));
  send("duty turn 6.37"); assert(turnDuty==637);

  imu.calibrating=false;
  bootTime=0;
  fakeMillis=6000;
  Wire.report=1;
  send("run");
  send("follow");
  assert(!sequence.running() && gasDuty==rover::THROTTLE_NEUTRAL);
  assert(follower.active==IR_BUS_AVAILABLE);
  if (IR_BUS_AVAILABLE) {
    for (int i=1;i<=3;i++) {
      Wire.report=(i<<2)|i;
      fakeMillis+=20; loop();
      int steering=i==1 ? -40 : i==2 ? 40 : 0;
      assert(gasDuty==rover::throttleDuty(15));
      assert(turnDuty==rover::steeringDuty(ROVER_INVERT_STEERING ? -steering : steering));
    }
    send("status"); assert(follower.active);
    send("turn 20"); assert(!follower.active && gasDuty==rover::THROTTLE_NEUTRAL);
    for (int failure=0;failure<7;failure++) {
      Wire.report=1; Wire.corrupt=false;
      send("follow 1");
      Wire.report=5; fakeMillis+=20; loop();
      assert(follower.active && gasDuty==rover::throttleDuty(15));
      if (failure==0) send("stop");
      if (failure==1) Wire.report=-1;
      if (failure==2) Wire.corrupt=true;
      if (failure==3) Wire.report=0;
      if (failure==4) fakeMillis+=60; // frozen heartbeat
      if (failure==5) send("irtest");
      if (failure==6) {
        for(int j=0;j<48;j++) {Wire.report=(Wire.report+4)&255; fakeMillis+=20; loop();}
        assert(follower.active);
      }
      fakeMillis+=20; loop();
      assert(!follower.active && gasDuty==rover::THROTTLE_NEUTRAL &&
             turnDuty==rover::STEERING_NEUTRAL);
    }
    send("follow 31"); assert(!follower.active);
  }

}
"""

with tempfile.TemporaryDirectory(prefix="rover-output-test-") as directory:
    tmp = Path(directory)
    (tmp / "avr").mkdir()
    (tmp / "util").mkdir()
    (tmp / "Arduino.h").write_text(ARDUINO)
    (tmp / "Wire.h").write_text(r"""
#pragma once
#define WIRE_HAS_TIMEOUT 1
struct FakeWire {
 int report=-1;
 bool irRead=false, corrupt=false;
 bool present=false;
 int shortCount=-1;
 uint8_t failAtReg=255, failTxCode=0;
 bool injectTimeout=false, timeout=false;
 uint8_t bytes[14]={0,0,0,0,0x40,0,0,0,0,0,0,0,0,0};
 uint8_t reg=0, written=0, offset=0, address=0;
 void begin() {} void setClock(long) {} void setWireTimeout(long,bool) {timeout=false;}
 void clearWireTimeoutFlag() {timeout=false;}
 bool getWireTimeoutFlag() {return timeout;}
 void beginTransmission(uint8_t a) {address=a; written=0;}
 void write(uint8_t b) {if (!written++) reg=b;}
 uint8_t endTransmission(bool=true) {
   if (!present || address!=0x68) return 4;
   if (reg==failAtReg && failTxCode) {timeout=injectTimeout; return failTxCode;}
   return 0;
 }
 uint8_t requestFrom(uint8_t target,uint8_t n,uint8_t) {
   irRead=target==0x32;
   if (irRead) {offset=0; return report<0 ? 0 : 2;}
   offset=0;
   if (reg==failAtReg) {
     timeout=injectTimeout;
     if (shortCount>=0) return shortCount;
   }
   return present ? n : 0;
 }
 int read() {
   if (irRead) return offset++ ? uint8_t(~report)^corrupt : report;
   if (reg==0x75) return 0x70;
   if (reg==0x3A) return 1;
   return bytes[offset++ % 14];
 }
};
static FakeWire Wire;
""")
    (tmp / "avr/io.h").write_text('#include "Arduino.h"\n')
    (tmp / "avr/interrupt.h").write_text('#define ISR(vector) void vector()\n')
    (tmp / "util/atomic.h").write_text(
        '#define ATOMIC_RESTORESTATE 0\n'
        '#define ATOMIC_BLOCK(mode) for (bool once = true; once; once = false)\n'
    )
    (tmp / "test.cpp").write_text(HARNESS)
    for gas, turn in [(9, 10), (10, 9), (4, 7), (2, 14), (14, 19), (9, 4), (7, 8), (8, 11), (11, 8), (10, 8)]:
        command = [
            'g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
            f'-DROVER_ENABLE_IMU={1 if gas in (7,8) else 0}', f'-DROVER_GYRO_YAW_SIGN={-1 if gas in (8,10) else 1}', f'-DROVER_INVERT_STEERING={1 if gas in (8,10) else 0}', f'-DROVER_ENABLE_DISPLAY={1 if gas in (8,11) else 0}', f'-DROVER_DISPLAY_NPN={1 if gas==11 else 0}', '-D__AVR_ATmega328P__', '-DF_CPU=16000000UL',
            f'-DTHROTTLE_PIN={gas}', f'-DSTEERING_PIN={turn}',
            '-I' + str(tmp), '-I' + str(ROOT / 'RoverController'),
            str(tmp / 'test.cpp'), '-o', str(tmp / 'test'),
        ]
        subprocess.run(command, check=True)
        subprocess.run([str(tmp / 'test')], check=True)
        print(f'PASS: throttle={gas}, steering={turn}')
    command[command.index('-DROVER_ENABLE_IMU=0')]='-DROVER_ENABLE_IMU=1'
    command[command.index('-DROVER_ENABLE_DISPLAY=0')]='-DROVER_ENABLE_DISPLAY=1'
    for gas, turn in [(0, 10), (9, 1), (20, 10), (9, 9), (18, 10), (2, 11), (8, 14)]:
        command[command.index(next(x for x in command if x.startswith('-DTHROTTLE_PIN=')))] = f'-DTHROTTLE_PIN={gas}'
        command[command.index(next(x for x in command if x.startswith('-DSTEERING_PIN=')))] = f'-DSTEERING_PIN={turn}'
        result = subprocess.run(command, capture_output=True, text=True)
        assert result.returncode != 0 and 'static assertion failed' in result.stderr
        print(f'PASS: rejected invalid pins {gas}, {turn}')

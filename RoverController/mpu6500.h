#ifndef ROVER_MPU6500_H
#define ROVER_MPU6500_H
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
// Mount flat: X forward, Y left, Z up. Configure yaw polarity in the sketch.
// Calibration removes raw gyro bias before applying the yaw sign.
class Mpu6500 {
 public:
  explicit Mpu6500(float yawSign=-1.0f) : yawSign_(yawSign) {}
  enum Failure { NONE, NO_DEVICE, RESET_WRITE, CONFIG_WRITE, STATUS_READ,
                 DATA_READ, NO_SAMPLES, SAMPLE_GAP, SATURATED, CAL_MOVING,
                 CAL_GYRO_NOISE, CAL_ACCEL_NOISE };
  Failure error=NONE;
  // Frozen with the first latched fault; no extra I2C transactions for status.
  uint8_t i2cAddress=0, i2cRegister=0, i2cTxStatus=0, i2cRequested=0, i2cReceived=0;
  bool i2cTimeout=false;
  uint32_t sampleGapMs=0;
  bool ready=false, calibrating=false, fault=false;
  float yaw=0, speed=0, pitch=0, temperature=0;
  float accel[3]={}, gyro[3]={};
  void begin() {
    ready=false; calibrating=false; fault=false; error=NONE; sampleGapMs=0;
    Wire.begin(); Wire.setClock(100000);
    Wire.setWireTimeout(3000,true);
    uint8_t id;
    for (address_=0x68; address_<=0x69; ++address_)
      if (read(0x75,&id,1) && id==0x70) break;
    if (address_>0x69) { fail(NO_DEVICE); return; }
    if (!write(0x6B,0x80)) { fail(RESET_WRITE); return; }
    delay(100);
    if (!write(0x6B,1) || !write(0x6C,0) || !write(0x1A,3) ||
        !write(0x19,9) || !write(0x1B,0) || !write(0x1C,0) || !write(0x1D,3)) {
      fail(CONFIG_WRITE); return;
    }
    delay(100); calibrate();
  }
  void calibrate() {
    ready=false; calibrating=true; fault=false; error=NONE; sampleGapMs=0; count_=0;
    for (uint8_t i=0;i<3;++i) { sum_[i]=0; squares_[i]=0; bias_[i]=0; }
    accelSum_=accelSquares_=0;
    yaw=speed=0; last_=lastSample_=millis();
  }
  float gyroBias(uint8_t axis) const { return bias_[axis]; }
  bool fresh(uint32_t now) const { return ready && !fault && uint32_t(now-lastSample_)<100; }
  void update(uint32_t now) {
    if (fault || uint32_t(now-last_)<10) return;
    float dt=uint32_t(now-last_)*.001f; last_=now;
    uint8_t status;
    if (!read(0x3A,&status,1)) { fail(STATUS_READ); return; }
    if (!(status&1)) {
      if (uint32_t(now-lastSample_)>=100) fail(NO_SAMPLES);
      return;
    }
    // Integrate using time between actual fresh samples, not polling time.
    sampleGapMs=uint32_t(now-lastSample_);
    dt=sampleGapMs*.001f; lastSample_=now;
    uint8_t b[14];
    if (!read(0x3B,b,14)) { fail(DATA_READ); return; }
    if (ready && dt>.05f) { fail(SAMPLE_GAP); return; }
    for (uint8_t i=0;i<3;++i) {
      int16_t a=be(b+2*i), g=be(b+8+2*i);
      if (a>32000 || a< -32000 || g>32000 || g< -32000) { fail(SATURATED); return; }
      accel[i]=a/16384.0f; gyro[i]=g/131.0f;
    }
    temperature=be(b+6)/333.87f+21;
    float accPitch=atan2f(-accel[0],sqrtf(accel[1]*accel[1]+accel[2]*accel[2]));
    if (calibrating) {
      float norm=sqrtf(accel[0]*accel[0]+accel[1]*accel[1]+accel[2]*accel[2]);
      if (fabsf(norm-1)>.15f) { fail(CAL_MOVING); return; }
      // Welford mean/variance: a stable nonzero rate can be stationary bias.
      // Physical stillness is a prerequisite; constant rotation is unobservable
      // as motion from gyro variance alone and would be calibrated out.
      for (uint8_t i=0;i<3;++i) {
        float delta=gyro[i]-sum_[i];
        sum_[i]+=delta/(count_+1);
        squares_[i]+=delta*(gyro[i]-sum_[i]);
      }
      accelSum_+=norm; accelSquares_+=norm*norm;
      if (++count_==200) {
        for (uint8_t i=0;i<3;++i) {
          if (squares_[i]/199>.1f) { fail(CAL_GYRO_NOISE); return; }
        }
        if (accelSquares_/200-powf(accelSum_/200,2)>.0025f) { fail(CAL_ACCEL_NOISE); return; }
        for (uint8_t i=0;i<3;++i) bias_[i]=sum_[i];
        pitch=accPitch; ready=true; calibrating=false; yaw=speed=0;
      }
      return;
    }
    if (!ready) return;
    yaw+=yawSign_*(gyro[2]-bias_[2])*dt;
    // Complementary pitch estimate for approximate gravity removal. This is
    // NOT an independent speed measurement and drifts under real driving.
    pitch=.98f*(pitch+(gyro[1]-bias_[1])*.017453293f*dt)+.02f*accPitch;
    float forward=(accel[0]+sinf(pitch))*9.80665f;
    speed+=forward*dt;
  }
 private:
  float yawSign_;
  uint8_t address_=0x68;
  uint16_t count_=0;
  uint32_t last_=0,lastSample_=0;
  float sum_[3]={},squares_[3]={},bias_[3]={},accelSum_=0,accelSquares_=0;
  void fail(Failure why) { ready=false; calibrating=false; fault=true; error=why; }
  static int16_t be(const uint8_t* p) { return int16_t(uint16_t(p[0])<<8|p[1]); }
  void transaction(uint8_t reg, uint8_t requested) {
    i2cAddress=address_; i2cRegister=reg; i2cTxStatus=0;
    i2cRequested=requested; i2cReceived=0; i2cTimeout=false;
    Wire.clearWireTimeoutFlag();
  }
  bool write(uint8_t reg,uint8_t value) {
    transaction(reg,0);
    Wire.beginTransmission(address_); Wire.write(reg); Wire.write(value);
    i2cTxStatus=Wire.endTransmission();
    i2cTimeout=Wire.getWireTimeoutFlag();
    return i2cTxStatus==0 && !i2cTimeout;
  }
  bool read(uint8_t reg,uint8_t* data,uint8_t n) {
    transaction(reg,n);
    Wire.beginTransmission(address_); Wire.write(reg);
    i2cTxStatus=Wire.endTransmission(false);
    i2cTimeout=Wire.getWireTimeoutFlag();
    if (i2cTxStatus!=0 || i2cTimeout) return false;
    i2cReceived=Wire.requestFrom(address_,n,uint8_t(true));
    i2cTimeout=Wire.getWireTimeoutFlag();
    if (i2cReceived!=n || i2cTimeout) return false;
    for (uint8_t i=0;i<n;++i) data[i]=Wire.read();
    return true;
  }
};
#endif

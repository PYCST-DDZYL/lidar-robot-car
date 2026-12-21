// MPU6050 (or 6500/9250) gyro on I2C: SDA GPIO5, SCL GPIO6, VCC 3V3.
// Integrates the Z-axis rate into a heading (deg, counter-clockwise +, same
// convention as scanmatch.h). Module flat, parts facing up.
//
// Bias: averaged for ~1.5 s at boot, retried (up to ~6 s) while the readings
// say the car is being moved. Then, whenever the car is stopped and the
// LiDAR sees no turn over 1 s (or, without LiDAR, the readings are steady), the
// bias is set again from that second. Recorded 2026-12-20: a boot while the
// car was being put down gave a bias 38 deg/s off, so the heading ran away
// and keep-straight steered the car in circles; this re-zero fixes that the
// first time the car stands still.
#pragma once
#include <Arduino.h>
#include <Wire.h>

#ifndef GYRO_SIGN
#define GYRO_SIGN 1  // -1 if the module is mounted upside down
#endif

class Gyro {
 public:
  bool present = false;
  float heading = 0;   // deg, CCW +
  float rate = 0;      // deg/s, bias removed
  float bias = 0;      // raw deg/s at rest
  uint8_t whoami = 0;
  uint32_t errors = 0;

  bool begin(int sda = 5, int scl = 6) {
    Wire.begin(sda, scl, 400000);
    for (uint8_t a : {0x68, 0x69}) {
      uint8_t w;
      if (readReg(a, 0x75, &w, 1)) { addr = a; whoami = w; present = true; break; }
    }
    if (!present) return false;
    writeReg(0x6B, 0x80); delay(100);      // reset
    writeReg(0x6B, 0x01);                  // wake, clock = gyro X PLL
    writeReg(0x1A, 0x03);                  // digital low-pass ~44 Hz
    writeReg(0x1B, 0x08);                  // +-500 deg/s -> 65.5 LSB per deg/s
    delay(50);
    // bias while standing still; again if it was being moved
    for (int tryNo = 0; tryNo < 4; tryNo++) {
      float sum = 0, sum2 = 0; int n = 0;
      for (int i = 0; i < 300; i++) { float r; if (readRate(r)) { sum += r; sum2 += r * r; n++; } delay(5); }
      bias = n ? sum / n : 0;
      bootSpread = n ? sqrtf(fmaxf(0, sum2 / n - bias * bias)) : 99;
      if (bootSpread < STEADY) break;
    }
    lastUs = micros();
    return true;
  }

  float bootSpread = 0;     // deg/s spread of the boot readings (still: ~0.1)
  float spread = 0;         // same, over the last second parked
  uint32_t rezeros = 0;     // times the bias was set again while stopped
  static constexpr float STEADY = 0.6f;  // deg/s spread: below this the car is standing still

  // Call often (>= 100 Hz). stopped = car not commanded to move. lidarOk /
  // lidarHeading: a second opinion on whether it really stands still. Parked,
  // the LiDAR heading jitters ~0.5 deg from turn to turn, so only its change
  // over the whole second counts, not turn by turn.
  void update(bool stopped, bool lidarOk = false, float lidarHeading = 0) {
    if (!present) return;
    unsigned long now = micros();
    if (now - lastUs < 4000) return;  // ~250 Hz max
    float dt = (now - lastUs) * 1e-6f;
    lastUs = now;
    float r;
    if (!readRate(r)) { errors++; return; }
    rate = r - bias;
    if (!stopped) { winN = 0; stopUs = now; }
    else if (now - stopUs > 300000UL) {  // coasting is over
      if (winN == 0) { winStart = now; winSum = winSum2 = 0; winLidar = lidarOk; winH = lidarHeading; }
      winSum += r; winSum2 += r * r; winN++;
      if (!lidarOk) winLidar = false;
      if (now - winStart > 1000000UL) {
        float m = winSum / winN;
        spread = sqrtf(fmaxf(0, winSum2 / winN - m * m));
        bool still = winLidar ? fabsf(lidarHeading - winH) < 2.0f && spread < 5 : spread < STEADY;
        if (still && winN > 50) { bias = m; rate = r - bias; rezeros++; }
        winN = 0;
      }
    }
    if (stopped && fabsf(rate) < 0.3f) return;  // don't let noise creep in while parked
    heading += rate * dt;
  }

 private:
  uint8_t addr = 0x68;
  unsigned long lastUs = 0, winStart = 0, stopUs = 0;
  float winSum = 0, winSum2 = 0, winH = 0;
  bool winLidar = false;
  int winN = 0;

  bool readRate(float &dps) {
    uint8_t b[2];
    if (!readReg(addr, 0x47, b, 2)) return false;  // GYRO_ZOUT_H/L
    int16_t raw = (int16_t)((b[0] << 8) | b[1]);
    dps = GYRO_SIGN * raw / 65.5f;
    return true;
  }
  bool writeReg(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(addr); Wire.write(reg); Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  static bool readReg(uint8_t a, uint8_t reg, uint8_t *buf, int n) {
    Wire.beginTransmission(a); Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)a, n) != n) return false;
    for (int i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
  }
};

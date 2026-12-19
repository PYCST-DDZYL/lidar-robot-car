// MPU6050 (or 6500/9250) gyro on I2C: SDA GPIO8, SCL GPIO9, VCC 3V3.
// Integrates the Z-axis rate into a heading (deg, counter-clockwise +, same
// convention as scanmatch.h). Module flat, parts facing up.
//
// Bias: averaged for ~1.5 s at boot (car standing still), then kept up to
// date whenever the car is stopped and barely turning.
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

  bool begin(int sda = 8, int scl = 9) {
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
    // bias while standing still
    float sum = 0; int n = 0;
    for (int i = 0; i < 300; i++) { float r; if (readRate(r)) { sum += r; n++; } delay(5); }
    bias = n ? sum / n : 0;
    lastUs = micros();
    return true;
  }

  // Call often (>= 100 Hz). stopped = car not commanded to move.
  void update(bool stopped) {
    if (!present) return;
    unsigned long now = micros();
    if (now - lastUs < 4000) return;  // ~250 Hz max
    float dt = (now - lastUs) * 1e-6f;
    lastUs = now;
    float r;
    if (!readRate(r)) { errors++; return; }
    rate = r - bias;
    if (stopped && fabsf(rate) < 1.5f) { bias += 0.002f * (r - bias); rate = r - bias; }  // slow re-zero
    if (stopped && fabsf(rate) < 0.3f) return;  // don't let noise creep in while parked
    heading += rate * dt;
  }

 private:
  uint8_t addr = 0x68;
  unsigned long lastUs = 0;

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

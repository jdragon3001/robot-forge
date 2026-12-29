// MPU-6050, 6500 or 9250 on I2C. 44 Hz low-pass, 4 g, 500 deg/s.
#pragma once
#include <Wire.h>
#include "brain.h"
static uint8_t s_imu = 0x68; static bool s_imu_ok = false; static int s_imu_bad = 0;

static bool imu_reg(uint8_t r, uint8_t v) { Wire.beginTransmission(s_imu); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
static bool imu_begin() {
  for (uint8_t a : {0x68, 0x69}) {
    s_imu = a;
    if (imu_reg(0x6B, 1) && imu_reg(0x1A, 3) && imu_reg(0x1B, 0x08) && imu_reg(0x1C, 0x08)) { imu_reg(0x1D, 3); s_imu_bad = 0; return s_imu_ok = true; }
  }
  return s_imu_ok = false;
}
static bool imu_read(Sense &s) {                       // about 0.5 ms at 400 kHz
  static int again = 0; static Sense last = {};
  if (!s_imu_ok) { if (++again % 100 == 0) imu_begin(); return s.imu = false; }
  Wire.beginTransmission(s_imu); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(s_imu, (uint8_t)14) != 14) {   // a loose wire: hold for 5 ticks, then go without
    if (++s_imu_bad > 5) s_imu_ok = false;
    memcpy(s.acc, last.acc, sizeof s.acc); memcpy(s.gyro, last.gyro, sizeof s.gyro); return s.imu = s_imu_ok;
  }
  int16_t v[7]; for (int i = 0; i < 7; i++) { int hi = Wire.read(); v[i] = (int16_t)(hi << 8 | Wire.read()); }
  for (int i = 0; i < 3; i++) { s.acc[i] = v[i] * (4 * G0 / 32768); s.gyro[i] = v[i + 4] * (500 / RAD / 32768); }
  last = s; s_imu_bad = 0; return s.imu = true;
}

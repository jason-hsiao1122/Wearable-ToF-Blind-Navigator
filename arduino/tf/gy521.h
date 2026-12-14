#pragma once

// GY-521 (MPU-6050) mounted on the FIXED device base (decision 2026-12-04: moved off the tilt carrier).
// The whole device is worn on the head, so this IMU measures head motion.
// Wiring as arduino/esp32_gy521_readout: SDA=GPIO4, SCL=GPIO5, AD0=GND (0x68).
// Output is in the base frame used by body_pose.h: +x forward (beam at phi = 0), +y left, +z up.
// AXIS_MAP / AXIS_SIGN must match how the board is glued to the base; check with the `pose`
// command (flat and still: accel ~ (0, 0, +1) g; nose down: pitch negative).

#include <Arduino.h>
#include <Wire.h>

namespace Gy521 {
constexpr int SDA_PIN = 4;
constexpr int SCL_PIN = 5;
constexpr uint8_t ADDRESS = 0x68;
constexpr uint32_t I2C_HZ = 400000;
// Base axis i = AXIS_SIGN[i] * chip axis AXIS_MAP[i]. Default: chip X forward, Y left, Z up.
constexpr uint8_t AXIS_MAP[3] = {0, 1, 2};
constexpr int8_t AXIS_SIGN[3] = {1, 1, 1};
constexpr float GYRO_LSB_PER_DPS = 32.8f;  // +/-1000 deg/s full scale (register 0x1B = 0x10)

struct Sample {
  float accelG[3];
  float gyroDps[3];
};

inline bool readRegisters(uint8_t reg, uint8_t* data, size_t count) {
  Wire.beginTransmission(ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(ADDRESS, count, true) != count) return false;
  for (size_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

inline bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

inline bool begin() {
  if (!Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ)) return false;
  Wire.setTimeOut(5);
  uint8_t id = 0;
  if (!readRegisters(0x75, &id, 1) || id != 0x68 || !writeRegister(0x6B, 0x01)) return false;
  delay(100);
  // DLPF 44 Hz, 200 Hz output, +/-2 g, +/-1000 deg/s. Head-worn: quick head turns reach 300+ deg/s,
  // which would saturate the +/-250 deg/s range used by the calibration sketches.
  return writeRegister(0x1A, 0x03) && writeRegister(0x19, 4) && writeRegister(0x1B, 0x10) && writeRegister(0x1C, 0);
}

// accelOffsetG: level calibration (`level` command) subtracted in the base frame.
inline bool read(Sample& s, const float accelOffsetG[3]) {
  uint8_t d[14];
  if (!readRegisters(0x3B, d, sizeof(d))) return false;
  float a[3], g[3];
  for (int i = 0; i < 3; ++i) {
    a[i] = int16_t((uint16_t(d[2 * i]) << 8) | d[2 * i + 1]) / 16384.0f;
    g[i] = int16_t((uint16_t(d[8 + 2 * i]) << 8) | d[9 + 2 * i]) / GYRO_LSB_PER_DPS;
  }
  for (int i = 0; i < 3; ++i) {
    s.accelG[i] = AXIS_SIGN[i] * a[AXIS_MAP[i]] - accelOffsetG[i];
    s.gyroDps[i] = AXIS_SIGN[i] * g[AXIS_MAP[i]];
  }
  return true;
}
}  // namespace Gy521

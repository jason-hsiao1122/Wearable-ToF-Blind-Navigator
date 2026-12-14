#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ESP32 Dev Module: SDA=GPIO4, SCL=GPIO5, AD0=GND. Serial: 115200 baud.
constexpr int SDA_PIN = 4;
constexpr int SCL_PIN = 5;
constexpr uint8_t MPU_ADDRESS = 0x68;
constexpr size_t FRAME_SIZE = 14;
constexpr uint32_t PRINT_INTERVAL_MS = 200;

struct ImuSample {
  float accel[3];
  float gyro[3];
  float chipTempC;
};

bool readRegisters(uint8_t reg, uint8_t* data, size_t count) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU_ADDRESS, count, true) != count) {
    return false;
  }
  for (size_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

constexpr int16_t signedWord(uint8_t highByte, uint8_t lowByte) {
  return static_cast<int16_t>((uint16_t(highByte) << 8) | lowByte);
}

static_assert(signedWord(0x40, 0x00) == 16384 && signedWord(0xFF, 0x7D) == -131,
              "MPU-6050 samples are signed, high byte first.");

bool startImu() {
  uint8_t id = 0;
  if (!readRegisters(0x75, &id, 1) || id != 0x68 || !writeRegister(0x6B, 0x01)) return false;
  delay(100);
  // Low-pass filter enabled, 200 Hz sensor output, +/-2 g and +/-250 deg/s.
  return writeRegister(0x1A, 0x03) && writeRegister(0x19, 4) &&
         writeRegister(0x1B, 0) && writeRegister(0x1C, 0);
}

bool readImu(ImuSample& sample) {
  uint8_t data[FRAME_SIZE];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;
  for (int axis = 0; axis < 3; ++axis) {
    sample.accel[axis] = signedWord(data[2 * axis], data[2 * axis + 1]) / 16384.0f;
    sample.gyro[axis] = signedWord(data[8 + 2 * axis], data[9 + 2 * axis]) / 131.0f;
  }
  sample.chipTempC = signedWord(data[6], data[7]) / 340.0f + 36.53f;
  return true;
}

float magnitude(const float* vector) {
  return sqrtf(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
}

float thetaDeg(const float* accel) {
  // +X points along the TF-Luna beam. A level beam gives theta = 90 degrees.
  return atan2f(hypotf(accel[1], accel[2]), accel[0]) * RAD_TO_DEG;
}

bool imuReady = false;

void setup() {
  Serial.begin(115200);
  if (Wire.begin(SDA_PIN, SCL_PIN, 100000)) {
    Wire.setTimeOut(15);
    imuReady = startImu();
  }
  if (imuReady) {
    Serial.println("time_s, (accel_x_g,accel_y_g,accel_z_g), (gyro_x_deg_s,gyro_y_deg_s,gyro_z_deg_s), (theta_deg), temp_C");
  }
}

void loop() {
  ImuSample sample;
  if (!imuReady) {
    Serial.println("ERR: MPU-6050 setup failed. Check power, GND, SDA=GPIO4, SCL=GPIO5, AD0=GND, then reset.");
  } else if (!readImu(sample)) {
    Serial.println("ERR: MPU-6050 sample read failed.");
  } else {
    const bool usableGravity = fabsf(magnitude(sample.accel) - 1.0f) <= 0.15f;
    const float currentThetaDeg = usableGravity ? thetaDeg(sample.accel) : NAN;
    Serial.printf("%.3f, (%+.3f,%+.3f,%+.3f), (%+.2f,%+.2f,%+.2f), (%.2f), %.2f\n",
                  millis() / 1000.0, sample.accel[0], sample.accel[1], sample.accel[2],
                  sample.gyro[0], sample.gyro[1], sample.gyro[2], currentThetaDeg,
                  sample.chipTempC);
  }
  delay(PRINT_INTERVAL_MS);
}

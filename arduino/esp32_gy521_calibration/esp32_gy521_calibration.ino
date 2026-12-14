#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "Select ESP32 Dev Module for the ESP32-WROOM-32E."
#endif

namespace {
constexpr int SDA_PIN = 4;
constexpr int SCL_PIN = 5;  // The 3.3 V I2C pull-up matches the default reset strap.
constexpr uint8_t MPU_ADDRESS = 0x68;  // AD0 to GND.
constexpr uint8_t SERVO_PIN = 23;
constexpr uint8_t SERVO_CHANNEL = 0;
constexpr uint8_t SERVO_PWM_BITS = 16;
constexpr int SERVO_START_US = 1500;
constexpr int SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_INTERVAL_US = 20000;
constexpr uint8_t STEPPER_PINS[] = {18, 19, 21, 22};  // ULN2003 IN1..IN4.
constexpr uint8_t HALF_STEP_PATTERN[] = {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9};
constexpr int HALF_STEP_LIMIT = 192;
constexpr int PHI_SWEEP_LIMIT = 683;  // round(60 * 4096 / 360), using the current provisional scale.
constexpr int PHI_SWEEP_INCREMENT = 48;
constexpr int PHI_SWEEP_POINT_COUNT = (2 * PHI_SWEEP_LIMIT + PHI_SWEEP_INCREMENT - 1) / PHI_SWEEP_INCREMENT;
constexpr float PHI_SWEEP_MIN_SPAN_DEG = 10.0f;
constexpr uint32_t STEP_INTERVAL_US = 10000;
constexpr uint32_t SAMPLE_INTERVAL_US = 10000;
constexpr uint32_t SETTLE_US = 500000;
constexpr int STILL_SAMPLES = 50;
constexpr float STILL_MIN_ACCEL_G = 0.85f;
constexpr float STILL_MAX_ACCEL_G = 1.15f;
constexpr int THETA_STILL_RETRIES = 7;
constexpr float LEVEL_TOLERANCE_DEG = 3.0f;
constexpr float SWEEP_MIN_THETA_DEG = 30.0f;
constexpr float SWEEP_MAX_THETA_DEG = 150.0f;
constexpr int SWEEP_STEP_US = 25;
constexpr int SWEEP_FIT_CAPACITY = SERVO_PERIOD_US / SWEEP_STEP_US + 1;
constexpr float SWEEP_PROGRESS_DEG = 0.5f;
constexpr int SWEEP_NO_PROGRESS_STEPS = 6;

enum class Job { Idle, ServoRamp, Theta, Zero, PhiBias, PhiMove };
enum class Sweep { Idle, Start, SeekLowerPulse, Increasing, Decreasing, Return };
enum class PhiSweep { Idle, SeekNegative, Increasing, Decreasing, Return };
struct ImuSample { float accel[3]; float gyro[3]; };
struct ThetaPoint { int pulseUs; float thetaDeg; };
struct ThetaFit { float centerUs; float usPerDeg; float rmsDeg; };
struct PhiPoint { int steps; float deg; };
struct PhiFit { float stepsPerDeg; float rmsDeg; };

constexpr bool validThetaSpan(float a, float b) {
  return (a - b >= 5.0f || b - a >= 5.0f) && (a - 90.0f) * (b - 90.0f) <= 0.0f;
}
static_assert(validThetaSpan(80, 100) && validThetaSpan(100, 80) && validThetaSpan(90, 95) &&
              !validThetaSpan(88, 92) && !validThetaSpan(95, 110), "Use two angles around horizontal.");

Job job = Job::Idle;
bool imuReady = false;
bool pwmReady = false;
bool referenceSet = false;
int pulseUs = 0;
int targetPulseUs = 0;
int servoApproach = 0;
ThetaPoint previousTheta{}, latestTheta{};
Sweep sweep = Sweep::Idle;
int lowerPulseThetaDirection = 0;
float sweepProgressTheta = 0;
int sweepNoProgressSteps = 0;
int sweepPointCount = 0;
ThetaPoint sweepPoints[SWEEP_FIT_CAPACITY]{};
ThetaFit increasingFit{}, decreasingFit{};
int stepPosition = 0;
int stepTarget = 0;
int stepStart = 0;
uint8_t stepPhase = 0;
float phiDeg = 0;
float phiDeltaDeg = 0;
PhiSweep phiSweep = PhiSweep::Idle;
PhiPoint phiSweepPoints[PHI_SWEEP_POINT_COUNT]{};
int phiSweepPointCount = 0;
float phiIncreasingStepsPerDeg = 0;
float phiDecreasingStepsPerDeg = 0;
float lastYawRate = 0;
float gyroBias[3]{};
float up[3]{};
uint32_t lastMotorUs = 0;
uint32_t lastSampleUs = 0;
uint32_t stillStartedUs = 0;
uint32_t stillWaitUs = 0;
ImuSample sum{};
float gyroMin[3], gyroMax[3];
int stillCount = 0;
int thetaStillRetries = 0;

bool readRegisters(uint8_t reg, uint8_t* data, size_t count) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU_ADDRESS, count, true) != count) return false;
  for (size_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool startImu() {
  if (!Wire.begin(SDA_PIN, SCL_PIN, 100000)) return false;
  Wire.setTimeOut(15);
  uint8_t id = 0;
  if (!readRegisters(0x75, &id, 1) || id != 0x68 || !writeRegister(0x6B, 0x01)) return false;
  delay(100);
  // CONFIG=3 enables the low-pass filter and gives a 1 kHz sample clock.
  return writeRegister(0x1A, 0x03) && writeRegister(0x19, 4) &&
         writeRegister(0x1B, 0) && writeRegister(0x1C, 0);
}

int16_t signedWord(const uint8_t* bytes) {
  return static_cast<int16_t>((uint16_t(bytes[0]) << 8) | bytes[1]);
}

bool readImu(ImuSample& sample) {
  uint8_t data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;
  for (int axis = 0; axis < 3; ++axis) {
    sample.accel[axis] = signedWord(data + 2 * axis) / 16384.0f;
    sample.gyro[axis] = signedWord(data + 8 + 2 * axis) / 131.0f;
  }
  return true;
}

void writeCoils(uint8_t mask) {
  for (size_t i = 0; i < sizeof(STEPPER_PINS); ++i) {
    digitalWrite(STEPPER_PINS[i], (mask & (1U << i)) ? HIGH : LOW);
  }
}

void writeServo(int nextPulseUs) {
  const uint32_t duty = (nextPulseUs * (1UL << SERVO_PWM_BITS) + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
  ledcWrite(SERVO_CHANNEL, duty);
  pulseUs = nextPulseUs;
}

void stopOutputs() {
  writeCoils(0);
  if (pulseUs) {
    ledcWrite(SERVO_CHANNEL, 0);
    ledcDetachPin(SERVO_PIN);
    pinMode(SERVO_PIN, OUTPUT);
    digitalWrite(SERVO_PIN, LOW);
  }
  pulseUs = 0;
  referenceSet = false;
  previousTheta = latestTheta = {};
  sweep = Sweep::Idle;
  phiSweep = PhiSweep::Idle;
  job = Job::Idle;
}

void startStill(Job next, uint32_t nowUs, uint32_t waitUs) {
  job = next;
  stillStartedUs = nowUs;
  stillWaitUs = waitUs;
  stillCount = 0;
  sum = {};
}

void measurePhiAt(int target, uint32_t nowUs) {
  stepTarget = target;
  startStill(Job::PhiBias, nowUs, 0);
}

void measureServoAt(int target, uint32_t nowUs) {
  thetaStillRetries = 0;
  servoApproach = pulseUs ? (target > pulseUs) - (target < pulseUs) : 0;
  targetPulseUs = target;
  if (!pulseUs) ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
  if (!pulseUs || target == pulseUs) {
    writeServo(target);
    startStill(Job::Theta, nowUs, SETTLE_US);
  } else {
    lastMotorUs = nowUs;
    job = Job::ServoRamp;
  }
}

bool inThetaFitRange(float thetaDeg) {
  return thetaDeg >= SWEEP_MIN_THETA_DEG && thetaDeg <= SWEEP_MAX_THETA_DEG;
}

ThetaFit fitSweepDirection() {
  if (sweepPointCount < 3) return {};
  const ThetaPoint& first = sweepPoints[0];
  const ThetaPoint& last = sweepPoints[sweepPointCount - 1];
  if (!validThetaSpan(first.thetaDeg, last.thetaDeg)) return {};

  float meanPulse = 0;
  float meanTheta = 0;
  for (int i = 0; i < sweepPointCount; ++i) {
    const ThetaPoint& point = sweepPoints[i];
    meanPulse += point.pulseUs;
    meanTheta += point.thetaDeg;
  }
  meanPulse /= sweepPointCount;
  meanTheta /= sweepPointCount;
  float pulseVariance = 0;
  float covariance = 0;
  for (int i = 0; i < sweepPointCount; ++i) {
    const ThetaPoint& point = sweepPoints[i];
    const float pulseDelta = point.pulseUs - meanPulse;
    pulseVariance += pulseDelta * pulseDelta;
    covariance += pulseDelta * (point.thetaDeg - meanTheta);
  }
  const float degPerUs = covariance / pulseVariance;
  if (degPerUs * (last.thetaDeg - first.thetaDeg) * (last.pulseUs - first.pulseUs) <= 0) return {};
  const float centerUs = meanPulse + (90.0f - meanTheta) / degPerUs;
  if ((centerUs - first.pulseUs) * (centerUs - last.pulseUs) > 0) return {};

  float squaredError = 0;
  for (int i = 0; i < sweepPointCount; ++i) {
    const ThetaPoint& point = sweepPoints[i];
    const float residual = point.thetaDeg - (meanTheta + degPerUs * (point.pulseUs - meanPulse));
    squaredError += residual * residual;
  }
  return {centerUs, 1.0f / degPerUs, sqrtf(squaredError / sweepPointCount)};
}

void advanceThetaSweep(float thetaDeg, uint32_t nowUs) {
  if (sweep == Sweep::Return) {
    Serial.printf("THETA_HOME,%d,%.3f,%+.3f\n", pulseUs, thetaDeg, thetaDeg - 90.0f);
    if (fabsf(thetaDeg - 90.0f) > LEVEL_TOLERANCE_DEG) {
      Serial.println("ERR,sweep_home_outside_level_tolerance");
    } else {
      Serial.printf("THETA_CAL,%.2f,%+.4f\n",
                    (increasingFit.centerUs + decreasingFit.centerUs) / 2.0f,
                    (increasingFit.usPerDeg + decreasingFit.usPerDeg) / 2.0f);
    }
    sweep = Sweep::Idle;
    return;
  }
  if (sweep == Sweep::Start) {
    Serial.printf("THETA_START,%d,%.3f,%+.3f\n", pulseUs, thetaDeg, thetaDeg - 90.0f);
    if (!inThetaFitRange(thetaDeg)) {
      stopOutputs();
      Serial.println("ERR,sweep_start_outside_30_to_150_deg,outputs_off");
      return;
    }
    sweep = Sweep::SeekLowerPulse;
    sweepProgressTheta = thetaDeg;
  } else {
    if (sweep == Sweep::SeekLowerPulse && !lowerPulseThetaDirection) {
      const float delta = thetaDeg - sweepProgressTheta;
      if (fabsf(delta) >= SWEEP_PROGRESS_DEG || !inThetaFitRange(thetaDeg)) {
        lowerPulseThetaDirection = delta > 0 ? 1 : -1;
      }
    }
    const bool increasing = sweep == Sweep::Increasing;
    const int thetaDirection = increasing ? -lowerPulseThetaDirection : lowerPulseThetaDirection;
    const bool atLimit = thetaDirection > 0 ? thetaDeg >= SWEEP_MAX_THETA_DEG :
                         thetaDirection < 0 && thetaDeg <= SWEEP_MIN_THETA_DEG;
    if (sweep != Sweep::SeekLowerPulse && inThetaFitRange(thetaDeg)) {
      sweepPoints[sweepPointCount++] = {pulseUs, thetaDeg};
    }
    if (atLimit) {
      if (sweep == Sweep::SeekLowerPulse) {
        sweep = Sweep::Increasing;
      } else {
        const int pulseDirection = increasing ? 1 : -1;
        const ThetaFit fit = fitSweepDirection();
        if (fit.usPerDeg * -lowerPulseThetaDirection <= 0) {
          stopOutputs();
          Serial.printf("ERR,sweep_invalid_fit,%+d,outputs_off\n", pulseDirection);
          return;
        }
        Serial.printf("THETA_SWEEP_FIT,%+d,%.2f,%+.4f,%.3f\n",
                      pulseDirection, fit.centerUs, fit.usPerDeg, fit.rmsDeg);
        if (increasing) {
          increasingFit = fit;
          sweep = Sweep::Decreasing;
        } else {
          decreasingFit = fit;
          sweep = Sweep::Return;
          measureServoAt(lroundf((increasingFit.centerUs + decreasingFit.centerUs) / 2.0f), nowUs);
          return;
        }
      }
      sweepPointCount = 0;
      sweepProgressTheta = thetaDeg;
      sweepNoProgressSteps = 0;
    } else if ((thetaDeg - sweepProgressTheta) * thetaDirection >= SWEEP_PROGRESS_DEG) {
      sweepProgressTheta = thetaDeg;
      sweepNoProgressSteps = 0;
    } else if (++sweepNoProgressSteps >= SWEEP_NO_PROGRESS_STEPS) {
      stopOutputs();
      Serial.println("ERR,sweep_no_angle_progress,outputs_off");
      return;
    }
  }
  const int nextPulseUs = pulseUs + (sweep == Sweep::Increasing ? SWEEP_STEP_US : -SWEEP_STEP_US);
  if (nextPulseUs <= 0 || nextPulseUs >= SERVO_PERIOD_US) {
    stopOutputs();
    Serial.println("ERR,sweep_reached_pwm_period_boundary,outputs_off");
  } else {
    measureServoAt(nextPulseUs, nowUs);
  }
}

void collectStill(const ImuSample& sample) {
  for (int axis = 0; axis < 3; ++axis) {
    sum.accel[axis] += sample.accel[axis];
    sum.gyro[axis] += sample.gyro[axis];
    const float rate = sample.gyro[axis];
    if (stillCount == 0 || rate < gyroMin[axis]) gyroMin[axis] = rate;
    if (stillCount == 0 || rate > gyroMax[axis]) gyroMax[axis] = rate;
  }
  ++stillCount;
}

void finishStill(uint32_t nowUs) {
  const float magnitude = sqrtf(sum.accel[0] * sum.accel[0] + sum.accel[1] * sum.accel[1] +
                                sum.accel[2] * sum.accel[2]);
  const float accelG = magnitude / STILL_SAMPLES;
  bool still = accelG >= STILL_MIN_ACCEL_G && accelG <= STILL_MAX_ACCEL_G;
  for (int axis = 0; axis < 3; ++axis) still &= gyroMax[axis] - gyroMin[axis] <= 3.0f;
  if (!still) {
    const int attempt = job == Job::Theta ? thetaStillRetries + 1 : 1;
    Serial.printf("STILL_CHECK,%d,%d,%.3f,%.3f,%.3f,%.3f\n", pulseUs, attempt,
                  accelG, gyroMax[0] - gyroMin[0],
                  gyroMax[1] - gyroMin[1], gyroMax[2] - gyroMin[2]);
    if (job == Job::Theta && thetaStillRetries < THETA_STILL_RETRIES) {
      ++thetaStillRetries;
      startStill(Job::Theta, nowUs, SETTLE_US);
      return;
    }
    stopOutputs();
    Serial.println("ERR,keep_rig_still,outputs_off");
    return;
  }

  // The beam points along GY-521 +X; its projection on vertical up is cos(theta).
  const float beamUp = sum.accel[0] / magnitude;
  const float thetaDeg = acosf(constrain(beamUp, -1.0f, 1.0f)) * RAD_TO_DEG;
  const Job measurement = job;
  job = Job::Idle;
  if (measurement == Job::Theta) {
    Serial.printf("THETA,%lu,%d,%d,%.3f\n", millis(), pulseUs, servoApproach, thetaDeg);
    if (sweep != Sweep::Idle) {
      advanceThetaSweep(thetaDeg, nowUs);
    } else if (inThetaFitRange(thetaDeg)) {
      if (pulseUs != latestTheta.pulseUs) previousTheta = latestTheta;
      latestTheta = {pulseUs, thetaDeg};
    }
  } else if (fabsf(thetaDeg - 90.0f) > LEVEL_TOLERANCE_DEG) {
    if (phiSweep != PhiSweep::Idle) {
      stopOutputs();
    } else {
      writeCoils(0);
      referenceSet = false;
    }
    Serial.printf("ERR,level_beam_first,theta_deg=%.3f\n", thetaDeg);
  } else if (measurement == Job::Zero) {
    referenceSet = true;
    Serial.printf("ZERO,%lu,0,%.3f\n", millis(), thetaDeg);
  } else {
    for (int axis = 0; axis < 3; ++axis) {
      up[axis] = sum.accel[axis] / magnitude;
      gyroBias[axis] = sum.gyro[axis] / STILL_SAMPLES;
    }
    stepStart = stepPosition;
    phiDeltaDeg = lastYawRate = 0;
    lastMotorUs = nowUs;
    job = Job::PhiMove;
  }
}

PhiFit fitPhiSweep() {
  const PhiPoint& first = phiSweepPoints[0];
  const PhiPoint& last = phiSweepPoints[phiSweepPointCount - 1];
  const float spanDeg = last.deg - first.deg;
  if (fabsf(spanDeg) < PHI_SWEEP_MIN_SPAN_DEG) return {};

  float meanSteps = 0;
  float meanDeg = 0;
  for (int i = 0; i < phiSweepPointCount; ++i) {
    meanSteps += phiSweepPoints[i].steps;
    meanDeg += phiSweepPoints[i].deg;
  }
  meanSteps /= phiSweepPointCount;
  meanDeg /= phiSweepPointCount;

  float variance = 0;
  float covariance = 0;
  for (int i = 0; i < phiSweepPointCount; ++i) {
    const float steps = phiSweepPoints[i].steps - meanSteps;
    variance += steps * steps;
    covariance += steps * (phiSweepPoints[i].deg - meanDeg);
  }
  const float degPerStep = covariance / variance;
  if (degPerStep * (last.steps - first.steps) * spanDeg <= 0) return {};

  float squaredError = 0;
  for (int i = 0; i < phiSweepPointCount; ++i) {
    const PhiPoint& point = phiSweepPoints[i];
    const float residual = point.deg - (meanDeg + degPerStep * (point.steps - meanSteps));
    squaredError += residual * residual;
  }
  return {1.0f / degPerStep, sqrtf(squaredError / phiSweepPointCount)};
}

void advancePhiSweep(uint32_t nowUs) {
  if (phiSweep == PhiSweep::SeekNegative) {
    if (fabsf(phiDeltaDeg) < 3.0f) {
      stopOutputs();
      Serial.println("ERR,phi_sweep_no_angle_progress,outputs_off");
      return;
    }
    phiSweep = PhiSweep::Increasing;
    measurePhiAt(stepPosition + PHI_SWEEP_INCREMENT, nowUs);
    return;
  }
  if (phiSweep == PhiSweep::Return) {
    const float stepsPerDeg = (phiIncreasingStepsPerDeg + phiDecreasingStepsPerDeg) / 2.0f;
    Serial.printf("PHI_HOME,%d,%+.3f\n", stepPosition, phiDeg);
    Serial.printf("PHI_CAL,%+.4f,%.1f,%+d\n", stepsPerDeg, fabsf(stepsPerDeg) * 360.0f,
                  stepsPerDeg > 0 ? 1 : -1);
    phiSweep = PhiSweep::Idle;
    return;
  }

  const bool increasing = phiSweep == PhiSweep::Increasing;
  const int direction = increasing ? 1 : -1;
  // Start collecting after the first increment following a reversal.
  phiSweepPoints[phiSweepPointCount++] = {stepPosition, phiDeg};
  if (stepPosition != direction * PHI_SWEEP_LIMIT) {
    const int next = stepPosition + direction * PHI_SWEEP_INCREMENT;
    measurePhiAt(constrain(next, -PHI_SWEEP_LIMIT, PHI_SWEEP_LIMIT), nowUs);
    return;
  }
  const PhiFit fit = fitPhiSweep();
  if (fit.stepsPerDeg == 0 || (!increasing && fit.stepsPerDeg * phiIncreasingStepsPerDeg <= 0)) {
    stopOutputs();
    Serial.printf("ERR,phi_sweep_invalid_fit,%+d,outputs_off\n", direction);
    return;
  }
  Serial.printf("PHI_SWEEP_FIT,%+d,%d,%+.4f,%.1f,%.3f\n", direction, phiSweepPointCount,
                fit.stepsPerDeg, fabsf(fit.stepsPerDeg) * 360.0f, fit.rmsDeg);
  phiSweepPointCount = 0;
  if (increasing) {
    phiIncreasingStepsPerDeg = fit.stepsPerDeg;
    phiSweep = PhiSweep::Decreasing;
    measurePhiAt(stepPosition - PHI_SWEEP_INCREMENT, nowUs);
  } else {
    phiDecreasingStepsPerDeg = fit.stepsPerDeg;
    phiSweep = PhiSweep::Return;
    measurePhiAt(0, nowUs);
  }
}

void finishPhi(float yawRate, uint32_t nowUs) {
  if (fabsf(yawRate) > 2.0f) {
    stopOutputs();
    Serial.println("ERR,stepper_not_settled,outputs_off");
    return;
  }
  job = Job::Idle;
  phiDeg += phiDeltaDeg;
  Serial.printf("PHI,%lu,%d,%d,%.3f,%.3f\n", millis(), stepStart, stepPosition, phiDeltaDeg, phiDeg);
  if (phiSweep != PhiSweep::Idle) {
    advancePhiSweep(nowUs);
    return;
  }
  const int movedSteps = stepPosition - stepStart;
  if (abs(movedSteps) >= 64 && fabsf(phiDeltaDeg) >= 3.0f) {
    const float stepsPerDeg = movedSteps / phiDeltaDeg;
    Serial.printf("PHI_FIT,%d,%d,%.4f,%.1f\n", stepStart, stepPosition, stepsPerDeg,
                  fabsf(stepsPerDeg) * 360.0f);
  }
}

void service(uint32_t nowUs) {
  if (job == Job::Idle) return;
  if (job == Job::ServoRamp) {
    if (nowUs - lastMotorUs < SERVO_INTERVAL_US) return;
    writeServo(pulseUs + constrain(targetPulseUs - pulseUs, -5, 5));
    lastMotorUs = nowUs;
    if (pulseUs == targetPulseUs) startStill(Job::Theta, nowUs, SETTLE_US);
    return;
  }
  if (job != Job::PhiMove && nowUs - stillStartedUs < stillWaitUs) return;
  const uint32_t sampleGapUs = nowUs - lastSampleUs;
  if (sampleGapUs < SAMPLE_INTERVAL_US) return;
  lastSampleUs = nowUs;
  ImuSample sample{};
  if (!readImu(sample) || (job == Job::PhiMove && sampleGapUs > 30000)) {
    stopOutputs();
    Serial.println("ERR,imu_read_or_sample_gap,outputs_off");
    return;
  }
  if (job != Job::PhiMove) {
    collectStill(sample);
    if (stillCount == STILL_SAMPLES) finishStill(nowUs);
    return;
  }

  // Pure yaw keeps the starting vertical axis fixed in the held sensor frame.
  float yawRate = 0;
  for (int axis = 0; axis < 3; ++axis) yawRate += (sample.gyro[axis] - gyroBias[axis]) * up[axis];
  phiDeltaDeg += 0.5e-6f * (lastYawRate + yawRate) * sampleGapUs;
  lastYawRate = yawRate;
  if (stepPosition == stepTarget) {
    if (nowUs - lastMotorUs >= SETTLE_US) finishPhi(yawRate, nowUs);
  } else if (nowUs - lastMotorUs >= STEP_INTERVAL_US) {
    const bool forward = stepTarget > stepPosition;
    stepPhase = (stepPhase + (forward ? 1 : 7)) & 7;
    writeCoils(HALF_STEP_PATTERN[stepPhase]);
    stepPosition += forward ? 1 : -1;
    lastMotorUs = nowUs;
  }
}

void printThetaFit() {
  const float a = previousTheta.thetaDeg;
  const float b = latestTheta.thetaDeg;
  if (!previousTheta.pulseUs || !validThetaSpan(a, b)) {
    Serial.println("ERR,fit_needs_two_distinct_points_bracketing_90deg");
    return;
  }
  const float slope = (latestTheta.pulseUs - previousTheta.pulseUs) / (b - a);
  const float centerUs = previousTheta.pulseUs + (90.0f - a) * slope;
  Serial.printf("THETA_FIT,%d,%d,%.2f,%+.4f\n", previousTheta.pulseUs, latestTheta.pulseUs,
                centerUs, slope);
}

void runCommand(const char* input) {
  if (strcmp(input, "stop") == 0) {
    stopOutputs();
    Serial.println("STOP,outputs_off");
    return;
  }
  if (!imuReady || !pwmReady || job != Job::Idle) {
    Serial.println("ERR,not_ready_or_busy");
    return;
  }
  if (strcmp(input, "fit") == 0) {
    printThetaFit();
    return;
  }
  ImuSample probe{};
  if (!readImu(probe)) {
    stopOutputs();
    Serial.println("ERR,imu_read,outputs_off");
    return;
  }
  const uint32_t nowUs = micros();
  if (strcmp(input, "zero") == 0 && pulseUs && !referenceSet) {
    stepPosition = stepPhase = 0;
    phiDeg = 0;
    writeCoils(HALF_STEP_PATTERN[0]);
    startStill(Job::Zero, nowUs, SETTLE_US);
    return;
  }

  if (strcmp(input, "sweep") == 0) {
    if (!referenceSet) {
      sweep = Sweep::Start;
      lowerPulseThetaDirection = 0;
      sweepNoProgressSteps = 0;
      sweepPointCount = 0;
      previousTheta = latestTheta = {};
      measureServoAt(pulseUs ? pulseUs : SERVO_START_US, nowUs);
      return;
    }
    Serial.println("ERR,sweep_requires_unlocked_phi");
    return;
  }

  if (strcmp(input, "phi_sweep") == 0) {
    if (!referenceSet || stepPosition != 0) {
      Serial.println("ERR,phi_sweep_requires_zero_position");
      return;
    }
    phiSweep = PhiSweep::SeekNegative;
    phiSweepPointCount = 0;
    phiDeg = 0;
    Serial.printf("PHI_SWEEP_START,%d,%d\n", PHI_SWEEP_LIMIT, PHI_SWEEP_INCREMENT);
    measurePhiAt(-PHI_SWEEP_LIMIT, nowUs);
    return;
  }

  const bool servoCommand = strncmp(input, "servo ", 6) == 0;
  const bool stepCommand = strncmp(input, "step ", 5) == 0;
  if (servoCommand || stepCommand) {
    const char* argument = input + (servoCommand ? 6 : 5);
    char* end;
    const long target = strtol(argument, &end, 10);
    if (end != argument && *end == '\0') {
      if (servoCommand && !referenceSet && target > 0 && target < SERVO_PERIOD_US) {
        measureServoAt(target, nowUs);
        return;
      }
      if (stepCommand && referenceSet && target != stepPosition &&
          target >= -HALF_STEP_LIMIT && target <= HALF_STEP_LIMIT) {
        measurePhiAt(target, nowUs);
        return;
      }
    }
  }
  Serial.println("ERR,use sweep, servo <pulse_us>, fit, zero, phi_sweep, step -192..192, stop");
}
}  // namespace

void setup() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  for (uint8_t pin : STEPPER_PINS) pinMode(pin, OUTPUT);
  writeCoils(0);
  Serial.begin(115200);
  pwmReady = ledcSetup(SERVO_CHANNEL, 1000000 / SERVO_PERIOD_US, SERVO_PWM_BITS) > 0;
  imuReady = startImu();
  if (!imuReady || !pwmReady) {
    Serial.printf("ERR,startup,imu=%d,pwm=%d,outputs_off\n", imuReady, pwmReady);
    return;
  }
  Serial.println("READY,mpu6050=0x68,outputs_off,theta_from_imu=+X,send_sweep");
  Serial.println("# THETA,ms,pulse_us,pulse_approach,theta_deg");
  Serial.println("# STILL_CHECK,pulse_us,attempt,accel_g,gyro_x_range_dps,gyro_y_range_dps,gyro_z_range_dps");
  Serial.println("# THETA_FIT,pulse_a_us,pulse_b_us,center_us,us_per_theta_deg");
  Serial.println("# THETA_START,pulse_us,theta_deg,theta_offset_deg");
  Serial.println("# THETA_SWEEP_FIT,pulse_approach,center_us,us_per_theta_deg,rms_error_deg");
  Serial.println("# THETA_HOME,pulse_us,theta_deg,theta_offset_deg");
  Serial.println("# THETA_CAL,center_us,us_per_theta_deg");
  Serial.println("# ZERO,ms,reference_half_steps,theta_deg");
  Serial.println("# PHI,ms,from_half_steps,to_half_steps,delta_phi_deg,relative_phi_deg");
  Serial.println("# PHI_FIT,from_half_steps,to_half_steps,signed_half_steps_per_deg,half_steps_per_rev_est");
  Serial.println("# PHI_SWEEP_START,limit_half_steps,increment_half_steps");
  Serial.println("# PHI_SWEEP_FIT,step_direction,points,signed_half_steps_per_deg,half_steps_per_rev_est,rms_error_deg");
  Serial.println("# PHI_HOME,half_steps,relative_phi_deg");
  Serial.println("# PHI_CAL,signed_half_steps_per_deg,half_steps_per_rev_est,phi_direction");
}

void loop() {
  static char line[24];
  static size_t length = 0;
  static bool overflow = false;
  for (size_t i = 0; i < sizeof(line) && Serial.available(); ++i) {
    const char byte = Serial.read();
    if (byte == '\r') continue;
    if (byte == '\n') {
      line[length] = '\0';
      if (overflow) Serial.println("ERR,command_too_long");
      else if (length) runCommand(line);
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = byte;
    } else {
      overflow = true;
    }
  }
  service(micros());
}

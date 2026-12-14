#include <Arduino.h>

#if defined(ARDUINO_ARCH_ESP32)
#include "esp32_point_cloud.h"
#else
#include <Servo.h>
#include <stdio.h>
#include <string.h>
#include "scan_config.h"
#include "scan_geometry.h"
#include "nano_stepper_scheduler.h"

#if !defined(__AVR_ATmega328P__)
#error "This sketch targets the classic ATmega328P Nano. Check the board selection."
#endif
static_assert(ScanConfig::STEPPER_PINS[0]==2 && ScanConfig::STEPPER_PINS[1]==3 &&
              ScanConfig::STEPPER_PINS[2]==4 && ScanConfig::STEPPER_PINS[3]==5,
              "Timer2 stepper output requires IN1..4 on D2..D5");

// Read README.md before connecting the sensor RX to this 5 V board.
// D0/RX receives TF-Luna TX; D1/TX also feeds the USB serial converter.
const unsigned long UART_BAUD = 115200;
const unsigned long PRINT_INTERVAL_MS = 1000;  // One status/tuple per second
const unsigned long SENSOR_TIMEOUT_MS = 1500; // Increase for slow frame rates
const uint16_t MIN_STRENGTH = 100;
const uint16_t MIN_DISTANCE_CM = 20;
const uint16_t MAX_DISTANCE_CM = 1000;

// Configuration is a SEPARATE operating mode: no text is sent to the sensor.
// Requires Nano D1 -> 5 V to 3.3 V level conversion -> TF-Luna RX.
const bool CONFIGURATION_ONLY = false;
const uint16_t SENSOR_RATE_HZ = 100; // Examples: 10, 20, 25, 50, 100, 125, 250
const bool SAVE_SENSOR_SETTINGS = false; // Explicitly enable for one-time persistence

uint8_t frame[9];
uint8_t frameUsed = 0;
uint32_t framesInWindow = 0;
uint32_t validInWindow = 0;
uint32_t checksumErrors = 0;
uint32_t sampleSequence = 0;
uint32_t petalSequence = 0;
uint32_t latestScanId = 0;
uint32_t latestSampleId = 0;
uint32_t windowStartMs = 0;
uint32_t lastFrameMs = 0;
uint32_t lastPrintMs = 0;
bool haveFrame = false;
bool configurationSucceeded = false;

Servo thetaServo;
Rosette::Angles referenceAngles = {90.0f, 0.0f};
float radialPhase = 0.0f;
float betaPhase = Rosette::BETA_ZERO;
float phaseElapsedS = 0.0f;
float previousThetaRate = 0.0f;
uint32_t scanStartMs = 0;
bool scanStarted = false;
uint32_t lastTrajectoryMs = 0;
long stepPosition = 0;
long stepTarget = 0;
float previousPhiRate = 0.0f;
bool motorsActive = false;
bool motionFault = false;
const char *motorStatus = "off";
enum ScanMotion { SCANNING, BRAKING, RETURNING, PAUSED_HOME };
ScanMotion scanMotion = SCANNING;
float phaseRateNow = 0.0f;
float brakeStartRate = 0.0f;
float brakeElapsedS = 0.0f;
Rosette::Angles returnStartAngles = {90.0f,0.0f};
float returnElapsedS = 0.0f;
float returnDurationS = 0.0f;
bool returnHoldActive = false;
uint32_t returnHoldStartMs = 0;
bool buttonRawPressed = false;
bool buttonStablePressed = false;
bool buttonArmed = false;
uint32_t buttonChangedMs = 0;

uint16_t latestDistanceCm = 0;
uint16_t latestStrength = 0;
Rosette::Angles sampleReference = {90.0f, 0.0f};
const char *latestReason = "no_frame";
bool latestValid = false;
// Transmit in small chunks only when UART space is available.
char logBuffer[320];
uint16_t logLength = 0;
uint16_t logOffset = 0;

bool motorConfigurationValid() {
  using namespace ScanConfig;
  if (!(RADIUS_DEG > 0.0f && RADIUS_DEG <= 60.0f) ||
      !(PHASE_RATE_RAD_S > 0.0f && PHASE_RATE_RAD_S <= 4.0f) ||
      !(PHASE_RAMP_S > 0.0f) || UPDATE_MS == 0) return false;
  if (!(HALF_STEPS_PER_OUTPUT_REV > 0.0f && HALF_STEPS_PER_OUTPUT_REV < 100000.0f) ||
      (PHI_DIRECTION != 1 && PHI_DIRECTION != -1) ||
      !(MAX_STEP_RATE_S > 0.0f && MAX_STEP_RATE_S <= 5000.0f) ||
      !(STEP_ACCEL_S2 > 0.0f) || !(MAX_STEP_LAG_DEG > 0.0f) ||
      !(MAX_THETA_RATE_DEG_S > 0.0f) || !(MAX_THETA_ACCEL_DEG_S2 > 0.0f)) return false;
  if (!(PAUSE_BRAKE_S>=0.5f && PAUSE_BRAKE_S<=5.0f) ||
      !(RETURN_MAX_STEP_RATE_S>0 && RETURN_MAX_STEP_RATE_S<=MAX_STEP_RATE_S) ||
      !(RETURN_STEP_ACCEL_S2>0 && RETURN_STEP_ACCEL_S2<=STEP_ACCEL_S2) ||
      !(RETURN_MAX_THETA_RATE_DEG_S>0 && RETURN_MAX_THETA_RATE_DEG_S<=MAX_THETA_RATE_DEG_S) ||
      !(RETURN_THETA_ACCEL_DEG_S2>0 && RETURN_THETA_ACCEL_DEG_S2<=MAX_THETA_ACCEL_DEG_S2) ||
      !(RETURN_MIN_DURATION_S>=0.1f) || BUTTON_DEBOUNCE_MS>1000) return false;
  // Reject incompatible limits rather than clip/distort the circular path.
  if (!(90.0f-RADIUS_DEG >= THETA_MIN_DEG && 90.0f+RADIUS_DEG <= THETA_MAX_DEG &&
        -RADIUS_DEG >= PHI_MIN_DEG && RADIUS_DEG <= PHI_MAX_DEG)) return false;
  float span = fabsf(SERVO_US_PER_THETA_DEG) * RADIUS_DEG;
  return isfinite(span) && span > 0.0f && SERVO_MIN_US >= 544 && SERVO_MAX_US <= 2400 &&
         SERVO_CENTER_US-span >= SERVO_MIN_US && SERVO_CENTER_US+span <= SERVO_MAX_US;
}

float smoothSpeed(float u) {
  if (u<=0) return 0;
  if (u>=1) return 1;
  return u*u*(3.0f-2.0f*u);
}

float smoothPosition(float u) {
  if (u<=0) return 0;
  if (u>=1) return 1;
  return u*u*u*(10.0f+u*(-15.0f+6.0f*u));
}

const char *motionName() {
  if (motionFault) return "fault";
  switch (scanMotion) {
    case BRAKING: return "braking";
    case RETURNING: return "returning";
    case PAUSED_HOME: return "paused_home";
    default: return "scanning";
  }
}

void initializePauseButton(uint32_t now) {
  pinMode(ScanConfig::PAUSE_BUTTON_PIN,INPUT_PULLUP);
  buttonRawPressed = buttonStablePressed = digitalRead(ScanConfig::PAUSE_BUTTON_PIN)==LOW;
  buttonArmed = !buttonStablePressed; // Holding at boot is not a new press.
  buttonChangedMs = now;
}

void requestPauseOrResume(uint32_t now) {
  if (!motorsActive || motionFault) return;
  if (scanMotion==SCANNING) {
    brakeStartRate = phaseRateNow;
    brakeElapsedS = 0;
    scanStarted = true; // A pause during startup must not wait for scan start.
    scanMotion = BRAKING;
  } else if (scanMotion==PAUSED_HOME) {
    // Start a new leaf at the established center; never jump back to a
    // suspended outer pose or reset emitted steps to pretend to find home.
    radialPhase=0; betaPhase=Rosette::BETA_ZERO; phaseElapsedS=phaseRateNow=0;
    previousThetaRate=previousPhiRate=0;
    scanStartMs=lastTrajectoryMs=now; scanStarted=true;
    ++petalSequence;
    scanMotion=SCANNING;
  }
  // Extra presses during braking/returning are intentionally ignored.
}

void servicePauseButton(uint32_t now) {
  bool pressed = digitalRead(ScanConfig::PAUSE_BUTTON_PIN)==LOW;
  if (pressed!=buttonRawPressed) { buttonRawPressed=pressed; buttonChangedMs=now; }
  if (pressed==buttonStablePressed || uint32_t(now-buttonChangedMs)<ScanConfig::BUTTON_DEBOUNCE_MS) return;
  buttonStablePressed=pressed;
  if (!pressed) buttonArmed=true;
  else if (buttonArmed) { buttonArmed=false; requestPauseOrResume(now); }
}

void beginReturn() {
  using namespace ScanConfig;
  returnStartAngles=referenceAngles;
  float thetaDistance=fabsf(returnStartAngles.thetaDeg-90.0f);
  float stepDistance=fabsf(returnStartAngles.phiDeg)*HALF_STEPS_PER_OUTPUT_REV/360.0f;
  // Quintic blend has max derivative 1.875 and max second derivative 5.774.
  float duration=fmaxf(1.875f*thetaDistance/RETURN_MAX_THETA_RATE_DEG_S,
                       1.875f*stepDistance/RETURN_MAX_STEP_RATE_S);
  duration=fmaxf(duration,sqrtf(5.774f*thetaDistance/RETURN_THETA_ACCEL_DEG_S2));
  duration=fmaxf(duration,sqrtf(5.774f*stepDistance/RETURN_STEP_ACCEL_S2));
  returnDurationS=fmaxf(RETURN_MIN_DURATION_S,duration*1.1f);
  returnElapsedS=0; returnHoldActive=false;
  previousThetaRate=previousPhiRate=0;
  scanMotion=RETURNING;
}

Rosette::Angles returnAnglesAt(float seconds) {
  float fraction=1.0f-smoothPosition(seconds/returnDurationS);
  return {90.0f+(returnStartAngles.thetaDeg-90.0f)*fraction,
          returnStartAngles.phiDeg*fraction};
}

void stopMotors(const char *reason) {
  NanoStepper::end();
  thetaServo.detach();
  for (uint8_t i = 0; i < 4; ++i) digitalWrite(ScanConfig::STEPPER_PINS[i], LOW);
  motorsActive = false;
  motionFault = true;
  motorStatus = reason;
}

void initializeScan(uint32_t now) {
  scanStartMs = lastTrajectoryMs = now;
  scanStarted = false;
  if (!ScanConfig::ENABLE_MOTOR_OUTPUT) return;
  if (!ScanConfig::USE_REPORTED_CALIBRATION || !ScanConfig::USE_MANUAL_START_REFERENCE ||
      !motorConfigurationValid()) {
    motionFault = true;
    motorStatus = !ScanConfig::USE_REPORTED_CALIBRATION ? "needs_calibration" :
        (!ScanConfig::USE_MANUAL_START_REFERENCE ? "needs_manual_zero" : "bad_config");
    return;
  }
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(ScanConfig::STEPPER_PINS[i], OUTPUT);
    digitalWrite(ScanConfig::STEPPER_PINS[i], LOW);
  }
  // Operator must physically align both axes before EACH reset/upload.
  stepPosition = stepTarget = 0;
  previousPhiRate = previousThetaRate = 0.0f;
  scanMotion=SCANNING; phaseElapsedS=phaseRateNow=0;
  radialPhase=0; betaPhase=Rosette::BETA_ZERO; referenceAngles={90.0f,0.0f};
  thetaServo.writeMicroseconds(ScanConfig::SERVO_CENTER_US);
  NanoStepper::begin();
  thetaServo.attach(ScanConfig::SERVO_PIN, ScanConfig::SERVO_MIN_US, ScanConfig::SERVO_MAX_US);
  thetaServo.writeMicroseconds(ScanConfig::SERVO_CENTER_US);
  motorsActive = true;
  motorStatus = "on";
  if (buttonStablePressed) requestPauseOrResume(now); // Held at boot stays paused after return.
}

void updateTrajectory(uint32_t now) {
  using namespace ScanConfig;
  uint32_t elapsedMs = now - lastTrajectoryMs;
  if (elapsedMs < UPDATE_MS || motionFault) return;
  lastTrajectoryMs = now;
  if (scanMotion==PAUSED_HOME) return; // UART/logging and holding outputs remain active.
  if (!scanStarted) {
    if (now - scanStartMs < STARTUP_HOLD_MS) return;
    scanStarted = true;
  }
  // A long scheduler stall invalidates the motion plan; never burst-catch up.
  if (motorsActive && elapsedMs > 100) { stopMotors("scheduler_stall"); return; }
  float dt = (elapsedMs > 100 ? 100 : elapsedMs) * 0.001f;
  float horizon=UPDATE_MS*0.001f;
  Rosette::Angles next, future;
  bool brakingDone=false;
  bool returning=scanMotion==RETURNING;
  if (returning) {
    returnElapsedS+=dt;
    next=returnAnglesAt(returnElapsedS);
    future=returnAnglesAt(returnElapsedS+horizon);
  } else {
    float oldRate=phaseRateNow, futureRate;
    if (scanMotion==BRAKING) {
      brakeElapsedS+=dt;
      phaseRateNow=brakeStartRate*(1.0f-smoothSpeed(brakeElapsedS/PAUSE_BRAKE_S));
      futureRate=brakeStartRate*(1.0f-smoothSpeed((brakeElapsedS+horizon)/PAUSE_BRAKE_S));
      brakingDone=brakeElapsedS>=PAUSE_BRAKE_S;
    } else {
      phaseElapsedS=fminf(phaseElapsedS+dt,PHASE_RAMP_S);
      phaseRateNow=PHASE_RATE_RAD_S*smoothSpeed(phaseElapsedS/PHASE_RAMP_S);
      futureRate=PHASE_RATE_RAD_S*smoothSpeed((phaseElapsedS+horizon)/PHASE_RAMP_S);
    }
    float oldPhase=radialPhase;
    Rosette::advance(radialPhase,betaPhase,dt*(oldRate+phaseRateNow)*0.5f);
    if (radialPhase<oldPhase || (oldPhase<Rosette::PI_F && radialPhase>=Rosette::PI_F))
      ++petalSequence;
    next=Rosette::evaluate(radialPhase,betaPhase,RADIUS_DEG);
    float futurePhase=radialPhase, futureBeta=betaPhase;
    Rosette::advance(futurePhase,futureBeta,horizon*(phaseRateNow+futureRate)*0.5f);
    future=Rosette::evaluate(futurePhase,futureBeta,RADIUS_DEG);
  }
  if (motorsActive) {
    float thetaRate = (next.thetaDeg-referenceAngles.thetaDeg) / dt;
    float thetaAccel = (thetaRate-previousThetaRate) / dt;
    float phiRate = (next.phiDeg-referenceAngles.phiDeg) * HALF_STEPS_PER_OUTPUT_REV / 360.0f / dt;
    float phiAccel = (phiRate-previousPhiRate) / dt;
    previousThetaRate = thetaRate;
    previousPhiRate = phiRate;
    if (!isfinite(next.thetaDeg) || !isfinite(next.phiDeg) ||
        next.thetaDeg < THETA_MIN_DEG || next.thetaDeg > THETA_MAX_DEG ||
        next.phiDeg < PHI_MIN_DEG || next.phiDeg > PHI_MAX_DEG ||
        fabsf(thetaRate) > MAX_THETA_RATE_DEG_S || fabsf(thetaAccel) > MAX_THETA_ACCEL_DEG_S2) {
      stopMotors("theta_limit"); return;
    }
    long target = lroundf(next.phiDeg * PHI_DIRECTION * HALF_STEPS_PER_OUTPUT_REV / 360.0f);
    stepPosition = NanoStepper::position();
    if (fabsf(float(target-stepPosition)) * 360.0f / HALF_STEPS_PER_OUTPUT_REV > MAX_STEP_LAG_DEG) {
      stopMotors("step_lag"); return;
    }
    stepTarget = target;
    if (NanoStepper::queueFault) { stopMotors("step_timer_fault"); return; }
    if (fabsf(phiRate)>MAX_STEP_RATE_S || fabsf(phiAccel)>STEP_ACCEL_S2) {
      stopMotors("step_motion_limit"); return;
    }
    // Predict the next short segment, while the current command/reference
    // remains at receive time. No stationary acquisition or long move queue.
    float futureSteps = future.phiDeg*PHI_DIRECTION*HALF_STEPS_PER_OUTPUT_REV/360.0f;
    float rateBudget=returning ? RETURN_MAX_STEP_RATE_S : MAX_STEP_RATE_S;
    if (!NanoStepper::schedule(futureSteps,UPDATE_MS*1000UL,rateBudget)) {
      stopMotors("step_rate_limit"); return;
    }
    thetaServo.writeMicroseconds(lroundf(SERVO_CENTER_US +
                               (next.thetaDeg-90.0f)*SERVO_US_PER_THETA_DEG));
  }
  referenceAngles = next;
  if (brakingDone) beginReturn();
  else if (returning && returnElapsedS>=returnDurationS) {
    if (!returnHoldActive) { returnHoldActive=true; returnHoldStartMs=now; }
    if (uint32_t(now-returnHoldStartMs)>=RETURN_CENTER_HOLD_MS && NanoStepper::position()==0) {
      scanMotion=PAUSED_HOME;
    } else if (uint32_t(now-returnHoldStartMs)>RETURN_CENTER_HOLD_MS+RETURN_TIMEOUT_MARGIN_MS) {
      stopMotors("return_timeout");
    }
  }
}

void formatHundredths(char *output, long value) {
  unsigned long magnitude = value < 0 ? (unsigned long)(-value) : (unsigned long)value;
  snprintf(output, 14, "%s%lu.%02lu", value < 0 ? "-" : "", magnitude/100, magnitude%100);
}

void prepareLog(uint32_t now) {
  if (now-lastPrintMs < PRINT_INTERVAL_MS || logOffset < logLength) return;
  uint32_t elapsed = now-windowStartMs;
  lastPrintMs = now;
  bool fresh = haveFrame && now-lastFrameMs <= ScanConfig::FRESH_FRAME_MS;
  const char *reason = !haveFrame ? "no_frame" :
      (now-lastFrameMs >= SENSOR_TIMEOUT_MS ? "timeout" : (!fresh ? "stale" : latestReason));
  char distance[14] = "NA", theta[14] = "NA", phi[14] = "NA", age[14] = "NA";
  if (haveFrame) snprintf(age, sizeof(age), "%lu", (unsigned long)(now-lastFrameMs));
  if (fresh) {
    if (latestValid) formatHundredths(distance, latestDistanceCm); // cm -> m
    formatHundredths(theta, lroundf(sampleReference.thetaDeg*100));
    formatHundredths(phi, lroundf(sampleReference.phiDeg*100));
  }
  const char *kind = motionFault ? "unavailable" :
      (motorsActive ? "command_reference_rx" : "preview_unpaired");
  if (motionFault) { strcpy(theta, "NA"); strcpy(phi, "NA"); }
  int length = snprintf_P(logBuffer, sizeof(logBuffer),
      PSTR("(r,theta,phi)=(%s,%s,%s); kind=%s; motor=%s; motion=%s; reason=%s; str=%u; age_ms=%s; rx_hz=%lu; valid_hz=%lu; checksum_errors=%lu; scan_id=%lu; sample_id=%lu; rx_ms=%lu\r\n"),
      distance, theta, phi, kind, motorStatus,motionName(),
      reason, latestStrength, age,
      (unsigned long)(elapsed ? framesInWindow*1000UL/elapsed : 0),
      (unsigned long)(elapsed ? validInWindow*1000UL/elapsed : 0), (unsigned long)checksumErrors,
      (unsigned long)latestScanId, (unsigned long)latestSampleId, (unsigned long)lastFrameMs);
  logLength = length > 0 ? (uint16_t)length : 0;
  if (logLength >= sizeof(logBuffer)) logLength = sizeof(logBuffer)-1;
  logOffset = 0;
  framesInWindow = validInWindow = 0;
  windowStartMs = now;
}

void serviceLog() {
  int space = Serial.availableForWrite();
  uint16_t remaining = logLength-logOffset;
  uint16_t count = remaining < 16 ? remaining : 16;
  if (space < int(count)) count = space > 0 ? space : 0;
  if (count) logOffset += Serial.write((const uint8_t *)logBuffer+logOffset, count);
}

void sendCommand(uint8_t id, const uint8_t *payload, uint8_t payloadSize) {
  uint8_t length = payloadSize + 4;
  uint8_t sum = uint8_t(0x5A + length + id);
  Serial.write(uint8_t(0x5A));
  Serial.write(length);
  Serial.write(id);
  for (uint8_t i = 0; i < payloadSize; ++i) {
    Serial.write(payload[i]);
    sum = uint8_t(sum + payload[i]);
  }
  Serial.write(sum);
  Serial.flush();
}

// Startup configuration only. Measurement reception in loop() never waits.
bool waitForReply(uint8_t id, const uint8_t *expected, uint8_t expectedSize) {
  uint8_t reply[32];
  uint8_t used = 0;
  unsigned long started = millis();
  while (millis() - started < 1000) {
    if (!Serial.available()) continue;
    uint8_t value = uint8_t(Serial.read());
    if (used == 0 && value != 0x5A) continue;
    reply[used++] = value;
    if (used == 2 && (reply[1] < 4 || reply[1] > sizeof(reply))) {
      used = 0;
      continue;
    }
    if (used < 2 || used != reply[1]) continue;
    uint8_t sum = 0;
    for (uint8_t i = 0; i < used - 1; ++i) sum = uint8_t(sum + reply[i]);
    bool matches = sum == reply[used - 1] && reply[2] == id &&
                   used == expectedSize + 4;
    for (uint8_t i = 0; matches && i < expectedSize; ++i) {
      matches = reply[i + 3] == expected[i];
    }
    if (matches) return true;
    used = 0;
  }
  return false;
}

bool configureSensor() {
  // Conservative supported integer rates: 500 divided by an integer.
  if (SENSOR_RATE_HZ < 1 || SENSOR_RATE_HZ > 250 ||
      500 % SENSOR_RATE_HZ != 0) return false;
  const uint8_t format[] = {0x01}; // 9-byte frames, distance in cm
  sendCommand(0x05, format, sizeof(format));
  if (!waitForReply(0x05, format, sizeof(format))) return false;
  const uint8_t rate[] = {uint8_t(SENSOR_RATE_HZ), uint8_t(SENSOR_RATE_HZ >> 8)};
  sendCommand(0x03, rate, sizeof(rate));
  if (!waitForReply(0x03, rate, sizeof(rate))) return false;
  if (SAVE_SENSOR_SETTINGS) {
    sendCommand(0x11, nullptr, 0);
    const uint8_t success[] = {0};
    if (!waitForReply(0x11, success, sizeof(success))) return false;
  }
  return true;
}

void recordMeasurement() {
  uint16_t distanceCm = uint16_t(frame[2]) | (uint16_t(frame[3]) << 8);
  uint16_t strength = uint16_t(frame[4]) | (uint16_t(frame[5]) << 8);
  const char *reason = "ok";
  bool valid = true;
  if (strength == 65535) { valid = false; reason = "overexposed"; }
  else if (strength < MIN_STRENGTH) { valid = false; reason = "weak_signal"; }
  else if (distanceCm < MIN_DISTANCE_CM) { valid = false; reason = "near_blind_zone"; }
  else if (distanceCm > MAX_DISTANCE_CM) { valid = false; reason = "out_of_range"; }
  if (valid) ++validInWindow;
  latestDistanceCm = distanceCm;
  latestStrength = strength;
  latestValid = valid;
  latestReason = reason;
  latestScanId = petalSequence;
  latestSampleId = ++sampleSequence;
  // Reception-time command snapshot; NOT measured motor/sensing-time posture.
  sampleReference = referenceAngles;
}

void receiveByte(uint8_t value) {
  // Sliding window resynchronizes after noise or a missing byte.
  frame[frameUsed++] = value;
  if (frameUsed < sizeof(frame)) return;
  if (frame[0] == 0x59 && frame[1] == 0x59) {
    uint8_t sum = 0;
    for (uint8_t i = 0; i < 8; ++i) sum = uint8_t(sum + frame[i]);
    if (sum == frame[8]) {
      unsigned long now = millis();
      ++framesInWindow;
      haveFrame = true;
      lastFrameMs = now;
      recordMeasurement();
      frameUsed = 0;
      return;
    }
    ++checksumErrors;
  }
  for (uint8_t i = 1; i < sizeof(frame); ++i) frame[i - 1] = frame[i];
  frameUsed = sizeof(frame) - 1;
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(UART_BAUD);
  if (CONFIGURATION_ONLY) {
    delay(2000); // Allow TF-Luna to boot before configuration
    configurationSucceeded = configureSensor();
    return;
  }
  Serial.println(F("# TF-Luna: expected 9-byte/cm, 115200 baud; actual sensor settings unverified"));
  Serial.println(F("# (r,theta,phi): m,deg,deg; theta=90 forward, +phi left; every 1000 ms"));
  Serial.println(F("# motor off => preview_unpaired; motor on => command_reference_rx, NOT measured posture"));
  Serial.println(F("# EXPERIMENTAL 1-petal/s steady reference; Timer2 stepper; moving acquisition; hardware following UNVERIFIED"));
  if (ScanConfig::ENABLE_MOTOR_OUTPUT) {
    Serial.println(F("# FULL-CONE motor scan enabled; off-axis radius=60 deg"));
    Serial.println(F("# Manual reference: physically align theta=90, phi=0 BEFORE every power-on/reset; no automatic homing"));
  }
  windowStartMs = lastFrameMs = lastPrintMs = millis();
  initializePauseButton(millis());
  Serial.println(F("# D6 -> GND: pause/return to start reference; press again at paused_home to restart; no physical home detection"));
  initializeScan(millis());
}

void loop() {
  if (CONFIGURATION_ONLY) {
    // Solid LED: expected replies verified. Blinking: failure or no reply.
    digitalWrite(LED_BUILTIN, configurationSucceeded || ((millis() / 250) % 2));
    while (Serial.available()) Serial.read();
    return;
  }
  // Bound each UART batch so motor service cannot starve on a busy input.
  uint8_t budget = 32;
  while (budget-- && Serial.available()) receiveByte(uint8_t(Serial.read()));
  uint32_t now = millis();
  servicePauseButton(now);
  updateTrajectory(now);
  prepareLog(now);
  serviceLog();
}
#endif

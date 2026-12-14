#pragma once

#include <Arduino.h>
#include <BluetoothSerial.h>
#include <driver/uart.h>
#include <esp_system.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "esp32_scan_audio.h"
#include "scan_geometry.h"
#include "scan_scene.h"
#include "body_pose.h"
#include "scene_v3.h"
#include "cue_planner.h"
#include "gy521.h"
#include "landmark_anchor.h"
#include "scan_controller.h"
#include "auto_step_recovery.h"

#if !defined(CONFIG_IDF_TARGET_ESP32) || !defined(CONFIG_BT_SPP_ENABLED)
#error "Select ESP32 Dev Module with Bluetooth Classic SPP for the ESP32-WROOM-32E."
#endif

namespace {
constexpr uint8_t STEPPER_PINS[] = {18, 19, 21, 22};  // ULN2003 IN1..IN4
constexpr uint8_t HALF_STEP_PATTERN[] = {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9};
constexpr uint8_t TF_LUNA_RX = 16;
constexpr uint8_t TF_LUNA_TX = 17;  // Leave unconnected in receive-only operation.
constexpr uint8_t ZERO_BUTTON = 27;  // Normally open, other terminal to ground.
constexpr uint8_t SCAN_BUTTON = 32;  // Normally open, other terminal to ground.
constexpr bool ENABLE_TILT_SERVO = true;
// v3 pipeline (base-mounted GY-521 + nod scan + gravity-aligned scene + cue planner).
// false restores the previous foot-priority scan, level-base classifier and single cue.
constexpr bool ENABLE_PIPELINE_V3 = true;
constexpr float SENSOR_LATENCY_S = 0.010f;  // TF-Luna frame latency (design assumption)
constexpr float DEFAULT_SERVO_LAG_S = 0.045f;  // command -> real tilt incl. 10 ms ZOH; measure (`lag`)
constexpr uint32_t IMU_PERIOD_US = 5000;    // 200 Hz
constexpr uint32_t CUE_PERIOD_MS = 20;
constexpr float SENSOR_TIMEOUT_S = 0.30f;
constexpr float IMU_TIMEOUT_S = 0.10f;
constexpr float DEMO_DOWNWARD_TILT_DEG = 15.0f;  // Match the physical mount, measured below horizontal.
constexpr float DEMO_FIXED_THETA_DEG = 90.0f + DEMO_DOWNWARD_TILT_DEG;
constexpr uint8_t SERVO_PIN = 23;
constexpr uint8_t SERVO_CHANNEL = 0;
constexpr unsigned SERVO_PWM_BITS = 16;
// MG90S/GY-521 calibration, 2026-12-01 (theta fit within 30–150 deg).
constexpr float SERVO_CENTER_US = 1629.43f;
constexpr float SERVO_US_PER_THETA_DEG = 12.4572f;
// Full-path command bounds; check installed travel before starting the scan.
constexpr float SERVO_MIN_THETA_DEG = 30.0f;
constexpr float SERVO_MAX_THETA_DEG = 150.0f;  // printed gimbal: +/-60 deg vertical travel
// v2 carrier: beam clears the gimbal down to theta 167; keep 150 until SG90 travel is measured (scan_config.h).
constexpr float SERVO_STEP_DEG = 0.8f;
constexpr uint32_t SERVO_SETTLE_MS = 500;
constexpr uint32_t DEBOUNCE_MS = 30;
constexpr unsigned long UART_BAUD = 115200;
// 28BYJ-48/GY-521 horizontal calibration, 2026-12-01. Positive phi points left.
constexpr int PHI_DIRECTION = -1;
// 28BYJ-48 scale: scale-ring reading 2026-12-09 (the 12/01 GY-521 value 4671.8 was wrong).
constexpr float STEPS_PER_DEG = 4320.0f / 360.0f;  // 2026-12-09: +/-720 half-steps = +/-60 deg on the scale ring
// Legacy auto scan used when the v3 controller is unavailable.
// The precessing rosette is defined in scan_geometry.h.
// 60 deg cone = printed gimbal travel theta 30..150, phi -60..60. The Nano runs pi rad/s (1 petal/s),
// whose phi peak (~201 deg/s = ~2600 half-steps/s here) exceeds the 650 us step scheduler, so the
// ESP32 runs pi/2 rad/s (1 petal per 2 s, phi peak ~101 deg/s). Design value, not measured tracking.
constexpr float ROSETTE_RADIUS_DEG = 60.0f;
constexpr double ROSETTE_PHASE_RATE_RAD_S = 1.5707963267948966;
constexpr double ROSETTE_RAMP_S = 5.0;  // smoothstep start-up, as the Nano rosette
constexpr uint32_t SERVO_UPDATE_MS = 20;
constexpr uint32_t LEGACY_AUTO_STEP_TICK_US = 250;
constexpr uint32_t LEGACY_AUTO_STEP_INTERVAL_US = 650;
constexpr float LAYER_MAX_PHI_DEG = 20.0f;
constexpr int AZIMUTH_COUNT = 21;
constexpr int SAMPLES_PER_AZIMUTH = 3;
constexpr uint32_t STEP_INTERVAL_US = 10000;
constexpr uint32_t AUTO_STALL_US = 25000;
constexpr uint32_t SETTLE_MS = 250;
constexpr uint32_t ACQUIRE_TIMEOUT_MS = 200;
constexpr int TRANSITION_FRAMES = 2;
static_assert(AZIMUTH_COUNT > 1 && AZIMUTH_COUNT % 2 == 1, "The azimuth grid must include forward.");
static_assert(DEMO_DOWNWARD_TILT_DEG > 0.0f && DEMO_FIXED_THETA_DEG <= (90.0f + ROSETTE_RADIUS_DEG),
              "Set DEMO_DOWNWARD_TILT_DEG above 0 and at most 60 degrees below horizontal.");
static_assert(SERVO_MIN_THETA_DEG == (90.0f - ROSETTE_RADIUS_DEG) && SERVO_MAX_THETA_DEG == (90.0f + ROSETTE_RADIUS_DEG),
              "Servo limits must equal the rosette envelope (theta 30..150, the printed gimbal travel).");
static_assert(ROSETTE_PHASE_RATE_RAD_S * 64.2 * STEPS_PER_DEG <
                  1.0e6 / (((LEGACY_AUTO_STEP_INTERVAL_US + LEGACY_AUTO_STEP_TICK_US - 1) /
                            LEGACY_AUTO_STEP_TICK_US) * LEGACY_AUTO_STEP_TICK_US),
              "Rosette phi peak (~64.2 deg per rad of phase) must stay below the step scheduler limit.");
static_assert(1.0e6 / (ScanCtl::autoStepIntervalUs * STEPS_PER_DEG) <= 70.0,
              "Consecutive v3 half-steps must satisfy the 70 deg/s motion budget.");

enum class ScanState { Idle, TiltSettling, Moving, Settling, Acquiring, Returning, Continuous, Homing };
struct CommandBuffer {
  char text[32];
  size_t length = 0;
  bool overflow = false;
};
// ms: when queued; live: map stream line (M/P) that is dropped instead of sent late.
struct BluetoothLine { char text[208]; uint32_t ms; bool live; };

// SPP output (2026-12-09). BluetoothSerial sends one buffer of up to 330 bytes per write and waits for the
// stack's ack. Line-by-line writes (one ~110-byte pose line every 50 ms while idle) could not keep up while
// A2DP streamed to the earphones: the 2026-12-09 demo log shows the stream falling 2-3.4 s behind. Lines are
// now gathered for up to SPP_BATCH_MS into writes near SPP_BATCH_BYTES (3 x 330), at most one write waits
// inside BluetoothSerial, and map lines older than SPP_STALE_MS are dropped (status lines never are).
constexpr uint32_t SPP_BATCH_MS = 30, SPP_STALE_MS = 500;
constexpr size_t SPP_BATCH_BYTES = 990;
constexpr UBaseType_t SPP_QUEUE_LINES = 32;  // back from 48: heap is short with A2DP + SPP (27 KB free seen)
uint32_t sppQueueDrops = 0, sppStaleDrops = 0, sppWrites = 0, sppBytes = 0;

struct Button {
  uint8_t pin;
  bool raw;
  bool stable;
  uint32_t changedMs;

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    raw = stable = digitalRead(pin) == LOW;
  }

  bool pressed(uint32_t nowMs) {
    const bool down = digitalRead(pin) == LOW;
    if (down != raw) {
      raw = down;
      changedMs = nowMs;
    }
    if (raw == stable || nowMs - changedMs < DEBOUNCE_MS) return false;
    stable = raw;
    return stable;
  }
};

BluetoothSerial bluetooth;
QueueHandle_t bluetoothQueue = nullptr;
QueueHandle_t usbOutputQueue = nullptr;
bool bluetoothReady = false;
CommandBuffer usbCommand{};
ScanState state = ScanState::Idle;
bool referenceSet = false;
bool publishLabels = false;
// Demo map stream (`map on`): world-frame points "M,..." per valid sample and head pose "P,..." at 20 Hz
// for scripts/demo_map_server.py. POINT lines are suppressed while it is on (Bluetooth bandwidth).
bool mapMode = false;
bool mapDetail = false;
uint32_t lastPoseOutMs = 0;
constexpr uint32_t POSE_OUT_MS = 50;
constexpr uint32_t POSE_OUT_A2DP_MS = 100;  // halves the pose bandwidth while the earphones stream
ScanScene::Classifier scene;
bool servoReady = false;
bool servoActive = false;
float commandedThetaDeg = 90.0f;
uint32_t lastServoUpdateMs = 0;
uint32_t sweepPass = 0;
uint32_t autoStepPass = 0;
int64_t autoStartUs = 0;
int64_t lastMotionUs = 0;
int64_t lastAutoTickUs = 0;
esp_timer_handle_t autoStepTimer = nullptr;
portMUX_TYPE autoStepLock = portMUX_INITIALIZER_UNLOCKED;
// Stepper timer load (esp_timer task, core 0, shared with Bluetooth and the A2DP feed); reset by `bt`.
std::atomic<uint32_t> timerBusyUs{0}, timerMaxUs{0};

bool autoStepping = false;
const char* autoStepFault = nullptr;
struct AutoStepLag {
  int64_t timeUs;
  int target, emitted;
  float velocity, acceleration;
  uint32_t tickGapUs, peakTickGapUs, sinceStepUs;
} pendingStepLag{};
AutoStepRecovery stepRecovery;
int64_t lastAutoClockUs = 0;
uint32_t peakAutoTickGapUs = 0;
bool pendingStepResume = false;
struct LoopTiming {
  uint32_t motionUs, sceneUs, sensorUs, commandsUs, audioUs;
  int64_t endUs;
} lastLoopTiming{};
struct EmittedStepMotion {
  int64_t sampledUs = 0;
  int position = 0;
  float velocity = 0, acceleration = 0;

  void sample(int64_t nowUs, int emitted) {
    const int64_t dtUs = nowUs - sampledUs;
    if (dtUs < 20000) return;
    const float inverseDt = 1.0e6f / dtUs;
    const float nextVelocity = (emitted - position) * inverseDt;
    acceleration = (nextVelocity - velocity) * inverseDt;
    velocity = nextVelocity;
    position = emitted;
    sampledUs = nowUs;
  }
} emittedStepMotion;
int64_t lastFrameUs = 0;
bool sensorTimeoutReported = false;
Button zeroButton{ZERO_BUTTON, false, false, 0};
Button scanButton{SCAN_BUTTON, false, false, 0};
int stepPosition = 0;
int stepTarget = 0;
uint8_t stepPhase = 0;
int azimuthIndex = 0;
int samplesAtAzimuth = 0;
int framesToDiscard = 0;
uint32_t lastStepUs = 0;
uint32_t stateSinceMs = 0;
uint32_t scanId = 0;
uint32_t sampleId = 0;
unsigned scanSampleCount = 0;
float thetaDeg = 90.0f;
uint8_t sensorFrame[9];
size_t sensorFrameUsed = 0;

// ---- v3 pipeline state ----
Preferences settings;
BodyPose::Estimator bodyPose;
SceneV3::Scene sceneV3;
CuePlanner::Planner cuePlanner;
Anchor::Anchor landmarkAnchor;   // walls/posts against heading and position drift
// Corridor scan (rosette until the floor is found). Runs in the step timer task at 1 kHz; the pipeline context
// comes from loop() at the cue rate. Both are guarded by autoStepLock.
ScanCtl::Controller scanCtl;
ScanCtl::Context scanCtx;
float ctlThetaDeg = 90.0f;
ScanCtl::Mode ctlMode = ScanCtl::Mode::Rosette;
int64_t lastCtlScanUs = -1;
float lastYawForRate = 0, yawRateDps = 0;
uint32_t lastLandmarkOutMs = 0;
bool imuReady = false;
float accelOffsetG[3] = {0, 0, 0};
float servoLagS = DEFAULT_SERVO_LAG_S;
float strideOverrideM = NAN;            // NAN = learned from the user height
int64_t epochUs = 0;            // v3 time origin; moved at every scan start
int64_t lastImuReadUs = 0;
float lastImuT = -1e9f, lastSensorT = -1e9f;
uint32_t imuReadErrors = 0;
uint32_t lastCueMs = 0;
bool v3Scanning = false;        // stays true after a motor fault so the fault cue keeps sounding
const char* v3MotorFault = nullptr;
CuePlanner::Type lastCueType = CuePlanner::Type::Idle;
const char* lastCueReason = "";
struct ThetaCommand { float t, theta; };
constexpr int THETA_HISTORY = 64;
ThetaCommand thetaHistory[THETA_HISTORY];
int thetaCount = 0;

float v3Time(int64_t us) { return (us - epochUs) * 1e-6f; }

void recordTheta(float t, float theta) {
  if (thetaCount == THETA_HISTORY) {
    memmove(thetaHistory, thetaHistory + 1, sizeof(ThetaCommand) * (THETA_HISTORY - 1));
    --thetaCount;
  }
  thetaHistory[thetaCount++] = {t, theta};
}

// Commanded tilt, linearly interpolated between the 20 ms servo updates (as pipeline_v3.js thetaAt).
float thetaAt(float t, float& rate) {
  rate = 0;
  if (thetaCount == 0) return thetaDeg;
  for (int i = thetaCount - 1; i > 0; --i) {
    const ThetaCommand& a = thetaHistory[i - 1];
    const ThetaCommand& b = thetaHistory[i];
    if (a.t <= t) {
      rate = (b.theta - a.theta) / (b.t - a.t);
      return t >= b.t ? b.theta : a.theta + rate * (t - a.t);
    }
  }
  return thetaHistory[0].theta;
}

void transmitBluetooth(void*) {
  static uint8_t batch[SPP_BATCH_BYTES + sizeof(BluetoothLine::text)];
  BluetoothLine line;
  for (;;) {
    if (xQueueReceive(bluetoothQueue, &line, portMAX_DELAY) != pdTRUE) continue;
    const uint32_t startMs = millis();
    size_t used = 0;
    for (;;) {
      if (line.live && millis() - line.ms > SPP_STALE_MS) {
        ++sppStaleDrops;
      } else {
        const size_t length = strlen(line.text);
        memcpy(batch + used, line.text, length);
        used += length;
      }
      const uint32_t waited = millis() - startMs;
      if (used >= SPP_BATCH_BYTES || waited >= SPP_BATCH_MS ||
          xQueueReceive(bluetoothQueue, &line, pdMS_TO_TICKS(SPP_BATCH_MS - waited)) != pdTRUE) break;
    }
    if (used == 0 || !bluetooth.hasClient()) continue;
    bluetooth.write(batch, used);
    ++sppWrites;
    sppBytes += used;
    // Keep at most one write waiting inside BluetoothSerial (its own queue would add seconds of delay);
    // meanwhile new lines collect in bluetoothQueue and go out together in the next write.
    bluetooth.flush();
  }
}

void serviceUsbOutput() {
  static BluetoothLine line{};
  static size_t offset = 0, length = 0;
  if (usbOutputQueue == nullptr) return;
  if (offset == length) {
    if (xQueueReceive(usbOutputQueue, &line, 0) != pdTRUE) return;
    offset = 0;
    length = strlen(line.text);
  }
  // Write only what fits in the UART FIFO. Keep the remainder for the next loop.
  const int written = uart_tx_chars(UART_NUM_0, line.text + offset, length - offset);
  if (written > 0) offset += written;
}

void queueBluetoothLine(BluetoothLine line, bool live = false) {
  line.ms = millis();
  line.live = live;
  if (xQueueSend(bluetoothQueue, &line, 0) != pdTRUE) ++sppQueueDrops;
}

// Copy one output line; a line longer than the buffer is cut but keeps its newline (a cut `bt` line used to run
// into the next P line).
void setLineText(BluetoothLine& line, const char* text) {
  const int n = snprintf(line.text, sizeof(line.text), "%s\n", text);
  if (n < 0 || n >= int(sizeof(line.text))) { line.text[sizeof(line.text) - 2] = '\n'; line.text[sizeof(line.text) - 1] = '\0'; }
}

void queueBluetoothLine(const char* text) {
  BluetoothLine line{};
  setLineText(line, text);
  queueBluetoothLine(line);
}

const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power_on";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt_watchdog";
    case ESP_RST_TASK_WDT: return "task_watchdog";
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "other";
  }
}

void publish(const char* text, bool movingPoint = false) {
  BluetoothLine line{};
  setLineText(line, text);
  // Reserve room for diagnostics when continuous map traffic fills an output.
  if (usbOutputQueue != nullptr && (!movingPoint || uxQueueSpacesAvailable(usbOutputQueue) > 4)) {
    xQueueSend(usbOutputQueue, &line, 0);
  } else if (usbOutputQueue == nullptr && Serial.availableForWrite() >= static_cast<int>(strlen(line.text))) {
    uart_tx_chars(UART_NUM_0, line.text, strlen(line.text));
  }
  if (bluetoothReady && bluetooth.hasClient()) {
    if (!movingPoint || uxQueueSpacesAvailable(bluetoothQueue) > 4) queueBluetoothLine(line, movingPoint);
    else ++sppQueueDrops;
  }
}

// "bt": both Bluetooth links and the SPP output counters since boot (line BT), then memory and the A2DP feed
// since the previous `bt` (line BTA). Two lines: one did not fit the 208-byte output line.
void publishBluetoothStatus() {
  char text[200];
  snprintf(text, sizeof(text), "BT,spp=%d,a2dp=%s,streaming=%d,avrc=%d,auto_reconnect=%d,reconnects=%lu,spp_writes=%lu,spp_kb=%lu,"
           "queue_drops=%lu,stale_drops=%lu,queued=%u",
           bluetoothReady && bluetooth.hasClient() ? 1 : 0, ScanAudio::connectionName(), ScanAudio::a2dpPlaying.load() ? 1 : 0,
           ScanAudio::avrcConnected.load() ? 1 : 0, ScanAudio::autoReconnect ? 1 : 0,
           static_cast<unsigned long>(ScanAudio::reconnectAttempts),
           static_cast<unsigned long>(sppWrites), static_cast<unsigned long>(sppBytes / 1024),
           static_cast<unsigned long>(sppQueueDrops), static_cast<unsigned long>(sppStaleDrops),
           bluetoothQueue ? unsigned(uxQueueMessagesWaiting(bluetoothQueue)) : 0U);
  publish(text);
  const uint32_t callbacks = ScanAudio::a2dpCallbacks.exchange(0), frames = ScanAudio::a2dpFrames.exchange(0),
                 gapUs = ScanAudio::a2dpMaxGapUs.exchange(0), renderUs = ScanAudio::a2dpMaxRenderUs.exchange(0);
  static uint32_t lastStatusMs = 0;  // first `bt`: counts since boot
  const uint32_t nowMs = millis(), spanMs = max<uint32_t>(1, nowMs - lastStatusMs);
  lastStatusMs = nowMs;
  snprintf(text, sizeof(text), "BTA,heap=%lu,heap_min=%lu,heap_block=%lu,a2dp_cb_hz=%.1f,a2dp_frames_hz=%.0f,a2dp_gap_max_ms=%.1f,"
           "a2dp_render_max_us=%lu,timer_cpu_pct=%.1f,timer_max_us=%lu,span_s=%.1f",
           static_cast<unsigned long>(ESP.getFreeHeap()), static_cast<unsigned long>(ESP.getMinFreeHeap()),
           static_cast<unsigned long>(ESP.getMaxAllocHeap()), callbacks * 1000.0f / spanMs, frames * 1000.0f / spanMs,
           gapUs / 1000.0f, static_cast<unsigned long>(renderUs), timerBusyUs.exchange(0) / (10.0f * spanMs),
           static_cast<unsigned long>(timerMaxUs.exchange(0)), spanMs / 1000.0f);
  publish(text);
}

void publishPlanes() {
  if (!publishLabels) return;
  char ground[16] = "unknown";
  char ceiling[16] = "unknown";
  if (isfinite(scene.groundZM())) snprintf(ground, sizeof(ground), "%.3f", scene.groundZM());
  if (isfinite(scene.ceilingZM())) snprintf(ceiling, sizeof(ceiling), "%.3f", scene.ceilingZM());
  char text[40];
  snprintf(text, sizeof(text), "PLANES,%s,%s", ground, ceiling);
  publish(text);
}

void writeCoils(uint8_t mask) {
  for (size_t index = 0; index < sizeof(STEPPER_PINS); ++index) {
    digitalWrite(STEPPER_PINS[index], (mask & (1U << index)) ? HIGH : LOW);
  }
}

void serviceStepper(int target, uint32_t nowUs, uint32_t intervalUs) {
  if (stepPosition == target || nowUs - lastStepUs < intervalUs) return;
  const bool forward = target > stepPosition;
  stepPhase = (stepPhase + (forward ? 1 : 7)) & 7;
  writeCoils(HALF_STEP_PATTERN[stepPhase]);
  stepPosition += forward ? 1 : -1;
  lastStepUs = nowUs;
}

int phiToHalfSteps(float phiDeg) {
  return lroundf(phiDeg * STEPS_PER_DEG) * PHI_DIRECTION;
}

// Rosette phase after elapsedS: integral of rate * smoothstep(t / ramp); phases wrapped separately.
double rosettePhase(double elapsedS) {
  if (elapsedS <= 0) return 0;
  const double u = elapsedS / ROSETTE_RAMP_S;
  return ROSETTE_PHASE_RATE_RAD_S * (u < 1.0 ? ROSETTE_RAMP_S * u * u * u * (1.0 - 0.5 * u) : elapsedS - 0.5 * ROSETTE_RAMP_S);
}

Rosette::Angles rosetteAt(double elapsedS) {
  const double tau = rosettePhase(elapsedS);
  double beta = fmod(Rosette::BETA_ZERO + Rosette::GAMMA * tau, Rosette::TWO_PI_F);
  if (beta < 0) beta += Rosette::TWO_PI_F;
  return Rosette::evaluate(float(fmod(tau, Rosette::TWO_PI_F)), float(beta), ROSETTE_RADIUS_DEG);
}

bool useScanController = false;
int ctlPhiSteps = 0;

void tickAutoStepperBody();
void tickAutoStepper(void*) {
  const int64_t startUs = esp_timer_get_time();
  tickAutoStepperBody();
  const uint32_t us = uint32_t(esp_timer_get_time() - startUs);
  timerBusyUs.fetch_add(us);
  if (us > timerMaxUs.load()) timerMaxUs.store(us);
}

void tickAutoStepperBody() {
  static uint32_t controlTicks = 0;
  portENTER_CRITICAL(&autoStepLock);
  if (!autoStepping) {
    portEXIT_CRITICAL(&autoStepLock);
    return;
  }
  const int64_t nowUs = esp_timer_get_time();
  const int64_t startedUs = autoStartUs;
  const bool resumed = stepRecovery.advance(nowUs, nowUs - lastAutoClockUs, stepPosition == ctlPhiSteps);
  lastAutoClockUs = nowUs;
  const int64_t scanUs = stepRecovery.scanUs;
  const bool catchingUp = stepRecovery.catchingUp;
  const bool adaptive = useScanController;
  const int64_t previousControlUs = lastCtlScanUs;
  int target = ctlPhiSteps;
  float tilt = ctlThetaDeg;
  ScanCtl::Mode mode = ctlMode;
  portEXIT_CRITICAL(&autoStepLock);

  const double elapsedS = scanUs * 1e-6;
  bool controlUpdated = false;
  if (!catchingUp && adaptive) {
    // A paused scan clock also pauses the controller integrators.
    if ((++controlTicks >= ScanCtl::autoControlTicks || previousControlUs < 0) && scanUs != previousControlUs) {
      controlTicks = 0;
      portENTER_CRITICAL(&autoStepLock);
      const ScanCtl::Context ctx = scanCtx;
      portEXIT_CRITICAL(&autoStepLock);
      if (previousControlUs < 0) scanCtl.reset();
      const float dt = previousControlUs < 0 ? ScanCtl::autoControlPeriodS
                                           : fminf(2 * ScanCtl::autoControlPeriodS, (scanUs - previousControlUs) * 1e-6f);
      const ScanCtl::Output o = scanCtl.step(float(elapsedS), dt, ctx);
      target = phiToHalfSteps(o.phiDeg);
      tilt = o.thetaDeg;
      mode = o.mode;
      controlUpdated = true;
    }
  } else if (!catchingUp) {
    const Rosette::Angles angles = rosetteAt(elapsedS);
    target = phiToHalfSteps(angles.phiDeg);
    tilt = angles.thetaDeg;
  }

  // Recheck the run after evaluating outside the lock so STOP can cancel this step.
  portENTER_CRITICAL(&autoStepLock);
  if (autoStepping && autoStartUs == startedUs) {
    const int64_t tickUs = esp_timer_get_time();
    const int64_t tickGapUs = tickUs - lastAutoTickUs;
    if (tickGapUs > AUTO_STALL_US) {
      autoStepFault = "ERROR,auto_step_scheduler_stall";
    } else {
      if (controlUpdated) lastCtlScanUs = scanUs;
      ctlPhiSteps = target;
      ctlThetaDeg = tilt;
      ctlMode = mode;
      if (tickGapUs > peakAutoTickGapUs) peakAutoTickGapUs = tickGapUs;
      emittedStepMotion.sample(tickUs, stepPosition);
      if (stepRecovery.startIfLagged(abs(target - stepPosition))) {
        pendingStepLag = {tickUs, target, stepPosition, emittedStepMotion.velocity, emittedStepMotion.acceleration,
                          static_cast<uint32_t>(tickGapUs), peakAutoTickGapUs, static_cast<uint32_t>(tickUs) - lastStepUs};
      }
      if (resumed && !stepRecovery.catchingUp) pendingStepResume = true;
      const uint32_t intervalUs = stepRecovery.catchingUp ? AutoStepRecovery::catchUpIntervalUs
                              : adaptive ? ScanCtl::autoStepIntervalUs : LEGACY_AUTO_STEP_INTERVAL_US;
      serviceStepper(target, static_cast<uint32_t>(tickUs), intervalUs);
      autoStepPass = uint32_t(rosettePhase(elapsedS) / Rosette::PI_F);
    }
    lastAutoTickUs = tickUs;
    if (autoStepFault != nullptr) {
      autoStepping = false;
      writeCoils(0);
    }
  }
  portEXIT_CRITICAL(&autoStepLock);
}

void setReference() {
  scene.reset();
  stepPosition = 0;
  stepTarget = 0;
  stepPhase = 0;
  writeCoils(HALF_STEP_PATTERN[stepPhase]);
  referenceSet = true;
  publish("ZERO,0");
}

void reportPendingStepMotion() {
  portENTER_CRITICAL(&autoStepLock);
  const AutoStepLag lag = pendingStepLag;
  const bool resumed = pendingStepResume;
  pendingStepLag.timeUs = 0;
  pendingStepResume = false;
  portEXIT_CRITICAL(&autoStepLock);
  if (resumed) publish("MOTION,step_lag_resumed");
  if (lag.timeUs == 0) return;
  char line[sizeof(BluetoothLine::text)];
  snprintf(line, sizeof(line), "MOTION,step_lag,t_us=%lld,target=%d,emitted=%d,v_hs_s=%.1f,a_hs_s2=%.1f,tick_us=%lu,max_tick_us=%lu,since_step_us=%lu",
           static_cast<long long>(lag.timeUs), lag.target, lag.emitted, lag.velocity, lag.acceleration,
           static_cast<unsigned long>(lag.tickGapUs), static_cast<unsigned long>(lag.peakTickGapUs),
           static_cast<unsigned long>(lag.sinceStepUs));
  publish(line);
}

const char* stopAutoStepper() {
  if (state != ScanState::Continuous) return nullptr;
  portENTER_CRITICAL(&autoStepLock);
  autoStepping = false;
  const char* fault = autoStepFault;
  portEXIT_CRITICAL(&autoStepLock);
  esp_timer_stop(autoStepTimer);
  return fault;
}

void clearScanCues(const char* motorFault = nullptr) {
  scene.reset();
  ScanAudio::clearCue();
  v3MotorFault = motorFault;
  v3Scanning = ENABLE_PIPELINE_V3 && motorFault != nullptr;  // keep sounding the fault cue
  if (!v3Scanning) ScanAudio::clearPlan();
}

void stopScan(const char* motorFault = nullptr) {
  stopAutoStepper();
  state = ScanState::Idle;
  stepTarget = stepPosition;
  referenceSet = false;
  writeCoils(0);
  if (servoReady) ledcWrite(SERVO_CHANNEL, 0);
  servoActive = false;
  clearScanCues(motorFault);
  publish("STOPPED");
  reportPendingStepMotion();
}

void writeServoAngle(float angle) {
  const float pulseUs = SERVO_CENTER_US + (angle - 90.0f) * SERVO_US_PER_THETA_DEG;
  ledcWrite(SERVO_CHANNEL, lroundf(pulseUs * (1UL << SERVO_PWM_BITS) / 20000.0f));
}

void requestTilt(float angle) {
  thetaDeg = angle;
  if (servoReady && !servoActive) {
    commandedThetaDeg = 90.0f;
    writeServoAngle(commandedThetaDeg);
    lastServoUpdateMs = millis();
    servoActive = true;
  }
}

void serviceTilt(uint32_t nowMs) {
  if (!servoActive || commandedThetaDeg == thetaDeg || nowMs - lastServoUpdateMs < SERVO_UPDATE_MS) return;
  const float delta = thetaDeg - commandedThetaDeg;
  commandedThetaDeg = fabsf(delta) <= SERVO_STEP_DEG ? thetaDeg :
                     commandedThetaDeg + copysignf(SERVO_STEP_DEG, delta);
  writeServoAngle(commandedThetaDeg);
  lastServoUpdateMs = nowMs;
}

void startHome() {
  if (state == ScanState::Homing) return;
  if (!referenceSet) {
    publish("ERROR,align_forward_and_send_zero");
    return;
  }
  if (ENABLE_TILT_SERVO && !servoReady) {
    publish("ERROR,tilt_servo_unavailable");
    return;
  }
  const char* fault = stopAutoStepper();
  if (fault != nullptr) {
    state = ScanState::Idle;
    stopScan("motor");
    publish(fault);
    return;
  }
  state = ScanState::Homing;
  stepTarget = 0;
  if (servoReady) requestTilt(90.0f);
  clearScanCues();
  publish("HOME,returning");
  reportPendingStepMotion();
}

void setWaypoint(int index) {
  constexpr int intervals = AZIMUTH_COUNT - 1;
  const float phiDeg = LAYER_MAX_PHI_DEG * (2 * index - intervals) / intervals;
  stepTarget = phiToHalfSteps(phiDeg);
  state = ScanState::Moving;
}

void beginLayer(float angle) {
  requestTilt(angle);
  ++scanId;
  scanSampleCount = 0;
  azimuthIndex = 0;
  char text[48];
  snprintf(text, sizeof(text), "BEGIN,%lu,%.2f", static_cast<unsigned long>(scanId), thetaDeg);
  publish(text);
  if (servoReady) {
    stateSinceMs = millis();
    state = ScanState::TiltSettling;
  } else {
    setWaypoint(azimuthIndex);
  }
}

void finishPass() {
  char text[48];
  snprintf(text, sizeof(text), "END,%lu,%u", static_cast<unsigned long>(scanId), scanSampleCount);
  publish(text);
}

void beginContinuousPass(uint32_t pass) {
  sweepPass = pass;
  ++scanId;
  scanSampleCount = 0;
  char text[48];
  if (servoReady) {
    snprintf(text, sizeof(text), "BEGIN,%lu,rosette", static_cast<unsigned long>(scanId));
  } else {
    snprintf(text, sizeof(text), "BEGIN,%lu,rosette_fixed,%.2f", static_cast<unsigned long>(scanId), thetaDeg);
  }
  publish(text);
}

void startRosette() {
  if (ENABLE_TILT_SERVO && !servoReady) {
    publish("ERROR,tilt_servo_unavailable");
  } else if (servoReady && (SERVO_MIN_THETA_DEG > (90.0f - ROSETTE_RADIUS_DEG) ||
                           SERVO_MAX_THETA_DEG < (90.0f + ROSETTE_RADIUS_DEG))) {
    publish("ERROR,verify_servo_limits_30_to_150");
  } else if (!referenceSet) {
    publish("ERROR,align_forward_and_send_zero");
  } else if (servoActive && commandedThetaDeg != 90.0f) {
    publish("ERROR,stop_and_align_horizontal");
  } else if (autoStepTimer == nullptr) {
    publish("ERROR,auto_step_timer_unavailable");
  } else {
    requestTilt(servoReady ? 90.0f : DEMO_FIXED_THETA_DEG);
    Serial2.flush(false);
    sensorFrameUsed = 0;
    sensorTimeoutReported = false;
    scene.reset();
    state = ScanState::Continuous;
    lastMotionUs = lastFrameUs = esp_timer_get_time();
    if (ENABLE_PIPELINE_V3) {
      // Move the v3 time origin to now so float seconds stay precise; pose keeps its bias.
      const float shift = -v3Time(lastMotionUs);
      bodyPose.shiftTime(shift);
      lastImuT += shift;
      epochUs = lastMotionUs;
      lastSensorT = 0;
      thetaCount = 0;
      recordTheta(0, servoReady ? 90.0f : DEMO_FIXED_THETA_DEG);
      sceneV3.reset(true);
      cuePlanner.reset();
      landmarkAnchor.reset();
      scanCtx = ScanCtl::Context();
      useScanController = servoReady;  // adaptive scan needs the tilt servo
      v3MotorFault = nullptr;
      v3Scanning = true;
      lastCueType = CuePlanner::Type::Idle;
    }
    portENTER_CRITICAL(&autoStepLock);
    autoStartUs = lastAutoTickUs = lastAutoClockUs = lastMotionUs;
    lastCtlScanUs = -1;
    ctlPhiSteps = stepPosition;
    ctlThetaDeg = 90.0f;
    ctlMode = ScanCtl::Mode::Rosette;
    autoStepPass = 0;
    autoStepFault = nullptr;
    stepRecovery = AutoStepRecovery();
    emittedStepMotion = EmittedStepMotion();
    emittedStepMotion.sampledUs = lastMotionUs;
    emittedStepMotion.position = stepPosition;
    pendingStepLag = {};
    pendingStepResume = false;
    peakAutoTickGapUs = 0;
    autoStepping = true;
    portEXIT_CRITICAL(&autoStepLock);
    if (esp_timer_start_periodic(autoStepTimer,
                                 useScanController ? ScanCtl::autoTickUs : LEGACY_AUTO_STEP_TICK_US) != ESP_OK) {
      stopScan();
      publish("ERROR,auto_step_timer_start_failed");
      return;
    }
    beginContinuousPass(0);
    publishPlanes();
  }
}

void serviceContinuous(int64_t nowUs) {
  portENTER_CRITICAL(&autoStepLock);
  const char* stepFault = autoStepFault;
  const uint32_t pass = autoStepPass;
  const float tilt = ctlThetaDeg;
  portEXIT_CRITICAL(&autoStepLock);
  if (stepFault != nullptr || nowUs - lastMotionUs > AUTO_STALL_US) {
    stopScan("motor");
    publish(stepFault != nullptr ? stepFault : "ERROR,auto_scheduler_stall");
    if (stepFault == nullptr) {
      char line[sizeof(BluetoothLine::text)];
      snprintf(line, sizeof(line), "MOTION,scheduler_stall,loop_us=%lu,motion_us=%lu,scene_us=%lu,sensor_us=%lu,cmd_us=%lu,audio_us=%lu,idle_us=%lu",
               static_cast<unsigned long>(nowUs - lastMotionUs), static_cast<unsigned long>(lastLoopTiming.motionUs),
               static_cast<unsigned long>(lastLoopTiming.sceneUs), static_cast<unsigned long>(lastLoopTiming.sensorUs),
               static_cast<unsigned long>(lastLoopTiming.commandsUs), static_cast<unsigned long>(lastLoopTiming.audioUs),
               static_cast<unsigned long>(nowUs - lastLoopTiming.endUs));
      publish(line);
    }
    return;
  }
  reportPendingStepMotion();
  lastMotionUs = nowUs;
  const uint32_t nowMs = millis();
  if (servoReady && nowMs - lastServoUpdateMs >= SERVO_UPDATE_MS) {
    thetaDeg = commandedThetaDeg = tilt;
    writeServoAngle(commandedThetaDeg);
    lastServoUpdateMs = nowMs;
    if (ENABLE_PIPELINE_V3) recordTheta(v3Time(nowUs), commandedThetaDeg);
  }
  if (pass != sweepPass) {
    finishPass();
    beginContinuousPass(pass);
  }
}

void outputSample(bool hasFrame, uint16_t distanceCm, uint16_t strength, const char* reason) {
  const auto timeUs = static_cast<unsigned long long>(esp_timer_get_time());
  portENTER_CRITICAL(&autoStepLock);
  const int emittedSteps = stepPosition;
  portEXIT_CRITICAL(&autoStepLock);
  const float phiDeg = (emittedSteps * PHI_DIRECTION) / STEPS_PER_DEG;
  const bool continuous = state == ScanState::Continuous;
  ++sampleId;
  ++scanSampleCount;
  if (!continuous) ++samplesAtAzimuth;

  char text[160];
  const int prefixLength = snprintf(text, sizeof(text), "POINT,%lu,%lu,%llu,%s,%.2f,%.3f,",
                                    static_cast<unsigned long>(scanId), static_cast<unsigned long>(sampleId),
                                    timeUs, hasFrame ? "rx" : "timeout", thetaDeg, phiDeg);
  char* data = text + prefixLength;
  const size_t remaining = sizeof(text) - static_cast<size_t>(prefixLength);
  ScanScene::Detection detection{ScanScene::Surface::Unknown, ScanScene::Risk::None};
  if (ENABLE_PIPELINE_V3 && continuous && hasFrame) {
    // v3: time-align with the base pose and the lag-corrected tilt, classify in the level frame.
    lastSensorT = v3Time(static_cast<int64_t>(timeUs));
    SceneV3::Sample sample{};
    sample.t = lastSensorT - SENSOR_LATENCY_S;
    sample.valid = reason == nullptr;
    sample.r = distanceCm / 100.0f;
    sample.thetaDeg = thetaAt(sample.t - servoLagS, sample.thetaRateDps);
    sample.phiDeg = phiDeg;
    sample.nearBlind = reason != nullptr && strcmp(reason, "near_blind_zone") == 0;
    SceneV3::Observation obs;
    BodyPose::Pose pose;
    const bool poseOk = imuReady && bodyPose.poseAt(sample.t, pose);
    if (poseOk) {
      const BodyPose::State st = bodyPose.state();
      sample.dz = BodyPose::neckDz(bodyPose.P, pose.pitch, st.pitch0);
      obs = sceneV3.observe(sample, pose, st.still, fmaxf(st.stillFor, st.standFor), st.biasReady);
      char event[48];
      if (sceneV3.takeEvent(event, sizeof(event))) publish(event);
      // Landmark anchoring: a frozen wall/post seen again corrects the pose and the recent scene memory.
      if (st.biasReady && (obs.hasWallFit || obs.hasPostFit)) {
        const Anchor::Correction c = landmarkAnchor.update(sample.t, st.pose, obs);
        if (c.valid) {
          bodyPose.correct(c.dyaw, c.dx, c.dy);
          sceneV3.transform(st.pose.x, st.pose.y, c.dyaw, c.dx, c.dy);
        }
      }
    }
    if (mapMode) {
      // World frame: odometry x/y and height above the learned floor.
      const bool mapped = poseOk && sample.valid && isfinite(obs.H);
      static const char codes[] = {'u', 'g', 'd', 'c', 'o', 'w', 'b', 'v'};
      char coordinates[48] = ",,";
      if (mapped) {
        const float c = cosf(pose.yaw), sn = sinf(pose.yaw);
        const float wx = pose.x + obs.p[0] * c - obs.p[1] * sn, wy = pose.y + obs.p[0] * sn + obs.p[1] * c;
        snprintf(coordinates, sizeof(coordinates), "%.3f,%.3f,%.3f", wx, wy, obs.H);
      }
      if (mapped || mapDetail) {
        char line[sizeof(BluetoothLine::text)];
        int n = snprintf(line, sizeof(line), "%c,%llu,%s,%c", mapped ? 'M' : 'R', timeUs / 1000,
                         coordinates, codes[uint8_t(obs.surface)]);
        if (mapDetail && n > 0 && n < int(sizeof(line))) {
          char range[12] = "";
          if (sample.valid) snprintf(range, sizeof(range), "%.3f", sample.r);
          n += snprintf(line + n, sizeof(line) - n, ",%lu,%lu,%.2f,%.3f,%s,%u,%d,%s,%lld",
                        static_cast<unsigned long>(scanId), static_cast<unsigned long>(sampleId),
                        sample.thetaDeg, sample.phiDeg, range, unsigned(strength), int(sample.valid),
                        reason == nullptr ? "ok" : reason, static_cast<long long>(timeUs / 1000) - lroundf(SENSOR_LATENCY_S * 1000));
        }
        if (n > 0 && n < int(sizeof(line)) - 1) publish(line, true);
      }
      return;
    }
    // Rewrite the prefix with the tilt actually used (command shifted by the servo lag).
    const int v3Prefix = snprintf(text, sizeof(text), "POINT,%lu,%lu,%llu,rx,%.2f,%.3f,",
                                  static_cast<unsigned long>(scanId), static_cast<unsigned long>(sampleId),
                                  timeUs, sample.thetaDeg, phiDeg);
    data = text + v3Prefix;
    const size_t room = sizeof(text) - static_cast<size_t>(v3Prefix);
    if (reason == nullptr) {
      snprintf(data, room, "%.3f,%.4f,%.4f,%.4f,%u,1,ok", sample.r, obs.p[0], obs.p[1], obs.p[2],
               static_cast<unsigned>(strength));
    } else {
      snprintf(data, room, ",,,,%u,0,%s", static_cast<unsigned>(strength), reason);
    }
    if (publishLabels) {
      const bool candidate = obs.surface == SceneV3::Surface::Obstacle || obs.surface == SceneV3::Surface::Wall ||
                             obs.surface == SceneV3::Surface::Drop || obs.surface == SceneV3::Surface::Void;
      const size_t length = strlen(data);
      snprintf(data + length, room - length, ",%s,%s", SceneV3::surfaceName(obs.surface),
               candidate ? "candidate" : "none");
    }
    publish(text, continuous);
    return;
  }
  if (reason == nullptr) {
    const float r = distanceCm / 100.0f;
    // Beam origin is the v2 carrier's TF-Luna face, not the pivot (SceneV3::SENSOR_FWD_M / SENSOR_UP_M).
    auto point = ScanScene::pointAtRange(r, thetaDeg, phiDeg);
    float origin[3];
    SceneV3::sensorOrigin(thetaDeg, phiDeg, SceneV3::SENSOR_FWD_M, SceneV3::SENSOR_UP_M, origin);
    point.x += origin[0];
    point.y += origin[1];
    point.z += origin[2];
    const bool hadGround = isfinite(scene.groundZM()), hadCeiling = isfinite(scene.ceilingZM());
    detection = scene.observe(point, static_cast<uint32_t>(timeUs / 1000));
    if ((!hadGround && isfinite(scene.groundZM())) || (!hadCeiling && isfinite(scene.ceilingZM()))) {
      publishPlanes();
    }
    snprintf(data, remaining, "%.3f,%.4f,%.4f,%.4f,%u,1,ok",
             r, point.x, point.y, point.z, static_cast<unsigned>(strength));
    if (detection.risk != ScanScene::Risk::None) {
      ScanAudio::setCue(distanceCm, point.x, point.y, point.z, detection.risk == ScanScene::Risk::Urgent);
    }
  } else if (hasFrame) {
    snprintf(data, remaining, ",,,,%u,0,%s", static_cast<unsigned>(strength), reason);
  } else {
    snprintf(data, remaining, ",,,,,0,%s", reason);
  }
  if (publishLabels) {
    const size_t length = strlen(data);
    snprintf(data + length, remaining - length, ",%s,%s",
             ScanScene::surfaceName(detection.surface), ScanScene::riskName(detection.risk));
  }
  publish(text, continuous);
}

void acceptFrame() {
  if (state == ScanState::Continuous) {
    lastFrameUs = esp_timer_get_time();
    sensorTimeoutReported = false;
  } else {
    if (state != ScanState::Acquiring || samplesAtAzimuth >= SAMPLES_PER_AZIMUTH) return;
    if (framesToDiscard > 0) {
      --framesToDiscard;
      return;
    }
  }

  const uint16_t distanceCm = uint16_t(sensorFrame[2]) | (uint16_t(sensorFrame[3]) << 8);
  const uint16_t strength = uint16_t(sensorFrame[4]) | (uint16_t(sensorFrame[5]) << 8);
  const char* reason = nullptr;
  if (strength == 65535) reason = "overexposed";
  else if (strength < 100) reason = "weak_signal";
  else if (distanceCm < 20) reason = "near_blind_zone";
  else if (distanceCm > 800) reason = "outside_demo_range";
  outputSample(true, distanceCm, strength, reason);
}

void receiveSensorByte(uint8_t value) {
  sensorFrame[sensorFrameUsed++] = value;
  if (sensorFrameUsed < sizeof(sensorFrame)) return;
  if (sensorFrame[0] == 0x59 && sensorFrame[1] == 0x59) {
    uint8_t checksum = 0;
    for (size_t index = 0; index < sizeof(sensorFrame) - 1; ++index) checksum += sensorFrame[index];
    if (checksum == sensorFrame[8]) {
      acceptFrame();
      sensorFrameUsed = 0;
      return;
    }
  }
  memmove(sensorFrame, sensorFrame + 1, sizeof(sensorFrame) - 1);
  sensorFrameUsed = sizeof(sensorFrame) - 1;
}

void serviceScan(uint32_t nowMs) {
  switch (state) {
    case ScanState::Continuous:
      if (!sensorTimeoutReported && esp_timer_get_time() - lastFrameUs >= ACQUIRE_TIMEOUT_MS * 1000) {
        sensorTimeoutReported = true;
        ScanAudio::clearCue();
        outputSample(false, 0, 0, "no_fresh_frame");
      }
      break;
    case ScanState::Idle:
      break;
    case ScanState::Homing:
      if (stepPosition == stepTarget &&
          (!servoReady || (commandedThetaDeg == thetaDeg && nowMs - lastServoUpdateMs >= SERVO_SETTLE_MS))) {
        state = ScanState::Idle;
        publish("HOME,done");
      }
      break;
    case ScanState::TiltSettling:
      if (commandedThetaDeg == thetaDeg && nowMs - stateSinceMs >= SERVO_SETTLE_MS &&
          nowMs - lastServoUpdateMs >= SERVO_SETTLE_MS) setWaypoint(azimuthIndex);
      break;
    case ScanState::Moving:
      if (stepPosition == stepTarget && (!servoReady || commandedThetaDeg == thetaDeg)) {
        stateSinceMs = nowMs;
        state = ScanState::Settling;
      }
      break;
    case ScanState::Settling:
      if (nowMs - stateSinceMs >= SETTLE_MS && !Serial2.available()) {
        sensorFrameUsed = 0;
        framesToDiscard = TRANSITION_FRAMES;
        samplesAtAzimuth = 0;
        stateSinceMs = nowMs;
        state = ScanState::Acquiring;
      }
      break;
    case ScanState::Acquiring:
      if (nowMs - stateSinceMs >= ACQUIRE_TIMEOUT_MS) {
        while (samplesAtAzimuth < SAMPLES_PER_AZIMUTH) outputSample(false, 0, 0, "no_fresh_frame");
      }
      if (samplesAtAzimuth == SAMPLES_PER_AZIMUTH) {
        if (++azimuthIndex < AZIMUTH_COUNT) {
          setWaypoint(azimuthIndex);
        } else {
          stepTarget = 0;
          state = ScanState::Returning;
        }
      }
      break;
    case ScanState::Returning:
      if (stepPosition == stepTarget) {
        state = ScanState::Idle;
        finishPass();
        ScanAudio::clearCue();
        publish("DONE");
      }
      break;
  }
}

// Default gimbal pivot height above the floor, head straight (user, 2026-12-09: 150 cm). A wrong value is
// corrected by the floor relock (scene_v3.h).
constexpr float DEFAULT_HEIGHT_M = 1.50f;

void applySettings() {
  // Per-user values are learned by default (NAN = auto); a stored number is an optional override.
  // Pivot height prior: DEFAULT_HEIGHT_M unless `height X` (stored) or `height auto` (stored NAN = learn).
  sceneV3.P.sensorHeightM = settings.getFloat("height", DEFAULT_HEIGHT_M);
  sceneV3.P.userHeightM = settings.getFloat("user", NAN);
  strideOverrideM = settings.getFloat("stride", NAN);
  servoLagS = settings.getFloat("lag", DEFAULT_SERVO_LAG_S);
  accelOffsetG[0] = settings.getFloat("ax", 0.0f);
  accelOffsetG[1] = settings.getFloat("ay", 0.0f);
  accelOffsetG[2] = settings.getFloat("az", 0.0f);
}

void publishSettings() {
  char text[170];
  // "auto" = learned from the floor; the value after it is the current estimate (nan before the floor lock).
  char h[24], u[24], st[24];
  if (isfinite(sceneV3.P.sensorHeightM)) snprintf(h, sizeof(h), "%.3f", sceneV3.P.sensorHeightM);
  else snprintf(h, sizeof(h), "auto:%.3f", sceneV3.floorH());
  if (isfinite(sceneV3.P.userHeightM)) snprintf(u, sizeof(u), "%.2f", sceneV3.P.userHeightM);
  else snprintf(u, sizeof(u), "auto:%.2f", sceneV3.userHeight());
  if (isfinite(strideOverrideM)) snprintf(st, sizeof(st), "%.2f", strideOverrideM);
  else snprintf(st, sizeof(st), "auto(cadence,h=%.2f)", bodyPose.P.userHeightM);
  snprintf(text, sizeof(text), "SETTINGS,height=%s,user=%s,stride=%s,lag_ms=%.1f,level=%+.4f/%+.4f/%+.4f,imu=%s",
           h, u, st, servoLagS * 1000.0f, accelOffsetG[0], accelOffsetG[1], accelOffsetG[2], imuReady ? "ok" : "missing");
  publish(text);
}

void publishPose() {
  const BodyPose::State st = bodyPose.state();
  char text[170];
  snprintf(text, sizeof(text), "POSE,roll=%.2f,pitch=%.2f,yaw=%.1f,heading=%.1f,speed=%.2f,still=%d,still_s=%.1f,bias_ready=%d,"
           "bias=%.2f/%.2f/%.2f,imu=%s,read_errors=%lu",
           st.pose.roll / BodyPose::DEG, st.pose.pitch / BodyPose::DEG, st.pose.yaw / BodyPose::DEG,
           st.pose.heading / BodyPose::DEG, st.pose.speed,
           st.still, st.stillFor, st.biasReady, st.bias[0], st.bias[1], st.bias[2],
           !imuReady ? "missing" : st.ok ? "ok" : "bad", static_cast<unsigned long>(imuReadErrors));
  publish(text);
}

// Base flat on a level table and still: store the accelerometer offset that makes it read (0, 0, 1) g.
void calibrateLevel() {
  if (!imuReady) { publish("ERROR,imu_missing"); return; }
  const float zero[3] = {0, 0, 0};
  float sum[3] = {0, 0, 0}, lo[3] = {9, 9, 9}, hi[3] = {-9, -9, -9};
  int n = 0;
  for (int i = 0; i < 200; ++i) {
    Gy521::Sample smp;
    if (Gy521::read(smp, zero)) {
      for (int k = 0; k < 3; ++k) {
        sum[k] += smp.accelG[k];
        lo[k] = fminf(lo[k], smp.accelG[k]);
        hi[k] = fmaxf(hi[k], smp.accelG[k]);
      }
      ++n;
    }
    delay(5);
  }
  if (n < 150) { publish("ERROR,imu_read_failed"); return; }
  float offset[3];
  for (int k = 0; k < 3; ++k) {
    if (hi[k] - lo[k] > 0.03f) { publish("ERROR,level_not_still"); return; }
    offset[k] = sum[k] / n - (k == 2 ? 1.0f : 0.0f);
  }
  if (fabsf(offset[0]) > 0.15f || fabsf(offset[1]) > 0.15f || fabsf(offset[2]) > 0.15f) {
    publish("ERROR,level_offset_too_large_check_table_or_axis_map");
    return;
  }
  settings.putFloat("ax", offset[0]);
  settings.putFloat("ay", offset[1]);
  settings.putFloat("az", offset[2]);
  applySettings();
  bodyPose.resetKeepBias();
  publishSettings();
}

// Settings commands (all optional; per-user values are learned from the floor by default):
// "height 1.60" / "height auto" (m, gimbal pivot = tilt/pan axis crossing above floor, head straight), "user 1.70" / "user auto",
// "stride 0.70" / "stride auto", "lag 45" (ms, servo command -> real tilt), "level" (once per device),
// "settings".
bool runSettingsCommand(const char* command) {
  struct Item { const char* name; const char* key; float lo, hi, scale; };
  static const Item items[] = {
    {"height ", "height", 0.5f, 2.0f, 1.0f}, {"user ", "user", 1.0f, 2.2f, 1.0f},
    {"stride ", "stride", 0.3f, 1.2f, 1.0f}, {"lag ", "lag", 0.0f, 150.0f, 0.001f},
  };
  if (strcmp(command, "settings") == 0) { publishSettings(); return true; }
  if (strcmp(command, "level") == 0) { calibrateLevel(); return true; }
  for (const char* key : {"height", "user", "stride"}) {
    char autoCommand[16];
    snprintf(autoCommand, sizeof(autoCommand), "%s auto", key);
    if (strcmp(command, autoCommand) == 0) {
      settings.putFloat(key, NAN);
      applySettings();
      publishSettings();
      return true;
    }
  }
  for (const Item& item : items) {
    const size_t len = strlen(item.name);
    if (strncmp(command, item.name, len) != 0) continue;
    char* end = nullptr;
    const float value = strtof(command + len, &end);
    if (end == command + len || *end != '\0' || !isfinite(value) || value < item.lo || value > item.hi) {
      publish("ERROR,setting_out_of_range");
    } else {
      settings.putFloat(item.key, value * item.scale);
      applySettings();
      publishSettings();
    }
    return true;
  }
  return false;
}

void serviceV3(int64_t nowUs) {
  if (imuReady && nowUs - lastImuReadUs >= IMU_PERIOD_US) {
    lastImuReadUs = nowUs;
    Gy521::Sample smp;
    if (Gy521::read(smp, accelOffsetG)) {
      lastImuT = v3Time(nowUs);
      bodyPose.update(lastImuT, smp.gyroDps, smp.accelG);
    } else {
      ++imuReadErrors;
    }
  }
  const uint32_t nowMs = millis();
  if (nowMs - lastCueMs < CUE_PERIOD_MS) return;
  lastCueMs = nowMs;
  const float now = v3Time(nowUs);
  const BodyPose::State st = bodyPose.state();
  const bool running = state == ScanState::Continuous;
  const char* fault = v3MotorFault != nullptr ? "motor" :
                      (running && now - lastSensorT > SENSOR_TIMEOUT_S) ? "sensor_timeout" :
                      (!imuReady || !st.ok || now - lastImuT > IMU_TIMEOUT_S) ? "imu" :
                      // Start-up: stand still, head straight, until the gyro bias and the floor are found.
                      (!st.biasReady || !isfinite(sceneV3.floorH())) ? "startup_stand_still" : nullptr;
  // Learned user height (floor anchor + crown) feeds the cadence-based step length.
  bodyPose.P.stepLengthM = strideOverrideM;  // NAN = cadence-based step-length model
  if (isfinite(sceneV3.floorH())) bodyPose.P.userHeightM = sceneV3.userHeight();
  const SceneV3::Risks risks = running ? sceneV3.assess(now, st.pose) : SceneV3::Risks();
  const CuePlanner::Cue cue = cuePlanner.plan(now, v3Scanning, fault, risks, st.pose.yaw / BodyPose::DEG);
  if (mapMode && nowMs - lastPoseOutMs >= (ScanAudio::a2dpPlaying.load() ? POSE_OUT_A2DP_MS : POSE_OUT_MS)) {
    lastPoseOutMs = nowMs;
    // Head pose for the demo viewer; zs = sensor height above the floor including the neck rotation.
    const float zs = sceneV3.floorH() + BodyPose::neckDz(bodyPose.P, st.pose.pitch, st.pitch0);
    char line[sizeof(BluetoothLine::text)];
    portENTER_CRITICAL(&autoStepLock);
    const char scanMode = ScanCtl::modeCode(ctlMode);
    portEXIT_CRITICAL(&autoStepLock);
    const int n = snprintf(line, sizeof(line), "P,%llu,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.2f,%s,%s,%.3f,%.2f,%c,%c,%d,%.3f,%.3f,%.3f",
             static_cast<unsigned long long>(nowUs / 1000), st.pose.x, st.pose.y, zs, st.pose.yaw / BodyPose::DEG,
             st.pose.pitch / BodyPose::DEG, st.pose.roll / BodyPose::DEG, st.pose.heading / BodyPose::DEG,
             st.pose.speed, CuePlanner::typeName(cue.type), cue.reason[0] ? cue.reason : "-", sceneV3.floorH(),
             landmarkAnchor.uncertainty(st.pose), landmarkAnchor.lastKind(now), useScanController ? scanMode : '-',
             int(cue.freeSide), cue.targetX, cue.targetY, cue.targetZ);
    if (n > 0 && n < int(sizeof(line)) - 1) {
      if (mapDetail) {
        const int extra = snprintf(line + n, sizeof(line) - n, ",%.1f,%.1f,%.3f,%.3f",
                                   cue.rawAzimuthDeg, cue.azimuthDeg, cue.distanceM, cue.intervalS);
        if (extra < 0 || extra >= int(sizeof(line)) - n - 1) line[n] = '\0';
      }
      publish(line, true);
    }
  }
  if (mapMode && nowMs - lastLandmarkOutMs >= 2000) {
    // Frozen landmarks for the demo viewer: W = wall segment endpoints, Q = post, WEND = end of the set.
    lastLandmarkOutMs = nowMs;
    char line[64];
    for (int i = 0; i < landmarkAnchor.lineCount(); ++i) {
      const Anchor::Line& L = landmarkAnchor.line(i);
      if (!landmarkAnchor.mature(L, st.pose.dist)) continue;
      snprintf(line, sizeof(line), "W,%.2f,%.2f,%.2f,%.2f", L.cx + L.ux * L.lo, L.cy + L.uy * L.lo,
               L.cx + L.ux * L.hi, L.cy + L.uy * L.hi);
      publish(line, true);
    }
    for (int i = 0; i < landmarkAnchor.postCount(); ++i) {
      snprintf(line, sizeof(line), "Q,%.2f,%.2f", landmarkAnchor.post(i).x, landmarkAnchor.post(i).y);
      publish(line, true);
    }
    publish("WEND", true);
  }
  if (cue.type == CuePlanner::Type::Idle) ScanAudio::clearPlan();
  else ScanAudio::setPlan(uint8_t(cue.type), uint8_t(cue.band), cue.pan, cue.intervalS);
  // Head yaw rate (for the audio latency compensation) and the extra cue fields.
  {
    float d = st.pose.yaw - lastYawForRate;
    d = atan2f(sinf(d), cosf(d));
    yawRateDps += (d / (CUE_PERIOD_MS * 1e-3f) / BodyPose::DEG - yawRateDps) * 0.5f;
    lastYawForRate = st.pose.yaw;
  }
  ScanAudio::setPlanExtra(cue.loomSemitones, cue.freeSide, cue.azimuthDeg, yawRateDps);
  // Pipeline context for the adaptive scan controller.
  {
    ScanCtl::Context ctx;
    ctx.valid = running && st.biasReady && isfinite(sceneV3.floorH());
    // Aim with the floor-corrected attitude, as the points are classified.
    ctx.roll = st.pose.roll + sceneV3.rollCorr(); ctx.pitch = st.pose.pitch + sceneV3.pitchCorr(); ctx.yaw = st.pose.yaw; ctx.heading = st.pose.heading;
    ctx.floorH = sceneV3.floorH();
    ctx.speed = st.pose.speed;  // step-count walking speed: sets the ring distance and revisit deadlines
    portENTER_CRITICAL(&autoStepLock);
    scanCtx = ctx;
    portEXIT_CRITICAL(&autoStepLock);
  }
  if (cue.type != lastCueType || strcmp(cue.reason, lastCueReason) != 0) {
    lastCueType = cue.type;
    lastCueReason = cue.reason;
    char text[96];
    snprintf(text, sizeof(text), "CUE,%s,%s,%s,%.2f,%.0f,floor=%.3f,health=%.2f", CuePlanner::typeName(cue.type),
             cue.reason, SceneV3::bandName(cue.band), cue.distanceM, cue.azimuthDeg, sceneV3.floorH(),
             risks.floorHealth);
    publish(text);
  }
}

void runCommand(const char* command) {
  if (strcmp(command, "bt") == 0) {
    publishBluetoothStatus();
    return;
  }
  if (strcmp(command, "tone") == 0) {
    // 3 s of 880 Hz pulses on the earphones and the DAC, whatever the scan state (audio path check).
    ScanAudio::testToneUntilMs.store(millis() + 3000);
    publish("AUDIO,test_tone,3s");
    return;
  }
  if (strcmp(command, "ping") == 0) {
    publish("PONG,1");
    return;
  }
  if (strcmp(command, "stop") == 0) {
    stopScan();
    return;
  }
  if (strcmp(command, "home") == 0) {
    startHome();
    return;
  }
  if (strcmp(command, "labels on") == 0 || strcmp(command, "labels off") == 0) {
    publishLabels = strcmp(command, "labels on") == 0;
    publish(publishLabels ? "LABELS,on" : "LABELS,off");
    publishPlanes();
    return;
  }
  if (ENABLE_PIPELINE_V3 && (strcmp(command, "map on") == 0 || strcmp(command, "map off") == 0 ||
                            strcmp(command, "map detail") == 0)) {
    mapMode = strcmp(command, "map off") != 0;
    mapDetail = strcmp(command, "map detail") == 0;
    publish(mapDetail ? "MAP,detail" : mapMode ? "MAP,on" : "MAP,off");
    if (mapMode) publishSettings();  // the 3D viewer shows whether the floor height is learned or a stored override
    return;
  }
  if (ENABLE_PIPELINE_V3 && strcmp(command, "pose") == 0) {
    publishPose();
    return;
  }
  if (strcmp(command, "airpods") == 0) {
    ScanAudio::connectAirPods(ScanAudio::targetAddress);
    return;
  }
  if (strcmp(command, "airpods off") == 0) {
    ScanAudio::disconnectAirPods();
    return;
  }
  if (strncmp(command, "airpods ", 8) == 0) {
    esp_bd_addr_t address{};
    if (!ScanAudio::parseAddress(command + 8, address)) {
      publish("AUDIO,use_airpods_XX:XX:XX:XX:XX:XX");
    } else {
      ScanAudio::connectAirPods(address);
    }
    return;
  }
  if (state != ScanState::Idle) {
    publish("ERROR,scan_in_progress");
    return;
  }
  if (ENABLE_PIPELINE_V3 && runSettingsCommand(command)) return;
  if (strcmp(command, "zero") == 0) {
    setReference();
    return;
  }
  if (strcmp(command, "auto") == 0) {
    startRosette();
    return;
  }
  if (strncmp(command, "scan ", 5) == 0) {
    const char* value = command + 5;
    char* end = nullptr;
    const float angle = strtof(value, &end);
    if (end == value || *end != '\0' || !isfinite(angle) || angle < 0.0f || angle > 180.0f) {
      publish("ERROR,theta_must_be_0_to_180");
    } else if (servoReady && (angle < SERVO_MIN_THETA_DEG || angle > SERVO_MAX_THETA_DEG)) {
      publish("ERROR,theta_outside_servo_limits");
    } else if (!referenceSet) {
      publish("ERROR,align_forward_and_send_zero");
    } else {
      beginLayer(angle);
    }
    return;
  }
  publish("ERROR,unknown_command");
}

void serviceScanButton(uint32_t nowMs) {
  if (!scanButton.pressed(nowMs)) return;
  if (state != ScanState::Idle) {
    stopScan();
    return;
  }
  // With fixed tilt, pressing the button confirms that the operator has aligned phi to zero.
  if (!ENABLE_TILT_SERVO && !referenceSet) setReference();
  startRosette();
}

void serviceCommands(Stream& serial, CommandBuffer& buffer) {
  for (size_t count = 0; count < sizeof(buffer.text) && serial.available(); ++count) {
    const int value = serial.read();
    if (value < 0 || value == '\r') continue;
    if (value == '\n') {
      if (buffer.overflow) {
        publish("ERROR,command_too_long");
      } else if (buffer.length > 0) {
        buffer.text[buffer.length] = '\0';
        runCommand(buffer.text);
      }
      buffer.length = 0;
      buffer.overflow = false;
    } else if (buffer.length < sizeof(buffer.text) - 1) {
      buffer.text[buffer.length++] = static_cast<char>(value);
    } else {
      buffer.overflow = true;
    }
  }
}

void serviceBluetoothCommands() {
  static CommandBuffer command{};
  static bool hadClient = false;
  const bool hasClient = bluetoothReady && bluetooth.hasClient();
  if (hasClient != hadClient) {
    hadClient = hasClient;
    command = {};
    if (hasClient) {
      queueBluetoothLine("SPP,connected");
      char line[48];
      snprintf(line, sizeof(line), "BOOT,reset_reason=%s", resetReason());
      queueBluetoothLine(line);
      if (ScanAudio::a2dpPlaying.load()) queueBluetoothLine("AUDIO,airpods_streaming");
    }
  }
  if (hasClient) serviceCommands(bluetooth, command);
}
}  // namespace

void ScanAudio::reportStatus(const char* format, ...) {
  char message[96];
  va_list args;
  va_start(args, format);
  vsnprintf(message, sizeof(message), format, args);
  va_end(args);
  publish(message);
}

void setup() {
  for (uint8_t pin : STEPPER_PINS) pinMode(pin, OUTPUT);
  writeCoils(0);
  Serial.begin(UART_BAUD);
  Serial.printf("BOOT,reset_reason=%s\n", resetReason());
  Serial2.begin(UART_BAUD, SERIAL_8N1, TF_LUNA_RX, TF_LUNA_TX);
  esp_timer_create_args_t stepTimerConfig{};
  stepTimerConfig.callback = tickAutoStepper;
  stepTimerConfig.dispatch_method = ESP_TIMER_TASK;
  stepTimerConfig.name = "auto_step";
  stepTimerConfig.skip_unhandled_events = true;
  if (esp_timer_create(&stepTimerConfig, &autoStepTimer) != ESP_OK) autoStepTimer = nullptr;
  zeroButton.begin();
  scanButton.begin();
  if (ENABLE_PIPELINE_V3) {
    settings.begin("tfv3", false);
    // One-time move to the 1.50 m default: replaces whatever height was stored before (12/09 units had 0.80).
    if (!settings.getBool("hdef150", false)) {
      settings.putFloat("height", DEFAULT_HEIGHT_M);
      settings.putBool("hdef150", true);
    }
    applySettings();
    imuReady = Gy521::begin();
    epochUs = esp_timer_get_time();
    Serial.println(imuReady ? "IMU,gy521_ready" : "IMU,gy521_missing");
  }
  if (ENABLE_TILT_SERVO && ledcSetup(SERVO_CHANNEL, 50, SERVO_PWM_BITS) > 0) {
    ledcAttachPin(SERVO_PIN, SERVO_CHANNEL);
    servoReady = true;
  }
  Serial.println(ScanAudio::startLocalDac() ? "AUDIO,dac_ready" : "AUDIO,dac_error");
  bluetoothQueue = xQueueCreate(SPP_QUEUE_LINES, sizeof(BluetoothLine));
  Serial.println(ScanAudio::startClassicController() ? "BT,controller=classic" : "BT,controller=default");
  if (bluetoothQueue != nullptr && bluetooth.begin("TF-Luna-3D")) {
    bluetoothReady = xTaskCreate(transmitBluetooth, "spp_tx", 4096, nullptr, 1, nullptr) == pdPASS;
    Serial.println(ScanAudio::startA2dp() ? "AUDIO,a2dp_initializing" : "AUDIO,a2dp_error");
  }
  Serial.println(bluetoothReady ? "READY,bluetooth_spp" : "READY,usb_only");
  usbOutputQueue = xQueueCreate(16, sizeof(BluetoothLine));
  if (usbOutputQueue == nullptr) Serial.println("ERROR,usb_output_unavailable");
}

void loop() {
  const int64_t startUs = esp_timer_get_time();
  if (state == ScanState::Continuous) serviceContinuous(startUs);
  const int64_t motionEndUs = esp_timer_get_time();
  if (ENABLE_PIPELINE_V3) serviceV3(motionEndUs);
  const int64_t sceneEndUs = esp_timer_get_time();
  for (int count = 0; count < 128 && Serial2.available(); ++count) {
    const int value = Serial2.read();
    if (value >= 0) receiveSensorByte(static_cast<uint8_t>(value));
  }
  const int64_t sensorEndUs = esp_timer_get_time();
  serviceCommands(Serial, usbCommand);
  serviceBluetoothCommands();
  const uint32_t now = millis();
  if (zeroButton.pressed(now)) runCommand("zero");
  serviceScanButton(now);
  const int64_t commandEndUs = esp_timer_get_time();
  ScanAudio::serviceA2dp(now);
  if (state != ScanState::Continuous) {
    serviceTilt(millis());
    serviceStepper(stepTarget, micros(), STEP_INTERVAL_US);
  }
  serviceScan(millis());
  serviceUsbOutput();
  const int64_t endUs = esp_timer_get_time();
  lastLoopTiming = {static_cast<uint32_t>(motionEndUs - startUs), static_cast<uint32_t>(sceneEndUs - motionEndUs),
                    static_cast<uint32_t>(sensorEndUs - sceneEndUs), static_cast<uint32_t>(commandEndUs - sensorEndUs),
                    static_cast<uint32_t>(endUs - commandEndUs), endUs};
  delay(1);
}

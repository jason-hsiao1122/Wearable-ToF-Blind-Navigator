#include <Arduino.h>
#include <BluetoothSerial.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32) || !defined(CONFIG_BT_SPP_ENABLED)
#error "Select ESP32 Dev Module with Bluetooth Classic SPP for the ESP32-WROOM-32E."
#endif

namespace {
constexpr uint8_t STEPPER_PINS[] = {18, 19, 21, 22};  // ULN2003 IN1..IN4
constexpr uint8_t HALF_STEP_PATTERN[] = {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9};
constexpr uint8_t TF_LUNA_RX = 16;
constexpr uint8_t TF_LUNA_TX = 17;  // Leave unconnected in receive-only operation.
constexpr unsigned long UART_BAUD = 115200;
constexpr int HALF_STEPS_PER_REV = 4096;  // Provisional calibration from the Nano.
constexpr int MAX_HALF_STEPS = 228;      // About 20 degrees either side of center.
constexpr int AZIMUTH_COUNT = 21;
constexpr int SAMPLES_PER_AZIMUTH = 3;
constexpr uint32_t STEP_INTERVAL_US = 10000;
constexpr uint32_t SETTLE_MS = 250;
constexpr uint32_t ACQUIRE_TIMEOUT_MS = 200;
constexpr int TRANSITION_FRAMES = 2;
constexpr float DEG_TO_RADIANS = 0.017453292519943295f;
// Printed gimbal v2 carrier: the TF-Luna front-face centre sits this far ahead of / above the tilt-pan
// pivot at theta 90 and turns with both axes (same values as SceneV3::SENSOR_FWD_M / SENSOR_UP_M).
constexpr float SENSOR_FWD_M = 0.02175f;
constexpr float SENSOR_UP_M = 0.038f;

enum class ScanState { Idle, Moving, Settling, Acquiring, Returning };
struct CommandBuffer {
  char text[32];
  size_t length = 0;
  bool overflow = false;
};
struct BluetoothLine { char text[176]; };

BluetoothSerial bluetooth;
QueueHandle_t bluetoothQueue = nullptr;
bool bluetoothReady = false;
CommandBuffer usbCommand{};
CommandBuffer bluetoothCommand{};
ScanState state = ScanState::Idle;
bool referenceSet = false;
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

void transmitBluetooth(void*) {
  BluetoothLine line;
  for (;;) {
    if (xQueueReceive(bluetoothQueue, &line, portMAX_DELAY) == pdTRUE && bluetooth.hasClient()) {
      bluetooth.write(reinterpret_cast<const uint8_t*>(line.text), strlen(line.text));
    }
  }
}

void publish(const char* text) {
  Serial.println(text);
  if (bluetoothReady && bluetooth.hasClient()) {
    BluetoothLine line{};
    snprintf(line.text, sizeof(line.text), "%s\n", text);
    xQueueSend(bluetoothQueue, &line, 0);  // A stalled Bluetooth receiver cannot pause scanning.
  }
}

void writeCoils(uint8_t mask) {
  for (size_t index = 0; index < sizeof(STEPPER_PINS); ++index) {
    digitalWrite(STEPPER_PINS[index], (mask & (1U << index)) ? HIGH : LOW);
  }
}

void setAzimuth(int index) {
  constexpr int intervals = AZIMUTH_COUNT - 1;
  stepTarget = -MAX_HALF_STEPS + (2 * MAX_HALF_STEPS * index + intervals / 2) / intervals;
  state = ScanState::Moving;
}

void serviceStepper(uint32_t nowUs) {
  if (stepPosition == stepTarget || nowUs - lastStepUs < STEP_INTERVAL_US) return;
  const bool forward = stepTarget > stepPosition;
  stepPhase = (stepPhase + (forward ? 1 : 7)) & 7;
  writeCoils(HALF_STEP_PATTERN[stepPhase]);
  stepPosition += forward ? 1 : -1;
  lastStepUs = nowUs;
}

void outputSample(bool hasFrame, uint16_t distanceCm, uint16_t strength, const char* reason) {
  const auto timeUs = static_cast<unsigned long long>(esp_timer_get_time());
  const float phiDeg = stepPosition * (360.0f / HALF_STEPS_PER_REV);
  ++sampleId;
  ++scanSampleCount;
  ++samplesAtAzimuth;

  char text[160];
  const int prefixLength = snprintf(text, sizeof(text), "POINT,%lu,%lu,%llu,%s,%.2f,%.3f,",
                                    static_cast<unsigned long>(scanId), static_cast<unsigned long>(sampleId),
                                    timeUs, hasFrame ? "rx" : "timeout", thetaDeg, phiDeg);
  char* data = text + prefixLength;
  const size_t remaining = sizeof(text) - static_cast<size_t>(prefixLength);
  if (reason == nullptr) {
    const float r = distanceCm / 100.0f;
    const float theta = thetaDeg * DEG_TO_RADIANS;
    const float phi = phiDeg * DEG_TO_RADIANS;
    // Beam origin = fwd along the beam + up along the carrier's up (theta 90 = level, +theta = down).
    const float fwd = SENSOR_FWD_M + r;
    const float horizontal = fwd * sinf(theta) - SENSOR_UP_M * cosf(theta);
    snprintf(data, remaining, "%.3f,%.4f,%.4f,%.4f,%u,1,ok",
             r, horizontal * cosf(phi), horizontal * sinf(phi), fwd * cosf(theta) + SENSOR_UP_M * sinf(theta),
             static_cast<unsigned>(strength));
  } else if (hasFrame) {
    snprintf(data, remaining, ",,,,%u,0,%s", static_cast<unsigned>(strength), reason);
  } else {
    snprintf(data, remaining, ",,,,,0,%s", reason);
  }
  publish(text);
}

void acceptFrame() {
  if (state != ScanState::Acquiring || samplesAtAzimuth >= SAMPLES_PER_AZIMUTH) return;
  if (framesToDiscard > 0) {
    --framesToDiscard;
    return;
  }

  const uint16_t distanceCm = uint16_t(sensorFrame[2]) | (uint16_t(sensorFrame[3]) << 8);
  const uint16_t strength = uint16_t(sensorFrame[4]) | (uint16_t(sensorFrame[5]) << 8);
  const char* reason = nullptr;
  if (strength == 65535) reason = "overexposed";
  else if (strength < 100) reason = "weak_signal";
  else if (distanceCm < 20 || distanceCm > 800) reason = "outside_demo_range";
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
    case ScanState::Idle:
      break;
    case ScanState::Moving:
      if (stepPosition == stepTarget) {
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
          setAzimuth(azimuthIndex);
        } else {
          stepTarget = 0;
          state = ScanState::Returning;
        }
      }
      break;
    case ScanState::Returning:
      if (stepPosition == stepTarget) {
        char text[48];
        snprintf(text, sizeof(text), "END,%lu,%u", static_cast<unsigned long>(scanId), scanSampleCount);
        state = ScanState::Idle;
        publish(text);
      }
      break;
  }
}

void runCommand(const char* command) {
  if (strcmp(command, "ping") == 0) {
    publish("PONG,1");
    return;
  }
  if (strcmp(command, "stop") == 0) {
    state = ScanState::Idle;
    stepTarget = stepPosition;
    referenceSet = false;
    writeCoils(0);
    publish("STOPPED");
    return;
  }
  if (state != ScanState::Idle) {
    publish("ERROR,scan_in_progress");
    return;
  }
  if (strcmp(command, "zero") == 0) {
    stepPosition = 0;
    stepTarget = 0;
    stepPhase = 0;
    writeCoils(HALF_STEP_PATTERN[stepPhase]);
    referenceSet = true;
    publish("ZERO,0");
    return;
  }
  if (strncmp(command, "scan ", 5) == 0) {
    const char* value = command + 5;
    char* end = nullptr;
    const float angle = strtof(value, &end);
    if (end == value || *end != '\0' || !isfinite(angle) || angle < 0.0f || angle > 180.0f) {
      publish("ERROR,theta_must_be_0_to_180");
    } else if (!referenceSet) {
      publish("ERROR,align_forward_and_send_zero");
    } else {
      thetaDeg = angle;
      ++scanId;
      scanSampleCount = 0;
      azimuthIndex = 0;
      char text[48];
      snprintf(text, sizeof(text), "BEGIN,%lu,%.2f", static_cast<unsigned long>(scanId), thetaDeg);
      publish(text);
      setAzimuth(azimuthIndex);
    }
    return;
  }
  publish("ERROR,unknown_command");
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
}  // namespace

void setup() {
  for (uint8_t pin : STEPPER_PINS) pinMode(pin, OUTPUT);
  writeCoils(0);
  Serial.begin(UART_BAUD);
  Serial2.begin(UART_BAUD, SERIAL_8N1, TF_LUNA_RX, TF_LUNA_TX);
  bluetoothQueue = xQueueCreate(32, sizeof(BluetoothLine));
  if (bluetoothQueue != nullptr && bluetooth.begin("TF-Luna-3D")) {
    bluetoothReady = xTaskCreate(transmitBluetooth, "spp_tx", 4096, nullptr, 1, nullptr) == pdPASS;
  }
  Serial.println(bluetoothReady ? "READY,bluetooth_spp" : "READY,usb_only");
}

void loop() {
  for (int count = 0; count < 128 && Serial2.available(); ++count) {
    const int value = Serial2.read();
    if (value >= 0) receiveSensorByte(static_cast<uint8_t>(value));
  }
  serviceCommands(Serial, usbCommand);
  if (bluetoothReady) serviceCommands(bluetooth, bluetoothCommand);
  serviceStepper(micros());
  serviceScan(millis());
  delay(1);
}

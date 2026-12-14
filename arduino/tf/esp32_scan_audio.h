#pragma once

#include <atomic>
#include <driver/i2s.h>
#include <esp_a2dp_api.h>
#include <esp_avrc_api.h>
#include <esp_bt.h>
#include <esp_gap_bt_api.h>

namespace ScanAudio {
void reportStatus(const char* format, ...) __attribute__((format(printf, 1, 2)));

constexpr uint32_t SAMPLE_RATE = 44100;
constexpr uint32_t CUE_MAX_AGE_MS = 750;
constexpr uint16_t MIN_CUE_DISTANCE_CM = 20;
constexpr uint16_t MAX_CUE_DISTANCE_CM = 300;
constexpr float NEAR_PITCH_HZ = 880.0f;
constexpr float FAR_PITCH_HZ = 320.0f;
constexpr float PAN_LIMIT_DEG = 60.0f;
constexpr float PAN_DEPTH = 0.35f;
constexpr float MAX_SECOND_HARMONIC = 0.32f;
constexpr uint32_t FADE_MS = 20;
constexpr uint32_t SMOOTH_MS = 30;
constexpr uint32_t PULSE_MS = 85;
constexpr uint32_t WARNING_PERIOD_MS = 460;
constexpr uint32_t URGENT_PERIOD_MS = 190;
constexpr uint32_t URGENT_BIT = 1UL << 31;
constexpr int16_t LOCAL_MAX_PCM = 1280;
constexpr int16_t A2DP_MAX_PCM = 2700;
constexpr uint8_t A2DP_VOLUME = 32;
constexpr float RADIANS_TO_DEGREES = 57.2957795f;
constexpr float TWO_PI_RAD = 6.2831853f;
static_assert(LOCAL_MAX_PCM < A2DP_MAX_PCM && A2DP_MAX_PCM < INT16_MAX,
              "Keep both outputs within PCM range.");
static_assert(A2DP_VOLUME <= 127, "Keep volume within the AVRCP range.");

std::atomic<uint32_t> cue{0};
std::atomic<uint32_t> cueTimeMs{0};
float cueForwardM = 0.0f;
std::atomic<bool> a2dpReady{false};
std::atomic<esp_a2d_connection_state_t> a2dpConnection{ESP_A2D_CONNECTION_STATE_DISCONNECTED};
std::atomic<int> a2dpDisconnectReason{-1};
std::atomic<bool> a2dpPlaying{false};
std::atomic<bool> a2dpCanStart{false};
std::atomic<bool> avrcConnected{false};
// A2DP feed diagnostics (2026-12-09 night: connected and streaming, but no cue and noise). Reset by `bt`.
std::atomic<uint32_t> a2dpCallbacks{0}, a2dpFrames{0}, a2dpMaxGapUs{0}, a2dpMaxRenderUs{0};
// `tone` self-test: what each output really rendered while the test tone was on (reported when it ends).
std::atomic<uint32_t> toneA2dpFrames{0}, toneA2dpPeak{0}, toneA2dpGapMaxUs{0}, toneDacPeak{0};
int64_t a2dpLastCallbackUs = 0;
// `tone`: fixed 880 Hz pulse on both outputs, independent of the scene, to tell the audio path from the cues.
std::atomic<uint32_t> testToneUntilMs{0};
std::atomic<int> avrcVolumeResponse{-1};
esp_bd_addr_t defaultAirPodsAddress = {0x2C, 0x18, 0x09, 0xE3, 0xF1, 0x39};
esp_bd_addr_t targetAddress = {0x2C, 0x18, 0x09, 0xE3, 0xF1, 0x39};  // last `airpods` target
bool airPodsConnectRequested = false;
// Reconnect (2026-12-09): the earphones used to be paged once at boot and after a drop stayed silent until
// a manual `airpods`. Now a lost or failed link is retried every RECONNECT_MIN_MS, doubling to RECONNECT_MAX_MS
// (each page attempt blocks the radio up to ~5 s and would stall the SPP map stream if repeated back to back).
// `airpods off` stops it; `airpods` / `airpods XX:..` turns it on again.
constexpr uint32_t RECONNECT_MIN_MS = 5000, RECONNECT_MAX_MS = 40000;
bool autoReconnect = true;
uint32_t reconnectAttempts = 0;
uint32_t reconnectDelayMs = RECONNECT_MIN_MS;
uint32_t lastConnectAttemptMs = 0;

const char* connectionName() {
  switch (a2dpConnection.load()) {
    case ESP_A2D_CONNECTION_STATE_CONNECTED: return "connected";
    case ESP_A2D_CONNECTION_STATE_CONNECTING: return "connecting";
    case ESP_A2D_CONNECTION_STATE_DISCONNECTING: return "disconnecting";
    default: return "disconnected";
  }
}

void clearCue() {
  cue.store(0);
}

void setCue(uint16_t distanceCm, float xM, float yM, float zM, bool urgent) {
  if (distanceCm < MIN_CUE_DISTANCE_CM || distanceCm > MAX_CUE_DISTANCE_CM) return;
  const uint32_t now = millis();
  if (cue.load() != 0 && now - cueTimeMs.load() <= CUE_MAX_AGE_MS && xM > cueForwardM) return;
  const float phiDeg = (xM != 0.0f || yM != 0.0f) ? atan2f(yM, xM) * RADIANS_TO_DEGREES : 0.0f;
  const float pan = constrain(phiDeg / PAN_LIMIT_DEG, -1.0f, 1.0f);
  const float elevationSine = constrain(zM * 100.0f / distanceCm, -1.0f, 1.0f);
  const auto left = uint32_t(lroundf((0.5f + PAN_DEPTH * pan) * 255.0f));
  const auto brightness = uint32_t(lroundf((0.5f + 0.5f * elevationSine) * 255.0f));
  cueForwardM = xM;
  cueTimeMs.store(now);
  cue.store((urgent ? URGENT_BIT : 0) | (uint32_t(distanceCm) << 16) | (left << 8) | brightness);
}

// v3 cue plan (cue_planner.h). Packed: type bits 28..30, band 26..27, pan+128 bits 16..23,
// interval ms bits 0..15. Refreshed every 20 ms by loop(); silence if not refreshed for PLAN_MAX_AGE_MS.
// Plan types: 0 idle, 1 clear, 2 stale, 3 warning, 4 void, 5 urgent, 6 drop, 7 fault.
constexpr uint32_t PLAN_MAX_AGE_MS = 300;
std::atomic<uint32_t> plan{0};
std::atomic<uint32_t> planTimeMs{0};

void setPlan(uint8_t type, uint8_t band, float pan, float intervalS) {
  const int panCode = constrain(int(lroundf(pan * 127.0f)), -127, 127) + 128;
  const uint32_t intervalMs = isfinite(intervalS) ? constrain(uint32_t(lroundf(intervalS * 1000.0f)), 50U, 65535U) : 65535U;
  planTimeMs.store(millis());
  plan.store((uint32_t(type & 7) << 28) | (uint32_t(band & 3) << 26) | (uint32_t(panCode) << 16) | intervalMs);
}

void clearPlan() { plan.store(0); }

// Extra cue information (v3): loom semitones (bits 29..31), free side (27..28: 1 left, 2 right),
// head-relative azimuth deg + 128 (16..23), head yaw rate deg/s / 4 + 128 (8..15).
std::atomic<uint32_t> planExtra{0};
void setPlanExtra(uint8_t loomSemitones, int8_t freeSide, float azimuthDeg, float yawRateDps) {
  const uint32_t fs = freeSide > 0 ? 1 : freeSide < 0 ? 2 : 0;
  const uint32_t az = uint32_t(constrain(int(lroundf(azimuthDeg)), -127, 127) + 128);
  const uint32_t yr = uint32_t(constrain(int(lroundf(yawRateDps / 4.0f)), -127, 127) + 128);
  planExtra.store((uint32_t(loomSemitones & 7) << 29) | (fs << 27) | (az << 16) | (yr << 8));
}

// Spherical-head rendering (design values): Woodworth ITD with head radius 8.75 cm, broadband level
// difference and a one-pole head-shadow low-pass on the far ear. A2DP adds latency, so the azimuth is
// advanced by the head yaw rate x the output latency (head turns left -> source moves right).
constexpr float HEAD_RADIUS_M = 0.0875f, SOUND_SPEED_MPS = 343.0f;
constexpr float LOCAL_LATENCY_S = 0.02f, A2DP_LATENCY_S = 0.20f;  // design values; measure
constexpr int ITD_BUFFER = 64;

// Pattern of one plan period: tone frequency and gain at `ms` after the period start (gain 0 = silent).
inline void planPattern(uint8_t type, float bandHz, uint32_t ms, float& hz, float& gain) {
  hz = bandHz;
  gain = 0.0f;
  switch (type) {
    case 1:  // clear: soft short tick
      if (ms < 25) { hz = 1000.0f; gain = 0.25f; }
      break;
    case 2:  // stale / weak returns: double tick
      if (ms < 30 || (ms >= 120 && ms < 150)) { hz = 440.0f; gain = 0.5f; }
      break;
    case 3:  // warning: one pulse per period
      if (ms < 85) gain = 1.0f;
      break;
    case 5:  // urgent: two short pulses before the optional side tick
      if (ms < 28 || (ms >= 48 && ms < 76)) gain = 1.0f;
      break;
    case 4:  // floor missing ahead (void): two-tone
      if (ms < 100) { hz = 600.0f; gain = 0.8f; } else if (ms >= 110 && ms < 210) { hz = 450.0f; gain = 0.8f; }
      break;
    case 6:  // drop / step down: descending glide 700 -> 350 Hz
      if (ms < 250) { hz = 700.0f - 350.0f * ms / 250.0f; gain = 1.0f; }
      break;
    case 7:  // fault: triple high beep
      if (ms < 60 || (ms >= 120 && ms < 180) || (ms >= 240 && ms < 300)) { hz = 1200.0f; gain = 0.8f; }
      break;
    default:
      break;
  }
}

struct Voice {
  float phase = 0.0f;
  int32_t envelope = 0;
  float pitchHz = FAR_PITCH_HZ;
  float left = 0.5f;
  float harmonic = 0.0f;
  uint32_t pulseFrame = 0;
  bool wasActive = false;
  bool wasUrgent = false;
  uint32_t planFrame = 0;
  uint32_t planGapFrames = 0;
  uint8_t planType = 0;
  float planGain = 0.0f;
  float latencyS = LOCAL_LATENCY_S;
  float itdBuf[ITD_BUFFER] = {};
  int itdW = 0;
  float shadowState = 0.0f, tickPhase = 0.0f, tickGain = 0.0f, nearGain = 0.55f, farGain = 0.55f, itd = 0.0f, shadowA = 1.0f;
  bool leftNear = true;

  // Returns false when no fresh plan exists, so the legacy single-cue path renders instead.
  bool renderPlan(int16_t* samples, size_t frameCount, int16_t peak) {
    const bool testTone = int32_t(testToneUntilMs.load() - millis()) > 0;
    // Test tone: warning pattern (85 ms pulse), band 2 (880 Hz), every 400 ms, straight ahead.
    const uint32_t packed = testTone ? (3UL << 28) | (2UL << 26) | (128UL << 16) | 400UL : plan.load();
    const uint32_t planTime = testTone ? millis() : planTimeMs.load();
    const uint8_t type = (packed >> 28) & 7;
    if (type == 0 || millis() - planTime > PLAN_MAX_AGE_MS) {
      planType = 0;
      if (planGain <= 0.0f && tickGain <= 0.0f) return false;
    }
    const uint32_t extra = testTone ? (128UL << 16) | (128UL << 8) : planExtra.load();
    const uint8_t band = (packed >> 26) & 3;
    const uint8_t loom = (extra >> 29) & 7;
    const uint8_t freeCode = (extra >> 27) & 3;
    const float azDeg = float(int((extra >> 16) & 255) - 128);
    const float yawRate = 4.0f * float(int((extra >> 8) & 255) - 128);
    float bandHz = band == 0 ? 330.0f : band == 2 ? 880.0f : 523.0f;
    if (type == 3 || type == 5) bandHz *= powf(2.0f, loom / 12.0f);  // looming: higher as it gets closer
    // Spherical head: azimuth advanced by the output latency, then ITD + level + far-ear shadow.
    const float azEff = constrain(azDeg - yawRate * latencyS, -90.0f, 90.0f) * (TWO_PI_RAD / 360.0f);
    const float sa = fabsf(sinf(azEff));
    const float targetItd = HEAD_RADIUS_M / SOUND_SPEED_MPS * (fabsf(azEff) + sa) * SAMPLE_RATE;
    leftNear = azEff >= 0.0f;
    nearGain = 0.55f + 0.15f * sa;
    farGain = 0.55f - 0.30f * sa;
    const float fc = 20000.0f * (1.0f - sa) + 2000.0f * sa;
    shadowA = 1.0f - expf(-TWO_PI_RAD * fc / SAMPLE_RATE);
    const uint32_t periodFrames = max<uint32_t>(1, (packed & 0xFFFF) * (SAMPLE_RATE / 1000));
    const bool active = type != 0 && millis() - planTime <= PLAN_MAX_AGE_MS;
    if (active && type != planType) {
      // Let the warning pulse fade before the first urgent pair starts.
      planGapFrames = planType == 3 && type == 5 ? 30 * SAMPLE_RATE / 1000 : 0;
      planType = type;
      planFrame = 0;
    }
    constexpr float gainStep = 1.0f / (3 * SAMPLE_RATE / 1000);  // 3 ms ramps, no clicks
    for (size_t i = 0; i < frameCount; ++i) {
      float hz = pitchHz, gain = 0.0f, tickTarget = 0.0f;
      if (active && planGapFrames > 0) {
        --planGapFrames;
      } else if (active) {
        const uint32_t ms = planFrame * 1000 / SAMPLE_RATE;
        planPattern(type, bandHz, ms, hz, gain);
        // Free-side hint: a soft 1.5 kHz tick after the main cue pattern.
        if (freeCode && ((type == 3 && ms >= 140 && ms < 165) || (type == 5 && ms >= 85 && ms < 105) ||
                         (type == 6 && ms >= 300 && ms < 325))) tickTarget = 0.35f;
        if (++planFrame >= periodFrames) planFrame = 0;
      }
      planGain += planGain < gain ? fminf(gainStep, gain - planGain) : -fminf(gainStep, planGain - gain);
      tickGain += tickGain < tickTarget ? fminf(gainStep, tickTarget - tickGain) : -fminf(gainStep, tickGain - tickTarget);
      pitchHz = hz;
      itd += (targetItd - itd) * 0.01f;  // glide the delay (no clicks when the azimuth changes)
      float mono = 0.0f;
      if (planGain > 0.0f) {
        phase += pitchHz * (TWO_PI_RAD / SAMPLE_RATE);
        if (phase >= TWO_PI_RAD) phase -= TWO_PI_RAD;
        mono = sinf(phase) * planGain;
      }
      itdBuf[itdW] = mono;
      const float rd = float(itdW) - itd + ITD_BUFFER;
      const int r0 = int(rd) % ITD_BUFFER, r1 = (r0 + 1) % ITD_BUFFER;
      const float fr = rd - floorf(rd);
      const float delayed = itdBuf[r0] * (1.0f - fr) + itdBuf[r1] * fr;
      itdW = (itdW + 1) % ITD_BUFFER;
      shadowState += shadowA * (delayed - shadowState);
      float l = leftNear ? mono * nearGain : shadowState * farGain;
      float r = leftNear ? shadowState * farGain : mono * nearGain;
      if (tickGain > 0.0f) {
        tickPhase += 1500.0f * (TWO_PI_RAD / SAMPLE_RATE);
        if (tickPhase >= TWO_PI_RAD) tickPhase -= TWO_PI_RAD;
        const float tk = sinf(tickPhase) * tickGain;
        if (freeCode == 1) l += tk; else r += tk;
      }
      samples[i * 2] = int16_t(constrain(l, -1.0f, 1.0f) * peak);
      samples[i * 2 + 1] = int16_t(constrain(r, -1.0f, 1.0f) * peak);
    }
    envelope = 0;
    return true;
  }

  void render(int16_t* samples, size_t frameCount, int16_t peak) {
    if (renderPlan(samples, frameCount, peak)) return;
    const uint32_t hint = cue.load();
    const uint32_t hintTimeMs = cueTimeMs.load();
    const bool active = hint != 0 && millis() - hintTimeMs <= CUE_MAX_AGE_MS;
    const bool urgent = (hint & URGENT_BIT) != 0;
    if (!wasActive || (urgent && !wasUrgent)) pulseFrame = 0;
    wasActive = active;
    wasUrgent = urgent;
    const uint32_t periodFrames = (urgent ? URGENT_PERIOD_MS : WARNING_PERIOD_MS) * SAMPLE_RATE / 1000;
    constexpr uint32_t pulseFrames = PULSE_MS * SAMPLE_RATE / 1000;
    constexpr int32_t fadeFrames = FADE_MS * SAMPLE_RATE / 1000;
    constexpr float smoothStep = 1000.0f / (SMOOTH_MS * SAMPLE_RATE);
    const float targetPitchHz = active ? FAR_PITCH_HZ + (NEAR_PITCH_HZ - FAR_PITCH_HZ) *
        (MAX_CUE_DISTANCE_CM - ((hint & ~URGENT_BIT) >> 16)) /
        (MAX_CUE_DISTANCE_CM - MIN_CUE_DISTANCE_CM) : pitchHz;
    const float targetLeft = active ? ((hint >> 8) & 255) / 255.0f : left;
    const float targetHarmonic = active ? (hint & 255) * (MAX_SECOND_HARMONIC / 255.0f) : harmonic;
    if (active && envelope == 0) {
      pitchHz = targetPitchHz;
      left = targetLeft;
      harmonic = targetHarmonic;
    }

    for (size_t i = 0; i < frameCount; ++i) {
      const bool sounding = active && pulseFrame < pulseFrames;
      if (active && ++pulseFrame >= periodFrames) pulseFrame = 0;
      envelope = sounding ? min(fadeFrames, envelope + 1) : max(0, envelope - 1);
      if (envelope == 0) {
        samples[i * 2] = samples[i * 2 + 1] = 0;
        continue;
      }
      pitchHz += (targetPitchHz - pitchHz) * smoothStep;
      left += (targetLeft - left) * smoothStep;
      harmonic += (targetHarmonic - harmonic) * smoothStep;
      phase += pitchHz * (TWO_PI_RAD / SAMPLE_RATE);
      if (phase >= TWO_PI_RAD) phase -= TWO_PI_RAD;
      const float fundamental = sinf(phase);
      const float secondHarmonic = 2.0f * fundamental * fundamental - 1.0f;
      const float wave = fundamental + harmonic * (secondHarmonic - fundamental);
      const float pcm = wave * peak * envelope / fadeFrames;
      samples[i * 2] = int16_t(pcm * left);
      samples[i * 2 + 1] = int16_t(pcm * (1.0f - left));
    }
  }
};

void writeLocalDac(void*) {
  Voice voice;
  int16_t samples[256];
  uint16_t dac[256];
  for (;;) {
    voice.render(samples, 128, LOCAL_MAX_PCM);
    if (int32_t(testToneUntilMs.load() - millis()) > 0) {
      uint32_t peak = 0;
      for (size_t i = 0; i < 256; ++i) peak = max<uint32_t>(peak, uint32_t(abs(int32_t(samples[i]))));
      if (peak > toneDacPeak.load()) toneDacPeak.store(peak);
    }
    for (size_t i = 0; i < 256; ++i) dac[i] = uint16_t(int32_t(samples[i]) + 32768 + 128) & 0xFF00;
    size_t written = 0;
    if (i2s_write(I2S_NUM_0, dac, sizeof(dac), &written, pdMS_TO_TICKS(30)) != ESP_OK) delay(5);
  }
}

bool startLocalDac() {
  i2s_config_t config{};
  config.mode = i2s_mode_t(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_DAC_BUILT_IN);
  config.sample_rate = SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_MSB;
  config.dma_buf_count = 4;
  config.dma_buf_len = 128;
  if (i2s_driver_install(I2S_NUM_0, &config, 0, nullptr) != ESP_OK) return false;
  if (i2s_set_dac_mode(I2S_DAC_CHANNEL_BOTH_EN) == ESP_OK &&
      xTaskCreate(writeLocalDac, "scan_dac", 3072, nullptr, 1, nullptr) == pdPASS) return true;
  i2s_driver_uninstall(I2S_NUM_0);
  return false;
}

int32_t fillA2dp(uint8_t* bytes, int32_t length) {
  if (bytes == nullptr || length <= 0) return 0;
  static Voice voice;
  voice.latencyS = A2DP_LATENCY_S;
  const int32_t frames = length / (2 * sizeof(int16_t));
  const int64_t startUs = esp_timer_get_time();
  voice.render(reinterpret_cast<int16_t*>(bytes), frames, A2DP_MAX_PCM);
  const int64_t endUs = esp_timer_get_time();
  const uint32_t gapUs = a2dpLastCallbackUs ? uint32_t(startUs - a2dpLastCallbackUs) : 0, renderUs = uint32_t(endUs - startUs);
  a2dpLastCallbackUs = startUs;
  a2dpCallbacks.fetch_add(1);
  a2dpFrames.fetch_add(uint32_t(frames));
  if (int32_t(testToneUntilMs.load() - millis()) > 0) {
    const int16_t* s = reinterpret_cast<const int16_t*>(bytes);
    uint32_t peak = 0;
    for (int32_t i = 0; i < 2 * frames; ++i) peak = max<uint32_t>(peak, uint32_t(abs(int32_t(s[i]))));
    toneA2dpFrames.fetch_add(uint32_t(frames));
    if (peak > toneA2dpPeak.load()) toneA2dpPeak.store(peak);
    if (gapUs > toneA2dpGapMaxUs.load()) toneA2dpGapMaxUs.store(gapUs);
  }
  if (gapUs > a2dpMaxGapUs.load()) a2dpMaxGapUs.store(gapUs);
  if (renderUs > a2dpMaxRenderUs.load()) a2dpMaxRenderUs.store(renderUs);
  return frames * (2 * sizeof(int16_t));
}

void onA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
  switch (event) {
    case ESP_A2D_PROF_STATE_EVT:
      a2dpReady.store(param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS);
      break;
    case ESP_A2D_CONNECTION_STATE_EVT:
      if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
        a2dpDisconnectReason.store(param->conn_stat.disc_rsn);
      }
      a2dpConnection.store(param->conn_stat.state);
      if (param->conn_stat.state != ESP_A2D_CONNECTION_STATE_CONNECTED) {
        a2dpPlaying.store(false);
        a2dpCanStart.store(false);
      }
      break;
    case ESP_A2D_AUDIO_STATE_EVT:
      a2dpPlaying.store(param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
      break;
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
      if (param->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
          param->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) a2dpCanStart.store(true);
      break;
    default:
      break;
  }
}

void onAvrcEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
  if (event == ESP_AVRC_CT_CONNECTION_STATE_EVT) avrcConnected.store(param->conn_stat.connected);
  if (event == ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT) avrcVolumeResponse.store(param->set_volume_rsp.volume);
}

// Classic-only controller (call before bluetooth.begin): BLE is unused, and its controller memory goes back
// to the heap. The 2026-12-09 night log showed 27 KB free while streaming; with too little heap the second
// link (PC SPP after the earphones) and the A2DP packet buffers can fail. Arduino's btStart() then finds the
// controller already enabled. Same sequence as the ESP-IDF a2dp_source example; not yet measured on hardware.
bool startClassicController() {
  if (esp_bt_controller_get_status() != ESP_BT_CONTROLLER_STATUS_IDLE) return false;
  esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  cfg.mode = ESP_BT_MODE_CLASSIC_BT;
  if (esp_bt_controller_init(&cfg) != ESP_OK) return false;
  return esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT) == ESP_OK;
}

bool startA2dp() {
  esp_bt_io_cap_t capability = ESP_BT_IO_CAP_NONE;
  const auto avrcInit = esp_avrc_ct_init();
  if (avrcInit != ESP_OK) {
    reportStatus("AUDIO,airpods_avrc_error,%s", esp_err_to_name(avrcInit));
  } else {
    const auto registration = esp_avrc_ct_register_callback(onAvrcEvent);
    if (registration != ESP_OK) {
      reportStatus("AUDIO,airpods_avrc_error,%s", esp_err_to_name(registration));
      esp_avrc_ct_deinit();
    }
  }
  return esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &capability, sizeof(capability)) == ESP_OK &&
         esp_a2d_register_callback(onA2dpEvent) == ESP_OK &&
         esp_a2d_source_register_data_callback(fillA2dp) == ESP_OK && esp_a2d_source_init() == ESP_OK;
}

int hexDigit(char value) {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  return -1;
}

bool parseAddress(const char* address, esp_bd_addr_t destination) {
  if (strlen(address) != 17) return false;
  for (size_t i = 0; i < sizeof(esp_bd_addr_t); ++i) {
    const int high = hexDigit(address[3 * i]);
    const int low = hexDigit(address[3 * i + 1]);
    if (high < 0 || low < 0 || (i < 5 && address[3 * i + 2] != ':')) return false;
    destination[i] = uint8_t(high * 16 + low);
  }
  return true;
}

bool requestConnect(uint8_t* address) {
  lastConnectAttemptMs = millis();
  return a2dpReady.load() && esp_a2d_source_connect(address) == ESP_OK;
}

// Manual or boot request: remembers the target, re-enables and resets the automatic reconnect.
void connectAirPods(uint8_t* address) {
  if (address != targetAddress) memcpy(targetAddress, address, sizeof(esp_bd_addr_t));
  autoReconnect = true;
  reconnectDelayMs = RECONNECT_MIN_MS;
  airPodsConnectRequested = true;
  if (!requestConnect(targetAddress)) {
    reportStatus("AUDIO,airpods_connect_failed");
    return;
  }
  reportStatus("AUDIO,airpods_connect_requested");
}

void disconnectAirPods() {
  autoReconnect = false;
  if (a2dpConnection.load() != ESP_A2D_CONNECTION_STATE_DISCONNECTED) esp_a2d_source_disconnect(targetAddress);
  reportStatus("AUDIO,airpods_off");
}

void serviceA2dp(uint32_t now) {
  static uint32_t lastCheck = 0;
  static bool readyReported = false;
  static bool wasPlaying = false;
  static bool volumeAttempted = false;
  static auto lastConnection = ESP_A2D_CONNECTION_STATE_DISCONNECTED;
  if (!readyReported && a2dpReady.load()) {
    reportStatus("AUDIO,a2dp_ready");
    readyReported = true;
    if (!airPodsConnectRequested) connectAirPods(targetAddress);
  }
  const auto connection = a2dpConnection.load();
  const int disconnectReason = a2dpDisconnectReason.exchange(-1);
  if (connection != lastConnection) {
    if (connection == ESP_A2D_CONNECTION_STATE_CONNECTED) {
      reportStatus("AUDIO,airpods_connected");
      reconnectDelayMs = RECONNECT_MIN_MS;
      // Keep the PC able to find and page us for SPP while the earphone link is up.
      esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    }
    if (connection == ESP_A2D_CONNECTION_STATE_DISCONNECTED) reportStatus("AUDIO,airpods_disconnected");
    lastConnection = connection;
  }
  if (disconnectReason >= 0) {
    const char* reason = disconnectReason == ESP_A2D_DISC_RSN_NORMAL ? "normal" :
                         disconnectReason == ESP_A2D_DISC_RSN_ABNORMAL ? "abnormal" : "unknown";
    reportStatus("AUDIO,airpods_disconnect_reason,%s", reason);
  }
  const bool connected = connection == ESP_A2D_CONNECTION_STATE_CONNECTED;
  if (autoReconnect && airPodsConnectRequested && connection == ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
      now - lastConnectAttemptMs >= reconnectDelayMs) {
    ++reconnectAttempts;
    reconnectDelayMs = reconnectDelayMs >= RECONNECT_MAX_MS / 2 ? RECONNECT_MAX_MS : 2 * reconnectDelayMs;
    if (requestConnect(targetAddress)) reportStatus("AUDIO,airpods_reconnect,%lu", static_cast<unsigned long>(reconnectAttempts));
  }
  const bool playing = a2dpPlaying.load();
  if (playing != wasPlaying) {
    reportStatus(playing ? "AUDIO,airpods_streaming" : "AUDIO,airpods_stream_stopped");
    wasPlaying = playing;
  }
  if (!connected || !avrcConnected.load()) {
    volumeAttempted = false;
  } else if (playing && !volumeAttempted) {
    volumeAttempted = true;
    const auto result = esp_avrc_ct_send_set_absolute_volume_cmd(0, A2DP_VOLUME);
    if (result == ESP_OK) reportStatus("AUDIO,airpods_volume_requested,%u", unsigned(A2DP_VOLUME));
    else reportStatus("AUDIO,airpods_volume_error,%s", esp_err_to_name(result));
  }
  // `tone` self-test report: frames the earphone link asked for (3 s x 44100 = 132300 if it keeps up), the
  // loudest sample rendered for it (A2DP_MAX_PCM when the tone reached the encoder), longest callback gap.
  static bool toneWasOn = false;
  const bool toneOn = int32_t(testToneUntilMs.load() - millis()) > 0;
  if (toneWasOn && !toneOn) {
    reportStatus("AUDIO,test_tone_done,a2dp=%s,streaming=%d,avrc=%d,a2dp_frames=%lu,a2dp_peak=%lu,a2dp_gap_max_ms=%.1f,dac_peak=%lu",
                 connectionName(), a2dpPlaying.load() ? 1 : 0, avrcConnected.load() ? 1 : 0,
                 static_cast<unsigned long>(toneA2dpFrames.exchange(0)), static_cast<unsigned long>(toneA2dpPeak.exchange(0)),
                 toneA2dpGapMaxUs.exchange(0) / 1000.0f, static_cast<unsigned long>(toneDacPeak.exchange(0)));
  }
  toneWasOn = toneOn;
  const int volume = avrcVolumeResponse.exchange(-1);
  if (volume >= 0) reportStatus("AUDIO,airpods_volume_response,%d", volume);
  if (a2dpCanStart.exchange(false) && connected && !playing) {
    esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
    lastCheck = now;
  } else if (connected && !playing && now - lastCheck >= 1000) {
    esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
    lastCheck = now;
  }
}
}  // namespace ScanAudio

#pragma once

// Base-mounted GY-521 (MPU-6050) pose for the v3 pipeline. Same rules as scripts/pipeline_v3.js.
// Body frame: x forward (beam at phi = 0), y left, z up, fixed to the device base.
// The device is worn on the head (2026-12-04), so yaw is the HEAD yaw. `heading` is the estimated
// walking direction: it ignores quick glances and follows walking turns and sustained offsets.
// Outputs roll/pitch (gravity), head yaw, walking heading, step-count speed and dead-reckoned x/y.

#include <math.h>
#include <stdint.h>

namespace BodyPose {
constexpr float DEG = 0.017453292519943295f;

struct Params {
  // Step length: NAN = cadence model L = userHeightM * (strideB * f + strideA), f = steps/s (design model,
  // 1.70 m: 1.5 steps/s -> 0.40 m, 1.85 -> 0.65 m). userHeightM is set from the floor anchor + crown.
  float stepLengthM = NAN;
  float userHeightM = 1.70f;
  float strideA = -0.39f, strideB = 0.42f, strideMinM = 0.25f, strideMaxM = 0.95f, maxSpeedMps = 1.8f;
  float accelTauS = 2.0f;         // accelerometer weight while moving
  float accelTauStillS = 0.5f;    // accelerometer weight while still
  float accelGateDeg = 3.0f;      // ignore start/stop pushes larger than this while moving
  float stillGyroDps = 2.0f;
  float stillAccelG = 0.04f;
  float stillShakeG = 0.02f;
  float stillHoldS = 0.5f;
  uint32_t biasReadySamples = 400;   // 2 s at 200 Hz
  uint32_t biasWindowSamples = 1600; // 8 s at 200 Hz
  float stepThresholdG = 0.08f;
  float stepMinS = 0.30f;
  float stepTimeoutS = 1.2f;
  float headingTrackDeg = 15.0f;  // head offsets below this move the heading (tau headingTauS)
  float headingTauS = 0.8f;
  float glanceMaxS = 2.0f;        // a fast offset is a glance for at most this long
  float turnTauS = 0.5f;
  float glanceRateDps = 100.0f;   // recent peak yaw rate above this = glance, below = walking turn
  // Head-worn: sensor offset from the neck pivot (design values). Looking down lowers the sensor.
  float neckFwdM = 0.08f, neckUpM = 0.15f;
};

struct Pose {
  float t = 0, roll = 0, pitch = 0, yaw = 0, heading = 0, x = 0, y = 0, speed = 0, dist = 0;  // dist: odometer, m
};

struct State {
  Pose pose;
  bool still = false;
  float stillFor = 0;
  float standFor = 0;  // s since the last detected step (worn or held: the IMU is rarely 'still')
  bool biasReady = false;
  bool initialized = false;
  bool ok = false;
  float pitch0 = NAN;  // neutral head pitch, captured when the gyro bias first becomes ready
  float bias[3] = {0, 0, 0};
};

inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }

class Estimator {
 public:
  Params P;

  void reset() { *this = Estimator{P}; }

  // Reset the attitude and odometry but keep the gyro bias (and neutral pitch). `level` only changes the
  // accelerometer offsets; clearing the bias made the 2026-12-09 22:00 run sit in startup_stand_still once the
  // device was picked up right after `level` (worn, it was never still for the 2 s the bias needs).
  void resetKeepBias() {
    Estimator e{P};
    for (int i = 0; i < 3; ++i) { e.bias_[i] = bias_[i]; e.biasPrev_[i] = biasPrev_[i]; }
    e.biasReady_ = biasReady_;
    e.biasCount_ = biasCount_;
    e.pitch0_ = pitch0_;
    *this = e;
  }

  explicit Estimator(const Params& params = Params()) : P(params) {}

  void update(float time, const float gyroDps[3], const float accelG[3]) {
    const float dt = initialized_ ? clampf(time - t_, 0.0f, 0.05f) : 0.0f;
    t_ = time;
    const float am = sqrtf(accelG[0] * accelG[0] + accelG[1] * accelG[1] + accelG[2] * accelG[2]);
    badAccelFor_ = (am < 0.3f || am > 3.0f) ? badAccelFor_ + dt : 0.0f;
    if (!initialized_) {
      if (am < 0.5f) return;
      for (int i = 0; i < 3; ++i) g_[i] = accelMean_[i] = accelDir_[i] = accelG[i] / am;
      for (int i = 0; i < 3; ++i) accelMean_[i] = accelG[i];
      initialized_ = true;
    }
    // Gravity seen from the rotating base: dg/dt = -w x g.
    float w[3];
    for (int i = 0; i < 3; ++i) w[i] = (gyroDps[i] - bias_[i]) * DEG;
    const float c0 = w[1] * g_[2] - w[2] * g_[1], c1 = w[2] * g_[0] - w[0] * g_[2], c2 = w[0] * g_[1] - w[1] * g_[0];
    g_[0] -= c0 * dt; g_[1] -= c1 * dt; g_[2] -= c2 * dt;

    // Complementary correction with innovation gate (start/stop pushes coast on the gyro).
    const bool stillNow = stillFor_ >= P.stillHoldS;
    float trust = fmaxf(0.0f, 1.0f - fabsf(am - 1.0f) / 0.15f);
    if (am > 0.5f && !stillNow) {
      const float cosInnov = (accelG[0] * g_[0] + accelG[1] * g_[1] + accelG[2] * g_[2]) / am;
      const float innovDeg = acosf(clampf(cosInnov, -1.0f, 1.0f)) / DEG;
      trust *= fmaxf(0.05f, 1.0f - innovDeg / P.accelGateDeg);
    }
    const float k = fminf(1.0f, dt / (stillNow ? P.accelTauStillS : P.accelTauS) * trust);
    if (am > 0.5f) for (int i = 0; i < 3; ++i) g_[i] += k * (accelG[i] / am - g_[i]);
    normalize(g_);

    // Stillness: gyro near bias and accelerometer vector near its 1 s mean.
    float residual2 = 0, shake2 = 0;
    for (int i = 0; i < 3; ++i) {
      accelMean_[i] += (accelG[i] - accelMean_[i]) * fminf(1.0f, dt / 1.0f);
      residual2 += (gyroDps[i] - bias_[i]) * (gyroDps[i] - bias_[i]);
      shake2 += (accelG[i] - accelMean_[i]) * (accelG[i] - accelMean_[i]);
    }
    const bool calm = fabsf(am - 1.0f) < P.stillAccelG && sqrtf(shake2) < P.stillShakeG &&
                      sqrtf(residual2) < P.stillGyroDps + (biasReady_ ? 0.0f : 6.0f);
    stillFor_ = calm ? stillFor_ + dt : 0.0f;
    const bool still = stillFor_ >= P.stillHoldS;

    // Gyro bias while still: mean gyro minus the real (breathing) rotation seen by the accelerometer.
    if (am > 0.5f) for (int i = 0; i < 3; ++i) accelDir_[i] += (accelG[i] / am - accelDir_[i]) * fminf(1.0f, dt / 0.25f);
    if (still) {
      if (!stillRun_) {
        stillRun_ = true;
        runN_ = 0;
        runT_ = 0;
        for (int i = 0; i < 3; ++i) { runStart_[i] = accelDir_[i]; runSum_[i] = 0; }
      }
      ++runN_;
      runT_ += dt;
      for (int i = 0; i < 3; ++i) runSum_[i] += gyroDps[i];
      if (runN_ >= 100 && runN_ <= P.biasWindowSamples && runT_ > 0) {
        const float* a = runStart_;
        const float* b = accelDir_;
        const float cross[3] = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
        const float wPrev = float(biasCount_) / float(biasCount_ + runN_);
        for (int i = 0; i < 3; ++i) {
          const float candidate = runSum_[i] / runN_ + cross[i] / runT_ / DEG;
          bias_[i] = wPrev * biasPrev_[i] + (1.0f - wPrev) * candidate;
        }
        if (runN_ >= P.biasReadySamples) {
          if (!biasReady_) pitch0_ = atan2f(g_[0], sqrtf(g_[1] * g_[1] + g_[2] * g_[2]));  // neutral head posture
          biasReady_ = true;
        }
      }
    } else if (stillRun_) {
      if (runN_ >= 100) {
        for (int i = 0; i < 3; ++i) biasPrev_[i] = bias_[i];
        biasCount_ = biasCount_ + runN_ > P.biasWindowSamples ? P.biasWindowSamples : biasCount_ + runN_;
      }
      stillRun_ = false;
    }

    const float yawRate = w[0] * g_[0] + w[1] * g_[1] + w[2] * g_[2];
    yaw_ += yawRate * dt;
    // Walking heading: glances (head turned away briefly) do not move it; turns and sustained offsets do.
    yawRatePeak_ = fmaxf(fabsf(yawRate), yawRatePeak_ * expf(-dt / 0.4f));
    const float dev = atan2f(sinf(yaw_ - heading_), cosf(yaw_ - heading_));
    if (fabsf(dev) < P.headingTrackDeg * DEG) {
      heading_ += dev * fminf(1.0f, dt / P.headingTauS);
      awayFor_ = 0;
      turning_ = false;
    } else {
      if (awayFor_ == 0) turning_ = yawRatePeak_ < P.glanceRateDps * DEG;
      awayFor_ += dt;
      if (turning_ || awayFor_ > P.glanceMaxS) heading_ += dev * fminf(1.0f, dt / P.turnTauS);
    }

    // Pedometer: one vertical specific-force peak per step.
    const float vert = accelG[0] * g_[0] + accelG[1] * g_[1] + accelG[2] * g_[2] - 1.0f;
    vertLp_ += (vert - vertLp_) * fminf(1.0f, dt / 0.05f);
    // Head-worn: nods and look-downs add extra peaks; one much sooner than usual (< 0.6 x median) is ignored.
    if (armed_ && vertLp_ > P.stepThresholdG && time - lastStepT_ > P.stepMinS) {
      const float interval = time - lastStepT_;
      armed_ = false;
      if (!(intervalCount_ >= 2 && interval < 0.6f * medianInterval())) {
        if (interval < 1.5f) {
          for (int i = 0; i < 3; ++i) intervals_[i] = intervals_[i + 1];
          intervals_[3] = interval;
          if (intervalCount_ < 4) ++intervalCount_;
        }
        lastStepT_ = time;
      }
    } else if (vertLp_ < 0.0f) {
      armed_ = true;
    }
    if (still) {
      speed_ = 0;
      intervalCount_ = 0;
    } else if (time - lastStepT_ > P.stepTimeoutS || intervalCount_ == 0) {
      speed_ = fmaxf(0.0f, speed_ - 1.5f * dt);
    } else {
      const float interval = medianInterval();
      const float stepM = isfinite(P.stepLengthM) ? P.stepLengthM :
                          clampf(P.userHeightM * (P.strideB / interval + P.strideA), P.strideMinM, P.strideMaxM);
      speed_ = fminf(P.maxSpeedMps, stepM / interval);
    }
    dist_ += speed_ * dt;
    x_ += speed_ * cosf(heading_) * dt;
    y_ += speed_ * sinf(heading_) * dt;

    Pose& h = history_[histNext_];
    h = current();
    histNext_ = (histNext_ + 1) % HISTORY;
    if (histCount_ < HISTORY) ++histCount_;
  }

  // Move the time origin by `dt` seconds (keeps float time small over long power-on periods).
  void shiftTime(float dt) {
    t_ += dt;
    lastStepT_ += dt;
    for (int k = 0; k < histCount_; ++k) history_[k].t += dt;
  }

  // Latest stored pose at or before `time` (history covers ~0.6 s at 200 Hz).
  bool poseAt(float time, Pose& out) const {
    if (histCount_ == 0) return false;
    for (int k = 1; k <= histCount_; ++k) {
      const Pose& h = history_[(histNext_ - k + HISTORY) % HISTORY];
      if (h.t <= time) { out = h; return true; }
    }
    out = history_[(histNext_ - histCount_ + HISTORY) % HISTORY];
    return true;
  }

  // Landmark correction: rotate by dyaw about the current position, then translate by (dx, dy).
  // The short pose history moves the same way so samples being aligned stay consistent.
  void correct(float dyaw, float dx, float dy) {
    const float c = cosf(dyaw), s = sinf(dyaw), cx = x_, cy = y_;
    for (int k = 0; k < histCount_; ++k) {
      Pose& h = history_[k];
      const float rx = h.x - cx, ry = h.y - cy;
      h.x = cx + rx * c - ry * s + dx;
      h.y = cy + rx * s + ry * c + dy;
      h.yaw += dyaw;
      h.heading += dyaw;
    }
    x_ += dx; y_ += dy; yaw_ += dyaw; heading_ += dyaw;
  }

  State state() const {
    State s;
    s.pose = current();
    s.still = stillFor_ >= P.stillHoldS;
    s.stillFor = stillFor_;
    s.standFor = t_ - lastStepT_;
    s.biasReady = biasReady_;
    s.initialized = initialized_;
    s.ok = initialized_ && badAccelFor_ < 0.5f;
    s.pitch0 = pitch0_;
    for (int i = 0; i < 3; ++i) s.bias[i] = bias_[i];
    return s;
  }

 private:
  static constexpr int HISTORY = 128;

  static void normalize(float v[3]) {
    const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n > 0) for (int i = 0; i < 3; ++i) v[i] /= n;
  }

  Pose current() const {
    Pose p;
    p.t = t_;
    p.roll = atan2f(g_[1], g_[2]);
    p.pitch = atan2f(g_[0], sqrtf(g_[1] * g_[1] + g_[2] * g_[2]));
    p.yaw = yaw_;
    p.heading = heading_;
    p.x = x_;
    p.y = y_;
    p.speed = speed_;
    p.dist = dist_;
    return p;
  }

  float g_[3] = {0, 0, 1}, bias_[3] = {0, 0, 0}, biasPrev_[3] = {0, 0, 0};
  float accelMean_[3] = {0, 0, 1}, accelDir_[3] = {0, 0, 1};
  bool biasReady_ = false, initialized_ = false, armed_ = true, stillRun_ = false;
  float stillFor_ = 0, t_ = 0, badAccelFor_ = 0;
  uint32_t biasCount_ = 0, runN_ = 0;
  float runStart_[3] = {0, 0, 1}, runSum_[3] = {0, 0, 0}, runT_ = 0;
  float heading_ = 0, yawRatePeak_ = 0, awayFor_ = 0, pitch0_ = NAN, dist_ = 0;
  bool turning_ = false;
  float yaw_ = 0, x_ = 0, y_ = 0, speed_ = 0, lastStepT_ = -1e9f, vertLp_ = 0;
  float intervals_[4] = {0, 0, 0, 0};  // most recent last; the last intervalCount_ entries are valid

  float medianInterval() const {
    float v[4];
    const int n = intervalCount_;
    for (int i = 0; i < n; ++i) v[i] = intervals_[4 - n + i];
    for (int i = 1; i < n; ++i) for (int j = i; j > 0 && v[j] < v[j - 1]; --j) { const float t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return n % 2 ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
  }
  int intervalCount_ = 0;
  Pose history_[HISTORY];
  int histCount_ = 0, histNext_ = 0;
};

// Sensor height change (m) when the head pitches from its neutral posture (neck pivot model).
inline float neckDz(const Params& P, float pitch, float pitch0) {
  const float q = isfinite(pitch0) ? pitch - pitch0 : 0.0f;  // nose-up positive
  return P.neckFwdM * sinf(q) + P.neckUpM * (cosf(q) - 1.0f);
}

// Body vector -> level frame (roll about x, then pitch about y, nose-up positive).
inline void levelFromBody(const float v[3], float roll, float pitch, float out[3]) {
  const float y1 = v[1] * cosf(roll) - v[2] * sinf(roll);
  const float z1 = v[1] * sinf(roll) + v[2] * cosf(roll);
  out[0] = v[0] * cosf(pitch) - z1 * sinf(pitch);
  out[1] = y1;
  out[2] = v[0] * sinf(pitch) + z1 * cosf(pitch);
}
}  // namespace BodyPose

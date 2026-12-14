#pragma once

// v3 cue planning: one sound at a time, chosen by priority, held at least cueMinHoldS before a
// lower-priority cue may replace it. Same rules as createCuePlanner() in scripts/pipeline_v3.js.
// Priority: fault > drop > urgent > void > warning > stale > clear (3 s heartbeat) > idle.

#include <math.h>
#include <stdint.h>
#include "scene_v3.h"

namespace CuePlanner {
enum class Type : uint8_t { Idle = 0, Clear, Stale, Warning, Void, Urgent, Drop, Fault };

inline const char* typeName(Type t) {
  static const char* names[] = {"idle", "clear", "stale", "warning", "void", "urgent", "drop", "fault"};
  return names[uint8_t(t)];
}

struct Params {
  float coverageStaleS = 2.5f, heartbeatS = 3.0f, cueMinHoldS = 0.30f;
  float loomDistanceM = 1.8f;
  float azimuthSmoothS = 0.16f;
  int loomSemitones = 4;
};

struct Cue {
  Type type = Type::Idle;
  const char* reason = "";
  SceneV3::Band band = SceneV3::Band::Body;
  float rawAzimuthDeg = 0, azimuthDeg = 0, pan = 0, distanceM = NAN, pitchHz = 523, intervalS = INFINITY;
  float targetX = NAN, targetY = NAN, targetZ = NAN;
  uint8_t loomSemitones = 0;  // warning/urgent pitch rise as the obstacle nears (0..loomMax)
  int8_t freeSide = 0;        // +1 left / -1 right free, 0 unknown (side hint after each pulse)
};

inline float bandPitch(SceneV3::Band b) {
  return b == SceneV3::Band::Foot ? 330.0f : b == SceneV3::Band::Head ? 880.0f : 523.0f;
}

class Planner {
 public:
  Params P;
  explicit Planner(const Params& p = Params()) : P(p) {}

  // fault: nullptr when healthy, otherwise a short reason ("motor", "sensor_timeout", "imu", "imu_bias").
  Cue plan(float now, bool scanning, const char* fault, const SceneV3::Risks& r, float yawDeg = 0) {
    Cue next;
    const SceneV3::Hazard* src = nullptr;
    if (!scanning) next.type = Type::Idle;
    else if (fault) { next.type = Type::Fault; next.reason = fault; }
    else if (r.hasDrop) { next.type = Type::Drop; src = &r.drop; }
    else if (r.hasObstacle && r.obstacle.level == 2) { next.type = Type::Urgent; src = &r.obstacle; }
    else if (r.hasVoid && !r.degraded) { next.type = Type::Void; src = &r.voidHazard; }
    else if (r.hasObstacle) { next.type = Type::Warning; src = &r.obstacle; }
    else if (r.degraded) { next.type = Type::Stale; next.reason = "weak_returns"; }
    else if (r.coverageAgeS > P.coverageStaleS) { next.type = Type::Stale; next.reason = "no_recent_path_scan"; }
    else next.type = Type::Clear;

    if (uint8_t(next.type) < uint8_t(current_.type) && now - since_ < P.cueMinHoldS) {
      Cue held = current_;
      if (P.azimuthSmoothS > 0 && isfinite(held.distanceM)) {
        held.azimuthDeg = wrap(held.azimuthDeg + lastYawDeg_ - yawDeg);
        held.rawAzimuthDeg = wrap(held.rawAzimuthDeg + lastYawDeg_ - yawDeg);
        held.pan = fmaxf(-1.0f, fminf(1.0f, held.azimuthDeg / 60.0f));
      }
      return held;
    }
    if (next.type != current_.type) since_ = now;
    if (src) {
      next.rawAzimuthDeg = next.azimuthDeg = src->azimuthDeg;
      next.distanceM = src->fx;
      next.band = src->band;
      next.targetX = src->x;
      next.targetY = src->y;
      next.targetZ = src->H;
    }
    const float dt = now - lastCueS_;
    const float azimuthDelta = wrap(next.rawAzimuthDeg + yawDeg - current_.rawAzimuthDeg - lastYawDeg_);
    // Smooth in the odometry frame so turning the head does not add directional lag.
    if (P.azimuthSmoothS > 0 && next.type == current_.type && next.band == current_.band &&
        (next.type == Type::Warning || next.type == Type::Urgent) && dt > 0 && dt <= 0.15f &&
        fabsf(azimuthDelta) <= 18.0f && fabsf(next.distanceM - current_.distanceM) <= 0.25f) {
      const float previous = current_.azimuthDeg + lastYawDeg_;
      const float error = wrap(next.rawAzimuthDeg + yawDeg - previous);
      const float correction = error * (1.0f - expf(-dt / P.azimuthSmoothS));
      const float lag = fmaxf(-8.0f, fminf(8.0f, error - correction));
      next.azimuthDeg = wrap(next.rawAzimuthDeg - lag);
    }
    next.pan = fmaxf(-1.0f, fminf(1.0f, next.azimuthDeg / 60.0f));
    next.pitchHz = bandPitch(next.band);
    if ((next.type == Type::Warning || next.type == Type::Urgent) && isfinite(next.distanceM)) {
      next.loomSemitones = uint8_t(lroundf(P.loomSemitones * fmaxf(0.0f, fminf(1.0f, 1.0f - next.distanceM / P.loomDistanceM))));
      next.pitchHz *= powf(2.0f, next.loomSemitones / 12.0f);
    }
    if (next.type == Type::Warning || next.type == Type::Urgent || next.type == Type::Drop) next.freeSide = r.freeSide;
    switch (next.type) {
      case Type::Idle: next.intervalS = INFINITY; break;
      case Type::Clear: next.intervalS = P.heartbeatS; break;
      case Type::Stale: case Type::Fault: next.intervalS = 1.2f; break;
      case Type::Void: next.intervalS = 0.8f; break;
      case Type::Drop: next.intervalS = 0.45f; break;
      case Type::Urgent:
        // The shortest period leaves room for the side tick, which ends at 105 ms.
        next.intervalS = 0.12f + 0.06f * fminf(1.0f, src->ttcS / SceneV3::Params::ttcUrgentS);
        break;
      case Type::Warning: {
        const float u = (src->ttcS - SceneV3::Params::ttcUrgentS) /
                        (SceneV3::Params::ttcWarnS - SceneV3::Params::ttcUrgentS);
        next.intervalS = 0.22f + 0.40f * fmaxf(0.0f, fminf(1.0f, u));
        break;
      }
    }
    current_ = next;
    lastCueS_ = now;
    lastYawDeg_ = yawDeg;
    return next;
  }

  void reset() { current_ = Cue(); since_ = lastCueS_ = -1e9f; lastYawDeg_ = 0; }

 private:
  static float wrap(float deg) { return atan2f(sinf(deg * SceneV3::DEG), cosf(deg * SceneV3::DEG)) / SceneV3::DEG; }
  Cue current_;
  float since_ = -1e9f;
  float lastCueS_ = -1e9f, lastYawDeg_ = 0;
};
}  // namespace CuePlanner

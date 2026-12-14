#pragma once

// Corridor scan for the head-worn v3 pipeline (2026-12-06). Same rules as createScanController() in
// scripts/pipeline_v3.js with scanPattern 'corridor' (the reference the use-scenario simulations ran).
//  - Before the floor is found (and if `corridor` is false): the precessing rosette (Rosette::evaluate,
//    60 deg cone = printed gimbal travel), which also bootstraps the floor anchor.
//  - Afterwards: task-driven passes in the level frame, locked to the walking heading (head yaw, roll and
//    pitch compensated). The slow stepper only crosses the walking corridor; the fast servo picks the band:
//      Far   floor ring at min(farMaxM, farBaseM + farPerMps * v), +/- ringHalfWidthM (everything that stands
//            on the floor, steps and drops must cross it), distance weave +/- weave at weaveHz
//      Upper body/head band, level elevation weaving upperLoDeg..upperHiDeg (people, table tops, overhangs)
//      Near  steep floor ring at nearM, never shallower than nearMinDepDeg (urgent zone; feeds the floor
//            anchor and relock, which need > 50 deg beams)
//      Long  sparse look-ahead floor sweep (2026-12-10): longFarM straight ahead on every pass, curving back
//            to longNearM at the pass edges so the beam stays on the corridor floor
//      Wide  sweep to +/- wideDeg; at high walking speed extend the current side instead
//  - Deadline scheduler: region k must be revisited within R_k(v); the most overdue region (time since its
//    last pass / R_k) runs next. Dn = contactM + v (reactionS + v / 2 decelMps2) is the stopping distance:
//      R_far = (far - Dn) / v / farVisits, R_upper = (upperLookM - Dn) / v / 2, R_near, R_wide, R_long fixed.
//  - Each pass pans with a trapezoid (panDps / panDps2) and every reference feeds a per-axis follower with
//    speed/acceleration limits and brakes before the travel limits.
// See outputs/scan-70-report.md for scenario comparisons and motor timing assumptions.

#include <math.h>
#include "body_pose.h"
#include "scan_geometry.h"

namespace ScanCtl {
using BodyPose::DEG;

// The auto timer polls for one half-step at a time; 5 regular ticks span 1225 us (12 half-steps/deg -> <= 68 deg/s).
constexpr uint32_t autoTickUs = 245, autoControlTicks = 5, autoStepIntervalUs = 1191;
constexpr float autoControlPeriodS = autoTickUs * autoControlTicks * 1e-6f;

struct SweepShape {
  float farBaseM, weave, weaveHz, upperLoDeg, upperHiDeg, upperHz, upperLookM;
  bool extendWide;
};

struct Params {
  bool corridor = true;                  // false = plain rosette
  float radiusDeg = 60.0f;               // rosette cone
  double rateRadS = 1.05;               // start-up rosette with the horizontal follower active
  float rampS = 5.0f;
  // Axis envelope (firmware theta: +down). The v2 carrier clears the beam to theta 167; 150 = current limit.
  float thetaMinDeg = 30.0f, thetaMaxDeg = 150.0f, phiLimDeg = 60.0f;
  // Near ring: at least nearMinDepDeg below level so it always feeds the floor anchor/relock (> 50 deg beams),
  // also when the assumed floor height is too low (2026-12-09: height 0.80 m stored, ring at 35 deg, no relock).
  float nearMinDepDeg = 55.0f;
  float farPerMps = 1.0f, farMaxM = 3.2f, nearM = 1.15f, ringHalfWidthM = 0.6f, narrowM = 2.0f, wideDeg = 45.0f;
  SweepShape slow{1.3f, 0.12f, 3.0f, -18.0f, 8.0f, 2.5f, 2.3f, false};
  SweepShape fast{1.43f, 0.23f, 2.5f, -24.0f, 9.0f, 2.1f, 2.25f, true};
  float panDps = 58.0f, panDps2 = 400.0f, minSpeedMps = 0.6f;
  float contactM = 0.15f, reactionS = 0.8f, decelMps2 = 1.5f, minRevisitS = 0.4f;
  float farVisits = 3.0f, nearRevisitS = 4.0f, wideRevisitS = 5.0f;
  float longNearM = 3.0f, longFarM = 5.5f, longRevisitS = 2.0f;  // look-ahead floor, >= 5 m straight ahead
  float phiMaxDps = 60.0f, phiMaxDps2 = 440.0f, thetaMaxDps = 300.0f, thetaMaxDps2 = 3000.0f, followGain = 25.0f;
};

enum class Mode : uint8_t { Rosette, Far, Upper, Near, Wide, Long };
inline char modeCode(Mode m) {
  switch (m) {
    case Mode::Far: return 'f';
    case Mode::Upper: return 'u';
    case Mode::Near: return 'n';
    case Mode::Wide: return 'w';
    case Mode::Long: return 'l';
    default: return 'r';
  }
}

// Inputs from the pipeline (updated at the cue rate, read every autoControlTicks).
struct Context {
  bool valid = false;
  float roll = 0, pitch = 0, yaw = 0, heading = 0, floorH = NAN, speed = 0;
};

struct Output { float thetaDeg, phiDeg; Mode mode; };

inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }

class Controller {
 public:
  Params P;

  void reset() { *this = Controller(); }

  Output step(float t, float dt, const Context& c) {
    elapsed_ += dt;
    float refTh, refPh;
    if (P.corridor && c.valid && isfinite(c.floorH)) {
      if (mode_ == Mode::Rosette) {  // entering: start the first pass from the current pan angle
        hasPass_ = false;
        az_ = clampf(ph_, -P.wideDeg, P.wideDeg);
      }
      if (!hasPass_ || t - pass_.t0 >= pass_.T) newPass(t, c.speed);
      const SweepShape& shape = fastSweep_ ? P.fast : P.slow;
      mode_ = pass_.mode;
      az_ = pass_.at(t - pass_.t0);
      const float hd = atan2f(sinf(c.heading - c.yaw), cosf(c.heading - c.yaw));  // walking heading vs head
      const float az = hd + az_ * DEG;
      float el;
      if (pass_.mode == Mode::Upper) {
        const float m = 0.5f * (shape.upperHiDeg + shape.upperLoDeg), a = 0.5f * (shape.upperHiDeg - shape.upperLoDeg);
        el = (m + a * sinf(kTwoPi * shape.upperHz * t)) * DEG;
      } else if (pass_.mode == Mode::Long) {
        // Farthest straight ahead on every pass, whatever azimuth the pass starts from.
        const float edge = fminf(1.0f, fabsf(az_) / pass_.half);
        el = -atan2f(c.floorH, P.longNearM + (P.longFarM - P.longNearM) * (0.5f + 0.5f * cosf(0.5f * kTwoPi * edge)));
      } else {
        // Near: ring distance capped so its centre is nearMinDepDeg below level; the weave keeps a 2-D floor patch.
        const float base = pass_.mode == Mode::Near ? fminf(pass_.d, c.floorH / tanf(P.nearMinDepDeg * DEG)) : pass_.d;
        const float d = base * (1 + shape.weave * sinf(kTwoPi * shape.weaveHz * t));
        el = -atan2f(c.floorH, d);
      }
      const float lvl[3] = {cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el)};
      levelToAngles(lvl, c, refTh, refPh);
    } else {
      mode_ = Mode::Rosette;
      const float u = elapsed_ / P.rampS, ramp = u >= 1 ? 1.0f : u * u * (3 - 2 * u);
      tau_ += P.rateRadS * ramp * dt;
      const double twoPi = 6.283185307179586;
      double beta = fmod(Rosette::BETA_ZERO + Rosette::GAMMA * tau_, twoPi);
      if (beta < 0) beta += twoPi;
      const Rosette::Angles a = Rosette::evaluate(float(fmod(tau_, twoPi)), float(beta), P.radiusDeg);
      refTh = clampf(a.thetaDeg, 90 - P.radiusDeg, 90 + P.radiusDeg);
      refPh = clampf(a.phiDeg, -P.radiusDeg, P.radiusDeg);
    }
    // Feed-forward rates within one mode; across a switch the follower alone moves the axes.
    const bool same = hasPrev_ && prevMode_ == mode_;
    const float vTh = same ? clampf((refTh - prevTh_) / dt, -P.thetaMaxDps, P.thetaMaxDps) : 0;
    const float vPh = same ? clampf((refPh - prevPh_) / dt, -P.phiMaxDps, P.phiMaxDps) : 0;
    prevTh_ = refTh; prevPh_ = refPh; prevMode_ = mode_; hasPrev_ = true;
    follow(th_, thV_, refTh, vTh, P.thetaMaxDps, P.thetaMaxDps2, dt, P.thetaMinDeg, P.thetaMaxDeg);
    follow(ph_, phV_, refPh, vPh, P.phiMaxDps, P.phiMaxDps2, dt, -P.phiLimDeg, P.phiLimDeg);
    return {th_, ph_, mode_};
  }

 private:
  static constexpr float kTwoPi = 6.2831853f;

  // One pass: heading-relative level azimuth a0 -> a1 (deg) as a trapezoid in time.
  struct Pass {
    Mode mode = Mode::Far;
    float d = 0, half = 1, t0 = 0, T = 0, a0 = 0, D = 0, sg = 1, ta = 0, tc = 0, va = 0, amax = 1;
    float at(float u) const {
      u = clampf(u, 0, T);
      const float s = u < ta ? 0.5f * amax * u * u
                    : u < ta + tc ? 0.5f * va * ta + va * (u - ta)
                    : D - 0.5f * amax * (T - u) * (T - u);
      return a0 + sg * s;
    }
  };

  float revisitS(Mode k, float v, float far, float upperLookM) const {
    const float dn = P.contactM + v * (P.reactionS + v / (2 * P.decelMps2));
    if (k == Mode::Far) return fmaxf(P.minRevisitS, (far - dn) / v / P.farVisits);
    if (k == Mode::Upper) return fmaxf(P.minRevisitS, (upperLookM - dn) / v / 2);
    if (k == Mode::Long) return P.longRevisitS;
    return k == Mode::Near ? P.nearRevisitS : P.wideRevisitS;
  }

  // Regular passes cross the path. A wide pass extends the current side so the
  // next regular pass can use the entire return sweep for its own height band.
  void newPass(float t, float speed) {
    const float v = fmaxf(speed, P.minSpeedMps);
    // Only switch at the next pass, with hysteresis for noisy step-speed estimates.
    fastSweep_ = v >= (fastSweep_ ? 0.95f : 1.05f);
    const SweepShape& shape = fastSweep_ ? P.fast : P.slow;
    const float far = fminf(P.farMaxM, shape.farBaseM + P.farPerMps * v);
    const float wideSide = az_ > 0 ? 1.0f : az_ < 0 ? -1.0f : dir_;
    static const Mode kTasks[5] = {Mode::Far, Mode::Upper, Mode::Near, Mode::Wide, Mode::Long};
    Mode kind = Mode::Far;
    float worst = -INFINITY;
    for (int i = 0; i < 5; ++i) {
      if (kTasks[i] == Mode::Wide && shape.extendWide && wideSide == lastWideSide_) continue;
      const float late = (t - lastVisit_[i]) / revisitS(kTasks[i], v, far, shape.upperLookM);
      if (late > worst) { worst = late; kind = kTasks[i]; }
    }
    lastVisit_[int(kind) - 1] = t;
    const float half = kind == Mode::Wide ? P.wideDeg
                     : atan2f(P.ringHalfWidthM, kind == Mode::Far ? far : P.narrowM) / DEG;
    if (kind == Mode::Wide && shape.extendWide) {
      dir_ = lastWideSide_ = wideSide;
    } else {
      dir_ = -dir_;
    }
    Pass p;
    p.mode = kind;
    p.d = kind == Mode::Near ? P.nearM : far;
    p.half = half;
    p.t0 = t;
    p.a0 = az_;
    const float a1 = dir_ * half;
    p.D = fabsf(a1 - az_);
    p.sg = a1 >= az_ ? 1.0f : -1.0f;
    p.amax = P.panDps2;
    p.ta = fminf(P.panDps / P.panDps2, sqrtf(p.D / P.panDps2));
    p.va = P.panDps2 * p.ta;
    p.tc = fmaxf(0.0f, (p.D - p.va * p.ta) / fmaxf(1e-6f, p.va));
    p.T = 2 * p.ta + p.tc;
    pass_ = p;
    hasPass_ = true;
  }

  void follow(float& x, float& v, float ref, float refV, float vmax, float amax, float dt,
              float lo, float hi) const {
    // Leave room for this tick's motion and subsequent braking: |v|*dt + v²/(2*amax).
    const float dv = amax * dt;
    const float lowerSpeed = sqrtf(dv * dv + 2 * amax * fmaxf(0, x - lo)) - dv;
    const float upperSpeed = sqrtf(dv * dv + 2 * amax * fmaxf(0, hi - x)) - dv;
    const float vCmd = clampf(refV + P.followGain * (ref - x), -fminf(vmax, lowerSpeed), fminf(vmax, upperSpeed));
    v += clampf(vCmd - v, -dv, dv);
    x = clampf(x + v * dt, lo, hi);
  }

  // Level-frame direction (head-yaw aligned) -> body angles, clamped to the axis envelope.
  void levelToAngles(const float l[3], const Context& c, float& theta, float& phi) const {
    const float x1 = l[0] * cosf(c.pitch) + l[2] * sinf(c.pitch), z1 = -l[0] * sinf(c.pitch) + l[2] * cosf(c.pitch);
    const float x = x1, y = l[1] * cosf(c.roll) + z1 * sinf(c.roll), z = -l[1] * sinf(c.roll) + z1 * cosf(c.roll);
    const float n = sqrtf(x * x + y * y + z * z);
    theta = clampf(acosf(clampf(z / n, -1, 1)) / DEG, P.thetaMinDeg, P.thetaMaxDeg);
    phi = clampf(atan2f(y, x) / DEG, -P.phiLimDeg, P.phiLimDeg);
  }

  double tau_ = 0;
  float elapsed_ = 0;
  Mode mode_ = Mode::Rosette, prevMode_ = Mode::Rosette;
  bool hasPrev_ = false, hasPass_ = false, fastSweep_ = false;
  Pass pass_;
  float az_ = 0, dir_ = 1, lastWideSide_ = 0;
  float lastVisit_[5] = {-1e9f, -1e9f, -1e9f, -1e9f, -1e9f};  // Far, Upper, Near, Wide, Long
  float prevTh_ = 90, prevPh_ = 0, th_ = 90, thV_ = 0, ph_ = 0, phV_ = 0;
};
}  // namespace ScanCtl

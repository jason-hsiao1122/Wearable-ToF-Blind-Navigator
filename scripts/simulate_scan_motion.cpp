#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../arduino/tf/scan_controller.h"
#include "../arduino/tf/auto_step_recovery.h"

namespace {
constexpr float stepsPerDeg = 4320.0f / 360.0f;

struct Motion {
  double position, speed = 0, peakSpeed = 0, peakAcceleration = 0;
  double minAngle, maxAngle;
  explicit Motion(double start) : position(start), minAngle(start), maxAngle(start) {}

  void sample(double angle, double dt) {
    const double nextSpeed = (angle - position) / dt;
    peakSpeed = std::max(peakSpeed, std::abs(nextSpeed));
    peakAcceleration = std::max(peakAcceleration, std::abs(nextSpeed - speed) / dt);
    minAngle = std::min(minAngle, angle);
    maxAngle = std::max(maxAngle, angle);
    position = angle;
    speed = nextSpeed;
  }
};

// Synthetic 20 ms pose feeds. Include a lost floor lock and vigorous head turns;
// scheduler stress is applied separately below.
ScanCtl::Context context(float t, float speed, float height, int path) {
  ScanCtl::Context c;
  c.valid = path != 0 && t >= 7.0f && !(path == 4 && t >= 28 && t < 32);
  c.floorH = height;
  c.speed = t >= 8.0f ? speed : 0;
  if (path == 2) {
    c.pitch = 10 * ScanCtl::DEG * sinf(8 * t);
    c.roll = 6 * ScanCtl::DEG * sinf(5 * t);
    c.yaw = 55 * ScanCtl::DEG * sinf(2.5f * t);
  } else if (path == 3) {
    c.heading = std::min(90.0f, std::max(0.0f, (t - 16) * 60)) * ScanCtl::DEG;
    c.yaw = c.heading + 30 * ScanCtl::DEG * sinf(4 * t);
    c.pitch = -12 * ScanCtl::DEG;
    c.speed *= 1.0f + 0.18f * sinf(t);
  } else if (path == 4) {
    c.yaw = 80 * ScanCtl::DEG * sinf(4 * t);
    c.pitch = 22 * ScanCtl::DEG * sinf(4 * t);
    c.roll = 15 * ScanCtl::DEG * sinf(3 * t);
  }
  return c;
}

bool run(const char* config, ScanCtl::Params p, int intervalUs, int path, float speed, float height, int jitter) {
  ScanCtl::Controller scan;
  scan.P = p;
  ScanCtl::Output current{90, 0, ScanCtl::Mode::Rosette};
  Motion phi(0), theta(90), pwm(90);
  AutoStepRecovery recovery;
  constexpr int tickUs = ScanCtl::autoTickUs, controlTicks = ScanCtl::autoControlTicks;
  uint32_t random = uint32_t(path + speed * 100 + height * 111);
  bool wideLeft = false, wideRight = false;
  int64_t lastControlUs = -1;
  int callbacks = 0, lastTickUs = 0, lastPwmUs = 0, lastStepUs = 0, emitted = 0, target = 0;
  int peakLag = 0, recoveries = 0, resumed = 0, firstLagUs = -1, minPulseUs = 0, minCatchUpPulseUs = 0;
  for (int scheduledUs = 0; scheduledUs < 60000000; scheduledUs += tickUs) {
    const int phase = scheduledUs + path * 1609 + int(speed * 1739 + height * 2851);
    if (jitter && (phase % 91000 >= 90000 || (phase >= 22000000 && phase < 22004000))) continue;
    random = random * 1664525u + 1013904223u;
    const int jitterUs = jitter >= 2 ? int((random >> 16) % (jitter == 4 ? 301 : jitter == 3 ? 101 : 31)) : 0;
    const int us = std::max(lastTickUs, scheduledUs + jitterUs);
    const bool restoredRate = recovery.advance(us, us - lastTickUs, emitted == target);
    lastTickUs = us;
    const int64_t scanUs = recovery.scanUs;
    if (!recovery.catchingUp &&
        (++callbacks >= controlTicks || lastControlUs < 0) && scanUs != lastControlUs) {
      callbacks = 0;
      const int64_t dtUs = lastControlUs < 0 ? controlTicks * tickUs : scanUs - lastControlUs;
      lastControlUs = scanUs;
      const float dt = fminf(2 * ScanCtl::autoControlPeriodS, dtUs * 1e-6f);
      const float t = scanUs * 1e-6f;
      const float poseTime = (us / 20000) * 0.02f;
      current = scan.step(t, dt, context(poseTime, speed, height, path));
      if (current.mode == ScanCtl::Mode::Wide) {
        wideLeft = wideLeft || current.phiDeg >= p.wideDeg - 1;
        wideRight = wideRight || current.phiDeg <= -p.wideDeg + 1;
      }
      // Controller derivatives use its bounded integration step. Pulse spacing
      // below uses elapsed clock time, including skipped callbacks.
      phi.sample(current.phiDeg, dt);
      theta.sample(current.thetaDeg, dt);
      target = lroundf(current.phiDeg * stepsPerDeg);
    }
    if (us - lastPwmUs >= 20000) {
      pwm.sample(current.thetaDeg, (us - lastPwmUs) * 1e-6);
      lastPwmUs = us;
    }
    const int lag = std::abs(target - emitted);
    peakLag = std::max(peakLag, lag);
    if (recovery.startIfLagged(lag)) {
      if (firstLagUs < 0) firstLagUs = us;
      ++recoveries;
    }
    if (restoredRate && !recovery.catchingUp) ++resumed;
    const int pulseGapUs = us - lastStepUs;
    const int minIntervalUs = recovery.catchingUp ? AutoStepRecovery::catchUpIntervalUs : intervalUs;
    if (lag && pulseGapUs >= minIntervalUs) {
      if (lastStepUs > 0 && (!minPulseUs || pulseGapUs < minPulseUs)) minPulseUs = pulseGapUs;
      if (recovery.catchingUp && (!minCatchUpPulseUs || pulseGapUs < minCatchUpPulseUs)) minCatchUpPulseUs = pulseGapUs;
      emitted += target > emitted ? 1 : -1;
      lastStepUs = us;
    }
  }
  std::printf("%s,%d,%.1f,%.1f,%d,%.4f,%.3f,%.4f,%.3f,%.4f,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d\n",
              config, path, speed, height, jitter, phi.peakSpeed, phi.peakAcceleration, theta.peakSpeed,
              theta.peakAcceleration, pwm.peakSpeed, pwm.peakAcceleration, phi.minAngle, phi.maxAngle,
              theta.minAngle, theta.maxAngle, peakLag, recoveries, firstLagUs, minPulseUs, resumed, minCatchUpPulseUs);
  return (std::strcmp(config, "firmware") != 0 || recoveries == 0) &&
         peakLag <= AutoStepRecovery::maxLagSteps + 2 && recoveries - resumed <= 1 &&
         (minCatchUpPulseUs == 0 || minCatchUpPulseUs >= AutoStepRecovery::catchUpIntervalUs) &&
         minPulseUs >= intervalUs && 1e6 / (minPulseUs * stepsPerDeg) <= 70.0 &&
         phi.peakSpeed <= 70.0 &&
         (path != 1 || speed < 1.05f || (wideLeft && wideRight)) &&
         phi.minAngle >= -p.phiLimDeg && phi.maxAngle <= p.phiLimDeg &&
         theta.minAngle >= p.thetaMinDeg && theta.maxAngle <= p.thetaMaxDeg;
}
}  // namespace

int main(int argc, char** argv) {
  ScanCtl::Params p;
  if (argc != 2 && argc != 7) {
    std::fprintf(stderr, "Usage: simulate_scan_motion ID [PHI_SPEED PHI_ACCEL PAN_SPEED PAN_ACCEL ROSETTE_RATE]\n");
    return 2;
  }
  if (argc == 7) {
    p.phiMaxDps = std::atof(argv[2]);
    p.phiMaxDps2 = std::atof(argv[3]);
    p.panDps = std::atof(argv[4]);
    p.panDps2 = std::atof(argv[5]);
    p.rateRadS = std::atof(argv[6]);
    if (!(p.phiMaxDps > 0 && p.phiMaxDps2 > 0 && p.panDps > 0 && p.panDps2 > 0 && p.rateRadS > 0)) return 2;
  }
  std::puts("config,path,walk_mps,height_m,jitter,phi_deg_s,phi_deg_s2,theta_deg_s,theta_deg_s2,theta_pwm_deg_s,theta_pwm_deg_s2,phi_min,phi_max,theta_min,theta_max,max_lag_half_steps,recoveries,first_lag_us,min_pulse_us,resumed,min_catch_up_pulse_us");
  bool passed = true;
  for (int path = 0; path <= 4; ++path)
    for (float speed : {0.6f, 0.9f, 1.2f, 1.8f})
      for (float height : {1.4f, 1.75f, 2.2f})
        for (int jitter : {0, 1, 2, 3, 4}) {
          passed = run(argv[1], p, ScanCtl::autoStepIntervalUs, path, speed, height, jitter) && passed;
        }
  return std::strcmp(argv[1], "firmware") == 0 && !passed ? 1 : 0;
}

#pragma once

#include <stdint.h>

struct AutoStepRecovery {
  static constexpr int maxLagSteps = 6;
  static constexpr uint32_t catchUpIntervalUs = 2500;
  static constexpr int64_t settleUs = 30000;
  static constexpr int64_t rampUs = 500000;

  int64_t scanUs = 0;
  bool catchingUp = false;
  int64_t settledSinceUs = -1;
  int64_t rampStartedUs = -1;

  bool startIfLagged(int lagSteps) {
    if (catchingUp || lagSteps <= maxLagSteps) return false;
    catchingUp = true;
    settledSinceUs = rampStartedUs = -1;
    return true;
  }

  // Return true once the original scan rate is restored.
  bool advance(int64_t nowUs, int64_t deltaUs, bool atTarget) {
    if (catchingUp) {
      if (!atTarget) settledSinceUs = -1;
      else if (settledSinceUs < 0) settledSinceUs = nowUs;
      else if (nowUs - settledSinceUs >= settleUs) {
        catchingUp = false;
        rampStartedUs = nowUs;
      }
      return false;
    }
    if (rampStartedUs >= 0) {
      const int64_t rampElapsedUs = nowUs - rampStartedUs;
      if (rampElapsedUs < rampUs) {
        scanUs += deltaUs * rampElapsedUs / rampUs;
        return false;
      }
      rampStartedUs = -1;
      scanUs += deltaUs;
      return true;
    }
    scanUs += deltaUs;
    return false;
  }
};

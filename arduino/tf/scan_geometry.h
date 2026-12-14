#pragma once
#include <math.h>

namespace Rosette {
constexpr float PI_F = 3.14159265358979323846f;
constexpr float TWO_PI_F = 2.0f * PI_F;
constexpr float DEG_PER_RAD = 180.0f / PI_F;
constexpr float GAMMA = -0.2360679774997897f; // 2 - sqrt(5)
constexpr float BETA_ZERO = PI_F / 2.0f - GAMMA * PI_F / 2.0f;

struct Angles { float thetaDeg; float phiDeg; };

inline float clampUnit(float value) {
  return value < -1.0f ? -1.0f : (value > 1.0f ? 1.0f : value);
}

inline Angles evaluate(float radialPhase, float beta, float radiusDeg) {
  const float q = asinf(clampUnit(0.95f * sinf(radialPhase))) / asinf(0.95f);
  const float rho = radiusDeg / DEG_PER_RAD * (0.45f*q + 0.55f*q*q*q);
  const float nx = cosf(rho);
  const float ny = sinf(rho) * cosf(beta);
  const float nz = sinf(rho) * sinf(beta);
  // Numerical roundoff at the cone extrema must not trigger a false limit.
  float theta = acosf(clampUnit(nz)) * DEG_PER_RAD;
  float phi = atan2f(ny, nx) * DEG_PER_RAD;
  return {fmaxf(90.0f-radiusDeg, fminf(90.0f+radiusDeg, theta)),
          fmaxf(-radiusDeg, fminf(radiusDeg, phi))};
}

// Wrap the TWO phases separately. Wrapping tau then recomputing gamma*tau
// would jump beta and incorrectly repeat the first few petals.
inline void advance(float &radialPhase, float &beta, float delta) {
  radialPhase = fmodf(radialPhase + delta, TWO_PI_F);
  beta = fmodf(beta + GAMMA * delta, TWO_PI_F);
  if (beta < 0.0f) beta += TWO_PI_F;
}
}

#pragma once

#include <math.h>
#include <stdint.h>

namespace ScanScene {
constexpr float GROUND_TOLERANCE_M = 0.05f;
constexpr float CEILING_TOLERANCE_M = 0.06f;
constexpr float PATH_HALF_WIDTH_M = 0.35f;
constexpr float DEMO_CLEARANCE_M = 1.85f;  // Demo envelope above the detected floor.
constexpr float WARNING_DISTANCE_M = 1.50f;
constexpr float URGENT_DISTANCE_M = 0.80f;

enum class Surface { Unknown, Ground, Wall, Obstacle, Ceiling };
enum class Risk { None, Warning, Urgent };

struct Point { float x, y, z; };
struct Detection { Surface surface; Risk risk; };

inline Point pointAtRange(float r, float thetaDeg, float phiDeg) {
  constexpr float DEG_TO_RADIANS = 0.017453292519943295f;
  const float theta = thetaDeg * DEG_TO_RADIANS;
  const float phi = phiDeg * DEG_TO_RADIANS;
  const float horizontal = r * sinf(theta);
  return {horizontal * cosf(phi), horizontal * sinf(phi), r * cosf(theta)};
}

inline const char* surfaceName(Surface surface) {
  switch (surface) {
    case Surface::Ground: return "ground";
    case Surface::Wall: return "wall";
    case Surface::Obstacle: return "obstacle";
    case Surface::Ceiling: return "ceiling";
    case Surface::Unknown: return "unknown";
  }
  return "unknown";
}

inline const char* riskName(Risk risk) {
  switch (risk) {
    case Risk::Warning: return "warning";
    case Risk::Urgent: return "urgent";
    case Risk::None: return "none";
  }
  return "none";
}

class Classifier {
 public:
  void reset() {
    count = next = 0;
    floorZ = roofZ = NAN;
  }

  float groundZM() const { return floorZ; }
  float ceilingZM() const { return roofZ; }

  Detection observe(Point point, uint32_t nowMs) {
    constexpr float MIN_PLANE_OFFSET_M = 0.15f;
    // shortcut: keep the initial planes while the base is still, reacquire after relocating.
    if (!isfinite(floorZ) && point.z <= -MIN_PLANE_OFFSET_M) {
      floorZ = horizontalPlaneZ(point, nowMs, GROUND_TOLERANCE_M, true);
    }
    if (!isfinite(roofZ) && point.z >= MIN_PLANE_OFFSET_M) {
      roofZ = horizontalPlaneZ(point, nowMs, CEILING_TOLERANCE_M, false);
    }

    const bool groundKnown = isfinite(floorZ);
    const float height = point.z - floorZ;
    const bool withinClearance = groundKnown ? height <= DEMO_CLEARANCE_M :
                                 fabsf(point.z) <= MIN_PLANE_OFFSET_M;
    Risk risk = Risk::None;
    if (point.x > 0.0f && point.x <= WARNING_DISTANCE_M &&
        fabsf(point.y) <= PATH_HALF_WIDTH_M && withinClearance) {
      risk = point.x <= URGENT_DISTANCE_M ? Risk::Urgent : Risk::Warning;
    }

    Detection detection{Surface::Unknown, Risk::None};
    if (groundKnown && fabsf(height) <= GROUND_TOLERANCE_M) {
      detection.surface = Surface::Ground;
    } else if (isfinite(roofZ) && fabsf(point.z - roofZ) <= CEILING_TOLERANCE_M) {
      detection = {Surface::Ceiling, risk};
    } else if ((groundKnown && height > 0.0f) || (!groundKnown && point.z > -MIN_PLANE_OFFSET_M)) {
      detection = {looksLikeWall(point, nowMs) ? Surface::Wall : Surface::Obstacle, risk};
    }
    history[next] = {point, nowMs};
    next = (next + 1) % HISTORY_POINTS;
    if (count < HISTORY_POINTS) ++count;
    return detection;
  }

 private:
  static constexpr unsigned HISTORY_POINTS = 1100;
  static constexpr uint32_t HISTORY_MAX_AGE_MS = 11000;

  struct Observation { Point point; uint32_t timeMs; };

  float horizontalPlaneZ(Point point, uint32_t nowMs, float tolerance, bool ground) const {
    unsigned hits = 1;
    float minX = point.x, maxX = point.x, minY = point.y, maxY = point.y;
    float sumZ = point.z, sumX = 0.0f, sumY = 0.0f;
    float squaresX = 0.0f, squaresY = 0.0f, productsXY = 0.0f;
    constexpr float NEAR_RADIUS_M = 0.60f;
    float nearestSquared = point.x * point.x + point.y * point.y;
    for (unsigned index = 0; index < count; ++index) {
      const auto& observation = history[index];
      const Point other = observation.point;
      if (nowMs - observation.timeMs > HISTORY_MAX_AGE_MS ||
          fabsf(point.z - other.z) > tolerance) continue;
      const float dx = other.x - point.x, dy = other.y - point.y;
      sumX += dx;
      sumY += dy;
      sumZ += other.z;
      squaresX += dx * dx;
      squaresY += dy * dy;
      productsXY += dx * dy;
      minX = fminf(minX, other.x);
      maxX = fmaxf(maxX, other.x);
      minY = fminf(minY, other.y);
      maxY = fmaxf(maxY, other.y);
      nearestSquared = fminf(nearestSquared, other.x * other.x + other.y * other.y);
      ++hits;
    }
    if (hits < 8 || maxX - minX < 0.32f || maxY - minY < 0.24f ||
        (ground && nearestSquared > NEAR_RADIUS_M * NEAR_RADIUS_M)) return NAN;

    // Both horizontal covariance axes must have support, so a single line of returns is insufficient.
    constexpr float MIN_VARIANCE_M2 = 0.055f * 0.055f;
    const float meanX = sumX / hits, meanY = sumY / hits;
    const float xx = squaresX / hits - meanX * meanX - MIN_VARIANCE_M2;
    const float yy = squaresY / hits - meanY * meanY - MIN_VARIANCE_M2;
    const float xy = productsXY / hits - meanX * meanY;
    if (xx < 0.0f || yy < 0.0f || xx * yy < xy * xy) return NAN;
    return sumZ / hits;
  }

  struct PlaneSupport {
    static constexpr float BIN_WIDTH_M = 0.16f;
    static constexpr int CENTER = 7;
    static constexpr int BIN_COUNT = 2 * CENTER + 1;
    struct Bin { float minZ, maxZ; unsigned hits; };
    Bin bins[BIN_COUNT]{};

    explicit PlaneSupport(float z) { add(0.0f, z); }

    void add(float offset, float z) {
      const int index = static_cast<int>(offset / BIN_WIDTH_M + CENTER + 0.5f);
      auto& bin = bins[index];
      if (bin.hits == 0) bin.minZ = bin.maxZ = z;
      if (z < bin.minZ) bin.minZ = z;
      if (z > bin.maxZ) bin.maxZ = z;
      ++bin.hits;
    }

    bool isWall() const {
      int first = CENTER, last = CENTER;
      while (first > 0 && bins[first - 1].hits > 0) --first;
      while (last + 1 < BIN_COUNT && bins[last + 1].hits > 0) ++last;
      if (last - first < 5) return false;  // At least 0.80 m between bin centers.
      float minZ = bins[CENTER].minZ, maxZ = bins[CENTER].maxZ;
      unsigned hits = 0;
      for (int index = first; index <= last; ++index) {
        const auto& bin = bins[index];
        hits += bin.hits;
        minZ = fminf(minZ, bin.minZ);
        maxZ = fmaxf(maxZ, bin.maxZ);
      }
      return hits >= 8 && maxZ - minZ >= 0.25f;
    }
  };

  bool looksLikeWall(Point point, uint32_t nowMs) const {
    // shortcut: axis-aligned indoor planes with a stationary base, use pose and plane fitting for general rooms.
    constexpr float PLANE_TOLERANCE_M = 0.06f;
    constexpr float NEIGHBORHOOD_M = PlaneSupport::CENTER * PlaneSupport::BIN_WIDTH_M;
    PlaneSupport alongX(point.z), alongY(point.z);
    const bool groundKnown = isfinite(floorZ), ceilingKnown = isfinite(roofZ);
    for (unsigned index = 0; index < count; ++index) {
      const auto& observation = history[index];
      if (nowMs - observation.timeMs > HISTORY_MAX_AGE_MS) continue;
      const Point other = observation.point;
      if ((groundKnown && other.z <= floorZ + GROUND_TOLERANCE_M) ||
          (ceilingKnown && fabsf(other.z - roofZ) <= CEILING_TOLERANCE_M)) continue;
      const float dx = other.x - point.x;
      const float dy = other.y - point.y;
      if (fabsf(dy) <= PLANE_TOLERANCE_M && fabsf(dx) <= NEIGHBORHOOD_M) alongX.add(dx, other.z);
      if (fabsf(dx) <= PLANE_TOLERANCE_M && fabsf(dy) <= NEIGHBORHOOD_M) alongY.add(dy, other.z);
    }
    return alongX.isWall() || alongY.isWall();
  }

  Observation history[HISTORY_POINTS];
  unsigned count = 0;
  unsigned next = 0;
  float floorZ = NAN;
  float roofZ = NAN;
};
}

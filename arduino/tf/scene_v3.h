#pragma once

// v3 scene classification in the level / odometry frames. Same rules as createScene() in
// scripts/pipeline_v3.js (the reference that the use-scenario simulations ran).
// Surfaces: ground, drop, ceiling, overhead (above head, never cued), wall, obstacle, void, unknown.
// Thresholds are design values; see docs/device-usage-rules.md for what is simulated vs. measured.

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <algorithm>
#include "body_pose.h"

namespace SceneV3 {
using BodyPose::DEG;

enum class Surface : uint8_t { Unknown, Ground, Drop, Ceiling, Overhead, Wall, Obstacle, Void };
enum class Kind : uint8_t { Obstacle, Wall, Drop, Void };
enum class Band : uint8_t { Foot, Body, Head };

inline const char* surfaceName(Surface s) {
  switch (s) {
    case Surface::Ground: return "ground";
    case Surface::Drop: return "drop";
    case Surface::Ceiling: return "ceiling";
    case Surface::Overhead: return "overhead";
    case Surface::Wall: return "wall";
    case Surface::Obstacle: return "obstacle";
    case Surface::Void: return "void";
    default: return "unknown";
  }
}
inline const char* bandName(Band b) { return b == Band::Foot ? "foot" : b == Band::Head ? "head" : "body"; }

// Printed gimbal v2 carrier (cad/build_gimbal.py lu_fwd 15, lu_raise 38; 2026-12-05): the TF-Luna front-face
// centre is NOT on the tilt axis. At theta 90 it sits SENSOR_FWD_M ahead of and SENSOR_UP_M above the
// tilt/pan axis crossing (the gimbal pivot), and both offsets turn with tilt and pan. All points and heights
// are relative to the pivot; the floor height (sensorHeightM / floorH) is the PIVOT height above the floor.
// Same constants as SENSOR_FWD_M / SENSOR_UP_M in scripts/pipeline_v3.js.
constexpr float SENSOR_FWD_M = 0.02175f;  // 15 mm carrier offset + 6.75 mm to the TF-Luna front face
constexpr float SENSOR_UP_M = 0.038f;

// Beam origin (TF-Luna front-face centre) in the body frame. Firmware theta: 90 = level, +theta = down.
// Forward unit = the beam; "up" unit = the carrier's up, (-cos th cos ph, -cos th sin ph, sin th).
inline void sensorOrigin(float thetaDeg, float phiDeg, float fwdM, float upM, float out[3]) {
  const float th = thetaDeg * DEG, ph = phiDeg * DEG;
  const float horiz = fwdM * sinf(th) - upM * cosf(th);
  out[0] = horiz * cosf(ph);
  out[1] = horiz * sinf(ph);
  out[2] = fwdM * cosf(th) + upM * sinf(th);
}

struct Params {
  // Learned by default (NAN): the floor anchors the sensor height; the head-worn user height is that
  // plus crownM. A number is an optional override (`height`, `user` commands).
  float sensorHeightM = NAN;
  float userHeightM = NAN;
  float crownM = 0.10f;
  float sensorFwdM = SENSOR_FWD_M, sensorUpM = SENSOR_UP_M;  // beam origin vs. the gimbal pivot (0, 0 = v1)
  // Floor anchor (same as pipeline_v3.js): bootstrap from the LOWEST 2-D-spread height cluster of steep
  // beams once the attitude has settled; then every floorUpdateS move the height toward the median
  // residual of recent steep floor returns, at most floorStepM per update.
  float floorBootWindowS = 4.0f, floorBootSpreadM = 0.05f, floorMinM = 0.8f, floorMaxM = 2.2f;
  // Relock while still: 2-D spread like the bootstrap (a wall foot is a line). Was 0.10 m, which the arc-shaped
  // near ring never reached, so a wrong stored height was never corrected (2026-12-09).
  float floorRelockSpreadM = 0.05f;
  // Relock gate (2026-12-09 night log): worn or held, the head turns 5-18 deg/s, so the IMU-still gate never opened.
  // The caller passes max(stillFor, standFor): no step for floorRelockStillS is enough. Against a table or the
  // user's own body in the near ring, the moderately steep beams (-10 .. -floorAnchorMinDepDeg) of the last
  // floorRelockAgreeS must agree with the new height: >= floorRelockAgreeMin hits within floorRelockAgreeM,
  // and >= floorRelockAgreeShare of them. Thresholds from that one log; verify.
  float floorRelockAgreeS = 3.0f, floorRelockAgreeM = 0.12f, floorRelockAgreeShare = 0.3f;
  int floorRelockAgreeMin = 15;
  float floorAnchorMinDepDeg = 50.0f;  // shallow beams read the floor a few cm high (2 deg footprint)
  float floorUpdateS = 0.25f, floorWindowS = 2.0f, floorGain = 0.5f, floorStepM = 0.02f;
  int floorMinPoints = 15;
  float floorInlierShare = 0.5f;
  // Was 0.10 m, which the arc-shaped near ring never reached: in the 2026-12-10 hallway log the height never moved
  // from the stored 1.500 m although every near pass read the floor 5-10 cm high.
  float floorFitSpreadM = 0.05f;
  // Residual attitude error (same log: the floor rose 2-9 deg ahead, drifting over 2 min). A RANSAC plane through the
  // near AND far floor returns of the last tiltWindowS corrects pitch/roll, slowly after tiltFastS so a step or box
  // ahead cannot be learned as a slope. Slopes within tiltDeadDeg are left alone (oblique beams read the floor
  // slightly high; learning that would hide low boxes). floorTiltMaxDeg 0 = off.
  float floorTiltMaxDeg = 10.0f, tiltUpdateS = 0.5f, tiltWindowS = 12.0f, tiltSampleS = 0.05f, tiltInlierM = 0.05f;
  float tiltInlierShare = 0.6f, tiltNearM = 1.3f, tiltFarM = 1.6f, tiltGain = 0.3f;
  float tiltFastS = 15.0f, tiltFastDps = 1.5f, tiltSlowDps = 0.3f, tiltDeadDeg = 1.5f;
  int tiltMinPoints = 60, tiltMinEach = 10;
  float groundTolM = 0.04f, rangeTolSlope = 0.015f, dropM = 0.07f, floorSearchM = 0.15f, floorRelockStillS = 1.5f;
  float ceilingMinM = 2.0f, headMarginM = 0.10f;
  float wallFitRadiusM = 0.9f, wallMinLengthM = 0.8f, wallMaxRmsM = 0.05f, wallMinHeightM = 0.4f;
  int wallMinPoints = 10;
  float historyAgeMovingS = 3.0f, historyAgeStillS = 6.0f;
  float voidMaxExpectedM = 3.0f, voidMinDepressionDeg = 20.0f, healthAlpha = 0.02f, healthMin = 0.6f, voidFloorRatio = 3.0f;
  static constexpr float ttcWarnS = 8.0f, ttcUrgentS = 3.0f;
  float pathHalfWidthM = 0.30f, sideLookM = 1.8f, minSpeedMps = 0.4f;
  float holdObstacleS = 3.0f, holdDropS = 4.0f, holdVoidS = 1.5f, dropLookM = 3.0f, dropUrgentM = 1.2f;
  // Path coverage ('stale' cue) counts floor returns up to pathSeenMaxM ahead (corridor far ring: up to 2.5 m).
  float pathSeenMaxM = 3.2f;
  float footBandM = 0.30f, floorClearRadiusM = 0.10f, clearHeightTolM = 0.10f, servoLagUncS = 0.005f;
  int voidSupport = 3;
  float supportWindowS = 1.0f, supportRadiusM = 0.30f, poseUncBaseM = 0.05f, poseUncPerM = 0.10f;
  float sideOffsetM = 0.6f, sideSeenS = 2.0f, fovHalfDeg = 1.0f;
  int sideMinFloorHits = 3;
  float postRadiusM = 0.12f, postMinHeightM = 0.3f, postMaxSpreadM = 0.08f, postClearM = 0.6f, postWindowS = 6.0f;
  int postMinPoints = 4;
};

struct Sample {
  float t;            // latency-corrected time, s
  bool valid;
  float r;            // m
  float thetaDeg, thetaRateDps, phiDeg;
  bool nearBlind;     // valid frame closer than the 0.2 m minimum
  float dz;           // sensor height change from neck rotation (BodyPose::neckDz)
};

// Wall line fit (odometry frame) and narrow vertical post, handed to the landmark anchor.
struct WallFit { float ux, uy, mx, my, lo, hi; };
struct PostFit { float x, y; int n; };

struct Observation {
  bool hasWallFit = false, hasPostFit = false;
  WallFit wallFit{};
  PostFit postFit{};
  Surface surface = Surface::Unknown;
  float elevDeg = 0, H = NAN;
  float p[3] = {NAN, NAN, NAN};  // level frame point
};

struct Hazard {
  Kind kind;
  Band band;
  float fx, ly, H, age, azimuthDeg, ttcS;
  float x, y;  // Selected hazard in the map frame.
  uint8_t level;  // 1 warning, 2 urgent
};

struct Risks {
  bool hasObstacle = false, hasDrop = false, hasVoid = false;
  Hazard obstacle{}, drop{}, voidHazard{};
  float coverageAgeS = INFINITY, headCoverageAgeS = INFINITY;
  int8_t freeSide = 0;  // +1 left corridor free, -1 right, 0 unknown/none (shifted corridors checked)
  bool degraded = false;
  float floorHealth = 1.0f;
};

class Scene {
 public:
  Params P;
  explicit Scene(const Params& p = Params()) : P(p) { reset(true); }

  void reset(bool keepPrior) {
    floorH_ = keepPrior ? P.sensorHeightM : NAN;
    floorSource_ = isfinite(floorH_) ? "prior" : "none";
    ceilH_ = NAN;
    floorN_ = ceilN_ = histN_ = hazN_ = groundN_ = obsN_ = farN_ = farW_ = 0;
    lastFloorFit_ = lastTiltFit_ = lastTiltSample_ = tiltFirst_ = -1e9f;
    pitchCorr_ = rollCorr_ = reportedPitch_ = reportedRoll_ = 0;
    tiltN_ = 0;
    histHead_ = groundHead_ = 0;
    lastPathSeen_ = lastHeadSeen_ = -1e9f;
    floorHealth_ = 1.0f;
    event_[0] = '\0';
  }

  float floorH() const { return floorH_; }
  // Floor-plane attitude correction (rad), to be added to the IMU roll/pitch.
  float pitchCorr() const { return pitchCorr_; }
  float rollCorr() const { return rollCorr_; }
  // Head-worn user height: override, or learned floor height + crown.
  float userHeight() const { return isfinite(P.userHeightM) ? P.userHeightM : floorH_ + P.crownM; }
  float ceilH() const { return ceilH_; }
  const char* floorSource() const { return floorSource_; }
  int hazardCount() const { return hazN_; }
  // One pending event line (floor/ceiling lock), cleared when read.
  bool takeEvent(char* out, size_t size) {
    if (!event_[0]) return false;
    strncpy(out, event_, size);
    out[size - 1] = '\0';
    event_[0] = '\0';
    return true;
  }

  Observation observe(const Sample& s, const BodyPose::Pose& pose, bool still, float stillFor, bool poseReady) {
    Observation out;
    const float th = s.thetaDeg * DEG, ph = s.phiDeg * DEG;
    const float beam[3] = {sinf(th) * cosf(ph), sinf(th) * sinf(ph), cosf(th)};
    float dl[3], ob[3], ol[3];
    BodyPose::levelFromBody(beam, pose.roll + rollCorr_, pose.pitch + pitchCorr_, dl);
    sensorOrigin(s.thetaDeg, s.phiDeg, P.sensorFwdM, P.sensorUpM, ob);
    BodyPose::levelFromBody(ob, pose.roll + rollCorr_, pose.pitch + pitchCorr_, ol);  // beam origin, level frame, vs. the pivot
    const float elev = asinf(clampf(dl[2], -1, 1)) / DEG;
    out.elevDeg = elev;
    // Head-height coverage: a near-level beam (valid or not) within +/-20 deg of the walking heading.
    {
      float azH = atan2f(dl[1], dl[0]) + (pose.yaw - pose.heading);
      azH = atan2f(sinf(azH), cosf(azH));
      if (fabsf(azH) <= 20 * DEG && elev >= -3 && elev <= 12) lastHeadSeen_ = s.t;
    }
    const float c = cosf(pose.yaw), sn = sinf(pose.yaw);
    const bool floorKnown = isfinite(floorH_);

    // Heights use the neutral pivot height; dz is the change from looking down/up, ol[2] the beam origin.
    const float oz = s.dz + ol[2];
    const float expR = floorKnown && elev < -P.voidMinDepressionDeg ? (floorH_ + oz) / sinf(-elev * DEG) : INFINITY;
    if (expR <= P.voidMaxExpectedM && !s.nearBlind) floorHealth_ += P.healthAlpha * ((s.valid ? 1.0f : 0.0f) - floorHealth_);

    if (!s.valid) {
      if (!s.nearBlind && expR <= P.voidMaxExpectedM) {
        const float fx = ol[0] + expR * dl[0], ly = ol[1] + expR * dl[1];
        addHazard(Kind::Void, pose.x + fx * c - ly * sn, pose.y + fx * sn + ly * c, 0.0f, s.t, hypotf(fx, ly));
        out.surface = Surface::Void;
      }
      return out;
    }

    const float p[3] = {ol[0] + dl[0] * s.r, ol[1] + dl[1] * s.r, oz + dl[2] * s.r};  // z vs. the neutral pivot height
    for (int i = 0; i < 3; ++i) out.p[i] = p[i];
    const float horiz = hypotf(p[0], p[1]);
    const float ox = pose.x + p[0] * c - p[1] * sn, oy = pose.y + p[0] * sn + p[1] * c;
    // Walking path counts as seen only when this beam reaches the floor inside the corridor ahead
    // (0.5 m .. pathSeenMaxM, +/- pathHalfWidthM); without a floor estimate, use a forward cone.
    if (floorKnown) {
      if (elev < -5) {
        // Floor point of this beam in the walking-heading frame (the head may be turned away).
        const float k = (floorH_ + oz) / sinf(-elev * DEG), hx = ol[0] + dl[0] * k, hy = ol[1] + dl[1] * k, rel = pose.yaw - pose.heading;
        const float fx = hx * cosf(rel) - hy * sinf(rel), ly = hx * sinf(rel) + hy * cosf(rel);
        if (fx >= 0.5f && fx <= P.pathSeenMaxM && fabsf(ly) <= P.pathHalfWidthM) lastPathSeen_ = s.t;
      }
    } else if (fabsf(atan2f(dl[1], dl[0])) <= 20 * DEG && elev > -60 && elev < 10) {
      lastPathSeen_ = s.t;
    }

    if (P.floorTiltMaxDeg > 0 && floorKnown && poseReady && elev < -20 && horiz > 0.6f && horiz < 2.8f &&
        fabsf(p[2] + floorH_) < 0.12f + 0.10f * horiz && s.t - lastTiltSample_ >= P.tiltSampleS) {
      lastTiltSample_ = s.t;
      float d0[3], o0[3];  // the same return with the uncorrected attitude
      BodyPose::levelFromBody(beam, pose.roll, pose.pitch, d0);
      BodyPose::levelFromBody(ob, pose.roll, pose.pitch, o0);
      if (tiltN_ == TILT) { memmove(tilt_, tilt_ + 1, sizeof(TiltObs) * (TILT - 1)); --tiltN_; }
      tilt_[tiltN_++] = {o0[0] + d0[0] * s.r, o0[1] + d0[1] * s.r, s.dz + o0[2] + d0[2] * s.r, s.t};
      if (s.t - lastTiltFit_ >= P.tiltUpdateS) fitTilt(s.t);
    }

    // Floor: bootstrap, anchor (track) and (only while standing still) relock.
    const bool steep = elev < -P.floorAnchorMinDepDeg;
    if (elev < -10) {
      if (steep) pushCand(floorCand_, floorN_, {p[2], s.t, ox, oy}, s.t, P.floorBootWindowS);
      else { farZ_[farW_] = p[2]; farT_[farW_] = s.t; farW_ = (farW_ + 1) % FAR; if (farN_ < FAR) ++farN_; }
      if (!floorKnown && poseReady) {
        // Lowest 2-D-spread cluster: two parallel walls also spread in 2-D at one height, but the floor
        // is below them, and nothing is below the floor where the user starts.
        float mean;
        if (floorN_ >= 12 && lowestCluster(s.t, mean)) {
          floorH_ = -mean;
          floorSource_ = "scan";
          snprintf(event_, sizeof(event_), "FLOOR,locked,%.3f", floorH_);
        }
      } else if (floorKnown && fabsf(p[2] + floorH_) < P.floorSearchM) {
        if (steep) {
          if (obsN_ == OBS) { memmove(obs_, obs_ + 1, sizeof(Obs) * (OBS - 1)); --obsN_; }
          obs_[obsN_++] = {p[2] + floorH_, p[0], p[1], s.t};
        }
        if (s.t - lastFloorFit_ >= P.floorUpdateS) { lastFloorFit_ = s.t; fitFloor(s.t); }
      } else if (floorKnown && stillFor >= P.floorRelockStillS) {
        float mean, spread;
        // A floor patch spreads in both horizontal directions; a band of wall-foot hits is a line.
        if (cluster(floorCand_, floorN_, s.t, 1.5f, 0.04f, 10, mean, &spread, 12) &&
            spread >= P.floorRelockSpreadM * P.floorRelockSpreadM) {
          const float h = -mean;
          if (fabsf(h - floorH_) > P.floorSearchM && farAgrees(mean, s.t)) {
            snprintf(event_, sizeof(event_), "FLOOR,relocked,%.3f,%.3f", floorH_, h);
            floorH_ = h;
            floorSource_ = "relock";
            obsN_ = 0;
            int w = 0;
            for (int i = 0; i < hazN_; ++i) if (haz_[i].kind != Kind::Drop && haz_[i].kind != Kind::Void) haz_[w++] = haz_[i];
            hazN_ = w;
          }
        }
      }
    }
    if (!isfinite(floorH_)) {
      if (fabsf(p[2]) <= 0.5f && horiz > 0.1f) {
        out.surface = Surface::Obstacle;
        addHazard(Kind::Obstacle, ox, oy, NAN, s.t);
      }
      return out;
    }

    const float H = p[2] + floorH_;
    out.H = H;
    const float tiltSlip = fabsf(s.thetaRateDps) * DEG * P.servoLagUncS;
    const float tol = P.groundTolM + (P.rangeTolSlope + tiltSlip) * s.r;
    // Oblique floor hits: the 2 deg footprint can read the floor up to r*sin(d)*cos(e) high (upper side only).
    const float footprint = elev < 0 ? s.r * sinf(P.fovHalfDeg * DEG) * cosf(elev * DEG) : 0.0f;
    const float headroom = userHeight() + P.headMarginM;

    if (elev > 15 && H > fmaxf(P.ceilingMinM, headroom)) {
      pushCand(ceilCand_, ceilN_, {H, s.t, ox, oy}, s.t, 6.0f);
      if (!isfinite(ceilH_)) {
        float mean, spread;
        if (ceilN_ >= 6 && cluster(ceilCand_, ceilN_, s.t, 6.0f, 0.05f, 6, mean, &spread) && spread >= 0.01f) {
          ceilH_ = mean;
          snprintf(event_, sizeof(event_), "CEILING,locked,%.3f", ceilH_);
        }
      } else if (fabsf(H - ceilH_) < 0.15f) {
        ceilH_ += 0.05f * (H - ceilH_);
      }
    }

    if (H >= -tol && H <= tol + footprint) {
      out.surface = Surface::Ground;
      clearAlongBeam(pose, dl, ol, hypotf(dl[0], dl[1]) * s.r, s.t, s.dz);
      clearFootAt(ox, oy, s.t);
      Ground& g = ground_[groundHead_];
      g = {ox, oy, s.t, horiz};
      groundHead_ = (groundHead_ + 1) % GROUND_RECENT;
      if (groundN_ < GROUND_RECENT) ++groundN_;
    } else if (H < -(P.dropM + (P.rangeTolSlope + tiltSlip) * s.r)) {
      out.surface = Surface::Drop;
      addHazard(Kind::Drop, ox, oy, H, s.t);
    } else if (H < 0) {
      out.surface = Surface::Ground;
    } else if (isfinite(ceilH_) && H > headroom && fabsf(H - ceilH_) <= 0.08f + 0.01f * s.r) {
      out.surface = Surface::Ceiling;
    } else {
      clearAlongBeam(pose, dl, ol, hypotf(dl[0], dl[1]) * s.r, s.t, s.dz);
      const bool wall = H <= headroom && isWall(ox, oy, H, s.t, !still, &out.wallFit);
      out.surface = H > headroom ? Surface::Overhead : (wall ? Surface::Wall : Surface::Obstacle);
      out.hasWallFit = wall;
      if (!wall && out.surface == Surface::Obstacle && H > P.footBandM) out.hasPostFit = postFit(ox, oy, s.t, out.postFit);
      Hist& h = hist_[histHead_];
      h = {ox, oy, H, s.t};
      histHead_ = (histHead_ + 1) % HISTORY;
      if (histN_ < HISTORY) ++histN_;
      if (out.surface != Surface::Overhead) addHazard(out.surface == Surface::Wall ? Kind::Wall : Kind::Obstacle, ox, oy, H, s.t);
    }
    return out;
  }

  Risks assess(float now, const BodyPose::Pose& pose) {
    Risks R;
    // Path checks use the walking heading; the cue azimuth is relative to the head (earphones).
    const float c = cosf(pose.heading), sn = sinf(pose.heading);
    const float speed = fmaxf(pose.speed, P.minSpeedMps);
    const float headroom = userHeight() + P.headMarginM;
    for (int i = 0; i < hazN_; ++i) {
      const StoredHazard& h = haz_[i];
      const float age = now - h.t;
      const float hold = h.kind == Kind::Drop ? P.holdDropS : h.kind == Kind::Void ? P.holdVoidS : P.holdObstacleS;
      if (age > hold || age < -0.05f) continue;
      const float dx = h.x - pose.x, dy = h.y - pose.y;
      const float fx = dx * c + dy * sn, ly = -dx * sn + dy * c;
      const float unc = P.poseUncBaseM + P.poseUncPerM * pose.speed * age;
      if (fabsf(ly) > P.pathHalfWidthM + unc) continue;
      const bool groundKind = h.kind == Kind::Drop || h.kind == Kind::Void;
      if (groundKind && (fx <= 0 || fx > P.dropLookM)) continue;
      if (!groundKind && (fx < -0.1f || (isfinite(h.H) && h.H > headroom))) continue;
      const int need = h.kind == Kind::Void ? P.voidSupport : (h.kind == Kind::Drop || (isfinite(h.H) && h.H < P.footBandM)) ? 2 : 1;
      int sup = 0;
      if (need > 1 && (sup = support(h)) < need) continue;
      if (h.kind == Kind::Void && (localFloorHits(h) * P.voidFloorRatio > sup || !floorSeenAtRange(h))) continue;
      const float ttcS = fmaxf(0.0f, fx) / speed;
      uint8_t level;
      if (groundKind) {
        level = fx <= P.dropUrgentM ? 2 : 1;
      } else {
        level = ttcS <= P.ttcUrgentS ? 2 : ttcS <= P.ttcWarnS ? 1 : 0;
        if (!level) continue;
      }
      bool& has = h.kind == Kind::Drop ? R.hasDrop : h.kind == Kind::Void ? R.hasVoid : R.hasObstacle;
      Hazard& best = h.kind == Kind::Drop ? R.drop : h.kind == Kind::Void ? R.voidHazard : R.obstacle;
      if (!has || fx < best.fx) {
        has = true;
        best.kind = h.kind;
        best.fx = fx;
        best.ly = ly;
        best.H = h.H;
        best.x = h.x;
        best.y = h.y;
        best.level = level;
        best.age = age;
        best.ttcS = ttcS;
        const float headRel = atan2f(ly, fmaxf(fx, 0.05f)) - (pose.yaw - pose.heading);
        best.azimuthDeg = atan2f(sinf(headRel), cosf(headRel)) / DEG;
        best.band = !isfinite(h.H) ? Band::Body : h.H < 0.35f ? Band::Foot : h.H > 1.3f ? Band::Head : Band::Body;
      }
    }
    const float maxHold = fmaxf(P.holdDropS, fmaxf(P.holdVoidS, P.holdObstacleS));
    int w = 0;
    for (int i = 0; i < hazN_; ++i) if (now - haz_[i].t <= maxHold) haz_[w++] = haz_[i];
    hazN_ = w;
    R.coverageAgeS = now - lastPathSeen_;
    R.headCoverageAgeS = now - lastHeadSeen_;
    if (R.hasObstacle || R.hasDrop) {
      const bool left = sideFree(now, pose, c, sn, P.sideOffsetM, headroom), right = sideFree(now, pose, c, sn, -P.sideOffsetM, headroom);
      const float ly = R.hasObstacle ? R.obstacle.ly : R.drop.ly;
      R.freeSide = left && right ? (ly > 0 ? -1 : 1) : left ? 1 : right ? -1 : 0;
    }
    R.degraded = floorHealth_ < P.healthMin;
    R.floorHealth = floorHealth_;
    return R;
  }

 private:
  static constexpr int HISTORY = 500, MAX_HAZARDS = 600, GROUND_RECENT = 300, CAND = 256, OBS = 256;
  struct Obs { float e, x, y, t; };
  struct Cand { float z, t, x, y; };
  struct Hist { float x, y, H, t; };
  struct Ground { float x, y, t, hd; };
  struct StoredHazard { Kind kind; float x, y, H, t, hd; };

  static float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }

  // Time-ordered candidate list, oldest dropped first (by age or when full).
  static void pushCand(Cand* list, int& n, const Cand& c, float now, float keepS) {
    int start = 0;
    while (start < n && now - list[start].t > keepS) ++start;
    if (n - start >= CAND) start = n - CAND + 1;
    if (start) { memmove(list, list + start, sizeof(Cand) * (n - start)); n -= start; }
    list[n++] = c;
  }

  // Largest group of candidates (within the last windowS) whose z agree within tol.
  static bool cluster(const Cand* list, int n, float now, float windowS, float tol, int minCount, float& mean,
                      float* minorSpread, int minTotal = 0) {
    int first = 0;
    while (first < n && now - list[first].t > windowS) ++first;
    if (n - first < minTotal) return false;
    int bestCount = 0, bestI = -1;
    for (int i = first; i < n; ++i) {
      int count = 0;
      for (int j = first; j < n; ++j) count += fabsf(list[j].z - list[i].z) <= tol;
      if (count >= minCount && count > bestCount) { bestCount = count; bestI = i; }
    }
    if (bestI < 0) return false;
    float sz = 0, sx = 0, sy = 0;
    for (int j = first; j < n; ++j) if (fabsf(list[j].z - list[bestI].z) <= tol) { sz += list[j].z; sx += list[j].x; sy += list[j].y; }
    mean = sz / bestCount;
    if (minorSpread) {
      const float mx = sx / bestCount, my = sy / bestCount;
      float xx = 0, yy = 0, xy = 0;
      for (int j = first; j < n; ++j) {
        if (fabsf(list[j].z - list[bestI].z) > tol) continue;
        const float ax = list[j].x - mx, ay = list[j].y - my;
        xx += ax * ax; yy += ay * ay; xy += ax * ay;
      }
      xx /= bestCount; yy /= bestCount; xy /= bestCount;
      const float tr = xx + yy, det = xx * yy - xy * xy;
      *minorSpread = tr / 2 - sqrtf(fmaxf(0.0f, tr * tr / 4 - det));
    }
    return true;
  }

  // A corridor shifted by `off` beside the walking path: no hazards in it and recent floor returns seen.
  bool sideFree(float now, const BodyPose::Pose& pose, float c, float sn, float off, float headroom) const {
    for (int i = 0; i < hazN_; ++i) {
      const StoredHazard& h = haz_[i];
      if (now - h.t > P.holdObstacleS || h.kind == Kind::Void) continue;
      if (isfinite(h.H) && h.H > headroom) continue;
      const float dx = h.x - pose.x, dy = h.y - pose.y, fx = dx * c + dy * sn, ly = -dx * sn + dy * c;
      if (fx >= -0.1f && fx <= P.sideLookM + 0.5f && fabsf(ly - off) <= P.pathHalfWidthM) return false;
    }
    int seen = 0;
    for (int i = 0; i < groundN_; ++i) {
      const Ground& g = ground_[i];
      if (now - g.t > P.sideSeenS) continue;
      const float dx = g.x - pose.x, dy = g.y - pose.y, fx = dx * c + dy * sn, ly = -dx * sn + dy * c;
      if (fx >= 0.4f && fx <= P.sideLookM && fabsf(ly - off) <= P.pathHalfWidthM && ++seen >= P.sideMinFloorHits) return true;
    }
    return false;
  }

  // Moderately steep beams of the last floorRelockAgreeS that land at the relock height (see Params).
  bool farAgrees(float z, float now) const {
    int n = 0, agree = 0;
    for (int i = 0; i < farN_; ++i) {
      if (now - farT_[i] > P.floorRelockAgreeS) continue;
      ++n;
      if (fabsf(farZ_[i] - z) <= P.floorRelockAgreeM) ++agree;
    }
    return agree >= P.floorRelockAgreeMin && agree >= P.floorRelockAgreeShare * n;
  }

  bool lowestCluster(float now, float& mean) const {
    int first = 0;
    while (first < floorN_ && now - floorCand_[first].t > P.floorBootWindowS) ++first;
    float bestZ = INFINITY;
    bool found = false;
    for (int i = first; i < floorN_; ++i) {
      const float z0 = floorCand_[i].z;
      if (z0 >= bestZ || -z0 < P.floorMinM || -z0 > P.floorMaxM) continue;
      int n = 0;
      float sz = 0, sx = 0, sy = 0;
      for (int j = first; j < floorN_; ++j) {
        if (fabsf(floorCand_[j].z - z0) > 0.04f) continue;
        ++n; sz += floorCand_[j].z; sx += floorCand_[j].x; sy += floorCand_[j].y;
      }
      if (n < 8) continue;
      const float mx = sx / n, my = sy / n;
      float xx = 0, yy = 0, xy = 0;
      for (int j = first; j < floorN_; ++j) {
        if (fabsf(floorCand_[j].z - z0) > 0.04f) continue;
        const float ax = floorCand_[j].x - mx, ay = floorCand_[j].y - my;
        xx += ax * ax; yy += ay * ay; xy += ax * ay;
      }
      xx /= n; yy /= n; xy /= n;
      const float tr = xx + yy, det = xx * yy - xy * xy;
      if (tr / 2 - sqrtf(fmaxf(0.0f, tr * tr / 4 - det)) < P.floorBootSpreadM * P.floorBootSpreadM) continue;
      if (sz / n < bestZ) { bestZ = sz / n; found = true; }
    }
    if (found) mean = bestZ;
    return found;
  }

  // Height anchor: densest residual mode, inliers within 5 cm, median step limited to floorStepM.
  void fitFloor(float now) {
    int first = 0;
    while (first < obsN_ && now - obs_[first].t > P.floorWindowS) ++first;
    if (first) { memmove(obs_, obs_ + first, sizeof(Obs) * (obsN_ - first)); obsN_ -= first; }
    const int n = obsN_;
    if (n < P.floorMinPoints) return;
    int best = 0;
    float mode = 0;
    for (int i = 0; i < n; ++i) {
      int k = 0;
      for (int j = 0; j < n; ++j) k += fabsf(obs_[j].e - obs_[i].e) <= 0.02f;
      if (k > best) { best = k; mode = obs_[i].e; }
    }
    static float inl[OBS];
    int m = 0;
    float sx = 0, sy = 0;
    for (int i = 0; i < n; ++i) if (fabsf(obs_[i].e - mode) <= 0.05f) { inl[m++] = obs_[i].e; sx += obs_[i].x; sy += obs_[i].y; }
    if (m < P.floorMinPoints || m < P.floorInlierShare * n) return;
    const float mx = sx / m, my = sy / m;
    float xx = 0, yy = 0, xy = 0;
    for (int i = 0; i < n; ++i) {
      if (fabsf(obs_[i].e - mode) > 0.05f) continue;
      const float ax = obs_[i].x - mx, ay = obs_[i].y - my;
      xx += ax * ax; yy += ay * ay; xy += ax * ay;
    }
    xx /= m; yy /= m; xy /= m;
    const float tr = xx + yy, det = xx * yy - xy * xy;
    if (tr / 2 - sqrtf(fmaxf(0.0f, tr * tr / 4 - det)) < P.floorFitSpreadM * P.floorFitSpreadM) return;
    std::sort(inl, inl + m);
    const float step = clampf(P.floorGain * inl[m / 2], -P.floorStepM, P.floorStepM);
    floorH_ -= step;
    for (int i = 0; i < n; ++i) obs_[i].e -= step;
  }

  struct TiltObs { float x, y, z, t; };
  struct Plane { float a, b, c; };  // z = c + a x + b y

  // Least-squares plane through the selected points: three indices, or all inliers of `from`.
  bool solvePlane(const int* idx, const Plane* from, Plane& out) const {
    const int n = idx ? 3 : tiltN_;
    int m = 0;
    float mx = 0, my = 0, mz = 0;
    for (int i = 0; i < n; ++i) {
      const TiltObs& o = tilt_[idx ? idx[i] : i];
      if (!idx && !onPlane(*from, o)) continue;
      ++m; mx += o.x; my += o.y; mz += o.z;
    }
    if (m < 3) return false;
    mx /= m; my /= m; mz /= m;
    float xx = 0, yy = 0, xy = 0, xz = 0, yz = 0;
    for (int i = 0; i < n; ++i) {
      const TiltObs& o = tilt_[idx ? idx[i] : i];
      if (!idx && !onPlane(*from, o)) continue;
      const float x = o.x - mx, y = o.y - my, z = o.z - mz;
      xx += x * x; yy += y * y; xy += x * y; xz += x * z; yz += y * z;
    }
    const float det = xx * yy - xy * xy;
    if (det < 1e-4f) return false;
    out.a = (xz * yy - yz * xy) / det;
    out.b = (yz * xx - xz * xy) / det;
    out.c = mz - out.a * mx - out.b * my;
    return true;
  }

  bool onPlane(const Plane& f, const TiltObs& o) const { return fabsf(o.z - f.c - f.a * o.x - f.b * o.y) <= P.tiltInlierM; }

  // One rate-limited step of a correction angle toward cancelling `slope` (beyond the dead band).
  float tiltStep(float from, float slope, float step) const {
    const float e = -atanf(slope), lim = P.floorTiltMaxDeg * DEG;
    const float target = copysignf(fmaxf(0.0f, fabsf(e) - P.tiltDeadDeg * DEG), e);
    return clampf(from + clampf(P.tiltGain * (target - from), -step, step), -lim, lim);
  }

  // Attitude correction from the floor plane in the uncorrected level frame (see Params::tiltWindowS).
  void fitTilt(float now) {
    const float dt = fminf(1.0f, now - lastTiltFit_);
    lastTiltFit_ = now;
    int first = 0;
    while (first < tiltN_ && now - tilt_[first].t > P.tiltWindowS) ++first;
    if (first) { memmove(tilt_, tilt_ + first, sizeof(TiltObs) * (tiltN_ - first)); tiltN_ -= first; }
    const int n = tiltN_;
    if (n < P.tiltMinPoints) return;
    const float maxSlope = tanf(P.floorTiltMaxDeg * DEG);
    Plane best{};
    int count = 0;
    for (int k = 0; k < 48; ++k) {
      int idx[3];
      for (int& i : idx) { tiltSeed_ = tiltSeed_ * 1664525u + 1013904223u; i = int((tiltSeed_ >> 16) % uint32_t(n)); }
      Plane f;
      if (!solvePlane(idx, nullptr, f) || fabsf(f.a) > maxSlope || fabsf(f.b) > maxSlope) continue;
      int m = 0;
      for (int i = 0; i < n; ++i) m += onPlane(f, tilt_[i]);
      if (m > count) { count = m; best = f; }
    }
    if (count < P.tiltMinPoints || count < P.tiltInlierShare * n) return;
    int nearN = 0, farN = 0;
    for (int i = 0; i < n; ++i) {
      if (!onPlane(best, tilt_[i])) continue;
      const float d = hypotf(tilt_[i].x, tilt_[i].y);
      nearN += d < P.tiltNearM;
      farN += d > P.tiltFarM;
    }
    Plane fit;
    if (nearN < P.tiltMinEach || farN < P.tiltMinEach || !solvePlane(nullptr, &best, fit)) return;
    if (tiltFirst_ < -1e8f) tiltFirst_ = now;
    const float step = (now - tiltFirst_ < P.tiltFastS ? P.tiltFastDps : P.tiltSlowDps) * DEG * dt;
    const float dp = tiltStep(pitchCorr_, fit.a, step) - pitchCorr_, dr = tiltStep(rollCorr_, fit.b, step) - rollCorr_;
    pitchCorr_ += dp;
    rollCorr_ += dr;
    for (int i = 0; i < obsN_; ++i) obs_[i].e += dp * obs_[i].x + dr * obs_[i].y;
    if (!event_[0] && fmaxf(fabsf(pitchCorr_ - reportedPitch_), fabsf(rollCorr_ - reportedRoll_)) >= DEG) {
      reportedPitch_ = pitchCorr_;
      reportedRoll_ = rollCorr_;
      snprintf(event_, sizeof(event_), "FLOOR,tilt,%.1f,%.1f,%.3f", pitchCorr_ / DEG, rollCorr_ / DEG, floorH_);
    }
  }

  bool isWall(float ox, float oy, float H, float t, bool moving, WallFit* fit = nullptr) const {
    const float age = moving ? P.historyAgeMovingS : P.historyAgeStillS;
    const float r2 = P.wallFitRadiusM * P.wallFitRadiusM;
    int n = 1;
    float sx = ox, sy = oy;
    for (int k = 0; k < histN_; ++k) {
      const Hist& h = hist_[k];
      if (t - h.t > age || (h.x - ox) * (h.x - ox) + (h.y - oy) * (h.y - oy) > r2) continue;
      ++n; sx += h.x; sy += h.y;
    }
    if (n < P.wallMinPoints) return false;
    const float mx = sx / n, my = sy / n;
    float xx = (ox - mx) * (ox - mx), yy = (oy - my) * (oy - my), xy = (ox - mx) * (oy - my);
    for (int k = 0; k < histN_; ++k) {
      const Hist& h = hist_[k];
      if (t - h.t > age || (h.x - ox) * (h.x - ox) + (h.y - oy) * (h.y - oy) > r2) continue;
      xx += (h.x - mx) * (h.x - mx); yy += (h.y - my) * (h.y - my); xy += (h.x - mx) * (h.y - my);
    }
    xx /= n; yy /= n; xy /= n;
    const float angle = 0.5f * atan2f(2 * xy, xx - yy), ux = cosf(angle), uy = sinf(angle);
    float lo = INFINITY, hi = -INFINITY, perp2 = 0, hLo = H, hHi = H;
    auto visit = [&](float x, float y, float hh) {
      const float a = (x - mx) * ux + (y - my) * uy, b = -(x - mx) * uy + (y - my) * ux;
      lo = fminf(lo, a); hi = fmaxf(hi, a); perp2 += b * b;
      hLo = fminf(hLo, hh); hHi = fmaxf(hHi, hh);
    };
    visit(ox, oy, H);
    for (int k = 0; k < histN_; ++k) {
      const Hist& h = hist_[k];
      if (t - h.t > age || (h.x - ox) * (h.x - ox) + (h.y - oy) * (h.y - oy) > r2) continue;
      visit(h.x, h.y, h.H);
    }
    const float rms = sqrtf(perp2 / n);
    const float own = fabsf(-(ox - mx) * uy + (oy - my) * ux);
    const bool ok = hi - lo >= P.wallMinLengthM && rms <= P.wallMaxRmsM && hHi - hLo >= P.wallMinHeightM && own <= 2 * rms + 0.03f;
    if (ok && fit) *fit = {ux, uy, mx, my, lo, hi};
    return ok;
  }

  // Narrow vertical object (post, pole, trunk): tight horizontal cluster with height, isolated.
  bool postFit(float ox, float oy, float t, PostFit& out) const {
    int n = 0, ring = 0;
    float sx = 0, sy = 0, hLo = INFINITY, hHi = -INFINITY;
    for (int k = 0; k < histN_; ++k) {
      const Hist& h = hist_[k];
      if (t - h.t > P.postWindowS) continue;
      const float d2 = (h.x - ox) * (h.x - ox) + (h.y - oy) * (h.y - oy);
      if (d2 <= P.postRadiusM * P.postRadiusM) { ++n; sx += h.x; sy += h.y; hLo = fminf(hLo, h.H); hHi = fmaxf(hHi, h.H); }
      else if (d2 <= P.postClearM * P.postClearM) ++ring;
    }
    if (n < P.postMinPoints || hHi - hLo < P.postMinHeightM || ring > 0.3f * n) return false;
    const float cx = sx / n, cy = sy / n;
    float v = 0;
    for (int k = 0; k < histN_; ++k) {
      const Hist& h = hist_[k];
      if (t - h.t <= P.postWindowS && (h.x - ox) * (h.x - ox) + (h.y - oy) * (h.y - oy) <= P.postRadiusM * P.postRadiusM)
        v += (h.x - cx) * (h.x - cx) + (h.y - cy) * (h.y - cy);
    }
    if (sqrtf(v / n) > P.postMaxSpreadM) return false;
    out = {cx, cy, n};
    return true;
  }

 public:
  // Apply a pose correction (rotation dyaw about (cx, cy), then translation) to the recent scene memory.
  void transform(float cx, float cy, float dyaw, float dx, float dy) {
    const float c = cosf(dyaw), s = sinf(dyaw);
    auto move = [&](float& x, float& y) {
      const float rx = x - cx, ry = y - cy;
      x = cx + rx * c - ry * s + dx;
      y = cy + rx * s + ry * c + dy;
    };
    for (int k = 0; k < histN_; ++k) move(hist_[k].x, hist_[k].y);
    for (int k = 0; k < hazN_; ++k) move(haz_[k].x, haz_[k].y);
    for (int k = 0; k < groundN_; ++k) move(ground_[k].x, ground_[k].y);
    for (int k = 0; k < floorN_; ++k) move(floorCand_[k].x, floorCand_[k].y);
    for (int k = 0; k < ceilN_; ++k) move(ceilCand_[k].x, ceilCand_[k].y);
  }

 private:

  void addHazard(Kind kind, float x, float y, float H, float t, float hd = NAN) {
    if (hazN_ >= MAX_HAZARDS) {
      memmove(haz_, haz_ + 1, sizeof(StoredHazard) * (MAX_HAZARDS - 1));
      hazN_ = MAX_HAZARDS - 1;
    }
    haz_[hazN_++] = {kind, x, y, H, t, hd};
  }

  // A newer floor return at the same spot outranks an older foot-band return there.
  void clearFootAt(float ox, float oy, float t) {
    const float r2 = P.floorClearRadiusM * P.floorClearRadiusM;
    int w = 0;
    for (int i = 0; i < hazN_; ++i) {
      const StoredHazard& h = haz_[i];
      const bool drop = h.kind == Kind::Obstacle && h.t < t && h.H < P.footBandM &&
                        (h.x - ox) * (h.x - ox) + (h.y - oy) * (h.y - oy) <= r2;
      if (!drop) haz_[w++] = h;
    }
    hazN_ = w;
  }

  // A newer beam that passes a stored point means the object has moved away.
  // ol: beam origin vs. the pivot (level frame); distances and beam heights are taken from that origin.
  void clearAlongBeam(const BodyPose::Pose& pose, const float dl[3], const float ol[3], float reachH, float t, float dz) {
    const float az = atan2f(dl[1], dl[0]) + pose.yaw, tanE = dl[2] / hypotf(dl[0], dl[1]);
    const float cy = cosf(pose.yaw), sy = sinf(pose.yaw);
    const float bx = pose.x + ol[0] * cy - ol[1] * sy, by = pose.y + ol[0] * sy + ol[1] * cy;
    int w = 0;
    for (int i = 0; i < hazN_; ++i) {
      const StoredHazard& h = haz_[i];
      bool keep = true;
      if (h.kind == Kind::Obstacle && h.t < t) {
        const float dx = h.x - bx, dy = h.y - by, d = hypotf(dx, dy);
        if (d < reachH - 0.2f && d >= 0.2f) {
          float da = atan2f(dy, dx) - az;
          da = atan2f(sinf(da), cosf(da));
          if (fabsf(da) <= 1.5f * DEG + 0.03f / d) {
            const float beamH = floorH_ + dz + ol[2] + d * tanE;
            keep = fabsf(beamH - h.H) > P.clearHeightTolM;  // NaN height: cleared, as in the JS reference
          }
        }
      }
      if (keep) haz_[w++] = h;
    }
    hazN_ = w;
  }

  static bool sameGroup(Kind a, Kind b) {
    const bool ga = a == Kind::Drop || a == Kind::Void, gb = b == Kind::Drop || b == Kind::Void;
    return a == b || (!ga && !gb);
  }

  int support(const StoredHazard& h) const {
    int n = 0;
    const float r2 = P.supportRadiusM * P.supportRadiusM;
    for (int i = 0; i < hazN_; ++i) {
      const StoredHazard& o = haz_[i];
      if (!sameGroup(o.kind, h.kind)) continue;
      if (fabsf(o.t - h.t) <= P.supportWindowS && (o.x - h.x) * (o.x - h.x) + (o.y - h.y) * (o.y - h.y) <= r2) ++n;
    }
    return n;
  }

  int localFloorHits(const StoredHazard& h) const {
    int n = 0;
    const float r2 = P.supportRadiusM * P.supportRadiusM;
    for (int i = 0; i < groundN_; ++i) {
      const Ground& g = ground_[i];
      if (fabsf(g.t - h.t) <= P.supportWindowS && (g.x - h.x) * (g.x - h.x) + (g.y - h.y) * (g.y - h.y) <= r2) ++n;
    }
    return n;
  }

  bool floorSeenAtRange(const StoredHazard& h) const {
    int n = 0;
    for (int i = 0; i < groundN_; ++i) {
      const Ground& g = ground_[i];
      if (fabsf(g.t - h.t) <= 2.0f && fabsf(g.hd - h.hd) <= 0.3f && ++n >= 3) return true;
    }
    return false;
  }

  float lastHeadSeen_ = -1e9f;
  float floorH_ = NAN, ceilH_ = NAN, lastPathSeen_ = -1e9f, floorHealth_ = 1.0f;
  const char* floorSource_ = "none";
  char event_[48] = "";
  Cand floorCand_[CAND], ceilCand_[CAND];
  int floorN_ = 0, ceilN_ = 0;
  static constexpr int TILT = 200;
  TiltObs tilt_[TILT];
  int tiltN_ = 0;
  uint32_t tiltSeed_ = 1;
  float pitchCorr_ = 0, rollCorr_ = 0, reportedPitch_ = 0, reportedRoll_ = 0;
  float lastTiltFit_ = -1e9f, lastTiltSample_ = -1e9f, tiltFirst_ = -1e9f;
  static constexpr int FAR = 96;
  float farZ_[FAR] = {}, farT_[FAR] = {};
  int farN_ = 0, farW_ = 0;
  Hist hist_[HISTORY];
  int histN_ = 0, histHead_ = 0;
  StoredHazard haz_[MAX_HAZARDS];
  int hazN_ = 0;
  Ground ground_[GROUND_RECENT];
  Obs obs_[OBS];
  int obsN_ = 0;
  float lastFloorFit_ = -1e9f;
  int groundN_ = 0, groundHead_ = 0;
};
}  // namespace SceneV3

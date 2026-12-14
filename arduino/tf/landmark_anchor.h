#pragma once

// Landmark anchoring against heading and position drift (head-worn v3 pipeline). Same rules as
// createAnchor() in scripts/pipeline_v3.js.
//  - Wall lines and narrow vertical posts from scene_v3.h become landmarks (odometry frame).
//  - A landmark is refined while new and frozen once the user has walked anchorMatureM away; a frozen
//    landmark seen again corrects the pose with small, rate-limited steps (walls: heading + the position
//    across the wall; posts: position).
//  - Manhattan anchor: indoors most walls are parallel or perpendicular. After a reference direction is
//    learned from the first long wall fits, every long wall within manhattanTolDeg of a multiple of 90 deg
//    corrects the heading, even on a never-seen corridor. Disabled while > manhattanMaxOff of the recent
//    fits are off-grid (irregular spaces).
//  - No landmarks (open space): nothing is corrected and the uncertainty grows with the distance walked.
// Simulation (49 m two-lap loop, 12 seeds): final heading error 5.9 -> 1.6 deg with walls; posts and open
// space unchanged; position error ~2 m in all cases (step length, along the walking direction).

#include <math.h>
#include <stdint.h>
#include "body_pose.h"
#include "scene_v3.h"

namespace Anchor {
using BodyPose::DEG;

struct Params {
  bool enabled = true;
  float matureM = 2.0f, gainYaw = 0.15f, gainPos = 0.15f, periodS = 0.2f;
  float angleGateDeg = 8.0f, distGateM = 0.3f, maxYawStepDeg = 1.0f, maxPosStepM = 0.05f;
  float uncBaseM = 0.05f, uncPerM = 0.05f, uncMaxM = 3.0f, uncYawPerMDeg = 0.3f;
  bool manhattan = true;
  float manhattanTolDeg = 15.0f, manhattanGain = 0.1f, manhattanMaxOff = 0.4f;
  int manhattanInitFits = 30;
};

struct Line { float ux, uy, cx, cy, lo, hi, d0, lastT; int n; };
struct Post { float x, y, d0, lastT, t0; int n; };
struct Correction { bool valid = false; float dyaw = 0, dx = 0, dy = 0; char kind = '-'; };  // 'w' wall, 'g' grid, 'p' post

inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
inline float wrapHalf(float a) {
  a = atan2f(sinf(a), cosf(a));
  return a > 1.5707963f ? a - 3.1415927f : (a <= -1.5707963f ? a + 3.1415927f : a);
}

class Anchor {
 public:
  Params P;
  static constexpr int MAX_LINES = 40, MAX_POSTS = 16;

  void reset() { *this = Anchor(); }

  Correction update(float t, const BodyPose::Pose& st, const SceneV3::Observation& obs) {
    Correction none;
    if (!P.enabled) return none;
    const float since = st.dist - distAtCorr_;
    const float gate = P.distGateM + fminf(0.8f, P.uncPerM * since);
    const float angGate = (P.angleGateDeg + P.uncYawPerMDeg * since) * DEG;
    if (obs.hasPostFit) return updatePost(t, st, obs.postFit, gate);
    if (!obs.hasWallFit) return none;
    const SceneV3::WallFit& f = obs.wallFit;
    float ux = f.ux, uy = f.uy;
    if (ux < 0 || (ux == 0 && uy < 0)) { ux = -ux; uy = -uy; }

    // Manhattan heading anchor.
    float gridCorr = 0;
    const float wallAng = atan2f(uy, ux);
    if (P.manhattan && f.hi - f.lo >= 1.0f) {
      if (!gridSet_) {
        gridSum_[0] += cosf(4 * wallAng);
        gridSum_[1] += sinf(4 * wallAng);
        if (++gridN_ >= P.manhattanInitFits) { gridAngle_ = atan2f(gridSum_[1], gridSum_[0]) / 4; gridSet_ = true; }
      } else {
        const float a = wallAng - gridAngle_;
        const float off = atan2f(sinf(4 * a), cosf(4 * a)) / 4;
        const bool onGrid = fabsf(off) <= P.manhattanTolDeg * DEG;
        gridRecent_[gridHead_] = onGrid;
        gridHead_ = (gridHead_ + 1) % 50;
        if (gridCount_ < 50) ++gridCount_;
        int offCount = 0;
        for (int i = 0; i < gridCount_; ++i) offCount += !gridRecent_[i];
        if (onGrid) gridRes_ += (off - gridRes_) * 0.2f;
        if (onGrid && offCount < P.manhattanMaxOff * gridCount_ && t - lastGridT_ >= P.periodS) {
          lastGridT_ = t;
          gridCorr = -clampf(P.manhattanGain * gridRes_, -P.maxYawStepDeg * DEG, P.maxYawStepDeg * DEG);
          gridRes_ += gridCorr;
        }
      }
    }

    // Match against wall landmarks.
    int best = -1;
    float bScore = INFINITY, bDa = 0, bDp = 0;
    for (int i = 0; i < nLines_; ++i) {
      const Line& L = lines_[i];
      const float da = wrapHalf(wallAng - atan2f(L.uy, L.ux));
      if (fabsf(da) > angGate) continue;
      const float nx = -L.uy, ny = L.ux, dp = (f.mx - L.cx) * nx + (f.my - L.cy) * ny;
      const float along = (f.mx - L.cx) * L.ux + (f.my - L.cy) * L.uy;
      if (fabsf(dp) > gate || along < L.lo - 1.5f || along > L.hi + 1.5f) continue;
      const float score = fabsf(dp) / gate + fabsf(da) / angGate;
      if (score < bScore) { bScore = score; best = i; bDa = da; bDp = dp; }
    }
    if (best < 0) {
      addLine({ux, uy, f.mx, f.my, f.lo, f.hi, st.dist, t, 1});
      return grid(t, gridCorr);
    }
    Line& L = lines_[best];
    L.lastT = t;
    const float along = (f.mx - L.cx) * L.ux + (f.my - L.cy) * L.uy;
    if (st.dist - L.d0 < P.matureM) {  // still new: refine the line, extend it
      const float w = 1.0f / (L.n + 1), a = atan2f(L.uy, L.ux) + w * bDa;
      L.ux = cosf(a); L.uy = sinf(a);
      L.cx += w * bDp * -L.uy; L.cy += w * bDp * L.ux;
      L.lo = fminf(L.lo, along + f.lo); L.hi = fmaxf(L.hi, along + f.hi);
      if (L.n < 50) ++L.n;
      return grid(t, gridCorr);
    }
    L.lo = fminf(L.lo, along + f.lo); L.hi = fmaxf(L.hi, along + f.hi);
    if (t - lastCorrT_ < P.periodS) return grid(t, gridCorr);
    const float maxYaw = P.maxYawStepDeg * DEG;
    Correction c;
    c.valid = true;
    c.kind = 'w';
    c.dyaw = gridCorr != 0 ? gridCorr : -clampf(P.gainYaw * bDa, -maxYaw, maxYaw);
    const float dpos = -clampf(P.gainPos * bDp, -P.maxPosStepM, P.maxPosStepM);
    c.dx = dpos * -L.uy;
    c.dy = dpos * L.ux;
    return applied(t, st, c);
  }

  float uncertainty(const BodyPose::Pose& st) const { return fminf(P.uncMaxM, P.uncBaseM + P.uncPerM * (st.dist - distAtCorr_)); }
  char lastKind(float t) const { return t - lastAnyT_ < 3.0f ? lastKind_ : '-'; }
  int lineCount() const { return nLines_; }
  int postCount() const { return nPosts_; }
  const Line& line(int i) const { return lines_[i]; }
  const Post& post(int i) const { return posts_[i]; }
  bool mature(const Line& L, float dist) const { return dist - L.d0 >= P.matureM; }

 private:
  Correction updatePost(float t, const BodyPose::Pose& st, const SceneV3::PostFit& f, float gate) {
    Correction none;
    int best = -1;
    float bd = INFINITY;
    for (int i = 0; i < nPosts_; ++i) {
      const float d = hypotf(f.x - posts_[i].x, f.y - posts_[i].y);
      if (d < bd) { bd = d; best = i; }
    }
    if (best < 0 || bd > gate) { addPost({f.x, f.y, st.dist, t, t, 1}); return none; }
    Post& L = posts_[best];
    L.lastT = t;
    if (st.dist - L.d0 < P.matureM || t - L.t0 < 2.0f) {  // still new: refine (static objects only)
      L.x += (f.x - L.x) / (L.n + 1);
      L.y += (f.y - L.y) / (L.n + 1);
      if (L.n < 50) ++L.n;
      return none;
    }
    if (t - lastCorrT_ < P.periodS) return none;
    const float ex = f.x - L.x, ey = f.y - L.y, e = hypotf(ex, ey);
    const float k = fminf(1.0f, P.maxPosStepM / fmaxf(1e-6f, P.gainPos * e)) * P.gainPos;
    Correction c;
    c.valid = true;
    c.kind = 'p';
    c.dx = -k * ex;
    c.dy = -k * ey;
    return applied(t, st, c);
  }

  Correction grid(float t, float gridCorr) {
    Correction c;
    if (gridCorr == 0) return c;
    c.valid = true;
    c.kind = 'g';
    c.dyaw = gridCorr;
    lastKind_ = 'g';
    lastAnyT_ = t;
    return c;
  }

  Correction applied(float t, const BodyPose::Pose& st, const Correction& c) {
    lastCorrT_ = lastAnyT_ = t;
    lastKind_ = c.kind;
    distAtCorr_ = fminf(st.dist, distAtCorr_ + 0.25f * (st.dist - distAtCorr_));
    return c;
  }

  void addLine(const Line& L) {
    if (nLines_ == MAX_LINES) {  // replace the least recently seen
      int v = 0;
      for (int i = 1; i < nLines_; ++i) if (lines_[i].lastT < lines_[v].lastT) v = i;
      lines_[v] = L;
      return;
    }
    lines_[nLines_++] = L;
  }
  void addPost(const Post& p) {
    if (nPosts_ == MAX_POSTS) {
      int v = 0;
      for (int i = 1; i < nPosts_; ++i) if (posts_[i].lastT < posts_[v].lastT) v = i;
      posts_[v] = p;
      return;
    }
    posts_[nPosts_++] = p;
  }

  Line lines_[MAX_LINES];
  Post posts_[MAX_POSTS];
  int nLines_ = 0, nPosts_ = 0;
  float distAtCorr_ = 0, lastCorrT_ = -1e9f, lastAnyT_ = -1e9f;
  char lastKind_ = '-';
  bool gridSet_ = false;
  float gridAngle_ = 0, gridSum_[2] = {0, 0}, gridRes_ = 0, lastGridT_ = -1e9f;
  int gridN_ = 0;
  bool gridRecent_[50] = {};
  int gridHead_ = 0, gridCount_ = 0;
};
}  // namespace Anchor

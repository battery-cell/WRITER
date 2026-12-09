#pragma once

#include <math.h>
#include "config.h"

struct Vec2 {
  float x;
  float y;
};

struct Joints {
  float j1;  // Shoulder world angle (deg)
  float j2;  // Elbow angle relative to upper arm (deg); 0 deg = 180 deg full extension
};

namespace Kinematics {

struct Geometry {
  float link1Mm  = Config::LINK1_MM;
  float link2Mm  = Config::LINK2_MM;
  float j1MinDeg = Config::J1_MIN_DEG;
  float j1MaxDeg = Config::J1_MAX_DEG;
  float j2MinDeg = Config::J2_MIN_DEG;
  float j2MaxDeg = Config::J2_MAX_DEG;
};

inline Geometry& geometry() {
  static Geometry g;
  return g;
}

constexpr float kPi = 3.14159265358979323846f;

inline float degToRad(float deg) { return deg * (kPi / 180.0f); }
inline float radToDeg(float rad) { return rad * (180.0f / kPi); }

// Wrap angle into (-180, 180]
inline float wrapDeg(float deg) {
  deg = fmodf(deg, 360.0f);
  if (deg <= -180.0f) deg += 360.0f;
  if (deg > 180.0f) deg -= 360.0f;
  return deg;
}

inline bool jointsInLimits(const Joints& j) {
  const Geometry& g = geometry();
  return j.j1 >= g.j1MinDeg - 1e-3f &&
         j.j1 <= g.j1MaxDeg + 1e-3f &&
         j.j2 >= g.j2MinDeg - 1e-3f &&
         j.j2 <= g.j2MaxDeg + 1e-3f;
}

inline Vec2 forward(const Joints& j) {
  const Geometry& g   = geometry();
  const float     a1  = degToRad(j.j1);
  const float     a12 = degToRad(j.j1 + j.j2);
  return {
    g.link1Mm * cosf(a1) + g.link2Mm * cosf(a12),
    g.link1Mm * sinf(a1) + g.link2Mm * sinf(a12)
  };
}

// Solve inverse kinematics supporting both elbow-right (j2 <= 0) and elbow-left (j2 >= 0)
// branches, including smooth traversal through full 180 deg extension (j2 = 0).
// When both branches are within joint limits, chooses the branch closest to `hint`.
inline bool inverse(const Vec2& target, const Joints& hint, Joints& out) {
  const Geometry& g = geometry();
  const float l1 = g.link1Mm;
  const float l2 = g.link2Mm;
  const float r2 = target.x * target.x + target.y * target.y;

  // Avoid shoulder singularity at origin
  if (r2 < 1e-4f) return false;

  float c2 = (r2 - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
  if (c2 < -1.0001f || c2 > 1.0001f) return false;
  if (c2 < -1.0f) c2 = -1.0f;
  if (c2 >  1.0f) c2 =  1.0f;

  const float absB = acosf(c2);
  const float phi  = atan2f(target.y, target.x);

  const float signs[2] = {Config::DEFAULT_ELBOW_SIGN, -Config::DEFAULT_ELBOW_SIGN};
  bool   found = false;
  float  bestCost = 1e9f;
  Joints bestSol{};

  for (int i = 0; i < 2; ++i) {
    const float b = signs[i] * absB;
    const float a = phi - atan2f(l2 * sinf(b), l1 + l2 * cosf(b));
    Joints sol{wrapDeg(radToDeg(a)), wrapDeg(radToDeg(b))};
    if (!jointsInLimits(sol)) continue;

    // Slight tie-breaker favoring DEFAULT_ELBOW_SIGN when distances are equal
    const float cost = fabsf(sol.j1 - hint.j1) + fabsf(sol.j2 - hint.j2) +
                       (i == 0 ? 0.0f : 1e-3f);
    if (!found || cost < bestCost) {
      found = true;
      bestCost = cost;
      bestSol = sol;
    }
  }

  if (!found) return false;
  out = bestSol;
  return true;
}

inline bool inverse(const Vec2& target, Joints& out) {
  const Joints defaultHint{Config::DEFAULT_ZERO_J1_DEG,
                           Config::DEFAULT_ELBOW_SIGN * 45.0f};
  return inverse(target, defaultHint, out);
}

// Verify a Cartesian line segment stays within joint limits without an elbow-flip discontinuity.
inline bool isSegmentReachable(const Vec2& a, const Vec2& b, const Joints& startHint) {
  const float dx   = b.x - a.x;
  const float dy   = b.y - a.y;
  const float dist = hypotf(dx, dy);
  const int steps  = (dist < Config::SEGMENT_MM)
                         ? 1
                         : static_cast<int>(ceilf(dist / Config::SEGMENT_MM));

  Joints prev{};
  if (!inverse(a, startHint, prev)) return false;

  for (int i = 1; i <= steps; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(steps);
    Joints next{};
    if (!inverse({a.x + dx * t, a.y + dy * t}, prev, next)) return false;
    // Reject discontinuous elbow branch jumps along a continuous pen-down segment
    if (fabsf(next.j1 - prev.j1) > 35.0f || fabsf(next.j2 - prev.j2) > 45.0f) {
      return false;
    }
    prev = next;
  }
  return true;
}

inline bool isSegmentReachable(const Vec2& a, const Vec2& b) {
  const Joints defaultHint{Config::DEFAULT_ZERO_J1_DEG,
                           Config::DEFAULT_ELBOW_SIGN * 45.0f};
  return isSegmentReachable(a, b, defaultHint);
}

}  // namespace Kinematics

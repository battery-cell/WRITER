#pragma once

#include <math.h>
#include "config.h"

struct Vec2 {
  float x;
  float y;
};

struct Joints {
  float j1;  // Shoulder angle (deg)
  float j2;  // Elbow angle relative to link 1 (deg)
};

namespace Kinematics {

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
  return j.j1 >= Config::J1_MIN_DEG && j.j1 <= Config::J1_MAX_DEG &&
         j.j2 >= Config::J2_MIN_DEG && j.j2 <= Config::J2_MAX_DEG;
}

inline Vec2 forward(const Joints& j) {
  const float a1  = degToRad(j.j1);
  const float a12 = degToRad(j.j1 + j.j2);
  return {
    Config::LINK1_MM * cosf(a1) + Config::LINK2_MM * cosf(a12),
    Config::LINK1_MM * sinf(a1) + Config::LINK2_MM * sinf(a12)
  };
}

inline bool inverse(const Vec2& target, Joints& out) {
  const float l1 = Config::LINK1_MM;
  const float l2 = Config::LINK2_MM;
  const float r2 = target.x * target.x + target.y * target.y;

  // Avoid shoulder singularity at origin
  if (r2 < 1e-4f) return false;

  float c2 = (r2 - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
  if (c2 < -1.0001f || c2 > 1.0001f) return false;
  if (c2 < -1.0f) c2 = -1.0f;
  if (c2 >  1.0f) c2 =  1.0f;

  const float b = Config::ELBOW_SIGN * acosf(c2);
  const float a = atan2f(target.y, target.x) -
                  atan2f(l2 * sinf(b), l1 + l2 * cosf(b));

  Joints sol{wrapDeg(radToDeg(a)), wrapDeg(radToDeg(b))};
  if (!jointsInLimits(sol)) return false;

  out = sol;
  return true;
}

inline bool isSegmentReachable(const Vec2& a, const Vec2& b) {
  const float dx   = b.x - a.x;
  const float dy   = b.y - a.y;
  const float dist = hypotf(dx, dy);
  const int steps  = (dist < Config::SEGMENT_MM)
                         ? 1
                         : static_cast<int>(ceilf(dist / Config::SEGMENT_MM));
  Joints j{};
  for (int i = 0; i <= steps; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(steps);
    if (!inverse({a.x + dx * t, a.y + dy * t}, j)) return false;
  }
  return true;
}

}  // namespace Kinematics

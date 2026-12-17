// VibeReverb - minimal 3D vector for room geometry.
//
// Room coordinates (metres): x across the width (left to right on the plan),
// y along the length (front of the room, y = 0, at the top of the plan view),
// z upwards from the floor.
#pragma once

#include <cmath>

namespace vr::acoustics {

struct Vec3
{
  double x = 0., y = 0., z = 0.;

  Vec3 operator+(const Vec3& o) const { return { x + o.x, y + o.y, z + o.z }; }
  Vec3 operator-(const Vec3& o) const { return { x - o.x, y - o.y, z - o.z }; }
  Vec3 operator*(double s) const { return { x * s, y * s, z * s }; }
  double Dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  double Length() const { return std::sqrt(x * x + y * y + z * z); }
};

/**
 * Horizontal unit vector for a heading in degrees on the plan view:
 * 0 = towards the front (-y, up on the plan), positive = clockwise (to the right).
 */
inline Vec3 HeadingVector(double degrees)
{
  const double r = degrees * 3.14159265358979323846 / 180.;
  return { std::sin(r), -std::cos(r), 0. };
}

} // namespace vr::acoustics

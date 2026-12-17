// VibeReverb - image sources of a shoebox room up to order 2 (Allen & Berry 1979).
//
// Mirroring the source across the six surfaces gives 6 first-order and 18
// second-order images. For each axis the image coordinate is
//     u' = (1 - 2q) u + 2 m D,   q in {0, 1}, m in {-1, 0, 1}
// where D is the room size along that axis. The image has |m| reflections on the
// far surface (u = D) and |m - q| on the near one (u = 0).
//
// Each image belongs to a reflection class (docs/ARCHITECTURE.md, section 4.4),
// named after the surfaces it hit: W (wall), C (ceiling), F (floor), WW, WC, WF, CF.
// The images are always listed in the same order, so an image keeps its index
// when the room or the source moves (its delay can then glide smoothly).
#pragma once

#include "acoustics/Room.h"

#include <array>

namespace vr::acoustics {

enum ReflectionClass { kClassW = 0, kClassC, kClassF, kClassWW, kClassWC, kClassWF, kClassCF, kNumReflectionClasses };

/** Number of wall, ceiling and floor hits of each class. */
constexpr int kClassHits[kNumReflectionClasses][3] = {
  { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 }, { 2, 0, 0 }, { 1, 1, 0 }, { 1, 0, 1 }, { 0, 1, 1 },
};

constexpr const char* kClassNames[kNumReflectionClasses] = { "W", "C", "F", "WW", "WC", "WF", "CF" };

constexpr int kNumImages = 24; // 6 first-order + 18 second-order

struct ImageSource
{
  Vec3 position;
  int order = 0;
  int reflectionClass = 0;
};

/** The 24 image sources of `source` in a w x l x h shoebox. */
inline std::array<ImageSource, kNumImages> ComputeImageSources(const Vec3& source, double w, double l, double h)
{
  struct AxisImage { int m, q; };
  static constexpr AxisImage kAxis[6] = { { 0, 0 }, { 0, 1 }, { 1, 0 }, { 1, 1 }, { -1, 0 }, { -1, 1 } };
  auto hitsFar = [](const AxisImage& a) { return a.m < 0 ? -a.m : a.m; };
  auto hitsNear = [](const AxisImage& a) { const int d = a.m - a.q; return d < 0 ? -d : d; };
  auto coord = [](const AxisImage& a, double u, double size) { return (1 - 2 * a.q) * u + 2. * a.m * size; };

  std::array<ImageSource, kNumImages> images {};
  int count = 0;
  for (const auto& ax : kAxis)
  {
    for (const auto& ay : kAxis)
    {
      for (const auto& az : kAxis)
      {
        const int walls = hitsFar(ax) + hitsNear(ax) + hitsFar(ay) + hitsNear(ay);
        const int ceiling = hitsFar(az);
        const int floor = hitsNear(az);
        const int order = walls + ceiling + floor;
        if (order < 1 || order > 2 || count >= kNumImages)
          continue;

        int cls = 0;
        for (int c = 0; c < kNumReflectionClasses; c++)
          if (kClassHits[c][0] == walls && kClassHits[c][1] == ceiling && kClassHits[c][2] == floor)
            cls = c;

        ImageSource& img = images[count++];
        img.position = { coord(ax, source.x, w), coord(ay, source.y, l), coord(az, source.z, h) };
        img.order = order;
        img.reflectionClass = cls;
      }
    }
  }
  return images;
}

} // namespace vr::acoustics

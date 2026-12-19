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
//
// Each image also carries the source's heading mirrored by the same surfaces
// (`facing`): the gain of a directional source towards a receiver, seen from the
// image, is then its gain along the first leg of the real reflected path.
#pragma once

#include "acoustics/Room.h"

#include <algorithm>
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
  Vec3 facing; // the source's heading, mirrored like the position
  int order = 0;
  int reflectionClass = 0;
  int key = 0; // names the surfaces hit; the same image keeps its key when things move
};

/** Most images per source (and tap slots per source and capsule) for any shape. */
constexpr int kMaxImages = 64;

struct ImageList
{
  std::array<ImageSource, kMaxImages> images {};
  int count = 0;
};

/** The 24 image sources of `source` (heading `facing`) in a w x l x h shoebox. */
inline std::array<ImageSource, kNumImages> ComputeImageSources(const Vec3& source, double w, double l, double h,
                                                               const Vec3& facing = {})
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

        ImageSource& img = images[count];
        img.key = count++;
        img.position = { coord(ax, source.x, w), coord(ay, source.y, l), coord(az, source.z, h) };
        // A direction is flipped along an axis by an odd number of mirrors (q = 1).
        img.facing = { (1 - 2 * ax.q) * facing.x, (1 - 2 * ay.q) * facing.y, (1 - 2 * az.q) * facing.z };
        img.order = order;
        img.reflectionClass = cls;
      }
    }
  }
  return images;
}

/**
 * Image sources up to order 2 for any shape: the exact 24 of the shoebox, or the
 * valid plan images of a polygon combined with the floor and ceiling mirrors,
 * the kMaxImages closest to the listener (docs/ARCHITECTURE.md, section 4.1).
 */
inline ImageList ComputeImages(const RoomGeometry& g, const Vec3& source, const Vec3& listener, const Vec3& facing = {})
{
  ImageList list;
  if (g.shape == RoomShape::Shoebox)
  {
    const auto images = ComputeImageSources(source, g.w, g.l, g.h, facing);
    for (const auto& img : images)
      list.images[list.count++] = img;
    return list;
  }

  std::array<PlanImage, 1 + 16 + 16 * 15> plan;
  const int nPlan = ComputePlanImages(g.plan, { source.x, source.y }, { listener.x, listener.y }, plan, { facing.x, facing.y });
  // Vertical variants: none, ceiling, floor, ceiling then floor, floor then ceiling.
  const double h = g.h, z = source.z;
  const double zs[5] = { z, 2. * h - z, -z, z - 2. * h, z + 2. * h };
  const int zHits[5][2] = { { 0, 0 }, { 1, 0 }, { 0, 1 }, { 1, 1 }, { 1, 1 } }; // ceiling, floor

  // The kMaxImages closest candidates, kept in a max-heap on the distance (small,
  // fixed-size storage: this runs on the audio thread).
  struct Candidate { ImageSource img; double dist; };
  std::array<Candidate, kMaxImages> heap;
  int nHeap = 0;
  auto farther = [](const Candidate& a, const Candidate& b) { return a.dist < b.dist; };
  for (int i = 0; i < nPlan; i++)
  {
    for (int v = 0; v < 5; v++)
    {
      const int walls = plan[i].walls, ceiling = zHits[v][0], floor = zHits[v][1];
      const int order = walls + ceiling + floor;
      if (order < 1 || order > 2)
        continue;
      Candidate c;
      c.img.position = { plan[i].p.x, plan[i].p.y, zs[v] };
      // One vertical mirror (ceiling or floor alone) flips the vertical component.
      c.img.facing = { plan[i].h.x, plan[i].h.y, (v == 1 || v == 2) ? -facing.z : facing.z };
      c.dist = (c.img.position - listener).Length();
      if (nHeap == kMaxImages && c.dist >= heap[0].dist)
        continue;
      int cls = 0;
      for (int k = 0; k < kNumReflectionClasses; k++)
        if (kClassHits[k][0] == walls && kClassHits[k][1] == ceiling && kClassHits[k][2] == floor)
          cls = k;
      c.img.order = order;
      c.img.reflectionClass = cls;
      c.img.key = plan[i].key * 5 + v;
      if (nHeap == kMaxImages)
      {
        std::pop_heap(heap.begin(), heap.begin() + nHeap, farther);
        heap[nHeap - 1] = c;
      }
      else
      {
        heap[nHeap++] = c;
      }
      std::push_heap(heap.begin(), heap.begin() + nHeap, farther);
    }
  }
  std::sort_heap(heap.begin(), heap.begin() + nHeap, farther);
  for (int i = 0; i < nHeap; i++)
    list.images[list.count++] = heap[i].img;
  return list;
}

} // namespace vr::acoustics

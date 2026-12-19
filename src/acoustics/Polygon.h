// VibeReverb - rooms with a polygonal plan (docs/ARCHITECTURE.md, section 4.1).
//
// Shapes: the shoebox, a free polygon of 3 to 16 vertices, and three church
// templates (basilica with an apse, Latin cross, rotunda). Every shape fits in
// the room's width x length box; the walls are vertical and the ceiling flat.
// A template's vault is replaced, for the image sources, by a flat ceiling at
// the equivalent height (volume / floor area), while its real volume and
// surface drive the late reverb.
//
// Image sources (Borish 1984): the source is mirrored across each wall line
// (order 1) and each pair of walls (order 2); an image is kept only when the
// reflection points fall on the wall segments and, in a non-convex plan (the
// cross), when no other wall blocks the path. Since the walls are vertical and
// the floor and ceiling flat, the vertical mirrors (floor, ceiling) combine with
// the plan images exactly. The images closest to the listener are kept, at most
// kMaxImages per source; each has a key (the surfaces it hit) that stays the
// same while the room or the positions move.
//
// Pure functions, no allocation: used on the audio thread by the engine.
#pragma once

#include "acoustics/Vec3.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace vr::acoustics {

enum class RoomShape { Shoebox = 0, Polygon, Basilica, LatinCross, Rotunda };
constexpr int kNumRoomShapes = 5;
constexpr int kMaxPolygonVertices = 16;

struct Vec2
{
  double x = 0., y = 0.;
  Vec2 operator+(const Vec2& o) const { return { x + o.x, y + o.y }; }
  Vec2 operator-(const Vec2& o) const { return { x - o.x, y - o.y }; }
  Vec2 operator*(double s) const { return { x * s, y * s }; }
  double Dot(const Vec2& o) const { return x * o.x + y * o.y; }
  double Cross(const Vec2& o) const { return x * o.y - y * o.x; }
  double Length() const { return std::sqrt(x * x + y * y); }
};

/** A plan: vertices in metres, counter-clockwise (positive signed area). */
struct Plan
{
  std::array<Vec2, kMaxPolygonVertices> v {};
  int n = 0;
  bool convex = true;

  const Vec2& A(int wall) const { return v[wall]; }
  const Vec2& B(int wall) const { return v[(wall + 1) % n]; }

  double Area() const
  {
    double a = 0.;
    for (int i = 0; i < n; i++)
      a += A(i).Cross(B(i));
    return 0.5 * a;
  }
  double Perimeter() const
  {
    double p = 0.;
    for (int i = 0; i < n; i++)
      p += (B(i) - A(i)).Length();
    return p;
  }
  /** Point in polygon (even-odd rule). */
  bool Contains(const Vec2& p) const
  {
    bool in = false;
    for (int i = 0; i < n; i++)
    {
      const Vec2& a = A(i);
      const Vec2& b = B(i);
      if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
        in = !in;
    }
    return in;
  }
  /** True when p is on the inner side of the wall line (left of A -> B). */
  bool InnerSide(int wall, const Vec2& p) const { return (B(wall) - A(wall)).Cross(p - A(wall)) > 1e-9; }
};

namespace detail {

inline void AddVertex(Plan& p, const Vec2& q)
{
  if (p.n > 0 && (q - p.v[p.n - 1]).Length() < 0.01)
    return; // drop repeated points (zero-length walls)
  if (p.n < kMaxPolygonVertices)
    p.v[p.n++] = q;
}

inline void Finish(Plan& p)
{
  while (p.n > 1 && (p.v[0] - p.v[p.n - 1]).Length() < 0.01)
    p.n--;
  if (p.n >= 3 && p.Area() < 0.)
    std::reverse(p.v.begin(), p.v.begin() + p.n);
  p.convex = true;
  for (int i = 0; i < p.n; i++)
  {
    const Vec2 e0 = p.B(i) - p.A(i);
    const Vec2 e1 = p.B((i + 1) % p.n) - p.A((i + 1) % p.n);
    if (e0.Cross(e1) < -1e-9)
      p.convex = false;
  }
}

/** Intersection of segments p0-p1 and a-b: true with u (along p0-p1) and v (along a-b). */
inline bool Intersect(const Vec2& p0, const Vec2& p1, const Vec2& a, const Vec2& b, double& u, double& v)
{
  const Vec2 r = p1 - p0, s = b - a;
  const double den = r.Cross(s);
  if (std::abs(den) < 1e-12)
    return false;
  const Vec2 q = a - p0;
  u = q.Cross(s) / den;
  v = q.Cross(r) / den;
  return true;
}

inline Vec2 Mirror(const Vec2& p, const Vec2& a, const Vec2& b)
{
  const Vec2 d = b - a;
  const double t = (p - a).Dot(d) / std::max(1e-12, d.Dot(d));
  const Vec2 foot = a + d * t;
  return foot * 2. - p;
}

/** A direction (not a point) mirrored by the wall a-b: its linear part only. */
inline Vec2 MirrorDirection(const Vec2& v, const Vec2& a, const Vec2& b)
{
  const Vec2 d = b - a;
  const double t = v.Dot(d) / std::max(1e-12, d.Dot(d));
  return d * (2. * t) - v;
}

/** True when the segment p0-p1 crosses a wall other than skipA and skipB (strictly inside both). */
inline bool Blocked(const Plan& plan, const Vec2& p0, const Vec2& p1, int skipA, int skipB)
{
  if (plan.convex)
    return false;
  for (int w = 0; w < plan.n; w++)
  {
    if (w == skipA || w == skipB)
      continue;
    double u, v;
    if (Intersect(p0, p1, plan.A(w), plan.B(w), u, v) && u > 1e-6 && u < 1. - 1e-6 && v > 1e-6 && v < 1. - 1e-6)
      return true;
  }
  return false;
}

} // namespace detail

/** Template and free-polygon dimensions (metres, before the Size scaling). */
struct ShapeSettings
{
  RoomShape shape = RoomShape::Shoebox;
  double naveWidth = 10.;      // basilica (apse width, vault span) and cross (nave and choir width)
  double transeptWidth = 10.;  // cross: depth of the transept arms (along the length)
  int rotundaSides = 12;
  double vaultRise = 5.;       // templates: crown height above the springing (wall) height
  int polygonCount = 6;
  // Free polygon: vertices as fractions (0..1) of the width and the length.
  std::array<double, 2 * kMaxPolygonVertices> polygon {
    0., 0., 1., 0., 1., 0.75, 0.7, 1., 0.3, 1., 0., 0.75, 0.5, 0.5, 0.5, 0.5,
    0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5,
  };
};

/**
 * The plan of a shape in a w x l box (metres, already scaled); k is the Size scale
 * applied to the template dimensions. The front of the room is y = 0.
 */
inline Plan MakePlan(const ShapeSettings& s, double w, double l, double k)
{
  Plan p;
  using detail::AddVertex;
  const double pi = 3.14159265358979323846;
  switch (s.shape)
  {
    case RoomShape::Polygon:
    {
      const int n = std::clamp(s.polygonCount, 3, kMaxPolygonVertices);
      for (int i = 0; i < n; i++)
        AddVertex(p, { std::clamp(s.polygon[2 * i], 0., 1.) * w, std::clamp(s.polygon[2 * i + 1], 0., 1.) * l });
      break;
    }
    case RoomShape::Basilica:
    {
      // Nave and aisles (one rectangle in plan) and a semicircular apse at the front,
      // as wide as the nave, drawn with 5 segments.
      const double r = 0.5 * std::clamp(s.naveWidth * k, 1., w);
      const double front = std::min(r, 0.45 * l);
      const double cx = 0.5 * w;
      AddVertex(p, { 0., front });
      AddVertex(p, { cx - r, front });
      for (int i = 1; i < 5; i++)
      {
        const double a = pi * i / 5.;
        AddVertex(p, { cx - r * std::cos(a), front - front * std::sin(a) });
      }
      AddVertex(p, { cx + r, front });
      AddVertex(p, { w, front });
      AddVertex(p, { w, l });
      AddVertex(p, { 0., l });
      break;
    }
    case RoomShape::LatinCross:
    {
      // Nave along the length; the transept crosses it one nave width behind the
      // front (the choir), its arms reaching the side walls.
      const double n = std::clamp(s.naveWidth * k, 1., w);
      const double t = std::clamp(s.transeptWidth * k, 1., 0.6 * l);
      const double a = std::min(n, l - t - 1.);
      const double x0 = 0.5 * (w - n), x1 = 0.5 * (w + n);
      for (const Vec2& q : { Vec2 { x0, 0. }, Vec2 { x1, 0. }, Vec2 { x1, a }, Vec2 { w, a }, Vec2 { w, a + t }, Vec2 { x1, a + t },
                             Vec2 { x1, l }, Vec2 { x0, l }, Vec2 { x0, a + t }, Vec2 { 0., a + t }, Vec2 { 0., a }, Vec2 { x0, a } })
        AddVertex(p, q);
      break;
    }
    case RoomShape::Rotunda:
    {
      // A regular polygon inscribed in the box (an oval when width and length differ),
      // a flat wall facing the front.
      const int sides = std::clamp(s.rotundaSides, 6, kMaxPolygonVertices);
      for (int i = 0; i < sides; i++)
      {
        const double a = 2. * pi * (i + 0.5) / sides;
        AddVertex(p, { 0.5 * w * (1. - std::sin(a)), 0.5 * l * (1. - std::cos(a)) });
      }
      break;
    }
    case RoomShape::Shoebox:
    default:
      for (const Vec2& q : { Vec2 { 0., 0. }, Vec2 { w, 0. }, Vec2 { w, l }, Vec2 { 0., l } })
        AddVertex(p, q);
      break;
  }
  detail::Finish(p);
  if (p.n < 3)
  {
    p = Plan {};
    for (const Vec2& q : { Vec2 { 0., 0. }, Vec2 { w, 0. }, Vec2 { w, l }, Vec2 { 0., l } })
      AddVertex(p, q);
    detail::Finish(p);
  }
  return p;
}

/** The closest point of the plan to q, moved `margin` metres inside when q is outside. */
inline Vec2 NearestInside(const Plan& plan, const Vec2& q, double margin = 0.1)
{
  if (plan.n < 3 || plan.Contains(q))
    return q;
  Vec2 best = q;
  double bestD = 1e300;
  int bestWall = 0;
  for (int w = 0; w < plan.n; w++)
  {
    const Vec2 a = plan.A(w), d = plan.B(w) - a;
    const double t = std::clamp((q - a).Dot(d) / std::max(1e-12, d.Dot(d)), 0., 1.);
    const Vec2 c = a + d * t;
    const double dist = (q - c).Length();
    if (dist < bestD)
    {
      bestD = dist;
      best = c;
      bestWall = w;
    }
  }
  // Inward normal of that wall (left of A -> B), then towards the centroid if still outside.
  const Vec2 d = plan.B(bestWall) - plan.A(bestWall);
  const double len = std::max(1e-9, d.Length());
  Vec2 inside = best + Vec2 { -d.y / len, d.x / len } * margin;
  if (!plan.Contains(inside))
  {
    Vec2 centroid {};
    for (int i = 0; i < plan.n; i++)
      centroid = centroid + plan.v[i];
    centroid = centroid * (1. / plan.n);
    for (int i = 1; i <= 20 && !plan.Contains(inside); i++)
      inside = best + (centroid - best) * (0.02 * i);
  }
  return inside;
}

/** A plan image: the 2D position, the walls hit (0 to 2) and a key naming them. */
struct PlanImage
{
  Vec2 p;
  Vec2 h;           // the source's heading, mirrored by the same walls
  int walls = 0;
  int key = 0;      // 0: no wall; 1 + i: wall i; 1 + 16 + 16 i + j: wall i then wall j
};

/** All valid plan images of s (heading h) heard at l (the source itself first). Returns the count. */
inline int ComputePlanImages(const Plan& plan, const Vec2& s, const Vec2& l, std::array<PlanImage, 1 + 16 + 16 * 15>& out,
                             const Vec2& h = {})
{
  using detail::Blocked;
  using detail::Intersect;
  using detail::Mirror;
  using detail::MirrorDirection;
  int count = 0;
  out[count++] = { s, h, 0, 0 };
  for (int i = 0; i < plan.n; i++)
  {
    if (!plan.InnerSide(i, s))
      continue;
    const Vec2 i1 = Mirror(s, plan.A(i), plan.B(i));
    const Vec2 h1 = MirrorDirection(h, plan.A(i), plan.B(i));
    // Order 1.
    if (plan.InnerSide(i, l))
    {
      double u, v;
      if (Intersect(l, i1, plan.A(i), plan.B(i), u, v) && u > 0. && u < 1. && v >= -1e-9 && v <= 1. + 1e-9)
      {
        const Vec2 p1 = l + (i1 - l) * u;
        if (!Blocked(plan, l, p1, i, -1) && !Blocked(plan, p1, s, i, -1))
          out[count++] = { i1, h1, 1, 1 + i };
      }
    }
    // Order 2: wall i, then wall j.
    for (int j = 0; j < plan.n; j++)
    {
      if (j == i || !plan.InnerSide(j, i1) || !plan.InnerSide(j, l))
        continue;
      const Vec2 i2 = Mirror(i1, plan.A(j), plan.B(j));
      double u2, v2, u1, v1;
      if (!Intersect(l, i2, plan.A(j), plan.B(j), u2, v2) || u2 <= 0. || u2 >= 1. || v2 < -1e-9 || v2 > 1. + 1e-9)
        continue;
      const Vec2 p2 = l + (i2 - l) * u2;
      if (!Intersect(p2, i1, plan.A(i), plan.B(i), u1, v1) || u1 <= 0. || u1 >= 1. || v1 < -1e-9 || v1 > 1. + 1e-9)
        continue;
      const Vec2 p1 = p2 + (i1 - p2) * u1;
      if (Blocked(plan, l, p2, j, -1) || Blocked(plan, p2, p1, i, j) || Blocked(plan, p1, s, i, -1))
        continue;
      out[count++] = { i2, MirrorDirection(h1, plan.A(j), plan.B(j)), 2, 1 + kMaxPolygonVertices + kMaxPolygonVertices * i + j };
    }
  }
  return count;
}

/** Reflection point of a first-order plan image (for drawing): where l -> image meets the wall. */
inline Vec2 FirstReflectionPoint(const Plan& plan, const PlanImage& img, const Vec2& l)
{
  const int wall = img.key - 1;
  double u = 0.5, v;
  detail::Intersect(l, img.p, plan.A(wall), plan.B(wall), u, v);
  return l + (img.p - l) * u;
}

} // namespace vr::acoustics

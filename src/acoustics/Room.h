// VibeReverb - room model: geometry, positions, materials and the
// reverberation time per band (docs/ARCHITECTURE.md, sections 4.1 to 4.3).
// The room is a shoebox, a free polygon or a church template (Polygon.h),
// always inside the width x length box.
//
// Pure functions, no allocation: used by the audio engine and by the UI (to show
// the computed RT60 and the room figures).
#pragma once

#include "acoustics/AirAbsorption.h"
#include "acoustics/Materials.h"
#include "acoustics/Polygon.h"
#include "acoustics/Vec3.h"
#include "dsp/DecayBands.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace vr::acoustics {

enum class Rt60Formula { Eyring = 0, Sabine };

/** How the decay time of each band is obtained (section 4.3). */
enum class DecayMode { Physical = 0, Manual, Hybrid };

/** Limits of the room parameters (metres). */
constexpr double kMinRoomDim = 1.;
constexpr double kMaxRoomWidth = 60.;
constexpr double kMaxRoomLength = 150.;
constexpr double kMaxRoomHeight = 50.;
constexpr double kMinRoomHeight = 2.;

/** Everything that describes the room, as set by the user. */
struct RoomSettings
{
  double width = 20.;   // x
  double length = 30.;  // y
  double height = 12.;  // z
  double scale = 1.;    // "Size": scales the room and the positions together
  ShapeSettings shape;  // plan shape (shoebox by default) and vault

  Vec3 source { 10., 6., 1.6 };
  double sourceWidth = 2.; // distance between the left and right sources (stereo input)
  // Orientation of the source on the plan: 0 = facing the back of the room (the
  // audience), positive = turned clockwise seen from above, like the listener.
  // The left and right sources of a stereo input turn with it.
  double sourceYawDeg = 0.;
  // 0 = omnidirectional, 1 = cardioid (see SourceGain below).
  double sourceDirectivity = 0.;
  Vec3 listener { 10., 18., 1.2 };
  double listenerYawDeg = 0.; // 0 = facing the front of the room

  double temperatureC = 20.;
  double humidityPct = 50.;
  Rt60Formula formula = Rt60Formula::Eyring;

  // Absorption coefficient of each surface class at each decay band.
  std::array<dsp::BandArray, kNumSurfaces> absorption {
    MaterialAtBands(MaterialLibrary()[kDefaultMaterial[0]], dsp::DefaultBandFreqs()),
    MaterialAtBands(MaterialLibrary()[kDefaultMaterial[1]], dsp::DefaultBandFreqs()),
    MaterialAtBands(MaterialLibrary()[kDefaultMaterial[2]], dsp::DefaultBandFreqs()),
  };
};

/** The room after scaling, with the positions kept inside it. */
struct RoomGeometry
{
  double w = 1., l = 1.; // bounding box of the plan
  double h = 1.;         // ceiling height of the image sources (the equivalent height under a vault)
  double wallHeight = 1.;
  RoomShape shape = RoomShape::Shoebox;
  Plan plan;
  Vec3 sourceL, sourceR, sourceCentre; // stereo sources and their centre
  Vec3 sourceFacing { 0., 1., 0. };    // unit vector, horizontal: where the source points
  double sourcePattern = 1.;           // p of SourceGain: 1 omni ... 0.5 cardioid
  Vec3 listener;
  double yawDeg = 0.;
  double volume = 1., wallArea = 1., ceilingArea = 1., floorArea = 1.;

  double Volume() const { return volume; }
  double WallArea() const { return wallArea; }
  double CeilingArea() const { return ceilingArea; }
  double FloorArea() const { return floorArea; }
  double TotalArea() const { return WallArea() + CeilingArea() + FloorArea(); }
  /** Mean free path 4V/S (Kosten), in metres. */
  double MeanFreePath() const { return 4. * Volume() / TotalArea(); }
};

/** Heading of the source on the plan: yaw 0 faces the back of the room (+y). */
inline Vec3 SourceHeading(double yawDeg) { return HeadingVector(yawDeg + 180.); }

/** Pattern p of a source directivity (0 omni ... 1 cardioid). */
inline double SourcePatternOf(double directivity) { return 1. - 0.5 * std::clamp(directivity, 0., 1.); }

/**
 * Gain of a directional source in a direction (unit vector, from the source
 * towards the receiver), for a source facing `facing`: the first-order pattern
 *     g(theta) = p + (1 - p) cos(theta),   p from 1 (omni) to 0.5 (cardioid),
 * 1 on the axis. Broadband: the same at every frequency (docs/ARCHITECTURE.md, section 4.5).
 * For an image source, `facing` is the mirrored heading (ImageSource::facing).
 */
inline double SourceGain(const Vec3& facing, double pattern, const Vec3& emission)
{
  return pattern + (1. - pattern) * facing.Dot(emission);
}

/**
 * Power radiated by a pattern relative to an omni of the same on-axis level: the
 * mean of g^2 over the sphere, p^2 + (1 - p)^2 / 3 (1 for omni, 1/3 for cardioid).
 * The diffuse (late) field scales with it.
 */
inline double SourcePowerFactor(double pattern) { return pattern * pattern + (1. - pattern) * (1. - pattern) / 3.; }

/** Clamps a point inside the box, `margin` metres from the surfaces when possible. */
inline Vec3 ClampInside(const Vec3& p, double w, double l, double h, double margin = 0.05)
{
  auto clampAxis = [margin](double v, double size) {
    const double m = std::min(margin, 0.5 * size);
    return std::clamp(v, m, size - m);
  };
  return { clampAxis(p.x, w), clampAxis(p.y, l), clampAxis(p.z, h) };
}

inline RoomGeometry MakeGeometry(const RoomSettings& s)
{
  RoomGeometry g;
  const double k = std::clamp(s.scale, 0.1, 10.);
  g.w = std::max(kMinRoomDim, s.width) * k;
  g.l = std::max(kMinRoomDim, s.length) * k;
  g.h = g.wallHeight = std::max(kMinRoomHeight, s.height) * k;
  g.shape = s.shape.shape;
  g.plan = MakePlan(s.shape, g.w, g.l, k);
  if (g.shape == RoomShape::Shoebox)
  {
    g.volume = g.w * g.l * g.h;
    g.wallArea = 2. * (g.w + g.l) * g.h;
    g.ceilingArea = g.floorArea = g.w * g.l;
  }
  else
  {
    const double area = std::max(1., g.plan.Area());
    g.floorArea = area;
    g.wallArea = g.plan.Perimeter() * g.wallHeight;
    g.volume = area * g.wallHeight;
    g.ceilingArea = area;
    const bool vaulted = g.shape != RoomShape::Polygon;
    const double rise = vaulted ? std::clamp(s.shape.vaultRise, 0., 40.) * k : 0.;
    if (rise > 0.)
    {
      // Barrel vault (half-ellipse section) over the nave span, or a dome over a rotunda:
      // added volume per floor area pi/4 x rise (barrel) or 2/3 x rise (half spheroid);
      // ceiling area: the arch length over its span (Ramanujan's ellipse perimeter).
      const bool dome = g.shape == RoomShape::Rotunda;
      const double span = dome ? std::min(g.w, g.l) : std::clamp(s.shape.naveWidth * k, 1., g.w);
      const double a = 0.5 * span, b = rise;
      const double halfPerimeter = 0.5 * 3.14159265358979323846 * (3. * (a + b) - std::sqrt((3. * a + b) * (a + 3. * b)));
      g.volume += area * rise * (dome ? 2. / 3. : 3.14159265358979323846 / 4.);
      g.ceilingArea = area * halfPerimeter / span;
    }
    g.h = g.volume / area; // equivalent flat ceiling for the image sources
  }
  auto place = [&g](const Vec3& p) {
    Vec3 q = ClampInside(p, g.w, g.l, g.h);
    if (g.shape != RoomShape::Shoebox)
    {
      const Vec2 in = NearestInside(g.plan, { q.x, q.y });
      q.x = in.x;
      q.y = in.y;
    }
    return q;
  };
  const Vec3 centre = place(s.source * k);
  // The stereo sources sit left and right of the centre, across the room width
  // when the source faces the back of the room, and turn with it: left and right
  // as seen from the audience.
  const double half = 0.5 * std::max(0., s.sourceWidth) * k;
  const Vec3 across = HeadingVector(s.sourceYawDeg + 90.); // +x at yaw 0
  g.sourceCentre = centre;
  g.sourceL = place(centre - across * half);
  g.sourceR = place(centre + across * half);
  g.sourceFacing = SourceHeading(s.sourceYawDeg);
  g.sourcePattern = SourcePatternOf(s.sourceDirectivity);
  g.listener = place(s.listener * k);
  g.yawDeg = s.listenerYawDeg;
  return g;
}

/** Mean absorption coefficient of the room at band k (area-weighted). */
inline double MeanAbsorption(const RoomGeometry& g, const RoomSettings& s, int k)
{
  const double a = g.WallArea() * std::clamp(s.absorption[0][k], kMinAbsorption, kMaxAbsorption)
                 + g.CeilingArea() * std::clamp(s.absorption[1][k], kMinAbsorption, kMaxAbsorption)
                 + g.FloorArea() * std::clamp(s.absorption[2][k], kMinAbsorption, kMaxAbsorption);
  return a / g.TotalArea();
}

/**
 * Reverberation time per band from the room (diffuse-field approximation):
 *   Eyring: T = 0.161 V / ( -S ln(1 - a) + 4 m V )
 *   Sabine: T = 0.161 V / (  S a        + 4 m V )
 * with a the mean absorption and m the air attenuation at the band frequency.
 */
inline dsp::BandArray PhysicalRt60(const RoomSettings& s, const dsp::BandArray& freqs)
{
  const RoomGeometry g = MakeGeometry(s);
  const double V = g.Volume();
  const double S = g.TotalArea();
  dsp::BandArray rt {};
  for (int k = 0; k < dsp::kNumDecayBands; k++)
  {
    const double a = MeanAbsorption(g, s, k);
    const double m = AirEnergyAttenuation(freqs[k], s.temperatureC, s.humidityPct);
    const double surface = (s.formula == Rt60Formula::Eyring) ? -S * std::log(1. - a) : S * a;
    const double denom = std::max(surface + 4. * m * V, 1e-9);
    rt[k] = std::clamp(0.161 * V / denom, dsp::kMinRt60, dsp::kMaxRt60);
  }
  return rt;
}

/**
 * The decay time actually used for each band:
 *   Physical: the room's RT60;  Manual: the 12 values set by hand;
 *   Hybrid: the room's RT60 times a per-band trim.
 * The global Decay multiplier applies in every mode.
 */
inline dsp::BandArray EffectiveRt60(DecayMode mode, const RoomSettings& room, const dsp::BandArray& freqs,
                                    const dsp::BandArray& manualRt60, const dsp::BandArray& trims, double decayScale)
{
  dsp::BandArray rt = manualRt60;
  if (mode != DecayMode::Manual)
  {
    rt = PhysicalRt60(room, freqs);
    if (mode == DecayMode::Hybrid)
      for (int k = 0; k < dsp::kNumDecayBands; k++)
        rt[k] *= trims[k];
  }
  for (double& r : rt)
    r = std::clamp(r * decayScale, dsp::kMinRt60, dsp::kMaxRt60);
  return rt;
}

} // namespace vr::acoustics

// VibeReverb - shoebox room model: geometry, positions, materials and the
// reverberation time per band (docs/ARCHITECTURE.md, sections 4.1 to 4.3).
//
// Pure functions, no allocation: used by the audio engine and by the UI (to show
// the computed RT60 and the room figures).
#pragma once

#include "acoustics/AirAbsorption.h"
#include "acoustics/Materials.h"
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

  Vec3 source { 10., 6., 1.6 };
  double sourceWidth = 2.; // distance between the left and right sources (stereo input)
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
  double w = 1., l = 1., h = 1.;
  Vec3 sourceL, sourceR, sourceCentre; // stereo sources and their centre
  Vec3 listener;
  double yawDeg = 0.;

  double Volume() const { return w * l * h; }
  double WallArea() const { return 2. * (w + l) * h; }
  double CeilingArea() const { return w * l; }
  double FloorArea() const { return w * l; }
  double TotalArea() const { return WallArea() + CeilingArea() + FloorArea(); }
  /** Mean free path 4V/S (Kosten), in metres. */
  double MeanFreePath() const { return 4. * Volume() / TotalArea(); }
};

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
  g.h = std::max(kMinRoomHeight, s.height) * k;
  const Vec3 centre = ClampInside(s.source * k, g.w, g.l, g.h);
  // The stereo sources sit left and right of the centre, across the room width.
  const double half = 0.5 * std::max(0., s.sourceWidth) * k;
  g.sourceCentre = centre;
  g.sourceL = ClampInside(centre + Vec3 { -half, 0., 0. }, g.w, g.l, g.h);
  g.sourceR = ClampInside(centre + Vec3 { half, 0., 0. }, g.w, g.l, g.h);
  g.listener = ClampInside(s.listener * k, g.w, g.l, g.h);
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

// VibeReverb - library of surface materials (random-incidence absorption coefficients).
//
// Values are given at the six octave centres 125 Hz to 4 kHz. They are typical
// values as found in widely published absorption tables (for example
// F. A. Everest & K. C. Pohlmann, "Master Handbook of Acoustics", appendix tables;
// M. Long, "Architectural Acoustics", 2nd ed., chapter 7; and the coefficient
// tables of many university acoustics courses). Measured coefficients vary with
// mounting and sample, so these are representative values, not data for a
// specific product. Measurement data are facts and are not protected.
//
// A material is mapped to the 12 user decay bands by interpolation in
// log-frequency, and held constant beyond 125 Hz and 4 kHz.
#pragma once

#include "dsp/DecayBands.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace vr::acoustics {

constexpr int kNumOctaves = 6;
constexpr double kOctaveFreqs[kNumOctaves] = { 125., 250., 500., 1000., 2000., 4000. };

/** Absorption coefficients are kept in this range (0.99 avoids log(0) in Eyring). */
constexpr double kMinAbsorption = 0.;
constexpr double kMaxAbsorption = 0.99;

struct Material
{
  const char* name;
  double alpha[kNumOctaves];
};

inline const std::array<Material, 22>& MaterialLibrary()
{
  static const std::array<Material, 22> lib {{
    { "Concrete, smooth",            { 0.01, 0.01, 0.02, 0.02, 0.02, 0.03 } },
    { "Concrete block, painted",     { 0.10, 0.05, 0.06, 0.07, 0.09, 0.08 } },
    { "Brick, unglazed",             { 0.03, 0.03, 0.03, 0.04, 0.05, 0.07 } },
    { "Plaster on masonry",          { 0.01, 0.02, 0.02, 0.03, 0.04, 0.05 } },
    { "Gypsum board on studs",       { 0.29, 0.10, 0.05, 0.04, 0.07, 0.09 } },
    { "Stone, rough (churches)",     { 0.02, 0.02, 0.03, 0.04, 0.05, 0.05 } },
    { "Marble or glazed tile",       { 0.01, 0.01, 0.01, 0.01, 0.02, 0.02 } },
    { "Wood panelling",              { 0.28, 0.22, 0.17, 0.09, 0.10, 0.11 } },
    { "Wood floor",                  { 0.15, 0.11, 0.10, 0.07, 0.06, 0.07 } },
    { "Glass, large heavy panes",    { 0.18, 0.06, 0.04, 0.03, 0.02, 0.02 } },
    { "Carpet on concrete",          { 0.02, 0.06, 0.14, 0.37, 0.60, 0.65 } },
    { "Carpet on underlay",          { 0.08, 0.24, 0.57, 0.69, 0.71, 0.73 } },
    { "Heavy curtains, draped",      { 0.14, 0.35, 0.55, 0.72, 0.70, 0.65 } },
    { "Acoustic ceiling tiles",      { 0.70, 0.66, 0.72, 0.92, 0.88, 0.75 } },
    { "Audience, upholstered seats", { 0.39, 0.57, 0.80, 0.94, 0.92, 0.87 } },
    { "Audience in wooden pews",     { 0.57, 0.61, 0.75, 0.86, 0.91, 0.86 } },
    // Composite surfaces (2026-12-17). A shoebox has one material per surface
    // class, so these stand for a whole surface of a real room, with its doors,
    // windows, balconies or furniture. They were fitted so that the factory
    // spaces match published measurements (docs/ARCHITECTURE.md, section 15.1).
    { "Hall walls (wood, windows, balconies)", { 0.25, 0.19, 0.13, 0.09, 0.10, 0.11 } },
    { "Treated walls (panels, bass traps)",    { 0.30, 0.27, 0.15, 0.11, 0.13, 0.15 } },
    { "Floor with wooden pews, part filled",   { 0.24, 0.30, 0.33, 0.41, 0.43, 0.43 } },
    { "Open arcades, aisles and chapels",      { 0.25, 0.26, 0.25, 0.25, 0.26, 0.23 } },
    { "Rug and upholstered furniture",         { 0.10, 0.45, 0.62, 0.64, 0.64, 0.64 } },
    { "Audience, with aisles and stage",       { 0.35, 0.50, 0.70, 0.81, 0.79, 0.75 } },
  }};
  return lib;
}

/** Surface classes of a room (docs/ARCHITECTURE.md, section 4.2). */
enum class Surface { Walls = 0, Ceiling, Floor };
constexpr int kNumSurfaces = 3;

/** Default materials of the three surfaces (indices in MaterialLibrary()). */
constexpr int kDefaultMaterial[kNumSurfaces] = { 3 /* plaster */, 7 /* wood panelling */, 14 /* audience */ };

/** Absorption of a material at frequency f (log-frequency interpolation, flat ends). */
inline double MaterialAbsorptionAt(const Material& m, double f)
{
  if (f <= kOctaveFreqs[0]) return m.alpha[0];
  if (f >= kOctaveFreqs[kNumOctaves - 1]) return m.alpha[kNumOctaves - 1];
  int i = 0;
  while (i < kNumOctaves - 2 && f > kOctaveFreqs[i + 1]) i++;
  const double t = std::log2(f / kOctaveFreqs[i]); // octaves are one octave apart
  return m.alpha[i] + t * (m.alpha[i + 1] - m.alpha[i]);
}

/** A material's absorption at the 12 band frequencies. */
inline dsp::BandArray MaterialAtBands(const Material& m, const dsp::BandArray& freqs)
{
  dsp::BandArray a {};
  for (int k = 0; k < dsp::kNumDecayBands; k++)
    a[k] = MaterialAbsorptionAt(m, freqs[k]);
  return a;
}

/**
 * Finds the library material whose curve matches `alpha` at the given bands
 * (within 0.005 everywhere), or -1 for a custom curve.
 */
inline int FindMaterial(const dsp::BandArray& alpha, const dsp::BandArray& freqs)
{
  const auto& lib = MaterialLibrary();
  for (int i = 0; i < static_cast<int>(lib.size()); i++)
  {
    bool same = true;
    for (int k = 0; k < dsp::kNumDecayBands && same; k++)
      same = std::abs(MaterialAbsorptionAt(lib[i], freqs[k]) - alpha[k]) < 0.005;
    if (same)
      return i;
  }
  return -1;
}

} // namespace vr::acoustics

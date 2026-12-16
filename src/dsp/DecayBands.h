// VibeReverb - decay bands: count, defaults, band-layout presets and RT60 presets.
//
// The decay is set on kNumDecayBands bands with adjustable centre frequencies
// (docs/ARCHITECTURE.md, section 5.3). Band 1 is a low shelf, the last band a
// high shelf, the others are peaking filters.
#pragma once

#include <array>
#include <cmath>

namespace vr::dsp {

constexpr int kNumDecayBands = 12;

using BandArray = std::array<double, kNumDecayBands>;

/** Limits of the decay-band parameters. */
constexpr double kMinBandFreq = 20.;
constexpr double kMaxBandFreq = 20000.;
constexpr double kMinRt60 = 0.1;  // seconds
constexpr double kMaxRt60 = 30.;  // seconds
/** Bands are kept at least this far apart (in octaves) for the filter design. */
constexpr double kMinBandSpacingOct = 1. / 3.;

struct BandLayoutPreset
{
  const char* name;
  BandArray freqs;
};

/** Band layouts (Hz). The first one is the default. */
inline const std::array<BandLayoutPreset, 3>& BandLayoutPresets()
{
  static const std::array<BandLayoutPreset, 3> presets {{
    { "2/3-octave (default)", { 63., 100., 160., 250., 400., 630., 1000., 1600., 2500., 4000., 6300., 10000. } },
    { "More detail in the low end", { 40., 63., 80., 100., 125., 160., 250., 500., 1000., 2000., 4000., 8000. } },
    { "More detail in the high end", { 63., 125., 250., 500., 1000., 1600., 2500., 4000., 5000., 6300., 8000., 12500. } },
  }};
  return presets;
}

struct Rt60Preset
{
  const char* name;
  BandArray rt60; // seconds, one value per band of the default layout
};

/** RT60 curves (seconds), given at the bands of the default 2/3-octave layout. */
inline const std::array<Rt60Preset, 6>& Rt60Presets()
{
  static const std::array<Rt60Preset, 6> presets {{
    { "Flat 2 s",       { 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0 } },
    { "Small room",     { 0.9, 0.8, 0.7, 0.65, 0.6, 0.55, 0.5, 0.48, 0.45, 0.4, 0.35, 0.3 } },
    { "Warm hall",      { 3.4, 3.2, 3.0, 2.7, 2.4, 2.2, 2.0, 1.8, 1.6, 1.3, 1.0, 0.7 } },
    { "Bright chamber", { 1.4, 1.4, 1.4, 1.5, 1.5, 1.6, 1.6, 1.6, 1.5, 1.4, 1.2, 1.0 } },
    { "Stone church",   { 6.5, 6.8, 7.0, 6.8, 6.4, 6.0, 5.5, 4.8, 4.0, 3.2, 2.4, 1.6 } },
    { "Cathedral",      { 9.0, 9.5, 9.8, 9.6, 9.0, 8.4, 7.6, 6.6, 5.4, 4.2, 3.0, 2.0 } },
  }};
  return presets;
}

/**
 * Evaluates a decay curve given at the frequencies `ref` (sorted) at other band
 * frequencies, by interpolation in log(frequency) / log(RT60), flat beyond the ends.
 * Used when a band layout or an RT60 preset is applied to bands placed elsewhere.
 */
inline BandArray InterpolateRt60(const BandArray& ref, const BandArray& presetRt, const BandArray& freqs)
{
  BandArray out {};
  for (int k = 0; k < kNumDecayBands; k++)
  {
    const double f = freqs[k];
    if (f <= ref[0]) { out[k] = presetRt[0]; continue; }
    if (f >= ref[kNumDecayBands - 1]) { out[k] = presetRt[kNumDecayBands - 1]; continue; }
    int j = 0;
    while (j < kNumDecayBands - 2 && f > ref[j + 1]) j++;
    const double t = std::log(f / ref[j]) / std::log(ref[j + 1] / ref[j]);
    out[k] = std::exp(std::log(presetRt[j]) + t * (std::log(presetRt[j + 1]) - std::log(presetRt[j])));
  }
  return out;
}

/** Default decay: "Warm hall" curve on the default layout. */
inline BandArray DefaultBandFreqs() { return BandLayoutPresets()[0].freqs; }
inline BandArray DefaultRt60() { return Rt60Presets()[2].rt60; }

} // namespace vr::dsp

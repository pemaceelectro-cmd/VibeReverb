// VibeReverb - 12-band parametric equalizer (docs/ARCHITECTURE.md, section 7).
//
// Used twice: Dry EQ and Wet EQ. Each of the 12 slots is a band that can be
// switched on: bell, low/high shelf, high/low-pass (12 to 48 dB/oct, cascaded
// Butterworth sections), notch, band-pass or tilt.
//
// * Coefficients: RBJ "Audio EQ Cookbook" formulas. Bell, notch and band-pass
//   use the cookbook's bandwidth warping compensation (BW x w0 / sin w0), so a
//   band keeps its width near Nyquist.
// * Click-free changes: frequency, gain and Q are smoothed (~20 ms) and the
//   coefficients are recomputed every kSubBlock samples while they move. A change
//   of type, slope or on/off crossfades from the old filter to the new one
//   (~20 ms). Bands that are off cost nothing.
// * Solo: the EQ output goes through a band-pass centred on the band (for a
//   high-pass or low-pass band, the region it removes is heard instead). Solo is
//   faded in and out.
//
// Real-time safe after Prepare(). Independent of iPlug2.
#pragma once

#include "dsp/Biquad.h"

#include <array>

namespace vr::dsp {

enum class EqType
{
  Bell = 0,
  LowShelf,
  HighShelf,
  HighPass,
  LowPass,
  Notch,
  BandPass,
  Tilt
};
constexpr int kNumEqTypes = 8;
constexpr int kEqBands = 12;
constexpr int kEqMaxSections = 4; // 48 dB/oct

inline const char* EqTypeName(EqType t)
{
  static const char* names[kNumEqTypes] = { "Bell", "Low shelf", "High shelf", "High-pass", "Low-pass", "Notch", "Band-pass", "Tilt" };
  return names[static_cast<int>(t)];
}

struct EqBandSettings
{
  bool on = false;
  EqType type = EqType::Bell;
  double freqHz = 1000.;
  double gainDb = 0.;
  double q = 0.71;
  int slope = 0; // 0..3: 12, 24, 36, 48 dB/oct (high-pass and low-pass)
};

struct EqSettings
{
  std::array<EqBandSettings, kEqBands> bands {};
};

/** Default band frequencies: 12 positions spread over the audio range. */
double DefaultEqFreq(int band);

/** Biquad sections of a band (returns their number, 0 for a band that is off). */
int DesignEqBand(const EqBandSettings& band, double fs, std::array<BiquadCoeffs, kEqMaxSections>& sections);

/** Response of a band in dB at frequency f (for the graph). */
double EqBandResponseDb(const EqBandSettings& band, double freqHz, double fs);

/** The band-pass heard when a band is soloed. */
int DesignSoloFilter(const EqBandSettings& band, double fs, std::array<BiquadCoeffs, kEqMaxSections>& sections);

class ParametricEq
{
public:
  static constexpr int kSubBlock = 16;   // samples between coefficient updates while values move
  static constexpr double kSmoothS = 0.02;
  static constexpr double kFadeS = 0.02;

  void Prepare(double sampleRate);
  void Reset();                          // jumps to the current settings
  void SetSettings(const EqSettings& settings) { mTarget = settings; }
  /** Band to solo, or -1. */
  void SetSolo(int band) { mSoloTarget = band; }

  /** Processes a stereo signal in place. */
  void Process(float* left, float* right, int n);

private:
  struct Filter
  {
    int sections = 0;
    std::array<Biquad, kEqMaxSections> ch[2] {};
    void Clear();
    void Set(const std::array<BiquadCoeffs, kEqMaxSections>& c, int count);
    inline void Run(float& l, float& r);
  };

  struct Band
  {
    EqBandSettings shown {};   // smoothed settings the active filter was designed for
    Filter filter[2];          // active and fading-out filters
    int active = 0;
    int fade = 0;              // samples left in the crossfade (0: none)
  };

  void UpdateBand(int b, bool snap);
  void UpdateSolo(bool snap);

  double mFs = 48000.;
  EqSettings mTarget {};
  std::array<Band, kEqBands> mBands {};
  int mFadeLength = 960;
  double mSmoothK = 0.1;

  // Solo
  int mSoloTarget = -1;
  int mSoloBand = -1;
  float mSoloMix = 0.f;      // 0 = normal output, 1 = solo filter only
  Filter mSolo;
  EqBandSettings mSoloShown {};
};

} // namespace vr::dsp

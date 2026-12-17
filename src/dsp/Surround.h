// VibeReverb - surround output helpers (docs/ARCHITECTURE.md, section 6.3).
//
// * LfeFilter: the LFE channel is a low-passed sum of the main channels,
//   through a 4th-order Linkwitz-Riley low-pass (two Butterworth sections),
//   cut-off adjustable (120 Hz by default).
// * FoldDown: when the host bus has fewer channels than the chosen format,
//   the extra channels are folded in with the ITU-R BS.775 down-mix
//   coefficients: L' = L + 0.707 C + 0.707 Ls, R' = R + 0.707 C + 0.707 Rs,
//   the LFE being left out. In 7.1 the rear and side pairs are first summed
//   at -3 dB each into the 5.1 surround pair.
//
// Channel order: spatial::EOutputChannel (L R C LFE Ls/Lrs Rs/Rrs Lss Rss).
#pragma once

#include "dsp/Biquad.h"
#include "spatial/MicArray.h"

#include <algorithm>
#include <array>

namespace vr::dsp {

/** RBJ low-pass (Q = 0.7071: a Butterworth section). */
inline BiquadCoeffs DesignLowPass(double f0, double q, double fs)
{
  const double w0 = 2. * kPi * f0 / fs;
  const double cw = std::cos(w0);
  const double alpha = std::sin(w0) / (2. * q);
  const double a0 = 1. + alpha;
  BiquadCoeffs c;
  c.b0 = 0.5 * (1. - cw) / a0;
  c.b1 = (1. - cw) / a0;
  c.b2 = 0.5 * (1. - cw) / a0;
  c.a1 = -2. * cw / a0;
  c.a2 = (1. - alpha) / a0;
  return c;
}

/** 4th-order Linkwitz-Riley low-pass for the LFE channel. */
class LfeFilter
{
public:
  void SetCutoff(double hz, double fs)
  {
    if (hz == mHz && fs == mFs)
      return;
    mHz = hz;
    mFs = fs;
    const BiquadCoeffs c = DesignLowPass(std::clamp(hz, 20., 0.45 * fs), 0.70710678, fs);
    for (auto& s : mSections)
      s.SetCoeffs(c);
  }
  void Clear()
  {
    for (auto& s : mSections)
      s.Clear();
  }
  float Process(float x)
  {
    for (auto& s : mSections)
      x = s.Process(x);
    return x;
  }

private:
  std::array<Biquad, 2> mSections {};
  double mHz = -1., mFs = -1.;
};

constexpr float kMinus3dB = 0.70710678f;

/**
 * Folds one frame of a format with `formatChannels` channels (2, 6 or 8) into
 * `busChannels` channels, in place. Channels past busChannels are left undefined.
 */
inline void FoldDown(float* ch, int formatChannels, int busChannels)
{
  using namespace spatial;
  if (busChannels >= formatChannels)
    return;
  if (formatChannels == 8)
  {
    // 7.1 -> 5.1: rear and side pairs into the surround pair.
    ch[kChLs] = kMinus3dB * (ch[kChLs] + ch[kChLss]);
    ch[kChRs] = kMinus3dB * (ch[kChRs] + ch[kChRss]);
    formatChannels = 6;
    if (busChannels >= 6)
      return;
  }
  if (formatChannels == 6)
  {
    // 5.1 -> 2.0, ITU-R BS.775 (LFE omitted).
    const float c = kMinus3dB * ch[kChC];
    ch[kChL] = ch[kChL] + c + kMinus3dB * ch[kChLs];
    ch[kChR] = ch[kChR] + c + kMinus3dB * ch[kChRs];
  }
  if (busChannels == 1)
    ch[0] = kMinus3dB * (ch[kChL] + ch[kChR]);
}

} // namespace vr::dsp

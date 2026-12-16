// VibeReverb - Schroeder all-pass diffuser (Schroeder, 1962).
//
//   v[n] = x[n] + g * v[n - M]
//   y[n] = v[n - M] - g * v[n]
//
// Flat magnitude response; spreads each input sample over time. Used for the
// input diffusion and for the per-channel output all-pass (sections 5.5).
#pragma once

#include "dsp/DelayLine.h"

namespace vr::dsp {

class Allpass
{
public:
  void Prepare(int maxDelaySamples) { mLine.Prepare(maxDelaySamples); }
  void Clear() { mLine.Clear(); }

  void SetDelay(int samples) { mDelay = samples < 1 ? 1 : (samples > mLine.MaxDelay() ? mLine.MaxDelay() : samples); }
  void SetGain(float g) { mGain = g; }

  inline float Process(float x)
  {
    const float delayed = mLine.Read(mDelay);
    const float v = x + mGain * delayed;
    mLine.Write(v);
    return delayed - mGain * v;
  }

private:
  DelayLine mLine;
  int mDelay = 1;
  float mGain = 0.5f;
};

} // namespace vr::dsp

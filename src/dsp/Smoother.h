// VibeReverb - one-pole parameter smoother.
//
// Used for every continuous gain so that automation and mouse moves never click
// (docs/ARCHITECTURE.md, section 8.3). Real-time safe: no allocation, no locks.
#pragma once

#include <cmath>

namespace vr::dsp {

class OnePoleSmoother
{
public:
  /** Sets the time constant. Call from OnReset() when the sample rate changes. */
  void SetTime(double timeMs, double sampleRate)
  {
    const double samples = timeMs * 0.001 * sampleRate;
    mCoeff = samples > 0. ? std::exp(-1. / samples) : 0.;
  }

  /** Jumps to a value with no ramp (use on reset or before the first block). */
  void Reset(double value) { mCurrent = mTarget = value; }

  void SetTarget(double value) { mTarget = value; }

  /** Advances one sample and returns the smoothed value. */
  inline double Process()
  {
    mCurrent = mTarget + mCoeff * (mCurrent - mTarget);
    return mCurrent;
  }

  double GetCurrent() const { return mCurrent; }

private:
  double mCoeff = 0.;
  double mCurrent = 0.;
  double mTarget = 0.;
};

} // namespace vr::dsp

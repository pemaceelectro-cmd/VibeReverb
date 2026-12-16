// VibeReverb - circular delay line with integer and cubic (Lagrange) fractional reads.
//
// Memory is allocated once in Prepare() (never on the audio thread). The buffer
// size is a power of two so that wrapping is a single AND.
#pragma once

#include <algorithm>
#include <vector>

namespace vr::dsp {

class DelayLine
{
public:
  /** Allocates room for delays up to maxDelaySamples (plus interpolation margin). */
  void Prepare(int maxDelaySamples)
  {
    int size = 16;
    while (size < maxDelaySamples + 8)
      size <<= 1;
    mBuffer.assign(static_cast<size_t>(size), 0.f);
    mMask = size - 1;
    mWrite = 0;
  }

  void Clear() { std::fill(mBuffer.begin(), mBuffer.end(), 0.f); }

  /** Largest delay that can be read safely, in samples. */
  int MaxDelay() const { return static_cast<int>(mBuffer.size()) - 8; }

  /** Writes the current sample. Read the delayed samples BEFORE writing. */
  inline void Write(float x)
  {
    mBuffer[static_cast<size_t>(mWrite)] = x;
    mWrite = (mWrite + 1) & mMask;
  }

  /** Sample written `delay` samples ago (delay >= 1). */
  inline float Read(int delay) const
  {
    return mBuffer[static_cast<size_t>((mWrite - delay) & mMask)];
  }

  /**
   * Fractional read with 4-point (3rd-order) Lagrange interpolation.
   * Used for modulated and gliding delays, where all-pass interpolation would
   * produce transients (docs/ARCHITECTURE.md, section 5.4). delay must be >= 2.
   */
  inline float ReadCubic(float delay) const
  {
    const int i = static_cast<int>(delay);
    const float f = delay - static_cast<float>(i);
    const float ym1 = Read(i - 1);
    const float y0 = Read(i);
    const float y1 = Read(i + 1);
    const float y2 = Read(i + 2);
    // Lagrange basis polynomials for the points -1, 0, 1, 2 evaluated at f.
    const float fm1 = f - 1.f;
    const float fm2 = f - 2.f;
    const float fp1 = f + 1.f;
    const float cm1 = -f * fm1 * fm2 * (1.f / 6.f);
    const float c0 = fp1 * fm1 * fm2 * 0.5f;
    const float c1 = -fp1 * f * fm2 * 0.5f;
    const float c2 = fp1 * f * fm1 * (1.f / 6.f);
    return cm1 * ym1 + c0 * y0 + c1 * y1 + c2 * y2;
  }

private:
  std::vector<float> mBuffer;
  int mMask = 0;
  int mWrite = 0;
};

} // namespace vr::dsp

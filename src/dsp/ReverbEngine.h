// VibeReverb - reverb engine: pre-delay, input diffusion, FDN, output all-pass
// and width. Milestone M1 (late reverb). Early reflections arrive in M2.
//
// Independent of iPlug2. Settings may change every block: continuous values are
// smoothed, the attenuation filters are redesigned at most every kDesignInterval
// samples while values move, and changes of FDN order crossfade between two
// network instances (docs/ARCHITECTURE.md, sections 5.2 and 8.3).
#pragma once

#include "dsp/Allpass.h"
#include "dsp/AttenuationEq.h"
#include "dsp/DelayLine.h"
#include "dsp/Fdn.h"

#include <array>
#include <vector>

namespace vr::dsp {

struct ReverbSettings
{
  int order = 16;
  MatrixType matrix = MatrixType::NestedHouseholder;
  BandArray bandFreqs = DefaultBandFreqs();
  BandArray rt60 = DefaultRt60();  // seconds, per band
  double decayScale = 1.;          // multiplies every RT60
  double size = 1.;                // multiplies every FDN delay
  double preDelayMs = 0.;
  double diffusion = 0.6;          // 0..1
  double modRateHz = 0.4;
  double modDepthMs = 0.25;
  double width = 1.;               // 0 = mono, 1 = natural, 2 = extra wide
};

class ReverbEngine
{
public:
  static constexpr double kMaxPreDelayMs = 500.;
  static constexpr int kDesignInterval = 256; // samples between redesigns while values move

  /** Allocates everything for this sample rate. Not real-time safe. */
  void Prepare(double sampleRate);

  /** Silences all internal state and jumps to the current settings. */
  void Reset();

  /** New target settings; applied smoothly by Process(). */
  void SetSettings(const ReverbSettings& settings) { mTarget = settings; }

  /** Renders the wet signal (overwrites wetL/wetR). In-place use is allowed. */
  void Process(const float* inL, const float* inR, float* wetL, float* wetR, int nFrames);

  /** The current filter design (for tests and display). */
  const AttenuationDesign& GetDesign() const { return mDesign; }
  const Fdn& GetActiveFdn() const { return mFdn[mActive]; }

private:
  void ProcessChunk(const float* inL, const float* inR, float* wetL, float* wetR, int n);
  void UpdateSmoothed(int n, bool snap);
  void Redesign(Fdn& fdn);
  void ConfigureFdn(Fdn& fdn, const ReverbSettings& s, bool snap);

  double mFs = 48000.;
  ReverbSettings mTarget;
  ReverbSettings mSmoothed;   // smoothed continuous values
  ReverbSettings mDesigned;   // values used by the last filter design
  AttenuationDesign mDesign;
  int mSamplesSinceDesign = 0;

  // Two FDN instances for click-free order changes.
  std::array<Fdn, 2> mFdn;
  int mActive = 0;
  int mFadeRemaining = 0;
  int mFadeLength = 1;

  DelayLine mPreDelayL, mPreDelayR;
  float mPreDelayCurrent = 0.f; // samples, gliding

  std::array<Allpass, 4> mDiffuseL, mDiffuseR;
  std::array<Allpass, 2> mOutAllpassL, mOutAllpassR;
  float mDiffusionGain = 0.f;
  float mWidth = 1.f;

  // Scratch buffers (allocated in Prepare).
  std::vector<float> mBufL, mBufR, mFadeL, mFadeR;
};

} // namespace vr::dsp

// VibeReverb - reverb engine: pre-delay, early reflections of the room (M2),
// late reverb (FDN, M1), output all-pass and width.
//
//   in -> pre-delay -+-> early reflections (image sources, ORTF pair) ---------------+
//                    |                                                               +-> wet
//                    +-> late delay -> input diffusion -> FDN -> late gain -> all-pass +
//
// The late reverb is calibrated against the room: it starts around the median
// arrival of the order-2 reflections, its delay lines follow the mean free path,
// and its level follows the diffuse-field energy 4 pi c / V of the room
// (docs/ARCHITECTURE.md, sections 3, 4 and 5).
//
// Independent of iPlug2. Settings may change every block: the derived data
// (geometry, reflections, decay times, filter designs) are recomputed at most
// every kDesignInterval samples while values move, continuous values are
// smoothed, and FDN order changes crossfade between two network instances.
#pragma once

#include "acoustics/Room.h"
#include "dsp/Allpass.h"
#include "dsp/AttenuationEq.h"
#include "dsp/DelayLine.h"
#include "dsp/EarlyReflections.h"
#include "dsp/Fdn.h"

#include <array>
#include <vector>

namespace vr::dsp {

struct ReverbSettings
{
  // Late reverb engine
  int order = 16;
  MatrixType matrix = MatrixType::NestedHouseholder;
  double diffusion = 0.6;          // 0..1
  double modRateHz = 0.4;
  double modDepthMs = 0.25;

  // Decay
  BandArray bandFreqs = DefaultBandFreqs();
  acoustics::DecayMode decayMode = acoustics::DecayMode::Physical;
  BandArray rt60 = DefaultRt60();  // manual decay times (seconds)
  BandArray trims = { 1., 1., 1., 1., 1., 1., 1., 1., 1., 1., 1., 1. }; // hybrid mode
  double decayScale = 1.;          // multiplies every decay time

  // Room, positions and materials (room.scale is the "Size" control)
  acoustics::RoomSettings room;
  bool stereoSource = true;        // false: one centre source fed by (L + R) / 2

  // Mix
  double preDelayMs = 0.;
  double earlyGain = 1.;           // linear
  double lateGain = 1.;            // linear
  double spatialization = 0.;      // 0 = normalized propagation, 1 = fully spatialized
  double width = 1.;               // 0 = mono, 1 = natural, 2 = extra wide
};

class ReverbEngine
{
public:
  static constexpr double kMaxPreDelayMs = 500.;
  static constexpr double kMaxEarlyDelayS = 1.2;  // longest order-2 path (largest room)
  static constexpr double kMaxLateDelayS = 1.;
  static constexpr int kDesignInterval = 256;     // samples between redesigns while values move

  /** Allocates everything for this sample rate. Not real-time safe. */
  void Prepare(double sampleRate);

  /** Silences all internal state and jumps to the current settings. */
  void Reset();

  /** New target settings; applied smoothly by Process(). */
  void SetSettings(const ReverbSettings& settings);

  /** Renders the wet signal (overwrites wetL/wetR). In-place use is allowed. */
  void Process(const float* inL, const float* inR, float* wetL, float* wetR, int nFrames);

  /** The current filter design and derived data (for tests and display). */
  const AttenuationDesign& GetDesign() const { return mDesign; }
  const Fdn& GetActiveFdn() const { return mFdn[mActive]; }
  const EarlyReflections& GetEarly() const { return mEarly; }
  const EarlyInfo& GetEarlyInfo() const { return mEarlyInfo; }
  /** Decay time per band that the late reverb is heading for. */
  const BandArray& GetTargetRt60() const { return mDerived.rt60; }
  double GetLateGain() const { return mDerived.lateGain; }
  double GetLateDelaySamples() const { return mDerived.lateDelay; }

  /** Renders only the early or only the late part (for the tests). */
  void SetPartsEnabled(bool early, bool late) { mEarlyOn = early; mLateOn = late; }

private:
  /** Values computed from the settings that the audio processing follows. */
  struct Derived
  {
    BandArray freqs {};      // sanitized band frequencies
    BandArray rt60 {};       // effective decay time per band
    double fdnSize = 1.;     // FDN delay multiplier (from the mean free path)
    double lateDelay = 0.;   // samples
    double lateGain = 0.;    // linear, includes the room calibration and the Late level
    double earlyGain = 1.;
    double diffusion = 0.6, width = 1., modDepthMs = 0.25;
  };

  void ProcessChunk(const float* inL, const float* inR, float* wetL, float* wetR, int n);
  void UpdateDerived(bool snap);
  void UpdateSmoothed(int n, bool snap);
  void Redesign(Fdn& fdn);
  void ConfigureFdn(Fdn& fdn, bool snap);

  double mFs = 48000.;
  ReverbSettings mTarget;
  bool mTargetChanged = true;
  int mSamplesSinceDerived = 0;

  Derived mDerived;   // targets computed from mTarget
  Derived mSmoothed;  // smoothed values used by the processing
  Derived mDesigned;  // values of the last attenuation design
  int mOrder = 16;    // order of the active network
  AttenuationDesign mDesign;
  int mSamplesSinceDesign = 0;

  // Early reflections
  EarlyReflections mEarly;
  EarlyInfo mEarlyInfo;
  float mEarlyGain = 1.f;

  // Two FDN instances for click-free order changes.
  std::array<Fdn, 2> mFdn;
  int mActive = 0;
  int mFadeRemaining = 0;
  int mFadeLength = 1;

  DelayLine mPreDelayL, mPreDelayR;
  float mPreDelayCurrent = 0.f;  // samples, gliding
  DelayLine mLateDelayL, mLateDelayR;
  float mLateDelayCurrent = 0.f; // samples, gliding
  float mLateGain = 0.f;

  std::array<Allpass, 4> mDiffuseL, mDiffuseR;
  std::array<Allpass, 2> mOutAllpassL, mOutAllpassR;
  float mDiffusionGain = 0.f;
  float mWidth = 1.f;
  bool mEarlyOn = true, mLateOn = true;

  // Scratch buffers (allocated in Prepare).
  std::vector<float> mPreL, mPreR, mBufL, mBufR, mFadeL, mFadeR, mEarlyL, mEarlyR;
};

} // namespace vr::dsp

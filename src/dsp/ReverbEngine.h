// VibeReverb - reverb engine: direct sound and early reflections of the room
// picked up by a microphone array (M2, M3), late reverb (FDN, M1), output
// all-pass, inter-capsule coherence and width.
//
//   in ---------------------> direct sound, per capsule -----------------------> capsules -> L/R -> dry
//    \-> pre-delay -+-> early reflections (image sources), per capsule ---------+
//                   |                                                           +-> capsules -> L/R -> width -> wet
//                   +-> late delay -> diffusion -> FDN (3 decorrelated outputs)  |
//                   |    -> late gain -+-> all-pass -> coherence mix (2 bands) --+
//                   +-> early diffuse field (taps) -+
//
// The early diffuse field (EarlyDiffuse.h) is the scattered energy of the room:
// it starts at the direct sound, grows with the number of reflections, and fades
// out while the FDN builds up. It shares the FDN's output path (one signal per
// decorrelated late channel), so it gets the same coherence between capsules.
//
// Each capsule of the array gets the direct sound and the image sources with
// its own delay and pattern gain, and one diffuse late signal whose coherence
// with the other capsules follows the array geometry (spaced omnis decorrelate
// above a frequency set by their spacing; coincident capsules stay partly
// coherent at every frequency). The capsules are then mixed to left and right
// by the array (pairs, Decca tree centre, Mid-Side decoding).
//
// Output formats (M6): the capsules are mixed to up to 8 output channels
// (stereo, 5.1, 7.1 or binaural, spatial/MicArray.h). A binaural ear sums its
// high part directly and the difference (low - high) through a one-pole
// low-pass at 2c/a (the Brown and Duda head-shadow filter). Width works on the
// left/right pairs (L/R, Ls/Rs, Lss/Rss).
//
// The late reverb is calibrated against the room: it starts around the median
// arrival of the order-2 reflections, its delay lines follow the mean free path,
// and its level follows the diffuse-field energy 4 pi c / V of the room
// (docs/ARCHITECTURE.md, sections 3, 4 and 5).
//
// Independent of iPlug2. Settings may change every block: the derived data
// (geometry, reflections, decay times, filter designs) are recomputed at most
// every kDesignIntervalS while values move, continuous values are smoothed, and
// FDN order changes crossfade between two network instances. Only what a change
// affects is recomputed: a level or the width touches no geometry, a decay time
// no reflection. With EnableDesignWorker(), the heavy filter designs (FDN
// attenuation filters, reflection class filters) are made on a worker thread
// (DesignWorker.h) instead of the audio thread.
#pragma once

#include "acoustics/Room.h"
#include "dsp/Allpass.h"
#include "dsp/AttenuationEq.h"
#include "dsp/DesignWorker.h"
#include "dsp/DelayLine.h"
#include "dsp/EarlyDiffuse.h"
#include "dsp/EarlyReflections.h"
#include "dsp/Fdn.h"
#include "spatial/MicArray.h"

#include <array>
#include <memory>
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
  double matrixModRateHz = 2.0;    // time-varying matrix: rotation rate
  double matrixModRad = 1.2;       // time-varying matrix: rotation depth (0 = fixed matrix)
  double lineAllpassGain = 0.3;    // all-pass in each FDN line (0 = plain delay)

  // Decay
  BandArray bandFreqs = DefaultBandFreqs();
  acoustics::DecayMode decayMode = acoustics::DecayMode::Physical;
  BandArray rt60 = DefaultRt60();  // manual decay times (seconds)
  BandArray trims = { 1., 1., 1., 1., 1., 1., 1., 1., 1., 1., 1., 1. }; // hybrid mode
  double decayScale = 1.;          // multiplies every decay time

  // Room, positions and materials (room.scale is the "Size" control)
  acoustics::RoomSettings room;
  bool stereoSource = true;        // false: one centre source fed by (L + R) / 2

  // Microphone array at the listening point
  spatial::ArraySettings mics;

  // Mix
  double preDelayMs = 0.;
  double earlyGain = 1.;           // linear
  double lateGain = 1.;            // linear
  double scattering = 0.2;         // early diffuse field: scattering coefficient of the surfaces, 0..1 (0 = off)
  double diffuseGain = 1.;         // early diffuse field level, linear
  double spatialization = 0.;      // 0 = normalized propagation, 1 = fully spatialized
  double width = 1.;               // 0 = mono, 1 = natural, 2 = extra wide
};

class ReverbEngine
{
public:
  static constexpr double kMaxPreDelayMs = 500.;
  static constexpr double kMaxEarlyDelayS = 1.2;  // longest order-2 path (largest room)
  static constexpr double kMaxLateDelayS = 1.;
  // Time between recomputations while values move: 256 samples at 48 kHz, the
  // same time at every sample rate (so that 96 kHz does not cost twice as much).
  static constexpr double kDesignIntervalS = 256. / 48000.;

  /** Allocates everything for this sample rate. Not real-time safe. */
  void Prepare(double sampleRate);

  /** Silences all internal state and jumps to the current settings. */
  void Reset();

  /** New target settings; applied smoothly by Process(). */
  void SetSettings(const ReverbSettings& settings);

  /**
   * Starts a worker thread for the filter designs (DesignWorker.h). Not real-time
   * safe: call it once, outside the audio thread. Without it, or while
   * SetUseDesignWorker(false), the designs are made on the calling thread, and
   * a render does not depend on thread timing (tests, offline bounce).
   */
  void EnableDesignWorker();
  /** Uses the worker (if enabled) or not, from the next block. Real-time safe. */
  void SetUseDesignWorker(bool use);
  bool UsesDesignWorker() const { return mUseWorker && mWorker != nullptr; }

  /** Counts of the expensive steps on the audio thread (for the tests and the benchmark). */
  struct Stats
  {
    unsigned derivedUpdates = 0;  // UpdateDerived calls
    unsigned earlyConfigures = 0; // geometry: image sources, taps (EarlyReflections::Configure)
    unsigned fdnDesigns = 0;      // FDN attenuation designs made here
    unsigned fdnRequests = 0;     // FDN attenuation designs sent to the worker
    unsigned classRequests = 0;   // class-filter designs sent to the worker
  };
  const Stats& GetStats() const { return mStats; }
  /** Designs the worker has finished (0 without one; for the tests). */
  unsigned WorkerDesignCount() const { return mWorker ? mWorker->DesignCount() : 0; }

  /** Renders the wet signal, first two output channels (overwrites wetL/wetR). In-place use is allowed. */
  void Process(const float* inL, const float* inR, float* wetL, float* wetR, int nFrames)
  {
    Process(inL, inR, wetL, wetR, nullptr, nullptr, nFrames);
  }

  /** Renders the wet signal and the spatialized direct sound (dry), first two output channels. */
  void Process(const float* inL, const float* inR, float* wetL, float* wetR, float* dryL, float* dryR, int nFrames)
  {
    float* wet[spatial::kNumOutputs] = { wetL, wetR };
    float* dry[spatial::kNumOutputs] = { dryL, dryR };
    Process(inL, inR, wet, dryL && dryR ? dry : nullptr, nFrames);
  }

  /**
   * Renders the wet signal and the direct sound into up to kNumOutputs channels
   * (spatial::EOutputChannel order). A null channel pointer is skipped; dry may be
   * null (the direct sound is then not rendered). Overwrites the outputs.
   */
  void Process(const float* inL, const float* inR, float* const* wet, float* const* dry, int nFrames);

  /** The current filter design and derived data (for tests and display). */
  const AttenuationDesign& GetDesign() const { return mDesign; }
  const Fdn& GetActiveFdn() const { return mFdn[mActive]; }
  const EarlyReflections& GetEarly() const { return mEarly; }
  const EarlyInfo& GetEarlyInfo() const { return mEarlyInfo; }
  /** Decay time per band that the late reverb is heading for. */
  const BandArray& GetTargetRt60() const { return mDerived.rt60; }
  double GetLateGain() const { return mDerived.lateGain; }
  double GetLateDelaySamples() const { return mDerived.lateDelay; }
  /** Late-field coherence target between two capsules, below and above the crossover. */
  double GetLateCoherence(int a, int b, bool high) const { return high ? mCohHigh[a][b] : mCohLow[a][b]; }
  double GetCrossoverHz() const { return mDerived.crossoverHz; }

  /** The early diffuse field, and its current envelope (for tests and display). */
  const EarlyDiffuse& GetDiffuse() const { return mDiffuse; }
  const DiffuseEnvelope& GetDiffuseEnvelope() const { return mDerived.diffuse; }

  /**
   * Renders only some parts (for the tests). The early diffuse field follows
   * both by default: on only when the early reflections and the late reverb are.
   */
  void SetPartsEnabled(bool early, bool late) { SetPartsEnabled(early, late, early && late); }
  void SetPartsEnabled(bool early, bool late, bool diffuse) { mEarlyOn = early; mLateOn = late; mDiffuseOn = diffuse; }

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
    double crossoverHz = 500.; // coherence crossover
    // Capsule mixes: late-field matrices (FDN output -> capsule, low and high band,
    // diffuse sensitivity included) and capsule -> output gains.
    double lateLow[kMaxCapsules][kMaxCapsules] {};
    double lateHigh[kMaxCapsules][kMaxCapsules] {};
    double mix[spatial::kNumOutputs][kMaxCapsules] {};
    double mixLp[spatial::kNumOutputs][kMaxCapsules] {};
    double shadowHz = 1248.;  // corner of the head-shadow low-pass (2c / a)
    double midRt = 1.;        // mid-band decay time (bands 5 to 9, geometric mean)
    DiffuseEnvelope diffuse;  // early diffuse field
    double lateStartS = 0.;   // time the sound has spent in the room when the FDN takes over (all-pass spread included)
    double diffuseCentroidS = 0.; // energy centroid of the early diffuse field (physical time)
  };

  void ProcessChunk(const float* inL, const float* inR, float* const* wet, float* const* dry, int pos, int n);
  void UpdateLateMatrices(const MicArray& array, double speedOfSound);
  // What a settings change affects (SetSettings), most expensive first. Each
  // includes the ones below it.
  enum : unsigned
  {
    kChangeGeometry = 1, // room, positions, array, band frequencies: image sources, taps, matrices
    kChangeDecay = 2,    // decay times: RT60 per band, late level
    kChangeLate = 4,     // late and diffuse levels, input diffusion: late gain, diffuse envelope
    kChangeMix = 8,      // early level, width, modulation depth: plain values
    kChangeAll = 15
  };
  static unsigned Changes(const ReverbSettings& a, const ReverbSettings& b);
  void UpdateDerived(unsigned changes, bool snap);
  void RequestRedesign(Fdn& fdn);
  void PostClassTargets();
  void ReceiveDesigns();
  void UpdateSmoothed(int n, bool snap);
  void Redesign(Fdn& fdn);
  void ConfigureFdn(Fdn& fdn, bool snap);

  double mFs = 48000.;
  ReverbSettings mTarget;
  unsigned mChanges = kChangeAll; // parts of the derived data waiting for an update
  int mSamplesSinceDerived = 0;
  int mDesignInterval = 256;      // kDesignIntervalS in samples

  // Room values kept from the last geometry update, for the cheaper updates.
  struct RoomCache
  {
    double volume = 1., meanFreePath = 1., speedOfSound = 343., sourcePower = 1.;
  };
  RoomCache mRoom;

  // Worker thread for the filter designs.
  std::unique_ptr<DesignWorker> mWorker;
  bool mUseWorker = true;
  unsigned mEpoch = 0;             // incremented when results in flight become invalid
  unsigned mFdnRequestId = 0, mFdnAppliedId = 0;
  unsigned mClassRequestId = 0, mClassAppliedId = 0;
  bool mForceRedesign = false;     // an FDN design was lost when the worker was turned off
  Stats mStats;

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
  std::array<std::array<Allpass, 2>, kMaxCapsules> mOutAllpass;
  float mDiffusionGain = 0.f;
  float mWidth = 1.f;
  bool mEarlyOn = true, mLateOn = true, mDiffuseOn = true;
  int mLateChannels = 2; // late channels processed by the previous chunk

  // Early diffuse field: its taps read the FDN's input before the late delay.
  EarlyDiffuse mDiffuse;
  // Colour of the FDN's input: the decay per band during the time before the FDN,
  // whose lines only attenuate the sound from its input on (the late gain holds the
  // mid-band part). Follows the same updates as the spectrum of the diffuse field.
  std::array<std::array<Biquad, kEqSections>, 2> mLateEq;
  float mLateEqGain = 1.f;
  double mLateColourS = 0.;             // lateStartS of the current colour
  bool mDiffuseSpectrumDirty = true;
  double mDiffuseSpectrumCentroid = 0.; // centroid of the current spectrum
  int mSamplesSinceDiffuseSpectrum = 0;
  void UpdateDiffuseSpectrum();

  // Late-field coherence and capsule mixes (current values, ramped per chunk).
  float mLateLow[kMaxCapsules][kMaxCapsules] {};
  float mLateHigh[kMaxCapsules][kMaxCapsules] {};
  float mMix[spatial::kNumOutputs][kMaxCapsules] {};
  float mMixLp[spatial::kNumOutputs][kMaxCapsules] {};
  float mShadowCoef = 0.f;
  float mShadowWet[spatial::kNumOutputs] {};  // head-shadow low-pass states
  float mShadowDry[spatial::kNumOutputs] {};
  float mCrossoverCoef = 0.f;
  std::array<float, kMaxCapsules> mCrossoverState {};
  double mCohLow[kMaxCapsules][kMaxCapsules] {};  // target coherences (for tests and display)
  double mCohHigh[kMaxCapsules][kMaxCapsules] {};

  // Scratch buffers (allocated in Prepare).
  std::vector<float> mPreL, mPreR, mBufL, mBufR, mDiffInL, mDiffInR;
  std::array<std::vector<float>, kMaxCapsules> mLate, mFade, mEarlyCap, mDirectCap, mDiffOut;
};

} // namespace vr::dsp

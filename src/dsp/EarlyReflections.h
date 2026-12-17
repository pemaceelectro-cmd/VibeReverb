// VibeReverb - early reflections of a shoebox room (docs/ARCHITECTURE.md, section 4.4).
//
// Each source (left and right of a stereo input, or one centre source for a
// mono input) has 24 image sources (orders 1 and 2). Every image reaches every
// microphone capsule of the array (spatial/MicArray.h) as one tap of a multi-tap delay:
//     delay = distance / c,   gain = (1 / distance) x capsule pattern at the arrival angle
// Taps of the same reflection class (W, C, F, WW, WC, WF, CF) are summed into one
// bus per capsule, and each bus is filtered once by the class filter (surface
// absorption and air absorption, see ReflectionEq.h). The cost is therefore
// 7 small filters per capsule, whatever the number of images.
//
// The direct sound (the "dry" signal, section 3) is rendered the same way, from
// the input before the pre-delay: one tap per source and capsule, filtered by
// the air absorption of the direct path (scaled by the spatialization amount).
//
// Moving the room, the source or the listener is smooth: tap delays glide
// (up to 1/2 sample per sample) and gains ramp; a larger jump crossfades
// between the old and the new tap position within one chunk.
//
// Real-time safe after Prepare(). Configure() does the geometry and the filter
// design (a few microseconds) and is called by the engine at most every 256 samples.
#pragma once

#include "acoustics/ImageSources.h"
#include "acoustics/Room.h"
#include "dsp/Biquad.h"
#include "dsp/DelayLine.h"
#include "dsp/ReflectionEq.h"
#include "spatial/MicArray.h"

#include <array>

namespace vr::dsp {

using spatial::Capsule;
using spatial::kMaxCapsules;
using spatial::MicArray;

constexpr int kNumSources = 2;

/** Values derived from the room that the late reverb needs too. */
struct EarlyInfo
{
  double commonDelayS = 0.;   // propagation delay removed by the spatialization setting
  double commonGain = 1.;     // multiplies every 1/r gain: removes the common distance (and pattern) loss
  double mixingTimeS = 0.;    // median arrival time of the order-2 reflections (absolute)
  double directDistance = 1.; // shortest source-to-capsule distance (m)
};

class EarlyReflections
{
public:
  /** Allocates the source delay lines for delays up to maxDelayS seconds. */
  void Prepare(double sampleRate, double maxDelayS);
  void Clear();

  /**
   * Computes the taps and the class filters for a room.
   * freqs: sanitized band frequencies. spatialization: 0 (normalized) to 1 (fully spatialized).
   * snap: jump to the new taps at once (after a reset).
   */
  EarlyInfo Configure(const acoustics::RoomSettings& room, const BandArray& freqs, bool stereoSource,
                      double spatialization, const spatial::ArraySettings& mics, bool snap);

  /**
   * Renders, per capsule, the reflections of the sources fed by preL/preR (after the
   * pre-delay) into early[c], and the direct sound of rawL/rawR (before the pre-delay)
   * into direct[c] (skipped when direct is null). Overwrites the outputs. n <= kMaxChunk.
   */
  void Process(const float* rawL, const float* rawR, const float* preL, const float* preR,
               float* const* early, float* const* direct, int n);

  /** The array the taps were computed for (listener position and yaw included). */
  const MicArray& GetArray() const { return mArray; }

  static constexpr int kMaxChunk = 64;
  static constexpr int kTapsPerSource = acoustics::kNumImages * kMaxCapsules;

  /** Tap data, for the tests. */
  struct Tap
  {
    float delay = 1.f;       // samples (current); image taps >= 1, direct taps >= 0
    float targetDelay = 1.f;
    float gain = 0.f;        // current
    float targetGain = 0.f;
    int cls = 0;
    int capsule = 0;
  };
  const Tap& GetTap(int source, int index) const { return mTaps[source][index]; }
  const Tap& GetDirectTap(int source, int capsule) const { return mDirectTaps[source][capsule]; }
  const ReflectionEqDesign& GetClassDesign(int cls) const { return mDesigns[cls]; }

private:
  double mFs = 48000.;
  float mMaxDelay = 0.f;
  std::array<DelayLine, kNumSources> mSourceLines;  // after the pre-delay
  std::array<DelayLine, kNumSources> mDirectLines;  // before the pre-delay
  std::array<std::array<Tap, kTapsPerSource>, kNumSources> mTaps {};
  std::array<std::array<Tap, kMaxCapsules>, kNumSources> mDirectTaps {};
  bool mStereo = true;
  MicArray mArray;
  int mLiveCapsules = 2; // capsules with taps still sounding (old and new array during a change)

  // Air absorption of the direct path, one cascade per capsule.
  ReflectionEqDesign mDirectDesign {};
  bool mDirectFiltered = false;
  float mDirectGain = 1.f;
  std::array<std::array<Biquad, kReflSections>, kMaxCapsules> mDirectFilters {};

  void RenderTap(DelayLine& line, Tap& tap, float* bus, int n);
  /** Direct taps may be shorter than one sample (no latency in normalized mode). */
  void RenderShortTap(DelayLine& line, Tap& tap, float* bus, int n);

  std::array<ReflectionEqDesign, acoustics::kNumReflectionClasses> mDesigns {};
  // Class filters: one cascade per class and capsule.
  std::array<std::array<std::array<Biquad, kReflSections>, kMaxCapsules>, acoustics::kNumReflectionClasses> mFilters {};
  std::array<float, acoustics::kNumReflectionClasses> mClassGain {};

  // Class buses (one chunk).
  float mBus[acoustics::kNumReflectionClasses][kMaxCapsules][kMaxChunk] {};
};

} // namespace vr::dsp

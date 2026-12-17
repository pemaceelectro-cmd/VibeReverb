// VibeReverb - early reflections of a shoebox room (docs/ARCHITECTURE.md, section 4.4).
//
// Each source (left and right of a stereo input, or one centre source for a
// mono input) has 24 image sources (orders 1 and 2). Every image reaches every
// microphone capsule as one tap of a multi-tap delay:
//     delay = distance / c,   gain = (1 / distance) x capsule pattern at the arrival angle
// Taps of the same reflection class (W, C, F, WW, WC, WF, CF) are summed into one
// bus per capsule, and each bus is filtered once by the class filter (surface
// absorption and air absorption, see ReflectionEq.h). The cost is therefore
// 7 small filters per capsule, whatever the number of images.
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

#include <array>

namespace vr::dsp {

/** A microphone capsule: position, pointing direction and first-order polar pattern. */
struct Capsule
{
  acoustics::Vec3 position;
  acoustics::Vec3 axis { 0., -1., 0. };
  double pattern = 0.5; // gain = pattern + (1 - pattern) cos(angle): 1 omni, 0.5 cardioid, 0 figure-8

  double GainFor(const acoustics::Vec3& arrivalDirection) const
  {
    return pattern + (1. - pattern) * axis.Dot(arrivalDirection);
  }
  /** Share of a diffuse field's energy picked up by this pattern (1 for omni, 1/3 for cardioid). */
  double DiffuseEnergy() const { return pattern * pattern + (1. - pattern) * (1. - pattern) / 3.; }
};

constexpr int kNumCapsules = 2; // stereo in M2; the arrays of M3 add more
constexpr int kNumSources = 2;

/** The stereo pickup used until M3: an ORTF pair (cardioids 17 cm apart, +/-55 degrees). */
std::array<Capsule, kNumCapsules> MakeOrtfPair(const acoustics::Vec3& listener, double yawDeg);

/** Values derived from the room that the late reverb needs too. */
struct EarlyInfo
{
  double commonDelayS = 0.;   // propagation delay removed by the spatialization setting
  double commonGain = 1.;     // distance gain removed by the spatialization setting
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
                      double spatialization, bool snap);

  /** Renders the reflections of sources fed by inL/inR (overwrites outL/outR). n <= kMaxChunk. */
  void Process(const float* inL, const float* inR, float* outL, float* outR, int n);

  static constexpr int kMaxChunk = 64;
  static constexpr int kTapsPerSource = acoustics::kNumImages * kNumCapsules;

  /** Tap data, for the tests. */
  struct Tap
  {
    float delay = 1.f;       // samples (current)
    float targetDelay = 1.f;
    float gain = 0.f;        // current
    float targetGain = 0.f;
    int cls = 0;
    int capsule = 0;
  };
  const Tap& GetTap(int source, int index) const { return mTaps[source][index]; }
  const ReflectionEqDesign& GetClassDesign(int cls) const { return mDesigns[cls]; }

private:
  double mFs = 48000.;
  float mMaxDelay = 0.f;
  std::array<DelayLine, kNumSources> mSourceLines;
  std::array<std::array<Tap, kTapsPerSource>, kNumSources> mTaps {};
  bool mStereo = true;

  std::array<ReflectionEqDesign, acoustics::kNumReflectionClasses> mDesigns {};
  // Class filters: one cascade per class and capsule.
  std::array<std::array<std::array<Biquad, kReflSections>, kNumCapsules>, acoustics::kNumReflectionClasses> mFilters {};
  std::array<float, acoustics::kNumReflectionClasses> mClassGain {};

  // Class buses (one chunk).
  float mBus[acoustics::kNumReflectionClasses][kNumCapsules][kMaxChunk] {};
};

} // namespace vr::dsp

// VibeReverb - early reflections of a shoebox room (docs/ARCHITECTURE.md, section 4.4).
//
// Each source (left and right of a stereo input, or one centre source for a
// mono input) has its image sources of orders 1 and 2: 24 in a shoebox, up to
// 64 (the closest valid ones) in a polygonal room (acoustics/Polygon.h). Every image reaches every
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
// Binaural (M6, section 6.4): ear "capsules" take their delay from the
// spherical-head path (see MicArray.h). The direct sound and the first-order
// images also get, per ear, an optional shoulder/torso echo (fed to the
// low-passed part of the ear) and 5 optional pinna echoes (Brown and Duda,
// 1998), each one more tap of the same bus.
//
// Moving the room, the source or the listener is smooth: tap delays glide
// (up to 1/2 sample per sample) and gains ramp; a larger jump crossfades
// between the old and the new tap position within one chunk.
//
// Real-time safe after Prepare(). Configure() does the geometry (a few tens of
// microseconds) and the class-filter designs (about 0.2 ms for the seven classes);
// the designs can be left to another thread (SetDeferClassDesigns). The engine
// calls it at most every ReverbEngine::kDesignIntervalS while values move.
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
   * snap: jump to the new taps at once (after a reset). scattering: share of the energy
   * that each reflection scatters (rendered by EarlyDiffuse): the specular images keep
   * (1 - scattering)^order of their energy.
   */
  EarlyInfo Configure(const acoustics::RoomSettings& room, const BandArray& freqs, bool stereoSource,
                      double spatialization, const spatial::ArraySettings& mics, bool snap, double scattering = 0.);

  /**
   * Renders, per capsule, the reflections of the sources fed by preL/preR (after the
   * pre-delay) into early[c], and the direct sound of rawL/rawR (before the pre-delay)
   * into direct[c] (skipped when direct is null). Overwrites the outputs. n <= kMaxChunk.
   */
  void Process(const float* rawL, const float* rawR, const float* preL, const float* preR,
               float* const* early, float* const* direct, int n);

  /** Designs of the seven class filters, and the targets they are made from. */
  using ClassDesigns = std::array<ReflectionEqDesign, acoustics::kNumReflectionClasses>;
  struct ClassTargets
  {
    BandArray freqs {};                                          // sanitized band frequencies
    std::array<BandArray, acoustics::kNumReflectionClasses> db {}; // target magnitude of each class (dB)
  };
  /** Designs the class filters for a set of targets (any thread). */
  static void DesignClasses(const ClassTargets& targets, double fs, ClassDesigns& out);

  /**
   * When deferred, Configure() (except a snap) only computes the targets of the
   * class filters; the caller takes them with TakeClassTargets(), designs them
   * (on another thread) and loads the result with SetClassDesigns().
   */
  void SetDeferClassDesigns(bool defer) { mDeferDesigns = defer; }
  /** The targets of the latest Configure() not designed yet (true once per new set). */
  bool TakeClassTargets(ClassTargets& out);
  /** Loads new class designs; Process() crossfades to them over kRampS. */
  void SetClassDesigns(const ClassDesigns& designs);

  /** Capsules still processed: the current array, plus any of a previous one still sounding. */
  int LiveCapsules() const { return mLiveCapsules; }

  /** The array the taps were computed for (listener position and yaw included). */
  const MicArray& GetArray() const { return mArray; }

  static constexpr int kMaxChunk = 64;
  static constexpr int kTapsPerSource = acoustics::kMaxImages * kMaxCapsules;
  // Binaural extras: for the direct sound and the 6 first-order images, per ear:
  // one torso echo and 5 pinna echoes in both parts of the ear.
  static constexpr int kHeadSources = 7;
  static constexpr int kPinnaEchoes = 5;
  static constexpr int kHeadTapsPerEar = 1 + 2 * kPinnaEchoes;
  static constexpr int kHeadTaps = kHeadSources * 2 * kHeadTapsPerEar;

  /** Tap data, for the tests. */
  struct Tap
  {
    // A change of delay or gain is a ramp of kRampS seconds from (delay, gain) to
    // (targetDelay, targetGain): a glide for small delay changes, a crossfade between
    // the two positions for larger ones. A request arriving during a ramp waits in
    // (nextDelay, nextGain) until the ramp ends.
    float delay = 1.f;       // samples; image taps >= 1, direct taps >= 0
    float gain = 0.f;
    float targetDelay = 1.f;
    float targetGain = 0.f;
    float nextDelay = 1.f;
    float nextGain = 0.f;
    float progress = 1.f;    // 0..1 along the ramp (1 = steady)
    bool crossfade = false;
    int cls = 0;             // reflection class; -1: a head tap of the direct sound
    int nextCls = 0;         // class requested by Configure(), taken once the tap is silent
    int capsule = 0;
  };
  static constexpr double kRampS = 0.006;
  const Tap& GetTap(int source, int index) const { return mTaps[source][index]; }
  const Tap& GetDirectTap(int source, int capsule) const { return mDirectTaps[source][capsule]; }
  const Tap& GetHeadTap(int source, int index) const { return mHeadTaps[source][index]; }
  const ReflectionEqDesign& GetClassDesign(int cls) const { return mDesigns[cls]; }

private:
  double mFs = 48000.;
  float mMaxDelay = 0.f;
  std::array<DelayLine, kNumSources> mSourceLines;  // after the pre-delay
  std::array<DelayLine, kNumSources> mDirectLines;  // before the pre-delay
  std::array<std::array<Tap, kTapsPerSource>, kNumSources> mTaps {};
  std::array<std::array<Tap, kMaxCapsules>, kNumSources> mDirectTaps {};
  std::array<std::array<Tap, kHeadTaps>, kNumSources> mHeadTaps {};
  bool mStereo = true;
  MicArray mArray;
  // Image key held by each tap slot (-1: free), so that an image keeps its slot
  // (and its delay glides) while the room or the positions move.
  std::array<std::array<int, acoustics::kMaxImages>, kNumSources> mSlotKey {};
  std::array<int, kNumSources> mSlotsInUse { 0, 0 };  // slots that may sound (the others are silent)
  int mHeadChunks = 0;                                // chunks to keep rendering head taps after leaving binaural
  void AssignSlots(int source, const acoustics::ImageList& list, int* slotOf);
  int mLiveCapsules = 2; // capsules with taps still sounding (old and new array during a change)

  // Air absorption of the direct path, one cascade per capsule.
  // A new design crossfades from the previous filters over kRampS (two sets, A and B).
  using DirectChain = std::array<Biquad, kReflSections>;
  std::array<std::array<DirectChain, kMaxCapsules>, 2> mDirectFilters {};
  std::array<float, 2> mDirectGain { 1.f, 1.f };
  std::array<BandArray, 2> mDirectDb {};     // target of each set
  BandArray mDirectPending {};               // latest requested target
  int mDirectActive = 0;
  float mDirectFade = 1.f;                   // 0..1 progress of the crossfade to the active set
  void SetDirectDesign(int set, const BandArray& targetDb, const BandArray& freqs);
  BandArray mFreqs {};

  /** Adds a tap to a bus. Direct taps may be shorter than one sample (no latency in normalized mode). */
  void RenderTap(DelayLine& line, Tap& tap, float* bus, int n);
  /** Starts the tap's next ramp if the current one has ended (a class change fades out first). */
  void StartRamp(Tap& tap) const;
  float mRampStep = 1.f / 288.f; // progress per sample
  float mGlideMax = 36.f;        // samples: larger delay changes crossfade

  ClassDesigns mDesigns {};
  bool mDeferDesigns = false;
  ClassTargets mClassTargets {};
  bool mClassTargetsReady = false;
  // Class filters: one cascade per class and capsule ("chain" k * classes + class),
  // run four chains at a time with SSE (the chains are independent, so the
  // recursion of one does not wait for another).
  static constexpr int kChains = acoustics::kNumReflectionClasses * kMaxCapsules;
  static constexpr int kGroups = (kChains + 3) / 4;
  struct alignas(16) FilterGroup
  {
    float b0[kReflSections][4], b1[kReflSections][4], b2[kReflSections][4], a1[kReflSections][4], a2[kReflSections][4];
    float z1[kReflSections][4], z2[kReflSections][4];
  };
  // Two banks (A and B): a new design crossfades from the previous one over kRampS.
  std::array<std::array<FilterGroup, kGroups>, 2> mBank {};
  std::array<std::array<float, acoustics::kNumReflectionClasses>, 2> mClassGain {};
  int mBankActive = 0;
  float mBankFade = 1.f;      // 0..1 progress of the crossfade to the active bank
  bool mBankPending = false;  // mDesigns changed since the active bank was loaded
  void LoadClassBank(int set);
  void SetChainCoeffs(int set, int chain, const ReflectionEqDesign& design);
  void ClearChain(int chain);
  void ProcessClassFilters(float* const* early, int nCaps, int n);
  void ProcessClassBank(int set, float* const* early, int nCaps, int n, float f0, float step);

  // Class buses (one chunk).
  float mBus[acoustics::kNumReflectionClasses][kMaxCapsules][kMaxChunk] {};
};

} // namespace vr::dsp

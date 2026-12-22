// VibeReverb - early diffuse field (docs/ARCHITECTURE.md, section 5.7).
//
// The image sources of orders 1 and 2 are the specular part of the early
// response. Real surfaces also scatter: at every reflection a fraction s of the
// energy (the scattering coefficient) leaves in random directions, and after n
// reflections the scattered share of the field is 1 - (1 - s)^n (Kuttruff,
// "Room Acoustics", chapter on diffuse reflections). The specular reflections of
// order 3 and up are not rendered as images either, although many of them arrive
// before the late reverb (the FDN) has built up. Both are rendered here, as one
// diffuse field: whatever the images leave out of the energy of the room.
//
// It is rendered here by a sparse tapped delay line (Schroeder 1962, Moorer 1979):
// fixed taps with random signs and random spacing, whose gains follow the energy
// envelope of the scattered field
//
//   E(t) = E0 * exp(-13.8 t / T_mid) * (1 - sum_{k=0..2} P_k(n) (1 - s)^k) * W(t)   per sample,
//   P_k(n) = exp(-n) n^k / k!,   n(t) = t c / l_mean,
//
// P_k being the share of the paths that have met k surfaces at time t after the
// emission (Poisson-distributed around the mean n), and the sum the specular energy
// of the direct sound and of the orders 1 and 2.
// E0 = 4 pi c / (V fs) being the diffuse-field energy of the room for a source of
// unit level at 1 m (the same calibration as the late reverb). W(t) is a cos^2
// fade from 1 to 0 while the FDN builds up, so the field hands over to the late
// reverb without a bump. A tap of local spacing D samples gets the amplitude
// sqrt(E(t) D), which gives the energy E(t) per sample on average.
//
// One set of taps serves every channel: the taps are dealt into kGroups groups,
// and channel k is the sum of the groups with the signs of row k of a Hadamard
// matrix, (-1)^popcount(k & m) (as the FDN's extra outputs, Fdn.h). The rows are
// orthogonal, so the channels are mutually uncorrelated, each at the full density
// and energy, for the cost of one set of taps; the engine then gives them the
// coherence of the array, like the FDN outputs. Taps take the left and the right
// source alternately (with sqrt(2) more gain), so a stereo source feeds every channel.
//
// Frequency dependence: the field at time t has the spectrum exp(-6.9 t / T60(f)).
// A 12-band cascade from the FDN's attenuation design gives the field the spectrum
// of the envelope's energy centroid t_c, relative to the mid-band decay that the
// tap gains already contain. Filter and taps are linear and time-invariant, so the
// filter runs on the two inputs, before the taps: two cascades for any number of channels.
//
// Tap positions never move (no clicks): only their gains change, smoothed per
// chunk and ramped linearly within it. Real-time safe after Prepare().
#pragma once

#include "dsp/AttenuationEq.h"
#include "dsp/Biquad.h"
#include "spatial/MicArray.h"

#include <array>
#include <vector>

namespace vr::dsp {

/** Time and level shape of the early diffuse field. Times are in the wet timeline (after the pre-delay). */
struct DiffuseEnvelope
{
  double startS = 0.;        // arrival of the direct sound: the field starts here
  double timeOffsetS = 0.;   // physical time minus wet-timeline time (the common delay removed by the spatialization)
  double reflectionsPerS = 100.; // c / mean free path
  double scattering = 0.;    // scattering coefficient s, 0..1 (0 = off)
  // The higher specular orders come in over the first 5 % of s, so that s = 0 still
  // turns the whole field off, without a jump.
  static constexpr double kFullHigherOrders = 0.05;
  double midRt = 1.;         // mid-band decay time (s)
  double energyPerSample = 0.; // E0, including the source power, the common gain and the level control (squared)
  double fadeStartS = 0.1;   // the FDN starts: the fade-out begins
  double fadeEndS = 0.15;    // the FDN is fully built up: the field is silent

  /** Energy per sample at wet-timeline time t (seconds). */
  double EnergyAt(double t) const;
};

/**
 * The colour a field takes by decaying for `seconds` in the room, relative to its
 * mid-band decay (midRt): exp(-6.9 t / T60(f)) / exp(-6.9 t / midRt), as filter
 * sections from the FDN's attenuation design. Returns the broadband gain.
 */
float DecayColour(const AttenuationDesign& design, double seconds, double midRt, double fs, BiquadCoeffs (&sections)[kEqSections]);

class EarlyDiffuse
{
public:
  static constexpr int kMaxChannels = spatial::kMaxCapsules;
  static constexpr int kGroups = 8;               // Hadamard order (>= kMaxChannels)
  static constexpr double kMaxLengthS = 1.6;      // longest tap
  static constexpr double kMinSpacingMs = 0.4;    // tap spacing at the start ...
  static constexpr double kSpacingGrowth = 0.006; // ... growing by 0.6 % of the tap time
  static constexpr int kMaxChunk = 64;
  static_assert(kGroups >= kMaxChannels, "one Hadamard row per channel");

  /** Allocates the lines and places the taps for this sample rate. Not real-time safe. */
  void Prepare(double sampleRate);
  void Clear();

  /** New envelope: sets the target gains of the taps (applied smoothly by Process()). */
  void Configure(const DiffuseEnvelope& env);
  /** Jumps to the target gains (after a reset). */
  void Snap();

  /**
   * Spectrum of the field: the attenuation of a delay of centroidS seconds in the FDN
   * design, relative to the mid-band decay midRt (already in the tap gains).
   */
  void SetSpectrum(const AttenuationDesign& design, double centroidS, double midRt);

  /**
   * Feeds the left and right inputs (the FDN's input, before the late delay) and
   * writes the field of each channel into out[0..nChannels-1] (overwrites). n <= kMaxChunk.
   */
  void Process(const float* inL, const float* inR, float* const* out, int nChannels, int n);

  /** Energy centroid of the current target envelope, physical time (s). */
  double GetCentroidS() const { return mCentroidS; }
  /** Taps that may sound (for the tests and the benchmark). */
  int ActiveTaps() const { return mHi; }
  /** False when every tap is silent. */
  bool IsActive() const { return mHi > 0; }

  /** Tap data, for the tests. */
  struct Tap
  {
    int delay = 0;       // samples, from the newest input sample
    int source = 0;      // 0 = left line, 1 = right line
    int group = 0;       // 0..kGroups-1
    float sign = 1.f;
    float spacing = 1.f; // local mean spacing (samples)
  };
  const std::vector<Tap>& GetTaps() const { return mTaps; }

private:
  double mFs = 48000.;
  // Input lines, written twice (at w and w + size) so that any block read is contiguous.
  std::array<std::vector<float>, 2> mLine;
  int mSize = 0, mWrite = 0;

  std::vector<Tap> mTaps;
  std::vector<float> mGain, mTarget; // current and target tap gains
  int mHi = 0;        // taps [0, mHi) may sound
  int mTargetHi = 0;  // taps [0, mTargetHi) have a non-zero target
  double mCentroidS = 0.;

  float mGroup[kGroups][kMaxChunk] {};
  std::array<std::array<Biquad, kEqSections>, 2> mEq {}; // one cascade per input
  float mEqGain = 1.f;

  bool mSnap = true;
};

} // namespace vr::dsp

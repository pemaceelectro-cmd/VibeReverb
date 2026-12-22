// VibeReverb - Feedback Delay Network (docs/ARCHITECTURE.md, section 5).
//
//   x_in -> b -> (+) -> z^-m_i -> H_i(z) -> c -> y
//                 ^                    |
//                 +------ A <----------+
//
// * N lines (4 to 32), lengths derived from the room size, mutually prime at
//   Size = 1. They glide when Size changes.
// * Fractional (modulated, gliding) delays are read through a first-order
//   all-pass interpolator, as in Dattorro (1997): its magnitude is exactly 1, so
//   it adds no high-frequency loss to the loop (a Lagrange interpolator would
//   shorten the decay above ~5 kHz). Slow modulation keeps its transients inaudible.
// * A is a Householder matrix A = I - (2/N) 1 1^T (Jot 1992), or the Kronecker
//   product H4 (x) H_(N/4) of two Householder matrices ("nested"), which mixes
//   faster for large N. Both are orthogonal (lossless) and cost O(N).
//   The third choice is a Hadamard matrix: every entry is +-1/sqrt(N), so each line
//   feeds every line with the same energy, the most even mixing at any order.
//   Orders 4, 8, 16 and 32 use Sylvester's construction (fast Walsh-Hadamard
//   transform, O(N log N)), orders 12 and 24 Paley's matrix of order 12. (At N = 16
//   the nested matrix also has entries of +-1/4 only: both mix equally well there.)
//   The columns of Sylvester's matrix get fixed signs (HadamardSign in Fdn.cpp):
//   without them its rows would be the Walsh patterns of the outputs below, and a
//   surround channel would be the very signal fed back into one single line.
//   The outputs are always read from the lines, before the matrix (docs/PATENTS.md).
// * A change of matrix cross-fades the feedback from one matrix to the other. The
//   mean of two orthogonal matrices never amplifies, so the loop stays stable.
// * H_i(z) is the 12-band attenuation cascade of AttenuationEq.h.
// * Line all-pass: the last kLineAllpassShare of each line's loop delay is a
//   Schroeder all-pass (Schroeder 1962; Gardner 1992, Dattorro 1997 use all-passes
//   inside the loop) instead of a plain delay. Its mean group delay is its length,
//   so the loop length that the attenuation filters are designed for is unchanged;
//   it adds echo density and spreads the resonances of the network. Gain 0 gives a
//   plain delay (the 1.0 network).
// * Each line's delay is modulated by its own slow sine (quadrature oscillator).
// * Time-varying matrix (Schlecht & Habets 2015): before A, each pair of lines
//   (2k, 2k + 1) is turned by a plane rotation whose angle follows a slow sine,
//   a different rate per pair. The product of rotations and A stays orthogonal,
//   so the network stays lossless and the decay times are unchanged, but the
//   resonances of the network never stay at the same frequencies: the tail is
//   less coloured ("boxy") without lengthening the lines.
// * Left input/output use the even lines, right input/output the odd lines.
//   Further outputs (centre and surround capsules) take every line with Walsh
//   sign patterns (-1)^popcount(i & mask), masks 4, 1, 5, 6, 7: orthogonal to
//   the left and right outputs and to each other when N is a power of 2 and
//   at least 8 (at N = 4, 12 and 24 they are only partly decorrelated).
#pragma once

#include "dsp/AttenuationEq.h"
#include "dsp/Biquad.h"
#include "dsp/DelayLine.h"

#include <array>

namespace vr::dsp {

enum class MatrixType
{
  Householder = 0,
  NestedHouseholder,
  Hadamard
};

/**
 * Attenuation-filter coefficients of every line of a network (the result of
 * Fdn::ComputeCoeffs), so that they can be computed on another thread and
 * copied into the network by the audio thread (ApplyCoeffs).
 */
struct FdnCoeffs
{
  static constexpr int kMaxLines = 32;
  int order = 0;
  float b0[kEqSections][kMaxLines] {}, b1[kEqSections][kMaxLines] {}, b2[kEqSections][kMaxLines] {};
  float a1[kEqSections][kMaxLines] {}, a2[kEqSections][kMaxLines] {};
  float lineGain[kMaxLines] {};
};

class Fdn
{
public:
  static constexpr int kMaxOrder = 32;
  static_assert(FdnCoeffs::kMaxLines == 32, "FdnCoeffs holds every line");
  static constexpr int kOrders[] = { 4, 8, 12, 16, 24, 32 };

  /** Shortest and longest base delays at Size = 1 (ms). */
  static constexpr double kMinDelayMs = 11.;
  static constexpr double kMaxDelayMs = 41.;
  /** Size multiplier limits (the maximum sizes the buffers). */
  static constexpr double kMinSize = 0.25;
  static constexpr double kMaxSize = 6.;
  static constexpr double kMaxModDepthMs = 2.;
  /** Largest rotation of the time-varying matrix (radians). */
  static constexpr double kMaxMatrixModRad = 1.5;
  /** Share of each line's loop delay taken by its all-pass, and the largest all-pass gain. */
  static constexpr double kLineAllpassShare = 0.25;
  static constexpr double kMaxLineAllpassGain = 0.6;
  /** Glide time of the all-pass gain over its full range (ms). */
  static constexpr double kLineApGlideMs = 50.;
  /** Cross-fade time of a change of feedback matrix (ms). */
  static constexpr double kMatrixFadeMs = 30.;

  /** Allocates every buffer for this sample rate. Not real-time safe. */
  void Prepare(double sampleRate);

  /** Silences the network (keeps the configuration). */
  void Clear();

  /** Sets the number of lines and computes their base lengths; clears the network. */
  void SetOrder(int order);
  int GetOrder() const { return mOrder; }

  /** Chooses the feedback matrix; the network cross-fades to it over kMatrixFadeMs. */
  void SetMatrix(MatrixType type) { mMatrixTarget = type; }
  /** Jumps to the chosen matrix (use on reset). */
  void SnapMatrix() { mMatrix = mMatrixNext = mMatrixTarget; mMatrixFade = 0.f; }

  /** Multiplies v (one value per line) by a feedback matrix, without the rotations. */
  void ApplyMatrix(MatrixType type, float* v) const;
  /** Gains with which output `out` (0 to kMaxOutputs - 1) reads the lines. */
  void OutputGains(int out, float* gains) const;

  /** Sets the target delay lengths from the size multiplier; current delays glide towards them. */
  void SetSize(double size);
  /** Jumps to the target delays at once (use after SetOrder or on reset). */
  void SnapDelays();

  /** Average target delay length in samples (used by the filter design). */
  double MeanDelay() const;
  double TargetDelay(int line) const { return mTarget[line]; }
  /** Average and shortest line lengths at Size = 1, in samples. */
  double BaseMeanDelay() const;
  double ShortestBaseDelay() const;
  double LongestBaseDelay() const;

  /** Computes the attenuation filters of every line for its target delay. */
  void ApplyDesign(const AttenuationDesign& design);

  /**
   * The attenuation filters of `order` lines of the given lengths (samples), without
   * touching a network: real-time safe, and safe to call from any thread.
   */
  static void ComputeCoeffs(const AttenuationDesign& design, const double* delays, int order, FdnCoeffs& out);
  /** Loads filters computed by ComputeCoeffs (ignored if they were made for another order). */
  void ApplyCoeffs(const FdnCoeffs& coeffs);

  /** Removes all attenuation: the network becomes lossless (used by the tests). */
  void SetLossless();

  void SetModulation(double rateHz, double depthMs);

  /** Time-varying matrix: rotation depth (radians, 0 = fixed matrix) and rate. */
  void SetMatrixModulation(double rateHz, double depthRad);
  /** Gain of the all-pass in each line (0 = plain delay, up to kMaxLineAllpassGain). */
  void SetLineAllpass(double gain) { mLineApTarget = static_cast<float>(std::clamp(gain, 0., kMaxLineAllpassGain)); }
  /** Jumps to the target all-pass gain (use on reset). */
  void SnapLineAllpass() { mLineApGain = mLineApTarget; }

  /** Jumps to the target rotation depth (use on reset). */
  void SnapMatrixModulation() { mRotDepth = mRotDepthTarget; UpdateRotations(); }

  static constexpr int kMaxOutputs = 7;

  /** Adds the network's first nOut (<= kMaxOutputs) decorrelated outputs to out[0..nOut-1]. */
  void Process(const float* inL, const float* inR, float* const* out, int nOut, int n);

  /** Adds the left and right outputs to outL/outR for n samples. */
  void Process(const float* inL, const float* inR, float* outL, float* outR, int n)
  {
    float* out[2] = { outL, outR };
    Process(inL, inR, out, 2, n);
  }

  /** Energy currently stored in the delay lines (for the losslessness test). */
  double StoredEnergy() const;

private:
  double mFs = 48000.;
  int mOrder = 16;
  // Feedback matrix in use, the one being faded in, and the one asked for. A choice
  // made during a cross-fade waits for its end.
  MatrixType mMatrix = MatrixType::NestedHouseholder;
  MatrixType mMatrixNext = MatrixType::NestedHouseholder;
  MatrixType mMatrixTarget = MatrixType::NestedHouseholder;
  float mMatrixFade = 0.f;                    // weight of mMatrix during a cross-fade (1 to 0), 0 = none
  std::array<float, kMaxOrder> mHadamardIn {}; // column signs / sqrt(N) of the Hadamard matrix

  std::array<DelayLine, kMaxOrder> mLines;
  std::array<double, kMaxOrder> mBase {};    // base length at Size = 1 (samples)
  std::array<double, kMaxOrder> mTarget {};  // target length (samples)
  std::array<float, kMaxOrder> mCurrent {};  // current, gliding length (samples)

  // Attenuation filters, stored section by section across the lines (structure of
  // arrays) so that the compiler can vectorize the inner loop over the lines.
  struct SectionBank
  {
    alignas(32) float b0[kMaxOrder], b1[kMaxOrder], b2[kMaxOrder], a1[kMaxOrder], a2[kMaxOrder];
    alignas(32) float z1[kMaxOrder], z2[kMaxOrder];
  };
  std::array<SectionBank, kEqSections> mEq {};
  std::array<float, kMaxOrder> mApState {}; // all-pass interpolator output memory
  std::array<float, kMaxOrder> mLineGain {}; // broadband gain of each line (linear)
  bool mLossless = false;

  // Modulation: one quadrature oscillator (cos, sin) per line.
  std::array<float, kMaxOrder> mOscCos {}, mOscSin {}, mOscRotC {}, mOscRotS {};
  float mModDepth = 0.f; // samples
  int mRenormCounter = 0;

  // Time-varying matrix: one rotation per pair of lines, updated every
  // kMatrixUpdate samples (the angle moves by < 0.02 rad between updates).
  static constexpr int kMatrixUpdate = 16;
  static constexpr int kMaxPairs = kMaxOrder / 2;
  void UpdateRotations();
  std::array<double, kMaxPairs> mRotPhase {}, mRotInc {};
  std::array<float, kMaxPairs> mRotC {}, mRotS {};
  double mRotDepth = 0., mRotDepthTarget = 0.; // radians
  int mRotCounter = 0;
  bool mRotActive = false;

  // Line all-passes (v = x + g v[n - M], y = v[n - M] - g v): one buffer per line.
  std::array<DelayLine, kMaxOrder> mLineAp;
  float mLineApGain = 0.f, mLineApTarget = 0.f;
  std::array<int, kMaxOrder> mApLength {}; // current all-pass length of each line (samples)
  /** All-pass length of a line (samples) for its current loop delay. */
  static int LineAllpassLength(float loopDelay) { return std::max(1, static_cast<int>(loopDelay * static_cast<float>(kLineAllpassShare) + 0.5f)); }

  // Input/output gains and signs.
  float mIoGain = 0.f;
  std::array<float, kMaxOrder> mSign {};
  std::array<float, kMaxOrder> mSign3 {}; // signs of the third output
  float mSignX[4][kMaxOrder] {};          // signs of outputs 4 to 7
};

} // namespace vr::dsp

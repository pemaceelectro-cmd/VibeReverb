// VibeReverb - frequency-dependent attenuation filters for the FDN loop.
//
// Each delay line i of length m_i samples must lose, per pass,
//     G_i(f_k) = -60 * m_i / (fs * T60(f_k))   dB
// at each band frequency f_k, so that the whole network decays by 60 dB in
// T60(f_k) seconds (Jot & Chaigne, 1991).
//
// G_i is realized by a cascade of kNumDecayBands biquads (low shelf, peaking
// filters, high shelf) plus a broadband gain. The band gains are found by a
// least-squares fit of the summed dB responses to the target at the band centres
// and at the midpoints between them, using an "interaction matrix" (after
// Valimaki & Liski 2017, Prawda, Schlecht & Valimaki 2019). A first pass uses a
// small prototype gain, a second pass re-measures the interactions at the gains
// found by the first pass, which corrects the non-linearity of large gains.
//
// The target is proportional to m_i, so the design is done once for an average
// line ("per-sample" gains) and scaled for each line.
//
// Real-time safe: fixed-size arrays only, no allocation.
#pragma once

#include "dsp/Biquad.h"
#include "dsp/DecayBands.h"

namespace vr::dsp {

constexpr int kEqSections = kNumDecayBands;

/** Per-sample band gains (dB per sample) for one sample rate and band layout. */
struct AttenuationDesign
{
  BandArray freqs {};       // band frequencies actually used (sorted, spaced, < Nyquist)
  BandArray qs {};          // Q of each section (shelves use S = 1)
  BandArray gainPerSample {}; // dB per sample of delay, for each section
  double offsetPerSample = 0.; // broadband dB per sample of delay
  double fs = 48000.;

  // Frequency grid used by the stability guard (cos/sin of w and 2w), computed once per design.
  static constexpr int kGuardPoints = 192;
  double guardC1[kGuardPoints] {}, guardS1[kGuardPoints] {}, guardC2[kGuardPoints] {}, guardS2[kGuardPoints] {};
};

class AttenuationDesigner
{
public:
  /**
   * Designs per-sample gains for the given band frequencies and RT60 values.
   * meanDelaySamples is the average delay-line length: it sets the gain level at
   * which the second (non-linear) pass measures the filter interactions.
   */
  static AttenuationDesign Design(const BandArray& freqsIn, const BandArray& rt60In, double fs, double meanDelaySamples);

  /** Biquad coefficients of each section for a delay line of `delaySamples`. */
  static void SectionsForDelay(const AttenuationDesign& design, double delaySamples,
                               BiquadCoeffs (&sections)[kEqSections], double& broadbandGainDb);

  /** Magnitude (dB) of the whole cascade at frequency f (Hz). */
  static double CascadeDb(const BiquadCoeffs (&sections)[kEqSections], double broadbandGainDb, double f, double fs);

  /** Prepares the band frequencies: sorted, at least kMinBandSpacingOct apart, below 0.45 fs. */
  static BandArray SanitizeFreqs(const BandArray& freqs, double fs);
};

} // namespace vr::dsp

// VibeReverb - filter for one class of early reflections.
//
// The magnitude of a reflection class is the product of the reflection factors
// sqrt(1 - alpha) of the surfaces hit, times the air absorption over the path:
// a smooth curve given at the 12 decay bands. It is matched by a small cascade
// (low shelf, five wide peaking filters, high shelf) plus a broadband gain,
// whose gains are found by least squares on the 12 band centres and the
// midpoints between them, in two passes (as in AttenuationEq, after
// Valimaki & Liski 2017). This is cheaper than the 12-section loop filter and
// accurate enough for these gentle curves (docs/ARCHITECTURE.md, section 4.4).
#pragma once

#include "dsp/Biquad.h"
#include "dsp/DecayBands.h"

namespace vr::dsp {

constexpr int kReflSections = 7;

struct ReflectionEqDesign
{
  BiquadCoeffs sections[kReflSections];
  double gainDb = 0.; // broadband gain
};

class ReflectionEqDesigner
{
public:
  /**
   * Designs the cascade for target magnitudes (dB) at the band frequencies.
   * `freqs` must be sorted and below Nyquist (see AttenuationDesigner::SanitizeFreqs).
   */
  static ReflectionEqDesign Design(const BandArray& freqs, const BandArray& targetDb, double fs);

  /** Magnitude (dB) of a design at frequency f. */
  static double ResponseDb(const ReflectionEqDesign& d, double f, double fs);
};

} // namespace vr::dsp

// VibeReverb - biquad filter (Transposed Direct Form II) and RBJ cookbook designs.
//
// Coefficients follow R. Bristow-Johnson, "Cookbook formulae for audio EQ biquad
// filter coefficients" (freely published). They are normalized so that a0 = 1.
#pragma once

#include <cmath>

namespace vr::dsp {

constexpr double kPi = 3.14159265358979323846;

struct BiquadCoeffs
{
  double b0 = 1., b1 = 0., b2 = 0., a1 = 0., a2 = 0.;

  /** Magnitude response in dB at normalized angular frequency w (radians/sample). */
  double MagnitudeDb(double w) const
  {
    const double c1 = std::cos(w), s1 = std::sin(w);
    const double c2 = std::cos(2. * w), s2 = std::sin(2. * w);
    return MagnitudeDb(c1, s1, c2, s2);
  }

  /** Same, with the trigonometric terms precomputed by the caller. */
  double MagnitudeDb(double c1, double s1, double c2, double s2) const
  {
    return 10. * std::log10(PowerGain(c1, s1, c2, s2));
  }

  /** Squared magnitude |H|^2 with precomputed cos/sin of w and 2w. */
  double PowerGain(double c1, double s1, double c2, double s2) const
  {
    const double nr = b0 + b1 * c1 + b2 * c2;
    const double ni = b1 * s1 + b2 * s2;
    const double dr = 1. + a1 * c1 + a2 * c2;
    const double di = a1 * s1 + a2 * s2;
    return (nr * nr + ni * ni) / (dr * dr + di * di);
  }
};

/** Converts an octave bandwidth to the RBJ Q of a peaking filter. */
inline double BandwidthToQ(double octaves)
{
  return 1. / (2. * std::sinh(std::log(2.) * 0.5 * octaves));
}

/** Peaking (bell) filter with gain in dB, centre f0 in Hz. */
inline BiquadCoeffs DesignPeaking(double f0, double q, double gainDb, double fs)
{
  const double A = std::pow(10., gainDb / 40.);
  const double w0 = 2. * kPi * f0 / fs;
  const double cw = std::cos(w0);
  const double alpha = std::sin(w0) / (2. * q);
  const double a0 = 1. + alpha / A;
  BiquadCoeffs c;
  c.b0 = (1. + alpha * A) / a0;
  c.b1 = (-2. * cw) / a0;
  c.b2 = (1. - alpha * A) / a0;
  c.a1 = (-2. * cw) / a0;
  c.a2 = (1. - alpha / A) / a0;
  return c;
}

/** Low shelf (slope S = 1) with gain in dB and corner f0 in Hz. */
inline BiquadCoeffs DesignLowShelf(double f0, double gainDb, double fs)
{
  const double A = std::pow(10., gainDb / 40.);
  const double w0 = 2. * kPi * f0 / fs;
  const double cw = std::cos(w0);
  const double alpha = std::sin(w0) * 0.5 * std::sqrt(2.);
  const double sA = 2. * std::sqrt(A) * alpha;
  const double a0 = (A + 1.) + (A - 1.) * cw + sA;
  BiquadCoeffs c;
  c.b0 = A * ((A + 1.) - (A - 1.) * cw + sA) / a0;
  c.b1 = 2. * A * ((A - 1.) - (A + 1.) * cw) / a0;
  c.b2 = A * ((A + 1.) - (A - 1.) * cw - sA) / a0;
  c.a1 = -2. * ((A - 1.) + (A + 1.) * cw) / a0;
  c.a2 = ((A + 1.) + (A - 1.) * cw - sA) / a0;
  return c;
}

/** High shelf (slope S = 1) with gain in dB and corner f0 in Hz. */
inline BiquadCoeffs DesignHighShelf(double f0, double gainDb, double fs)
{
  const double A = std::pow(10., gainDb / 40.);
  const double w0 = 2. * kPi * f0 / fs;
  const double cw = std::cos(w0);
  const double alpha = std::sin(w0) * 0.5 * std::sqrt(2.);
  const double sA = 2. * std::sqrt(A) * alpha;
  const double a0 = (A + 1.) - (A - 1.) * cw + sA;
  BiquadCoeffs c;
  c.b0 = A * ((A + 1.) + (A - 1.) * cw + sA) / a0;
  c.b1 = -2. * A * ((A - 1.) + (A + 1.) * cw) / a0;
  c.b2 = A * ((A + 1.) + (A - 1.) * cw - sA) / a0;
  c.a1 = 2. * ((A - 1.) - (A + 1.) * cw) / a0;
  c.a2 = ((A + 1.) - (A - 1.) * cw - sA) / a0;
  return c;
}

/** Constant 0 dB peak band-pass (used by the RT60 analysis in the tests and visualizations). */
inline BiquadCoeffs DesignBandPass(double f0, double q, double fs)
{
  const double w0 = 2. * kPi * f0 / fs;
  const double alpha = std::sin(w0) / (2. * q);
  const double a0 = 1. + alpha;
  BiquadCoeffs c;
  c.b0 = alpha / a0;
  c.b1 = 0.;
  c.b2 = -alpha / a0;
  c.a1 = -2. * std::cos(w0) / a0;
  c.a2 = (1. - alpha) / a0;
  return c;
}

/** Biquad state, Transposed Direct Form II, single precision processing. */
struct Biquad
{
  float b0 = 1.f, b1 = 0.f, b2 = 0.f, a1 = 0.f, a2 = 0.f;
  float z1 = 0.f, z2 = 0.f;

  void SetCoeffs(const BiquadCoeffs& c)
  {
    b0 = static_cast<float>(c.b0);
    b1 = static_cast<float>(c.b1);
    b2 = static_cast<float>(c.b2);
    a1 = static_cast<float>(c.a1);
    a2 = static_cast<float>(c.a2);
  }

  void Clear() { z1 = z2 = 0.f; }

  inline float Process(float x)
  {
    const float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

} // namespace vr::dsp

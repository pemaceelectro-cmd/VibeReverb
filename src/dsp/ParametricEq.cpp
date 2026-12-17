// VibeReverb - parametric equalizer (see ParametricEq.h).
#include "dsp/ParametricEq.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

namespace {

constexpr double kLn2 = 0.69314718055994530942;

double ClampFreq(double f, double fs) { return std::clamp(f, 10., 0.49 * fs); }

/** RBJ alpha for a bandwidth given as an (analog) Q, with the cookbook's warping compensation. */
double CompensatedAlpha(double w0, double q)
{
  const double bwOct = 2. / kLn2 * std::asinh(1. / (2. * std::max(q, 0.05)));
  const double s = std::sin(w0);
  return s * std::sinh(kLn2 * 0.5 * bwOct * w0 / s);
}

BiquadCoeffs Normalize(double b0, double b1, double b2, double a0, double a1, double a2)
{
  BiquadCoeffs c;
  c.b0 = b0 / a0;
  c.b1 = b1 / a0;
  c.b2 = b2 / a0;
  c.a1 = a1 / a0;
  c.a2 = a2 / a0;
  return c;
}

BiquadCoeffs Bell(double f, double q, double gainDb, double fs)
{
  const double A = std::pow(10., gainDb / 40.);
  const double w0 = 2. * kPi * f / fs;
  const double alpha = CompensatedAlpha(w0, q);
  const double cw = std::cos(w0);
  return Normalize(1. + alpha * A, -2. * cw, 1. - alpha * A, 1. + alpha / A, -2. * cw, 1. - alpha / A);
}

BiquadCoeffs Shelf(bool high, double f, double q, double gainDb, double fs)
{
  const double A = std::pow(10., gainDb / 40.);
  const double w0 = 2. * kPi * f / fs;
  const double cw = std::cos(w0);
  const double alpha = std::sin(w0) / (2. * std::max(q, 0.1));
  const double sA = 2. * std::sqrt(A) * alpha;
  if (!high)
    return Normalize(A * ((A + 1.) - (A - 1.) * cw + sA), 2. * A * ((A - 1.) - (A + 1.) * cw), A * ((A + 1.) - (A - 1.) * cw - sA),
                     (A + 1.) + (A - 1.) * cw + sA, -2. * ((A - 1.) + (A + 1.) * cw), (A + 1.) + (A - 1.) * cw - sA);
  return Normalize(A * ((A + 1.) + (A - 1.) * cw + sA), -2. * A * ((A - 1.) + (A + 1.) * cw), A * ((A + 1.) + (A - 1.) * cw - sA),
                   (A + 1.) - (A - 1.) * cw + sA, 2. * ((A - 1.) - (A + 1.) * cw), (A + 1.) - (A - 1.) * cw - sA);
}

BiquadCoeffs Pass(bool high, double f, double q, double fs)
{
  const double w0 = 2. * kPi * f / fs;
  const double cw = std::cos(w0);
  const double alpha = std::sin(w0) / (2. * std::max(q, 0.1));
  if (high)
    return Normalize(0.5 * (1. + cw), -(1. + cw), 0.5 * (1. + cw), 1. + alpha, -2. * cw, 1. - alpha);
  return Normalize(0.5 * (1. - cw), 1. - cw, 0.5 * (1. - cw), 1. + alpha, -2. * cw, 1. - alpha);
}

/** Cascaded Butterworth high/low-pass: slope 0..3 = order 2, 4, 6, 8. Slope 0 uses the band's Q. */
int PassCascade(bool high, double f, double q, int slope, double fs, std::array<BiquadCoeffs, kEqMaxSections>& out)
{
  const int sections = std::clamp(slope, 0, 3) + 1;
  const int order = 2 * sections;
  for (int i = 0; i < sections; i++)
  {
    const double qi = sections == 1 ? q : 1. / (2. * std::sin((2. * i + 1.) * kPi / (2. * order)));
    out[i] = Pass(high, f, qi, fs);
  }
  return sections;
}

} // namespace

double DefaultEqFreq(int band)
{
  // 40 Hz ... 14 kHz, evenly spaced on a log axis.
  return 40. * std::pow(14000. / 40., band / static_cast<double>(kEqBands - 1));
}

int DesignEqBand(const EqBandSettings& band, double fs, std::array<BiquadCoeffs, kEqMaxSections>& s)
{
  if (!band.on)
    return 0;
  const double f = ClampFreq(band.freqHz, fs);
  const double q = std::clamp(band.q, 0.1, 30.);
  const double w0 = 2. * kPi * f / fs;
  switch (band.type)
  {
    case EqType::Bell:
      s[0] = Bell(f, q, band.gainDb, fs);
      return 1;
    case EqType::LowShelf:
      s[0] = Shelf(false, f, q, band.gainDb, fs);
      return 1;
    case EqType::HighShelf:
      s[0] = Shelf(true, f, q, band.gainDb, fs);
      return 1;
    case EqType::HighPass:
      return PassCascade(true, f, q, band.slope, fs, s);
    case EqType::LowPass:
      return PassCascade(false, f, q, band.slope, fs, s);
    case EqType::Notch:
    {
      const double alpha = CompensatedAlpha(w0, q);
      const double cw = std::cos(w0);
      s[0] = Normalize(1., -2. * cw, 1., 1. + alpha, -2. * cw, 1. - alpha);
      return 1;
    }
    case EqType::BandPass:
    {
      const double alpha = CompensatedAlpha(w0, q);
      const double cw = std::cos(w0);
      s[0] = Normalize(alpha, 0., -alpha, 1. + alpha, -2. * cw, 1. - alpha);
      return 1;
    }
    case EqType::Tilt:
      // Lows down and highs up (or the reverse) around the frequency, 0 dB at f.
      s[0] = Shelf(false, f, q, -0.5 * band.gainDb, fs);
      s[1] = Shelf(true, f, q, 0.5 * band.gainDb, fs);
      return 2;
  }
  return 0;
}

int DesignSoloFilter(const EqBandSettings& band, double fs, std::array<BiquadCoeffs, kEqMaxSections>& s)
{
  const double f = ClampFreq(band.freqHz, fs);
  const double q = std::clamp(band.q, 0.3, 30.);
  switch (band.type)
  {
    case EqType::HighPass: // hear what the band removes
      return PassCascade(false, f, 0.7071, band.slope, fs, s);
    case EqType::LowPass:
      return PassCascade(true, f, 0.7071, band.slope, fs, s);
    case EqType::LowShelf:
      s[0] = Pass(false, f, 0.7071, fs);
      return 1;
    case EqType::HighShelf:
      s[0] = Pass(true, f, 0.7071, fs);
      return 1;
    case EqType::Tilt:
    {
      EqBandSettings bp = band;
      bp.type = EqType::BandPass;
      bp.on = true;
      bp.q = 0.5;
      return DesignEqBand(bp, fs, s);
    }
    default:
    {
      EqBandSettings bp = band;
      bp.type = EqType::BandPass;
      bp.on = true;
      bp.q = q;
      return DesignEqBand(bp, fs, s);
    }
  }
}

double EqBandResponseDb(const EqBandSettings& band, double freqHz, double fs)
{
  std::array<BiquadCoeffs, kEqMaxSections> s;
  const int n = DesignEqBand(band, fs, s);
  const double w = 2. * kPi * std::min(freqHz, 0.4999 * fs) / fs;
  const double c1 = std::cos(w), s1 = std::sin(w), c2 = std::cos(2. * w), s2 = std::sin(2. * w);
  double db = 0.;
  for (int i = 0; i < n; i++)
    db += s[i].MagnitudeDb(c1, s1, c2, s2);
  return db;
}

// ---------------------------------------------------------------------------
// ParametricEq
// ---------------------------------------------------------------------------

void ParametricEq::Filter::Clear()
{
  for (auto& chan : ch)
    for (auto& bq : chan)
      bq.Clear();
}

void ParametricEq::Filter::Set(const std::array<BiquadCoeffs, kEqMaxSections>& c, int count)
{
  sections = count;
  for (auto& chan : ch)
    for (int i = 0; i < count; i++)
      chan[i].SetCoeffs(c[i]);
}

inline void ParametricEq::Filter::Run(float& l, float& r)
{
  for (int i = 0; i < sections; i++)
  {
    l = ch[0][i].Process(l);
    r = ch[1][i].Process(r);
  }
}

void ParametricEq::Prepare(double sampleRate)
{
  mFs = sampleRate;
  mFadeLength = std::max(1, static_cast<int>(kFadeS * mFs));
  mSmoothK = 1. - std::exp(-kSubBlock / (kSmoothS * mFs));
  Reset();
}

void ParametricEq::Reset()
{
  for (int b = 0; b < kEqBands; b++)
  {
    Band& band = mBands[b];
    band.fade = 0;
    band.active = 0;
    band.filter[0].Clear();
    band.filter[1].Clear();
    band.filter[1].sections = 0;
    UpdateBand(b, true);
  }
  mSoloBand = mSoloTarget;
  mSoloMix = mSoloBand >= 0 ? 1.f : 0.f;
  mSolo.Clear();
  UpdateSolo(true);
}

void ParametricEq::UpdateBand(int b, bool snap)
{
  Band& band = mBands[b];
  const EqBandSettings& t = mTarget.bands[b];
  EqBandSettings& s = band.shown;
  std::array<BiquadCoeffs, kEqMaxSections> c;

  const bool discrete = s.on != t.on || (t.on && (s.type != t.type || s.slope != t.slope));
  if (snap)
  {
    s = t;
    band.filter[band.active].Set(c, DesignEqBand(s, mFs, c));
    return;
  }
  if (discrete)
  {
    if (band.fade > 0)
      return; // finish the current crossfade first
    // Crossfade to a new filter with the new settings (continuous values jump too:
    // the crossfade hides it).
    s = t;
    band.active = 1 - band.active;
    Filter& next = band.filter[band.active];
    next.Clear();
    next.Set(c, DesignEqBand(s, mFs, c));
    band.fade = mFadeLength;
    return;
  }
  if (!t.on)
    return;

  // Continuous values: smooth, and redesign while they move.
  const double k = mSmoothK;
  const double f = std::exp(std::log(s.freqHz) + (std::log(t.freqHz) - std::log(s.freqHz)) * k);
  const double q = std::exp(std::log(s.q) + (std::log(t.q) - std::log(s.q)) * k);
  const double g = s.gainDb + (t.gainDb - s.gainDb) * k;
  const bool moving = std::abs(f - s.freqHz) > 1e-4 * s.freqHz || std::abs(q - s.q) > 1e-4 * s.q || std::abs(g - s.gainDb) > 1e-4;
  if (!moving)
  {
    if (s.freqHz != t.freqHz || s.q != t.q || s.gainDb != t.gainDb)
    {
      s.freqHz = t.freqHz;
      s.q = t.q;
      s.gainDb = t.gainDb;
      band.filter[band.active].Set(c, DesignEqBand(s, mFs, c));
    }
    return;
  }
  s.freqHz = f;
  s.q = q;
  s.gainDb = g;
  band.filter[band.active].Set(c, DesignEqBand(s, mFs, c));
}

void ParametricEq::UpdateSolo(bool snap)
{
  if (mSoloTarget != mSoloBand)
  {
    if (snap || mSoloMix <= 0.f)
    {
      // Switch band only once the previous solo has faded out.
      mSoloBand = mSoloTarget;
      mSolo.Clear();
    }
  }
  if (mSoloBand >= 0)
  {
    std::array<BiquadCoeffs, kEqMaxSections> c;
    mSolo.Set(c, DesignSoloFilter(mBands[mSoloBand].shown, mFs, c));
  }
}

void ParametricEq::Process(float* left, float* right, int n)
{
  const float soloStep = 1.f / static_cast<float>(mFadeLength);
  for (int pos = 0; pos < n; pos += kSubBlock)
  {
    const int m = std::min(kSubBlock, n - pos);
    for (int b = 0; b < kEqBands; b++)
      UpdateBand(b, false);
    UpdateSolo(false);

    for (int b = 0; b < kEqBands; b++)
    {
      Band& band = mBands[b];
      Filter& cur = band.filter[band.active];
      Filter& old = band.filter[1 - band.active];
      if (band.fade == 0)
      {
        if (cur.sections == 0)
          continue; // band off: no cost
        for (int i = pos; i < pos + m; i++)
          cur.Run(left[i], right[i]);
      }
      else
      {
        for (int i = pos; i < pos + m; i++)
        {
          float nl = left[i], nr = right[i], ol = left[i], orr = right[i];
          cur.Run(nl, nr);
          old.Run(ol, orr);
          const float t = band.fade > 0 ? 1.f - static_cast<float>(band.fade) / mFadeLength : 1.f;
          left[i] = ol + t * (nl - ol);
          right[i] = orr + t * (nr - orr);
          if (band.fade > 0)
            band.fade--;
        }
      }
    }

    // Solo: crossfade between the EQ output and its band-passed version.
    const float soloGoal = (mSoloBand >= 0 && mSoloBand == mSoloTarget) ? 1.f : 0.f;
    if (mSoloMix > 0.f || soloGoal > 0.f)
    {
      for (int i = pos; i < pos + m; i++)
      {
        mSoloMix = soloGoal > mSoloMix ? std::min(soloGoal, mSoloMix + soloStep) : std::max(soloGoal, mSoloMix - soloStep);
        float sl = left[i], sr = right[i];
        if (mSoloBand >= 0)
          mSolo.Run(sl, sr);
        left[i] += mSoloMix * (sl - left[i]);
        right[i] += mSoloMix * (sr - right[i]);
      }
    }
  }
}

} // namespace vr::dsp

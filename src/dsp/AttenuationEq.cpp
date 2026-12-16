// VibeReverb - attenuation filter design (see AttenuationEq.h).
#include "dsp/AttenuationEq.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

namespace {

constexpr int kNumUnknowns = kEqSections + 1;      // band gains + broadband offset
// Control points: the band centres, the midpoints between them, and two points
// beyond each end (which keep the shelves flat outside the outer bands).
constexpr int kNumPoints = 2 * kNumDecayBands - 1 + 4;

/** dB response of one section designed with `gainDb`. */
BiquadCoeffs MakeSection(int k, const AttenuationDesign& d, double gainDb)
{
  if (k == 0)
    return DesignLowShelf(std::sqrt(d.freqs[0] * d.freqs[1]), gainDb, d.fs);
  if (k == kEqSections - 1)
    return DesignHighShelf(std::sqrt(d.freqs[kEqSections - 2] * d.freqs[kEqSections - 1]), gainDb, d.fs);
  return DesignPeaking(d.freqs[k], d.qs[k], gainDb, d.fs);
}

/** Solves the n x n system A x = b in place (Gaussian elimination, partial pivoting). */
template <int N>
bool Solve(double (&A)[N][N], double (&b)[N], double (&x)[N])
{
  for (int col = 0; col < N; col++)
  {
    int pivot = col;
    for (int r = col + 1; r < N; r++)
      if (std::abs(A[r][col]) > std::abs(A[pivot][col]))
        pivot = r;
    if (std::abs(A[pivot][col]) < 1e-15)
      return false;
    if (pivot != col)
    {
      for (int c = 0; c < N; c++)
        std::swap(A[col][c], A[pivot][c]);
      std::swap(b[col], b[pivot]);
    }
    for (int r = col + 1; r < N; r++)
    {
      const double f = A[r][col] / A[col][col];
      for (int c = col; c < N; c++)
        A[r][c] -= f * A[col][c];
      b[r] -= f * b[col];
    }
  }
  for (int r = N - 1; r >= 0; r--)
  {
    double s = b[r];
    for (int c = r + 1; c < N; c++)
      s -= A[r][c] * x[c];
    x[r] = s / A[r][r];
  }
  return true;
}

/**
 * Least-squares fit: finds gains g (per section) and an offset so that
 * sum_k g_k * B[p][k] + offset ~= target[p] at every control point p.
 * B[p][k] is the response of section k at point p per dB of its gain.
 */
bool FitGains(const double (&B)[kNumPoints][kEqSections], const double (&target)[kNumPoints],
              double (&gains)[kEqSections], double& offset)
{
  // Weighted least squares: the band centres matter most, the midpoints keep the
  // curve smooth between them, and the outer points only hold the shelves flat.
  auto weight = [](int p) {
    if (p >= 2 * kNumDecayBands - 1) return 0.5;  // outside the outer bands
    return (p % 2 == 0) ? 3. : 1.;                // centre : midpoint
  };
  double AtA[kNumUnknowns][kNumUnknowns] = {};
  double Atb[kNumUnknowns] = {};
  for (int p = 0; p < kNumPoints; p++)
  {
    const double w = weight(p);
    double row[kNumUnknowns];
    for (int k = 0; k < kEqSections; k++)
      row[k] = w * B[p][k];
    row[kEqSections] = w; // broadband offset
    const double t = w * target[p];
    for (int i = 0; i < kNumUnknowns; i++)
    {
      Atb[i] += row[i] * t;
      for (int j = 0; j < kNumUnknowns; j++)
        AtA[i][j] += row[i] * row[j];
    }
  }
  // Light Tikhonov regularization keeps the system well conditioned.
  for (int i = 0; i < kNumUnknowns; i++)
    AtA[i][i] += 1e-6;

  double x[kNumUnknowns] = {};
  if (!Solve(AtA, Atb, x))
    return false;
  for (int k = 0; k < kEqSections; k++)
    gains[k] = x[k];
  offset = x[kEqSections];
  return true;
}

} // namespace

BandArray AttenuationDesigner::SanitizeFreqs(const BandArray& freqsIn, double fs)
{
  BandArray f = freqsIn;
  std::sort(f.begin(), f.end());
  const double spacing = std::pow(2., kMinBandSpacingOct);
  const double top = std::min(kMaxBandFreq, 0.45 * fs);

  // Push bands up to keep the minimum spacing, then down if the top was exceeded.
  f[0] = std::clamp(f[0], kMinBandFreq, top);
  for (int k = 1; k < kNumDecayBands; k++)
    f[k] = std::max(f[k], f[k - 1] * spacing);
  if (f[kNumDecayBands - 1] > top)
  {
    f[kNumDecayBands - 1] = top;
    for (int k = kNumDecayBands - 2; k >= 0; k--)
      f[k] = std::min(f[k], f[k + 1] / spacing);
  }
  return f;
}

AttenuationDesign AttenuationDesigner::Design(const BandArray& freqsIn, const BandArray& rt60In, double fs, double meanDelaySamples)
{
  AttenuationDesign d;
  d.fs = fs;
  d.freqs = SanitizeFreqs(freqsIn, fs);

  // Peaking-filter bandwidth: the mean distance (in octaves) to the neighbours.
  for (int k = 1; k < kEqSections - 1; k++)
  {
    const double octaves = 0.5 * std::log2(d.freqs[k + 1] / d.freqs[k - 1]);
    d.qs[k] = BandwidthToQ(std::max(octaves, kMinBandSpacingOct));
  }

  // Control points: band centres and the geometric midpoints between them ...
  double pointFreq[kNumPoints];
  double pointRt[kNumPoints];
  for (int k = 0; k < kNumDecayBands; k++)
  {
    pointFreq[2 * k] = d.freqs[k];
    pointRt[2 * k] = std::clamp(rt60In[k], kMinRt60, kMaxRt60);
  }
  for (int k = 0; k < kNumDecayBands - 1; k++)
  {
    pointFreq[2 * k + 1] = std::sqrt(d.freqs[k] * d.freqs[k + 1]);
    pointRt[2 * k + 1] = std::sqrt(pointRt[2 * k] * pointRt[2 * k + 2]); // log-interpolated
  }
  // ... and outside the outer bands, where the decay stays at the end values.
  const int last = 2 * kNumDecayBands - 2;
  const double nyq = 0.49 * fs;
  pointFreq[last + 1] = d.freqs[0] / 1.6;
  pointFreq[last + 2] = d.freqs[0] / 3.;
  pointFreq[last + 3] = std::min(d.freqs[kNumDecayBands - 1] * 1.4, nyq);
  pointFreq[last + 4] = std::min(d.freqs[kNumDecayBands - 1] * 2.2, nyq);
  pointRt[last + 1] = pointRt[last + 2] = pointRt[0];
  pointRt[last + 3] = pointRt[last + 4] = pointRt[last];

  // Target at the control points for the mean line (dB per pass).
  const double m = std::max(1., meanDelaySamples);
  double target[kNumPoints];
  for (int p = 0; p < kNumPoints; p++)
    target[p] = -60. * m / (fs * pointRt[p]);

  // Precompute the trigonometric terms of every control point.
  double c1[kNumPoints], s1[kNumPoints], c2[kNumPoints], s2[kNumPoints];
  for (int p = 0; p < kNumPoints; p++)
  {
    const double w = 2. * kPi * pointFreq[p] / fs;
    c1[p] = std::cos(w); s1[p] = std::sin(w);
    c2[p] = std::cos(2. * w); s2[p] = std::sin(2. * w);
  }

  // Pass 1: interactions measured with a small prototype gain.
  constexpr double kProtoGain = -1.;
  double B[kNumPoints][kEqSections];
  for (int k = 0; k < kEqSections; k++)
  {
    const BiquadCoeffs sec = MakeSection(k, d, kProtoGain);
    for (int p = 0; p < kNumPoints; p++)
      B[p][k] = sec.MagnitudeDb(c1[p], s1[p], c2[p], s2[p]) / kProtoGain;
  }
  double gains[kEqSections] = {};
  double offset = 0.;
  if (!FitGains(B, target, gains, offset))
  {
    // Fallback: broadband attenuation only, from the mean RT60.
    double meanRt = 0.;
    for (double r : pointRt) meanRt += r;
    meanRt /= kNumPoints;
    d.offsetPerSample = -60. / (fs * meanRt);
    return d;
  }

  // Pass 2: re-measure the interactions at the gains found by pass 1.
  for (int k = 0; k < kEqSections; k++)
  {
    const double g = std::abs(gains[k]) < 0.05 ? (gains[k] < 0. ? -0.05 : 0.05) : gains[k];
    const BiquadCoeffs sec = MakeSection(k, d, g);
    for (int p = 0; p < kNumPoints; p++)
      B[p][k] = sec.MagnitudeDb(c1[p], s1[p], c2[p], s2[p]) / g;
  }
  double gains2[kEqSections] = {};
  double offset2 = 0.;
  if (FitGains(B, target, gains2, offset2))
  {
    for (int k = 0; k < kEqSections; k++) gains[k] = gains2[k];
    offset = offset2;
  }

  for (int k = 0; k < kEqSections; k++)
    d.gainPerSample[k] = gains[k] / m;
  d.offsetPerSample = offset / m;

  // Grid for the stability guard: log-spaced from 10 Hz to Nyquist, plus Nyquist itself.
  for (int i = 0; i < AttenuationDesign::kGuardPoints; i++)
  {
    const double f = (i == AttenuationDesign::kGuardPoints - 1)
      ? 0.5 * fs
      : 10. * std::pow(0.5 * fs / 10., static_cast<double>(i) / (AttenuationDesign::kGuardPoints - 1));
    const double w = 2. * kPi * f / fs;
    d.guardC1[i] = std::cos(w); d.guardS1[i] = std::sin(w);
    d.guardC2[i] = std::cos(2. * w); d.guardS2[i] = std::sin(2. * w);
  }
  return d;
}

void AttenuationDesigner::SectionsForDelay(const AttenuationDesign& d, double delaySamples,
                                           BiquadCoeffs (&sections)[kEqSections], double& broadbandGainDb)
{
  for (int k = 0; k < kEqSections; k++)
    sections[k] = MakeSection(k, d, d.gainPerSample[k] * delaySamples);
  broadbandGainDb = d.offsetPerSample * delaySamples;

  // Stability guard: the loop gain must stay below 0 dB at every frequency.
  // The response is checked on a dense log grid and the broadband gain lowered if
  // needed, with a small margin for peaks that fall between grid points.
  double maxPower = 0.;
  for (int i = 0; i < AttenuationDesign::kGuardPoints; i++)
  {
    double power = 1.;
    for (const auto& sec : sections)
      power *= sec.PowerGain(d.guardC1[i], d.guardS1[i], d.guardC2[i], d.guardS2[i]);
    maxPower = std::max(maxPower, power);
  }
  const double maxDb = broadbandGainDb + 10. * std::log10(maxPower);
  constexpr double kMaxLoopDb = -0.02;
  if (maxDb > kMaxLoopDb)
    broadbandGainDb -= (maxDb - kMaxLoopDb);
}

double AttenuationDesigner::CascadeDb(const BiquadCoeffs (&sections)[kEqSections], double broadbandGainDb, double f, double fs)
{
  const double w = 2. * kPi * f / fs;
  const double c1 = std::cos(w), s1 = std::sin(w), c2 = std::cos(2. * w), s2 = std::sin(2. * w);
  double power = 1.; // product of the squared magnitudes: a single log at the end
  for (const auto& s : sections)
    power *= s.PowerGain(c1, s1, c2, s2);
  return broadbandGainDb + 10. * std::log10(power);
}

} // namespace vr::dsp

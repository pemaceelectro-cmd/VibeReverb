// VibeReverb - reflection-class filter design (see ReflectionEq.h).
#include "dsp/ReflectionEq.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

namespace {

constexpr int kNumPoints = 2 * kNumDecayBands - 1; // band centres and midpoints
constexpr int kNumUnknowns = kReflSections + 1;    // section gains + broadband gain

// Positions of the sections across the band range, in log frequency (0 = first
// band, 1 = last band): low-shelf corner, five peaks, high-shelf corner.
constexpr double kPositions[kReflSections] = { 0.08, 0.24, 0.38, 0.52, 0.66, 0.80, 0.92 };
constexpr double kMaxSectionGainDb = 36.;

BiquadCoeffs MakeSection(int k, const double (&fc)[kReflSections], double bwOct, double gainDb, double fs)
{
  if (k == 0)
    return DesignLowShelf(fc[0], gainDb, fs);
  if (k == kReflSections - 1)
    return DesignHighShelf(fc[kReflSections - 1], gainDb, fs);
  return DesignPeaking(fc[k], BandwidthToQ(bwOct), gainDb, fs);
}

/** Gaussian elimination with partial pivoting (small dense system). */
bool Solve(double (&A)[kNumUnknowns][kNumUnknowns], double (&b)[kNumUnknowns], double (&x)[kNumUnknowns])
{
  constexpr int N = kNumUnknowns;
  for (int col = 0; col < N; col++)
  {
    int pivot = col;
    for (int r = col + 1; r < N; r++)
      if (std::abs(A[r][col]) > std::abs(A[pivot][col]))
        pivot = r;
    if (std::abs(A[pivot][col]) < 1e-15)
      return false;
    for (int c = 0; c < N; c++)
      std::swap(A[col][c], A[pivot][c]);
    std::swap(b[col], b[pivot]);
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

} // namespace

ReflectionEqDesign ReflectionEqDesigner::Design(const BandArray& freqs, const BandArray& targetDb, double fs)
{
  ReflectionEqDesign d;

  // Section frequencies spread over the band range.
  const double f0 = freqs[0];
  const double span = std::max(1., std::log2(freqs[kNumDecayBands - 1] / f0)); // octaves
  double fc[kReflSections];
  for (int k = 0; k < kReflSections; k++)
    fc[k] = std::min(f0 * std::pow(2., kPositions[k] * span), 0.45 * fs);
  const double bwOct = 0.17 * span;

  // Control points and targets (midpoints are log-interpolated).
  double pf[kNumPoints], target[kNumPoints], weight[kNumPoints];
  for (int k = 0; k < kNumDecayBands; k++)
  {
    pf[2 * k] = freqs[k];
    target[2 * k] = targetDb[k];
    weight[2 * k] = 3.;
  }
  for (int k = 0; k < kNumDecayBands - 1; k++)
  {
    pf[2 * k + 1] = std::sqrt(freqs[k] * freqs[k + 1]);
    target[2 * k + 1] = 0.5 * (targetDb[k] + targetDb[k + 1]);
    weight[2 * k + 1] = 1.;
  }

  // Least squares in two passes: the interactions are measured with a prototype
  // gain first, then again at the gains found (they are not linear for large gains).
  double gains[kReflSections];
  for (double& g : gains) g = -3.;
  double offset = 0.;
  for (int pass = 0; pass < 2; pass++)
  {
    double B[kNumPoints][kReflSections];
    for (int k = 0; k < kReflSections; k++)
    {
      double g = gains[k];
      if (std::abs(g) < 0.5) g = (g < 0. ? -0.5 : 0.5); // avoid dividing by ~0
      const BiquadCoeffs sec = MakeSection(k, fc, bwOct, g, fs);
      for (int p = 0; p < kNumPoints; p++)
        B[p][k] = sec.MagnitudeDb(2. * kPi * pf[p] / fs) / g;
    }

    double AtA[kNumUnknowns][kNumUnknowns] = {};
    double Atb[kNumUnknowns] = {};
    for (int p = 0; p < kNumPoints; p++)
    {
      double row[kNumUnknowns];
      for (int k = 0; k < kReflSections; k++)
        row[k] = weight[p] * B[p][k];
      row[kReflSections] = weight[p];
      for (int i = 0; i < kNumUnknowns; i++)
      {
        Atb[i] += row[i] * weight[p] * target[p];
        for (int j = 0; j < kNumUnknowns; j++)
          AtA[i][j] += row[i] * row[j];
      }
    }
    // Regularization: small section gains are preferred when the data allow it.
    for (int i = 0; i < kReflSections; i++)
      AtA[i][i] += 1e-3;

    double x[kNumUnknowns] = {};
    if (!Solve(AtA, Atb, x))
    {
      // Fallback: broadband gain only (mean of the target).
      double mean = 0.;
      for (double t : targetDb) mean += t;
      for (auto& s : d.sections) s = BiquadCoeffs {};
      d.gainDb = mean / kNumDecayBands;
      return d;
    }
    for (int k = 0; k < kReflSections; k++)
      gains[k] = std::clamp(x[k], -kMaxSectionGainDb, kMaxSectionGainDb);
    offset = x[kReflSections];
  }

  for (int k = 0; k < kReflSections; k++)
    d.sections[k] = MakeSection(k, fc, bwOct, gains[k], fs);
  d.gainDb = offset;
  return d;
}

double ReflectionEqDesigner::ResponseDb(const ReflectionEqDesign& d, double f, double fs)
{
  const double w = 2. * kPi * f / fs;
  double db = d.gainDb;
  for (const auto& s : d.sections)
    db += s.MagnitudeDb(w);
  return db;
}

} // namespace vr::dsp

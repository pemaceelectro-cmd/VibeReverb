// VibeReverb - Feedback Delay Network (see Fdn.h).
#include "dsp/Fdn.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

namespace {

bool IsPrime(int n)
{
  if (n < 2) return false;
  if (n % 2 == 0) return n == 2;
  for (int d = 3; d * d <= n; d += 2)
    if (n % d == 0) return false;
  return true;
}

/** Hadamard matrix of order 12 (entries +-1), stored by columns: Paley's first
 *  construction (1933), I + S with S skew-symmetric, from the squares modulo 11. */
struct Paley12
{
  float column[12][12] {};
  constexpr Paley12()
  {
    bool square[11] = {};
    for (int x = 1; x < 11; x++) square[x * x % 11] = true;
    for (int r = 0; r < 12; r++)
      for (int c = 0; c < 12; c++)
      {
        float v = 1.f; // the diagonal and the first row
        if (r != c && r > 0)
          v = c == 0 ? -1.f : (square[(r - c + 11) % 11] ? 1.f : -1.f);
        column[c][r] = v;
      }
  }
};
constexpr Paley12 kPaley12;

/** Orders with a Hadamard matrix here: 12, 24 and the powers of two. Any other order
 *  (none is offered, see Fdn::kOrders) falls back to the nested matrix. */
constexpr bool HasHadamard(int n) { return n == 12 || n == 24 || (n & (n - 1)) == 0; }

/** Column sign of the Sylvester matrix: (-1)^(i0 i1 + i2 i3), i0 the lowest bit of the
 *  line index. This quadratic pattern is not a Walsh pattern, so no row of the matrix
 *  is the pattern of an output channel (see Fdn.h). */
constexpr float HadamardSign(int i) { return ((i & (i >> 1)) ^ ((i >> 2) & (i >> 3))) & 1 ? -1.f : 1.f; }

} // namespace

void Fdn::Prepare(double sampleRate)
{
  mFs = sampleRate;
  const double maxMs = kMaxDelayMs * kMaxSize + kMaxModDepthMs + 5.;
  const int maxSamples = static_cast<int>(std::ceil(maxMs * 0.001 * mFs)) + 8;
  for (auto& line : mLines)
    line.Prepare(maxSamples);
  for (auto& ap : mLineAp)
    ap.Prepare(static_cast<int>(maxSamples * kLineAllpassShare) + 8);
  SetOrder(mOrder);
}

void Fdn::Clear()
{
  for (int i = 0; i < kMaxOrder; i++)
  {
    mLines[i].Clear();
    mLineAp[i].Clear();
    mApState[i] = 0.f;
  }
  for (auto& sec : mEq)
  {
    std::fill(std::begin(sec.z1), std::end(sec.z1), 0.f);
    std::fill(std::begin(sec.z2), std::end(sec.z2), 0.f);
  }
}

void Fdn::SetOrder(int order)
{
  mOrder = std::clamp(order, 4, kMaxOrder);
  mOrder -= mOrder % 4; // the nested matrix needs a multiple of 4

  // Base lengths: log-spaced between the min and max delays, rounded to distinct
  // primes so that the echo patterns of the lines do not line up.
  const int n = mOrder;
  double sorted[kMaxOrder];
  int lastPrime = 0;
  for (int j = 0; j < n; j++)
  {
    const double ms = kMinDelayMs * std::pow(kMaxDelayMs / kMinDelayMs, n > 1 ? double(j) / (n - 1) : 0.);
    int p = std::max(static_cast<int>(ms * 0.001 * mFs), lastPrime + 1);
    while (!IsPrime(p)) p++;
    sorted[j] = p;
    lastPrime = p;
  }
  // Spread short and long lines across the groups of 4 used by the nested matrix.
  const int groups = n / 4;
  for (int j = 0; j < n; j++)
  {
    const int line = (j % groups) * 4 + (j / groups);
    mBase[line] = sorted[j];
  }

  // Signs and gains of the input/output vectors: each channel uses half the lines.
  mIoGain = static_cast<float>(1. / std::sqrt(n / 2.));
  for (int i = 0; i < kMaxOrder; i++)
  {
    mSign[i] = ((i / 2) % 2) ? -1.f : 1.f;
    // Orthogonal to the left (even) and right (odd) vectors: within each, the
    // products of signs follow + - - + ..., which sums to zero.
    mSign3[i] = ((i / 4) % 2) ? -1.f : 1.f;
    // Walsh patterns for outputs 3 to 6.
    constexpr int kMasks[4] = { 1, 5, 6, 7 };
    for (int m = 0; m < 4; m++)
    {
      int bits = i & kMasks[m], parity = 0;
      for (; bits; bits >>= 1)
        parity ^= bits & 1;
      mSignX[m][i] = parity ? -1.f : 1.f;
    }
  }

  // Input scaling of the Hadamard matrix. Paley's rows are no Walsh patterns: no signs needed.
  for (int i = 0; i < n; i++)
    mHadamardIn[i] = static_cast<float>((n % 12 == 0 ? 1. : HadamardSign(i)) / std::sqrt(double(n)));

  // Oscillator start phases spread over the circle.
  for (int i = 0; i < kMaxOrder; i++)
  {
    const double phase = 2. * kPi * i / n;
    mOscCos[i] = static_cast<float>(std::cos(phase));
    mOscSin[i] = static_cast<float>(std::sin(phase));
  }
  // Rotation phases of the time-varying matrix: spread by the golden angle.
  for (int k = 0; k < kMaxPairs; k++)
    mRotPhase[k] = std::fmod(2.39996 * k, 2. * kPi);
  mRotCounter = 0;
  UpdateRotations();

  SetSize(1.);
  SnapDelays();
  Clear();
}

void Fdn::SetSize(double size)
{
  size = std::clamp(size, kMinSize, kMaxSize);
  for (int i = 0; i < mOrder; i++)
    mTarget[i] = mBase[i] * size;
}

void Fdn::SnapDelays()
{
  for (int i = 0; i < mOrder; i++)
  {
    mCurrent[i] = static_cast<float>(mTarget[i]);
    mApLength[i] = LineAllpassLength(mCurrent[i]);
  }
}

double Fdn::BaseMeanDelay() const
{
  double sum = 0.;
  for (int i = 0; i < mOrder; i++)
    sum += mBase[i];
  return sum / mOrder;
}

double Fdn::ShortestBaseDelay() const
{
  double m = mBase[0];
  for (int i = 1; i < mOrder; i++)
    m = std::min(m, mBase[i]);
  return m;
}

double Fdn::LongestBaseDelay() const
{
  double m = mBase[0];
  for (int i = 1; i < mOrder; i++)
    m = std::max(m, mBase[i]);
  return m;
}

double Fdn::MeanDelay() const
{
  double sum = 0.;
  for (int i = 0; i < mOrder; i++)
    sum += mTarget[i];
  return sum / mOrder;
}

void Fdn::ApplyDesign(const AttenuationDesign& design)
{
  FdnCoeffs coeffs;
  ComputeCoeffs(design, mTarget.data(), mOrder, coeffs);
  ApplyCoeffs(coeffs);
}

void Fdn::ComputeCoeffs(const AttenuationDesign& design, const double* delays, int order, FdnCoeffs& out)
{
  out.order = order;
  for (int i = 0; i < order; i++)
  {
    BiquadCoeffs sections[kEqSections];
    double broadbandDb = 0.;
    AttenuationDesigner::SectionsForDelay(design, delays[i], sections, broadbandDb);
    for (int k = 0; k < kEqSections; k++)
    {
      out.b0[k][i] = static_cast<float>(sections[k].b0);
      out.b1[k][i] = static_cast<float>(sections[k].b1);
      out.b2[k][i] = static_cast<float>(sections[k].b2);
      out.a1[k][i] = static_cast<float>(sections[k].a1);
      out.a2[k][i] = static_cast<float>(sections[k].a2);
    }
    out.lineGain[i] = static_cast<float>(std::pow(10., broadbandDb / 20.));
  }
}

void Fdn::ApplyCoeffs(const FdnCoeffs& coeffs)
{
  if (coeffs.order != mOrder)
    return;
  mLossless = false;
  for (int k = 0; k < kEqSections; k++)
  {
    for (int i = 0; i < mOrder; i++)
    {
      mEq[k].b0[i] = coeffs.b0[k][i];
      mEq[k].b1[i] = coeffs.b1[k][i];
      mEq[k].b2[i] = coeffs.b2[k][i];
      mEq[k].a1[i] = coeffs.a1[k][i];
      mEq[k].a2[i] = coeffs.a2[k][i];
    }
  }
  for (int i = 0; i < mOrder; i++)
    mLineGain[i] = coeffs.lineGain[i];
}

void Fdn::SetLossless()
{
  mLossless = true;
  for (int i = 0; i < kMaxOrder; i++)
    mLineGain[i] = 1.f;
}

void Fdn::SetModulation(double rateHz, double depthMs)
{
  // Each line runs at a slightly different rate so the modulation never lines up.
  for (int i = 0; i < kMaxOrder; i++)
  {
    const double rate = rateHz * (1. + 0.37 * i / kMaxOrder);
    const double w = 2. * kPi * rate / mFs;
    mOscRotC[i] = static_cast<float>(std::cos(w));
    mOscRotS[i] = static_cast<float>(std::sin(w));
  }
  mModDepth = static_cast<float>(std::clamp(depthMs, 0., kMaxModDepthMs) * 0.001 * mFs);
}

void Fdn::SetMatrixModulation(double rateHz, double depthRad)
{
  // Each pair turns at a slightly different rate so that the rotations never line up.
  for (int k = 0; k < kMaxPairs; k++)
    mRotInc[k] = 2. * kPi * std::max(0., rateHz) * (1. + 0.29 * k / kMaxPairs) * kMatrixUpdate / mFs;
  mRotDepthTarget = std::clamp(depthRad, 0., kMaxMatrixModRad);
}

void Fdn::UpdateRotations()
{
  // The depth glides (about 30 ms) so that a change of the setting never jumps.
  const double k = 1. - std::exp(-kMatrixUpdate / (0.03 * mFs));
  mRotDepth += (mRotDepthTarget - mRotDepth) * k;
  if (mRotDepthTarget == 0. && mRotDepth < 1e-4)
    mRotDepth = 0.;
  mRotActive = mRotDepth > 0.;
  for (int p = 0; p < kMaxPairs; p++)
  {
    const double angle = mRotDepth * std::sin(mRotPhase[p]);
    mRotC[p] = static_cast<float>(std::cos(angle));
    mRotS[p] = static_cast<float>(std::sin(angle));
    mRotPhase[p] = std::fmod(mRotPhase[p] + mRotInc[p], 2. * kPi);
  }
}

void Fdn::ApplyMatrix(MatrixType type, float* v) const
{
  const int n = mOrder;
  if (type == MatrixType::Hadamard && HasHadamard(n))
  {
    for (int i = 0; i < n; i++) v[i] *= mHadamardIn[i];
    // Butterflies over the power-of-two part of the order: the whole matrix for 4, 8,
    // 16 and 32 lines, and the factor H_2 of H_2 (x) H_12 for 24 lines.
    const int base = n % 12 == 0 ? 12 : 1;
    for (int h = base; h < n; h *= 2)
      for (int start = 0; start < n; start += 2 * h)
        for (int i = start; i < start + h; i++)
        {
          const float a = v[i], b = v[i + h];
          v[i] = a + b;
          v[i + h] = a - b;
        }
    if (base == 12)
    {
      for (int start = 0; start < n; start += 12)
      {
        float sum[12] = {};
        for (int c = 0; c < 12; c++)
          for (int r = 0; r < 12; r++)
            sum[r] += kPaley12.column[c][r] * v[start + c];
        for (int r = 0; r < 12; r++) v[start + r] = sum[r];
      }
    }
    return;
  }
  if (type == MatrixType::Householder || n == 4)
  {
    // A = I - (2/N) 1 1^T
    float sum = 0.f;
    for (int i = 0; i < n; i++) sum += v[i];
    const float s = sum * (2.f / n);
    for (int i = 0; i < n; i++) v[i] -= s;
    return;
  }

  // Nested: A = H_b (x) H_4 with b = N / 4. First H_4 inside each group of 4 ...
  const int b = n / 4;
  for (int g = 0; g < b; g++)
  {
    float* p = v + 4 * g;
    const float s = 0.5f * (p[0] + p[1] + p[2] + p[3]);
    p[0] -= s; p[1] -= s; p[2] -= s; p[3] -= s;
  }
  // ... then H_b across the groups, for each position in the group.
  const float k = 2.f / b;
  for (int j = 0; j < 4; j++)
  {
    float sum = 0.f;
    for (int g = 0; g < b; g++) sum += v[4 * g + j];
    const float s = sum * k;
    for (int g = 0; g < b; g++) v[4 * g + j] -= s;
  }
}

void Fdn::Process(const float* inL, const float* inR, float* const* out, int nOut, int nFrames)
{
  const int n = mOrder;
  // Maximum glide speed: 1/16 sample per sample (a pitch change of about 6 %).
  constexpr float kMaxGlide = 1.f / 16.f;
  float y[kMaxOrder];
  float yNext[kMaxOrder]; // feedback through the next matrix during a cross-fade

  // A new matrix was chosen: start a cross-fade (unless one is still running).
  if (mMatrixFade <= 0.f && mMatrixTarget != mMatrix)
  {
    mMatrixNext = mMatrixTarget;
    mMatrixFade = 1.f;
  }
  const float matrixStep = static_cast<float>(1. / (0.001 * kMatrixFadeMs * mFs));

  // Line all-pass gain: glides linearly, sample by sample, over kLineApGlideMs for the full range.
  const float apStep = static_cast<float>(kMaxLineAllpassGain / (0.001 * kLineApGlideMs * mFs));

  for (int s = 0; s < nFrames; s++)
  {
    mLineApGain += std::clamp(mLineApTarget - mLineApGain, -apStep, apStep);
    const float g = mLineApGain;
    // 1. Read every line (modulated, gliding delay), then its all-pass.
    for (int i = 0; i < n; i++)
    {
      const float diff = static_cast<float>(mTarget[i]) - mCurrent[i];
      mCurrent[i] += std::clamp(diff, -kMaxGlide, kMaxGlide);

      // Rotate the oscillator: (c, s) <- (c, s) * e^{jw}
      const float c = mOscCos[i] * mOscRotC[i] - mOscSin[i] * mOscRotS[i];
      const float sn = mOscSin[i] * mOscRotC[i] + mOscCos[i] * mOscRotS[i];
      mOscCos[i] = c;
      mOscSin[i] = sn;

      // The loop delay is the line (read here) plus the line all-pass. The all-pass keeps
      // its length while the delay glides (a new length would skip a sample): the
      // gliding line absorbs the change, and the length only follows a size change
      // that more than doubles or halves it.
      const int apTarget = LineAllpassLength(mCurrent[i]);
      if (2 * apTarget < mApLength[i] || apTarget > 2 * mApLength[i])
        mApLength[i] = apTarget;
      const int apLength = mApLength[i];
      // First-order all-pass interpolation: integer part di, fraction in [0.5, 1.5).
      const float d = mCurrent[i] - static_cast<float>(apLength) + mModDepth * sn;
      const int di = static_cast<int>(d - 0.5f);
      const float frac = d - static_cast<float>(di);
      const float eta = (1.f - frac) / (1.f + frac);
      const float x0 = mLines[i].Read(di);
      const float x1 = mLines[i].Read(di + 1); // the previous input of the interpolator
      const float v = eta * x0 + x1 - eta * mApState[i];
      mApState[i] = v;

      // Line all-pass (Schroeder): a plain delay of apLength samples when the gain is 0.
      const float delayed = mLineAp[i].Read(apLength);
      const float w = v + g * delayed;
      mLineAp[i].Write(w);
      y[i] = delayed - g * w;
    }

    // 2. Attenuation filters: one section at a time across all lines (vectorizable).
    if (!mLossless)
    {
      for (auto& sec : mEq)
      {
        for (int i = 0; i < n; i++)
        {
          const float x = y[i];
          const float yo = sec.b0[i] * x + sec.z1[i];
          sec.z1[i] = sec.b1[i] * x - sec.a1[i] * yo + sec.z2[i];
          sec.z2[i] = sec.b2[i] * x - sec.a2[i] * yo;
          y[i] = yo;
        }
      }
      for (int i = 0; i < n; i++)
        y[i] *= mLineGain[i];
    }

    // 3. Outputs: even lines to the left, odd lines to the right, all lines to the third.
    float l = 0.f, r = 0.f, cOut = 0.f;
    for (int i = 0; i < n; i += 2)
    {
      l += mSign[i] * y[i];
      r += mSign[i + 1] * y[i + 1];
    }
    out[0][s] += l * mIoGain;
    out[1][s] += r * mIoGain;
    if (nOut > 2)
    {
      for (int i = 0; i < n; i++)
        cOut += mSign3[i] * y[i];
      out[2][s] += cOut * mIoGain * 0.70710678f; // N lines instead of N/2
      for (int m = 0; m + 3 < nOut && m < 4; m++)
      {
        float v = 0.f;
        for (int i = 0; i < n; i++)
          v += mSignX[m][i] * y[i];
        out[3 + m][s] += v * mIoGain * 0.70710678f;
      }
    }

    // 4. Feedback through the orthogonal matrix (after the time-varying rotations), plus the input.
    if (mRotActive)
    {
      for (int p = 0; 2 * p + 1 < n; p++)
      {
        const float a = y[2 * p], b = y[2 * p + 1];
        y[2 * p] = mRotC[p] * a - mRotS[p] * b;
        y[2 * p + 1] = mRotS[p] * a + mRotC[p] * b;
      }
    }
    if (++mRotCounter >= kMatrixUpdate)
    {
      mRotCounter = 0;
      UpdateRotations();
    }
    if (mMatrixFade > 0.f)
    {
      std::copy(y, y + n, yNext);
      ApplyMatrix(mMatrix, y);
      ApplyMatrix(mMatrixNext, yNext);
      for (int i = 0; i < n; i++)
        y[i] = yNext[i] + mMatrixFade * (y[i] - yNext[i]);
      mMatrixFade -= matrixStep;
      if (mMatrixFade <= 0.f)
      {
        mMatrixFade = 0.f;
        mMatrix = mMatrixNext;
      }
    }
    else
      ApplyMatrix(mMatrix, y);

    const float xl = inL[s] * mIoGain;
    const float xr = inR[s] * mIoGain;
    for (int i = 0; i < n; i += 2)
    {
      mLines[i].Write(y[i] + mSign[i] * xl);
      mLines[i + 1].Write(y[i + 1] + mSign[i + 1] * xr);
    }
  }

  // Keep the oscillators on the unit circle despite rounding.
  mRenormCounter += nFrames;
  if (mRenormCounter > 4096)
  {
    mRenormCounter = 0;
    for (int i = 0; i < kMaxOrder; i++)
    {
      const float mag = std::sqrt(mOscCos[i] * mOscCos[i] + mOscSin[i] * mOscSin[i]);
      if (mag > 0.f) { mOscCos[i] /= mag; mOscSin[i] /= mag; }
    }
  }
}

void Fdn::OutputGains(int out, float* gains) const
{
  // The same gains as in Process (step 3).
  for (int i = 0; i < mOrder; i++)
  {
    if (out < 2)
      gains[i] = i % 2 == out ? mSign[i] * mIoGain : 0.f;
    else
      gains[i] = (out == 2 ? mSign3[i] : mSignX[out - 3][i]) * mIoGain * 0.70710678f;
  }
}

double Fdn::StoredEnergy() const
{
  double e = 0.;
  for (int i = 0; i < mOrder; i++)
  {
    // Line and all-pass buffer (a plain delay when the all-pass gain is 0).
    const int ap = mApLength[i];
    const int d = static_cast<int>(std::lround(mCurrent[i])) - ap;
    for (int k = 1; k <= d; k++)
    {
      const double v = mLines[i].Read(k);
      e += v * v;
    }
    // The all-pass keeps (1 - g^2) sum(v^2) constant: x^2 - y^2 = (1 - g^2)(v[n]^2 - v[n - M]^2).
    const double w = 1. - static_cast<double>(mLineApGain) * mLineApGain;
    for (int k = 1; k <= ap; k++)
    {
      const double v = mLineAp[i].Read(k);
      e += w * v * v;
    }
  }
  return e;
}

} // namespace vr::dsp

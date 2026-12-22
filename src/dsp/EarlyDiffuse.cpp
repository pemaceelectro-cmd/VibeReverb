// VibeReverb - early diffuse field (see EarlyDiffuse.h).
#include "dsp/EarlyDiffuse.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <xmmintrin.h>

namespace vr::dsp {

namespace {

constexpr double kSmoothTimeS = 0.06; // tap gain smoothing (same as the engine's parameters)

/** Small deterministic generator (the taps must be the same in every session). */
struct Lcg
{
  uint32_t state;
  explicit Lcg(uint32_t seed) : state(seed) {}
  double Next() // uniform in [0, 1)
  {
    state = state * 1664525u + 1013904223u;
    return (state >> 8) * (1. / 16777216.);
  }
};

} // namespace

double DiffuseEnvelope::EnergyAt(double t) const
{
  if (scattering <= 0. || energyPerSample <= 0. || t < startS || t >= fadeEndS)
    return 0.;
  // Decay of the room's field since the emission (physical time).
  const double physical = std::max(0., t + timeOffsetS);
  const double decay = std::exp(-13.8155 * physical / std::max(midRt, 0.01));
  // Share of the field that the image sources do not render. The number of
  // reflections since the emission is taken as Poisson-distributed around its mean n:
  // P_k = exp(-n) n^k / k!, and a path keeps (1 - s)^k of its energy specular.
  const double s = std::min(scattering, 1.);
  const double q = 1. - s;
  const double n = physical * reflectionsPerS;
  const double specular = std::exp(-n * s);                                        // all orders
  const double rendered = std::exp(-n) * (1. + n * q + 0.5 * n * n * q * q);       // orders 0 to 2
  const double higherOrders = std::max(0., specular - rendered);                   // orders 3 and up
  const double share = (1. - specular) + higherOrders * std::min(1., s / kFullHigherOrders);
  // Hand-over to the late reverb.
  double fade = 1.;
  if (t > fadeStartS)
  {
    const double x = (t - fadeStartS) / std::max(fadeEndS - fadeStartS, 1e-4);
    const double c = std::cos(0.5 * kPi * std::min(x, 1.));
    fade = c * c;
  }
  return energyPerSample * decay * share * fade;
}

void EarlyDiffuse::Prepare(double sampleRate)
{
  mFs = sampleRate;
  const int maxDelay = static_cast<int>(kMaxLengthS * mFs) + 1;
  int size = 16;
  while (size < maxDelay + kMaxChunk + 2)
    size <<= 1;
  mSize = size;
  for (auto& line : mLine)
    line.assign(static_cast<size_t>(2 * size), 0.f);
  mWrite = 0;

  // Taps: random spacing around kMinSpacingMs + kSpacingGrowth * t (denser at the
  // start, where the field must sound smooth on its own), random signs, sources
  // alternating, groups dealt in a random order every kGroups taps (so that each
  // group, hence each Hadamard sign, gets the same share of every stretch of time).
  Lcg rng(0x9E3779B9u);
  mTaps.clear();
  int source = 0;
  int deck[kGroups];
  int dealt = kGroups;
  double t = rng.Next() * kMinSpacingMs * 0.001; // seconds
  while (t < kMaxLengthS)
  {
    if (dealt == kGroups)
    {
      for (int m = 0; m < kGroups; m++)
        deck[m] = m;
      for (int m = kGroups - 1; m > 0; m--)
        std::swap(deck[m], deck[static_cast<int>(rng.Next() * (m + 1))]);
      dealt = 0;
    }
    const double spacingS = kMinSpacingMs * 0.001 + kSpacingGrowth * t;
    Tap tap;
    tap.delay = static_cast<int>(t * mFs + 0.5);
    tap.source = source;
    tap.group = deck[dealt++];
    tap.sign = rng.Next() < 0.5 ? -1.f : 1.f;
    tap.spacing = static_cast<float>(spacingS * mFs);
    if (mTaps.empty() || tap.delay > mTaps.back().delay)
      mTaps.push_back(tap);
    source = 1 - source;
    t += spacingS * (0.5 + rng.Next());
  }
  mGain.assign(mTaps.size(), 0.f);
  mTarget.assign(mTaps.size(), 0.f);
  mHi = mTargetHi = 0;
  for (auto& ch : mEq)
    for (auto& bq : ch)
      bq.SetCoeffs(BiquadCoeffs {});
  mEqGain = 1.f;
  mSnap = true;
  Clear();
}

void EarlyDiffuse::Clear()
{
  for (auto& line : mLine)
    std::fill(line.begin(), line.end(), 0.f);
  for (auto& ch : mEq)
    for (auto& bq : ch)
      bq.Clear();
}

void EarlyDiffuse::Configure(const DiffuseEnvelope& env)
{
  double sumE = 0., sumEt = 0.;
  int hi = 0;
  for (size_t k = 0; k < mTaps.size(); k++)
  {
    const double t = mTaps[k].delay / mFs;
    if (t >= env.fadeEndS)
    {
      std::fill(mTarget.begin() + static_cast<std::ptrdiff_t>(k), mTarget.end(), 0.f);
      break;
    }
    const double e = env.EnergyAt(t);
    // sqrt(2): each source feeds every other tap.
    mTarget[k] = static_cast<float>(mTaps[k].sign * std::sqrt(2. * e * mTaps[k].spacing));
    if (e > 0.)
    {
      hi = static_cast<int>(k) + 1;
      sumE += e * mTaps[k].spacing;
      sumEt += e * mTaps[k].spacing * (t + env.timeOffsetS);
    }
  }
  mTargetHi = hi;
  mHi = std::max(mHi, hi);
  mCentroidS = sumE > 0. ? sumEt / sumE : std::max(0., env.startS + env.timeOffsetS);
}

void EarlyDiffuse::Snap()
{
  mGain = mTarget;
  mHi = mTargetHi;
  mSnap = false;
}

float DecayColour(const AttenuationDesign& design, double seconds, double midRt, double fs, BiquadCoeffs (&sections)[kEqSections])
{
  const double t = std::max(0., seconds);
  double broadbandDb = 0.;
  AttenuationDesigner::SectionsForDelay(design, t * fs, sections, broadbandDb);
  broadbandDb += 60. * t / std::max(midRt, 0.01);
  return static_cast<float>(std::pow(10., std::clamp(broadbandDb, -60., 24.) / 20.));
}

void EarlyDiffuse::SetSpectrum(const AttenuationDesign& design, double centroidS, double midRt)
{
  // The tap gains already decay with the mid-band time: only the colour relative to it is applied here.
  BiquadCoeffs sections[kEqSections];
  mEqGain = DecayColour(design, centroidS, midRt, mFs, sections);
  for (auto& ch : mEq)
    for (int k = 0; k < kEqSections; k++)
      ch[k].SetCoeffs(sections[k]);
}

void EarlyDiffuse::Process(const float* inL, const float* inR, float* const* out, int nChannels, int n)
{
  // Inputs through the spectrum filter, written twice so that every block read
  // below is contiguous. Always done, so that the lines are ready when the field starts.
  for (int i = 0; i < n; i++)
  {
    float l = inL[i], r = inR[i];
    for (int k = 0; k < kEqSections; k++)
    {
      l = mEq[0][static_cast<size_t>(k)].Process(l);
      r = mEq[1][static_cast<size_t>(k)].Process(r);
    }
    l *= mEqGain;
    r *= mEqGain;
    mLine[0][static_cast<size_t>(mWrite)] = mLine[0][static_cast<size_t>(mWrite + mSize)] = l;
    mLine[1][static_cast<size_t>(mWrite)] = mLine[1][static_cast<size_t>(mWrite + mSize)] = r;
    mWrite = (mWrite + 1) & (mSize - 1);
  }
  nChannels = std::clamp(nChannels, 0, kMaxChannels);
  for (int c = 0; c < nChannels; c++)
    std::fill(out[c], out[c] + n, 0.f);
  if (mSnap)
    Snap();

  if (mHi == 0)
    return;

  // --- Taps, summed into their groups ---
  for (auto& g : mGroup)
    std::fill(g, g + n, 0.f);
  const float k = static_cast<float>(1. - std::exp(-n / (kSmoothTimeS * mFs)));
  const float invN = 1.f / static_cast<float>(n);
  const int n4 = n & ~3;
  int last = 0;
  for (int t = 0; t < mHi; t++)
  {
    const float g0 = mGain[static_cast<size_t>(t)];
    const float tg = mTarget[static_cast<size_t>(t)];
    float g1 = g0 + (tg - g0) * k;
    if (std::abs(g1 - tg) < 1e-9f)
      g1 = tg;
    mGain[static_cast<size_t>(t)] = g1;
    if (g0 == 0.f && g1 == 0.f)
      continue;
    last = t + 1;
    // Sample i of the block (the newest is n - 1) reads the input written
    // delay + n - 1 - i samples ago: a contiguous run of the mirrored line.
    const Tap& tap = mTaps[static_cast<size_t>(t)];
    const int start = (mWrite - n - tap.delay) & (mSize - 1);
    const float* __restrict p = mLine[static_cast<size_t>(tap.source)].data() + start;
    float* __restrict y = mGroup[tap.group];
    // Gain ramp from g0 to g1 over the block, four samples at a time.
    const float step = (g1 - g0) * invN;
    __m128 vg = _mm_setr_ps(g0 + step, g0 + 2.f * step, g0 + 3.f * step, g0 + 4.f * step);
    const __m128 vstep = _mm_set1_ps(4.f * step);
    for (int i = 0; i < n4; i += 4)
    {
      _mm_storeu_ps(y + i, _mm_add_ps(_mm_loadu_ps(y + i), _mm_mul_ps(vg, _mm_loadu_ps(p + i))));
      vg = _mm_add_ps(vg, vstep);
    }
    for (int i = n4; i < n; i++)
      y[i] += (g0 + step * static_cast<float>(i + 1)) * p[i];
  }
  mHi = std::max(last, mTargetHi);

  // --- Channels: Hadamard sign rows over the groups ---
  for (int c = 0; c < nChannels; c++)
  {
    float* y = out[c];
    for (int m = 0; m < kGroups; m++)
    {
      const float* g = mGroup[m];
      // Row c of the Sylvester-Hadamard matrix: (-1)^popcount(c & m).
      int bits = c & m, parity = 0;
      for (; bits; bits &= bits - 1)
        parity ^= 1;
      if (parity)
        for (int i = 0; i < n; i++) y[i] -= g[i];
      else
        for (int i = 0; i < n; i++) y[i] += g[i];
    }
  }
}

} // namespace vr::dsp

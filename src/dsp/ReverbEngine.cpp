// VibeReverb - reverb engine (see ReverbEngine.h).
#include "dsp/ReverbEngine.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

namespace {

constexpr int kChunk = 64;                 // processing chunk, sets the smoothing rate
constexpr double kSmoothTimeS = 0.06;      // time constant of the parameter smoothing
constexpr double kOrderFadeS = 0.12;       // crossfade length for FDN order changes

// All-pass delays (ms), mutually different between left and right.
constexpr double kDiffuseMsL[4] = { 3.1, 4.7, 7.3, 11.3 };
constexpr double kDiffuseMsR[4] = { 3.7, 5.3, 8.1, 12.1 };
constexpr double kOutMsL[2] = { 1.7, 4.3 };
constexpr double kOutMsR[2] = { 2.3, 5.1 };
constexpr float kOutAllpassGain = 0.5f;

double SmoothLog(double current, double target, double k)
{
  return std::exp(std::log(current) + (std::log(target) - std::log(current)) * k);
}

bool Differs(double a, double b, double relTol) { return std::abs(a - b) > relTol * std::abs(b); }

} // namespace

void ReverbEngine::Prepare(double sampleRate)
{
  mFs = sampleRate;
  for (auto& f : mFdn)
    f.Prepare(mFs);

  const int maxPre = static_cast<int>(kMaxPreDelayMs * 0.001 * mFs) + 8;
  mPreDelayL.Prepare(maxPre);
  mPreDelayR.Prepare(maxPre);

  for (int i = 0; i < 4; i++)
  {
    mDiffuseL[i].Prepare(static_cast<int>(kDiffuseMsL[i] * 0.001 * mFs) + 2);
    mDiffuseR[i].Prepare(static_cast<int>(kDiffuseMsR[i] * 0.001 * mFs) + 2);
    mDiffuseL[i].SetDelay(static_cast<int>(kDiffuseMsL[i] * 0.001 * mFs));
    mDiffuseR[i].SetDelay(static_cast<int>(kDiffuseMsR[i] * 0.001 * mFs));
  }
  for (int i = 0; i < 2; i++)
  {
    mOutAllpassL[i].Prepare(static_cast<int>(kOutMsL[i] * 0.001 * mFs) + 2);
    mOutAllpassR[i].Prepare(static_cast<int>(kOutMsR[i] * 0.001 * mFs) + 2);
    mOutAllpassL[i].SetDelay(static_cast<int>(kOutMsL[i] * 0.001 * mFs));
    mOutAllpassR[i].SetDelay(static_cast<int>(kOutMsR[i] * 0.001 * mFs));
    mOutAllpassL[i].SetGain(kOutAllpassGain);
    mOutAllpassR[i].SetGain(kOutAllpassGain);
  }

  mBufL.assign(kChunk, 0.f);
  mBufR.assign(kChunk, 0.f);
  mFadeL.assign(kChunk, 0.f);
  mFadeR.assign(kChunk, 0.f);
  mFadeLength = std::max(1, static_cast<int>(kOrderFadeS * mFs));

  Reset();
}

void ReverbEngine::ConfigureFdn(Fdn& fdn, const ReverbSettings& s, bool snap)
{
  if (fdn.GetOrder() != s.order)
    fdn.SetOrder(s.order);
  fdn.SetMatrix(s.matrix);
  fdn.SetSize(s.size);
  if (snap)
    fdn.SnapDelays();
  fdn.SetModulation(s.modRateHz, s.modDepthMs);
}

void ReverbEngine::Redesign(Fdn& fdn)
{
  BandArray rt;
  for (int k = 0; k < kNumDecayBands; k++)
    rt[k] = mSmoothed.rt60[k] * mSmoothed.decayScale;
  mDesign = AttenuationDesigner::Design(mSmoothed.bandFreqs, rt, mFs, fdn.MeanDelay());
  fdn.ApplyDesign(mDesign);
  mDesigned = mSmoothed;
  mSamplesSinceDesign = 0;
}

void ReverbEngine::Reset()
{
  mSmoothed = mTarget;
  mActive = 0;
  mFadeRemaining = 0;
  for (auto& f : mFdn)
  {
    ConfigureFdn(f, mSmoothed, true);
    f.Clear();
  }
  Redesign(mFdn[0]);
  mFdn[1].ApplyDesign(mDesign);

  mPreDelayL.Clear();
  mPreDelayR.Clear();
  mPreDelayCurrent = static_cast<float>(mSmoothed.preDelayMs * 0.001 * mFs);
  for (auto& a : mDiffuseL) a.Clear();
  for (auto& a : mDiffuseR) a.Clear();
  for (auto& a : mOutAllpassL) a.Clear();
  for (auto& a : mOutAllpassR) a.Clear();
  mDiffusionGain = static_cast<float>(0.75 * mSmoothed.diffusion);
  mWidth = static_cast<float>(mSmoothed.width);
}

void ReverbEngine::UpdateSmoothed(int n, bool snap)
{
  const double k = snap ? 1. : 1. - std::exp(-n / (kSmoothTimeS * mFs));
  ReverbSettings& s = mSmoothed;
  const ReverbSettings& t = mTarget;

  for (int b = 0; b < kNumDecayBands; b++)
  {
    s.rt60[b] = SmoothLog(s.rt60[b], std::clamp(t.rt60[b], kMinRt60, kMaxRt60), k);
    s.bandFreqs[b] = SmoothLog(s.bandFreqs[b], std::clamp(t.bandFreqs[b], kMinBandFreq, kMaxBandFreq), k);
  }
  s.decayScale = SmoothLog(s.decayScale, std::max(0.01, t.decayScale), k);
  s.size = SmoothLog(s.size, std::clamp(t.size, 0.25, Fdn::kMaxSize), k);
  s.preDelayMs = t.preDelayMs;     // glides in samples in ProcessChunk
  s.diffusion = s.diffusion + (t.diffusion - s.diffusion) * k;
  s.width = s.width + (t.width - s.width) * k;
  s.modRateHz = t.modRateHz;
  s.modDepthMs = s.modDepthMs + (t.modDepthMs - s.modDepthMs) * k;
  s.matrix = t.matrix;
  // s.order changes only through the crossfade below.
}

void ReverbEngine::Process(const float* inL, const float* inR, float* wetL, float* wetR, int nFrames)
{
  for (int pos = 0; pos < nFrames; pos += kChunk)
  {
    const int n = std::min(kChunk, nFrames - pos);
    ProcessChunk(inL + pos, inR + pos, wetL + pos, wetR + pos, n);
  }
}

void ReverbEngine::ProcessChunk(const float* inL, const float* inR, float* wetL, float* wetR, int n)
{
  UpdateSmoothed(n, false);

  // --- FDN order change: start a crossfade to a fresh network of the new order ---
  if (mTarget.order != mSmoothed.order && mFadeRemaining == 0)
  {
    mSmoothed.order = mTarget.order;
    Fdn& next = mFdn[1 - mActive];
    ConfigureFdn(next, mSmoothed, true);
    next.Clear();
    Redesign(next);
    mActive = 1 - mActive;
    mFadeRemaining = mFadeLength;
  }

  Fdn& fdn = mFdn[mActive];
  fdn.SetMatrix(mSmoothed.matrix);
  fdn.SetSize(mSmoothed.size);
  fdn.SetModulation(mSmoothed.modRateHz, mSmoothed.modDepthMs);

  // --- Redesign the attenuation filters when the decay or the size moved ---
  mSamplesSinceDesign += n;
  bool changed = Differs(mSmoothed.decayScale, mDesigned.decayScale, 1e-4) || Differs(mSmoothed.size, mDesigned.size, 1e-4);
  for (int b = 0; b < kNumDecayBands && !changed; b++)
    changed = Differs(mSmoothed.rt60[b], mDesigned.rt60[b], 1e-4) || Differs(mSmoothed.bandFreqs[b], mDesigned.bandFreqs[b], 1e-4);
  if (changed && mSamplesSinceDesign >= kDesignInterval)
    Redesign(fdn);

  // --- Pre-delay (gliding) and input diffusion ---
  const float preTarget = static_cast<float>(std::clamp(mSmoothed.preDelayMs, 0., kMaxPreDelayMs) * 0.001 * mFs);
  const float diffTarget = static_cast<float>(0.75 * mSmoothed.diffusion);
  const float diffStep = (diffTarget - mDiffusionGain) / n;
  for (int i = 0; i < n; i++)
  {
    mPreDelayCurrent += std::clamp(preTarget - mPreDelayCurrent, -0.25f, 0.25f);
    mPreDelayL.Write(inL[i]);
    mPreDelayR.Write(inR[i]);
    float l, r;
    if (mPreDelayCurrent < 2.f)
    {
      l = inL[i];
      r = inR[i];
    }
    else
    {
      l = mPreDelayL.ReadCubic(mPreDelayCurrent);
      r = mPreDelayR.ReadCubic(mPreDelayCurrent);
    }
    mDiffusionGain += diffStep;
    for (int a = 0; a < 4; a++)
    {
      mDiffuseL[a].SetGain(mDiffusionGain);
      mDiffuseR[a].SetGain(mDiffusionGain);
      l = mDiffuseL[a].Process(l);
      r = mDiffuseR[a].Process(r);
    }
    mBufL[i] = l;
    mBufR[i] = r;
  }

  // --- FDN (with crossfade from the previous network after an order change) ---
  std::fill(wetL, wetL + n, 0.f);
  std::fill(wetR, wetR + n, 0.f);
  // Copy the diffused input first: wetL/wetR may alias the input buffers.
  fdn.Process(mBufL.data(), mBufR.data(), wetL, wetR, n);
  if (mFadeRemaining > 0)
  {
    std::fill(mFadeL.begin(), mFadeL.begin() + n, 0.f);
    std::fill(mFadeR.begin(), mFadeR.begin() + n, 0.f);
    static const float kSilence[kChunk] = {};
    mFdn[1 - mActive].Process(kSilence, kSilence, mFadeL.data(), mFadeR.data(), n); // old tail, no new input
    for (int i = 0; i < n; i++)
    {
      const float t = 1.f - static_cast<float>(std::max(0, mFadeRemaining - i)) / mFadeLength;
      // Equal-power crossfade between the old and the new network.
      const float gNew = std::sin(t * 1.5707963f);
      const float gOld = std::cos(t * 1.5707963f);
      wetL[i] = gNew * wetL[i] + gOld * mFadeL[i];
      wetR[i] = gNew * wetR[i] + gOld * mFadeR[i];
    }
    mFadeRemaining = std::max(0, mFadeRemaining - n);
  }

  // --- Output all-pass and width (mid/side) ---
  const float widthTarget = static_cast<float>(mSmoothed.width);
  const float widthStep = (widthTarget - mWidth) / n;
  for (int i = 0; i < n; i++)
  {
    float l = wetL[i], r = wetR[i];
    for (int a = 0; a < 2; a++)
    {
      l = mOutAllpassL[a].Process(l);
      r = mOutAllpassR[a].Process(r);
    }
    mWidth += widthStep;
    const float mid = 0.5f * (l + r);
    const float side = 0.5f * (l - r) * mWidth;
    wetL[i] = mid + side;
    wetR[i] = mid - side;
  }
}

} // namespace vr::dsp

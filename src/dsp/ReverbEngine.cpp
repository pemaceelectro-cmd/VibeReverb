// VibeReverb - reverb engine (see ReverbEngine.h).
#include "dsp/ReverbEngine.h"

#include "acoustics/AirAbsorption.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace vr::dsp {

namespace {

constexpr int kChunk = EarlyReflections::kMaxChunk; // processing chunk, sets the smoothing rate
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

  const int maxPre = static_cast<int>(kMaxPreDelayMs * 0.001 * mFs) + kChunk + 8;
  mPreDelayL.Prepare(maxPre);
  mPreDelayR.Prepare(maxPre);
  const int maxLate = static_cast<int>(kMaxLateDelayS * mFs) + kChunk + 8;
  mLateDelayL.Prepare(maxLate);
  mLateDelayR.Prepare(maxLate);
  mEarly.Prepare(mFs, kMaxEarlyDelayS);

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

  for (auto* v : { &mPreL, &mPreR, &mBufL, &mBufR, &mFadeL, &mFadeR, &mEarlyL, &mEarlyR })
    v->assign(kChunk, 0.f);
  mFadeLength = std::max(1, static_cast<int>(kOrderFadeS * mFs));

  Reset();
}

void ReverbEngine::SetSettings(const ReverbSettings& settings)
{
  // A byte comparison is enough: a spurious difference only costs one update.
  if (std::memcmp(&settings, &mTarget, sizeof(ReverbSettings)) != 0)
  {
    mTarget = settings;
    mTargetChanged = true;
  }
}

void ReverbEngine::UpdateDerived(bool snap)
{
  const ReverbSettings& s = mTarget;
  Derived& d = mDerived;
  d.freqs = AttenuationDesigner::SanitizeFreqs(s.bandFreqs, mFs);
  d.rt60 = acoustics::EffectiveRt60(s.decayMode, s.room, d.freqs, s.rt60, s.trims, s.decayScale);

  // Early reflections (geometry, taps, class filters).
  mEarlyInfo = mEarly.Configure(s.room, d.freqs, s.stereoSource, s.spatialization, snap);
  d.earlyGain = s.earlyGain;

  // FDN delays follow the mean free path of the room.
  const acoustics::RoomGeometry g = acoustics::MakeGeometry(s.room);
  const double c = acoustics::SpeedOfSound(s.room.temperatureC);
  const Fdn& fdn = mFdn[mActive];
  const double baseMean = fdn.BaseMeanDelay();
  d.fdnSize = std::clamp(g.MeanFreePath() / c * mFs / std::max(1., baseMean), Fdn::kMinSize, Fdn::kMaxSize);

  // The late reverb starts around the median order-2 reflection: its input is
  // delayed so that the first outputs of the shortest line arrive then.
  const double shortestLineS = fdn.ShortestBaseDelay() * d.fdnSize / mFs;
  const double startS = std::max(0., mEarlyInfo.mixingTimeS - mEarlyInfo.commonDelayS - shortestLineS);
  d.lateDelay = std::min(startS, kMaxLateDelayS) * mFs;

  // Level: a diffuse field of energy 4 pi c / V per second (image-source density
  // times 1/r^2, for a source of unit level at 1 m), decayed to the mixing time.
  // An FDN fed with unit energy outputs about 1 / (N m) per sample per channel.
  double logRt = 0.;
  for (int k = 4; k <= 8; k++)
    logRt += std::log(d.rt60[k]);
  const double midRt = std::exp(logRt / 5.);
  const double nm = mOrder * baseMean * d.fdnSize;
  const double diffuse = MakeOrtfPair(g.listener, g.yawDeg)[0].DiffuseEnergy();
  const double fieldPerSample = 4. * kPi * c / (g.Volume() * mFs);
  const double decayToStart = std::exp(-6.9078 * mEarlyInfo.mixingTimeS / midRt);
  d.lateGain = std::sqrt(fieldPerSample * nm * diffuse) * decayToStart * mEarlyInfo.commonGain * s.lateGain;

  d.diffusion = s.diffusion;
  d.width = s.width;
  d.modDepthMs = s.modDepthMs;

  mTargetChanged = false;
  mSamplesSinceDerived = 0;
}

void ReverbEngine::ConfigureFdn(Fdn& fdn, bool snap)
{
  if (fdn.GetOrder() != mOrder)
    fdn.SetOrder(mOrder);
  fdn.SetMatrix(mTarget.matrix);
  fdn.SetSize(mSmoothed.fdnSize);
  if (snap)
    fdn.SnapDelays();
  fdn.SetModulation(mTarget.modRateHz, mSmoothed.modDepthMs);
}

void ReverbEngine::Redesign(Fdn& fdn)
{
  mDesign = AttenuationDesigner::Design(mSmoothed.freqs, mSmoothed.rt60, mFs, fdn.MeanDelay());
  fdn.ApplyDesign(mDesign);
  mDesigned = mSmoothed;
  mSamplesSinceDesign = 0;
}

void ReverbEngine::Reset()
{
  mOrder = mTarget.order;
  mActive = 0;
  mFadeRemaining = 0;
  for (auto& f : mFdn)
    if (f.GetOrder() != mOrder)
      f.SetOrder(mOrder);

  mEarly.Clear();
  UpdateDerived(true);
  mSmoothed = mDerived;
  for (auto& f : mFdn)
  {
    ConfigureFdn(f, true);
    f.Clear();
  }
  Redesign(mFdn[0]);
  mFdn[1].ApplyDesign(mDesign);

  mPreDelayL.Clear();
  mPreDelayR.Clear();
  mLateDelayL.Clear();
  mLateDelayR.Clear();
  mPreDelayCurrent = static_cast<float>(std::clamp(mTarget.preDelayMs, 0., kMaxPreDelayMs) * 0.001 * mFs);
  mLateDelayCurrent = static_cast<float>(mSmoothed.lateDelay);
  mLateGain = static_cast<float>(mSmoothed.lateGain);
  mEarlyGain = static_cast<float>(mSmoothed.earlyGain);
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
  Derived& s = mSmoothed;
  const Derived& t = mDerived;
  for (int b = 0; b < kNumDecayBands; b++)
  {
    s.rt60[b] = SmoothLog(s.rt60[b], t.rt60[b], k);
    s.freqs[b] = SmoothLog(s.freqs[b], t.freqs[b], k);
  }
  s.fdnSize = SmoothLog(s.fdnSize, t.fdnSize, k);
  s.lateDelay = t.lateDelay;  // glides in samples in ProcessChunk
  s.lateGain = t.lateGain;    // ramps per chunk
  s.earlyGain = t.earlyGain;  // ramps per chunk
  s.diffusion += (t.diffusion - s.diffusion) * k;
  s.width += (t.width - s.width) * k;
  s.modDepthMs += (t.modDepthMs - s.modDepthMs) * k;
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
  // --- Derived data: recomputed when the settings changed, at most every kDesignInterval ---
  mSamplesSinceDerived += n;
  if (mTargetChanged && mSamplesSinceDerived >= kDesignInterval)
    UpdateDerived(false);
  UpdateSmoothed(n, false);

  // --- FDN order change: start a crossfade to a fresh network of the new order ---
  if (mTarget.order != mOrder && mFadeRemaining == 0)
  {
    mOrder = mTarget.order;
    Fdn& next = mFdn[1 - mActive];
    ConfigureFdn(next, true);
    next.Clear();
    Redesign(next);
    mActive = 1 - mActive;
    mFadeRemaining = mFadeLength;
    mTargetChanged = true; // the late level depends on the order
  }

  Fdn& fdn = mFdn[mActive];
  fdn.SetMatrix(mTarget.matrix);
  fdn.SetSize(mSmoothed.fdnSize);
  fdn.SetModulation(mTarget.modRateHz, mSmoothed.modDepthMs);

  // --- Redesign the attenuation filters when the decay or the size moved ---
  mSamplesSinceDesign += n;
  bool changed = Differs(mSmoothed.fdnSize, mDesigned.fdnSize, 1e-4);
  for (int b = 0; b < kNumDecayBands && !changed; b++)
    changed = Differs(mSmoothed.rt60[b], mDesigned.rt60[b], 1e-4) || Differs(mSmoothed.freqs[b], mDesigned.freqs[b], 1e-4);
  if (changed && mSamplesSinceDesign >= kDesignInterval)
    Redesign(fdn);

  // --- Pre-delay (gliding) ---
  const float preTarget = static_cast<float>(std::clamp(mTarget.preDelayMs, 0., kMaxPreDelayMs) * 0.001 * mFs);
  for (int i = 0; i < n; i++)
  {
    mPreDelayCurrent += std::clamp(preTarget - mPreDelayCurrent, -0.25f, 0.25f);
    mPreDelayL.Write(inL[i]);
    mPreDelayR.Write(inR[i]);
    if (mPreDelayCurrent < 1.f)
    {
      mPreL[i] = inL[i];
      mPreR[i] = inR[i];
    }
    else
    {
      // Read(1) is the sample just written, so a delay of D samples reads D + 1.
      mPreL[i] = mPreDelayL.ReadCubic(mPreDelayCurrent + 1.f);
      mPreR[i] = mPreDelayR.ReadCubic(mPreDelayCurrent + 1.f);
    }
  }

  // --- Early reflections ---
  if (mEarlyOn)
    mEarly.Process(mPreL.data(), mPreR.data(), mEarlyL.data(), mEarlyR.data(), n);
  else
  {
    std::fill(mEarlyL.begin(), mEarlyL.begin() + n, 0.f);
    std::fill(mEarlyR.begin(), mEarlyR.begin() + n, 0.f);
  }

  // --- Late input: delay to the mixing time, then diffusion ---
  // A mono source feeds both FDN inputs at -3 dB, so the injected energy is the same.
  const bool stereo = mTarget.stereoSource;
  const float lateTarget = static_cast<float>(mSmoothed.lateDelay);
  const float diffTarget = static_cast<float>(0.75 * mSmoothed.diffusion);
  const float diffStep = (diffTarget - mDiffusionGain) / n;
  for (int i = 0; i < n; i++)
  {
    float l = mPreL[i], r = mPreR[i];
    if (!stereo)
      l = r = 0.70710678f * 0.5f * (l + r);
    mLateDelayCurrent += std::clamp(lateTarget - mLateDelayCurrent, -0.25f, 0.25f);
    mLateDelayL.Write(l);
    mLateDelayR.Write(r);
    if (mLateDelayCurrent >= 1.f)
    {
      l = mLateDelayL.ReadCubic(mLateDelayCurrent + 1.f);
      r = mLateDelayR.ReadCubic(mLateDelayCurrent + 1.f);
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

  // --- Late gain, output all-pass, early reflections and width (mid/side) ---
  const float lateGainTarget = mLateOn ? static_cast<float>(mSmoothed.lateGain) : 0.f;
  const float lateStep = (lateGainTarget - mLateGain) / n;
  const float earlyGainTarget = static_cast<float>(mSmoothed.earlyGain);
  const float earlyStep = (earlyGainTarget - mEarlyGain) / n;
  const float widthTarget = static_cast<float>(mSmoothed.width);
  const float widthStep = (widthTarget - mWidth) / n;
  for (int i = 0; i < n; i++)
  {
    mLateGain += lateStep;
    mEarlyGain += earlyStep;
    float l = wetL[i] * mLateGain, r = wetR[i] * mLateGain;
    for (int a = 0; a < 2; a++)
    {
      l = mOutAllpassL[a].Process(l);
      r = mOutAllpassR[a].Process(r);
    }
    l += mEarlyGain * mEarlyL[i];
    r += mEarlyGain * mEarlyR[i];
    mWidth += widthStep;
    const float mid = 0.5f * (l + r);
    const float side = 0.5f * (l - r) * mWidth;
    wetL[i] = mid + side;
    wetR[i] = mid - side;
  }
}

} // namespace vr::dsp

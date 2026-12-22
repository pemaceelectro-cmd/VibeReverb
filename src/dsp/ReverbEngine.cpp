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
constexpr double kOutMs[kMaxCapsules][2] = { { 1.7, 4.3 }, { 2.3, 5.1 }, { 2.9, 3.7 }, { 1.9, 4.9 },
                                             { 2.6, 4.1 }, { 3.3, 5.5 }, { 2.1, 3.9 } };
constexpr float kOutAllpassGain = 0.5f;
// Early diffuse field: its cos^2 fade-out mirrors the build-up of the FDN's energy
// after its first output. Measured (tests, "hand-over"): the tail reaches about
// half its level 20 to 30 ms after its first output, and its full level after
// 35 to 50 ms, a little later in large rooms whose lines are spread further apart.
constexpr double kDiffuseFadeS = 0.035;           // fade length ...
constexpr double kDiffuseFadePerSpread = 0.25;    // ... plus this share of (longest - shortest line)

constexpr double kMaxDiffusionGain = 0.75;       // all-pass gain at 100 % diffusion

/**
 * Energy gain of an all-pass (gain g, delay delayS) on a field that decays at
 * `rate` nepers of energy per second: the sum of h^2(t) exp(rate t) over its impulse
 * response g^2, (1 - g^2)^2 g^(2k). The all-pass spreads the sound over time without
 * attenuating it, so what it delays is too loud for its arrival time by this factor.
 */
double AllpassSpreadGain(double g, double delayS, double rate)
{
  const double g2 = g * g;
  const double x = std::exp(rate * delayS);
  // The series diverges when the all-pass rings longer than the room: bounded there.
  return g2 + (1. - g2) * (1. - g2) * x / std::max(1. - g2 * x, 0.1);
}

double SmoothLog(double current, double target, double k)
{
  return std::exp(std::log(current) + (std::log(target) - std::log(current)) * k);
}

bool Differs(double a, double b, double relTol) { return std::abs(a - b) > relTol * std::abs(b); }

// Field-by-field comparisons: a byte comparison would also compare the padding
// bytes, which differ between two copies built separately.
bool Same(const acoustics::Vec3& a, const acoustics::Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

bool Same(const acoustics::ShapeSettings& a, const acoustics::ShapeSettings& b)
{
  return a.shape == b.shape && a.naveWidth == b.naveWidth && a.transeptWidth == b.transeptWidth
      && a.rotundaSides == b.rotundaSides && a.vaultRise == b.vaultRise && a.polygonCount == b.polygonCount
      && a.polygon == b.polygon;
}

bool Same(const acoustics::RoomSettings& a, const acoustics::RoomSettings& b)
{
  return a.width == b.width && a.length == b.length && a.height == b.height && a.scale == b.scale && Same(a.shape, b.shape)
      && Same(a.source, b.source)
      && a.sourceWidth == b.sourceWidth && a.sourceYawDeg == b.sourceYawDeg && a.sourceDirectivity == b.sourceDirectivity
      && Same(a.listener, b.listener) && a.listenerYawDeg == b.listenerYawDeg
      && a.temperatureC == b.temperatureC && a.humidityPct == b.humidityPct && a.formula == b.formula
      && a.absorption == b.absorption;
}

bool Same(const spatial::ArraySettings& a, const spatial::ArraySettings& b)
{
  return a.format == b.format && a.type == b.type && a.spacingM == b.spacingM && a.angleDeg == b.angleDeg
      && a.pattern == b.pattern && a.centreOffsetM == b.centreOffsetM && a.centreLevelDb == b.centreLevelDb
      && a.frontSpacingM == b.frontSpacingM && a.frontCentreM == b.frontCentreM && a.sideSpacingM == b.sideSpacingM
      && a.rearSpacingM == b.rearSpacingM && a.rearDistanceM == b.rearDistanceM && a.rearPattern == b.rearPattern
      && a.rearAngleDeg == b.rearAngleDeg && a.headRadiusM == b.headRadiusM && a.torsoEcho == b.torsoEcho
      && a.pinna == b.pinna && a.pinnaSize == b.pinnaSize && a.pinnaAmount == b.pinnaAmount;
}

// Keep in step with ReverbSettings: every field must be compared.
bool Same(const ReverbSettings& a, const ReverbSettings& b)
{
  return a.order == b.order && a.matrix == b.matrix && a.diffusion == b.diffusion && a.modRateHz == b.modRateHz
      && a.modDepthMs == b.modDepthMs && a.matrixModRateHz == b.matrixModRateHz && a.matrixModRad == b.matrixModRad
      && a.lineAllpassGain == b.lineAllpassGain
      && a.bandFreqs == b.bandFreqs && a.decayMode == b.decayMode && a.rt60 == b.rt60
      && a.trims == b.trims && a.decayScale == b.decayScale && Same(a.room, b.room) && a.stereoSource == b.stereoSource
      && Same(a.mics, b.mics) && a.preDelayMs == b.preDelayMs && a.earlyGain == b.earlyGain && a.lateGain == b.lateGain
      && a.spatialization == b.spatialization && a.width == b.width
      && a.scattering == b.scattering && a.diffuseGain == b.diffuseGain;
}

/**
 * Lower-triangular L with L L^T = C (n x n). A coherence matrix built from the
 * approximate model may not be positive definite: its off-diagonal terms are
 * then shrunk until it is.
 */
void CholeskyOfCoherence(const double (&c)[kMaxCapsules][kMaxCapsules], int n, double (&l)[kMaxCapsules][kMaxCapsules])
{
  for (double shrink = 1.; shrink > 0.; shrink -= 0.05)
  {
    bool ok = true;
    for (auto& row : l)
      for (double& v : row)
        v = 0.;
    for (int i = 0; i < n && ok; i++)
    {
      for (int j = 0; j <= i; j++)
      {
        double sum = (i == j) ? 1. : shrink * c[i][j];
        for (int k = 0; k < j; k++)
          sum -= l[i][k] * l[j][k];
        if (i == j)
        {
          if (sum <= 1e-6) { ok = false; break; }
          l[i][i] = std::sqrt(sum);
        }
        else
        {
          l[i][j] = sum / l[j][j];
        }
      }
    }
    if (ok)
      return;
  }
  for (int i = 0; i < n; i++)
    l[i][i] = 1.; // fully decorrelated (not reached in practice)
}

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
  mDiffuse.Prepare(mFs);

  for (int i = 0; i < 4; i++)
  {
    mDiffuseL[i].Prepare(static_cast<int>(kDiffuseMsL[i] * 0.001 * mFs) + 2);
    mDiffuseR[i].Prepare(static_cast<int>(kDiffuseMsR[i] * 0.001 * mFs) + 2);
    mDiffuseL[i].SetDelay(static_cast<int>(kDiffuseMsL[i] * 0.001 * mFs));
    mDiffuseR[i].SetDelay(static_cast<int>(kDiffuseMsR[i] * 0.001 * mFs));
  }
  for (int c = 0; c < kMaxCapsules; c++)
  {
    for (int i = 0; i < 2; i++)
    {
      Allpass& a = mOutAllpass[c][i];
      a.Prepare(static_cast<int>(kOutMs[c][i] * 0.001 * mFs) + 2);
      a.SetDelay(static_cast<int>(kOutMs[c][i] * 0.001 * mFs));
      a.SetGain(kOutAllpassGain);
    }
  }

  for (auto* v : { &mPreL, &mPreR, &mBufL, &mBufR, &mDiffInL, &mDiffInR })
    v->assign(kChunk, 0.f);
  for (int c = 0; c < kMaxCapsules; c++)
    for (auto* v : { &mLate[c], &mFade[c], &mEarlyCap[c], &mDirectCap[c], &mDiffOut[c] })
      v->assign(kChunk, 0.f);
  mFadeLength = std::max(1, static_cast<int>(kOrderFadeS * mFs));
  mDesignInterval = std::max(1, static_cast<int>(std::lround(kDesignIntervalS * mFs)));

  Reset();
}

void ReverbEngine::SetSettings(const ReverbSettings& settings)
{
  if (!Same(settings, mTarget))
  {
    // Fields that no derived value depends on (order, matrix, modulation rates,
    // line all-pass, pre-delay) are read directly by ProcessChunk.
    mChanges |= Changes(settings, mTarget);
    mTarget = settings;
  }
}

unsigned ReverbEngine::Changes(const ReverbSettings& a, const ReverbSettings& b)
{
  // Keep in step with ReverbSettings and UpdateDerived: a field that a derived value
  // depends on must be in the category that recomputes that value.
  unsigned c = 0;
  if (!Same(a.room, b.room) || a.stereoSource != b.stereoSource || !Same(a.mics, b.mics)
      || a.spatialization != b.spatialization || a.scattering != b.scattering || a.bandFreqs != b.bandFreqs)
    c |= kChangeGeometry;
  if (a.decayMode != b.decayMode || a.rt60 != b.rt60 || a.trims != b.trims || a.decayScale != b.decayScale)
    c |= kChangeDecay;
  if (a.lateGain != b.lateGain || a.diffuseGain != b.diffuseGain || a.diffusion != b.diffusion)
    c |= kChangeLate;
  if (a.earlyGain != b.earlyGain || a.width != b.width || a.modDepthMs != b.modDepthMs)
    c |= kChangeMix;
  return c;
}

void ReverbEngine::UpdateDerived(unsigned changes, bool snap)
{
  // Each category includes the cheaper ones that depend on it.
  const bool geometry = (changes & kChangeGeometry) != 0;
  const bool decay = geometry || (changes & kChangeDecay) != 0;
  const bool late = decay || (changes & kChangeLate) != 0;
  mStats.derivedUpdates++;

  const ReverbSettings& s = mTarget;
  Derived& d = mDerived;
  const Fdn& fdn = mFdn[mActive];
  const double baseMean = fdn.BaseMeanDelay();

  if (geometry)
  {
    d.freqs = AttenuationDesigner::SanitizeFreqs(s.bandFreqs, mFs);

    // Early reflections (geometry, taps, class filters).
    mEarlyInfo = mEarly.Configure(s.room, d.freqs, s.stereoSource, s.spatialization, s.mics, snap, s.scattering);
    mStats.earlyConfigures++;
    PostClassTargets(); // the class-filter designs, when they are made by the worker

    // FDN delays follow the mean free path of the room.
    const acoustics::RoomGeometry g = acoustics::MakeGeometry(s.room);
    const double c = acoustics::SpeedOfSound(s.room.temperatureC);
    mRoom.volume = g.Volume();
    mRoom.meanFreePath = g.MeanFreePath();
    mRoom.speedOfSound = c;
    mRoom.sourcePower = acoustics::SourcePowerFactor(g.sourcePattern);
    d.fdnSize = std::clamp(mRoom.meanFreePath / c * mFs / std::max(1., baseMean), Fdn::kMinSize, Fdn::kMaxSize);

    // The late reverb starts around the median order-2 reflection: its input is
    // delayed so that the first outputs of the shortest line arrive then.
    const double shortestLineS = fdn.ShortestBaseDelay() * d.fdnSize / mFs;
    const double startS = std::max(0., mEarlyInfo.mixingTimeS - mEarlyInfo.commonDelayS - shortestLineS);
    d.lateDelay = std::min(startS, kMaxLateDelayS) * mFs;

    UpdateLateMatrices(mEarly.GetArray(), c);
  }

  if (decay)
  {
    d.rt60 = acoustics::EffectiveRt60(s.decayMode, s.room, d.freqs, s.rt60, s.trims, s.decayScale);
    double logRt = 0.;
    for (int k = 4; k <= 8; k++)
      logRt += std::log(d.rt60[k]);
    d.midRt = std::exp(logRt / 5.);
  }

  if (late)
  {
    // Level: a diffuse field of energy 4 pi c / V per second (image-source density
    // times 1/r^2, for a source of unit level at 1 m), decayed to the time the FDN's
    // input receives the sound: from there on the lines attenuate it by their length.
    // The all-passes around the FDN (input diffusion, output) delay the sound without
    // attenuating it: their spread is compensated, which matters in short decays.
    // An FDN fed with unit energy outputs about 1 / (N m) per sample per channel.
    // The pattern of each capsule (its diffuse-field sensitivity) is applied by the
    // late-field matrices. A directional source (unit gain on its axis) radiates
    // less power than an omni: the diffuse field scales with SourcePowerFactor.
    const double c = mRoom.speedOfSound;
    const double midRt = d.midRt;
    const double nm = mOrder * baseMean * d.fdnSize;
    const double fieldPerSample = 4. * kPi * c / (mRoom.volume * mFs);
    const double rate = 13.8155 / midRt;
    double spreadIn[2] = { 1., 1. }, spreadOut = 0.;
    for (int i = 0; i < 4; i++)
    {
      spreadIn[0] *= AllpassSpreadGain(kMaxDiffusionGain * s.diffusion, kDiffuseMsL[i] * 0.001, rate);
      spreadIn[1] *= AllpassSpreadGain(kMaxDiffusionGain * s.diffusion, kDiffuseMsR[i] * 0.001, rate);
    }
    for (int ch = 0; ch < 2; ch++)
      spreadOut += 0.5 * AllpassSpreadGain(kOutAllpassGain, kOutMs[ch][0] * 0.001, rate)
                       * AllpassSpreadGain(kOutAllpassGain, kOutMs[ch][1] * 0.001, rate);
    const double spread = 0.5 * (spreadIn[0] + spreadIn[1]) * spreadOut;
    d.lateStartS = d.lateDelay / mFs + mEarlyInfo.commonDelayS + std::log(spread) / rate;
    const double decayToStart = std::exp(-0.5 * rate * d.lateStartS);
    const double sourcePower = mRoom.sourcePower;
    d.lateGain = std::sqrt(fieldPerSample * nm * sourcePower) * decayToStart * mEarlyInfo.commonGain * s.lateGain;

    // Early diffuse field: from the direct sound to the build-up of the FDN, whose
    // first output (shortest line) arrives lateDelay + shortest line after its input
    // (see kDiffuseFadeS for the length of the hand-over).
    // Times are in the wet timeline: the common delay is the offset to physical time.
    const double shortestLineS = fdn.ShortestBaseDelay() * d.fdnSize / mFs;
    DiffuseEnvelope& env = d.diffuse;
    env.startS = std::max(0., mEarlyInfo.directDistance / c - mEarlyInfo.commonDelayS);
    env.timeOffsetS = mEarlyInfo.commonDelayS;
    env.reflectionsPerS = c / std::max(mRoom.meanFreePath, 0.1);
    env.scattering = std::clamp(s.scattering, 0., 1.);
    env.midRt = midRt;
    env.energyPerSample = fieldPerSample * sourcePower * mEarlyInfo.commonGain * mEarlyInfo.commonGain * s.diffuseGain * s.diffuseGain;
    const double longestLineS = fdn.LongestBaseDelay() * d.fdnSize / mFs;
    const double fadeS = kDiffuseFadeS + kDiffuseFadePerSpread * (longestLineS - shortestLineS);
    env.fadeStartS = std::min(d.lateDelay / mFs + shortestLineS, EarlyDiffuse::kMaxLengthS - fadeS);
    env.fadeEndS = env.fadeStartS + fadeS;
    mDiffuse.Configure(env);
    d.diffuseCentroidS = mDiffuse.GetCentroidS();
  }

  // Plain values.
  d.earlyGain = s.earlyGain;
  d.diffusion = s.diffusion;
  d.width = s.width;
  d.modDepthMs = s.modDepthMs;

  mChanges = 0;
  mSamplesSinceDerived = 0;
}

void ReverbEngine::EnableDesignWorker()
{
  if (!mWorker)
    mWorker = std::make_unique<DesignWorker>();
  mEarly.SetDeferClassDesigns(UsesDesignWorker());
}

void ReverbEngine::SetUseDesignWorker(bool use)
{
  if (use == mUseWorker)
    return;
  mUseWorker = use;
  mEarly.SetDeferClassDesigns(UsesDesignWorker());
  // Results still in flight are dropped (new epoch); what they were for is redone here.
  mEpoch++;
  if (mFdnAppliedId != mFdnRequestId)
    mForceRedesign = true;
  if (mClassAppliedId != mClassRequestId)
    mChanges |= kChangeGeometry;
  mFdnAppliedId = mFdnRequestId;
  mClassAppliedId = mClassRequestId;
}

void ReverbEngine::PostClassTargets()
{
  if (!UsesDesignWorker())
    return;
  DesignWorker::ClassRequest& rq = mWorker->ClassRequestBuffer();
  if (!mEarly.TakeClassTargets(rq.targets))
    return; // designed by Configure (a snap)
  rq.epoch = mEpoch;
  rq.id = ++mClassRequestId;
  rq.fs = mFs;
  mWorker->PostClasses();
  mStats.classRequests++;
}

void ReverbEngine::RequestRedesign(Fdn& fdn)
{
  if (!UsesDesignWorker())
  {
    Redesign(fdn);
    mDiffuseSpectrumDirty = true;
    return;
  }
  // The values are taken now: the result is the design of this moment, applied when it arrives.
  DesignWorker::FdnRequest& rq = mWorker->FdnRequestBuffer();
  rq.epoch = mEpoch;
  rq.id = ++mFdnRequestId;
  rq.fs = mFs;
  rq.freqs = mSmoothed.freqs;
  rq.rt60 = mSmoothed.rt60;
  rq.meanDelay = fdn.MeanDelay();
  rq.order = fdn.GetOrder();
  for (int i = 0; i < rq.order; i++)
    rq.delays[i] = fdn.TargetDelay(i);
  mWorker->PostFdn();
  mDesigned = mSmoothed;
  mSamplesSinceDesign = 0;
  mStats.fdnRequests++;
}

void ReverbEngine::ReceiveDesigns()
{
  if (!mWorker)
    return;
  // A result is used if it belongs to the current epoch and is newer than the last one used.
  if (const DesignWorker::FdnResult* r = mWorker->FetchFdn())
  {
    Fdn& fdn = mFdn[mActive];
    if (r->epoch == mEpoch && r->id > mFdnAppliedId && r->coeffs.order == fdn.GetOrder())
    {
      fdn.ApplyCoeffs(r->coeffs);
      mDesign = r->design;
      mFdnAppliedId = r->id;
      mDiffuseSpectrumDirty = true;
    }
  }
  if (const DesignWorker::ClassResult* r = mWorker->FetchClasses())
  {
    if (r->epoch == mEpoch && r->id > mClassAppliedId)
    {
      mEarly.SetClassDesigns(r->designs);
      mClassAppliedId = r->id;
    }
  }
}

void ReverbEngine::UpdateLateMatrices(const MicArray& array, double speedOfSound)
{
  Derived& d = mDerived;
  const int n = array.count;
  const int m = std::clamp(array.lateCount, 1, kMaxCapsules);
  const auto& lc = array.lateCaps;

  // Crossover between the "low" and "high" coherence regions: where k d = 1 for
  // the mean spacing of the late channels' capsules (spaced omnis decorrelate above it).
  double spacing = 0.;
  int pairs = 0;
  for (int a = 0; a < m; a++)
    for (int b = a + 1; b < m; b++, pairs++)
      spacing += (lc[a].position - lc[b].position).Length();
  spacing = pairs > 0 ? spacing / pairs : 0.;
  d.crossoverHz = std::clamp(speedOfSound / (2. * kPi * std::max(spacing, 0.01)), 50., 5000.);
  // Representative frequencies of each band: k d = 0.5 below (nearly coherent) and
  // k d = pi above (the first zero of sin(kd)/kd: spaced capsules fully decorrelated).
  const double fLow = 0.5 * d.crossoverHz, fHigh = kPi * d.crossoverHz;

  for (int a = 0; a < kMaxCapsules; a++)
  {
    for (int b = 0; b < kMaxCapsules; b++)
    {
      const bool live = a < m && b < m;
      mCohLow[a][b] = live ? (a == b ? 1. : spatial::DiffuseCoherence(lc[a], lc[b], fLow, speedOfSound)) : 0.;
      mCohHigh[a][b] = live ? (a == b ? 1. : spatial::DiffuseCoherence(lc[a], lc[b], fHigh, speedOfSound)) : 0.;
    }
  }
  double lowL[kMaxCapsules][kMaxCapsules], highL[kMaxCapsules][kMaxCapsules];
  CholeskyOfCoherence(mCohLow, m, lowL);
  CholeskyOfCoherence(mCohHigh, m, highL);
  // Capsule a receives late channel lateOf[a], scaled by its diffuse-field sensitivity.
  for (int a = 0; a < kMaxCapsules; a++)
  {
    const bool live = a < n;
    const int ch = std::clamp(array.lateOf[a], 0, m - 1);
    const double sens = live ? std::sqrt(array.caps[a].DiffuseEnergy()) : 0.;
    for (int j = 0; j < kMaxCapsules; j++)
    {
      d.lateLow[a][j] = live && j < m ? sens * lowL[ch][j] : 0.;
      d.lateHigh[a][j] = live && j < m ? sens * highL[ch][j] : 0.;
    }
  }
  for (int o = 0; o < spatial::kNumOutputs; o++)
    for (int k = 0; k < kMaxCapsules; k++)
    {
      d.mix[o][k] = k < n ? array.mix[o][k] : 0.;
      d.mixLp[o][k] = k < n ? array.mixLp[o][k] : 0.;
    }
  // Head-shadow corner: w = 2 w0 = 2 c / a.
  const double radius = std::clamp(mTarget.mics.headRadiusM, 0.05, 0.15);
  d.shadowHz = 2. * speedOfSound / radius / (2. * kPi);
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
  fdn.SetMatrixModulation(mTarget.matrixModRateHz, mTarget.matrixModRad);
  fdn.SetLineAllpass(mTarget.lineAllpassGain);
  if (snap)
  {
    fdn.SnapMatrix();
    fdn.SnapMatrixModulation();
    fdn.SnapLineAllpass();
  }
}

void ReverbEngine::Redesign(Fdn& fdn)
{
  mDesign = AttenuationDesigner::Design(mSmoothed.freqs, mSmoothed.rt60, mFs, fdn.MeanDelay());
  fdn.ApplyDesign(mDesign);
  mDesigned = mSmoothed;
  mSamplesSinceDesign = 0;
  mStats.fdnDesigns++;
}

void ReverbEngine::UpdateDiffuseSpectrum()
{
  // The colour of the early diffuse field relative to its mid-band decay, both taken
  // from the current (smoothed) design, so that a decay change glides like the FDN's.
  double logRt = 0.;
  for (int k = 4; k <= 8; k++)
    logRt += std::log(mDesigned.rt60[k]);
  mDiffuse.SetSpectrum(mDesign, mSmoothed.diffuseCentroidS, std::exp(logRt / 5.));
  mDiffuseSpectrumCentroid = mSmoothed.diffuseCentroidS;
  BiquadCoeffs sections[kEqSections];
  mLateEqGain = DecayColour(mDesign, mSmoothed.lateStartS, std::exp(logRt / 5.), mFs, sections);
  for (auto& ch : mLateEq)
    for (int k = 0; k < kEqSections; k++)
      ch[k].SetCoeffs(sections[k]);
  mLateColourS = mSmoothed.lateStartS;
  mDiffuseSpectrumDirty = false;
  mSamplesSinceDiffuseSpectrum = 0;
}

void ReverbEngine::Reset()
{
  mOrder = mTarget.order;
  mActive = 0;
  mFadeRemaining = 0;
  for (auto& f : mFdn)
    if (f.GetOrder() != mOrder)
      f.SetOrder(mOrder);

  // Everything is made here at once; results of the worker still in flight are dropped.
  mEpoch++;
  mFdnAppliedId = mFdnRequestId;
  mClassAppliedId = mClassRequestId;
  mForceRedesign = false;

  mEarly.Clear();
  UpdateDerived(kChangeAll, true);
  mSmoothed = mDerived;
  for (auto& f : mFdn)
  {
    ConfigureFdn(f, true);
    f.Clear();
  }
  Redesign(mFdn[0]);
  mFdn[1].ApplyDesign(mDesign);
  mDiffuse.Clear();
  mDiffuse.Snap();
  UpdateDiffuseSpectrum();

  mPreDelayL.Clear();
  mPreDelayR.Clear();
  mLateDelayL.Clear();
  mLateDelayR.Clear();
  mPreDelayCurrent = static_cast<float>(std::clamp(mTarget.preDelayMs, 0., kMaxPreDelayMs) * 0.001 * mFs);
  mLateDelayCurrent = static_cast<float>(mSmoothed.lateDelay);
  mLateGain = static_cast<float>(mSmoothed.lateGain);
  mEarlyGain = static_cast<float>(mSmoothed.earlyGain);
  for (auto& ch : mLateEq)
    for (auto& bq : ch)
      bq.Clear();
  for (auto& a : mDiffuseL) a.Clear();
  for (auto& a : mDiffuseR) a.Clear();
  for (auto& cap : mOutAllpass)
    for (auto& a : cap)
      a.Clear();
  for (int a = 0; a < kMaxCapsules; a++)
  {
    for (int j = 0; j < kMaxCapsules; j++)
    {
      mLateLow[a][j] = static_cast<float>(mSmoothed.lateLow[a][j]);
      mLateHigh[a][j] = static_cast<float>(mSmoothed.lateHigh[a][j]);
    }
    for (int o = 0; o < spatial::kNumOutputs; o++)
    {
      mMix[o][a] = static_cast<float>(mSmoothed.mix[o][a]);
      mMixLp[o][a] = static_cast<float>(mSmoothed.mixLp[o][a]);
    }
  }
  for (int o = 0; o < spatial::kNumOutputs; o++)
    mShadowWet[o] = mShadowDry[o] = 0.f;
  mShadowCoef = static_cast<float>(1. - std::exp(-2. * kPi * mSmoothed.shadowHz / mFs));
  mCrossoverState.fill(0.f);
  mLateChannels = 2;
  mCrossoverCoef = static_cast<float>(1. - std::exp(-2. * kPi * mSmoothed.crossoverHz / mFs));
  mDiffusionGain = static_cast<float>(kMaxDiffusionGain * mSmoothed.diffusion);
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
  s.lateGain += (t.lateGain - s.lateGain) * k;    // then ramped linearly over each chunk
  s.earlyGain += (t.earlyGain - s.earlyGain) * k;
  s.diffusion += (t.diffusion - s.diffusion) * k;
  s.width += (t.width - s.width) * k;
  s.modDepthMs += (t.modDepthMs - s.modDepthMs) * k;
  s.crossoverHz = SmoothLog(s.crossoverHz, t.crossoverHz, k);
  s.diffuseCentroidS += (t.diffuseCentroidS - s.diffuseCentroidS) * k;
  s.lateStartS += (t.lateStartS - s.lateStartS) * k;
  s.shadowHz = SmoothLog(s.shadowHz, t.shadowHz, k);
  // Matrices and mixes: smoothed here, then ramped linearly over each chunk in ProcessChunk.
  for (int a = 0; a < kMaxCapsules; a++)
  {
    for (int j = 0; j < kMaxCapsules; j++)
    {
      s.lateLow[a][j] += (t.lateLow[a][j] - s.lateLow[a][j]) * k;
      s.lateHigh[a][j] += (t.lateHigh[a][j] - s.lateHigh[a][j]) * k;
    }
    for (int o = 0; o < spatial::kNumOutputs; o++)
    {
      s.mix[o][a] += (t.mix[o][a] - s.mix[o][a]) * k;
      s.mixLp[o][a] += (t.mixLp[o][a] - s.mixLp[o][a]) * k;
    }
  }
}

void ReverbEngine::Process(const float* inL, const float* inR, float* const* wet, float* const* dry, int nFrames)
{
  for (int pos = 0; pos < nFrames; pos += kChunk)
  {
    const int n = std::min(kChunk, nFrames - pos);
    ProcessChunk(inL + pos, inR + pos, wet, dry, pos, n);
  }
}

void ReverbEngine::ProcessChunk(const float* inL, const float* inR, float* const* wetOut, float* const* dryOut, int pos,
                                int n)
{
  const bool withDry = dryOut != nullptr;
  // --- Derived data: recomputed when the settings changed, at most every kDesignInterval ---
  ReceiveDesigns();
  mSamplesSinceDerived += n;
  if (mChanges != 0 && mSamplesSinceDerived >= mDesignInterval)
    UpdateDerived(mChanges, false);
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
    mEpoch++; // designs in flight were made for the other network
    mFdnAppliedId = mFdnRequestId;
    mChanges |= kChangeGeometry; // the FDN size, the late delay and level depend on the order
  }

  Fdn& fdn = mFdn[mActive];
  fdn.SetMatrix(mTarget.matrix);
  fdn.SetSize(mSmoothed.fdnSize);
  fdn.SetModulation(mTarget.modRateHz, mSmoothed.modDepthMs);
  fdn.SetMatrixModulation(mTarget.matrixModRateHz, mTarget.matrixModRad);
  fdn.SetLineAllpass(mTarget.lineAllpassGain);

  // --- Redesign the attenuation filters when the decay or the size moved ---
  mSamplesSinceDesign += n;
  bool changed = Differs(mSmoothed.fdnSize, mDesigned.fdnSize, 1e-4);
  for (int b = 0; b < kNumDecayBands && !changed; b++)
    changed = Differs(mSmoothed.rt60[b], mDesigned.rt60[b], 1e-4) || Differs(mSmoothed.freqs[b], mDesigned.freqs[b], 1e-4);
  if ((changed || mForceRedesign) && mSamplesSinceDesign >= mDesignInterval)
  {
    mForceRedesign = false;
    RequestRedesign(fdn);
  }
  mSamplesSinceDiffuseSpectrum += n;
  if (mDiffuseSpectrumDirty || ((Differs(mSmoothed.diffuseCentroidS, mDiffuseSpectrumCentroid, 2e-3)
                                 || Differs(mSmoothed.lateStartS, mLateColourS, 2e-3))
                                && mSamplesSinceDiffuseSpectrum >= mDesignInterval))
    UpdateDiffuseSpectrum();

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

  // --- Direct sound and early reflections, per capsule ---
  float* earlyCap[kMaxCapsules];
  float* directCap[kMaxCapsules];
  for (int c = 0; c < kMaxCapsules; c++)
  {
    earlyCap[c] = mEarlyCap[c].data();
    directCap[c] = mDirectCap[c].data();
  }
  mEarly.Process(inL, inR, mPreL.data(), mPreR.data(), earlyCap, withDry ? directCap : nullptr, n);
  if (!mEarlyOn)
    for (int c = 0; c < kMaxCapsules; c++)
      std::fill(earlyCap[c], earlyCap[c] + n, 0.f);

  // --- Late input: delay to the mixing time, then diffusion ---
  // A mono source feeds both FDN inputs at -3 dB, so the injected energy is the same.
  const bool stereo = mTarget.stereoSource;
  const float lateTarget = static_cast<float>(mSmoothed.lateDelay);
  const float diffTarget = static_cast<float>(kMaxDiffusionGain * mSmoothed.diffusion);
  const float diffStep = (diffTarget - mDiffusionGain) / n;
  for (int i = 0; i < n; i++)
  {
    float l = mPreL[i], r = mPreR[i];
    if (!stereo)
      l = r = 0.70710678f * 0.5f * (l + r);
    mDiffInL[i] = l; // the early diffuse field takes the same input, without the late delay
    mDiffInR[i] = r;
    mLateDelayCurrent += std::clamp(lateTarget - mLateDelayCurrent, -0.25f, 0.25f);
    mLateDelayL.Write(l);
    mLateDelayR.Write(r);
    if (mLateDelayCurrent >= 1.f)
    {
      l = mLateDelayL.ReadCubic(mLateDelayCurrent + 1.f);
      r = mLateDelayR.ReadCubic(mLateDelayCurrent + 1.f);
    }
    // Colour of the decay before the FDN.
    l *= mLateEqGain;
    r *= mLateEqGain;
    for (int k = 0; k < kEqSections; k++)
    {
      l = mLateEq[0][k].Process(l);
      r = mLateEq[1][k].Process(r);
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

  // --- Capsules and late channels in use (the current array, plus any still fading out) ---
  constexpr float kQuiet = 1e-7f;
  int nCap = mEarly.LiveCapsules(), nLate = 2, nOut = 2;
  bool shadow = false; // head-shadow low-pass in use (binaural, or its state still decaying)
  for (int o = 0; o < spatial::kNumOutputs; o++)
    shadow = shadow || std::abs(mShadowWet[o]) > kQuiet || std::abs(mShadowDry[o]) > kQuiet;
  for (int a = 0; a < kMaxCapsules; a++)
  {
    for (int o = 0; o < spatial::kNumOutputs; o++)
    {
      const bool lp = std::abs(mMixLp[o][a]) > kQuiet || std::abs(mSmoothed.mixLp[o][a]) > kQuiet;
      if (std::abs(mMix[o][a]) > kQuiet || std::abs(mSmoothed.mix[o][a]) > kQuiet || lp)
      {
        nCap = std::max(nCap, a + 1);
        nOut = std::max(nOut, o + 1);
      }
      shadow = shadow || lp;
    }
    for (int j = 0; j < kMaxCapsules; j++)
      if (std::abs(mLateLow[a][j]) > kQuiet || std::abs(mLateHigh[a][j]) > kQuiet || std::abs(mSmoothed.lateLow[a][j]) > kQuiet
          || std::abs(mSmoothed.lateHigh[a][j]) > kQuiet)
      {
        nLate = std::max(nLate, j + 1);
        nCap = std::max(nCap, a + 1);
      }
  }

  // A late channel that starts again must not replay what its output all-passes
  // and its crossover held when it stopped.
  for (int c = mLateChannels; c < nLate; c++)
  {
    for (auto& a : mOutAllpass[c])
      a.Clear();
    mCrossoverState[c] = 0.f;
  }
  mLateChannels = nLate;

  // --- FDN: one decorrelated output per late channel (crossfade from the previous network after an order change) ---
  float* late[kMaxCapsules];
  float* fade[kMaxCapsules];
  for (int c = 0; c < kMaxCapsules; c++)
  {
    late[c] = mLate[c].data();
    fade[c] = mFade[c].data();
    std::fill(late[c], late[c] + n, 0.f);
  }
  if (mFadeRemaining > 0)
  {
    // Order change: the input moves from the old network to the new one (equal
    // power), so that neither network starts or stops abruptly; the old network's
    // tail is faded out over the same time.
    float oldInL[kChunk], oldInR[kChunk];
    float gOldOut[kChunk];
    for (int i = 0; i < n; i++)
    {
      const float t = 1.f - static_cast<float>(std::max(0, mFadeRemaining - i - 1)) / mFadeLength;
      const float gNew = std::sin(t * 1.5707963f);
      const float gOld = std::cos(t * 1.5707963f);
      oldInL[i] = gOld * mBufL[i];
      oldInR[i] = gOld * mBufR[i];
      mBufL[i] *= gNew;
      mBufR[i] *= gNew;
      gOldOut[i] = gOld;
    }
    fdn.Process(mBufL.data(), mBufR.data(), late, nLate, n);
    for (int c = 0; c < nLate; c++)
      std::fill(fade[c], fade[c] + n, 0.f);
    mFdn[1 - mActive].Process(oldInL, oldInR, fade, nLate, n);
    for (int i = 0; i < n; i++)
      for (int c = 0; c < nLate; c++)
        late[c][i] += gOldOut[i] * fade[c][i];
    mFadeRemaining = std::max(0, mFadeRemaining - n);
  }
  else
  {
    fdn.Process(mBufL.data(), mBufR.data(), late, nLate, n);
  }

  // --- Early diffuse field, one decorrelated signal per late channel ---
  float* diffuse[kMaxCapsules];
  for (int c = 0; c < kMaxCapsules; c++)
    diffuse[c] = mDiffOut[c].data();
  const bool withDiffuse = mDiffuseOn && mDiffuse.IsActive();
  mDiffuse.Process(mDiffInL.data(), mDiffInR.data(), diffuse, nLate, n); // always fed, so that it can start at once
  if (!withDiffuse)
    for (int c = 0; c < nLate; c++)
      std::fill(diffuse[c], diffuse[c] + n, 0.f);

  // --- Late gain and output all-pass on each decorrelated output (early diffuse field added) ---
  const float lateGainTarget = mLateOn ? static_cast<float>(mSmoothed.lateGain) : 0.f;
  const float lateStep = (lateGainTarget - mLateGain) / n;
  for (int c = 0; c < nLate; c++)
  {
    float g = mLateGain;
    for (int i = 0; i < n; i++)
    {
      g += lateStep;
      float v = late[c][i] * g + diffuse[c][i];
      for (auto& a : mOutAllpass[c])
        v = a.Process(v);
      late[c][i] = v;
    }
  }
  mLateGain = lateGainTarget;

  // --- Capsules: coherence mix of the late field (2 bands), early reflections,
  //     then the array's mix to left and right, and width (mid/side) ---
  float lowStep[kMaxCapsules][kMaxCapsules], highStep[kMaxCapsules][kMaxCapsules];
  float mixStep[spatial::kNumOutputs][kMaxCapsules], lpStep[spatial::kNumOutputs][kMaxCapsules];
  for (int a = 0; a < kMaxCapsules; a++)
  {
    for (int j = 0; j < kMaxCapsules; j++)
    {
      lowStep[a][j] = (static_cast<float>(mSmoothed.lateLow[a][j]) - mLateLow[a][j]) / n;
      highStep[a][j] = (static_cast<float>(mSmoothed.lateHigh[a][j]) - mLateHigh[a][j]) / n;
    }
    for (int o = 0; o < spatial::kNumOutputs; o++)
    {
      mixStep[o][a] = (static_cast<float>(mSmoothed.mix[o][a]) - mMix[o][a]) / n;
      lpStep[o][a] = (static_cast<float>(mSmoothed.mixLp[o][a]) - mMixLp[o][a]) / n;
    }
  }
  mCrossoverCoef = static_cast<float>(1. - std::exp(-2. * kPi * mSmoothed.crossoverHz / mFs));
  mShadowCoef = static_cast<float>(1. - std::exp(-2. * kPi * mSmoothed.shadowHz / mFs));
  const float earlyGainTarget = static_cast<float>(mSmoothed.earlyGain);
  const float earlyStep = (earlyGainTarget - mEarlyGain) / n;
  const float widthTarget = static_cast<float>(mSmoothed.width);
  const float widthStep = (widthTarget - mWidth) / n;
  constexpr int kPairs[3][2] = { { spatial::kChL, spatial::kChR }, { spatial::kChLs, spatial::kChRs }, { spatial::kChLss, spatial::kChRss } };
  for (int i = 0; i < n; i++)
  {
    // Split each decorrelated output into a low and a high band (one-pole, sums back exactly).
    float lo[kMaxCapsules], hi[kMaxCapsules];
    for (int j = 0; j < nLate; j++)
    {
      mCrossoverState[j] += mCrossoverCoef * (late[j][i] - mCrossoverState[j]);
      lo[j] = mCrossoverState[j];
      hi[j] = late[j][i] - lo[j];
    }
    mEarlyGain += earlyStep;
    float out[spatial::kNumOutputs] = {}, outLp[spatial::kNumOutputs] = {};
    float dry[spatial::kNumOutputs] = {}, dryLp[spatial::kNumOutputs] = {};
    for (int a = 0; a < nCap; a++)
    {
      float v = mEarlyGain * earlyCap[a][i];
      for (int j = 0; j < nLate; j++)
      {
        mLateLow[a][j] += lowStep[a][j];
        mLateHigh[a][j] += highStep[a][j];
        v += mLateLow[a][j] * lo[j] + mLateHigh[a][j] * hi[j];
      }
      for (int o = 0; o < nOut; o++)
      {
        mMix[o][a] += mixStep[o][a];
        out[o] += mMix[o][a] * v;
        if (withDry)
          dry[o] += mMix[o][a] * directCap[a][i];
      }
      if (shadow)
        for (int o = 0; o < nOut; o++)
        {
          mMixLp[o][a] += lpStep[o][a];
          outLp[o] += mMixLp[o][a] * v;
          if (withDry)
            dryLp[o] += mMixLp[o][a] * directCap[a][i];
        }
    }
    // Head-shadow low-pass (binaural): zero input and state in the other formats.
    for (int o = 0; o < (shadow ? nOut : 0); o++)
    {
      mShadowWet[o] += mShadowCoef * (outLp[o] - mShadowWet[o]);
      out[o] += mShadowWet[o];
      if (withDry)
      {
        mShadowDry[o] += mShadowCoef * (dryLp[o] - mShadowDry[o]);
        dry[o] += mShadowDry[o];
      }
    }
    mWidth += widthStep;
    for (const auto& pr : kPairs)
    {
      const float mid = 0.5f * (out[pr[0]] + out[pr[1]]);
      const float side = 0.5f * (out[pr[0]] - out[pr[1]]) * mWidth;
      out[pr[0]] = mid + side;
      out[pr[1]] = mid - side;
    }
    for (int o = 0; o < spatial::kNumOutputs; o++)
    {
      if (wetOut[o])
        wetOut[o][pos + i] = out[o];
      if (withDry && dryOut[o])
        dryOut[o][pos + i] = dry[o];
    }
  }
  // Exact targets after the ramp (no drift).
  for (int a = 0; a < kMaxCapsules; a++)
  {
    for (int j = 0; j < kMaxCapsules; j++)
    {
      mLateLow[a][j] = static_cast<float>(mSmoothed.lateLow[a][j]);
      mLateHigh[a][j] = static_cast<float>(mSmoothed.lateHigh[a][j]);
    }
    for (int o = 0; o < spatial::kNumOutputs; o++)
    {
      mMix[o][a] = static_cast<float>(mSmoothed.mix[o][a]);
      mMixLp[o][a] = static_cast<float>(mSmoothed.mixLp[o][a]);
    }
  }
}

} // namespace vr::dsp

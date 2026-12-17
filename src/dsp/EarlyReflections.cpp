// VibeReverb - early reflections and direct sound (see EarlyReflections.h).
#include "dsp/EarlyReflections.h"

#include "acoustics/AirAbsorption.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

using namespace vr::acoustics;

void EarlyReflections::Prepare(double sampleRate, double maxDelayS)
{
  mFs = sampleRate;
  const int maxSamples = static_cast<int>(std::ceil(maxDelayS * mFs)) + 8;
  for (auto& line : mSourceLines)
    line.Prepare(maxSamples);
  for (auto& line : mDirectLines)
    line.Prepare(maxSamples);
  mMaxDelay = static_cast<float>(mSourceLines[0].MaxDelay() - kMaxChunk - 4);
  Clear();
}

void EarlyReflections::Clear()
{
  for (auto& line : mSourceLines)
    line.Clear();
  for (auto& line : mDirectLines)
    line.Clear();
  for (auto& cls : mFilters)
    for (auto& cap : cls)
      for (auto& bq : cap)
        bq.Clear();
  for (auto& cap : mDirectFilters)
    for (auto& bq : cap)
      bq.Clear();
}

EarlyInfo EarlyReflections::Configure(const RoomSettings& room, const BandArray& freqs, bool stereoSource,
                                      double spatialization, const spatial::ArraySettings& mics, bool snap)
{
  const RoomGeometry g = MakeGeometry(room);
  const double c = SpeedOfSound(room.temperatureC);
  const int previousCount = mArray.count;
  mArray = spatial::MakeMicArray(mics, g.listener, g.yawDeg);
  const auto& caps = mArray.caps;
  const int nCaps = mArray.count;
  mStereo = stereoSource;
  mLiveCapsules = snap ? nCaps : std::max(nCaps, std::max(previousCount, mLiveCapsules));

  // Sources: left and right for a stereo input, one centre source for mono.
  const Vec3 sources[kNumSources] = {
    stereoSource ? g.sourceL : g.sourceCentre,
    stereoSource ? g.sourceR : g.sourceCentre,
  };
  const int nSources = stereoSource ? 2 : 1;

  // Common propagation, removed in normalized mode (spatialization 0):
  // * delay: the shortest direct path to a capsule;
  // * gain: the loudest direct sound in an output channel, summed over the
  //   capsules (pattern / distance), so that the dry signal comes out at input level.
  double d0 = 1e9;
  double loudest = 0.;
  for (int s = 0; s < nSources; s++)
  {
    double outSum[spatial::kNumOutputs] = {};
    for (int k = 0; k < nCaps; k++)
    {
      const Vec3 toSource = sources[s] - caps[k].position;
      const double dist = std::max(0.05, toSource.Length());
      d0 = std::min(d0, dist);
      const double gain = std::abs(caps[k].GainFor(toSource * (1. / dist))) / dist;
      for (int o = 0; o < spatial::kNumOutputs; o++)
        outSum[o] += std::abs(mArray.mix[o][k]) * gain;
    }
    for (double v : outSum)
      loudest = std::max(loudest, v);
  }
  // A source behind a figure-8 null still needs a finite gain: floor at -40 dB of 1/d0.
  loudest = std::max(loudest, 0.01 / d0);
  const double keep = std::clamp(spatialization, 0., 1.);
  EarlyInfo info;
  info.directDistance = d0;
  info.commonDelayS = (1. - keep) * d0 / c;
  info.commonGain = std::pow(loudest, -(1. - keep)); // 1 when fully spatialized

  auto setTap = [&](Tap& tap, double dist, double gain, float minDelay) {
    const double delayS = dist / c - info.commonDelayS;
    tap.targetDelay = std::clamp(static_cast<float>(delayS * mFs), minDelay, mMaxDelay);
    tap.targetGain = static_cast<float>(gain);
    if (snap)
    {
      tap.delay = tap.targetDelay;
      tap.gain = tap.targetGain;
    }
  };

  // Direct sound and image taps.
  double classDist[kNumReflectionClasses] = {};
  int classCount[kNumReflectionClasses] = {};
  double order2Times[kNumSources * 18] = {};
  int n2 = 0;
  double directDistSum = 0.;
  int directCount = 0;
  for (int s = 0; s < kNumSources; s++)
  {
    const bool used = s < nSources;
    for (int k = 0; k < kMaxCapsules; k++)
    {
      const Vec3 toSource = sources[s] - caps[k].position;
      const double dist = std::max(0.05, toSource.Length());
      const bool live = used && k < nCaps;
      setTap(mDirectTaps[s][k], dist, live ? info.commonGain * caps[k].GainFor(toSource * (1. / dist)) / dist : 0., 0.f);
      if (live)
      {
        directDistSum += dist;
        directCount++;
      }
    }

    const auto images = ComputeImageSources(sources[s], g.w, g.l, g.h);
    for (int i = 0; i < kNumImages; i++)
    {
      const ImageSource& img = images[i];
      for (int k = 0; k < kMaxCapsules; k++)
      {
        const Vec3 toImage = img.position - caps[k].position;
        const double dist = std::max(0.05, toImage.Length());
        const bool live = used && k < nCaps;
        Tap& tap = mTaps[s][i * kMaxCapsules + k];
        tap.cls = img.reflectionClass;
        tap.capsule = k;
        setTap(tap, dist, live ? info.commonGain * caps[k].GainFor(toImage * (1. / dist)) / dist : 0., 1.f);
        if (live)
        {
          classDist[img.reflectionClass] += dist;
          classCount[img.reflectionClass]++;
        }
      }
      if (img.order == 2 && used)
        order2Times[n2++] = (img.position - g.listener).Length() / c;
    }
  }
  std::sort(order2Times, order2Times + n2);
  info.mixingTimeS = n2 > 0 ? order2Times[n2 / 2] : 0.;

  // Class filters: reflection factors of the surfaces hit and air absorption over
  // the mean path length of the class.
  for (int cls = 0; cls < kNumReflectionClasses; cls++)
  {
    const double meanDist = classCount[cls] > 0 ? classDist[cls] / classCount[cls] : 0.;
    BandArray targetDb {};
    for (int b = 0; b < kNumDecayBands; b++)
    {
      double db = 0.;
      for (int surf = 0; surf < kNumSurfaces; surf++)
      {
        const double alpha = std::clamp(room.absorption[surf][b], kMinAbsorption, kMaxAbsorption);
        db += kClassHits[cls][surf] * 10. * std::log10(1. - alpha); // pressure factor sqrt(1 - alpha)
      }
      db -= AirAttenuationDbPerMetre(freqs[b], room.temperatureC, room.humidityPct) * meanDist;
      targetDb[b] = db;
    }
    mDesigns[cls] = ReflectionEqDesigner::Design(freqs, targetDb, mFs);
    for (auto& cap : mFilters[cls])
      for (int k = 0; k < kReflSections; k++)
        cap[k].SetCoeffs(mDesigns[cls].sections[k]);
    mClassGain[cls] = static_cast<float>(std::pow(10., mDesigns[cls].gainDb / 20.));
  }

  // Direct path: air absorption over the mean direct distance, kept in proportion
  // to the spatialization (normalized mode leaves the dry signal untouched).
  const double directDist = directCount > 0 ? directDistSum / directCount : 0.;
  BandArray directDb {};
  double maxLoss = 0.;
  for (int b = 0; b < kNumDecayBands; b++)
  {
    directDb[b] = -keep * AirAttenuationDbPerMetre(freqs[b], room.temperatureC, room.humidityPct) * directDist;
    maxLoss = std::max(maxLoss, -directDb[b]);
  }
  const bool filtered = maxLoss > 0.05;
  if (filtered)
  {
    mDirectDesign = ReflectionEqDesigner::Design(freqs, directDb, mFs);
    for (auto& cap : mDirectFilters)
      for (int k = 0; k < kReflSections; k++)
        cap[k].SetCoeffs(mDirectDesign.sections[k]);
    mDirectGain = static_cast<float>(std::pow(10., mDirectDesign.gainDb / 20.));
  }
  else
  {
    mDirectGain = 1.f;
  }
  if (filtered && !mDirectFiltered)
    for (auto& cap : mDirectFilters)
      for (auto& bq : cap)
        bq.Clear();
  mDirectFiltered = filtered;
  return info;
}

void EarlyReflections::RenderTap(DelayLine& line, Tap& tap, float* bus, int n)
{
  if (tap.gain == 0.f && tap.targetGain == 0.f)
  {
    tap.delay = tap.targetDelay;
    return;
  }
  const float gainStep = (tap.targetGain - tap.gain) / n;
  const float jump = tap.targetDelay - tap.delay;
  if (jump == 0.f && gainStep == 0.f)
  {
    // Steady tap (the usual case): fixed interpolation coefficients.
    line.AccumulateCubic(tap.delay, tap.gain, bus, n);
    return;
  }
  if (std::abs(jump) <= 0.5f * n)
  {
    // Glide: the delay moves by at most 1/2 sample per sample.
    const float delayStep = jump / n;
    float d = tap.delay, gn = tap.gain;
    for (int i = 0; i < n; i++)
    {
      d += delayStep;
      gn += gainStep;
      // Read(1) is the newest sample (n - 1); sample i is (n - i) reads back.
      bus[i] += gn * line.ReadCubic(d + static_cast<float>(n - i));
    }
  }
  else
  {
    // Large jump: crossfade from the old position to the new one.
    for (int i = 0; i < n; i++)
    {
      const float t = (i + 1) / static_cast<float>(n);
      const float age = static_cast<float>(n - i);
      const float oldV = line.ReadCubic(tap.delay + age);
      const float newV = line.ReadCubic(tap.targetDelay + age);
      bus[i] += (1.f - t) * tap.gain * oldV + t * tap.targetGain * newV;
    }
  }
  tap.delay = tap.targetDelay;
  tap.gain = tap.targetGain;
}

void EarlyReflections::RenderShortTap(DelayLine& line, Tap& tap, float* bus, int n)
{
  if (tap.gain == 0.f && tap.targetGain == 0.f)
  {
    tap.delay = tap.targetDelay;
    return;
  }
  if (tap.delay >= 1.f && tap.targetDelay >= 1.f)
  {
    RenderTap(line, tap, bus, n);
    return;
  }
  // Linear interpolation (ReadCubic needs one sample newer than the read position).
  const float jump = tap.targetDelay - tap.delay;
  if (std::abs(jump) <= 0.5f * n)
  {
    // Glide, as in RenderTap.
    const float gainStep = (tap.targetGain - tap.gain) / n;
    const float delayStep = jump / n;
    float d = tap.delay, gn = tap.gain;
    for (int i = 0; i < n; i++)
    {
      d += delayStep;
      gn += gainStep;
      bus[i] += gn * line.ReadLinear(d + static_cast<float>(n - i));
    }
  }
  else
  {
    // Large jump: crossfade.
    for (int i = 0; i < n; i++)
    {
      const float t = (i + 1) / static_cast<float>(n);
      const float age = static_cast<float>(n - i);
      bus[i] += (1.f - t) * tap.gain * line.ReadLinear(tap.delay + age) + t * tap.targetGain * line.ReadLinear(tap.targetDelay + age);
    }
  }
  tap.delay = tap.targetDelay;
  tap.gain = tap.targetGain;
}

void EarlyReflections::Process(const float* rawL, const float* rawR, const float* preL, const float* preR,
                               float* const* early, float* const* direct, int n)
{
  n = std::min(n, kMaxChunk);
  const int nCaps = mLiveCapsules;
  for (auto& cls : mBus)
    for (int k = 0; k < nCaps; k++)
      std::fill(cls[k], cls[k] + n, 0.f);
  for (int k = 0; k < kMaxCapsules; k++)
  {
    std::fill(early[k], early[k] + n, 0.f);
    if (direct)
      std::fill(direct[k], direct[k] + n, 0.f);
  }

  for (int s = 0; s < kNumSources; s++)
  {
    // Write the chunk first, then read every tap relative to the chunk end.
    DelayLine& line = mSourceLines[s];
    DelayLine& directLine = mDirectLines[s];
    for (int i = 0; i < n; i++)
    {
      const float x = mStereo ? (s == 0 ? preL[i] : preR[i]) : (s == 0 ? 0.5f * (preL[i] + preR[i]) : 0.f);
      line.Write(x);
      const float xd = mStereo ? (s == 0 ? rawL[i] : rawR[i]) : (s == 0 ? 0.5f * (rawL[i] + rawR[i]) : 0.f);
      directLine.Write(xd);
    }
    for (Tap& tap : mTaps[s])
      RenderTap(line, tap, mBus[tap.cls][tap.capsule], n);
    for (int k = 0; k < kMaxCapsules; k++)
    {
      Tap& tap = mDirectTaps[s][k];
      if (direct)
      {
        RenderShortTap(directLine, tap, direct[k], n);
      }
      else
      {
        tap.delay = tap.targetDelay;
        tap.gain = tap.targetGain;
      }
    }
  }

  // Class filters, then the sum per capsule.
  for (int cls = 0; cls < kNumReflectionClasses; cls++)
  {
    for (int k = 0; k < nCaps; k++)
    {
      float* bus = mBus[cls][k];
      float* out = early[k];
      auto& chain = mFilters[cls][k];
      const float g = mClassGain[cls];
      for (int i = 0; i < n; i++)
      {
        float v = bus[i];
        for (auto& bq : chain)
          v = bq.Process(v);
        out[i] += g * v;
      }
    }
  }

  // Air absorption of the direct path.
  if (direct && mDirectFiltered)
  {
    for (int k = 0; k < nCaps; k++)
    {
      float* d = direct[k];
      auto& chain = mDirectFilters[k];
      for (int i = 0; i < n; i++)
      {
        float v = d[i];
        for (auto& bq : chain)
          v = bq.Process(v);
        d[i] = mDirectGain * v;
      }
    }
  }

  // Capsules of a previous, larger array have now faded out: stop processing them.
  if (mLiveCapsules > mArray.count)
  {
    for (int k = mArray.count; k < mLiveCapsules; k++)
    {
      for (auto& cls : mFilters)
        for (auto& bq : cls[k])
          bq.Clear();
      for (auto& bq : mDirectFilters[k])
        bq.Clear();
    }
    mLiveCapsules = mArray.count;
  }
}

} // namespace vr::dsp

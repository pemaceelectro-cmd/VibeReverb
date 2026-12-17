// VibeReverb - early reflections (see EarlyReflections.h).
#include "dsp/EarlyReflections.h"

#include "acoustics/AirAbsorption.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

using namespace vr::acoustics;

std::array<Capsule, kNumCapsules> MakeOrtfPair(const Vec3& listener, double yawDeg)
{
  // ORTF: two cardioids 17 cm apart, pointing 55 degrees left and right of the front.
  constexpr double kHalfSpacing = 0.085;
  constexpr double kHalfAngle = 55.;
  const Vec3 leftSide = HeadingVector(yawDeg - 90.);
  std::array<Capsule, kNumCapsules> caps;
  caps[0].position = listener + leftSide * kHalfSpacing;
  caps[0].axis = HeadingVector(yawDeg - kHalfAngle);
  caps[1].position = listener - leftSide * kHalfSpacing;
  caps[1].axis = HeadingVector(yawDeg + kHalfAngle);
  for (auto& c : caps)
    c.pattern = 0.5;
  return caps;
}

void EarlyReflections::Prepare(double sampleRate, double maxDelayS)
{
  mFs = sampleRate;
  const int maxSamples = static_cast<int>(std::ceil(maxDelayS * mFs)) + 8;
  for (auto& line : mSourceLines)
    line.Prepare(maxSamples);
  mMaxDelay = static_cast<float>(mSourceLines[0].MaxDelay() - kMaxChunk - 4);
  Clear();
}

void EarlyReflections::Clear()
{
  for (auto& line : mSourceLines)
    line.Clear();
  for (auto& cls : mFilters)
    for (auto& cap : cls)
      for (auto& bq : cap)
        bq.Clear();
}

EarlyInfo EarlyReflections::Configure(const RoomSettings& room, const BandArray& freqs, bool stereoSource,
                                      double spatialization, bool snap)
{
  const RoomGeometry g = MakeGeometry(room);
  const double c = SpeedOfSound(room.temperatureC);
  const auto caps = MakeOrtfPair(g.listener, g.yawDeg);
  mStereo = stereoSource;

  // Sources: left and right for a stereo input, one centre source for mono.
  const Vec3 sources[kNumSources] = {
    stereoSource ? g.sourceL : g.sourceCentre,
    stereoSource ? g.sourceR : g.sourceCentre,
  };

  // Common propagation (removed in normalized mode): shortest direct path.
  double d0 = 1e9;
  for (const auto& s : sources)
    for (const auto& cap : caps)
      d0 = std::max(0.05, std::min(d0, (s - cap.position).Length()));
  const double keep = std::clamp(spatialization, 0., 1.);
  EarlyInfo info;
  info.directDistance = d0;
  info.commonDelayS = (1. - keep) * d0 / c;
  info.commonGain = std::pow(d0, 1. - keep); // multiplies the 1/r gains

  // Taps.
  double classDist[kNumReflectionClasses] = {};
  int classCount[kNumReflectionClasses] = {};
  double order2Times[kNumSources * 18] = {};
  int n2 = 0;
  for (int s = 0; s < kNumSources; s++)
  {
    const auto images = ComputeImageSources(sources[s], g.w, g.l, g.h);
    const double sourceGain = (stereoSource || s == 0) ? 1. : 0.; // mono: one source only
    for (int i = 0; i < kNumImages; i++)
    {
      const ImageSource& img = images[i];
      for (int k = 0; k < kNumCapsules; k++)
      {
        const Vec3 toImage = img.position - caps[k].position;
        const double dist = std::max(0.05, toImage.Length());
        const Vec3 arrival = toImage * (1. / dist); // direction the sound comes from
        Tap& tap = mTaps[s][i * kNumCapsules + k];
        tap.cls = img.reflectionClass;
        tap.capsule = k;
        const double delayS = dist / c - info.commonDelayS;
        tap.targetDelay = std::clamp(static_cast<float>(delayS * mFs), 1.f, mMaxDelay);
        tap.targetGain = static_cast<float>(sourceGain * info.commonGain * caps[k].GainFor(arrival) / dist);
        if (snap)
        {
          tap.delay = tap.targetDelay;
          tap.gain = tap.targetGain;
        }
        classDist[img.reflectionClass] += dist;
        classCount[img.reflectionClass]++;
      }
      if (img.order == 2 && (stereoSource || s == 0))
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
  return info;
}

void EarlyReflections::Process(const float* inL, const float* inR, float* outL, float* outR, int n)
{
  n = std::min(n, kMaxChunk);
  for (auto& cls : mBus)
    for (auto& cap : cls)
      std::fill(cap, cap + n, 0.f);

  for (int s = 0; s < kNumSources; s++)
  {
    // Write the chunk first, then read every tap relative to the chunk end.
    DelayLine& line = mSourceLines[s];
    for (int i = 0; i < n; i++)
    {
      const float x = mStereo ? (s == 0 ? inL[i] : inR[i]) : (s == 0 ? 0.5f * (inL[i] + inR[i]) : 0.f);
      line.Write(x);
    }

    for (Tap& tap : mTaps[s])
    {
      if (tap.gain == 0.f && tap.targetGain == 0.f)
      {
        tap.delay = tap.targetDelay;
        continue;
      }
      float* bus = mBus[tap.cls][tap.capsule];
      const float gainStep = (tap.targetGain - tap.gain) / n;
      const float jump = tap.targetDelay - tap.delay;
      if (jump == 0.f && gainStep == 0.f)
      {
        // Steady tap (the usual case): fixed interpolation coefficients.
        line.AccumulateCubic(tap.delay, tap.gain, bus, n);
        continue;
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
  }

  // Class filters, then the sum per capsule.
  std::fill(outL, outL + n, 0.f);
  std::fill(outR, outR + n, 0.f);
  for (int cls = 0; cls < kNumReflectionClasses; cls++)
  {
    for (int k = 0; k < kNumCapsules; k++)
    {
      float* bus = mBus[cls][k];
      float* out = (k == 0) ? outL : outR;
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
}

} // namespace vr::dsp

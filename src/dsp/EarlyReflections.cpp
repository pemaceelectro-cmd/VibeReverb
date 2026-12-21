// VibeReverb - early reflections and direct sound (see EarlyReflections.h).
#include "dsp/EarlyReflections.h"

#include <xmmintrin.h>

#include "acoustics/AirAbsorption.h"

#include <algorithm>
#include <cmath>

namespace vr::dsp {

using namespace vr::acoustics;

namespace {

// Pinna model of Brown and Duda (1998), table I: events 2 to 6 (event 1 is the
// direct sound). Delay of event n, in samples at 44.1 kHz:
//     tau_n = A_n cos(theta / 2) sin(D_n (90 - phi)) + B_n
// theta: azimuth folded to [-90, 90] degrees (front and back alike), phi: elevation.
// D_n is the one individual parameter of the model; the published values are used.
struct PinnaEvent { double rho, A, B, D; };
constexpr PinnaEvent kPinna[EarlyReflections::kPinnaEchoes] = {
  { 0.5, 1., 2., 1. }, { -1., 5., 4., 0.5 }, { 0.5, 5., 7., 0.5 }, { -0.25, 5., 11., 0.5 }, { 0.25, 5., 13., 0.5 },
};
constexpr double kPinnaRate = 44100.;

// Shoulder/torso echo: a reflection from a horizontal shoulder plane below the
// ears, heard for sources above the horizon. Path difference 2 h sin(phi);
// h scales with the head (0.17 m for the default 8.75 cm radius).
constexpr double kShoulderDropPerRadius = 0.17 / 0.0875;
constexpr double kShoulderReflection = 0.35;

constexpr double kDeg = 180. / 3.14159265358979323846;

} // namespace

void EarlyReflections::Prepare(double sampleRate, double maxDelayS)
{
  mFs = sampleRate;
  const int maxSamples = static_cast<int>(std::ceil(maxDelayS * mFs)) + 8;
  for (auto& line : mSourceLines)
    line.Prepare(maxSamples);
  for (auto& line : mDirectLines)
    line.Prepare(maxSamples);
  mMaxDelay = static_cast<float>(mSourceLines[0].MaxDelay() - kMaxChunk - 4);
  const double rampSamples = std::max(16., kRampS * mFs);
  mRampStep = static_cast<float>(1. / rampSamples);
  mGlideMax = static_cast<float>(0.125 * rampSamples); // glides change the pitch by at most 12.5 %
  for (auto& keys : mSlotKey)
    keys.fill(-1);
  mSlotsInUse = { acoustics::kMaxImages, acoustics::kMaxImages };
  Clear();
}

void EarlyReflections::Clear()
{
  for (auto& line : mSourceLines)
    line.Clear();
  for (auto& line : mDirectLines)
    line.Clear();
  for (int chain = 0; chain < kChains; chain++)
    ClearChain(chain);
  for (auto& set : mDirectFilters)
    for (auto& cap : set)
      for (auto& bq : cap)
        bq.Clear();
}

void EarlyReflections::SetDirectDesign(int set, const BandArray& targetDb, const BandArray& freqs)
{
  const ReflectionEqDesign d = ReflectionEqDesigner::Design(freqs, targetDb, mFs);
  for (auto& cap : mDirectFilters[set])
    for (int k = 0; k < kReflSections; k++)
      cap[k].SetCoeffs(d.sections[k]);
  mDirectGain[set] = static_cast<float>(std::pow(10., d.gainDb / 20.));
  mDirectDb[set] = targetDb;
}

void EarlyReflections::AssignSlots(int source, const acoustics::ImageList& list, int* slotOf)
{
  auto& keys = mSlotKey[source];
  bool taken[acoustics::kMaxImages] = {};
  // Images already in a slot keep it.
  for (int i = 0; i < list.count; i++)
  {
    slotOf[i] = -1;
    for (int slot = 0; slot < acoustics::kMaxImages; slot++)
      if (!taken[slot] && keys[slot] == list.images[i].key)
      {
        slotOf[i] = slot;
        taken[slot] = true;
        break;
      }
  }
  // New images take the free slots (their taps crossfade from the old image).
  int next = 0;
  for (int i = 0; i < list.count; i++)
  {
    if (slotOf[i] >= 0)
      continue;
    while (taken[next])
      next++;
    slotOf[i] = next;
    taken[next] = true;
  }
  for (int slot = 0; slot < acoustics::kMaxImages; slot++)
    keys[slot] = -1;
  for (int i = 0; i < list.count; i++)
    keys[slotOf[i]] = list.images[i].key;
}

EarlyInfo EarlyReflections::Configure(const RoomSettings& room, const BandArray& freqs, bool stereoSource,
                                      double spatialization, const spatial::ArraySettings& mics, bool snap, double scattering)
{
  // Specular share of each reflection's energy: the rest is scattered (early diffuse field).
  const double specular = std::sqrt(1. - std::clamp(scattering, 0., 0.99)); // amplitude per reflection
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
  // Directivity of the source(s): gain towards a receiver, seen from the source or
  // from an image (whose heading is mirrored); the left and right sources share it.
  const double pattern = g.sourcePattern;
  auto emitted = [pattern](const Vec3& facing, const Vec3& arrivalDir) {
    // arrivalDir points from the receiver to the (image) source: the sound leaves along -arrivalDir.
    return SourceGain(facing, pattern, arrivalDir * -1.);
  };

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
      const Vec3 dir = toSource * (1. / dist);
      d0 = std::min(d0, std::max(0.05, caps[k].PathFrom(dist, dir)));
      // The source's directivity is left out: turning a directional source away must
      // lower its direct sound, not raise everything else to compensate.
      const double gain = std::abs(caps[k].GainFor(dir)) / dist;
      // Level at low frequency: the head-shadow low-pass passes it whole.
      for (int o = 0; o < spatial::kNumOutputs; o++)
        outSum[o] += std::abs(mArray.mix[o][k] + mArray.mixLp[o][k]) * gain;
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
    tap.nextDelay = std::clamp(static_cast<float>(delayS * mFs), minDelay, mMaxDelay);
    tap.nextGain = static_cast<float>(gain);
    if (snap)
    {
      tap.delay = tap.targetDelay = tap.nextDelay;
      tap.gain = tap.targetGain = tap.nextGain;
      tap.progress = 1.f;
    }
  };

  // Direct sound and image taps.
  double classDist[kNumReflectionClasses] = {};
  int classCount[kNumReflectionClasses] = {};
  double order2Times[kNumSources * acoustics::kMaxImages] = {};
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
      const Vec3 dir = toSource * (1. / dist);
      const bool live = used && k < nCaps;
      const double source = emitted(g.sourceFacing, dir);
      setTap(mDirectTaps[s][k], caps[k].PathFrom(dist, dir), live ? info.commonGain * source * caps[k].GainFor(dir) / dist : 0., 0.f);
      if (live)
      {
        directDistSum += dist;
        directCount++;
      }
    }

    const ImageList list = ComputeImages(g, sources[s], g.listener, g.sourceFacing);
    int slotOf[acoustics::kMaxImages];
    AssignSlots(s, list, slotOf);
    bool slotUsed[acoustics::kMaxImages] = {};
    int highest = 0;
    for (int i = 0; i < list.count; i++)
    {
      slotUsed[slotOf[i]] = true;
      highest = std::max(highest, slotOf[i] + 1);
    }
    // Slots above the current images may still be fading out: keep them until a reset.
    mSlotsInUse[s] = snap ? highest : std::max(mSlotsInUse[s], highest);
    // Slots without an image fade out where they are.
    for (int slot = 0; slot < acoustics::kMaxImages; slot++)
      if (!slotUsed[slot])
        for (int k = 0; k < kMaxCapsules; k++)
        {
          Tap& tap = mTaps[s][slot * kMaxCapsules + k];
          tap.nextGain = 0.f;
          if (snap)
          {
            tap.gain = tap.targetGain = 0.f;
            tap.progress = 1.f;
          }
        }
    for (int i = 0; i < list.count; i++)
    {
      const ImageSource& img = list.images[i];
      for (int k = 0; k < kMaxCapsules; k++)
      {
        const Vec3 toImage = img.position - caps[k].position;
        const double dist = std::max(0.05, toImage.Length());
        const Vec3 dir = toImage * (1. / dist);
        const bool live = used && k < nCaps;
        Tap& tap = mTaps[s][slotOf[i] * kMaxCapsules + k];
        tap.nextCls = img.reflectionClass;
        if (snap)
          tap.cls = tap.nextCls;
        tap.capsule = k;
        const double source = emitted(img.facing, dir) * (img.order == 1 ? specular : specular * specular);
        setTap(tap, caps[k].PathFrom(dist, dir), live ? info.commonGain * source * caps[k].GainFor(dir) / dist : 0., 1.f);
        if (live)
        {
          classDist[img.reflectionClass] += dist;
          classCount[img.reflectionClass]++;
        }
      }
      if (img.order == 2 && used && n2 < kNumSources * acoustics::kMaxImages)
        order2Times[n2++] = (img.position - g.listener).Length() / c;
    }
  }
  // Binaural extras: torso and pinna echoes of the direct sound and first-order images.
  {
    const bool binaural = mArray.format == spatial::OutputFormat::Binaural;
    // Head taps fade out over kRampS after leaving binaural (a ramp may wait for the previous one).
    mHeadChunks = binaural ? -1 : (snap ? 0 : static_cast<int>(4. * kRampS * mFs / kMaxChunk) + 2);
    const Vec3 front = HeadingVector(g.yawDeg);
    const Vec3 right = HeadingVector(g.yawDeg + 90.);
    const double radius = std::clamp(mics.headRadiusM, 0.05, 0.15);
    const double shoulder = kShoulderDropPerRadius * radius;
    const double pinnaScale = std::clamp(mics.pinnaSize, 0.5, 2.) * c / kPinnaRate; // samples at 44.1 kHz -> metres
    const double pinnaAmount = mics.pinna ? std::clamp(mics.pinnaAmount, 0., 1.) : 0.;
    const double torso = mics.torsoEcho ? kShoulderReflection : 0.;
    for (int s = 0; s < kNumSources; s++)
    {
      const ImageList list = ComputeImages(g, sources[s], g.listener, g.sourceFacing);
      const auto& images = list.images;
      // Head source 0: the direct sound; 1..6: the first six first-order images.
      int imageOf[kHeadSources] = { -1, -1, -1, -1, -1, -1, -1 };
      for (int i = 0, h = 1; i < list.count && h < kHeadSources; i++)
        if (images[i].order == 1)
          imageOf[h++] = i;
      for (int h = 0; h < kHeadSources; h++)
      {
        const bool isDirect = h == 0;
        const bool used = binaural && s < nSources && (isDirect || imageOf[h] >= 0);
        const Vec3 pos = isDirect ? sources[s] : (imageOf[h] >= 0 ? images[imageOf[h]].position : sources[s]);
        const int cls = isDirect ? -1 : (imageOf[h] >= 0 ? images[imageOf[h]].reflectionClass : 0);
        const Vec3 toPos = pos - g.listener;
        const double dist = std::max(0.05, toPos.Length());
        const Vec3 dir = toPos * (1. / dist);
        const Vec3 facing = isDirect ? g.sourceFacing : (imageOf[h] >= 0 ? images[imageOf[h]].facing : g.sourceFacing);
        const double source = emitted(facing, dir) * (isDirect ? 1. : specular);
        const double phi = std::asin(std::clamp(dir.z, -1., 1.)) * kDeg;
        double theta = std::atan2(dir.Dot(right), dir.Dot(front)) * kDeg;
        if (theta > 90.) theta = 180. - theta;
        if (theta < -90.) theta = -180. - theta;
        for (int ear = 0; ear < 2; ear++)
        {
          const Capsule& low = caps[std::min(2 * ear, kMaxCapsules - 1)];
          const Capsule& high = caps[std::min(2 * ear + 1, kMaxCapsules - 1)];
          const double path = used ? low.PathFrom(dist, dir) : dist;
          const double g0 = used ? info.commonGain * source / dist : 0.;
          const double alpha = used ? high.GainFor(dir) : 0.;
          Tap* taps = &mHeadTaps[s][(h * 2 + ear) * kHeadTapsPerEar];
          const float minDelay = isDirect ? 0.f : 1.f;
          // Torso: low-passed (low part of the ear only), sources above the horizon.
          const double up = std::max(0., std::sin(phi / kDeg));
          taps[0].nextCls = cls;
          if (snap)
            taps[0].cls = cls;
          taps[0].capsule = 2 * ear;
          setTap(taps[0], path + 2. * shoulder * up, g0 * torso * up, minDelay);
          for (int n = 0; n < kPinnaEchoes; n++)
          {
            const PinnaEvent& e = kPinna[n];
            const double tau = e.A * std::cos(0.5 * theta / kDeg) * std::sin(e.D * (90. - phi) / kDeg) + e.B;
            const double extra = std::max(0., tau) * pinnaScale;
            const double rho = e.rho * pinnaAmount;
            for (int part = 0; part < 2; part++)
            {
              Tap& t = taps[1 + 2 * n + part];
              t.nextCls = cls;
              if (snap)
                t.cls = cls;
              t.capsule = 2 * ear + part;
              setTap(t, path + extra, g0 * rho * (part == 0 ? 1. : alpha), minDelay);
            }
          }
        }
      }
    }
  }

  std::sort(order2Times, order2Times + n2);
  info.mixingTimeS = n2 > 0 ? order2Times[n2 / 2] : 0.;

  // Class filters: reflection factors of the surfaces hit and air absorption over
  // the mean path length of the class.
  ClassTargets targets;
  targets.freqs = freqs;
  for (int cls = 0; cls < kNumReflectionClasses; cls++)
  {
    const double meanDist = classCount[cls] > 0 ? classDist[cls] / classCount[cls] : 0.;
    BandArray& targetDb = targets.db[cls];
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
  }
  if (snap || !mDeferDesigns)
  {
    // The designs (most of the cost of Configure) are made here.
    mClassTargetsReady = false;
    DesignClasses(targets, mFs, mDesigns);
    // New class filters: at once after a reset, otherwise crossfaded in Process()
    // (a jump of the coefficients of a running filter clicks).
    if (snap)
    {
      LoadClassBank(mBankActive);
      mBankFade = 1.f;
      mBankPending = false;
    }
    else
    {
      mBankPending = true;
    }
  }
  else
  {
    // Left to the caller (TakeClassTargets, then SetClassDesigns).
    mClassTargets = targets;
    mClassTargetsReady = true;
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
  // Always filtered (a flat design at 0 %), so that changing the spatialization
  // never switches the filter in or out; a new design crossfades from the old one.
  (void)maxLoss;
  mFreqs = freqs;
  mDirectPending = directDb;
  if (snap)
  {
    SetDirectDesign(mDirectActive, directDb, freqs);
    mDirectFade = 1.f;
  }
  return info;
}

void EarlyReflections::DesignClasses(const ClassTargets& targets, double fs, ClassDesigns& out)
{
  for (int cls = 0; cls < kNumReflectionClasses; cls++)
    out[cls] = ReflectionEqDesigner::Design(targets.freqs, targets.db[cls], fs);
}

bool EarlyReflections::TakeClassTargets(ClassTargets& out)
{
  if (!mClassTargetsReady)
    return false;
  out = mClassTargets;
  mClassTargetsReady = false;
  return true;
}

void EarlyReflections::SetClassDesigns(const ClassDesigns& designs)
{
  mDesigns = designs;
  mBankPending = true; // crossfaded in by Process()
}

namespace {

/** Fractional read at `age` samples back: cubic when possible, linear for the newest samples. */
inline float ReadAt(const DelayLine& line, float age)
{
  return age >= 2.f ? line.ReadCubic(age) : line.ReadLinear(age);
}

} // namespace

void EarlyReflections::LoadClassBank(int set)
{
  for (int cls = 0; cls < kNumReflectionClasses; cls++)
  {
    for (int k = 0; k < kMaxCapsules; k++)
      SetChainCoeffs(set, k * kNumReflectionClasses + cls, mDesigns[cls]);
    mClassGain[set][cls] = static_cast<float>(std::pow(10., mDesigns[cls].gainDb / 20.));
  }
}

void EarlyReflections::SetChainCoeffs(int set, int chain, const ReflectionEqDesign& design)
{
  FilterGroup& g = mBank[set][chain / 4];
  const int lane = chain % 4;
  for (int k = 0; k < kReflSections; k++)
  {
    const BiquadCoeffs& c = design.sections[k];
    g.b0[k][lane] = static_cast<float>(c.b0);
    g.b1[k][lane] = static_cast<float>(c.b1);
    g.b2[k][lane] = static_cast<float>(c.b2);
    g.a1[k][lane] = static_cast<float>(c.a1);
    g.a2[k][lane] = static_cast<float>(c.a2);
  }
}

void EarlyReflections::ClearChain(int chain)
{
  for (auto& bank : mBank)
  {
    FilterGroup& g = bank[chain / 4];
    for (int k = 0; k < kReflSections; k++)
      g.z1[k][chain % 4] = g.z2[k][chain % 4] = 0.f;
  }
}

void EarlyReflections::ProcessClassFilters(float* const* early, int nCaps, int n)
{
  // A new design waiting: load it into the idle bank, starting from the active
  // bank's state (the designs are close), and crossfade to it over kRampS.
  if (mBankFade >= 1.f && mBankPending)
  {
    const int next = 1 - mBankActive;
    LoadClassBank(next);
    for (int gi = 0; gi < kGroups; gi++)
      for (int k = 0; k < kReflSections; k++)
        for (int lane = 0; lane < 4; lane++)
        {
          mBank[next][gi].z1[k][lane] = mBank[mBankActive][gi].z1[k][lane];
          mBank[next][gi].z2[k][lane] = mBank[mBankActive][gi].z2[k][lane];
        }
    mBankActive = next;
    mBankFade = 0.f;
    mBankPending = false;
  }
  const float f0 = mBankFade;
  if (f0 < 1.f)
  {
    ProcessClassBank(1 - mBankActive, early, nCaps, n, f0, -mRampStep); // old bank: 1 - p
    ProcessClassBank(mBankActive, early, nCaps, n, f0, mRampStep);       // new bank: p
    mBankFade = std::min(1.f, f0 + n * mRampStep);
  }
  else
  {
    ProcessClassBank(mBankActive, early, nCaps, n, 1.f, 0.f);
  }
}

void EarlyReflections::ProcessClassBank(int set, float* const* early, int nCaps, int n, float f0, float step)
{
  // Output weight of sample i: p = min(1, f0 + (i + 1) |step|), or 1 - p for a
  // negative step (the bank fading out); 1 when step is 0.
  // Transposed direct form II, four chains per group; unused lanes read zeros.
  static const float kZeros[kMaxChunk] = {};
  const int nChains = nCaps * kNumReflectionClasses;
  for (int gi = 0; gi * 4 < nChains; gi++)
  {
    FilterGroup& g = mBank[set][gi];
    const float* in[4];
    float gain[4];
    int cap[4];
    for (int lane = 0; lane < 4; lane++)
    {
      const int chain = gi * 4 + lane;
      const bool used = chain < nChains;
      const int k = used ? chain / kNumReflectionClasses : 0, cls = used ? chain % kNumReflectionClasses : 0;
      in[lane] = used ? mBus[cls][k] : kZeros;
      gain[lane] = used ? mClassGain[set][cls] : 0.f;
      cap[lane] = k;
    }
    __m128 b0[kReflSections], b1[kReflSections], b2[kReflSections], a1[kReflSections], a2[kReflSections];
    __m128 z1[kReflSections], z2[kReflSections];
    for (int k = 0; k < kReflSections; k++)
    {
      b0[k] = _mm_load_ps(g.b0[k]); b1[k] = _mm_load_ps(g.b1[k]); b2[k] = _mm_load_ps(g.b2[k]);
      a1[k] = _mm_load_ps(g.a1[k]); a2[k] = _mm_load_ps(g.a2[k]);
      z1[k] = _mm_load_ps(g.z1[k]); z2[k] = _mm_load_ps(g.z2[k]);
    }
    const __m128 vGain = _mm_loadu_ps(gain);
    alignas(16) float y[4];
    for (int i = 0; i < n; i++)
    {
      __m128 v = _mm_set_ps(in[3][i], in[2][i], in[1][i], in[0][i]);
      for (int k = 0; k < kReflSections; k++)
      {
        const __m128 out = _mm_add_ps(_mm_mul_ps(b0[k], v), z1[k]);
        z1[k] = _mm_add_ps(_mm_sub_ps(_mm_mul_ps(b1[k], v), _mm_mul_ps(a1[k], out)), z2[k]);
        z2[k] = _mm_sub_ps(_mm_mul_ps(b2[k], v), _mm_mul_ps(a2[k], out));
        v = out;
      }
      __m128 out = _mm_mul_ps(v, vGain);
      if (step != 0.f)
      {
        const float p = std::min(1.f, f0 + (i + 1) * std::abs(step));
        out = _mm_mul_ps(out, _mm_set1_ps(step > 0.f ? p : 1.f - p));
      }
      _mm_store_ps(y, out);
      for (int lane = 0; lane < 4; lane++)
        early[cap[lane]][i] += y[lane]; // unused lanes add 0 to capsule 0
    }
    for (int k = 0; k < kReflSections; k++)
    {
      _mm_store_ps(g.z1[k], z1[k]);
      _mm_store_ps(g.z2[k], z2[k]);
    }
  }
}

void EarlyReflections::StartRamp(Tap& tap) const
{
  // Start the next ramp once the previous one has ended.
  if (tap.progress < 1.f)
    return;
  tap.delay = tap.targetDelay;
  tap.gain = tap.targetGain;
  if (tap.nextCls != tap.cls)
  {
    // The slot now holds an image of another reflection class, i.e. another class
    // filter. Switching the bus while the tap sounds would be a click: fade the
    // old image out on its own bus first, then switch and fade the new one in.
    if (tap.gain != 0.f)
    {
      tap.targetDelay = tap.delay;
      tap.targetGain = 0.f;
      tap.crossfade = false;
      tap.progress = 0.f;
      return;
    }
    tap.cls = tap.nextCls;
    tap.delay = tap.targetDelay = tap.nextDelay; // silent: the delay can jump
  }
  if (tap.nextDelay != tap.targetDelay || tap.nextGain != tap.targetGain)
  {
    tap.targetDelay = tap.nextDelay;
    tap.targetGain = tap.nextGain;
    tap.crossfade = std::abs(tap.targetDelay - tap.delay) > mGlideMax;
    tap.progress = 0.f;
  }
}

void EarlyReflections::RenderTap(DelayLine& line, Tap& tap, float* bus, int n)
{
  StartRamp(tap); // no-op when the caller already started it

  if (tap.progress >= 1.f)
  {
    // Steady tap (the usual case).
    if (tap.gain == 0.f)
      return;
    if (tap.delay >= 1.f)
    {
      line.AccumulateCubic(tap.delay, tap.gain, bus, n);
    }
    else
    {
      // Read(1) is the newest sample (n - 1); sample i is (n - i) reads back.
      for (int i = 0; i < n; i++)
        bus[i] += tap.gain * line.ReadLinear(tap.delay + static_cast<float>(n - i));
    }
    return;
  }

  const float p0 = tap.progress;
  tap.progress = std::min(1.f, p0 + n * mRampStep);
  if (tap.gain == 0.f && tap.targetGain == 0.f)
    return;
  for (int i = 0; i < n; i++)
  {
    const float p = std::min(1.f, p0 + (i + 1) * mRampStep);
    const float age = static_cast<float>(n - i);
    if (tap.crossfade)
    {
      bus[i] += (1.f - p) * tap.gain * ReadAt(line, tap.delay + age) + p * tap.targetGain * ReadAt(line, tap.targetDelay + age);
    }
    else
    {
      const float d = tap.delay + p * (tap.targetDelay - tap.delay);
      const float g = tap.gain + p * (tap.targetGain - tap.gain);
      bus[i] += g * ReadAt(line, d + age);
    }
  }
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
    // Image taps: the slots in use, the capsules still sounding.
    for (int slot = 0; slot < mSlotsInUse[s]; slot++)
      for (int k = 0; k < nCaps; k++)
      {
        Tap& tap = mTaps[s][slot * kMaxCapsules + k];
        StartRamp(tap); // may change the class, hence the bus
        RenderTap(line, tap, mBus[tap.cls][tap.capsule], n);
      }
    for (Tap& tap : mHeadTaps[s])
    {
      if (mHeadChunks == 0)
        break; // not binaural, and faded out
      StartRamp(tap); // may change the class, hence the bus
      if (tap.cls >= 0)
      {
        RenderTap(line, tap, mBus[tap.cls][tap.capsule], n);
      }
      else if (direct)
      {
        RenderTap(directLine, tap, direct[tap.capsule], n);
      }
      else
      {
        tap.cls = tap.nextCls;
        tap.delay = tap.targetDelay = tap.nextDelay;
        tap.gain = tap.targetGain = tap.nextGain;
        tap.progress = 1.f;
      }
    }
    for (int k = 0; k < kMaxCapsules; k++)
    {
      Tap& tap = mDirectTaps[s][k];
      if (direct)
      {
        RenderTap(directLine, tap, direct[k], n);
      }
      else
      {
        tap.delay = tap.targetDelay = tap.nextDelay;
        tap.gain = tap.targetGain = tap.nextGain;
        tap.progress = 1.f;
      }
    }
  }

  // Class filters, then the sum per capsule.
  ProcessClassFilters(early, nCaps, n);

  // Air absorption of the direct path (crossfading to a new design when it changed).
  if (mDirectFade >= 1.f && mDirectPending != mDirectDb[mDirectActive])
  {
    const int next = 1 - mDirectActive;
    SetDirectDesign(next, mDirectPending, mFreqs);
    // Start the new filters from the old ones' state: their designs are close.
    for (int k = 0; k < kMaxCapsules; k++)
      for (int j = 0; j < kReflSections; j++)
      {
        mDirectFilters[next][k][j].z1 = mDirectFilters[mDirectActive][k][j].z1;
        mDirectFilters[next][k][j].z2 = mDirectFilters[mDirectActive][k][j].z2;
      }
    mDirectActive = next;
    mDirectFade = 0.f;
  }
  if (direct)
  {
    const int cur = mDirectActive, old = 1 - mDirectActive;
    const float f0 = mDirectFade;
    for (int k = 0; k < nCaps; k++)
    {
      float* d = direct[k];
      auto& chain = mDirectFilters[cur][k];
      auto& oldChain = mDirectFilters[old][k];
      for (int i = 0; i < n; i++)
      {
        float v = d[i];
        for (auto& bq : chain)
          v = bq.Process(v);
        v *= mDirectGain[cur];
        if (f0 < 1.f)
        {
          const float p = std::min(1.f, f0 + (i + 1) * mRampStep);
          float w = d[i];
          for (auto& bq : oldChain)
            w = bq.Process(w);
          v = p * v + (1.f - p) * mDirectGain[old] * w;
        }
        d[i] = v;
      }
    }
  }
  if (mDirectFade < 1.f)
    mDirectFade = std::min(1.f, mDirectFade + n * mRampStep);

  if (mHeadChunks > 0)
    mHeadChunks--;

  // Capsules of a previous, larger array have faded out: stop processing them.
  if (mLiveCapsules <= mArray.count)
    return;
  bool extraBusy = false;
  auto busy = [&](const Tap& tap) {
    return tap.capsule >= mArray.count && (tap.gain != 0.f || tap.targetGain != 0.f || tap.nextGain != 0.f);
  };
  for (const auto& taps : mTaps)
    for (const Tap& tap : taps)
      extraBusy = extraBusy || busy(tap);
  for (const auto& taps : mHeadTaps)
    for (const Tap& tap : taps)
      extraBusy = extraBusy || busy(tap);
  if (mLiveCapsules > mArray.count && !extraBusy)
  {
    for (int k = mArray.count; k < mLiveCapsules; k++)
    {
      for (int cls = 0; cls < kNumReflectionClasses; cls++)
        ClearChain(k * kNumReflectionClasses + cls);
      for (auto& set : mDirectFilters)
        for (auto& bq : set[k])
          bq.Clear();
    }
    mLiveCapsules = mArray.count;
  }
}

} // namespace vr::dsp

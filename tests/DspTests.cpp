// VibeReverb - DSP unit tests (docs/ARCHITECTURE.md, section 12).
//
// Run: VibeReverbTests.exe            (all tests)
//      VibeReverbTests.exe --bench    (tests + CPU benchmark, static and while values move)
#include "TestFramework.h"

#include "dsp/AttenuationEq.h"
#include "dsp/DesignWorker.h"
#include "dsp/Biquad.h"
#include "dsp/DecayBands.h"
#include "dsp/Fdn.h"
#include "dsp/ReverbEngine.h"
#include "dsp/Smoother.h"
#include "acoustics/AirAbsorption.h"
#include "acoustics/ImageSources.h"
#include "acoustics/Room.h"
#include "dsp/EarlyReflections.h"
#include "dsp/ReflectionEq.h"
#include "state/FactoryPresets.h"
#include "spatial/MicArray.h"
#include "dsp/ParametricEq.h"
#include "dsp/Spectrum.h"
#include "state/History.h"
#include "dsp/Surround.h"
#include "dsp/ImpulseAnalysis.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <random>
#include <thread>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

using namespace vr::dsp;

namespace {

/** Renders the stereo wet impulse response of an engine (impulse on both inputs). */
void RenderImpulseResponse(ReverbEngine& engine, int length, std::vector<float>& outL, std::vector<float>& outR)
{
  outL.assign(length, 0.f);
  outR.assign(length, 0.f);
  std::vector<float> inL(length, 0.f), inR(length, 0.f);
  inL[0] = inR[0] = 1.f;
  engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), length);
}

/**
 * Measures the reverberation time (T30, extrapolated to 60 dB) of `ir` in a
 * 1/3-octave band around fc: band-pass, Schroeder backward integration, linear
 * fit of the energy decay curve between -5 and -35 dB.
 */
double MeasureT30(const std::vector<float>& ir, double fc, double fs)
{
  // Two cascaded band-pass sections give a reasonably selective 1/3-octave filter.
  Biquad bp1, bp2;
  const double q = 4.32;
  bp1.SetCoeffs(DesignBandPass(fc, q, fs));
  bp2.SetCoeffs(DesignBandPass(fc, q, fs));
  std::vector<double> e(ir.size());
  for (size_t i = 0; i < ir.size(); i++)
  {
    const double v = bp2.Process(bp1.Process(ir[i]));
    e[i] = v * v;
  }
  // Schroeder integral: energy remaining after each sample.
  std::vector<double> edc(e.size());
  double acc = 0.;
  for (size_t i = e.size(); i-- > 0;)
  {
    acc += e[i];
    edc[i] = acc;
  }
  const double total = edc[0];
  if (total <= 0.)
    return 0.;

  // Least-squares line through the EDC (dB) between -5 and -35 dB.
  double sx = 0., sy = 0., sxx = 0., sxy = 0.;
  int count = 0;
  for (size_t i = 0; i < edc.size(); i++)
  {
    const double db = 10. * std::log10(edc[i] / total + 1e-300);
    if (db > -5.)
      continue;
    if (db < -35.)
      break;
    const double t = i / fs;
    sx += t; sy += db; sxx += t * t; sxy += t * db;
    count++;
  }
  if (count < 10)
    return 0.;
  const double slope = (count * sxy - sx * sy) / (count * sxx - sx * sx); // dB per second
  return slope < 0. ? -60. / slope : 0.;
}

bool AllFinite(const std::vector<float>& v)
{
  for (float x : v)
    if (!std::isfinite(x))
      return false;
  return true;
}

} // namespace

// ---------------------------------------------------------------------------

TEST_CASE("Smoother converges to its target")
{
  vr::dsp::OnePoleSmoother s;
  s.SetTime(20., 48000.);
  s.Reset(0.);
  s.SetTarget(1.);
  for (int i = 0; i < 48000; i++)
    s.Process();
  CHECK_MSG(std::abs(s.GetCurrent() - 1.) < 1e-6, "value %g", s.GetCurrent());
}

TEST_CASE("Delay line cubic read is exact at integer delays")
{
  DelayLine d;
  d.Prepare(64);
  for (int i = 0; i < 40; i++)
    d.Write(static_cast<float>(i));
  // Last written value is 39, so the sample 5 steps back is 35.
  CHECK(d.Read(5) == 35.f);
  CHECK(std::abs(d.ReadCubic(5.f) - 35.f) < 1e-5f);
  // A linear ramp is interpolated exactly by a cubic.
  CHECK_MSG(std::abs(d.ReadCubic(5.25f) - 34.75f) < 1e-4f, "got %g", d.ReadCubic(5.25f));
}

TEST_CASE("RBJ filters: peaking gain at centre, shelves at the extremes")
{
  const double fs = 48000.;
  const BiquadCoeffs peak = DesignPeaking(1000., 1.4, -6., fs);
  CHECK_MSG(std::abs(peak.MagnitudeDb(2. * kPi * 1000. / fs) + 6.) < 1e-6, "%g", peak.MagnitudeDb(2. * kPi * 1000. / fs));
  const BiquadCoeffs low = DesignLowShelf(200., -4., fs);
  CHECK_MSG(std::abs(low.MagnitudeDb(2. * kPi * 5. / fs) + 4.) < 0.05, "%g", low.MagnitudeDb(2. * kPi * 5. / fs));
  const BiquadCoeffs high = DesignHighShelf(5000., -4., fs);
  CHECK_MSG(std::abs(high.MagnitudeDb(2. * kPi * 22000. / fs) + 4.) < 0.1, "%g", high.MagnitudeDb(2. * kPi * 22000. / fs));
}

TEST_CASE("Attenuation EQ: designed loss matches the target at the band centres")
{
  for (double fs : { 44100., 48000., 96000. })
  {
    for (const auto& preset : Rt60Presets())
    {
      const BandArray freqs = DefaultBandFreqs();
      const double meanDelay = 0.025 * fs;
      const AttenuationDesign d = AttenuationDesigner::Design(freqs, preset.rt60, fs, meanDelay);
      BiquadCoeffs sections[kEqSections];
      double broadband = 0.;
      AttenuationDesigner::SectionsForDelay(d, meanDelay, sections, broadband);
      for (int k = 0; k < kNumDecayBands; k++)
      {
        const double target = -60. * meanDelay / (fs * preset.rt60[k]);
        const double got = AttenuationDesigner::CascadeDb(sections, broadband, d.freqs[k], fs);
        const double tol = std::max(0.1, 0.06 * std::abs(target));
        CHECK_MSG(std::abs(got - target) <= tol, "fs %g, %s, band %d (%g Hz): target %.3f dB, got %.3f dB",
                  fs, preset.name, k, d.freqs[k], target, got);
      }
    }
  }
}

TEST_CASE("Attenuation EQ: loop gain stays below 0 dB everywhere")
{
  // Very long decays with a steep curve are the worst case for overshoot.
  BandArray rt;
  for (int k = 0; k < kNumDecayBands; k++)
    rt[k] = (k % 2) ? 30. : 0.5;
  const double fs = 48000.;
  const AttenuationDesign d = AttenuationDesigner::Design(DefaultBandFreqs(), rt, fs, 1200.);
  BiquadCoeffs sections[kEqSections];
  double broadband = 0.;
  AttenuationDesigner::SectionsForDelay(d, 1200., sections, broadband);
  double maxDb = -1e9;
  for (int i = 0; i <= 2000; i++)
  {
    const double f = 10. * std::pow(2390., i / 2000.);
    maxDb = std::max(maxDb, AttenuationDesigner::CascadeDb(sections, broadband, f, fs));
  }
  CHECK_MSG(maxDb < 0., "max loop gain %g dB", maxDb);
}

TEST_CASE("FDN is lossless with the attenuation removed (every matrix, all orders)")
{
  for (MatrixType m : { MatrixType::Householder, MatrixType::NestedHouseholder, MatrixType::Hadamard })
  {
    for (int order : Fdn::kOrders)
    {
      Fdn fdn;
      fdn.Prepare(48000.);
      fdn.SetOrder(order);
      fdn.SetMatrix(m);
      fdn.SnapMatrix();
      fdn.SetLossless();
      fdn.SetModulation(0.5, 0.); // no modulation: integer delays
      // The rotations of the time-varying matrix are orthogonal: they keep the energy.
      fdn.SetMatrixModulation(2., Fdn::kMaxMatrixModRad);
      fdn.SnapMatrixModulation();
      // So is the all-pass in each line (with the weight 1 - g^2 on its buffer).
      fdn.SetLineAllpass(Fdn::kMaxLineAllpassGain);
      fdn.SnapLineAllpass();

      std::vector<float> in(1, 0.f), outL(1, 0.f), outR(1, 0.f);
      std::mt19937 rng(order);
      std::normal_distribution<float> noise;
      // Fill the network with noise, then let it run without input.
      for (int i = 0; i < 4000; i++)
      {
        in[0] = noise(rng);
        fdn.Process(in.data(), in.data(), outL.data(), outR.data(), 1);
      }
      in[0] = 0.f;
      const double e0 = fdn.StoredEnergy();
      for (int i = 0; i < 20000; i++)
        fdn.Process(in.data(), in.data(), outL.data(), outR.data(), 1);
      const double e1 = fdn.StoredEnergy();
      CHECK_MSG(std::abs(e1 - e0) <= 1e-3 * e0, "matrix %d, order %d: energy %g -> %g", int(m), order, e0, e1);
    }
  }
}

TEST_CASE("RT60 per band is within 10 % of the target (44.1, 48, 96 kHz; N = 8 and 16)")
{
  double worst = 0.;
  double sumErr = 0.;
  int count = 0;
  for (double fs : { 44100., 48000., 96000. })
  {
    for (int order : { 8, 16 })
    {
      for (int presetIdx : { 0, 2 }) // Flat 2 s and Warm hall
      {
        const auto& preset = Rt60Presets()[presetIdx];
        ReverbEngine engine;
        ReverbSettings s;
        s.order = order;
        s.decayMode = vr::acoustics::DecayMode::Manual;
        s.rt60 = preset.rt60;
        // A room whose mean free path gives FDN delays of about 11 to 41 ms.
        s.room.width = 16.; s.room.length = 20.; s.room.height = 7.;
        s.modDepthMs = 0.1;
        // One impulse response is one realization: with the time-varying matrix the
        // T30 of the low bands scatters by about 10 % from one to the next. This test
        // checks the attenuation design, so the matrix is fixed here; the decay with
        // the time-varying matrix is checked on averaged responses (see below).
        s.matrixModRad = 0.;
        // The line all-passes add group delay ripple that one response shows as scatter
        // in the low bands: off here, checked on averaged responses below.
        s.lineAllpassGain = 0.;
        engine.SetSettings(s);
        engine.SetPartsEnabled(false, true); // late reverb only
        engine.Prepare(fs);

        const double maxRt = *std::max_element(preset.rt60.begin(), preset.rt60.end());
        const int length = static_cast<int>(fs * maxRt * 1.4);
        std::vector<float> irL, irR;
        RenderImpulseResponse(engine, length, irL, irR);
        std::vector<float> ir(length);
        for (int i = 0; i < length; i++)
          ir[i] = irL[i] + irR[i];

        for (int k = 0; k < kNumDecayBands; k++)
        {
          const double fc = engine.GetDesign().freqs[k];
          const double measured = MeasureT30(ir, fc, fs);
          const double target = preset.rt60[k];
          worst = std::max(worst, std::abs(measured - target) / target);
          sumErr += std::abs(measured - target) / target;
          count++;
          CHECK_MSG(std::abs(measured - target) <= 0.10 * target,
                    "fs %g, N %d, %s, band %d (%g Hz): target %.2f s, measured %.2f s",
                    fs, order, preset.name, k, fc, target, measured);
        }
      }
    }
  }
  std::printf("     RT60 error: mean %.1f %%, worst %.1f %% over %d bands\n", 100. * sumErr / count, 100. * worst, count);
}

TEST_CASE("Random settings: output stays finite and decays")
{
  std::mt19937 rng(1234);
  std::uniform_real_distribution<double> u(0., 1.);
  std::normal_distribution<float> noise;
  const double fs = 48000.;
  for (int trial = 0; trial < 24; trial++)
  {
    ReverbSettings s;
    s.order = Fdn::kOrders[trial % 6];
    s.matrix = static_cast<MatrixType>((trial / 6 + trial) % 3); // every matrix meets every order
    for (int k = 0; k < kNumDecayBands; k++)
    {
      s.rt60[k] = kMinRt60 * std::pow(kMaxRt60 / kMinRt60, u(rng));
      s.bandFreqs[k] = 30. * std::pow(600., u(rng)); // unsorted on purpose
    }
    s.decayMode = static_cast<vr::acoustics::DecayMode>(trial % 3);
    s.room.scale = 0.25 * std::pow(16., u(rng));
    s.room.width = 1. + 59. * u(rng);
    s.room.length = 1. + 149. * u(rng);
    s.room.height = 2. + 48. * u(rng);
    s.room.source = { 60. * u(rng), 150. * u(rng), 50. * u(rng) };
    s.room.listener = { 60. * u(rng), 150. * u(rng), 50. * u(rng) };
    s.room.listenerYawDeg = 360. * u(rng) - 180.;
    for (auto& surf : s.room.absorption)
      for (double& a : surf)
        a = u(rng);
    s.stereoSource = (trial % 4) != 0;
    s.spatialization = u(rng);
    s.preDelayMs = 100. * u(rng);
    s.diffusion = u(rng);
    s.modDepthMs = 2. * u(rng);
    s.modRateHz = 0.05 + 2. * u(rng);
    s.decayScale = 0.25 * std::pow(16., u(rng));

    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);

    const int n = static_cast<int>(fs * 3);
    std::vector<float> in(n, 0.f), outL(n), outR(n);
    for (int i = 0; i < n / 3; i++)
      in[i] = 0.3f * noise(rng);
    engine.Process(in.data(), in.data(), outL.data(), outR.data(), n);

    CHECK_MSG(AllFinite(outL) && AllFinite(outR), "trial %d produced NaN/Inf", trial);
    float peakAll = 0.f, peakEnd = 0.f;
    for (int i = 0; i < n; i++)
    {
      peakAll = std::max(peakAll, std::abs(outL[i]));
      if (i > n - n / 6)
        peakEnd = std::max(peakEnd, std::abs(outL[i]));
    }
    CHECK_MSG(peakEnd <= peakAll * 1.001f, "trial %d grows: peak %g, end %g", trial, peakAll, peakEnd);
  }
}

TEST_CASE("Changing the FDN order crossfades without a jump")
{
  const double fs = 48000.;
  ReverbEngine engine;
  ReverbSettings s;
  s.order = 16;
  engine.SetSettings(s);
  engine.Prepare(fs);

  // Steady noise through the reverb, then the order changes.
  const int n = static_cast<int>(fs * 2);
  std::vector<float> in(n), outL(n), outR(n);
  std::mt19937 rng(99);
  std::normal_distribution<float> noise;
  for (int i = 0; i < n; i++)
    in[i] = 0.2f * noise(rng);
  const int half = n / 2;
  engine.Process(in.data(), in.data(), outL.data(), outR.data(), half);
  s.order = 8;
  engine.SetSettings(s);
  engine.Process(in.data() + half, in.data() + half, outL.data() + half, outR.data() + half, n - half);

  auto maxStep = [&](int from, int to) {
    float m = 0.f;
    for (int i = from + 1; i < to; i++)
      m = std::max(m, std::abs(outL[i] - outL[i - 1]));
    return m;
  };
  // The largest sample-to-sample step during the change must stay in the range of
  // the steps of the half second before it (no click).
  const float before = maxStep(half - 24000, half);
  const float around = maxStep(half, half + 9600);
  CHECK_MSG(AllFinite(outL), "%s", "NaN/Inf");
  CHECK_MSG(around <= 1.5f * before, "max step before %g, during the change %g", before, around);
}


// ---------------------------------------------------------------------------
// M2: room acoustics and early reflections
// ---------------------------------------------------------------------------

TEST_CASE("Air absorption (ISO 9613-1) is in the expected range")
{
  using namespace vr::acoustics;
  // Reference: ISO 9613-1 table values at 20 degrees C, 50 % RH are about
  // 1.1 dB/km at 250 Hz... 4.7 at 1 kHz, 9.9 at 2 kHz and 29.7 dB/km at 4 kHz.
  const double a1k = 1000. * AirAttenuationDbPerMetre(1000., 20., 50.);
  const double a2k = 1000. * AirAttenuationDbPerMetre(2000., 20., 50.);
  const double a4k = 1000. * AirAttenuationDbPerMetre(4000., 20., 50.);
  CHECK_MSG(a1k > 4.0 && a1k < 5.5, "1 kHz: %g dB/km", a1k);
  CHECK_MSG(a2k > 8.5 && a2k < 11.5, "2 kHz: %g dB/km", a2k);
  CHECK_MSG(a4k > 25. && a4k < 35., "4 kHz: %g dB/km", a4k);
  CHECK(AirAttenuationDbPerMetre(8000., 20., 50.) > AirAttenuationDbPerMetre(4000., 20., 50.));
  const double c = SpeedOfSound(20.);
  CHECK_MSG(std::abs(c - 343.2) < 0.5, "c = %g", c);
}

TEST_CASE("Reverberation time: Sabine and Eyring")
{
  using namespace vr::acoustics;
  RoomSettings r;
  r.width = 10.; r.length = 10.; r.height = 10.;
  r.humidityPct = 100.; r.temperatureC = 20.;
  for (auto& surf : r.absorption)
    surf.fill(0.1);
  BandArray f;
  f.fill(125.); // little air absorption
  r.formula = Rt60Formula::Sabine;
  const double sabine = PhysicalRt60(r, f)[0];
  r.formula = Rt60Formula::Eyring;
  const double eyring = PhysicalRt60(r, f)[0];
  // Sabine: 0.161 * 1000 / (600 * 0.1) = 2.68 s; Eyring is shorter: 2.55 s.
  CHECK_MSG(std::abs(sabine - 2.683) < 0.03, "Sabine %g s", sabine);
  CHECK_MSG(std::abs(eyring - 0.161 * 1000. / (-600. * std::log(0.9))) < 0.03, "Eyring %g s", eyring);
  CHECK(eyring < sabine);
}

TEST_CASE("Image sources: 24 images with the right orders and first-order positions")
{
  using namespace vr::acoustics;
  const Vec3 src { 2., 3., 1.5 };
  const auto images = ComputeImageSources(src, 10., 20., 5.);
  int order1 = 0, order2 = 0;
  int perClass[kNumReflectionClasses] = {};
  for (const auto& img : images)
  {
    (img.order == 1 ? order1 : order2)++;
    perClass[img.reflectionClass]++;
  }
  CHECK(order1 == 6 && order2 == 18);
  CHECK_MSG(perClass[kClassW] == 4 && perClass[kClassC] == 1 && perClass[kClassF] == 1, "%d %d %d",
            perClass[kClassW], perClass[kClassC], perClass[kClassF]);
  CHECK_MSG(perClass[kClassWW] == 8 && perClass[kClassWC] == 4 && perClass[kClassWF] == 4 && perClass[kClassCF] == 2,
            "%d %d %d %d", perClass[kClassWW], perClass[kClassWC], perClass[kClassWF], perClass[kClassCF]);
  // The floor image is below the floor, the ceiling image above the ceiling.
  bool floorOk = false, ceilOk = false;
  for (const auto& img : images)
  {
    if (img.reflectionClass == kClassF) floorOk = std::abs(img.position.z + 1.5) < 1e-9;
    if (img.reflectionClass == kClassC) ceilOk = std::abs(img.position.z - 8.5) < 1e-9;
  }
  CHECK(floorOk && ceilOk);
}

TEST_CASE("Reflection filter matches material curves (1 dB, or 10 % beyond -10 dB)")
{
  using namespace vr::acoustics;
  double worst = 0.;
  for (double fs : { 44100., 48000., 96000. })
  {
    const BandArray freqs = AttenuationDesigner::SanitizeFreqs(DefaultBandFreqs(), fs);
    for (const auto& matA : MaterialLibrary())
    {
      for (const auto& matB : { MaterialLibrary()[0], MaterialLibrary()[14] })
      {
        // A second-order reflection on two materials plus 40 m of air.
        BandArray target {};
        for (int k = 0; k < kNumDecayBands; k++)
          target[k] = 10. * std::log10(1. - std::min(0.99, MaterialAbsorptionAt(matA, freqs[k])))
                    + 10. * std::log10(1. - std::min(0.99, MaterialAbsorptionAt(matB, freqs[k])))
                    - 40. * AirAttenuationDbPerMetre(freqs[k], 20., 50.);
        const ReflectionEqDesign d = ReflectionEqDesigner::Design(freqs, target, fs);
        for (int k = 0; k < kNumDecayBands; k++)
        {
          const double err = std::abs(ReflectionEqDesigner::ResponseDb(d, freqs[k], fs) - target[k]);
          worst = std::max(worst, err);
          // 1 dB, or 10 % of the attenuation for very absorbent pairs (beyond -10 dB).
          CHECK_MSG(err < std::max(1.0, 0.1 * std::abs(target[k])), "fs %g, %s + %s, band %d: target %.2f dB, error %.2f dB", fs, matA.name, matB.name, k, target[k], err);
        }
      }
    }
  }
  std::printf("     worst error %.2f dB\n", worst);
}

TEST_CASE("Early reflections: first reflection arrives at the right time and level")
{
  using namespace vr::acoustics;
  const double fs = 48000.;
  ReverbSettings s;
  s.room.width = 10.; s.room.length = 20.; s.room.height = 50.; // high ceiling: the floor is first
  s.room.source = { 5., 5., 1.5 };
  s.room.listener = { 5., 15., 1.5 };
  s.room.sourceWidth = 0.;
  for (auto& surf : s.room.absorption) surf.fill(0.);
  s.room.humidityPct = 100.;
  s.stereoSource = false;
  s.spatialization = 1.; // absolute delays and 1/r gains
  s.width = 1.;
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.SetPartsEnabled(true, false);
  engine.Prepare(fs);
  std::vector<float> irL, irR;
  RenderImpulseResponse(engine, static_cast<int>(0.2 * fs), irL, irR);

  // Floor reflection: source mirrored to z = -1.5 -> path sqrt(10^2 + 3^2) = 10.44 m.
  const double c = SpeedOfSound(s.room.temperatureC);
  const double expectedT = std::sqrt(100. + 9.) / c;
  int first = 0;
  float peak = 0.f;
  for (int i = 0; i < static_cast<int>(irL.size()); i++)
    if (std::abs(irL[i]) > 1e-4f) { first = i; break; }
  // The tap is fractional: its area (DC gain of the interpolator) is the level.
  for (int i = first - 2; i < first + 8; i++)
    peak += irL[i];
  CHECK_MSG(std::abs(first / fs - expectedT) < 0.0005, "first arrival %.4f s, expected %.4f s", first / fs, expectedT);
  // Level: 1/r times the cardioid gain (seen 55 degrees off axis, slightly below).
  const double expectedGain = (1. / std::sqrt(109.)) * (0.5 + 0.5 * std::cos(55. * kPi / 180.) * (10. / std::sqrt(109.)));
  CHECK_MSG(std::abs(20. * std::log10(peak / expectedGain)) < 1.5, "peak %g, expected about %g", peak, expectedGain);
}

TEST_CASE("Late reverb level matches the diffuse field of the room (within 3 dB)")
{
  using namespace vr::acoustics;
  const double fs = 48000.;
  for (int trial = 0; trial < 3; trial++)
  {
    ReverbSettings s;
    s.decayMode = DecayMode::Manual;
    s.rt60.fill(2.);
    s.spatialization = 1.;
    s.stereoSource = false;
    s.room.width = 8. + 12. * trial;
    s.room.length = 12. + 15. * trial;
    s.room.height = 4. + 5. * trial;
    s.room.source = { s.room.width / 2., 3., 1.5 };
    s.room.listener = { s.room.width / 2., s.room.length * 0.6, 1.5 };
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.SetPartsEnabled(false, true);
    engine.Prepare(fs);
    const int len = static_cast<int>(1.0 * fs);
    std::vector<float> irL, irR;
    RenderImpulseResponse(engine, len, irL, irR);

    const RoomGeometry g = MakeGeometry(s.room);
    const double c = SpeedOfSound(s.room.temperatureC);
    // Measured: mean power over 200 ms starting 50 ms after the mixing time.
    const double t0 = engine.GetEarlyInfo().mixingTimeS + 0.05;
    const int i0 = static_cast<int>(t0 * fs), i1 = i0 + static_cast<int>(0.2 * fs);
    double measured = 0., expected = 0.;
    for (int i = i0; i < i1; i++)
    {
      measured += irL[i] * irL[i];
      expected += 4. * kPi * c / (g.Volume() * fs) / 3. * std::exp(-13.8155 * (i / fs) / 2.);
    }
    const double errDb = 10. * std::log10(measured / expected);
    std::printf("     room %d (V = %.0f m3): late level %+.1f dB from the diffuse field\n", trial, g.Volume(), errDb);
    CHECK_MSG(std::abs(errDb) < 3., "room %d (V = %.0f m3): late level %.1f dB from the diffuse field", trial, g.Volume(), errDb);
  }
}


TEST_CASE("Factory spaces have plausible decay times")
{
  using namespace vr::acoustics;
  // Expected mid-frequency RT60 ranges (s), from the published values the spaces
  // are based on (see FactoryPresets.h): living room, live room, scoring stage,
  // Wigmore Hall, Musikverein (occupied), stone church, large cathedral,
  // basilica, Baroque Latin-cross church, rotunda (the Pantheon: model only).
  static const double lo[] = { 0.40, 0.40, 1.1, 1.3, 1.8, 2.8, 4.8, 4.0, 3.0, 5.0 };
  static const double hi[] = { 0.60, 0.65, 1.5, 1.7, 2.2, 4.0, 6.5, 7.0, 5.0, 12.0 };
  static_assert(sizeof(lo) / sizeof(lo[0]) == std::tuple_size_v<std::decay_t<decltype(vr::FactorySpaces())>>);
  for (int i = 0; i < static_cast<int>(vr::FactorySpaces().size()); i++)
  {
    const auto& sp = vr::FactorySpaces()[i];
    RoomSettings r;
    r.width = sp.w; r.length = sp.l; r.height = sp.h;
    r.shape.shape = sp.shape; r.shape.naveWidth = sp.naveWidth; r.shape.transeptWidth = sp.transeptWidth;
    r.shape.rotundaSides = sp.sides; r.shape.vaultRise = sp.vaultRise;
    const BandArray freqs = DefaultBandFreqs();
    for (int surf = 0; surf < 3; surf++)
      r.absorption[surf] = MaterialAtBands(MaterialLibrary()[sp.material[surf]], freqs);
    const BandArray rt = PhysicalRt60(r, freqs);
    const double mid = std::sqrt(rt[6] * rt[7]);
    std::printf("     %-14s %6.0f m3  RT60:", sp.name, MakeGeometry(r).Volume());
    for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
      std::printf(" %.2f", rt[k]);
    std::printf("  (mid %.2f s)\n", mid);
    CHECK_MSG(mid >= lo[i] && mid <= hi[i], "%s: %.2f s", sp.name, mid);
    // Bass ratio of real rooms: the 125 Hz decay stays within about 1.5 x the mid value.
    CHECK_MSG(rt[1] <= 1.5 * mid, "%s: bass decay %.2f s too long", sp.name, rt[1]);
  }
}


// ---------------------------------------------------------------------------
// M3: microphone arrays, spatialized dry signal, late-field coherence
// ---------------------------------------------------------------------------

TEST_CASE("Microphone arrays: geometry and output mixes")
{
  using namespace vr::spatial;
  const Vec3 lis { 5., 5., 1.5 };
  ArraySettings a;
  a.type = ArrayType::ORTF; a.spacingM = 0.17; a.angleDeg = 110.; a.pattern = 0.5;
  MicArray m = MakeMicArray(a, lis, 0.);
  CHECK(m.count == 2);
  CHECK_MSG(std::abs((m.caps[0].position - m.caps[1].position).Length() - 0.17) < 1e-9, "ORTF spacing");
  CHECK_MSG(std::abs(std::acos(m.caps[0].axis.Dot(m.caps[1].axis)) * 180. / kPi - 110.) < 1e-6, "ORTF angle");
  CHECK_MSG(m.caps[0].position.x < m.caps[1].position.x, "left capsule on the left (facing -y)");

  a.type = ArrayType::Decca; a.spacingM = 2.; a.pattern = 1.; a.centreOffsetM = 1.5; a.centreLevelDb = -3.;
  m = MakeMicArray(a, lis, 90.); // facing the right wall (+x)
  CHECK(m.count == 3);
  CHECK_MSG(std::abs(m.caps[2].position.x - 6.5) < 1e-9 && std::abs(m.caps[2].position.y - 5.) < 1e-9, "Decca centre forward");
  CHECK_MSG(std::abs(m.mix[0][2] - std::pow(10., -3. / 20.)) < 1e-9 && m.mix[0][2] == m.mix[1][2], "Decca centre in L and R");

  a.type = ArrayType::MidSide; a.pattern = 0.5;
  m = MakeMicArray(a, lis, 0.);
  CHECK(m.mix[0][0] == 1. && m.mix[1][0] == 1. && m.mix[0][1] == 1. && m.mix[1][1] == -1.);
  CHECK_MSG(m.caps[1].pattern == 0. && std::abs(m.caps[1].axis.x + 1.) < 1e-9, "side figure-8 points left");

  // Diffuse coherence: XY cardioids at 90 degrees -> 0.75; Blumlein -> 0; spaced omnis -> sinc(kd).
  Capsule c1 { lis, vr::acoustics::HeadingVector(-45.), 0.5 }, c2 { lis, vr::acoustics::HeadingVector(45.), 0.5 };
  CHECK(std::abs(DiffuseCoherence(c1, c2, 1000., 343.) - 0.75) < 1e-9);
  c1.pattern = c2.pattern = 0.;
  CHECK(std::abs(DiffuseCoherence(c1, c2, 1000., 343.)) < 1e-9);
  Capsule o1 { lis, vr::acoustics::HeadingVector(0.), 1. }, o2 { lis + Vec3 { 1., 0., 0. }, vr::acoustics::HeadingVector(0.), 1. };
  const double kd = 2. * kPi * 100. / 343.;
  CHECK(std::abs(DiffuseCoherence(o1, o2, 100., 343.) - std::sin(kd) / kd) < 1e-9);
}

namespace {

ReverbSettings DrySettings(double spatialization, vr::spatial::ArrayType type)
{
  ReverbSettings s;
  s.room.width = 20.; s.room.length = 30.; s.room.height = 12.;
  s.room.source = { 10., 5., 1.5 };
  s.room.listener = { 10., 15., 1.5 }; // 10 m straight ahead
  s.room.humidityPct = 100.;           // little air absorption
  s.stereoSource = false;
  s.spatialization = spatialization;
  s.mics.type = type;
  const auto& d = vr::spatial::GetArrayDefaults(type);
  s.mics.spacingM = d.spacingCm / 100.;
  s.mics.angleDeg = d.angleDeg;
  s.mics.pattern = d.pattern;
  return s;
}

void RenderDry(const ReverbSettings& s, int length, std::vector<float>& dryL, std::vector<float>& dryR)
{
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.Prepare(48000.);
  std::vector<float> in(length, 0.f), wetL(length), wetR(length);
  in[0] = 1.f;
  dryL.assign(length, 0.f);
  dryR.assign(length, 0.f);
  engine.Process(in.data(), in.data(), wetL.data(), wetR.data(), dryL.data(), dryR.data(), length);
}

double Correlation(const std::vector<float>& a, const std::vector<float>& b, int i0, int i1)
{
  double ab = 0., aa = 0., bb = 0.;
  for (int i = i0; i < i1; i++)
  {
    ab += a[i] * b[i];
    aa += a[i] * a[i];
    bb += b[i] * b[i];
  }
  return ab / std::sqrt(aa * bb + 1e-30);
}

} // namespace

TEST_CASE("Dry signal: no latency at input level when normalized, true distance when spatialized")
{
  using namespace vr::spatial;
  const double fs = 48000.;
  for (ArrayType type : { ArrayType::XY, ArrayType::ORTF, ArrayType::AB, ArrayType::Decca, ArrayType::MidSide })
  {
    std::vector<float> l, r;
    RenderDry(DrySettings(0., type), 4096, l, r);
    int first = 0;
    while (first < 4096 && std::abs(l[first]) < 1e-6f && std::abs(r[first]) < 1e-6f) first++;
    // Level: area of the response (DC gain), loudest channel = 1.
    double areaL = 0., areaR = 0.;
    for (int i = 0; i < 4096; i++) { areaL += l[i]; areaR += r[i]; }
    const char* name = GetArrayDefaults(type).name;
    CHECK_MSG(first == 0, "%s: dry starts at sample %d", name, first);
    CHECK_MSG(std::abs(std::max(std::abs(areaL), std::abs(areaR)) - 1.) < 0.02, "%s: dry level %.3f / %.3f", name, areaL, areaR);
    CHECK_MSG(std::abs(areaL - areaR) < 0.02, "%s: centred source gives equal channels (%.3f / %.3f)", name, areaL, areaR);
  }

  // Fully spatialized XY: arrival at 10 m / c, gain cos-pattern(45 deg) / 10 m.
  std::vector<float> l, r;
  RenderDry(DrySettings(1., ArrayType::XY), 4096, l, r);
  const double c = vr::acoustics::SpeedOfSound(20.);
  int first = 0;
  while (first < 4096 && std::abs(l[first]) < 1e-6f) first++;
  double area = 0.;
  for (float v : l) area += v;
  const double expected = (0.5 + 0.5 * std::cos(45. * kPi / 180.)) / 10.;
  CHECK_MSG(std::abs(first - 10. / c * fs) < 3., "spatialized arrival at sample %d, expected %.1f", first, 10. / c * fs);
  CHECK_MSG(std::abs(20. * std::log10(area / expected)) < 0.5, "spatialized level %.4f, expected %.4f", area, expected);
}

TEST_CASE("Late field: coherence between left and right follows the array")
{
  using namespace vr::spatial;
  const double fs = 48000.;
  struct Case { ArrayType type; double spacingCm; double bandHz; double expected; };
  // Coincident cardioids at 90 degrees: 0.75 at all frequencies. Crossed figure-8s: 0.
  // Omnis 1 m apart: decorrelated well above c / (2 pi d) = 55 Hz.
  const Case cases[] = {
    { ArrayType::XY, 0., 0., 0.75 },
    { ArrayType::Blumlein, 0., 0., 0. },
    { ArrayType::AB, 100., 2000., 0. },
  };
  for (const Case& k : cases)
  {
    ReverbSettings s = DrySettings(1., k.type);
    s.mics.spacingM = k.spacingCm / 100.;
    s.decayMode = vr::acoustics::DecayMode::Manual;
    s.rt60.fill(3.);
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.SetPartsEnabled(false, true);
    engine.Prepare(fs);
    std::vector<float> l, r;
    RenderImpulseResponse(engine, static_cast<int>(2. * fs), l, r);
    if (k.bandHz > 0.)
    {
      Biquad a1, a2, b1, b2;
      for (Biquad* b : { &a1, &a2, &b1, &b2 })
        b->SetCoeffs(DesignBandPass(k.bandHz, 2., fs));
      for (size_t i = 0; i < l.size(); i++)
      {
        l[i] = static_cast<float>(a2.Process(a1.Process(l[i])));
        r[i] = static_cast<float>(b2.Process(b1.Process(r[i])));
      }
    }
    const double rho = Correlation(l, r, static_cast<int>(0.3 * fs), static_cast<int>(1.8 * fs));
    std::printf("     %-9s late-field coherence %.2f (target %.2f)\n", GetArrayDefaults(k.type).name, rho, k.expected);
    CHECK_MSG(std::abs(rho - k.expected) < 0.12, "%s: coherence %.2f, expected %.2f", GetArrayDefaults(k.type).name, rho, k.expected);
  }
}


// ---------------------------------------------------------------------------
// M4: equalizers and click-free changes
// ---------------------------------------------------------------------------

namespace {

/** Steady-state gain (dB) of an EQ for a sine at f, measured after the transient. */
double MeasureEqGainDb(ParametricEq& eq, double f, double fs)
{
  const int n = static_cast<int>(0.5 * fs);
  std::vector<float> l(n), r(n);
  for (int i = 0; i < n; i++)
    l[i] = r[i] = static_cast<float>(std::sin(2. * kPi * f * i / fs));
  eq.Reset();
  eq.Process(l.data(), r.data(), n);
  double e = 0.;
  for (int i = n / 2; i < n; i++)
    e += l[i] * l[i];
  return 10. * std::log10(e / (n / 2) / 0.5);
}

/**
 * T30 (as MeasureT30) of the energy decay averaged over several impulse responses:
 * the responses of a time-varying network differ from one impulse to the next.
 */
double MeasureT30Averaged(const std::vector<std::vector<float>>& irs, double fc, double fs)
{
  const size_t length = irs.front().size();
  std::vector<double> e(length, 0.);
  for (const auto& ir : irs)
  {
    Biquad bp1, bp2;
    bp1.SetCoeffs(DesignBandPass(fc, 4.32, fs));
    bp2.SetCoeffs(DesignBandPass(fc, 4.32, fs));
    for (size_t i = 0; i < length; i++)
    {
      const double v = bp2.Process(bp1.Process(ir[i]));
      e[i] += v * v;
    }
  }
  std::vector<double> edc(length);
  double acc = 0.;
  for (size_t i = length; i-- > 0;)
  {
    acc += e[i];
    edc[i] = acc;
  }
  double sx = 0., sy = 0., sxx = 0., sxy = 0.;
  int count = 0;
  for (size_t i = 0; i < length; i++)
  {
    const double db = 10. * std::log10(edc[i] / edc[0] + 1e-300);
    if (db > -5.)
      continue;
    if (db < -35.)
      break;
    const double t = static_cast<double>(i) / fs;
    sx += t; sy += db; sxx += t * t; sxy += t * db;
    count++;
  }
  const double slope = (count * sxy - sx * sy) / (count * sxx - sx * sx);
  return slope < 0. ? -60. / slope : 0.;
}

/**
 * Spectral roughness of a late-field response: standard deviation (dB) of its
 * spectrum around the 1/4-octave smoothed spectrum, 150 Hz to 2 kHz, in a
 * 16384-point Hann window. Exponentially decaying white noise gives about 5.5 dB;
 * a coloured ("boxy", metallic) tail, whose resonances stand out, gives more.
 */
double SpectralRoughnessDb(const std::vector<float>& ir, int start, double fs)
{
  constexpr int n = 16384;
  std::vector<std::complex<float>> x(n);
  for (int i = 0; i < n; i++)
  {
    const double w = 0.5 - 0.5 * std::cos(2. * 3.14159265358979 * i / n);
    const size_t at = static_cast<size_t>(start + i);
    x[i] = std::complex<float>(static_cast<float>((at < ir.size() ? ir[at] : 0.f) * w), 0.f);
  }
  Fft(x);
  std::vector<double> db(n / 2);
  for (int k = 0; k < n / 2; k++)
    db[k] = 20. * std::log10(std::abs(x[k]) + 1e-12);
  std::vector<double> dev;
  for (int k = static_cast<int>(150. / fs * n); k < static_cast<int>(2000. / fs * n); k++)
  {
    const double f = k * fs / n;
    const int a = static_cast<int>(f / 1.12 / fs * n), b = static_cast<int>(f * 1.12 / fs * n);
    double m = 0.;
    for (int j = a; j <= b; j++)
      m += std::pow(10., db[j] / 10.);
    dev.push_back(db[k] - 10. * std::log10(m / (b - a + 1)));
  }
  double mean = 0., var = 0.;
  for (double d : dev) mean += d;
  mean /= static_cast<double>(dev.size());
  for (double d : dev) var += (d - mean) * (d - mean);
  return std::sqrt(var / static_cast<double>(dev.size()));
}

/** Largest second difference |y[n] - 2 y[n-1] + y[n-2]|: a click shows up as a spike. */
double MaxSecondDifference(const std::vector<float>& y, int from)
{
  double m = 0.;
  for (size_t i = std::max(2, from); i < y.size(); i++)
    m = std::max(m, std::abs(static_cast<double>(y[i]) - 2. * y[i - 1] + y[i - 2]));
  return m;
}

} // namespace

TEST_CASE("Equalizer: band shapes and measured gains")
{
  const double fs = 48000.;
  ParametricEq eq;
  eq.Prepare(fs);
  EqSettings s;
  s.bands[0] = { true, EqType::Bell, 1000., 6., 1., 0 };
  eq.SetSettings(s);
  CHECK_MSG(std::abs(MeasureEqGainDb(eq, 1000., fs) - 6.) < 0.1, "bell +6 dB at its centre: %.2f", MeasureEqGainDb(eq, 1000., fs));
  CHECK_MSG(std::abs(MeasureEqGainDb(eq, 100., fs)) < 0.3, "bell flat a decade away: %.2f", MeasureEqGainDb(eq, 100., fs));
  CHECK_MSG(std::abs(EqBandResponseDb(s.bands[0], 1000., fs) - 6.) < 1e-6, "bell response function");

  // High-pass 48 dB/oct at 1 kHz: -3 dB at the corner, about -48 dB an octave below.
  s.bands[0] = { true, EqType::HighPass, 1000., 0., 0.71, 3 };
  eq.SetSettings(s);
  const double corner = MeasureEqGainDb(eq, 1000., fs), octave = MeasureEqGainDb(eq, 500., fs);
  CHECK_MSG(std::abs(corner + 3.) < 0.3 && std::abs(octave + 48.2) < 1., "HP 48: corner %.2f dB, octave below %.2f dB", corner, octave);

  // Bell near Nyquist keeps its width at 44.1 and 96 kHz (warping compensation):
  // the response one octave above the centre (10 -> 20 kHz) is nearly the same.
  const EqBandSettings hi { true, EqType::Bell, 10000., 12., 1.4, 0 };
  const double at44 = EqBandResponseDb(hi, 14142., 44100.), at96 = EqBandResponseDb(hi, 14142., 96000.);
  CHECK_MSG(std::abs(at44 - at96) < 1.5, "bell half an octave above 10 kHz: %.2f dB at 44.1 kHz, %.2f dB at 96 kHz", at44, at96);

  // Tilt: 0 dB at its frequency, -g/2 and +g/2 at the extremes.
  const EqBandSettings tilt { true, EqType::Tilt, 1000., 6., 0.71, 0 };
  CHECK(std::abs(EqBandResponseDb(tilt, 1000., fs)) < 0.1);
  CHECK(std::abs(EqBandResponseDb(tilt, 20., fs) + 3.) < 0.2 && std::abs(EqBandResponseDb(tilt, 20000., fs) - 3.) < 0.3);
}

TEST_CASE("Equalizer: changing every setting while audio plays makes no click")
{
  const double fs = 48000.;
  ParametricEq eq;
  eq.Prepare(fs);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(0., 1.);
  const int n = static_cast<int>(4. * fs);
  std::vector<float> l(n), r(n);
  for (int i = 0; i < n; i++)
    l[i] = r[i] = static_cast<float>(0.5 * std::sin(2. * kPi * 220. * i / fs));
  EqSettings s;
  eq.SetSettings(s);
  eq.Reset();
  constexpr int kBlock = 128;
  for (int pos = 0; pos < n; pos += kBlock)
  {
    if ((pos / kBlock) % 8 == 0)
    {
      // Random new settings for a random band: on/off, type, slope, frequency, gain, Q.
      EqBandSettings& b = s.bands[static_cast<int>(u(rng) * kEqBands) % kEqBands];
      b.on = u(rng) < 0.8;
      b.type = static_cast<EqType>(static_cast<int>(u(rng) * kNumEqTypes) % kNumEqTypes);
      b.slope = static_cast<int>(u(rng) * 4.) % 4;
      b.freqHz = 60. * std::pow(100., u(rng));
      b.gainDb = -12. + 24. * u(rng);
      b.q = 0.4 * std::pow(10., u(rng));
      eq.SetSettings(s);
      eq.SetSolo(u(rng) < 0.2 ? static_cast<int>(u(rng) * kEqBands) % kEqBands : -1);
    }
    eq.Process(l.data() + pos, r.data() + pos, std::min(kBlock, n - pos));
  }
  // A 220 Hz sine of amplitude a has a second difference of a (2 pi 220 / fs)^2,
  // about 0.0008 a. Even with +12 dB and resonances the peak stays far below the
  // jump of a click (~0.1).
  const double d2 = MaxSecondDifference(l, 0);
  std::printf("     largest second difference %.4f\n", d2);
  CHECK_MSG(d2 < 0.03, "second difference %.4f", d2);
}

TEST_CASE("Engine: switching arrays, order, decay mode and spatialization makes no click")
{
  using namespace vr::spatial;
  const double fs = 48000.;
  ReverbSettings s;
  s.room.width = 10.; s.room.length = 14.; s.room.height = 5.;
  s.room.source = { 5., 3., 1.5 };
  s.room.listener = { 5., 9., 1.5 };
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.Prepare(fs);
  const int n = static_cast<int>(6. * fs);
  std::vector<float> in(n), wl(n), wr(n), dl(n), dr(n);
  for (int i = 0; i < n; i++)
    in[i] = static_cast<float>(0.5 * std::sin(2. * kPi * 220. * i / fs));
  constexpr int kBlock = 256;
  static const char* kWhat[] = { "array", "FDN order", "decay mode", "spatialization", "output format" };
  for (int what = 0; what < 5; what++)
  {
    ReverbSettings t = s;
    engine.SetSettings(t);
    engine.Reset();
    int step = 0;
    for (int pos = 0; pos < n; pos += kBlock, step++)
    {
      if (step % 40 == 20)
      {
        const int k = step / 40;
        if (what == 0)
        {
          t.mics.type = static_cast<ArrayType>(k % kNumArrayTypes);
          const auto& d = GetArrayDefaults(t.mics.type);
          t.mics.spacingM = d.spacingCm / 100.;
          t.mics.angleDeg = d.angleDeg;
          t.mics.pattern = d.pattern;
        }
        if (what == 1) t.order = Fdn::kOrders[k % 6];
        if (what == 2) t.decayMode = static_cast<vr::acoustics::DecayMode>(k % 3);
        if (what == 3) t.spatialization = (k % 2) ? 1. : 0.;
        if (what == 4) t.mics.format = static_cast<OutputFormat>(k % kNumOutputFormats);
        engine.SetSettings(t);
      }
      const int m = std::min(kBlock, n - pos);
      engine.Process(in.data() + pos, in.data() + pos, wl.data() + pos, wr.data() + pos, dl.data() + pos, dr.data() + pos, m);
    }
    std::vector<float> outL(n);
    for (int i = 0; i < n; i++)
      outL[i] = wl[i] + dl[i];
    int at = 0;
    double d2 = 0.;
    for (int i = static_cast<int>(0.2 * fs); i < n; i++)
    {
      const double v = std::abs(static_cast<double>(outL[i]) - 2. * outL[i - 1] + outL[i - 2]);
      if (v > d2) { d2 = v; at = i; }
    }
    std::printf("     %-15s largest second difference %.4f at %.3f s (wet %.4f, dry %.4f)\n", kWhat[what], d2, at / fs,
                std::abs(static_cast<double>(wl[at]) - 2. * wl[at - 1] + wl[at - 2]), std::abs(static_cast<double>(dl[at]) - 2. * dl[at - 1] + dl[at - 2]));
    CHECK_MSG(d2 < 0.03, "%s: second difference %.4f", kWhat[what], d2);
    if (d2 >= 0.03)
      for (int i = at - 6; i < at + 4; i++)
        std::printf("       %d (chunk pos %d): wet %.5f dry %.5f\n", i, i % 64, wl[i], dl[i]);
  }
}

// ---------------------------------------------------------------------------
// Benchmark (informational): CPU use of the engine in real time.
// ---------------------------------------------------------------------------

static void RunBenchmark()
{
  std::printf("\nCPU benchmark (48 kHz, stereo, 64-sample blocks, 10 s of noise)\n");
  const double fs = 48000.;
  const int total = static_cast<int>(fs * 10);
  const int block = 64;
  std::vector<float> inL(block), inR(block), outL(block), outR(block);
  std::mt19937 rng(7);
  std::normal_distribution<float> noise;
  for (int order : Fdn::kOrders)
  {
    ReverbEngine engine;
    ReverbSettings s;
    s.order = order;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
    }
    const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("  FDN order %2d: %6.2f %% of one core (%.0f ns per sample)\n", order, 100. * seconds / 10., 1e9 * seconds / total);
  }
  // Feedback matrices, at the default order and at the largest.
  for (int order : { 16, 24, 32 })
    for (int m = 0; m < 3; m++)
    {
      ReverbEngine engine;
      ReverbSettings s;
      s.order = order;
      s.matrix = static_cast<MatrixType>(m);
      engine.SetSettings(s);
      engine.Prepare(fs);
      const auto t0 = std::chrono::high_resolution_clock::now();
      for (int pos = 0; pos < total; pos += block)
      {
        for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
        engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
      }
      const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
      const char* names[] = { "Householder", "nested", "Hadamard" };
      std::printf("  order %2d, %-11s: %6.2f %% of one core\n", order, names[m], 100. * seconds / 10.);
    }
  // Early diffuse field: its share of the default stereo case.
  for (double scattering : { 0., 0.2 })
  {
    ReverbEngine engine;
    ReverbSettings s;
    s.scattering = scattering;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
    }
    const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("  scattering %3.0f %%: %6.2f %% of one core (%d diffuse taps per channel)\n", 100. * scattering, 100. * seconds / 10.,
                engine.GetDiffuse().ActiveTaps());
  }
  // The early diffuse field alone, with the taps of the default room.
  {
    ReverbEngine engine;
    engine.SetSettings(ReverbSettings {});
    engine.Prepare(fs);
    EarlyDiffuse d;
    d.Prepare(fs);
    d.Configure(engine.GetDiffuseEnvelope());
    d.Snap();
    d.SetSpectrum(engine.GetDesign(), d.GetCentroidS(), 2.);
    std::vector<float> o0(block), o1(block);
    float* out[2] = { o0.data(), o1.data() };
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      d.Process(inL.data(), inR.data(), out, 2, block);
    }
    const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("  early diffuse field alone (2 channels, %d taps each): %.2f %% of one core\n", d.ActiveTaps(), 100. * seconds / 10.);
  }
  // Output formats at 16 lines, with the direct sound (all channels).
  static const char* kFormats[] = { "stereo", "5.1", "7.1", "binaural", "binaural + pinna" };
  for (int f = 0; f < 5; f++)
  {
    ReverbEngine engine;
    ReverbSettings s;
    s.mics.format = static_cast<vr::spatial::OutputFormat>(std::min(f, 3));
    s.mics.pinna = f == 4;
    engine.SetSettings(s);
    engine.Prepare(fs);
    std::vector<std::vector<float>> wet(vr::spatial::kNumOutputs, std::vector<float>(block)), dry = wet;
    float* w[vr::spatial::kNumOutputs];
    float* d[vr::spatial::kNumOutputs];
    for (int o = 0; o < vr::spatial::kNumOutputs; o++) { w[o] = wet[o].data(); d[o] = dry[o].data(); }
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      engine.Process(inL.data(), inR.data(), w, d, block);
    }
    const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("  %-16s %6.2f %% of one core (with the direct sound)\n", kFormats[f], 100. * seconds / 10.);
  }
  // Room shapes at 16 lines, stereo (polygons have up to 64 images per source instead of 24).
  static const char* kShapes[] = { "shoebox", "polygon (6)", "basilica", "Latin cross", "rotunda (16)" };
  for (int sh = 0; sh < 5; sh++)
  {
    ReverbEngine engine;
    ReverbSettings s;
    s.room.shape.shape = static_cast<vr::acoustics::RoomShape>(sh);
    s.room.shape.rotundaSides = 16;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
    }
    const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("  %-16s %6.2f %% of one core\n", kShapes[sh], 100. * seconds / 10.);
  }
  // Parts at 16 lines (stereo, ORTF): early reflections and direct sound, late reverb.
  for (int part = 0; part < 2; part++)
  {
    ReverbEngine engine;
    ReverbSettings s;
    engine.SetSettings(s);
    engine.SetPartsEnabled(part == 0, part == 1);
    engine.Prepare(fs);
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
    }
    const double seconds = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("  %-16s %6.2f %% of one core\n", part == 0 ? "early only" : "late only", 100. * seconds / 10.);
  }
  // Section 11 targets.
  struct Target { const char* name; int order; int format; double limit; };
  for (const Target& t : { Target { "FDN 8, stereo", 8, 0, 1. }, Target { "FDN 16, stereo", 16, 0, 2.5 }, Target { "FDN 32, 7.1", 32, 2, 8. } })
  {
    ReverbEngine engine;
    ReverbSettings s;
    s.order = t.order;
    s.mics.format = static_cast<vr::spatial::OutputFormat>(t.format);
    engine.SetSettings(s);
    engine.Prepare(fs);
    std::vector<std::vector<float>> wet(vr::spatial::kNumOutputs, std::vector<float>(block)), dry = wet;
    float* w[vr::spatial::kNumOutputs];
    float* d[vr::spatial::kNumOutputs];
    for (int o = 0; o < vr::spatial::kNumOutputs; o++) { w[o] = wet[o].data(); d[o] = dry[o].data(); }
    const auto t0 = std::chrono::high_resolution_clock::now();
    for (int pos = 0; pos < total; pos += block)
    {
      for (int i = 0; i < block; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
      engine.Process(inL.data(), inR.data(), w, d, block);
    }
    const double pct = 100. * std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count() / 10.;
    std::printf("  target %-14s %6.2f %% (target < %.1f %%): %s\n", t.name, pct, t.limit, pct < t.limit ? "met" : "NOT met");
  }
}


// CPU time of the whole process (every thread), in seconds; 0 where unknown.
static double ProcessCpuSeconds()
{
#ifdef _WIN32
  FILETIME created, exited, kernel, user;
  if (!GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user))
    return 0.;
  auto toS = [](const FILETIME& f) { return ((static_cast<unsigned long long>(f.dwHighDateTime) << 32) | f.dwLowDateTime) * 1e-7; };
  return toS(kernel) + toS(user);
#else
  return 0.;
#endif
}

// Automation scenarios of the benchmark (FDN 16): what moves while the engine plays.
enum class BenchMove { None, Width, Decay, Size, Listener, All };

struct BenchResult
{
  double audioPct = 0.; // audio thread, mean, % of one core
  double p99Pct = 0.;   // audio thread, 99th percentile of the blocks
  double totalPct = 0.; // every thread (worker included), % of one core
};

static BenchResult BenchMoving(double fs, int format, BenchMove move, bool worker)
{
  constexpr int kBlock = 256;
  const double seconds = 10.;
  ReverbEngine engine;
  if (worker)
    engine.EnableDesignWorker();
  ReverbSettings s;
  s.mics.format = static_cast<vr::spatial::OutputFormat>(format);
  engine.SetSettings(s);
  engine.Prepare(fs);
  const int total = static_cast<int>(fs * seconds);
  std::vector<float> inL(kBlock), inR(kBlock);
  std::vector<std::vector<float>> wet(vr::spatial::kNumOutputs, std::vector<float>(kBlock)), dry = wet;
  float* w[vr::spatial::kNumOutputs];
  float* d[vr::spatial::kNumOutputs];
  for (int o = 0; o < vr::spatial::kNumOutputs; o++) { w[o] = wet[o].data(); d[o] = dry[o].data(); }
  std::mt19937 rng(7);
  std::normal_distribution<float> noise;
  std::vector<double> loads;
  double audio = 0.;
  const double cpu0 = ProcessCpuSeconds();
  for (int pos = 0; pos < total; pos += kBlock)
  {
    for (int i = 0; i < kBlock; i++) { inL[i] = 0.1f * noise(rng); inR[i] = 0.1f * noise(rng); }
    const double v = std::sin(2. * kPi * 0.25 * pos / fs);
    const auto t0 = std::chrono::high_resolution_clock::now();
    ReverbSettings a = s;
    if (move == BenchMove::Width || move == BenchMove::All) a.width = 1. + 0.5 * v;
    if (move == BenchMove::Decay || move == BenchMove::All) a.decayScale = 1. + 0.5 * v;
    if (move == BenchMove::Size || move == BenchMove::All) a.room.scale = 1. + 0.5 * v;
    if (move == BenchMove::Listener) { a.room.listener.x = 10. + 4. * v; a.room.source.y = 6. + 2. * v; }
    engine.SetSettings(a);
    engine.Process(inL.data(), inR.data(), w, d, kBlock);
    const double dt = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    audio += dt;
    loads.push_back(dt * fs / kBlock);
  }
  const double cpu = ProcessCpuSeconds() - cpu0;
  std::sort(loads.begin(), loads.end());
  BenchResult r;
  r.audioPct = 100. * audio / seconds;
  r.p99Pct = 100. * loads[loads.size() * 99 / 100];
  r.totalPct = 100. * cpu / seconds;
  return r;
}

static void RunMovingBenchmark()
{
  std::printf("\nCPU while values move (FDN 16, 256-sample blocks, 10 s): audio thread mean / 99th percentile, all threads\n");
  static const char* kMoves[] = { "static", "width", "decay", "size", "listener", "size+decay+width" };
  static const char* kFormats[] = { "stereo", "5.1", "7.1", "binaural" };
  for (double fs : { 48000., 96000. })
    for (int format : { 0, 2 })
      for (int m = 0; m < 6; m++)
        for (bool worker : { false, true })
        {
          if (m == 0 && worker)
            continue;
          const BenchResult r = BenchMoving(fs, format, static_cast<BenchMove>(m), worker);
          std::printf("  %2.0f kHz %-8s %-16s %-9s %6.2f %% / %6.2f %%, all threads %6.2f %%\n", fs / 1000., kFormats[format], kMoves[m],
                      worker ? "worker" : "inline", r.audioPct, r.p99Pct, r.totalPct);
        }
}


// ---------------------------------------------------------------------------
// Diagnostic (informational): energy envelope of early + late around the mixing time.
// ---------------------------------------------------------------------------

static void PrintEnvelope()
{
  const double fs = 48000.;
  for (int room = 0; room < 2; room++)
  {
    ReverbSettings s;
    if (room == 1)
    {
      s.room.width = 8.; s.room.length = 10.; s.room.height = 3.5;
      s.room.source = { 4., 2.5, 1.5 };
      s.room.listener = { 4., 7., 1.2 };
    }
    const int n = static_cast<int>(fs * 0.4);
    std::vector<float> all[2], late[2];
    for (int part = 0; part < 2; part++)
    {
      ReverbEngine e;
      e.SetSettings(s);
      e.SetPartsEnabled(true, true);
      if (part == 1) e.SetPartsEnabled(false, true);
      e.Prepare(fs);
      std::vector<float> l, r;
      RenderImpulseResponse(e, n, l, r);
      (part == 0 ? all : late)[0] = l;
      if (part == 0)
        std::printf("\nRoom %d: mixing time %.1f ms, late input delay %.1f ms\n", room, e.GetEarlyInfo().mixingTimeS * 1000.,
                    e.GetLateDelaySamples() / fs * 1000.);
    }
    const int w = static_cast<int>(0.01 * fs);
    for (int i = 0; i + w < n; i += w)
    {
      double et = 0., el = 0.;
      for (int k = i; k < i + w; k++)
      {
        et += all[0][k] * all[0][k];
        el += late[0][k] * late[0][k];
      }
      std::printf("  %3d ms   early+late %6.1f dB   late only %6.1f dB\n", static_cast<int>(i / fs * 1000.),
                  10. * std::log10(et / w + 1e-20), 10. * std::log10(el / w + 1e-20));
    }
  }
}

int main(int argc, char** argv)
{
  // "--only=text": run only the tests whose name contains the text.
  const char* only = (argc > 1 && std::strncmp(argv[1], "--only=", 7) == 0) ? argv[1] + 7 : nullptr;
  int index = 0;
  for (const auto& test : vrtest::Registry())
  {
    ++index;
    if (only && test.name.find(only) == std::string::npos)
      continue;
    std::printf("[%2d] %s\n", index, test.name.c_str());
    const int before = vrtest::FailureCount();
    const auto t0 = std::chrono::high_resolution_clock::now();
    test.fn();
    const double s = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("     %s (%.2f s)\n", vrtest::FailureCount() == before ? "ok" : "FAILED", s);
  }
  std::printf("\n%d checks, %d failed\n", vrtest::CheckCount(), vrtest::FailureCount());

  for (int a = 1; a < argc; a++)
  {
    if (std::strcmp(argv[a], "--bench") == 0)
    {
      RunBenchmark();
      RunMovingBenchmark();
    }
    if (std::strcmp(argv[a], "--envelope") == 0)
      PrintEnvelope();
  }

  return vrtest::FailureCount() ? 1 : 0;
}

TEST_CASE("Undo history: push, undo, redo, branch and limit")
{
  vr::ParamHistory h;
  h.Reset({ 0. });
  CHECK(!h.CanUndo());
  CHECK(!h.Push({ 0. })); // no change, no entry
  CHECK(h.Push({ 1. }));
  CHECK(h.Push({ 2. }));
  const auto* s = h.Undo();
  CHECK(s && (*s)[0] == 1.);
  s = h.Undo();
  CHECK(s && (*s)[0] == 0.);
  CHECK(!h.Undo());
  s = h.Redo();
  CHECK(s && (*s)[0] == 1.);
  CHECK(h.Push({ 5. }));  // a new edit drops the redo branch
  CHECK(!h.CanRedo());
  h.ReplaceCurrent({ 6. }); // a host change is adopted without a new step
  s = h.Undo();
  CHECK(s && (*s)[0] == 1.);
  for (int i = 0; i < 200; i++)
    h.Push({ 10. + i });
  int steps = 0;
  while (h.Undo())
    steps++;
  CHECK_MSG(steps == static_cast<int>(vr::ParamHistory::kMaxUndo), "undo steps %d", steps);
}

TEST_CASE("Spectrum: a full-scale sine reads 0 dB at its bin")
{
  constexpr int n = 4096;
  std::vector<float> x(n);
  const double fs = 48000., f = 48000. * 200. / n; // exactly on bin 200
  for (int i = 0; i < n; i++)
    x[i] = static_cast<float>(std::sin(2. * vr::dsp::kPi * f * i / fs));
  std::vector<float> db;
  vr::dsp::ComputeSpectrumDb(x, db);
  CHECK_MSG(std::abs(db[200]) < 0.1, "peak %.2f dB", db[200]);
  CHECK_MSG(db[400] < -80.f, "far bin %.1f dB", db[400]);
}

TEST_CASE("Factory spaces: the rendered reverb decays as the room predicts")
{
  // Each space rendered through the whole engine (direct sound, early reflections
  // and late reverb), then measured like a real room: T30 per band of the impulse
  // response at the listener (left + right).
  using namespace vr::acoustics;
  constexpr double fs = 48000.;
  for (int i = 0; i < static_cast<int>(vr::FactorySpaces().size()); i++)
  {
    const auto& sp = vr::FactorySpaces()[i];
    ReverbSettings s;
    s.decayMode = DecayMode::Physical;
    s.room.width = sp.w; s.room.length = sp.l; s.room.height = sp.h;
    s.room.source = { sp.srcX, sp.srcY, sp.srcZ };
    s.room.sourceWidth = sp.srcWidth;
    s.room.listener = { sp.lisX, sp.lisY, sp.lisZ };
    const BandArray freqs = DefaultBandFreqs();
    for (int surf = 0; surf < 3; surf++)
      s.room.absorption[surf] = MaterialAtBands(MaterialLibrary()[sp.material[surf]], freqs);
    s.modDepthMs = 0.1;
    s.matrixModRad = 0.; // one realization (see the RT60 test); checked with averaging below
    s.lineAllpassGain = 0.;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const BandArray target = PhysicalRt60(s.room, freqs);
    const double maxRt = *std::max_element(target.begin(), target.end());
    const int length = static_cast<int>(fs * (maxRt * 1.3 + 0.3));
    std::vector<float> irL, irR;
    RenderImpulseResponse(engine, length, irL, irR);
    std::vector<float> ir(length);
    for (int n = 0; n < length; n++)
      ir[n] = irL[n] + irR[n];
    std::printf("     %-13s band:     ", sp.name);
    for (int k = 1; k <= 9; k++)
      std::printf(" %6.0f", freqs[k]);
    std::printf("\n     %-13s room:     ", "");
    for (int k = 1; k <= 9; k++)
      std::printf(" %6.2f", target[k]);
    std::printf("\n     %-13s measured: ", "");
    for (int k = 1; k <= 9; k++)
    {
      const double m = MeasureT30(ir, freqs[k], fs);
      std::printf(" %6.2f", m);
      CHECK_MSG(std::abs(m - target[k]) <= 0.15 * target[k], "%s, %g Hz: room %.2f s, measured %.2f s", sp.name, freqs[k], target[k], m);
    }
    std::printf("\n");
  }
}

// ---------------------------------------------------------------------------
// M6: surround and binaural
// ---------------------------------------------------------------------------

namespace {

using Channels = std::vector<std::vector<float>>;

/** Renders every output channel of the wet signal and of the direct sound (impulse on both inputs). */
void RenderAllChannels(ReverbEngine& engine, int length, Channels& wet, Channels& dry)
{
  wet.assign(vr::spatial::kNumOutputs, std::vector<float>(length, 0.f));
  dry.assign(vr::spatial::kNumOutputs, std::vector<float>(length, 0.f));
  std::vector<float> in(length, 0.f);
  in[0] = 1.f;
  float* w[vr::spatial::kNumOutputs];
  float* d[vr::spatial::kNumOutputs];
  for (int o = 0; o < vr::spatial::kNumOutputs; o++)
  {
    w[o] = wet[o].data();
    d[o] = dry[o].data();
  }
  engine.Process(in.data(), in.data(), w, d, length);
}

double Energy(const std::vector<float>& v)
{
  double e = 0.;
  for (float x : v) e += static_cast<double>(x) * x;
  return e;
}

/** Magnitude (dB) of a response at one frequency (direct DFT). */
double MagnitudeDbAt(const std::vector<float>& x, double f, double fs)
{
  double re = 0., im = 0.;
  for (size_t n = 0; n < x.size(); n++)
  {
    const double w = 2. * kPi * f * n / fs;
    re += x[n] * std::cos(w);
    im -= x[n] * std::sin(w);
  }
  return 20. * std::log10(std::sqrt(re * re + im * im) + 1e-12);
}

/** A binaural setting: 12 x 16 x 6 m room, listener facing the front, one mono source at `azimuth` and `elevation`. */
ReverbSettings HeadSettings(double azimuthDeg, double elevationDeg, bool pinna)
{
  ReverbSettings s;
  s.room.width = 12.; s.room.length = 16.; s.room.height = 6.;
  s.room.listener = { 6., 9., 2. };
  const double dist = 3.;
  const double az = azimuthDeg * kPi / 180., el = elevationDeg * kPi / 180.;
  s.room.source = { 6. + dist * std::cos(el) * std::sin(az), 9. - dist * std::cos(el) * std::cos(az), 2. + dist * std::sin(el) };
  s.stereoSource = false;
  s.spatialization = 1.;
  s.mics.format = vr::spatial::OutputFormat::Binaural;
  s.mics.torsoEcho = false;
  s.mics.pinna = pinna;
  s.mics.pinnaAmount = 1.;
  return s;
}

} // namespace

TEST_CASE("Surround tree: 5.1 and 7.1 geometry, routing and outputs")
{
  using namespace vr::spatial;
  const double fs = 48000.;
  for (bool seven : { false, true })
  {
    ReverbSettings s;
    s.room.width = 16.; s.room.length = 24.; s.room.height = 9.;
    s.room.source = { 8., 4., 1.6 };
    s.room.listener = { 8., 14., 2. };
    s.stereoSource = false;
    s.mics.format = seven ? OutputFormat::Surround71 : OutputFormat::Surround51;
    const MicArray a = MakeMicArray(s.mics, s.room.listener, 0.);
    CHECK(a.count == (seven ? 7 : 5));
    CHECK(FormatChannels(s.mics.format) == (seven ? 8 : 6));
    // Rear capsules behind the front line and facing backwards.
    CHECK(a.caps[3].position.y > a.caps[0].position.y + 2.9 && a.caps[3].axis.y > 0.5);
    CHECK(a.caps[2].position.y < a.caps[0].position.y - 1.4);

    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    Channels wet, dry;
    RenderAllChannels(engine, static_cast<int>(1.5 * fs), wet, dry);
    const char* names[] = { "L", "R", "C", "LFE", "Ls", "Rs", "Lss", "Rss" };
    const int nCh = seven ? 8 : 6;
    for (int o = 0; o < kNumOutputs; o++)
    {
      const bool expected = o < nCh && o != kChLfe;
      CHECK_MSG((Energy(wet[o]) > 1e-6) == expected, "%s 7.1: wet %s energy %.3g", seven ? "" : "5.1 /", names[o], Energy(wet[o]));
      CHECK_MSG(AllFinite(wet[o]) && AllFinite(dry[o]), "finite output %s", names[o]);
    }
    // Direct sound from the front: strongest in C, rear capsules (facing away) at least 15 dB down.
    const double eC = Energy(dry[kChC]), eLs = Energy(dry[kChLs]);
    CHECK_MSG(eC > Energy(dry[kChL]) * 0.5, "centre carries the front source");
    CHECK_MSG(10. * std::log10(eLs / eC) < -15., "rear pickup of the front source %.1f dB", 10. * std::log10(eLs / eC));
    // Left and right symmetric for a centred source.
    CHECK_MSG(std::abs(10. * std::log10(Energy(wet[kChL]) / Energy(wet[kChR]))) < 1.5, "L/R balance");
    std::printf("     %s: wet energy L %.3g C %.3g Ls %.3g%s\n", seven ? "7.1" : "5.1", Energy(wet[kChL]), Energy(wet[kChC]),
                Energy(wet[kChLs]), seven ? "" : "");
  }
}

TEST_CASE("FDN: seven decorrelated outputs (N = 8, 16, 32)")
{
  for (int order : { 8, 16, 32 })
  {
    Fdn fdn;
    fdn.Prepare(48000.);
    fdn.SetOrder(order);
    AttenuationDesign d = AttenuationDesigner::Design(DefaultBandFreqs(), BandArray { 2., 2., 2., 2., 2., 2., 2., 2., 2., 2., 2., 2. }, 48000., fdn.MeanDelay());
    fdn.ApplyDesign(d);
    const int n = 48000;
    std::vector<float> inL(n), inR(n);
    std::mt19937 rng(3);
    std::normal_distribution<float> noise(0.f, 0.3f);
    for (int i = 0; i < n; i++) { inL[i] = noise(rng); inR[i] = noise(rng); }
    std::vector<std::vector<float>> out(7, std::vector<float>(n, 0.f));
    float* o[7];
    for (int k = 0; k < 7; k++) o[k] = out[k].data();
    fdn.Process(inL.data(), inR.data(), o, 7, n);
    double worst = 0.;
    for (int a = 0; a < 7; a++)
      for (int b = a + 1; b < 7; b++)
      {
        double ab = 0., aa = 0., bb = 0.;
        for (int i = n / 4; i < n; i++) { ab += out[a][i] * out[b][i]; aa += out[a][i] * out[a][i]; bb += out[b][i] * out[b][i]; }
        worst = std::max(worst, std::abs(ab) / std::sqrt(aa * bb));
      }
    std::printf("     N = %d: largest correlation between outputs %.3f\n", order, worst);
    CHECK_MSG(worst < 0.15, "N = %d: outputs correlated (%.3f)", order, worst);
  }
}

TEST_CASE("Binaural: interaural delay and head shadow follow the spherical head")
{
  using namespace vr::spatial;
  const double fs = 48000.;
  const double c = vr::acoustics::SpeedOfSound(20.);
  const double a = 0.0875;
  for (double az : { 90., 45. })
  {
    ReverbEngine engine;
    engine.SetSettings(HeadSettings(az, 0., false));
    engine.Prepare(fs);
    engine.SetPartsEnabled(false, false);
    Channels wet, dry;
    RenderAllChannels(engine, 4096, wet, dry);
    const std::vector<float>& l = dry[kChL];
    const std::vector<float>& r = dry[kChR];
    // ITD: lag of the cross-correlation maximum (left behind right).
    int bestLag = 0;
    double best = -1e9;
    for (int lag = -60; lag <= 60; lag++)
    {
      double v = 0.;
      for (int i = 100; i < 3000; i++)
        v += r[i] * l[i + lag];
      if (v > best) { best = v; bestLag = lag; }
    }
    // Expected: angles from the ear axes (ears at +/-100 degrees).
    auto angle = [](double deg) { deg = std::abs(deg); return (deg > 180. ? 360. - deg : deg) * kPi / 180.; };
    const double thR = angle(az - 100.), thL = angle(az + 100.);
    const double itd = (EarPathOffset(thL, a) - EarPathOffset(thR, a)) / c * fs;
    // ILD at 10 kHz: the ratio of the two alpha values (close to the asymptote).
    const double ild = MagnitudeDbAt(r, 10000., fs) - MagnitudeDbAt(l, 10000., fs);
    const double ildLow = MagnitudeDbAt(r, 150., fs) - MagnitudeDbAt(l, 150., fs);
    // |H| of the Brown and Duda filter at 10 kHz: |1 + j alpha x| / |1 + j x|, x = w / (2 c / a).
    const double x = 2. * kPi * 10000. / (2. * c / a);
    auto shadowDb = [&](double th) { const double al = HeadShadowAlpha(th); return 10. * std::log10((1. + al * al * x * x) / (1. + x * x)); };
    const double ildExpected = shadowDb(thR) - shadowDb(thL);
    std::printf("     azimuth %3.0f: ITD %d samples (expected %.1f), ILD 10 kHz %.1f dB (model %.1f dB), 150 Hz %.1f dB\n",
                az, bestLag, itd, ild, ildExpected, ildLow);
    CHECK_MSG(std::abs(bestLag - itd) <= 2., "azimuth %g: ITD %d samples, expected %.1f", az, bestLag, itd);
    CHECK_MSG(std::abs(ild - ildExpected) < 3., "azimuth %g: ILD %.1f dB, expected about %.1f", az, ild, ildExpected);
    CHECK_MSG(std::abs(ildLow) < 1.5, "azimuth %g: low-frequency ILD %.1f dB", az, ildLow);
  }
}

TEST_CASE("Binaural: pinna echoes add elevation-dependent notches")
{
  using namespace vr::spatial;
  const double fs = 48000.;
  auto spectrum = [&](double elevation, bool pinna) {
    ReverbEngine engine;
    engine.SetSettings(HeadSettings(0., elevation, pinna));
    engine.Prepare(fs);
    engine.SetPartsEnabled(false, false);
    Channels wet, dry;
    RenderAllChannels(engine, 2048, wet, dry);
    std::vector<double> db;
    for (double f = 4000.; f <= 16000.; f += 250.)
      db.push_back(MagnitudeDbAt(dry[kChL], f, fs));
    return db;
  };
  auto largestDifference = [](const std::vector<double>& x, const std::vector<double>& y) {
    // Differences relative to the mean (the overall level changes with the distance)
    double mx = 0., my = 0.;
    for (size_t i = 0; i < x.size(); i++) { mx += x[i]; my += y[i]; }
    mx /= x.size(); my /= y.size();
    double worst = 0.;
    for (size_t i = 0; i < x.size(); i++)
      worst = std::max(worst, std::abs((x[i] - mx) - (y[i] - my)));
    return worst;
  };
  const double without = largestDifference(spectrum(0., false), spectrum(40., false));
  const double with = largestDifference(spectrum(0., true), spectrum(40., true));
  std::printf("     spectrum change 4-16 kHz between 0 and 40 degrees elevation: %.1f dB without pinna, %.1f dB with\n", without, with);
  CHECK_MSG(without < 1.5, "without pinna: %.1f dB", without);
  CHECK_MSG(with > 6., "with pinna: %.1f dB", with);
}

TEST_CASE("Surround: ITU-R BS.775 fold-down and LFE low-pass")
{
  using namespace vr::spatial;
  float f[8] = { 1.f, 0.f, 1.f, 1.f, 1.f, 0.f, 0.f, 0.f }; // L, C, LFE, Ls
  FoldDown(f, 6, 2);
  CHECK_MSG(std::abs(f[kChL] - (1.f + 2.f * 0.70710678f)) < 1e-6f && std::abs(f[kChR] - 0.70710678f) < 1e-6f, "5.1 -> 2.0: %.4f %.4f", f[0], f[1]);
  float g[8] = { 0.f, 0.f, 0.f, 0.f, 1.f, 0.f, 1.f, 0.f }; // Lrs, Lss
  FoldDown(g, 8, 6);
  CHECK_MSG(std::abs(g[kChLs] - 2.f * 0.70710678f) < 1e-6f && g[kChRs] == 0.f, "7.1 -> 5.1: %.4f", g[kChLs]);
  float h[8] = { 0.f, 0.f, 0.f, 0.f, 1.f, 0.f, 1.f, 0.f };
  FoldDown(h, 8, 2);
  CHECK_MSG(std::abs(h[kChL] - 1.f) < 1e-6f, "7.1 -> 2.0: %.4f", h[kChL]);

  const double fs = 48000.;
  auto gainDb = [&](double freq) {
    LfeFilter lfe;
    lfe.SetCutoff(120., fs);
    double peak = 0.;
    for (int i = 0; i < 96000; i++)
    {
      const float y = lfe.Process(static_cast<float>(std::sin(2. * kPi * freq * i / fs)));
      if (i > 48000) peak = std::max(peak, static_cast<double>(std::abs(y)));
    }
    return 20. * std::log10(peak);
  };
  const double g30 = gainDb(30.), g120 = gainDb(120.), g480 = gainDb(480.);
  std::printf("     LFE low-pass: %.1f dB at 30 Hz, %.1f dB at 120 Hz, %.1f dB at 480 Hz\n", g30, g120, g480);
  CHECK(std::abs(g30) < 0.5);
  CHECK(std::abs(g120 + 6.) < 0.5); // Linkwitz-Riley: -6 dB at the cut-off
  CHECK(g480 < -40.);
}

// ---------------------------------------------------------------------------
// M7: impulse response analysis (Visualize tab)
// ---------------------------------------------------------------------------

TEST_CASE("Analysis: Schroeder T20/T30 of a synthetic exponential decay")
{
  // White noise with a known decay per band: the measured T30 must match.
  constexpr double fs = 48000.;
  const double rt = 1.5;
  const int length = static_cast<int>(fs * 4.);
  std::vector<float> ir(length);
  std::mt19937 rng(7);
  std::normal_distribution<float> noise(0.f, 1.f);
  for (int i = 0; i < length; i++)
    ir[i] = noise(rng) * static_cast<float>(std::pow(10., -3. * i / (rt * fs)));
  const BandArray freqs = DefaultBandFreqs();
  const auto a = AnalyzeImpulse(ir, fs, freqs, BandArray {});
  // Low bands hold few independent noise samples: their decay is less regular.
  for (int k = 3; k < kNumDecayBands - 1; k++)
  {
    CHECK_MSG(std::abs(a.t30[k] - rt) < 0.1 * rt, "%g Hz: T30 %.2f s", freqs[k], a.t30[k]);
    CHECK_MSG(std::abs(a.t20[k] - rt) < 0.12 * rt, "%g Hz: T20 %.2f s", freqs[k], a.t20[k]);
  }
  CHECK(a.slices == 48);
  CHECK(a.At(0, 60) > a.At(47, 60) + 40.f); // the surface decays
  CHECK(std::abs(a.edcDb[5][0]) < 0.01f);
}

TEST_CASE("Analysis: the offline render matches the engine's decay targets")
{
  constexpr double fs = 48000.;
  ReverbSettings s;
  s.decayMode = vr::acoustics::DecayMode::Manual;
  s.rt60 = { 2.6, 2.4, 2.2, 2.0, 1.9, 1.8, 1.7, 1.6, 1.4, 1.2, 1.0, 0.8 };
  s.modDepthMs = 0.1;
  BandArray target {};
  const auto t0 = std::chrono::steady_clock::now();
  const std::vector<float> ir = RenderImpulse(s, fs, ImpulseLengthS(s.rt60, 0.), nullptr, &target);
  const double renderS = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const auto a = AnalyzeImpulse(ir, fs, s.bandFreqs, target);
  const double totalS = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("     %.1f s of response rendered in %.2f s, analysed in %.2f s\n", ir.size() / fs, renderS, totalS - renderS);
  for (int k = 1; k < 10; k++)
    CHECK_MSG(std::abs(a.t30[k] - target[k]) < 0.15 * target[k], "%g Hz: target %.2f s, T30 %.2f s", s.bandFreqs[k], target[k], a.t30[k]);
  // Cancelling stops the render.
  int polls = 0;
  const auto cancelled = RenderImpulse(s, fs, 5., [&polls]() { return ++polls > 3; });
  CHECK(cancelled.empty());
}

// ---------------------------------------------------------------------------
// M7: room shapes
// ---------------------------------------------------------------------------

TEST_CASE("Shapes: a rectangular polygon gives the shoebox images")
{
  using namespace vr::acoustics;
  RoomSettings room;
  room.width = 12.; room.length = 18.; room.height = 6.;
  room.source = { 4., 5., 1.5 };
  room.listener = { 7., 12., 1.2 };
  const RoomGeometry box = MakeGeometry(room);
  room.shape.shape = RoomShape::Polygon;
  room.shape.polygonCount = 4;
  const double rect[8] = { 0., 0., 1., 0., 1., 1., 0., 1. };
  for (int i = 0; i < 8; i++)
    room.shape.polygon[i] = rect[i];
  const RoomGeometry poly = MakeGeometry(room);
  CHECK(std::abs(poly.Volume() - box.Volume()) < 1e-6 && std::abs(poly.TotalArea() - box.TotalArea()) < 1e-6);
  const ImageList a = ComputeImages(box, box.sourceCentre, box.listener);
  const ImageList b = ComputeImages(poly, poly.sourceCentre, poly.listener);
  CHECK_MSG(a.count == 24 && b.count == 24, "shoebox %d images, polygon %d", a.count, b.count);
  int matched = 0;
  for (int i = 0; i < a.count; i++)
    for (int j = 0; j < b.count; j++)
      if ((a.images[i].position - b.images[j].position).Length() < 1e-6 && a.images[i].reflectionClass == b.images[j].reflectionClass)
      {
        matched++;
        break;
      }
  CHECK_MSG(matched == 24, "%d of 24 images match", matched);
}

TEST_CASE("Shapes: walls hide reflections in a non-convex room")
{
  using namespace vr::acoustics;
  // An L-shaped room: the source in one arm, the listener in the other.
  RoomSettings room;
  room.width = 10.; room.length = 10.; room.height = 4.;
  room.shape.shape = RoomShape::Polygon;
  room.shape.polygonCount = 6;
  const double ell[12] = { 0., 0., 1., 0., 1., 0.4, 0.4, 0.4, 0.4, 1., 0., 1. };
  for (int i = 0; i < 12; i++)
    room.shape.polygon[i] = ell[i];
  room.sourceWidth = 0.;
  room.source = { 8., 2., 2. };
  room.listener = { 2., 6., 2. };
  const RoomGeometry g = MakeGeometry(room);
  CHECK(!g.plan.convex);
  const ImageList list = ComputeImages(g, g.sourceCentre, g.listener);
  auto has = [&](double x, double y) {
    for (int i = 0; i < list.count; i++)
      if (list.images[i].order == 1 && std::abs(list.images[i].position.x - x) < 1e-6 && std::abs(list.images[i].position.y - y) < 1e-6)
        return true;
    return false;
  };
  CHECK(has(8., -2.));  // the front wall is in sight of both
  CHECK(!has(12., 2.)); // the far side wall of the source's arm is hidden by the inner corner
  // Positions outside the plan are moved inside it.
  room.listener = { 8., 8., 1.2 };
  const RoomGeometry g2 = MakeGeometry(room);
  CHECK(g2.plan.Contains({ g2.listener.x, g2.listener.y }));
}

TEST_CASE("Shapes: templates, vault volume and the rendered decay")
{
  using namespace vr::acoustics;
  constexpr double fs = 48000.;
  for (int sh = 2; sh <= 4; sh++)
  {
    ReverbSettings s;
    s.room.width = 24.; s.room.length = 40.; s.room.height = 12.;
    s.room.shape.shape = static_cast<RoomShape>(sh);
    s.room.shape.naveWidth = 10.;
    s.room.shape.vaultRise = 6.;
    s.room.source = { 12., 8., 1.6 };
    s.room.listener = { 12., 26., 1.2 };
    const RoomGeometry g = MakeGeometry(s.room);
    const double area = g.plan.Area();
    const double expected = area * 12. + area * 6. * (sh == 4 ? 2. / 3. : 3.14159265358979 / 4.);
    CHECK_MSG(std::abs(g.Volume() - expected) < 1e-6 * expected, "shape %d: V %.1f, expected %.1f", sh, g.Volume(), expected);
    CHECK(g.h > 12. && g.h < 18.); // equivalent height between the springing and the crown
    CHECK(g.plan.Contains({ g.sourceCentre.x, g.sourceCentre.y }) && g.plan.Contains({ g.listener.x, g.listener.y }));

    s.modDepthMs = 0.1;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const BandArray target = PhysicalRt60(s.room, s.bandFreqs);
    std::vector<float> irL, irR;
    RenderImpulseResponse(engine, static_cast<int>(fs * (1.3 * *std::max_element(target.begin(), target.end()) + 0.3)), irL, irR);
    std::vector<float> ir(irL.size());
    for (size_t n = 0; n < ir.size(); n++)
      ir[n] = irL[n] + irR[n];
    CHECK(AllFinite(ir));
    int images = engine.GetEarly().GetArray().count > 0 ? ComputeImages(g, g.sourceL, g.listener).count : 0;
    std::printf("     shape %d: %d walls, %d images, V %.0f m3, RT60 at 1 kHz %.2f s, measured T30", sh, g.plan.n, images, g.Volume(), target[6]);
    for (int k = 3; k <= 8; k++)
    {
      const double m = MeasureT30(ir, s.bandFreqs[k], fs);
      std::printf(" %.2f", m);
      CHECK_MSG(std::abs(m - target[k]) <= 0.15 * target[k], "shape %d, %g Hz: room %.2f s, measured %.2f s", sh, s.bandFreqs[k], target[k], m);
    }
    std::printf("\n");
  }
}

TEST_CASE("Shapes: changing the shape is click-free")
{
  // Shoebox -> rotunda -> cross while a sine plays. The largest second difference
  // measures clicks independently of the reverb level, which differs between the
  // rooms (the same metric and limit as the other click tests).
  constexpr double fs = 48000.;
  ReverbSettings s;
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.Prepare(fs);
  const int block = 64;
  std::vector<float> inL(block), inR(block), outL(block), outR(block), all;
  double phase = 0.;
  for (int b = 0; b < 600; b++)
  {
    if (b == 200) { s.room.shape.shape = vr::acoustics::RoomShape::Rotunda; engine.SetSettings(s); }
    if (b == 400) { s.room.shape.shape = vr::acoustics::RoomShape::LatinCross; engine.SetSettings(s); }
    for (int i = 0; i < block; i++)
    {
      inL[i] = inR[i] = static_cast<float>(0.5 * std::sin(phase));
      phase += 2. * 3.14159265358979 * 220. / fs;
    }
    engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
    all.insert(all.end(), outL.begin(), outL.end());
  }
  const double d2 = MaxSecondDifference(all, 21 * block);
  std::printf("     largest second difference %.4f\n", d2);
  CHECK_MSG(d2 < 0.03, "second difference %.4f", d2);
}

TEST_CASE("Dry and Wet: two independent levels; Mix states of version 3 keep their gains")
{
  CHECK(vr::LevelGain(vr::kLevelOffDb) == 0.);
  CHECK(std::abs(vr::LevelGain(0.) - 1.) < 1e-12);
  CHECK(std::abs(vr::LevelGain(-6.) - std::pow(10., -0.3)) < 1e-12);
  CHECK(vr::LevelGain(-69.9) > 0.);
  // Version 3 Mix values become the same constant-power gains (cos, sin of mix * 90 degrees).
  for (double m = 0.; m <= 100.; m += 5.)
  {
    double dryDb = 0., wetDb = 0.;
    vr::DryWetDbFromMix(m, dryDb, wetDb);
    const double a = m / 100. * 1.5707963267948966;
    const double d = m >= 100. ? 0. : std::cos(a), w = m <= 0. ? 0. : std::sin(a);
    // Gains under -70 dB (only at the very ends) are off.
    const double dg = vr::LevelGain(dryDb), wg = vr::LevelGain(wetDb);
    CHECK_MSG(std::abs(dg - d) < 1e-9 || (d < 3.2e-4 && dg == 0.), "dry %.6f vs %.6f at %.0f %%", dg, d, m);
    CHECK_MSG(std::abs(wg - w) < 1e-9 || (w < 3.2e-4 && wg == 0.), "wet %.6f vs %.6f at %.0f %%", wg, w, m);
    CHECK(dryDb >= vr::kLevelOffDb && dryDb <= 6. && wetDb >= vr::kLevelOffDb && wetDb <= 6.);
  }
  double dryDb = 0., wetDb = 0.;
  vr::DryWetDbFromMix(0., dryDb, wetDb);
  CHECK(dryDb == 0. && wetDb == vr::kLevelOffDb);
  vr::DryWetDbFromMix(100., dryDb, wetDb);
  CHECK(dryDb == vr::kLevelOffDb && std::abs(wetDb) < 1e-9);
}

TEST_CASE("Shapes: changing only the shape settings reaches the engine")
{
  // Every shape setting alone must be applied: shape, template dimensions, vault
  // and polygon corners (each one compared in ReverbEngine's Same()).
  constexpr double fs = 48000.;
  ReverbSettings s;
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.Prepare(fs);
  std::vector<float> in(64, 0.f), outL(64), outR(64);
  auto settle = [&]() {
    for (int b = 0; b < 20; b++)
      engine.Process(in.data(), in.data(), outL.data(), outR.data(), 64);
  };
  auto state = [&]() { return std::make_pair(engine.GetEarlyInfo().mixingTimeS, engine.GetTargetRt60()[5]); };
  auto changed = [&](const char* what, auto edit) {
    const auto before = state();
    edit(s);
    engine.SetSettings(s);
    settle();
    const auto after = state();
    CHECK_MSG(after != before, "%s: mixing time %.4f -> %.4f s, RT60 %.3f -> %.3f s", what, before.first, after.first,
              before.second, after.second);
  };
  using vr::acoustics::RoomShape;
  settle();
  changed("shape", [](ReverbSettings& r) { r.room.shape.shape = RoomShape::LatinCross; });
  changed("nave width", [](ReverbSettings& r) { r.room.shape.naveWidth = 8.; });
  changed("transept", [](ReverbSettings& r) { r.room.shape.transeptWidth = 6.; });
  changed("vault rise", [](ReverbSettings& r) { r.room.shape.vaultRise = 8.; });
  changed("rotunda sides", [](ReverbSettings& r) { r.room.shape.shape = RoomShape::Rotunda; r.room.shape.rotundaSides = 6; });
  changed("rotunda sides only", [](ReverbSettings& r) { r.room.shape.rotundaSides = 16; });
  changed("polygon", [](ReverbSettings& r) { r.room.shape.shape = RoomShape::Polygon; });
  changed("polygon corner", [](ReverbSettings& r) { r.room.shape.polygon[7] = 0.6; });
  changed("polygon count", [](ReverbSettings& r) { r.room.shape.polygonCount = 4; });
}

TEST_CASE("Time-varying matrix: same decay, less coloured tail")
{
  using namespace vr::acoustics;
  constexpr double fs = 48000.;
  auto space = [](int index) {
    const auto& sp = vr::FactorySpaces()[index];
    ReverbSettings s;
    s.decayMode = DecayMode::Physical;
    s.room.width = sp.w; s.room.length = sp.l; s.room.height = sp.h;
    s.room.source = { sp.srcX, sp.srcY, sp.srcZ };
    s.room.sourceWidth = sp.srcWidth;
    s.room.listener = { sp.lisX, sp.lisY, sp.lisZ };
    const BandArray freqs = DefaultBandFreqs();
    for (int surf = 0; surf < 3; surf++)
      s.room.absorption[surf] = MaterialAtBands(MaterialLibrary()[sp.material[surf]], freqs);
    s.modDepthMs = 0.1;
    return s;
  };

  // 1. Decay: the T30 of the late reverb, averaged over 4 impulses (8 responses),
  //    stays within 10 % of the target in every band (Stage, 16 lines).
  {
    ReverbSettings s = space(2);
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.SetPartsEnabled(false, true);
    engine.Prepare(fs);
    const BandArray target = engine.GetTargetRt60();
    const double maxRt = *std::max_element(target.begin(), target.end());
    const int length = static_cast<int>(fs * maxRt * 1.3);
    std::vector<std::vector<float>> irs;
    for (int rep = 0; rep < 4; rep++)
    {
      std::vector<float> irL, irR;
      RenderImpulseResponse(engine, length, irL, irR); // each impulse meets other rotation phases
      irs.push_back(irL);
      irs.push_back(irR);
    }
    std::printf("     Stage T30 (target):");
    for (int k = 0; k < kNumDecayBands; k++)
    {
      const double fc = engine.GetDesign().freqs[k];
      const double m = MeasureT30Averaged(irs, fc, fs);
      std::printf(" %.2f (%.2f)", m, target[k]);
      CHECK_MSG(std::abs(m - target[k]) <= 0.10 * target[k], "band %d (%g Hz): target %.2f s, measured %.2f s", k, fc, target[k], m);
    }
    std::printf("\n");
  }

  // 2. Colour: in the small Room, the tail is much smoother with the rotations.
  {
    double roughness[2] = {};
    for (int on = 0; on < 2; on++)
    {
      ReverbSettings s = space(0);
      s.matrixModRad = on ? ReverbSettings().matrixModRad : 0.;
      ReverbEngine engine;
      engine.SetSettings(s);
      engine.SetPartsEnabled(false, true);
      engine.Prepare(fs);
      std::vector<float> irL, irR;
      RenderImpulseResponse(engine, static_cast<int>(0.6 * fs), irL, irR);
      roughness[on] = SpectralRoughnessDb(irL, static_cast<int>(0.1 * fs), fs);
    }
    std::printf("     Room tail roughness: fixed matrix %.1f dB, time-varying %.1f dB (white noise about 5.5 dB)\n",
                roughness[0], roughness[1]);
    CHECK_MSG(roughness[1] < roughness[0] - 2., "fixed %.1f dB, time-varying %.1f dB", roughness[0], roughness[1]);
    CHECK_MSG(roughness[1] < 8., "time-varying %.1f dB", roughness[1]);
  }

  // 3. Changing the depth and the rate while a sine plays makes no click.
  {
    ReverbSettings s;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const int block = 64;
    std::vector<float> inL(block), inR(block), outL(block), outR(block), all;
    double phase = 0.;
    for (int b = 0; b < 900; b++)
    {
      if (b == 300) { s.matrixModRad = Fdn::kMaxMatrixModRad; s.matrixModRateHz = 4.; engine.SetSettings(s); }
      if (b == 600) { s.matrixModRad = 0.; engine.SetSettings(s); }
      for (int i = 0; i < block; i++)
      {
        inL[i] = inR[i] = static_cast<float>(0.5 * std::sin(phase));
        phase += 2. * 3.14159265358979 * 220. / fs;
      }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
      all.insert(all.end(), outL.begin(), outL.end());
    }
    const double d2 = MaxSecondDifference(all, 21 * block);
    std::printf("     depth and rate changes: largest second difference %.4f\n", d2);
    CHECK_MSG(d2 < 0.03, "second difference %.4f", d2);
  }
}

/** Normalized echo density (Abel & Huang 2006) of y in a 20 ms Hann window centred on sample c:
 *  share of samples above the window's standard deviation, over that of Gaussian noise (0.3173).
 *  About 1 for a dense, noise-like tail, near 0 for sparse echoes. */
double EchoDensity(const std::vector<float>& y, int c, double fs)
{
  const int w = static_cast<int>(0.02 * fs);
  double weightSum = 0., power = 0.;
  for (int i = 0; i < w; i++)
  {
    const double h = 0.5 - 0.5 * std::cos(2. * 3.14159265358979 * i / w);
    const double v = y[c - w / 2 + i];
    weightSum += h;
    power += h * v * v;
  }
  const double sd = std::sqrt(power / weightSum);
  double above = 0.;
  for (int i = 0; i < w; i++)
  {
    const double h = 0.5 - 0.5 * std::cos(2. * 3.14159265358979 * i / w);
    if (std::abs(y[c - w / 2 + i]) > sd)
      above += h;
  }
  return above / weightSum / 0.3173;
}

TEST_CASE("Hadamard matrix: orthogonal, equal entries, distinct from the output patterns")
{
  for (int order : Fdn::kOrders)
  {
    Fdn fdn;
    fdn.Prepare(48000.);
    fdn.SetOrder(order);
    // Column c of the matrix is its answer to a unit vector.
    std::vector<std::vector<float>> col(order, std::vector<float>(Fdn::kMaxOrder, 0.f));
    double worstEntry = 0., worstDot = 0.;
    for (int c = 0; c < order; c++)
    {
      col[c][c] = 1.f;
      fdn.ApplyMatrix(MatrixType::Hadamard, col[c].data());
      for (int r = 0; r < order; r++)
        worstEntry = std::max(worstEntry, std::abs(std::abs(col[c][r]) * std::sqrt(double(order)) - 1.));
      for (int p = 0; p <= c; p++)
      {
        double dot = 0.;
        for (int r = 0; r < order; r++) dot += double(col[c][r]) * col[p][r];
        worstDot = std::max(worstDot, std::abs(dot - (p == c ? 1. : 0.)));
      }
    }
    CHECK_MSG(worstEntry < 1e-5, "order %d: entry off by %g", order, worstEntry);
    CHECK_MSG(worstDot < 1e-5, "order %d: not orthogonal (%g)", order, worstDot);

    // No output reads the lines with the signs of a row of the matrix: an output is
    // never the signal fed back into one line (see Fdn.h and docs/PATENTS.md).
    double worstRow = 0.;
    for (int out = 0; out < Fdn::kMaxOutputs; out++)
    {
      float g[Fdn::kMaxOrder] = {};
      fdn.OutputGains(out, g);
      for (int r = 0; r < order; r++)
      {
        double dot = 0., power = 0.;
        for (int i = 0; i < order; i++) { dot += double(g[i]) * col[i][r]; power += double(g[i]) * g[i]; }
        worstRow = std::max(worstRow, std::abs(dot) / std::sqrt(power));
      }
    }
    std::printf("     order %2d: largest correlation of an output with a matrix row %.2f\n", order, worstRow);
    CHECK_MSG(worstRow < 0.95, "order %d: an output equals a matrix row (%.2f)", order, worstRow);
  }
  // States older than version 5 stored the Matrix choice among two.
  CHECK(vr::MatrixNormalizedFromV4(0.) == 0.);
  CHECK(vr::MatrixNormalizedFromV4(1.) == 0.5);
}

TEST_CASE("Feedback matrices: echo density, decay time, no click on a change")
{
  constexpr double fs = 48000.;
  const char* names[] = { "Householder", "nested", "Hadamard" };

  // 1. Echo density of the late reverb alone, every other smoothing off (fixed matrix, plain
  // lines, no output diffusion), so that the matrix is what is measured.
  double density[3][6] = {};
  for (int o = 0; o < 6; o++)
    for (int m = 0; m < 3; m++)
    {
      ReverbSettings s;
      s.order = Fdn::kOrders[o];
      s.matrix = static_cast<MatrixType>(m);
      s.matrixModRad = 0.;
      s.lineAllpassGain = 0.;
      s.diffusion = 0.;
      ReverbEngine engine;
      engine.SetSettings(s);
      engine.SetPartsEnabled(false, true);
      engine.Prepare(fs);
      std::vector<float> irL, irR;
      RenderImpulseResponse(engine, static_cast<int>(0.4 * fs), irL, irR);
      // Mean over 50 to 150 ms.
      for (int k = 0; k <= 10; k++)
        density[m][o] += EchoDensity(irL, static_cast<int>((0.05 + 0.01 * k) * fs), fs) / 11.;
    }
  for (int m = 0; m < 3; m++)
  {
    std::printf("     echo density 50-150 ms, %-11s:", names[m]);
    for (int o = 0; o < 6; o++) std::printf("  N%d %.2f", Fdn::kOrders[o], density[m][o]);
    std::printf("\n");
  }
  for (int o = 1; o < 6; o++) // at order 4 the Householder matrix is itself a Hadamard matrix
    CHECK_MSG(density[2][o] > density[0][o], "N %d: Hadamard %.2f, Householder %.2f", Fdn::kOrders[o], density[2][o], density[0][o]);

  // 2. The decay time does not depend on the matrix.
  for (int order : { 12, 16 })
  {
    ReverbSettings s;
    s.order = order;
    s.matrix = MatrixType::Hadamard;
    s.decayMode = vr::acoustics::DecayMode::Manual;
    s.rt60 = Rt60Presets()[0].rt60;
    s.room.width = 16.; s.room.length = 20.; s.room.height = 7.;
    s.modDepthMs = 0.1;
    s.matrixModRad = 0.;
    s.lineAllpassGain = 0.;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.SetPartsEnabled(false, true);
    engine.Prepare(fs);
    std::vector<float> irL, irR;
    RenderImpulseResponse(engine, static_cast<int>(3. * fs), irL, irR);
    for (int k = 0; k < kNumDecayBands; k++)
    {
      const double fc = engine.GetDesign().freqs[k];
      const double t30 = MeasureT30Averaged({ irL, irR }, fc, fs);
      CHECK_MSG(std::abs(t30 - s.rt60[k]) <= 0.1 * s.rt60[k], "N %d, %g Hz: target %.2f s, measured %.2f s", order, fc, s.rt60[k], t30);
    }
  }

  // 3. Changing the matrix while a sine plays makes no click, even when a new choice
  // comes during a cross-fade.
  {
    ReverbSettings s;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const int block = 64;
    std::vector<float> inL(block), inR(block), outL(block), outR(block), all;
    double phase = 0.;
    for (int b = 0; b < 900; b++)
    {
      if (b == 300) { s.matrix = MatrixType::Hadamard; engine.SetSettings(s); }
      if (b == 310) { s.matrix = MatrixType::Householder; engine.SetSettings(s); }
      if (b == 600) { s.matrix = MatrixType::Hadamard; engine.SetSettings(s); }
      for (int i = 0; i < block; i++)
      {
        inL[i] = inR[i] = static_cast<float>(0.5 * std::sin(phase));
        phase += 2. * 3.14159265358979 * 220. / fs;
      }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
      all.insert(all.end(), outL.begin(), outL.end());
    }
    const double d2 = MaxSecondDifference(all, 21 * block);
    std::printf("     matrix changes: largest second difference %.4f\n", d2);
    CHECK_MSG(d2 < 0.03, "second difference %.4f", d2);
  }
}

TEST_CASE("Line all-passes: denser start of the tail, no click on a gain change")
{
  using namespace vr::acoustics;
  constexpr double fs = 48000.;
  const auto& sp = vr::FactorySpaces()[0]; // Room: short lines, the sparsest start
  ReverbSettings room;
  room.decayMode = DecayMode::Physical;
  room.room.width = sp.w; room.room.length = sp.l; room.room.height = sp.h;
  room.room.source = { sp.srcX, sp.srcY, sp.srcZ };
  room.room.listener = { sp.lisX, sp.lisY, sp.lisZ };
  const BandArray freqs = DefaultBandFreqs();
  for (int surf = 0; surf < 3; surf++)
    room.room.absorption[surf] = MaterialAtBands(MaterialLibrary()[sp.material[surf]], freqs);

  // 1. Echo density 10 ms into the late reverb, averaged over 3 impulses.
  double density[2] = {};
  for (int on = 0; on < 2; on++)
  {
    ReverbSettings s = room;
    s.lineAllpassGain = on ? Fdn::kMaxLineAllpassGain : 0.;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.SetPartsEnabled(false, true);
    engine.Prepare(fs);
    for (int rep = 0; rep < 3; rep++)
    {
      std::vector<float> irL, irR;
      RenderImpulseResponse(engine, static_cast<int>(0.1 * fs), irL, irR);
      density[on] += EchoDensity(irL, static_cast<int>(0.01 * fs), fs) / 3.;
    }
  }
  std::printf("     Room echo density at 10 ms: plain lines %.2f, all-passes %.2f (noise = 1)\n", density[0], density[1]);
  CHECK_MSG(density[1] > density[0] + 0.05, "plain %.2f, all-passes %.2f", density[0], density[1]);

  // 2. Changing the gain while a sine plays makes no click.
  {
    ReverbSettings s;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const int block = 64;
    std::vector<float> inL(block), inR(block), outL(block), outR(block), all;
    double phase = 0.;
    for (int b = 0; b < 900; b++)
    {
      if (b == 300) { s.lineAllpassGain = Fdn::kMaxLineAllpassGain; engine.SetSettings(s); }
      if (b == 600) { s.lineAllpassGain = 0.; engine.SetSettings(s); }
      for (int i = 0; i < block; i++)
      {
        inL[i] = inR[i] = static_cast<float>(0.5 * std::sin(phase));
        phase += 2. * 3.14159265358979 * 220. / fs;
      }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
      all.insert(all.end(), outL.begin(), outL.end());
    }
    const double d2 = MaxSecondDifference(all, 21 * block);
    std::printf("     all-pass gain changes: largest second difference %.4f\n", d2);
    CHECK_MSG(d2 < 0.03, "second difference %.4f", d2);
  }
}

TEST_CASE("Source orientation: mirrored headings and the stereo pair")
{
  using namespace vr::acoustics;
  RoomSettings room;
  room.width = 12.; room.length = 18.; room.height = 6.;
  room.source = { 4., 5., 1.5 };
  room.listener = { 7., 12., 1.2 };
  room.sourceYawDeg = 35.;
  room.sourceDirectivity = 1.;
  room.sourceWidth = 2.;

  // The stereo pair turns with the source: at 90 degrees the source faces -x and
  // its left source is towards the front of the room (-y).
  {
    RoomSettings r = room;
    r.sourceYawDeg = 90.;
    const RoomGeometry g = MakeGeometry(r);
    CHECK_MSG(std::abs(g.sourceFacing.x + 1.) < 1e-9 && std::abs(g.sourceFacing.y) < 1e-9, "facing %g %g", g.sourceFacing.x, g.sourceFacing.y);
    CHECK_MSG(std::abs(g.sourceL.y - (r.source.y - 1.)) < 1e-9 && std::abs(g.sourceL.x - r.source.x) < 1e-9, "left source %g %g", g.sourceL.x, g.sourceL.y);
    CHECK(std::abs(g.sourceR.y - (r.source.y + 1.)) < 1e-9);
    r.sourceYawDeg = 0.;
    const RoomGeometry g0 = MakeGeometry(r);
    CHECK(std::abs(g0.sourceL.x - (r.source.x - 1.)) < 1e-9 && std::abs(g0.sourceL.y - r.source.y) < 1e-9);
  }

  // For every first-order image, the pattern gain seen from the image towards the
  // listener equals the gain of the real source along the first leg of the path.
  auto checkFirstOrder = [](const RoomGeometry& g, const char* name) {
    const ImageList list = ComputeImages(g, g.sourceCentre, g.listener, g.sourceFacing);
    int checked = 0;
    double worst = 0.;
    for (int i = 0; i < list.count; i++)
    {
      const ImageSource& img = list.images[i];
      CHECK_MSG(std::abs(img.facing.Length() - 1.) < 1e-9, "%s: image heading not unit", name);
      if (img.order != 1)
        continue;
      // The mirror plane is the perpendicular bisector of the source and its image.
      const Vec3 n = (img.position - g.sourceCentre) * (1. / (img.position - g.sourceCentre).Length());
      const Vec3 m = (img.position + g.sourceCentre) * 0.5;
      const Vec3 li = img.position - g.listener;
      const double t = (m - g.listener).Dot(n) / li.Dot(n);
      const Vec3 hit = g.listener + li * t;
      const Vec3 leg = (hit - g.sourceCentre) * (1. / (hit - g.sourceCentre).Length());
      const Vec3 fromImage = (g.listener - img.position) * (1. / (g.listener - img.position).Length());
      const double real = SourceGain(g.sourceFacing, g.sourcePattern, leg);
      const double seen = SourceGain(img.facing, g.sourcePattern, fromImage);
      worst = std::max(worst, std::abs(real - seen));
      checked++;
    }
    std::printf("     %s: %d first-order images, largest gain difference %.2e\n", name, checked, worst);
    CHECK_MSG(checked >= 5 && worst < 1e-9, "%s: %d images, difference %g", name, checked, worst);
  };
  const RoomGeometry box = MakeGeometry(room);
  checkFirstOrder(box, "shoebox");

  // A rectangular polygon gives the same headings as the shoebox, image by image.
  RoomSettings polyRoom = room;
  polyRoom.shape.shape = RoomShape::Polygon;
  polyRoom.shape.polygonCount = 4;
  const double rect[8] = { 0., 0., 1., 0., 1., 1., 0., 1. };
  for (int i = 0; i < 8; i++)
    polyRoom.shape.polygon[i] = rect[i];
  const RoomGeometry poly = MakeGeometry(polyRoom);
  const ImageList a = ComputeImages(box, box.sourceCentre, box.listener, box.sourceFacing);
  const ImageList b = ComputeImages(poly, poly.sourceCentre, poly.listener, poly.sourceFacing);
  int matched = 0;
  for (int i = 0; i < a.count; i++)
    for (int j = 0; j < b.count; j++)
      if ((a.images[i].position - b.images[j].position).Length() < 1e-6 && (a.images[i].facing - b.images[j].facing).Length() < 1e-9)
      {
        matched++;
        break;
      }
  CHECK_MSG(matched == 24, "%d of 24 image headings match", matched);

  // A slanted wall: a free pentagon (the heading is mirrored by an oblique wall).
  RoomSettings slanted = room;
  slanted.shape.shape = RoomShape::Polygon;
  slanted.shape.polygonCount = 5;
  const double penta[10] = { 0., 0., 0.8, 0., 1., 0.45, 1., 1., 0., 1. };
  for (int i = 0; i < 10; i++)
    slanted.shape.polygon[i] = penta[i];
  checkFirstOrder(MakeGeometry(slanted), "pentagon");
}

TEST_CASE("Source directivity: direct sound follows the pattern, late level the radiated power")
{
  using namespace vr::spatial;
  // Omni microphones 10 m in front of the source (DrySettings), fully spatialized.
  auto settings = [](double yaw, double directivity) {
    ReverbSettings s = DrySettings(1., ArrayType::AB);
    s.mics.pattern = 1.;
    s.mics.spacingM = 0.01; // the two capsules nearly at the listening point
    s.room.sourceYawDeg = yaw;
    s.room.sourceDirectivity = directivity;
    return s;
  };
  auto directLevel = [](const ReverbSettings& s) {
    std::vector<float> l, r;
    RenderDry(s, 4096, l, r);
    double area = 0.;
    for (float v : l) area += v;
    return area;
  };
  const double omni = directLevel(settings(0., 0.));
  const double facing = directLevel(settings(0., 1.));
  const double side = directLevel(settings(90., 1.));
  const double behind = directLevel(settings(180., 1.));
  const double halfDir = directLevel(settings(180., 0.5)); // p = 0.75: 0.5 behind
  std::printf("     cardioid source: facing %+.2f dB, side %+.2f dB, behind %+.1f dB; 50 %% behind %+.2f dB\n",
              20. * std::log10(facing / omni), 20. * std::log10(side / omni), 20. * std::log10(std::max(1e-9, std::abs(behind)) / omni),
              20. * std::log10(halfDir / omni));
  CHECK_MSG(std::abs(facing / omni - 1.) < 1e-3, "on axis %.4f", facing / omni);
  CHECK_MSG(std::abs(side / omni - 0.5) < 2e-3, "side %.4f", side / omni);
  CHECK_MSG(std::abs(behind / omni) < 1e-3, "behind %.5f", behind / omni);
  CHECK_MSG(std::abs(halfDir / omni - 0.5) < 1e-3, "50 %% behind %.4f", halfDir / omni);

  // Late field: power p^2 + (1 - p)^2 / 3 of an omni's (1/3 for a cardioid), whatever the angle.
  auto lateEnergy = [&](double yaw, double directivity) {
    ReverbSettings s = settings(yaw, directivity);
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.SetPartsEnabled(false, true);
    engine.Prepare(48000.);
    std::vector<float> l, r;
    RenderImpulseResponse(engine, 48000, l, r);
    double e = 0.;
    for (float v : l) e += v * v;
    return e;
  };
  const double e0 = lateEnergy(0., 0.);
  const double ratio = lateEnergy(0., 1.) / e0;
  const double turned = lateEnergy(140., 1.) / e0;
  std::printf("     late energy of a cardioid source: %.3f of an omni's (expected 0.333), turned %.3f\n", ratio, turned);
  CHECK_MSG(std::abs(ratio - 1. / 3.) < 0.01, "late energy ratio %.3f", ratio);
  CHECK_MSG(std::abs(turned - ratio) < 1e-6, "late energy depends on the angle: %.4f / %.4f", turned, ratio);
}

TEST_CASE("Source orientation: turning the source while audio plays makes no click")
{
  // Default spatialization (normalized level): a source turned away must not raise the
  // common gain, which would also blow up the reverb.
  constexpr double fs = 48000.;
  ReverbSettings s;
  s.room.sourceDirectivity = 1.;
  for (bool binaural : { false, true })
  {
    s.mics.format = binaural ? vr::spatial::OutputFormat::Binaural : vr::spatial::OutputFormat::Stereo;
    s.room.sourceYawDeg = 0.;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const int block = 64;
    std::vector<float> inL(block), inR(block), outL(block), outR(block), dryL(block), dryR(block), all;
    double phase = 0.;
    for (int b = 0; b < 900; b++)
    {
      // A continuous turn (automation), then a jump of 180 degrees, then a directivity jump.
      if (b >= 100 && b < 400) { s.room.sourceYawDeg = -180. + 360. * (b - 100) / 300.; engine.SetSettings(s); }
      if (b == 550) { s.room.sourceYawDeg = 0.; engine.SetSettings(s); }
      if (b == 700) { s.room.sourceDirectivity = 0.; engine.SetSettings(s); }
      for (int i = 0; i < block; i++)
      {
        inL[i] = inR[i] = static_cast<float>(0.5 * std::sin(phase));
        phase += 2. * 3.14159265358979 * 220. / fs;
      }
      engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), dryL.data(), dryR.data(), block);
      for (int i = 0; i < block; i++)
        all.push_back(outL[i] + dryL[i]);
    }
    const double d2 = MaxSecondDifference(all, 21 * block);
    std::printf("     %s: largest second difference %.4f\n", binaural ? "binaural" : "stereo", d2);
    CHECK_MSG(d2 < 0.03, "%s: second difference %.4f", binaural ? "binaural" : "stereo", d2);
  }
}

namespace {

/** A shoebox room of three sizes (small room, hall, large hall), flat 2 s decay, mono source. */
ReverbSettings DiffuseTestRoom(int trial, double scattering)
{
  ReverbSettings s;
  s.decayMode = vr::acoustics::DecayMode::Manual;
  s.rt60.fill(2.);
  s.spatialization = 1.;
  s.stereoSource = false;
  s.scattering = scattering;
  s.room.width = 8. + 12. * trial;
  s.room.length = 12. + 15. * trial;
  s.room.height = 4. + 5. * trial;
  s.room.source = { s.room.width / 2., 3., 1.5 };
  s.room.listener = { s.room.width / 2., s.room.length * 0.6, 1.5 };
  return s;
}

} // namespace

TEST_CASE("Early diffuse field: starts with the direct sound, hands over to the late reverb smoothly")
{
  using namespace vr::acoustics;
  const double fs = 48000.;
  for (int trial = 0; trial < 3; trial++)
  {
    const ReverbSettings s = DiffuseTestRoom(trial, 0.3);
    // Left output of: the early diffuse field alone, the late reverb alone, both.
    std::vector<float> ir[3];
    DiffuseEnvelope env;
    for (int part = 0; part < 3; part++)
    {
      ReverbEngine engine;
      engine.SetSettings(s);
      engine.SetPartsEnabled(false, part != 0, part != 1);
      engine.Prepare(fs);
      std::vector<float> r;
      RenderImpulseResponse(engine, static_cast<int>(0.6 * fs), ir[part], r);
      env = engine.GetDiffuseEnvelope();
    }
    const RoomGeometry g = MakeGeometry(s.room);
    const double c = SpeedOfSound(s.room.temperatureC);
    // The diffuse field of the room at the left capsule (diffuse sensitivity 1/3, as in the late level test).
    auto field = [&](int i) { return 4. * kPi * c / (g.Volume() * fs) / 3. * std::exp(-13.8155 * (i / fs) / 2.); };

    // Nothing before the direct sound; sound within 3 ms after it.
    const int start = static_cast<int>(env.startS * fs);
    double before = 0., onset = 0.;
    for (int i = 0; i < start - 1; i++) before += ir[0][i] * ir[0][i];
    for (int i = start; i < start + static_cast<int>(0.003 * fs); i++) onset += ir[0][i] * ir[0][i];
    CHECK_MSG(before == 0., "room %d: diffuse energy %g before the direct sound", trial, before);
    CHECK_MSG(onset > 0., "room %d: no diffuse sound after the direct sound", trial);

    // Level: the energy follows the scattered share of the field, faded out by the hand-over (within 2 dB).
    {
      // Up to after the hand-over: the output all-passes smear the field by a few ms.
      const int i0 = start, i1 = static_cast<int>((env.fadeEndS + 0.02) * fs);
      double measured = 0., expected = 0.;
      for (int i = i0; i < i1; i++)
      {
        measured += ir[0][i] * ir[0][i];
        expected += env.EnergyAt(i / fs) / 3.; // left capsule: diffuse sensitivity 1/3
      }
      const double errDb = 10. * std::log10(measured / expected);
      std::printf("     room %d: diffuse from %.1f ms, hand-over %.1f..%.1f ms, level %+.1f dB from the scattered field\n", trial,
                  env.startS * 1e3, env.fadeStartS * 1e3, env.fadeEndS * 1e3, errDb);
      CHECK_MSG(std::abs(errDb) < 2., "room %d: diffuse level %.1f dB from the scattered field", trial, errDb);
    }

    // Hand-over, 5 ms windows relative to the full field: neither a dip below the level
    // reached just before the late reverb starts, nor a bump above the full field.
    const int w = static_cast<int>(0.005 * fs);
    auto windowDb = [&](int part, int i0) {
      double e = 0., f = 0.;
      for (int i = i0; i < i0 + w; i++) { e += ir[part][i] * ir[part][i]; f += field(i); }
      return 10. * std::log10(e / f + 1e-30);
    };
    const int fadeStart = static_cast<int>(env.fadeStartS * fs), fadeEnd = static_cast<int>(env.fadeEndS * fs);
    const double reached = windowDb(2, fadeStart - w);
    double lowest = 0., highest = -100.;
    for (int i0 = fadeStart - w; i0 < fadeEnd + static_cast<int>(0.04 * fs); i0 += w)
    {
      lowest = std::min(lowest, windowDb(2, i0));
      highest = std::max(highest, windowDb(2, i0));
    }
    std::printf("             before the hand-over %.1f dB, during it %.1f to %+.1f dB\n", reached, lowest, highest);
    CHECK_MSG(lowest > reached - 1.5, "room %d: dip to %.1f dB (from %.1f dB)", trial, lowest, reached);
    CHECK_MSG(highest < 2., "room %d: bump to %+.1f dB above the full field", trial, highest);
    // Gone once the late reverb has built up.
    const double after = windowDb(0, fadeEnd + static_cast<int>(0.04 * fs));
    CHECK_MSG(after < -40., "room %d: diffuse field still at %.1f dB after the hand-over", trial, after);
  }

  // Scattering 0: no diffuse field at all.
  {
    ReverbEngine engine;
    engine.SetSettings(DiffuseTestRoom(1, 0.));
    engine.SetPartsEnabled(false, false, true);
    engine.Prepare(fs);
    std::vector<float> l, r;
    RenderImpulseResponse(engine, static_cast<int>(0.3 * fs), l, r);
    double e = 0.;
    for (float v : l) e += v * v;
    CHECK_MSG(e == 0. && !engine.GetDiffuse().IsActive(), "scattering 0: diffuse energy %g", e);
  }
}

TEST_CASE("Tail level: follows the diffuse field of the room in short and long decays")
{
  // The all-passes around the FDN spread the sound over some 30 ms without attenuating
  // it: uncompensated, the tail of a 0.3 s room was 7 dB too loud. And the time before
  // the FDN must decay per band, not only at the mid-band rate.
  using namespace vr::acoustics;
  constexpr double fs = 48000.;
  for (double rt : { 0.3, 0.6, 3. })
  {
    ReverbSettings s = DiffuseTestRoom(rt < 1. ? 0 : 1, 0.2);
    s.rt60.fill(rt);
    for (int k = 9; k < kNumDecayBands; k++)
      s.rt60[k] = 0.6 * rt; // 4 kHz and up decay faster
    s.mics.type = vr::spatial::ArrayType::AB;
    s.mics.pattern = 1.; // omni: the whole diffuse field
    std::vector<float> l, r;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    RenderImpulseResponse(engine, static_cast<int>((rt + 0.3) * fs), l, r);
    const double volume = MakeGeometry(s.room).Volume(), c = SpeedOfSound(s.room.temperatureC);
    const double after = engine.GetDiffuseEnvelope().fadeEndS + 0.02;
    for (int k : { 6, 10 }) // 1 kHz and 6.3 kHz
    {
      const double t60 = s.rt60[k];
      // Band energy of the response in the 0.25 T60 after the hand-over, against that of
      // the field: E0 exp(-13.8 t / T60) through the same filter (energy = sum of h^2).
      double got = 0., impulse = 0.;
      for (const auto* ir : { &l, &r })
      {
        Biquad bp;
        bp.SetCoeffs(DesignBandPass(s.bandFreqs[k], 2., fs));
        const int i0 = static_cast<int>(after * fs), i1 = i0 + static_cast<int>(0.25 * t60 * fs);
        for (int i = 0; i < i1; i++)
        {
          const double v = bp.Process((*ir)[i]);
          if (i >= i0)
            got += 0.5 * v * v;
        }
      }
      Biquad bp;
      bp.SetCoeffs(DesignBandPass(s.bandFreqs[k], 2., fs));
      for (int i = 0; i < 48000; i++)
      {
        const double v = bp.Process(i == 0 ? 1.f : 0.f);
        impulse += v * v;
      }
      const double rate = 13.8155 / t60;
      const double field = 4. * kPi * c / (volume * fs) * impulse * fs / rate * (std::exp(-rate * after) - std::exp(-rate * (after + 0.25 * t60)));
      const double errDb = 10. * std::log10(got / field);
      std::printf("     T60 %.2f s at %5.0f Hz: tail %+.1f dB from the diffuse field\n", t60, s.bandFreqs[k], errDb);
      // The all-pass spread is compensated at the mid-band rate: a little off when a band decays in 0.2 s.
      CHECK_MSG(std::abs(errDb) < 3., "T60 %.2f s at %.0f Hz: %+.1f dB", t60, s.bandFreqs[k], errDb);
    }
  }
}

TEST_CASE("Real rooms: clarity as measured in real rooms of the same size and decay")
{
  // Mid-band C80 (350 Hz to 2.8 kHz) of published impulse responses, against the engine
  // set to the same room, positions and measured T30 (docs/ARCHITECTURE.md, section 12.1,
  // which also lists the datasets and the rooms that do not fit).
  using namespace vr::acoustics;
  constexpr double fs = 48000.;
  struct Position { Vec3 source, listener; double c80; };
  struct RealRoom { const char* name; double w, l, h; int sides; double directivity; double t30[kNumOctaves]; Position pos[3]; };
  static const RealRoom rooms[] = {
    { "Small room, 86 m3", 5.65, 5.45, 2.8, 0, 1., { 0.48, 0.37, 0.29, 0.27, 0.28, 0.30 },
      { { { 3.79, 1.68, 1.04 }, { 0.87, 3.69, 1.05 }, 18.1 }, { { 3.79, 1.68, 1.04 }, { 1.45, 4.24, 1.39 }, 18.7 }, { { 3.79, 1.68, 1.04 }, { 2.11, 5.00, 1.71 }, 20.9 } } },
    { "Racquetball court, 454 m3", 6.1, 12.19, 6.1, 0, 0., { 1.94, 4.37, 5.92, 4.96, 4.61, 3.26 },
      { { { 3.05, 9.14, 1.52 }, { 1.52, 3.05, 1.52 }, -5.9 }, { { 5.30, 6.70, 1.52 }, { 2.70, 4.50, 1.52 }, -5.8 }, { { 3.05, 6.10, 1.52 }, { 3.05, 1.00, 1.52 }, -6.0 } } },
    { "Brahmssaal, 750 m3", 7.73, 18.3, 5.3, 0, 1., { 1.68, 1.67, 1.42, 1.18, 1.10, 1.03 },
      { { { 3.73, 5.10, 1.51 }, { 2.03, 8.20, 1.28 }, 4.3 }, { { 3.73, 5.10, 1.51 }, { 2.20, 12.80, 1.28 }, 2.9 }, { { 3.73, 5.10, 1.51 }, { 2.40, 17.30, 1.28 }, 3.7 } } },
    { "York Chapter House, 5280 m3", 18.4, 18.4, 22., 8, 0., { 4.95, 5.14, 5.58, 5.21, 4.13, 2.74 },
      { { { 9.93, 14.29, 1.50 }, { 13.93, 10.93, 1.20 }, -2.6 }, { { 9.93, 14.29, 1.50 }, { 8.75, 2.29, 1.20 }, -5.4 }, { { 9.38, 9.29, 1.50 }, { 9.93, 14.29, 1.20 }, -2.2 } } },
  };
#ifdef VR_HAS_SSE_CSR
  struct CsrGuard // flush denormals, as the audio thread does (much faster)
  {
    unsigned int saved = _mm_getcsr();
    CsrGuard() { _mm_setcsr(saved | 0x8040); }
    ~CsrGuard() { _mm_setcsr(saved); }
  } csrGuard;
#endif
  for (const RealRoom& real : rooms)
  {
    double error = 0.;
    for (const Position& p : real.pos)
    {
      ReverbSettings s;
      s.room.width = real.w; s.room.length = real.l; s.room.height = real.h;
      if (real.sides > 0)
      {
        s.room.shape.shape = RoomShape::Rotunda;
        s.room.shape.rotundaSides = real.sides;
        s.room.shape.vaultRise = 0.;
      }
      s.room.source = p.source;
      s.room.listener = p.listener;
      s.room.sourceDirectivity = real.directivity;
      s.stereoSource = false;
      s.spatialization = 1.;
      s.mics.type = vr::spatial::ArrayType::AB;
      s.mics.spacingM = 0.;
      s.mics.pattern = 1.; // omni, as measured
      // The same absorption everywhere, from the measured T30 (Eyring inverted, with the air).
      const RoomGeometry g = MakeGeometry(s.room);
      const Material measured { "", { real.t30[0], real.t30[1], real.t30[2], real.t30[3], real.t30[4], real.t30[5] } };
      for (int k = 0; k < kNumDecayBands; k++)
      {
        const double air = 4. * AirEnergyAttenuation(s.bandFreqs[k], s.room.temperatureC, s.room.humidityPct) * g.Volume();
        const double area = 0.161 * g.Volume() / MaterialAbsorptionAt(measured, s.bandFreqs[k]) - air;
        for (auto& surface : s.room.absorption)
          surface[k] = std::clamp(1. - std::exp(-area / g.TotalArea()), 0.002, 0.95);
      }
      ReverbEngine engine;
      engine.SetSettings(s);
      engine.Prepare(fs);
      const int length = static_cast<int>(fs * (0.3 + 0.8 * real.t30[3]));
      std::vector<float> in(length, 0.f), wetL(length), wetR(length), dryL(length), dryR(length);
      in[0] = 1.f;
      engine.Process(in.data(), in.data(), wetL.data(), wetR.data(), dryL.data(), dryR.data(), length);
      Biquad hp, lp;
      hp.SetCoeffs(DesignBandPass(1000., 0.41, fs)); // 350 Hz to 2.8 kHz, two sections
      lp.SetCoeffs(DesignBandPass(1000., 0.41, fs));
      const int split = static_cast<int>(((p.source - p.listener).Length() / SpeedOfSound(s.room.temperatureC) + 0.08) * fs);
      double early = 0., late = 0.;
      for (int i = 0; i < length; i++)
      {
        const double v = lp.Process(hp.Process(wetL[i] + dryL[i]));
        (i < split ? early : late) += v * v;
      }
      error += (10. * std::log10(early / late) - p.c80) / 3.;
    }
    std::printf("     %-28s C80 %+.1f dB from the measurements\n", real.name, error);
    CHECK_MSG(std::abs(error) < 3., "%s: C80 %+.1f dB from the measurements", real.name, error);
  }
}

TEST_CASE("Early diffuse field: specular images keep (1 - s)^order of their energy, decorrelated channels")
{
  const double fs = 48000.;
  EarlyReflections a, b;
  a.Prepare(fs, ReverbEngine::kMaxEarlyDelayS);
  b.Prepare(fs, ReverbEngine::kMaxEarlyDelayS);
  const ReverbSettings s = DiffuseTestRoom(1, 0.);
  a.Configure(s.room, DefaultBandFreqs(), false, 1., s.mics, true, 0.);
  b.Configure(s.room, DefaultBandFreqs(), false, 1., s.mics, true, 0.36);
  double worst = 0.;
  int compared = 0;
  for (int k = 0; k < EarlyReflections::kTapsPerSource; k++)
  {
    const auto& ta = a.GetTap(0, k);
    const double ga = ta.targetGain, gb = b.GetTap(0, k).targetGain;
    if (std::abs(ga) < 1e-9)
      continue;
    // Classes W, C, F are first-order reflections, the others second-order.
    const double expected = ta.cls <= vr::acoustics::kClassF ? 0.8 : 0.64; // sqrt(1 - 0.36) per reflection
    worst = std::max(worst, std::abs(gb / ga - expected));
    compared++;
  }
  CHECK(compared >= 24);
  std::printf("     largest error of the specular gains %.2e\n", worst);
  CHECK_MSG(worst < 1e-5, "specular gain error %g", worst);
  // The direct sound is not scattered.
  CHECK(std::abs(a.GetDirectTap(0, 0).targetGain - b.GetDirectTap(0, 0).targetGain) < 1e-9);

  // The taps of two channels are uncorrelated (normalized cross-correlation of the impulse responses).
  EarlyDiffuse d;
  d.Prepare(fs);
  DiffuseEnvelope env;
  env.scattering = 0.5;
  env.energyPerSample = 1e-4;
  env.midRt = 2.;
  env.startS = 0.005;
  env.fadeStartS = 0.15;
  env.fadeEndS = 0.2;
  d.Configure(env);
  d.Snap();
  const int len = static_cast<int>(0.25 * fs);
  std::vector<float> ch[2] = { std::vector<float>(len), std::vector<float>(len) };
  std::vector<float> in(EarlyDiffuse::kMaxChunk, 0.f), zero(EarlyDiffuse::kMaxChunk, 0.f);
  for (int pos = 0; pos < len; pos += EarlyDiffuse::kMaxChunk)
  {
    float* out[2] = { ch[0].data() + pos, ch[1].data() + pos };
    in[0] = pos == 0 ? 1.f : 0.f;
    d.Process(in.data(), in.data(), out, 2, std::min(EarlyDiffuse::kMaxChunk, len - pos));
  }
  double e0 = 0., e1 = 0., x = 0.;
  for (int i = 0; i < len; i++) { e0 += ch[0][i] * ch[0][i]; e1 += ch[1][i] * ch[1][i]; x += ch[0][i] * ch[1][i]; }
  const double corr = x / std::sqrt(e0 * e1);
  std::printf("     correlation between two channels %.3f\n", corr);
  CHECK_MSG(std::abs(corr) < 0.15, "correlation %.3f", corr);
}

TEST_CASE("Early diffuse field: changing scattering and level while audio plays makes no click")
{
  constexpr double fs = 48000.;
  ReverbSettings s;
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.Prepare(fs);
  const int block = 64;
  std::vector<float> inL(block), inR(block), outL(block), outR(block), all;
  double phase = 0.;
  for (int b = 0; b < 900; b++)
  {
    if (b >= 100 && b < 300) { s.scattering = 0.2 + 0.8 * (b - 100) / 200.; engine.SetSettings(s); } // automation
    if (b == 400) { s.scattering = 0.; engine.SetSettings(s); }      // jumps: off, on, level
    if (b == 550) { s.scattering = 1.; engine.SetSettings(s); }
    if (b == 700) { s.diffuseGain = 2.; engine.SetSettings(s); }
    if (b == 800) { s.room.width *= 1.5; engine.SetSettings(s); }   // room change
    for (int i = 0; i < block; i++)
    {
      inL[i] = inR[i] = static_cast<float>(0.5 * std::sin(phase));
      phase += 2. * 3.14159265358979 * 220. / fs;
    }
    engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), block);
    for (int i = 0; i < block; i++)
      all.push_back(outL[i]);
  }
  const double d2 = MaxSecondDifference(all, 21 * block);
  std::printf("     largest second difference %.4f\n", d2);
  CHECK_MSG(d2 < 0.03, "second difference %.4f", d2);
}


// ---------------------------------------------------------------------------
// Derived data: only what a change affects is recomputed; the design worker.
// ---------------------------------------------------------------------------

TEST_CASE("Engine: a change recomputes only what it affects")
{
  const double fs = 48000.;
  std::vector<float> in(256, 0.f), outL(256), outR(256);
  ReverbSettings s;
  ReverbEngine engine;
  engine.SetSettings(s);
  engine.Prepare(fs);
  engine.Process(in.data(), in.data(), outL.data(), outR.data(), 256);

  // Run a few blocks after one change; count the derived updates and geometry updates.
  auto after = [&](auto change) {
    ReverbSettings t = s;
    change(t);
    const ReverbEngine::Stats before = engine.GetStats();
    engine.SetSettings(t);
    for (int b = 0; b < 8; b++)
      engine.Process(in.data(), in.data(), outL.data(), outR.data(), 256);
    ReverbEngine::Stats d = engine.GetStats();
    d.derivedUpdates -= before.derivedUpdates;
    d.earlyConfigures -= before.earlyConfigures;
    d.fdnDesigns -= before.fdnDesigns;
    s = t;
    return d;
  };
  ReverbEngine::Stats d = after([](ReverbSettings& t) { t.width = 1.5; });
  CHECK_MSG(d.derivedUpdates == 1 && d.earlyConfigures == 0 && d.fdnDesigns == 0, "width: %u updates, %u geometry, %u FDN designs",
            d.derivedUpdates, d.earlyConfigures, d.fdnDesigns);
  d = after([](ReverbSettings& t) { t.lateGain = 0.5; t.diffuseGain = 0.7; t.earlyGain = 0.8; });
  CHECK_MSG(d.derivedUpdates == 1 && d.earlyConfigures == 0 && d.fdnDesigns == 0, "levels: %u updates, %u geometry, %u FDN designs",
            d.derivedUpdates, d.earlyConfigures, d.fdnDesigns);
  d = after([](ReverbSettings& t) { t.preDelayMs = 20.; t.modRateHz = 0.7; t.lineAllpassGain = 0.4; });
  CHECK_MSG(d.derivedUpdates == 0 && d.earlyConfigures == 0, "pre-delay, rates: %u updates, %u geometry", d.derivedUpdates, d.earlyConfigures);
  d = after([](ReverbSettings& t) { t.decayScale = 1.3; });
  CHECK_MSG(d.derivedUpdates == 1 && d.earlyConfigures == 0 && d.fdnDesigns > 0, "decay: %u updates, %u geometry, %u FDN designs",
            d.derivedUpdates, d.earlyConfigures, d.fdnDesigns);
  d = after([](ReverbSettings& t) { t.room.listener.x += 1.; });
  CHECK_MSG(d.derivedUpdates == 1 && d.earlyConfigures == 1, "listener: %u updates, %u geometry", d.derivedUpdates, d.earlyConfigures);

  // A level change alone gives the same derived values as a full recomputation.
  ReverbSettings t = s;
  t.lateGain = 0.3;
  t.diffuseGain = 0.4;
  engine.SetSettings(t);
  for (int b = 0; b < 4; b++)
    engine.Process(in.data(), in.data(), outL.data(), outR.data(), 256);
  ReverbEngine fresh;
  fresh.SetSettings(t);
  fresh.Prepare(fs);
  CHECK_MSG(std::abs(engine.GetLateGain() / fresh.GetLateGain() - 1.) < 1e-9, "late gain %.6g, full recomputation %.6g",
            engine.GetLateGain(), fresh.GetLateGain());
  CHECK(std::abs(engine.GetDiffuseEnvelope().energyPerSample / fresh.GetDiffuseEnvelope().energyPerSample - 1.) < 1e-9);
}

TEST_CASE("Engine: recomputation interval is the same time at every sample rate")
{
  for (double fs : { 48000., 96000. })
  {
    ReverbSettings s;
    ReverbEngine engine;
    engine.SetSettings(s);
    engine.Prepare(fs);
    const int n = static_cast<int>(0.5 * fs);
    std::vector<float> in(64, 0.f), outL(64), outR(64);
    const unsigned before = engine.GetStats().derivedUpdates;
    for (int pos = 0; pos < n; pos += 64)
    {
      s.room.listener.x = 10. + 2. * pos / n; // moves every chunk
      engine.SetSettings(s);
      engine.Process(in.data(), in.data(), outL.data(), outR.data(), 64);
    }
    const unsigned updates = engine.GetStats().derivedUpdates - before;
    const double expected = 0.5 / ReverbEngine::kDesignIntervalS; // about 94 in 0.5 s
    std::printf("     %.0f kHz: %u updates in 0.5 s (about %.0f expected)\n", fs / 1000., updates, expected);
    CHECK_MSG(std::abs(updates - expected) < 0.15 * expected, "%.0f kHz: %u updates", fs / 1000., updates);
  }
}

TEST_CASE("Design worker: triple buffer hands over the latest value")
{
  TripleBuffer<int> tb;
  CHECK(!tb.Fetch());
  tb.WriteBuffer() = 1;
  tb.Publish();
  tb.WriteBuffer() = 2;
  tb.Publish(); // replaces 1, not read yet
  CHECK(tb.Fetch());
  CHECK(tb.Read() == 2);
  CHECK(!tb.Fetch());
  CHECK(tb.Read() == 2);
  tb.WriteBuffer() = 3;
  tb.Publish();
  CHECK(tb.Fetch());
  CHECK(tb.Read() == 3);

  // Across threads: the reader only ever sees increasing values, ending with the last one.
  TripleBuffer<long long> shared;
  constexpr long long kLast = 200000;
  std::thread writer([&]() {
    for (long long i = 1; i <= kLast; i++)
    {
      shared.WriteBuffer() = i;
      shared.Publish();
    }
  });
  long long last = 0;
  bool increasing = true;
  while (last < kLast)
    if (shared.Fetch())
    {
      increasing = increasing && shared.Read() > last;
      last = shared.Read();
    }
  writer.join();
  CHECK(increasing);
  CHECK(last == kLast);
}

TEST_CASE("Design worker: same filters as on the audio thread, no click while the room moves")
{
  for (double fs : { 48000., 96000. })
  {
    // The same automation with the designs inline and on the worker.
    ReverbSettings s;
    s.room.width = 10.; s.room.length = 14.; s.room.height = 5.;
    s.room.source = { 5., 3., 1.5 };
    s.room.listener = { 5., 9., 1.5 };
    ReverbEngine inline_, worker;
    worker.EnableDesignWorker();
    for (ReverbEngine* e : { &inline_, &worker })
    {
      e->SetSettings(s);
      e->Prepare(fs);
    }
    CHECK(worker.UsesDesignWorker() && !inline_.UsesDesignWorker());
    const int n = static_cast<int>(3. * fs);
    constexpr int kBlock = 256;
    std::vector<float> in(n), wl(n), wr(n), dl(n), dr(n), il(n), ir(n), idl(n), idr(n);
    for (int i = 0; i < n; i++)
      in[i] = static_cast<float>(0.5 * std::sin(2. * kPi * 220. * i / fs));
    for (int pos = 0; pos < n; pos += kBlock)
    {
      // Size, decay and the listener move during the first 2 s, then stay.
      const double t = std::min(2., pos / fs);
      ReverbSettings a = s;
      a.room.scale = 1. + 0.3 * std::sin(kPi * t);
      a.decayScale = 1. + 0.4 * std::sin(0.5 * kPi * t);
      a.room.listener.x = 5. + 2. * std::sin(kPi * t);
      const int m = std::min(kBlock, n - pos);
      for (ReverbEngine* e : { &inline_, &worker })
        e->SetSettings(a);
      inline_.Process(in.data() + pos, in.data() + pos, il.data() + pos, ir.data() + pos, idl.data() + pos, idr.data() + pos, m);
      worker.Process(in.data() + pos, in.data() + pos, wl.data() + pos, wr.data() + pos, dl.data() + pos, dr.data() + pos, m);
      // In real time the worker has a block's duration to answer (a design takes a
      // fraction of a millisecond): wait for it, as a host's next block would.
      const unsigned asked = worker.GetStats().fdnRequests + worker.GetStats().classRequests;
      const auto t0 = std::chrono::steady_clock::now();
      while (worker.WorkerDesignCount() < asked && std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(50))
        std::this_thread::yield();
    }
    const ReverbEngine::Stats& st = worker.GetStats();
    std::printf("     %.0f kHz: worker got %u FDN and %u class designs; %u FDN designs on the audio thread (reset)\n", fs / 1000.,
                st.fdnRequests, st.classRequests, st.fdnDesigns);
    CHECK(st.fdnRequests > 10 && st.classRequests > 10);
    CHECK(st.fdnDesigns <= 2); // the reset only

    // Settled: the last designs are the same as the inline ones.
    double worst = 0.;
    for (int k = 0; k < kNumDecayBands; k++)
      worst = std::max(worst, std::abs(worker.GetDesign().gainPerSample[k] - inline_.GetDesign().gainPerSample[k])
                                  / std::max(1e-9, std::abs(inline_.GetDesign().gainPerSample[k])));
    CHECK_MSG(worst < 1e-3, "%.0f kHz: band gains differ by %.2g (relative)", fs / 1000., worst);

    // Click-free while moving (as "switching arrays ... makes no click"), and close to the inline render.
    double d2 = 0., diff = 0., energy = 0.;
    for (int i = static_cast<int>(0.2 * fs); i < n; i++)
    {
      const double y = static_cast<double>(wl[i]) + dl[i];
      const double y1 = static_cast<double>(wl[i - 1]) + dl[i - 1], y2 = static_cast<double>(wl[i - 2]) + dl[i - 2];
      d2 = std::max(d2, std::abs(y - 2. * y1 + y2));
      const double x = static_cast<double>(il[i]) + idl[i];
      diff += (y - x) * (y - x);
      energy += x * x;
    }
    const double diffDb = 10. * std::log10(diff / energy + 1e-30);
    std::printf("     %.0f kHz: largest second difference %.4f; worker - inline %.1f dB\n", fs / 1000., d2, diffDb);
    CHECK_MSG(d2 < 0.03, "%.0f kHz: second difference %.4f", fs / 1000., d2);
    CHECK_MSG(diffDb < -30., "%.0f kHz: worker and inline renders differ by %.1f dB", fs / 1000., diffDb);
  }
}

TEST_CASE("Design worker: turning it off mid-change leaves no design behind")
{
  const double fs = 48000.;
  ReverbSettings s;
  ReverbEngine engine, reference;
  engine.EnableDesignWorker();
  engine.SetSettings(s);
  engine.Prepare(fs);
  std::vector<float> in(256, 0.f), outL(256), outR(256);
  s.decayScale = 1.6;
  s.room.listener.x += 1.5;
  engine.SetSettings(s);
  engine.Process(in.data(), in.data(), outL.data(), outR.data(), 256);
  engine.Process(in.data(), in.data(), outL.data(), outR.data(), 256); // requests in flight
  engine.SetUseDesignWorker(false);                                    // their results are dropped
  for (int b = 0; b < 400; b++)                                       // about 2 s: settled
    engine.Process(in.data(), in.data(), outL.data(), outR.data(), 256);
  CHECK(!engine.UsesDesignWorker());
  reference.SetSettings(s);
  reference.Prepare(fs);
  double worst = 0.;
  for (int k = 0; k < kNumDecayBands; k++)
    worst = std::max(worst, std::abs(engine.GetDesign().gainPerSample[k] / reference.GetDesign().gainPerSample[k] - 1.));
  CHECK_MSG(worst < 1e-3, "band gains differ from a fresh engine by %.2g (relative)", worst);
  for (int cls = 0; cls < vr::acoustics::kNumReflectionClasses; cls++)
    CHECK(std::abs(engine.GetEarly().GetClassDesign(cls).gainDb - reference.GetEarly().GetClassDesign(cls).gainDb) < 1e-6);
}

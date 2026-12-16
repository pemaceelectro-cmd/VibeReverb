// VibeReverb - DSP unit tests (docs/ARCHITECTURE.md, section 12).
//
// Run: VibeReverbTests.exe            (all tests)
//      VibeReverbTests.exe --bench    (tests + CPU benchmark)
#include "TestFramework.h"

#include "dsp/AttenuationEq.h"
#include "dsp/Biquad.h"
#include "dsp/DecayBands.h"
#include "dsp/Fdn.h"
#include "dsp/ReverbEngine.h"
#include "dsp/Smoother.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <random>
#include <vector>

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

TEST_CASE("FDN is lossless with the attenuation removed (both matrices, all orders)")
{
  for (MatrixType m : { MatrixType::Householder, MatrixType::NestedHouseholder })
  {
    for (int order : Fdn::kOrders)
    {
      Fdn fdn;
      fdn.Prepare(48000.);
      fdn.SetOrder(order);
      fdn.SetMatrix(m);
      fdn.SetLossless();
      fdn.SetModulation(0.5, 0.); // no modulation: integer delays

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
        s.rt60 = preset.rt60;
        s.modDepthMs = 0.1;
        engine.SetSettings(s);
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
    s.matrix = (trial % 2) ? MatrixType::Householder : MatrixType::NestedHouseholder;
    for (int k = 0; k < kNumDecayBands; k++)
    {
      s.rt60[k] = kMinRt60 * std::pow(kMaxRt60 / kMinRt60, u(rng));
      s.bandFreqs[k] = 30. * std::pow(600., u(rng)); // unsorted on purpose
    }
    s.size = 0.25 * std::pow(16., u(rng));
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
}

int main(int argc, char** argv)
{
  int index = 0;
  for (const auto& test : vrtest::Registry())
  {
    std::printf("[%2d] %s\n", ++index, test.name.c_str());
    const int before = vrtest::FailureCount();
    const auto t0 = std::chrono::high_resolution_clock::now();
    test.fn();
    const double s = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    std::printf("     %s (%.2f s)\n", vrtest::FailureCount() == before ? "ok" : "FAILED", s);
  }
  std::printf("\n%d checks, %d failed\n", vrtest::CheckCount(), vrtest::FailureCount());

  if (argc > 1 && std::strcmp(argv[1], "--bench") == 0)
    RunBenchmark();

  return vrtest::FailureCount() ? 1 : 0;
}

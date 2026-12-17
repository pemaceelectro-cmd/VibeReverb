// VibeReverb - offline impulse response and its analysis (docs/ARCHITECTURE.md, section 9.3).
//
// RenderImpulse: an offline copy of the engine renders the response of the
// current settings to a unit impulse fed to both inputs (wet signal: early
// reflections and late reverb, the pre-delay included). The front pair
// (left + right) is analysed. It runs on a worker thread, never on the audio
// thread, and can be cancelled between chunks.
//
// AnalyzeImpulse:
// * Waterfall: short-time spectra (Hann window of 2048 samples) at evenly
//   spaced times, reduced to log-spaced frequency columns (the loudest bin of
//   each column), in dB relative to the loudest value of the whole surface.
// * Energy decay curve per decay band (Schroeder 1965): 1/3-octave band-pass
//   (two cascaded RBJ sections, as in the tests), backward integration of the
//   energy, in dB. T20 and T30 are least-squares fits between -5 and -25 dB and
//   between -5 and -35 dB, extrapolated to 60 dB (ISO 3382-1); EDT is the fit
//   between 0 and -10 dB.
//
// Independent of iPlug2.
#pragma once

#include "dsp/DecayBands.h"
#include "dsp/ReverbEngine.h"
#include "dsp/Spectrum.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <functional>
#include <vector>
#if defined(_M_X64) || defined(__x86_64__) || defined(_M_IX86) || defined(__i386__)
#include <xmmintrin.h>
#define VR_HAS_SSE_CSR 1
#endif

namespace vr::dsp {

struct ImpulseAnalysis
{
  double fs = 48000.;
  double lengthS = 0.;            // rendered length

  // Waterfall: slices x columns, dB relative to the maximum (0 dB), floored at kFloorDb.
  static constexpr int kColumns = 120;
  static constexpr double kMinHz = 20., kMaxHz = 20000.;
  static constexpr float kFloorDb = -90.f;
  int slices = 0;
  double sliceStepS = 0.;         // time between slices
  std::vector<float> waterfallDb; // slices * kColumns
  static double ColumnHz(int c) { return kMinHz * std::pow(kMaxHz / kMinHz, (c + 0.5) / kColumns); }
  float At(int slice, int column) const { return waterfallDb[static_cast<size_t>(slice) * kColumns + column]; }

  // Energy decay curves, one point per kEdcStepS, in dB (0 dB at t = 0).
  static constexpr double kEdcStepS = 0.002;
  BandArray freqs {};
  BandArray targetRt60 {};        // what the engine was asked for
  std::array<std::vector<float>, kNumDecayBands> edcDb;
  BandArray t20 {}, t30 {}, edt {}; // seconds, 0 when the decay is too short to measure
};

namespace detail {

/** A biquad in double precision (low bands at 48 kHz need it). */
struct BiquadD
{
  BiquadCoeffs c;
  double z1 = 0., z2 = 0.;
  double Process(double x)
  {
    const double y = c.b0 * x + z1;
    z1 = c.b1 * x - c.a1 * y + z2;
    z2 = c.b2 * x - c.a2 * y;
    return y;
  }
};

/** Decay time from a least-squares line through edc (dB, step dt) between hiDb and loDb. */
inline double FitDecay(const std::vector<double>& edcDb, double dt, double hiDb, double loDb)
{
  double sx = 0., sy = 0., sxx = 0., sxy = 0.;
  int count = 0;
  for (size_t i = 0; i < edcDb.size(); i++)
  {
    const double db = edcDb[i];
    if (db > hiDb)
      continue;
    if (db < loDb)
      break;
    const double t = i * dt;
    sx += t; sy += db; sxx += t * t; sxy += t * db;
    count++;
  }
  if (count < 10)
    return 0.;
  const double den = count * sxx - sx * sx;
  if (den <= 0.)
    return 0.;
  const double slope = (count * sxy - sx * sy) / den; // dB per second
  return slope < 0. ? -60. / slope : 0.;
}

} // namespace detail

/**
 * Renders lengthS seconds of the response of `settings` at fs (front pair summed).
 * cancelled() is polled between chunks: return true to stop (the result is then empty).
 */
inline std::vector<float> RenderImpulse(const ReverbSettings& settings, double fs, double lengthS,
                                        const std::function<bool()>& cancelled, BandArray* targetRt60 = nullptr)
{
#ifdef VR_HAS_SSE_CSR
  // Denormals in the decaying tail are very slow on x86: flush them, as the audio thread does.
  struct CsrGuard
  {
    unsigned int saved = _mm_getcsr();
    CsrGuard() { _mm_setcsr(saved | 0x8040); }
    ~CsrGuard() { _mm_setcsr(saved); }
  } csrGuard;
#endif
  ReverbEngine engine;
  ReverbSettings s = settings;
  s.stereoSource = true;
  s.modDepthMs = std::min(s.modDepthMs, 0.1); // modulation smears the measurement; keep it small
  engine.SetSettings(s);
  engine.Prepare(fs);
  if (targetRt60)
    *targetRt60 = engine.GetTargetRt60();

  const int length = std::max(1, static_cast<int>(lengthS * fs));
  std::vector<float> ir(length, 0.f);
  constexpr int kChunk = 4096;
  std::vector<float> inL(kChunk, 0.f), inR(kChunk, 0.f), outL(kChunk), outR(kChunk);
  for (int pos = 0; pos < length; pos += kChunk)
  {
    if (cancelled && cancelled())
      return {};
    const int n = std::min(kChunk, length - pos);
    inL[0] = inR[0] = pos == 0 ? 1.f : 0.f;
    engine.Process(inL.data(), inR.data(), outL.data(), outR.data(), n);
    for (int i = 0; i < n; i++)
      ir[pos + i] = outL[i] + outR[i];
  }
  return ir;
}

/** Waterfall and band decay curves of an impulse response. */
inline ImpulseAnalysis AnalyzeImpulse(const std::vector<float>& ir, double fs, const BandArray& freqs, const BandArray& targetRt60,
                                      int slices = 48)
{
  ImpulseAnalysis a;
  a.fs = fs;
  a.lengthS = ir.size() / fs;
  a.freqs = freqs;
  a.targetRt60 = targetRt60;
  if (ir.empty())
    return a;

  // --- Waterfall ---
  constexpr int kN = 2048;
  a.slices = std::max(2, slices);
  a.sliceStepS = std::max(0., (static_cast<double>(ir.size()) - kN) / fs) / (a.slices - 1);
  a.waterfallDb.assign(static_cast<size_t>(a.slices) * ImpulseAnalysis::kColumns, ImpulseAnalysis::kFloorDb);
  // Bin range of each column (at least one bin).
  int colLo[ImpulseAnalysis::kColumns], colHi[ImpulseAnalysis::kColumns];
  for (int c = 0; c < ImpulseAnalysis::kColumns; c++)
  {
    const double f0 = ImpulseAnalysis::kMinHz * std::pow(ImpulseAnalysis::kMaxHz / ImpulseAnalysis::kMinHz, static_cast<double>(c) / ImpulseAnalysis::kColumns);
    const double f1 = ImpulseAnalysis::kMinHz * std::pow(ImpulseAnalysis::kMaxHz / ImpulseAnalysis::kMinHz, (c + 1.) / ImpulseAnalysis::kColumns);
    colLo[c] = std::clamp(static_cast<int>(std::floor(f0 * kN / fs)), 1, kN / 2 - 1);
    colHi[c] = std::clamp(static_cast<int>(std::ceil(f1 * kN / fs)), colLo[c] + 1, kN / 2);
  }
  std::vector<std::complex<float>> x(kN);
  float maxDb = -300.f;
  for (int sl = 0; sl < a.slices; sl++)
  {
    const size_t start = static_cast<size_t>(std::llround(sl * a.sliceStepS * fs));
    for (int i = 0; i < kN; i++)
    {
      const double w = 0.5 - 0.5 * std::cos(2. * 3.14159265358979323846 * i / kN);
      const size_t idx = start + i;
      x[i] = std::complex<float>(idx < ir.size() ? static_cast<float>(ir[idx] * w) : 0.f, 0.f);
    }
    Fft(x);
    for (int c = 0; c < ImpulseAnalysis::kColumns; c++)
    {
      float m = 0.f;
      for (int k = colLo[c]; k < colHi[c]; k++)
        m = std::max(m, std::norm(x[k]));
      const float db = 10.f * std::log10(m + 1e-30f);
      a.waterfallDb[static_cast<size_t>(sl) * ImpulseAnalysis::kColumns + c] = db;
      maxDb = std::max(maxDb, db);
    }
  }
  for (float& v : a.waterfallDb)
    v = std::max(ImpulseAnalysis::kFloorDb, v - maxDb);

  // --- Energy decay curves per band ---
  const int step = std::max(1, static_cast<int>(std::lround(ImpulseAnalysis::kEdcStepS * fs)));
  std::vector<double> e(ir.size()), edcDb;
  for (int k = 0; k < kNumDecayBands; k++)
  {
    const double fc = std::clamp(freqs[k], 20., 0.45 * fs);
    detail::BiquadD bp1, bp2;
    bp1.c = bp2.c = DesignBandPass(fc, 4.32, fs);
    for (size_t i = 0; i < ir.size(); i++)
    {
      const double v = bp2.Process(bp1.Process(ir[i]));
      e[i] = v * v;
    }
    double acc = 0.;
    for (size_t i = e.size(); i-- > 0;)
    {
      acc += e[i];
      e[i] = acc;
    }
    const double total = e[0];
    edcDb.assign(e.size(), -300.);
    if (total > 0.)
      for (size_t i = 0; i < e.size(); i++)
        edcDb[i] = 10. * std::log10(e[i] / total + 1e-300);
    a.t20[k] = detail::FitDecay(edcDb, 1. / fs, -5., -25.);
    a.t30[k] = detail::FitDecay(edcDb, 1. / fs, -5., -35.);
    a.edt[k] = detail::FitDecay(edcDb, 1. / fs, 0., -10.);
    auto& out = a.edcDb[k];
    out.clear();
    for (size_t i = 0; i < edcDb.size(); i += step)
      out.push_back(static_cast<float>(std::max(-120., edcDb[i])));
  }
  return a;
}

/** Length to render for the given decay times: 1.2 x the longest, plus the pre-delay, at most 12 s. */
inline double ImpulseLengthS(const BandArray& rt60, double preDelayMs)
{
  const double maxRt = *std::max_element(rt60.begin(), rt60.end());
  return std::clamp(1.2 * maxRt + preDelayMs / 1000. + 0.2, 0.5, 12.);
}

} // namespace vr::dsp

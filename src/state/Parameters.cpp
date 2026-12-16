// VibeReverb - parameter table (see Parameters.h).
#include "state/Parameters.h"

#include "IPlugPluginBase.h"
#include "IPlugParameter.h"

#include <cstdio>

namespace vr {

using iplug::IParam;

void InitParameters(iplug::IPluginBase& plugin)
{
  // Levels in dB. The lowest value means "off" (-inf) for Dry and Wet.
  plugin.GetParam(kInputGain)->InitGain("Input", 0., -24., 24., 0.1);
  plugin.GetParam(kOutputGain)->InitGain("Output", 0., -24., 24., 0.1);
  plugin.GetParam(kDry)->InitGain("Dry", 0., -70., 6., 0.1);
  plugin.GetParam(kWet)->InitGain("Wet", -12., -70., 6., 0.1);

  // Show "-inf" at the bottom of the Dry and Wet ranges, where the path is muted.
  auto dbOrOff = [](double value, WDL_String& str) {
    if (value <= -69.95)
      str.Set("-inf");
    else
      str.SetFormatted(32, "%.1f", value);
  };
  plugin.GetParam(kDry)->SetDisplayFunc(dbOrOff);
  plugin.GetParam(kWet)->SetDisplayFunc(dbOrOff);

  // Times and multipliers. Exponential shapes give finer control at small values.
  plugin.GetParam(kPreDelay)->InitDouble("Pre-delay", 0., 0., 500., 0.1, "ms", 0, "",
                                         IParam::ShapePowCurve(2.));
  plugin.GetParam(kDecay)->InitDouble("Decay", 1., 0.25, 4., 0.01, "x", 0, "",
                                      IParam::ShapeExp());
  plugin.GetParam(kSize)->InitDouble("Size", 1., 0.25, 4., 0.01, "x", 0, "",
                                     IParam::ShapeExp());

  plugin.GetParam(kWidth)->InitPercentage("Width", 100., 0., 200.);
  plugin.GetParam(kSpatialization)->InitPercentage("Spatialization", 0., 0., 100.);

  // Late reverb engine
  plugin.GetParam(kFdnOrder)->InitEnum("FDN order", 3, { "4 lines", "8 lines", "12 lines", "16 lines", "24 lines", "32 lines" });
  plugin.GetParam(kFdnMatrix)->InitEnum("Matrix", 1, { "Householder", "Nested Householder" });
  plugin.GetParam(kDiffusion)->InitPercentage("Diffusion", 60.);
  plugin.GetParam(kModRate)->InitDouble("Mod rate", 0.4, 0.05, 2., 0.01, "Hz", 0, "", IParam::ShapeExp());
  plugin.GetParam(kModDepth)->InitDouble("Mod depth", 0.25, 0., 2., 0.01, "ms", 0, "", IParam::ShapePowCurve(2.));

  // Decay bands: frequency and RT60 of each band, defaults from DecayBands.h
  const dsp::BandArray freqs = dsp::DefaultBandFreqs();
  const dsp::BandArray rt60 = dsp::DefaultRt60();
  for (int k = 0; k < dsp::kNumDecayBands; k++)
  {
    char name[32];
    std::snprintf(name, sizeof(name), "Band %d freq", k + 1);
    plugin.GetParam(kBandFreqFirst + k)->InitDouble(name, freqs[k], dsp::kMinBandFreq, dsp::kMaxBandFreq, 1., "Hz", 0, "Decay bands",
                                                    IParam::ShapeExp(), IParam::kUnitFrequency);
    std::snprintf(name, sizeof(name), "Band %d RT60", k + 1);
    plugin.GetParam(kRt60First + k)->InitDouble(name, rt60[k], dsp::kMinRt60, dsp::kMaxRt60, 0.01, "s", 0, "Decay bands",
                                                IParam::ShapeExp(), IParam::kUnitSeconds);
  }
}

} // namespace vr

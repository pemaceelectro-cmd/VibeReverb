// VibeReverb - parameter table (see Parameters.h).
#include "state/Parameters.h"

#include "IPlugPluginBase.h"
#include "IPlugParameter.h"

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
}

} // namespace vr

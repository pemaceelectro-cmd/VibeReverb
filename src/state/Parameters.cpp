// VibeReverb - parameter table (see Parameters.h).
#include "state/Parameters.h"

#include "acoustics/Materials.h"
#include "acoustics/Room.h"
#include "dsp/ReverbEngine.h"

#include <cmath>
#include "spatial/MicArray.h"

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
  plugin.GetParam(kMix)->InitPercentage("Mix", kDefaultMixPct);
  plugin.GetParam(kMix)->SetDisplayFunc([](double value, WDL_String& str) {
    if (value <= 0.05)
      str.Set("Dry");
    else if (value >= 99.95)
      str.Set("Wet");
    else
      str.SetFormatted(32, "%.0f", value);
  });
  plugin.GetParam(kUnused1)->InitDouble("Unused", 0., 0., 1., 1., "", IParam::kFlagCannotAutomate);

  // Show "-inf" at the bottom of the Early and Late ranges, where the path is muted.
  auto dbOrOff = [](double value, WDL_String& str) {
    if (value <= -69.95)
      str.Set("-inf");
    else
      str.SetFormatted(32, "%.1f", value);
  };

  // Times and multipliers. Exponential shapes give finer control at small values.
  plugin.GetParam(kPreDelay)->InitDouble("Pre-delay", 0., 0., 500., 0.1, "ms", 0, "",
                                         IParam::ShapePowCurve(2.));
  plugin.GetParam(kDecay)->InitDouble("Decay", 1., 0.25, 4., 0.01, "x", 0, "",
                                      IParam::ShapeExp());
  // Size scales the room and the positions together (volume x Size^3).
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
  // Time-varying matrix (1.1): defaults from dsp::ReverbSettings. States saved before 1.1 load
  // these defaults too (missing parameters take their defaults).
  {
    const dsp::ReverbSettings defaults;
    plugin.GetParam(kMatrixMod)->InitDouble("Matrix mod", 100. * defaults.matrixModRad / dsp::Fdn::kMaxMatrixModRad, 0., 100., 0.1, "%");
    plugin.GetParam(kMatrixRate)->InitDouble("Matrix rate", defaults.matrixModRateHz, 0.1, 5., 0.01, "Hz", 0, "", IParam::ShapeExp());
    plugin.GetParam(kLineDiffusion)->InitDouble("Line diffusion", 100. * defaults.lineAllpassGain / dsp::Fdn::kMaxLineAllpassGain, 0., 100., 0.1, "%");
  }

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

  // Room (defaults from acoustics::RoomSettings: a 20 x 30 x 12 m hall)
  const acoustics::RoomSettings room;
  plugin.GetParam(kDecayMode)->InitEnum("Decay mode", 0, { "Physical", "Manual", "Hybrid" }, 0, "Room");
  plugin.GetParam(kRt60Formula)->InitEnum("RT60 formula", 0, { "Eyring", "Sabine" }, 0, "Room");
  plugin.GetParam(kRoomWidth)->InitDouble("Room width", room.width, acoustics::kMinRoomDim, acoustics::kMaxRoomWidth, 0.01, "m", 0, "Room",
                                          IParam::ShapeExp(), IParam::kUnitMeters);
  plugin.GetParam(kRoomLength)->InitDouble("Room length", room.length, acoustics::kMinRoomDim, acoustics::kMaxRoomLength, 0.01, "m", 0, "Room",
                                           IParam::ShapeExp(), IParam::kUnitMeters);
  plugin.GetParam(kRoomHeight)->InitDouble("Room height", room.height, acoustics::kMinRoomHeight, acoustics::kMaxRoomHeight, 0.01, "m", 0, "Room",
                                           IParam::ShapeExp(), IParam::kUnitMeters);
  plugin.GetParam(kTemperature)->InitDouble("Temperature", room.temperatureC, -10., 40., 0.1, "C", 0, "Room");
  plugin.GetParam(kHumidity)->InitDouble("Humidity", room.humidityPct, 10., 100., 1., "%", 0, "Room");

  // Positions, in metres from the front-left corner of the room at Size = 1.
  plugin.GetParam(kSourceX)->InitDouble("Source X", room.source.x, 0., acoustics::kMaxRoomWidth, 0.01, "m", 0, "Positions");
  plugin.GetParam(kSourceY)->InitDouble("Source Y", room.source.y, 0., acoustics::kMaxRoomLength, 0.01, "m", 0, "Positions");
  plugin.GetParam(kSourceZ)->InitDouble("Source height", room.source.z, 0., acoustics::kMaxRoomHeight, 0.01, "m", 0, "Positions");
  plugin.GetParam(kSourceWidth)->InitDouble("Source width", room.sourceWidth, 0., 20., 0.01, "m", 0, "Positions");
  plugin.GetParam(kListenerX)->InitDouble("Listener X", room.listener.x, 0., acoustics::kMaxRoomWidth, 0.01, "m", 0, "Positions");
  plugin.GetParam(kListenerY)->InitDouble("Listener Y", room.listener.y, 0., acoustics::kMaxRoomLength, 0.01, "m", 0, "Positions");
  plugin.GetParam(kListenerZ)->InitDouble("Listener height", room.listener.z, 0., acoustics::kMaxRoomHeight, 0.01, "m", 0, "Positions");
  plugin.GetParam(kListenerYaw)->InitDouble("Listener angle", 0., -180., 180., 1., "deg", 0, "Positions", IParam::ShapeLinear(),
                                            IParam::kUnitDegrees);
  plugin.GetParam(kSourceYaw)->InitDouble("Source angle", room.sourceYawDeg, -180., 180., 1., "deg", 0, "Positions",
                                          IParam::ShapeLinear(), IParam::kUnitDegrees);
  // 0 % by default: sessions saved before 1.2 sound the same (an omni source).
  plugin.GetParam(kSourceDirectivity)->InitDouble("Source directivity", 100. * room.sourceDirectivity, 0., 100., 1., "%", 0,
                                                  "Positions");

  plugin.GetParam(kEarlyLevel)->InitGain("Early", 0., -70., 6., 0.1);
  plugin.GetParam(kLateLevel)->InitGain("Late", 0., -70., 6., 0.1);
  plugin.GetParam(kEarlyLevel)->SetDisplayFunc(dbOrOff);
  plugin.GetParam(kLateLevel)->SetDisplayFunc(dbOrOff);
  // Early diffuse field (1.3): defaults from dsp::ReverbSettings. States saved before 1.3
  // load these defaults too, so they gain the early diffuse field.
  {
    const dsp::ReverbSettings defaults;
    plugin.GetParam(kScattering)->InitDouble("Scattering", 100. * defaults.scattering, 0., 100., 1., "%");
    plugin.GetParam(kDiffuseLevel)->InitGain("Diffuse", 20. * std::log10(defaults.diffuseGain), -70., 6., 0.1);
    plugin.GetParam(kDiffuseLevel)->SetDisplayFunc(dbOrOff);
  }

  static const char* kSurfaceNames[3] = { "Walls", "Ceiling", "Floor" };
  for (int k = 0; k < dsp::kNumDecayBands; k++)
  {
    char name[40];
    std::snprintf(name, sizeof(name), "Band %d trim", k + 1);
    plugin.GetParam(kTrimFirst + k)->InitDouble(name, 1., 0.25, 4., 0.01, "x", 0, "Decay bands", IParam::ShapeExp());
    for (int surf = 0; surf < 3; surf++)
    {
      std::snprintf(name, sizeof(name), "%s absorption %d", kSurfaceNames[surf], k + 1);
      plugin.GetParam(kAbsFirst[surf] + k)->InitDouble(name, room.absorption[surf][k], 0., 1., 0.01, "", 0, "Materials");
    }
  }

  // Microphones (defaults: an ORTF pair)
  const spatial::ArraySettings mics;
  plugin.GetParam(kMicArray)->InitEnum("Mic array", static_cast<int>(mics.type),
                                       { "A/B", "XY", "ORTF", "NOS", "Blumlein", "Decca tree", "Mid-Side" }, 0, "Microphones");
  plugin.GetParam(kMicSpacing)->InitDouble("Mic spacing", mics.spacingM * 100., 0., 300., 0.1, "cm", 0, "Microphones");
  plugin.GetParam(kMicAngle)->InitDouble("Mic angle", mics.angleDeg, 0., 180., 1., "deg", 0, "Microphones", IParam::ShapeLinear(),
                                         IParam::kUnitDegrees);
  plugin.GetParam(kMicPattern)->InitDouble("Mic pattern", mics.pattern, 0., 1., 0.01, "", 0, "Microphones");
  plugin.GetParam(kMicPattern)->SetDisplayFunc([](double value, WDL_String& str) {
    for (const auto& p : spatial::StandardPatterns())
      if (std::abs(value - p.p) < 0.005)
      {
        str.Set(p.name);
        return;
      }
    str.SetFormatted(32, "%.2f", value);
  });
  plugin.GetParam(kMicCentreOffset)->InitDouble("Centre mic forward", mics.centreOffsetM * 100., 0., 300., 1., "cm", 0, "Microphones");
  plugin.GetParam(kMicCentreLevel)->InitDouble("Centre mic level", mics.centreLevelDb, -24., 6., 0.1, "dB", 0, "Microphones");
  plugin.GetParam(kDryMode)->InitEnum("Dry signal", 0, { "Spatialized", "Raw input" }, 0, "Mix");
  // Surround and binaural (M6)
  plugin.GetParam(kOutputFormat)->InitEnum("Output format", 0, { "Stereo", "5.1", "7.1", "Binaural" }, 0, "Microphones");
  plugin.GetParam(kSurFrontSpacing)->InitDouble("Front spacing", mics.frontSpacingM * 100., 0., 400., 1., "cm", 0, "Microphones");
  plugin.GetParam(kSurCentreForward)->InitDouble("Front centre forward", mics.frontCentreM * 100., 0., 300., 1., "cm", 0, "Microphones");
  plugin.GetParam(kSurSideSpacing)->InitDouble("Side spacing", mics.sideSpacingM * 100., 0., 800., 1., "cm", 0, "Microphones");
  plugin.GetParam(kSurRearSpacing)->InitDouble("Rear spacing", mics.rearSpacingM * 100., 0., 800., 1., "cm", 0, "Microphones");
  plugin.GetParam(kSurRearDistance)->InitDouble("Rear distance", mics.rearDistanceM * 100., 0., 1500., 1., "cm", 0, "Microphones");
  plugin.GetParam(kSurRearPattern)->InitDouble("Rear pattern", mics.rearPattern, 0., 1., 0.01, "", 0, "Microphones");
  plugin.GetParam(kSurRearPattern)->SetDisplayFunc([](double value, WDL_String& str) {
    for (const auto& p : spatial::StandardPatterns())
      if (std::abs(value - p.p) < 0.005)
      {
        str.Set(p.name);
        return;
      }
    str.SetFormatted(32, "%.2f", value);
  });
  plugin.GetParam(kSurRearAngle)->InitDouble("Rear angle", mics.rearAngleDeg, 90., 180., 1., "deg", 0, "Microphones",
                                             IParam::ShapeLinear(), IParam::kUnitDegrees);
  plugin.GetParam(kLfeOn)->InitBool("LFE", false, "", 0, "Microphones", "Off", "On");
  plugin.GetParam(kLfeCutoff)->InitDouble("LFE low-pass", 120., 40., 250., 1., "Hz", 0, "Microphones", IParam::ShapeExp(),
                                          IParam::kUnitFrequency);
  plugin.GetParam(kLfeLevel)->InitDouble("LFE level", 0., -24., 12., 0.1, "dB", 0, "Microphones");
  plugin.GetParam(kHeadRadius)->InitDouble("Head radius", mics.headRadiusM * 100., 6., 12., 0.01, "cm", 0, "Microphones");
  plugin.GetParam(kTorsoEcho)->InitBool("Torso echo", mics.torsoEcho, "", 0, "Microphones", "Off", "On");
  plugin.GetParam(kPinna)->InitBool("Pinna echoes", mics.pinna, "", 0, "Microphones", "Off", "On");
  plugin.GetParam(kPinnaSize)->InitPercentage("Pinna size", mics.pinnaSize * 100., 50., 150.);
  plugin.GetParam(kPinnaAmount)->InitPercentage("Pinna amount", mics.pinnaAmount * 100.);

  // Room shapes (M7)
  const acoustics::ShapeSettings shape;
  plugin.GetParam(kRoomShape)->InitEnum("Room shape", 0, { "Shoebox", "Polygon", "Basilica", "Latin cross", "Rotunda" }, 0, "Room");
  plugin.GetParam(kNaveWidth)->InitDouble("Nave width", shape.naveWidth, 2., 40., 0.01, "m", 0, "Room");
  plugin.GetParam(kTranseptWidth)->InitDouble("Transept depth", shape.transeptWidth, 2., 60., 0.01, "m", 0, "Room");
  plugin.GetParam(kRotundaSides)->InitInt("Rotunda sides", shape.rotundaSides, 6, acoustics::kMaxPolygonVertices, "", 0, "Room");
  plugin.GetParam(kVaultRise)->InitDouble("Vault rise", shape.vaultRise, 0., 30., 0.01, "m", 0, "Room");
  plugin.GetParam(kPolyCount)->InitInt("Polygon corners", shape.polygonCount, 3, acoustics::kMaxPolygonVertices, "", 0, "Room");
  for (int i = 0; i < acoustics::kMaxPolygonVertices; i++)
  {
    char name[32];
    std::snprintf(name, sizeof(name), "Corner %d X", i + 1);
    plugin.GetParam(kPolyFirst + 2 * i)->InitDouble(name, shape.polygon[2 * i] * 100., 0., 100., 0.1, "%", 0, "Room");
    std::snprintf(name, sizeof(name), "Corner %d Y", i + 1);
    plugin.GetParam(kPolyFirst + 2 * i + 1)->InitDouble(name, shape.polygon[2 * i + 1] * 100., 0., 100., 0.1, "%", 0, "Room");
  }

  // --- Equalizers (M4) ---
  plugin.GetParam(kBypass)->InitBool("Bypass", false, "", 0, "", "Off", "On");
  plugin.GetParam(kDirectInWet)->InitBool("Direct in wet", false, "", 0, "Mix", "Off", "On");
  for (int e = 0; e < 2; e++)
  {
    const bool wet = e == 1;
    const char* eq = wet ? "Wet EQ" : "Dry EQ";
    for (int b = 0; b < dsp::kEqBands; b++)
    {
      char name[48];
      auto label = [&](const char* field) {
        std::snprintf(name, sizeof(name), "%s %d %s", eq, b + 1, field);
        return name;
      };
      plugin.GetParam(EqParam(wet, b, kEqOn))->InitBool(label("On"), false, "", 0, eq, "Off", "On");
      plugin.GetParam(EqParam(wet, b, kEqType))->InitEnum(label("Type"), 0,
        { "Bell", "Low shelf", "High shelf", "High-pass", "Low-pass", "Notch", "Band-pass", "Tilt" }, 0, eq);
      plugin.GetParam(EqParam(wet, b, kEqFreq))->InitDouble(label("Freq"), dsp::DefaultEqFreq(b), 20., 20000., 1., "Hz", 0, eq,
                                                            IParam::ShapeExp(), IParam::kUnitFrequency);
      plugin.GetParam(EqParam(wet, b, kEqGain))->InitDouble(label("Gain"), 0., -24., 24., 0.1, "dB", 0, eq);
      plugin.GetParam(EqParam(wet, b, kEqQ))->InitDouble(label("Q"), 0.71, 0.1, 18., 0.01, "", 0, eq, IParam::ShapeExp());
      plugin.GetParam(EqParam(wet, b, kEqSlope))->InitEnum(label("Slope"), 0, { "12 dB/oct", "24 dB/oct", "36 dB/oct", "48 dB/oct" }, 0, eq);
    }
  }
}

dsp::EqSettings ReadEqSettings(const iplug::IPluginBase& plugin, bool wet)
{
  dsp::EqSettings s;
  for (int b = 0; b < dsp::kEqBands; b++)
  {
    auto v = [&](int field) { return plugin.GetParam(EqParam(wet, b, field))->Value(); };
    auto& band = s.bands[b];
    band.on = v(kEqOn) > 0.5;
    band.type = static_cast<dsp::EqType>(std::clamp(static_cast<int>(v(kEqType) + 0.5), 0, dsp::kNumEqTypes - 1));
    band.freqHz = v(kEqFreq);
    band.gainDb = v(kEqGain);
    band.q = v(kEqQ);
    band.slope = std::clamp(static_cast<int>(v(kEqSlope) + 0.5), 0, 3);
  }
  return s;
}

} // namespace vr

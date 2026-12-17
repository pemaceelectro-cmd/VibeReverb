// VibeReverb - factory presets (docs/ARCHITECTURE.md, section 10).
//
// Each space comes in three tones: Neutral, Warm and Bright. A preset sets the
// room, the materials, the positions, the pre-delay and the decay (Hybrid mode:
// the room's RT60 times a trim per band; the trims give the tone). It leaves the
// input, output, dry and wet levels and the engine quality settings alone, so
// that browsing presets does not change the mix or the CPU load.
#pragma once

#include "acoustics/Materials.h"
#include "acoustics/Room.h"
#include "dsp/DecayBands.h"
#include "state/Parameters.h"

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace vr {

struct FactorySpace
{
  const char* name;
  double w, l, h;              // room (m)
  int material[3];             // walls, ceiling, floor (MaterialLibrary() indices)
  double srcX, srcY, srcZ, srcWidth;
  double lisX, lisY, lisZ;
  double preDelayMs;
};

/** The spaces, from small to large. Materials: see acoustics::MaterialLibrary(). */
inline const std::array<FactorySpace, 7>& FactorySpaces()
{
  static const std::array<FactorySpace, 7> spaces {{
    // name            w     l     h     walls ceil floor  source                 listener          pre-delay
    { "Room",          5.,   6.,   2.8, { 3,   4,  11 },   2.5,  1.5, 1.4, 1.0,   2.5,  4.2, 1.2,    0. },
    { "Studio",        8.,  10.,   3.5, { 7,  13,   8 },   4.0,  2.5, 1.5, 1.5,   4.0,  6.5, 1.2,    3. },
    { "Stage",        15.,  12.,   9.,  { 7,  13,   8 },   7.5,  3.0, 1.6, 3.0,   7.5,  8.5, 1.5,    8. },
    { "Chamber hall", 14.,  24.,  10.,  { 3,   7,  14 },   7.0,  4.0, 1.6, 3.0,   7.0, 15.0, 1.2,   12. },
    { "Hall",         25.,  40.,  16.,  { 3,   7,  14 },  12.5,  6.0, 1.6, 6.0,  12.5, 24.0, 1.2,   20. },
    { "Church",       14.,  35.,  15.,  { 5,   7,  10 },   7.0,  5.0, 1.8, 3.0,   7.0, 22.0, 1.2,   15. },
    { "Cathedral",    35., 100.,  30.,  { 5,   7,  10 },  17.5, 12.0, 2.0, 6.0,  17.5, 55.0, 1.2,   25. },
  }};
  return spaces;
}

constexpr int kNumTones = 3;
constexpr const char* kToneNames[kNumTones] = { "Neutral", "Warm", "Bright" };

/** Decay trims of each tone at the default bands (63 Hz ... 10 kHz). */
inline const dsp::BandArray& ToneTrims(int tone)
{
  static const dsp::BandArray trims[kNumTones] = {
    { 1.0,  1.0,  1.0,  1.0,  1.0,  1.0, 1.0, 1.0,  1.0,  1.0,  1.0,  1.0 },  // Neutral
    { 1.4,  1.35, 1.3,  1.22, 1.15, 1.08, 1.0, 0.95, 0.9,  0.85, 0.8,  0.75 }, // Warm: longer lows, darker top
    { 0.9,  0.9,  0.92, 0.95, 0.98, 1.0, 1.0, 1.08, 1.15, 1.25, 1.35, 1.45 }, // Bright: longer highs
  };
  return trims[tone];
}

constexpr int kNumFactoryPresets = 7 * kNumTones;

/** Display name of a preset: "Hall (Warm)". */
inline std::string FactoryPresetName(int index)
{
  return std::string(FactorySpaces()[index / kNumTones].name) + " (" + kToneNames[index % kNumTones] + ")";
}

/** The parameter values set by a preset, as (parameter index, value) pairs. */
inline std::vector<std::pair<int, double>> FactoryPresetValues(int index)
{
  const FactorySpace& s = FactorySpaces()[index / kNumTones];
  const dsp::BandArray& trims = ToneTrims(index % kNumTones);
  const dsp::BandArray freqs = dsp::DefaultBandFreqs();

  std::vector<std::pair<int, double>> v = {
    { kDecayMode, 2. /* Hybrid */ }, { kRt60Formula, 0. /* Eyring */ },
    { kDecay, 1. }, { kSize, 1. },
    { kRoomWidth, s.w }, { kRoomLength, s.l }, { kRoomHeight, s.h },
    { kTemperature, 20. }, { kHumidity, 50. },
    { kSourceX, s.srcX }, { kSourceY, s.srcY }, { kSourceZ, s.srcZ }, { kSourceWidth, s.srcWidth },
    { kListenerX, s.lisX }, { kListenerY, s.lisY }, { kListenerZ, s.lisZ }, { kListenerYaw, 0. },
    { kPreDelay, s.preDelayMs }, { kEarlyLevel, 0. }, { kLateLevel, 0. },
  };
  for (int k = 0; k < dsp::kNumDecayBands; k++)
  {
    v.push_back({ kBandFreqFirst + k, freqs[k] });
    v.push_back({ kTrimFirst + k, trims[k] });
    for (int surf = 0; surf < 3; surf++)
      v.push_back({ kAbsFirst[surf] + k, acoustics::MaterialAbsorptionAt(acoustics::MaterialLibrary()[s.material[surf]], freqs[k]) });
  }
  return v;
}

} // namespace vr

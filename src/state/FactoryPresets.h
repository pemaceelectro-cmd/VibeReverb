// VibeReverb - factory presets (docs/ARCHITECTURE.md, section 10).
//
// Each space comes in three tones: Neutral, Warm and Bright. A preset sets the
// room, the materials, the positions, the pre-delay and the decay (Hybrid mode:
// the room's RT60 times a trim per band; the trims give the tone). It leaves the
// input, output, dry and wet levels and the engine quality settings alone, so
// that browsing presets does not change the mix or the CPU load.
#pragma once

#include "acoustics/Materials.h"
#include "dsp/ReverbEngine.h"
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
  // Room shape (M8 church presets); the first spaces are shoeboxes.
  acoustics::RoomShape shape = acoustics::RoomShape::Shoebox;
  double naveWidth = 10., transeptWidth = 10.;
  int sides = 12;
  double vaultRise = 0.;
};

/** The spaces, from small to large. Materials: see acoustics::MaterialLibrary(). */
inline const std::array<FactorySpace, 10>& FactorySpaces()
{
  using RS = acoustics::RoomShape;
  static const std::array<FactorySpace, 10> spaces {{
    // Dimensions and target decay times from published data (docs/ARCHITECTURE.md, 15.1):
    //   Room:         furnished living room, about 0.5 s (Perkin; BRE; Korean field study 0.48 s)
    //   Studio:       live room, 0.4-0.6 s at 500 Hz
    //   Stage:        large scoring stage / orchestral studio, about 1.2-1.4 s
    //   Chamber hall: Wigmore Hall, London: 22.9 x 12.3 m, 2,870 m3, about 1.5 s occupied
    //   Hall:         Musikverein, Vienna: 48.9 x 19.1 x 17.75 m, about 2.0 s occupied
    //   Church:       stone church of about 7,000 m3, 3-4 s (35-church surveys; Cistercian abbeys)
    //   Cathedral:    about 100,000 m3, 5.7 s mid (St John Lateran, 120,000 m3); bass about
    //                 twice the 4 kHz value (Murcia: 4.5 s at 125 Hz, 2.3 s at 4 kHz)
    //   Basilica:     three-aisled basilica with an apse, colonnaded aisles (open arcades), a coffered
    //                 wooden ceiling and a marble floor, on the
    //                 lines of the Roman papal basilicas (Martellotta, JSV 2016, ISO 3382-1,
    //                 empty: mid RT about 4 to 7 s; Saint Paul Outside the Walls 7.1 s)
    //   Baroque church: Latin cross with a barrel-vaulted nave and transept, plastered masonry
    //                 walls, a light vault of plaster on lath or reeds (modelled as plaster board,
    //                 which absorbs some bass) and pews (Alberdi et al., Acoustics 2024, 66 Baroque churches: long decays,
    //                 about 3 to 5 s in churches of this size)
    //   Rotunda:      the Pantheon, Rome: 43.3 m diameter, walls about 21.7 m and a dome of the same
    //                 rise, marble and concrete; no published ISO 3382 measurement was found, so the
    //                 decay is the room model's (Eyring with the oculus ignored)
    // name            w      l      h      walls ceil floor  source                  listener          pre-delay
    { "Room",          5.,    6.,    2.6, {  4,   3,  20 },    2.5,  1.5, 1.2, 1.0,    2.5,  4.2, 1.2,    0. },
    { "Studio",        8.,   10.,    3.5, { 17,   7,  11 },    4.0,  3.0, 1.5, 1.5,    4.0,  6.5, 1.5,    3. },
    { "Stage",        20.,   28.,   12.,  { 17,  13,   8 },   10.0,  6.0, 1.6, 4.0,   10.0, 14.0, 3.0,    8. },
    { "Chamber hall", 12.3,  22.9,  10.2, {  4,   3,  21 },    6.15, 3.5, 1.5, 3.0,    6.15, 13.0, 1.2,  10. },
    { "Hall",         19.1,  48.9,  17.75,{ 16,   3,  14 },    9.55, 6.0, 1.6, 8.0,    9.55, 24.0, 1.2,  15. },
    { "Church",       14.,   35.,   15.,  {  5,   7,  18 },    7.0,  5.0, 1.8, 3.0,    7.0, 22.0, 1.2,   15. },
    { "Cathedral",    35.,  100.,   30.,  { 19,   5,   5 },   17.5, 12.0, 2.0, 6.0,   17.5, 55.0, 1.2,   25. },
    // church templates: shape, nave width, transept depth, rotunda sides, vault rise
    { "Basilica",     30.,   70.,   18.,  { 19,   7,   6 },   15.0,  9.0, 1.8, 4.0,   15.0, 40.0, 1.2,   20.,
                      RS::Basilica,   14., 10., 12, 6.  },
    { "Baroque church", 34., 60.,   16.,  {  3,   4,  18 },   17.0,  8.0, 1.8, 3.0,   17.0, 38.0, 1.2,   18.,
                      RS::LatinCross, 14., 14., 12, 7.  },
    { "Rotunda",      43.3,  43.3,  21.7, { 19,   0,   6 },   21.65, 12.0, 1.6, 2.0,  21.65, 28.0, 1.6,  20.,
                      RS::Rotunda,    14., 10., 16, 21.65 },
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

constexpr int kNumFactoryPresets = 10 * kNumTones;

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
    { kDecay, 1. }, { kSize, 1. }, { kRoomShape, static_cast<double>(s.shape) },
    { kNaveWidth, s.naveWidth }, { kTranseptWidth, s.transeptWidth }, { kRotundaSides, static_cast<double>(s.sides) },
    { kVaultRise, s.vaultRise },
    { kRoomWidth, s.w }, { kRoomLength, s.l }, { kRoomHeight, s.h },
    { kTemperature, 20. }, { kHumidity, 50. },
    { kSourceX, s.srcX }, { kSourceY, s.srcY }, { kSourceZ, s.srcZ }, { kSourceWidth, s.srcWidth },
    { kListenerX, s.lisX }, { kListenerY, s.lisY }, { kListenerZ, s.lisZ }, { kListenerYaw, 0. },
    { kSourceYaw, 0. }, { kSourceDirectivity, 0. },
    { kPreDelay, s.preDelayMs }, { kEarlyLevel, 0. }, { kLateLevel, 0. },
    { kScattering, 100. * dsp::ReverbSettings().scattering }, { kDiffuseLevel, 0. },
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

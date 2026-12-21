// VibeReverb - parameter table.
//
// Parameter IDs are part of the saved state of every host session.
// RULE: new parameters are only ever APPENDED before kNumParams.
// Never reorder, remove or reuse an ID (see docs/ARCHITECTURE.md, section 8.1).
#pragma once

#include "dsp/DecayBands.h"

#include <algorithm>
#include <cmath>
#include "acoustics/Polygon.h"
#include "dsp/ParametricEq.h"

namespace iplug { class IPluginBase; }

namespace vr {

/** Fields of an EQ band, in parameter order. */
enum EEqField { kEqOn = 0, kEqType, kEqFreq, kEqGain, kEqQ, kEqSlope, kEqFields };

enum EParams
{
  // --- Global (M0) ---
  kInputGain = 0,   // dB, applied before everything
  kOutputGain,      // dB, applied after the dry/wet sum
  kMix,             // %, dry/wet balance: 0 = dry only, 100 = reverb only (constant power).
                    //    Until state version 3 this slot was "Dry" (dB).
  kUnused1,         // until state version 3: "Wet" (dB). Kept so that later indices do not move.
  kPreDelay,        // ms, extra delay before early reflections and the tail
  kDecay,           // global decay-time multiplier (x)
  kSize,            // global room-size multiplier (x)
  kWidth,           // %, stereo width of the wet signal
  kSpatialization,  // %, 0 = normalized latency/level, 100 = fully spatialized

  // --- Late reverb engine (M1) ---
  kFdnOrder,        // enum: 4, 8, 12, 16, 24, 32 delay lines
  kFdnMatrix,       // enum: Householder, Nested Householder
  kDiffusion,       // %, input diffusion
  kModRate,         // Hz, delay modulation rate
  kModDepth,        // ms, delay modulation depth

  // --- Decay bands (M1): 12 band frequencies, then 12 RT60 values ---
  kBandFreqFirst,
  kRt60First = kBandFreqFirst + dsp::kNumDecayBands,

  // --- Room, positions, decay mode and early reflections (M2) ---
  kDecayMode = kRt60First + dsp::kNumDecayBands, // enum: Physical, Manual, Hybrid
  kRt60Formula,     // enum: Eyring, Sabine
  kRoomWidth,       // m
  kRoomLength,      // m
  kRoomHeight,      // m
  kTemperature,     // degrees C
  kHumidity,        // % relative humidity
  kSourceX,         // m, across the width
  kSourceY,         // m, along the length (0 = front)
  kSourceZ,         // m, height
  kSourceWidth,     // m, distance between the left and right sources
  kListenerX,       // m
  kListenerY,       // m
  kListenerZ,       // m
  kListenerYaw,     // degrees, 0 = facing the front, positive = to the right
  kEarlyLevel,      // dB, early reflections
  kLateLevel,       // dB, late reverb
  kTrimFirst,       // 12 hybrid-mode trims (x)
  kAbsWallsFirst = kTrimFirst + dsp::kNumDecayBands,      // 12 absorption coefficients
  kAbsCeilingFirst = kAbsWallsFirst + dsp::kNumDecayBands,
  kAbsFloorFirst = kAbsCeilingFirst + dsp::kNumDecayBands,

  // --- Microphones and dry signal (M3) ---
  kMicArray = kAbsFloorFirst + dsp::kNumDecayBands, // enum: A/B, XY, ORTF, NOS, Blumlein, Decca tree, Mid-Side
  kMicSpacing,      // cm, between the left and right capsules
  kMicAngle,        // degrees, between the left and right capsule axes
  kMicPattern,      // polar pattern p: 1 omni ... 0.5 cardioid ... 0 figure-8
  kMicCentreOffset, // cm, Decca tree centre capsule in front of the pair
  kMicCentreLevel,  // dB, Decca tree centre capsule in L and R
  kDryMode,         // enum: Spatialized, Raw input

  // --- Equalizers and mix (M4) ---
  kDirectInWet,     // bool: the spatialized direct sound is also sent through the Wet path
  // Dry EQ then Wet EQ: 12 bands x kEqFields (On, Type, Freq, Gain, Q, Slope).
  kDryEqFirst,
  kWetEqFirst = kDryEqFirst + 12 * 6,

  // --- Header (M5) ---
  kBypass = kWetEqFirst + 12 * 6, // bool: the input passes unprocessed (crossfaded)

  // --- Surround and binaural (M6) ---
  kOutputFormat,      // enum: Stereo, 5.1, 7.1, Binaural
  kSurFrontSpacing,   // cm, front L to R (omnis)
  kSurCentreForward,  // cm, centre capsule in front of the L-R line
  kSurSideSpacing,    // cm, 7.1 side pair
  kSurRearSpacing,    // cm, rear pair
  kSurRearDistance,   // cm, rear pair behind the L-R line
  kSurRearPattern,    // pattern p of the side and rear capsules
  kSurRearAngle,      // degrees, rear capsule axes from the front
  kLfeOn,             // bool
  kLfeCutoff,         // Hz
  kLfeLevel,          // dB
  kHeadRadius,        // cm
  kTorsoEcho,         // bool
  kPinna,             // bool
  kPinnaSize,         // %
  kPinnaAmount,       // %

  // --- Room shapes (M7) ---
  kRoomShape,         // enum: Shoebox, Polygon, Basilica, Latin cross, Rotunda
  kNaveWidth,         // m, basilica apse and vault span, cross nave
  kTranseptWidth,     // m, cross: depth of the transept arms
  kRotundaSides,      // int, 6 to 16
  kVaultRise,         // m, crown above the walls (templates)
  kPolyCount,         // int, 3 to 16 corners of the free polygon
  kPolyFirst,         // 16 x (X, Y) in % of the width and the length

  // --- Time-varying feedback matrix (1.1) ---
  kMatrixMod = kPolyFirst + 2 * acoustics::kMaxPolygonVertices, // %, rotation depth (100 % = Fdn::kMaxMatrixModRad)
  kMatrixRate,        // Hz, rotation rate
  kLineDiffusion,     // %, all-pass gain in each FDN line (100 % = Fdn::kMaxLineAllpassGain)

  // --- Source orientation (1.2) ---
  kSourceYaw,         // degrees, 0 = facing the back of the room, positive = turned clockwise (seen from above)
  kSourceDirectivity, // %, 0 = omnidirectional, 100 = cardioid

  // --- Early diffuse field (1.3) ---
  kScattering,        // %, scattering coefficient of the surfaces (0 = no early diffuse field)
  kDiffuseLevel,      // dB, early diffuse field

  kNumParams
};

/** Parameter of a field of an EQ band (wet: Wet EQ, else Dry EQ). */
inline int EqParam(bool wet, int band, int field) { return (wet ? kWetEqFirst : kDryEqFirst) + band * kEqFields + field; }

/** First absorption parameter of each surface class (walls, ceiling, floor). */
inline constexpr int kAbsFirst[3] = { kAbsWallsFirst, kAbsCeilingFirst, kAbsFloorFirst };

/** FDN orders offered by kFdnOrder, in menu order. */
inline constexpr int kFdnOrderValues[] = { 4, 8, 12, 16, 24, 32 };

/** Version of the state chunk written by SerializeState(). Increment when the layout changes. */
constexpr int kStateVersion = 3; // 2: A/B slots after the parameters; 3: Mix replaces Dry and Wet

/** Default of the Mix parameter (%). */
constexpr double kDefaultMixPct = 25.;

/** Dry and wet gains of a Mix value in % (constant power: both -3 dB at 50 %). */
inline void MixGains(double mixPct, double& dry, double& wet)
{
  const double a = std::clamp(mixPct, 0., 100.) / 100. * 1.5707963267948966;
  dry = std::cos(a);
  wet = std::sin(a);
  if (mixPct >= 100.) dry = 0.; // exact silence at the ends
  if (mixPct <= 0.) wet = 0.;
}

/** The Mix value (%) closest to former Dry and Wet levels in dB (-70 dB or less = off), for old states. */
inline double MixFromDryWetDb(double dryDb, double wetDb)
{
  const double d = dryDb <= -69.95 ? 0. : std::pow(10., dryDb / 20.);
  const double w = wetDb <= -69.95 ? 0. : std::pow(10., wetDb / 20.);
  if (d <= 0. && w <= 0.)
    return kDefaultMixPct;
  return std::atan2(w, d) / 1.5707963267948966 * 100.;
}

/** Declares every parameter: name, range, default, unit and display shape. */
void InitParameters(iplug::IPluginBase& plugin);

/** Reads the 72 parameters of the Dry or Wet equalizer. */
dsp::EqSettings ReadEqSettings(const iplug::IPluginBase& plugin, bool wet);

} // namespace vr

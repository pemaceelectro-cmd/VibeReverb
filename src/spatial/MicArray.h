// VibeReverb - microphone capsules, arrays and output formats (docs/ARCHITECTURE.md, section 6).
//
// A capsule has a position, a pointing direction and a first-order polar pattern
//     g(theta) = p + (1 - p) cos(theta)    (1 omni, 0.5 cardioid, 0 figure-8).
// An array is up to kMaxCapsules capsules placed around the listening point, and
// a mixing matrix from the capsules to the stereo outputs:
//   * pairs (A/B, XY, ORTF, NOS, Blumlein): left capsule -> L, right capsule -> R;
//   * Decca tree: a pair plus a centre capsule placed forward, fed to L and R;
//   * Mid-Side: a forward "mid" capsule and a sideways figure-8, decoded as
//     L = M + S and R = M - S.
// Every source (direct sound, image sources) reaches each capsule with its own
// delay and its own pattern gain; the late reverb reaches each capsule as a
// diffuse field whose coherence between capsules follows the array (see
// DiffuseCoherence below).
//
// Output formats (M6):
//   * Stereo: the arrays above, outputs L R.
//   * 5.1: surround tree. A Decca tree of omnis at the front (L, R, C) and a
//     pair of cardioids facing the back of the room (Ls, Rs). Outputs
//     L R C LFE Ls Rs (the LFE is derived from the other channels by the plug-in).
//   * 7.1: the 5.1 tree plus a side pair facing left and right. Outputs
//     L R C LFE Lrs Rrs Lss Rss (rear pair, then side pair: the VST3 / WAV order).
//   * Binaural: a spherical head (section 6.4). Each ear is two "capsules" at
//     the centre of the head: the low-frequency part and the high-frequency part
//     of the Brown and Duda (1998) head-shadow filter
//         H(w, theta) = (1 + j alpha(theta) w / 2w0) / (1 + j w / 2w0),  w0 = c / a,
//     which is linear in alpha: H = LP(w) + alpha(theta) HP(w), with LP and HP
//     complementary one-pole filters. A source reaches the low part with gain 1
//     and the high part with gain alpha(theta), so a single pair of filters per
//     ear gives every image source its own head shadow. The ear delay follows
//     the spherical-head model (Woodworth): the path is longer by a(theta - pi/2)
//     around the head, shorter by a cos(theta) on the near side.
//
// Pure geometry, independent of iPlug2 and of the audio thread.
#pragma once

#include "acoustics/Vec3.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace vr::spatial {

using acoustics::Vec3;

namespace detail { constexpr double kPi = 3.14159265358979323846; }

/** Head-shadow coefficient alpha(theta) of Brown and Duda (1998), theta = angle from the ear axis (radians). */
inline double HeadShadowAlpha(double theta)
{
  constexpr double kAlphaMin = 0.1, kThetaMin = 150. * detail::kPi / 180.;
  return (1. + 0.5 * kAlphaMin) + (1. - 0.5 * kAlphaMin) * std::cos(theta / kThetaMin * detail::kPi);
}

/** Extra path to an ear (metres) on a sphere of radius a, theta = angle from the ear axis (Woodworth). */
inline double EarPathOffset(double theta, double a)
{
  return theta < 0.5 * detail::kPi ? -a * std::cos(theta) : a * (theta - 0.5 * detail::kPi);
}

/**
 * A microphone capsule: position, pointing direction (unit vector) and polar pattern.
 * A binaural "ear" capsule sits at the centre of the head, its axis pointing at the ear.
 */
struct Capsule
{
  enum class Kind { Mic, EarLow, EarHigh };

  Vec3 position;
  Vec3 axis { 0., -1., 0. };
  double pattern = 0.5; // p: 1 omni, 0.7 wide cardioid, 0.5 cardioid, 0.37 super, 0.25 hyper, 0 figure-8
  Kind kind = Kind::Mic;
  double headRadius = 0.0875; // ears only (m)

  bool IsEar() const { return kind != Kind::Mic; }

  /** Angle (radians) between the axis and a unit direction. */
  double AngleTo(const Vec3& dir) const { return std::acos(std::clamp(axis.Dot(dir), -1., 1.)); }

  /** Gain for sound arriving from a direction (unit vector pointing from the capsule to the source). */
  double GainFor(const Vec3& arrivalDirection) const
  {
    switch (kind)
    {
      case Kind::EarLow: return 1.;
      case Kind::EarHigh: return HeadShadowAlpha(AngleTo(arrivalDirection));
      default: return pattern + (1. - pattern) * axis.Dot(arrivalDirection);
    }
  }

  /** Path length (m) from a point at `distance` in `direction` (unit vector) to this capsule. */
  double PathFrom(double distance, const Vec3& direction) const
  {
    return IsEar() ? std::max(0., distance + EarPathOffset(AngleTo(direction), headRadius)) : distance;
  }

  /** Share of a diffuse field's energy picked up by this pattern (1 for omni, 1/3 for cardioid). */
  double DiffuseEnergy() const { return IsEar() ? 1. : pattern * pattern + (1. - pattern) * (1. - pattern) / 3.; }
};

enum class OutputFormat
{
  Stereo = 0,
  Surround51,
  Surround71,
  Binaural
};
constexpr int kNumOutputFormats = 4;

/** Number of output channels of a format (5.1 counts its LFE channel). */
inline int FormatChannels(OutputFormat f)
{
  switch (f)
  {
    case OutputFormat::Surround51: return 6;
    case OutputFormat::Surround71: return 8;
    default: return 2;
  }
}

/** Output channel indices (VST3 / WAV order). */
enum EOutputChannel { kChL = 0, kChR, kChC, kChLfe, kChLs, kChRs, kChLss, kChRss };

enum class ArrayType
{
  AB = 0,
  XY,
  ORTF,
  NOS,
  Blumlein,
  Decca,
  MidSide
};
constexpr int kNumArrayTypes = 7;

/** Defaults loaded when an array is chosen (all editable afterwards). */
struct ArrayDefaults
{
  const char* name;
  const char* description;
  double spacingCm;
  double angleDeg; // angle between the left and right capsule axes
  double pattern;
};

inline const ArrayDefaults& GetArrayDefaults(ArrayType type)
{
  static const ArrayDefaults defaults[kNumArrayTypes] = {
    { "A/B", "Two spaced omnis: spacious, with a soft centre", 60., 0., 1. },
    { "XY", "Two coincident cardioids at 90 degrees: precise and mono-compatible", 0., 90., 0.5 },
    { "ORTF", "Two cardioids 17 cm apart at 110 degrees: natural image with some air", 17., 110., 0.5 },
    { "NOS", "Two cardioids 30 cm apart at 90 degrees: a little wider than ORTF", 30., 90., 0.5 },
    { "Blumlein", "Two crossed figure-8s at 90 degrees: front and back, very natural room", 0., 90., 0. },
    { "Decca tree", "Three omnis, the centre one forward: wide and solid, the orchestral classic", 200., 0., 1. },
    { "Mid-Side", "A forward mid capsule and a sideways figure-8, decoded to left and right", 0., 0., 0.5 },
  };
  return defaults[std::clamp(static_cast<int>(type), 0, kNumArrayTypes - 1)];
}

/** The standard patterns, for menus and display. */
struct PatternName
{
  const char* name;
  double p;
};
inline const std::array<PatternName, 6>& StandardPatterns()
{
  static const std::array<PatternName, 6> patterns {{
    { "Omni", 1. }, { "Wide cardioid", 0.7 }, { "Cardioid", 0.5 },
    { "Supercardioid", 0.37 }, { "Hypercardioid", 0.25 }, { "Figure-8", 0. },
  }};
  return patterns;
}

struct ArraySettings
{
  OutputFormat format = OutputFormat::Stereo;

  // Stereo arrays
  ArrayType type = ArrayType::ORTF;
  double spacingM = 0.17;      // distance between the left and right capsules
  double angleDeg = 110.;      // angle between the left and right capsule axes
  double pattern = 0.5;        // pattern of every capsule (the mid capsule for Mid-Side)
  double centreOffsetM = 1.5;  // Decca tree: centre capsule distance in front of the pair
  double centreLevelDb = -3.;  // Decca tree: centre capsule level in L and R

  // Surround tree (5.1, 7.1): omnis at the front, directional pairs at the sides and rear.
  double frontSpacingM = 2.;   // L to R
  double frontCentreM = 1.5;   // centre capsule in front of the L-R line
  double sideSpacingM = 3.2;   // 7.1: Lss to Rss
  double rearSpacingM = 2.4;   // Ls to Rs (5.1), Lrs to Rrs (7.1)
  double rearDistanceM = 3.;   // rear pair behind the L-R line (the side pair is half-way)
  double rearPattern = 0.5;    // pattern of the side and rear capsules
  double rearAngleDeg = 150.;  // rear capsule axes from the front (the side axes are at 90)

  // Binaural head (section 6.4)
  double headRadiusM = 0.0875;
  bool torsoEcho = true;
  bool pinna = false;
  double pinnaSize = 1.;       // scales every pinna delay
  double pinnaAmount = 0.5;    // scales every pinna echo
};

constexpr int kMaxCapsules = 7; // 7.1 surround tree
constexpr int kNumOutputs = 8;  // 7.1

struct MicArray
{
  OutputFormat format = OutputFormat::Stereo;
  int count = 2;
  std::array<Capsule, kMaxCapsules> caps {};
  double mix[kNumOutputs][kMaxCapsules] {};   // gain of each capsule in each output
  double mixLp[kNumOutputs][kMaxCapsules] {}; // gain of each capsule into the output's head-shadow low-pass
  std::array<const char*, kMaxCapsules> labels { "L", "R", "", "", "", "", "" };

  // Late field: the decorrelated diffuse signals ("late channels") and which one
  // each capsule receives. Every capsule has its own, except the two parts of a
  // binaural ear, which share the ear's signal.
  int lateCount = 2;
  std::array<int, kMaxCapsules> lateOf { 0, 1, 2, 3, 4, 5, 6 };
  std::array<Capsule, kMaxCapsules> lateCaps {}; // a capsule standing for each late channel (coherence)
};

/** Builds a stereo array around a listening point, turned by yawDeg (0 = facing the front of the room). */
inline MicArray MakeStereoArray(const ArraySettings& s, const Vec3& listener, double yawDeg)
{
  MicArray a;
  const Vec3 left = acoustics::HeadingVector(yawDeg - 90.);
  const Vec3 front = acoustics::HeadingVector(yawDeg);
  const double p = std::clamp(s.pattern, 0., 1.);
  const double halfSpacing = 0.5 * std::max(0., s.spacingM);
  const double halfAngle = 0.5 * std::clamp(s.angleDeg, 0., 180.);

  if (s.type == ArrayType::MidSide)
  {
    a.count = 2;
    a.caps[0] = { listener, front, p };
    a.caps[1] = { listener, left, 0. };
    a.mix[0][0] = 1.; a.mix[1][0] = 1.;  // L = M + S
    a.mix[0][1] = 1.; a.mix[1][1] = -1.; // R = M - S
    a.labels = { "M", "S", "", "", "", "", "" };
    return a;
  }

  a.count = 2;
  a.caps[0] = { listener + left * halfSpacing, acoustics::HeadingVector(yawDeg - halfAngle), p };
  a.caps[1] = { listener - left * halfSpacing, acoustics::HeadingVector(yawDeg + halfAngle), p };
  a.mix[0][0] = 1.;
  a.mix[1][1] = 1.;

  if (s.type == ArrayType::Decca)
  {
    a.count = 3;
    a.caps[2] = { listener + front * std::max(0., s.centreOffsetM), front, p };
    const double g = std::pow(10., s.centreLevelDb / 20.);
    a.mix[0][2] = g;
    a.mix[1][2] = g;
    a.labels = { "L", "R", "C", "", "", "", "" };
  }
  return a;
}

/** Surround tree (5.1 or 7.1) around a listening point. */
inline MicArray MakeSurroundArray(const ArraySettings& s, const Vec3& listener, double yawDeg, bool sevenOne)
{
  MicArray a;
  a.format = sevenOne ? OutputFormat::Surround71 : OutputFormat::Surround51;
  const Vec3 left = acoustics::HeadingVector(yawDeg - 90.);
  const Vec3 front = acoustics::HeadingVector(yawDeg);
  const double p = std::clamp(s.rearPattern, 0., 1.);
  const double halfFront = 0.5 * std::max(0., s.frontSpacingM);
  const double halfRear = 0.5 * std::max(0., s.rearSpacingM);
  const double halfSide = 0.5 * std::max(0., s.sideSpacingM);
  const double back = std::max(0., s.rearDistanceM);
  const double rearAngle = std::clamp(s.rearAngleDeg, 90., 180.);

  // Front: a Decca tree of omnis (the centre feeds the centre channel only).
  a.caps[0] = { listener + left * halfFront, front, 1. };
  a.caps[1] = { listener - left * halfFront, front, 1. };
  a.caps[2] = { listener + front * std::max(0., s.frontCentreM), front, 1. };
  a.mix[kChL][0] = 1.;
  a.mix[kChR][1] = 1.;
  a.mix[kChC][2] = 1.;
  // Rear: directional capsules facing the back corners.
  a.caps[3] = { listener - front * back + left * halfRear, acoustics::HeadingVector(yawDeg - rearAngle), p };
  a.caps[4] = { listener - front * back - left * halfRear, acoustics::HeadingVector(yawDeg + rearAngle), p };
  a.mix[kChLs][3] = 1.;
  a.mix[kChRs][4] = 1.;
  a.count = 5;
  a.labels = { "L", "R", "C", "Ls", "Rs", "", "" };
  if (sevenOne)
  {
    // Side pair half-way back, facing left and right; the rear pair feeds Lrs/Rrs.
    a.caps[5] = { listener - front * (0.5 * back) + left * halfSide, left, p };
    a.caps[6] = { listener - front * (0.5 * back) - left * halfSide, left * -1., p };
    a.mix[kChLss][5] = 1.;
    a.mix[kChRss][6] = 1.;
    a.count = 7;
    a.labels = { "L", "R", "C", "Lrs", "Rrs", "Lss", "Rss" };
  }
  return a;
}

/** Ear direction of a head facing yawDeg: Brown and Duda place the ear canals at +/-100 degrees. */
constexpr double kEarAzimuthDeg = 100.;

/** Binaural head at a listening point: two capsules per ear (low and high part of the head shadow). */
inline MicArray MakeBinauralArray(const ArraySettings& s, const Vec3& listener, double yawDeg)
{
  MicArray a;
  a.format = OutputFormat::Binaural;
  const double r = std::clamp(s.headRadiusM, 0.05, 0.15);
  const Vec3 earL = acoustics::HeadingVector(yawDeg - kEarAzimuthDeg);
  const Vec3 earR = acoustics::HeadingVector(yawDeg + kEarAzimuthDeg);
  a.caps[0] = { listener, earL, 1., Capsule::Kind::EarLow, r };
  a.caps[1] = { listener, earL, 1., Capsule::Kind::EarHigh, r };
  a.caps[2] = { listener, earR, 1., Capsule::Kind::EarLow, r };
  a.caps[3] = { listener, earR, 1., Capsule::Kind::EarHigh, r };
  a.count = 4;
  // Ear signal = LP(low part) + HP(high part) = high + LP(low - high).
  for (int ear = 0; ear < 2; ear++)
  {
    a.mix[ear][2 * ear + 1] = 1.;
    a.mixLp[ear][2 * ear] = 1.;
    a.mixLp[ear][2 * ear + 1] = -1.;
  }
  a.labels = { "L", "L", "R", "R", "", "", "" };
  // Late field: one diffuse signal per ear, the same in both parts (flat response);
  // its coherence is that of two points a head apart (see DiffuseCoherence).
  a.lateCount = 2;
  a.lateOf = { 0, 0, 1, 1, 0, 0, 0 };
  a.lateCaps[0] = { listener + earL * r, earL, 1. };
  a.lateCaps[1] = { listener + earR * r, earR, 1. };
  return a;
}

/** Builds the array of the chosen output format. */
inline MicArray MakeMicArray(const ArraySettings& s, const Vec3& listener, double yawDeg)
{
  MicArray a;
  switch (s.format)
  {
    case OutputFormat::Surround51: a = MakeSurroundArray(s, listener, yawDeg, false); break;
    case OutputFormat::Surround71: a = MakeSurroundArray(s, listener, yawDeg, true); break;
    case OutputFormat::Binaural: return MakeBinauralArray(s, listener, yawDeg);
    default: a = MakeStereoArray(s, listener, yawDeg); break;
  }
  a.lateCount = a.count;
  for (int k = 0; k < kMaxCapsules; k++)
  {
    a.lateOf[k] = k;
    a.lateCaps[k] = a.caps[k];
  }
  return a;
}

/**
 * Coherence between two capsules in a diffuse field, at frequency f.
 * Coincident first-order capsules: (pa pb + (1 - pa)(1 - pb) cos(alpha) / 3) / sqrt(Ea Eb),
 * alpha being the angle between their axes. Spaced capsules: the classic diffuse-field
 * coherence of two omnis, sin(kd) / (kd) (Cook et al., 1955), applied as a factor
 * to the coincident value (an approximation for spaced directional capsules).
 */
inline double DiffuseCoherence(const Capsule& a, const Capsule& b, double freqHz, double speedOfSound)
{
  const double num = a.pattern * b.pattern + (1. - a.pattern) * (1. - b.pattern) * a.axis.Dot(b.axis) / 3.;
  const double coincident = num / std::sqrt(a.DiffuseEnergy() * b.DiffuseEnergy());
  const double kd = 2. * detail::kPi * freqHz / speedOfSound * (a.position - b.position).Length();
  const double spaced = kd < 1e-6 ? 1. : std::sin(kd) / kd;
  return std::clamp(coincident * spaced, -1., 1.);
}

} // namespace vr::spatial

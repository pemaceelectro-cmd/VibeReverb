// VibeReverb - microphone capsules and stereo arrays (docs/ARCHITECTURE.md, section 6).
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
// Pure geometry, independent of iPlug2 and of the audio thread.
#pragma once

#include "acoustics/Vec3.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace vr::spatial {

using acoustics::Vec3;

/** A microphone capsule: position, pointing direction (unit vector) and polar pattern. */
struct Capsule
{
  Vec3 position;
  Vec3 axis { 0., -1., 0. };
  double pattern = 0.5; // p: 1 omni, 0.7 wide cardioid, 0.5 cardioid, 0.37 super, 0.25 hyper, 0 figure-8

  /** Gain for sound arriving from a direction (unit vector pointing from the capsule to the source). */
  double GainFor(const Vec3& arrivalDirection) const { return pattern + (1. - pattern) * axis.Dot(arrivalDirection); }

  /** Share of a diffuse field's energy picked up by this pattern (1 for omni, 1/3 for cardioid). */
  double DiffuseEnergy() const { return pattern * pattern + (1. - pattern) * (1. - pattern) / 3.; }
};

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
  ArrayType type = ArrayType::ORTF;
  double spacingM = 0.17;      // distance between the left and right capsules
  double angleDeg = 110.;      // angle between the left and right capsule axes
  double pattern = 0.5;        // pattern of every capsule (the mid capsule for Mid-Side)
  double centreOffsetM = 1.5;  // Decca tree: centre capsule distance in front of the pair
  double centreLevelDb = -3.;  // Decca tree: centre capsule level in L and R
};

constexpr int kMaxCapsules = 3; // stereo arrays; surround arrays (M6) add more
constexpr int kNumOutputs = 2;

struct MicArray
{
  int count = 2;
  std::array<Capsule, kMaxCapsules> caps {};
  double mix[kNumOutputs][kMaxCapsules] {}; // gain of each capsule in each output
  std::array<const char*, kMaxCapsules> labels { "L", "R", "" };
};

/** Builds the array around a listening point, turned by yawDeg (0 = facing the front of the room). */
inline MicArray MakeMicArray(const ArraySettings& s, const Vec3& listener, double yawDeg)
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
    a.labels = { "M", "S", "" };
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
    a.labels = { "L", "R", "C" };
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
  const double kd = 2. * 3.14159265358979 * freqHz / speedOfSound * (a.position - b.position).Length();
  const double spaced = kd < 1e-6 ? 1. : std::sin(kd) / kd;
  return std::clamp(coincident * spaced, -1., 1.);
}

} // namespace vr::spatial

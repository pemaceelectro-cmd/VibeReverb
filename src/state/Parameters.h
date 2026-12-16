// VibeReverb - parameter table.
//
// Parameter IDs are part of the saved state of every host session.
// RULE: new parameters are only ever APPENDED before kNumParams.
// Never reorder, remove or reuse an ID (see docs/ARCHITECTURE.md, section 8.1).
#pragma once

namespace iplug { class IPluginBase; }

namespace vr {

enum EParams
{
  // --- Global (M0) ---
  kInputGain = 0,   // dB, applied before everything
  kOutputGain,      // dB, applied after the dry/wet sum
  kDry,             // dB, level of the (spatialized) dry path
  kWet,             // dB, level of the reverb
  kPreDelay,        // ms, extra delay before early reflections and the tail
  kDecay,           // global decay-time multiplier (x)
  kSize,            // global room-size multiplier (x)
  kWidth,           // %, stereo width of the wet signal
  kSpatialization,  // %, 0 = normalized latency/level, 100 = fully spatialized

  kNumParams
};

/** Version of the state chunk written by SerializeState(). Increment when the layout changes. */
constexpr int kStateVersion = 1;

/** Declares every parameter: name, range, default, unit and display shape. */
void InitParameters(iplug::IPluginBase& plugin);

} // namespace vr

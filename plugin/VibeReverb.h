// VibeReverb - plug-in class (iPlug2).
//
// Milestone M2: shoebox room with early reflections (image sources) and a late
// reverb (feedback delay network) calibrated against the room; tabbed UI.
#pragma once

#include "IPlug_include_in_plug_hdr.h"
#include "ISender.h"

#include "dsp/ReverbEngine.h"
#include "dsp/Smoother.h"
#include "state/Parameters.h"

#include <array>
#include <atomic>
#include <functional>
#include <string>
#include <utility>
#include <vector>

const int kNumPresets = 1;

// Control tags for controls that receive data from the audio thread.
enum ECtrlTags
{
  kCtrlTagInputMeter = 0,
  kCtrlTagOutputMeter,
  kNumCtrlTags
};

using namespace iplug;
using namespace igraphics;

class VibeReverb final : public Plugin
{
public:
  VibeReverb(const InstanceInfo& info);

  // State: version, editor size and zoom, then every parameter.
  bool SerializeState(IByteChunk& chunk) const override;
  int UnserializeState(const IByteChunk& chunk, int startPos) override;

#if IPLUG_EDITOR
  // Host-driven window resizing: keep the zoom, and zoom out below 800x600.
  bool OnHostRequestingSupportedViewConfiguration(int width, int height) override;
  void OnHostSelectedViewConfiguration(int width, int height) override;
  void OnParentWindowResize(int width, int height) override;
#endif

#if IPLUG_DSP
  void ProcessBlock(sample** inputs, sample** outputs, int nFrames) override;
  void OnReset() override;
  void OnIdle() override;
#endif

private:
#if IPLUG_EDITOR
  void BuildUI(IGraphics* pGraphics);
  void ResizeToWindow(int windowWidth, int windowHeight);
  void SelectPage(int index);
  /** Sets a parameter from a UI action (menu), informing the host and the controls. */
  void SetParamFromUI(int paramIdx, double value);
  void ApplyBandLayout(int presetIdx);
  void ApplyRt60Preset(int presetIdx);
  void ApplyMaterial(int surface, int materialIdx);
  void ApplyFactoryPreset(int index);
  void ApplyMicArray(int type);
  /** The current array, around (0, 0, 0); yaw: the listener's or 0. */
  vr::spatial::MicArray CurrentMicArray(bool withYaw) const;
  std::string CurrentPresetName() const;
  std::string MaterialName(int surface) const;
  std::string RoomSummary() const;
  vr::dsp::BandArray PhysicalRt60() const;
  vr::dsp::BandArray EffectiveRt60() const;
  static std::string FormatHz(double f);

  // Each entry places one control from the current window bounds, so the
  // layout can be recomputed when the window is resized.
  std::vector<std::pair<IControl*, std::function<IRECT(const IRECT&)>>> mLayout;
  std::vector<std::vector<IControl*>> mPages; // controls of each tab page
  int mSelectedPage = 0;
#endif

#if defined(APP_API)
  // Standalone app only: the input starts muted so that a microphone cannot
  // feed back into the speakers. A header button enables it.
  std::atomic<bool> mAppInputEnabled { false };
#endif

  // Share of the real-time budget used by ProcessBlock (smoothed), for the Engine page.
  std::atomic<float> mCpuLoad { 0.f };

  /** Reads the parameters into the engine settings (used by the engine and the UI). */
  vr::dsp::ReverbSettings ReadSettings() const;

#if IPLUG_DSP
  static constexpr int kChunk = 256; // processing chunk (float scratch buffers)
  vr::dsp::ReverbEngine mEngine;
  std::array<float, kChunk> mInL {}, mInR {}, mWetL {}, mWetR {}, mDryL {}, mDryR {};
  vr::dsp::OnePoleSmoother mInputGain, mOutputGain, mDryGain, mWetGain;
  IPeakAvgSender<2> mInputMeterSender { -72.0, true, 10.0f, 5.0f, 150.0f, 1000.0f };
  IPeakAvgSender<2> mOutputMeterSender { -72.0, true, 10.0f, 5.0f, 150.0f, 1000.0f };
#endif
};

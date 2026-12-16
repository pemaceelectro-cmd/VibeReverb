// VibeReverb - plug-in class (iPlug2).
//
// Milestone M0: pass-through processing with smoothed gains, the parameter
// table, state save/load, and the empty tabbed user interface.
#pragma once

#include "IPlug_include_in_plug_hdr.h"
#include "ISender.h"

#include "dsp/Smoother.h"
#include "state/Parameters.h"

#include <atomic>
#include <functional>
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

  // Each entry places one control from the current window bounds, so the
  // layout can be recomputed when the window is resized.
  std::vector<std::pair<IControl*, std::function<IRECT(const IRECT&)>>> mLayout;
  std::vector<IControl*> mPages;
  int mSelectedPage = 0;
#endif

#if defined(APP_API)
  // Standalone app only: the input starts muted so that a microphone cannot
  // feed back into the speakers. A header button enables it.
  std::atomic<bool> mAppInputEnabled { false };
#endif

#if IPLUG_DSP
  vr::dsp::OnePoleSmoother mInputGain, mOutputGain, mDryGain;
  IPeakAvgSender<2> mInputMeterSender { -72.0, true, 10.0f, 5.0f, 150.0f, 1000.0f };
  IPeakAvgSender<2> mOutputMeterSender { -72.0, true, 10.0f, 5.0f, 150.0f, 1000.0f };
#endif
};

// VibeReverb - plug-in class (iPlug2).
//
// Milestone M2: shoebox room with early reflections (image sources) and a late
// reverb (feedback delay network) calibrated against the room; tabbed UI.
#pragma once

#include "IPlug_include_in_plug_hdr.h"
#include "ISender.h"

#include "dsp/ReverbEngine.h"
#include "dsp/Smoother.h"
#include "dsp/Spectrum.h"
#include "dsp/Surround.h"
#include "dsp/ImpulseWorker.h"
#include "state/History.h"
#include "state/Parameters.h"

#include <array>
#include <atomic>
#include <functional>
#include <mutex>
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
#endif
  void OnIdle() override;

  // Every UI edit goes through these: they feed the undo history.
  void SendParameterValueFromUI(int paramIdx, double normalizedValue) override;
  void BeginInformHostOfParamChangeFromUI(int paramIdx) override;
  void EndInformHostOfParamChangeFromUI(int paramIdx) override;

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
  /** Output channel names of the current format, as wide as the host bus allows. */
  std::vector<std::string> OutputChannelNames() const;
  /** Short text and tooltip of the fold-down warning (empty: the host bus is wide enough). */
  std::pair<std::string, std::string> FoldDownWarning() const;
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
  // Microphones page: controls shown only for some output formats (bit 1 << format).
  static constexpr int kMicsPageIndex = 3;
  std::vector<std::pair<IControl*, int>> mFormatControls;
  int mShownFormat = -1;
  // Room page: controls shown only for some room shapes (bit 1 << shape).
  static constexpr int kRoomPageIndex = 0;
  std::vector<std::pair<IControl*, int>> mShapeControls;
  int mShownShape = -1;
  /** Shows the controls of the current output format and room shape (called on idle). */
  void UpdateFormatPanels();

  // Free polygon: the corner shown in the corner editor, and its two fields.
  int mSelectedCorner = 0;
  IControl* mCornerFields[2] = { nullptr, nullptr };
  void SelectCorner(int corner);
  void SetCorner(int corner, double fx, double fy);
  void InsertCorner(int afterCorner, double fx, double fy);
  void DeleteCorner(int corner);
  void ApplyRoomShape(int shape);
  std::vector<vr::acoustics::Vec2> PolygonCorners() const; // metres, at Size 1

  // Visualize page: the impulse response is rendered on a worker thread once the
  // parameters have been still for kVizQuietS (only while the page is shown).
  static constexpr int kVisualizePageIndex = 7;
  static constexpr double kVizQuietS = 0.3;
  vr::dsp::ImpulseWorker mViz;
  int mVizBand = 5;
  std::vector<double> mVizValues;  // parameter values of the last change seen
  double mVizChangedAt = 0.;
  bool mVizPending = false;
  void UpdateVisualize();

  // Equalizer page: which EQ is shown (false: Dry, true: Wet), the selected band
  // of each, and the band editor controls (retargeted to the selected band).
  // Undo/redo (UI thread). An edit is recorded once no gesture is active and the
  // values have been still for kUndoQuietS (so a mouse-wheel spin is one step).
  static constexpr double kUndoQuietS = 0.4;
  vr::ParamHistory mHistory;
  int mGestureDepth = 0;
  bool mEditPending = false;
  bool mApplyingSnapshot = false;
  double mLastEditTime = 0.;
  void UpdateHistory();
  void Undo();
  void Redo();
  void StepPreset(int delta);

  bool mEqShowWet = false;
  bool mEqAnalyzer = true;
  int mEqSelected[2] { 0, 0 };
  std::vector<std::pair<IControl*, int>> mEqEditor; // control, band field
  void RetargetEqEditor();
#endif


  // Equalizers: band solo requested by the UI (-1: none) and the analyzer taps
  // (post-EQ signal of each path), written by the audio thread.
  std::atomic<int> mEqSolo[2] { -1, -1 };
  vr::dsp::SpectrumTap mEqSpectrum[2];
  std::atomic<bool> mAudioRunning { false };

  // A/B: the active slot, and the stored values of each slot (normalized). The
  // active slot's values are the live parameters; its stored copy is refreshed
  // when switching. Read by SerializeState on any thread, hence the mutex.
  mutable std::mutex mSlotMutex;
  int mActiveSlot = 0;
  std::vector<double> mSlots[2];
  vr::ParamHistory::Snapshot TakeSnapshot() const;
  /** Applies a snapshot through the UI path (host informed, controls updated). */
  void ApplySnapshot(const vr::ParamHistory::Snapshot& s);
  void SelectSlot(int slot);
  void CopySlot(); // active slot -> the other one

  // Output channels (M6), written by the audio thread: host bus width, whether the
  // format is folded down to it, and each channel's peak since the UI last read it.
  std::atomic<bool> mFoldDown { false };
  std::atomic<int> mOutChannels { 2 };
  std::array<std::atomic<float>, vr::spatial::kNumOutputs> mChannelPeak {};

  // Share of the real-time budget used by ProcessBlock (smoothed), for the Engine page.
  std::atomic<float> mCpuLoad { 0.f };

  /** Reads the parameters into the engine settings (used by the engine and the UI). */
  vr::dsp::ReverbSettings ReadSettings() const;

#if IPLUG_DSP
  static constexpr int kChunk = 256; // processing chunk (float scratch buffers)
  vr::dsp::ReverbEngine mEngine;
  vr::dsp::ParametricEq mEq[2][vr::spatial::kNumOutputs / 2]; // Dry, Wet; one per channel pair
  std::array<float, kChunk> mInL {}, mInR {};
  std::array<std::array<float, kChunk>, vr::spatial::kNumOutputs> mWet {}, mDry {};
  vr::dsp::LfeFilter mLfe;
  vr::dsp::OnePoleSmoother mInputGain, mOutputGain, mDryGain, mWetGain, mBypassMix, mLfeGain;
  IPeakAvgSender<2> mInputMeterSender { -72.0, true, 10.0f, 5.0f, 150.0f, 1000.0f };
  IPeakAvgSender<2> mOutputMeterSender { -72.0, true, 10.0f, 5.0f, 150.0f, 1000.0f };
#endif
};

// VibeReverb - plug-in class (see VibeReverb.h).
//
// Copyright 2026 VibeOrgan. Licensed under the GNU General Public License v3.
#include "VibeReverb.h"
#include "IPlug_include_in_plug_src.h"

#include "acoustics/AirAbsorption.h"
#include "acoustics/Materials.h"

#if IPLUG_EDITOR
#include "IControls.h"
#include "ui/Controls.h"
#include "ui/DecayGraph.h"
#include "ui/PlanView.h"
#include "ui/ArrayView.h"
#include "ui/EqGraph.h"
#endif

#include "state/FactoryPresets.h"

#if IPLUG_EDITOR
#include "ui/Theme.h"
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <xmmintrin.h> // flush-to-zero / denormals-are-zero

namespace th = vr::theme;

// The API class (iPlug2 defines Plugin per format). Inside VibeReverb the name
// "Plugin" can resolve to a base of that class (CLAP), so the alias is taken here.
using PluginApiBase = Plugin;

namespace {

/** Converts a Dry/Wet level in dB to a linear gain; the bottom of the range mutes. */
double LevelToGain(double dB)
{
  return dB <= -69.95 ? 0. : DBToAmp(dB);
}

// Zoom limits. The layout never goes below 800x600; smaller windows are zoomed out.
constexpr float kMinZoom = 0.5f;
constexpr float kMaxZoom = 2.0f;

} // namespace

VibeReverb::VibeReverb(const InstanceInfo& info)
: iplug::Plugin(info, MakeConfig(vr::kNumParams, kNumPresets))
{
  vr::InitParameters(*this);

#if IPLUG_EDITOR
  mMakeGraphicsFunc = [&]() {
    return MakeGraphics(*this, PLUG_WIDTH, PLUG_HEIGHT, PLUG_FPS, GetScaleForScreen(PLUG_WIDTH, PLUG_HEIGHT));
  };

  mLayoutFunc = [&](IGraphics* pGraphics) {
    // Later calls come from window resizes: only move the existing controls.
    if (pGraphics->NControls())
    {
      const IRECT bounds = pGraphics->GetBounds();
      for (auto& [pControl, place] : mLayout)
        pControl->SetTargetAndDrawRECTs(place(bounds));
      pGraphics->SetAllControlsDirty();
      return;
    }
    BuildUI(pGraphics);
  };
#endif
}

// ---------------------------------------------------------------------------
// Settings
// ---------------------------------------------------------------------------

vr::dsp::ReverbSettings VibeReverb::ReadSettings() const
{
  auto value = [this](int idx) { return GetParam(idx)->Value(); };
  vr::dsp::ReverbSettings rs;
  rs.order = vr::kFdnOrderValues[std::clamp(GetParam(vr::kFdnOrder)->Int(), 0, 5)];
  rs.matrix = GetParam(vr::kFdnMatrix)->Int() ? vr::dsp::MatrixType::NestedHouseholder : vr::dsp::MatrixType::Householder;
  rs.diffusion = value(vr::kDiffusion) / 100.;
  rs.modRateHz = value(vr::kModRate);
  rs.modDepthMs = value(vr::kModDepth);

  rs.decayMode = static_cast<vr::acoustics::DecayMode>(std::clamp(GetParam(vr::kDecayMode)->Int(), 0, 2));
  rs.decayScale = value(vr::kDecay);
  for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
  {
    rs.bandFreqs[k] = value(vr::kBandFreqFirst + k);
    rs.rt60[k] = value(vr::kRt60First + k);
    rs.trims[k] = value(vr::kTrimFirst + k);
    for (int surf = 0; surf < 3; surf++)
      rs.room.absorption[surf][k] = value(vr::kAbsFirst[surf] + k);
  }

  auto& r = rs.room;
  r.width = value(vr::kRoomWidth);
  r.length = value(vr::kRoomLength);
  r.height = value(vr::kRoomHeight);
  r.scale = value(vr::kSize);
  r.source = { value(vr::kSourceX), value(vr::kSourceY), value(vr::kSourceZ) };
  r.sourceWidth = value(vr::kSourceWidth);
  r.listener = { value(vr::kListenerX), value(vr::kListenerY), value(vr::kListenerZ) };
  r.listenerYawDeg = value(vr::kListenerYaw);
  r.temperatureC = value(vr::kTemperature);
  r.humidityPct = value(vr::kHumidity);
  r.formula = GetParam(vr::kRt60Formula)->Int() ? vr::acoustics::Rt60Formula::Sabine : vr::acoustics::Rt60Formula::Eyring;

  rs.preDelayMs = value(vr::kPreDelay);
  rs.earlyGain = LevelToGain(value(vr::kEarlyLevel));
  rs.lateGain = LevelToGain(value(vr::kLateLevel));
  rs.spatialization = value(vr::kSpatialization) / 100.;
  rs.width = value(vr::kWidth) / 100.;

  auto& m = rs.mics;
  m.type = static_cast<vr::spatial::ArrayType>(std::clamp(GetParam(vr::kMicArray)->Int(), 0, vr::spatial::kNumArrayTypes - 1));
  m.spacingM = value(vr::kMicSpacing) / 100.;
  m.angleDeg = value(vr::kMicAngle);
  m.pattern = value(vr::kMicPattern);
  m.centreOffsetM = value(vr::kMicCentreOffset) / 100.;
  m.centreLevelDb = value(vr::kMicCentreLevel);
  return rs;
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

bool VibeReverb::SerializeState(IByteChunk& chunk) const
{
  int version = vr::kStateVersion;
  chunk.Put(&version);
#if IPLUG_EDITOR
  SerializeEditorState(chunk); // window size and zoom
#else
  int w = PLUG_WIDTH, h = PLUG_HEIGHT;
  float zoom = 1.f;
  chunk.Put(&w);
  chunk.Put(&h);
  chunk.Put(&zoom);
#endif
  if (!SerializeParams(chunk))
    return false;

  // Version 2: A/B. The active slot, then the other slot's values (empty if never used).
  std::lock_guard<std::mutex> lock(mSlotMutex);
  int active = mActiveSlot;
  chunk.Put(&active);
  const auto& other = mSlots[1 - mActiveSlot];
  int count = static_cast<int>(other.size());
  chunk.Put(&count);
  for (double v : other)
    chunk.Put(&v);
  return true;
}

int VibeReverb::UnserializeState(const IByteChunk& chunk, int startPos)
{
  int version = 0;
  int pos = chunk.Get(&version, startPos);
  if (pos < 0 || version < 1)
    return -1; // not a VibeReverb state

#if IPLUG_EDITOR
  pos = UnserializeEditorState(chunk, pos);
#else
  int w = 0, h = 0;
  float zoom = 0.f;
  pos = chunk.Get(&w, pos);
  pos = chunk.Get(&h, pos);
  pos = chunk.Get(&zoom, pos);
#endif
  if (pos < 0)
    return -1;

  // Later versions append parameters at the end, so older states still load:
  // parameters missing from the chunk take their defaults. UnserializeParams
  // returns -1 when the chunk ends early, which is expected for such a state.
  DefaultParamValues();
  int end = UnserializeParams(chunk, pos);
  if (end < 0)
    return chunk.Size();

  std::lock_guard<std::mutex> lock(mSlotMutex);
  mActiveSlot = 0;
  mSlots[0].clear();
  mSlots[1].clear();
  if (version >= 2)
  {
    int active = 0, count = 0;
    end = chunk.Get(&active, end);
    end = chunk.Get(&count, end);
    if (end < 0 || active < 0 || active > 1 || count < 0 || count > 100000)
      return chunk.Size();
    std::vector<double> other;
    for (int i = 0; i < count && end >= 0; i++)
    {
      double v = 0.;
      end = chunk.Get(&v, end);
      other.push_back(v);
    }
    if (end < 0)
      return chunk.Size();
        mActiveSlot = active;
    mSlots[1 - active] = std::move(other);
  }
  return end;
}

// ---------------------------------------------------------------------------
// Snapshots, A/B and the edit hooks of the undo history
// ---------------------------------------------------------------------------

vr::ParamHistory::Snapshot VibeReverb::TakeSnapshot() const
{
  vr::ParamHistory::Snapshot s(NParams());
  for (int i = 0; i < NParams(); i++)
    s[i] = GetParam(i)->GetNormalized();
  s[vr::kBypass] = 0.; // bypass is not part of undo or A/B
  return s;
}

void VibeReverb::ApplySnapshot(const vr::ParamHistory::Snapshot& s)
{
  mApplyingSnapshot = true;
  for (int i = 0; i < NParams() && i < static_cast<int>(s.size()); i++)
  {
    if (i == vr::kBypass || GetParam(i)->GetNormalized() == s[i])
      continue;
    BeginInformHostOfParamChangeFromUI(i);
    SendParameterValueFromUI(i, s[i]);
    SendParameterValueFromDelegate(i, s[i], true);
    EndInformHostOfParamChangeFromUI(i);
  }
  mApplyingSnapshot = false;
}

void VibeReverb::SelectSlot(int slot)
{
  if (slot == mActiveSlot || slot < 0 || slot > 1)
    return;
  std::vector<double> target;
  {
    std::lock_guard<std::mutex> lock(mSlotMutex);
    mSlots[mActiveSlot] = TakeSnapshot();
    // A slot never used starts as a copy of the other one.
    if (mSlots[slot].empty())
      mSlots[slot] = mSlots[mActiveSlot];
    target = mSlots[slot];
    mActiveSlot = slot;
  }
  // Parameters added after the slot was saved keep their current values.
  for (int i = static_cast<int>(target.size()); i < NParams(); i++)
    target.push_back(GetParam(i)->GetNormalized());
  ApplySnapshot(target);
#if IPLUG_EDITOR
  mEditPending = true; // the switch is one undo step
  mLastEditTime = 0.;
#endif
}

void VibeReverb::CopySlot()
{
  std::lock_guard<std::mutex> lock(mSlotMutex);
  mSlots[1 - mActiveSlot] = TakeSnapshot();
}

void VibeReverb::SendParameterValueFromUI(int paramIdx, double normalizedValue)
{
#if IPLUG_EDITOR
  if (!mApplyingSnapshot)
  {
    mEditPending = true;
    mLastEditTime = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
#endif
  PluginApiBase::SendParameterValueFromUI(paramIdx, normalizedValue);
}

void VibeReverb::BeginInformHostOfParamChangeFromUI(int paramIdx)
{
#if IPLUG_EDITOR
  if (!mApplyingSnapshot)
    mGestureDepth++;
#endif
  PluginApiBase::BeginInformHostOfParamChangeFromUI(paramIdx);
}

void VibeReverb::EndInformHostOfParamChangeFromUI(int paramIdx)
{
#if IPLUG_EDITOR
  if (!mApplyingSnapshot && mGestureDepth > 0)
    mGestureDepth--;
#endif
  PluginApiBase::EndInformHostOfParamChangeFromUI(paramIdx);
}

// ---------------------------------------------------------------------------
// User interface
// ---------------------------------------------------------------------------

#if IPLUG_EDITOR

bool VibeReverb::OnHostRequestingSupportedViewConfiguration(int width, int height)
{
  // Any window from half of the minimum layout size works, thanks to the zoom.
  return width >= 400 && height >= 300;
}

void VibeReverb::OnHostSelectedViewConfiguration(int width, int height)
{
  ResizeToWindow(width, height);
}

void VibeReverb::OnParentWindowResize(int width, int height)
{
  // The default implementation resets the zoom to 100 %; keep the user's zoom instead.
  if (IGraphics* pGraphics = GetUI())
  {
    const float platformScale = pGraphics->GetPlatformWindowScale();
    ResizeToWindow(static_cast<int>(width / platformScale), static_cast<int>(height / platformScale));
  }
}

void VibeReverb::ResizeToWindow(int windowWidth, int windowHeight)
{
  IGraphics* pGraphics = GetUI();
  if (!pGraphics || windowWidth <= 0 || windowHeight <= 0)
    return;

  // Keep the current zoom while the layout still fits in 800x600 or more.
  float zoom = pGraphics->GetDrawScale();
  float layoutW = windowWidth / zoom;
  float layoutH = windowHeight / zoom;

  // Smaller window: zoom out so that the 800x600 layout fits.
  if (layoutW < PLUG_MIN_WIDTH || layoutH < PLUG_MIN_HEIGHT)
  {
    zoom = std::clamp(std::min(windowWidth / float(PLUG_MIN_WIDTH), windowHeight / float(PLUG_MIN_HEIGHT)), kMinZoom, kMaxZoom);
    layoutW = windowWidth / zoom;
    layoutH = windowHeight / zoom;
  }

  pGraphics->Resize(static_cast<int>(layoutW), static_cast<int>(layoutH), zoom, false);
}

void VibeReverb::UpdateHistory()
{
  // Record a finished edit, or silently adopt changes that did not come from
  // the UI (host automation, a state or preset loaded by the host).
  if (mGestureDepth > 0)
    return;
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (mEditPending)
  {
    if (now - mLastEditTime < kUndoQuietS)
      return;
    mEditPending = false;
    mHistory.Push(TakeSnapshot());
  }
  else
  {
    const auto snap = TakeSnapshot();
    if (mHistory.Empty() || snap != mHistory.Current())
      mHistory.ReplaceCurrent(snap);
  }
}

void VibeReverb::Undo()
{
  UpdateHistory();
  if (mEditPending)
  {
    // An edit has not been recorded yet: record it now, so that undo reverts it.
    mEditPending = false;
    mHistory.Push(TakeSnapshot());
  }
  if (const auto* s = mHistory.Undo())
    ApplySnapshot(*s);
}

void VibeReverb::Redo()
{
  if (mEditPending)
    return; // a new edit has replaced what could be redone
  if (const auto* s = mHistory.Redo())
    ApplySnapshot(*s);
}

void VibeReverb::StepPreset(int delta)
{
  int current = -1;
  const std::string name = CurrentPresetName();
  for (int i = 0; i < vr::kNumFactoryPresets; i++)
    if (vr::FactoryPresetName(i) == name)
      current = i;
  const int next = current < 0 ? (delta > 0 ? 0 : vr::kNumFactoryPresets - 1)
                               : (current + delta + vr::kNumFactoryPresets) % vr::kNumFactoryPresets;
  ApplyFactoryPreset(next);
}

void VibeReverb::RetargetEqEditor()
{
  const int e = mEqShowWet ? 1 : 0;
  for (auto& [control, field] : mEqEditor)
  {
    const int idx = vr::EqParam(mEqShowWet, mEqSelected[e], field);
    control->SetParamIdx(idx);
    control->SetValueFromDelegate(GetParam(idx)->GetNormalized());
    std::string tip = GetParam(idx)->GetName();
    if (field == vr::kEqQ)
      tip += ": bandwidth of a bell, notch or band-pass (higher is narrower), resonance of a 12 dB/oct filter";
    control->SetTooltip(tip.c_str());
    control->SetDirty(false);
  }
}

void VibeReverb::SelectPage(int index)
{
  mSelectedPage = index;
  for (int i = 0; i < static_cast<int>(mPages.size()); i++)
    for (IControl* pControl : mPages[i])
      pControl->Hide(i != index);
}

void VibeReverb::SetParamFromUI(int paramIdx, double value)
{
  const double normalized = GetParam(paramIdx)->ToNormalized(value);
  BeginInformHostOfParamChangeFromUI(paramIdx);
  SendParameterValueFromUI(paramIdx, normalized);        // plug-in and host
  SendParameterValueFromDelegate(paramIdx, normalized, true); // controls
  EndInformHostOfParamChangeFromUI(paramIdx);
}

void VibeReverb::ApplyBandLayout(int presetIdx)
{
  // The current decay curve is kept: it is re-sampled at the new band frequencies.
  vr::dsp::BandArray freqs {}, rt {};
  for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
  {
    freqs[k] = GetParam(vr::kBandFreqFirst + k)->Value();
    rt[k] = GetParam(vr::kRt60First + k)->Value();
  }
  const vr::dsp::BandArray newFreqs = vr::dsp::BandLayoutPresets()[presetIdx].freqs;
  const vr::dsp::BandArray newRt = vr::dsp::InterpolateRt60(vr::dsp::AttenuationDesigner::SanitizeFreqs(freqs, 96000.), rt, newFreqs);
  for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
  {
    SetParamFromUI(vr::kBandFreqFirst + k, newFreqs[k]);
    SetParamFromUI(vr::kRt60First + k, newRt[k]);
  }
}

void VibeReverb::ApplyRt60Preset(int presetIdx)
{
  // Presets are defined on the default layout and re-sampled at the current bands.
  vr::dsp::BandArray freqs {};
  for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
    freqs[k] = GetParam(vr::kBandFreqFirst + k)->Value();
  const vr::dsp::BandArray rt = vr::dsp::InterpolateRt60(vr::dsp::DefaultBandFreqs(), vr::dsp::Rt60Presets()[presetIdx].rt60, freqs);
  for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
    SetParamFromUI(vr::kRt60First + k, rt[k]);
  SetParamFromUI(vr::kDecayMode, 1.); // a preset curve is a manual decay
}

void VibeReverb::ApplyFactoryPreset(int index)
{
  for (const auto& [param, value] : vr::FactoryPresetValues(index))
    SetParamFromUI(param, value);
}

std::string VibeReverb::CurrentPresetName() const
{
  // The preset whose values all match the current parameters, or "Custom".
  for (int i = 0; i < vr::kNumFactoryPresets; i++)
  {
    bool same = true;
    for (const auto& [param, value] : vr::FactoryPresetValues(i))
    {
      const IParam* p = GetParam(param);
      // Compare as the host stores them (normalized), with a tolerance for rounding.
      if (std::abs(p->ToNormalized(value) - p->GetNormalized()) > 1e-4) { same = false; break; }
    }
    if (same)
      return vr::FactoryPresetName(i);
  }
  return "Custom";
}

void VibeReverb::ApplyMicArray(int type)
{
  // Choosing an array loads its usual spacing, angle and pattern (all editable).
  const auto& d = vr::spatial::GetArrayDefaults(static_cast<vr::spatial::ArrayType>(type));
  SetParamFromUI(vr::kMicArray, type);
  SetParamFromUI(vr::kMicSpacing, d.spacingCm);
  SetParamFromUI(vr::kMicAngle, d.angleDeg);
  SetParamFromUI(vr::kMicPattern, d.pattern);
  if (static_cast<vr::spatial::ArrayType>(type) == vr::spatial::ArrayType::Decca)
  {
    const vr::spatial::ArraySettings defaults;
    SetParamFromUI(vr::kMicCentreOffset, defaults.centreOffsetM * 100.);
    SetParamFromUI(vr::kMicCentreLevel, defaults.centreLevelDb);
  }
}

vr::spatial::MicArray VibeReverb::CurrentMicArray(bool withYaw) const
{
  const vr::dsp::ReverbSettings s = ReadSettings();
  return vr::spatial::MakeMicArray(s.mics, {}, withYaw ? s.room.listenerYawDeg : 0.);
}

void VibeReverb::ApplyMaterial(int surface, int materialIdx)
{
  // The material is evaluated at the current band frequencies.
  const auto& m = vr::acoustics::MaterialLibrary()[materialIdx];
  for (int k = 0; k < vr::dsp::kNumDecayBands; k++)
    SetParamFromUI(vr::kAbsFirst[surface] + k, vr::acoustics::MaterialAbsorptionAt(m, GetParam(vr::kBandFreqFirst + k)->Value()));
}

std::string VibeReverb::MaterialName(int surface) const
{
  const vr::dsp::ReverbSettings s = ReadSettings();
  const int idx = vr::acoustics::FindMaterial(s.room.absorption[surface], s.bandFreqs);
  return idx >= 0 ? vr::acoustics::MaterialLibrary()[idx].name : "Custom";
}

std::string VibeReverb::FormatHz(double f)
{
  char buf[16];
  if (f >= 1000.)
    std::snprintf(buf, sizeof(buf), f >= 10000. ? "%.0fk" : "%.3gk", f / 1000.);
  else
    std::snprintf(buf, sizeof(buf), "%.0f", f);
  return buf;
}

vr::dsp::BandArray VibeReverb::PhysicalRt60() const
{
  const vr::dsp::ReverbSettings s = ReadSettings();
  return vr::acoustics::PhysicalRt60(s.room, s.bandFreqs);
}

vr::dsp::BandArray VibeReverb::EffectiveRt60() const
{
  const vr::dsp::ReverbSettings s = ReadSettings();
  return vr::acoustics::EffectiveRt60(s.decayMode, s.room, s.bandFreqs, s.rt60, s.trims, s.decayScale);
}

std::string VibeReverb::RoomSummary() const
{
  // Actual (scaled) dimensions, volume and the mid-frequency decay time.
  const vr::dsp::ReverbSettings s = ReadSettings();
  const vr::acoustics::RoomGeometry g = vr::acoustics::MakeGeometry(s.room);
  const vr::dsp::BandArray rt = vr::acoustics::EffectiveRt60(s.decayMode, s.room, s.bandFreqs, s.rt60, s.trims, s.decayScale);
  double logRt = 0.;
  for (int k = 4; k <= 8; k++)
    logRt += std::log(rt[k]);
  char buf[160];
  std::snprintf(buf, sizeof(buf), "%.1f x %.1f x %.1f m   |   %.0f m3   |   RT60 %.2f s (mid)   |   mean free path %.1f m",
                g.w, g.l, g.h, g.Volume(), std::exp(logRt / 5.), g.MeanFreePath());
  return buf;
}

void VibeReverb::BuildUI(IGraphics* pGraphics)
{
  using namespace vr::ui;

  mLayout.clear();
  mPages.clear();

  pGraphics->SetLayoutOnResize(true);
  pGraphics->SetScaleConstraints(kMinZoom, kMaxZoom);
  pGraphics->EnableMouseOver(true);
  pGraphics->EnableTooltips(true);
  pGraphics->LoadFont(th::kFontRegular, ROBOTO_FN);
  pGraphics->LoadFont(th::kFontBold, ROBOTO_BOLD_FN);
  pGraphics->AttachPopupMenuControl(th::Body());
  pGraphics->AttachTextEntryControl();
  pGraphics->AttachPanelBackground(th::kBackground);

  // Attaches a control and records how to place it from the window bounds.
  auto place = [&](IControl* pControl, std::function<IRECT(const IRECT&)> rectFunc, int tag = kNoTag) {
    pControl->SetTargetAndDrawRECTs(rectFunc(pGraphics->GetBounds()));
    pGraphics->AttachControl(pControl, tag);
    mLayout.emplace_back(pControl, std::move(rectFunc));
    return pControl;
  };

  // --- Layout regions, all derived from the current window bounds ---
  auto header = [](const IRECT& b) { const float m = th::Margin(b.W()); return b.GetFromTop(th::kHeaderHeight).GetHPadded(-m); };
  auto tabs = [](const IRECT& b) { const float m = th::Margin(b.W()); return IRECT(b.L + m, th::kHeaderHeight, b.R - m, th::kHeaderHeight + th::kTabBarHeight); };
  auto strip = [](const IRECT& b) { const float m = th::Margin(b.W()); return b.GetFromBottom(th::kStripHeight).GetHPadded(-m); };
  auto content = [tabs, strip](const IRECT& b) {
    const float m = th::Margin(b.W());
    return IRECT(b.L + m, tabs(b).B + m, b.R - m, strip(b).T - m);
  };

  // --- Header ---
  // Left:  name | < preset > | A B copy | undo redo
  // Right: [input mute, standalone only] zoom | IN and OUT meters stacked
  // Every box is 28 px high and sits on the 8 px grid; the row fits at 800 px.
  auto hbox = [header](float x, float w) {
    return [header, x, w](const IRECT& b) { return header(b).GetFromLeft(x + w).GetFromRight(w).GetCentredInside(w, 28.f); };
  };
  auto hboxR = [header](float x, float w) { // x from the right edge
    return [header, x, w](const IRECT& b) { return header(b).GetFromRight(x + w).GetFromLeft(w).GetCentredInside(w, 28.f); };
  };
  place(new ITextControl(IRECT(), PLUG_NAME, th::Title().WithAlign(EAlign::Near), COLOR_TRANSPARENT),
        [header](const IRECT& b) { return header(b).GetFromLeft(88.f); });

  static constexpr float kPresetX = 88.f, kPresetW = 152.f, kArrowW = 24.f;
  place(new IconButton(IRECT(), IconButton::Icon::Prev, [this]() { StepPreset(-1); }), hbox(kPresetX, kArrowW))
    ->SetTooltip("Previous factory preset");
  {
    std::vector<PresetMenu::Category> categories;
    for (int space = 0; space < static_cast<int>(vr::FactorySpaces().size()); space++)
    {
      PresetMenu::Category cat { vr::FactorySpaces()[space].name, {} };
      for (int tone = 0; tone < vr::kNumTones; tone++)
        cat.items.push_back({ vr::kToneNames[tone], space * vr::kNumTones + tone });
      categories.push_back(std::move(cat));
    }
    place(new PresetMenu(IRECT(), std::move(categories), [this](int i) { ApplyFactoryPreset(i); },
                         [this]() { return CurrentPresetName(); }),
          hbox(kPresetX + kArrowW + 4.f, kPresetW));
  }
  place(new IconButton(IRECT(), IconButton::Icon::Next, [this]() { StepPreset(1); }), hbox(kPresetX + kArrowW + kPresetW + 8.f, kArrowW))
    ->SetTooltip("Next factory preset");

  static constexpr float kAbX = kPresetX + 2.f * kArrowW + kPresetW + 8.f + 16.f;
  place(new ABSwitch(IRECT(), [this]() { return mActiveSlot; }, [this](int slot) { SelectSlot(slot); }), hbox(kAbX, 56.f))
    ->SetTooltip("A/B comparison: two complete settings; click the other letter to switch");
  place(new IconButton(IRECT(), IconButton::Icon::Copy, [this]() { CopySlot(); }), hbox(kAbX + 60.f, 28.f))
    ->SetTooltip("Copy the current settings to the other slot (A to B, or B to A)");

  static constexpr float kUndoX = kAbX + 60.f + 28.f + 16.f;
  place(new IconButton(IRECT(), IconButton::Icon::Undo, [this]() { Undo(); }, [this]() { return mHistory.CanUndo() || mEditPending; }),
        hbox(kUndoX, 28.f))
    ->SetTooltip("Undo (Ctrl+Z)");
  place(new IconButton(IRECT(), IconButton::Icon::Redo, [this]() { Redo(); }, [this]() { return mHistory.CanRedo() && !mEditPending; }),
        hbox(kUndoX + 32.f, 28.f))
    ->SetTooltip("Redo (Ctrl+Y or Ctrl+Shift+Z)");

  const IVStyle meterStyle = DEFAULT_STYLE
    .WithShowLabel(false)
    .WithShowValue(false)
    .WithDrawFrame(false)
    .WithColor(kBG, th::kPanel)
    .WithColor(kFG, th::kAccent)
    .WithColor(kX1, th::kAccent)
    .WithColor(kHL, th::kLine)
    .WithColor(kFR, th::kLine);

  // Meters: IN above OUT, each a 10 px bar after a 28 px label.
  static constexpr float kMeterW = 120.f;
  auto meterRow = [header](const IRECT& b, int row) {
    const IRECT box = header(b).GetFromRight(kMeterW).GetCentredInside(kMeterW, 28.f);
    return box.SubRectVertical(2, row).GetCentredInside(kMeterW, 12.f);
  };
  place(new ITextControl(IRECT(), "IN", th::Label(EAlign::Near).WithSize(11.f), COLOR_TRANSPARENT),
        [meterRow](const IRECT& b) { return meterRow(b, 0).GetFromLeft(28.f); });
  place(new IVPeakAvgMeterControl<2>(IRECT(), "", meterStyle, EDirection::Horizontal),
        [meterRow](const IRECT& b) { return meterRow(b, 0).GetReducedFromLeft(28.f); }, kCtrlTagInputMeter)
    ->SetTooltip("Input level (peak and RMS)");
  place(new ITextControl(IRECT(), "OUT", th::Label(EAlign::Near).WithSize(11.f), COLOR_TRANSPARENT),
        [meterRow](const IRECT& b) { return meterRow(b, 1).GetFromLeft(28.f); });
  place(new IVPeakAvgMeterControl<2>(IRECT(), "", meterStyle, EDirection::Horizontal),
        [meterRow](const IRECT& b) { return meterRow(b, 1).GetReducedFromLeft(28.f); }, kCtrlTagOutputMeter)
    ->SetTooltip("Output level (peak and RMS)");

  place(new ZoomMenu(IRECT(),
                     [this]() { return GetUI() ? GetUI()->GetDrawScale() : 1.f; },
                     [this](float zoom) {
                       if (IGraphics* pUI = GetUI())
                         pUI->Resize(pUI->Width(), pUI->Height(), zoom);
                     }),
        hboxR(kMeterW + 16.f, 64.f));

  auto* bypass = new TextToggle(IRECT(), "Bypass", "Bypassed", [this](bool on) { SetParamFromUI(vr::kBypass, on ? 1. : 0.); },
                                 GetParam(vr::kBypass)->Bool());
  bypass->SetStateFunc([this]() { return GetParam(vr::kBypass)->Bool(); });
  place(bypass, hboxR(kMeterW + 16.f + 64.f + 8.f, 72.f))
    ->SetTooltip("Bypass: the input passes through unprocessed (with a short fade, so no click)");

  // Keyboard: undo and redo while the UI has focus.
  pGraphics->SetKeyHandlerFunc([this](const IKeyPress& key, bool isUp) {
    if (isUp || !key.C)
      return false;
    if (key.VK == kVK_Z && !key.S)
    {
      Undo();
      return true;
    }
    if (key.VK == kVK_Y || (key.VK == kVK_Z && key.S))
    {
      Redo();
      return true;
    }
    return false;
  });

  // Separators under the header and the tabs, and above the knob strip.
  place(new Fill(IRECT(), th::kLine), [](const IRECT& b) { return b.GetFromTop(th::kHeaderHeight).GetFromBottom(1.f); });
  place(new Fill(IRECT(), th::kLine), [tabs](const IRECT& b) { return IRECT(b.L, tabs(b).B - 1.f, b.R, tabs(b).B); });
  place(new Fill(IRECT(), th::kLine), [](const IRECT& b) { return b.GetFromBottom(th::kStripHeight).GetFromTop(1.f); });

  // --- Tab pages ---
  struct PageInfo { const char* name; const char* description; const char* milestone; };
  static const PageInfo pages[] = {
    { "Room", nullptr, nullptr },
    { "Materials", nullptr, nullptr },
    { "Decay", nullptr, nullptr },
    { "Microphones", nullptr, nullptr },
    { "Equalizer", nullptr, nullptr },
    { "Mix", nullptr, nullptr },
    { "Engine", nullptr, nullptr },
    { "Visualize", "3D waterfall and per-band energy decay curves.", "Arrives in M7" },
  };
  constexpr int kRoomPage = 0;
  constexpr int kMaterialsPage = 1;
  constexpr int kDecayPage = 2;
  constexpr int kMicsPage = 3;
  constexpr int kEqPage = 4;
  constexpr int kMixPage = 5;
  constexpr int kEnginePage = 6;
  static constexpr int kBands = vr::dsp::kNumDecayBands;

  std::vector<std::string> tabNames;
  mPages.assign(sizeof(pages) / sizeof(pages[0]), {});
  for (int i = 0; i < static_cast<int>(mPages.size()); i++)
  {
    tabNames.emplace_back(pages[i].name);
    if (pages[i].description)
      mPages[i].push_back(place(new PagePlaceholder(IRECT(), pages[i].name, pages[i].description, pages[i].milestone), content));
  }

  // Helper: a label and a value field on one row.
  auto labelledField = [&](std::vector<IControl*>& page, const char* label, int param, std::function<IRECT(const IRECT&)> row) {
    page.push_back(place(new ITextControl(IRECT(), label, th::Body(), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(b).GetFromLeft(row(b).W() - 84.f); }));
    page.push_back(place(new ValueField(IRECT(), param, true), [row](const IRECT& b) { return row(b).GetFromRight(80.f); }));
  };
  auto sectionTitle = [&](std::vector<IControl*>& page, const char* title, std::function<IRECT(const IRECT&)> row) {
    page.push_back(place(new ITextControl(IRECT(), title, th::Title().WithAlign(EAlign::Near), COLOR_TRANSPARENT), row));
  };

  // Room page: plan view on the left, dimensions and positions on the right.
  {
    auto& page = mPages[kRoomPage];
    static constexpr float kPanelW = 2.f * 164.f + 16.f;
    static const int planParams[PlanView::kNumVals] = {
      vr::kRoomWidth, vr::kRoomLength, vr::kSourceX, vr::kSourceY, vr::kSourceWidth, vr::kListenerX, vr::kListenerY, vr::kListenerYaw
    };
    auto* plan = new PlanView(IRECT(), planParams, [this]() { return RoomSummary(); });
    plan->SetArrayFunc([this]() { return CurrentMicArray(true); });
    page.push_back(place(plan,
                         [content](const IRECT& b) { return content(b).GetReducedFromRight(kPanelW + 16.f); }));

    auto cell = [content](const IRECT& b, int column, int row) {
      const IRECT panel = content(b).GetFromRight(kPanelW);
      const IRECT col = panel.GetFromLeft(164.f).GetHShifted(column * (164.f + 16.f));
      return col.GetFromTop(26.f).GetVShifted(row * 30.f);
    };
    auto at = [cell](int column, int row) { return [cell, column, row](const IRECT& b) { return cell(b, column, row); }; };

    sectionTitle(page, "Room", at(0, 0));
    labelledField(page, "Width", vr::kRoomWidth, at(0, 1));
    labelledField(page, "Length", vr::kRoomLength, at(0, 2));
    labelledField(page, "Height", vr::kRoomHeight, at(0, 3));
    sectionTitle(page, "Air", at(0, 5));
    labelledField(page, "Temperature", vr::kTemperature, at(0, 6));
    labelledField(page, "Humidity", vr::kHumidity, at(0, 7));

    sectionTitle(page, "Source", at(1, 0));
    labelledField(page, "Across (X)", vr::kSourceX, at(1, 1));
    labelledField(page, "Along (Y)", vr::kSourceY, at(1, 2));
    labelledField(page, "Height", vr::kSourceZ, at(1, 3));
    labelledField(page, "Stereo width", vr::kSourceWidth, at(1, 4));
    sectionTitle(page, "Listener", at(1, 5));
    labelledField(page, "Across (X)", vr::kListenerX, at(1, 6));
    labelledField(page, "Along (Y)", vr::kListenerY, at(1, 7));
    labelledField(page, "Height", vr::kListenerZ, at(1, 8));
    labelledField(page, "Facing", vr::kListenerYaw, at(1, 9));
    page.back()->SetTooltip("Listener direction in degrees: 0 faces the front of the room, positive values turn to the right");
  }

  // Materials page: per surface, a material menu and 12 absorption coefficients.
  {
    auto& page = mPages[kMaterialsPage];
    static constexpr float kNameW = 72.f, kMenuW = 196.f;
    auto row = [content](const IRECT& b, int r) { return content(b).GetFromTop(26.f).GetVShifted(30.f + r * 34.f); };
    auto bandCell = [row](const IRECT& b, int r, int k) {
      return row(b, r).GetReducedFromLeft(kNameW + kMenuW + 16.f).SubRectHorizontal(kBands, k).GetHPadded(-2.f);
    };

    page.push_back(place(new ITextControl(IRECT(), "Absorption coefficient per band (0 = reflects everything, 1 = absorbs everything)",
                                          th::Label(EAlign::Near), COLOR_TRANSPARENT),
                         [content](const IRECT& b) { return content(b).GetFromTop(20.f); }));
    // Band frequencies above the columns (editable here too, like on the Decay tab).
    for (int k = 0; k < kBands; k++)
    {
      page.push_back(place(new ValueField(IRECT(), vr::kBandFreqFirst + k),
                           [bandCell, k](const IRECT& b) { return bandCell(b, 0, k).GetVShifted(-4.f); }));
    }
    static const char* kSurfaces[3] = { "Walls", "Ceiling", "Floor" };
    std::vector<std::string> materialNames;
    for (const auto& m : vr::acoustics::MaterialLibrary()) materialNames.emplace_back(m.name);
    for (int surf = 0; surf < 3; surf++)
    {
      const int r = surf + 1;
      page.push_back(place(new ITextControl(IRECT(), kSurfaces[surf], th::Body(), COLOR_TRANSPARENT),
                           [row, r](const IRECT& b) { return row(b, r).GetFromLeft(kNameW); }));
      auto* menu = new ActionMenu(IRECT(), "Material", materialNames, [this, surf](int i) { ApplyMaterial(surf, i); });
      menu->SetLabelFunc([this, surf]() { return MaterialName(surf); });
      menu->SetTooltip("Choose a material: it sets the 12 coefficients, which can then be edited");
      page.push_back(place(menu, [row, r](const IRECT& b) { return row(b, r).GetReducedFromLeft(kNameW).GetFromLeft(kMenuW - 8.f); }));
      for (int k = 0; k < kBands; k++)
        page.push_back(place(new ValueField(IRECT(), vr::kAbsFirst[surf] + k), [bandCell, r, k](const IRECT& b) { return bandCell(b, r, k); }));
    }

    // Results: mean absorption and the decay time computed from the room.
    page.push_back(place(new ITextControl(IRECT(), "Room RT60", th::Body(), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(b, 4).GetVShifted(12.f).GetFromLeft(kNameW + kMenuW); }));
    page.back()->SetTooltip("Decay time computed from the room (Eyring or Sabine, with air absorption)");
    for (int k = 0; k < kBands; k++)
    {
      page.push_back(place(new LiveText(IRECT(),
                                        [this, k]() {
                                          char buf[16];
                                          std::snprintf(buf, sizeof(buf), "%.2f s", PhysicalRt60()[k]);
                                          return std::string(buf);
                                        },
                                        th::Value().WithFGColor(th::kAccent)),
                           [bandCell, k](const IRECT& b) { return bandCell(b, 4, k).GetVShifted(12.f); }));
    }
    page.push_back(place(new EnumMenu(IRECT(), vr::kRt60Formula, "Formula", true),
                         [row](const IRECT& b) { return row(b, 6).GetFromLeft(200.f).GetVPadded(2.f); }));
    page.push_back(place(new ITextControl(IRECT(),
                                          "Eyring suits rooms with absorbent surfaces; Sabine is the classic formula for live rooms.",
                                          th::Label(EAlign::Near), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(b, 6).GetReducedFromLeft(216.f); }));
  }

  // Decay page: toolbar, curve editor, then the table of band values.
  {
    auto toolbar = [content](const IRECT& b) { return content(b).GetFromTop(30.f); };
    std::vector<std::string> layouts, curves;
    for (const auto& p : vr::dsp::BandLayoutPresets()) layouts.emplace_back(p.name);
    for (const auto& p : vr::dsp::Rt60Presets()) curves.emplace_back(p.name);

    auto& page = mPages[kDecayPage];
    page.push_back(place(new EnumMenu(IRECT(), vr::kDecayMode, "Mode", true),
                         [toolbar](const IRECT& b) { return toolbar(b).GetFromLeft(170.f); }));
    page.back()->SetTooltip("Physical: from the room and its materials. Manual: drawn by hand. Hybrid: the room's values times a trim per band");
    page.push_back(place(new ActionMenu(IRECT(), "Band layout", layouts, [this](int i) { ApplyBandLayout(i); }),
                         [toolbar](const IRECT& b) { return toolbar(b).GetFromLeft(322.f).GetFromRight(144.f); }));
    page.back()->SetTooltip("Places the 12 bands; the current curve is kept");
    page.push_back(place(new ActionMenu(IRECT(), "RT60 preset", curves, [this](int i) { ApplyRt60Preset(i); }),
                         [toolbar](const IRECT& b) { return toolbar(b).GetFromLeft(474.f).GetFromRight(144.f); }));
    page.back()->SetTooltip("Loads a decay curve and switches to Manual mode");
    page.push_back(place(new ITextControl(IRECT(), "Drag: decay time (Manual).  Ctrl+drag: frequency.  Shift: fine.",
                                          th::Label(EAlign::Far), COLOR_TRANSPARENT),
                         [toolbar](const IRECT& b) { return toolbar(b).GetReducedFromLeft(484.f); }));

    static constexpr float kTableH = 3.f * 30.f;
    auto* graph = new DecayGraph(IRECT(), vr::kBandFreqFirst, vr::kRt60First, kBands);
    graph->SetModeFuncs(
      [this]() { return GetParam(vr::kDecayMode)->Int() == 1; },
      [this](DecayGraph::Curve& c) {
        const vr::dsp::BandArray rt = EffectiveRt60();
        for (int k = 0; k < kBands; k++) c[k] = rt[k];
      },
      [this]() {
        switch (GetParam(vr::kDecayMode)->Int())
        {
          case 1: return std::string("Decay time (RT60) per band, drawn by hand");
          case 2: return std::string("Decay time (RT60) per band: room values times the trims");
          default: return std::string("Decay time (RT60) per band, computed from the room");
        }
      });
    page.push_back(place(graph, [content](const IRECT& b) {
      return content(b).GetReducedFromTop(30.f + th::kGrid).GetReducedFromBottom(kTableH + th::kGrid);
    }));

    auto tableRow = [content](const IRECT& b, int row) {
      return content(b).GetFromBottom(kTableH).GetFromTop(26.f).GetVShifted(row * 30.f);
    };
    static const char* rowNames[] = { "Freq (Hz)", "Manual (s)", "Trim (x)" };
    static const int rowFirst[] = { vr::kBandFreqFirst, vr::kRt60First, vr::kTrimFirst };
    for (int row = 0; row < 3; row++)
    {
      page.push_back(place(new ITextControl(IRECT(), rowNames[row], th::Label(EAlign::Near), COLOR_TRANSPARENT),
                           [tableRow, row](const IRECT& b) { return tableRow(b, row).GetFromLeft(80.f); }));
      for (int k = 0; k < kBands; k++)
      {
        page.push_back(place(new ValueField(IRECT(), rowFirst[row] + k), [tableRow, row, k](const IRECT& b) {
          return tableRow(b, row).GetReducedFromLeft(84.f).SubRectHorizontal(kBands, k).GetHPadded(-2.f);
        }));
      }
    }
  }

  // Microphones page: array diagram on the left, settings on the right.
  {
    auto& page = mPages[kMicsPage];
    static constexpr float kPanelW = 300.f;
    page.push_back(place(new ArrayView(IRECT(), [this]() { return CurrentMicArray(false); },
                                       [this]() {
                                         const auto t = static_cast<vr::spatial::ArrayType>(GetParam(vr::kMicArray)->Int());
                                         return std::string(vr::spatial::GetArrayDefaults(t).description);
                                       }),
                         [content](const IRECT& b) { return content(b).GetReducedFromRight(kPanelW + 24.f); }));

    auto at = [content](int row) {
      return [content, row](const IRECT& b) { return content(b).GetFromRight(kPanelW).GetFromTop(26.f).GetVShifted(row * 30.f); };
    };
    sectionTitle(page, "Array", at(0));
    std::vector<std::string> arrayNames;
    for (int i = 0; i < vr::spatial::kNumArrayTypes; i++)
      arrayNames.emplace_back(vr::spatial::GetArrayDefaults(static_cast<vr::spatial::ArrayType>(i)).name);
    auto* arrayMenu = new ActionMenu(IRECT(), "Array", arrayNames, [this](int i) { ApplyMicArray(i); });
    arrayMenu->SetLabelFunc([this]() {
      return std::string("Array: ") + vr::spatial::GetArrayDefaults(static_cast<vr::spatial::ArrayType>(GetParam(vr::kMicArray)->Int())).name;
    });
    arrayMenu->SetTooltip("Choose a microphone array: it loads its usual spacing, angle and pattern, which can then be edited");
    page.push_back(place(arrayMenu, at(1)));
    labelledField(page, "Spacing", vr::kMicSpacing, at(2));
    page.back()->SetTooltip("Distance between the left and right capsules");
    labelledField(page, "Angle", vr::kMicAngle, at(3));
    page.back()->SetTooltip("Angle between the left and right capsule axes (not used by Mid-Side)");

    // Pattern: a menu of the standard patterns, and the value itself (continuous).
    std::vector<std::string> patternNames;
    for (const auto& p : vr::spatial::StandardPatterns())
      patternNames.emplace_back(p.name);
    page.push_back(place(new ITextControl(IRECT(), "Pattern", th::Body(), COLOR_TRANSPARENT),
                         [at](const IRECT& b) { return at(4)(b).GetFromLeft(80.f); }));
    auto* patternMenu = new ActionMenu(IRECT(), "Pattern", patternNames,
                                       [this](int i) { SetParamFromUI(vr::kMicPattern, vr::spatial::StandardPatterns()[i].p); });
    patternMenu->SetLabelFunc([this]() {
      const double p = GetParam(vr::kMicPattern)->Value();
      for (const auto& sp : vr::spatial::StandardPatterns())
        if (std::abs(p - sp.p) < 0.005)
          return std::string(sp.name);
      return std::string("Custom");
    });
    patternMenu->SetTooltip("Polar pattern of the capsules (the mid capsule for Mid-Side; the side capsule is always a figure-8)");
    page.push_back(place(patternMenu, [at](const IRECT& b) { return at(4)(b).GetReducedFromLeft(84.f).GetReducedFromRight(84.f); }));
    page.push_back(place(new ValueField(IRECT(), vr::kMicPattern), [at](const IRECT& b) { return at(4)(b).GetFromRight(80.f); }));
    page.back()->SetTooltip("Pattern value p: 1 omni, 0.5 cardioid, 0 figure-8 (gain = p + (1 - p) cos angle)");

    sectionTitle(page, "Decca tree centre", at(6));
    labelledField(page, "Forward", vr::kMicCentreOffset, at(7));
    page.back()->SetTooltip("Distance of the centre capsule in front of the left/right pair (Decca tree only)");
    labelledField(page, "Level in L and R", vr::kMicCentreLevel, at(8));
    page.back()->SetTooltip("Level of the centre capsule in the left and right outputs (Decca tree only)");

    sectionTitle(page, "Direct sound", at(10));
    page.push_back(place(new EnumMenu(IRECT(), vr::kDryMode, "Dry", true), at(11)));
    page.back()->SetTooltip("Spatialized: the dry signal as the microphones hear it. Raw input: the input unchanged (classic insert use)");
    labelledField(page, "Spatialization", vr::kSpatialization, at(12));
    page.back()->SetTooltip("0 %: no added latency, dry at input level. 100 %: the real distance delay and level loss of the room");
  }

  // Engine page: network structure on the left, diffusion and modulation knobs, CPU load.
  {
    auto& page = mPages[kEnginePage];
    auto column = [content](const IRECT& b) { return content(b).GetFromLeft(220.f); };
    page.push_back(place(new ITextControl(IRECT(), "Feedback delay network", th::Label(EAlign::Near), COLOR_TRANSPARENT),
                         [column](const IRECT& b) { return column(b).GetFromTop(20.f); }));
    page.push_back(place(new EnumMenu(IRECT(), vr::kFdnOrder, "Order (delay lines)"),
                         [column](const IRECT& b) { return column(b).GetFromTop(84.f).GetFromBottom(52.f); }));
    page.push_back(place(new EnumMenu(IRECT(), vr::kFdnMatrix, "Feedback matrix"),
                         [column](const IRECT& b) { return column(b).GetFromTop(148.f).GetFromBottom(52.f); }));
    page.push_back(place(new ITextControl(IRECT(),
                                          "More lines give a denser, smoother tail for more CPU. "
                                          "The nested matrix mixes faster at 16 lines and above.",
                                          th::Body().WithAlign(EAlign::Near).WithVAlign(EVAlign::Top), COLOR_TRANSPARENT),
                         [column](const IRECT& b) { return column(b).GetFromTop(220.f).GetFromBottom(56.f); }));
    page.push_back(place(new LiveText(IRECT(),
                                      [this]() {
                                        char buf[48];
                                        std::snprintf(buf, sizeof(buf), "CPU %.1f %%", 100.f * mCpuLoad.load());
                                        return std::string(buf);
                                      },
                                      th::Value(EAlign::Near).WithFGColor(th::kAccent)),
                         [column](const IRECT& b) { return column(b).GetFromTop(252.f).GetFromBottom(20.f); }));
    page.back()->SetTooltip("Share of the real-time budget used by the plug-in");

    static const int knobs[] = { vr::kDiffusion, vr::kModRate, vr::kModDepth };
    for (int i = 0; i < 3; i++)
    {
      page.push_back(place(new Knob(IRECT(), knobs[i]), [content, i](const IRECT& b) {
        const IRECT area = content(b).GetReducedFromLeft(220.f + 3.f * th::kGrid);
        return area.GetFromTop(th::kStripHeight - 2.f * th::kGrid).GetFromLeft(96.f * 3.f).SubRectHorizontal(3, i).GetHPadded(-4.f);
      }));
    }
  }

  // Equalizer page: Dry/Wet choice, the graph, and the selected band's editor.
  {
    auto& page = mPages[kEqPage];
    static constexpr float kTop = 30.f, kEditor = 64.f;
    auto topRow = [content](const IRECT& b) { return content(b).GetFromTop(26.f); };

    auto* dryWet = new TextToggle(IRECT(), "Dry EQ", "Wet EQ", [this](bool wet) {
      mEqShowWet = wet;
      mEqSolo[0] = mEqSolo[1] = -1; // a solo only applies to the equalizer on screen
      RetargetEqEditor();
    }, mEqShowWet);
    dryWet->SetTooltip("Shows and edits the equalizer of the dry path or of the wet (reverb) path");
    page.push_back(place(dryWet, [topRow](const IRECT& b) { return topRow(b).GetFromLeft(96.f); }));
    auto* analyzer = new TextToggle(IRECT(), "Analyzer off", "Analyzer on", [this](bool on) { mEqAnalyzer = on; }, mEqAnalyzer);
    analyzer->SetTooltip("Spectrum of the equalized signal (grey) behind the curves");
    page.push_back(place(analyzer, [topRow](const IRECT& b) { return topRow(b).GetFromLeft(212.f).GetFromRight(108.f); }));
    page.push_back(place(new ITextControl(IRECT(),
                                          "Double-click to add a band, drag to move it, wheel for Q, right-click for the type, Alt+click to solo",
                                          th::Label(EAlign::Far), COLOR_TRANSPARENT),
                         [topRow](const IRECT& b) { return topRow(b).GetReducedFromLeft(224.f); }));

    EqGraph::Link link;
    link.firstParam = [this]() { return vr::EqParam(mEqShowWet, 0, vr::kEqOn); };
    link.sampleRate = [this]() { return GetSampleRate(); };
    link.analyzer = [this]() -> const vr::dsp::SpectrumTap* {
      return mEqAnalyzer && mAudioRunning.load() ? &mEqSpectrum[mEqShowWet ? 1 : 0] : nullptr;
    };
    link.getSolo = [this]() { return mEqSolo[mEqShowWet ? 1 : 0].load(); };
    link.setSolo = [this](int band) { mEqSolo[mEqShowWet ? 1 : 0] = band; };
    link.getSelected = [this]() { return mEqSelected[mEqShowWet ? 1 : 0]; };
    link.setSelected = [this](int band) {
      mEqSelected[mEqShowWet ? 1 : 0] = band;
      RetargetEqEditor();
    };
    page.push_back(place(new EqGraph(IRECT(), link), [content](const IRECT& b) {
      return content(b).GetReducedFromTop(kTop + 4.f).GetReducedFromBottom(kEditor + 8.f);
    }));

    // Band editor: one row under the graph. The columns share the width by weight,
    // so the row fits from the smallest window up.
    static constexpr float kWeights[] = { 1.25f, 0.8f, 1.3f, 1.f, 0.85f, 0.7f, 1.1f, 0.75f }; // band, on, type, freq, gain, Q, slope, solo
    static constexpr int kCols = static_cast<int>(sizeof(kWeights) / sizeof(kWeights[0]));
    auto cell = [content](int col, int part) { // part 0: whole cell, 1: label, 2: box
      return [content, col, part](const IRECT& b) {
        const IRECT row = content(b).GetFromBottom(kEditor).GetFromTop(48.f);
        float total = 0.f, start = 0.f;
        for (int i = 0; i < kCols; i++)
        {
          total += kWeights[i];
          if (i < col)
            start += kWeights[i];
        }
        constexpr float gap = 8.f;
        const float unit = (row.W() - gap * (kCols - 1)) / total;
        const float l = row.L + start * unit + col * gap;
        const IRECT r(l, row.T, l + kWeights[col] * unit, row.B);
        if (part == 1)
          return r.GetFromTop(2.f * th::kGrid);
        if (part == 2)
          return r.GetReducedFromTop(2.f * th::kGrid + 4.f);
        return r;
      };
    };
    std::vector<std::string> bandNames;
    for (int k = 0; k < vr::dsp::kEqBands; k++)
      bandNames.push_back("Band " + std::to_string(k + 1));
    auto* bandMenu = new ActionMenu(IRECT(), "Band", bandNames, [this](int k) {
      mEqSelected[mEqShowWet ? 1 : 0] = k;
      RetargetEqEditor();
    });
    bandMenu->SetLabelFunc([this]() { return "Band " + std::to_string(mEqSelected[mEqShowWet ? 1 : 0] + 1); });
    bandMenu->SetTooltip("Band to edit (bands that are on can also be picked on the graph)");
    page.push_back(place(new ITextControl(IRECT(), "Selected band", th::Label(EAlign::Near), COLOR_TRANSPARENT), cell(0, 1)));
    page.push_back(place(bandMenu, cell(0, 2)));

    struct EditorField { const char* label; int field; bool menu; };
    static const EditorField fields[] = {
      { "On", vr::kEqOn, true }, { "Type", vr::kEqType, true }, { "Frequency", vr::kEqFreq, false },
      { "Gain", vr::kEqGain, false }, { "Q", vr::kEqQ, false }, { "Slope", vr::kEqSlope, true },
    };
    mEqEditor.clear();
    for (int i = 0; i < 6; i++)
    {
      const auto& f = fields[i];
      const int param = vr::EqParam(false, 0, f.field);
      IControl* c;
      if (f.menu)
      {
        c = new EnumMenu(IRECT(), param, f.label); // its label above its box
        page.push_back(place(c, cell(i + 1, 0)));
      }
      else
      {
        page.push_back(place(new ITextControl(IRECT(), f.label, th::Label(EAlign::Near), COLOR_TRANSPARENT), cell(i + 1, 1)));
        c = new ValueField(IRECT(), param, true);
        page.push_back(place(c, cell(i + 1, 2)));
      }
      mEqEditor.emplace_back(c, f.field);
    }
    auto* solo = new TextToggle(IRECT(), "Solo", "Solo on", [this](bool on) {
      const int e = mEqShowWet ? 1 : 0;
      mEqSolo[e] = on ? mEqSelected[e] : -1;
    });
    solo->SetStateFunc([this]() {
      const int e = mEqShowWet ? 1 : 0;
      return mEqSolo[e].load() >= 0 && mEqSolo[e].load() == mEqSelected[e];
    });
    solo->SetTooltip("Listen only to the region of the selected band (to find a resonance), with a smooth fade");
    page.push_back(place(solo, cell(kCols - 1, 2)));
    RetargetEqEditor();
  }

  // Mix page: levels and the dry signal options.
  {
    auto& page = mPages[kMixPage];
    static const int mixKnobs[] = { vr::kDry, vr::kWet, vr::kEarlyLevel, vr::kLateLevel, vr::kPreDelay, vr::kSpatialization, vr::kWidth };
    static constexpr int nMix = static_cast<int>(sizeof(mixKnobs) / sizeof(mixKnobs[0]));
    page.push_back(place(new ITextControl(IRECT(), "Levels", th::Title().WithAlign(EAlign::Near), COLOR_TRANSPARENT),
                         [content](const IRECT& b) { return content(b).GetFromTop(26.f); }));
    for (int i = 0; i < nMix; i++)
    {
      page.push_back(place(new Knob(IRECT(), mixKnobs[i]), [content, i](const IRECT& b) {
        return content(b).GetReducedFromTop(32.f).GetFromTop(th::kStripHeight - 2.f * th::kGrid).GetFromLeft(96.f * nMix)
          .SubRectHorizontal(nMix, i).GetHPadded(-4.f);
      }));
    }
    auto row = [content](int r) {
      return [content, r](const IRECT& b) {
        return content(b).GetReducedFromTop(32.f + th::kStripHeight + 8.f).GetFromLeft(360.f).GetFromTop(26.f).GetVShifted(r * 34.f);
      };
    };
    page.push_back(place(new ITextControl(IRECT(), "Dry signal", th::Title().WithAlign(EAlign::Near), COLOR_TRANSPARENT), row(0)));
    page.push_back(place(new EnumMenu(IRECT(), vr::kDryMode, "Dry", true), row(1)));
    page.back()->SetTooltip("Spatialized: the dry signal as the microphones hear it. Raw input: the input unchanged (classic insert use)");
    page.push_back(place(new EnumMenu(IRECT(), vr::kDirectInWet, "Direct sound in wet", true), row(2)));
    page.back()->SetTooltip("On: the spatialized direct sound is also part of the wet signal (useful at 100 % wet, with the dry path off)");
    page.push_back(place(new ITextControl(IRECT(),
                                          "Signal path: input -> room (direct sound, early reflections, late reverb) -> "
                                          "Dry EQ and Wet EQ -> Dry and Wet levels -> output.",
                                          th::Body().WithAlign(EAlign::Near).WithVAlign(EVAlign::Top), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(3)(b).GetFromTop(60.f).GetVShifted(8.f).GetHPadded(0.f); }));
  }

  place(new TabBar(IRECT(), tabNames, [this](int index) { SelectPage(index); }), tabs);
  static_cast<TabBar*>(mLayout.back().first)->SetSelected(mSelectedPage);
  SelectPage(mSelectedPage);

  // --- Always-visible knob strip ---
  static const int stripParams[] = {
    vr::kInputGain, vr::kDry, vr::kWet, vr::kEarlyLevel, vr::kLateLevel, vr::kPreDelay, vr::kDecay, vr::kSize, vr::kWidth, vr::kOutputGain
  };
  constexpr int nKnobs = static_cast<int>(sizeof(stripParams) / sizeof(stripParams[0]));
  for (int i = 0; i < nKnobs; i++)
  {
    place(new Knob(IRECT(), stripParams[i]), [strip, i, nKnobs](const IRECT& b) {
      const IRECT s = strip(b).GetVPadded(-th::kGrid);
      const float cellW = std::min(88.f, s.W() / nKnobs);
      const IRECT row = s.GetCentredInside(cellW * nKnobs, s.H());
      return row.SubRectHorizontal(nKnobs, i).GetHPadded(-4.f);
    });
  }

  pGraphics->AttachCornerResizer(EUIResizerMode::Size, true, th::kLine, th::kTextSecondary, th::kAccent);
}

#endif // IPLUG_EDITOR

// ---------------------------------------------------------------------------
// Audio
// ---------------------------------------------------------------------------

#if IPLUG_DSP

void VibeReverb::OnReset()
{
  const double sr = GetSampleRate();
  for (auto* s : { &mInputGain, &mOutputGain, &mDryGain, &mWetGain, &mBypassMix })
    s->SetTime(20., sr);
  mBypassMix.Reset(GetParam(vr::kBypass)->Bool() ? 1. : 0.);

  mInputGain.Reset(DBToAmp(GetParam(vr::kInputGain)->Value()));
  mOutputGain.Reset(DBToAmp(GetParam(vr::kOutputGain)->Value()));
  mDryGain.Reset(LevelToGain(GetParam(vr::kDry)->Value()));
  mWetGain.Reset(LevelToGain(GetParam(vr::kWet)->Value()));

  for (int e = 0; e < 2; e++)
  {
    mEq[e].Prepare(sr);
    mEq[e].SetSettings(vr::ReadEqSettings(*this, e == 1));
    mEq[e].SetSolo(mEqSolo[e].load());
    mEq[e].Reset();
  }
  mEngine.SetSettings(ReadSettings());
  mEngine.Prepare(sr); // allocates; OnReset is not called on the audio thread
  mCpuLoad = 0.f;

  mInputMeterSender.Reset(sr);
  mOutputMeterSender.Reset(sr);
}

void VibeReverb::ProcessBlock(sample** inputs, sample** outputs, int nFrames)
{
  const auto startTime = std::chrono::steady_clock::now();

  // Denormal numbers in decaying feedback loops are very slow on x86: flush them.
  const unsigned int savedCsr = _mm_getcsr();
  _mm_setcsr(savedCsr | 0x8040); // FTZ | DAZ

  mInputGain.SetTarget(DBToAmp(GetParam(vr::kInputGain)->Value()));
  mOutputGain.SetTarget(DBToAmp(GetParam(vr::kOutputGain)->Value()));
  mDryGain.SetTarget(LevelToGain(GetParam(vr::kDry)->Value()));
  mWetGain.SetTarget(LevelToGain(GetParam(vr::kWet)->Value()));
  vr::dsp::ReverbSettings settings = ReadSettings();
  settings.stereoSource = NInChansConnected() > 1;
  mEngine.SetSettings(settings);

  mBypassMix.SetTarget(GetParam(vr::kBypass)->Bool() ? 1. : 0.);

  const int nIn = std::max(1, NInChansConnected());
  const bool rawDry = GetParam(vr::kDryMode)->Int() == 1; // classic insert use: the input, unprocessed
  const int nOut = NOutChansConnected();
  const bool directInWet = GetParam(vr::kDirectInWet)->Bool();
  for (int e = 0; e < 2; e++)
  {
    mEq[e].SetSettings(vr::ReadEqSettings(*this, e == 1));
    mEq[e].SetSolo(mEqSolo[e].load());
  }
  mAudioRunning = true;

  // Processed in chunks so that the float scratch buffers have a fixed size.
  for (int pos = 0; pos < nFrames; pos += kChunk)
  {
    const int n = std::min(kChunk, nFrames - pos);
    double inGain[kChunk];
    for (int s = 0; s < n; s++)
    {
      inGain[s] = mInputGain.Process();
      const double l = inputs[0][pos + s] * inGain[s];
      const double r = nIn > 1 ? inputs[1][pos + s] * inGain[s] : l; // mono input feeds both sides
      mInL[s] = static_cast<float>(l);
      mInR[s] = static_cast<float>(r);
    }

    // Wet (early + late) and the direct sound picked up by the microphones.
    mEngine.Process(mInL.data(), mInR.data(), mWetL.data(), mWetR.data(), mDryL.data(), mDryR.data(), n);
    if (directInWet)
    {
      // The spatialized direct sound also goes through the Wet path (Wet EQ and level).
      for (int s = 0; s < n; s++)
      {
        mWetL[s] += mDryL[s];
        mWetR[s] += mDryR[s];
      }
    }
    if (rawDry)
    {
      std::copy(mInL.begin(), mInL.begin() + n, mDryL.begin());
      std::copy(mInR.begin(), mInR.begin() + n, mDryR.begin());
    }
    const float* dryL = mDryL.data();
    const float* dryR = mDryR.data();

    // Equalizers, then the analyzer taps.
    mEq[0].Process(mDryL.data(), mDryR.data(), n);
    mEq[1].Process(mWetL.data(), mWetR.data(), n);
    mEqSpectrum[0].Push(mDryL.data(), mDryR.data(), n);
    mEqSpectrum[1].Push(mWetL.data(), mWetR.data(), n);

    // Dry + wet, then the output gain.
    for (int s = 0; s < n; s++)
    {
      const double dry = mDryGain.Process();
      const double wet = mWetGain.Process();
      const double out = mOutputGain.Process();
      // Bypass crossfades to the input itself (no gain); the engine keeps
      // running, so the reverb is ready when the bypass is switched off.
      const double by = mBypassMix.Process();
      const double inL = inputs[0][pos + s];
      const double inR = nIn > 1 ? inputs[1][pos + s] : inL;
      const double l = (1. - by) * (dry * dryL[s] + wet * mWetL[s]) * out + by * inL;
      const double r = (1. - by) * (dry * dryR[s] + wet * mWetR[s]) * out + by * inR;
      if (nOut > 0) outputs[0][pos + s] = static_cast<sample>(l);
      if (nOut > 1) outputs[1][pos + s] = static_cast<sample>(r);
    }
  }

  _mm_setcsr(savedCsr);

  mInputMeterSender.ProcessBlock(inputs, nFrames, kCtrlTagInputMeter, nIn);
  mOutputMeterSender.ProcessBlock(outputs, nFrames, kCtrlTagOutputMeter, std::min(nOut, 2));

  // CPU load: time spent over the duration of the block, smoothed.
  const double spent = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
  const double budget = nFrames / GetSampleRate();
  if (budget > 0.)
  {
    const float load = static_cast<float>(spent / budget);
    mCpuLoad = mCpuLoad.load() + 0.05f * (load - mCpuLoad.load());
  }
}

#endif // IPLUG_DSP

void VibeReverb::OnIdle()
{
#if IPLUG_DSP
  mInputMeterSender.TransmitData(*this);
  mOutputMeterSender.TransmitData(*this);
#endif
#if IPLUG_EDITOR
  if (GetUI())
    UpdateHistory();
#endif
}

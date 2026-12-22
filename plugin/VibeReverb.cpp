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
#include "ui/Visualize.h"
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
  // Filter designs on a worker thread while the host plays (off when it renders offline).
  mEngine.EnableDesignWorker();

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
  rs.matrix = static_cast<vr::dsp::MatrixType>(std::clamp(GetParam(vr::kFdnMatrix)->Int(), 0, 2)); // same order as the menu
  rs.diffusion = value(vr::kDiffusion) / 100.;
  rs.modRateHz = value(vr::kModRate);
  rs.modDepthMs = value(vr::kModDepth);
  rs.matrixModRad = value(vr::kMatrixMod) / 100. * vr::dsp::Fdn::kMaxMatrixModRad;
  rs.matrixModRateHz = value(vr::kMatrixRate);
  rs.lineAllpassGain = value(vr::kLineDiffusion) / 100. * vr::dsp::Fdn::kMaxLineAllpassGain;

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
  r.sourceYawDeg = value(vr::kSourceYaw);
  r.sourceDirectivity = value(vr::kSourceDirectivity) / 100.;
  r.listener = { value(vr::kListenerX), value(vr::kListenerY), value(vr::kListenerZ) };
  r.listenerYawDeg = value(vr::kListenerYaw);
  r.temperatureC = value(vr::kTemperature);
  r.humidityPct = value(vr::kHumidity);
  r.formula = GetParam(vr::kRt60Formula)->Int() ? vr::acoustics::Rt60Formula::Sabine : vr::acoustics::Rt60Formula::Eyring;
  auto& sh = r.shape;
  sh.shape = static_cast<vr::acoustics::RoomShape>(std::clamp(GetParam(vr::kRoomShape)->Int(), 0, vr::acoustics::kNumRoomShapes - 1));
  sh.naveWidth = value(vr::kNaveWidth);
  sh.transeptWidth = value(vr::kTranseptWidth);
  sh.rotundaSides = GetParam(vr::kRotundaSides)->Int();
  sh.vaultRise = value(vr::kVaultRise);
  sh.polygonCount = GetParam(vr::kPolyCount)->Int();
  for (int i = 0; i < 2 * vr::acoustics::kMaxPolygonVertices; i++)
    sh.polygon[i] = value(vr::kPolyFirst + i) / 100.;

  rs.preDelayMs = value(vr::kPreDelay);
  rs.earlyGain = LevelToGain(value(vr::kEarlyLevel));
  rs.lateGain = LevelToGain(value(vr::kLateLevel));
  rs.scattering = value(vr::kScattering) / 100.;
  rs.diffuseGain = LevelToGain(value(vr::kDiffuseLevel));
  rs.spatialization = value(vr::kSpatialization) / 100.;
  rs.width = value(vr::kWidth) / 100.;

  auto& m = rs.mics;
  m.type = static_cast<vr::spatial::ArrayType>(std::clamp(GetParam(vr::kMicArray)->Int(), 0, vr::spatial::kNumArrayTypes - 1));
  m.spacingM = value(vr::kMicSpacing) / 100.;
  m.angleDeg = value(vr::kMicAngle);
  m.pattern = value(vr::kMicPattern);
  m.centreOffsetM = value(vr::kMicCentreOffset) / 100.;
  m.centreLevelDb = value(vr::kMicCentreLevel);
  m.format = static_cast<vr::spatial::OutputFormat>(std::clamp(GetParam(vr::kOutputFormat)->Int(), 0, vr::spatial::kNumOutputFormats - 1));
  m.frontSpacingM = value(vr::kSurFrontSpacing) / 100.;
  m.frontCentreM = value(vr::kSurCentreForward) / 100.;
  m.sideSpacingM = value(vr::kSurSideSpacing) / 100.;
  m.rearSpacingM = value(vr::kSurRearSpacing) / 100.;
  m.rearDistanceM = value(vr::kSurRearDistance) / 100.;
  m.rearPattern = value(vr::kSurRearPattern);
  m.rearAngleDeg = value(vr::kSurRearAngle);
  m.headRadiusM = value(vr::kHeadRadius) / 100.;
  m.torsoEcho = GetParam(vr::kTorsoEcho)->Bool();
  m.pinna = GetParam(vr::kPinna)->Bool();
  m.pinnaSize = value(vr::kPinnaSize) / 100.;
  m.pinnaAmount = value(vr::kPinnaAmount) / 100.;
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
  const int paramsPos = pos;
  int end = UnserializeParams(chunk, pos);
  // In version 3 only, the Dry slot held a Mix value in % and the Wet slot was unused:
  // read Mix raw (the Dry parameter has clamped it) and convert it to the same gains.
  // Versions 1 and 2 stored Dry and Wet in dB, exactly as now.
  auto rawParam = [&chunk, paramsPos](int index, double fallback) {
    double v = fallback;
    return chunk.Get(&v, paramsPos + index * static_cast<int>(sizeof(double))) < 0 ? fallback : v;
  };
  if (version == 3)
  {
    double dryDb = vr::kDefaultDryDb, wetDb = vr::kDefaultWetDb;
    vr::DryWetDbFromMix(rawParam(vr::kDry, 25.), dryDb, wetDb);
    GetParam(vr::kDry)->Set(dryDb);
    GetParam(vr::kWet)->Set(wetDb);
  }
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
    // The slot holds normalized values (0..1). In version 3 the Dry slot held Mix (0..100 %, linear).
    if (version == 3 && static_cast<int>(other.size()) > vr::kWet)
    {
      double dryDb = vr::kDefaultDryDb, wetDb = vr::kDefaultWetDb;
      vr::DryWetDbFromMix(std::clamp(other[vr::kDry], 0., 1.) * 100., dryDb, wetDb);
      other[vr::kDry] = GetParam(vr::kDry)->ToNormalized(dryDb);
      other[vr::kWet] = GetParam(vr::kWet)->ToNormalized(wetDb);
    }
    // Before version 5 the Matrix parameter had two choices: rescale its normalized value.
    // (The parameters themselves are stored as plain values: 0 and 1 mean the same matrices.)
    if (version < 5 && static_cast<int>(other.size()) > vr::kFdnMatrix)
      other[vr::kFdnMatrix] = vr::MatrixNormalizedFromV4(other[vr::kFdnMatrix]);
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
  mShownFormat = -1;
  mShownShape = -1;
  UpdateFormatPanels();
}

void VibeReverb::UpdateFormatPanels()
{
  const int format = GetParam(vr::kOutputFormat)->Int();
  const int shape = GetParam(vr::kRoomShape)->Int();
  if (format == mShownFormat && shape == mShownShape)
    return;
  mShownFormat = format;
  mShownShape = shape;
  for (auto& [pControl, mask] : mFormatControls)
    pControl->Hide(mSelectedPage != kMicsPageIndex || !(mask & (1 << format)));
  for (auto& [pControl, mask] : mShapeControls)
    pControl->Hide(mSelectedPage != kRoomPageIndex || !(mask & (1 << shape)));
  SelectCorner(mSelectedCorner);
  if (IGraphics* pUI = GetUI())
    pUI->SetAllControlsDirty();
}

std::vector<vr::acoustics::Vec2> VibeReverb::PolygonCorners() const
{
  std::vector<vr::acoustics::Vec2> c;
  if (GetParam(vr::kRoomShape)->Int() != static_cast<int>(vr::acoustics::RoomShape::Polygon))
    return c;
  const double w = GetParam(vr::kRoomWidth)->Value(), l = GetParam(vr::kRoomLength)->Value();
  const int n = std::clamp(GetParam(vr::kPolyCount)->Int(), 3, vr::acoustics::kMaxPolygonVertices);
  for (int i = 0; i < n; i++)
    c.push_back({ GetParam(vr::kPolyFirst + 2 * i)->Value() / 100. * w, GetParam(vr::kPolyFirst + 2 * i + 1)->Value() / 100. * l });
  return c;
}

void VibeReverb::SelectCorner(int corner)
{
  const int n = std::clamp(GetParam(vr::kPolyCount)->Int(), 3, vr::acoustics::kMaxPolygonVertices);
  mSelectedCorner = std::clamp(corner, 0, n - 1);
  // The corner editor shows the selected corner's X and Y.
  for (int axis = 0; axis < 2; axis++)
  {
    IControl* control = mCornerFields[axis];
    if (!control)
      continue;
    const int idx = vr::kPolyFirst + 2 * mSelectedCorner + axis;
    if (control->GetParamIdx() != idx)
    {
      control->SetParamIdx(idx);
      control->SetValueFromDelegate(GetParam(idx)->GetNormalized());
      control->SetTooltip(axis == 0 ? "Corner position across the room, in % of the width"
                                    : "Corner position along the room, in % of the length");
      control->SetDirty(false);
    }
  }
}

void VibeReverb::SetCorner(int corner, double fx, double fy)
{
  SetParamFromUI(vr::kPolyFirst + 2 * corner, std::clamp(fx, 0., 1.) * 100.);
  SetParamFromUI(vr::kPolyFirst + 2 * corner + 1, std::clamp(fy, 0., 1.) * 100.);
}

void VibeReverb::InsertCorner(int afterCorner, double fx, double fy)
{
  const int n = GetParam(vr::kPolyCount)->Int();
  if (n >= vr::acoustics::kMaxPolygonVertices)
    return;
  for (int j = n - 1; j > afterCorner; j--)
    SetCorner(j + 1, GetParam(vr::kPolyFirst + 2 * j)->Value() / 100., GetParam(vr::kPolyFirst + 2 * j + 1)->Value() / 100.);
  SetCorner(afterCorner + 1, fx, fy);
  SetParamFromUI(vr::kPolyCount, n + 1);
  SelectCorner(afterCorner + 1);
}

void VibeReverb::DeleteCorner(int corner)
{
  const int n = GetParam(vr::kPolyCount)->Int();
  if (n <= 3)
    return;
  for (int j = corner; j < n - 1; j++)
    SetCorner(j, GetParam(vr::kPolyFirst + 2 * (j + 1))->Value() / 100., GetParam(vr::kPolyFirst + 2 * (j + 1) + 1)->Value() / 100.);
  SetParamFromUI(vr::kPolyCount, n - 1);
  SelectCorner(std::min(corner, n - 2));
}

void VibeReverb::ApplyRoomShape(int shape)
{
  // Choosing the free polygon starts from the current outline, which can then be edited.
  const int current = GetParam(vr::kRoomShape)->Int();
  if (shape == static_cast<int>(vr::acoustics::RoomShape::Polygon) && current != shape)
  {
    const vr::dsp::ReverbSettings s = ReadSettings();
    const double w = s.room.width, l = s.room.length;
    const vr::acoustics::Plan plan = vr::acoustics::MakePlan(s.room.shape, w, l, 1.);
    for (int i = 0; i < plan.n; i++)
      SetCorner(i, plan.v[i].x / w, plan.v[i].y / l);
    SetParamFromUI(vr::kPolyCount, plan.n);
    mSelectedCorner = 0;
  }
  SetParamFromUI(vr::kRoomShape, shape);
}

void VibeReverb::UpdateVisualize()
{
  if (mSelectedPage != kVisualizePageIndex)
    return;
  // Render once the parameters have been still for a moment (or at once, the first time).
  std::vector<double> values(vr::kNumParams);
  for (int i = 0; i < vr::kNumParams; i++)
    values[i] = GetParam(i)->Value();
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if (values != mVizValues)
  {
    const bool first = mVizValues.empty();
    mVizValues = std::move(values);
    mVizChangedAt = first ? now - kVizQuietS : now;
    mVizPending = true;
  }
  if (mVizPending && now - mVizChangedAt >= kVizQuietS)
  {
    mVizPending = false;
    mViz.Request(ReadSettings());
  }
}

std::pair<std::string, std::string> VibeReverb::FoldDownWarning() const
{
  if (!mFoldDown.load())
    return {};
  const int n = mOutChannels.load();
  static const char* formatNames[] = { "stereo", "5.1", "7.1", "binaural" };
  const char* format = formatNames[std::clamp(GetParam(vr::kOutputFormat)->Int(), 0, 3)];
  char shortText[32], tip[200];
  std::snprintf(shortText, sizeof(shortText), n >= 6 ? "Folded to 5.1" : (n == 1 ? "Folded to mono" : "Folded to stereo"));
  std::snprintf(tip, sizeof(tip),
                "The host track has %d channel%s: the %s output is folded down (ITU-R BS.775). "
                "Use a %s track to hear every channel.", n, n > 1 ? "s" : "", format,
                GetParam(vr::kOutputFormat)->Int() == 2 ? "7.1" : (GetParam(vr::kOutputFormat)->Int() == 1 ? "5.1" : "stereo"));
  return { shortText, tip };
}

std::vector<std::string> VibeReverb::OutputChannelNames() const
{
  static const char* names71[] = { "L", "R", "C", "LFE", "Lrs", "Rrs", "Lss", "Rss" };
  static const char* names51[] = { "L", "R", "C", "LFE", "Ls", "Rs" };
  const int format = GetParam(vr::kOutputFormat)->Int();
  const int formatCh = vr::spatial::FormatChannels(static_cast<vr::spatial::OutputFormat>(format));
  const int n = std::min(formatCh, std::max(1, mOutChannels.load()));
  std::vector<std::string> out;
  if (n <= 2)
  {
    out = { "L", "R" };
    out.resize(n);
    return out;
  }
  for (int i = 0; i < n; i++)
    out.emplace_back(formatCh == 8 ? names71[i] : names51[i]);
  return out;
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
  if (g.shape == vr::acoustics::RoomShape::Shoebox)
    std::snprintf(buf, sizeof(buf), "%.1f x %.1f x %.1f m   |   %.0f m3   |   RT60 %.2f s (mid)   |   mean free path %.1f m",
                  g.w, g.l, g.h, g.Volume(), std::exp(logRt / 5.), g.MeanFreePath());
  else
    std::snprintf(buf, sizeof(buf), "Floor %.0f m2, %d walls   |   %.0f m3 (mean height %.1f m)   |   RT60 %.2f s (mid)",
                  g.FloorArea(), g.plan.n, g.Volume(), g.h, std::exp(logRt / 5.));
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
    { "Visualize", nullptr, nullptr },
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
      vr::kRoomWidth, vr::kRoomLength, vr::kSourceX, vr::kSourceY, vr::kSourceWidth, vr::kListenerX, vr::kListenerY, vr::kListenerYaw,
      vr::kSourceYaw, vr::kSourceDirectivity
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

    vr::ui::PlanView::ShapeFuncs shapeFuncs;
    shapeFuncs.plan = [this]() {
      const vr::dsp::ReverbSettings s = ReadSettings();
      return vr::acoustics::MakePlan(s.room.shape, s.room.width, s.room.length, 1.);
    };
    shapeFuncs.editable = [this]() { return GetParam(vr::kRoomShape)->Int() == static_cast<int>(vr::acoustics::RoomShape::Polygon); };
    shapeFuncs.corners = [this]() { return PolygonCorners(); };
    shapeFuncs.setCorner = [this](int i, double fx, double fy) { SetCorner(i, fx, fy); SelectCorner(i); };
    shapeFuncs.insertCorner = [this](int i, double fx, double fy) { InsertCorner(i, fx, fy); };
    shapeFuncs.deleteCorner = [this](int i) { DeleteCorner(i); };
    shapeFuncs.selectedCorner = [this]() { return mSelectedCorner; };
    shapeFuncs.selectCorner = [this](int i) { SelectCorner(i); };
    plan->SetShapeFuncs(std::move(shapeFuncs));

    constexpr int kShoebox = 1 << 0, kPolygon = 1 << 1, kBasilica = 1 << 2, kCross = 1 << 3, kRotunda = 1 << 4;
    mShapeControls.clear();
    auto forShapes = [&](int mask, size_t from) {
      for (size_t i = from; i < page.size(); i++)
        mShapeControls.emplace_back(page[i], mask);
    };
    (void)kShoebox;

    sectionTitle(page, "Room", at(0, 0));
    {
      std::vector<std::string> shapeNames { "Shoebox", "Polygon", "Basilica", "Latin cross", "Rotunda" };
      auto* shapeMenu = new ActionMenu(IRECT(), "Shape", shapeNames, [this](int i) { ApplyRoomShape(i); });
      shapeMenu->SetLabelFunc([this]() {
        static const char* names[] = { "Shoebox", "Polygon", "Basilica", "Latin cross", "Rotunda" };
        return std::string("Shape: ") + names[std::clamp(GetParam(vr::kRoomShape)->Int(), 0, 4)];
      });
      shapeMenu->SetTooltip("Shape of the plan: a shoebox, a free polygon (drag its corners on the plan), or a church template "
                            "(basilica with apse, Latin cross, rotunda), all inside the width x length box");
      page.push_back(place(shapeMenu, at(0, 1)));
    }
    labelledField(page, "Width", vr::kRoomWidth, at(0, 2));
    labelledField(page, "Length", vr::kRoomLength, at(0, 3));
    labelledField(page, "Height", vr::kRoomHeight, at(0, 4));
    page.back()->SetTooltip("Height of the walls (under a vault: up to where the vault starts)");

    size_t from = page.size();
    labelledField(page, "Nave width", vr::kNaveWidth, at(0, 5));
    page.back()->SetTooltip("Width of the nave: the apse of a basilica, the nave and choir of a cross, and the span of the vault");
    forShapes(kBasilica | kCross, from);
    from = page.size();
    labelledField(page, "Transept", vr::kTranseptWidth, at(0, 6));
    page.back()->SetTooltip("Depth of the transept arms, along the length of the church");
    forShapes(kCross, from);
    from = page.size();
    labelledField(page, "Sides", vr::kRotundaSides, at(0, 5));
    page.back()->SetTooltip("Number of walls of the rotunda (a polygon approximating a circle or an oval)");
    forShapes(kRotunda, from);
    from = page.size();
    labelledField(page, "Vault rise", vr::kVaultRise, at(0, 7));
    page.back()->SetTooltip("Height of the vault (or dome) above the walls: adds volume and ceiling surface; the image sources "
                            "use the equivalent flat ceiling (volume / floor area)");
    forShapes(kBasilica | kCross | kRotunda, from);

    // Free polygon: corner editor (the corner selected on the plan, or with the arrows).
    from = page.size();
    page.push_back(place(new IconButton(IRECT(), IconButton::Icon::Prev, [this]() {
                           const int n = GetParam(vr::kPolyCount)->Int();
                           SelectCorner((mSelectedCorner + n - 1) % n);
                         }),
                         [at](const IRECT& b) { return at(0, 5)(b).GetFromLeft(24.f); }));
    page.back()->SetTooltip("Previous corner");
    page.push_back(place(new LiveText(IRECT(), [this]() {
                           char buf[48];
                           std::snprintf(buf, sizeof(buf), "Corner %d of %d", mSelectedCorner + 1, GetParam(vr::kPolyCount)->Int());
                           return std::string(buf);
                         }, th::Body(EAlign::Center)),
                         [at](const IRECT& b) { return at(0, 5)(b).GetReducedFromLeft(28.f).GetReducedFromRight(28.f); }));
    page.push_back(place(new IconButton(IRECT(), IconButton::Icon::Next, [this]() {
                           SelectCorner((mSelectedCorner + 1) % GetParam(vr::kPolyCount)->Int());
                         }),
                         [at](const IRECT& b) { return at(0, 5)(b).GetFromRight(24.f); }));
    page.back()->SetTooltip("Next corner");
    for (int axis = 0; axis < 2; axis++)
    {
      auto half = [at, axis](const IRECT& b) { return at(0, 6)(b).SubRectHorizontal(2, axis).GetReducedFromRight(axis == 0 ? 4.f : 0.f); };
      page.push_back(place(new ITextControl(IRECT(), axis == 0 ? "X" : "Y", th::Body(), COLOR_TRANSPARENT),
                           [half](const IRECT& b) { return half(b).GetFromLeft(16.f); }));
      page.push_back(place(new ValueField(IRECT(), vr::kPolyFirst + axis, true), [half](const IRECT& b) { return half(b).GetReducedFromLeft(18.f); }));
      mCornerFields[axis] = page.back();
    }
    page.push_back(place(new ITextControl(IRECT(), "Double-click: add or remove", th::Label(EAlign::Near).WithSize(11.f), COLOR_TRANSPARENT),
                         at(0, 7)));
    page.back()->SetTooltip("On the plan: drag a corner to move it, double-click a wall to add a corner, double-click a corner to remove it");
    forShapes(kPolygon, from);

    sectionTitle(page, "Air", at(0, 9));
    labelledField(page, "Temperature", vr::kTemperature, at(0, 10));
    labelledField(page, "Humidity", vr::kHumidity, at(0, 11));

    sectionTitle(page, "Source", at(1, 0));
    labelledField(page, "Across (X)", vr::kSourceX, at(1, 1));
    labelledField(page, "Along (Y)", vr::kSourceY, at(1, 2));
    labelledField(page, "Height", vr::kSourceZ, at(1, 3));
    labelledField(page, "Stereo width", vr::kSourceWidth, at(1, 4));
    labelledField(page, "Facing", vr::kSourceYaw, at(1, 5));
    page.back()->SetTooltip("Source direction in degrees: 0 faces the back of the room (the audience), positive values turn "
                            "clockwise on the plan. The left and right sources turn with it. Heard with some directivity only");
    labelledField(page, "Directivity", vr::kSourceDirectivity, at(1, 6));
    page.back()->SetTooltip("0 % = omnidirectional (the angle has no effect), 100 % = cardioid: silent behind. "
                            "A directional source also feeds less energy into the late reverb");
    sectionTitle(page, "Listener", at(1, 7));
    labelledField(page, "Across (X)", vr::kListenerX, at(1, 8));
    labelledField(page, "Along (Y)", vr::kListenerY, at(1, 9));
    labelledField(page, "Height", vr::kListenerZ, at(1, 10));
    labelledField(page, "Facing", vr::kListenerYaw, at(1, 11));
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

    // Scattering: drives the early diffuse field (its level is on the Mix tab).
    page.push_back(place(new ITextControl(IRECT(), "Scattering", th::Body(), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(b, 7).GetFromLeft(kNameW + 24.f); }));
    page.push_back(place(new ValueField(IRECT(), vr::kScattering, true),
                         [row](const IRECT& b) { return row(b, 7).GetReducedFromLeft(kNameW + 24.f).GetFromLeft(96.f); }));
    page.back()->SetTooltip("Share of the energy the surfaces scatter at each reflection. It feeds the early diffuse field, "
                            "which fills the gap between the direct sound and the late reverb. 0 % = off");
    page.push_back(place(new ITextControl(IRECT(),
                                          "Scattered sound starts with the direct sound and fades out as the late reverb builds up.",
                                          th::Label(EAlign::Near), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(b, 7).GetReducedFromLeft(216.f); }));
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

  // Microphones page: array diagram on the left, settings on the right. The
  // panel depends on the output format: stereo array, surround tree or head.
  {
    auto& page = mPages[kMicsPage];
    static constexpr float kPanelW = 300.f;
    constexpr int kStereo = 1 << 0, k51 = 1 << 1, k71 = 1 << 2, kBin = 1 << 3, kSur = k51 | k71;
    mFormatControls.clear();
    auto forFormats = [&](int mask, size_t from) {
      for (size_t i = from; i < page.size(); i++)
        mFormatControls.emplace_back(page[i], mask);
    };
    page.push_back(place(new ArrayView(IRECT(), [this]() { return CurrentMicArray(false); },
                                       [this]() {
                                         switch (GetParam(vr::kOutputFormat)->Int())
                                         {
                                           case 1: return std::string("5.1 surround tree: Decca tree of omnis in front, cardioids facing the back corners");
                                           case 2: return std::string("7.1 surround tree: Decca tree in front, side pair half-way back, rear pair facing the corners");
                                           case 3: return std::string("Binaural: spherical head (Brown and Duda, 1998); listen on headphones");
                                           default: break;
                                         }
                                         const auto t = static_cast<vr::spatial::ArrayType>(GetParam(vr::kMicArray)->Int());
                                         return std::string(vr::spatial::GetArrayDefaults(t).description);
                                       }),
                         [content](const IRECT& b) { return content(b).GetReducedFromRight(kPanelW + 24.f); }));

    auto at = [content](int row) {
      return [content, row](const IRECT& b) { return content(b).GetFromRight(kPanelW).GetFromTop(26.f).GetVShifted(row * 30.f); };
    };
    auto half = [at](int row, int side) {
      return [at, row, side](const IRECT& b) { return at(row)(b).SubRectHorizontal(2, side).GetReducedFromRight(side == 0 ? 8.f : 0.f); };
    };
    // Pattern row: a menu of the standard patterns, and the value itself (continuous).
    auto patternRow = [&](int param, int row, const char* tip) {
      std::vector<std::string> patternNames;
      for (const auto& p : vr::spatial::StandardPatterns())
        patternNames.emplace_back(p.name);
      page.push_back(place(new ITextControl(IRECT(), "Pattern", th::Body(), COLOR_TRANSPARENT),
                           [at, row](const IRECT& b) { return at(row)(b).GetFromLeft(80.f); }));
      auto* menu = new ActionMenu(IRECT(), "Pattern", patternNames,
                                  [this, param](int i) { SetParamFromUI(param, vr::spatial::StandardPatterns()[i].p); });
      menu->SetLabelFunc([this, param]() {
        const double p = GetParam(param)->Value();
        for (const auto& sp : vr::spatial::StandardPatterns())
          if (std::abs(p - sp.p) < 0.005)
            return std::string(sp.name);
        return std::string("Custom");
      });
      menu->SetTooltip(tip);
      page.push_back(place(menu, [at, row](const IRECT& b) { return at(row)(b).GetReducedFromLeft(84.f).GetReducedFromRight(84.f); }));
      page.push_back(place(new ValueField(IRECT(), param), [at, row](const IRECT& b) { return at(row)(b).GetFromRight(80.f); }));
      page.back()->SetTooltip("Pattern value p: 1 omni, 0.5 cardioid, 0 figure-8 (gain = p + (1 - p) cos angle)");
    };
    auto halfField = [&](const char* label, int param, int row, int side) {
      page.push_back(place(new ITextControl(IRECT(), label, th::Body(), COLOR_TRANSPARENT),
                           [half, row, side](const IRECT& b) { return half(row, side)(b).GetReducedFromRight(72.f); }));
      page.push_back(place(new ValueField(IRECT(), param, true), [half, row, side](const IRECT& b) { return half(row, side)(b).GetFromRight(70.f); }));
    };

    // Common: the output format.
    page.push_back(place(new EnumMenu(IRECT(), vr::kOutputFormat, "Output", true), half(0, 0)));
    page.back()->SetTooltip("Output format: stereo, 5.1 or 7.1 surround (the host track must have as many channels), or binaural for headphones");
    page.push_back(place(new WarningBadge(IRECT(), [this]() { return FoldDownWarning(); }), half(0, 1)));

    // --- Stereo ---
    size_t from = page.size();
    sectionTitle(page, "Array", at(1));
    std::vector<std::string> arrayNames;
    for (int i = 0; i < vr::spatial::kNumArrayTypes; i++)
      arrayNames.emplace_back(vr::spatial::GetArrayDefaults(static_cast<vr::spatial::ArrayType>(i)).name);
    auto* arrayMenu = new ActionMenu(IRECT(), "Array", arrayNames, [this](int i) { ApplyMicArray(i); });
    arrayMenu->SetLabelFunc([this]() {
      return std::string("Array: ") + vr::spatial::GetArrayDefaults(static_cast<vr::spatial::ArrayType>(GetParam(vr::kMicArray)->Int())).name;
    });
    arrayMenu->SetTooltip("Choose a microphone array: it loads its usual spacing, angle and pattern, which can then be edited");
    page.push_back(place(arrayMenu, at(2)));
    labelledField(page, "Spacing", vr::kMicSpacing, at(3));
    page.back()->SetTooltip("Distance between the left and right capsules");
    labelledField(page, "Angle", vr::kMicAngle, at(4));
    page.back()->SetTooltip("Angle between the left and right capsule axes (not used by Mid-Side)");
    patternRow(vr::kMicPattern, 5, "Polar pattern of the capsules (the mid capsule for Mid-Side; the side capsule is always a figure-8)");
    sectionTitle(page, "Decca tree centre", at(6));
    labelledField(page, "Forward", vr::kMicCentreOffset, at(7));
    page.back()->SetTooltip("Distance of the centre capsule in front of the left/right pair (Decca tree only)");
    labelledField(page, "Level in L and R", vr::kMicCentreLevel, at(8));
    page.back()->SetTooltip("Level of the centre capsule in the left and right outputs (Decca tree only)");
    forFormats(kStereo, from);

    // --- Stereo and binaural: direct sound ---
    from = page.size();
    sectionTitle(page, "Direct sound", at(9));
    page.push_back(place(new EnumMenu(IRECT(), vr::kDryMode, "Dry", true), at(10)));
    page.back()->SetTooltip("Spatialized: the dry signal as the microphones hear it. Raw input: the input unchanged (classic insert use)");
    labelledField(page, "Spatialization", vr::kSpatialization, at(11));
    page.back()->SetTooltip("0 %: no added latency, dry at input level. 100 %: the real distance delay and level loss of the room");
    forFormats(kStereo | kBin, from);

    // --- Surround tree (5.1 and 7.1) ---
    from = page.size();
    sectionTitle(page, "Front: Decca tree (omnis)", at(1));
    labelledField(page, "Spacing L to R", vr::kSurFrontSpacing, at(2));
    page.back()->SetTooltip("Distance between the front left and right omnis");
    labelledField(page, "Centre forward", vr::kSurCentreForward, at(3));
    page.back()->SetTooltip("Distance of the centre omni in front of the left/right pair");
    sectionTitle(page, "Surround capsules", at(4));
    labelledField(page, "Rear spacing", vr::kSurRearSpacing, at(5));
    page.back()->SetTooltip("Distance between the two rear capsules");
    labelledField(page, "Rear distance", vr::kSurRearDistance, at(6));
    page.back()->SetTooltip("Distance of the rear pair behind the front left/right line");
    labelledField(page, "Rear angle", vr::kSurRearAngle, at(7));
    page.back()->SetTooltip("Angle of the rear capsule axes from the front (180: straight back)");
    patternRow(vr::kSurRearPattern, 8, "Polar pattern of the side and rear capsules");
    forFormats(kSur, from);
    from = page.size();
    labelledField(page, "Side spacing (7.1)", vr::kSurSideSpacing, at(9));
    page.back()->SetTooltip("Distance between the side capsules, half-way between the front and rear pairs, facing left and right");
    forFormats(k71, from);
    from = page.size();
    sectionTitle(page, "LFE", half(10, 0));
    page.push_back(place(new EnumMenu(IRECT(), vr::kLfeOn, "LFE", true), half(10, 1)));
    page.back()->SetTooltip("LFE channel: a low-passed sum of the main channels (off: the LFE channel is silent)");
    halfField("Low-pass", vr::kLfeCutoff, 11, 0);
    page.back()->SetTooltip("Cut-off of the LFE low-pass (24 dB/oct Linkwitz-Riley)");
    halfField("Level", vr::kLfeLevel, 11, 1);
    page.back()->SetTooltip("Level of the LFE channel");
    forFormats(kSur, from);

    // --- Binaural ---
    from = page.size();
    sectionTitle(page, "Head", at(1));
    labelledField(page, "Head radius", vr::kHeadRadius, at(2));
    page.back()->SetTooltip("Radius of the spherical head: sets the time and level differences between the ears (8.75 cm: average adult)");
    page.push_back(place(new EnumMenu(IRECT(), vr::kTorsoEcho, "Torso echo", true), at(3)));
    page.back()->SetTooltip("A weak, low-passed shoulder reflection for sources above the ears");
    sectionTitle(page, "Pinna echoes", at(4));
    page.push_back(place(new EnumMenu(IRECT(), vr::kPinna, "Pinna echoes", true), at(5)));
    page.back()->SetTooltip("Five short echoes of the outer ear (Brown and Duda, 1998): notches that help front/back and elevation");
    labelledField(page, "Pinna size", vr::kPinnaSize, at(6));
    page.back()->SetTooltip("Scales the pinna echo delays (a larger ear moves the notches lower)");
    labelledField(page, "Pinna amount", vr::kPinnaAmount, at(7));
    page.back()->SetTooltip("Level of the pinna echoes");
    forFormats(kBin, from);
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
                                          "Hadamard mixes the lines most evenly at every order.",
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

    // Diffusion, delay modulation, the time-varying matrix (smooths the "boxy"
    // colouring of the tail in small rooms), then the all-pass in each line.
    static const int knobs[] = { vr::kDiffusion, vr::kModRate, vr::kModDepth, vr::kMatrixMod, vr::kMatrixRate, vr::kLineDiffusion };
    constexpr int nKnobs = static_cast<int>(sizeof(knobs) / sizeof(knobs[0]));
    for (int i = 0; i < nKnobs; i++)
    {
      page.push_back(place(new Knob(IRECT(), knobs[i]), [content, i, nKnobs](const IRECT& b) {
        const IRECT area = content(b).GetReducedFromLeft(220.f + 3.f * th::kGrid);
        const float cell = std::min(96.f, area.W() / nKnobs);
        return area.GetFromTop(th::kStripHeight - 2.f * th::kGrid).GetFromLeft(cell * nKnobs).SubRectHorizontal(nKnobs, i).GetHPadded(-4.f);
      }));
    }
    page[page.size() - 3]->SetTooltip("Time-varying feedback matrix: depth of the slow rotations that keep the tail's "
                                      "resonances moving (less boxy, especially in small rooms). 0 % = fixed matrix");
    page[page.size() - 2]->SetTooltip("Speed of the time-varying matrix rotations");
    page.back()->SetTooltip("All-pass in each delay line of the tail: denser echoes, smoother attack of the tail. "
                            "High values make the decay time less exact. 0 % = plain delay lines");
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
    static const int mixKnobs[] = { vr::kDry, vr::kWet, vr::kEarlyLevel, vr::kDiffuseLevel, vr::kLateLevel, vr::kPreDelay, vr::kSpatialization, vr::kWidth };
    static constexpr int nMix = static_cast<int>(sizeof(mixKnobs) / sizeof(mixKnobs[0]));
    page.push_back(place(new ITextControl(IRECT(), "Levels", th::Title().WithAlign(EAlign::Near), COLOR_TRANSPARENT),
                         [content](const IRECT& b) { return content(b).GetFromTop(26.f); }));
    for (int i = 0; i < nMix; i++)
    {
      page.push_back(place(new Knob(IRECT(), mixKnobs[i]), [content, i](const IRECT& b) {
        return content(b).GetReducedFromTop(32.f).GetFromTop(th::kStripHeight - 2.f * th::kGrid)
          .GetFromLeft(std::min(96.f * nMix, content(b).W())).SubRectHorizontal(nMix, i).GetHPadded(-4.f);
      }));
      if (mixKnobs[i] == vr::kDry)
        page.back()->SetTooltip("Level of the dry signal. Fully left (-inf) for an aux send, where only the reverb comes back");
      if (mixKnobs[i] == vr::kWet)
        page.back()->SetTooltip("Level of the reverb, independent of the dry signal");
      if (mixKnobs[i] == vr::kDiffuseLevel)
        page.back()->SetTooltip("Early diffuse field: the sound scattered by the surfaces, from the direct sound until the "
                                "late reverb takes over. Its amount follows Scattering (Materials tab)");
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
    page.back()->SetTooltip("On: the spatialized direct sound is also part of the wet signal (useful with Dry at -inf)");
    page.push_back(place(new ITextControl(IRECT(),
                                          "Signal path: input -> room (direct sound, early reflections, late reverb) -> "
                                          "Dry EQ and Wet EQ -> Dry and Wet levels -> output.",
                                          th::Body().WithAlign(EAlign::Near).WithVAlign(EVAlign::Top), COLOR_TRANSPARENT),
                         [row](const IRECT& b) { return row(3)(b).GetFromTop(60.f).GetVShifted(8.f).GetHPadded(0.f); }));

    // Output channels: one peak meter per channel of the format (as wide as the host track).
    auto meters = [content](const IRECT& b) {
      const IRECT c = content(b).GetReducedFromTop(32.f + th::kStripHeight + 8.f);
      return c.GetFromRight(std::min(380.f, c.W() - 380.f));
    };
    page.push_back(place(new ITextControl(IRECT(), "Output channels", th::Title().WithAlign(EAlign::Near), COLOR_TRANSPARENT),
                         [meters](const IRECT& b) { return meters(b).GetFromTop(26.f).GetReducedFromRight(130.f); }));
    page.push_back(place(new WarningBadge(IRECT(), [this]() { return FoldDownWarning(); }),
                         [meters](const IRECT& b) { return meters(b).GetFromTop(26.f).GetFromRight(126.f); }));
    page.push_back(place(new ChannelMeters(IRECT(), [this]() { return OutputChannelNames(); },
                                           [this](int i) { return mChannelPeak[i].exchange(0.f); }),
                         [meters](const IRECT& b) { return meters(b).GetReducedFromTop(34.f); }));
    page.back()->SetTooltip("Peak level of each output channel");
  }

  // Visualize page: waterfall on the left, decay curves on the right.
  {
    auto& page = mPages[kVisualizePageIndex];
    vr::ui::VisualizeSource src;
    src.analysis = [this]() { return mViz.Latest(); };
    src.status = [this]() {
      if (mViz.Busy() || mVizPending)
        return std::string(mViz.Latest() ? "Updating..." : "Rendering the impulse response...");
      return std::string();
    };
    src.getBand = [this]() { return mVizBand; };
    src.setBand = [this](int k) { mVizBand = k; };
    auto split = [content](const IRECT& b) { return content(b).GetFromLeft(std::round(content(b).W() * 0.6f)); };
    page.push_back(place(new vr::ui::WaterfallView(IRECT(), src), split));
    page.push_back(place(new vr::ui::EdcView(IRECT(), src),
                         [content, split](const IRECT& b) { return content(b).GetReducedFromLeft(split(b).W() + 16.f); }));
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
  mDryGain.Reset(vr::LevelGain(GetParam(vr::kDry)->Value()));
  mWetGain.Reset(vr::LevelGain(GetParam(vr::kWet)->Value()));

  for (int e = 0; e < 2; e++)
  {
    for (auto& eq : mEq[e])
    {
      eq.Prepare(sr);
      eq.SetSettings(vr::ReadEqSettings(*this, e == 1));
      eq.SetSolo(mEqSolo[e].load());
      eq.Reset();
    }
  }
  mLfe.Clear();
  mLfeGain.SetTime(20., sr);
  mLfeGain.Reset(GetParam(vr::kLfeOn)->Bool() ? DBToAmp(GetParam(vr::kLfeLevel)->Value()) : 0.);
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
  // Dry and Wet are independent levels, smoothed over 20 ms so automation does not click.
  mDryGain.SetTarget(vr::LevelGain(GetParam(vr::kDry)->Value()));
  mWetGain.SetTarget(vr::LevelGain(GetParam(vr::kWet)->Value()));
  vr::dsp::ReverbSettings settings = ReadSettings();
  settings.stereoSource = NInChansConnected() > 1;
  // An offline render (bounce) makes the designs here, so that it does not depend on thread timing.
  mEngine.SetUseDesignWorker(!GetRenderingOffline());
  mEngine.SetSettings(settings);

  mBypassMix.SetTarget(GetParam(vr::kBypass)->Bool() ? 1. : 0.);

  const int nIn = std::max(1, NInChansConnected());
  const bool rawDry = GetParam(vr::kDryMode)->Int() == 1; // classic insert use: the input, unprocessed
  const int nOut = NOutChansConnected();
  const bool directInWet = GetParam(vr::kDirectInWet)->Bool();
  const int formatCh = vr::spatial::FormatChannels(settings.mics.format);
  const int nWork = std::max(2, formatCh);        // channels rendered
  const bool surround = formatCh > 2;
  mFoldDown = nOut < formatCh;
  mOutChannels = nOut;
  mLfe.SetCutoff(GetParam(vr::kLfeCutoff)->Value(), GetSampleRate());
  mLfeGain.SetTarget(surround && GetParam(vr::kLfeOn)->Bool() ? DBToAmp(GetParam(vr::kLfeLevel)->Value()) : 0.);
  for (int e = 0; e < 2; e++)
  {
    const vr::dsp::EqSettings eqs = vr::ReadEqSettings(*this, e == 1);
    for (auto& eq : mEq[e])
    {
      eq.SetSettings(eqs);
      eq.SetSolo(mEqSolo[e].load());
    }
  }
  mAudioRunning = true;
  float peaks[vr::spatial::kNumOutputs] {};

  float* wet[vr::spatial::kNumOutputs];
  float* dry[vr::spatial::kNumOutputs];
  for (int o = 0; o < vr::spatial::kNumOutputs; o++)
  {
    wet[o] = mWet[o].data();
    dry[o] = mDry[o].data();
  }

  // Processed in chunks so that the float scratch buffers have a fixed size.
  for (int pos = 0; pos < nFrames; pos += kChunk)
  {
    const int n = std::min(kChunk, nFrames - pos);
    for (int s = 0; s < n; s++)
    {
      const double g = mInputGain.Process();
      float frame[vr::spatial::kNumOutputs] {};
      for (int c = 0; c < std::min(nIn, vr::spatial::kNumOutputs); c++)
        frame[c] = static_cast<float>(inputs[c][pos + s]);
      if (nIn == 1)
        frame[1] = frame[0];                      // mono input feeds both sides
      else if (nIn >= 6)
        vr::dsp::FoldDown(frame, nIn >= 8 ? 8 : 6, 2); // surround input: down-mixed to a stereo source
      mInL[s] = static_cast<float>(frame[0] * g);
      mInR[s] = static_cast<float>(frame[1] * g);
    }

    // Wet (early + late) and the direct sound picked up by the microphones, per output channel.
    mEngine.Process(mInL.data(), mInR.data(), wet, dry, n);
    if (directInWet)
    {
      // The spatialized direct sound also goes through the Wet path (Wet EQ and level).
      for (int o = 0; o < nWork; o++)
        for (int s = 0; s < n; s++)
          wet[o][s] += dry[o][s];
    }
    if (rawDry)
    {
      // The input, unprocessed, on the front pair.
      std::copy(mInL.begin(), mInL.begin() + n, dry[0]);
      std::copy(mInR.begin(), mInR.begin() + n, dry[1]);
      for (int o = 2; o < nWork; o++)
        std::fill(dry[o], dry[o] + n, 0.f);
    }

    // Equalizers (one stereo instance per channel pair), then the analyzer taps (front pair).
    for (int pr = 0; 2 * pr < nWork; pr++)
    {
      mEq[0][pr].Process(dry[2 * pr], dry[2 * pr + 1], n);
      mEq[1][pr].Process(wet[2 * pr], wet[2 * pr + 1], n);
    }
    mEqSpectrum[0].Push(dry[0], dry[1], n);
    mEqSpectrum[1].Push(wet[0], wet[1], n);

    // Dry + wet, output gain, LFE, fold-down to the host bus, then bypass.
    for (int s = 0; s < n; s++)
    {
      const float dg = static_cast<float>(mDryGain.Process());
      const float wg = static_cast<float>(mWetGain.Process());
      const float og = static_cast<float>(mOutputGain.Process());
      const float lfeGain = static_cast<float>(mLfeGain.Process());
      float frame[vr::spatial::kNumOutputs] {};
      for (int o = 0; o < nWork; o++)
        frame[o] = (dg * dry[o][s] + wg * wet[o][s]) * og;
      if (surround)
      {
        // LFE: low-passed mean of the main channels.
        float sum = 0.f;
        for (int o = 0; o < formatCh; o++)
          if (o != vr::spatial::kChLfe)
            sum += frame[o];
        frame[vr::spatial::kChLfe] = lfeGain * mLfe.Process(sum / static_cast<float>(formatCh - 1));
      }
      vr::dsp::FoldDown(frame, formatCh, nOut);
      const int produced = std::min(nOut, formatCh);
      // Bypass crossfades to the input itself (no gain); the engine keeps
      // running, so the reverb is ready when the bypass is switched off.
      const double by = mBypassMix.Process();
      for (int o = 0; o < nOut; o++)
      {
        const double in = o < nIn ? inputs[o][pos + s] : (nIn == 1 && o == 1 ? inputs[0][pos + s] : 0.);
        const double processed = o < produced ? frame[o] : 0.;
        const double y = (1. - by) * processed + by * in;
        outputs[o][pos + s] = static_cast<sample>(y);
        if (o < vr::spatial::kNumOutputs)
          peaks[o] = std::max(peaks[o], static_cast<float>(std::abs(y)));
      }
    }
  }
  for (int o = 0; o < vr::spatial::kNumOutputs; o++)
    mChannelPeak[o] = std::max(mChannelPeak[o].load(), peaks[o]);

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
  {
    UpdateHistory();
    UpdateFormatPanels();
    UpdateVisualize();
  }
#endif
}

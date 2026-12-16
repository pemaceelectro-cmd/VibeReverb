// VibeReverb - plug-in class (see VibeReverb.h).
//
// Copyright 2026 VibeOrgan. Licensed under the GNU General Public License v3.
#include "VibeReverb.h"
#include "IPlug_include_in_plug_src.h"

#if IPLUG_EDITOR
#include "IControls.h"
#include "ui/Controls.h"
#include "ui/Theme.h"
#endif

#include <algorithm>

namespace th = vr::theme;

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
  return SerializeParams(chunk);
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
  // parameters missing from the chunk keep their defaults.
  return UnserializeParams(chunk, pos);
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

void VibeReverb::SelectPage(int index)
{
  mSelectedPage = index;
  for (int i = 0; i < static_cast<int>(mPages.size()); i++)
    mPages[i]->Hide(i != index);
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

  // --- Header: name, zoom and meters ---
  place(new ITextControl(IRECT(), PLUG_NAME, th::Title(), COLOR_TRANSPARENT),
        [header](const IRECT& b) { return header(b).GetFromLeft(96.f); });
  place(new ITextControl(IRECT(), "by " PLUG_MFR, th::Value(EAlign::Near).WithFGColor(th::kTextSecondary), COLOR_TRANSPARENT),
        [header](const IRECT& b) { return header(b).GetReducedFromLeft(96.f).GetFromLeft(88.f); });

  const IVStyle meterStyle = DEFAULT_STYLE
    .WithShowLabel(false)
    .WithShowValue(false)
    .WithDrawFrame(false)
    .WithColor(kBG, th::kPanel)
    .WithColor(kFG, th::kAccent)
    .WithColor(kX1, th::kAccent)
    .WithColor(kHL, th::kLine)
    .WithColor(kFR, th::kLine);

  // Right side, from right to left: OUT meter, its label, IN meter, its label, zoom.
  auto meterBox = [header](const IRECT& b, int slot) {
    // slot 0 = OUT meter, 1 = IN meter; each slot is 40 px label + 128 px meter.
    return header(b).GetFromRight(168.f).GetHShifted(-176.f * slot).GetCentredInside(168.f, 20.f);
  };
  place(new ITextControl(IRECT(), "OUT", th::Value(EAlign::Far).WithFGColor(th::kTextSecondary), COLOR_TRANSPARENT),
        [meterBox](const IRECT& b) { return meterBox(b, 0).GetFromLeft(32.f); });
  place(new IVPeakAvgMeterControl<2>(IRECT(), "", meterStyle, EDirection::Horizontal),
        [meterBox](const IRECT& b) { return meterBox(b, 0).GetReducedFromLeft(40.f); }, kCtrlTagOutputMeter)
    ->SetTooltip("Output level (peak and RMS)");
  place(new ITextControl(IRECT(), "IN", th::Value(EAlign::Far).WithFGColor(th::kTextSecondary), COLOR_TRANSPARENT),
        [meterBox](const IRECT& b) { return meterBox(b, 1).GetFromLeft(32.f); });
  place(new IVPeakAvgMeterControl<2>(IRECT(), "", meterStyle, EDirection::Horizontal),
        [meterBox](const IRECT& b) { return meterBox(b, 1).GetReducedFromLeft(40.f); }, kCtrlTagInputMeter)
    ->SetTooltip("Input level (peak and RMS)");

  place(new ZoomMenu(IRECT(),
                     [this]() { return GetUI() ? GetUI()->GetDrawScale() : 1.f; },
                     [this](float zoom) {
                       if (IGraphics* pUI = GetUI())
                         pUI->Resize(pUI->Width(), pUI->Height(), zoom);
                     }),
        [header](const IRECT& b) { return header(b).GetFromRight(168.f).GetHShifted(-2.f * 176.f).GetCentredInside(104.f, 28.f); });

#if defined(APP_API)
  place(new TextToggle(IRECT(), "Input muted", "Input on",
                       [this](bool on) { mAppInputEnabled = on; }, mAppInputEnabled.load()),
        [header](const IRECT& b) { return header(b).GetFromRight(168.f).GetHShifted(-2.f * 176.f - 112.f).GetCentredInside(96.f, 28.f); })
    ->SetTooltip("Standalone only: the input is muted at start to avoid microphone feedback");
#endif

  // Separators under the header and the tabs, and above the knob strip.
  place(new Fill(IRECT(), th::kLine), [](const IRECT& b) { return b.GetFromTop(th::kHeaderHeight).GetFromBottom(1.f); });
  place(new Fill(IRECT(), th::kLine), [tabs](const IRECT& b) { return IRECT(b.L, tabs(b).B - 1.f, b.R, tabs(b).B); });
  place(new Fill(IRECT(), th::kLine), [](const IRECT& b) { return b.GetFromBottom(th::kStripHeight).GetFromTop(1.f); });

  // --- Tab pages (placeholders until their milestone) ---
  struct PageInfo { const char* name; const char* description; const char* milestone; };
  static const PageInfo pages[] = {
    { "Room", "Plan view, dimensions, room shape, source and listener positions.", "Arrives in M2 (shoebox) and M7 (polygons and churches)" },
    { "Decay", "Wall, ceiling and floor materials, 12-band RT60 curve and decay mode.", "Arrives in M1 and M2" },
    { "Microphones", "Output format, microphone array, spacing, angle and polar patterns.", "Arrives in M3 (stereo) and M6 (surround and binaural)" },
    { "Equalizer", "Dry and wet parametric equalizers with band solo and analyzer.", "Arrives in M4" },
    { "Mix", "Dry, wet, early/late balance, spatialization and output levels.", "Arrives in M4" },
    { "Engine", "Feedback delay network order, matrix, diffusion and modulation.", "Arrives in M1" },
    { "Visualize", "3D waterfall and per-band energy decay curves.", "Arrives in M7" },
  };

  std::vector<std::string> tabNames;
  for (const auto& p : pages)
  {
    tabNames.emplace_back(p.name);
    mPages.push_back(place(new PagePlaceholder(IRECT(), p.name, p.description, p.milestone), content));
  }
  place(new TabBar(IRECT(), tabNames, [this](int index) { SelectPage(index); }), tabs);
  static_cast<TabBar*>(mLayout.back().first)->SetSelected(mSelectedPage);
  SelectPage(mSelectedPage);

  // --- Always-visible knob strip ---
  static const int stripParams[] = {
    vr::kInputGain, vr::kDry, vr::kWet, vr::kPreDelay, vr::kDecay, vr::kSize, vr::kWidth, vr::kOutputGain
  };
  constexpr int nKnobs = static_cast<int>(sizeof(stripParams) / sizeof(stripParams[0]));
  for (int i = 0; i < nKnobs; i++)
  {
    place(new Knob(IRECT(), stripParams[i]), [strip, i, nKnobs](const IRECT& b) {
      const IRECT s = strip(b).GetVPadded(-th::kGrid);
      const float cellW = std::min(96.f, s.W() / nKnobs);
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
  for (auto* s : { &mInputGain, &mOutputGain, &mDryGain })
    s->SetTime(20., sr);

  mInputGain.Reset(DBToAmp(GetParam(vr::kInputGain)->Value()));
  mOutputGain.Reset(DBToAmp(GetParam(vr::kOutputGain)->Value()));
  mDryGain.Reset(LevelToGain(GetParam(vr::kDry)->Value()));

  mInputMeterSender.Reset(sr);
  mOutputMeterSender.Reset(sr);
}

void VibeReverb::ProcessBlock(sample** inputs, sample** outputs, int nFrames)
{
  // M0: the signal passes through with input, dry and output gains. The reverb
  // engine replaces this from M1 on. A mono input is copied to both outputs.
  mInputGain.SetTarget(DBToAmp(GetParam(vr::kInputGain)->Value()));
  mOutputGain.SetTarget(DBToAmp(GetParam(vr::kOutputGain)->Value()));
  mDryGain.SetTarget(LevelToGain(GetParam(vr::kDry)->Value()));

#if defined(APP_API)
  const double inputEnable = mAppInputEnabled.load() ? 1. : 0.;
#else
  constexpr double inputEnable = 1.;
#endif

  const int nIn = std::max(1, NInChansConnected());
  const int nOut = NOutChansConnected();

  for (int s = 0; s < nFrames; s++)
  {
    const double gain = mInputGain.Process() * mDryGain.Process() * mOutputGain.Process();
    const sample inL = static_cast<sample>(inputs[0][s] * inputEnable);
    const sample inR = nIn > 1 ? static_cast<sample>(inputs[1][s] * inputEnable) : inL;
    if (nOut > 0) outputs[0][s] = static_cast<sample>(inL * gain);
    if (nOut > 1) outputs[1][s] = static_cast<sample>(inR * gain);
  }

  if (inputEnable > 0.)
    mInputMeterSender.ProcessBlock(inputs, nFrames, kCtrlTagInputMeter, nIn);
  mOutputMeterSender.ProcessBlock(outputs, nFrames, kCtrlTagOutputMeter, std::min(nOut, 2));
}

void VibeReverb::OnIdle()
{
  mInputMeterSender.TransmitData(*this);
  mOutputMeterSender.TransmitData(*this);
}

#endif // IPLUG_DSP

// VibeReverb - equalizer graph (see EqGraph.h).
#include "ui/EqGraph.h"

#include "ui/Theme.h"

#include "IGraphics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace vr::ui {

namespace th = vr::theme;
using dsp::EqBandSettings;
using dsp::EqType;

namespace {

enum Field { kOn = 0, kType, kFreq, kGain, kQ, kSlope };
constexpr float kHandleR = 8.f;
constexpr int kFftSize = 4096;

bool HasGain(EqType t) { return t == EqType::Bell || t == EqType::LowShelf || t == EqType::HighShelf || t == EqType::Tilt; }

} // namespace

EqGraph::EqGraph(const IRECT& bounds, Link link)
: IControl(bounds)
, mLink(std::move(link))
{
  SetTooltip("Double-click: add a band. Drag: frequency and gain. Wheel: Q. Right-click: type. Alt+click: solo. Double-click a band: remove it");
}

void EqGraph::OnResize()
{
  mPlot = mRECT.GetReducedFromLeft(40.f).GetReducedFromBottom(22.f).GetReducedFromTop(10.f).GetReducedFromRight(12.f);
  mSpectrum.clear();
  SetDirty(false);
}

double EqGraph::ParamValue(int idx) const { return const_cast<EqGraph*>(this)->GetDelegate()->GetParam(idx)->Value(); }

EqBandSettings EqGraph::Band(int b) const
{
  EqBandSettings s;
  s.on = ParamValue(Param(b, kOn)) > 0.5;
  s.type = static_cast<EqType>(std::clamp(static_cast<int>(ParamValue(Param(b, kType)) + 0.5), 0, dsp::kNumEqTypes - 1));
  s.freqHz = ParamValue(Param(b, kFreq));
  s.gainDb = ParamValue(Param(b, kGain));
  s.q = ParamValue(Param(b, kQ));
  s.slope = static_cast<int>(ParamValue(Param(b, kSlope)) + 0.5);
  return s;
}

void EqGraph::SetParam(int idx, double value)
{
  const IParam* p = GetDelegate()->GetParam(idx);
  const double norm = p->ToNormalized(std::clamp(value, p->GetMin(), p->GetMax()));
  GetDelegate()->SendParameterValueFromUI(idx, norm);
  GetDelegate()->SendParameterValueFromDelegate(idx, norm, true);
  SetDirty(false);
}

void EqGraph::BeginGesture(std::initializer_list<int> params)
{
  EndGesture();
  mGesture.assign(params.begin(), params.end());
  for (int p : mGesture)
    GetDelegate()->BeginInformHostOfParamChangeFromUI(p);
}

void EqGraph::EndGesture()
{
  for (int p : mGesture)
    GetDelegate()->EndInformHostOfParamChangeFromUI(p);
  mGesture.clear();
}

float EqGraph::XOf(double hz) const
{
  return mPlot.L + mPlot.W() * static_cast<float>(std::log(hz / kMinHz) / std::log(kMaxHz / kMinHz));
}

double EqGraph::HzOf(float x) const
{
  return kMinHz * std::pow(kMaxHz / kMinHz, std::clamp((x - mPlot.L) / mPlot.W(), 0.f, 1.f));
}

float EqGraph::YOf(double db) const
{
  return mPlot.MH() - static_cast<float>(db / kRangeDb) * 0.5f * mPlot.H();
}

double EqGraph::DbOf(float y) const { return (mPlot.MH() - y) / (0.5f * mPlot.H()) * kRangeDb; }

int EqGraph::HitBand(float x, float y) const
{
  int best = -1;
  float bestD = kHandleR + 4.f;
  for (int b = 0; b < dsp::kEqBands; b++)
  {
    const EqBandSettings s = Band(b);
    if (!s.on)
      continue;
    const float hx = XOf(s.freqHz), hy = YOf(HasGain(s.type) ? s.gainDb : 0.);
    const float d = std::hypot(x - hx, y - hy);
    if (d < bestD)
    {
      bestD = d;
      best = b;
    }
  }
  return best;
}

double EqGraph::Checksum() const
{
  double sum = mLink.firstParam() * 0.123 + mLink.getSolo() * 7.1 + mLink.getSelected() * 3.3;
  for (int i = 0; i < dsp::kEqBands * 6; i++)
    sum += (i + 1) * ParamValue(mLink.firstParam() + i);
  return sum;
}

bool EqGraph::IsDirty()
{
  if (IsHidden())
    return false;
  if (mLink.analyzer && mLink.analyzer())
    return true; // live spectrum
  if (Checksum() != mShownChecksum)
    return true;
  return IControl::IsDirty();
}

void EqGraph::Draw(IGraphics& g)
{
  mShownChecksum = Checksum();
  const double fs = std::max(8000., mLink.sampleRate());

  g.FillRect(th::kPanel, mRECT);
  g.DrawRect(th::kLine, mRECT);

  // Grid: decades and their 2 and 5, dB lines every 6 dB.
  static const double kLines[] = { 20., 50., 100., 200., 500., 1000., 2000., 5000., 10000., 20000. };
  static const char* kLabels[] = { "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k" };
  for (int i = 0; i < 10; i++)
  {
    const float x = std::round(XOf(kLines[i])) + 0.5f;
    g.DrawLine(th::kLine, x, mPlot.T, x, mPlot.B, nullptr, 1.f);
    g.DrawText(th::Label(), kLabels[i], IRECT(x - 20.f, mPlot.B + 2.f, x + 20.f, mPlot.B + 20.f));
  }
  for (int db = -18; db <= 18; db += 6)
  {
    const float y = std::round(YOf(db)) + 0.5f;
    g.DrawLine(db == 0 ? th::kTextSecondary : th::kLine, mPlot.L, y, mPlot.R, y, nullptr, 1.f);
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%+d", db);
    g.DrawText(th::Label(EAlign::Far), db == 0 ? "0 dB" : buf, IRECT(mRECT.L, y - 8.f, mPlot.L - 6.f, y + 8.f));
  }

  // Analyzer: -90 ... 0 dBFS over the plot height, light grey fill.
  const int cols = std::max(1, static_cast<int>(mPlot.W()));
  if (mLink.analyzer && mLink.analyzer())
  {
    const dsp::SpectrumTap* tap = mLink.analyzer();
    mSamples.resize(kFftSize);
    tap->Read(mSamples.data(), kFftSize);
    std::vector<float> bins;
    dsp::ComputeSpectrumDb(mSamples, bins);
    if (static_cast<int>(mSpectrum.size()) != cols)
      mSpectrum.assign(cols, -120.f);
    const double binHz = fs / kFftSize;
    for (int c = 0; c < cols; c++)
    {
      const double f0 = HzOf(mPlot.L + c), f1 = HzOf(mPlot.L + c + 1.f);
      int k0 = static_cast<int>(f0 / binHz), k1 = std::max(k0, static_cast<int>(f1 / binHz));
      float level = -120.f;
      for (int k = k0; k <= k1 && k < static_cast<int>(bins.size()); k++)
        level = std::max(level, bins[k]);
      // Fast rise, slow fall (about 20 dB per second at 60 frames per second).
      mSpectrum[c] = std::max(level, mSpectrum[c] - 0.35f);
    }
    g.PathMoveTo(mPlot.L, mPlot.B);
    for (int c = 0; c < cols; c++)
    {
      const float y = mPlot.B - std::clamp((mSpectrum[c] + 90.f) / 90.f, 0.f, 1.f) * mPlot.H();
      g.PathLineTo(mPlot.L + c, y);
    }
    g.PathLineTo(mPlot.R, mPlot.B);
    g.PathClose();
    g.PathFill(IColor(60, 120, 120, 120));
  }

  // Band curves and their sum.
  std::array<std::array<dsp::BiquadCoeffs, dsp::kEqMaxSections>, dsp::kEqBands> designs;
  std::array<int, dsp::kEqBands> sections {};
  std::array<EqBandSettings, dsp::kEqBands> bands;
  for (int b = 0; b < dsp::kEqBands; b++)
  {
    bands[b] = Band(b);
    sections[b] = dsp::DesignEqBand(bands[b], fs, designs[b]);
  }
  std::vector<float> sum(cols + 1, 0.f);
  const int selected = mLink.getSelected();
  for (int b = 0; b < dsp::kEqBands; b++)
  {
    if (!sections[b])
      continue;
    float prevY = 0.f;
    for (int c = 0; c <= cols; c++)
    {
      const double w = 2. * dsp::kPi * std::min(HzOf(mPlot.L + c), 0.4999 * fs) / fs;
      const double c1 = std::cos(w), s1 = std::sin(w), c2 = std::cos(2. * w), s2 = std::sin(2. * w);
      double db = 0.;
      for (int i = 0; i < sections[b]; i++)
        db += designs[b][i].MagnitudeDb(c1, s1, c2, s2);
      sum[c] += static_cast<float>(db);
      const float y = std::clamp(YOf(db), mPlot.T, mPlot.B);
      if (c > 0)
        g.DrawLine(b == selected ? th::kAccent : th::kTextSecondary, mPlot.L + c - 1, prevY, mPlot.L + c, y, nullptr, b == selected ? 1.f : 0.75f);
      prevY = y;
    }
  }
  for (int c = 1; c <= cols; c++)
    g.DrawLine(th::kAccent, mPlot.L + c - 1, std::clamp(YOf(sum[c - 1]), mPlot.T, mPlot.B), mPlot.L + c,
               std::clamp(YOf(sum[c]), mPlot.T, mPlot.B), nullptr, 2.f);

  // Handles.
  const int solo = mLink.getSolo();
  for (int b = 0; b < dsp::kEqBands; b++)
  {
    if (!bands[b].on)
      continue;
    const float hx = XOf(bands[b].freqHz), hy = YOf(HasGain(bands[b].type) ? bands[b].gainDb : 0.);
    const bool sel = b == selected;
    if (b == solo)
      g.DrawCircle(th::kWarning, hx, hy, kHandleR + 4.f, nullptr, 2.f);
    g.FillCircle(sel ? th::kAccent : th::kPanel, hx, hy, kHandleR);
    g.DrawCircle(th::kAccent, hx, hy, kHandleR, nullptr, 1.5f);
    char num[4];
    std::snprintf(num, sizeof(num), "%d", b + 1);
    g.DrawText(th::Value().WithFGColor(sel ? th::kPanel : th::kAccent), num, IRECT(hx - kHandleR, hy - kHandleR, hx + kHandleR, hy + kHandleR));
  }
  if (solo >= 0)
    g.DrawText(th::Value(EAlign::Far).WithFGColor(th::kWarning), "SOLO: listening to one band (Alt+click to stop)",
               mPlot.GetFromTop(18.f).GetReducedFromRight(6.f));
}

void EqGraph::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  const int b = HitBand(x, y);
  if (b < 0)
    return;
  mLink.setSelected(b);
  if (mod.A)
  {
    mLink.setSolo(mLink.getSolo() == b ? -1 : b);
    SetDirty(false);
    return;
  }
  if (mod.R)
  {
    mMenuBand = b;
    mMenu.Clear();
    const int cur = static_cast<int>(Band(b).type);
    for (int t = 0; t < dsp::kNumEqTypes; t++)
    {
      auto* item = mMenu.AddItem(dsp::EqTypeName(static_cast<EqType>(t)));
      item->SetChecked(t == cur);
    }
    GetUI()->CreatePopupMenu(*this, mMenu, x, y);
    return;
  }
  mDragBand = b;
  mDragHz = Band(b).freqHz;
  mDragDb = Band(b).gainDb;
  BeginGesture({ Param(b, kFreq), Param(b, kGain) });
}

void EqGraph::OnMouseUp(float x, float y, const IMouseMod& mod)
{
  mDragBand = -1;
  EndGesture();
}

void EqGraph::OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod)
{
  if (mDragBand < 0)
    return;
  const float fine = mod.S ? 0.1f : 1.f;
  // Relative moves, so that Shift gives fine control from where the handle is.
  mDragHz *= std::pow(kMaxHz / kMinHz, dX * fine / mPlot.W());
  mDragHz = std::clamp(mDragHz, kMinHz, kMaxHz);
  mDragDb = std::clamp(mDragDb - dY * fine / (0.5f * mPlot.H()) * kRangeDb, -24., 24.);
  SetParam(Param(mDragBand, kFreq), mDragHz);
  if (HasGain(Band(mDragBand).type))
    SetParam(Param(mDragBand, kGain), mDragDb);
}

void EqGraph::OnMouseDblClick(float x, float y, const IMouseMod& mod)
{
  const int b = HitBand(x, y);
  if (b >= 0)
  {
    // Remove the band (switch it off).
    BeginGesture({ Param(b, kOn) });
    SetParam(Param(b, kOn), 0.);
    EndGesture();
    if (mLink.getSolo() == b)
      mLink.setSolo(-1);
    return;
  }
  if (!mPlot.Contains(x, y))
    return;
  // Switch on the first free band here, as a bell.
  for (int f = 0; f < dsp::kEqBands; f++)
  {
    if (Band(f).on)
      continue;
    BeginGesture({ Param(f, kOn), Param(f, kType), Param(f, kFreq), Param(f, kGain), Param(f, kQ) });
    SetParam(Param(f, kType), static_cast<double>(EqType::Bell));
    SetParam(Param(f, kFreq), HzOf(x));
    SetParam(Param(f, kGain), std::clamp(DbOf(y), -24., 24.));
    SetParam(Param(f, kQ), 1.);
    SetParam(Param(f, kOn), 1.);
    EndGesture();
    mLink.setSelected(f);
    return;
  }
}

void EqGraph::OnMouseWheel(float x, float y, const IMouseMod& mod, float d)
{
  int b = HitBand(x, y);
  if (b < 0)
    b = mLink.getSelected();
  if (b < 0 || !Band(b).on)
    return;
  const double q = Band(b).q * std::pow(mod.S ? 1.02 : 1.1, d);
  BeginGesture({ Param(b, kQ) });
  SetParam(Param(b, kQ), q);
  EndGesture();
}

void EqGraph::OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx)
{
  if (!pSelectedMenu || mMenuBand < 0)
    return;
  const int t = pSelectedMenu->GetChosenItemIdx();
  if (t >= 0 && t < dsp::kNumEqTypes)
  {
    BeginGesture({ Param(mMenuBand, kType) });
    SetParam(Param(mMenuBand, kType), t);
    EndGesture();
  }
  mMenuBand = -1;
}

} // namespace vr::ui

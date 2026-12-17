// VibeReverb - decay editor (see DecayGraph.h).
#include "ui/DecayGraph.h"
#include "ui/Theme.h"

#include "IGraphics.h"
#include "dsp/DecayBands.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace vr::ui {

namespace th = vr::theme;

namespace {
constexpr double kFMin = 20.;
constexpr double kFMax = 20000.;
constexpr double kRtMin = vr::dsp::kMinRt60;
constexpr double kRtMax = vr::dsp::kMaxRt60;
constexpr float kPointRadius = 5.f;

void FormatFreq(double f, char* buf, size_t size)
{
  if (f >= 1000.)
    std::snprintf(buf, size, f >= 10000. ? "%.0fk" : "%.3gk", f / 1000.);
  else
    std::snprintf(buf, size, "%.0f", f);
}
} // namespace

DecayGraph::DecayGraph(const IRECT& bounds, int firstFreqParam, int firstRtParam, int numBands)
: IControl(bounds)
, mNumBands(numBands)
{
  // Values 0..n-1 are the band frequencies, n..2n-1 the RT60 values.
  SetNVals(2 * numBands);
  for (int k = 0; k < numBands; k++)
  {
    SetParamIdx(firstFreqParam + k, k);
    SetParamIdx(firstRtParam + k, numBands + k);
  }
  SetTooltip("Drag a point to set the decay time of its band. Ctrl+drag moves its frequency. Double-click resets it.");
}

double DecayGraph::Freq(int band) const { return GetParam(band)->FromNormalized(GetValue(band)); }
double DecayGraph::Rt(int band) const
{
  if (Manual())
    return GetParam(mNumBands + band)->FromNormalized(GetValue(mNumBands + band));
  return mShown[band];
}

void DecayGraph::SetModeFuncs(std::function<bool()> manual, std::function<void(Curve&)> effective, std::function<std::string()> title)
{
  mManual = std::move(manual);
  mEffective = std::move(effective);
  mTitle = std::move(title);
}

bool DecayGraph::IsDirty()
{
  // The computed curve follows the room parameters: redraw when it moves.
  if (mEffective && !Manual())
  {
    Curve now {};
    mEffective(now);
    bool changed = false;
    for (int k = 0; k < mNumBands; k++)
      changed |= std::abs(now[k] - mShown[k]) > 1e-4 * mShown[k];
    if (changed)
    {
      mShown = now;
      return true;
    }
  }
  return IControl::IsDirty();
}

float DecayGraph::XForFreq(double f) const
{
  return mPlot.L + mPlot.W() * static_cast<float>(std::log(f / kFMin) / std::log(kFMax / kFMin));
}

float DecayGraph::YForRt(double rt) const
{
  return mPlot.B - mPlot.H() * static_cast<float>(std::log(rt / kRtMin) / std::log(kRtMax / kRtMin));
}

double DecayGraph::FreqForX(float x) const
{
  const double t = std::clamp((x - mPlot.L) / mPlot.W(), 0.f, 1.f);
  return kFMin * std::pow(kFMax / kFMin, t);
}

double DecayGraph::RtForY(float y) const
{
  const double t = std::clamp((mPlot.B - y) / mPlot.H(), 0.f, 1.f);
  return kRtMin * std::pow(kRtMax / kRtMin, t);
}

void DecayGraph::OnResize()
{
  // Room for the RT60 labels on the left and the frequency labels below.
  mPlot = mRECT.GetReducedFromLeft(44.f).GetReducedFromBottom(24.f).GetReducedFromTop(28.f).GetReducedFromRight(12.f);
  SetDirty(false);
}

int DecayGraph::HitTest(float x, float y) const
{
  int best = -1;
  float bestD = 14.f; // pick radius in pixels
  for (int k = 0; k < mNumBands; k++)
  {
    const float dx = x - XForFreq(Freq(k));
    const float dy = y - YForRt(Rt(k));
    const float d = std::sqrt(dx * dx + dy * dy);
    if (d < bestD)
    {
      bestD = d;
      best = k;
    }
  }
  return best;
}

void DecayGraph::Draw(IGraphics& g)
{
  g.FillRoundRect(th::kPanel, mRECT, 6.f);
  g.DrawRoundRect(th::kLine, mRECT, 6.f);

  // Title and readout
  const IRECT top = IRECT(mPlot.L, mRECT.T, mPlot.R, mPlot.T);
  if (mEffective && !Manual())
    mEffective(mShown);
  const std::string title = mTitle ? mTitle() : std::string("Decay time (RT60) per band");
  g.DrawText(th::Label(EAlign::Near), title.c_str(), top);
  const int shown = mDrag >= 0 ? mDrag : mHover;
  if (shown >= 0)
  {
    char f[16], buf[64];
    FormatFreq(Freq(shown), f, sizeof(f));
    std::snprintf(buf, sizeof(buf), "Band %d  \xC2\xB7  %s Hz  \xC2\xB7  %.2f s", shown + 1, f, Rt(shown));
    g.DrawText(th::Value(EAlign::Far).WithFGColor(th::kAccent), buf, top);
  }

  // Grid: frequencies
  static const double freqGrid[] = { 50., 100., 200., 500., 1000., 2000., 5000., 10000. };
  for (double f : freqGrid)
  {
    const float x = XForFreq(f);
    g.DrawLine(th::kLine, x, mPlot.T, x, mPlot.B);
    char buf[16];
    FormatFreq(f, buf, sizeof(buf));
    g.DrawText(th::Value().WithFGColor(th::kTextSecondary), buf, IRECT(x - 20.f, mPlot.B + 4.f, x + 20.f, mPlot.B + 20.f));
  }
  // Grid: RT60
  static const double rtGrid[] = { 0.2, 0.5, 1., 2., 5., 10., 20. };
  for (double rt : rtGrid)
  {
    const float y = YForRt(rt);
    g.DrawLine(th::kLine, mPlot.L, y, mPlot.R, y);
    char buf[16];
    std::snprintf(buf, sizeof(buf), rt < 1. ? "%.1f s" : "%.0f s", rt);
    g.DrawText(th::Value(EAlign::Far).WithFGColor(th::kTextSecondary), buf, IRECT(mRECT.L, y - 8.f, mPlot.L - 6.f, y + 8.f));
  }
  g.DrawRect(th::kLine, mPlot);

  // Curve: straight segments in the log-log plane, flat beyond the outer bands.
  float px = mPlot.L, py = YForRt(Rt(0));
  for (int k = 0; k < mNumBands; k++)
  {
    const float x = XForFreq(Freq(k));
    const float y = YForRt(Rt(k));
    g.DrawLine(th::kAccent, px, py, x, y, nullptr, 2.f);
    px = x;
    py = y;
  }
  g.DrawLine(th::kAccent, px, py, mPlot.R, py, nullptr, 2.f);

  // Points
  for (int k = 0; k < mNumBands; k++)
  {
    const float x = XForFreq(Freq(k));
    const float y = YForRt(Rt(k));
    const bool active = (k == mHover || k == mDrag);
    if (!Manual())
    {
      // Computed values: small solid dots (only the frequency can be dragged).
      g.FillCircle(th::kAccent, x, y, active ? 4.f : 3.f);
      continue;
    }
    const float r = active ? kPointRadius + 2.f : kPointRadius;
    g.FillCircle(active ? th::kAccent : th::kPanel, x, y, r);
    g.DrawCircle(th::kAccent, x, y, r, nullptr, 1.5f);
  }
}

void DecayGraph::SetBand(int band, double freq, double rt, bool setFreq, bool setRt)
{
  if (setFreq)
  {
    // Keep the band order and the minimum spacing of the filter design.
    const double spacing = std::pow(2., vr::dsp::kMinBandSpacingOct);
    const double lo = band > 0 ? Freq(band - 1) * spacing : kFMin;
    const double hi = band < mNumBands - 1 ? Freq(band + 1) / spacing : kFMax;
    freq = std::clamp(freq, lo, std::max(lo, hi));
    SetValue(GetParam(band)->ToNormalized(freq), band);
    SetDirty(true, band);
  }
  if (setRt)
  {
    rt = std::clamp(rt, kRtMin, kRtMax);
    SetValue(GetParam(mNumBands + band)->ToNormalized(rt), mNumBands + band);
    SetDirty(true, mNumBands + band);
  }
}

void DecayGraph::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mDrag = HitTest(x, y);
  if (mDrag < 0)
    return;
  mDragFreq = mod.C || !Manual(); // computed decay: only the frequency can move
  mDragX = XForFreq(Freq(mDrag));
  mDragY = YForRt(Rt(mDrag));
  GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx(mDragFreq ? mDrag : mNumBands + mDrag));
  SetDirty(false);
}

void DecayGraph::OnMouseUp(float x, float y, const IMouseMod& mod)
{
  if (mDrag >= 0)
    GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx(mDragFreq ? mDrag : mNumBands + mDrag));
  mDrag = -1;
  SetDirty(false);
}

void DecayGraph::OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod)
{
  if (mDrag < 0)
    return;
  const float gearing = mod.S ? 0.1f : 1.f;
  if (mDragFreq)
  {
    mDragX += dX * gearing;
    SetBand(mDrag, FreqForX(mDragX), 0., true, false);
  }
  else
  {
    mDragY += dY * gearing;
    SetBand(mDrag, 0., RtForY(mDragY), false, true);
  }
}

void DecayGraph::OnMouseDblClick(float x, float y, const IMouseMod& mod)
{
  const int band = HitTest(x, y);
  if (band < 0)
    return;
  for (int v : { band, mNumBands + band })
  {
    if (v >= mNumBands && !Manual())
      continue;
    GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx(v));
    SetValue(GetParam(v)->GetDefault(true), v);
    SetDirty(true, v);
    GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx(v));
  }
}

void DecayGraph::OnMouseWheel(float x, float y, const IMouseMod& mod, float d)
{
  const int band = HitTest(x, y);
  if (band < 0 || !Manual())
    return;
  const double factor = std::pow(mod.S ? 1.01 : 1.05, d);
  GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx(mNumBands + band));
  SetBand(band, 0., Rt(band) * factor, false, true);
  GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx(mNumBands + band));
}

void DecayGraph::OnMouseOver(float x, float y, const IMouseMod& mod)
{
  const int h = HitTest(x, y);
  if (h != mHover)
  {
    mHover = h;
    SetDirty(false);
  }
}

void DecayGraph::OnMouseOut()
{
  mHover = -1;
  SetDirty(false);
}

} // namespace vr::ui

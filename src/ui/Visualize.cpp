// VibeReverb - Visualize tab (see Visualize.h).
#include "ui/Visualize.h"

#include "ui/Theme.h"

#include "IGraphics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace vr::ui {

namespace th = vr::theme;

namespace {

constexpr float kTitleH = 28.f;
constexpr float kShownFloorDb = -72.f; // bottom of the waterfall level axis
constexpr float kEdcFloorDb = -70.f;   // bottom of the EDC axis

/** "125", "1k", "2.5k", "16k". */
std::string ShortHz(double f)
{
  char buf[16];
  if (f >= 1000.)
  {
    const double k = f / 1000.;
    std::snprintf(buf, sizeof(buf), std::abs(k - std::round(k)) < 0.05 ? "%.0fk" : "%.1fk", k);
  }
  else
  {
    std::snprintf(buf, sizeof(buf), "%.0f", f);
  }
  return buf;
}

std::string Seconds(double s)
{
  char buf[16];
  std::snprintf(buf, sizeof(buf), s < 10. ? "%.2f s" : "%.1f s", s);
  return buf;
}

double XToFreq(const IRECT& r, float x)
{
  using A = dsp::ImpulseAnalysis;
  const double t = std::clamp((x - r.L) / std::max(1.f, r.W()), 0.f, 1.f);
  return A::kMinHz * std::pow(A::kMaxHz / A::kMinHz, t);
}

float FreqToX(const IRECT& r, double f)
{
  using A = dsp::ImpulseAnalysis;
  return r.L + r.W() * static_cast<float>(std::log(f / A::kMinHz) / std::log(A::kMaxHz / A::kMinHz));
}

void DrawStatus(IGraphics& g, const IRECT& r, const std::string& status)
{
  g.DrawText(th::Label(), status.c_str(), r);
}

} // namespace

// ---------------------------------------------------------------------------
// WaterfallView
// ---------------------------------------------------------------------------

WaterfallView::WaterfallView(const IRECT& bounds, VisualizeSource source)
: IControl(bounds)
, mSource(std::move(source))
{
  SetTooltip("Drag to turn the view, mouse wheel to zoom in time, click to choose a band, double-click to reset");
}

bool WaterfallView::IsDirty()
{
  if (++mFrames >= 10)
  {
    mFrames = 0;
    if (mSource.analysis() != mShown || mSource.status() != mShownStatus || mSource.getBand() != mShownBand)
      return true;
  }
  return IControl::IsDirty();
}

WaterfallView::Frame WaterfallView::Layout(const dsp::ImpulseAnalysis& a) const
{
  Frame f;
  // Room for the frequency labels under the front slice and the time labels on its right.
  const IRECT area = mRECT.GetReducedFromTop(kTitleH).GetReducedFromBottom(26.f).GetReducedFromLeft(16.f).GetReducedFromRight(56.f);
  const float rad = mAngleDeg * 3.14159265f / 180.f;
  const float len = mDepth * std::min(area.W(), area.H() * 1.6f);
  f.dx = len * std::cos(rad);
  f.dy = len * std::sin(rad);
  f.plot = IRECT(area.L, area.T, area.R - f.dx, area.B - f.dy);
  f.shown = std::clamp(static_cast<int>(std::lround(a.slices * mZoom)), std::min(6, a.slices), a.slices);
  return f;
}

int WaterfallView::BandAtX(const dsp::ImpulseAnalysis& a, float x) const
{
  const Frame f = Layout(a);
  // The click is taken on the middle slice's frequency axis.
  const double hz = XToFreq(f.plot, x - 0.5f * f.dx);
  int best = 0;
  for (int k = 1; k < dsp::kNumDecayBands; k++)
    if (std::abs(std::log(a.freqs[k] / hz)) < std::abs(std::log(a.freqs[best] / hz)))
      best = k;
  return best;
}

void WaterfallView::Draw(IGraphics& g)
{
  mShown = mSource.analysis();
  mShownStatus = mSource.status();
  mShownBand = mSource.getBand();

  g.FillRect(th::kPanel, mRECT);
  g.DrawRect(th::kLine, mRECT);
  g.DrawText(th::Label(EAlign::Near), "Waterfall: time x frequency x level of the reverb (wet, before the EQ)",
             mRECT.GetFromTop(kTitleH).GetReducedFromLeft(12.f).GetReducedFromRight(12.f));

  if (!mShown || mShown->slices < 2)
  {
    DrawStatus(g, mRECT, mShownStatus.empty() ? std::string("No response yet") : mShownStatus);
    return;
  }
  const dsp::ImpulseAnalysis& a = *mShown;
  const Frame f = Layout(a);
  const int n = f.shown;
  const float hAmp = f.plot.H();
  const int band = std::clamp(mShownBand, 0, dsp::kNumDecayBands - 1);
  const int bandCol = std::clamp(static_cast<int>(std::floor(std::log(a.freqs[band] / dsp::ImpulseAnalysis::kMinHz)
                                                             / std::log(dsp::ImpulseAnalysis::kMaxHz / dsp::ImpulseAnalysis::kMinHz)
                                                             * dsp::ImpulseAnalysis::kColumns)),
                                 0, dsp::ImpulseAnalysis::kColumns - 1);
  constexpr int kCols = dsp::ImpulseAnalysis::kColumns;

  // Back to front: each slice is filled, so it hides what is behind it.
  for (int s = 0; s < n; s++)
  {
    const float t = n > 1 ? static_cast<float>(s) / (n - 1) : 0.f;
    const float ox = t * f.dx, oy = t * f.dy;
    const float base = f.plot.B + oy;
    auto px = [&](int c) { return f.plot.L + ox + f.plot.W() * (c + 0.5f) / kCols; };
    auto py = [&](int c) {
      const float db = std::max(kShownFloorDb, a.At(s, c));
      return base - hAmp * (db - kShownFloorDb) / -kShownFloorDb;
    };
    g.PathMoveTo(px(0), base);
    for (int c = 0; c < kCols; c++)
      g.PathLineTo(px(c), py(c));
    g.PathLineTo(px(kCols - 1), base);
    g.PathClose();
    g.PathFill(th::kPanel);
    g.PathMoveTo(px(0), py(0));
    for (int c = 1; c < kCols; c++)
      g.PathLineTo(px(c), py(c));
    const bool first = s == 0, last = s == n - 1;
    g.PathStroke(first || last ? th::kTextSecondary : th::kTextSecondary.WithOpacity(0.55f), first || last ? 1.f : 0.8f);
    // Selected band: a navy mark on this slice.
    const float bx = px(bandCol), by = py(bandCol);
    g.DrawLine(th::kAccent, bx, by, bx, base, nullptr, 1.f);
    g.FillCircle(th::kAccent, bx, by, 2.f);
  }

  // Frequency labels under the front slice.
  const IRECT front = f.plot.GetTranslated(f.dx, f.dy);
  for (double hz : { 50., 100., 200., 500., 1000., 2000., 5000., 10000. })
  {
    const float x = FreqToX(front, hz);
    g.DrawLine(th::kLine, x, front.B, x, front.B + 4.f, nullptr, 1.f);
    g.DrawText(th::Label().WithSize(11.f), ShortHz(hz).c_str(), IRECT(x - 20.f, front.B + 4.f, x + 20.f, front.B + 20.f));
  }
  // Time along the depth axis, on the right of the slices.
  const double shownS = a.sliceStepS * (n - 1);
  for (int i = 0; i <= 2; i++)
  {
    const float t = 0.5f * i;
    const float x = f.plot.R + t * f.dx + 6.f, y = f.plot.B + t * f.dy;
    g.DrawText(th::Label(EAlign::Near).WithSize(11.f), Seconds(shownS * t).c_str(), IRECT(x, y - 8.f, x + 52.f, y + 8.f));
  }
  // Band name next to its mark on the front slice.
  const float bx = front.L + front.W() * (bandCol + 0.5f) / kCols;
  g.DrawText(th::Value().WithFGColor(th::kAccent), (ShortHz(a.freqs[band]) + " Hz").c_str(),
             IRECT(bx - 40.f, front.B + 18.f, bx + 40.f, front.B + 34.f).GetVShifted(-2.f));

  if (!mShownStatus.empty())
    g.DrawText(th::Label(EAlign::Far), mShownStatus.c_str(), mRECT.GetFromTop(kTitleH).GetReducedFromRight(12.f));
}

void WaterfallView::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mDragged = false;
}

void WaterfallView::OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod)
{
  mDragged = true;
  mAngleDeg = std::clamp(mAngleDeg - 0.4f * dX, 10.f, 80.f);
  mDepth = std::clamp(mDepth + 0.003f * dY, 0.15f, 0.7f);
  SetDirty(false);
}

void WaterfallView::OnMouseUp(float x, float y, const IMouseMod& mod)
{
  if (!mDragged && mShown && mShown->slices >= 2 && mSource.setBand)
    mSource.setBand(BandAtX(*mShown, x));
  SetDirty(false);
}

void WaterfallView::OnMouseWheel(float x, float y, const IMouseMod& mod, float d)
{
  mZoom = std::clamp(mZoom * std::pow(0.85f, d), 0.1f, 1.f);
  SetDirty(false);
}

void WaterfallView::OnMouseDblClick(float x, float y, const IMouseMod& mod)
{
  mAngleDeg = 35.f;
  mDepth = 0.42f;
  mZoom = 1.f;
  SetDirty(false);
}

// ---------------------------------------------------------------------------
// EdcView
// ---------------------------------------------------------------------------

EdcView::EdcView(const IRECT& bounds, VisualizeSource source)
: IControl(bounds)
, mSource(std::move(source))
{
}

bool EdcView::IsDirty()
{
  if (++mFrames >= 10)
  {
    mFrames = 0;
    if (mSource.analysis() != mShown || mSource.status() != mShownStatus || mSource.getBand() != mShownBand)
      return true;
  }
  return IControl::IsDirty();
}

IRECT EdcView::ChipsRect() const
{
  return mRECT.GetReducedFromLeft(12.f).GetReducedFromRight(12.f).GetFromBottom(36.f).GetFromTop(24.f);
}

IRECT EdcView::Plot() const
{
  // Title, plot, two lines of measurements, the band chips.
  return mRECT.GetReducedFromTop(kTitleH + 4.f).GetReducedFromBottom(36.f + 44.f + 18.f).GetReducedFromLeft(44.f).GetReducedFromRight(14.f);
}

void EdcView::Draw(IGraphics& g)
{
  mShown = mSource.analysis();
  mShownStatus = mSource.status();
  mShownBand = std::clamp(mSource.getBand(), 0, dsp::kNumDecayBands - 1);

  g.FillRect(th::kPanel, mRECT);
  g.DrawRect(th::kLine, mRECT);
  g.DrawText(th::Label(EAlign::Near), "Energy decay per band (Schroeder)", mRECT.GetFromTop(kTitleH).GetReducedFromLeft(12.f).GetReducedFromRight(12.f));

  const IRECT p = Plot();
  // Level grid every 10 dB.
  for (int db = 0; db >= static_cast<int>(kEdcFloorDb); db -= 10)
  {
    const float y = p.T + p.H() * db / kEdcFloorDb;
    g.DrawLine(th::kLine, p.L, y, p.R, y, nullptr, 1.f);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%d dB", db);
    g.DrawText(th::Label(EAlign::Far).WithSize(11.f), buf, IRECT(p.L - 44.f, y - 8.f, p.L - 4.f, y + 8.f));
  }

  // Band chips (always drawn, so a band can be chosen while rendering).
  const IRECT chips = ChipsRect();
  for (int k = 0; k < dsp::kNumDecayBands; k++)
  {
    const IRECT c = chips.SubRectHorizontal(dsp::kNumDecayBands, k).GetHPadded(-1.f);
    const bool sel = k == mShownBand;
    g.FillRoundRect(sel ? th::kAccent : th::kPanel, c, 3.f);
    g.DrawRoundRect(sel ? th::kAccent : th::kLine, c, 3.f);
    const double hz = mShown ? mShown->freqs[k] : dsp::DefaultBandFreqs()[k];
    g.DrawText(th::Value().WithSize(11.f).WithFGColor(sel ? th::kPanel : th::kText), ShortHz(hz).c_str(), c);
  }

  if (!mShown || mShown->edcDb[0].empty())
  {
    DrawStatus(g, p, mShownStatus.empty() ? std::string("No response yet") : mShownStatus);
    return;
  }
  const dsp::ImpulseAnalysis& a = *mShown;

  // Time axis: up to the length rendered.
  const double tMax = std::max(0.1, a.lengthS);
  auto X = [&](double t) { return p.L + p.W() * static_cast<float>(t / tMax); };
  auto Y = [&](double db) { return p.T + p.H() * static_cast<float>(std::clamp(db, static_cast<double>(kEdcFloorDb), 0.) / kEdcFloorDb); };
  const double tick = tMax > 6. ? 2. : (tMax > 3. ? 1. : (tMax > 1.2 ? 0.5 : 0.2));
  for (double t = 0.; t <= tMax + 1e-9; t += tick)
    g.DrawText(th::Label().WithSize(11.f), Seconds(t).c_str(), IRECT(X(t) - 24.f, p.B + 2.f, X(t) + 24.f, p.B + 16.f));

  // Curves: every band in grey, then the selected one in navy.
  auto curve = [&](int k, const IColor& color, float thickness) {
    const auto& c = a.edcDb[k];
    bool started = false;
    for (size_t i = 0; i < c.size(); i++)
    {
      const float x = X(i * dsp::ImpulseAnalysis::kEdcStepS), y = Y(c[i]);
      if (!started) { g.PathMoveTo(x, y); started = true; }
      else g.PathLineTo(x, y);
      if (c[i] < kEdcFloorDb)
        break;
    }
    g.PathStroke(color, thickness);
  };
  for (int k = 0; k < dsp::kNumDecayBands; k++)
    if (k != mShownBand)
      curve(k, th::kTextSecondary.WithOpacity(0.35f), 1.f);
  curve(mShownBand, th::kAccent, 2.f);

  // Target decay of the selected band: a dotted line through the curve's -5 dB point.
  const int k = mShownBand;
  const double target = a.targetRt60[k];
  if (target > 0.)
  {
    double t5 = 0.;
    const auto& c = a.edcDb[k];
    for (size_t i = 0; i < c.size(); i++)
      if (c[i] <= -5.f) { t5 = i * dsp::ImpulseAnalysis::kEdcStepS; break; }
    const double tEnd = std::min(tMax, t5 + target); // 60 dB lower, or the end of the axis
    g.DrawDottedLine(th::kAccent, X(t5), Y(-5.), X(tEnd), Y(-5. - 60. * (tEnd - t5) / target), nullptr, 1.f, 4.f);
  }

  // Measurements of the selected band.
  char line1[128], line2[128];
  const std::string band = ShortHz(a.freqs[k]) + " Hz";
  if (a.t30[k] > 0.)
    std::snprintf(line1, sizeof(line1), "%s: T30 measured %s, target %s", band.c_str(), Seconds(a.t30[k]).c_str(), Seconds(target).c_str());
  else
    std::snprintf(line1, sizeof(line1), "%s: decay too short to measure T30 (target %s)", band.c_str(), Seconds(target).c_str());
  std::snprintf(line2, sizeof(line2), "T20 %s    EDT %s    dotted: target slope",
                a.t20[k] > 0. ? Seconds(a.t20[k]).c_str() : "-", a.edt[k] > 0. ? Seconds(a.edt[k]).c_str() : "-");
  const IRECT info = IRECT(mRECT.L + 12.f, p.B + 20.f, mRECT.R - 12.f, p.B + 62.f);
  g.DrawText(th::Body().WithFGColor(th::kAccent), line1, info.SubRectVertical(2, 0));
  g.DrawText(th::Label(EAlign::Near), line2, info.SubRectVertical(2, 1));

  if (!mShownStatus.empty())
    g.DrawText(th::Label(EAlign::Far), mShownStatus.c_str(), mRECT.GetFromTop(kTitleH).GetReducedFromRight(12.f));
}

void EdcView::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  const IRECT chips = ChipsRect();
  if (chips.Contains(x, y) && mSource.setBand)
  {
    const int k = std::clamp(static_cast<int>((x - chips.L) / chips.W() * dsp::kNumDecayBands), 0, dsp::kNumDecayBands - 1);
    mSource.setBand(k);
    SetDirty(false);
  }
}

} // namespace vr::ui

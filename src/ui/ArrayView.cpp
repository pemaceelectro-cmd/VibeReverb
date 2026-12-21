// VibeReverb - top view of the microphone array (see ArrayView.h).
#include "ui/ArrayView.h"

#include "ui/Theme.h"

#include "IGraphics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace vr::ui {

namespace th = vr::theme;

namespace {

bool SameArray(const spatial::MicArray& a, const spatial::MicArray& b)
{
  if (a.count != b.count || a.format != b.format)
    return false;
  for (int k = 0; k < a.count; k++)
  {
    const auto& x = a.caps[k];
    const auto& y = b.caps[k];
    if ((x.position - y.position).Length() > 1e-9 || (x.axis - y.axis).Length() > 1e-9 || x.pattern != y.pattern
        || x.headRadius != y.headRadius)
      return false;
    for (int o = 0; o < spatial::kNumOutputs; o++)
      if (a.mix[o][k] != b.mix[o][k])
        return false;
  }
  return true;
}

} // namespace

ArrayView::ArrayView(const IRECT& bounds, std::function<spatial::MicArray()> getArray, std::function<std::string()> caption)
: IControl(bounds)
, mGetArray(std::move(getArray))
, mCaption(std::move(caption))
{
  mIgnoreMouse = true;
}

bool ArrayView::IsDirty()
{
  if (mGetArray && !SameArray(mGetArray(), mShown))
    return true;
  if (mCaption && mCaption() != mShownCaption)
    return true;
  return IControl::IsDirty();
}

void ArrayView::DrawPattern(IGraphics& g, float cx, float cy, const spatial::Capsule& cap, float radius, bool negativeLobe)
{
  // Limacon r(t) = p + (1 - p) cos t around the capsule axis (screen y points to the back).
  const double p = cap.pattern;
  const double ax = cap.axis.x, ay = cap.axis.y;
  constexpr int kSteps = 96;
  bool started = false;
  for (int i = 0; i <= kSteps; i++)
  {
    const double t = 2. * 3.14159265358979 * i / kSteps;
    double r = p + (1. - p) * std::cos(t);
    r = negativeLobe ? std::max(0., -r) : std::max(0., r);
    // Direction at angle t from the axis; a negative lobe points the opposite way.
    const double c = std::cos(t), s = std::sin(t);
    double dx = ax * c - ay * s, dy = ax * s + ay * c;
    if (negativeLobe)
    {
      dx = -dx;
      dy = -dy;
    }
    const float x = cx + static_cast<float>(dx * r) * radius;
    const float y = cy + static_cast<float>(dy * r) * radius;
    if (!started)
    {
      g.PathMoveTo(x, y);
      started = true;
    }
    else
    {
      g.PathLineTo(x, y);
    }
  }
  g.PathClose();
}

void ArrayView::Draw(IGraphics& g)
{
  mShown = mGetArray ? mGetArray() : spatial::MicArray {};
  mShownCaption = mCaption ? mCaption() : std::string();
  const spatial::MicArray& a = mShown;

  g.FillRect(th::kPanel, mRECT);
  g.DrawRect(th::kLine, mRECT);

  const IRECT caption = mRECT.GetFromBottom(28.f).GetReducedFromLeft(12.f).GetReducedFromRight(12.f);
  const IRECT area = mRECT.GetReducedFromBottom(28.f).GetPadded(-24.f);

  // Front of the room at the top.
  g.DrawText(th::Label(), "Front (towards the source)", mRECT.GetFromTop(24.f));
  const float fx = area.MW();
  g.DrawLine(th::kTextSecondary, fx, area.T + 14.f, fx, area.T, nullptr, 1.f);
  g.DrawLine(th::kTextSecondary, fx - 4.f, area.T + 5.f, fx, area.T, nullptr, 1.f);
  g.DrawLine(th::kTextSecondary, fx + 4.f, area.T + 5.f, fx, area.T, nullptr, 1.f);

  if (a.format == spatial::OutputFormat::Binaural)
  {
    DrawHead(g, area, a);
    g.DrawText(th::Label(EAlign::Near), mShownCaption.c_str(), caption);
    return;
  }

  // Scale: the capsules are spread over the area, the patterns keep a fixed size.
  double extent = 0.;
  for (int k = 0; k < a.count; k++)
    extent = std::max({ extent, std::abs(a.caps[k].position.x), std::abs(a.caps[k].position.y) });
  const float half = 0.5f * std::min(area.W(), area.H());
  const float radius = std::max(20.f, half * (extent > 1e-6 ? (a.count > 3 ? 0.17f : 0.32f) : 0.62f));
  const float spread = half - radius - 8.f;
  const float scale = extent > 1e-6 ? spread / static_cast<float>(extent) : 0.f;
  const float cx = area.MW(), cy = area.MH() + (a.count == 3 ? 0.35f * spread : 0.f);

  // Patterns: both lobes drawn alike (a figure-8 picks up as much behind as in
  // front, with the opposite polarity), each marked with its sign when the rear lobe is sizeable.
  for (int pass = 0; pass < 2; pass++)
  {
    const bool negative = pass == 0;
    for (int k = 0; k < a.count; k++)
    {
      const auto& cap = a.caps[k];
      if (negative && cap.pattern >= 0.5)
        continue;
      const float px = cx + static_cast<float>(cap.position.x) * scale;
      const float py = cy + static_cast<float>(cap.position.y) * scale;
      DrawPattern(g, px, py, cap, radius, negative);
      g.PathFill(th::kAccentSoft);
      DrawPattern(g, px, py, cap, radius, negative);
      g.PathStroke(th::kAccent, 1.5f);
    }
  }
  for (int k = 0; k < a.count; k++)
  {
    const auto& cap = a.caps[k];
    const double rear = 1. - 2. * cap.pattern; // size of the rear lobe relative to the front one
    if (rear < 0.3)
      continue;
    const float px = cx + static_cast<float>(cap.position.x) * scale;
    const float py = cy + static_cast<float>(cap.position.y) * scale;
    const float ux = static_cast<float>(cap.axis.x), uy = static_cast<float>(cap.axis.y);
    // Signs beside the middle of each lobe, off the axis so they do not cover the capsule line.
    const float front = 0.55f * radius, back = 0.55f * radius * static_cast<float>(rear);
    const float side = 0.22f * radius;
    auto sign = [&](const char* text, float along) {
      const float x = px + ux * along - uy * side, y = py + uy * along + ux * side;
      g.DrawText(th::Value().WithFGColor(th::kAccent), text, IRECT(x - 8.f, y - 9.f, x + 8.f, y + 9.f));
    };
    sign("+", front);
    sign("\xE2\x88\x92", -back); // minus sign
  }

  // Capsules and labels (label on the side away from the axis).
  for (int k = 0; k < a.count; k++)
  {
    const auto& cap = a.caps[k];
    const float px = cx + static_cast<float>(cap.position.x) * scale;
    const float py = cy + static_cast<float>(cap.position.y) * scale;
    g.FillCircle(th::kAccent, px, py, 4.f);
    g.DrawLine(th::kAccent, px, py, px + static_cast<float>(cap.axis.x) * 14.f, py + static_cast<float>(cap.axis.y) * 14.f, nullptr, 2.f);
    const float lx = px - static_cast<float>(cap.axis.x) * 16.f + (a.count > 1 && extent < 1e-6 ? (k == 0 ? -14.f : 14.f) : 0.f);
    const float ly = py - static_cast<float>(cap.axis.y) * 16.f;
    g.DrawText(th::Value().WithFGColor(th::kAccent), a.labels[k], IRECT(lx - 10.f, ly - 9.f, lx + 10.f, ly + 9.f));
  }

  // Spacing between the left and right capsules, drawn under them.
  if (a.count >= 2)
  {
    const double d = (a.caps[0].position - a.caps[1].position).Length();
    if (d > 1e-6)
    {
      const float x0 = cx + static_cast<float>(a.caps[0].position.x) * scale;
      const float x1 = cx + static_cast<float>(a.caps[1].position.x) * scale;
      const float y = cy + static_cast<float>(a.caps[0].position.y) * scale + radius * 0.55f;
      g.DrawLine(th::kTextSecondary, x0, y, x1, y, nullptr, 1.f);
      g.DrawLine(th::kTextSecondary, x0, y - 4.f, x0, y + 4.f, nullptr, 1.f);
      g.DrawLine(th::kTextSecondary, x1, y - 4.f, x1, y + 4.f, nullptr, 1.f);
      char buf[32];
      std::snprintf(buf, sizeof(buf), d < 1. ? "%.0f cm" : "%.2f m", d < 1. ? d * 100. : d);
      g.DrawText(th::Value(), buf, IRECT(0.5f * (x0 + x1) - 40.f, y + 4.f, 0.5f * (x0 + x1) + 40.f, y + 20.f));
    }
  }

  g.DrawText(th::Label(EAlign::Near), mShownCaption.c_str(), caption);
}

void ArrayView::DrawHead(IGraphics& g, const IRECT& area, const spatial::MicArray& a)
{
  // Head seen from above, nose to the front, ears on their axes (+/-100 degrees).
  const float r = 0.28f * std::min(area.W(), area.H());
  const float cx = area.MW(), cy = area.MH() + 0.08f * r;
  g.FillCircle(th::kHover, cx, cy, r);
  g.DrawCircle(th::kTextSecondary, cx, cy, r, nullptr, 1.5f);
  g.PathMoveTo(cx - 0.14f * r, cy - 0.98f * r);
  g.PathLineTo(cx, cy - 1.18f * r);
  g.PathLineTo(cx + 0.14f * r, cy - 0.98f * r);
  g.PathStroke(th::kTextSecondary, 1.5f);
  for (int ear = 0; ear < 2; ear++)
  {
    const auto& cap = a.caps[2 * ear];
    const float ex = cx + static_cast<float>(cap.axis.x) * r, ey = cy + static_cast<float>(cap.axis.y) * r;
    g.FillEllipse(ear == 0 ? th::kPanel : th::kAccent, IRECT(ex - 5.f, ey - 11.f, ex + 5.f, ey + 11.f));
    g.DrawEllipse(th::kAccent, IRECT(ex - 5.f, ey - 11.f, ex + 5.f, ey + 11.f), nullptr, 1.5f);
    const float lx = cx + static_cast<float>(cap.axis.x) * (r + 26.f);
    const float ly = cy + static_cast<float>(cap.axis.y) * (r + 26.f);
    g.DrawText(th::Value().WithFGColor(th::kAccent), ear == 0 ? "L" : "R", IRECT(lx - 10.f, ly - 9.f, lx + 10.f, ly + 9.f));
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "Head radius %.2f cm", a.caps[0].headRadius * 100.);
  g.DrawText(th::Value(), buf, IRECT(cx - 100.f, cy + r + 12.f, cx + 100.f, cy + r + 30.f));
}

} // namespace vr::ui

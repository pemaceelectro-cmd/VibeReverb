// VibeReverb - plan view (see PlanView.h).
#include "ui/PlanView.h"
#include "ui/Theme.h"

#include "IGraphics.h"

#include <algorithm>
#include <cmath>

namespace vr::ui {

namespace th = vr::theme;

namespace {
constexpr float kPi = 3.14159265f;
constexpr float kListenerRadius = 7.f;
constexpr float kSourceRadius = 6.f;
constexpr float kEdgeGrab = 6.f;   // pixels on each side of a room edge
constexpr double kMinDistance = 0.05; // positions stay this far inside the walls (m)

/** Heading (degrees, 0 = up, clockwise) to a screen direction. */
struct Dir { float x, y; };
Dir Heading(float deg)
{
  const float r = deg * kPi / 180.f;
  return { std::sin(r), -std::cos(r) };
}
} // namespace

PlanView::PlanView(const IRECT& bounds, const int (&params)[kNumVals], std::function<std::string()> info)
: IControl(bounds)
, mInfo(std::move(info))
{
  SetNVals(kNumVals);
  for (int v = 0; v < kNumVals; v++)
    SetParamIdx(params[v], v);
  SetTooltip("Drag the source (S) or the listener. Ctrl+drag the listener to turn it, or use the mouse wheel. "
             "Drag the right or bottom wall to resize the room.");
}

double PlanView::Val(int v) const { return GetParam(v)->FromNormalized(GetValue(v)); }

void PlanView::SetVal(int v, double value)
{
  const IParam* p = GetParam(v);
  SetValue(p->ToNormalized(std::clamp(value, p->GetMin(), p->GetMax())), v);
  SetDirty(true, v);
}

void PlanView::BeginGesture(std::initializer_list<int> vals)
{
  mGestureVals.assign(vals.begin(), vals.end());
  for (int v : mGestureVals)
    GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx(v));
}

void PlanView::EndGesture()
{
  for (int v : mGestureVals)
    GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx(v));
  mGestureVals.clear();
}

void PlanView::OnResize()
{
  // The bottom row holds the information line.
  mArea = mRECT.GetPadded(-12.f).GetReducedFromBottom(20.f);
  mMapW = mMapL = 0.;
  SetDirty(false);
}

double PlanView::ArraySignature() const
{
  if (!mArrayFunc)
    return 0.;
  const spatial::MicArray a = mArrayFunc();
  double sig = a.count;
  for (int k = 0; k < a.count; k++)
  {
    const auto& c = a.caps[k];
    sig += (k + 1) * (c.position.x * 3.1 + c.position.y * 5.3 + c.axis.x * 7.7 + c.axis.y * 11.3 + c.pattern * 13.1);
  }
  return sig;
}

bool PlanView::IsDirty()
{
  if (ArraySignature() != mArraySignature)
    return true;
  // The information line depends on parameters not linked to this control (height, Size...).
  if (mInfo && mInfo() != mLastInfo)
    return true;
  return IControl::IsDirty();
}

void PlanView::ComputeMapping()
{
  // During an edge drag the scale stays fixed, so the edge follows the mouse.
  if (mDrag != Target::EdgeRight && mDrag != Target::EdgeBottom)
  {
    mMapW = Val(kW);
    mMapL = Val(kL);
  }
  const double w = std::max(1., mMapW), l = std::max(1., mMapL);
  mScale = static_cast<float>(std::min((mArea.W() - 24.) / w, (mArea.H() - 16.) / l));
  mOrigin.x = mArea.MW() - static_cast<float>(w) * mScale * 0.5f;
  mOrigin.y = mArea.T + 8.f;
}

PlanView::Target PlanView::HitTest(float x, float y) const
{
  const double w = Val(kW), l = Val(kL);
  auto isNear = [&](double mx, double my, float r) {
    const float dx = x - PX(mx), dy = y - PY(my);
    return dx * dx + dy * dy <= r * r;
  };
  if (isNear(std::clamp(Val(kLisX), 0., w), std::clamp(Val(kLisY), 0., l), kListenerRadius + 5.f))
    return Target::Listener;
  if (isNear(std::clamp(Val(kSrcX), 0., w), std::clamp(Val(kSrcY), 0., l), kSourceRadius + 6.f))
    return Target::Source;
  const float right = PX(w), bottom = PY(l);
  if (std::abs(x - right) <= kEdgeGrab && y >= PY(0.) && y <= bottom)
    return Target::EdgeRight;
  if (std::abs(y - bottom) <= kEdgeGrab && x >= PX(0.) && x <= right)
    return Target::EdgeBottom;
  return Target::None;
}

void PlanView::Draw(IGraphics& g)
{
  ComputeMapping();
  g.FillRoundRect(th::kPanel, mRECT, 6.f);
  g.DrawRoundRect(th::kLine, mRECT, 6.f);

  const double w = Val(kW), l = Val(kL);
  const IRECT room(PX(0.), PY(0.), PX(w), PY(l));

  // Grid: a metric step that gives 30 px or more between lines.
  static const double kSteps[] = { 0.5, 1., 2., 5., 10., 20., 50. };
  double step = 50.;
  for (double s : kSteps)
    if (s * mScale >= 30.f) { step = s; break; }
  const IColor grid = th::kLine.WithOpacity(0.6f);
  for (double gx = step; gx < w - 1e-6; gx += step)
    g.DrawLine(grid, PX(gx), room.T, PX(gx), room.B);
  for (double gy = step; gy < l - 1e-6; gy += step)
    g.DrawLine(grid, room.L, PY(gy), room.R, PY(gy));

  // Room outline; the hovered edge is highlighted.
  g.DrawRect(th::kTextSecondary, room, nullptr, 1.5f);
  const bool hotRight = mHover == Target::EdgeRight || mDrag == Target::EdgeRight;
  const bool hotBottom = mHover == Target::EdgeBottom || mDrag == Target::EdgeBottom;
  if (hotRight) g.DrawLine(th::kAccent, room.R, room.T, room.R, room.B, nullptr, 3.f);
  if (hotBottom) g.DrawLine(th::kAccent, room.L, room.B, room.R, room.B, nullptr, 3.f);
  g.DrawText(th::Label(EAlign::Center), "Front", IRECT(room.L, room.T - 2.f, room.R, room.T + 14.f));

  // Grid step legend
  char buf[48];
  std::snprintf(buf, sizeof(buf), "Grid %g m", step);
  g.DrawText(th::Label(EAlign::Far), buf, mRECT.GetFromBottom(20.f).GetReducedFromRight(12.f));

  // First-order wall reflections while the source or the listener is active.
  const bool showRays = mHover == Target::Source || mHover == Target::Listener || mDrag == Target::Source
                     || mDrag == Target::Listener || mDrag == Target::ListenerAngle;
  if (showRays)
    DrawReflections(g);

  // Source: centre marker, plus the left and right sources of a stereo input.
  const double sx = std::clamp(Val(kSrcX), 0., w), sy = std::clamp(Val(kSrcY), 0., l);
  const double half = 0.5 * Val(kSrcWidth);
  const float scx = PX(sx), scy = PY(sy);
  if (half > 0.)
  {
    const float lx = PX(std::clamp(sx - half, 0., w)), rx = PX(std::clamp(sx + half, 0., w));
    g.DrawLine(th::kTextSecondary, lx, scy, rx, scy, nullptr, 1.f);
    g.FillCircle(th::kTextSecondary, lx, scy, 3.f);
    g.FillCircle(th::kTextSecondary, rx, scy, 3.f);
    g.DrawText(th::Label().WithSize(11.f), "L", IRECT(lx - 8.f, scy + 4.f, lx + 8.f, scy + 18.f));
    g.DrawText(th::Label().WithSize(11.f), "R", IRECT(rx - 8.f, scy + 4.f, rx + 8.f, scy + 18.f));
  }
  const bool srcActive = mHover == Target::Source || mDrag == Target::Source;
  g.FillCircle(srcActive ? th::kAccentSoft : th::kPanel, scx, scy, kSourceRadius + 3.f);
  g.DrawCircle(th::kAccent, scx, scy, kSourceRadius + 3.f, nullptr, 1.5f);
  g.DrawText(th::Value().WithFGColor(th::kAccent), "S", IRECT(scx - 8.f, scy - 8.f, scx + 8.f, scy + 8.f));

  // Listener: filled marker, direction arrow and the capsules of the microphone array.
  const double lxm = std::clamp(Val(kLisX), 0., w), lym = std::clamp(Val(kLisY), 0., l);
  const float lx = PX(lxm), ly = PY(lym);
  const float yaw = static_cast<float>(Val(kLisYaw));
  const bool lisActive = mHover == Target::Listener || mDrag == Target::Listener || mDrag == Target::ListenerAngle;
  mArraySignature = ArraySignature();
  if (mArrayFunc)
  {
    const spatial::MicArray arr = mArrayFunc();
    double maxRel = 0.;
    for (int k = 0; k < arr.count; k++)
      maxRel = std::max(maxRel, arr.caps[k].position.Length());
    // Real scale, but at least 6 px and at most 36 px from the listener.
    const float k = maxRel > 1e-6 ? std::clamp(static_cast<float>(maxRel) * mScale, 6.f, 36.f) / static_cast<float>(maxRel) : 0.f;
    for (int c = 0; c < arr.count; c++)
    {
      const auto& cap = arr.caps[c];
      const float cx = lx + static_cast<float>(cap.position.x) * k;
      const float cy = ly + static_cast<float>(cap.position.y) * k;
      const float len = cap.pattern < 0.25 ? 12.f : 16.f;
      g.DrawLine(th::kAccent, cx, cy, cx + static_cast<float>(cap.axis.x) * len, cy + static_cast<float>(cap.axis.y) * len, nullptr, 1.5f);
      if (cap.pattern < 0.25) // figure-8 (or near): rear lobe too
        g.DrawLine(th::kAccent, cx, cy, cx - static_cast<float>(cap.axis.x) * len * 0.7f, cy - static_cast<float>(cap.axis.y) * len * 0.7f, nullptr, 1.f);
      g.FillCircle(th::kAccent, cx, cy, 2.5f);
    }
  }
  const Dir f = Heading(yaw);
  g.DrawLine(th::kAccent, lx, ly, lx + f.x * 14.f, ly + f.y * 14.f, nullptr, 2.f);
  g.FillCircle(th::kAccent, lx, ly, lisActive ? kListenerRadius + 1.5f : kListenerRadius);

  // Information line (dimensions, volume, RT60)
  if (mInfo)
  {
    mLastInfo = mInfo();
    g.DrawText(th::Value(EAlign::Near), mLastInfo.c_str(), mRECT.GetFromBottom(20.f).GetReducedFromLeft(12.f).GetReducedFromRight(80.f));
  }
}

void PlanView::DrawReflections(IGraphics& g)
{
  const double w = Val(kW), l = Val(kL);
  const double sx = std::clamp(Val(kSrcX), 0., w), sy = std::clamp(Val(kSrcY), 0., l);
  const double lx = std::clamp(Val(kLisX), 0., w), ly = std::clamp(Val(kLisY), 0., l);
  const IColor ray = th::kAccent.WithOpacity(0.35f);
  // Image across each wall, then the point where the path meets the wall.
  struct Img { double x, y; };
  const Img images[4] = { { -sx, sy }, { 2. * w - sx, sy }, { sx, -sy }, { sx, 2. * l - sy } };
  for (int i = 0; i < 4; i++)
  {
    const Img& im = images[i];
    double px, py;
    if (i < 2)
    {
      const double wallX = (i == 0) ? 0. : w;
      const double t = (wallX - im.x) / (lx - im.x);
      px = wallX;
      py = im.y + t * (ly - im.y);
    }
    else
    {
      const double wallY = (i == 2) ? 0. : l;
      const double t = (wallY - im.y) / (ly - im.y);
      px = im.x + t * (lx - im.x);
      py = wallY;
    }
    if (!std::isfinite(px) || !std::isfinite(py))
      continue;
    g.DrawLine(ray, PX(sx), PY(sy), PX(px), PY(py), nullptr, 1.f);
    g.DrawLine(ray, PX(px), PY(py), PX(lx), PY(ly), nullptr, 1.f);
    g.FillCircle(ray, PX(px), PY(py), 2.5f);
  }
  g.DrawLine(th::kAccent.WithOpacity(0.5f), PX(sx), PY(sy), PX(lx), PY(ly), nullptr, 1.f); // direct path
}

void PlanView::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  ComputeMapping();
  mDrag = HitTest(x, y);
  switch (mDrag)
  {
    case Target::Source:
      mDragX = Val(kSrcX); mDragY = Val(kSrcY);
      BeginGesture({ kSrcX, kSrcY });
      break;
    case Target::Listener:
      if (mod.C)
      {
        mDrag = Target::ListenerAngle;
        BeginGesture({ kLisYaw });
        OnMouseDrag(x, y, 0.f, 0.f, mod);
      }
      else
      {
        mDragX = Val(kLisX); mDragY = Val(kLisY);
        BeginGesture({ kLisX, kLisY });
      }
      break;
    case Target::EdgeRight:
      mDragX = Val(kW);
      BeginGesture({ kW });
      break;
    case Target::EdgeBottom:
      mDragY = Val(kL);
      BeginGesture({ kL });
      break;
    default:
      break;
  }
  SetDirty(false);
}

void PlanView::OnMouseUp(float x, float y, const IMouseMod& mod)
{
  if (mDrag != Target::None)
    EndGesture();
  mDrag = Target::None;
  mHover = HitTest(x, y);
  SetDirty(false);
}

void PlanView::OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod)
{
  const double gear = mod.S ? 0.1 : 1.;
  const double w = Val(kW), l = Val(kL);
  auto inside = [](double v, double size) { return std::clamp(v, kMinDistance, std::max(kMinDistance, size - kMinDistance)); };
  switch (mDrag)
  {
    case Target::Source:
      mDragX = inside(mDragX + dX / mScale * gear, w);
      mDragY = inside(mDragY + dY / mScale * gear, l);
      SetVal(kSrcX, mDragX);
      SetVal(kSrcY, mDragY);
      break;
    case Target::Listener:
      mDragX = inside(mDragX + dX / mScale * gear, w);
      mDragY = inside(mDragY + dY / mScale * gear, l);
      SetVal(kLisX, mDragX);
      SetVal(kLisY, mDragY);
      break;
    case Target::ListenerAngle:
    {
      // Face the mouse: heading measured clockwise from "up".
      const float lx = PX(std::clamp(Val(kLisX), 0., w)), ly = PY(std::clamp(Val(kLisY), 0., l));
      const float deg = std::atan2(x - lx, -(y - ly)) * 180.f / kPi;
      SetVal(kLisYaw, std::round(deg));
      break;
    }
    case Target::EdgeRight:
      mDragX += dX / mScale * gear;
      SetVal(kW, mDragX);
      break;
    case Target::EdgeBottom:
      mDragY += dY / mScale * gear;
      SetVal(kL, mDragY);
      break;
    default:
      break;
  }
}

void PlanView::OnMouseWheel(float x, float y, const IMouseMod& mod, float d)
{
  ComputeMapping();
  if (HitTest(x, y) != Target::Listener)
    return;
  double yaw = Val(kLisYaw) + d * (mod.S ? 1. : 5.);
  if (yaw > 180.) yaw -= 360.;
  if (yaw < -180.) yaw += 360.;
  BeginGesture({ kLisYaw });
  SetVal(kLisYaw, yaw);
  EndGesture();
}

void PlanView::OnMouseOver(float x, float y, const IMouseMod& mod)
{
  const Target h = HitTest(x, y);
  if (h != mHover)
  {
    mHover = h;
    SetDirty(false);
  }
}

void PlanView::OnMouseOut()
{
  mHover = Target::None;
  SetDirty(false);
}

} // namespace vr::ui

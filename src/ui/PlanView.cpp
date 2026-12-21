// VibeReverb - plan view (see PlanView.h).
#include "ui/PlanView.h"
#include "ui/Theme.h"

#include "IGraphics.h"

#include <algorithm>
#include <array>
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
  SetTooltip("Drag the source (S) or the listener. Ctrl+drag either to turn it, or use the mouse wheel over it. "
             "Drag the right or bottom side of the box to resize the room. Polygon: drag a corner, double-click a wall "
             "to add a corner, double-click a corner to remove it.");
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
  if (PlanSignature() != mPlanSignature)
    return true;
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

acoustics::Plan PlanView::CurrentPlan() const
{
  if (mShape.plan)
    return mShape.plan();
  acoustics::Plan p;
  const double w = Val(kW), l = Val(kL);
  p.v[0] = { 0., 0. }; p.v[1] = { w, 0. }; p.v[2] = { w, l }; p.v[3] = { 0., l };
  p.n = 4;
  return p;
}

acoustics::Vec2 PlanView::Shown(double x, double y) const
{
  const double w = Val(kW), l = Val(kL);
  const acoustics::Vec2 q { std::clamp(x, 0., w), std::clamp(y, 0., l) };
  return mShape.plan ? acoustics::NearestInside(CurrentPlan(), q) : q;
}

double PlanView::PlanSignature() const
{
  const acoustics::Plan p = CurrentPlan();
  double sig = p.n + (mShape.selectedCorner ? 0.37 * mShape.selectedCorner() : 0.);
  for (int i = 0; i < p.n; i++)
    sig += (i + 1) * (p.v[i].x * 1.7 + p.v[i].y * 2.9);
  return sig;
}

int PlanView::CornerAt(float x, float y) const
{
  if (!mShape.editable || !mShape.editable())
    return -1;
  const auto c = mShape.corners ? mShape.corners() : std::vector<acoustics::Vec2> {};
  for (int i = 0; i < static_cast<int>(c.size()); i++)
  {
    const float dx = x - PX(c[i].x), dy = y - PY(c[i].y);
    if (dx * dx + dy * dy <= 49.f)
      return i;
  }
  return -1;
}

int PlanView::WallAt(float x, float y, acoustics::Vec2& point) const
{
  const auto c = mShape.corners ? mShape.corners() : std::vector<acoustics::Vec2> {};
  const int n = static_cast<int>(c.size());
  const acoustics::Vec2 m { MX(x), MY(y) };
  for (int i = 0; i < n; i++)
  {
    const acoustics::Vec2 a = c[i], d = c[(i + 1) % n] - a;
    const double t = std::clamp((m - a).Dot(d) / std::max(1e-12, d.Dot(d)), 0., 1.);
    const acoustics::Vec2 c = a + d * t;
    if ((m - c).Length() * mScale <= kEdgeGrab)
    {
      point = c;
      return i;
    }
  }
  return -1;
}

PlanView::Target PlanView::HitTest(float x, float y) const
{
  const double w = Val(kW), l = Val(kL);
  auto isNear = [&](double mx, double my, float r) {
    const float dx = x - PX(mx), dy = y - PY(my);
    return dx * dx + dy * dy <= r * r;
  };
  const acoustics::Vec2 lis = Shown(Val(kLisX), Val(kLisY)), src = Shown(Val(kSrcX), Val(kSrcY));
  if (isNear(lis.x, lis.y, kListenerRadius + 5.f))
    return Target::Listener;
  if (isNear(src.x, src.y, kSourceRadius + 6.f))
    return Target::Source;
  if (CornerAt(x, y) >= 0)
    return Target::Corner;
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

  // Room outline (the plan of the shape); the box around it when the shape is not a
  // shoebox; the hovered edge of the box is highlighted.
  mPlanSignature = PlanSignature();
  const acoustics::Plan plan = CurrentPlan();
  const bool boxOnly = plan.n == 4 && std::abs(plan.Area() - w * l) < 1e-6;
  if (!boxOnly)
  {
    g.DrawDottedLine(th::kLine, room.L, room.T, room.R, room.T, nullptr, 1.f, 3.f);
    g.DrawDottedLine(th::kLine, room.R, room.T, room.R, room.B, nullptr, 1.f, 3.f);
    g.DrawDottedLine(th::kLine, room.R, room.B, room.L, room.B, nullptr, 1.f, 3.f);
    g.DrawDottedLine(th::kLine, room.L, room.B, room.L, room.T, nullptr, 1.f, 3.f);
  }
  g.PathMoveTo(PX(plan.v[0].x), PY(plan.v[0].y));
  for (int i = 1; i < plan.n; i++)
    g.PathLineTo(PX(plan.v[i].x), PY(plan.v[i].y));
  g.PathClose();
  g.PathFill(th::kAccentSoft.WithOpacity(0.25f));
  g.PathMoveTo(PX(plan.v[0].x), PY(plan.v[0].y));
  for (int i = 1; i < plan.n; i++)
    g.PathLineTo(PX(plan.v[i].x), PY(plan.v[i].y));
  g.PathClose();
  g.PathStroke(th::kTextSecondary, 1.5f);
  // Corners of a free polygon: small squares, the selected one filled.
  if (mShape.editable && mShape.editable() && mShape.corners)
  {
    const int sel = mShape.selectedCorner ? mShape.selectedCorner() : -1;
    const auto corners = mShape.corners();
    for (int i = 0; i < static_cast<int>(corners.size()); i++)
    {
      const IRECT r = IRECT(PX(corners[i].x) - 4.f, PY(corners[i].y) - 4.f, PX(corners[i].x) + 4.f, PY(corners[i].y) + 4.f);
      const bool hot = i == sel || (i == mCorner && (mHover == Target::Corner || mDrag == Target::Corner));
      g.FillRect(hot ? th::kAccent : th::kPanel, r);
      g.DrawRect(th::kAccent, r, nullptr, 1.f);
    }
  }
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
                     || mDrag == Target::SourceAngle || mDrag == Target::Listener || mDrag == Target::ListenerAngle;
  if (showRays)
    DrawReflections(g);

  // Source: centre marker, its direction, plus the left and right sources of a
  // stereo input (across its direction, as the engine places them).
  const acoustics::Vec2 srcShown = Shown(Val(kSrcX), Val(kSrcY));
  const double sx = srcShown.x, sy = srcShown.y;
  const double half = 0.5 * Val(kSrcWidth);
  const float scx = PX(sx), scy = PY(sy);
  const float srcYaw = static_cast<float>(Val(kSrcYaw));
  const Dir sf = Heading(srcYaw + 180.f);     // facing: yaw 0 = towards the back of the room
  const Dir across = Heading(srcYaw + 90.f);  // from L to R
  if (half > 0.)
  {
    const acoustics::Vec2 l = Shown(sx - across.x * half, sy - across.y * half);
    const acoustics::Vec2 r = Shown(sx + across.x * half, sy + across.y * half);
    const float lx = PX(l.x), ly = PY(l.y), rx = PX(r.x), ry = PY(r.y);
    g.DrawLine(th::kTextSecondary, lx, ly, rx, ry, nullptr, 1.f);
    g.FillCircle(th::kTextSecondary, lx, ly, 3.f);
    g.FillCircle(th::kTextSecondary, rx, ry, 3.f);
    // Labels on the side the source points to (below the pair at 0 degrees).
    const float ox = sf.x * 11.f, oy = sf.y * 11.f;
    g.DrawText(th::Label().WithSize(11.f), "L", IRECT(lx + ox - 8.f, ly + oy - 7.f, lx + ox + 8.f, ly + oy + 7.f));
    g.DrawText(th::Label().WithSize(11.f), "R", IRECT(rx + ox - 8.f, ry + oy - 7.f, rx + ox + 8.f, ry + oy + 7.f));
  }
  const bool srcActive = mHover == Target::Source || mDrag == Target::Source || mDrag == Target::SourceAngle;
  {
    // Direction arrow: longer with more directivity, dotted when omni (the angle is then not heard).
    const float dirAmount = static_cast<float>(std::clamp(Val(kSrcDir) / 100., 0., 1.));
    const float r0 = kSourceRadius + 3.f, len = 8.f + 14.f * dirAmount;
    const float x0 = scx + sf.x * r0, y0 = scy + sf.y * r0, x1 = scx + sf.x * (r0 + len), y1 = scy + sf.y * (r0 + len);
    if (dirAmount > 0.f)
    {
      g.DrawLine(th::kAccent, x0, y0, x1, y1, nullptr, 2.f);
      const Dir a = Heading(srcYaw + 180.f + 150.f), b = Heading(srcYaw + 180.f - 150.f);
      g.DrawLine(th::kAccent, x1, y1, x1 + a.x * 5.f, y1 + a.y * 5.f, nullptr, 2.f);
      g.DrawLine(th::kAccent, x1, y1, x1 + b.x * 5.f, y1 + b.y * 5.f, nullptr, 2.f);
    }
    else
    {
      g.DrawDottedLine(th::kAccent, x0, y0, x1, y1, nullptr, 1.f, 2.f);
    }
  }
  g.FillCircle(srcActive ? th::kAccentSoft : th::kPanel, scx, scy, kSourceRadius + 3.f);
  g.DrawCircle(th::kAccent, scx, scy, kSourceRadius + 3.f, nullptr, 1.5f);
  g.DrawText(th::Value().WithFGColor(th::kAccent), "S", IRECT(scx - 8.f, scy - 8.f, scx + 8.f, scy + 8.f));

  // Listener: filled marker, direction arrow and the capsules of the microphone array.
  const acoustics::Vec2 lisShown = Shown(Val(kLisX), Val(kLisY));
  const double lxm = lisShown.x, lym = lisShown.y;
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
      if (cap.pattern < 0.25) // figure-8 (or near): rear lobe too, in proportion (as long as the front for a figure-8)
      {
        const float rear = len * static_cast<float>(1. - 2. * cap.pattern);
        g.DrawLine(th::kAccent, cx, cy, cx - static_cast<float>(cap.axis.x) * rear, cy - static_cast<float>(cap.axis.y) * rear, nullptr, 1.5f);
      }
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
  // First-order wall reflections of the plan (the visible ones), then the direct path.
  const acoustics::Plan plan = CurrentPlan();
  const acoustics::Vec2 src = Shown(Val(kSrcX), Val(kSrcY)), lis = Shown(Val(kLisX), Val(kLisY));
  const IColor ray = th::kAccent.WithOpacity(0.35f);
  std::array<acoustics::PlanImage, 1 + 16 + 16 * 15> images;
  const int n = acoustics::ComputePlanImages(plan, src, lis, images);
  for (int i = 0; i < n; i++)
  {
    if (images[i].walls != 1)
      continue;
    const acoustics::Vec2 p = acoustics::FirstReflectionPoint(plan, images[i], lis);
    g.DrawLine(ray, PX(src.x), PY(src.y), PX(p.x), PY(p.y), nullptr, 1.f);
    g.DrawLine(ray, PX(p.x), PY(p.y), PX(lis.x), PY(lis.y), nullptr, 1.f);
    g.FillCircle(ray, PX(p.x), PY(p.y), 2.5f);
  }
  g.DrawLine(th::kAccent.WithOpacity(0.5f), PX(src.x), PY(src.y), PX(lis.x), PY(lis.y), nullptr, 1.f); // direct path
}

void PlanView::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  ComputeMapping();
  mDrag = HitTest(x, y);
  switch (mDrag)
  {
    case Target::Source:
      if (mod.C)
      {
        mDrag = Target::SourceAngle;
        BeginGesture({ kSrcYaw });
        OnMouseDrag(x, y, 0.f, 0.f, mod);
      }
      else
      {
        mDragX = Val(kSrcX); mDragY = Val(kSrcY);
        BeginGesture({ kSrcX, kSrcY });
      }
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
    case Target::Corner:
    {
      mCorner = CornerAt(x, y);
      const auto corners = mShape.corners();
      mDragX = corners[mCorner].x;
      mDragY = corners[mCorner].y;
      if (mShape.selectCorner)
        mShape.selectCorner(mCorner);
      break;
    }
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
  if (mDrag != Target::None && mDrag != Target::Corner)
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
    case Target::SourceAngle:
    {
      // Face the mouse; the source's yaw is measured from "down" (the back of the room).
      const acoustics::Vec2 src = Shown(Val(kSrcX), Val(kSrcY));
      const float px = PX(src.x), py = PY(src.y);
      float deg = std::atan2(x - px, -(y - py)) * 180.f / kPi - 180.f;
      if (deg < -180.f) deg += 360.f;
      SetVal(kSrcYaw, std::round(deg));
      break;
    }
    case Target::ListenerAngle:
    {
      // Face the mouse: heading measured clockwise from "up".
      const acoustics::Vec2 lis = Shown(Val(kLisX), Val(kLisY));
      const float lx = PX(lis.x), ly = PY(lis.y);
      const float deg = std::atan2(x - lx, -(y - ly)) * 180.f / kPi;
      SetVal(kLisYaw, std::round(deg));
      break;
    }
    case Target::Corner:
      if (mShape.setCorner && mCorner >= 0)
      {
        mDragX = std::clamp(mDragX + dX / mScale * gear, 0., w);
        mDragY = std::clamp(mDragY + dY / mScale * gear, 0., l);
        mShape.setCorner(mCorner, mDragX / std::max(1e-9, w), mDragY / std::max(1e-9, l));
        SetDirty(false);
      }
      break;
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
  const Target t = HitTest(x, y);
  if (t != Target::Listener && t != Target::Source)
    return;
  const int v = t == Target::Listener ? kLisYaw : kSrcYaw;
  double yaw = Val(v) + d * (mod.S ? 1. : 5.);
  if (yaw > 180.) yaw -= 360.;
  if (yaw < -180.) yaw += 360.;
  BeginGesture({ v });
  SetVal(v, yaw);
  EndGesture();
}

void PlanView::OnMouseDblClick(float x, float y, const IMouseMod& mod)
{
  ComputeMapping();
  if (!mShape.editable || !mShape.editable())
    return;
  const double w = Val(kW), l = Val(kL);
  const int corner = CornerAt(x, y);
  if (corner >= 0)
  {
    if (mShape.deleteCorner && mShape.corners().size() > 3)
      mShape.deleteCorner(corner);
  }
  else
  {
    acoustics::Vec2 p;
    const int wall = WallAt(x, y, p);
    if (wall >= 0 && mShape.insertCorner && mShape.corners().size() < acoustics::kMaxPolygonVertices)
      mShape.insertCorner(wall, p.x / std::max(1e-9, w), p.y / std::max(1e-9, l));
  }
  SetDirty(false);
}

void PlanView::OnMouseOver(float x, float y, const IMouseMod& mod)
{
  const Target h = HitTest(x, y);
  const int corner = h == Target::Corner ? CornerAt(x, y) : -1;
  if (h != mHover || corner != mCorner)
  {
    mHover = h;
    if (mDrag == Target::None)
      mCorner = corner;
    SetDirty(false);
  }
}

void PlanView::OnMouseOut()
{
  mHover = Target::None;
  SetDirty(false);
}

} // namespace vr::ui

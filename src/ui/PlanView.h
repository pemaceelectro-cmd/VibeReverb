// VibeReverb - plan view of the room: outline, source(s), listener and its
// microphone pair, seen from above (docs/ARCHITECTURE.md, section 9.2).
//
// The listener's microphone capsules are drawn with their directions (spacing
// enlarged so that it stays visible).
// Linked to ten parameters: room width and length, source X/Y, width, angle and
// directivity, listener X/Y and angle.
//   drag the source or the listener   -> moves it (Shift: fine)
//   Ctrl + drag on the source or the listener -> turns it to face the mouse
//   mouse wheel on the source or the listener -> turns it in 5 degree steps (Shift: 1)
// The source's arrow grows with its directivity (a dotted stub when omni); its
// left and right sources turn with it.
//   drag the right or bottom edge     -> changes the room width or length
// Room shapes (M7): the outline is the plan of the current shape inside the
// width x length box. For a free polygon:
//   drag a corner                     -> moves it (Shift: fine); it becomes the selected corner
//   double-click a wall               -> adds a corner there
//   double-click a corner             -> removes it (3 corners at least)
// Positions outside the plan are drawn where the engine puts them (just inside).
// The first-order wall reflections are drawn while the source or the listener
// is hovered or dragged.
#pragma once

#include "IControl.h"
#include "acoustics/Polygon.h"
#include "spatial/MicArray.h"

#include <functional>
#include <initializer_list>
#include <vector>
#include <string>

namespace vr::ui {

using namespace iplug;
using namespace iplug::igraphics;

class PlanView final : public IControl
{
public:
  /** Order of the values (and of the parameter indices given to the constructor). */
  enum EVal { kW = 0, kL, kSrcX, kSrcY, kSrcWidth, kLisX, kLisY, kLisYaw, kSrcYaw, kSrcDir, kNumVals };

  /** params: the parameter index of each EVal, in order. info: text shown under the plan. */
  PlanView(const IRECT& bounds, const int (&params)[kNumVals], std::function<std::string()> info);

  /** The microphone array, built around (0, 0, 0) with the listener's yaw, drawn at the listener. */
  void SetArrayFunc(std::function<spatial::MicArray()> func) { mArrayFunc = std::move(func); }

  /** The room outline and, for a free polygon, the corner editing callbacks (fractions of width and length). */
  struct ShapeFuncs
  {
    std::function<acoustics::Plan()> plan;          // at Size 1, in metres
    std::function<bool()> editable;                 // free polygon
    std::function<std::vector<acoustics::Vec2>()> corners; // its corners in parameter order, metres
    std::function<void(int, double, double)> setCorner;
    std::function<void(int, double, double)> insertCorner; // a corner after corner i (on wall i)
    std::function<void(int)> deleteCorner;
    std::function<int()> selectedCorner;
    std::function<void(int)> selectCorner;
  };
  void SetShapeFuncs(ShapeFuncs funcs) { mShape = std::move(funcs); }

  void Draw(IGraphics& g) override;
  void OnResize() override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseUp(float x, float y, const IMouseMod& mod) override;
  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override;
  void OnMouseWheel(float x, float y, const IMouseMod& mod, float d) override;
  void OnMouseDblClick(float x, float y, const IMouseMod& mod) override;
  void OnMouseOver(float x, float y, const IMouseMod& mod) override;
  void OnMouseOut() override;

private:
  enum class Target { None, Source, SourceAngle, Listener, ListenerAngle, EdgeRight, EdgeBottom, Corner };

  double Val(int v) const;
  void SetVal(int v, double value);
  void BeginGesture(std::initializer_list<int> vals);
  void EndGesture();

  /** Mapping between metres and pixels for the current room size. */
  void ComputeMapping();
  float PX(double xm) const { return mOrigin.x + static_cast<float>(xm) * mScale; }
  float PY(double ym) const { return mOrigin.y + static_cast<float>(ym) * mScale; }
  double MX(float px) const { return (px - mOrigin.x) / mScale; }
  double MY(float py) const { return (py - mOrigin.y) / mScale; }

  Target HitTest(float x, float y) const;
  acoustics::Plan CurrentPlan() const;
  /** A position as the engine uses it: inside the box, and inside the plan. */
  acoustics::Vec2 Shown(double x, double y) const;
  int CornerAt(float x, float y) const;
  int WallAt(float x, float y, acoustics::Vec2& point) const;
  double PlanSignature() const;
  ShapeFuncs mShape;
  double mPlanSignature = 0.;
  int mCorner = -1;          // corner being dragged or hovered
  void DrawReflections(IGraphics& g);

  std::function<std::string()> mInfo;
  std::function<spatial::MicArray()> mArrayFunc;
  double mArraySignature = 0.; // checksum of the array as last drawn
  double ArraySignature() const;
  std::string mLastInfo; // information line as last drawn
  IRECT mArea;          // drawing area for the room
  struct Point { float x = 0.f, y = 0.f; };
  Point mOrigin;
  float mScale = 1.f;   // pixels per metre
  double mMapW = 0., mMapL = 0.; // room size the mapping was made for (kept during edge drags)

  Target mHover = Target::None;
  Target mDrag = Target::None;
  std::vector<int> mGestureVals;
  double mDragX = 0., mDragY = 0.; // virtual position in metres while dragging
};

} // namespace vr::ui

// VibeReverb - plan view of the room: outline, source(s), listener and its
// microphone pair, seen from above (docs/ARCHITECTURE.md, section 9.2).
//
// The listener's microphone capsules are drawn with their directions (spacing
// enlarged so that it stays visible).
// Linked to eight parameters: room width and length, source X/Y and width,
// listener X/Y and angle.
//   drag the source or the listener   -> moves it (Shift: fine)
//   Ctrl + drag on the listener       -> turns it to face the mouse
//   mouse wheel on the listener       -> turns it in 5 degree steps (Shift: 1)
//   drag the right or bottom edge     -> changes the room width or length
// The first-order wall reflections are drawn while the source or the listener
// is hovered or dragged.
#pragma once

#include "IControl.h"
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
  enum EVal { kW = 0, kL, kSrcX, kSrcY, kSrcWidth, kLisX, kLisY, kLisYaw, kNumVals };

  /** params: the parameter index of each EVal, in order. info: text shown under the plan. */
  PlanView(const IRECT& bounds, const int (&params)[kNumVals], std::function<std::string()> info);

  /** The microphone array, built around (0, 0, 0) with the listener's yaw, drawn at the listener. */
  void SetArrayFunc(std::function<spatial::MicArray()> func) { mArrayFunc = std::move(func); }

  void Draw(IGraphics& g) override;
  void OnResize() override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseUp(float x, float y, const IMouseMod& mod) override;
  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override;
  void OnMouseWheel(float x, float y, const IMouseMod& mod, float d) override;
  void OnMouseOver(float x, float y, const IMouseMod& mod) override;
  void OnMouseOut() override;

private:
  enum class Target { None, Source, Listener, ListenerAngle, EdgeRight, EdgeBottom };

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

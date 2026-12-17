// VibeReverb - Visualize tab (docs/ARCHITECTURE.md, section 9.3).
//
// WaterfallView: time x frequency x level surface of the rendered impulse
// response, drawn as slices in an oblique projection, back (t = 0) to front,
// each slice filled with the panel colour so that it hides the ones behind
// (hidden-line drawing). The selected decay band is marked in navy on every slice.
//   drag horizontally -> turns the view (angle of the time axis)
//   drag vertically   -> depth of the time axis
//   mouse wheel       -> time zoom (fewer, closer slices)
//   click             -> selects the nearest decay band
//   double-click      -> resets the view
//
// EdcView: energy decay curve of each band (grey), the selected band in navy
// with its target decay as a dotted line, the measured T30, T20 and EDT next to
// the target, and one chip per band to choose the band.
//
// Both views read the latest analysis through a callback; it is computed on a
// worker thread by the plug-in, so drawing never waits for it.
#pragma once

#include "IControl.h"
#include "dsp/ImpulseAnalysis.h"

#include <functional>
#include <memory>
#include <string>

namespace vr::ui {

using namespace iplug;
using namespace iplug::igraphics;

/** What the views share: the analysis, a status line, and the selected band. */
struct VisualizeSource
{
  std::function<std::shared_ptr<const dsp::ImpulseAnalysis>()> analysis;
  std::function<std::string()> status;   // empty when the analysis is current
  std::function<int()> getBand;
  std::function<void(int)> setBand;
};

class WaterfallView final : public IControl
{
public:
  WaterfallView(const IRECT& bounds, VisualizeSource source);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseUp(float x, float y, const IMouseMod& mod) override;
  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override;
  void OnMouseWheel(float x, float y, const IMouseMod& mod, float d) override;
  void OnMouseDblClick(float x, float y, const IMouseMod& mod) override;

private:
  struct Frame
  {
    IRECT plot;          // back slice: frequency axis width and level height
    float dx = 0.f, dy = 0.f; // offset from the back slice to the front slice
    int shown = 0;       // slices drawn
  };
  Frame Layout(const dsp::ImpulseAnalysis& a) const;
  int BandAtX(const dsp::ImpulseAnalysis& a, float x) const;

  VisualizeSource mSource;
  std::shared_ptr<const dsp::ImpulseAnalysis> mShown;
  std::string mShownStatus;
  int mShownBand = -1;
  float mAngleDeg = 35.f;   // angle of the time axis from the horizontal
  float mDepth = 0.42f;     // length of the time axis, fraction of the area
  float mZoom = 1.f;        // fraction of the response shown
  bool mDragged = false;
  int mFrames = 0;
};

class EdcView final : public IControl
{
public:
  EdcView(const IRECT& bounds, VisualizeSource source);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;

private:
  IRECT Plot() const;
  IRECT ChipsRect() const;

  VisualizeSource mSource;
  std::shared_ptr<const dsp::ImpulseAnalysis> mShown;
  std::string mShownStatus;
  int mShownBand = -1;
  int mFrames = 0;
};

} // namespace vr::ui

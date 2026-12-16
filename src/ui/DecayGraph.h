// VibeReverb - decay editor: RT60 versus frequency for the 12 decay bands.
//
// One draggable point per band, linked to two parameters (band frequency and
// band RT60). Both axes are logarithmic.
//   drag              -> RT60 of the band (vertical)
//   Ctrl + drag       -> frequency of the band (horizontal), kept 1/3 octave from its neighbours
//   Shift + drag      -> fine adjustment
//   mouse wheel       -> RT60 in small steps
//   double-click      -> resets the band
#pragma once

#include "IControl.h"

namespace vr::ui {

using namespace iplug;
using namespace iplug::igraphics;

class DecayGraph final : public IControl
{
public:
  DecayGraph(const IRECT& bounds, int firstFreqParam, int firstRtParam, int numBands);

  void Draw(IGraphics& g) override;
  void OnResize() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseUp(float x, float y, const IMouseMod& mod) override;
  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override;
  void OnMouseDblClick(float x, float y, const IMouseMod& mod) override;
  void OnMouseWheel(float x, float y, const IMouseMod& mod, float d) override;
  void OnMouseOver(float x, float y, const IMouseMod& mod) override;
  void OnMouseOut() override;

private:
  double Freq(int band) const;
  double Rt(int band) const;
  float XForFreq(double f) const;
  float YForRt(double rt) const;
  double FreqForX(float x) const;
  double RtForY(float y) const;
  int HitTest(float x, float y) const;
  void SetBand(int band, double freq, double rt, bool setFreq, bool setRt);

  int mNumBands;
  IRECT mPlot;      // plotting area inside the axis labels
  int mHover = -1;
  int mDrag = -1;
  bool mDragFreq = false;
  float mDragY = 0.f; // virtual y position while dragging (allows fine moves)
  float mDragX = 0.f;
};

} // namespace vr::ui

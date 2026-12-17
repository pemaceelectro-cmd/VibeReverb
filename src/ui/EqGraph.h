// VibeReverb - equalizer graph (docs/ARCHITECTURE.md, sections 7 and 9.3).
//
// Shows the response of each band, the summed curve and a live spectrum
// analyzer, on a log frequency axis (20 Hz - 20 kHz) and +/-18 dB.
//   drag a band handle         -> frequency and gain (Shift: fine)
//   mouse wheel on a band      -> Q (Shift: fine)
//   double-click on the graph  -> switches on the next free band there (bell)
//   double-click on a band     -> switches it off
//   right-click on a band      -> band type menu
//   Alt + click on a band      -> solo (listen to that band's region)
// The graph works on one equalizer at a time (Dry or Wet), given by a function,
// and reads and writes its 72 parameters (12 bands x 6) directly.
#pragma once

#include "IControl.h"
#include "dsp/ParametricEq.h"
#include "dsp/Spectrum.h"

#include <functional>
#include <vector>

namespace vr::ui {

using namespace iplug;
using namespace iplug::igraphics;

class EqGraph final : public IControl
{
public:
  struct Link
  {
    std::function<int()> firstParam;                     // parameter of band 1, field "On"
    std::function<double()> sampleRate;
    std::function<const dsp::SpectrumTap*()> analyzer;   // null: analyzer off
    std::function<int()> getSolo;
    std::function<void(int)> setSolo;
    std::function<int()> getSelected;
    std::function<void(int)> setSelected;
  };

  EqGraph(const IRECT& bounds, Link link);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnResize() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseUp(float x, float y, const IMouseMod& mod) override;
  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override;
  void OnMouseDblClick(float x, float y, const IMouseMod& mod) override;
  void OnMouseWheel(float x, float y, const IMouseMod& mod, float d) override;
  void OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx) override;

  static constexpr double kMinHz = 20., kMaxHz = 20000., kRangeDb = 18.;

private:
  dsp::EqBandSettings Band(int b) const;
  int Param(int band, int field) const { return mLink.firstParam() + band * 6 + field; }
  double ParamValue(int idx) const;
  void SetParam(int idx, double value); // plug-in, host and other controls
  void BeginGesture(std::initializer_list<int> params);
  void EndGesture();

  float XOf(double hz) const;
  double HzOf(float x) const;
  float YOf(double db) const;
  double DbOf(float y) const;
  int HitBand(float x, float y) const;
  double Checksum() const;

  Link mLink;
  IRECT mPlot;
  std::vector<int> mGesture;
  int mDragBand = -1;
  double mDragHz = 1000., mDragDb = 0.;
  int mMenuBand = -1;
  IPopupMenu mMenu;
  double mShownChecksum = -1.;
  std::vector<float> mSpectrum;   // smoothed analyzer level per pixel column (dB)
  std::vector<float> mSamples;
};

} // namespace vr::ui

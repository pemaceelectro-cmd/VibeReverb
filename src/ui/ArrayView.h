// VibeReverb - top view of the microphone array (docs/ARCHITECTURE.md, section 9.2).
//
// Draws every capsule of the current array with its polar pattern (positive lobe
// filled in navy, negative lobe of a figure-8 or hypercardioid outlined in grey),
// its label (L, R, C, M, S, Ls...) and the spacing, with the front of the room at
// the top. In binaural, the head is drawn with its ears. Display only: the array
// is edited with the controls next to it.
#pragma once

#include "IControl.h"
#include "spatial/MicArray.h"

#include <functional>
#include <string>

namespace vr::ui {

using namespace iplug;
using namespace iplug::igraphics;

class ArrayView final : public IControl
{
public:
  /** getArray: the current array, built around (0, 0, 0) facing the front (yaw 0). */
  ArrayView(const IRECT& bounds, std::function<spatial::MicArray()> getArray, std::function<std::string()> caption);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;

private:
  void DrawPattern(IGraphics& g, float cx, float cy, const spatial::Capsule& cap, float radius, bool negativeLobe);
  void DrawHead(IGraphics& g, const IRECT& area, const spatial::MicArray& a);

  std::function<spatial::MicArray()> mGetArray;
  std::function<std::string()> mCaption;
  spatial::MicArray mShown;    // array as last drawn
  std::string mShownCaption;
};

} // namespace vr::ui

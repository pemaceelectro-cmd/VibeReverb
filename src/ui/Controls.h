// VibeReverb - custom IGraphics controls.
//
// One style for each kind of control, used everywhere (docs/ARCHITECTURE.md, 9.1b):
// flat knobs with label, value and unit; a text tab bar; a zoom menu; page panels.
#pragma once

#include "IControl.h"

#include <functional>
#include <utility>
#include <string>
#include <vector>

namespace vr::ui {

using namespace iplug;
using namespace iplug::igraphics;

/** Fills its bounds with a colour. Used for 1 px separators and plain areas. */
class Fill final : public IControl
{
public:
  Fill(const IRECT& bounds, const IColor& color)
  : IControl(bounds), mColor(color) { mIgnoreMouse = true; }

  void Draw(IGraphics& g) override { g.FillRect(mColor, mRECT); }

private:
  IColor mColor;
};

/**
 * Flat knob: label above, a grey ring with a navy value arc, value and unit below.
 * Drag to change (Shift or Ctrl for fine), double-click to reset, click the value to type it.
 */
class Knob final : public IKnobControlBase
{
public:
  Knob(const IRECT& bounds, int paramIdx, const char* label = nullptr);

  void Draw(IGraphics& g) override;
  void OnInit() override;
  void OnResize() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseOver(float x, float y, const IMouseMod& mod) override;
  void OnMouseOut() override;

protected:
  IRECT GetKnobDragBounds() override { return mRingRect; }

private:
  WDL_String mLabel;
  IRECT mLabelRect;
  IRECT mRingRect;
  IRECT mValueRect;
  bool mOverValue = false;
};

/**
 * A parameter value in a small box, for tables of values.
 *   click            -> type a value with the keyboard
 *   vertical drag    -> change it (Shift: fine)
 *   mouse wheel      -> small steps
 *   Ctrl + click     -> default value
 * If `showUnit` is set, the parameter's unit follows the number.
 */
class ValueField final : public IControl
{
public:
  ValueField(const IRECT& bounds, int paramIdx, bool showUnit = false);

  void Draw(IGraphics& g) override;
  void OnInit() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseUp(float x, float y, const IMouseMod& mod) override;
  void OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod) override;
  void OnMouseWheel(float x, float y, const IMouseMod& mod, float d) override;

private:
  bool mShowUnit;
  bool mDragged = false;
  bool mGesture = false;
};

/** Text tabs with a navy underline under the selected tab. */
class TabBar final : public IControl
{
public:
  TabBar(const IRECT& bounds, std::vector<std::string> names, std::function<void(int)> onSelect);

  void Draw(IGraphics& g) override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnMouseOver(float x, float y, const IMouseMod& mod) override;
  void OnMouseOut() override;

  void SetSelected(int index);
  int GetSelected() const { return mSelected; }

private:
  IRECT GetTabRect(IGraphics& g, int index) const;
  int HitTest(float x, float y) const;

  std::vector<std::string> mNames;
  std::vector<IRECT> mTabRects; // computed during Draw from the text widths
  std::function<void(int)> mOnSelect;
  int mSelected = 0;
  int mHover = -1;
};

/** "Zoom 100 %" button that opens a menu of zoom levels. */
class ZoomMenu final : public IControl
{
public:
  ZoomMenu(const IRECT& bounds, std::function<float()> getZoom, std::function<void(float)> setZoom);

  void Draw(IGraphics& g) override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx) override;

  static const std::vector<float>& Levels();

private:
  std::function<float()> mGetZoom;
  std::function<void(float)> mSetZoom;
  IPopupMenu mMenu;
};

/** Small outlined text button that toggles between two labels. */
class TextToggle final : public IControl
{
public:
  TextToggle(const IRECT& bounds, const char* offLabel, const char* onLabel, std::function<void(bool)> onChange, bool initialState = false);

  /** Follows an outside state (and its labels may change), polled on every frame. */
  void SetStateFunc(std::function<bool()> func) { mStateFunc = std::move(func); }
  void SetLabels(std::string offLabel, std::string onLabel) { mOffLabel = std::move(offLabel); mOnLabel = std::move(onLabel); }

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;

private:
  std::function<bool()> mStateFunc;
  std::string mOffLabel;
  std::string mOnLabel;
  std::function<void(bool)> mOnChange;
  bool mState;
};

/** Shows a parameter's name and current choice; a click opens the list of choices. */
class EnumMenu final : public IControl
{
public:
  /** compact: one box showing "Label: choice" instead of a label above a box. */
  EnumMenu(const IRECT& bounds, int paramIdx, const char* label = nullptr, bool compact = false);

  void Draw(IGraphics& g) override;
  void OnInit() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx) override;

private:
  IRECT BoxRect() const;

  WDL_String mLabel;
  bool mCompact;
  IPopupMenu mMenu;
};

/** Button that opens a list of actions ("Band layout", "RT60 preset", ...). */
class ActionMenu final : public IControl
{
public:
  ActionMenu(const IRECT& bounds, const char* label, std::vector<std::string> items, std::function<void(int)> onChoose);

  /** Shows a text computed on the fly (e.g. the current material) instead of the fixed label. */
  void SetLabelFunc(std::function<std::string()> func) { mLabelFunc = std::move(func); }

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx) override;

private:
  std::string mLabel;
  std::function<std::string()> mLabelFunc;
  std::string mShown;
  std::vector<std::string> mItems;
  std::function<void(int)> mOnChoose;
  IPopupMenu mMenu;
};

/**
 * Drop-down list of presets, grouped by category (one submenu per category).
 * The box shows the name of the current preset, given by a function.
 */
class PresetMenu final : public IControl
{
public:
  struct Category
  {
    std::string name;
    std::vector<std::pair<std::string, int>> items; // display name, preset index
  };

  PresetMenu(const IRECT& bounds, std::vector<Category> categories, std::function<void(int)> onChoose,
             std::function<std::string()> currentName);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;
  void OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx) override;

private:
  std::vector<Category> mCategories;
  std::function<void(int)> mOnChoose;
  std::function<std::string()> mCurrentName;
  std::string mShown;
  IPopupMenu mMenu;
};

/** Small square button with a vector icon (no font glyphs needed). */
class IconButton final : public IControl
{
public:
  enum class Icon { Prev, Next, Undo, Redo, Copy };
  IconButton(const IRECT& bounds, Icon icon, std::function<void()> onClick, std::function<bool()> enabled = nullptr);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;

private:
  Icon mIcon;
  std::function<void()> mOnClick;
  std::function<bool()> mEnabled;
  bool mShownEnabled = true;
};

/** Two-segment "A | B" switch; the active slot comes from a function. */
class ABSwitch final : public IControl
{
public:
  ABSwitch(const IRECT& bounds, std::function<int()> getActive, std::function<void(int)> onSelect);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;
  void OnMouseDown(float x, float y, const IMouseMod& mod) override;

private:
  std::function<int()> mGetActive;
  std::function<void(int)> mOnSelect;
  int mShown = 0;
};

/** Text read from a function a few times per second (e.g. the CPU load). */
class LiveText final : public IControl
{
public:
  LiveText(const IRECT& bounds, std::function<std::string()> getText, const IText& text);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;

private:
  std::function<std::string()> mGetText;
  std::string mLast;
  int mFrames = 0;
};

/**
 * A warning badge (muted red box, triangle and text). Empty text: nothing is
 * drawn. The tooltip gives the details.
 */
class WarningBadge final : public IControl
{
public:
  /** getState: the short text (empty: no warning) and the tooltip. */
  WarningBadge(const IRECT& bounds, std::function<std::pair<std::string, std::string>()> getState);

  void Draw(IGraphics& g) override;
  bool IsDirty() override;

private:
  std::function<std::pair<std::string, std::string>()> mGetState;
  std::string mShown, mTip;
  int mFrames = 0;
};

/**
 * Vertical peak meters, one per output channel, with their names and the peak
 * level in dB under each. getPeak(i) returns the channel's peak since the last
 * call (linear); the display falls back at 20 dB per second.
 */
class ChannelMeters final : public IControl
{
public:
  ChannelMeters(const IRECT& bounds, std::function<std::vector<std::string>()> getNames, std::function<float(int)> getPeak);

  void Draw(IGraphics& g) override;
  bool IsDirty() override { return true; } // animated

private:
  std::function<std::vector<std::string>()> mGetNames;
  std::function<float(int)> mGetPeak;
  float mLevelDb[8] { -90.f, -90.f, -90.f, -90.f, -90.f, -90.f, -90.f, -90.f };
  float mHoldDb[8] { -90.f, -90.f, -90.f, -90.f, -90.f, -90.f, -90.f, -90.f };
  double mLastTime = 0.;
};

/** Placeholder panel for a tab whose content arrives in a later milestone. */
class PagePlaceholder final : public IControl
{
public:
  PagePlaceholder(const IRECT& bounds, const char* title, const char* description, const char* milestone);

  void Draw(IGraphics& g) override;

private:
  std::string mTitle;
  std::string mDescription;
  std::string mMilestone;
};

} // namespace vr::ui

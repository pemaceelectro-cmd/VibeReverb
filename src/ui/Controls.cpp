// VibeReverb - custom IGraphics controls (see Controls.h).
#include "ui/Controls.h"

#include <chrono>
#include "ui/Theme.h"

#include "IGraphics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace vr::ui {

namespace th = vr::theme;

// ---------------------------------------------------------------------------
// Knob
// ---------------------------------------------------------------------------

// The arc covers 270 degrees; IGraphics measures angles clockwise from 12 o'clock.
static constexpr float kArcStart = -135.f;
static constexpr float kArcEnd = 135.f;

Knob::Knob(const IRECT& bounds, int paramIdx, const char* label)
: IKnobControlBase(bounds, paramIdx)
{
  if (label)
    mLabel.Set(label);
}

void Knob::OnInit()
{
  if (const IParam* pParam = GetParam())
  {
    if (!mLabel.GetLength())
      mLabel.Set(pParam->GetName());

    // Tooltip: full name and range, e.g. "Pre-delay: 0 to 500 ms".
    WDL_String tip;
    tip.SetFormatted(192, "%s: %g to %g %s. Click the value to type it; double-click the knob to reset.",
                     pParam->GetName(), pParam->GetMin(), pParam->GetMax(), pParam->GetLabel());
    SetTooltip(tip.Get());
  }
}

void Knob::OnResize()
{
  // Label row, ring, value row. The ring keeps a square aspect ratio.
  const float rowH = 2.f * th::kGrid;
  mLabelRect = mRECT.GetFromTop(rowH);
  mValueRect = mRECT.GetFromBottom(rowH);
  const IRECT ringArea = mRECT.GetReducedFromTop(rowH + 4.f).GetReducedFromBottom(rowH + 4.f);
  const float d = std::min(ringArea.W(), ringArea.H());
  mRingRect = ringArea.GetCentredInside(d, d);
  SetTargetRECT(mRingRect.Union(mValueRect));
  SetDirty(false);
}

void Knob::Draw(IGraphics& g)
{
  // Label
  g.DrawText(th::Label(), mLabel.Get(), mLabelRect);

  // Ring: grey track, navy value arc and a short pointer.
  const float cx = mRingRect.MW();
  const float cy = mRingRect.MH();
  const float r = mRingRect.W() * 0.5f - 3.f;
  const float valueAngle = kArcStart + static_cast<float>(GetValue()) * (kArcEnd - kArcStart);

  if (mMouseIsOver)
    g.FillCircle(th::kHover, cx, cy, r - 6.f);

  g.DrawArc(th::kLine, cx, cy, r, kArcStart, kArcEnd, nullptr, 3.f);
  g.DrawArc(th::kAccent, cx, cy, r, kArcStart, valueAngle, nullptr, 3.f);
  g.DrawRadialLine(th::kAccent, cx, cy, valueAngle, r * 0.35f, r * 0.75f, nullptr, 2.f);

  // Value and unit
  WDL_String str;
  if (const IParam* pParam = GetParam())
  {
    pParam->GetDisplay(str);
    if (pParam->GetLabel()[0] != '\0' && std::strcmp(str.Get(), "-inf") != 0)
    {
      str.Append(" ");
      str.Append(pParam->GetLabel());
    }
  }
  // The value sits in a field that shows it can be typed into.
  const float textW = std::max(48.f, std::min(mValueRect.W(), 8.f * static_cast<float>(str.GetLength()) + 16.f));
  const IRECT field = mValueRect.GetCentredInside(textW, mValueRect.H());
  if (mOverValue)
  {
    g.FillRoundRect(th::kHover, field, 3.f);
    g.DrawRoundRect(th::kAccent, field, 3.f);
  }
  else
  {
    g.DrawRoundRect(th::kLine, field, 3.f);
  }
  g.DrawText(th::Value(), str.Get(), mValueRect);
}

void Knob::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  if (mValueRect.Contains(x, y) && !mod.R)
  {
    PromptUserInput(mValueRect);
    return;
  }
  IKnobControlBase::OnMouseDown(x, y, mod);
}

void Knob::OnMouseOver(float x, float y, const IMouseMod& mod)
{
  const bool over = mValueRect.Contains(x, y);
  if (over != mOverValue)
  {
    mOverValue = over;
    SetDirty(false);
  }
  IKnobControlBase::OnMouseOver(x, y, mod);
}

void Knob::OnMouseOut()
{
  mOverValue = false;
  IKnobControlBase::OnMouseOut();
}

// ---------------------------------------------------------------------------
// ValueField
// ---------------------------------------------------------------------------

ValueField::ValueField(const IRECT& bounds, int paramIdx, bool showUnit)
: IControl(bounds, paramIdx)
, mShowUnit(showUnit)
{
}

void ValueField::OnInit()
{
  if (const IParam* pParam = GetParam())
  {
    WDL_String tip;
    tip.SetFormatted(192, "%s: %g to %g %s. Click to type, drag up or down, Ctrl+click to reset.",
                     pParam->GetName(), pParam->GetMin(), pParam->GetMax(), pParam->GetLabel());
    SetTooltip(tip.Get());
  }
}

void ValueField::Draw(IGraphics& g)
{
  if (mMouseIsOver)
    g.FillRoundRect(th::kHover, mRECT, 3.f);
  g.DrawRoundRect(mMouseIsOver ? th::kAccent : th::kLine, mRECT, 3.f);
  WDL_String str;
  if (const IParam* pParam = GetParam())
  {
    pParam->GetDisplay(str);
    if (mShowUnit && pParam->GetLabel()[0] != '\0')
    {
      str.Append(" ");
      str.Append(pParam->GetLabel());
    }
  }
  g.DrawText(th::Value(), str.Get(), mRECT);
}

void ValueField::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mDragged = false;
  mGesture = false;
  if (mod.C)
  {
    mDragged = true; // no text entry on release
    GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx());
    SetValueToDefault();
    GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx());
  }
}

void ValueField::OnMouseDrag(float x, float y, float dX, float dY, const IMouseMod& mod)
{
  if (!GetParam())
    return;
  if (!mGesture)
  {
    GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx());
    mGesture = true;
  }
  mDragged = true;
  const double gearing = mod.S ? 1000. : 200.; // pixels for the whole range
  SetValue(std::clamp(GetValue() - dY / gearing, 0., 1.));
  SetDirty(true);
}

void ValueField::OnMouseUp(float x, float y, const IMouseMod& mod)
{
  if (mGesture)
    GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx());
  mGesture = false;
  if (!mDragged && mRECT.Contains(x, y))
    PromptUserInput(mRECT);
}

void ValueField::OnMouseWheel(float x, float y, const IMouseMod& mod, float d)
{
  GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx());
  SetValue(std::clamp(GetValue() + d * (mod.S ? 0.001 : 0.01), 0., 1.));
  SetDirty(true);
  GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx());
}

// ---------------------------------------------------------------------------
// TabBar
// ---------------------------------------------------------------------------

TabBar::TabBar(const IRECT& bounds, std::vector<std::string> names, std::function<void(int)> onSelect)
: IControl(bounds)
, mNames(std::move(names))
, mOnSelect(std::move(onSelect))
{
  mTabRects.resize(mNames.size());
}

IRECT TabBar::GetTabRect(IGraphics& g, int index) const
{
  // Tabs are laid out left to right, each as wide as its text plus 2 x 16 px padding.
  float x = mRECT.L;
  for (int i = 0; i <= index; i++)
  {
    IRECT textBounds;
    g.MeasureText(th::Body(), mNames[i].c_str(), textBounds);
    const float w = textBounds.W() + 4.f * th::kGrid;
    if (i == index)
      return IRECT(x, mRECT.T, x + w, mRECT.B);
    x += w;
  }
  return IRECT();
}

void TabBar::Draw(IGraphics& g)
{
  for (int i = 0; i < static_cast<int>(mNames.size()); i++)
  {
    const IRECT r = GetTabRect(g, i);
    mTabRects[i] = r;
    const bool selected = (i == mSelected);

    if (i == mHover && !selected)
      g.FillRect(th::kHover, r.GetReducedFromBottom(2.f));

    IText text = selected ? th::Body(EAlign::Center).WithFont(th::kFontBold).WithFGColor(th::kAccent)
                          : th::Body(EAlign::Center).WithFGColor(th::kTextSecondary);
    g.DrawText(text, mNames[i].c_str(), r);

    if (selected)
      g.FillRect(th::kAccent, r.GetFromBottom(2.f).GetHPadded(-th::kGrid));
  }
}

int TabBar::HitTest(float x, float y) const
{
  for (int i = 0; i < static_cast<int>(mTabRects.size()); i++)
    if (mTabRects[i].Contains(x, y))
      return i;
  return -1;
}

void TabBar::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  const int i = HitTest(x, y);
  if (i >= 0 && i != mSelected)
  {
    SetSelected(i);
    if (mOnSelect)
      mOnSelect(i);
  }
}

void TabBar::OnMouseOver(float x, float y, const IMouseMod& mod)
{
  const int i = HitTest(x, y);
  if (i != mHover)
  {
    mHover = i;
    SetDirty(false);
  }
}

void TabBar::OnMouseOut()
{
  mHover = -1;
  SetDirty(false);
}

void TabBar::SetSelected(int index)
{
  mSelected = index;
  SetDirty(false);
}

// ---------------------------------------------------------------------------
// ZoomMenu
// ---------------------------------------------------------------------------

const std::vector<float>& ZoomMenu::Levels()
{
  static const std::vector<float> levels { 0.5f, 0.63f, 0.75f, 0.88f, 1.f, 1.25f, 1.5f, 2.f };
  return levels;
}

ZoomMenu::ZoomMenu(const IRECT& bounds, std::function<float()> getZoom, std::function<void(float)> setZoom)
: IControl(bounds)
, mGetZoom(std::move(getZoom))
, mSetZoom(std::move(setZoom))
{
  SetTooltip("Zoom the whole interface (fits small windows)");
}

void ZoomMenu::Draw(IGraphics& g)
{
  if (mMouseIsOver)
    g.FillRoundRect(th::kHover, mRECT, 4.f);
  g.DrawRoundRect(th::kLine, mRECT, 4.f);

  char str[32];
  std::snprintf(str, sizeof(str), "%d %%", static_cast<int>(mGetZoom() * 100.f + 0.5f));
  g.DrawText(th::Value(), str, mRECT.GetReducedFromRight(14.f));

  // Small "v" arrow on the right
  const float ax = mRECT.R - 12.f;
  const float ay = mRECT.MH();
  g.DrawLine(th::kTextSecondary, ax - 3.f, ay - 2.f, ax, ay + 2.f, nullptr, 1.5f);
  g.DrawLine(th::kTextSecondary, ax, ay + 2.f, ax + 3.f, ay - 2.f, nullptr, 1.5f);
}

void ZoomMenu::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mMenu.Clear();
  const float current = mGetZoom();
  int checked = -1;
  for (size_t i = 0; i < Levels().size(); i++)
  {
    char str[16];
    std::snprintf(str, sizeof(str), "%d %%", static_cast<int>(Levels()[i] * 100.f + 0.5f));
    mMenu.AddItem(str);
    if (std::abs(Levels()[i] - current) < 0.01f)
      checked = static_cast<int>(i);
  }
  if (checked >= 0)
    mMenu.CheckItemAlone(checked);
  GetUI()->CreatePopupMenu(*this, mMenu, mRECT);
}

void ZoomMenu::OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx)
{
  if (!pSelectedMenu)
    return;
  const int idx = pSelectedMenu->GetChosenItemIdx();
  if (idx >= 0 && idx < static_cast<int>(Levels().size()))
    mSetZoom(Levels()[idx]);
}

// ---------------------------------------------------------------------------
// TextToggle
// ---------------------------------------------------------------------------

TextToggle::TextToggle(const IRECT& bounds, const char* offLabel, const char* onLabel, std::function<void(bool)> onChange, bool initialState)
: IControl(bounds)
, mOffLabel(offLabel)
, mOnLabel(onLabel)
, mOnChange(std::move(onChange))
, mState(initialState)
{
}

bool TextToggle::IsDirty()
{
  if (mStateFunc && mStateFunc() != mState)
  {
    mState = mStateFunc();
    return true;
  }
  return IControl::IsDirty();
}

void TextToggle::Draw(IGraphics& g)
{
  if (mState)
    g.FillRoundRect(th::kAccentSoft, mRECT, 4.f);
  else if (mMouseIsOver)
    g.FillRoundRect(th::kHover, mRECT, 4.f);
  g.DrawRoundRect(mState ? th::kAccent : th::kLine, mRECT, 4.f);
  const IText text = th::Value().WithFGColor(mState ? th::kAccent : th::kText);
  g.DrawText(text, (mState ? mOnLabel : mOffLabel).c_str(), mRECT);
}

void TextToggle::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mState = !mState;
  if (mOnChange)
    mOnChange(mState);
  SetDirty(false);
}

// ---------------------------------------------------------------------------
// EnumMenu
// ---------------------------------------------------------------------------

EnumMenu::EnumMenu(const IRECT& bounds, int paramIdx, const char* label, bool compact)
: IControl(bounds, paramIdx)
, mCompact(compact)
{
  if (label)
    mLabel.Set(label);
}

void EnumMenu::OnInit()
{
  if (const IParam* pParam = GetParam())
  {
    if (!mLabel.GetLength())
      mLabel.Set(pParam->GetName());
    SetTooltip(pParam->GetName());
  }
}

IRECT EnumMenu::BoxRect() const
{
  return mCompact ? mRECT : mRECT.GetReducedFromTop(2.f * th::kGrid + 4.f);
}

void EnumMenu::Draw(IGraphics& g)
{
  // Label above an outlined box, or "Label: choice" in the box (compact).
  const IRECT box = BoxRect();
  if (!mCompact)
    g.DrawText(th::Label(EAlign::Near), mLabel.Get(), mRECT.GetFromTop(2.f * th::kGrid));

  if (mMouseIsOver)
    g.FillRoundRect(th::kHover, box, 4.f);
  g.DrawRoundRect(th::kLine, box, 4.f);

  WDL_String str;
  if (const IParam* pParam = GetParam())
    pParam->GetDisplay(str);
  if (mCompact)
  {
    WDL_String full;
    full.SetFormatted(128, "%s: %s", mLabel.Get(), str.Get());
    str = full;
  }
  g.DrawText(th::Value(EAlign::Near), str.Get(), box.GetReducedFromLeft(th::kGrid).GetReducedFromRight(16.f));

  const float ax = box.R - 12.f;
  const float ay = box.MH();
  g.DrawLine(th::kTextSecondary, ax - 3.f, ay - 2.f, ax, ay + 2.f, nullptr, 1.5f);
  g.DrawLine(th::kTextSecondary, ax, ay + 2.f, ax + 3.f, ay - 2.f, nullptr, 1.5f);
}

void EnumMenu::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  const IParam* pParam = GetParam();
  if (!pParam)
    return;
  mMenu.Clear();
  const int n = pParam->NDisplayTexts();
  for (int i = 0; i < n; i++)
    mMenu.AddItem(pParam->GetDisplayTextAtIdx(i));
  mMenu.CheckItemAlone(pParam->Int() - static_cast<int>(pParam->GetMin()));
  GetUI()->CreatePopupMenu(*this, mMenu, BoxRect());
}

void EnumMenu::OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx)
{
  if (!pSelectedMenu || !GetParam())
    return;
  const int idx = pSelectedMenu->GetChosenItemIdx();
  if (idx < 0)
    return;
  const IParam* pParam = GetParam();
  GetDelegate()->BeginInformHostOfParamChangeFromUI(GetParamIdx());
  SetValue(pParam->ToNormalized(pParam->GetMin() + idx));
  SetDirty(true);
  GetDelegate()->EndInformHostOfParamChangeFromUI(GetParamIdx());
}

// ---------------------------------------------------------------------------
// ActionMenu
// ---------------------------------------------------------------------------

ActionMenu::ActionMenu(const IRECT& bounds, const char* label, std::vector<std::string> items, std::function<void(int)> onChoose)
: IControl(bounds)
, mLabel(label)
, mItems(std::move(items))
, mOnChoose(std::move(onChoose))
{
}

void ActionMenu::Draw(IGraphics& g)
{
  if (mMouseIsOver)
    g.FillRoundRect(th::kHover, mRECT, 4.f);
  g.DrawRoundRect(th::kLine, mRECT, 4.f);
  if (mLabelFunc)
    mShown = mLabelFunc();
  g.DrawText(th::Value(), mLabelFunc ? mShown.c_str() : mLabel.c_str(), mRECT.GetReducedFromRight(14.f));
  const float ax = mRECT.R - 12.f;
  const float ay = mRECT.MH();
  g.DrawLine(th::kTextSecondary, ax - 3.f, ay - 2.f, ax, ay + 2.f, nullptr, 1.5f);
  g.DrawLine(th::kTextSecondary, ax, ay + 2.f, ax + 3.f, ay - 2.f, nullptr, 1.5f);
}

bool ActionMenu::IsDirty()
{
  // A computed label changes with other parameters: redraw when it differs.
  if (mLabelFunc && mLabelFunc() != mShown)
    return true;
  return IControl::IsDirty();
}

void ActionMenu::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mMenu.Clear();
  for (const auto& item : mItems)
    mMenu.AddItem(item.c_str());
  GetUI()->CreatePopupMenu(*this, mMenu, mRECT);
}

void ActionMenu::OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx)
{
  if (!pSelectedMenu)
    return;
  const int idx = pSelectedMenu->GetChosenItemIdx();
  if (idx >= 0 && idx < static_cast<int>(mItems.size()) && mOnChoose)
    mOnChoose(idx);
}

// ---------------------------------------------------------------------------
// PresetMenu
// ---------------------------------------------------------------------------

PresetMenu::PresetMenu(const IRECT& bounds, std::vector<Category> categories, std::function<void(int)> onChoose,
                       std::function<std::string()> currentName)
: IControl(bounds)
, mCategories(std::move(categories))
, mOnChoose(std::move(onChoose))
, mCurrentName(std::move(currentName))
{
  SetTooltip("Factory presets: each space in a Neutral, Warm or Bright version. "
             "Levels (input, dry, wet, output) and engine settings are kept.");
}

bool PresetMenu::IsDirty()
{
  // The name changes as soon as a parameter moves away from the preset.
  if (mCurrentName && mCurrentName() != mShown)
    return true;
  return IControl::IsDirty();
}

void PresetMenu::Draw(IGraphics& g)
{
  mShown = mCurrentName ? mCurrentName() : std::string();
  if (mMouseIsOver)
    g.FillRoundRect(th::kHover, mRECT, 4.f);
  g.DrawRoundRect(th::kLine, mRECT, 4.f);
  g.DrawText(th::Label(EAlign::Near), "Preset", mRECT.GetReducedFromLeft(th::kGrid));
  g.DrawText(th::Value(EAlign::Near), mShown.c_str(), mRECT.GetReducedFromLeft(60.f).GetReducedFromRight(16.f));
  const float ax = mRECT.R - 12.f;
  const float ay = mRECT.MH();
  g.DrawLine(th::kTextSecondary, ax - 3.f, ay - 2.f, ax, ay + 2.f, nullptr, 1.5f);
  g.DrawLine(th::kTextSecondary, ax, ay + 2.f, ax + 3.f, ay - 2.f, nullptr, 1.5f);
}

void PresetMenu::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  mMenu.Clear();
  for (const auto& cat : mCategories)
  {
    auto* sub = new IPopupMenu(cat.name.c_str());
    for (const auto& [name, index] : cat.items)
    {
      auto* item = sub->AddItem(new IPopupMenu::Item(name.c_str(), IPopupMenu::Item::kNoFlags, index));
      if (name == mShown || (cat.name + " (" + name + ")") == mShown)
        item->SetChecked(true);
    }
    mMenu.AddItem(cat.name.c_str(), sub);
  }
  GetUI()->CreatePopupMenu(*this, mMenu, mRECT);
}

void PresetMenu::OnPopupMenuSelection(IPopupMenu* pSelectedMenu, int valIdx)
{
  if (!pSelectedMenu)
    return;
  const IPopupMenu::Item* item = pSelectedMenu->GetChosenItem();
  if (item && item->GetTag() >= 0 && mOnChoose)
    mOnChoose(item->GetTag());
}

// ---------------------------------------------------------------------------
// IconButton
// ---------------------------------------------------------------------------

IconButton::IconButton(const IRECT& bounds, Icon icon, std::function<void()> onClick, std::function<bool()> enabled)
: IControl(bounds)
, mIcon(icon)
, mOnClick(std::move(onClick))
, mEnabled(std::move(enabled))
{
}

bool IconButton::IsDirty()
{
  const bool en = !mEnabled || mEnabled();
  if (en != mShownEnabled)
    return true;
  return IControl::IsDirty();
}

void IconButton::Draw(IGraphics& g)
{
  mShownEnabled = !mEnabled || mEnabled();
  if (mMouseIsOver && mShownEnabled)
    g.FillRoundRect(th::kHover, mRECT, 4.f);
  g.DrawRoundRect(th::kLine, mRECT, 4.f);
  const IColor c = mShownEnabled ? th::kText : th::kLine;
  const float cx = mRECT.MW(), cy = mRECT.MH();
  const float r = 0.25f * std::min(mRECT.W(), mRECT.H());
  switch (mIcon)
  {
  case Icon::Prev:
    g.FillTriangle(c, cx + 0.6f * r, cy - r, cx + 0.6f * r, cy + r, cx - 0.8f * r, cy);
    break;
  case Icon::Next:
    g.FillTriangle(c, cx - 0.6f * r, cy - r, cx - 0.6f * r, cy + r, cx + 0.8f * r, cy);
    break;
  case Icon::Undo:
  case Icon::Redo:
  {
    // A half circle over the top (iPlug2 arcs: 0 degrees is up, clockwise),
    // with an arrow head pointing down at the left end (undo) or right end (redo).
    const float s = mIcon == Icon::Undo ? -1.f : 1.f;
    const float y0 = cy + 0.35f * r;
    g.DrawArc(c, cx, y0, r, -90.f, 90.f, nullptr, 1.5f);
    const float ax = cx + s * r;
    g.FillTriangle(c, ax - 0.5f * r, y0, ax + 0.5f * r, y0, ax, y0 + 0.6f * r);
    break;
  }
  case Icon::Copy:
    g.DrawRect(c, IRECT(cx - r, cy - 0.6f * r, cx + 0.35f * r, cy + r), nullptr, 1.5f);
    g.DrawRect(c, IRECT(cx - 0.35f * r, cy - r, cx + r, cy + 0.6f * r), nullptr, 1.5f);
    break;
  }
}

void IconButton::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  if ((!mEnabled || mEnabled()) && mOnClick)
    mOnClick();
  SetDirty(false);
}

// ---------------------------------------------------------------------------
// ABSwitch
// ---------------------------------------------------------------------------

ABSwitch::ABSwitch(const IRECT& bounds, std::function<int()> getActive, std::function<void(int)> onSelect)
: IControl(bounds)
, mGetActive(std::move(getActive))
, mOnSelect(std::move(onSelect))
{
}

bool ABSwitch::IsDirty()
{
  return mGetActive() != mShown || IControl::IsDirty();
}

void ABSwitch::Draw(IGraphics& g)
{
  mShown = mGetActive();
  static const char* names[2] = { "A", "B" };
  for (int i = 0; i < 2; i++)
  {
    const IRECT r = mRECT.SubRectHorizontal(2, i);
    if (i == mShown)
      g.FillRect(th::kAccentSoft, r);
    g.DrawText(th::Value().WithFGColor(i == mShown ? th::kAccent : th::kTextSecondary), names[i], r);
  }
  g.DrawRoundRect(th::kLine, mRECT, 4.f);
  g.DrawLine(th::kLine, mRECT.MW(), mRECT.T, mRECT.MW(), mRECT.B);
}

void ABSwitch::OnMouseDown(float x, float y, const IMouseMod& mod)
{
  const int i = x < mRECT.MW() ? 0 : 1;
  if (i != mGetActive())
    mOnSelect(i);
  SetDirty(false);
}

// ---------------------------------------------------------------------------
// LiveText
// ---------------------------------------------------------------------------

LiveText::LiveText(const IRECT& bounds, std::function<std::string()> getText, const IText& text)
: IControl(bounds)
, mGetText(std::move(getText))
{
  mText = text;
  mIgnoreMouse = true;
}

bool LiveText::IsDirty()
{
  // Poll about four times per second at 60 fps.
  if (++mFrames < 15)
    return IControl::IsDirty();
  mFrames = 0;
  const std::string now = mGetText();
  if (now != mLast)
  {
    mLast = now;
    return true;
  }
  return IControl::IsDirty();
}

void LiveText::Draw(IGraphics& g)
{
  if (mLast.empty())
    mLast = mGetText();
  g.DrawText(mText, mLast.c_str(), mRECT);
}

// ---------------------------------------------------------------------------
// WarningBadge
// ---------------------------------------------------------------------------

WarningBadge::WarningBadge(const IRECT& bounds, std::function<std::pair<std::string, std::string>()> getState)
: IControl(bounds)
, mGetState(std::move(getState))
{
}

bool WarningBadge::IsDirty()
{
  if (++mFrames < 15)
    return IControl::IsDirty();
  mFrames = 0;
  const auto state = mGetState();
  if (state.first != mShown || state.second != mTip)
  {
    mShown = state.first;
    mTip = state.second;
    SetTooltip(mTip.empty() ? nullptr : mTip.c_str());
    return true;
  }
  return IControl::IsDirty();
}

void WarningBadge::Draw(IGraphics& g)
{
  if (mShown.empty())
    return;
  const IColor fill { 255, 251, 243, 243 };
  const IColor border { 255, 227, 197, 197 };
  g.FillRoundRect(fill, mRECT, 4.f);
  g.DrawRoundRect(border, mRECT, 4.f);
  // Triangle with an exclamation mark, drawn as vectors.
  const float s = 11.f;
  const float x0 = mRECT.L + 8.f, cy = mRECT.MH();
  g.PathMoveTo(x0 + 0.5f * s, cy - 0.5f * s);
  g.PathLineTo(x0 + s, cy + 0.45f * s);
  g.PathLineTo(x0, cy + 0.45f * s);
  g.PathClose();
  g.PathStroke(th::kWarning, 1.3f);
  g.DrawLine(th::kWarning, x0 + 0.5f * s, cy - 0.15f * s, x0 + 0.5f * s, cy + 0.12f * s, nullptr, 1.3f);
  g.FillCircle(th::kWarning, x0 + 0.5f * s, cy + 0.3f * s, 0.8f);
  g.DrawText(th::Body().WithFGColor(th::kWarning), mShown.c_str(), mRECT.GetReducedFromLeft(x0 - mRECT.L + s + 6.f));
}

// ---------------------------------------------------------------------------
// ChannelMeters
// ---------------------------------------------------------------------------

ChannelMeters::ChannelMeters(const IRECT& bounds, std::function<std::vector<std::string>()> getNames, std::function<float(int)> getPeak)
: IControl(bounds)
, mGetNames(std::move(getNames))
, mGetPeak(std::move(getPeak))
{
  mIgnoreMouse = true;
}

void ChannelMeters::Draw(IGraphics& g)
{
  const std::vector<std::string> names = mGetNames();
  const int n = std::min(8, static_cast<int>(names.size()));
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  const float dt = mLastTime > 0. ? static_cast<float>(std::min(0.5, now - mLastTime)) : 0.f;
  mLastTime = now;
  constexpr float kFloorDb = -60.f;
  constexpr float kLabelH = 36.f;
  const IRECT area = mRECT.GetReducedFromBottom(kLabelH);
  for (int i = 0; i < 8; i++)
  {
    const float peak = mGetPeak(i);
    const float db = peak > 1e-6f ? 20.f * std::log10(peak) : -120.f;
    mLevelDb[i] = std::max(db, mLevelDb[i] - 20.f * dt);
    mHoldDb[i] = std::max(db, mHoldDb[i] - 6.f * dt);
  }
  if (n <= 0)
    return;
  const float cellW = area.W() / n;
  const float barW = std::min(26.f, cellW - 12.f);
  for (int i = 0; i < n; i++)
  {
    const IRECT cell = area.SubRectHorizontal(n, i);
    const IRECT bar = cell.GetCentredInside(barW, area.H());
    g.FillRect(th::kPanel, bar);
    const float frac = std::clamp((mLevelDb[i] - kFloorDb) / -kFloorDb, 0.f, 1.f);
    if (frac > 0.f)
      g.FillRect(mLevelDb[i] > -0.1f ? th::kWarning : th::kAccent, bar.GetFromBottom(bar.H() * frac));
    g.DrawRect(th::kLine, bar);
    const IRECT label = IRECT(cell.L, area.B + 4.f, cell.R, area.B + 20.f);
    g.DrawText(th::Value().WithFGColor(th::kText), names[i].c_str(), label);
    char buf[24];
    if (mHoldDb[i] <= kFloorDb)
      std::snprintf(buf, sizeof(buf), "-inf");
    else
      std::snprintf(buf, sizeof(buf), "%.0f dB", mHoldDb[i]);
    g.DrawText(th::Label().WithSize(11.f), buf, label.GetVShifted(16.f));
  }
}

// ---------------------------------------------------------------------------
// PagePlaceholder
// ---------------------------------------------------------------------------

PagePlaceholder::PagePlaceholder(const IRECT& bounds, const char* title, const char* description, const char* milestone)
: IControl(bounds)
, mTitle(title)
, mDescription(description)
, mMilestone(milestone)
{
  mIgnoreMouse = true;
}

void PagePlaceholder::Draw(IGraphics& g)
{
  g.FillRoundRect(th::kPanel, mRECT, 6.f);
  g.DrawRoundRect(th::kLine, mRECT, 6.f);

  const IRECT inner = mRECT.GetPadded(-3.f * th::kGrid);
  const IRECT titleRect = inner.GetFromTop(3.f * th::kGrid);
  g.DrawText(th::Title(), mTitle.c_str(), titleRect);

  const IRECT descRect = titleRect.GetVShifted(3.f * th::kGrid);
  g.DrawText(th::Body().WithFGColor(th::kTextSecondary), mDescription.c_str(), descRect);

  const IRECT msRect = descRect.GetVShifted(3.f * th::kGrid);
  g.DrawText(th::Value(EAlign::Near).WithFGColor(th::kAccent), mMilestone.c_str(), msRect);
}

} // namespace vr::ui

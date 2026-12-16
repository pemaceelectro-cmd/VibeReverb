// VibeReverb - visual theme.
//
// Light monochrome palette with a single navy accent, three text sizes and an
// 8 px grid (docs/ARCHITECTURE.md, sections 9.1 and 9.1b).
// Contrast against kBackground: kText about 15:1, kTextSecondary 6.5:1, kAccent 12:1.
#pragma once

#include "IGraphicsStructs.h"

namespace vr::theme {

using iplug::igraphics::IColor;
using iplug::igraphics::IText;
using iplug::igraphics::EAlign;
using iplug::igraphics::EVAlign;

// --- Colours ---
inline const IColor kBackground     {255, 245, 245, 243}; // window background
inline const IColor kPanel          {255, 255, 255, 255}; // content panels
inline const IColor kLine           {255, 214, 214, 210}; // 1 px separators and tracks
inline const IColor kHover          {255, 232, 232, 229}; // hover fill
inline const IColor kText           {255,  30,  30,  30}; // main text
inline const IColor kTextSecondary  {255,  88,  88,  88}; // labels, units
inline const IColor kAccent         {255,  31,  47,  92}; // navy: active / selected only
inline const IColor kAccentSoft     { 30,  31,  47,  92}; // navy tint for fills
inline const IColor kWarning        {255, 150,  52,  52}; // muted red, always with text

// --- Fonts (loaded in VibeReverb.cpp) ---
inline constexpr const char* kFontRegular = "Roboto-Regular";
inline constexpr const char* kFontBold = "Roboto-Bold";

// --- Type scale (sizes at 100 % zoom) ---
inline constexpr float kSizeTitle = 15.f;
inline constexpr float kSizeLabel = 13.f;
inline constexpr float kSizeValue = 12.f;

inline IText Title(EAlign align = EAlign::Near) { return IText(kSizeTitle, kText, kFontBold, align, EVAlign::Middle); }
inline IText Label(EAlign align = EAlign::Center) { return IText(kSizeLabel, kTextSecondary, kFontRegular, align, EVAlign::Middle); }
inline IText Value(EAlign align = EAlign::Center) { return IText(kSizeValue, kText, kFontRegular, align, EVAlign::Middle); }
inline IText Body(EAlign align = EAlign::Near) { return IText(kSizeLabel, kText, kFontRegular, align, EVAlign::Middle); }

// --- Layout grid ---
inline constexpr float kGrid = 8.f;
inline constexpr float kHeaderHeight = 48.f;
inline constexpr float kTabBarHeight = 36.f;
inline constexpr float kStripHeight = 112.f;

/** Outer margin: 16 px at the 800x600 minimum, growing to 24 px from 900 px wide. */
inline float Margin(float width)
{
  const float t = (width - 800.f) / 100.f;
  return 16.f + 8.f * (t < 0.f ? 0.f : (t > 1.f ? 1.f : t));
}

} // namespace vr::theme

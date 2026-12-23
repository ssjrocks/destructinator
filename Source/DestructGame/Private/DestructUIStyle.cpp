// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructUIStyle.h"

#include "Brushes/SlateColorBrush.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Styling/CoreStyle.h"

namespace DestructUI {

FSlateFontInfo Font(int32 Size, const ANSICHAR* Weight) { return FCoreStyle::GetDefaultFontStyle(Weight, Size); }

const FSlateBrush* Brush(EBrush B) {
    static const FSlateRoundedBoxBrush Panel(FLinearColor(0.010f, 0.011f, 0.014f, 0.90f), 12.f, FLinearColor(1.f, 1.f, 1.f, 0.07f), 1.f);
    static const FSlateRoundedBoxBrush Card(FLinearColor(1.f, 1.f, 1.f, 0.05f), 8.f);
    static const FSlateRoundedBoxBrush CardHot(FLinearColor(1.0f, 0.52f, 0.12f, 0.22f), 8.f, AccentColour, 1.5f);
    static const FSlateRoundedBoxBrush Chip(FLinearColor(0.01f, 0.01f, 0.012f, 0.72f), 6.f);
    static const FSlateColorBrush White(FLinearColor::White);
    static const FSlateColorBrush Dim(FLinearColor(0.f, 0.f, 0.f, 0.5f));
    static const FSlateRoundedBoxBrush Badge(FLinearColor(1.f, 1.f, 1.f, 0.12f), 5.f);
    static const FSlateRoundedBoxBrush BadgeHot(AccentColour, 5.f);
    switch (B) {
        case EBrush::Panel: return &Panel;
        case EBrush::Card: return &Card;
        case EBrush::CardHot: return &CardHot;
        case EBrush::Chip: return &Chip;
        case EBrush::White: return &White;
        case EBrush::Dim: return &Dim;
        case EBrush::Badge: return &Badge;
        case EBrush::BadgeHot: return &BadgeHot;
    }
    return &White;
}

namespace {

FButtonStyle Make(const FLinearColor& Normal, const FLinearColor& Hovered, float Radius, const FMargin& Pad, bool bOutline) {
    FButtonStyle S;
    const FLinearColor Edge = bOutline ? AccentColour : FLinearColor::Transparent;
    S.SetNormal(FSlateRoundedBoxBrush(Normal, Radius));
    S.SetHovered(FSlateRoundedBoxBrush(Hovered, Radius, Edge, bOutline ? 1.5f : 0.f));
    S.SetPressed(FSlateRoundedBoxBrush(Hovered * FLinearColor(0.8f, 0.8f, 0.8f, 1.f), Radius, Edge, bOutline ? 1.5f : 0.f));
    S.SetDisabled(FSlateRoundedBoxBrush(FLinearColor(Normal.R, Normal.G, Normal.B, Normal.A * 0.4f), Radius));
    S.SetNormalPadding(Pad);
    S.SetPressedPadding(FMargin(Pad.Left, Pad.Top + 1.f, Pad.Right, Pad.Bottom - 1.f));
    return S;
}

}  // namespace

const FButtonStyle& Button(EButton B) {
    static const FButtonStyle Menu = Make(FLinearColor(1.f, 1.f, 1.f, 0.06f), FLinearColor(1.0f, 0.52f, 0.12f, 0.25f), 8.f,
                                          FMargin(18.f, 10.f), true);
    static const FButtonStyle Small = Make(FLinearColor(1.f, 1.f, 1.f, 0.08f), FLinearColor(1.0f, 0.52f, 0.12f, 0.3f), 6.f,
                                           FMargin(10.f, 4.f), false);
    static const FButtonStyle Tab = Make(FLinearColor(1.f, 1.f, 1.f, 0.0f), FLinearColor(1.f, 1.f, 1.f, 0.08f), 6.f,
                                         FMargin(14.f, 6.f), false);
    static const FButtonStyle TabOn = Make(FLinearColor(1.0f, 0.52f, 0.12f, 0.3f), FLinearColor(1.0f, 0.52f, 0.12f, 0.4f), 6.f,
                                           FMargin(14.f, 6.f), false);
    static const FButtonStyle Card = Make(FLinearColor(1.f, 1.f, 1.f, 0.05f), FLinearColor(1.0f, 0.52f, 0.12f, 0.22f), 8.f,
                                          FMargin(16.f, 12.f), true);
    switch (B) {
        case EButton::Menu: return Menu;
        case EButton::Small: return Small;
        case EButton::Tab: return Tab;
        case EButton::TabOn: return TabOn;
        case EButton::Card: return Card;
    }
    return Menu;
}

}  // namespace DestructUI

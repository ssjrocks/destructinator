// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The look of the game's Slate UI, made in code: the engine's Roboto font, rounded panels and buttons. No assets.
#pragma once

#include "CoreMinimal.h"
#include "Fonts/SlateFontInfo.h"
#include "Styling/SlateTypes.h"

namespace DestructUI {

inline const FLinearColor TextColour(0.93f, 0.93f, 0.93f);
inline const FLinearColor DimColour(0.62f, 0.63f, 0.66f);
inline const FLinearColor AccentColour(1.0f, 0.52f, 0.12f);  // demolition orange
inline const FLinearColor WarnColour(1.0f, 0.78f, 0.25f);
inline const FLinearColor DisabledColour(0.42f, 0.42f, 0.44f);

FSlateFontInfo Font(int32 Size, const ANSICHAR* Weight = "Regular");  // Regular, Bold, Light, Italic

enum class EBrush : uint8 { Panel, Card, CardHot, Chip, White, Dim, Badge, BadgeHot };
const FSlateBrush* Brush(EBrush B);

enum class EButton : uint8 { Menu, Small, Tab, TabOn, Card };
const FButtonStyle& Button(EButton B);

}  // namespace DestructUI

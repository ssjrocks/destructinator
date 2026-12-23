// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The HUD's widgets: the overlay shown while playing (crosshair; the tool, what it's doing and the modes on the left;
// the inspect readout with its colour key; notices at the top; frame and solver cost on the right; keys and version
// along the bottom) and the tool wheel. Both draw what ADestructHUD::HudText() and the wheel state say, every frame.
#pragma once

#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"

class ADestructHUD;

class SDestructHudOverlay : public SCompoundWidget {
public:
    SLATE_BEGIN_ARGS(SDestructHudOverlay) {}
    SLATE_ARGUMENT(TWeakObjectPtr<ADestructHUD>, Hud)
    SLATE_END_ARGS()

    void Construct(const FArguments& InArgs);
};

class SDestructToolWheel : public SCompoundWidget {
public:
    SLATE_BEGIN_ARGS(SDestructToolWheel) {}
    SLATE_ARGUMENT(TWeakObjectPtr<ADestructHUD>, Hud)
    SLATE_END_ARGS()

    void Construct(const FArguments& InArgs);
};

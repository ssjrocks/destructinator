// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Canvas HUD: crosshair, the tool and what it's doing, inspect readout, time scale, frame and solver cost.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "DestructHUD.generated.h"

UCLASS()
class DESTRUCTGAME_API ADestructHUD : public AHUD {
    GENERATED_BODY()

public:
    virtual void DrawHUD() override;

private:
    void Lines(const FString& Text, float X, float& Y, const FLinearColor& Colour, float Scale);
    double SmoothedFrameMs = 0;
};

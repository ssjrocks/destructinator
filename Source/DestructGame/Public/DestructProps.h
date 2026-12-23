// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Props the spawn menu can drop in front of the player: solid boxes of real materials at their real masses, as debris
// pieces in the debris world (ADestructDebris::AddPiece), so they fall, stack, and load whatever floor they land on.
// Only solid boxes for now: a hollow thing (a container, a car) needs its own shape and inertia.
#pragma once

#include "CoreMinimal.h"

struct FDestructProp {
    FText Name;
    FText Note;
    FVector SizeM;  // along its own axes, m
    double MassKg;
    float Look[5];  // base colour RGB (linear), metallic, roughness, as M_Structure reads them
};

TConstArrayView<FDestructProp> DestructProps();

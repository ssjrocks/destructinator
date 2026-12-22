// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Hand tools and charges, described by what they physically do to a member: how much section they take
// away per second in each material, and how hard a blow lands. The rates are estimates from typical
// manufacturer and trade figures (sources in the .cpp); they are meant to be refined against measurements.
#pragma once

#include "CoreMinimal.h"
#include "DestructBuilding.h"

enum class EDestructTool : uint8 {
    Hammer, Sledgehammer, Jackhammer, AngleGrinder, OxyTorch, ThermalLance, C4, WreckingBall, Count
};

struct FDestructToolSpec {
    const TCHAR* Name;
    const TCHAR* Note;   // one line for the HUD
    float Reach;         // m from the eye
    // Section area taken away per second of use, m^2/s, for steel, concrete, masonry, timber.
    float CutRate[4];
    float Impulse;        // N s per blow
    float BlowsPerSecond; // 0: works continuously
};

const FDestructToolSpec& DestructToolSpec(EDestructTool Tool);

// One M112 block of C4 (1.25 lb).
constexpr double kC4BlockKg = 0.57;

// C4 (kg) that cuts a member of this material, section area (m^2), depth and width (m) right through when
// placed against it. A concrete wall (bWall) is breached through its thickness, as a brick one is.
double C4ToCut(EDestructMaterial Material, double AreaM2, double DepthM, double WidthM = 0.0, bool bWall = false);
// How far (m) a contact charge of Kg of C4 breaks out brickwork or concrete round it: the breaching formula
// C4ToCut uses (P = R^3 K C) solved for R. 0 for steel and timber, which charges cut but don't breach.
double C4BreachRadius(EDestructMaterial Material, double Kg);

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

// ---- Tool settings (Shift and the mouse wheel; docs/tools.md, "Tool settings")
//
// The real-world choices a tool comes in: a disc size, a head weight, a breaker's class, a cutting tip, a lance rod,
// a charge's size. Each is what changes against the tool's spec above, which is its default choice.
struct FDestructToolOption {
    FString Label;              // short, for the HUD and the wheel: 9" (230 mm)
    FString Note;               // one line: what it is and does
    double RateScale = 1.0;     // times the spec's CutRate
    double Impulse = 0;         // N s a blow, for the hammers (0: the spec's)
    double BlowsPerSecond = 0;  // swings or blows a second (0: the spec's)
    double BlowJ = 0;           // J a blow, for the hammers and breakers
    double DepthM = 0;          // grinder: how deep its disc cuts, m, past the flange and the guard (0: no limit)
    double TipMaxM = 0;         // torch: the thickest steel its tip is rated for, m
    double ModelScale = 1.0;    // the held model's disc, head, rod or body against the default
    double MassKg = 0;          // what the tool weighs, or the charge
    int32 Blocks = 0;           // C4: M112 blocks in a charge
};
// The choices a tool has (none for the wrecking ball yet), smallest first.
const TArray<FDestructToolOption>& DestructToolOptions(EDestructTool Tool);
// The one the spec describes, and so the one a tool starts on.
int32 DestructToolDefaultOption(EDestructTool Tool);
// How fast an oxy-acetylene cut runs through steel plate this thick (m/s), from the tip chart in the .cpp. Its tip
// must be rated for the plate; a bigger tip doesn't cut a given plate faster, only thicker plate.
double OxyCutSpeed(double PlateM);

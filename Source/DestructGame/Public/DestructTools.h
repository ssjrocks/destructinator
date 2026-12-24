// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Hand tools and charges, described by what they physically do to a member: how much section they take
// away per second in each material, and how hard a blow lands. The rates are estimates from typical
// manufacturer and trade figures (sources in the .cpp); they are meant to be refined against measurements.
#pragma once

#include "CoreMinimal.h"
#include "DestructBuilding.h"

enum class EDestructTool : uint8 {
    Hammer, Sledgehammer, Jackhammer, AngleGrinder, OxyTorch, ThermalLance, C4, WreckingBall, Molotov, Flamethrower,
    Thermite, Count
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

// ---- Tool settings (Shift and the mouse wheel; docs/tools.md)
//
// The real-world choices a tool comes in: a disc size, a head weight, a breaker's class, a cutting tip, a lance rod,
// a charge's size, a wrecking ball's weight. Each is what changes against the tool's spec above, which is its default
// choice.
struct FDestructToolOption {
    FString Label;              // short, for the HUD and the wheel: 9" (230 mm)
    FString Note;               // one line: what it is and does
    double RateScale = 1.0;     // times the spec's CutRate
    double Impulse = 0;         // N s a blow, for the hammers (0: the spec's)
    double BlowsPerSecond = 0;  // swings or blows a second (0: the spec's)
    double DepthM = 0;          // grinder: how deep its disc cuts, m, past the flange and the guard (0: no limit)
    double TipMaxM = 0;         // torch: the thickest steel its tip is rated for, m (0: no limit)
    double ModelScale = 1.0;    // the held model's disc, head, rod or body against the default's
    double MassKg = 0;          // what the tool, the ball or the charge weighs
    int32 Blocks = 0;           // C4: M112 blocks in a charge
    double VolumeL = 0;         // Molotov: litres of gasoline in the bottle; flamethrower: in its tanks
    double SpeedMs = 0;         // thrown or squirted: how fast it leaves the hand or the nozzle, m/s
    double FlowLs = 0;          // flamethrower: litres a second
    double BurnS = 0;           // thermite: how long the charge burns, s
};
// The choices a tool has, smallest first.
const TArray<FDestructToolOption>& DestructToolOptions(EDestructTool Tool);
// The one the spec describes, and so the one a tool starts on.
int32 DestructToolDefaultOption(EDestructTool Tool);
// The tool's spec with one of its choices made: its rates, blow and blow rate.
FDestructToolSpec DestructToolWith(EDestructTool Tool, int32 Option);

// The most of a solid section (W by D m) a disc that cuts DepthM deep can take away, a share of it: the rim it reaches
// from every face. A wall is only reached from its two faces (its ends run on into the next piece).
double DiscReach(double DepthM, double WidthM, double SectionDepthM, bool bWall);
// The smallest tip rated for steel this thick (m), or INDEX_NONE.
int32 TipForPlate(double PlateM);
// A C4 charge of so many M112 blocks as it is placed: (out from the face, along the block, up the stack), cm.
FVector C4ChargeSize(int32 Blocks);
// The delays (ms) a C4 charge's detonator comes in, 0 first: a nonelectric millisecond series.
const TArray<int32>& DetonatorDelaysMs();
// The radius (m) of a wrecking ball of MassKg: a steel sphere, the 2.7 t one 0.9 m across.
double BallRadius(double MassKg);

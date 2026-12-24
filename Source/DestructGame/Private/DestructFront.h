// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// What a map building's front is like (docs/kit.md, "Dressing other buildings"): its era's facade and its wall's colour,
// chosen from its record. The city's massing and the simulated building that takes its place both ask here, so a
// building keeps its look when it goes live.
#pragma once

#include "CoreMinimal.h"
#include "DestructBuilding.h"
#include "DestructKit.h"
#include "Structure/ArchetypeDesigner.h"

#include <vector>

// The walls' materials, in the order of the city's looks (DestructCity.cpp, ELook).
enum class EFrontWall : uint8 { GlassBlue, GlassGreen, Concrete, WhiteBrick, Limestone, BuffBrick, RedBrick, Brownstone, Count };

struct FBuildingFront {
    EDestructFacade Style = EDestructFacade::None;
    EFrontWall Wall = EFrontWall::Concrete;
    bool bBands = false;  // GlassModern: white slab edges between the storeys (homes); offices are glass all the way up
    bool IsGlass() const { return Wall == EFrontWall::GlassBlue || Wall == EFrontWall::GlassGreen; }
};

namespace DestructFront {

// By era (its structure's archetype and year), use and height. Seed: the record's own number (ArchetypeBuilding::seed).
FBuildingFront Of(const dc::structure::ArchetypeChoice& Choice, uint32 Seed);
inline uint32 SeedOf(const dc::map::BuildingRecord& R) { return R.bin ? R.bin : R.id + 7919u; }

// The wall's colour (linear), metal and roughness, and what M_Kit draws on it.
const FKitLook& WallLook(EFrontWall Wall);

// How many windows (or curtain-wall modules) a bay W metres wide has, for a building with Panels bays of a storey in
// all: wider modules on the biggest ones, whose facades would otherwise be tens of thousands of parts.
int32 WindowsAcross(const FBuildingFront& Front, double W, int32 Panels);

// Bays along the outer edges of a building's plan, all round (its facade's panels a storey).
int32 PerimeterBays(const dc::structure::ArchetypeBuilding& Design);

// How the city designs its buildings: their faces on their footprints' outlines, as the massing's are.
dc::structure::ArchetypeOptions Options();

// The windows drawn on a building's massing (M_CityFront), where its facade has them when it is live: worked out from
// the designer's grid and storeys, without a design (microseconds).
struct FPattern {
    FBuildingFront Front;
    bool bDrawn = false;             // false: plain walls (too small a building)
    double Yaw = 0, Inset = 0;       // rad, the grid's x axis on the map; m from the outline to the outer column lines
    double BayX = 6, BayY = 6;       // m
    int32 SpansY = 1;                // a brick building's spans between its bearing walls
    double Ground = 4, Typical = 3;  // storey heights, m
    int32 Floors = 1, Panels = 1;
    // Storeys up to Z metres above the building's ground: 1 at the first floor.
    double StoreysTo(double Z) const { return Z < Ground ? Z / Ground : 1.0 + (Z - Ground) / Typical; }
};
FPattern PatternOf(const dc::map::BuildingRecord& Record);
// A wall Len metres long in direction Dir (map axes): m to its first column line, a bay's width, the bays, and the
// windows in one.
struct FWallPattern {
    double Start = 0, Pitch = 1;
    int32 Bays = 0, Windows = 1;
};
FWallPattern WallOf(const FPattern& P, double Len, const Eigen::Vector2d& Dir);
// M_CityFront's UV2.x: which style and wall it draws.
int32 PatternCode(const FBuildingFront& Front);

// Where windows are blocked: what stands round a building (map metres), its footprint and its roof (m above the
// building's own ground).
struct FNear {
    std::vector<Eigen::Vector2d> Ring;
    double Top = 0;
};
using FNearby = TArray<FNear>;
// The roof of what stands at a point, or -1e9 where nothing does.
double TopAt(const FNearby& Near, double X, double Y);

}  // namespace DestructFront

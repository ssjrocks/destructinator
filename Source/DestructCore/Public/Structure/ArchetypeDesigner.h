// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Designs the structure of a real building from its map record (DESIGN.md section 3.3): its footprint, height,
// storeys, year and use give an archetype of its era and type, and the archetype is laid out on the footprint and
// sized for its loads the way an engineer of that era would have:
//
// | Archetype       | When                              | System                                                  |
// |-----------------|-----------------------------------|---------------------------------------------------------|
// | BrickJoist      | before 1900 (walk-ups to ~1930)   | load-bearing brick walls, timber joist floors           |
// | RivetedSteel    | 1890-1945, taller                 | riveted steel frame, masonry cladding, heavy floors     |
// | SteelCoreOffice | 1946 on, offices                  | steel frame round a concrete core, curtain wall         |
// | Supertall       | 1990 on, 200 m or 55 storeys up   | concrete core, mega-columns, outriggers                 |
// | FlatSlab        | 1946 on, residential              | reinforced concrete flat-slab frame                     |
// | SteelPortal     | industrial, one or two storeys    | steel portal frames, light roofing                      |
//
// The column grid is fitted to the footprint: its axes follow the footprint's smallest enclosing rectangle, its spans
// divide that rectangle evenly near the archetype's usual span, and a bay is built where at least half of it lies
// inside the footprint (outside the holes). Members start from tributary-load sizes and are then checked by analysis
// (FrameSolver) under the era's load combinations, gravity (EN 1991 / ASCE 7 dead and live loads) and wind (ASCE 7
// with New York's design wind speed), and enlarged until every one passes with the era's resistance factors.
//
// It is a plausible structure of the building's kind, not the building's own: the game says so.
#pragma once

#include "Core/Api.h"

#include "Map/BuildingRecord.h"
#include "Structure/StructuralModel.h"

#include "DcEigen.h"

#include <cstdint>
#include <string>
#include <vector>

namespace dc::structure {

enum class Archetype : std::uint8_t { BrickJoist, RivetedSteel, SteelCoreOffice, Supertall, FlatSlab, SteelPortal };
DC_API const char* toString(Archetype a);

enum class BuildingUse : std::uint8_t { Residential, Office, Industrial, Other };

// What the designer makes of a record: the gaps filled (a record's 0 means unknown) and the archetype.
struct ArchetypeChoice {
    Archetype archetype = Archetype::FlatSlab;
    BuildingUse use = BuildingUse::Other;
    int floors = 0;       // storeys above ground
    double height = 0;    // m, roof above the ground
    int year = 0;
    bool guessedFloors = false, guessedHeight = false, guessedYear = false;
};
DC_API ArchetypeChoice classifyBuilding(const map::BuildingRecord& record);

struct ArchetypeOptions {
    int forceArchetype = -1;  // an Archetype to use whatever the record says (tests); -1: classify
    bool wind = true;         // design for wind as well as gravity
    // Basic wind speed, m/s: 3 s gust at 10 m, exposure C, Risk Category II (700-year return): 117 mph in the New York
    // City Building Code's table to section 1609.3. Today's wind for every building, with its era's factors.
    double windSpeed = 52.3;
    int designPasses = 10;    // analysis-and-resize rounds at most
    // Share of the design live load in the loads the game analyses (ASCE 7's extraordinary-event combination: 0.5 L).
    double liveFraction = 0.5;
    // Sets the outer columns and walls back from the footprint's outline by what stands outside their centres (half
    // the column, then the cladding), so that the building's face comes to the outline and its columns stay on its own
    // lot (ArchetypeBuilding::inset). Off: centred on the outline.
    bool insetEdge = false;
    // Only the choice, the grid, the bays and the levels (microseconds): no members, nothing designed.
    bool layoutOnly = false;
};

struct DC_API ArchetypeBuilding {
    // Building-local frame: x along the grid's main axis (the footprint's longer side), origin at the grid's corner, z = 0
    // at the ground. The model's loads are the game's: dead + liveFraction * live, no wind.
    Model model;
    ArchetypeChoice choice;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();  // the local origin in map-local metres (x east, y north, groundZ)
    double yaw = 0;                                     // rad, counter-clockwise from map x to local x
    Eigen::Vector3d toMap(const Eigen::Vector3d& local) const;
    Eigen::Vector3d toLocal(const Eigen::Vector3d& map) const;
    // The footprint in the local frame.
    std::vector<Eigen::Vector2d> outer;
    std::vector<std::vector<Eigen::Vector2d>> holes;
    double footprintArea = 0;  // m^2, the record's polygon less its holes
    // Grid lines (local m) and the bays built: bays[j * (gridX.size() - 1) + i] for the bay from gridX[i] to gridX[i + 1].
    std::vector<double> gridX, gridY;
    std::vector<std::uint8_t> bays;
    bool bay(int i, int j) const;
    double inset = 0;         // m from the footprint's enclosing rectangle in to the outer grid lines (insetEdge)
    std::uint32_t seed = 0;   // the record's own number (BIN, else its id): for what varies between buildings of a kind
    double floorArea = 0;  // m^2 of bays built, per floor
    std::vector<double> levels;  // floor levels above the ground, m: 0 the ground ... the roof
    int coreI0 = 0, coreI1 = 0, coreJ0 = 0, coreJ1 = 0;  // the core's grid bounds (none: all 0)
    std::vector<int> outriggerLevels;                    // Supertall: levels whose storey below holds outrigger trusses
    // Per member: what it is in the building, for drawing and tools.
    enum class Part : std::uint8_t { Column, Beam, Slab, CoreWall, Wall, Facade, Joist, Brace, Rafter, Purlin };
    std::vector<Part> parts;
    // The design.
    double deadLoad = 0, liveLoad = 0;  // floor loads, Pa (dead: the slab's own weight and finishes; live: design)
    double designUtilisation = 0;   // highest factored demand / (phi capacity) over the design combinations
    double serviceUtilisation = 0;  // highest demand / capacity under the game's loads
    int passes = 0;                 // analysis rounds the design took
    std::string governing;          // the member with the highest design utilisation: its part, storey and failure mode
    std::string code;               // the design code it was sized to
    std::string summary;            // one line: what was built
};

DC_API ArchetypeBuilding designArchetype(const map::BuildingRecord& record, const ArchetypeOptions& options = {});

}  // namespace dc::structure

// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Designs a New York brick walk-up of about 1900: load-bearing brick walls round a narrow lot, timber joist
// floors spanning between the two party walls, windows in the front and rear walls. Wall thicknesses follow
// the 1901 Building Code of the City of New York (section 31, walls for dwelling-houses); joists are sized by
// its safe-load rule for wood beams (section 59) under its dwelling floor load (section 130).
//
// The walls are modelled as an equivalent frame, the usual way of analysing masonry buildings: the front and
// rear walls as piers between the windows and spandrels across them; the party walls, which have no windows,
// as vertical strips tied by a band of wall at every floor. Each member stands for its share of the wall's
// brickwork and mass, so the strips and bands together make up the whole wall.
#pragma once

#include "Core/Api.h"

#include "Structure/StructuralModel.h"

#include <cstdint>
#include <vector>

namespace dc::structure {

struct WalkupSpec {
    double width = 7.62;          // m between the party walls' centre lines: a 25 ft lot
    double depth = 18.29;         // m between the front and rear walls' centre lines (60 ft)
    int floors = 5;
    double groundStorey = 3.66;   // m (12 ft: a shop or a raised first floor)
    double storeyHeight = 3.20;   // m (10 ft 6 in)
    int windows = 3;              // per storey in the front and rear walls
    double windowWidth = 0.91;    // m (3 ft)
    double windowHeight = 1.68;   // m (5 ft 6 in)
    double parapet = 0.9;         // m of wall above the roof
    // Loads besides the joists' own weight, Pa: a double board floor, plaster ceiling on lath and pugging;
    // stud-and-plaster partitions spread over the floor; tar-and-gravel roofing on boards with a ceiling.
    double floorDead = 1.0e3;
    double partitions = 0.5e3;
    double roofDead = 1.0e3;
    // The 1901 code's live loads (section 130): 60 lb/ft^2 on dwelling floors, 50 lb/ft^2 on flat roofs. The
    // analysis carries liveFraction of them (ASCE 7's extraordinary-event combination takes 0.5 L).
    double liveLoad = 2.87e3;
    double roofLive = 2.39e3;
    double liveFraction = 0.5;
    double fm = 5.4e6;            // masonry compressive strength (expected), Pa
    double joistSpacing = 0.406;  // m (16 in), the usual spacing; the actual one divides the strips evenly
    double stripLength = 1.5;     // m: party walls are modelled as strips about this long
};

struct DC_API Walkup {
    Model model;
    WalkupSpec spec;
    int strips = 0;  // per party wall
    int piers = 0;   // per front or rear wall (windows + 1)
    // Wall members: wall 0 the front (y = 0, piers left to right), 1 the right party wall (x = width, strips
    // front to rear), 2 the rear (y = depth), 3 the left party wall (x = 0). Storey 0 is the ground storey.
    std::uint32_t wall(int wall, int k, int storey) const;
    int wallCount(int wall) const { return wall % 2 == 0 ? piers : strips; }
    std::vector<std::uint32_t> walls;   // [storey][wall][k], k < max(piers, strips); kNone where unused
    std::vector<std::uint32_t> joists;  // every joist member (two per joist group, either side of midspan)
    std::vector<double> thickness;      // wall thickness per storey, m
    double joistWidth = 0, joistDepth = 0;  // m, of one joist
    int joistsPerStrip = 0;
    double joistSafeLoad = 0, joistLoad = 0;  // lb, per joist: the 1901 rule's safe load and the design load
    static constexpr std::uint32_t kNone = 0xFFFFFFFFu;
};

DC_API Walkup designWalkup(const WalkupSpec& spec);

}  // namespace dc::structure

// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Designs a concrete cross-wall apartment block of the 1960s-80s: a long slab block of flats whose load-bearing
// walls run across it, front to back, every few metres (between the flats and their rooms), with flat concrete
// slabs spanning from wall to wall and window walls along the front and back. Built in situ or of large panels,
// these are the buildings demolition crews fell sideways in one piece: the cross walls carry the part over a cut
// across to the rest, so the block turns over on what is left instead of tearing apart.
//
// The walls are an equivalent frame, as the walk-up's: the cross walls as upright strips tied by a band of wall at
// every floor (a grillage model of a plate), the front and back walls as piers between the windows and spandrels
// across them. The walls are sized after ACI 318-19; the loads are ASCE 7's for residential floors.
#pragma once

#include "Core/Api.h"

#include "Structure/StructuralModel.h"

#include <cstdint>
#include <vector>

namespace dc::structure {

struct BlockSpec {
    int bays = 6;                 // between the cross walls, along the block (one room of a flat each)
    double bay = 6.0;             // m, cross-wall spacing (centre lines)
    double depth = 12.0;          // m, front wall to back wall (centre lines)
    int floors = 12;
    double storeyHeight = 2.8;    // m, floor to floor
    double crossWall = 0.18;      // m: the cross walls (thicker where their load needs it)
    double facadeWall = 0.20;     // m: the front and back walls' concrete
    double slab = 0.18;           // m: flat slab spanning wall to wall (its strength is what counts here: ACI 318-19
                                  // Table 7.3.1.1 would want 214 mm to skip a deflection check)
    double windowWidth = 2.4;     // m: two windows a bay in the front and back walls, one each side of a pier
    double windowHeight = 1.5;    // m
    double parapet = 0.9;         // m of front and back wall above the roof
    // Loads besides the slab's own weight, Pa: screed, finishes, ceilings and light partitions; roofing and its
    // insulation. ASCE 7-22 Table 4.3-1 live loads: 40 lb/ft^2 for residential floors, 20 lb/ft^2 for a roof; the
    // analysis carries liveFraction of them (its extraordinary-event combination takes 0.5 L).
    double finishes = 1.5e3;
    double roofDead = 1.5e3;
    double liveLoad = 1.92e3;
    double roofLive = 0.96e3;
    double liveFraction = 0.5;
    double fc = 30e6;             // Pa, concrete cylinder strength
    double fyRebar = 420e6;       // Pa
    double rebar = 0.004;         // reinforcement ratio of the walls, both ways (ACI 318-19 11.6: at least 0.25 %)
    double stripLength = 3.0;     // m: the cross walls are modelled as strips about this long
    double band = 0.5;            // m: the depth of cross wall drawn as each floor's band (the slab's zone)
};

struct DC_API Block {
    Model model;
    BlockSpec spec;
    int strips = 0;  // per cross wall
    int piers = 0;   // per front or back wall (one a bay)
    // Wall members: walls 0..bays are the cross walls (x = w * bay, strips front to back), bays + 1 the front wall
    // (y = 0, piers left to right), bays + 2 the back wall (y = depth). Storey 0 is the ground storey.
    std::uint32_t wall(int wall, int k, int storey) const;
    int wallsPerStorey() const { return spec.bays + 3; }
    int wallCount(int wall) const { return wall <= spec.bays ? strips : piers; }
    std::vector<std::uint32_t> walls;   // [storey][wall][k], k < max(strips, piers); kNone where unused
    std::vector<std::uint32_t> bands;   // every band and spandrel
    std::vector<double> thickness;      // cross walls per storey, m
    std::vector<std::uint8_t> facade;   // per member: 1 for the front and back walls' piers and spandrels
    double serviceLoad = 0, designLoad = 0;  // floor loads, the slab's own weight included, Pa: analysed and factored
    double wallUse = 0;                      // the ground-storey cross walls' factored load over their design strength
    static constexpr std::uint32_t kNone = 0xFFFFFFFFu;
};

DC_API Block designBlock(const BlockSpec& spec);

}  // namespace dc::structure

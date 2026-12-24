// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Designs the structure of a regular tower: a rectangular grid of columns and floor beams forming rigid
// (moment) frames, steel (box columns, I-beams) or reinforced concrete, sized from the gravity loads the way
// an engineer would for strength (LRFD: 1.2 D + 1.6 L). Slabs are not modelled as members yet; their
// weight and the floor loads reach the beams as line loads by tributary width.
//
// This is the first, simplest archetype of DESIGN.md section 3.3. It has no wind design, so its
// lateral stiffness comes only from the moment frames.
#pragma once

#include "Core/Api.h"

#include "Structure/StructuralModel.h"

#include <cstdint>
#include <vector>

namespace dc::structure {

struct TowerSpec {
    int baysX = 4;
    int baysY = 4;
    int floors = 20;
    double span = 9.0;         // m, column spacing in both directions
    double storeyHeight = 4.0; // m
    double deadLoad = 4.0e3;   // Pa: composite slab, finishes, services, partitions
    double liveLoad = 2.5e3;   // Pa: design live load (office)
    // Share of the design live load present at a random moment, used for the analysis loads.
    // ASCE 7 / GSA use 0.5 L in extraordinary-event combinations; average office occupancy is lower.
    double liveFraction = 0.5;
    double fy = 345e6;         // steel yield strength
    // The steel in the building is as strong as rolled steel is on average, Ry fy (AISC 341: Ry = 1.1 for A992):
    // members are sized with fy, the frame is built with the expected strength.
    double expectedYield = 1.0;
    double columnReserve = 0.85; // columns are sized to this share of capacity, leaving room for moments
    // Concrete towers: concrete cylinder strength, rebar yield, and the slab cast with the beams.
    double fc = 40e6;
    double fyRebar = 420e6;
    double slabThickness = 0.15; // m
    // Toward a lateral system (DESIGN.md section 3.3; being tried): beams designed for this many times their gravity
    // load, as wind-governed frame girders are; and steel diagonal bracing (pinned X braces, each designed to carry
    // braceForce in compression): 0 none, 1 the core bays, 2 the core and a hat truss on the top storey, 3 every face.
    double beamFactor = 1.0;
    int bracing = 0;
    double braceForce = 2.0e6;  // N
    // A reinforced concrete core round the middle bays (two by two on an even grid of four or more bays, the middle
    // one on an odd grid of three or more): walls on its four sides in place of the columns and beams on those lines,
    // where the lifts and stairs are. Each wall is modelled as upright strips about coreStrip long, storey by storey,
    // tied at every floor by the wall across the floor (a grillage model of a plate, as the walk-up's party walls).
    // Its thickness: the gravity load at most half the wall's design strength (the rest is left for wind, which isn't
    // modelled), at least 250 mm, in 50 mm steps; coreRebar of vertical steel (ACI 318-19 11.6: at least 0.25 %).
    bool core = false;
    // The floor slab as a diaphragm: each bay's slab as an X of two pinned concrete struts in the floor's plane
    // (members of its panel), together as stiff in shear as the slab cracked, strong in compression and only as
    // strong in tension as its bars (slabMesh of its section each way, at fyRebar: welded wire on a steel tower's
    // composite deck, an estimate). It holds the columns round a lost one in place, so the beams into it stretch and
    // hang (catenary action) instead of dragging those columns in.
    bool diaphragm = true;
    double slabMesh = 0.001;
    // A steel tower's composite deck: its sheet, m^2 per m of width along its ribs (the x bays' way), and its yield
    // strength. 20 gage sheet is 0.91 mm thick (0.0358 in); taken flat (its ribs' slopes add a fifth or so) and at the
    // lowest structural grade's 275 MPa (SS Grade 40), for the laps at its supports (estimates).
    double deckSheet = 0.00091;
    double fyDeck = 275e6;
    // Steel beams: how far a beam's end turns past yield at its column before the connection breaks (rad), the
    // beams' material's rotation capacity. Under a lost column the beams also stretch, and their connections turn
    // further than a seismic test's: NIST TN 1669 pushed down the middle column of full-scale two-bay assemblies from
    // ten-storey frames, and welded unreinforced flanges with bolted webs (WUF-B, intermediate moment frames) reached
    // 0.081 rad at their peak load, reduced beam sections (RBS, special moment frames) 0.140, about twice the seismic
    // values. Here RBS, less the beam's own elastic turn to yield (about 0.01 rad for the 9 m spans).
    double connectionRotation = 0.13;
    double coreFc = 40e6;
    double coreRebar = 0.005;
    double coreMinWall = 0.25;  // m
    double coreStrip = 4.5;     // m
    double coreBand = 1.0;      // m: the depth of wall drawn as the floor's band (slab and beams' depth)
};

// A concrete tower's usual spec: a 200 mm slab (4.7 kPa) plus 1.5 kPa of finishes, services and partitions.
DC_API TowerSpec concreteTowerSpec();

struct DC_API Tower {
    Model model;
    TowerSpec spec;
    // Indexing: grid point (i, j), 0 <= i <= baysX, 0 <= j <= baysY; level 0 is the ground.
    std::uint32_t node(int i, int j, int level) const;
    // Column member at grid point (i, j) between level `storey` and storey + 1.
    // No column (kNone) at a grid point on the core's walls.
    std::uint32_t column(int i, int j, int storey) const;
    static constexpr std::uint32_t kNone = 0xFFFFFFFFu;
    std::vector<std::uint32_t> columns;  // [storey][j][i] flattened
    std::vector<std::uint32_t> beams;
    std::vector<std::uint32_t> braces;
    std::vector<std::uint32_t> slabStruts;  // spec.diaphragm: two to each panel, in the panels' order
    // The core: its grid bounds (c0 <= i <= c1 and so on, all 0 without one), its upright wall strips and the
    // bands tying them at the floors, and each storey's wall thickness.
    int coreI0 = 0, coreI1 = 0, coreJ0 = 0, coreJ1 = 0;
    std::vector<std::uint32_t> walls, bands;
    std::vector<double> wallThickness;
    bool onCore(int i, int j) const;
    // The floor load analysed (dead + liveFraction * live), Pa, and the factored design load, Pa.
    double serviceLoad = 0, designLoad = 0;
};

DC_API Tower designSteelTower(const TowerSpec& spec);
// The same grid as a reinforced-concrete moment frame (ACI 318-19): square tied columns, rectangular beams
// cast with the slab, sized for 1.2 D + 1.6 L with phi 0.65 (columns), 0.9 (bending), 0.75 (shear).
DC_API Tower designConcreteTower(const TowerSpec& spec);

}  // namespace dc::structure

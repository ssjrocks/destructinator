// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Road vehicles as node-beam lattices (docs/vehicles.md says how to make a new one, a road tanker among them).
//
// A body is a grid of nodes: stations along it (front to back), three columns across (left side, middle, right side)
// and three rows up (the floor and sills, the beltline, the roof), each station with its own heights and width. Every
// cell between two stations is fully braced (edges, face and body diagonals), and so is every station's own frame.
// A cell's beams share its axial stiffness and crush force (CellZone): squeezed along the vehicle, the cell is that
// stiff and starts to crush at that force, its beams yielding together. That is how the crumple zone, the passenger
// cell and the boot get their own strengths. The stations' own beams carry the side loads (a pole, a side impact).
// Window openings are weaker (their diagonals stand only for the pillars' bending), an engine block is rigid and heavy.
#pragma once

#include "Core/Api.h"
#include "SoftBody/Vehicle.h"

#include <array>
#include <string>
#include <vector>

namespace dc::softbody {

struct LatticeStation {
    double d = 0;  // m back from the front
    double zBottom = 0.2, zMid = 0.8, zTop = 1.4, halfWidth = 0.9;
};

struct CellZone {
    double stiffness = 5e6;  // the cell's axial stiffness, N/m
    double crush = 500e3;    // the axial force it crushes at, N
    double tension = 4.0;    // its beams yield in tension at this many times their crush force
    double minLength = 0.3;  // its beams crush down to this share of their length
    double dense = 1.0;      // then stiffen by this many times their stiffness (crushed metal packed solid)
    double breakStrain = 0.15;
    double rail = 1.0;       // the bottom row's lengthwise beams (sills, a truck's frame rails) this many times stronger
    double lateral = 1e30;   // the most a diagonal across the car (between columns) takes before it crushes, N: the
                             // side's own strength (a door, a pillar) rather than a share of the cell's
    std::uint8_t tag = 0;
};

struct LatticeAxle {
    int station = 0;
    double halfTrack = 0.79;
    WheelSpec wheel;  // radius, suspension, tyre, steering, brakes, drive share (mount and hub are filled in)
};

struct LatticePlan {
    std::string name;
    std::vector<LatticeStation> stations;
    std::vector<CellZone> cells;  // one per gap between stations
    // Each beam in a station's own frame: stiffness (N/m) and the force it yields at (N), one per station.
    std::vector<double> sideStiffness, sideStrength;
    double bodyMass = 1000;  // the lattice's own mass, shared by row weight and station spacing
    std::array<double, 3> rowWeight{1.5, 1.0, 0.6};
    struct Mass {
        int station = 0, column = 1, row = 0;
        double kg = 0;
    };
    std::vector<Mass> masses;  // concentrated masses: an engine, a gearbox, a payload
    // Blocks of nodes (station, column and row ranges, inclusive) joined rigidly: an engine and gearbox.
    struct Block {
        int s0 = 0, s1 = 0, c0 = 0, c1 = 0, r0 = 0, r1 = 0;
        double k = 3e6;
    };
    std::vector<Block> rigid;
    // Glass: cells s0..s1 whose upper side faces (sides) or roof plane (top: a windscreen) are window.
    struct Glass {
        int s0 = 0, s1 = 0;
        bool sides = true, top = false;
    };
    std::vector<Glass> glass;
    double glassShare = 0.25;  // what's left of the braced cell's stiffness and strength in a window
    std::vector<LatticeAxle> axles;
    EngineSpec engine;
    GearboxSpec gearbox;
    double dragArea = 0.66;
    int cabinStation = 0;  // the B-pillar's: the crash pulse is measured at the rockers there
    int cabinSpan = 2;  // the passenger cell: this many stations either side of cabinStation, lower two rows
    Vec3 seat = Vec3::Zero();
    double nodeRadius = 0.05;
    std::vector<std::array<int, 2>> payload;  // station ranges whose middle and top rows carry a payload group each
};

DC_API VehicleSpec buildLattice(const LatticePlan& p);

// A four-door mid-size saloon of about 1.55 t: 4.85 m long, front-wheel drive, a 2.5 litre engine and 6-speed automatic.
DC_API LatticePlan sedanPlan();
DC_API VehicleSpec sedan();
// A three-axle rigid box truck: 9.5 m, 12 t empty (payload group 0 is its load), 300 kW, driven tandem rear axles.
DC_API LatticePlan truckPlan();
DC_API VehicleSpec truck();
// The truck as a road tanker: a steel tank in four compartments (payload groups 0-3) instead of the box.
DC_API VehicleSpec tanker();
// A 12 m low-floor city bus: 12.5 t empty, rear engine, 220 kW, 6-speed automatic.
DC_API LatticePlan busPlan();
DC_API VehicleSpec bus();

}  // namespace dc::softbody

// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Liquid tanks at atmospheric pressure (storage tanks, road tankers' compartments, vehicle tanks) and how they drain
// through holes, for the game's fuel physics (docs/fuel.md). Each compartment holds its real volume and drains through
// each hole by the orifice equation Q = Cd A sqrt(2 g h + 2 dP / rho), h the liquid's head over the hole, so the flow
// falls as the level does and the volume is conserved to the last litre.
#pragma once

#include "Core/Api.h"

#include <cstdint>
#include <vector>

namespace dc::fuel {

enum class TankShape : std::uint8_t { VerticalCylinder, HorizontalCylinder, Box };

// Discharge coefficients (any fluid-mechanics text, e.g. F. M. White, "Fluid Mechanics", orifice flow): a sharp-edged
// hole, which a punched or torn hole in thin plate is, 0.61; a short pipe stub or nozzle (length 2-3 diameters), 0.81.
constexpr double kSharpOrifice = 0.61;
constexpr double kShortTube = 0.81;

struct TankHole {
    double height = 0;  // of its centre above the compartment's floor, m
    double area = 0;    // m^2
    double cd = kSharpOrifice;
    // Where it is and which way the jet leaves, in the owner's frame (the game puts world positions here).
    double px = 0, py = 0, pz = 0;
    double nx = 1, ny = 0, nz = 0;
};

struct Compartment {
    TankShape shape = TankShape::VerticalCylinder;
    // Vertical cylinder: diameter and height. Horizontal cylinder: diameter and length (along its axis). Box: length
    // (x), width (y), height (z).
    double diameter = 0, length = 0, width = 0, height = 0;
    double liquid = 0;         // m^3
    double gaugePressure = 0;  // Pa over the outside, in the ullage (vented tanks 0)
    std::vector<TankHole> holes;
};

DC_API double compartmentCapacity(const Compartment& c);
// Floor to roof, m.
DC_API double compartmentDepth(const Compartment& c);
// The liquid's level above the floor for a volume (m), and the volume up to a level (m^3).
DC_API double liquidLevel(const Compartment& c, double volume);
DC_API double volumeAtLevel(const Compartment& c, double level);
// The area of the free surface at a level, m^2.
DC_API double surfaceArea(const Compartment& c, double level);
// Speed of the jet from a hole at the vena contracta, m/s: sqrt(2 g head + 2 dP / rho).
DC_API double jetSpeed(double head, double gaugePressure, double rho);
// Volume flow out of one hole at a liquid level, m^3/s (Cd A times the jet speed; nothing once the level is below it).
DC_API double holeFlow(const Compartment& c, const TankHole& h, double level, double rho);
// Drains the compartment through its holes for dt (fourth-order Runge-Kutta in substeps no longer than a fiftieth of
// the time to empty at the present rate). Returns the volume that left; out (if given) gets each hole's share.
DC_API double drainCompartment(Compartment& c, double rho, double dt, std::vector<double>* out = nullptr);
// How far out a jet leaving at `speed`, `angleUp` radians above level, lands on ground `drop` m below the hole, m
// (a projectile; air drag on a coherent jet of this size is small over a few metres).
DC_API double jetReach(double speed, double drop, double angleUp = 0.0);

}  // namespace dc::fuel

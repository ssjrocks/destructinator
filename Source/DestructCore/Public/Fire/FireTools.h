// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The game's fire tools as physics (docs/fire.md): how far a flamethrower's burning stream carries, the heat it lays
// on what it covers, and what a thermite charge melts out of the steel it burns on.
#pragma once

#include "Core/Api.h"
#include "Fire/MemberHeating.h"
#include "Structure/StructuralModel.h"

#include <Eigen/Core>

namespace dc::fire {

// --- The flamethrower's stream: a rod of liquid fuel, alight, breaking up as it flies ---
// Drag per metre flown (0.5 rho Cd A / m of the breaking jet). At 25 m/s from the shoulder it carries 13 m held level,
// 22 m aimed 10 degrees up and 35 m at most: a backpack flamethrower's 20 m in use and 40 m at best.
constexpr double kJetDrag = 0.02;
constexpr double kJetFlight = 3.0;   // s: burnt up or broken into drops by then (its longest shot lands in 2.8 s)
constexpr double kJetLands = 0.6;    // share of the fuel that is still there to burn where it lands
// One step of a point of the stream, m and m/s, z up.
DC_API void stepJet(Eigen::Vector3d& p, Eigen::Vector3d& v, double dt);
// How far (m, in plan) the stream carries from `height` m over level ground, aimed `pitch` rad up.
DC_API double jetReach(double speed, double height, double pitch);
// A member the burning fuel covers: engulfed in an optically thick hydrocarbon flame, 1,000 C with an emissivity of
// 0.7 (104 kW/m^2 radiated), its gas driven past at a pool fire's 50 W/m^2 K (EN 1991-1-2 3.2.3).
DC_API Exposure jetExposure();

// --- Thermite: aluminium burning on iron oxide's oxygen, leaving white-hot iron ---
constexpr double kThermiteHeat = 4.0e6;  // J/kg
constexpr double kThermiteCuts = 0.25;   // share of it that melts the steel under the charge
constexpr double kThermiteWarms = 0.25;  // and that warms the length of member round it; the rest leaves as light,
                                         // sparks, smoke and iron that runs off
constexpr double kSteelMeltHeat = 1.26e6;  // J/kg: heating steel to 1,538 C (1.01 MJ/kg) and melting it (0.25)
constexpr double kThermiteLength = 0.3;  // m of member the second share goes into
// How long a charge burns (s): 40 s for 0.75 kg (an AN-M14's), and with its size, the cube root of its mass.
DC_API double thermiteBurnTime(double kg);
// The hole that kgBurnt melts in a steel section: through the plate the charge sits on, square, no wider than the plate.
struct ThermiteCut {
    double plate = 0;  // m: how thick that plate is
    double hole = 0;   // m across
    double area = 0;   // m^2 of the member's section gone: plate times hole
};
// onFlange: the charge sits on a face across the section's depth (an I-section's flange); else on its side (the web).
DC_API ThermiteCut thermiteCut(const structure::Section& s, bool onFlange, double kgBurnt);

}  // namespace dc::fire

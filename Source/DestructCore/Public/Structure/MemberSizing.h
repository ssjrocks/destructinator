// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Member sizing shared by the building designers: the lightest member of a family that carries its load. Steel after
// AISC 360 (LRFD), reinforced concrete after ACI 318-19, brick walls and timber joists after the 1901 Building Code of
// the City of New York. The loads passed in are already factored by whatever code the caller designs to.
#pragma once

#include "Core/Api.h"

#include "Structure/StructuralModel.h"

#include <utility>

namespace dc::structure {

// Concrete face to the main bars' centres in columns and beams, m.
constexpr double kConcreteCover = 0.06;

// The lightest steel I-beam of a proportioned family (depth span / 18, at least 0.30 m; flange 0.45 of the depth, flange
// thickness k h / 25, web k h / 40) whose 0.9 Mp carries Mu = wu span^2 / 10 (a beam continuous over several spans)
// and whose 0.9 Vy carries 0.6 wu span. wu: factored load, N/m. Returns (Mu, Vu).
DC_API std::pair<double, double> sizeSteelBeam(const Material& steel, double span, double wu, double& h, double& b,
                                               double& tw, double& tf);
// The smallest square steel box column (width 0.30-1.60 m in 50 mm steps, wall in 2 mm steps) whose 0.9 Rankine-Gordon
// capacity over `length`, times `reserve`, carries Pu.
DC_API void sizeSteelColumn(const Material& steel, double Pu, double length, double reserve, double& b, double& t);
// The smallest square tied RC column (width 0.30-1.50 m on a 50 mm ladder, bars 1-4 %) carrying Pu with the moment Mu
// (both axes together): ACI 318-19 22.4.2.1, axial strength capped at 0.80 of the squash load, buckling with the
// cracked stiffness, the moment within the interaction curve at Pu, phi 0.65.
DC_API void sizeConcreteColumn(const Material& c, double Pu, double Mu, double length, double reserve, double& b,
                               double& rho);
// RC beam: depth from span / 16 (at least 450 mm), width half the depth (at least 300 mm), the least bars that carry
// Mu = w span^2 / 10 at phi 0.9 and shear 0.6 w span at phi 0.75; deeper and wider until it does. wu: factored floor
// load, N/m; the beam's own weight below the slab is added.
DC_API void sizeConcreteBeam(const Material& c, double span, double wu, double slab, double& h, double& b, double& rho);

// 1901 code section 31: thickness of a dwelling-house wall `height` tall (curb to top of wall) in the storey whose
// floor is `base` above the curb, m. (Walls of walk-up heights; the code goes on for taller ones.)
DC_API double brickWallThickness1901(double height, double base);
// 1901 code section 59: the lightest yellow-pine joist (then the deepest), 3 or 4 in wide and at most five times as
// deep, whose safe load covers `pressure` (Pa) on its share `pitch` (m) over `span` (m), its own weight included.
struct Joist1901 {
    double b = 0, d = 0;        // inches
    double safe = 0, load = 0;  // lb
};
DC_API Joist1901 sizeJoist1901(double pressure, double pitch, double span, const Material& timber);

}  // namespace dc::structure

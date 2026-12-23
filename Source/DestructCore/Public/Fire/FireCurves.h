// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Nominal and parametric fire curves (EN 1991-1-2:2002, 3.2 and Annex A): the game's fire model is checked
// against them, and they heat members in tests. Temperatures are in kelvin, times in seconds, as everywhere in
// the core.
#pragma once

#include "Core/Api.h"

namespace dc::fire {

constexpr double kAmbient = 293.15;          // K, 20 C: EN 1991-1-2's initial temperature
constexpr double kSigma = 5.670374419e-8;    // W/m^2K^4, Stefan-Boltzmann
constexpr double kZeroC = 273.15;
inline double toC(double kelvin) { return kelvin - kZeroC; }
inline double fromC(double celsius) { return celsius + kZeroC; }

// The standard fire (ISO 834-1, EN 1991-1-2 3.2.1): 20 + 345 log10(8 t + 1) C, t in minutes.
DC_API double iso834(double seconds);
// External fire curve (EN 1991-1-2 3.2.2): 660 (1 - 0.687 e^(-0.32 t) - 0.313 e^(-3.8 t)) + 20 C.
DC_API double externalFireCurve(double seconds);
// Hydrocarbon curve (EN 1991-1-2 3.2.3): 1080 (1 - 0.325 e^(-0.167 t) - 0.675 e^(-2.5 t)) + 20 C.
DC_API double hydrocarbonCurve(double seconds);

// EN 1991-1-2 Annex A: the parametric temperature-time curve of a compartment from its opening factor, its
// linings' thermal inertia and its fuel load. Valid for compartments up to 500 m^2 of floor and 4 m high, without
// openings in the roof, with cellulosic fuel.
struct ParametricFire {
    double O = 0;          // opening factor Av sqrt(heq) / At, m^1/2 (clamped to 0.02-0.20)
    double b = 0;          // sqrt(rho c lambda) of the enclosure, J/m^2 s^1/2 K (clamped to 100-2200)
    double gamma = 1;      // time factor (O / b)^2 / (0.04 / 1160)^2
    double qtd = 0;        // design fuel load per total enclosure area, MJ/m^2 (clamped to 50-1000)
    double tmax = 0;       // h: time of the peak
    double tlim = 0;       // h: 25 / 20 / 15 min for slow / medium / fast growth
    bool fuelControlled = false;  // tmax = tlim
    double gammaHeat = 1;  // the time factor of the heating phase (Gamma_lim when fuel controlled)
    double thetaMax = 0;   // C: the peak
    double tStarMax = 0;   // Gamma tmax as A.12 has it, for the cooling phase
    double x = 1;          // A.12's x
};
// floorArea Af, totalArea At (walls, floor and ceiling, openings included), openingArea Av and heq its
// area-weighted height (m), b as above, qfd the design fuel load per floor area (MJ/m^2), tlimSeconds the
// growth's limiting time.
DC_API ParametricFire parametricFire(double floorArea, double totalArea, double openingArea, double heq, double b,
                                     double qfd, double tlimSeconds);
// Gas temperature (K) t seconds after the start.
DC_API double parametricTemperature(const ParametricFire& p, double seconds);

}  // namespace dc::fire

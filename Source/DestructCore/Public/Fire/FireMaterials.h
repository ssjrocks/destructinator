// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Materials at fire temperatures, as the Eurocodes give them: what the game's fire does to steel (EN 1993-1-2),
// concrete and its bars (EN 1992-1-2), timber (EN 1995-1-2) and the linings of a room. All functions take
// temperatures in C (as the codes tabulate them) unless they say K, and interpolate the codes' tables linearly.
#pragma once

#include "Core/Api.h"

namespace dc::fire {

// --- Structural steel, EN 1993-1-2 ---
// Table 3.1: effective yield strength, proportional limit and slope of the elastic range, as shares of their
// values at 20 C.
DC_API double steelYieldFactor(double celsius);         // k_y,theta
DC_API double steelProportionalFactor(double celsius);  // k_p,theta
DC_API double steelModulusFactor(double celsius);       // k_E,theta
// 3.4.1.2: specific heat, J/kg K (with its peak at the 735 C phase change).
DC_API double steelSpecificHeat(double celsius);
// 3.4.1.1: thermal elongation, Delta l / l.
DC_API double steelElongation(double celsius);
constexpr double kSteelDensity = 7850.0;     // kg/m^3 (3.2.2)
constexpr double kSteelEmissivity = 0.7;     // carbon steel surface (2.2(2))
// 4.2.4 (4.22): the critical temperature of a member whose load is mu0 of its capacity at 20 C (0.013 <= mu0).
DC_API double steelCriticalTemperature(double mu0);

// --- Concrete and reinforcement, EN 1992-1-2 ---
// Table 3.1: compressive strength as a share of its 20 C value, siliceous or calcareous aggregate, and the strain at
// that strength (eps_c1,theta). The initial modulus of 3.2.2's curve is 1.5 f_c,theta / eps_c1,theta, so the
// modulus falls by k_c eps_c1,20 / eps_c1,theta.
DC_API double concreteStrengthFactor(double celsius, bool siliceous = true);
DC_API double concretePeakStrain(double celsius);
DC_API double concreteModulusFactor(double celsius, bool siliceous = true);
// Table 3.2a: reinforcing steel strength (strain over 2 %) and modulus factors, hot rolled or cold worked.
DC_API double rebarStrengthFactor(double celsius, bool hotRolled = true);
DC_API double rebarModulusFactor(double celsius, bool hotRolled = true);
// 3.3.1: free thermal strain of concrete, siliceous or calcareous aggregate.
DC_API double concreteElongation(double celsius, bool siliceous = true);
// 3.3.2-3.3.3: specific heat (J/kg K, with the moisture peak at 100-115 C for moisture u, share by weight: 0, 0.015
// or 0.03 by the code, interpolated between), density (kg/m^3 from its 20 C value) and conductivity (W/m K; the
// lower limit, as Annex A's temperature profiles use, or the upper).
DC_API double concreteSpecificHeat(double celsius, double moisture = 0.015);
DC_API double concreteDensity(double celsius, double density20 = 2300.0);
DC_API double concreteConductivity(double celsius, bool lowerLimit = true);
constexpr double kConcreteEmissivity = 0.7;  // EN 1992-1-2 2.2(2)

// --- Timber, EN 1995-1-2 ---
// Annex B, Tables B.1-B.3: conductivity (char cracking included above 350 C, as the code calibrates it to the
// charring rate), specific heat (with the latent heat of the moisture near 100 C), and density as a share of the dry
// density (moisture share w at 20 C, 0.12 by the code).
DC_API double timberConductivity(double celsius);
DC_API double timberSpecificHeat(double celsius);
DC_API double timberDensityRatio(double celsius, double moisture = 0.12);
constexpr double kCharTemperature = 300.0;   // C: the char line is the 300 C isotherm (EN 1995-1-2 3.4.1)
constexpr double kTimberEmissivity = 0.8;    // Annex B
// Table 3.1: one-dimensional and notional design charring rates, m/s: softwood (solid or glued laminated) and
// hardwood of characteristic density 450 kg/m^3 or more.
DC_API double charringRate1D(bool softwood = true);
DC_API double charringRateNotional(bool softwood = true, bool glulam = false);
constexpr double kZeroStrengthLayer = 0.007;  // m: d0 of the reduced cross-section method (4.2.2)

// --- Linings and other materials (typical values, not from a code) ---
// Clay brick: 1900 kg/m^3, 0.8 W/m K, 900 J/kg K (CIBSE Guide A typical solid brick). Gypsum plasterboard:
// 750 kg/m^3, 0.25 W/m K, 1000 J/kg K, with its water of crystallisation driven off at 100-200 C as an apparent
// specific heat peak (about 500 kJ/kg spread over that range).
DC_API double brickConductivity(double celsius);
DC_API double brickSpecificHeat(double celsius);
DC_API double gypsumConductivity(double celsius);
DC_API double gypsumSpecificHeat(double celsius);

}  // namespace dc::fire

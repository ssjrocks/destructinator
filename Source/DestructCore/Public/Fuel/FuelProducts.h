// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Fuels and their properties, for the game's tank, spill, pool-fire, BLEVE and vapour-cloud physics (docs/fuel.md).
// SI units throughout: kg, m, s, K, Pa, J. Sources are cited where each value is set (FuelProducts.cpp).
#pragma once

#include "Core/Api.h"

#include <cstdint>

namespace dc::fuel {

constexpr double kG = 9.81;                 // m/s^2
constexpr double kSigma = 5.670374419e-8;   // Stefan-Boltzmann, W/(m^2 K^4)
constexpr double kR = 8.314462618;          // J/(mol K)
constexpr double kAtm = 101325.0;           // Pa
constexpr double kT0 = 273.15;              // K at 0 C
constexpr double kAmbient = 293.15;         // K, the game's default air temperature (20 C)
constexpr double kAirMolar = 0.028965;      // kg/mol
constexpr double kAirDensity = 1.204;       // kg/m^3 at 20 C, 1 atm
constexpr double kTntEnergy = 4.68e6;       // J/kg, TNT's blast energy as the CCPS (2010) guidelines take it

enum class ProductId : std::uint8_t { Gasoline, Diesel, JetA, Kerosene, CrudeOil, Heptane, Propane, Butane, Count };

struct Product {
    const char* name = "";
    ProductId id = ProductId::Gasoline;
    bool liquefiedGas = false;    // stored as a liquid under its own vapour pressure (LPG)
    double density = 0;           // liquid, kg/m^3 at 15 C (liquefied gases: liquidDensity(), Rackett)
    double heatOfCombustion = 0;  // net (lower) heat of combustion, J/kg
    double burnRateInf = 0;       // mass burning rate of a large pool, kg/(m^2 s) (Babrauskas)
    double kBeta = 0;             // Babrauskas' extinction-absorption coefficient times beam-length corrector, 1/m
    double boilingPoint = 0;      // K at 1 atm (a mixture's initial boiling point)
    double flashPoint = 0;        // K, closed cup
    double lfl = 0, ufl = 0;      // flammability limits in air, volume fraction
    double carbon = 0, hydrogen = 0;  // the vapour as C_n H_m (stoichiometry)
    double vapourMolar = 0;       // kg/mol of the vapour
    double sootYield = 0;         // kg of soot per kg burnt (for the smoke the effects draw)
    double viscosity = 0;         // kinematic, m^2/s at 20 C
    double laminarSpeed = 0;      // stoichiometric laminar burning velocity in air, m/s
    // Liquid fuels' vapour pressure, Clausius-Clapeyron through two published points: ln(P / Pa) = vpA - vpB / T.
    double vpA = 0, vpB = 0;
    double evaporable = 1;        // share of the liquid that can evaporate at ambient (gasoline's light ends)
    // Liquefied gases: critical point and acentric factor (Lee-Kesler vapour pressure, Abbott's virial vapour),
    // Rackett's Z_RA, the liquid's heat capacity, latent heat at the normal boiling point, vapour cp/cv.
    double Tc = 0, Pc = 0, omega = 0, Zra = 0, cpLiquid = 0, latentBoil = 0, gamma = 0;
};

DC_API const Product& product(ProductId id);
DC_API const char* productName(ProductId id);

// Vapour pressure, Pa, at T (K). Liquefied gases: Lee-Kesler; liquid fuels: their two-point fit.
DC_API double vapourPressure(const Product& p, double T);
// The temperature at which the vapour pressure is P (K).
DC_API double boilingTemperature(const Product& p, double P);
// Liquid density, kg/m^3 (liquefied gases: Rackett's equation; liquid fuels: their 15 C value).
DC_API double liquidDensity(const Product& p, double T);
// Latent heat of vaporisation, J/kg (Watson's correlation from the value at the boiling point).
DC_API double latentHeat(const Product& p, double T);
// Vapour density at T and P, kg/m^3: the virial equation with Abbott's (Pitzer) second coefficient for liquefied gases,
// an ideal gas otherwise.
DC_API double vapourDensity(const Product& p, double T, double P);
// The vapour's volume fraction in a stoichiometric mixture with air.
// Surface tension of a liquefied gas (N/m) by the Brock & Bird corresponding-states method (Poling, Prausnitz &
// O'Connell, "The Properties of Gases and Liquids", 5th ed., eq. 12-3.4); 0 for products without critical constants.
DC_API double surfaceTension(const Product& p, double T);
DC_API double stoichiometricFraction(const Product& p);

}  // namespace dc::fuel

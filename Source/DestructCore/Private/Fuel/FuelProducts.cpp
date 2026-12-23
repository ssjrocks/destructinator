// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Fuel data for the game's fuel and fire physics. Sources:
//  - Burning rates m''_inf and k-beta: V. Babrauskas, "Estimating large pool fire burning rates", Fire Technology 19
//    (1983), as tabulated in the SFPE Handbook of Fire Protection Engineering (chapter "Heat release rates"); diesel,
//    which that table leaves out, from NUREG-1805 (2004) Table 3-2.
//  - Heats of combustion: the same tables (net values); propane's from its NIST lower heat of combustion.
//  - Soot yields: A. Tewarson, SFPE Handbook (chapter "Generation of heat and gaseous, liquid and solid products in
//    fires"); diesel's and crude oil's are estimates for heavier, sootier oils.
//  - Flammability limits and flash points: NFPA 30 / NFPA 325 data; specifications EN 228 (gasoline), EN 590 (diesel),
//    ASTM D1655 (Jet A).
//  - Vapour pressures of the liquid fuels: US EPA AP-42 section 7.1, Table 7.1-2 (gasoline RVP 10, distillate fuel
//    oil No. 2, jet kerosene, crude oil RVP 5), fitted through their 40 F and 100 F (or 60 F and 100 F) values; heptane
//    through its 20 C value (NIST WebBook Antoine equation) and its boiling point.
//  - Liquefied gases: critical constants and acentric factors (Poling, Prausnitz & O'Connell, "The Properties of Gases
//    and Liquids", 5th ed., Appendix A), Rackett Z_RA (Spencer & Danner 1972), latent heats at the boiling point.
#include "Fuel/FuelProducts.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace dc::fuel {

namespace {

Product make(ProductId id, const char* name) {
    Product p;
    p.id = id;
    p.name = name;
    return p;
}

std::array<Product, static_cast<std::size_t>(ProductId::Count)> buildTable() {
    std::array<Product, static_cast<std::size_t>(ProductId::Count)> t{};
    {
        Product p = make(ProductId::Gasoline, "gasoline");
        p.density = 740;  // EN 228: 720-775 kg/m^3 at 15 C
        p.heatOfCombustion = 43.7e6;
        p.burnRateInf = 0.055;
        p.kBeta = 2.1;
        p.boilingPoint = 308.0;  // initial boiling point, about 35 C
        p.flashPoint = 230.0;    // about -43 C
        p.lfl = 0.014;
        p.ufl = 0.076;
        p.carbon = 4.8;  // its vapour (the light ends): AP-42 gives 66 g/mol for RVP 10 gasoline vapour
        p.hydrogen = 10.0;
        p.sootYield = 0.038;
        p.viscosity = 0.6e-6;
        p.laminarSpeed = 0.40;
        p.vpA = 20.58;  // AP-42 Table 7.1-2, RVP 10: 3.4 psia at 40 F, 10.5 psia at 100 F
        p.vpB = 2920.0;
        p.evaporable = 0.6;  // an estimate of the light ends: weathered gasoline stops evaporating at ambient
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::Diesel, "diesel");
        p.density = 840;  // EN 590: 820-845 kg/m^3
        p.heatOfCombustion = 44.4e6;
        p.burnRateInf = 0.045;  // NUREG-1805 Table 3-2
        p.kBeta = 2.1;
        p.boilingPoint = 453.0;
        p.flashPoint = 328.0;  // EN 590: above 55 C
        p.lfl = 0.006;
        p.ufl = 0.075;
        p.carbon = 12;
        p.hydrogen = 23;
        p.sootYield = 0.059;
        p.viscosity = 4.0e-6;
        p.laminarSpeed = 0.38;
        p.vpA = 20.87;  // AP-42, distillate fuel oil No. 2: 0.0065 psia at 60 F, 0.022 psia at 100 F
        p.vpB = 4928.0;
        p.evaporable = 0.05;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::JetA, "Jet A");
        p.density = 800;  // ASTM D1655: 775-840 kg/m^3
        p.heatOfCombustion = 43.2e6;
        p.burnRateInf = 0.054;  // Babrauskas' JP-5, the kerosene-type jet fuel nearest Jet A in his table
        p.kBeta = 1.6;
        p.boilingPoint = 433.0;
        p.flashPoint = 311.0;  // D1655: at least 38 C
        p.lfl = 0.007;
        p.ufl = 0.05;
        p.carbon = 12;
        p.hydrogen = 23;
        p.sootYield = 0.042;
        p.viscosity = 1.6e-6;
        p.laminarSpeed = 0.38;
        p.vpA = 21.25;  // AP-42, jet kerosene
        p.vpB = 4960.0;
        p.evaporable = 0.1;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::Kerosene, "kerosene");
        p.density = 820;
        p.heatOfCombustion = 43.2e6;
        p.burnRateInf = 0.039;
        p.kBeta = 3.5;
        p.boilingPoint = 423.0;
        p.flashPoint = 311.0;
        p.lfl = 0.007;
        p.ufl = 0.05;
        p.carbon = 12;
        p.hydrogen = 23;
        p.sootYield = 0.042;
        p.viscosity = 2.0e-6;
        p.laminarSpeed = 0.38;
        p.vpA = 21.25;
        p.vpB = 4960.0;
        p.evaporable = 0.1;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::CrudeOil, "crude oil");
        p.density = 855;
        p.heatOfCombustion = 42.6e6;
        p.burnRateInf = 0.0335;  // Babrauskas gives 0.022-0.045 for crudes: the middle
        p.kBeta = 2.8;
        p.boilingPoint = 310.0;  // its light ends
        p.flashPoint = 253.0;    // a light crude; crudes range widely
        p.lfl = 0.01;
        p.ufl = 0.07;
        p.carbon = 4.5;
        p.hydrogen = 11;
        p.sootYield = 0.08;
        p.viscosity = 10e-6;
        p.laminarSpeed = 0.40;
        p.vpA = 19.05;  // AP-42, crude oil RVP 5
        p.vpB = 2709.0;
        p.evaporable = 0.3;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::Heptane, "heptane");
        p.density = 684;
        p.heatOfCombustion = 44.6e6;
        p.burnRateInf = 0.101;
        p.kBeta = 1.1;
        p.boilingPoint = 371.58;
        p.flashPoint = 269.0;
        p.lfl = 0.0105;
        p.ufl = 0.067;
        p.carbon = 7;
        p.hydrogen = 16;
        p.sootYield = 0.037;
        p.viscosity = 0.57e-6;
        p.laminarSpeed = 0.42;
        p.vpA = 22.985;  // 4.72 kPa at 20 C (NIST Antoine), 1 atm at 371.58 K
        p.vpB = 4258.0;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::Propane, "propane");
        p.liquefiedGas = true;
        p.heatOfCombustion = 46.35e6;
        p.burnRateInf = 0.099;  // Babrauskas' LPG
        p.kBeta = 1.4;
        p.boilingPoint = 231.1;
        p.flashPoint = 169.0;
        p.lfl = 0.021;
        p.ufl = 0.095;
        p.carbon = 3;
        p.hydrogen = 8;
        p.sootYield = 0.024;
        p.viscosity = 0.2e-6;
        p.laminarSpeed = 0.46;
        p.Tc = 369.83;
        p.Pc = 4.248e6;
        p.omega = 0.152;
        p.Zra = 0.2766;
        p.cpLiquid = 2600;  // about right from 0 to 50 C (2.5-2.9 kJ/kg K)
        p.latentBoil = 426e3;
        p.gamma = 1.13;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    {
        Product p = make(ProductId::Butane, "butane");
        p.liquefiedGas = true;
        p.heatOfCombustion = 45.7e6;
        p.burnRateInf = 0.078;
        p.kBeta = 2.7;
        p.boilingPoint = 272.65;
        p.flashPoint = 213.0;
        p.lfl = 0.018;
        p.ufl = 0.084;
        p.carbon = 4;
        p.hydrogen = 10;
        p.sootYield = 0.029;
        p.viscosity = 0.3e-6;
        p.laminarSpeed = 0.41;
        p.Tc = 425.12;
        p.Pc = 3.796e6;
        p.omega = 0.200;
        p.Zra = 0.2730;
        p.cpLiquid = 2400;
        p.latentBoil = 385e3;
        p.gamma = 1.10;
        t[static_cast<std::size_t>(p.id)] = p;
    }
    for (Product& p : t) {
        p.vapourMolar = (12.011 * p.carbon + 1.008 * p.hydrogen) * 1e-3;
        if (p.liquefiedGas) p.density = liquidDensity(p, 288.15);
    }
    return t;
}

// Lee-Kesler: ln(P / Pc) = f0(Tr) + omega f1(Tr).
double leeKesler(const Product& p, double T) {
    const double tr = std::clamp(T / p.Tc, 0.3, 1.0);
    const double lt = std::log(tr), t6 = std::pow(tr, 6);
    const double f0 = 5.92714 - 6.09648 / tr - 1.28862 * lt + 0.169347 * t6;
    const double f1 = 15.2518 - 15.6875 / tr - 13.4721 * lt + 0.43577 * t6;
    return p.Pc * std::exp(f0 + p.omega * f1);
}

}  // namespace

const Product& product(ProductId id) {
    static const auto table = buildTable();
    return table[std::min<std::size_t>(static_cast<std::size_t>(id), table.size() - 1)];
}

const char* productName(ProductId id) { return product(id).name; }

double vapourPressure(const Product& p, double T) {
    if (p.liquefiedGas) return leeKesler(p, T);
    return std::exp(p.vpA - p.vpB / std::max(T, 150.0));
}

double boilingTemperature(const Product& p, double P) {
    if (!p.liquefiedGas) return p.vpB / std::max(p.vpA - std::log(std::max(P, 1.0)), 1e-3);
    double lo = 0.35 * p.Tc, hi = p.Tc;
    for (int k = 0; k < 60; ++k) {
        const double mid = 0.5 * (lo + hi);
        (leeKesler(p, mid) < P ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

double liquidDensity(const Product& p, double T) {
    if (!p.liquefiedGas) return p.density;
    // Rackett (Spencer & Danner's form): v = (R Tc / Pc) Z_RA^(1 + (1 - Tr)^(2/7)).
    const double tr = std::min(T / p.Tc, 0.999);
    const double v = kR * p.Tc / p.Pc * std::pow(p.Zra, 1.0 + std::pow(1.0 - tr, 2.0 / 7.0));
    return p.vapourMolar / v;
}

double latentHeat(const Product& p, double T) {
    if (!p.liquefiedGas) return 3.5e5;  // light hydrocarbons are about 300-350 kJ/kg; only the liquefied gases need it
    // Watson: L(T) = L_b ((Tc - T) / (Tc - Tb))^0.38.
    if (T >= p.Tc) return 0.0;
    return p.latentBoil * std::pow((p.Tc - T) / (p.Tc - p.boilingPoint), 0.38);
}

double vapourDensity(const Product& p, double T, double P) {
    double Z = 1.0;
    if (p.liquefiedGas) {
        // Abbott's second virial coefficient: B Pc / (R Tc) = B0 + omega B1.
        const double tr = T / p.Tc, pr = P / p.Pc;
        const double b0 = 0.083 - 0.422 / std::pow(tr, 1.6), b1 = 0.139 - 0.172 / std::pow(tr, 4.2);
        Z = std::max(0.3, 1.0 + (b0 + p.omega * b1) * pr / tr);
    }
    return P * p.vapourMolar / (Z * kR * T);
}

double surfaceTension(const Product& p, double T) {
    if (p.Tc <= 0 || p.Pc <= 0 || T >= p.Tc) return 0.0;
    const double pc = p.Pc / 1e5, tbr = p.boilingPoint / p.Tc;  // bar
    const double q = 0.1196 * (1.0 + tbr * std::log(pc / 1.01325) / (1.0 - tbr)) - 0.279;
    return 1e-3 * std::pow(pc, 2.0 / 3.0) * std::cbrt(p.Tc) * q * std::pow(1.0 - T / p.Tc, 11.0 / 9.0);
}

double stoichiometricFraction(const Product& p) {
    // C_n H_m + (n + m/4) O2; air is 20.95 % oxygen.
    const double o2 = p.carbon + 0.25 * p.hydrogen;
    return 1.0 / (1.0 + o2 / 0.2095);
}

}  // namespace dc::fuel

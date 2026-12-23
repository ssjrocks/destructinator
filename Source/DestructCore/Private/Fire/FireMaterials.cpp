// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fire/FireMaterials.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace dc::fire {
namespace {

struct Pt {
    double x, y;
};
// Linear interpolation in a table sorted by x (a repeated x is a step), held at its ends.
template <std::size_t N>
double lerp(const Pt (&t)[N], double x) {
    if (x <= t[0].x) return t[0].y;
    for (std::size_t i = 1; i < N; ++i)
        if (x <= t[i].x) {
            const double dx = t[i].x - t[i - 1].x;
            return dx <= 0 ? t[i].y : t[i - 1].y + (t[i].y - t[i - 1].y) * (x - t[i - 1].x) / dx;
        }
    return t[N - 1].y;
}

// EN 1993-1-2 Table 3.1.
constexpr Pt kSteelKy[] = {{20, 1.0},  {400, 1.0},  {500, 0.78}, {600, 0.47}, {700, 0.23},
                           {800, 0.11}, {900, 0.06}, {1000, 0.04}, {1100, 0.02}, {1200, 0.0}};
constexpr Pt kSteelKp[] = {{20, 1.0},   {100, 1.0},    {200, 0.807},  {300, 0.613},   {400, 0.42},  {500, 0.36},
                           {600, 0.18}, {700, 0.075},  {800, 0.05},   {900, 0.0375},  {1000, 0.025}, {1100, 0.0125},
                           {1200, 0.0}};
constexpr Pt kSteelKE[] = {{20, 1.0},   {100, 1.0},   {200, 0.9},    {300, 0.8},     {400, 0.7},    {500, 0.6},
                           {600, 0.31}, {700, 0.13},  {800, 0.09},   {900, 0.0675},  {1000, 0.045}, {1100, 0.0225},
                           {1200, 0.0}};

// EN 1992-1-2 Table 3.1 (strength, siliceous and calcareous; strain at peak stress) and Table 3.2a (bars).
constexpr Pt kConcSil[] = {{20, 1.0},   {100, 1.0},  {200, 0.95}, {300, 0.85},  {400, 0.75},  {500, 0.60}, {600, 0.45},
                           {700, 0.30}, {800, 0.15}, {900, 0.08}, {1000, 0.04}, {1100, 0.01}, {1200, 0.0}};
constexpr Pt kConcCal[] = {{20, 1.0},   {100, 1.0},  {200, 0.97}, {300, 0.91},  {400, 0.85},  {500, 0.74}, {600, 0.60},
                           {700, 0.43}, {800, 0.27}, {900, 0.15}, {1000, 0.06}, {1100, 0.02}, {1200, 0.0}};
constexpr Pt kConcEps[] = {{20, 0.0025}, {100, 0.0040}, {200, 0.0055}, {300, 0.0070},
                           {400, 0.0100}, {500, 0.0150}, {600, 0.0250}};
constexpr Pt kRebarHot[] = {{20, 1.0},   {400, 1.0},  {500, 0.78},  {600, 0.47},  {700, 0.23},
                            {800, 0.11}, {900, 0.06}, {1000, 0.04}, {1100, 0.02}, {1200, 0.0}};
constexpr Pt kRebarCold[] = {{20, 1.0},   {300, 1.0},  {400, 0.94},  {500, 0.67},  {600, 0.40},
                             {700, 0.12}, {800, 0.11}, {900, 0.08},  {1000, 0.05}, {1100, 0.03}, {1200, 0.0}};
constexpr Pt kRebarEHot[] = {{20, 1.0},   {100, 1.0},  {200, 0.90}, {300, 0.80},  {400, 0.70},  {500, 0.60}, {600, 0.31},
                             {700, 0.13}, {800, 0.09}, {900, 0.07}, {1000, 0.04}, {1100, 0.02}, {1200, 0.0}};
constexpr Pt kRebarECold[] = {{20, 1.0},   {100, 1.0},  {200, 0.87}, {300, 0.72},  {400, 0.56},  {500, 0.40}, {600, 0.24},
                              {700, 0.08}, {800, 0.06}, {900, 0.05}, {1000, 0.03}, {1100, 0.02}, {1200, 0.0}};

// EN 1995-1-2 Annex B, Tables B.1-B.3. Repeated temperatures are steps (the moisture's latent heat at 99-120 C).
constexpr Pt kTimberK[] = {{20, 0.12}, {200, 0.15}, {350, 0.07}, {500, 0.09}, {800, 0.35}, {1200, 1.50}};
constexpr Pt kTimberC[] = {{20, 1530},  {99, 1770},  {99, 13600}, {120, 13500}, {120, 2120}, {200, 2000}, {250, 1620},
                           {300, 710},  {350, 850},  {400, 1000}, {600, 1400},  {800, 1650}, {1200, 1650}};
constexpr Pt kTimberRho[] = {{120, 1.00}, {200, 1.00}, {250, 0.93}, {300, 0.76}, {350, 0.52},
                             {400, 0.38}, {600, 0.28}, {800, 0.26}, {1200, 0.0}};

constexpr Pt kGypsumC[] = {{20, 1000}, {100, 1000}, {150, 11000}, {200, 1000}, {1200, 1000}};

}  // namespace

double steelYieldFactor(double c) { return lerp(kSteelKy, c); }
double steelProportionalFactor(double c) { return lerp(kSteelKp, c); }
double steelModulusFactor(double c) { return lerp(kSteelKE, c); }

double steelSpecificHeat(double c) {
    c = std::clamp(c, 20.0, 1200.0);
    if (c < 600.0) return 425.0 + 0.773 * c - 1.69e-3 * c * c + 2.22e-6 * c * c * c;
    if (c < 735.0) return 666.0 + 13002.0 / (738.0 - c);
    if (c < 900.0) return 545.0 + 17820.0 / (c - 731.0);
    return 650.0;
}

double steelElongation(double c) {
    c = std::clamp(c, 20.0, 1200.0);
    if (c < 750.0) return 1.2e-5 * c + 0.4e-8 * c * c - 2.416e-4;
    if (c <= 860.0) return 1.1e-2;
    return 2e-5 * c - 6.2e-3;
}

double steelCriticalTemperature(double mu0) {
    mu0 = std::clamp(mu0, 0.013, 1.0);
    return 39.19 * std::log(1.0 / (0.9674 * std::pow(mu0, 3.833)) - 1.0) + 482.0;
}

double concreteStrengthFactor(double c, bool siliceous) { return siliceous ? lerp(kConcSil, c) : lerp(kConcCal, c); }
double concretePeakStrain(double c) { return lerp(kConcEps, c); }
double concreteModulusFactor(double c, bool siliceous) {
    return concreteStrengthFactor(c, siliceous) * kConcEps[0].y / concretePeakStrain(c);
}
double rebarStrengthFactor(double c, bool hotRolled) { return hotRolled ? lerp(kRebarHot, c) : lerp(kRebarCold, c); }
double rebarModulusFactor(double c, bool hotRolled) { return hotRolled ? lerp(kRebarEHot, c) : lerp(kRebarECold, c); }

double concreteElongation(double c, bool siliceous) {
    c = std::clamp(c, 20.0, 1200.0);
    if (siliceous) return c <= 700.0 ? -1.8e-4 + 9e-6 * c + 2.3e-11 * c * c * c : 14e-3;
    return c <= 805.0 ? -1.2e-4 + 6e-6 * c + 1.4e-11 * c * c * c : 12e-3;
}

double concreteSpecificHeat(double c, double u) {
    // The peak at 100-115 C: 900 (u = 0), 1470 (1.5 %), 2020 (3 %) J/kg K, falling linearly to the dry value at
    // 200 C (EN 1992-1-2 3.3.2(2)).
    const double peak = u <= 0.015 ? 900.0 + (1470.0 - 900.0) * std::max(0.0, u) / 0.015
                                   : 1470.0 + (2020.0 - 1470.0) * std::min(u - 0.015, 0.015) / 0.015;
    if (c <= 100.0) return 900.0;
    if (c <= 115.0) return peak;
    if (c <= 200.0) return peak + (1000.0 - peak) * (c - 115.0) / 85.0;
    if (c <= 400.0) return 1000.0 + (c - 200.0) / 2.0;
    return 1100.0;
}

double concreteDensity(double c, double rho20) {
    if (c <= 115.0) return rho20;
    if (c <= 200.0) return rho20 * (1.0 - 0.02 * (c - 115.0) / 85.0);
    if (c <= 400.0) return rho20 * (0.98 - 0.03 * (c - 200.0) / 200.0);
    return rho20 * (0.95 - 0.07 * (std::min(c, 1200.0) - 400.0) / 800.0);
}

double concreteConductivity(double c, bool lowerLimit) {
    const double t = std::clamp(c, 20.0, 1200.0) / 100.0;
    return lowerLimit ? 1.36 - 0.136 * t + 0.0057 * t * t : 2.0 - 0.2451 * t + 0.0107 * t * t;
}

double timberConductivity(double c) { return lerp(kTimberK, c); }
double timberSpecificHeat(double c) { return lerp(kTimberC, c); }
double timberDensityRatio(double c, double w) {
    if (c <= 99.0) return 1.0 + w;
    if (c < 120.0) return 1.0 + w * (120.0 - c) / 21.0;  // the moisture driven off between 99 and 120 C
    return lerp(kTimberRho, c);
}

double charringRate1D(bool softwood) { return (softwood ? 0.65 : 0.50) / 60000.0; }
double charringRateNotional(bool softwood, bool glulam) {
    return (softwood ? (glulam ? 0.70 : 0.80) : 0.55) / 60000.0;
}

double brickConductivity(double) { return 0.8; }
double brickSpecificHeat(double) { return 900.0; }
double gypsumConductivity(double) { return 0.25; }
double gypsumSpecificHeat(double c) { return lerp(kGypsumC, c); }

}  // namespace dc::fire

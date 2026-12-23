// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fire/FireCurves.h"

#include <algorithm>
#include <cmath>

namespace dc::fire {

double iso834(double seconds) {
    const double t = std::max(0.0, seconds) / 60.0;
    return fromC(20.0 + 345.0 * std::log10(8.0 * t + 1.0));
}

double externalFireCurve(double seconds) {
    const double t = std::max(0.0, seconds) / 60.0;
    return fromC(660.0 * (1.0 - 0.687 * std::exp(-0.32 * t) - 0.313 * std::exp(-3.8 * t)) + 20.0);
}

double hydrocarbonCurve(double seconds) {
    const double t = std::max(0.0, seconds) / 60.0;
    return fromC(1080.0 * (1.0 - 0.325 * std::exp(-0.167 * t) - 0.675 * std::exp(-2.5 * t)) + 20.0);
}

namespace {
// EN 1991-1-2 (A.1): the heating phase against the fictitious time t* (h).
double heating(double tStar) {
    return 20.0 + 1325.0 * (1.0 - 0.324 * std::exp(-0.2 * tStar) - 0.204 * std::exp(-1.7 * tStar) -
                            0.472 * std::exp(-19.0 * tStar));
}
constexpr double kGammaRef = 0.04 / 1160.0;
}  // namespace

ParametricFire parametricFire(double floorArea, double totalArea, double openingArea, double heq, double b, double qfd,
                              double tlimSeconds) {
    ParametricFire p;
    p.b = std::clamp(b, 100.0, 2200.0);
    p.O = std::clamp(openingArea * std::sqrt(std::max(heq, 0.0)) / totalArea, 0.02, 0.20);
    p.gamma = (p.O / p.b) * (p.O / p.b) / (kGammaRef * kGammaRef);
    p.qtd = std::clamp(qfd * floorArea / totalArea, 50.0, 1000.0);
    p.tlim = tlimSeconds / 3600.0;
    const double tVent = 0.2e-3 * p.qtd / p.O;  // (A.7)
    p.tmax = std::max(tVent, p.tlim);
    p.fuelControlled = tVent < p.tlim;
    p.gammaHeat = p.gamma;
    if (p.fuelControlled) {
        // (A.8)-(A.10): the fire is fuel controlled; the heating phase runs on Gamma_lim.
        const double Olim = 0.1e-3 * p.qtd / p.tlim;
        double g = (Olim / p.b) * (Olim / p.b) / (kGammaRef * kGammaRef);
        if (p.O > 0.04 && p.qtd < 75.0 && p.b < 1160.0)
            g *= 1.0 + ((p.O - 0.04) / 0.04) * ((p.qtd - 75.0) / 75.0) * ((1160.0 - p.b) / 1160.0);
        p.gammaHeat = g;
        p.thetaMax = heating(g * p.tlim);
    } else {
        p.thetaMax = heating(p.gamma * p.tmax);
    }
    p.tStarMax = tVent * p.gamma;                                      // (A.12)
    p.x = p.fuelControlled ? p.tlim * p.gamma / p.tStarMax : 1.0;      // (A.12)
    return p;
}

double parametricTemperature(const ParametricFire& p, double seconds) {
    const double t = std::max(0.0, seconds) / 3600.0;
    if (t <= p.tmax) return fromC(heating(p.gammaHeat * t));
    // Cooling (A.11): linear in the fictitious time, at a rate set by how long the heating lasted.
    const double tStar = p.gamma * t, ref = p.tStarMax * p.x;
    double theta;
    if (p.tStarMax <= 0.5)
        theta = p.thetaMax - 625.0 * (tStar - ref);
    else if (p.tStarMax < 2.0)
        theta = p.thetaMax - 250.0 * (3.0 - p.tStarMax) * (tStar - ref);
    else
        theta = p.thetaMax - 250.0 * (tStar - ref);
    return fromC(std::max(20.0, theta));
}

}  // namespace dc::fire

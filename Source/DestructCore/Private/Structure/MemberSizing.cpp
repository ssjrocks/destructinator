// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/MemberSizing.h"

#include <algorithm>
#include <cmath>

namespace dc::structure {

namespace {
constexpr double kPhi = 0.9;  // LRFD resistance factor for flexure, shear and compression
constexpr double kPi = 3.14159265358979323846;
constexpr double kInch = 0.0254, kFoot = 0.3048, kPound = 4.448222;  // m, m, N
}  // namespace

std::pair<double, double> sizeSteelBeam(const Material& steel, double span, double wu, double& hOut, double& bOut,
                                        double& twOut, double& tfOut) {
    const double Mu = wu * span * span / 10.0;  // continuous beam over several spans
    const double Vu = 0.6 * wu * span;
    const double h = std::max(span / 18.0, 0.30);
    const double b = 0.45 * h;
    for (double k = 0.3; k < 4.0; k += 0.02) {
        const double tf = k * h / 25.0, tw = k * h / 40.0;
        const Section s = makeSteelI(steel, h, b, tw, tf);
        if (kPhi * s.Mz >= Mu && kPhi * s.Vy >= Vu) {
            hOut = h; bOut = b; twOut = tw; tfOut = tf;
            return {Mu, Vu};
        }
    }
    hOut = h; bOut = b; twOut = h / 10.0; tfOut = h / 6.0;
    return {Mu, Vu};
}

void sizeSteelColumn(const Material& steel, double Pu, double length, double reserve, double& bOut, double& tOut) {
    for (double b = 0.30; b <= 1.60 + 1e-9; b += 0.05) {
        for (double t = 0.010; t <= b / 4.0; t += 0.002) {
            const Section s = makeSteelBox(steel, b, t);
            const double Ncr = kPi * kPi * steel.E * s.Iy / (length * length);
            const double NcEff = 1.0 / (1.0 / s.Nc + 1.0 / Ncr);
            if (kPhi * NcEff * reserve >= Pu) {
                bOut = b;
                tOut = t;
                return;
            }
        }
    }
    bOut = 1.6;
    tOut = 0.4;
}

void sizeConcreteColumn(const Material& c, double Pu, double Mu, double length, double reserve, double& bOut,
                        double& rhoOut) {
    for (double b = 0.30; b <= 1.50 + 1e-9; b += 0.05) {
        for (double rho : {0.01, 0.015, 0.02, 0.03, 0.04}) {
            const Section s = makeConcreteRect(c, b, b, rho, kConcreteCover);
            const double Ncr = kPi * kPi * c.E * s.Iy / (length * length);
            const double NcEff = 1.0 / (1.0 / s.Nc + 1.0 / Ncr);
            const double Mcap = momentCapacity(s.Mz, s.Mbz, s.Nbz, s.Nc, s.Nt, -Pu);
            if (0.65 * 0.80 * NcEff * reserve >= Pu && 0.65 * Mcap >= Mu) {
                bOut = b;
                rhoOut = rho;
                return;
            }
        }
    }
    bOut = 1.5;
    rhoOut = 0.04;
}

void sizeConcreteBeam(const Material& c, double span, double wu, double slab, double& hOut, double& bOut,
                      double& rhoOut) {
    const double h0 = std::max(0.45, std::ceil(span / 16.0 / 0.05 - 1e-9) * 0.05);
    for (double h = h0; h <= 1.5 + 1e-9; h += 0.05) {
        for (double b = std::max(0.30, 0.5 * h); b <= h + 1e-9; b += 0.05) {
            const double w = wu + 1.2 * b * std::max(0.0, h - slab) * c.density * 9.81;
            const double Mu = w * span * span / 10.0, Vu = 0.6 * w * span;
            for (double rho = 0.01; rho <= 0.04 + 1e-9; rho += 0.0025) {
                const Section s = makeConcreteRect(c, b, h, rho, kConcreteCover, 0.35);
                if (0.9 * s.Mz >= Mu && 0.75 * s.Vy >= Vu) {
                    hOut = h;
                    bOut = b;
                    rhoOut = rho;
                    return;
                }
            }
        }
    }
    hOut = 1.5;
    bOut = 1.5;
    rhoOut = 0.04;
}

double brickWallThickness1901(double height, double base) {
    // Over 50 ft, 16 in in the storey next above the foundation; over 60 ft, 16 in up to 25 ft; over 75 ft, 20 in to
    // 40 ft and 16 in to 75 ft; 12 in above.
    const double h = height / kFoot, b = base / kFoot;
    double inches = 12;
    if (h > 75) inches = b < 40 ? 20 : b < 75 ? 16 : 12;
    else if (h > 60) inches = b < 25 ? 16 : 12;
    else if (h > 50) inches = b < 1 ? 16 : 12;
    return inches * kInch;
}

Joist1901 sizeJoist1901(double pressure, double pitch, double span, const Material& timber) {
    // Section 59: the safe uniformly distributed load of a wood beam, lb, is its area in square inches times its depth
    // in inches over its span in feet, times 140 for yellow pine. Tenement joists were 3 or 4 in wide (3 x 10 to
    // 3 x 14 typical), and no deeper than five times their width: deeper and thinner, they roll over between the rows
    // of bridging.
    auto safeLoad = [](double bIn, double dIn, double spanFt) { return 140.0 * bIn * dIn * dIn / spanFt; };
    Joist1901 best;
    double bestArea = 1e9;
    const double spanFt = span / kFoot;
    for (const double b : {3.0, 4.0})
        for (const double d : {6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 14.0, 16.0}) {
            if (d > 5 * b) continue;
            const double own = timber.density * 9.81 * b * d * kInch * kInch;  // N/m
            const double load = (pressure * pitch + own) * span / kPound;
            const double safe = safeLoad(b, d, spanFt);
            if (safe < load) continue;
            const double area = b * d;
            if (area < bestArea - 1e-9 || (area < bestArea + 1e-9 && d > best.d)) {
                bestArea = area;
                best = {b, d, safe, load};
            }
        }
    if (best.d == 0) best = {4.0, 16.0, safeLoad(4, 16, spanFt), 0};  // nothing passes: the largest
    return best;
}

}  // namespace dc::structure

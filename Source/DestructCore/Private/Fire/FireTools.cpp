// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fire/FireTools.h"

#include "Fire/FireMaterials.h"

#include <algorithm>
#include <cmath>

namespace dc::fire {

void stepJet(Eigen::Vector3d& p, Eigen::Vector3d& v, double dt) {
    const Eigen::Vector3d a = Eigen::Vector3d(0, 0, -9.80665) - kJetDrag * v.norm() * v;
    const Eigen::Vector3d v1 = v + a * dt;
    p += 0.5 * (v + v1) * dt;
    v = v1;
}

double jetReach(double speed, double height, double pitch) {
    Eigen::Vector3d p(0, 0, height), v(speed * std::cos(pitch), 0, speed * std::sin(pitch));
    constexpr double dt = 0.01;
    while (p.z() > 0 && p.x() < 1e3) {
        const Eigen::Vector3d last = p;
        stepJet(p, v, dt);
        if (p.z() <= 0) return last.x() + (p.x() - last.x()) * last.z() / (last.z() - p.z());
    }
    return p.x();
}

Exposure jetExposure() { return gasExposure(1273.15, 50.0, 0.7); }

double thermiteBurnTime(double kg) { return 40.0 * std::cbrt(std::max(kg, 0.0) / 0.75); }

ThermiteCut thermiteCut(const structure::Section& s, bool onFlange, double kgBurnt) {
    ThermiteCut c;
    // The plate under it, and how wide that is.
    double wide = onFlange ? s.width : s.depth;
    c.plate = onFlange ? s.flange : s.web;
    if (s.shape == structure::SectionShape::I && !onFlange) wide = s.depth - 2 * s.flange;
    if (c.plate <= 0 || s.shape == structure::SectionShape::Rectangle) c.plate = onFlange ? s.depth : s.width;  // solid
    if (kgBurnt <= 0 || c.plate <= 0 || wide <= 0) return c;
    const double volume = kThermiteCuts * kThermiteHeat * kgBurnt / kSteelMeltHeat / kSteelDensity;
    c.hole = std::min(std::sqrt(volume / c.plate), wide);
    c.area = c.plate * c.hole;
    return c;
}

}  // namespace dc::fire

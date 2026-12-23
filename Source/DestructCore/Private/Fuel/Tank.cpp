// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fuel/Tank.h"

#include "Fuel/FuelProducts.h"

#include <algorithm>
#include <cmath>

namespace dc::fuel {

namespace {
constexpr double kPi = 3.14159265358979323846;

double segmentArea(double R, double h) {
    h = std::clamp(h, 0.0, 2.0 * R);
    const double d = R - h;
    return R * R * std::acos(std::clamp(d / R, -1.0, 1.0)) - d * std::sqrt(std::max(0.0, 2.0 * R * h - h * h));
}

double totalFlow(const Compartment& c, double volume, double rho, double* each) {
    const double level = liquidLevel(c, volume);
    double q = 0;
    for (std::size_t i = 0; i < c.holes.size(); ++i) {
        const double qi = volume > 0 ? holeFlow(c, c.holes[i], level, rho) : 0.0;
        if (each) each[i] = qi;
        q += qi;
    }
    return q;
}
}  // namespace

double compartmentCapacity(const Compartment& c) {
    switch (c.shape) {
        case TankShape::VerticalCylinder: return 0.25 * kPi * c.diameter * c.diameter * c.height;
        case TankShape::HorizontalCylinder: return 0.25 * kPi * c.diameter * c.diameter * c.length;
        case TankShape::Box: return c.length * c.width * c.height;
    }
    return 0.0;
}

double compartmentDepth(const Compartment& c) {
    return c.shape == TankShape::HorizontalCylinder ? c.diameter : c.height;
}

double volumeAtLevel(const Compartment& c, double level) {
    level = std::clamp(level, 0.0, compartmentDepth(c));
    switch (c.shape) {
        case TankShape::VerticalCylinder: return 0.25 * kPi * c.diameter * c.diameter * level;
        case TankShape::HorizontalCylinder: return c.length * segmentArea(0.5 * c.diameter, level);
        case TankShape::Box: return c.length * c.width * level;
    }
    return 0.0;
}

double liquidLevel(const Compartment& c, double volume) {
    const double cap = compartmentCapacity(c);
    if (volume <= 0 || cap <= 0) return 0.0;
    if (volume >= cap) return compartmentDepth(c);
    switch (c.shape) {
        case TankShape::VerticalCylinder: return volume / (0.25 * kPi * c.diameter * c.diameter);
        case TankShape::Box: return volume / (c.length * c.width);
        case TankShape::HorizontalCylinder: {
            double lo = 0, hi = c.diameter;
            for (int k = 0; k < 60; ++k) {
                const double mid = 0.5 * (lo + hi);
                (volumeAtLevel(c, mid) < volume ? lo : hi) = mid;
            }
            return 0.5 * (lo + hi);
        }
    }
    return 0.0;
}

double surfaceArea(const Compartment& c, double level) {
    switch (c.shape) {
        case TankShape::VerticalCylinder: return 0.25 * kPi * c.diameter * c.diameter;
        case TankShape::Box: return c.length * c.width;
        case TankShape::HorizontalCylinder: {
            const double R = 0.5 * c.diameter, h = std::clamp(level, 0.0, c.diameter);
            return c.length * 2.0 * std::sqrt(std::max(0.0, 2.0 * R * h - h * h));
        }
    }
    return 0.0;
}

double jetSpeed(double head, double gaugePressure, double rho) {
    return std::sqrt(std::max(0.0, 2.0 * kG * head + 2.0 * gaugePressure / std::max(rho, 1e-6)));
}

double holeFlow(const Compartment& c, const TankHole& h, double level, double rho) {
    if (h.area <= 0 || level <= h.height) return 0.0;
    return h.cd * h.area * jetSpeed(level - h.height, c.gaugePressure, rho);
}

double drainCompartment(Compartment& c, double rho, double dt, std::vector<double>* out) {
    const std::size_t n = c.holes.size();
    if (out) out->assign(n, 0.0);
    if (n == 0 || c.liquid <= 0 || dt <= 0) return 0.0;
    std::vector<double> k1(n), k2(n), k3(n), k4(n);
    const double v0 = c.liquid;
    double t = 0;
    int guard = 0;
    while (t < dt && c.liquid > 0 && guard++ < 4000) {
        const double rate = totalFlow(c, c.liquid, rho, nullptr);
        if (rate <= 0) break;
        // Substeps of at most 1/50 of the time to empty at this rate: RK4's error is then far under a litre.
        const double h = std::min(dt - t, std::max(1e-4, c.liquid / rate / 50.0));
        const double q1 = totalFlow(c, c.liquid, rho, k1.data());
        const double q2 = totalFlow(c, c.liquid - 0.5 * h * q1, rho, k2.data());
        const double q3 = totalFlow(c, c.liquid - 0.5 * h * q2, rho, k3.data());
        const double q4 = totalFlow(c, c.liquid - h * q3, rho, k4.data());
        double dv = h * (q1 + 2.0 * q2 + 2.0 * q3 + q4) / 6.0;
        const double scale = dv > c.liquid ? c.liquid / dv : 1.0;
        dv *= scale;
        if (out)
            for (std::size_t i = 0; i < n; ++i) (*out)[i] += scale * h * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) / 6.0;
        c.liquid -= dv;
        if (c.liquid < 1e-9) c.liquid = 0.0;
        t += h;
    }
    return v0 - c.liquid;
}

double jetReach(double speed, double drop, double angleUp) {
    const double vx = speed * std::cos(angleUp), vz = speed * std::sin(angleUp);
    const double t = (vz + std::sqrt(vz * vz + 2.0 * kG * std::max(drop, 0.0))) / kG;
    return vx * t;
}

}  // namespace dc::fuel

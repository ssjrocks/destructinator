// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Physics/Blast.h"

#include <algorithm>
#include <cmath>

namespace dc::physics {

namespace {
double scaled(double r, double kgTnt) {
    const double w = std::cbrt(std::max(kgTnt, 1e-6));
    return std::max(r, 0.05 * w) / w;
}
}  // namespace

double blastNearest(double kgTnt) { return 0.15 * std::cbrt(std::max(kgTnt, 1e-6)); }

double blastReach(double kgTnt) { return 20.0 * std::cbrt(std::max(kgTnt, 1e-6)); }

double blastOverpressure(double r, double kgTnt) {
    const double z = scaled(std::max(r, blastNearest(kgTnt)), kgTnt);
    const double a = z / 4.5, b = z / 0.048, c = z / 0.32, d = z / 1.35;
    return kAtmosphere * 808.0 * (1.0 + a * a) / std::sqrt((1.0 + b * b) * (1.0 + c * c) * (1.0 + d * d));
}

double blastImpulse(double r, double kgTnt) {
    const double z = scaled(std::max(r, blastNearest(kgTnt)), kgTnt);
    const double a = z / 0.23, b = z / 1.55;
    // bar ms per kg^(1/3): 100 Pa s.
    const double scaledImpulse = 0.067 * std::sqrt(1.0 + a * a * a * a) / (z * z * std::cbrt(1.0 + b * b * b));
    return 100.0 * scaledImpulse * std::cbrt(std::max(kgTnt, 1e-6));
}

double blastFaceImpulse(double r, double kgTnt) {
    const double p = blastOverpressure(r, kgTnt) / kAtmosphere;
    const double reflect = 2.0 * (7.0 + 4.0 * p) / (7.0 + p);  // Rankine-Hugoniot, air (gamma 1.4)
    return (reflect - 1.0) * blastImpulse(r, kgTnt);
}

double gurneySpeed(double massRatio, double gurney) {
    const double mu = std::max(massRatio, 0.0);
    const double k = 1.0 + 2.0 * mu;
    return gurney / std::sqrt((k * k * k + 1.0) / (6.0 * (1.0 + mu)) + mu);
}

double breachFragmentSpeed(double chargeKg, double distance, double areaM2, double massKg, double gurney) {
    if (chargeKg <= 0 || massKg <= 0) return 0.0;
    const double r = std::max(distance, 0.05);
    const double share = std::min(0.5, areaM2 / (2.0 * 3.14159265358979323846 * r * r));
    return gurneySpeed(massKg / (chargeKg * share), gurney);
}

double boxFacingArea(const Eigen::Vector3d& half, const Eigen::Quaterniond& rot, const Eigen::Vector3d& dir) {
    // Each pair of faces shows its area times the cosine of its normal with the direction.
    const Eigen::Matrix3d R = rot.toRotationMatrix();
    const Eigen::Vector3d d = dir.normalized();
    return 4.0 * (std::abs(d.dot(R.col(0))) * half.y() * half.z() + std::abs(d.dot(R.col(1))) * half.x() * half.z() +
                  std::abs(d.dot(R.col(2))) * half.x() * half.y());
}

}  // namespace dc::physics

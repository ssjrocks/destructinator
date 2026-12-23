// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Pool fires for the game's fuel physics. Sources in PoolFire.h; the solid-flame method follows K. S. Mudan, "Thermal
// radiation hazards from hydrocarbon pool fires", Prog. Energy Combust. Sci. 10 (1984) 59-80, and the SFPE Handbook's
// chapter on large open hydrocarbon fires (Beyler).
#include "Fuel/PoolFire.h"

#include <algorithm>
#include <cmath>

namespace dc::fuel {

namespace {
constexpr double kPi = 3.14159265358979323846;
using Eigen::Vector3d;

Vector3d flameAxis(const PoolFire& f) {
    return std::tan(f.tilt) * Vector3d(f.tiltDir.x(), f.tiltDir.y(), 0.0) + Vector3d::UnitZ();  // per metre of height
}

// Calls fn(centre, unit outward normal, area) for each element of the flame's side and top.
template <class Fn>
void forEachPatch(const PoolFire& f, int nPhi, int nZ, int nR, Fn&& fn) {
    const double R = 0.5 * f.diameter, H = f.flameHeight();
    if (R <= 0 || H <= 0) return;
    const Vector3d dz = flameAxis(f);
    const double dphi = 2.0 * kPi / nPhi, dh = H / nZ;
    for (int i = 0; i < nZ; ++i) {
        const Vector3d c = f.base + (i + 0.5) * dh * dz;
        for (int j = 0; j < nPhi; ++j) {
            const double phi = (j + 0.5) * dphi, cs = std::cos(phi), sn = std::sin(phi);
            // The oblique cylinder's surface: tangent along the circle times tangent up the axis.
            const Vector3d n = Vector3d(-R * sn, R * cs, 0.0).cross(dz);
            const double a = n.norm();
            fn(c + R * Vector3d(cs, sn, 0.0), Vector3d(n / a), a * dphi * dh);
        }
    }
    const Vector3d top = f.base + H * dz;
    const double dr = R / nR;
    for (int k = 0; k < nR; ++k) {
        const double r = (k + 0.5) * dr;
        for (int j = 0; j < nPhi; ++j) {
            const double phi = (j + 0.5) * dphi;
            fn(Vector3d(top + r * Vector3d(std::cos(phi), std::sin(phi), 0.0)), Vector3d(Vector3d::UnitZ()),
               r * dr * dphi);
        }
    }
}

void resolution(const PoolFire& f, const Vector3d& p, int detail, int& nPhi, int& nZ, int& nR) {
    if (detail <= 0) {
        const double s = std::max(f.diameter, f.flameHeight());
        const double d = (p - (f.base + 0.5 * f.flameHeight() * flameAxis(f))).norm();
        detail = d > 4.0 * s ? 1 : d > 1.5 * s ? 2 : 3;
    }
    switch (detail) {
        case 1: nPhi = 16, nZ = 8, nR = 2; break;
        case 2: nPhi = 32, nZ = 16, nR = 4; break;
        case 3: nPhi = 64, nZ = 32, nR = 8; break;
        default: nPhi = 192, nZ = 96, nR = 24; break;
    }
}

// Distance from p to the flame's surface (about), for the air path.
double pathToFlame(const PoolFire& f, const Vector3d& p) {
    const double H = f.flameHeight();
    const double z = std::clamp(p.z() - f.base.z(), 0.0, H);
    const Vector3d c = f.base + z * flameAxis(f);
    const double horiz = std::hypot(p.x() - c.x(), p.y() - c.y());
    return std::max(0.0, std::hypot(std::max(0.0, horiz - 0.5 * f.diameter), p.z() - f.base.z() - z));
}

// In the plume over the flame's tip (a cone widening a tenth of its height), where Annex C's temperature applies.
bool inPlume(const PoolFire& f, const Vector3d& p) {
    const double H = f.flameHeight(), z = p.z() - f.base.z();
    if (z <= H) return false;
    const Vector3d c = f.base + H * flameAxis(f);
    return std::hypot(p.x() - c.x(), p.y() - c.y()) <= 0.5 * f.diameter + 0.1 * (z - H);
}

double sigmaT4(double C) {
    const double T = C + kT0;
    return kSigma * T * T * T * T;
}
}  // namespace

double PoolFire::flameHeight() const { return flameLength * std::cos(tilt); }

double ambientIrradiance(double T) { return kSigma * T * T * T * T; }

double netHeatFlux(const HeatExposure& e, double surfaceC, double emissivity) {
    return e.hc * (e.gasTempC - surfaceC) + emissivity * (e.irradiance - sigmaT4(surfaceC));
}

double burningRate(const Product& p, double D) {
    return p.burnRateInf * (1.0 - std::exp(-p.kBeta * std::max(D, 0.0)));
}

double heskestadFlameLength(double hrrW, double D) {
    return std::max(0.0, 0.235 * std::pow(std::max(hrrW, 0.0) * 1e-3, 0.4) - 1.02 * D);
}

double thomasFlameLength(double burnRate, double D, double windSpeed, double vapourDensity) {
    if (D <= 0 || burnRate <= 0) return 0.0;
    const double nd = burnRate / (kAirDensity * std::sqrt(kG * D));
    const double still = 42.0 * D * std::pow(nd, 0.61);
    if (windSpeed <= 0 || vapourDensity <= 0) return still;
    const double ustar = windSpeed / std::cbrt(kG * burnRate * D / vapourDensity);
    if (ustar <= 1.0) return still;
    return std::min(still, 55.0 * D * std::pow(nd, 0.67) * std::pow(ustar, -0.21));
}

double flameTilt(double windSpeed, double burnRate, double D, double vapourDensity) {
    if (windSpeed <= 0 || burnRate <= 0 || D <= 0 || vapourDensity <= 0) return 0.0;
    const double ustar = windSpeed / std::cbrt(kG * burnRate * D / vapourDensity);
    return ustar <= 1.0 ? 0.0 : std::acos(1.0 / std::sqrt(ustar));
}

double mudanEmissivePower(double D) {
    const double e = std::exp(-0.12 * std::max(D, 0.0));
    return 1e3 * (140.0 * e + 20.0 * (1.0 - e));
}

double shokriBeylerEmissivePower(double D) { return 1e3 * 58.0 * std::pow(10.0, -0.00823 * std::max(D, 0.0)); }

double radiantFraction(double D) { return 0.35 * std::exp(-0.05 * std::max(D, 0.0)); }

double transmissivity(double path, double relHumidity, double T) {
    const double tc = T - kT0;
    const double pw = std::clamp(relHumidity, 0.0, 1.0) * 610.94 * std::exp(17.625 * tc / (tc + 243.04));  // Magnus
    const double px = pw * std::max(path, 0.0);
    if (px <= 0) return 1.0;
    return std::min(1.0, 2.02 * std::pow(px, -0.09));
}

PoolFire makePoolFire(const Product& p, const Vector3d& base, double D, const Vector3d& wind) {
    PoolFire f;
    f.base = base;
    f.diameter = D;
    f.burnRate = burningRate(p, D);
    f.hrr = f.burnRate * 0.25 * kPi * D * D * p.heatOfCombustion;
    const double rhoV = p.vapourMolar * kAtm / (kR * p.boilingPoint);  // the vapour at its boiling point
    const double u = std::hypot(wind.x(), wind.y());
    double L = heskestadFlameLength(f.hrr, D);
    if (u > 0) {
        const double still = thomasFlameLength(f.burnRate, D, 0.0, rhoV);
        if (still > 0) L *= thomasFlameLength(f.burnRate, D, u, rhoV) / still;
        f.tiltDir = Vector3d(wind.x() / u, wind.y() / u, 0.0);
    }
    f.flameLength = L;
    f.tilt = flameTilt(u, f.burnRate, D, rhoV);
    const double area = kPi * D * L + 0.25 * kPi * D * D;  // flame side and top
    f.emissivePower = std::min(mudanEmissivePower(D), area > 0 ? radiantFraction(D) * f.hrr / area : 0.0);
    return f;
}

double viewFactor(const PoolFire& f, const Vector3d& p, const Vector3d& n, int detail) {
    int nPhi, nZ, nR;
    resolution(f, p, detail, nPhi, nZ, nR);
    const Vector3d nn = n.normalized();
    double F = 0;
    forEachPatch(f, nPhi, nZ, nR, [&](const Vector3d& c, const Vector3d& m, double a) {
        const Vector3d s = c - p;
        const double d2 = s.squaredNorm();
        if (d2 < 1e-12) return;
        const double d = std::sqrt(d2);
        const double c1 = nn.dot(s) / d, c2 = -m.dot(s) / d;
        if (c1 > 0 && c2 > 0) F += c1 * c2 * a / (kPi * d2);
    });
    return std::min(F, 1.0);
}

double cylinderViewFactorVertical(double H, double R, double X) {
    const double a = H / R, b = X / R;
    if (b <= 1.0) return 1.0;
    const double A = (a * a + b * b + 1.0) / (2.0 * b);
    const double t1 = std::atan(a / std::sqrt(b * b - 1.0)) / (kPi * b);
    const double t2 = a / (kPi * b) * std::atan(std::sqrt((b - 1.0) / (b + 1.0)));
    const double t3 = a * A / (kPi * b * std::sqrt(A * A - 1.0)) *
                      std::atan(std::sqrt((A + 1.0) * (b - 1.0) / ((A - 1.0) * (b + 1.0))));
    return t1 - t2 + t3;
}

double cylinderViewFactorHorizontal(double H, double R, double X) {
    const double a = H / R, b = X / R;
    if (b <= 1.0) return 1.0;
    const double A = (a * a + b * b + 1.0) / (2.0 * b), B = (1.0 + b * b) / (2.0 * b);
    const double t1 = (B - 1.0 / b) / (kPi * std::sqrt(B * B - 1.0)) *
                      std::atan(std::sqrt((B + 1.0) * (b - 1.0) / ((B - 1.0) * (b + 1.0))));
    const double t2 = (A - 1.0 / b) / (kPi * std::sqrt(A * A - 1.0)) *
                      std::atan(std::sqrt((A + 1.0) * (b - 1.0) / ((A - 1.0) * (b + 1.0))));
    return t1 - t2;
}

double flameIrradiance(const PoolFire& f, const Vector3d& p, const Vector3d& n, double relHumidity) {
    return f.emissivePower * viewFactor(f, p, n) * transmissivity(pathToFlame(f, p), relHumidity);
}

bool insideFlame(const PoolFire& f, const Vector3d& p) {
    const double z = p.z() - f.base.z(), H = f.flameHeight();
    if (z < 0 || z > H) return false;
    const Vector3d c = f.base + z * flameAxis(f);
    return std::hypot(p.x() - c.x(), p.y() - c.y()) <= 0.5 * f.diameter;
}

double plumeTemperatureC(double hrrW, double D, double z) {
    const double z0 = -1.02 * D + 0.00524 * std::pow(std::max(hrrW, 0.0), 0.4);
    const double dz = std::max(z - z0, 0.05);
    return std::min(900.0, 20.0 + 0.25 * std::pow(0.8 * std::max(hrrW, 0.0), 2.0 / 3.0) * std::pow(dz, -5.0 / 3.0));
}

namespace {
// Shared by the section and surface exposures: `facing(s)` is the target's cosine-weighted share for a unit direction s.
template <class Facing>
HeatExposure exposureAt(const PoolFire* fires, int count, const Vector3d& p, double ambientK, double rh,
                        Facing&& facing) {
    HeatExposure e;
    const double ambientC = ambientK - kT0;
    e.gasTempC = ambientC;
    double irr = 0, fsum = 0;
    bool engulfed = false;
    for (int k = 0; k < count; ++k) {
        const PoolFire& f = fires[k];
        if (f.diameter <= 0 || f.flameLength <= 0) continue;
        const double z = p.z() - f.base.z();
        if (insideFlame(f, p)) {
            e.gasTempC = std::max(e.gasTempC, plumeTemperatureC(f.hrr, f.diameter, z));
            e.hc = std::max(e.hc, 50.0);  // in the flame of a hydrocarbon fire: EN 1991-1-2 3.2.3
            engulfed = true;
            continue;
        }
        if (inPlume(f, p)) {
            e.gasTempC = std::max(e.gasTempC, plumeTemperatureC(f.hrr, f.diameter, z));
            e.hc = std::max(e.hc, 25.0);
        }
        int nPhi, nZ, nR;
        resolution(f, p, 0, nPhi, nZ, nR);
        double F = 0;
        forEachPatch(f, nPhi, nZ, nR, [&](const Vector3d& c, const Vector3d& m, double a) {
            const Vector3d s = c - p;
            const double d2 = s.squaredNorm();
            if (d2 < 1e-12) return;
            const double d = std::sqrt(d2);
            const double c2 = -m.dot(s) / d;
            if (c2 <= 0) return;
            const double share = facing(Vector3d(s / d));
            if (share > 0) F += share * c2 * a / (kPi * d2);
        });
        F = std::min(F, 1.0);
        irr += f.emissivePower * F * transmissivity(pathToFlame(f, p), rh);
        fsum += F;
    }
    e.irradiance = irr + ambientIrradiance(ambientK) * std::max(0.0, 1.0 - fsum);
    // Engulfed: the flame round it at the gas temperature, emissivity 1 (EN 1991-1-2 3.1(6)).
    if (engulfed) e.irradiance = std::max(e.irradiance, sigmaT4(e.gasTempC));
    return e;
}
}  // namespace

HeatExposure sectionExposure(const PoolFire* fires, int count, const Vector3d& p, const Vector3d& axis,
                             const Vector3d& localY, double depth, double width, double ambientK, double relHumidity) {
    const Vector3d ax = axis.normalized();
    Vector3d ly = localY - ax * ax.dot(localY);
    ly = ly.squaredNorm() > 1e-12 ? Vector3d(ly.normalized()) : Vector3d(ax.unitOrthogonal());
    const Vector3d lz = ax.cross(ly);
    const double perimeter = 2.0 * (std::max(depth, 1e-3) + std::max(width, 1e-3));
    return exposureAt(fires, count, p, ambientK, relHumidity, [&](const Vector3d& s) {
        // Faces normal to local y are `width` wide, those normal to local z `depth`.
        return (width * std::abs(s.dot(ly)) + depth * std::abs(s.dot(lz))) / perimeter;
    });
}

HeatExposure memberExposure(const PoolFire* fires, int count, const Vector3d& a, const Vector3d& b,
                            const Vector3d& localY, double depth, double width, int samples, double ambientK,
                            double relHumidity) {
    const Vector3d ab = b - a;
    const double L = ab.norm();
    if (samples <= 0) samples = std::clamp(static_cast<int>(std::ceil(L / 1.5)) + 1, 2, 9);
    HeatExposure worst;
    double worstFlux = -1e30;
    for (int k = 0; k < samples; ++k) {
        const Vector3d p = a + ab * (samples == 1 ? 0.5 : double(k) / (samples - 1));
        const HeatExposure e = sectionExposure(fires, count, p, L > 0 ? ab : Vector3d::UnitZ(), localY, depth, width,
                                               ambientK, relHumidity);
        const double q = netHeatFlux(e, ambientK - kT0);
        if (q > worstFlux) worstFlux = q, worst = e;
    }
    return worst;
}

HeatExposure surfaceExposure(const PoolFire* fires, int count, const Vector3d& p, const Vector3d& n, double ambientK,
                             double relHumidity) {
    const Vector3d nn = n.normalized();
    return exposureAt(fires, count, p, ambientK, relHumidity, [&](const Vector3d& s) { return std::max(0.0, nn.dot(s)); });
}

}  // namespace dc::fuel

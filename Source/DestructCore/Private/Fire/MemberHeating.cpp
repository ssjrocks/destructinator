// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fire/MemberHeating.h"

#include "Fire/FireMaterials.h"

#include <algorithm>
#include <cmath>

namespace dc::fire {

using structure::Section;
using structure::SectionShape;

namespace {
inline double pow4(double x) { return (x * x) * (x * x); }
constexpr double kBackAir = 9.0;  // W/m^2 K on an unexposed face (EN 1991-1-2 3.1(5), radiation included)
}  // namespace

Exposure ambientExposure() { return {kAmbient, 4.0, kSigma * pow4(kAmbient)}; }

Exposure gasExposure(double T, double hc, double eps) {
    return {T, hc, eps * kSigma * pow4(T) + (1.0 - eps) * kSigma * pow4(kAmbient)};
}

Exposure combine(const Exposure& base, const Exposure& extra) {
    Exposure e = base;
    e.qInc += std::max(0.0, extra.qInc - kSigma * pow4(kAmbient));
    if (extra.hc > 0 && extra.gasT > base.gasT) {
        e.gasT = extra.gasT;
        e.hc = extra.hc;
    }
    return e;
}

double netFlux(const Exposure& e, double Ts, double eps) {
    return e.hc * (e.gasT - Ts) + eps * (e.qInc - kSigma * pow4(Ts));
}

double adiabaticSurfaceTemperature(const Exposure& e, double eps) {
    const double rhs = eps * e.qInc + e.hc * e.gasT;
    if (rhs <= 0) return kAmbient;
    double T = std::max({e.gasT, std::pow(std::max(e.qInc, 0.0) / kSigma, 0.25), 200.0});
    for (int it = 0; it < 30; ++it) {
        const double f = eps * kSigma * pow4(T) + e.hc * T - rhs;
        const double d = 4.0 * eps * kSigma * T * T * T + e.hc;
        const double step = f / d;
        T -= step;
        if (std::abs(step) < 1e-6) break;
    }
    return T;
}

double heatSteel(double T, const SteelHeating& h, const Exposure& e, double dt, double& astPrev) {
    if (dt <= 0 || h.sectionFactor <= 0) return T;
    if (h.dp <= 0) {
        // (4.25): Delta theta = k_sh (Am/V) / (c_a rho_a) h_net Delta t, Delta t <= 5 s.
        const int n = std::max(1, static_cast<int>(std::ceil(dt / 5.0)));
        const double s = dt / n;
        for (int k = 0; k < n; ++k)
            T += h.sectionFactor / (steelSpecificHeat(toC(T)) * kSteelDensity) * netFlux(e, T, kSteelEmissivity) * s;
        astPrev = adiabaticSurfaceTemperature(e, 0.8);
        return T;
    }
    // (4.27), the protection's face at the exposure's adiabatic surface temperature (emissivity 0.8), taken to change
    // linearly over the step; Delta t <= 30 s by the code, 10 s here.
    const double ast = adiabaticSurfaceTemperature(e, 0.8);
    const int n = std::max(1, static_cast<int>(std::ceil(dt / 10.0)));
    const double s = dt / n;
    for (int k = 0; k < n; ++k) {
        const double g0 = astPrev + (ast - astPrev) * k / n, g1 = astPrev + (ast - astPrev) * (k + 1) / n;
        const double ca = steelSpecificHeat(toC(T));
        const double phi = h.cP * h.rhoP / (ca * kSteelDensity) * h.dp * h.sectionFactor;
        double dT = h.lambdaP * h.sectionFactor / (h.dp * ca * kSteelDensity) * (g0 - T) / (1.0 + phi / 3.0) * s -
                    (std::exp(phi / 10.0) - 1.0) * (g1 - g0);
        if (g1 > g0 && dT < 0) dT = 0;
        T += dT;
    }
    astPrev = ast;
    return T;
}

double steelSectionFactor(const Section& s, bool threeSided) {
    if (s.A <= 0) return 0;
    const double h = s.depth, b = s.width;
    switch (s.shape) {
        case SectionShape::I: {
            // k_sh Am/V = 0.9 (Am/V)_b: the box round it, three or four sides.
            const double box = threeSided ? 2.0 * h + b : 2.0 * (h + b);
            return 0.9 * box / s.A;
        }
        case SectionShape::Box: return (threeSided ? 3.0 * b : 4.0 * b) / s.A;
        default: return (threeSided ? 2.0 * h + b : 2.0 * (h + b)) / s.A;
    }
}

double steelProtectedFactor(const Section& s, bool threeSided, bool boxed) {
    if (s.A <= 0) return 0;
    const double h = s.depth, b = s.width;
    if (boxed || s.shape != SectionShape::I) return (threeSided ? 2.0 * h + b : 2.0 * (h + b)) / s.A;
    const double contour = 2.0 * h + 4.0 * b - 2.0 * s.web;
    return (threeSided ? contour - b : contour) / s.A;
}

double protectionThickness(double ApV, double lambdaP, double rhoP, double cP, double minutes, double criticalC) {
    auto peak = [&](double dp) {
        SteelHeating h{ApV, dp, lambdaP, rhoP, cP};
        double T = kAmbient, ast = kAmbient;
        const double end = minutes * 60.0;
        for (double t = 0; t < end; t += 10.0) T = heatSteel(T, h, gasExposure(iso834(t + 10.0), 25.0), 10.0, ast);
        return toC(T);
    };
    double lo = 0.001, hi = 0.2;
    if (peak(lo) <= criticalC) return lo;
    for (int it = 0; it < 40; ++it) {
        const double mid = 0.5 * (lo + hi);
        (peak(mid) > criticalC ? lo : hi) = mid;
    }
    return hi;
}

ThermalProfile::ThermalProfile(const SolidSpec& spec) : s_(spec) {
    const int n = std::max(2, static_cast<int>(std::lround(spec.thickness / std::max(spec.dx, 1e-4))));
    s_.dx = spec.thickness / n;
    T_.assign(n + 1, kAmbient);
    scratch_.assign(n + 1, kAmbient);
}

void ThermalProfile::props(double T, double& k, double& rc) const {
    const double c = toC(T);
    switch (s_.kind) {
        case SolidKind::Concrete:
            k = concreteConductivity(c, s_.lowerConductivity);
            rc = concreteDensity(c, s_.density) * concreteSpecificHeat(c, s_.moisture);
            break;
        case SolidKind::Timber:
            k = timberConductivity(c);
            rc = s_.density * std::max(0.05, timberDensityRatio(c, s_.moisture)) * timberSpecificHeat(c);
            break;
        case SolidKind::Brick:
            k = brickConductivity(c);
            rc = s_.density * brickSpecificHeat(c);
            break;
        case SolidKind::Gypsum:
            k = gypsumConductivity(c);
            rc = s_.density * gypsumSpecificHeat(c);
            break;
    }
}

double ThermalProfile::step(const Exposure& e, double dt) {
    if (dt <= 0) return 0;
    const std::size_t n = T_.size() - 1;
    const double dx = s_.dx, eps = s_.emissivity;
    const double Trad = std::pow(std::max(e.qInc, 0.0) / kSigma, 0.25);
    double left = dt, heat = 0;
    std::vector<double> G(n), C(n + 1);  // interface conductances (W/m^2 K) and node capacities (J/m^2 K)
    while (left > 1e-9) {
        double stable = 1e30;
        for (std::size_t i = 0; i <= n; ++i) {
            double k, rc;
            props(T_[i], k, rc);
            C[i] = rc * dx * ((i == 0 || i == n) ? 0.5 : 1.0);
            if (i < n) {
                double kk, rr;
                props(0.5 * (T_[i] + T_[i + 1]), kk, rr);
                G[i] = kk / dx;
            }
        }
        for (std::size_t i = 0; i <= n; ++i) {
            double g = (i > 0 ? G[i - 1] : 0.0) + (i < n ? G[i] : 0.0);
            if (i == 0) {
                const double Tm = std::max(T_[0], Trad);
                g += e.hc + 4.0 * eps * kSigma * Tm * Tm * Tm;
            }
            if (i == n && s_.backToAir) g += kBackAir;
            stable = std::min(stable, C[i] / g);
        }
        const double sub = std::min(left, 0.9 * stable);
        const double q0 = netFlux(e, T_[0], eps);
        heat += q0 * sub;
        for (std::size_t i = 0; i <= n; ++i) {
            double q = (i == 0 ? q0 : G[i - 1] * (T_[i - 1] - T_[i])) - (i < n ? G[i] * (T_[i] - T_[i + 1]) : 0.0);
            if (i == n && s_.backToAir) q -= kBackAir * (T_[n] - kAmbient);
            scratch_[i] = std::clamp(T_[i] + sub * q / C[i], 200.0, 2500.0);
        }
        T_.swap(scratch_);
        left -= sub;
    }
    if (T_[0] > kAmbient + 5.0 || time_ > 0) time_ += dt;
    maxSurface_ = std::max(maxSurface_, T_[0]);
    return heat / dt;
}

double ThermalProfile::at(double depth) const {
    if (depth <= 0) return T_.front();
    const double x = depth / s_.dx;
    const std::size_t i = static_cast<std::size_t>(x);
    if (i + 1 >= T_.size()) return T_.back();
    const double f = x - static_cast<double>(i);
    return T_[i] + (T_[i + 1] - T_[i]) * f;
}

double ThermalProfile::depthOf(double kelvin) const {
    if (T_[0] < kelvin) return 0;
    for (std::size_t i = 1; i < T_.size(); ++i)
        if (T_[i] < kelvin) {
            const double f = (T_[i - 1] - kelvin) / std::max(T_[i - 1] - T_[i], 1e-9);
            return s_.dx * (static_cast<double>(i - 1) + f);
        }
    return s_.thickness;
}

MemberFire steelFire(double T) {
    const double c = toC(T);
    const double ky = steelYieldFactor(c);
    return {ky, ky, steelModulusFactor(c), steelElongation(c)};
}

double sectionTemperature(double depth, double width, const SectionFaces& f, double u, double v) {
    const double d[4] = {0.5 * depth - u, u + 0.5 * depth, 0.5 * width - v, v + 0.5 * width};
    double dTmax = 0;
    for (const ThermalProfile* p : f.face)
        if (p) dTmax = std::max(dTmax, p->surface() - kAmbient);
    if (dTmax < 0.5) return kAmbient;
    double unheated = 1.0;
    for (int k = 0; k < 4; ++k)
        if (f.face[k]) unheated *= 1.0 - std::clamp((f.face[k]->at(std::max(0.0, d[k])) - kAmbient) / dTmax, 0.0, 1.0);
    return kAmbient + dTmax * (1.0 - unheated);
}

namespace {
constexpr int kGrid = 12;
// Mean of fn(T) over the section on a kGrid x kGrid grid of cells.
template <class Fn>
double sectionMean(double depth, double width, const SectionFaces& f, Fn fn) {
    double sum = 0;
    for (int i = 0; i < kGrid; ++i)
        for (int j = 0; j < kGrid; ++j) {
            const double u = depth * ((i + 0.5) / kGrid - 0.5), v = width * ((j + 0.5) / kGrid - 0.5);
            sum += fn(sectionTemperature(depth, width, f, u, v));
        }
    return sum / (kGrid * kGrid);
}
}  // namespace

MemberFire concreteSectionFire(double depth, double width, double cover, double concreteShare, const SectionFaces& f,
                               bool siliceous) {
    const double T500 = fromC(500.0);
    double a500[4] = {0, 0, 0, 0};
    for (int k = 0; k < 4; ++k)
        if (f.face[k]) a500[k] = f.face[k]->depthOf(T500);
    const double dfi = std::max(0.0, depth - a500[0] - a500[1]), wfi = std::max(0.0, width - a500[2] - a500[3]);
    const double kept = depth > 0 && width > 0 ? dfi * wfi / (depth * width) : 0.0;
    // The bars: a quarter of them along each face, `cover` in, sampled at five points along it.
    const double cu = std::min(cover, 0.45 * depth), cv = std::min(cover, 0.45 * width);
    double ks = 0;
    for (int k = 0; k < 4; ++k)
        for (int s = 0; s < 5; ++s) {
            const double t = -1.0 + 0.5 * s;  // -1 .. 1 along the face
            const double u = k < 2 ? (k == 0 ? 1.0 : -1.0) * (0.5 * depth - cu) : t * (0.5 * depth - cu);
            const double v = k < 2 ? t * (0.5 * width - cv) : (k == 2 ? 1.0 : -1.0) * (0.5 * width - cv);
            ks += rebarStrengthFactor(toC(sectionTemperature(depth, width, f, u, v)));
        }
    ks /= 20.0;
    MemberFire m;
    m.strength = ks;
    m.compression = std::clamp(concreteShare, 0.0, 1.0) * kept + (1.0 - std::clamp(concreteShare, 0.0, 1.0)) * ks;
    m.stiffness = sectionMean(depth, width, f, [&](double T) { return concreteModulusFactor(toC(T), siliceous); });
    m.thermalStrain = sectionMean(depth, width, f, [&](double T) { return concreteElongation(toC(T), siliceous); });
    return m;
}

MemberFire slabFire(double thickness, double cover, const ThermalProfile& profile) {
    MemberFire m;
    const double a500 = profile.depthOf(fromC(500.0));
    m.compression = std::max(0.0, thickness - a500) / thickness;
    m.strength = rebarStrengthFactor(toC(profile.at(cover)));
    double kE = 0, eps = 0;
    for (int i = 0; i < kGrid; ++i) {
        const double c = toC(profile.at(thickness * (i + 0.5) / kGrid));
        kE += concreteModulusFactor(c);
        eps += concreteElongation(c);
    }
    m.stiffness = kE / kGrid;
    m.thermalStrain = eps / kGrid;
    return m;
}

MemberFire masonrySectionFire(double depth, double width, const SectionFaces& f) {
    MemberFire m;
    m.strength = m.compression = sectionMean(depth, width, f, [](double T) { return toC(T) < 600.0 ? 1.0 : 0.0; });
    m.stiffness =
        sectionMean(depth, width, f, [](double T) { return std::clamp(1.0 - 0.9 * (toC(T) - 100.0) / 700.0, 0.1, 1.0); });
    m.thermalStrain = sectionMean(depth, width, f, [](double T) { return 6e-6 * (toC(T) - 20.0); });
    return m;
}

MemberFire timberSectionFire(double depth, double width, const double charDepth[4], double exposedSeconds) {
    const double k0 = std::min(1.0, exposedSeconds / 1200.0);
    double d[4];
    for (int k = 0; k < 4; ++k) d[k] = charDepth[k] < 0 ? 0.0 : charDepth[k] + k0 * kZeroStrengthLayer;
    const double de = std::max(0.0, depth - d[0] - d[1]), we = std::max(0.0, width - d[2] - d[3]);
    MemberFire m;
    if (depth <= 0 || width <= 0) return m;
    const double rd = de / depth, rw = we / width;
    m.strength = rw * rd * rd;
    m.compression = rw * rd;
    m.stiffness = rw * rd * rd * rd;
    return m;
}

}  // namespace dc::fire

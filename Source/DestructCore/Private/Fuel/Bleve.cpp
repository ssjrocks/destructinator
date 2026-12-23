// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Pressurised liquefied-gas tanks in a fire and their BLEVEs, for the game's fuel physics. Sources in Bleve.h; the
// lumped tank (one saturated mixture, a wetted and an unwetted wall) is the structure of the tank-car thermal models
// (e.g. A. M. Birk, "Modelling the response of tankers exposed to external fire impingement", J. Hazard. Mater. 20,
// 1988) without their liquid stratification, which makes real tanks reach the relief pressure sooner.
#include "Fuel/Bleve.h"

#include "Fuel/Tank.h"
#include "Physics/Blast.h"

#include <algorithm>
#include <cmath>

namespace dc::fuel {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kSteelDensity = 7850.0;
constexpr double kSteelEmissivity = 0.7;     // EN 1993-1-2 2.2(2) for carbon steel
constexpr double kBoilingCoefficient = 5000; // W/(m^2 K), wall to boiling liquid: an estimate inside nucleate boiling's 2-10 kW/m^2 K
constexpr double kVapourCoefficient = 20;    // W/(m^2 K), wall to vapour (natural convection, an estimate)
constexpr double kInsideRadiation = 0.25;    // effective emissivity x view of the hot wall to the liquid (an estimate)
constexpr double kBlowdown = 0.93;           // the relief valve recloses 7 % below its set pressure
constexpr double kFragmentShare = 0.2;       // share of the expansion energy taken by the fragments (an estimate)

double sigmaT4(double C) {
    const double T = C + kT0;
    return kSigma * T * T * T * T;
}

// The wall over the liquid: a lumped plate heated by the fire, losing heat to the vapour and by radiation to the liquid.
double wallInside(double wallC, double fluidC) {
    return kVapourCoefficient * (wallC - fluidC) + kInsideRadiation * (sigmaT4(wallC) - sigmaT4(fluidC));
}
}  // namespace

double steelYieldFactor(double tempC) {
    static const double T[] = {20, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200};
    static const double K[] = {1.0, 1.0, 0.78, 0.47, 0.23, 0.11, 0.06, 0.04, 0.02, 0.0};
    if (tempC <= 400) return 1.0;
    if (tempC >= 1200) return 0.0;
    for (int i = 1; i < 10; ++i)
        if (tempC <= T[i]) return K[i - 1] + (K[i] - K[i - 1]) * (tempC - T[i - 1]) / (T[i] - T[i - 1]);
    return 0.0;
}

double steelUltimate(double fy, double fu, double tempC) {
    const double fyt = steelYieldFactor(tempC) * fy, r = std::max(fu / fy, 1.0);
    if (tempC < 300) return r * fyt;
    if (tempC < 400) return fyt * (r - (r - 1.0) * (tempC - 300.0) / 100.0);
    return fyt;
}

double steelHeatCapacity(double t) {
    t = std::clamp(t, 20.0, 1200.0);
    if (t < 600) return 425.0 + 0.773 * t - 1.69e-3 * t * t + 2.22e-6 * t * t * t;
    if (t < 735) return 666.0 + 13002.0 / (738.0 - t);
    if (t < 900) return 545.0 + 17820.0 / (t - 731.0);
    return 650.0;
}

double chokedFlow(double area, double cd, double P, double rho, double gamma) {
    if (area <= 0 || P <= 0 || rho <= 0) return 0.0;
    return cd * area * std::sqrt(gamma * P * rho * std::pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (gamma - 1.0)));
}

PressureTank::PressureTank(const PressureTankSpec& spec) : spec_(spec), p_(&product(spec.product)) {
    const double R = spec_.radius, L = spec_.length;
    volume_ = kPi * R * R * L + 2.0 * kPi / 3.0 * R * R * R;  // two 2:1 ellipsoidal heads, pi R^3 / 3 each
    shellArea_ = 2.0 * kPi * R * L;
    headArea_ = 2.0 * 4.336 * R * R;  // a 2:1 ellipsoidal head's surface is 1.084 D^2
    eqLength_ = volume_ / (kPi * R * R);
    wall_ = spec_.wall > 0 ? spec_.wall
                           : spec_.designPressure * R / (spec_.allowableStress - 0.6 * spec_.designPressure);
    reliefSet_ = spec_.reliefSet > 0 ? spec_.reliefSet : spec_.designPressure;
    if (spec_.reliefArea > 0) {
        reliefArea_ = spec_.reliefArea;
    } else {
        // NFPA 58 (after CGA S-1.3): flow rate in SCFM of air = 53.632 A^0.82, A the outside surface in ft^2, at 120 %
        // of the set pressure. The area that passes that much air (60 F, choked, Kd 0.975) is the valve's.
        const double scfm = 53.632 * std::pow(outerArea() * 10.7639, 0.82);
        const double mAir = scfm * 4.71947e-4 * 1.2232;
        const double P = 1.2 * reliefSet_ + kAtm, rhoAir = P * kAirMolar / (kR * 288.71);
        reliefArea_ = mAir / chokedFlow(1.0, 0.975, P, rhoAir, 1.4);
    }
    T_ = spec_.temperature;
    const double f = std::clamp(spec_.fill, 0.0, 0.999);
    M_ = liquidDensity(*p_, T_) * f * volume_ + vapourDensity(*p_, T_, vapourPressure(*p_, T_)) * (1.0 - f) * volume_;
    U_ = energyAt(T_);
    wetWall_ = vapWall_ = crown_ = T_ - kT0;
}

double PressureTank::quality(double T) const {
    const double v = volume_ / std::max(M_, 1e-9);
    const double vl = 1.0 / liquidDensity(*p_, T), vg = 1.0 / vapourDensity(*p_, T, vapourPressure(*p_, T));
    return (v - vl) / (vg - vl);
}

double PressureTank::energyAt(double T) const {
    const double x = std::clamp(quality(T), 0.0, 1.0);
    const double P = vapourPressure(*p_, T);
    const double vl = 1.0 / liquidDensity(*p_, T), vg = 1.0 / vapourDensity(*p_, T, P);
    const double ul = p_->cpLiquid * (T - p_->boilingPoint);  // from the saturated liquid at the normal boiling point
    const double ug = ul + latentHeat(*p_, T) - P * (vg - vl);
    return M_ * (ul + x * (ug - ul));
}

void PressureTank::solveTemperature() {
    double lo = p_->boilingPoint - 80.0, hi = p_->Tc - 0.5;
    for (int k = 0; k < 60; ++k) {
        const double mid = 0.5 * (lo + hi);
        (energyAt(mid) < U_ ? lo : hi) = mid;
    }
    T_ = 0.5 * (lo + hi);
}

double PressureTank::pressure() const { return vapourPressure(*p_, T_); }

double PressureTank::liquidMass() const { return M_ * (1.0 - std::clamp(quality(T_), 0.0, 1.0)); }

double PressureTank::level() const { return levelForVolume(liquidMass() / liquidDensity(*p_, T_)); }

double PressureTank::frothVoid() const {
    const double R = spec_.radius, lvl = level();
    if (boil_ <= 0 || lvl <= 0 || lvl >= 2.0 * R) return 0.0;
    const double rhoL = liquidDensity(*p_, T_), rhoV = vapourDensity(*p_, T_, pressure());
    const double sigma = surfaceTension(*p_, T_);
    if (sigma <= 0 || rhoL <= rhoV) return 0.0;
    const double area = 2.0 * std::sqrt(std::max(0.0, R * R - (lvl - R) * (lvl - R))) * eqLength_;
    if (area <= 0) return 0.0;
    const double psi = boil_ / (rhoV * area) / (1.53 * std::pow(sigma * kG * (rhoL - rhoV) / (rhoL * rhoL), 0.25));
    return psi / (2.0 + 1.5 * psi);
}

double PressureTank::swelledLevel() const {
    const double alpha = frothVoid();
    if (alpha <= 0) return level();
    return levelForVolume(std::min(liquidMass() / liquidDensity(*p_, T_) / (1.0 - alpha), volume_));
}

double PressureTank::levelForVolume(double vl) const {
    const double R = spec_.radius;
    const double target = vl / eqLength_;
    double lo = 0, hi = 2.0 * R;
    for (int k = 0; k < 50; ++k) {
        const double h = 0.5 * (lo + hi), d = R - h;
        const double a = R * R * std::acos(std::clamp(d / R, -1.0, 1.0)) - d * std::sqrt(std::max(0.0, 2.0 * R * h - h * h));
        (a < target ? lo : hi) = h;
    }
    return 0.5 * (lo + hi);
}

double PressureTank::wettedShare() const {
    const double R = spec_.radius;
    return std::clamp(std::acos(std::clamp(1.0 - swelledLevel() / R, -1.0, 1.0)) / kPi, 0.0, 1.0);
}

double PressureTank::hoopStress() const { return std::max(0.0, gaugePressure()) * spec_.radius / wall_; }

double PressureTank::crownStrength() const { return steelUltimate(spec_.yield, spec_.tensile, crown_); }

int PressureTank::addHole(double area, double heightShare) {
    holes_.push_back({std::max(area, 0.0), std::clamp(heightShare, 0.0, 1.0)});
    return static_cast<int>(holes_.size()) - 1;
}

void PressureTank::setHoleArea(int hole, double area) {
    if (hole >= 0 && hole < static_cast<int>(holes_.size())) holes_[hole].area = std::max(area, 0.0);
}

void PressureTank::takeReleased(double& liquidKg, double& vapourKg) {
    liquidKg = outLiquid_;
    vapourKg = outVapour_;
    outLiquid_ = outVapour_ = 0;
}

void PressureTank::step(double dt, const HeatExposure& wet, const HeatExposure& vap) {
    if (ruptured_ || dt <= 0) return;
    const int n = std::max(1, static_cast<int>(std::ceil(dt / 0.5)));
    const double h = dt / n;
    const double R = spec_.radius;
    for (int s = 0; s < n && !ruptured_ && M_ > 1e-6; ++s) {
        const double P = pressure(), Pg = P - kAtm, tc = T_ - kT0;
        const double liquidStart = liquidMass();
        const double lvl = level(), share = wettedShare();
        const double Aw = share * outerArea(), Av = outerArea() - Aw;
        // Wall uncovered as the level falls joins the wall over the liquid at the wetted wall's temperature.
        if (Av > vapArea_ + 1e-9) vapWall_ = (vapArea_ * vapWall_ + (Av - vapArea_) * wetWall_) / Av;
        vapArea_ = Av;
        // The wetted wall is held near the liquid by boiling: quasi-steady, by Newton's method.
        double tw = wetWall_;
        for (int k = 0; k < 8; ++k) {
            const double g = netHeatFlux(wet, tw, kSteelEmissivity) - kBoilingCoefficient * (tw - tc);
            const double dg = -wet.hc - 4.0 * kSteelEmissivity * kSigma * std::pow(tw + kT0, 3) - kBoilingCoefficient;
            tw -= g / dg;
        }
        wetWall_ = tw;
        const double Qw = Aw * kBoilingCoefficient * (tw - tc);
        // The wall over the liquid, and its crown, heat as lumped plates.
        auto heat = [&](double& wallC) {
            const double out = wallInside(wallC, tc);
            const double in = netHeatFlux(vap, wallC, kSteelEmissivity);
            wallC += h * (in - out) / (kSteelDensity * steelHeatCapacity(wallC) * wall_);
            return out;
        };
        const double Qv = Av > 0 ? Av * heat(vapWall_) : 0.0;
        if (swelledLevel() >= 2.0 * R * 0.999) {
            // Liquid or froth wets the crown, and boiling cools it toward the liquid.
            const double in = netHeatFlux(vap, crown_, kSteelEmissivity);
            crown_ += h * (in - kBoilingCoefficient * (crown_ - tc)) /
                      (kSteelDensity * steelHeatCapacity(crown_) * wall_);
        } else {
            heat(crown_);
        }
        // Relief valve.
        if (!reliefOpen_ && Pg >= reliefSet_) reliefOpen_ = true;
        if (reliefOpen_ && Pg < kBlowdown * reliefSet_) reliefOpen_ = false;
        const double x = quality(T_);
        const double rhoL = liquidDensity(*p_, T_), rhoV = vapourDensity(*p_, T_, P);
        const double ul = p_->cpLiquid * (T_ - p_->boilingPoint);
        const double hl = ul + P / rhoL;
        const double hg = ul + latentHeat(*p_, T_) + P / rhoL;  // saturated vapour: h_l + h_fg
        double relief = 0, reliefH = hg, outL = 0, outV = 0, energyOut = 0;
        if (reliefOpen_) {
            if (x <= 0) {
                relief = 0.65 * reliefArea_ * std::sqrt(2.0 * rhoL * std::max(Pg, 0.0));  // liquid full: liquid relief
                reliefH = hl;
                outL += relief;
            } else if (swelledLevel() >= 2.0 * R * 0.999) {
                // The froth reaches the valve at the top and it vents a flashing two-phase mixture of the froth's
                // quality: Fauske's equilibrium rate model, G = (h_fg / v_fg) / sqrt(cp T) (H. K. Fauske, "Flashing
                // flows", Plant/Operations Progress 4, 1985), with API 520's preliminary two-phase Kd of 0.85.
                const double alpha = frothVoid();
                const double xf = alpha * rhoV / ((1.0 - alpha) * rhoL + alpha * rhoV);
                const double G = latentHeat(*p_, T_) / (1.0 / rhoV - 1.0 / rhoL) / std::sqrt(p_->cpLiquid * T_);
                relief = 0.85 * reliefArea_ * G;
                reliefH = hl + xf * (hg - hl);
                outL += relief * (1.0 - xf);
                outV += relief * xf;
            } else {
                relief = chokedFlow(reliefArea_, 0.975, P, rhoV, p_->gamma);
                outV += relief;
            }
            energyOut += relief * reliefH;
        }
        for (const Hole& o : holes_) {
            const double z = o.height * 2.0 * R;
            if (z < lvl) {
                const double q = kSharpOrifice * o.area * std::sqrt(2.0 * rhoL * (std::max(Pg, 0.0) + rhoL * kG * (lvl - z)));
                outL += q;
                energyOut += q * hl;
            } else if (Pg > 0) {
                const double q = chokedFlow(o.area, kSharpOrifice, P, rhoV, p_->gamma);
                outV += q;
                energyOut += q * hg;
            }
        }
        double dm = (outL + outV) * h;
        const double scale = dm > 0.5 * M_ ? 0.5 * M_ / dm : 1.0;
        dm *= scale;
        U_ += (Qw + Qv) * h - scale * energyOut * h;
        M_ -= dm;
        outLiquid_ += scale * outL * h;
        outVapour_ += scale * outV * h;
        relieved_ += scale * relief * h;
        reliefFlow_ = scale * relief;
        solveTemperature();
        // Vapour that left the liquid this substep drives the swell: what boiled off, less any liquid that left as such.
        boil_ = std::max(0.0, (liquidStart - liquidMass() - scale * outL * h) / h);
        t_ += h;
        if (hoopStress() >= crownStrength()) ruptured_ = true;
        // Contents at their critical point: past it the pressure of the heated fluid climbs steeply, and the shell is
        // already at about 2.4 times its design pressure (over yield in a code-sized tank). The saturated model
        // can't follow it, so it bursts here.
        if (T_ >= p_->Tc - 0.6) ruptured_ = true;
    }
}

BleveOutcome PressureTank::outcome() const {
    BleveOutcome o;
    o.mass = M_;
    o.pressure = pressure();
    o.temperature = T_;
    o.fireballDiameter = fireballDiameter(M_);
    o.fireballDuration = fireballDuration(M_);
    o.fireballHeight = 0.75 * o.fireballDiameter;
    o.radiantFraction = fireballRadiantFraction(o.pressure);
    o.fireballEmissivePower = fireballEmissivePower(M_, p_->heatOfCombustion, o.pressure);
    o.flashFraction = flashFraction(*p_, T_);
    const double ml = liquidMass(), vVap = std::max(0.0, volume_ - ml / liquidDensity(*p_, T_));
    o.expansionEnergy = ml * flashingLiquidEnergy(*p_, T_) + vapourExpansionEnergy(o.pressure, vVap, p_->gamma);
    o.tntEquivalent = physics::kSurfaceBurst * o.expansionEnergy / kTntEnergy;
    const double shell = kSteelDensity * wall_ * outerArea();
    o.fragments = 3;  // cylindrical LPG vessels mostly break into a few large pieces: the heads and the shell
    o.fragmentMass = shell / o.fragments;
    o.fragmentSpeed = std::sqrt(2.0 * kFragmentShare * o.expansionEnergy / shell);
    return o;
}

double fireballDiameter(double mass) { return 5.8 * std::cbrt(std::max(mass, 0.0)); }

double fireballDuration(double mass) {
    mass = std::max(mass, 0.0);
    return mass < 30000.0 ? 0.45 * std::cbrt(mass) : 2.6 * std::pow(mass, 1.0 / 6.0);
}

double fireballRadiantFraction(double pressurePa) {
    return std::min(0.4, 0.27 * std::pow(std::max(pressurePa, 1.0) * 1e-6, 0.32));
}

double fireballEmissivePower(double mass, double heatOfCombustion, double pressurePa) {
    const double D = fireballDiameter(mass), t = fireballDuration(mass);
    if (D <= 0 || t <= 0) return 0.0;
    return fireballRadiantFraction(pressurePa) * mass * heatOfCombustion / (kPi * D * D * t);
}

double fireballDiameterTno(double mass) { return 6.48 * std::pow(std::max(mass, 0.0), 0.325); }
double fireballDurationTno(double mass) { return 0.852 * std::pow(std::max(mass, 0.0), 0.26); }

double fireballIrradiance(double D, double sep, const Eigen::Vector3d& c, const Eigen::Vector3d& p,
                          const Eigen::Vector3d& n, double relHumidity) {
    const Eigen::Vector3d s = c - p;
    const double L = s.norm(), R = 0.5 * D;
    if (L <= R) return sep;
    const double cosb = n.normalized().dot(s) / L;
    if (cosb <= 0) return 0.0;
    return sep * (R / L) * (R / L) * cosb * transmissivity(L - R, relHumidity);
}

double flashFraction(const Product& p, double T1) {
    const double T2 = p.boilingPoint;
    if (T1 <= T2 || !p.liquefiedGas) return 0.0;
    return std::min(1.0, p.cpLiquid * T2 * std::log(T1 / T2) / latentHeat(p, T2));
}

double flashingLiquidEnergy(const Product& p, double T1) {
    const double T2 = p.boilingPoint;
    if (T1 <= T2 || !p.liquefiedGas) return 0.0;
    const double x2 = flashFraction(p, T1);
    const double dh = p.cpLiquid * (T1 - T2) - x2 * latentHeat(p, T2);  // isentropic enthalpy drop
    const double P1 = vapourPressure(p, T1);
    const double vl1 = 1.0 / liquidDensity(p, T1), vl2 = 1.0 / liquidDensity(p, T2);
    const double vg2 = 1.0 / vapourDensity(p, T2, kAtm);
    const double v2 = vl2 + x2 * (vg2 - vl2);
    return dh - P1 * vl1 + kAtm * v2;  // u1 - u2 = (h1 - h2) - P1 v1 + P2 v2
}

double vapourExpansionEnergy(double P1, double V, double gamma, double P0) {
    if (P1 <= P0 || V <= 0) return 0.0;
    return P1 * V / (gamma - 1.0) * (1.0 - std::pow(P0 / P1, (gamma - 1.0) / gamma));
}

}  // namespace dc::fuel

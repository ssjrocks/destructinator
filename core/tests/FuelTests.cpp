// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The game's fuel physics (docs/fuel.md) against published data and published model results: product properties,
// tank drainage, burning rates, flame size and radiation, spills, pressurised tanks in fire, fireballs and vapour
// clouds. Where a check is only against the model's own formula (a transcription check) it says so.
#include "TestHarness.h"

#include "Fuel/Bleve.h"
#include "Fuel/FuelProducts.h"
#include "Fuel/PoolFire.h"
#include "Fuel/Spill.h"
#include "Fuel/Tank.h"
#include "Fuel/VapourCloud.h"

#include <cmath>
#include <cstdio>

using namespace dc::fuel;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {
constexpr double kPi = 3.14159265358979323846;
}

// ---------------------------------------------------------------------------------------------------------------
// Products

TEST(FuelPropaneSaturation) {
    const Product& p = product(ProductId::Propane);
    // NIST WebBook (Lemmon et al.): propane at 20 C, 0.8364 MPa; boiling point at 1 atm -42.1 C; liquid 500.5 kg/m^3.
    CHECK_REL(vapourPressure(p, 293.15), 0.8364e6, 0.02);
    CHECK_REL(vapourPressure(p, 231.05), kAtm, 0.02);
    CHECK_REL(liquidDensity(p, 293.15), 500.5, 0.02);
    CHECK_NEAR(boilingTemperature(p, vapourPressure(p, 300.0)), 300.0, 0.05);
}

TEST(FuelButaneSaturation) {
    const Product& p = product(ProductId::Butane);
    // n-butane: 1 atm at -0.5 C, about 2.08 bar at 20 C (NIST WebBook).
    CHECK_REL(vapourPressure(p, 272.65), kAtm, 0.03);
    CHECK_REL(vapourPressure(p, 293.15), 2.08e5, 0.03);
}

// ---------------------------------------------------------------------------------------------------------------
// Tanks

TEST(FuelTorricelliDrain) {
    // A vertical tank 3 m across drains through a sharp-edged 50 mm hole in its floor. With Q = Cd A sqrt(2 g h) the
    // level falls as h = H0 (1 - t / te)^2, te = (At / (Cd A)) sqrt(2 H0 / g).
    Compartment c;
    c.shape = TankShape::VerticalCylinder;
    c.diameter = 3.0;
    c.height = 5.0;
    const double At = 0.25 * kPi * 9.0;
    c.liquid = At * 4.0;
    TankHole hole;
    hole.height = 0.0;
    hole.area = kPi * 0.025 * 0.025;
    hole.cd = kSharpOrifice;
    c.holes.push_back(hole);
    const double te = At / (kSharpOrifice * hole.area) * std::sqrt(2.0 * 4.0 / kG);
    double t = 0, drained = 0;
    const double dt = 0.25;
    while (t + dt <= 0.5 * te) drained += drainCompartment(c, 820.0, dt), t += dt;
    drained += drainCompartment(c, 820.0, 0.5 * te - t);
    CHECK_REL(liquidLevel(c, c.liquid), 1.0, 0.005);  // 4 m x (1/2)^2
    CHECK_REL(drained, At * 3.0, 0.005);
    // Pressure in the ullage adds to the head: v = sqrt(2 g h + 2 dP / rho).
    CHECK_REL(jetSpeed(2.0, 1.0e5, 740.0), std::sqrt(2.0 * kG * 2.0 + 2.0e5 / 740.0), 1e-9);
}

TEST(FuelHorizontalCylinderLevel) {
    Compartment c;
    c.shape = TankShape::HorizontalCylinder;
    c.diameter = 2.5;
    c.length = 10.0;
    CHECK_REL(compartmentCapacity(c), kPi * 1.25 * 1.25 * 10.0, 1e-9);
    CHECK_REL(volumeAtLevel(c, 1.25), 0.5 * compartmentCapacity(c), 1e-9);
    for (double level : {0.1, 0.7, 1.9, 2.4}) CHECK_NEAR(liquidLevel(c, volumeAtLevel(c, level)), level, 1e-6);
}

// ---------------------------------------------------------------------------------------------------------------
// Pool fires

TEST(FuelBurningRates) {
    // Babrauskas (SFPE Handbook): m'' = m''inf (1 - exp(-k beta D)); gasoline 0.055 kg/(m^2 s), k beta 2.1 /m.
    const Product& g = product(ProductId::Gasoline);
    CHECK_REL(burningRate(g, 1.0), 0.055 * (1.0 - std::exp(-2.1)), 1e-9);
    CHECK_REL(burningRate(g, 50.0), 0.055, 1e-6);
    // A large gasoline fire burns the pool down by about 4 mm a minute (docs/DESIGN.md section 6).
    CHECK_REL(burningRate(g, 50.0) / g.density * 60e3, 4.5, 0.1);
}

TEST(FuelFlameHeight) {
    const Product& g = product(ProductId::Gasoline);
    for (double D : {1.0, 3.0, 10.0}) {
        const double m = burningRate(g, D);
        const double Q = m * 0.25 * kPi * D * D * g.heatOfCombustion;
        // Heskestad's correlation as EN 1991-1-2 Annex C writes it: Lf = -1.02 D + 0.0148 Q^0.4 (Q in W).
        CHECK_REL(heskestadFlameLength(Q, D), -1.02 * D + 0.0148 * std::pow(Q, 0.4), 0.005);
        // Thomas's correlation, fitted to other experiments, agrees within about 30 %.
        const double ratio = heskestadFlameLength(Q, D) / thomasFlameLength(m, D);
        CHECK(ratio > 0.77 && ratio < 1.3);
    }
}

TEST(FuelViewFactor) {
    // The numerical view factor over the solid flame against Mudan's closed forms for a vertical cylinder and a
    // target at the ground facing it (vertical and horizontal targets).
    PoolFire f;
    f.diameter = 4.0;
    f.flameLength = 6.0;
    for (double X : {4.0, 10.0, 20.0}) {
        const Vector3d p(X, 0, 0);
        CHECK_REL(viewFactor(f, p, Vector3d(-1, 0, 0), 4), cylinderViewFactorVertical(6.0, 2.0, X), 0.03);
        CHECK_REL(viewFactor(f, p, Vector3d(0, 0, 1), 4), cylinderViewFactorHorizontal(6.0, 2.0, X), 0.03);
    }
    // Above the flame's top, facing down, only the top disc is seen: F = R^2 / (R^2 + z^2) exactly.
    CHECK_REL(viewFactor(f, Vector3d(0, 0, 8.0), Vector3d(0, 0, -1), 4), 4.0 / (4.0 + 4.0), 0.02);
    // The automatic detail stays close to the fine one.
    CHECK_REL(viewFactor(f, Vector3d(10, 0, 0), Vector3d(-1, 0, 0)), cylinderViewFactorVertical(6.0, 2.0, 10.0),
              0.05);
}

TEST(FuelEmissivePower) {
    // Mudan & Croce: 140 kW/m^2 for a small luminous flame, 20 kW/m^2 for a large smoky one.
    CHECK_REL(mudanEmissivePower(0.0), 140e3, 1e-9);
    CHECK_REL(mudanEmissivePower(100.0), 20e3, 1e-3);
    // The flame never radiates more than the NISTIR 6546 radiant fraction of its heat release.
    const Product& g = product(ProductId::Gasoline);
    for (double D : {1.0, 3.0, 10.0, 30.0}) {
        const PoolFire f = makePoolFire(g, Vector3d::Zero(), D);
        const double area = kPi * D * f.flameLength + 0.25 * kPi * D * D;
        CHECK(f.emissivePower * area <= radiantFraction(D) * f.hrr * 1.0001);
        CHECK(f.emissivePower <= mudanEmissivePower(D) * 1.0001);
    }
    // At 10 m the two limits meet: the Mudan value holds.
    CHECK_REL(makePoolFire(g, Vector3d::Zero(), 10.0).emissivePower, mudanEmissivePower(10.0), 0.02);
}

TEST(FuelTransmissivity) {
    // Pietersen & Huerta: tau = 2.02 (p_w x)^-0.09. At 20 C and 70 % humidity p_w is 1634 Pa (Magnus).
    CHECK_NEAR(transmissivity(0.0), 1.0, 1e-12);
    CHECK_REL(transmissivity(10.0), 2.02 * std::pow(0.7 * 2333.5 * 10.0, -0.09), 0.002);
    CHECK(transmissivity(100.0) < transmissivity(10.0));
}

TEST(FuelPlumeTemperature) {
    // EN 1991-1-2 Annex C: theta = 20 + 0.25 Qc^(2/3) (z - z0)^(-5/3) at most 900 C, z0 = -1.02 D + 0.00524 Q^0.4,
    // Qc = 0.8 Q. 10 MW over 3 m at 15 m: 132.7 C (a transcription check).
    CHECK_REL(plumeTemperatureC(10e6, 3.0, 15.0), 132.7, 0.01);
    CHECK_NEAR(plumeTemperatureC(10e6, 3.0, 1.0), 900.0, 1e-9);
}

TEST(FuelMemberExposure) {
    const Product& g = product(ProductId::Gasoline);
    const PoolFire f = makePoolFire(g, Vector3d::Zero(), 6.0);
    // A steel column (HE 300-ish, 0.3 x 0.3 m) standing in the pool is engulfed: flame gas temperature.
    const HeatExposure in = memberExposure(&f, 1, Vector3d(0, 0, 0), Vector3d(0, 0, 4), Vector3d(1, 0, 0), 0.3, 0.3);
    CHECK(in.gasTempC > 800.0);
    CHECK(in.irradiance >= kSigma * std::pow(in.gasTempC + kT0, 4) * 0.99);
    // Columns further away get less, and a column 60 m away hardly more than the sky.
    double last = 1e30;
    for (double x : {6.0, 10.0, 20.0, 60.0}) {
        const HeatExposure e = memberExposure(&f, 1, Vector3d(x, 0, 0), Vector3d(x, 0, 4), Vector3d(1, 0, 0), 0.3, 0.3);
        const double q = netHeatFlux(e, 20.0);
        CHECK(q < last);
        last = q;
    }
    CHECK(last < 2e3);
}

// ---------------------------------------------------------------------------------------------------------------
// Spills

namespace {
SpillSettings still() {
    SpillSettings s;
    s.windSpeed = 0.0;
    return s;
}
}  // namespace

TEST(FuelSpillConservesVolume) {
    const Product& d = product(ProductId::Diesel);
    SpillGrid g(64, 64, 0.25, Vector2d::Zero(), d, still());
    for (int j = 0; j < 64; ++j)
        for (int i = 0; i < 64; ++i) g.setGround(i, j, 0.02 * std::sin(0.3 * i) * std::cos(0.2 * j));
    g.addVolume(Vector2d(8, 8), 1.0);
    for (int s = 0; s < 60; ++s) g.step(0.5);
    const double accounted = g.volume() + g.evaporatedMass() / d.density + g.lostVolume();
    CHECK_REL(accounted, 1.0, 1e-6);
}

TEST(FuelSpillLakeAtRest) {
    // A pond at rest in a bowl stays at rest: the scheme balances the slope of the ground against the water's depth.
    const Product& d = product(ProductId::Diesel);
    SpillGrid g(32, 32, 0.25, Vector2d::Zero(), d, still());
    for (int j = 0; j < 32; ++j)
        for (int i = 0; i < 32; ++i) {
            const double x = (i - 15.5) * 0.25, y = (j - 15.5) * 0.25;
            g.setGround(i, j, 0.05 * (x * x + y * y));
        }
    // Fill to a flat surface 0.3 m up.
    for (int j = 0; j < 32; ++j)
        for (int i = 0; i < 32; ++i) {
            const double h = 0.3 - g.ground(i, j);
            if (h > 0) g.addVolume(g.cellCentre(i, j), h * 0.0625);
        }
    for (int s = 0; s < 20; ++s) g.step(0.5);
    double worst = 0, fastest = 0;
    for (int j = 0; j < 32; ++j)
        for (int i = 0; i < 32; ++i) {
            if (g.depth(i, j) < 0.02) continue;
            worst = std::max(worst, std::abs(g.ground(i, j) + g.depth(i, j) - 0.3));
            fastest = std::max(fastest, g.velocity(i, j).norm());
        }
    CHECK(worst < 1e-3);
    CHECK(fastest < 1e-3);
}

TEST(FuelSpillDamBreak) {
    // Ritter's dam break on a dry, frictionless bed: h = (2 sqrt(g h0) - x / t)^2 / (9 g) between -sqrt(g h0) t and
    // 2 sqrt(g h0) t; at the dam 4 h0 / 9.
    SpillSettings s = still();
    s.residualDepth = 0.0;
    s.manning = 0.0;
    const Product& d = product(ProductId::Diesel);
    const double cell = 0.05;
    SpillGrid g(400, 4, cell, Vector2d::Zero(), d, s);
    for (int j = 0; j < 4; ++j)
        for (int i = 0; i < 200; ++i) g.addVolume(g.cellCentre(i, j), 0.5 * cell * cell);
    g.step(2.0);
    const double c0 = std::sqrt(kG * 0.5);
    auto ritter = [&](double x) { return std::pow(2.0 * c0 - x / 2.0, 2) / (9.0 * kG); };
    auto depthAt = [&](double x) { return g.depth(static_cast<int>(std::floor(10.0 / cell + x / cell)), 1); };
    CHECK_REL(depthAt(0.0), ritter(0.0), 0.05);
    CHECK_REL(depthAt(-2.0), ritter(-2.0), 0.05);
    CHECK_REL(depthAt(2.0), ritter(2.0), 0.1);
}

TEST(FuelSpillSpreadsToFilm) {
    // On flat ground a spill spreads until it is a film of the residual depth (TNO: 5 mm on concrete or asphalt).
    const Product& d = product(ProductId::Diesel);
    SpillGrid g(80, 80, 0.25, Vector2d::Zero(), d, still());
    g.addVolume(Vector2d(10, 10), 0.5);
    for (int s = 0; s < 240; ++s) g.step(0.5);
    const double area = g.wetArea();
    CHECK(area > 0.8 * 0.5 / 0.005);
    CHECK(area < 2.0 * 0.5 / 0.005);
}

TEST(FuelSpillFlameCrossesPool) {
    // Lit at one end, the flame crosses a standing gasoline pool at the spread speed above the flash point (1.5 m/s)
    // in the game's 0.1 s steps as in long ones: 0.1 s is shorter than a cell's crossing time (0.33 s here).
    const Product& g = product(ProductId::Gasoline);
    for (double dt : {0.1, 1.0}) {
        SpillGrid s(80, 8, 0.5, Vector2d::Zero(), g, still());
        for (int i = 0; i < 80; ++i)
            for (int j = 0; j < 8; ++j) s.addVolume(s.cellCentre(i, j), 0.01 * 0.25);  // 10 mm everywhere
        s.ignite(s.cellCentre(0, 4), 0.3, true);
        for (double t = 0; t < 8.0 - 1e-9; t += dt) s.step(dt);
        double front = 0;
        for (int i = 0; i < 80; ++i)
            for (int j = 0; j < 8; ++j)
                if (s.burning(i, j)) front = std::max(front, s.cellCentre(i, j).x());
        std::printf("    flame front after 8 s in %.1f s steps: %.1f m (1.5 m/s: 12.2 m)\n", dt, front);
        CHECK_NEAR(front, 0.25 + 1.5 * 8.0, 1.0);
    }
}

TEST(FuelSpillBurns) {
    // A gasoline pool burns at the Babrauskas rate for its size, and the flame crosses it.
    const Product& g = product(ProductId::Gasoline);
    SpillGrid s(48, 48, 0.25, Vector2d::Zero(), g, still());
    s.addVolume(Vector2d(6, 6), 0.2);
    for (int i = 0; i < 20; ++i) s.step(0.5);
    s.ignite(Vector2d(6, 6), 0.5, true);
    s.step(5.0);
    CHECK(s.burningArea() > 0.9 * s.wetArea());
    CHECK(s.fires().size() == 1);
    const SpillGrid::Fire f = s.fires().front();
    CHECK_REL(f.burnRate, burningRate(g, f.diameter), 0.02);
    const double before = s.burntMass();
    s.step(2.0);
    CHECK_REL(s.burntMass() - before, f.burnRate * f.area * 2.0, 0.15);
}

// ---------------------------------------------------------------------------------------------------------------
// Pressurised tanks and BLEVEs

TEST(FuelSteelAtTemperature) {
    // EN 1993-1-2 table 3.1: k_y at 400, 500, 600, 700, 800 C.
    CHECK_NEAR(steelYieldFactor(20.0), 1.0, 1e-9);
    CHECK_NEAR(steelYieldFactor(400.0), 1.0, 1e-9);
    CHECK_NEAR(steelYieldFactor(500.0), 0.78, 1e-9);
    CHECK_NEAR(steelYieldFactor(600.0), 0.47, 1e-9);
    CHECK_NEAR(steelYieldFactor(700.0), 0.23, 1e-9);
    CHECK_NEAR(steelYieldFactor(800.0), 0.11, 1e-9);
}

TEST(FuelChokedFlow) {
    // API 520 for an ideal gas: W = Kd A P sqrt(gamma M / (R T)) (2 / (gamma + 1))^((gamma + 1) / (2 (gamma - 1))).
    const double P = 2.0e6, T = 330.0, M = 0.0441, gamma = 1.13, A = 0.002;
    const double rho = P * M / (kR * T);
    const double api = 0.975 * A * P * std::sqrt(gamma * M / (kR * T)) *
                       std::pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    CHECK_REL(chokedFlow(A, 0.975, P, rho, gamma), api, 1e-9);
}

TEST(FuelFireballCorrelations) {
    // CCPS against TNO for 1, 10 and 100 t: diameters within 6 %, durations within 15 %.
    for (double m : {1e3, 1e4, 1e5}) {
        CHECK_REL(fireballDiameter(m), fireballDiameterTno(m), 0.06);
        CHECK_REL(fireballDuration(m), fireballDurationTno(m), 0.15);
    }
    CHECK_REL(fireballDiameter(1e4), 5.8 * std::cbrt(1e4), 1e-9);
    // Surface emissive power = f M dHc / (pi D^2 t), f = 0.27 P^0.32 (P in MPa): about 320 kW/m^2 for 10 t of
    // propane at 1.9 MPa (a transcription check; measured large fireballs radiate a few hundred kW/m^2).
    const double sep = fireballEmissivePower(1e4, product(ProductId::Propane).heatOfCombustion, 1.9e6);
    const double f = 0.27 * std::pow(1.9, 0.32);
    CHECK_REL(sep, f * 1e4 * product(ProductId::Propane).heatOfCombustion /
                       (kPi * std::pow(fireballDiameter(1e4), 2) * fireballDuration(1e4)), 1e-6);
}

TEST(FuelFlashFraction) {
    // Isentropic flash: x = cp Tb ln(T1 / Tb) / L. Propane from 20 C flashes about a third.
    const Product& p = product(ProductId::Propane);
    const double x = flashFraction(p, 293.15);
    CHECK_REL(x, p.cpLiquid * p.boilingPoint * std::log(293.15 / p.boilingPoint) / latentHeat(p, p.boilingPoint),
              1e-9);
    CHECK(x > 0.3 && x < 0.37);
    CHECK_NEAR(flashFraction(product(ProductId::Gasoline), 293.15), 0.0, 1e-12);
}

namespace {
HeatExposure flame(double gasC, double hc) {
    HeatExposure e;
    e.gasTempC = gasC;
    e.irradiance = kSigma * std::pow(gasC + kT0, 4);
    e.hc = hc;
    return e;
}
}  // namespace

TEST(FuelReliefValve) {
    // The NFPA 58 valve passes its rated air flow, 53.632 A^0.82 SCFM, at 120 % of its set pressure (transcription).
    PressureTank tank{PressureTankSpec{}};
    const double scfm = 53.632 * std::pow(tank.outerArea() * 10.7639, 0.82);
    const double P = 1.2 * tank.reliefSet() + kAtm;
    CHECK_REL(chokedFlow(tank.reliefArea(), 0.975, P, P * kAirMolar / (kR * 288.71), 1.4), scfm * 4.71947e-4 * 1.2232,
              1e-9);
    // In a fire within the valve's design basis (NFPA 58 takes 34,500 A^0.82 BTU/h; here a 500 C fire puts about
    // 25 kW/m^2 into the wetted wall) the valve holds the pressure under 120 % of set and the tank survives an hour.
    const double m0 = tank.mass();
    const HeatExposure fire = flame(500.0, 25.0);
    double peak = 0;
    bool opened = false;
    while (!tank.ruptured() && tank.time() < 3600.0) {
        tank.step(1.0, fire, fire);
        peak = std::max(peak, tank.gaugePressure());
        opened = opened || tank.reliefOpen();
    }
    CHECK(opened);
    CHECK(peak <= 1.21 * tank.reliefSet());
    CHECK(!tank.ruptured());
    CHECK_REL(m0 - tank.mass(), tank.relievedMass(), 1e-9);
    std::printf("    design-basis fire: relief opened, peak %.1f bar g (set %.1f), %.0f kg vented in 1 h\n", peak / 1e5,
                tank.reliefSet() / 1e5, tank.relievedMass());
}

namespace {
struct FireRun {
    double opened = -1, peak = 0;
};
FireRun burn(PressureTank& tank, const HeatExposure& fire) {
    FireRun r;
    while (!tank.ruptured() && tank.time() < 3600.0) {
        tank.step(1.0, fire, fire);
        r.peak = std::max(r.peak, tank.gaugePressure());
        if (r.opened < 0 && tank.reliefOpen()) r.opened = tank.time();
    }
    return r;
}
void report(const char* what, const PressureTank& tank, const FireRun& r) {
    const BleveOutcome o = tank.outcome();
    std::printf("    %s: relief at %.0f s, peak %.1f bar g, rupture at %.0f s (crown %.0f C, contents %.0f C), "
                "%.0f kg left: fireball %.0f m for %.1f s, %.0f kg TNT\n",
                what, r.opened, r.peak / 1e5, tank.time(), tank.crownC(), tank.temperature() - kT0, tank.mass(),
                o.fireballDiameter, o.fireballDuration, o.tntEquivalent);
}
}  // namespace

TEST(FuelTankInFire) {
    // An LPG bullet (2.5 m across, 11 m long, propane) fully engulfed in a hydrocarbon pool fire: EN 1991-1-2 Annex C
    // caps the flame at 900 C, and a hydrocarbon fire takes alpha_c = 50 W/(m^2 K) (EN 1991-1-2 3.2.3). The wetted
    // wall then takes about 110 kW/m^2, about three times the fire the NFPA 58 valve is sized for, so the pressure
    // climbs past 120 % of set while the wall over the liquid heats.
    const HeatExposure fire = flame(900.0, 50.0);
    // Half full: the classic BLEVE. The wall over the liquid heats until the hoop stress reaches its strength, near
    // 500-650 C (EN 1993-1-2 strength at temperature), with the pressure above set.
    PressureTankSpec half;
    half.fill = 0.5;
    PressureTank a(half);
    const double m0 = a.mass();
    const FireRun ra = burn(a, fire);
    CHECK(ra.opened > 0);
    CHECK_REL(m0 - a.mass(), a.relievedMass(), 1e-9);
    CHECK(a.ruptured());
    CHECK(a.hoopStress() >= a.crownStrength());
    CHECK(a.crownC() > 450.0 && a.crownC() < 750.0);
    CHECK(ra.peak > a.reliefSet() && ra.peak < 1.6 * a.reliefSet());
    // Unprotected tanks fully engulfed have failed after minutes to about half an hour (RAX 201, a 33,000 gal tank
    // car: 24.5 min). A plausibility range only: docs/fuel.md compares the model with it.
    CHECK(a.time() > 180.0 && a.time() < 2400.0);
    const BleveOutcome o = a.outcome();
    CHECK_REL(o.mass, a.mass(), 1e-9);
    CHECK_REL(o.tntEquivalent, 1.8 * o.expansionEnergy / kTntEnergy, 1e-9);
    CHECK_REL(o.fireballDiameter, fireballDiameter(o.mass), 1e-9);
    report("half full", a, ra);
    // 85 % full: the liquid swells to the valve, which vents froth, and the tank runs liquid-full; its contents
    // reach the critical point, where it bursts.
    PressureTank b{PressureTankSpec{}};
    const FireRun rb = burn(b, fire);
    CHECK(b.ruptured());
    CHECK(rb.peak > 1.2 * b.reliefSet());
    CHECK(b.hoopStress() >= b.crownStrength() || b.temperature() > product(ProductId::Propane).Tc - 1.0);
    CHECK(b.time() > 180.0 && b.time() < 2400.0);
    report("85 % full", b, rb);
}

// ---------------------------------------------------------------------------------------------------------------
// Vapour clouds

TEST(FuelBriggsSigmas) {
    // Briggs (1973) at 1 km, class D (transcription checks), and the inverses.
    CHECK_REL(sigmaY(Terrain::Open, Stability::D, 1000.0), 80.0 / std::sqrt(1.1), 1e-9);
    CHECK_REL(sigmaZ(Terrain::Open, Stability::D, 1000.0), 60.0 / std::sqrt(2.5), 1e-9);
    CHECK_REL(sigmaY(Terrain::Urban, Stability::D, 1000.0), 160.0 / std::sqrt(1.4), 1e-9);
    CHECK_REL(sigmaZ(Terrain::Urban, Stability::D, 1000.0), 140.0 / std::sqrt(1.3), 1e-9);
    CHECK_REL(sigmaYDistance(Terrain::Urban, Stability::F, sigmaY(Terrain::Urban, Stability::F, 300.0)), 300.0, 1e-6);
    CHECK_REL(sigmaZDistance(Terrain::Open, Stability::B, 12.0), 100.0, 1e-6);
}

TEST(FuelPuffFlammableMass) {
    // Share of a 3-D Gaussian above a level: at peak / c = e, F = erf(1) - sqrt(2 / pi) sqrt 2 / e = 0.4276.
    CHECK_REL(gaussianMassFraction(std::exp(1.0), 1.0), 0.4276, 1e-3);
    // One passive puff: the closed form against sampling it on a grid.
    CloudSettings s;
    s.windSpeed = 2.0;
    VapourCloud cloud(ProductId::Propane, s);
    cloud.release(Vector3d(0, 0, 40.0), 50.0, 3.0);
    CHECK(!cloud.puffs().front().dense);
    cloud.step(5.0);
    const double closed = cloud.flammableMass();
    CHECK(closed > 0 && closed < 50.0);
    CHECK_REL(cloud.flammableMass(0.1), closed, 0.05);
}

TEST(FuelDenseCloudSlumps) {
    // 1 t of propane vapour at the ground slumps as a heavy-gas cylinder: dR/dt = 1.07 sqrt(g' H) (van Ulden 1974).
    CloudSettings s;
    s.windSpeed = 2.0;
    s.terrain = Terrain::Open;
    VapourCloud cloud(ProductId::Propane, s);
    cloud.release(Vector3d(0, 0, 0), 1000.0);
    const Puff p0 = cloud.puffs().front();
    CHECK(p0.dense);
    const double V = 1000.0 / (kAtm * 0.0441 / (kR * kAmbient));
    const double H = V / (kPi * p0.radius * p0.radius);
    const double gp = kG * (0.0441 - kAirMolar) / kAirMolar;
    cloud.step(0.02);
    CHECK_REL((cloud.puffs().front().radius - p0.radius) / 0.02, 1.07 * std::sqrt(gp * H), 0.03);
    // It entrains air and thins (never richer again), and drifts downwind, keeping its mass until it is too thin
    // to matter; in a strong wind it turns passive within a minute.
    double last = 1e30, t = 0;
    bool thinner = true;
    while (t < 60.0 && !cloud.puffs().empty() && cloud.puffs().front().dense) {
        const Puff& p = cloud.puffs().front();
        const double c = cloud.concentration(Vector3d(p.centre.x(), p.centre.y(), 0.01));
        thinner = thinner && c <= last * (1 + 1e-9);
        last = c;
        CHECK_REL(cloud.mass(), 1000.0, 1e-9);
        cloud.step(1.0);
        t += 1.0;
    }
    CHECK(thinner);
    CHECK(cloud.puffs().front().centre.x() > 0.0);
    VapourCloud windy(ProductId::Propane, [] {
        CloudSettings w;
        w.windSpeed = 5.0;
        return w;
    }());
    windy.release(Vector3d(0, 0, 0), 1000.0);
    for (int i = 0; i < 60 && windy.puffs().front().dense; ++i) windy.step(1.0);
    CHECK(!windy.puffs().front().dense);
    CHECK_REL(windy.mass(), 1000.0, 1e-9);
}

TEST(FuelPuffDrifts) {
    // An elevated puff is passive and drifts at the wind speed at its height (log profile).
    CloudSettings s;
    s.windSpeed = 5.0;
    s.terrain = Terrain::Open;
    VapourCloud cloud(ProductId::Propane, s);
    cloud.release(Vector3d(0, 0, 30.0), 5.0, 2.0);
    CHECK(!cloud.puffs().front().dense);
    cloud.step(10.0);
    const double u = windAt(5.0, roughnessLength(Terrain::Open), 30.0);
    CHECK_REL(cloud.puffs().front().centre.x(), u * 10.0, 0.01);
}

TEST(FuelFlashFireAndExplosion) {
    // A propane cloud spreading over a congested block: lit at its edge it burns through as a flash fire, and the
    // flammable part inside the congested block explodes with the TNT equivalent W = 1.8 eta m dHc / E_TNT.
    CloudSettings s;
    s.windSpeed = 1.5;
    s.terrain = Terrain::Urban;
    VapourCloud cloud(ProductId::Propane, s);
    for (int i = 0; i < 30; ++i) {
        cloud.release(Vector3d(0, 0, 0), 10.0);  // a 10 kg/s leak for 30 s
        cloud.step(1.0);
    }
    const double before = cloud.mass();
    const double flammable = cloud.flammableMass();
    CHECK(flammable > 0);
    Eigen::Vector3d lo, hi;
    CHECK(cloud.flammableBounds(lo, hi));
    CongestedVolume block;
    block.lo = Vector3d(lo.x(), lo.y(), lo.z());
    block.hi = Vector3d(0.5 * (lo.x() + hi.x()), hi.y(), hi.z() + 5.0);
    block.level = Congestion::Medium;
    // Nothing happens to a flame far away.
    CHECK(!cloud.ignite(Vector3d(hi.x() + 50.0, 0, 0.5), 0.5, &block, 1).ignited);
    // Find a flammable point near the downwind edge and light it.
    Vector3d at(hi.x(), 0.5 * (lo.y() + hi.y()), lo.z() + 0.05);
    while (at.x() > lo.x() && !cloud.flammableAt(at)) at.x() -= 0.25;
    CHECK(cloud.flammableAt(at));
    const VapourCloud::FlashFire fire = cloud.ignite(at, 0.5, &block, 1);
    CHECK(fire.ignited);
    CHECK(fire.burntMass > 0.8 * flammable);
    CHECK_REL(before - cloud.mass(), fire.burntMass, 1e-6);
    CHECK(fire.duration > 0);
    CHECK(fire.explosions.size() == 1);
    const VapourCloud::Explosion& e = fire.explosions.front();
    CHECK(e.fuelMass > 0 && e.fuelMass <= flammable * 1.05);
    CHECK_REL(e.tntEquivalent, 1.8 * 0.03 * e.fuelMass * product(ProductId::Propane).heatOfCombustion / kTntEnergy,
              1e-9);
    CHECK(e.centre.x() <= block.hi.x() && e.centre.x() >= block.lo.x());
}

// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The game's fire physics against published curves, code tables and correlations of fire tests.
#include "TestHarness.h"

#include "Fire/FireCurves.h"
#include "Fire/FireMaterials.h"
#include "Fire/MemberHeating.h"

#include <cmath>
#include <cstdio>

using namespace dc::fire;

namespace {
double minutes(double m) { return 60.0 * m; }
}  // namespace

TEST(the_standard_fire_curve_matches_iso_834) {
    // ISO 834-1 / EN 1991-1-2 3.2.1, as tabulated: 842, 945, 1006 and 1049 C at 30, 60, 90 and 120 min.
    CHECK_NEAR(toC(iso834(minutes(30))), 842.0, 1.0);
    CHECK_NEAR(toC(iso834(minutes(60))), 945.0, 1.0);
    CHECK_NEAR(toC(iso834(minutes(90))), 1006.0, 1.0);
    CHECK_NEAR(toC(iso834(minutes(120))), 1049.0, 1.0);
    CHECK_NEAR(toC(iso834(0)), 20.0, 1e-9);
    // The hydrocarbon curve levels at 1100 C; the external curve at 680 C.
    CHECK_NEAR(toC(hydrocarbonCurve(minutes(120))), 1100.0, 1.0);
    CHECK_NEAR(toC(externalFireCurve(minutes(120))), 680.0, 1.0);
}

TEST(a_parametric_fire_with_gamma_1_follows_the_standard_curve) {
    // EN 1991-1-2 Annex A: Gamma = 1 (O / b = 0.04 / 1160) gives about the standard curve. Fuel enough to keep
    // heating for three hours (tmax = 0.2e-3 q_td / O).
    const ParametricFire p = parametricFire(100.0, 100.0, 4.0, 1.0, 1160.0, 800.0, minutes(20));
    CHECK_NEAR(p.gamma, 1.0, 1e-9);
    CHECK(!p.fuelControlled);
    for (double m : {5.0, 10.0, 30.0, 60.0, 120.0, 180.0}) {
        const double a = toC(parametricTemperature(p, minutes(m))), b = toC(iso834(minutes(m)));
        CHECK_REL(a, b, 0.04);
    }
}

TEST(a_parametric_fire_peaks_at_tmax_and_cools_at_the_codes_rate) {
    // An office (q_fd 420 x 0.8 MJ/m^2) 10 x 8 x 3 m, windows 8 m^2 1.5 m high, concrete linings (b = 1450).
    const double Af = 80.0, At = 2 * 80.0 + 2 * (10.0 + 8.0) * 3.0;
    const ParametricFire p = parametricFire(Af, At, 8.0, 1.5, 1450.0, 0.8 * 420.0, minutes(20));
    const double tmax = p.tmax * 3600.0;
    // Continuous at the peak, and the peak is the hottest point.
    CHECK_NEAR(parametricTemperature(p, tmax - 1.0), parametricTemperature(p, tmax + 1.0), 2.0);
    CHECK(parametricTemperature(p, tmax) > parametricTemperature(p, 0.8 * tmax));
    CHECK(parametricTemperature(p, tmax) > parametricTemperature(p, 1.2 * tmax));
    // Cooling (A.11), linear in fictitious time: with t*max <= 0.5 h, 625 K an hour of t*.
    const double rate = (parametricTemperature(p, tmax + 600.0) - parametricTemperature(p, tmax + 1200.0)) / 600.0;
    const double expect = (p.tStarMax <= 0.5 ? 625.0 : p.tStarMax < 2.0 ? 250.0 * (3.0 - p.tStarMax) : 250.0) * p.gamma / 3600.0;
    CHECK_REL(rate, expect, 1e-6);
    CHECK_NEAR(toC(parametricTemperature(p, 10.0 * tmax)), 20.0, 1e-9);
}

TEST(steel_reduction_factors_agree_with_the_critical_temperature) {
    // EN 1993-1-2 (4.22) is a fit to Table 3.1's k_y: a member loaded to mu0 of its cold capacity fails where
    // k_y = mu0. Table 4.1 gives 585 C for mu0 = 0.5 and 526 C for 0.7.
    CHECK_NEAR(steelCriticalTemperature(0.5), 585.0, 1.0);
    CHECK_NEAR(steelCriticalTemperature(0.7), 526.0, 1.0);
    for (double mu : {0.3, 0.4, 0.5, 0.6, 0.7, 0.8}) CHECK_NEAR(steelYieldFactor(steelCriticalTemperature(mu)), mu, 0.025);
    CHECK_NEAR(steelYieldFactor(400), 1.0, 1e-12);
    CHECK_NEAR(steelModulusFactor(600), 0.31, 1e-12);
    // The phase change's peak in specific heat, and the plateau of elongation through it.
    CHECK(steelSpecificHeat(735) > 4900.0);
    CHECK_NEAR(steelElongation(800), 0.011, 1e-12);
}

TEST(unprotected_steel_heats_as_en_1993_1_2_tabulates) {
    // A section of k_sh Am/V = 204 /m in the standard fire: 828 C at 30 min by EN 1993-1-2's table for unprotected
    // members (as read in a published worked example: dan.ct.upt.ro/fire/files/Examples.pdf). Convection 25 W/m^2 K,
    // eps_m 0.7 (EN 1991-1-2 3.2.1, EN 1993-1-2 2.2).
    SteelHeating h;
    h.sectionFactor = 204.0;
    double T = kAmbient, ast = kAmbient;
    for (double t = 0; t < minutes(30) - 1e-9; t += 5.0) T = heatSteel(T, h, gasExposure(iso834(t + 5.0), 25.0), 5.0, ast);
    std::printf("    steel 204 /m at 30 min: %.1f C (828 tabulated)\n", toC(T));
    CHECK_NEAR(toC(T), 828.0, 12.0);
    // A heavier section (50 /m) lags behind.
    SteelHeating heavy;
    heavy.sectionFactor = 50.0;
    double Th = kAmbient, ah = kAmbient;
    for (double t = 0; t < minutes(30) - 1e-9; t += 5.0) Th = heatSteel(Th, heavy, gasExposure(iso834(t + 5.0), 25.0), 5.0, ah);
    std::printf("    steel 50 /m at 30 min: %.1f C\n", toC(Th));
    CHECK(Th < T - 50.0);
}

TEST(protected_steel_is_held_below_its_critical_temperature_for_its_rating) {
    // Sprayed mineral fibre (0.12 W/m K, 300 kg/m^3, 1200 J/kg K) sized for 550 C at 90 min on Ap/V 150 /m.
    const double dp = protectionThickness(150.0, 0.12, 300.0, 1200.0, 90.0, 550.0);
    CHECK(dp > 0.005 && dp < 0.08);
    SteelHeating h{150.0, dp, 0.12, 300.0, 1200.0};
    double T = kAmbient, ast = kAmbient;
    for (double t = 0; t < minutes(90) - 1e-9; t += 10.0) T = heatSteel(T, h, gasExposure(iso834(t + 10.0), 25.0), 10.0, ast);
    CHECK_NEAR(toC(T), 550.0, 5.0);
    // Heavier sections need less; longer ratings more.
    CHECK(protectionThickness(80.0, 0.12, 300.0, 1200.0, 90.0, 550.0) < dp);
    CHECK(protectionThickness(150.0, 0.12, 300.0, 1200.0, 120.0, 550.0) > dp);
    std::printf("    protection for 150 /m, R90 at 550 C: %.1f mm\n", dp * 1e3);
}

TEST(a_concrete_slab_heats_as_en_1992_1_2_tables_assume) {
    // EN 1992-1-2 Table 5.8: a simply supported slab's minimum axis distance is 20, 30, 40, 55 and 65 mm for REI 60,
    // 90, 120, 180 and 240, tabulated for its bars reaching their critical temperature, 500 C (5.2(5)). Heated from
    // below by the standard fire (25 W/m^2 K, eps 0.7), siliceous aggregate, 1.5 % moisture, the lower conductivity.
    SolidSpec s;
    s.thickness = 0.2;
    s.backToAir = true;
    ThermalProfile slab(s);
    const double stops[5][2] = {{60, 0.020}, {90, 0.030}, {120, 0.040}, {180, 0.055}, {240, 0.065}};
    double t = 0;
    for (const auto& st : stops) {
        while (t < minutes(st[0]) - 1e-9) {
            slab.step(gasExposure(iso834(t + 5.0), 25.0), 5.0);
            t += 5.0;
        }
        const double c = toC(slab.at(st[1]));
        std::printf("    slab at %.0f mm after %.0f min: %.0f C\n", st[1] * 1e3, st[0], c);
        CHECK_NEAR(c, 500.0, 75.0);
    }
}

TEST(timber_chars_at_the_codes_rate_in_the_standard_fire) {
    // EN 1995-1-2: one-dimensional charring of softwood at 0.65 mm/min (Table 3.1), which Annex B's thermal
    // properties reproduce with the 300 C isotherm as the char line.
    SolidSpec s;
    s.kind = SolidKind::Timber;
    s.thickness = 0.1;
    s.dx = 0.001;
    s.density = 450.0;
    s.moisture = 0.12;
    s.emissivity = kTimberEmissivity;
    ThermalProfile wood(s);
    double t = 0;
    for (double m : {30.0, 60.0}) {
        while (t < minutes(m) - 1e-9) {
            wood.step(gasExposure(iso834(t + 2.0), 25.0), 2.0);
            t += 2.0;
        }
        const double d = wood.depthOf(fromC(kCharTemperature));
        std::printf("    char after %.0f min: %.1f mm (%.1f by 0.65 mm/min)\n", m, d * 1e3, 0.65 * m);
        CHECK_REL(d, charringRate1D() * minutes(m), 0.15);
    }
}

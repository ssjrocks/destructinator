// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The game's fire physics against published curves, code tables and correlations of fire tests.
#include "TestHarness.h"

#include "Fire/BuildingFire.h"
#include "Fire/FireCurves.h"
#include "Fire/FireMaterials.h"
#include "Fire/MemberHeating.h"
#include "Fire/ZoneFire.h"
#include "Structure/DynamicFrame.h"
#include "Structure/TowerDesigner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

using namespace dc::fire;

namespace {
double minutes(double m) { return 60.0 * m; }

// A concrete room (0.2 m walls, floor and ceiling) lx x ly x hz with one opening in its +x wall.
struct Room {
    ZoneFire f;
    int c = 0, w = 0;
};
Room room(double lx, double ly, double hz, double ww, double sill, double soffit, VentKind kind, const FuelSpec& fuel) {
    Room r;
    CompartmentSpec s;
    s.x1 = lx;
    s.y1 = ly;
    s.z1 = hz;
    s.fuel = fuel;
    r.c = r.f.addCompartment(s);
    VentSpec v;
    v.a = r.c;
    v.kind = kind;
    v.width = ww;
    v.sill = sill;
    v.soffit = soffit;
    v.x = lx;
    v.y = 0.5 * ly;
    r.w = r.f.addVent(v);
    return r;
}
// b = sqrt(rho c lambda) of the rooms' concrete at 20 C, as EN 1991-1-2 A(7) takes it.
double concreteB() { return std::sqrt(concreteDensity(20) * concreteSpecificHeat(20) * concreteConductivity(20)); }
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

// ---- Compartment fires ----

namespace {
// An office room (6 x 4 x 3 m, a 2.35 x 1.5 m window: opening factor 0.04) burning from a t-squared start to out.
struct OfficeRun {
    double peakT = 0, peakTime = 0, flashover = -1, breath = 0, out = -1;
    ZoneFire::Tally tally;
    ParametricFire par;
};
OfficeRun officeRun() {
    Room r = room(6, 4, 3, 2.35, 0.9, 2.4, VentKind::Open, fuelFor(Occupancy::Office));
    r.f.ignite(r.c, 3, 2);
    OfficeRun o;
    const double av = 2.35 * 1.5;
    for (double t = 0; t < minutes(150); t += 1.0) {
        r.f.step(1.0);
        const CompartmentState& s = r.f.state(r.c);
        if (s.upperT > o.peakT) {
            o.peakT = s.upperT;
            o.peakTime = r.f.time();
            o.breath = r.f.airIn(r.c) / (av * std::sqrt(1.5));
        }
        if (o.flashover < 0 && s.phase == FirePhase::Developed) o.flashover = r.f.time();
        if (o.out < 0 && s.phase == FirePhase::Out) o.out = r.f.time();
    }
    o.tally = r.f.tally();
    o.par = parametricFire(24, 108, av, 1.5, concreteB(), 0.8 * 420, minutes(20));
    return o;
}
}  // namespace

TEST(a_burning_office_follows_the_parametric_curve) {
    const OfficeRun o = officeRun();
    std::printf("    zone model: flashover %.1f min, peak %.0f C at %.1f min, out at %.1f min\n", o.flashover / 60,
                toC(o.peakT), o.peakTime / 60, o.out / 60);
    std::printf("    EN 1991-1-2 Annex A (b %.0f): peak %.0f C at %.1f min\n", o.par.b, o.par.thetaMax,
                o.par.tmax * 60);
    CHECK(o.flashover > 0);
    CHECK(o.out > o.peakTime);
    CHECK_NEAR(toC(o.peakT), o.par.thetaMax, 150.0);
    CHECK_NEAR(o.peakTime / 3600.0, o.par.tmax, 0.4 * o.par.tmax);
}

TEST(a_fully_involved_room_breathes_half_av_root_h) {
    // Kawagoe's and Rockett's analysis: air in, kg/s, about 0.5 Av sqrt(H) once the gas is well above 300 C.
    const OfficeRun o = officeRun();
    std::printf("    air in at the peak: %.3f Av sqrt(H) kg/s\n", o.breath);
    CHECK(o.breath > 0.40 && o.breath < 0.60);
}

TEST(fuel_given_off_is_burnt_inside_or_out_or_left) {
    const OfficeRun o = officeRun();
    const ZoneFire::Tally& t = o.tally;
    std::printf("    of %.0f MJ: %.0f inside, %.0f outside, %.0f unburnt\n", t.given / 1e6, t.inside / 1e6,
                t.outside / 1e6, t.unburnt / 1e6);
    CHECK_REL(t.inside + t.outside + t.unburnt, t.given, 1e-6);
    CHECK_REL(t.given, 0.8 * 420e6 * 24, 0.01);  // all the fire load
}

TEST(a_steady_fire_heats_its_smoke_layer_as_mqh_predicts) {
    // McCaffrey, Quintiere and Harkleroad (1981): dT = 6.85 (Q^2 / (Av sqrt(H) hk At))^(1/3), kW and m, hk =
    // sqrt(k rho c / t) before the walls are heated through. A 400 kW fire in a 4 x 4 x 2.4 m room with a door.
    FuelSpec fuel;
    fuel.loadDensity = 1e9;
    fuel.growthTime = 10;
    fuel.fireArea = 1.6;  // a 400 kW burner
    Room r = room(4, 4, 2.4, 0.8, 0, 2.0, VentKind::Open, fuel);
    r.f.ignite(r.c, 2, 2);
    for (double t = 0; t < minutes(10); t += 1.0) r.f.step(1.0);
    const double hk = std::sqrt(concreteConductivity(20) * concreteDensity(20) * concreteSpecificHeat(20) /
                                minutes(10)) / 1e3;
    const double At = 2 * 16 + 16 * 2.4 - 1.6, avh = 1.6 * std::sqrt(2.0);
    const double mqh = 6.85 * std::cbrt(400.0 * 400.0 / (avh * hk * At));
    const double dT = r.f.state(r.c).upperT - kAmbient;
    std::printf("    upper layer +%.0f K at 10 min, MQH +%.0f K; layer at %.2f m\n", dT, mqh,
                r.f.state(r.c).layerHeight);
    CHECK_REL(dT, mqh, 0.3);
}

TEST(a_room_flashes_over_within_the_correlations_heat_release) {
    // The heat release at flashover by Thomas (1981), 7.8 At + 378 Av sqrt(H) kW; by Babrauskas (1980), 750 Av
    // sqrt(H); and by McCaffrey, Quintiere and Harkleroad (1981), 610 (hk At Av sqrt(H))^0.5 with hk = sqrt(k rho c
    // / t). A fast fire in a 4 x 4 x 2.4 m concrete room with a door.
    Room r = room(4, 4, 2.4, 0.8, 0, 2.0, VentKind::Open, fuelFor(Occupancy::Shopping));
    r.f.ignite(r.c, 2, 2);
    double qfo = -1;
    for (double t = 0; t < minutes(30) && qfo < 0; t += 1.0) {
        const double q = r.f.state(r.c).pyrolysis;
        r.f.step(1.0);
        if (r.f.state(r.c).phase == FirePhase::Developed) qfo = q / 1e3;
    }
    const double At = 2 * 16 + 16 * 2.4 - 1.6, avh = 1.6 * std::sqrt(2.0);
    const double hk = std::sqrt(concreteConductivity(20) * concreteDensity(20) * concreteSpecificHeat(20) /
                                r.f.time()) / 1e3;
    const double thomas = 7.8 * At + 378 * avh, babrauskas = 750 * avh, mqh = 610 * std::sqrt(hk * At * avh);
    std::printf("    flashover at %.0f kW (%.1f min); Thomas %.0f, Babrauskas %.0f, MQH %.0f kW\n", qfo,
                r.f.time() / 60, thomas, babrauskas, mqh);
    CHECK(qfo > 0.75 * std::min({thomas, babrauskas, mqh}) && qfo < 1.25 * std::max({thomas, babrauskas, mqh}));
}

TEST(window_glass_falls_out_in_a_hot_layer) {
    // Single panes fell out with the gas at 450-600 C (Hassani, Shields and Silcock 1994/95). The window is wholly
    // in the smoke layer when that is past 500 C, whose gas then stands against it.
    Room r = room(4, 4, 2.4, 0.8, 0, 2.0, VentKind::Open, fuelFor(Occupancy::Dwelling));
    VentSpec w;
    w.a = r.c;
    w.kind = VentKind::Window;
    w.width = 1.2;
    w.sill = 0.9;
    w.soffit = 2.1;
    w.x = 2;
    w.y = 4;
    w.nx = 0;
    w.ny = 1;
    const int wi = r.f.addVent(w);
    r.f.ignite(r.c, 2, 2);
    double gas = -1, before = kAmbient;
    for (double t = 0; t < minutes(40) && gas < 0; t += 1.0) {
        before = r.f.state(r.c).upperT;
        r.f.step(1.0);
        if (r.f.vent(wi).open) gas = std::max(before, r.f.state(r.c).upperT);
    }
    std::printf("    the pane fell out with the gas at %.0f C\n", toC(gas));
    CHECK(gas > fromC(450) && gas < fromC(650));
}

TEST(fire_spreads_through_a_doorway_after_flashover) {
    ZoneFire f;
    CompartmentSpec s;
    s.x1 = 4;
    s.y1 = 4;
    s.z1 = 2.4;
    s.fuel = fuelFor(Occupancy::Dwelling);
    const int a = f.addCompartment(s);
    s.x0 = 4;
    s.x1 = 8;
    const int b = f.addCompartment(s);
    VentSpec v;
    v.a = a;
    v.b = kOutside;
    v.width = 1.5;
    v.sill = 0.9;
    v.soffit = 2.1;
    v.x = 2;
    v.y = 0;
    v.nx = 0;
    v.ny = -1;
    f.addVent(v);
    v.a = b;
    v.x = 6;
    f.addVent(v);
    VentSpec d;
    d.a = a;
    d.b = b;
    d.width = 0.9;
    d.sill = 0;
    d.soffit = 2.0;
    d.x = 4;
    d.y = 2;
    f.addVent(d);
    f.ignite(a, 1, 2);
    double fa = -1;
    for (double t = 0; t < minutes(60); t += 1.0) {
        f.step(1.0);
        if (fa < 0 && f.state(a).phase == FirePhase::Developed) fa = f.time();
        if (f.state(b).phase != FirePhase::None) break;
    }
    std::printf("    room A flashed over at %.1f min, room B caught at %.1f min\n", fa / 60,
                f.state(b).ignitionTime / 60);
    CHECK(fa > 0);
    CHECK(f.state(b).ignitionTime > fa);
}

TEST(fire_climbs_the_facade_window_to_window) {
    // Two flats, one over the other, windows in line; the lower one's is broken. Its flames break the glass above
    // and light the room behind it.
    ZoneFire f;
    CompartmentSpec s;
    s.x1 = 4;
    s.y1 = 4;
    s.z1 = 2.6;
    s.fuel = fuelFor(Occupancy::Dwelling);
    const int lo = f.addCompartment(s);
    s.z0 = 2.9;
    s.z1 = 5.5;
    const int up = f.addCompartment(s);
    VentSpec v;
    v.a = lo;
    v.kind = VentKind::Open;
    v.width = 1.5;
    v.sill = 0.9;
    v.soffit = 2.4;
    v.x = 4;
    v.y = 2;
    f.addVent(v);
    v.a = up;
    v.kind = VentKind::Window;
    v.sill = 3.8;
    v.soffit = 5.3;
    const int wu = f.addVent(v);
    f.ignite(lo, 2, 2);
    double broke = -1;
    for (double t = 0; t < minutes(90); t += 1.0) {
        f.step(1.0);
        if (broke < 0 && f.vent(wu).open) broke = f.time();
        if (f.state(up).phase != FirePhase::None) break;
    }
    std::printf("    the window above broke at %.1f min, the flat above caught at %.1f min\n", broke / 60,
                f.state(up).ignitionTime / 60);
    CHECK(broke > 0);
    CHECK(f.state(up).ignitionTime > broke);
}

TEST(flames_out_of_a_window_stand_off_the_wall_as_en_1991_1_2_shapes_them) {
    // Annex B.4.1, a wall above the window: two thirds of its height deep, the axis a third of its height out, or for one
    // taller than 1.25 of its width 0.3 h (h / w)^0.54. No flames, no shape.
    for (const double width : {1.5, 0.75}) {
        ZoneFire f;
        CompartmentSpec s;
        s.x1 = 4;
        s.y1 = 4;
        s.z1 = 2.6;
        s.fuel = fuelFor(Occupancy::Dwelling);
        const int room = f.addCompartment(s);
        VentSpec v;
        v.a = room;
        v.kind = VentKind::Open;
        v.width = width;
        v.sill = 0.9;
        v.soffit = 2.4;
        v.x = 4;
        v.y = 2;
        const int w = f.addVent(v);
        f.step(1.0);
        CHECK(f.vent(w).flameOut == 0 && f.vent(w).flameDepth == 0);
        f.ignite(room, 2, 2);
        for (double t = 0; t < minutes(60) && f.vent(w).flameLength <= 0; t += 1.0) f.step(1.0);
        std::printf("    %.2f m wide: flames %.2f m up at %.1f min, %.2f m out, %.2f m deep\n", width, f.vent(w).flameLength, f.time() / 60,
                    f.vent(w).flameOut, f.vent(w).flameDepth);
        CHECK(f.vent(w).flameLength > 0);
        CHECK_REL(f.vent(w).flameDepth, 1.0, 1e-9);
        CHECK_REL(f.vent(w).flameOut, width > 1 ? 0.5 : 0.45 * std::pow(2.0, 0.54), 1e-9);
    }
}

TEST(a_floor_of_bays_steps_fast_enough_for_the_game) {
    // Four storeys of 4 x 4 bays (8 x 8 m, open plan, windows all round): 64 compartments, a fire in one corner.
    ZoneFire f;
    int id[4][4][4];
    for (int k = 0; k < 4; ++k)
        for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i) {
                CompartmentSpec s;
                s.x0 = 8 * i;
                s.x1 = s.x0 + 8;
                s.y0 = 8 * j;
                s.y1 = s.y0 + 8;
                s.z0 = 3.5 * k;
                s.z1 = s.z0 + 3.2;
                s.wallArea = 0;
                id[k][j][i] = f.addCompartment(s);
            }
    for (int k = 0; k < 4; ++k)
        for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i) {
                VentSpec v;
                v.a = id[k][j][i];
                v.sill = 3.5 * k;
                v.soffit = v.sill + 2.7;  // under the beams
                v.width = 8;
                v.continuousFuel = true;  // open plan
                if (i < 3) {
                    v.b = id[k][j][i + 1];
                    v.x = 8 * (i + 1);
                    v.y = 8 * j + 4;
                    v.nx = 1;
                    v.ny = 0;
                    f.addVent(v);
                }
                if (j < 3) {
                    v.b = id[k][j + 1][i];
                    v.x = 8 * i + 4;
                    v.y = 8 * (j + 1);
                    v.nx = 0;
                    v.ny = 1;
                    f.addVent(v);
                }
                VentSpec w;
                w.a = v.a;
                w.kind = VentKind::Window;
                w.width = 6;
                w.sill = 3.5 * k + 0.9;
                w.soffit = 3.5 * k + 2.8;
                if (i == 0 || i == 3) {
                    w.x = i == 0 ? 0 : 32;
                    w.y = 8 * j + 4;
                    w.nx = i == 0 ? -1 : 1;
                    w.ny = 0;
                    f.addVent(w);
                }
                if (j == 0 || j == 3) {
                    w.x = 8 * i + 4;
                    w.y = j == 0 ? 0 : 32;
                    w.nx = 0;
                    w.ny = j == 0 ? -1 : 1;
                    f.addVent(w);
                }
            }
    f.ignite(id[0][0][0], 2, 2);
    const auto t0 = std::chrono::steady_clock::now();
    int maxIt = 0;
    for (double t = 0; t < minutes(60); t += 1.0) {
        f.step(1.0);
        maxIt = std::max(maxIt, f.lastIterations());
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    int burning = 0;
    for (int c = 0; c < f.compartmentCount(); ++c) burning += f.state(c).phase != FirePhase::None;
    std::printf("    %.3f ms per fire second; %d of %d bays caught in an hour; Newton up to %d\n", ms / 3600, burning,
                f.compartmentCount(), maxIt);
    CHECK(burning > 1);
    CHECK(ms / 3600 < 2.0);
}


// ---- A building on fire ----

namespace {
dc::structure::Tower smallSteelTower() {
    dc::structure::TowerSpec spec;
    spec.baysX = 2, spec.baysY = 2, spec.floors = 3;
    return dc::structure::designSteelTower(spec);
}
}  // namespace

TEST(a_frame_is_laid_out_in_a_compartment_per_bay_and_storey) {
    const auto t = smallSteelTower();
    BuildingFire b(t.model, fireSpecFor(t.model));
    CHECK(b.spec().use == Occupancy::Office);
    CHECK(b.zones().compartmentCount() == 12);
    // Open plan: four openings between the bays of each storey, a window in each outside wall of each bay.
    int open = 0, windows = 0;
    for (int v = 0; v < b.zones().ventCount(); ++v) {
        open += b.zones().ventSpec(v).kind == VentKind::Open;
        windows += b.zones().ventSpec(v).kind == VentKind::Window;
    }
    CHECK(open == 12);
    CHECK(windows == 24);
    const int c = b.compartmentAt({4.5, 4.5, 0.5});
    CHECK(c >= 0 && b.storeyOf(c) == 0);
    CHECK(b.compartmentAt({4.5, 4.5, 4.5}) != c && b.storeyOf(b.compartmentAt({4.5, 4.5, 4.5})) == 1);
    CHECK(b.compartmentAt({-1, 4.5, 0.5}) < 0 && b.compartmentAt({4.5, 4.5, 12.5}) < 0);
    int under = 0;
    for (std::size_t p = 0; p < t.model.panels.size(); ++p) under += b.panelBelow(p) == c;
    CHECK(under == 1);
}

namespace {
struct FloorFire {
    double steelT = kAmbient, yieldAt = -1, failAt = -1, rotation = 0;
    const char* how = "";
};
// A fire lit through a window in a corner bay of the first storey of a three-storey, two-by-two-bay steel frame
// (9 m spans, 4 m storeys). Fire time goes in steps of 1 s; every 30 s of it the frame gets 0.25 s of its own time
// (in five pieces, each looked at): the fire is slow next to the frame's dynamics.
FloorFire burnFloor(bool protectedSteel, Occupancy use) {
    using namespace dc::structure;
    const Tower t = smallSteelTower();
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.massDamping = 5;  // quasi-static: settled within a second
    DynamicFrame f(t.model, ds);
    f.advance(2.0);
    BuildingFireSpec spec = fireSpecFor(t.model);
    spec.use = use;
    BuildingFire b(t.model, spec);
    b.setProtection(protectedSteel);
    CHECK(b.ignite({1.5, 4.5, 0.5}, true));  // thrown in through the window
    const int c = b.compartmentAt({4.5, 4.5, 0.5});
    std::vector<std::uint32_t> beams;
    for (std::uint32_t i : t.beams) {
        const auto& m = t.model.members[i];
        const Eigen::Vector3d mid = 0.5 * (t.model.nodes[m.n0].pos + t.model.nodes[m.n1].pos);
        if (std::abs(mid.z() - 4.0) < 0.5 && mid.x() < 9.1 && mid.y() < 9.1) beams.push_back(i);
    }
    CHECK(beams.size() == 4);
    std::size_t panel = 0;
    for (std::size_t p = 0; p < t.model.panels.size(); ++p)
        if (b.panelBelow(p) == c) panel = p;
    FloorFire r;
    for (int s = 1; s <= 90 * 60 && r.failAt < 0; ++s) {
        b.step(1.0);
        for (std::uint32_t i : beams) r.steelT = std::max(r.steelT, b.memberTemperature(i));
        if (s % 30) continue;
        b.apply(f);
        for (int k = 0; k < 5 && r.failAt < 0; ++k) {
            f.advance(0.05);
            for (std::uint32_t i : beams) {
                const auto& m = f.member(i);
                if (m.failed) {
                    r.failAt = s, r.how = toString(m.failure);
                    break;
                }
                for (const auto& hg : m.hinge) {
                    r.rotation = std::max({r.rotation, std::abs(hg.y), std::abs(hg.z)});
                    if (hg.yielding && r.yieldAt < 0) r.yieldAt = s;
                }
            }
            if (r.failAt < 0 && !f.panelActive(panel)) r.failAt = s, r.how = "the floor fell";
        }
    }
    return r;
}
}  // namespace

TEST(a_fire_brings_down_a_floor_on_bare_steel_and_not_on_protected) {
    // A shop floor (EN 1991-1-2 Table E.4 and E.5: fast growth, 250 kW/m^2): bare beams pass 650 C and the floor
    // goes; sprayed to R90 (550 C) they hold. An office's lighter load burns out in each bay as the fire travels
    // across the floor, its steel just reaching EN 1993-1-2's critical temperature (about 585 C at a load ratio of
    // 0.5): it yields there and holds (no tensile membrane action here, which held Cardington's floors far hotter).
    const FloorFire bare = burnFloor(false, Occupancy::Shopping), coated = burnFloor(true, Occupancy::Shopping);
    const FloorFire office = burnFloor(false, Occupancy::Office);
    auto show = [](const char* what, const FloorFire& r) {
        std::printf("    %s: steel %.0f C; yielding at %.1f min, hinges to %.0f mrad; failed at %.1f min (%s)\n", what,
                    toC(r.steelT), r.yieldAt / 60, 1e3 * r.rotation, r.failAt / 60, r.how);
    };
    show("shop, bare     ", bare);
    show("shop, protected", coated);
    show("office, bare   ", office);
    CHECK(bare.steelT > fromC(650));
    CHECK(bare.yieldAt > 0 && bare.failAt >= bare.yieldAt);
    CHECK(coated.steelT < fromC(550) && coated.failAt < 0);
    CHECK(office.steelT > fromC(500));
}

TEST(heat_from_outside_the_rooms_heats_a_member_as_en_1993_does) {
    // A pool fire's exposure on a bare ground-storey column (fuel's AddExposure), held a second at a time: the
    // building heats it exactly as heatSteel does in the members' 5 s steps.
    const auto t = smallSteelTower();
    BuildingFire b(t.model, fireSpecFor(t.model));
    b.setProtection(false);
    const std::uint32_t col = t.columns[0];
    const Exposure e = gasExposure(fromC(850), 50.0, 0.9);
    SteelHeating h;
    h.sectionFactor = steelSectionFactor(t.model.sections[t.model.members[col].section], false);
    double T = kAmbient, ast = kAmbient;
    for (int s = 1; s <= 600; ++s) {
        b.addExposure(col, e, 1.0);
        b.step(1.0);
        if (s % 5 == 0) T = heatSteel(T, h, e, 5.0, ast);
    }
    std::printf("    column %.0f C, EN 1993-1-2 %.0f C\n", toC(b.memberTemperature(col)), toC(T));
    CHECK_NEAR(b.memberTemperature(col), T, 0.01);
    CHECK(b.memberTemperature(t.columns.back()) < kAmbient + 0.5);  // nothing else
}

namespace {
// An office (6 x 4 x 3 m) shut but for a window in its y = 4 wall, a fire outside standing against that window.
struct OutsideRun {
    double opened = -1, lit = -1, flashover = -1;
};
OutsideRun burnFromOutside(const Exposure& e, double until) {
    Room r = room(6, 4, 3, 0.05, 2.8, 2.9, VentKind::Open, fuelFor(Occupancy::Office));  // a slot: the room's leaks
    VentSpec w;
    w.a = r.c;
    w.kind = VentKind::Window;
    w.width = 2.0, w.sill = 0.9, w.soffit = 2.4;
    w.x = 3, w.y = 4, w.nx = 0, w.ny = 1;
    const int wi = r.f.addVent(w);
    r.f.setOutsideFire(wi, e);
    OutsideRun o;
    for (double t = 0; t < until; t += 1.0) {
        r.f.step(1.0);
        if (o.opened < 0 && r.f.vent(wi).open) o.opened = r.f.time();
        const FirePhase ph = r.f.state(r.c).phase;
        if (o.lit < 0 && ph != FirePhase::None) o.lit = r.f.time();
        if (o.flashover < 0 && ph == FirePhase::Developed) o.flashover = r.f.time();
    }
    return o;
}
}  // namespace

TEST(a_fire_outside_a_window_breaks_it_and_lights_the_room) {
    // A burning pool or car against the wall: its flames at the window (EN 1991-1-2 Annex C gas, 800 C) and about
    // 100 kW/m^2 on the glass. The pane falls out, the flames light the desks behind it, and their hot gas, coming in
    // at the top of the window as it does up a facade, fills the room: it goes one zone within minutes.
    const OutsideRun o = burnFromOutside({fromC(800), 25.0, 100e3}, minutes(30));
    std::printf("    flames at the window: the pane fell out at %.1f min, the room lit at %.1f, flashed over at %.1f\n",
                o.opened / 60, o.lit / 60, o.flashover / 60);
    CHECK(o.opened > 0 && o.opened < minutes(3));
    CHECK(o.lit >= o.opened && o.lit < minutes(6));
    CHECK(o.flashover > o.lit && o.flashover < minutes(25));
    // Radiation alone, 8 kW/m^2 (a fire some metres off): below wood's critical flux for piloted ignition (about
    // 12 kW/m^2, Babrauskas, Ignition Handbook), and there is no flame to pilot it: the room stays unlit.
    const OutsideRun far = burnFromOutside({kAmbient, 10.0, 8e3 + kSigma * std::pow(kAmbient, 4)}, minutes(30));
    std::printf("    8 kW/m^2 from afar: pane %s, room %s\n", far.opened > 0 ? "out" : "held", far.lit > 0 ? "lit" : "unlit");
    CHECK(far.lit < 0);
}

TEST(a_blast_breaks_windows_by_its_overpressure) {
    const auto t = smallSteelTower();
    // Side-on overpressure against Clancey's glass damage (1 kPa the weakest panes, 6.9 kPa nearly all), off the
    // middle of the y = 0 facade at the first floor's height.
    auto broken = [&](double off, double kg) {
        BuildingFire b(t.model, fireSpecFor(t.model));
        return b.blast({9.0, -off, 4.0}, kg);
    };
    const int near = broken(5, 100), mid = broken(40, 10), far = broken(400, 1);
    std::printf("    windows broken (of 24): 100 kg at 5 m %d, 10 kg at 40 m %d, 1 kg at 400 m %d\n", near, mid, far);
    CHECK(near >= 20);
    CHECK(mid > 0 && mid < near);
    CHECK(far == 0);
}

TEST(a_line_through_a_window_finds_it_and_breaks_it) {
    const auto t = smallSteelTower();
    BuildingFire b(t.model, fireSpecFor(t.model));
    const ZoneFire& z = b.zones();
    // A window of the y = 0 facade: a line from 1 m outside to 1 m inside through its middle crosses it, at half way.
    int w = -1;
    for (int v = 0; v < z.ventCount() && w < 0; ++v)
        if (!z.isLeak(v) && z.ventSpec(v).kind == VentKind::Window && z.ventSpec(v).ny < -0.5) w = v;
    CHECK(w >= 0);
    if (w < 0) return;
    const VentSpec& s = z.ventSpec(w);
    const double mz = 0.5 * (s.sill + s.soffit);
    double at = -1;
    const Eigen::Vector3d out(s.x, s.y - 1.0, mz), in(s.x, s.y + 1.0, mz);
    CHECK(b.windowOn(out, in, &at) == w);
    CHECK(std::abs(at - 0.5) < 1e-9);
    CHECK(b.windowOn(in, out) == w);  // from inside too
    // Below the sill, and short of the glass, it meets none.
    CHECK(b.windowOn({s.x, s.y - 1.0, s.sill - 0.2}, {s.x, s.y + 1.0, s.sill - 0.2}) < 0);
    CHECK(b.windowOn(out, {s.x, s.y - 0.1, mz}) < 0);
    CHECK(!z.ventOpen(w));
    CHECK(b.breakWindow(w));
    CHECK(z.ventOpen(w));
    CHECK(!b.breakWindow(w));
    std::printf("    window %d of %d: %.1f m wide, sill %.1f m, head %.1f m\n", w, z.ventCount(), s.width, s.sill, s.soffit);
}

TEST(heat_put_into_a_steel_member_raises_it_by_its_specific_heat) {
    const auto t = smallSteelTower();
    BuildingFire b(t.model, fireSpecFor(t.model));
    std::uint32_t s = 0;
    while (s < b.memberCount() && b.isTimber(s)) ++s;  // (the tower is all steel; the first member)
    // 1 MJ into 5 kg of steel: 200 kJ/kg, about 400 K from 20 C at EN 1993-1-2's 440-560 J/kg K.
    const double T = b.addHeat(s, 1e6, 5.0) - 273.15;
    double back = 0;  // the heat that temperature took, integrated back
    for (double c = 20.0; c < T; c += 0.5) back += 0.5 * steelSpecificHeat(c + 0.25);
    std::printf("    1 MJ into 5 kg: %.0f C, %.0f kJ/kg integrated back; strength %.2f\n", T, back / 1e3,
                b.memberFire(s).strength);
    CHECK(T > 350 && T < 500);
    CHECK(std::abs(back - 200e3) < 3e3);
    CHECK(b.memberHeated(s));
    // Far more melts it, and it goes no hotter.
    CHECK(std::abs(b.addHeat(s, 1e9, 5.0) - (273.15 + 1500.0)) < 1e-9);
    CHECK(b.memberFire(s).strength < 0.05);
}

TEST(a_hot_spot_weakens_a_member_but_only_its_length_expands_and_it_cools_along_it) {
    const auto t = smallSteelTower();
    BuildingFire b(t.model, fireSpecFor(t.model));
    b.setProtection(false);
    // A ground-floor column: 0.3 m of it taken to about 600 C.
    std::uint32_t c = 0;
    while (t.model.members[c].role != dc::structure::MemberRole::Column) ++c;
    const auto& mem = t.model.members[c];
    const auto& sec = t.model.sections[mem.section];
    const double L = (t.model.nodes[mem.n0].pos - t.model.nodes[mem.n1].pos).norm(), mass = 7850 * sec.A * 0.3;
    double T = 293.15;
    while (T < 273.15 + 600) T = b.addHeat(c, 1e4, mass);
    CHECK_NEAR(b.hotSpotShare(c), 0.3 / L, 1e-9);
    const MemberFire f = b.memberFire(c), whole = steelFire(T);
    std::printf("    %.1f of %.1f m at %.0f C: strength %.2f, stiffness %.2f (the whole of it so hot %.2f), %.2f mm longer (%.1f)\n",
                0.3, L, T - 273.15, f.strength, f.stiffness, whole.stiffness, 1e3 * L * f.thermalStrain, 1e3 * L * whole.thermalStrain);
    CHECK_NEAR(f.strength, whole.strength, 1e-12);
    CHECK(f.stiffness > whole.stiffness + 0.3);
    CHECK_NEAR(f.thermalStrain, whole.thermalStrain * 0.3 / L, 1e-9);
    // Left alone it cools, slower than it would to the room alone is impossible: it also warms the rest of the column.
    double lone = T, ast = T;
    SteelHeating bare;
    bare.sectionFactor = steelSectionFactor(sec, false);
    for (int s = 0; s < 600; ++s) b.step(1.0);
    for (int s = 0; s < 120; ++s) lone = heatSteel(lone, bare, ambientExposure(), 5.0, ast);
    std::printf("    10 min on: %.0f C, %.0f C if it lost nothing along the column; strength %.2f\n", b.memberTemperature(c) - 273.15,
                lone - 273.15, b.memberFire(c).strength);
    CHECK(b.memberTemperature(c) < lone - 5);
    CHECK(b.memberTemperature(c) > 293.15 + 20);
    CHECK(b.memberFire(c).strength > f.strength + 0.2);
    // In the end one temperature again, near the room's.
    for (int s = 0; s < 4 * 3600; ++s) b.step(1.0);
    CHECK(b.hotSpotShare(c) == 0);
    CHECK(b.memberTemperature(c) < 293.15 + 10);
}

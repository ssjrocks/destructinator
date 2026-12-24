// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fire/FireMaterials.h"
#include "Fire/FireTools.h"
#include "Structure/TowerDesigner.h"
#include "TestHarness.h"

#include <cmath>
#include <cstdio>

using namespace dc::fire;
using dc::structure::Section;
using dc::structure::SectionShape;

namespace {
Section plates(SectionShape shape, double depth, double width, double web, double flange) {
    Section s;
    s.shape = shape, s.depth = depth, s.width = width, s.web = web, s.flange = flange;
    s.A = shape == SectionShape::I ? 2 * width * flange + (depth - 2 * flange) * web
                                   : 2 * width * flange + 2 * (depth - 2 * flange) * web;
    return s;
}
}  // namespace

TEST(a_flamethrowers_stream_carries_as_far_as_the_real_one) {
    // The US M2: its fuel leaves at about 25 m/s and burns 20 m out in use, 40 m at most.
    const double level = jetReach(25, 1.5, 0), up = jetReach(25, 1.5, 10 * M_PI / 180);
    double most = 0;
    for (int d = 0; d <= 60; ++d) most = std::max(most, jetReach(25, 1.5, d * M_PI / 180));
    const double light = jetReach(15, 1.5, 10 * M_PI / 180);
    std::printf("    25 m/s from 1.5 m: %.1f m level, %.1f m at 10 deg up, %.1f m at most; 15 m/s: %.1f m at 10 deg\n", level, up, most, light);
    CHECK(level > 10 && level < 15);
    CHECK(up > 15 && up < 25);
    CHECK(most > 30 && most < 45);
    CHECK(light > 7 && light < 15);
    // Without drag it would be the parabola's (the step is exact for a constant acceleration); drag shortens it.
    CHECK(level < 25 * std::sqrt(2 * 1.5 / 9.80665));
}

TEST(burning_fuel_on_bare_steel_heats_it_several_degrees_a_second) {
    const Exposure e = jetExposure();
    CHECK(std::abs(e.qInc - 104e3) < 1e3);
    // An I-section of about 150 m^2 a m^3: in 7 s, the time a full tank burns, 40-60 K.
    SteelHeating h;
    h.sectionFactor = 150;
    double T = 293.15, ast = T;
    for (int s = 0; s < 7; ++s) T = heatSteel(T, h, e, 1.0, ast);
    std::printf("    7 s: %.0f C\n", T - 273.15);
    CHECK(T - 293.15 > 30 && T - 293.15 < 70);
}

TEST(a_small_thermite_charge_goes_through_half_an_inch_of_steel) {
    // The AN-M14 grenade: 0.75 kg of filling, 40 s, burns through 1/2" (12.7 mm) of steel plate.
    CHECK_NEAR(thermiteBurnTime(0.75), 40, 1e-9);
    const Section box = plates(SectionShape::Box, 0.4, 0.4, 0.0127, 0.0127);
    const ThermiteCut c = thermiteCut(box, true, 0.75);
    std::printf("    0.75 kg: a %.1f cm hole through %.1f mm, %.1f cm^2 of section\n", 100 * c.hole, 1e3 * c.plate, 1e4 * c.area);
    CHECK_NEAR(c.plate, 0.0127, 1e-12);
    CHECK(c.hole > 0.06 && c.hole < 0.09);
    // The steel melted is worth the share of its heat that cuts.
    CHECK_NEAR(c.hole * c.hole * c.plate * kSteelDensity * kSteelMeltHeat, kThermiteCuts * kThermiteHeat * 0.75, 1.0);
}

TEST(thermite_cuts_light_members_and_only_holes_heavy_ones) {
    // 2 kg on a 300 x 300 x 16 mm box column: a tenth of it gone, and a warm length.
    const Section column = plates(SectionShape::Box, 0.3, 0.3, 0.016, 0.016);
    const double lost = thermiteCut(column, true, 2).area / column.A;
    // 5 kg on the top flange of a light beam: all the flange's width.
    const Section beam = plates(SectionShape::I, 0.4, 0.18, 0.0086, 0.0135);
    const ThermiteCut top = thermiteCut(beam, true, 5), side = thermiteCut(beam, false, 5);
    std::printf("    2 kg on the box column: %.1f %% gone; 5 kg on the beam: %.1f %% on its flange (%.0f cm across), %.1f %% on its web\n",
                100 * lost, 100 * top.area / beam.A, 100 * top.hole, 100 * side.area / beam.A);
    CHECK(lost > 0.07 && lost < 0.13);
    CHECK_NEAR(top.hole, 0.18, 1e-12);
    CHECK_NEAR(top.plate, 0.0135, 1e-12);
    CHECK_NEAR(side.plate, 0.0086, 1e-12);
    CHECK(side.hole <= 0.4 - 2 * 0.0135 + 1e-12);
    // More of it melts more, never less.
    double last = 0;
    for (double kg = 0; kg <= 5; kg += 0.25) {
        const double a = thermiteCut(column, false, kg).area;
        CHECK(a >= last);
        last = a;
    }
    CHECK(thermiteCut(column, true, 0).area == 0);
}

// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// The light of hot soot (Effects/Blackbody.h) against the old definition of the candela and the colours of a black body.
#include "TestHarness.h"

#include "Effects/Blackbody.h"

#include <cstdio>

using dc::effects::blackbody;

TEST(a_black_body_is_as_bright_as_the_old_candela_says) {
    // 1948-1979: the candela was a sixtieth of the luminance of a square centimetre of platinum freezing (2042 K).
    const auto g = blackbody(2042);
    std::printf("    2042 K: %.4g cd/m^2 (60 cd/cm^2 = 6e5), %.2f lm/W\n", g.luminance, g.efficacy);
    CHECK_REL(g.luminance, 6.0e5, 0.02);
    // A flame's soot: dull at its time-averaged 1100-1200 K, bright in its 1500-1600 K pockets.
    for (double t : {1000.0, 1200.0, 1400.0, 1600.0, 1800.0}) {
        const auto f = blackbody(t);
        std::printf("    %4.0f K: %9.4g cd/m^2, colour %.3f %.3f %.3f\n", t, f.luminance, f.colour.x(), f.colour.y(), f.colour.z());
    }
    CHECK(blackbody(1600).luminance > 100 * blackbody(1200).luminance);
}

TEST(a_black_body_s_colour_runs_from_red_to_white) {
    const auto red = blackbody(1100).colour, orange = blackbody(1500).colour, white = blackbody(6500).colour;
    CHECK(red.x() > red.y() && red.y() >= red.z() && red.z() >= 0);
    CHECK(orange.y() / orange.x() > red.y() / red.x());  // yellower as it heats
    for (int i = 0; i < 3; ++i) CHECK_NEAR(white[i], 1.0, 0.15);
    // Its luminance stays 1 when pulled into the gamut (to the rounding of the Rec.709 matrix).
    CHECK_NEAR(0.2126 * red.x() + 0.7152 * red.y() + 0.0722 * red.z(), 1.0, 1e-3);
}

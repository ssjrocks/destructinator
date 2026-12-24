// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The light of hot soot (docs/effects.md, "Flames"): a black body's luminance and colour by temperature, from
// Planck's law weighed by the CIE 1931 2-degree colour matching functions (Wyman, Sloan & Shirley's multi-lobe fit,
// JCGT 2(2), 2013) and 683 lm/W. A flame's soot radiates as a grey body near enough, so its luminance is this times
// its emissivity. The flame material (tools/editor/make_effects.py) holds the same table.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

namespace dc::effects {

struct Glow {
    double luminance = 0;  // cd/m^2, emissivity 1
    // In linear Rec.709 (sRGB) primaries, scaled to a luminance (0.2126 R + 0.7152 G + 0.0722 B) of 1; a black body
    // under 4000 K is outside that gamut (it wants negative blue), so it is pulled toward grey of the same luminance
    // until no part is negative.
    Eigen::Vector3d colour = Eigen::Vector3d::Ones();
    double efficacy = 0;  // lm per W of the radiation (luminance x pi over sigma T^4)
};

DC_API Glow blackbody(double kelvin);

}  // namespace dc::effects

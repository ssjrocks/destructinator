// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Effects/Blackbody.h"

#include <algorithm>
#include <cmath>

namespace dc::effects {

namespace {
double lobe(double l, double mu, double s1, double s2) {
    const double s = l < mu ? s1 : s2;
    return std::exp(-0.5 * (l - mu) * (l - mu) / (s * s));
}
}  // namespace

Glow blackbody(double kelvin) {
    Glow g;
    if (kelvin < 300) return g;
    constexpr double h = 6.62607015e-34, c = 2.99792458e8, k = 1.380649e-23, sigma = 5.670374419e-8;
    double x = 0, y = 0, z = 0;
    for (int nm = 360; nm <= 830; ++nm) {
        const double l = nm * 1e-9;
        // W / (m^2 sr) in this nanometre.
        const double b = 2 * h * c * c / std::pow(l, 5) / std::expm1(h * c / (l * k * kelvin)) * 1e-9;
        x += b * (1.056 * lobe(nm, 599.8, 37.9, 31.0) + 0.362 * lobe(nm, 442.0, 16.0, 26.7) - 0.065 * lobe(nm, 501.1, 20.4, 26.2));
        y += b * (0.821 * lobe(nm, 568.8, 46.9, 40.5) + 0.286 * lobe(nm, 530.9, 16.3, 31.1));
        z += b * (1.217 * lobe(nm, 437.0, 11.8, 36.0) + 0.681 * lobe(nm, 459.0, 26.0, 13.8));
    }
    g.luminance = 683 * y;
    g.efficacy = g.luminance * 3.14159265358979323846 / (sigma * std::pow(kelvin, 4));
    if (y <= 0) return g;
    Eigen::Vector3d rgb(3.2406 * x - 1.5372 * y - 0.4986 * z, -0.9689 * x + 1.8758 * y + 0.0415 * z,
                        0.0557 * x - 0.2040 * y + 1.0570 * z);
    rgb /= y;
    double t = 0;  // toward grey (1, 1, 1), which has the same luminance
    for (int i = 0; i < 3; ++i)
        if (rgb[i] < 0) t = std::max(t, -rgb[i] / (1 - rgb[i]));
    g.colour = rgb + t * (Eigen::Vector3d::Ones() - rgb);
    return g;
}

}  // namespace dc::effects

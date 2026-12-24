// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// A fire's smoke plume (Effects/Plume.h): against Morton, Taylor & Turner's plume in still air and Briggs's bent-over
// plume in a wind, its soot kept, and what it draws.
#include "TestHarness.h"

#include "Effects/Plume.h"

#include <chrono>
#include <cmath>
#include <cstdio>

using dc::effects::PlumeSettings;
using dc::effects::PlumeSource;
using dc::effects::SmokePlume;

namespace {
// A 10 m gasoline pool: about 50 MW, 70 % of it convected, soot 6 % of 1.14 kg/s of fuel.
PlumeSource pool() {
    PlumeSource s;
    s.top = Eigen::Vector3d(0, 0, 14);
    s.diameter = 10;
    s.hrr = 50e6;
    s.soot = 0.069;
    return s;
}

PlumeSettings plain() {
    PlumeSettings p;
    p.windProfile = false;
    p.turbulence = false;
    return p;
}

void run(SmokePlume& p, double seconds, const Eigen::Vector3d& wind, double dt = 0.25) {
    for (double t = 0; t < seconds; t += dt) p.step(dt, wind, 0.0);
}

// The element of the newest chain nearest a height (or x).
const SmokePlume::Element* nearest(const SmokePlume& p, int axis, double at) {
    const SmokePlume::Element* best = nullptr;
    for (const SmokePlume::Element& e : p.elements())
        if (!best || std::abs(e.x[axis] - at) < std::abs(best->x[axis] - at)) best = &e;
    return best;
}
}  // namespace

TEST(a_plume_in_still_air_widens_and_slows_as_morton_taylor_and_turner_s) {
    SmokePlume p(plain());
    p.setSource(pool());
    const SmokePlume::Release r = SmokePlume::release(pool(), p.settings());
    std::printf("    release: %.1f m above the virtual origin, %.2f m across, %.1f m/s, %.0f K over the air\n", r.above,
                2 * r.radius, r.speed, r.excess);
    run(p, 120, Eigen::Vector3d::Zero());
    const double origin = pool().top.z() - r.above;
    const SmokePlume::Element* lo = nearest(p, 2, origin + 50);
    const SmokePlume::Element* hi = nearest(p, 2, origin + 150);
    CHECK(lo && hi);
    if (!lo || !hi) return;
    const double z0 = lo->x.z() - origin, z1 = hi->x.z() - origin;
    const double spread = (hi->b - lo->b) / (z1 - z0);
    const double slow = hi->v.z() / lo->v.z(), law = std::cbrt(z0 / z1);
    std::printf("    at %.0f and %.0f m: radius %.1f and %.1f m (%.3f a metre; MTT 6 alpha / 5 = %.3f), up at %.2f and %.2f m/s "
                "(ratio %.3f, z^-1/3 %.3f), %.1f and %.1f K over\n",
                z0, z1, lo->b, hi->b, spread, 1.2 * p.settings().alpha, lo->v.z(), hi->v.z(), slow, law, lo->excess, hi->excess);
    CHECK_REL(spread, 1.2 * p.settings().alpha, 0.12);
    CHECK_REL(slow, law, 0.08);
    // It stays over the fire.
    CHECK(std::hypot(hi->x.x(), hi->x.y()) < 0.01);
}

TEST(a_plume_in_a_wind_bends_over_and_rises_as_briggs_s) {
    SmokePlume p(plain());
    p.setSource(pool());
    const double u = 5;
    run(p, 500, Eigen::Vector3d(u, 0, 0));
    // F = g Q_c / (pi rho c_p T_a), Briggs's 1.6 F^1/3 x^2/3 / U.
    const double rho = 101325 / (287.05 * 293.15), f = 9.81 * 0.7 * 50e6 / (3.14159265 * rho * 1005 * 293.15);
    double rise[2] = {0, 0};
    const double xs[2] = {300, 600};
    for (int k = 0; k < 2; ++k) {
        const SmokePlume::Element* e = nearest(p, 0, xs[k]);
        CHECK(e != nullptr);
        if (!e) return;
        rise[k] = e->x.z() - pool().top.z();
        const double briggs = 1.6 * std::cbrt(f) * std::pow(e->x.x(), 2.0 / 3.0) / u;
        std::printf("    %.0f m downwind: risen %.0f m (Briggs %.0f m), %.0f m across, %.1f K over the air\n", e->x.x(), rise[k],
                    briggs, 2 * e->b, e->excess);
        CHECK_REL(rise[k], briggs, 0.25);
    }
    // The shape of the law: x^2/3.
    CHECK_REL(rise[1] / rise[0], std::pow(2.0, 2.0 / 3.0), 0.12);
}

TEST(a_plume_keeps_its_soot_and_draws_it_where_it_is) {
    PlumeSettings s;  // the wind's profile and the eddies on
    SmokePlume p(s);
    p.setSource(pool());
    const auto t0 = std::chrono::steady_clock::now();
    run(p, 150, Eigen::Vector3d(3, 1, 0));
    const double stepMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 600;
    Eigen::Vector3d lo, hi;
    CHECK(p.bounds(lo, hi));
    const double cell = 6;
    const Eigen::Vector3d origin(std::floor(lo.x()) - 12, std::floor(lo.y()) - 12, 0);
    const int nx = int((hi.x() - origin.x()) / cell) + 4, ny = int((hi.y() - origin.y()) / cell) + 4, nz = int(hi.z() / cell) + 4;
    std::vector<float> out;
    const auto t1 = std::chrono::steady_clock::now();
    p.splat(origin, cell, nx, ny, nz, out);
    const double splatMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
    double kg = 0, peak = 0;
    for (std::size_t i = 0; i < out.size(); i += 4) {
        kg += out[i] * cell * cell * cell / s.sootExtinction;
        peak = std::max(peak, double(out[i]));
    }
    std::printf("    %zu elements, %.1f kg of soot in the air, %.1f drawn into %d x %d x %d cells of %.0f m (densest %.2f /m); "
                "a step %.2f ms, the drawing %.1f ms\n",
                p.elements().size(), p.airborne(), kg, nx, ny, nz, cell, peak, stepMs, splatMs);
    CHECK_REL(kg, p.airborne(), 0.12);
    // Thick black smoke over the fire: 6 m of visibility or less in the 6 m cells by the flames (an optical depth of
    // 3 across one), though cells that size blur a plume only a few metres wide there.
    CHECK(peak > 0.5);
    // The fire out: what is in the air drifts on, and none of it is lost.
    p.setSource(PlumeSource());
    run(p, 30, Eigen::Vector3d(3, 1, 0));
    CHECK_REL(p.put(), 0.069 * 150, 0.01);
    CHECK_NEAR(p.airborne() + p.dropped(), p.put(), 1e-9 * p.put());
}

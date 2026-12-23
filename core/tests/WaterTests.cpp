// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Hulls, hydrostatics by pressure integration, flooding (docs/water.md): checked against analytic box-barge results,
// a published GZ curve, and flooding cases whose final equilibria are known.
#include "TestHarness.h"

#include "Water/Hydrostatics.h"
#include "Water/Mesh.h"

#include <cmath>
#include <vector>

using namespace dc::water;

namespace {

constexpr double kDeg = M_PI / 180.0;

// A box barge, 60 x 12 x 6 m, keel at z = 0, midships at x = 0.
TriMesh barge(double L = 60, double B = 12, double D = 6) {
    return boxMesh(Vec3(-L / 2, -B / 2, 0), Vec3(L / 2, B / 2, D));
}

// GZ of a heeled rectangle B x D floating with area B T, centre of gravity at height kg on its centreline: the exact
// 2D answer, by clipping the turned section at the level that keeps its area (independent of the 3D code).
double boxGz2d(double B, double D, double T, double kg, double phi) {
    const double c = std::cos(phi), s = std::sin(phi);
    std::vector<Vec2> poly;
    for (const Vec2& p : {Vec2(-B / 2, 0), Vec2(B / 2, 0), Vec2(B / 2, D), Vec2(-B / 2, D)})
        poly.emplace_back(p.x() * c - p.y() * s, p.x() * s + p.y() * c);
    auto below = [&](double h, double& area, Vec2& cen) {
        std::vector<Vec2> out;
        for (std::size_t i = 0; i < poly.size(); ++i) {
            const Vec2 a = poly[i], b = poly[(i + 1) % poly.size()];
            if (a.y() < h) out.push_back(a);
            if ((a.y() < h) != (b.y() < h)) out.push_back(a + (h - a.y()) / (b.y() - a.y()) * (b - a));
        }
        area = 0;
        cen = Vec2::Zero();
        for (std::size_t i = 0; i < out.size(); ++i) {
            const Vec2 a = out[i], b = out[(i + 1) % out.size()];
            const double cr = a.x() * b.y() - b.x() * a.y();
            area += cr / 2;
            cen += (a + b) * cr / 6;
        }
        if (area > 0) cen /= area;
    };
    double lo = -D - B, hi = D + B, area = 0;
    Vec2 cen;
    for (int it = 0; it < 200; ++it) {
        const double h = 0.5 * (lo + hi);
        below(h, area, cen);
        (area > B * T ? hi : lo) = h;
    }
    below(0.5 * (lo + hi), area, cen);
    const double gy = -kg * s;  // G turned with the section
    return gy - cen.x();
}

}  // namespace

TEST(water_meshes_are_closed_and_measure_right) {
    const TriMesh box = barge();
    CHECK(box.closed());
    CHECK_REL(box.volume(), 60.0 * 12 * 6, 1e-12);
    CHECK_NEAR((box.centroid() - Vec3(0, 0, 3)).norm(), 0, 1e-12);

    // The same box from a table of offsets.
    HullForm f;
    f.x = {-30, 0, 30};
    f.z = {0, 3, 6};
    f.y = {{6, 6, 6}, {6, 6, 6}, {6, 6, 6}};
    const TriMesh lofted = f.mesh();
    CHECK(lofted.closed());
    CHECK_REL(lofted.volume(), 60.0 * 12 * 6, 1e-12);

    // A pointed bow (sections closing to a line) and a V bottom (the keel line welded).
    HullForm v;
    v.x = {-10, 0, 10};
    v.z = {0, 2, 4};
    v.y = {{0, 2, 3}, {0, 2, 3}, {0, 0, 0}};
    const TriMesh vee = v.mesh();
    CHECK(vee.closed());
    CHECK(vee.volume() > 0);
    CHECK(vee.contains(Vec3(-5, 0, 3)));
    CHECK(!vee.contains(Vec3(-5, 2.9, 0.5)));

    // Cut by a plane and closed again: the corner of a unit cube beyond x + y + z = 1.5 is half of it.
    const TriMesh cube = boxMesh(Vec3::Zero(), Vec3::Ones());
    const TriMesh half = clip(cube, Vec3(1, 1, 1).normalized(), 1.5 / std::sqrt(3.0));
    CHECK(half.closed());
    CHECK_REL(half.volume(), 0.5, 1e-12);
    const TriMesh corner = clip(cube, Vec3(1, 1, 1).normalized(), 0.5 / std::sqrt(3.0));
    CHECK(corner.closed());
    CHECK_REL(corner.volume(), 1.0 / 48.0, 1e-12);
    // A compartment: the barge between two bulkheads and under a deck.
    const TriMesh room = clipBox(box, Eigen::AlignedBox3d(Vec3(-5, -100, 1), Vec3(5, 100, 4)));
    CHECK(room.closed());
    CHECK_REL(room.volume(), 10.0 * 12 * 3, 1e-12);
    // And of a lofted V hull: closed, and the parts add up.
    const TriMesh aft = clipBox(vee, Eigen::AlignedBox3d(Vec3(-20, -20, -1), Vec3(1.5, 20, 10)));
    const TriMesh fwd = clipBox(vee, Eigen::AlignedBox3d(Vec3(1.5, -20, -1), Vec3(20, 20, 10)));
    CHECK(aft.closed());
    CHECK(fwd.closed());
    CHECK_REL(aft.volume() + fwd.volume(), vee.volume(), 1e-12);
}

TEST(water_pressure_integration_gives_archimedes_at_any_attitude) {
    const Water w;
    const TriMesh box = barge();
    // Heeled, trimmed and half under: the pressure's force is rho g V up through the centre of buoyancy.
    Pose p;
    p.R = (Eigen::AngleAxisd(0.3, Vec3::UnitY()) * Eigen::AngleAxisd(0.7, Vec3::UnitX()) *
           Eigen::AngleAxisd(0.2, Vec3::UnitZ()))
              .toRotationMatrix();
    p.p = Vec3(5, -3, -2);
    const Vec3 ref(1, 2, 3);
    const Immersion im = immerse(box, p, w, ref);
    CHECK(im.volume > 100 && im.volume < box.volume() - 100);
    const Vec3 archimedes(0, 0, w.rho * w.g * im.volume);
    CHECK_NEAR((im.force - archimedes).norm() / archimedes.norm(), 0, 1e-12);
    CHECK_NEAR((im.moment - (im.centroid - ref).cross(archimedes)).norm() / (archimedes.norm() * 30), 0, 1e-12);
    // Wholly under water, upside down: the hull's whole volume, through its own centroid.
    Pose deep;
    deep.R = Eigen::AngleAxisd(2.9, Vec3(1, 0.3, 0.1).normalized()).toRotationMatrix();
    deep.p = Vec3(0, 0, -50);
    const Immersion all = immerse(box, deep, w, Vec3::Zero());
    CHECK_REL(all.volume, box.volume(), 1e-12);
    CHECK_NEAR((all.centroid - deep.toWorld(box.centroid())).norm(), 0, 1e-9);
    CHECK_NEAR(all.planeArea, 0, 1e-9);
    // The waterplane of the upright barge at 3 m: L B, I_T = L B^3 / 12, I_L = B L^3 / 12.
    Pose up;
    up.p = Vec3(0, 0, -3);
    const Immersion u = immerse(box, up, w, Vec3::Zero());
    CHECK_REL(u.volume, 60.0 * 12 * 3, 1e-12);
    CHECK_REL(u.planeArea, 60.0 * 12, 1e-12);
    CHECK_REL(u.ixx, 60.0 * 12 * 12 * 12 / 12, 1e-12);
    CHECK_REL(u.iyy, 12.0 * 60 * 60 * 60 / 12, 1e-12);
    CHECK_NEAR(u.ixy, 0, 1e-6);
    // A compartment's level for a volume, heeled.
    Pose heeled;
    heeled.R = Eigen::AngleAxisd(0.25, Vec3::UnitX()).toRotationMatrix();
    Immersion at;
    const double level = levelFor(box, heeled, 1234.5, 0, &at);
    CHECK_REL(at.volume, 1234.5, 1e-9);
    Water lw;
    lw.level = level;
    CHECK_REL(immerse(box, heeled, lw, Vec3::Zero(), false).volume, 1234.5, 1e-9);
}

TEST(water_box_barge_draught_gm_and_gz_are_analytic) {
    // 60 x 12 x 6 m box floating at 3 m: KB = T/2, BM = B^2 / 12 T = 4 m; with KG 4 m, GM = 1.5 m.
    const double L = 60, B = 12, D = 6, T = 3, kg = 4;
    const Water w;
    const TriMesh box = barge(L, B, D);
    const double mass = w.rho * L * B * T;
    const Vec3 cog(0, 0, kg);
    Attitude a;
    CHECK(floatAt(box, mass, cog, w, a));
    CHECK_NEAR(-a.z, T, 1e-9);  // keel 3 m under the surface
    CHECK_NEAR(a.heel, 0, 1e-9);
    CHECK_NEAR(a.trim, 0, 1e-9);
    const Metacentre mc = metacentre(box, cog, w, a.pose());
    CHECK_NEAR(mc.bmT, B * B / (12 * T), 1e-9);
    CHECK_NEAR(mc.gmT, 1.5, 1e-9);
    CHECK_NEAR(mc.gmL, T / 2 + L * L / (12 * T) - kg, 1e-6);
    // GZ = sin(phi) (GM + BM tan^2(phi) / 2) until the deck edge goes under (26.6 degrees here)...
    for (double deg : {2.0, 5.0, 10.0, 20.0, 26.0}) {
        const double phi = deg * kDeg;
        Attitude at;
        const double gz = righting(box, mass, cog, w, phi, at);
        const double wallSided = std::sin(phi) * (1.5 + 0.5 * 4.0 * std::tan(phi) * std::tan(phi));
        CHECK_NEAR(gz, wallSided, 1e-7);
        CHECK_NEAR(at.trim, 0, 1e-9);
    }
    // ...and beyond, the exact section clipped at its level, through the deck's immersion to 90 degrees.
    for (double deg : {30.0, 40.0, 50.0, 60.0, 75.0, 90.0}) {
        const double phi = deg * kDeg;
        Attitude at;
        const double gz = righting(box, mass, cog, w, phi, at);
        CHECK_NEAR(gz, boxGz2d(B, D, T, kg, phi), 1e-7);
    }
    // The slope at zero heel is GM.
    Attitude small;
    CHECK_NEAR(righting(box, mass, cog, w, 1e-3, small) / 1e-3, 1.5, 1e-5);
}

// ---- The vessel: motion, flooding, capsizing and sinking ----

#include "Water/Boats.h"
#include "Water/Vessel.h"

namespace {

// The 60 x 12 x 6 m barge at 3 m, KG 4 m (GM 1.5 m), with the compartments given.
VesselSpec bargeSpec(double kg = 4, std::vector<Compartment> rooms = {}) {
    VesselSpec s;
    s.hull = barge();
    s.mass = Water().rho * 60 * 12 * 3;
    s.cog = Vec3(0, 0, kg);
    s.gyration = Vec3(0.4 * 12, 0.25 * 60, 0.25 * 60);
    s.compartments = std::move(rooms);
    return s;
}

Compartment room(const char* name, const Eigen::AlignedBox3d& box, double permeability = 1, bool vented = true) {
    Compartment c;
    c.name = name;
    c.mesh = clipBox(barge(), box);
    c.permeability = permeability;
    c.vented = vented;
    return c;
}

Opening hole(int compartment, const Vec3& at, double area) {
    Opening o;
    o.a = compartment;
    o.at = at;
    o.area = area;
    return o;
}

Basin basin(double bed = -30) {
    Basin b;
    b.bed = bed;
    return b;
}

// Runs until t (s) at 120 Hz.
void run(Vessel& v, double t) {
    while (v.time() < t - 1e-9) v.step(1.0 / 120);
}

// Upward zero crossings of f(t) - mean over [t0, t1], and the mean period between them.
template <class F>
double period(Vessel& v, double t1, F f, double mean, std::vector<double>* peaks = nullptr) {
    std::vector<double> ups;
    double prev = f(v) - mean, peak = 0;
    while (v.time() < t1) {
        v.step(1.0 / 120);
        const double now = f(v) - mean;
        if (prev < 0 && now >= 0) ups.push_back(v.time() - now / (now - prev) / 120);
        if (peaks) {
            if (now > peak) peak = now;
            if (prev >= 0 && now < 0) {
                peaks->push_back(peak);
                peak = 0;
            }
        }
        prev = now;
    }
    return ups.size() >= 2 ? (ups.back() - ups.front()) / double(ups.size() - 1) : 0;
}

}  // namespace

TEST(water_vessel_floats_still_and_heaves_and_rolls_at_its_natural_periods) {
    const Water w;
    Vessel v(bargeSpec(), basin());
    CHECK_NEAR(v.draughtFore(), 3, 1e-6);
    // Strip theory, Lewis sections: for this box section (b/t = 4, sigma = 1) C33 = 1.257, so 71.1 rho a metre.
    CHECK_REL(v.addedMass()[2], 1.2568 * w.rho * M_PI / 8 * 144 * 60, 2e-3);
    run(v, 20);
    CHECK_NEAR(v.draughtFore(), 3, 1e-4);
    CHECK_NEAR(v.draughtAft(), 3, 1e-4);
    CHECK_NEAR(v.heel(), 0, 1e-9);

    // Heave: released 0.3 m deep, it bobs at T = 2 pi sqrt((m + A33) / (rho g Awp)), damped (zeta 0.25 and drag).
    Vessel h(bargeSpec(), basin());
    Pose p = h.pose();
    const double zeq = p.p.z();
    p.p.z() -= 0.3;
    h.setState(p);
    std::vector<double> peaks;
    const double m = w.rho * 2160, a33 = h.addedMass()[2];
    const double tn = 2 * M_PI * std::sqrt((m + a33) / (w.rho * w.g * 720));
    const double th = period(h, 40, [](Vessel& x) { return x.pose().p.z(); }, zeq, &peaks);
    CHECK_REL(th, tn / std::sqrt(1 - 0.25 * 0.25), 0.04);
    CHECK(peaks.size() >= 2);
    if (peaks.size() >= 2) {
        const double ratio = peaks[1] / peaks[0];  // exp(-2 pi zeta / sqrt(1 - zeta^2)) = 0.197 for 0.25
        CHECK(ratio > 0.1 && ratio < 0.21);
    }

    // Roll: heeled 3 degrees and let go, T = 2 pi sqrt((I44 + A44) / (W GM)).
    Vessel r(bargeSpec(), basin());
    Pose q = r.pose();
    q.R = Eigen::AngleAxisd(3 * kDeg, Vec3::UnitX()).toRotationMatrix() * q.R;
    r.setState(q);
    const double i44 = 1.15 * 4.8 * 4.8;  // with 15 % added
    const double tr = period(r, 60, [](Vessel& x) { return x.heel(); }, 0);
    CHECK_REL(tr, 2 * M_PI * std::sqrt(i44 / (w.g * 1.5)), 0.03);
    CHECK(std::abs(r.heel()) < 3 * kDeg);
}

TEST(water_a_holed_compartment_floods_at_the_orifice_rate) {
    // Held still at 3 m, a 0.2 m^2 hole in the keel of a 20 m compartment (permeability 0.9): its level rises as
    // dh/dt = Cd A sqrt(2 g (h_sea - h)) / (mu l B), so the head falls as (sqrt(h0) - k t / 2)^2.
    const double mu = 0.9, area = 0.2, cd = 0.6;
    VesselSpec s = bargeSpec(4, {room("mid", Eigen::AlignedBox3d(Vec3(-10, -9, -1), Vec3(10, 9, 9)), mu)});
    s.openings.push_back(hole(0, Vec3(0, 0, 0), area));
    Vessel v(s, basin());
    v.setCaptive(true);
    const double k = cd * area * std::sqrt(2 * 9.80665) / (mu * 20 * 12);
    const double teq = 2 * std::sqrt(3.0) / k;
    for (double f : {0.25, 0.5, 0.9}) {
        run(v, f * teq);
        const double head = std::pow(std::sqrt(3.0) - k * v.time() / 2, 2);
        CHECK_NEAR(-v.level(0), head, 0.01 * 3);
        CHECK_NEAR(v.water(0), mu * 240 * (3 - head), 0.01 * mu * 240 * 3);
    }
    run(v, 1.3 * teq);
    CHECK_NEAR(v.level(0), 0, 2e-3);  // up to the sea
}

TEST(water_bilging_lost_buoyancy_and_added_weight_give_the_same_equilibrium) {
    // The middle 20 m of the barge (permeability 0.9) holed in its bottom: by lost buoyancy the draught becomes
    // T L / (L - mu l) = 4.286 m and the righting moment per radian W GM' with GM' from the waterplane left.
    const Water w;
    const double mu = 0.9;
    const Compartment mid = room("mid", Eigen::AlignedBox3d(Vec3(-10, -9, -1), Vec3(10, 9, 9)), mu);
    VesselSpec s = bargeSpec(4, {mid});
    s.openings.push_back(hole(0, Vec3(0, 3, 0.3), 0.5));
    const double tFinal = 60.0 * 3 / (60 - mu * 20);
    // Statics by lost buoyancy: the compartment's share of the hull under the sea gives no buoyancy.
    Attitude a;
    const ExtraLoads lost = [&](const Pose& p, Vec3& f, Vec3& m) {
        const Immersion im = immerse(mid.mesh, p, w, Vec3::Zero());
        f -= mu * im.force;
        m -= mu * im.moment;
    };
    CHECK(floatAt(s.hull, s.mass, s.cog, w, a, true, true, lost));
    CHECK_NEAR(-a.z, tFinal, 1e-6);
    // The vessel itself, flooding through the hole (added weight, the water's surface level inside).
    Vessel v(s, basin());
    run(v, 900);
    CHECK_NEAR(v.draughtFore(), tFinal, 0.01);
    CHECK_NEAR(v.draughtAft(), tFinal, 0.01);
    CHECK_NEAR(v.heel(), 0, 1e-3);
    CHECK_REL(v.water(0), mu * 240 * tFinal, 0.01);
    // GM by added weight (with the floodwater's free surface) times the new displacement is GM by lost buoyancy
    // times the old: the same righting moment.
    const double gmLost = tFinal / 2 + (60 - mu * 20) * 12.0 * 12 * 12 / 12 / 2160 - 4;
    CHECK_REL(v.gm() * v.mass(), gmLost * s.mass, 0.01);
}

TEST(water_a_flooded_wing_compartment_heels_the_barge_to_its_static_equilibrium) {
    const Water w;
    const Compartment wing = room("wing", Eigen::AlignedBox3d(Vec3(-10, 2, -1), Vec3(10, 9, 9)));
    VesselSpec s = bargeSpec(4, {wing});
    s.openings.push_back(hole(0, Vec3(0, 4, 0.2), 0.4));
    Attitude a;
    const ExtraLoads lost = [&](const Pose& p, Vec3& f, Vec3& m) {
        const Immersion im = immerse(wing.mesh, p, w, Vec3::Zero());
        f -= im.force;
        m -= im.moment;
    };
    CHECK(floatAt(s.hull, s.mass, s.cog, w, a, true, true, lost));
    CHECK(a.heel < -2 * kDeg);  // down to port, where the water is
    Vessel v(s, basin());
    run(v, 1200);
    CHECK_NEAR(v.heel(), a.heel, 0.05 * kDeg);
    CHECK_NEAR(v.trim(), a.trim, 0.02 * kDeg);
    CHECK_NEAR(v.pose().p.z(), a.z, 0.005);
}

TEST(water_slack_water_takes_its_free_surface_moment_off_gm) {
    // A 20 x 12 m double-bottom tank half full (0.5 m of 1 m... of 2 m): GM falls by i / V = (20 12^3 / 12) / V.
    const Water w;
    const Compartment tank = room("tank", Eigen::AlignedBox3d(Vec3(-10, -9, -1), Vec3(10, 9, 2)));
    VesselSpec s = bargeSpec(4, {tank});
    Vessel v(s, basin());
    v.setWater(0, 120);
    v.place(0, 0, 0);
    const double V = 2160 + 120, T = V / 720;
    const double kgSolid = (2160 * 4 + 120 * 0.25) / V;
    const double gmFluid = T / 2 + 8640 / V - kgSolid - 2880 / V;
    CHECK_NEAR(v.draughtFore(), T, 1e-6);
    CHECK_NEAR(v.gm(), gmFluid, 1e-3);
    // The same from the slope of GZ with the water's surface kept level at each heel.
    const ExtraLoads slack = [&](const Pose& p, Vec3& f, Vec3& m) {
        Immersion im;
        levelFor(tank.mesh, p, 120, p.p.z(), &im);
        const Vec3 weight(0, 0, -w.rho * w.g * 120);
        f += weight;
        m += im.centroid.cross(weight);
    };
    Attitude a;
    const double gz = righting(s.hull, s.mass + w.rho * 120 - w.rho * 120, s.cog, w, 1e-3, a, true, slack);
    (void)gz;
    Attitude b;
    const double phi = 2e-3;
    const double gz2 = righting(s.hull, s.mass, s.cog, w, phi, b, true, slack);
    // righting() divides by the hull's own weight: the moment per radian over the whole weight is GM.
    CHECK_NEAR(gz2 * s.mass / (s.mass + w.rho * 120) / phi, gmFluid, 2e-3);
}

// Down-flooding: a hatch in the deck 0.5 m in from the side lets no water in until the hull heels far enough to put
// it under (26.6 degrees for its sill, wall-sided, held captive at its upright draught), then floods the hull.
TEST(water_an_opening_on_deck_floods_the_hull_once_heeled_under) {
    const Water w;
    VesselSpec s = bargeSpec(4, {room("hull", Eigen::AlignedBox3d(Vec3(-30, -6, 0), Vec3(30, 6, 6)))});
    Opening o;
    o.a = 0;
    o.at = Vec3(0, -5.5, 5.75);
    o.area = 0.25;
    o.height = 0.5;
    s.openings.push_back(o);
    for (double deg : {20.0, 35.0}) {
        Vessel v(s, basin());
        Pose p;
        p.R = Eigen::AngleAxisd(deg * M_PI / 180, Vec3::UnitX()).toRotationMatrix();
        p.p = Vec3(0, 0, w.level) - p.R * Vec3(0, 0, 3);
        v.setState(p);
        v.setCaptive(true);
        run(v, 10);
        if (deg < 26.6) CHECK(v.water(0) == 0);
        else CHECK(v.water(0) > 1.0);
    }
}

TEST(water_a_barge_with_negative_gm_lolls_to_the_wall_sided_angle) {
    // KG 5.7 m: GM = -0.2 m, BM 4 m; it lies over at tan(phi) = sqrt(-2 GM / BM) = 17.55 degrees, either way.
    const Water w;
    VesselSpec s = bargeSpec(5.7);
    const double loll = std::atan(std::sqrt(0.4 / 4.0));
    Attitude a;
    CHECK_NEAR(righting(s.hull, s.mass, s.cog, w, loll, a), 0, 1e-9);
    Vessel v(s, basin());
    Pose p = v.pose();
    p.R = Eigen::AngleAxisd(0.5 * kDeg, Vec3::UnitX()).toRotationMatrix() * p.R;
    v.setState(p);
    run(v, 400);
    CHECK_NEAR(std::abs(v.heel()), loll, 0.1 * kDeg);
    CHECK(v.gm() > 0);  // stable where it lies
}

TEST(water_a_barge_holed_in_every_compartment_sinks_to_the_bed) {
    VesselSpec s = bargeSpec(4, {room("aft", Eigen::AlignedBox3d(Vec3(-31, -9, -1), Vec3(-10, 9, 9)), 0.9),
                                 room("mid", Eigen::AlignedBox3d(Vec3(-10, -9, -1), Vec3(10, 9, 9)), 0.9),
                                 room("fore", Eigen::AlignedBox3d(Vec3(10, -9, -1), Vec3(31, 9, 9)), 0.9)});
    for (int c = 0; c < 3; ++c) s.openings.push_back(hole(c, Vec3(-20 + 20 * c, 0, 0.2), 1.0));
    Vessel v(s, basin(-20));
    run(v, 1500);
    CHECK(v.submerged());
    CHECK(v.aground());
    CHECK_NEAR(v.pose().p.z(), -20, 0.1);  // keel on the bed
    CHECK_NEAR(v.heel(), 0, 0.5 * kDeg);
    CHECK_REL(v.floodwater(), 0.9 * 60 * 12 * 6, 0.01);
    CHECK(v.velocity().norm() < 0.01);
}

TEST(water_air_trapped_in_a_sealed_compartment_holds_the_water_back) {
    // Held at 3 m, a sealed 10 x 12 x 6 m compartment holed in its keel: water rises until the air it compresses
    // balances the sea's head, p_atm 6 = (p_atm - rho g L) (3 - L).
    const Water w;
    VesselSpec s = bargeSpec(4, {room("sealed", Eigen::AlignedBox3d(Vec3(-5, -9, -1), Vec3(5, 9, 9)), 1, false)});
    s.openings.push_back(hole(0, Vec3(0, 0, 0.01), 0.5));
    Vessel v(s, basin());
    v.setCaptive(true);
    run(v, 600);
    double lo = -3, hi = 0;
    for (int i = 0; i < 100; ++i) {
        const double L = 0.5 * (lo + hi);
        const double f = 101325 * 6 - (101325 - w.rho * w.g * L) * (3 - L);
        (f > 0 ? hi : lo) = L;
    }
    CHECK(!v.vented(0));
    CHECK_NEAR(v.level(0), lo, 0.01);
    CHECK_NEAR(v.airPressure(0), 101325 - w.rho * w.g * lo, 200);
}

// The workboat as built: closed, divided without loss, floating a little by the stern, and meeting the general
// criteria of the IMO 2008 Intact Stability Code (resolution MSC.267(85), Part A 2.2): area under the GZ curve at
// least 0.055 m rad to 30 degrees and 0.09 to 40, 0.03 between them, GZ at least 0.2 m at 30 degrees, its maximum at
// 25 degrees or more, GM at least 0.15 m. Then a hole in the hold's bottom: the hold fills to the sea outside and the
// boat settles where the lost-buoyancy calculation puts it, afloat.
TEST(water_the_workboat_meets_the_stability_criteria_and_survives_its_hold_flooding) {
    const Water w;
    const VesselSpec s = workboat();
    CHECK(s.hull.closed());
    double rooms = 0;
    for (const Compartment& c : s.compartments) {
        CHECK(c.mesh.closed());
        rooms += c.mesh.volume();
    }
    CHECK_REL(rooms, s.hull.volume(), 1e-9);

    Attitude a;
    CHECK(floatAt(s.hull, s.mass, s.cog, w, a));
    double prev = 0, a30 = 0, a40 = 0, gz30 = 0, top = 0, topAt = 0;
    for (int d = 1; d <= 40; ++d) {
        Attitude b = a;
        const double gz = righting(s.hull, s.mass, s.cog, w, d * M_PI / 180, b);
        const double strip = 0.5 * (gz + prev) * M_PI / 180;
        if (d <= 30) a30 += strip;
        a40 += strip;
        if (d == 30) gz30 = gz;
        if (gz > top) {
            top = gz;
            topAt = d;
        }
        prev = gz;
    }
    CHECK(a30 >= 0.055 && a40 >= 0.09 && a40 - a30 >= 0.03);
    CHECK(gz30 >= 0.2 && topAt >= 25);

    Vessel v(s, basin(-10));
    CHECK(v.draughtAft() > v.draughtFore() && v.draughtFore() > 1.0 && v.draughtAft() < 1.7);
    CHECK(v.gm() > 0.15);
    run(v, 10);
    CHECK(std::abs(v.heel()) < 1e-6);

    const int hold = 2;
    v.addHole(v.pose().toWorld(Vec3(0.5, 0, 0.05)), 0.2);
    run(v, 600);
    const Compartment& h = s.compartments[hold];
    Attitude f = a;
    const ExtraLoads lost = [&](const Pose& p, Vec3& force, Vec3& moment) {
        const Immersion im = immerse(h.mesh, p, w);
        force -= h.permeability * im.force;
        moment -= h.permeability * im.moment;
    };
    CHECK(floatAt(s.hull, s.mass, s.cog, w, f, true, true, lost));
    CHECK_NEAR(v.level(hold), w.level, 0.01);
    CHECK_NEAR(v.pose().p.z(), f.z, 0.01);
    CHECK_NEAR(v.trim(), f.trim, 1e-3);
    CHECK(std::abs(v.heel()) < 1e-3);
    CHECK(!v.capsized() && !v.submerged() && v.draughtAft() < 3.0);
}

// The Wigley hull, y = B/2 (1 - (2x/L)^2)(1 - (z/T)^2) below its waterline (z from -T to 0), a standard test form of
// ship hydrodynamics (Wigley 1934; ITTC seakeeping comparisons). Its immersed volume, centre of buoyancy and
// waterplane are exact integrals: V = 4/9 LBT, centre 3/8 T below the waterline, A = 2/3 LB, transverse second moment
// 4/105 B^3 L, longitudinal 1/30 B L^3. Lofted from offsets, the facets converge on them at second order (curved in
// both directions, stem and stern edges and a keel line where the two sides meet in the centreline plane).
TEST(water_the_wigley_hull_converges_on_its_exact_hydrostatics) {
    const double L = 100, B = 10, T = 6.25, D = 9;
    const Water w;
    auto worst = [&](int n) {
        HullForm hf;
        for (int i = 0; i <= n; ++i) hf.x.push_back(-L / 2 + L * i / n);
        for (int k = 0; k <= n / 2; ++k) hf.z.push_back(T * k / (n / 2));
        hf.z.push_back(D);
        for (double x : hf.x) {
            std::vector<double> y;
            const double xi = 2 * x / L;
            for (double z : hf.z) {
                const double zeta = std::min(z, T) / T - 1;
                y.push_back(B / 2 * (1 - xi * xi) * (1 - zeta * zeta));
            }
            hf.y.push_back(y);
        }
        const TriMesh m = hf.mesh();
        CHECK(m.closed());
        Pose p;
        p.p = Vec3(0, 0, -T);
        const Immersion im = immerse(m, p, w);
        const double e[] = {im.volume / (4.0 / 9 * L * B * T) - 1, im.centroid.z() / (-3.0 / 8 * T) - 1,
                            im.planeArea / (2.0 / 3 * L * B) - 1, im.ixx / (4.0 / 105 * B * B * B * L) - 1,
                            im.iyy / (B * L * L * L / 30) - 1};
        double out = 0;
        for (double x : e) out = std::max(out, std::abs(x));
        CHECK(std::abs(im.centroid.x()) < 1e-9 && std::abs(im.centroid.y()) < 1e-9);
        return out;
    };
    const double coarse = worst(40), fine = worst(80);
    CHECK(fine < 2e-3);
    CHECK(coarse / fine > 3.5);
}

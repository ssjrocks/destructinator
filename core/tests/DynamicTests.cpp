// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Dynamic corotational frame against textbook results.
#include "TestHarness.h"

#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Core/Parallel.h"

#include <cmath>
#include <algorithm>
#include <cstdio>
#include <vector>

using namespace dc::structure;
using Eigen::Vector3d;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Rod {
    Model m;
    Section s;
    Material steel;
    std::vector<std::uint32_t> ids;
    double EI = 0, mu = 0, L = 0;
};

// Slender steel box cantilever along +X, fixed at x = 0, no self-weight.
Rod cantilever(double L = 3.0, int n = 16) {
    Rod r;
    r.L = L;
    r.m.selfWeight = false;
    r.steel = makeSteel();
    const auto mat = r.m.addMaterial(r.steel);
    r.s = makeSteelBox(r.steel, 0.05, 0.004);
    const auto sec = r.m.addSection(r.s);
    for (int k = 0; k <= n; ++k) r.ids.push_back(r.m.addNode({L * k / n, 0, 0}, k == 0 ? kFixAll : 0));
    for (int k = 0; k < n; ++k) r.m.addMember(r.ids[k], r.ids[k + 1], sec, mat, MemberRole::Beam);
    r.EI = r.steel.E * r.s.Iz;
    r.mu = r.s.massPerLength;
    return r;
}

// Steel I beam of span L in two elements with the given end restraints.
struct Span {
    Model m;
    Section s;
    std::uint32_t a = 0, mid = 0, b = 0;
    double Pc = 0, EI = 0, L = 6.0;
};

Span span(std::uint8_t fixB) {
    Span sp;
    sp.m.selfWeight = false;
    const Material st = makeSteel();
    const auto mat = sp.m.addMaterial(st);
    sp.s = makeSteelI(st, 0.30, 0.135, 0.0075, 0.012);
    const auto sec = sp.m.addSection(sp.s);
    sp.a = sp.m.addNode({0, 0, 0}, kFixAll);
    sp.mid = sp.m.addNode({sp.L / 2, 0, 0});
    sp.b = sp.m.addNode({sp.L, 0, 0}, fixB);
    sp.m.addMember(sp.a, sp.mid, sec, mat, MemberRole::Beam);
    sp.m.addMember(sp.mid, sp.b, sec, mat, MemberRole::Beam);
    sp.Pc = 8.0 * sp.s.Mz / sp.L;  // plastic collapse load, central point load, fixed ends
    sp.EI = st.E * sp.s.Iz;
    return sp;
}

}  // namespace

TEST(dynamic_cantilever_settles_to_the_static_deflection) {
    Rod r = cantilever();
    const double P = 0.01 * r.EI / (r.L * r.L);
    DynamicSettings ds;
    ds.massDamping = 50;
    DynamicFrame f(r.m, ds);
    f.setNodeForce(r.ids.back(), {0, 0, -P});
    f.advance(3.0);
    CHECK_REL(f.displacement(r.ids.back()).z(), -P * r.L * r.L * r.L / (3 * r.EI), 5e-3);
    CHECK(f.kineticEnergy() < 1e-9);
    std::printf("    stable step %.2g s\n", f.stableStep());
}

TEST(dynamic_cantilever_large_deflection_matches_the_elastica) {
    // Bisshopp & Drucker (1945): tip load with P L^2 / EI = 1 gives a tip drop of 0.30174 L and a
    // horizontal pull-in of 0.05643 L.
    // A test of large-rotation geometry only: real steel this slender would yield (the root moment is
    // about 4x the section's plastic moment), so plasticity and fracture are off.
    Rod r = cantilever();
    const double P = r.EI / (r.L * r.L);
    DynamicSettings ds;
    ds.massDamping = 50;
    ds.plasticHinges = false;
    ds.fracture = false;
    DynamicFrame f(r.m, ds);
    f.setNodeForce(r.ids.back(), {0, 0, -P});
    f.advance(4.0);
    const Vector3d u = f.displacement(r.ids.back());
    CHECK_REL(-u.z() / r.L, 0.30174, 1e-2);
    CHECK_REL(-u.x() / r.L, 0.05643, 2e-2);
    std::printf("    tip drop %.4f L, pull-in %.4f L\n", -u.z() / r.L, -u.x() / r.L);
}

TEST(dynamic_cantilever_vibrates_at_its_natural_frequency) {
    Rod r = cantilever();
    // Release from a small static tip deflection; no damping to speak of.
    Model loaded = r.m;
    loaded.loads.push_back({r.ids.back(), {0, 0, -0.001 * r.EI / (r.L * r.L)}, {0, 0, 0}});
    const SolveResult st = solveStatic(loaded);
    CHECK(st.ok);
    DynamicSettings ds;
    ds.massDamping = 0;
    ds.stiffnessDamping = 0.01;
    DynamicFrame f(r.m, ds);
    f.startFromStatic(st);
    double prev = f.displacement(r.ids.back()).z();
    double firstCross = -1, lastCross = -1;
    int crossings = 0;
    const double dt = f.stableStep();
    while (f.time() < 1.0) {
        f.step(dt);
        const double z = f.displacement(r.ids.back()).z();
        if ((prev < 0) != (z < 0)) {
            const double tc = f.time() - dt * z / (z - prev);
            if (crossings == 0) firstCross = tc;
            lastCross = tc;
            ++crossings;
        }
        prev = z;
    }
    CHECK(crossings >= 6);
    const double period = 2.0 * (lastCross - firstCross) / (crossings - 1);
    const double fExpected = 1.87510407 * 1.87510407 / (2 * kPi) * std::sqrt(r.EI / (r.mu * std::pow(r.L, 4)));
    CHECK_REL(1.0 / period, fExpected, 2e-2);
    std::printf("    %.3f Hz (Euler-Bernoulli: %.3f Hz)\n", 1.0 / period, fExpected);
}

TEST(rigid_rotation_produces_no_internal_force) {
    Rod r = cantilever(3.0, 6);
    for (Node& n : r.m.nodes) n.fixed = 0;
    r.m.gravity.setZero();
    DynamicSettings ds;
    ds.massDamping = 0;
    ds.stiffnessDamping = 0;
    DynamicFrame f(r.m, ds);
    const Eigen::AngleAxisd rot(1.2, Vector3d(1, 2, 3).normalized());
    SolveResult fake;
    fake.nodeDisplacement = Eigen::VectorXd::Zero(6 * static_cast<Eigen::Index>(r.m.nodes.size()));
    for (std::size_t n = 0; n < r.m.nodes.size(); ++n) {
        const Vector3d p = r.m.nodes[n].pos;
        fake.nodeDisplacement.segment<3>(6 * n) = rot * (p + Vector3d(4, -1, 2)) - p;
        fake.nodeDisplacement.segment<3>(6 * n + 3) = rot.angle() * rot.axis();
    }
    f.startFromStatic(fake);
    for (int k = 0; k < 100; ++k) f.step(f.stableStep());
    double vmax = 0;
    for (std::size_t n = 0; n < r.m.nodes.size(); ++n) vmax = std::max(vmax, f.velocity(n).norm());
    CHECK(vmax < 1e-9);
}

TEST(fixed_beam_below_its_plastic_load_deflects_elastically) {
    Span sp = span(kFixAll);
    const double P = 0.9 * sp.Pc;
    DynamicSettings ds;
    ds.massDamping = 470;
    ds.fracture = false;
    DynamicFrame f(sp.m, ds);
    f.setNodeForce(sp.mid, {0, 0, -P});
    f.advance(0.6);
    CHECK_REL(f.displacement(sp.mid).z(), -P * std::pow(sp.L, 3) / (192 * sp.EI), 5e-3);
    for (std::uint32_t i = 0; i < 2; ++i)
        CHECK(std::abs(f.member(i).hinge[0].z) + std::abs(f.member(i).hinge[1].z) < 1e-9);
}

TEST(plastic_mechanism_runs_away_without_axial_restraint) {
    // Far end held against rotation and sideways movement but free to slide along the beam: no
    // catenary action is possible, so above 8 Mp / L the three hinges form a mechanism.
    Span sp = span(kFixUy | kFixUz | kFixRx | kFixRy | kFixRz);
    DynamicSettings ds;
    ds.massDamping = 470;
    ds.fracture = false;
    DynamicFrame f(sp.m, ds);
    f.setNodeForce(sp.mid, {0, 0, -1.1 * sp.Pc});
    f.advance(1.0);
    const double drop = -f.displacement(sp.mid).z();
    CHECK(drop > 0.3);
    CHECK(f.member(0).hinge[0].yielding);
    std::printf("    midspan drop after 1 s: %.2f m (still moving at %.2f m/s)\n", drop,
                -f.velocity(sp.mid).z());
}

TEST(catenary_action_holds_a_load_above_plastic_collapse) {
    // Same beam and a bigger load (1.5 x 8 Mp / L), but both ends held: the beam sags until its axial
    // tension carries what its hinges can't. This is how steel frames survive losing a column.
    Span sp = span(kFixAll);
    DynamicSettings ds;
    ds.massDamping = 470;
    ds.fracture = false;
    DynamicFrame f(sp.m, ds);
    const double P = 1.5 * sp.Pc;
    f.setNodeForce(sp.mid, {0, 0, -P});
    f.advance(2.0);
    const double drop = -f.displacement(sp.mid).z();
    const DynamicMemberState& m0 = f.member(0);
    CHECK(std::abs(f.velocity(sp.mid).z()) < 1e-3);
    CHECK(drop > 0.2 && drop < 1.0);
    // The tension is what holds the load: at yield, with the beam stretched plastically but well short of
    // tearing (5 % of its length).
    CHECK(m0.axial > 0.99 * sp.s.Nt && m0.axial <= sp.s.Nt * (1 + 1e-6));
    CHECK(m0.plasticStretch > 0 && m0.plasticStretch < 0.05 * sp.L / 2);
    // Vertical equilibrium at the midspan node: the two halves' tension balances the load.
    const double sinPhi = drop / std::hypot(sp.L / 2, drop);
    CHECK_REL(2 * m0.axial * sinPhi, P, 0.05);
    std::printf("    settles at %.3f m sag, tension %.0f kN at yield (load %.0f kN), stretch %.1f mm,"
                " end hinge %.3f rad\n", drop, m0.axial / 1e3, P / 1e3, m0.plasticStretch * 1e3,
                std::abs(m0.hinge[0].z));
}

TEST(connections_with_real_rotation_capacity_let_go_under_the_same_load) {
    // With the default 0.05 rad rotation capacity (typical of steel moment connections), the hinges
    // fracture long before the sag needed for catenary action, and the beam comes down.
    Span sp = span(kFixAll);
    DynamicSettings ds;
    ds.massDamping = 470;
    DynamicFrame f(sp.m, ds);
    f.setNodeForce(sp.mid, {0, 0, -1.5 * sp.Pc});
    f.advance(1.0);
    CHECK(f.member(0).failed || f.member(1).failed);
    const DynamicMemberState& broken = f.member(0).failed ? f.member(0) : f.member(1);
    CHECK(broken.failure == FailureMode::Bending);
}

TEST(dynamic_results_do_not_depend_on_the_thread_count) {
    TowerSpec spec;
    spec.floors = 10;
    const Tower t = designSteelTower(spec);
    const SolveResult st = solveStatic(t.model);
    CHECK(st.ok);
    auto run = [&](unsigned threads) {
        dc::setThreadCount(threads);
        DynamicFrame f(t.model);
        f.startFromStatic(st);
        f.breakMember(t.column(0, 0, 0));
        f.advance(0.5);
        std::vector<Vector3d> x;
        for (std::size_t n = 0; n < t.model.nodes.size(); ++n) x.push_back(f.position(static_cast<std::uint32_t>(n)));
        return x;
    };
    const unsigned before = dc::threadCount();
    const auto one = run(1), many = run(8);
    dc::setThreadCount(before);
    double diff = 0;
    for (std::size_t n = 0; n < one.size(); ++n) diff = std::max(diff, (one[n] - many[n]).norm());
    CHECK(diff == 0.0);
}

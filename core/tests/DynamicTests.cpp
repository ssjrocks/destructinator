// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Dynamic corotational frame against textbook results.
#include "TestHarness.h"

#include "Structure/BlockDesigner.h"
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Structure/WalkupDesigner.h"
#include "Core/Parallel.h"

#include <cmath>
#include <numeric>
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

TEST(dynamic_deep_cantilever_settles_to_the_timoshenko_deflection) {
    Model m;
    m.selfWeight = false;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    Section s = makeSteelI(st, 1.0, 0.25, 0.25, 0.02);  // a solid 1 m x 0.25 m rectangle
    s.Asy = s.Asz = 5.0 / 6.0 * s.A;
    const auto sec = m.addSection(s);
    const double L = 2.0, P = 1e6;
    std::vector<std::uint32_t> ids;
    for (int k = 0; k <= 4; ++k) ids.push_back(m.addNode({L * k / 4, 0, 0}, k == 0 ? kFixAll : 0));
    for (int k = 0; k < 4; ++k) m.addMember(ids[k], ids[k + 1], sec, mat, MemberRole::Beam);
    DynamicSettings ds;
    ds.massDamping = 200;
    DynamicFrame f(m, ds);
    f.setNodeForce(ids.back(), {0, 0, -P});
    f.advance(1.0);
    const double bend = P * L * L * L / (3 * st.E * s.Iz), shear = P * L / (st.G * s.Asy);
    CHECK_REL(f.displacement(ids.back()).z(), -(bend + shear), 5e-3);
    CHECK(f.kineticEnergy() < 1e-6);
}

TEST(dynamic_added_mass_weighs_and_slows) {
    // Debris resting on the tip as added mass: the same deflection as its weight as a force, and a blow on the
    // tip moves node and debris together.
    Rod r = cantilever();
    const double P = 0.01 * r.EI / (r.L * r.L), mass = P / 9.81;
    DynamicSettings ds;
    ds.massDamping = 50;
    DynamicFrame f(r.m, ds);
    const std::uint32_t tip = r.ids.back();
    f.setNodeAddedMass(tip, mass);
    f.advance(15.0);  // (debris joins a node over a few seconds: addedMassTime)
    CHECK_REL(f.displacement(tip).z(), -P * r.L * r.L * r.L / (3 * r.EI), 5e-3);
    CHECK_REL(f.nodeAddedMass(tip), mass, 1e-3);
    // Taken off again, the tip comes back up.
    f.setNodeAddedMass(tip, 0);
    f.advance(15.0);
    // (to within what the rest test leaves: this frame is damped so heavily that it creeps the last bit)
    CHECK(std::abs(f.displacement(tip).z()) < 0.03 * P * r.L * r.L * r.L / (3 * r.EI));
    // Back on, a blow moves the tip and what rests on it together.
    f.setNodeAddedMass(tip, mass);
    f.advance(15.0);
    const Eigen::Vector3d v0 = f.velocity(tip);
    f.applyImpulse(tip, {0, 0, -100.0});
    CHECK_REL(f.velocity(tip).z() - v0.z(), -100.0 / (f.nodeMass(tip) + f.nodeAddedMass(tip)), 1e-9);
    CHECK_REL(f.nodeAddedMass(tip), mass, 1e-3);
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

TEST(dynamic_debris_on_a_node_damps_it) {
    // A cantilever tip under 50 kg of debris (three times the whole rod's mass), knocked: it rings at its first
    // mode and dies away at massDamping / 2 (and a little more from the stiffness damping), plus debrisDamping md /
    // (2 M) with debris damping, M the mode's mass at the tip: md and 33/140 of the rod's.
    auto decay = [](double debrisDamping) {
        Rod r = cantilever();
        r.m.gravity.setZero();
        DynamicSettings ds;
        ds.massDamping = 0.5;
        ds.debrisDamping = debrisDamping;
        ds.nodeSleep = false;
        ds.restTime = 1e9;
        DynamicFrame f(r.m, ds);
        const std::uint32_t tip = r.ids.back();
        f.setNodeAddedMass(tip, 50);
        f.advance(20.0);  // taken up (addedMassTime)
        CHECK_REL(f.nodeAddedMass(tip), 50.0, 1e-6);
        f.applyImpulse(tip, {0, 0, 5});
        // Peaks of the tip's speed over 1.5 s: their log falls at the decay rate (least squares).
        double v1 = 0, v2 = 0, st = 0, sy = 0, stt = 0, sty = 0, n = 0;
        const double dt = f.stableStep(), t0 = f.time();
        while (f.time() < t0 + 1.5) {
            f.step(dt);
            const double v = std::abs(f.velocity(tip).z()), t = f.time(), y = std::log(v1);
            if (v1 > v2 && v1 > v) st += t, sy += y, stt += t * t, sty += t * y, ++n;
            v2 = v1, v1 = v;
        }
        CHECK(n >= 8);
        return -(n * sty - st * sy) / (n * stt - st * st);
    };
    const double bare = decay(0.0), damped = decay(2.5);
    const Rod r = cantilever();
    const double M = 50 + 33.0 / 140.0 * r.mu * r.L;
    CHECK_REL(bare, 0.25, 0.25);
    CHECK_REL(damped - bare, 2.5 * 50 / (2 * M), 0.05);
    std::printf("    decay %.2f /s without debris damping, %.2f /s with (%.2f more; expected %.2f)\n", bare, damped,
                damped - bare, 2.5 * 50 / (2 * M));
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
    const double mass = f.totalMass();
    f.advance(1.0);
    const DynamicMemberState &a = f.member(0), &b = f.member(1);
    CHECK(a.released[0] || a.released[1] || b.released[0] || b.released[1]);
    CHECK(a.failure == FailureMode::Bending || b.failure == FailureMode::Bending);
    int released = 0;
    for (const DynamicEvent& ev : f.takeEvents()) {
        CHECK(ev.kind == DynamicEvent::Kind::Released && ev.mode == FailureMode::Bending);
        ++released;
    }
    CHECK(released >= 1);
    // Letting go moves mass to new nodes but loses none.
    CHECK_REL(f.totalMass(), mass, 1e-12);
    // Once its connections have let go, the beam comes down: nothing holds the load any more.
    double fastest = 0;
    for (std::uint32_t i = 0; i < 2; ++i)
        for (int end = 0; end < 2; ++end) fastest = std::min(fastest, f.velocity(f.memberNode(i, end)).z());
    CHECK(fastest < -1.0);
    std::printf("    %d connection ends let go, %zu nodes after\n", released, f.nodeCount());
}

TEST(a_dropped_beam_comes_to_rest_on_the_ground) {
    Model m;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const Section s = makeSteelI(st, 0.30, 0.135, 0.0075, 0.012);
    const auto sec = m.addSection(s);
    const auto a = m.addNode({0, 0, 1.0}), b = m.addNode({3, 0, 1.2}), c = m.addNode({6, 0, 1.4});
    m.addMember(a, b, sec, mat, MemberRole::Beam);
    m.addMember(b, c, sec, mat, MemberRole::Beam);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(m, ds);
    double t = 0;
    while (!f.atRest() && t < 20) {
        f.advance(0.1);
        t += 0.1;
    }
    CHECK(f.atRest());
    CHECK(f.advance(0.1) == 0);  // asleep: no work until something wakes it
    // Each node rests at its section's half-depth above the ground (the contact's own give is tiny).
    for (std::uint32_t n : {a, b, c}) CHECK(std::abs(f.position(n).z() - 0.15) < 2e-3);
    // Friction held it: the slope it fell from pushes it sideways only a little.
    CHECK(std::abs(f.position(a).x()) < 0.5);
    std::printf("    at rest %.1f s after the drop, z = %.4f / %.4f / %.4f m\n", t, f.position(a).z(),
                f.position(b).z(), f.position(c).z());
}

namespace {
// A 3 m I beam lying level at height z (nodes at its half-depth above whatever it rests on), loose.
struct LooseBeam {
    Model m;
    std::uint32_t a = 0, b = 0;
};
LooseBeam looseBeam(double z) {
    LooseBeam lb;
    const Material st = makeSteel();
    const auto mat = lb.m.addMaterial(st);
    const auto sec = lb.m.addSection(makeSteelI(st, 0.30, 0.135, 0.0075, 0.012));
    lb.a = lb.m.addNode({0, 0, z});
    lb.b = lb.m.addNode({3, 0, z});
    lb.m.addMember(lb.a, lb.b, sec, mat, MemberRole::Beam);
    return lb;
}
DynamicFrame::RubbleBox rubbleBox(const Eigen::Vector3d& centre, const Eigen::Vector3d& half) {
    DynamicFrame::RubbleBox r;
    r.centre = centre;
    r.half = half;
    return r;
}
bool settle(DynamicFrame& f, double most) {
    for (double t = 0; t < most && !f.atRest(); t += 0.1) f.advance(0.1);
    return f.atRest();
}
}  // namespace

TEST(a_beam_dropped_on_rubble_rests_on_it_and_falls_when_it_goes) {
    // Two boxes of frozen debris, 0.5 m high, under the beam's ends: it lands on them and rests there, its nodes a
    // radius above their tops, not on the ground. Taken away, the one under end b leaves that end to fall to the
    // ground; the frame, at rest, wakes for it.
    LooseBeam lb = looseBeam(1.2);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(lb.m, ds);
    const double r = f.nodeRadius(lb.a);
    f.updateRubble({{7, rubbleBox({0, 0, 0.25}, {0.4, 0.4, 0.25})}, {9, rubbleBox({3, 0, 0.25}, {0.4, 0.4, 0.25})}}, {});
    CHECK(f.rubbleCount() == 2);
    CHECK(settle(f, 20));
    CHECK(f.nodeOnRubble(lb.a) && f.nodeOnRubble(lb.b));
    CHECK(std::abs(f.position(lb.a).z() - (0.5 + r)) < 2e-3);
    CHECK(std::abs(f.position(lb.b).z() - (0.5 + r)) < 2e-3);
    const double zRest = f.position(lb.b).z();
    f.updateRubble({}, {9});
    CHECK(!f.atRest());
    CHECK(f.wakeStats().rubble == 1);
    CHECK(settle(f, 20));
    CHECK(f.nodeOnRubble(lb.a) && !f.nodeOnRubble(lb.b));
    CHECK(std::abs(f.position(lb.b).z() - r) < 0.05);  // on the ground (the beam tilts about end a)
    std::printf("    rested %.4f m up on the rubble (its top 0.5 m, node radius %.3f m); end b fell to %.4f m\n", zRest, r,
                f.position(lb.b).z());
}

TEST(rubble_lying_on_a_node_or_round_it_does_not_hold_or_push_it) {
    // A box lying on the beam's ends (its weight comes as the nodes' debris, not as a push) and one the beam's ends
    // are inside (they passed through it before it froze): the beam falls past both to the ground.
    LooseBeam lb = looseBeam(0.15 + 0.3);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(lb.m, ds);
    const double r = f.nodeRadius(lb.a);
    const double za = f.position(lb.a).z();
    f.updateRubble({{1, rubbleBox({0, 0, za + r + 0.05}, {0.3, 0.3, 0.1})},  // on top of end a, just touching it
                    {2, rubbleBox({3, 0, za}, {0.5, 0.5, 0.5})}},                // end b inside it
                   {});
    CHECK(settle(f, 20));
    CHECK(!f.nodeOnRubble(lb.a) && !f.nodeOnRubble(lb.b));
    CHECK(std::abs(f.position(lb.a).z() - r) < 2e-3);
    CHECK(std::abs(f.position(lb.b).z() - r) < 2e-3);
}

TEST(rubble_that_freezes_against_a_node_holds_it_and_does_not_lift_it) {
    // A beam at rest on the ground; a brick freezes against each end, its top above the ground but under the
    // nodes' centres, its edge 5 cm into each node's contact sphere (low enough that the contact's normal points
    // up). Real rubble against a beam's end doesn't lift it: the beam stays where it lies.
    LooseBeam lb = looseBeam(0.15);
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.nodeSleep = false;
    DynamicFrame f(lb.m, ds);
    f.advance(1.0);
    const double r = f.nodeRadius(lb.a);
    const Eigen::Vector3d a0 = f.position(lb.a), b0 = f.position(lb.b);
    // Brick 0.2 m long on the ground, its top 0.4 r under the node centre and its near top edge (r - 0.05) from it:
    // the contact's normal is 0.4 r / (r - 0.05) up, 0.6 here.
    const double top = a0.z() - 0.4 * r, gap = std::sqrt(std::pow(r - 0.05, 2) - std::pow(0.4 * r, 2));
    f.updateRubble({{1, rubbleBox({a0.x() - gap - 0.1, 0, 0.5 * top}, {0.1, 0.1, 0.5 * top})},
                    {2, rubbleBox({b0.x() + gap + 0.1, 0, 0.5 * top}, {0.1, 0.1, 0.5 * top})}},
                   {});
    f.advance(2.0);
    CHECK(f.nodeOnRubble(lb.a) && f.nodeOnRubble(lb.b));
    const double moved = std::max((f.position(lb.a) - a0).norm(), (f.position(lb.b) - b0).norm());
    CHECK(moved < 1e-3);
    CHECK(f.rubbleStats().overlapping == 2);
    CHECK_NEAR(f.rubbleStats().deepest, 0.05, 0.002);
    std::printf("    held %.1f mm overlap; moved %.3f mm (a %+.2f %+.2f %+.2f, b %+.2f %+.2f %+.2f mm), pushed %.2f weights\n",
                1e3 * f.rubbleStats().deepest, 1e3 * moved, 1e3 * (f.position(lb.a) - a0).x(), 1e3 * (f.position(lb.a) - a0).y(),
                1e3 * (f.position(lb.a) - a0).z(), 1e3 * (f.position(lb.b) - b0).x(), 1e3 * (f.position(lb.b) - b0).y(),
                1e3 * (f.position(lb.b) - b0).z(), f.rubbleStats().pushed);
}

TEST(debris_landing_on_a_loose_beam_takes_it_along_no_faster_than_it_came) {
    // A 6.8 t slab piece stopping at 12 m/s on a loose beam in the air: they go on together, as in a plastic impact.
    // (The debris' mass averaged in after the blow, the beam took all its momentum alone: 200 m/s.) On a beam tip that
    // is held up the blow is as any other: the frame behind it takes it.
    LooseBeam lb = looseBeam(20);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(lb.m, ds);
    f.advance(0.1);
    const double kg = 3400, came = 12;
    const double v0 = f.velocity(lb.a).z(), m = f.nodeMass(lb.a);
    for (const auto n : {lb.a, lb.b}) f.setNodeAddedMass(n, kg);
    for (const auto n : {lb.a, lb.b}) f.applyLandingBlow(n, {0, 0, -kg * came});
    const double v = f.velocity(lb.a).z();
    CHECK_REL(v, v0 - came * kg / (m + kg), 1e-9);
    f.advance(0.05);
    CHECK_NEAR(f.velocity(lb.a).z(), v - 0.05 * 9.81, 0.05);
    std::printf("    a %.0f kg beam end hit by %.0f kg at %.0f m/s goes on at %.1f m/s (alone it would at %.0f)\n", m, kg, came,
                v0 - v, kg * came / m);

    Rod r = cantilever();
    DynamicFrame held(r.m), same(r.m);
    const auto tip = r.ids.back();
    held.setNodeAddedMass(tip, 50);
    same.setNodeAddedMass(tip, 50);
    held.applyLandingBlow(tip, {0, 0, -100});
    same.applyImpulse(tip, {0, 0, -100});
    CHECK(held.velocity(tip) == same.velocity(tip));
}

TEST(debris_on_a_node_that_is_not_stepped_never_wakes_the_frame) {
    // A node held fixed and one with no members left (gone from the frame): debris coming onto them or leaving
    // them moves nothing, and a frame at rest stays at rest, however much it is.
    LooseBeam lb = looseBeam(0.15);
    const auto fixedNode = lb.m.addNode({6, 0, 0.15}, kFixAll);
    const auto alone = lb.m.addNode({9, 0, 0.15});
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(lb.m, ds);
    CHECK(settle(f, 20));
    for (const auto n : {fixedNode, alone}) f.setNodeAddedMass(n, 1750);
    for (int i = 0; i < 120; ++i) f.idle(1.0 / 60);
    CHECK(f.atRest());
    for (const auto n : {fixedNode, alone}) f.setNodeAddedMass(n, 0);
    for (int i = 0; i < 120; ++i) f.idle(1.0 / 60);
    CHECK(f.atRest());
    CHECK(f.wakeStats().mass == 0);
    CHECK(f.nodeAddedMass(alone) == 0 && f.nodeAddedMass(fixedNode) == 0);
}

TEST(a_beam_end_lying_under_a_pile_keeps_its_debris_till_the_pile_goes) {
    // A beam end on the ground pushed up with 8.6 kN (as by the far side of a seesaw), under 2 t of a pile: it stays
    // down. The pile's share moving off it on to the ground beside it (64 kg left) doesn't let it up: lying there, it
    // keeps what it has (the rest goes into the ground). Let go, the walk-up's joist end like this one rose into the
    // pile, took it up again and came back down, 45 cm every 4.5 s for minutes. Once nothing is left on it, the
    // debris goes, and the push lifts it.
    LooseBeam lb = looseBeam(0.15);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(lb.m, ds);
    f.setNodeAddedMass(lb.b, 2000);
    f.advance(5.0);
    const double z0 = f.position(lb.b).z();
    f.setNodeForce(lb.b, Eigen::Vector3d(0, 0, 8600));
    f.advance(1.0);
    // (Asleep under it before it had taken up the last kilograms, it keeps what it had: more only presses it down.)
    const double had = f.nodeAddedMass(lb.b);
    CHECK_NEAR(had, 2000, 10.0);
    f.setNodeAddedMass(lb.b, 64);
    double hi = -1e9;
    for (double t = 0; t < 10; t += 0.1) {
        f.advance(0.1);
        hi = std::max(hi, f.position(lb.b).z());
    }
    std::printf("    with 64 kg of the pile left on it: rose %.2f mm in 10 s, keeps %.0f kg of %.0f; at rest: %s\n",
                1e3 * (hi - z0), f.nodeAddedMass(lb.b), had, f.atRest() ? "yes" : "no");
    CHECK(hi - z0 < 0.002);
    CHECK_NEAR(f.nodeAddedMass(lb.b), had, 1.0);
    CHECK(f.atRest());
    // More of the pile shifting on to it only presses it into the ground: asleep, it doesn't wake for that either.
    for (int k = 0; k < 20; ++k) {
        f.setNodeAddedMass(lb.b, 2000 + 50 * (k % 5));
        f.advance(0.1);
    }
    CHECK(f.atRest());
    f.setNodeAddedMass(lb.b, 0);
    for (int k = 0; k < 100; ++k) f.advance(0.05);  // (at rest the frame averages the debris once an advance)
    std::printf("    with nothing left: %.0f kg on it, risen %.2f m\n", f.nodeAddedMass(lb.b), f.position(lb.b).z() - z0);
    CHECK(f.position(lb.b).z() - z0 > 0.1);
}

TEST(a_loose_beam_end_stops_waking_for_rubble_that_shifts_and_shifts_back) {
    // A piece of frame lying on the ground, its first beam held down by 3 t at each end, its second sticking up into a
    // heap that puts 800 kg on its free end, give or take 4 % every second. Each change bends it by a fraction of a
    // millimetre. Loose, it wakes for the first few and then lets it be; it still takes up a change that matters.
    // Built in at the far end, it is structure: it follows every change, as before.
    for (const bool built : {false, true}) {
        Model m;
        const Material st = makeSteel();
        const auto mat = m.addMaterial(st);
        const auto sec = m.addSection(makeSteelI(st, 0.30, 0.135, 0.0075, 0.012));
        const auto a = m.addNode({0, 0, 0.15}), b = m.addNode({3, 0, 0.15}), c = m.addNode({5.6, 0, 1.65});
        m.addMember(a, b, sec, mat, MemberRole::Beam);
        m.addMember(b, c, sec, mat, MemberRole::Beam);
        if (built) m.nodes[a].fixed = kFixAll;
        DynamicSettings ds;
        ds.groundZ = 0;
        DynamicFrame f(m, ds);
        for (std::uint32_t n : {a, b}) f.setNodeAddedMass(n, 3000);
        f.setNodeAddedMass(c, 800);
        f.advance(10.0);
        CHECK(f.atRest());
        const Eigen::Vector3d c0 = f.position(c);
        std::vector<double> stepped;  // seconds stepped in each ten of rubble shifting
        for (int k = 0; k < 60; ++k) {
            f.setNodeAddedMass(c, k % 2 ? 768 : 832);
            if (k % 10 == 0) stepped.push_back(0);
            for (int j = 0; j < 20; ++j) stepped.back() += f.advance(0.05) > 0 ? 0.05 : 0.0;
        }
        std::printf("    %s: stepped", built ? "built in" : "loose");
        for (const double s : stepped) std::printf(" %.1f", s);
        std::printf(" of each 10 s; the end moved %.3f mm\n", 1e3 * (f.position(c) - c0).norm());
        // (After 40 s balanceShare has narrowed the share down for both.)
        const double all = std::accumulate(stepped.begin(), stepped.end(), 0.0);
        if (built) CHECK(all > 15.0);
        else CHECK(all < 3.0 && f.atRest());
        CHECK((f.position(c) - c0).norm() < 0.002);
        f.setNodeAddedMass(c, 1200);
        for (int j = 0; j < 100; ++j) f.advance(0.05);
        CHECK_NEAR(f.nodeAddedMass(c), 1200, 5.0);
    }
}

TEST(a_beam_on_the_ground_pushed_inside_friction_does_not_creep) {
    // Pushed sideways at a third of what friction holds, both ends, and kept awake: it stays where it lies.
    Model m;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const auto sec = m.addSection(makeSteelI(st, 0.30, 0.135, 0.0075, 0.012));
    const auto a = m.addNode({0, 0, 0.15}), b = m.addNode({3, 0, 0.15});
    m.addMember(a, b, sec, mat, MemberRole::Beam);
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.nodeSleep = false;
    DynamicFrame f(m, ds);
    f.advance(1.0);  // settled onto its contact springs
    const Eigen::Vector3d a0 = f.position(a), b0 = f.position(b);
    const double half = 0.5 * f.totalMass() * 9.81;
    for (std::uint32_t n : {a, b}) f.setNodeForce(n, Eigen::Vector3d(ds.friction * half / 3.0, 0.5 * ds.friction * half / 3.0, 0));
    f.advance(10.0);
    const double moved = std::max((f.position(a) - a0).norm(), (f.position(b) - b0).norm());
    CHECK(moved < 2e-4);
    std::printf("    moved %.3f mm in 10 s\n", 1e3 * moved);
}

TEST(heavy_beams_on_a_fallen_floor_come_to_rest) {
    // A floor fallen flat on the ground (one panel on its four edge beams) with two beams lying on it, each carrying
    // 30 t of debris: the panel's corners hold their own ground springs and the beams' springs at once. Each sized
    // for one spring alone, together they were past the step's stable limit: the corners buzzed at the step rate for
    // ever (10 um at 1.5 cm/s in the 30-storey drop), and nothing near them slept.
    Model m;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const auto sec = m.addSection(makeSteelI(st, 0.40, 0.18, 0.0086, 0.0135));
    const double xy[4][2] = {{0, 0}, {6, 0}, {6, 6}, {0, 6}};
    std::uint32_t corner[4];
    for (int k = 0; k < 4; ++k) corner[k] = m.addNode({xy[k][0], xy[k][1], 0.2});
    for (int k = 0; k < 4; ++k) m.addMember(corner[k], corner[(k + 1) % 4], sec, mat, MemberRole::Beam);
    m.panels.push_back({corner[0], corner[1], corner[2], corner[3]});
    std::uint32_t on[4];
    for (int k = 0; k < 2; ++k) {
        on[2 * k] = m.addNode({1.0, 2.0 + 2 * k, 0.8});
        on[2 * k + 1] = m.addNode({5.0, 2.0 + 2 * k, 0.8});
        m.addMember(on[2 * k], on[2 * k + 1], sec, mat, MemberRole::Beam);
    }
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(m, ds);
    for (const std::uint32_t n : on) f.setNodeAddedMass(n, 30000);
    double t = 0;
    while (!f.atRest() && t < 30) {
        f.advance(0.1);
        t += 0.1;
    }
    CHECK(f.atRest());
    double fastest = 0;
    for (std::uint32_t n = 0; n < f.nodeCount(); ++n) fastest = std::max(fastest, f.velocity(n).norm());
    // On the floor, not pushed through it: half the slab and half the beam above the floor's corners.
    CHECK(std::abs(f.position(on[0]).z() - (f.position(corner[0]).z() + 0.075 + 0.2)) < 0.01);
    std::printf("    at rest after %.1f s (fastest node %.4f m/s); the beams lie at z = %.3f m\n", t, fastest, f.position(on[0]).z());
}

TEST(a_sleeping_node_wakes_for_a_blow_a_load_and_a_lost_member) {
    Model m;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const auto sec = m.addSection(makeSteelI(st, 0.30, 0.135, 0.0075, 0.012));
    const auto a = m.addNode({0, 0, 0.5}), b = m.addNode({3, 0, 0.5}), c = m.addNode({6, 0, 0.5});
    m.addMember(a, b, sec, mat, MemberRole::Beam);
    const auto bc = m.addMember(b, c, sec, mat, MemberRole::Beam);
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.restTime = 1e9;  // the frame as a whole keeps stepping: only the nodes sleep
    DynamicFrame f(m, ds);
    f.advance(4.0);
    for (std::uint32_t n : {a, b, c}) CHECK(f.nodeAsleep(n));
    const double z0 = f.position(c).z();
    // A tap, or a pile on it shifting its weight a little, doesn't.
    f.applyImpulse(c, {0, 0, 0.1});
    f.setNodeAddedMass(c, 0.5);
    CHECK(f.nodeAsleep(c));
    // A blow (debris landing, a tool) moves it at once.
    f.applyImpulse(c, {0, 0, 200});
    CHECK(!f.nodeAsleep(c));
    f.advance(0.05);
    const double lift = f.position(c).z() - z0;
    CHECK(lift > 0.01);
    f.advance(4.0);
    CHECK(f.nodeAsleep(c));
    // A load set on it (debris resting there, the player) goes into the balance it's checked against.
    const double x0 = f.position(a).x();
    f.setNodeForce(a, {2000, 0, 0});
    f.advance(0.5);
    CHECK(f.position(a).x() > x0 + 0.01);
    f.setNodeForce(a, {0, 0, 0});
    f.advance(4.0);
    // Debris piling up on it while it lies on the ground only presses it down: it sleeps on.
    f.setNodeAddedMass(c, 200);
    f.advance(0.2);
    CHECK(f.nodeAsleep(c));
    // Up in the air it does wake (its weight goes into the node's balance with the rest): a cantilever's tip.
    {
        Rod r = cantilever();
        r.m.selfWeight = true;
        DynamicSettings cs;
        cs.restTime = 1e9;
        cs.massDamping = 50;
        DynamicFrame g(r.m, cs);
        g.advance(6.0);
        CHECK(g.nodeAsleep(r.ids.back()));
        g.setNodeAddedMass(r.ids.back(), 5.0);
        g.advance(0.2);
        CHECK(!g.nodeAsleep(r.ids.back()));
    }
    // Losing a member wakes both its ends, and what's left of the beam doesn't hang on the stale forces.
    f.breakMember(bc, FailureMode::None);
    CHECK(!f.nodeAsleep(b) && !f.nodeAsleep(c));
    std::printf("    a blow lifted the end %.0f mm in 50 ms; a 2 kN push moved the other %.0f mm\n", 1e3 * lift,
                1e3 * (f.position(a).x() - x0));
}

namespace {

// A 6 m square bay on four 3 m steel columns, its floor one panel on four edge beams.
struct Bay {
    Model m;
    std::uint32_t corner[4]{}, edge[4]{}, column[4]{};
    std::uint32_t piece[3]{};
};

Bay bay(bool withPiece) {
    Bay b;
    const Material st = makeSteel();
    const auto mat = b.m.addMaterial(st);
    const auto beam = b.m.addSection(makeSteelI(st, 0.40, 0.18, 0.0086, 0.0135));
    const auto col = b.m.addSection(makeSteelBox(st, 0.30, 0.016));
    const double xy[4][2] = {{0, 0}, {6, 0}, {6, 6}, {0, 6}};
    for (int k = 0; k < 4; ++k) {
        const auto base = b.m.addNode({xy[k][0], xy[k][1], 0}, kFixAll);
        b.corner[k] = b.m.addNode({xy[k][0], xy[k][1], 3});
        b.column[k] = b.m.addMember(base, b.corner[k], col, mat, MemberRole::Column);
    }
    for (int k = 0; k < 4; ++k)
        b.edge[k] = b.m.addMember(b.corner[k], b.corner[(k + 1) % 4], beam, mat, MemberRole::Beam);
    b.m.panels.push_back({b.corner[0], b.corner[1], b.corner[2], b.corner[3]});
    if (withPiece) {
        // A 2 m steel box offcut dropped from 1 m above the floor.
        const auto box = b.m.addSection(makeSteelBox(st, 0.20, 0.010));
        for (int k = 0; k < 3; ++k) b.piece[k] = b.m.addNode({2.0 + k, 2.5, 4.0});
        b.m.addMember(b.piece[0], b.piece[1], box, mat, MemberRole::Beam);
        b.m.addMember(b.piece[1], b.piece[2], box, mat, MemberRole::Beam);
    }
    return b;
}

}  // namespace

TEST(a_floor_panel_catches_what_falls_on_it_and_carries_its_weight) {
    auto columnLoad = [](DynamicFrame& f, const Bay& b) {
        double n = 0;
        for (std::uint32_t c : b.column) n -= f.member(c).axial;
        return n;
    };
    const Bay empty = bay(false), loaded = bay(true);
    DynamicSettings ds;
    ds.massDamping = 5;
    DynamicFrame f0(empty.m, ds), f1(loaded.m, ds);
    f0.advance(3.0);
    for (int k = 0; k < 40 && !f1.atRest(); ++k) f1.advance(0.1);
    double pieceMass = 0;
    for (std::uint32_t n : loaded.piece) pieceMass += f1.nodeMass(n);
    const double g = loaded.m.gravity.norm();
    // It lies on the floor (half the slab plus half its own depth above the corners' plane) ...
    const double floorZ = 0.25 * (f1.position(loaded.corner[0]).z() + f1.position(loaded.corner[1]).z() +
                                  f1.position(loaded.corner[2]).z() + f1.position(loaded.corner[3]).z());
    for (std::uint32_t n : loaded.piece) CHECK(std::abs(f1.position(n).z() - (floorZ + 0.075 + 0.10)) < 5e-3);
    // ... and its weight goes down the columns.
    const double extra = columnLoad(f1, loaded) - columnLoad(f0, empty);
    CHECK_REL(extra, pieceMass * g, 0.02);
    std::printf("    offcut %.0f kg rests at z = %.3f m; columns carry %.2f kN more (its weight %.2f kN)\n",
                pieceMass, f1.position(loaded.piece[1]).z(), extra / 1e3, pieceMass * g / 1e3);
}

TEST(a_piece_on_a_sloping_slab_holds_below_the_friction_angle_and_slides_above_it) {
    // Static friction (0.5) holds it where it lies while the slope pulls it with less than mu N; past that it slides
    // at g (sin a - mu cos a). (Held back only by a damper, it crept down any slope, never came to rest, and kept
    // the tower cut along one side stepping for minutes.) Nodes don't sleep here, so nothing holds it but friction.
    struct Run {
        double creep = 0, accel = 0;
    };
    auto run = [](double degrees) {
        Model m;
        const Material st = makeSteel();
        const auto mat = m.addMaterial(st);
        const auto beam = m.addSection(makeSteelI(st, 0.40, 0.18, 0.0086, 0.0135));
        const double a = degrees * kPi / 180.0, t = std::tan(a);
        const double xy[4][2] = {{0, 0}, {8, 0}, {8, 6}, {0, 6}};
        std::uint32_t corner[4];
        for (int k = 0; k < 4; ++k) corner[k] = m.addNode({xy[k][0], xy[k][1], 3.0 + xy[k][0] * t}, kFixAll);
        for (int k = 0; k < 4; ++k) m.addMember(corner[k], corner[(k + 1) % 4], beam, mat, MemberRole::Beam);
        m.panels.push_back({corner[0], corner[1], corner[2], corner[3]});
        // A 2 m steel box offcut, across the slope, set down 0.3 m above it.
        const auto box = m.addSection(makeSteelBox(st, 0.20, 0.010));
        std::uint32_t piece[3];
        for (int k = 0; k < 3; ++k) piece[k] = m.addNode({5.5, 2.0 + k, 3.0 + 5.5 * t + 0.3 / std::cos(a) + 0.2});
        m.addMember(piece[0], piece[1], box, mat, MemberRole::Beam);
        m.addMember(piece[1], piece[2], box, mat, MemberRole::Beam);
        DynamicSettings ds;
        ds.nodeSleep = false;
        ds.restTime = 1e9;
        ds.massDamping = 0;  // (air would slow the slide)
        DynamicFrame f(m, ds);
        f.advance(1.2);  // down on it
        const Eigen::Vector3d down(-std::cos(a), 0, -std::sin(a));
        const Eigen::Vector3d p0 = f.position(piece[1]);
        const double v0 = f.velocity(piece[1]).dot(down);
        f.advance(1.0);
        Run r;
        r.creep = (f.position(piece[1]) - p0).dot(down);
        r.accel = f.velocity(piece[1]).dot(down) - v0;
        return r;
    };
    const double g = 9.81, mu = 0.5;
    for (const double deg : {10.0, 20.0, 25.0}) {
        const Run r = run(deg);
        std::printf("    %.0f degrees: moved %.3f mm down the slope in 1 s\n", deg, 1e3 * r.creep);
        CHECK(std::abs(r.creep) < 1e-4);
    }
    for (const double deg : {32.0, 40.0}) {
        const Run r = run(deg);
        const double a = deg * kPi / 180.0, want = g * (std::sin(a) - mu * std::cos(a));
        std::printf("    %.0f degrees: slides at %.2f m/s2 (g (sin a - mu cos a) = %.2f)\n", deg, r.accel, want);
        CHECK_REL(r.accel, want, 0.1);
    }
}

TEST(a_column_piece_on_a_slab_stands_while_its_weight_is_over_its_base_and_tips_past_it) {
    // A flat face resting on a slab holds the turn up to the normal force times its half-width, as on the ground:
    // a 2 m piece of 0.3 m box standing on its end stays as it is while it leans less than asin(2 r / L) = 8.6
    // degrees (its weight's moment about the base inside N r), and tips over past that. (A damper in its place
    // let a joint on a fallen slab turn under any moment, and the pile it was in never came to rest.) Advanced
    // 0.5 ms at a time it stands as well: before the steps of an advance were made equal, that was steps of
    // 0.36 and 0.14 ms in turn, and it bounced on the slab at up to 170 times its weight and fell over.
    struct Run {
        double creep = 0, topZ = 0, force = 0, weight = 0;
    };
    auto run = [](double degrees, double piece) {
        Model m;
        const Material st = makeSteel();
        const auto mat = m.addMaterial(st);
        const auto beam = m.addSection(makeSteelI(st, 0.40, 0.18, 0.0086, 0.0135));
        const double xy[4][2] = {{0, 0}, {8, 0}, {8, 6}, {0, 6}};
        std::uint32_t corner[4];
        for (int k = 0; k < 4; ++k) corner[k] = m.addNode({xy[k][0], xy[k][1], 3.0}, kFixAll);
        for (int k = 0; k < 4; ++k) m.addMember(corner[k], corner[(k + 1) % 4], beam, mat, MemberRole::Beam);
        m.panels.push_back({corner[0], corner[1], corner[2], corner[3]});
        // Its base just on the slab's top (half the slab's thickness over its plane, and the node's radius).
        const Section boxS = makeSteelBox(st, 0.30, 0.012);
        const auto box = m.addSection(boxS);
        const double a = degrees * kPi / 180.0, L = 2.0, z = 3.0 + 0.5 * m.panelThickness + 0.15 + 0.001;
        const auto base = m.addNode({4.0, 3.0, z});
        const auto top = m.addNode({4.0 + L * std::sin(a), 3.0, z + L * std::cos(a)});
        m.addMember(base, top, box, mat, MemberRole::Column);
        DynamicSettings ds;
        ds.nodeSleep = false;
        ds.restTime = 1e9;
        ds.massDamping = 0;
        DynamicFrame f(m, ds);
        auto go = [&](double seconds) {
            if (piece <= 0) return void(f.advance(seconds));
            for (double t = 0; t < seconds - 1e-9; t += piece) f.advance(piece);
        };
        go(1.3);  // on the slab, and settled
        const Eigen::Vector3d p0 = f.position(top);
        Run r;
        r.weight = boxS.A * L * st.density * 9.81;
        for (int k = 0; k < 10; ++k) {
            go(0.1);
            r.force = std::max(r.force, std::abs(f.panelContactForce(base).z() - r.weight));
        }
        r.creep = (f.position(top) - p0).head<2>().norm();
        go(2.0);
        r.topZ = f.position(top).z() - f.position(base).z();
        return r;
    };
    for (const double deg : {3.0, 6.0, 8.0}) {
        const Run r = run(deg, 0);
        std::printf("    leaning %.1f degrees: its top moved %.4f mm in 1 s, %.2f m over its base after 3 s more\n", deg,
                    1e3 * r.creep, r.topZ);
        CHECK(r.creep < 1e-4);
        CHECK(r.topZ > 1.9);
    }
    for (const double deg : {9.5, 12.0, 20.0}) {
        const Run r = run(deg, 0);
        std::printf("    leaning %.1f degrees: its top %.2f m over its base after 3 s more\n", deg, r.topZ);
        CHECK(r.topZ < 0.5);
    }
    const Run r = run(6.0, 0.0005);
    std::printf("    leaning 6 degrees, advanced 0.5 ms at a time: its top moved %.4f mm in 1 s, the slab under it "
                "%.1f N off its weight (%.0f N) at most\n", 1e3 * r.creep, r.force, r.weight);
    CHECK(r.creep < 1e-4);
    CHECK(r.force < 0.01 * r.weight);
    CHECK(r.topZ > 1.9);
}

TEST(a_panel_goes_when_its_supporting_edges_go) {
    const Bay b = bay(false);
    DynamicFrame f(b.m);
    CHECK(f.panelActive(0));
    f.breakMember(b.edge[0]);
    f.advance(1e-4);
    CHECK(f.panelActive(0));  // still spans between edges 1 and 3
    f.breakMember(b.edge[1]);
    f.advance(1e-4);
    CHECK(!f.panelActive(0));
}

TEST(an_overloaded_column_buckles_then_crushes) {
    Model m;
    m.selfWeight = false;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const Section s = makeSteelBox(st, 0.20, 0.008);
    const auto sec = m.addSection(s);
    const auto base = m.addNode({0, 0, 0}, kFixAll);
    const auto top = m.addNode({0, 0, 4}, kFixUx | kFixUy);
    const auto col = m.addMember(base, top, sec, mat, MemberRole::Column);
    DynamicFrame f(m);
    const double Ncr = kPi * kPi * st.E * s.Iz / 16.0;
    const double NcEff = 1.0 / (1.0 / s.Nc + 1.0 / Ncr);
    // Loaded slowly (a sudden load overshoots to twice its static value), below its buckling load it
    // stands.
    for (int k = 1; k <= 50; ++k) {
        f.setNodeForce(top, {0, 0, -0.9 * NcEff * k / 50});
        f.advance(0.01);
    }
    f.advance(0.2);
    CHECK(!f.member(col).buckled);
    CHECK(f.takeEvents().empty());
    // Above it, it buckles: a mechanism of plastic hinges at its ends and middle, which carries less the more it has
    // shortened (k Mp / sqrt(2 s L), k = 4 with both ends fixed; at most that with the full Mp), down to its residual
    // capacity, and once shortened by 30 % it is crushed.
    double tBuckle = -1, tCrush = -1, most = 0, atEnd = 0;
    int releases = 0;
    const double Mp = std::min(s.My, s.Mz);
    for (int k = 1; k <= 400 && tCrush < 0; ++k) {
        f.setNodeForce(top, {0, 0, -std::min(1.1, 0.9 + 0.2 * k / 20) * NcEff});
        f.advance(0.01);
        for (const DynamicEvent& ev : f.takeEvents()) {
            if (ev.kind == DynamicEvent::Kind::Buckled) tBuckle = ev.time;
            if (ev.kind == DynamicEvent::Kind::Crushed) tCrush = ev.time;
            if (ev.kind == DynamicEvent::Kind::Released) ++releases;
        }
        if (tBuckle >= 0 && tCrush < 0) {
            const double shortened = f.member(col).buckledAt - f.member(col).plasticStretch;
            const double cap = shortened > 0 ? std::max(0.3 * NcEff, std::min(NcEff, 4 * Mp / std::sqrt(2 * shortened * 4.0))) : NcEff;
            CHECK(-f.member(col).axial <= cap * (1 + 1e-6));
            most = std::max(most, -f.member(col).axial / NcEff);
            atEnd = -f.member(col).axial / NcEff;
        }
    }
    CHECK(tBuckle >= 0 && tCrush > tBuckle);
    CHECK(most > 0.5);                  // it keeps much of its load at first,
    CHECK(atEnd <= 0.3 * (1 + 1e-6));   // and is down to the residual before it is crushed
    std::printf("    after buckling: up to %.2f of its buckling load, %.2f at the end\n", most, atEnd);
    CHECK(releases == 2);
    CHECK(f.member(col).failure == FailureMode::Buckling);
    std::printf("    buckled at %.3f s, crushed at %.3f s\n", tBuckle, tCrush);
}

TEST(cutting_into_members_weakens_them) {
    Rod r = cantilever();
    const double P = 0.002 * r.EI / (r.L * r.L);
    DynamicSettings ds;
    ds.massDamping = 50;
    DynamicFrame f(r.m, ds);
    f.setNodeForce(r.ids.back(), {0, 0, -P});
    f.advance(3.0);
    const double before = f.displacement(r.ids.back()).z();
    // Half the section left everywhere: half the stiffness, twice the deflection.
    for (std::uint32_t i = 0; i < f.memberCount(); ++i) f.setMemberRemaining(i, 0.5);
    f.advance(4.0);
    CHECK_REL(f.displacement(r.ids.back()).z(), 2 * before, 1e-2);
    // Cut right through, the root lets go and the rest falls away.
    f.setMemberRemaining(0, 0);
    CHECK(f.member(0).failed);
}

TEST(a_slab_that_stays_when_a_beam_goes_passes_its_load_to_the_beams_it_spans_between) {
    // One bay, one storey: an edge beam cut out, its slab still spans between the two beams at right angles to it, and
    // its quarter of the floor's weight goes to them, half to each. Then the beam opposite: they carry the whole slab.
    // Broken, the slab takes all of it with it.
    TowerSpec spec;
    spec.baysX = spec.baysY = 1;
    spec.floors = 1;
    Tower t = designSteelTower(spec);
    t.model.panelBars = t.model.panelDeck = 0;  // a slab that can carry whatever it is left with
    const Model& m = t.model;
    DynamicFrame f(m);
    const double all = f.totalMass();
    auto length = [&](std::uint32_t i) { return (m.nodes[m.members[i].n1].pos - m.nodes[m.members[i].n0].pos).norm(); };
    auto steel = [&](std::uint32_t i) { return m.sections[m.members[i].section].massPerLength * length(i); };
    const std::uint32_t front = t.beams[0], back = t.beams[1], left = t.beams[2], right = t.beams[3];
    CHECK((m.nodes[m.members[front].n1].pos - m.nodes[m.members[back].n1].pos).cwiseAbs().maxCoeff() > 1.0);
    f.breakMember(front);
    f.advance(3.0);
    CHECK(f.panelActive(0));
    CHECK_REL(f.totalMass(), all - steel(front), 1e-9);
    f.breakMember(back);
    f.advance(3.0);
    CHECK(f.panelActive(0));
    CHECK_REL(f.totalMass(), all - steel(front) - steel(back), 1e-9);
    const double floor = -(m.members[front].lineLoad.z() * length(front) + m.members[back].lineLoad.z() * length(back) +
                           m.members[left].lineLoad.z() * length(left) + m.members[right].lineLoad.z() * length(right));
    double carried = 0;
    for (const std::uint32_t c : t.columns) carried -= f.member(c).axial;
    double columns = 0;
    for (const std::uint32_t c : t.columns) columns += steel(c);
    CHECK_REL(carried, floor + 9.81 * (steel(left) + steel(right) + 0.5 * columns), 0.01);
    std::printf("    floor %.0f kN; the columns carry %.0f kN with two beams gone\n", floor / 1e3, carried / 1e3);
    f.breakPanel(0);
    f.advance(0.01);
    CHECK_REL(f.totalMass(), steel(left) + steel(right) + columns, 1e-9);
}

namespace {
// A one-storey steel tower of 3 x 3 bays, its middle slab's panel, and the beam along each of that panel's edges.
struct MiddleSlab {
    Tower t;
    std::size_t panel = 0;
    std::array<std::uint32_t, 4> edge{};
};
MiddleSlab middleSlab(const TowerSpec& spec) {
    MiddleSlab ms{designSteelTower(spec), 0, {}};
    const Model& m = ms.t.model;
    const std::uint32_t a = ms.t.node(1, 1, 1);
    for (std::size_t p = 0; p < m.panels.size(); ++p)
        if (m.panels[p][0] == a) ms.panel = p;
    for (std::size_t k = 0; k < 4; ++k)
        for (const std::uint32_t b : ms.t.beams) {
            const std::uint32_t n = m.panels[ms.panel][k], o = m.panels[ms.panel][(k + 1) % 4];
            if ((m.members[b].n0 == n && m.members[b].n1 == o) || (m.members[b].n0 == o && m.members[b].n1 == n)) ms.edge[k] = b;
        }
    return ms;
}
}  // namespace

TEST(a_slab_without_two_opposite_beams_hangs_on_its_deck_between_the_other_two) {
    // The middle slab of nine, both beams along its deck's ribs cut: one way, 9 m between the other two, it carries
    // 8 (m + m') / L^2 by bending (its hinge lines at midspan and at both beams), less than its load, and goes down
    // until its steel, running on into the slabs beyond, takes the rest: load x L^2 / 8 = m + m' + N d. Taken up
    // suddenly it swings on past that, and stays there (it doesn't spring back).
    TowerSpec spec;
    spec.baysX = spec.baysY = 3;
    spec.floors = 1;
    MiddleSlab ms = middleSlab(spec);
    DynamicFrame f(ms.t.model);
    f.advance(1.0);
    CHECK(f.panelSag(ms.panel) == nullptr);
    f.breakMember(ms.edge[0]);
    f.breakMember(ms.edge[2]);
    f.advance(6.0);
    const DynamicFrame::PanelSag* s = f.panelSag(ms.panel);
    CHECK(s != nullptr && f.panelActive(ms.panel));
    if (!s) return;
    const Model& m = ms.t.model;
    const double L = spec.span, th = m.panelThickness;
    const double bars = m.panelBars * m.panelBarFy, deck = m.panelDeck * m.panelDeckFy;
    const double moment = 0.75 * th * bars * 2 + 0.65 * th * deck;
    CHECK_REL(s->holds, 8 * moment / (L * L), 1e-6);
    CHECK(s->hangs && s->load > s->holds);
    // Where it hangs in balance: its steel at 205 GPa up to yield, stretched 2 (d / L)^2.
    double balance = 0;
    for (double d = 0; d < 1.0; d += 1e-4) {
        const double e = 2 * d * d / (L * L);
        const double n = m.panelBars * std::min(205e9 * e, m.panelBarFy) + m.panelDeck * std::min(205e9 * e, m.panelDeckFy);
        if (moment + n * d >= s->load * L * L / 8) {
            balance = d;
            break;
        }
    }
    std::printf("    %.2f kPa on it, bending carries %.2f; hangs %.0f mm down (in balance at %.0f)\n", s->load / 1e3, s->holds / 1e3,
                1e3 * s->depth, 1e3 * balance);
    CHECK(balance > 0.05 && s->depth > balance && s->depth < 2 * balance);
    CHECK(s->speed == 0);
    CHECK(f.atRest());
    // The slab beyond one of its supports broken, nothing holds it there and it falls.
    std::size_t next = 0;
    for (std::size_t p = 0; p < m.panels.size(); ++p)
        if (m.panels[p][0] == ms.t.node(2, 1, 1)) next = p;
    f.breakPanel(next);
    f.advance(4.0);
    CHECK(!f.panelActive(ms.panel));
}

TEST(no_slab_of_a_falling_tower_is_squeezed_between_its_beams) {
    // A tower felled by its front rows: the beams a slab still lies on close up as the bays fold. Squeezed to
    // 60 % between two corners it falls; kept until its beams broke, it went down to a few per cent while its plate spun.
    TowerSpec spec;
    spec.baysX = spec.baysY = 4;
    spec.floors = 10;
    const Tower t = designSteelTower(spec);
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.detachLoosePieces = true;
    DynamicFrame f(t.model, ds);
    f.startFromStatic(solveStatic(t.model));
    f.advance(0.2);
    for (int j = 0; j < 3; ++j)
        for (int s = 0; s < 3 - j; ++s)
            for (int i = 0; i <= 4; ++i) f.setMemberRemaining(t.column(i, j, s), 0.0);
    double least = 1;
    std::size_t fell = 0;
    for (int k = 0; k < 4 * 60; ++k) {
        f.advance(1.0 / 60);
        for (std::size_t p = 0; p < t.model.panels.size(); ++p) {
            if (!f.panelActive(p)) continue;
            const auto& c = t.model.panels[p];
            for (int j = 1; j < 4; ++j)
                for (int i = 0; i < j; ++i)
                    least = std::min(least, (f.position(c[j]) - f.position(c[i])).norm() / (t.model.nodes[c[j]].pos - t.model.nodes[c[i]].pos).norm());
        }
    }
    for (std::size_t p = 0; p < t.model.panels.size(); ++p) fell += !f.panelActive(p);
    std::printf("    %zu of %zu slabs fell; the shortest side or diagonal of a standing one, %.0f %% of its length\n", fell, t.model.panels.size(), 100 * least);
    CHECK(fell > 10 && fell < t.model.panels.size());
    CHECK(least > 0.55);  // (it looks 120 times a second)
}

TEST(a_slab_stays_up_on_its_deck_or_bars_and_falls_on_its_mesh_alone) {
    // Beams cut from round the middle slab of nine. One along the deck's ribs: they still run from beam to beam, and it
    // stays up. One that the ribs rest on: only the light mesh runs between the edges left, and it tears and falls. A
    // concrete floor (0.18 % of bars each way) stays up without one, and hangs without two.
    TowerSpec spec;
    spec.baysX = spec.baysY = 3;
    spec.floors = 1;
    struct Case { const char* name; int cut[2]; bool concrete, stays; };
    for (const Case& k : {Case{"steel, a beam along the ribs", {0, -1}, false, true}, Case{"steel, a beam they rest on", {1, -1}, false, false},
                          Case{"steel, both beams they rest on", {1, 3}, false, false}, Case{"concrete, one beam", {0, -1}, true, true},
                          Case{"concrete, two opposite", {0, 2}, true, true}}) {
        MiddleSlab ms = k.concrete ? MiddleSlab{} : middleSlab(spec);
        if (k.concrete) {
            TowerSpec cs = concreteTowerSpec();
            cs.baysX = cs.baysY = 3;
            cs.floors = 1;
            MiddleSlab like = middleSlab(spec);
            ms.t = designConcreteTower(cs);
            ms.panel = like.panel;
            const Model& m = ms.t.model;
            for (std::size_t e = 0; e < 4; ++e)
                for (const std::uint32_t b : ms.t.beams) {
                    const std::uint32_t n = m.panels[ms.panel][e], o = m.panels[ms.panel][(e + 1) % 4];
                    if ((m.members[b].n0 == n && m.members[b].n1 == o) || (m.members[b].n0 == o && m.members[b].n1 == n)) ms.edge[e] = b;
                }
        }
        DynamicFrame f(ms.t.model);
        f.advance(0.5);
        for (const int e : k.cut)
            if (e >= 0) f.breakMember(ms.edge[std::size_t(e)]);
        double load = 0, holds = 0, depth = 0;
        for (int j = 0; j < 80; ++j) {
            f.advance(0.05);
            if (const auto* s = f.panelSag(ms.panel)) load = s->load, holds = s->holds, depth = s->depth;
        }
        const bool up = f.panelActive(ms.panel);
        std::printf("    %s: %.2f kPa on it, bending carries %.2f, down %.0f mm: %s\n", k.name, load / 1e3, holds / 1e3, 1e3 * depth,
                    up ? "stays" : "fell");
        CHECK(up == k.stays);
    }
}

TEST(dynamic_fallen_slab_takes_its_load_off_the_beams) {
    // One bay, one storey: two adjacent edge beams break, the slab can't span any more and falls (it becomes
    // debris), so its floor load leaves the other two beams as well: only steel is left.
    TowerSpec spec;
    spec.baysX = spec.baysY = 1;
    spec.floors = 1;
    const Tower t = designSteelTower(spec);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(t.model, ds);
    CHECK(f.panelActive(0));
    f.breakMember(t.beams[0]);  // edge 0 (y = 0)
    f.breakMember(t.beams[2]);  // edge 3 (x = 0)
    f.step(f.stableStep());
    CHECK(!f.panelActive(0));
    double steel = 0;
    const Model& m = t.model;
    for (std::uint32_t i = 0; i < m.members.size(); ++i) {
        if (i == t.beams[0] || i == t.beams[2]) continue;
        const Member& mem = m.members[i];
        steel += m.sections[mem.section].massPerLength * (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm();
    }
    CHECK_REL(f.totalMass(), steel, 1e-9);
}

TEST(a_concrete_hinge_softens_but_holds_until_its_bars_break) {
    // RC cantilever loaded past its plastic moment: the root hinge turns at Mp, then past the softening
    // rotation at the residual moment only, and lets go once it reaches its rotation capacity, not before.
    Model m;
    m.selfWeight = false;
    const Material c = makeConcrete();
    const auto mat = m.addMaterial(c);
    const Section s = makeConcreteRect(c, 0.3, 0.5, 0.02, 0.05, 0.35);
    const auto sec = m.addSection(s);
    const double L = 3.0;
    const auto a = m.addNode({0, 0, 0}, kFixAll), b = m.addNode({L / 2, 0, 0}), tip = m.addNode({L, 0, 0});
    m.addMember(a, b, sec, mat, MemberRole::Beam);
    m.addMember(b, tip, sec, mat, MemberRole::Beam);
    DynamicSettings ds;
    ds.massDamping = 200;
    DynamicFrame f(m, ds);
    f.setNodeForce(tip, {0, 0, -1.1 * s.Mz / L});
    double softMoment = -1, letGoAt = -1, mostHeld = 0;
    for (int k = 0; k < 20000 && letGoAt < 0; ++k) {
        f.step(f.stableStep());
        const DynamicMemberState& st = f.member(0);
        const double rot = std::hypot(st.hinge[0].y, st.hinge[0].z);
        if (st.released[0]) letGoAt = rot;
        else mostHeld = std::max(mostHeld, rot);
        if (!st.released[0] && rot > 0.06 && rot < 0.09) softMoment = std::abs(st.mz[0]);
    }
    CHECK(letGoAt > 0);
    CHECK(mostHeld > 0.09);  // held on well past the softening rotation
    CHECK(letGoAt >= c.rotationCapacity);
    // (a little below: the sagging cantilever carries some axial force)
    CHECK_REL(softMoment, c.residualMoment * s.Mz, 2e-2);
    std::printf("    softened to %.0f kN m (Mp %.0f), let go at %.3f rad\n", softMoment / 1e3, s.Mz / 1e3, letGoAt);
}

TEST(a_pinned_beam_settles_as_simply_supported) {
    Model m;
    m.selfWeight = false;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const Section s = makeSteelI(st, 0.5, 0.25, 0.010, 0.016);
    const auto sec = m.addSection(s);
    const double L = 10.0, w = 20e3;
    const auto a = m.addNode({0, 0, 0}, kFixAll), mid = m.addNode({L / 2, 0, 0}), b = m.addNode({L, 0, 0}, kFixAll);
    m.members.reserve(2);
    m.addMember(a, mid, sec, mat, MemberRole::Beam);
    m.addMember(mid, b, sec, mat, MemberRole::Beam);
    m.members[0].pinned = 1;
    m.members[1].pinned = 2;
    for (Member& mem : m.members) mem.lineLoad = {0, 0, -w};
    DynamicSettings ds;
    ds.massDamping = 20;
    DynamicFrame f(m, ds);
    for (int k = 0; k < 200000 && !f.atRest(); ++k) f.step(f.stableStep());
    CHECK(f.atRest());
    const double expect = 5 * w * L * L * L * L / (384 * st.E * s.Iz);
    CHECK_REL(-(f.position(mid).z()), expect, 1e-2);
    CHECK(std::abs(f.member(0).mz[0]) < 1e-3 * w * L * L && std::abs(f.member(0).my[0]) < 1e-3 * w * L * L);
    std::printf("    midspan %.2f mm (5wL^4/384EI %.2f mm)\n", -f.position(mid).z() * 1e3, expect * 1e3);
}

TEST(a_masonry_pier_holds_below_its_rocking_moment_and_topples_above) {
    // A 3 m brick pier, 1.5 m long and 0.3 m thick, carrying 300 kN, pushed sideways along its length at the
    // top: it holds at 0.8 times the force that rocks it (H h = P d/2 (1 - P/Nc)) and turns over at 1.2 times.
    const Material brick = makeMasonry();
    const Section s = makeMasonryRect(brick, 1.5, 0.3);
    const double h = 3.0, P = 300e3;
    const double rockH = P * 0.75 * (1 - P / s.Nc) / h;
    for (const double share : {0.8, 1.2}) {
        Model m;
        m.selfWeight = false;
        const auto mat = m.addMaterial(brick);
        const auto sec = m.addSection(s);
        const auto base = m.addNode({0, 0, 0}, kFixAll), top = m.addNode({0, 0, h});
        m.addMember(base, top, sec, mat, MemberRole::Wall, Eigen::Vector3d::UnitY());
        DynamicSettings ds;
        ds.massDamping = 30;
        DynamicFrame f(m, ds);
        // Loaded over 3 s, slowly enough not to overshoot.
        bool released = false;
        double rot = 0, t = 0;
        for (int k = 0; k < 400000 && !released && !(t > 3 && f.atRest()); ++k) {
            const double ramp = std::min(t / 3.0, 1.0);
            f.setNodeForce(top, {0, ramp * share * rockH, -ramp * P});
            t += f.stableStep();
            f.step(f.stableStep());
            released = f.member(0).released[0] || f.member(0).released[1];
            rot = std::max(rot, std::hypot(f.member(0).hinge[0].y, f.member(0).hinge[0].z));
        }
        if (share < 1) {
            CHECK(!released);
            CHECK(rot < 1e-3);
        } else {
            CHECK(released);
        }
        std::printf("    %.1f x the rocking force (%.0f kN): %s, hinge %.4f rad\n", share, rockH / 1e3,
                    released ? "turned over" : "holds", rot);
    }
}

TEST(a_node_left_without_members_carries_nothing) {
    // One bay, one storey: the slab falls, then everything at one top corner goes. The corner node is left
    // with no members; it must hold no crumbs of mass or force and stay where it is.
    TowerSpec spec;
    spec.baysX = spec.baysY = 1;
    spec.floors = 1;
    const Tower t = designSteelTower(spec);
    DynamicFrame f(t.model);
    const std::uint32_t corner = t.node(0, 0, 1);
    f.breakMember(t.beams[1]);
    f.breakMember(t.beams[3]);
    f.step(f.stableStep());
    for (std::uint32_t i = 0; i < t.model.members.size(); ++i)
        if (t.model.members[i].n0 == corner || t.model.members[i].n1 == corner) f.breakMember(i);
    const Eigen::Vector3d at = f.position(corner);
    for (int k = 0; k < 200; ++k) f.step(f.stableStep());
    CHECK(f.nodeMass(corner) == 0.0);
    CHECK((f.position(corner) - at).norm() == 0.0);
}

TEST(a_loose_member_leaves_the_frame_whole_with_its_velocity) {
    // A two-member cantilever. With detachLoosePieces, the tip member let go at its root end leaves the frame
    // whole (a Detached event carrying its ends' velocities); a loose piece of two members stays.
    auto build = [](Model& m) {
        m.selfWeight = false;
        const Material st = makeSteel();
        const auto mat = m.addMaterial(st);
        const auto sec = m.addSection(makeSteelBox(st, 0.2, 0.01));
        const auto a = m.addNode({0, 0, 10}, kFixAll), b = m.addNode({3, 0, 10}), c = m.addNode({6, 0, 10});
        m.addMember(a, b, sec, mat, MemberRole::Beam);
        m.addMember(b, c, sec, mat, MemberRole::Beam);
    };
    DynamicSettings ds;
    ds.detachLoosePieces = true;
    {
        Model m;
        build(m);
        DynamicFrame f(m, ds);
        f.applyImpulse(2, {0, 0, 500.0});  // the tip node moves up
        const Eigen::Vector3d v = f.velocity(2);
        f.releaseEnd(1, 0);
        f.step(f.stableStep());
        bool detached = false;
        for (const DynamicEvent& ev : f.takeEvents()) {
            if (ev.kind != DynamicEvent::Kind::Detached) continue;
            detached = true;
            CHECK(ev.member == 1);
            CHECK((ev.velocity[1] - v).norm() < 0.05 * v.norm());
        }
        CHECK(detached);
        CHECK(f.member(1).failed);
        CHECK(!f.member(0).failed);
    }
    {
        Model m;
        build(m);
        DynamicFrame f(m, ds);
        f.releaseEnd(0, 0);  // both members come away together
        f.step(f.stableStep());
        for (const DynamicEvent& ev : f.takeEvents()) CHECK(ev.kind != DynamicEvent::Kind::Detached);
        CHECK(!f.member(0).failed && !f.member(1).failed);
    }
}

TEST(a_light_piece_left_by_a_break_keeps_the_step_and_falls_at_g) {
    // Two heavy steel beams from fixed ends, joined by a short light link. Let go at one end, the link's free end
    // is a 12 kg node on a stiff 1.5 m member, about 4 times stiffer for its mass than anything in the frame as
    // built: without mass scaling it cuts the step by 2. With it, the step stays, and the link let go at both
    // ends falls at g (its extra mass has its weight), as it does without.
    auto build = [](Model& m) {
        const Material st = makeSteel();
        const auto mat = m.addMaterial(st);
        const auto heavy = m.addSection(makeSteelBox(st, 0.5, 0.04)), light = m.addSection(makeSteelBox(st, 0.1, 0.005));
        const auto a = m.addNode({0, 0, 10}, kFixAll), b = m.addNode({3, 0, 10}), c = m.addNode({4.5, 0, 10});
        const auto d = m.addNode({7.5, 0, 10}, kFixAll);
        m.addMember(a, b, heavy, mat, MemberRole::Beam);
        m.addMember(b, c, light, mat, MemberRole::Beam);
        m.addMember(c, d, heavy, mat, MemberRole::Beam);
    };
    double built = 0, unscaled = 0, scaled = 0, zUnscaled = 0, zScaled = 0, mid = 0;
    for (const double scaling : {0.0, 3.0}) {
        Model m;
        build(m);
        DynamicSettings ds;
        ds.massScaling = scaling;
        ds.massScalingBudget = 0.01;  // (a frame of 3.8 t: the link is a large share of it)
        DynamicFrame f(m, ds);
        built = f.stableStep();
        f.releaseEnd(1, 0);
        f.step(f.stableStep());
        (scaling > 0 ? scaled : unscaled) = f.stableStep();
        if (scaling > 0) CHECK(f.scaledMassTotal() > 0 && f.scaledMassTotal() <= ds.massScalingBudget * f.totalMass());
        // Then the other end: the link falls free for 0.3 s.
        f.releaseEnd(1, 1);
        const double t0 = f.time();
        const std::uint32_t ends[2] = {f.memberNode(1, 0), f.memberNode(1, 1)};
        const double z0 = 0.5 * (f.position(ends[0]).z() + f.position(ends[1]).z());
        while (f.time() < t0 + 0.3) f.step(std::min(f.stableStep(), t0 + 0.3 - f.time()));
        const double z = 0.5 * (f.position(ends[0]).z() + f.position(ends[1]).z()) - z0;
        (scaling > 0 ? zScaled : zUnscaled) = z;
        mid = -0.5 * 9.81 * (f.time() - t0) * (f.time() - t0);
    }
    std::printf("    step as built %.4f ms; after the break %.4f ms unscaled, %.4f ms scaled; fell %.4f / %.4f m (free fall %.4f)\n",
                1e3 * built, 1e3 * unscaled, 1e3 * scaled, zUnscaled, zScaled, mid);
    CHECK(unscaled < 0.6 * built);
    CHECK(scaled > 0.99 * built);
    CHECK(std::abs(zScaled - mid) < 0.01 * std::abs(mid));
    CHECK(std::abs(zUnscaled - mid) < 0.01 * std::abs(mid));
}

TEST(mass_scaling_leaves_a_frame_alone_once_all_of_it_has_changed) {
    // A tower's step as built is set by its floor-laden joints. With every floor beam let go at one end, the whole
    // bare frame left is stiffer for its mass: giving the step back would take more than the budget (even a 1 %
    // one), and would change how the frame falls, so nothing is scaled.
    TowerSpec spec;
    spec.baysX = spec.baysY = 2;
    spec.floors = 3;
    const Tower t = designSteelTower(spec);
    double unscaled = 0, scaled = 0;
    for (const double scaling : {0.0, 3.0}) {
        DynamicSettings ds;
        ds.massScaling = scaling;
        ds.massScalingBudget = 0.01;
        DynamicFrame f(t.model, ds);
        for (const std::uint32_t b : t.beams) f.releaseEnd(b, 0);
        f.step(f.stableStep());
        (scaling > 0 ? scaled : unscaled) = f.stableStep();
        if (scaling > 0) CHECK(f.scaledMassTotal() == 0.0);
    }
    std::printf("    step %.4f ms unscaled, %.4f ms scaled\n", 1e3 * unscaled, 1e3 * scaled);
    CHECK(scaled == unscaled);
}

TEST(dynamic_results_do_not_depend_on_the_thread_count) {
    TowerSpec spec;
    spec.floors = 10;
    const Tower t = designSteelTower(spec);
    const SolveResult st = solveStatic(t.model);
    CHECK(st.ok);
    auto run = [&](unsigned threads) {
        dc::setThreadCount(threads);
        DynamicSettings ds;
        ds.groundZ = 0;
        DynamicFrame f(t.model, ds);
        f.startFromStatic(st);
        // The four middle columns cut: the floors over them span 27 m, their connections let go and they fall.
        for (const auto [i, j] : {std::make_pair(1, 1), std::make_pair(2, 1), std::make_pair(1, 2), std::make_pair(2, 2)})
            f.breakMember(t.column(i, j, 0));
        f.advance(1.0);
        std::vector<Vector3d> x;
        for (std::size_t n = 0; n < f.nodeCount(); ++n) x.push_back(f.position(static_cast<std::uint32_t>(n)));
        return x;
    };
    const unsigned before = dc::threadCount();
    const auto one = run(1), many = run(8);
    dc::setThreadCount(before);
    CHECK(one.size() == many.size());
    CHECK(one.size() > t.model.nodes.size());  // some connections did let go
    double diff = 0;
    for (std::size_t n = 0; n < std::min(one.size(), many.size()); ++n) diff = std::max(diff, (one[n] - many[n]).norm());
    CHECK(diff == 0.0);
}

TEST(slab_contacts_are_the_same_from_the_dense_grid_and_the_sorted_one) {
    // Every ground column cut: the floors come down onto each other and the ground, so slabs meet nodes. The
    // dense box of cells and the sorted cell keys (used when a slab is thrown far off) must find the same.
    TowerSpec spec;
    spec.baysX = spec.baysY = 3;
    spec.floors = 6;
    const Tower t = designSteelTower(spec);
    const SolveResult st = solveStatic(t.model);
    CHECK(st.ok);
    auto run = [&](std::size_t gridCells, long& over) {
        DynamicSettings ds;
        ds.groundZ = 0;
        ds.panelGridCells = gridCells;
        DynamicFrame f(t.model, ds);
        f.startFromStatic(st);
        for (int i = 0; i <= spec.baysX; ++i)
            for (int j = 0; j <= spec.baysY; ++j) f.breakMember(t.column(i, j, 0));
        f.advance(2.5);
        over = f.stepTimes().over;
        std::vector<Vector3d> x;
        for (std::size_t n = 0; n < f.nodeCount(); ++n) x.push_back(f.position(static_cast<std::uint32_t>(n)));
        return x;
    };
    long overDense = 0, overSorted = 0;
    const auto dense = run(DynamicSettings{}.panelGridCells, overDense), sorted = run(0, overSorted);
    std::printf("    node over a slab %ld times (dense grid), %ld (sorted)\n", overDense, overSorted);
    CHECK(overDense > 1000);  // the slabs did catch what fell on them
    CHECK(overDense == overSorted);
    CHECK(dense.size() == sorted.size());
    double diff = 0;
    for (std::size_t n = 0; n < std::min(dense.size(), sorted.size()); ++n) diff = std::max(diff, (dense[n] - sorted[n]).norm());
    CHECK(diff == 0.0);
}

// ---- A wrecking ball (Striker) ----

TEST(a_hanging_ball_swings_at_the_pendulum_period) {
    // 12 m of cable, let go 10 degrees out: the period is 2 pi sqrt(L / g) (1 + theta^2 / 16), and a swing loses
    // little energy to the cable's projection.
    Striker s;
    s.cable = 12.0;
    s.anchor = Vector3d(0, 0, 20);
    const double th = 10.0 * kPi / 180.0, g = 9.81;
    s.x = s.anchor + s.cable * Vector3d(std::sin(th), 0, -std::cos(th));
    const double expected = 2 * kPi * std::sqrt(s.cable / g) * (1 + th * th / 16);
    const double e0 = g * s.x.z();
    const double dt = 1e-3;
    double t = 0, firstCross = -1, period = 0, lastX = s.x.x();
    int crossings = 0;
    while (t < 3 * expected && crossings < 3) {
        s.move(dt, {0, 0, -g});
        t += dt;
        if (lastX > 0 && s.x.x() <= 0) {  // through the bottom going -x, once a period
            if (firstCross < 0) firstCross = t;
            else period = t - firstCross;
            ++crossings;
        }
        if (lastX < 0 && s.x.x() >= 0) ++crossings;
        lastX = s.x.x();
    }
    const double e1 = g * s.x.z() + 0.5 * s.v.squaredNorm();
    std::printf("    period %.3f s (pendulum %.3f s), energy kept %.4f\n", period, expected, (e1 - g * 8) / (e0 - g * 8));
    CHECK_NEAR(period, expected, 0.01 * expected);
    CHECK((e1 - g * 8) / (e0 - g * 8) > 0.99);
}

namespace {

// A storey-high column, 4 m, fixed at its base and held at its top against sway and turning (free to shorten), so
// struck at mid-height it acts as a beam fixed at both ends. No gravity: the ball flies level.
struct Post {
    Model m;
    Section s;
    std::uint32_t base = 0, top = 0;
};

Post post(const Material& mat, const Section& sec, const Vector3d& up = Vector3d::UnitY()) {
    Post p;
    p.m.selfWeight = false;
    p.m.gravity = Vector3d::Zero();
    const auto mi = p.m.addMaterial(mat);
    p.s = sec;
    const auto si = p.m.addSection(sec);
    p.base = p.m.addNode({0, 0, 0}, kFixAll);
    p.top = p.m.addNode({0, 0, 4}, kFixUx | kFixUy | kFixRx | kFixRy | kFixRz);
    p.m.addMember(p.base, p.top, si, mi, MemberRole::Column, up);
    return p;
}

// Swings the ball (radius 0.45 m, 2.7 t) at the post's mid-height from the -x side at `speed`, in 1/60 s frames,
// until it has left again or 2 s have passed.
Striker strikePost(DynamicFrame& f, double halfX, double speed) {
    Striker s;
    s.x = Vector3d(-(halfX + s.radius + 0.05), 0, 2);
    s.v = Vector3d(speed, 0, 0);
    for (int k = 0; k < 120; ++k) {
        f.advance(1.0 / 60, s);
        if (!s.carried) s.move(1.0 / 60, f.model().gravity);
        if (s.v.x() < 0 && s.x.x() < -(halfX + s.radius + 0.02)) break;
        if (s.x.x() > 2) break;
    }
    return s;
}

}  // namespace

TEST(a_wrecking_ball_dents_a_concrete_column_and_falls_back) {
    // 0.75 m square column, fc 40 MPa, struck at 2 m/s. The column barely moves, so the blow is the crushing law
    // alone: peak force v sqrt(m k) with k = 2 pi R fc for a dent much shallower than the ball, most of the energy
    // lost to crushing, and a crater of 4/3 a d off the section.
    const Material c = makeConcrete(40e6);
    Post p = post(c, makeConcreteRect(c, 0.75, 0.75, 0.02, 0.05));
    DynamicFrame f(p.m);
    const Striker s = strikePost(f, 0.375, 2.0);
    const double k = 2 * kPi * 0.45 * 40e6, peak = 2.0 * std::sqrt(2700.0 * k), d = peak / k;
    const double crater = 4.0 / 3.0 * std::sqrt(2 * 0.45 * d) * d / p.s.A;
    std::printf("    peak %.2f MN (expected %.2f), back at %.2f m/s, section left %.4f (expected %.4f)\n", s.peakForce / 1e6,
                peak / 1e6, s.v.x(), f.member(0).remaining, 1 - crater);
    CHECK(!f.member(0).failed);
    CHECK_NEAR(s.peakForce, peak, 0.05 * peak);
    CHECK(s.v.x() < 0);          // it bounced
    CHECK(s.v.x() > -0.35 * 2);  // but most of its energy went into crushing
    CHECK(s.blows == 1);
    CHECK_NEAR(f.member(0).remaining, 1 - crater, 0.1 * crater);
}

TEST(a_fast_wrecking_ball_breaks_a_concrete_column_out) {
    // The same column: a blow whose crushing force would pass twice the load that breaks the column (shear at its
    // ends, or hinges at the ends and mid-height) breaks it out, and the ball goes on with it, sharing momentum.
    const Material c = makeConcrete(40e6);
    Post p = post(c, makeConcreteRect(c, 0.75, 0.75, 0.02, 0.05));
    const double breaks = std::min(2 * p.s.Vy, 2 * p.s.Mz * 4 / (2.0 * 2.0));  // shear P/2 at an end; 2 Mp L / (a b)
    const double k = 2 * kPi * 0.45 * 40e6, speed = 2 * breaks / std::sqrt(2700.0 * k);
    DynamicFrame f(p.m);
    const Striker s = strikePost(f, 0.375, speed);
    const auto events = f.takeEvents();
    // Crushing up to the breaking force took F^2 / 2k of the ball's energy; then it shares with the column's mass.
    const double mm = p.s.massPerLength * 4;
    const double atBreak = std::sqrt(speed * speed - breaks * breaks / (2700 * k)), shared = 2700 * atBreak / (2700 + mm);
    std::printf("    breaks at %.2f MN; struck at %.1f m/s: peak %.2f MN, ball on at %.2f m/s (expected %.2f)\n",
                breaks / 1e6, speed, s.peakForce / 1e6, s.v.x(), shared);
    CHECK(f.member(0).failed);
    CHECK(s.broken == 1);
    CHECK_NEAR(s.peakForce, breaks, 0.03 * breaks);
    CHECK(!events.empty() && events.back().kind == DynamicEvent::Kind::Removed);
    CHECK(!events.empty() && (events.back().velocity[0] - s.v).norm() < 1e-9);  // the piece flies on with the ball
    CHECK_NEAR(s.v.x(), shared, 0.03 * shared);
}

TEST(a_wrecking_ball_knocks_a_loaded_brick_pier_over) {
    // The 3 m brick pier of the rocking test, 1.5 m long, 0.3 m thick, carrying 300 kN, struck on its face at
    // 6 m/s. Out of plane it rocks on its 0.3 m: hinged at its ends and under the ball, it takes about 2 Mp L /
    // (a b) with Mp = P t/2 (1 - P/Nc), about 105 kN, so it goes at once and the ball shares its momentum.
    const Material brick = makeMasonry();
    Model m;
    m.selfWeight = false;
    m.gravity = Vector3d::Zero();
    const auto mi = m.addMaterial(brick);
    const Section s = makeMasonryRect(brick, 1.5, 0.3);
    const auto si = m.addSection(s);
    const auto base = m.addNode({0, 0, 0}, kFixAll);
    const auto top = m.addNode({0, 0, 3}, kFixUx | kFixUy | kFixRx | kFixRy | kFixRz);
    m.addMember(base, top, si, mi, MemberRole::Wall, Vector3d::UnitY());  // length along y, thickness along x
    DynamicSettings ds;
    ds.massDamping = 30;
    DynamicFrame f(m, ds);
    f.setNodeForce(top, {0, 0, -300e3});
    f.advance(1.0);
    CHECK(!f.member(0).failed);
    Striker b;
    b.x = Vector3d(-(0.15 + b.radius + 0.05), 0, 1.5);
    b.v = Vector3d(6, 0, 0);
    for (int k = 0; k < 60 && !f.member(0).failed; ++k) f.advance(1.0 / 60, b);
    const double mm = s.massPerLength * 3, shared = 2700 * 6.0 / (2700 + mm);
    const double Mp = 300e3 * 0.15 * (1 - 300e3 / s.Nc), Pc = 2 * Mp * 3 / (1.5 * 1.5);
    std::printf("    peak %.0f kN (mechanism %.0f kN), ball on at %.2f m/s (shared %.2f)\n", b.peakForce / 1e3, Pc / 1e3,
                b.v.x(), shared);
    CHECK(f.member(0).failed);
    CHECK(f.member(0).failure == FailureMode::Bending);
    CHECK_NEAR(b.peakForce, Pc, 0.15 * Pc);
    CHECK_NEAR(b.v.x(), shared, 0.03 * shared);
}

TEST(a_wrecking_ball_moves_a_free_beam_keeping_momentum) {
    // A loose 2 m steel box beam, nothing holding it, struck off-centre at 1 m/s: ball and beam together keep the
    // ball's momentum (the force reaches the ends as the equivalent nodal loads, which sum to it).
    const Material st = makeSteel();
    Model m;
    m.selfWeight = false;
    m.gravity = Vector3d::Zero();
    const auto mi = m.addMaterial(st);
    const auto si = m.addSection(makeSteelBox(st, 0.3, 0.012));
    const auto a = m.addNode({0, -1, 0}), c = m.addNode({0, 1, 0});
    m.addMember(a, c, si, mi, MemberRole::Beam);
    DynamicFrame f(m);
    Striker b;
    b.x = Vector3d(-(0.15 + b.radius + 0.05), 0.4, 0);
    b.v = Vector3d(1, 0, 0);
    const double p0 = b.mass * b.v.x();
    for (int k = 0; k < 60; ++k) {
        f.advance(1.0 / 60, b);
        if (!b.carried) b.move(1.0 / 60, f.model().gravity);
    }
    double p1 = b.mass * b.v.x();
    for (std::uint32_t n = 0; n < f.nodeCount(); ++n) p1 += f.nodeMass(n) * f.velocity(n).x();
    std::printf("    momentum before %.1f, after %.1f N s (ball %.3f m/s, beam ends %.3f / %.3f m/s)\n", p0, p1, b.v.x(),
                f.velocity(a).x(), f.velocity(c).x());
    CHECK(b.blows >= 1);
    CHECK(!f.member(0).failed);
    CHECK_NEAR(p1, p0, 0.01 * p0);
    CHECK(f.velocity(c).x() > f.velocity(a).x());  // struck nearer this end, it turns
}

TEST(a_wrecking_ball_swung_into_the_walkup_knocks_out_a_pier) {
    // The game's brick walk-up, set up as the game does. A ball hung 0.3 m clear of the front wall's second
    // ground-storey pier touches nothing; hauled back 40 degrees on 15 m of cable and let go, it reaches the wall
    // at about 8 m/s and knocks the pier out, and everything stays finite.
    const Walkup w = designWalkup(WalkupSpec{});
    const SolveResult st = solveStatic(w.model);
    CHECK(st.ok);
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.detachLoosePieces = true;
    DynamicFrame f(w.model, ds);
    f.startFromStatic(st);
    f.advance(0.2);
    f.takeEvents();
    const std::uint32_t pier = w.wall(0, 1, 0);
    Vector3d a, b;
    Eigen::Matrix3d E;
    f.memberFrame(pier, a, b, E);
    const Vector3d mid = 0.5 * (a + b);
    Striker s;
    s.cable = 15.0;
    s.groundZ = 0.0;
    const Vector3d hang(mid.x(), -(0.5 * w.thickness[0] + s.radius + 0.3), mid.z());
    s.anchor = hang + Vector3d(0, 0, s.cable);
    s.x = hang;
    auto finite = [&] {
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n)
            if (!f.position(n).allFinite()) return false;
        return s.x.allFinite() && s.v.allFinite();
    };
    auto run = [&](double seconds) {
        for (int k = 0; k < int(seconds * 60); ++k) {
            f.advance(1.0 / 60, s);
            if (!s.carried) s.move(1.0 / 60, f.model().gravity);
        }
    };
    run(2.0);
    std::printf("    hanging: %d blows, ball at (%.2f, %.2f, %.2f), %s\n", s.blows, s.x.x(), s.x.y(), s.x.z(),
                finite() ? "finite" : "NOT FINITE");
    CHECK(s.blows == 0);
    CHECK(finite());
    const double th = 40.0 * kPi / 180.0;
    s.x = s.anchor + s.cable * Vector3d(0, -std::sin(th), -std::cos(th));
    s.v.setZero();
    double fastest = 0;
    for (int k = 0; k < 4 * 60 && !f.member(pier).failed; ++k) {
        fastest = std::max(fastest, s.v.norm());
        f.advance(1.0 / 60, s);
        if (!s.carried) s.move(1.0 / 60, f.model().gravity);
    }
    run(1.0);
    std::printf("    swung: %.1f m/s at most, peak %.0f kN, %d blows, %d broken, pier %s; %s\n", fastest, s.peakForce / 1e3,
                s.blows, s.broken, f.member(pier).failed ? "out" : "standing", finite() ? "finite" : "NOT FINITE");
    CHECK(f.member(pier).failed);
    CHECK(finite());
    CHECK(fastest > 7.5);
}

TEST(a_ball_let_go_falls_free_and_the_brake_stops_it) {
    // Hanging still on 5 m of cable, the drum's brake let off: it falls at g, paying out cable. Braked at three
    // times its weight after 1 s, it slows at 2 g and stops v^2 / 4g further down.
    const double g = 9.81;
    Striker s;
    s.anchor = Vector3d(0, 0, 40);
    s.cable = 5.0;
    s.x = Vector3d(0, 0, 35);
    s.maxTension = 0.0;
    const double dt = 1e-3;
    for (int k = 0; k < 1000; ++k) s.move(dt, {0, 0, -g});
    const double vFree = -s.v.z(), dropped = 35 - s.x.z(), cableFree = s.cable;
    s.maxTension = 3 * s.mass * g;
    s.cableImpulse.setZero();
    const double zBrake = s.x.z();
    for (int k = 0; k < 3000 && s.v.z() < -1e-6; ++k) s.move(dt, {0, 0, -g});
    const double stop = zBrake - s.x.z(), expect = vFree * vFree / (4 * g);
    std::printf("    free: %.2f m/s after 1 s (g t %.2f), %.2f m down, cable %.2f m; braked: stops in %.2f m (v^2/4g %.2f)\n",
                vFree, g, dropped, cableFree, stop, expect);
    CHECK_NEAR(vFree, g, 0.01 * g);
    CHECK_NEAR(dropped, 0.5 * g, 0.02 * g);
    CHECK_NEAR(cableFree, 5 + 0.5 * g, 0.02 * g);
    CHECK_NEAR(stop, expect, 0.03 * expect);
}

TEST(the_winch_reels_the_ball_in_only_while_it_can_pull_it) {
    const double g = 9.81;
    Striker s;
    s.anchor = Vector3d(0, 0, 30);
    s.cable = 10.0;
    s.x = Vector3d(0, 0, 20);
    s.cableRate = -1.0;
    s.reelPull = 2 * s.mass * g;
    const double dt = 1e-3;
    Striker w = s;
    for (int k = 0; k < 3000; ++k) s.move(dt, {0, 0, -g});
    // Pulling twice its weight it speeds the line up at g, to 1 m/s in 1/g s, then carries its weight.
    const double rose = s.x.z() - 20, tension = s.tension, expect = 3.0 - 1.0 / (2 * g);
    w.reelPull = 0.5 * w.mass * g;  // a winch too weak to lift it: the drum holds
    for (int k = 0; k < 1000; ++k) w.move(dt, {0, 0, -g});
    std::printf("    reeled 3 s at 1 m/s: rose %.3f m (expected %.3f), tension %.0f N (weight %.0f); a weak winch: "
                "moved %.4f m\n", rose, expect, tension, s.mass * g, w.x.z() - 20);
    CHECK_NEAR(rose, expect, 0.01);
    CHECK_NEAR(tension, s.mass * g, 0.02 * s.mass * g);
    CHECK(std::abs(w.x.z() - 20) < 1e-3);
}

TEST(the_cable_impulse_is_what_moves_the_ball_beyond_gravity) {
    // The boom's tip swept sideways at 2 m/s for 3 s with the ball hanging: the ball follows, and the impulse the
    // cable put on it is its momentum change less gravity's (the tip gets the opposite).
    const double g = 9.81;
    Striker s;
    s.anchor = Vector3d(0, 0, 30);
    s.cable = 12.0;
    s.x = Vector3d(0, 0, 18);
    s.anchorV = Vector3d(2, 0, 0);
    const Vector3d p0 = s.mass * s.v;
    const double dt = 1e-3, T = 3.0;
    for (int k = 0; k < int(T / dt); ++k) s.move(dt, {0, 0, -g});
    const Vector3d expect = s.mass * s.v - p0 - s.mass * Vector3d(0, 0, -g) * T;
    std::printf("    cable impulse (%.0f, %.0f, %.0f) N s, momentum less gravity (%.0f, %.0f, %.0f); ball at x %.2f m\n",
                s.cableImpulse.x(), s.cableImpulse.y(), s.cableImpulse.z(), expect.x(), expect.y(), expect.z(), s.x.x());
    CHECK((s.cableImpulse - expect).norm() < 1e-6 * expect.norm() + 1e-3);
    CHECK(s.x.x() > 3.0);  // it came along
}

TEST(a_wrecking_ball_folds_a_steel_column_which_stays_attached) {
    // A 300 mm steel box column (12 mm walls), 4 m, struck at mid-height at 6 m/s. Past its mechanism load (2 Mp L /
    // (a b) = 2 Mp here) it folds instead of breaking out: the kink goes in about as far as the ball's energy,
    // less what the column stored elastically up to that load and the crushing, lets it, at that load. It stays in
    // the frame: the fold's hinges are in the column, and only the kink can tear it (at 0.4 rad).
    const Material st = makeSteel();
    Post p = post(st, makeSteelBox(st, 0.3, 0.012));
    DynamicFrame f(p.m);
    const Striker s = strikePost(f, 0.15, 6.0);
    const auto events = f.takeEvents();
    const double mech = 2 * p.s.Mz * 4 / (2.0 * 2.0);
    const double I = p.s.Iz, k = 192 * st.E * I / 64.0;
    const double energy = 0.5 * 2700 * 36 - mech * mech / (2 * k) - 0.5 * 2700 * s.v.squaredNorm();
    const double depth = energy / mech;
    std::printf("    mechanism %.2f MN, peak %.2f MN; fold %.1f mm (energy / load %.1f mm), ball back at %.2f m/s\n",
                mech / 1e6, s.peakForce / 1e6, 1e3 * f.member(0).foldDepth, 1e3 * depth, s.v.x());
    CHECK(f.member(0).folded);
    CHECK(!f.member(0).failed);
    CHECK(!f.member(0).released[0] && !f.member(0).released[1]);
    CHECK(!events.empty() && events.front().kind == DynamicEvent::Kind::Folded);
    CHECK_NEAR(s.peakForce, mech, 0.1 * mech);
    CHECK_NEAR(f.member(0).foldDepth, depth, 0.25 * depth);
    Vector3d kink;
    CHECK(f.memberKink(0, kink) && kink.x() > 0.5 * depth);  // pushed the way the ball went
}

TEST(a_folded_column_gives_way_at_its_mechanism_load_from_any_side) {
    // The column above, struck harder (11 m/s): the fold goes in about three times as far, turning its ends 0.08 rad
    // (past the 0.05 its connections take, but those hinges are in the column), and it stays. A folded member is a
    // mechanism, so it never holds the ball with more than its mechanism's load: never the crushing strength of
    // solid steel. Then the same column, folded by a first blow from -x, struck again from -y: it folds that way
    // too, at its load that way.
    const Material st = makeSteel();
    {
        Post p = post(st, makeSteelBox(st, 0.3, 0.012));
        DynamicFrame f(p.m);
        const Striker s = strikePost(f, 0.15, 11.0);
        const double mech = 2 * p.s.Mz * 4 / (2.0 * 2.0);
        std::printf("    at 11 m/s: peak %.2f MN (mechanism %.2f), fold %.0f mm, ends let go %d %d, failed %d\n",
                    s.peakForce / 1e6, mech / 1e6, 1e3 * f.member(0).foldDepth, int(f.member(0).released[0]),
                    int(f.member(0).released[1]), int(f.member(0).failed));
        CHECK(f.member(0).folded && !f.member(0).failed);
        CHECK(!f.member(0).released[0] && !f.member(0).released[1]);
        CHECK(s.peakForce < 1.15 * mech);
    }
    Post p = post(st, makeSteelBox(st, 0.3, 0.012));
    DynamicFrame f(p.m);
    strikePost(f, 0.15, 6.0);
    const double first = f.member(0).foldDepth;
    // From -y now, at the same height, the ball's centre in line with the kink.
    Vector3d kink;
    f.memberKink(0, kink);
    Striker s;
    s.x = Vector3d(kink.x(), -(0.15 + s.radius + 0.05), 2);
    s.v = Vector3d(0, 6.0, 0);
    for (int k = 0; k < 120; ++k) {
        f.advance(1.0 / 60, s);
        if (!s.carried) s.move(1.0 / 60, f.model().gravity);
        if (s.v.y() < 0 && s.x.y() < -(0.15 + s.radius + 0.02)) break;
        if (s.x.y() > 2) break;
    }
    const double mech = 2 * p.s.Mz * 4 / (2.0 * 2.0);
    Vector3d after;
    const bool still = f.memberKink(0, after);
    std::printf("    folded %.0f mm from -x, then struck from -y: peak %.2f MN (mechanism %.2f), kink now (%.0f, %.0f) mm\n",
                1e3 * first, s.peakForce / 1e6, mech / 1e6, 1e3 * after.x(), 1e3 * after.y());
    CHECK(s.peakForce < 1.15 * mech);
    CHECK(!still || after.y() > 0.02);  // it gave way to +y (or tore off)
}

namespace {

// One 4 x 4 m bay of a concrete floor 3 m up: four columns, four edge beams, a 150 mm slab (fc 30 MPa) on them.
struct SlabBay {
    Model m;
};

SlabBay slabBay() {
    SlabBay b;
    const Material c = makeConcrete(30e6);
    const auto mi = b.m.addMaterial(c);
    const auto col = b.m.addSection(makeConcreteRect(c, 0.4, 0.4, 0.02, 0.04));
    const auto bm = b.m.addSection(makeConcreteRect(c, 0.5, 0.3, 0.015, 0.04));
    std::uint32_t top[4];
    const double xy[4][2] = {{0, 0}, {4, 0}, {4, 4}, {0, 4}};
    for (int k = 0; k < 4; ++k) {
        const auto g = b.m.addNode({xy[k][0], xy[k][1], 0}, kFixAll);
        top[k] = b.m.addNode({xy[k][0], xy[k][1], 3});
        b.m.addMember(g, top[k], col, mi, MemberRole::Column, Vector3d::UnitX());
    }
    for (int k = 0; k < 4; ++k) b.m.addMember(top[k], top[(k + 1) % 4], bm, mi, MemberRole::Beam);
    b.m.panels.push_back({top[0], top[1], top[2], top[3]});
    b.m.panelThickness = 0.15;
    b.m.panelStrength = 30e6;
    b.m.panelLift = 0.25 + 0.075;  // on top of the 500 mm beams
    return b;
}

}  // namespace

TEST(a_ball_rests_on_a_concrete_slab_and_breaks_it_when_dropped) {
    // Set down on the slab, its 26 kN is well under what breaks it: the fan of yield lines a point load breaks a
    // slab with, 2 pi m, with m from the minimum reinforcement (0.18 %): 77 kN. Dropped from 3 m it breaks it: it
    // takes the quarter of the panel under it along (the two at m v / (m + mq), the rest lost to crushing) and they
    // go on together against the fan's load till the slab has bent half its thickness more, and breaks.
    const SlabBay b = slabBay();
    const double top = 3 + b.m.panelLift + 0.075;
    const double m = 0.0018 * 0.15 * 420e6 * 0.9 * 0.12, cap = 2 * kPi * m;
    {
        DynamicFrame f(b.m);
        f.advance(0.5);
        Striker s;
        s.x = Vector3d(2, 2, top + s.radius + 0.01);
        for (int k = 0; k < 120; ++k) {
            f.advance(1.0 / 60, s);
            if (!s.carried) s.move(1.0 / 60, f.model().gravity);
        }
        std::printf("    set down: on the slab at %.3f m (top %.3f), %s, peak %.1f kN (breaks at %.1f kN)\n",
                    s.x.z() - s.radius, top, f.panelActive(0) ? "slab whole" : "SLAB BROKEN", s.peakForce / 1e3, cap / 1e3);
        CHECK(f.panelActive(0));
        CHECK(std::abs(s.x.z() - s.radius - top) < 0.02);
    }
    {
        DynamicFrame f(b.m);
        f.advance(0.5);
        Striker s;
        s.x = Vector3d(2, 2, top + s.radius + 3.0);
        const double vHit = std::sqrt(2 * 9.81 * 3.0), mq = 0.25 * 16 * 0.15 * 2400;
        for (int k = 0; k < 120 && f.panelActive(0); ++k) {
            f.advance(1.0 / 120, s);
            if (!s.carried) s.move(1.0 / 120, f.model().gravity);
        }
        const double together = 2700 * vHit / (2700 + mq);
        const double expect = std::sqrt(together * together - 2 * cap * 0.075 / (2700 + mq));
        std::printf("    dropped 3 m: hits at %.2f m/s, %s, peak %.1f kN, ball on at %.2f m/s (expected %.2f)\n", vHit,
                    f.panelActive(0) ? "SLAB WHOLE" : "slab broken", s.peakForce / 1e3, -s.v.z(), expect);
        CHECK(!f.panelActive(0));
        CHECK(s.broken == 1);
        CHECK_NEAR(s.peakForce, cap, 0.1 * cap);
        CHECK_NEAR(-s.v.z(), expect, 0.1 * expect);
    }
}

TEST(a_concrete_core_stands_and_its_slabs_rest_on_its_walls) {
    TowerSpec spec;
    spec.floors = 4;
    spec.core = true;
    const Tower t = designSteelTower(spec);
    CHECK(t.coreI0 == 1 && t.coreI1 == 3 && t.coreJ0 == 1 && t.coreJ1 == 3);
    CHECK(t.column(1, 1, 0) == Tower::kNone && t.column(2, 2, 0) != Tower::kNone);  // the wall at its corner, a column inside
    CHECK(t.walls.size() == 4u * 4u * 4u);                                          // 4.5 m strips, 18 m faces, 4 storeys
    CHECK(t.wallThickness.front() >= 0.25 - 1e-9);
    const SolveResult st = solveStatic(t.model);
    CHECK(st.ok);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(t.model, ds);
    f.startFromStatic(st);
    f.advance(1.0);
    double fastest = 0;
    for (std::uint32_t n = 0; n < f.nodeCount(); ++n) fastest = std::max(fastest, f.velocity(n).norm());
    std::size_t active = 0;
    for (std::size_t p = 0; p < t.model.panels.size(); ++p) active += f.panelActive(p) ? 1 : 0;
    std::printf("    walls %.0f mm; fastest node %.4f m/s, %zu of %zu slabs\n", 1e3 * t.wallThickness.front(), fastest, active,
                t.model.panels.size());
    CHECK(fastest < 1e-3);
    CHECK(active == t.model.panels.size());  // the slabs along the core rest on its bands, through the strips' nodes
    // A slab inside the core spans between its two wall edges, or its two beam edges and walls: with a band gone on its
    // front wall and one on its left, it has neither pair and falls.
    std::size_t inside = t.model.panels.size();
    for (std::size_t p = 0; p < t.model.panels.size(); ++p)
        if (t.model.panels[p][0] == t.node(1, 1, 1)) inside = p;
    CHECK(inside < t.model.panels.size());
    std::uint32_t front = Tower::kNone, left = Tower::kNone;
    for (const std::uint32_t b : t.bands) {
        const Vector3d a = t.model.nodes[t.model.members[b].n0].pos, c = t.model.nodes[t.model.members[b].n1].pos;
        if (std::abs(a.z() - 4.0) > 0.01) continue;
        if (std::abs(a.y() - 9.0) < 0.01 && std::abs(c.y() - 9.0) < 0.01 && std::max(a.x(), c.x()) < 13.0) front = b;
        if (std::abs(a.x() - 9.0) < 0.01 && std::abs(c.x() - 9.0) < 0.01 && std::max(a.y(), c.y()) < 13.0) left = b;
    }
    CHECK(front != Tower::kNone && left != Tower::kNone);
    f.breakMember(front);
    f.advance(0.01);
    CHECK(f.panelActive(inside));
    f.breakMember(left);
    f.advance(0.01);
    CHECK(!f.panelActive(inside));
}

TEST(a_block_of_flats_stands_and_a_felling_notch_tips_all_of_it) {
    // The 12-storey concrete cross-wall block. Standing, it is at rest on its walls with every slab up. A cut through
    // the ground storey's front wall and the cross walls' front ends leaves it standing on the rest. A felling notch
    // (the front wall and the cross walls' front 7.5 m of their 12, three storeys high) tips the whole block toward the
    // front: its back wall's roof moves forward with the front's, held to it by the cross walls, instead of the part
    // over the notch dropping away from the rest as a frame's bays do.
    const Block b = designBlock(BlockSpec{});
    CHECK(b.strips == 5 && b.piers == 6 && b.wallsPerStorey() == 9);
    CHECK(b.thickness.front() >= 0.18 - 1e-9 && b.wallUse < 0.5);
    CHECK(b.wall(0, 0, 0) != Block::kNone && b.wall(7, 5, 11) != Block::kNone && b.wall(7, 6, 0) == Block::kNone);
    CHECK(b.facade.size() == b.model.members.size() && b.facade[b.wall(7, 0, 0)] && !b.facade[b.wall(3, 0, 0)]);
    const SolveResult st = solveStatic(b.model);
    CHECK(st.ok);
    DynamicSettings ds;
    ds.groundZ = 0;
    ds.detachLoosePieces = true;
    auto roofLean = [&](const DynamicFrame& f, double y) {  // the cross walls' roof nodes on line y: mean move along y
        double sum = 0;
        int n = 0;
        for (std::uint32_t k = 0; k < b.model.nodes.size(); ++k) {
            const Vector3d p = b.model.nodes[k].pos;
            if (std::abs(p.z() - 33.6) > 1e-6 || std::abs(p.y() - y) > 1e-6 || f.nodeMass(k) <= 0) continue;
            if (std::abs(p.x() / 6.0 - std::round(p.x() / 6.0)) > 1e-6) continue;
            sum += f.position(k).y() - p.y();
            ++n;
        }
        return n ? sum / n : 0.0;
    };
    {
        DynamicFrame f(b.model, ds);
        f.startFromStatic(st);
        for (int w = 0; w <= 6; ++w) f.breakMember(b.wall(w, 0, 0));
        for (int k = 0; k < 6; ++k) f.breakMember(b.wall(7, k, 0));
        f.advance(2.0);
        double fastest = 0;
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n) fastest = std::max(fastest, f.velocity(n).norm());
        std::printf("    front ends cut: fastest node %.4f m/s, back roof moved %.3f m\n", fastest, roofLean(f, 12.0));
        CHECK(fastest < 0.05);
        CHECK(std::abs(roofLean(f, 12.0)) < 0.05);
    }
    DynamicFrame f(b.model, ds);
    f.startFromStatic(st);
    for (int s = 0; s < 3; ++s) {
        for (int w = 0; w <= 6; ++w)
            for (int k = 0; k <= 2; ++k) f.breakMember(b.wall(w, k, s));
        for (int k = 0; k < 6; ++k) f.breakMember(b.wall(7, k, s));
    }
    f.advance(3.0);
    const double front = roofLean(f, 0.0), back = roofLean(f, 12.0);
    std::printf("    notch: after 3 s the roof's front line moved %.2f m, its back %.2f m (toward the front: negative)\n", front, back);
    CHECK(back < -3.0);                 // the back leans over too
    CHECK(std::abs(front - back) < 2.0);  // with the front: one piece
}

TEST(a_steel_tower_carries_its_floors_round_any_one_lost_column_and_an_under_designed_one_does_not) {
    // The alternate-path check of GSA 2016 and UFC 4-023-03 (nonlinear dynamic): under 1.2 D + 0.5 L, a ground
    // column is taken out at once, and the floors over it must hang on what is left without the bays round it
    // coming down. The 10-storey steel tower as designed (its slabs diaphragms, its beams' connections RBS-type):
    // an interior, an edge and a corner column, each in turn. Its floors sag over the lost column and come to rest,
    // nothing else gives way. The same tower designed for 0.6 of its loads and loaded fully: the columns beside a
    // lost edge column buckle and the bays round it fall. (The concrete tower isn't designed for it, and doesn't pass:
    // at this load the ends of the beams over a lost interior column fail in shear. docs/structure-solver.md.)
    struct Lost {
        double sag = 0, fastest = 0;
        int gaveWay = 0;  // members failed, let go or buckled, besides the cut
        int slabs = 0;    // fallen
    };
    auto lose = [](double under, int i, int j, double seconds) {
        TowerSpec spec;
        spec.floors = 10;
        TowerSpec designed = spec;
        designed.deadLoad *= under;
        designed.liveLoad *= under;
        Tower t = designSteelTower(designed);
        const double gsa = (1.2 * spec.deadLoad + 0.5 * spec.liveLoad) / t.serviceLoad;
        for (const std::uint32_t b : t.beams) t.model.members[b].lineLoad *= gsa;
        const SolveResult st = solveStatic(t.model);
        CHECK(st.ok);
        DynamicSettings ds;
        ds.groundZ = 0;
        ds.detachLoosePieces = true;
        DynamicFrame f(t.model, ds);
        f.startFromStatic(st);
        const std::uint32_t cut = t.column(i, j, 0), roof = t.node(i, j, spec.floors);
        f.breakMember(cut);
        f.advance(seconds);
        Lost r;
        r.sag = t.model.nodes[roof].pos.z() - f.position(roof).z();
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n) r.fastest = std::max(r.fastest, f.velocity(n).norm());
        for (std::uint32_t m = 0; m < f.memberCount(); ++m) {
            const DynamicMemberState& s = f.member(m);
            if (m != cut && (s.failed || s.released[0] || s.released[1] || s.buckled)) ++r.gaveWay;
        }
        for (std::size_t p = 0; p < t.model.panels.size(); ++p) r.slabs += !f.panelActive(p);
        std::printf("    %scolumn (%d, %d) lost: after %.0f s the roof over it is %.2f m down, fastest node %.3f m/s, %d members "
                    "gave way, %d slabs fell\n",
                    under < 1 ? "under-designed, " : "", i, j, seconds, r.sag, r.fastest, r.gaveWay, r.slabs);
        return r;
    };
    for (const auto [i, j] : {std::make_pair(2, 2), std::make_pair(2, 0), std::make_pair(0, 0)}) {
        const Lost r = lose(1.0, i, j, 8.0);
        CHECK(r.gaveWay == 0 && r.slabs == 0);
        CHECK(r.sag > 0.05 && r.sag < 1.5);
        CHECK(r.fastest < 0.1);
    }
    const Lost weak = lose(0.6, 2, 0, 5.0);
    CHECK(weak.gaveWay > 20);
    // The floors round it come down. (Their slabs torn off it, the bare frame over the lost column can stay hanging.)
    CHECK(weak.sag > 2.0 && weak.slabs >= 20);
}

TEST(a_heated_member_pushes_on_what_holds_its_ends_and_softens) {
    // A steel beam fixed at both ends, heated: held at its length, it pushes on its ends with EA alpha dT; at half its
    // stiffness, with half that. A change too small to matter is kept until the changes add up.
    Span sp = span(kFixAll);
    DynamicSettings ds;
    ds.massDamping = 470;
    ds.fracture = false;
    DynamicFrame f(sp.m, ds);
    const double EA = makeSteel().E * sp.s.A, eps = 2e-4;  // about 17 K over ambient
    for (std::uint32_t i = 0; i < 2; ++i) f.setMemberFire(i, 1, 1, 1, eps);
    f.advance(0.2);
    for (std::uint32_t i = 0; i < 2; ++i) CHECK_REL(f.member(i).axial, -EA * eps, 1e-3);
    for (std::uint32_t i = 0; i < 2; ++i) f.setMemberFire(i, 1, 1, 0.5, eps);
    f.advance(0.2);
    for (std::uint32_t i = 0; i < 2; ++i) CHECK_REL(f.member(i).axial, -0.5 * EA * eps, 1e-3);
    f.setMemberFire(0, 0.996, 1, 0.5, eps + 5e-6);  // under 1 % and 1e-5: kept for later
    CHECK_NEAR(f.member(0).fireStrength, 1.0, 1e-12);
    CHECK_NEAR(f.member(0).thermalStrain, eps, 1e-12);
    f.setMemberFire(0, 0.98, 1, 0.5, eps + 2e-5);
    CHECK_NEAR(f.member(0).fireStrength, 0.98, 1e-12);
    CHECK_NEAR(f.member(0).thermalStrain, eps + 2e-5, 1e-12);
}

TEST(a_beam_end_a_piece_bears_on_in_turn_settles_in_balance) {
    // A 9 m steel cantilever's free end just under the edge of a piece lying on something else: the piece bears on
    // the end (977 kg of it) while the end is up within 2 mm of its underside, and lets go once the end has sagged
    // further. Its underside is where the end hangs under 330 kg, and the end comes to rest there carrying that.
    // (Given 977 kg or none, the end swung for good, heavier on its way down than up: as in the notch's pile.)
    auto beam = [](Model& m) {
        const Material st = makeSteel();
        const auto mat = m.addMaterial(st);
        const auto sec = m.addSection(makeSteelI(st, 0.30, 0.135, 0.0075, 0.012));
        std::vector<std::uint32_t> ids;
        for (int k = 0; k <= 6; ++k) ids.push_back(m.addNode({1.5 * k, 0, 3}, k == 0 ? kFixAll : 0));
        for (int k = 0; k < 6; ++k) m.addMember(ids[k], ids[k + 1], sec, mat, MemberRole::Beam);
        return ids.back();
    };
    DynamicSettings ds;
    ds.fracture = false;
    Model ma, mb;
    const std::uint32_t tip = beam(ma);
    beam(mb);
    DynamicFrame a(ma, ds), b(mb, ds);
    a.setNodeAddedMass(tip, 330);
    a.advance(30.0);
    const double under = a.displacement(tip).z();
    std::size_t turns = 0;
    double share = 0;
    for (int k = 0; k < 120 * 60 && !(k > 60 && b.atRest()); ++k) {
        const double kg = b.displacement(tip).z() > under - 0.002 ? 977 : 0;
        turns += kg != share;
        share = kg;
        b.setNodeAddedMass(tip, kg);
        b.advance(1.0 / 60);
    }
    std::printf("  hangs %.1f mm down under 330 kg; with the piece: %.1f mm, %.0f kg, %zu turns, at rest %d\n",
                -1000 * under, -1000 * b.displacement(tip).z(), b.nodeAddedMass(tip), turns, int(b.atRest()));
    CHECK(b.atRest());
    CHECK_NEAR(b.displacement(tip).z(), under, 0.005);
    CHECK_NEAR(b.nodeAddedMass(tip), 330.0, 50.0);
}

TEST(a_column_piece_rocking_in_a_pile_comes_to_rest) {
    // Two storeys of a felled column lying across a block, as in a notch-felled tower's pile (2026-12-24): what lies on
    // one end bridges on to the rubble beside it as that end sinks, and the other end rises into the pile, which lies
    // on it from 10 cm up. (The shares by height are the debris world's there.) It rocked 30 cm every 7 s for good.
    Model m;
    const Material st = makeSteel();
    const auto mat = m.addMaterial(st);
    const auto sec = m.addSection(makeSteelI(st, 0.31, 0.305, 0.0094, 0.0154));
    const auto a = m.addNode({-4, 0, 0.95}), mid = m.addNode({0, 0, 0.885}), b = m.addNode({4, 0, 0.82});
    m.addMember(a, mid, sec, mat, MemberRole::Column);
    m.addMember(mid, b, sec, mat, MemberRole::Column);
    DynamicSettings ds;
    ds.groundZ = 0;
    DynamicFrame f(m, ds);
    DynamicFrame::RubbleBox block;
    block.centre = {0, 0, 0.885 - f.nodeRadius(mid) - 0.1};
    block.axes = Eigen::Matrix3d::Identity();
    block.half = {0.4, 0.4, 0.1};
    DynamicFrame::RubbleBox under = block;  // where the light end lies when it is down
    under.centre = {4, 0, 0.80 - f.nodeRadius(b) - 0.1};
    f.updateRubble({{0, block}, {1, under}}, {});
    auto share = [](double z, std::initializer_list<std::pair<double, double>> at) {
        const std::pair<double, double>* last = at.begin();
        if (z <= last->first) return last->second;
        for (const auto& p : at) {
            if (z < p.first) return last->second + (p.second - last->second) * (z - last->first) / (p.first - last->first);
            last = &p;
        }
        return last->second;
    };
    double lastSwing = 0;
    const bool trace = std::getenv("DC_ROCK") != nullptr;
    double lo = 1e9, hi = -1e9, restedAt = -1;
    for (int k = 0; k < 60 * 90; ++k) {
        const double za = f.position(a).z(), zb = f.position(b).z();
        // (Its pieces bridge as the end sinks, and bear on it again only once it is most of the way back up.)
        const bool up = f.velocity(a).z() > 0.02;
        const double onA = up ? share(za, {{0.60, 100}, {0.61, 653}, {0.72, 665}, {0.83, 4519}})
                              : share(za, {{0.657, 15}, {0.811, 1795}, {0.869, 2973}, {0.95, 4519}});
        const double onB = share(zb, {{0.97, 0}, {1.0, 4985}, {1.10, 7878}, {1.21, 21970}});
        f.setNodeAddedMass(a, onA);
        f.setNodeAddedMass(b, 0.8 * onB);
        f.setNodeAddedMass(mid, 0.2 * onB);
        f.advance(1.0 / 60);
        lo = std::min(lo, zb), hi = std::max(hi, zb);
        if (f.atRest() && restedAt < 0) restedAt = k / 60.0;
        if (!f.atRest()) restedAt = -1;
        if (k % 600 == 599) {
            lastSwing = hi - lo;
            std::printf("    %d s: swung %.0f mm, carries %.0f kg and %.0f kg%s\n", (k + 1) / 60, 1e3 * lastSwing, f.nodeAddedMass(a), f.nodeAddedMass(b), f.atRest() ? ", at rest" : "");
            lo = 1e9, hi = -1e9;
        }
        if (trace && k % 15 == 0) std::printf("      %.2f a %.3f %.0f/%.0f b %.3f %.0f/%.0f\n", k / 60.0, za, onA, f.nodeAddedMass(a), zb, 0.8 * onB, f.nodeAddedMass(b));
    }
    CHECK(f.atRest());
    CHECK(restedAt >= 0 && restedAt < 60);
    CHECK(lastSwing < 0.001);
}

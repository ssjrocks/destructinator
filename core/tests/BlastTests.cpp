// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Air blast: the published curves, the Gurney speed, and what a blast does to a frame and to debris.
#include "TestHarness.h"

#include "Physics/Blast.h"
#include "Physics/DebrisWorld.h"
#include "Structure/DynamicFrame.h"

#include <cmath>

using namespace dc::physics;
using namespace dc::structure;
using Eigen::Quaterniond;
using Eigen::Vector3d;

TEST(blast_follows_the_published_curves) {
    // Kinney & Graham's fits against the US Army tables (UFC 3-340-02, free air, TNT): at a scaled distance of
    // 1 m/kg^(1/3) about 1 MPa and 120 Pa s per kg^(1/3); at 10 m/kg^(1/3) about 10 kPa.
    CHECK_REL(blastOverpressure(1.0, 1.0), 1.0e6, 0.2);
    CHECK_REL(blastImpulse(1.0, 1.0), 117.0, 0.05);
    CHECK_REL(blastOverpressure(10.0, 1.0), 1.0e4, 0.2);
    // Cube-root scaling: 8 kg at 2 m is 1 kg at 1 m, with twice the impulse.
    CHECK_REL(blastOverpressure(2.0, 8.0), blastOverpressure(1.0, 1.0), 1e-9);
    CHECK_REL(blastImpulse(2.0, 8.0), 2.0 * blastImpulse(1.0, 1.0), 1e-9);
    // Reflection: a weak wave pushes a face with about twice its impulse (net about once, less the back), a strong
    // one with up to 8 times.
    CHECK_REL(blastFaceImpulse(30.0, 1.0), blastImpulse(30.0, 1.0), 0.05);
    CHECK(blastFaceImpulse(0.3, 1.0) > 5.0 * blastImpulse(0.3, 1.0));
    CHECK(blastFaceImpulse(0.3, 1.0) < 7.0 * blastImpulse(0.3, 1.0));
    // Nothing grows without bound at the charge.
    CHECK(std::isfinite(blastFaceImpulse(0.0, 1.0)));
    CHECK_REL(blastFaceImpulse(0.0, 1.0), blastFaceImpulse(blastNearest(1.0), 1.0), 1e-9);
}

TEST(gurney_speed_of_thrown_material) {
    // Open-faced sandwich: sqrt(2E) / sqrt(((1 + 2 mu)^3 + 1) / (6 (1 + mu)) + mu). Equal masses: 0.548 sqrt(2E).
    CHECK_REL(gurneySpeed(1.0), 0.5477 * kC4Gurney, 1e-3);
    // Heavy material: about sqrt(3) / (2 mu) of sqrt(2E).
    CHECK_REL(gurneySpeed(200.0), std::sqrt(3.0) / 400.0 * kC4Gurney, 0.01);
    CHECK(gurneySpeed(10.0) > gurneySpeed(20.0));
}

TEST(a_box_shows_its_faces_to_the_blast) {
    const Vector3d half(0.5, 0.5, 0.5);
    CHECK_REL(boxFacingArea(half, Quaterniond::Identity(), Vector3d(1, 0, 0)), 1.0, 1e-9);
    CHECK_REL(boxFacingArea(half, Quaterniond::Identity(), Vector3d(1, 1, 0)), std::sqrt(2.0), 1e-9);
    // A plank 2 x 0.2 x 0.05 m edge on and flat on.
    const Vector3d plank(1.0, 0.1, 0.025);
    CHECK_REL(boxFacingArea(plank, Quaterniond::Identity(), Vector3d(0, 0, 1)), 0.4, 1e-9);
    CHECK_REL(boxFacingArea(plank, Quaterniond::Identity(), Vector3d(1, 0, 0)), 0.01, 1e-9);
}

namespace {
// A free 3 m steel I beam lying level 1 m up, no gravity: only the blast moves it.
struct Beam {
    Model m;
    std::uint32_t a = 0, b = 0;
};
Beam freeBeam() {
    Beam fb;
    fb.m.selfWeight = false;
    const Material st = makeSteel();
    const auto mat = fb.m.addMaterial(st);
    const auto sec = fb.m.addSection(makeSteelI(st, 0.30, 0.135, 0.0075, 0.012));
    fb.a = fb.m.addNode({0, 0, 1});
    fb.b = fb.m.addNode({3, 0, 1});
    fb.m.addMember(fb.a, fb.b, sec, mat, MemberRole::Beam);
    return fb;
}
}  // namespace

TEST(a_blast_beside_a_beam_pushes_it_away_with_the_impulse_on_its_face) {
    Beam fb = freeBeam();
    DynamicSettings ds;  // (no self-weight: no gravity, no ground)
    DynamicFrame f(fb.m, ds);
    const double mass = f.nodeMass(fb.a) + f.nodeMass(fb.b);
    // 1 kg of TNT 2 m off the beam's middle, level with it, on the -y side: from there the beam shows its depth,
    // 0.30 m, along its 3 m.
    const Vector3d at(1.5, -2.0, 1.0);
    const double J = f.applyBlast(at, 1.0);
    // The same integral by hand: the net impulse per area at each point times the strip's width, the y part.
    double expect = 0;
    for (int k = 0; k < 3000; ++k) {
        const Vector3d p(3.0 * (k + 0.5) / 3000.0, 0, 1);
        const Vector3d off = p - at;
        expect += blastFaceImpulse(off.norm(), 1.0) * 0.30 * 0.001 * std::abs(off.normalized().y()) * off.normalized().y();
    }
    const Vector3d v = 0.5 * (f.velocity(fb.a) + f.velocity(fb.b));
    CHECK(J > 0);
    CHECK_REL(v.y() * mass, expect, 0.03);  // sampled every 25 cm: within a few per cent of the exact integral
    CHECK(v.y() > 0);                       // away from the charge
    CHECK_NEAR(v.x(), 0.0, 1e-9 + 1e-6 * std::abs(v.y()));  // and not along it: the charge faces its middle
    // A charge out of reach moves nothing.
    Beam far = freeBeam();
    DynamicFrame g(far.m, ds);
    CHECK(g.applyBlast(Vector3d(1.5, -blastReach(1.0) - 1.0, 1.0), 1.0) == 0.0);
}

TEST(a_blast_throws_debris_and_thaws_what_it_reaches) {
    DebrisSettings s;
    s.threads = 2;
    s.maxPieces = 64;
    s.maxSolids = 8;
    s.sleepTime = 1e9;  // pieces freeze instead of sleeping (as in DebrisTests' sleepless())
    DebrisWorld w(s);
    w.addSolid(Vector3d(0, 0, -1), Quaterniond::Identity(), Vector3d(100, 100, 1), SolidKind::Ground);
    // A 20 kg block (0.4 x 0.2 x 0.2 m) on the ground 1 m from 1 kg of TNT at its height, and one 40 m off.
    const Vector3d half(0.2, 0.1, 0.1);
    const std::uint32_t near = w.addPiece(Vector3d(1.0, 0, 0.1), Quaterniond::Identity(), half, 20.0);
    const std::uint32_t far = w.addPiece(Vector3d(40.0, 0, 0.1), Quaterniond::Identity(), half, 20.0);
    for (int k = 0; k < 600 && w.frozenPieces() < 2; ++k) w.advance(1.0 / 60.0);
    CHECK(w.frozenPieces() == 2);  // both settled and frozen
    const Vector3d at(0, 0, 0.1);
    CHECK(w.applyBlast(at, 1.0) == 1);
    // Its near face is 0.8 m from the charge and shows 0.2 x 0.2 m to it.
    const double dv = blastFaceImpulse(0.8, 1.0) * 0.04 / 20.0;
    w.advance(1.0 / 120.0);
    CHECK(w.frozenPieces() == 1);
    CHECK_REL(w.velocity(near).x(), dv, 0.1);
    CHECK_NEAR(w.velocity(far).norm(), 0.0, 1e-6);
}

TEST(a_breach_throws_out_the_charges_push_spread_by_solid_angle) {
    // Fragments tiling the half sphere in front of a 1.14 kg charge, 0.4 m out, 30 kg each: together they take
    // sqrt(3)/2 sqrt(2E) per kg of charge (Gurney's heavy-flyer limit), however finely the half is cut up.
    const double C = 1.14, r = 0.4, total = 0.5 * std::sqrt(3.0) * kC4Gurney * C;
    for (int n : {8, 32}) {
        const double area = 2.0 * 3.14159265358979323846 * r * r / n;
        CHECK_REL(n * 30.0 * breachFragmentSpeed(C, r, area, 30.0), total, 0.01);
    }
    // Nearer, a fragment covers more of the half and goes faster; a 30 kg one 25 cm across, 0.2 m off: 22 m/s.
    CHECK_REL(breachFragmentSpeed(C, 0.2, 0.0625, 30.0), total * 0.0625 / (2 * 3.14159265358979323846 * 0.04) / 30.0, 0.01);
    CHECK(breachFragmentSpeed(C, 0.2, 0.0625, 30.0) > 20.0);
    // A light one right at the charge takes at most half of it: Gurney's speed for that.
    CHECK_REL(breachFragmentSpeed(C, 0.01, 0.0625, 0.5), gurneySpeed(0.5 / (0.5 * C)), 1e-9);
}

// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Debris in Jolt: free fall, coming to rest, a pile, being pushed, slots and interpolation.
#include "TestHarness.h"

#include "Physics/DebrisWorld.h"

#include <algorithm>
#include <cmath>
#include <random>

using namespace dc::physics;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

constexpr double kG = 9.81, kH = 1.0 / 120.0;
const Vector3d kPieceHalf(0.75, 0.15, 0.15);  // half of a 1.5 m length of 300 mm box section

DebrisSettings settings() {
    DebrisSettings s;
    s.threads = 4;
    s.maxPieces = 1024;
    s.maxSolids = 64;
    return s;
}

std::uint32_t ground(DebrisWorld& w) {  // top face at z = 0
    return w.addSolid(Vector3d(0, 0, -1), Quaterniond::Identity(), Vector3d(100, 100, 1), SolidKind::Ground);
}

void run(DebrisWorld& w, double seconds, double frame = 1.0 / 60.0) {
    for (double t = 0; t < seconds - 1e-9; t += frame) w.advance(frame);
}

}  // namespace

TEST(debris_free_fall) {
    DebrisWorld w(settings());
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 20), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 0.5);  // 60 steps
    // Jolt integrates velocity first (symplectic Euler): after n steps of h the drop is g h^2 n(n+1)/2. The drawn
    // pose interpolates between the last two steps, so with no time left over it shows step 59 (it trails the
    // simulation by one step, 8.3 ms). An exact match also shows there is no damping.
    const double n = 59, drop = kG * kH * kH * n * (n + 1) / 2;
    CHECK_NEAR(w.pose(s).p.z(), 20.0 - drop, 0.002);
    CHECK_NEAR(drop, 0.5 * kG * 0.5 * 0.5, 0.025);  // and that is the textbook fall to within a step or two
}

TEST(debris_comes_to_rest) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 1), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 4.0);
    CHECK_NEAR(w.pose(s).p.z(), 0.15, 0.01);  // lying on its 300 mm face
    CHECK(w.activePieces() == 0);             // and asleep
}

TEST(debris_pile_stays_sane) {
    DebrisWorld w(settings());
    ground(w);
    // 200 pieces as the game's `debris` command drops them: ten layers 0.6 m apart, 2 m up, small tilts.
    std::mt19937 rng(1234);
    std::uniform_real_distribution<double> tilt(-10.0, 10.0);
    const int n = 200, perLayer = 20, cols = 3;  // seven rows of three
    for (int i = 0; i < n; ++i) {
        const int layer = i / perLayer, k = i % perLayer, c = k % cols, r = k / cols;
        const double d = 3.14159265358979 / 180.0;
        const Quaterniond q = Eigen::AngleAxisd(tilt(rng) * d, Vector3d::UnitX()) *
                              Eigen::AngleAxisd(tilt(rng) * d, Vector3d::UnitY()) *
                              Eigen::AngleAxisd(tilt(rng) * d, Vector3d::UnitZ());
        w.addPiece(Vector3d((c - 1) * 1.8, (r - 3) * 0.6, 2.0 + layer * 0.6), q, kPieceHalf, 100);
    }
    run(w, 6.0);
    double lowest = 1e9, highest = -1e9, farthest = 0;
    for (std::uint32_t s = 0; s < w.slotCount(); ++s) {
        const Eigen::Vector3f p = w.pose(s).p;
        lowest = std::min(lowest, double(p.z()));
        highest = std::max(highest, double(p.z()));
        farthest = std::max(farthest, std::hypot(double(p.x()), double(p.y())));
    }
    CHECK(lowest > 0.08);    // nothing sank through the ground (a lying piece's centre is at 0.15)
    CHECK(highest < 7.5);    // nothing thrown up (the block started at 2.0-7.4 m)
    CHECK(farthest < 15.0);  // nor out sideways
}

TEST(debris_pushed_by_moving_solid) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 0.15), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 1.0);
    const std::uint32_t wall = w.addSolid(Vector3d(-2, 0, 0.5), Quaterniond::Identity(), Vector3d(0.5, 1, 0.5));
    for (int i = 1; i <= 60; ++i) {  // 2 m/s to x = 0.5 over one second
        w.moveSolid(wall, Vector3d(-2 + 2.5 * i / 60.0, 0, 0.5), Quaterniond::Identity());
        w.advance(1.0 / 60.0);
    }
    CHECK(w.pose(s).p.x() > 1.1);  // shoved ahead of the wall's face (at x = 1.0), not passed through
}

namespace {

// Lowers a slab from z0 to z1 at `speed` over a piece lying on the ground, then holds it there for a second.
// Returns the piece's fastest speed between frames.
double lowerSlabOver(DebrisWorld& w, std::uint32_t piece, double z0, double z1, double speed) {
    const std::uint32_t slab = w.addSolid(Vector3d(0, 0, z0), Quaterniond::Identity(), Vector3d(2, 2, 0.1));
    const double frame = 1.0 / 60.0;
    const int frames = int(std::ceil((z0 - z1) / speed / frame));
    double fastest = 0;
    Vector3d last = w.pose(piece).p.cast<double>();
    for (int i = 1; i <= frames + 60; ++i) {
        w.moveSolid(slab, Vector3d(0, 0, std::max(z1, z0 - speed * frame * i)), Quaterniond::Identity());
        w.advance(frame);
        const Vector3d p = w.pose(piece).p.cast<double>();
        fastest = std::max(fastest, (p - last).norm() / frame);
        last = p;
    }
    return fastest;
}

}  // namespace

TEST(debris_under_a_falling_floor_is_passed_through_not_thrown) {
    // A floor coming down at 10 m/s onto a piece on the ground (down to 0.1 m, through the piece's 0.3 m) can't
    // be held back by it: it passes through, and the piece is left where it lay.
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 0.15), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 1.0);
    const double fastest = lowerSlabOver(w, s, 3.0, 0.1, 10.0);
    CHECK(fastest < 1.0);
    CHECK_NEAR(w.pose(s).p.z(), 0.15, 0.02);
}

TEST(debris_pinched_by_a_slow_floor_is_let_through_not_thrown) {
    // At 1 m/s the floor pushes the piece, until it pins it against the ground: then it passes through it.
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 0.15), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 1.0);
    const double fastest = lowerSlabOver(w, s, 0.5, 0.1, 1.0);
    CHECK(fastest < 3.0);
    CHECK_NEAR(w.pose(s).p.z(), 0.15, 0.05);
}

TEST(debris_rides_on_a_falling_floor) {
    // A floor falling at 5 m/s carries what lies on it down with it (the piece falls after it), and the piece
    // rests on it where it stops.
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t slab = w.addSolid(Vector3d(0, 0, 3), Quaterniond::Identity(), Vector3d(2, 2, 0.1));
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 3.25), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 1.0);
    for (int i = 1; i <= 24; ++i) {  // 2 m down at 5 m/s
        w.moveSolid(slab, Vector3d(0, 0, std::max(1.0, 3.0 - 5.0 / 60.0 * i)), Quaterniond::Identity());
        w.advance(1.0 / 60.0);
    }
    run(w, 2.0);
    CHECK_NEAR(w.pose(s).p.z(), 1.25, 0.02);
}

TEST(debris_falls_when_its_support_goes) {
    DebrisWorld w(settings());
    ground(w);
    // A slab 3 m up; a piece settles on it and falls asleep, then the slab is taken away (it broke).
    const std::uint32_t slab = w.addSolid(Vector3d(0, 0, 3), Quaterniond::Identity(), Vector3d(3, 3, 0.1));
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 3.5), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 3.0);
    CHECK_NEAR(w.pose(s).p.z(), 3.25, 0.01);
    CHECK(w.activePieces() == 0);
    w.removeSolid(slab);
    run(w, 3.0);
    CHECK_NEAR(w.pose(s).p.z(), 0.15, 0.01);  // on the ground, not left floating asleep
    // The same when a piece underneath is removed: the one on top falls onto the ground.
    const std::uint32_t top = w.addPiece(Vector3d(0, 0, 0.45), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 3.0);
    CHECK_NEAR(w.pose(top).p.z(), 0.45, 0.01);
    CHECK(w.activePieces() == 0);
    w.removePiece(s);
    run(w, 3.0);
    CHECK_NEAR(w.pose(top).p.z(), 0.15, 0.01);
}

namespace {

// Advances one frame at a time and adds up the impulse debris put on one solid.
Vector3d runLoad(DebrisWorld& w, std::uint32_t solid, double seconds, double frame = 1.0 / 60.0,
                 double* peakForce = nullptr) {
    Vector3d sum = Vector3d::Zero();
    for (double t = 0; t < seconds - 1e-9; t += frame) {
        if (w.advance(frame) == 0) continue;
        for (const SolidLoad& l : w.solidLoads())
            if (l.solid == solid) {
                sum += l.weight + l.blow;
                if (peakForce) *peakForce = std::max(*peakForce, (l.weight + l.blow).norm() / w.lastAdvanceSeconds());
            }
    }
    return sum;
}

}  // namespace

TEST(debris_weight_rests_on_solid) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t slab = w.addSolid(Vector3d(0, 0, 3), Quaterniond::Identity(), Vector3d(3, 3, 0.1));
    w.addPiece(Vector3d(1, 0.5, 3.35), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 2.0);
    CHECK(w.activePieces() == 0);
    const Vector3d j = runLoad(w, slab, 1.0);  // asleep: still its weight, 981 N for a second
    CHECK_NEAR(j.z(), -981.0, 1.0);
    CHECK_NEAR(j.head<2>().norm(), 0.0, 1.0);
    for (const SolidLoad& l : w.solidLoads())
        if (l.solid == slab) CHECK_NEAR(l.mass, 100.0, 1e-6);
    bool found = false;
    for (const SolidLoad& l : w.solidLoads())
        if (l.solid == slab) {
            found = true;
            CHECK_NEAR(l.point.x(), 1.0, 0.05);  // under the piece
            CHECK_NEAR(l.point.y(), 0.5, 0.05);
            CHECK_NEAR(l.point.z(), 3.1, 0.02);  // on the slab's top face
        }
    CHECK(found);
}

TEST(debris_pile_loads_its_supports) {
    DebrisWorld w(settings());
    ground(w);
    // Two slabs side by side with a gap; a pile of 60 pieces dropped across both.
    const std::uint32_t a = w.addSolid(Vector3d(-2.05, 0, 3), Quaterniond::Identity(), Vector3d(2, 3, 0.1));
    const std::uint32_t b = w.addSolid(Vector3d(2.05, 0, 3), Quaterniond::Identity(), Vector3d(2, 3, 0.1));
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> jitter(-0.2, 0.2);
    double mass = 0;
    for (int i = 0; i < 60; ++i) {
        const double m = 50 + 5 * (i % 7);
        mass += m;
        w.addPiece(Vector3d(jitter(rng) * 3, (i % 5 - 2) * 0.5, 3.5 + (i / 5) * 0.4), Quaterniond::Identity(),
                   Vector3d(0.6, 0.15, 0.15), m);
    }
    run(w, 6.0);
    const Vector3d ja = runLoad(w, a, 1.0), jb = runLoad(w, b, 1.0);
    // Whatever stayed on the slabs; pieces that slid off the edges or through the gap weigh on the ground.
    double onSlabs = 0;
    for (std::uint32_t s = 0; s < w.slotCount(); ++s)
        if (w.hasPiece(s) && w.pose(s).p.z() > 2.0) onSlabs += 50 + 5 * (s % 7);
    CHECK(onSlabs > 0.5 * mass);
    CHECK_NEAR(ja.z() + jb.z(), -9.81 * onSlabs, 0.02 * 9.81 * onSlabs);
    CHECK(ja.z() < 0 && jb.z() < 0);  // both carry part of it
}

TEST(debris_impact_on_solid) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t slab = w.addSolid(Vector3d(0, 0, 3), Quaterniond::Identity(), Vector3d(3, 3, 0.1));
    // 100 kg from 2.0 m above the slab's top: lands at about 6.3 m/s after 0.64 s.
    w.addPiece(Vector3d(0, 0, 3.1 + 0.15 + 2.0), Quaterniond::Identity(), kPieceHalf, 100);
    double peak = 0;
    const Vector3d j = runLoad(w, slab, 3.0, 1.0 / 60.0, &peak);
    // The slab took the landing (and the bounces) and then the weight for the rest of the 3 s. The piece starts
    // and ends at rest, so that is m g t in all (weight is counted for whole advances, hence 2 %).
    CHECK_NEAR(j.z(), -100 * kG * 3.0, 0.02 * 100 * kG * 3.0);
    CHECK(peak > 20 * 100 * kG);  // the landing is a blow, many times the weight
}

TEST(debris_spawned_inside_structure_is_not_thrown) {
    DebrisWorld w(settings());
    ground(w);
    // Half a beam whose end is still 0.2 m inside the column it was bolted to.
    const std::uint32_t column = w.addSolid(Vector3d(0, 0, 5), Quaterniond::Identity(), Vector3d(0.2, 0.2, 5));
    const std::uint32_t s = w.addPiece(Vector3d(0.75 + 0.0, 0, 6), Quaterniond::Identity(), kPieceHalf, 200);
    double peak = 0;
    const Vector3d j = runLoad(w, column, 0.4, 1.0 / 60.0, &peak);
    CHECK_NEAR(j.norm(), 0.0, 1e-6);       // no load on the column from the overlap
    CHECK(std::abs(w.pose(s).p.x() - 0.75) < 0.05);  // not shoved sideways
    CHECK(w.pose(s).p.z() < 6.0 - 0.5);    // just falling
    // A piece that appears half in the ground is pushed up out of it, not let through.
    const std::uint32_t g = w.addPiece(Vector3d(5, 0, 0.0), Quaterniond::Identity(), kPieceHalf, 100);
    run(w, 3.0);
    CHECK_NEAR(w.pose(g).p.z(), 0.14, 0.015);  // out to within Jolt's 2 cm penetration slop
}

TEST(debris_pushed_by_capsule) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 0.15), Quaterniond::Identity(), kPieceHalf, 20);
    run(w, 1.0);
    // A player-sized capsule walks through it at 1.5 m/s along y.
    const std::uint32_t cap = w.addCapsuleSolid(Vector3d(0, -2, 0.9), 0.5, 0.35);
    CHECK(cap != UINT32_MAX);
    for (int i = 1; i <= 120; ++i) {
        w.moveSolid(cap, Vector3d(0, -2 + 3.0 * i / 120.0, 0.9), Quaterniond::Identity());
        w.advance(1.0 / 60.0);
    }
    CHECK(std::abs(w.pose(s).p.y()) > 0.3);  // shoved aside or ahead
}

TEST(debris_untouched_by_teleport) {
    // A capsule teleported from one side of a resting piece to the other leaves it where it was. (Moved there in
    // one advance, its swept path crosses the piece and presses it 5 cm into the ground.)
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 0.15), Quaterniond::Identity(), kPieceHalf, 20);
    run(w, 1.0);
    const auto rest = w.pose(s).p;
    const std::uint32_t cap = w.addCapsuleSolid(Vector3d(0, -1.5, 0.9), 0.5, 0.35);
    w.teleportSolid(cap, Vector3d(0, 1.5, 0.9), Quaterniond::Identity());
    run(w, 1.0);
    CHECK((w.pose(s).p - rest).norm() < 1e-4);
}

TEST(debris_slots_and_interpolation) {
    DebrisWorld w(settings());
    const Quaterniond I = Quaterniond::Identity();
    const std::uint32_t a = w.addPiece(Vector3d(0, 0, 10), I, kPieceHalf, 100);
    const std::uint32_t b = w.addPiece(Vector3d(5, 0, 10), I, kPieceHalf, 100);
    const std::uint32_t c = w.addPiece(Vector3d(10, 0, 10), I, kPieceHalf, 100);
    CHECK(a == 0 && b == 1 && c == 2);
    w.removePiece(b);
    CHECK(!w.hasPiece(b));
    CHECK(w.addPiece(Vector3d(5, 0, 10), I, kPieceHalf, 100) == b);  // the free slot is reused
    CHECK(w.pieceCount() == 3 && w.slotCount() == 3);

    CHECK(w.advance(2 * kH) == 2);
    CHECK(w.movedSlots().size() == 3);
    const double z0 = w.pose(a).p.z();
    CHECK(w.advance(0.5 * kH) == 0);  // half a step: no step, the pose is half way to the next one
    const double zHalf = w.pose(a).p.z();
    CHECK(w.advance(0.5 * kH) == 1);
    const double z1 = w.pose(a).p.z();
    CHECK(zHalf < z0 && zHalf > z1);
}

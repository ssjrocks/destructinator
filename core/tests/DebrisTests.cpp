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
    return w.addSolid(Vector3d(0, 0, -1), Quaterniond::Identity(), Vector3d(100, 100, 1));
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
    const int n = 200, perLayer = 20, cols = 3, rows = 7;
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

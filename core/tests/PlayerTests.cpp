// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The player among debris: which pieces the player's capsule shoves in the debris world, the heavy pieces the game
// gives collision near the player, the player's weight and push on them, and pieces moving into the player.
#include "TestHarness.h"

#include "Physics/DebrisWorld.h"
#include "Physics/PlayerBody.h"

#include <cmath>

using namespace dc::physics;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

constexpr double kG = 9.81;
const Vector3d kBeamHalf(0.75, 0.15, 0.15);  // half of a 1.5 m length of 300 mm box section

DebrisSettings settings() {
    DebrisSettings s;
    s.threads = 4;
    s.maxPieces = 64;
    s.maxSolids = 16;
    return s;
}

void ground(DebrisWorld& w) {  // top face at z = 0
    w.addSolid(Vector3d(0, 0, -1), Quaterniond::Identity(), Vector3d(100, 100, 1), SolidKind::Ground);
}

void run(DebrisWorld& w, double seconds) {
    for (int i = 0; i < int(std::lround(seconds * 60)); ++i) w.advance(1.0 / 60.0);
}

// Walks a player-sized capsule along y through x at 1.5 m/s, from y = -2 to 1.
void walkThrough(DebrisWorld& w, std::uint32_t cap, double x) {
    w.teleportSolid(cap, Vector3d(x, -2, 0.9), Quaterniond::Identity());
    for (int i = 1; i <= 120; ++i) {
        w.moveSolid(cap, Vector3d(x, -2 + 3.0 * i / 120.0, 0.9), Quaterniond::Identity());
        w.advance(1.0 / 60.0);
    }
}

double massOn(const DebrisWorld& w, std::uint32_t solid) {
    for (const SolidLoad& l : w.solidLoads())
        if (l.solid == solid) return l.mass;
    return 0;
}

// The capsule the game gives the player: 35 cm radius, 1.8 m tall.
Capsule player(const Vector3d& at = Vector3d::Zero()) { return {at, 0.55, 0.35}; }

NearPiece box(const Vector3d& centre, const Vector3d& half, double kg, const Vector3d& v = Vector3d::Zero()) {
    NearPiece p;
    p.centre = centre;
    p.half = half;
    p.mass = kg;
    p.velocity = v;
    return p;
}

}  // namespace

TEST(player_capsule_shoves_light_pieces_but_not_heavy_ones) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t light = w.addPiece(Vector3d(0, 0, 0.15), Quaterniond::Identity(), kBeamHalf, 20);
    const std::uint32_t heavy = w.addPiece(Vector3d(3, 0, 0.15), Quaterniond::Identity(), kBeamHalf, 200);
    run(w, 3.0);
    const Vector3d rest = w.pose(heavy).p.cast<double>();
    const std::uint32_t cap = w.addCapsuleSolid(Vector3d(0, -2, 0.9), 0.55, 0.35);
    w.setPushLimit(cap, 50);
    walkThrough(w, cap, 0);
    CHECK(std::abs(w.pose(light).p.y()) > 0.3);  // shoved aside or ahead
    walkThrough(w, cap, 3);
    std::printf("    the heavy one moved %.2f mm\n", 1e3 * (w.pose(heavy).p.cast<double>() - rest).norm());
    CHECK((w.pose(heavy).p.cast<double>() - rest).norm() < 1e-3);
}

TEST(player_pieces_near_gives_heavy_pieces_boxes_masses_and_speeds) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t falling = w.addPiece(Vector3d(1, 0, 4), Quaterniond::Identity(), kBeamHalf, 150);
    w.addPiece(Vector3d(-1, 0, 0.15), Quaterniond::Identity(), kBeamHalf, 10);  // too light
    w.addPiece(Vector3d(20, 0, 0.15), Quaterniond::Identity(), kBeamHalf, 150);  // too far
    run(w, 0.5);
    std::vector<NearPiece> near;
    w.piecesNear(Vector3d(0, 0, 1), 3.0, 50, near);
    CHECK(near.size() == 1);
    if (near.size() != 1) return;
    const NearPiece& p = near[0];
    CHECK(p.slot == falling);
    CHECK_NEAR(p.mass, 150, 1e-3);
    CHECK((p.half - kBeamHalf).norm() < 1e-6);
    CHECK((p.centre - w.pose(falling).p.cast<double>()).norm() < 1e-6);
    CHECK_NEAR(p.velocity.z(), -kG * 0.5, 0.2);  // half a second of free fall
}

TEST(player_weight_on_a_piece_rests_on_what_holds_it) {
    DebrisWorld w(settings());
    ground(w);
    const std::uint32_t slab = w.addSolid(Vector3d(0, 0, 1), Quaterniond::Identity(), Vector3d(3, 3, 0.1));
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 1.3), Quaterniond::Identity(), kBeamHalf, 100);
    run(w, 3.0);
    CHECK_NEAR(massOn(w, slab), 100, 1);
    // An 80 kg player stands on it for a second, then steps off.
    for (int i = 0; i < 60; ++i) {
        const Vector3d top = w.pose(s).p.cast<double>() + Vector3d(0, 0, kBeamHalf.z());
        w.bearOn(s, Vector3d(0, 0, -80 * kG), top, i == 0);
        w.advance(1.0 / 60.0);
    }
    std::printf("    with the player on it: %.1f kg on the slab\n", massOn(w, slab));
    CHECK_NEAR(massOn(w, slab), 180, 2);
    run(w, 1.0);
    CHECK_NEAR(massOn(w, slab), 100, 1);
}

namespace {

// A 3 m beam of 100 kg lying across the edge of a block (top at z = 1, its edge at x = 0.5), its middle 0.5 m back
// from the edge. The player stands on it at x for 2 s. Returns how far it turned (degrees).
double standOnOverhang(double x) {
    DebrisWorld w(settings());
    ground(w);
    w.addSolid(Vector3d(-1.5, 0, 0.5), Quaterniond::Identity(), Vector3d(2, 1, 0.5));
    const Vector3d half(1.5, 0.15, 0.15);
    const std::uint32_t s = w.addPiece(Vector3d(0, 0, 1.15), Quaterniond::Identity(), half, 100);
    run(w, 3.0);
    const Quaterniond rest = w.pose(s).q.cast<double>();
    for (int i = 0; i < 120; ++i) {
        const Eigen::Vector3d at = w.pose(s).p.cast<double>() + w.pose(s).q.cast<double>() * Vector3d(x, 0, half.z());
        w.bearOn(s, Vector3d(0, 0, -80 * kG), at, i == 0);
        w.advance(1.0 / 60.0);
    }
    return rest.angularDistance(w.pose(s).q.cast<double>()) * 180 / M_PI;
}

}  // namespace

TEST(player_standing_on_the_overhang_of_a_beam_tips_it) {
    // About the edge the beam's weight holds it by 100 kg x 0.5 m: the player tips it from beyond 0.625 m out.
    const double near = standOnOverhang(0.6), far = standOnOverhang(1.4);
    std::printf("    standing 0.1 m past the edge it turned %.2f degrees, 0.9 m past %.1f\n", near, far);
    CHECK(near < 1);
    CHECK(far > 10);
}

TEST(player_a_piece_moving_into_the_player_pushes_it_out_and_along) {
    // A 100 kg box closing at 2 m/s, 5 cm into an 80 kg player standing still: out, and away at 100/180 of 2 m/s.
    const Vector3d half(0.5, 0.5, 0.5);
    const std::vector<NearPiece> moving{box(Vector3d(0.80, 0, 0), half, 100, Vector3d(-2, 0, 0))};
    const CapsulePush p = pushCapsule(player(), Vector3d::Zero(), 80, moving);
    CHECK(p.pieces == 1);
    CHECK_NEAR(p.out.x(), -0.051, 0.002);
    CHECK(std::abs(p.out.y()) < 1e-3 && std::abs(p.out.z()) < 1e-3);
    CHECK_NEAR(p.dv.x(), -2.0 * 100 / 180, 0.01);
    // Still, or moving away: out of it, but no faster.
    const std::vector<NearPiece> still{box(Vector3d(0.80, 0, 0), half, 100)};
    const std::vector<NearPiece> away{box(Vector3d(0.80, 0, 0), half, 100, Vector3d(2, 0, 0))};
    CHECK_NEAR(pushCapsule(player(), Vector3d::Zero(), 80, still).out.x(), -0.051, 0.002);
    CHECK(pushCapsule(player(), Vector3d::Zero(), 80, still).dv.norm() < 1e-9);
    CHECK(pushCapsule(player(), Vector3d::Zero(), 80, away).dv.norm() < 1e-9);
    // A player already moving away as fast as the box: no faster.
    CHECK(pushCapsule(player(), Vector3d(-2, 0, 0), 80, moving).dv.norm() < 1e-9);
}

TEST(player_a_piece_rising_under_the_player_lifts_it) {
    // A beam under the player's feet tilting up at 1 m/s, 3 cm into the capsule's bottom.
    const std::vector<NearPiece> under{box(Vector3d(0, 0, -0.9 - 0.15 + 0.03), kBeamHalf, 300, Vector3d(0, 0, 1))};
    const CapsulePush p = pushCapsule(player(), Vector3d::Zero(), 80, under);
    CHECK_NEAR(p.out.z(), 0.031, 0.002);
    CHECK_NEAR(p.dv.z(), 300.0 / 380, 0.01);
}

TEST(player_out_of_two_pieces_at_once) {
    // 3 cm into a box on each of two sides: out of both.
    const Vector3d half(0.5, 0.5, 0.5);
    const std::vector<NearPiece> two{box(Vector3d(0.82, 0, 0), half, 100), box(Vector3d(0, 0.82, 0), half, 100)};
    const CapsulePush p = pushCapsule(player(), Vector3d::Zero(), 80, two);
    CHECK(p.pieces == 2);
    CHECK_NEAR(p.out.x(), -0.031, 0.003);
    CHECK_NEAR(p.out.y(), -0.031, 0.003);
    CHECK(pushCapsule(player(p.out), Vector3d::Zero(), 80, two).pieces == 0);
}

TEST(player_a_piece_coming_down_on_a_player_on_the_ground_knocks_it_aside) {
    // A 100 kg beam across the y axis falling at 3 m/s, 5 cm into the top of the capsule, its middle 0.1 m to the
    // player's -x side. In the air the player goes down with it; on the ground it is knocked out from under it, +x.
    const std::vector<NearPiece> beam{box(Vector3d(-0.1, 0, 0.9 + 0.15 - 0.05), Vector3d(0.15, 0.75, 0.15), 100, Vector3d(0, 0, -3))};
    const CapsulePush air = pushCapsule(player(), Vector3d::Zero(), 80, beam);
    const CapsulePush ground = pushCapsule(player(), Vector3d::Zero(), 80, beam, true);
    std::printf("    in the air out (%.3f %.3f %.3f) m, on the ground (%.3f %.3f %.3f) m\n", air.out.x(), air.out.y(),
                air.out.z(), ground.out.x(), ground.out.y(), ground.out.z());
    CHECK(air.out.z() < -0.04);
    CHECK(ground.out.z() > -1e-3);
    CHECK_NEAR(ground.out.x(), 0.35 + 0.15 - 0.1 + 0.001, 0.01);
    // Walking under the same beam lying still 1 m over the head: no push at all.
    const std::vector<NearPiece> over{box(Vector3d(-0.1, 0, 0.9 + 0.15 + 1.0), Vector3d(0.15, 0.75, 0.15), 100)};
    CHECK(pushCapsule(player(), Vector3d::Zero(), 80, over, true).pieces == 0);
}

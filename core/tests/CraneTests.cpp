// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The truck crane in the debris world: driving, outriggers, slewing and luffing, tipping over against a hand moment
// balance, the wrecking ball's swing coupled through the boom's tip, and striking structure.
#include "TestHarness.h"

#include "Physics/Crane.h"
#include "Physics/DebrisWorld.h"
#include "Structure/DynamicFrame.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>

using namespace dc::physics;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

constexpr double kG = 9.81, kH = 1.0 / 120.0, kPi = 3.14159265358979323846;

DebrisSettings settings() {
    DebrisSettings s;
    s.threads = 4;
    s.maxPieces = 256;
    s.maxSolids = 64;
    return s;
}

void ground(DebrisWorld& w) {  // top face at z = 0, 2 km across
    w.addSolid(Vector3d(0, 0, -1), Quaterniond::Identity(), Vector3d(1000, 1000, 1), SolidKind::Ground);
}

// Steps the world, telling the crane its ball hangs still under the tip (the cable pulls m g down).
void run(DebrisWorld& w, Crane& c, double seconds) {
    for (double t = 0; t < seconds - 1e-9; t += kH) {
        c.setTipLoad(Vector3d(0, 0, -c.spec().ballMass * kG));
        w.advance(kH);
    }
}

Vector3d forward(const Crane& c) {
    const Pose p = c.carrierPose();
    return (p.q * Eigen::Vector3f::UnitX()).cast<double>();
}

bool finite(const Crane& c) { return c.tip().allFinite() && c.carrierPose().p.allFinite(); }

}  // namespace

TEST(the_crane_drives_steers_right_and_brakes) {
    DebrisWorld w(settings());
    ground(w);
    Crane c(w, Vector3d(0, 0, 0), 0.0);
    run(w, c, 2.0);
    const double z0 = c.carrierPose().p.z();
    std::printf("    parked: %d wheels down, chassis centre %.3f m up (built at %.3f), tilt %.2f deg\n", c.wheelsOnGround(), z0,
                c.spec().rideHeight + 0.5 * c.spec().depth, c.tilt() * 180 / kPi);
    CHECK(c.wheelsOnGround() == 6);
    CHECK(std::abs(z0 - (c.spec().rideHeight + 0.5 * c.spec().depth)) < 0.1);
    CHECK(c.tilt() < 0.02);
    CraneControls k;
    k.throttle = 1;
    c.setControls(k);
    run(w, c, 8.0);
    const double v8 = c.speed(), x8 = c.carrierPose().p.x();
    std::printf("    8 s at full throttle: %.1f m/s (gear %d), %.1f m on\n", v8, c.gear(), x8);
    CHECK(v8 > 5.0);
    CHECK(x8 > 15.0);
    // A gentle turn: on full lock at this speed (about 0.45 g sideways) it rolls over, as a crane would.
    k.steer = 0.25;
    k.throttle = 0.2;
    c.setControls(k);
    run(w, c, 2.0);
    const Vector3d f = forward(c);
    std::printf("    steered right 2 s: heading (%.2f, %.2f), tilt %.1f deg\n", f.x(), f.y(), c.tilt() * 180 / kPi);
    CHECK(f.y() > 0.1);  // to the right, +Y
    CHECK(c.tilt() < 0.1);
    k.steer = 0;
    k.throttle = -1;
    c.setControls(k);
    double t = 0;
    const double vb = c.speed();
    while (std::abs(c.speed()) > 0.3 && t < 20) run(w, c, 0.1), t += 0.1;
    std::printf("    braked from %.1f m/s: stopped in %.1f s (%.2f g)\n", vb, t, vb / t / kG);
    CHECK(t < 6.0);
    CHECK(finite(c));
}

// A city's streets are triangles: the crane stands and drives on them as on a box.
TEST(the_crane_drives_on_mesh_ground) {
    double on[2] = {0, 0};
    for (int mesh = 0; mesh < 2; ++mesh) {
        DebrisWorld w(settings());
        if (mesh) {
            std::vector<Eigen::Vector3f> v;
            std::vector<std::uint32_t> i;
            const int n = 80;
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x) v.push_back(Eigen::Vector3f(3.f * float(x - n / 2), 3.f * float(y - n / 2), 0));
            const auto at = [&](int x, int y) { return std::uint32_t(y * (n + 1) + x); };
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x)
                    for (const std::uint32_t k : {at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y), at(x + 1, y + 1), at(x, y + 1)}) i.push_back(k);
            CHECK(w.addMeshSolid(v, i) != UINT32_MAX);
        } else {
            ground(w);
        }
        Crane c(w, Vector3d(0, 0, 0), 0.0);
        run(w, c, 2.0);
        CHECK(c.wheelsOnGround() == 6);
        CraneControls k;
        k.throttle = 1;
        c.setControls(k);
        run(w, c, 8.0);
        on[mesh] = c.carrierPose().p.x();
    }
    std::printf("    8 s at full throttle: %.2f m on a box, %.2f m on a mesh\n", on[0], on[1]);
    CHECK(on[0] > 15);
    CHECK_NEAR(on[1], on[0], 0.03 * on[0]);
}

TEST(the_outriggers_lift_the_crane_off_its_wheels) {
    DebrisWorld w(settings());
    ground(w);
    Crane c(w, Vector3d(0, 0, 0), 0.3);
    run(w, c, 1.0);
    const double z0 = c.carrierPose().p.z();
    CraneControls k;
    k.outriggers = true;
    c.setControls(k);
    double t = 0;
    while (!c.outriggersSet() && t < 30) run(w, c, 0.1), t += 0.1;
    run(w, c, 2.0);
    const double rise = c.carrierPose().p.z() - z0;
    std::printf("    outriggers set in %.1f s: %d pads down, %d wheels down, risen %.3f m, tilt %.2f deg\n", t,
                c.padsOnGround(), c.wheelsOnGround(), rise, c.tilt() * 180 / kPi);
    CHECK(c.outriggersSet());
    CHECK(c.padsOnGround() == 4);
    CHECK(c.wheelsOnGround() == 0);
    CHECK(rise > 0.1 && rise < 0.35);
    CHECK(c.tilt() < 0.02);
    k.outriggers = false;
    c.setControls(k);
    t = 0;
    while (c.outriggerTravel() > 0 && t < 30) run(w, c, 0.1), t += 0.1;
    run(w, c, 2.0);
    std::printf("    stowed again in %.1f s: %d wheels down\n", t, c.wheelsOnGround());
    CHECK(c.wheelsOnGround() == 6);
}

TEST(the_crane_slews_right_and_luffs_at_its_rates_and_holds) {
    DebrisWorld w(settings());
    ground(w);
    Crane c(w, Vector3d(0, 0, 0), 0.5);
    CraneControls k;
    k.outriggers = true;
    c.setControls(k);
    run(w, c, 14.0);
    CHECK(c.outriggersSet());
    k.slew = 1;
    c.setControls(k);
    run(w, c, 3.0);
    const double s0 = c.slewAngle();
    run(w, c, 2.0);
    const double rate = (c.slewAngle() - s0) / 2.0;
    k.slew = 0;
    k.luff = 1;
    c.setControls(k);
    const double b0 = c.boomAngle();
    run(w, c, 3.0);
    const double luffed = c.boomAngle() - b0;
    k.luff = 0;
    c.setControls(k);
    run(w, c, 2.0);  // slowing down
    const double s1 = c.slewAngle(), b1 = c.boomAngle();
    run(w, c, 3.0);
    // Luffing speeds up at luffAccel: 3 s at the rate less what that ramp loses.
    const double lr = c.spec().luffRate, asked = 3 * lr - lr * lr / (2 * c.spec().luffAccel);
    std::printf("    slewing %.3f rad/s (asked %.3f), now %.2f rad; luffed %.3f rad in 3 s (asked %.3f); held: slew moved %.4f, "
                "boom %.4f rad in 3 s\n",
                rate, c.spec().slewRate, s1, luffed, asked, c.slewAngle() - s1, c.boomAngle() - b1);
    CHECK_NEAR(rate, c.spec().slewRate, 0.05 * c.spec().slewRate);  // + is to the right
    CHECK_NEAR(luffed, asked, 0.05 * asked);
    CHECK(std::abs(c.slewAngle() - s1) < 0.005);
    CHECK(std::abs(c.boomAngle() - b1) < 0.005);
    CHECK(finite(c));
}

TEST(the_crane_tips_over_the_front_past_its_load_and_holds_below) {
    // Rigged on its outriggers with the boom forward at 17 degrees, it tips over the front pads' outer edges once the
    // moments about them of its parts' weights and the ball's change sign: the ball for that, from a crane measured
    // with a light ball. 10 % less it holds; 10 % more it tips.
    const double angle = 0.3;
    auto rig = [&](DebrisWorld& w, double ball, double x) {
        CraneSpec s;
        s.ballMass = ball;
        auto c = std::make_unique<Crane>(w, Vector3d(x, 0, 0), 0.0, angle, s);
        c->place(Vector3d(x, 0, 0), 0.0, true);
        return c;
    };
    double load;
    {
        DebrisWorld w(settings());
        ground(w);
        auto c = rig(w, 100, 0);
        run(w, *c, 2.0);
        double mass[3];
        Vector3d com[3];
        c->parts(mass, com);
        const Pose cp = c->carrierPose();
        const double edge = cp.p.x() + c->spec().padFrontX + 0.3;
        // The boom alone, without its 100 kg at the tip.
        const Vector3d tip = c->tip();
        const double mb = c->spec().boomMass, xb = (mass[2] * com[2].x() - 100 * tip.x()) / mb;
        const double stab = mass[0] * (edge - com[0].x()) + mass[1] * (edge - com[1].x()) - mb * (xb - edge);
        load = stab / (tip.x() - edge);
        std::printf("    boom at %.2f rad, tip %.1f m past the front pads: tips with %.0f kg on the hook\n", c->boomAngle(),
                    tip.x() - edge, load);
    }
    for (const double f : {0.9, 1.1}) {
        DebrisWorld w(settings());
        ground(w);
        auto c = rig(w, f * load, 0);
        double worst = 0;
        for (int i = 0; i < 8 * 120; ++i) {
            run(w, *c, kH);
            worst = std::max(worst, c->tilt());
        }
        std::printf("    %.0f kg (%.0f %%): tilted up to %.1f deg, %d pads down\n", f * load, f * 100, worst * 180 / kPi,
                    c->padsOnGround());
        if (f < 1) {
            CHECK(worst < 0.03);
            CHECK(c->padsOnGround() == 4);
        } else {
            CHECK(worst > 0.15);
        }
        CHECK(finite(*c));
    }
}

TEST(the_ball_swings_from_the_crane_without_feeding_it) {
    // The wrecking ball on 15 m of cable from the tip, let go 20 degrees out sideways, coupled through the tip (the
    // cable's impulse over each step goes to the crane, the tip's motion to the ball). The swing must never grow,
    // and dies down only by what the crane's own motion and the air take out of it: measured here.
    DebrisWorld w(settings());
    ground(w);
    Crane c(w, Vector3d(0, 0, 0), 0.9);
    CraneControls k;
    k.outriggers = true;
    c.setControls(k);
    run(w, c, 14.0);
    dc::structure::Striker s;
    s.mass = c.spec().ballMass;
    s.cable = 15.0;
    s.anchor = c.tip();
    s.groundZ = 0;
    const double th = 20.0 * kPi / 180.0;
    s.x = s.anchor + s.cable * Vector3d(0, std::sin(th), -std::cos(th));
    const Eigen::Vector3d g(0, 0, -kG);
    auto angle = [&] { const Vector3d r = s.x - c.tip(); return std::atan2(std::hypot(r.x(), r.y()), -r.z()); };
    double firstPeak = 0, lastPeak = 0, peakT = 0, t = 0;
    double prev = angle(), prev2 = prev;
    bool grew = false;
    const double area = kPi * s.radius * s.radius;
    while (t < 120) {
        s.anchor = c.tip();
        s.anchorV = c.tipVelocity();
        s.cableImpulse.setZero();
        s.pull = -0.5 * 1.2 * 0.5 * area * s.v.norm() * s.v;  // air
        for (int i = 0; i < 4; ++i) s.move(kH / 4, g);
        c.setTipLoad(-s.cableImpulse / kH);
        w.advance(kH);
        t += kH;
        const double a = angle();
        if (prev > prev2 && prev > a) {  // a peak of the swing
            if (firstPeak == 0) firstPeak = prev;
            if (prev > lastPeak * 1.01 && lastPeak > 0) grew = true;
            lastPeak = prev;
            peakT = t;
        }
        prev2 = prev;
        prev = a;
    }
    const double perSecond = std::log(firstPeak / lastPeak) / peakT;
    std::printf("    swing %.1f deg -> %.1f deg in %.0f s: amplitude halves in %.0f s; crane tilt %.2f deg\n",
                firstPeak * 180 / kPi, lastPeak * 180 / kPi, peakT, perSecond > 0 ? std::log(2.0) / perSecond : 1e9,
                c.tilt() * 180 / kPi);
    CHECK(!grew);
    CHECK(lastPeak <= firstPeak);
    CHECK(finite(c) && s.x.allFinite());
}

TEST(a_crane_driven_into_structure_gives_it_a_blow) {
    DebrisWorld w(settings());
    ground(w);
    // A wall 12 m ahead, square across the crane's path.
    const std::uint32_t wall = w.addSolid(Vector3d(15, 0, 2), Quaterniond::Identity(), Vector3d(0.15, 4, 2));
    Crane c(w, Vector3d(0, 0, 0), 0.3);
    run(w, c, 1.0);
    CraneControls k;
    k.throttle = 0.6;
    c.setControls(k);
    Vector3d blow = Vector3d::Zero();
    double vHit = 0;
    for (int i = 0; i < 12 * 120; ++i) {
        const double v = c.speed();
        run(w, c, kH);
        for (const SolidLoad& l : w.solidLoads())
            if (l.solid == wall && l.blow.norm() > blow.norm()) blow = l.blow, vHit = v;
    }
    std::printf("    hit the wall at %.1f m/s: blow (%.0f, %.0f, %.0f) N s\n", vHit, blow.x(), blow.y(), blow.z());
    CHECK(blow.x() > 1e4);  // tonnes at metres a second, into the wall
    CHECK(finite(c));
}

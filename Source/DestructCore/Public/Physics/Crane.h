// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A truck crane on wrecking-ball duty, as rigid bodies in the debris world (docs/game.md, "Crane"): a carrier on six
// wheels (Jolt's wheeled vehicle: engine, gearbox, two driven rear axles, front steering) with four outriggers, the
// upper works with the counterweight slewing on it, and a lattice boom luffing on that, each joint driven by a motor
// that slips past its torque. Debris hits it and the ground and the outrigger pads hold it up, so it rocks, slides and
// tips over as the loads say.
//
// The wrecking ball itself is DynamicFrame's Striker (it has to be stepped with the buildings it strikes). It hangs
// from the boom's tip, and the two are coupled across that split: the boom carries the ball's mass at its tip, as if
// the ball were fixed there, and each step gets the difference between what the cable really pulls (setTipLoad) and
// what that fixed mass would pull, m (g - a_tip), with a_tip from the step before. Coupled with the cable force alone,
// a ball heavier than the boom's tip mass would make the two drive each other unstable (the added-mass problem); this
// way the exchange carries a gain of m / (M + m) < 1.
//
// Units and axes as DebrisWorld (metres, Z up, Unreal's world directly): + steering and + slewing turn towards +Y
// (to the right, seen from above in Unreal).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"
#include "Physics/DebrisWorld.h"

#include <array>
#include <memory>

namespace dc::physics {

// A 60 t all-terrain crane, roughly: a 30 t carrier 11 m long, a 22 t upper works (12 t of it counterweight) and a
// 30 m, 4.5 t lattice boom.
struct CraneSpec {
    // Carrier: the chassis box (length, width, depth) and its height above the ground on its wheels.
    double carrierMass = 30000, length = 11.0, width = 2.55, depth = 1.0, rideHeight = 0.75;
    double wheelRadius = 0.6, wheelWidth = 0.5, wheelMass = 300;
    std::array<double, 3> axleX{3.6, -2.4, -3.9};  // front axle steers, the rear two drive
    double track = 2.0;                              // between wheel centres across
    double maxSteer = 0.6;                           // rad
    double suspensionStiffness = 1.5e6, suspensionTravel = 0.3;  // N/m a wheel; m
    double engineTorque = 2400, engineMaxRpm = 2200;           // N m (about 550 kW)
    // Outriggers: beams out to this half-width (pad centres), pads at these x, jacks down this far below the wheels.
    double outriggerHalfWidth = 3.4, padFrontX = 4.6, padRearX = -4.9, padLift = 0.25;
    double beamSpeed = 0.6, jackSpeed = 0.15;  // m/s
    // Upper works: deck and counterweight, slewing about a ring at slewX on top of the chassis.
    double deckMass = 10000, counterweightMass = 12000, slewX = -1.0, counterweightX = -3.0;
    double slewRate = 0.2, slewTorque = 400e3;  // rad/s, N m
    double slewAccel = 0.1, luffAccel = 0.1;    // rad/s^2: the hydraulics speed up and slow down smoothly
    // Boom: its foot on the upper works (forward, up from the ring), length, mass, angle range from level.
    double boomFootX = 1.2, boomFootZ = 1.6, boomLength = 30.0, boomMass = 4500;
    double minBoom = 0.17, maxBoom = 1.43;            // rad (10 and 82 degrees)
    double luffRate = 0.12, luffTorque = 5e6;          // rad/s, N m
    double ballMass = 2700;                            // carried at the tip (see above)
    // The drag line's fairlead on the upper works (forward of the ring, low on the deck).
    double fairleadX = 2.6, fairleadZ = 0.4;
};

struct CraneControls {
    double throttle = 0;   // -1 to 1: forward; braking, then reverse
    double steer = 0;      // -1 to 1, + to the right (+Y)
    bool handBrake = false;
    double slew = 0;       // -1 to 1 of slewRate, + to the right
    double luff = 0;       // -1 to 1 of luffRate, + up
    bool outriggers = false;  // wanted out and down
};

class DC_API Crane final : public WorldActor {
public:
    // Puts the carrier on the ground at (x, y) at its ride height above groundZ, facing yaw (rad about Z), boom at
    // boomAngle from level, pointing forward.
    Crane(DebrisWorld& world, const Eigen::Vector3d& at, double yaw, double boomAngle = 0.5, const CraneSpec& spec = {});
    ~Crane() override;
    Crane(const Crane&) = delete;
    Crane& operator=(const Crane&) = delete;

    const CraneSpec& spec() const { return spec_; }
    void setControls(const CraneControls& c) { controls_ = c; }
    const CraneControls& controls() const { return controls_; }
    // What the ball's cable pulls on the boom's tip (N, world, towards the ball; m g down when it hangs still) and the
    // drag line on the fairlead, for the steps to come.
    void setTipLoad(const Eigen::Vector3d& force) { tipLoad_ = force; }
    void setFairleadLoad(const Eigen::Vector3d& force) { fairleadLoad_ = force; }
    // Outriggers fully out and down (set), and the travel so far (0 stowed, 1 beams out, 2 set).
    bool outriggersSet() const { return outrigger_ >= 2.0 - 1e-6; }
    double outriggerTravel() const { return outrigger_; }

    // At the last step: the boom's tip and its velocity, the fairlead, the boom's angle from level and the slew angle
    // (from the carrier's forward, + right), the carrier's speed along its forward, its tilt from level (rad), and the
    // number of wheels on the ground.
    Eigen::Vector3d tip() const;
    Eigen::Vector3d tipVelocity() const;
    Eigen::Vector3d fairlead() const;
    double boomAngle() const;
    double slewAngle() const;
    double speed() const;
    double tilt() const;
    int wheelsOnGround() const;
    int gear() const;

    // For drawing, between the last two steps by how far the world's clock is into the next one: the carrier (origin
    // at the chassis's centre), the upper works (origin on the slewing ring), the boom (origin at its foot, +X along
    // it), the wheels (+Y along the axle) and the pads (centres), and the beams' and jacks' travel.
    Pose carrierPose() const;
    Pose upperPose() const;
    Pose boomPose() const;
    Pose wheelPose(int i) const;
    Eigen::Vector3d padCentre(int i) const;  // in the carrier's frame
    static constexpr int kWheels = 6, kPads = 4;

    // Moves the whole crane to stand at (x, y), facing yaw, at rest (a delivery); rigged, up on its outriggers.
    void place(const Eigen::Vector3d& at, double yaw, bool rigged = false);
    // Part masses and centres of mass (world) at the last step: carrier, upper works, boom (with the ball's mass).
    void parts(double mass[3], Eigen::Vector3d com[3]) const;
    // How many outrigger pads touch something, at the last step.
    int padsOnGround() const;

    void beforeStep(double h) override;
    void afterStep(double h) override;

private:
    struct Impl;
    std::unique_ptr<Impl> m;
    CraneSpec spec_;
    CraneControls controls_;
    Eigen::Vector3d tipLoad_ = Eigen::Vector3d::Zero(), fairleadLoad_ = Eigen::Vector3d::Zero();
    double outrigger_ = 0;
};

}  // namespace dc::physics

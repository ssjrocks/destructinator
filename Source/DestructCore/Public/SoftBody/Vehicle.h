// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A road vehicle on the node-beam soft body (docs/vehicles.md): its body is a NodeBeam lattice, and on it hang wheels
// (suspension struts with an unsprung mass each, tyres with a combined-slip friction curve, brakes with ABS), an engine
// and an automatic gearbox driving some of the wheels through open differentials. Stepped at 2 kHz.
//
// In the debris world it is a WorldActor: before each of the world's 120 Hz steps it gathers the boxes near it (the
// ground, building members and slabs, debris pieces, the crane) and steps itself against them through that step. Debris
// it pushes gets the impulse; structure it strikes collects the blows (blows()), which the game hands to the buildings.
//
// Frame: as built, X forward, Y to the side the game calls right, Z up, the ground at z = 0. Units: metres, kg, s.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"
#include "Physics/DebrisWorld.h"
#include "SoftBody/NodeBeam.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dc::softbody {

struct WheelSpec {
    std::array<int, 4> mount{};  // the body nodes the strut is fixed to (two along the car, one above, all on its side)
    Vec3 hub = Vec3::Zero();     // hub centre at ride height, vehicle frame as built
    double radius = 0.32, width = 0.22;
    double unsprungMass = 40, inertia = 1.0;  // kg; kg m^2 (wheel, tyre, disc and half shaft)
    double strut = 0.25;                      // m from the hub up to where the strut's top is fixed, at ride height
    double springRate = 28e3, damping = 2200;  // at the wheel: N/m, N s/m
    double bump = 0.08, droop = 0.10;          // travel from ride height to the bump stop and to full droop, m
    double stopRate = 1.5e6;                   // N/m, the stops
    double tyreRate = 250e3, tyreDamping = 500;  // N/m, N s/m
    // Tyre: peak friction (dry asphalt about 1.0), slip ratio and slip angle (rad) at the peak, rolling resistance.
    double mu = 1.0, slipPeak = 0.10, anglePeak = 0.14, rollingResistance = 0.012;
    double maxSteer = 0;    // rad at full lock (0: doesn't steer)
    double brakeTorque = 2000, handBrakeTorque = 0;  // N m
    double driveShare = 0;  // share of the gearbox's output torque this wheel gets
};

struct EngineSpec {
    std::vector<std::array<double, 2>> torque{{750, 180}, {2500, 230}, {4100, 250}, {6000, 235}, {6600, 210}};  // rpm, N m
    double idleRpm = 750, redlineRpm = 6600;
    double inertia = 0.18;  // kg m^2, crank and flywheel
    double braking = 45;    // N m of engine braking at the redline with the throttle shut
};

struct GearboxSpec {
    std::vector<double> ratios{4.15, 2.37, 1.56, 1.16, 0.86, 0.69};
    double reverse = 3.39, finalDrive = 3.3, efficiency = 0.9;
    double upRpm = 5800, downRpm = 1800, shiftTime = 0.25;  // automatic: shifts up and down at these engine speeds
};

enum class PanelKind : std::uint8_t { Paint, Glass, Dark, Light };
struct Panel {
    std::array<int, 4> node{};  // corners in order round the quad, wound outward (right-handed)
    PanelKind kind = PanelKind::Paint;
};

struct VehicleSpec {
    std::string name;
    std::vector<Vec3> nodes;  // vehicle frame as built
    std::vector<double> nodeMass, nodeRadius;
    struct BeamDef {
        int a = 0, b = 0;
        BeamSpec spec;
    };
    std::vector<BeamDef> beams;
    std::vector<WheelSpec> wheels;
    EngineSpec engine;
    GearboxSpec gearbox;
    double dragArea = 0.66;  // Cd A, m^2
    std::vector<Panel> panels;
    std::vector<int> cabin;  // the nodes whose motion is the cabin's: the crash pulse, as at the rockers by the B-pillar
    std::vector<int> front;  // the front face's nodes (crush is measured to them)
    // The cabin floor's corners (front left, front right, rear left, rear right): the vehicle's own frame follows them.
    std::array<int, 4> frameNodes{};
    // Payload groups (a tank's compartments, a load bed): nodes that share a payload's mass equally.
    std::vector<std::vector<int>> payloadGroups;
    double length = 0, width = 0, height = 0, wheelbase = 0;
    Vec3 seat = Vec3::Zero();  // the driver's eye, vehicle frame
    double mass() const;       // nodes and wheels
};

struct VehicleControls {
    double throttle = 0;  // -1 to 1: forward; braking, then reverse
    double steer = 0;     // -1 to 1, + to the right (+Y)
    bool handBrake = false;
};

class DC_API Vehicle final : public physics::WorldActor {
public:
    // Standalone, for tests: it steps itself (advance) against boxes added with addFixedBox. at: a point on the ground
    // under the middle of the vehicle; yaw about Z (rad).
    Vehicle(const VehicleSpec& spec, const Vec3& at, double yaw);
    // In the debris world: stepped with it, against what is in it near the vehicle.
    Vehicle(physics::DebrisWorld& world, const VehicleSpec& spec, const Vec3& at, double yaw);
    ~Vehicle() override;
    Vehicle(const Vehicle&) = delete;
    Vehicle& operator=(const Vehicle&) = delete;

    // A fixed box (the ground, a barrier, a pole) for standalone runs; friction for the body's nodes sliding on it.
    void addFixedBox(const Vec3& centre, const Eigen::Quaterniond& rot, const Vec3& half, double friction = 0.6);
    // Standalone: one step of h seconds, in substeps of at most maxSubstep.
    void advance(double h);

    void beforeStep(double h) override;
    void afterStep(double h) override;

    void setControls(const VehicleControls& c) { controls_ = c; }
    const VehicleControls& controls() const { return controls_; }
    // Puts it at rest on the ground at `at` facing yaw, as built (dents and all are kept: only moved).
    void place(const Vec3& at, double yaw);
    // Every node, hub and wheel moving at v (a crash test's run-up).
    void setVelocity(const Vec3& v);
    // A payload group's mass (kg), shared by its nodes on top of their own.
    void setPayload(int group, double kg);

    const VehicleSpec& spec() const { return spec_; }
    const NodeBeam& body() const { return body_; }
    NodeBeam& body() { return body_; }

    // At the last step: speed along the cabin's forward (m/s), the cabin's forward, up and centre, its velocity (the
    // cabin nodes' mean), the centre of mass, the gear (-1 reverse, 0 neutral) and engine speed, wheels on the ground,
    // the steering angle at the wheels (rad).
    double speed() const;
    Vec3 forward() const;
    Vec3 up() const;
    Vec3 cabinPosition() const;
    Vec3 cabinVelocity() const;
    Vec3 centreOfMass() const { return body_.centreOfMass(); }
    int gear() const { return gear_; }
    double rpm() const { return rpm_; }
    int wheelsOnGround() const;
    double steerAngle() const { return steer_; }
    double wheelLoad(int i) const;  // N, tyre on the ground
    double wheelSpin(int i) const;  // rad/s
    double suspension(int i) const; // strut length now less at ride height (m, + extended)
    // How far the front has come back toward the cabin since it was built (m), along the cabin's forward: the crush.
    double frontCrush() const;

    // For drawing, between the last two steps by the world's clock (standalone: the last step): node positions; wheels
    // (origin at the hub, +Y along the axle, X forward, spinning); the vehicle's frame (origin at the cabin).
    void nodePositions(std::vector<Eigen::Vector3f>& out) const;
    physics::Pose wheelPose(int i) const;
    physics::Pose framePose() const;
    int wheelCount() const { return int(spec_.wheels.size()); }

    // Blows the body struck over the last step (the tyres' rolling isn't one): the impulse given in N s, and where (the
    // impulse-weighted mean point). In a debris world, on its solids (their numbers; debris pieces get their impulses
    // directly, in Jolt); standalone, on the boxes from addFixedBox (their order).
    struct Blow {
        std::uint32_t solid = 0;
        Vec3 impulse = Vec3::Zero(), point = Vec3::Zero();
    };
    const std::vector<Blow>& blows() const { return blows_; }
    // In a debris world, between its advances (not during one): hands the world the blows struck on its solids since
    // the last call (DebrisWorld::addBlow, which passes them to structure as a Jolt vehicle's are), and thaws the
    // frozen debris the vehicle is about to drive into (DebrisWorld::thawNear), which it can't push while frozen.
    // Returns the impulse handed over (N s, summed over solids).
    double deliver();
    // Boxes it was stepped against in the last step, and its own time for that step (ms, wall clock).
    int obstacleCount() const { return int(obstacles_.boxes.size()); }
    double lastStepMs() const { return lastMs_; }
    int lastSubsteps() const { return lastSubsteps_; }

    double maxSubstep = 1.0 / 2000.0;  // s
    Vec3 gravity = Vec3(0, 0, -9.81);

private:
    struct Wheel {
        double l = 0, uh = 0;          // strut length; the hub's velocity down the strut (absolute, m/s)
        double free = 0, ride = 0;     // the spring's free length; the strut's length at ride height
        double omega = 0, angle = 0;   // spin
        double load = 0, slip = 0;     // tyre's normal force, slip ratio
        bool contact = false;
        Vec3 attachLocal = Vec3::Zero();  // the strut's top in the mount's frame
        double y = 0;                     // across the vehicle as built (Ackermann)
        Vec3 hub = Vec3::Zero();
        Eigen::Quaterniond frame = Eigen::Quaterniond::Identity();
        physics::Pose prev, cur;
    };
    struct Mount {
        Vec3 c = Vec3::Zero(), vc = Vec3::Zero(), w = Vec3::Zero();
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity(), Jinv = Eigen::Matrix3d::Zero();
        bool ok = false;
    };
    void build(const Vec3& at, double yaw);
    Mount mount(const WheelSpec& s) const;
    void spread(const WheelSpec& s, const Mount& mt, const Vec3& f, const Vec3& at);
    void substep(double dt);
    void wheels(double dt);
    void drivetrain(double dt, std::vector<double>& torque, std::vector<double>& extraInertia);
    void decide(double h);  // gear, drive and brake from the controls, once a step
    void gather(double h);  // the debris world's boxes near the vehicle
    void scatter();         // impulses back to debris pieces; blows on structure
    void frameOf(Vec3& c, Eigen::Matrix3d& R) const;

    VehicleSpec spec_;
    NodeBeam body_;
    std::vector<Wheel> wheel_;
    physics::DebrisWorld* world_ = nullptr;
    Obstacles obstacles_;
    std::vector<ObstacleBody> fixedBodies_;
    std::vector<ObstacleBox> fixedBoxes_;
    std::vector<std::uint64_t> joltIds_;  // per obstacle body from the world: Jolt body id, solid flag in bit 63
    std::vector<Blow> blows_, pending_;  // the last step's; those not yet handed to the world, one per solid
    std::vector<Eigen::Vector3f> prev_, cur_;
    std::vector<double> baseMass_, payload_;
    std::vector<int> cabinIdx_;
    VehicleControls controls_;
    int gear_ = 1, lastSubsteps_ = 0;
    double rpm_ = 0, steer_ = 0, shiftTimer_ = 0, drive_ = 0, brake_ = 0, frontRef_ = 0;
    double lastMs_ = 0;
};

}  // namespace dc::softbody

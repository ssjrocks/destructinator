// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The node-beam soft body (DESIGN.md section 7, docs/vehicles.md): point masses joined by axial beams. A beam is a spring
// with damping up to its yield force; past it, it flows plastically (its rest length moves, so the dent stays), it crushes
// down to a set share of its built length and is far stiffer beyond (a folded tube bottoming out), and it breaks once it
// has stretched plastically past its limit. Stepped explicitly (semi-implicit Euler) at about 2 kHz.
//
// Contact is node against oriented boxes (the ground, building members and slabs, debris, other vehicles' cells), by
// impulses: a node doesn't go into a box (speculative contact closes a gap within the step, a penetration is pushed out
// at a capped speed), friction is Coulomb's, and the momentum goes to the box's body: a movable one (a debris piece)
// changes velocity, a fixed one (structure) collects it as the blow it took.
//
// Units: metres, kilograms, seconds. Any right-handed or mirrored frame (the game passes Unreal's axes in metres).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

#include <cstdint>
#include <array>
#include <vector>

namespace dc::softbody {

using Vec3 = Eigen::Vector3d;

struct BeamSpec {
    double k = 1e6;  // axial stiffness, N/m (E A / L of what it stands for)
    // Damping along the beam: dampingRatio of critical for the two nodes it joins, unless damping (N s/m) is given.
    double dampingRatio = 0.05, damping = -1;
    double yieldCompression = 1e30, yieldTension = 1e30;  // N
    double minLength = 0.3;      // share of its built length it can be crushed to
    double denseStiffness = 3;   // past that, this many times k more
    double breakStrain = 1e30;   // plastic stretch it breaks at, as a share of its built length
    std::uint8_t tag = 0;        // what it stands for (the designer's own label: crumple zone, cabin, glass...)
};

// A body that obstacle boxes belong to. Fixed bodies (invMass 0: the ground, structure, frozen debris) don't move from
// contact and collect what they took (impulse, N s, with the point it acted at on average); movable ones change speed.
struct ObstacleBody {
    Vec3 com = Vec3::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Vec3 v = Vec3::Zero(), w = Vec3::Zero();
    double invMass = 0;
    Eigen::Matrix3d invInertia = Eigen::Matrix3d::Zero();  // world axes
    double friction = 0.8;
    std::uint64_t tag = 0;  // whose it is (a Jolt body id, a solid's number)
    // Out: what the nodes and wheels did to it; of that, what the body's nodes did by striking it (not the tyres
    // rolling on it), and where (impulse-weighted point sum and weight of those strikes).
    Vec3 impulse = Vec3::Zero(), angular = Vec3::Zero(), struck = Vec3::Zero(), pointSum = Vec3::Zero();
    double pointWeight = 0;
    bool touched = false;
};

// A box of a body, placed in the body's frame (centre from its centre of mass).
struct ObstacleBox {
    int body = 0;
    Vec3 offset = Vec3::Zero(), half = Vec3::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    // Where it is now (kept up to date by NodeBeam::moveObstacles).
    Vec3 centre = Vec3::Zero();
    Eigen::Quaterniond worldRot = Eigen::Quaterniond::Identity();
    double reach = 0;  // its half diagonal
};

// A triangle of ground that never moves (a city's streets, a building's outside), in the world's axes: solid from the
// side its normal points to, and without thickness.
struct ObstacleFace {
    int body = 0;
    Vec3 a = Vec3::Zero(), b = Vec3::Zero(), c = Vec3::Zero();
    Vec3 n = Vec3::UnitZ();
    ObstacleFace() = default;
    ObstacleFace(int body_, const Vec3& a_, const Vec3& b_, const Vec3& c_) : body(body_), a(a_), b(b_), c(c_), n((b_ - a_).cross(c_ - a_).normalized()) {}
    // Whether a point lies over it (or under it), seen along its normal.
    bool covers(const Vec3& p) const {
        constexpr double kSeam = 1e-4;  // m: neighbours overlap by this much, so nothing slips between them
        return (b - a).cross(p - a).dot(n) >= -kSeam * (b - a).norm() && (c - b).cross(p - b).dot(n) >= -kSeam * (c - b).norm() &&
               (a - c).cross(p - c).dot(n) >= -kSeam * (a - c).norm();
    }
};

struct Obstacles {
    std::vector<ObstacleBody> bodies;
    std::vector<ObstacleBox> boxes;
    std::vector<ObstacleFace> faces;
    void clear() {
        bodies.clear();
        boxes.clear();
        faces.clear();
    }
    // Places every box where its body now is.
    void place();
    // Moves the bodies on by dt at their velocities (gravity isn't theirs to feel here: what holds them up is outside).
    void advance(double dt);
    // A ray from p along unit dir up to maxT: the nearest face hit (its distance, outward normal, whose body). False if none.
    bool ray(const Vec3& p, const Vec3& dir, double maxT, double& t, Vec3& normal, int& body) const;
    // Velocity of a body at a point.
    Vec3 velocityAt(int body, const Vec3& p) const;
    // Gives a body an impulse at a point (movable: its velocity changes; either way it is recorded).
    void push(int body, const Vec3& impulse, const Vec3& at, bool strike = true);
};

class DC_API NodeBeam {
public:
    int addNode(const Vec3& x, double mass, double radius = 0.04, bool collides = true);
    // A beam at the nodes' present distance.
    int addBeam(int a, int b, const BeamSpec& s);

    int nodeCount() const { return static_cast<int>(x_.size()); }
    int beamCount() const { return static_cast<int>(a_.size()); }
    Vec3& x(int i) { return x_[std::size_t(i)]; }
    const Vec3& x(int i) const { return x_[std::size_t(i)]; }
    Vec3& v(int i) { return v_[std::size_t(i)]; }
    const Vec3& v(int i) const { return v_[std::size_t(i)]; }
    double mass(int i) const { return m_[std::size_t(i)]; }
    void setMass(int i, double kg);  // fuel draining, a payload loaded: the node's damping is kept as built
    // Extra mass a node carries in every direction but along an axis: a wheel's unsprung mass, which moves along its
    // strut on its own but goes with the body every other way. Cleared with kg = 0; added to by addCrossMass.
    void setCrossMass(int i, double kg, const Vec3& axis);
    void addCrossMass(int i, double kg, const Vec3& axis);
    double radius(int i) const { return r_[std::size_t(i)]; }
    double totalMass() const;
    Vec3 centreOfMass() const;
    Vec3 momentum() const;
    void addForce(int i, const Vec3& f) { f_[std::size_t(i)] += f; }

    // Beams: ends, whether broken, rest and built length, the plastic share it has stretched, its tag and spec.
    int beamA(int b) const { return a_[std::size_t(b)]; }
    int beamB(int b) const { return b_[std::size_t(b)]; }
    bool broken(int b) const { return dead_[std::size_t(b)] != 0; }
    double restLength(int b) const { return L0_[std::size_t(b)]; }
    double builtLength(int b) const { return Lb_[std::size_t(b)]; }
    std::uint8_t tag(int b) const { return tag_[std::size_t(b)]; }
    void breakBeam(int b);
    // Axial force (N, + tension) in the last step.
    double force(int b) const { return F_[std::size_t(b)]; }

    // A contact point on the skin between nodes, at weights (summing to 1) of up to four of them: what is thinner than
    // the gaps between nodes (a pole, a post, a slab's edge) can't pass through. Its impulses go to the nodes by
    // weight. It stops colliding once its first two nodes are torn half as far apart again as they were built.
    int addSkinPoint(const std::array<int, 4>& nodes, const std::array<double, 4>& weights, double radius);
    int skinPointCount() const { return int(skin_.size()); }

    // One step of dt: forces (gravity, the beams, then what was added with addForce since the last step) give the
    // velocities, contacts with the obstacles change them, and the positions follow. Obstacles may be null.
    void step(double dt, const Vec3& gravity, Obstacles* obstacles);
    // The same in two halves, for an owner that adds forces depending on the beams' (a vehicle's wheels):
    // computeForces clears and fills the forces; integrate does the rest.
    void computeForces(const Vec3& gravity);
    void integrate(double dt, Obstacles* obstacles);

    // The largest stable step by Gershgorin's bound on the stiffest node (s): 2 / sqrt(max over nodes of 2 sum k / m).
    double stableStep() const;
    // Energy: kinetic and elastic (J); work done in plastic flow so far (J); beams broken so far; contacts in the last step.
    double kineticEnergy() const;
    double elasticEnergy() const;
    double plasticWork() const { return plasticWork_; }
    int brokenCount() const { return brokenCount_; }
    int contactsLastStep() const { return contacts_; }
    // Contact settings: a penetration is pushed out at this share of its depth a step, at most pushSpeed (m/s).
    double pushShare = 0.2, pushSpeed = 1.0;

private:
    void contacts(double dt, Obstacles& o);
    struct Skin {
        std::array<int, 4> n{};
        std::array<double, 4> w{};
        double r = 0, span2 = 0;  // radius; squared distance between the first two nodes allowed (torn beyond it)
    };
    std::vector<Skin> skin_;
    std::vector<int> near_, nearFace_;  // the boxes and faces near the body this step
    std::vector<Vec3> x_, v_, f_;
    std::vector<double> m_, r_, crossM_;
    std::vector<Vec3> crossAxis_;
    // The velocity change an impulse gives node i, with its cross mass.
    Vec3 kick(std::size_t i, const Vec3& j) const {
        if (crossM_[i] <= 0) return j / m_[i];
        const Vec3& a = crossAxis_[i];
        const double ja = j.dot(a);
        return (ja / m_[i]) * a + (j - ja * a) / (m_[i] + crossM_[i]);
    }
    std::vector<std::uint8_t> collides_;
    // Beams, as arrays.
    std::vector<int> a_, b_;
    std::vector<double> L0_, Lb_, k_, c_, yc_, yt_, minL_, kd_, breakP_, plast_, F_;
    std::vector<std::uint8_t> dead_, tag_;
    double plasticWork_ = 0;
    int brokenCount_ = 0, contacts_ = 0;
};

}  // namespace dc::softbody

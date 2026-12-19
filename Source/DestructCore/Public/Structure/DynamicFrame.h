// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Nonlinear dynamic frame: corotational 3D beam elements stepped explicitly in time, with plastic hinges
// at member ends, fracture when a hinge has rotated past its capacity, and large displacements, so a
// frame can sag, swing, hang from its beams in tension (catenary action) and break apart.
//
// Corotational means each element's deformation is measured in a frame that moves and rotates with it:
// rigid motion produces no forces however large, and the element's small-strain stiffness is the same
// Euler-Bernoulli one the static solver uses. Mass is lumped at the nodes (members' own mass plus the
// floor load they carry). Distributed loads also apply their fixed-end moments, so a single element
// bends under its floor load as it does in the static solver.
//
// Stepping is symplectic Euler at a fixed step under the stable limit set by the stiffest member. Nodes'
// rotary inertia is scaled up where needed so rotation never sets a smaller step than stretching
// (standard rotary-inertia scaling in explicit codes; it only slows rotations above that frequency).
//
// Each step runs in parallel (dc::parallelFor): every element computes its end forces into its own slot,
// then every node sums the slots of its members and moves. Results don't depend on the thread count.
#pragma once

#include "Structure/FrameSolver.h"
#include "Structure/StructuralModel.h"

#include "DcEigen.h"

#include <cstdint>
#include <vector>

namespace dc::structure {

struct DynamicSettings {
    double massDamping = 0.5;       // 1/s: mass-proportional damping (air, joints, cladding friction)
    double stiffnessDamping = 0.05; // damping ratio at the highest frequency (kills numerical ringing)
    double stepSafety = 0.8;        // fraction of the stable time step used
    bool plasticHinges = true;
    double rotationCapacity = 0.05; // rad of plastic rotation at which a member end fractures
    // Plastic stretch (share of the member's length) at which a member yielding in tension ruptures,
    // connections included. Steel itself stretches 15-20 % before it breaks; bolted and welded
    // connections give out much sooner.
    double tensionDuctility = 0.05;
    bool fracture = true;           // break members past tension ductility, shear or buckling capacity
};

struct HingeState {
    double y = 0, z = 0;  // plastic rotation about local y and z, rad
    bool yielding = false;
};

struct DynamicMemberState {
    bool failed = false;
    FailureMode failure = FailureMode::None;
    HingeState hinge[2];
    double plasticStretch = 0;  // m of permanent elongation from yielding in tension (or squashing, < 0)
    // Latest internal actions (local, on the member): axial force (+ tension), end moments.
    double axial = 0, torsion = 0;
    double my[2] = {0, 0}, mz[2] = {0, 0};
};

class DynamicFrame {
public:
    DynamicFrame(const Model& model, const DynamicSettings& settings = {});

    // Start from a static solution (displacements and rotations), so a loaded building begins in
    // equilibrium instead of dropping onto its supports.
    void startFromStatic(const SolveResult& r);

    // Advance by `seconds` in steps no larger than the stable step. Returns the number of steps.
    int advance(double seconds);
    void step(double dt);

    double stableStep() const { return stableDt_; }
    double time() const { return time_; }

    Eigen::Vector3d position(std::uint32_t node) const { return x_[node]; }
    Eigen::Vector3d displacement(std::uint32_t node) const { return x_[node] - x0_[node]; }
    Eigen::Vector3d velocity(std::uint32_t node) const { return v_[node]; }
    Eigen::Quaterniond orientation(std::uint32_t node) const { return q_[node]; }
    double nodeMass(std::uint32_t node) const { return m_[node]; }
    double kineticEnergy() const;

    const DynamicMemberState& member(std::uint32_t i) const { return state_[i]; }
    std::size_t memberCount() const { return state_.size(); }

    // External force on a node (N), constant until changed (e.g. a load a test ramps up).
    void setNodeForce(std::uint32_t node, const Eigen::Vector3d& f) { fext_[node] = f; }
    // Remove a member at once (cut, blown away).
    void breakMember(std::uint32_t i, FailureMode why = FailureMode::None);

private:
    struct Element {
        std::uint32_t n0 = 0, n1 = 0;
        double L0 = 0;
        Eigen::Matrix3d E0;  // initial frame, columns = local x, y, z
        double EA = 0, GJ = 0, EIy = 0, EIz = 0;
        double Nt = 0, NcEff = 0, Mpy = 0, Mpz = 0, Vy = 0, Vz = 0, Nsquash = 0;
        Eigen::Vector3d wDist = Eigen::Vector3d::Zero();  // distributed gravity load, global N/m
        double prevDef[7] = {0, 0, 0, 0, 0, 0, 0};       // deformations last step (for damping)
        bool hasPrev = false;
    };

    // Forces and moments an element applies to its two end nodes this step (global).
    struct ElementOut {
        Eigen::Vector3d f[2], m[2];
    };

    void elementForces(std::size_t e, double dt);
    void applyPendingBreaks();
    void moveNodes(std::size_t n0, std::size_t n1, double dt);
    void updateStability();

    Model model_;
    DynamicSettings settings_;
    std::vector<Element> el_;
    std::vector<DynamicMemberState> state_;
    std::vector<double> lineMass_;  // kg/m carried by each member (own mass + gravity load)
    std::vector<ElementOut> out_;
    std::vector<std::uint8_t> pendingBreak_;  // FailureMode found this step, applied after the pass
    // Members at each node, as (member << 1 | end), nodeAdj_[nodeAdjStart_[n] .. nodeAdjStart_[n + 1]).
    std::vector<std::uint32_t> nodeAdjStart_, nodeAdj_;
    std::vector<Eigen::Vector3d> x0_, x_, v_, w_, fext_;
    std::vector<Eigen::Quaterniond> q_;
    std::vector<double> m_, J_, physicalJ_;
    std::vector<std::uint8_t> fixed_;
    std::vector<std::uint8_t> supported_;  // node still connected to a support
    double stableDt_ = 0, beta_ = 0, time_ = 0;
    bool stabilityDirty_ = false;
};

}  // namespace dc::structure

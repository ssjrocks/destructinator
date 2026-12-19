// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Linear-elastic 3D frame analysis (Euler-Bernoulli beam elements, 6 DOF per node) with member
// capacity checks, loss-of-support detection and an event-by-event failure loop.
//
// This is the static core of the structure solver (DESIGN.md section 3.2). Dynamics, corotational
// large rotations and plastic hinges build on the same element and assembly code.
#pragma once

#include "Core/Api.h"

#include "Structure/StructuralModel.h"

#include "DcEigen.h"

#include <cstdint>
#include <string>
#include <vector>

namespace dc::structure {

enum class FailureMode : std::uint8_t { None, Tension, Compression, Buckling, Bending, Shear };

DC_API const char* toString(FailureMode m);

struct MemberResult {
    bool active = false;  // false: failed, or not connected to the ground (falling)
    // Local end actions on the member from node 0 and node 1: Fx Fy Fz Mx My Mz (N, N m).
    Eigen::Matrix<double, 6, 1> end0 = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> end1 = Eigen::Matrix<double, 6, 1>::Zero();
    double maxTension = 0;      // N, largest tension along the member (0 if none)
    double maxCompression = 0;  // N, largest compression along the member (0 if none)
    double maxMy = 0, maxMz = 0;  // N m, largest bending moments along the member
    double maxVy = 0, maxVz = 0;  // N, largest shear forces
    double torsion = 0;           // N m
    double bucklingLoad = 0;      // N, Euler load for the weak axis (pin-ended)
    double utilisation = 0;       // demand / capacity; over 1 means it fails
    FailureMode governing = FailureMode::None;
};

struct DC_API SolveResult {
    bool ok = false;
    std::string error;
    int dofs = 0;
    // 6 values per node (ux uy uz rx ry rz); zero for restrained or falling nodes.
    Eigen::VectorXd nodeDisplacement;
    std::vector<MemberResult> members;
    std::vector<std::uint8_t> nodeSupported;    // 1 if the node is connected to a support
    std::vector<std::uint32_t> fallingMembers;  // intact members that lost every path to the ground
    double assembleMs = 0, factorMs = 0, solveMs = 0, checkMs = 0;

    Eigen::Vector3d displacement(std::uint32_t node) const {
        return nodeDisplacement.segment<3>(6 * node);
    }
};

// Solve the model under its loads (self-weight, member line loads and nodal loads).
DC_API SolveResult solveStatic(const Model& model);

struct FailureEvent {
    int round = 0;
    std::uint32_t member = 0;
    FailureMode mode = FailureMode::None;
    double utilisation = 0;
};

struct ProgressiveResult {
    std::vector<FailureEvent> events;   // members that broke, in order
    std::vector<std::uint32_t> falling; // members left without support at the end
    bool mechanism = false;             // the remaining structure became unstable
    int rounds = 0;
    SolveResult final;
};

// Repeatedly solve, break every member over capacity, and solve again until nothing more breaks.
// Members are treated as brittle for now: a member over capacity is removed. Marks failed members in
// `model`.
DC_API ProgressiveResult runProgressiveFailure(Model& model, int maxRounds = 100);

}  // namespace dc::structure

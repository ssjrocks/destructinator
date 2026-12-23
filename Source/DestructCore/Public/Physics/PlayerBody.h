// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The player among debris. The player walks by the game's own movement (Unreal's character movement), which blocks
// on collision boxes the game keeps on the heavy pieces near the player (DebrisWorld::piecesNear), stands on them
// and rides them as they move. What it can't do is be pushed: a box moved into the player only overlaps it. That is
// pushCapsule. In the debris world heavy pieces don't touch the player's capsule at all (DebrisWorld::setPushLimit):
// there it is a kinematic body, as immovable as a wall, and it would shove a beam aside or stop a falling slab.
// Light pieces it still pushes there.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

#include <cstdint>
#include <vector>

namespace dc::physics {

// A debris piece near the player, as the debris world last stepped it.
struct NearPiece {
    std::uint32_t slot = 0;
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d half = Eigen::Vector3d::Zero();             // half extents of its box, m
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();         // of its centre, m/s
    Eigen::Vector3d angularVelocity = Eigen::Vector3d::Zero();  // rad/s
    double mass = 0;
};

// An upright capsule: its centre, the half length of its straight part and its radius (m).
struct Capsule {
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    double halfHeight = 0, radius = 0;
};

// What the pieces the capsule is inside do to it: the move that takes it out of them, and the change in its
// velocity. A piece moving into it gives it its speed along the contact as a plastic impact would (a body is no
// rubber ball): mp / (mp + m) of their closing speed, m the player's mass. Grounded (standing on the ground or on
// structure), the player isn't pushed down: a piece coming down on it knocks it aside instead.
struct CapsulePush {
    Eigen::Vector3d out = Eigen::Vector3d::Zero();  // m
    Eigen::Vector3d dv = Eigen::Vector3d::Zero();   // m/s
    int pieces = 0;                                 // how many pieces it is inside
};
DC_API CapsulePush pushCapsule(const Capsule& c, const Eigen::Vector3d& velocity, double mass,
                               const std::vector<NearPiece>& pieces, bool grounded = false);

}  // namespace dc::physics

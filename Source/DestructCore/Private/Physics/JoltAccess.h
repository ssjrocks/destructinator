// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// For DestructCore's own vehicles (Crane): the debris world's Jolt system, and how its bodies are told apart.
#pragma once

#include "Physics/DebrisWorld.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif
#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/PhysicsSystem.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

namespace dc::physics {

struct JoltAccess {
    // A vehicle body's user data: this bit and the vehicle's own number. Contacts with vehicle bodies don't count as
    // debris on structure (DebrisWorld::solidLoads); a vehicle striking structure gives it a blow there instead.
    static constexpr std::uint64_t kVehicleBit = std::uint64_t(1) << 41;
    // Vehicles' parts don't collide with each other, nor with the ball and the player's capsule (Body solids) in
    // that group: their contact with those is the game's.
    static constexpr JPH::CollisionGroup::GroupID kVehicleGroup = 1;
    static constexpr JPH::CollisionGroup::SubGroupID kVehicleSubGroups = 8;

    // Jolt's type registry and allocator hooks, set up once for the process (a DebrisWorld does it too).
    static void init();
    static JPH::PhysicsSystem& system(DebrisWorld& w);
    static JPH::ObjectLayer movingLayer();
    static const JPH::GroupFilterTable* groups(DebrisWorld& w);
    static float friction(const DebrisWorld& w);
};

}  // namespace dc::physics

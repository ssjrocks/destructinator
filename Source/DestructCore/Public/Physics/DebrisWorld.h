// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Rigid-body debris (falling pieces of structure) in Jolt Physics: decision of 2026-12-19,
// docs/spikes/debris.md. Pieces live in slots that keep their number until the piece is removed, so a renderer
// can map them one to one onto mesh instances. The world steps at a fixed rate and keeps each moving piece's
// pose before and after the last step, for interpolation at any frame rate.
//
// Units: metres, kilograms, seconds; Z up, gravity -Z. Rigid-body motion is the same in a mirrored frame, so the
// game passes Unreal's (left-handed) world coordinates in metres directly.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

#include <functional>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dc::physics {

struct NearPiece;  // Physics/PlayerBody.h

struct Pose {
    Eigen::Vector3f p = Eigen::Vector3f::Zero();
    Eigen::Quaternionf q = Eigen::Quaternionf::Identity();
};

// What debris put on one solid over the last advance() that stepped, in world axes, and where on average:
// - mass: what rests on it (kg: each piece's mass, and what rests on it, goes to what lies under it);
// - weight: that mass's weight as an impulse over the advance (N s; / seconds gives N);
// - blow: what landed on it this advance, the downward momentum it came in with (N s, once).
// A structure takes the mass as its own (it moves with it), then the blow.
// Debris riding on a moving solid doesn't push back with its inertia: fed back one step late to a structure
// that is stepped on its own, that inertia makes the two drive each other unstable (the added-mass problem of
// partitioned coupling) once the debris is heavy compared with the nodes it rests on.
struct SolidLoad {
    std::uint32_t solid = 0;
    double mass = 0;
    Eigen::Vector3d weight = Eigen::Vector3d::Zero();
    Eigen::Vector3d blow = Eigen::Vector3d::Zero();
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
};

// A frozen piece's box (world, metres): something structure may rest on.
struct FrozenBox {
    std::uint32_t slot = 0;
    Eigen::Vector3f centre = Eigen::Vector3f::Zero();
    Eigen::Quaternionf rot = Eigen::Quaternionf::Identity();
    Eigen::Vector3f half = Eigen::Vector3f::Zero();
};

// Ground: pieces are always pushed out of it. Structure (members, slabs): a piece that appears overlapping one
// (half a beam still reaching into its column) passes through it until it is clear of it, so the overlap
// doesn't throw it out, nor put a load on the structure that isn't there; so does a piece that structure
// drives into fast or pins against something. Body (the player, a wrecking ball): like structure, but pushes what
// it moves into at any speed.
enum class SolidKind : std::uint8_t { Structure, Ground, Body };

// Something stepped with the debris (a vehicle, DestructCore's Crane): told before and after each fixed step.
class DC_API WorldActor {
public:
    virtual ~WorldActor() = default;
    virtual void beforeStep(double h) = 0;
    virtual void afterStep(double h) = 0;
};

struct DebrisSettings {
    double stepHz = 120.0;       // fixed simulation rate
    int maxStepsPerAdvance = 4;  // a slower frame drops the rest of its time: the debris runs slow, not unstable
    int threads = 8;             // Jolt worker threads, including the caller (the game sets it from the CPU)
    std::uint32_t maxPieces = 32768;
    std::uint32_t maxSolids = 65536;  // boxes the debris lands on: ground, building members, slabs
    double friction = 0.7, restitution = 0.3;
    // Jolt's solver iterations per step and sleep rule: a body (with all it touches) sleeps once no point of it
    // has moved faster than sleepSpeed for sleepTime.
    int velocitySteps = 10, positionSteps = 2;
    // The most of a contact's force the solver starts the next step from, as the speed (m/s) it would give the lighter
    // of the two in a step. Without a limit a piece jammed among beams and floors piles up opposing forces without
    // end, and one side going throws it at up to 150 m/s; a heap at rest is far below it.
    double warmStartCap = 3.0;
    double sleepSpeed = 0.03, sleepTime = 0.5;
    // A piece that has rested on something, no point of it faster than freezeSpeed (m/s), for freezeTime (s) is
    // frozen: held still as a kinematic body. It holds up what rests on it, but no longer ties all it touches into
    // one island, and Jolt puts an island to sleep only when all of it is still: in a pile of 2400 pieces a few
    // always creep, and 2200 still ones stayed awake with them. It thaws when hit hard enough to move faster than
    // thawSpeed if it were free, when a vehicle touches it, when structure moves into it or what it rests on moves
    // or goes, and when what it rests on thaws. 0 for freezeTime: no freezing.
    double freezeTime = 1.0, freezeSpeed = 0.01, thawSpeed = 0.1;
    // A piece this far (m) below the bottom of the lowest ground has fallen off the edge of the world: it is
    // removed (its slot is among the moved ones, no longer holding a piece). Without ground, none is.
    double fallOut = 50.0;
};

class DC_API DebrisWorld {
public:
    explicit DebrisWorld(const DebrisSettings& s = {});
    ~DebrisWorld();
    DebrisWorld(const DebrisWorld&) = delete;
    DebrisWorld& operator=(const DebrisWorld&) = delete;

    // A falling box, half extents in metres. Returns its slot, or UINT32_MAX when maxPieces are in use.
    std::uint32_t addPiece(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot, const Eigen::Vector3d& half,
                           double massKg, const Eigen::Vector3d& velocity = Eigen::Vector3d::Zero(),
                           const Eigen::Vector3d& angularVelocity = Eigen::Vector3d::Zero());
    void removePiece(std::uint32_t slot);
    // An explosion of kgTnt of TNT at a point (Physics/Blast.h): each piece within reach takes the net impulse of the
    // blast on the area it shows to it, at its point nearest the charge (so it spins too); frozen pieces it would move
    // faster than thawSpeed thaw. Pieces in skip (sorted) are left alone. Returns how many pieces it moved.
    int applyBlast(const Eigen::Vector3d& at, double kgTnt, const std::vector<std::uint32_t>& skip = {});
    bool hasPiece(std::uint32_t slot) const;
    std::uint32_t pieceCount() const;
    std::uint32_t slotCount() const;  // highest slot in use + 1

    // A box the debris lands on and is pushed by, moved only by the caller (kinematic). Returns its id, or
    // UINT32_MAX when maxSolids are in use.
    std::uint32_t addSolid(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot, const Eigen::Vector3d& half,
                           SolidKind kind = SolidKind::Structure);
    // An upright capsule (the player): half the length of its straight part, and its radius.
    std::uint32_t addCapsuleSolid(const Eigen::Vector3d& centre, double halfHeight, double radius);
    // A ball (a wrecking ball), pushing what it meets like the player's capsule.
    std::uint32_t addSphereSolid(const Eigen::Vector3d& centre, double radius);
    // Ground of any shape (a city's streets), or a building nothing is simulated in: triangles that never move, in the
    // world's axes, metres; three indices each. A triangle is solid from the side (b - a) x (c - a) points to: in
    // Unreal's axes, clockwise seen from there. It has no thickness: what starts beneath it stays beneath it. Neighbours
    // must share their edges' vertices, or debris catches on the seam. moveSolid and teleportSolid leave it where it is.
    // Returns UINT32_MAX for a mesh that is no use (an index out of range, a vertex not finite, no triangle with area).
    std::uint32_t addMeshSolid(const std::vector<Eigen::Vector3f>& vertices, const std::vector<std::uint32_t>& indices,
                               SolidKind kind = SolidKind::Ground);
    // Moves it there over the next advance(), so what it hits is pushed with its speed (a teleport when
    // nothing is stepped before the next move).
    void moveSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot);
    // Puts a solid somewhere else at once, without sweeping through what lies between (a respawn, a teleport):
    // moveSolid would carry it there within one advance, shoving whatever is in the way.
    void teleportSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot);
    void removeSolid(std::uint32_t id);
    // Pieces heavier than this (kg) don't touch the solid, nor thaw as it moves among them: the player's capsule,
    // whose own movement meets them (piecesNear, Physics/PlayerBody.h). Lighter ones it pushes as before.
    void setPushLimit(std::uint32_t id, double kg);
    // The pieces of at least minMass whose boxes reach within `radius` of a point, where they are drawn (pose): their
    // boxes, velocities and masses. Call it between advances.
    void piecesNear(const Eigen::Vector3d& centre, double radius, double minMass, std::vector<NearPiece>& out) const;
    // Something outside the debris world bearing on a piece over the next advance (the player standing on it or
    // pushing it): a force (N) at a point (world). Its weight, the downward part over g, also rests on whatever holds
    // the piece up, as that much mass lying on it would (solidLoads). Jolt applies the force to a piece only while it
    // is awake; wake thaws or wakes it now. Call it between advances, every frame it bears: an advance forgets it.
    void bearOn(std::uint32_t slot, const Eigen::Vector3d& force, const Eigen::Vector3d& point, bool wake);
    // The nearest structure solid (SolidKind::Structure) on the line from `from` to `to`, where it was at the end of
    // the last advance (a move asked for since is not there yet): what the player aims at.
    struct RayHit {
        std::uint32_t solid = UINT32_MAX;
        double distance = 0;  // m from `from`
        Eigen::Vector3d point = Eigen::Vector3d::Zero(), normal = Eigen::Vector3d::Zero();
    };
    bool castRay(const Eigen::Vector3d& from, const Eigen::Vector3d& to, RayHit& hit) const;
    std::uint32_t solidCount() const;

    // After adding many bodies at once (a building's members): rebuilds the broad phase for fast queries.
    void optimize();
    // Jolt's worker threads, the caller included (between steps only).
    void setThreads(int n);
    int threads() const;

    // Advances time by dt seconds in fixed steps; returns the number of steps taken.
    int advance(double dt);

    // Slots whose piece moved in the last advance() that stepped: the instances to redraw.
    const std::vector<std::uint32_t>& movedSlots() const;
    // A slot's pose between the last two steps, by how far the clock is into the next one.
    Pose pose(std::uint32_t slot) const;
    Eigen::Vector3d velocity(std::uint32_t slot) const;  // m/s, as of the last step
    double stepFraction() const;  // how far the clock is into the next step (0 to 1)
    double stepSeconds() const;
    // Actors stepped with the world, until removed (they must be removed before the world goes).
    void addActor(WorldActor* a);
    void removeActor(WorldActor* a);
    std::uint32_t activePieces() const;  // pieces awake (not asleep at rest, nor frozen)
    std::uint32_t activeBodies() const;  // all bodies Jolt steps: awake pieces, moving solids, vehicles
    std::uint32_t frozenPieces() const;
    std::uint64_t pinches() const;  // times a piece was found pinched in structure and let through it, all told
    int passingThrough(std::uint32_t slot) const;  // how many structure solids the piece is passing through
    // Frozen pieces as boxes structure may rest on (not those passing through structure): all of them; and those
    // that changed since the last call: frozen since (with their boxes), and thawed, removed or passing (slots).
    void frozenBoxes(std::vector<FrozenBox>& out) const;
    void takeFrozenChanges(std::vector<FrozenBox>& frozen, std::vector<std::uint32_t>& gone);

    // The loads debris put on solids during the last advance() that stepped (none on a solid means none), and
    // that advance's length in seconds: impulse / seconds is the mean force. Pieces resting asleep still
    // count, with their weight. A pile shares its load among the solids it touches, by contact.
    const std::vector<SolidLoad>& solidLoads() const;
    // A blow given a solid by something stepped outside Jolt (a soft-body vehicle): its impulse (N s) and where (world,
    // metres). It comes out in the next advance's loads, as a Jolt vehicle's blows do; like those, only structure
    // (SolidKind::Structure) takes it. Call it between advances.
    void addBlow(std::uint32_t solid, const Eigen::Vector3d& impulse, const Eigen::Vector3d& point);
    // Thaws the frozen pieces whose bounds meet this box's (world: centre, rotation, half extents; metres), as Jolt's
    // own bodies do by touching them, for something stepped outside Jolt (a soft-body vehicle) that is about to push
    // into a settled pile. Call it between advances.
    void thawNear(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot, const Eigen::Vector3d& half);
    double lastAdvanceSeconds() const;
    // Lowest and highest piece centre (z) and the fastest piece's speed (m/s); all 0 without pieces.
    void stats(float& minZ, float& maxZ, float& maxSpeed) const;
    double lastAdvanceMs() const;        // wall time of the last advance()
    // Where the last advance's time went (ms): sending the solids on their way, Jolt's steps, reading the pieces
    // back after them, the loads on the solids, and putting the solids where they were sent; and how many moved.
    struct AdvanceTimes {
        double send = 0, update = 0, read = 0, loads = 0, settle = 0;
        double loadsShare = 0, loadsIgnores = 0;  // of loads: sharing the weight out, and checking what passes through structure
        std::size_t solidsMoved = 0;
    };
    const AdvanceTimes& lastAdvanceTimes() const;
    // Up to n awake pieces, one per line: slot, centre, half extents, velocity, spin, solids passed through.
    std::string describeAwake(int n) const;
    std::string describePiece(std::uint32_t slot) const;  // where it is, how it moves and what it touched last step
    // Diagnostics: the pieces that touched a solid in their last awake step, where they are and how they hold.
    std::string describeSolid(std::uint32_t solid) const;
    // Pieces whose centre lies further than radius (m) across the ground from (x, y): how many, their mass,
    // and up to n of the furthest (diagnostics).
    std::string describeFar(double x, double y, double radius, int n) const;
    // Diagnostics: with DC_DEBRIS_JOURNAL=PATH set, every call that changes a debris world is written to PATH as it
    // is made. This makes those calls again in a new world: a whole game run, without the game. `each` is called
    // after every advance; `change` may alter the settings first (threads, solver steps). Vehicles aren't in it.
    static bool replayJournal(const std::string& path, const std::function<void(DebrisWorld&)>& each = {},
                              const std::function<void(DebrisSettings&)>& change = {});
    // The pieces whose centre lies within radius (m) across the ground from (x, y): how many, their mass (kg) and
    // its centre (diagnostics: where a building's rubble went).
    std::size_t massNear(double x, double y, double radius, double& kg, Eigen::Vector3d& centre) const;

private:
    friend struct JoltAccess;
    struct Impl;
    std::unique_ptr<Impl> m;
};

}  // namespace dc::physics

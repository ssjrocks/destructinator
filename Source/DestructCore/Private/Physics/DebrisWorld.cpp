// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Physics/DebrisWorld.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <tuple>

namespace dc::physics {

namespace {

constexpr JPH::ObjectLayer kSolid = 0, kMoving = 1;
constexpr JPH::BroadPhaseLayer kBpSolid(0), kBpMoving(1);
constexpr std::uint32_t kNone = UINT32_MAX;

class LayerPairs final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override { return a == kMoving || b == kMoving; }
};

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer l) const override { return l == kSolid ? kBpSolid : kBpMoving; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer l) const override { return l == kBpSolid ? "solid" : "moving"; }
#endif
};

class ObjectVsBroadPhase final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer l, JPH::BroadPhaseLayer b) const override { return l == kMoving || b == kBpMoving; }
};

// Jolt's type registry and allocator hooks are process-wide; they stay for the life of the process.
void initJolt() {
    static std::once_flag once;
    std::call_once(once, [] {
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    });
}

JPH::Vec3 toJ(const Eigen::Vector3d& v) { return JPH::Vec3(float(v.x()), float(v.y()), float(v.z())); }
JPH::RVec3 toR(const Eigen::Vector3d& v) { return JPH::RVec3(JPH::Real(v.x()), JPH::Real(v.y()), JPH::Real(v.z())); }
JPH::Quat toJ(const Eigen::Quaterniond& q) {
    const Eigen::Quaterniond n = q.normalized();
    return JPH::Quat(float(n.x()), float(n.y()), float(n.z()), float(n.w()));
}

}  // namespace

struct DebrisWorld::Impl {
    DebrisSettings s;
    double h = 1.0 / 120.0;
    std::unique_ptr<JPH::TempAllocatorImpl> temp;
    std::unique_ptr<JPH::JobSystemThreadPool> jobs;
    BroadPhaseLayers bp;
    ObjectVsBroadPhase objBp;
    LayerPairs pairs;
    JPH::PhysicsSystem sys;

    // Shapes shared by size (to the millimetre): debris of one section all uses one shape.
    std::map<std::tuple<int, int, int>, JPH::RefConst<JPH::Shape>> shapes;

    std::vector<JPH::BodyID> piece;  // per slot; invalid when free
    std::vector<std::uint32_t> freePieces;
    std::uint32_t pieces = 0;
    std::vector<Pose> prev, cur;
    std::vector<std::uint32_t> stamp;  // per slot: the advance that last moved it
    std::uint32_t advanceNo = 0;
    std::vector<std::uint32_t> moved;

    struct Solid {
        JPH::BodyID body;
        bool pending = false;
        JPH::RVec3 target;
        JPH::Quat targetRot;
    };
    std::vector<Solid> solid;
    std::vector<std::uint32_t> freeSolids, pendingSolids;
    std::uint32_t solids = 0;

    double accum = 0, lastMs = 0;
    JPH::BodyIDVector active;

    JPH::RefConst<JPH::Shape> box(const Eigen::Vector3d& half) {
        const auto mm = [](double v) { return std::max(1, int(std::lround(v * 1000.0))); };
        const auto key = std::make_tuple(mm(half.x()), mm(half.y()), mm(half.z()));
        auto it = shapes.find(key);
        if (it != shapes.end()) return it->second;
        const JPH::Vec3 he(std::get<0>(key) * 1e-3f, std::get<1>(key) * 1e-3f, std::get<2>(key) * 1e-3f);
        // Jolt rounds a box's edges by its convex radius, which must not exceed the smallest half extent
        // (flanges are 10-40 mm thick).
        const float radius = std::min(JPH::cDefaultConvexRadius, 0.5f * he.ReduceMin());
        JPH::BoxShapeSettings bs(he, radius);
        JPH::Shape::ShapeResult made = bs.Create();
        if (made.HasError()) made = JPH::BoxShapeSettings(he, 0.0f).Create();
        JPH::RefConst<JPH::Shape> shape = made.Get();
        shapes.emplace(key, shape);
        return shape;
    }

    Pose read(JPH::BodyID id) const {
        JPH::RVec3 p;
        JPH::Quat q;
        sys.GetBodyInterfaceNoLock().GetPositionAndRotation(id, p, q);
        Pose o;
        o.p = Eigen::Vector3f(float(p.GetX()), float(p.GetY()), float(p.GetZ()));
        o.q = Eigen::Quaternionf(q.GetW(), q.GetX(), q.GetY(), q.GetZ());
        return o;
    }
};

DebrisWorld::DebrisWorld(const DebrisSettings& s) : m(std::make_unique<Impl>()) {
    initJolt();
    m->s = s;
    m->h = 1.0 / std::max(1.0, s.stepHz);
    const std::uint32_t maxBodies = s.maxPieces + s.maxSolids;
    // Contacts: a piece in a pile touches 6-10 others. The temporary allocator holds a step's contact data.
    const std::uint32_t maxContacts = std::min<std::uint32_t>(16u * s.maxPieces + 4096u, 1u << 20);
    m->temp = std::make_unique<JPH::TempAllocatorImpl>(std::size_t(64) * 1024 * 1024 + std::size_t(maxContacts) * 512);
    m->jobs = std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
                                                         std::max(0, s.threads - 1));
    m->sys.Init(maxBodies, 0, maxContacts, maxContacts, m->bp, m->objBp, m->pairs);
    m->sys.SetGravity(JPH::Vec3(0, 0, -9.81f));
}

DebrisWorld::~DebrisWorld() {
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    for (const JPH::BodyID id : m->piece)
        if (!id.IsInvalid()) {
            bi.RemoveBody(id);
            bi.DestroyBody(id);
        }
    for (const Impl::Solid& sd : m->solid)
        if (!sd.body.IsInvalid()) {
            bi.RemoveBody(sd.body);
            bi.DestroyBody(sd.body);
        }
}

std::uint32_t DebrisWorld::addPiece(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot,
                                    const Eigen::Vector3d& half, double massKg, const Eigen::Vector3d& velocity,
                                    const Eigen::Vector3d& angularVelocity) {
    if (m->pieces >= m->s.maxPieces) return kNone;
    JPH::BodyCreationSettings bs(m->box(half), toR(centre), toJ(rot),
                                 JPH::EMotionType::Dynamic, kMoving);
    bs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bs.mMassPropertiesOverride.mMass = float(std::max(0.01, massKg));
    bs.mFriction = float(m->s.friction);
    bs.mRestitution = float(m->s.restitution);
    bs.mLinearDamping = 0.0f;  // Jolt's default 0.05 /s slows a fall by about 1 %; air drag on steel is far less
    bs.mLinearVelocity = toJ(velocity);
    bs.mAngularVelocity = toJ(angularVelocity);
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    JPH::Body* b = bi.CreateBody(bs);
    if (!b) return kNone;
    std::uint32_t slot;
    if (!m->freePieces.empty()) {
        slot = m->freePieces.back();
        m->freePieces.pop_back();
    } else {
        slot = std::uint32_t(m->piece.size());
        m->piece.emplace_back();
        m->prev.emplace_back();
        m->cur.emplace_back();
        m->stamp.push_back(0);
    }
    b->SetUserData(slot);
    m->piece[slot] = b->GetID();
    bi.AddBody(b->GetID(), JPH::EActivation::Activate);
    m->cur[slot] = m->prev[slot] = m->read(b->GetID());
    // Drawn from the next redraw on, even before it has been stepped.
    m->stamp[slot] = m->advanceNo;
    m->moved.push_back(slot);
    ++m->pieces;
    return slot;
}

void DebrisWorld::removePiece(std::uint32_t slot) {
    if (!hasPiece(slot)) return;
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    bi.RemoveBody(m->piece[slot]);
    bi.DestroyBody(m->piece[slot]);
    m->piece[slot] = JPH::BodyID();
    m->freePieces.push_back(slot);
    --m->pieces;
}

bool DebrisWorld::hasPiece(std::uint32_t slot) const { return slot < m->piece.size() && !m->piece[slot].IsInvalid(); }
std::uint32_t DebrisWorld::pieceCount() const { return m->pieces; }
std::uint32_t DebrisWorld::slotCount() const { return std::uint32_t(m->piece.size()); }

std::uint32_t DebrisWorld::addSolid(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot,
                                    const Eigen::Vector3d& half) {
    if (m->solids >= m->s.maxSolids) return kNone;
    JPH::BodyCreationSettings bs(m->box(half), toR(centre), toJ(rot),
                                 JPH::EMotionType::Kinematic, kSolid);
    bs.mFriction = float(m->s.friction);
    bs.mRestitution = float(m->s.restitution);
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    JPH::Body* b = bi.CreateBody(bs);
    if (!b) return kNone;
    std::uint32_t id;
    if (!m->freeSolids.empty()) {
        id = m->freeSolids.back();
        m->freeSolids.pop_back();
    } else {
        id = std::uint32_t(m->solid.size());
        m->solid.emplace_back();
    }
    m->solid[id] = Impl::Solid{b->GetID()};
    bi.AddBody(b->GetID(), JPH::EActivation::DontActivate);
    ++m->solids;
    return id;
}

void DebrisWorld::moveSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot) {
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return;
    Impl::Solid& sd = m->solid[id];
    if (!sd.pending) m->pendingSolids.push_back(id);
    sd.pending = true;
    sd.target = toR(centre);
    sd.targetRot = toJ(rot);
}

void DebrisWorld::removeSolid(std::uint32_t id) {
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return;
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    bi.RemoveBody(m->solid[id].body);
    bi.DestroyBody(m->solid[id].body);
    m->solid[id] = Impl::Solid{};
    m->freeSolids.push_back(id);
    --m->solids;
}

std::uint32_t DebrisWorld::solidCount() const { return m->solids; }

void DebrisWorld::optimize() { m->sys.OptimizeBroadPhase(); }

int DebrisWorld::advance(double dt) {
    const auto t0 = std::chrono::steady_clock::now();
    m->accum = std::min(m->accum + std::max(0.0, dt), m->h * m->s.maxStepsPerAdvance);
    const int steps = int(m->accum / m->h + 1e-9);
    if (steps == 0) {
        m->lastMs = 0;
        return 0;
    }
    m->accum -= steps * m->h;
    ++m->advanceNo;
    m->moved.clear();

    // Solids moved since the last advance get there by its end, at constant speed, pushing what they hit.
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    const float span = float(steps * m->h);
    for (const std::uint32_t id : m->pendingSolids) {
        const Impl::Solid& sd = m->solid[id];
        if (!sd.body.IsInvalid()) bi.MoveKinematic(sd.body, sd.target, sd.targetRot, span);
    }

    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();  // nothing else touches the world meanwhile
    for (int i = 0; i < steps; ++i) {
        m->active.clear();
        m->sys.GetActiveBodies(JPH::EBodyType::RigidBody, m->active);
        for (const JPH::BodyID id : m->active) {
            const JPH::uint64 slot = nl.GetUserData(id);
            if (nl.GetMotionType(id) != JPH::EMotionType::Dynamic || slot >= m->cur.size()) continue;
            m->prev[slot] = m->cur[slot];
        }
        m->sys.Update(float(m->h), 1, m->temp.get(), m->jobs.get());
        m->active.clear();
        m->sys.GetActiveBodies(JPH::EBodyType::RigidBody, m->active);
        for (const JPH::BodyID id : m->active) {
            const JPH::uint64 slot = nl.GetUserData(id);
            if (nl.GetMotionType(id) != JPH::EMotionType::Dynamic || slot >= m->cur.size()) continue;
            m->cur[slot] = m->read(id);
            if (m->stamp[slot] != m->advanceNo) {
                m->stamp[slot] = m->advanceNo;
                m->moved.push_back(std::uint32_t(slot));
            }
        }
    }

    // Moved solids stop where they were sent.
    for (const std::uint32_t id : m->pendingSolids) {
        Impl::Solid& sd = m->solid[id];
        sd.pending = false;
        if (sd.body.IsInvalid()) continue;
        bi.SetPositionAndRotation(sd.body, sd.target, sd.targetRot, JPH::EActivation::DontActivate);
        bi.SetLinearAndAngularVelocity(sd.body, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    }
    m->pendingSolids.clear();
    m->lastMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return steps;
}

const std::vector<std::uint32_t>& DebrisWorld::movedSlots() const { return m->moved; }

Pose DebrisWorld::pose(std::uint32_t slot) const {
    if (slot >= m->cur.size()) return {};
    const float a = float(std::clamp(m->accum / m->h, 0.0, 1.0));
    Pose o;
    o.p = m->prev[slot].p + a * (m->cur[slot].p - m->prev[slot].p);
    o.q = m->prev[slot].q.slerp(a, m->cur[slot].q);
    return o;
}

std::uint32_t DebrisWorld::activePieces() const { return m->sys.GetNumActiveBodies(JPH::EBodyType::RigidBody); }
double DebrisWorld::lastAdvanceMs() const { return m->lastMs; }

}  // namespace dc::physics

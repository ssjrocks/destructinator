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
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

#include <algorithm>
#include <cstdio>
#include <array>
#include <chrono>
#include <numeric>
#include <cmath>
#include <map>
#include <mutex>
#include <tuple>

namespace dc::physics {

namespace {

constexpr JPH::ObjectLayer kSolid = 0, kMoving = 1;
constexpr JPH::BroadPhaseLayer kBpSolid(0), kBpMoving(1);
constexpr std::uint32_t kNone = UINT32_MAX;
// Bodies' user data: a piece's slot, or a solid's id with this bit set.
constexpr std::uint64_t kSolidBit = std::uint64_t(1) << 40;
constexpr std::size_t kThreadSlots = 256;

// A small index per thread, reused after the thread ends, for per-thread buffers without locks.
int threadSlot() {
    struct Holder {
        int i;
        static std::mutex& mtx() {
            static std::mutex* m = new std::mutex;
            return *m;
        }
        static std::vector<int>& spare() {
            static std::vector<int>* v = new std::vector<int>;
            return *v;
        }
        Holder() {
            static int next = 0;
            std::lock_guard<std::mutex> l(mtx());
            if (spare().empty()) {
                i = next++;
            } else {
                i = spare().back();
                spare().pop_back();
            }
        }
        ~Holder() {
            std::lock_guard<std::mutex> l(mtx());
            spare().push_back(i);
        }
    };
    thread_local Holder h;
    return h.i;
}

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
        SolidKind kind = SolidKind::Structure;
        bool pending = false;
        JPH::RVec3 target;
        JPH::Quat targetRot;
    };
    std::vector<Solid> solid;
    std::vector<std::uint32_t> freeSolids, pendingSolids;
    std::uint32_t solids = 0;

    double accum = 0, lastMs = 0;
    JPH::BodyIDVector active;
    std::uint32_t awake = 0;  // pieces awake after the last step

    // Loads on solids. Each piece's contacts push it by m (v_end - v_start) - m g T over an advance of T
    // seconds (its momentum change less gravity's share); whatever a pile is pushed by, it pushes back on the
    // solids it touches. Contacts are recorded per thread as Jolt reports them.
    struct Rec {
        std::uint64_t a, b;
        Eigen::Vector3f p;
    };
    std::vector<std::vector<Rec>> recs = std::vector<std::vector<Rec>>(kThreadSlots);
    std::mutex overflowMtx;
    std::vector<Rec> overflow;
    std::vector<Eigen::Vector3f> vel;  // per slot: velocity at the end of the last advance (zero asleep)
    std::vector<float> mass;
    std::vector<std::uint8_t> supported;  // per slot: its pile touched a solid at the end of the last advance
    std::vector<std::uint32_t> awakeSlots, prevAwake;
    struct Support {
        std::uint32_t solid;
        Eigen::Vector3f point;  // sum of contact points, divided by weight when used
        float weight;           // contacts seen
    };
    struct Links {  // what a piece touched when it was last awake; asleep, it still rests on it
        std::vector<Support> solids;
        std::vector<std::uint32_t> pieces;
    };
    std::vector<Links> links;
    std::vector<std::uint32_t> touched, parent;
    std::vector<Eigen::Vector3d> compImpulse, compBlow;
    std::vector<double> compWeight, compMass;
    std::vector<int> loadIndex;  // per solid: its entry in loads, or -1
    std::vector<SolidLoad> loads;
    std::vector<double> loadWeight;
    double lastSeconds = 0;

    // Solids each piece overlapped when it appeared, passed through until it is clear of them.
    struct Ignore {
        std::array<std::uint32_t, 4> solid{};
        int n = 0;
    };
    std::vector<Ignore> ignore;
    std::vector<std::uint32_t> ignoring;

    class Listener final : public JPH::ContactListener {
    public:
        Impl* w = nullptr;
        JPH::ValidateResult OnContactValidate(const JPH::Body& b1, const JPH::Body& b2, JPH::RVec3Arg,
                                              const JPH::CollideShapeResult&) override {
            std::uint64_t a = b1.GetUserData(), b = b2.GetUserData();
            if (((a & kSolidBit) != 0) == ((b & kSolidBit) != 0)) return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
            if (a & kSolidBit) std::swap(a, b);
            const Ignore& ig = w->ignore[a];
            for (int k = 0; k < ig.n; ++k)
                if (ig.solid[k] == std::uint32_t(b & ~kSolidBit)) return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
            return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
        }
        void OnContactAdded(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf,
                            JPH::ContactSettings&) override {
            record(b1, b2, mf);
        }
        void OnContactPersisted(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf,
                                JPH::ContactSettings&) override {
            record(b1, b2, mf);
        }

    private:
        void record(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf) {
            const JPH::uint n = mf.mRelativeContactPointsOn2.size();
            if (n == 0) return;
            JPH::RVec3 sum = JPH::RVec3::sZero();
            for (JPH::uint k = 0; k < n; ++k) sum += mf.GetWorldSpaceContactPointOn2(k);
            sum /= JPH::Real(n);
            const Rec r{b1.GetUserData(), b2.GetUserData(),
                        Eigen::Vector3f(float(sum.GetX()), float(sum.GetY()), float(sum.GetZ()))};
            const std::size_t t = std::size_t(threadSlot());
            if (t < kThreadSlots) {
                w->recs[t].push_back(r);
            } else {
                std::lock_guard<std::mutex> l(w->overflowMtx);
                w->overflow.push_back(r);
            }
        }
    };
    Listener listener;

    JPH::AABox bounds(JPH::BodyID id) const { return sys.GetBodyInterfaceNoLock().GetTransformedShape(id).GetWorldSpaceBounds(); }
    void computeLoads(int steps);
    std::uint32_t addSolidShape(const JPH::RefConst<JPH::Shape>& shape, const Eigen::Vector3d& centre,
                                const Eigen::Quaterniond& rot, SolidKind kind);
    void dropClearIgnores();

    // Jolt doesn't wake what rests on a body when it is removed: wake everything near it first, or pieces
    // asleep on a slab that breaks would stay floating where it was.
    std::uint64_t wakes = 0;     // wakeAround calls (diagnostics)
    double widestWake = 0;       // widest box woken, m
    void wakeAround(JPH::BodyID id) {
        JPH::AABox b = sys.GetBodyInterface().GetTransformedShape(id).GetWorldSpaceBounds();
        b.ExpandBy(JPH::Vec3::sReplicate(0.05f));
        ++wakes;
        widestWake = std::max(widestWake, double(b.GetExtent().ReduceMax()) * 2.0);
        sys.GetBodyInterface().ActivateBodiesInAABox(b, {}, {});
    }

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

std::uint32_t DebrisWorld::Impl::addSolidShape(const JPH::RefConst<JPH::Shape>& shape, const Eigen::Vector3d& centre,
                                               const Eigen::Quaterniond& rot, SolidKind kind) {
    if (solids >= s.maxSolids) return kNone;
    JPH::BodyCreationSettings bs(shape, toR(centre), toJ(rot), JPH::EMotionType::Kinematic, kSolid);
    bs.mFriction = float(s.friction);
    bs.mRestitution = float(s.restitution);
    JPH::BodyInterface& bi = sys.GetBodyInterface();
    JPH::Body* b = bi.CreateBody(bs);
    if (!b) return kNone;
    std::uint32_t id;
    if (!freeSolids.empty()) {
        id = freeSolids.back();
        freeSolids.pop_back();
    } else {
        id = std::uint32_t(solid.size());
        solid.emplace_back();
        loadIndex.push_back(-1);
    }
    b->SetUserData(kSolidBit | id);
    solid[id] = Solid{};
    solid[id].body = b->GetID();
    solid[id].kind = kind;
    bi.AddBody(b->GetID(), JPH::EActivation::DontActivate);
    ++solids;
    return id;
}

void DebrisWorld::Impl::computeLoads(int steps) {
    const double T = steps * h;
    lastSeconds = T;
    const JPH::BodyInterface& nl = sys.GetBodyInterfaceNoLock();

    // Pieces awake at the start or the end of this advance: their velocity change, and contacts afresh.
    touched.clear();
    for (const std::uint32_t sl : prevAwake) touched.push_back(sl);
    for (const std::uint32_t sl : awakeSlots) touched.push_back(sl);
    std::sort(touched.begin(), touched.end());
    touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
    std::vector<Eigen::Vector3f> dv;  // per touched piece
    dv.reserve(touched.size());
    for (const std::uint32_t sl : touched) {
        if (piece[sl].IsInvalid()) {
            dv.emplace_back(Eigen::Vector3f::Zero());
            continue;
        }
        const bool on = nl.IsActive(piece[sl]);
        const JPH::Vec3 v = on ? nl.GetLinearVelocity(piece[sl]) : JPH::Vec3::sZero();
        const Eigen::Vector3f ve(v.GetX(), v.GetY(), v.GetZ());
        dv.push_back(ve - vel[sl]);
        vel[sl] = ve;
        links[sl].solids.clear();
        links[sl].pieces.clear();
    }
    prevAwake.swap(awakeSlots);

    // This advance'sl contacts (only awake pieces report them; asleep, a piece keeps what it last touched).
    auto addPieceLink = [this](std::uint32_t a, std::uint32_t b) {
        auto& v = links[a].pieces;
        if (std::find(v.begin(), v.end(), b) == v.end()) v.push_back(b);
    };
    auto take = [&](const Rec& r) {
        std::uint64_t a = r.a, b = r.b;
        if ((a & kSolidBit) && (b & kSolidBit)) return;
        if (a & kSolidBit) std::swap(a, b);
        const std::uint32_t pa = std::uint32_t(a);
        if (pa >= piece.size() || piece[pa].IsInvalid()) return;
        if (b & kSolidBit) {
            const std::uint32_t id = std::uint32_t(b & ~kSolidBit);
            auto& v = links[pa].solids;
            auto it = std::find_if(v.begin(), v.end(), [id](const Support& x) { return x.solid == id; });
            if (it == v.end()) v.push_back({id, r.p, 1.0f});
            else it->point += r.p, it->weight += 1.0f;
        } else {
            const std::uint32_t pb = std::uint32_t(b);
            if (pb >= piece.size() || piece[pb].IsInvalid()) return;
            addPieceLink(pa, pb);
            addPieceLink(pb, pa);
        }
    };
    for (std::vector<Rec>& v : recs) {
        for (const Rec& r : v) take(r);
        v.clear();
    }
    for (const Rec& r : overflow) take(r);
    overflow.clear();

    // Piles: pieces linked by contact. Each pile'sl contacts with solids share its momentum change.
    const std::uint32_t n = std::uint32_t(piece.size());
    parent.resize(n);
    std::iota(parent.begin(), parent.end(), 0u);
    auto find = [this](std::uint32_t x) {
        while (parent[x] != x) x = parent[x] = parent[parent[x]];
        return x;
    };
    for (std::uint32_t sl = 0; sl < n; ++sl)
        if (!piece[sl].IsInvalid())
            for (const std::uint32_t o : links[sl].pieces)
                if (o < n && !piece[o].IsInvalid()) {
                    const std::uint32_t ra = find(sl), rb = find(o);
                    if (ra != rb) parent[ra] = rb;
                }
    compImpulse.assign(n, Eigen::Vector3d::Zero());
    compBlow.assign(n, Eigen::Vector3d::Zero());
    compWeight.assign(n, 0.0);
    compMass.assign(n, 0.0);
    for (std::uint32_t sl = 0; sl < n; ++sl)
        if (!piece[sl].IsInvalid())
            for (const Support& sp : links[sl].solids) compWeight[find(sl)] += sp.weight;
    constexpr double g = 9.81;
    std::size_t k = 0;
    for (std::uint32_t sl = 0; sl < n; ++sl) {
        if (piece[sl].IsInvalid()) continue;
        while (k < touched.size() && touched[k] < sl) ++k;
        const std::uint32_t r = find(sl);
        compImpulse[r].z() += double(mass[sl]) * g * T;  // its weight, held up by the pile's supports
        compMass[r] += double(mass[sl]);
        const bool nowSupported = compWeight[r] > 0;
        if (nowSupported && !supported[sl] && k < touched.size() && touched[k] == sl) {
            // Landing: it came down faster than 0.5 m/s from the air onto something that rests on a solid. The
            // blow is its momentum change beyond its weight, at most a full stop and bounce. A piece already
            // resting there gives no blows as its support moves: that is its inertia (see SolidLoad).
            const double vin = double(vel[sl].z() - dv[k].z()), taken = double(dv[k].z());
            if (vin < -0.5 && taken > 0)
                compBlow[r].z() += double(mass[sl]) * std::min(taken, -vin * (1.0 + s.restitution));
        }
        supported[sl] = nowSupported ? 1 : 0;
    }
    for (SolidLoad& l : loads) loadIndex[l.solid] = -1;
    loads.clear();
    loadWeight.clear();
    for (std::uint32_t sl = 0; sl < n; ++sl) {
        if (piece[sl].IsInvalid() || links[sl].solids.empty()) continue;
        const std::uint32_t r = find(sl);
        if (compWeight[r] <= 0) continue;
        for (const Support& sp : links[sl].solids) {
            if (sp.solid >= solid.size() || solid[sp.solid].body.IsInvalid()) continue;
            int& li = loadIndex[sp.solid];
            if (li < 0) {
                li = int(loads.size());
                loads.push_back({sp.solid, 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
                loadWeight.push_back(0.0);
            }
            const double share = sp.weight / compWeight[r];
            loads[std::size_t(li)].mass += share * compMass[r];
            loads[std::size_t(li)].weight -= share * compImpulse[r];
            loads[std::size_t(li)].blow -= share * compBlow[r];
            loads[std::size_t(li)].point += (sp.point / sp.weight).cast<double>() * sp.weight;
            loadWeight[std::size_t(li)] += sp.weight;
        }
    }
    for (std::size_t i = 0; i < loads.size(); ++i) loads[i].point /= loadWeight[i];
}

void DebrisWorld::Impl::dropClearIgnores() {
    for (std::size_t i = 0; i < ignoring.size();) {
        const std::uint32_t sl = ignoring[i];
        Ignore& ig = ignore[sl];
        if (!piece[sl].IsInvalid()) {
            JPH::AABox pb = bounds(piece[sl]);
            pb.ExpandBy(JPH::Vec3::sReplicate(0.02f));
            for (int k = 0; k < ig.n;) {
                const std::uint32_t id = ig.solid[std::size_t(k)];
                if (id < solid.size() && !solid[id].body.IsInvalid() && pb.Overlaps(bounds(solid[id].body))) {
                    ++k;
                } else {
                    ig.solid[std::size_t(k)] = ig.solid[std::size_t(ig.n - 1)];
                    --ig.n;
                }
            }
        } else {
            ig.n = 0;
        }
        if (ig.n == 0) {
            ignoring[i] = ignoring.back();
            ignoring.pop_back();
        } else {
            ++i;
        }
    }
}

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
    JPH::PhysicsSettings ps = m->sys.GetPhysicsSettings();
    ps.mNumVelocitySteps = static_cast<JPH::uint>(std::max(1, s.velocitySteps));
    ps.mNumPositionSteps = static_cast<JPH::uint>(std::max(1, s.positionSteps));
    ps.mPointVelocitySleepThreshold = static_cast<float>(s.sleepSpeed);
    ps.mTimeBeforeSleep = static_cast<float>(s.sleepTime);
    m->sys.SetPhysicsSettings(ps);
    m->listener.w = m.get();
    m->sys.SetContactListener(&m->listener);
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
    const JPH::RefConst<JPH::Shape> shape = m->box(half);
    JPH::BodyCreationSettings bs(shape, toR(centre), toJ(rot), JPH::EMotionType::Dynamic, kMoving);
    bs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bs.mMassPropertiesOverride.mMass = float(std::max(0.01, massKg));
    bs.mFriction = float(m->s.friction);
    bs.mRestitution = float(m->s.restitution);
    bs.mLinearDamping = 0.0f;  // Jolt's default 0.05 /s slows a fall by about 1 %; air drag on steel is far less
    bs.mMaxLinearVelocity = 150.0f;  // a fall from 1 km; Jolt's default is 500 m/s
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
        m->vel.emplace_back();
        m->mass.push_back(0);
        m->supported.push_back(0);
        m->links.emplace_back();
        m->ignore.emplace_back();
    }
    b->SetUserData(slot);
    m->vel[slot] = velocity.cast<float>();
    m->mass[slot] = float(std::max(0.01, massKg));
    m->supported[slot] = 0;
    m->links[slot] = Impl::Links{};
    // Structure it appears inside of (it was part of the same joint) is passed through until it is clear.
    m->ignore[slot] = Impl::Ignore{};
    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
    JPH::CollideShapeSettings cs;
    m->sys.GetNarrowPhaseQuery().CollideShape(
        shape, JPH::Vec3::sOne(), JPH::RMat44::sRotationTranslation(toJ(rot), toR(centre)), cs, JPH::RVec3::sZero(),
        hits, JPH::SpecifiedBroadPhaseLayerFilter(kBpSolid), JPH::SpecifiedObjectLayerFilter(kSolid));
    for (const JPH::CollideShapeResult& r : hits.mHits) {
        Impl::Ignore& ig = m->ignore[slot];
        const std::uint64_t ud = bi.GetUserData(r.mBodyID2);
        const std::uint32_t id = std::uint32_t(ud & ~kSolidBit);
        if (r.mPenetrationDepth < 0.005f || !(ud & kSolidBit) || id >= m->solid.size() ||
            m->solid[id].kind == SolidKind::Ground || ig.n == int(ig.solid.size()))
            continue;
        ig.solid[std::size_t(ig.n++)] = id;
    }
    if (m->ignore[slot].n > 0) m->ignoring.push_back(slot);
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
    m->wakeAround(m->piece[slot]);
    bi.RemoveBody(m->piece[slot]);
    bi.DestroyBody(m->piece[slot]);
    m->piece[slot] = JPH::BodyID();
    m->links[slot] = Impl::Links{};
    m->ignore[slot] = Impl::Ignore{};
    m->vel[slot] = Eigen::Vector3f::Zero();
    m->freePieces.push_back(slot);
    --m->pieces;
}

bool DebrisWorld::hasPiece(std::uint32_t slot) const { return slot < m->piece.size() && !m->piece[slot].IsInvalid(); }
std::uint32_t DebrisWorld::pieceCount() const { return m->pieces; }
std::uint32_t DebrisWorld::slotCount() const { return std::uint32_t(m->piece.size()); }

std::uint32_t DebrisWorld::addSolid(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot,
                                    const Eigen::Vector3d& half, SolidKind kind) {
    return m->addSolidShape(m->box(half), centre, rot, kind);
}

std::uint32_t DebrisWorld::addCapsuleSolid(const Eigen::Vector3d& centre, double halfHeight, double radius) {
    // Jolt's capsules run along Y; this one stands up along Z.
    const Eigen::Quaterniond upright(Eigen::AngleAxisd(0.5 * 3.14159265358979, Eigen::Vector3d::UnitX()));
    JPH::Shape::ShapeResult made =
        JPH::RotatedTranslatedShapeSettings(JPH::Vec3::sZero(), toJ(upright),
                                            new JPH::CapsuleShapeSettings(float(halfHeight), float(radius)))
            .Create();
    if (made.HasError()) return kNone;
    return m->addSolidShape(made.Get(), centre, Eigen::Quaterniond::Identity(), SolidKind::Structure);
}

void DebrisWorld::moveSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot) {
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return;
    Impl::Solid& sd = m->solid[id];
    if (!sd.pending) m->pendingSolids.push_back(id);
    sd.pending = true;
    sd.target = toR(centre);
    sd.targetRot = toJ(rot);
}

void DebrisWorld::teleportSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot) {
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return;
    Impl::Solid& sd = m->solid[id];
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    m->wakeAround(sd.body);  // what rested on it falls
    bi.SetPositionAndRotation(sd.body, toR(centre), toJ(rot), JPH::EActivation::DontActivate);
    bi.SetLinearAndAngularVelocity(sd.body, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    m->wakeAround(sd.body);  // what it lands in is pushed out
    sd.target = toR(centre);  // a move still pending goes nowhere
    sd.targetRot = toJ(rot);
}

void DebrisWorld::removeSolid(std::uint32_t id) {
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return;
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    m->wakeAround(m->solid[id].body);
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
    m->awakeSlots.clear();
    for (int i = 0; i < steps; ++i) {
        m->awake = 0;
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
            ++m->awake;
            if (i == steps - 1) m->awakeSlots.push_back(std::uint32_t(slot));
            if (m->stamp[slot] != m->advanceNo) {
                m->stamp[slot] = m->advanceNo;
                m->moved.push_back(std::uint32_t(slot));
            }
        }
    }

    m->computeLoads(steps);
    m->dropClearIgnores();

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

std::uint32_t DebrisWorld::activePieces() const { return m->awake; }
const std::vector<SolidLoad>& DebrisWorld::solidLoads() const { return m->loads; }
double DebrisWorld::lastAdvanceSeconds() const { return m->lastSeconds; }
double DebrisWorld::lastAdvanceMs() const { return m->lastMs; }

std::string DebrisWorld::describeAwake(int n) const {
    std::string out = "wakes " + std::to_string(m->wakes) + ", widest " + std::to_string(m->widestWake) + " m\n";
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    // The fastest awake pieces first (speed of the point furthest from the centre, as Jolt judges sleep).
    std::vector<std::pair<float, std::uint32_t>> awake;
    for (std::uint32_t s = 0; s < m->piece.size(); ++s) {
        if (m->piece[s].IsInvalid() || !nl.IsActive(m->piece[s])) continue;
        const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
        awake.push_back({nl.GetLinearVelocity(m->piece[s]).Length() + nl.GetAngularVelocity(m->piece[s]).Length() * h.Length(), s});
    }
    std::sort(awake.begin(), awake.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    char line[360];
    for (std::size_t k = 0; k < awake.size() && int(k) < n; ++k) {
        const std::uint32_t s = awake[k].second;
        const JPH::RVec3 c = nl.GetCenterOfMassPosition(m->piece[s]);
        const JPH::Vec3 v = nl.GetLinearVelocity(m->piece[s]), w = nl.GetAngularVelocity(m->piece[s]);
        const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
        std::snprintf(line, sizeof line,
                      "piece %u point speed %.3f at (%.2f %.2f %.2f) half (%.2f %.2f %.2f) v (%.3f %.3f %.3f) w (%.3f %.3f "
                      "%.3f) passing %d\n",
                      s, double(awake[k].first), double(c.GetX()), double(c.GetY()), double(c.GetZ()), double(h.GetX()),
                      double(h.GetY()), double(h.GetZ()), double(v.GetX()), double(v.GetY()), double(v.GetZ()),
                      double(w.GetX()), double(w.GetY()), double(w.GetZ()), s < m->ignore.size() ? m->ignore[s].n : 0);
        out += line;
    }
    return out;
}

void DebrisWorld::stats(float& minZ, float& maxZ, float& maxSpeed) const {
    minZ = maxZ = maxSpeed = 0;
    bool any = false;
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    for (std::uint32_t s = 0; s < m->piece.size(); ++s) {
        if (m->piece[s].IsInvalid()) continue;
        const float z = m->cur[s].p.z(), v = nl.GetLinearVelocity(m->piece[s]).Length();
        minZ = any ? std::min(minZ, z) : z;
        maxZ = any ? std::max(maxZ, z) : z;
        maxSpeed = std::max(maxSpeed, v);
        any = true;
    }
}

}  // namespace dc::physics

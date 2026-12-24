// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Physics/DebrisWorld.h"
#include "Physics/Blast.h"
#include "Physics/JoltAccess.h"
#include "Physics/PlayerBody.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif
#include <string>
#include <memory>
#include <initializer_list>
#include <functional>
#include <atomic>
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

#include <algorithm>
#include <deque>
#include <sstream>
#include <unordered_map>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <chrono>
#include <numeric>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <tuple>

namespace dc::physics {

namespace {

// DC_DEBRIS_JOURNAL=PATH: every call that changes the debris world, with its numbers, as it is made. Replayed
// (replayJournal) they repeat a whole game run in a test, without the game. A record: what, how many whole numbers,
// how many doubles, then those. Costs an append to a buffer, so it doesn't disturb the run it records.
enum class Op : std::uint8_t {
    Settings, AddPiece, RemovePiece, Blast, AddSolid, AddCapsule, AddSphere, MoveSolid, TeleportSolid, RemoveSolid,
    PushLimit, BearOn, Optimize, Threads, Advance, Blow, ThawNear, AddMesh
};
struct Journal {
    FILE* f = nullptr;
    Journal() = default;
    Journal(const Journal&) = delete;
    Journal& operator=(const Journal&) = delete;
    ~Journal() { if (f) std::fclose(f); }
    void open() {
        static std::mutex mtx;
        static std::map<std::string, int> worlds;
        if (const char* path = std::getenv("DC_DEBRIS_JOURNAL")) {
            const std::lock_guard<std::mutex> l(mtx);
            const int n = worlds[path]++;  // (each world its own file: PATH, PATH.1, ...)
            f = std::fopen(n ? (std::string(path) + "." + std::to_string(n)).c_str() : path, "wb");
        }
    }
    void put(Op op, std::initializer_list<std::uint32_t> ints, std::initializer_list<double> nums) {
        if (!f) return;
        const std::uint8_t head[3] = {std::uint8_t(op), std::uint8_t(ints.size()), std::uint8_t(nums.size())};
        std::fwrite(head, 1, 3, f);
        if (ints.size()) std::fwrite(ints.begin(), sizeof(std::uint32_t), ints.size(), f);
        if (nums.size()) std::fwrite(nums.begin(), sizeof(double), nums.size(), f);
    }
    // What a record's 255 numbers can't hold (a mesh) follows it, its size among the record's whole numbers.
    void raw(const void* data, std::size_t bytes) {
        if (f && bytes) std::fwrite(data, 1, bytes, f);
    }
};

constexpr JPH::ObjectLayer kSolid = 0, kMoving = 1;
constexpr JPH::BroadPhaseLayer kBpSolid(0), kBpMoving(1);
constexpr std::uint32_t kNone = UINT32_MAX;
// Bodies' user data: a piece's slot, or a solid's id with this bit set.
constexpr std::uint64_t kSolidBit = std::uint64_t(1) << 40;
constexpr std::uint64_t kVehicleBit = JoltAccess::kVehicleBit;
// A vehicle striking structure faster than this (m/s, along the contact's normal) gives it a blow.
constexpr float kVehicleBlowSpeed = 0.5f;
// Structure driving into a piece faster than this (m/s) passes through it: see OnContactValidate.
constexpr float kSweepSpeed = 3.0f;
// A piece held deeper than this (m) in a structure solid, and no less deep, for kPinchSteps steps in a row is
// pinched (between that solid and the ground or other structure) and passes through it.
constexpr float kPinchDepth = 0.03f;
constexpr int kPinchSteps = 3;
// Passing through a solid, a piece goes on passing until it is no deeper in it than this (m): about what a resting
// contact goes (Jolt's penetration slop is 2 cm). (Let go at kPinchDepth, a piece wedged about that deep among
// the beams of a fallen frame was caught and let go about 20 times a second, waking the pieces round it.)
constexpr float kClearDepth = 0.015f;
// A contact point further apart than this (m), and not closing fast enough to meet within the step, holds nothing up.
// Jolt reports contacts up to its speculative distance (2 cm) apart, and resting ones lie within a millimetre.
// (Counted as support, a slab piece lying on other things 15-17 mm above a beam end gave it 1.5 t, and it was still
// moving 2.5 minutes after the notch fell; a beam 12 mm under a slab piece lying across two floors took a third of it.)
constexpr float kBearGap = 0.002f;
// A piece that rested on something less than this long ago (s), and is still within contact range of it, still
// rests on it: a bounce low enough to stay in range (Jolt's 2 cm) is over in about 0.13 s.
constexpr double kBounceTime = 0.25;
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
    // Settled pieces, frozen (DebrisSettings::freezeTime), and how long each awake one has been still.
    std::vector<std::uint8_t> frozen;
    // Slots frozen, thawed or removed since the last takeFrozenChanges, each once (marked).
    std::vector<std::uint32_t> frozenChanged;
    std::vector<std::uint8_t> frozenChangedMark;
    void frozenChange(std::uint32_t sl) {
        if (frozenChangedMark.size() <= sl) frozenChangedMark.resize(std::size_t(sl) + 1, 0);
        if (!frozenChangedMark[sl]) frozenChangedMark[sl] = 1, frozenChanged.push_back(sl);
    }
    std::vector<float> stillTime;
    // Per slot: where it was when it last thawed its frozen neighbours (or appeared, or thawed itself). Once it has
    // moved 5 mm from there, frozen pieces touching it thaw if they lie higher (they may have rested on it) or level
    // with it and lighter (it may push them). One lower holds it up, and friction from what moves on top can't move
    // it: it is held by friction on its own weight and that one's too. Only a hit thaws it.
    std::vector<Pose> anchor;
    std::vector<std::uint32_t> awakeMark;  // per slot: the step it was last awake at an advance's end (computeLoads)
    std::uint32_t frozenCount = 0;
    std::uint64_t freezes = 0, thaws = 0;  // diagnostics
    // Diagnostics: thaws by cause (a hit, structure moving, something removed or teleported, what it rests on
    // thawing), and awake pieces kept from freezing by each condition at the last advance.
    std::uint64_t thawHit = 0, thawMove = 0, thawAround = 0, thawNear = 0;
    // Diagnostics of thaws by structure moving: queries, their margins, and the solids thawing most.
    std::uint64_t moveQueries = 0;
    double moveMarginSum = 0, moveMarginMax = 0;
    std::unordered_map<std::uint32_t, std::uint32_t> moveThawsBySolid;
    std::uint32_t moveSolid = 0;
    int thawCause = 0;  // 1 hit, 2 structure moving, 4 a piece it touches moving; else something removed
    std::uint32_t notStill = 0, notSupported = 0, notClear = 0, notYet = 0;
    // Frozen pieces hit hard enough to move (found in contact callbacks, per thread), thawed after the step.
    std::vector<std::vector<std::uint32_t>> toThaw = std::vector<std::vector<std::uint32_t>>(kThreadSlots);
    std::vector<std::uint32_t> toThawOverflow;
    void freeze(std::uint32_t sl);
    void thaw(std::uint32_t sl);
    void thawInBox(const JPH::AABox& b);
    // Thaws the frozen pieces within margin of a shape placed at a transform.
    void thawNearShape(const JPH::Shape* shape, const JPH::RMat44& at, float margin,
                       float heavierThan = std::numeric_limits<float>::infinity());
    void thawHits();
    std::vector<std::uint32_t> stamp;  // per slot: the advance that last moved it
    std::uint32_t advanceNo = 0;
    // Diagnostics, per slot: seconds it moved faster than the sleep speed, fading over 5 s; times it was pinched.
    std::vector<float> fastTime;
    std::vector<std::uint32_t> pinches;
    // Diagnostics: the fastest any piece has gone (at the end of an advance), and where and when.
    float fastestEver = 0;
    // Mesh solids have no thickness: a piece whose centre has got through one is behind its triangles, which then let it
    // go (a thin plate landing on its edge or spinning gets there, in spite of the continuous collision). So while there
    // are meshes, a line is drawn from where each awake piece's centre last was, and one that went through a triangle
    // from its front is put back in front, without the speed into it; its contacts do the rest.
    std::uint32_t meshes = 0;
    std::uint64_t heldUp = 0;
    std::vector<Eigen::Vector3f> over;  // per slot: that centre
    void holdInFront(std::uint32_t slot, JPH::BodyID id, JPH::BodyInterface& bi);
    double groundBottom = std::numeric_limits<double>::infinity();  // the lowest ground's lowest point (z)
    std::uint64_t fellOut = 0;
    // Pieces whose pose a step made non-finite (NaN or infinite). Each is put back where it was before that step
    // and removed at the end of the advance, before it can spread the NaN through its contacts; the first few are
    // described on stderr, with what it was made as (born, per slot).
    std::uint64_t nonFinite = 0;
    struct Born {
        Eigen::Vector3f centre = Eigen::Vector3f::Zero(), half = Eigen::Vector3f::Zero(), velocity = Eigen::Vector3f::Zero();
        float kg = 0;
        std::uint32_t advance = 0;
    };
    std::vector<Born> born;
    std::vector<std::uint32_t> broken;
    std::uint32_t fastestPiece = 0, fastestAdvance = 0;
    Eigen::Vector3f fastestAt = Eigen::Vector3f::Zero(), fastestVelocity = Eigen::Vector3f::Zero();
    std::vector<std::uint32_t> moved;

    struct Solid {
        JPH::BodyID body;
        SolidKind kind = SolidKind::Structure;
        bool pending = false;
        bool fixed = false;  // a mesh: static, never moved
        JPH::RVec3 target;
        JPH::Quat targetRot;
        std::uint32_t movedAt = 0;  // diagnostics: the advance that last moved it, and how far, m
        float movedBy = 0;
        JPH::AABox anchor;  // its box when frozen pieces near it were last thawed: they thaw when it has moved 5 mm
        float pushLimit = std::numeric_limits<float>::infinity();  // heavier pieces don't touch it (setPushLimit)
    };
    std::vector<Solid> solid;
    std::vector<std::uint32_t> freeSolids, pendingSolids;
    // bearOn: forces from outside on pieces, for the next advance (bearNow: during it).
    struct Bearing {
        std::uint32_t slot = 0;
        JPH::Vec3 force;
        JPH::RVec3 point;
    };
    std::vector<Bearing> bearNext, bearNow;
    std::vector<double> borne;  // per slot, in computeLoads: the kg the bearing adds
    std::uint32_t solids = 0;

    double accum = 0, lastMs = 0;
    DebrisWorld::AdvanceTimes times;
    JPH::BodyIDVector active;
    std::vector<WorldActor*> actors;
    // Vehicles' parts, the ball and the player's capsule share a group whose members don't collide.
    JPH::Ref<JPH::GroupFilterTable> groups;
    // Blows vehicles gave structure this advance (and soft-body ones since the last: addBlow): the solid, the impulse
    // (N s) and where.
    struct VehicleBlow {
        std::uint32_t solid;
        Eigen::Vector3d impulse, point;
    };
    std::vector<VehicleBlow> vehicleBlows;
    std::uint32_t awake = 0;  // pieces awake after the last step

    // Loads on solids. Each piece's contacts push it by m (v_end - v_start) - m g T over an advance of T
    // seconds (its momentum change less gravity's share); whatever a pile is pushed by, it pushes back on the
    // solids it touches. Contacts are recorded per thread as Jolt reports them.
    struct Rec {
        std::uint64_t a, b;
        Eigen::Vector3f p;
        float depth;
        float up;  // the upward part of b's push on a (its normal's z); with a solid, of the solid's push on the piece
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
        Eigen::Vector3f point;  // sum of contact points, each times its weight; divided by weight when used
        float weight;           // how much it holds the piece up: its contacts' upward push, summed (0 from the side or above)
        float depth = 0;        // diagnostics: the deepest of its contacts, and how many there were
        int contacts = 0;
    };
    struct Under {  // a piece holding this one up, and how much (as Support::weight)
        std::uint32_t piece;
        float weight;
    };
    struct Links {  // what a piece touched when it was last awake; asleep, it still rests on it
        std::vector<Support> solids;
        std::vector<std::uint32_t> pieces;
        std::vector<Under> under;
        // What held it up the last time something did, and the step then (see kBounceTime).
        std::vector<Support> bore;
        std::vector<Under> boreUnder;
        std::uint32_t boreStep = 0;
    };
    std::vector<Links> links;
    std::vector<std::uint32_t> touched, parent, order, rank;
    std::vector<Eigen::Vector3d> carriedBlow, residualBlow;
    std::vector<double> compWeight, carried, residual;
    std::vector<int> loadIndex;  // per solid: its entry in loads, or -1
    std::vector<SolidLoad> loads;
    std::vector<double> loadWeight;
    double lastSeconds = 0;

    // Solids each piece overlapped when it appeared, passed through until it is clear of them.
    // (As many as there are: felled floors lie inside one another, and a piece among them touches 15 at once.)
    struct Ignore {
        std::vector<std::uint32_t> solid;
        bool has(std::uint32_t id) const { return std::find(solid.begin(), solid.end(), id) != solid.end(); }
    };
    std::vector<Ignore> ignore;
    std::vector<std::uint32_t> ignoring;
    // Piece and solid pairs a fast-moving solid swept through this step (per thread), to be passed through.
    std::vector<std::vector<std::pair<std::uint32_t, std::uint32_t>>> swept =
        std::vector<std::vector<std::pair<std::uint32_t, std::uint32_t>>>(kThreadSlots);
    std::vector<std::pair<std::uint32_t, std::uint32_t>> sweptOverflow;
    // Piece and solid contacts deeper than kPinchDepth this step (per thread), and each such pair of the last step:
    // how deep, and for how many steps in a row (sorted by piece, then solid).
    std::vector<std::vector<Rec>> deep = std::vector<std::vector<Rec>>(kThreadSlots);
    std::vector<Rec> deepOverflow;
    struct Pinch {
        std::uint32_t slot = 0, solid = 0;
        float depth = 0;
        int steps = 1;
    };
    std::vector<Pinch> pinch, pinchNow;
    std::vector<std::uint32_t> deepStep;  // per piece: the last step it was held deep in a solid (stepNo)
    std::uint32_t stepNo = 0;
    std::uint64_t sweptCount = 0, pinchedCount = 0;
    float fastestSolid = 0, fastestSolidTurn = 0;  // diagnostics: structure's fastest edge, m/s, and that solid's turning, rad/s
    std::uint32_t fastestSolidId = 0, fastestSolidAt = 0;
    void passSwept();

    class Listener final : public JPH::ContactListener {
    public:
        Impl* w = nullptr;
        JPH::ValidateResult OnContactValidate(const JPH::Body& b1, const JPH::Body& b2, JPH::RVec3Arg base,
                                              const JPH::CollideShapeResult& hit) override {
            std::uint64_t a = b1.GetUserData(), b = b2.GetUserData();
            if (((a & kSolidBit) != 0) == ((b & kSolidBit) != 0)) return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
            if ((a | b) & kVehicleBit) {
                // A vehicle against a solid: structure driving into it fast passes through, as it does through
                // debris (a vehicle can't hold a falling floor back either); the ground and slower structure hold it.
                const bool solid1 = (a & kSolidBit) != 0;
                const std::uint64_t sid = (solid1 ? a : b) & ~kSolidBit;
                if (sid >= w->solid.size() || w->solid[sid].kind != SolidKind::Structure)
                    return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
                const JPH::Body& sb = solid1 ? b1 : b2;
                const JPH::Body& vb = solid1 ? b2 : b1;
                const JPH::RVec3 at = base + hit.mContactPointOn1;
                const JPH::Vec3 axis = hit.mPenetrationAxis;
                const float al = axis.Length();
                const JPH::Vec3 out = al > 1e-6f ? (solid1 ? axis : -axis) / al : JPH::Vec3::sZero();
                const float drive = sb.GetPointVelocity(at).Dot(out);
                if (drive > kSweepSpeed && drive - vb.GetPointVelocity(at).Dot(out) > kSweepSpeed)
                    return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
                return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
            }
            // A piece heavier than a solid's push limit doesn't touch it (the player's capsule: the game's movement
            // meets those, Physics/PlayerBody.h).
            {
                const std::uint64_t sid = ((a & kSolidBit) ? a : b) & ~kSolidBit, pc = (a & kSolidBit) ? b : a;
                if (sid < w->solid.size() && pc < w->mass.size() && w->mass[pc] > w->solid[sid].pushLimit)
                    return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
            }
            // Structure driving into a piece fast (over kSweepSpeed, and faster than the piece moves away) passes
            // through it. The structure is moved by its own solver and debris can't hold it back: a falling floor
            // would sweep what lies below at its full speed and pin it against the ground or the floor below,
            // and Jolt, made to keep two immovable bodies apart, throws the piece out at many times that speed.
            // A piece falling onto structure, or riding on a floor that falls or swings, still rests on it.
            // The piece goes on passing until it is clear, so a floor that stops with pieces inside keeps them.
            const bool solid1 = (a & kSolidBit) != 0;
            const JPH::Body& sb = solid1 ? b1 : b2;
            const JPH::Body& pb = solid1 ? b2 : b1;
            const JPH::RVec3 at = base + hit.mContactPointOn1;
            const JPH::Vec3 axis = hit.mPenetrationAxis;  // body 2 moves along it to get out
            const float al = axis.Length();
            const JPH::Vec3 out = al > 1e-6f ? (solid1 ? axis : -axis) / al : JPH::Vec3::sZero();  // solid to piece
            const float drive = sb.GetPointVelocity(at).Dot(out);
            const std::uint64_t sid = (solid1 ? a : b) & ~kSolidBit;
            const bool body = sid < w->solid.size() && w->solid[sid].kind == SolidKind::Body;
            if (!body && drive > kSweepSpeed && drive - pb.GetPointVelocity(at).Dot(out) > kSweepSpeed) {
                const std::uint64_t pc = (a & kSolidBit) ? b : a, so = (a & kSolidBit) ? a : b;
                const std::size_t t = std::size_t(threadSlot());
                const std::pair<std::uint32_t, std::uint32_t> pr{std::uint32_t(pc), std::uint32_t(so & ~kSolidBit)};
                if (t < kThreadSlots) {
                    w->swept[t].push_back(pr);
                } else {
                    std::lock_guard<std::mutex> l(w->overflowMtx);
                    w->sweptOverflow.push_back(pr);
                }
                return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
            }
            if (a & kSolidBit) std::swap(a, b);
            if (w->ignore[a].has(std::uint32_t(b & ~kSolidBit))) return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
            return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
        }
        void OnContactAdded(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf,
                            JPH::ContactSettings&) override {
            if (w->frozenCount > 0) thawOnHit(b1, b2, mf);
            if ((b1.GetUserData() | b2.GetUserData()) & kVehicleBit) {
                vehicleStrikes(b1, b2, mf);
                return;
            }
            record(b1, b2, mf);
        }
        void OnContactPersisted(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf,
                                JPH::ContactSettings&) override {
            if (w->frozenCount > 0) thawOnHit(b1, b2, mf);
            if ((b1.GetUserData() | b2.GetUserData()) & kVehicleBit) return;
            record(b1, b2, mf);
        }

    private:
        // A frozen piece thaws when a vehicle touches it, or a moving body hits it hard enough that it would move
        // off faster than thawSpeed if it were free: (1 + e) m / (m + M) times the closing speed. A piece settling
        // onto it, or resting on it, doesn't; a small stone hitting a slab doesn't either.
        void thawOnHit(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf) {
            const std::uint64_t a = b1.GetUserData(), b = b2.GetUserData();
            if ((a | b) & kSolidBit) return;
            const bool f1 = !(a & kVehicleBit) && a < w->frozen.size() && w->frozen[a];
            const bool f2 = !(b & kVehicleBit) && b < w->frozen.size() && w->frozen[b];
            if (f1 == f2 || mf.mRelativeContactPointsOn2.size() == 0) return;
            const JPH::Body& mover = f1 ? b2 : b1;
            if (!mover.IsDynamic()) return;
            const std::uint64_t slot = f1 ? a : b;
            bool go = ((f1 ? b : a) & kVehicleBit) != 0;
            if (!go) {
                const JPH::RVec3 at = mf.GetWorldSpaceContactPointOn2(0);
                // Jolt's normal moves body 2 out of body 1: the bodies close along it at (v1 - v2).n.
                const float closing = (b1.GetPointVelocity(at) - b2.GetPointVelocity(at)).Dot(mf.mWorldSpaceNormal);
                const float inv = mover.GetMotionProperties()->GetInverseMass();
                const float hitter = inv > 0 ? 1.0f / inv : 0.0f, held = w->mass[slot];
                go = (1.0f + float(w->s.restitution)) * hitter / (hitter + held) * closing > float(w->s.thawSpeed);
            }
            if (!go) return;
            const std::size_t t = std::size_t(threadSlot());
            if (t < kThreadSlots) {
                w->toThaw[t].push_back(std::uint32_t(slot));
            } else {
                std::lock_guard<std::mutex> l(w->overflowMtx);
                w->toThawOverflow.push_back(std::uint32_t(slot));
            }
        }
        // A vehicle's part striking structure: the blow is what stops the part's closing speed there, m (1 + e) v,
        // with m its effective mass at that point along the normal.
        void vehicleStrikes(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf) {
            const std::uint64_t a = b1.GetUserData(), b = b2.GetUserData();
            const bool solid1 = (a & kSolidBit) != 0, solid2 = (b & kSolidBit) != 0;
            if (solid1 == solid2 || mf.mRelativeContactPointsOn2.size() == 0) return;
            const std::uint32_t sid = std::uint32_t((solid1 ? a : b) & ~kSolidBit);
            if (sid >= w->solid.size() || w->solid[sid].kind != SolidKind::Structure) return;
            const JPH::Body& vb = solid1 ? b2 : b1;
            const JPH::Body& sb = solid1 ? b1 : b2;
            JPH::RVec3 at = JPH::RVec3::sZero();
            for (JPH::uint k = 0; k < mf.mRelativeContactPointsOn2.size(); ++k) at += mf.GetWorldSpaceContactPointOn2(k);
            at /= JPH::Real(mf.mRelativeContactPointsOn2.size());
            const JPH::Vec3 n = solid1 ? -mf.mWorldSpaceNormal : mf.mWorldSpaceNormal;  // from the vehicle into the solid
            const float closing = (vb.GetPointVelocity(at) - sb.GetPointVelocity(at)).Dot(n);
            if (closing < kVehicleBlowSpeed || !vb.IsDynamic()) return;
            const JPH::Vec3 r = JPH::Vec3(at - vb.GetCenterOfMassPosition());
            const JPH::Vec3 rn = r.Cross(n);
            const float inv = vb.GetMotionProperties()->GetInverseMass() + rn.Dot(vb.GetInverseInertia().Multiply3x3(rn));
            if (inv <= 0) return;
            const float j = (1.0f + float(w->s.restitution)) * closing / inv;
            std::lock_guard<std::mutex> l(w->overflowMtx);
            w->vehicleBlows.push_back({sid, Eigen::Vector3d(n.GetX(), n.GetY(), n.GetZ()) * double(j),
                                       Eigen::Vector3d(double(at.GetX()), double(at.GetY()), double(at.GetZ()))});
        }

        // A contact holds a piece up (see Rec::up) only at the points where the two touch, or close fast enough to
        // meet within the step (kBearGap). Its load sits at those points.
        void record(const JPH::Body& b1, const JPH::Body& b2, const JPH::ContactManifold& mf) {
            const JPH::uint n = mf.mRelativeContactPointsOn2.size();
            if (n == 0) return;
            const JPH::Vec3 nrm = mf.mWorldSpaceNormal;
            const float stepTime = float(w->h);
            JPH::RVec3 all = JPH::RVec3::sZero(), bear = JPH::RVec3::sZero();
            JPH::uint bearing = 0;
            for (JPH::uint k = 0; k < n; ++k) {
                const JPH::RVec3 p1 = mf.GetWorldSpaceContactPointOn1(k), p2 = mf.GetWorldSpaceContactPointOn2(k);
                all += p2;
                // Jolt's normal moves body 2 out of body 1: they close along it at (v1 - v2).n, and are apart by
                // -(p1 - p2).n.
                const float depth = JPH::Vec3(p1 - p2).Dot(nrm);
                const float closing = (b1.GetPointVelocity(p1) - b2.GetPointVelocity(p2)).Dot(nrm);
                if (depth > -(kBearGap + std::max(0.0f, closing) * stepTime)) bear += p2, ++bearing;
            }
            const JPH::RVec3 at = bearing ? bear / JPH::Real(bearing) : all / JPH::Real(n);
            // Jolt's normal moves body 2 out of body 1: it is body 1's push on body 2.
            const float nz = bearing ? nrm.GetZ() : 0.0f;
            const Rec r{b1.GetUserData(), b2.GetUserData(),
                        Eigen::Vector3f(float(at.GetX()), float(at.GetY()), float(at.GetZ())), mf.mPenetrationDepth,
                        (b1.GetUserData() & kSolidBit) ? nz : -nz};
            const bool isDeep = mf.mPenetrationDepth > kPinchDepth && ((r.a & kSolidBit) != 0) != ((r.b & kSolidBit) != 0);
            const std::size_t t = std::size_t(threadSlot());
            if (t < kThreadSlots) {
                w->recs[t].push_back(r);
                if (isDeep) w->deep[t].push_back(r);
            } else {
                std::lock_guard<std::mutex> l(w->overflowMtx);
                w->overflow.push_back(r);
                if (isDeep) w->deepOverflow.push_back(r);
            }
        }
    };
    Listener listener;

    JPH::AABox bounds(JPH::BodyID id) const { return sys.GetBodyInterfaceNoLock().GetTransformedShape(id).GetWorldSpaceBounds(); }
    void computeLoads(int steps);
    std::uint32_t addSolidShape(const JPH::RefConst<JPH::Shape>& shape, const Eigen::Vector3d& centre,
                                const Eigen::Quaterniond& rot, SolidKind kind, bool fixed = false);
    void dropClearIgnores();
    // Diagnostics (DC_DEBRIS_KICKS): pieces that just went past 25 m/s, with what they touch.
    std::vector<float> kickSpeed;
    int kickStep = 0;
    Journal journal;  // DC_DEBRIS_JOURNAL
    std::vector<int> thawStep;            // per slot: the kick step it last thawed in (DC_DEBRIS_KICKS), -1 never
    std::vector<std::uint8_t> thawWhy;    // and thawCause then
    void reportKicks();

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
        thawInBox(b);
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
                                               const Eigen::Quaterniond& rot, SolidKind kind, bool fixed) {
    if (solids >= s.maxSolids) return kNone;
    JPH::BodyCreationSettings bs(shape, toR(centre), toJ(rot), fixed ? JPH::EMotionType::Static : JPH::EMotionType::Kinematic,
                                 kSolid);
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
    if (kind == SolidKind::Body) b->SetCollisionGroup(JPH::CollisionGroup(groups, JoltAccess::kVehicleGroup, JoltAccess::kVehicleSubGroups - 1));
    solid[id] = Solid{};
    solid[id].body = b->GetID();
    solid[id].kind = kind;
    solid[id].fixed = fixed;
    bi.AddBody(b->GetID(), JPH::EActivation::DontActivate);
    solid[id].anchor = bounds(b->GetID());
    if (kind == SolidKind::Ground) groundBottom = std::min(groundBottom, double(solid[id].anchor.mMin.GetZ()));
    thawInBox(solid[id].anchor);  // frozen pieces don't collide with it (kinematic both): what it appears in thaws
    ++solids;
    if (fixed && meshes++ == 0)
        for (std::size_t k = 0; k < piece.size(); ++k) over[k] = cur[k].p;  // (not kept while there were none)
    return id;
}

void DebrisWorld::Impl::holdInFront(std::uint32_t slot, JPH::BodyID id, JPH::BodyInterface& bi) {
    const Eigen::Vector3f from = over[slot], to = cur[slot].p, d = to - from;
    const float thin = born[slot].half.minCoeff();
    if (d.squaredNorm() < 0.0625f * thin * thin) return;  // (a quarter of its thinnest half: it adds up until it matters)
    over[slot] = to;
    struct OnlyMeshes : JPH::BodyFilter {
        bool ShouldCollideLocked(const JPH::Body& b) const override { return b.IsStatic(); }
    } filter;
    const JPH::RRayCast ray{JPH::RVec3(from.x(), from.y(), from.z()), JPH::Vec3(d.x(), d.y(), d.z())};
    JPH::RayCastResult hit;
    if (!sys.GetNarrowPhaseQueryNoLock().CastRay(ray, hit, JPH::SpecifiedBroadPhaseLayerFilter(kBpSolid),
                                                 JPH::SpecifiedObjectLayerFilter(kSolid), filter))
        return;
    const JPH::Body* b = sys.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID);
    if (!b) return;
    const JPH::RVec3 p = ray.GetPointOnRay(hit.mFraction);
    const JPH::Vec3 nj = b->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, p);
    const Eigen::Vector3f n(nj.GetX(), nj.GetY(), nj.GetZ()), at(float(p.GetX()), float(p.GetY()), float(p.GetZ()));
    if (d.dot(n) >= 0) return;  // out through its back
    const Eigen::Vector3f back = to + (thin - (to - at).dot(n)) * n;
    bi.SetPosition(id, JPH::RVec3(back.x(), back.y(), back.z()), JPH::EActivation::DontActivate);
    const JPH::Vec3 v = bi.GetLinearVelocity(id);
    if (const float in = v.Dot(nj); in < 0) bi.SetLinearVelocity(id, v - in * nj);
    cur[slot].p = over[slot] = back;
    ++heldUp;
}

void DebrisWorld::Impl::reportKicks() {
    ++kickStep;
    const JPH::BodyInterface& nl = sys.GetBodyInterfaceNoLock();
    if (kickSpeed.size() < piece.size()) kickSpeed.resize(piece.size(), 0.f);
    for (const JPH::BodyID id : active) {
        const JPH::uint64 slot = nl.GetUserData(id);
        if (nl.GetMotionType(id) != JPH::EMotionType::Dynamic || slot >= piece.size()) continue;
        const JPH::Vec3 v = nl.GetLinearVelocity(id);
        const float sp = v.Length(), before = kickSpeed[slot];
        kickSpeed[slot] = sp;
        if (sp < 25.f || before >= 25.f) continue;
        const JPH::RVec3 c = nl.GetCenterOfMassPosition(id);
        const JPH::Vec3 hx = nl.GetShape(id)->GetLocalBounds().GetExtent();
        if (thawStep.size() < piece.size()) thawStep.resize(piece.size(), -1), thawWhy.resize(piece.size(), 0);
        std::fprintf(stderr, "DC kick: step %d: piece %u (made %u advances ago, thawed %s%d steps ago, cause %d) ", kickStep,
                     unsigned(slot), advanceNo - born[slot].advance, thawStep[slot] < 0 ? "never " : "", thawStep[slot] < 0 ? 0 : kickStep - thawStep[slot],
                     int(thawWhy[slot]));
        std::fprintf(stderr, "DC kick: step %d: piece %u %.1f -> %.1f m/s at (%.2f %.2f %.2f) half (%.2f %.2f %.2f) v (%.1f %.1f %.1f) "
                     "mass %.0f kg, w %.1f rad/s\n",
                     kickStep, unsigned(slot), double(before), double(sp), double(c.GetX()), double(c.GetY()), double(c.GetZ()),
                     double(hx.GetX()), double(hx.GetY()), double(hx.GetZ()), double(v.GetX()), double(v.GetY()), double(v.GetZ()),
                     [&] {
                         JPH::BodyLockRead lock(sys.GetBodyLockInterfaceNoLock(), id);
                         return lock.Succeeded() ? 1.0 / std::max(1e-9, double(lock.GetBody().GetMotionProperties()->GetInverseMass())) : 0.0;
                     }(),
                     double(nl.GetAngularVelocity(id).Length()));
        std::vector<std::uint64_t> seen;
        auto show = [&](const Rec& r) {
            std::uint64_t other;
            if (r.a == slot) other = r.b;
            else if (r.b == slot) other = r.a;
            else return;
            if (std::find(seen.begin(), seen.end(), other) != seen.end() || seen.size() >= 16) return;
            seen.push_back(other);
            if (other & kSolidBit) {
                const std::uint32_t sid = std::uint32_t(other & ~kSolidBit);
                if (sid < solid.size() && !solid[sid].body.IsInvalid()) {
                    const JPH::Vec3 sv = nl.GetLinearVelocity(solid[sid].body);
                    const JPH::Vec3 sh = nl.GetShape(solid[sid].body)->GetLocalBounds().GetExtent();
                    std::fprintf(stderr, "    touches solid %u half (%.2f %.2f %.2f) v (%.1f %.1f %.1f) w %.1f at (%.2f %.2f %.2f) depth %.3f%s\n",
                                 sid, double(sh.GetX()), double(sh.GetY()), double(sh.GetZ()), double(sv.GetX()),
                                 double(sv.GetY()), double(sv.GetZ()), double(nl.GetAngularVelocity(solid[sid].body).Length()),
                                 double(r.p.x()), double(r.p.y()), double(r.p.z()), double(r.depth),
                                 solid[sid].kind == SolidKind::Ground ? " ground" : "");
                    if (ignore[slot].has(std::uint32_t(sid))) std::fprintf(stderr, "      (passing it now)\n");
                }
            } else if (other < piece.size() && !piece[other].IsInvalid()) {
                const JPH::Vec3 pv = nl.GetLinearVelocity(piece[other]);
                const JPH::Vec3 ph = nl.GetShape(piece[other])->GetLocalBounds().GetExtent();
                const JPH::RVec3 pc = nl.GetCenterOfMassPosition(piece[other]);
                std::fprintf(stderr, "    touches piece %u half (%.2f %.2f %.2f) at (%.2f %.2f %.2f) v (%.1f %.1f %.1f) w %.1f contact (%.2f %.2f %.2f) depth %.3f%s\n",
                             unsigned(other), double(ph.GetX()), double(ph.GetY()), double(ph.GetZ()), double(pc.GetX()),
                             double(pc.GetY()), double(pc.GetZ()), double(pv.GetX()), double(pv.GetY()), double(pv.GetZ()),
                             double(nl.GetAngularVelocity(piece[other]).Length()),
                             double(r.p.x()), double(r.p.y()), double(r.p.z()), double(r.depth),
                             other < frozen.size() && frozen[other] ? " frozen" : nl.IsActive(piece[other]) ? "" : " asleep");
            }
        };
        for (const std::vector<Rec>& rv : recs)
            for (const Rec& r : rv) show(r);
        for (const Rec& r : overflow) show(r);
    }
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
        // A piece frozen after the last advance reports nothing now: it keeps what it rested on. (One put to sleep
        // went to sleep during a step, and reported that step's contacts.)
        if (frozen[sl]) continue;
        links[sl].solids.clear();
        links[sl].pieces.clear();
        links[sl].under.clear();
    }
    prevAwake.swap(awakeSlots);

    // This advance'sl contacts (only awake pieces report them; asleep, a piece keeps what it last touched).
    // A frozen piece keeps the neighbours it froze with; a contact with an awake one counts from that one's side.
    auto addPieceLink = [this](std::uint32_t a, std::uint32_t b) {
        if (frozen[a]) return;
        auto& v = links[a].pieces;
        if (std::find(v.begin(), v.end(), b) == v.end()) v.push_back(b);
    };
    auto addUnder = [this](std::uint32_t a, std::uint32_t b, float w) {  // b holds a up by w
        if (frozen[a] || w <= 0) return;
        auto& v = links[a].under;
        auto it = std::find_if(v.begin(), v.end(), [b](const Under& u) { return u.piece == b; });
        if (it == v.end()) v.push_back({b, w});
        else it->weight += w;
    };
    auto take = [&](const Rec& r) {
        std::uint64_t a = r.a, b = r.b;
        if ((a & kSolidBit) && (b & kSolidBit)) return;
        if (a & kSolidBit) std::swap(a, b);
        const std::uint32_t pa = std::uint32_t(a);
        if (pa >= piece.size() || piece[pa].IsInvalid()) return;
        if (b & kSolidBit) {
            // A solid holds a pile up as far as it pushes it upward: a floor fully, a wall beside it or a beam
            // lying on it not at all (that beam rests on the pile, and the pile on what is under it).
            const std::uint32_t id = std::uint32_t(b & ~kSolidBit);
            const float w = std::max(0.0f, r.up);
            auto& v = links[pa].solids;
            auto it = std::find_if(v.begin(), v.end(), [id](const Support& x) { return x.solid == id; });
            if (it == v.end()) v.push_back({id, r.p * w, w, r.depth, 1});
            else it->point += r.p * w, it->weight += w, it->depth = std::max(it->depth, r.depth), ++it->contacts;
        } else {
            const std::uint32_t pb = std::uint32_t(b);
            if (pb >= piece.size() || piece[pb].IsInvalid()) return;
            addPieceLink(pa, pb);
            addPieceLink(pb, pa);
            addUnder(pa, pb, r.up);
            addUnder(pb, pa, -r.up);
        }
    };
    for (std::vector<Rec>& v : recs) {
        for (const Rec& r : v) take(r);
        v.clear();
    }
    for (const Rec& r : overflow) take(r);
    overflow.clear();
    // A piece that nothing holds up now, but that rested on something within kBounceTime and is still within
    // contact range of it, is in a short low bounce: it still rests there, as its weight does on average over the
    // bounce. (Let go, its weight left the support for the flight, and the landing, slower than a blow, gave
    // nothing back: 2 % of a dropped piece's momentum went missing in its small bounces.)
    for (const std::uint32_t sl : touched) {
        if (piece[sl].IsInvalid() || frozen[sl]) continue;
        Links& lk = links[sl];
        bool bears = false;
        for (const Support& sp : lk.solids) bears |= sp.weight > 0;
        for (const Under& u : lk.under) bears |= u.weight > 0;
        if (bears) {
            lk.bore.clear();
            for (const Support& sp : lk.solids)
                if (sp.weight > 0) lk.bore.push_back(sp);
            lk.boreUnder = lk.under;
            lk.boreStep = stepNo;
            continue;
        }
        if (lk.bore.empty() && lk.boreUnder.empty()) continue;
        if (double(stepNo - lk.boreStep) * h > kBounceTime) {
            lk.bore.clear();
            lk.boreUnder.clear();
            continue;
        }
        for (Support& sp : lk.solids)
            for (const Support& b : lk.bore)
                if (b.solid == sp.solid) sp.weight = b.weight, sp.point = b.point;
        for (const Under& b : lk.boreUnder)
            if (std::find(lk.pieces.begin(), lk.pieces.end(), b.piece) != lk.pieces.end()) lk.under.push_back(b);
    }

    // Piles: pieces linked by contact. Each pile'sl contacts with solids share its momentum change.
    const std::uint32_t n = std::uint32_t(piece.size());
    parent.resize(n);
    std::iota(parent.begin(), parent.end(), 0u);
    auto find = [this](std::uint32_t x) {
        while (parent[x] != x) x = parent[x] = parent[parent[x]];
        return x;
    };
    // (A frozen piece's link to one awake now is old: that one's own links say whether they still touch.)
    for (const std::uint32_t sl : touched) awakeMark[sl] = stepNo;
    for (std::uint32_t sl = 0; sl < n; ++sl)
        if (!piece[sl].IsInvalid())
            for (const std::uint32_t o : links[sl].pieces)
                if (o < n && !piece[o].IsInvalid() && !(frozen[sl] && awakeMark[o] == stepNo && !frozen[o])) {
                    const std::uint32_t ra = find(sl), rb = find(o);
                    if (ra != rb) parent[ra] = rb;
                }
    compWeight.assign(n, 0.0);
    for (std::uint32_t sl = 0; sl < n; ++sl)
        if (!piece[sl].IsInvalid())
            for (const Support& sp : links[sl].solids) compWeight[find(sl)] += sp.weight;
    constexpr double g = 9.81;
    carried.assign(n, 0.0);
    carriedBlow.assign(n, Eigen::Vector3d::Zero());
    std::size_t k = 0;
    for (std::uint32_t sl = 0; sl < n; ++sl) {
        if (piece[sl].IsInvalid()) continue;
        while (k < touched.size() && touched[k] < sl) ++k;
        const std::uint32_t r = find(sl);
        const bool nowSupported = compWeight[r] > 0;
        if (nowSupported && !supported[sl] && k < touched.size() && touched[k] == sl) {
            // Landing: it came down faster than 0.5 m/s from the air onto something that rests on a solid. The
            // blow is its momentum change beyond its weight, at most a full stop and bounce. A piece already
            // resting there gives no blows as its support moves: that is its inertia (see SolidLoad).
            const double vin = double(vel[sl].z() - dv[k].z()), taken = double(dv[k].z());
            if (vin < -0.5 && taken > 0)
                carriedBlow[sl].z() = double(mass[sl]) * std::min(taken, -vin * (1.0 + s.restitution));
        }
        supported[sl] = nowSupported ? 1 : 0;
    }

    // Each piece passes its mass, what rests on it and any blow on to what holds it up: the solids and the pieces
    // under it, in proportion to how much each pushes it upward. Highest first, so a piece has all it carries
    // before it passes it on; it passes to lower pieces only, so nothing goes round in a loop. A beam in a heap
    // then carries what lies on it, and a piece shifting changes the loads under it only. (Shared over the whole
    // heap by contact instead, every piece that settled moved some weight on every beam in it, and in the 30-storey
    // drop that woke about 750 frame nodes a second for minutes after the fall.)
    order.clear();
    for (std::uint32_t sl = 0; sl < n; ++sl)
        if (!piece[sl].IsInvalid()) order.push_back(sl);
    std::sort(order.begin(), order.end(), [this](std::uint32_t a, std::uint32_t b) {
        const float za = cur[a].p.z(), zb = cur[b].p.z();
        return za != zb ? za > zb : a < b;
    });
    rank.resize(n);
    for (std::uint32_t i = 0; i < order.size(); ++i) rank[order[i]] = i;
    residual.assign(n, 0.0);
    residualBlow.assign(n, Eigen::Vector3d::Zero());
    for (SolidLoad& l : loads) loadIndex[l.solid] = -1;
    loads.clear();
    loadWeight.clear();
    auto loadOn = [this](std::uint32_t id) -> std::size_t {
        int& li = loadIndex[id];
        if (li < 0) {
            li = int(loads.size());
            loads.push_back({id, 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
            loadWeight.push_back(0.0);
        }
        return std::size_t(li);
    };
    auto put = [&](const Support& sp, double kg, const Eigen::Vector3d& blow) {
        const std::size_t li = loadOn(sp.solid);
        loads[li].mass += kg;
        loads[li].weight.z() -= kg * g * T;
        loads[li].blow -= blow;
        loads[li].point += (sp.point / sp.weight).cast<double>() * kg;
        loadWeight[li] += kg;
    };
    auto holds = [this](const Support& sp) {
        return sp.weight > 0 && sp.solid < solid.size() && !solid[sp.solid].body.IsInvalid();
    };
    borne.assign(n, 0.0);
    for (const Bearing& b : bearNow)
        if (b.slot < n) borne[b.slot] += std::max(0.0, -double(b.force.GetZ())) / g;
    for (const std::uint32_t sl : order) {
        carried[sl] += double(mass[sl]) + borne[sl];
        const std::uint32_t rk = rank[sl];
        double total = 0;
        for (const Support& sp : links[sl].solids)
            if (holds(sp)) total += sp.weight;
        for (const Under& u : links[sl].under)
            if (u.piece < n && !piece[u.piece].IsInvalid() && rank[u.piece] > rk) total += u.weight;
        if (total <= 0) {
            // Held by friction at its sides, or only by pieces no lower than itself: its pile's supports share it.
            const std::uint32_t r = find(sl);
            residual[r] += carried[sl];
            residualBlow[r] += carriedBlow[sl];
            continue;
        }
        for (const Support& sp : links[sl].solids)
            if (holds(sp)) put(sp, carried[sl] * sp.weight / total, carriedBlow[sl] * (sp.weight / total));
        for (const Under& u : links[sl].under)
            if (u.piece < n && !piece[u.piece].IsInvalid() && rank[u.piece] > rk) {
                carried[u.piece] += carried[sl] * u.weight / total;
                carriedBlow[u.piece] += carriedBlow[sl] * (u.weight / total);
            }
    }
    for (std::uint32_t sl = 0; sl < n; ++sl) {
        if (piece[sl].IsInvalid() || links[sl].solids.empty()) continue;
        const std::uint32_t r = find(sl);
        if (compWeight[r] <= 0 || (residual[r] <= 0 && residualBlow[r].isZero())) continue;
        for (const Support& sp : links[sl].solids)
            if (holds(sp)) put(sp, residual[r] * sp.weight / compWeight[r], residualBlow[r] * (sp.weight / compWeight[r]));
    }
    for (std::size_t i = 0; i < loads.size(); ++i)
        if (loadWeight[i] > 0) loads[i].point /= loadWeight[i];
    for (const VehicleBlow& vb : vehicleBlows) {
        if (vb.solid >= solid.size() || solid[vb.solid].body.IsInvalid()) continue;
        int& li = loadIndex[vb.solid];
        if (li < 0) {
            li = int(loads.size());
            loads.push_back({vb.solid, 0.0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), vb.point});
            loadWeight.push_back(0.0);
        }
        loads[std::size_t(li)].blow += vb.impulse;
    }
    vehicleBlows.clear();
}

void DebrisWorld::Impl::passSwept() {
    ++stepNo;
    auto add = [&](std::uint32_t sl, std::uint32_t id) {
        if (sl >= ignore.size() || piece[sl].IsInvalid()) return false;
        Ignore& ig = ignore[sl];
        if (ig.has(id)) return false;
        if (ig.solid.empty()) ignoring.push_back(sl);
        ig.solid.push_back(id);
        return true;
    };
    for (auto& v : swept) {
        for (const auto& [sl, id] : v) sweptCount += add(sl, id);
        v.clear();
    }
    for (const auto& [sl, id] : sweptOverflow) sweptCount += add(sl, id);
    sweptOverflow.clear();

    // Pinches: a piece held deep in a solid that the position solver doesn't get it out of. Landing on a floor
    // also goes deep for a step or two, but each step leaves it less deep. Every solid it is deep in counts by itself:
    // jammed among several that don't move, each step adds to the forces they hold it with (the solver starts from the
    // last step's), and the first one to go lets the others throw it. (Counted for one solid a piece, and with four at
    // most passed through, pieces under a felled tower's floors were held by ten at 50 to 200 times their weight, and
    // left at 60 to 150 m/s.)
    if (deepStep.size() < piece.size()) deepStep.resize(piece.size());
    pinchNow.clear();
    auto take = [&](const Rec& r) {
        const bool solidA = (r.a & kSolidBit) != 0;
        const std::uint64_t sl = solidA ? r.b : r.a;
        const std::uint32_t id = std::uint32_t((solidA ? r.a : r.b) & ~kSolidBit);
        if (sl >= deepStep.size() || id >= solid.size() || solid[id].kind == SolidKind::Ground) return;
        deepStep[sl] = stepNo;
        pinchNow.push_back({std::uint32_t(sl), id, r.depth, 1});
    };
    for (auto& v : deep) {
        for (const Rec& r : v) take(r);
        v.clear();
    }
    for (const Rec& r : deepOverflow) take(r);
    deepOverflow.clear();
    std::sort(pinchNow.begin(), pinchNow.end(), [](const Pinch& a, const Pinch& b) {
        return a.slot != b.slot ? a.slot < b.slot : a.solid != b.solid ? a.solid < b.solid : a.depth > b.depth;
    });
    pinchNow.erase(std::unique(pinchNow.begin(), pinchNow.end(),  // (a pair's deepest contact)
                               [](const Pinch& a, const Pinch& b) { return a.slot == b.slot && a.solid == b.solid; }),
                   pinchNow.end());
    auto was = pinch.begin();
    for (Pinch& p : pinchNow) {
        while (was != pinch.end() && (was->slot < p.slot || (was->slot == p.slot && was->solid < p.solid))) ++was;
        if (was != pinch.end() && was->slot == p.slot && was->solid == p.solid && p.depth > was->depth - 0.001f)
            p.steps = was->steps + 1;
        if (p.steps < kPinchSteps) continue;
        p.steps = 0;
        if (!add(p.slot, p.solid)) continue;
        ++pinchedCount;
        if (pinches.size() <= p.slot) pinches.resize(piece.size(), 0);
        ++pinches[p.slot];
    }
    pinch.swap(pinchNow);
}

void DebrisWorld::Impl::dropClearIgnores() {
    const JPH::BodyInterface& nl = sys.GetBodyInterfaceNoLock();
    for (std::size_t i = 0; i < ignoring.size();) {
        const std::uint32_t sl = ignoring[i];
        Ignore& ig = ignore[sl];
        // Asleep or frozen, it touches nothing, and what it passes through is only checked again once it moves.
        // (A heap holds hundreds of pieces lodged in structure: checking them all took 1 ms an advance.)
        if (!piece[sl].IsInvalid() && !nl.IsActive(piece[sl])) {
            ++i;
            continue;
        }
        if (!piece[sl].IsInvalid()) {
            JPH::AABox pb = bounds(piece[sl]);
            pb.ExpandBy(JPH::Vec3::sReplicate(0.02f));
            // Clear once their boxes are apart, or overlap by no more than a resting contact does (kClearDepth).
            auto inside = [&](JPH::BodyID sb) {
                if (!pb.Overlaps(bounds(sb))) return false;
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                const JPH::TransformedShape ps = nl.GetTransformedShape(piece[sl]);
                nl.GetTransformedShape(sb).CollideShape(ps.mShape.GetPtr(), ps.GetShapeScale(), ps.GetCenterOfMassTransform(),
                                                         JPH::CollideShapeSettings(), JPH::RVec3::sZero(), hits);
                for (const JPH::CollideShapeResult& r : hits.mHits)
                    if (r.mPenetrationDepth > kClearDepth) return true;
                return false;
            };
            for (std::size_t k = 0; k < ig.solid.size();) {
                const std::uint32_t id = ig.solid[k];
                if (id < solid.size() && !solid[id].body.IsInvalid() && inside(solid[id].body)) {
                    ++k;
                } else {
                    ig.solid[k] = ig.solid.back();
                    ig.solid.pop_back();
                }
            }
        } else {
            ig.solid.clear();
        }
        if (ig.solid.empty()) {
            ignoring[i] = ignoring.back();
            ignoring.pop_back();
        } else {
            ++i;
        }
    }
}

void DebrisWorld::Impl::freeze(std::uint32_t sl) {
    JPH::BodyInterface& bi = sys.GetBodyInterface();
    bi.SetLinearAndAngularVelocity(piece[sl], JPH::Vec3::sZero(), JPH::Vec3::sZero());
    bi.SetMotionType(piece[sl], JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
    bi.DeactivateBody(piece[sl]);
    frozen[sl] = 1;
    ++frozenCount;
    ++freezes;
    frozenChange(sl);
    prev[sl] = cur[sl];
    vel[sl] = Eigen::Vector3f::Zero();
}

void DebrisWorld::Impl::thaw(std::uint32_t sl) {
    if (sl >= frozen.size() || !frozen[sl] || piece[sl].IsInvalid()) return;
    frozen[sl] = 0;
    --frozenCount;
    ++thaws;
    frozenChange(sl);
    ++(thawCause == 1 ? thawHit : thawCause == 2 ? thawMove : thawCause == 4 ? thawNear : thawAround);
    if (thawCause == 2) ++moveThawsBySolid[moveSolid];
    stillTime[sl] = 0;
    anchor[sl] = cur[sl];
    if (thawStep.size() < piece.size()) thawStep.resize(piece.size(), -1), thawWhy.resize(piece.size(), 0);
    thawStep[sl] = kickStep, thawWhy[sl] = std::uint8_t(thawCause);
    sys.GetBodyInterface().SetMotionType(piece[sl], JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
}

void DebrisWorld::Impl::thawInBox(const JPH::AABox& b) {
    if (frozenCount == 0) return;
    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
    sys.GetBroadPhaseQuery().CollideAABox(b, hits, JPH::SpecifiedBroadPhaseLayerFilter(kBpMoving),
                                          JPH::SpecifiedObjectLayerFilter(kMoving));
    const JPH::BodyInterface& nl = sys.GetBodyInterfaceNoLock();
    for (const JPH::BodyID id : hits.mHits) {
        const std::uint64_t ud = nl.GetUserData(id);
        if (!(ud & (kSolidBit | kVehicleBit)) && ud < frozen.size() && frozen[ud]) thaw(std::uint32_t(ud));
    }
}

void DebrisWorld::Impl::thawNearShape(const JPH::Shape* shape, const JPH::RMat44& at, float margin, float heavierThan) {
    if (frozenCount == 0) return;
    // Only the frozen are tested shape against shape: in a falling building the moving pieces near each falling
    // beam are many, and testing them all took 10 ms an advance. (And none heavier than what the solid touches.)
    struct OnlyFrozen : JPH::BodyFilter {
        const std::vector<std::uint8_t>& frozen;
        const std::vector<float>& mass;
        float limit;
        OnlyFrozen(const std::vector<std::uint8_t>& f, const std::vector<float>& m, float l) : frozen(f), mass(m), limit(l) {}
        bool ShouldCollideLocked(const JPH::Body& b) const override {
            const std::uint64_t ud = b.GetUserData();
            return !(ud & (kSolidBit | kVehicleBit)) && ud < frozen.size() && frozen[ud] && !(mass[ud] > limit);
        }
    } only(frozen, mass, heavierThan);
    JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
    JPH::CollideShapeSettings cs;
    cs.mMaxSeparationDistance = margin;
    sys.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sOne(), at, cs, JPH::RVec3::sZero(), hits,
                                           JPH::SpecifiedBroadPhaseLayerFilter(kBpMoving), JPH::SpecifiedObjectLayerFilter(kMoving), only);
    const JPH::BodyInterface& nl = sys.GetBodyInterfaceNoLock();
    for (const JPH::CollideShapeResult& r : hits.mHits) {
        const std::uint64_t ud = nl.GetUserData(r.mBodyID2);
        if (!(ud & (kSolidBit | kVehicleBit)) && ud < frozen.size() && frozen[ud]) thaw(std::uint32_t(ud));
    }
}

void DebrisWorld::Impl::thawHits() {
    thawCause = 1;
    for (auto& v : toThaw) {
        for (const std::uint32_t sl : v) thaw(sl);
        v.clear();
    }
    for (const std::uint32_t sl : toThawOverflow) thaw(sl);
    toThawOverflow.clear();
    thawCause = 0;
}

DebrisWorld::DebrisWorld(const DebrisSettings& s) : m(std::make_unique<Impl>()) {
    initJolt();
    m->s = s;
    m->h = 1.0 / std::max(1.0, s.stepHz);
    m->journal.open();
    m->journal.put(Op::Settings, {std::uint32_t(s.maxStepsPerAdvance), std::uint32_t(s.threads), s.maxPieces, s.maxSolids,
                                  std::uint32_t(s.velocitySteps), std::uint32_t(s.positionSteps)},
                   {s.stepHz, s.friction, s.restitution, s.sleepSpeed, s.sleepTime, s.freezeTime, s.freezeSpeed,
                    s.thawSpeed, s.fallOut, s.warmStartCap});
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
    ps.mMaxWarmStartVelocity = static_cast<float>(s.warmStartCap);
    m->sys.SetPhysicsSettings(ps);
    m->listener.w = m.get();
    m->sys.SetContactListener(&m->listener);
    m->groups = new JPH::GroupFilterTable(JoltAccess::kVehicleSubGroups);
    for (JPH::CollisionGroup::SubGroupID i = 0; i < JoltAccess::kVehicleSubGroups; ++i)
        for (JPH::CollisionGroup::SubGroupID j = i + 1; j < JoltAccess::kVehicleSubGroups; ++j) m->groups->DisableCollision(i, j);
}

void JoltAccess::init() { initJolt(); }
JPH::PhysicsSystem& JoltAccess::system(DebrisWorld& w) { return w.m->sys; }
JPH::ObjectLayer JoltAccess::movingLayer() { return kMoving; }
const JPH::GroupFilterTable* JoltAccess::groups(DebrisWorld& w) { return w.m->groups.GetPtr(); }
float JoltAccess::friction(const DebrisWorld& w) { return float(w.m->s.friction); }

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
    m->journal.put(Op::AddPiece, {},
                   {centre.x(), centre.y(), centre.z(), rot.w(), rot.x(), rot.y(), rot.z(), half.x(), half.y(), half.z(), massKg, velocity.x(), velocity.y(), velocity.z(), angularVelocity.x(), angularVelocity.y(), angularVelocity.z()});
    if (m->pieces >= m->s.maxPieces) return kNone;
    const JPH::RefConst<JPH::Shape> shape = m->box(half);
    JPH::BodyCreationSettings bs(shape, toR(centre), toJ(rot), JPH::EMotionType::Dynamic, kMoving);
    bs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bs.mMassPropertiesOverride.mMass = float(std::max(0.01, massKg));
    bs.mFriction = float(m->s.friction);
    bs.mRestitution = float(m->s.restitution);
    bs.mLinearDamping = 0.0f;  // Jolt's default 0.05 /s slows a fall by about 1 %; air drag on steel is far less
    bs.mMaxLinearVelocity = 150.0f;  // a fall from 1 km; Jolt's default is 500 m/s
    // Boards and flanges are a few cm thick: at 120 steps a second a falling one would go through a floor
    // (or into the ground) between steps. Jolt casts only those moving more than 3/4 of their thickness a step.
    bs.mMotionQuality = JPH::EMotionQuality::LinearCast;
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
        m->frozen.push_back(0);
        m->stillTime.push_back(0);
        m->anchor.emplace_back();
        m->awakeMark.push_back(0);
        m->born.emplace_back();
        m->over.emplace_back();
    }
    b->SetUserData(slot);
    m->born[slot] = {centre.cast<float>(), half.cast<float>(), velocity.cast<float>(), float(massKg), m->advanceNo};
    m->over[slot] = centre.cast<float>();
    m->frozen[slot] = 0;
    m->stillTime[slot] = 0;
    m->vel[slot] = velocity.cast<float>();
    m->mass[slot] = float(std::max(0.01, massKg));
    m->supported[slot] = 0;
    m->links[slot] = Impl::Links{};
    // Structure it appears inside of (it was part of the same joint) is passed through until it is clear.
    m->ignore[slot] = Impl::Ignore{};
    if (slot < m->deepStep.size()) m->deepStep[slot] = 0;
    m->pinch.erase(std::remove_if(m->pinch.begin(), m->pinch.end(), [&](const Impl::Pinch& p) { return p.slot == slot; }),
                   m->pinch.end());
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
            m->solid[id].kind == SolidKind::Ground || ig.has(id))
            continue;
        ig.solid.push_back(id);
    }
    if (!m->ignore[slot].solid.empty()) m->ignoring.push_back(slot);
    m->piece[slot] = b->GetID();
    bi.AddBody(b->GetID(), JPH::EActivation::Activate);
    m->cur[slot] = m->prev[slot] = m->anchor[slot] = m->read(b->GetID());
    // Drawn from the next redraw on, even before it has been stepped.
    m->stamp[slot] = m->advanceNo;
    m->moved.push_back(slot);
    ++m->pieces;
    return slot;
}

Eigen::Vector3d DebrisWorld::velocity(std::uint32_t slot) const {
    if (!hasPiece(slot)) return Eigen::Vector3d::Zero();
    const JPH::Vec3 v = m->sys.GetBodyInterface().GetLinearVelocity(m->piece[slot]);
    return Eigen::Vector3d(double(v.GetX()), double(v.GetY()), double(v.GetZ()));
}

int DebrisWorld::applyBlast(const Eigen::Vector3d& at, double kgTnt, const std::vector<std::uint32_t>& skip) {
    for (const std::uint32_t slot : skip) m->journal.put(Op::Blast, {slot}, {});  // (first the slots it skips)
    m->journal.put(Op::Blast, {}, {at.x(), at.y(), at.z(), kgTnt});
    if (kgTnt <= 0) return 0;
    const double reach = blastReach(kgTnt);
    const float rf = float(reach);
    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
    m->sys.GetBroadPhaseQuery().CollideAABox(JPH::AABox(toJ(at) - JPH::Vec3::sReplicate(rf), toJ(at) + JPH::Vec3::sReplicate(rf)),
                                             hits, JPH::SpecifiedBroadPhaseLayerFilter(kBpMoving),
                                             JPH::SpecifiedObjectLayerFilter(kMoving));
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    int moved = 0;
    for (const JPH::BodyID id : hits.mHits) {
        const std::uint64_t ud = bi.GetUserData(id);
        if (ud & (kSolidBit | kVehicleBit)) continue;
        const std::uint32_t sl = std::uint32_t(ud);
        if (sl >= m->piece.size() || m->piece[sl] != id || std::binary_search(skip.begin(), skip.end(), sl)) continue;
        JPH::RVec3 jp;
        JPH::Quat jq;
        bi.GetPositionAndRotation(id, jp, jq);
        const Eigen::Vector3d c(double(jp.GetX()), double(jp.GetY()), double(jp.GetZ()));
        const Eigen::Quaterniond q(double(jq.GetW()), double(jq.GetX()), double(jq.GetY()), double(jq.GetZ()));
        const JPH::RefConst<JPH::Shape> shape = bi.GetShape(id);
        if (shape->GetSubType() != JPH::EShapeSubType::Box) continue;
        const JPH::Vec3 he = static_cast<const JPH::BoxShape*>(shape.GetPtr())->GetHalfExtent();
        const Eigen::Vector3d half(double(he.GetX()), double(he.GetY()), double(he.GetZ()));
        // Its point nearest the charge: the blast's distance, and where it pushes.
        const Eigen::Vector3d local = q.conjugate() * (at - c);
        const Eigen::Vector3d nearest = c + q * local.cwiseMax(-half).cwiseMin(half);
        const double r = (nearest - at).norm();
        if (r > reach) continue;
        const Eigen::Vector3d off = c - at;
        if (off.norm() < 1e-6) continue;
        const Eigen::Vector3d dir = off.normalized();
        const Eigen::Vector3d J = blastFaceImpulse(r, kgTnt) * boxFacingArea(half, q, dir) * dir;
        const double dv = J.norm() / std::max(0.01f, m->mass[sl]);
        if (dv < 0.05) continue;
        if (m->frozen[sl]) {
            if (dv < m->s.thawSpeed) continue;
            m->thawCause = 1;
            m->thaw(sl);
            m->thawCause = 0;
        }
        bi.AddImpulse(id, toJ(J), toR(nearest));
        m->vel[sl] += J.cast<float>() / std::max(0.01f, m->mass[sl]);
        m->stillTime[sl] = 0;
        ++moved;
    }
    return moved;
}

void DebrisWorld::removePiece(std::uint32_t slot) {
    m->journal.put(Op::RemovePiece, {slot}, {});
    if (!hasPiece(slot)) return;
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    m->wakeAround(m->piece[slot]);  // (thaws it too, with what it holds up)
    if (m->frozen[slot]) m->frozen[slot] = 0, --m->frozenCount, m->frozenChange(slot);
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
    m->journal.put(Op::AddSolid, {std::uint32_t(kind)},
                   {centre.x(), centre.y(), centre.z(), rot.w(), rot.x(), rot.y(), rot.z(), half.x(), half.y(), half.z()});
    return m->addSolidShape(m->box(half), centre, rot, kind);
}

std::uint32_t DebrisWorld::addCapsuleSolid(const Eigen::Vector3d& centre, double halfHeight, double radius) {
    m->journal.put(Op::AddCapsule, {}, {centre.x(), centre.y(), centre.z(), halfHeight, radius});
    // Jolt's capsules run along Y; this one stands up along Z.
    const Eigen::Quaterniond upright(Eigen::AngleAxisd(0.5 * 3.14159265358979, Eigen::Vector3d::UnitX()));
    JPH::Shape::ShapeResult made =
        JPH::RotatedTranslatedShapeSettings(JPH::Vec3::sZero(), toJ(upright),
                                            new JPH::CapsuleShapeSettings(float(halfHeight), float(radius)))
            .Create();
    if (made.HasError()) return kNone;
    return m->addSolidShape(made.Get(), centre, Eigen::Quaterniond::Identity(), SolidKind::Body);
}

std::uint32_t DebrisWorld::addSphereSolid(const Eigen::Vector3d& centre, double radius) {
    m->journal.put(Op::AddSphere, {}, {centre.x(), centre.y(), centre.z(), radius});
    JPH::Shape::ShapeResult made = JPH::SphereShapeSettings(float(radius)).Create();
    if (made.HasError()) return kNone;
    return m->addSolidShape(made.Get(), centre, Eigen::Quaterniond::Identity(), SolidKind::Body);
}

std::uint32_t DebrisWorld::addMeshSolid(const std::vector<Eigen::Vector3f>& vertices, const std::vector<std::uint32_t>& indices,
                                        SolidKind kind) {
    if (vertices.size() < 3 || indices.size() < 3 || indices.size() % 3 != 0) return kNone;
    for (const Eigen::Vector3f& v : vertices)
        if (!v.allFinite()) return kNone;
    for (const std::uint32_t i : indices)
        if (i >= vertices.size()) return kNone;
    m->journal.put(Op::AddMesh, {std::uint32_t(kind), std::uint32_t(vertices.size()), std::uint32_t(indices.size())}, {});
    m->journal.raw(vertices.data(), vertices.size() * sizeof(Eigen::Vector3f));
    m->journal.raw(indices.data(), indices.size() * sizeof(std::uint32_t));
    // Built about its middle, so a tile a kilometre from the world's origin keeps its precision.
    Eigen::Vector3f lo = vertices[0], hi = vertices[0];
    for (const Eigen::Vector3f& v : vertices) lo = lo.cwiseMin(v), hi = hi.cwiseMax(v);
    const Eigen::Vector3f mid = 0.5f * (lo + hi);
    JPH::VertexList vs;
    vs.reserve(JPH::uint(vertices.size()));
    for (const Eigen::Vector3f& v : vertices) vs.push_back(JPH::Float3(v.x() - mid.x(), v.y() - mid.y(), v.z() - mid.z()));
    JPH::IndexedTriangleList ts;
    ts.reserve(JPH::uint(indices.size() / 3));
    for (std::size_t i = 0; i < indices.size(); i += 3) ts.push_back(JPH::IndexedTriangle(indices[i], indices[i + 1], indices[i + 2], 0));
    // (The settings weld nothing but drop triangles without area; one left with none is an error.)
    JPH::MeshShapeSettings ms(std::move(vs), std::move(ts));
    JPH::Shape::ShapeResult made = ms.Create();
    if (made.HasError()) return kNone;
    return m->addSolidShape(made.Get(), mid.cast<double>(), Eigen::Quaterniond::Identity(), kind, true);
}

void DebrisWorld::moveSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot) {
    m->journal.put(Op::MoveSolid, {id}, {centre.x(), centre.y(), centre.z(), rot.w(), rot.x(), rot.y(), rot.z()});
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid() || m->solid[id].fixed) return;
    Impl::Solid& sd = m->solid[id];
    if (!sd.pending) m->pendingSolids.push_back(id);
    sd.pending = true;
    sd.target = toR(centre);
    sd.targetRot = toJ(rot);
}

void DebrisWorld::teleportSolid(std::uint32_t id, const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot) {
    m->journal.put(Op::TeleportSolid, {id},
                   {centre.x(), centre.y(), centre.z(), rot.w(), rot.x(), rot.y(), rot.z()});
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid() || m->solid[id].fixed) return;
    Impl::Solid& sd = m->solid[id];
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    m->wakeAround(sd.body);  // what rested on it falls
    bi.SetPositionAndRotation(sd.body, toR(centre), toJ(rot), JPH::EActivation::DontActivate);
    bi.SetLinearAndAngularVelocity(sd.body, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    m->wakeAround(sd.body);  // what it lands in is pushed out
    sd.target = toR(centre);  // a move still pending goes nowhere
    sd.targetRot = toJ(rot);
    sd.anchor = m->bounds(sd.body);  // what was around it, there and here, has thawed
}

bool DebrisWorld::castRay(const Eigen::Vector3d& from, const Eigen::Vector3d& to, RayHit& hit) const {
    const Eigen::Vector3d d = to - from;
    if (!(d.squaredNorm() > 0) || !from.allFinite() || !d.allFinite()) return false;
    struct OnlyStructure : JPH::BodyFilter {
        const Impl* m = nullptr;
        bool ShouldCollideLocked(const JPH::Body& b) const override {
            const JPH::uint64 u = b.GetUserData();
            if ((u & kSolidBit) == 0) return false;
            const std::uint64_t sid = u & ~kSolidBit;
            return sid < m->solid.size() && m->solid[sid].kind == SolidKind::Structure;
        }
    } filter;
    filter.m = m.get();
    const JPH::RRayCast ray{toR(from), toJ(d)};
    JPH::RayCastResult r;
    if (!m->sys.GetNarrowPhaseQuery().CastRay(ray, r, JPH::SpecifiedBroadPhaseLayerFilter(kBpSolid),
                                              JPH::SpecifiedObjectLayerFilter(kSolid), filter))
        return false;
    JPH::BodyLockRead lock(m->sys.GetBodyLockInterface(), r.mBodyID);
    if (!lock.Succeeded()) return false;
    const JPH::Body& b = lock.GetBody();
    const JPH::RVec3 p = ray.GetPointOnRay(r.mFraction);
    const JPH::Vec3 n = b.GetWorldSpaceSurfaceNormal(r.mSubShapeID2, p);
    hit.solid = std::uint32_t(b.GetUserData() & ~kSolidBit);
    hit.distance = double(r.mFraction) * d.norm();
    hit.point = Eigen::Vector3d(double(p.GetX()), double(p.GetY()), double(p.GetZ()));
    hit.normal = Eigen::Vector3d(n.GetX(), n.GetY(), n.GetZ());
    return true;
}

void DebrisWorld::removeSolid(std::uint32_t id) {
    m->journal.put(Op::RemoveSolid, {id}, {});
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return;
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    m->wakeAround(m->solid[id].body);
    bi.RemoveBody(m->solid[id].body);
    bi.DestroyBody(m->solid[id].body);
    if (m->solid[id].fixed) --m->meshes;
    m->solid[id] = Impl::Solid{};
    m->freeSolids.push_back(id);
    --m->solids;
}

std::uint32_t DebrisWorld::solidCount() const { return m->solids; }

void DebrisWorld::optimize() {
    m->journal.put(Op::Optimize, {}, {});
    m->sys.OptimizeBroadPhase(); }

void DebrisWorld::setThreads(int n) {
    m->journal.put(Op::Threads, {std::uint32_t(std::max(1, n))}, {});
    n = std::max(1, n);
    if (n == m->s.threads) return;
    m->s.threads = n;
    m->jobs->SetNumThreads(n - 1);
}

int DebrisWorld::threads() const { return m->s.threads; }

int DebrisWorld::advance(double dt) {
    m->journal.put(Op::Advance, {}, {dt});
    const auto t0 = std::chrono::steady_clock::now();
    m->accum = std::min(m->accum + std::max(0.0, dt), m->h * m->s.maxStepsPerAdvance);
    const int steps = int(m->accum / m->h + 1e-9);
    m->bearNow.swap(m->bearNext);  // (bearOn: for this advance only)
    m->bearNext.clear();
    if (steps == 0) {
        m->lastMs = 0;
        return 0;
    }
    m->accum -= steps * m->h;
    ++m->advanceNo;
    m->moved.clear();
    using Clock = std::chrono::steady_clock;
    auto ms = [](Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    AdvanceTimes& times = m->times;
    times = AdvanceTimes{};
    times.solidsMoved = m->pendingSolids.size();

    // Solids moved since the last advance get there by its end, at constant speed, pushing what they hit.
    JPH::BodyInterface& bi = m->sys.GetBodyInterface();
    const float span = float(steps * m->h);
    for (const std::uint32_t id : m->pendingSolids) {
        Impl::Solid& sd = m->solid[id];
        if (sd.body.IsInvalid()) continue;
        sd.movedBy = float((bi.GetPosition(sd.body) - sd.target).Length());
        sd.movedAt = m->advanceNo;
        // A frozen piece and a solid are both kinematic and don't collide: once the solid has gone 5 mm from where
        // it was when frozen pieces near it last thawed, those in its way, or resting on it, thaw (and are pushed):
        // those within 2 cm of where it goes, plus how far it went (what lay on it where it was). (Its bounding
        // box, as at first, thawed whole heaps around a beam lying slantwise in them for every 5 mm it settled:
        // 700 thaws in 30 s around a frame all but asleep.) Where it was is kept while nothing is frozen too: left
        // where it was made, a beam that had fallen 100 m since thawed everything within 100 m of it when the first
        // piece froze, and so again each time the frozen pieces had all thawed.
        {
            const JPH::RMat44 at = JPH::RMat44::sRotationTranslation(sd.targetRot, sd.target);
            const JPH::Shape* shape = bi.GetShape(sd.body).GetPtr();
            const JPH::AABox to = shape->GetWorldSpaceBounds(at, JPH::Vec3::sOne());
            const JPH::Vec3 d = JPH::Vec3::sMax((to.mMin - sd.anchor.mMin).Abs(), (to.mMax - sd.anchor.mMax).Abs());
            if (m->frozenCount == 0) {
                sd.anchor = to;
            } else if (d.ReduceMax() > 0.005f) {
                m->thawCause = 2;
                m->moveSolid = id;
                ++m->moveQueries;
                m->moveMarginSum += 0.02 + d.ReduceMax();
                m->moveMarginMax = std::max(m->moveMarginMax, 0.02 + double(d.ReduceMax()));
                m->thawNearShape(shape, at, 0.02f + d.ReduceMax(), sd.pushLimit);
                m->thawCause = 0;
                sd.anchor = to;
            }
        }
        bi.MoveKinematic(sd.body, sd.target, sd.targetRot, span);
        const float edge = bi.GetLinearVelocity(sd.body).Length() + bi.GetAngularVelocity(sd.body).Length() * bi.GetShape(sd.body)->GetLocalBounds().GetExtent().Length();
        if (sd.kind == SolidKind::Structure && edge > m->fastestSolid) {
            m->fastestSolid = edge, m->fastestSolidId = id, m->fastestSolidAt = m->advanceNo;
            m->fastestSolidTurn = bi.GetAngularVelocity(sd.body).Length();
        }
    }
    Clock::time_point tl = Clock::now();
    times.send = ms(t0, tl);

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
        for (WorldActor* a : m->actors) a->beforeStep(m->h);
        {
            JPH::BodyInterface& fl = m->sys.GetBodyInterfaceNoLock();
            for (const Impl::Bearing& b : m->bearNow)
                if (b.slot < m->piece.size() && !m->piece[b.slot].IsInvalid())
                    fl.AddForce(m->piece[b.slot], b.force, b.point, JPH::EActivation::DontActivate);
        }
        const Clock::time_point tu = Clock::now();
        times.read += ms(tl, tu);
        m->sys.Update(float(m->h), 1, m->temp.get(), m->jobs.get());
        tl = Clock::now();
        times.update += ms(tu, tl);
        for (WorldActor* a : m->actors) a->afterStep(m->h);
        m->thawHits();
        m->active.clear();
        m->sys.GetActiveBodies(JPH::EBodyType::RigidBody, m->active);
        m->passSwept();
        if (static const bool kicks = std::getenv("DC_DEBRIS_KICKS") != nullptr; kicks) m->reportKicks();
        for (const JPH::BodyID id : m->active) {
            const JPH::uint64 slot = nl.GetUserData(id);
            if (nl.GetMotionType(id) != JPH::EMotionType::Dynamic || slot >= m->cur.size()) continue;
            m->cur[slot] = m->read(id);
            if (!m->cur[slot].p.allFinite() || !m->cur[slot].q.coeffs().allFinite()) {
                // Back where it was before this step, still, and out of the world at the end of the advance (bi:
                // the locking body interface).
                const Eigen::Vector3f was = m->prev[slot].p;
                const JPH::RVec3 at(was.x(), was.y(), was.z());
                if (std::find(m->broken.begin(), m->broken.end(), std::uint32_t(slot)) == m->broken.end()) {
                    if (m->nonFinite < 8) {
                        const Impl::Born& o = m->born[slot];
                        std::fprintf(stderr,
                                     "DebrisWorld: piece %u went non-finite in step %d of advance %u: it was at (%.2f %.2f %.2f) "
                                     "moving %.2f m/s; made %u advances ago at (%.2f %.2f %.2f), half (%.4f %.4f %.4f) m, %.1f kg, "
                                     "moving (%.2f %.2f %.2f) m/s; removed\n",
                                     unsigned(slot), i, m->advanceNo, double(was.x()), double(was.y()), double(was.z()),
                                     double(m->vel[slot].norm()), m->advanceNo - o.advance, double(o.centre.x()),
                                     double(o.centre.y()), double(o.centre.z()), double(o.half.x()), double(o.half.y()),
                                     double(o.half.z()), double(o.kg), double(o.velocity.x()), double(o.velocity.y()),
                                     double(o.velocity.z()));
                    }
                    ++m->nonFinite;
                    m->broken.push_back(std::uint32_t(slot));
                }
                if (was.allFinite() && m->prev[slot].q.coeffs().allFinite())
                    bi.SetPositionAndRotation(id, at, JPH::Quat(m->prev[slot].q.x(), m->prev[slot].q.y(), m->prev[slot].q.z(),
                                                                m->prev[slot].q.w()), JPH::EActivation::DontActivate);
                bi.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                m->cur[slot] = m->prev[slot];
                continue;
            }
            if (m->meshes) m->holdInFront(std::uint32_t(slot), id, bi);
            ++m->awake;
            if (i == steps - 1) m->awakeSlots.push_back(std::uint32_t(slot));
            if (m->stamp[slot] != m->advanceNo) {
                m->stamp[slot] = m->advanceNo;
                m->moved.push_back(std::uint32_t(slot));
            }
        }
    }

    for (const std::uint32_t s : m->broken) {
        removePiece(s);
        m->awakeSlots.erase(std::remove(m->awakeSlots.begin(), m->awakeSlots.end(), s), m->awakeSlots.end());
    }
    m->broken.clear();

    // Fallen off the edge of the ground: gone.
    if (std::isfinite(m->groundBottom)) {
        const float below = float(m->groundBottom - m->s.fallOut);
        for (std::size_t k = 0; k < m->awakeSlots.size();) {
            const std::uint32_t s = m->awakeSlots[k];
            if (m->cur[s].p.z() < below) {
                removePiece(s);
                ++m->fellOut;
                m->awakeSlots[k] = m->awakeSlots.back();
                m->awakeSlots.pop_back();
            } else {
                ++k;
            }
        }
    }

    // Diagnostics: how long each awake piece has kept moving.
    if (m->fastTime.size() < m->piece.size()) m->fastTime.resize(m->piece.size(), 0.f);
    {
        const float fade = float(std::exp(-span / 5.0));
        for (float& f : m->fastTime) f *= fade;
        for (const std::uint32_t s : m->awakeSlots) {
            const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
            const JPH::Vec3 lv = nl.GetLinearVelocity(m->piece[s]);
            const float sp = lv.Length() + nl.GetAngularVelocity(m->piece[s]).Length() * h.Length();
            if (sp > float(m->s.sleepSpeed)) m->fastTime[s] += span;
            if (lv.Length() > m->fastestEver) {
                m->fastestEver = lv.Length(), m->fastestPiece = s, m->fastestAdvance = m->advanceNo;
                m->fastestAt = m->cur[s].p, m->fastestVelocity = Eigen::Vector3f(lv.GetX(), lv.GetY(), lv.GetZ());
            }
        }
    }
    Clock::time_point tc = Clock::now();
    times.read += ms(tl, tc);
    m->computeLoads(steps);
    const Clock::time_point tShare = Clock::now();
    m->dropClearIgnores();
    times.loadsShare = ms(tc, tShare);
    times.loadsIgnores = ms(tShare, Clock::now());
    // Pieces still for long enough, resting on something and not passing through structure, freeze. (computeLoads
    // has swapped this advance's awake pieces into prevAwake.)
    if (m->s.freezeTime > 0) {
        // A piece that has moved 5 mm thaws the frozen pieces it touches. (Where it was is kept while nothing is
        // frozen too, or the first to freeze would be thawed by every neighbour that had moved since it fell.)
        {
            m->thawCause = 4;
            for (const std::uint32_t s : m->prevAwake) {
                if (m->piece[s].IsInvalid() || m->frozen[s]) continue;
                const Pose& a = m->anchor[s];
                const float r = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent().Length();
                const float moved = (m->cur[s].p - a.p).norm() + m->cur[s].q.angularDistance(a.q) * r;
                if (moved < 0.005f) continue;
                m->anchor[s] = m->cur[s];
                const JPH::AABox box = m->bounds(m->piece[s]);
                const float z = m->cur[s].p.z(), halfHeight = 0.5f * (box.mMax.GetZ() - box.mMin.GetZ());
                for (const std::uint32_t o : m->links[s].pieces) {
                    if (o >= m->frozen.size() || !m->frozen[o]) continue;
                    const float zo = m->cur[o].p.z();
                    if (zo > z || (zo > z - halfHeight && m->mass[o] < m->mass[s])) m->thaw(o);
                }
            }
            m->thawCause = 0;
        }
        m->notStill = m->notSupported = m->notClear = m->notYet = 0;
        for (const std::uint32_t s : m->prevAwake) {
            if (m->piece[s].IsInvalid() || m->frozen[s]) continue;
            const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
            const float sp = nl.GetLinearVelocity(m->piece[s]).Length() + nl.GetAngularVelocity(m->piece[s]).Length() * h.Length();
            // Not held deep in structure in the last step (a pinch is only counted again at the next deep contact).
            // One still while passing through structure freezes as well: it lies there.
            const bool slow = sp < float(m->s.freezeSpeed), clear = s >= m->deepStep.size() || m->deepStep[s] != m->stepNo;
            const bool still = slow && m->supported[s] && clear;
            m->notStill += !slow;
            m->notSupported += slow && !m->supported[s];
            m->notClear += slow && m->supported[s] && !clear;
            m->notYet += still && m->stillTime[s] + span < float(m->s.freezeTime);
            m->stillTime[s] = still ? m->stillTime[s] + span : 0.0f;
            if (m->stillTime[s] >= float(m->s.freezeTime)) m->freeze(s);
        }
    }
    tl = Clock::now();
    times.loads = ms(tc, tl);

    // Moved solids stop where they were sent.
    for (const std::uint32_t id : m->pendingSolids) {
        Impl::Solid& sd = m->solid[id];
        sd.pending = false;
        if (sd.body.IsInvalid()) continue;
        bi.SetPositionAndRotation(sd.body, sd.target, sd.targetRot, JPH::EActivation::DontActivate);
        bi.SetLinearAndAngularVelocity(sd.body, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    }
    m->pendingSolids.clear();
    const Clock::time_point te = Clock::now();
    times.settle = ms(tl, te);
    m->lastMs = ms(t0, te);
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

double DebrisWorld::stepFraction() const { return std::clamp(m->accum / m->h, 0.0, 1.0); }
double DebrisWorld::stepSeconds() const { return m->h; }
void DebrisWorld::addActor(WorldActor* a) {
    if (a && std::find(m->actors.begin(), m->actors.end(), a) == m->actors.end()) m->actors.push_back(a);
}
void DebrisWorld::removeActor(WorldActor* a) { m->actors.erase(std::remove(m->actors.begin(), m->actors.end(), a), m->actors.end()); }

std::uint32_t DebrisWorld::activePieces() const { return m->awake; }
std::uint32_t DebrisWorld::activeBodies() const { return m->sys.GetNumActiveBodies(JPH::EBodyType::RigidBody); }
std::uint32_t DebrisWorld::frozenPieces() const { return m->frozenCount; }
std::uint64_t DebrisWorld::pinches() const { return m->pinchedCount; }
int DebrisWorld::passingThrough(std::uint32_t slot) const { return slot < m->ignore.size() ? int(m->ignore[slot].solid.size()) : 0; }

namespace {
FrozenBox frozenBoxOf(const JPH::BodyInterface& bi, JPH::BodyID id, std::uint32_t slot, const Pose& at) {
    const JPH::Vec3 h = bi.GetShape(id)->GetLocalBounds().GetExtent();
    return {slot, at.p, at.q, Eigen::Vector3f(h.GetX(), h.GetY(), h.GetZ())};
}
}  // namespace

void DebrisWorld::frozenBoxes(std::vector<FrozenBox>& out) const {
    out.clear();
    const JPH::BodyInterface& bi = m->sys.GetBodyInterfaceNoLock();
    for (std::uint32_t s = 0; s < m->frozen.size(); ++s)
        if (m->frozen[s] && !m->piece[s].IsInvalid() && m->ignore[s].solid.empty()) out.push_back(frozenBoxOf(bi, m->piece[s], s, m->cur[s]));
}

void DebrisWorld::takeFrozenChanges(std::vector<FrozenBox>& frozenNow, std::vector<std::uint32_t>& gone) {
    frozenNow.clear();
    gone.clear();
    const JPH::BodyInterface& bi = m->sys.GetBodyInterfaceNoLock();
    for (const std::uint32_t s : m->frozenChanged) {
        m->frozenChangedMark[s] = 0;
        if (s < m->frozen.size() && m->frozen[s] && !m->piece[s].IsInvalid() && m->ignore[s].solid.empty())
            frozenNow.push_back(frozenBoxOf(bi, m->piece[s], s, m->cur[s]));
        else
            gone.push_back(s);
    }
    m->frozenChanged.clear();
}
const std::vector<SolidLoad>& DebrisWorld::solidLoads() const { return m->loads; }
void DebrisWorld::setPushLimit(std::uint32_t id, double kg) {
    m->journal.put(Op::PushLimit, {id}, {kg});
    if (id < m->solid.size() && !m->solid[id].body.IsInvalid()) m->solid[id].pushLimit = float(std::max(0.0, kg));
}

void DebrisWorld::piecesNear(const Eigen::Vector3d& centre, double radius, double minMass,
                             std::vector<NearPiece>& out) const {
    out.clear();
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    for (std::uint32_t sl = 0; sl < std::uint32_t(m->piece.size()); ++sl) {
        if (m->piece[sl].IsInvalid() || double(m->mass[sl]) < minMass) continue;
        const Pose at = pose(sl);  // as drawn
        const Eigen::Vector3d c = at.p.cast<double>(), half = m->born[sl].half.cast<double>();
        if ((c - centre).norm() > radius + half.norm()) continue;
        NearPiece p;
        p.slot = sl;
        p.centre = c;
        p.rot = at.q.cast<double>();
        p.half = half;
        p.mass = double(m->mass[sl]);
        if (!m->frozen[sl] && nl.IsActive(m->piece[sl])) {
            const JPH::Vec3 v = nl.GetLinearVelocity(m->piece[sl]), w = nl.GetAngularVelocity(m->piece[sl]);
            p.velocity = Eigen::Vector3d(v.GetX(), v.GetY(), v.GetZ());
            p.angularVelocity = Eigen::Vector3d(w.GetX(), w.GetY(), w.GetZ());
        }
        out.push_back(p);
    }
}

void DebrisWorld::bearOn(std::uint32_t slot, const Eigen::Vector3d& force, const Eigen::Vector3d& point, bool wake) {
    m->journal.put(Op::BearOn, {slot, std::uint32_t(wake)},
                   {force.x(), force.y(), force.z(), point.x(), point.y(), point.z()});
    if (slot >= m->piece.size() || m->piece[slot].IsInvalid() || !force.allFinite() || !point.allFinite()) return;
    if (wake) {
        if (m->frozen[slot]) m->thaw(slot);
        else m->sys.GetBodyInterface().ActivateBody(m->piece[slot]);
    }
    m->bearNext.push_back({slot, toJ(force), toR(point)});
}

void DebrisWorld::addBlow(std::uint32_t solid, const Eigen::Vector3d& impulse, const Eigen::Vector3d& point) {
    m->journal.put(Op::Blow, {solid}, {impulse.x(), impulse.y(), impulse.z(), point.x(), point.y(), point.z()});
    if (solid >= m->solid.size() || m->solid[solid].kind != SolidKind::Structure) return;
    std::lock_guard<std::mutex> l(m->overflowMtx);
    m->vehicleBlows.push_back({solid, impulse, point});
}
void DebrisWorld::thawNear(const Eigen::Vector3d& centre, const Eigen::Quaterniond& rot, const Eigen::Vector3d& half) {
    m->journal.put(Op::ThawNear, {},
                   {centre.x(), centre.y(), centre.z(), rot.w(), rot.x(), rot.y(), rot.z(), half.x(), half.y(), half.z()});
    const Eigen::Vector3d reach = rot.toRotationMatrix().cwiseAbs() * half.cwiseAbs();  // its bounds' half extents
    const Eigen::Vector3d lo = centre - reach, hi = centre + reach;
    m->thawInBox(JPH::AABox(JPH::Vec3(float(lo.x()), float(lo.y()), float(lo.z())),
                            JPH::Vec3(float(hi.x()), float(hi.y()), float(hi.z()))));
}
double DebrisWorld::lastAdvanceSeconds() const { return m->lastSeconds; }
double DebrisWorld::lastAdvanceMs() const { return m->lastMs; }
const DebrisWorld::AdvanceTimes& DebrisWorld::lastAdvanceTimes() const { return m->times; }

std::string DebrisWorld::describeFar(double x, double y, double radius, int n) const {
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    std::vector<std::pair<double, std::uint32_t>> far;
    double kg = 0;
    for (std::uint32_t s = 0; s < m->piece.size(); ++s) {
        if (m->piece[s].IsInvalid()) continue;
        const JPH::RVec3 c = nl.GetCenterOfMassPosition(m->piece[s]);
        const double d = std::hypot(double(c.GetX()) - x, double(c.GetY()) - y);
        if (d <= radius) continue;
        far.push_back({d, s});
        kg += m->mass[s];
    }
    std::sort(far.begin(), far.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    char line[300];
    std::snprintf(line, sizeof line, "%zu pieces beyond %.1f m, %.0f kg\n", far.size(), radius, kg);
    std::string out = line;
    for (std::size_t k = 0; k < far.size() && int(k) < n; ++k) {
        const std::uint32_t s = far[k].second;
        const JPH::RVec3 c = nl.GetCenterOfMassPosition(m->piece[s]);
        const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
        std::snprintf(line, sizeof line, "piece %u at %.1f m: (%.2f %.2f %.2f) half (%.2f %.2f %.2f) %.0f kg\n", s,
                      far[k].first, double(c.GetX()), double(c.GetY()), double(c.GetZ()), double(h.GetX()),
                      double(h.GetY()), double(h.GetZ()), double(m->mass[s]));
        out += line;
    }
    return out;
}

bool DebrisWorld::replayJournal(const std::string& path, const std::function<void(DebrisWorld&)>& each,
                                const std::function<void(DebrisSettings&)>& change) {
    std::unique_ptr<FILE, int (*)(FILE*)> f(std::fopen(path.c_str(), "rb"), &std::fclose);
    if (!f) return false;
    std::unique_ptr<DebrisWorld> w;
    std::vector<std::uint32_t> n, skip;
    std::vector<double> d;
    using V = Eigen::Vector3d;
    std::uint8_t head[3];
    while (std::fread(head, 1, 3, f.get()) == 3) {
        n.assign(head[1], 0);
        d.assign(head[2], 0.0);
        if (std::fread(n.data(), sizeof(std::uint32_t), n.size(), f.get()) != n.size() ||
            std::fread(d.data(), sizeof(double), d.size(), f.get()) != d.size())
            break;  // (cut off: the game was stopped)
        const Op op = Op(head[0]);
        auto v = [&](std::size_t i) { return V(d.at(i), d.at(i + 1), d.at(i + 2)); };
        auto q = [&](std::size_t i) { return Eigen::Quaterniond(d.at(i), d.at(i + 1), d.at(i + 2), d.at(i + 3)); };
        if (op == Op::Settings) {
            DebrisSettings st;
            st.maxStepsPerAdvance = int(n.at(0)), st.threads = int(n.at(1)), st.maxPieces = n.at(2), st.maxSolids = n.at(3);
            st.velocitySteps = int(n.at(4)), st.positionSteps = int(n.at(5));
            st.stepHz = d.at(0), st.friction = d.at(1), st.restitution = d.at(2), st.sleepSpeed = d.at(3);
            st.sleepTime = d.at(4), st.freezeTime = d.at(5), st.freezeSpeed = d.at(6), st.thawSpeed = d.at(7);
            st.fallOut = d.at(8);
            if (d.size() > 9) st.warmStartCap = d[9];
            if (change) change(st);
            w = std::make_unique<DebrisWorld>(st);
            continue;
        }
        if (!w) return false;
        switch (op) {
            case Op::Settings: break;
            case Op::AddPiece: w->addPiece(v(0), q(3), v(7), d.at(10), v(11), v(14)); break;
            case Op::RemovePiece: w->removePiece(n.at(0)); break;
            case Op::Blast:
                if (!n.empty()) {
                    skip.push_back(n[0]);
                } else {
                    w->applyBlast(v(0), d.at(3), skip);
                    skip.clear();
                }
                break;
            case Op::AddSolid: w->addSolid(v(0), q(3), v(7), SolidKind(n.at(0))); break;
            case Op::AddCapsule: w->addCapsuleSolid(v(0), d.at(3), d.at(4)); break;
            case Op::AddSphere: w->addSphereSolid(v(0), d.at(3)); break;
            case Op::MoveSolid: w->moveSolid(n.at(0), v(0), q(3)); break;
            case Op::TeleportSolid: w->teleportSolid(n.at(0), v(0), q(3)); break;
            case Op::RemoveSolid: w->removeSolid(n.at(0)); break;
            case Op::PushLimit: w->setPushLimit(n.at(0), d.at(0)); break;
            case Op::BearOn: w->bearOn(n.at(0), v(0), v(3), n.at(1) != 0); break;
            case Op::Optimize: w->optimize(); break;
            case Op::Threads: break;  // (the replay's own: one thread repeats exactly)
            case Op::Advance:
                w->advance(d.at(0));
                if (each) each(*w);
                break;
            case Op::Blow: w->addBlow(n.at(0), v(0), v(3)); break;
            case Op::ThawNear: w->thawNear(v(0), q(3), v(7)); break;
            case Op::AddMesh: {
                std::vector<Eigen::Vector3f> vs(n.at(1));
                std::vector<std::uint32_t> is(n.at(2));
                if (std::fread(vs.data(), sizeof(Eigen::Vector3f), vs.size(), f.get()) != vs.size() ||
                    std::fread(is.data(), sizeof(std::uint32_t), is.size(), f.get()) != is.size())
                    return true;  // (cut off)
                w->addMeshSolid(vs, is, SolidKind(n.at(0)));
                break;
            }
        }
    }
    return w != nullptr;
}

std::size_t DebrisWorld::massNear(double x, double y, double radius, double& kg, Eigen::Vector3d& centre) const {
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    std::size_t count = 0;
    kg = 0;
    centre.setZero();
    for (std::uint32_t s = 0; s < m->piece.size(); ++s) {
        if (m->piece[s].IsInvalid()) continue;
        const JPH::RVec3 c = nl.GetCenterOfMassPosition(m->piece[s]);
        if (!(std::hypot(double(c.GetX()) - x, double(c.GetY()) - y) <= radius)) continue;  // (and NaN)
        ++count;
        kg += m->mass[s];
        centre += m->mass[s] * Eigen::Vector3d(double(c.GetX()), double(c.GetY()), double(c.GetZ()));
    }
    if (kg > 0) centre /= kg;
    return count;
}

std::string DebrisWorld::describeSolid(std::uint32_t id) const {
    if (id >= m->solid.size() || m->solid[id].body.IsInvalid()) return "no such solid\n";
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    const JPH::AABox sb = m->bounds(m->solid[id].body);
    char line[300];
    std::snprintf(line, sizeof line, "solid %u box (%.2f %.2f %.2f)-(%.2f %.2f %.2f)\n", id, double(sb.mMin.GetX()),
                  double(sb.mMin.GetY()), double(sb.mMin.GetZ()), double(sb.mMax.GetX()), double(sb.mMax.GetY()),
                  double(sb.mMax.GetZ()));
    std::string out = line;
    for (std::uint32_t s = 0; s < m->piece.size() && s < m->links.size(); ++s) {
        if (m->piece[s].IsInvalid()) continue;
        for (const Impl::Support& sp : m->links[s].solids) {
            if (sp.solid != id) continue;
            const JPH::RVec3 c = nl.GetCenterOfMassPosition(m->piece[s]);
            const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
            std::snprintf(line, sizeof line,
                          "  piece %u at (%.2f %.2f %.2f) half (%.2f %.2f %.2f) %.0f kg%s: %d contacts holding it %.2f, %.0f mm deep%s\n", s,
                          double(c.GetX()), double(c.GetY()), double(c.GetZ()), double(h.GetX()), double(h.GetY()),
                          double(h.GetZ()), double(m->mass[s]), nl.IsActive(m->piece[s]) ? "" : " asleep", sp.contacts,
                          double(sp.weight), double(sp.depth) * 1e3,
                          m->ignore[s].has(id)
                              ? ", passing" : "");
            out += line;
        }
    }
    return out;
}

std::string DebrisWorld::describePiece(std::uint32_t s) const {
    if (s >= m->piece.size() || m->piece[s].IsInvalid()) return "piece " + std::to_string(s) + " is gone\n";
    std::string out;
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    char line[360];
    const JPH::RVec3 c = nl.GetCenterOfMassPosition(m->piece[s]);
    const JPH::Vec3 v = nl.GetLinearVelocity(m->piece[s]), w = nl.GetAngularVelocity(m->piece[s]);
    const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
    // The speed of the point furthest from the centre, as Jolt judges sleep.
    const float speed = v.Length() + w.Length() * h.Length();
    std::snprintf(line, sizeof line,
                  "piece %u point speed %.3f at (%.2f %.2f %.2f) half (%.2f %.2f %.2f) v (%.3f %.3f %.3f) w (%.3f %.3f "
                  "%.3f) passing %d, moving %.1f s of the last 5, pinched %u times\n",
                  s, double(speed), double(c.GetX()), double(c.GetY()), double(c.GetZ()), double(h.GetX()),
                  double(h.GetY()), double(h.GetZ()), double(v.GetX()), double(v.GetY()), double(v.GetZ()),
                  double(w.GetX()), double(w.GetY()), double(w.GetZ()), s < m->ignore.size() ? int(m->ignore[s].solid.size()) : 0,
                  s < m->fastTime.size() ? double(m->fastTime[s]) : 0.0, s < m->pinches.size() ? m->pinches[s] : 0u);
    out += line;
    // What it touched in the last step: structure (when it last moved, passed through or not) and other pieces.
    if (s >= m->links.size()) return out;
    const Impl::Links& lk = m->links[s];
    int awakeNear = 0;
    for (const std::uint32_t o : lk.pieces) awakeNear += o < m->piece.size() && !m->piece[o].IsInvalid() && nl.IsActive(m->piece[o]);
    std::string touch = "    touches " + std::to_string(lk.pieces.size()) + " pieces (" + std::to_string(awakeNear) + " awake)";
    for (const Impl::Support& sp : lk.solids) {
        if (sp.solid >= m->solid.size() || m->solid[sp.solid].body.IsInvalid()) continue;
        const Impl::Solid& sd = m->solid[sp.solid];
        bool pass = false;
        pass |= m->ignore[s].has(sp.solid);
        const JPH::AABox sb = m->bounds(sd.body);
        std::snprintf(line, sizeof line, "\n      solid %u%s %d contacts holding %.2f, %.0f mm deep%s, z %.2f-%.2f, last moved %u advances ago by %.2f mm",
                      sp.solid, sd.kind == SolidKind::Ground ? " (ground)" : "", sp.contacts, double(sp.weight), double(sp.depth) * 1e3,
                      pass ? " passing" : "", double(sb.mMin.GetZ()), double(sb.mMax.GetZ()),
                      sd.movedAt ? m->advanceNo - sd.movedAt : 0u, double(sd.movedBy) * 1e3);
        touch += line;
        const JPH::Vec3 sv = nl.GetLinearVelocity(sd.body), sw = nl.GetAngularVelocity(sd.body), sh = nl.GetShape(sd.body)->GetLocalBounds().GetExtent();
        std::snprintf(line, sizeof line, ", going (%.1f %.1f %.1f) m/s and turning (%.1f %.1f %.1f) rad/s, half (%.2f %.2f %.2f)", double(sv.GetX()),
                      double(sv.GetY()), double(sv.GetZ()), double(sw.GetX()), double(sw.GetY()), double(sw.GetZ()), double(sh.GetX()),
                      double(sh.GetY()), double(sh.GetZ()));
        touch += line;
    }
    out += touch + "\n";
    return out;
}

std::string DebrisWorld::describeAwake(int n) const {
    std::string out = "wakes " + std::to_string(m->wakes) + ", widest " + std::to_string(m->widestWake) + " m; " +
                      std::to_string(m->sweptCount) + " pieces swept by structure, " + std::to_string(m->pinchedCount) +
                      " pinched, " + std::to_string(m->ignoring.size()) + " passing now; " + std::to_string(m->frozenCount) +
                      " frozen (" + std::to_string(m->freezes) + " freezes, " + std::to_string(m->thaws) + " thaws: " +
                      std::to_string(m->thawHit) + " hit, " + std::to_string(m->thawMove) + " by structure moving, " +
                      std::to_string(m->thawAround) + " by something removed, " + std::to_string(m->thawNear) +
                      " by a piece touching them moving 5 mm); awake and not freezing: " + std::to_string(m->notStill) + " moving, " +
                      std::to_string(m->notSupported) + " unsupported, " + std::to_string(m->notClear) + " passing or pinched, " +
                      std::to_string(m->notYet) + " still for under " + std::to_string(m->s.freezeTime) + " s\n";
    {
        char fb[320];
        std::snprintf(fb, sizeof fb, "fastest piece ever %.1f m/s: piece %u, %u advances ago, at (%.1f %.1f %.1f) v (%.1f %.1f %.1f); "
                      "%llu fell off the ground's edge, %llu went non-finite\n",
                      double(m->fastestEver), m->fastestPiece, m->advanceNo - m->fastestAdvance, double(m->fastestAt.x()),
                      double(m->fastestAt.y()), double(m->fastestAt.z()), double(m->fastestVelocity.x()), double(m->fastestVelocity.y()),
                      double(m->fastestVelocity.z()), static_cast<unsigned long long>(m->fellOut),
                      static_cast<unsigned long long>(m->nonFinite));
        out += fb;
        std::snprintf(fb, sizeof fb, "fastest structure: solid %u's edge at %.1f m/s, turning %.1f rad/s, %u advances ago\n", m->fastestSolidId,
                      double(m->fastestSolid), double(m->fastestSolidTurn), m->advanceNo - m->fastestSolidAt);
        out += fb;
    }
    {
        std::vector<std::pair<std::uint32_t, std::uint32_t>> by;
        for (const auto& [sid, k] : m->moveThawsBySolid) by.push_back({k, sid});
        std::sort(by.begin(), by.end(), std::greater<>());
        char buf[200];
        std::snprintf(buf, sizeof buf, "thaws by structure moving: %llu queries, margin %.3f m on average (most %.3f); by %zu solids, the most:",
                      (unsigned long long)m->moveQueries, m->moveQueries ? m->moveMarginSum / double(m->moveQueries) : 0.0,
                      m->moveMarginMax, by.size());
        out += buf;
        for (std::size_t k = 0; k < by.size() && k < 8; ++k) {
            const std::uint32_t sid = by[k].second;
            if (sid >= m->solid.size() || m->solid[sid].body.IsInvalid()) continue;
            const JPH::AABox sb = m->bounds(m->solid[sid].body);
            std::snprintf(buf, sizeof buf, " solid %u %u times (kind %d, %.1f-%.1f %.1f-%.1f %.1f-%.1f, moved %u advances ago by %.2f mm);",
                          sid, by[k].first, int(m->solid[sid].kind), double(sb.mMin.GetX()), double(sb.mMax.GetX()), double(sb.mMin.GetY()),
                          double(sb.mMax.GetY()), double(sb.mMin.GetZ()), double(sb.mMax.GetZ()),
                          m->solid[sid].movedAt ? m->advanceNo - m->solid[sid].movedAt : 0u, double(m->solid[sid].movedBy) * 1e3);
            out += buf;
        }
        out += "\n";
    }
    const JPH::BodyInterface& nl = m->sys.GetBodyInterfaceNoLock();
    // The fastest awake pieces first (speed of the point furthest from the centre, as Jolt judges sleep).
    std::vector<std::pair<float, std::uint32_t>> awake;
    for (std::uint32_t s = 0; s < m->piece.size(); ++s) {
        if (m->piece[s].IsInvalid() || !nl.IsActive(m->piece[s])) continue;
        const JPH::Vec3 h = nl.GetShape(m->piece[s])->GetLocalBounds().GetExtent();
        awake.push_back({nl.GetLinearVelocity(m->piece[s]).Length() + nl.GetAngularVelocity(m->piece[s]).Length() * h.Length(), s});
    }
    std::sort(awake.begin(), awake.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    // How fast the awake pieces move (Jolt keeps a touching group awake while any of it moves faster than its
    // sleep speed), and how many of them are passing through structure.
    int bands[5] = {}, passing = 0;
    for (const auto& [sp, s] : awake) {
        ++bands[sp > 1.f ? 0 : sp > 0.1f ? 1 : sp > float(m->s.sleepSpeed) ? 2 : sp > 0.005f ? 3 : 4];
        passing += s < m->ignore.size() && !m->ignore[s].solid.empty();
    }
    out += "awake by point speed: " + std::to_string(bands[0]) + " over 1 m/s, " + std::to_string(bands[1]) + " 0.1-1, " +
           std::to_string(bands[2]) + " sleep speed-0.1, " + std::to_string(bands[3]) + " 5 mm/s-sleep speed, " +
           std::to_string(bands[4]) + " slower; " + std::to_string(passing) + " of them passing\n";
    for (std::size_t k = 0; k < awake.size() && int(k) < n; ++k) out += describePiece(awake[k].second);
    // The pieces that have kept moving longest: these keep their pile awake.
    std::vector<std::pair<float, std::uint32_t>> longest;
    for (const auto& [sp, s] : awake)
        if (s < m->fastTime.size() && m->fastTime[s] > 0.5f) longest.push_back({m->fastTime[s], s});
    std::sort(longest.begin(), longest.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    out += std::to_string(longest.size()) + " awake pieces moved over 0.5 s of the last 5; the longest:\n";
    for (std::size_t k = 0; k < longest.size() && int(k) < n; ++k) {
        out += describePiece(longest[k].second);
    }
    // The pieces pinched most often.
    std::vector<std::pair<std::uint32_t, std::uint32_t>> pinched;
    for (std::uint32_t s = 0; s < m->pinches.size(); ++s)
        if (m->pinches[s] > 1) pinched.push_back({m->pinches[s], s});
    std::sort(pinched.begin(), pinched.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    out += std::to_string(pinched.size()) + " pieces pinched more than once; the most:\n";
    for (std::size_t k = 0; k < pinched.size() && k < 6; ++k) {
        const std::uint32_t s = pinched[k].second;
        if (m->piece[s].IsInvalid()) continue;
        out += describePiece(s);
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

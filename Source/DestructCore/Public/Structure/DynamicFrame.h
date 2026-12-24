// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Nonlinear dynamic frame: corotational 3D beam elements stepped explicitly in time, with plastic hinges
// at member ends, large displacements, connections that let go, and contact with the ground and with floor
// panels. A frame can sag, swing, hang from its beams in tension (catenary action), break apart, and its
// falling parts land on the floors below (progressive collapse) and on the ground.
//
// Corotational means each element's deformation is measured in a frame that moves and rotates with it:
// rigid motion produces no forces however large, and the element's small-strain stiffness is the same
// Euler-Bernoulli one the static solver uses. Mass is lumped at the nodes (members' own mass plus the
// floor load they carry). Distributed loads also apply their fixed-end moments, so a single element
// bends under its floor load as it does in the static solver.
//
// Failure:
// - A hinge that has rotated past the connection's rotation capacity, a member that has stretched past its
//   tension ductility, or a member end over its shear capacity lets go of its connection: that end gets a
//   node of its own, so the member hangs from its other end, or falls with its share of the floor.
// - A member over its buckling load buckles: it keeps a residual share of that load while it folds and
//   shortens, and once crushed it lets go of both ends.
// - A member can also be removed outright (cut through, blown away).
//
// Contact: nodes are spheres the size of their members' sections. They land on the ground plane and on
// floor panels (Model::panels) of other parts of the frame, with penalty springs, damping and Coulomb
// friction, and the panels' corners carry the reaction. Members don't touch members yet.
//
// A heavy ball can strike the frame (a wrecking ball): Striker, below.
//
// Stepping is symplectic Euler at a fixed step under the stable limit set by the stiffest member. Nodes'
// rotary inertia is scaled up where needed so rotation never sets a smaller step than stretching
// (standard rotary-inertia scaling in explicit codes; it only slows rotations above that frequency).
// Each step runs in parallel (dc::parallelFor); results don't depend on the thread count.
#pragma once

#include "Core/Api.h"

#include "Structure/FrameSolver.h"
#include "Structure/StructuralModel.h"

#include "DcEigen.h"

#include <array>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace dc::structure {

struct DynamicSettings {
    double massDamping = 0.5;       // 1/s: mass-proportional damping (air, joints, cladding friction)
    // 1/s: the same for the debris resting on a node, on top of massDamping. A pile damps what it lies on: its
    // pieces rub on each other and on it. The debris world doesn't hand that back (it gives the frame the pile's
    // mass and blows only), and with massDamping alone a beam end under a tonne of rubble, 1.5 cm off the ground,
    // rang at 4 Hz at 1 % of critical: 0.03 m/s still after 90 s, so the walk-up's frame never rested. 2.5 gives
    // it about 5 % (as rubble or soil at small strains); a floor swaying at 1 Hz under a tenth of its mass in
    // rubble gets 2 % more.
    double debrisDamping = 2.5;
    double stiffnessDamping = 0.05; // damping ratio at the highest frequency (kills numerical ringing)
    double stepSafety = 0.8;        // fraction of the stable time step used
    // Selective mass scaling: a node that has become stiffer for its mass than every node of the frame as built
    // (the free end of a broken member, a short piece hanging on), and would cut the step of the whole frame,
    // gets extra mass, so the frame steps as it was built: at most massScaling times a node's own mass (0: none),
    // and only if all of it together is within massScalingBudget of the frame's mass as built; otherwise nothing
    // is scaled. The extra mass has its weight, so what is scaled falls and swings as before; what it hangs on
    // carries the extra. A 6-7 kg joist end left bare by a break halved the walk-up's step, and doubled its cost:
    // 84-124 kg in all (of 759 t) holds the step.
    // It is for a few light nodes only: when a whole frame has become stiffer for its mass than it was built (the
    // 30-storey tower, whose step as built is set by floor-laden joints, once its floors fell), scaling changes how
    // it falls. With 1 % of the tower's mass scaled (250 t, up to four times what a joint weighed) it broke into half
    // as many pieces again, with its weight or without (inertia that weighs nothing makes a joint fall late).
    double massScaling = 3.0;
    double massScalingBudget = 3e-4;
    bool plasticHinges = true;
    double rotationCapacity = 0.05; // rad of plastic rotation at which a connection fractures
    // Plastic stretch (share of the member's length) at which a member yielding in tension tears loose,
    // connections included. Steel itself stretches 15-20 % before it breaks; bolted and welded
    // connections give out much sooner.
    double tensionDuctility = 0.05;
    bool fracture = true;           // let go past rotation capacity, tension ductility, shear; buckle
    // A buckled member keeps this share of its buckling load while it folds; once it has shortened by
    // crushStrain of its length it is crushed and lets go of both ends.
    double residualBuckling = 0.3;
    double crushStrain = 0.3;
    // Contact of nodes with the ground plane z = groundZ (none while it's -infinity) and with floor panels.
    bool contact = true;
    double groundZ = -std::numeric_limits<double>::infinity();
    double friction = 0.5;
    double contactDamping = 0.5;    // damping ratio of the contact springs
    // A contact never sends what hit it back faster than this share of the speed it came in at, plus
    // contactPushOut (m/s). Penalty springs resolved in a step or two otherwise hand back more than they took
    // (an overlap found only after the step, a slab corner moving up into the node), and a pile never comes to
    // rest: a beam end on a slab bounced back at three times its landing speed. An overlap that turns up with
    // nothing coming in (a warped slab in a pile, met 5-10 mm deep) is cleared under the rest speed, so a node
    // lying there isn't kept hopping. Loads are still held by the springs: this only takes from the rebound.
    double contactRestitution = 0.4;
    double contactPushOut = 0.1;
    // Nodes sleep on their own: one slower than restSpeed for nodeRestTime is held still (its contacts as they
    // were), and a member with both ends asleep isn't worked out again (nothing about it can change). It wakes
    // the step the forces on it would accelerate it faster than wakeAcceleration (a support gone, debris landing,
    // a neighbour pushing, a blow), or a member on it changes. In a pile some node is always creeping, so the
    // frame as a whole doesn't come to rest; this way only what moves costs anything.
    bool nodeSleep = true;
    // A step's loops run on one thread while fewer nodes than this moved in the last step: handing a few chunks to
    // the engine's task graph costs more than the work (the walk-up's settling frame took 5.0 ms a 1/30 s frame in
    // parallel, 3.3 ms on one thread; the 30-storey tower's 1700 nodes 0.37 ms in parallel, 2.5 ms on one).
    // Counted by nodes moving, not by nodes: a frame's nodes only grow as members break off them, so the block of
    // flats (611 nodes, 1188 members) ran on one thread until its fall had split enough of them. 12 s of its fall
    // took 3.5 s that way, 2.7 s like this (4.8 s on one thread); the 10-storey tower's cut 1.66 s, now 0.95 s; the
    // 30-storey tower, the walk-up and the concrete tower as before (dc_collapse, 2026-12-22).
    std::size_t parallelFrom = 256;
    // Debris leaving a node goes gradually, over about this long (s). The debris world shares a pile's
    // weight among what it rests on by contact, so a beam end moving away from the pieces on it loses its share at
    // once and gets it back as it springs up into them: in the 30-storey drop a 320 kg beam end under 0.2-10 t of
    // debris was pumped up and down 0.6 m every 0.8 s, for minutes.
    // One smoothing stage alone delays a 2 Hz swing of the share by a quarter turn: the extra weight then comes
    // as the beam end moves down and goes as it moves up, which still pumped it (0.3-0.6 m/s for minutes, 2026-12-21).
    // So the share is first averaged over addedMassAverage (s): what is left of a fast swing is about a hundred
    // times smaller and half a turn late, and works on the beam end like a spring, not a push.
    // None leaves a node lying on the ground or rubble: what it doesn't need goes into the ground, not its members.
    // None leaves a node lying on the ground or rubble while anything is left on it: what the debris weighs past
    // what holds the node up goes into the ground, not its members. Let go there, the walk-up's joist end, pushed
    // up by its beam with about the weight of 740 kg, shed the pile's share on the ground (64 kg there, 2.7 t
    // 45 cm up), rose into the pile, took it up and came down again, 45 cm every 4.5 s for minutes, thawing the
    // heap round it. (Joining at once instead, for a node moving up into the pile, didn't stop that, and
    // changed the 30-storey drop: debris landing on its floors joined them at once, and parts of it stayed up.)
    double addedMassTime = 2.0;
    double addedMassAverage = 0.5;
    double nodeRestTime = 0.5;
    // m/s^2: half a percent of its weight left unbalanced, at most. (One threshold to fall asleep and to wake:
    // waking at 0.2 instead, a node held through a neighbour's vibration and let go at the larger jolt pumped it,
    // and a hanging column piece's end shook at 4.5 Hz, 0.35 mm, for minutes.)
    double wakeAcceleration = 0.05;
    // At rest: every node slower than restSpeed for restTime. A frame at rest isn't stepped until something
    // changes (a force, damage, a release).
    double restSpeed = 5e-3;
    // A member left loose on its own (both ends let go, nothing else attached) leaves the frame whole: a
    // Detached event, for a rigid-body simulation to carry on with. Off: it stays in the frame, falling and
    // landing on its end nodes only.
    bool detachLoosePieces = false;
    double restTime = 1.0;
    // The slab contact grid is a dense box of cells over the slabs, up to this many cells; past that (a slab
    // thrown far off) the cells are sorted instead. Both find the same contacts in the same order.
    std::size_t panelGridCells = std::size_t(1) << 22;
};

struct HingeState {
    double y = 0, z = 0;  // plastic rotation about local y and z, rad
    bool yielding = false;
};

struct DynamicMemberState {
    bool failed = false;                       // removed from the frame
    FailureMode failure = FailureMode::None;   // the first failure that happened to it
    bool released[2] = {false, false};         // end has let go of its connection
    bool buckled = false;
    double remaining = 1.0;                    // share of the cross-section left
    // Heated by fire (setMemberFire): the shares of its cold strength, squash load and stiffness left, and its free
    // thermal strain.
    double fireStrength = 1, fireCompression = 1, fireStiffness = 1, thermalStrain = 0;
    HingeState hinge[2];
    double looseRotation = 0;   // its larger hinge rotation when it came loose (both ends let go), rad
    // Folded by a wrecking ball (steel past the load that makes it a mechanism): a kink foldAt along it (0 to 1),
    // pushed foldDepth m out of line in the member's local (y, z) direction foldDir. The fold shortens the member
    // between its ends, and the kink gives way whenever more than the mechanism's load pushes on it, the ball or
    // its own axial force acting through the kink's offset (a dented column folds on under its load).
    bool folded = false;
    double foldAt = 0.5, foldDepth = 0;
    Eigen::Vector2d foldDir = Eigen::Vector2d::UnitX();
    double plasticStretch = 0;  // m of permanent elongation from yielding (or shortening, < 0)
    double buckledAt = 0;       // plasticStretch when it buckled: how far it has crushed since
    // Latest internal actions (local, on the member): axial force (+ tension), end moments.
    double axial = 0, torsion = 0;
    double my[2] = {0, 0}, mz[2] = {0, 0};
    // Largest share of a capacity in use: axial, end moments, shear. Above 1 it is yielding.
    double utilisation = 0;
};

struct DynamicEvent {
    // Removed: broken out of the frame (cut through, blown, shattered). Detached: a loose member that has left
    // the frame whole (DynamicSettings::detachLoosePieces), to go on as a rigid body.
    // Folded: a member has started to fold under a wrecking ball (DynamicMemberState::folded).
    enum class Kind : std::uint8_t { Released, Buckled, Crushed, Removed, Detached, Folded };
    double time = 0;
    std::uint32_t member = 0;
    Kind kind = Kind::Released;
    FailureMode mode = FailureMode::None;
    int end = -1;  // for Released: which end
    // For Removed and Detached: the velocity of each end as it left, m/s (its nodes may stop afterwards).
    Eigen::Vector3d velocity[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
};

// A heavy ball that strikes the frame (a wrecking ball on a crane's cable). DynamicFrame::advance steps it with
// the frame while it may touch it, so their contact is as stable as the frame's own; otherwise the caller moves it
// (move()).
//
// Contact crushes what it strikes. The force is the struck material's crushing strength (fc; fy for steel; across
// the grain for timber) over the area of the sphere pressed in to the depth crushed so far, pi (2 R d - d^2). The
// crushed depth stays and unloading is elastic, so the energy that went into crushing is gone, as in a real blow.
// When the blow is over, its crater, 4/3 a d across the section (a the crater's radius), comes off the member's
// section. While the ball presses on it, the member is checked as a beam fixed at both ends (simply supported if an
// end is pinned) under that force where it is struck: over its shear capacity at an end it breaks out, and the ball
// carries the broken piece on with it (the two share their momentum). Over the load that turns it into a mechanism
// (hinges at the ends and under the ball, 2 Mp L / (a b)), steel folds (DynamicMemberState::folded) and the rest
// breaks out. The check is quasi-static: the contact lasts 10-20 ms, a few times a storey-high member's first
// period. The frame gets the force at the member's end nodes, as the equivalent nodal forces and moments of a
// point load.
//
// Floor panels are struck the same way, crushing at the slab's strength (timber boards across the grain). Struck on
// a face, the panel bends under the ball: a quarter of its mass on the stiffness of a plate under a point load
// (Timoshenko's w = 0.0116 P a^2 / D, cracked concrete at half its E), crushing against the ball on one side and
// bearing on its beams on the other. The blow's spike never reaches the beams whole: the slab's inertia takes it.
// It holds up to the lesser of its punching shear (ACI 318, on the perimeter d/2 out from the crushed area) and, for
// concrete, the fan of yield lines a point load breaks a slab with, 2 pi m (m: the plastic moment per metre with the
// minimum reinforcement, 0.18 %). Punching is brittle: the panel breaks at it. Past the fan's load it bends on
// plastically, and breaks once that has gone half its thickness deeper. It goes as a whole (Model::panels are the
// smallest floor parts there are), and the ball shares its momentum with the part under it.
struct DC_API Striker {
    Eigen::Vector3d x = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();  // centre and velocity
    double radius = 0.45, mass = 2700.0;
    // The cable it hangs from: the ball stays within `cable` m of `anchor` (nearer, the cable is slack). 0: none.
    // The anchor (the boom's tip) moves at anchorV while the ball is stepped.
    Eigen::Vector3d anchor = Eigen::Vector3d::Zero(), anchorV = Eigen::Vector3d::Zero();
    double cable = 0;
    // The winch: the cable pays out at cableRate m/s (< 0 reels in, but only while the tension is under reelPull),
    // within minCable to maxCable; and the drum's brake slips once the tension passes maxTension, letting out as
    // much cable as the ball takes (a free fall has maxTension near 0). The drum empty, the cable holds whatever.
    double cableRate = 0, minCable = 1.0, maxCable = 1e9;
    double reelPull = std::numeric_limits<double>::infinity(), maxTension = std::numeric_limits<double>::infinity();
    Eigen::Vector3d pull = Eigen::Vector3d::Zero();  // any other force on it (a drag line), N
    double groundZ = -std::numeric_limits<double>::infinity();
    double friction = 0.4;  // against what it strikes and the ground
    // Out. carried: the last DynamicFrame::advance moved it. Since the caller last reset them: the hardest
    // contact force (N), blows begun, members broken out (or folded) and panels broken, and what the cable has put
    // on the ball (N s; the anchor gets the opposite). tension: the cable's, at the last step (N).
    bool carried = false;
    double peakForce = 0;
    int blows = 0, broken = 0;
    Eigen::Vector3d cableImpulse = Eigen::Vector3d::Zero();
    double tension = 0;

    // Moves it dt seconds under gravity, its pull, `force`, its cable and the ground (symplectic Euler).
    void move(double dt, const Eigen::Vector3d& gravity, const Eigen::Vector3d& force = Eigen::Vector3d::Zero());
};

class DC_API DynamicFrame {
public:
    DynamicFrame(const Model& model, const DynamicSettings& settings = {});

    // Start from a static solution (displacements and rotations), so a loaded building begins in
    // equilibrium instead of dropping onto its supports.
    void startFromStatic(const SolveResult& r);

    // Advance by `seconds` in steps no larger than the stable step. Returns the number of steps (0 while
    // the frame is at rest).
    int advance(double seconds);
    // Time passing for a frame at rest without advancing it: the debris on its nodes is averaged as a step would,
    // and wakes the frame (see setNodeAddedMass). advance() does it itself.
    void idle(double seconds);
    // The same as advance, carrying the striker along whenever it may touch the frame in that time (striker.carried says
    // whether it did; when it didn't, the caller moves it). A frame at rest stays at rest while the ball passes near
    // it, and wakes when it touches.
    int advance(double seconds, Striker& striker);
    void step(double dt);

    double stableStep() const { return stableDt_; }
    std::uint32_t stepLimitNode() const { return stepLimitNode_; }  // the node whose stiffness for its mass sets it
    // Mass scaling (DynamicSettings::massScaling): the extra mass on one node, and on all of them.
    double scaledMass(std::uint32_t node) const { return node < scaleMass_.size() ? scaleMass_[node] : 0.0; }
    double scaledMassTotal() const { return scaleMassTotal_; }
    bool nodeAsleep(std::uint32_t node) const { return node < asleep_.size() && asleep_[node]; }
    // Diagnostics: one node's state after every step (kUnset: none).
    struct TraceSample {
        std::uint32_t node;
        double t, added, target;               // debris mass on it, and what it is moving to
        Eigen::Vector3d x, v, contact, loads;  // loads: members, its own and debris weight, applied forces
        bool asleep, panel, damped;
        Eigen::Vector3d ground = Eigen::Vector3d::Zero(), w = Eigen::Vector3d::Zero();  // ground force, spin
        double groundStatic = 0, imbalance = 0;  // the ground spring alone; what the balance test found (m/s^2)
        Eigen::Vector3d memberDamp = Eigen::Vector3d::Zero();
    };
    // Rubble: boxes (debris frozen in a heap) the nodes rest on as on the ground, without moving them. A node whose
    // centre is outside one and that touches it where it holds the node up (the contact's normal at least 60 degrees
    // up) gets the ground's spring, damping, friction and rebound limit along that normal, and is damped as a node
    // on the ground. (Not one the box lies on: its weight comes as the node's debris. Nor one inside a box: it
    // passed through it before the box froze there.) A box that froze against a node, already overlapping it,
    // holds it from there and doesn't push it out. Boxes go by the caller's ids (debris slots): added again, a
    // box moves. A frame at rest wakes when a box a node rested on goes.
    struct RubbleBox {
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
        Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();  // its axes, as columns (orthonormal)
        Eigen::Vector3d half = Eigen::Vector3d::Zero();
    };
    void updateRubble(const std::vector<std::pair<std::uint32_t, RubbleBox>>& added, const std::vector<std::uint32_t>& removed);
    std::size_t rubbleCount() const { return rubbleCount_; }
    bool nodeOnRubble(std::uint32_t n) const { return n < rubbleTouch_.size() && rubbleTouch_[n] != 0; }
    std::size_t nodesOnRubble() const {
        std::size_t k = 0;
        for (const std::uint8_t t : rubbleTouch_) k += t != 0;
        return k;
    }
    // Since the frame was made: contacts with rubble begun, those begun already overlapping the box (it froze
    // against the node; held from there, not pushed out) and the deepest such overlap (m); the strongest push,
    // in the node's weights.
    struct RubbleStats {
        std::uint64_t starts = 0, overlapping = 0;
        double deepest = 0, pushed = 0;
    };
    RubbleStats rubbleStats() const;
    double rubbleOverlapHeld(std::uint32_t n) const { return n < rubbleBase_.size() ? rubbleBase_[n] : 0.0; }

    void traceNodes(std::vector<std::uint32_t> nodes) {
        traceNodes_ = std::move(nodes);
        trace_.clear();
        traceExtra_.assign(x_.size(), TraceExtra{});
    }
    std::vector<TraceSample> takeTrace() { return std::exchange(trace_, {}); }
    std::size_t sleepingNodes() const;
    double time() const { return time_; }
    bool atRest() const { return quietTime_ >= settings_.restTime; }
    // Diagnostics: what woke the frame (debris force, debris mass, blows) and how often a node broke the quiet,
    // the last such node and its speed.
    struct WakeStats {
        std::uint64_t force = 0, mass = 0, impulse = 0, quietBroken = 0, rubble = 0;  // rubble: what a node rested on went
        std::uint32_t lastNode = 0;
        double lastSpeed = 0;
        // The last wake by debris weight at rest (idle): the node, what it carried as the frame came to rest, its
        // average then and the share it was heading for (kg).
        std::uint32_t massNode = 0;
        double massRested = 0, massAverage = 0, massTarget = 0;
    };
    const WakeStats& wakeStats() const { return wakeStats_; }
    // Where the steps' time went (seconds, on the calling thread) since the last reset: for profiling.
    struct StepTimes {
        double members = 0, pending = 0, topology = 0, panelGrid = 0, panelSearch = 0, panelCorners = 0, nodes = 0,
               rest = 0;
        long steps = 0, rebuilds = 0;
        // Slab contact tests: panels in the nodes' cells, those near enough in their boxes, triangles near
        // enough to their planes, and nodes over a triangle.
        long candidates = 0, nearBox = 0, nearPlane = 0, over = 0;
        long wakes = 0, sleeps = 0;  // nodes woken by the forces on them, and nodes that fell asleep
        long wakesSoon = 0;          // of the wakes, those within 5 ms of falling asleep
        long wakeAccel[6] = {};      // wakes by the acceleration they'd have: < 0.1, 0.3, 1, 3, 10, more m/s^2
    };
    const StepTimes& stepTimes() const { return stepTimes_; }
    // Node wakes since the frame was made, by cause: the debris weight on it changing past the threshold, the forces
    // on it unbalancing, the slab under it moving, the frame changing around it or a blow; and nodes falling asleep.
    struct NodeWakes {
        std::uint64_t mass = 0, force = 0, slab = 0, other = 0, sleeps = 0;
        // Debris weight changes past the threshold on sleeping nodes, by size against what the node carries:
        // under 5 %, 20 %, 100 %, more; and of those, the ones that went back within 5 % of where they were
        // within the next 0.5 s (jitter rather than a real change).
        std::uint64_t massBins[4] = {}, massBack = 0;
        // Wakes by forces, by the acceleration they'd give: under 0.3, 1, 3 m/s^2, more; and those within 5 ms of
        // falling asleep.
        std::uint64_t forceBins[4] = {}, forceSoon = 0;
    };
    const NodeWakes& nodeWakes() const { return nodeWakes_; }
    // Diagnostics, per node: how often it woke, the last cause (1 debris weight, 2 forces, 3 the slab under it,
    // 4 the frame changing or a blow) and, for forces, its acceleration then.
    struct NodeWakeTally {
        std::uint32_t count = 0;
        std::uint8_t cause = 0;
        float acceleration = 0;
        // Woken by the forces on it (cause 2): what the balance test found left over (N), the turn it found left
        // over as an acceleration at its radius (m/s^2), and what held it (1 the ground, 2 rubble, 4 a slab).
        Eigen::Vector3f residual = Eigen::Vector3f::Zero();
        float turning = 0;
        std::uint8_t held = 0;
    };
    const std::vector<NodeWakeTally>& wakeTally() const { return wakeTally_; }
    // Awake nodes now, by speed: over 0.1 m/s, 0.01-0.1, the rest speed-0.01, and slower: those in balance (waiting
    // out nodeRestTime) and those not, with the largest acceleration they're held at (m/s^2) among those.
    struct AwakeSummary {
        std::uint32_t fast = 0, medium = 0, slow = 0, restingBalanced = 0, restingUnbalanced = 0;
        double worstAcceleration = 0;
        std::uint32_t worstNode = 0;
        // Of those not in balance: partly fixed, on the ground, on a slab, held by a support, none of these; and over 1 m/s^2.
        std::uint32_t unFixed = 0, unGround = 0, unSlab = 0, unSupported = 0, unFree = 0, unOver1 = 0;
        // Of those in balance, what keeps them awake: not quiet for long enough yet, the debris coming to them
        // (now, and on average) more than 2 % off what they carry.
        std::uint32_t balancedNotQuiet = 0, balancedTarget = 0, balancedAverage = 0;
        // The fastest of the awake nodes (its speed or its turn at its radius, m/s), and what it lies on then:
        // 1 the ground, 2 rubble, 4 a slab.
        std::uint32_t fastestNode = 0;
        double fastestSpeed = 0;
        std::uint8_t fastestOn = 0;
    };
    AwakeSummary awakeSummary() const;
    // Diagnostics: the nodes resting on a slab panel with this node as one of its corners.
    std::vector<std::uint32_t> nodesOnPanelsOf(std::uint32_t node) const {
        std::vector<std::uint32_t> on;
        for (std::uint32_t n = 0; n < hasContact_.size(); ++n)
            if (hasContact_[n])
                for (const std::uint32_t c : contact_[n].corner)
                    if (c == node) on.push_back(n);
        return on;
    }
    void resetStepTimes() { stepTimes_ = StepTimes{}; }
    void wake() { quietTime_ = 0; }

    // Nodes: the model's, then one more for every connection that has let go.
    std::size_t nodeCount() const { return x_.size(); }
    int nodeMemberCount(std::uint32_t node) const {  // its members still standing
        int k = 0;
        for (std::uint32_t s = nodeAdjStart_[node]; s < nodeAdjStart_[node + 1]; ++s) k += !state_[nodeAdj_[s] >> 1].failed;
        return k;
    }
    Eigen::Vector3d position(std::uint32_t node) const { return x_[node]; }
    Eigen::Vector3d displacement(std::uint32_t node) const { return x_[node] - x0_[node]; }
    Eigen::Vector3d velocity(std::uint32_t node) const { return v_[node]; }
    Eigen::Quaterniond orientation(std::uint32_t node) const { return q_[node]; }
    double nodeMass(std::uint32_t node) const { return m_[node]; }
    double nodeAddedMass(std::uint32_t node) const { return addedMass_[node]; }
    bool nodeSupported(std::uint32_t node) const { return supported_[node] != 0; }
    bool asleep(std::uint32_t node) const { return node < asleep_.size() && asleep_[node] != 0; }
    // Diagnostics: the node's contact radius, and the force floor panels put on it this step.
    double nodeRadius(std::uint32_t node) const { return radius_[node]; }
    Eigen::Vector3d panelContactForce(std::uint32_t node) const {
        return node < fcontact_.size() ? fcontact_[node] : Eigen::Vector3d::Zero();
    }
    double kineticEnergy() const;
    double totalMass() const;

    const Model& model() const { return model_; }
    DynamicSettings& settings() { return settings_; }
    const DynamicMemberState& member(std::uint32_t i) const { return state_[i]; }
    std::size_t memberCount() const { return state_.size(); }
    std::uint32_t memberNode(std::uint32_t i, int end) const { return end == 0 ? el_[i].n0 : el_[i].n1; }
    // Current end positions and local axes (columns: x along the member, y, z) for drawing.
    void memberFrame(std::uint32_t i, Eigen::Vector3d& a, Eigen::Vector3d& b, Eigen::Matrix3d& axes) const;
    // Whether a floor panel still has beams to span between (two opposite edges connected), and is unbroken.
    bool panelActive(std::size_t p) const { return panelActive_[p] != 0; }
    // A slab that has lost an edge, sagging between the two opposite edges it spans: how far its lowest line hangs below
    // them, m, how fast it goes, and the edges it hangs free along (bit k: panel corner k to k + 1). Null: flat.
    struct PanelSag {
        std::uint32_t panel = 0;
        std::uint8_t freeEdges = 0;
        double depth = 0, speed = 0;
        double load = 0, holds = 0;  // N/m^2 on it, and what it carries by bending alone
        bool hangs = false;          // held at both ends by the slabs beyond: it can hang on its steel
        double reach = 0;            // m from the whole far edge to where the sag is full (0: none left, full all along)
        double corners = 0, falling = 0;  // its corners' mean speed down, m/s, and that speed's rate, m/s^2, averaged
        bool started = false;
    };
    const PanelSag* panelSag(std::size_t p) const;
    // A panel's own members (Member::panel: its struts in the floor's plane), gone once it is.
    const std::vector<std::uint32_t>& panelMembers(std::size_t p) const { return panelMembers_[p]; }
    // A folded member's kink, where it is now (false: not folded).
    bool memberKink(std::uint32_t i, Eigen::Vector3d& kink) const;

    // External force on a node (N), on top of gravity, until changed. Wakes a frame at rest only once it
    // differs from the force the frame came to rest under by over 1 N and 2 % of the node's weight.
    void setNodeForce(std::uint32_t node, const Eigen::Vector3d& f);
    // Share of a member's cross-section left (tools remove material): stiffness and strength scale with it.
    // Zero removes the member.
    void setMemberRemaining(std::uint32_t i, double remaining);
    // A member heated by fire: the shares of its cold strength (tension, moments, shear), squash load and stiffness
    // (axial, bending, torsion, and with them its buckling load) it has left, each 0.001 to 1, and its free thermal
    // strain (alpha dT), which it pushes on what holds its ends with, as far as they hold it. A change under 1 % in a
    // share and 1e-5 in the strain is kept until the changes add up to that, so a fire model can call it every
    // second without waking a frame at rest. A member burnt through is for the caller to break.
    void setMemberFire(std::uint32_t i, double strength, double compression, double stiffness, double thermalStrain);
    // Let go of a member's connection at one end (end 0 or 1).
    void releaseEnd(std::uint32_t i, int end, FailureMode why = FailureMode::None);
    // Remove a member at once (cut through, blown away). Its mass and load leave with it.
    void breakMember(std::uint32_t i, FailureMode why = FailureMode::None);
    // Break a floor panel (it falls as debris): its floor load and mass leave the beams it bore on, and its own
    // members go with it.
    void breakPanel(std::size_t p);
    // Mass resting on a node (debris), on top of its own, until changed: it moves with the node and adds its
    // weight. Wakes a frame at rest (or a sleeping node) only once its average (over addedMassAverage) differs by
    // over 1 kg and 2 % of what the node carries, its own mass and the debris, from what it came to rest with.
    // Massless nodes ignore it.
    void setNodeAddedMass(std::uint32_t node, double kg);
    // A blow: changes the node's velocity by impulse / mass (N s; added mass included), in its free directions.
    void applyImpulse(std::uint32_t node, const Eigen::Vector3d& impulse);
    // The blow of debris landing on the node (N s: what stopped it there). On a part of the frame that nothing holds
    // up, the debris' mass (setNodeAddedMass, called first) joins the node at once and the two go on together, no
    // faster than the debris came. Averaged in as usual, it wasn't there yet: a loose 370 kg beam took all the momentum
    // of a 6.8 t slab landing on it alone, and left as debris at 40 to 190 m/s. A part that is held up takes the blow as
    // applyImpulse gives it: the frame behind the node takes it from there.
    void applyLandingBlow(std::uint32_t node, const Eigen::Vector3d& impulse);
    // The node nearest to a point, among nodes that still carry mass.
    std::uint32_t nearestNode(const Eigen::Vector3d& p) const;
    // An explosion of kgTnt of TNT at a point (Physics/Blast.h): every member and slab within reach takes the net
    // impulse of the blast on the area it shows to it, shared between its nodes. Returns the impulse given, N s.
    double applyBlast(const Eigen::Vector3d& at, double kgTnt);
    // Members whose nearest point (their axis, less half their section) is within r of a point, with that distance.
    void membersNear(const Eigen::Vector3d& p, double r, std::vector<std::pair<std::uint32_t, double>>& out) const;

    // Failures since the last call.
    std::vector<DynamicEvent> takeEvents();

private:
    struct Element {
        std::uint32_t n0 = 0, n1 = 0;
        double L0 = 0;
        Eigen::Matrix3d E0;  // initial frame, columns = local x, y, z
        double EA = 0, GJ = 0, EIy = 0, EIz = 0;
        double Nt = 0, NcEff = 0, Mpy = 0, Mpz = 0, Vy = 0, Vz = 0, Nsquash = 0;
        double rotCap = 0, ductility = 0, residual = 0, crush = 0;  // failure limits (material or settings)
        double mechanism = 0;  // steel: k for the buckled mechanism's load k Mp / sqrt(2 s L) (4 fixed ends); 0 none
        double softRot = 0, softMoment = 1;                          // hinge softening (material)
        double Nby = 0, Mby = 0, Nbz = 0, Mbz = 0;                   // interaction balance points (concrete)
        double Vcy = 0, Vcz = 0, A = 0;                              // concrete's shear share, area (concrete)
        double rockY = 0, rockZ = 0, friction = 0;                   // masonry: rocking levers, joint friction
        std::uint8_t pinned = 0;                                     // Member::pinned
        // Masonry, by how it lies in the wall: 1 upright (a pier: its bed joints cross its axis and carry its
        // load), 2 lying (a band: the shear it carries runs along the bed joints of the wall around it).
        std::uint8_t bed = 0;
        // A reinforced concrete wall (bars both ways through it): past its shear strength it slides on at about that
        // shear, the bars clamping the crack (shear friction), instead of letting go.
        bool shearYields = false;
        double phiY = 0, phiZ = 0;                                   // shear deformation (Timoshenko) per plane
        Eigen::Vector3d wDist = Eigen::Vector3d::Zero();  // distributed gravity load, global N/m
        double prevDef[7] = {0, 0, 0, 0, 0, 0, 0};       // deformations last step (for damping)
        bool hasPrev = false;
    };
    // Forces and moments an element applies to its two end nodes this step (global).
    struct ElementOut {
        Eigen::Vector3d f[2], m[2];
        Eigen::Vector3d fd[2], md[2];  // of those, the stiffness damping (gone once the member stops moving)
    };
    // What an element found this step that changes the frame; applied after the parallel pass.
    struct Pending {
        std::uint8_t actions = 0;
        FailureMode mode = FailureMode::None;
    };
    enum : std::uint8_t { kRelease0 = 1, kRelease1 = 2, kRemove = 4, kBuckled = 8, kCrushed = 16 };
    // A node resting on (or hitting) a floor panel this step.
    struct PanelContact {
        std::uint32_t corner[3];
        double w[3];
        Eigen::Vector3d force;  // on the node; the corners get -force * w
        Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        double fn = 0;          // its normal force
        double fnStatic = 0;    // what the spring alone pushes with (no damping): what holds the node at rest
    };

    void setElementProperties(std::size_t i);
    // The member's current axes (x along it), from its ends' frames t1, t2 and its direction e1.
    Eigen::Matrix3d elementAxes(const Element& e, const Eigen::Matrix3d& t1, const Eigen::Matrix3d& t2,
                                const Eigen::Vector3d& e1) const;
    // A pinned end left alone on its node becomes a plain free end: the node is turned to where the pin had
    // the end (no moment there), so nothing jumps.
    void unpinEnd(std::uint32_t i, int end);
    void elementForces(std::size_t e, double dt);
    void applyPending();
    void findPanelContacts(double dt);
    // Returns how many nodes woke (by the forces on them) and fell asleep.
    // Every node's debris to its target at once; false when one of them changed by more than wakes a frame at rest.
    bool takeUpDebris();
    std::array<long, 11> moveNodes(std::size_t begin, std::size_t end, double dt);
    void rebuildTopology();
    void updateStability();
    void detachLoosePieces();
    // A blow in progress on one member: how deep the ball has crushed into it.
    struct StrikeContact {
        std::uint32_t member = 0;
        double depth = 0;
        bool touching = false;
        // A panel struck on its face bends under the ball: its deflection there (m, away from the ball), the speed
        // of that, and the part of it that is plastic.
        double w = 0, wv = 0, wp = 0;
        double force = 0;  // a member's: its push on the ball at the last step (N, along the contact normal)
    };
    // The striker's contact forces this step: onto the struck members' end nodes (fstrike_, mstrike_), returned
    // for the ball.
    Eigen::Vector3d strike(Striker& s, double dt);
    // How far the ball is into member i (> 0 touching), with the member's axes and length, the nearest point on it,
    // the normal towards the ball and where along it (0 to 1). False when it can't touch (no outline, no length).
    bool strikeGeometry(const Striker& s, std::uint32_t i, double& pen, Eigen::Matrix3d& E, double& L, Eigen::Vector3d& n,
                        Eigen::Vector3d& p, double& sa) const;
    // The same for floor panel p (as a box: its mid-plane, its extent, the slab's thickness), with the weights of its
    // four corners at the nearest point (bilinear) and the panel's normal (up as built).
    bool panelGeometry(const Striker& s, std::size_t p, double& pen, Eigen::Vector3d& n, Eigen::Vector3d& pt,
                       double w[4], Eigen::Vector3d& z, double& area) const;
    // A folded member: its fold's arms (m, from the ends to the kink, as built), and the length between its ends
    // that the fold leaves at depth d.
    void foldArms(const Element& e, const DynamicMemberState& st, double& a, double& b) const;
    double foldedLength(const Element& e, const DynamicMemberState& st, double d) const;
    // A blow is over: its crater comes off the member's section.
    void endBlow(const StrikeContact& c, double radius);
    void removeMember(std::uint32_t i, FailureMode why, DynamicEvent::Kind kind);
    std::uint32_t addNodeCopy(std::uint32_t from);
    void updatePanels();
    void addLineLoad(std::uint32_t i, const Eigen::Vector3d& dw);  // N/m, with its mass

    Model model_;
    DynamicSettings settings_;
    std::vector<Element> el_;
    std::vector<DynamicMemberState> state_;
    std::vector<double> lineMass_;  // kg/m carried by each member (own mass + gravity load)
    std::vector<ElementOut> out_;
    std::vector<Pending> pending_;
    std::vector<DynamicEvent> events_;
    // Members at each node, as (member << 1 | end), nodeAdj_[nodeAdjStart_[n] .. nodeAdjStart_[n + 1]).
    std::vector<std::uint32_t> nodeAdjStart_, nodeAdj_;
    // Nodes.
    std::vector<Eigen::Vector3d> x0_, x_, v_, w_, fext_, fuser_, fcontact_;
    std::vector<Eigen::Vector3d> fwake_;  // per node: the user force the frame last moved under
    // Per node: mass resting on it, what it heads for (what the debris world last said, kept within a balance: see
    // balanceShare), that averaged (addedMassAverage), and what it carried as the frame came to rest.
    std::vector<double> addedMass_, addedTarget_, addedAverage_, massWake_;
    // Per node, a share held in balance (balanceShare): what it carried when a piece it bears on in turn last let go
    // of it (shareHi_) and bore on it again (shareLo_), 0 and infinity for none; which side of what it carried the
    // debris world's share was (+1 more, -1 less, 0 not yet) and since when; and that share (rawTarget_).
    std::vector<double> shareLo_, shareHi_, shareSideAt_, rawTarget_;
    std::vector<std::int8_t> shareSide_;
    // At rest, the nodes whose debris is still heading somewhere (idle() averages them), marked per node.
    std::vector<std::uint32_t> restPending_;
    std::vector<std::uint8_t> restPendingMark_;
    std::vector<Eigen::Quaterniond> q_;
    std::vector<double> m_, J_, physicalJ_, radius_;
    std::vector<double> scaleMass_;  // mass scaling's extra mass (inertia and weight), per node
    double scaleWeight(std::size_t n) const { return n < scaleMass_.size() ? scaleMass_[n] : 0.0; }
    double targetW2_ = 0, builtMass_ = 0, scaleMassTotal_ = 0;  // the highest stiffness for its mass as built, its mass
    // Per node, the compression across the bed joints of the upright masonry there (Pa, last step), and whether
    // any band needs it.
    std::vector<double> bedStress_;
    bool bands_ = false;
    // Per node, what contact may add without leaving the explicit step's stability region: contact
    // frequency (rad/s) and the largest share of the sliding speed friction may take per step (static friction's
    // damper on a slab).
    std::vector<double> contactW_, slideStop_;
    std::vector<std::uint8_t> fixed_;
    std::vector<std::uint8_t> supported_;  // node still connected to a support
    std::vector<std::uint32_t> piece_;     // per node: its connected piece (a node index naming it)
    std::vector<std::uint8_t> touching_;   // per piece name: some node of it is on the ground or a slab this step
    std::vector<std::uint8_t> panelCorner_; // node is a corner of some panel (bit per panel is too much)
    std::vector<std::uint32_t> origin_;     // the model node a node was copied from (itself if original)
    // Per node: the panels it is through (below their mid-planes, or came in from the side, and hasn't cleared
    // them), and the panels it was on (within reach above). Four: a node at a column is at the corners of four.
    std::vector<std::array<std::uint32_t, 4>> through_, on_;
    // Per node: the slab triangle its contact was on at the last step (panel * 2 + triangle), or kNone. It stays on
    // it while no other is more than kContactSwitch deeper: where two slabs lie level (stacked floors, two panels
    // meeting), the deepest changes as the node presses one down by micrometres, and a heavy node switching every
    // step jolted the corners of both with its whole weight.
    std::vector<std::uint32_t> contactTriangle_;
    static constexpr double kContactSwitch = 1e-3;
    // Per node: the point of its slab it is stuck to, as weights of that triangle's corners (so it moves with the
    // slab), and the triangle (kNone: not stuck). Static friction pulls the node back to it (see the slab contact).
    std::vector<std::uint32_t> stickTriangle_;
    std::vector<std::array<double, 3>> stickW_;
    // Per node: the contact radius of what it holds. An end let go at ground level is given less (radius_: its
    // height then, so as not to be pushed out of the ground), and grows back to this once in the air and clear of
    // everything. (Kept small for good, a ground column's base let go at the ground and thrown onto a fallen slab lay on
    // it at its centre, half its section in the slab.)
    std::vector<double> radiusFull_;
    // Panels: the members along each edge (between consecutive corners: one beam, or a run of them in line, as a
    // wall's bands through its strips' nodes), whether active, and contacts this step.
    std::vector<std::array<std::vector<std::uint32_t>, 4>> panelEdges_;  // empty: nothing there
    std::vector<std::uint8_t> panelActive_;
    std::vector<std::vector<std::uint32_t>> panelMembers_;  // per panel: members of it (Member::panel)
    std::vector<std::uint8_t> braced_;      // per member: active panels it edges (the slab braces it)
    // What each panel puts on its edge members now, N/m. At the start each member carries an equal share of its floor
    // load for every panel it edges; when it goes and the panel stays, its share passes to the edges the panel spans
    // between; when the panel goes, all of it goes.
    struct EdgeLoad {
        std::uint32_t member;
        std::uint8_t edge;  // of the panel, 0-3
        Eigen::Vector3d w;
    };
    std::vector<std::vector<EdgeLoad>> panelLoads_;
    void dropPanelLoad(std::size_t p);
    std::vector<PanelSag> sagging_;  // the active panels that have lost an edge
    std::vector<std::int32_t> sagAt_;  // per panel: its place there, or -1
    void advanceSag(double dt);
    void breakSqueezedSlabs(double dt);
    double shapeTime_ = 0;  // s since it last looked
    double punchStress_ = 0, punchDepth_ = 0;
    std::vector<std::uint8_t> hasContact_;
    // Per node, how far it has crushed into the slab it rests on (m): crushed boards don't push back.
    std::vector<double> crush_;
    // Sleeping nodes, and how long each awake node has been slower than the rest speed (s).
    std::vector<std::uint32_t> traceNodes_;
    std::vector<TraceSample> trace_;
    std::vector<std::uint8_t> asleep_;
    std::vector<float> quiet_, sleptAt_;
    std::vector<NodeWakeTally> wakeTally_;
    void tallyWake(std::size_t n, std::uint8_t cause, float acceleration = 0) {  // (each node from one thread only)
        if (n >= wakeTally_.size()) return;
        ++wakeTally_[n].count;
        wakeTally_[n].cause = cause;
        wakeTally_[n].acceleration = acceleration;
    }
    void wakeNode(std::uint32_t n) {  // (only outside the parallel loops)
        if (n < asleep_.size() && asleep_[n]) ++nodeWakes_.other, tallyWake(n, 4);
        if (n < asleep_.size()) asleep_[n] = 0, quiet_[n] = 0;
    }
    // A node of a part nothing holds up (rubble) that woke and fell asleep again within kLaySame of where it lay was
    // woken for nothing: each time doubles the change in its debris, and the acceleration left over, that wake it, up to
    // kMostPatience; having moved further, it starts again from 1. (With the thresholds fixed, loose beam ends under a
    // settling heap woke 50 to 130 times in two minutes, moving under a millimetre each time and stirring the heap,
    // whose shifting weight woke the next: 3 of 20 felled towers weren't at rest two minutes after the cut.) What is
    // still held up keeps to the thresholds as they are.
    static constexpr float kMostPatience = 8.f;
    static constexpr double kLaySame = 0.005;  // m
    std::vector<float> patience_;
    std::vector<Eigen::Vector3d> layAt_;  // where it last fell asleep
    double patience(std::size_t n) const { return supported_[n] ? 1.0 : double(patience_[n]); }
    NodeWakes nodeWakes_;
    std::vector<float> imbalance_;  // per node, at its last step: the acceleration the balance test found (m/s^2)
    struct TraceExtra {  // what moveNodes found for a traced node, for its trace sample
        Eigen::Vector3d ground = Eigen::Vector3d::Zero(), memberDamp = Eigen::Vector3d::Zero();
        double groundStatic = 0;
    };
    std::vector<TraceExtra> traceExtra_;  // per node while tracing
    struct MassWatch {  // a debris weight change that woke a node: does it come back?
        std::uint32_t node;
        double from, until;
    };
    std::vector<MassWatch> massWatch_;
    // Per node: the contacts acting on it at the last step (its own on the ground and on a slab, and those of nodes
    // resting on slabs it is a corner of), and whether it touched the ground. Each contact gets that share of the
    // node's contact budget: its spring, damping, sliding stop and the speed its rebound limit may correct in a step
    // are each sized for one contact alone, and on one node they add up. (Under four heavy nodes resting on its slab,
    // a slab corner on the ground had four springs and four rebound limits each setting its speed for the step, and
    // flipped up and down every step for minutes: 10 um at 1.5 cm/s in the 30-storey drop, so nothing near it ever
    // slept.) What a support holds up is not shared: the ground under a corner holds all that presses it down.
    // The count is held at its highest for springHold s: a contact that comes and goes from step to step (a node
    // just touching) would change the stiffness of the others each time, and a loaded spring whose stiffness
    // changes is out of balance at once: in the 30-storey drop that kept 400 nodes on the ground from sleeping.
    // One thread for a frame with few nodes moving (DynamicSettings::parallelFrom).
    std::size_t moving_ = std::numeric_limits<std::size_t>::max();  // nodes moved in the last step
    std::size_t grain(std::size_t n, std::size_t g) const {
        return moving_ < settings_.parallelFrom ? std::max<std::size_t>(n, 1) : g;
    }
    std::vector<std::uint16_t> springs_, springCount_;  // held, and as counted this step
    std::vector<float> springsHeldUntil_;
    void holdSpringCounts();
    std::vector<std::uint8_t> groundTouch_;
    static constexpr double springHold = 1.0;
    double springShare(std::uint32_t n) const { return n < springs_.size() && springs_[n] > 1 ? 1.0 / springs_[n] : 1.0; }
    // The fastest approach of each node's current contact with a slab and with the ground (m/s).
    std::vector<double> approach_, approachGround_;
    Eigen::Vector3d loadsOn(std::uint32_t node) const;  // every force on it this step but contact
    std::vector<PanelContact> contact_;
    // Rubble (updateRubble): the boxes by id, and in 1 m cells (each box in every cell it reaches into, grown by
    // the largest node radius): a node looks in its centre's cell, kept per node until it moves to another cell or
    // the rubble changes (cells are never erased, so the pointer stays good).
    std::vector<RubbleBox> rubbleBoxes_;
    std::vector<std::uint8_t> rubbleValid_;
    std::size_t rubbleCount_ = 0;
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> rubbleCells_;
    std::uint64_t rubbleVersion_ = 1;
    double rubbleReach_ = 0;
    static constexpr double kRubbleCell = 1.0;
    struct RubbleCache {
        std::uint64_t key = ~0ull, version = 0;
        const std::vector<std::uint32_t>* cell = nullptr;
    };
    std::vector<RubbleCache> rubbleCache_;
    std::vector<std::uint8_t> rubbleTouch_;   // per node: on a box at its last step
    std::vector<std::int32_t> rubbleOn_;      // which (-1: none)
    std::vector<double> approachRubble_;
    std::vector<double> rubbleBase_;  // per node: the overlap its box had as the contact began, less since (m)
    std::vector<RubbleStats> rubbleStats_;
    void sizeRubbleArrays();
    bool stepped(std::uint32_t n) const { return m_[n] > 0 && fixed_[n] != kFixAll; }  // moveNodes moves it
    // Whether a node keeps the debris it has though the share on it is less (moveNodes): lying on the ground or
    // rubble at its last step, with something still on it (more than 1 kg and 2 % of its own mass).
    bool keepsDebris(std::uint32_t n, double share) const {
        return n < groundTouch_.size() && n < rubbleTouch_.size() && (groundTouch_[n] || rubbleTouch_[n]) &&
               share > std::max(1.0, 0.02 * m_[n]);
    }
    // How far its debris would change from `from` to `to`, as far as it matters. On a node lying on the ground or
    // rubble, more of it only presses it down harder on what holds it, and less of it doesn't matter while it keeps
    // it: neither does. (The walk-up's rubble creeps for minutes after its collapse, shifting the weight on the
    // beam ends lying under it by 2-5 % thousands of times a minute; each change woke the end and its neighbours.)
    void balanceShare(std::uint32_t n, double kg, double limit);
    void unbalance(std::uint32_t n) { shareLo_[n] = 0, shareHi_[n] = std::numeric_limits<double>::infinity(); }
    // The share a node heads for when the debris world gives it kg: kept within its balance. Of a part nothing holds
    // up, once it has turned both ways, a share outside is the middle of the two: each turn halves what is left.
    double heldShare(std::uint32_t n, double kg) const {
        const double lo = shareLo_[n], hi = shareHi_[n];
        if (kg >= lo && kg <= hi) return kg;
        return !supported_[n] && lo > 0 && std::isfinite(hi) ? 0.5 * (lo + hi) : std::clamp(kg, lo, hi);
    }
    std::vector<Eigen::Vector3d> shareSideX_;  // where it was at its last turn
    double debrisChange(std::uint32_t n, double from, double to) const {
        const bool lying = n < groundTouch_.size() && n < rubbleTouch_.size() && (groundTouch_[n] || rubbleTouch_[n]);
        if (lying && (to >= from || keepsDebris(n, to))) return 0.0;
        return std::abs(to - from);
    }
    static std::uint64_t rubbleKey(const Eigen::Vector3d& p);
    void rubbleCells(const RubbleBox& b, std::uint32_t id, bool add);
    // The deepest box holding the node up: its penetration (m), normal and id (-1: none).
    double rubbleContact(std::size_t n, Eigen::Vector3d& normal, std::int32_t& box);
    // The slab contact grid: each cell's panels in cellPanels_ from cellStart_[cell] to cellStart_[cell + 1], cells
    // numbered in a dense box from gridLo_ (gridDense_), or else the cells' keys sorted in cellKeys_.
    struct PanelSpan {
        std::uint32_t panel;
        long x0, x1, y0, y1, z0, z1;
    };
    void buildPanelGrid(double band);
    std::vector<PanelSpan> panelSpans_;
    std::vector<std::array<double, 6>> panelBox_;  // per panel: its corners' lowest x, y, z and highest x, y, z
    struct PanelTriangle {
        Eigen::Vector3d p0, v0, v1, nrm;  // a corner, the edges from it, the upward unit normal
        double d00 = 0, d01 = 0, d11 = 0, den = 0;
        bool ok = false;  // not degenerate
    };
    std::vector<std::array<PanelTriangle, 2>> panelTriangles_;
    std::vector<std::uint32_t> cellPanels_, cellStart_, cellFill_;
    std::vector<std::pair<std::uint64_t, std::uint32_t>> panelCells_;  // (cell key, panel), sorted
    std::vector<std::uint64_t> cellKeys_;
    bool gridDense_ = false;
    long gridLo_[3] = {0, 0, 0}, gridSize_[3] = {0, 0, 0};
    double cellSize_ = 10.0;
    double stableDt_ = 0, beta_ = 0, wMax_ = 0, time_ = 0, quietTime_ = 0;
    std::uint32_t stepLimitNode_ = 0;
    WakeStats wakeStats_;
    StepTimes stepTimes_;
    // The striker while advance() carries it, the members it may touch, the blows in progress, and the nodes its
    // force is on this step.
    Striker* striker_ = nullptr;
    std::vector<std::uint32_t> strikeCandidates_, strikePanels_, strikeNodes_;
    std::vector<StrikeContact> strikes_;
    std::vector<Eigen::Vector3d> fstrike_, mstrike_;
    double fastest_ = 0;  // the fastest node's speed at the last step
    bool stabilityDirty_ = false, topologyDirty_ = false;
};

}  // namespace dc::structure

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
#include <vector>

namespace dc::structure {

struct DynamicSettings {
    double massDamping = 0.5;       // 1/s: mass-proportional damping (air, joints, cladding friction)
    double stiffnessDamping = 0.05; // damping ratio at the highest frequency (kills numerical ringing)
    double stepSafety = 0.8;        // fraction of the stable time step used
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
    // At rest: every node slower than restSpeed for restTime. A frame at rest isn't stepped until something
    // changes (a force, damage, a release).
    double restSpeed = 5e-3;
    // A member left loose on its own (both ends let go, nothing else attached) leaves the frame whole: a
    // Detached event, for a rigid-body simulation to carry on with. Off: it stays in the frame, falling and
    // landing on its end nodes only.
    bool detachLoosePieces = false;
    double restTime = 1.0;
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
    // The same, carrying the striker along whenever it may touch the frame in that time (striker.carried says
    // whether it did; when it didn't, the caller moves it). A frame at rest stays at rest while the ball passes near
    // it, and wakes when it touches.
    int advance(double seconds, Striker& striker);
    void step(double dt);

    double stableStep() const { return stableDt_; }
    double time() const { return time_; }
    bool atRest() const { return quietTime_ >= settings_.restTime; }
    // Diagnostics: what woke the frame (debris force, debris mass, blows) and how often a node broke the quiet,
    // the last such node and its speed.
    struct WakeStats {
        std::uint64_t force = 0, mass = 0, impulse = 0, quietBroken = 0;
        std::uint32_t lastNode = 0;
        double lastSpeed = 0;
    };
    const WakeStats& wakeStats() const { return wakeStats_; }
    void wake() { quietTime_ = 0; }

    // Nodes: the model's, then one more for every connection that has let go.
    std::size_t nodeCount() const { return x_.size(); }
    Eigen::Vector3d position(std::uint32_t node) const { return x_[node]; }
    Eigen::Vector3d displacement(std::uint32_t node) const { return x_[node] - x0_[node]; }
    Eigen::Vector3d velocity(std::uint32_t node) const { return v_[node]; }
    Eigen::Quaterniond orientation(std::uint32_t node) const { return q_[node]; }
    double nodeMass(std::uint32_t node) const { return m_[node]; }
    double nodeAddedMass(std::uint32_t node) const { return addedMass_[node]; }
    bool nodeSupported(std::uint32_t node) const { return supported_[node] != 0; }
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
    // A folded member's kink, where it is now (false: not folded).
    bool memberKink(std::uint32_t i, Eigen::Vector3d& kink) const;

    // External force on a node (N), on top of gravity, until changed. Wakes a frame at rest only once it
    // differs from the force the frame came to rest under by over 1 N and 2 % of the node's weight.
    void setNodeForce(std::uint32_t node, const Eigen::Vector3d& f);
    // Share of a member's cross-section left (tools remove material): stiffness and strength scale with it.
    // Zero removes the member.
    void setMemberRemaining(std::uint32_t i, double remaining);
    // Let go of a member's connection at one end (end 0 or 1).
    void releaseEnd(std::uint32_t i, int end, FailureMode why = FailureMode::None);
    // Remove a member at once (cut through, blown away). Its mass and load leave with it.
    void breakMember(std::uint32_t i, FailureMode why = FailureMode::None);
    // Break a floor panel (it falls as debris): its floor load and mass leave the beams it bore on.
    void breakPanel(std::size_t p);
    // Mass resting on a node (debris), on top of its own, until changed: it moves with the node and adds its
    // weight. Wakes a frame at rest only once it differs by over 1 kg and 2 % of the node's own mass from what
    // the frame came to rest with. Massless nodes ignore it.
    void setNodeAddedMass(std::uint32_t node, double kg);
    // A blow: changes the node's velocity by impulse / mass (N s; added mass included), in its free directions.
    void applyImpulse(std::uint32_t node, const Eigen::Vector3d& impulse);
    // The node nearest to a point, among nodes that still carry mass.
    std::uint32_t nearestNode(const Eigen::Vector3d& p) const;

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
        double softRot = 0, softMoment = 1;                          // hinge softening (material)
        double Nby = 0, Mby = 0, Nbz = 0, Mbz = 0;                   // interaction balance points (concrete)
        double Vcy = 0, Vcz = 0, A = 0;                              // concrete's shear share, area (concrete)
        double rockY = 0, rockZ = 0, friction = 0;                   // masonry: rocking levers, joint friction
        std::uint8_t pinned = 0;                                     // Member::pinned
        // Masonry, by how it lies in the wall: 1 upright (a pier: its bed joints cross its axis and carry its
        // load), 2 lying (a band: the shear it carries runs along the bed joints of the wall around it).
        std::uint8_t bed = 0;
        double phiY = 0, phiZ = 0;                                   // shear deformation (Timoshenko) per plane
        Eigen::Vector3d wDist = Eigen::Vector3d::Zero();  // distributed gravity load, global N/m
        double prevDef[7] = {0, 0, 0, 0, 0, 0, 0};       // deformations last step (for damping)
        bool hasPrev = false;
    };
    // Forces and moments an element applies to its two end nodes this step (global).
    struct ElementOut {
        Eigen::Vector3d f[2], m[2];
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
        Eigen::Vector3d moment; // rolling resistance on the node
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
    void moveNodes(std::size_t begin, std::size_t end, double dt);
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
    void dropFloorLoad(std::uint32_t member, double share);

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
    std::vector<Eigen::Vector3d> x0_, x_, v_, w_, fext_, fuser_, fcontact_, mcontact_;
    std::vector<Eigen::Vector3d> fwake_;  // per node: the user force the frame last moved under
    std::vector<double> addedMass_, massWake_;  // per node: mass resting on it, and what the frame last moved with
    std::vector<Eigen::Quaterniond> q_;
    std::vector<double> m_, J_, physicalJ_, radius_;
    // Per node, the compression across the bed joints of the upright masonry there (Pa, last step), and whether
    // any band needs it.
    std::vector<double> bedStress_;
    bool bands_ = false;
    // Per node, what contact may add without leaving the explicit step's stability region: contact
    // frequency (rad/s) and the largest share of the sliding / spinning speed friction may take per step.
    std::vector<double> contactW_, slideStop_, spinStop_;
    std::vector<std::uint8_t> fixed_;
    std::vector<std::uint8_t> supported_;  // node still connected to a support
    std::vector<std::uint32_t> piece_;     // per node: its connected piece (a node index naming it)
    std::vector<std::uint8_t> touching_;   // per piece name: some node of it is on the ground or a slab this step
    std::vector<std::uint8_t> panelCorner_; // node is a corner of some panel (bit per panel is too much)
    std::vector<std::uint32_t> origin_;     // the model node a node was copied from (itself if original)
    // Per node: the panels it is through (below their mid-planes, or came in from the side, and hasn't cleared
    // them), and the panels it was on (within reach above). Four: a node at a column is at the corners of four.
    std::vector<std::array<std::uint32_t, 4>> through_, on_;
    // Panels: edge members (between consecutive corners), whether active, and contacts this step.
    std::vector<std::array<std::uint32_t, 4>> panelEdges_;  // member index or UINT32_MAX
    std::vector<std::uint8_t> panelActive_;
    std::vector<std::uint8_t> braced_;      // per member: active panels it edges (the slab braces it)
    std::vector<std::uint8_t> floorPanels_; // per member: panels it edged at the start (shares of its floor load)
    double punchStress_ = 0, punchDepth_ = 0;
    std::vector<std::uint8_t> hasContact_;
    // Per node, how far it has crushed into the slab it rests on (m): crushed boards don't push back.
    std::vector<double> crush_;
    std::vector<PanelContact> contact_;
    std::vector<std::pair<std::uint64_t, std::uint32_t>> panelCells_;  // (cell key, panel), sorted
    double cellSize_ = 10.0;
    double stableDt_ = 0, beta_ = 0, wMax_ = 0, time_ = 0, quietTime_ = 0;
    WakeStats wakeStats_;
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

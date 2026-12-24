// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/DynamicFrame.h"

#include "Physics/Blast.h"

#include "Core/Parallel.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>

namespace dc::structure {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::uint32_t kNone = std::numeric_limits<std::uint32_t>::max();

// The plastic rotation a steel member can take in a hinge of its own (a fold, not a connection) before its flange
// tears: about 20 % strain at fracture over a hinge about as long as the section is deep.
constexpr double kKinkRotation = 0.4;
// Slabs without their own reinforcement data: the ACI 318 minimum (temperature and shrinkage), 0.18 % of the
// section, at a yield strength of 420 MPa, for the fan of yield lines under a point load.
constexpr double kSlabSteelRatio = 0.0018, kSlabSteelYield = 420e6;
// Timber floor boards crush across the grain at about this (softwood, perpendicular to the grain).
constexpr double kBoardCrush = 5e6;
// Strikes on panels are kept with the members', their index marked with this bit.
constexpr std::uint32_t kPanelHit = 0x80000000u;
// Initial local frame of a member, columns = local x, y, z (same convention as the static solver).
Eigen::Matrix3d initialFrame(const Model& model, const Member& m, double& L) {
    const Eigen::Vector3d d = model.nodes[m.n1].pos - model.nodes[m.n0].pos;
    L = d.norm();
    const Eigen::Vector3d x = d / L;
    Eigen::Vector3d y = m.upHint - m.upHint.dot(x) * x;
    if (y.squaredNorm() < 1e-12) {
        const Eigen::Vector3d alt =
            std::abs(x.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
        y = alt - alt.dot(x) * x;
    }
    y.normalize();
    Eigen::Matrix3d E;
    E.col(0) = x;
    E.col(1) = y;
    E.col(2) = x.cross(y);
    return E;
}

Eigen::Vector3d rotationVector(const Eigen::Matrix3d& R) {
    const Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
}

Eigen::Quaterniond fromRotationVector(const Eigen::Vector3d& phi) {
    const double a = phi.norm();
    if (a < 1e-15) return Eigen::Quaterniond::Identity();
    return Eigen::Quaterniond(Eigen::AngleAxisd(a, phi / a));
}

// A grid cell's key: 21 bits for each of x, y and z (two cells a wrap apart share a key, which only adds
// candidates that the exact tests then turn away).
std::uint64_t cellKey(long cx, long cy, long cz) {
    constexpr std::uint64_t mask = (1u << 21) - 1;
    return ((static_cast<std::uint64_t>(cx) & mask) << 42) | ((static_cast<std::uint64_t>(cy) & mask) << 21) |
           (static_cast<std::uint64_t>(cz) & mask);
}

constexpr double kCellHeight = 2.0;  // m, the panel grid's cells in height
constexpr int kPanelTriangles[2][3] = {{0, 1, 2}, {0, 2, 3}};  // a slab's corners, as two triangles

using StepClock = std::chrono::steady_clock;
// Adds the time since `since` to `to`, and moves `since` on.
void lap(double& to, StepClock::time_point& since) {
    const StepClock::time_point now = StepClock::now();
    to += std::chrono::duration<double>(now - since).count();
    since = now;
}

double sectionRadius(const Section& s) { return std::max(0.05, 0.5 * std::max(s.depth, s.width)); }

// Static friction on the ground, and a resting face on the ground or a slab: what stops the slide (or the turn) the
// step would make without them, from everything else on the node: its speed after the step, ws, back to nothing,
// up to the most the contact holds. (Members aren't the spheres their nodes stand for: turning one on a face means
// tipping it over an edge, which takes up to the contact force times the half-width.) A stop, not a damper, it
// can't overshoot, so it needs none of the step's damping budget. (Taking a share of the speed it already had, it
// never stops what pushes it in the step itself: a node pushed sideways creeps at dt a / share however far inside
// friction the push is. Column bases at the edge of the 30-storey heap crept 20-75 mm in 30 s under pushes of
// 0.05-2 m/s2, waking, and moving the frame and debris around them, about every second.)
template <int D>
Eigen::Matrix<double, D, 1> stopUpTo(const Eigen::Matrix<double, D, 1>& ws, double inertia, double dt, double most) {
    const double l = ws.norm();
    if (l < 1e-12) return Eigen::Matrix<double, D, 1>::Zero();
    return -ws / l * std::min(most, inertia * l / dt);
}

}  // namespace

DynamicFrame::DynamicFrame(const Model& model, const DynamicSettings& settings)
    : model_(model), settings_(settings) {
    const std::size_t nN = model.nodes.size(), nM = model.members.size();
    x0_.resize(nN);
    for (std::size_t i = 0; i < nN; ++i) x0_[i] = model.nodes[i].pos;
    x_ = x0_;
    v_.assign(nN, Eigen::Vector3d::Zero());
    w_.assign(nN, Eigen::Vector3d::Zero());
    fext_.assign(nN, Eigen::Vector3d::Zero());
    fuser_.assign(nN, Eigen::Vector3d::Zero());
    fwake_.assign(nN, Eigen::Vector3d::Zero());
    addedMass_.assign(nN, 0.0);
    addedTarget_.assign(nN, 0.0);
    addedAverage_.assign(nN, 0.0);
    massWake_.assign(nN, 0.0);
    shareLo_.assign(nN, 0.0);
    shareHi_.assign(nN, std::numeric_limits<double>::infinity());
    shareSideAt_.assign(nN, 0.0);
    shareSideX_ = x_;
    rawTarget_.assign(nN, 0.0);
    shareSide_.assign(nN, 0);
    restPendingMark_.assign(nN, 0);
    fcontact_.assign(nN, Eigen::Vector3d::Zero());
    q_.assign(nN, Eigen::Quaterniond::Identity());
    m_.assign(nN, 0.0);
    J_.assign(nN, 0.0);
    radius_.assign(nN, 0.05);
    fixed_.resize(nN);
    for (std::size_t i = 0; i < nN; ++i) fixed_[i] = model.nodes[i].fixed;
    supported_.assign(nN, 1);
    piece_.resize(nN);
    for (std::uint32_t n = 0; n < nN; ++n) piece_[n] = n;
    touching_.assign(nN, 0);
    origin_.resize(nN);
    through_.assign(nN, {kNone, kNone, kNone, kNone});
    on_.assign(nN, {kNone, kNone, kNone, kNone});
    contactTriangle_.assign(nN, kNone);
    stickTriangle_.assign(nN, kNone);
    stickW_.assign(nN, {0.0, 0.0, 0.0});
    for (std::uint32_t n = 0; n < nN; ++n) origin_[n] = n;
    hasContact_.assign(nN, 0);
    crush_.assign(nN, 0.0);
    approach_.assign(nN, 0.0);
    approachGround_.assign(nN, 0.0);
    asleep_.assign(nN, 0);
    patience_.assign(nN, 1.f);
    layAt_ = x_;
    quiet_.assign(nN, 0.0f);
    imbalance_.assign(nN, 0.0f);
    sleptAt_.assign(nN, 0.0f);
    contact_.resize(nN);
    for (const NodalLoad& l : model.loads) fext_[l.node] += l.force;

    el_.resize(nM);
    state_.resize(nM);
    braced_.assign(nM, 0);
    lineMass_.assign(nM, 0.0);
    const double g = model.gravity.norm();
    const Eigen::Vector3d gDir = g > 0 ? Eigen::Vector3d(model.gravity / g) : Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < nM; ++i) {
        const Member& mem = model.members[i];
        if (mem.failed || mem.remaining <= 0) {
            state_[i].failed = true;
            continue;
        }
        Element& e = el_[i];
        e.n0 = mem.n0;
        e.n1 = mem.n1;
        e.E0 = initialFrame(model, mem, e.L0);
        state_[i].remaining = std::clamp(mem.remaining, 1e-3, 1.0);
        setElementProperties(i);
        const Section& s = model.sections[mem.section];
        const double r = state_[i].remaining;
        e.wDist = mem.lineLoad;
        if (model.selfWeight) e.wDist += model.gravity * s.massPerLength * r;
        // Inertia: the member's own mass, plus the mass of whatever load it carries by gravity.
        const double loadMass = g > 0 ? std::max(0.0, mem.lineLoad.dot(gDir)) / g : 0.0;
        lineMass_[i] = s.massPerLength * r + loadMass;
        const double half = 0.5 * lineMass_[i] * e.L0;
        for (std::uint32_t n : {e.n0, e.n1}) {
            m_[n] += half;
            J_[n] += half * e.L0 * e.L0 / 12.0;
            fext_[n] += 0.5 * e.L0 * e.wDist;
            radius_[n] = std::max(radius_[n], sectionRadius(s));
        }
    }
    physicalJ_ = J_;

    out_.resize(nM);
    for (ElementOut& o : out_) o.f[0] = o.f[1] = o.m[0] = o.m[1] = Eigen::Vector3d::Zero();
    pending_.assign(nM, Pending{});

    radiusFull_ = radius_;
    rebuildTopology();

    // Panels: their edge members, and a hash cell about the size of the largest panel.
    const std::size_t nP = model.panels.size();
    panelEdges_.assign(nP, {});
    panelActive_.assign(nP, 1);
    panelMembers_.assign(nP, {});
    for (std::uint32_t i = 0; i < nM; ++i)
        if (const std::int32_t p = model.members[i].panel; p >= 0 && std::size_t(p) < nP) panelMembers_[p].push_back(i);
    panelCorner_.assign(nN, 0);
    double extent = 1.0;
    // The members from corner a to corner b: step by step to the nearest node further along the line between them.
    auto edgeRun = [&](std::uint32_t a, std::uint32_t b) {
        std::vector<std::uint32_t> run;
        const Eigen::Vector3d A = x0_[a], d = x0_[b] - A;
        const double len = d.norm();
        if (len <= 0) return run;
        const Eigen::Vector3d u = d / len;
        std::uint32_t at = a;
        double along = 0;
        for (int guard = 0; guard < 16 && at != b; ++guard) {
            std::uint32_t next = kNone, via = kNone;
            double best = std::numeric_limits<double>::infinity();
            for (std::uint32_t s = nodeAdjStart_[at]; s < nodeAdjStart_[at + 1]; ++s) {
                const std::uint32_t mi = nodeAdj_[s] >> 1;
                const std::uint32_t o = el_[mi].n0 == at ? el_[mi].n1 : el_[mi].n0;
                const Eigen::Vector3d r = x0_[o] - A;
                const double t = r.dot(u);
                if (t <= along + 1e-6 || t > len + 1e-6 || (r - t * u).norm() > 1e-3 * len) continue;
                if (t < best) best = t, next = o, via = mi;
            }
            if (next == kNone) return std::vector<std::uint32_t>{};
            run.push_back(via);
            at = next;
            along = best;
        }
        if (at != b) run.clear();
        return run;
    };
    for (std::size_t p = 0; p < nP; ++p) {
        const auto& c = model.panels[p];
        for (int k = 0; k < 4; ++k) {
            panelCorner_[c[k]] = 1;
            const std::uint32_t a = c[k], b = c[(k + 1) % 4];
            panelEdges_[p][k] = edgeRun(a, b);
            extent = std::max(extent, (x0_[b] - x0_[a]).head<2>().cwiseAbs().maxCoeff());
        }
    }
    cellSize_ = extent;
    // A slab braces the beams it sits on against sideways (weak-axis) buckling.
    for (std::size_t p = 0; p < nP; ++p)
        for (const auto& run : panelEdges_[p])
            for (const std::uint32_t mi : run) ++braced_[mi];
    panelLoads_.assign(nP, {});
    sagAt_.assign(nP, -1);
    for (std::size_t p = 0; p < nP; ++p)
        for (int k = 0; k < 4; ++k)
            for (const std::uint32_t mi : panelEdges_[p][k])
                if (!state_[mi].failed) panelLoads_[p].push_back({mi, std::uint8_t(k), model.members[mi].lineLoad / double(braced_[mi])});
    for (std::size_t i = 0; i < nM; ++i)
        if (braced_[i] && !state_[i].failed) setElementProperties(i);
    // Punching shear of the slab (ACI 318-19 22.6.5.2: 0.33 sqrt(f'c) on a perimeter d/2 out from the load).
    punchStress_ = model.panelPunch > 0 ? model.panelPunch : 0.33 * std::sqrt(model.panelStrength / 1e6) * 1e6;
    punchDepth_ = 0.8 * model.panelThickness;
    updatePanels();
}

void DynamicFrame::setElementProperties(std::size_t i) {
    wakeNode(el_[i].n0);  // its stiffness changes: what it holds moves
    wakeNode(el_[i].n1);
    const Member& mem = model_.members[i];
    const Section& s = model_.sections[mem.section];
    const Material& mat = model_.materials[mem.material];
    Element& e = el_[i];
    const DynamicMemberState& st = state_[i];
    const double r = st.remaining;
    const double rs = r * st.fireStrength, rk = r * st.fireStiffness;  // fire: strength and stiffness left
    e.EA = mat.E * s.A * rk;
    e.GJ = mat.G * s.J * rk;
    e.EIy = mat.E * s.Iy * rk;
    e.EIz = mat.E * s.Iz * rk;
    e.Nt = s.Nt * rs;
    e.Nsquash = s.Nc * r * st.fireCompression;
    const double I = braced_[i] ? std::max(s.Iy, s.Iz) : std::min(s.Iy, s.Iz);
    const double Ncr = kPi * kPi * mat.E * I * rk / (e.L0 * e.L0);
    e.NcEff = 1.0 / (1.0 / e.Nsquash + 1.0 / Ncr);
    e.Mpy = s.My * rs;
    e.Mpz = s.Mz * rs;
    e.Nby = s.Nby * rs;
    e.Mby = s.Mby * rs;
    e.Nbz = s.Nbz * rs;
    e.Mbz = s.Mbz * rs;
    e.Vy = s.Vy * rs;
    e.Vz = s.Vz * rs;
    e.Vcy = s.Vcy * rs;
    e.Vcz = s.Vcz * rs;
    e.A = s.A * r;
    e.rockY = s.rockY;
    e.rockZ = s.rockZ;
    e.friction = s.shearFriction;
    e.pinned = mem.pinned & 3;
    if (e.friction > 0) {
        const Eigen::Vector3d axis = model_.nodes[mem.n1].pos - model_.nodes[mem.n0].pos;
        const double up = std::abs(axis.normalized().dot(model_.gravity.normalized()));
        e.bed = up > 0.7 ? 1 : up < 0.3 ? 2 : 0;
        bands_ |= e.bed == 2;
    }
    const double L2 = e.L0 * e.L0;
    e.phiZ = s.Asy > 0 ? 12 * mat.E * s.Iz / (mat.G * s.Asy * L2) : 0.0;
    e.phiY = s.Asz > 0 ? 12 * mat.E * s.Iy / (mat.G * s.Asz * L2) : 0.0;
    auto pick = [](double own, double fallback) { return own > 0 ? own : fallback; };
    e.rotCap = pick(mat.rotationCapacity, settings_.rotationCapacity);
    e.ductility = pick(mat.tensionDuctility, settings_.tensionDuctility);
    e.residual = pick(mat.residualCompression, settings_.residualBuckling);
    e.crush = pick(mat.crushStrain, settings_.crushStrain);
    // A buckled steel member bows out and hinges at its middle and at each end that holds a moment: a mechanism
    // whose load falls as it shortens (virtual work: k Mp / sqrt(2 s L), k = 4 with both ends fixed, 2 pinned).
    if (mat.kind == MaterialKind::Steel) e.mechanism = 4.0 - ((e.pinned & 1) ? 1.0 : 0.0) - ((e.pinned & 2) ? 1.0 : 0.0);
    e.softRot = mat.softeningRotation > 0 ? mat.softeningRotation : std::numeric_limits<double>::infinity();
    e.softMoment = mat.residualMoment;
    e.shearYields = mat.kind == MaterialKind::ReinforcedConcrete && mem.role == MemberRole::Wall;
}

void DynamicFrame::rebuildTopology() {
    // Slabs whose beams have gone fall first: their own members go with them, before anything below counts them.
    if (!panelActive_.empty()) updatePanels();
    const std::size_t nN = x_.size(), nM = el_.size();
    nodeAdjStart_.assign(nN + 1, 0);
    for (std::size_t i = 0; i < nM; ++i) {
        if (state_[i].failed) continue;
        ++nodeAdjStart_[el_[i].n0 + 1];
        ++nodeAdjStart_[el_[i].n1 + 1];
    }
    for (std::size_t n = 0; n < nN; ++n) nodeAdjStart_[n + 1] += nodeAdjStart_[n];
    nodeAdj_.resize(nodeAdjStart_[nN]);
    std::vector<std::uint32_t> fill(nodeAdjStart_.begin(), nodeAdjStart_.end() - 1);
    for (std::uint32_t i = 0; i < nM; ++i) {
        if (state_[i].failed) continue;
        nodeAdj_[fill[el_[i].n0]++] = i << 1;
        nodeAdj_[fill[el_[i].n1]++] = (i << 1) | 1u;
    }
    // A node whose members have all gone carries nothing. (Taking their shares off one by one leaves
    // rounding crumbs of mass and force, which would accelerate it off into the sky.)
    for (std::size_t n = 0; n < nN; ++n) {
        if (nodeAdjStart_[n + 1] != nodeAdjStart_[n]) continue;
        m_[n] = physicalJ_[n] = 0;
        fext_[n].setZero();
    }
    // A node's contact sphere is the size of what it still holds: once a wall has broken off a joist's end,
    // that end is the joist's size. (Left at the wall's size, the light end is found deep in whatever the
    // wall was resting on, and thrown out of it.) Only ever smaller: an end let go at the ground was made
    // smaller still, so as not to be pushed out of the ground.
    for (std::size_t n = 0; n < nN; ++n) {
        if (nodeAdjStart_[n + 1] == nodeAdjStart_[n]) continue;
        double r = 0;
        for (std::uint32_t k = nodeAdjStart_[n]; k < nodeAdjStart_[n + 1]; ++k)
            r = std::max(r, sectionRadius(model_.sections[model_.members[nodeAdj_[k] >> 1].section]));
        radius_[n] = std::min(radius_[n], r);
        radiusFull_[n] = std::min(radiusFull_[n], r);
        // A pinned end alone on a free node (let go of its wall, or the wall gone) has nothing to turn against.
        // (On a support, the pin is the support's.)
        if (fixed_[n] == 0 && nodeAdjStart_[n + 1] - nodeAdjStart_[n] == 1) {
            const std::uint32_t a = nodeAdj_[nodeAdjStart_[n]];
            if (el_[a >> 1].pinned & ((a & 1u) ? 2 : 1)) unpinEnd(a >> 1, int(a & 1u));
        }
    }
    updateStability();
    topologyDirty_ = stabilityDirty_ = false;
}

void DynamicFrame::updatePanels() {
    for (std::size_t p = 0; p < panelEdges_.size(); ++p) {
        if (!panelActive_[p]) continue;
        bool edge[4];
        for (int k = 0; k < 4; ++k) {
            // Every member along the edge whole and still joined at the nodes it was built between (an end let go
            // is moved onto a node of its own).
            const auto& run = panelEdges_[p][k];
            edge[k] = !run.empty() && std::all_of(run.begin(), run.end(), [&](std::uint32_t mi) {
                return !state_[mi].failed && el_[mi].n0 == model_.members[mi].n0 && el_[mi].n1 == model_.members[mi].n1;
            });
        }
        // A slab spans one way between two opposite edges, or both ways.
        const bool across[2] = {edge[0] && edge[2], edge[1] && edge[3]};
        if (across[0] || across[1]) {
            // What it put on members no longer whole goes to the edges it still spans between, half to each. (Gone with
            // the member, as it was, a cut beam took a quarter of its slabs' weight off the building while they stayed.)
            double lost = 0;
            Eigen::Vector3d dir = Eigen::Vector3d::Zero();
            std::vector<EdgeLoad>& on = panelLoads_[p];
            for (std::size_t j = 0; j < on.size();) {
                const std::uint32_t mi = on[j].member;
                const bool gone = state_[mi].failed;
                if (!gone && el_[mi].n0 == model_.members[mi].n0 && el_[mi].n1 == model_.members[mi].n1) {
                    ++j;
                    continue;
                }
                const Eigen::Vector3d force = el_[mi].L0 * on[j].w;
                lost += force.norm(), dir += force;
                if (!gone) addLineLoad(mi, -on[j].w);  // (hanging from its other end; a failed one left with its load)
                on[j] = on.back();
                on.pop_back();
            }
            if (model_.panelBars > 0 || model_.panelDeck > 0) {
                std::uint8_t freeEdges = 0;
                for (int k = 0; k < 4; ++k)
                    if (!edge[k]) freeEdges |= std::uint8_t(1u << k);
                if (freeEdges) {
                    if (sagAt_[p] < 0) sagAt_[p] = std::int32_t(sagging_.size()), sagging_.emplace_back();
                    PanelSag& s = sagging_[std::size_t(sagAt_[p])];
                    s.panel = std::uint32_t(p), s.freeEdges = freeEdges;
                }
            }
            if (lost > 0) {
                const int first = across[0] ? 0 : 1;
                for (const int k : {first, first + 2}) {
                    double length = 0;
                    for (const std::uint32_t mi : panelEdges_[p][k]) length += el_[mi].L0;
                    const Eigen::Vector3d w = 0.5 / length * dir;
                    for (const std::uint32_t mi : panelEdges_[p][k]) {
                        addLineLoad(mi, w);
                        on.push_back({mi, std::uint8_t(k), w});
                    }
                }
            }
            continue;
        }
        panelActive_[p] = 0;
        for (const std::uint32_t mi : panelMembers_[p]) removeMember(mi, FailureMode::None, DynamicEvent::Kind::Removed);
        dropPanelLoad(p);
        for (const auto& run : panelEdges_[p])
            for (const std::uint32_t mi : run) {
                if (braced_[mi] == 0) continue;
                if (--braced_[mi] == 0 && !state_[mi].failed) setElementProperties(mi);
            }
    }
}

const DynamicFrame::PanelSag* DynamicFrame::panelSag(std::size_t p) const {
    return p < sagAt_.size() && sagAt_[p] >= 0 && panelActive_[p] ? &sagging_[std::size_t(sagAt_[p])] : nullptr;
}

void DynamicFrame::advanceSag(double dt) {
    // A slab that has lost an edge carries its load as a plastic plate: hinge lines (yield lines, as in Johansen's
    // method) at the edges it still bears on and, sagging, from the corners at its whole far edge (if that is left) to
    // the middle of the free one; rigid between them. The lowest load over the lines' layouts is what it carries. Past
    // that it goes down, one unknown, its free edge's middle; and if the slabs beyond both its supports hold it, the
    // steel running through stretches and it hangs (tensile membrane action). It only ever goes down (hinge lines take
    // no elastic spring back), stops where it hangs, and past kTear of its span is torn through and falls.
    constexpr double kTear = 0.07;      // of the span: its steel stretched 1 % along its length (an estimate: welded wire
                                        // and lapped bars strain a few per cent, but only at the cracks)
    constexpr double kSteelE = 205e9;   // Pa
    const double t = model_.panelThickness, g = model_.gravity.norm();
    // Moments per metre (N): bars and deck at yield, 0.75 and 0.65 of the thickness from the concrete's push.
    const double bars = 0.75 * t * model_.panelBars * model_.panelBarFy, deck = 0.65 * t * model_.panelDeck * model_.panelDeckFy;
    std::vector<std::uint32_t> torn;
    for (std::size_t i = 0; i < sagging_.size();) {
        PanelSag& s = sagging_[i];
        const std::size_t p = s.panel;
        if (!panelActive_[p]) {
            s = sagging_.back();
            sagAt_[s.panel] = std::int32_t(i);
            sagAt_[p] = -1;
            sagging_.pop_back();
            continue;
        }
        ++i;
        const auto& c = model_.panels[p];
        double down = 0;
        bool stands = true;
        for (const std::uint32_t n : c) down -= 0.25 * v_[n].z(), stands = stands && supported_[n];
        // Its supports falling, there is less for it to carry (averaged over 50 ms: they also ring).
        if (s.started) s.falling += dt / (0.05 + dt) * ((down - s.corners) / dt - s.falling);
        s.corners = down, s.started = true;
        if (!stands || g <= 0) {  // part of a piece that has come down: it lies on whatever that lies on
            s.speed = 0;
            continue;
        }
        const int k0 = (s.freeEdges & 5u) ? 1 : 0;  // it spans from edge k0 to edge k0 + 2
        const double a = 0.5 * ((x0_[c[(k0 + 2) % 4]] - x0_[c[(k0 + 1) % 4]]).norm() + (x0_[c[(k0 + 3) % 4]] - x0_[c[k0]]).norm());
        const double b = 0.5 * ((x0_[c[(k0 + 1) % 4]] - x0_[c[k0]]).norm() + (x0_[c[(k0 + 3) % 4]] - x0_[c[(k0 + 2) % 4]]).norm());
        double force = 0;
        for (const EdgeLoad& l : panelLoads_[p]) force += l.w.norm() * el_[l.member].L0;
        const double q = force / (a * b), mu = q / g;
        auto beyond = [&](int k) {  // whether another slab goes on over edge k
            const auto& run = panelEdges_[p][std::size_t(k)];
            return !run.empty() && std::all_of(run.begin(), run.end(), [&](std::uint32_t mi) { return braced_[mi] > 1; });
        };
        const bool on0 = beyond(k0), on1 = beyond(k0 + 2);
        s.hangs = on0 && on1;
        // Steel along the span (the deck's ribs run along the panel's first edge: from edge 3 to edge 1).
        const double sag = bars + (k0 == 1 ? deck : 0.0), across = bars + (k0 == 1 ? 0.0 : deck);
        const double inner = 4 * b / a * sag + 2 * b / a * bars * (double(on0) + double(on1));
        const std::uint8_t others = std::uint8_t(5u << (1 - k0));
        const bool both = (s.freeEdges & others) == others;
        double y = 0, volume = 0.5 * a * b, bend = inner;  // y: how far the back region reaches from the whole far edge
        if (!both) {
            const int far = (s.freeEdges & (1u << (1 - k0))) ? 3 - k0 : 1 - k0;
            const double turn = across + (beyond(far) ? bars : 0.0);
            double best = std::numeric_limits<double>::infinity();
            for (int j = 4; j <= 20; ++j) {
                const double yj = 0.05 * j * b, work = inner + turn * a / yj, v = a * yj / 3 + 0.5 * a * (b - yj);
                if (work / v < best) best = work / v, y = yj, volume = v, bend = work;
            }
        }
        s.load = q, s.holds = bend / volume, s.reach = y;
        const double mass = mu * (a * y / 6 + a * (b - y) / 3);  // the mass, by the square of its share of the sag
        double hold = bend;
        if (s.hangs) {
            const double strain = 2 * (s.depth / a) * (s.depth / a);
            const double pull = model_.panelBars * std::min(kSteelE * strain, model_.panelBarFy) +
                                (k0 == 1 ? model_.panelDeck * std::min(kSteelE * strain, model_.panelDeckFy) : 0.0);
            hold += pull * 4 * s.depth / a * (y / 3 + b - y);
        }
        const double push = std::max(0.0, q * (1 - s.falling / g)) * volume;
        if (mass <= 0) continue;
        s.speed = std::max(0.0, s.speed + dt * (push - hold) / mass);
        s.depth += dt * s.speed;
        if (s.speed > settings_.restSpeed) quietTime_ = 0;
        if (s.depth > kTear * a) torn.push_back(std::uint32_t(p));
    }
    for (const std::uint32_t p : torn) breakPanel(p);
}

void DynamicFrame::breakSqueezedSlabs(double dt) {
    // A slab spans while two opposite edges are whole, but the beams there can still close up in a collapse. Once a side or
    // a diagonal between its corners is down to 60 % of what was built, it has folded far past what its steel can turn
    // through, and falls. Kept until its edges broke, a 9 m slab was squeezed to 0.4 m between two beams, and its plate, as
    // drawn and as debris meets it, spun with what direction was left: its edge swept at up to 645 m/s and threw what it
    // hit. (Not at a few per cent, nor for a slab pulled longer: with those at 5 %, the steel tower cut on one side ended in
    // a pile 7-15 m high instead of 4, which took up to two minutes to settle.)
    constexpr double kLeast = 0.6, kEvery = 1.0 / 120;
    if ((shapeTime_ += dt) < kEvery) return;
    shapeTime_ = 0;
    for (std::size_t p = 0; p < panelActive_.size(); ++p) {
        if (!panelActive_[p]) continue;
        const auto& c = model_.panels[p];
        if (nodeAsleep(c[0]) && nodeAsleep(c[1]) && nodeAsleep(c[2]) && nodeAsleep(c[3])) continue;
        bool folded = false;
        for (int j = 1; j < 4 && !folded; ++j)
            for (int i = 0; i < j && !folded; ++i)
                folded = (x_[c[j]] - x_[c[i]]).squaredNorm() < kLeast * kLeast * (x0_[c[j]] - x0_[c[i]]).squaredNorm();
        if (folded) breakPanel(p);
    }
}

void DynamicFrame::dropPanelLoad(std::size_t p) {
    // The slab falls (it becomes debris): its floor load and mass leave the members it bore on.
    for (const EdgeLoad& l : panelLoads_[p])
        if (!state_[l.member].failed) addLineLoad(l.member, -l.w);
    panelLoads_[p].clear();
}

void DynamicFrame::addLineLoad(std::uint32_t i, const Eigen::Vector3d& dw) {
    const double g = model_.gravity.norm();
    const double dm = g > 0 ? dw.dot(model_.gravity / g) / g : 0.0;
    Element& e = el_[i];
    wakeNode(e.n0);
    wakeNode(e.n1);
    e.wDist += dw;
    lineMass_[i] = std::max(0.0, lineMass_[i] + dm);
    const double half = 0.5 * dm * e.L0;
    for (std::uint32_t n : {e.n0, e.n1}) {
        m_[n] = std::max(0.0, m_[n] + half);
        physicalJ_[n] = std::max(0.0, physicalJ_[n] + half * e.L0 * e.L0 / 12.0);
        fext_[n] += 0.5 * e.L0 * dw;
    }
    stabilityDirty_ = true;
}

void DynamicFrame::updateStability() {
    const std::size_t nN = x_.size();
    // Which nodes still connect to a support? Pieces that don't are falling free: they get no mass
    // damping (which stands for structural damping and would act like air drag on debris).
    {
        std::vector<std::uint32_t> parent(nN);
        for (std::uint32_t n = 0; n < nN; ++n) parent[n] = n;
        auto find = [&parent](std::uint32_t a) {
            while (parent[a] != a) a = parent[a] = parent[parent[a]];
            return a;
        };
        for (std::size_t i = 0; i < el_.size(); ++i)
            if (!state_[i].failed) parent[find(el_[i].n0)] = find(el_[i].n1);
        std::vector<std::uint8_t> rootHeld(nN, 0);
        for (std::uint32_t n = 0; n < nN; ++n)
            if (fixed_[n]) rootHeld[find(n)] = 1;
        supported_.resize(nN);
        piece_.resize(nN);
        for (std::uint32_t n = 0; n < nN; ++n) {
            piece_[n] = find(n);
            supported_[n] = rootHeld[piece_[n]];
        }
    }
    std::vector<double> kt(nN, 0.0), kr(nN, 0.0);
    for (std::size_t i = 0; i < el_.size(); ++i) {
        if (state_[i].failed) continue;
        const Element& e = el_[i];
        const double L = e.L0;
        // Gershgorin row sums of the element stiffness: translation and rotation rows (per bending plane, with
        // shear deformation where the section has it). Pinned at both ends, a member doesn't bend: only its
        // stretching and twist count.
        const double EIy = e.EIy / (1 + e.phiY), EIz = e.EIz / (1 + e.phiZ);
        const bool truss = e.pinned == 3;
        const double t = 2.0 * e.EA / L + (truss ? 0.0 : 24.0 * std::max(EIy, EIz) / (L * L * L));
        const double rr =
            (truss ? 0.0 : std::max((4 + e.phiY + std::abs(2 - e.phiY)) * EIy, (4 + e.phiZ + std::abs(2 - e.phiZ)) * EIz) / L) +
            2.0 * e.GJ / L;
        kt[e.n0] += t; kt[e.n1] += t;
        kr[e.n0] += rr; kr[e.n1] += rr;
    }
    // (The first time: the frame as built, whose step mass scaling holds, and its mass.)
    if (targetW2_ <= 0) {
        for (std::size_t n = 0; n < nN; ++n) {
            builtMass_ += m_[n];
            if (m_[n] > 0 && fixed_[n] != kFixAll) targetW2_ = std::max(targetW2_, kt[n] / m_[n]);
        }
    }
    scaleMass_.resize(nN, 0.0);
    scaleMassTotal_ = 0;
    // What a node needs for the frame to step as built (at most massScaling times its mass), and all of them: only
    // if that is within the budget (a few light nodes) is anything scaled.
    double T = targetW2_;
    auto scaleFor = [&](std::size_t n) { return std::clamp(kt[n] / T - m_[n], 0.0, settings_.massScaling * m_[n]); };
    if (settings_.massScaling > 0 && T > 0) {
        double needed = 0;
        for (std::size_t n = 0; n < nN; ++n)
            if (m_[n] > 0 && fixed_[n] != kFixAll) needed += scaleFor(n);
        if (needed > settings_.massScalingBudget * builtMass_) T = std::numeric_limits<double>::infinity();
    } else {
        T = std::numeric_limits<double>::infinity();
    }
    double w2 = 0;
    stepLimitNode_ = 0;
    for (std::size_t n = 0; n < nN; ++n) {
        if (m_[n] <= 0 || fixed_[n] == kFixAll) {
            scaleMass_[n] = 0;
            continue;
        }
        const double s = std::isfinite(T) ? scaleFor(n) : 0.0;
        // (Its weight changes with it: a sleeping node feels that.)
        if (std::abs(s - scaleMass_[n]) > 0.02 * (m_[n] + scaleMass_[n])) wakeNode(std::uint32_t(n));
        scaleMass_[n] = s;
        scaleMassTotal_ += s;
        const double wn = kt[n] / (m_[n] + s);
        if (wn > w2) w2 = wn, stepLimitNode_ = std::uint32_t(n);
    }
    wMax_ = std::sqrt(std::max(w2, 1e-12));
    // Rotary inertia scaling: no node may rotate faster than the fastest stretching mode.
    J_.resize(nN);
    for (std::size_t n = 0; n < nN; ++n) J_[n] = std::max(physicalJ_[n], kr[n] / (wMax_ * wMax_));
    const double z = settings_.stiffnessDamping;
    stableDt_ = settings_.stepSafety * (2.0 / wMax_) * (std::sqrt(1.0 + z * z) - z);
    beta_ = 2.0 * z / wMax_;

    // Symplectic Euler on x'' = -w2 x - c x' is stable while dt^2 w2 + 2 dt c <= 4. The members take part of
    // that; contact gets 90 % of what is left at each node: a stiffness m wc^2 with damping 2 zeta m wc, and
    // friction that stops at most a share of the sliding speed each step (it acts like a damper).
    const double dt = stableDt_, zc = settings_.contactDamping;
    contactW_.resize(nN);
    slideStop_.resize(nN);
    for (std::size_t n = 0; n < nN; ++n) {
        if (m_[n] <= 0) {
            contactW_[n] = slideStop_[n] = 0;
            continue;
        }
        const double wt = kt[n] / (m_[n] + scaleMass_[n]);  // squared frequency
        const double cm = settings_.massDamping + settings_.debrisDamping;  // (at most, debris and all)
        const double margin = std::max(0.05, 0.9 * (4.0 - dt * dt * wt - 2.0 * dt * (beta_ * wt + cm)));
        const double y = -2.0 * zc + std::sqrt(4.0 * zc * zc + margin);  // y^2 + 4 zeta y = margin
        contactW_[n] = std::min(y / dt, 0.5 * wMax_);
        slideStop_[n] = std::clamp(0.5 * margin, 0.02, 0.5);
    }
}

void DynamicFrame::startFromStatic(const SolveResult& r) {
    const std::size_t count =
        std::min<std::size_t>(x_.size(), static_cast<std::size_t>(r.nodeDisplacement.size() / 6));
    for (std::size_t n = 0; n < count; ++n) {
        x_[n] = x0_[n] + r.nodeDisplacement.segment<3>(6 * static_cast<Eigen::Index>(n));
        q_[n] = fromRotationVector(r.nodeDisplacement.segment<3>(6 * static_cast<Eigen::Index>(n) + 3));
        v_[n].setZero();
        w_[n].setZero();
    }
    wake();
}

double DynamicFrame::kineticEnergy() const {
    double k = 0;
    for (std::size_t n = 0; n < x_.size(); ++n)
        k += 0.5 * m_[n] * v_[n].squaredNorm() + 0.5 * J_[n] * w_[n].squaredNorm();
    return k;
}

double DynamicFrame::totalMass() const {
    double s = 0;
    for (double m : m_) s += m;
    return s;
}

void DynamicFrame::memberFrame(std::uint32_t i, Eigen::Vector3d& a, Eigen::Vector3d& b,
                               Eigen::Matrix3d& axes) const {
    const Element& e = el_[i];
    a = x_[e.n0];
    b = x_[e.n1];
    const Eigen::Matrix3d t1 = q_[e.n0].toRotationMatrix() * e.E0;
    const Eigen::Matrix3d t2 = q_[e.n1].toRotationMatrix() * e.E0;
    const Eigen::Vector3d d = b - a;
    const double l = d.norm();
    const Eigen::Vector3d e1 = l > 1e-9 ? Eigen::Vector3d(d / l) : Eigen::Vector3d(t1.col(0));
    axes = elementAxes(e, t1, t2, e1);
}

Eigen::Matrix3d DynamicFrame::elementAxes(const Element& e, const Eigen::Matrix3d& t1, const Eigen::Matrix3d& t2,
                                          const Eigen::Vector3d& e1) const {
    // The section's orientation comes from the ends that hold it: a pinned end's node may turn freely, and
    // mustn't steer the member.
    const Eigen::Vector3d up = e.pinned == 1   ? Eigen::Vector3d(t2.col(1))
                               : e.pinned == 2 ? Eigen::Vector3d(t1.col(1))
                                               : Eigen::Vector3d(0.5 * (t1.col(1) + t2.col(1)));
    Eigen::Vector3d e3 = e1.cross(up);
    if (e3.squaredNorm() < 1e-12) e3 = e1.cross((e.pinned == 1 ? t2 : t1).col(2)).cross(e1);
    e3.normalize();
    Eigen::Matrix3d E;
    E.col(0) = e1;
    E.col(1) = e3.cross(e1);
    E.col(2) = e3;
    return E;
}

namespace {
// The twist about x of a rotation (in the member's axes), from its swing-twist split: it doesn't change however
// far the rotation swings about the other axes, short of half a turn.
double twistAngle(const Eigen::Matrix3d& r) {
    Eigen::Quaterniond q(r);
    if (q.w() < 0) q.coeffs() = -q.coeffs();
    return 2.0 * std::atan2(q.x(), q.w());
}
}  // namespace

void DynamicFrame::unpinEnd(std::uint32_t i, int end) {
    Element& e = el_[i];
    const std::uint8_t bit = end == 0 ? 1 : 2;
    if (!(e.pinned & bit)) return;
    wakeNode(e.n0);
    wakeNode(e.n1);
    const Eigen::Matrix3d t1 = q_[e.n0].toRotationMatrix() * e.E0;
    const Eigen::Matrix3d t2 = q_[e.n1].toRotationMatrix() * e.E0;
    const Eigen::Vector3d d = x_[e.n1] - x_[e.n0];
    const double l = std::max(d.norm(), 1e-6);
    const Eigen::Vector3d e1 = d / l;
    const Eigen::Matrix3d E = elementAxes(e, t1, t2, e1);
    const Eigen::Matrix3d rThis = E.transpose() * (end == 0 ? t1 : t2), rOther = E.transpose() * (end == 0 ? t2 : t1);
    const bool otherPinned = (e.pinned & (end == 0 ? 2 : 1)) != 0;
    const Eigen::Vector3d thOther = rotationVector(rOther);
    const HingeState& hOther = state_[i].hinge[1 - end];
    // Fixed-end moments of the load (as in elementForces), this end and the other.
    const double L = e.L0;
    const Eigen::Vector3d wl = E.transpose() * e.wDist;
    const double qz[2] = {wl.y() * L * L / 12.0, -wl.y() * L * L / 12.0};
    const double qy[2] = {-wl.z() * L * L / 12.0, wl.z() * L * L / 12.0};
    // The end rotation at which this end's moment is the load's fixed-end moment (member end moment zero), with
    // the other end as it is: from m = EI/L (A a + B a_other) = q, or with the other end pinned too,
    // m = B/A q_other + (A - B^2/A) EI/L a = q.
    auto target = [&](double EI, double phi, double qThis, double qOther, double aOther) {
        const double A = (4 + phi) / (1 + phi), B = (2 - phi) / (1 + phi);
        if (EI <= 0) return 0.0;
        return otherPinned ? (qThis - B / A * qOther) * L / (EI * (A - B * B / A)) : (qThis * L / EI - B * aOther) / A;
    };
    const Eigen::Vector3d th(twistAngle(rThis),
                             target(e.EIy, e.phiY, qy[end], qy[1 - end], thOther.y() - hOther.y),
                             target(e.EIz, e.phiZ, qz[end], qz[1 - end], thOther.z() - hOther.z));
    const std::uint32_t n = end == 0 ? e.n0 : e.n1;
    const Eigen::Matrix3d t = E * fromRotationVector(th).toRotationMatrix();
    q_[n] = Eigen::Quaterniond(t * e.E0.transpose()).normalized();
    // It turns with the member's chord, keeping its own twist rate.
    w_[n] = e1.cross(v_[e.n1] - v_[e.n0]) / l + e1 * e1.dot(w_[n]);
    e.pinned &= static_cast<std::uint8_t>(~bit);
    e.hasPrev = false;  // the deformation jumped: no damping from the jump
}

void DynamicFrame::setNodeForce(std::uint32_t node, const Eigen::Vector3d& f) {
    // A frame at rest wakes only once the force has moved away from the one it came to rest under by more than
    // 1 N and 2 % of the node's weight: debris settling on a floor shares its weight a little differently
    // every step, and small changes going back and forth mustn't keep the frame (and the debris) awake.
    // A sleeping node keeps the force it fell asleep under until it changes by as much (debris on it shares its
    // weight a little differently every step); past that, it weighs the new one with the rest of its forces.
    if (asleep_[node] && (f - fuser_[node]).norm() <= std::max(1.0, 0.02 * m_[node] * 9.81)) return;
    fuser_[node] = f;
    const bool big = (f - fwake_[node]).norm() > std::max(1.0, 0.02 * m_[node] * 9.81);
    if (big || !atRest()) fwake_[node] = f;  // moving, the frame follows every change anyway
    if (big) {
        ++wakeStats_.force;
        wake();
    }
}

void DynamicFrame::setMemberRemaining(std::uint32_t i, double remaining) {
    if (state_[i].failed) return;
    if (remaining <= 1e-3) {
        breakMember(i, FailureMode::None);
        return;
    }
    state_[i].remaining = std::min(remaining, 1.0);
    setElementProperties(i);
    stabilityDirty_ = true;
    wake();
}

void DynamicFrame::setMemberFire(std::uint32_t i, double strength, double compression, double stiffness,
                                 double thermalStrain) {
    DynamicMemberState& st = state_[i];
    if (st.failed) return;
    // None left would leave a mechanism with no stiffness, and a buckling load of 0 to divide by.
    auto share = [](double v) { return std::clamp(v, 1e-3, 1.0); };
    strength = share(strength), compression = share(compression), stiffness = share(stiffness);
    auto moved = [](double now, double was) { return std::abs(now - was) > 0.01 * was; };
    if (!moved(strength, st.fireStrength) && !moved(compression, st.fireCompression) &&
        !moved(stiffness, st.fireStiffness) && std::abs(thermalStrain - st.thermalStrain) <= 1e-5)
        return;
    st.fireStrength = strength, st.fireCompression = compression, st.fireStiffness = stiffness;
    st.thermalStrain = thermalStrain;
    setElementProperties(i);
    stabilityDirty_ = true;
    wake();
}

std::uint32_t DynamicFrame::addNodeCopy(std::uint32_t from) {
    const std::uint32_t nn = static_cast<std::uint32_t>(x_.size());
    x0_.push_back(x0_[from]);
    x_.push_back(x_[from]);
    v_.push_back(v_[from]);
    w_.push_back(w_[from]);
    q_.push_back(q_[from]);
    fext_.push_back(Eigen::Vector3d::Zero());
    fuser_.push_back(Eigen::Vector3d::Zero());
    fwake_.push_back(Eigen::Vector3d::Zero());
    addedMass_.push_back(0.0);
    addedTarget_.push_back(0.0);
    addedAverage_.push_back(0.0);
    massWake_.push_back(0.0);
    shareLo_.push_back(0.0);
    shareHi_.push_back(std::numeric_limits<double>::infinity());
    shareSideAt_.push_back(0.0);
    shareSideX_.push_back(x_.back());
    rawTarget_.push_back(0.0);
    shareSide_.push_back(0);
    restPendingMark_.push_back(0);
    fcontact_.push_back(Eigen::Vector3d::Zero());
    m_.push_back(0.0);
    scaleMass_.push_back(0.0);
    J_.push_back(0.0);
    physicalJ_.push_back(0.0);
    radius_.push_back(0.05);
    fixed_.push_back(0);
    supported_.push_back(1);
    piece_.push_back(static_cast<std::uint32_t>(piece_.size()));
    touching_.push_back(0);
    panelCorner_.push_back(0);
    origin_.push_back(origin_[from]);
    through_.push_back(through_[from]);
    on_.push_back(on_[from]);
    contactTriangle_.push_back(kNone);
    radiusFull_.push_back(0.05);
    stickTriangle_.push_back(kNone);
    stickW_.push_back({0.0, 0.0, 0.0});
    hasContact_.push_back(0);
    crush_.push_back(crush_[from]);
    approach_.push_back(approach_[from]);
    approachGround_.push_back(approachGround_[from]);
    asleep_.push_back(0);
    patience_.push_back(1.f);
    layAt_.push_back(x_.back());
    quiet_.push_back(0.0f);
    imbalance_.push_back(0.0f);
    sleptAt_.push_back(0.0f);
    wakeNode(from);  // what's left on it changes
    contact_.emplace_back();
    return nn;
}

void DynamicFrame::releaseEnd(std::uint32_t i, int end, FailureMode why) {
    DynamicMemberState& st = state_[i];
    if (st.failed || st.released[end]) return;
    Element& e = el_[i];
    const std::uint32_t n = end == 0 ? e.n0 : e.n1;
    // The end needs a node of its own unless it's the only member there (and the node is free).
    bool shared = fixed_[n] != 0;
    // (The adjacency is rebuilt after the step, so check that the other member still uses this node.)
    for (std::uint32_t s = nodeAdjStart_[n]; s < nodeAdjStart_[n + 1] && !shared; ++s) {
        const std::uint32_t other = nodeAdj_[s] >> 1;
        if (other != i && !state_[other].failed && (el_[other].n0 == n || el_[other].n1 == n)) shared = true;
    }
    st.released[end] = true;
    wakeNode(e.n0);
    wakeNode(e.n1);
    if (st.released[1 - end])
        st.looseRotation = std::max(std::hypot(st.hinge[0].y, st.hinge[0].z), std::hypot(st.hinge[1].y, st.hinge[1].z));
    if (st.failure == FailureMode::None) st.failure = why;
    if (shared) {
        const std::uint32_t nn = addNodeCopy(n);
        const double half = 0.5 * lineMass_[i] * e.L0, jj = half * e.L0 * e.L0 / 12.0;
        m_[n] = std::max(0.0, m_[n] - half);
        m_[nn] = half;
        physicalJ_[n] = std::max(0.0, physicalJ_[n] - jj);
        physicalJ_[nn] = jj;
        fext_[n] -= 0.5 * e.L0 * e.wDist;
        fext_[nn] = 0.5 * e.L0 * e.wDist;
        const double r = sectionRadius(model_.sections[model_.members[i].section]);
        // An end let go at ground level lies on the ground; don't push it out of the ground.
        radius_[nn] = std::clamp(x_[nn].z() - settings_.groundZ, 0.0, r);
        radiusFull_[nn] = r;
        (end == 0 ? e.n0 : e.n1) = nn;
        topologyDirty_ = true;
    }
    events_.push_back({time_, i, DynamicEvent::Kind::Released, why, end});
    stabilityDirty_ = true;
    wake();
}

void DynamicFrame::breakMember(std::uint32_t i, FailureMode why) { removeMember(i, why, DynamicEvent::Kind::Removed); }

void DynamicFrame::detachLoosePieces() {
    // Pieces (by their root node) with exactly one member, not held by a support.
    const std::size_t nN = x_.size();
    std::vector<std::uint32_t> count(nN, 0);
    for (std::size_t i = 0; i < el_.size(); ++i)
        if (!state_[i].failed) ++count[piece_[el_[i].n0]];
    bool any = false;
    for (std::uint32_t i = 0; i < el_.size(); ++i) {
        if (state_[i].failed) continue;
        const std::uint32_t n = el_[i].n0;
        if (supported_[n] || count[piece_[n]] != 1) continue;
        removeMember(i, FailureMode::None, DynamicEvent::Kind::Detached);
        any = true;
    }
    if (any) rebuildTopology();
}

void DynamicFrame::removeMember(std::uint32_t i, FailureMode why, DynamicEvent::Kind kind) {
    if (state_[i].failed) return;
    state_[i].failed = true;
    if (state_[i].failure == FailureMode::None) state_[i].failure = why;
    const Element& e = el_[i];
    wakeNode(e.n0);
    wakeNode(e.n1);
    // The broken member leaves the frame with its mass and its load (it becomes debris).
    const double half = 0.5 * lineMass_[i] * e.L0;
    for (std::uint32_t n : {e.n0, e.n1}) {
        m_[n] = std::max(0.0, m_[n] - half);
        physicalJ_[n] = std::max(0.0, physicalJ_[n] - half * e.L0 * e.L0 / 12.0);
        fext_[n] -= 0.5 * e.L0 * e.wDist;
    }
    DynamicEvent ev{time_, i, kind, why, -1};
    ev.velocity[0] = v_[e.n0];
    ev.velocity[1] = v_[e.n1];
    events_.push_back(ev);
    topologyDirty_ = true;
    wake();
}

namespace {
// The point of segment a-b nearest p, as a share t along it.
double nearestAlong(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& p) {
    const Eigen::Vector3d d = b - a;
    const double l2 = d.squaredNorm();
    return l2 > 1e-12 ? std::clamp((p - a).dot(d) / l2, 0.0, 1.0) : 0.0;
}
}  // namespace

void DynamicFrame::membersNear(const Eigen::Vector3d& p, double r,
                               std::vector<std::pair<std::uint32_t, double>>& out) const {
    out.clear();
    for (std::uint32_t i = 0; i < el_.size(); ++i) {
        if (state_[i].failed || model_.members[i].panel >= 0) continue;  // (a slab's own: the slab is what's near)
        const Element& e = el_[i];
        const Eigen::Vector3d a = x_[e.n0], b = x_[e.n1];
        const double t = nearestAlong(a, b, p);
        const Section& s = model_.sections[model_.members[i].section];
        const double d = std::max(0.0, (a + t * (b - a) - p).norm() - 0.5 * std::min(s.depth, s.width));
        if (d <= r) out.push_back({i, d});
    }
}

double DynamicFrame::applyBlast(const Eigen::Vector3d& at, double kgTnt) {
    using namespace dc::physics;
    if (kgTnt <= 0) return 0;
    const double reach = blastReach(kgTnt);
    std::vector<Eigen::Vector3d> give(x_.size(), Eigen::Vector3d::Zero());
    // Members: sampled every 25 cm or so along their length; each piece shows its section's outline to the blast.
    // (A slab's own members are the slab, pushed below.)
    for (std::uint32_t i = 0; i < el_.size(); ++i) {
        if (state_[i].failed || model_.members[i].panel >= 0) continue;
        const Element& e = el_[i];
        Eigen::Vector3d a, b;
        Eigen::Matrix3d axes;
        memberFrame(i, a, b, axes);
        const double t0 = nearestAlong(a, b, at);
        if ((a + t0 * (b - a) - at).norm() > reach) continue;
        const Section& s = model_.sections[model_.members[i].section];
        const double l = (b - a).norm();
        const int k = std::clamp(int(std::ceil(l / 0.25)), 2, 48);
        for (int j = 0; j < k; ++j) {
            const double t = (j + 0.5) / k;
            const Eigen::Vector3d p = a + t * (b - a);
            const Eigen::Vector3d off = p - at;
            const double r = off.norm();
            if (r > reach || r < 1e-9) continue;
            const Eigen::Vector3d dir = off / r;
            // Faces across the depth (normal y) are as wide as the section; faces across the width as deep.
            const double area = (l / k) * (std::abs(dir.dot(axes.col(1))) * s.width + std::abs(dir.dot(axes.col(2))) * s.depth);
            const Eigen::Vector3d j_ = blastFaceImpulse(r, kgTnt) * area * dir;
            give[e.n0] += (1.0 - t) * j_;
            give[e.n1] += t * j_;
        }
    }
    // Slabs: 4 x 4 points over each, pushed along its normal.
    for (std::size_t p = 0; p < model_.panels.size(); ++p) {
        if (!panelActive_[p]) continue;
        const auto& c = model_.panels[p];
        const Eigen::Vector3d c0 = x_[c[0]], c1 = x_[c[1]], c2 = x_[c[2]], c3 = x_[c[3]];
        const Eigen::Vector3d mid = 0.25 * (c0 + c1 + c2 + c3);
        const double span = std::max((c2 - c0).norm(), (c3 - c1).norm());
        if ((mid - at).norm() > reach + span) continue;
        Eigen::Vector3d n = (c2 - c0).cross(c3 - c1);
        const double area = 0.5 * n.norm();
        if (area < 1e-6) continue;
        n.normalize();
        for (int u = 0; u < 4; ++u)
            for (int v = 0; v < 4; ++v) {
                const double su = (u + 0.5) / 4, sv = (v + 0.5) / 4;
                const double w[4] = {(1 - su) * (1 - sv), su * (1 - sv), su * sv, (1 - su) * sv};
                const Eigen::Vector3d q = w[0] * c0 + w[1] * c1 + w[2] * c2 + w[3] * c3;
                const Eigen::Vector3d off = q - at;
                const double r = off.norm();
                if (r > reach || r < 1e-9) continue;
                const double cosine = n.dot(off / r);
                const Eigen::Vector3d j_ = blastFaceImpulse(r, kgTnt) * (area / 16.0) * cosine * n;
                for (int m = 0; m < 4; ++m) give[c[m]] += w[m] * j_;
            }
    }
    double total = 0;
    for (std::uint32_t n = 0; n < give.size(); ++n)
        if (give[n].squaredNorm() > 0) {
            total += give[n].norm();
            applyImpulse(n, give[n]);
        }
    return total;
}

void DynamicFrame::setNodeAddedMass(std::uint32_t node, double kg) {
    kg = std::max(0.0, kg);
    // A node that isn't stepped (held fixed, or gone from the frame with its last member) takes it at once: it
    // moves nothing. (Gone, the walk-up's beam ends kept the 1.7 t that had lain on them, averaged towards none
    // only while the frame was at rest; each 2 % of it woke the frame for a second, for minutes.)
    if (!stepped(node)) {
        addedTarget_[node] = addedAverage_[node] = addedMass_[node] = massWake_[node] = rawTarget_[node] = kg;
        unbalance(node);
        shareSide_[node] = 0;
        return;
    }
    // (2 % of what it carries, debris and all: a light beam end under a pile carries ten times its own mass, and
    // the pile's share on it shifts by more than 2 % of the beam end alone every step.)
    const double limit = std::max(1.0, 0.02 * (m_[node] + addedMass_[node]));
    if (asleep_[node]) {
        // Held in balance (balanceShare), it keeps that share while the debris world's share stays as it was.
        const double change = std::max(1.0, patience(node) * limit);
        const bool same = std::abs(kg - rawTarget_[node]) <= change;
        if (debrisChange(node, addedMass_[node], same ? heldShare(node, kg) : kg) <= change) {
            addedTarget_[node] = addedAverage_[node] = addedMass_[node];  // as for forces: held as it fell asleep with
            return;
        }
        if (!same) unbalance(node);
        const double rel = std::abs(kg - addedMass_[node]) / (m_[node] + addedMass_[node]);
        ++nodeWakes_.massBins[rel < 0.05 ? 0 : rel < 0.2 ? 1 : rel < 1 ? 2 : 3];
        if (massWatch_.size() < 4096) massWatch_.push_back({node, addedMass_[node], time_ + 0.5});
    } else {
        balanceShare(node, kg, limit);
    }
    rawTarget_[node] = kg;
    addedTarget_[node] = heldShare(node, kg);  // the node takes it up as it steps (moveNodes)
    if (settings_.addedMassAverage <= 0) addedAverage_[node] = addedTarget_[node];
    if (settings_.addedMassTime <= 0) addedMass_[node] = addedAverage_[node];
    // A frame at rest isn't stepped: idle() averages it as a step would, and wakes the frame once the average has
    // moved 2 % of what the node carries (and 1 kg) from what it came to rest with. (Woken by the share itself, the
    // walk-up's frame never rested after its long cut: its pile's share on 90 nodes swung 2-5 % about 50 times a
    // second, nearly all of it back within 0.5 s, for minutes after the pieces had stopped.)
    if (atRest() && !restPendingMark_[node]) restPendingMark_[node] = 1, restPending_.push_back(node);
}

void DynamicFrame::balanceShare(std::uint32_t n, double kg, double limit) {
    // A piece lying on a node and on something else, across a gap the node moves through as its load changes (a long
    // beam's free end just under the edge of a slab piece lying on rubble), bears on the node as it comes up into
    // the piece and lets go of it as it sags away. Given all of the piece's share or none, and taking it up over
    // addedMassTime, the node was heavier on its way down than up, and swung for minutes: in the notch's pile a 9 m
    // beam's free end went 2 cm either way under a share that flipped between 0 and 977 kg. Touching, it holds up
    // as much as it balances. So a slow node whose share turns from more than it carries to less and back within
    // kBalanceTime keeps between what it carried at the last two turns; each turn narrows that, and it settles.
    //
    // Part of nothing that stands, it swings wider and slower: a felled column lying across a block in the notch's
    // pile rocked 30-70 cm every 5-10 s at up to 1.2 m/s, its light end rising through 17 t before it felt it, in 5 of
    // 28 runs for good. So there it may take longer and move faster, as long as it comes back to where it was.
    const bool loose = !supported_[n];
    const double kBalanceSpeed = loose ? 2.0 : 0.2;  // m/s: faster, it is falling, and what lands on it is real
    const double kBalanceTime = loose ? 12.0 : 5.0;  // s
    constexpr double kSwing = 1.0;                   // m from its last turn: further, it has fallen or been moved
    const bool away = loose && shareSide_[n] != 0 && (x_[n] - shareSideX_[n]).squaredNorm() > kSwing * kSwing;
    if (away || v_[n].squaredNorm() > kBalanceSpeed * kBalanceSpeed) {
        unbalance(n);
        shareSide_[n] = 0;
        return;
    }
    const double s = addedMass_[n];
    const std::int8_t side = kg > s + limit ? 1 : kg < s - limit ? -1 : 0;
    if (side == 0) return;
    if (side == shareSide_[n]) {
        // On one side this long, it isn't in balance any more: the piece came to rest on it, or went.
        if (time_ - shareSideAt_[n] > kBalanceTime) unbalance(n);
        return;
    }
    if (shareSide_[n] != 0 && time_ - shareSideAt_[n] <= kBalanceTime) {
        if (side > 0) shareLo_[n] = std::min(std::max(shareLo_[n], s), shareHi_[n]);
        else shareHi_[n] = std::max(std::min(shareHi_[n], s), shareLo_[n]);
    }
    shareSide_[n] = side;
    shareSideAt_[n] = time_;
    shareSideX_[n] = x_[n];
}

void DynamicFrame::idle(double seconds) {
    if (!atRest() || seconds <= 0) return;
    for (std::size_t i = 0; i < restPending_.size();) {
        const std::uint32_t n = restPending_[i];
        if (!stepped(n)) addedAverage_[n] = addedMass_[n] = massWake_[n] = addedTarget_[n];  // (gone since)
        if (settings_.addedMassAverage > 0) {
            const double gap = addedTarget_[n] - addedAverage_[n];
            addedAverage_[n] += seconds / (settings_.addedMassAverage + seconds) * gap;
            if (std::abs(gap) <= std::max(0.1, 1e-3 * (m_[n] + addedTarget_[n]))) addedAverage_[n] = addedTarget_[n];
        }
        if (debrisChange(n, massWake_[n], addedAverage_[n]) > std::max(1.0, 0.02 * patience(n) * (m_[n] + massWake_[n]))) {
            ++wakeStats_.mass;
            wakeStats_.massNode = n;
            wakeStats_.massRested = massWake_[n];
            wakeStats_.massAverage = addedAverage_[n];
            wakeStats_.massTarget = addedTarget_[n];
            wake();  // stepping, the nodes take it up (moveNodes); takeUpDebris starts the list again at rest
            return;
        }
        if (addedAverage_[n] == addedTarget_[n]) {
            restPendingMark_[n] = 0;
            restPending_[i] = restPending_.back();
            restPending_.pop_back();
        } else {
            ++i;
        }
    }
}

namespace {
std::uint64_t rubbleKeyOf(long x, long y, long z) {
    auto c = [](long v) { return std::uint64_t(v + (1L << 20)) & 0x1FFFFFu; };
    return (c(x) << 42) | (c(y) << 21) | c(z);
}
}  // namespace

std::uint64_t DynamicFrame::rubbleKey(const Eigen::Vector3d& p) {
    return rubbleKeyOf(long(std::floor(p.x() / kRubbleCell)), long(std::floor(p.y() / kRubbleCell)),
                       long(std::floor(p.z() / kRubbleCell)));
}

void DynamicFrame::rubbleCells(const RubbleBox& b, std::uint32_t id, bool add) {
    const Eigen::Vector3d ext = b.axes.cwiseAbs() * b.half + Eigen::Vector3d::Constant(rubbleReach_);
    const Eigen::Vector3d lo = (b.centre - ext) / kRubbleCell, hi = (b.centre + ext) / kRubbleCell;
    const long x0 = long(std::floor(lo.x())), x1 = long(std::floor(hi.x())), y0 = long(std::floor(lo.y())),
               y1 = long(std::floor(hi.y())), z0 = long(std::floor(lo.z())), z1 = long(std::floor(hi.z()));
    if ((x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) > 4096) return;  // (none so big is a piece of debris)
    for (long x = x0; x <= x1; ++x)
        for (long y = y0; y <= y1; ++y)
            for (long z = z0; z <= z1; ++z) {
                std::vector<std::uint32_t>& c = rubbleCells_[rubbleKeyOf(x, y, z)];
                if (add) {
                    c.push_back(id);
                } else if (const auto it = std::find(c.begin(), c.end(), id); it != c.end()) {
                    *it = c.back();
                    c.pop_back();
                }
            }
}

void DynamicFrame::updateRubble(const std::vector<std::pair<std::uint32_t, RubbleBox>>& added,
                                const std::vector<std::uint32_t>& removed) {
    if (added.empty() && removed.empty()) return;
    if (rubbleReach_ <= 0) {
        for (const double r : radius_) rubbleReach_ = std::max(rubbleReach_, r);
        rubbleReach_ = std::max(rubbleReach_, 0.05);
    }
    const bool rest = atRest();
    std::vector<std::uint32_t> gone;
    auto drop = [&](std::uint32_t id) {
        if (id >= rubbleValid_.size() || !rubbleValid_[id]) return;
        rubbleCells(rubbleBoxes_[id], id, false);
        rubbleValid_[id] = 0;
        --rubbleCount_;
        if (rest) gone.push_back(id);
    };
    for (const std::uint32_t id : removed) drop(id);
    for (const auto& [id, b] : added) {
        drop(id);
        if (!b.centre.allFinite() || !b.axes.allFinite() || !b.half.allFinite()) continue;
        if (rubbleBoxes_.size() <= id) rubbleBoxes_.resize(std::size_t(id) + 1), rubbleValid_.resize(std::size_t(id) + 1, 0);
        rubbleBoxes_[id] = b;
        rubbleValid_[id] = 1;
        ++rubbleCount_;
        rubbleCells(b, id, true);
    }
    ++rubbleVersion_;
    // At rest, a node that rested on a box that went (or moved) has lost what held it.
    if (rest && !gone.empty()) {
        std::sort(gone.begin(), gone.end());
        for (const std::int32_t on : rubbleOn_)
            if (on >= 0 && std::binary_search(gone.begin(), gone.end(), std::uint32_t(on))) {
                ++wakeStats_.rubble;
                wake();
                break;
            }
    }
}

DynamicFrame::RubbleStats DynamicFrame::rubbleStats() const {
    RubbleStats t;
    for (const RubbleStats& s : rubbleStats_) {
        t.starts += s.starts;
        t.overlapping += s.overlapping;
        t.deepest = std::max(t.deepest, s.deepest);
        t.pushed = std::max(t.pushed, s.pushed);
    }
    return t;
}

double DynamicFrame::rubbleContact(std::size_t n, Eigen::Vector3d& normal, std::int32_t& box) {
    box = -1;
    RubbleCache& c = rubbleCache_[n];
    const std::uint64_t key = rubbleKey(x_[n]);
    if (c.key != key || c.version != rubbleVersion_) {
        const auto it = rubbleCells_.find(key);
        c.cell = it == rubbleCells_.end() || it->second.empty() ? nullptr : &it->second;
        c.key = key;
        c.version = rubbleVersion_;
    }
    if (!c.cell) return 0;
    const double r = radius_[n];
    double best = 0;
    for (const std::uint32_t id : *c.cell) {
        const RubbleBox& b = rubbleBoxes_[id];
        const Eigen::Vector3d p = b.axes.transpose() * (x_[n] - b.centre);
        const Eigen::Vector3d d = p - p.cwiseMax(-b.half).cwiseMin(b.half);
        const double d2 = d.squaredNorm();
        if (d2 < 1e-18 || d2 >= r * r) continue;  // its centre inside the box (it passed through it), or clear of it
        const double dist = std::sqrt(d2), pen = r - dist;
        if (pen <= best) continue;
        const Eigen::Vector3d nrm = b.axes * (d / dist);
        if (nrm.z() < 0.5) continue;  // not holding it up
        best = pen, normal = nrm, box = std::int32_t(id);
    }
    return best;
}

void DynamicFrame::applyImpulse(std::uint32_t node, const Eigen::Vector3d& impulse) {
    if (m_[node] <= 0 || fixed_[node] == kFixAll) return;
    const Eigen::Vector3d dv = impulse / (m_[node] + addedMass_[node] + scaleMass_[node]);
    // A blow too small to move a sleeping node faster than it was when it fell asleep (a piece in a pile settling
    // again on it) is taken up where it lands.
    if (asleep_[node] && dv.norm() < settings_.restSpeed) return;
    wakeNode(node);
    v_[node] += dv;
    for (int k = 0; k < 3; ++k)
        if (fixed_[node] & (1u << k)) v_[node][k] = 0;
    ++wakeStats_.impulse;
    wake();
}

void DynamicFrame::applyLandingBlow(std::uint32_t node, const Eigen::Vector3d& impulse) {
    if (stepped(node) && !supported_[node] && addedTarget_[node] > addedMass_[node])
        addedMass_[node] = addedTarget_[node], addedAverage_[node] = std::max(addedAverage_[node], addedTarget_[node]);
    applyImpulse(node, impulse);
}

std::uint32_t DynamicFrame::nearestNode(const Eigen::Vector3d& p) const {
    std::uint32_t best = 0;
    double bestD = std::numeric_limits<double>::infinity();
    for (std::uint32_t n = 0; n < x_.size(); ++n) {
        if (m_[n] <= 0) continue;
        const double d = (x_[n] - p).squaredNorm();
        if (d < bestD) {
            bestD = d;
            best = n;
        }
    }
    return best;
}

std::vector<DynamicEvent> DynamicFrame::takeEvents() {
    std::vector<DynamicEvent> out;
    out.swap(events_);
    return out;
}

void DynamicFrame::elementForces(std::size_t i, double dt) {
    Element& e = el_[i];
    DynamicMemberState& st = state_[i];
    const Eigen::Vector3d d = x_[e.n1] - x_[e.n0];
    const double l = std::max(d.norm(), 1e-6);
    const Eigen::Vector3d e1 = d / l;
    const Eigen::Matrix3d t1 = q_[e.n0].toRotationMatrix() * e.E0;
    const Eigen::Matrix3d t2 = q_[e.n1].toRotationMatrix() * e.E0;
    const Eigen::Matrix3d E = elementAxes(e, t1, t2, e1);

    const Eigen::Matrix3d r1 = E.transpose() * t1, r2 = E.transpose() * t2;
    Eigen::Vector3d th1 = rotationVector(r1), th2 = rotationVector(r2);
    // At a pinned end only the twist about the member's axis counts, and it must not depend on how far the node
    // has swung about the other axes (the rotation vector's x mixes them in).
    if (e.pinned & 1) th1.x() = twistAngle(r1);
    if (e.pinned & 2) th2.x() = twistAngle(r2);
    double def[7] = {l - e.L0, th1.x(), th1.y(), th1.z(), th2.x(), th2.y(), th2.z()};
    double rate[7] = {0, 0, 0, 0, 0, 0, 0};
    if (e.hasPrev && dt > 0)
        for (int k = 0; k < 7; ++k) rate[k] = (def[k] - e.prevDef[k]) / dt;
    for (int k = 0; k < 7; ++k) e.prevDef[k] = def[k];
    e.hasPrev = true;

    const double L = e.L0;
    // Fixed-end moments of the distributed load in the current element frame (applied to the nodes).
    const Eigen::Vector3d wl = E.transpose() * e.wDist;
    const double meq1z = wl.y() * L * L / 12.0, meq2z = -meq1z;
    const double meq1y = -wl.z() * L * L / 12.0, meq2y = -meq1y;

    HingeState* h = st.hinge;
    // End moments from the end rotations in one bending plane: EI/L (A a1 + B a2), A = (4 + phi) / (1 + phi),
    // B = (2 - phi) / (1 + phi) (4 and 2 without shear deformation). A pinned end carries no moment: its
    // deformation moment takes the load's fixed-end moment q exactly (so the member end moment, m - q, is zero),
    // and its rotation drops out (static condensation): the other end sees a propped cantilever.
    const std::uint8_t pins = e.pinned;
    auto coeff = [](double phi, double& A, double& B) {
        A = (4 + phi) / (1 + phi);
        B = (2 - phi) / (1 + phi);
    };
    auto plane = [&](double EI, double phi, double a1, double a2, double q1, double q2, double& m1, double& m2) {
        double A, B;
        coeff(phi, A, B);
        switch (pins) {
            case 1: m1 = q1; m2 = B / A * q1 + (A - B * B / A) * EI / L * a2; break;
            case 2: m2 = q2; m1 = B / A * q2 + (A - B * B / A) * EI / L * a1; break;
            case 3: m1 = q1; m2 = q2; break;
            default: m1 = EI / L * (A * a1 + B * a2); m2 = EI / L * (B * a1 + A * a2); break;
        }
    };
    auto bending = [&](double& m1y, double& m1z, double& m2y, double& m2z) {
        const double a1y = def[2] - h[0].y, a1z = def[3] - h[0].z;
        const double a2y = def[5] - h[1].y, a2z = def[6] - h[1].z;
        plane(e.EIz, e.phiZ, a1z, a2z, meq1z, meq2z, m1z, m2z);
        plane(e.EIy, e.phiY, a1y, a2y, meq1y, meq2y, m1y, m2y);
    };

    // Axial: elastic-perfectly-plastic. In tension it yields at Nt and stretches; in compression it
    // squashes at the squash load, or once buckled, folds at its residual buckling load. Steel gets there as it
    // crushes, not at once: a buckled member is a mechanism of plastic hinges (its ends and its middle), which
    // carries k Mp / sqrt(2 s L) at a shortening s since it buckled, with Mp reduced for that load (the weaker
    // axis). A stocky ground column keeps most of its load for a few centimetres and is down to the residual only
    // after tens: dropped at once, the load it shed hit the columns beside it as a jolt, faster than the
    // building could lean, and a cut on one side of a tower crushed the whole storey in a few tenths of a second.
    const double residual = e.residual * e.NcEff;
    double compCap = e.Nsquash;
    if (st.buckled) {
        compCap = residual;
        const double s = st.buckledAt - st.plasticStretch;
        if (e.mechanism > 0 && s > 0) {
            // The load n the mechanism carries with Mp reduced for n itself: the root of k Mp(n) / sqrt(2 s L) = n,
            // whose left side falls as n grows (bisection between the residual and the buckling load).
            const double over = e.mechanism / std::sqrt(2.0 * s * L);
            auto excess = [&](double n) {
                return over * std::min(momentCapacity(e.Mpy, e.Mby, e.Nby, e.Nsquash, e.Nt, -n, e.rockY),
                                       momentCapacity(e.Mpz, e.Mbz, e.Nbz, e.Nsquash, e.Nt, -n, e.rockZ)) - n;
            };
            double lo = residual, hi = e.NcEff;
            if (excess(hi) >= 0) {
                compCap = hi;
            } else if (excess(lo) > 0) {
                for (int it = 0; it < 14; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    (excess(mid) > 0 ? lo : hi) = mid;
                }
                compCap = lo;
            }
        } else if (e.mechanism > 0) {
            compCap = e.NcEff;
        }
    }
    // A fold takes up length: the member is that much shorter between its ends.
    const double foldShort = st.folded ? L - foldedLength(e, st, st.foldDepth) : 0.0;
    // A concrete wall racked past its strength slides along its cracks: its ends move across it, which lengthens the
    // line between them (by L (sqrt(1 + t^2) - 1) at a racking angle t, the mean of its hinges' turns the same way),
    // but nothing in the wall stretches. Its bars would otherwise be pulled into tension like a beam's sagging into a
    // catenary, and lose it the moment, and so the shear, that it still carries.
    double slide = 0;
    if (e.shearYields) {
        const double ty = 0.5 * (h[0].y + h[1].y), tz = 0.5 * (h[0].z + h[1].z);
        slide = L * (std::sqrt(1.0 + ty * ty + tz * tz) - 1.0);
    }
    // Heated, it is that much longer unloaded (its free thermal strain).
    const double heat = st.thermalStrain * e.L0;
    double N = e.EA / L * (def[0] + foldShort - st.plasticStretch - slide - heat);
    if (settings_.plasticHinges) {
        if (N > e.Nt) {
            st.plasticStretch += (N - e.Nt) * L / e.EA;
            N = e.Nt;
        } else if (-N > compCap) {
            st.plasticStretch -= (-N - compCap) * L / e.EA;
            N = -compCap;
        }
    }
    double m1y, m1z, m2y, m2z;
    bending(m1y, m1z, m2y, m2z);

    // Plastic moment under the axial force (the section's interaction, as in the static check).
    const double mpy = std::max(0.05 * e.Mpy, momentCapacity(e.Mpy, e.Mby, e.Nby, e.Nsquash, e.Nt, N, e.rockY));
    const double mpz = std::max(0.05 * e.Mpz, momentCapacity(e.Mpz, e.Mbz, e.Nbz, e.Nsquash, e.Nt, N, e.rockZ));
    if (st.folded && settings_.plasticHinges && N < 0 && st.foldDepth > 0 && !st.released[0] && !st.released[1]) {
        // Compression acting through the kink's offset pushes it on, by N d (1/a' + 1/b') (a', b': the arms along
        // the member now); past the mechanism's load the kink gives way until the member, shortened by it, carries
        // no more than that. Quasi-static: the kink has no mass of its own (the member's is at its ends).
        double fa, fb;
        foldArms(e, st, fa, fb);
        const bool simple = e.pinned != 0;
        const double kc = (simple ? 1.0 : 2.0) * L / (fa * fb);
        const double fy = st.foldDir.x(), fz = st.foldDir.y();
        const double mech = 1.0 / std::hypot(fy / (kc * mpz), fz / (kc * mpy));
        auto axialAt = [&](double d) {
            return e.EA / L * (def[0] + L - foldedLength(e, st, d) - st.plasticStretch - heat);
        };
        auto push = [&](double d) {
            const double dd = std::min(d, 0.95 * std::min(fa, fb));
            return -axialAt(d) * dd * (1.0 / std::sqrt(fa * fa - dd * dd) + 1.0 / std::sqrt(fb * fb - dd * dd));
        };
        const double dMax = 0.95 * std::min(fa, fb);
        if (push(st.foldDepth) > mech) {
            double lo = st.foldDepth, hi = dMax;
            if (push(hi) > mech) {
                lo = hi;  // it folds right up
            } else {
                for (int it = 0; it < 40; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    (push(mid) > mech ? lo : hi) = mid;
                }
            }
            st.foldDepth = lo;
            N = std::max(axialAt(lo), -compCap);
        }
    }
    if (settings_.plasticHinges) {
        // A hinge past its softening rotation keeps only its residual moment.
        const double soft[2] = {std::hypot(h[0].y, h[0].z) > e.softRot ? e.softMoment : 1.0,
                                std::hypot(h[1].y, h[1].z) > e.softRot ? e.softMoment : 1.0};
        // A concrete wall's piece short and deep enough that its shear strength limits it before its bending does (a
        // band between strips, a squat pier) yields in shear: once cracked across, the bars through the crack clamp
        // it, and it slides on at about that shear (ACI 318-19 22.9, shear friction) until they break. Its end moments
        // are held to what brings its shear to that strength, (V - w l / 2) l / 2 each, and its hinges take the slide
        // (no softening: that is the concrete crushing in a bending hinge).
        double shearCapY = std::numeric_limits<double>::infinity(), shearCapZ = shearCapY;
        if (e.shearYields) {
            shearCapZ = std::max(0.0, shearCapacity(e.Vy, e.Vcy, e.A, N, e.friction) - std::abs(wl.y()) * l / 2) * l / 2;
            shearCapY = std::max(0.0, shearCapacity(e.Vz, e.Vcz, e.A, N, e.friction) - std::abs(wl.z()) * l / 2) * l / 2;
        }
        auto capOf = [](double mp, double shear, double sf) { return shear < mp ? shear : mp * sf; };
        h[0].yielding = h[1].yielding = false;
        for (int iter = 0; iter < 4; ++iter) {
            bool changed = false;
            // Member end moments = deformation moments minus the fixed-end moments of the load.
            const double act[4] = {m1y - meq1y, m1z - meq1z, m2y - meq2y, m2z - meq2z};
            const double cap[4] = {capOf(mpy, shearCapY, soft[0]), capOf(mpz, shearCapZ, soft[0]),
                                   capOf(mpy, shearCapY, soft[1]), capOf(mpz, shearCapZ, soft[1])};
            double Ay, By, Az, Bz;
            coeff(e.phiY, Ay, By);
            coeff(e.phiZ, Az, Bz);
            const double ky = (pins ? Ay - By * By / Ay : Ay) * e.EIy / L, kz = (pins ? Az - Bz * Bz / Az : Az) * e.EIz / L;
            const double kRot[4] = {ky, kz, ky, kz};
            double* plastic[4] = {&h[0].y, &h[0].z, &h[1].y, &h[1].z};
            for (int k = 0; k < 4; ++k) {
                if (pins & (1u << (k / 2))) continue;  // a pin has no hinge
                const double excess = std::abs(act[k]) - cap[k];
                if (excess > 1e-9 * cap[k]) {
                    *plastic[k] += std::copysign(excess / kRot[k], act[k]);
                    h[k / 2].yielding = true;
                    changed = true;
                }
            }
            if (!changed) break;
            bending(m1y, m1z, m2y, m2z);
        }
    }

    // Actions on the member (local), for inspection and failure checks.
    st.axial = N;
    st.torsion = e.GJ / L * (def[4] - def[1]);
    st.my[0] = m1y - meq1y;
    st.mz[0] = m1z - meq1z;
    st.my[1] = m2y - meq2y;
    st.mz[1] = m2z - meq2z;
    const double vy = std::abs((st.mz[0] + st.mz[1]) / l) + std::abs(wl.y()) * l / 2;
    const double vz = std::abs((st.my[0] + st.my[1]) / l) + std::abs(wl.z()) * l / 2;
    // A masonry band carries shear across the wall's bed joints (the shear on its upright section is matched
    // by as much along the joints, complementary shear), so they slide under the compression of the wall
    // around it, which its piers carry: the band's own axial force has no part in it.
    const double Nv = e.bed == 2 && e.n0 < bedStress_.size() && e.n1 < bedStress_.size()
                          ? -0.5 * (bedStress_[e.n0] + bedStress_[e.n1]) * e.A
                          : N;
    {
        const double nU = N >= 0 ? N / e.Nt : -N / e.Nsquash;
        double mU = 0;
        const bool rocks = e.rockZ > 0;  // masonry: the moment capacity already allows for the axial force
        const double cy = rocks ? mpy : e.Mpy, cz = rocks ? mpz : e.Mpz;
        for (int k = 0; k < 2; ++k) mU = std::max({mU, std::abs(st.my[k]) / cy, std::abs(st.mz[k]) / cz});
        const double bU = N < 0 ? -N / (st.buckled ? compCap : e.NcEff) : 0.0;
        st.utilisation = std::max({rocks ? std::max(nU, mU) : nU + mU, bU,
                                   vy / shearCapacity(e.Vy, e.Vcy, e.A, Nv, e.friction),
                                   vz / shearCapacity(e.Vz, e.Vcz, e.A, Nv, e.friction)});
    }

    if (settings_.fracture) {
        Pending& pd = pending_[i];
        const bool free0 = st.released[0], free1 = st.released[1];
        double rot0 = std::hypot(h[0].y, h[0].z), rot1 = std::hypot(h[1].y, h[1].z);
        bool torn = false;
        if (st.folded && st.foldDepth > 0) {
            // A fold turns the member at its ends by asin(d / arm) each, and at the kink by both. Those end hinges
            // are in the member beside its connections, not in them (steel connections are made stronger than the
            // member, AISC 341 capacity design), so they don't count against the connections' rotation capacity;
            // they tear only as the member itself does, and the kink, turning most, tears first (kKinkRotation).
            double fa, fb;
            foldArms(e, st, fa, fb);
            const double ta = std::asin(std::min(1.0, st.foldDepth / fa)), tb = std::asin(std::min(1.0, st.foldDepth / fb));
            torn = ta + tb > kKinkRotation;
        }
        auto worseEnd = [&]() {
            if (free0) return 1;
            if (free1) return 0;
            if (rot0 != rot1) return rot0 > rot1 ? 0 : 1;
            return std::hypot(st.my[0], st.mz[0]) >= std::hypot(st.my[1], st.mz[1]) ? 0 : 1;
        };
        auto release = [&](int end, FailureMode why) {
            pd.actions |= end == 0 ? kRelease0 : kRelease1;
            pd.mode = why;
        };
        if (torn) {
            pd.actions |= kRemove;  // torn in two at the kink: two halves of debris
            pd.mode = FailureMode::Bending;
        } else if (!(free0 && free1)) {
            if (!st.buckled && -N > e.NcEff * (1.0 + 1e-9)) {
                st.buckled = true;
                st.buckledAt = st.plasticStretch;
                if (st.failure == FailureMode::None) st.failure = FailureMode::Buckling;
                pd.actions |= kBuckled;
                pd.mode = FailureMode::Buckling;
            }
            if (st.buckled && (!settings_.plasticHinges || -st.plasticStretch > e.crush * L)) {
                pd.actions |= kRelease0 | kRelease1 | kCrushed;
                pd.mode = FailureMode::Buckling;
            } else if (settings_.plasticHinges ? st.plasticStretch > e.ductility * L
                                               : N > e.Nt) {
                release(worseEnd(), FailureMode::Tension);
            } else if (!e.shearYields && (vy > shearCapacity(e.Vy, e.Vcy, e.A, Nv, e.friction) ||
                                          vz > shearCapacity(e.Vz, e.Vcz, e.A, Nv, e.friction))) {
                release(worseEnd(), FailureMode::Shear);
            } else if (settings_.plasticHinges) {
                if (!free0 && rot0 > e.rotCap) release(0, FailureMode::Bending);
                if (!free1 && rot1 > e.rotCap) release(1, FailureMode::Bending);
            }
        } else if (settings_.plasticHinges && std::max(rot0, rot1) > st.looseRotation + e.rotCap) {
            // A loose piece bent on past its fracture rotation (knocked about on the ground or on the pile) has
            // broken; it becomes debris. Left in the frame, its hinges would bend on without limit.
            pd.actions |= kRemove;
            pd.mode = FailureMode::Bending;
        }
        if (pd.actions & (kRelease0 | kRelease1 | kRemove)) {
            // Applied after the parallel pass (it changes the nodes). It carries nothing this step.
            ElementOut& o = out_[i];
            o.f[0] = o.f[1] = o.m[0] = o.m[1] = Eigen::Vector3d::Zero();
            o.fd[0] = o.fd[1] = o.md[0] = o.md[1] = Eigen::Vector3d::Zero();
            return;
        }
    }

    // Stiffness-proportional damping on the deformation rates.
    const double Nd = N + beta_ * e.EA / L * rate[0];
    const double Td = st.torsion + beta_ * e.GJ / L * (rate[4] - rate[1]);
    double d1z, d2z, d1y, d2y;
    plane(beta_ * e.EIz, e.phiZ, rate[3], rate[6], 0.0, 0.0, d1z, d2z);
    plane(beta_ * e.EIy, e.phiY, rate[2], rate[5], 0.0, 0.0, d1y, d2y);
    const double M1y = m1y + d1y, M1z = m1z + d1z, M2y = m2y + d2y, M2z = m2z + d2z;

    // Forces and moments on the member from its nodes (local); shear from moment equilibrium on the
    // current length, so the set is exactly self-equilibrated in the deformed position.
    const Eigen::Vector3d F1(-Nd, (M1z + M2z) / l, -(M1y + M2y) / l);
    const Eigen::Vector3d C1(-Td, M1y, M1z);
    const Eigen::Vector3d C2(Td, M2y, M2z);
    // The fixed-end moments of the distributed load act on the nodes as loads.
    ElementOut& o = out_[i];
    o.f[0] = -(E * F1);
    o.f[1] = E * F1;
    o.m[0] = E * (Eigen::Vector3d(0, meq1y, meq1z) - C1);
    o.m[1] = E * (Eigen::Vector3d(0, meq2y, meq2z) - C2);
    // The damping's own share, the same way (it is linear in the actions): the nodes' balance leaves it out.
    const Eigen::Vector3d F1d(-(Nd - N), (d1z + d2z) / l, -(d1y + d2y) / l);
    const Eigen::Vector3d C1d(-(Td - st.torsion), d1y, d1z), C2d(Td - st.torsion, d2y, d2z);
    o.fd[0] = -(E * F1d);
    o.fd[1] = E * F1d;
    o.md[0] = -(E * C1d);
    o.md[1] = -(E * C2d);
}

void DynamicFrame::applyPending() {
    for (std::size_t i = 0; i < pending_.size(); ++i) {
        const Pending p = pending_[i];
        if (!p.actions) continue;
        pending_[i] = Pending{};
        const auto idx = static_cast<std::uint32_t>(i);
        if (p.actions & kBuckled) events_.push_back({time_, idx, DynamicEvent::Kind::Buckled, p.mode, -1});
        if (p.actions & kRemove) {
            breakMember(idx, p.mode);
            continue;
        }
        if (p.actions & kCrushed) events_.push_back({time_, idx, DynamicEvent::Kind::Crushed, p.mode, -1});
        if (p.actions & kRelease0) releaseEnd(idx, 0, p.mode);
        if (p.actions & kRelease1) releaseEnd(idx, 1, p.mode);
        wake();
    }
}

void DynamicFrame::buildPanelGrid(double band) {
    const std::size_t nP = model_.panels.size();
    panelBox_.resize(nP);
    panelSpans_.clear();
    long lo3[3] = {std::numeric_limits<long>::max(), std::numeric_limits<long>::max(), std::numeric_limits<long>::max()};
    long hi3[3] = {std::numeric_limits<long>::min(), std::numeric_limits<long>::min(), std::numeric_limits<long>::min()};
    std::size_t entries = 0;
    for (std::size_t p = 0; p < nP; ++p) {
        if (!panelActive_[p]) continue;
        const auto& c = model_.panels[p];
        auto& bx = panelBox_[p];
        bx = {1e300, 1e300, 1e300, -1e300, -1e300, -1e300};
        for (int k = 0; k < 4; ++k)
            for (int a = 0; a < 3; ++a) {
                bx[a] = std::min(bx[a], x_[c[k]][a]);
                bx[3 + a] = std::max(bx[3 + a], x_[c[k]][a]);
            }
        PanelSpan s{static_cast<std::uint32_t>(p),
                    std::lround(std::floor(bx[0] / cellSize_)),
                    std::lround(std::floor(bx[3] / cellSize_)),
                    std::lround(std::floor(bx[1] / cellSize_)),
                    std::lround(std::floor(bx[4] / cellSize_)),
                    std::lround(std::floor((bx[2] - band) / kCellHeight)),
                    std::lround(std::floor((bx[5] + band) / kCellHeight))};
        if ((s.x1 - s.x0 + 1) * (s.y1 - s.y0 + 1) > 64) continue;  // torn far apart: no longer a floor
        entries += std::size_t((s.x1 - s.x0 + 1) * (s.y1 - s.y0 + 1) * (s.z1 - s.z0 + 1));
        lo3[0] = std::min(lo3[0], s.x0), hi3[0] = std::max(hi3[0], s.x1);
        lo3[1] = std::min(lo3[1], s.y0), hi3[1] = std::max(hi3[1], s.y1);
        lo3[2] = std::min(lo3[2], s.z0), hi3[2] = std::max(hi3[2], s.z1);
        panelSpans_.push_back(s);
    }
    cellPanels_.resize(entries);
    gridDense_ = false;
    cellKeys_.clear();
    cellStart_.assign(1, 0);
    if (panelSpans_.empty()) {
        gridDense_ = true;
        gridSize_[0] = gridSize_[1] = gridSize_[2] = 0;
        return;
    }
    double cells = 1;
    for (int a = 0; a < 3; ++a) cells *= double(hi3[a] - lo3[a] + 1);
    if (cells <= double(settings_.panelGridCells)) {
        // A counting sort into the box's cells, panels in order within each: the same lists as sorting the keys.
        gridDense_ = true;
        for (int a = 0; a < 3; ++a) gridLo_[a] = lo3[a], gridSize_[a] = hi3[a] - lo3[a] + 1;
        const std::size_t nc = std::size_t(cells);
        cellStart_.assign(nc + 1, 0);
        auto index = [&](long x, long y, long z) {
            return std::size_t(((x - gridLo_[0]) * gridSize_[1] + (y - gridLo_[1])) * gridSize_[2] + (z - gridLo_[2]));
        };
        for (const PanelSpan& s : panelSpans_)
            for (long x = s.x0; x <= s.x1; ++x)
                for (long y = s.y0; y <= s.y1; ++y)
                    for (long z = s.z0; z <= s.z1; ++z) ++cellStart_[index(x, y, z) + 1];
        for (std::size_t k = 0; k < nc; ++k) cellStart_[k + 1] += cellStart_[k];
        cellFill_.assign(cellStart_.begin(), cellStart_.end() - 1);
        for (const PanelSpan& s : panelSpans_)
            for (long x = s.x0; x <= s.x1; ++x)
                for (long y = s.y0; y <= s.y1; ++y)
                    for (long z = s.z0; z <= s.z1; ++z) cellPanels_[cellFill_[index(x, y, z)]++] = s.panel;
        return;
    }
    panelCells_.clear();
    for (const PanelSpan& s : panelSpans_)
        for (long x = s.x0; x <= s.x1; ++x)
            for (long y = s.y0; y <= s.y1; ++y)
                for (long z = s.z0; z <= s.z1; ++z) panelCells_.emplace_back(cellKey(x, y, z), s.panel);
    std::sort(panelCells_.begin(), panelCells_.end());
    cellKeys_.resize(entries);
    for (std::size_t k = 0; k < entries; ++k) {
        cellKeys_[k] = panelCells_[k].first;
        cellPanels_[k] = panelCells_[k].second;
    }
}

void DynamicFrame::sizeRubbleArrays() {
    // (Sized where they are used: nodes are added within a step, as connections let go.)
    const std::size_t nN = x_.size();
    if (rubbleTouch_.size() == nN) return;
    rubbleTouch_.resize(nN, 0);
    rubbleOn_.resize(nN, -1);
    approachRubble_.resize(nN, 0.0);
    rubbleBase_.resize(nN, 0.0);
    rubbleStats_.resize(nN);
    rubbleCache_.resize(nN);
}

void DynamicFrame::findPanelContacts(double dt) {
    sizeRubbleArrays();
    const std::size_t nN = x_.size();
    const double half = 0.5 * model_.panelThickness;
    // The grid has height too. A node is tested against a panel's triangle only within -2 and +1 times its reach
    // of the plane (past the lift), over the triangle: so within that much plus the lift of the corners' heights.
    // Each panel goes into the height cells of that band at the largest reach, and every panel a node can touch
    // is in its own cell; the rest (the other floors of a tower, 30 of them over each bay) aren't looked at.
    const StepClock::time_point gridStart = StepClock::now();
    double maxRadius = 0;
    for (std::size_t n = 0; n < nN; ++n) maxRadius = std::max(maxRadius, radius_[n]);
    const double lift = std::abs(model_.panelLift);
    buildPanelGrid(2.0 * (maxRadius + half) + lift + 1e-3);
    // Each slab's two triangles, once a step: plane, edges and the barycentric terms that every node needs.
    panelTriangles_.resize(model_.panels.size());
    parallelFor(panelSpans_.size(), grain(panelSpans_.size(), 64), [&](std::size_t b, std::size_t e) {
        for (std::size_t s = b; s < e; ++s) {
            const std::uint32_t p = panelSpans_[s].panel;
            const auto& c = model_.panels[p];
            for (int ti = 0; ti < 2; ++ti) {
                const int* t = kPanelTriangles[ti];
                PanelTriangle& tr = panelTriangles_[p][std::size_t(ti)];
                tr.p0 = x_[c[t[0]]];
                tr.v0 = x_[c[t[1]]] - tr.p0;
                tr.v1 = x_[c[t[2]]] - tr.p0;
                Eigen::Vector3d nrm = tr.v0.cross(tr.v1);
                const double len = nrm.norm();
                tr.ok = len >= 1e-9;
                if (!tr.ok) continue;
                nrm /= len;
                if (nrm.z() < 0) nrm = -nrm;
                tr.nrm = nrm;
                tr.d00 = tr.v0.dot(tr.v0);
                tr.d01 = tr.v0.dot(tr.v1);
                tr.d11 = tr.v1.dot(tr.v1);
                tr.den = tr.d00 * tr.d11 - tr.d01 * tr.d01;
            }
        }
    });
    StepClock::time_point t = StepClock::now();
    stepTimes_.panelGrid += std::chrono::duration<double>(t - gridStart).count();

    const double zeta = settings_.contactDamping, mu = settings_.friction;
    const std::size_t threads = threadCount();
    // Nodes in a pile have much more to test than those in the air: small chunks keep the threads even.
    std::atomic<long> statCandidates{0}, statBox{0}, statPlane{0}, statOver{0}, slabWakes{0};
    const double rest2 = settings_.restSpeed * settings_.restSpeed;
    parallelFor(nN, grain(nN, std::max<std::size_t>(32, nN / (16 * threads) + 1)), [&](std::size_t b, std::size_t e) {
        long candidates = 0, nearBox = 0, nearPlane = 0, over = 0;
        struct Flush {
            std::atomic<long>& a; long& v;
            ~Flush() { a.fetch_add(v, std::memory_order_relaxed); }
        } f1{statCandidates, candidates}, f2{statBox, nearBox}, f3{statPlane, nearPlane}, f4{statOver, over};
        for (std::size_t n = b; n < e; ++n) {
            if (asleep_[n]) {
                // Lying as it was: its contact (and the reaction on the slab) stays, unless the slab under it moves.
                bool moved = false;
                if (hasContact_[n])
                    for (const std::uint32_t cn : contact_[n].corner) moved = moved || v_[cn].squaredNorm() > rest2;
                if (!moved) continue;
                asleep_[n] = 0;
                tallyWake(n, 3);
                quiet_[n] = 0;
                slabWakes.fetch_add(1, std::memory_order_relaxed);
            }
            hasContact_[n] = 0;
            if (fixed_[n] == kFixAll || m_[n] <= 0) continue;
            const Eigen::Vector3d& x = x_[n];
            const long cell[3] = {std::lround(std::floor(x.x() / cellSize_)), std::lround(std::floor(x.y() / cellSize_)),
                                  std::lround(std::floor(x.z() / kCellHeight))};
            const std::uint32_t* first = nullptr;
            const std::uint32_t* last = nullptr;
            if (gridDense_) {
                long idx = 0;
                bool inside = true;
                for (int a = 0; a < 3; ++a) {
                    const long r = cell[a] - gridLo_[a];
                    inside = inside && r >= 0 && r < gridSize_[a];
                    idx = idx * gridSize_[a] + r;
                }
                if (inside) {
                    first = cellPanels_.data() + cellStart_[std::size_t(idx)];
                    last = cellPanels_.data() + cellStart_[std::size_t(idx) + 1];
                }
            } else {
                const auto r = std::equal_range(cellKeys_.begin(), cellKeys_.end(), cellKey(cell[0], cell[1], cell[2]));
                first = cellPanels_.data() + (r.first - cellKeys_.begin());
                last = cellPanels_.data() + (r.second - cellKeys_.begin());
            }
            double bestPen = 0, keptPen = 0;
            PanelContact best{}, kept{};
            Eigen::Vector3d bestNormal = Eigen::Vector3d::UnitZ(), keptNormal = bestNormal;
            std::uint32_t bestTriangle = kNone;
            const std::uint32_t lastTriangle = contactTriangle_[n];
            const double reach = radius_[n] + half;
            // Within the triangle's corners' box, widened by how far off its plane a node can touch it.
            const double pad = 2.0 * reach + lift + 1e-3;
            // A node that has gone below a slab's mid-plane is through it (it crushed its way through, or came
            // from below) until it is clear of the slab again; so is one that came in from the side, already
            // deeper than it could have sunk from above in a step (it meets the slab's edge, not its top). Only
            // a node that came down onto the top is pushed out of it: from deep inside, the push is the full
            // punching force all the way out, and that throws a light beam end tens of metres a second.
            std::array<std::uint32_t, 4> through = {kNone, kNone, kNone, kNone}, on = through;
            int throughCount = 0, onCount = 0;
            const auto& was = through_[n];
            const auto& wasOn = on_[n];
            auto add = [](std::array<std::uint32_t, 4>& a, int& count, std::uint32_t p) {
                for (int k = 0; k < count; ++k)
                    if (a[k] == p) return;
                if (count < 4) a[count++] = p;
            };
            // A slab sits on its own beams and columns (the model puts its plane through their axes), so
            // nothing that was part of its edges collides with it, even after letting go.
            const std::uint32_t o = origin_[n];
            candidates += last - first;
            for (const std::uint32_t* it = first; it != last; ++it) {
                const std::uint32_t pid = *it;
                const auto& bx = panelBox_[pid];
                if (x.x() < bx[0] - pad || x.y() < bx[1] - pad || x.z() < bx[2] - pad || x.x() > bx[3] + pad ||
                    x.y() > bx[4] + pad || x.z() > bx[5] + pad)
                    continue;
                ++nearBox;
                const auto& c = model_.panels[pid];
                if (c[0] == o || c[1] == o || c[2] == o || c[3] == o) continue;
                const bool wasThrough = was[0] == pid || was[1] == pid || was[2] == pid || was[3] == pid;
                const bool wasOnIt = wasOn[0] == pid || wasOn[1] == pid || wasOn[2] == pid || wasOn[3] == pid;
                for (int ti = 0; ti < 2; ++ti) {
                    const PanelTriangle& tr = panelTriangles_[pid][std::size_t(ti)];
                    if (!tr.ok) continue;
                    const int* t = kPanelTriangles[ti];
                    const Eigen::Vector3d& p0 = tr.p0;
                    const Eigen::Vector3d& v0 = tr.v0;
                    const Eigen::Vector3d& v1 = tr.v1;
                    const Eigen::Vector3d& nrm = tr.nrm;
                    const double dist = (x - p0).dot(nrm) - model_.panelLift;
                    if (dist > reach || dist < -2.0 * reach) continue;
                    ++nearPlane;
                    const Eigen::Vector3d v2 = x - dist * nrm - p0;
                    const double d00 = tr.d00, d01 = tr.d01, d11 = tr.d11, den = tr.den;
                    const double d20 = v2.dot(v0), d21 = v2.dot(v1);
                    const double nb = d11 * d20 - d01 * d21, nd = d00 * d21 - d01 * d20;
                    // Well outside the triangle (twice the tolerance, far past any rounding): no need to divide.
                    if (den > 0 && (nb < -2e-6 * den || nd < -2e-6 * den || nb + nd > (1.0 + 2e-6) * den)) continue;
                    const double wb = nb / den, wd = nd / den;
                    const double wa = 1.0 - wb - wd;
                    if (wa < -1e-6 || wb < -1e-6 || wd < -1e-6) continue;
                    ++over;
                    // From above only: below the mid-plane it's through, and stays through on the way back up.
                    const double pen = reach - dist;
                    // How far it can have sunk in since the last step, coming down onto the top.
                    const Eigen::Vector3d vs = wa * v_[c[t[0]]] + wb * v_[c[t[1]]] + wd * v_[c[t[2]]];
                    const double entry = 0.01 + 2.0 * dt * std::max(0.0, -(v_[n] - vs).dot(nrm));
                    if (dist < 0 || wasThrough || (!wasOnIt && pen > entry)) {
                        add(through, throughCount, pid);
                        continue;
                    }
                    add(on, onCount, pid);
                    const std::uint32_t tri = pid * 2u + std::uint32_t(ti);
                    if (pen > bestPen || tri == lastTriangle) {
                        PanelContact& into = tri == lastTriangle ? kept : best;
                        into.corner[0] = c[t[0]];
                        into.corner[1] = c[t[1]];
                        into.corner[2] = c[t[2]];
                        into.w[0] = wa;
                        into.w[1] = wb;
                        into.w[2] = wd;
                        if (tri == lastTriangle) {
                            keptPen = pen, keptNormal = nrm;
                        } else {
                            bestPen = pen, bestNormal = nrm, bestTriangle = tri;
                        }
                    }
                }
            }
            through_[n] = through;
            on_[n] = on;
            if (keptPen > 0 && keptPen + kContactSwitch >= bestPen) {
                best = kept, bestPen = keptPen, bestNormal = keptNormal, bestTriangle = lastTriangle;
            }
            contactTriangle_[n] = bestPen > 0 ? bestTriangle : kNone;
            if (bestPen <= 0) {
                crush_[n] = 0;  // clear of every slab: the next it lands on is whole
                approach_[n] = 0;
                stickTriangle_[n] = kNone;
                continue;
            }
            Eigen::Vector3d vSurface = Eigen::Vector3d::Zero();
            for (int k = 0; k < 3; ++k) vSurface += best.w[k] * v_[best.corner[k]];
            const Eigen::Vector3d vrel = v_[n] - vSurface;
            const double vn = vrel.dot(bestNormal);
            // The reaction goes to the panel's corners, so the spring is sized for the pair: node and the
            // panel's mass at the contact point (reduced mass), at the lowest contact frequency any of them
            // can take. Sized for the node alone, a heavy node (debris resting on it) or a stiff light corner
            // (its slabs fallen) is driven past its stable step, and the pair blows apart.
            double inv = 0, wc = contactW_[n], share = springShare(std::uint32_t(n));
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t cn = best.corner[k];
                const double mc = m_[cn] + addedMass_[cn] + scaleMass_[cn];
                if (mc <= 0 || fixed_[cn] == kFixAll || best.w[k] <= 0) continue;
                inv += best.w[k] * best.w[k] / mc;
                wc = std::min(wc, contactW_[cn]);
                share = std::min(share, springShare(cn));
            }
            wc *= std::sqrt(share);  // its share of the budget at the node and at each corner
            const double mn = m_[n] + addedMass_[n] + scaleMass_[n];
            const double me = inv > 0 ? mn / (1.0 + mn * inv) : mn;  // 1 / (1/mn + inv)
            const double k = me * wc * wc, c = 2.0 * zeta * me * wc;
            // The slab can't push back harder than its punching shear: past that, whatever landed on it
            // crushes its way through (and falls on once below the mid-plane).
            const double side = 2.0 * radius_[n] + punchDepth_;
            const double cap = punchStress_ * 4.0 * side * punchDepth_;
            // Past the punching force the slab crushes under the node: that much of the overlap is a crater,
            // not a spring, so what pushes back is only the elastic rest. (Left as a spring, a node that sank
            // in under a wall's weight is thrown out at the full punching force once the wall breaks off it.)
            const double trial = k * (bestPen - crush_[n]) - c * vn;
            if (trial > cap) crush_[n] += (trial - cap) / k;
            double fn = std::min(trial, cap);
            const double fnStatic = std::max(0.0, std::min(k * (bestPen - crush_[n]), cap));
            // No faster back out than it came in (times the restitution): the node's speed away from the slab after
            // the step, from everything else on it plus what the contact adds (fn dt / mn), stays under that. It only
            // takes from the rebound: never lets it sink in. The slab is taken as moving on as it does: its corners
            // have their own supports, which this can't see. (Predicting the corners pushed down freely, it held a
            // resting node on a slab lying on the ground at a sixth of its weight, the rest on the ground, and the
            // limit swung with every micrometre the corners moved, driving them.) Its share of the node's budget:
            // the node's other contact corrects its speed in the same step.
            approach_[n] = std::max(approach_[n], -vn);
            const double vnNext = vn + dt * loadsOn(std::uint32_t(n)).dot(bestNormal) / mn;
            const double vOut = settings_.contactRestitution * approach_[n] + settings_.contactPushOut;
            fn = std::min(fn, springShare(std::uint32_t(n)) * mn * (vOut - vnNext) / dt);
            if (fn <= 0) {
                stickTriangle_[n] = kNone;
                continue;
            }
            const Eigen::Vector3d vt = vrel - vn * bestNormal;
            const double vtl = vt.norm();
            // Static friction: a spring in the slab's plane, as stiff as the normal one, from the point of the slab
            // the node stuck to (it moves with the slab) to the node, damped by the stop below; past mu fn the node
            // slides and the point comes along. (At right angles to the normal spring and no stiffer, it leaves the
            // node's stiffest direction, and its stable step, as they were. The stop alone is only a damper: held
            // well under mu fn, a node on a sloping slab crept down it at whatever speed the damper let it, for
            // minutes, and the frame of a tower cut along one side never came to rest.)
            if (stickTriangle_[n] != bestTriangle) {
                // Onto another triangle (the slab's other half, the next slab): the same point, in its weights.
                std::array<double, 3> at = {best.w[0], best.w[1], best.w[2]};
                const std::uint32_t stuck = stickTriangle_[n];
                const std::size_t wp = stuck / 2u, nowP = bestTriangle / 2u;
                if (stuck != kNone && wp < panelActive_.size() && panelActive_[wp] && panelTriangles_[wp][stuck % 2u].ok) {
                    const int* ot = kPanelTriangles[stuck % 2u];
                    Eigen::Vector3d a = Eigen::Vector3d::Zero();
                    for (int j = 0; j < 3; ++j) a += stickW_[n][std::size_t(j)] * x_[model_.panels[wp][std::size_t(ot[j])]];
                    const PanelTriangle& tr = panelTriangles_[nowP][bestTriangle % 2u];
                    Eigen::Vector3d v2 = a - tr.p0;
                    v2 -= v2.dot(tr.nrm) * tr.nrm;
                    const double d20 = v2.dot(tr.v0), d21 = v2.dot(tr.v1);
                    if (tr.den > 0) {
                        at[1] = (tr.d11 * d20 - tr.d01 * d21) / tr.den;
                        at[2] = (tr.d00 * d21 - tr.d01 * d20) / tr.den;
                        at[0] = 1.0 - at[1] - at[2];
                    }
                }
                stickTriangle_[n] = bestTriangle;
                stickW_[n] = at;
            }
            Eigen::Vector3d stick = Eigen::Vector3d::Zero();  // from the point it is stuck to, to where it is
            for (int j = 0; j < 3; ++j) stick += (best.w[j] - stickW_[n][std::size_t(j)]) * x_[best.corner[j]];
            stick -= stick.dot(bestNormal) * bestNormal;
            Eigen::Vector3d ft = -k * stick;
            if (vtl > 1e-9) ft -= vt / vtl * std::min(mu * fn, share * slideStop_[n] * me * vtl / dt);
            const double most = mu * fn, ftl = ft.norm();
            if (ftl > most) {
                ft *= most / ftl;
                // Sliding: the point comes along to where the spring alone would hold it at mu fn.
                const double held = k * stick.norm();
                if (held > most) {
                    const double s = most / held;
                    for (std::size_t j = 0; j < 3; ++j) stickW_[n][j] = best.w[j] - s * (best.w[j] - stickW_[n][j]);
                }
            }
            const Eigen::Vector3d f = fn * bestNormal + ft;
            best.force = f;
            best.normal = bestNormal;
            best.fn = fn;
            best.fnStatic = fnStatic;
            contact_[n] = best;
            hasContact_[n] = 1;
        }
    });
    lap(stepTimes_.panelSearch, t);
    stepTimes_.candidates += statCandidates.load();
    stepTimes_.nearBox += statBox.load();
    stepTimes_.nearPlane += statPlane.load();
    stepTimes_.over += statOver.load();
    nodeWakes_.slab += std::uint64_t(slabWakes.load());
    // The panels' corners carry the reactions (serial: corners are shared).
    for (std::size_t n = 0; n < nN; ++n) {
        fcontact_[n].setZero();
    }
    springCount_.resize(nN);
    groundTouch_.resize(nN);
    for (std::size_t n = 0; n < nN; ++n) springCount_[n] = std::uint16_t(groundTouch_[n] + rubbleTouch_[n]);
    for (std::size_t n = 0; n < nN; ++n) {
        if (!hasContact_[n]) continue;
        const PanelContact& pc = contact_[n];
        fcontact_[n] += pc.force;
        ++springCount_[n];
        for (int k = 0; k < 3; ++k) {
            fcontact_[pc.corner[k]] -= pc.w[k] * pc.force;
            if (pc.w[k] > 0) ++springCount_[pc.corner[k]];
        }
    }
    holdSpringCounts();
    lap(stepTimes_.panelCorners, t);
}

std::size_t DynamicFrame::sleepingNodes() const {
    return std::size_t(std::count(asleep_.begin(), asleep_.end(), std::uint8_t(1)));
}

void DynamicFrame::holdSpringCounts() {
    const std::size_t nN = springCount_.size();
    springs_.resize(nN, 0);
    springsHeldUntil_.resize(nN, 0.0f);
    for (std::size_t n = 0; n < nN; ++n) {
        if (springCount_[n] >= springs_[n]) {
            springs_[n] = springCount_[n];
            springsHeldUntil_[n] = float(time_ + springHold);
        } else if (time_ > double(springsHeldUntil_[n])) {
            springs_[n] = springCount_[n];
        }
    }
}

DynamicFrame::AwakeSummary DynamicFrame::awakeSummary() const {
    AwakeSummary s;
    for (std::uint32_t n = 0; n < x_.size(); ++n) {
        if (asleep_[n] || m_[n] <= 0 || fixed_[n] == kFixAll) continue;
        const double v = std::max(v_[n].norm(), w_[n].norm() * std::max(radius_[n], 0.1));
        if (v > s.fastestSpeed) {
            s.fastestSpeed = v, s.fastestNode = n;
            s.fastestOn = std::uint8_t((groundTouch_[n] ? 1 : 0) | (rubbleTouch_[n] ? 2 : 0) | (hasContact_[n] ? 4 : 0));
        }
        if (v > 0.1) ++s.fast;
        else if (v > 0.01) ++s.medium;
        else if (v > settings_.restSpeed) ++s.slow;
        else if (n < imbalance_.size() && imbalance_[n] < settings_.wakeAcceleration) {
            ++s.restingBalanced;
            const double settle = std::max(1.0, 0.02 * (m_[n] + addedMass_[n]));
            s.balancedNotQuiet += quiet_[n] < settings_.nodeRestTime;
            s.balancedTarget += std::abs(addedTarget_[n] - addedMass_[n]) > settle;
            s.balancedAverage += debrisChange(std::uint32_t(n), addedMass_[n], addedAverage_[n]) > settle;
        } else {
            ++s.restingUnbalanced;
            const bool onGround = std::isfinite(settings_.groundZ) && x_[n].z() < settings_.groundZ + radius_[n];
            if (fixed_[n]) ++s.unFixed;
            else if (onGround) ++s.unGround;
            else if (hasContact_[n]) ++s.unSlab;
            else if (supported_[n]) ++s.unSupported;
            else ++s.unFree;
            s.unOver1 += n < imbalance_.size() && imbalance_[n] > 1.0f;
            if (n < imbalance_.size() && imbalance_[n] > s.worstAcceleration) s.worstAcceleration = imbalance_[n], s.worstNode = n;
        }
    }
    return s;
}

Eigen::Vector3d DynamicFrame::loadsOn(std::uint32_t n) const {
    Eigen::Vector3d f = fext_[n] + fuser_[n] + (addedMass_[n] + scaleWeight(n)) * model_.gravity;
    if (n < fstrike_.size()) f += fstrike_[n];
    for (std::uint32_t k = nodeAdjStart_[n]; k < nodeAdjStart_[n + 1]; ++k) {
        const std::uint32_t a = nodeAdj_[k], i = a >> 1;
        if (!state_[i].failed) f += out_[i].f[a & 1u];
    }
    return f;
}

std::array<long, 11> DynamicFrame::moveNodes(std::size_t begin, std::size_t end, double dt) {
    long wakes = 0, sleeps = 0, soon = 0, massWakes = 0, moved = 0;
    long bins[6] = {};
    const double c = settings_.massDamping;
    const bool ground = settings_.contact && std::isfinite(settings_.groundZ);
    const bool rubble = settings_.contact && rubbleCount_ > 0;
    const double zeta = settings_.contactDamping, mu = settings_.friction;
    for (std::size_t n = begin; n < end; ++n) {
        const std::uint8_t fx = fixed_[n];
        if (fx == kFixAll || m_[n] <= 0) {
            v_[n].setZero();
            w_[n].setZero();
            continue;
        }
        // Debris resting on the node moves with it: its mass adds to the node's, and its weight to the loads.
        if (addedTarget_[n] != addedMass_[n] || addedAverage_[n] != addedMass_[n]) {
            const double close = std::max(0.1, 1e-3 * (m_[n] + addedTarget_[n]));
            const double gapA = addedTarget_[n] - addedAverage_[n];
            addedAverage_[n] += dt / (settings_.addedMassAverage + dt) * gapA;
            if (std::abs(gapA) <= close) addedAverage_[n] = addedTarget_[n];
            if (asleep_[n]) {
                // Asleep, it wakes once the average has moved as far as setNodeAddedMass's threshold: a change of
                // the share that comes and goes within a few steps (a piece in the heap above settling again) leaves
                // it be. In the 30-storey drop most of the changes that woke sleeping nodes went back within 0.5 s.
                if (debrisChange(std::uint32_t(n), addedMass_[n], addedAverage_[n]) <= std::max(1.0, 0.02 * patience(n) * (m_[n] + addedMass_[n]))) {
                    v_[n].setZero();
                    w_[n].setZero();
                    continue;
                }
                asleep_[n] = 0, quiet_[n] = 0, ++massWakes;
                tallyWake(n, 1);
            }
            // Less of it doesn't leave a node lying on the ground or rubble while something is left on it (see
            // addedMassTime).
            const double gap = addedAverage_[n] - addedMass_[n];
            if (gap > 0 || !keepsDebris(std::uint32_t(n), addedAverage_[n])) {
                addedMass_[n] += dt / (settings_.addedMassTime + dt) * gap;
                if (std::abs(gap) <= close && addedAverage_[n] == addedTarget_[n]) addedMass_[n] = addedTarget_[n];
            }
        }
        const double me = m_[n] + addedMass_[n] + scaleMass_[n];
        Eigen::Vector3d f = fext_[n] + fuser_[n] + fcontact_[n] + fstrike_[n] + (addedMass_[n] + scaleWeight(n)) * model_.gravity;
        Eigen::Vector3d mom = mstrike_[n];
        Eigen::Vector3d fMemberDamp = Eigen::Vector3d::Zero(), mMemberDamp = Eigen::Vector3d::Zero();
        for (std::uint32_t k = nodeAdjStart_[n]; k < nodeAdjStart_[n + 1]; ++k) {
            const std::uint32_t a = nodeAdj_[k], i = a >> 1;
            if (state_[i].failed) continue;
            f += out_[i].f[a & 1u];
            mom += out_[i].m[a & 1u];
            fMemberDamp += out_[i].fd[a & 1u];
            mMemberDamp += out_[i].md[a & 1u];
        }
        Eigen::Vector3d fDamp = Eigen::Vector3d::Zero(), mDamp = Eigen::Vector3d::Zero();
        if (supported_[n] || touching_[piece_[n]]) {
            fDamp -= (c * me + settings_.debrisDamping * addedMass_[n]) * v_[n];
            mDamp = -c * J_[n] * w_[n];
        }
        f += fDamp;
        mom += mDamp;
        double groundStatic = 0;
        Eigen::Vector3d fGround = Eigen::Vector3d::Zero(), mGround = Eigen::Vector3d::Zero();
        if (ground) {
            const double pen = settings_.groundZ + radius_[n] - x_[n].z();
            groundTouch_[n] = pen > 0;
            if (pen > 0) {
                const double share = springShare(std::uint32_t(n));
                const double wc = contactW_[n] * std::sqrt(share), k = me * wc * wc, cn = 2.0 * zeta * me * wc;
                // As for slabs: back out no faster than the restitution's share of how fast it came in.
                approachGround_[n] = std::max(approachGround_[n], -v_[n].z());
                const double vOut = settings_.contactRestitution * approachGround_[n] + settings_.contactPushOut;
                const double fn = std::min(k * pen - cn * v_[n].z(), share * me * (vOut - v_[n].z()) / dt - f.z());
                groundStatic = k * pen;
                if (fn > 0) {
                    fGround.z() = fn;
                    const Eigen::Vector2d vs = v_[n].head<2>() + dt / me * f.head<2>();
                    fGround.head<2>() = stopUpTo<2>(vs, me, dt, mu * fn);
                    f += fGround;
                    mGround = stopUpTo<3>(w_[n] + dt / J_[n] * mom, J_[n], dt, fn * std::max(radius_[n], 0.05));
                    mom += mGround;
                }
            } else {
                approachGround_[n] = 0;
            }
        }
        // On rubble: as on the ground, along the face that holds it up.
        double rubbleStatic = 0;
        Eigen::Vector3d fRubble = Eigen::Vector3d::Zero(), mRubble = Eigen::Vector3d::Zero(), rubbleNormal = Eigen::Vector3d::UnitZ();
        const std::int32_t rubbleWas = rubbleOn_[n];
        rubbleTouch_[n] = 0;
        rubbleOn_[n] = -1;
        if (rubble) {
            std::int32_t box;
            const double pen = rubbleContact(n, rubbleNormal, box);
            if (box >= 0) {
                rubbleTouch_[n] = 1;
                rubbleOn_[n] = box;
                const double vn = v_[n].dot(rubbleNormal);
                // A contact that starts deeper than this step's approach: the box froze against the node (a brick
                // lying against a beam's end, low enough to be under its centre). It holds the node from there on,
                // and doesn't push it out: what overlapped as it froze stays, less as the node moves off it.
                if (box != rubbleWas) {
                    rubbleBase_[n] = std::max(0.0, pen - std::max(0.0, -vn) * dt);
                    ++rubbleStats_[n].starts;
                    if (rubbleBase_[n] > 0) {
                        ++rubbleStats_[n].overlapping;
                        rubbleStats_[n].deepest = std::max(rubbleStats_[n].deepest, rubbleBase_[n]);
                    }
                } else {
                    rubbleBase_[n] = std::min(rubbleBase_[n], pen);
                }
                const double depth = pen - rubbleBase_[n];
                const double share = springShare(std::uint32_t(n));
                const double wc = contactW_[n] * std::sqrt(share), k = me * wc * wc, cn = 2.0 * zeta * me * wc;
                approachRubble_[n] = std::max(approachRubble_[n], -vn);
                const double vOut = settings_.contactRestitution * approachRubble_[n] + settings_.contactPushOut;
                const double fn = std::min(k * depth - cn * vn, share * me * (vOut - vn) / dt - f.dot(rubbleNormal));
                rubbleStatic = k * std::max(depth, 0.0);
                rubbleStats_[n].pushed = std::max(rubbleStats_[n].pushed, fn / (me * 9.81));
                if (fn > 0) {
                    fRubble = fn * rubbleNormal;
                    Eigen::Vector3d vs = v_[n] + dt / me * f;
                    vs -= vs.dot(rubbleNormal) * rubbleNormal;
                    fRubble += stopUpTo<3>(vs, me, dt, mu * fn);
                    f += fRubble;
                    mRubble = stopUpTo<3>(w_[n] + dt / J_[n] * mom, J_[n], dt, fn * std::max(radius_[n], 0.05));
                    mom += mRubble;
                }
            } else {
                approachRubble_[n] = 0;
            }
        }
        // On a slab, a flat face resting on it as on the ground: a stop of the turn the step would make, up to the
        // normal force times the half-width (the slab doesn't feel it). (Worked out with the contact, before the
        // node's other moments are known, it could only take a share of the turn the node already had, as a damper:
        // 110 s after the notch cut, a column's top joint lying on a fallen slab turned back and forth at up to
        // 0.13 rad/s, swinging the free end of the 4 m column piece 19 cm up and down, and the frame never rested.)
        Eigen::Vector3d mSlab = Eigen::Vector3d::Zero();
        if (hasContact_[n] && contact_[n].fn > 0) {
            mSlab = stopUpTo<3>(w_[n] + dt / J_[n] * mom, J_[n], dt, contact_[n].fn * std::max(radius_[n], 0.05));
            mom += mSlab;
        }
        // An end let go at ground level, clear of everything now (off any slab and rubble, and further off the ground
        // than its full radius): its whole contact sphere back, 5 mm a step. (A step's growth stays inside what a slab
        // takes as come from above, 1 cm: grown at once just over a slab, it would be found through it.)
        if (radius_[n] < radiusFull_[n] && !hasContact_[n] && !rubbleTouch_[n] && !groundTouch_[n] &&
            x_[n].z() - settings_.groundZ > radiusFull_[n])
            radius_[n] = std::min(radiusFull_[n], radius_[n] + 0.005);
        const double r = std::max(radius_[n], 0.1);
        // In balance: what the forces on it would accelerate it at standing still, with what static friction and a
        // flat face lying on its support would hold. Nothing that comes from moving counts: not its own damping,
        // its members' (stiffness damping) or its contacts' (their damping and sliding friction; their springs
        // alone hold it). (Friction here acts only once it slides, so a node pushed sideways on the ground never
        // balances without this, and never sleeps. Counted, those forces balanced a node creeping at the rest
        // speed, gone the step it fell asleep: in the 30-storey drop two thirds of the nodes woken by forces were
        // woken within 5 ms of falling asleep.)
        // The ground, and rubble frozen on it, are rigid: they push back with whatever presses the node into them,
        // and their friction holds with that. (Held to its spring's push at the depth it fell asleep at, a beam end
        // lying on the ground under 17 t woke 118 times in two minutes, each time its load had changed by the wake
        // threshold, half a percent of it, as the frame round it settled by micrometres; and the frame of the tower
        // cut along one side never came to rest.) A slab keeps its spring: what it pushes with goes to its corners.
        const double wa = settings_.wakeAcceleration * patience(n);
        Eigen::Vector3d fRes = f - fDamp - fMemberDamp - fGround - fRubble,
                        mRes = mom - mDamp - mMemberDamp - mGround - mRubble;
        const bool slab = hasContact_[n] && contact_[n].fn > 0;
        if (slab) fRes += contact_[n].fnStatic * contact_[n].normal - contact_[n].force, mRes -= mSlab;
        double hold = 0;
        auto holdOn = [&](const Eigen::Vector3d& normal, double fn) {
            const Eigen::Vector3d t = fRes - fRes.dot(normal) * normal;
            const double tl = t.norm(), cap = mu * fn;
            fRes -= tl > cap ? t * (cap / tl) : t;
            hold += fn * std::max(radius_[n], 0.05);
        };
        auto restOn = [&](const Eigen::Vector3d& normal) {
            const double fn = std::max(0.0, -fRes.dot(normal));
            fRes += fn * normal;
            holdOn(normal, fn);
        };
        if (groundStatic > 0) restOn(Eigen::Vector3d::UnitZ());
        if (rubbleStatic > 0) restOn(rubbleNormal);
        if (slab) holdOn(contact_[n].normal, contact_[n].fnStatic);
        const double ml = mRes.norm();
        mRes *= ml > hold ? (ml - hold) / ml : 0.0;
        const bool balanced = fRes.squaredNorm() < wa * wa * me * me && mRes.squaredNorm() * r * r < wa * wa * J_[n] * J_[n];
        imbalance_[n] = float(std::max(fRes.norm() / me, mRes.norm() * r / J_[n]));
        if (n < traceExtra_.size()) traceExtra_[n] = {fGround, fMemberDamp, groundStatic};
        if (asleep_[n]) {
            // Held where it lies while the forces on it balance.
            if (balanced) {
                v_[n].setZero();
                w_[n].setZero();
                continue;
            }
            asleep_[n] = 0;
            ++wakes;
            soon += time_ - double(sleptAt_[n]) < 0.005;
            const double acc = std::max(f.norm() / me, mom.norm() * r / J_[n]);
            ++bins[acc < 0.1 ? 0 : acc < 0.3 ? 1 : acc < 1 ? 2 : acc < 3 ? 3 : acc < 10 ? 4 : 5];
            tallyWake(n, 2, float(acc));
            if (n < wakeTally_.size()) {
                wakeTally_[n].residual = fRes.cast<float>();
                wakeTally_[n].turning = float(mRes.norm() * r / J_[n]);
                wakeTally_[n].held = std::uint8_t((groundStatic > 0 ? 1 : 0) | (rubbleStatic > 0 ? 2 : 0) | (slab ? 4 : 0));
            }
            quiet_[n] = 0;
        }
        v_[n] += dt / me * f;
        w_[n] += dt / J_[n] * mom;
        for (int k = 0; k < 3; ++k) {
            if (fx & (1u << k)) v_[n][k] = 0;
            if (fx & (1u << (3 + k))) w_[n][k] = 0;
        }
        if (settings_.nodeSleep) {
            const double rest2 = settings_.restSpeed * settings_.restSpeed;
            if (v_[n].squaredNorm() < rest2 && w_[n].squaredNorm() * r * r < rest2) {
                quiet_[n] += float(dt);
                // (A node creeping towards its balance slower than the rest speed, damped, isn't at rest; nor is one
                // still taking up the debris on it, which would wake it again the next step. That is the debris'
                // average over 0.5 s, as a sleeping node judges it: the share now, which a heap of rubble changes
                // by a few per cent from one step to the next, kept nodes under the walk-up's heap awake for
                // minutes, and the whole frame stepping.)
                const double settle = std::max(1.0, 0.02 * patience(n) * (m_[n] + addedMass_[n]));
                if (quiet_[n] >= settings_.nodeRestTime && balanced && debrisChange(std::uint32_t(n), addedMass_[n], addedAverage_[n]) <= settle) {
                    ++sleeps;
                    sleptAt_[n] = float(time_);
                    asleep_[n] = 1;
                    patience_[n] = (x_[n] - layAt_[n]).squaredNorm() < kLaySame * kLaySame ? std::min(kMostPatience, 2.f * patience_[n]) : 1.f;
                    layAt_[n] = x_[n];
                    // (What is left of its debris still to come, under the threshold, it keeps: it takes it up as the
                    // frame comes to rest, or wakes for it once the average has moved past the threshold. Dropped
                    // here, a light node lost up to 1 kg of a steady load for good.)
                    v_[n].setZero();
                    w_[n].setZero();
                }
            } else {
                quiet_[n] = 0;
            }
        }
        x_[n] += dt * v_[n];
        q_[n] = (fromRotationVector(dt * w_[n]) * q_[n]).normalized();
        ++moved;
    }
    return {wakes, sleeps, soon, bins[0], bins[1], bins[2], bins[3], bins[4], bins[5], massWakes, moved};
}

void DynamicFrame::step(double dt) {
    StepClock::time_point t = StepClock::now();
    StepTimes& times = stepTimes_;
    ++times.steps;
    // The striker's contact forces from where everything is now, like the frame's own.
    const Eigen::Vector3d fball = striker_ ? strike(*striker_, dt) : Eigen::Vector3d::Zero();
    lap(times.rest, t);
    // About four chunks per thread keeps the threads evenly busy; small frames run on one thread.
    const std::size_t threads = threadCount();
    const std::size_t nM = el_.size();
    std::atomic<bool> anyPending{false};
    parallelFor(nM, grain(nM, std::max<std::size_t>(128, nM / (4 * threads) + 1)), [&](std::size_t b, std::size_t e) {
        bool found = false;
        for (std::size_t i = b; i < e; ++i) {
            if (state_[i].failed || (asleep_[el_[i].n0] && asleep_[el_[i].n1])) continue;  // still as it was
            elementForces(i, dt);
            found |= pending_[i].actions != 0;
        }
        if (found) anyPending.store(true, std::memory_order_relaxed);
    });
    if (bands_) {
        // The bands' joint friction comes from the upright masonry at their ends (read next step).
        const std::size_t nN0 = x_.size();
        bedStress_.resize(nN0);
        parallelFor(nN0, grain(nN0, std::max<std::size_t>(512, nN0 / (4 * threads) + 1)), [&](std::size_t b, std::size_t e) {
            for (std::size_t n = b; n < e; ++n) {
                double sum = 0;
                int count = 0;
                for (std::uint32_t k = nodeAdjStart_[n]; k < nodeAdjStart_[n + 1]; ++k) {
                    const std::uint32_t i = nodeAdj_[k] >> 1;
                    if (el_[i].bed != 1 || state_[i].failed) continue;
                    sum += std::max(0.0, -state_[i].axial) / el_[i].A;
                    ++count;
                }
                bedStress_[n] = count ? sum / count : 0.0;
            }
        });
    }
    lap(times.members, t);
    if (anyPending.load(std::memory_order_relaxed)) applyPending();
    lap(times.pending, t);
    const bool changed = topologyDirty_ || stabilityDirty_;
    if (topologyDirty_) {
        rebuildTopology();
    } else if (stabilityDirty_) {
        updateStability();
        stabilityDirty_ = false;
    }
    if (changed && settings_.detachLoosePieces) detachLoosePieces();
    if (changed) ++times.rebuilds;
    lap(times.topology, t);
    wakeTally_.resize(x_.size());
    const bool panels = settings_.contact && !model_.panels.empty();
    if (panels) {
        findPanelContacts(dt);  // times itself
        t = StepClock::now();
    }
    sizeRubbleArrays();
    const std::size_t nN = x_.size();
    if (!panels) {  // (findPanelContacts counts them; with no slabs each node has its ground spring alone)
        springCount_.resize(nN);
        groundTouch_.resize(nN);
        for (std::size_t n = 0; n < nN; ++n) springCount_[n] = std::uint16_t(groundTouch_[n] + rubbleTouch_[n]);
        holdSpringCounts();
    }
    // A loose piece lying on the ground or a slab is damped like the standing frame (the damping stands for the
    // steel's own, and a beam lying across a slab edge otherwise rings for ever); one in free fall is not.
    std::fill(touching_.begin(), touching_.end(), 0);
    if (settings_.contact) {
        const bool ground = std::isfinite(settings_.groundZ);
        for (std::size_t n = 0; n < nN; ++n) {
            if (supported_[n] || m_[n] <= 0) continue;
            if ((panels && hasContact_[n]) || (ground && x_[n].z() < settings_.groundZ + radius_[n]) || rubbleTouch_[n])
                touching_[piece_[n]] = 1;
        }
    }
    if (fstrike_.size() < nN) {
        fstrike_.resize(nN, Eigen::Vector3d::Zero());
        mstrike_.resize(nN, Eigen::Vector3d::Zero());
    }
    lap(times.rest, t);
    std::atomic<long> wakes{0}, sleeps{0}, soon{0}, bins[6] = {}, massWakes{0}, moved{0};
    parallelFor(nN, grain(nN, std::max<std::size_t>(256, nN / (4 * threads) + 1)), [&](std::size_t b, std::size_t e) {
        const auto r = moveNodes(b, e, dt);
        massWakes.fetch_add(r[9], std::memory_order_relaxed);
        moved.fetch_add(r[10], std::memory_order_relaxed);
        wakes.fetch_add(r[0], std::memory_order_relaxed);
        sleeps.fetch_add(r[1], std::memory_order_relaxed);
        soon.fetch_add(r[2], std::memory_order_relaxed);
        for (int k = 0; k < 6; ++k) bins[k].fetch_add(r[3 + std::size_t(k)], std::memory_order_relaxed);
    });
    for (int k = 0; k < 6; ++k) times.wakeAccel[k] += bins[k].load();
    moving_ = std::size_t(moved.load());
    times.wakes += wakes.load();
    times.sleeps += sleeps.load();
    times.wakesSoon += soon.load();
    nodeWakes_.mass += std::uint64_t(massWakes.load());
    for (std::size_t i = 0; i < massWatch_.size();) {
        MassWatch& mw = massWatch_[i];
        const bool back = std::abs(addedTarget_[mw.node] - mw.from) <= 0.05 * (m_[mw.node] + mw.from);
        if (back || time_ > mw.until) {
            nodeWakes_.massBack += back;
            mw = massWatch_.back();
            massWatch_.pop_back();
        } else {
            ++i;
        }
    }
    nodeWakes_.force += std::uint64_t(wakes.load());
    nodeWakes_.forceBins[0] += std::uint64_t(bins[0].load() + bins[1].load());
    nodeWakes_.forceBins[1] += std::uint64_t(bins[2].load());
    nodeWakes_.forceBins[2] += std::uint64_t(bins[3].load());
    nodeWakes_.forceBins[3] += std::uint64_t(bins[4].load() + bins[5].load());
    nodeWakes_.forceSoon += std::uint64_t(soon.load());
    nodeWakes_.sleeps += std::uint64_t(sleeps.load());
    for (const std::uint32_t n : traceNodes_)
        if (n < nN) {
            TraceSample s{n, time_, addedMass_[n], addedTarget_[n], x_[n], v_[n], fcontact_[n], loadsOn(n), asleep_[n] != 0,
                          hasContact_[n] != 0, supported_[n] || touching_[piece_[n]]};
            if (n < traceExtra_.size()) {
                s.ground = traceExtra_[n].ground;
                s.groundStatic = traceExtra_[n].groundStatic;
                s.memberDamp = traceExtra_[n].memberDamp;
            }
            s.w = w_[n];
            s.imbalance = imbalance_[n];
            trace_.push_back(s);
        }
    lap(times.nodes, t);
    if (striker_) striker_->move(dt, model_.gravity, fball);
    for (const std::uint32_t n : strikeNodes_) fstrike_[n].setZero(), mstrike_[n].setZero();
    strikeNodes_.clear();
    time_ += dt;
    double v2 = 0;
    std::uint32_t fastest = 0;
    for (std::size_t n = 0; n < nN; ++n)
        if (fixed_[n] != kFixAll && v_[n].squaredNorm() > v2) v2 = v_[n].squaredNorm(), fastest = std::uint32_t(n);
    fastest_ = std::sqrt(v2);
    if (v2 < settings_.restSpeed * settings_.restSpeed) {
        quietTime_ += dt;
        // Coming to rest, a node takes up the rest of its debris at once; one that had more of it still to come
        // than would wake a frame at rest keeps the frame going. (Not "wait until every node has taken up its
        // debris": an awake pile shares its weight a little differently every step, and the frame never rested.
        // Nor the share of this one step: averaged, as the nodes take it up, for the same reason.)
        if (quietTime_ >= settings_.restTime && quietTime_ - dt < settings_.restTime && !takeUpDebris()) quietTime_ = 0.0;
    } else {
        if (quietTime_ > 0.25) {  // it had been quiet a while
            ++wakeStats_.quietBroken;
            wakeStats_.lastNode = fastest;
            wakeStats_.lastSpeed = std::sqrt(v2);
        }
        quietTime_ = 0.0;
    }
    if (!sagging_.empty()) advanceSag(dt);
    breakSqueezedSlabs(dt);
    lap(times.rest, t);
}

bool DynamicFrame::takeUpDebris() {
    bool small = true;
    for (const std::uint32_t n : restPending_) restPendingMark_[n] = 0;
    restPending_.clear();
    for (std::size_t n = 0; n < addedMass_.size(); ++n) {
        if (!stepped(std::uint32_t(n))) addedAverage_[n] = addedMass_[n] = addedTarget_[n];
        // The share as averaged; more than that is kept by a node lying on the ground or rubble (see moveNodes).
        double to = addedAverage_[n];
        if (keepsDebris(std::uint32_t(n), addedAverage_[n])) to = std::max(to, addedMass_[n]);
        if (to != addedMass_[n]) {
            small &= std::abs(to - addedMass_[n]) <= std::max(1.0, 0.02 * (m_[n] + to));
            addedMass_[n] = to;
        }
        addedAverage_[n] = to;  // (woken, it starts from what it rested with)
        massWake_[n] = addedMass_[n];
        if (addedTarget_[n] != addedAverage_[n]) restPendingMark_[n] = 1, restPending_.push_back(std::uint32_t(n));
    }
    return small;
}

void Striker::move(double dt, const Eigen::Vector3d& gravity, const Eigen::Vector3d& force) {
    v += dt * (gravity + (force + pull) / mass);
    x += dt * v;
    anchor += dt * anchorV;
    tension = 0;
    if (cable > 0 && dt > 0) {
        const Eigen::Vector3d r = x - anchor;
        const double l = r.norm();
        const Eigen::Vector3d u = l > 1e-9 ? Eigen::Vector3d(r / l) : Eigen::Vector3d(0, 0, -1);
        const double out = (v - anchorV).dot(u);  // how fast the ball is moving away from the anchor
        // The winch: paying out freely, reeling in no harder than reelPull (if that can't move the ball, the drum
        // holds), and the drum's ends.
        double rate = cableRate;
        if (rate < 0 && l > cable + rate * dt) rate = std::max(rate, std::min(0.0, out - reelPull * dt / mass));
        double next = std::clamp(cable + rate * dt, minCable, std::max(minCable, maxCable));
        rate = (next - cable) / dt;
        // The cable doesn't stretch: taut, it stops the ball moving away faster than the drum lets out (a position
        // projection, which loses a little energy each step, as a real rope does), unless that takes more than the
        // brake holds: then the drum slips and lets out as much as the ball takes, till it runs out.
        if (l > next) {
            double take = mass * std::max(0.0, out - rate);
            if (rate >= 0 && take > maxTension * dt && l < maxCable) {
                take = maxTension * dt;
                next = l;
            } else {
                x = anchor + next * u;
            }
            v -= take / mass * u;
            cableImpulse -= take * u;
            tension = take / dt;
        }
        cable = next;
    }
    if (x.z() - radius < groundZ) {
        // The ground stops it dead (it beds in) and friction slows it along.
        x.z() = groundZ + radius;
        const double into = std::max(0.0, -v.z()) + std::max(0.0, -gravity.z()) * dt;
        v.z() = std::max(0.0, v.z());
        const Eigen::Vector2d hv = v.head<2>();
        const double hl = hv.norm();
        if (hl > 1e-12) v.head<2>() = hv * std::max(0.0, 1.0 - friction * into / hl);
    }
}

int DynamicFrame::advance(double seconds, Striker& s) {
    s.carried = false;
    if (!s.x.allFinite() || !s.v.allFinite() || !s.pull.allFinite()) return advance(seconds);  // never take in a NaN
    // A frame at rest isn't woken by a ball hanging still beside it.
    const bool still = atRest() && strikes_.empty() && s.v.norm() < 0.05;
    strikeCandidates_.clear();
    if (!still) {
        // The members the ball may reach in this time: neither it nor the frame can move further than this.
        const double g = model_.gravity.norm();
        const double reach = s.radius + 0.3 + s.v.norm() * seconds +
                             0.5 * (g + s.pull.norm() / s.mass) * seconds * seconds + fastest_ * seconds;
        for (std::uint32_t i = 0; i < el_.size(); ++i) {
            if (state_[i].failed || model_.members[i].panel >= 0) continue;  // (the ball meets the slab itself)
            const Section& sec = model_.sections[model_.members[i].section];
            const double wide = sec.width + (sec.pieces > 1 ? (sec.pieces - 1) * sec.pitch : 0.0);
            const double r = 0.5 * std::hypot(sec.depth, wide) + reach;
            const Eigen::Vector3d& a = x_[el_[i].n0];
            const Eigen::Vector3d& b = x_[el_[i].n1];
            if (((s.x.array() < a.cwiseMin(b).array() - r) || (s.x.array() > a.cwiseMax(b).array() + r)).any())
                continue;
            strikeCandidates_.push_back(i);
        }
        strikePanels_.clear();
        for (std::size_t p = 0; p < model_.panels.size(); ++p) {
            if (!panelActive_[p]) continue;
            const auto& c = model_.panels[p];
            Eigen::Vector3d lo = x_[c[0]], hi = x_[c[0]];
            for (int k = 1; k < 4; ++k) lo = lo.cwiseMin(x_[c[k]]), hi = hi.cwiseMax(x_[c[k]]);
            const double r = reach + model_.panelThickness + std::abs(model_.panelLift);
            if (((s.x.array() < lo.array() - r) || (s.x.array() > hi.array() + r)).any()) continue;
            strikePanels_.push_back(static_cast<std::uint32_t>(p));
        }
    } else {
        strikePanels_.clear();
    }
    if (strikeCandidates_.empty() && strikePanels_.empty()) {
        for (const StrikeContact& c : strikes_) endBlow(c, s.radius);
        strikes_.clear();
        return advance(seconds);
    }
    s.carried = true;
    if (atRest() && strikes_.empty()) {
        // A frame at rest isn't stepped for a ball passing near it: the ball goes on alone, in steps short enough
        // to catch the moment it touches, and only then wakes the frame.
        auto touching = [&] {
            double pen, L, sa;
            Eigen::Matrix3d E;
            Eigen::Vector3d n, p;
            for (const std::uint32_t i : strikeCandidates_)
                if (strikeGeometry(s, i, pen, E, L, n, p, sa) && pen > 0) return true;
            double w[4], area;
            Eigen::Vector3d z;
            for (const std::uint32_t q : strikePanels_)
                if (panelGeometry(s, q, pen, n, p, w, z, area) && pen > 0) return true;
            return false;
        };
        const double h = std::min(stableDt_, 0.002);
        while (seconds > 1e-12 && !touching()) {
            const double dt = std::min(h, seconds);
            s.move(dt, model_.gravity);
            seconds -= dt;
        }
        if (seconds <= 1e-12) return 0;
    }
    wake();
    striker_ = &s;
    const int steps = advance(seconds);
    striker_ = nullptr;
    return steps;
}

bool DynamicFrame::strikeGeometry(const Striker& s, std::uint32_t i, double& pen, Eigen::Matrix3d& E, double& L,
                                  Eigen::Vector3d& n, Eigen::Vector3d& p, double& sa) const {
    if (state_[i].failed) return false;
    const Section& sec = model_.sections[model_.members[i].section];
    const double hy = 0.5 * sec.depth;
    const double hz = 0.5 * (sec.width + (sec.pieces > 1 ? (sec.pieces - 1) * sec.pitch : 0.0));
    if (hy <= 0 || hz <= 0) return false;
    Eigen::Vector3d a, b;
    memberFrame(i, a, b, E);
    L = (b - a).norm();
    if (L < 1e-6) return false;
    // The member as a box between its end nodes, its section's outline across.
    const double R = s.radius;
    Eigen::Vector3d loc = E.transpose() * (s.x - a);
    loc.y() -= sec.offset;
    // A folded member's kink stands out of line: its box is shifted sideways by the fold, most at the kink.
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();
    const DynamicMemberState& st = state_[i];
    if (st.folded && st.foldDepth > 0) {
        const double f = std::clamp(loc.x() / L, 0.0, 1.0);
        const double tent = f < st.foldAt ? f / st.foldAt : (1.0 - f) / (1.0 - st.foldAt);
        shift = Eigen::Vector3d(0, st.foldDir.x(), st.foldDir.y()) * (st.foldDepth * tent);
        loc -= shift;
    }
    const Eigen::Vector3d near = loc.cwiseMax(Eigen::Vector3d(0, -hy, -hz)).cwiseMin(Eigen::Vector3d(L, hy, hz));
    Eigen::Vector3d nl = loc - near;
    const double dist = nl.norm();
    if (dist > 1e-9) {
        pen = R - dist;
        nl /= dist;
    } else {  // the centre is inside: out through the nearer side
        const double dy = hy - std::abs(loc.y()), dz = hz - std::abs(loc.z());
        if (dy < dz) {
            nl = Eigen::Vector3d(0, loc.y() < 0 ? -1 : 1, 0);
            pen = R + dy;
        } else {
            nl = Eigen::Vector3d(0, 0, loc.z() < 0 ? -1 : 1);
            pen = R + dz;
        }
    }
    n = E * nl;
    p = a + E * (near + shift);
    sa = std::clamp(loc.x() / L, 0.0, 1.0);
    return true;
}

bool DynamicFrame::panelGeometry(const Striker& s, std::size_t q, double& pen, Eigen::Vector3d& n, Eigen::Vector3d& pt,
                                 double w[4], Eigen::Vector3d& z, double& area) const {
    if (!panelActive_[q]) return false;
    const auto& c = model_.panels[q];
    const Eigen::Vector3d X = 0.5 * ((x_[c[1]] - x_[c[0]]) + (x_[c[2]] - x_[c[3]]));
    const Eigen::Vector3d Y = 0.5 * ((x_[c[3]] - x_[c[0]]) + (x_[c[2]] - x_[c[1]]));
    const double lx = X.norm(), ly = Y.norm();
    if (lx < 0.1 || ly < 0.1) return false;
    // Up is the face that was up as built, whichever way it now faces.
    const Eigen::Vector3d built = ((x0_[c[1]] - x0_[c[0]]) + (x0_[c[2]] - x0_[c[3]]))
                                      .cross((x0_[c[3]] - x0_[c[0]]) + (x0_[c[2]] - x0_[c[1]]));
    z = X.cross(Y);
    if (z.squaredNorm() < 1e-12) return false;
    if (built.z() < 0) z = -z;  // its corners run the other way round (as ADestructBuilding::SlabTransform)
    z.normalize();
    const Eigen::Vector3d xa = X / lx, ya = z.cross(xa);
    const Eigen::Vector3d mid = 0.25 * (x_[c[0]] + x_[c[1]] + x_[c[2]] + x_[c[3]]) + model_.panelLift * z;
    const Eigen::Vector3d h(0.5 * lx, 0.5 * ly, 0.5 * model_.panelThickness);
    const Eigen::Vector3d d = s.x - mid;
    const Eigen::Vector3d loc(d.dot(xa), d.dot(ya), d.dot(z));
    const Eigen::Vector3d near = loc.cwiseMax(-h).cwiseMin(h);
    Eigen::Vector3d nl = loc - near;
    const double dist = nl.norm();
    if (dist > 1e-9) {
        pen = s.radius - dist;
        nl /= dist;
    } else {  // the centre is inside: out through the nearest face
        const Eigen::Vector3d gap = h - loc.cwiseAbs();
        int k = 0;
        gap.minCoeff(&k);
        nl = Eigen::Vector3d::Zero();
        nl[k] = loc[k] < 0 ? -1 : 1;
        pen = s.radius + gap[k];
    }
    n = nl.x() * xa + nl.y() * ya + nl.z() * z;
    pt = mid + near.x() * xa + near.y() * ya + near.z() * z;
    const double u = std::clamp(0.5 + near.x() / lx, 0.0, 1.0), v = std::clamp(0.5 + near.y() / ly, 0.0, 1.0);
    w[0] = (1 - u) * (1 - v);
    w[1] = u * (1 - v);
    w[2] = u * v;
    w[3] = (1 - u) * v;
    area = lx * ly;
    return true;
}

void DynamicFrame::foldArms(const Element& e, const DynamicMemberState& st, double& a, double& b) const {
    a = st.foldAt * e.L0;
    b = e.L0 - a;
}

double DynamicFrame::foldedLength(const Element& e, const DynamicMemberState& st, double d) const {
    double a, b;
    foldArms(e, st, a, b);
    d = std::min(d, 0.95 * std::min(a, b));
    return std::sqrt(a * a - d * d) + std::sqrt(b * b - d * d);
}

bool DynamicFrame::memberKink(std::uint32_t i, Eigen::Vector3d& kink) const {
    if (i >= state_.size() || !state_[i].folded || state_[i].failed) return false;
    const DynamicMemberState& st = state_[i];
    Eigen::Vector3d a, b;
    Eigen::Matrix3d E;
    memberFrame(i, a, b, E);
    kink = a + st.foldAt * (b - a) + E * Eigen::Vector3d(0, st.foldDir.x(), st.foldDir.y()) * st.foldDepth;
    return true;
}

void DynamicFrame::breakPanel(std::size_t p) {
    if (p >= panelActive_.size() || !panelActive_[p]) return;
    panelActive_[p] = 0;
    for (const std::uint32_t mi : panelMembers_[p]) removeMember(mi, FailureMode::None, DynamicEvent::Kind::Removed);
    dropPanelLoad(p);
    for (const auto& run : panelEdges_[p])
        for (const std::uint32_t mi : run) {
            if (braced_[mi] == 0) continue;
            if (--braced_[mi] == 0 && !state_[mi].failed) setElementProperties(mi);
        }
    stabilityDirty_ = true;
    wake();
}

Eigen::Vector3d DynamicFrame::strike(Striker& s, double dt) {
    const std::size_t nN = x_.size();
    if (fstrike_.size() < nN) {
        fstrike_.resize(nN, Eigen::Vector3d::Zero());
        mstrike_.resize(nN, Eigen::Vector3d::Zero());
    }
    for (StrikeContact& k : strikes_) k.touching = false;
    const double R = s.radius;
    const double inf = std::numeric_limits<double>::infinity();

    // Where the ball touches members (each as a box between its end nodes, its section's outline across) and floor
    // panels (as boxes of the slab's thickness).
    struct Hit {
        std::uint32_t index;  // member, or panel | kPanelHit
        Eigen::Matrix3d E;
        Eigen::Vector3d n, p;  // normal from what is struck towards the ball; nearest point on it
        double L, sa, pen, share;
        double w[4];          // panels: the corners' shares
        Eigen::Vector3d z;    // panels: the normal, up as built
        double area;          // panels: m^2
    };
    std::vector<Hit> hits;
    for (const std::uint32_t i : strikeCandidates_) {
        Hit h{i, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0, 1.0,
              {0, 0, 0, 0}, Eigen::Vector3d::UnitZ(), 0.0};
        if (strikeGeometry(s, i, h.pen, h.E, h.L, h.n, h.p, h.sa) && h.pen > 0) hits.push_back(h);
    }
    for (const std::uint32_t q : strikePanels_) {
        Hit h{q | kPanelHit, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.0, 0.0, 0.0,
              1.0, {0, 0, 0, 0}, Eigen::Vector3d::UnitZ(), 0.0};
        if (panelGeometry(s, q, h.pen, h.n, h.p, h.w, h.z, h.area) && h.pen > 0) hits.push_back(h);
    }
    // Parts meeting at a joint (a column's two storeys, a beam's end against its column, a slab on its beam) show
    // the ball the same surface: hits on one side within the ball's radius of each other share one contact force.
    const double sameSide = std::cos(30.0 * kPi / 180.0);
    for (Hit& h : hits) {
        int count = 0;
        for (const Hit& o : hits)
            if (o.n.dot(h.n) > sameSide && (o.p - h.p).norm() < R) ++count;
        h.share = 1.0 / std::max(count, 1);
    }
    auto nodeMass = [&](std::uint32_t nd) { return fixed_[nd] == kFixAll ? inf : m_[nd] + addedMass_[nd] + scaleMass_[nd]; };
    auto blowFor = [&](std::uint32_t index) -> StrikeContact& {
        std::size_t ki = 0;
        while (ki < strikes_.size() && strikes_[ki].member != index) ++ki;
        if (ki == strikes_.size()) {
            strikes_.push_back({index, 0.0, false});
            ++s.blows;
        }
        strikes_[ki].touching = true;
        return strikes_[ki];
    };
    // Crushing at sigma over the sphere's cap pressed in d deep, and the depth at which it reaches a force.
    auto crushForce = [&](double sigma, double d) {
        d = std::min(d, R);
        return sigma * kPi * (2 * R * d - d * d);
    };
    auto crushDepth = [&](double sigma, double f) {
        const double c = f / (sigma * kPi);
        return c >= R * R ? R : R - std::sqrt(R * R - c);
    };
    // The contact force from the depth now and the deepest crush so far: crushing on the way in, elastic on the
    // way out (stiffness 2 E a, a the crater's radius), never stiffer than kcap.
    auto contactForce = [&](StrikeContact& k, double pen, double sigma, double E, double kcap) {
        if (pen >= k.depth) {
            k.depth = pen;
            return crushForce(sigma, pen);
        }
        const double d = std::min(k.depth, R);
        const double ac = std::sqrt(std::max(0.0, 2 * R * d - d * d));
        const double ku = std::min(std::max(2 * E * ac, 2 * kPi * R * sigma), kcap);
        return std::max(0.0, crushForce(sigma, k.depth) - ku * (k.depth - pen));
    };

    Eigen::Vector3d fball = Eigen::Vector3d::Zero();
    for (const Hit& h : hits) {
        if (h.index & kPanelHit) {
            // A floor panel.
            const std::size_t q = h.index & ~kPanelHit;
            if (!panelActive_[q]) continue;
            const auto& c = model_.panels[q];
            const bool timber = model_.panelMaterial == MaterialKind::Timber;
            const double t = model_.panelThickness;
            const double mq = std::max(1.0, 0.25 * h.area * t * model_.panelDensity);  // the part under the ball
            StrikeContact& k = blowFor(h.index);
            const bool face = std::abs(h.n.dot(h.z)) > 0.7;
            if (!face) k.w = k.wv = 0;
            // The ball meets the slab under it (face on) or the panel's edge, on the corners' masses.
            double inv = 1.0 / s.mass;
            if (face) {
                inv += 1.0 / mq;
            } else {
                for (int j = 0; j < 4; ++j) {
                    const double mc = nodeMass(c[j]);
                    if (h.w[j] > 0 && std::isfinite(mc)) inv += h.w[j] * h.w[j] * h.share * h.share / std::max(mc, 1e-6);
                }
            }
            const double meff = std::min(s.mass, 1.0 / inv);
            const double kcap = 0.5 * meff / (dt * dt);
            double sigma = timber ? kBoardCrush : model_.panelStrength;
            if (sigma <= 0) sigma = 30e6;
            sigma = std::min(sigma, kcap / (2 * kPi * R));
            const double Ec = timber ? 10e9 : 4700.0 * std::sqrt(std::max(1.0, model_.panelStrength / 1e6)) * 1e6;
            const double fn = contactForce(k, h.pen - k.w, sigma, Ec, kcap) * h.share;
            Eigen::Vector3d vs = Eigen::Vector3d::Zero();
            for (int j = 0; j < 4; ++j) vs += h.w[j] * v_[c[j]];
            if (face) vs -= k.wv * h.n;
            const Eigen::Vector3d vrel = s.v - vs;
            const Eigen::Vector3d vt = vrel - vrel.dot(h.n) * h.n;
            const double vtl = vt.norm();
            Eigen::Vector3d Ft = Eigen::Vector3d::Zero();
            if (vtl > 1e-9) Ft = -vt / vtl * std::min(s.friction * fn, 0.5 * meff * vtl / dt);
            // What reaches the corners: the slab's bending (face on), or the contact itself (an edge).
            double bear = fn;
            if (face) {
                // The slab under the ball: its stiffness as a plate of the panel's shorter span under a point load
                // (never stiffer than the step allows), yielding at the fan's load, punching through at its shear.
                const double span = std::sqrt(h.area);
                const double D = (timber ? 1.0 : 0.5) * Ec * t * t * t / (12 * (1 - 0.2 * 0.2));
                const double ks = std::min(D / (0.0116 * span * span), 0.5 * mq / (dt * dt));
                const double dc = std::min(k.depth, R);
                const double ac = std::sqrt(std::max(0.0, 2 * R * dc - dc * dc));
                const double dd = punchDepth_;
                const double punch = punchStress_ * 2.0 * kPi * (ac + 0.5 * dd) * dd;
                const double fan = timber ? punch : 2.0 * kPi * kSlabSteelRatio * t * kSlabSteelYield * 0.9 * dd;
                double Rs = ks * (k.w - k.wp);
                if (std::abs(Rs) > fan && fan < punch) {  // it bends on plastically
                    k.wp = k.w - std::copysign(fan, Rs) / ks;
                    Rs = std::copysign(fan, Rs);
                }
                const bool broken = std::abs(Rs) >= punch || std::abs(k.wp) > 0.5 * t;
                if (broken) {
                    s.peakForce = std::max(s.peakForce, std::min(std::abs(Rs), std::min(fan, punch)));
                    s.v = (s.mass * s.v + mq * vs) / (s.mass + mq);
                    ++s.broken;
                    for (std::size_t ki = 0; ki < strikes_.size(); ++ki)
                        if (strikes_[ki].member == h.index) {
                            strikes_.erase(strikes_.begin() + static_cast<std::ptrdiff_t>(ki));
                            break;
                        }
                    breakPanel(q);
                    continue;
                }
                const double damp = 2 * 0.05 * std::sqrt(ks * mq);  // 5 % of critical
                k.wv += dt * (fn - Rs - damp * k.wv) / mq;
                k.w += dt * k.wv;
                bear = Rs;
            }
            s.peakForce = std::max(s.peakForce, std::abs(bear));
            const Eigen::Vector3d onCorners = -bear * h.n - Ft;
            for (int j = 0; j < 4; ++j) {
                fstrike_[c[j]] += h.w[j] * onCorners;
                strikeNodes_.push_back(c[j]);
            }
            fball += fn * h.n + Ft;
            continue;
        }

        const std::uint32_t i = h.index;
        if (state_[i].failed) continue;
        const Member& mem = model_.members[i];
        const Section& sec = model_.sections[mem.section];
        StrikeContact& k = blowFor(i);

        // How the force reaches the ends: as on a beam fixed at both ends, or simply supported when an end is
        // pinned or has let go, or the member has folded (hinges at its ends).
        const Element& e = el_[i];
        DynamicMemberState& st = state_[i];
        const std::uint32_t n0 = e.n0, n1 = e.n1;
        const double L = h.L, sa = st.folded ? st.foldAt : h.sa, pa = sa * L, pb = L - pa;
        const bool simple = e.pinned != 0 || st.released[0] || st.released[1] || st.folded;
        const double w0 = simple ? pb / L : pb * pb * (3 * pa + pb) / (L * L * L);
        const double w1 = simple ? pa / L : pa * pa * (pa + 3 * pb) / (L * L * L);
        // The contact may be no stiffer than the explicit step allows for the lighter side: the ball, or the
        // node that takes the larger share of the force.
        const double meff = std::min(
            {s.mass, nodeMass(n0) / std::max(w0 * h.share, 1e-6), nodeMass(n1) / std::max(w1 * h.share, 1e-6)});
        const double kcap = 0.5 * meff / (dt * dt);
        const Material& mat = model_.materials[mem.material];
        double sigma = mat.kind == MaterialKind::Steel ? mat.fy : mat.fc;
        if (mat.kind == MaterialKind::Timber) sigma *= 0.2;  // across the grain
        if (sigma <= 0) sigma = 30e6;
        sigma = std::min(sigma, kcap / (2 * kPi * R));
        const double depthBefore = k.depth;
        double fn = contactForce(k, h.pen, sigma, mat.E, kcap) * h.share;

        // The plastic mechanism under the ball: hinges at the ends and under it, 2 Mp L / (a b) (Mp L / (a b) when
        // simply supported), Mp with the member's axial force (a brick pier rocks on its thickness).
        const double N = st.axial;
        const double kc = (simple && !st.folded ? 1.0 : 2.0) * L / (std::max(pa, 0.05 * L) * std::max(pb, 0.05 * L));
        // As elementForces: a member never drops below 5 % of its plastic moment (masonry in tension has none).
        const double mpy = std::max(0.05 * e.Mpy, momentCapacity(e.Mpy, e.Mby, e.Nby, e.Nsquash, e.Nt, N, e.rockY));
        const double mpz = std::max(0.05 * e.Mpz, momentCapacity(e.Mpz, e.Mbz, e.Nbz, e.Nsquash, e.Nt, N, e.rockZ));
        const bool attached = !st.released[0] && !st.released[1];
        if (st.folded) {
            // The kink gives way when the ball pushes the member across with more than the mechanism's load that
            // way, less the push the axial force gives it through the kink's offset (more, in tension: the arms
            // pulled straight). It goes the way it is pushed, so a folded member struck from another side folds
            // that way too. Hinges at the kink and both ends; an end that has let go is a hinge already.
            double fa, fb;
            foldArms(e, st, fa, fb);
            const Eigen::Vector3d push = -h.n;  // on the member
            const Eigen::Vector2d across(push.dot(h.E.col(1)), push.dot(h.E.col(2)));
            const double along = across.norm();  // how squarely the ball pushes across the member
            if (along > 0.3) {
                const Eigen::Vector2d dir = across / along;
                const double kf = (attached ? 2.0 : 1.0) * e.L0 / (fa * fb);
                const double mech = 1.0 / std::hypot(dir.x() / (kf * mpz), dir.y() / (kf * mpy));
                const double dd = std::min(st.foldDepth, 0.9 * std::min(fa, fb));
                const double lever = dd * (1.0 / std::sqrt(fa * fa - dd * dd) + 1.0 / std::sqrt(fb * fb - dd * dd));
                const double resist = std::max(0.05 * mech, mech + N * lever * st.foldDir.dot(dir));
                if (fn * along > resist) {
                    const double deq = crushDepth(sigma, resist / along / h.share);
                    const Eigen::Vector2d kink = st.foldDir * st.foldDepth + dir * (std::max(0.0, h.pen - deq) * along);
                    const double depth = kink.norm();
                    if (depth > 1e-9) st.foldDir = kink / depth;
                    st.foldDepth = std::min(depth, 0.95 * std::min(fa, fb));
                    k.depth = std::max(depthBefore, deq);  // the ball crushes in no further than that force takes
                    fn = resist / along;
                }
            }
        }
        const Eigen::Vector3d vm = (1 - sa) * v_[n0] + sa * v_[n1];
        const Eigen::Vector3d vrel = s.v - vm;
        const Eigen::Vector3d vt = vrel - vrel.dot(h.n) * h.n;
        const double vtl = vt.norm();
        Eigen::Vector3d F = fn * h.n;  // on the ball
        if (vtl > 1e-9) F -= vt / vtl * std::min(s.friction * fn, 0.5 * meff * vtl / dt);

        // Does the member break out under it, or fold?
        Eigen::Vector3d P = -F;  // on the member
        const Eigen::Vector3d e1 = h.E.col(0);
        Eigen::Vector3d Pa = P.dot(e1) * e1, Pt = P - Pa;
        if (attached) {
            const double Py = Pt.dot(h.E.col(1)), Pz = Pt.dot(h.E.col(2));
            const double rmax = std::max(w0, w1);
            const double vy = std::max(1.0, shearCapacity(e.Vy, e.Vcy, e.A, N, e.friction));
            const double vz = std::max(1.0, shearCapacity(e.Vz, e.Vcz, e.A, N, e.friction));
            const double us = std::hypot(rmax * Py / vy, rmax * Pz / vz);
            const double um = st.folded ? 0.0 : std::hypot(Py / std::max(1.0, kc * mpz), Pz / std::max(1.0, kc * mpy));
            // Steel bends: past the mechanism's load it folds where it is struck (not too near an end) and stays
            // in the frame. Everything else, and shear, breaks it out.
            const bool folds = mat.kind == MaterialKind::Steel && um > 1.0 && um >= us && e.L0 > 1.0;
            if (folds) {
                st.folded = true;
                st.foldAt = std::clamp(h.sa, 0.15, 0.85);
                st.foldDir = Eigen::Vector2d(Py, Pz).normalized();
                st.foldDepth = 0;
                events_.push_back({time_, i, DynamicEvent::Kind::Folded, FailureMode::Bending, -1});
                ++s.broken;
                // It folded at its strength: the force grew past that within this step.
                fn /= um;
                F *= 1.0 / um;
                P = -F;
                Pa = P.dot(e1) * e1;
                Pt = P - Pa;
                stabilityDirty_ = true;
            } else if (std::max(us, um) > 1.0) {
                // It breaks out, and the ball carries the broken piece on: they share their momentum.
                const double mm = std::max(0.0, sec.massPerLength * e.L0 * st.remaining);
                // The force grew past the member's strength within this step: it broke at its strength (and this
                // step's force never acts), at the share phi of the way from the last step's force to this one's.
                // The ball takes each step's force from where it is at the step's start: over the blow that gave it
                // half the last step's force too little, and the last step's force whole where it went on for only
                // phi of the step. (Not made up, the ball came out of a column at 1.55-1.66 m/s by where in a step
                // the break fell, 1.60 by its momentum.)
                const double strength = fn / std::max(us, um);
                Eigen::Vector3d vb = s.v;
                if (k.force < strength && strength < fn) {
                    const double phi = (strength - k.force) / (fn - k.force);
                    vb -= 0.5 * dt * (k.force - (k.force + strength) * phi) / s.mass * h.n;
                }
                const Eigen::Vector3d vc = (s.mass * vb + mm * vm) / (s.mass + mm);
                s.peakForce = std::max(s.peakForce, strength);
                for (std::size_t ki = 0; ki < strikes_.size(); ++ki)
                    if (strikes_[ki].member == i) {
                        strikes_.erase(strikes_.begin() + static_cast<std::ptrdiff_t>(ki));
                        break;
                    }
                breakMember(i, us >= um ? FailureMode::Shear : FailureMode::Bending);
                if (!events_.empty() && events_.back().member == i)
                    events_.back().velocity[0] = events_.back().velocity[1] = vc;
                s.v = vc;
                ++s.broken;
                continue;
            }
        }
        s.peakForce = std::max(s.peakForce, fn);
        k.force = fn;
        // The frame takes it at the member's ends: the equivalent nodal forces and moments of a point load.
        fstrike_[n0] += w0 * Pt + (pb / L) * Pa;
        fstrike_[n1] += w1 * Pt + (pa / L) * Pa;
        if (!simple) {
            const Eigen::Vector3d turn = e1.cross(Pt);
            mstrike_[n0] += (pa * pb * pb / (L * L)) * turn;
            mstrike_[n1] -= (pa * pa * pb / (L * L)) * turn;
        }
        strikeNodes_.push_back(n0);
        strikeNodes_.push_back(n1);
        fball += F;
    }
    // Blows that are over leave their craters.
    for (std::size_t ki = 0; ki < strikes_.size();) {
        if (strikes_[ki].touching) {
            ++ki;
            continue;
        }
        const StrikeContact c = strikes_[ki];
        strikes_.erase(strikes_.begin() + static_cast<std::ptrdiff_t>(ki));
        endBlow(c, R);
    }
    return fball;
}

void DynamicFrame::endBlow(const StrikeContact& c, double radius) {
    if ((c.member & kPanelHit) || state_[c.member].failed || c.depth <= 0) return;
    const double d = std::min(c.depth, radius);
    const double a = std::sqrt(std::max(0.0, 2 * radius * d - d * d));
    const double A = model_.sections[model_.members[c.member].section].A;
    if (A > 0) setMemberRemaining(c.member, state_[c.member].remaining - (4.0 / 3.0) * a * d / A);
}

int DynamicFrame::advance(double seconds) {
    idle(seconds);
    if (atRest()) return 0;
    // Equal steps, none longer than the stable one; if that shrinks (the frame changed), what is left is split again.
    // (Whole stable steps and a short one for the rest, the contacts, sized to most of what the stable step leaves,
    // were stable at each step size but not at the two in turn: a column piece standing on a slab, advanced 0.5 ms
    // at a time in steps of 0.36 and 0.14 ms, bounced on it at up to 170 times its weight and fell over, and the game
    // ended every frame on such a step.)
    int steps = 0;
    double left = seconds;
    while (left > 1e-12) {
        const int n = std::max(1, static_cast<int>(std::ceil(left / stableDt_ - 1e-9)));
        const double dt = left / n;
        for (int k = 0; k < n; ++k) {
            step(dt);
            ++steps;
            left = k + 1 < n ? left - dt : 0.0;
            if (stableDt_ < dt) break;
        }
    }
    return steps;
}

}  // namespace dc::structure

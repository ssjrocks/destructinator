// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/DynamicFrame.h"

#include "Core/Parallel.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>

namespace dc::structure {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::uint32_t kNone = std::numeric_limits<std::uint32_t>::max();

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

std::uint64_t cellKey(long cx, long cy) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32) |
           static_cast<std::uint32_t>(cy);
}

double sectionRadius(const Section& s) { return std::max(0.05, 0.5 * std::max(s.depth, s.width)); }

// What a flat-sided contact does to a node's spin: members aren't the spheres their nodes stand for, so
// turning one on a face means tipping it over an edge, which takes up to the contact force times the
// half-width. Below that the face holds it (taking at most a share of the spin each step, so it stays stable).
Eigen::Vector3d rollingResistance(const Eigen::Vector3d& w, double fn, double radius, double J, double dt,
                                  double stop) {
    const double wl = w.norm();
    if (wl < 1e-12) return Eigen::Vector3d::Zero();
    return -w / wl * std::min(fn * radius, stop * J * wl / dt);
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
    massWake_.assign(nN, 0.0);
    fcontact_.assign(nN, Eigen::Vector3d::Zero());
    mcontact_.assign(nN, Eigen::Vector3d::Zero());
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
    for (std::uint32_t n = 0; n < nN; ++n) origin_[n] = n;
    hasContact_.assign(nN, 0);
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

    rebuildTopology();

    // Panels: their edge members, and a hash cell about the size of the largest panel.
    const std::size_t nP = model.panels.size();
    panelEdges_.assign(nP, {kNone, kNone, kNone, kNone});
    panelActive_.assign(nP, 1);
    panelCorner_.assign(nN, 0);
    double extent = 1.0;
    for (std::size_t p = 0; p < nP; ++p) {
        const auto& c = model.panels[p];
        for (int k = 0; k < 4; ++k) {
            panelCorner_[c[k]] = 1;
            const std::uint32_t a = c[k], b = c[(k + 1) % 4];
            for (std::uint32_t s = nodeAdjStart_[a]; s < nodeAdjStart_[a + 1]; ++s) {
                const std::uint32_t mi = nodeAdj_[s] >> 1;
                const Element& e = el_[mi];
                if ((e.n0 == a && e.n1 == b) || (e.n0 == b && e.n1 == a)) {
                    panelEdges_[p][k] = mi;
                    break;
                }
            }
            extent = std::max(extent, (x0_[b] - x0_[a]).head<2>().cwiseAbs().maxCoeff());
        }
    }
    cellSize_ = extent;
    // A slab braces the beams it sits on against sideways (weak-axis) buckling.
    for (std::size_t p = 0; p < nP; ++p)
        for (std::uint32_t mi : panelEdges_[p])
            if (mi != kNone) ++braced_[mi];
    floorPanels_.assign(braced_.begin(), braced_.end());
    for (std::size_t i = 0; i < nM; ++i)
        if (braced_[i] && !state_[i].failed) setElementProperties(i);
    // Punching shear of the slab (ACI 318-19 22.6.5.2: 0.33 sqrt(f'c) on a perimeter d/2 out from the load).
    punchStress_ = 0.33 * std::sqrt(model.panelStrength / 1e6) * 1e6;
    punchDepth_ = 0.8 * model.panelThickness;
    updatePanels();
}

void DynamicFrame::setElementProperties(std::size_t i) {
    const Member& mem = model_.members[i];
    const Section& s = model_.sections[mem.section];
    const Material& mat = model_.materials[mem.material];
    Element& e = el_[i];
    const double r = state_[i].remaining;
    e.EA = mat.E * s.A * r;
    e.GJ = mat.G * s.J * r;
    e.EIy = mat.E * s.Iy * r;
    e.EIz = mat.E * s.Iz * r;
    e.Nt = s.Nt * r;
    e.Nsquash = s.Nc * r;
    const double I = braced_[i] ? std::max(s.Iy, s.Iz) : std::min(s.Iy, s.Iz);
    const double Ncr = kPi * kPi * mat.E * I * r / (e.L0 * e.L0);
    e.NcEff = 1.0 / (1.0 / e.Nsquash + 1.0 / Ncr);
    e.Mpy = s.My * r;
    e.Mpz = s.Mz * r;
    e.Nby = s.Nby * r;
    e.Mby = s.Mby * r;
    e.Nbz = s.Nbz * r;
    e.Mbz = s.Mbz * r;
    e.Vy = s.Vy * r;
    e.Vz = s.Vz * r;
    e.Vcy = s.Vcy * r;
    e.Vcz = s.Vcz * r;
    e.A = s.A * r;
    auto pick = [](double own, double fallback) { return own > 0 ? own : fallback; };
    e.rotCap = pick(mat.rotationCapacity, settings_.rotationCapacity);
    e.ductility = pick(mat.tensionDuctility, settings_.tensionDuctility);
    e.residual = pick(mat.residualCompression, settings_.residualBuckling);
    e.crush = pick(mat.crushStrain, settings_.crushStrain);
    e.softRot = mat.softeningRotation > 0 ? mat.softeningRotation : std::numeric_limits<double>::infinity();
    e.softMoment = mat.residualMoment;
}

void DynamicFrame::rebuildTopology() {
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
    if (!panelActive_.empty()) updatePanels();
    updateStability();
    topologyDirty_ = stabilityDirty_ = false;
}

void DynamicFrame::updatePanels() {
    for (std::size_t p = 0; p < panelEdges_.size(); ++p) {
        if (!panelActive_[p]) continue;
        const auto& c = model_.panels[p];
        bool edge[4];
        for (int k = 0; k < 4; ++k) {
            const std::uint32_t mi = panelEdges_[p][k];
            const std::uint32_t a = c[k], b = c[(k + 1) % 4];
            edge[k] = mi != kNone && !state_[mi].failed &&
                      ((el_[mi].n0 == a && el_[mi].n1 == b) || (el_[mi].n0 == b && el_[mi].n1 == a));
        }
        // A slab spans one way between two opposite edges, or both ways.
        if ((edge[0] && edge[2]) || (edge[1] && edge[3])) continue;
        panelActive_[p] = 0;
        for (std::uint32_t mi : panelEdges_[p]) {
            if (mi == kNone) continue;
            // The slab falls (it becomes debris): its floor load and mass leave the beams it bore on, each of
            // which carried an equal share for every slab it bordered.
            if (floorPanels_[mi] > 0 && !state_[mi].failed) dropFloorLoad(mi, 1.0 / floorPanels_[mi]);
            if (braced_[mi] == 0) continue;
            if (--braced_[mi] == 0 && !state_[mi].failed) setElementProperties(mi);
        }
    }
}

void DynamicFrame::dropFloorLoad(std::uint32_t i, double share) {
    const Eigen::Vector3d& w = model_.members[i].lineLoad;
    const double g = model_.gravity.norm();
    const double dm = g > 0 ? share * std::max(0.0, w.dot(model_.gravity / g)) / g : 0.0;
    Element& e = el_[i];
    const Eigen::Vector3d dw = share * w;
    e.wDist -= dw;
    lineMass_[i] = std::max(0.0, lineMass_[i] - dm);
    const double half = 0.5 * dm * e.L0;
    for (std::uint32_t n : {e.n0, e.n1}) {
        m_[n] = std::max(0.0, m_[n] - half);
        physicalJ_[n] = std::max(0.0, physicalJ_[n] - half * e.L0 * e.L0 / 12.0);
        fext_[n] -= 0.5 * e.L0 * dw;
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
        const double L = e.L0, EI = std::max(e.EIy, e.EIz);
        // Gershgorin row sums of the element stiffness: translation and rotation rows.
        const double t = 2.0 * e.EA / L + 24.0 * EI / (L * L * L);
        const double rr = 6.0 * EI / L + 2.0 * e.GJ / L;
        kt[e.n0] += t; kt[e.n1] += t;
        kr[e.n0] += rr; kr[e.n1] += rr;
    }
    double w2 = 0;
    for (std::size_t n = 0; n < nN; ++n)
        if (m_[n] > 0 && fixed_[n] != kFixAll) w2 = std::max(w2, kt[n] / m_[n]);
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
    spinStop_.resize(nN);
    for (std::size_t n = 0; n < nN; ++n) {
        if (m_[n] <= 0) {
            contactW_[n] = slideStop_[n] = spinStop_[n] = 0;
            continue;
        }
        const double wt = kt[n] / m_[n], wr = kr[n] / J_[n];  // squared frequencies
        const double margin = std::max(0.05, 0.9 * (4.0 - dt * dt * wt - 2.0 * dt * (beta_ * wt + settings_.massDamping)));
        const double marginR = std::max(0.05, 0.9 * (4.0 - dt * dt * wr - 2.0 * dt * (beta_ * wr + settings_.massDamping)));
        const double y = -2.0 * zc + std::sqrt(4.0 * zc * zc + margin);  // y^2 + 4 zeta y = margin
        contactW_[n] = std::min(y / dt, 0.5 * wMax_);
        slideStop_[n] = std::clamp(0.5 * margin, 0.02, 0.5);
        spinStop_[n] = std::clamp(0.5 * marginR, 0.02, 0.5);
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
    Eigen::Vector3d e3 = e1.cross(0.5 * (t1.col(1) + t2.col(1)));
    if (e3.squaredNorm() < 1e-12) e3 = e1.cross(t1.col(2)).cross(e1);
    e3.normalize();
    axes.col(0) = e1;
    axes.col(1) = e3.cross(e1);
    axes.col(2) = e3;
}

void DynamicFrame::setNodeForce(std::uint32_t node, const Eigen::Vector3d& f) {
    // A frame at rest wakes only once the force has moved away from the one it came to rest under by more than
    // 1 N and 2 % of the node's weight: debris settling on a floor shares its weight a little differently
    // every step, and small changes going back and forth mustn't keep the frame (and the debris) awake.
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
    massWake_.push_back(0.0);
    fcontact_.push_back(Eigen::Vector3d::Zero());
    mcontact_.push_back(Eigen::Vector3d::Zero());
    m_.push_back(0.0);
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
    hasContact_.push_back(0);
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

void DynamicFrame::setNodeAddedMass(std::uint32_t node, double kg) {
    kg = std::max(0.0, kg);
    addedMass_[node] = kg;
    // As for forces: a frame at rest wakes once the mass has moved 2 % of the node's own (and 1 kg) away from
    // what it came to rest with.
    const bool big = std::abs(kg - massWake_[node]) > std::max(1.0, 0.02 * m_[node]);
    if (big || !atRest()) massWake_[node] = kg;
    if (big) {
        ++wakeStats_.mass;
        wake();
    }
}

void DynamicFrame::applyImpulse(std::uint32_t node, const Eigen::Vector3d& impulse) {
    if (m_[node] <= 0 || fixed_[node] == kFixAll) return;
    v_[node] += impulse / (m_[node] + addedMass_[node]);
    for (int k = 0; k < 3; ++k)
        if (fixed_[node] & (1u << k)) v_[node][k] = 0;
    ++wakeStats_.impulse;
    wake();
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
    Eigen::Vector3d e3 = e1.cross(0.5 * (t1.col(1) + t2.col(1)));
    if (e3.squaredNorm() < 1e-12) e3 = e1.cross(t1.col(2)).cross(e1);
    e3.normalize();
    const Eigen::Vector3d e2 = e3.cross(e1);
    Eigen::Matrix3d E;
    E.col(0) = e1;
    E.col(1) = e2;
    E.col(2) = e3;

    const Eigen::Vector3d th1 = rotationVector(E.transpose() * t1);
    const Eigen::Vector3d th2 = rotationVector(E.transpose() * t2);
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
    auto bending = [&](double& m1y, double& m1z, double& m2y, double& m2z) {
        const double a1y = def[2] - h[0].y, a1z = def[3] - h[0].z;
        const double a2y = def[5] - h[1].y, a2z = def[6] - h[1].z;
        m1z = e.EIz / L * (4 * a1z + 2 * a2z);
        m2z = e.EIz / L * (2 * a1z + 4 * a2z);
        m1y = e.EIy / L * (4 * a1y + 2 * a2y);
        m2y = e.EIy / L * (2 * a1y + 4 * a2y);
    };

    // Axial: elastic-perfectly-plastic. In tension it yields at Nt and stretches; in compression it
    // squashes at the squash load, or once buckled, folds at its residual buckling load.
    const double residual = e.residual * e.NcEff;
    const double compCap = st.buckled ? residual : e.Nsquash;
    double N = e.EA / L * (def[0] - st.plasticStretch);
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

    if (settings_.plasticHinges) {
        // Plastic moment under the axial force (the section's interaction, as in the static check).
        const double mpy = std::max(0.05 * e.Mpy, momentCapacity(e.Mpy, e.Mby, e.Nby, e.Nsquash, e.Nt, N));
        const double mpz = std::max(0.05 * e.Mpz, momentCapacity(e.Mpz, e.Mbz, e.Nbz, e.Nsquash, e.Nt, N));
        // A hinge past its softening rotation keeps only its residual moment.
        const double soft[2] = {std::hypot(h[0].y, h[0].z) > e.softRot ? e.softMoment : 1.0,
                                std::hypot(h[1].y, h[1].z) > e.softRot ? e.softMoment : 1.0};
        h[0].yielding = h[1].yielding = false;
        for (int iter = 0; iter < 4; ++iter) {
            bool changed = false;
            // Member end moments = deformation moments minus the fixed-end moments of the load.
            const double act[4] = {m1y - meq1y, m1z - meq1z, m2y - meq2y, m2z - meq2z};
            const double cap[4] = {mpy * soft[0], mpz * soft[0], mpy * soft[1], mpz * soft[1]};
            const double kRot[4] = {4 * e.EIy / L, 4 * e.EIz / L, 4 * e.EIy / L, 4 * e.EIz / L};
            double* plastic[4] = {&h[0].y, &h[0].z, &h[1].y, &h[1].z};
            for (int k = 0; k < 4; ++k) {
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
    {
        const double nU = N >= 0 ? N / e.Nt : -N / e.Nsquash;
        double mU = 0;
        for (int k = 0; k < 2; ++k) mU = std::max({mU, std::abs(st.my[k]) / e.Mpy, std::abs(st.mz[k]) / e.Mpz});
        const double bU = N < 0 ? -N / (st.buckled ? residual : e.NcEff) : 0.0;
        st.utilisation = std::max({nU + mU, bU, vy / shearCapacity(e.Vy, e.Vcy, e.A, N),
                                   vz / shearCapacity(e.Vz, e.Vcz, e.A, N)});
    }

    if (settings_.fracture) {
        Pending& pd = pending_[i];
        const bool free0 = st.released[0], free1 = st.released[1];
        const double rot0 = std::hypot(h[0].y, h[0].z), rot1 = std::hypot(h[1].y, h[1].z);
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
        if (!(free0 && free1)) {
            if (!st.buckled && -N > e.NcEff * (1.0 + 1e-9)) {
                st.buckled = true;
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
            } else if (vy > shearCapacity(e.Vy, e.Vcy, e.A, N) || vz > shearCapacity(e.Vz, e.Vcz, e.A, N)) {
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
            return;
        }
    }

    // Stiffness-proportional damping on the deformation rates.
    const double Nd = N + beta_ * e.EA / L * rate[0];
    const double Td = st.torsion + beta_ * e.GJ / L * (rate[4] - rate[1]);
    const double d1z = beta_ * e.EIz / L * (4 * rate[3] + 2 * rate[6]);
    const double d2z = beta_ * e.EIz / L * (2 * rate[3] + 4 * rate[6]);
    const double d1y = beta_ * e.EIy / L * (4 * rate[2] + 2 * rate[5]);
    const double d2y = beta_ * e.EIy / L * (2 * rate[2] + 4 * rate[5]);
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

void DynamicFrame::findPanelContacts(double dt) {
    const std::size_t nN = x_.size(), nP = model_.panels.size();
    panelCells_.clear();
    for (std::size_t p = 0; p < nP; ++p) {
        if (!panelActive_[p]) continue;
        const auto& c = model_.panels[p];
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        for (int k = 0; k < 4; ++k)
            for (int a = 0; a < 2; ++a) {
                lo[a] = std::min(lo[a], x_[c[k]][a]);
                hi[a] = std::max(hi[a], x_[c[k]][a]);
            }
        const long cx0 = std::lround(std::floor(lo[0] / cellSize_));
        const long cx1 = std::lround(std::floor(hi[0] / cellSize_));
        const long cy0 = std::lround(std::floor(lo[1] / cellSize_));
        const long cy1 = std::lround(std::floor(hi[1] / cellSize_));
        if ((cx1 - cx0 + 1) * (cy1 - cy0 + 1) > 64) continue;  // torn far apart: no longer a floor
        for (long cx = cx0; cx <= cx1; ++cx)
            for (long cy = cy0; cy <= cy1; ++cy)
                panelCells_.emplace_back(cellKey(cx, cy), static_cast<std::uint32_t>(p));
    }
    std::sort(panelCells_.begin(), panelCells_.end());

    const double half = 0.5 * model_.panelThickness;
    const double zeta = settings_.contactDamping, mu = settings_.friction;
    const std::size_t threads = threadCount();
    parallelFor(nN, std::max<std::size_t>(256, nN / (4 * threads) + 1), [&](std::size_t b, std::size_t e) {
        for (std::size_t n = b; n < e; ++n) {
            hasContact_[n] = 0;
            if (fixed_[n] == kFixAll || m_[n] <= 0) continue;
            const Eigen::Vector3d& x = x_[n];
            const std::uint64_t key = cellKey(std::lround(std::floor(x.x() / cellSize_)),
                                              std::lround(std::floor(x.y() / cellSize_)));
            const auto range =
                std::equal_range(panelCells_.begin(), panelCells_.end(), std::make_pair(key, 0u),
                                 [](const auto& a, const auto& c) { return a.first < c.first; });
            double bestPen = 0;
            PanelContact best{};
            Eigen::Vector3d bestNormal = Eigen::Vector3d::UnitZ();
            const double reach = radius_[n] + half;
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
            for (auto it = range.first; it != range.second; ++it) {
                const auto& c = model_.panels[it->second];
                if (c[0] == o || c[1] == o || c[2] == o || c[3] == o) continue;
                const std::uint32_t pid = it->second;
                const bool wasThrough = was[0] == pid || was[1] == pid || was[2] == pid || was[3] == pid;
                const bool wasOnIt = wasOn[0] == pid || wasOn[1] == pid || wasOn[2] == pid || wasOn[3] == pid;
                static constexpr int tri[2][3] = {{0, 1, 2}, {0, 2, 3}};
                for (const auto& t : tri) {
                    const Eigen::Vector3d& p0 = x_[c[t[0]]];
                    const Eigen::Vector3d v0 = x_[c[t[1]]] - p0, v1 = x_[c[t[2]]] - p0;
                    Eigen::Vector3d nrm = v0.cross(v1);
                    const double len = nrm.norm();
                    if (len < 1e-9) continue;
                    nrm /= len;
                    if (nrm.z() < 0) nrm = -nrm;
                    const double dist = (x - p0).dot(nrm) - model_.panelLift;
                    if (dist > reach || dist < -2.0 * reach) continue;
                    const Eigen::Vector3d v2 = x - dist * nrm - p0;
                    const double d00 = v0.dot(v0), d01 = v0.dot(v1), d11 = v1.dot(v1);
                    const double d20 = v2.dot(v0), d21 = v2.dot(v1), den = d00 * d11 - d01 * d01;
                    const double wb = (d11 * d20 - d01 * d21) / den, wd = (d00 * d21 - d01 * d20) / den;
                    const double wa = 1.0 - wb - wd;
                    if (wa < -1e-6 || wb < -1e-6 || wd < -1e-6) continue;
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
                    if (pen > bestPen) {
                        bestPen = pen;
                        best.corner[0] = c[t[0]];
                        best.corner[1] = c[t[1]];
                        best.corner[2] = c[t[2]];
                        best.w[0] = wa;
                        best.w[1] = wb;
                        best.w[2] = wd;
                        bestNormal = nrm;
                    }
                }
            }
            through_[n] = through;
            on_[n] = on;
            if (bestPen <= 0) continue;
            Eigen::Vector3d vSurface = Eigen::Vector3d::Zero();
            for (int k = 0; k < 3; ++k) vSurface += best.w[k] * v_[best.corner[k]];
            const Eigen::Vector3d vrel = v_[n] - vSurface;
            const double vn = vrel.dot(bestNormal);
            // The reaction goes to the panel's corners, so the spring is sized for the pair: node and the
            // panel's mass at the contact point (reduced mass), at the lowest contact frequency any of them
            // can take. Sized for the node alone, a heavy node (debris resting on it) or a stiff light corner
            // (its slabs fallen) is driven past its stable step, and the pair blows apart.
            double inv = 0, wc = contactW_[n];
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t cn = best.corner[k];
                const double mc = m_[cn] + addedMass_[cn];
                if (mc <= 0 || fixed_[cn] == kFixAll || best.w[k] <= 0) continue;
                inv += best.w[k] * best.w[k] / mc;
                wc = std::min(wc, contactW_[cn]);
            }
            const double mn = m_[n] + addedMass_[n];
            const double me = inv > 0 ? mn / (1.0 + mn * inv) : mn;  // 1 / (1/mn + inv)
            const double k = me * wc * wc, c = 2.0 * zeta * me * wc;
            // The slab can't push back harder than its punching shear: past that, whatever landed on it
            // crushes its way through (and falls on once below the mid-plane).
            const double side = 2.0 * radius_[n] + punchDepth_;
            const double fn = std::min(k * bestPen - c * vn, punchStress_ * 4.0 * side * punchDepth_);
            if (fn <= 0) continue;
            const Eigen::Vector3d vt = vrel - vn * bestNormal;
            const double vtl = vt.norm();
            Eigen::Vector3d f = fn * bestNormal;
            if (vtl > 1e-9) f -= vt / vtl * std::min(mu * fn, slideStop_[n] * me * vtl / dt);
            best.force = f;
            best.moment = rollingResistance(w_[n], fn, radius_[n], J_[n], dt, spinStop_[n]);
            contact_[n] = best;
            hasContact_[n] = 1;
        }
    });
    // The panels' corners carry the reactions (serial: corners are shared).
    for (std::size_t n = 0; n < nN; ++n) {
        fcontact_[n].setZero();
        mcontact_[n].setZero();
    }
    for (std::size_t n = 0; n < nN; ++n) {
        if (!hasContact_[n]) continue;
        const PanelContact& pc = contact_[n];
        fcontact_[n] += pc.force;
        mcontact_[n] = pc.moment;
        for (int k = 0; k < 3; ++k) fcontact_[pc.corner[k]] -= pc.w[k] * pc.force;
    }
}

void DynamicFrame::moveNodes(std::size_t begin, std::size_t end, double dt) {
    const double c = settings_.massDamping;
    const bool ground = settings_.contact && std::isfinite(settings_.groundZ);
    const double zeta = settings_.contactDamping, mu = settings_.friction;
    for (std::size_t n = begin; n < end; ++n) {
        const std::uint8_t fx = fixed_[n];
        if (fx == kFixAll || m_[n] <= 0) {
            v_[n].setZero();
            w_[n].setZero();
            continue;
        }
        // Debris resting on the node moves with it: its mass adds to the node's, and its weight to the loads.
        const double me = m_[n] + addedMass_[n];
        Eigen::Vector3d f = fext_[n] + fuser_[n] + fcontact_[n] + addedMass_[n] * model_.gravity, mom = mcontact_[n];
        for (std::uint32_t k = nodeAdjStart_[n]; k < nodeAdjStart_[n + 1]; ++k) {
            const std::uint32_t a = nodeAdj_[k], i = a >> 1;
            if (state_[i].failed) continue;
            f += out_[i].f[a & 1u];
            mom += out_[i].m[a & 1u];
        }
        if (supported_[n] || touching_[piece_[n]]) {
            f -= c * me * v_[n];
            mom -= c * J_[n] * w_[n];
        }
        if (ground) {
            const double pen = settings_.groundZ + radius_[n] - x_[n].z();
            if (pen > 0) {
                const double wc = contactW_[n], k = me * wc * wc, cn = 2.0 * zeta * me * wc;
                const double fn = k * pen - cn * v_[n].z();
                if (fn > 0) {
                    f.z() += fn;
                    const Eigen::Vector2d vt = v_[n].head<2>();
                    const double vtl = vt.norm();
                    if (vtl > 1e-9) f.head<2>() -= vt / vtl * std::min(mu * fn, slideStop_[n] * me * vtl / dt);
                    mom += rollingResistance(w_[n], fn, std::max(radius_[n], 0.05), J_[n], dt, spinStop_[n]);
                }
            }
        }
        v_[n] += dt / me * f;
        w_[n] += dt / J_[n] * mom;
        for (int k = 0; k < 3; ++k) {
            if (fx & (1u << k)) v_[n][k] = 0;
            if (fx & (1u << (3 + k))) w_[n][k] = 0;
        }
        x_[n] += dt * v_[n];
        q_[n] = (fromRotationVector(dt * w_[n]) * q_[n]).normalized();
    }
}

void DynamicFrame::step(double dt) {
    // About four chunks per thread keeps the threads evenly busy; small frames run on one thread.
    const std::size_t threads = threadCount();
    const std::size_t nM = el_.size();
    std::atomic<bool> anyPending{false};
    parallelFor(nM, std::max<std::size_t>(128, nM / (4 * threads) + 1), [&](std::size_t b, std::size_t e) {
        bool found = false;
        for (std::size_t i = b; i < e; ++i) {
            if (state_[i].failed) continue;
            elementForces(i, dt);
            found |= pending_[i].actions != 0;
        }
        if (found) anyPending.store(true, std::memory_order_relaxed);
    });
    if (anyPending.load(std::memory_order_relaxed)) applyPending();
    const bool changed = topologyDirty_ || stabilityDirty_;
    if (topologyDirty_) {
        rebuildTopology();
    } else if (stabilityDirty_) {
        updateStability();
        stabilityDirty_ = false;
    }
    if (changed && settings_.detachLoosePieces) detachLoosePieces();
    const bool panels = settings_.contact && !model_.panels.empty();
    if (panels) findPanelContacts(dt);
    const std::size_t nN = x_.size();
    // A loose piece lying on the ground or a slab is damped like the standing frame (the damping stands for the
    // steel's own, and a beam lying across a slab edge otherwise rings for ever); one in free fall is not.
    std::fill(touching_.begin(), touching_.end(), 0);
    if (settings_.contact) {
        const bool ground = std::isfinite(settings_.groundZ);
        for (std::size_t n = 0; n < nN; ++n) {
            if (supported_[n] || m_[n] <= 0) continue;
            if ((panels && hasContact_[n]) || (ground && x_[n].z() < settings_.groundZ + radius_[n]))
                touching_[piece_[n]] = 1;
        }
    }
    parallelFor(nN, std::max<std::size_t>(256, nN / (4 * threads) + 1),
                [&](std::size_t b, std::size_t e) { moveNodes(b, e, dt); });
    time_ += dt;
    double v2 = 0;
    std::uint32_t fastest = 0;
    for (std::size_t n = 0; n < nN; ++n)
        if (fixed_[n] != kFixAll && v_[n].squaredNorm() > v2) v2 = v_[n].squaredNorm(), fastest = std::uint32_t(n);
    if (v2 < settings_.restSpeed * settings_.restSpeed) {
        quietTime_ += dt;
    } else {
        if (quietTime_ > 0.25) {  // it had been quiet a while
            ++wakeStats_.quietBroken;
            wakeStats_.lastNode = fastest;
            wakeStats_.lastSpeed = std::sqrt(v2);
        }
        quietTime_ = 0.0;
    }
}

int DynamicFrame::advance(double seconds) {
    if (atRest()) return 0;
    int steps = 0;
    double left = seconds;
    while (left > 1e-12) {
        const double dt = std::min(stableDt_, left);
        step(dt);
        left -= dt;
        ++steps;
    }
    return steps;
}

}  // namespace dc::structure

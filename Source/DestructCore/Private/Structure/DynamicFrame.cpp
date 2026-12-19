// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/DynamicFrame.h"

#include "Core/Parallel.h"

#include <algorithm>
#include <atomic>
#include <cmath>

namespace dc::structure {

namespace {

constexpr double kPi = 3.14159265358979323846;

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
    q_.assign(nN, Eigen::Quaterniond::Identity());
    m_.assign(nN, 0.0);
    J_.assign(nN, 0.0);
    fixed_.resize(nN);
    for (std::size_t i = 0; i < nN; ++i) fixed_[i] = model.nodes[i].fixed;
    for (const NodalLoad& l : model.loads) fext_[l.node] += l.force;

    el_.resize(nM);
    state_.resize(nM);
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
        const Section& s = model.sections[mem.section];
        const Material& mat = model.materials[mem.material];
        const double r = std::clamp(mem.remaining, 1e-3, 1.0);
        e.EA = mat.E * s.A * r;
        e.GJ = mat.G * s.J * r;
        e.EIy = mat.E * s.Iy * r;
        e.EIz = mat.E * s.Iz * r;
        e.Nt = s.Nt * r;
        e.Nsquash = s.Nc * r;
        const double Ncr = kPi * kPi * mat.E * std::min(s.Iy, s.Iz) * r / (e.L0 * e.L0);
        e.NcEff = 1.0 / (1.0 / e.Nsquash + 1.0 / Ncr);
        e.Mpy = s.My * r;
        e.Mpz = s.Mz * r;
        e.Vy = s.Vy * r;
        e.Vz = s.Vz * r;
        e.wDist = mem.lineLoad;
        if (model.selfWeight) e.wDist += model.gravity * s.massPerLength * r;
        // Inertia: the member's own mass, plus the mass of whatever load it carries by gravity.
        const double loadMass = g > 0 ? std::max(0.0, mem.lineLoad.dot(gDir)) / g : 0.0;
        lineMass_[i] = s.massPerLength * r + loadMass;
        const double half = 0.5 * lineMass_[i] * e.L0;
        m_[e.n0] += half;
        m_[e.n1] += half;
        J_[e.n0] += half * e.L0 * e.L0 / 12.0;
        J_[e.n1] += half * e.L0 * e.L0 / 12.0;
        fext_[e.n0] += 0.5 * e.L0 * e.wDist;
        fext_[e.n1] += 0.5 * e.L0 * e.wDist;
    }
    physicalJ_ = J_;

    out_.resize(nM);
    for (ElementOut& o : out_) o.f[0] = o.f[1] = o.m[0] = o.m[1] = Eigen::Vector3d::Zero();
    pendingBreak_.assign(nM, 0);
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
    updateStability();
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
        for (std::uint32_t n = 0; n < nN; ++n) supported_[n] = rootHeld[find(n)];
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
    const double wMax = std::sqrt(std::max(w2, 1e-12));
    // Rotary inertia scaling: no node may rotate faster than the fastest stretching mode.
    for (std::size_t n = 0; n < nN; ++n) J_[n] = std::max(physicalJ_[n], kr[n] / (wMax * wMax));
    const double z = settings_.stiffnessDamping;
    stableDt_ = settings_.stepSafety * (2.0 / wMax) * (std::sqrt(1.0 + z * z) - z);
    beta_ = 2.0 * z / wMax;
}

void DynamicFrame::startFromStatic(const SolveResult& r) {
    for (std::size_t n = 0; n < x_.size(); ++n) {
        x_[n] = x0_[n] + r.nodeDisplacement.segment<3>(6 * static_cast<Eigen::Index>(n));
        q_[n] = fromRotationVector(r.nodeDisplacement.segment<3>(6 * static_cast<Eigen::Index>(n) + 3));
        v_[n].setZero();
        w_[n].setZero();
    }
}

double DynamicFrame::kineticEnergy() const {
    double k = 0;
    for (std::size_t n = 0; n < x_.size(); ++n)
        k += 0.5 * m_[n] * v_[n].squaredNorm() + 0.5 * J_[n] * w_[n].squaredNorm();
    return k;
}

void DynamicFrame::breakMember(std::uint32_t i, FailureMode why) {
    if (state_[i].failed) return;
    state_[i].failed = true;
    state_[i].failure = why;
    const Element& e = el_[i];
    // The broken member leaves the frame with its mass and its load (it becomes debris).
    const double half = 0.5 * lineMass_[i] * e.L0;
    for (std::uint32_t n : {e.n0, e.n1}) {
        m_[n] = std::max(0.0, m_[n] - half);
        physicalJ_[n] = std::max(0.0, physicalJ_[n] - half * e.L0 * e.L0 / 12.0);
        fext_[n] -= 0.5 * e.L0 * e.wDist;
    }
    stabilityDirty_ = true;
}

void DynamicFrame::elementForces(std::size_t i, double dt) {
    Element& e = el_[i];
    DynamicMemberState& st = state_[i];
    const Eigen::Vector3d d = x_[e.n1] - x_[e.n0];
    const double l = d.norm();
    const Eigen::Vector3d e1 = d / l;
    const Eigen::Matrix3d t1 = q_[e.n0].toRotationMatrix() * e.E0;
    const Eigen::Matrix3d t2 = q_[e.n1].toRotationMatrix() * e.E0;
    const Eigen::Vector3d qy = 0.5 * (t1.col(1) + t2.col(1));
    const Eigen::Vector3d e3 = e1.cross(qy).normalized();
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

    // Axial: elastic-perfectly-plastic in tension (yield at Nt, then it stretches); in compression it
    // squashes at the squash load. Buckling is checked against the member's buckling load below.
    double N = e.EA / L * (def[0] - st.plasticStretch);
    if (settings_.plasticHinges) {
        if (N > e.Nt) {
            st.plasticStretch += (N - e.Nt) * L / e.EA;
            N = e.Nt;
        } else if (-N > e.Nsquash) {
            st.plasticStretch -= (-N - e.Nsquash) * L / e.EA;
            N = -e.Nsquash;
        }
    }
    double m1y, m1z, m2y, m2z;
    bending(m1y, m1z, m2y, m2z);

    if (settings_.plasticHinges) {
        // Plastic moment, reduced by the axial force (linear interaction, as in the static check).
        const double nCap = N >= 0 ? e.Nt : e.Nsquash;
        const double nf = std::clamp(1.0 - std::abs(N) / nCap, 0.05, 1.0);
        const double mpy = e.Mpy * nf, mpz = e.Mpz * nf;
        h[0].yielding = h[1].yielding = false;
        for (int iter = 0; iter < 4; ++iter) {
            bool changed = false;
            // Member end moments = deformation moments minus the fixed-end moments of the load.
            const double act[4] = {m1y - meq1y, m1z - meq1z, m2y - meq2y, m2z - meq2z};
            const double cap[4] = {mpy, mpz, mpy, mpz};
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

    if (settings_.fracture) {
        const double vy = std::abs((st.mz[0] + st.mz[1]) / l) + std::abs(wl.y()) * l / 2;
        const double vz = std::abs((st.my[0] + st.my[1]) / l) + std::abs(wl.z()) * l / 2;
        FailureMode why = FailureMode::None;
        const bool ruptured = settings_.plasticHinges
                                  ? st.plasticStretch > settings_.tensionDuctility * L
                                  : N > e.Nt;
        if (ruptured) why = FailureMode::Tension;
        else if (-N > e.NcEff * (1.0 + 1e-9)) why = FailureMode::Buckling;
        else if (vy > e.Vy || vz > e.Vz) why = FailureMode::Shear;
        else if (settings_.plasticHinges &&
                 (std::hypot(h[0].y, h[0].z) > settings_.rotationCapacity ||
                  std::hypot(h[1].y, h[1].z) > settings_.rotationCapacity))
            why = FailureMode::Bending;
        if (why != FailureMode::None) {
            // Applied after the parallel pass (it changes node masses). It carries nothing this step.
            pendingBreak_[i] = static_cast<std::uint8_t>(why);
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

void DynamicFrame::applyPendingBreaks() {
    for (std::size_t i = 0; i < pendingBreak_.size(); ++i) {
        if (!pendingBreak_[i]) continue;
        breakMember(static_cast<std::uint32_t>(i), static_cast<FailureMode>(pendingBreak_[i]));
        pendingBreak_[i] = 0;
    }
}

void DynamicFrame::moveNodes(std::size_t begin, std::size_t end, double dt) {
    const double c = settings_.massDamping;
    for (std::size_t n = begin; n < end; ++n) {
        const std::uint8_t fx = fixed_[n];
        if (fx == kFixAll || m_[n] <= 0) {
            v_[n].setZero();
            w_[n].setZero();
            continue;
        }
        Eigen::Vector3d f = fext_[n], mom = Eigen::Vector3d::Zero();
        for (std::uint32_t k = nodeAdjStart_[n]; k < nodeAdjStart_[n + 1]; ++k) {
            const std::uint32_t a = nodeAdj_[k], i = a >> 1;
            if (state_[i].failed) continue;
            f += out_[i].f[a & 1u];
            mom += out_[i].m[a & 1u];
        }
        if (supported_[n]) {
            f -= c * m_[n] * v_[n];
            mom -= c * J_[n] * w_[n];
        }
        v_[n] += dt / m_[n] * f;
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
    const std::size_t nM = el_.size(), nN = x_.size();
    std::atomic<bool> anyBreak{false};
    parallelFor(nM, std::max<std::size_t>(128, nM / (4 * threads) + 1), [&](std::size_t b, std::size_t e) {
        bool broke = false;
        for (std::size_t i = b; i < e; ++i) {
            if (state_[i].failed) continue;
            elementForces(i, dt);
            broke |= pendingBreak_[i] != 0;
        }
        if (broke) anyBreak.store(true, std::memory_order_relaxed);
    });
    if (anyBreak.load(std::memory_order_relaxed)) applyPendingBreaks();
    parallelFor(nN, std::max<std::size_t>(256, nN / (4 * threads) + 1),
                [&](std::size_t b, std::size_t e) { moveNodes(b, e, dt); });
    time_ += dt;
    if (stabilityDirty_) {
        updateStability();
        stabilityDirty_ = false;
    }
}

int DynamicFrame::advance(double seconds) {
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

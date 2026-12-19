// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/FrameSolver.h"

#include "DcEigenSparse.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

namespace dc::structure {

namespace {

using Mat12 = Eigen::Matrix<double, 12, 12>;
using Vec12 = Eigen::Matrix<double, 12, 1>;
using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

struct LocalFrame {
    Eigen::Matrix3d R;  // rows: local x, y, z expressed in global coordinates
    double L = 0;
};

LocalFrame localFrame(const Model& model, const Member& m) {
    LocalFrame f;
    const Eigen::Vector3d d = model.nodes[m.n1].pos - model.nodes[m.n0].pos;
    f.L = d.norm();
    const Eigen::Vector3d x = d / f.L;
    Eigen::Vector3d y = m.upHint - m.upHint.dot(x) * x;
    if (y.squaredNorm() < 1e-12) {
        // Up hint parallel to the member: fall back to global X, then global Y.
        const Eigen::Vector3d alt =
            std::abs(x.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
        y = alt - alt.dot(x) * x;
    }
    y.normalize();
    const Eigen::Vector3d z = x.cross(y);
    f.R.row(0) = x.transpose();
    f.R.row(1) = y.transpose();
    f.R.row(2) = z.transpose();
    return f;
}

struct EffectiveSection {
    double E, G, A, Iy, Iz, J, Asy, Asz;
};

EffectiveSection effective(const Model& model, const Member& m) {
    const Section& s = model.sections[m.section];
    const Material& mat = model.materials[m.material];
    const double r = std::clamp(m.remaining, 1e-3, 1.0);
    return {mat.E, mat.G, s.A * r, s.Iy * r, s.Iz * r, s.J * r, s.Asy * r, s.Asz * r};
}

// 12x12 local stiffness of a 3D frame element: Euler-Bernoulli, or Timoshenko where the section has shear areas
// (shear deformation parameter phi = 12 EI / (G As L^2)). DOF order per node: ux uy uz rx ry rz.
Mat12 localStiffness(const EffectiveSection& p, double L) {
    Mat12 k = Mat12::Zero();
    const double L2 = L * L, L3 = L2 * L;
    const double EA = p.E * p.A / L;
    const double GJ = p.G * p.J / L;
    const double pz = p.Asy > 0 ? 12 * p.E * p.Iz / (p.G * p.Asy * L2) : 0.0;
    const double py = p.Asz > 0 ? 12 * p.E * p.Iy / (p.G * p.Asz * L2) : 0.0;
    const double z12 = 12 * p.E * p.Iz / (L3 * (1 + pz)), z6 = 6 * p.E * p.Iz / (L2 * (1 + pz));
    const double z4 = (4 + pz) * p.E * p.Iz / (L * (1 + pz)), z2 = (2 - pz) * p.E * p.Iz / (L * (1 + pz));
    const double y12 = 12 * p.E * p.Iy / (L3 * (1 + py)), y6 = 6 * p.E * p.Iy / (L2 * (1 + py));
    const double y4 = (4 + py) * p.E * p.Iy / (L * (1 + py)), y2 = (2 - py) * p.E * p.Iy / (L * (1 + py));

    auto set = [&k](int i, int j, double v) { k(i, j) = v; k(j, i) = v; };

    set(0, 0, EA); set(0, 6, -EA); set(6, 6, EA);
    set(3, 3, GJ); set(3, 9, -GJ); set(9, 9, GJ);
    // Bending deflecting along local y (rotation about z).
    set(1, 1, z12); set(1, 5, z6); set(1, 7, -z12); set(1, 11, z6);
    set(5, 5, z4); set(5, 7, -z6); set(5, 11, z2);
    set(7, 7, z12); set(7, 11, -z6);
    set(11, 11, z4);
    // Bending deflecting along local z (rotation about y).
    set(2, 2, y12); set(2, 4, -y6); set(2, 8, -y12); set(2, 10, -y6);
    set(4, 4, y4); set(4, 8, y6); set(4, 10, y2);
    set(8, 8, y12); set(8, 10, y6);
    set(10, 10, y4);
    return k;
}

// Equivalent nodal loads (local) of a uniform line load wl (local, N/m) on a fixed-fixed element.
Vec12 equivalentLoads(const Eigen::Vector3d& wl, double L) {
    Vec12 f = Vec12::Zero();
    const double h = L / 2.0, m = L * L / 12.0;
    f[0] = wl.x() * h; f[6] = wl.x() * h;
    f[1] = wl.y() * h; f[7] = wl.y() * h;
    f[2] = wl.z() * h; f[8] = wl.z() * h;
    f[5] = wl.y() * m;  f[11] = -wl.y() * m;
    f[4] = -wl.z() * m; f[10] = wl.z() * m;
    return f;
}

// A pinned end can't carry bending moment: condense its two bending rotations out of the element (static
// condensation of the stiffness and of the load's equivalent nodal forces). Their rows end up zero, so the
// end moments come out zero; the node's rotation is held by its other members.
void releasePinnedEnds(std::uint8_t pinned, Mat12& k, Vec12& f) {
    int b[4], nb = 0;
    if (pinned & 1) b[nb++] = 4, b[nb++] = 5;
    if (pinned & 2) b[nb++] = 10, b[nb++] = 11;
    if (!nb) return;
    Eigen::MatrixXd Kbb(nb, nb), Kab(12, nb);
    Eigen::VectorXd fb(nb);
    for (int i = 0; i < nb; ++i) {
        fb[i] = f[b[i]];
        for (int j = 0; j < nb; ++j) Kbb(i, j) = k(b[i], b[j]);
        for (int a = 0; a < 12; ++a) Kab(a, i) = k(a, b[i]);
    }
    const Eigen::LDLT<Eigen::MatrixXd> solver(Kbb);
    k -= Kab * solver.solve(Kab.transpose());
    f -= Kab * solver.solve(fb);
    for (int i = 0; i < nb; ++i) {
        k.row(b[i]).setZero();
        k.col(b[i]).setZero();
        f[b[i]] = 0;
    }
}

Mat12 blockRotation(const Eigen::Matrix3d& R) {
    Mat12 T = Mat12::Zero();
    for (int b = 0; b < 4; ++b) T.block<3, 3>(3 * b, 3 * b) = R;
    return T;
}

Eigen::Vector3d memberLineLoad(const Model& model, const Member& m) {
    Eigen::Vector3d w = m.lineLoad;
    if (model.selfWeight) {
        const Section& s = model.sections[m.section];
        w += model.gravity * s.massPerLength * std::clamp(m.remaining, 0.0, 1.0);
    }
    return w;
}

bool memberIntact(const Member& m) { return !m.failed && m.remaining > 0.0; }

// Disjoint-set union over nodes.
struct Dsu {
    std::vector<std::uint32_t> parent;
    explicit Dsu(std::size_t n) : parent(n) { std::iota(parent.begin(), parent.end(), 0u); }
    std::uint32_t find(std::uint32_t a) {
        while (parent[a] != a) {
            parent[a] = parent[parent[a]];
            a = parent[a];
        }
        return a;
    }
    void unite(std::uint32_t a, std::uint32_t b) { parent[find(a)] = find(b); }
};

// Largest |value| of q(x) = a + b x + c x^2 over [0, L].
double maxAbsQuadratic(double a, double b, double c, double L) {
    double best = std::max(std::abs(a), std::abs(a + b * L + c * L * L));
    if (std::abs(c) > 0) {
        const double xs = -b / (2 * c);
        if (xs > 0 && xs < L) best = std::max(best, std::abs(a + b * xs + c * xs * xs));
    }
    return best;
}

void checkMember(const Model& model, const Member& m, const LocalFrame& lf,
                 const Eigen::Vector3d& wl, MemberResult& r) {
    const Section& s = model.sections[m.section];
    const Material& mat = model.materials[m.material];
    const double rem = std::clamp(m.remaining, 1e-3, 1.0);
    const double L = lf.L;

    // Internal actions along the member from the actions at node 0 (F0, M0) and the line load:
    // N(x) = -(F0x + wlx x), V(x) = F0 + wl x,
    // My(x) = M0y + x F0z + x^2/2 wlz, Mz(x) = M0z - x F0y - x^2/2 wly.
    const double F0x = r.end0[0], F0y = r.end0[1], F0z = r.end0[2];
    const double M0x = r.end0[3], M0y = r.end0[4], M0z = r.end0[5];
    const double N0 = -F0x, N1 = -(F0x + wl.x() * L);
    r.maxTension = std::max({0.0, N0, N1});
    r.maxCompression = std::max({0.0, -N0, -N1});
    r.maxVy = std::max(std::abs(F0y), std::abs(F0y + wl.y() * L));
    r.maxVz = std::max(std::abs(F0z), std::abs(F0z + wl.z() * L));
    r.maxMy = maxAbsQuadratic(M0y, F0z, 0.5 * wl.z(), L);
    r.maxMz = maxAbsQuadratic(M0z, -F0y, -0.5 * wl.y(), L);
    r.torsion = std::abs(M0x);

    const double Imin = std::min(s.Iy, s.Iz) * rem;
    constexpr double kPi = 3.14159265358979323846;
    r.bucklingLoad = kPi * kPi * mat.E * Imin / (L * L);
    const double Nc = s.Nc * rem;
    const double NcEff = 1.0 / (1.0 / Nc + 1.0 / r.bucklingLoad);  // Rankine-Gordon

    const double uT = r.maxTension / (s.Nt * rem);
    const double uC = r.maxCompression / NcEff;
    double uB = r.maxMy / (s.My * rem) + r.maxMz / (s.Mz * rem);
    double uV = std::max(r.maxVy / (s.Vy * rem), r.maxVz / (s.Vz * rem));

    if (s.Nbz > 0 || s.rockZ > 0) {
        // Reinforced concrete and masonry: bending against the moment capacity at the member's axial force
        // (the interaction curve, or rocking), buckling against the axial force alone; shear capacity at the
        // axial force too. Masonry piers are checked at their least compression (their top), where they rock
        // most easily.
        const double C = s.rockZ > 0 ? std::min(-N0, -N1) : r.maxCompression;
        const double N = C > 0 ? -C : r.maxTension;
        uV = std::max(r.maxVy / (shearCapacity(s.Vy, s.Vcy, s.A, N / rem, s.shearFriction) * rem),
                      r.maxVz / (shearCapacity(s.Vz, s.Vcz, s.A, N / rem, s.shearFriction) * rem));
        auto cap = [&](double M0, double Mb, double Nb, double rock) {
            return std::max(0.05 * M0 * rem, momentCapacity(M0 * rem, Mb * rem, Nb * rem, Nc, s.Nt * rem, N, rock));
        };
        uB = r.maxMy / cap(s.My, s.Mby, s.Nby, s.rockY) + r.maxMz / cap(s.Mz, s.Mbz, s.Nbz, s.rockZ);
        r.utilisation = std::max({uT, uC, uB, uV});
    } else {
        // Linear axial-bending interaction (conservative against AISC H1-1); shear checked separately.
        r.utilisation = std::max({uT + uB, uC + uB, uV});
    }
    if (r.utilisation <= 0) {
        r.governing = FailureMode::None;
    } else if (uV >= std::max(uT + uB, uC + uB)) {
        r.governing = FailureMode::Shear;
    } else if (uB >= std::max(uT, uC)) {
        r.governing = FailureMode::Bending;
    } else if (uT > uC) {
        r.governing = FailureMode::Tension;
    } else {
        r.governing = r.bucklingLoad < Nc ? FailureMode::Buckling : FailureMode::Compression;
    }
}

}  // namespace

const char* toString(FailureMode m) {
    switch (m) {
        case FailureMode::None: return "none";
        case FailureMode::Tension: return "tension";
        case FailureMode::Compression: return "compression";
        case FailureMode::Buckling: return "buckling";
        case FailureMode::Bending: return "bending";
        case FailureMode::Shear: return "shear";
    }
    return "?";
}

SolveResult solveStatic(const Model& model) {
    SolveResult res;
    const std::size_t nNodes = model.nodes.size();
    const std::size_t nMembers = model.members.size();
    res.nodeDisplacement = Eigen::VectorXd::Zero(6 * static_cast<Eigen::Index>(nNodes));
    res.members.assign(nMembers, MemberResult{});
    res.nodeSupported.assign(nNodes, 0);

    auto t0 = Clock::now();

    // 1. Which nodes still connect to a support through intact members?
    Dsu dsu(nNodes);
    for (const Member& m : model.members)
        if (memberIntact(m)) dsu.unite(m.n0, m.n1);
    std::vector<std::uint8_t> rootSupported(nNodes, 0);
    for (std::uint32_t i = 0; i < nNodes; ++i)
        if (model.nodes[i].fixed) rootSupported[dsu.find(i)] = 1;
    for (std::uint32_t i = 0; i < nNodes; ++i) res.nodeSupported[i] = rootSupported[dsu.find(i)];

    // 2. Number the free DOFs of supported nodes that have at least one intact member.
    std::vector<std::uint8_t> nodeUsed(nNodes, 0);
    for (std::uint32_t i = 0; i < nMembers; ++i) {
        const Member& m = model.members[i];
        if (!memberIntact(m)) continue;
        if (!res.nodeSupported[m.n0]) {
            res.fallingMembers.push_back(i);
            continue;
        }
        nodeUsed[m.n0] = nodeUsed[m.n1] = 1;
    }
    std::vector<int> dofIndex(6 * nNodes, -1);
    int nDof = 0;
    for (std::uint32_t i = 0; i < nNodes; ++i) {
        if (!nodeUsed[i]) continue;
        for (int d = 0; d < 6; ++d)
            if (!(model.nodes[i].fixed & (1u << d))) dofIndex[6 * i + d] = nDof++;
    }
    res.dofs = nDof;
    if (nDof == 0) {
        res.error = "no free degrees of freedom";
        return res;
    }

    // 3. Assemble the global stiffness and load vector.
    std::vector<Eigen::Triplet<double>> trip;
    trip.reserve(nMembers * 78);
    Eigen::VectorXd F = Eigen::VectorXd::Zero(nDof);
    std::vector<LocalFrame> frames(nMembers);
    std::vector<Mat12> kLocal(nMembers);
    std::vector<Vec12> feqLocal(nMembers);
    std::vector<Eigen::Vector3d> wLocal(nMembers);

    for (std::uint32_t i = 0; i < nMembers; ++i) {
        const Member& m = model.members[i];
        if (!memberIntact(m) || !res.nodeSupported[m.n0]) continue;
        frames[i] = localFrame(model, m);
        const LocalFrame& lf = frames[i];
        kLocal[i] = localStiffness(effective(model, m), lf.L);
        wLocal[i] = lf.R * memberLineLoad(model, m);
        feqLocal[i] = equivalentLoads(wLocal[i], lf.L);
        releasePinnedEnds(m.pinned, kLocal[i], feqLocal[i]);

        const Mat12 T = blockRotation(lf.R);
        const Mat12 kg = T.transpose() * kLocal[i] * T;
        const Vec12 fg = T.transpose() * feqLocal[i];

        int map[12];
        for (int d = 0; d < 6; ++d) {
            map[d] = dofIndex[6 * m.n0 + d];
            map[6 + d] = dofIndex[6 * m.n1 + d];
        }
        for (int a = 0; a < 12; ++a) {
            if (map[a] < 0) continue;
            F[map[a]] += fg[a];
            for (int b = 0; b <= a; ++b) {
                if (map[b] < 0) continue;
                // Lower triangle only: SimplicialLDLT reads the lower part.
                const int ra = std::max(map[a], map[b]), cb = std::min(map[a], map[b]);
                trip.emplace_back(ra, cb, kg(a, b));
            }
        }
    }
    for (const NodalLoad& l : model.loads) {
        if (!nodeUsed[l.node]) continue;
        for (int d = 0; d < 3; ++d) {
            const int fi = dofIndex[6 * l.node + d];
            if (fi >= 0) F[fi] += l.force[d];
            const int mi = dofIndex[6 * l.node + 3 + d];
            if (mi >= 0) F[mi] += l.moment[d];
        }
    }
    Eigen::SparseMatrix<double> K(nDof, nDof);
    K.setFromTriplets(trip.begin(), trip.end());
    res.assembleMs = msSince(t0);

    // 4. Factorise and solve.
    auto t1 = Clock::now();
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> ldlt;
    ldlt.compute(K);
    res.factorMs = msSince(t1);
    if (ldlt.info() != Eigen::Success) {
        res.error = "factorisation failed (structure is a mechanism)";
        return res;
    }
    {
        const Eigen::VectorXd& D = ldlt.vectorD();
        const double dMax = D.cwiseAbs().maxCoeff();
        const double dMin = D.cwiseAbs().minCoeff();
        if (!(dMin > 1e-13 * dMax) || (D.array() <= 0).any()) {
            res.error = "stiffness matrix is singular or indefinite (structure is a mechanism)";
            return res;
        }
    }
    auto t2 = Clock::now();
    const Eigen::VectorXd u = ldlt.solve(F);
    res.solveMs = msSince(t2);
    for (std::size_t i = 0; i < 6 * nNodes; ++i)
        if (dofIndex[i] >= 0) res.nodeDisplacement[static_cast<Eigen::Index>(i)] = u[dofIndex[i]];

    // 5. Member end actions and capacity checks.
    auto t3 = Clock::now();
    for (std::uint32_t i = 0; i < nMembers; ++i) {
        const Member& m = model.members[i];
        if (!memberIntact(m) || !res.nodeSupported[m.n0]) continue;
        const LocalFrame& lf = frames[i];
        Vec12 ug;
        ug.head<6>() = res.nodeDisplacement.segment<6>(6 * m.n0);
        ug.tail<6>() = res.nodeDisplacement.segment<6>(6 * m.n1);
        const Vec12 ul = blockRotation(lf.R) * ug;
        const Vec12 f = kLocal[i] * ul - feqLocal[i];
        MemberResult& r = res.members[i];
        r.active = true;
        r.end0 = f.head<6>();
        r.end1 = f.tail<6>();
        checkMember(model, m, lf, wLocal[i], r);
    }
    res.checkMs = msSince(t3);
    res.ok = true;
    return res;
}

ProgressiveResult runProgressiveFailure(Model& model, int maxRounds) {
    ProgressiveResult out;
    for (int round = 1; round <= maxRounds; ++round) {
        out.rounds = round;
        out.final = solveStatic(model);
        if (!out.final.ok) {
            out.mechanism = out.final.dofs > 0;
            break;
        }
        bool any = false;
        for (std::uint32_t i = 0; i < model.members.size(); ++i) {
            const MemberResult& r = out.final.members[i];
            if (r.active && r.utilisation > 1.0) {
                model.members[i].failed = true;
                out.events.push_back({round, i, r.governing, r.utilisation});
                any = true;
            }
        }
        if (!any) break;
    }
    out.falling = out.final.fallingMembers;
    return out;
}

}  // namespace dc::structure

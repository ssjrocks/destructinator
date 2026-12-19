// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/TowerDesigner.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <map>
#include <utility>

namespace dc::structure {

namespace {

constexpr double kPhi = 0.9;  // LRFD resistance factor for flexure, shear and compression
constexpr double kPi = 3.14159265358979323846;

// Smallest member of a proportioned I-section family that carries Mu and Vu.
std::pair<double, double> sizeBeam(const Material& steel, double span, double wu, double& hOut,
                                   double& bOut, double& twOut, double& tfOut) {
    const double Mu = wu * span * span / 10.0;  // continuous beam over several spans
    const double Vu = 0.6 * wu * span;
    const double h = std::max(span / 18.0, 0.30);
    const double b = 0.45 * h;
    for (double k = 0.3; k < 4.0; k += 0.02) {
        const double tf = k * h / 25.0, tw = k * h / 40.0;
        const Section s = makeSteelI(steel, h, b, tw, tf);
        if (kPhi * s.Mz >= Mu && kPhi * s.Vy >= Vu) {
            hOut = h; bOut = b; twOut = tw; tfOut = tf;
            return {Mu, Vu};
        }
    }
    hOut = h; bOut = b; twOut = h / 10.0; tfOut = h / 6.0;
    return {Mu, Vu};
}

// Smallest square box column (width from a size ladder, wall in 2 mm steps) carrying Pu.
void sizeColumn(const Material& steel, double Pu, double length, double reserve, double& bOut,
                double& tOut) {
    for (double b = 0.30; b <= 1.60 + 1e-9; b += 0.05) {
        for (double t = 0.010; t <= b / 4.0; t += 0.002) {
            const Section s = makeSteelBox(steel, b, t);
            const double Ncr = kPi * kPi * steel.E * s.Iy / (length * length);
            const double NcEff = 1.0 / (1.0 / s.Nc + 1.0 / Ncr);
            if (kPhi * NcEff * reserve >= Pu) {
                bOut = b;
                tOut = t;
                return;
            }
        }
    }
    bOut = 1.6;
    tOut = 0.4;
}

constexpr double kCover = 0.06;  // m, concrete face to the main bars' centres

// Smallest square tied RC column (width on a 50 mm ladder, rebar 1-4 %) carrying Pu with the moment Mu (both
// axes together): ACI 318-19 22.4.2.1, axial strength capped at 0.80 of the squash load, buckling with the
// cracked stiffness, the moment within the interaction curve at Pu, phi 0.65.
void sizeConcreteColumn(const Material& c, double Pu, double Mu, double length, double reserve, double& bOut,
                        double& rhoOut) {
    for (double b = 0.30; b <= 1.50 + 1e-9; b += 0.05) {
        for (double rho : {0.01, 0.015, 0.02, 0.03, 0.04}) {
            const Section s = makeConcreteRect(c, b, b, rho, kCover);
            const double Ncr = kPi * kPi * c.E * s.Iy / (length * length);
            const double NcEff = 1.0 / (1.0 / s.Nc + 1.0 / Ncr);
            const double Mcap = momentCapacity(s.Mz, s.Mbz, s.Nbz, s.Nc, s.Nt, -Pu);
            if (0.65 * 0.80 * NcEff * reserve >= Pu && 0.65 * Mcap >= Mu) {
                bOut = b;
                rhoOut = rho;
                return;
            }
        }
    }
    bOut = 1.5;
    rhoOut = 0.04;
}

// RC beam: depth from span / 16 (at least 450 mm, ACI 318-19 Table 9.3.1.1 asks span / 21 for deflection),
// width half the depth (at least 300 mm), the least rebar that carries Mu at phi 0.9 and stirrups for Vu at
// phi 0.75; deeper and wider until it does. wu is the factored floor load; the beam's own weight below the
// slab (the slab's share is in the floor load) is added.
void sizeConcreteBeam(const Material& c, double span, double wu, double slab, double& hOut, double& bOut,
                      double& rhoOut) {
    const double h0 = std::max(0.45, std::ceil(span / 16.0 / 0.05 - 1e-9) * 0.05);
    for (double h = h0; h <= 1.5 + 1e-9; h += 0.05) {
        for (double b = std::max(0.30, 0.5 * h); b <= h + 1e-9; b += 0.05) {
            const double w = wu + 1.2 * b * std::max(0.0, h - slab) * c.density * 9.81;
            const double Mu = w * span * span / 10.0, Vu = 0.6 * w * span;
            for (double rho = 0.01; rho <= 0.04 + 1e-9; rho += 0.0025) {
                const Section s = makeConcreteRect(c, b, h, rho, kCover, 0.35);
                if (0.9 * s.Mz >= Mu && 0.75 * s.Vy >= Vu) {
                    hOut = h;
                    bOut = b;
                    rhoOut = rho;
                    return;
                }
            }
        }
    }
    hOut = 1.5;
    bOut = 1.5;
    rhoOut = 0.04;
}

}  // namespace

std::uint32_t Tower::node(int i, int j, int level) const {
    const int nx = spec.baysX + 1, ny = spec.baysY + 1;
    return static_cast<std::uint32_t>((level * ny + j) * nx + i);
}

std::uint32_t Tower::column(int i, int j, int storey) const {
    const int nx = spec.baysX + 1, ny = spec.baysY + 1;
    return columns[static_cast<std::size_t>((storey * ny + j) * nx + i)];
}

namespace {

// What sets one tower apart from another of the same grid: its members and how the slab sits on the beams.
struct Framing {
    std::uint32_t material = 0;
    double frameWeight = 0.05;  // share added to the column loads for the frame's own weight
    std::function<std::uint32_t(double Pu, double Mu)> column;   // section for a column carrying Pu and Mu
    std::function<std::uint32_t(double wu, double& depth)> beam;  // section for a beam with factored load wu
    std::function<double(double depth)> slabLift;                 // slab mid-plane above the beam axis
};

std::pair<long, long> key(double a, double b) {
    return std::make_pair(std::lround(a * 1e4), std::lround(b * 1e4));
}

void layOut(const TowerSpec& spec, Tower& t, const Framing& f) {
    t.spec = spec;
    Model& m = t.model;
    const int nx = spec.baysX + 1, ny = spec.baysY + 1;
    const double s = spec.span;
    t.serviceLoad = spec.deadLoad + spec.liveFraction * spec.liveLoad;
    t.designLoad = 1.2 * spec.deadLoad + 1.6 * spec.liveLoad;

    for (int level = 0; level <= spec.floors; ++level)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                m.addNode({i * s, j * s, level * spec.storeyHeight}, level == 0 ? kFixAll : 0);

    // Unbalanced factored beam moment at a joint, both directions added: at an edge the beam's fixed-end
    // moment w L^2 / 12, inside the frame that of the live load on one side only.
    auto jointMoment = [&](int i, int j) {
        double sum = 0;
        for (int axis = 0; axis < 2; ++axis) {
            const bool edgeAcross = axis == 0 ? (j == 0 || j == ny - 1) : (i == 0 || i == nx - 1);
            const bool edgeAlong = axis == 0 ? (i == 0 || i == nx - 1) : (j == 0 || j == ny - 1);
            const double trib = edgeAcross ? s / 4.0 : s / 2.0;
            const double w = edgeAlong ? (1.0 + f.frameWeight) * t.designLoad * trib : 1.6 * spec.liveLoad * trib;
            sum += w * s * s / 12.0;
        }
        return sum;
    };

    // Columns, sized storey by storey for the floors they carry.
    t.columns.resize(static_cast<std::size_t>(spec.floors * ny * nx));
    for (int storey = 0; storey < spec.floors; ++storey) {
        const int floorsAbove = spec.floors - storey;
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const double fx = (i == 0 || i == nx - 1) ? 0.5 : 1.0;
                const double fyTrib = (j == 0 || j == ny - 1) ? 0.5 : 1.0;
                const double area = fx * fyTrib * s * s;
                const double Pu = (1.0 + f.frameWeight) * floorsAbove * area * t.designLoad;
                // The joint above shares its unbalanced beam moment with the column above it (none at the roof).
                const double Mu = jointMoment(i, j) * (storey == spec.floors - 1 ? 1.0 : 0.5);
                const std::uint32_t id = m.addMember(t.node(i, j, storey), t.node(i, j, storey + 1), f.column(Pu, Mu),
                                                     f.material, MemberRole::Column, Eigen::Vector3d::UnitX());
                t.columns[static_cast<std::size_t>((storey * ny + j) * nx + i)] = id;
            }
        }
    }

    // Floor beams in both directions; each carries the floor load over its tributary width
    // (half a bay on each side it borders).
    auto addBeam = [&](std::uint32_t a, std::uint32_t b, double tributary) {
        double depth = 0;
        const std::uint32_t sec = f.beam(t.designLoad * tributary, depth);
        const std::uint32_t id = m.addMember(a, b, sec, f.material, MemberRole::Beam);
        m.members[id].lineLoad = {0.0, 0.0, -t.serviceLoad * tributary};
        m.panelLift = std::max(m.panelLift, f.slabLift(depth));
        t.beams.push_back(id);
    };
    for (int level = 1; level <= spec.floors; ++level) {
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i) {
                const double trib = (j == 0 || j == ny - 1) ? s / 4.0 : s / 2.0;
                addBeam(t.node(i, j, level), t.node(i + 1, j, level), trib);
            }
        for (int j = 0; j + 1 < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                const double trib = (i == 0 || i == nx - 1) ? s / 4.0 : s / 2.0;
                addBeam(t.node(i, j, level), t.node(i, j + 1, level), trib);
            }
        for (int j = 0; j + 1 < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i)
                m.panels.push_back({t.node(i, j, level), t.node(i + 1, j, level), t.node(i + 1, j + 1, level),
                                    t.node(i, j + 1, level)});
    }
}

}  // namespace

TowerSpec concreteTowerSpec() {
    TowerSpec spec;
    spec.slabThickness = 0.2;
    spec.deadLoad = 0.2 * 2400.0 * 9.81 + 1.5e3;
    return spec;
}

Tower designSteelTower(const TowerSpec& spec) {
    Tower t;
    Model& m = t.model;
    m.panelThickness = spec.slabThickness;
    const Material steel = makeSteel(spec.fy);
    auto boxes = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    auto beams = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    Framing f;
    f.material = m.addMaterial(steel);
    f.column = [&, boxes](double Pu, double) {  // moments are left to the column reserve
        double b = 0, wall = 0;
        sizeColumn(steel, Pu, spec.storeyHeight, spec.columnReserve, b, wall);
        auto [it, fresh] = boxes->try_emplace(key(b, wall), 0u);
        if (fresh) it->second = m.addSection(makeSteelBox(steel, b, wall));
        return it->second;
    };
    f.beam = [&, beams](double wu, double& depth) {
        double h = 0, bf = 0, tw = 0, tf = 0;
        sizeBeam(steel, spec.span, wu, h, bf, tw, tf);
        depth = h;
        auto [it, fresh] = beams->try_emplace(key(h * 100 + bf, tw * 100 + tf), 0u);
        if (fresh) it->second = m.addSection(makeSteelI(steel, h, bf, tw, tf));
        return it->second;
    };
    // The slab bears on the beams' top flanges.
    f.slabLift = [&](double depth) { return 0.5 * depth + 0.5 * m.panelThickness; };
    layOut(spec, t, f);
    return t;
}

namespace {

Tower designConcreteFrame(const TowerSpec& spec, double frameWeight) {
    Tower t;
    Model& m = t.model;
    m.panelThickness = spec.slabThickness;
    m.panelStrength = spec.fc;
    const Material concrete = makeConcrete(spec.fc, spec.fyRebar);
    auto cols = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    auto beams = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    Framing f;
    f.material = m.addMaterial(concrete);
    f.frameWeight = frameWeight;
    f.column = [&, cols](double Pu, double Mu) {
        double b = 0, rho = 0;
        sizeConcreteColumn(concrete, Pu, Mu, spec.storeyHeight, spec.columnReserve, b, rho);
        auto [it, fresh] = cols->try_emplace(key(b, rho), 0u);
        if (fresh) it->second = m.addSection(makeConcreteRect(concrete, b, b, rho, kCover));
        return it->second;
    };
    f.beam = [&, beams](double wu, double& depth) {
        double h = 0, b = 0, rho = 0;
        sizeConcreteBeam(concrete, spec.span, wu, spec.slabThickness, h, b, rho);
        depth = h;
        auto [it, fresh] = beams->try_emplace(key(h * 100 + b, rho), 0u);
        if (fresh) {
            Section sec = makeConcreteRect(concrete, b, h, rho, kCover, 0.35);
            // The part within the slab's depth is slab, already in the floor load: the beam weighs its web.
            sec.massPerLength = b * std::max(0.0, h - spec.slabThickness) * concrete.density;
            it->second = m.addSection(sec);
        }
        return it->second;
    };
    // The slab is cast with the beams, tops flush.
    f.slabLift = [&](double depth) { return std::max(0.0, 0.5 * depth - 0.5 * m.panelThickness); };
    layOut(spec, t, f);
    return t;
}

}  // namespace

Tower designConcreteTower(const TowerSpec& spec) {
    // The columns carry the frame's own weight too, which depends on the sizes chosen: guess it, design,
    // weigh the result and design again until the guess covers it.
    double share = 0.15;
    for (int pass = 0;; ++pass) {
        Tower t = designConcreteFrame(spec, share);
        double weight = 0;
        for (const Member& mem : t.model.members)
            weight += t.model.sections[mem.section].massPerLength * 9.81 *
                      (t.model.nodes[mem.n1].pos - t.model.nodes[mem.n0].pos).norm();
        const double floors = spec.floors * spec.baysX * spec.baysY * spec.span * spec.span * t.designLoad;
        const double actual = 1.2 * weight / floors;
        if (actual <= share + 0.005 || pass == 4) return t;
        share = actual + 0.01;
    }
}

}  // namespace dc::structure

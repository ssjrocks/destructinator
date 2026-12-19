// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/TowerDesigner.h"

#include <algorithm>
#include <cmath>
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

}  // namespace

std::uint32_t Tower::node(int i, int j, int level) const {
    const int nx = spec.baysX + 1, ny = spec.baysY + 1;
    return static_cast<std::uint32_t>((level * ny + j) * nx + i);
}

std::uint32_t Tower::column(int i, int j, int storey) const {
    const int nx = spec.baysX + 1, ny = spec.baysY + 1;
    return columns[static_cast<std::size_t>((storey * ny + j) * nx + i)];
}

Tower designSteelTower(const TowerSpec& spec) {
    Tower t;
    t.spec = spec;
    Model& m = t.model;
    const Material steel = makeSteel(spec.fy);
    const std::uint32_t mat = m.addMaterial(steel);
    const int nx = spec.baysX + 1, ny = spec.baysY + 1;
    const double s = spec.span;

    t.serviceLoad = spec.deadLoad + spec.liveFraction * spec.liveLoad;
    t.designLoad = 1.2 * spec.deadLoad + 1.6 * spec.liveLoad;

    for (int level = 0; level <= spec.floors; ++level)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                m.addNode({i * s, j * s, level * spec.storeyHeight}, level == 0 ? kFixAll : 0);

    std::map<std::pair<long, long>, std::uint32_t> boxCache;
    std::map<std::pair<long, long>, std::uint32_t> beamCache;
    auto key = [](double a, double b) {
        return std::make_pair(std::lround(a * 1e4), std::lround(b * 1e4));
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
                // 5 % for the self-weight of the frame itself.
                const double Pu = 1.05 * floorsAbove * area * t.designLoad;
                double b = 0, wall = 0;
                sizeColumn(steel, Pu, spec.storeyHeight, spec.columnReserve, b, wall);
                auto k = key(b, wall);
                auto it = boxCache.find(k);
                std::uint32_t sec;
                if (it == boxCache.end()) {
                    sec = m.addSection(makeSteelBox(steel, b, wall));
                    boxCache.emplace(k, sec);
                } else {
                    sec = it->second;
                }
                const std::uint32_t id = m.addMember(t.node(i, j, storey), t.node(i, j, storey + 1),
                                                     sec, mat, MemberRole::Column,
                                                     Eigen::Vector3d::UnitX());
                t.columns[static_cast<std::size_t>((storey * ny + j) * nx + i)] = id;
            }
        }
    }

    // Floor beams in both directions; each carries the floor load over its tributary width
    // (half a bay on each side it borders).
    auto addBeam = [&](std::uint32_t a, std::uint32_t b, double tributary) {
        const double wService = t.serviceLoad * tributary;
        const double wDesign = t.designLoad * tributary;
        double h = 0, bf = 0, tw = 0, tf = 0;
        sizeBeam(steel, s, wDesign, h, bf, tw, tf);
        auto k = key(h * 100 + bf, tw * 100 + tf);
        auto it = beamCache.find(k);
        std::uint32_t sec;
        if (it == beamCache.end()) {
            sec = m.addSection(makeSteelI(steel, h, bf, tw, tf));
            beamCache.emplace(k, sec);
        } else {
            sec = it->second;
        }
        const std::uint32_t id = m.addMember(a, b, sec, mat, MemberRole::Beam);
        m.members[id].lineLoad = {0.0, 0.0, -wService};
        // The slab bears on the beams' top flanges.
        m.panelLift = std::max(m.panelLift, 0.5 * h + 0.5 * m.panelThickness);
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
    return t;
}

}  // namespace dc::structure

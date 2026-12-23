// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/TowerDesigner.h"

#include <algorithm>
#include <array>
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

bool Tower::onCore(int i, int j) const {
    if (coreI1 <= coreI0) return false;
    return ((j == coreJ0 || j == coreJ1) && i >= coreI0 && i <= coreI1) ||
           ((i == coreI0 || i == coreI1) && j >= coreJ0 && j <= coreJ1);
}

namespace {

// What sets one tower apart from another of the same grid: its members and how the slab sits on the beams.
struct Framing {
    std::uint32_t material = 0;
    std::uint32_t beamMaterial = 0;  // the beams' (its rotation capacity is their connections')
    double frameWeight = 0.05;  // share added to the column loads for the frame's own weight
    std::function<std::uint32_t(double Pu, double Mu)> column;   // section for a column carrying Pu and Mu
    std::function<std::uint32_t(double wu, double& depth)> beam;  // section for a beam with factored load wu
    std::function<double(double depth)> slabLift;                 // slab mid-plane above the beam axis
    std::function<std::uint32_t(double length)> brace;            // section for a diagonal; none: no bracing
    // The core's concrete (spec.core), and its material's index in the model.
    bool hasWall = false;
    Material wallConcrete;
    std::uint32_t wallMaterial = 0;
};

constexpr double kWallCover = 0.04;  // m, a wall's face to its bars' centres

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

    // The core round the middle bays: two on an even grid, one on an odd.
    if (spec.core && f.hasWall && spec.baysX >= 3 && spec.baysY >= 3) {
        auto middle = [](int bays, int& c0, int& c1) {
            const int nb = bays % 2 == 0 ? 2 : 1;
            c0 = (bays - nb) / 2;
            c1 = c0 + nb;
        };
        middle(spec.baysX, t.coreI0, t.coreI1);
        middle(spec.baysY, t.coreJ0, t.coreJ1);
    }
    const bool core = t.coreI1 > t.coreI0;
    auto coreBayX = [&](int i, int j) { return core && (j == t.coreJ0 || j == t.coreJ1) && i >= t.coreI0 && i < t.coreI1; };
    auto coreBayY = [&](int i, int j) { return core && (i == t.coreI0 || i == t.coreI1) && j >= t.coreJ0 && j < t.coreJ1; };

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
                if (core && t.onCore(i, j)) {  // the core's wall stands here
                    t.columns[static_cast<std::size_t>((storey * ny + j) * nx + i)] = Tower::kNone;
                    continue;
                }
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
        const std::uint32_t id = m.addMember(a, b, sec, f.beamMaterial, MemberRole::Beam);
        m.members[id].lineLoad = {0.0, 0.0, -t.serviceLoad * tributary};
        m.panelLift = std::max(m.panelLift, f.slabLift(depth));
        t.beams.push_back(id);
    };
    for (int level = 1; level <= spec.floors; ++level) {
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i) {
                if (coreBayX(i, j)) continue;  // the core's wall spans here
                const double trib = (j == 0 || j == ny - 1) ? s / 4.0 : s / 2.0;
                addBeam(t.node(i, j, level), t.node(i + 1, j, level), trib);
            }
        for (int j = 0; j + 1 < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                if (coreBayY(i, j)) continue;
                const double trib = (i == 0 || i == nx - 1) ? s / 4.0 : s / 2.0;
                addBeam(t.node(i, j, level), t.node(i, j + 1, level), trib);
            }
        for (int j = 0; j + 1 < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i)
                m.panels.push_back({t.node(i, j, level), t.node(i + 1, j, level), t.node(i + 1, j + 1, level),
                                    t.node(i, j + 1, level)});
    }

    if (spec.diaphragm) {
        // Each bay's slab as an X of pinned struts, members of its panel (they go when it does). Their width makes
        // the X as strong as the slab, and as stiff in shear as the slab cracked (a quarter of G t, an estimate). For
        // a square bay a wide, two diagonals of area Ad at 45 degrees are E Ad / (sqrt 2 a) stiff in shear, so the
        // slab's own is Ad = sqrt 2 a t G / E, a band Ad / t wide. In compression a strut is as strong as concrete in
        // a bottle-shaped strut without the bars of ACI 318-14 23.5 (Table 23.4.3: 0.85 x 0.6 f'c); in tension the
        // cracks across it open and only the bars hold, both ways crossing them at 45 degrees: slabMesh Ad fy. They
        // tear after little stretch (an estimate). (Stiffer, the struts set the frame's time step: uncracked, 2.0 ms
        // against 3.1. A quarter of it is still far stiffer than the columns sideways, which is all the anchoring
        // needs.)
        const double fc = m.panelStrength;
        Material slab = makeConcrete(fc, spec.fyRebar);
        slab.tensionDuctility = 0.003;
        const std::uint32_t slabMat = m.addMaterial(slab);
        const double tSlab = spec.slabThickness;
        const std::size_t panels = m.panels.size();
        for (std::size_t p = 0; p < panels; ++p) {
            const std::array<std::uint32_t, 4> q = m.panels[p];
            for (int d = 0; d < 2; ++d) {
                const std::uint32_t a = q[static_cast<std::size_t>(d)], b = q[static_cast<std::size_t>(d + 2)];
                const double L = (m.nodes[b].pos - m.nodes[a].pos).norm();
                const double side = L / std::sqrt(2.0);
                Section st;
                st.shape = SectionShape::Rectangle;
                st.depth = st.width = tSlab;  // (an outline for whatever asks; never drawn)
                const double Ad = std::sqrt(2.0) * side * tSlab * slab.G / slab.E;
                st.A = 0.25 * Ad;
                st.Nc = 0.85 * 0.6 * fc * Ad;
                st.Nt = spec.slabMesh * Ad * spec.fyRebar;
                // A slab doesn't buckle as a strut would (it is a plate on its beams): bending stiffness enough that
                // Euler's load is a hundred times the crushing load, which leaves the crushing load all but whole.
                // Pinned, the strut bends with nothing, so this costs nothing; and it carries no torsion.
                st.Iy = st.Iz = 100.0 * st.Nc * L * L / (kPi * kPi * slab.E);
                st.J = 1e-9;
                st.My = st.Mz = st.Nc * L;
                st.Vy = st.Vz = st.Nc;
                st.massPerLength = 0.0;  // the slab's weight is in the beams' line loads
                const std::uint32_t id = m.addMember(a, b, m.addSection(st), slabMat, MemberRole::SlabStrip);
                m.members[id].pinned = 3;
                m.members[id].panel = static_cast<std::int32_t>(p);
                t.slabStruts.push_back(id);
            }
        }
    }

    if (core) {
        const double H = spec.storeyHeight;
        const double x0 = t.coreI0 * s, x1 = t.coreI1 * s, y0 = t.coreJ0 * s, y1 = t.coreJ1 * s;
        const int perBay = std::max(1, static_cast<int>(std::lround(s / spec.coreStrip)));
        const double ls = s / perBay;
        // Its faces: front (y0) and back (y1) along x, right (x1) and left (x0) along y, each from corner to corner.
        struct Face {
            bool alongX;
            double fixed, from, to;
        };
        const Face faces[4] = {{true, y0, x0, x1}, {false, x1, y0, y1}, {true, y1, x0, x1}, {false, x0, y0, y1}};
        std::map<std::array<long, 3>, std::uint32_t> extra;
        auto wallNode = [&](const Face& fc, double along, int level) -> std::uint32_t {
            const double x = fc.alongX ? along : fc.fixed, y = fc.alongX ? fc.fixed : along;
            const double gi = x / s, gj = y / s;
            if (std::abs(gi - std::round(gi)) < 1e-6 && std::abs(gj - std::round(gj)) < 1e-6)
                return t.node(static_cast<int>(std::lround(gi)), static_cast<int>(std::lround(gj)), level);
            const std::array<long, 3> k{std::lround(x * 1e3), std::lround(y * 1e3), level};
            auto [it, fresh] = extra.try_emplace(k, 0u);
            if (fresh) it->second = m.addNode({x, y, level * H}, level == 0 ? kFixAll : 0);
            return it->second;
        };
        auto strips = [&](const Face& fc) {
            std::vector<double> at;
            const int n = static_cast<int>(std::lround((fc.to - fc.from) / ls));
            for (int k = 0; k < n; ++k) at.push_back(fc.from + (k + 0.5) * ls);
            return at;
        };
        // Thickness, storey by storey from the top: the floors its grid points would carry as columns (a bay each,
        // they are all inside the building), and the wall above, at most half the wall's design strength (taken as a
        // tied column's, ACI 318-19 22.4.2: 0.65 x 0.80 x 0.85 f'c, the bars left out).
        const double perimeter = 2.0 * ((x1 - x0) + (y1 - y0));
        int points = 0;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) points += t.onCore(i, j) ? 1 : 0;
        const double area = points * s * s, strength = 0.65 * 0.80 * 0.85 * spec.coreFc;
        const double rho = f.wallConcrete.density;
        t.wallThickness.assign(static_cast<std::size_t>(spec.floors), 0.0);
        double above = 0;
        for (int st = spec.floors - 1; st >= 0; --st) {
            const double Pu = (1.0 + f.frameWeight) * (spec.floors - st) * area * t.designLoad + above;
            const double th = std::max(spec.coreMinWall, std::ceil(Pu / (perimeter * 0.5 * strength) / 0.05 - 1e-9) * 0.05);
            t.wallThickness[static_cast<std::size_t>(st)] = th;
            above += 1.2 * th * perimeter * H * rho * 9.81;
        }
        // The strips, between the floors' bands (none at the ground).
        std::map<long, std::uint32_t> stripSecs;
        for (int st = 0; st < spec.floors; ++st) {
            const double th = t.wallThickness[static_cast<std::size_t>(st)];
            const double clear = std::max(0.0, H - (st == 0 ? 0.0 : 0.5 * spec.coreBand) - 0.5 * spec.coreBand) / H;
            auto [it, fresh] = stripSecs.try_emplace(std::lround(th * 1e4) * 2 + (st == 0 ? 1 : 0), 0u);
            if (fresh) {
                Section sec = makeConcreteRect(f.wallConcrete, th, ls, spec.coreRebar, kWallCover, 0.7);
                sec.massPerLength = rho * th * ls * clear;
                it->second = m.addSection(sec);
            }
            for (const Face& fc : faces)
                for (const double at : strips(fc))
                    t.walls.push_back(m.addMember(wallNode(fc, at, st), wallNode(fc, at, st + 1), it->second, f.wallMaterial,
                                                  MemberRole::Wall, fc.alongX ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY()));
        }
        // The bands: the wall across each floor, strip to strip and through the grid points where the floor beams
        // frame in. Its strength and stiffness are those of the wall from half-way up the storey below to half-way up
        // the one above; it is drawn, and weighs, as the floor's band, the strips holding the rest. It carries the
        // floor beside it as the beam on that line would have.
        for (int l = 1; l <= spec.floors; ++l) {
            const double tb = t.wallThickness[static_cast<std::size_t>(l - 1)];
            const double tu = l < spec.floors ? t.wallThickness[static_cast<std::size_t>(l)] : tb;
            const double full = 0.5 * H + (l < spec.floors ? 0.5 * H : 0.0);
            Section band = makeConcreteRect(f.wallConcrete, std::min(tb, tu), full, spec.coreRebar, kWallCover, 0.7);
            band.depth = spec.coreBand;
            band.massPerLength = rho * 0.5 * (tb + tu) * spec.coreBand;
            const std::uint32_t sec = m.addSection(band);
            for (const Face& fc : faces) {
                std::vector<double> at = strips(fc);
                for (double g = fc.from; g <= fc.to + 1e-6; g += s) at.push_back(g);
                std::sort(at.begin(), at.end());
                for (std::size_t a = 0; a + 1 < at.size(); ++a) {
                    const std::uint32_t id = m.addMember(wallNode(fc, at[a], l), wallNode(fc, at[a + 1], l), sec,
                                                         f.wallMaterial, MemberRole::Wall, Eigen::Vector3d::UnitZ());
                    m.members[id].lineLoad = {0.0, 0.0, -t.serviceLoad * s / 2.0};
                    t.bands.push_back(id);
                }
            }
        }
    }

    // Diagonal bracing: an X of two pinned braces across a bay of a frame line, storey by storey.
    if (!f.brace || spec.bracing == 0) return;
    auto xBrace = [&](int i0, int j0, int i1, int j1, int storey) {
        const std::uint32_t a0 = t.node(i0, j0, storey), b0 = t.node(i1, j1, storey);
        const std::uint32_t a1 = t.node(i0, j0, storey + 1), b1 = t.node(i1, j1, storey + 1);
        const std::uint32_t sec = f.brace((m.nodes[b1].pos - m.nodes[a0].pos).norm());
        for (const auto [p, q] : {std::make_pair(a0, b1), std::make_pair(b0, a1)}) {
            const std::uint32_t id = m.addMember(p, q, sec, f.material, MemberRole::Brace);
            m.members[id].pinned = 3;
            t.braces.push_back(id);
        }
    };
    // The core: the middle bays (two by two on a grid of four or more), braced on its four sides.
    const int c0x = spec.baysX >= 4 ? spec.baysX / 2 - 1 : 0, c1x = spec.baysX >= 4 ? spec.baysX / 2 + 1 : spec.baysX;
    const int c0y = spec.baysY >= 4 ? spec.baysY / 2 - 1 : 0, c1y = spec.baysY >= 4 ? spec.baysY / 2 + 1 : spec.baysY;
    for (int storey = 0; storey < spec.floors; ++storey) {
        const bool hat = spec.bracing == 2 && storey == spec.floors - 1;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i + 1 < nx; ++i) {
                const bool face = j == 0 || j == ny - 1;
                const bool inCore = (j == c0y || j == c1y) && i >= c0x && i < c1x;
                if (coreBayX(i, j)) continue;  // a concrete core's wall is there
                if (hat || spec.bracing == 4 || (spec.bracing == 3 && face) || ((spec.bracing == 1 || spec.bracing == 2) && inCore))
                    xBrace(i, j, i + 1, j, storey);
            }
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j + 1 < ny; ++j) {
                const bool face = i == 0 || i == nx - 1;
                const bool inCore = (i == c0x || i == c1x) && j >= c0y && j < c1y;
                if (coreBayY(i, j)) continue;
                if (hat || spec.bracing == 4 || (spec.bracing == 3 && face) || ((spec.bracing == 1 || spec.bracing == 2) && inCore))
                    xBrace(i, j, i, j + 1, storey);
            }
    }
}

}  // namespace

TowerSpec concreteTowerSpec() {
    TowerSpec spec;
    spec.slabThickness = 0.2;
    spec.deadLoad = 0.2 * 2400.0 * 9.81 + 1.5e3;
    spec.slabMesh = 0.0018;  // ACI 318-19 24.4.3.2: at least 0.18 % of the slab each way (shrinkage and temperature)
    return spec;
}

Tower designSteelTower(const TowerSpec& spec) {
    Tower t;
    Model& m = t.model;
    m.panelThickness = spec.slabThickness;
    const Material steel = makeSteel(spec.fy);
    const Material built = makeSteel(spec.expectedYield * spec.fy);
    auto boxes = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    auto beams = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    Framing f;
    f.material = m.addMaterial(built);
    Material connected = built;
    connected.rotationCapacity = spec.connectionRotation;
    f.beamMaterial = m.addMaterial(connected);
    f.column = [&, boxes](double Pu, double) {  // moments are left to the column reserve
        double b = 0, wall = 0;
        sizeColumn(steel, Pu, spec.storeyHeight, spec.columnReserve, b, wall);
        auto [it, fresh] = boxes->try_emplace(key(b, wall), 0u);
        if (fresh) it->second = m.addSection(makeSteelBox(built, b, wall));
        return it->second;
    };
    f.beam = [&, beams](double wu, double& depth) {
        double h = 0, bf = 0, tw = 0, tf = 0;
        sizeBeam(steel, spec.span, wu * spec.beamFactor, h, bf, tw, tf);
        depth = h;
        auto [it, fresh] = beams->try_emplace(key(h * 100 + bf, tw * 100 + tf), 0u);
        if (fresh) it->second = m.addSection(makeSteelI(built, h, bf, tw, tf));
        return it->second;
    };
    // The slab bears on the beams' top flanges.
    f.slabLift = [&](double depth) { return 0.5 * depth + 0.5 * m.panelThickness; };
    if (spec.core) {
        f.hasWall = true;
        f.wallConcrete = makeConcrete(spec.coreFc, spec.fyRebar);
        f.wallMaterial = m.addMaterial(f.wallConcrete);
    }
    auto braceSecs = std::make_shared<std::map<std::pair<long, long>, std::uint32_t>>();
    f.brace = [&, braceSecs](double length) {  // a square hollow section that carries braceForce over its length
        double b = 0, wall = 0;
        sizeColumn(steel, spec.braceForce, length, 1.0, b, wall);
        auto [it, fresh] = braceSecs->try_emplace(key(b, wall), 0u);
        if (fresh) it->second = m.addSection(makeSteelBox(built, b, wall));
        return it->second;
    };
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
    f.material = f.beamMaterial = m.addMaterial(concrete);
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
    if (spec.core) {
        f.hasWall = true;
        f.wallConcrete = makeConcrete(spec.coreFc, spec.fyRebar);
        f.wallMaterial = m.addMaterial(f.wallConcrete);
    }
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
            if (mem.role != MemberRole::Wall)  // the core carries its own
            weight += t.model.sections[mem.section].massPerLength * 9.81 *
                      (t.model.nodes[mem.n1].pos - t.model.nodes[mem.n0].pos).norm();
        const double floors = spec.floors * spec.baysX * spec.baysY * spec.span * spec.span * t.designLoad;
        const double actual = 1.2 * weight / floors;
        if (actual <= share + 0.005 || pass == 4) return t;
        share = actual + 0.01;
    }
}

}  // namespace dc::structure

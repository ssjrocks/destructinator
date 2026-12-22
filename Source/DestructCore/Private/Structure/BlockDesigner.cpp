// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/BlockDesigner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>

namespace dc::structure {

namespace {
constexpr double kCover = 0.03;  // m, a wall's face to its bars' centres
}  // namespace

std::uint32_t Block::wall(int w, int k, int storey) const {
    const int K = std::max(strips, piers);
    if (w < 0 || w >= wallsPerStorey() || k < 0 || k >= wallCount(w) || storey < 0 || storey >= spec.floors) return kNone;
    return walls[static_cast<std::size_t>((storey * wallsPerStorey() + w) * K + k)];
}

Block designBlock(const BlockSpec& specIn) {
    Block out;
    BlockSpec spec = specIn;
    spec.bays = std::max(1, spec.bays);
    spec.floors = std::max(1, spec.floors);
    out.spec = spec;
    Model& m = out.model;
    const int F = spec.floors, B = spec.bays;
    const double D = spec.depth, H = spec.storeyHeight;
    const Material concrete = makeConcrete(spec.fc, spec.fyRebar);
    const auto mc = m.addMaterial(concrete);
    const double rho = concrete.density, g = 9.81;

    // Floor loads (the slab's own weight included), analysed and factored (1.2 D + 1.6 L).
    const double slabWeight = spec.slab * rho * g;
    out.serviceLoad = slabWeight + spec.finishes + spec.liveFraction * spec.liveLoad;
    out.designLoad = 1.2 * (slabWeight + spec.finishes) + 1.6 * spec.liveLoad;
    const double roofService = slabWeight + spec.roofDead + spec.liveFraction * spec.roofLive;
    const double roofDesign = 1.2 * (slabWeight + spec.roofDead) + 1.6 * spec.roofLive;

    // The cross walls' strips, front to back, on lines s apart from the front wall to the back (half as wide there,
    // where the cross walls meet them), and the slab's panel rows from line to line: every node along a band is a
    // strip's, and every band as long as the strips are wide (a short one, or a node with only a band's mass, would
    // set a far shorter time step).
    const int n = std::max(2, static_cast<int>(std::lround(D / spec.stripLength)));
    const double s = D / n;
    out.strips = n + 1;
    out.piers = B;
    std::vector<double> sy(static_cast<std::size_t>(n) + 1);
    for (int k = 0; k <= n; ++k) sy[k] = k * s;
    const std::vector<double>& rows = sy;
    const int nRows = n;

    // Cross-wall thickness, storey by storey from the top: an inner wall carries a bay of every floor above and
    // the wall above, at most half its design strength (a tied column's, ACI 318-19 22.4.2: 0.65 x 0.80 x 0.85 f'c,
    // the bars left out), and is at least crossWall thick, in 20 mm steps.
    const double strength = 0.65 * 0.80 * 0.85 * spec.fc;
    out.thickness.assign(static_cast<std::size_t>(F), spec.crossWall);
    double above = 0, Pu0 = 0;
    for (int st = F - 1; st >= 0; --st) {
        const double Pu = ((F - st - 1) * out.designLoad + roofDesign) * spec.bay * D + above;
        const double t = std::max(spec.crossWall, std::ceil(Pu / (D * 0.5 * strength) / 0.02 - 1e-9) * 0.02);
        out.thickness[static_cast<std::size_t>(st)] = t;
        above += 1.2 * t * D * H * rho * g;
        if (st == 0) Pu0 = Pu;
    }
    out.wallUse = Pu0 / (D * out.thickness[0] * strength);

    std::map<std::array<long long, 3>, std::uint32_t> ids;
    auto node = [&](double x, double y, int l) {
        const std::array<long long, 3> key{std::llround(x * 1000), std::llround(y * 1000), l};
        if (auto it = ids.find(key); it != ids.end()) return it->second;
        const std::uint32_t id = m.addNode({x, y, l * H}, l == 0 ? kFixAll : 0);
        ids.emplace(key, id);
        return id;
    };
    auto member = [&](std::uint32_t a, std::uint32_t b, std::uint32_t sec, MemberRole role, const Eigen::Vector3d& up) {
        return m.addMember(a, b, sec, mc, role, up);
    };

    // The front and back walls: a pier in the middle of each bay between two windows, the cross walls' ends at the
    // windows' other sides, and a spandrel across each floor from the window heads below to the sills above.
    const double pier = std::max(0.3, spec.bay - 2.0 * spec.windowWidth - spec.crossWall);
    const double spandrel = std::max(0.2, H - spec.windowHeight);
    auto below = [&](int l) { return l == 0 ? 0.0 : 0.5 * spandrel; };
    auto aboveL = [&](int l) { return l == 0 ? 0.0 : l == F ? spec.parapet : 0.5 * spandrel; };

    const int K = std::max(out.strips, out.piers);
    out.walls.assign(static_cast<std::size_t>(F) * out.wallsPerStorey() * K, Block::kNone);
    auto slot = [&](int st, int w, int k) -> std::uint32_t& {
        return out.walls[static_cast<std::size_t>((st * out.wallsPerStorey() + w) * K + k)];
    };
    for (int st = 0; st < F; ++st) {
        const double t = out.thickness[static_cast<std::size_t>(st)];
        // The strips stand between the floors' bands (none at the ground), which weigh the wall across them.
        const double clear = std::max(0.0, H - (st == 0 ? 0.0 : 0.5 * spec.band) - 0.5 * spec.band) / H;
        // (The end strips' lines are on the front and back walls: they are drawn from there in.)
        std::uint32_t stripSec[3];
        for (int end = 0; end < 3; ++end) {
            const double width = end ? 0.5 * s : s;
            Section strip = makeConcreteWall(concrete, t, width, spec.rebar, kCover, 0.7);
            strip.massPerLength = rho * t * width * clear;
            strip.offset = end == 1 ? 0.5 * width : end == 2 ? -0.5 * width : 0.0;
            stripSec[end] = m.addSection(strip);
        }
        for (int w = 0; w <= B; ++w)
            for (int k = 0; k <= n; ++k)
                slot(st, w, k) = member(node(w * spec.bay, sy[k], st), node(w * spec.bay, sy[k], st + 1),
                                        stripSec[k == 0 ? 1 : k == n ? 2 : 0], MemberRole::Wall, Eigen::Vector3d::UnitY());
        const double clearF = std::max(0.0, H - aboveL(st) - below(st + 1)) / H;
        Section pierSec = makeConcreteWall(concrete, spec.facadeWall, pier, spec.rebar, kCover, 0.7);
        pierSec.massPerLength = rho * spec.facadeWall * pier * clearF;
        const std::uint32_t pierId = m.addSection(pierSec);
        for (const auto& [w, y] : {std::pair{B + 1, 0.0}, std::pair{B + 2, D}})
            for (int b = 0; b < B; ++b)
                slot(st, w, b) = member(node((b + 0.5) * spec.bay, y, st), node((b + 0.5) * spec.bay, y, st + 1), pierId,
                                        MemberRole::Wall, Eigen::Vector3d::UnitX());
    }

    for (int l = 1; l <= F; ++l) {
        // Each cross wall across the floor: the wall from half-way up the storey below to half-way up the one above,
        // strip to strip and through the slab's corners; drawn, and weighing, as the floor's band. It carries the
        // slab spanning to it from either side (half a bay each; the end walls, one).
        const double tb = out.thickness[static_cast<std::size_t>(l - 1)];
        const double tu = l < F ? out.thickness[static_cast<std::size_t>(l)] : tb;
        Section solid = makeConcreteWall(concrete, std::min(tb, tu), 0.5 * H + (l < F ? 0.5 * H : 0.0), spec.rebar, kCover, 0.7);
        // In the solid wall the band stands for, the wall cannot hinge along an upright line between two strips (a
        // frame's beam would, at its ends): it gives way there by shearing, so the band bends up to what brings it
        // to its shear strength.
        const double fold = std::max(1.0, 0.5 * s * solid.Vy / solid.Mz);
        solid.Mz *= fold;
        solid.Mbz *= fold;
        solid.depth = spec.band;
        solid.massPerLength = rho * 0.5 * (tb + tu) * spec.band;
        const std::uint32_t solidSec = m.addSection(solid);
        const double floorLoad = l == F ? roofService : out.serviceLoad;
        const std::vector<double>& ys = rows;
        for (int w = 0; w <= B; ++w) {
            const double trib = (w == 0 || w == B) ? 0.5 * spec.bay : spec.bay;
            for (std::size_t a = 0; a + 1 < ys.size(); ++a) {
                const std::uint32_t id = member(node(w * spec.bay, ys[a], l), node(w * spec.bay, ys[a + 1], l), solidSec,
                                                MemberRole::Wall, Eigen::Vector3d::UnitZ());
                m.members[id].lineLoad = {0.0, 0.0, -floorLoad * trib};
                out.bands.push_back(id);
            }
        }
        // The front and back walls' spandrels, cross wall to pier to cross wall.
        const std::uint32_t spandrelSec =
            m.addSection(makeConcreteWall(concrete, spec.facadeWall, below(l) + aboveL(l), spec.rebar, kCover, 0.7));
        std::vector<double> xs;
        for (int b = 0; b <= B; ++b) xs.push_back(b * spec.bay);
        for (int b = 0; b < B; ++b) xs.push_back((b + 0.5) * spec.bay);
        std::sort(xs.begin(), xs.end());
        for (const double y : {0.0, D})
            for (std::size_t a = 0; a + 1 < xs.size(); ++a)
                out.bands.push_back(member(node(xs[a], y, l), node(xs[a + 1], y, l), spandrelSec, MemberRole::Wall,
                                           Eigen::Vector3d::UnitZ()));
        // The slab, bay by bay and row by row: it spans one way, wall to wall.
        for (int b = 0; b < B; ++b)
            for (int r = 0; r < nRows; ++r) {
                const double x0 = b * spec.bay, x1 = (b + 1) * spec.bay, y0 = rows[r], y1 = rows[r + 1];
                m.panels.push_back({node(x0, y0, l), node(x1, y0, l), node(x1, y1, l), node(x0, y1, l)});
            }
    }
    out.facade.assign(m.members.size(), 0);
    for (std::size_t i = 0; i < m.members.size(); ++i) {
        const Eigen::Vector3d a = m.nodes[m.members[i].n0].pos, b = m.nodes[m.members[i].n1].pos;
        // Along the front or back wall, or upright in it between two windows.
        const bool inFacade = (std::abs(a.y()) < 1e-6 && std::abs(b.y()) < 1e-6) || (std::abs(a.y() - D) < 1e-6 && std::abs(b.y() - D) < 1e-6);
        const double bays = a.x() / spec.bay;
        out.facade[i] = inFacade && (std::abs(a.x() - b.x()) > 1e-6 || std::abs(bays - std::round(bays)) > 1e-6);
    }

    m.panelThickness = spec.slab;
    m.panelStrength = spec.fc;
    m.panelMaterial = MaterialKind::ReinforcedConcrete;
    m.panelDensity = rho;
    m.panelLift = 0.0;  // cast with the walls, centred on the floor line
    return out;
}

}  // namespace dc::structure

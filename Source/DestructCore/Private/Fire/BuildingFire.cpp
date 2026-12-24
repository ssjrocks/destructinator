// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Fire/BuildingFire.h"

#include "Fire/FireCurves.h"
#include "Fire/FireMaterials.h"
#include "Physics/Blast.h"
#include "Structure/DynamicFrame.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace dc::fire {

using structure::MaterialKind;
using structure::MemberRole;
using structure::Model;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLevelTol = 0.05;    // m: panels this close in height are one floor
constexpr double kEdgeTol = 0.05;     // m: bays this close share an edge
constexpr double kProbe = 0.3;        // m off a member's face: where it looks for its compartment
constexpr double kMinStorey = 1.8;    // m: a lower gap between floors is no room (a ground slab, a mezzanine)
constexpr double kMinOpening = 0.5;   // m of edge
constexpr double kMemberStep = 5.0;   // s of fire time between members' updates (EN 1993-1-2 (4.25)'s limit)
// Sprayed mineral fibre (EN 1993-1-2 Table... gives none; ECCS No. 89 / Franssen and Vila Real's typical values).
constexpr double kSprayLambda = 0.12, kSprayRho = 300.0, kSprayC = 1200.0;
constexpr double kCriticalC = 550.0;  // C: the steel temperature a rating is sized for (EN 13381-4's usual)

SolidSpec solid(SolidKind kind, double thickness, double density, double moisture, bool backToAir) {
    SolidSpec s;
    s.kind = kind;
    s.thickness = thickness;
    s.density = density;
    s.moisture = moisture;
    s.backToAir = backToAir;
    s.dx = std::min(0.0025, thickness / 8);
    s.emissivity = kind == SolidKind::Timber ? kTimberEmissivity : 0.7;  // EN 1992-1-2 3.1, EN 1995-1-2
    return s;
}
SolidSpec floorSolid(const Model& m) {
    // Timber floors: the boards (charred through, the floor has burnt through: EN 1995-1-2 3.4.2's 0.65 mm/min in
    // the standard fire). Slabs: the concrete, its top in the room above.
    if (m.panelMaterial == MaterialKind::Timber) return solid(SolidKind::Timber, m.panelThickness, 450.0, 0.12, true);
    return solid(SolidKind::Concrete, m.panelThickness, 2300.0, 0.015, true);
}

struct Rect {
    double x0, y0, x1, y1;
};

// Along an edge of a: its line (x = c, or y = c), its outward normal and its extent.
struct Edge {
    bool alongX;  // the edge runs along x (y = c)
    double c, lo, hi, nx, ny;
};
Edge edgeOf(const Rect& r, int k) {
    switch (k) {
        case 0: return {true, r.y0, r.x0, r.x1, 0, -1};
        case 1: return {false, r.x1, r.y0, r.y1, 1, 0};
        case 2: return {true, r.y1, r.x0, r.x1, 0, 1};
        default: return {false, r.x0, r.y0, r.y1, -1, 0};
    }
}

}  // namespace

BuildingFireSpec fireSpecFor(const Model& model) {
    BuildingFireSpec s;
    bool masonry = false, steel = false, concreteWalls = false;
    for (const auto& mem : model.members) {
        const MaterialKind k = model.materials[mem.material].kind;
        masonry |= k == MaterialKind::Masonry;
        steel |= k == MaterialKind::Steel;
        concreteWalls |= mem.role == MemberRole::Wall && k == MaterialKind::ReinforcedConcrete;
    }
    if (masonry) {
        // A brick walk-up of flats: solid brick walls, sash windows (about a third of the front), no protection.
        s.use = Occupancy::Dwelling;
        s.walls = solid(SolidKind::Brick, 0.3, 1900.0, 0.0, false);
        s.glazing = 0.35;
        s.downstand = 0.0;
    } else if (concreteWalls) {
        s.use = Occupancy::Dwelling;  // a block of flats: concrete cross walls between them
        s.walls = solid(SolidKind::Concrete, 0.18, 2300.0, 0.015, false);
        s.glazing = 0.4;
        s.downstand = 0.0;
    } else {
        s.use = Occupancy::Office;  // a frame: open-plan offices behind ribbon windows
        s.glazing = steel ? 0.6 : 0.5;
    }
    s.protectSteel = steel;
    return s;
}

BuildingFire::BuildingFire(const Model& model, const BuildingFireSpec& spec)
    : spec_(spec), slabT_(model.panelThickness), protect_(spec.protectSteel) {
    const auto& nodes = model.nodes;
    double ground = std::numeric_limits<double>::infinity();
    for (const auto& n : nodes) ground = std::min(ground, n.pos.z());

    // The floors' levels, and a storey under each that has room under it.
    std::vector<double> levels;
    for (const auto& p : model.panels) {
        const double z = nodes[p[0]].pos.z();
        if (std::none_of(levels.begin(), levels.end(), [&](double l) { return std::abs(l - z) < kLevelTol; }))
            levels.push_back(z);
    }
    std::sort(levels.begin(), levels.end());
    std::vector<int> storeyUnder(levels.size(), -1);
    for (std::size_t l = 0; l < levels.size(); ++l) {
        const double lo = l == 0 ? ground : levels[l - 1];
        if (levels[l] - lo < kMinStorey) continue;
        storeyUnder[l] = static_cast<int>(storeyZ0_.size());
        storeyZ0_.push_back(lo);
        storeyZ1_.push_back(levels[l]);
    }
    storeyComps_.resize(storeyZ0_.size());
    auto levelOf = [&](double z) {
        for (std::size_t l = 0; l < levels.size(); ++l)
            if (std::abs(levels[l] - z) < kLevelTol) return static_cast<int>(l);
        return -1;
    };

    // One compartment under each floor panel.
    panels_.resize(model.panels.size());
    std::vector<Rect> rects;
    std::vector<int> rectPanel, rectStorey;
    for (std::size_t p = 0; p < model.panels.size(); ++p) {
        const auto& q = model.panels[p];
        Rect r{1e30, 1e30, -1e30, -1e30};
        double ax = 0, ay = 0, area = 0;
        for (int k = 0; k < 4; ++k) {
            const auto& a = nodes[q[k]].pos;
            const auto& b = nodes[q[(k + 1) % 4]].pos;
            r.x0 = std::min(r.x0, a.x()), r.y0 = std::min(r.y0, a.y());
            r.x1 = std::max(r.x1, a.x()), r.y1 = std::max(r.y1, a.y());
            area += a.x() * b.y() - b.x() * a.y();
            ax += a.x() / 4, ay += a.y() / 4;
        }
        PanelInfo& pi = panels_[p];
        pi.area = 0.5 * std::abs(area);
        pi.x = ax, pi.y = ay;
        pi.timber = model.panelMaterial == MaterialKind::Timber;
        const int l = levelOf(nodes[q[0]].pos.z());
        if (l < 0 || storeyUnder[l] < 0) continue;
        rects.push_back(r);
        rectPanel.push_back(static_cast<int>(p));
        rectStorey.push_back(storeyUnder[l]);
    }

    // Bays of one storey that share an edge: open plan under the downstand beams, unless walls stand on the line.
    struct WallLine {
        Eigen::Vector2d a, b;
        double z0, z1;
    };
    std::vector<WallLine> walls;
    for (const auto& mem : model.members) {
        if (mem.role != MemberRole::Wall) continue;
        const Eigen::Vector3d p0 = nodes[mem.n0].pos, p1 = nodes[mem.n1].pos, d = (p1 - p0).normalized();
        const Eigen::Vector3d c = 0.5 * (p0 + p1);
        WallLine w{p0.head<2>(), p1.head<2>(), std::min(p0.z(), p1.z()), std::max(p0.z(), p1.z())};
        if (std::abs(d.z()) > 0.7) {
            // A vertical piece of wall: its length (the section's depth) runs along the up hint.
            Eigen::Vector3d y = mem.upHint - mem.upHint.dot(d) * d;
            y.z() = 0;
            if (y.norm() < 1e-6) continue;
            y.normalize();
            const double half = 0.5 * model.sections[mem.section].depth;
            w.a = (c - half * y).head<2>(), w.b = (c + half * y).head<2>();
        }
        walls.push_back(w);
    }
    auto wallLength = [&](const Edge& e, double lo, double hi, double z0, double z1) {
        double len = 0;
        for (const auto& w : walls) {
            if (w.z1 < z0 + 0.3 || w.z0 > z1 - 0.3) continue;
            const double ca = e.alongX ? w.a.y() : w.a.x(), cb = e.alongX ? w.b.y() : w.b.x();
            if (std::abs(ca - e.c) > kProbe || std::abs(cb - e.c) > kProbe) continue;
            const double sa = e.alongX ? w.a.x() : w.a.y(), sb = e.alongX ? w.b.x() : w.b.y();
            len += std::max(0.0, std::min(hi, std::max(sa, sb)) - std::max(lo, std::min(sa, sb)));
        }
        return std::min(len, hi - lo);
    };

    const std::size_t nr = rects.size();
    struct Shared {
        int other;
        double lo, hi, open;
    };
    std::vector<std::array<std::vector<Shared>, 4>> shared(nr);
    for (std::size_t i = 0; i < nr; ++i)
        for (std::size_t j = 0; j < nr; ++j) {
            if (i == j || rectStorey[i] != rectStorey[j]) continue;
            for (int k = 0; k < 4; ++k) {
                const Edge e = edgeOf(rects[i], k), f = edgeOf(rects[j], (k + 2) % 4);
                if (std::abs(e.c - f.c) > kEdgeTol) continue;
                const double lo = std::max(e.lo, f.lo), hi = std::min(e.hi, f.hi);
                if (hi - lo < kMinOpening) continue;
                const int s = rectStorey[i];
                const double open = (hi - lo) - wallLength(e, lo, hi, storeyZ0_[s], storeyZ1_[s]);
                shared[i][k].push_back({static_cast<int>(j), lo, hi, open});
            }
        }

    // The compartments: walls where walls are (shared lines with walls on them, the outside less its windows).
    const FuelSpec fuel = fuelFor(spec_.use);
    const SolidSpec slab = floorSolid(model);
    std::vector<int> compOf(nr, -1);
    for (std::size_t i = 0; i < nr; ++i) {
        const Rect& r = rects[i];
        const int s = rectStorey[i];
        CompartmentSpec cs;
        cs.x0 = r.x0, cs.y0 = r.y0, cs.z0 = storeyZ0_[s];
        cs.x1 = r.x1, cs.y1 = r.y1, cs.z1 = storeyZ1_[s];
        cs.fuel = fuel;
        cs.ceiling = slab;
        cs.floor = std::abs(cs.z0 - ground) < kLevelTol ? solid(SolidKind::Concrete, 0.2, 2300.0, 0.015, false) : slab;
        cs.walls = spec_.walls;
        const double h = cs.z1 - cs.z0;
        double wall = 0;
        for (int k = 0; k < 4; ++k) {
            const Edge e = edgeOf(r, k);
            double sharedLen = 0;
            for (const auto& sh : shared[i][k]) {
                sharedLen += sh.hi - sh.lo;
                wall += (sh.hi - sh.lo - sh.open) * h;
            }
            const double free = std::max(0.0, (e.hi - e.lo) - sharedLen);
            const double sill = spec_.sill, soffit = std::max(sill + 0.3, h - spec_.head);
            wall += free * h - (free > kMinOpening ? spec_.glazing * free * (soffit - sill) : 0.0);
        }
        cs.wallArea = std::max(wall, 0.0);
        compOf[i] = zones_.addCompartment(cs);
        comps_.emplace_back();
        Comp& c = comps_.back();
        c.storey = s;
        storeyComps_[s].push_back(compOf[i]);
        panels_[rectPanel[i]].below = compOf[i];
    }
    for (Comp& c : comps_) {
        c.concreteH = c.concreteC = ThermalProfile(solid(SolidKind::Concrete, 0.3, 2300.0, 0.015, false));
        c.brickH = ThermalProfile(solid(SolidKind::Brick, 0.3, 1900.0, 0.0, false));
        c.timberH = c.timberC = ThermalProfile(solid(SolidKind::Timber, 0.1, 450.0, 0.12, false));
    }

    // Openings: open plan between bays (once per pair), windows in the outside walls.
    for (std::size_t i = 0; i < nr; ++i) {
        const int a = compOf[i];
        const CompartmentSpec& cs = zones_.spec(a);
        for (int k = 0; k < 4; ++k) {
            const Edge e = edgeOf(rects[i], k);
            double sharedLen = 0;
            for (const auto& sh : shared[i][k]) {
                sharedLen += sh.hi - sh.lo;
                if (sh.other < static_cast<int>(i) || sh.open < kMinOpening) continue;
                VentSpec v;
                v.a = a, v.b = compOf[sh.other], v.kind = VentKind::Open;
                v.continuousFuel = true;
                v.width = sh.open;
                v.sill = cs.z0;
                v.soffit = std::max(cs.z0 + 1.0, cs.z1 - spec_.downstand);
                const double mid = 0.5 * (sh.lo + sh.hi);
                v.x = e.alongX ? mid : e.c, v.y = e.alongX ? e.c : mid;
                v.nx = e.nx, v.ny = e.ny;
                zones_.addVent(v);
            }
            const double free = (e.hi - e.lo) - sharedLen;
            if (free < kMinOpening || spec_.glazing <= 0) continue;
            VentSpec w;
            w.a = a, w.b = kOutside, w.kind = VentKind::Window;
            w.width = spec_.glazing * free;
            w.sill = cs.z0 + spec_.sill;
            w.soffit = std::max(w.sill + 0.3, cs.z1 - spec_.head);
            const double mid = 0.5 * (e.lo + e.hi);
            w.x = e.alongX ? mid : e.c, w.y = e.alongX ? e.c : mid;
            w.nx = e.nx, w.ny = e.ny;
            zones_.addVent(w);
        }
    }

    // What is above each floor panel.
    for (std::size_t p = 0; p < panels_.size(); ++p) {
        const double z = nodes[model.panels[p][0]].pos.z() + 0.5;
        panels_[p].above = compartmentAt({panels_[p].x, panels_[p].y, z});
    }

    // Members: what they are, and which compartment each face looks into. Protection is sized once per section and
    // rating (each sizing heats the section through its whole rating).
    std::map<std::pair<double, double>, double> sized;
    members_.resize(model.members.size());
    for (std::size_t i = 0; i < model.members.size(); ++i) {
        const auto& mem = model.members[i];
        const auto& sec = model.sections[mem.section];
        const auto& mat = model.materials[mem.material];
        MemberHeat& h = members_[i];
        const Eigen::Vector3d p0 = nodes[mem.n0].pos, p1 = nodes[mem.n1].pos;
        const Eigen::Vector3d x = (p1 - p0).normalized();
        Eigen::Vector3d y = mem.upHint - mem.upHint.dot(x) * x;
        if (y.norm() < 1e-6) y = std::abs(x.z()) < 0.9 ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
        y.normalize();
        const Eigen::Vector3d z = x.cross(y);
        h.centre = 0.5 * (p0 + p1);
        h.depth = sec.depth, h.width = sec.width;
        const bool vertical = std::abs(x.z()) > 0.7;
        h.ceiling = !vertical && mem.role != MemberRole::Wall;
        const bool slabStrip = mem.role == MemberRole::SlabStrip || mem.panel >= 0;
        switch (mat.kind) {
            case MaterialKind::Steel: h.kind = Heat::Steel; break;
            case MaterialKind::ReinforcedConcrete: h.kind = slabStrip ? Heat::Slab : Heat::Concrete; break;
            case MaterialKind::Masonry: h.kind = Heat::Masonry; break;
            case MaterialKind::Timber: h.kind = Heat::Timber; break;
        }
        const Eigen::Vector3d dirs[4] = {y, -y, z, -z};
        const double half[4] = {0.5 * h.depth, 0.5 * h.depth, 0.5 * h.width, 0.5 * h.width};
        if (h.kind == Heat::Slab) {
            // A strip of slab: heated through its soffit, the ceiling of the room under it (slot 3 here).
            for (int f = 0; f < 3; ++f) h.covered[f] = true;
            h.face[3] = compartmentAt({h.centre.x(), h.centre.y(), h.centre.z() - 0.25});
        } else {
            for (int f = 0; f < 4; ++f) {
                // A beam's top carries the floor; a wall's ends (or a band's top and bottom) run on into more wall.
                if (h.ceiling && dirs[f].z() > 0.7) h.covered[f] = true;
                if (mem.role == MemberRole::Wall && f < 2) h.covered[f] = true;
                if (h.covered[f]) continue;
                Eigen::Vector3d q = h.centre + dirs[f] * (half[f] + kProbe);
                if (h.ceiling && dirs[f].z() > -0.7) q.z() -= 0.25;
                h.face[f] = compartmentAt(q);
            }
        }
        if (h.kind == Heat::Steel) {
            const bool threeSided = h.ceiling;
            h.length = (p1 - p0).norm();
            h.mass = kSteelDensity * sec.A * h.length;
            h.bare.sectionFactor = steelSectionFactor(sec, threeSided);
            h.coated.sectionFactor = steelProtectedFactor(sec, threeSided, false);
            h.coated.lambdaP = kSprayLambda, h.coated.rhoP = kSprayRho, h.coated.cP = kSprayC;
            const double rating = vertical ? spec_.columnRating : spec_.beamRating;
            const auto key = std::make_pair(h.coated.sectionFactor, rating);
            auto it = sized.find(key);
            if (it == sized.end())
                it = sized.emplace(key, std::max(0.0, protectionThickness(h.coated.sectionFactor, kSprayLambda, kSprayRho,
                                                                          kSprayC, rating, kCriticalC))).first;
            h.coated.dp = it->second;
        }
        if (h.kind == Heat::Concrete && sec.Nc > 0)
            h.share = std::clamp(0.85 * mat.fc * sec.A / sec.Nc, 0.2, 1.0);
    }
}

int BuildingFire::compartmentAt(const Eigen::Vector3d& p) const {
    for (std::size_t s = 0; s < storeyZ0_.size(); ++s) {
        if (p.z() < storeyZ0_[s] || p.z() >= storeyZ1_[s]) continue;
        for (int c : storeyComps_[s]) {
            const CompartmentSpec& cs = zones_.spec(c);
            if (p.x() >= cs.x0 - 1e-6 && p.x() <= cs.x1 + 1e-6 && p.y() >= cs.y0 - 1e-6 && p.y() <= cs.y1 + 1e-6)
                return c;
        }
    }
    return -1;
}

int BuildingFire::blast(const Eigen::Vector3d& p, double kgTnt) {
    if (kgTnt <= 0) return 0;
    int broken = 0;
    for (int v = 0; v < zones_.ventCount(); ++v) {
        const VentSpec& s = zones_.ventSpec(v);
        if (zones_.isLeak(v) || s.kind != VentKind::Window || zones_.ventOpen(v)) continue;
        const Eigen::Vector3d c(s.x, s.y, 0.5 * (s.sill + s.soffit));
        const std::uint32_t hash = static_cast<std::uint32_t>(v) * 2654435761u;
        const double strength = kGlassBlastLo + (kGlassBlastHi - kGlassBlastLo) * ((hash >> 8) & 0xffff) / 65535.0;
        if (physics::blastOverpressure(std::max((c - p).norm(), 0.1), kgTnt) < strength) continue;
        zones_.setVentOpen(v, true);
        ++broken;
    }
    return broken;
}

int BuildingFire::windowOn(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double* t) const {
    int best = -1;
    double bestT = std::numeric_limits<double>::infinity();
    for (int v = 0; v < zones_.ventCount(); ++v) {
        const VentSpec& s = zones_.ventSpec(v);
        if (zones_.isLeak(v) || s.kind != VentKind::Window || s.b != kOutside) continue;
        // Its plane, through (x, y) with the plan normal (nx, ny); across it, (-ny, nx).
        const double da = (a.x() - s.x) * s.nx + (a.y() - s.y) * s.ny, db = (b.x() - s.x) * s.nx + (b.y() - s.y) * s.ny;
        if ((da > 0) == (db > 0) || da == db) continue;
        const double u = da / (da - db);
        const Eigen::Vector3d p = a + u * (b - a);
        const double across = -(p.x() - s.x) * s.ny + (p.y() - s.y) * s.nx;
        if (std::abs(across) > 0.5 * s.width || p.z() < s.sill || p.z() > s.soffit || u >= bestT) continue;
        best = v, bestT = u;
    }
    if (t && best >= 0) *t = bestT;
    return best;
}

double BuildingFire::addHeat(std::uint32_t member, double joules, double massKg) {
    if (member >= members_.size()) return kAmbient;
    MemberHeat& m = members_[member];
    if (m.kind != Heat::Steel || joules <= 0 || massKg <= 0) return m.T;
    // The length heated: a new spot, or a longer one with the heat already in it spread over it.
    const double share = std::clamp(massKg / std::max(m.mass, 1e-9), 1e-6, 1.0);
    if (m.spot <= 0) m.spot = share, m.spotT = m.T, m.spotAst = m.ast, m.spotAge = 0;
    if (share > m.spot) m.spotT = m.T + (m.spotT - m.T) * m.spot / share, m.spot = share;
    const double had = m.spotT - m.T, perKg = joules / std::max(m.spot * m.mass, 1e-9);
    constexpr double kMelt = 273.15 + 1500.0;  // structural steel melts at about 1,450-1,520 C
    // In pieces of 2 kJ/kg (about 4 K), the specific heat taken at each piece's start: its 735 C peak is 5,000 J/kg K.
    for (double left = perKg; left > 0 && m.spotT < kMelt;) {
        const double q = std::min(left, 2000.0);
        m.spotT += q / steelSpecificHeat(m.spotT - 273.15);
        left -= q;
    }
    m.spotT = std::min(m.spotT, kMelt);
    // Its age (how far the heat has spread out of it: coolSpot) is that of the heat in it, the new heat's being 0.
    m.spotAge *= std::clamp(had / std::max(m.spotT - m.T, 1e-9), 0.0, 1.0);
    m.fire = steelMemberFire(m);
    return m.spotT;
}

MemberFire BuildingFire::steelMemberFire(const MemberHeat& m) {
    const MemberFire rest = steelFire(m.T);
    if (m.spot <= 0) return rest;
    // The hot length and the rest in series: the weaker gives way, each expands and shortens over its own length.
    const MemberFire hot = steelFire(m.spotT);
    MemberFire f;
    f.strength = std::min(rest.strength, hot.strength);
    f.compression = std::min(rest.compression, hot.compression);
    f.stiffness = 1.0 / ((1.0 - m.spot) / std::max(rest.stiffness, 1e-6) + m.spot / std::max(hot.stiffness, 1e-6));
    f.thermalStrain = (1.0 - m.spot) * rest.thermalStrain + m.spot * hot.thermalStrain;
    return f;
}

void BuildingFire::coolSpot(MemberHeat& m, double dt) {
    if (m.spot <= 0) return;
    m.spotAge += dt;
    // Out of both its ends into the cooler steel beyond, each a long bar whose end is held at the spot's temperature:
    // k dT / sqrt(pi alpha t). What the spot loses the rest takes up.
    const double c = m.spotT - 273.15, k = std::max(54.0 - 0.0333 * c, 27.3), alpha = k / (kSteelDensity * steelSpecificHeat(c));
    const double hot = std::max(m.spot * m.length, 1e-3);
    const double gone = m.spot >= 1.0 ? 0.0 : 1.0 - std::exp(-2.0 / hot * std::sqrt(alpha / (kPi * m.spotAge)) * dt);
    const double dT = (m.spotT - m.T) * gone * (1.0 - m.spot);
    m.spotT -= dT;
    if (m.spot < 1.0) m.T += dT * m.spot / (1.0 - m.spot);
    if (std::abs(m.spotT - m.T) < 5.0) m.T += m.spot * (m.spotT - m.T), m.spot = 0;  // one temperature again
}

bool BuildingFire::breakWindow(int v) {
    if (v < 0 || v >= zones_.ventCount() || zones_.ventOpen(v)) return false;
    zones_.setVentOpen(v, true);
    return true;
}

int BuildingFire::roomNear(std::uint32_t member, const Eigen::Vector3d& p) const {
    if (member >= members_.size()) return -1;
    int best = -1;
    double bestD = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 4; ++k) {
        const int c = members_[member].face[k];
        if (c < 0) continue;
        const CompartmentSpec& s = zones_.spec(c);
        const Eigen::Vector3d q(std::clamp(p.x(), s.x0, s.x1), std::clamp(p.y(), s.y0, s.y1), std::clamp(p.z(), s.z0, s.z1));
        if (const double d = (q - p).norm(); d < bestD) bestD = d, best = c;
    }
    return best;
}

bool BuildingFire::ignite(const Eigen::Vector3d& p, bool throughWindow) {
    const int c = compartmentAt(p);
    if (c < 0) return false;
    if (throughWindow) {
        int best = -1;
        double nearest = std::numeric_limits<double>::infinity();
        for (int v = 0; v < zones_.ventCount(); ++v) {
            const VentSpec& w = zones_.ventSpec(v);
            if (w.kind != VentKind::Window || w.a != c) continue;
            const double d = std::hypot(w.x - p.x(), w.y - p.y());
            if (d < nearest) nearest = d, best = v;
        }
        if (best >= 0) zones_.setVentOpen(best, true);
    }
    zones_.ignite(c, p.x(), p.y());
    return true;
}

void BuildingFire::addExposure(std::uint32_t member, const Exposure& e, double seconds) {
    if (member >= members_.size() || seconds <= 0) return;
    MemberHeat& m = members_[member];
    m.accQ += std::max(0.0, e.qInc - kSigma * std::pow(kAmbient, 4)) * seconds;
    m.accHc += e.hc * seconds;
    m.accGas += e.gasT * e.hc * seconds;
    if (!m.accumulating) accumulating_.push_back(member), m.accumulating = true;
}

void BuildingFire::setProtection(bool on) { protect_ = on; }

int BuildingFire::memberCompartment(std::uint32_t i) const {
    int best = -1;
    double hottest = -1;
    for (int c : members_[i].face)
        if (c >= 0 && zones_.state(c).upperT > hottest) hottest = zones_.state(c).upperT, best = c;
    return best;
}

Exposure BuildingFire::compartmentExposure(const MemberHeat& m, int c) const {
    if (c < 0) return ambientExposure();
    const Exposure layer = m.ceiling ? zones_.ceilingExposure(c) : zones_.heightExposure(c);
    return combine(layer, zones_.localExposure(c, m.centre.x(), m.centre.y(), m.centre.z()));
}

const ThermalProfile* BuildingFire::sharedProfile(const MemberHeat& m, int c) const {
    if (c < 0) return nullptr;
    const Comp& k = comps_[c];
    switch (m.kind) {
        case Heat::Concrete: return m.ceiling ? &k.concreteC : &k.concreteH;
        case Heat::Masonry: return &k.brickH;
        case Heat::Timber: return m.ceiling ? &k.timberC : &k.timberH;
        case Heat::Slab: return &zones_.ceilingProfile(c);
        default: return nullptr;
    }
}

void BuildingFire::heatMember(MemberHeat& m, double dt) {
    const bool live = m.outside || !m.own.empty() || m.T > kAmbient + 1 || m.spot > 0 ||
                      std::any_of(std::begin(m.face), std::end(m.face), [&](int c) { return c >= 0 && comps_[c].heated; });
    if (!live || m.kind == Heat::None) return;
    if (m.kind == Heat::Steel) {
        Exposure e = ambientExposure();
        double best = -1;
        for (int c : m.face) {
            if (c < 0) continue;
            const Exposure ec = compartmentExposure(m, c);
            const double ast = adiabaticSurfaceTemperature(ec, kSteelEmissivity);
            if (ast > best) best = ast, e = ec;
        }
        if (m.outside) e = combine(e, m.outsideMean);
        const SteelHeating& coat = protect_ ? m.coated : m.bare;
        m.T = heatSteel(m.T, coat, e, dt, m.ast);
        if (m.spot > 0) {
            m.spotT = heatSteel(m.spotT, coat, e, dt, m.spotAst);
            coolSpot(m, dt);
        }
        m.fire = steelMemberFire(m);
        return;
    }
    // Concrete, brick and timber: through each exposed face, from the room's shared profile, or its own once
    // heated from outside the compartments.
    SectionFaces faces;
    if (m.outside && m.own.empty()) {
        const SolidSpec spec = m.kind == Heat::Timber    ? solid(SolidKind::Timber, 0.1, 450.0, 0.12, false)
                               : m.kind == Heat::Masonry ? solid(SolidKind::Brick, 0.3, 1900.0, 0.0, false)
                               : m.kind == Heat::Slab    ? solid(SolidKind::Concrete, slabT_, 2300.0, 0.015, true)
                                                         : solid(SolidKind::Concrete, 0.3, 2300.0, 0.015, false);
        m.own.assign(4, ThermalProfile(spec));
        for (int f = 0; f < 4; ++f) {
            const ThermalProfile* shared = sharedProfile(m, m.face[f]);
            if (shared && shared->spec().thickness == spec.thickness) m.own[f] = *shared;
        }
    }
    double hottest = kAmbient;
    for (int f = 0; f < 4; ++f) {
        if (m.covered[f]) continue;
        if (!m.own.empty()) {
            Exposure e = compartmentExposure(m, m.face[f]);
            if (m.outside) e = combine(e, m.outsideMean);
            m.own[f].step(e, dt);
            faces.face[f] = &m.own[f];
        } else {
            faces.face[f] = sharedProfile(m, m.face[f]);
        }
        if (faces.face[f]) hottest = std::max(hottest, faces.face[f]->surface());
    }
    m.T = hottest;
    switch (m.kind) {
        case Heat::Concrete: m.fire = concreteSectionFire(m.depth, m.width, spec_.cover, m.share, faces); break;
        case Heat::Masonry: m.fire = masonrySectionFire(m.depth, m.width, faces); break;
        case Heat::Slab:
            if (faces.face[3]) m.fire = slabFire(slabT_, spec_.slabCover, *faces.face[3]);
            break;
        case Heat::Timber: {
            double chars[4] = {0, 0, 0, 0}, exposed = 0;
            for (int f = 0; f < 4; ++f) {
                if (!faces.face[f]) continue;
                chars[f] = faces.face[f]->depthOf(fromC(kCharTemperature));
                exposed = std::max(exposed, faces.face[f]->time());
            }
            m.fire = timberSectionFire(m.depth, m.width, chars, exposed);
            break;
        }
        default: break;
    }
}

void BuildingFire::step(double dt) {
    zones_.step(dt);
    clock_ += dt;
    if (clock_ < kMemberStep) return;
    const double h = clock_;
    clock_ = 0;
    for (std::uint32_t i : accumulating_) {
        MemberHeat& m = members_[i];
        m.outsideMean = {m.accHc > 0 ? m.accGas / m.accHc : kAmbient, m.accHc / h,
                         kSigma * std::pow(kAmbient, 4) + m.accQ / h};
        m.outside = true;
        m.accQ = m.accHc = m.accGas = 0;
        m.accumulating = false;
    }
    accumulating_.clear();
    for (std::size_t c = 0; c < comps_.size(); ++c) {
        Comp& k = comps_[c];
        const CompartmentState& s = zones_.state(static_cast<int>(c));
        k.heated |= s.phase != FirePhase::None || s.upperT > kAmbient + 1 || s.lowerT > kAmbient + 1;
        if (!k.heated) continue;
        const Exposure eh = zones_.heightExposure(static_cast<int>(c)), ec = zones_.ceilingExposure(static_cast<int>(c));
        k.concreteH.step(eh, h);
        k.concreteC.step(ec, h);
        k.brickH.step(eh, h);
        k.timberH.step(eh, h);
        k.timberC.step(ec, h);
    }
    for (MemberHeat& m : members_) {
        heatMember(m, h);
        m.outside = false;
    }
    for (PanelInfo& p : panels_)
        if (p.timber && !p.burnt && p.below >= 0 && zones_.ceilingProfile(p.below).back() >= fromC(kCharTemperature))
            p.burnt = true;
}

void BuildingFire::apply(structure::DynamicFrame& frame) {
    for (std::uint32_t i = 0; i < members_.size(); ++i) {
        MemberHeat& m = members_[i];
        if (m.kind == Heat::None || m.broken || frame.member(i).failed) continue;
        const MemberFire &f = m.fire, &a = m.applied;
        if (std::abs(f.strength - a.strength) > 1e-3 || std::abs(f.compression - a.compression) > 1e-3 ||
            std::abs(f.stiffness - a.stiffness) > 1e-3 || std::abs(f.thermalStrain - a.thermalStrain) > 1e-6) {
            frame.setMemberFire(i, f.strength, f.compression, f.stiffness, f.thermalStrain);
            m.applied = f;
        }
        if (m.kind == Heat::Timber && f.strength <= 1e-3 && f.compression <= 1e-3) {
            frame.breakMember(i);  // charred through
            m.broken = true;
        }
    }
    for (std::size_t p = 0; p < panels_.size(); ++p) {
        PanelInfo& pi = panels_[p];
        if (pi.burnt && frame.panelActive(p)) frame.breakPanel(p);
        if (!pi.hole && !frame.panelActive(p) && pi.below >= 0 && pi.above >= 0) {
            zones_.addHole(pi.below, pi.above, pi.area, pi.x, pi.y);
            pi.hole = true;
        }
    }
}

}  // namespace dc::fire

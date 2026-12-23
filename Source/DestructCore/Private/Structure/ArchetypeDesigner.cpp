// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/ArchetypeDesigner.h"

#include "Structure/FrameSolver.h"
#include "Structure/MemberSizing.h"
#include "Structure/WalkupDesigner.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <set>

namespace dc::structure {

const char* toString(Archetype a) {
    switch (a) {
        case Archetype::BrickJoist: return "brick walls, timber joists";
        case Archetype::RivetedSteel: return "riveted steel frame";
        case Archetype::SteelCoreOffice: return "steel frame, concrete core";
        case Archetype::Supertall: return "supertall: core, mega-columns, outriggers";
        case Archetype::FlatSlab: return "concrete flat slab";
        case Archetype::SteelPortal: return "steel portal frames";
    }
    return "?";
}

namespace {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Part = ArchetypeBuilding::Part;
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;
constexpr double kInch = 0.0254;
constexpr double kFoot = 0.3048;

// ---------------------------------------------------------------------------------------------------------------
// Footprint geometry

double signedArea(const std::vector<Vec2>& p) {
    double a = 0;
    for (std::size_t i = 0, n = p.size(); i < n; ++i) {
        const Vec2 &u = p[i], &v = p[(i + 1) % n];
        a += u.x() * v.y() - v.x() * u.y();
    }
    return 0.5 * a;
}

std::vector<Vec2> convexHull(std::vector<Vec2> p) {  // Andrew's monotone chain, counter-clockwise
    std::sort(p.begin(), p.end(), [](const Vec2& a, const Vec2& b) { return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
    if (p.size() < 3) return p;
    auto cross = [](const Vec2& o, const Vec2& a, const Vec2& b) { return (a - o).x() * (b - o).y() - (a - o).y() * (b - o).x(); };
    std::vector<Vec2> h(2 * p.size());
    std::size_t k = 0;
    for (std::size_t i = 0; i < p.size(); ++i) {
        while (k >= 2 && cross(h[k - 2], h[k - 1], p[i]) <= 0) --k;
        h[k++] = p[i];
    }
    for (std::size_t i = p.size() - 1, t = k + 1; i > 0; --i) {
        while (k >= t && cross(h[k - 2], h[k - 1], p[i - 1]) <= 0) --k;
        h[k++] = p[i - 1];
    }
    h.resize(k - 1);
    return h;
}

// Area of a polygon (either orientation, convex or not) inside an axis-aligned rectangle: Sutherland-Hodgman clipping
// against the rectangle's sides, then the shoelace formula (the bridges clipping leaves along the sides cancel out).
double clipArea(const std::vector<Vec2>& poly, double x0, double y0, double x1, double y1) {
    std::vector<Vec2> a = poly, b;
    auto clip = [&](int axis, double v, bool keepAbove) {
        b.clear();
        for (std::size_t i = 0, n = a.size(); i < n; ++i) {
            const Vec2 &p = a[i], &q = a[(i + 1) % n];
            const bool ip = keepAbove ? p[axis] >= v : p[axis] <= v, iq = keepAbove ? q[axis] >= v : q[axis] <= v;
            if (ip) b.push_back(p);
            if (ip != iq) b.push_back(p + (v - p[axis]) / (q[axis] - p[axis]) * (q - p));
        }
        a.swap(b);
    };
    clip(0, x0, true);
    clip(0, x1, false);
    clip(1, y0, true);
    clip(1, y1, false);
    return a.size() < 3 ? 0.0 : std::abs(signedArea(a));
}

double distanceToSegment(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 d = b - a;
    const double t = d.squaredNorm() > 0 ? std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0) : 0.0;
    return (a + t * d - p).norm();
}

// ---------------------------------------------------------------------------------------------------------------
// Use

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

BuildingUse useOf(const map::BuildingRecord& r) {
    // MapPLUTO building classes (NYC Department of City Planning): A-D one- and two-family houses, walk-up and elevator
    // apartments; R condominiums; S mixed residence; H hotels; O offices; K stores; E warehouses; F factories.
    if (!r.bldgClass.empty()) {
        switch (std::toupper(static_cast<unsigned char>(r.bldgClass[0]))) {
            case 'A': case 'B': case 'C': case 'D': case 'R': case 'S': case 'H': return BuildingUse::Residential;
            case 'O': case 'K': return BuildingUse::Office;
            case 'E': case 'F': return BuildingUse::Industrial;
            default: break;
        }
    }
    const std::string b = lower(r.osmBuilding);
    for (const char* k : {"apartments", "residential", "house", "terrace", "dormitory", "hotel", "detached"})
        if (b == k) return BuildingUse::Residential;
    for (const char* k : {"office", "commercial", "retail"})
        if (b == k) return BuildingUse::Office;
    for (const char* k : {"industrial", "warehouse", "factory", "manufacture", "hangar", "shed", "storage"})
        if (b == k) return BuildingUse::Industrial;
    return BuildingUse::Other;
}

}  // namespace

ArchetypeChoice classifyBuilding(const map::BuildingRecord& r) {
    ArchetypeChoice c;
    c.use = useOf(r);
    c.year = r.yearBuilt;
    c.floors = r.floors;
    c.height = r.height;
    // A storey of the building's kind, to fill gaps: offices 3.8 m, homes 3.0 m (3.2 m before the war), sheds 5 m.
    const bool prewar = c.year > 0 && c.year < 1946;
    const double storey = c.use == BuildingUse::Office ? 3.8 : c.use == BuildingUse::Industrial ? 5.0 : prewar ? 3.2 : 3.0;
    if (c.floors <= 0 && c.height > 0) c.floors = std::max(1, static_cast<int>(std::lround(c.height / storey))), c.guessedFloors = true;
    if (c.floors <= 0) c.floors = c.use == BuildingUse::Industrial ? 1 : 3, c.guessedFloors = true;
    if (c.height <= 0) c.height = c.floors * storey, c.guessedHeight = true;
    // A roof far above its storeys (a church's nave, a theatre) is read as storeys of 6 m at most; one lower than its
    // storeys could be is a bad height, and the storeys win.
    if (c.use != BuildingUse::Industrial && c.height / c.floors > 6.0)
        c.floors = static_cast<int>(std::lround(c.height / 6.0)), c.guessedFloors = true;
    if (c.height / c.floors < 2.6) c.height = c.floors * storey, c.guessedHeight = true;
    if (c.year <= 0) c.year = c.floors <= 6 ? 1910 : 1965, c.guessedYear = true;

    if (c.use == BuildingUse::Industrial && c.floors <= 2)
        c.archetype = Archetype::SteelPortal;
    else if ((c.year < 1900 && c.floors <= 7) || (c.use == BuildingUse::Residential && c.year < 1930 && c.floors <= 6))
        // Walk-ups and row houses: New York's Tenement House Act of 1901 asked for fireproof construction above six
        // storeys, and walk-ups of brick walls and wood joists went on being built into the 1920s.
        c.archetype = Archetype::BrickJoist;
    else if (c.year < 1946)
        c.archetype = Archetype::RivetedSteel;
    else if (c.year >= 1990 && (c.height >= 200.0 || c.floors >= 55))
        c.archetype = Archetype::Supertall;
    else if (c.use == BuildingUse::Office || (c.use == BuildingUse::Other && c.floors > 12))
        c.archetype = Archetype::SteelCoreOffice;
    else
        c.archetype = Archetype::FlatSlab;
    return c;
}

Eigen::Vector3d ArchetypeBuilding::toMap(const Eigen::Vector3d& p) const {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {origin.x() + c * p.x() - s * p.y(), origin.y() + s * p.x() + c * p.y(), origin.z() + p.z()};
}

Eigen::Vector3d ArchetypeBuilding::toLocal(const Eigen::Vector3d& p) const {
    const double c = std::cos(yaw), s = std::sin(yaw), dx = p.x() - origin.x(), dy = p.y() - origin.y();
    return {c * dx + s * dy, -s * dx + c * dy, p.z() - origin.z()};
}

bool ArchetypeBuilding::bay(int i, int j) const {
    const int nx = static_cast<int>(gridX.size()) - 1, ny = static_cast<int>(gridY.size()) - 1;
    return i >= 0 && j >= 0 && i < nx && j < ny && bays[j * nx + i] != 0;
}

namespace {

// ---------------------------------------------------------------------------------------------------------------
// Design codes: the load combinations and resistance factors of the building's era. Capacities in the model are
// nominal, so a member passes when its utilisation under a factored combination is at most phi. An allowable-stress
// code is combinations at factor 1 and phi = 1 / its safety factor.

struct Code {
    std::string name;
    double gD = 1, gL = 1;               // gravity
    double wD = 1, wL = 0.75, wW = 0.45;  // gravity with wind
    double uD = 0.6, uW = 0.6;            // wind against the dead load (uplift, overturning)
    double steel = 0.6, steelShear = 0.67;
    // Concrete: axial (with ACI's 0.8 cap on tied columns), bending of columns and walls, of beams and slabs, shear.
    double concAxial = 0.36, concBend = 0.45, concFlex = 0.58, concShear = 0.55;
};

// The wind here is ASCE 7-22's strength level (a 700-year gust); codes before it factored a 50-year wind, about
// 0.6 of it, and ASD combinations still take 0.6 W.
constexpr double kServiceWind = 0.6;

Code steelCode(int year) {
    Code c;
    if (year < 1986) {
        // AISC allowable stress design: safety factor 1.67 (1.5 in shear); ASCE 7's ASD combinations D + L,
        // D + 0.75 L + 0.75 (0.6 W) and 0.6 D + 0.6 W. Concrete in such a building at the strength-design factors of
        // its day, over an average load factor of 1.55.
        c.name = "AISC allowable stress design";
        c.concAxial = 0.7 * 0.8 / 1.55, c.concBend = 0.7 / 1.55, c.concFlex = 0.9 / 1.55, c.concShear = 0.85 / 1.55;
        return c;
    }
    c.name = "AISC 360 LRFD, ASCE 7 strength combinations";
    c.gD = 1.2, c.gL = 1.6, c.wD = 1.2, c.wL = 0.5, c.wW = 1.0, c.uD = 0.9, c.uW = 1.0;
    c.steel = c.steelShear = 0.9;
    c.concAxial = 0.65 * 0.8, c.concBend = 0.65, c.concFlex = 0.9, c.concShear = 0.75;
    return c;
}

Code concreteCode(int year) {
    Code c = steelCode(2000);
    if (year >= 2002) {
        c.name = "ACI 318 strength design, ASCE 7 combinations";
        return c;
    }
    // ACI 318-63 ultimate strength: U = 1.5 D + 1.8 L, with wind 0.75 (1.5 D + 1.8 L + 1.8 W); ACI 318-71 to -99:
    // 1.4 D + 1.7 L, 0.75 (1.4 D + 1.7 L + 1.7 W), and 0.9 D + 1.3 W against overturning. Phi: tied columns 0.7,
    // flexure 0.9, shear 0.85.
    const bool aci63 = year < 1971;
    const double d = aci63 ? 1.5 : 1.4, l = aci63 ? 1.8 : 1.7;
    c.name = aci63 ? "ACI 318-63 ultimate strength" : "ACI 318-71 strength design";
    c.gD = d, c.gL = l, c.wD = 0.75 * d, c.wL = 0.75 * l, c.wW = 0.75 * l * kServiceWind, c.uD = 0.9, c.uW = 1.3 * kServiceWind;
    c.concAxial = 0.7 * 0.8, c.concBend = 0.7, c.concFlex = 0.9, c.concShear = 0.85;
    return c;
}

// ASCE 7-22 velocity pressure, Pa: 0.613 Kz Kzt Kd Ke V^2 for exposure B (a city: alpha 7, zg 365.76 m, Kz no less than
// at 9.1 m), Kd 0.85 for buildings, Kzt = Ke = 1.
double velocityPressure(double V, double z) {
    const double kz = 2.01 * std::pow(std::max(z, 9.144) / 365.76, 2.0 / 7.0);
    return 0.613 * kz * 0.85 * V * V;
}

// ---------------------------------------------------------------------------------------------------------------
// Section ladders: the members a design chooses from, weakest first, each lighter than every stronger one.

constexpr std::uint32_t kNoId = 0xFFFFFFFFu;

struct Ladder {
    std::vector<Section> sections;
    std::vector<double> metric;      // strength measure, increasing
    std::vector<std::uint32_t> ids;  // the model's section index once used
};

Ladder frontier(std::vector<std::pair<Section, double>> all) {
    std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first.A < b.first.A; });
    Ladder L;
    double best = -1;
    for (auto& [s, m] : all)
        if (m > best * 1.01) {
            best = m;
            L.sections.push_back(s);
            L.metric.push_back(m);
        }
    L.ids.assign(L.sections.size(), kNoId);
    return L;
}

double rankine(const Section& s, const Material& mat, double length) {
    const double Ncr = kPi * kPi * mat.E * std::min(s.Iy, s.Iz) / (length * length);
    return 1.0 / (1.0 / s.Nc + 1.0 / Ncr);
}

// Square hollow sections and built-up boxes, by their buckling load over `length`.
Ladder steelBoxLadder(const Material& steel, double length, double maxWidth) {
    std::vector<std::pair<Section, double>> all;
    for (double b = 0.15; b <= maxWidth + 1e-9; b += 0.05)
        for (const double r : {40.0, 32.0, 25.0, 20.0, 16.0, 12.0, 9.0}) {
            const Section s = makeSteelBox(steel, b, std::max(0.006, b / r));
            all.emplace_back(s, rankine(s, steel, length));
        }
    return frontier(std::move(all));
}

// Rolled and built-up I sections by plastic moment, from span / 30 to span / 7 deep.
Ladder steelBeamLadder(const Material& steel, double span) {
    std::vector<std::pair<Section, double>> all;
    const double h0 = std::max(0.20, std::floor(span / 30.0 / 0.05) * 0.05), h1 = std::max(0.45, span / 7.0);
    for (double h = h0; h <= h1 + 1e-9; h += 0.05)
        for (const double k : {0.35, 0.45, 0.55, 0.7, 0.85, 1.0, 1.2, 1.45, 1.75, 2.1, 2.5, 3.0}) {
            const Section s = makeSteelI(steel, h, std::max(0.12, 0.45 * h), std::max(0.006, k * h / 40.0), std::max(0.008, k * h / 25.0));
            all.emplace_back(s, s.Mz);
        }
    return frontier(std::move(all));
}

// Heavy wide-flange (jumbo H) sections for an outrigger's chords, by their buckling load over `span`: the chords
// carry the trusses' thrust as well as their floor.
Ladder steelChordLadder(const Material& steel, double span) {
    std::vector<std::pair<Section, double>> all;
    for (double h = 0.30; h <= 1.0 + 1e-9; h += 0.05)
        for (const double k : {0.7, 1.0, 1.4, 2.0, 2.8}) {
            const Section s = makeSteelI(steel, h, 0.9 * h, std::max(0.008, k * h / 30.0), std::max(0.012, k * h / 18.0));
            all.emplace_back(s, rankine(s, steel, span));
        }
    return frontier(std::move(all));
}

// Concrete columns' bars, a share of the section: ACI 318-19 10.6.1.1 allows 1-8 %; 4 % is about the most that is
// placed in an ordinary column, 6 % in the mega-columns of a supertall.
constexpr double kColumnRho[] = {0.01, 0.015, 0.02, 0.025, 0.03, 0.035, 0.04, 0.05, 0.06};
constexpr int kColumnRhoSteps = static_cast<int>(sizeof kColumnRho / sizeof kColumnRho[0]);

// ---------------------------------------------------------------------------------------------------------------
// The design in progress

// Members sized together: a ladder step each design pass can raise.
struct Group {
    std::vector<std::uint32_t> members;
    int step = 0, steps = 1;
    std::function<double(int)> metric;
    std::function<void(int)> apply;
    int bumps = 0;
    double lastWorst = 0;
    int kind = 0;  // which members' ratios raise it: 0 all, 1 those failing in tension or bending (bars), 2 the others
    int partner = -1;  // the group sized with it the other way; once that one is at its top, this takes its members too
};

struct Ctx {
    Ctx(const map::BuildingRecord& r, const ArchetypeOptions& o, ArchetypeBuilding& b) : rec(r), opt(o), out(b), m(b.model) {}
    const map::BuildingRecord& rec;
    const ArchetypeOptions& opt;
    ArchetypeBuilding& out;
    Model& m;
    Code code;
    std::string error;
    std::map<std::array<long long, 3>, std::uint32_t> ids;
    std::vector<double> dead, live;  // per member: downward line loads besides its own weight, N/m
    std::vector<Group> groups;
    std::vector<std::vector<NodalLoad>> wind;  // per direction, at factor 1
    std::map<std::pair<int, long>, Ladder> ladders;

    std::uint32_t node(double x, double y, double z) {
        const std::array<long long, 3> k{std::llround(x * 1000), std::llround(y * 1000), std::llround(z * 1000)};
        if (auto it = ids.find(k); it != ids.end()) return it->second;
        const std::uint32_t id = m.addNode({x, y, z}, std::abs(z) < 1e-9 ? kFixAll : 0);
        ids.emplace(k, id);
        return id;
    }
    bool hasNode(double x, double y, double z) const {
        return ids.count({std::llround(x * 1000), std::llround(y * 1000), std::llround(z * 1000)}) != 0;
    }
    std::uint32_t member(std::uint32_t a, std::uint32_t b, std::uint32_t sec, std::uint32_t mat, MemberRole role, const Vec3& up,
                         Part part, double deadLine = 0, double liveLine = 0) {
        const std::uint32_t id = m.addMember(a, b, sec, mat, role, up);
        out.parts.push_back(part);
        dead.push_back(deadLine);
        live.push_back(liveLine);
        return id;
    }
    std::uint32_t sectionOf(Ladder& L, int k) {
        if (L.ids[k] == kNoId) L.ids[k] = m.addSection(L.sections[k]);
        return L.ids[k];
    }
    // A member of its own group on a ladder, from the first section whose metric reaches `need`.
    std::uint32_t laddered(Ladder& L, double need, std::uint32_t a, std::uint32_t b, std::uint32_t mat, MemberRole role,
                           const Vec3& up, Part part, double deadLine = 0, double liveLine = 0) {
        int k = 0;
        while (k + 1 < static_cast<int>(L.metric.size()) && L.metric[k] < need) ++k;
        const std::uint32_t id = member(a, b, sectionOf(L, k), mat, role, up, part, deadLine, liveLine);
        Group g;
        g.members = {id};
        g.step = k;
        g.steps = static_cast<int>(L.metric.size());
        Ladder* lp = &L;
        g.metric = [lp](int s) { return lp->metric[s]; };
        g.apply = [this, lp, id](int s) { m.members[id].section = sectionOf(*lp, s); };
        groups.push_back(std::move(g));
        return id;
    }
    Ladder& ladder(int kind, double key, const std::function<Ladder()>& make) {
        auto [it, fresh] = ladders.try_emplace({kind, std::lround(key * 100)});
        if (fresh) it->second = make();
        return it->second;
    }
};

// Sets the loads of one combination: dead at gD (members' own weight through gravity), live at gL, wind from
// direction `dir` (-1: none) at gW.
void setLoads(Ctx& c, double gD, double gL, int dir, double gW) {
    c.m.gravity = Vec3(0, 0, -kG * gD);
    for (std::size_t i = 0; i < c.m.members.size(); ++i) c.m.members[i].lineLoad = Vec3(0, 0, -(gD * c.dead[i] + gL * c.live[i]));
    c.m.loads.clear();
    if (dir >= 0 && gW != 0)
        for (NodalLoad l : c.wind[dir]) {
            l.force *= gW;
            c.m.loads.push_back(l);
        }
}

double phiOf(const Ctx& c, std::size_t i, const MemberResult& mr) {
    const FailureMode mode = mr.governing;
    const Member& mem = c.m.members[i];
    switch (c.m.materials[mem.material].kind) {
        case MaterialKind::Steel: return mode == FailureMode::Shear ? c.code.steelShear : c.code.steel;
        case MaterialKind::ReinforcedConcrete:
            if (mode == FailureMode::Compression || mode == FailureMode::Buckling) return c.code.concAxial;
            if (mode == FailureMode::Shear) return c.code.concShear;
            if (mem.role != MemberRole::Column && mem.role != MemberRole::Wall) return c.code.concFlex;
            {
                // A column or wall bent under little thrust is tension-controlled: phi rises from the compression value
                // to the flexural one as the load falls from 0.1 f'c Ag to none (ACI 318-95 9.3.2.2; 318-19 Table
                // 21.2.2 does the same by the bars' strain).
                const double P = mr.maxTension > 0 ? 0.0 : mr.maxCompression;
                const double P0 = 0.1 * c.m.materials[mem.material].fc * c.m.sections[mem.section].A;
                return c.code.concFlex - (c.code.concFlex - c.code.concBend) * std::clamp(P / P0, 0.0, 1.0);
            }
        default: return 1.0;  // masonry and timber: their code's own rules hold the margin
    }
}

const char* partName(Part p) {
    static const char* const names[] = {"column", "beam", "slab", "core wall", "wall", "front", "joist", "brace", "rafter", "purlin"};
    return names[static_cast<int>(p)];
}

// Records the member with the highest design ratio: its part, storey and failure mode.
void describeWorst(Ctx& c, const std::vector<double>& ratio, const std::vector<FailureMode>& mode) {
    std::size_t w = 0;
    for (std::size_t i = 1; i < ratio.size(); ++i)
        if (ratio[i] > ratio[w]) w = i;
    c.out.designUtilisation = ratio.empty() ? 0.0 : ratio[w];
    if (ratio.empty()) return;
    const double z = std::min(c.m.nodes[c.m.members[w].n0].pos.z(), c.m.nodes[c.m.members[w].n1].pos.z());
    const auto& L = c.out.levels;
    const int storey = static_cast<int>(std::upper_bound(L.begin(), L.end(), z + 1e-6) - L.begin()) - 1;
    char buf[160];
    std::snprintf(buf, sizeof buf, "%s, storey %d, %s", partName(c.out.parts[w]), storey + 1, toString(mode[w]));
    c.out.governing = buf;
}

// With DC_ARCHETYPE_DEBUG set, the eight members nearest failing, to stderr (for tuning the archetypes).
void dumpWorst(const Ctx& c, const std::vector<double>& ratio, const std::vector<FailureMode>& mode) {
    {
        std::vector<std::size_t> order(ratio.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::partial_sort(order.begin(), order.begin() + std::min<std::size_t>(8, order.size()), order.end(),
                          [&](std::size_t a, std::size_t b) { return ratio[a] > ratio[b]; });
        for (std::size_t k = 0; k < std::min<std::size_t>(8, order.size()); ++k) {
            const std::size_t i = order[k];
            const Member& mem = c.m.members[i];
            const Section& s = c.m.sections[mem.section];
            const Vec3 a = c.m.nodes[mem.n0].pos, b = c.m.nodes[mem.n1].pos;
            std::fprintf(stderr, "      %.2f %s %s (%.1f %.1f %.1f)-(%.1f %.1f %.1f) %.2fx%.2f pinned %d\n", ratio[i], partName(c.out.parts[i]),
                         toString(mode[i]), a.x(), a.y(), a.z(), b.x(), b.y(), b.z(), s.depth, s.width, mem.pinned);
        }
    }
}

// Analyses every combination and raises every group whose worst member is over its phi, until none is or the passes run
// out; a last analysis reports where it ended. False if the frame is a mechanism.
bool design(Ctx& c) {
    struct Combo { double D, L; int dir; double W; };
    std::vector<Combo> combos{{c.code.gD, c.code.gL, -1, 0.0}};
    if (c.opt.wind)
        for (int d = 0; d < static_cast<int>(c.wind.size()); ++d) {
            combos.push_back({c.code.wD, c.code.wL, d, c.code.wW});
            combos.push_back({c.code.uD, 0.0, d, c.code.uW});  // overturning, uplift
        }
    std::vector<double> ratio;
    std::vector<FailureMode> mode;
    for (int pass = 1;; ++pass) {
        ratio.assign(c.m.members.size(), 0.0);
        mode.assign(c.m.members.size(), FailureMode::None);
        for (const Combo& k : combos) {
            setLoads(c, k.D, k.L, k.dir, k.W);
            const SolveResult r = solveStatic(c.m);
            if (!r.ok) {
                c.error = r.error;
                return false;
            }
            for (std::size_t i = 0; i < r.members.size(); ++i) {
                const MemberResult& mr = r.members[i];
                const double x = mr.active ? mr.utilisation / phiOf(c, i, mr) : 0.0;
                if (x <= ratio[i]) continue;
                ratio[i] = x, mode[i] = mr.governing;
            }
        }
        c.out.passes = pass;
        describeWorst(c, ratio, mode);
        if (pass > c.opt.designPasses) break;
        if (std::getenv("DC_ARCHETYPE_DEBUG")) std::fprintf(stderr, "    pass %d: %.2f %s\n", pass, c.out.designUtilisation, c.out.governing.c_str());
        if (std::getenv("DC_ARCHETYPE_DEBUG2") && pass == std::atoi(std::getenv("DC_ARCHETYPE_DEBUG2"))) {
            // Which case: re-run them to find the one that gives the worst member its ratio, and print its forces.
            std::size_t w = 0;
            for (std::size_t i = 1; i < ratio.size(); ++i)
                if (ratio[i] > ratio[w]) w = i;
            for (const Combo& k : combos) {
                setLoads(c, k.D, k.L, k.dir, k.W);
                const SolveResult r = solveStatic(c.m);
                const MemberResult& mr = r.members[w];
                const Section& sec = c.m.sections[c.m.members[w].section];
                std::fprintf(stderr, "      case D%.2f L%.2f W%.2f dir %d: util %.2f %s N+ %.2f N- %.2f MN, My %.2f Mz %.2f MNm, V %.2f %.2f MN; "
                             "Nc %.1f Nt %.1f My %.2f Mz %.2f Mby %.2f Mbz %.2f Nby %.1f Nbz %.1f depth %.2f width %.2f\n",
                             k.D, k.L, k.W, k.dir, mr.utilisation, toString(mr.governing), mr.maxTension / 1e6, mr.maxCompression / 1e6,
                             mr.maxMy / 1e6, mr.maxMz / 1e6, mr.maxVy / 1e6, mr.maxVz / 1e6, sec.Nc / 1e6, sec.Nt / 1e6, sec.My / 1e6,
                             sec.Mz / 1e6, sec.Mby / 1e6, sec.Mbz / 1e6, sec.Nby / 1e6, sec.Nbz / 1e6, sec.depth, sec.width);
            }
            const Member& mem = c.m.members[w];
            std::fprintf(stderr, "      member %zu (%.1f %.1f %.1f)-(%.1f %.1f %.1f) up (%.0f %.0f %.0f)\n", w, c.m.nodes[mem.n0].pos.x(),
                         c.m.nodes[mem.n0].pos.y(), c.m.nodes[mem.n0].pos.z(), c.m.nodes[mem.n1].pos.x(), c.m.nodes[mem.n1].pos.y(),
                         c.m.nodes[mem.n1].pos.z(), mem.upHint.x(), mem.upHint.y(), mem.upHint.z());
        }
        bool changed = false;
        for (Group& g : c.groups) {
            const bool spent = g.partner >= 0 && c.groups[g.partner].step + 1 >= c.groups[g.partner].steps;
            double worst = 0;
            for (const std::uint32_t i : g.members)
                if (g.kind == 0 || spent || (g.kind == 1) == (mode[i] == FailureMode::Tension || mode[i] == FailureMode::Bending))
                    worst = std::max(worst, ratio[i]);
            if (worst <= 1.0 || g.step + 1 >= g.steps) continue;
            // A member whose demand grows with its size is forced (by its neighbours' shortening), not loaded: more
            // of it doesn't help. (Within 3 % it still gets the next step: a member only partly forced, as an outrigger's
            // chord is, closes the gap that way.)
            if (g.bumps >= 3 && worst > 0.97 * g.lastWorst && worst > 1.03) continue;
            // As if strength went with the metric, at most half as much again in one pass: a member near its tension
            // strength shows a ratio far beyond what it needs.
            const double target = g.metric(g.step) * std::min(worst, 1.5) * 1.04;
            int k = g.step + 1;
            while (k + 1 < g.steps && g.metric(k) < target) ++k;
            g.step = k;
            g.apply(k);
            ++g.bumps;
            g.lastWorst = worst;
            changed = true;
        }
        if (!changed) break;
    }
    if (std::getenv("DC_ARCHETYPE_DEBUG")) {
        dumpWorst(c, ratio, mode);
        std::size_t w = 0;
        for (std::size_t i = 1; i < ratio.size(); ++i)
            if (ratio[i] > ratio[w]) w = i;
        for (const Group& g : c.groups)
            if (std::find(g.members.begin(), g.members.end(), static_cast<std::uint32_t>(w)) != g.members.end())
                std::fprintf(stderr, "      group kind %d step %d/%d bumps %d lastWorst %.3f metric %.4g\n", g.kind, g.step, g.steps, g.bumps,
                             g.lastWorst, g.metric(g.step));
    }
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Grid fitting

struct Fit {
    std::vector<Vec2> outer;  // the local frame
    std::vector<std::vector<Vec2>> holes;
    std::vector<std::uint8_t> party;
    double Lx = 0, Ly = 0;
};

// Turns the footprint into the frame of its smallest enclosing rectangle (rotating calipers over the hull's edges),
// x along the longer side, origin at its corner, and records the transform.
Fit fitFrame(const map::BuildingRecord& r, ArchetypeBuilding& out) {
    Fit f;
    std::vector<Vec2> outer = r.outer;
    std::vector<std::uint8_t> party = r.partyWall;
    party.resize(outer.size(), 0);
    if (signedArea(outer) < 0) {  // clockwise after all: turn it round, and its edges' flags with it
        std::reverse(outer.begin(), outer.end());
        std::vector<std::uint8_t> p(party.size());
        for (std::size_t i = 0, n = p.size(); i < n; ++i) p[i] = party[(2 * n - i - 2) % n];
        party.swap(p);
    }
    const std::vector<Vec2> hull = convexHull(outer);
    double best = 1e300, yaw = 0;
    for (std::size_t i = 0; i < hull.size(); ++i) {
        const Vec2 e = hull[(i + 1) % hull.size()] - hull[i];
        if (e.squaredNorm() < 1e-12) continue;
        const double th = std::atan2(e.y(), e.x()), c = std::cos(th), s = std::sin(th);
        double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
        for (const Vec2& p : hull) {
            const double u = c * p.x() + s * p.y(), v = -s * p.x() + c * p.y();
            x0 = std::min(x0, u), x1 = std::max(x1, u), y0 = std::min(y0, v), y1 = std::max(y1, v);
        }
        const double area = (x1 - x0) * (y1 - y0);
        if (area < best * (1 - 1e-9)) best = area, yaw = (y1 - y0) > (x1 - x0) ? th + 0.5 * kPi : th;
    }
    const double c = std::cos(yaw), s = std::sin(yaw);
    auto rot = [&](const Vec2& p) { return Vec2(c * p.x() + s * p.y(), -s * p.x() + c * p.y()); };
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (const Vec2& p : outer) {
        const Vec2 q = rot(p);
        x0 = std::min(x0, q.x()), y0 = std::min(y0, q.y()), x1 = std::max(x1, q.x()), y1 = std::max(y1, q.y());
    }
    out.yaw = yaw;
    out.origin = Vec3(c * x0 - s * y0, s * x0 + c * y0, r.groundZ);
    for (const Vec2& p : outer) f.outer.push_back(rot(p) - Vec2(x0, y0));
    for (const auto& h : r.holes) {
        std::vector<Vec2> q;
        for (const Vec2& p : h) q.push_back(rot(p) - Vec2(x0, y0));
        f.holes.push_back(std::move(q));
    }
    f.party = party;
    f.Lx = x1 - x0;
    f.Ly = y1 - y0;
    out.outer = f.outer;
    out.holes = f.holes;
    out.footprintArea = std::abs(signedArea(f.outer));
    for (const auto& h : f.holes) out.footprintArea -= std::abs(signedArea(h));
    return f;
}

double insideShare(const Fit& f, double x0, double y0, double x1, double y1) {
    double a = clipArea(f.outer, x0, y0, x1, y1);
    for (const auto& h : f.holes) a -= clipArea(h, x0, y0, x1, y1);
    return a / std::max(1e-12, (x1 - x0) * (y1 - y0));
}

// Grid lines dividing [0, L] into equal parts, as many as L / target rounds to (at least `atLeast`).
std::vector<double> gridLines(double L, double target, int atLeast = 1) {
    const int n = std::max(atLeast, static_cast<int>(std::lround(L / target)));
    std::vector<double> v(n + 1);
    for (int i = 0; i <= n; ++i) v[i] = L * i / n;
    return v;
}

// Marks the bays at least half inside the footprint (with none, the one most inside).
void markBays(const Fit& f, ArchetypeBuilding& out) {
    const int nx = static_cast<int>(out.gridX.size()) - 1, ny = static_cast<int>(out.gridY.size()) - 1;
    out.bays.assign(nx * ny, 0);
    double best = -1;
    int bestBay = 0;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            const double s = insideShare(f, out.gridX[i], out.gridY[j], out.gridX[i + 1], out.gridY[j + 1]);
            out.bays[j * nx + i] = s >= 0.5;
            if (s > best) best = s, bestBay = j * nx + i;
        }
    if (std::find(out.bays.begin(), out.bays.end(), 1) == out.bays.end()) out.bays[bestBay] = 1;
    out.floorArea = 0;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            if (out.bay(i, j)) out.floorArea += (out.gridX[i + 1] - out.gridX[i]) * (out.gridY[j + 1] - out.gridY[j]);
}

// Whether the outside face nearest a point of the local frame is a party wall (another building against it).
bool partyAt(const Fit& f, const Vec2& p) {
    double best = 1e300;
    std::size_t edge = 0;
    for (std::size_t i = 0, n = f.outer.size(); i < n; ++i) {
        const double d = distanceToSegment(p, f.outer[i], f.outer[(i + 1) % n]);
        if (d < best) best = d, edge = i;
    }
    return best < 2.0 && edge < f.party.size() && f.party[edge] != 0;
}

// Floor levels: a ground storey `groundFactor` storeys tall (a lobby, shops), the rest equal, up to the roof height.
void setLevels(ArchetypeBuilding& out, int floors, double height, double groundFactor, double lo, double hi) {
    const double h = std::clamp(height / (floors - 1 + groundFactor), lo, hi);
    out.levels.assign(floors + 1, 0.0);
    for (int l = 1; l <= floors; ++l) out.levels[l] = (groundFactor + (l - 1)) * h;
}

// ---------------------------------------------------------------------------------------------------------------
// Framed buildings: columns on the grid; floor beams, or a flat slab's strips, along every bay edge; slabs as
// diaphragms; a concrete core on the grid and outrigger trusses where the archetype has them.

struct FrameSpec {
    bool concreteFloors = false;  // a flat slab: slab strips instead of steel beams, and concrete columns
    double deadFloor = 4e3, liveFloor = 2.4e3, deadRoof = 3e3, liveRoof = 0.96e3;  // Pa; dead besides the members' own weight
    double facade = 0.6e3;        // Pa of wall hung on the edge beams
    double slab = 0.15;           // m: a steel building's slab (diaphragm, drawing); a flat slab's is designed
    double slabMesh = 0.001;      // bars across a slab's cracks, each way (its diaphragm's tension)
    Material steel = makeSteel(), concrete = makeConcrete(30e6), wallConcrete = makeConcrete(40e6);
    double maxColumn = 1.6;       // m: the largest column on the ladder
    bool core = false;
    double coreShare = 0.15;      // of the floor area
    bool perimeterColumns = false;  // no columns in the ring of grid points round the core: floors span core to edge
    bool balancedColumns = false;   // concrete columns at the core's stress (equal shortening under the outriggers)
    bool simpleBeams = false;       // steel floor beams on shear tabs, pinned at both ends: gravity framing only
    std::vector<int> outriggers;    // levels whose storey below holds outrigger and belt trusses
};

// The core: a block of up to 3 x 3 bays wholly inside, with a ring of bays round it, near the middle of the floor and
// near the wanted share of its area.
bool placeCore(ArchetypeBuilding& out, double share) {
    const int nx = static_cast<int>(out.gridX.size()) - 1, ny = static_cast<int>(out.gridY.size()) - 1;
    double cx = 0, cy = 0, w = 0;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            if (out.bay(i, j)) {
                const double a = (out.gridX[i + 1] - out.gridX[i]) * (out.gridY[j + 1] - out.gridY[j]);
                cx += a * 0.5 * (out.gridX[i] + out.gridX[i + 1]), cy += a * 0.5 * (out.gridY[j] + out.gridY[j + 1]), w += a;
            }
    if (w <= 0) return false;
    cx /= w, cy /= w;
    const double want = share * out.floorArea;
    double best = 1e300;
    bool found = false;
    for (int a = 1; a <= 3; ++a)
        for (int b = 1; b <= 3; ++b)
            for (int j0 = 1; j0 + b <= ny - 1; ++j0)
                for (int i0 = 1; i0 + a <= nx - 1; ++i0) {
                    bool ok = true;
                    for (int j = j0 - 1; j <= j0 + b && ok; ++j)
                        for (int i = i0 - 1; i <= i0 + a && ok; ++i) ok = out.bay(i, j);
                    if (!ok) continue;
                    const double area = (out.gridX[i0 + a] - out.gridX[i0]) * (out.gridY[j0 + b] - out.gridY[j0]);
                    const double mx = 0.5 * (out.gridX[i0] + out.gridX[i0 + a]), my = 0.5 * (out.gridY[j0] + out.gridY[j0 + b]);
                    const double cost = 10.0 * std::abs(std::log(area / want)) + std::hypot(mx - cx, my - cy) / std::sqrt(w);
                    if (cost < best) best = cost, found = true, out.coreI0 = i0, out.coreI1 = i0 + a, out.coreJ0 = j0, out.coreJ1 = j0 + b;
                }
    return found;
}

// Each bay's slab as an X of pinned concrete struts in the floor's plane (TowerDesigner's diaphragm, for any bay):
// together as stiff in shear as the slab cracked (a quarter of G t), as strong as an unreinforced strut in compression
// (ACI 318-19 Table 23.4.3: 0.85 x 0.6 f'c), in tension as the bars across its cracks. Massless: the floor's weight is in
// the beams' loads. The bars are designed floor by floor from `mesh` up: an outrigger's floors carry its chord forces.
void addDiaphragms(Ctx& c, double t, double fc, double fy, double mesh) {
    static constexpr double kMesh[] = {0.001, 0.0015, 0.0018, 0.0025, 0.0035, 0.005, 0.007, 0.01, 0.014, 0.02, 0.025, 0.03};
    constexpr int kSteps = static_cast<int>(sizeof kMesh / sizeof kMesh[0]);
    const Material slab = makeConcrete(fc, fy);
    const std::uint32_t mat = c.m.addMaterial(slab);
    int first = 0;
    while (first + 1 < kSteps && kMesh[first] < mesh - 1e-12) ++first;
    auto cache = std::make_shared<std::map<std::array<long, 3>, std::uint32_t>>();
    Model* m = &c.m;
    auto section = [cache, m, t, fc, fy, E = slab.E](double Ad, double L, int k) {
        auto [it, fresh] = cache->try_emplace({std::lround(Ad * 1e4), std::lround(L * 10), k}, 0u);
        if (fresh) {
            Section st;
            st.depth = st.width = t;
            st.A = 0.25 * Ad;
            st.Nc = 0.85 * 0.6 * fc * Ad;
            st.Nt = kMesh[k] * Ad * fy;
            st.Iy = st.Iz = 100.0 * st.Nc * L * L / (kPi * kPi * E);
            st.J = 1e-9;
            st.My = st.Mz = st.Nc * L;
            st.Vy = st.Vz = st.Nc;
            it->second = m->addSection(st);
        }
        return it->second;
    };
    struct Strut { std::uint32_t id; double Ad, L; };
    std::map<long long, std::vector<Strut>> levels;
    const std::size_t panels = c.m.panels.size();
    for (std::size_t p = 0; p < panels; ++p) {
        const auto q = c.m.panels[p];
        const Vec3 a = c.m.nodes[q[0]].pos, b = c.m.nodes[q[1]].pos, d = c.m.nodes[q[3]].pos;
        const double sa = (b - a).norm(), sb = (d - a).norm(), L = std::hypot(sa, sb);
        // Two diagonals at angle th to side a are 2 E Ad cos^2 th sin th / sb stiff in shear; the slab is G t sa / sb.
        const double Ad = slab.G * t * L * L * L / (2.0 * slab.E * sa * sb);
        for (int k = 0; k < 2; ++k) {
            const std::uint32_t id = c.member(q[k], q[k + 2], section(Ad, L, first), mat, MemberRole::SlabStrip, Vec3::UnitZ(), Part::Slab);
            c.m.members[id].pinned = 3;
            c.m.members[id].panel = static_cast<std::int32_t>(p);
            levels[std::llround(a.z() * 1000)].push_back({id, Ad, L});
        }
    }
    for (auto& [level, struts] : levels) {
        Group g;
        for (const Strut& s : struts) g.members.push_back(s.id);
        g.step = first;
        g.steps = kSteps;
        g.metric = [](int k) { return kMesh[k]; };
        g.apply = [struts, section, m](int k) {
            for (const Strut& s : struts) m->members[s.id].section = section(s.Ad, s.L, k);
        };
        c.groups.push_back(std::move(g));
    }
}

// A flat slab's strip along a column line (ACI 318's equivalent frame): `width` of slab (half the bay each side),
// `t` thick, cracked to a quarter of its stiffness (ACI 318-19 6.6.3.1.1 for flat plates), bars rhoFace of its effective
// depth in each face; it shears at its share of the punching strength of the columns it frames into (`punch`, N). It
// weighs half its slab (the strips the other way carry the other half). Drawn as a band 1.2 m wide at most.
Section slabStrip(const Material& c, double width, double t, double rhoFace, double punch) {
    Section s = makeConcreteRect(c, width, t, 4.0 * rhoFace, 0.03, 0.25);
    const double d = t - 0.03, As = rhoFace * width * d, a = As * c.fy / (0.85 * c.fc * width);
    s.Mz = As * c.fy * (d - 0.5 * a);
    s.Mbz = std::max(s.Mbz, s.Mz);
    s.Nt = 2.0 * As * c.fy;
    s.Vy = s.Vcy = punch;
    s.width = std::min(width, 1.2);
    s.massPerLength = 0.5 * c.density * width * t;
    return s;
}

// Wind on a framed building: each floor's share of the face, windward 0.8 qz and leeward the L/B coefficient of q at the
// roof (ASCE 7 Figure 27.3-1), gust factor 0.85, spread over the floor's nodes (its slab takes it to the frames).
void addWind(Ctx& c) {
    const ArchetypeBuilding& out = c.out;
    const int F = static_cast<int>(out.levels.size()) - 1;
    const int nx = static_cast<int>(out.gridX.size()) - 1, ny = static_cast<int>(out.gridY.size()) - 1;
    std::vector<std::vector<std::uint32_t>> levelNodes(F + 1);
    for (std::uint32_t n = 0; n < c.m.nodes.size(); ++n)
        for (int l = 1; l <= F; ++l)
            if (std::abs(c.m.nodes[n].pos.z() - out.levels[l]) < 1e-6) levelNodes[l].push_back(n);
    double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i)
            if (out.bay(i, j))
                x0 = std::min(x0, out.gridX[i]), x1 = std::max(x1, out.gridX[i + 1]), y0 = std::min(y0, out.gridY[j]),
                y1 = std::max(y1, out.gridY[j + 1]);
    const double V = c.opt.windSpeed, qh = velocityPressure(V, out.levels.back());
    c.wind.assign(4, {});
    for (int d = 0; d < 4; ++d) {
        const bool alongX = d < 2;
        const double B = alongX ? y1 - y0 : x1 - x0, L = alongX ? x1 - x0 : y1 - y0, r = L / std::max(B, 1e-6);
        const double lee = r <= 1 ? 0.5 : r <= 2 ? 0.5 - 0.2 * (r - 1) : r <= 4 ? 0.3 - 0.05 * (r - 2) : 0.2;
        const Vec3 dir = alongX ? Vec3(d == 0 ? 1 : -1, 0, 0) : Vec3(0, d == 2 ? 1 : -1, 0);
        for (int l = 1; l <= F; ++l) {
            const auto& nodes = levelNodes[l];
            if (nodes.empty()) continue;
            const double zl = out.levels[l];
            const double h = 0.5 * (zl - out.levels[l - 1]) + (l < F ? 0.5 * (out.levels[l + 1] - zl) : 0.9);
            const double force = 0.85 * (0.8 * velocityPressure(V, zl) + lee * qh) * B * h / static_cast<double>(nodes.size());
            for (const std::uint32_t n : nodes) c.wind[d].push_back({n, dir * force, Vec3::Zero()});
        }
    }
}

void buildFrame(Ctx& c, const FrameSpec& fs) {
    ArchetypeBuilding& out = c.out;
    Model& m = c.m;
    const std::vector<double>& X = out.gridX;
    const std::vector<double>& Y = out.gridY;
    const std::vector<double>& z = out.levels;
    const int nx = static_cast<int>(X.size()) - 1, ny = static_cast<int>(Y.size()) - 1, F = static_cast<int>(z.size()) - 1;
    auto point = [&](int i, int j) { return out.bay(i - 1, j - 1) || out.bay(i, j - 1) || out.bay(i - 1, j) || out.bay(i, j); };
    auto boundary = [&](int i, int j) { return !(out.bay(i - 1, j - 1) && out.bay(i, j - 1) && out.bay(i - 1, j) && out.bay(i, j)); };
    const bool core = fs.core && placeCore(out, fs.coreShare);
    if (!core) out.coreI0 = out.coreI1 = out.coreJ0 = out.coreJ1 = 0;
    const int ci0 = out.coreI0, ci1 = out.coreI1, cj0 = out.coreJ0, cj1 = out.coreJ1;
    auto onCore = [&](int i, int j) {
        return core && (((j == cj0 || j == cj1) && i >= ci0 && i <= ci1) || ((i == ci0 || i == ci1) && j >= cj0 && j <= cj1));
    };
    auto coreEdgeX = [&](int i, int j) { return core && (j == cj0 || j == cj1) && i >= ci0 && i < ci1; };
    auto coreEdgeY = [&](int i, int j) { return core && (i == ci0 || i == ci1) && j >= cj0 && j < cj1; };
    auto ring = [&](int i, int j) { return core ? std::max(std::max({ci0 - i, i - ci1, 0}), std::max({cj0 - j, j - cj1, 0})) : 99; };
    // A two-way slab's load to its edges by 45-degree lines (trapezoids on the long sides, triangles on the short): per
    // metre of an edge `along` long, of a bay `across` deep.
    auto share = [](double along, double across) { return along >= across ? 0.5 * across * (along - 0.5 * across) / along : 0.25 * along; };
    const double storey = F >= 2 ? z[2] - z[1] : z[1];
    const std::uint32_t steelMat = m.addMaterial(fs.steel), concMat = m.addMaterial(fs.concrete);
    const bool concreteColumns = fs.concreteFloors || fs.balancedColumns;
    const Material& colMaterial = concreteColumns ? fs.concrete : fs.steel;
    const std::uint32_t colMat = concreteColumns ? concMat : steelMat;
    auto deadAt = [&](int l) { return l == F ? fs.deadRoof : fs.deadFloor; };
    auto liveAt = [&](int l) { return l == F ? fs.liveRoof : fs.liveFloor; };

    // A flat slab's thickness: ACI 318-19 Table 8.3.1.1 (ln / 30, exterior panels without edge beams), at least 180 mm;
    // thicker until punching round a 400 mm interior column (22.6.5.2: 0.33 sqrt(f'c) b0 d) carries its floor with a
    // fifth to spare for the moment the column takes.
    double slabT = fs.slab;
    const double punchColumn = 0.40;
    if (fs.concreteFloors) {
        const double sx = X[1] - X[0], sy = Y[1] - Y[0];
        slabT = std::max(0.18, std::ceil((std::max(sx, sy) - punchColumn) / 30.0 / 0.01 - 1e-9) * 0.01);
        for (; slabT < 0.45; slabT += 0.01) {
            const double d = slabT - 0.03, b0 = 4.0 * (punchColumn + d);
            const double wu = c.code.gD * (fs.deadFloor + slabT * fs.concrete.density * kG) + c.code.gL * fs.liveFloor;
            const double Vu = wu * (sx * sy - (punchColumn + d) * (punchColumn + d));
            if (c.code.concShear * 0.33 * std::sqrt(fs.concrete.fc / 1e6) * 1e6 * b0 * d >= 1.2 * Vu) break;
        }
    }
    const double slabWeight = fs.concreteFloors ? slabT * fs.concrete.density * kG : 0.0;
    // A floor's dead load for first sizes: finishes and the slab, or the steel's own weight (about 0.8 kPa).
    auto estDead = [&](int l) { return deadAt(l) + (fs.concreteFloors ? slabWeight + 0.3e3 : 0.8e3); };
    out.deadLoad = fs.deadFloor + slabWeight;
    out.liveLoad = fs.liveFloor;

    // The core's walls from the top down: gravity at most half a tied column's design strength (ACI 318-19 22.4.2:
    // 0.65 x 0.80 x 0.85 f'c, bars left out), at least 250 mm, in 50 mm steps (TowerSpec::core's rule).
    // What each grid point carries of the floor: each bay shared equally among its corners that stand on something (a
    // column or the core); on long-span floors the points round the core have no column, and their share goes to the
    // others.
    auto hasColumn = [&](int i, int j) {
        return point(i, j) && !onCore(i, j) && !(fs.perimeterColumns && !boundary(i, j) && ring(i, j) <= 1);
    };
    auto supports = [&](int i, int j) { return point(i, j) && (onCore(i, j) || hasColumn(i, j)); };
    auto tributary = [&](int i, int j) {
        double a = 0;
        for (int dj = -1; dj <= 0; ++dj)
            for (int di = -1; di <= 0; ++di) {
                const int bi = i + di, bj = j + dj;
                if (!out.bay(bi, bj)) continue;
                const int n = int(supports(bi, bj)) + int(supports(bi + 1, bj)) + int(supports(bi, bj + 1)) + int(supports(bi + 1, bj + 1));
                if (n > 0) a += (X[bi + 1] - X[bi]) * (Y[bj + 1] - Y[bj]) / n;
            }
        return a;
    };
    std::vector<double> wallT(F, 0.0), coreStress(F, 0.0);  // the core's stress storey by storey under the game's loads, Pa
    if (core) {
        const double x0 = X[ci0], x1 = X[ci1], y0 = Y[cj0], y1 = Y[cj1];
        const double perimeter = 2.0 * ((x1 - x0) + (y1 - y0));
        double area = 0;
        for (int j = cj0; j <= cj1; ++j)
            for (int i = ci0; i <= ci1; ++i)
                if (onCore(i, j)) area += tributary(i, j);
        const double strength = 0.65 * 0.80 * 0.85 * fs.wallConcrete.fc;
        double above = 0, service = 0;
        for (int st = F - 1; st >= 0; --st) {
            const double wall = fs.wallConcrete.density * kG * perimeter * (z[st + 1] - z[st]);
            const double Pu = above + area * (1.2 * estDead(st + 1) + 1.6 * liveAt(st + 1));
            const double t = std::max(0.25, std::ceil(Pu / (perimeter * 0.5 * strength) / 0.05 - 1e-9) * 0.05);
            wallT[st] = t;
            above = Pu + 1.2 * t * wall;
            service += area * (estDead(st + 1) + c.opt.liveFraction * liveAt(st + 1)) + t * wall;
            coreStress[st] = service / (perimeter * t);
        }
    }

    // Columns, sized from the floors they carry; on long-span floors (no columns round the core) the perimeter's carry
    // twice their quarter bays.
    Ladder& colLadder = c.ladder(1, storey, [&] { return steelBoxLadder(colMaterial, storey, fs.maxColumn); });
    const double phiCol = concreteColumns ? c.code.concAxial : c.code.steel;
    // Concrete columns are square, sized two ways: their width for compression, buckling and shear, their bars (1-4 %,
    // 6 % in mega-columns) for tension and bending. Ties: makeConcreteRect's, or for mega-columns ACI's most (Vs =
    // 0.66 sqrt(f'c) b d, 22.5.1.2) with the outriggers' thrust in mind.
    struct ColumnSizes {
        Material mat;
        double ties;
        std::vector<double> widths;
        std::map<std::pair<int, int>, std::uint32_t> secs;
    };
    auto sizes = std::make_shared<ColumnSizes>(ColumnSizes{colMaterial, fs.balancedColumns ? 0.66 / 0.17 : 1.0, {}, {}});
    for (double w = fs.concreteFloors ? 0.40 : 0.35; w <= fs.maxColumn + 1e-9; w += 0.05) sizes->widths.push_back(w);
    const int widthSteps = static_cast<int>(sizes->widths.size()), barSteps = fs.balancedColumns ? kColumnRhoSteps : kColumnRhoSteps - 2;
    Model* mp = &m;
    auto columnSection = [sizes, mp](int wi, int ri) {
        auto [it, fresh] = sizes->secs.try_emplace({wi, ri}, 0u);
        if (fresh) {
            const double w = sizes->widths[wi];
            Section s = makeConcreteRect(sizes->mat, w, w, kColumnRho[ri], kConcreteCover);
            s.Vy = (1.0 + sizes->ties) * s.Vcy, s.Vz = (1.0 + sizes->ties) * s.Vcz;
            it->second = mp->addSection(s);
        }
        return it->second;
    };
    for (int j = 0; j <= ny; ++j)
        for (int i = 0; i <= nx; ++i) {
            if (!hasColumn(i, j)) continue;
            const bool edge = boundary(i, j);
            const double trib = tributary(i, j);
            for (int st = 0; st < F; ++st) {
                double Pu = 0, Ps = 0;
                for (int l = st + 1; l <= F; ++l) {
                    const double h = 0.5 * (z[l] - z[l - 1]) + (l < F ? 0.5 * (z[l + 1] - z[l]) : 0.9);
                    const double facade = edge ? fs.facade * h * std::sqrt(trib) : 0.0;
                    Pu += c.code.gD * (estDead(l) * trib + facade) + c.code.gL * liveAt(l) * trib;
                    Ps += estDead(l) * trib + facade + c.opt.liveFraction * liveAt(l) * trib;
                }
                const double need = Pu / (0.85 * phiCol);  // a margin for the moments it takes
                const std::uint32_t a = c.node(X[i], Y[j], z[st]), b = c.node(X[i], Y[j], z[st + 1]);
                if (!concreteColumns) {
                    c.laddered(colLadder, need, a, b, colMat, MemberRole::Column, Vec3::UnitX(), Part::Column);
                    continue;
                }
                // Balanced columns are at the core's stress, so the outriggers see little of their shortening.
                const double area = fs.balancedColumns && coreStress[st] > 0 ? Ps / coreStress[st] : 0.0;
                int wi = 0;
                while (wi + 1 < widthSteps) {
                    const double w = sizes->widths[wi];
                    if (w * w >= area && rankine(makeConcreteRect(colMaterial, w, w, kColumnRho[0], kConcreteCover), colMaterial,
                                                 z[st + 1] - z[st]) >= need)
                        break;
                    ++wi;
                }
                auto at = std::make_shared<std::array<int, 2>>(std::array<int, 2>{wi, 0});
                const std::uint32_t id = c.member(a, b, columnSection(wi, 0), colMat, MemberRole::Column, Vec3::UnitX(), Part::Column);
                Group size, bars;
                size.members = bars.members = {id};
                size.kind = 2, bars.kind = 1;
                size.step = wi, size.steps = widthSteps;
                size.metric = [sizes](int k) { return sizes->widths[k] * sizes->widths[k]; };
                size.apply = [at, id, mp, columnSection](int k) { (*at)[0] = k, mp->members[id].section = columnSection(k, (*at)[1]); };
                bars.steps = barSteps;
                bars.metric = [](int k) { return kColumnRho[k]; };
                bars.apply = [at, id, mp, columnSection](int k) { (*at)[1] = k, mp->members[id].section = columnSection((*at)[0], k); };
                size.partner = static_cast<int>(c.groups.size()) + 1;
                bars.partner = static_cast<int>(c.groups.size());
                c.groups.push_back(std::move(size));
                c.groups.push_back(std::move(bars));
            }
        }

    // Floors: a member on every bay edge with a bay beside it (the core's lines get its walls).
    static constexpr double kRho[] = {0.0018, 0.0025, 0.0035, 0.0045, 0.0055, 0.0065, 0.008, 0.0095, 0.011, 0.013, 0.015, 0.0175, 0.02};
    constexpr int kRhoSteps = static_cast<int>(sizeof kRho / sizeof kRho[0]);
    std::map<std::array<long, 3>, std::uint32_t> stripSecs;
    auto stripSection = [&](double width, double punch, int k) {
        auto [it, fresh] = stripSecs.try_emplace({std::lround(width * 1000), std::lround(punch / 100), k}, 0u);
        if (fresh) it->second = m.addSection(slabStrip(fs.concrete, width, slabT, kRho[k], punch));
        return it->second;
    };
    const std::uint32_t floorMat = fs.concreteFloors ? concMat : steelMat;
    auto floorMember = [&](int i0, int j0, int i1, int j1, int l, double width, double deadLine, double liveLine) {
        const std::uint32_t a = c.node(X[i0], Y[j0], z[l]), b = c.node(X[i1], Y[j1], z[l]);
        const double span = std::hypot(X[i1] - X[i0], Y[j1] - Y[j0]);
        if (!fs.concreteFloors) {
            // The floors above and below an outrigger storey are its trusses' chords along their lines and the belt's,
            // and so, less, are the next floors out: the stiff columns pass them part of the diagonals' thrust.
            const bool alongX = j0 == j1;
            const bool outriggerFloor = core && std::any_of(fs.outriggers.begin(), fs.outriggers.end(),
                                                            [l](int lo) { return l >= lo - 2 && l <= lo + 1; });
            const bool chord = outriggerFloor &&
                               (alongX ? ((j0 == cj0 || j0 == cj1) && (i1 <= ci0 || i0 >= ci1)) || out.bay(i0, j0 - 1) != out.bay(i0, j0)
                                       : ((i0 == ci0 || i0 == ci1) && (j1 <= cj0 || j0 >= cj1)) || out.bay(i0 - 1, j0) != out.bay(i0, j0));
            Ladder& L = chord ? c.ladder(9, span, [&] { return steelChordLadder(fs.steel, span); })
                              : c.ladder(3, span, [&] { return steelBeamLadder(fs.steel, span); });
            // Chords are pinned at both ends, as an outrigger's truss is at its mega-columns (a fixed chord bends the column with
            // every turn of the core): a simple span for their floor. So are gravity beams.
            const bool simple = chord || fs.simpleBeams;
            const double wu = c.code.gD * deadLine + c.code.gL * liveLine, Mu = wu * span * span / (simple ? 8.0 : 10.0) / c.code.steel;
            double need = Mu;
            if (chord)
                for (std::size_t k = 0; k < L.sections.size(); ++k)
                    if (L.sections[k].Mz >= Mu) {
                        need = L.metric[k];
                        break;
                    }
            const std::uint32_t id = c.laddered(L, need, a, b, floorMat, MemberRole::Beam, Vec3::UnitZ(), Part::Beam, deadLine, liveLine);
            // Beams frame into a core on shear plates (pinned): otherwise they couple the core's turning to the columns, and
            // take its share of the wind.
            // (Pinned only where they sit on a column or the core: a node hung between beams alone would be free to turn.)
            auto seat = [&](int i, int j) { return onCore(i, j) || (simple && hasColumn(i, j)); };
            m.members[id].pinned = (seat(i0, j0) ? 1 : 0) | (seat(i1, j1) ? 2 : 0);
            return;
        }
        // Each strip takes one side of the critical perimeter round a column, (c + d) long; bars to start with for the
        // equivalent frame's negative moment over an interior support, 0.65 of M0 = wu ln^2 / 8 (ACI 318-19 8.10.4.2).
        const double d = slabT - 0.03;
        const double punch = 0.33 * std::sqrt(fs.concrete.fc / 1e6) * 1e6 * (punchColumn + d) * d;
        const double wu = c.code.gD * (deadLine + 0.5 * slabWeight * width) + c.code.gL * liveLine;
        const double Mu = 0.65 * wu * span * span / 8.0;
        int k = 0;
        while (k + 1 < kRhoSteps && c.code.concFlex * slabStrip(fs.concrete, width, slabT, kRho[k], punch).Mz < Mu) ++k;
        const std::uint32_t id = c.member(a, b, stripSection(width, punch, k), floorMat, MemberRole::Beam, Vec3::UnitZ(), Part::Slab,
                                          deadLine, liveLine);
        Group g;
        g.members = {id};
        g.step = k;
        g.steps = kRhoSteps;
        g.metric = [&, width, punch](int s) { return slabStrip(fs.concrete, width, slabT, kRho[s], punch).Mz; };
        g.apply = [&, id, width, punch](int s) { m.members[id].section = stripSection(width, punch, s); };
        c.groups.push_back(std::move(g));
    };
    for (int l = 1; l <= F; ++l) {
        const double h = 0.5 * (z[l] - z[l - 1]) + (l < F ? 0.5 * (z[l + 1] - z[l]) : 0.9);  // the wall hung on an edge
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i < nx; ++i) {
                const bool below = out.bay(i, j - 1), above = out.bay(i, j);
                if ((!below && !above) || coreEdgeX(i, j)) continue;
                const double len = X[i + 1] - X[i];
                double trib = 0, width = 0;
                if (below) trib += share(len, Y[j] - Y[j - 1]), width += 0.5 * (Y[j] - Y[j - 1]);
                if (above) trib += share(len, Y[j + 1] - Y[j]), width += 0.5 * (Y[j + 1] - Y[j]);
                if (fs.concreteFloors) trib = 0.5 * width;  // a flat slab's strips each way carry half of it
                floorMember(i, j, i + 1, j, l, width, deadAt(l) * trib + (below != above ? fs.facade * h : 0.0), liveAt(l) * trib);
            }
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j < ny; ++j) {
                const bool left = out.bay(i - 1, j), right = out.bay(i, j);
                if ((!left && !right) || coreEdgeY(i, j)) continue;
                const double len = Y[j + 1] - Y[j];
                double trib = 0, width = 0;
                if (left) trib += share(len, X[i] - X[i - 1]), width += 0.5 * (X[i] - X[i - 1]);
                if (right) trib += share(len, X[i + 1] - X[i]), width += 0.5 * (X[i + 1] - X[i]);
                if (fs.concreteFloors) trib = 0.5 * width;
                floorMember(i, j, i, j + 1, l, width, deadAt(l) * trib + (left != right ? fs.facade * h : 0.0), liveAt(l) * trib);
            }
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                if (out.bay(i, j))
                    m.panels.push_back({c.node(X[i], Y[j], z[l]), c.node(X[i + 1], Y[j], z[l]), c.node(X[i + 1], Y[j + 1], z[l]),
                                        c.node(X[i], Y[j + 1], z[l])});
    }

    // The core's walls (TowerSpec::core's model on any grid): an upright strip of wall at every grid point of the core's
    // faces and between them at most about 4 m apart, each its share of the wall either side (a corner's, of both
    // faces), tied at every floor by a band through them. So every node along a band has a strip's mass and no band is
    // shorter than the strips are wide (the dynamic solver's step, decisions 2026-12-22).
    std::vector<std::vector<std::uint32_t>> strips(F), bands(F + 1);
    struct Station { double x, y, wx, wy; Vec3 up; };  // wx, wy: the wall it stands for along faces in x and in y
    std::vector<Station> stations;
    static constexpr double kWallRho[] = {0.005, 0.0075, 0.01, 0.0125, 0.015, 0.02, 0.025, 0.03, 0.035, 0.04};
    constexpr int kWallSteps = static_cast<int>(sizeof kWallRho / sizeof kWallRho[0]);
    constexpr double kBand = 1.0, kWallCover = 0.04;
    std::vector<int> wallBars(F, 0);  // per storey, a step of kWallRho
    std::map<std::array<long, 6>, std::uint32_t> wallSecs;
    // A piece of wall `len` along local y; at a corner, with `side` more of the other face along local z (an L: each
    // face's piece takes the bending and shear in its own plane, and both carry the load).
    auto wallSection = [&](double t, double len, double side, double rho, double mass, double drawn) {
        const std::array<long, 6> key{std::lround(t * 1000), std::lround(len * 1000), std::lround(side * 1000), std::lround(rho * 1e5),
                                      std::lround(mass), std::lround(drawn * 1000)};
        auto [it, fresh] = wallSecs.try_emplace(key, 0u);
        if (fresh) {
            Section s = makeConcreteWall(fs.wallConcrete, t, len, rho, kWallCover);
            if (side > 0) {
                const Section o = makeConcreteWall(fs.wallConcrete, t, side, rho, kWallCover);
                s.A += o.A, s.Nc += o.Nc, s.Nt += o.Nt, s.J += o.J;
                s.Iz += o.Iy, s.Iy += o.Iz;
                s.Mz += o.My, s.My += o.Mz;
                s.Nbz += o.Nby, s.Mbz += o.Mby, s.Nby += o.Nbz, s.Mby += o.Mbz;
                s.Vy += o.Vz, s.Vcy += o.Vcz, s.Vz += o.Vy, s.Vcz += o.Vcy;
                s.Asy += o.Asy, s.Asz += o.Asz;
                s.depth = len + side;
            }
            if (drawn > 0) {
                // A band can't hinge along an upright line of the solid wall it stands for: it bends up to its shear
                // strength over a strip's spacing (BlockDesigner's fold).
                const double fold = std::max(1.0, 0.5 * 4.0 * s.Vy / s.Mz);
                s.Mz *= fold, s.Mbz *= fold;
                s.depth = drawn;
            }
            s.massPerLength = mass;
            it->second = m.addSection(s);
        }
        return it->second;
    };
    const double wallDensity = fs.wallConcrete.density;
    // Bands floor by floor: as strong as the wall from half-way up the storey below to half-way up the one above, drawn
    // and weighing as 1 m of it; strips storey by storey, the rest of the wall.
    auto applyBand = [&](int l) {
        const double tb = wallT[l - 1], tu = l < F ? wallT[l] : tb;
        const double full = 0.5 * (z[l] - z[l - 1]) + (l < F ? 0.5 * (z[l + 1] - z[l]) : 0.0);
        const double rho = kWallRho[std::max(wallBars[l - 1], l < F ? wallBars[l] : 0)];
        const std::uint32_t sec = wallSection(std::min(tb, tu), full, 0.0, rho, wallDensity * 0.5 * (tb + tu) * kBand, kBand);
        for (const std::uint32_t id : bands[l]) m.members[id].section = sec;
    };
    auto applyStorey = [&](int st) {
        const double t = wallT[st], H = z[st + 1] - z[st];
        const double clear = std::max(0.0, H - (st == 0 ? 0.5 : 1.0) * kBand) / H;
        for (std::size_t k = 0; k < stations.size(); ++k) {
            const Station& q = stations[k];
            const bool x = q.up.x() != 0;
            const double len = x ? q.wx : q.wy, side = x ? q.wy : q.wx;
            m.members[strips[st][k]].section =
                wallSection(t, len, side, kWallRho[wallBars[st]], wallDensity * t * (len + side) * clear, 0.0);
        }
        applyBand(st + 1);
        if (st > 0) applyBand(st);
    };
    if (core) {
        const std::uint32_t wallMat = m.addMaterial(fs.wallConcrete);
        struct Face { bool alongX; int line, from, to; };
        const Face faces[4] = {{true, cj0, ci0, ci1}, {false, ci1, cj0, cj1}, {true, cj1, ci0, ci1}, {false, ci0, cj0, cj1}};
        std::vector<std::vector<double>> along(4);
        for (int k = 0; k < 4; ++k) {
            const Face& f = faces[k];
            const std::vector<double>& G = f.alongX ? X : Y;
            const double fixed = f.alongX ? Y[f.line] : X[f.line];
            std::vector<double>& at = along[k];
            for (int g = f.from; g < f.to; ++g) {
                const int n = std::max(1, static_cast<int>(std::lround((G[g + 1] - G[g]) / 4.0)));
                for (int q = 0; q < n; ++q) at.push_back(G[g] + q * (G[g + 1] - G[g]) / n);
            }
            at.push_back(G[f.to]);
            for (std::size_t a = 0; a < at.size(); ++a) {
                const double w = 0.5 * ((a > 0 ? at[a] - at[a - 1] : 0.0) + (a + 1 < at.size() ? at[a + 1] - at[a] : 0.0));
                const double x = f.alongX ? at[a] : fixed, y = f.alongX ? fixed : at[a];
                auto it = std::find_if(stations.begin(), stations.end(),
                                       [&](const Station& s) { return std::abs(s.x - x) + std::abs(s.y - y) < 1e-6; });
                if (it == stations.end()) {
                    stations.push_back({x, y, 0.0, 0.0, f.alongX ? Vec3::UnitX() : Vec3::UnitY()});
                    it = stations.end() - 1;
                }
                (f.alongX ? it->wx : it->wy) += w;
            }
        }
        for (int st = 0; st < F; ++st)
            for (const Station& s : stations) {
                const std::uint32_t a = c.node(s.x, s.y, z[st]), b = c.node(s.x, s.y, z[st + 1]);
                strips[st].push_back(c.member(a, b, 0, wallMat, MemberRole::Wall, s.up, Part::CoreWall));
            }
        for (int l = 1; l <= F; ++l)
            for (int k = 0; k < 4; ++k) {
                const Face& f = faces[k];
                const std::vector<double>& at = along[k];
                for (std::size_t a = 0; a + 1 < at.size(); ++a) {
                    // The floor either side, as a beam on that line would carry it.
                    const double mid = 0.5 * (at[a] + at[a + 1]);
                    double trib = 0;
                    if (f.alongX) {
                        int i = 0;
                        while (i + 1 < nx && X[i + 1] < mid) ++i;
                        if (out.bay(i, f.line - 1)) trib += 0.25 * (Y[f.line] - Y[f.line - 1]);
                        if (out.bay(i, f.line)) trib += 0.25 * (Y[f.line + 1] - Y[f.line]);
                    } else {
                        int j = 0;
                        while (j + 1 < ny && Y[j + 1] < mid) ++j;
                        if (out.bay(f.line - 1, j)) trib += 0.25 * (X[f.line] - X[f.line - 1]);
                        if (out.bay(f.line, j)) trib += 0.25 * (X[f.line + 1] - X[f.line]);
                    }
                    const double xa = f.alongX ? at[a] : X[f.line], ya = f.alongX ? Y[f.line] : at[a];
                    const double xb = f.alongX ? at[a + 1] : X[f.line], yb = f.alongX ? Y[f.line] : at[a + 1];
                    const std::uint32_t na = c.node(xa, ya, z[l]), nb = c.node(xb, yb, z[l]);
                    bands[l].push_back(c.member(na, nb, 0, wallMat, MemberRole::Wall, Vec3::UnitZ(), Part::CoreWall, deadAt(l) * trib,
                                                liveAt(l) * trib));
                }
            }
        for (int st = 0; st < F; ++st) applyStorey(st);
        // Tiers of up to five storeys share their thickness steps (50 mm).
        for (int t0 = 0; t0 < F; t0 += 5) {
            const int t1 = std::min(F, t0 + 5);
            Group g;
            for (int st = t0; st < t1; ++st) {
                g.members.insert(g.members.end(), strips[st].begin(), strips[st].end());
                g.members.insert(g.members.end(), bands[st + 1].begin(), bands[st + 1].end());
            }
            const std::vector<double> base(wallT.begin() + t0, wallT.begin() + t1);
            g.steps = 20;
            g.kind = 2;
            g.metric = [base](int s) { return base.front() + 0.05 * s; };
            g.apply = [&, t0, t1, base](int s) {
                for (int st = t0; st < t1; ++st) wallT[st] = base[st - t0] + 0.05 * s;
                for (int st = t0; st < t1; ++st) applyStorey(st);
            };
            Group bars;  // and their bars, for bending and the wall pulled apart (the overturning's tension side)
            bars.members = g.members;
            bars.steps = kWallSteps;
            bars.kind = 1;
            bars.metric = [](int s) { return kWallRho[s]; };
            bars.apply = [&, t0, t1](int s) {
                for (int st = t0; st < t1; ++st) wallBars[st] = s;
                for (int st = t0; st < t1; ++st) applyStorey(st);
            };
            g.partner = static_cast<int>(c.groups.size()) + 1;
            bars.partner = static_cast<int>(c.groups.size());
            c.groups.push_back(std::move(g));
            c.groups.push_back(std::move(bars));
        }

        // Outrigger and belt trusses: X braces of steel in the storey below each outrigger level, in the core's wall lines
        // out to the perimeter and round the perimeter.
        std::set<std::array<long long, 5>> braced;
        for (const int lo : fs.outriggers) {
            if (lo < 1 || lo > F) continue;
            auto xBrace = [&](double xa, double ya, double xb, double yb) {
                if (!braced.insert({std::llround(xa * 1000), std::llround(ya * 1000), std::llround(xb * 1000), std::llround(yb * 1000), lo}).second)
                    return;
                if (!c.hasNode(xa, ya, z[lo - 1]) || !c.hasNode(xb, yb, z[lo - 1]) || !c.hasNode(xa, ya, z[lo]) || !c.hasNode(xb, yb, z[lo]))
                    return;
                const double dz = z[lo] - z[lo - 1], len = std::sqrt((xb - xa) * (xb - xa) + (yb - ya) * (yb - ya) + dz * dz);
                Ladder& L = c.ladder(4, len, [&] { return steelBoxLadder(fs.steel, len, 1.0); });
                // Sized first for stiffness, as outriggers are: their force follows it, so a design by strength alone
                // would leave them small and the core with the whole overturning. About as stiff as the perimeter
                // columns they engage (an area of 2 cm^2 per storey of the tower), then checked for strength.
                double need = 0;
                for (std::size_t k = 0; k < L.sections.size(); ++k)
                    if (L.sections[k].A >= 2e-3 * F) {
                        need = L.metric[k];
                        break;
                    }
                for (int k = 0; k < 2; ++k) {
                    const std::uint32_t a = k ? c.node(xb, yb, z[lo - 1]) : c.node(xa, ya, z[lo - 1]);
                    const std::uint32_t b = k ? c.node(xa, ya, z[lo]) : c.node(xb, yb, z[lo]);
                    m.members[c.laddered(L, need, a, b, steelMat, MemberRole::Brace, Vec3::UnitZ(), Part::Brace)].pinned = 3;
                }
            };
            for (const int j : {cj0, cj1}) {
                for (int i = ci0; i > 0 && out.bay(i - 1, j) && out.bay(i - 1, j - 1); --i) xBrace(X[i - 1], Y[j], X[i], Y[j]);
                for (int i = ci1; i < nx && out.bay(i, j) && out.bay(i, j - 1); ++i) xBrace(X[i], Y[j], X[i + 1], Y[j]);
            }
            for (const int i : {ci0, ci1}) {
                for (int j = cj0; j > 0 && out.bay(i, j - 1) && out.bay(i - 1, j - 1); --j) xBrace(X[i], Y[j - 1], X[i], Y[j]);
                for (int j = cj1; j < ny && out.bay(i, j) && out.bay(i - 1, j); ++j) xBrace(X[i], Y[j], X[i], Y[j + 1]);
            }
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i < nx; ++i)
                    if (out.bay(i, j - 1) != out.bay(i, j)) xBrace(X[i], Y[j], X[i + 1], Y[j]);
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j < ny; ++j)
                    if (out.bay(i - 1, j) != out.bay(i, j)) xBrace(X[i], Y[j], X[i], Y[j + 1]);
            out.outriggerLevels.push_back(lo);
        }
    }

    addDiaphragms(c, slabT, fs.concreteFloors ? fs.concrete.fc : 30e6, fs.concreteFloors ? fs.concrete.fy : 420e6,
                  fs.concreteFloors ? 0.0018 : fs.slabMesh);
    if (c.opt.wind) addWind(c);
    design(c);         // here, while the closures' data above is alive,
    c.groups.clear();  // and not after

    m.panelThickness = slabT;
    m.panelStrength = fs.concreteFloors ? fs.concrete.fc : 30e6;
    m.panelMaterial = MaterialKind::ReinforcedConcrete;
    m.panelDensity = 2400.0;
    if (fs.concreteFloors) {
        m.panelLift = 0.0;  // the strips are the slab
    } else {
        // The slab on top of the floor beams (TowerDesigner's steel slabLift), at their middling depth.
        std::vector<double> depths;
        for (std::size_t i = 0; i < m.members.size(); ++i)
            if (out.parts[i] == Part::Beam) depths.push_back(m.sections[m.members[i].section].depth);
        if (!depths.empty()) {
            std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
            m.panelLift = 0.5 * depths[depths.size() / 2] + 0.5 * slabT;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Brick walls and timber joists: the walk-up (WalkupDesigner) on any footprint. Joists span the short way (local y)
// between bearing walls along x, no more than 7.7 m (25 ft); the walls across their ends are fronts with windows, or
// party walls without.

void buildBrick(Ctx& c, const Fit& fit) {
    ArchetypeBuilding& out = c.out;
    Model& m = c.m;
    const int F = out.choice.floors;
    const WalkupSpec ws;  // its loads, openings and storeys
    out.gridX = gridLines(fit.Lx, ws.stripLength, 2);
    out.gridY = gridLines(fit.Ly, 1e9);
    for (int n = 2; out.gridY[1] - out.gridY[0] > 7.7; ++n) out.gridY = gridLines(fit.Ly, fit.Ly / n);
    markBays(fit, out);
    const std::vector<double>& X = out.gridX;
    const std::vector<double>& Y = out.gridY;
    const int nx = static_cast<int>(X.size()) - 1, ny = static_cast<int>(Y.size()) - 1;
    const double s = X[1] - X[0];

    // Storeys: the walk-up's taller ground storey, the rest scaled to the roof height below the parapet.
    const double ground = ws.groundStorey / ws.storeyHeight;
    const double typical = std::clamp((out.choice.height - ws.parapet) / (F - 1 + ground), 2.8, 4.2);
    out.levels.assign(F + 1, 0.0);
    for (int l = 1; l <= F; ++l) out.levels[l] = (ground + (l - 1)) * typical;
    const std::vector<double>& z = out.levels;
    const double height = z[F] + ws.parapet;
    std::vector<double> thick(F);
    for (int st = 0; st < F; ++st) {
        thick[st] = brickWallThickness1901(height, z[st]);
        // Above the walk-up's 75 ft, 4 in more for every 25 ft of wall above the storey's base (the 1901 code's steps).
        if (height > 75 * kFoot) thick[st] += 4 * kInch * std::floor((height - std::max(z[st], 75 * kFoot)) / (25 * kFoot));
    }
    const Material brick = makeMasonry(ws.fm), timber = makeTimber();
    const std::uint32_t mb = m.addMaterial(brick), mt = m.addMaterial(timber);
    const double rho = brick.density;
    const double half = std::max(0.2, 0.5 * (typical - ws.windowHeight));
    auto below = [&](int l) { return l == 0 ? 0.0 : half; };
    auto above = [&](int l) { return l == 0 ? 0.0 : l == F ? ws.parapet : half; };
    out.deadLoad = ws.floorDead + ws.partitions;
    out.liveLoad = ws.liveLoad;

    // Fronts: on the x lines where a span's bays begin or end.
    struct Front {
        int i, j;  // x line, span
        bool party;
        std::vector<double> piers;  // pier centres along y (windows between)
        double mid;                 // where the floor's tie anchors
        double pier;                // pier width
    };
    std::vector<Front> fronts;
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i <= nx; ++i)
            if (out.bay(i - 1, j) != out.bay(i, j)) {
                Front f{i, j, partyAt(fit, Vec2(X[i], 0.5 * (Y[j] + Y[j + 1]))), {}, 0.5 * (Y[j] + Y[j + 1]), 0};
                const double span = Y[j + 1] - Y[j], t = thick.back();
                if (f.party) {
                    const int n = std::max(2, static_cast<int>(std::lround(span / ws.stripLength)));
                    f.pier = span / n;
                    for (int k = 0; k < n; ++k) f.piers.push_back(Y[j] + (k + 0.5) * f.pier);
                } else {
                    const int nw = std::max(1, static_cast<int>(std::lround(span / 2.54)));  // the walk-up's 3 windows in 25 ft
                    f.pier = (span + t - nw * ws.windowWidth) / (nw + 1);
                    for (int k = 0; k <= nw; ++k) f.piers.push_back(Y[j] - 0.5 * t + 0.5 * f.pier + k * (f.pier + ws.windowWidth));
                }
                for (const double y : f.piers)
                    if (std::abs(y - f.mid) < 0.3) f.mid = y;
                fronts.push_back(std::move(f));
            }

    for (int st = 0; st < F; ++st) {
        const double t = thick[st], h = z[st + 1] - z[st];
        const double clear = std::max(0.0, h - above(st) - below(st + 1)) / h;
        // Bearing walls on every y line with a bay beside it: a strip at each bay's middle.
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i < nx; ++i) {
                if (!out.bay(i, j - 1) && !out.bay(i, j)) continue;
                const double xm = 0.5 * (X[i] + X[i + 1]);
                const bool end = (!out.bay(i - 1, j - 1) && !out.bay(i - 1, j)) || (!out.bay(i + 1, j - 1) && !out.bay(i + 1, j));
                const double own = end ? s - 0.5 * t : s;
                const std::uint32_t a = c.node(xm, Y[j], z[st]), b = c.node(xm, Y[j], z[st + 1]);
                c.member(a, b, m.addSection(makeMasonryRect(brick, s, t, false, rho * t * own * clear)), mb, MemberRole::Wall, Vec3::UnitX(),
                         j == 0 || j == ny ? Part::Facade : Part::Wall);
            }
        for (const Front& f : fronts) {
            const std::uint32_t sec = m.addSection(makeMasonryRect(brick, f.pier, t, false, rho * t * f.pier * clear));
            for (const double y : f.piers) {
                const std::uint32_t a = c.node(X[f.i], y, z[st]), b = c.node(X[f.i], y, z[st + 1]);
                c.member(a, b, sec, mb, MemberRole::Wall, Vec3::UnitY(), Part::Facade);
            }
        }
    }

    const double span = Y[1] - Y[0] - thick.back();
    const int pieces = std::max(1, static_cast<int>(std::lround(s / ws.joistSpacing)));
    const double pitch = s / pieces;
    const Joist1901 floorJ = sizeJoist1901(ws.floorDead + ws.partitions + ws.liveLoad, pitch, span, timber);
    const Joist1901 roofJ = sizeJoist1901(ws.roofDead + ws.roofLive, pitch, span, timber);
    for (int l = 1; l <= F; ++l) {
        const double tb = thick[l - 1], tu = l < F ? thick[l] : tb;
        const double depth = below(l) + above(l), bandMass = rho * (tb * below(l) + tu * above(l));
        const double full = 0.5 * (z[l] - z[l - 1]) + (l < F ? 0.5 * (z[l + 1] - z[l]) : ws.parapet);
        const std::uint32_t bandSec = m.addSection(makeMasonryRect(brick, depth, tb, true, bandMass));
        Section solid = makeMasonryRect(brick, full, tb, true, bandMass);
        solid.depth = depth;
        const std::uint32_t solidSec = m.addSection(solid);
        // Bearing walls: solid bands through the strips, the ends of each run and the fronts that meet them.
        for (int j = 0; j <= ny; ++j) {
            std::vector<double> xs;
            for (int i = 0; i < nx; ++i)
                if (out.bay(i, j - 1) || out.bay(i, j)) {
                    xs.push_back(0.5 * (X[i] + X[i + 1]));
                    if (!out.bay(i - 1, j - 1) && !out.bay(i - 1, j)) xs.push_back(X[i]);
                    if (!out.bay(i + 1, j - 1) && !out.bay(i + 1, j)) xs.push_back(X[i + 1]);
                }
            for (const Front& f : fronts)
                if (f.j == j || f.j + 1 == j) xs.push_back(X[f.i]);
            std::sort(xs.begin(), xs.end());
            xs.erase(std::unique(xs.begin(), xs.end(), [](double a, double b) { return std::abs(a - b) < 1e-6; }), xs.end());
            for (std::size_t a = 0; a + 1 < xs.size(); ++a) {
                const double xm = 0.5 * (xs[a] + xs[a + 1]);
                int i = 0;
                while (i + 1 < nx && X[i + 1] < xm) ++i;
                if (!out.bay(i, j - 1) && !out.bay(i, j)) continue;
                const std::uint32_t na = c.node(xs[a], Y[j], z[l]), nb = c.node(xs[a + 1], Y[j], z[l]);
                c.member(na, nb, solidSec, mb, MemberRole::Wall, Vec3::UnitZ(), j == 0 || j == ny ? Part::Facade : Part::Wall);
            }
        }
        // Fronts: spandrels from corner to piers to corner (a solid band in a party wall), through the tie's anchor.
        for (const Front& f : fronts) {
            std::vector<double> ys{Y[f.j], Y[f.j + 1], f.mid};
            ys.insert(ys.end(), f.piers.begin(), f.piers.end());
            std::sort(ys.begin(), ys.end());
            ys.erase(std::unique(ys.begin(), ys.end(), [](double a, double b) { return std::abs(a - b) < 1e-6; }), ys.end());
            for (std::size_t a = 0; a + 1 < ys.size(); ++a) {
                const std::uint32_t na = c.node(X[f.i], ys[a], z[l]), nb = c.node(X[f.i], ys[a + 1], z[l]);
                c.member(na, nb, f.party ? solidSec : bandSec, mb, MemberRole::Wall, Vec3::UnitZ(), Part::Facade);
            }
        }
        // Joists: each strip's group from bearing wall to bearing wall, pinned in their pockets, in two halves so midspan
        // has a node; ties anchor the fronts to the nearest joists' midspans; boards from joist to joist split at midspan.
        const Joist1901& jj = l == F ? roofJ : floorJ;
        const std::uint32_t joistSec = m.addSection(makeTimberRect(timber, jj.b * kInch, jj.d * kInch, pieces, pitch));
        const std::uint32_t tieSec = m.addSection(makeTimberRect(timber, jj.b * kInch, jj.d * kInch));
        const double deadP = l == F ? ws.roofDead : ws.floorDead + ws.partitions, liveP = l == F ? ws.roofLive : ws.liveLoad;
        for (int j = 0; j < ny; ++j) {
            const double ym = 0.5 * (Y[j] + Y[j + 1]);
            for (int i = 0; i < nx; ++i) {
                if (!out.bay(i, j)) continue;
                const double xm = 0.5 * (X[i] + X[i + 1]);
                const std::uint32_t a = c.node(xm, Y[j], z[l]), mid = c.node(xm, ym, z[l]), b = c.node(xm, Y[j + 1], z[l]);
                m.members[c.member(a, mid, joistSec, mt, MemberRole::Beam, Vec3::UnitZ(), Part::Joist, deadP * s, liveP * s)].pinned = 1;
                m.members[c.member(mid, b, joistSec, mt, MemberRole::Beam, Vec3::UnitZ(), Part::Joist, deadP * s, liveP * s)].pinned = 2;
            }
            auto midAt = [&](int line) {  // the front's anchor on that x line, else midspan
                for (const Front& f : fronts)
                    if (f.i == line && f.j == j) return f.mid;
                return ym;
            };
            for (const Front& f : fronts) {
                if (f.j != j) continue;
                const double xj = out.bay(f.i, j) ? 0.5 * (X[f.i] + X[f.i + 1]) : 0.5 * (X[f.i - 1] + X[f.i]);
                const std::uint32_t a = c.node(X[f.i], f.mid, z[l]), b = c.node(xj, ym, z[l]);
                m.members[c.member(a, b, tieSec, mt, MemberRole::Brace, Vec3::UnitZ(), Part::Joist)].pinned = 1;
            }
            for (int i = 0; i < nx; ++i) {
                if (!out.bay(i, j)) continue;
                const double xm = 0.5 * (X[i] + X[i + 1]);
                std::vector<std::pair<double, double>> cols;  // x and the midspan node's y of each board edge
                if (!out.bay(i - 1, j)) cols.push_back({X[i], midAt(i)});
                cols.push_back({xm, ym});
                if (!out.bay(i + 1, j)) cols.push_back({X[i + 1], midAt(i + 1)});
                else cols.push_back({0.5 * (X[i + 1] + X[i + 2]), ym});
                for (std::size_t k = 0; k + 1 < cols.size(); ++k) {
                    const auto [xa, ya] = cols[k];
                    const auto [xb, yb] = cols[k + 1];
                    m.panels.push_back({c.node(xa, Y[j], z[l]), c.node(xb, Y[j], z[l]), c.node(xb, yb, z[l]), c.node(xa, ya, z[l])});
                    m.panels.push_back({c.node(xa, ya, z[l]), c.node(xb, yb, z[l]), c.node(xb, Y[j + 1], z[l]), c.node(xa, Y[j + 1], z[l])});
                }
            }
        }
    }
    // Two layers of 7/8 in boards (the walk-up's floor).
    m.panelThickness = 2 * 0.875 * kInch;
    m.panelLift = 0.5 * floorJ.d * kInch + 0.5 * m.panelThickness;
    m.panelMaterial = MaterialKind::Timber;
    m.panelDensity = 500.0;
    m.panelPunch = 2e6;
}

// ---------------------------------------------------------------------------------------------------------------
// Steel portal frames: frames across the short way (local y) about every 6.5 m along x, spans of 30 m at most (internal
// columns between), pitched 6 degrees with fixed bases; eaves beams and ridge purlins between the frames, X bracing in the
// end bays of every run, in the walls and the roof; light sheeting.

void buildPortal(Ctx& c, const Fit& fit) {
    ArchetypeBuilding& out = c.out;
    Model& m = c.m;
    out.gridX = gridLines(fit.Lx, 6.5);
    out.gridY = gridLines(fit.Ly, 1e9);
    for (int n = 2; out.gridY[1] - out.gridY[0] > 30.0; ++n) out.gridY = gridLines(fit.Ly, fit.Ly / n);
    markBays(fit, out);
    const std::vector<double>& X = out.gridX;
    const std::vector<double>& Y = out.gridY;
    const int nx = static_cast<int>(X.size()) - 1, ny = static_cast<int>(Y.size()) - 1;
    const double span = Y[1] - Y[0], rise = 0.5 * span * std::tan(6.0 * kPi / 180.0);
    const double eaves = std::clamp(out.choice.height - rise, 4.0, 15.0);
    out.levels = {0.0, eaves};
    // Roof: sheeting, insulation, purlins and services 0.45 kPa; roof live load 0.96 kPa (ASCE 7 Table 4.3-1); wall
    // sheeting and girts 0.25 kPa.
    const double deadRoof = 0.45e3, liveRoof = 0.96e3, cladding = 0.25e3;
    out.deadLoad = deadRoof;
    out.liveLoad = liveRoof;
    const Material steel = makeSteel(out.choice.year < 1990 ? 248e6 : 345e6);
    const std::uint32_t mat = m.addMaterial(steel);
    auto segment = [&](int i, int j) { return out.bay(i - 1, j) || out.bay(i, j); };  // frame line i spans row j
    auto column = [&](int i, int j) { return segment(i, j - 1) || segment(i, j); };
    auto trib = [&](int i, int j) {  // frame spacing carried by line i over row j
        return (out.bay(i - 1, j) ? 0.5 * (X[i] - X[i - 1]) : 0.0) + (out.bay(i, j) ? 0.5 * (X[i + 1] - X[i]) : 0.0);
    };
    const double wu = c.code.gD * deadRoof + c.code.gL * liveRoof;
    Ladder& columns = c.ladder(7, eaves, [&] { return steelBeamLadder(steel, std::max(eaves, span)); });
    Ladder& rafters = c.ladder(8, span, [&] { return steelBeamLadder(steel, span); });
    for (int i = 0; i <= nx; ++i) {
        for (int j = 0; j <= ny; ++j) {
            if (!column(i, j)) continue;
            double w = 0;
            for (const int r : {j - 1, j})
                if (r >= 0 && r < ny && segment(i, r)) w = std::max(w, trib(i, r));
            const std::uint32_t a = c.node(X[i], Y[j], 0.0), b = c.node(X[i], Y[j], eaves);
            // The knee moment of a fixed-base portal, about w L^2 / 12, to start with.
            c.laddered(columns, wu * w * span * span / 12.0 / c.code.steel, a, b, mat, MemberRole::Column, Vec3::UnitY(), Part::Column,
                       cladding * w);
        }
        for (int j = 0; j < ny; ++j) {
            if (!segment(i, j)) continue;
            const double w = trib(i, j), ym = 0.5 * (Y[j] + Y[j + 1]);
            const std::uint32_t e0 = c.node(X[i], Y[j], eaves), r = c.node(X[i], ym, eaves + rise), e1 = c.node(X[i], Y[j + 1], eaves);
            for (const auto& [a, b] : {std::pair{e0, r}, std::pair{r, e1}})
                c.laddered(rafters, wu * w * span * span / 12.0 / c.code.steel, a, b, mat, MemberRole::Beam, Vec3::UnitZ(), Part::Rafter,
                           deadRoof * w, liveRoof * w);
        }
    }
    // Eaves beams and ridge purlins, pinned between frames; panels; bracing in each run's end bays.
    Ladder& purlins = c.ladder(5, X[1] - X[0], [&] { return steelBeamLadder(steel, 1.2 * (X[1] - X[0])); });
    Ladder& braces = c.ladder(6, X[1] - X[0], [&] { return steelBoxLadder(steel, std::hypot(X[1] - X[0], eaves), 0.4); });
    auto pinnedMember = [&](Ladder& L, std::uint32_t a, std::uint32_t b, MemberRole role, Part part) {
        m.members[c.laddered(L, 0.0, a, b, mat, role, Vec3::UnitZ(), part)].pinned = 3;
    };
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j <= ny; ++j) {
            if (!out.bay(i, j - 1) && !out.bay(i, j)) continue;
            pinnedMember(purlins, c.node(X[i], Y[j], eaves), c.node(X[i + 1], Y[j], eaves), MemberRole::Beam, Part::Purlin);
            const bool endBay = !(out.bay(i - 1, j - 1) || out.bay(i - 1, j)) || !(out.bay(i + 1, j - 1) || out.bay(i + 1, j));
            if (endBay)
                for (int k = 0; k < 2; ++k)
                    pinnedMember(braces, c.node(X[i + k], Y[j], 0.0), c.node(X[i + 1 - k], Y[j], eaves), MemberRole::Brace, Part::Brace);
        }
        for (int j = 0; j < ny; ++j) {
            if (!out.bay(i, j)) continue;
            const double ym = 0.5 * (Y[j] + Y[j + 1]);
            const std::uint32_t e0 = c.node(X[i], Y[j], eaves), e1 = c.node(X[i + 1], Y[j], eaves);
            const std::uint32_t r0 = c.node(X[i], ym, eaves + rise), r1 = c.node(X[i + 1], ym, eaves + rise);
            const std::uint32_t f0 = c.node(X[i], Y[j + 1], eaves), f1 = c.node(X[i + 1], Y[j + 1], eaves);
            pinnedMember(purlins, r0, r1, MemberRole::Beam, Part::Purlin);
            m.panels.push_back({e0, e1, r1, r0});
            m.panels.push_back({r0, r1, f1, f0});
            if (!out.bay(i - 1, j) || !out.bay(i + 1, j)) {
                pinnedMember(braces, e0, r1, MemberRole::Brace, Part::Brace);
                pinnedMember(braces, r0, e1, MemberRole::Brace, Part::Brace);
                pinnedMember(braces, r0, f1, MemberRole::Brace, Part::Brace);
                pinnedMember(braces, f0, r1, MemberRole::Brace, Part::Brace);
            }
        }
    }
    // Profiled steel sheeting with insulation: about 15 kg/m^2 drawn 60 mm thick; a falling member goes through it
    // easily (an estimate).
    m.panelThickness = 0.06;
    m.panelDensity = 250.0;
    m.panelMaterial = MaterialKind::Steel;
    m.panelStrength = steel.fy;
    m.panelPunch = 0.5e6;
    m.panelLift = 0.0;

    // Wind: the walls at 0.8 windward and 0.5 leeward of q at the roof, half of each wall's height to the eaves of its
    // frame's outer columns; the roof lifted at 0.7 q (ASCE 7 Figure 27.3-1 for low slopes, an average over it), gust
    // factor 0.85.
    const double q = velocityPressure(c.opt.windSpeed, eaves + rise), G = 0.85;
    c.wind.assign(4, {});
    for (int d = 0; d < 4; ++d) {
        std::vector<NodalLoad>& w = c.wind[d];
        if (d >= 2) {  // across the frames
            const Vec3 dir(0, d == 2 ? 1 : -1, 0);
            for (int i = 0; i <= nx; ++i) {
                int lo = -1, hi = -1;
                double width = 0;
                for (int j = 0; j <= ny; ++j)
                    if (column(i, j)) hi = j, lo = lo < 0 ? j : lo;
                for (int j = 0; j < ny; ++j) width = std::max(width, trib(i, j));
                if (lo < 0) continue;
                const double f = G * q * width * 0.5 * eaves;
                w.push_back({c.node(X[i], Y[d == 2 ? lo : hi], eaves), dir * (0.8 * f), Vec3::Zero()});
                w.push_back({c.node(X[i], Y[d == 2 ? hi : lo], eaves), dir * (0.5 * f), Vec3::Zero()});
            }
        } else {  // along: on the end frames' columns
            const Vec3 dir(d == 0 ? 1 : -1, 0, 0);
            for (int j = 0; j <= ny; ++j) {
                int lo = -1, hi = -1;
                for (int i = 0; i <= nx; ++i)
                    if (column(i, j)) hi = i, lo = lo < 0 ? i : lo;
                if (lo < 0) continue;
                const double width = 0.5 * ((j > 0 ? Y[j] - Y[j - 1] : 0.0) + (j < ny ? Y[j + 1] - Y[j] : 0.0));
                const double f = G * q * width * 0.5 * eaves;
                w.push_back({c.node(X[d == 0 ? lo : hi], Y[j], eaves), dir * (0.8 * f), Vec3::Zero()});
                w.push_back({c.node(X[d == 0 ? hi : lo], Y[j], eaves), dir * (0.5 * f), Vec3::Zero()});
            }
        }
        for (const auto& p : m.panels) {
            const Vec3 a = m.nodes[p[0]].pos, b = m.nodes[p[1]].pos, e = m.nodes[p[3]].pos;
            const double area = (b - a).norm() * (e - a).norm();
            for (const std::uint32_t n : p) w.push_back({n, Vec3(0, 0, G * q * 0.7 * area / 4.0), Vec3::Zero()});
        }
    }
    design(c);
    c.groups.clear();
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------

ArchetypeBuilding designArchetype(const map::BuildingRecord& record, const ArchetypeOptions& opt) {
    ArchetypeBuilding out;
    out.choice = classifyBuilding(record);
    if (opt.forceArchetype >= 0 && opt.forceArchetype <= static_cast<int>(Archetype::SteelPortal))
        out.choice.archetype = static_cast<Archetype>(opt.forceArchetype);
    ArchetypeChoice& ch = out.choice;
    Ctx c(record, opt, out);
    const Fit fit = fitFrame(record, out);
    const int year = ch.year;
    const double fyBar = year < 1960 ? 276e6 : 420e6;  // intermediate grade (40 ksi) bars before the 1960s, grade 60 since
    if (fit.Lx >= 3.0 && fit.Ly >= 3.0) switch (ch.archetype) {
        case Archetype::BrickJoist:
            c.code.name = "1901 New York building code (wall thickness, safe joist loads)";
            buildBrick(c, fit);
            break;
        case Archetype::SteelPortal:
            ch.floors = 1;
            c.code = steelCode(year);
            buildPortal(c, fit);
            break;
        default: {
            FrameSpec fs;
            const int F = std::max(1, ch.floors);
            const bool office = ch.use == BuildingUse::Office || ch.archetype == Archetype::SteelCoreOffice;
            // Office floors 2.4 kPa (50 psf), homes and hotels 1.92 kPa (40 psf): ASCE 7 Table 4.3-1.
            fs.liveFloor = office ? 2.4e3 : 1.92e3;
            double target = 9.0, targetX = 0, targetY = 0;
            switch (ch.archetype) {
                case Archetype::RivetedSteel:
                    // ASTM A9 / A7 steel (33 ksi); cinder-concrete arches or slabs between the beams, terracotta
                    // fireproofing, hollow-tile partitions; brick and terracotta walls carried on the edge beams.
                    c.code = steelCode(year);
                    fs.steel = makeSteel(228e6);
                    fs.deadFloor = 4.8e3, fs.deadRoof = 3.5e3, fs.facade = 4.0e3;
                    target = 6.0;
                    setLevels(out, F, ch.height, office ? 1.25 : 1.1, 2.9, 5.0);
                    break;
                case Archetype::SteelCoreOffice:
                    // A36 before 1990, A992 after; a composite deck (130 mm on metal deck), finishes, ceilings, services and
                    // partitions; a curtain wall; a concrete core from six storeys.
                    c.code = steelCode(year);
                    fs.steel = makeSteel(year < 1990 ? 248e6 : 345e6);
                    fs.deadFloor = 4.0e3, fs.deadRoof = 3.5e3, fs.facade = 0.6e3;
                    fs.slab = 0.13;
                    fs.core = F >= 6;
                    fs.wallConcrete = makeConcrete(year < 1970 ? 28e6 : 35e6, fyBar);
                    setLevels(out, F, ch.height, 1.25, 3.3, 5.0);
                    break;
                case Archetype::Supertall:
                    // A core and columns of high-strength concrete (70 MPa); composite steel floors spanning from the core
                    // to the perimeter; outrigger and belt trusses at mid-height and the top (thirds on very tall ones).
                    c.code = steelCode(std::max(year, 1990));
                    fs.steel = makeSteel(345e6);
                    fs.deadFloor = 4.3e3, fs.deadRoof = 4.5e3, fs.facade = 0.7e3;
                    fs.core = true;
                    fs.coreShare = 0.25;
                    fs.perimeterColumns = true;
                    fs.balancedColumns = true;
                    // The wind goes to the core, the outriggers and the belts; the floors only hang on the columns.
                    fs.simpleBeams = true;
                    fs.concrete = makeConcrete(70e6, 420e6);
                    fs.wallConcrete = makeConcrete(70e6, 420e6);
                    fs.maxColumn = 3.0;
                    // Four bays across where they stay 6-9 m: a core of two by two, half the floor's width and a quarter of
                    // its area, as supertalls' cores are; the floors span 6-9 m from it to the perimeter.
                    targetX = std::clamp(fit.Lx / 4.0, 6.0, 9.0), targetY = std::clamp(fit.Ly / 4.0, 6.0, 9.0);
                    // Outriggers about every 17 storeys, spread evenly up the height (the core's moment is cut most by
                    // outriggers at k / (n + 1) of it, not at the roof).
                    {
                        const int n = std::max(1, static_cast<int>(std::lround(F / 17.0)));
                        for (int k = 1; k <= n; ++k) fs.outriggers.push_back(static_cast<int>(std::lround(double(F) * k / (n + 1))));
                    }
                    setLevels(out, F, ch.height, 1.25, 3.4, 5.0);
                    break;
                default:
                    // A flat plate of normal-weight concrete (21 MPa before 1971, 28 MPa to 2000, 35 MPa since; 14 MPa more
                    // in taller ones), finishes and light partitions 1.5 kPa, a masonry or panel front; a core of shear
                    // walls from twelve storeys.
                    c.code = concreteCode(year);
                    fs.concreteFloors = true;
                    {
                        const double fc = year < 1971 ? 21e6 : year < 2001 ? 28e6 : 35e6;
                        fs.concrete = makeConcrete(F > 15 ? fc + 14e6 : fc, fyBar);
                        fs.wallConcrete = fs.concrete;
                    }
                    fs.deadFloor = 1.5e3, fs.deadRoof = 2.0e3, fs.facade = 2.1e3;
                    fs.core = F >= 12;
                    fs.maxColumn = 1.5;
                    target = 6.5;
                    setLevels(out, F, ch.height, 1.0, 2.7, 4.5);
                    break;
            }
            out.gridX = gridLines(fit.Lx, targetX > 0 ? targetX : target);
            out.gridY = gridLines(fit.Ly, targetY > 0 ? targetY : target);
            markBays(fit, out);
            buildFrame(c, fs);
            break;
        }
    }
    out.code = c.code.name;
    if (out.model.members.empty()) {
        out.summary = "nothing built: the footprint is too small";
        return out;
    }
    if (ch.archetype == Archetype::BrickJoist) {
        // Sized by the 1901 code's rules; checked under its full loads.
        setLoads(c, 1.0, 1.0, -1, 0.0);
        const SolveResult r = solveStatic(out.model);
        if (!r.ok) c.error = r.error;
        for (const MemberResult& mr : r.members) out.designUtilisation = std::max(out.designUtilisation, mr.utilisation);
        out.passes = 1;
    }
    // The game's loads: dead and a share of the live load, no wind.
    setLoads(c, 1.0, opt.liveFraction, -1, 0.0);
    {
        const SolveResult r = solveStatic(out.model);
        if (!r.ok && c.error.empty()) c.error = r.error;
        for (const MemberResult& mr : r.members) out.serviceUtilisation = std::max(out.serviceUtilisation, mr.utilisation);
    }
    char buf[512];
    const int nx = static_cast<int>(out.gridX.size()) - 1, ny = static_cast<int>(out.gridY.size()) - 1;
    std::snprintf(buf, sizeof buf, "%s, %d, %d storeys (%.1f m), %dx%d grid of %.1f x %.1f m, %zu members; %s: design %.2f, service %.2f",
                  toString(ch.archetype), ch.year, ch.floors, out.levels.back(), nx, ny, out.gridX[1] - out.gridX[0],
                  out.gridY[1] - out.gridY[0], out.model.members.size(), out.code.c_str(), out.designUtilisation, out.serviceUtilisation);
    out.summary = buf;
    if (!c.error.empty()) out.summary += "; analysis failed: " + c.error;
    return out;
}

}  // namespace dc::structure

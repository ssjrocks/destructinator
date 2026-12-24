// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Archetype structures for map buildings (DESIGN.md section 3.3, docs/archetypes.md): each era's structural system
// designed for its loads stands under them in the static solver and comes to rest in the dynamic one, and real Midtown
// footprints get grids and members of the size such buildings have.
#include "TestHarness.h"

#include "Structure/ArchetypeDesigner.h"
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"

#include <chrono>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dc::structure;
using dc::map::BuildingRecord;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Part = ArchetypeBuilding::Part;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFt = 0.3048;

// A rectangular footprint w by d, turned like Manhattan's street grid (29 degrees off true east-west), somewhere on the map.
BuildingRecord record(double w, double d, int floors, double height, int year, const char* bldgClass, double angle = 29.0) {
    BuildingRecord r;
    const double a = angle * kPi / 180.0, c = std::cos(a), s = std::sin(a);
    const Vector2d o(812.0, -1460.0);
    for (const Vector2d& p : {Vector2d(0, 0), Vector2d(w, 0), Vector2d(w, d), Vector2d(0, d)})
        r.outer.push_back(o + Vector2d(c * p.x() - s * p.y(), s * p.x() + c * p.y()));
    r.floors = floors;
    r.height = height;
    r.yearBuilt = year;
    r.bldgClass = bldgClass;
    r.groundZ = 11.5;
    return r;
}

double totalGravityLoad(const Model& m) {
    double w = 0;
    for (const Member& mem : m.members) {
        const double L = (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm();
        w += (m.sections[mem.section].massPerLength * mem.remaining * 9.81 - mem.lineLoad.z()) * L;
    }
    return w;
}

// The ground's upward push on the building: every member standing on a fixed node, its end force turned into the
// global frame (the solver's local axes: x along the member, y the up hint square to it).
double baseReaction(const Model& m, const SolveResult& r, int& upsideDown) {
    double sum = 0;
    upsideDown = 0;
    for (std::size_t i = 0; i < m.members.size(); ++i) {
        const Member& mem = m.members[i];
        if (m.nodes[mem.n1].fixed) ++upsideDown;
        if (!m.nodes[mem.n0].fixed) continue;
        const Vector3d x = (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).normalized();
        const Vector3d y = (mem.upHint - mem.upHint.dot(x) * x).normalized(), z = x.cross(y);
        sum += (r.members[i].end0[0] * x + r.members[i].end0[1] * y + r.members[i].end0[2] * z).z();
    }
    return sum;
}

// The largest section dimension (`depth` or `width`) among a part's members, optionally only those standing on the ground.
double largest(const ArchetypeBuilding& b, Part part, bool depth, bool groundOnly = false) {
    double v = 0;
    for (std::size_t i = 0; i < b.model.members.size(); ++i) {
        const Member& mem = b.model.members[i];
        if (b.parts[i] != part || (groundOnly && !b.model.nodes[mem.n0].fixed)) continue;
        const Section& s = b.model.sections[mem.section];
        v = std::max(v, depth ? s.depth : s.width);
    }
    return v;
}

struct Case {
    const char* name;
    BuildingRecord rec;
    Archetype expect;
};

// One building of each archetype, of a size that keeps the dynamic test short.
std::vector<Case> archetypeCases() {
    BuildingRecord walkup = record(18.29, 7.62, 5, 17.0, 1895, "C4");  // 60 x 25 ft, five storeys
    walkup.partyWall = {1, 0, 1, 0};
    return {
        {"walk-up", walkup, Archetype::BrickJoist},
        {"riveted office", record(30.0, 24.0, 12, 48.0, 1925, "O4"), Archetype::RivetedSteel},
        {"steel office", record(45.0, 36.0, 20, 78.0, 1970, "O4"), Archetype::SteelCoreOffice},
        {"supertall", record(36.0, 36.0, 56, 230.0, 2010, "O4"), Archetype::Supertall},
        {"flat slab", record(32.5, 19.5, 14, 40.0, 1975, "D4"), Archetype::FlatSlab},
        {"warehouse", record(39.0, 25.0, 1, 8.0, 1980, "E1"), Archetype::SteelPortal},
    };
}

}  // namespace

TEST(archetypes_are_chosen_by_era_use_and_height) {
    auto pick = [](int floors, double height, int year, const char* cls, const char* osm = "") {
        BuildingRecord r = record(20, 20, floors, height, year, cls);
        r.osmBuilding = osm;
        return classifyBuilding(r);
    };
    CHECK(pick(5, 17, 1885, "C4").archetype == Archetype::BrickJoist);       // a tenement
    CHECK(pick(6, 20, 1925, "C1").archetype == Archetype::BrickJoist);       // a late walk-up
    CHECK(pick(7, 26, 1925, "C1").archetype == Archetype::RivetedSteel);     // a fireproof elevator building
    CHECK(pick(4, 16, 1895, "O1").archetype == Archetype::BrickJoist);       // a loft
    CHECK(pick(30, 120, 1931, "O4").archetype == Archetype::RivetedSteel);   // a skyscraper of the twenties
    CHECK(pick(40, 160, 1972, "O4").archetype == Archetype::SteelCoreOffice);
    CHECK(pick(85, 426, 2015, "R4").archetype == Archetype::Supertall);
    CHECK(pick(20, 60, 1975, "D4").archetype == Archetype::FlatSlab);
    CHECK(pick(1, 9, 1960, "E1").archetype == Archetype::SteelPortal);
    CHECK(pick(0, 0, 1990, "", "warehouse").archetype == Archetype::SteelPortal);
    // Gaps filled: storeys from the height, the height from the storeys, a year from the size.
    const ArchetypeChoice g = pick(0, 38, 1960, "D4");
    CHECK(g.floors == 13 && g.guessedFloors && !g.guessedHeight);
    const ArchetypeChoice h = pick(12, 0, 0, "O4");
    CHECK_NEAR(h.height, 45.6, 1e-9);
    CHECK(h.guessedHeight && h.guessedYear && h.year == 1965 && h.archetype == Archetype::SteelCoreOffice);
    // A nave 30 m high is five storeys of 6 m, not one.
    CHECK(pick(1, 30, 1880, "M1").floors == 5);
}

TEST(a_footprint_is_fitted_to_its_smallest_rectangle) {
    // Seagram's tower, 42.3 x 25.4 m, turned with the street grid: the frame's x runs along the long side, its corner at
    // the origin, and the map transform takes the local corners back onto the footprint's.
    const BuildingRecord r = record(42.3, 25.4, 38, 157, 1958, "O4");
    const ArchetypeBuilding b = designArchetype(r, [] { ArchetypeOptions o; o.designPasses = 0; o.wind = false; return o; }());
    CHECK_NEAR(b.gridX.back(), 42.3, 1e-6);
    CHECK_NEAR(b.gridY.back(), 25.4, 1e-6);
    CHECK_NEAR(b.footprintArea, 42.3 * 25.4, 1e-6);
    CHECK_NEAR(std::remainder(b.yaw - 29.0 * kPi / 180.0, kPi), 0.0, 1e-9);
    double worst = 0;
    for (const Vector2d& corner : {Vector2d(0, 0), Vector2d(42.3, 0), Vector2d(42.3, 25.4), Vector2d(0, 25.4)}) {
        const Vector3d p = b.toMap(Vector3d(corner.x(), corner.y(), 0));
        double nearest = 1e9;
        for (const Vector2d& q : r.outer) nearest = std::min(nearest, (q - p.head<2>()).norm());
        worst = std::max(worst, nearest);
        CHECK_NEAR(p.z(), 11.5, 1e-9);
        CHECK((b.toLocal(p) - Vector3d(corner.x(), corner.y(), 0)).norm() < 1e-9);
    }
    CHECK(worst < 1e-9);
    // An L: the bays outside it are left out.
    BuildingRecord l;
    for (const Vector2d& p : {Vector2d(0, 0), Vector2d(36, 0), Vector2d(36, 18), Vector2d(18, 18), Vector2d(18, 36), Vector2d(0, 36)})
        l.outer.push_back(p);
    l.floors = 6;
    l.yearBuilt = 1975;
    l.bldgClass = "D4";
    const ArchetypeBuilding lb = designArchetype(l);
    int bays = 0;
    for (const auto v : lb.bays) bays += v;
    std::printf("    L: %s\n", lb.summary.c_str());
    CHECK(bays == 27 && lb.floorArea > 0.74 * 36 * 36 && lb.floorArea < 0.76 * 36 * 36);
    CHECK(lb.designUtilisation > 0.3 && lb.designUtilisation <= 1.0 && lb.serviceUtilisation < 1.0);
}

TEST(every_archetype_stands_under_its_design_loads) {
    // Each one designed for its era's code stands under every combination of it (utilisation within phi) and under the
    // game's loads, every member held, the ground carrying exactly its weight.
    for (const Case& k : archetypeCases()) {
        const auto t0 = std::chrono::steady_clock::now();
        const ArchetypeBuilding b = designArchetype(k.rec);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::printf("    %s (%.0f ms, %d passes): %s\n", k.name, ms, b.passes, b.summary.c_str());
        CHECK(b.choice.archetype == k.expect);
        CHECK(!b.model.members.empty() && b.parts.size() == b.model.members.size());
        CHECK(b.designUtilisation > 0.3 && b.designUtilisation <= 1.0);
        CHECK(b.serviceUtilisation > 0.05 && b.serviceUtilisation < 1.0);
        const SolveResult r = solveStatic(b.model);
        CHECK(r.ok && r.fallingMembers.empty());
        int upsideDown = 0;
        CHECK_REL(baseReaction(b.model, r, upsideDown), totalGravityLoad(b.model), 1e-6);
        CHECK(upsideDown == 0);
    }
}

TEST(every_archetype_comes_to_rest_in_the_dynamic_solver) {
    // Started from its static state under the game's loads, each one stays as it is: nothing breaks, nothing falls,
    // and it comes to rest.
    for (const Case& k : archetypeCases()) {
        const ArchetypeBuilding b = designArchetype(k.rec);
        const SolveResult st = solveStatic(b.model);
        CHECK(st.ok);
        DynamicSettings ds;
        ds.groundZ = 0;
        ds.detachLoosePieces = true;
        DynamicFrame f(b.model, ds);
        f.startFromStatic(st);
        const auto t0 = std::chrono::steady_clock::now();
        double t = 0;
        while (t < 5.0 && !(t >= 1.0 && f.atRest())) {
            f.advance(0.5), t += 0.5;
            if (std::getenv("DC_ARCHETYPE_DEBUG")) {
                double v = 0;
                std::uint32_t at = 0;
                for (std::uint32_t n = 0; n < f.nodeCount(); ++n)
                    if (f.velocity(n).norm() > v) v = f.velocity(n).norm(), at = n;
                std::printf("      t %.1f: fastest %.4f m/s at node %u (%.1f %.1f %.1f)\n", t, v, at, b.model.nodes[at].pos.x(),
                            b.model.nodes[at].pos.y(), b.model.nodes[at].pos.z());
            }
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const std::vector<DynamicEvent> events = f.takeEvents();
        double fastest = 0;
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n) fastest = std::max(fastest, f.velocity(n).norm());
        std::printf("    %s: %zu members, step %.3f ms, %.1f s simulated in %.0f ms, %zu events, fastest node %.4f m/s\n", k.name,
                    b.model.members.size(), 1e3 * f.stableStep(), t, ms, events.size(), fastest);
        if (!events.empty())
            std::printf("      first: member %u (part %d) kind %d at %.3f s\n", events[0].member, static_cast<int>(b.parts[events[0].member]),
                        static_cast<int>(events[0].kind), events[0].time);
        CHECK(events.empty());
        CHECK(f.atRest());
        CHECK(fastest < 0.05);
    }
}

TEST(midtown_footprints_get_sensible_grids_and_members) {
    // Outlines from the buildings' published plan sizes, not survey data.
    // Seagram Building (1958): a tower 5 x 3 bays of 27 ft 9 in, 38 storeys, 157 m.
    {
        const ArchetypeBuilding b = designArchetype(record(42.3, 25.4, 38, 157, 1958, "O4"));
        std::printf("    Seagram: %s\n", b.summary.c_str());
        std::printf("      columns %.2f m, beams %.2f m deep, core %d-%d x %d-%d, walls %.2f m\n", largest(b, Part::Column, true, true),
                    largest(b, Part::Beam, true), b.coreI0, b.coreI1, b.coreJ0, b.coreJ1, largest(b, Part::CoreWall, false, true));
        CHECK(b.choice.archetype == Archetype::SteelCoreOffice);
        CHECK(b.gridX.size() == 6 && b.gridY.size() == 4);
        CHECK_NEAR(b.gridX[1], 27.75 * kFt, 0.01);
        CHECK(b.coreJ0 == 1 && b.coreJ1 == 2 && b.coreI1 > b.coreI0);
        CHECK(largest(b, Part::Column, true, true) >= 0.4 && largest(b, Part::Column, true, true) <= 1.2);
        CHECK(largest(b, Part::Beam, true) >= 0.3 && largest(b, Part::Beam, true) <= 1.2);
        CHECK(largest(b, Part::CoreWall, false, true) >= 0.25 && largest(b, Part::CoreWall, false, true) <= 1.2);
        CHECK(b.designUtilisation > 0.3 && b.designUtilisation <= 1.0);
    }
    // Lever House (1952): a slab about 53 by 18 m, 24 storeys, 94 m; two bays deep, too shallow for a core.
    {
        const ArchetypeBuilding b = designArchetype(record(53.3, 18.3, 24, 94, 1952, "O4"));
        std::printf("    Lever House: %s\n", b.summary.c_str());
        CHECK(b.choice.archetype == Archetype::SteelCoreOffice);
        CHECK(b.gridX.size() == 7 && b.gridY.size() == 3 && b.coreI1 == 0);
        CHECK(b.designUtilisation > 0.3 && b.designUtilisation <= 1.0);
    }
    // 432 Park Avenue (2015): 28.5 m square, 85 storeys, 426 m. (Its own core is about 9 m square inside a perimeter tube;
    // the archetype's is half the floor's width, with outriggers about every 17 storeys.)
    {
        const ArchetypeBuilding b = designArchetype(record(28.5, 28.5, 85, 426, 2015, "R4"));
        std::printf("    432 Park: %s\n", b.summary.c_str());
        std::printf("      columns %.2f m, core walls %.2f m, outriggers at", largest(b, Part::Column, true, true),
                    largest(b, Part::CoreWall, false, true));
        for (const int l : b.outriggerLevels) std::printf(" %d", l);
        std::printf("\n");
        CHECK(b.choice.archetype == Archetype::Supertall);
        CHECK(b.gridX.size() == 5 && b.gridY.size() == 5 && b.coreI0 == 1 && b.coreI1 == 3 && b.coreJ0 == 1 && b.coreJ1 == 3);
        CHECK(b.outriggerLevels.size() == 5);
        CHECK(largest(b, Part::Column, true, true) >= 1.0 && largest(b, Part::Column, true, true) <= 3.0);
        CHECK(largest(b, Part::CoreWall, false, true) >= 0.5 && largest(b, Part::CoreWall, false, true) <= 2.0);
        CHECK(b.designUtilisation > 0.3 && b.designUtilisation <= 1.0);
    }
    // A walk-up on a 25 by 100 ft lot (80 ft deep), five storeys, 1890, party walls both sides: 16 strips, joists across.
    {
        BuildingRecord r = record(24.38, 7.62, 5, 17.0, 1890, "C4");
        r.partyWall = {1, 0, 1, 0};
        const ArchetypeBuilding b = designArchetype(r);
        std::printf("    walk-up: %s; walls %.0f in, joists %.0f in deep\n", b.summary.c_str(), largest(b, Part::Facade, false, true) / 0.0254,
                    largest(b, Part::Joist, true) / 0.0254);
        CHECK(b.choice.archetype == Archetype::BrickJoist);
        CHECK(b.gridX.size() == 17 && b.gridY.size() == 2);
        CHECK(largest(b, Part::Facade, false, true) >= 12 * 0.0254 - 1e-9 && largest(b, Part::Facade, false, true) <= 20 * 0.0254);
        CHECK(largest(b, Part::Joist, true) >= 8 * 0.0254 && largest(b, Part::Joist, true) <= 14 * 0.0254 + 1e-9);
    }
    // A west-side warehouse, 80 by 40 m, one storey of 9 m: two 20 m spans of portal frames 6.7 m apart.
    {
        const ArchetypeBuilding b = designArchetype(record(80, 40, 1, 9, 1965, "E1"));
        std::printf("    warehouse: %s; rafters %.2f m deep, columns %.2f m\n", b.summary.c_str(), largest(b, Part::Rafter, true),
                    largest(b, Part::Column, true));
        CHECK(b.choice.archetype == Archetype::SteelPortal);
        CHECK(b.gridX.size() == 13 && b.gridY.size() == 3);
        CHECK(largest(b, Part::Rafter, true) >= 0.3 && largest(b, Part::Rafter, true) <= 1.2);
        CHECK(b.designUtilisation > 0.3 && b.designUtilisation <= 1.0);
    }
}

TEST(a_city_building_stands_inside_its_outline) {
    // ArchetypeOptions::insetEdge: the outer columns and walls stand back from the footprint's outline by about half
    // their size and the cladding, by the same on every side, and the building still stands under its loads; layoutOnly
    // gives the same grid, bays and storeys without a design.
    for (const Case& k : archetypeCases()) {
        ArchetypeOptions o;
        o.insetEdge = true;
        if (k.expect == Archetype::Supertall) o.designPasses = 1;  // (its grid is what's checked)
        const ArchetypeBuilding b = designArchetype(k.rec, o);
        o.layoutOnly = true;
        const ArchetypeBuilding l = designArchetype(k.rec, o);
        const ArchetypeBuilding flush = designArchetype(k.rec, [] { ArchetypeOptions p; p.layoutOnly = true; return p; }());
        std::printf("    %s: outer lines %.2f m in\n", k.name, b.inset);
        CHECK(b.inset > 0.15 && b.inset < 1.4 && flush.inset == 0.0);
        CHECK_NEAR(b.gridX.front(), b.inset, 1e-9);
        CHECK_NEAR(b.gridX.back(), flush.gridX.back() - b.inset, 1e-9);
        CHECK_NEAR(b.gridY.front(), b.inset, 1e-9);
        CHECK_NEAR(b.gridY.back(), flush.gridY.back() - b.inset, 1e-9);
        CHECK(l.model.members.empty() && l.gridX == b.gridX && l.gridY == b.gridY && l.bays == b.bays && l.levels == b.levels);
        CHECK(l.seed == b.seed && l.choice.archetype == b.choice.archetype);
        if (o.designPasses == 1) continue;
        CHECK(!b.model.members.empty() && b.designUtilisation > 0.3 && b.designUtilisation <= 1.0 && b.serviceUtilisation < 1.0);
        // Nothing of it stands outside: half a column (or wall) out from the outer lines at most reaches the outline.
        double out = 0;
        for (std::size_t i = 0; i < b.model.members.size(); ++i) {
            const Member& m = b.model.members[i];
            if (b.parts[i] != Part::Column && b.parts[i] != Part::Facade) continue;
            const Section& s = b.model.sections[m.section];
            const Vector3d& p = b.model.nodes[m.n0].pos;
            const double half = 0.5 * (b.parts[i] == Part::Column ? std::max(s.depth, s.width) : s.width);
            out = std::max({out, half - p.x(), half - p.y(), p.x() + half - flush.gridX.back(), p.y() + half - flush.gridY.back()});
        }
        std::printf("      its columns or walls reach %.2f m past the outline\n", out);
        CHECK(out < 0.15);
    }
}

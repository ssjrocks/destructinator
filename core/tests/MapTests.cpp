// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// Map files (docs/maps.md): the reader, and the Bryant Park map built by tools/map/build_map.py.
#include "TestHarness.h"

#include "Map/MapFile.h"

#include <cmath>
#include <cstdio>
#include <string>

using namespace dc::map;

namespace {

double signedArea(const std::vector<Eigen::Vector2d>& r) {
    double a = 0;
    for (size_t i = 0; i < r.size(); ++i) {
        const Eigen::Vector2d& p = r[i];
        const Eigen::Vector2d& q = r[(i + 1) % r.size()];
        a += p.x() * q.y() - q.x() * p.y();
    }
    return 0.5 * a;
}

std::string mapPath(const char* id) {
    std::string here = __FILE__;  // .../core/tests/MapTests.cpp
    return here.substr(0, here.rfind("/core/tests/")) + "/maps/" + id + ".dcmap";
}

}  // namespace

TEST(terrain_heights_are_bilinear_between_samples_and_clamped_at_the_edge) {
    Terrain t;
    t.nx = 2;
    t.ny = 2;
    t.x0 = 10;
    t.y0 = 20;
    t.spacing = 4;
    t.zBase = 5;
    t.heightCm = {0, 400, 200, 600};  // (0,0) 5 m, (1,0) 9 m, (0,1) 7 m, (1,1) 11 m
    CHECK_NEAR(t.height(10, 20), 5.0, 1e-9);
    CHECK_NEAR(t.height(12, 22), 8.0, 1e-9);
    CHECK_NEAR(t.height(14, 20), 9.0, 1e-4);
    CHECK_NEAR(t.height(-100, 20), 5.0, 1e-9);
}

TEST(the_bryant_park_map_reads_whole_with_its_polygons_wound_as_documented) {
    MapFile m;
    std::string err;
    const std::string path = mapPath("bryant-park");
    if (std::FILE* f = std::fopen(path.c_str(), "rb")) {
        std::fclose(f);
    } else {
        std::printf("  (no %s: run tools/map/build_map.py bryant-park)\n", path.c_str());
        return;
    }
    CHECK(readMapFile(path, m, &err));
    CHECK(err.empty());
    CHECK(m.header.find("OpenStreetMap") != std::string::npos);
    CHECK(m.buildings.size() > 200);
    CHECK(m.terrain.nx > 100 && m.terrain.heightCm.size() == size_t(m.terrain.nx) * m.terrain.ny);
    int badWinding = 0, badParty = 0, tall = 0, badGround = 0;
    for (const BuildingRecord& b : m.buildings) {
        if (signedArea(b.outer) <= 0) ++badWinding;
        for (const auto& h : b.holes)
            if (signedArea(h) >= 0) ++badWinding;
        if (b.partyWall.size() != b.outer.size()) ++badParty;
        if (b.height > 150) ++tall;
        CHECK(b.height >= 0 && b.height < 600);
        // groundZ is the lowest elevation under the ring (1 m data); the 2 m terrain grid is within half a metre of it.
        for (const auto& p : b.outer)
            if (m.terrain.height(p.x(), p.y()) < b.groundZ - 0.5) ++badGround;
    }
    CHECK(badWinding == 0);
    CHECK(badParty == 0);
    CHECK(badGround == 0);
    CHECK(tall >= 3);  // the Bank of America Tower, 4 Times Square, the Grace Building...
    for (const BuildingPart& p : m.parts) CHECK(p.height > p.minHeight && signedArea(p.shape.outer) > 0);
    for (const Area& a : m.areas) CHECK(a.kind >= Roadbed && a.kind <= Parking && signedArea(a.shape.outer) > 0);
    int cars = 0, trees = 0;
    for (const Prop& p : m.props) {
        CHECK(p.kind >= Tree && p.kind <= Sign);
        cars += p.kind == ParkedCar;
        trees += p.kind == Tree;
    }
    CHECK(cars > 50 && trees > 100);
    std::printf("  %zu buildings, %zu parts, %zu areas, %zu lines, %zu props\n", m.buildings.size(), m.parts.size(),
                m.areas.size(), m.lines.size(), m.props.size());
}

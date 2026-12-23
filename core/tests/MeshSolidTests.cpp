// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Ground made of triangles (DebrisWorld::addMeshSolid): a city's streets. What falls on it stays on it, slides over the
// seams between its triangles as over a flat box, and goes when it goes.
#include "TestHarness.h"

#include "Physics/DebrisWorld.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <random>

using namespace dc::physics;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace {

struct Mesh {
    std::vector<Vector3f> v;
    std::vector<std::uint32_t> i;
};

// A square of n x n cells of `cell` metres about (cx, cy), two triangles each, facing up, at the heights given.
template <class Height>
Mesh grid(int n, double cell, double cx, double cy, Height height) {
    Mesh m;
    for (int y = 0; y <= n; ++y)
        for (int x = 0; x <= n; ++x) {
            const double px = cx + (x - 0.5 * n) * cell, py = cy + (y - 0.5 * n) * cell;
            m.v.push_back(Vector3f(float(px), float(py), float(height(px, py))));
        }
    const auto at = [&](int x, int y) { return std::uint32_t(y * (n + 1) + x); };
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x)
            for (const std::uint32_t k : {at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y), at(x + 1, y + 1), at(x, y + 1)})
                m.i.push_back(k);
    return m;
}

DebrisSettings settings() {
    DebrisSettings s;
    s.threads = 4;
    s.maxPieces = 1024;
    s.maxSolids = 64;
    return s;
}

void run(DebrisWorld& w, double seconds) {
    for (int i = 0; i < int(std::lround(seconds * 60)); ++i) w.advance(1.0 / 60.0);
}

}  // namespace

// 600 pieces from thin plates to column lengths, spinning, falling onto rolling ground 700 m from the origin at up to
// 45 m/s (a fall from 100 m): none goes through it, and they come to rest.
TEST(MeshGroundHoldsFastDebris) {
    const auto hill = [](double x, double y) { return 0.8 * std::sin(0.31 * (x - 700)) * std::cos(0.23 * y) + 0.02 * (x - 700); };
    const Mesh m = grid(200, 2.0, 700, 0, hill);
    DebrisWorld w(settings());
    const std::uint32_t id = w.addMeshSolid(m.v, m.i);
    CHECK(id != UINT32_MAX);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(0, 1);
    const Vector3d halves[] = {{0.6, 0.4, 0.006}, {0.3, 0.15, 0.01}, {1.5, 0.2, 0.2}, {0.1, 0.1, 0.1}, {1.0, 0.8, 0.1}, {0.05, 0.03, 0.02}};
    int made = 0;
    for (int k = 0; k < 600; ++k) {
        const double x = 700 + 80 * (u(rng) - 0.5), y = 80 * (u(rng) - 0.5);
        const Vector3d h = halves[k % 6];
        const Quaterniond q(Eigen::AngleAxisd(6.28 * u(rng), Vector3d(u(rng), u(rng), 0.1 + u(rng)).normalized()));
        const Vector3d fall(6 * (u(rng) - 0.5), 6 * (u(rng) - 0.5), -10 - 35 * u(rng));
        const Vector3d spin(10 * (u(rng) - 0.5), 10 * (u(rng) - 0.5), 10 * (u(rng) - 0.5));
        made += w.addPiece(Vector3d(x, y, 6 + 60 * u(rng)), q, h, 8 * h.prod() * 2400, fall, spin) != UINT32_MAX;
    }
    CHECK(made == 600);
    run(w, 12);
    int below = 0, off = 0;
    double deepest = 0;
    for (std::uint32_t s = 0; s < w.slotCount(); ++s) {
        if (!w.hasPiece(s)) continue;
        const Vector3d p = w.pose(s).p.cast<double>();
        if (std::abs(p.x() - 700) > 199 || std::abs(p.y()) > 199) {
            ++off;
            continue;
        }
        const double under = hill(p.x(), p.y()) - p.z();
        deepest = std::max(deepest, under);
        below += under > 0.06;  // (0.04: a 2 m triangle's chord under the hill)
    }
    std::printf("    600 pieces: %d below the ground (deepest centre %.3f m), %d off its edge, %u still in the world, %u moving\n", below,
                deepest, off, unsigned(w.pieceCount()), unsigned(w.activePieces()));
    CHECK(below == 0);
    CHECK(w.pieceCount() == 600);
    CHECK(w.activePieces() <= 30);
}

// Sliding over a flat mesh's seams goes as far as over a box, in line: no edge inside it catches the piece.
TEST(MeshGroundSlidesLikeABox) {
    double ended[2] = {0, 0}, side[2] = {0, 0};
    for (int mesh = 0; mesh < 2; ++mesh) {
        DebrisWorld w(settings());
        if (mesh) {
            const Mesh m = grid(60, 1.0, 0, 0, [](double, double) { return 0.0; });
            CHECK(w.addMeshSolid(m.v, m.i) != UINT32_MAX);
        } else {
            w.addSolid(Vector3d(0, 0, -1), Quaterniond::Identity(), Vector3d(30, 30, 1), SolidKind::Ground);
        }
        const Vector3d h(0.4, 0.3, 0.1);
        const std::uint32_t p = w.addPiece(Vector3d(-10, 0.37, 0.101), Quaterniond::Identity(), h, 230, Vector3d(8, 0, 0), Vector3d::Zero());
        run(w, 4);
        ended[mesh] = double(w.pose(p).p.x()) + 10;
        side[mesh] = double(w.pose(p).p.y()) - 0.37;
        CHECK_NEAR(double(w.pose(p).p.z()), 0.1, 0.01);
    }
    std::printf("    slid %.2f m on the box, %.2f m on the mesh; to the side %.3f and %.3f m\n", ended[0], ended[1], side[0], side[1]);
    CHECK(ended[0] > 3);
    CHECK_NEAR(ended[1], ended[0], 0.05 * ended[0]);
    CHECK(std::abs(side[1]) < 0.1);
}

// Taken away, what lay on it falls, and is gone fallOut below the mesh's lowest point, not below its middle.
TEST(MeshSolidRemovedLetsGo) {
    DebrisSettings ds = settings();
    ds.fallOut = 5.0;
    DebrisWorld w(ds);
    const Mesh m = grid(20, 1.0, 0, 0, [](double x, double) { return x < -5 ? -8.0 : 0.0; });
    const std::uint32_t id = w.addMeshSolid(m.v, m.i);
    CHECK(id != UINT32_MAX && w.solidCount() == 1);
    const std::uint32_t p = w.addPiece(Vector3d(4, 0, 0.2), Quaterniond::Identity(), Vector3d(0.2, 0.2, 0.2), 100, Vector3d::Zero(), Vector3d::Zero());
    run(w, 3);
    CHECK_NEAR(double(w.pose(p).p.z()), 0.2, 0.02);
    w.moveSolid(id, Vector3d(0, 0, 50), Quaterniond::Identity());  // it doesn't move
    w.teleportSolid(id, Vector3d(0, 0, 50), Quaterniond::Identity());
    run(w, 0.5);
    CHECK_NEAR(double(w.pose(p).p.z()), 0.2, 0.02);
    w.removeSolid(id);
    CHECK(w.solidCount() == 0);
    run(w, 1.4);  // 9.6 m down: past the middle's -4 m less 5
    CHECK(w.hasPiece(p) && w.pose(p).p.z() < -5);
    run(w, 1.0);
    CHECK(!w.hasPiece(p));
}

TEST(MeshSolidRefusesNonsense) {
    DebrisWorld w(settings());
    Mesh m = grid(2, 1.0, 0, 0, [](double, double) { return 0.0; });
    CHECK(w.addMeshSolid({}, {}) == UINT32_MAX);
    CHECK(w.addMeshSolid(m.v, {0, 1}) == UINT32_MAX);
    CHECK(w.addMeshSolid(m.v, {0, 1, 99}) == UINT32_MAX);
    CHECK(w.addMeshSolid(m.v, {0, 0, 0}) == UINT32_MAX);  // no area
    m.v[4].z() = std::nanf("");
    CHECK(w.addMeshSolid(m.v, m.i) == UINT32_MAX);
    CHECK(w.solidCount() == 0);
}

// A journal with a mesh in it plays back to the same places.
TEST(MeshSolidInAJournal) {
    const std::string path = "build_mesh_journal_test.bin";
    setenv("DC_DEBRIS_JOURNAL", path.c_str(), 1);
    std::vector<Vector3d> at, again;
    const auto places = [](const DebrisWorld& w, std::vector<Vector3d>& out) {
        out.clear();
        for (std::uint32_t k = 0; k < w.slotCount(); ++k)
            if (w.hasPiece(k)) out.push_back(w.pose(k).p.cast<double>());
    };
    {
        DebrisSettings ds = settings();
        ds.threads = 1;
        DebrisWorld w(ds);
        unsetenv("DC_DEBRIS_JOURNAL");
        const Mesh m = grid(12, 1.0, 0, 0, [](double x, double y) { return 0.1 * std::sin(x) * std::cos(y); });
        w.addMeshSolid(m.v, m.i);
        for (int k = 0; k < 12; ++k)
            w.addPiece(Vector3d(0.4 * (k % 4) - 0.6, 0.4 * (k / 4) - 0.4, 1 + 0.3 * k), Quaterniond::Identity(), Vector3d(0.15, 0.1, 0.1), 20,
                       Vector3d(0.5, 0, 0), Vector3d(1, 2, 0));
        run(w, 2);
        places(w, at);
    }
    CHECK(DebrisWorld::replayJournal(path, [&](DebrisWorld& w) { places(w, again); }, [](DebrisSettings& s) { s.threads = 1; }));
    std::remove(path.c_str());
    CHECK(at.size() == 12 && again.size() == at.size());
    for (std::size_t k = 0; k < std::min(at.size(), again.size()); ++k) CHECK((at[k] - again[k]).norm() == 0);
}

// A whole city's ground: 73 tiles of 250 m, 14 000 triangles each. What it costs to build.
TEST(MeshCityTilesBuildFast) {
    DebrisSettings ds = settings();
    ds.maxSolids = 256;
    DebrisWorld w(ds);
    std::vector<Mesh> tiles;
    for (int t = 0; t < 73; ++t)
        tiles.push_back(grid(84, 250.0 / 84, 250.0 * (t % 9), 250.0 * (t / 9), [](double x, double y) { return 2 * std::sin(0.01 * x) + 0.004 * y; }));
    const auto t0 = std::chrono::steady_clock::now();
    for (const Mesh& m : tiles) CHECK(w.addMeshSolid(m.v, m.i) != UINT32_MAX);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("    73 tiles of %zu triangles: %.0f ms\n", tiles[0].i.size() / 3, ms);
    CHECK(w.solidCount() == 73);
}

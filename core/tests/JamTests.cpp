// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Debris jammed among structure that doesn't give: pieces under a felled tower's floors, which lie inside one another.
// The solver starts each step from the last one's contact forces, and opposing ones grew without end there; one side
// going then threw the piece at 60 to 150 m/s, where a fall from the tower's roof gives 28 (docs/decisions.md).
#include "TestHarness.h"

#include "Physics/DebrisWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include <unistd.h>

using namespace dc::physics;
using Eigen::AngleAxisd;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

const Vector3d kHalf(0.75, 0.15, 0.15);

DebrisSettings probeSettings() {
    DebrisSettings s;
    s.threads = 1;  // (repeats exactly)
    s.maxPieces = 1024;
    s.maxSolids = 64;
    return s;
}

double fastestNow(const DebrisWorld& w) {
    float lo, hi, sp;
    w.stats(lo, hi, sp);
    return double(sp);
}

// Beams and slab pieces in a heap on the ground, `floors` floors and beam plates lying in one another pressed down onto
// it at 1 m/s and held for 3 s, then every other one taken away: the fastest a piece moves from the pressing on.
double pressedHeap(unsigned seed, int floors, double stop, double cap) {
    std::mt19937 rng(seed);
    auto u = [&](double a, double b) { return a + (b - a) * double(rng() % 10000) / 9999.0; };
    DebrisSettings s = probeSettings();
    s.warmStartCap = cap;
    DebrisWorld w(s);
    w.addSolid(Vector3d(0, 0, -0.5), Quaterniond::Identity(), Vector3d(50, 50, 0.5), SolidKind::Ground);
    for (int i = 0; i < 12; ++i) {
        const bool slab = i % 3 == 0;
        const double x = u(-3, 3), y = u(-3, 3), turn = u(0, 3);
        w.addPiece(Vector3d(x, y, 0.3 + 0.35 * i), Quaterniond(AngleAxisd(turn, Vector3d::UnitZ())),
                   slab ? Vector3d(1.5, 1.5, 0.08) : Vector3d(2.2, 0.25, 0.11), slab ? 3300 : 190);
    }
    for (int i = 0; i < 90; ++i) w.advance(1.0 / 30);
    std::vector<std::uint32_t> f;
    std::vector<Quaterniond> tilt;
    std::vector<Vector3d> at;
    for (int k = 0; k < floors; ++k) {
        const bool plate = k % 3 == 2;  // (a beam's flange or web)
        const Vector3d half = !plate ? Vector3d(4.5, 4.5, 0.08) : k % 2 ? Vector3d(4.5, 0.01, 0.11) : Vector3d(4.5, 0.24, 0.01);
        const double rx = u(-0.06, 0.06), ry = u(-0.06, 0.06), x = u(-1.5, 1.5), y = plate ? u(-2, 2) : u(-1, 1);
        tilt.push_back(Quaterniond(AngleAxisd(rx, Vector3d::UnitX()) * AngleAxisd(ry, Vector3d::UnitY())));
        at.push_back(Vector3d(x, y, 5));
        f.push_back(w.addSolid(at.back(), tilt.back(), half));
    }
    double fast = 0;
    auto run = [&](int frames) {
        for (int i = 0; i < frames; ++i) {
            w.advance(1.0 / 30);
            fast = std::max(fast, fastestNow(w));
        }
    };
    for (double z = 3; z > stop; z -= 1.0 / 30) {
        for (std::size_t k = 0; k < f.size(); ++k) w.moveSolid(f[k], Vector3d(at[k].x(), at[k].y(), z), tilt[k]);
        run(1);
    }
    run(90);
    for (std::size_t k = 0; k < f.size(); k += 2) w.removeSolid(f[k]);
    run(30);
    return fast;
}

}  // namespace

TEST(debris_jammed_under_floors_isnt_thrown) {
    // The floors come at 1 m/s and nothing falls more than 4 m or so (9 m/s): nothing may leave faster.
    double worst = 0, worstFree = 0;
    for (const int floors : {10, 20})
        for (unsigned seed = 1; seed <= 12; ++seed) {
            worst = std::max(worst, pressedHeap(seed, floors, 0.2, DebrisSettings{}.warmStartCap));
            worstFree = std::max(worstFree, pressedHeap(seed, floors, 0.2, 1e9));
        }
    std::printf("    24 heaps: fastest piece %.1f m/s (%.1f with no limit on what the solver carries over)\n", worst, worstFree);
    CHECK(worst < 9);
    CHECK(worstFree > 12);  // the limit is what does it
}

TEST(debris_held_deep_in_many_solids_passes_them_all) {
    // A beam piece on the ground between two bundles of six beams lying in one another, which stop with it 4 cm inside
    // each: it is let through every solid it is held deep in (it was four at most, and only one was counted), until
    // the other side alone doesn't hold it.
    DebrisWorld w(probeSettings());
    w.addSolid(Vector3d(0, 0, -0.5), Quaterniond::Identity(), Vector3d(50, 50, 0.5), SolidKind::Ground);
    const std::uint32_t p = w.addPiece(Vector3d(0, 0, 0.151), Quaterniond::Identity(), Vector3d(2, 0.15, 0.15), 370);
    for (int i = 0; i < 30; ++i) w.advance(1.0 / 30);
    std::vector<std::uint32_t> left, right;
    for (int k = 0; k < 6; ++k) {
        left.push_back(w.addSolid(Vector3d(0.1 * k, -0.40, 0.2), Quaterniond::Identity(), Vector3d(2, 0.15, 0.2)));
        right.push_back(w.addSolid(Vector3d(-0.1 * k, 0.40, 0.2), Quaterniond::Identity(), Vector3d(2, 0.15, 0.2)));
    }
    double fast = 0;
    for (double y = 0.40; y > 0.26; y -= 0.5 / 30) {
        for (int k = 0; k < 6; ++k) {
            w.moveSolid(left[std::size_t(k)], Vector3d(0.1 * k, -y, 0.2), Quaterniond::Identity());
            w.moveSolid(right[std::size_t(k)], Vector3d(-0.1 * k, y, 0.2), Quaterniond::Identity());
        }
        w.advance(1.0 / 30);
        fast = std::max(fast, fastestNow(w));
    }
    for (int i = 0; i < 60; ++i) {
        w.advance(1.0 / 30);
        fast = std::max(fast, fastestNow(w));
    }
    std::printf("    passing %d solids, fastest %.2f m/s\n", w.passingThrough(p), fast);
    CHECK(w.passingThrough(p) >= 6);
    CHECK(fast < 1);
}

TEST(debris_journal_replays_a_run_exactly) {
    // What the journal replays is what happened: a heap under a pressing slab, made, blasted and made again.
    const std::string path = "/tmp/dc_journal_" + std::to_string(long(getpid()));
    std::vector<Vector3d> at;
    setenv("DC_DEBRIS_JOURNAL", path.c_str(), 1);
    {
        DebrisSettings s = probeSettings();
        s.threads = 1;
        DebrisWorld w(s);
        unsetenv("DC_DEBRIS_JOURNAL");
        w.addSolid(Vector3d(0, 0, -0.5), Quaterniond::Identity(), Vector3d(50, 50, 0.5), SolidKind::Ground);
        const std::uint32_t slab = w.addSolid(Vector3d(0, 0, 4), Quaterniond::Identity(), Vector3d(3, 3, 0.08));
        for (int i = 0; i < 40; ++i)
            w.addPiece(Vector3d(0.3 * (i % 5), 0.4 * (i % 3), 0.3 + 0.2 * i), Quaterniond::Identity(), kHalf, 200);
        for (int i = 0; i < 120; ++i) {
            w.moveSolid(slab, Vector3d(0, 0, 4 - 0.02 * i), Quaterniond::Identity());
            if (i == 60) w.applyBlast(Vector3d(0, 0, 0.2), 2.0, {3, 4});
            w.advance(1.0 / 30);
        }
        for (std::uint32_t k = 0; k < w.slotCount(); ++k)
            if (w.hasPiece(k)) at.push_back(w.pose(k).p.cast<double>());
    }
    std::vector<Vector3d> again;
    CHECK(DebrisWorld::replayJournal(path, [&](DebrisWorld& w) {
        again.clear();
        for (std::uint32_t k = 0; k < w.slotCount(); ++k)
            if (w.hasPiece(k)) again.push_back(w.pose(k).p.cast<double>());
    }));
    std::remove(path.c_str());
    CHECK(at.size() == 40 && again.size() == at.size());
    double worst = 0;
    for (std::size_t k = 0; k < std::min(at.size(), again.size()); ++k) worst = std::max(worst, (at[k] - again[k]).norm());
    std::printf("    40 pieces, furthest from where they were: %.9f m\n", worst);
    CHECK(worst == 0);
}

TEST(debris_journal_from_the_game) {
    // A tool, not a check: does nothing without DC_JOURNAL_FILE.
    // DC_JOURNAL_FILE=PATH: a game run's debris (DC_DEBRIS_JOURNAL), made again here. DC_JOURNAL_THREADS=N, DC_JOURNAL_SEED=N.
    const char* path = std::getenv("DC_JOURNAL_FILE");
    if (!path) return;
    int advances = 0;
    float fastest = 0;
    const char* threads = std::getenv("DC_JOURNAL_THREADS");
    const char* fromText = std::getenv("DC_JOURNAL_FROM");
    const int from = fromText ? std::atoi(fromText) : 0;
    const char* toText = std::getenv("DC_JOURNAL_TO");
    const int to = toText ? std::atoi(toText) : 1 << 30;
    std::string last;
    const bool ok = DebrisWorld::replayJournal(
        path,
        [&](DebrisWorld& w) {
            ++advances;
            float lo, hi, sp;
            w.stats(lo, hi, sp);
            if (sp > fastest) fastest = sp;
            if (advances % 300 == 0)
                std::printf("    at %d: awake %u frozen %u of %u\n", advances, unsigned(w.activePieces()), unsigned(w.frozenPieces()), unsigned(w.pieceCount()));
            // DC_JOURNAL_SOLID=N, with DC_JOURNAL_FROM=A: what lies on solid N, each advance from A on.
            if (const char* solid = std::getenv("DC_JOURNAL_SOLID"); solid && advances >= from)
                for (const SolidLoad& l : w.solidLoads())
                    if (l.solid == std::uint32_t(std::atol(solid)))
                        std::printf("    load %d: %.0f kg at (%.2f %.2f %.3f)\n", advances, double(l.mass), double(l.point.x()), double(l.point.y()), double(l.point.z()));
            // DC_JOURNAL_PIECE=N, with DC_JOURNAL_FROM=A and DC_JOURNAL_TO=B: piece N, each advance from A to B.
            if (const char* piece = std::getenv("DC_JOURNAL_PIECE"); piece && advances >= from && advances <= to)
                std::printf("    %d: %s", advances, w.describePiece(std::uint32_t(std::atol(piece))).c_str());
            if (sp > 40) std::printf("    advance %d: fastest %.1f m/s, %u pieces\n", advances, double(sp), unsigned(w.pieceCount()));
            if (advances % 300 == 0) last = w.describeAwake(1);
        },
        [&](DebrisSettings& s) {
            if (threads) s.threads = std::atoi(threads);
            if (const char* f = std::getenv("DC_WARM")) s.warmStartCap = std::atof(f);
            // DC_JOURNAL_SEED=N: a nudge too small to matter by itself, so each N is another run of the same fall.
            if (const char* seed = std::getenv("DC_JOURNAL_SEED")) s.friction += 1e-7 * std::atoi(seed);
        });
    CHECK(ok);
    std::printf("    %d advances, fastest %.1f m/s\n%s", advances, double(fastest), last.c_str());
}

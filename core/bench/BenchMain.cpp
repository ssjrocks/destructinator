// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Structure solver benchmark: designs steel towers of increasing height, times a full static solve,
// then removes ground-storey columns and runs the failure loop.
//
// Usage: dc_bench [max_floors]
#include "Core/Parallel.h"
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <string>
#include <thread>

using namespace dc::structure;

namespace {

void report(const char* label, const SolveResult& r) {
    std::printf("  %-28s %7d DOF  assemble %7.2f ms  factor %8.2f ms  solve %6.2f ms  check %6.2f ms\n",
                label, r.dofs, r.assembleMs, r.factorMs, r.solveMs, r.checkMs);
}

void removalScenario(const TowerSpec& spec, int ci, int cj, const char* what) {
    Tower t = designSteelTower(spec);
    t.model.members[t.column(ci, cj, 0)].failed = true;
    const auto t0 = std::chrono::steady_clock::now();
    const ProgressiveResult p = runProgressiveFailure(t.model);
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    double uMax = 0;
    for (const MemberResult& mr : p.final.members) uMax = std::max(uMax, mr.utilisation);
    std::printf("  remove %-22s %zu members broke in %d rounds, %zu falling%s, max utilisation after %.2f"
                " (%.0f ms)\n",
                what, p.events.size(), p.rounds, p.falling.size(),
                p.mechanism ? ", mechanism" : "", uMax, ms);
}

// Cut one ground column of a standing tower and simulate what follows in time.
void dynamicRemoval(const TowerSpec& spec, int ci, int cj, const char* what, double seconds) {
    Tower t = designSteelTower(spec);
    const SolveResult st = solveStatic(t.model);
    if (!st.ok) return;
    DynamicSettings ds;
    DynamicFrame f(t.model, ds);
    f.startFromStatic(st);
    f.advance(0.2);  // settle the small mismatch between the static and dynamic load models
    const std::uint32_t top = t.node(ci, cj, 1);
    const double z0 = f.position(top).z();
    f.breakMember(t.column(ci, cj, 0), FailureMode::None);
    const auto t0 = std::chrono::steady_clock::now();
    int steps = 0;
    double maxDrop = 0;
    for (double sim = 0; sim < seconds; sim += 0.05) {
        steps += f.advance(0.05);
        maxDrop = std::max(maxDrop, z0 - f.position(top).z());
    }
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    int hinged = 0;
    int modes[6] = {0, 0, 0, 0, 0, 0};
    double maxHinge = 0, maxStretch = 0;
    for (std::size_t i = 0; i < f.memberCount(); ++i) {
        const DynamicMemberState& m = f.member(i);
        if (m.failed) {
            if (i != t.column(ci, cj, 0)) ++modes[static_cast<int>(m.failure)];
            continue;
        }
        const double h = std::max(std::hypot(m.hinge[0].y, m.hinge[0].z), std::hypot(m.hinge[1].y, m.hinge[1].z));
        if (h > 1e-4) ++hinged;
        maxHinge = std::max(maxHinge, h);
        maxStretch = std::max(maxStretch, m.plasticStretch);
    }
    std::printf("  dynamic: cut %s: step %.2f ms, %.1f s simulated in %.2f s (%.1fx real time)\n", what,
                f.stableStep() * 1e3, seconds, wall, seconds / wall);
    std::printf("    broke: %d bending (hinge past rotation capacity), %d tension, %d shear, %d buckling;"
                " %d members hinged (max %.3f rad), max plastic stretch %.1f mm\n",
                modes[static_cast<int>(FailureMode::Bending)], modes[static_cast<int>(FailureMode::Tension)],
                modes[static_cast<int>(FailureMode::Shear)], modes[static_cast<int>(FailureMode::Buckling)],
                hinged, maxHinge, maxStretch * 1e3);
    std::printf("    floor above the cut: dropped %.0f mm (max %.0f), moving %.0f mm/s at the end\n",
                (z0 - f.position(top).z()) * 1e3, maxDrop * 1e3, -f.velocity(top).z() * 1e3);
    (void)steps;
}

// Simulated seconds per wall second for one cut, at several thread counts.
void threadScaling(int floors, int bays, int ci, int cj, const char* what) {
    TowerSpec spec;
    spec.baysX = spec.baysY = bays;
    spec.floors = floors;
    const Tower t = designSteelTower(spec);
    const SolveResult st = solveStatic(t.model);
    if (!st.ok) return;
    std::printf("%d storeys %dx%d, cut %s (%zu members), 3 s simulated:\n", floors, bays, bays, what,
                t.model.members.size());
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    for (unsigned threads : {1u, 2u, 4u, 8u, 12u, 16u, 24u}) {
        if (threads > hw) break;
        dc::setThreadCount(threads);
        DynamicFrame f(t.model);
        f.startFromStatic(st);
        f.breakMember(t.column(ci, cj, 0));
        const auto t0 = std::chrono::steady_clock::now();
        const int steps = f.advance(3.0);
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("  %2u threads: %6.1f us/step, %5.1fx real time\n", threads, wall / steps * 1e6, 3.0 / wall);
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "threads") {
        threadScaling(30, 6, 0, 0, "corner column");
        threadScaling(30, 6, 3, 3, "interior column");
        threadScaling(100, 6, 0, 0, "corner column");
        return 0;
    }
    const int maxFloors = argc > 1 ? std::atoi(argv[1]) : 100;
    for (int floors : {10, 30, 60, 100}) {
        if (floors > maxFloors) break;
        for (int bays : {4, 6}) {
            TowerSpec spec;
            spec.baysX = spec.baysY = bays;
            spec.floors = floors;
            Tower t = designSteelTower(spec);
            std::printf("%d storeys, %dx%d bays of %.0f m: %zu nodes, %zu members, %zu sections\n", floors,
                        bays, bays, spec.span, t.model.nodes.size(), t.model.members.size(),
                        t.model.sections.size());
            const SolveResult r = solveStatic(t.model);
            if (!r.ok) {
                std::printf("  solve failed: %s\n", r.error.c_str());
                continue;
            }
            double uMax = 0, drop = 0;
            for (const MemberResult& mr : r.members) uMax = std::max(uMax, mr.utilisation);
            for (std::size_t n = 0; n < t.model.nodes.size(); ++n)
                drop = std::min(drop, r.displacement(static_cast<std::uint32_t>(n)).z());
            report("static solve", r);
            std::printf("  max utilisation %.2f, largest settlement %.1f mm\n", uMax, -drop * 1e3);
            removalScenario(spec, bays / 2, bays / 2, "interior ground column");
            removalScenario(spec, 0, 0, "corner ground column");
            if (floors <= 30) {
                dynamicRemoval(spec, bays / 2, bays / 2, "interior column", 5.0);
                dynamicRemoval(spec, 0, 0, "corner column", 5.0);
            }
        }
    }
    return 0;
}

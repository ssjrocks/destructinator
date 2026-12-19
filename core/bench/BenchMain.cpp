// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Structure solver benchmark: designs steel towers of increasing height, times a full static solve,
// then removes ground-storey columns and runs the failure loop.
//
// Usage: dc_bench [max_floors]
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>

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

}  // namespace

int main(int argc, char** argv) {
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
        }
    }
    return 0;
}

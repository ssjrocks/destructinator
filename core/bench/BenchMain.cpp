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
    ds.groundZ = 0.0;
    DynamicFrame f(t.model, ds);
    f.startFromStatic(st);
    f.advance(0.2);  // settle the small mismatch between the static and dynamic load models
    const std::uint32_t top = t.node(ci, cj, 1);
    const double z0 = f.position(top).z();
    const double mass0 = f.totalMass();
    f.breakMember(t.column(ci, cj, 0), FailureMode::None);
    f.takeEvents();
    const auto t0 = std::chrono::steady_clock::now();
    int steps = 0;
    double maxDrop = 0, restAt = -1;
    double sim = 0;
    for (; sim < seconds && restAt < 0; sim += 0.05) {
        steps += f.advance(0.05);
        maxDrop = std::max(maxDrop, z0 - f.position(top).z());
        if (f.atRest()) restAt = sim;
    }
    seconds = sim;
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    int released[6] = {0, 0, 0, 0, 0, 0}, buckled = 0, crushed = 0, hinged = 0;
    for (const DynamicEvent& ev : f.takeEvents()) {
        if (ev.kind == DynamicEvent::Kind::Released) ++released[static_cast<int>(ev.mode)];
        if (ev.kind == DynamicEvent::Kind::Buckled) ++buckled;
        if (ev.kind == DynamicEvent::Kind::Crushed) ++crushed;
    }
    for (std::size_t i = 0; i < f.memberCount(); ++i) {
        const DynamicMemberState& m = f.member(static_cast<std::uint32_t>(i));
        if (!m.failed && std::max(std::hypot(m.hinge[0].y, m.hinge[0].z), std::hypot(m.hinge[1].y, m.hinge[1].z)) > 1e-4)
            ++hinged;
    }
    // Mass that came down: nodes within 2 m of the ground that started above it.
    double down = 0, standing = 0;
    for (std::size_t n = 0; n < f.nodeCount(); ++n) {
        const auto id = static_cast<std::uint32_t>(n);
        if (f.position(id).z() - f.displacement(id).z() < 1.0) continue;  // started on the ground
        (f.position(id).z() < 2.0 ? down : standing) += f.nodeMass(id);
    }
    std::printf("  dynamic: cut %s: %d steps, %.1f s simulated in %.2f s (%.1fx real time)%s\n", what, steps,
                seconds, wall, seconds / std::max(wall, 1e-9),
                restAt >= 0 ? "" : ", still moving at the end");
    if (restAt >= 0) std::printf("    at rest %.1f s after the cut\n", restAt);
    std::printf("    connections let go: %d bending, %d tension, %d shear; %d members buckled, %d crushed;"
                " %d members hinged\n",
                released[static_cast<int>(FailureMode::Bending)], released[static_cast<int>(FailureMode::Tension)],
                released[static_cast<int>(FailureMode::Shear)], buckled, crushed, hinged);
    std::printf("    floor above the cut dropped %.0f mm (max %.0f); %.0f t of %.0f t on the ground,"
                " %.0f t still up\n",
                (z0 - f.position(top).z()) * 1e3, maxDrop * 1e3, down / 1e3, mass0 / 1e3, standing / 1e3);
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
                dynamicRemoval(spec, bays / 2, bays / 2, "interior column", 10.0);
                dynamicRemoval(spec, 0, 0, "corner column", 60.0);
            }
        }
    }
    return 0;
}

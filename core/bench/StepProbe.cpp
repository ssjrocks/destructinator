// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Step probe: what sets the dynamic solver's stable time step in a tower, and where a step's time goes. Builds the
// game's steel tower (9 m bays, 4 m storeys), prints the stable step, the nodes with the highest stiffness for
// their mass (the step is 2 / sqrt(max k / m) times the safety factor) and the members that make them stiff, and
// times steps of the frame standing and after all its ground columns are cut, as tools/scripts/bench_drop30.txt does.
//
// Usage: dc_stepprobe [floors] [bays] [seconds after the cut]
//        dc_stepprobe walkup   (the brick walk-up's stable step and the nodes that set it, then stops)
//        dc_stepprobe block    (the same for the concrete apartment block)
#include "Structure/BlockDesigner.h"
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Structure/WalkupDesigner.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <vector>

using namespace dc::structure;

int main(int argc, char** argv) {
    const bool block = argc > 1 && std::strcmp(argv[1], "block") == 0;
    const bool walkup = block || (argc > 1 && std::strcmp(argv[1], "walkup") == 0);
    TowerSpec spec;
    spec.floors = argc > 1 && !walkup ? std::atoi(argv[1]) : 30;
    spec.baysX = spec.baysY = argc > 2 ? std::atoi(argv[2]) : 6;
    const double after = argc > 3 ? std::atof(argv[3]) : 3.0;
    Tower t = walkup ? Tower{} : designSteelTower(spec);
    Walkup wk = walkup && !block ? designWalkup(WalkupSpec{}) : Walkup{};
    Block bk = block ? designBlock(BlockSpec{}) : Block{};
    const Model& m = block ? bk.model : walkup ? wk.model : t.model;
    const SolveResult st = solveStatic(m);
    DynamicSettings ds;
    ds.groundZ = 0.0;
    ds.detachLoosePieces = true;
    if (const char* v = std::getenv("DC_PUSHOUT")) ds.contactPushOut = std::atof(v);
    if (const char* v = std::getenv("DC_RESTITUTION")) ds.contactRestitution = std::atof(v);
    DynamicFrame f(m, ds);
    if (st.ok) f.startFromStatic(st);
    if (block)
        std::printf("block: %zu nodes, %zu members; stable step %.3f ms\n", f.nodeCount(), f.memberCount(), 1e3 * f.stableStep());
    else if (walkup)
        std::printf("walk-up: %zu nodes, %zu members; stable step %.3f ms\n", f.nodeCount(), f.memberCount(), 1e3 * f.stableStep());
    else
        std::printf("%d storeys, %d x %d bays: %zu nodes, %zu members; stable step %.3f ms\n", spec.floors, spec.baysX,
                    spec.baysY, f.nodeCount(), f.memberCount(), 1e3 * f.stableStep());

    // Translational stiffness per node, as the solver's Gershgorin bound sums it (with shear deformation, as the
    // solver has it where the section has shear areas; cracked factors left out).
    const std::size_t nN = f.nodeCount();
    std::vector<double> kt(nN, 0.0);
    std::vector<std::vector<std::pair<double, std::uint32_t>>> by(nN);
    for (std::uint32_t i = 0; i < m.members.size(); ++i) {
        const Member& mem = m.members[i];
        const Section& s = m.sections[mem.section];
        const Material& mat = m.materials[mem.material];
        const double L = (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm();
        const double phiZ = s.Asy > 0 ? 12 * mat.E * s.Iz / (mat.G * s.Asy * L * L) : 0.0;
        const double phiY = s.Asz > 0 ? 12 * mat.E * s.Iy / (mat.G * s.Asz * L * L) : 0.0;
        const double k = 2.0 * mat.E * s.A / L + 24.0 * mat.E * std::max(s.Iy / (1 + phiY), s.Iz / (1 + phiZ)) / (L * L * L);
        for (const std::uint32_t n : {mem.n0, mem.n1}) {
            kt[n] += k;
            by[n].push_back({k, i});
        }
    }
    std::vector<std::uint32_t> order(nN);
    std::iota(order.begin(), order.end(), 0u);
    auto w2 = [&](std::uint32_t n) { return f.nodeMass(n) > 0 ? kt[n] / f.nodeMass(n) : 0.0; };
    std::sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) { return w2(a) > w2(b); });
    static const char* roles[] = {"column", "beam", "brace", "slab", "wall"};
    std::printf("stiffest nodes for their mass (dt here = 0.8 * 2 / sqrt(k / m)):\n");
    for (int r = 0; r < 8 && r < int(nN); ++r) {
        const std::uint32_t n = order[std::size_t(r)];
        const Eigen::Vector3d p = m.nodes[n].pos;
        std::sort(by[n].rbegin(), by[n].rend());
        std::printf("  node %u at (%.1f, %.1f, %.1f): mass %.0f kg, k %.2e N/m, dt %.3f ms; most from", n, p.x(), p.y(), p.z(),
                    f.nodeMass(n), kt[n], 1e3 * 0.8 * 2.0 / std::sqrt(w2(n)));
        for (std::size_t j = 0; j < std::min<std::size_t>(2, by[n].size()); ++j) {
            const Member& mem = m.members[by[n][j].second];
            const double L = (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm();
            std::printf(" %s %u (%.2f m, %.0f%%)", roles[int(mem.role)], by[n][j].second, L, 100.0 * by[n][j].first / kt[n]);
        }
        std::printf("\n");
    }
    // How the step limit is spread: how many nodes would allow 1.5x and 2x the current step.
    const double dtNow = f.stableStep();
    int over15 = 0, over2 = 0;
    for (std::uint32_t n = 0; n < nN; ++n) {
        if (w2(n) <= 0) continue;
        const double dtn = 0.8 * 2.0 / std::sqrt(w2(n));
        if (dtn < 1.5 * dtNow) ++over15;
        if (dtn < 2.0 * dtNow) ++over2;
    }
    std::printf("nodes limiting the step below 1.5x it: %d, below 2x: %d (of %zu)\n", over15, over2, nN);
    if (walkup) return 0;

    // Time steps standing (0.2 s) and after every ground column is cut.
    using clock = std::chrono::steady_clock;
    auto timed = [&](double seconds, const char* what) {
        f.resetStepTimes();
        const auto a0 = clock::now();
        const double t0 = f.time();
        int steps = 0;
        while (f.time() < t0 + seconds) {
            f.advance(1.0 / 60);
            ++steps;
        }
        const double ms = std::chrono::duration<double, std::milli>(clock::now() - a0).count();
        const double simSteps = seconds / f.stableStep();
        const DynamicFrame::StepTimes& st = f.stepTimes();
        const double us = 1e6 / double(std::max(1L, st.steps));
        std::printf("  per step (us): members %.0f, pending %.0f, topology %.0f (%ld rebuilds in %ld steps), panel grid %.0f, "
                    "panel search %.0f, panel corners %.0f, nodes %.0f, rest %.0f\n",
                    st.members * us, st.pending * us, st.topology * us, st.rebuilds, st.steps, st.panelGrid * us,
                    st.panelSearch * us, st.panelCorners * us, st.nodes * us, st.rest * us);
        std::printf("  slab tests a step: %.0f candidates, %.0f near in their boxes, %.0f triangles near their planes, %.0f over one\n",
                    double(st.candidates) / double(std::max(1L, st.steps)), double(st.nearBox) / double(std::max(1L, st.steps)),
                    double(st.nearPlane) / double(std::max(1L, st.steps)), double(st.over) / double(std::max(1L, st.steps)));
        f.resetStepTimes();
        std::printf("%s: %.2f s simulated in %.0f ms (%.1f ms a 1/60 s frame, about %.0f steps of %.3f ms, %.0f us a step)\n",
                    what, seconds, ms, ms / steps, simSteps / steps, 1e3 * f.stableStep(), 1e3 * ms / simSteps);
    };
    timed(0.2, "standing");
    for (int i = 0; i <= spec.baysX; ++i)
        for (int j = 0; j <= spec.baysY; ++j) f.setMemberRemaining(t.column(i, j, 0), 0.0);
    // What limits the step as the tower falls: the node, its mass, and the members on it now.
    auto limit = [&](const char* when) {
        const std::uint32_t n = f.stepLimitNode();
        const Eigen::Vector3d p = f.position(n);
        std::printf("  %s: step %.3f ms, set by node %u at (%.1f, %.1f, %.1f), mass %.0f kg (%s), members:", when,
                    1e3 * f.stableStep(), n, p.x(), p.y(), p.z(), f.nodeMass(n), n < m.nodes.size() ? "a joint" : "a copy");
        int shown = 0;
        for (std::uint32_t i = 0; i < f.memberCount() && shown < 4; ++i) {
            if (f.member(i).failed || (f.memberNode(i, 0) != n && f.memberNode(i, 1) != n)) continue;
            const Member& mem = m.members[i];
            const Section& sec = m.sections[mem.section];
            std::printf(" %s %u (%.2f m, %.0f kg/m, EA/L %.1e)", roles[int(mem.role)], i,
                        (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm(), sec.massPerLength,
                        m.materials[mem.material].E * sec.A * f.member(i).remaining / (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm());
            ++shown;
        }
        std::printf("\n");
    };
    for (double at : {0.0, 0.25, 0.5, 1.0, 2.0, after}) {
        while (f.time() < at + 0.2 + 1e-9 && at > 0) f.advance(1.0 / 60);
        if (at == 0) f.advance(1.0 / 60);
        char when[32];
        std::snprintf(when, sizeof when, "%.2f s after the cut", f.time() - 0.2);
        limit(when);
    }
    timed(after, "the next seconds");
    // Does it come to rest? Every 2 s: the fastest node, and how many nodes move faster than the rest speed.
    if (const char* settle = std::getenv("DC_SETTLE")) {
        const double until = std::atof(settle);
        while (f.time() - 0.2 < until && !f.atRest()) {
            for (int k = 0; k < 120; ++k) f.advance(1.0 / 60);
            double vmax = 0;
            int moving = 0, over1 = 0;
            std::uint32_t at = 0;
            for (std::uint32_t n = 0; n < f.nodeCount(); ++n) {
                const double v = f.velocity(n).norm();
                if (v > vmax) vmax = v, at = n;
                moving += v > 5e-3;
                over1 += v > 0.1;
            }
            const Eigen::Vector3d p = f.position(at);
            // The slow ones still awake (1-5 mm/s): which way they move, and what they lie on.
            int slow = 0, onGround = 0, onSlab = 0, live = 0;
            for (std::uint32_t n = 0; n < f.nodeCount(); ++n) live += f.nodeMass(n) > 0 && !(f.position(n).z() == 0 && f.velocity(n).squaredNorm() == 0 && n < 49);
            double sumH = 0, sumV = 0;
            for (std::uint32_t n = 0; n < f.nodeCount(); ++n) {
                const Eigen::Vector3d v = f.velocity(n);
                const double s = v.norm();
                if (f.nodeAsleep(n) || s < 1e-3 || s > 5e-3) continue;
                ++slow;
                sumH += v.head<2>().norm() / s;
                sumV += std::abs(v.z()) / s;
                onGround += f.position(n).z() < f.nodeRadius(n);
                onSlab += f.panelContactForce(n).squaredNorm() > 0;
            }
            if (slow)
                std::printf("  %d nodes with mass; %d awake at 1-5 mm/s: moving sideways %.0f %% (of speed), up or down %.0f %%; %d on the ground, %d on a slab\n",
                            live, slow, 100 * sumH / slow, 100 * sumV / slow, onGround, onSlab);
            f.resetStepTimes();
            const auto a1 = clock::now();
            for (int k = 0; k < 6; ++k) f.advance(1.0 / 60);
            std::printf("  per step: %.2f nodes woke (%.2f within 5 ms of falling asleep), %.2f fell asleep\n",
                        double(f.stepTimes().wakes) / f.stepTimes().steps, double(f.stepTimes().wakesSoon) / f.stepTimes().steps,
                        double(f.stepTimes().sleeps) / f.stepTimes().steps);
            const auto& wa = f.stepTimes().wakeAccel;
            std::printf("  wakes by acceleration: under 0.1 m/s^2 %ld, 0.1-0.3 %ld, 0.3-1 %ld, 1-3 %ld, 3-10 %ld, over 10 %ld\n", wa[0], wa[1],
                        wa[2], wa[3], wa[4], wa[5]);
            const double frameMs = std::chrono::duration<double, std::milli>(clock::now() - a1).count() / 6;
            std::printf("  %.0f s after the cut: fastest node %u at (%.1f, %.1f, %.1f) %.3f m/s; %d nodes over 5 mm/s, %d over 0.1 m/s; "
                        "%zu asleep; %.1f ms a 1/60 s frame\n", f.time() - 0.2, at, p.x(), p.y(), p.z(), vmax, moving, over1,
                        f.sleepingNodes(), frameMs);
        }
        std::printf("  at rest: %s, %.0f s after the cut\n", f.atRest() ? "yes" : "no", f.time() - 0.2);
    }
    // DC_FOLLOW=N:SECONDS follows node N step by step for that long from here, printing each step where its speed
    // jumps (more than 2 cm/s in a step), with what touches it and the members on it.
    if (const char* follow = std::getenv("DC_FOLLOW")) {
        const std::uint32_t wn = std::uint32_t(std::atoi(follow));
        const char* colon = std::strchr(follow, ':');
        const double span = colon ? std::atof(colon + 1) : 5.0, until = f.time() + span;
        Eigen::Vector3d last = f.velocity(wn);
        int shown = 0;
        double peak = 0;
        while (f.time() < until && shown < 80) {
            f.step(f.stableStep());
            const Eigen::Vector3d v = f.velocity(wn);
            peak = std::max(peak, v.norm());
            static const int every = std::getenv("DC_FOLLOW_EVERY") ? std::atoi(std::getenv("DC_FOLLOW_EVERY")) : 0;
            static long stepNo = 0;
            ++stepNo;
            if ((v - last).norm() > 0.02 || (every > 0 && stepNo % every == 0)) {
                ++shown;
                const Eigen::Vector3d p = f.position(wn), fc = f.panelContactForce(wn);
                std::printf("  %.4f s: v (%.3f %.3f %.3f) from (%.3f %.3f %.3f), x (%.3f %.3f %.3f), m %.0f kg, r %.2f, slab force "
                            "(%.1f %.1f %.1f) kN, members:",
                            f.time() - 0.2, v.x(), v.y(), v.z(), last.x(), last.y(), last.z(), p.x(), p.y(), p.z(), f.nodeMass(wn),
                            f.nodeRadius(wn), fc.x() / 1e3, fc.y() / 1e3, fc.z() / 1e3);
                for (std::uint32_t i = 0; i < f.memberCount(); ++i) {
                    if (f.member(i).failed || (f.memberNode(i, 0) != wn && f.memberNode(i, 1) != wn)) continue;
                    const std::uint32_t other = f.memberNode(i, 0) == wn ? f.memberNode(i, 1) : f.memberNode(i, 0);
                    std::printf(" %s %u to node %u (N %.0f kN, released %d%d, other end v %.3f)", roles[int(m.members[i].role)], i,
                                other, f.member(i).axial / 1e3, f.member(i).released[0], f.member(i).released[1],
                                f.velocity(other).norm());
                }
                std::printf("\n");
            }
            last = v;
        }
        std::printf("  followed node %u for %.1f s: peak speed %.3f m/s, %d jumps shown\n", wn, span, peak, shown);
    }
    // A fingerprint of where every node ended up: a change that should leave the motion alone must leave it the same.
    double sum = 0, wsum = 0;
    for (std::uint32_t n = 0; n < f.nodeCount(); ++n) {
        const Eigen::Vector3d p = f.position(n);
        sum += p.x() + p.y() + p.z();
        wsum += (n % 97 + 1) * (p.x() - 2 * p.y() + 3 * p.z());
    }
    std::printf("fingerprint %.17g %.17g (%zu nodes)\n", sum, wsum, f.nodeCount());
    std::size_t left = 0;
    for (std::uint32_t i = 0; i < f.memberCount(); ++i) left += f.member(i).failed ? 0 : 1;
    std::printf("members still in the frame: %zu of %zu\n", left, f.memberCount());
    return 0;
}

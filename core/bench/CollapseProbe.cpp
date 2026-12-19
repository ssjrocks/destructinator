// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Collapse probe: the game's test block (4 x 4 bays, 10 floors, 9 m spans, 4 m storeys) with one ground column
// cut, run in 1/60 s frames as the game does. Prints, every half second, the fastest node and the highest one,
// so a collapse that throws parts of the frame about shows without the game.
//
// Usage: dc_collapse [seconds] [column i] [column j] [trace | follow N T] [concrete] [under=F]
// concrete: the concrete tower. under=F: designed for F times its loads, then loaded fully (under-designed).
// With trace, the first node to pass 30 m/s gets its last second printed frame by frame. With follow N T, node N
// is printed every frame for a second from T s.
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace dc::structure;

int main(int argc, char** argv) {
    const double seconds = argc > 1 ? std::atof(argv[1]) : 20.0;
    const int ci = argc > 2 ? std::atoi(argv[2]) : 2, cj = argc > 3 ? std::atoi(argv[3]) : 2;
    bool concrete = false;
    double under = 1.0;
    for (int a = 4; a < argc; ++a) {
        if (std::strcmp(argv[a], "concrete") == 0) concrete = true;
        if (std::strncmp(argv[a], "under=", 6) == 0) under = std::atof(argv[a] + 6);
    }
    TowerSpec spec = concrete ? concreteTowerSpec() : TowerSpec{};
    spec.baysX = spec.baysY = 4;
    spec.floors = 10;
    spec.span = 9.0;
    spec.storeyHeight = 4.0;
    TowerSpec designed = spec;
    designed.deadLoad *= under;
    designed.liveLoad *= under;
    Tower t = concrete ? designConcreteTower(designed) : designSteelTower(designed);
    for (const std::uint32_t b : t.beams) t.model.members[b].lineLoad /= under;
    {
        const Section& col = t.model.sections[t.model.members[t.column(1, 1, 0)].section];
        const Section& beam = t.model.sections[t.model.members[t.beams[5]].section];
        double mass = 0;
        for (const Member& mem : t.model.members)
            mass += t.model.sections[mem.section].massPerLength * (t.model.nodes[mem.n1].pos - t.model.nodes[mem.n0].pos).norm();
        std::printf("%s tower: ground column %.2f x %.2f m, beam %.2f deep x %.2f m, frame %.0f t\n",
                    concrete ? "concrete" : "steel", col.depth, col.width, beam.depth, beam.width, mass / 1e3);
    }
    const SolveResult st = solveStatic(t.model);
    DynamicSettings ds;
    ds.groundZ = 0.0;
    DynamicFrame f(t.model, ds);
    if (st.ok) f.startFromStatic(st);
    f.advance(0.2);
    f.setMemberRemaining(t.column(ci, cj, 0), 0.0);
    const double frame = 1.0 / 60.0;
    double worstSpeed = 0, worstTop = 0;
    const bool trace = argc > 4 && std::strcmp(argv[4], "trace") == 0;
    const bool follow = argc > 6 && std::strcmp(argv[4], "follow") == 0;
    const std::uint32_t followNode = follow ? std::uint32_t(std::atoi(argv[5])) : 0;
    const double followFrom = follow ? std::atof(argv[6]) : 0.0;
    struct Snap { double z, vz, v, m; };
    std::vector<std::vector<Snap>> hist;
    // Failure events per half second: [role 0 column / 1 beam][kind released ... detached][mode].
    int counts[2][5][6] = {};
    const bool events = std::getenv("DC_EVENTS") != nullptr;
    for (int k = 1; k * frame <= seconds + 1e-9; ++k) {
        f.advance(frame);
        for (const DynamicEvent& ev : f.takeEvents()) {
            ++counts[t.model.members[ev.member].role == MemberRole::Column ? 0 : 1][int(ev.kind)][int(ev.mode)];
            static int shown = 0;
            if (events && shown < 24 && ev.mode == FailureMode::Shear) {
                ++shown;
                const Member& mem = t.model.members[ev.member];
                const Section& sec = t.model.sections[mem.section];
                const DynamicMemberState& ms = f.member(ev.member);
                const Eigen::Vector3d p0 = t.model.nodes[mem.n0].pos, p1 = t.model.nodes[mem.n1].pos;
                const double l = (f.position(f.memberNode(ev.member, 0)) - f.position(f.memberNode(ev.member, 1))).norm();
                std::printf("    %.3f s %s %u (%.0f,%.0f,%.0f)-(%.0f,%.0f,%.0f) %.2f m: N %.0f kN  my %.0f %.0f  mz %.0f %.0f kNm"
                            "  shear y %.0f z %.0f of %.0f kN  Mp %.0f kNm\n",
                            ev.time, mem.role == MemberRole::Column ? "column" : "beam", ev.member, p0.x(), p0.y(), p0.z(),
                            p1.x(), p1.y(), p1.z(), sec.depth, ms.axial / 1e3, ms.my[0] / 1e3, ms.my[1] / 1e3,
                            ms.mz[0] / 1e3, ms.mz[1] / 1e3, std::abs(ms.mz[0] + ms.mz[1]) / l / 1e3,
                            std::abs(ms.my[0] + ms.my[1]) / l / 1e3, sec.Vy / 1e3, sec.Mz / 1e3);
            }
        }
        if (events && k % 30 == 0) {
            static const char* kinds[] = {"released", "buckled", "crushed", "removed", "detached"};
            std::printf("  events to %.1f s:", k * frame);
            for (int r = 0; r < 2; ++r)
                for (int kd = 0; kd < 5; ++kd)
                    for (int md = 0; md < 6; ++md)
                        if (counts[r][kd][md])
                            std::printf("  %s %s %s %d", r ? "beam" : "column", kinds[kd], toString(FailureMode(md)),
                                        counts[r][kd][md]);
            std::printf("\n");
            std::memset(counts, 0, sizeof counts);
        }
        if (follow && k * frame >= followFrom && k * frame < followFrom + 1.0 && followNode < f.nodeCount()) {
            const auto x = f.position(followNode), v = f.velocity(followNode);
            std::printf("  %.3f s  node %u  x (%.3f %.3f %.3f)  v (%.2f %.2f %.2f)  m %.1f\n", k * frame, followNode,
                        x.x(), x.y(), x.z(), v.x(), v.y(), v.z(), f.nodeMass(followNode));
            for (std::uint32_t mi = 0; mi < f.memberCount(); ++mi) {
                const DynamicMemberState& ms = f.member(mi);
                if (ms.failed || (f.memberNode(mi, 0) != followNode && f.memberNode(mi, 1) != followNode)) continue;
                const int end = f.memberNode(mi, 0) == followNode ? 0 : 1;
                const std::uint32_t other = f.memberNode(mi, 1 - end);
                std::printf("      member %u (%s) to node %u (%.2f m, %.0f kg): N %.0f kN  hinge %.3f / %.3f rad%s%s\n", mi,
                            t.model.members[mi].role == MemberRole::Column ? "column" : "beam", other,
                            (f.position(other) - x).norm(), f.nodeMass(other), ms.axial / 1e3,
                            std::hypot(ms.hinge[end].y, ms.hinge[end].z),
                            std::hypot(ms.hinge[1 - end].y, ms.hinge[1 - end].z), ms.buckled ? " buckled" : "",
                            ms.released[1 - end] ? " (far end free)" : "");
            }
            continue;
        }
        if (trace) {
            std::vector<Snap> s(f.nodeCount());
            for (std::uint32_t n = 0; n < f.nodeCount(); ++n)
                s[n] = {f.position(n).z(), f.velocity(n).z(), f.velocity(n).norm(), f.nodeMass(n)};
            hist.push_back(std::move(s));
            for (std::uint32_t n = 0; n < f.nodeCount(); ++n) {
                if (hist.back()[n].v < 30.0 || f.nodeMass(n) <= 0) continue;
                std::printf("node %u passes 30 m/s at %.3f s; its last second:\n", n, k * frame);
                for (std::size_t h = hist.size() > 60 ? hist.size() - 60 : 0; h < hist.size(); ++h)
                    if (n < hist[h].size())
                        std::printf("  %.3f s  z %7.2f  vz %7.2f  |v| %7.2f  m %8.1f kg\n", (h + 1) * frame,
                                    hist[h][n].z, hist[h][n].vz, hist[h][n].v, hist[h][n].m);
                return 0;
            }
        }
        if (k % 30) continue;
        double fastest = 0, top = -1e300;
        std::uint32_t fn = 0, tn = 0;
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n) {
            if (f.nodeMass(n) <= 0) continue;
            const double v = f.velocity(n).norm(), z = f.position(n).z();
            if (v > fastest) fastest = v, fn = n;
            if (z > top) top = z, tn = n;
        }
        int panels = 0;
        for (std::size_t p = 0; p < t.model.panels.size(); ++p) panels += f.panelActive(p);
        const auto v = f.velocity(fn);
        int restless = 0;
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n) restless += f.nodeMass(n) > 0 && f.velocity(n).norm() > ds.restSpeed;
        std::printf("%5.1f s  fastest node %4u %7.3f m/s (vz %6.1f, z %6.1f, %5.0f kg)  highest node %4u at %6.1f m"
                    "  %3d slabs  %d nodes moving%s\n",
                    k * frame, fn, fastest, v.z(), f.position(fn).z(), f.nodeMass(fn), tn, top, panels, restless,
                    f.atRest() ? "  at rest" : "");
        if (k * frame > 0.5) worstSpeed = std::max(worstSpeed, fastest), worstTop = std::max(worstTop, top);
    }
    std::printf("worst: %.1f m/s, highest %.1f m (the building is %.1f m)\n", worstSpeed, worstTop,
                spec.floors * spec.storeyHeight);
    return 0;
}

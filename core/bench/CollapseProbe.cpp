// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Collapse probe: the game's test block (4 x 4 bays, 10 floors, 9 m spans, 4 m storeys) with one ground column
// cut, run in 1/60 s frames as the game does. Prints, every half second, the fastest node and the highest one,
// so a collapse that throws parts of the frame about shows without the game.
//
// Usage: dc_collapse [seconds] [column i] [column j] [trace | follow N T] [concrete] [under=F] [walkup] [width=N]
//                    [floors=N] [bays=N] [rows=N] [wedge=N]
// concrete: the concrete tower. floors=N, bays=N: the tower's size (10 and 4 by default; the game's tallest is 30
// and 6). rows=N: cut every ground column in the first N rows (j < N) instead of one, and print each row line's
// roof every second (how far it has dropped and leans), to tell a block toppling from one coming straight down.
// wedge=N: a felling cut (row j's columns on storeys below N-j), with the same report. under=F: designed for F times its loads, then loaded fully (under-designed).
// walkup: the brick walk-up instead; i is the wall (0 front, 1 right, 2 rear, 3 left), j the pier or strip, and
// width=N takes out N of them side by side from there.
// With trace, the first node to pass 30 m/s gets its last second printed frame by frame. With follow N T, node N
// is printed every frame for a second from T s.
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Structure/WalkupDesigner.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace dc::structure;

namespace {
double mass(const Model& m) {
    double kg = 0;
    for (const Member& mem : m.members)
        kg += m.sections[mem.section].massPerLength * (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm() +
              mem.lineLoad.norm() / 9.81 * (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm();
    return kg;
}
}  // namespace

int main(int argc, char** argv) {
    const double seconds = argc > 1 ? std::atof(argv[1]) : 20.0;
    const int ci = argc > 2 ? std::atoi(argv[2]) : 2, cj = argc > 3 ? std::atoi(argv[3]) : 2;
    bool concrete = false, walkup = false;
    double under = 1.0;
    int width = 1, floors = 10, bays = 4, rows = 0, wedge = 0;
    for (int a = 4; a < argc; ++a) {
        if (std::strcmp(argv[a], "concrete") == 0) concrete = true;
        if (std::strcmp(argv[a], "walkup") == 0) walkup = true;
        if (std::strncmp(argv[a], "under=", 6) == 0) under = std::atof(argv[a] + 6);
        if (std::strncmp(argv[a], "width=", 6) == 0) width = std::atoi(argv[a] + 6);
        if (std::strncmp(argv[a], "floors=", 7) == 0) floors = std::atoi(argv[a] + 7);
        if (std::strncmp(argv[a], "bays=", 5) == 0) bays = std::atoi(argv[a] + 5);
        if (std::strncmp(argv[a], "rows=", 5) == 0) rows = std::atoi(argv[a] + 5);
        if (std::strncmp(argv[a], "wedge=", 6) == 0) wedge = std::atoi(argv[a] + 6);
    }
    // Roof nodes by row line (rows=N): their indices, for the lean report.
    std::vector<std::vector<std::uint32_t>> roofRows;
    Model model;
    std::vector<std::uint32_t> cut;
    if (walkup) {
        Walkup w = designWalkup(WalkupSpec{});
        for (int k = cj; k < cj + width; ++k)
            if (w.wall(ci, k, 0) != Walkup::kNone) cut.push_back(w.wall(ci, k, 0));
        std::printf("walk-up: walls %.0f / %.0f in, joists %.0f x %.0f in, %zu members, %.0f t\n",
                    w.thickness[0] / 0.0254, w.thickness.back() / 0.0254, w.joistWidth / 0.0254, w.joistDepth / 0.0254,
                    w.model.members.size(), mass(w.model) / 1e3);
        model = std::move(w.model);
    } else {
        TowerSpec spec = concrete ? concreteTowerSpec() : TowerSpec{};
        spec.baysX = spec.baysY = bays;
        spec.floors = floors;
        spec.span = 9.0;
        spec.storeyHeight = 4.0;
        TowerSpec designed = spec;
        designed.deadLoad *= under;
        designed.liveLoad *= under;
        Tower t = concrete ? designConcreteTower(designed) : designSteelTower(designed);
        for (const std::uint32_t b : t.beams) t.model.members[b].lineLoad /= under;
        const Section& col = t.model.sections[t.model.members[t.column(1, 1, 0)].section];
        const Section& beam = t.model.sections[t.model.members[t.beams[5]].section];
        double mass = 0;
        for (const Member& mem : t.model.members)
            mass += t.model.sections[mem.section].massPerLength * (t.model.nodes[mem.n1].pos - t.model.nodes[mem.n0].pos).norm();
        std::printf("%s tower: ground column %.2f x %.2f m, beam %.2f deep x %.2f m, frame %.0f t\n",
                    concrete ? "concrete" : "steel", col.depth, col.width, beam.depth, beam.width, mass / 1e3);
        if (rows > 0 || wedge > 0) {
            for (int j = 0; j < rows; ++j)
                for (int i = 0; i <= bays; ++i) cut.push_back(t.column(i, j, 0));
            // A felling cut, as demolition crews make to tip a frame over: the front row's columns out on the first
            // N storeys, the next row's on N-1, and so on, so the front comes down first and the frame leans out.
            for (int j = 0; j < wedge; ++j)
                for (int s = 0; s < wedge - j; ++s)
                    for (int i = 0; i <= bays; ++i) cut.push_back(t.column(i, j, s));
            roofRows.resize(bays + 1);
            for (int j = 0; j <= bays; ++j)
                for (int i = 0; i <= bays; ++i) roofRows[j].push_back(t.node(i, j, floors));
        } else {
            cut.push_back(t.column(ci, cj, 0));
        }
        model = std::move(t.model);
    }
    const SolveResult st = solveStatic(model);
    DynamicSettings ds;
    ds.groundZ = 0.0;
    if (std::getenv("DC_NOCONTACT")) ds.contact = false;  // diagnostics: is contact behind a fault?
    // As in the game: loose members leave the frame (there they go on as Jolt debris). DC_KEEPLOOSE keeps them.
    ds.detachLoosePieces = std::getenv("DC_KEEPLOOSE") == nullptr;
    DynamicFrame f(model, ds);
    if (st.ok) f.startFromStatic(st);
    f.advance(0.2);
    for (const std::uint32_t c : cut) f.setMemberRemaining(c, 0.0);
    if (std::getenv("DC_FIRST")) {
        // Step by step for the first moments after the cut, every event with the member's actions at that step.
        static const char* kinds[] = {"released", "buckled", "crushed", "removed", "detached"};
        static const char* roles[] = {"column", "beam", "brace", "slab", "wall"};
        const double until = f.time() + std::atof(std::getenv("DC_FIRST"));
        int shown = 0;
        while (f.time() < until && shown < 60) {
            f.step(f.stableStep());
            for (const DynamicEvent& ev : f.takeEvents()) {
                const Member& mem = model.members[ev.member];
                const Section& sec = model.sections[mem.section];
                const DynamicMemberState& ms = f.member(ev.member);
                const Eigen::Vector3d p0 = model.nodes[mem.n0].pos, p1 = model.nodes[mem.n1].pos;
                const double l = (p1 - p0).norm(), N = ms.axial;
                const double vy = std::abs(ms.mz[0] + ms.mz[1]) / l, vz = std::abs(ms.my[0] + ms.my[1]) / l;
                const double cap = shearCapacity(sec.Vy, sec.Vcy, sec.A, N, sec.shearFriction);
                const double mcap = momentCapacity(sec.Mz, sec.Mbz, sec.Nbz, sec.Nc, sec.Nt, N, sec.rockZ);
                std::printf("  %.4f s %s %s %s %u (%.2f,%.2f,%.2f)-(%.2f,%.2f,%.2f): N %.0f kN, mz %.0f %.0f of %.0f, my %.0f %.0f kNm, "
                            "v %.0f / %.0f of %.0f kN, hinges %.4f %.4f, stretch %.4f\n",
                            ev.time, roles[int(mem.role)], kinds[int(ev.kind)], toString(ev.mode), ev.member, p0.x(), p0.y(),
                            p0.z(), p1.x(), p1.y(), p1.z(), N / 1e3, ms.mz[0] / 1e3, ms.mz[1] / 1e3, mcap / 1e3, ms.my[0] / 1e3,
                            ms.my[1] / 1e3, vy / 1e3, vz / 1e3, cap / 1e3, std::hypot(ms.hinge[0].y, ms.hinge[0].z),
                            std::hypot(ms.hinge[1].y, ms.hinge[1].z), ms.plasticStretch);
                ++shown;
            }
        }
    }
    if (const char* w = std::getenv("DC_WATCH")) {
        // DC_WATCH=node,from,to: run to `from`, then print the node step by step until `to`.
        unsigned wn = 0;
        double w0 = 0, w1 = 0;
        std::sscanf(w, "%u,%lf,%lf", &wn, &w0, &w1);
        // Frame by frame as the run below does, so it follows the same path; inside the window, the same steps
        // advance() would take, one by one.
        // (Times count from the cut, as in the run's printout.)
        const double t0 = f.time();
        w1 += t0;
        int k = 1;
        for (; k / 60.0 < w0; ++k) f.advance(1.0 / 60.0);
        Eigen::Vector3d last = f.velocity(wn);
        double left = 0;
        while (f.time() < w1) {
            if (left <= 1e-12) {
                if (f.atRest()) break;
                left = 1.0 / 60.0;
            }
            const double dt = std::min(f.stableStep(), left);
            f.step(dt);
            left -= dt;
            const Eigen::Vector3d v = f.velocity(wn);
            const Eigen::Vector3d fc = f.panelContactForce(wn);
            std::printf("  %.5f s dt %.2e  v (%.2f %.2f %.2f)  m %.1f  a %.0f m/s^2  x (%.3f %.3f %.3f)  r %.3f  panel f "
                        "(%.0f %.0f %.0f) kN%s\n",
                        f.time() - t0, dt, v.x(), v.y(), v.z(), f.nodeMass(wn), (v - last).norm() / dt,
                        f.position(wn).x(), f.position(wn).y(), f.position(wn).z(), f.nodeRadius(wn), fc.x() / 1e3,
                        fc.y() / 1e3, fc.z() / 1e3, f.atRest() ? " rest" : "");
            if (std::getenv("DC_WATCH_MEMBERS"))
                for (std::uint32_t mi = 0; mi < f.memberCount(); ++mi) {
                    const DynamicMemberState& ms = f.member(mi);
                    if (ms.failed || (f.memberNode(mi, 0) != wn && f.memberNode(mi, 1) != wn)) continue;
                    const std::uint32_t o = f.memberNode(mi, f.memberNode(mi, 0) == wn ? 1 : 0);
                    std::printf("    member %u to %u (%.1f kg, v %.1f, |x| %.3f): N %.0f kN  T %.1f  my %.1f %.1f  mz %.1f %.1f kNm  "
                                "hinge %.4f %.4f  released %d %d\n",
                                mi, o, f.nodeMass(o), f.velocity(o).norm(), (f.position(o) - f.position(wn)).norm(),
                                ms.axial / 1e3, ms.torsion / 1e3, ms.my[0] / 1e3, ms.my[1] / 1e3, ms.mz[0] / 1e3,
                                ms.mz[1] / 1e3, std::hypot(ms.hinge[0].y, ms.hinge[0].z),
                                std::hypot(ms.hinge[1].y, ms.hinge[1].z), int(ms.released[0]), int(ms.released[1]));
                }
            for (const DynamicEvent& ev : f.takeEvents())
                if (f.memberNode(ev.member, 0) == wn || f.memberNode(ev.member, 1) == wn ||
                    model.members[ev.member].n0 == wn || model.members[ev.member].n1 == wn)
                    std::printf("    event: member %u kind %d mode %s\n", ev.member, int(ev.kind), toString(ev.mode));
            last = v;
        }
        return 0;
    }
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
    double roofTop = 0;
    for (const Node& nd : model.nodes) roofTop = std::max(roofTop, nd.pos.z());
    for (int k = 1; k * frame <= seconds + 1e-9; ++k) {
        f.advance(frame);
        for (const DynamicEvent& ev : f.takeEvents()) {
            ++counts[model.members[ev.member].role == MemberRole::Column ? 0 : 1][int(ev.kind)][int(ev.mode)];
            static int shown = 0;
            if (events && shown < 24 && ev.mode == FailureMode::Shear) {
                ++shown;
                const Member& mem = model.members[ev.member];
                const Section& sec = model.sections[mem.section];
                const DynamicMemberState& ms = f.member(ev.member);
                const Eigen::Vector3d p0 = model.nodes[mem.n0].pos, p1 = model.nodes[mem.n1].pos;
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
                            model.members[mi].role == MemberRole::Column ? "column" : "beam", other,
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
                if ((hist.back()[n].v < 30.0 && hist.back()[n].z < roofTop + 1.0) || f.nodeMass(n) <= 0) continue;
                std::printf("node %u passes 30 m/s or rises over the roof at %.3f s; its last second:\n", n, k * frame);
                for (std::size_t h = hist.size() > 60 ? hist.size() - 60 : 0; h < hist.size(); ++h)
                    if (n < hist[h].size())
                        std::printf("  %.3f s  z %7.2f  vz %7.2f  |v| %7.2f  m %8.1f kg\n", (h + 1) * frame,
                                    hist[h][n].z, hist[h][n].vz, hist[h][n].v, hist[h][n].m);
                return 0;
            }
        }
        if (!roofRows.empty() && k % 60 == 0) {
            // Each row line's roof: how far down it has come and how far it leans out (y, away from the cut rows
            // is +), and how many of its nodes are still joined to the frame.
            std::printf("  roof at %.0f s:", k * frame);
            for (std::size_t j = 0; j < roofRows.size(); ++j) {
                double dz = 0, dy = 0;
                int n = 0;
                for (const std::uint32_t r : roofRows[j]) {
                    if (f.nodeMass(r) <= 0) continue;
                    dz += f.position(r).z() - model.nodes[r].pos.z();
                    dy += f.position(r).y() - model.nodes[r].pos.y();
                    ++n;
                }
                if (n) std::printf("  row %zu: down %.1f lean %.1f m", j, -dz / n, dy / n);
                else std::printf("  row %zu: gone", j);
            }
            std::printf("\n");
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
        for (std::size_t p = 0; p < model.panels.size(); ++p) panels += f.panelActive(p);
        const auto v = f.velocity(fn);
        int restless = 0;
        for (std::uint32_t n = 0; n < f.nodeCount(); ++n) restless += f.nodeMass(n) > 0 && f.velocity(n).norm() > ds.restSpeed;
        std::printf("%5.1f s  fastest node %4u %7.3f m/s (vz %6.1f, z %6.1f, %5.0f kg)  highest node %4u at %6.1f m"
                    "  %3d slabs  %d nodes moving%s\n",
                    k * frame, fn, fastest, v.z(), f.position(fn).z(), f.nodeMass(fn), tn, top, panels, restless,
                    f.atRest() ? "  at rest" : "");
        if (k * frame > 0.5) worstSpeed = std::max(worstSpeed, fastest), worstTop = std::max(worstTop, top);
    }
    double roof = 0;
    for (const Node& nd : model.nodes) roof = std::max(roof, nd.pos.z());
    std::printf("worst: %.1f m/s, highest %.1f m (the building is %.1f m)\n", worstSpeed, worstTop, roof);
    return 0;
}

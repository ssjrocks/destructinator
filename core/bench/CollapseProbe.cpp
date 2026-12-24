// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Collapse probe: the game's test block (4 x 4 bays, 10 floors, 9 m spans, 4 m storeys) with one ground column
// cut, run in 1/60 s frames as the game does. Prints, every half second, the fastest node and the highest one,
// so a collapse that throws parts of the frame about shows without the game.
//
// Usage: dc_collapse [seconds] [column i] [column j] [trace | follow N T] [concrete] [under=F] [walkup] [width=N]
//                    [floors=N] [bays=N] [rows=N] [wedge=N] [brace=N] [braceforce=MN] [beam=F] [reserve=F] [live=F]
//                    [ry=F] [nocut] [core] [cuty=F] [nodiaphragm] [joint=R] [gsa]
// concrete: the concrete tower. floors=N, bays=N: the tower's size (10 and 4 by default; the game's tallest is 30
// and 6). rows=N: cut every ground column in the first N rows (j < N) instead of one, and print each row line's
// roof every second (how far it has dropped and leans), to tell a block toppling from one coming straight down.
// wedge=N: a felling cut (row j's columns on storeys below N-j), with the same report.
// Trial lateral systems and strengths (TowerSpec): brace=N its bracing (1 core, 2 core and hat truss, 3 faces, 4 every
// bay; rows=N cuts the ground braces over the cut too), braceforce=MN what each brace is sized to carry, beam=F beams
// sized for F times their load, reserve=F the column reserve, live=F the live load present, ry=F the steel's expected
// strength over its nominal; nocut: nothing cut. core: a concrete core (TowerSpec::core); cuty=F cuts every ground column,
// wall strip and brace in front of y = F m, with the rows' report. nodiaphragm: slabs without their struts
// (TowerSpec::diaphragm off); joint=R the steel beams' connection rotation capacity; gsa: the floors loaded with
// 1.2 D + 0.5 L (GSA 2016, UFC 4-023-03), not the spec's analysis load. DC_EVENTS=1 prints failures every half second (by kind and role, and
// ground columns by row); DC_GROUND=1 the ground storey's column forces by row every 0.1 s for 3 s. under=F: designed for F times its loads, then loaded fully (under-designed).
// walkup: the brick walk-up instead; i is the wall (0 front, 1 right, 2 rear, 3 left), j the pier or strip, and
// width=N takes out N of them side by side from there.
// With trace, the first node to pass 30 m/s gets its last second printed frame by frame. With follow N T, node N
// is printed every frame for a second from T s.
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Structure/BlockDesigner.h"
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
    bool concrete = false, walkup = false, nocut = false, core = false, block = false, floorsSet = false, baysSet = false;
    bool diaphragm = true;
    double joint = -1;  // the steel beams' connection rotation capacity, rad (-1: the spec's)
    bool gsa = false;
    int cutStoreys = 1;  // block: how many storeys cuty= cuts, from the ground
    double cutY = -1, coreRho = 0, coreWall = 0;
    double under = 1.0;
    int width = 1, floors = 10, bays = 4, rows = 0, wedge = 0, bracing = 0;
    double beamFactor = 1.0, braceForce = 2.0, reserve = 0.0, live = -1.0, ry = 0.0;
    for (int a = 4; a < argc; ++a) {
        if (std::strcmp(argv[a], "concrete") == 0) concrete = true;
        if (std::strcmp(argv[a], "walkup") == 0) walkup = true;
        if (std::strcmp(argv[a], "nocut") == 0) nocut = true;
        if (std::strcmp(argv[a], "core") == 0) core = true;
        if (std::strcmp(argv[a], "nodiaphragm") == 0) diaphragm = false;
        if (std::strncmp(argv[a], "joint=", 6) == 0) joint = std::atof(argv[a] + 6);
        if (std::strcmp(argv[a], "gsa") == 0) gsa = true;
        if (std::strcmp(argv[a], "block") == 0) block = true;
        if (std::strncmp(argv[a], "storeys=", 8) == 0) cutStoreys = std::atoi(argv[a] + 8);
        if (std::strncmp(argv[a], "floors=", 7) == 0) floorsSet = true;
        if (std::strncmp(argv[a], "bays=", 5) == 0) baysSet = true;
        if (std::strncmp(argv[a], "cuty=", 5) == 0) cutY = std::atof(argv[a] + 5);
        if (std::strncmp(argv[a], "corerho=", 8) == 0) coreRho = std::atof(argv[a] + 8);
        if (std::strncmp(argv[a], "corewall=", 9) == 0) coreWall = std::atof(argv[a] + 9);
        if (std::strncmp(argv[a], "under=", 6) == 0) under = std::atof(argv[a] + 6);
        if (std::strncmp(argv[a], "width=", 6) == 0) width = std::atoi(argv[a] + 6);
        if (std::strncmp(argv[a], "floors=", 7) == 0) floors = std::atoi(argv[a] + 7);
        if (std::strncmp(argv[a], "bays=", 5) == 0) bays = std::atoi(argv[a] + 5);
        if (std::strncmp(argv[a], "rows=", 5) == 0) rows = std::atoi(argv[a] + 5);
        if (std::strncmp(argv[a], "wedge=", 6) == 0) wedge = std::atoi(argv[a] + 6);
        if (std::strncmp(argv[a], "beam=", 5) == 0) beamFactor = std::atof(argv[a] + 5);
        if (std::strncmp(argv[a], "reserve=", 8) == 0) reserve = std::atof(argv[a] + 8);
        if (std::strncmp(argv[a], "live=", 5) == 0) live = std::atof(argv[a] + 5);
        if (std::strncmp(argv[a], "ry=", 3) == 0) ry = std::atof(argv[a] + 3);
        if (std::strncmp(argv[a], "brace=", 6) == 0) bracing = std::atoi(argv[a] + 6);
        if (std::strncmp(argv[a], "braceforce=", 11) == 0) braceForce = std::atof(argv[a] + 11);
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
    } else if (block) {
        BlockSpec bs;
        if (floorsSet) bs.floors = floors;
        if (baysSet) bs.bays = bays;
        Block b = designBlock(bs);
        std::printf("block: %d storeys, %.0f x %.0f m, cross walls %.0f mm (%.0f %% of their design strength), %zu nodes, %zu "
                    "members, %.0f t\n",
                    b.spec.floors, b.spec.bays * b.spec.bay, b.spec.depth, 1e3 * b.thickness[0], 100 * b.wallUse,
                    b.model.nodes.size(), b.model.members.size(), mass(b.model) / 1e3);
        if (cutY >= 0) {
            for (int st = 0; st < cutStoreys; ++st)
                for (int w = 0; w < b.wallsPerStorey(); ++w)
                    for (int k = 0; k < b.wallCount(w); ++k) {
                        const std::uint32_t mi = b.wall(w, k, st);
                        if (mi != Block::kNone && b.model.nodes[b.model.members[mi].n0].pos.y() < cutY) cut.push_back(mi);
                    }
        } else if (b.wall(ci, cj, 0) != Block::kNone) {
            cut.push_back(b.wall(ci, cj, 0));
        }
        // Roof rows front to back: the cross walls' strip lines (the first and last on the front and back walls).
        const double roof = b.spec.floors * b.spec.storeyHeight, s = b.spec.depth / (b.strips - 1);
        roofRows.resize(static_cast<std::size_t>(b.strips));
        for (std::uint32_t nd = 0; nd < b.model.nodes.size(); ++nd) {
            const Eigen::Vector3d p = b.model.nodes[nd].pos;
            const double w = p.x() / b.spec.bay;
            if (std::abs(p.z() - roof) > 1e-6 || std::abs(w - std::round(w)) > 1e-6) continue;
            roofRows[static_cast<std::size_t>(std::lround(p.y() / s))].push_back(nd);
        }
        model = std::move(b.model);
    } else {
        TowerSpec spec = concrete ? concreteTowerSpec() : TowerSpec{};
        spec.baysX = spec.baysY = bays;
        spec.floors = floors;
        spec.span = 9.0;
        spec.storeyHeight = 4.0;
        spec.beamFactor = beamFactor;
        if (reserve > 0) spec.columnReserve = reserve;
        if (live >= 0) spec.liveFraction = live;
        if (ry > 0) spec.expectedYield = ry;
        spec.bracing = bracing;
        spec.braceForce = braceForce * 1e6;
        spec.core = core;
        spec.diaphragm = diaphragm;
        if (joint > 0) spec.connectionRotation = joint;
        if (coreRho > 0) spec.coreRebar = coreRho;
        if (coreWall > 0) spec.coreMinWall = coreWall;
        TowerSpec designed = spec;
        designed.deadLoad *= under;
        designed.liveLoad *= under;
        Tower t = concrete ? designConcreteTower(designed) : designSteelTower(designed);
        const double loadFactor = gsa ? (1.2 * spec.deadLoad + 0.5 * spec.liveLoad) / t.serviceLoad : 1.0 / under;
        for (const std::uint32_t b : t.beams) t.model.members[b].lineLoad *= loadFactor;
        const std::uint32_t someColumn = t.column(1, 1, 0) != Tower::kNone ? t.column(1, 1, 0) : t.column(1, 0, 0);
        const Section& col = t.model.sections[t.model.members[someColumn].section];
        const Section& beam = t.model.sections[t.model.members[t.beams[5]].section];
        double mass = 0;
        for (const Member& mem : t.model.members)
            mass += t.model.sections[mem.section].massPerLength * (t.model.nodes[mem.n1].pos - t.model.nodes[mem.n0].pos).norm();
        std::printf("%s tower: ground column %.2f x %.2f m, beam %.2f deep x %.2f m, frame %.0f t\n",
                    concrete ? "concrete" : "steel", col.depth, col.width, beam.depth, beam.width, mass / 1e3);
        if (!t.braces.empty()) {
            const Section& br = t.model.sections[t.model.members[t.braces[0]].section];
            std::printf("  %zu braces, %.2f m boxes, %.0f mm wall\n", t.braces.size(), br.depth, br.web * 1e3);
        }
        if (!t.walls.empty()) {
            double wallMass = 0;
            for (const std::vector<std::uint32_t>* v : {&t.walls, &t.bands})
                for (const std::uint32_t w : *v)
                    wallMass += t.model.sections[t.model.members[w].section].massPerLength *
                                (t.model.nodes[t.model.members[w].n1].pos - t.model.nodes[t.model.members[w].n0].pos).norm();
            std::printf("  core %.0f x %.0f m: walls %.0f mm at the ground, %.0f mm at the roof; %zu strips, %zu bands, %.0f t\n",
                        (t.coreI1 - t.coreI0) * t.spec.span, (t.coreJ1 - t.coreJ0) * t.spec.span, t.wallThickness.front() * 1e3,
                        t.wallThickness.back() * 1e3, t.walls.size(), t.bands.size(), wallMass / 1e3);
        }
        // cuty=F: every ground-storey column, wall strip and brace standing at y < F (model metres) is cut.
        if (cutY >= 0) {
            for (std::uint32_t mi = 0; mi < t.model.members.size(); ++mi) {
                const Member& mm = t.model.members[mi];
                const Eigen::Vector3d a = t.model.nodes[mm.n0].pos, b = t.model.nodes[mm.n1].pos;
                if (mm.role == MemberRole::Beam || std::min(a.z(), b.z()) > 0.1 || std::max(a.z(), b.z()) > t.spec.storeyHeight + 0.1)
                    continue;
                if (std::max(a.y(), b.y()) < cutY) cut.push_back(mi);
            }
            roofRows.resize(bays + 1);
            for (int j = 0; j <= bays; ++j)
                for (int i = 0; i <= bays; ++i) roofRows[j].push_back(t.node(i, j, floors));
        }
        if (rows > 0 || wedge > 0) {
            for (int j = 0; j < rows; ++j)
                for (int i = 0; i <= bays; ++i)
                    if (t.column(i, j, 0) != Tower::kNone) cut.push_back(t.column(i, j, 0));
            // Braces on the ground storey that stand on a cut row's ground nodes go too.
            for (const std::uint32_t b : t.braces) {
                const Member& mb = t.model.members[b];
                for (const std::uint32_t n : {mb.n0, mb.n1})
                    if (t.model.nodes[n].pos.z() < 0.1 && t.model.nodes[n].pos.y() < rows * t.spec.span - 1.0) {
                        cut.push_back(b);
                        break;
                    }
            }
            // A felling cut, as demolition crews make to tip a frame over: the front row's columns out on the first
            // N storeys, the next row's on N-1, and so on, so the front comes down first and the frame leans out.
            for (int j = 0; j < wedge; ++j)
                for (int s = 0; s < wedge - j; ++s)
                    for (int i = 0; i <= bays; ++i)
                        if (t.column(i, j, s) != Tower::kNone) cut.push_back(t.column(i, j, s));
            roofRows.resize(bays + 1);
            for (int j = 0; j <= bays; ++j)
                for (int i = 0; i <= bays; ++i) roofRows[j].push_back(t.node(i, j, floors));
        } else if (cutY < 0 && t.column(ci, cj, 0) != Tower::kNone) {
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
    if (const char* pf = std::getenv("DC_PARALLEL_FROM")) ds.parallelFrom = std::size_t(std::atol(pf));  // threads
    // DC_ROTCAP=R: steel connections' plastic rotation at fracture (rad; DynamicSettings::rotationCapacity).
    if (const char* rc = std::getenv("DC_ROTCAP")) ds.rotationCapacity = std::atof(rc);
    // Diagnostics: the node sleep threshold (m/s^2).
    if (const char* wa = std::getenv("DC_WAKE_ACC")) ds.wakeAcceleration = std::atof(wa);
    DynamicFrame f(model, ds);
    if (st.ok) f.startFromStatic(st);
    std::printf("  %zu nodes, %zu members; stable step %.3f ms\n", f.nodeCount(), f.memberCount(), 1e3 * f.stableStep());
    f.advance(0.2);
    if (nocut) cut.clear();
    for (const std::uint32_t c : cut) f.setMemberRemaining(c, 0.0);
    if (std::getenv("DC_FIRST")) {
        // Step by step for the first moments after the cut, every event with the member's actions at that step.
        static const char* kinds[] = {"released", "buckled", "crushed", "removed", "detached", "folded"};
        static const char* roles[] = {"column", "beam", "brace", "slab strut", "wall"};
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
    if (const char* fb = std::getenv("DC_FAST")) {
        // DC_FAST=V: every node the first time it passes V m/s (what it weighs and lies on), and every member that
        // leaves the frame faster than that (it goes on as debris at that speed). A fall from the roof gives 28.
        const double limit = std::atof(fb), tick = 1.0 / 960.0;
        std::vector<double> last(f.nodeCount(), 0.0);
        std::vector<char> said(f.nodeCount(), 0);
        int nodes = 0, born = 0;
        double top = 0;
        for (int k = 1; k * tick <= seconds; ++k) {
            f.advance(tick);
            last.resize(f.nodeCount(), 0.0);
            said.resize(f.nodeCount(), 0);
            for (std::uint32_t n = 0; n < f.nodeCount(); ++n) {
                const double v = f.velocity(n).norm();
                if (v > limit && !said[n]) {
                    said[n] = 1;
                    if (++nodes <= 20) {
                        const Eigen::Vector3d x = f.position(n), u = f.velocity(n);
                        std::printf("  %.4f s node %u %.1f -> %.1f m/s (%.1f %.1f %.1f) at (%.2f %.2f %.2f), %.1f kg + %.0f debris\n", f.time(), n,
                                    last[n], v, u.x(), u.y(), u.z(), x.x(), x.y(), x.z(), f.nodeMass(n), f.scaledMass(n));
                    }
                }
                last[n] = v;
                top = std::max(top, v);
            }
            for (const DynamicEvent& ev : f.takeEvents()) {
                if (ev.kind != DynamicEvent::Kind::Removed && ev.kind != DynamicEvent::Kind::Detached) continue;
                const double v = (0.5 * (ev.velocity[0] + ev.velocity[1])).norm();
                if (v <= limit) continue;
                if (++born <= 20)
                    std::printf("  %.4f s member %u leaves (%s) at %.1f m/s: ends node %u %.1f, node %u %.1f\n", ev.time, ev.member,
                                ev.kind == DynamicEvent::Kind::Detached ? "whole" : "removed", v, f.memberNode(ev.member, 0),
                                ev.velocity[0].norm(), f.memberNode(ev.member, 1), ev.velocity[1].norm());
            }
        }
        std::printf("  %d nodes over %.0f m/s (fastest %.1f), %d members left faster\n", nodes, limit, top, born);
        return 0;
    }
    if (std::getenv("DC_SHAPE")) {
        // DC_SHAPE=1: how far from flat and square each standing slab's corners get, and how fast its drawn plate (full
        // size, along the mean of its opposite edges) sweeps: the shape it had when an edge first passed 20, 40 and 80 m/s.
        struct Seen { Eigen::Matrix3d axes = Eigen::Matrix3d::Zero(); int band = 0; };
        std::vector<Seen> seen(model.panels.size());
        const double tick = 1.0 / 120.0;
        int over[3] = {};
        double fastest = 0;
        for (int k = 1; k * tick <= seconds; ++k) {
            f.advance(tick);
            f.takeEvents();
            for (std::size_t p = 0; p < model.panels.size(); ++p) {
                if (!f.panelActive(p)) continue;
                Eigen::Vector3d c[4], b[4];
                for (int j = 0; j < 4; ++j) c[j] = f.position(model.panels[p][j]), b[j] = model.nodes[model.panels[p][j]].pos;
                const Eigen::Vector3d X = 0.5 * (c[1] - c[0] + c[2] - c[3]), Y = 0.5 * (c[3] - c[0] + c[2] - c[1]);
                const double X0 = 0.5 * (b[1] - b[0] + b[2] - b[3]).norm(), Y0 = 0.5 * (b[3] - b[0] + b[2] - b[1]).norm();
                Eigen::Matrix3d A;
                A.col(0) = X.normalized();
                A.col(2) = X.cross(Y).normalized();
                A.col(1) = A.col(2).cross(A.col(0));
                if (!A.allFinite()) continue;
                Seen& e = seen[p];
                if (e.axes.squaredNorm() > 0) {
                    const double turn = Eigen::AngleAxisd(A * e.axes.transpose()).angle() / tick, sweep = turn * 0.5 * std::hypot(X0, Y0);
                    fastest = std::max(fastest, sweep);
                    const int band = sweep > 80 ? 3 : sweep > 40 ? 2 : sweep > 20 ? 1 : 0;
                    if (band > e.band) {
                        for (int q = e.band; q < band; ++q) ++over[q];
                        e.band = band;
                        double worst = 0;
                        for (int j = 0; j < 4; ++j)
                            for (int i = 0; i < j; ++i) worst = std::max(worst, std::abs((c[j] - c[i]).norm() / (b[j] - b[i]).norm() - 1));
                        std::printf("  %.3f s slab %zu: edge at %.0f m/s, %.1f rad/s; X %.2f and Y %.2f of built, a side or diagonal off by %.2f, warp %.2f\n",
                                    f.time(), p, sweep, turn, X.norm() / X0, Y.norm() / Y0, worst,
                                    0.5 * (c[0] + c[2] - c[1] - c[3]).norm() / std::min(X0, Y0));
                    }
                }
                e.axes = A;
            }
        }
        int up = 0;
        for (std::size_t p = 0; p < model.panels.size(); ++p) up += f.panelActive(p);
        std::printf("  slabs whose edge passed 20 m/s: %d, 40: %d, 80: %d; fastest %.0f m/s; %d of %zu slabs left\n", over[0], over[1], over[2], fastest,
                    up, model.panels.size());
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
    // Failure events per half second: [role 0 column / 1 beam / 2 brace][kind released ... folded][mode]; and
    // the columns that fail on each storey up to the fourth, by row line (y / span).
    int counts[5][6][6] = {};  // by role: column, beam, brace, wall, slab strut
    int byRow[4][16] = {};
    const bool events = std::getenv("DC_EVENTS") != nullptr;
    double roofTop = 0;
    for (const Node& nd : model.nodes) roofTop = std::max(roofTop, nd.pos.z());
    for (int k = 1; k * frame <= seconds + 1e-9; ++k) {
        f.advance(frame);
        for (const DynamicEvent& ev : f.takeEvents()) {
            const MemberRole role = model.members[ev.member].role;
            ++counts[role == MemberRole::Column ? 0 : role == MemberRole::Brace ? 2 : role == MemberRole::Wall ? 3 : role == MemberRole::SlabStrip ? 4 : 1]
                    [int(ev.kind)][int(ev.mode)];
            if (role == MemberRole::Column && ev.kind != DynamicEvent::Kind::Detached && ev.kind != DynamicEvent::Kind::Removed) {
                const Eigen::Vector3d p0 = model.nodes[model.members[ev.member].n0].pos;
                const int storey = int(std::lround(p0.z() / 4.0)), row = int(std::lround(p0.y() / 9.0));
                if (storey >= 0 && storey < 4 && row >= 0 && row < 16) ++byRow[storey][row];
            }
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
        // DC_GROUND: the ground storey's columns by row line every 0.1 s for the first 3 s: their summed axial
        // force (MN, + tension) and the highest utilisation among them.
        if (const char* bandAt = std::getenv("DC_ACROSS"); bandAt && k % 6 == 0 && k * frame <= 2.0 + 1e-9) {
            // DC_ACROSS=x,y: the members of the wall line x that cross y (a tear line), floor by floor.
            double bx = 0, by = 0;
            std::sscanf(bandAt, "%lf,%lf", &bx, &by);
            std::printf("  %.2f s across y %.1f at x %.1f:", k * frame, by, bx);
            for (std::uint32_t mi = 0; mi < f.memberCount(); ++mi) {
                const auto& p0 = model.nodes[model.members[mi].n0].pos;
                const auto& p1 = model.nodes[model.members[mi].n1].pos;
                if (std::abs(p0.x() - bx) > 1e-3 || std::abs(p1.x() - bx) > 1e-3) continue;
                if ((p0.y() - by) * (p1.y() - by) >= 0) continue;
                const DynamicMemberState& ms = f.member(mi);
                if (ms.failed) {
                    std::printf("  z%.0f gone", p0.z());
                    continue;
                }
                std::printf("  z%.0f N%.0f M%.0f/%.0f h%.3f/%.3f", p0.z(), ms.axial / 1e3, ms.mz[0] / 1e3, ms.mz[1] / 1e3,
                            std::hypot(ms.hinge[0].y, ms.hinge[0].z), std::hypot(ms.hinge[1].y, ms.hinge[1].z));
            }
            std::printf("\n");
        }
        if (std::getenv("DC_GROUND") && k % 6 == 0 && k * frame <= 3.0 + 1e-9) {
            double sum[16] = {}, worst[16] = {};
            for (std::uint32_t mi = 0; mi < f.memberCount(); ++mi) {
                const Member& mem = model.members[mi];
                if (mem.role != MemberRole::Column || f.member(mi).failed) continue;
                const Eigen::Vector3d p0 = model.nodes[mem.n0].pos;
                if (p0.z() > 0.1) continue;
                const int row = int(std::lround(p0.y() / 9.0));
                if (row < 0 || row >= 16) continue;
                sum[row] += f.member(mi).axial / 1e6;
                worst[row] = std::max(worst[row], f.member(mi).utilisation);
            }
            std::printf("  %.1f s ground rows:", k * frame);
            for (int r = 0; r < 16; ++r)
                if (sum[r] != 0) std::printf("  %d: %.0f MN %.2f", r, sum[r], worst[r]);
            std::printf("\n");
        }
        if (events && k % 30 == 0) {
            static const char* kinds[] = {"released", "buckled", "crushed", "removed", "detached", "folded"};
            std::printf("  events to %.1f s:", k * frame);
            static const char* roles[] = {"column", "beam", "brace", "wall", "slab strut"};
            for (int r = 0; r < 5; ++r)
                for (int kd = 0; kd < 6; ++kd)
                    for (int md = 0; md < 6; ++md)
                        if (counts[r][kd][md])
                            std::printf("  %s %s %s %d", roles[r], kinds[kd], toString(FailureMode(md)), counts[r][kd][md]);
            std::printf("\n");
            for (int level = 0; level < 4; ++level) {
                bool any = false;
                for (int row = 0; row < 16; ++row) any |= byRow[level][row] != 0;
                if (!any) continue;
                std::printf("    columns failing on storey %d by row:", level);
                for (int row = 0; row < 16; ++row)
                    if (byRow[level][row]) std::printf("  %d: %d", row, byRow[level][row]);
                std::printf("\n");
            }
            std::memset(counts, 0, sizeof counts);
            std::memset(byRow, 0, sizeof byRow);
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

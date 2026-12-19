// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Collapse probe: the game's test block (4 x 4 bays, 10 floors, 9 m spans, 4 m storeys) with one ground column
// cut, run in 1/60 s frames as the game does. Prints, every half second, the fastest node and the highest one,
// so a collapse that throws parts of the frame about shows without the game.
//
// Usage: dc_collapse [seconds] [column i] [column j] [trace]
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
    TowerSpec spec;
    spec.baysX = spec.baysY = 4;
    spec.floors = 10;
    spec.span = 9.0;
    spec.storeyHeight = 4.0;
    const Tower t = designSteelTower(spec);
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
    for (int k = 1; k * frame <= seconds + 1e-9; ++k) {
        f.advance(frame);
        if (follow && k * frame >= followFrom && k * frame < followFrom + 1.0 && followNode < f.nodeCount()) {
            const auto x = f.position(followNode), v = f.velocity(followNode);
            std::printf("  %.3f s  node %u  x (%.3f %.3f %.3f)  v (%.2f %.2f %.2f)  m %.1f\n", k * frame, followNode,
                        x.x(), x.y(), x.z(), v.x(), v.y(), v.z(), f.nodeMass(followNode));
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

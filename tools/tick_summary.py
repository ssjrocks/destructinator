#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Where a benchmark's game-thread time went: the slow-tick lines of a building (its solver, by phase, and the sync
# to meshes and the debris world) and of the debris world (Jolt and the rest), median per 5 s window of the bench.
#   tools/tick_summary.py build/logs/game.log [BUILDING, default DestructBuilding_3] [BENCH NAME, default drop30]
import re
import statistics as st
import sys

log = open(sys.argv[1], errors="replace").read().splitlines()
building = sys.argv[2] if len(sys.argv) > 2 else "DestructBuilding_3"
bench = sys.argv[3] if len(sys.argv) > 3 else "drop30"
start = next((i for i, l in enumerate(log) if re.search(r"DcScript: bench [0-9.]+ " + re.escape(bench) + r"\b", l)), 0)
end = next((i for i, l in enumerate(log) if f"DcBench {bench}:" in l), len(log))
log = log[start:end]


def stamp(line):
    m = re.match(r"\[\d+\.\d+\.\d+-(\d+)\.(\d+)\.(\d+):(\d+)\]", line)
    if not m:
        return None
    h, mi, s, ms = map(int, m.groups())
    return h * 3600 + mi * 60 + s + ms / 1000


t0 = next(t for t in map(stamp, log) if t is not None)
tower = re.compile(re.escape(building) + r": slow tick ([0-9.]+) ms: colours ([0-9.]+), solver ([0-9.]+) \(([0-9]+) steps: members ([0-9]+) us, "
                   r"topology ([0-9]+), slab grid ([0-9]+), slab search ([0-9]+), nodes ([0-9]+), rest ([0-9]+)[;)].*?debris ([0-9.]+).*sync ([0-9.]+)")
debris = re.compile(r"LogDestructDebris: slow tick ([0-9.]+) ms: step ([0-9.]+) \(([0-9]+) steps, ([0-9]+) pieces, ([0-9]+) moving, ([0-9]+) bodies "
                    r"awake, ([0-9]+) solids moved: send ([0-9.]+), Jolt ([0-9.]+), read ([0-9.]+), loads ([0-9.]+).*loads out ([0-9.]+), redraw ([0-9.]+)")
b, d = {}, {}
for line in log:
    t = stamp(line)
    if t is None:
        continue
    w = int((t - t0) // 5)
    if m := tower.search(line):
        b.setdefault(w, []).append([float(x) for x in m.groups()])
    if m := debris.search(line):
        d.setdefault(w, []).append([float(x) for x in m.groups()])


def med(rows, i):
    return st.median(r[i] for r in rows)


for w in sorted(set(b) | set(d)):
    out = f"{w * 5:3d}-{w * 5 + 5:3d} s:"
    if w in b:
        x = b[w]
        out += (f" building {med(x, 0):.1f} (solver {med(x, 2):.1f}: {med(x, 3):.0f} steps x members {med(x, 4):.0f} grid {med(x, 6):.0f} "
                f"search {med(x, 7):.0f} nodes {med(x, 8):.0f} rest {med(x, 9):.0f} us; debris {med(x, 10):.1f}, sync {med(x, 11):.1f})")
    if w in d:
        x = d[w]
        out += (f" | debris world {med(x, 0):.1f} (Jolt {med(x, 8):.1f}, send {med(x, 7):.1f}, read {med(x, 9):.1f}, loads {med(x, 10):.1f}; "
                f"{med(x, 3):.0f} pieces, {med(x, 4):.0f} moving, {med(x, 5):.0f} bodies awake, {med(x, 6):.0f} solids moved)")
    print(out)

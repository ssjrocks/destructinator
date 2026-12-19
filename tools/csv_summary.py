#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Summarise Unreal CSV profiler captures (Saved/Profiling/CSV/*.csv): median and 99th percentile of the
frame, the game/render/RHI threads and the GPU, then the costliest other stats by median.
    tools/csv_summary.py FILE.csv [FILE.csv ...] [--top 15] [--worst]
--worst also lists the costliest stats of the slowest frame (a hitch).
"""
import csv
import statistics
import sys


def pct(values, p):
    v = sorted(values)
    return v[min(len(v) - 1, int(p * (len(v) - 1)))]


def summarise(path, top, worst=False):
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    header = rows[0]
    data = []
    for r in rows[1:]:
        if len(r) != len(header):  # the trailing header copy and metadata rows
            continue
        try:
            float(r[header.index("FrameTime")])
        except ValueError:
            continue
        data.append(r)
    cols = {}
    for i, name in enumerate(header):
        try:
            cols[name] = [float(r[i]) for r in data]
        except ValueError:
            pass
    print(f"{path}: {len(data)} frames")
    main = ["FrameTime", "GameThreadTime", "RenderThreadTime", "RHIThreadTime", "GPUTime"]
    for name in main:
        if name in cols:
            print(f"  {name:<40} p50 {pct(cols[name], 0.5):8.2f}  p99 {pct(cols[name], 0.99):8.2f} ms")
    # Timings only (the Exclusive/ stats, in ms); waits are where a thread sat idle, not work.
    rest = [(statistics.median(v), n) for n, v in cols.items()
            if n.startswith("Exclusive/") and "EventWait" not in n and "Idle" not in n]
    rest.sort(reverse=True)
    print("  costliest stats (median ms):")
    for med, n in rest[:top]:
        print(f"    {n:<60} {med:8.2f}")
    if worst and "FrameTime" in cols:
        i = max(range(len(data)), key=lambda k: cols["FrameTime"][k])
        print(f"  slowest frame: #{i}, {cols['FrameTime'][i]:.2f} ms; its costliest stats:")
        stats = sorted(((v[i], n) for n, v in cols.items()
                        if n.startswith("Exclusive/") and "EventWait" not in n and "Idle" not in n), reverse=True)
        for v, n in stats[:top]:
            print(f"    {n:<60} {v:8.2f}")


def main():
    args = sys.argv[1:]
    top = 15
    if "--top" in args:
        i = args.index("--top")
        top = int(args[i + 1])
        del args[i:i + 2]
    worst = "--worst" in args
    args = [a for a in args if a != "--worst"]
    for p in args:
        summarise(p, top, worst)


if __name__ == "__main__":
    main()

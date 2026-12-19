#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
"""Summarise Unreal CSV profiler captures (Saved/Profiling/CSV/*.csv): median and 99th percentile of the
frame, the game/render/RHI threads and the GPU, then the costliest other stats by median.
    tools/csv_summary.py FILE.csv [FILE.csv ...] [--top 15] [--worst] [--benches]
--worst also lists the costliest stats of the slowest frame (a hitch).
--benches summarises each script bench separately: the frames between the game's "bench NAME start" and
"bench NAME end" events. Run one capture across all of a script's benches (starting and stopping the profiler
costs ~50 ms in one frame, and a capture started right after another can miss frames).
"""
import csv
import statistics
import sys


def pct(values, p):
    v = sorted(values)
    return v[min(len(v) - 1, int(p * (len(v) - 1)))]


def read(path):
    """The header and the frame rows, each with the events that happened in it (as a list of texts).
    New stats add columns during a capture, so the full header is the one written at the end
    ([HasHeaderRowAtEnd]); earlier rows are shorter and their missing stats count as 0."""
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    end = next((i for i in range(len(rows) - 1, 0, -1) if rows[i] and rows[i][0] == "EVENTS"), None)
    header = rows[end] if end else rows[0]
    out = []
    for r in rows[1:end] if end else rows[1:]:
        if not r or r[0].startswith("["):  # metadata
            continue
        events = [e.split("##")[0] for e in r[0].split(";")] if r[0] else []
        if len(r) > len(header):
            continue
        r = r + ["0"] * (len(header) - len(r))
        try:
            float(r[header.index("FrameTime")])
        except ValueError:
            continue
        out.append((r, events))
    return header, out


def summarise(path, top, worst=False, benches=False):
    header, frames = read(path)
    if not benches:
        report(path, header, [r for r, _ in frames], top, worst)
        return
    name, seg = None, []
    for r, events in frames:
        for e in events:
            if e.startswith("bench ") and e.endswith(" start"):
                name, seg = e[6:-6], []
            elif e.startswith("bench ") and e.endswith(" end") and name:
                report(f"{path} [{name}]", header, seg, top, worst)
                name = None
        if name:
            seg.append(r)


def report(title, header, data, top, worst):
    if not data:
        print(f"{title}: no frames")
        return
    cols = {}
    for i, name in enumerate(header):
        try:
            cols[name] = [float(r[i]) for r in data]
        except ValueError:
            pass
    print(f"{title}: {len(data)} frames")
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
    benches = "--benches" in args
    args = [a for a in args if a not in ("--worst", "--benches")]
    for p in args:
        summarise(p, top, worst, benches)


if __name__ == "__main__":
    main()

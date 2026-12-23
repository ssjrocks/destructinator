#!/usr/bin/env python3
"""Where a bench's frame time goes: medians of the frame, game thread, render thread, RHI thread and GPU times in each
`bench NAME` window of a csvprofile capture (Saved/Profiling/CSV/*.csv, from `exec csvprofile start` in the script).

    python3 -I tools/scripts/bench_split.py [capture.csv]    (default: the newest capture)
"""
import csv
import glob
import os
import statistics
import sys

COLS = ["FrameTime", "GameThreadTime", "RenderThreadTime", "RHIThreadTime", "GPUTime"]


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    path = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.join(root, "Saved/Profiling/CSV/*.csv")),
                                                       key=os.path.getmtime)
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    # Stats that appear during the capture add columns: the full header is the one at the end, if there is one.
    head = rows[-2] if rows[-1] and rows[-1][0].startswith("[HasHeaderRowAtEnd]") else rows[0]
    idx = {c: head.index(c) for c in COLS + ["EVENTS"] if c in head}
    windows, name, frames = [], None, []
    for r in rows[1:]:
        if r == head or r == rows[0] or not r or r[0].startswith("["):
            continue  # the headers and the metadata at the end
        for ev in r[idx["EVENTS"]].split(";"):
            ev = ev.split("##")[0].strip()  # events carry "##" and a time
            if ev.startswith("bench ") and ev.endswith(" start"):
                name, frames = ev[6:-6], []
            elif ev.startswith("bench ") and ev.endswith(" end") and name:
                windows.append((name, frames))
                name = None
        if name is not None:
            try:
                frames.append([float(r[idx[c]]) if c in idx else float("nan") for c in COLS])
            except (ValueError, IndexError):
                pass
    print("%s\n%-20s %7s  %s" % (os.path.basename(path), "bench", "frames", "  ".join("%8s" % c[:8] for c in COLS)))
    for name, fr in windows:
        med = [statistics.median(v[i] for v in fr) for i in range(len(COLS))] if fr else []
        print("%-20s %7d  %s" % (name, len(fr), "  ".join("%8.2f" % m for m in med)))


if __name__ == "__main__":
    main()

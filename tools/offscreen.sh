#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Runs an Unreal program (editor commandlet, editor, or packaged game) so that nothing can appear on screen
# and it can't get in the way of a game being played on this PC:
#   - on an invisible Xvfb display;
#   - in its own cgroup scope with a RAM cap and no swap, at nice 10 with low CPU and IO weight (as
#     ~/.local/bin/heavy does), so only the run dies if it overruns;
#   - it refuses to start while a game is on the GPU (tools/gpu-free.sh), checks again every 10 s while it
#     runs, and kills the whole run (SIGKILL: no crash reports) as soon as one appears.
# Rendering runs should also pass Unreal's -RenderOffscreen and cap the frame rate (-ExecCmds="t.MaxFPS 30").
# -nullrhi runs don't use the GPU: pass --no-gpu to skip the GPU checks for them.
#
#   tools/offscreen.sh [--mem 32G] [--size 1600x900] [--no-gpu] -- CMD ARGS...
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
mem=32G
size=1600x900
gpu=1
while [[ $# -gt 0 && $1 != -- ]]; do
    case $1 in
        --mem) mem=$2; shift 2 ;;
        --size) size=$2; shift 2 ;;
        --no-gpu) gpu=0; shift ;;
        *) echo "offscreen.sh: unknown option $1" >&2; exit 2 ;;
    esac
done
[[ ${1:-} == -- ]] && shift
[[ $# -gt 0 ]] || { echo "usage: offscreen.sh [--mem 32G] [--size WxH] [--no-gpu] -- CMD..." >&2; exit 2; }

if (( gpu )); then
    "$here/gpu-free.sh" || { echo "offscreen.sh: not starting a GPU run now." >&2; exit 3; }
fi

unit="destructinator-run-$$"
systemd-run --user --scope --quiet --unit="$unit" \
    -p MemoryMax="$mem" -p MemorySwapMax=0 -p CPUWeight=20 -p IOWeight=20 -p OOMPolicy=kill -- \
    nice -n $((10 - $(nice))) xvfb-run -a -s "-screen 0 ${size}x24 -nolisten tcp" "$@" &
pid=$!

guard() {
    while kill -0 "$pid" 2>/dev/null; do
        sleep 10
        if (( gpu )) && ! msg=$("$here/gpu-free.sh" 2>&1); then
            echo "offscreen.sh: $msg; stopping the run." >&2
            systemctl --user kill --signal=KILL "$unit.scope" 2>/dev/null || true
            return
        fi
    done
}
guard &
guard_pid=$!

status=0
wait "$pid" || status=$?
kill "$guard_pid" 2>/dev/null || true
exit "$status"

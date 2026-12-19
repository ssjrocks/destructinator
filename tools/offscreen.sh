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
# WAYLAND_DISPLAY is removed and SDL is told to use X11: Unreal's SDL3 prefers Wayland when it can reach
# the desktop's compositor, and its window would open on the real screens.
# --stall LOG:MIN also kills the run if LOG hasn't grown for MIN minutes (a hung editor, an unseen dialog).
#
#   tools/offscreen.sh [--mem 32G] [--size 1600x900] [--no-gpu] [--stall LOG:MIN] -- CMD ARGS...
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
mem=32G
size=1600x900
gpu=1
stall_log=""
stall_min=0
while [[ $# -gt 0 && $1 != -- ]]; do
    case $1 in
        --mem) mem=$2; shift 2 ;;
        --size) size=$2; shift 2 ;;
        --no-gpu) gpu=0; shift ;;
        --stall) stall_log=${2%:*}; stall_min=${2##*:}; shift 2 ;;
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
    nice -n $((10 - $(nice))) env -u WAYLAND_DISPLAY SDL_VIDEODRIVER=x11 \
    xvfb-run -a -s "-screen 0 ${size}x24 -nolisten tcp" "$@" &
pid=$!

stop_run() {
    echo "offscreen.sh: $1; stopping the run." >&2
    systemctl --user kill --signal=KILL "$unit.scope" 2>/dev/null || true
}

guard() {
    local last_size=-1 still=0
    while kill -0 "$pid" 2>/dev/null; do
        sleep 10
        if (( gpu )) && ! msg=$("$here/gpu-free.sh" 2>&1); then
            stop_run "$msg"
            return
        fi
        if [[ -n $stall_log ]]; then
            local size
            size=$(stat -c %s "$stall_log" 2>/dev/null || echo 0)
            if (( size == last_size )); then still=$((still + 10)); else still=0; fi
            last_size=$size
            if (( still >= stall_min * 60 )); then
                stop_run "$stall_log hasn't grown for $stall_min minutes"
                return
            fi
        fi
    done
}
guard &
guard_pid=$!

status=0
wait "$pid" || status=$?
kill "$guard_pid" 2>/dev/null || true
exit "$status"

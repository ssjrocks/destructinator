#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Runs the game from the editor build (-game) on an invisible display (tools/offscreen.sh: capped, nice 10,
# stopped if a game appears on the GPU), sound off, frame rate capped. Log: build/logs/game.log
#   tools/game.sh [--mem 24G] [--size 1920x1080] [--fps 30|0] [--map /Game/Maps/TestBlock] [--no-present] [extra args...]
# --no-present renders without presenting to the window (-RenderOffscreen). Use it for frame-time benchmarks:
# NVIDIA's Vulkan driver can't present to Xvfb directly and copies each frame through the X socket
# (xcb_put_image), about 40 ms a frame at 1080p, which would swamp the game's own time.
# Drive it with a test script (see Source/DestructGame/Public/DestructGameMode.h):
#   tools/game.sh -DcScriptFile=tools/scripts/test_block.txt
# Screenshots land in Saved/Screenshots, benchmarks in Saved/Bench.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
UE_ROOT=${UE_ROOT:-$HOME/Games/UnrealEngine/UE_5.9.0}
editor=$UE_ROOT/Engine/Binaries/Linux/UnrealEditor
[[ -x $editor ]] || { echo "game.sh: no editor at $editor" >&2; exit 1; }
mem=24G size=1920x1080 fps=30 map=/Game/Maps/TestBlock
extra=()
while [[ $# -gt 0 ]]; do
    case $1 in
        --mem) mem=$2; shift 2 ;;
        --size) size=$2; shift 2 ;;
        --fps) fps=$2; shift 2 ;;
        --map) map=$2; shift 2 ;;
        --no-present) extra+=(-RenderOffscreen); shift ;;
        *) extra+=("$1"); shift ;;
    esac
done
w=${size%x*} h=${size#*x}
mkdir -p "$root/build/logs"
log=$root/build/logs/game.log
: > "$log"
# fps 0: uncapped, vsync off (frame-time benchmarks).
exec "$root/tools/offscreen.sh" --mem "$mem" --size "$size" --stall "$log:10" -- \
    "$editor" "$root/Destructinator.uproject" "$map" -game -vulkan -unattended -nosplash -nosound -windowed \
    -ResX="$w" -ResY="$h" -log -stdout -FullStdOutLogOutput -ExecCmds="t.MaxFPS $fps, r.VSync 0" \
    "${extra[@]}" >> "$log" 2>&1

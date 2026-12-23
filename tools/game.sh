#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Runs the game from the editor build (-game) on an invisible display (tools/offscreen.sh: capped, nice 10,
# stopped if a game appears on the GPU), sound off, frame rate capped. Log: build/logs/game.log
#   tools/game.sh [--mem 24G] [--size 1920x1080] [--fps 30|0] [--map /Game/Maps/TestBlock] [--no-present | --nullrhi] [extra args...]
# Reports and the update check are off unless --reports (sends real reports: release builds only have a server)
# or --update-check (asks GitHub even in scripted runs) is given.
# --packaged runs the packaged game (tools/package.sh) instead; its Saved folder is build/package/Linux/Destructinator/Saved.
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
mem=24G size=1920x1080 fps=30 map=/Game/Maps/TestBlock nullrhi=0 packaged=0 reports=0 update=0
extra=()
while [[ $# -gt 0 ]]; do
    case $1 in
        --mem) mem=$2; shift 2 ;;
        --size) size=$2; shift 2 ;;
        --fps) fps=$2; shift 2 ;;
        --map) map=$2; shift 2 ;;
        --no-present) extra+=(-RenderOffscreen); shift ;;
        --nullrhi) nullrhi=1; shift ;;
        --packaged) packaged=1; shift ;;
        --reports) reports=1; shift ;;
        --update-check) update=1; shift ;;
        *) extra+=("$1"); shift ;;
    esac
done
w=${size%x*} h=${size#*x}
mkdir -p "$root/build/logs"
log=${GAME_LOG:-$root/build/logs/game.log}  # (GAME_LOG: runs side by side each need their own)
: > "$log"
# fps 0: uncapped, vsync off (frame-time benchmarks). --nullrhi: no rendering and no GPU (logic tests).
gpu=()
(( nullrhi )) && { gpu=(--no-gpu); extra+=(-nullrhi); }
(( reports )) || extra+=(-NoAppReports)
(( update )) && extra+=(-DcUpdateCheck) || extra+=(-NoUpdateCheck)
if (( packaged )); then
    cmd=("$root/build/package/Linux/Destructinator.sh" "$map")
    [[ -x ${cmd[0]} ]] || { echo "game.sh: no packaged game (run tools/package.sh)" >&2; exit 1; }
else
    cmd=("$editor" "$root/Destructinator.uproject" "$map" -game)
fi
# No core dumps: a crashing test run would otherwise leave apport a dump of several GB.
exec "$root/tools/offscreen.sh" "${gpu[@]}" --mem "$mem" --size "$size" --stall "$log:10" -- \
    prlimit --core=0 -- "${cmd[@]}" -vulkan -unattended -nosplash -nosound -windowed \
    -ResX="$w" -ResY="$h" -log -stdout -FullStdOutLogOutput -ExecCmds="t.MaxFPS $fps, r.VSync 0" \
    "${extra[@]}" >> "$log" 2>&1

#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Runs the Unreal editor on the project on an invisible display (tools/offscreen.sh: capped, nice 10,
# stopped if a game appears on the GPU), with sound off and the frame rate capped. Log: build/logs/editor.log
#   tools/editor.sh [--shaders | --script FILE.py] [--nullrhi] [--mem 40G] [extra editor args...]
# Unreal 5.9's built-in MCP server (port 8000) stays off in these runs.
# --shaders: quit by itself once shader compiling is done (tools/editor/quit_when_shaders_done.py).
# --script: run an editor Python script (e.g. tools/editor/make_content.py); the editor quits when it returns.
# --nullrhi: no rendering and no GPU (content scripts that only make assets, e.g. make_kit.py; fine while a game runs).
# UE_ROOT picks the engine (default ~/Games/UnrealEngine/UE_5.9.0).
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
UE_ROOT=${UE_ROOT:-$HOME/Games/UnrealEngine/UE_5.9.0}
editor=$UE_ROOT/Engine/Binaries/Linux/UnrealEditor
[[ -x $editor ]] || { echo "editor.sh: no editor at $editor" >&2; exit 1; }
mem=40G
extra=()
gpu=()
while [[ $# -gt 0 ]]; do
    case $1 in
        --shaders) extra+=("-ExecutePythonScript=$root/tools/editor/quit_when_shaders_done.py"); shift ;;
        --script) extra+=("-ExecutePythonScript=$(realpath "$2")"); shift 2 ;;
        --mem) mem=$2; shift 2 ;;
        --nullrhi) extra+=(-nullrhi); gpu=(--no-gpu); shift ;;
        *) extra+=("$1"); shift ;;
    esac
done
mkdir -p "$root/build/logs"
log=$root/build/logs/editor.log
: > "$log"
# A log that stops growing for 15 minutes means a hang or a dialog nobody can see.
exec "$root/tools/offscreen.sh" "${gpu[@]}" --mem "$mem" --size 1600x900 --stall "$log:15" -- \
    "$editor" "$root/Destructinator.uproject" -vulkan -unattended -nosplash -nosound -windowed \
    -ResX=1600 -ResY=900 -log -stdout -FullStdOutLogOutput -ExecCmds="t.MaxFPS 30" \
    "-ini:EditorPerProjectUserSettings:[/Script/ModelContextProtocol.ModelContextProtocolSettings]:bAutoStartServer=False" \
    "${extra[@]}" \
    >> "$log" 2>&1

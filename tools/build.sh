#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Builds the editor (default) or the game for Linux with Unreal Build Tool, in a capped cgroup at nice 10
# (~/.local/bin/heavy) so a big compile can't freeze the desktop.
#   tools/build.sh [editor|game] [Development|DebugGame|Shipping]
# UE_ROOT picks the engine (default ~/Games/UnrealEngine/UE_5.9.0).
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
UE_ROOT=${UE_ROOT:-$HOME/Games/UnrealEngine/UE_5.9.0}
kind=${1:-editor}
config=${2:-Development}
case $kind in
    editor) target=DestructinatorEditor ;;
    game) target=Destructinator ;;
    *) echo "usage: build.sh [editor|game] [Development|DebugGame|Shipping]" >&2; exit 2 ;;
esac
[[ -x $UE_ROOT/Engine/Build/BatchFiles/Linux/Build.sh ]] || { echo "build.sh: no engine at $UE_ROOT" >&2; exit 1; }
# Unreal's .NET tools match every folder name ignoring case, on Linux too, and take the first match: with
# both ~/Games and ~/games present they look for the engine in the wrong one and crash. Catch that here.
for p in "$UE_ROOT/Engine/Binaries/DotNET" "$root/Source"; do
    d=$p
    while [[ $d != / ]]; do
        parent=$(dirname "$d") name=$(basename "$d")
        if dup=$(ls -a "$parent" | grep -ix -- "$name" | grep -vx -- "$name"); then
            echo "build.sh: $parent has both '$name' and '$dup'. Unreal's build tools ignore case in paths" \
                 "and will pick the wrong one; rename or remove one of them." >&2
            exit 1
        fi
        d=$parent
    done
done
# Up to 16 compiler processes at about 1.5 GB each fit the 32 GB cap.
# -NoUBA: the build accelerator runs a #!/bin/sh script found on PATH as "sh NAME", without the script's path, so a
# script standing in for a tool fails ("/bin/sh: 0: cannot open rm" at the link step's rm: Claude Code's shell has
# such a stand-in for rm first on PATH). UBT's plain local executor runs it normally.
exec heavy -m 32G -- "$UE_ROOT/Engine/Build/BatchFiles/Linux/Build.sh" "$target" Linux "$config" \
    -Project="$root/Destructinator.uproject" -WaitMutex -NoHotReload -MaxParallelActions=16 -NoUBA

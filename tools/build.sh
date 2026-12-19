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
# Up to 16 compiler processes at about 1.5 GB each fit the 32 GB cap.
exec heavy -m 32G -- "$UE_ROOT/Engine/Build/BatchFiles/Linux/Build.sh" "$target" Linux "$config" \
    -Project="$root/Destructinator.uproject" -WaitMutex -NoHotReload -MaxParallelActions=16

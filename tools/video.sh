#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Renders a game script that uses `record` offscreen and turns its frames into an MP4.
#   tools/video.sh SCRIPT OUT.mp4 [game.sh arguments...]
# Refuses while a game is using the GPU (offscreen.sh checks), deletes the frames afterwards.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
script="$(realpath "$1")" out="$(realpath -m "$2")"
shift 2
# The editor binary run as the game writes to LinuxEditor, a packaged build to Linux.
rm -f "$root"/Saved/Screenshots/Linux{,Editor}/MovieFrame*.png
"$root/tools/game.sh" -DcScriptFile="$script" "$@"
frames="$root/Saved/Screenshots/LinuxEditor"
ls "$frames"/MovieFrame*.png >/dev/null 2>&1 || frames="$root/Saved/Screenshots/Linux"
n=$(ls "$frames"/MovieFrame*.png 2>/dev/null | wc -l)
[ "$n" -gt 0 ] || { echo "video.sh: no frames were recorded (see build/logs/game.log)" >&2; exit 1; }
mkdir -p "$(dirname "$out")"
ffmpeg -loglevel error -y -framerate 30 -pattern_type glob -i "$frames/MovieFrame*.png" \
    -c:v libx264 -pix_fmt yuv420p -crf 20 -preset slow -movflags +faststart "$out"
rm -f "$frames"/MovieFrame*.png
echo "video.sh: $n frames -> $out"

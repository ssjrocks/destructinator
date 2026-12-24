#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Exit 1 (and say which) if a game seems to be running on the GPU: any Windows program (.exe, whatever its
# size: a game can hold only 2 GB), a native game or emulator (RetroArch held 422 MiB), or any other process
# holding over 4 GiB of video memory, except our own Unreal processes: those on an invisible display, which
# tools/offscreen.sh starts without WAYLAND_DISPLAY. One that has it is on the desktop: someone is playing. Reads nvidia-smi's full process table, which also lists graphics-only (G) processes that
# --query-compute-apps leaves out. Exit 0 if the GPU is free for a test run.
set -uo pipefail
command -v nvidia-smi >/dev/null || exit 0
own='UnrealEditor|Destructinator|ShaderCompileWorker|UnrealTraceServer|xvfb-run|Xvfb'
games='retroarch|dolphin-emu|pcsx2|rpcs3|duckstation|ppsspp|ryujinx|yuzu|citra|lime3ds|azahar|cemu|xemu|xenia|mame|mednafen|mgba|melonds|flycast|shadps4|steamapps/common|/Games/|gamescope'
busy=""
while read -r pid mib; do
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | cut -c1-400)
    [[ -z $cmd ]] && continue
    if [[ $cmd =~ $own ]]; then
        tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -q '^WAYLAND_DISPLAY=' || continue
        busy="pid $pid, ${mib} MiB, on the desktop: ${cmd:0:100}"
        break
    fi
    shopt -s nocasematch
    if [[ $cmd =~ \.exe || $cmd =~ $games ]] || (( mib > 4096 )); then
        busy="pid $pid, ${mib} MiB: ${cmd:0:100}"
        break
    fi
    shopt -u nocasematch
done < <(nvidia-smi | awk '/Processes:/ { p = 1 } p && $5 ~ /^[0-9]+$/ && $(NF-1) ~ /MiB$/ {
    m = $(NF-1); sub("MiB", "", m); print $5, m }')
if [[ -n $busy ]]; then
    echo "GPU busy, a game is probably running ($busy)" >&2
    exit 1
fi
exit 0

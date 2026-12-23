#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Packages the game for Linux (Development build: logs and the console stay on) into build/package/Linux.
# Crash and problem reports go to the server named in ~/dev/app-reports/config.local (APP_REPORTS_URL); with
# --no-reports, or without that file, the build has no server and sends nothing.
# Runs in the background under `heavy` (RAM cap, nice 10, low CPU and IO weight) as the user unit
# destructinator-package; follow build/logs/package.log, stop it with `systemctl --user stop destructinator-package`.
#   tools/package.sh [--no-reports] [--mem 48G]
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
UE_ROOT=${UE_ROOT:-$HOME/Games/UnrealEngine/UE_5.9.0}
mem=48G
reports=1
while [[ $# -gt 0 ]]; do
    case $1 in
        --no-reports) reports=0; shift ;;
        --mem) mem=$2; shift 2 ;;
        *) echo "package.sh: unknown option $1" >&2; exit 2 ;;
    esac
done
url=""
cfg=$HOME/dev/app-reports/config.local
if (( reports )) && [[ -f $cfg ]]; then
    url=$(sed -nE "s/^APP_REPORTS_URL=[\"']?([^\"']*)[\"']?\s*$/\1/p" "$cfg" | head -1)
    [[ $url =~ ^https://[^\"\\[:space:]]+$ ]] || { echo "package.sh: bad APP_REPORTS_URL in $cfg" >&2; exit 1; }
fi
echo "package.sh: crash and problem reports $([[ -n $url ]] && echo on || echo off) in this build"
# UBT keeps each module's definitions in the target's makefile: remove it so the URL (or its absence) is read again.
rm -f "$root"/Intermediate/Build/Linux/Destructinator/*/Makefile.bin "$root"/Intermediate/Build/Linux/x64/Destructinator/*/Makefile.bin
out=$root/build/package
log=$root/build/logs/package.log
mkdir -p "$root/build/logs"
rm -rf "$out/Linux"
systemctl --user reset-failed destructinator-package 2>/dev/null || true
heavy -m "$mem" -n destructinator-package -o "$log" -- env DESTRUCT_APPREPORTS_URL="$url" \
    "$UE_ROOT/Engine/Build/BatchFiles/RunUAT.sh" BuildCookRun -project="$root/Destructinator.uproject" \
    -platform=Linux -clientconfig=Development -build -cook -stage -pak -iostore -compressed -prereqs \
    -archive -archivedirectory="$out" -nocompileeditor -skipbuildeditor -unattended -utf8output -NoP4 \
    -ubtargs=-NoUBA  # see build.sh
echo "package.sh: started (unit destructinator-package, log $log)"

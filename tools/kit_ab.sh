#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Frame time with the building kit and without it (docs/kit.md): runs a bench script uncapped, alternately with the kit
# and with Content/Destruct/Kit moved aside (engine cubes, no facades), with the same build. Logs: build/logs/kit-ab-*.
#   flock -w 1800 ~/dev/.destructinator-gpu.lock tools/kit_ab.sh [tools/scripts/bench.txt] [pairs, default 2]
set -u
cd "$(dirname "$0")/.."
script=$(realpath "${1:-tools/scripts/bench.txt}")
pairs=${2:-2}
run() {  # $1: label
    tools/gpu-free.sh || return 1
    echo "== $1 $(uptime | sed 's/.*load/load/')"
    tools/game.sh --fps 0 --no-present -DcScriptFile="$script" > /dev/null 2>&1
    cp build/logs/game.log "build/logs/kit-ab-$1.log"
    grep -E "DcBench" "build/logs/kit-ab-$1.log" | sed 's/.*DcBench //; s/; \.\..*//'
}
for k in $(seq "$pairs"); do
    run "kit$k" || break
    mkdir -p build/kit-aside && mv Content/Destruct/Kit build/kit-aside/
    run "nokit$k"; ok=$?
    mv build/kit-aside/Kit Content/Destruct/
    [ $ok = 0 ] || break
done

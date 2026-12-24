#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Headless game test (no rendering, no GPU): runs tools/scripts/tools.txt in the game with -nullrhi and
# checks by effect, from the log, that each tool did what it should and the frame settled afterwards; then
# tools/scripts/push_debris.txt, that the player shoves light debris aside and is stopped, carried and pushed by heavy debris; then tools/scripts/concrete.txt,
# that the steel tower's floors hang on round a cut interior column, and that the concrete tower loses only the bays
# round a cut edge column, and both come to rest; then tools/scripts/slabs.txt, that a slab without two of its beams
# hangs on its deck, is drawn so and holds debris there, and falls without the beams its ribs rest on; then tools/scripts/side_cut.txt and notch.txt, that the steel tower cut
# along one side comes down whole, in its footprint, and felled with a notch comes down whole toward the cut, and
# each pile comes to rest; then tools/scripts/walkup.txt,
# that the brick walk-up arches over a cut pier, and after a long cut in a party wall loses the floors on that
# side, keeps the rest of its walls, throws nothing far and comes to rest; then tools/scripts/block.txt, that the
# concrete block of flats stands with its front cut back and with C4 through one of its walls, and that a felling
# notch in its front brings it all down, toward that side; then tools/scripts/wreckingball.txt, that
# the crane's ball swung into the walk-up's front wall knocks out one pier with one blow, the wall above arches
# over the gap, and it comes to rest; then tools/scripts/crane.txt, that the truck crane drives, brakes, sets its
# outriggers, slews, luffs, reels the ball in and lets it fall free, folds a steel column of the 10-storey tower, and
# drops the ball through the walk-up's roof; then tools/scripts/vehicle.txt, that the soft-body sedan stands, drives,
# brakes, backs up and turns with the player at the wheel, crumples against the walk-up's wall at 50 km/h with its blows
# reaching the wall, and that the truck, a loaded road tanker and the bus stand and the bus drives off; then tools/scripts/stand.txt, that the player lands on a floor, is
# stopped by a column and aims at it (the buildings' meshes have no collision: boxes stand in near the player); then
# tools/scripts/held_c4_test.txt, that every tool is held and moves as it works, that C4 holes a floor slab, and that two blocks of C4 blow a pier
# out of the walk-up's brick wall, the wall above standing.
# Then tools/scripts/tool_settings.txt: that the tools' settings (Shift and the mouse wheel; docs/tools.md) change what
# they do: how fast each cuts, how hard it hits, how deep a disc goes, what plate a torch tip can cut, how much C4 a click
# places and when it goes off, and the wrecking ball's blow.
# Then tools/scripts/boat.txt: that the workboat floats upright in the test basin, takes holes from C4 and the lance,
# floods its hold and settles where the lost-buoyancy model puts it, and holed everywhere sinks to the bed.
# Then the menus and settings (docs/ui.md): tools/scripts/ui_flow.txt, started at the main menu as the game starts (-DcMenu),
# that the map picker plays the test block, Esc pauses and resumes, the tool wheel picks tools, the HUD shows the tool,
# inspect readout and time scale, the spawn menu drops a prop, the credits name every component below, and Back to the
# menu opens the test block at the main menu again; and ui_settings_save.txt and ui_settings_load.txt, which load and
# save settings as the game does but in a Saved folder of their own (Saved_UiTest/), that settings take effect at once
# and again after a restart.
# Then the fire tools (docs/fire.md): tools/scripts/fire_tools.txt, the torch, the lance, Molotovs and the flamethrower
# on windows, rooms, timber and the ground; and thermite.txt, what thermite melts and heats on steel, that it lights
# timber and leaves concrete alone, and the flamethrower on a steel column.
# Then tools/scripts/archetypes.txt: that buildings designed from map records (archetypes) stand and come to rest.
# Then tools/scripts/dust.txt, that the felled steel tower raises a dust cloud that spreads, drifts with the wind and
# settles, with its mass accounted for, and throws rubble.
# Then tools/scripts/city_test.txt on the Bryant Park map (docs/maps.md): that it loads and the player starts on a
# sidewalk, 15 cm over the street, and walks along it.
# Then tools/scripts/firefx.txt (docs/effects.md, "Flames and smoke"): that a gasoline pool fire and a burning tower
# are drawn with flames, light and one smoke plume each, and that the pool fire's smoke rises and drifts with its soot
# accounted for.
# Exit 0 if every check passes. Logs: build/logs/test_NAME.log, one a script. Arguments go to tools/game.sh (e.g. --packaged).
set -uo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
log=
# One run of tools/scripts/NAME.txt, headless; its log is build/logs/test_NAME.log. SUITE_JOBS=N (4, say) has all the
# runs below started ahead, N at a time, each still checked in its turn; ui_settings_load waits for ui_settings_save,
# whose settings it loads.
play() {  # play NAME [game.sh arguments]
    local name=$1
    shift
    GAME_LOG=$root/build/logs/test_$name.log "$root/tools/game.sh" --nullrhi "$@" -DcScriptFile="$root/tools/scripts/$name.txt"
}
ahead=
start_ahead() {  # start_ahead JOBS [game.sh arguments]: every "run NAME" line of this file
    local jobs=$1 line name
    shift
    while read -r line; do
        name=$(echo "$line" | cut -d' ' -f2)
        while [ "$(jobs -rp | wc -l)" -ge "$jobs" ]; do wait -n; done
        (
            if [ "$name" = ui_settings_load ]; then
                for _ in $(seq 900); do [ -f "$root/build/logs/test_ui_settings_save.status" ] && break; sleep 1; done
            fi
            eval "play ${line#run }" > /dev/null 2>&1
            echo $? > "$root/build/logs/test_$name.status"
        ) &
    done < <(grep -oE '^ *run [a-z0-9_]+ "\$@"[^|]*' "$0" | sed 's/^ *//')
    wait
}
run() {
    local name=$1 status=$root/build/logs/test_$1.status
    log=$root/build/logs/test_$name.log
    if [ -z "$ahead" ]; then
        play "$@"
        return
    fi
    while [ ! -f "$status" ]; do
        kill -0 "$ahead" 2>/dev/null || { [ -f "$status" ] || { echo "test_game: the $name run never started" >&2; return 1; }; }
        sleep 1
    done
    return "$(cat "$status")"
}
if [ "${SUITE_JOBS:-1}" -gt 1 ]; then
    rm -f "$root"/build/logs/test_*.status  # (here, not in the background: `run` would find the last suite's first)
    # In a process group of its own (set -m), so that a suite that stops early takes its runs with it: left going, they
    # would write on in the logs the next suite checks.
    set -m
    start_ahead "$SUITE_JOBS" --mem 14G "$@" &
    ahead=$!
    set +m
    trap 'kill -KILL -- "-$ahead" 2>/dev/null' EXIT
    trap 'exit 130' INT TERM HUP
fi
run tools "$@" || { echo "test_game: the game run failed" >&2; exit 1; }

fail=0
# A check that calls a command that doesn't exist (a helper defined further down, a typo) would print nothing and
# pass. bash runs this in a subshell, so it marks the failure in a file that the last line reads.
nocmd=$root/build/logs/test_game.nocmd
: > "$nocmd"
command_not_found_handle() { echo "FAIL test_game.sh calls $1, which doesn't exist"; echo "$1" >> "$nocmd"; return 127; }
expect() {  # expect DESCRIPTION REGEX
    if grep -qE "$2" "$log"; then echo "ok   $1"; else echo "FAIL $1 (no line matching: $2)"; fail=1; fi
}
expect "script ran to the end"                 'DcScript: quit'
expect "a scripted run starts in play"         'DcUI: TestBlock starts in play'
expect "hammer makes no impression on steel"   'tool status: makes no impression on this material'
expect "grinder: 0.8 % of the section in 3 s"  'tool status: 0\.8 % of the section gone'
expect "lance: 13.8 % after 5 s more"          'tool status: 13\.[6-9] % of the section gone'
expect "five C4 blocks placed"                 'tool status: 2\.85 kg on this member, 2\.3 kg cuts it through'
expect "C4 cuts the column"                    'Detonated 2\.85 kg of C4 on 1 members, 1 cut through'
expect "the frame comes to rest"               'DcScript: all buildings at rest'
after() {  # after DESCRIPTION FIRST THEN: a line matching THEN comes after the first line matching FIRST
    local n
    n=$(grep -nE "$2" "$log" | head -1 | cut -d: -f1)
    if [ -n "$n" ] && tail -n +"$((n + 1))" "$log" | grep -qE "$3"; then echo "ok   $1"; else echo "FAIL $1 (no line matching $3 after $2)"; fail=1; fi
}
errors() {  # (a debris piece whose pose a step made NaN is removed, and logged as "went non-finite"; `debrisawake` counts them)
    local bad='DcScript: bad command|wait timed out|Fatal error|Assertion failed|went non-finite'
    if grep -E "$bad" "$log" | grep -qvE '[ ,]0 went non-finite'; then
        echo "FAIL errors in the log:"; grep -E "$bad" "$log" | grep -vE '[ ,]0 went non-finite' | head -5
        fail=1
    fi
}
errors

check2() {  # check2 DESCRIPTION CONDITION DETAIL
    if [ "$2" = 1 ]; then echo "ok   $1"; else echo "FAIL $1 ($3)"; fail=1; fi
}
run push_debris "$@" || { echo "test_game: the push run failed" >&2; exit 1; }
expect "push script ran to the end"            'DcScript: quit'
# Its four parts, each from a "debris" command (its line "DcScript: N debris pieces") to the next: a light pile, one
# heavy piece in the way, a heavy pile, heavy pieces dropped on the player.
part() { awk -v n="$1" '/DcScript: [0-9]+ debris pieces$/ {k++} k == n' "$log"; }
moving() {  # "M V" per debrisinfo line: pieces moving, the fastest (m/s)
    grep -oE 'DcScript: [0-9]+ debris pieces, [0-9]+ moving, .*fastest [0-9.]+ m/s' |
        sed -E 's/.* ([0-9]+) moving.*fastest ([0-9.]+) m\/s/\1 \2/'
}
stood() {  # "X Y Z" (m) where the player stood on each heavy piece it stepped onto
    grep -oE 'the player stands on debris: piece [0-9]+ at \([0-9., -]+\) m' |
        sed -E 's/.*at \(([0-9.-]+), ([0-9.-]+), ([0-9.-]+)\) m/\1 \2 \3/'
}
eye() { grep -oE 'DcScript: target: eye \([0-9., -]+\) m' | sed -E 's/.*eye \(([0-9.-]+), ([0-9.-]+), ([0-9.-]+)\) m/\1 \2 \3/' | tail -1; }
info=$(part 1 | moving)
check() {  # check DESCRIPTION CONDITION
    if [ "$2" = 1 ]; then echo "ok   $1"; else echo "FAIL $1 (moving, fastest: $(echo $info | tr '\n' ' '))"; fail=1; fi
}
check "the light pile is asleep before the player" "$(echo "$info" | head -1 | awk '{print ($1 == 0)}')"
check "the player's capsule shoves it aside"      "$(echo "$info" | awk '$1 >= 10 && $2 >= 2 {f=1} END {print f+0}')"
check "the light pile goes back to sleep"         "$(echo "$info" | tail -1 | awk '{print ($1 == 0)}')"
# The heavy piece lies along x at (50, -60), 30 cm high; the player walks into its end from x = 40.
on=$(part 2 | stood)
check2 "the player steps up onto a heavy piece"   "$(echo "$on" | awk '$1 >= 48.5 && $1 <= 51.5 && $3 >= 0.2 && $3 <= 0.45 {f=1} END {print f+0}')" "stood on: $(echo $on)"
heavy=$(part 3 | moving)
climbed=$(part 3 | stood)
e3=$(part 3 | eye)
check2 "a heavy pile is climbed, not walked through" "$(echo "$climbed" | awk -v e="$e3" 'BEGIN {split(e, a, " ")} $3 >= 0.5 {f=1} END {print (f || (a[1] != "" && a[1] < 49.5)) ? 1 : 0}')" "stood on: $(echo $climbed); eye $e3"
check2 "the player doesn't shove heavy pieces about" "$(echo "$heavy" | tail -1 | awk '{print ($2 < 1.0)}')" "moving, fastest: $(echo $heavy)"
# Ten heavy pieces stacked from 2 m over the player at (30, -70), lying along x: out from under them, or on them.
e4=$(part 4 | eye)
pushed=$(part 4 | grep -c 'debris pushes the player')
check2 "heavy pieces dropped on the player knock it aside" "$(echo "$e4" | awk -v p="$pushed" '{d = $2 + 70; if (d < 0) d = -d; print (p >= 1 && (d >= 0.45 || $3 >= 2.2))}')" "eye $e4, $pushed pushes"
errors

run concrete "$@" || { echo "test_game: the concrete run failed" >&2; exit 1; }
expect "concrete script ran to the end"        'DcScript: quit'
expect "the cut towers come to rest"           'DcScript: all buildings at rest'
# Building 0 is the 10-storey steel tower: 8 s after its interior column is cut (the first debrisinfo), the only
# debris is the column's own two halves, and its floors over it have sagged and stopped (0.76 m; dc_collapse 0.76).
first=$(grep -oE 'DcScript: [0-9]+ debris pieces' "$log" | head -1 | grep -oE '[0-9]+')
sag0=$(grep -oE 'building 0: .*deepest sag of the frame standing [0-9.]+ m' "$log" | head -1 | sed -E 's/.*standing ([0-9.]+) m/\1/')
check2 "the steel tower's floors hang on round the cut column" "$([ "${first:-9}" -le 2 ] && echo 1 || echo 0)" "${first:-?} debris pieces"
check2 "they sag over it, under 1.5 m"         "$(echo "${sag0:-9}" | awk '{print ($1 >= 0.2 && $1 <= 1.5)}')" "deepest sag ${sag0:-?} m"
# Building 2 is the 10-storey concrete tower (40 m). "building 2: ... highest H m", in order. Its two bays beside the
# cut edge column fall, all ten floors of them: 119 debris pieces (with the steel column's 2).
high=$(grep -oE 'building 2: .*highest [0-9.]+ m' "$log" | sed -E 's/.*highest ([0-9.]+) m/\1/')
pieces=$(grep -oE 'DcScript: [0-9]+ debris pieces' "$log" | tail -1 | grep -oE '[0-9]+')
check2 "nothing is thrown above its roof"       "$(echo "$high" | awk '$1 > 41 {f=1} END {print 1 - f}')" "highest: $(echo $high)"
check2 "the rest of its frame stands"           "$(echo "$high" | tail -1 | awk '{print ($1 >= 39.9)}')" "highest: $(echo $high)"
check2 "only the bays round the column fall"    "$([ "${pieces:-0}" -gt 60 ] && [ "${pieces:-0}" -lt 250 ] && echo 1 || echo 0)" "$pieces debris pieces"
errors

# "slabs 0: N of 160 slabs up, S sagging (H hang), D drawn so; deepest: slab P, X m, drawn Y m", three of them. The core
# test has the slab hanging 0.221 m down. A flat slab's top is at 12.39 m there and the piece's middle 0.15 m over it.
run slabs "$@" || { echo "test_game: the slabs run failed" >&2; exit 1; }
expect "slabs script ran to the end"           'DcScript: quit'
slab() { grep -oE 'slabs 0: .*' "$log" | sed -n "$1p"; }
check2 "every slab is up and flat at the start" "$(slab 1 | grep -qE '160 of 160 slabs up, 0 sagging' && echo 1 || echo 0)" "$(slab 1)"
check2 "a slab without two beams hangs on its deck" "$(slab 2 | sed -E 's/.*deepest: slab [0-9]+, ([0-9.]+) m.*/\1/' | awk '{print ($1 >= 0.14 && $1 <= 0.3)}')" "$(slab 2)"
check2 "it is drawn as it hangs"               "$(slab 2 | sed -E 's/.*slab [0-9]+, ([0-9.]+) m, drawn ([0-9.]+) m/\1 \2/' | awk '{d = $1 - $2; print ($1 > 0 && d < 0.02 && d > -0.02)}')" "$(slab 2)"
# (the highest piece in the first report after the drop: the halves of the cut beams lie a floor below)
lies=$(sed -n '/DcScript: debrisat/,$p' "$log" | grep -oE 'debris pieces, 0 moving, centres at [0-9.]+ to [0-9.]+' | head -1 | grep -oE '[0-9.]+$')
check2 "debris lies as low as it hangs"        "$(echo "${lies:-0}" | awk '{print ($1 > 12.2 && $1 < 12.45)}')" "the piece's middle at ${lies:-?} m (12.54 on a flat slab)"
check2 "slabs whose ribs' beams go fall"       "$(slab 3 | sed -E 's/slabs 0: ([0-9]+) of.*/\1/' | awk '{print ($1 >= 155 && $1 <= 159)}')" "$(slab 3)"
errors

# Building 0, the 10-storey steel tower (40 m): tools/scripts/side_cut.txt cuts its two lines of ground columns nearest
# +X, tools/scripts/notch.txt cuts a felling notch on that side. "spread 0:" lines: where its mass is, off its centre
# (m), before, 8 s after the cut and at rest. 2026-12-23, 0.7.1 (this suite's runs and the same cuts run on their own,
# 4 side cuts and 5 notches): the side cut brings all of it down to 4.6-7.4 m, its mass 0.4 m toward the cut; the
# notch, down to 6.9-8.0 m, its mass 2.3-2.7 m toward the cut.
side() {  # side NAME: the last spread's "X Y" and the last highest point of building 0, and debris on the others
    sp=$(grep -oE 'spread 0: .*all [0-9]+ t at \(-?[0-9.]+, -?[0-9.]+, -?[0-9.]+\) m' "$log" | tail -1 |
         sed -E 's/.*all [0-9]+ t at \((-?[0-9.]+), (-?[0-9.]+), -?[0-9.]+\) m/\1 \2/')
    top=$(grep -oE 'building 0: .*highest [0-9.]+ m' "$log" | tail -1 | sed -E 's/.*highest ([0-9.]+) m/\1/')
    others=$(grep -oE 'building [1234]: .* [0-9.]+ t of debris' "$log" | tail -4 | sed -E 's/.* ([0-9.]+) t of debris/\1/')
}
run side_cut "$@" || { echo "test_game: the side-cut run failed" >&2; exit 1; }
expect "side-cut script ran to the end"         'DcScript: quit'
side
check2 "cut on one side, the whole tower comes down" "$(echo "${top:-99}" | awk '{print ($1 <= 10)}')" "highest ${top:-?} m"
check2 "in its own footprint"                   "$(echo "${sp:-9 9}" | awk '{print ($1 >= -1.5 && $1 <= 1.5 && $2 >= -1.5 && $2 <= 1.5)}')" "mass off centre (x y): ${sp:-?}"
check2 "no debris rests on the other buildings" "$(echo "$others" | awk '$1 > 0.5 {f=1} END {print 1 - f}')" "t of debris on buildings 1-4: $(echo $others)"
expect "and the pile comes to rest"             'DcScript: all buildings at rest'
errors

run notch "$@" || { echo "test_game: the notch run failed" >&2; exit 1; }
expect "notch script ran to the end"            'DcScript: quit'
side
check2 "a felling notch brings the whole tower down" "$(echo "${top:-99}" | awk '{print ($1 <= 10)}')" "highest ${top:-?} m"
check2 "it falls toward the cut"                "$(echo "${sp:--9 9}" | awk '{print ($1 >= 1.2 && $2 >= -1.0 && $2 <= 1.0)}')" "mass off centre (x y): ${sp:-?}"
check2 "no debris rests on the other buildings" "$(echo "$others" | awk '$1 > 0.5 {f=1} END {print 1 - f}')" "t of debris on buildings 1-4: $(echo $others)"
# (A fall from the roof gives 28 m/s; jammed pieces were thrown at 60-150, and since 2026-12-24 the fastest is 25-27.)
fastest=$(grep -oE 'fastest piece ever [0-9.]+' "$log" | tail -1 | grep -oE '[0-9.]+$')
check2 "nothing is thrown out of the pile"      "$(echo "${fastest:-999}" | awk '{print ($1 <= 45)}')" "fastest piece ${fastest:-?} m/s"
expect "and the pile comes to rest"             'DcScript: all buildings at rest'
errors

run walkup "$@" || { echo "test_game: the walk-up run failed" >&2; exit 1; }
expect "walk-up script ran to the end"         'DcScript: quit'
# Building 3 is the five-storey brick walk-up (16.5 m). One "building 3:" line per debrisinfo: before the cuts,
# after the pier cut has settled, 1 s and 5 s into the big cut, and at rest.
w3=$(grep -oE 'building 3: .*highest [0-9.]+ m, [0-9.]+ t' "$log" | sed -E 's/.*fastest node ([0-9.]+) m\/s, highest ([0-9.]+) m.*/\1 \2/')
counts=$(grep -oE 'DcScript: [0-9]+ debris pieces' "$log" | grep -oE '[0-9]+')
rests=$(grep -c 'DcScript: all buildings at rest' "$log")
far=$(grep -oE '[0-9]+ pieces beyond 30.0 m' "$log" | tail -1 | grep -oE '^[0-9]+')
others=$(grep -oE 'building [012]: .* [0-9.]+ t of debris' "$log" | tail -3 | sed -E 's/.* ([0-9.]+) t of debris/\1/')
check2 "the pier cut and the big cut both come to rest" "$([ "$rests" -ge 2 ] && echo 1 || echo 0)" "$rests rests"
check2 "the wall arches over the cut pier"      "$(echo "$counts" | sed -n 2p | awk '{print ($1 <= 30)}')" "debris after the pier cut: $(echo $counts | cut -d' ' -f2)"
check2 "nothing is thrown above its roof"       "$(echo "$w3" | awk '$2 > 17.5 {f=1} END {print 1 - f}')" "highest: $(echo "$w3" | awk '{print $2}' | tr '\n' ' ')"
check2 "the rest of its walls stand"            "$(echo "$w3" | tail -1 | awk '{print ($2 >= 16.4)}')" "highest: $(echo "$w3" | tail -1)"
check2 "the floors on the cut side come down"   "$(echo "$counts" | tail -1 | awk '{print ($1 >= 1200 && $1 <= 3000)}')" "$(echo $counts | awk '{print $NF}') debris pieces"
check2 "debris lands near the building"         "$(echo "${far:-999} $(echo $counts | awk '{print $NF}')" | awk '{print ($1 <= 0.01 * $2)}')" "${far:-?} pieces beyond 30 m"
check2 "no debris rests on the other buildings" "$(echo "$others" | awk '$1 > 0.5 {f=1} END {print 1 - f}')" "t of debris on buildings 0-2: $(echo $others)"
grep -oE 'DcBench walkup_rubble: .*structure ms p50 [0-9.]+ p99 [0-9.]+' "$log" | sed 's/^/info /'
errors

run block "$@" || { echo "test_game: the block run failed" >&2; exit 1; }
expect "block script ran to the end"           'DcScript: quit'
# Its C4 breaks windows of the towers nearby by its overpressure (docs/fire.md: 1-6.9 kPa, Clancey).
expect "the C4's blast breaks windows nearby"  'DcFire: .* a blast of [0-9.]+ kg TNT broke [1-9][0-9]* of its windows'
# Building 4 is the 12-storey concrete block of flats (33.6 m), its front to +Y. "building 4:" lines: before the
# cuts, at rest after the front ends' cut, at rest after the C4, after the 8 s bench of the fall, at rest.
# "spread 4:" lines: where its mass is, off its centre (m): before, after the first cut, after the fall, at rest.
b4=$(grep -oE 'building 4: .*highest [0-9.na-]+ m' "$log" | sed -E 's/.*highest ([0-9.na-]+) m/\1/')
sp=$(grep -oE 'spread 4: .*all [0-9]+ t at \(-?[0-9.]+, -?[0-9.]+, -?[0-9.]+\) m' "$log" |
     sed -E 's/.*all ([0-9]+) t at \((-?[0-9.]+), (-?[0-9.]+), (-?[0-9.]+)\) m/\1 \2 \3 \4/')
far=$(grep -oE '[0-9]+ pieces beyond 50.0 m' "$log" | tail -1 | grep -oE '^[0-9]+')
pieces=$(grep -oE 'DcScript: all buildings at rest; [0-9]+ debris pieces' "$log" | tail -1 | grep -oE '[0-9]+ debris' | grep -oE '[0-9]+')
others=$(grep -oE 'building [0123]: .* [0-9.]+ t of debris' "$log" | tail -4 | sed -E 's/.* ([0-9.]+) t of debris/\1/')
check2 "the block stands on its back with the front ends cut" "$(echo "$b4" | sed -n 2p | awk '{print ($1 >= 33.5)}')" "highest: $(echo $b4)"
expect "four C4 blocks are enough for 3 m of its wall" 'tool status: 2\.28 kg on this member, 2\.1 kg cuts it through'
expect "and cut it through"                    'Detonated 2\.28 kg of C4 on 1 members, 1 cut through'
check2 "the block stands after the C4"         "$(echo "$b4" | sed -n 3p | awk '{print ($1 >= 33.5)}')" "highest: $(echo $b4)"
check2 "the felling notch brings it all down"  "$(echo "$b4" | tail -1 | awk '{print ($1 <= 12)}')" "highest: $(echo $b4)"
# Toppled toward the notch: its mass ends up 3.9-4.3 m toward that side, in line with it (2026-12-22; a notch one
# storey high, 2.7 m; in dc_collapse the roof lands 13-23 m out).
check2 "it falls toward the cut side"          "$(echo "$sp" | tail -1 | awk '{print ($3 >= 2.5 && $2 >= -1.5 && $2 <= 1.5)}')" "mass off centre (t x y z): $(echo "$sp" | tail -1)"
check2 "the cuts come to rest each time"       "$([ "$(grep -c 'DcScript: all buildings at rest' "$log")" -ge 3 ] && echo 1 || echo 0)" "$(grep -c 'DcScript: all buildings at rest' "$log") rests"
check2 "its debris lands near it"              "$(echo "${far:-999} ${pieces:-1}" | awk '{print ($1 <= 0.005 * $2)}')" "${far:-?} of ${pieces:-?} pieces beyond 50 m"
check2 "no debris rests on the other buildings" "$(echo "$others" | awk '$1 > 0.5 {f=1} END {print 1 - f}')" "t of debris on buildings 0-3: $(echo $others)"
grep -oE 'DcBench block_[a-z_]+: .*structure ms p50 [0-9.]+ p99 [0-9.]+' "$log" | sed 's/^/info /'
errors

run wreckingball "$@" || { echo "test_game: the wrecking-ball run failed" >&2; exit 1; }
expect "wrecking-ball script ran to the end"   'DcScript: quit'
# "crane: ball V m/s (fastest F), A deg out on L m of cable, STATE; hardest blow P MN, B blows, K broken", in order:
# let go, 3 s later (the blow), 8 s later, at rest.
crane=$(grep -E 'DcScript: crane: crane ' "$log" | grep -oE 'ball .*broken' |
        sed -E 's/.*fastest ([0-9.na-]+)\), ([0-9.na-]+) deg.*blow ([0-9.na-]+) MN, ([0-9]+) blows, ([0-9]+) broken/\1 \2 \3 \4 \5/')
w3b=$(grep -oE 'building 3: .*highest [0-9.na-]+ m.*' "$log" | tail -1)
check2 "the crane is brought in and hauls the ball back" "$(echo "$crane" | head -1 | awk '{print ($2 >= 35 && $2 <= 50)}')" "$(echo "$crane" | head -1)"
# Let go about 40-45 degrees out on 15.4 m of cable, it swings in at sqrt(2 g L (1 - cos a)), 8.3-9.3 m/s.
check2 "the ball swings in at 7.5-10 m/s"        "$(echo "$crane" | sed -n 2p | awk '{print ($1 >= 7.5 && $1 <= 10)}')" "$(echo "$crane" | sed -n 2p)"
check2 "one blow of 50-150 kN knocks the pier out" "$(echo "$crane" | sed -n 2p | awk '{print ($3 >= 0.05 && $3 <= 0.15 && $5 == 1)}')" "$(echo "$crane" | sed -n 2p)"
check2 "the wall arches over the gap"           "$(echo "$w3b" | awk '{for (i = 1; i < NF; ++i) if ($i == "highest") print ($(i + 1) >= 16.4)}')" "$w3b"
check2 "the walk-up comes to rest"              "$(echo "$w3b" | grep -q 'at rest' && echo 1 || echo 0)" "$w3b"
errors

run crane "$@" || { echo "test_game: the crane run failed" >&2; exit 1; }
expect "crane script ran to the end"            'DcScript: quit'
# craneinfo lines, in order: delivered, after 8 s of half throttle, braked, outriggers set, slewed and luffed,
# reeled in, let fall. Fields: speed km/h (0 on outriggers), boom deg, slewed deg, tilt deg, cable m, 1 if on outriggers.
ci=$(grep -A1 'DcScript: craneinfo' "$log" | grep -E 'DcScript: crane: crane ' |
     sed -E 's/crane: crane on outriggers/crane: crane 0 km\/h, gear 0 out/; s/crane: crane outriggers [a-z ]+,/crane: crane 0 km\/h, gear 0 moving,/' |
     sed -E 's/.*crane: crane ([0-9.]+) km\/h, gear [0-9]+( out)?[a-z ]*, boom ([0-9.-]+) deg, slewed ([0-9.-]+) deg, tilt ([0-9.-]+) deg.* on ([0-9.]+) m of cable.*/\1 \3 \4 \5 \6 \2/' |
     awk '{print $1, $2, $3, $4, $5, ($6 == "out")}')
row() { echo "$ci" | sed -n "$1p"; }
check2 "the crane is delivered standing level"   "$(row 1 | awk '{print ($4 <= 2)}')" "$(row 1)"
check2 "it drives off: 10-30 km/h after 8 s"     "$(row 2 | awk '{print ($1 >= 10 && $1 <= 30)}')" "$(row 2)"
check2 "the brakes stop it"                      "$(row 3 | awk '{print ($1 == 0)}')" "$(row 3)"
check2 "the outriggers lift it level"            "$(row 4 | awk '{print ($6 == 1 && $4 <= 0.5)}')" "$(row 4)"
check2 "it slews 30-60 deg and luffs the boom up" "$(echo "$(row 4) $(row 5)" | awk '{print ($9 >= 30 && $9 <= 60 && $8 >= $2 + 10)}')" "$(row 5)"
check2 "the hoist reels the ball in 2-3.5 m"     "$(echo "$(row 5) $(row 6)" | awk '{d = $5 - $11; print (d >= 2 && d <= 3.5)}')" "$(row 6)"
check2 "let go 1 s, it falls and the brake holds" "$(echo "$(row 6) $(row 7)" | awk '{d = $11 - $5; print (d >= 4 && d <= 15)}')" "$(row 7)"
infos=$(grep -A1 'DcScript: craneinfo' "$log" | grep -E 'DcScript: crane: crane ')
steel=$(echo "$infos" | sed -n 8p | grep -oE 'blow [0-9.]+ MN, [0-9]+ blows, [0-9]+ broken')
fold=$(grep -oE 'member [0-9]+ folded by the wrecking ball, [0-9]+ mm' "$log" | head -1)
w0=$(grep -oE 'building 0: .*highest [0-9.na-]+ m(, [0-9]+ folded \(deepest [0-9]+ mm\))?' "$log" | tail -1)
check2 "the ball folds a steel column (0.3-2 MN)" "$(echo "$steel" | awk '{print ($2 >= 0.3 && $2 <= 2 && $6 >= 1)}' | head -1)" "$steel; ${fold:-no fold}"
check2 "the folded column stays in the frame"    "$([ -n "$fold" ] && echo "$w0" | grep -qE 'highest 40\.[0-9] m, 1 folded' && echo 1 || echo 0)" "$w0"
# Set up beside the walk-up, the ball 8 m below the tip (about 6 m above its roof), then let fall 1.6 s: it breaks
# through the roof's boards (the cable runs out past the roof, 14.2 m below the tip), and they fall as debris.
slab=$(echo "$infos" | sed -n 10p | sed -E 's/.* on ([0-9.]+) m of cable.* ([0-9]+) broken/\1 \2/')
roofdebris=$(grep -oE 'DcScript: [0-9]+ debris pieces' "$log" | tail -1 | grep -oE '[0-9]+')
check2 "a ball dropped on the walk-up's roof breaks through" "$(echo "$slab" | awk '{print ($1 > 14.5 && $2 >= 1)}')" "cable and broken: $slab"
check2 "the broken roof falls as debris"         "$([ "${roofdebris:-0}" -ge 10 ] && echo 1 || echo 0)" "${roofdebris:-0} debris pieces"
errors

run vehicle "$@" || { echo "test_game: the vehicle run failed" >&2; exit 1; }
expect "vehicle script ran to the end"          'DcScript: quit'
# carinfo lines, as numbers in order (speed km/h, top, gear, rpm, wheels down, of, crush m, beams broken, struck kN s,
# hardest, frames, x, y, z, heading deg, tilt deg, step ms, peak, substeps, boxes): the sedan standing, after 6 s flat
# out, 1 s of full brakes, 3 s more (backing up), 5 s at full lock; the second sedan after the crash; the truck, the
# tanker, the bus standing and the bus after 5 s flat out.
cars=$(grep -A1 'DcScript: carinfo' "$log" | grep -E 'DcScript: car: [a-z]+ ' | sed -E 's/.*DcScript: car: [a-z]+ //' |
       while read -r l; do echo "$l" | grep -oE -- '-?[0-9]+(\.[0-9]+)?' | head -20 | tr '\n' ' '; echo; done)
car() { echo "$cars" | sed -n "$1p"; }
check2 "the sedan stands on its wheels"          "$(car 1 | awk '{print ($5 == 4 && $16 < 1.5 && $1 < 0.5 && $1 > -0.5)}')" "$(car 1)"
check2 "flat out for 6 s it reaches 60-85 km/h"  "$(car 2 | awk '{print ($1 >= 60 && $1 <= 85 && $5 == 4)}')" "$(car 2)"
# About 0.9 g on dry road takes 32 km/h off in a second.
check2 "full brakes take 25-40 km/h off in 1 s" "$(echo "$(car 2) | $(car 3)" | awk -F'|' '{split($1, a, " "); split($2, b, " "); print (a[1] - b[1] >= 25 && a[1] - b[1] <= 40)}')" "$(car 3)"
check2 "held on, it stops and backs up"          "$(car 4 | awk '{print ($1 >= -30 && $1 <= -5 && $3 == -1)}')" "$(car 4)"
check2 "full lock turns it right"                "$(echo "$(car 4) | $(car 5)" | awk -F'|' '{split($1, a, " "); split($2, b, " "); d = (b[15] - a[15]) % 360; if (d < 0) d += 360; print (d >= 45 && b[5] == 4 && b[16] < 10)}')" "$(car 5)"
# At 50 km/h into a wall that holds: m (v + rebound) is 21.5-28 kN s for a 1.55 t car, its front crushed as a
# rigid barrier crushes it at that speed.
check2 "at 50 km/h into the wall its front crumples 0.3-0.8 m" "$(car 6 | awk '{print ($7 >= 0.3 && $7 <= 0.8 && $5 == 4)}')" "$(car 6)"
check2 "its blows on the wall add up to 18-32 kN s" "$(car 6 | awk '{print ($9 >= 18 && $9 <= 32)}')" "$(car 6)"
wb=$(grep -oE 'building 3: .*blows [0-9]+' "$log" | grep -oE 'blows [0-9]+$' | grep -oE '[0-9]+' | tr '\n' ' ')
check2 "the walk-up takes the car's blows"       "$(echo "$wb" | awk '{print ($2 > $1)}')" "blows woken by, before and after: $wb"
check2 "the truck, tanker and bus stand on their wheels" "$(for i in 7 8 9; do car $i; done | awk '{ok += ($5 == $6 && $16 < 2.5 && $8 == 0)} END {print (ok == 3)}')" "$(car 7); $(car 8); $(car 9)"
check2 "the bus drives off"                      "$(car 10 | awk '{print ($1 >= 15 && $5 == 4)}')" "$(car 10)"
check2 "the soft body takes under 1 ms a step"   "$(echo "$cars" | awk 'NF {ok += ($17 < 1.0); n++} END {print (n == 10 && ok == n)}')" "steps: $(echo "$cars" | awk 'NF {printf "%s ", $17}')"
errors

run stand "$@" || { echo "test_game: the stand run failed" >&2; exit 1; }
expect "stand script ran to the end"            'DcScript: quit'
# "target: eye (X, Y, Z) m ... member M of B, D m", in order: landed, walked into the column, aiming at it.
st=$(grep -oE 'DcScript: target: eye \([0-9., -]+\) m.*member -?[0-9]+ of [A-Za-z_0-9]+' "$log" |
     sed -E 's/.*eye \(([0-9.-]+), ([0-9.-]+), ([0-9.-]+)\) m.*member (-?[0-9]+) of .*/\1 \2 \3 \4/')
srow() { echo "$st" | sed -n "$1p"; }
# The first floor's top is at 4.4 m and the eye 1.6 m over the feet; the column's centre is at (-9, 9), 0.3 m wide.
check2 "the player lands on the first floor"     "$(srow 1 | awk '{print ($3 >= 5.7 && $3 <= 6.3)}')" "$(srow 1)"
check2 "a column stops the player"               "$(srow 2 | awk '{d = sqrt(($1 + 9) ^ 2 + ($2 - 9) ^ 2); print ($3 >= 5.7 && d >= 0.4 && d <= 0.8)}')" "$(srow 2)"
check2 "the player aims at that column"          "$(srow 3 | awk '{print ($4 == 31)}')" "$(srow 3)"
errors

run held_c4_test "$@" || { echo "test_game: the held/C4 run failed" >&2; exit 1; }
expect "held/C4 script ran to the end"          'DcScript: quit'
# "held: NAME, P parts, stroke LO to HI deg, disc up to R rev/s, work up to W, V0 to V1 parts in view, C cut by the
# near plane": each tool at rest, then at work. Fields 1-8 of a row; in two rows side by side, 9-16 are the second's.
hd=$(grep -oE 'DcScript: held: .*' "$log" | sed -E 's/.*held: [^,]+, ([0-9]+) parts, stroke (-?[0-9]+) to (-?[0-9]+) deg, disc up to ([0-9.]+) rev\/s, work up to ([0-9.]+), ([0-9]+) to ([0-9]+) parts in view, ([0-9]+) cut by the near plane/\1 \2 \3 \4 \5 \6 \7 \8/')
hrow() { echo "$hd" | sed -n "$1p"; }
check2 "every tool is in the hands"             "$(echo "$hd" | awk 'NF == 8 && $1 >= 2 {n++} END {print (n == 16)}')" "$(echo "$hd" | awk '{print $1}' | tr '\n' ' ')parts"
check2 "the hammer rests, then swings through its stroke" "$(echo "$(hrow 1) $(hrow 2)" | awk '{print ($2 == $3 && $10 <= -15 && $11 >= 45)}')" "$(hrow 1) / $(hrow 2)"
check2 "the sledge swings through its stroke"   "$(hrow 4 | awk '{print ($2 <= 10 && $3 >= 75)}')" "$(hrow 4)"
check2 "the jackhammer leans in and shakes"     "$(echo "$(hrow 5) $(hrow 6)" | awk '{print ($5 == 0 && $13 >= 0.9)}')" "$(hrow 5) / $(hrow 6)"
check2 "the grinder's disc spins up"            "$(echo "$(hrow 7) $(hrow 8)" | awk '{print ($4 == 0 && $12 >= 30)}')" "$(hrow 7) / $(hrow 8)"
check2 "the torch's jet burns"                  "$(echo "$(hrow 9) $(hrow 10)" | awk '{print ($5 == 0 && $13 >= 0.9)}')" "$(hrow 9) / $(hrow 10)"
check2 "the lance burns"                        "$(echo "$(hrow 11) $(hrow 12)" | awk '{print ($5 == 0 && $13 >= 0.9)}')" "$(hrow 11) / $(hrow 12)"
# On screen as the camera draws it (DestructHeldTool::Measure): at least half of each tool's parts in view all through
# its motion, and none cut away by the near clip plane (which hid the remote and the torch's handle before 0.5.0).
check2 "the flamethrower fires"                  "$(echo "$(hrow 14) $(hrow 15)" | awk '{print ($5 == 0 && $13 >= 0.9)}')" "$(hrow 14) / $(hrow 15)"
expect "and flames stand on its stream, with light" 'fires: .*, [1-4] lights .*; ([3-9]|1[0-2]) flames of the fire tools'
check2 "every tool stays in view, none cut away" "$(echo "$hd" | awk '$8 == 0 && 2 * $6 >= $1 {n++} END {print (n == 16)}')" "$(echo "$hd" | awk '{printf "%s/%s in view, %s cut; ", $6, $1, $8}')"
# The grinder is the first tool to bite the steel column (the hammers and the breaker don't): its kerf is the notch.
expect "the grinder notches the steel column"   'member [0-9]+ notched [0-9]+ % along it, worked from \(-?[0-9.]+ -?[0-9.]+\) across it, 1\.0 cm wide'
blast=$(grep -oE 'Blast of 1\.14 kg of C4 at .*: [0-9]+ fragments thrown from a [0-9.]+ m breach, [0-9]+ debris' "$log" |
        sed -E 's/.*: ([0-9]+) fragments thrown from a ([0-9.]+) m breach, ([0-9]+) debris/\1 \2 \3/')
w3c=$(grep -oE 'building 3: .*highest [0-9.na-]+ m.*' "$log" | tail -1)
far=$(grep -oE '[0-9]+ pieces beyond 30.0 m' "$log" | tail -1 | grep -oE '^[0-9]+')
expect "two C4 blocks cut the walk-up's pier"    'Detonated 1\.14 kg of C4 on 1 members, 1 cut through'
check2 "the breach throws the pier's brick out" "$(echo "$blast" | awk '{print ($1 >= 10 && $2 >= 0.4 && $2 <= 0.7)}')" "fragments, breach m, debris pushed: $blast"
# (The breach throws brick out at Gurney's speeds, an upper bound: a 20 kg fragment has landed 15.6 m from the
# walk-up's centre, 6.5 m past its wall. 30 m catches a piece thrown out by Jolt, at 100 m/s or more.)
check2 "nothing is thrown beyond 30 m"           "$([ "${far:-1}" -eq 0 ] && echo 1 || echo 0)" "${far:-?} pieces beyond 30 m"
check2 "the wall above stands and comes to rest" "$(echo "$w3c" | awk '{for (i = 1; i < NF; ++i) if ($i == "highest") h = $(i + 1)} END {print (h >= 16.4)}')" "$w3c"
check2 "the walk-up comes to rest after the blast" "$([ "$(grep -c 'DcScript: all buildings at rest' "$log")" -ge 2 ] && echo 1 || echo 0)" "$(grep -oE 'DcScript: all buildings at rest.*' "$log" | tail -1)"
# C4 on a floor (0.5.1: charges went only on members): three blocks on the tower's first-floor slab blow a hole
# through it as large as their breach, throw its concrete out, and the tower stands; set down over it, the player
# falls through to the ground storey.
expect "three C4 blocks on the floor slab hole it" 'Detonated 1\.71 kg of C4 on 0 members, 0 cut through, 1 slabs holed'
expect "the hole is as large as the breach"      'slab [0-9]+ holed, 0\.9 x 0\.9 m'
sb=$(grep -oE 'Blast of 1\.71 kg of C4 at .*: [0-9]+ fragments thrown' "$log" | grep -oE '[0-9]+ fragments' | grep -oE '^[0-9]+')
check2 "the slab's concrete is thrown out"       "$([ "${sb:-0}" -ge 4 ] && echo 1 || echo 0)" "${sb:-?} fragments"
w0=$(grep -oE 'building 0: .*highest [0-9.na-]+ m.*' "$log" | tail -1)
check2 "the tower stands after the floor blast"  "$(echo "$w0" | awk '{for (i = 1; i < NF; ++i) if ($i == "highest") h = $(i + 1)} END {print (h >= 39.8)}')" "$w0"
fz=$(grep -oE 'DcScript: target: eye \(-?[0-9.]+, -?[0-9.]+, -?[0-9.]+\)' "$log" | tail -1 | sed -E 's/.*, (-?[0-9.]+)\)$/\1/')
check2 "the player falls through the hole"     "$(echo "${fz:-9}" | awk '{print ($1 <= 2.0)}')" "eye at ${fz:-?} m"
errors
run tool_settings "$@" || { echo "test_game: the tool-settings run failed" >&2; exit 1; }
expect "tool-settings script ran to the end"    'DcScript: quit'
# "DcTool: used NAME, SETTING, T s: A cm2 of section gone, N blows, I N s", one a use, by what was really taken off the
# member and put into it. used NAME SETTING: "T A N I" of the first use of that tool on that setting.
used() {
    grep -oE 'DcTool: used .*' "$log" | grep -F "used $1, $2, " | head -1 |
        sed -E 's/.* ([0-9.]+) s: ([0-9.]+) cm2 of section gone, ([0-9]+) blows, ([0-9.]+) N s.*/\1 \2 \3 \4/'
}
faster() {  # faster DESCRIPTION NAME SETTING1 SETTING2 LO HI: SETTING2 cuts LO to HI times as fast as SETTING1
    local r
    r="$(used "$2" "$3") $(used "$2" "$4")"
    check2 "$1" "$(echo "$r" | awk -v lo="$5" -v hi="$6" '{q = $1 * $2 * $5 > 0 ? ($6 / $5) / ($2 / $1) : 0; print (NF == 8 && q >= lo && q <= hi)}')" "s, cm2, blows, N s: $r"
}
# The rates go with the grinders' motor power over their kerf (2.71), the lances' oxygen (4.48) and the breakers' impact
# power (10.8, 21.75, 39.1 and 62 kJ a minute): docs/tools.md.
faster "the 9\" grinder cuts steel 2.7 times as fast as the 4 1/2\"" "Angle grinder" '4½" (115 mm)' '9" (230 mm)' 2.5 2.9
faster "the 5/8\" bar burns through 4.5 times as fast as the 1/4\" rod" "Thermal lance" '1/4" rod' '5/8" bar' 4.2 4.8
faster "the 30 kg breaker takes 5.7 times the concrete of the SDS-plus" "Jackhammer" 'SDS-plus' '30 kg' 5.4 6.1
faster "2.9 times the SDS-max's"                "Jackhammer" 'SDS-max' '30 kg' 2.7 3.0
faster "and 1.6 times the 11 kg hammer's"       "Jackhammer" '11 kg' '30 kg' 1.5 1.7
expect "the tip for 6 mm plate can't cut the 10 mm column" 'tool status: tip 00 only cuts steel up to 6 mm; this is 10 mm: take tip 0'
check2 "and takes nothing off it; the tip for 38 mm cuts" "$(echo "$(used 'Oxy-fuel torch' 'tip 00') $(used 'Oxy-fuel torch' 'tip 2')" | awk '{print (NF == 8 && $2 == 0 && $6 / $5 >= 16 && $6 / $5 <= 18)}')" "$(used 'Oxy-fuel torch' 'tip 00') / $(used 'Oxy-fuel torch' 'tip 2')"
expect "nor the workboat's 8 mm side"           'tool status: tip 00 only cuts steel up to 6 mm; this is 8 mm: take tip 0'
expect "which the tip for 13 mm cuts"           'tool status: a [0-9]+ cm kerf into the engine room'
blows() {  # blows DESCRIPTION NAME SETTING1 SETTING2 LO HI: a blow of SETTING2 is LO to HI times one of SETTING1
    local r
    r="$(used "$2" "$3") $(used "$2" "$4")"
    check2 "$1" "$(echo "$r" | awk -v lo="$5" -v hi="$6" '{q = $3 * $4 * $7 > 0 ? ($8 / $7) / ($4 / $3) : 0; print (NF == 8 && q >= lo && q <= hi && $7 <= $3)}')" "s, cm2, blows, N s: $r"
}
blows "a 20 lb sledge hits the wall 1.7 times as hard as an 8 lb one, no more often" "Sledgehammer" '8 lb' '20 lb' 1.65 1.75
blows "a 4 lb club hammer 2.9 times as hard as a 16 oz one" "Hammer" '16 oz' '4 lb club' 2.8 3.0
# The wall is 180 mm thick: a disc that cuts 33 mm deep reaches 36.7 % of it from its two faces, a 68 mm one goes on.
expect "the 5\" disc goes 33 mm into each face and no further" 'tool status: 36\.7 % of the section gone: the disc has gone in all the way, 33 mm from each face'
check2 "the 9\" one goes on from there"         "$(grep -A999 'the disc has gone in all the way' "$log" | grep -oE 'DcTool: used Angle grinder, 9.*' | head -1 | awk '{for (i = 1; i < NF; ++i) if ($(i + 1) == "cm2") a = $i} END {print (a > 100)}')" "$(grep -A999 'the disc has gone in all the way' "$log" | grep -oE 'DcTool: used Angle grinder, 9.*' | head -1)"
tank=$(grep -oE 'tool status: holed the tank: [0-9]+ cm2' "$log" | sed -E 's/.* ([0-9]+) cm2/\1/' | tr '\n' ' ')
check2 "the bigger grinder opens a tank faster" "$(echo "$tank" | awk '{q = $1 > 0 ? ($2 - $1) / $1 : 0; print (q >= 2.2 && q <= 3.4)}')" "cm2 open after each: $tank"
# Shift and the wheel, as the player's own keys: the charge steps up twice; the wheel alone still changes tools.
expect "Shift and the wheel set a three-block charge" 'DcUI: line tool \[7\] C4, 3 blocks'
after "the wheel alone still changes tools"     'DcUI: line tool \[7\] C4, 3 blocks' 'DcUI: screen none, map TestBlock, tool 8'
after "and back, the charge as it was"          'DcUI: screen none, map TestBlock, tool 8' 'DcUI: line tool \[7\] C4, 3 blocks'
expect "one click places all three blocks"      'tool status: 1\.71 kg on this slab'
expect "and they go off as one"                 'Detonated 1\.71 kg of C4 on 0 members, 0 cut through, 1 slabs holed'
# Delays: Ctrl and the wheel step them; fired once, each charge goes off when its own is up (within a frame, 7 ms of
# game time at this script's slow motion), and one 1000 ms charge right beside the first with it.
expect "Ctrl and the wheel set a detonator's delay" 'DcUI: line tool \[7\] C4, 1 block, 25 ms'
off() { grep -oE "DcTool: 0\.57 kg on a $1 ms detonator went off [0-9]+ ms after firing" "$log" | grep -oE '[0-9]+ ms after' | grep -oE '[0-9]+'; }
delays="$(off 0) $(off 1000) $(off 100) $(off 500)"
check2 "the charges go off at 0, 100 and 500 ms, a close one with its neighbour" "$(echo "$delays" | awk '{print (NF == 4 && $1 == 0 && $2 == 0 && $3 >= 100 && $3 <= 110 && $4 >= 500 && $4 <= 510)}')" "ms (0, 1000 beside it, 100, 500): $delays"
# The wrecking ball: hung on when the crane is brought in, also while the one before still swings.
wb=$(grep -E 'DcScript: crane: crane ' "$log" | sed -E 's/.*; ([0-9.]+) t ball .*fastest ([0-9.na-]+)\).*blow ([0-9.na-]+) MN, ([0-9]+) blows, ([0-9]+) broken/\1 \2 \3 \4 \5/')
check2 "the 0.9 t ball swings in and strikes"   "$(echo "$wb" | sed -n 2p | awk '{print ($1 == 0.9 && $2 >= 7.5 && $2 <= 10 && $3 > 0)}')" "$(echo "$wb" | sed -n 2p)"
check2 "the 3.6 t one is hung on, and strikes harder" "$(echo "$(echo "$wb" | sed -n 2p) $(echo "$wb" | sed -n 4p)" | awk '{print ($6 == 3.6 && $7 >= 7.5 && $7 <= 10 && $8 > 1.1 * $3)}')" "t, m/s, MN, blows, broken: $(echo "$wb" | sed -n 2p) / $(echo "$wb" | sed -n 4p)"
# In the hands: the smallest and biggest of each that changes size, at least half its parts in view and none cut.
hs=$(grep -oE 'DcScript: held: .*' "$log" | sed -E 's/.*held: [^,]+, ([0-9]+) parts,.* ([0-9]+) to [0-9]+ parts in view, ([0-9]+) cut by the near plane/\1 \2 \3/')
check2 "every size of tool stays in view, none cut away" "$(echo "$hs" | awk '$3 == 0 && 2 * $2 >= $1 {n++} END {print (n == NR && n == 15)}')" "$(echo "$hs" | awk '{printf "%s/%s, %s cut; ", $2, $1, $3}')"
errors
run boat "$@" || { echo "test_game: the boat run failed" >&2; exit 1; }
expect "boat script ran to the end"             'DcScript: quit'
# boatinfo lines, in order: intact, after the C4, after the hold has flooded, after the sinking. Fields: z m, heel deg,
# trim deg, draught fore and aft m, floodwater m3, state, lowest point m, the actor's z m.
bi=$(grep -oE 'DcScript: boat: t [0-9.]+ s, .*' "$log" |
     sed -E 's/.* z (-?[0-9.]+) m, heel (-?[0-9.]+) deg, trim (-?[0-9.]+) deg, draught fore (-?[0-9.]+) aft (-?[0-9.]+) m, floodwater ([0-9.]+) m3.*; [0-9]+ holes [0-9.]+ m2; ([a-z]+).*lowest point (-?[0-9.]+) m; actor at \(-?[0-9.]+ -?[0-9.]+ (-?[0-9.]+)\) m/\1 \2 \3 \4 \5 \6 \7 \8 \9/')
brow() { echo "$bi" | sed -n "$1p"; }
# The model's line after each: where lost buoyancy puts it (draught fore and aft, m), or "sinks".
bm=$(grep -oE 'DcScript: boat model with .*' "$log" |
     sed -E 's/.*draught fore (-?[0-9.]+) aft (-?[0-9.]+) m$/\1 \2/; s/.*no equilibrium afloat, sinks$/sinks/')
mrow() { echo "$bm" | sed -n "$1p"; }
check2 "the boat floats upright, drawn where it floats" "$(brow 1 | awk '{h = $2 < 0 ? -$2 : $2; d = $1 - $9; d = d < 0 ? -d : d; print ($7 == "afloat" && h < 0.1 && $4 >= 1.0 && $4 <= 1.5 && $5 >= 1.1 && $5 <= 1.6 && $6 == 0 && d < 0.01)}')" "$(brow 1)"
expect "the tools see the hull"                 'target: .*hit DestructBoat_[0-9]+ Hull'
expect "C4 on its side holes the engine room"   'Boat: blast at .*1\.14 kg of it on the hull: a [0-9]+ cm hole into the engine room'
check2 "no water comes in above the waterline"  "$(brow 2 | awk '{print ($6 == 0 && $7 == "afloat")}')" "$(brow 2)"
expect "the lance cuts a hole in the hold's bottom" 'Boat: cut out a [0-9]+ cm hole into the hold, under the water'
check2 "the hold floods, it settles as lost buoyancy says" "$(echo "$(brow 3) $(mrow 3)" | awk '{f = $4 - $10; a = $5 - $11; f = f < 0 ? -f : f; a = a < 0 ? -a : a; h = $2 < 0 ? -$2 : $2; print ($7 == "afloat" && $6 >= 50 && f < 0.02 && a < 0.02 && h < 0.5)}')" "$(brow 3); model $(mrow 3)"
check2 "holed everywhere, it sinks to the bed"  "$(echo "$(brow 4) $(mrow 4)" | awk '{print ($7 == "sunk" && $8 >= -10.15 && $8 <= -9.95 && $10 == "sinks")}')" "$(brow 4); model $(mrow 4)"
errors

# Fuel (docs/fuel.md): the thermal lance holes a 6 m gasoline storage tank 0.5 m up its side for 4 s (3e-4 m2/s of
# steel through its 5 mm shell, a 4 cm hole: 96 cm2); by Torricelli, Cd 0.61 under 4.3 m of gasoline, about 54 L/s
# pours out; the lance's flame lights it and the pool fire heats the tower's corner column 10 m away.
run fuel "$@" || { echo "test_game: the fuel run failed" >&2; exit 1; }
expect "fuel script ran to the end"              'DcScript: quit'
expect "the lance holes the tank"                'DcFuel: tank 0 holed by the Thermal lance, 0\.50 m up its side'
hole=$(grep -oE 'tool status: holed the tank: [0-9]+ cm2, [0-9.]+ L/s' "$log" | tail -1 | sed -E 's/.*: ([0-9]+) cm2, ([0-9.]+) L.s/\1 \2/')
check2 "the hole and its flow are Torricelli's"  "$(echo "$hole" | awk '{print ($1 >= 80 && $1 <= 115 && $2 >= 45 && $2 <= 65)}')" "cm2, L/s: ${hole:-?}"
expect "the lance's flame lights the spill"     'DcFuel: the gasoline spill is alight'
expect "it burns at Babrauskas's rate"           'pool fire of gasoline, [0-9.]+ m across: 0\.055 kg/m2s'
col=$(grep -oE 'watched steel member [0-9]+ at [0-9]+ C' "$log" | tail -1 | grep -oE '[0-9]+ C$' | grep -oE '^[0-9]+')
check2 "the fire heats the column (5 min)"       "$(echo "${col:-0}" | awk '{print ($1 >= 400 && $1 <= 950)}')" "${col:-?} C"
check2 "a burning pool makes no flash fires"     "$(grep -c 'flash fire through' "$log" | awk '{print ($1 == 0)}')" "$(grep -c 'flash fire through' "$log") flash fires"
errors

# An LPG bullet (11 m by 2.5 m, half full of propane) in a gasoline pool fire: its relief valve opens at its set
# pressure, the wall over the liquid weakens, and it BLEVEs in 4-10 minutes (the core's FuelTankInFire: 380 s).
run fuel_bleve "$@" || { echo "test_game: the BLEVE run failed" >&2; exit 1; }
expect "BLEVE script ran to the end"             'DcScript: quit'
expect "the relief valve opens at its set"       'DcFuel: tank 0: relief valve open at 17\.[2-9] bar g'
bl=$(grep -oE 'BLEVE of tank 0 after [0-9]+ s: [0-9]+ kg .*fireball [0-9]+ m' "$log" | sed -E 's/.*after ([0-9]+) s: ([0-9]+) kg.*fireball ([0-9]+) m/\1 \2 \3/')
check2 "it BLEVEs, with a CCPS fireball"         "$(echo "$bl" | awk '{print ($1 >= 240 && $1 <= 600 && $2 >= 10000 && $3 >= 120 && $3 <= 150)}')" "s, kg, fireball m: ${bl:-?}"
expect "the blast reaches the buildings"         'BLEVE blast of [0-9.]+ kg TNT at .*: [0-9]+ debris pieces pushed, [1-9][0-9]* N s on the buildings'
errors

# ---- The menus and settings (docs/ui.md)
count() {  # count DESCRIPTION REGEX N: exactly N lines match
    local c
    c=$(grep -cE "$2" "$log")
    check2 "$1" "$([ "$c" -eq "$3" ] && echo 1 || echo 0)" "$c lines matching $2"
}
run ui_flow "$@" -DcMenu || { echo "test_game: the UI flow run failed" >&2; exit 1; }
expect "UI flow script ran to the end"           'DcScript: quit'
expect "the game starts at the main menu"        'DcUI: TestBlock starts at the main menu'
expect "over a camera orbiting the map"          'DcUI: screen main, map TestBlock, .*cursor shown, view CameraActor'
for b in Play 'Choose a map' Settings Credits Quit; do
    expect "the main menu has $b"                "DcUI: line \[$b\]\$"
done
expect "a scripted run neither loads nor saves settings" 'DcUI: settings file .* \(defaults, not saved\)'
expect "the map picker lists the test block"     'DcUI: line \[Test block\]'
count "playing the test block on screen doesn't load it again" 'DcUI: opening ' 1
expect "Esc pauses"                              'DcUI: screen pause \(paused\), map TestBlock, .*cursor shown, view player'
after "Esc resumes"                              'DcUI: screen pause \(paused\), map' 'DcUI: screen none, map TestBlock, tool [0-9], wheel closed, cursor hidden, view player'
expect "the wheel pointed up picks tool 1"       'DcUI: wheel closed: tool 1, Hammer'
expect "pointed two slots on, tool 3"            'DcUI: wheel closed: tool 3, Jackhammer'
expect "let go in its middle, the tool stays"    'DcUI: wheel closed: no change'
expect "the HUD shows the tool"                  'DcUI: line tool \[4\] Angle grinder'
expect "the inspect readout"                     'DcUI: line inspect .*, [0-9.]+ m away'
expect "the time scale"                          'DcUI: line mode TIME x0\.25  SLOW MOTION'
expect "settings from the pause menu stay paused" 'DcUI: screen settings \(paused\)'
expect "the keys tab lists the player's keys"    'DcUI: line Pause menu: Escape'
expect "and the tool wheel's"                    'DcUI: line Tool wheel: hold, point with the mouse, let go: T, Middle mouse'
expect "Back goes back to the pause menu"        'DcUI: screen pause \(paused\), map TestBlock, tool 3'
expect "the spawn menu lists props"              'DcUI: line \[Concrete block\] 1\.00 x 1\.00 x 1\.00 m, 2400 kg'
expect "with tabs for vehicles, fuel and ships"  'DcUI: line \[Ships\]$'
expect "and the rest for later"                  'DcUI: line \[Aircraft\] \(greyed out\)'
expect "a prop card drops the prop"              'DcUI: notice: Spawned: Concrete block, 2400 kg'
expect "into the debris world"                   'DcScript: 1 debris pieces'
expect "Back to the menu opens the test block, the script carrying on" 'DcScript: carrying on from command [0-9]+ on TestBlock'
count "at the main menu"                         'DcUI: TestBlock starts at the main menu' 2
while IFS= read -r c; do  # every component of THIRD_PARTY_NOTICES.md's table
    expect "the credits name $c"                 "DcUI: line $(printf '%s' "$c" | sed 's/[][\.*^$()+?{}|]/\\&/g')\$"
done < <(awk -F'|' '/^\| / && !/^\| Component/ {gsub(/^ +| +$/, "", $2); print $2}' "$root/THIRD_PARTY_NOTICES.md")
count "Play plays the map behind the menu"       'DcUI: playing TestBlock' 2
errors
run ui_settings_save "$@" -DcUserSettings -saveddirsuffix=UiTest || { echo "test_game: the settings run failed" >&2; exit 1; }
expect "settings script ran to the end"          'DcScript: quit'
expect "in the test's own settings file"         'DcUI: settings file .*Saved_UiTest/.*GameUserSettings\.ini \(loaded and saved\)'
turn=$(grep -oE 'DcUI: turned yaw -?[0-9.]+' "$log" | grep -oE '[-0-9.]+$' | tr '\n' ' ')
check2 "mouse sensitivity 2.5 turns the view 2.5 times as far" "$(echo $turn | awk '{print ($1 > 0 && $2 / $1 > 2.45 && $2 / $1 < 2.55)}')" "yaw turned: $turn"
effects() {  # effects WHEN: what the engine and the game hold for the settings the save script set
    expect "$1: tool power 10"                   'DcUI: setting ToolPower = .*\(dc\.ToolPower 10\)'
    expect "$1: debris ceiling 5000"             'DcUI: setting DebrisPieces = .*\(debris world keeps 5000\)'
    expect "$1: building motion 1/60 s a frame"  'DcUI: setting StructureBudget = .*\(buildings step 16\.7 ms a frame\)'
    expect "$1: low shadows"                     'DcUI: setting Shadows = .*\(sg\.ShadowQuality 1\)'
    expect "$1: render scale 67 %"               'DcUI: setting RenderScale = .*\(r\.ScreenPercentage 67\)'
    expect "$1: TAA"                             'DcUI: setting Upscaler = .*\(r\.AntiAliasingMethod 2\)'
}
effects "set"
errors
run ui_settings_load "$@" -DcUserSettings -saveddirsuffix=UiTest || { echo "test_game: the settings reload run failed" >&2; exit 1; }
expect "settings reload script ran to the end"   'DcScript: quit'
effects "after a restart"
turn2=$(grep -oE 'DcUI: turned yaw -?[0-9.]+' "$log" | grep -oE '[-0-9.]+$' | head -1)
check2 "after a restart: the mouse turns as far" "$(echo ${turn%% *} ${turn2:-0} | awk '{print ($1 > 0 && $2 / $1 > 2.45 && $2 / $1 < 2.55)}')" "yaw turned: ${turn2:-?}"
expect "after a restart: the grinder cuts at ten times its rate" 'tool status: (7\.[5-9]|8\.[01]) % of the section gone'

run dust "$@" || { echo "test_game: the dust run failed" >&2; exit 1; }
expect "dust script ran to the end"             'DcScript: quit'
expect "a dust box opens over the falling tower" 'dust box 0 opened for '
# One "box 0" line per dust report, 3, 7, 15, 39 and 79 s after the cut: middle x y, s, kg put in, in the air,
# settled, gone out of the box, cloud top m, reach m (docs/effects.md).
d0=$(grep -E '^  box 0 \(' "$log" | sed -E 's/.*middle at \((-?[0-9]+), (-?[0-9]+)\) m, ([0-9]+) s: ([0-9]+) kg put in, ([0-9]+) in the air, ([0-9]+) settled, ([0-9]+) gone out of the box; cloud top ([0-9]+) m, reach ([0-9]+) m.*/\1 \2 \3 \4 \5 \6 \7 \8 \9/')
check2 "the collapse raises a dust cloud"       "$(echo "$d0" | sed -n 2p | awk '{print ($4 >= 200 && $8 >= 6)}')" "7 s: $(echo "$d0" | sed -n 2p)"
check2 "the cloud spreads along the ground"     "$(echo "$d0" | sed -n 4p | awk '{print ($9 >= 80)}')" "39 s: $(echo "$d0" | sed -n 4p)"
check2 "it drifts with the wind (30 degrees)"   "$(echo "$d0" | tail -1 | awk '{print ($1 >= 30 && $2 >= 15)}')" "79 s: $(echo "$d0" | tail -1)"
# Settling over minutes: the 50 um dust (70 %) falls at 0.17 m/s, but the eddies keep mixing it up again (a
# well-mixed 40 m layer would hold about 70 % of it after 80 s) and the 10 um dust hangs for an hour.
a39=$(echo "$d0" | sed -n 4p | awk '{print $5}')
check2 "it settles: 40 % down in 80 s, less aloft than at 39 s" "$(echo "$d0" | tail -1 | awk -v a=${a39:-0} '{print ($6 >= 0.4 * $4 && $5 < a)}')" "79 s: $(echo "$d0" | tail -1); in the air at 39 s: ${a39:-?}"
check2 "the dust's mass is all accounted for"   "$(echo "$d0" | tail -1 | awk '{d = $4 - $5 - $6 - $7; print (d * d <= (0.02 * $4) ^ 2)}')" "79 s: $(echo "$d0" | tail -1)"
rub=$(grep -oE 'rubble: [0-9]+ fragments' "$log" | sed -n 2p | grep -oE '[0-9]+')
check2 "rubble fragments are thrown"           "$([ "${rub:-0}" -ge 500 ] && echo 1 || echo 0)" "${rub:-?} fragments"
errors

# Fire (docs/fire.md): the 10-storey steel tower fitted out as shops, its fire protection stripped, a fire thrown in
# through a corner window of storey 1. The core's test (a_fire_brings_down_a_floor_on_bare_steel_and_not_on_protected)
# has bare beams at 715 C and the floor down at 19.5 min in a smaller frame.
run fire "$@" || { echo "test_game: the fire run failed" >&2; exit 1; }
expect "fire script ran to the end"              'DcScript: quit'
expect "the tower is laid out in rooms"          'DcFire: .* laid out in 160 rooms on 10 storeys'
expect "the fire is thrown in through a window"  'DcFire: .*fire lit in room [0-9]+ of storey 1 .*through its window'
expect "the room flashes over"                   'DcFire: .* room [0-9]+ \(storey 1\) fully involved at'
expect "windows break in its heat"               'DcFire: .*window of room [0-9]+ \(storey 1\) broke at .*its glass at [0-9]+ C'
firstmin() { grep -oE "$1" "$log" | head -1 | grep -oE '[0-9.]+ min' | grep -oE '^[0-9.]+'; }
ym=$(firstmin 'beam [0-9]+ \(storey 1\) yielding at [5-9][0-9]{2} C, [0-9.]+ min')
gm=$(grep -oE 'beam [0-9]+ \(storey 1\) gave way at [0-9]+ C after [0-9.]+ min' "$log" | head -1 | sed -E 's/.* at ([0-9]+) C after ([0-9.]+) min/\1 \2/')
fm=$(firstmin 'the floor over room [0-9]+ \(storey 1\) fell at [0-9.]+ min')
check2 "the hot beams yield (sag), then give way" "$(echo "${ym:-0} ${gm:-0 0}" | awk '{print ($1 > 0 && $3 >= $1 && $2 >= 550)}')" "yield ${ym:-?} min; gave way at ${gm:-?} (C, min)"
check2 "the floor falls, 15-40 min in"           "$(echo "${fm:-0}" | awk '{print ($1 >= 15 && $1 <= 40)}')" "${fm:-?} min"
expect "the fire climbs to storey 2"             'DcFire: .* room [0-9]+ \(storey 2\) alight at'
errors

# Fire from outside (docs/fire.md): burning gasoline against the steel tower's west wall breaks the ground floor's
# windows, lights the rooms behind, and the fire spreads across that floor.
run fire_outside "$@" || { echo "test_game: the fire_outside run failed" >&2; exit 1; }
expect "fire_outside script ran to the end"      'DcScript: quit'
out=$(grep -oE 'DcFire: DestructBuilding_2: a fire outside on [0-9]+ of its windows and doors, up to [0-9]+ kW/m2' "$log" | head -1 | grep -oE '[0-9]+ kW' | grep -oE '^[0-9]+')
check2 "the pool fire's flames reach its windows" "$(echo "${out:-0}" | awk '{print ($1 >= 50)}')" "${out:-?} kW/m2"
expect "their glass falls out"                   'DcFire: DestructBuilding_2: window of room [0-9]+ \(storey 0\) broke'
lit=$(grep -oE 'DcFire: DestructBuilding_2 room [0-9]+ \(storey 0\) alight at [0-9.]+ min' "$log" | head -1 | grep -oE '[0-9.]+ min' | grep -oE '^[0-9.]+')
check2 "the room behind catches within a minute" "$(echo "${lit:-9}" | awk '{print ($1 <= 1.0)}')" "${lit:-?} min"
spread=$(grep -oE 'DcFire: building 0: .* at 1\.0 min: [0-9]+ rooms burning \([0-9.]+ MW\), hottest smoke [0-9]+ C' "$log" | sed -E 's/.*: ([0-9]+) rooms burning \(([0-9.]+) MW\), hottest smoke ([0-9]+) C/\1 \2 \3/')
check2 "and spreads across the floor"           "$(echo "${spread:-0 0 0}" | awk '{print ($1 >= 3 && $3 >= 200)}')" "rooms, MW, smoke C at 1 min: ${spread:-?}"
errors

# The player's fire tools (docs/fire.md): the torch through a tower window, then the room's fire 30 min on; inspect and
# the HUD; a Molotov through a window, one on the ground; the torch on a spill; the lance on the walk-up's timber.
run fire_tools "$@" || { echo "test_game: the fire_tools run failed" >&2; exit 1; }
expect "fire_tools script ran to the end"        'DcScript: quit'
after "the torch cracks a window's glass out"   'DcFire: DestructBuilding_2: window 7 of room 2' "DcFire: DestructBuilding_2: the torch's flame broke a window of room 2 \\(storey 0\\)"
after "then lights the contents behind it"       "the torch's flame broke a window of room 2" 'DcFire: DestructBuilding_2: the torch lit room 2 \(storey 0\)'
check2 "the room is lit once"                    "$(grep -c 'the torch lit room' "$log" | awk '{print ($1 == 1)}')" "$(grep -c 'the torch lit room' "$log") times"
burn=$(grep -oE 'DcFire: building 0: .* at 30\.[0-9] min: [0-9]+ rooms burning .*hottest steel [0-9]+ C' "$log" | sed -E 's/.*: ([0-9]+) rooms burning \(([0-9.]+) MW\).*hottest steel ([0-9]+) C/\1 \2 \3/')
check2 "30 min on it has spread and heats the steel" "$(echo "${burn:-0 0 0}" | awk '{print ($1 >= 3 && $2 >= 10 && $3 >= 80)}')" "rooms, MW, steel C: ${burn:-?}"
expect "inspect shows a heated column's state"   'DcUI: line inspect fire: [0-9]+ C, strength [0-9]+ %, stiffness [0-9]+ % left'
expect "the HUD says a building is on fire"      'DcUI: line mode ([0-9]+ BUILDINGS|A BUILDING IS) ON FIRE'
expect "a Molotov breaks a window on its way"    'DcFire: DestructBuilding_5: a thrown bottle broke a window of room [0-9]+ \(storey 1\)'
expect "and bursts in the room behind, lighting it" 'DcTool: the Molotov burst after [0-9.]+ s, [0-9.]+ m away, through a window: burst in room [0-9]+ of storey 1'
mol=$(grep -oE 'DcFire: building 2: .* at 5\.0 min: [0-9]+ rooms burning \([0-9.]+ MW\)' "$log" | sed -E 's/.*: ([0-9]+) rooms burning \(([0-9.]+) MW\)/\1 \2/')
check2 "which burns on"                          "$(echo "${mol:-0 0}" | awk '{print ($1 >= 1 && $2 >= 0.5)}')" "rooms, MW at 5 min: ${mol:-?}"
expect "one on the ground is a burning pool"     'DcFire: a Molotov burst at .* m: 0\.75 L of gasoline alight on the ground'
expect "the pool burns"                          'DcScript: fuel at 3 s: .* [1-9][0-9]* pool fires'
expect "the torch lights a gasoline spill"       'tool status: the spill is alight'
expect "the lance lights the walk-up's timber"   'DcFire: DestructBuilding_6: the thermal lance lit timber \((member|floor panel) [0-9]+\); room [0-9]+ \(storey 0\) alight'
expect "2.5 s of flamethrower don't break a window" 'tool status: burning on the window: 0\.[4-9] s until its glass breaks; 11\.[0-9] L left'
after "half a second more does, and the room catches" 'DcFire: [A-Za-z_0-9]+: the flamethrower broke a window of room [0-9]+ \(storey 0\)' 'DcFire: [A-Za-z_0-9]+: the flamethrower lit room [0-9]+ \(storey 0\)'
expect "its fire burns in the 30-storey tower"   'DcFire: building 1: .*: 1 rooms burning'
after "on the ground it leaves a burning pool"   'tool status: burning on the ground; ' 'DcScript: fuel at [0-9]+ s: .* [1-9][0-9]* pool fires'
fl=$(grep -oE 'DcTool: used Flamethrower, backpack, 18 L, [0-9.]+ s: [0-9.]+ L of burning gasoline, [0-9.]+ L left.*' "$log" |
     sed -E 's/.*18 L, ([0-9.]+) s: ([0-9.]+) L of burning gasoline, ([0-9.]+) L left(: fresh)?.*/\1 \2 \3 \4/' | awk '{s += $1; l += $2} /fresh/ {print s, l, $3; exit}')
check2 "its 18 L are gone in 7.2 s"              "$(echo "${fl:-0 0 9}" | awk '{print ($1 >= 7.1 && $1 <= 7.3 && $2 >= 17.7 && $2 <= 18.3 && $3 == 0)}')" "s, L, L left: ${fl:-?}"
expect "and it is out until fresh tanks are on"  'tool status: the tanks are empty: fresh ones on in (9|10) s'
errors

# Thermite, and the flamethrower on steel (docs/fire.md): "burnt out" lines, "KG on member N burnt out: A cm2 of its
# section melted, P % of it left, T C there" (the 300 x 300 x 10 mm column's plate melts 8.7 cm2 of 116 by heat balance).
run thermite "$@" || { echo "test_game: the thermite run failed" >&2; exit 1; }
expect "thermite script ran to the end"          'DcScript: quit'
charge() { grep -oE "DcFire: DestructBuilding_2: $1 kg of thermite on member [0-9]+ burnt out: .*" "$log" | sed -E 's/.*out: ([0-9.]+) cm2 of its section melted, ([0-9.]+) % of it left, ([0-9]+) C there/\1 \2 \3/'; }
check2 "0.75 kg melts 7.5 % of the steel column" "$(charge 0.75 | awk '{print ($1 >= 8.5 && $1 <= 8.9 && $2 >= 92 && $2 <= 93)}')" "cm2, % left, C: $(charge 0.75)"
check2 "and warms the steel round it a little"   "$(charge 0.75 | awk '{print ($3 >= 60 && $3 <= 95)}')" "$(charge 0.75)"
check2 "5 kg takes a big share of a floor beam"  "$(charge 5.00 | awk '{print ($2 >= 55 && $2 <= 85)}')" "cm2, % left, C: $(charge 5.00)"
check2 "and leaves it hot enough to have lost half its strength" "$(charge 5.00 | awk '{print ($3 >= 580 && $3 <= 900)}')" "$(charge 5.00)"
expect "the frame knows it: the hottest steel"   'DcFire: building 0: .*hottest steel [5-9][0-9][0-9] C'
expect "2 kg lights the walk-up's timber"        'DcFire: DestructBuilding_6: the thermite lit timber; room [0-9]+ \(storey 0\) alight'
expect "on concrete it does nothing"             'DcUI: line burning, [0-9]+ s to go: it does nothing to brick or concrete'
expect "all four charges glow and light the place" 'fires: .*, 4 lights .*; 4 flames of the fire tools'
expect "in the open there is nothing to put it on" 'tool status: no member or floor in reach to put a charge on'
hot=$(grep -oE 'DcUI: line inspect fire: [0-9]+ C' "$log" | grep -oE '[0-9]+ C' | head -1 | grep -oE '^[0-9]+')
check2 "a tank of the flamethrower on a bare column warms it 20-60 K" "$(echo "${hot:-0}" | awk '{print ($1 >= 40 && $1 <= 80)}')" "${hot:-?} C"
errors

run archetypes "$@" || { echo "test_game: the archetypes run failed" >&2; exit 1; }
expect "archetypes script ran to the end"       'DcScript: quit'
# One "designed" line a building as it is spawned, then one state line each, at rest: members, gone, the most a node
# has dropped (m).
designed=$(grep -cE 'DcScript: archetype [0-9]+: designed in' "$log")
ai=$(grep -oE 'DcScript: archetype [^:]+: [0-9]+ members, [0-9]+ gone, dropped -?[0-9.]+ m at most, [a-z ]+,' "$log" |
     sed -E 's/.*: ([0-9]+) members, ([0-9]+) gone, dropped (-?[0-9.]+) m at most, ([a-z ]+),/\1 \2 \3 \4/')
check2 "three buildings are designed from map records" "$([ "$designed" -eq 3 ] && echo 1 || echo 0)" "$designed designed"
check2 "each stands as designed, at rest"       "$(echo "$ai" | awk 'NF {n++; if ($2 != 0 || $3 > 0.1 || $4 != "at" ) f = 1} END {print (n == 3 && !f)}')" "$(echo "$ai" | tr '\n' ';')"
# Each stands on its record's rectangle: its base centre within 0.5 m of one of the three rectangles' centres (map m).
bc=$(grep -oE 'DcScript: archetype [^:]+: .*base centre at map \(-?[0-9.]+, -?[0-9.]+\) m' "$log" | sed -E 's/.*\((-?[0-9.]+), (-?[0-9.]+)\) m$/\1 \2/')
check2 "each stands where its record is"        "$(echo "$bc" | awk 'BEGIN {split("-190.01 -103.59 -183.75 -50.25 -140.86 -56.19", e)} NF {n++; ok = 0; for (k = 1; k <= 3; ++k) {dx = $1 - e[2 * k - 1]; dy = $2 - e[2 * k]; if (dx * dx + dy * dy <= 0.25) ok = 1}; if (!ok) f = 1} END {print (n == 3 && !f)}')" "$(echo "$bc" | tr '\n' ';')"
grep -oE 'DcScript: archetype [0-9]+: designed in [0-9.]+ s: [^,]+' "$log" | sed 's/^/info /'
errors

# A city map: a package staged without maps/ skips it.
if [[ " $* " == *" --packaged "* && ! -f $root/build/package/Linux/Destructinator/maps/bryant-park.dcmap ]]; then
    echo "skip the city map: the package has no maps/"
else
    run city_test "$@" --map "/Engine/Maps/Entry?DcMap=bryant-park" || { echo "test_game: the city run failed" >&2; exit 1; }
    expect "the Bryant Park map loads"           'LogDestructCity: city bryant-park \(Bryant Park\): [0-9]+ buildings'
    # Each "city" line: x y, m over the floor, the floor's m over the terrain, movement mode.
    pl=$(grep -oE 'player at .*' "$log" | sed -E 's/player at x (-?[0-9.]+) y (-?[0-9.]+), feet -?[0-9.]+ m above the terrain, (-?[0-9.]+) m above the floor \([^,]*, (-?[0-9.]+) m above the terrain, normal z [0-9.]+\), ([A-Za-z]+).*/\1 \2 \3 \4 \5/')
    first=$(echo "$pl" | head -1) last=$(echo "$pl" | tail -1)
    check2 "the player starts on the sidewalk"   "$(echo "$first" | awk '{print ($4 >= 0.1 && $4 <= 0.2 && $3 <= 0.05 && $5 == "Walking")}')" "x y, m over the floor, floor over the terrain, movement: $first"
    check2 "and walks 10 m along it"             "$(echo "$first $last" | awk '{print (sqrt(($6 - $1)^2 + ($7 - $2)^2) >= 10 && $9 >= 0.1 && $9 <= 0.2 && $10 == "Walking")}')" "from $first to $last"
    errors

    # Breakable city buildings (docs/maps.md, "Breakable buildings"): tools/scripts/city_break.txt has the 6-storey
    # building of 1930 south of 42nd Street (building 267) and its neighbours made breakable as the player stands by
    # them, cuts its two lowest storeys, and checks that it comes down, that its neighbours stand and that its pile
    # comes to rest on the street and the ground round it, mostly on its own site.
    run city_break "$@" --map "/Engine/Maps/Entry?DcMap=bryant-park" || { echo "test_game: the city break run failed" >&2; exit 1; }
    expect "city break script ran to the end"     'DcScript: quit'
    expect "the building goes live"               'city: building 267 \(record 267, .*\) live: designed in'
    lives=$(grep -cE 'city: building [0-9]+ \(record [0-9]+, .*\) live: designed in' "$log")
    check2 "and its neighbours round the player"  "$(echo "$lives" | awk '{print ($1 >= 4)}')" "buildings gone live: $lives"
    cut=$(grep -oE 'city building 267: [0-9]+ columns and walls cut' "$log" | grep -oE '[0-9]+ columns' | grep -oE '^[0-9]+')
    # The sedan on West 40th Street (carinfo's numbers, as for the vehicle run): standing on the street's mesh ground,
    # whose cross slope there is 5 degrees, and after 4 s flat out along it.
    ccars=$(grep -A1 'DcScript: carinfo' "$log" | grep -E 'DcScript: car: [a-z]+ ' | sed -E 's/.*DcScript: car: [a-z]+ //' |
            while read -r l; do echo "$l" | grep -oE -- '-?[0-9]+(\.[0-9]+)?' | head -20 | tr '\n' ' '; echo; done)
    ccar() { echo "$ccars" | sed -n "$1p"; }
    check2 "a car stands on the city's street"    "$(ccar 1 | awk '{print ($5 == 4 && $16 < 8 && $1 < 0.5 && $1 > -0.5 && $14 > -1.0)}')" "$(ccar 1)"
    check2 "and drives off along it"              "$(echo "$(ccar 1) | $(ccar 2)" | awk -F'|' '{split($1, a, " "); split($2, b, " "); print (b[1] >= 30 && b[5] == 4 && sqrt((b[12] - a[12]) ^ 2 + (b[13] - a[13]) ^ 2) >= 15 && b[14] - a[14] > -1 && b[14] - a[14] < 1)}')" "$(ccar 2)"
    # The thermal lance from the street on its nearest ground-storey column ("target": member M of B, D m), then its
    # second cityinfo line: members damaged.
    tgt=$(sed -n '/city building 267: aiming at column/,$p' "$log" | grep -m1 -oE 'member -?[0-9]+ of [A-Za-z_0-9]+, [0-9.]+ m' |
          sed -E 's/member (-?[0-9]+) of ([A-Za-z_0-9]+), ([0-9.]+) m/\1 \2 \3/')
    check2 "the player aims at one of its columns"   "$(echo "${tgt:--1 none 99}" | awk '{print ($1 >= 0 && $2 != "none" && $3 <= 1.5)}')" "target: ${tgt:-?}"
    lanced=$(grep -oE 'DcScript: city building 267 \(.*\): (at rest|moving), [0-9]+ of' "$log" | sed -n 2p | grep -oE '[0-9]+ of$' | grep -oE '^[0-9]+')
    check2 "the thermal lance burns into it"      "$(echo "${lanced:-0}" | awk '{print ($1 >= 1)}')" "members damaged after 3 s of the lance: ${lanced:-?}"
    check2 "its two lowest storeys are cut"       "$(echo "${cut:-0}" | awk '{print ($1 >= 10)}')" "members cut: ${cut:-?}"
    # The last cityinfo: each live building's mass centre against where it was when it went live, m.
    blk=$(awk '/DcScript: city breakable buildings:/ {b = ""} /DcScript: city building [0-9]+ \(record/ {b = b $0 "\n"} END {printf "%s", b}' "$log")
    drop=$(echo "$blk" | grep 'city building 267 (' | grep -oE '[-+][0-9.]+ m\)$' | grep -oE '[-+][0-9.]+')
    check2 "it comes down"                        "$(echo "${drop:-0}" | awk '{print ($1 <= -5)}')" "its mass centre moved ${drop:-?} m"
    others=$(echo "$blk" | grep -v 'city building 267 (' | grep -oE '[-+][0-9.]+ m\)$' | grep -oE '[-+][0-9.]+')
    check2 "its neighbours stand"                 "$(echo "$others" | awk 'NF {n++; if ($1 < -0.5 || $1 > 0.5) f = 1} END {print (n >= 3 && !f)}')" "their mass centres moved (m): $(echo $others)"
    expect "it comes to rest"                     'DcScript: all buildings at rest'
    pile=$(grep -oE 'DcScript: [0-9]+ debris pieces, [0-9]+ moving, centres at -?[0-9.]+ to -?[0-9.]+ m, fastest [0-9.]+' "$log" | tail -1)
    lowv=$(echo "$pile" | sed -E 's/.*centres at (-?[0-9.]+) to .*fastest ([0-9.]+)$/\1 \2/')
    # (The street there is 1.6 m below the map's origin height, world z = 0.)
    check2 "its pile rests on the street"         "$(echo "${lowv:--99 99}" | awk '{print ($1 >= -4 && $2 <= 0.5)}')" "${pile:-no debrisinfo}"
    near=$(grep -oE 'city debris within 40 m .*' "$log" | tail -1 | sed -E 's/.*: ([0-9]+) of ([0-9]+) pieces, ([0-9]+) of ([0-9]+) t$/\3 \4/')
    check2 "mostly on its own site"               "$(echo "${near:-0 0}" | awk '{print ($2 > 0 && $1 >= 0.8 * $2)}')" "t within 40 m, of all: ${near:-?}"
    expect "and nothing goes through the ground"  "city debris under -20\.0 m: 0 pieces"
    errors
fi

# What stands in the test block when it is played: all of it placed, nothing leaking, and the player can drive the sedan.
run playset "$@" || { echo "test_game: the playset run failed" >&2; exit 1; }
expect "playset script ran to the end"          'DcScript: quit'
expect "5 vehicles and 4 fuel tanks are placed" 'DcPlaySet: 5 vehicles, 4 tanks'
holes=$(grep -oE '[0-9]+ holes' "$log" | grep -vc '^0 ')
check2 "none of the tanks leaks"                "$(grep -q 'DcScript: fuel at' "$log" && (( holes == 0 )) && echo 1 || echo 0)" "$holes tanks with holes"
kmh=$(grep -oE 'car: sedan -?[0-9.]+ km/h' "$log" | tail -1 | grep -oE -- '-?[0-9.]+')
check2 "the player gets in and drives off"      "$(awk -v k="${kmh:-0}" 'BEGIN{print (k > 15)}')" "sedan at ${kmh:-?} km/h"

# The spawn menu (docs/ui.md), tools/scripts/ui_spawn.txt: F1's key list (not Unreal's wireframe view); a vehicle of
# each kind and the fuel tanks where the camera looks, standing; the sedan got into with G, driven and left; places they
# won't go and why; Remove last and Remove all; the Ships tab's trip to the workboat.
run ui_spawn "$@" || { echo "test_game: the spawn menu run failed" >&2; exit 1; }
expect "spawn script ran to the end"             'DcScript: quit'
expect "F1 opens the key list over play"          'DcUI: screen keys, map TestBlock'
after "and F1 again closes it"                    'DcUI: screen keys, map TestBlock' 'DcUI: screen none, map TestBlock'
count "F1 doesn't turn the view to wireframe"     'view mode (wireframe|[0-9])' 0
expect "the key list has F1 and the car's keys"   'DcUI: line This key list: F1'
expect "and says how to drive"                    'DcUI: line Walk; in a car, W drives, S brakes then reverses, A D steer: W, S, D, A'
for v in Sedan "Box truck" "City bus" "Gasoline tanker" "LPG truck"; do
    expect "the Vehicles tab has the $v"          "DcUI: line \[$v\] [0-9.]+ m long"
done
sd=$(grep -oE 'DcSpawn: sedan at \([-0-9.]+, [-0-9.]+, [-0-9.]+\) m, facing [-0-9]+' "$log" | head -1 | grep -oE '[-0-9.]+' | tr '\n' ' ')
check2 "the sedan stands where the camera looks, side on" "$(echo "$sd" | awk '{print ($1 < -55 && $1 > -58 && $2 > 39 && $2 < 41 && $4 == 90)}')" "x y z yaw: ${sd:-?}"
c1=$(grep -oE 'car: sedan .*' "$log" | head -1)
check2 "on its four wheels, level"               "$(echo "$c1" | grep -qE '4 of 4 wheels down.*tilt 0\.[0-9] deg' && echo 1 || echo 0)" "${c1:0:160}"
expect "beside it the HUD says G gets in"         'DcUI: hint "G get in the sedan'
expect "in it, the HUD has the driving keys"      'DcUI: hint "W drive   S brake, reverse   AD steer   Space hand brake   G get out'
dr=$(grep -oE 'car: sedan [-0-9.]+ km/h \(top [0-9.]+\).*at \([-0-9.]+, [-0-9.]+' "$log" | sed -n '1p;$p' | sed -E 's/.*top ([0-9.]+)\).*at \([-0-9.]+, ([-0-9.]+)/\1 \2/' | tr '\n' ' ')
check2 "it drives off along its length"           "$(echo "$dr" | awk '{print ($3 >= 30 && $4 - $2 >= 20)}')" "top km/h, y before and after: ${dr:-?}"
after "and G gets out again"                      'DcUI: hint "W drive' 'DcUI: hint "G get in the sedan'
nf=$(grep -oE 'DcUI: line \[[A-Za-z ]+ tank\] A vertical storage tank 6 m across' "$log" | sort -u | wc -l)
check2 "the Fuel tab has a storage tank of each product" "$([ "$nf" -eq 6 ] && echo 1 || echo 0)" "$nf of 6"
nl=$(grep -oE 'DcUI: line \[[A-Za-z ()]+\] A pressure tank \(bullet\)' "$log" | sort -u | wc -l)
check2 "and the LPG and butane tanks"              "$([ "$nl" -eq 2 ] && echo 1 || echo 0)" "$nl of 2"
fl=$(grep -oE 'fuel at [0-9]+ s: tank 0 .*' "$log" | head -1)
check2 "the tanks and tankers hold their fuel"    "$(echo "$fl" | grep -qE 'tank 0 135\.72 m3 left.*tank 1 23440 kg at 7\.4 bar g.*tank 5 [0-9.]+ m3 left.*tank 6 [0-9]+ kg at 7\.4 bar g' && echo 1 || echo 0)" "${fl:0:200}"
cars=$(sed -n '/DcScript: carinfo all/,/DcScript: fuelinfo/p' "$log" | grep -cE 'car: [a-z]+ .* ([0-9]) of \1 wheels down')
check2 "all five vehicles stand on their wheels"  "$([ "$cars" -eq 5 ] && echo 1 || echo 0)" "$cars of 5"
expect "no room round the tower's column"         "can't spawn tank-diesel: no room for the diesel tank there: a building is in the way"
expect "nothing in reach at the sky"              "can't spawn sedan: there's no ground to put it on within 60 m"
expect "a truck in the way"                       "can't spawn tank-diesel: no room for the diesel tank there: a truck is in the way"
expect "Remove last takes the truck"              'DcSpawn: removed the box truck; 6 left'
expect "Remove all the other six"                 'DcSpawn: removed all: 6'
expect "after which no vehicle is left"           'DcScript: car: none'
expect "and no tank"                              'fuel at [0-9]+ s: tank 0 gone; tank 1 gone; tank 2 gone; tank 3 gone; tank 4 gone; tank 5 gone; tank 6 gone'
expect "Ships takes the player to the workboat"   'DcSpawn: boat: the player on the quay .*; afloat'
expect "the basin is no place for a car"          "can't spawn sedan: that's the basin"
errors

# The spawn menu on Bryant Park, tools/scripts/ui_spawn_city.txt: a sedan on West 42nd Street, 2.8 m below the map's
# origin, stands on the road (the debris world's ground is the city's streets, as mesh solids) and drives along it; a
# storage tank stands there too; no boat on a city map.
if [[ " $* " == *" --packaged "* && ! -f $root/build/package/Linux/Destructinator/maps/bryant-park.dcmap ]]; then
    echo "skip the city spawn: the package has no maps/"
else
    run ui_spawn_city "$@" --map "/Engine/Maps/Entry?DcMap=bryant-park" || { echo "test_game: the city spawn run failed" >&2; exit 1; }
    expect "city spawn script ran to the end"     'DcScript: quit'
    expect "no flat slab, a floor 100 m down"     'DcDebris: ground: 0 boxes, a floor at -100\.0 m$'
    expect "the city's streets are the debris world's ground" 'city: ground tile [0-9]+ in the debris world \([0-9]+ triangles'
    gz=$(grep -oE 'DcSpawn: sedan at \([-0-9.]+, [-0-9.]+, [-0-9.]+\)' "$log" | head -1 | grep -oE '[-0-9.]+\)$' | tr -d ')')
    cz=$(grep -oE 'car: sedan .*' "$log" | head -1)
    check2 "the sedan stands on the street, not on the old slab" "$(echo "$cz" | grep -qE '4 of 4 wheels down' && echo "$cz ${gz:-0}" | sed -E 's/.* at \([-0-9.]+, [-0-9.]+, ([-0-9.]+)\) m heading.* ([-0-9.]+)$/\1 \2/' | awk '{print ($2 < -2.4 && $2 > -3.2 && $1 - $2 > 0.3 && $1 - $2 < 0.7)}' || echo 0)" "ground ${gz:-?}; ${cz:0:200}"
    cd=$(grep -oE 'car: sedan .* at \([-0-9.]+, [-0-9.]+, [-0-9.]+\)' "$log" | sed -n '1p;$p' | grep -oE 'at \([-0-9.]+, [-0-9.]+, [-0-9.]+\)$' | grep -oE '[-0-9.]+' | tr '\n' ' ')
    check2 "and drives 10 m down it"              "$(echo "$cd" | awk '{d = sqrt(($4 - $1)^2 + ($5 - $2)^2); print (d >= 10 && $6 - $3 < 1)}')" "x y z before and after: ${cd:-?}"
    expect "the gasoline tank stands on the street" 'DcSpawn: tank-gasoline at \([-0-9.]+, [-0-9.]+, -2\.[4-9][0-9]\) m'
    expect "and holds its 136 m3"                 'tank 0 135\.72 m3 left'
    expect "no boat on a city map"                "can't spawn boat: there's no water on this map"
    errors
fi

# Road tankers (docs/fuel.md): the lance holes a gasoline tanker's compartment 1 (1.91 m across, 4.64 m3) 0.5 m up its
# side: by Torricelli about 27 L/s pours out until the level is down to the hole (1.04 m3 left), and the truck is
# lighter by what left it. The fire under the LPG truck parked beside it opens its relief valve and BLEVEs it. A second
# tanker run at 80 km/h into the tower's corner column tears its front compartment, above the liquid.
run tanker "$@" || { echo "test_game: the tanker run failed" >&2; exit 1; }
expect "tanker script ran to the end"            'DcScript: quit'
expect "the tanker's compartments are loaded"    'tank 1: compartment 1 of DestructVehicle_[0-9]+, gasoline, 1\.80 m long and 1\.91 m across, 4\.64 m3 in it'
expect "the lance holes compartment 1"           'DcFuel: tank 1 holed by the Thermal lance'
th=$(grep -oE 'tool status: holed the tank: [0-9]+ cm2, [0-9.]+ L/s' "$log" | tail -1 | sed -E 's/.*: ([0-9]+) cm2, ([0-9.]+) L.s/\1 \2/')
check2 "its hole and flow are Torricelli's"     "$(echo "$th" | awk '{print ($1 >= 80 && $1 <= 115 && $2 >= 22 && $2 <= 33)}')" "cm2, L/s: ${th:-?}"
t1=$(grep -oE 'tank 1 [0-9.]+ m3 left' "$log" | tail -1 | grep -oE '[0-9.]+ m3' | grep -oE '^[0-9.]+')
lat=$(grep -oE "fuel at [0-9]+ s: tank 0 [^;]*; \(on [^,]*, [0-9]+ kg of it in its payload, the vehicle's lattice [0-9]+ kg" "$log" | sed -n '1p;$p' | grep -oE 'lattice [0-9]+' | grep -oE '[0-9]+' | tr '\n' ' ')
check2 "it drains to the hole; the truck is lighter by it" "$(echo "${t1:-0} $lat" | awk '{d = (4.64 - $1) * 740; print ($1 >= 0.95 && $1 <= 1.15 && ($2 - $3) - d < 25 && d - ($2 - $3) < 25)}')" "m3 left, lattice kg before and after: ${t1:-?} $lat"
expect "the lance's flame lights the spill"     'DcFuel: the gasoline spill is alight'
expect "the crash tears the front compartment"   'DcFuel: tank 5 torn: [0-9]+ of its [0-9]+ beams broken'
expect "the LPG truck's relief valve opens"      'DcFuel: tank 4: relief valve open at 17\.[2-9] bar g'
lb=$(grep -oE 'BLEVE of tank 4 after [0-9]+ s: [0-9]+ kg .*fireball [0-9]+ m' "$log" | sed -E 's/.*after ([0-9]+) s: ([0-9]+) kg.*fireball ([0-9]+) m/\1 \2 \3/')
check2 "the LPG truck BLEVEs in the fire"        "$(echo "$lb" | awk '{print ($1 >= 120 && $1 <= 600 && $2 >= 2500 && $3 >= 75 && $3 <= 95)}')" "s, kg, fireball m: ${lb:-?}"

# Fires' looks (docs/effects.md, "Flames and smoke"): a 1 m3 gasoline spill burning away from the buildings (about
# 140 m2: 300-400 MW) and the 10-storey tower's fire at 60 fire seconds a game second, reported at 10, 30 and 60 s.
run firefx "$@" || { echo "test_game: the firefx run failed" >&2; exit 1; }
expect "firefx script ran to the end"           'DcScript: quit'
ff=$(grep -oE 'fires: [0-9]+ flames \([0-9]+ pool, [0-9]+ window, [0-9]+ fireball, [0-9]+ flash front\), [0-9]+ lights \(brightest [0-9.e+]+ cd\), [0-9]+ smoke plumes' "$log" |
    sed -E 's/fires: ([0-9]+) flames \(([0-9]+) pool, ([0-9]+) window.*, ([0-9]+) lights \(brightest ([0-9.e+]+) cd\), ([0-9]+) smoke plumes/\1 \2 \3 \4 \5 \6/')
check2 "the pool fire is drawn: a flame, its light, its plume" "$(echo "$ff" | sed -n 1p | awk '{print ($2 == 1 && $4 >= 1 && $5 >= 1e4 && $5 <= 1e6 && $6 >= 1)}')" "10 s: flames, pool, window, lights, cd, plumes: $(echo "$ff" | sed -n 1p)"
check2 "the tower's windows flame; one plume a fire" "$(echo "$ff" | sed -n 3p | awk '{print ($2 == 1 && $3 >= 4 && $6 == 2)}')" "60 s: $(echo "$ff" | sed -n 3p)"
pp=$(grep -oE 'plume 0: fed [0-9.]+ MW, [0-9.]+ kg of soot in the air \([0-9.]+ let out\), smoke up to [0-9]+ m and [0-9]+ m downwind' "$log" | tail -1 |
    sed -E 's/.*fed ([0-9.]+) MW, ([0-9.]+) kg.*\(([0-9.]+) let out\), smoke up to ([0-9]+) m and ([0-9]+) m.*/\1 \2 \3 \4 \5/')
# A 300-400 MW fire's smoke in a 3 m/s wind: Briggs' bent-over plume is about 170 m up 270 m downwind.
check2 "the pool fire's smoke rises and drifts"  "$(echo "$pp" | awk '{print ($1 >= 200 && $1 <= 500 && $4 >= 100 && $5 >= 100)}')" "60 s: MW, kg aloft, kg out, m up, m downwind: ${pp:-?}"
check2 "its soot is all accounted for"          "$(echo "$pp" | awk '{d = $3 - $2; print ($3 > 5 && d * d <= (0.02 * $3) ^ 2)}')" "60 s: ${pp:-?}"
errors
[ -s "$nocmd" ] && fail=1
exit $fail

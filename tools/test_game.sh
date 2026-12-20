#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Headless game test (no rendering, no GPU): runs tools/scripts/tools.txt in the game with -nullrhi and
# checks by effect, from the log, that each tool did what it should and the frame settled afterwards; then
# tools/scripts/push_debris.txt, that the player's capsule pushes a debris pile; then tools/scripts/concrete.txt,
# that the concrete tower loses only the bays round a cut column and comes to rest; then tools/scripts/walkup.txt,
# that the brick walk-up arches over a cut pier, and after a long cut in a party wall loses the floors on that
# side, keeps the rest of its walls, throws nothing far and comes to rest; then tools/scripts/wreckingball.txt, that
# the crane's ball swung into the walk-up's front wall knocks out one pier with one blow, the wall above arches
# over the gap, and it comes to rest.
# Exit 0 if every check passes. Log: build/logs/game.log. Arguments go to tools/game.sh (e.g. --packaged).
set -uo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
log=$root/build/logs/game.log
"$root/tools/game.sh" --nullrhi "$@" -DcScriptFile="$root/tools/scripts/tools.txt" || { echo "test_game: the game run failed" >&2; exit 1; }

fail=0
expect() {  # expect DESCRIPTION REGEX
    if grep -qE "$2" "$log"; then echo "ok   $1"; else echo "FAIL $1 (no line matching: $2)"; fail=1; fi
}
expect "script ran to the end"                 'DcScript: quit'
expect "hammer makes no impression on steel"   'tool status: makes no impression on this material'
expect "grinder: 0.8 % of the section in 3 s"  'tool status: 0\.8 % of the section gone'
expect "lance: 13.8 % after 5 s more"          'tool status: 13\.[6-9] % of the section gone'
expect "five C4 blocks placed"                 'tool status: 2\.85 kg on this member, 2\.3 kg cuts it through'
expect "C4 cuts the column"                    'Detonated 2\.85 kg of C4 on 1 members, 1 cut through'
expect "the frame comes to rest"               'DcScript: all buildings at rest'
errors() {
    if grep -qE "DcScript: bad command|wait timed out|Fatal error|Assertion failed" "$log"; then
        echo "FAIL errors in the log:"; grep -E "DcScript: bad command|wait timed out|Fatal error|Assertion failed" "$log" | head -5
        fail=1
    fi
}
errors

"$root/tools/game.sh" --nullrhi "$@" -DcScriptFile="$root/tools/scripts/push_debris.txt" || { echo "test_game: the push run failed" >&2; exit 1; }
expect "push script ran to the end"            'DcScript: quit'
# "N debris pieces, M moving, ..., fastest V m/s", in order: asleep, then the player walking through, then asleep.
info=$(grep -oE 'DcScript: [0-9]+ debris pieces, [0-9]+ moving, .*fastest [0-9.]+ m/s' "$log" |
       sed -E 's/.* ([0-9]+) moving.*fastest ([0-9.]+) m\/s/\1 \2/')
check() {  # check DESCRIPTION CONDITION
    if [ "$2" = 1 ]; then echo "ok   $1"; else echo "FAIL $1 (moving, fastest: $(echo $info | tr '\n' ' '))"; fail=1; fi
}
check "the pile is asleep before the player"    "$(echo "$info" | head -1 | awk '{print ($1 == 0)}')"
check "the player's capsule pushes the pile"    "$(echo "$info" | awk '$1 >= 10 && $2 >= 2 {f=1} END {print f+0}')"
check "the pile goes back to sleep"             "$(echo "$info" | tail -1 | awk '{print ($1 == 0)}')"
errors

"$root/tools/game.sh" --nullrhi "$@" -DcScriptFile="$root/tools/scripts/concrete.txt" || { echo "test_game: the concrete run failed" >&2; exit 1; }
expect "concrete script ran to the end"        'DcScript: quit'
expect "the cut concrete tower comes to rest"  'DcScript: all buildings at rest'
# Building 2 is the 10-storey concrete tower (40 m). "building 2: ... highest H m", in order.
high=$(grep -oE 'building 2: .*highest [0-9.]+ m' "$log" | sed -E 's/.*highest ([0-9.]+) m/\1/')
pieces=$(grep -oE 'DcScript: [0-9]+ debris pieces' "$log" | tail -1 | grep -oE '[0-9]+')
check2() {  # check2 DESCRIPTION CONDITION DETAIL
    if [ "$2" = 1 ]; then echo "ok   $1"; else echo "FAIL $1 ($3)"; fail=1; fi
}
check2 "nothing is thrown above its roof"       "$(echo "$high" | awk '$1 > 41 {f=1} END {print 1 - f}')" "highest: $(echo $high)"
check2 "the rest of its frame stands"           "$(echo "$high" | tail -1 | awk '{print ($1 >= 39.9)}')" "highest: $(echo $high)"
check2 "only the bays round the column fall"    "$([ "${pieces:-0}" -gt 100 ] && [ "${pieces:-0}" -lt 320 ] && echo 1 || echo 0)" "$pieces debris pieces"
errors

"$root/tools/game.sh" --nullrhi "$@" -DcScriptFile="$root/tools/scripts/walkup.txt" || { echo "test_game: the walk-up run failed" >&2; exit 1; }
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

"$root/tools/game.sh" --nullrhi "$@" -DcScriptFile="$root/tools/scripts/wreckingball.txt" || { echo "test_game: the wrecking-ball run failed" >&2; exit 1; }
expect "wrecking-ball script ran to the end"   'DcScript: quit'
# "crane: ball V m/s (fastest F), A deg out on L m of cable, STATE; hardest blow P MN, B blows, K broken", in order:
# let go, 3 s later (the blow), 8 s later, at rest.
crane=$(grep -oE 'DcScript: crane: ball .*broken' "$log" |
        sed -E 's/.*fastest ([0-9.na-]+)\), ([0-9.na-]+) deg.*blow ([0-9.na-]+) MN, ([0-9]+) blows, ([0-9]+) broken/\1 \2 \3 \4 \5/')
w3b=$(grep -oE 'building 3: .*highest [0-9.na-]+ m.*' "$log" | tail -1)
check2 "the crane is brought in and hauls the ball back" "$(echo "$crane" | head -1 | awk '{print ($2 >= 35 && $2 <= 50)}')" "$(echo "$crane" | head -1)"
check2 "the ball swings in at 6-9 m/s"          "$(echo "$crane" | sed -n 2p | awk '{print ($1 >= 6 && $1 <= 9)}')" "$(echo "$crane" | sed -n 2p)"
check2 "one blow of 50-150 kN knocks the pier out" "$(echo "$crane" | sed -n 2p | awk '{print ($3 >= 0.05 && $3 <= 0.15 && $5 == 1)}')" "$(echo "$crane" | sed -n 2p)"
check2 "the wall arches over the gap"           "$(echo "$w3b" | awk '{for (i = 1; i < NF; ++i) if ($i == "highest") print ($(i + 1) >= 16.4)}')" "$w3b"
check2 "the walk-up comes to rest"              "$(echo "$w3b" | grep -q 'at rest' && echo 1 || echo 0)" "$w3b"
errors
exit $fail

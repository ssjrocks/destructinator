#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Headless game test (no rendering, no GPU): runs tools/scripts/tools.txt in the game with -nullrhi and
# checks by effect, from the log, that each tool did what it should and the frame settled afterwards.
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
if grep -qE "DcScript: bad command|wait timed out|Fatal error|Assertion failed" "$log"; then
    echo "FAIL errors in the log:"; grep -E "DcScript: bad command|wait timed out|Fatal error|Assertion failed" "$log" | head -5
    fail=1
fi
exit $fail

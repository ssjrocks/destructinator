# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Run inside the editor (-ExecutePythonScript=...): quits the editor cleanly once shader compiling has
# stopped, meaning no ShaderCompileWorker started by this editor has used CPU time for DC_IDLE_SECONDS
# (default 120). Gives up and quits after DC_MAX_SECONDS (default 90 min) whatever happens.
# Progress goes to the editor log as "LogPython: destructinator: ...".
import os
import time

import unreal

IDLE = float(os.environ.get("DC_IDLE_SECONDS", "120"))
LIMIT = float(os.environ.get("DC_MAX_SECONDS", str(90 * 60)))
TICK = os.sysconf("SC_CLK_TCK")
ME = os.getpid()

_start = time.monotonic()
_last_cpu = -1.0
_last_change = _start
_next_check = 0.0
_next_report = 0.0
_handle = None


def _worker_cpu():
    """CPU seconds used so far by this editor's shader compile workers, and how many there are."""
    total = 0
    count = 0
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/stat") as f:
                stat = f.read()
        except OSError:
            continue
        close = stat.rfind(")")
        comm = stat[stat.find("(") + 1:close]
        fields = stat[close + 2:].split()
        if int(fields[1]) != ME or not comm.startswith("ShaderCompile"):
            continue
        total += int(fields[11]) + int(fields[12])  # utime + stime
        count += 1
    return total / TICK, count


def _quit(why):
    unreal.log(f"destructinator: {why}; quitting the editor")
    if _handle is not None:
        unreal.unregister_slate_post_tick_callback(_handle)
    # -ExecutePythonScript closes the editor as soon as this flag is cleared.
    unreal.EditorPythonScripting.set_keep_python_script_alive(False)
    unreal.SystemLibrary.quit_editor()


def _tick(_delta):
    global _last_cpu, _last_change, _next_check, _next_report
    now = time.monotonic()
    if now < _next_check:
        return
    _next_check = now + 5
    cpu, workers = _worker_cpu()
    if cpu != _last_cpu:
        _last_cpu = cpu
        _last_change = now
    if now >= _next_report:
        _next_report = now + 60
        unreal.log(f"destructinator: {workers} shader workers, {cpu:.0f} CPU-s so far, "
                   f"{now - _start:.0f} s since start")
    if now - _last_change >= IDLE:
        _quit(f"shader workers idle for {IDLE:.0f} s ({cpu:.0f} CPU-s in total)")
    elif now - _start >= LIMIT:
        _quit(f"time limit of {LIMIT:.0f} s reached")


# -ExecutePythonScript closes the editor once the script returns, unless the script asks to stay alive.
unreal.EditorPythonScripting.set_keep_python_script_alive(True)
_handle = unreal.register_slate_post_tick_callback(_tick)
unreal.log(f"destructinator: watching shader workers (idle {IDLE:.0f} s, limit {LIMIT:.0f} s)")

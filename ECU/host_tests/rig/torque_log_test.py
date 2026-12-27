#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Check the names that the log gives for less torque than the pedal asks for.
usage: torque_log_test.py <rig binary> [random drives, 90] [drive]

Every fault scenario has the names that must appear in torque_lowered_by after the fault,
no more and no less. In all of them, and in random drives, torque below the pedal's request
must never be without a name. drive: the binary is the 60S driving build, with an inverter
that restarts at once (see DRIVE in run_rig.py)."""
import concurrent.futures as cf, os, subprocess, sys

# torque_by_t of logic/torque/torque_chain.h: pedal, Fault, Not ready, Lift pedal, Inverter limit,
# Ceiling, Ramp, Battery limit, Too late, Changed before send
LETTERS = "PFNLICRBTS"
EXPECT = {
    7: "FNR", 8: "FNRB", 9: "FNL", 10: "FL", 11: "FNR",                 # CAN dead
    13: "FLRB", 14: "FNS",                                              # AMS silent, reboots
    15: "RB", 16: "NLRB", 17: "NRS", 18: "NLRB", 19: "FS",              # inverter
    23: "FL",                                                           # pedal wire open
    32: "RB", 34: "FNR", 35: "FNR", 36: "B", 37: "FLRB",                # AMS readings, current
    38: "FNS", 39: "FLRB", 40: "FLRB", 48: "F",
    49: "B", 52: "B",                                                   # free wheels: high speed
    53: "FRBS", 54: "FL", 55: "NRBS", 57: "RB", 58: "FL", 59: "FLRB",
    61: "FN", 62: "FNLRB", 63: "FNL", 64: "FS", 65: "FS", 66: "FS", 67: "FRB", 68: "FL",
    69: "RB", 70: "RB", 71: "NRBS",
}
DRIVE = {10: "F", 13: "FNLRB", 18: "FNRB", 23: "FN", 36: "", 37: "B", 54: "F", 63: "F", 67: "F", 68: "F",
         69: "", 70: "", 71: "NRS"}

rig = sys.argv[1]
drives = int(sys.argv[2]) if len(sys.argv) > 2 else 90
drive = "drive" in sys.argv[3:]
env = {**os.environ, "RIG_TORQUE_LOG": "1", "RIG_CM_RESTART_MS": "0" if drive else "100"}


def run(case):
    out = subprocess.run([rig, case], capture_output=True, text=True, env=env, timeout=120).stdout
    line = next(x for x in out.splitlines() if x.startswith("lowered "))
    words = line.split()
    counts = [int(x) for x in words[1:words.index("by")]]
    assert len(counts) == len(LETTERS), line
    clean = words[words.index("nameless") + 1] == "0" and words[words.index("wrong") + 1] == "0"
    return "".join(c for c, n in zip(LETTERS, counts) if n), clean, line


scenarios = int(subprocess.run([rig], capture_output=True, text=True).stdout)
cases = [str(i) for i in range(scenarios)]
cases += [("", "x", "m")[i % 3] + str(1000 + i) for i in range(drives)]
bad = 0
with cf.ThreadPoolExecutor(os.cpu_count()) as pool:
    for case, (names, clean, line) in zip(cases, pool.map(run, cases)):
        want = {**EXPECT, **(DRIVE if drive else {})}.get(int(case), "") if case in cases[:scenarios] else names
        if names != want or not clean:
            bad += 1
            print(f"FAIL {case}: lowered by {names or 'nothing'}, expected {want or 'nothing'}: {line}")
print(f"{'FAIL' if bad else 'PASS'} names of the torque cuts: {scenarios} scenarios, {drives} random drives")
sys.exit(1 if bad else 0)

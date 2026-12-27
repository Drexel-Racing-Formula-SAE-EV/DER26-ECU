#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Check that two versions of the ECU send the same inverter messages.

    compare_builds.py <old ECU folder> <new ECU folder> [random drives, 1000] [build ...]
    compare_builds.py --self-test

Both versions run every fault scenario and the random drives of the rig, in every build:
  wheels-up, drive            normal rules (RIG_RELAXED=0)
  wheels-up-test, drive-test  the test car (docs/ecu/TEST_RELAXED.md), as in ci/ecu/presets
  model                       the battery step with the current model
  wheels-up-broadcast, drive-broadcast  the test car, the new version with ECU_PI_BROADCAST
  <any of the first five>-asked, drive-broadcast-asked  a laptop asks the new version for values
Each run records every inverter message (time, torque, enable bit, counter) and what the ECU
says about it (reason, rejections, target, resends ...). Any difference fails.
Random drives: a third each of overlapping faults, faults with a random driver, and limits
that change all the time, also between a lost message and its resend.

For the old version use a worktree:  git worktree add /tmp/old <commit>
--self-test compares the tree with itself, and with a copy that sends 0.1 Nm less."""
import concurrent.futures as cf
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUILDS = {
    "wheels-up": {},
    "drive": {"RIG_BUILD": "drive"},
    "wheels-up-test": {"RIG_RELAXED": "1"},
    "drive-test": {"RIG_BUILD": "drive", "RIG_RELAXED": "1"},
    "model": {"RIG_BUILD": "model"},
}
# The new version with something extra on the bus, which must not change a torque message.
EXTRA = {
    "wheels-up-broadcast": ("wheels-up-test", {"RIG_BROADCAST": "1"}),
    "drive-broadcast": ("drive-test", {"RIG_BROADCAST": "1"}),
    **{f"{name}-asked": (name, {}) for name in BUILDS},
    "drive-broadcast-asked": ("drive-test", {"RIG_BROADCAST": "1"}),
}


def build(root, out, name, is_new):
    base, extra = EXTRA.get(name, (name, {}))
    env = {**os.environ, "RIG_BUILD": "", "RIG_RELAXED": "0", "RIG_BROADCAST": "0", **BUILDS[base], **(extra if is_new else {})}
    subprocess.run(["bash", HERE / "build.sh", root, out], env=env, check=True)


def run(rig, case, restart_ms, record):
    env = {k: v for k, v in os.environ.items() if not k.startswith("RIG_")}
    env.update(RIG_CM_RESTART_MS=str(restart_ms), RIG_RECORD=str(record))
    if rig.name.startswith("new-") and rig.name.endswith("-asked"):
        env["RIG_ASK"] = "1"
    r = subprocess.run([rig, case], capture_output=True, text=True, env=env, timeout=120)
    lines = record.read_text().splitlines() if record.exists() else []
    record.unlink(missing_ok=True)
    if not lines or not lines[-1].startswith("end "):
        sys.exit(f"{rig} {case}: no complete record (exit {r.returncode}) {r.stdout} {r.stderr}")
    return lines, r.stdout, r.returncode


def first_difference(old, new):
    for a, b in zip(old, new):
        if a != b:
            return f"\n    old: {a}\n    new: {b}"
    return f"\n    old: {len(old)} lines, new: {len(new)} lines"


def compare(old_root, new_root, drives, names):
    different = 0
    with tempfile.TemporaryDirectory(dir="/dev/shm" if os.path.isdir("/dev/shm") else None) as tmp:
        tmp = Path(tmp)
        jobs = [(root, tmp / f"{side}-{n}", n, side == "new") for n in names for side, root in (("old", old_root), ("new", new_root))]
        with cf.ThreadPoolExecutor(os.cpu_count()) as pool:
            list(pool.map(lambda j: build(*j), jobs))
            for name in names:
                rigs = [tmp / f"old-{name}", tmp / f"new-{name}"]
                scenarios = int(subprocess.run([rigs[0]], capture_output=True, text=True, check=True).stdout)
                cases = [(str(i), ms) for i in range(scenarios) for ms in (0, 100)]
                cases += [(("", "x", "m")[i % 3] + str(1000 + i), (0, 100)[i // 3 % 2]) for i in range(drives)]

                def one(case):
                    a, b = (run(r, *case, tmp / f"{r.name}-{case[0]}-{case[1]}") for r in rigs)
                    sent = [line for line in a[0] if " message " in line]
                    moves = int(a[0][-1].split()[-1])
                    resends = [int(m[1]) for m in (re.search(r"resends (\d+)", line) for line in reversed(a[0][-50:])) if m]
                    return a == b, a, b, len(sent), sum(" enable 1 " in line for line in sent), moves, (resends or [0])[0]

                bad = total = driving = moves = resends = 0
                for case, (same, a, b, sent, enabled, moved, resent) in zip(cases, pool.map(one, cases)):
                    total += sent
                    driving += enabled
                    moves += moved
                    resends += resent
                    if not same:
                        bad += 1
                        if bad <= 3:
                            print(f"  {name}, case {case[0]}, inverter restart {case[1]} ms:" + first_difference(a[0], b[0]))
                print(f"{'DIFFERENT' if bad else 'same'}: {name}: {bad} of {len(cases)} runs differ, "
                      f"{total} messages, {driving} with torque, {resends} resends, "
                      f"limits changed before {moves} of them")
                if not driving:
                    sys.exit(f"{name}: no run had torque, so nothing was compared")
                different += bad
    return different


def self_test():
    root = HERE.parents[1]
    names = ["wheels-up", "model"]
    if compare(root, root, 30, names):
        sys.exit("FAIL compare tool: a version differs from itself")
    with tempfile.TemporaryDirectory() as tmp:
        copy = Path(tmp) / "ECU"
        for part in ("app", "logic", "drivers", "config", "shared", "board"):
            shutil.copytree(root / part, copy / part, ignore=shutil.ignore_patterns("Drivers", "FreeRTOS"))
        file = copy / "logic/faults/ecu_safety.c"
        text = file.read_text()
        line = "encoded = (uint16_t)torque_cmd;"
        assert text.count(line) == 1
        file.write_text(text.replace(line, "encoded = (uint16_t)(torque_cmd - (torque_cmd > 300));"))
        print("Now with 0.1 Nm less above 30 Nm:")
        if not all(compare(root, copy, 0, [n]) for n in names):
            sys.exit("FAIL compare tool: 0.1 Nm less was not found")
    print("PASS compare tool")


if __name__ == "__main__":
    if sys.argv[1:] == ["--self-test"]:
        self_test()
    elif len(sys.argv) < 3:
        sys.exit(__doc__)
    else:
        rest = sys.argv[3:]
        count = int(rest.pop(0)) if rest and rest[0].isdigit() else 1000
        if compare(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), count, rest or [*BUILDS, *EXTRA]):
            sys.exit("FAIL the inverter messages differ")
        print("PASS every inverter message is the same")

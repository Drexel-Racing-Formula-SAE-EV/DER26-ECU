#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Check the values that a laptop can read (app/values_table.h). usage: values_test.py <ecu_rig>

A normal drive and one with lost messages, with a request every millisecond (RIG_ASK):
 - every value is answered, 60 to 100 replies a second,
 - at most one reply after each torque command, done before the next one,
 - the replies agree with the messages to the inverter,
 - without a request there is none.
That no torque message changes is the job of compare_builds.py (the -asked builds)."""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

bad = []


def check(ok, text):
    if not ok:
        bad.append(text)


def drive(case, ask):
    with tempfile.NamedTemporaryFile() as f:
        env = {**os.environ, "RIG_BUS": f.name, "RIG_CM_RESTART_MS": "0", **({"RIG_ASK": "1"} if ask else {})}
        subprocess.run([sys.argv[1], str(case)], env=env, capture_output=True, text=True, timeout=120)
        rows = [line.split() for line in Path(f.name).read_text().splitlines()]
    return [(int(t), int(i, 16), bytes.fromhex(d)) for t, lost, i, d in rows if lost == "0"]


check(not any(i == 0x7D1 for _, i, _ in drive(0, False)), "a reply without a request")
for case in (0, 57):
    bus = drive(case, True)
    torque = [t for t, i, _ in bus if i == 0x0C0]
    replies = [(t, d) for t, i, d in bus if i == 0x7D1]
    rate = len(replies) / ((bus[-1][0] - bus[0][0]) / 1000)
    check(60 <= rate <= 100, f"case {case}: {rate:.0f} replies a second")
    since = None
    for t, i, d in bus:
        if i == 0x0C0:
            check(since is None or t > since, f"case {case}: a reply in the way of the torque command at {t}")
            since = None
        elif i == 0x7D1:
            check(since is None, f"case {case}: two replies after one torque command, at {t}")
            since = t
    reads = {}
    for t, d in replies:
        if d[0] == 0x83 and d[3] == 0:
            reads.setdefault(d[1] | d[2] << 8, []).append((t, int.from_bytes(d[4:8], "little", signed=True)))
    check(len(reads) >= 90 and set(range(len(reads))) == set(reads), f"case {case}: only {len(reads)} values were read")
    if case == 0:
        asked = {t: int.from_bytes(d[:2], "little", signed=True) for t, i, d in bus if i == 0x0C0}
        most = max(asked.values())
        steady = [v for v in reads.values() if len(v) > 3 and max(x for _, x in v) == most]
        check(most > 0 and steady, "no value shows the torque that was sent")
    print(f"case {case}: {len(torque)} torque commands, {rate:.0f} replies a second, {len(reads)} values")
if bad:
    sys.exit("FAIL values of the ECU:\n  " + "\n  ".join(bad[:12]))
print("PASS values of the ECU for a laptop")

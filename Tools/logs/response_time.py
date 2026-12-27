#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Does every task still finish within its period, in the worst case of what was measured?

    python Tools/logs/response_time.py CAN012.BIN [more logs]

Takes the most processor time of one cycle of each task and the interrupt load from the
logs (0x6CA of the AMS, 0x6F4 of the ECU) and works out the longest time from the start of
a period to the end of the cycle: all tasks above it start at the same moment, each takes
its longest time, and the longest wait for a mutex comes on top. Exit code 1 if a task
does not fit. The time a task sleeps or waits for an answer inside a cycle is not known
here, so the cell chip task may take longer than shown.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import decode_can_log as decode  # noqa: E402

# Name as in decode_can_log.py: (priority, period in ms). None: works when there is something
# to do, so it is only counted against the tasks below it. app/app.h of each board.
ECU = {"CAN receive": (18, 1), "error": (17, 10), "RTD": (15, 20), "CAN": (14, 10), "APPS": (10, 10), "BPPC": (8, 10), "BSE": (7, 10),
       "cooling": (6, 200), "command line": (5, None), "accelerometer": (4, 50), "dashboard": (3, 200),
       "logger": (2, None)}
AMS = {"error": (17, 50), "current": (12, 20), "cell chips": (11, 100), "CAN": (10, 10), "estimator": (8, 100),
       "fan": (7, 200), "AIR": (7, 500), "IMD": (6, 100), "command line": (4, None)}


def response(name: str, tasks: dict, cost: dict, load: float, one: float, blocked: float) -> float | None:
    """ms, None: more than ten periods."""
    priority, period = tasks[name]
    others = [(tasks[o][1], cost[o]) for o in tasks if o != name and o in cost and tasks[o][0] >= priority
              and tasks[o][1]]
    now = cost[name]
    while True:
        after = cost[name] + blocked + one + now * load + sum(math.ceil(now / p) * c for p, c in others)
        if after > 10 * period:
            return None
        if after - now < 0.001:
            return after
        now = after


def check(board: str, tasks: dict, rows: list[dict]) -> bool:
    cost, late, blocked, load, one = {}, {}, {}, 0.0, 0.0
    for f in rows:
        if f["about"] == "task" and f["name"] in tasks:
            cost[f["name"]] = max(cost.get(f["name"], 0.0), f["longest_cycle_ms"])
            late[f["name"]] = f["late"]
        elif f["about"] == "interrupts":
            load, one = max(load, f["cpu_pct"] / 100.0), max(one, f["longest_ms"])
        elif f["about"] == "lock":
            blocked[f["waited"]] = max(blocked.get(f["waited"], 0.0), f["longest_wait_ms"])
    if not cost:
        return True
    good = True
    print(f"{board}: interrupts {load * 100:.1f} %, longest {one:.2f} ms")
    print(f"  {'task':14} {'period':>7} {'cycle':>8} {'finished':>9}  late")
    for name in sorted((n for n in cost if tasks[n][1]), key=lambda n: -tasks[n][0]):
        worst = response(name, tasks, cost, load, one, blocked.get(name, 0.0))
        fits = worst is not None and worst <= tasks[name][1]
        good &= fits
        print(f"  {name:14} {tasks[name][1]:4} ms {cost[name]:5.2f} ms "
              f"{f'{worst:6.2f} ms' if worst is not None else '    never'}  {late[name]}"
              f"{'' if fits else '   DOES NOT FIT'}")
    return good


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path, nargs="+")
    args = parser.parse_args()
    rows = {0x6CA: [], 0x6F4: []}
    for path in args.log:
        blob = path.read_bytes()
        for at in range(decode.HEADER_SIZE, len(blob) - decode.RECORD.size + 1, decode.RECORD.size):
            _, _, can_id, dlc, _, data, _ = decode.RECORD.unpack_from(blob, at)
            if can_id in rows and dlc == 8 and (fields := decode.decode_fields(can_id, data)):
                rows[can_id].append(fields)
    if not any(rows.values()):
        print("no 0x6CA or 0x6F4 in these logs: firmware too old")
        return 1
    good = [check("AMS", AMS, rows[0x6CA]), check("ECU", ECU, rows[0x6F4])]
    return 0 if all(good) else 1


if __name__ == "__main__":
    raise SystemExit(main())

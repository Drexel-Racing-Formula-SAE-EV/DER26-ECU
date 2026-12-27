#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""How long the CM200 takes to give torque after an enable, from CAN###.BIN.

usage: inverter_restart.py CAN000.BIN [CAN001.BIN ...]

For each enable: the time from the first 0x0AA message that says enabled to the
first 0x0AC message with a commanded torque that is not zero. The log holds only
messages the ECU received, not its own command. That is enough, because the ECU
enables the inverter only together with a torque request and disables it at 0 Nm.
Both messages come every 10 ms, so a time is good to about 10 ms.
"""
from __future__ import annotations

import statistics
import sys
from pathlib import Path

from decode_can_log import HEADER_SIZE, iter_records

MAX_GAP_MS = 50     # messages missing for longer: the time is not known


def find_enables(raw: bytes) -> list[tuple[int, int, str]]:
    """(log time, ms, result) with result "torque", "no torque" or "gap"."""
    found = []
    enabled = None      # not known before the first 0x0AA
    start = None
    last = {}
    now = 0
    for now, _, can_id, dlc, flags, data in iter_records(raw):
        if can_id not in (0x0AA, 0x0AC) or dlc != 8 or flags & 2:
            continue
        gap = any(now - seen > MAX_GAP_MS for seen in last.values())
        last[can_id] = now
        if gap:
            if start is not None:
                found.append((start, now - start, "gap"))
            start = enabled = None
            last = {can_id: now}
        if can_id == 0x0AA:
            was, enabled = enabled, bool(data[6] & 1)
            if enabled and was is False:
                start = now
            elif not enabled and start is not None:
                found.append((start, now - start, "no torque"))
                start = None
        elif start is not None and data[0:2] != b"\0\0":
            found.append((start, now - start, "torque"))
            start = None
    if start is not None:
        found.append((start, now - start, "no torque"))
    return found


def main() -> int:
    if len(sys.argv) < 2 or sys.argv[1].startswith("-"):
        print(__doc__)
        return 2
    times, unanswered, gaps = [], [], 0
    for name in sys.argv[1:]:
        raw = Path(name).read_bytes()
        if len(raw) < HEADER_SIZE or raw[:7] != b"DERCAN1":
            raise SystemExit(f"{name}: not a DER26 raw CAN log")
        for at, ms, result in find_enables(raw):
            text = {"torque": f"{ms} ms", "gap": "messages missing, not counted",
                    "no torque": f"no torque in {ms} ms, not counted"}[result]
            print(f"{Path(name).name} enabled at {at / 1000:.3f} s: {text}")
            if result == "torque":
                times.append(ms)
            elif result == "no torque":
                unanswered.append(ms)
            else:
                gaps += 1
    print(f"count: {len(times)}")
    if times:
        print(f"median: {statistics.median(times):g} ms\nmaximum: {max(times)} ms")
    if unanswered:
        print(f"disabled again before any torque: {len(unanswered)}, the longest after {max(unanswered)} ms")
    if gaps:
        print(f"messages missing: {gaps}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

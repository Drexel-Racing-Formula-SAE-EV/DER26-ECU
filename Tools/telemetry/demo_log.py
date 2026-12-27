#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Make a log with invented numbers, to try the page without a car.

    python3 demo_log.py demo.BIN
    python3 telemetry.py --replay demo.BIN
"""
from __future__ import annotations

import math
import struct
import sys
from pathlib import Path

RECORD = struct.Struct("<IIIBB8sH")


def frames(seconds: int):
    """(ms, id, data) of a made-up drive: launch, corner, launch."""
    charge = 0.0
    for ms in range(0, seconds * 1000, 10):
        t = ms / 1000
        pedal = max(0.0, math.sin(t / 4)) ** 0.5
        torque, rpm = 60 * pedal, 1500 + 1300 * math.sin(t / 4 - 0.8)
        amps = torque * rpm / 9549 * 1000 / 220 / 0.9
        charge += amps * 0.01
        low, high = 3950 - amps * 3 - charge / 40, 4010 - amps * 2 - charge / 45
        yield ms, 0x0C0, struct.pack("<hhBBH", round(torque * 10), 0, 1, 1 | ms // 10 % 16 << 4, 0)
        yield ms, 0x0A5, struct.pack("<hhhh", ms % 3600, round(rpm), round(rpm / 0.6), 0)
        yield ms, 0x0AC, struct.pack("<hhI", round(torque * 10), round(torque * 9.7), ms // 3)
        yield ms, 0x68C, struct.pack(">hBBhh", round(amps * 10), 1, ms // 10 % 256, 0, 0)
        if ms % 100:
            continue
        n = ms // 100
        yield ms, 0x680, bytes((1, n % 256, 3, 0x71, 0, 0, 0, 0))
        yield ms, 0x681, struct.pack(">HhHH", round((low + high) * 0.3), round(amps * 10), round(low), round(high))
        yield ms, 0x682, struct.pack(">hhhBB", 310 + n // 20, 262, 285 + n // 30, 40, 0)
        yield ms, 0x684, bytes((2 << 4 | n % 16, 3)) + struct.pack(">HHH", 1100 - n // 10, 0, 0)
        yield ms, 0x0A2, struct.pack("<hhhh", 330 + n // 25, 420 + n // 10, 480 + n // 6, 0)
        yield ms, 0x0AB, bytes(8)
        for page in range(n % 4 * 5, n % 4 * 5 + 5):
            cells = [round(low + (high - low) * (k * 7 % 60) / 59) for k in range(page * 3, page * 3 + 3)]
            yield ms, 0x6A0, struct.pack(">BBHHH", page // 5, page % 5 * 3, *cells)


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    header = bytearray(32)
    header[:7], header[8], header[10] = b"DERCAN1", 1, RECORD.size
    with Path(sys.argv[1]).open("wb") as stream:
        stream.write(header)
        for number, (ms, can_id, data) in enumerate(frames(300)):
            stream.write(RECORD.pack(ms, number, can_id, 8, 1, data, 0))
    return 0


if __name__ == "__main__":
    sys.exit(main())

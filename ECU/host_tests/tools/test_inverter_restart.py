#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Test for Tools/logs/inverter_restart.py with a made-up log."""
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
RECORD = struct.Struct("<IIIBB8sH")
# start, end, first echo, and 0x0AC messages lost from .. to
ENABLES = [(1000, 1500, 1040, None), (2000, 2500, 2120, None), (3000, 3500, 3060, None),
           (4000, 4090, None, None),        # disabled before any torque
           (5000, 5500, 5300, (5100, 5250))]


def message(can_id: int, data: bytes) -> tuple[int, bytes]:
    return can_id, data.ljust(8, b"\0")


log = bytearray(b"DERCAN1".ljust(32, b"\0"))
log[8], log[10] = 1, RECORD.size
for ms in range(0, 6000, 10):
    now = [e for e in ENABLES if e[0] <= ms < e[1]]
    lost = now and now[0][3] and now[0][3][0] <= ms < now[0][3][1]
    # A negative echo is torque too. The first one has a zero low byte.
    echo = (-300 if ms % 20 else 256) if now and now[0][2] and ms >= now[0][2] else 0
    messages = [message(0x0AA, bytes([6, 0, 1, 0, 0, 0, 1 if now else 0])), message(0x0C0, b"\1\1")]
    if not lost:
        messages.append(message(0x0AC, struct.pack("<hh", echo, 0)))
    for can_id, data in messages:
        log += RECORD.pack(ms, 0, can_id, 8, 9, data, 0)

with tempfile.TemporaryDirectory() as folder:
    path = Path(folder) / "CAN003.BIN"
    path.write_bytes(log)
    shown = subprocess.run([sys.executable, str(ROOT / "Tools/logs/inverter_restart.py"), str(path)],
                           check=True, capture_output=True, text=True).stdout
for wanted in ("enabled at 1.000 s: 40 ms", "enabled at 2.000 s: 120 ms", "enabled at 3.000 s: 60 ms",
               "enabled at 4.000 s: no torque in 90 ms", "enabled at 5.000 s: messages missing",
               "count: 3\nmedian: 60 ms\nmaximum: 120 ms",
               "disabled again before any torque: 1, the longest after 90 ms", "messages missing: 1"):
    assert wanted in shown, (wanted, shown)
print("PASS inverter restart times from a raw CAN log")

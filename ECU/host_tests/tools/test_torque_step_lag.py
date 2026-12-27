# Author: Mahad Faisal* (2026)
"""Exercise lag measurement with signed steps, a missing frame, and enable guard."""
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
RECORD = struct.Struct("<IIIBB8sH")
log = bytearray(b"DERCAN1".ljust(32, b"\0"))
log[8], log[10] = 1, RECORD.size


def frame(time, can_id, payload):
    log.extend(RECORD.pack(time, 0, can_id, 8, 9, payload.ljust(8, b"\0"), 0))


steps = [
    (140, 100, 20, 20),     # too close to enable at 100 ms
    (600, 200, 30, 60),
    (1200, 300, 20, 40),    # missing one pack-current message
    (1800, -100, 50, 100),
]
for time in range(0, 2350, 10):
    frame(time, 0x0AA, bytes([6, 0, 1, 0, 0, 0, time >= 100]))
    command = next((nm for at, nm, _, _ in reversed(steps) if time >= at), 0)
    feedback = next((nm for at, nm, delay, _ in reversed(steps) if time >= at + delay), 0)
    frame(time, 0x0AC, struct.pack("<hh", command, feedback))
    if time % 20 == 0 and time != 1240:
        current = next((nm for at, nm, _, delay in reversed(steps) if time >= at + delay), 0)
        frame(time, 0x68C, struct.pack(">hBB", current, 1, time // 20 % 256))

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / "CAN000.BIN"
    path.write_bytes(log)
    shown = subprocess.run([sys.executable, str(ROOT / "Tools/logs/torque_step_lag.py"), str(path)],
                           check=True, capture_output=True, text=True).stdout

assert shown.splitlines() == [
    "Motor torque count: 2", "  median: 40 ms", "  maximum: 50 ms",
    "Pack current count: 2", "  median: 80 ms", "  maximum: 100 ms",
], shown
print("PASS torque and pack-current step lags from a raw CAN log")

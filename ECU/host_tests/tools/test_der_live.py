#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""der live: a played log gives the numbers of the log decoder, for every message that is known."""
import csv
import random
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path[:0] = [str(ROOT / "Tools/live"), str(ROOT / "Tools/logs")]
sys.dont_write_bytecode = True
import decode_can_log as decode  # noqa: E402
import values  # noqa: E402


def run(tool, *args, code=0):
    r = subprocess.run([sys.executable, "-B", str(ROOT / tool), *map(str, args)], text=True, capture_output=True)
    assert r.returncode == code, r.stdout + r.stderr
    return r.stdout


random.seed(1)
known = sorted({*decode.ID_NAMES, *range(0x0A0, 0x0B2)})
frames = [(i * 3, i % 7 and random.choice(known) or 0x0A5, random.randbytes(8)) for i in range(6000)]
with tempfile.TemporaryDirectory() as folder:
    log, out = Path(folder) / "CAN001.BIN", Path(folder) / "live.csv"
    head = bytearray(decode.HEADER_SIZE)
    head[:7], head[8], head[10] = b"DERCAN1", 1, decode.RECORD.size
    log.write_bytes(bytes(head) + b"".join(decode.RECORD.pack(ts, n, i, 8, 1, d, 0) for n, (ts, i, d) in enumerate(frames)))

    screen = run("Tools/live/der.py", "live", "--log", log, "--speed", 0, "--csv", out)
    run("Tools/logs/decode_can_log.py", log, "--plot", "--no-derived")
    ours = {(r["time_s"], r["name"]): float(r["value"]) for r in csv.DictReader(out.open())}
    plot = {(r["time"], n): float(v) for r in csv.DictReader(next(Path(folder).glob("*_plot.csv")).open())
            for n, v in r.items() if n != "time" and v not in ("", None)}
    assert len(plot) > 10000 and plot.keys() <= ours.keys(), (len(plot), list(plot.keys() - ours.keys())[:5])
    wrong = [k for k in plot if abs(plot[k] - ours[k]) > 1e-5 * max(1, abs(plot[k]))]
    assert not wrong, wrong[:5]
    last = {}
    for (_, name), value in ours.items():
        last[name] = value
    shown = {line.split()[0]: float(line.split()[1]) for line in screen.splitlines() if "/" in line.split()[0]}
    assert shown.keys() == last.keys() and all(abs(shown[n] - last[n]) <= 1e-5 * max(1, abs(last[n])) for n in last)

    few = run("Tools/live/der.py", "live", "motor_rpm", "--log", log, "--speed", 0)
    assert few.split()[0] == "cm200/motor_rpm", few
    assert "no such value" in run("Tools/live/der.py", "live", "nothing", "--log", log, "--speed", 0, code=1)
    log.write_bytes(b"something else")
    assert "is not a CAN" in subprocess.run([sys.executable, str(ROOT / "Tools/live/der.py"), "live", "--log", log],
                                            text=True, capture_output=True).stderr

# The torque message, and the messages that only the list knows
assert values.values_of(0x0C0, bytes([0x2C, 1, 0, 0, 1, 1, 0, 0])) == {"ecu/torque_request_Nm": 30.0, "ecu/inverter_enable": 1}
assert values.values_of(0x123, bytes(8)) == {} and values.values_of(0x0C0, bytes(3)) == {}
steps = values.values_of(0x701, bytes([0, 100, 0, 90, 0, 80, 0, 70]))
assert steps["ecu/ecu_torque_steps/after_pedal_Nm"] == 10.0 and steps["ecu/ecu_torque_steps/after_ramp_Nm"] == 7.0, steps
state = values._listed(0x680, bytes([1, 7, 3, 0x71, 2, 0, 4, 0]))
assert state["ams/status/bms_ok"] == 1 and state["ams/status/temp_fault"] == 1 and state["ams/status/hard_fault"] == 0, state
assert "ecu/ecu_acceleration/x_g" not in values.values_of(0x706, b"\x80" + bytes(7)), "0x8000 is not known"
print(f"PASS der live: {len(plot)} numbers of a log as in the decoder, {len(last)} different values")

#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""decode_can_log.py --plot: real units, one numeric column per signal, empty when nothing is new."""
import csv
import random
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT / "Tools/logs"))
sys.dont_write_bytecode = True
import decode_can_log as decode  # noqa: E402
import plot_signals  # noqa: E402

FRAMES = [
    (1000, 0x0A5, (0, 0, 0xB8, 0x0B, 0x88, 0x13, 0, 0)),             # 3000 rpm, 500 Hz
    (1000, 0x0AC, (0x2C, 1, 0x90, 1, 0, 0, 0, 0)),                   # asked 30 Nm, gets 40 Nm
    (1003, 0x681, (0x09, 0xC4, 0xFF, 0x38, 0x0E, 0x10, 0x10, 0x04)), # 250 V, -20 A, 3600 to 4100 mV
    (1003, 0x682, (1, 0, 0, 0xFA, 0, 0xFB, 50, 0)),
    (1005, 0x680, (1, 7, 3, 0x71, 0x02, 0, 4, 0)),
    (1005, 0x6A0, (2, 12, 0x0E, 0x10, 0xFF, 0xFF, 0x0E, 0x20)),      # segment 3, cells 13 to 15, one missing
    (1007, 0x6C9, (0, 1, 2, 3, 4, 5, 6, 7)),
    (1009, 0x6C7, (0x10, 0x37, 0x82, 0, 60, 0, 58, 2)),
    (1009, 0x6F2, (4, 1, 0, 123, 0, 0, 0, 9)),
    (1012, 0x0A5, (0, 0, 0x10, 0x0E, 0, 0, 0, 0)),                   # 3600 rpm
    (1012, 0x0A5, (0, 0, 0x74, 0x0E, 0, 0, 0, 0)),                   # twice in one ms: both rows stay
    (1013, 0x68C, (0, 100, 0, 1, 0, 0, 0, 0)),                       # not valid: no current
    (1010, 0x706, (0xFC, 0x18, 0, 0, 0x03, 0xE8, 0, 251)),           # measured before the last ones came
    (1010, 0x707, (0xFF, 0x9C, 0, 0, 0, 5, 0, 2)),
]


def log(path: Path, frames) -> None:
    head = bytearray(decode.HEADER_SIZE)
    head[:7], head[8], head[10] = b"DERCAN1", 1, decode.RECORD.size
    path.write_bytes(bytes(head) + b"".join(
        decode.RECORD.pack(ts, n, can_id, 8, 1, bytes(data), 0) for n, (ts, can_id, data) in enumerate(frames)))


def run(*args: str) -> str:
    return subprocess.run([sys.executable, "-B", str(ROOT / "Tools/logs/decode_can_log.py"), *args], check=True,
                          capture_output=True, text=True).stdout


with tempfile.TemporaryDirectory() as td:
    raw = Path(td) / "CAN000.BIN"
    log(raw, FRAMES)
    before = run(str(raw))
    old = {p.name: p.read_bytes() for p in Path(td).iterdir()}
    assert not any("plot" in name for name in old)
    after = run(str(raw), "--plot")
    assert {p.name: p.read_bytes() for p in Path(td).iterdir() if "plot" not in p.name} == old
    assert set(before.splitlines()) < set(after.splitlines())

    rows = list(csv.DictReader((Path(td) / "CAN000_plot.csv").open(newline="")))
    assert [r["time"] for r in rows] == ["1.000", "1.003", "1.005", "1.007", "1.009", "1.010", "1.012", "1.012", "1.013"]
    want = {
        0: {"cm200/motor_rpm": 3000, "cm200/electrical_Hz": 500, "cm200/torque/command_Nm": 30,
            "cm200/torque/feedback_Nm": 40},
        1: {"ams/electrical/pack_voltage_V": 250, "ams/electrical/pack_current_A": -20,
            "ams/electrical/min_cell_mV": 3600, "ams/electrical/max_cell_mV": 4100, "ams/thermal/max_temp_C": 25.6,
            "ams/thermal/min_temp_C": 25},
        2: {"ams/status/bms_ok": 1, "ams/faults/temp_fault": 1, "ams/faults/voltage_fault": 0,
            "ams/cells/s3_cell13_mV": 3600, "ams/cells/s3_cell15_mV": 3616},
        3: {"ams/can_errors/stuff": 1, "ams/can_errors/crc": 5, "ams/can_errors/receive_errors": 7},
        4: {"ams/noise/peak1/hz": 14210, "ams/noise/peak1/mv_50a": 6, "ams/noise/peak1/verdict": 2,
            "ecu/tasks/CAN/cpu_pct": 12.3, "ecu/tasks/CAN/math_errors": 1},
        5: {"ecu/ecu_acceleration/x_g": -1, "ecu/ecu_acceleration/z_g": 1, "ecu/ecu_acceleration/temperature_C": 25.1,
            "ecu/ecu_rotation/x_degs": -10, "ecu/ecu_rotation/z_degs": 0.5, "ecu/ecu_rotation/bus_freed": 2},
        6: {"cm200/motor_rpm": 3600}, 7: {"cm200/motor_rpm": 3700},
    }
    for i, signals in want.items():
        for name, value in signals.items():
            assert float(rows[i][name]) == value, (i, name, rows[i].get(name))
    assert all(rows[i]["cm200/motor_rpm"] == "" for i in (1, 2, 3, 4, 5, 8))
    assert "ams/cells/s3_cell14_mV" not in rows[0] and rows[8].get("ams/current/pack_current_a", "") == ""
    for row in rows:
        for value in row.values():
            assert value == "" or float(value) is not None

# Any frame of any ID gives only numbers, under a name without a comma, and never an error.
rnd = random.Random(1)
for _ in range(200):
    for can_id in (*range(0x0A0, 0x0B2), *range(0x680, 0x700), 0x706, 0x707):
        found = plot_signals.signals(can_id, bytes(rnd.randrange(256) for _ in range(8)), decode.decode_fields)
        for name, value in found.items():
            assert isinstance(value, (int, float)) and "," not in name, (hex(can_id), name, value)
print("PASS plot signals")

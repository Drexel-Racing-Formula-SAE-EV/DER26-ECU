#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""timeline.py on a file of rtos_log_test, and response_time.py on made-up logs."""
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT / "Tools/logs"))
sys.dont_write_bytecode = True
import decode_can_log as decode  # noqa: E402
import response_time  # noqa: E402
import timeline  # noqa: E402

# The names must follow event_id_t.
source = (ROOT / "ECU/app/logging/ecu_event_log.c").read_text()
ids = re.findall(r"EV_\w+", re.sub(r"/\*.*?\*/", "", source.split("typedef enum")[1].split("EV_AMS_BLOCKER")[0], flags=re.S))
names = dict(re.findall(r"\[(EV_\w+)\] = \{\"(\w+)\"", source))
blockers = re.findall(r'"(\w+)"', source.split("blocker[AMS_BLOCKERS] = {")[1].split("};")[0])
assert tuple(names[i] for i in ids) + tuple(blockers) == timeline.ECU_EVENTS

with tempfile.TemporaryDirectory() as td:
    folder = Path(td)
    raw = Path(sys.argv[2]).read_bytes()
    # as in a copy of the AMS's flash: something before it, erased flash behind it
    (folder / "TL.BIN").write_bytes(b"\x31\x46\x4c\x54" * 9 + raw + b"\xff" * 999)
    out = subprocess.run([sys.executable, "-B", str(ROOT / "Tools/logs/timeline.py"), str(folder / "TL.BIN")],
                         check=True, capture_output=True, text=True).stdout
    assert "ECU, event BMS_OK_LOW, uptime 5.0 s" in out, out
    trace = json.loads((folder / "TL.json").read_text())["traceEvents"]
    slices = [(e["name"], e["dur"]) for e in trace if e["ph"] == "X"]
    us = lambda cycles: round(cycles / 216, 3)
    assert slices == [("SD logger", us(0x200)), ("apps", us(0x1E00)), ("CAN1_RX0", us(300)),
                      ("TIM6" if 70 in timeline.INTERRUPTS else "interrupt 54", us(100)), ("SD logger", 0)], slices
    apps = next(e for e in trace if e["name"] == "apps")
    assert apps["args"] == {"waited_us": us(0x100)}
    marks = [e["name"] for e in trace if e["ph"] == "i"]
    assert marks == ["BMS_OK_LOW starts", "saved because of event: BMS_OK_LOW"], marks
    assert abs(max(e["ts"] for e in trace if "ts" in e) - 5_000_000) < 1

    def log(frames) -> Path:
        head = bytearray(decode.HEADER_SIZE)
        head[:7], head[8], head[10] = b"DERCAN1", 1, decode.RECORD.size
        path = folder / "CAN000.BIN"
        path.write_bytes(bytes(head) + b"".join(
            decode.RECORD.pack(n, n, i, 8, 1, bytes(d), 0) for n, (i, d) in enumerate(frames)))
        return path

    page = lambda kind, which, a, b, c: bytes([kind, which]) + b"".join(n.to_bytes(2, "big") for n in (a, b, c))
    run = lambda path: subprocess.run([sys.executable, "-B", str(ROOT / "Tools/logs/response_time.py"), str(path)],
                                      capture_output=True, text=True)
    # error 1 ms, APPS 2 ms with a 1.5 ms wait, BSE 3 ms, 10 % interrupts: all fit
    good = [(0x6F4, page(0, 5, 0, 0, 100)), (0x6F4, page(0, 0, 0, 0, 200)), (0x6F4, page(0, 1, 7, 9, 300)),
            (0x6F4, page(1, 0, 100, 10, 3000)), (0x6F4, page(2, 0, 150, 0x0006, 0x0500))]
    r = run(log(good))
    assert r.returncode == 0, r.stdout + r.stderr
    # APPS: 2 + 1 + 1.5 + 0.1, and 10 % on top
    assert re.search(r"APPS +10 ms +2\.00 ms +5\.11 ms", r.stdout), r.stdout
    r = run(log(good + [(0x6F4, page(0, 5, 0, 0, 500))]))
    assert r.returncode == 1 and re.search(r"BSE .*DOES NOT FIT", r.stdout), r.stdout
    assert "DOES NOT FIT" not in re.search(r"error .*", r.stdout)[0]
    # AMS: fan and AIR have the same priority and count against each other
    r = run(log([(0x6CA, page(0, 5, 0, 0, 15000)), (0x6CA, page(0, 7, 0, 0, 6000))]))
    assert r.returncode == 1 and re.search(r"fan .*DOES NOT FIT", r.stdout), r.stdout
    assert run(log([(0x100, bytes(8))])).returncode == 1
    fields = decode.decode_fields(0x6F4, page(2, 0, 150, 0x0006, 0x0503))
    assert fields == {"about": "lock", "name": "adc3", "longest_wait_ms": 1.5, "waited": "APPS", "held": "cooling",
                      "waits": 5, "timeouts": 3}, fields
print("PASS timeline to Perfetto, longest waits of the tasks")

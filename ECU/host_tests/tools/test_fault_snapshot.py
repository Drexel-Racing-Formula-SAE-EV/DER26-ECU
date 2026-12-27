#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""fault_snapshot.py: every reading of the AMS's 0x6CB comes back, and lost frames leave gaps."""
import csv
import random
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT / "Tools/logs"))
sys.dont_write_bytecode = True
import fault_snapshot  # noqa: E402

random.seed(6)


def frames(number, raw, wave, why=1, missed=0, lag=20):
    """As logic/current/fault_snapshot.c of the AMS sends them."""
    data = b"".join((a << 12 | b).to_bytes(3, "big") for a, b in raw)
    data += b"".join(struct.pack(">HH", *pair) for pair in wave)
    out = []
    for i in range(0, len(data), 7):
        block, place = divmod(i // 7, 255)
        if place == 0:
            head = bytes((0, block << 4 | number))
            out.append(head + (struct.pack(">HHH", 2050 * 16, 2040 * 16, 33573) if block % 2 else
                               bytes((why, missed)) + struct.pack(">HBB", len(wave), lag, 1)))
        out.append(bytes((place + 1,)) + data[i:i + 7].ljust(7, b"\0"))
    return out


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def log(sent, start=1000):
    return [(start + 20 * i, i, 0x6CB, 8, 1, f) for i, f in enumerate(sent) if f is not None]


pick = lambda top, n: [(random.randrange(top), random.randrange(top)) for _ in range(n)]
raw, wave = pick(4096, 2000), pick(65521, 2000)
sent = frames(1, raw, wave, why=5, missed=2)
assert len(sent) == 2008

with tempfile.TemporaryDirectory() as td:
    # Through decode_can_log.py, among other messages; a second one that is cut off.
    second = frames(2, raw[::-1], wave[:100])[:500]
    records = log(sent) + [(41500, 0, 0x680, 8, 1, bytes(8))] + log(second, 60000)
    blob = b"DERCAN1\0" + bytes((1, 0)) + struct.pack("<H", 24) + bytes(20)
    blob += b"".join(struct.pack("<IIIBB8sH", *r, 0) for r in records)
    (Path(td) / "CAN001.BIN").write_bytes(blob)
    r = subprocess.run([sys.executable, str(ROOT / "Tools/logs/decode_can_log.py"), str(Path(td) / "CAN001.BIN")],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert "snapshot 1 at 1000 ms: BMS_OK dropped and overcurrent warning, 2 earlier" in r.stdout, r.stdout
    assert "snapshot 2 at 60000 ms: BMS_OK dropped, lost " in r.stdout, r.stdout
    got = rows(Path(td) / "CAN001_ams_fault_1_20ms.csv")
    assert [(int(x["count_800a"]), int(x["count_50a"])) for x in got] == raw
    assert (got[0]["time_us"], got[-1]["time_us"]) == ("-19990", "0")
    assert float(got[7]["current_50a_A"]) == round((2040 - raw[7][1]) * 0.033573, 3)
    assert float(got[7]["current_800a_A"]) == round((2050 - raw[7][0]) * 0.033573 * 16, 3)
    got = rows(Path(td) / "CAN001_ams_fault_1_1s.csv")
    assert [(float(x["count_800a"]) * 16, float(x["count_50a"]) * 16) for x in got] == wave
    assert got[-1]["time_ms"] == "-2.195" and got[0]["time_ms"] == "-1001.695"
    assert [(int(x["count_800a"]), int(x["count_50a"])) for x in
            rows(Path(td) / "CAN001_ams_fault_2_20ms.csv")[:1000]] == raw[::-1][:1000]

    # Lost frames, a header and the frames around one too: gaps, never a wrong value.
    for case in range(60):
        some = list(sent)
        for _ in range(random.randrange(1, 40)):
            some[random.randrange(1, len(some))] = None
        if case % 3 == 0:
            some[256 * random.randrange(1, 7)] = None
        if case % 3 == 1:
            at, width = random.randrange(1, 1600), random.choice((150, 300, 400))
            some[at:at + width] = [None] * width
            assert len(some) == len(sent)
        for s in fault_snapshot.collect(log(some)):
            assert all(s.value(3 * i, 3) in (None, a << 12 | b) for i, (a, b) in enumerate(raw)), case
            assert all(s.value(6000 + 4 * i, 4) in (None, a << 16 | b) for i, (a, b) in enumerate(wave)), case

    # The bus was off for 10 s: the AMS goes on where it was, nothing is lost.
    s, = fault_snapshot.collect(log(sent[:700]) + [(r[0] + 24000, *r[1:]) for r in log(sent[700:])])
    assert len(s.data) == 1785 * 7 + 1505

    # The AMS restarts while it sends: its next snapshot has the same number.
    two = fault_snapshot.collect(log(sent[:700]) + log(frames(1, raw[::-1], wave), 30000))
    assert len(two) == 2 and two[1].value(0, 3) == raw[-1][0] << 12 | raw[-1][1]
print("PASS fault snapshot: every reading, currents, lost frames, restart")

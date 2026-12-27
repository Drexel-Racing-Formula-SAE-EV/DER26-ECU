#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Check the ECU's values for a logger on the bus (ECU_PI_BROADCAST, app/can/ecu_broadcast.h).
usage: broadcast_test.py <rig binary built with RIG_BROADCAST=1> 

Runs a normal drive, a drive with faults and one with lost messages, and checks:
 - each message of can/messages.toml from the ECU comes at its rate,
 - none is in the way of a torque command: at most seven after each, and none in the 2 ms before,
 - the values are those of the messages to the inverter and of the faults the rig made,
 - the fault bits have the order of ecu_fault_table.h.
Prints the bus load."""
import os
import re
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MESSAGES = {n: m for n, m in tomllib.loads((ROOT / "can/messages.toml").read_text()).items() if m["from"] == "ECU" and m.get("to") == "LOGGER"}
BY_ID = {m["id"]: n for n, m in MESSAGES.items()}
SIZE = {"u4": 4, "u8": 8, "i8": 8, "u16": 16, "i16": 16, "u32": 32, "i32": 32}
bad = []


def check(ok, text):
    if not ok:
        bad.append(text)


def decode(name, data):
    out = {}
    for field, f in MESSAGES[name]["fields"].items():
        byte, _, bit = f["at"].partition(".")
        bits = SIZE.get(f.get("type"), 1)
        if bits >= 8:
            out[field] = int.from_bytes(data[int(byte):int(byte) + bits // 8], "big", signed=f["type"][0] == "i")
        else:
            out[field] = data[int(byte)] >> int(bit or 0) & ((1 << bits) - 1)
    return out


def drive(case):
    with tempfile.NamedTemporaryFile() as f:
        env = {**os.environ, "RIG_BUS": f.name, "RIG_CM_RESTART_MS": "0"}
        r = subprocess.run([sys.argv[1], str(case)], env=env, capture_output=True, text=True, timeout=120)
        rows = [line.split() for line in Path(f.name).read_text().splitlines()]
    print(r.stdout.split("|")[0].strip(), end="; ")
    return [(int(t), lost == "1", int(i, 16), bytes.fromhex(d)) for t, lost, i, d in rows]


names = re.findall(r"^F\((\w+),", (ROOT / "ECU/logic/faults/ecu_fault_table.h").read_text(), re.M)
fields = list(MESSAGES["ecu_faults"]["fields"].items())[:len(names)]
check([n.upper() for n, _ in fields] == names, "ecu_faults does not have the faults of ecu_fault_table.h in their order")
check(all(f["at"] == f"{i // 8}.{i % 8}" for i, (_, f) in enumerate(fields)), "a fault bit is at the wrong place")

bus = drive(0)
seconds = (bus[-1][0] - bus[0][0]) / 1000
for name, m in MESSAGES.items():
    if "every_ms" in m:
        got, want = sum(i == m["id"] for _, _, i, _ in bus), seconds * 1000 / m["every_ms"]
        check(abs(got - want) <= 0.02 * want + 2, f"{name}: {got} messages, expected {want:.0f}")

for case in (0, 3, 9, 13, 26):
    bus, after, last, sent = drive(case), 0, 0, None
    check(any(i >= 0x700 for _, _, i, _ in bus), f"case {case}: no messages")
    for t, lost, i, d in bus:
        if i == 0x0C0:
            check(after <= 7, f"case {case}, {t} ms: {after} messages after one torque command")
            check(not after or t - last >= 2, f"case {case}, {t} ms: a message {t - last} ms before a torque command")
            after = 0
            if not lost:
                sent = int.from_bytes(d[:2], "little", signed=True)
        else:
            after, last = after + 1, t
        if i == 0x702 and not lost:
            v = decode("ecu_torque_sent", d)
            check(v["sent"] == sent, f"case {case}, {t} ms: says {v['sent']} sent, the message had {sent}")

seen = set()
for t, _, i, d in drive(38):
    if i == 0x704 and t > 22000:
        seen |= {n for n, v in decode("ecu_faults", d).items() if v == 1 and n in dict(fields)}
check("bms" in seen and "pedal" not in seen, f"BMS fault: the messages say {seen}")
print()

# 0x6F2 to 0x6F4 come from the logger task, which is not in the rig: tasks, CAN errors, RTOS pages
per_second = sum(1000 / m["every_ms"] for m in MESSAGES.values() if "every_ms" in m) + 10 + 1 + 18
bits = 47 + 64 + (34 + 64 - 1) // 4      # the longest a message with 8 bytes can get
print(f"{len(MESSAGES)} messages, {sum(len(m['fields']) for m in MESSAGES.values())} values, {per_second:.0f} messages a second, "
      f"at most {per_second * bits / 1e4:.1f} % of the 1 Mbit/s bus, {per_second / 100:.1f} of 7 after each torque command")
for text in bad[:10]:
    print("FAIL", text)
print("FAIL broadcast" if bad else "PASS broadcast")
sys.exit(bool(bad))

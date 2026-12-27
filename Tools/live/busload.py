# Author: Mahad Faisal* (2026)
"""der bus: how full the bus is, how often each message comes, and which are late or missing. It only listens."""
import csv
import sys
import time

import bus
from values import MESSAGES

NAMES = {m["id"]: name for name, m in MESSAGES.items()} | {
    0x0C0: "torque command", 0x7D0: "a laptop asks the ECU", 0x7D1: "ECU answers",
    0x7D2: "a laptop asks the AMS", 0x7D3: "AMS answers"}
EVERY = {m["id"]: m["every_ms"] for m in MESSAGES.values() if m.get("every_ms")}
LATE = 2.5          # a gap this many times as long as planned is late


def bits(can_id, data):
    """The length of a message on the wire in bits, with its stuff bits and the pause after it."""
    raw = [0] + [can_id >> i & 1 for i in range(10, -1, -1)] + [0, 0, 0] + [len(data) >> i & 1 for i in range(3, -1, -1)]
    raw += [byte >> i & 1 for byte in data for i in range(7, -1, -1)]
    crc = 0
    for bit in raw:
        crc = (crc << 1 & 0x7FFF) ^ (0x4599 if bit ^ crc >> 14 else 0)
    raw += [crc >> i & 1 for i in range(14, -1, -1)]
    stuffed, run, last = 0, 0, None
    for bit in raw:
        run = run + 1 if bit == last else 1
        last = bit
        if run == 5:                # the other bit goes in, and counts for the next five
            stuffed, last, run = stuffed + 1, 1 - bit, 1
    return len(raw) + stuffed + 13      # end of the CRC, ACK, end of the message, pause


class Count:
    def __init__(self):
        self.seen, self.bits, self.first, self.last, self.busiest, self.window = {}, 0, None, 0.0, 0, []

    def add(self, now, can_id, data):
        self.first = now if self.first is None else self.first
        size = bits(can_id, data)
        self.bits += size
        self.last = now
        entry = self.seen.setdefault(can_id, [0, 0.0, now, now])        # number, longest gap, last time, first time
        entry[1] = max(entry[1], now - entry[2])
        entry[0], entry[2] = entry[0] + 1, now
        self.window.append((now, size))
        while now - self.window[0][0] > 0.1:
            self.window.pop(0)
        self.busiest = max(self.busiest, sum(s for _, s in self.window))

    def rows(self):
        """(id, name, number, a second, longest gap in ms, planned ms, remark). Missing: its board sends others."""
        span = max(self.last - (self.first or 0), 1e-3)
        senders = {m["from"] for m in MESSAGES.values() if m["id"] in self.seen}
        out = []
        for can_id, (number, gap, last, _) in self.seen.items():
            gap, every = max(gap, self.last - last) * 1000, EVERY.get(can_id)
            late = every and span * 1000 > LATE * every and gap > LATE * every
            out.append((can_id, NAMES.get(can_id, ""), number, number / span, gap, every, "late" if late else ""))
        for name, m in MESSAGES.items():
            group = m["id"] >> 8        # a build without the broadcast sends none of 0x700 to 0x71F
            if m["id"] in EVERY and m["id"] not in self.seen and m["from"] in senders and span * 1000 > LATE * EVERY[m["id"]] \
                    and any(i >> 8 == group and i in EVERY for i in self.seen):
                out.append((m["id"], name, 0, 0.0, 0.0, EVERY[m["id"]], "missing"))
        return sorted(out), span


def run(args):
    source = None if args.log else bus.Adapter(args.interface, args.channel)
    messages = bus.play(args.log, 0) if args.log else iter(lambda: source.receive(0.1), 0)
    count, begin = Count(), time.monotonic()
    try:
        for message in messages:
            if message is not None:
                count.add(*message)
            if source and time.monotonic() - begin > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if source:
            source.close()
    if not count.seen:
        sys.exit("nothing on the bus: check the wires, the 1 Mbit/s and that a board is on")
    rows, span = count.rows()
    print("  id   per s  longest gap  planned")
    for can_id, name, _, rate, gap, every, remark in rows:
        print(f"0x{can_id:03X} {rate:7.1f} {gap:9.0f} ms {f'{every} ms' if every else '':>8}  {name:<28} {remark}".rstrip())
    print(f"load {count.bits / span / bus.BITRATE:.1%} over {span:.1f} s, at most {count.busiest / 0.1 / bus.BITRATE:.1%} in 0.1 s, "
          f"{sum(r[2] for r in rows)} messages")
    if args.csv:
        with open(args.csv, "w", newline="") as file:
            out = csv.writer(file)
            out.writerow(["id", "name", "number", "per_s", "longest_gap_ms", "planned_ms", "remark"])
            out.writerows([f"0x{r[0]:03X}", r[1], r[2], f"{r[3]:.2f}", f"{r[4]:.0f}", r[5] or "", r[6]] for r in rows)
    return 0


def add_command(commands, adapter, saving):
    p = commands.add_parser("bus", parents=[adapter, saving], help="bus load, and which messages are late or missing")
    p.add_argument("--log", help="a CAN###.BIN instead of an adapter")
    p.add_argument("--seconds", type=float, default=5.0, help="how long to listen, 5 without it")
    p.set_defaults(run=run)

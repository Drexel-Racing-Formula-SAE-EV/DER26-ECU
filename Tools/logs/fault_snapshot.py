#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""The AMS's pack current around a fault, 0x6CB: used by decode_can_log.py.

Two CSV files per snapshot: *_ams_fault_N_20ms.csv has every reading of the last 20 ms,
*_ams_fault_N_1s.csv the last second at 2,000 values a second. Time 0 is the last reading;
the event is in the 20 ms before it. A lost frame leaves empty cells. docs/ams/AMS_ECU_CAN_CONTRACT.md
of the AMS has the bytes.
"""
from __future__ import annotations

import csv
from pathlib import Path

CAN_ID = 0x6CB
RAW, PER_FRAME, PER_BLOCK, VERSION = 2000, 7, 255 * 7, 1
WHY = ("BMS_OK dropped", "current limit lost", "overcurrent warning")
QUIET_MS = 4000     # 50 frames a second: after a longer gap the block is only certain if no frame is missing


class Snapshot:
    def __init__(self, number: int, ts: int) -> None:
        self.number, self.ts = number, ts
        self.even: bytes | None = None      # headers
        self.odd: bytes | None = None
        self.data: dict[int, int] = {}

    def value(self, at: int, count: int) -> int | None:
        """`count` bytes from place `at`, None if one is lost."""
        found = [self.data.get(at + i) for i in range(count)]
        return None if None in found else int.from_bytes(bytes(found), "big")

    @property
    def why(self) -> str:
        if self.even is None:
            return "unknown"
        return " and ".join(name for bit, name in enumerate(WHY) if self.even[2] >> bit & 1) or "unknown"

    def amps(self, count: float, channel: int) -> float | str:
        """channel 0: 800 A, 1: 50 A."""
        if self.odd is None:
            return ""
        zero = int.from_bytes(self.odd[2 + 2 * channel:4 + 2 * channel], "big") / 16
        step = int.from_bytes(self.odd[6:8], "big") / 1e6 * (1 if channel else 16)
        return round((zero - count) * step, 3)


def collect(records) -> list[Snapshot]:
    """All snapshots in a log, complete or not."""
    found: list[Snapshot] = []
    now, block, last, last_ts = None, None, 0, 0
    for ts, _, can_id, dlc, _, data in records:
        if can_id != CAN_ID or dlc != 8:
            continue
        place = data[0]
        if place == 0:
            number, block = data[1] & 15, data[1] >> 4
            if now is None or number != now.number or block * 256 < last:
                now = Snapshot(number, ts)
                found.append(now)
            if block % 2:
                now.odd = bytes(data)
            else:
                now.even = bytes(data)
        elif block is None or (ts - last_ts > QUIET_MS and place != last % 256 + 1):
            block = None            # wait for the next header
        else:
            if place <= last % 256:
                block += 1          # its header is lost
            start = block * PER_BLOCK + (place - 1) * PER_FRAME
            now.data.update((start + i, data[1 + i]) for i in range(PER_FRAME))
        last_ts = ts
        if block is not None:
            last = block * 256 + place
    return found


def write(output: Path, records) -> list[Path]:
    """The CSV files of all snapshots, next to `output`."""
    paths: list[Path] = []
    for n, s in enumerate(collect(records), 1):
        if s.even is not None and s.even[7] != VERSION:
            print(f"AMS fault snapshot {n}: version {s.even[7]} is newer than this tool")
            continue
        base = output.with_suffix("")
        head = ["count_800a", "count_50a", "current_800a_A", "current_50a_A"]
        path = base.parent / f"{base.name}_ams_fault_{n}_20ms.csv"
        lost = 0
        with path.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_us", *head])
            for i in range(RAW):
                pair = s.value(3 * i, 3)
                lost += pair is None
                counts = ("", "") if pair is None else (pair >> 12, pair & 0xFFF)
                writer.writerow([(i - RAW + 1) * 10, *counts,
                                 *("" if c == "" else s.amps(c, k) for k, c in enumerate(counts))])
        paths.append(path)

        used = int.from_bytes(s.even[4:6], "big") if s.even is not None else 0
        lost_wave = 0
        if used:
            path = base.parent / f"{base.name}_ams_fault_{n}_1s.csv"
            with path.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["time_ms", *head])
                # The filter's middle is 199.5 readings before its newest one.
                newest = -(s.even[6] + 199.5) / 100
                for i in range(used):
                    values = [s.value(3 * RAW + 4 * i + 2 * k, 2) for k in (0, 1)]
                    lost_wave += None in values
                    counts = ["" if v is None else v / 16 for v in values]
                    writer.writerow([round(newest + (i - used + 1) / 2, 3), *counts,
                                     *("" if c == "" else s.amps(c, k) for k, c in enumerate(counts))])
            paths.append(path)
        text = f"AMS fault snapshot {n} at {s.ts} ms: {s.why}"
        if lost or lost_wave:
            text += f", lost {lost} of {RAW} readings and {lost_wave} of {used} values"
        if s.even is None:
            text += ", the last second is not known"
        elif s.even[3]:
            text += f", {s.even[3]} earlier events have no snapshot"
        print(text)
    return paths

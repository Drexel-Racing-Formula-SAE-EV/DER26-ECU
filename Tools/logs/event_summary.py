#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Count the events of one or more EVT###.CSV files.

usage: event_summary.py EVT000.CSV [EVT001.CSV ...]

One line per fault, warning or relaxed check: how often, how long in total, the
longest one, and how often it would have shut the car down before the test version.
Sorted by count, then by total time.
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path


def number(text: str | None) -> int:
    try:
        return int(text or 0)
    except ValueError:
        return 0


def summarize(paths: list[Path]) -> list[tuple[str, int, int, int, int]]:
    """(event, count, total ms, longest ms, would have shut down)"""
    total: dict[str, list[int]] = {}
    for path in paths:
        going_on = {}       # event: (row time, edge)
        last_ms = 0
        with path.open(newline="", errors="replace") as stream:
            rows = [row for row in csv.DictReader(stream) if number(row.get("ms"))]
        for row in rows:
            name = row.get("event") or "?"
            edge = (row.get("detail") or "").split(";")[0]
            now = last_ms = number(row["ms"])
            item = total.setdefault(name, [0, 0, 0, 0])
            if edge not in ("start", "active", "end") or not row.get("duration_ms"):
                item[0] += 1            # START, MARK, LOG_GAP and the like
                continue
            duration = number(row["duration_ms"])
            if edge != "end":
                item[0] += edge == "start"
                going_on[name] = (now, edge, row)
                continue
            started = going_on.pop(name, None)
            # Going on since the file before: that file has the time up to its end.
            item[1] += now - started[0] if started and started[1] == "active" else duration
            item[2] = max(item[2], duration)
            item[3] += row.get("would_shut_down") == "1"
        for name, (since, edge, row) in going_on.items():
            item = total[name]
            item[1] += last_ms - since
            item[2] = max(item[2], number(row["duration_ms"]) + last_ms - since)
            item[3] += row.get("would_shut_down") == "1"
    return sorted(((name, *item) for name, item in total.items()),
                  key=lambda line: (-line[1], -line[2], line[0]))


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    print(f"{'event':24} {'count':>7} {'total s':>10} {'longest s':>10} {'would shut down':>16}")
    for name, count, time_ms, longest, shut in summarize([Path(name) for name in sys.argv[1:]]):
        print(f"{name:24} {count:7} {time_ms / 1000:10.2f} {longest / 1000:10.2f} {shut:16}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

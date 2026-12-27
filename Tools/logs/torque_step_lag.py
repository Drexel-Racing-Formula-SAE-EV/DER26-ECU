# Author: Mahad Faisal* (2026)
"""Measure command-to-feedback and command-to-pack-current lag in DER26 CAN logs.

The clock starts at the commanded torque echo (0x0AC), the first command
evidence in these RX-only logs. Only enabled steps of at least 1 Nm that hold
for 400 ms are used. A step needs 200 ms of stable enable before it and
continuous 0x0AA, 0x0AC and valid 0x68C coverage through the hold.

Torque lag is the first crossing of 90% from pre-step feedback to the new
command. Current lag is the first crossing of 90% from pre-step pack current
to the median of the final 100 ms of the hold. Current changes under 1 A
are omitted. These are observed response times at the CAN sample resolution.
"""
from __future__ import annotations

import argparse
from bisect import bisect_left, bisect_right
from pathlib import Path
from statistics import median
from struct import unpack_from

from decode_can_log import HEADER_SIZE, iter_records

INTERNAL_STATE = 0x0AA
TORQUE = 0x0AC
FAST_CURRENT = 0x68C
ENABLE_GUARD_MS = 200
HOLD_MS = 400
CURRENT_SETTLE_MS = 100
MIN_STEP_TENTHS = 10
MAX_GAP_MS = {INTERNAL_STATE: 15, TORQUE: 15, FAST_CURRENT: 30}


def timestamp(frame: tuple[int, bytes]) -> int:
    return frame[0]


def covered(frames: list[tuple[int, bytes]], start: int, end: int,
            max_gap: int) -> list[tuple[int, bytes]]:
    first = bisect_right(frames, start, key=timestamp) - 1
    last = bisect_left(frames, end, key=timestamp)
    if first < 0 or last == len(frames):
        return []
    window = frames[first:last + 1]
    if any(b[0] - a[0] > max_gap for a, b in zip(window, window[1:])):
        return []
    return window


def first_crossing(samples: list[tuple[int, int]], start: int,
                   baseline: int, target: float) -> int | None:
    change = target - baseline
    if change == 0:
        return None
    direction = 1 if change > 0 else -1
    for time, value in samples:
        if time >= start and direction * (value - baseline) >= 0.9 * abs(change):
            return time - start
    return None


def analyze(raw: bytes) -> tuple[list[int], list[int]]:
    frames: dict[int, list[tuple[int, bytes]]] = {key: [] for key in MAX_GAP_MS}
    for time, _, can_id, dlc, flags, data in iter_records(raw):
        if can_id in frames and dlc == 8 and (flags & 3) == 1:
            frames[can_id].append((time, data))
    # Sort by the logged timestamp, preserving receive order for ties.
    for series in frames.values():
        series.sort(key=timestamp)

    torque_lags, current_lags = [], []
    torque_frames = frames[TORQUE]
    for (previous_time, previous), (start, frame) in zip(torque_frames, torque_frames[1:]):
        old_cmd, baseline_torque = unpack_from("<hh", previous)
        new_cmd = unpack_from("<h", frame)[0]
        if abs(new_cmd - old_cmd) < MIN_STEP_TENTHS:
            continue
        end = start + HOLD_MS
        state = covered(frames[INTERNAL_STATE], start - ENABLE_GUARD_MS,
                        end, MAX_GAP_MS[INTERNAL_STATE])
        if not state or any(not (data[6] & 1) for _, data in state):
            continue
        torque = covered(torque_frames, previous_time, end, MAX_GAP_MS[TORQUE])
        if not torque or any(unpack_from("<h", data)[0] != new_cmd
                             for time, data in torque if start <= time <= end):
            continue
        current = covered(frames[FAST_CURRENT], start - 1, end, MAX_GAP_MS[FAST_CURRENT])
        if (not current or any(not (data[2] & 1) for _, data in current) or
                any((b[1][3] - a[1][3]) % 256 != 1 for a, b in zip(current, current[1:]))):
            continue

        if (new_cmd - old_cmd) * (new_cmd - baseline_torque) > 0:
            lag = first_crossing([(time, unpack_from("<h", data, 2)[0])
                                  for time, data in torque if time <= end],
                                 start, baseline_torque, new_cmd)
            if lag is not None:
                torque_lags.append(lag)
        baseline_current = unpack_from(">h", current[0][1])[0]
        current_samples = [(time, unpack_from(">h", data)[0])
                           for time, data in current if time <= end]
        settled = [value for time, value in current_samples if time >= end - CURRENT_SETTLE_MS]
        if settled:
            target = median(settled)
            if abs(target - baseline_current) >= MIN_STEP_TENTHS:
                lag = first_crossing(current_samples, start, baseline_current, target)
                if lag is not None:
                    current_lags.append(lag)
    return torque_lags, current_lags


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path, metavar="CAN###.BIN")
    args = parser.parse_args()
    torque, current = [], []
    for path in args.logs:
        raw = path.read_bytes()
        if len(raw) < HEADER_SIZE or raw[:7] != b"DERCAN1":
            parser.error(f"{path}: not a DER26 raw CAN log")
        torque_lags, current_lags = analyze(raw)
        torque.extend(torque_lags)
        current.extend(current_lags)
    for label, values in (("Motor torque", torque), ("Pack current", current)):
        print(f"{label} count: {len(values)}")
        print(f"  median: {format(median(values), 'g') + ' ms' if values else 'n/a'}")
        print(f"  maximum: {str(max(values)) + ' ms' if values else 'n/a'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

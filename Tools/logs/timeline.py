#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Turns a saved timeline into a file for https://ui.perfetto.dev.

    python Tools/logs/timeline.py TL012_00.BIN          from the ECU's SD card
    python Tools/logs/timeline.py ams_flash.bin         the AMS's flash from 0x08180000

One row per task and per interrupt, events marked across all rows. Writes one .json per
timeline next to the input; open it in Perfetto or in chrome://tracing. AMS and ECU
shared/diag/timeline.h has the format.
"""
from __future__ import annotations

import argparse
import json
import struct
from pathlib import Path

HEADER = struct.Struct("<5I4BII")
ENTRY = struct.Struct("<IBBH")
TASKS, NAME, ENTRIES = 16, 12, 2048
SIZE = HEADER.size + TASKS * NAME + ENTRIES * ENTRY.size
SAVED = 0x544C4631
TASK_IN, TASK_READY, IRQ_IN, IRQ_OUT, MARK = 1, 2, 3, 4, 5
BOARDS = {1: "AMS", 2: "ECU"}
REASONS = {1: "crash", 2: "watchdog not fed", 3: "watchdog reset", 4: "event"}
AMS_MARKS = {1: "BMS_OK_LOW"}
# The order of event_id_t in ECU/app/logging/ecu_event_log.c.
ECU_EVENTS = (
    "IMD", "BMS_OK_LOW", "BSPD", "FIRMWARE_OK_LOW", "INVERTER_FAULT_LINE", "CM200_FAULT",
    "CM200_START_TIMEOUT", "CM200_LOST", "CM200_RESTART", "CM200_COUNTER", "CM200_TIMER", "CM200_TORQUE_ECHO",
    "CAN_FAULT", "CAN_NOT_STARTED", "AMS_HEALTH", "AMS_LIMIT_ZERO", "AMS_LIMIT_HELD", "AMS_BACKUP_LIMIT",
    "APPS_FAULT", "BSE_FAULT", "BRAKE_THROTTLE", "NO_TORQUE_LIFT_PEDAL", "APPS_WARNING", "BSE_WARNING",
    "PACK_CURRENT_TRIP", "TORQUE_LOOP_LATE", "COOLANT", "TASK_STUCK", "HV_WHILE_BMS_LOW", "SD_CARD_NOT_LOGGING",
    "ACCELEROMETER", "ACCELEROMETER_BUS_FREED", "READY_TO_DRIVE", "ECU_SUPPLY_DIP", "AMS_SUPPLY_DIP", "LOGGER_CRASH", "SIDE_TASK_STOPPED",
    "INVERTER_FAULT_PIN", "IMD_PIN", "BMS_OK_PIN", "BSPD_PIN",
    "AMS_MODE", "AMS_TRANSITION", "AMS_CAN_RECOVERY", "AMS_CURRENT_POLICY", "AMS_VOLTAGE",
    "AMS_VOLTAGE_OLD", "AMS_CURRENT", "AMS_CURRENT_OLD", "AMS_TEMPERATURE", "AMS_CELL_CHIPS",
    "AMS_BALANCE", "AMS_HEARTBEAT", "AMS_FUSE", "AMS_CHARGER", "AMS_AIR_FEEDBACK", "AMS_IMD",
    "AMS_HARD_FAULT", "AMS_WATCHDOG", "AMS_TEMP_STOP", "AMS_VOLTAGE_STOP", "AMS_CHARGE_DIAG",
)
# Exception number of the CPU: 16 is the first interrupt of the chip.
INTERRUPTS = {15: "SysTick", 24: "EXTI2", 28: "DMA1_Stream1", 30: "DMA1_Stream3", 35: "CAN1_TX", 36: "CAN1_RX0",
              37: "CAN1_RX1", 38: "CAN1_SCE", 44: "TIM2", 55: "USART3", 56: "EXTI15_10", 66: "TIM5", 71: "TIM7",
              84: "DMA2_Stream5", 85: "DMA2_Stream6", 98: "UART7"}


def find(blob: bytes) -> list[dict]:
    """All timelines in a file, oldest entry first."""
    found, at = [], 0
    while (at := blob.find(struct.pack("<I", SAVED), at)) >= 0:
        if at + SIZE > len(blob):
            break
        _, written, frozen, uptime, clock, board, version, reason, who, crc, _ = HEADER.unpack_from(blob, at)
        if board not in BOARDS or version != 1 or reason not in REASONS or not 1_000_000 <= clock <= 400_000_000:
            at += 4
            continue
        names = [blob[p:p + NAME].split(b"\0")[0].decode("ascii", "replace")
                 for p in range(at + HEADER.size, at + HEADER.size + TASKS * NAME, NAME)]
        base, count = at + HEADER.size + TASKS * NAME, min(written, ENTRIES)
        entries = [ENTRY.unpack_from(blob, base + (i % ENTRIES) * ENTRY.size) for i in range(written - count, written)]
        found.append({"board": BOARDS[board], "reason": REASONS[reason], "who": who, "firmware": crc, "clock": clock,
                      "uptime_ms": uptime, "frozen": frozen, "names": names, "entries": entries})
        at += SIZE
    return found


def event_name(board: str, number: int) -> str:
    if board == "ECU" and number < len(ECU_EVENTS):
        return ECU_EVENTS[number]
    return AMS_MARKS.get(number, f"event {number}") if board == "AMS" else f"event {number}"


def events(t: dict) -> list[dict]:
    """Chrome trace events; times in us, the last entry is at 0 or the uptime."""
    raw = [e for e in t["entries"] if e[1] in (TASK_IN, TASK_READY, IRQ_IN, IRQ_OUT, MARK)]
    if not raw:
        return []
    clock, times, now = t["clock"], [], 0
    for i, e in enumerate(raw):
        step = (e[0] - raw[i - 1][0]) & 0xFFFFFFFF if i else 0
        now += step - (1 << 32 if step >= 1 << 31 else 0)   # an interrupt may write its entry first
        times.append(now)
    shift = t["uptime_ms"] * clock / 1000 - times[-1] if t["uptime_ms"] else -times[0]
    us = lambda cycles: round((cycles + shift) * 1e6 / clock, 3)

    name = lambda n: (t["names"][n] if n < TASKS else "") or f"task {n}"
    out, running, ready, irq = [], None, {}, []
    rows = {("task", i): name(i) for i in range(TASKS) if t["names"][i]}
    slice_ = lambda label, tid, start, end, **more: {
        "name": label, "ph": "X", "pid": 1, "tid": tid, "ts": us(start), "dur": round((end - start) * 1e6 / clock, 3),
        **({"args": more} if more else {})}
    for (_, what, who, more), at in zip(raw, times):
        if what == TASK_IN:
            if running:
                out.append(slice_(name(running[0]), 1 + running[0], running[1], at, **running[2]))
            args = {"waited_us": round((at - ready.pop(who)) * 1e6 / clock, 3)} if who in ready else {}
            running = (who, at, args)
        elif what == TASK_READY:
            ready.setdefault(who, at)
        elif what == IRQ_IN:
            irq.append((who, at))
            rows[("irq", who)] = INTERRUPTS.get(who, f"interrupt {who - 16}")
        elif what == IRQ_OUT and irq and irq[-1][0] == who:
            out.append(slice_(rows[("irq", who)], 100 + who, irq.pop()[1], at))
        elif what == MARK:
            out.append({"name": f"{event_name(t['board'], who)} {'starts' if more else 'ends'}", "ph": "i", "s": "g",
                        "pid": 1, "tid": 0, "ts": us(at)})
    if running:
        out.append(slice_(name(running[0]), 1 + running[0], running[1], times[-1], **running[2]))
    why = t["reason"] + (f": {event_name(t['board'], t['who'])}" if t["reason"] == "event" else "")
    out.append({"name": f"saved because of {why}", "ph": "i", "s": "g", "pid": 1, "tid": 0, "ts": us(times[-1])})
    head = [{"name": "process_name", "ph": "M", "pid": 1, "args": {"name": f"{t['board']} {t['firmware']:08X}"}}]
    for (kind, n), label in rows.items():
        tid = (1 if kind == "task" else 100) + n
        head += [{"name": "thread_name", "ph": "M", "pid": 1, "tid": tid, "args": {"name": label}},
                 {"name": "thread_sort_index", "ph": "M", "pid": 1, "tid": tid, "args": {"sort_index": tid}}]
    return head + sorted(out, key=lambda e: e["ts"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("file", type=Path)
    args = parser.parse_args()
    found = find(args.file.read_bytes())
    if not found:
        print(f"{args.file}: no timeline in this file")
        return 1
    for n, t in enumerate(found):
        target = args.file.with_name(f"{args.file.stem}{f'_{n}' if len(found) > 1 else ''}.json")
        trace = events(t)
        target.write_text(json.dumps({"traceEvents": trace, "displayTimeUnit": "ms"}), encoding="utf-8")
        span = [e["ts"] for e in trace if "ts" in e]
        why = t["reason"] + (f" {event_name(t['board'], t['who'])}" if t["reason"] == "event" else "")
        print(f"{target.name}: {t['board']}, {why}, uptime {t['uptime_ms'] / 1000:.1f} s, "
              f"{(max(span) - min(span)) / 1000 if span else 0:.0f} ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

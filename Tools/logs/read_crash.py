#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""List every crash of both boards in a folder of SD logs.

usage: read_crash.py LOG_FOLDER [AMS.elf] [ECU.elf] ...

Reads EVT###.CSV, META###.TXT and CAN###.BIN. Prints the time, the reason, the task
that stopped, and the file and line of PC and LR. Give the .elf of the firmware that
was on the board at the time (ci/ecu/build_release.sh puts it next to the image).
An .elf that is not the firmware of a crash is not used for it: the lines would be
wrong. Needs arm-none-eabi-objcopy and arm-none-eabi-addr2line.
"""
from __future__ import annotations

import csv
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

from decode_can_log import (AMS_PANIC_REASONS, AMS_WATCHDOG_REASONS, HEADER_SIZE, be_u16, be_u32,
                            iter_records, name_of)

# ecu_crash_reason_t and ecu_crash_watchdog_t of the ECU, in order.
ECU_CRASH_REASONS = ("none", "hard fault", "memory fault", "bus fault", "usage fault", "assert",
                     "stack overflow", "out of heap", "NMI", "crystal stopped")
ECU_WATCHDOG_REASONS = ("the error task stopped", "task stopped", "start-up failed")
AMS_TASKS = ("ADBMS", "current", "temperature", "CAN", "logger", "IMD", "fan", "estimator")
ECU_TASKS = ("APPS", "BSE", "BPPC", "RTD", "CAN", "cooling")
CFSR_BITS = {0: "instruction access", 1: "data access", 3: "unstacking", 4: "stacking",
             7: "MMFAR valid", 8: "instruction bus", 9: "precise data bus", 10: "imprecise data bus",
             11: "bus unstacking", 12: "bus stacking", 15: "BFAR valid", 16: "undefined instruction",
             17: "invalid state", 18: "invalid PC", 19: "no coprocessor", 24: "unaligned",
             25: "divide by zero"}


def from_text(text: str, where: str) -> dict | None:
    """The line ecu_crash_text() writes: name=value, separated by spaces."""
    fields = dict(part.split("=", 1) for part in text.split() if "=" in part)
    try:
        crash = {key: int(fields[key], 0) for key in (
            "number", "reason", "boot", "up_ms", "stuck", "pc", "lr", "cfsr", "fw", "detail")}
    except (KeyError, ValueError):
        return None     # cut short by a power loss
    return crash | {"board": fields.get("board"), "kind": fields.get("kind"),
                    "task": fields.get("task", "-"), "where": where}


def calls_from_text(text: str, board: str) -> tuple | None:
    """The line ecu_crash_calls_text() writes. The key is the low byte of the number."""
    fields = dict(part.split("=", 1) for part in text.split() if "=" in part)
    try:
        return (board, int(fields["number"]) & 0xFF), [int(a, 0) for a in fields["calls"].split("/")]
    except (KeyError, ValueError):
        return None


def calls_from_can(raw: bytes) -> dict:
    found = {}
    for _, _, can_id, dlc, _, data in iter_records(raw):
        if can_id not in (0x6C5, 0x6F1) or dlc != 8 or not 7 <= data[0] & 0x0F <= 13:
            continue
        calls = found.setdefault(("AMS" if can_id == 0x6C5 else "ECU", data[1]), [0] * 14)
        for i in range(2):
            place = int.from_bytes(data[2 + 3 * i:5 + 3 * i], "big")
            # Bit 23: code in the fast RAM at 0, else in the flash.
            address = (place & 0x7FFFFF) | (0 if place & 0x800000 else 0x08000000)
            calls[2 * ((data[0] & 0x0F) - 7) + i] = address if place else 0
    return {key: [a for a in calls if a] for key, calls in found.items()}


def from_can(raw: bytes, where: str) -> list[dict]:
    found, parts = [], {}
    for ts, _, can_id, dlc, _, data in iter_records(raw):
        if can_id not in (0x6C5, 0x6F1) or dlc != 8 or data[0] & 0x0F > 6:
            continue
        have = parts.setdefault((can_id, data[1]), {})
        have[data[0] & 0x0F] = (be_u16(data, 2), be_u32(data, 4))
        if len(have) < 7:
            continue
        del parts[can_id, data[1]]
        found.append({
            "board": "AMS" if can_id == 0x6C5 else "ECU",
            "kind": "watchdog" if have[0][0] >> 8 == 2 else "crash", "reason": have[0][0] & 0xFF,
            "boot": have[0][1], "stuck": have[1][0], "pc": have[1][1], "lr": have[2][1],
            "number": (have[3][0] << 8) | data[1], "cfsr": have[3][1], "fw": have[4][1],
            "up_ms": have[5][1], "detail": have[6][1], "task": "-", "where": f"{where} at {ts} ms"})
    return found


def read_folder(folder: Path) -> list[dict]:
    found, calls = [], {}
    files = {path.name.upper(): path for path in folder.iterdir() if path.is_file()}
    for name, path in sorted(files.items()):
        if name.startswith("EVT") and name.endswith(".CSV"):
            with path.open(newline="", errors="replace") as stream:
                for row in csv.DictReader(stream):
                    if row.get("event") in ("ECU_CRASH", "AMS_CRASH"):
                        found.append(from_text(row.get("detail") or "", f"{name} at {row['ms']} ms"))
                    elif row.get("event") in ("ECU_CRASH_CALLS", "AMS_CRASH_CALLS"):
                        calls.update(filter(None, [calls_from_text(row.get("detail") or "", row["event"][:3])]))
        elif name.startswith("META") and name.endswith(".TXT"):
            for line in path.read_text(errors="replace").splitlines():
                if line.startswith(("ECU_CRASH ", "AMS_CRASH ")):
                    found.append(from_text(line.split(" ", 1)[1], name))
                elif line.startswith(("ECU_CRASH_CALLS ", "AMS_CRASH_CALLS ")):
                    calls.update(filter(None, [calls_from_text(line.split(" ", 1)[1], line[:3])]))
        elif name.startswith("CAN") and name.endswith(".BIN"):
            raw = path.read_bytes()
            if len(raw) >= HEADER_SIZE and raw[:7] == b"DERCAN1":
                found.extend(from_can(raw, name))
                for key, value in calls_from_can(raw).items():
                    calls.setdefault(key, value)
    # The same record comes from several files, and the AMS sends its last one after
    # every start.
    unique = {}
    for crash in filter(None, found):
        key = tuple(crash[k] for k in ("board", "number", "boot", "up_ms", "pc", "fw"))
        kept = unique.setdefault(key, crash)
        kept["calls"] = calls.get((crash["board"], crash["number"] & 0xFF), [])
        if kept["task"] == "-":
            kept["task"] = crash["task"]
    return list(unique.values())


def firmware_crc(elf: Path) -> int:
    """The same number the board saves: CRC-32 of the application image."""
    with tempfile.TemporaryDirectory() as folder:
        image = Path(folder) / "app.bin"
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "--gap-fill", "0xFF",
                        "-R", ".dfu_header", str(elf), str(image)], check=True)
        return zlib.crc32(image.read_bytes())


def source_line(elf: Path, address: int, is_return: bool) -> str:
    if not (0x08000000 <= address < 0x08200000 or 0 < address < 0x4000):
        return "not in the code"
    # A return address is the instruction after the call.
    target = (address & ~1) - (2 if is_return else 0)
    out = subprocess.run(["arm-none-eabi-addr2line", "-f", "-C", "-e", str(elf), hex(target)],
                         check=True, capture_output=True, text=True).stdout.splitlines()
    return f"{out[0]} at {out[1]}" if len(out) > 1 else "not known"


def bits(value: int, names) -> str:
    pairs = names.items() if isinstance(names, dict) else enumerate(names)
    return ", ".join(name for bit, name in pairs if value >> bit & 1)


def report(crash: dict, elves: dict[int, Path]) -> str:
    ams = crash["board"] == "AMS"
    if crash["kind"] == "watchdog":
        reasons = AMS_WATCHDOG_REASONS if ams else ECU_WATCHDOG_REASONS
        what = f"watchdog reset, {name_of(reasons, crash['reason'])}"
    else:
        what = name_of(AMS_PANIC_REASONS if ams else ECU_CRASH_REASONS, crash["reason"])
    lines = [f"{crash['board']} crash {crash['number']}: {what}",
             f"  time: {crash['up_ms'] / 1000:.1f} s after start {crash['boot']}, "
             f"logged in {crash['where']}"]
    stuck = bits(crash["stuck"], AMS_TASKS if ams else ECU_TASKS)
    if stuck:
        lines.append(f"  stuck task: {stuck}")
    if crash["task"] != "-":
        lines.append(f"  running task: {crash['task']}")
    if crash["cfsr"]:
        lines.append(f"  CPU fault: {bits(crash['cfsr'], CFSR_BITS)} (CFSR 0x{crash['cfsr']:08X})")
    if crash["detail"]:
        lines.append(f"  detail: {crash['detail']} (0x{crash['detail']:08X})")
    if crash["pc"] or crash["lr"] or crash["calls"]:
        elf = elves.get(crash["fw"]) if crash["fw"] else None
        # An assert saves where it was called from.
        pc_is_return = crash["cfsr"] == 0
        for name, is_return in (("pc", pc_is_return), ("lr", True)):
            if crash[name]:
                line = source_line(elf, crash[name], is_return) if elf else "?"
                lines.append(f"  {name.upper()} 0x{crash[name]:08X}: {line}")
        if crash["calls"]:
            lines.append("  called from (newest first; one can be left over from an earlier call):")
        for address in crash["calls"]:
            line = source_line(elf, address, True) if elf else "?"
            lines.append(f"    0x{address:08X}: {line}")
        if elf is None:
            lines.append(f"  no .elf given for firmware {crash['fw']:08X}, lines not looked up"
                         if crash["fw"] else
                         "  built without the bootloader: no .elf can be checked against it")
    return "\n".join(lines)


def main() -> int:
    if len(sys.argv) < 2 or not Path(sys.argv[1]).is_dir():
        print(__doc__)
        return 2
    crashes = read_folder(Path(sys.argv[1]))
    elves = {firmware_crc(Path(name)): Path(name) for name in sys.argv[2:]}
    for crash in sorted(crashes, key=lambda c: (c["board"], c["number"])):
        print(report(crash, elves))
    used = {crash["fw"] for crash in crashes}
    for crc, elf in elves.items():
        if crc not in used:
            print(f"not used: {elf} is firmware {crc:08X}, no crash here is from it")
    print(f"{len(crashes)} crashes")
    return 0


if __name__ == "__main__":
    sys.exit(main())

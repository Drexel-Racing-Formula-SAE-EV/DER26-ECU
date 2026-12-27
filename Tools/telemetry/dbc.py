# Author: Mahad Faisal* (2026)
"""Reads a DBC file, so a message added to can/ shows up here without new code."""
from __future__ import annotations

import re
from pathlib import Path

MESSAGE = re.compile(r"BO_ (\d+) (\w+)\s*: *\d+ +(\w+)")
SIGNAL = re.compile(r'\s*SG_ (\w+) *(M|m\d+)? *: *(\d+)\|(\d+)@([01])([+-]) *\(([^,]+),([^)]+)\) *\[[^]]*\] *"([^"]*)"')


class Signal:
    def __init__(self, match: re.Match, prefix: str):
        name, page, start, self.bits, order, sign, scale, offset, unit = match.groups()
        self.start, self.bits, self.big, self.signed = int(start), int(self.bits), order == "0", sign == "-"
        self.scale, self.offset = float(scale), float(offset)
        self.picks_page = page == "M"
        self.page = int(page[1:]) if page and page != "M" else None
        unit = re.sub(r"\W+", "", unit.replace("%", "pct"))
        self.name = f"{prefix}/{name}" + (f"_{unit}" if unit else "")
        self.digits = max((len(t.partition(".")[2]) for t in (scale, offset) if "e" not in t.lower()), default=0) or None

    def raw(self, data: bytes) -> int | None:
        size = len(data) * 8
        if self.big:        # start is the highest bit, counted down in each byte
            skip = self.start // 8 * 8 + 7 - self.start % 8
            shift, number = size - skip - self.bits, int.from_bytes(data, "big")
        else:
            shift, number = self.start, int.from_bytes(data, "little")
        if shift < 0 or shift + self.bits > size:
            return None     # the message is shorter than the list says
        value = number >> shift & (1 << self.bits) - 1
        return value - (1 << self.bits) if self.signed and value >> self.bits - 1 else value

    def real(self, raw: int) -> float:
        if self.scale == 1 and self.offset == 0:
            return raw
        value = raw * self.scale + self.offset
        return value if self.digits is None and self.scale % 1 else round(value, self.digits or 0)


class Dbc:
    def __init__(self, paths: list[Path]):
        self.names: dict[int, str] = {}
        self.messages: dict[int, list[Signal]] = {}
        for path in paths:
            now = None
            for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
                if message := MESSAGE.match(line):
                    now = int(message[1])
                    self.names[now] = f"{message[3]}_{message[2]}".upper()
                    self.messages[now], prefix = [], f"{message[3].lower()}/{message[2]}"
                elif now is not None and (signal := SIGNAL.match(line)):
                    self.messages[now].append(Signal(signal, prefix))
                elif not line.strip():
                    now = None

    def decode(self, can_id: int, data: bytes) -> dict[str, float]:
        """can_id has bit 31 set for an extended id, as in the file."""
        out, page = {}, None
        listed = self.messages.get(can_id, ())
        for signal in listed:
            if signal.picks_page:
                page = signal.raw(data)
        for signal in listed:
            if signal.page is None or signal.page == page:
                raw = signal.raw(data)
                # The boards send 0x8000 for a signed 16-bit number that is not known
                if raw is not None and not (signal.signed and signal.bits == 16 and raw == -0x8000):
                    out[signal.name] = signal.real(raw)
        return out

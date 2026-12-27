# Author: Mahad Faisal* (2026)
"""Asks the boards for the values of their tables, ECU/shared/values/values.h. It cannot change one.
The lists of the boards (events, crash) and the held values of a bench build are in lists.py.

A question is a request (op, index, part) and what to make of the four bytes of its answer. Link.run()
has a few of them on the way at once, as many as a board takes, and asks again when an answer is lost."""
import json
import struct
import time
from dataclasses import dataclass
from fnmatch import fnmatch
from pathlib import Path

COUNT, INFO, READ, HOLD, TABLE, RECORD, LIST = 1, 2, 3, 4, 5, 6, 7
VERSION = 1
TYPES = ("f32", "u32", "i32", "u16", "i16", "u8", "i8", "bool")
CACHE = Path.home() / ".der"


class Silent(Exception):
    """A board that does not answer."""


class Refused(Exception):
    """A record that is gone, a list that the board does not have, or a value it does not hold now."""

    def __init__(self, op, index, status):
        super().__init__(f"status {status}")
        self.op, self.index, self.status = op, index, status


@dataclass(eq=False)
class Board:
    name: str
    to: int
    back: int
    at_once: int        # requests on the way: the ECU holds one, the AMS answers three every 100 ms
    wait_s: float       # then the answer is lost
    tries: int = 8


ECU = Board("ecu", 0x7D0, 0x7D1, 1, 0.15)
AMS = Board("ams", 0x7D2, 0x7D3, 3, 0.4)
BOARDS = (ECU, AMS)


@dataclass
class Value:
    board: Board
    index: int
    name: str           # with the board: ams.cell_min
    unit: str
    kind: str
    scale: float

    def number(self, data):
        """The real value from the four bytes of an answer."""
        if self.kind == "f32":
            raw = struct.unpack("<f", data)[0]
        else:
            raw = int.from_bytes(data, "little", signed=self.kind[0] == "i")
        # A float has about seven good digits: 36.6, not 36.60000145435333
        return raw if self.scale == 1 and self.kind != "f32" else float(f"{raw * self.scale:.7g}")


class Link:
    def __init__(self, adapter):
        self.adapter = adapter

    def run(self, work, forever=False):
        """work: board to an iterator of questions; None from it means nothing to do right now. Yields
        (board, result) for each answer, and (None, None) while it waits. A refused LIST, RECORD or HOLD gives
        (board, Refused). A board that stays silent gives
        (board, Silent) and is asked no more, or on and on with forever."""
        todo = {board: iter(questions) for board, questions in work.items()}
        held = {}                               # board to the next question, while the same one is on the way
        busy = {board: {} for board in work}    # (op, index) to [request, finish, time, tries]
        while todo or held or any(busy.values()):
            now = time.monotonic()
            for board in work:
                waiting = busy[board]
                for entry in list(waiting.values()):
                    if now - entry[2] < board.wait_s:
                        continue
                    if entry[3] % board.tries == 0:
                        yield board, Silent(board.name)
                        if not forever:
                            waiting.clear()
                            todo.pop(board, None)
                            held.pop(board, None)
                            break
                    self._send(board, entry)
                while len(waiting) < board.at_once and (board in todo or board in held):
                    question = held.pop(board, None) or next(todo[board], self)
                    if question is self:
                        del todo[board]
                        break
                    if question is None:
                        break
                    if question[0][:2] in waiting:
                        held[board] = question
                        break
                    waiting[question[0][:2]] = entry = [*question, 0.0, 0]
                    self._send(board, entry)
            message = self.adapter.receive(0.01)
            if message is None:
                yield None, None
                continue
            _, can_id, data = message
            for board in work:
                if can_id == board.back and len(data) == 8:
                    entry = busy[board].pop((data[0] & 0x7F, data[1] | data[2] << 8), None)
                    if entry and data[3] != 0 and entry[0][0] in (HOLD, RECORD, LIST):
                        yield board, Refused(*entry[0][:2], data[3])
                        continue
                    if entry and data[3] != 0:
                        raise ValueError(f"the {board.name} refused {entry[0]}: status {data[3]}")
                    if entry:
                        yield board, entry[1](data[4:8])

    def _send(self, board, entry):
        op, index, part, *data = entry[0]
        entry[2], entry[3] = time.monotonic(), entry[3] + 1
        self.adapter.send(board.to, bytes([op, index & 0xFF, index >> 8, part]) + (data[0] if data else bytes(4)))


def ask(op):
    return (op, 0, 0), lambda data: (op, data)


def ask_info(index, part):
    return (INFO, index, part), lambda data: (index, data)


def read(value):
    return (READ, value.index, 0), lambda data: (value, value.number(data))


def ask_names(link, counts, progress):
    """counts: board to its number of values. Board to rows (name, unit, type, scale), as bytes.
    Part after part, each for all values: an answer does not say its part, so one that comes twice
    or late must not meet the question for the next part of the same value."""
    got = {board: [[b"", b"", 0, b""] for _ in range(n)] for board, n in counts.items()}
    for part in range(7):
        # A short name ends with a zero, so there is nothing after it
        questions = {b: [ask_info(i, part) for i, row in enumerate(rows) if part not in (1, 2, 3) or 0 not in row[0]]
                     for b, rows in got.items()}
        for board, result in link.run(questions):
            if isinstance(result, Silent):
                raise ValueError(f"the {board.name} stopped answering")
            if board:
                index, data = result
                row = got[board][index]
                if part < 4:
                    row[0] += data
                else:
                    row[part - 3] = data[0] if part == 5 else data
        progress(f"first time with this firmware, reading the names: {(part + 1) * 100 // 7} %")
    return {b: [(n.split(b"\0")[0], u.split(b"\0")[0], k, s) for n, u, k, s in rows] for b, rows in got.items()}


def fingerprint(rows):
    """der_values_fingerprint() of values.c."""
    h = 2166136261
    for name, unit, kind, scale in rows:
        for byte in name.ljust(16, b"\0") + unit.ljust(4, b"\0") + bytes([kind]) + scale:
            h = (h ^ byte) * 16777619 & 0xFFFFFFFF
    return h


def _file(board, mark):
    return CACHE / f"{board.name}-{mark:08x}.json"


def _load(path, expected):
    try:
        rows = [(n.encode(), u.encode(), k, bytes.fromhex(s)) for n, u, k, s in json.loads(path.read_text())]
        return rows if fingerprint(rows) == expected else None
    except (OSError, ValueError, TypeError, AttributeError):
        return None


def _save(path, rows):
    try:
        path.parent.mkdir(exist_ok=True)
        path.write_text(json.dumps([(n.decode(), u.decode(), k, s.hex()) for n, u, k, s in rows]))
    except OSError:
        pass                # only slower the next time


def tables(link, boards, progress=lambda text: None):
    """(board to its values, boards that do not answer). The names of a build are asked for once
    and then kept in ~/.der."""
    head, silent = {board: {} for board in boards}, []
    for board, data in link.run({b: [ask(COUNT), ask(TABLE)] for b in boards}):
        if isinstance(data, Silent):
            silent.append(board)
        elif board:
            head[board][data[0]] = data[1]
    out, rows, missing, mark = {}, {}, {}, {}
    for board in boards:
        if board in silent:
            continue
        count, version = struct.unpack("<HH", head[board][COUNT])
        mark[board] = int.from_bytes(head[board][TABLE], "little")
        if version != VERSION:
            raise ValueError(f"the {board.name} has version {version} of the table, this tool knows {VERSION}")
        known = _load(_file(board, mark[board]), mark[board])
        if known:
            rows[board] = known
        else:
            missing[board] = count
    for _ in range(3):
        if not missing:
            break
        for board, found in ask_names(link, missing, progress).items():
            if fingerprint(found) == mark[board]:   # else an answer was taken for another one: again
                rows[board] = found
                _save(_file(board, mark[board]), found)
                del missing[board]
    if missing:
        raise ValueError("the names do not fit together: " + ", ".join(b.name for b in missing))
    for board, found in rows.items():
        out[board] = [Value(board, i, f"{board.name}.{n.decode()}", u.decode(), TYPES[k], float(f"{struct.unpack('<f', s)[0]:.7g}"))
                      for i, (n, u, k, s) in enumerate(found)]
    return out, silent


def pick(found, names):
    """The values with these names, in that order: ams.cell_min, cell_min, torque*, ams for all of it.
    And the names that fit nothing."""
    values, out, wrong = [v for board in found.values() for v in board], {}, []
    for name in names:
        hits = [v for v in values if name.lower() in (v.board.name, v.name, v.name[4:]) or fnmatch(v.name, name.lower())
                or fnmatch(v.name[4:], name.lower())]
        out.update((v.name, v) for v in hits)
        if not hits:
            wrong.append(name)
    return list(out.values()), wrong

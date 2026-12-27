# Author: Mahad Faisal* (2026)
"""The lists of the boards, ECU/shared/values/values.h: anything larger than eight bytes, word by word.
And the held values of a bench build."""
import struct
import time
from dataclasses import dataclass

import ask

BUILD, EVENTS, EVENT_NAMES, CRASH, EVENTS_BEFORE, RECORDING, HOLDS = range(7)
FIRST, NEXT, WORDS = range(3)
START, END, ACTIVE = range(3)
RENEW_S = 0.8           # a held value, DER_HOLD_MS is 2 s
REFUSED = {1: "the board does not have it", 3: "out of range", 4: "not now: high voltage or the motor may be on",
           5: "this firmware holds nothing, build it with DER_BENCH_HOLDS=1"}


def _word(which, number, word):
    index = number & 0xFF | word << 8 | which << 13
    return (ask.RECORD, index, 0, struct.pack("<I", number)), lambda data: (number, word, data)


def ranges(link, boards, which):
    """board to (first, next, words). Without the boards that do not have this list or are silent."""
    got = {board: {} for board in boards}
    questions = {b: [((ask.LIST, which | what << 8, 0), lambda data, what=what: (what, data)) for what in range(3)] for b in boards}
    for board, result in link.run(questions):
        if board and isinstance(result, tuple):
            got[board][result[0]] = int.from_bytes(result[1], "little")
    return {b: (g[FIRST], g[NEXT], g[WORDS]) for b, g in got.items() if len(g) == 3}


def fetch(link, which, wanted):
    """wanted: board to (record numbers, words). board to {number: bytes}, without what is gone by now."""
    got = {board: {} for board in wanted}
    for board, result in link.run({b: [_word(which, n, w) for n in numbers for w in range(words)] for b, (numbers, words) in wanted.items()}):
        if board and isinstance(result, tuple):
            number, word, data = result
            got[board].setdefault(number, {})[word] = data
    return {b: {n: b"".join(parts[w] for w in range(wanted[b][1])) for n, parts in rows.items() if len(parts) == wanted[b][1]}
            for b, rows in got.items()}


def whole(link, boards, which):
    """All records of a list: board to {number: bytes}."""
    return fetch(link, which, {b: (range(first, end), words) for b, (first, end, words) in ranges(link, boards, which).items()})


def text(raw):
    return raw.split(b"\0")[0].decode("ascii", "replace")


@dataclass
class Event:
    ms: int             # of the start, since the start of the board
    name: str
    value: int
    lasted_ms: int | None = None        # None: still going on
    segment: int = 0
    index: int = 0
    shut_down: bool = False


def _row(raw):
    ms, duration, value, number, edge, segment, index = struct.unpack("<IIiBBBB", raw)
    return ms, duration, value, number, edge & 15, bool(edge & 16), segment, index


class Events:
    """Keeps up with the events of the boards. The names are asked for once."""

    def __init__(self, link):
        self.link, self.names, self.next, self.lost = link, {}, {}, {}

    def new_rows(self, boards, which=EVENTS):
        """board to rows, only those that came since the last time."""
        wanted = {}
        for board, (first, end, words) in ranges(self.link, boards, which).items():
            begin = self.next.get(board, first) if which == EVENTS else first
            begin = first if begin > end else begin             # the board started again
            self.lost[board] = max(first - begin, 0)
            wanted[board] = range(max(begin, first), end), words
            if which == EVENTS:
                self.next[board] = end
        rows = {b: [_row(raw) for _, raw in sorted(found.items())] for b, found in fetch(self.link, which, wanted).items()}
        self._learn({b: {r[3] for r in found} - self.names.get(b, {}).keys() for b, found in rows.items()})
        return rows

    def _learn(self, unknown):
        lists = ranges(self.link, [b for b, ids in unknown.items() if ids], EVENT_NAMES)
        for board, found in fetch(self.link, EVENT_NAMES, {b: (sorted(unknown[b]), n[2]) for b, n in lists.items()}).items():
            self.names.setdefault(board, {}).update({number: text(raw).lower() for number, raw in found.items()})

    def name(self, board, number):
        return self.names.get(board, {}).get(number, f"event {number}")

    def joined(self, board, rows):
        """Starts and ends put together."""
        out, open_events = [], {}
        for ms, duration, value, number, edge, shut_down, segment, index in rows:
            running = open_events.get(number)
            if edge == END:
                if not running:         # its start is not in the list any more
                    running = Event(max(ms - duration, 0), self.name(board, number), value, None, segment, index)
                    out.append(running)
                running.lasted_ms, running.shut_down = duration, running.shut_down or shut_down
                open_events.pop(number, None)
            elif edge == START or not running:
                event = Event(ms if edge == START else max(ms - duration, 0), self.name(board, number), value,
                              duration if edge == START and duration else None, segment, index, shut_down)
                out.append(event)
                if event.lasted_ms is None:
                    open_events[number] = event
        return out


@dataclass
class Hold:
    board: ask.Board
    index: int
    name: str
    unit: str
    lowest: float
    highest: float


def holds(link, boards):
    """What the boards can hold: name to Hold."""
    out = {}
    for board, rows in whole(link, boards, HOLDS).items():
        for index, raw in rows.items():
            name = f"{board.name}.{text(raw[:16])}"
            out[name] = Hold(board, index, name, text(raw[16:20]), *struct.unpack("<ff", raw[20:28]))
    return out


class Holding:
    """Holds values until the end of the with block. renew() has to be called about every second: the
    board lets go 2 s after the last one, also when this program or the laptop dies."""

    def __init__(self, link, known, wanted):
        """wanted: name to number."""
        self.link, self.wanted, self.last = link, [], 0.0
        for name, value in wanted.items():
            hold = known.get(name.lower())
            if hold is None:
                raise ValueError(f"no board holds {name}. It can be: {', '.join(known) or 'nothing, ' + REFUSED[5]}")
            if not hold.lowest <= value <= hold.highest:
                raise ValueError(f"{name} goes from {hold.lowest:g} to {hold.highest:g} {hold.unit}")
            self.wanted.append((hold, value))

    def _tell(self, part):
        work = {}
        for hold, value in self.wanted:
            work.setdefault(hold.board, []).append(((ask.HOLD, hold.index, part, struct.pack("<f", value)), lambda data: data))
        for board, result in self.link.run(work):
            if isinstance(result, ask.Silent):
                raise ValueError(f"the {board.name} stopped answering")
            if isinstance(result, ask.Refused) and part == 0:
                name = next(h.name for h, _ in self.wanted if h.board is board and h.index == result.index)
                raise ValueError(f"{name}: {REFUSED.get(result.status, result)}")

    def renew(self):
        if self.wanted and time.monotonic() - self.last > RENEW_S:
            self.last = time.monotonic()
            self._tell(0)

    def __enter__(self):
        return self

    def __exit__(self, *error):
        try:
            self._tell(1)
        except ValueError:
            pass                # it lets go by itself

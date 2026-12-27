#!/usr/bin/env python3
"""der list, get and watch against the code of the boards (shared/values/values.c) on a bus that
loses, delays and repeats answers."""
import contextlib
import csv
import ctypes
import io
import random
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT / "Tools/live"))
sys.dont_write_bytecode = True
import ask  # noqa: E402
import bus  # noqa: E402
import der  # noqa: E402

BOARD = """
#include "shared/values/values.h"
static float f = 36.6f, bad; static uint32_t u32 = 4000000000u; static int32_t i32 = -70000; static uint16_t u16 = 3712;
static int16_t i16 = -123; static uint8_t u8 = 200; static int8_t i8 = -5; static bool on = true;
static uint32_t faults(uint8_t a) { return a; }
#define SAME(n) DER_VALUE("same_" n, "V", 0.001f, u16), DER_VALUE("other_" n, "", 1.0f, u8)
static const der_value_t table[] = {
    DER_VALUE("temp", "C", 1.0f, f), DER_VALUE("nan", "", 1.0f, bad), DER_VALUE("u32", "", 1.0f, u32), DER_VALUE("i32", "A", 0.1f, i32),
    DER_VALUE("cell_min", "V", 0.001f, u16), DER_VALUE("i16", "Nm", 0.1f, i16), DER_VALUE("u8", "", 1.0f, u8), DER_VALUE("i8", "", 1.0f, i8),
    DER_VALUE("bms_ok", "", 1.0f, on), DER_CALL("faults", "hex", 1.0f, DER_U32, faults, 0x21), DER_VALUE("sixteen_letters_", "", 1.0f, on),
    SAME("a"), SAME("b"), SAME("c"), SAME("d"), SAME("e"), SAME("f"), SAME("g"), SAME("h"),
#if BOARD == 2
    DER_VALUE("only_ams", "", 1.0f, on),
#endif
};
static der_values_t v = { .table = table, .count = sizeof(table) / sizeof(table[0]) };
bool answer(uint32_t now, const uint8_t *request, uint8_t length, uint8_t *reply)
{ bad = 0.0f / bad; return der_values_answer(&v, now, request, length, reply); }
void new_value(uint16_t x) { u16 = x; }
"""


class FakeCar:
    """Both boards, ten times as fast as in the car. trouble: the share of messages that get lost."""

    def __init__(self, libraries, trouble=0.0, dead=()):
        self.boards = {b: libraries[b.name] for b in ask.BOARDS if b.name not in dead}
        self.trouble, self.name, self.begin = trouble, "fake", time.monotonic()
        self.waiting, self.answers, self.next, self.asked, self.most = {b: [] for b in self.boards}, [], {}, 0, 0

    def only(self, ids):
        assert set(ids) == {0x7D1, 0x7D3}

    def send(self, can_id, data):
        assert len(data) == 8 and data[0] in (1, 2, 3, 5) and can_id in (0x7D0, 0x7D2)
        self.asked += 1
        for board, queue in self.waiting.items():
            if can_id == board.to and random.random() >= self.trouble:
                queue.append(data)
                self.most = max(self.most, len(queue))
                assert len(queue) <= board.at_once or self.trouble, "more requests at once than the board takes"
                del queue[board.at_once:]

    def receive(self, timeout):
        now = time.monotonic()
        for board, queue in self.waiting.items():
            if queue and now >= self.next.get(board, 0):
                self.next[board] = now + (0.001 if board is ask.ECU else 0.005)
                for request in queue:
                    reply = ctypes.create_string_buffer(8)
                    # The clock runs fast, so that the limit of 100 a second is not reached
                    if self.boards[board].answer(int(now * 100000) & 0xFFFFFFFF, request, 8, reply) and random.random() >= self.trouble:
                        self.answers += [(board.back, reply.raw)] * (2 if random.random() < self.trouble else 1)
                queue.clear()
        if self.answers:
            return now - self.begin, *self.answers.pop(0)
        time.sleep(0.0005)
        return None

    def close(self):
        pass


def der_says(car, *args, code=0):
    bus.Adapter = lambda interface, channel: car
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            result = der.main([*map(str, args)])
        except SystemExit as end:
            result, _ = 1, err.write(str(end.code))
    assert result == code, (args, result, out.getvalue(), err.getvalue())
    return out.getvalue().splitlines(), err.getvalue()


random.seed(1)
ask.ECU.wait_s, ask.AMS.wait_s = 0.02, 0.03
with tempfile.TemporaryDirectory() as folder:
    folder = Path(folder)
    ask.CACHE = folder / "cache"
    (folder / "board.c").write_text(BOARD)
    libraries = {}
    for number, name in ((1, "ecu"), (2, "ams")):
        subprocess.run(["cc", "-std=gnu11", "-shared", "-fPIC", f"-DBOARD={number}", f"-I{ROOT / 'ECU'}", folder / "board.c",
                        ROOT / "ECU/shared/values/values.c", "-o", folder / f"{name}.so"], check=True)
        libraries[name] = ctypes.CDLL(str(folder / f"{name}.so"))
        libraries[name].answer.restype = ctypes.c_bool

    def car(**options):
        return FakeCar(libraries, **options)

    first = car()
    lines, _ = der_says(first, "list")
    assert len(lines) == 27 + 28 and lines[0].split() == ["ecu.temp", "C"] and lines[-1] == "ams.only_ams", lines
    again = car()
    assert der_says(again, "list")[0] == lines and again.asked == 4 and first.asked > 100, "the names were asked for again"
    assert first.most == 3, "the AMS can take three at once"

    lines, _ = der_says(car(), "get", "ecu")
    expected = """temp 36.6 C|nan nan|u32 4000000000|i32 -7000 A|cell_min 3.712 V|i16 -12.3 Nm|u8 200|i8 -5|bms_ok 1|
                  faults 0x21 hard_fault cm200_not_ready|sixteen_letters_ 1"""
    assert [" ".join(x.split()) for x in lines[:11]] == ["ecu." + x.strip() for x in expected.split("|")], lines[:11]
    assert [x.split()[0] for x in der_says(car(), "get", "ams.u8", "CELL_MIN", "same_[ab]", "ams.sixteen*")[0]] == \
        ["ams.u8", "ecu.cell_min", "ams.cell_min", "ecu.same_a", "ecu.same_b", "ams.same_a", "ams.same_b", "ams.sixteen_letters_"]
    assert "no value nothing" in der_says(car(), "get", "u8", "nothing", code=1)[1]

    # A board that is off
    lines, error = der_says(car(dead=["ams"]), "get", "bms_ok")
    assert [x.split() for x in lines] == [["ecu.bms_ok", "1"]] and "the AMS does not answer" in error
    assert der_says(car(dead=["ams"]), "get", "ecu.u8")[1] == "", "a board that nobody asked for"
    assert "check the wires" in der_says(car(dead=["ams", "ecu"]), "list", code=1)[1]

    # A bad bus, with the names asked for again each time, and with a broken cache file
    for _ in range(6):
        for file in ask.CACHE.glob("*"):
            file.write_text(random.choice(["", "[]", "[[1]]", "{}", file.read_text()[:-9]]))
        lines, _ = der_says(car(trouble=0.1), "list")
        assert len(lines) == 55 and lines[4] == "ecu.cell_min             V", lines

    # Watch, while the value changes and answers get lost
    file, wire = folder / "run.csv", car(trouble=0.05)
    receive = wire.receive

    def moving(timeout):
        libraries["ams"].new_value(1000 + int((time.monotonic() - wire.begin) * 1000))
        return receive(timeout)

    wire.receive = moving
    lines, _ = der_says(wire, "watch", "ams.cell_min", "ecu.u8", "--seconds", 1.5, "--csv", file)
    rows = list(csv.DictReader(file.open()))
    cells = [(float(r["time_s"]), float(r["value"])) for r in rows if r["name"] == "ams.cell_min"]
    assert len(cells) > 40 and all(-0.005 < 1 + t - v < 0.2 for t, v in cells), cells[:5]
    assert {r["value"] for r in rows if r["name"] == "ecu.u8"} == {"200"} and len(lines) == 2, lines
    der_says(car(), "watch", "ecu.u8", "--seconds", 0.5, "--every", 0.1, "--csv", file)
    assert 4 <= len(list(csv.DictReader(file.open()))) <= 6, "--every"

    # The board is off for a while, then it comes back
    wire = car()
    send = wire.send
    wire.send = lambda i, d: None if 0.4 < time.monotonic() - wire.begin < 1.2 else send(i, d)
    der_says(wire, "watch", "ecu.u8", "--seconds", 1.6, "--csv", file)
    times = [float(r["time_s"]) for r in csv.DictReader(file.open())]
    assert min(times) < 0.4 and max(times) > 1.3 and not [t for t in times if 0.45 < t < 1.2], "it did not come back"
print("PASS der list, get, watch: right values, and also on a bus that loses, repeats and delays answers")

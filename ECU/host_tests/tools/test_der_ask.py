#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""der list, get and watch against the code of the boards (shared/values/values.c) on a bus that
loses, delays and repeats answers."""
import contextlib
import binascii
import csv
import ctypes
import io
import random
import struct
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
import busload  # noqa: E402
import der  # noqa: E402
import lists  # noqa: E402

BOARD = """
#include "shared/values/values.h"
static float f = 36.6f, bad; static uint32_t u32 = 4000000000u; static int32_t i32 = -70000; static uint16_t u16 = 3712;
static int16_t i16 = -123; static uint8_t u8 = 200; static int8_t i8 = -5; static bool on = true;
static uint32_t faults(uint8_t a) { return a; }
#define SAME(n) DER_VALUE("same_" n, "V", 0.001f, u16), DER_VALUE("other_" n, "", 1.0f, u8)
/* The events, the crash and the held values of the boards, as in values_table.c */
static uint32_t rows, uptime = 100000, held_now; static uint8_t crash[128]; static bool allowed = true, crashed;
static der_event_t event[64];
static void event_range(uint32_t *a, uint32_t *b) { *a = rows > 63 ? rows - 63 : 0; *b = rows; }
static bool event_read(uint32_t n, uint8_t w, uint32_t *out) { uint32_t a, b; event_range(&a, &b); *out = der_event_word(&event[n % 64], w); return n >= a && n < b; }
static const char *name(uint32_t n) { static const char *const s[] = {"BMS_OK_LOW", "voltage", "temperature", "ACCELEROMETER_BUS_FREED"}; return s[n]; }
static const char *build(uint32_t n) { (void)n; return "bench-60s-1m-holds"; }
static void crash_range(uint32_t *a, uint32_t *b) { *a = crashed ? 7 : 0; *b = crashed ? 8 : 0; }
static bool crash_read(uint32_t n, uint8_t w, uint32_t *out) { __builtin_memcpy(out, crash + 4 * w, 4); return n == 7; }
static const der_hold_t holds[] = {{"coolant_in", "C", 0, 120}, {"pump", "%", 0, 100}}; static der_held_t held[2];
static void hold_range(uint32_t *a, uint32_t *b) { *a = 0; *b = 2; }
static bool hold_read(uint32_t n, uint8_t w, uint32_t *out) { return der_hold_word(holds, 2, n, w, out); }
static bool may_hold(void) { return allowed; }
static uint32_t clock_ms; extern der_values_t v;
static uint32_t coolant(uint8_t a) { (void)a; float is = 20, h; if(der_held(&v, 0, clock_ms, &h)) is = h; uint32_t r; __builtin_memcpy(&r, &is, 4); return r; }
static const der_list_t lists[DER_LISTS] = {
    [DER_LIST_BUILD] = DER_TEXT_LIST(8, 1, build), [DER_LIST_EVENTS] = {.words = 4, .range = event_range, .read = event_read},
    [DER_LIST_EVENT_NAMES] = DER_TEXT_LIST(6, 4, name), [DER_LIST_CRASH] = {.words = 32, .range = crash_range, .read = crash_read},
    [DER_LIST_HOLDS] = {.words = DER_HOLD_WORDS, .range = hold_range, .read = hold_read}};
void add_event(uint32_t ms, uint32_t duration, int32_t value, uint8_t id, uint8_t edge, uint8_t segment, uint8_t index)
{ event[rows % 64] = (der_event_t){ms, duration, value, id, edge, segment, index}; rows++; }
void set_crash(const uint8_t *raw) { __builtin_memcpy(crash, raw, 128); crashed = true; }
void allow(bool yes) { allowed = yes; }
static const der_value_t table[] = {
#ifdef LISTS
    DER_VALUE("commit", "hex", 1.0f, rows), DER_VALUE("uptime", "s", 0.001f, uptime), DER_VALUE("starts", "", 1.0f, held_now),
    DER_CALL("coolant_in", "C", 1.0f, DER_F32, coolant, 0),
#endif
    DER_VALUE("temp", "C", 1.0f, f), DER_VALUE("nan", "", 1.0f, bad), DER_VALUE("u32", "", 1.0f, u32), DER_VALUE("i32", "A", 0.1f, i32),
    DER_VALUE("cell_min", "V", 0.001f, u16), DER_VALUE("i16", "Nm", 0.1f, i16), DER_VALUE("u8", "", 1.0f, u8), DER_VALUE("i8", "", 1.0f, i8),
    DER_VALUE("bms_ok", "", 1.0f, on), DER_CALL("faults", "hex", 1.0f, DER_U32, faults, 0x21), DER_VALUE("sixteen_letters_", "", 1.0f, on),
    SAME("a"), SAME("b"), SAME("c"), SAME("d"), SAME("e"), SAME("f"), SAME("g"), SAME("h"),
#if BOARD == 2
    DER_VALUE("only_ams", "", 1.0f, on),
#endif
};
der_values_t v = { .table = table, .count = sizeof(table) / sizeof(table[0]),
#ifdef LISTS
    .lists = lists, .holds = holds, .held = held, .hold_count = 2, .may_hold = may_hold
#endif
};
bool answer(uint32_t now, const uint8_t *request, uint8_t length, uint8_t *reply)
{ bad = 0.0f / bad; clock_ms = now; return der_values_answer(&v, now, request, length, reply); }
void new_value(uint16_t x) { u16 = x; }
"""


class FakeCar:
    """Both boards, ten times as fast as in the car. trouble: the share of messages that get lost."""
    speed = 100000

    def __init__(self, libraries, trouble=0.0, dead=()):
        self.boards = {b: libraries[b.name] for b in ask.BOARDS if b.name not in dead}
        self.trouble, self.name, self.begin = trouble, "fake", time.monotonic()
        self.waiting, self.answers, self.next, self.asked, self.most = {b: [] for b in self.boards}, [], {}, 0, 0

    def only(self, ids):
        assert set(ids) == {0x7D1, 0x7D3}

    def send(self, can_id, data):
        assert len(data) == 8 and data[0] in (1, 2, 3, 4, 5, 6, 7) and can_id in (0x7D0, 0x7D2)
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
                self.next[board] = now + (0.0012 if board is ask.ECU else 0.005)
                for request in queue:
                    reply = ctypes.create_string_buffer(8)
                    # The clock runs fast, so that the limit of 100 a second is not reached
                    if self.boards[board].answer(int(now * self.speed) & 0xFFFFFFFF, request, 8, reply) and random.random() >= self.trouble:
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

    # ---- Lists and held values: another build of the same boards
    libraries = {}
    for number, name in ((1, "ecu"), (2, "ams")):
        subprocess.run(["cc", "-std=gnu11", "-shared", "-fPIC", "-DLISTS", "-DDER_BENCH_HOLDS=1", f"-DBOARD={number}", f"-I{ROOT / 'ECU'}",
                        folder / "board.c", ROOT / "ECU/shared/values/values.c", "-o", folder / f"{name}2.so"], check=True)
        libraries[name] = ctypes.CDLL(str(folder / f"{name}2.so"))
        libraries[name].answer.restype = ctypes.c_bool
    FakeCar.speed, lists.RENEW_S = 10000, 0.08      # a held value lets go after 0.2 s
    ecu, ams = libraries["ecu"], libraries["ams"]
    assert der_says(car(), "events")[0] == ["no events since the start"]
    ecu.add_event(40000, 0, 0, 0, 0x00, 0, 0)
    ecu.add_event(42500, 2400, 0, 0, 0x11, 0, 0)
    ecu.add_event(50000, 0, 3, 3, 0, 0, 0)
    ams.add_event(39000, 0, 2987, 1, 0, 2, 15)
    ams.add_event(60000, 1500, 603, 2, 1, 4, 9)       # its start is not there any more
    expected = ["-61.0 s ams voltage still on 2.987 V segment 2 cell 15",
                "-60.0 s ecu bms_ok_low 2.4 s would have shut the car down",
                "-50.0 s ecu accelerometer_bus_freed still on 3",
                "-41.5 s ams temperature 1.5 s 60.3 C segment 4 thermistor 9"]
    for trouble in (0.0, 0.1, 0.1, 0.1):
        assert [" ".join(x.split()) for x in der_says(car(trouble=trouble), "events")[0]] == expected
    assert len(der_says(car(), "events", "ams")[0]) == 2
    for i in range(500):        # more than the list holds
        ecu.add_event(60000 + i, 0, i, 3, 1, 0, 0)
    assert len(der_says(car(), "events", "ecu")[0]) == 63

    # New ones, while they happen
    wire = car(trouble=0.05)
    receive, waiting = wire.receive, [0.4, 0.8]

    def happens(timeout):
        if waiting and time.monotonic() - wire.begin > waiting[0]:
            waiting.pop(0)
            ams.add_event(70000, 0, 3000, 1, 0, 1, len(waiting) + 1)
        return receive(timeout)

    wire.receive = happens
    lines, _ = der_says(wire, "events", "ams", "--follow", "--seconds", 1.6)
    assert [" ".join(x.split()) for x in lines[2:]] == ["started ams voltage still on 3 V segment 1 cell 2", "started ams voltage still on 3 V segment 1 cell 1"], lines

    # The last crash, with its calls; a damaged one is not shown as if it were good
    assert der_says(car(), "crash")[0] == ["ECU: no crash known", "AMS: no crash known"]
    record = struct.pack("<IBBBB9I12sI", 7, 2, 1, 5, 0, 3, 81240, 0x08012345, 0x08023456, 0, 0, 0, 0xABCD1234, 77, b"CAN task", 0)
    record += struct.pack("<I", binascii.crc32(record))
    calls = struct.pack("<IBBBB13II", 7, 2, 3, 2, 1, 0x08034567, 0x08045678, *[0] * 11, 0)
    ecu.set_crash(record + calls)
    lines = "\n".join(der_says(car(trouble=0.1), "crash")[0])
    for part in ("ECU crash 7: assert", "81.2 s after start 3", "running task: CAN task", "0x08012345", "0x08045678", "AMS: no crash known"):
        assert part in lines, (part, lines)
    ecu.set_crash(b"\x01" + record[1:] + calls)
    assert "damaged" in der_says(car(), "crash")[0][0]

    lines = der_says(car(), "who")[0]
    assert "bench-60s-1m-holds, commit" in lines[0] and "do not drive" in lines[1], lines

    # Held values: until the end, refused when not allowed or out of range
    assert der_says(car(), "hold")[0][:2] == ["ecu.coolant_in           0 to 120 C", "ecu.pump                 0 to 100 %"]
    assert "goes from 0 to 120" in der_says(car(), "hold", "ecu.coolant_in=121", code=1)[1]
    assert "no board holds ecu.torque" in der_says(car(), "hold", "ecu.torque=1", code=1)[1]
    ecu.allow(False)
    assert "not now" in der_says(car(), "hold", "ecu.coolant_in=60", code=1)[1]
    ecu.allow(True)
    test, report = folder / "test.toml", folder / "report.txt"
    test.write_text('''name = "try"
[[step]]
name = "hot"
hold = { "ecu.coolant_in" = 60 }
wait = 1.0
expect = { "ecu.coolant_in" = ">= 60", "ams.coolant_in" = 20 }
[[step]]
name = "over"
expect = { "ecu.coolant_in" = 20 }
[[step]]
name = "wrong"
within = 0.2
expect = { "ecu.coolant_in" = "> 90" }
''')
    lines, _ = der_says(car(trouble=0.05), "bench", test, "--report", report, code=1)
    assert [x.split()[0] for x in lines[1:]] == ["ok", "ok", "FAIL", "ecu.coolant_in", "FAIL:"] and report.read_text().splitlines() == lines, lines
    test.write_text('[[step]]\nexpect = { "ecu.coolant_in" = "about 5" }')
    assert "cannot understand" in der_says(car(), "bench", test, code=1)[1]

# The files that come with it can be read
for file in (ROOT / "Tools/live/bench").glob("*.toml"):
    for step in der.boards.tomllib.loads(file.read_text())["step"]:
        for name, wanted in step["expect"].items():
            der.boards.fits(wanted, 0, name)

# The length of a message: the least and the most that the standard allows for 8 bytes, and one by hand
random.seed(2)
sizes = [busload.bits(random.randrange(0x800), random.randbytes(8)) for _ in range(3000)]
assert 111 <= min(sizes) and max(sizes) <= 135 and busload.bits(0x555, b"\x55" * 8) < 116
count = busload.Count()
for ms in range(0, 2000):
    if ms % 100 == 0 and not 700 < ms < 1200:
        count.add(ms / 1000, 0x680, bytes(8))
    if ms % 20 == 0:
        count.add(ms / 1000, 0x68C, bytes(8))
found, span = count.rows()
remarks = {r[1]: r[6] for r in found}
assert remarks["status"] == "late" and remarks["fast_current"] == "" and remarks["electrical"] == "missing" and "ecu_register" not in remarks, remarks
print("PASS der list, get, watch, events, crash, who, hold, bench, bus: also on a bus that loses, repeats and delays answers")

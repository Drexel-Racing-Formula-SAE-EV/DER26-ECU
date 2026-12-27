# Author: Mahad Faisal* (2026)
"""der who, events, crash, hold and bench: what the boards tell beyond single values."""
import argparse
import re
import struct
import sys
import time
import tomllib
import zlib
from pathlib import Path

import ask
import lists
from values import MESSAGES

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/logs"))
import read_crash  # noqa: E402

RECORD = struct.Struct("<IBBBB9I12sII")     # crash_record_t
CALLS = struct.Struct("<IBBBB13II")         # crash_calls_t


def read_all(link, values):
    """Value to number, once."""
    work = {}
    for value in values:
        work.setdefault(value.board, []).append(ask.read(value))
    out = {}
    for board, result in link.run(work):
        if isinstance(result, ask.Silent):
            raise ValueError(f"the {board.name} stopped answering")
        if board:
            out[result[0].name] = result[1]
    return out


def length(ms):
    return "still on" if ms is None else f"{ms} ms" if ms < 1000 else f"{ms / 1000:.1f} s" if ms < 120000 else f"{ms / 60000:.0f} min"


def meaning(board, event):
    """The value of an event. Only the AMS says where."""
    place = ""
    if event.segment:
        place = f"segment {event.segment} {'thermistor' if event.name.startswith('temp') else 'cell'} {event.index}"
    if board.name == "ams":
        for start, scale, unit in (("voltage", 1000, "V"), ("temp", 10, "C"), ("current", 10, "A"), ("fuse", 10, "A")):
            if event.name.startswith(start) and not event.name.endswith("freshness"):
                return f"{event.value / scale:g} {unit} {place}".strip()
    return " ".join(filter(None, [str(event.value) if event.value else "", place]))


def event_line(ago, board, event):
    end = "  would have shut the car down" if event.shut_down else ""
    return f"{ago:>10}  {board.name}  {event.name:<24} {length(event.lasted_ms):>9}  {meaning(board, event)}{end}".rstrip()


def events(args, connect, text):
    adapter, link, values = connect(args, [f"{b}.uptime" for b in args.board] if args.board else ["uptime"])
    try:
        boards, log = [v.board for v in values], lists.Events(link)
        rows = log.new_rows(boards)
        for board in boards:
            if board not in rows:
                print(f"the {board.name.upper()} has a firmware without the list of events", file=sys.stderr)
        now = read_all(link, values)
        found = [(now[f"{b.name}.uptime"] - e.ms / 1000, b, e) for b, r in rows.items() for e in log.joined(b, r)]
        for ago, board, event in sorted(found, key=lambda x: -x[0]):
            print(event_line(f"-{max(ago, 0):.1f} s", board, event))
        if not found:
            print("no events since the start")
        if args.before:
            for board, r in log.new_rows(boards, lists.EVENTS_BEFORE).items():
                print(f"\n{board.name.upper()}, the last ones before its last reset, time since that start:")
                for event in log.joined(board, r):
                    print(event_line(f"{event.ms / 1000:.1f} s", board, event))
        begin = time.monotonic()
        while args.follow and not (args.seconds and time.monotonic() - begin > args.seconds):
            for board, r in log.new_rows(list(rows)).items():
                if log.lost.get(board):
                    print(f"{log.lost[board]} events of the {board.name.upper()} came too fast to read")
                for ms, duration, value, number, edge, shut_down, segment, index in r:
                    event = lists.Event(ms, log.name(board, number), value, duration if edge == lists.END or duration else None, segment, index, shut_down)
                    print(event_line("ended" if edge == lists.END else "started", board, event), flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        adapter.close()
    return 0


def parse_crash(raw):
    """The bytes of the list to what read_crash.report() takes. None: the record is damaged."""
    number, board, kind, reason, _, boot, up_ms, pc, lr, cfsr, _, stuck, fw, detail, task, _, crc = RECORD.unpack(raw[:RECORD.size])
    if zlib.crc32(raw[:RECORD.size - 4]) != crc:
        return None
    of, _, _, count, _, *addresses, _ = CALLS.unpack(raw[RECORD.size:])
    return {"board": {1: "AMS", 2: "ECU"}.get(board, "?"), "kind": "watchdog" if kind == 2 else "crash", "reason": reason, "boot": boot,
            "stuck": stuck, "pc": pc, "lr": lr, "number": number, "cfsr": cfsr, "fw": fw, "up_ms": up_ms, "detail": detail,
            "task": lists.text(task) or "-", "where": "the memory of the board",
            "calls": addresses[:min(count, 13)] if of == number else []}


def crash(args, connect, text):
    elves = {read_crash.firmware_crc(Path(name)): Path(name) for name in args.elf}
    adapter, link, values = connect(args, ["uptime"])
    try:
        boards = [v.board for v in values]
        found = lists.whole(link, boards, lists.CRASH)
    finally:
        adapter.close()
    for board in boards:
        if board not in found:
            print(f"the {board.name.upper()} has a firmware without this list", file=sys.stderr)
        elif not found[board]:
            print(f"{board.name.upper()}: no crash known")
        for raw in found.get(board, {}).values():
            one = parse_crash(raw)
            print(read_crash.report(one, elves) if one else f"{board.name.upper()}: the record of the last crash is damaged")
    return 0


def who(args, connect, text):
    adapter, link, values = connect(args, ["commit", "uptime"], ["starts", "held", "message_list"])
    try:
        boards = list(dict.fromkeys(v.board for v in values))
        now, builds = read_all(link, values), lists.whole(link, boards, lists.BUILD)
    finally:
        adapter.close()
    messages = {}
    for board in boards:
        mine = {n.split(".")[1]: v for n, v in now.items() if n.startswith(board.name + ".")}
        build = lists.text(builds.get(board, {}).get(0, b"")) or "unknown build"
        print(f"{board.name.upper()}: {build}, commit {mine['commit']:08x}, on for {length(int(mine['uptime'] * 1000))}, start {mine.get('starts', '?')}")
        if mine.get("held"):
            print("     a bench test holds a value")
        if build.endswith("-holds"):
            print("     a bench build: do not drive with it")
        if "message_list" in mine:
            messages[board] = mine["message_list"]
    if len(set(messages.values())) > 1:
        print("WARNING: the boards were built from different lists of messages (can/messages.toml)")
    return 0


def number_of(text_):
    try:
        return float(text_)
    except ValueError:
        raise ValueError(f"{text_} is not a number") from None


def hold(args, connect, text):
    wanted = {}
    for word in args.values:
        name, equals, value = word.partition("=")
        if not equals:
            raise ValueError(f"{word}: write it as name=number")
        wanted[name.lower()] = number_of(value)
    adapter, link, values = connect(args, ["uptime"])
    try:
        known = lists.holds(link, [v.board for v in values])
        if not wanted:
            for one in known.values():
                print(f"{one.name:<24} {one.lowest:g} to {one.highest:g} {one.unit}")
            if not known:
                print("nothing: " + lists.REFUSED[5])
            return 0
        with lists.Holding(link, known, wanted) as holding:
            holding.renew()
            print(f"held for {args.seconds:g} s, Ctrl-C lets go")
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                holding.renew()
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        adapter.close()
    return 0


def fits(wanted, value, name):
    """expect of a written test: 1, ">50", "<= 3", "has coolant" or "not coolant" for ecu.faults."""
    if isinstance(wanted, (int, float)):
        return abs(value - wanted) <= 1e-6 * max(1, abs(wanted))
    found = re.fullmatch(r"(<=|>=|<|>)\s*(-?[\d.]+)", wanted)
    if found:
        limit = number_of(found[2])
        return {"<": value < limit, ">": value > limit, "<=": value <= limit, ">=": value >= limit}[found[1]]
    found = re.fullmatch(r"(has|not) (\w+)", wanted)
    faults = list(MESSAGES["ecu_faults"]["fields"])[:25]
    if found and name == "ecu.faults" and found[2] in faults:
        return bool(int(value) >> faults.index(found[2]) & 1) == (found[1] == "has")
    raise ValueError(f"{name}: cannot understand {wanted!r}")


def bench(args, connect, text):
    test = tomllib.loads(Path(args.file).read_text(encoding="utf-8"))
    steps = test.get("step", [])
    if not steps:
        raise ValueError(f"{args.file} has no [[step]]")
    names = [n for s in steps for n in s.get("expect", {})]
    for step in steps:
        for name, wanted in step.get("expect", {}).items():
            fits(wanted, 0, name)           # a mistake in the file shows before anything is held
    adapter, link, values = connect(args, ["uptime", "commit", *names])
    lines, failed = [], 0

    def say(line):
        lines.append(line)
        print(line, flush=True)

    try:
        by_name = {v.name: v for v in values}
        for name in names:
            if name not in by_name:
                raise ValueError(f"{name}: write it with its board, ecu.{name}")
        boards = list(dict.fromkeys(v.board for v in values))
        start, known = read_all(link, [v for v in values if v.name.endswith((".commit", ".uptime"))]), lists.holds(link, boards)
        say(f"{test.get('name', Path(args.file).stem)}, {time.strftime('%Y-%m-%d %H:%M')}, "
            + ", ".join(f"{b.name.upper()} {start[f'{b.name}.commit']:08x}" for b in boards))
        for number, step in enumerate(steps, 1):
            expect, begin = step.get("expect", {}), time.monotonic()
            with lists.Holding(link, known, step.get("hold", {})) as holding:
                while True:
                    holding.renew()
                    now = read_all(link, [by_name[n] for n in expect])
                    wrong = [n for n, wanted in expect.items() if not fits(wanted, now[n], n)]
                    took = time.monotonic() - begin
                    if (not wrong and took >= step.get("wait", 0)) or took > max(step.get("within", 5), step.get("wait", 0)):
                        break
                    time.sleep(0.02)
            failed += bool(wrong)
            say(f"{'FAIL' if wrong else 'ok':<5} {number}. {step.get('name', 'step')}, {took:.1f} s")
            for name in wrong:
                say(f"        {name} is {text(by_name[name], now[name])}, expected {expect[name]}")
        say(f"{'FAIL' if failed else 'PASS'}: {len(steps) - failed} of {len(steps)} steps")
    except KeyboardInterrupt:
        say("stopped")
        failed = 1
    finally:
        adapter.close()
        if args.report and lines:
            Path(args.report).write_text("\n".join(lines) + "\n", encoding="utf-8")
    return int(failed > 0)


def add_commands(commands, adapter, connect, text):
    def add(name, run, title):
        p = commands.add_parser(name, parents=[adapter], help=title, formatter_class=argparse.RawDescriptionHelpFormatter)
        p.set_defaults(run=lambda args: run(args, connect, text))
        return p

    add("who", who, "which firmware is on the boards")
    p = add("events", events, "what happened on the boards, with start and length")
    p.add_argument("board", nargs="*", choices=[[], "ecu", "ams"], help="ecu or ams, without it both")
    p.add_argument("--before", action="store_true", help="also the last ones before the last reset (ECU)")
    p.add_argument("--follow", action="store_true", help="go on, and show each new one")
    p.add_argument("--seconds", type=float, help="stop --follow after this time")
    p = add("crash", crash, "the last crash of each board")
    p.add_argument("elf", nargs="*", help="the .elf of the firmware, for the lines of the code")
    p = add("hold", hold, "bench build: hold a value, without a name: what can be held")
    p.add_argument("values", nargs="*", metavar="name=number")
    p.add_argument("--seconds", type=float, default=10.0)
    p = add("bench", bench, "bench build: run a written test, see Tools/live/bench")
    p.add_argument("file")
    p.add_argument("--report", help="also write the result to this file")
